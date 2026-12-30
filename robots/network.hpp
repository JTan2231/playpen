#pragma once

#include "../network/wifi.hpp"
#include "control.hpp"
#include "discovery.hpp"
#include "reconstruction.hpp"
#include "search.hpp"
#include <optional>

namespace robots {

struct WifiSettings {
    unsigned quadNetwork = 1, hostNetwork = 1; // Zero disconnects an endpoint.
    bool publishCamera = true, publishImu = true;

    bool connected() const { return quadNetwork && quadNetwork == hostNetwork; }
};

struct NetworkStats {
    int camera = 0, imu = 0, commands = 0;
    int discovery = 0; // Host telemetry only, never part of the reply.
    double lastGain = -1; // Candidate yield relative to the first group of visits.
};

// A publication owns just the selected samples from one capture tick.
// It never carries a sensor source, simulator body or reference to the quad.
struct QuadPacket {
    std::optional<Sample<ImuReading>> motion;
    std::optional<Sample<RgbFrame>> image;
};

// Only the host has the survey plan, state estimate and map.
class ScanNode {
public:
    explicit ScanNode(CameraMount lens, double minGain = defaultMinGain, int cameraPeriod = framePeriod);
    std::optional<Sample<RateSetpoint>> receive(const QuadPacket& packet);
    Estimate estimate() const { return scan.estimate(); }
    const TrackingStats& tracking() const { return scan.tracking(); }
    Navigation::Occupancy occupancy(sim::Vec3 p) const { return navigation.occupancy(p); }
    const SurveyRoute& route() const { return survey; }
    int frames() const { return scan.frames(); }
    int score() const { return currentScore; }
    const Discovery& discovery() const { return history; }
    const SurveySearch& progress() const { return search; }
    int previewTick() const { return scan.previewTick(); }
    std::vector<Gaussian> preview() const { return scan.preview(); }
    std::vector<Gaussian> splats() const { return scan.splats(); }

private:
    RoomScan scan;
    MapFrame controlFrame;
    CameraMount lens;
    int cameraPeriod;
    Discovery history;
    Navigation navigation;
    SurveyRoute survey;
    SurveySearch search;
    int currentScore = 0, lastMotion = -1, lastCommand = -commandPeriod;
};

// Sensor uploads and rate setpoints share a synchronous TCP connection.
// Ticks are capture timestamps, independent of transport time.
class RoomNetwork {
public:
    RoomNetwork(WifiSettings wifi, ScanNode host);
    void step(int tick, const Sample<ImuReading>& motionSample, const Sample<RgbFrame>& frame);
    double radioWatts() const;
    void disconnect() { latest.reset(); link.reset(); }
    const ScanNode& host() const { return receiver; }
    const std::optional<Sample<RateSetpoint>>& command() const { return latest; }
    const NetworkStats& stats() const { return counts; }

private:
    WifiSettings wifi;
    std::optional<net::WifiLink> link;
    ScanNode receiver;
    std::optional<Sample<RateSetpoint>> latest;
    NetworkStats counts;
    int lastTick = -1;

    void reply(const Sample<RateSetpoint>& command);
};

} // namespace robots
