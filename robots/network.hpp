#pragma once

#include "../network/wifi.hpp"
#include "reconstruction.hpp"
#include "search.hpp"
#include "sensors.hpp"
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
    double lastGain = -1; // Relative to the first moving pass, when available.
};

// A publication owns just the selected samples from one capture tick.
// It never carries a sensor source, simulator body or reference to the quad.
struct QuadPacket {
    std::optional<Sample<ImuReading>> motion;
    std::optional<Sample<RgbFrame>> image;
};

// Only the host has the survey plan, state estimate and map. The passive
// constructor reconstructs the room without controlling the aircraft.
class ScanNode {
public:
    explicit ScanNode(CameraMount lens, const SurfaceModel& surfaces = {});
    ScanNode(const SensorConfig& sensors, FlightPlan plan, double minGain = defaultMinGain);
    std::optional<Sample<Motors>> receive(const QuadPacket& packet);
    bool guided() const { return pilot.has_value(); }
    const SurveyRoute& route() const { return survey; }
    int frames() const { return scan.frames(); }
    int score() const { return currentScore; }
    const Discovery& discovery() const { return scan.discovery(); }
    const SurveySearch& progress() const { return search; }
    int previewTick() const { return scan.previewTick(); }
    std::vector<Gaussian> preview() const { return scan.preview(); }
    std::vector<Gaussian> splats() const { return scan.splats(); }

private:
    RoomScan scan;
    CameraMount lens;
    int cameraPeriod = framePeriod;
    std::optional<Pilot> pilot;
    SurveyRoute survey;
    std::optional<Viewpoint> next;
    SurveySearch search;
    int currentScore = 0, lastMotion = -1;
};

// Sensor uploads and motor replies share a synchronous TCP connection.
// Ticks are capture timestamps, independent of transport time.
class RoomNetwork {
public:
    RoomNetwork(WifiSettings wifi, CameraMount lens, const SurfaceModel& surfaces = {});
    RoomNetwork(WifiSettings wifi, const SensorConfig& sensors, FlightPlan plan,
                double minGain = defaultMinGain);
    void step(int tick, const Streams& sensors);
    const ScanNode& host() const { return receiver; }
    const std::optional<Sample<Motors>>& command() const { return latest; }
    const NetworkStats& stats() const { return counts; }

private:
    WifiSettings wifi;
    std::optional<net::WifiLink> link;
    ScanNode receiver;
    std::optional<Sample<Motors>> latest;
    NetworkStats counts;
    int lastTick = -1, imuPeriod = 1;

    RoomNetwork(WifiSettings wifi, ScanNode host, int imuPeriod);
    void reply(const Sample<Motors>& command);
};

} // namespace robots
