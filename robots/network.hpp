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
    int mbps = 150; // Effective payload rate.

    bool connected() const { return quadNetwork && quadNetwork == hostNetwork; }
};

struct NetworkStats {
    int camera = 0, imu = 0, dropped = 0, feedback = 0;
    int discovery = 0; // Host telemetry only, never part of the reply.
    double lastGain = -1; // Relative to the first orbit, when available.
};

// A publication owns just the selected samples from one capture tick.
// It never carries a sensor source, simulator body or reference to the quad.
struct QuadPacket {
    std::optional<Sample<ImuReading>> motion;
    std::optional<Sample<RgbFrame>> image;
};

struct ScanConfig {
    CameraMount lens;
    bool guided = false;
    double minGain = defaultMinGain;
    SurfaceModel surfaces{};
};

class ScanNode {
public:
    explicit ScanNode(const ScanConfig& config)
        : scan(config.lens, config.surfaces), guided(config.guided), search(config.minGain) {}
    std::optional<ScanHint> receive(const QuadPacket& packet);
    int frames() const { return scan.frames(); }
    int score() const { return currentScore; }
    const Discovery& discovery() const { return scan.discovery(); }
    const SurveySearch& progress() const { return search; }
    std::vector<Gaussian> splats() const { return scan.splats(); }

private:
    RoomScan scan;
    bool guided;
    SurveySearch search;
    Viewpoint target;
    int currentScore = 0, plannedTick = -1;
};

// Each direction has independent bandwidth. The host node only runs on
// deliveries, including any still in flight after landing.
class RoomNetwork {
public:
    RoomNetwork(WifiSettings wifi, const ScanConfig& config)
        : wifi(wifi), uplink(tickRate, wifi.mbps), downlink(tickRate, wifi.mbps),
          receiver(config) {}
    void step(int tick, const Streams& sensors);
    void finish();
    const ScanNode& host() const { return receiver; }
    const std::optional<ScanHint>& feedback() const { return latest; }
    const NetworkStats& stats() const { return counts; }

private:
    WifiSettings wifi;
    net::WifiLink<QuadPacket> uplink;
    net::WifiLink<ScanHint> downlink;
    ScanNode receiver;
    std::optional<ScanHint> latest;
    NetworkStats counts;
    int lastTick = -1;

    void deliverUploads(int tick);
    void deliverFeedback(int tick);
};

} // namespace robots
