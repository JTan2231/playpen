#pragma once

#include "../network/wifi.hpp"
#include "reconstruction.hpp"
#include "scenarios.hpp"
#include "search.hpp"
#include <optional>

namespace demo {

// A publication owns just the selected samples from one capture tick.
// It never carries a sensor source, simulator body or reference to the quad.
struct QuadPacket {
    std::optional<robots::Sample<robots::ImuReading>> motion;
    std::optional<robots::Sample<robots::RgbFrame>> image;
    std::optional<robots::Sample<robots::LidarScan>> ranges{};
};

class ScanNode {
public:
    explicit ScanNode(double degrees, bool guided = false, double minGain = defaultMinGain)
        : scan(degrees), guided(guided), search(minGain) {}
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
    RoomNetwork(WifiSettings wifi, double cameraAngle, bool guided, double minGain = defaultMinGain)
        : wifi(wifi), uplink(tickRate, wifi.mbps), downlink(tickRate, wifi.mbps),
          receiver(cameraAngle, guided, minGain) {}
    void step(int tick, const robots::Streams& sensors);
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

} // namespace demo
