#pragma once

#include "../network/wifi.hpp"
#include "reconstruction.hpp"
#include "scenarios.hpp"
#include <optional>

namespace demo {

// A publication owns just the selected samples from one capture tick.
// It never carries a sensor source, simulator body or reference to the quad.
struct QuadPacket {
    std::optional<robots::Sample<robots::ImuReading>> motion;
    std::optional<robots::Sample<robots::RgbFrame>> image;
};

class ScanNode {
public:
    explicit ScanNode(double degrees, bool guided = false) : scan(degrees), guided(guided) {}
    std::optional<ScanHint> receive(const QuadPacket& packet) {
        const int before = scan.frames();
        if (packet.motion) scan.read(*packet.motion, packet.image ? &*packet.image : nullptr);
        if (guided && scan.frames() > before) return scan.hint();
        return std::nullopt;
    }
    int frames() const { return scan.frames(); }
    std::vector<Gaussian> splats() const { return scan.splats(); }

private:
    RoomScan scan;
    bool guided;
};

// Each direction has independent bandwidth. The host node only runs on
// deliveries, including any still in flight after landing.
class RoomNetwork {
public:
    explicit RoomNetwork(const Room& room)
        : wifi(room.wifi), uplink(tickRate, wifi.mbps), downlink(tickRate, wifi.mbps),
          receiver(room.cameraAngle, room.guided) {}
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
