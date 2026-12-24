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
    explicit ScanNode(double degrees) : scan(degrees) {}
    void receive(const QuadPacket& packet) {
        if (packet.motion) scan.read(*packet.motion, packet.image ? &*packet.image : nullptr);
    }
    int frames() const { return scan.frames(); }
    std::vector<Gaussian> splats() const { return scan.splats(); }

private:
    RoomScan scan;
};

// The simulator clocks the quad's publisher and the link. The host node
// only runs on deliveries, including any still in flight after landing.
class RoomNetwork {
public:
    explicit RoomNetwork(const Room& room)
        : wifi(room.wifi), link(tickRate, wifi.mbps), receiver(room.cameraAngle) {}
    void step(int tick, const robots::Streams& sensors);
    void finish();
    const ScanNode& host() const { return receiver; }
    const NetworkStats& stats() const { return counts; }

private:
    WifiSettings wifi;
    net::WifiLink<QuadPacket> link;
    ScanNode receiver;
    NetworkStats counts;
    int lastTick = -1;

    void deliver(int tick);
};

} // namespace demo
