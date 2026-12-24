#include "network.hpp"

namespace demo {

void RoomNetwork::step(int tick, const robots::Streams& sensors) {
    if (!wifi.connected() || tick <= lastTick) return;
    lastTick = tick;
    deliver(tick);

    QuadPacket packet;
    std::size_t bytes = 0;
    if (wifi.publishImu) {
        const auto& reading = sensors.latest(imu);
        if (reading.tick == tick) {
            packet.motion = reading;
            bytes += 6 * sizeof(double);
        }
    }
    if (wifi.publishCamera) {
        const auto& frame = sensors.latest(camera);
        if (frame.tick == tick) {
            // Keep the inertial history intact. Skip a new exposure if the
            // previous upload hasn't cleared instead of backlogging video.
            if (link.busy(tick)) ++counts.dropped;
            else {
                packet.image = frame;
                bytes += frame.value.pixels.size();
            }
        }
    }
    if (bytes) link.send(tick, bytes, std::move(packet));
}

void RoomNetwork::deliver(int tick) {
    link.deliver(tick, [&](const QuadPacket& packet) {
        if (packet.motion) ++counts.imu;
        if (packet.image) ++counts.camera;
        receiver.receive(packet);
    });
}

void RoomNetwork::finish() {
    deliver(link.idleTick());
}

} // namespace demo
