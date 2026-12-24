#include "network.hpp"

namespace demo {

std::optional<ScanHint> ScanNode::receive(const QuadPacket& packet) {
    if (!packet.motion) return std::nullopt;
    const int before = scan.frames();
    const auto keyframe = scan.read(*packet.motion, packet.image ? &*packet.image : nullptr);
    if (scan.frames() == before) return std::nullopt;

    currentScore = scan.viewScore();
    if (!guided) return std::nullopt;
    if (keyframe) search.observe(*keyframe,scan.discovery().learned());
    const int tick = packet.image->tick;
    const auto action = search.command(tick);
    // Keep the active destination in the replies. Start planning the next
    // one as soon as a frame can still be fresh at the next boundary.
    if (action == ScanAction::land) target = {};
    else if (tick > orbitEnd-hintLifetime && legTicks-(tick-orbitStart)%legTicks < hintLifetime)
        target = scan.nextView();
    return ScanHint{tick,target,action};
}

void RoomNetwork::step(int tick, const robots::Streams& sensors) {
    if (!wifi.connected() || tick <= lastTick) return;
    lastTick = tick;
    deliverUploads(tick);
    deliverFeedback(tick);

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
            if (uplink.busy(tick)) ++counts.dropped;
            else {
                packet.image = frame;
                bytes += frame.value.pixels.size();
            }
        }
    }
    if (bytes) uplink.send(tick, bytes, std::move(packet));
}

void RoomNetwork::deliverUploads(int tick) {
    uplink.deliver(tick, [&](const QuadPacket& packet) {
        if (packet.motion) ++counts.imu;
        if (packet.image) ++counts.camera;
        // Transmission starts on receipt. The hint retains the exposure tick.
        if (auto hint = receiver.receive(packet))
            downlink.send(tick, sizeof(int) + 4 * sizeof(double) + sizeof(ScanAction), *hint);
        counts.discovery = receiver.score();
        counts.lastGain = receiver.progress().relativeGain();
    });
}

void RoomNetwork::deliverFeedback(int tick) {
    downlink.deliver(tick, [&](const ScanHint& hint) {
        latest = hint;
        ++counts.feedback;
    });
}

void RoomNetwork::finish() {
    deliverUploads(uplink.idleTick());
    deliverFeedback(downlink.idleTick());
}

} // namespace demo
