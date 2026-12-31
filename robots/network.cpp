#include "network.hpp"
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace robots {

ScanNode::ScanNode(CameraMount lens, double minGain, int cameraPeriod)
    : scan(lens,localStart), lens(lens), cameraPeriod(cameraPeriod), search(minGain) {}

std::optional<Sample<RateSetpoint>> ScanNode::receive(const QuadPacket& packet) {
    if (!packet.motion || packet.motion->tick <= lastMotion) return std::nullopt;
    const int tick = packet.motion->tick;
    if (packet.image && packet.image->tick != tick) return std::nullopt;
    const double dt = double(tick-lastMotion)/tickRate;
    lastMotion = tick;

    const auto* image = packet.image ? &*packet.image : nullptr;
    if (const auto keyframe = scan.read(*packet.motion,image)) {
        history.beginView(keyframe->origin,keyframe->rotation);
        for (const auto& update : keyframe->changes) history.observe(update);
        navigation.observe(keyframe->tick,keyframe->origin,keyframe->changes);
    }
    const auto state = scan.estimate();
    if (image) {
        const auto origin = state.position + state.orientation.rotate(lens.offset);
        const auto rotation = state.orientation*lens.rotation;
        navigation.view(origin,rotation,image->value);
        currentScore = history.score(origin,rotation);
    }
    // Wait for both streams before starting control.
    if (!scan.frames()) return std::nullopt;

    const auto position = navigation.track(state.position);
    // Plan from the latest observations when the drone reaches a waypoint.
    if (survey.legDue(tick)) {
        std::optional<Viewpoint> next;
        // Start each new leg where the planner located the quad, including
        // after a turn. Only a larger miss is evidence of an obstruction.
        if (survey.legs && position) {
            if (length(*position-survey.to.position) >= 2*Navigation::resolution)
                navigation.missed(*position,survey.to.position);
            survey.to.position = *position;
            // Wait for a moving view before checking for reachable candidates.
            if (survey.returnStart < 0)
                next = search.nextView(tick,survey.to,lens,navigation,history);
        }
        survey.nextLeg(tick,position,next,navigation,cameraPeriod);
    }
    // Ease map corrections into the reference over 250 ms at the IMU rate.
    const double blend = 1-std::exp(-dt/0.25);
    const auto& map = scan.alignment();
    controlFrame.offset += blend*(map.offset-controlFrame.offset);
    controlFrame.yaw += blend*(map.yaw-controlFrame.yaw);
    if (tick-lastCommand < commandPeriod) return std::nullopt;
    lastCommand = tick;
    auto target = survey.target(tick);
    if (target) {
        const auto q = controlFrame.rotation();
        target->position = q.inverseRotate(target->position-controlFrame.offset);
        target->velocity = q.inverseRotate(target->velocity);
        target->acceleration = q.inverseRotate(target->acceleration);
        target->yaw -= controlFrame.yaw;
    }
    return Sample<RateSetpoint>{tick,guide(scan.odometry(),target)};
}

namespace {

// Both endpoints run in this binary, so scalars use native byte order.
// A capture header precedes six IMU doubles and/or a fixed-size RGB8 image.
// Only the pixel bytes of a frame cross the socket, never its vector.
constexpr std::uint32_t motion = 1, image = 2;
struct Capture {
    std::int32_t tick;
    std::uint32_t streams;
};
struct FlightCommand {
    std::int64_t tick;
    RateSetpoint setpoint;
};
static_assert(std::is_trivially_copyable_v<ImuReading> && sizeof(ImuReading) == 6*sizeof(double));
static_assert(std::is_trivially_copyable_v<FlightCommand> && sizeof(FlightCommand) == 8 + 4*sizeof(double));

} // namespace

RoomNetwork::RoomNetwork(WifiSettings wifi, ScanNode host)
    : wifi(wifi), receiver(std::move(host)) {}

double RoomNetwork::radioWatts() const {
    // Average the cost of streaming over each capture interval. A radio
    // with no matching host still listens, unless explicitly disabled.
    if (!wifi.quadNetwork) return 0;
    constexpr double listen = 0.20, video = 0.25, motion = 0.03, commands = 0.01;
    if (!link) return listen;
    return listen + (wifi.publishCamera ? video : 0) + (wifi.publishImu ? motion : 0)
           + (latest ? commands : 0);
}

void RoomNetwork::step(int tick, const Sample<ImuReading>& motionSample, const Sample<RgbFrame>& frame) {
    if (!wifi.connected() || tick <= lastTick) return;
    if (!link) link.emplace();
    lastTick = tick;
    // Hold between host updates, but don't keep flying on a stale command.
    if (latest && tick-latest->tick >= ticksAt(100)) latest.reset();

    Capture capture{tick, 0};
    if (wifi.publishImu && motionSample.tick == tick) capture.streams |= motion;
    if (wifi.publishCamera && frame.tick == tick) capture.streams |= image;
    if (!capture.streams) return;

    Capture received;
    link->upload(&capture, &received, sizeof capture);
    QuadPacket packet;
    if (received.streams & motion) {
        auto& sample = packet.motion.emplace();
        sample.tick = received.tick;
        link->upload(&motionSample.value, &sample.value, sizeof sample.value);
        ++counts.imu;
    }
    if (received.streams & image) {
        auto& sample = packet.image.emplace();
        sample.tick = received.tick;
        const auto& pixels = frame.value.pixels;
        if (pixels.size() != sample.value.pixels.size())
            throw std::invalid_argument("Invalid RGB frame size");
        link->upload(pixels.data(), sample.value.pixels.data(), pixels.size());
        ++counts.camera;
    }
    if (auto command = receiver.receive(packet)) reply(*command);
    counts.discovery = receiver.score();
    counts.lastGain = receiver.progress().relativeGain();
}

void RoomNetwork::reply(const Sample<RateSetpoint>& command) {
    const FlightCommand message{command.tick,command.value};
    FlightCommand received;
    link->reply(&message, &received, sizeof message);
    latest = Sample<RateSetpoint>{int(received.tick),received.setpoint};
    ++counts.commands;
}

} // namespace robots
