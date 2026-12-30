#include "network.hpp"
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace robots {

ScanNode::ScanNode(CameraMount lens, double minGain, int cameraPeriod)
    : scan(lens,localStart), lens(lens), cameraPeriod(cameraPeriod), search(minGain) {}

std::optional<Sample<Motors>> ScanNode::receive(const QuadPacket& packet) {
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
    // Wait for both streams before starting control. Between exposures
    // each fresh IMU reading still needs a new stabilizing command.
    if (!scan.frames()) return std::nullopt;

    const auto position = navigation.track(state.position);
    // Plan from the latest observations when the drone reaches a waypoint.
    if (survey.legDue(tick)) {
        // Start each new leg where the planner located the quad, including
        // after a turn. Only a larger miss is evidence of an obstruction.
        if (survey.passes > 1 && position) {
            if (length(*position-survey.to.position) >= 2*Navigation::resolution)
                navigation.missed(*position,survey.to.position);
            survey.to.position = *position;
        }
        std::optional<Viewpoint> next;
        if (position && survey.returnStart < 0)
            next = search.nextView({*position,survey.to.yaw},lens,navigation,history);
        survey.nextLeg(tick,position,next,navigation,cameraPeriod);
    }
    // Ease map corrections into the reference over 250 ms. Stabilization
    // uses the local visual-inertial estimate at the current IMU tick.
    const double blend = 1-std::exp(-dt/0.25);
    const auto& map = scan.alignment();
    controlFrame.offset += blend*(map.offset-controlFrame.offset);
    controlFrame.yaw += blend*(map.yaw-controlFrame.yaw);
    auto target = survey.target(tick);
    if (target) {
        const auto q = controlFrame.rotation();
        target->position = q.inverseRotate(target->position-controlFrame.offset);
        target->velocity = q.inverseRotate(target->velocity);
        target->acceleration = q.inverseRotate(target->acceleration);
        target->yaw -= controlFrame.yaw;
    }
    return Sample<Motors>{tick,stabilize(scan.odometry(),packet.motion->value,target)};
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
struct MotorCommand {
    std::int64_t tick;
    Motors speeds;
};
static_assert(std::is_trivially_copyable_v<ImuReading> && sizeof(ImuReading) == 6*sizeof(double));
static_assert(std::is_trivially_copyable_v<MotorCommand> && sizeof(MotorCommand) == 8 + 4*sizeof(double));

} // namespace

RoomNetwork::RoomNetwork(WifiSettings wifi, ScanNode host, int imuPeriod)
    : wifi(wifi), receiver(std::move(host)), imuPeriod(imuPeriod) {}

double RoomNetwork::radioWatts() const {
    // Average the cost of streaming over each capture interval. A radio
    // with no matching host still listens, unless explicitly disabled.
    if (!wifi.quadNetwork) return 0;
    constexpr double listen = 0.25, video = 1.5, motion = 0.15, commands = 0.10;
    if (!link) return listen;
    return listen + (wifi.publishCamera ? video : 0) + (wifi.publishImu ? motion : 0)
           + (latest ? commands : 0);
}

void RoomNetwork::step(int tick, const Sample<ImuReading>& motionSample, const Sample<RgbFrame>& frame) {
    if (!wifi.connected() || tick <= lastTick) return;
    if (!link) link.emplace();
    lastTick = tick;
    // A setpoint is valid only until the next scheduled IMU reading.
    if (latest && tick-latest->tick >= imuPeriod) latest.reset();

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

void RoomNetwork::reply(const Sample<Motors>& command) {
    const MotorCommand message{command.tick,command.value};
    MotorCommand received;
    link->reply(&message, &received, sizeof message);
    latest = Sample<Motors>{int(received.tick),received.speeds};
    ++counts.commands;
}

} // namespace robots
