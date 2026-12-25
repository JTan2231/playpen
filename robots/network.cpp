#include "network.hpp"
#include <cstdint>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace robots {

ScanNode::ScanNode(CameraMount lens) : scan(lens), lens(lens) {}

ScanNode::ScanNode(CameraMount lens, SurveyStart opening, double minGain, int cameraPeriod)
    : scan(lens), lens(lens), cameraPeriod(cameraPeriod), navigation(std::in_place),
      survey(opening), search(minGain,opening) {}

std::optional<Sample<Motors>> ScanNode::receive(const QuadPacket& packet) {
    if (!packet.motion || packet.motion->tick <= lastMotion) return std::nullopt;
    const int tick = packet.motion->tick;
    if (packet.image && packet.image->tick != tick) return std::nullopt;
    lastMotion = tick;

    const auto* image = packet.image ? &*packet.image : nullptr;
    auto keyframe = scan.read(*packet.motion,image);
    // Only the controller measures altitude from the base of the drone.
    auto state = scan.estimate();
    state.position += localStart;
    if (keyframe) {
        keyframe->origin += localStart;
        history.beginView(keyframe->origin,keyframe->rotation);
        for (auto& sample : keyframe->points) {
            sample.point += localStart;
            history.observe(sample);
        }
        if (navigation) navigation->observe(keyframe->origin,keyframe->points);
    }
    if (image) currentScore = history.score(state.position + state.orientation.rotate(lens.offset),
                                           state.orientation*lens.rotation);
    // Wait for both streams before starting control. Between exposures
    // each fresh IMU reading still needs a new stabilizing command.
    if (!navigation || !scan.frames()) return std::nullopt;

    if (image) navigation->track(state.position);
    if (keyframe && !keyframe->points.empty()) search.observe(keyframe->tick,history.learned());
    search.update(tick);
    // Plan from the latest observations when the drone reaches a waypoint.
    if (survey.legDue(tick)) {
        std::optional<Viewpoint> next;
        if (search.reason() == SurveySearch::Stop::none)
            next = history.nextView(survey.to,lens,*navigation);
        survey.nextLeg(tick,next,*navigation,cameraPeriod);
    }
    return Sample<Motors>{tick,stabilize(state,packet.motion->value,survey.target(tick))};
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
    : wifi(wifi), receiver(std::move(host)), imuPeriod(imuPeriod) {
    if (wifi.connected()) link.emplace();
}

void RoomNetwork::step(int tick, const Sample<ImuReading>& motionSample, const Sample<RgbFrame>& frame) {
    if (!link || tick <= lastTick) return;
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
