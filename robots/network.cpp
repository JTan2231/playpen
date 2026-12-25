#include "network.hpp"
#include <cstdint>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace robots {

ScanNode::ScanNode(CameraMount lens, const SurfaceModel& surfaces)
    : scan(lens,surfaces), lens(lens) {}

ScanNode::ScanNode(const SensorConfig& sensors, FlightPlan plan, double minGain)
    : scan(sensors.lens,plan.surfaces,plan.opening), lens(sensors.lens), cameraPeriod(sensors.cameraPeriod),
      pilot(Pilot{std::move(plan)}), survey(pilot->plan.opening), search(minGain,pilot->plan.opening) {}

std::optional<Sample<Motors>> ScanNode::receive(const QuadPacket& packet) {
    if (!packet.motion || packet.motion->tick <= lastMotion) return std::nullopt;
    const int tick = packet.motion->tick;
    if (packet.image && packet.image->tick != tick) return std::nullopt;
    lastMotion = tick;

    const auto* image = packet.image ? &*packet.image : nullptr;
    const auto keyframe = scan.read(*packet.motion,image);
    if (image) currentScore = scan.viewScore();
    // Wait for both streams before starting control. Between exposures
    // each fresh IMU reading still needs a new stabilizing command.
    if (!pilot || !scan.frames()) return std::nullopt;

    if (keyframe) search.observe(*keyframe,scan.discovery().learned());
    search.update(tick);
    // Pick a view on approach or, after a panorama, from the completed scan.
    // Check the route against the latest map again when the leg starts.
    const bool due = survey.legDue(tick);
    if ((image || due) && !next && survey.planning(tick) &&
        search.reason() == SurveySearch::Stop::none)
        next = scan.nextView(survey.to);
    if (due) {
        survey.nextLeg(tick,next,scan.map(),cameraPeriod);
        next.reset();
    }
    const auto target = survey.target(tick,pilot->plan);
    return Sample<Motors>{tick,pilot->fly(*packet.motion,image,lens,target)};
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

RoomNetwork::RoomNetwork(WifiSettings wifi, CameraMount lens, const SurfaceModel& surfaces)
    : RoomNetwork(wifi,ScanNode(lens,surfaces),1) {}

RoomNetwork::RoomNetwork(WifiSettings wifi, const SensorConfig& sensors, FlightPlan plan, double minGain)
    : RoomNetwork(wifi,ScanNode(sensors,std::move(plan),minGain),sensors.imuPeriod) {}

RoomNetwork::RoomNetwork(WifiSettings wifi, ScanNode host, int imuPeriod)
    : wifi(wifi), receiver(std::move(host)), imuPeriod(imuPeriod) {
    if (wifi.connected()) link.emplace();
}

void RoomNetwork::step(int tick, const Streams& sensors) {
    if (!link || tick <= lastTick) return;
    lastTick = tick;
    // A setpoint is valid only until the next scheduled IMU reading.
    if (latest && tick-latest->tick >= imuPeriod) latest.reset();

    Capture capture{tick, 0};
    if (wifi.publishImu && sensors.latest(imu).tick == tick) capture.streams |= motion;
    if (wifi.publishCamera && sensors.latest(camera).tick == tick) capture.streams |= image;
    if (!capture.streams) return;

    Capture received;
    link->upload(&capture, &received, sizeof capture);
    QuadPacket packet;
    if (received.streams & motion) {
        auto& sample = packet.motion.emplace();
        sample.tick = received.tick;
        link->upload(&sensors.latest(imu).value, &sample.value, sizeof sample.value);
        ++counts.imu;
    }
    if (received.streams & image) {
        auto& sample = packet.image.emplace();
        sample.tick = received.tick;
        const auto& pixels = sensors.latest(camera).value.pixels;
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
