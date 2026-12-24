#pragma once

#include "../robots/camera.hpp"
#include "../robots/imu.hpp"
#include "../robots/vehicles.hpp"
#include "scenarios.hpp"
#include <optional>

namespace demo {

constexpr double startLine = 1.45;
constexpr double bend = 2.05, straight = 4.8;
constexpr double lap = 2*straight + 2*sim::pi*bend;
constexpr sim::Vec3 pad{-2.35, 0, 0};
constexpr double roomRadiusX = 3.4, roomRadiusY = 1.85, roomHeight = 2.0;
constexpr int orbitStart = ticksAt(3200), orbitEnd = ticksAt(20000);
constexpr int orbitTicks = orbitEnd - orbitStart, decisionTick = ticksAt(19000);
constexpr int maxOrbits = 6;
constexpr std::uint32_t centerDash = 0xe2eaee, padMark = 0x08dfcd;
constexpr double markRadius = 0.69;
sim::Vec3 course(double distance);
double courseProgress(double distance, sim::Vec3 rear);

inline const robots::Stream<robots::ImuReading> imu{"imu"};
inline const robots::Stream<robots::RgbFrame> camera{"camera"};
inline const robots::CameraMount roverLens{{0.46,0,0.12}, sim::Quat::axisAngle({0,1,0},sim::pi/12)};
inline const robots::CameraMount quadLens{{0,0.04,-0.06}, sim::Quat::axisAngle({0,1,0},sim::pi/2)};
inline robots::CameraMount roomLens(double degrees) {
    return {quadLens.offset, sim::Quat::axisAngle({0,1,0},degrees*sim::pi/180)};
}

// Each controller maintains its own estimate from its robot's observations.
inline const sim::Vec3 roverStart = course(startLine) +
    sim::Vec3{robots::Rover::axle, 0, robots::Rover::rideHeight};
constexpr sim::Vec3 quadStart{pad.x, pad.y, robots::Quadcopter::halfHeight};
// The room pilot and host use the launch marker as their local origin.
constexpr sim::Vec3 localStart{0, 0, robots::Quadcopter::halfHeight};

struct Estimate {
    sim::Vec3 position, velocity{};
    sim::Quat orientation{};
    int tick = 0, frameTick = -1;
    void update(const robots::Sample<robots::ImuReading>& sample);
};

struct DriveCommand {
    robots::Motors torque;
    double steering;
};

struct Driver {
    Estimate state{roverStart};
    double distance = 0;
    DriveCommand drive(const robots::Streams& sensors);
};

enum class ScanAction : std::uint8_t { survey, repeat, land };

// Survey offsets or an end-of-orbit command, dated by the source exposure.
struct ScanHint {
    int tick;
    double climb, yaw; // metres, radians
    ScanAction action = ScanAction::survey;
};

struct Pilot {
    Estimate state;
    bool room;
    robots::CameraMount lens;
    double yawOffset = 0;
    int orbits = 1;
    bool landingCommand = false;

    Pilot(bool room = false, robots::CameraMount lens = quadLens)
        : state{room ? localStart : quadStart}, room(room), lens(lens) {}
    robots::Motors fly(const robots::Sample<robots::ImuReading>& motion,
                       const robots::Sample<robots::RgbFrame>& image,
                       const std::optional<ScanHint>& hint = {});
};

} // namespace demo
