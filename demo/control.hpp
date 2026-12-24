#pragma once

#include "../robots/camera.hpp"
#include "../robots/imu.hpp"
#include "../robots/vehicles.hpp"
#include "navigation.hpp"
#include "survey.hpp"
#include <optional>
#include <vector>

namespace demo {

constexpr double startLine = 1.45;
constexpr double bend = 2.05, straight = 4.8;
constexpr double lap = 2*straight + 2*sim::pi*bend;
constexpr sim::Vec3 pad{-2.35, 0, 0};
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

struct Pilot {
    Estimate state;
    bool room;
    robots::CameraMount lens;
    Viewpoint from, to;
    int passes = 1, returnStart = -1;
    bool landingCommand = false, unsafeHint = false;

    Pilot(bool room = false, robots::CameraMount lens = quadLens)
        : state{room ? localStart : quadStart}, room(room), lens(lens) {}
    int descentTick() const {
        return home.empty() ? orbitEnd + (passes-1)*passTicks : home.back().tick;
    }
    void nextLeg(const std::optional<ScanHint>& hint);
    robots::Motors fly(const robots::Sample<robots::ImuReading>& motion,
                       const robots::Sample<robots::RgbFrame>& image,
                       const std::optional<ScanHint>& hint = {},
                       const robots::Sample<robots::LidarScan>* ranges = nullptr);

private:
    Navigation navigation;
    int rangeTick = -1;
    std::vector<sim::Vec3> trail;
    struct Stop { int tick; Viewpoint view; };
    std::vector<Stop> home;
    void planReturn();
};

} // namespace demo
