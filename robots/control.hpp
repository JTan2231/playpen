#pragma once

#include "navigation.hpp"
#include "sensors.hpp"
#include "vehicles.hpp"
#include <functional>
#include <optional>
#include <utility>
#include <vector>

namespace robots {

struct Estimate {
    Vec3 position, velocity{};
    sim::Quat orientation{};
    int tick = 0, frameTick = -1;
    void update(const Sample<ImuReading>& sample);
};

// A painted line at a known radius from a segment (a point for a ring).
struct Marking {
    std::uint32_t color;
    Vec3 center;
    double radius, halfLength = 0;
};

struct DrivePlan {
    Vec3 start;
    Marking lane;
    std::function<Vec3(double)> path; // Rear axle position at distance along the path.
    double startLine, distance;
    int launchTick;

    Vec3 tangent(double s) const;
    double progress(double previous, Vec3 rear) const;
};

struct DriveCommand {
    Motors torque;
    double steering;
};

struct Driver {
    DrivePlan plan;
    Estimate state{plan.start};
    double distance = 0;
    void observe(int tick, const Sensors& sensors);
    DriveCommand command(const Sensors& sensors);
};

// Flight references are expressed in the pilot's estimated coordinates.
// An empty target stops the motors.
struct Target { Vec3 position, velocity, acceleration; double yaw, yawRate; };
struct Waypoint { double t; Vec3 p; double yaw; };
Target transit(double t, const Waypoint& a, const Waypoint& z);

struct FlightPlan {
    Vec3 start;
    Marking pad;
    std::function<std::optional<Target>(double)> trajectory;
    SurfaceModel surfaces{};
};

// Guided pilot and host both use the launch marker as their origin.
constexpr Vec3 localStart{0, 0, Quadcopter::halfHeight};

struct Pilot {
    FlightPlan plan;
    bool guided;
    Estimate state{plan.start};
    Viewpoint from, to;
    int passes = 1, returnStart = -1;
    bool landingCommand = false, unsafeHint = false;

    Pilot(FlightPlan plan, bool guided) : plan(std::move(plan)), guided(guided) {}
    int descentTick() const {
        return home.empty() ? orbitEnd + (passes-1)*passTicks : home.back().tick;
    }
    Motors fly(const Sample<ImuReading>& motion, const Sample<RgbFrame>& image,
               const SensorConfig& sensors, const std::optional<ScanHint>& hint = {});

private:
    Navigation navigation{plan.surfaces};
    std::vector<Vec3> trail;
    struct Stop { int tick; Viewpoint view; };
    std::vector<Stop> home;
    void planReturn(int cameraPeriod);
    void nextLeg(int boundary, int cameraPeriod, const std::optional<ScanHint>& hint);
};

} // namespace robots
