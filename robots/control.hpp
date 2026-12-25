#pragma once

#include "navigation.hpp"
#include "sensors.hpp"
#include "vehicles.hpp"
#include <functional>
#include <optional>
#include <utility>
#include <vector>

namespace robots {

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
Motors stabilize(const Estimate& state, const ImuReading& reading,
                 const std::optional<Target>& target);

// Only a scripted flight uses a known landing marker and trajectory.
struct FlightPlan {
    Vec3 start;
    Marking pad;
    std::function<std::optional<Target>(double)> trajectory;
};

struct Pilot {
    FlightPlan plan;
    Estimate state{plan.start};

    Motors fly(const Sample<ImuReading>& motion, const Sample<RgbFrame>* image,
               const CameraMount& lens, const std::optional<Target>& target);
};

// Survey coordinates are relative to the drone's launch point.
constexpr Vec3 localStart{0, 0, Quadcopter::halfHeight};
std::optional<Target> surveyFlight(double t);

// The host inserts survey legs between the opening survey and descent.
struct SurveyRoute {
    SurveyRoute(SurveyStart opening = SurveyStart::orbit) : opening(opening) {}

    SurveyStart opening;
    Viewpoint from, to;
    int passes = 1, returnStart = -1;
    bool blocked = false, holding = false;

    int descentTick() const {
        return returnStart < 0 ? orbitEnd + (passes-1)*passTicks : arrival;
    }
    bool legDue(int tick) const { return !finished && tick >= boundary; }
    void nextLeg(int tick, std::optional<Vec3> position, std::optional<Viewpoint> goal,
                 const Navigation& map, int cameraPeriod);
    std::optional<Target> target(int tick) const;

private:
    int boundary = orbitEnd, departure = 0, arrival = 0;
    bool finished = false;
    void planReturn(int tick, std::optional<Vec3> position, const Navigation& map, int cameraPeriod);
};

} // namespace robots
