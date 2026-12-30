#pragma once

#include "imu.hpp"
#include "navigation.hpp"
#include "vehicles.hpp"
#include <optional>

namespace robots {

// Flight references use the host's estimated coordinates.
// An empty target stops the motors.
struct Target { Vec3 position, velocity, acceleration; double yaw, yawRate; };
Motors stabilize(const Estimate& state, const ImuReading& reading,
                 const std::optional<Target>& target);

// Survey coordinates are relative to the drone's launch point.
constexpr Vec3 localStart{0, 0, Quadcopter::halfHeight};

// The host inserts survey legs between the opening survey and descent.
struct SurveyRoute {
    Viewpoint from, to;
    int passes = 1, returnStart = -1;
    bool blocked = false, holding = false;

    int descentTick() const {
        return returnStart < 0 ? panoramaEnd + (passes-1)*passTicks : arrival;
    }
    bool legDue(int tick) const { return !finished && tick >= boundary; }
    void nextLeg(int tick, std::optional<Vec3> position, std::optional<Viewpoint> goal,
                 const Navigation& map, int cameraPeriod);
    std::optional<Target> target(int tick) const;

private:
    int boundary = panoramaEnd, departure = 0, arrival = 0;
    bool finished = false;
    void planReturn(int tick, std::optional<Vec3> position, const Navigation& map, int cameraPeriod);
};

} // namespace robots
