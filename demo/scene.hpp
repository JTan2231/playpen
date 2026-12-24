#pragma once

#include "control.hpp"
#include "scenarios.hpp"

namespace demo {

struct Scene {
    static constexpr int hz = tickRate, duration = 24;
    static constexpr double dt = 1.0 / hz;

    sim::World world;
    robots::Rover rover;
    robots::Quadcopter quad;
    int ticks = 0;
    double distance = 0;

    const Scenario* scenario;

    explicit Scene(const Scenario* scenario = nullptr);
    double time() const { return ticks * dt; }
    const sim::Body& car() const { return world.bodies[0]; }
    const sim::Body& drone() const { return world.bodies[1]; }
    double tiltDegrees() const {
        const double up = drone().orientation.rotate({0,0,1}).z;
        return std::acos(std::clamp(up,-1.0,1.0))*180/sim::pi;
    }
    void step();

private:
    Driver driver;
    Pilot pilot;
    void sampleSensors();
};

} // namespace demo
