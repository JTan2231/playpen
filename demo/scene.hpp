#pragma once

#include "control.hpp"
#include "scenarios.hpp"
#include <cassert>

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
    bool hasRover() const { return !scenario || !scenario->room; }
    const sim::Body& car() const { assert(hasRover()); return world.bodies.front(); }
    const sim::Body& drone() const { return world.bodies[quadIndex()]; }
    double tiltDegrees() const {
        const double up = drone().orientation.rotate({0,0,1}).z;
        return std::acos(std::clamp(up,-1.0,1.0))*180/sim::pi;
    }
    void step(const std::optional<ScanHint>& hint = {});

private:
    Driver driver;
    Pilot pilot;
    std::size_t quadIndex() const { return hasRover() ? 1 : 0; }
    void sampleSensors();
};

} // namespace demo
