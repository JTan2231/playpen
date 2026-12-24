#pragma once

#include "control.hpp"
#include "indoor.hpp"
#include "scenarios.hpp"
#include <bitset>
#include <cassert>

namespace demo {

struct Scene {
    static constexpr int hz = tickRate, duration = 24;
    static constexpr double dt = 1.0 / hz;

    sim::World world;
    IndoorLayout indoor;
    robots::Rover rover;
    robots::Quadcopter quad;
    int ticks = 0;
    double distance = 0;

    const Scenario* scenario;

    explicit Scene(const Scenario* scenario = nullptr);
    double time() const { return ticks * dt; }
    int passes() const { return pilot.passes; }
    bool returning() const { return pilot.returnStart >= 0; }
    int returnDuration() const { return returning() ? pilot.descentTick()-pilot.returnStart : 0; }
    int endTick() const { return duration*hz + pilot.descentTick() - orbitEnd; }
    bool landingCommand() const { return pilot.landingCommand; }
    bool unsafeHint() const { return pilot.unsafeHint; }
    std::size_t spacesVisited() const { return visited.count(); }
    bool hasRover() const { return !scenario || !scenario->room; }
    const sim::Body& car() const { assert(hasRover()); return world.bodies.front(); }
    const sim::Body& drone() const { return world.bodies[quadIndex()]; }
    double tiltDegrees() const {
        const double up = drone().orientation.rotate({0,0,1}).z;
        return std::acos(std::clamp(up,-1.0,1.0))*180/sim::pi;
    }
    void step(const std::optional<ScanHint>& hint = {});

private:
    std::bitset<Room::maxSpaces> visited;
    Driver driver;
    Pilot pilot;
    std::size_t quadIndex() const { return hasRover() ? 1 : 0; }
    void sampleSensors();
};

} // namespace demo
