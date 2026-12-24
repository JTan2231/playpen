#pragma once

#include "setup.hpp"
#include <algorithm>
#include <vector>
#include <cassert>

namespace demo {

struct Scene {
    static constexpr int hz = robots::tickRate, duration = 24;
    static constexpr double dt = 1.0 / hz;

    sim::World world;
    IndoorLayout indoor;
    robots::CameraAppearance appearance;
    std::optional<robots::RoverRobot> rover;
    robots::QuadRobot quad;
    int ticks = 0;
    double distance = 0;

    std::optional<Scenario> scenario;

    explicit Scene(const Scenario* scenario = nullptr);
    explicit Scene(const Setup& setup);
    double time() const { return ticks * dt; }
    int passes() const { return quad.nodes.pilot.passes; }
    bool returning() const { return quad.nodes.pilot.returnStart >= 0; }
    int returnDuration() const {
        const auto& pilot = quad.nodes.pilot;
        return returning() ? pilot.descentTick()-pilot.returnStart : 0;
    }
    int endTick() const { return duration*hz + quad.nodes.pilot.descentTick() - robots::orbitEnd; }
    bool landingCommand() const { return quad.nodes.pilot.landingCommand; }
    bool unsafeHint() const { return quad.nodes.pilot.unsafeHint; }
    std::size_t spacesVisited() const { return std::count(visited.begin(), visited.end(), true); }
    bool hasRover() const { return rover.has_value(); }
    const sim::Body& car() const { assert(hasRover()); return world.bodies.front(); }
    const sim::Body& drone() const { return world.bodies[quadIndex()]; }
    double tiltDegrees() const {
        const double up = drone().orientation.rotate({0,0,1}).z;
        return std::acos(std::clamp(up,-1.0,1.0))*180/sim::pi;
    }
    void step();

private:
    Scene(const Setup& setup, Map map);
    std::vector<bool> visited;
    std::size_t quadIndex() const { return hasRover() ? 1 : 0; }
    void sampleSensors();
    void recordVisit();
};

} // namespace demo
