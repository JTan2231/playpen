#pragma once

#include "setup.hpp"
#include <algorithm>
#include <vector>
#include <cassert>

namespace simulation {

struct Scene {
    static constexpr int hz = robots::tickRate, duration = 24;
    static constexpr double dt = 1.0 / hz;

    sim::World world;
    environments::IndoorLayout indoor;
    robots::CameraAppearance appearance;
    std::optional<robots::RoverRobot> rover;
    robots::QuadRobot quad;
    std::optional<robots::RoomNetwork> network;
    int ticks = 0;
    double distance = 0;
    std::size_t currentSpace = 0;

    std::optional<Scenario> scenario;

    explicit Scene(const Scenario* scenario = nullptr);
    explicit Scene(const Setup& setup);
    double time() const { return ticks * dt; }
    bool guided() const { return network && network->host().guided(); }
    int passes() const { return guided() ? network->host().route().passes : 1; }
    bool returning() const { return guided() && network->host().route().returnStart >= 0; }
    int returnDuration() const {
        if (!returning()) return 0;
        const auto& route = network->host().route();
        return route.descentTick() - route.returnStart;
    }
    int endTick() const {
        return duration*hz + (guided() ? network->host().route().descentTick() - robots::orbitEnd : 0);
    }
    bool blocked() const { return guided() && network->host().route().blocked; }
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
    Scene(const Setup& setup, environments::Map map);
    std::vector<bool> visited;
    std::size_t quadIndex() const { return hasRover() ? 1 : 0; }
    void sampleSensors();
    void recordVisit();
};

} // namespace simulation
