#pragma once

#include "scenarios.hpp"
#include <functional>

namespace simulation {

// A setup pairs a map source with placements and robot factories. Each run
// gets a fresh map, its own sensor sources and independent controller state.
template<class Robot>
struct Spawn {
    sim::Vec3 position;
    std::function<Robot(const robots::CameraAppearance&)> build;
};

struct Setup {
    environments::MapSource map;
    Spawn<robots::QuadRobot> quad;
    std::optional<Spawn<robots::RoverRobot>> rover{};
    std::optional<Scenario> scenario{};
    std::function<robots::RoomNetwork()> network{};
};

Setup setupFor(const Scenario* scenario = nullptr, bool cameraOnly = false);

} // namespace simulation
