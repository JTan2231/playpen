#pragma once

#include "survey.hpp"
#include <algorithm>
#include <vector>

namespace demo {

// Placement of the launch marker and quad in the simulator's world.
constexpr sim::Vec3 roomPad{-roomRadiusX, 0, 0};
constexpr sim::Vec3 roomStart{roomPad.x, roomPad.y, robots::Quadcopter::halfHeight};
constexpr double wallThickness = 0.12;

// Footprints include the walls. Adjacent spaces meet at a shared plane.
struct Space {
    sim::Vec3 center, half;
    bool hall;
};

struct Door {
    std::size_t a, b;
    int axis, sign; // From a to b, centered on both sides.
    double width, height;
};

struct Wall {
    std::size_t obstacle, space;
    int axis, sign; // Outward normal from the owning space.
};

struct IndoorLayout {
    // Launch room, main hallway, far room, then the random branches.
    std::vector<Space> spaces;
    std::vector<Door> doors;
    std::vector<Wall> walls;
    // Obstacles are one floor per space, then ceilings, walls and cartons.
    std::size_t firstBox = 0;

    std::size_t hallCount() const {
        return std::count_if(spaces.begin(),spaces.end(),[](const Space& s) { return s.hall; });
    }
};

IndoorLayout makeIndoor(const Room& room, std::vector<sim::Box>& obstacles);

} // namespace demo
