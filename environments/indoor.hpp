#pragma once

#include "../physics/body.hpp"
#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

namespace environments {

constexpr double wallThickness = 0.12;

// Footprints include the walls. Adjacent spaces meet at a shared plane.
struct Space {
    sim::Vec3 center, half;
    bool hall;
    std::string name{};
    double trashLevel = 0;
};

struct Door {
    std::size_t a, b;
    int axis, sign; // From a to b, centered on the side of a.
    double width, height;
};

struct Wall {
    std::size_t obstacle, space;
    int axis, sign; // Outward normal from the owning space.
};

// One configured object, including all of its consecutive obstacle boxes.
struct Furniture {
    std::string name;
    sim::Vec3 origin;
    std::size_t first, count;
    int degrees = 0;
};

struct IndoorLayout {
    sim::Vec3 launchPad{-4.5,0,0};
    std::vector<Space> spaces;
    std::vector<Door> doors;
    std::vector<Wall> walls;
    std::vector<Furniture> furniture;
    // Obstacles are one floor per space, then ceilings, walls and contents.
    std::size_t firstBox = 0;
    double flatArea = 0, trashArea = 0; // Usable and covered apartment surfaces, in m².

    void enclose(std::vector<sim::Box>& obstacles);

    std::size_t hallCount() const {
        return std::count_if(spaces.begin(),spaces.end(),[](const Space& s) { return s.hall; });
    }
};

} // namespace environments
