#pragma once

#include "../physics/body.hpp"
#include "../robots/navigation.hpp"
#include <array>
#include <algorithm>
#include <cstdint>
#include <vector>

namespace demo {

// Known floor paint for visual navigation.
constexpr std::uint32_t roomFloor = 0xc5d1d8, roomSeam = 0x92a5b3;
constexpr std::uint32_t hallFloor = 0x92bdbd, hallSeam = 0x638c92;

// Cartons always sit below the crossing height.
constexpr double maxCartonHeight = 1.4;
constexpr std::array<std::uint32_t,3> cartonColors[] = {
    {0x986343,0xc38654,0xefb477}, {0x4b7092,0x6795bc,0x9bc6e9},
    {0xaf8153,0xd3a571,0xf2cf96}, {0xa5573e,0xd47450,0xff986d},
    {0x577a76,0x74a59d,0x9cd2c4}
};

inline const robots::SurfaceModel indoorSurfaces = [] {
    robots::SurfaceModel surfaces{{roomFloor, hallFloor, roomSeam, hallSeam}, {}, maxCartonHeight};
    for (const auto& colors : cartonColors) surfaces.low.push_back(colors[2]);
    return surfaces;
}();

// Placement of the launch marker in the simulator's world.
constexpr sim::Vec3 roomPad{-robots::roomRadiusX, 0, 0};
constexpr double wallThickness = 0.12;

struct Map;

struct IndoorSource {
    std::uint32_t seed = 1;
    unsigned spaces = 0; // Zero draws a random total, including hallways.
    static constexpr unsigned minSpaces = 3, maxSpaces = 12;
    static constexpr double maxSpaceSide = 8; // Metres along either floor axis.

    Map operator()() const;
};

// Footprints include the walls. Adjacent spaces meet at a shared plane.
struct Space {
    sim::Vec3 center, half;
    bool hall;
    const char* name = "";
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

struct IndoorLayout {
    // Launch room, main hallway, opposite room, then any branches.
    std::vector<Space> spaces;
    std::vector<Door> doors;
    std::vector<Wall> walls;
    // Obstacles are one floor per space, then ceilings, walls and contents.
    std::size_t firstBox = 0;
    std::uint32_t seed = 1; // Surface patterns for this layout.

    void enclose(std::vector<sim::Box>& obstacles);

    std::size_t hallCount() const {
        return std::count_if(spaces.begin(),spaces.end(),[](const Space& s) { return s.hall; });
    }
};

IndoorLayout makeIndoor(const IndoorSource& source, std::vector<sim::Box>& obstacles);

} // namespace demo
