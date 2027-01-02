#pragma once

#include "../physics/math.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace environments {

// Local metres, x east and y north from the SW corner in UTM 11N.
// All world z coordinates are NAVD88 metres, including bridge decks and roofs.
struct City {
    static constexpr int west = 377000, south = 3767000;
    static constexpr int width = 16000, height = 18000;
    static constexpr int cols = width / 4 + 1, rows = height / 4 + 1;

    struct Building {
        int tone;
        double roof, height;
        sim::Vec3 center;
        double radius;
        std::vector<sim::Vec3> corners; // At the foot of the walls
        std::vector<std::uint16_t> ends, triangles; // Exclusive ring ends and roof indices
    };
    enum Surface {
        city, commercial, industrial, yard, park, scrub, forest, soil, parking, pitch,
        water, stream, path, driveway, street, avenue, highway, rail, channel
    };
    struct Way {
        Surface surface;
        double width;
        bool bridge;
        std::vector<sim::Vec3> points;
    };
    struct Label {
        sim::Vec3 point;
        int rank;
        std::string text;
    };
    struct Tree {
        std::uint16_t x, y, decimetres;
    };
    struct Face {
        sim::Vec3 a, b, c;
        std::uint32_t color;
    };

    explicit City(const char* path);
    double elevation(double x, double y) const;

    std::vector<std::int16_t> dem; // 4 m vertex grid in decimetres
    std::vector<std::uint8_t> cover; // 2 m cells, low 5 bits = Surface
    static constexpr int shadow = 32, canopy = 64;
    std::vector<Tree> trees;
    std::vector<Way> ways;
    std::vector<Label> labels;
    std::vector<Building> buildings;
    std::vector<Face> landmarks;
};

} // namespace environments
