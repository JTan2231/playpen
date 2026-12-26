#pragma once

#include "splat.hpp"
#include "survey.hpp"
#include <vector>

namespace robots {

// The occupied layer mirrors the online Gaussian map. Only observations
// made from a specific camera pose and the flown path establish free space.
class Navigation {
public:
    static constexpr double resolution = 0.125;
    enum class Occupancy { unknown, blocked, margin, clear, flown };
    Occupancy occupancy(sim::Vec3 point) const;
    // Returns the current cell center at survey height, if in the flight band.
    std::optional<sim::Vec3> track(sim::Vec3 position);
    void observe(int tick, sim::Vec3 origin, const std::vector<GaussianUpdate>& changes);
    bool clear(sim::Vec3 a, sim::Vec3 b) const;
    struct Route {
        sim::Vec3 step, goal, direction;
        double weight;
        sim::Vec3 opening() const;
    };
    std::vector<Route> routes(sim::Vec3 start) const;
    std::vector<sim::Vec3> pathHome(sim::Vec3 start) const;

private:
    struct Cell {
        int obstacles = 0, walls = 0;
        unsigned char views = 0, rays = 0;
        bool flown = false, endpoint = false;

        // Two overlapping splats or a single three-view splat confirm a
        // flight-band obstacle. Extrapolating a low wall needs a cluster.
        bool blocked() const { return obstacles >= 2 || (walls >= 3 && !flown); }
        bool open() const { return !blocked() && (flown || views >= 2); }
    };
    std::vector<Cell> cells;
    int lastTick = -1;
    void project(const Gaussian& g, int views, int change);
    void trace(sim::Vec3 origin, sim::Vec3 hit, std::vector<int>& touched);
    bool fits(int index) const;
    int frontier(int index, int step) const;
};

} // namespace robots
