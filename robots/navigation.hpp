#pragma once

#include "splat.hpp"
#include "survey.hpp"
#include <vector>

namespace robots {

// A travel map derived from the estimated flight path and triangulated observations.
class Navigation {
public:
    void track(sim::Vec3 position);
    void observe(sim::Vec3 origin, const std::vector<SurfacePoint>& points);
    bool clear(sim::Vec3 a, sim::Vec3 b) const;
    struct Route {
        sim::Vec3 step, goal, direction;
        double weight;
        sim::Vec3 opening() const;
    };
    std::vector<Route> routes(sim::Vec3 start) const;

private:
    struct Cell {
        signed char score = 0;
        signed char vote = 0; // One vote per keyframe, independent of pixel density.
    };
    std::vector<Cell> cells;
    bool fits(int index) const;
    int frontier(int index, int step) const;
};

} // namespace robots
