#pragma once

#include "survey.hpp"
#include "../robots/camera.hpp"
#include <vector>

namespace demo {

// The pilot and host each build a map from their own camera poses and RGB frames.
class Navigation {
public:
    void observe(sim::Vec3 origin, sim::Quat view, const robots::RgbFrame& image);
    bool empty() const { return cells.empty(); }
    bool clear(sim::Vec3 a, sim::Vec3 b) const;
    struct Route {
        sim::Vec3 step, goal, direction;
        double weight;
    };
    std::vector<Route> routes(sim::Vec3 start) const;

private:
    enum Cell : unsigned char { unknown, open, occluded };
    std::vector<Cell> cells;
    bool fits(int index) const;
    double frontier(int index, sim::Vec3& direction) const;
};

} // namespace demo
