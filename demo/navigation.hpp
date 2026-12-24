#pragma once

#include "survey.hpp"
#include <vector>

namespace demo {

// Local occupancy at crossing height, built solely from estimated poses
// and range samples. The pilot and host each maintain their own copy.
class Navigation {
public:
    void observe(sim::Vec3 position, sim::Quat orientation, const robots::LidarScan& scan);
    bool clear(sim::Vec3 a, sim::Vec3 b) const;
    struct Route {
        sim::Vec3 step, goal;
        double weight;
    };
    std::vector<Route> routes(sim::Vec3 start) const;

private:
    enum Cell : unsigned char { unknown, open, wall };
    std::vector<Cell> cells;
    bool fits(int index) const;
    double frontier(int index) const;
};

} // namespace demo
