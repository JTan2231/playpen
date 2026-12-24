#pragma once

#include "../physics/math.hpp"
#include <array>
#include <set>
#include <vector>

namespace demo {

// Only reconstructed surfaces have a discovery history. The camera pose
// and every sample are expressed relative to the launch marker.
class Discovery {
public:
    void beginView(sim::Vec3 origin, sim::Quat view);
    void observe(sim::Vec3 point, int axis, int sign);
    int score(sim::Vec3 origin, sim::Quat view) const;
    int learned() const { return newSamples; }
    std::size_t total() const { return seen.size(); }

private:
    struct Surface {
        sim::Vec3 point;
        int axis, sign;
        bool visible(sim::Vec3 origin, sim::Quat view) const;
    };
    std::set<std::array<int,4>> seen; // Voxel coordinates and signed face.
    std::vector<Surface> recent;
    int newSamples = 0;
};

} // namespace demo
