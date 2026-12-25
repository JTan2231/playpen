#pragma once

#include "color.hpp"
#include "../physics/math.hpp"

namespace robots {

struct SurfacePoint {
    sim::Vec3 point, normal;

    // A coarse orientation bucket keeps opposite sides of a voxel apart.
    // Projection and fusion use the full measured normal.
    int face() const {
        int k = std::abs(normal.x) > std::abs(normal.y) ? 0 : 1;
        if (std::abs(normal.z) > std::abs(normal[k])) k = 2;
        return 2*k + (normal[k] > 0);
    }
};

// A thin 3D Gaussian with equal standard deviations along both tangents.
struct Gaussian {
    sim::Vec3 center, normal;
    double sigma;
    Color color;
    double opacity;
};

} // namespace robots
