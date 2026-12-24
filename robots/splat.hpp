#pragma once

#include "color.hpp"
#include "../physics/math.hpp"

namespace robots {

// A thin 3D Gaussian with equal standard deviations along both tangents.
struct Gaussian {
    sim::Vec3 center, normal;
    double sigma;
    Color color;
    double opacity;
};

} // namespace robots
