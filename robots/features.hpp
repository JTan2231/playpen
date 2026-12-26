#pragma once

#include "camera.hpp"
#include <array>
#include <vector>

namespace robots {

// Pixel centers use the same coordinates as Camera::ray.
struct Feature {
    unsigned id;
    double x, y;
};

class FeatureTracker {
public:
    // Rotate a ray from the preceding camera's axes into the current camera's.
    const std::vector<Feature>& track(const RgbFrame& image, sim::Quat previousToCurrent);

private:
    using Pyramid = std::array<std::vector<float>,4>;
    Pyramid previous;
    std::vector<Feature> features;
    unsigned nextId = 1;

    static bool follow(const Pyramid& from, const Pyramid& to, sim::Quat rotation,
                       Feature& point);
    void replenish(const std::vector<float>& half);
};

} // namespace robots
