#pragma once

#include "scene.hpp"
#include "raster.hpp"

namespace demo {

class Renderer {
public:
    explicit Renderer(const Scene& scene);
    const Color* frame(const Scene& scene, const Scene* healthy = nullptr,
                       const NetworkStats* network = nullptr);

private:
    Raster raster;
    std::vector<Sample> saved;
    std::vector<Color> background, pixels;
};

} // namespace demo
