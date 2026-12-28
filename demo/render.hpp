#pragma once

#include "scene.hpp"
#include "raster.hpp"

namespace demo {

class Renderer {
public:
    explicit Renderer(const Scene& scene);
    const Color* frame(const Scene& scene, const Scene* healthy = nullptr);
    void swapViews() { expanded = !expanded; }
    void toggleMap() { showGrid = !showGrid; }
    void togglePoints() { showPoints = !showPoints; scanPixels.clear(); }
    bool points() const { return showPoints; }

private:
    Raster raster;
    std::vector<Sample> saved;
    std::vector<Color> background, pixels;

    bool expanded = false, showGrid = false, showPoints = false;
    int scanTick = -1, refreshTick = -1;
    std::size_t scanCount = 0;
    std::vector<Color> scanPixels;
    void indoorViews(const Scene& scene);
};

} // namespace demo
