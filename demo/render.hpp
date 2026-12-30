#pragma once

#include "../graphics/raster.hpp"
#include "../simulation/scene.hpp"
#include <optional>

namespace demo {

using graphics::Color;
using simulation::Scene;

class Renderer {
public:
    explicit Renderer(const Scene& scene);
    void refreshFurniture(const Scene& scene);
    const Color* frame(const Scene& scene, std::optional<std::size_t> selected = {});
    void showPlan() { expanded = showGrid = false; }
    void resetView() { showPlan(); scanPixels.clear(); }
    void swapViews() { expanded = !expanded; }
    void toggleMap() { showGrid = !showGrid; }
    void togglePoints() { showPoints = !showPoints; scanPixels.clear(); }
    bool points() const { return showPoints; }

private:
    graphics::Raster raster;
    std::vector<graphics::Sample> room, saved;
    std::vector<Color> background, pixels;

    bool expanded = false, showGrid = false, showPoints = false;
    int scanTick = -1, refreshTick = -1;
    std::size_t scanCount = 0;
    std::vector<Color> scanPixels;
    void indoorViews(const Scene& scene);
};

} // namespace demo
