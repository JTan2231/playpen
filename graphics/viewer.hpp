#pragma once

#include "../robots/splat.hpp"
#include "color.hpp"
#include "window.hpp"
#include <csignal>
#include <optional>
#include <vector>

namespace graphics {

using robots::Gaussian;

class SplatViewer {
public:
    explicit SplatViewer(std::vector<Gaussian> splats,
                         const char* emptyMessage = "NO SURFACES RECONSTRUCTED",
                         std::optional<std::size_t> discoveries = {}, bool points = false);
    SplatViewer(std::vector<Gaussian> cloud, std::size_t cameraFrames);
    void inspect(Window& window, const volatile std::sig_atomic_t* quit = nullptr);
    bool update(const ViewInput& input);
    const Color* frame();
    static void preview(std::vector<Color>& pixels, int w, int h, const std::vector<Gaussian>& model,
                        bool points = false);

private:
    struct View {
        sim::Vec3 target;
        double azimuth = sim::pi/12, elevation = 0.7, scale = 1;
        bool fit(const std::vector<Gaussian>& model, int w, int h, bool allCenters);
        void render(const std::vector<Gaussian>& model, Color* pixels, int w, int h, int margin,
                    bool points) const;
    } view;
    void reset();
    double homeScale = 1;
    std::vector<Gaussian> model;
    std::vector<Color> background, pixels;
    bool showPoints, pointCloud = false;
};

} // namespace graphics
