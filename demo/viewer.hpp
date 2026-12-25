#pragma once

#include "../robots/splat.hpp"
#include "color.hpp"
#include "window.hpp"
#include <optional>
#include <vector>

namespace demo {

using robots::Gaussian;

class SplatViewer {
public:
    explicit SplatViewer(std::vector<Gaussian> splats,
                         const char* emptyMessage = "NO SURFACES RECONSTRUCTED",
                         std::optional<std::size_t> discoveries = {});
    bool update(const ViewInput& input);
    const Color* frame();
    static void preview(std::vector<Color>& pixels, int w, int h, const std::vector<Gaussian>& model);

private:
    struct View {
        sim::Vec3 target;
        double azimuth = sim::pi/12, elevation = 0.7, scale = 1;
        bool fit(const std::vector<Gaussian>& model, int w, int h);
        void render(const std::vector<Gaussian>& model, Color* pixels, int w, int h, int margin) const;
    } home, view;
    std::vector<Gaussian> model;
    std::vector<Color> background, pixels;
};

} // namespace demo
