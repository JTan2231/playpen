#pragma once

#include "streams.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

namespace robots {

struct RgbFrame {
    static constexpr int width = 640, height = 480;
    // Interleaved RGB8, row-major from the top left.
    std::vector<std::uint8_t> pixels = std::vector<std::uint8_t>(width*height*3);

    std::uint32_t pixel(int x, int y) const {
        const auto* p = &pixels[3*(y*width + x)];
        return (p[0] << 16) | (p[1] << 8) | p[2];
    }
};

// Body-relative pose. Local +X looks forward, +Y left and +Z up.
struct CameraMount {
    sim::Vec3 offset{};
    sim::Quat rotation{};
};

// Pre-shaded, two-sided world triangles replace the visual boxes from first onward.
struct ObstacleMesh {
    struct Face { sim::Vec3 a, b, c; std::uint32_t color; };
    std::size_t first = 0;
    std::vector<Face> faces;
};

// Supplied by the environment, independently of the robot's calibration.
struct CameraAppearance {
    // Optional 0xRRGGBB colors for obstacle zero's top, other bodies,
    // and obstacle faces perpendicular to X, Y and Z respectively.
    std::uint32_t (*floorPaint)(double x, double y) = nullptr;
    std::uint32_t (*bodyColor)(std::size_t index) = nullptr;
    std::function<std::array<std::uint32_t,3>(std::size_t index)> obstacleColors{};
    // Sample the visible face at a point relative to the obstacle center, in meters.
    using Texture = std::function<std::uint32_t(std::size_t index, int axis, sim::Vec3 point,
                                                sim::Vec3 half, std::uint32_t color)>;
    Texture obstacleTexture{};
    std::shared_ptr<const ObstacleMesh> obstacleMesh;
};

struct Camera : CameraAppearance {
    CameraMount mount;

    Camera(CameraMount mount = {}, CameraAppearance appearance = {})
        : CameraAppearance(std::move(appearance)), mount(mount) {}

    // Ray in camera axes, 90 degree horizontal FOV. Integer coordinates are pixel centers.
    static sim::Vec3 ray(double x, double y) {
        return {RgbFrame::width*0.5, (RgbFrame::width-1)*0.5-x, (RgbFrame::height-1)*0.5-y};
    }
    RgbFrame operator()(const SensorInput& input) const;
};

} // namespace robots
