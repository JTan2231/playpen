#pragma once

#include "streams.hpp"
#include <array>
#include <cstddef>
#include <cstdint>

namespace robots {

struct RgbFrame {
    static constexpr int width = 64, height = 48;
    // Interleaved RGB8, row-major from the top left.
    std::array<std::uint8_t, width*height*3> pixels{};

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

struct Camera {
    CameraMount mount;
    // Optional 0xRRGGBB colors for obstacle zero's top, other bodies,
    // and obstacle faces perpendicular to X, Y and Z respectively.
    std::uint32_t (*floorPaint)(double x, double y) = nullptr;
    std::uint32_t (*bodyColor)(std::size_t index) = nullptr;
    std::array<std::uint32_t,3> (*obstacleColors)(std::size_t index) = nullptr;

    // Ray through the pixel center in camera axes, 90 degree horizontal FOV.
    static sim::Vec3 ray(int x, int y) {
        return {RgbFrame::width*0.5, (RgbFrame::width-1)*0.5-x, (RgbFrame::height-1)*0.5-y};
    }
    RgbFrame operator()(const SensorInput& input) const;
};

} // namespace robots
