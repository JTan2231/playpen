#pragma once

#include "color.hpp"
#include "scene.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <iterator>

namespace demo {

// Shared by the on-board cameras and the overhead display.
constexpr std::uint32_t orange = 0xff7826, teal = padMark, white = 0xf8fbff;

inline std::uint32_t padPaint(double x, double y, sim::Vec3 center, std::uint32_t c) {
    const double px = std::abs(x - center.x), py = std::abs(y - center.y);
    const double r2 = px*px + py*py;
    if (r2 < (markRadius+0.03)*(markRadius+0.03)) {
        c = 0x425866;
        if ((r2 < 0.62*0.62 && r2 > 0.58*0.58) ||
            (py < 0.26 && px < 0.22 && (px > 0.12 || py < 0.045))) c = white;
        if (r2 > (markRadius-0.03)*(markRadius-0.03) && (px < 0.065 || py < 0.065)) c = padMark;
    }
    return c;
}

inline std::uint32_t roomPaint(double x, double y, bool hall = false) {
    const bool seam = std::abs(x-std::round(x)) < 0.009 || std::abs(y-std::round(y)) < 0.009;
    if (hall) return seam ? 0x638c92 : 0x92bdbd;
    return padPaint(x,y,roomPad,seam ? 0x92a5b3 : 0xc5d1d8);
}

inline std::array<std::uint32_t,3> roomColors(std::size_t i, std::size_t firstBox) {
    if (i < firstBox) return {0x5c7388,0x8197ab,0xb1c4d3};
    constexpr std::array<std::uint32_t,3> cartons[] = {
        {0x986343,0xc38654,0xefb477}, {0x4b7092,0x6795bc,0x9bc6e9},
        {0xaf8153,0xd3a571,0xf2cf96}, {0xa5573e,0xd47450,0xff986d},
        {0x577a76,0x74a59d,0x9cd2c4}
    };
    return cartons[(i-firstBox) % std::size(cartons)];
}

struct RoomTexture {
    std::uint32_t seed;
    std::vector<Space> spaces;
    std::size_t firstBox;

    // Only obstacle and panel IDs affect the design, never pixels or frame time.
    static std::uint32_t variant(std::uint32_t n) {
        n = (n ^ (n >> 16)) * 0x7feb352du;
        n = (n ^ (n >> 15)) * 0x846ca68bu;
        return n ^ (n >> 16);
    }

    Color operator()(std::size_t index, int axis, sim::Vec3 p, sim::Vec3 h, Color base) const {
        if (index < spaces.size() && axis == 2 && p.z > 0) {
            const auto& floor = spaces[index];
            return roomPaint(p.x+floor.center.x,p.y+floor.center.y,floor.hall);
        }
        const auto style = variant(seed + 0x9e3779b9u * std::uint32_t(index));
        if (index >= firstBox) return carton(style,axis,p,h,base);
        if (index < 2*spaces.size() || axis == 2) return base;
        return wall(style,p[1-axis],p.z+h.z,h[1-axis],base);
    }

    // One stripe runs across the wall, stepping up over a group of panels.
    static Color wall(std::uint32_t style, double x, double z, double span, Color base) {
        if (std::abs(x-std::round(x)) < 0.066) return mix(base,0x24364a,0.3);
        constexpr Color stripes[] = {0x86d2cf,0xf5be76,0xaccff4,0xc2e1ee};
        const double center = span * (0.08*(style%13) - 0.48);
        const double width = 1.6 + 0.2*((style >> 4)%5);
        const double rise = std::clamp(width - std::abs(x-center), 0.0, 1.0);
        const double line = 1.05 + 0.1*((style >> 8)%5) + 0.85*rise;
        if (z < line) base = mix(base,0x263e58,0.45);
        else if (z < line+0.19) return stripes[(style >> 12)%4];
        const auto panel = variant(style + int(std::floor(x)));
        return mix(base,white,0.045*(panel%5));
    }

    static Color carton(std::uint32_t style, int axis, sim::Vec3 p, sim::Vec3 h, Color base) {
        // Tape wraps over the lid. A small shipping label goes on the front.
        if (axis == 1 && p.y < 0) {
            const double x = std::abs(p.x+h.x-0.12), y = p.z-h.z+0.13;
            if (x < 0.075 && std::abs(y) < 0.053)
                return x < 0.051 && std::abs(y-0.013) < 0.014 ? 0x535e6b : white;
        }
        const int across = (style >> 8)%2;
        if (axis != across && std::abs(p[across]) < 0.056 && h.z-p.z < 0.112)
            return mix(base,white,0.50);

        // Scale a broad two-tone print to each face, including small cartons.
        const int horizontal = axis == 0 ? 1 : 0, vertical = axis == 2 ? 1 : 2;
        const double u = (style & 1 ? -1 : 1)*p[horizontal]/h[horizontal];
        const double v = (style & 2 ? -1 : 1)*p[vertical]/h[vertical];
        double edge = 0.06*((style >> 4)%9) - 0.24;
        switch ((style >> 2)%4) {
            case 0: edge += 0.65*u; break;
            case 1: edge += 0.65*std::abs(u)-0.35; break;
            case 2: edge += 0.65*u*u-0.30; break;
            case 3: edge += 0.50*std::clamp(3*u,-1.0,1.0); break;
        }
        if (v < edge-0.16) return mix(base,0x263e58,0.18);
        if (v < edge+0.16) return mix(base,white,0.20);
        return base;
    }
};

inline robots::Camera roomCamera(robots::CameraMount mount, std::uint32_t seed, const IndoorLayout& indoor) {
    // Keep a copy of the floor placements so copied scenes own their camera data.
    return {mount,nullptr,nullptr,nullptr,
            [texture = RoomTexture{seed,indoor.spaces,indoor.firstBox}]
            (std::size_t i, int axis, sim::Vec3 p, sim::Vec3 h, Color) {
                return texture(i,axis,p,h,roomColors(i,texture.firstBox)[axis]);
            }};
}

inline std::uint32_t paint(double x, double y) {
    const double ax = std::abs(x), ay = std::abs(y);
    const double dx = std::max(0.0, ax - straight/2);
    const double lane = std::sqrt(dx*dx + y*y) - bend;
    const double offset = std::abs(lane);
    std::uint32_t c = offset < 0.77 ? 0x91a3b1 : 0xc3cfd5;
    if (std::abs(offset - 0.69) < 0.018) c = 0xf3f6f6;
    if (offset < 0.020) {
        const double arc = dx ? straight/2 + bend*std::atan2(dx,ay) : ax;
        if (std::cos(arc * (36 * 2*sim::pi/lap)) > 0.05) c = centerDash;
    }
    if (offset > 0.77 && (std::abs(x - std::round(x)) < 0.008 ||
                          std::abs(y - std::round(y)) < 0.008)) c = 0xaebec7;

    c = padPaint(x,y,pad,c);
    if (ax > 5.52 || ay > 3.12) c = 0x596a7a;
    if ((ax > 5.55 && ay < 3 && std::abs(y-std::round(y)) < 0.10) ||
        (ay > 3.15 && ax < 5.25 && std::abs(x-std::round(x)) < 0.10)) c = 0xeaf4fa;
    return c;
}

} // namespace demo
