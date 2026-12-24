#pragma once

#include "control.hpp"
#include "scenarios.hpp"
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

inline std::uint32_t roomPaint(double x, double y) {
    const bool seam = std::abs(x-std::round(x)) < 0.009 || std::abs(y-std::round(y)) < 0.009;
    return padPaint(x,y,roomPad,seam ? 0x92a5b3 : 0xc5d1d8);
}

inline std::array<std::uint32_t,3> roomColors(std::size_t i) {
    if (i < Room::firstBox) return {0x5c7388,0x8197ab,0xb1c4d3};
    constexpr std::array<std::uint32_t,3> cartons[] = {
        {0x986343,0xc38654,0xefb477}, {0x4b7092,0x6795bc,0x9bc6e9},
        {0xaf8153,0xd3a571,0xf2cf96}, {0xa5573e,0xd47450,0xff986d},
        {0x577a76,0x74a59d,0x9cd2c4}
    };
    return cartons[(i-Room::firstBox) % std::size(cartons)];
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
