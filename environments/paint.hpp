#pragma once

#include "../physics/math.hpp"
#include "../robots/color.hpp"
#include <cmath>

namespace environments {

using robots::Color;
using robots::mix;

// Shared by the onboard camera and the overhead display.
constexpr Color teal = 0x08dfcd, white = 0xf8fbff;

inline Color padPaint(double x, double y, sim::Vec3 center, Color c) {
    constexpr double markRadius = 0.69;
    const double px = std::abs(x - center.x), py = std::abs(y - center.y);
    const double r2 = px*px + py*py;
    if (r2 < (markRadius+0.03)*(markRadius+0.03)) {
        c = 0x425866;
        if ((r2 < 0.62*0.62 && r2 > 0.58*0.58) ||
            (py < 0.26 && px < 0.22 && (px > 0.12 || py < 0.045))) c = white;
        if (r2 > (markRadius-0.03)*(markRadius-0.03) && (px < 0.065 || py < 0.065)) c = teal;
    }
    return c;
}

} // namespace environments
