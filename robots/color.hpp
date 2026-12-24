#pragma once

#include <algorithm>
#include <cstdint>

namespace robots {

using Color = std::uint32_t;

inline Color mix(Color a, Color b, double t) {
    const unsigned f = unsigned(256 * std::clamp(t, 0.0, 1.0));
    constexpr unsigned rb = 0xff00ff;
    return ((((a & rb)*(256-f) + (b & rb)*f) >> 8) & rb)
         | ((((a & 0xff00)*(256-f) + (b & 0xff00)*f) >> 8) & 0xff00);
}

} // namespace robots
