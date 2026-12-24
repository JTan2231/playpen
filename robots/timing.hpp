#pragma once

namespace robots {

inline constexpr int tickRate = 240;
inline constexpr int framePeriod = tickRate / 15;
constexpr int ticksAt(int ms) { return (ms * tickRate + 500) / 1000; }

} // namespace robots
