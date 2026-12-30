#pragma once

namespace robots {

inline constexpr int tickRate = 240;
inline constexpr int framePeriod = tickRate / 15;
inline constexpr int commandPeriod = tickRate / 40; // Six local rate updates per host setpoint.
constexpr int ticksAt(int ms) { return (ms * tickRate + 500) / 1000; }

} // namespace robots
