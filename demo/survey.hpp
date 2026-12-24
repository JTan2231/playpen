#pragma once

#include "scenarios.hpp"

namespace demo {

constexpr double roomRadiusX = 3.4, roomRadiusY = 1.85, roomHeight = 2.0;
constexpr int orbitStart = ticksAt(3200), orbitEnd = ticksAt(20000);
constexpr int passTicks = orbitEnd - orbitStart, decisionTick = ticksAt(19000);
constexpr int maxPasses = 6, legTicks = passTicks/6, returnTicks = 6*tickRate;
constexpr int hintLifetime = tickRate/2;

// Survey limits relative to the pad. Any straight segment
// between two points in this box clears the clutter and the walls.
constexpr sim::Vec3 surveyMin{-0.8,-2.2,roomHeight}, surveyMax{2*roomRadiusX+0.8,2.2,roomHeight+1};
// With the smooth transit profile, bound peak speed below 1.9 m/s and
// peak turn rate below 41 degrees/s over each 2.8 s survey leg.
constexpr double maxStep = 2.8, maxTurn = sim::pi/3;

enum class ScanAction : std::uint8_t { survey, extend, land };

struct Viewpoint {
    sim::Vec3 position{0,0,roomHeight};
    double yaw = 0;
};

// Absolute launch-relative destination, dated by the source exposure.
struct ScanHint {
    int tick;
    Viewpoint target{};
    ScanAction action = ScanAction::survey;
};

} // namespace demo
