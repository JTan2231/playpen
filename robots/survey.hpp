#pragma once

#include "timing.hpp"
#include "../physics/math.hpp"
#include <cstdint>

namespace robots {

inline constexpr double defaultMinGain = 0.05;

constexpr double roomRadiusX = 4.5, roomRadiusY = 1.25, roomHeight = 2.0;
constexpr int orbitStart = ticksAt(3200), orbitEnd = ticksAt(20000);
constexpr int passTicks = orbitEnd - orbitStart, decisionTick = ticksAt(19000);
constexpr int legTicks = passTicks/6, returnTicks = 6*tickRate;
constexpr int hintLifetime = tickRate/2;

// Only the baseline corridor is known clear before any observations.
constexpr sim::Vec3 surveyMin{-0.8,-roomRadiusY,roomHeight};
constexpr sim::Vec3 surveyMax{2*roomRadiusX+0.8,roomRadiusY,roomHeight+1};
inline bool inSurvey(sim::Vec3 p) {
    return p.x >= surveyMin.x && p.x <= surveyMax.x && p.y >= surveyMin.y &&
           p.y <= surveyMax.y && p.z >= surveyMin.z && p.z <= surveyMax.z;
}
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

} // namespace robots
