#pragma once

#include "scenarios.hpp"
#include <array>

namespace demo {

constexpr double roomRadiusX = 4.5, roomRadiusY = 1.25, roomHeight = 2.0;
constexpr int orbitStart = ticksAt(3200), orbitEnd = ticksAt(20000);
constexpr int passTicks = orbitEnd - orbitStart, decisionTick = ticksAt(19000);
constexpr int legTicks = passTicks/6, returnTicks = 6*tickRate;
constexpr int hintLifetime = tickRate/2;

// Known floor paint for visual navigation.
constexpr std::uint32_t roomFloor = 0xc5d1d8, roomSeam = 0x92a5b3;
constexpr std::uint32_t hallFloor = 0x92bdbd, hallSeam = 0x638c92;

// Cartons always sit below the crossing height.
constexpr double maxCartonHeight = 1.4;
constexpr std::array<std::uint32_t,3> cartonColors[] = {
    {0x986343,0xc38654,0xefb477}, {0x4b7092,0x6795bc,0x9bc6e9},
    {0xaf8153,0xd3a571,0xf2cf96}, {0xa5573e,0xd47450,0xff986d},
    {0x577a76,0x74a59d,0x9cd2c4}
};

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

} // namespace demo
