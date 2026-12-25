#pragma once

#include "timing.hpp"
#include "../physics/math.hpp"

namespace robots {

inline constexpr double defaultMinGain = 0.05;

enum class SurveyStart { orbit, panorama };

constexpr double orbitRadiusX = 4.5, orbitRadiusY = 1.25, surveyAltitude = 2.0;
constexpr int orbitStart = ticksAt(3200), orbitEnd = ticksAt(20000);
constexpr int passTicks = orbitEnd - orbitStart;
constexpr int legTicks = passTicks/6, returnTicks = 6*tickRate;

// A new viewpoint needs enough travel to generate parallax.
constexpr double minTravel = 0.5;

// With the smooth transit profile, bound peak speed below 1.9 m/s and
// peak turn rate below 41 degrees/s over each 2.8 s survey leg.
constexpr double maxStep = 2.8, maxTurn = sim::pi/3;

struct Viewpoint {
    sim::Vec3 position{0,0,surveyAltitude};
    double yaw = 0;
};

} // namespace robots
