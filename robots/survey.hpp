#pragma once

#include "timing.hpp"
#include "../physics/math.hpp"

namespace robots {

// Return when new openings per visit fall to a fifth of the initial rate.
inline constexpr double defaultMinGain = 0.2;

// The host has a clock but no charge telemetry. Budget for a full pack.
constexpr int flightBudget = 210*tickRate;
constexpr double surveyAltitude = 2.0;
constexpr int takeoffEnd = ticksAt(3200);
constexpr int legTicks = ticksAt(2800), returnTicks = 6*tickRate, landingTicks = ticksAt(2800);

// With the smooth transit profile, bound peak speed below 1.9 m/s and
// peak turn rate below 61 degrees/s over each 2.8 s survey leg.
constexpr double maxStep = 2.8, maxTurn = sim::pi/2;

struct Viewpoint {
    sim::Vec3 position{0,0,surveyAltitude};
    double yaw = 0;
};

} // namespace robots
