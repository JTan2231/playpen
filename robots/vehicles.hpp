#pragma once

#include "../physics/body.hpp"
#include "power.hpp"
#include <array>
#include <random>

namespace robots {

using sim::Body;
using sim::Vec3;
using Motors = std::array<double, 4>;

// Meteor65 Pro in X configuration. SI units, +X forward, +Y left, +Z up.
// Motor order: FL, FR, RL, RR. See HARDWARE.md for the parts and estimates.
struct Quadcopter {
    // Installed masses in grams, converted to kg for dynamics and control.
    static constexpr double frameG = 3.20, controllerG = 4.80, motorG = 1.88, propG = 0.20;
    static constexpr double cameraG = 6.00, cableG = 2.00, mountG = 2.00, batteryG = 6.80;
    static constexpr double mass = (frameG + controllerG + 4*(motorG + propG)
                                    + cameraG + cableG + mountG + batteryG) / 1000;
    static constexpr double wheelbase = 0.066; // Diagonal between opposite motors.
    static constexpr double cos45 = 0.7071067811865475;
    static constexpr double arm = wheelbase/2 * cos45;
    static constexpr double propRadius = 0.0175, guardRadius = 0.019;
    static constexpr double halfWidth = arm + guardRadius, halfHeight = 0.020;
    static constexpr double radius = wheelbase/2 + guardRadius; // Guard sweep over all yaw angles.
    static constexpr double drag = 0.002;
    // Estimated 0802 Freestyle / Gemfan 1409 loaded propeller model.
    static constexpr double motorKv = 22000, maxSpeed = 5500; // rpm/V and rad/s
    static constexpr double thrustCoeff = 1.3e-8, reactionArm = 0.0035;
    Motors speed{}, angle{};

    explicit Quadcopter(unsigned actuatorNoise = 0, unsigned seed = 1);
    unsigned actuatorNoise() const { return noise; }
    static Body chassis(Vec3 start);
    static Vec3 mount(int i);
    static int spin(int i) { return i == 0 || i == 3 ? 1 : -1; }
    void fly(Body& b, const Motors& targetSpeed, Battery& battery, double avionicsWatts, double dt);

private:
    unsigned noise;
    std::minstd_rand rng;
};

} // namespace robots
