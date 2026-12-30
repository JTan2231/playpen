#pragma once

#include "../physics/body.hpp"
#include "power.hpp"
#include <array>
#include <random>

namespace robots {

using sim::Body;
using sim::Vec3;
using Motors = std::array<double, 4>;

// Body axes: +X forward, +Y left, +Z up. Order: FL, FR, RL, RR.
struct Quadcopter {
    static constexpr double mass = 1.3, halfHeight = 0.095;
    static constexpr double drag = 0.12;
    static constexpr double arm = 0.24, propRadius = 0.18, maxSpeed = 830;
    static constexpr double thrustCoeff = 1.4e-5, reactionArm = 0.018;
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
