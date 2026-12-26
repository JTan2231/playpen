#pragma once

#include "../physics/body.hpp"
#include <array>
#include <random>
#include <vector>

namespace robots {

using sim::Body;
using sim::Box;
using sim::Vec3;
using Motors = std::array<double, 4>;

// Body axes: +X forward, +Y left, +Z up. Order: FL, FR, RL, RR.
struct Rover {
    static constexpr double radius = 0.16, axle = 0.35, track = 0.32;
    static constexpr double travel = 0.17, maxSteering = 0.60, maxTorque = 3.2;
    static constexpr double rideHeight = 0.28;
    struct Wheel {
        double speed = 0, angle = 0, steer = 0, extension = travel;
    };
    std::array<Wheel, 4> wheels;

    static Body chassis(Vec3 start);
    static Vec3 mount(int i);
    void drive(Body& b, const std::vector<Box>& terrain, const Motors& torque,
               double steering, double dt);
};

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
    void fly(Body& b, const Motors& targetSpeed, double dt);

private:
    unsigned noise;
    std::minstd_rand rng;
};

} // namespace robots
