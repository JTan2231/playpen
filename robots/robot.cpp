#include "robot.hpp"
#include <utility>

namespace robots {

bool QuadRobot::sample(const sim::World& world, std::size_t body, int tick) {
    motors = {}; // Idle until the network supplies a valid setpoint for this tick.
    if (!battery.powered()) return false;
    sensors.sample({world, body, tick, 1.0/tickRate});
    return true;
}

void QuadRobot::apply(sim::World& world, std::size_t body, double radioWatts) {
    // Average rail loads in watts. Both sensors keep sampling locally
    // even when their streams are unpublished or the host is offline.
    constexpr double controller = 1.5, camera = 1.0, imu = 0.03, monitor = 0.05, leds = 0.05;
    constexpr double regulatorEfficiency = 0.9;
    const double watts = (controller + camera + imu + monitor + leds + radioWatts) / regulatorEfficiency;
    outputs.fly(world.bodies.at(body),motors,battery,watts,1.0/tickRate);
}

QuadRobot makeGuidedQuadcopter(SensorConfig config, CameraAppearance appearance, unsigned actuatorNoise,
                               double initialCharge) {
    // The IMU and camera use seed and seed + 1. Keep motor jitter independent of both.
    return {Sensors(config, std::move(appearance)), Quadcopter{actuatorNoise, config.seed + 2},
            Battery{initialCharge}};
}

} // namespace robots
