#include "robot.hpp"
#include <utility>

namespace robots {

void QuadRobot::sample(const sim::World& world, std::size_t body, int tick) {
    sensors.sample({world, body, tick, 1.0/tickRate});
    motors = {}; // Idle until the network supplies a valid setpoint for this tick.
}

void QuadRobot::apply(sim::World& world, std::size_t body) {
    outputs.fly(world.bodies.at(body), motors, 1.0/tickRate);
}

QuadRobot makeGuidedQuadcopter(SensorConfig config, CameraAppearance appearance, unsigned actuatorNoise) {
    // The IMU and camera use seed and seed + 1. Keep motor jitter independent of both.
    return {Sensors(config, std::move(appearance)), Quadcopter{actuatorNoise, config.seed + 2}};
}

} // namespace robots
