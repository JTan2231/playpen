#include "robot.hpp"
#include <utility>

namespace robots {

bool QuadRobot::sample(const sim::World& world, std::size_t body, int tick) {
    if (!battery.powered()) return false;
    sensors.sample({world, body, tick, 1.0/tickRate});
    return true;
}

void QuadRobot::apply(sim::World& world, std::size_t body, double radioWatts,
                      const std::optional<Sample<RateSetpoint>>& command) {
    const Motors motors = command ? stabilize(sensors.latest(imu).value,command->value) : Motors{};
    // Estimated rail loads in watts. Matrix includes the IMU and ELRS
    // receiver. The ESP32 camera keeps sampling even with Wi-Fi off.
    constexpr double matrix = 0.45, timerCamera = 0.35;
    constexpr double regulatorEfficiency = 0.9;
    const double watts = (matrix + timerCamera + radioWatts) / regulatorEfficiency;
    outputs.fly(world.bodies.at(body),motors,battery,watts,1.0/tickRate);
}

QuadRobot makeGuidedQuadcopter(SensorConfig config, CameraAppearance appearance, unsigned actuatorNoise,
                               double initialCharge) {
    // The IMU and camera use seed and seed + 1. Keep motor jitter independent of both.
    return {Sensors(config, std::move(appearance)), Quadcopter{actuatorNoise, config.seed + 2},
            Battery{initialCharge}};
}

} // namespace robots
