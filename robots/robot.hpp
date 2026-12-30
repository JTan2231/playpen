#pragma once

#include "control.hpp"
#include "sensors.hpp"
#include <optional>

namespace robots {

// Only the sensors and physical outputs see the world. The Matrix uses
// local gyro samples to track the latest setpoint between Wi-Fi replies.
struct QuadRobot {
    Sensors sensors;
    Quadcopter outputs;
    Battery battery;

    bool sample(const sim::World& world, std::size_t body, int tick);
    void apply(sim::World& world, std::size_t body, double radioWatts,
               const std::optional<Sample<RateSetpoint>>& command);
};

inline constexpr unsigned defaultActuatorNoise = 5;

inline SensorConfig quadSensors(double cameraAngle = defaultCameraAngle, SensorNoise noise = {}) {
    return {quadCameraMount(cameraAngle), 5678, noise};
}

QuadRobot makeGuidedQuadcopter(SensorConfig config = quadSensors(), CameraAppearance appearance = {},
                               unsigned actuatorNoise = defaultActuatorNoise, double initialCharge = 1);

} // namespace robots
