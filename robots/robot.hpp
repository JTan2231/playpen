#pragma once

#include "sensors.hpp"
#include "vehicles.hpp"

namespace robots {

// Only the sensors and physical outputs see the world. The host receives
// timestamped observations and sends motor commands over the network.
struct QuadRobot {
    Sensors sensors;
    Quadcopter outputs;
    Battery battery;
    Motors motors{};

    bool sample(const sim::World& world, std::size_t body, int tick);
    void apply(sim::World& world, std::size_t body, double radioWatts);
};

inline constexpr double defaultCameraAngle = 52; // See the floor through the end doorway.
inline constexpr unsigned defaultActuatorNoise = 5;

inline SensorConfig quadSensors(double cameraAngle = defaultCameraAngle, SensorNoise noise = {}) {
    return {quadCameraMount(cameraAngle), 5678, noise};
}

QuadRobot makeGuidedQuadcopter(SensorConfig config = quadSensors(), CameraAppearance appearance = {},
                               unsigned actuatorNoise = defaultActuatorNoise, double initialCharge = 1);

} // namespace robots
