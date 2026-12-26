#pragma once

#include "control.hpp"

namespace robots {

// The simulator supplies the current fault. Its schedule belongs to the scenario.
struct MotorFault {
    unsigned mask = 0;
    double gain = 1;
};

void actuate(Rover& rover, Body& body, const std::vector<Box>& terrain,
             DriveCommand command, MotorFault fault);
void actuate(Quadcopter& quad, Body& body, const std::vector<Box>& terrain,
             Motors command, MotorFault fault);

// Only the sensors and physical outputs see the world. The nodes communicate
// via timestamped observations, network deliveries and actuator commands.
template<class Nodes, class Outputs>
struct Robot {
    Nodes nodes;
    Sensors sensors;
    Outputs outputs{};

    void sample(const sim::World& world, std::size_t body, int tick,
                SensorFault fault = SensorFault::none) {
        sensors.sample({world, body, tick, 1.0/tickRate, fault});
        nodes.observe(tick, sensors);
    }

    void apply(sim::World& world, std::size_t body, MotorFault fault = {}) {
        actuate(outputs, world.bodies.at(body), world.obstacles, nodes.command(sensors), fault);
    }
};

// Only scripted quads have a local pilot. A guided quad starts each
// step with idle motors until the network delivers the host's setpoint.
struct FlightNodes {
    std::optional<Pilot> local;
    Motors motors{};

    void observe(int tick, const Sensors& sensors);
    Motors command(const Sensors&) const { return motors; }
};

using RoverRobot = Robot<Driver, Rover>;
using QuadRobot = Robot<FlightNodes, Quadcopter>;

inline const SensorConfig roverSensors{roverLens, 1234};
inline const SensorConfig quadSensors{quadLens, 5678};
inline constexpr unsigned defaultActuatorNoise = 5;

RoverRobot makeRover(DrivePlan plan, SensorConfig config = roverSensors,
                     CameraAppearance appearance = {});
QuadRobot makeQuadcopter(FlightPlan plan, SensorConfig config = quadSensors,
                         CameraAppearance appearance = {});
QuadRobot makeGuidedQuadcopter(SensorConfig config = quadSensors, CameraAppearance appearance = {},
                               unsigned actuatorNoise = defaultActuatorNoise);

} // namespace robots
