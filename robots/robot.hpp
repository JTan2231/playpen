#pragma once

#include "control.hpp"
#include "network.hpp"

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

struct FlightNodes {
    Pilot pilot;
    std::optional<RoomNetwork> network;
    std::optional<ScanHint> hint{}; // A detached pilot can also accept an external feed.

    void observe(int tick, const Sensors& sensors);
    Motors command(const Sensors& sensors);
};

using RoverRobot = Robot<Driver, Rover>;
using QuadRobot = Robot<FlightNodes, Quadcopter>;

inline const SensorConfig roverSensors{roverLens, 1234};
inline const SensorConfig quadSensors{quadLens, 5678};

RoverRobot makeRover(DrivePlan plan, SensorConfig config = roverSensors,
                     CameraAppearance appearance = {});
QuadRobot makeQuadcopter(FlightPlan plan, SensorConfig config = quadSensors,
                         CameraAppearance appearance = {}, std::optional<WifiSettings> scan = {});
// The survey starts at localStart. Its baseline must reach Viewpoint{} at
// orbitEnd, where the pilot can insert guided legs before the planned descent.
QuadRobot makeGuidedQuadcopter(FlightPlan plan, SensorConfig config = quadSensors,
                               CameraAppearance appearance = {}, WifiSettings wifi = {},
                               double minGain = defaultMinGain);

} // namespace robots
