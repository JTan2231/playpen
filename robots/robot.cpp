#include "robot.hpp"
#include <algorithm>
#include <utility>

namespace robots {

// Scale after saturation. A dead wheel rolls freely and a rotor spins
// down through its normal motor response.
static void derate(Motors& command, MotorFault fault, double limit) {
    for (unsigned i = 0; i < command.size(); ++i)
        if (fault.mask & (1u << i))
            command[i] = fault.gain * std::clamp(command[i], -limit, limit);
}

void actuate(Rover& rover, Body& body, const std::vector<Box>& terrain,
             DriveCommand command, MotorFault fault) {
    derate(command.torque, fault, Rover::maxTorque);
    rover.drive(body, terrain, command.torque, command.steering, 1.0/tickRate);
}

void actuate(Quadcopter& quad, Body& body, const std::vector<Box>&,
             Motors command, MotorFault fault) {
    derate(command, fault, Quadcopter::maxSpeed);
    quad.fly(body, command, 1.0/tickRate);
}

void FlightNodes::observe(int tick, const Sensors& sensors) {
    if (!network) return;
    network->step(tick, sensors);
    hint = network->feedback();
}

Motors FlightNodes::command(const Sensors& sensors) {
    return pilot.fly(sensors.latest(imu), sensors.latest(camera), sensors.config(), hint);
}

RoverRobot makeRover(DrivePlan plan, SensorConfig config, CameraAppearance appearance) {
    return {Driver{std::move(plan)}, Sensors(config, std::move(appearance))};
}

QuadRobot makeQuadcopter(FlightPlan plan, SensorConfig config, CameraAppearance appearance,
                         std::optional<WifiSettings> scan) {
    FlightNodes nodes{Pilot(std::move(plan), false), std::nullopt};
    if (scan) nodes.network.emplace(*scan, ScanConfig{config.lens, false, defaultMinGain, nodes.pilot.plan.surfaces});
    return {std::move(nodes), Sensors(config, std::move(appearance))};
}

QuadRobot makeGuidedQuadcopter(FlightPlan plan, SensorConfig config, CameraAppearance appearance,
                               WifiSettings wifi, double minGain) {
    RoomNetwork network(wifi, {config.lens, true, minGain, plan.surfaces});
    FlightNodes nodes{Pilot(std::move(plan), true), std::move(network)};
    return {std::move(nodes), Sensors(config, std::move(appearance))};
}

} // namespace robots
