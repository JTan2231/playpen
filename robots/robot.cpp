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

void FlightNodes::observe(int, const Sensors& sensors) {
    if (!local) {
        motors = {};
        return;
    }
    const auto& reading = sensors.latest(imu);
    const auto target = local->plan.trajectory(double(reading.tick)/tickRate);
    motors = local->fly(reading,&sensors.latest(camera),sensors.config().lens,target);
}

RoverRobot makeRover(DrivePlan plan, SensorConfig config, CameraAppearance appearance) {
    return {Driver{std::move(plan)}, Sensors(config, std::move(appearance))};
}

QuadRobot makeQuadcopter(FlightPlan plan, SensorConfig config, CameraAppearance appearance) {
    return {FlightNodes{Pilot{std::move(plan)}}, Sensors(config, std::move(appearance))};
}

QuadRobot makeGuidedQuadcopter(SensorConfig config, CameraAppearance appearance, unsigned actuatorNoise) {
    // The IMU and camera use seed and seed + 1. Keep motor jitter independent of both.
    return {FlightNodes{}, Sensors(config, std::move(appearance)), Quadcopter{actuatorNoise, config.seed + 2}};
}

} // namespace robots
