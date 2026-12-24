#include "scene.hpp"
#include "paint.hpp"

namespace demo {

using namespace sim;
using namespace robots;

static std::uint32_t bodyColor(std::size_t body) {
    return body == 0 ? orange : teal;
}

Scene::Scene(const Scenario* preset) : scenario(preset) {
    world.obstacles = {
        {{0, 0, -0.12}, {5.65, 3.25, 0.12}, 1.0},    // ground
        {{-0.48, 0.58, 0.37}, {0.86, 0.23, 0.37}},  // short wall
        {{1.32, -0.49, 0.28}, {0.42, 0.42, 0.28}},
        {{2.36, -0.49, 0.46}, {0.42, 0.42, 0.46}},
        {{2.36, 0.55, 0.21}, {0.42, 0.42, 0.21}},
        {{-4.68, 2.66, 0.21}, {0.65, 0.24, 0.21}},
        {{4.68, -2.66, 0.21}, {0.65, 0.24, 0.21}}
    };
    world.bodies = {Rover::chassis(roverStart), Quadcopter::chassis(quadStart)};

    // Forward-facing rover camera and a downward-looking landing camera.
    constexpr int framePeriod = hz / 15;
    rover.sensors.add(imu, 1, Imu{});
    rover.sensors.add(camera, framePeriod, Camera{roverLens, paint, bodyColor});
    quad.sensors.add(imu, 1, Imu{});
    quad.sensors.add(camera, framePeriod, Camera{quadLens, paint, bodyColor});
    sampleSensors();
}

void Scene::sampleSensors() {
    rover.sensors.sample({world, 0, ticks, dt});
    quad.sensors.sample({world, 1, ticks, dt});
}

void Scene::step() {
    auto drive = driver.drive(rover.sensors);
    auto rotors = pilot.fly(quad.sensors);
    if (scenario) {
        scenario->apply(drive.torque, ticks, scenario->roverStart, Rover::maxTorque);
        scenario->apply(rotors, ticks, scenario->quadStart, Quadcopter::maxSpeed);
    }
    rover.drive(world.bodies[0], world.obstacles, drive.torque, drive.steering, dt);
    quad.fly(world.bodies[1], rotors, dt);
    world.step(dt);
    ++ticks;
    sampleSensors();
    // Observer telemetry is independent of the driver's estimate.
    distance = courseProgress(distance, car().localToWorld({-Rover::axle,0,0}));
}

} // namespace demo
