#include "scene.hpp"
#include <utility>

namespace simulation {

using namespace robots;
using namespace environments;

Scene::Scene(const Scenario* preset) : Scene(setupFor(preset)) {}

Scene::Scene(const Setup& setup) : Scene(setup, setup.map()) {}

Scene::Scene(const Setup& setup, Map map)
    : indoor(std::move(map.indoor)), appearance(std::move(map.appearance)),
      quad(setup.quad.build(appearance)), scenario(setup.scenario), visited(indoor.spaces.size()) {
    if (setup.network) network.emplace(setup.network());
    world.obstacles = std::move(map.obstacles);
    if (setup.rover) {
        rover.emplace(setup.rover->build(appearance));
        world.bodies.push_back(rover->outputs.chassis(setup.rover->position));
    }
    auto start = setup.quad.position;
    if (!indoor.spaces.empty()) start += indoor.launchPad-roomPad;
    world.bodies.push_back(quad.outputs.chassis(start));
    recordVisit();
    sampleSensors();
}

void Scene::sampleSensors() {
    if (rover) rover->sample(world, 0, ticks, scenario ? scenario->sensors(ticks, scenario->roverStart)
                                                      : SensorFault::none);
    quad.sample(world, quadIndex(), ticks, scenario ? scenario->sensors(ticks, scenario->quadStart)
                                                   : SensorFault::none);
    if (network) {
        network->step(ticks,quad.sensors.latest(imu),quad.sensors.latest(camera));
        if (const auto& command = network->command()) quad.nodes.motors = command->value;
    }
}

void Scene::step() {
    if (rover) rover->apply(world, 0, scenario ? scenario->motors(ticks, scenario->roverStart)
                                               : MotorFault{});
    quad.apply(world, quadIndex(), scenario ? scenario->motors(ticks, scenario->quadStart)
                                           : MotorFault{});
    world.step(dt);
    ++ticks;
    sampleSensors();

    // Observer telemetry is never passed to the pilot or the scan host.
    if (rover) distance = rover->nodes.plan.progress(distance, car().localToWorld({-Rover::axle,0,0}));
    recordVisit();
}

void Scene::recordVisit() {
    for (std::size_t i = 0; i < indoor.spaces.size(); ++i) {
        const auto& s = indoor.spaces[i];
        const auto d = drone().position-s.center;
        if (std::abs(d.x) < s.half.x-wallThickness && std::abs(d.y) < s.half.y-wallThickness) {
            currentSpace = i;
            visited[i] = true;
        }
    }
}

} // namespace simulation
