#include "scene.hpp"
#include <utility>

namespace simulation {

using namespace robots;
using namespace environments;

Scene::Scene(const Settings& settings, Start start)
    : Scene(settings, indoorMap(settings.scenario, settings.trash, settings.sceneFile),
            quadSensors(settings.cameraAngle, settings.noise)) {
    if (start == Start::survey) launch();
}

Scene::Scene(const Settings& settings, Map map, const SensorConfig& sensors)
    : settings(settings), indoor(std::move(map.indoor)), appearance(std::move(map.appearance)),
      quad(makeGuidedQuadcopter(sensors, appearance, settings.actuatorNoise, settings.initialCharge)),
      network(settings.wifi, ScanNode(sensors.lens, settings.minGain, sensors.cameraPeriod)),
      visited(indoor.spaces.size()) {
    world.obstacles = std::move(map.obstacles);
    world.bodies.push_back(quad.outputs.chassis(indoor.launchPad + localStart));
    recordVisit();
}

void Scene::launch() {
    if (launched) return;
    // Capture tick zero only after edits on the pad are complete.
    sampleSensors();
    launched = true;
}

void Scene::resetDrone() {
    // Keep the current layout, including the exact scattered clutter.
    Map map{std::move(world.obstacles),std::move(appearance),std::move(indoor)};
    *this = Scene(settings,std::move(map),quad.sensors.config());
}

void Scene::sampleSensors() {
    if (!quad.sample(world, 0, ticks)) {
        powerLossTick = ticks;
        network.disconnect();
        return;
    }
    network.step(ticks, quad.sensors.latest(imu), quad.sensors.latest(camera));
}

void Scene::step() {
    if (!launched) return;
    quad.apply(world, 0, network.radioWatts(), network.command());
    world.step(dt);
    ++ticks;
    // Derive mean watts from delivered Wh, including any partial tick at depletion.
    static_assert(hz % powerHz == 0);
    if (ticks % (hz / powerHz) == 0) {
        const double wh = quad.battery.usedWh();
        recentWatts.push_back((wh - previousWh) * 3600 * powerHz);
        previousWh = wh;
        if (recentWatts.size() > powerSamples) recentWatts.pop_front();
    }
    if (powerLossTick < 0) sampleSensors();
    recordVisit();
}

// Observer telemetry is never passed to the host.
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
