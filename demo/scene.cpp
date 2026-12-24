#include "scene.hpp"
#include "paint.hpp"
#include <algorithm>
#include <random>

namespace demo {

using namespace sim;
using namespace robots;

static SensorFault sensorFault(const Scenario* preset, const SensorInput& input) {
    if (!preset || preset->sensor == SensorFault::none) return SensorFault::none;
    const int start = input.body == 0 && !preset->room ? preset->roverStart : preset->quadStart;
    return preset->active(input.tick, start) ? preset->sensor : SensorFault::none;
}

// Each source owns its random sequence, so replaying or copying a scene
// reproduces its readings independently of the other sensors and rendering.
static void addSensors(Streams& sensors, Camera view, const Scenario* preset, unsigned seed) {
    sensors.add(imu, 1, [preset, unit = Imu{}, rng = std::minstd_rand(seed)]
                (const SensorInput& input) mutable {
        auto reading = unit(input);
        const auto fault = sensorFault(preset, input);
        if (fault == SensorFault::bias) {
            reading.specificForce += {0.007, -0.003, 0.004}; // m/s^2
            reading.angularRate.z += 0.01; // rad/s
        } else if (fault == SensorFault::noise || fault == SensorFault::spikes) {
            const bool spike = fault == SensorFault::spikes;
            auto jitter = [&] { return 2.0 * rng() / (rng.max() + 1.0) - 1.0; };
            for (int i = 0; i < 3; ++i) {
                reading.specificForce[i] += jitter() * (spike ? 10.0 : 0.1);
                reading.angularRate[i] += jitter() * (spike ? 0.25 : 0.003);
            }
        }
        return reading;
    });
    sensors.add(camera, framePeriod, [preset, view, rng = std::minstd_rand(seed + 1)]
                (const SensorInput& input) mutable {
        auto frame = view(input);
        const auto fault = sensorFault(preset, input);
        if (fault == SensorFault::noise || fault == SensorFault::spikes) {
            // Salt and pepper noise leaves some landmarks recognizable.
            const unsigned percent = fault == SensorFault::spikes ? 70 : 8;
            for (std::size_t i = 0; i < frame.pixels.size(); i += 3) {
                const unsigned r = rng() % 100;
                if (r < percent) std::fill_n(frame.pixels.data() + i, 3, r % 2 ? 255 : 0);
            }
        }
        return frame;
    });
}

Scene::Scene(const Scenario* preset) : scenario(preset) {
    if (!hasRover()) {
        const auto& room = *preset->room;
        indoor = makeIndoor(room,world.obstacles);
        visited.set(0);
        world.bodies.push_back(Quadcopter::chassis(roomStart));
        const CameraMount lens = roomLens(room.cameraAngle);
        pilot = Pilot(true, lens);
        addSensors(quad.sensors,roomCamera(lens,room.seed,indoor),preset,5678);
        if (room.guided) quad.sensors.add(lidar,framePeriod,Lidar{});
        sampleSensors();
        return;
    }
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
    auto bodyColor = [](std::size_t body) { return body == 0 ? orange : teal; };
    addSensors(rover.sensors, {roverLens, paint, bodyColor}, preset, 1234);
    addSensors(quad.sensors, {quadLens, paint, bodyColor}, preset, 5678);
    sampleSensors();
}

void Scene::sampleSensors() {
    // Always seed the streams at startup. During an outage, keep the
    // last real samples and their timestamps until sampling resumes.
    auto sample = [&](Streams& sensors, std::size_t body) {
        const SensorInput input{world, body, ticks, dt};
        if (ticks == 0 || sensorFault(scenario, input) != SensorFault::offline) sensors.sample(input);
    };
    if (hasRover()) sample(rover.sensors, 0);
    sample(quad.sensors, quadIndex());
}

void Scene::step(const std::optional<ScanHint>& hint) {
    if (hasRover()) {
        auto drive = driver.drive(rover.sensors);
        if (scenario) scenario->apply(drive.torque, ticks, scenario->roverStart, Rover::maxTorque);
        rover.drive(world.bodies.front(), world.obstacles, drive.torque, drive.steering, dt);
    }
    const auto* ranges = !hasRover() && scenario->room->guided ? &quad.sensors.latest(lidar) : nullptr;
    auto rotors = pilot.fly(quad.sensors.latest(imu),quad.sensors.latest(camera),hint,ranges);
    if (scenario) scenario->apply(rotors, ticks, scenario->quadStart, Quadcopter::maxSpeed);
    quad.fly(world.bodies[quadIndex()], rotors, dt);
    world.step(dt);
    ++ticks;
    sampleSensors();
    // Observer telemetry is never passed to the pilot or the scan host.
    if (hasRover()) distance = courseProgress(distance, car().localToWorld({-Rover::axle,0,0}));
    else for (std::size_t i = 0; i < indoor.spaces.size(); ++i) {
        const auto& s = indoor.spaces[i];
        const auto d = drone().position-s.center;
        if (std::abs(d.x) < s.half.x-wallThickness && std::abs(d.y) < s.half.y-wallThickness)
            visited.set(i);
    }
}

} // namespace demo
