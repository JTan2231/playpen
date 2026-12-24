#include "scene.hpp"
#include "paint.hpp"
#include <algorithm>
#include <random>

namespace demo {

using namespace sim;
using namespace robots;

static std::vector<Box> makeRoom(const Room& room) {
    constexpr double x = 5.2, y = 3.0, z = 3.5, wall = 0.06;
    std::vector<Box> map = {
        {{0,0,-0.12}, {x+2*wall,y+2*wall,0.12}, 1.0},
        {{-x-wall,0,z/2}, {wall,y,z/2}}, {{x+wall,0,z/2}, {wall,y,z/2}},
        {{0,-y-wall,z/2}, {x+2*wall,wall,z/2}}, {{0,y+wall,z/2}, {x+2*wall,wall,z/2}},
        {{0,0,z+wall}, {x+2*wall,y+2*wall,wall}}
    };
    std::mt19937 rng(room.seed);
    auto random = [&](double lo, double hi) { return lo + (hi-lo)*rng()/(rng.max()+1.0); };
    const std::size_t count = 20 + rng()%9;
    // Limit placement attempts and leave the full footprint of the launch
    // column clear. Even the tallest box ends 60 cm below the orbit.
    for (int attempt = 0; attempt < 500 && map.size() < Room::firstBox + count; ++attempt) {
        const Vec3 h{random(0.20,0.68), random(0.18,0.55), random(0.13,0.70)};
        const double dx = x-h.x-0.12, dy = y-h.y-0.12;
        const Vec3 p{random(-dx,dx), random(-dy,dy), h.z};
        auto overlaps = [&](Vec3 center, Vec3 half) {
            return std::abs(p.x-center.x) < h.x+half.x && std::abs(p.y-center.y) < h.y+half.y;
        };
        if (overlaps(roomPad,{1,1,0})) continue;
        if (std::any_of(map.begin()+Room::firstBox, map.end(), [&](const Box& box) {
            return overlaps(box.center, box.half + Vec3{0.12,0.12,0});
        })) continue;
        map.push_back({p,h});
    }
    return map;
}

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
        world.obstacles = makeRoom(room);
        world.bodies.push_back(Quadcopter::chassis(roomStart));
        const CameraMount lens = roomLens(room.cameraAngle);
        pilot = Pilot(true, lens);
        addSensors(quad.sensors, {lens, roomPaint, nullptr, roomColors, RoomTexture{room.seed}}, preset, 5678);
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
    auto rotors = pilot.fly(quad.sensors.latest(imu), quad.sensors.latest(camera), hint);
    if (scenario) scenario->apply(rotors, ticks, scenario->quadStart, Quadcopter::maxSpeed);
    quad.fly(world.bodies[quadIndex()], rotors, dt);
    world.step(dt);
    ++ticks;
    sampleSensors();
    // Observer telemetry is independent of the driver's estimate.
    if (hasRover()) distance = courseProgress(distance, car().localToWorld({-Rover::axle,0,0}));
}

} // namespace demo
