#include "../robots/sensors.hpp"
#include <cassert>
#include <cstdio>

using namespace robots;
constexpr double dt = 1.0/tickRate;

static void configuredStreams() {
    sim::World world;
    world.bodies.emplace_back().position.z = 1;
    world.obstacles.push_back({{0,0,-0.1},{2,2,0.1}});
    CameraAppearance appearance;
    appearance.floorPaint = [](double,double) { return 0x123456u; };
    SensorConfig config{quadCameraMount(90)};
    config.imuPeriod = 2;
    config.cameraPeriod = 3;
    config.imuHistory = 3;
    config.cameraHistory = 2;
    Sensors sensors(config,appearance);
    config.lens = roverLens;
    config.cameraPeriod = 10;
    assert(sensors.config().cameraPeriod == 3);
    for (int tick = 0; tick <= 7; ++tick) sensors.sample({world,0,tick,dt});
    assert(sensors.history(imu).size() == 3 && sensors.history(imu).front().tick == 2);
    assert(sensors.history(camera).size() == 2 && sensors.history(camera).front().tick == 3);
    assert(sensors.latest(imu).tick == 6 && sensors.latest(camera).tick == 6);
    assert(sensors.latest(camera).value.pixel(320,240) == 0x123456);
}

static void independentCopies() {
    sim::World world;
    auto& body = world.bodies.emplace_back();
    Sensors sensors({roverLens,1234,{50,50}});
    sensors.sample({world,0,0,dt});
    Sensors copy = sensors;
    body.velocity.x = framePeriod*dt;
    sensors.sample({world,0,framePeriod,dt});
    assert(copy.latest(imu).tick == 0);
    assert(copy.latest(camera).value.pixels != sensors.latest(camera).value.pixels);
    copy.sample({world,0,framePeriod,dt});
    assert(copy.latest(camera).value.pixels == sensors.latest(camera).value.pixels);
    const auto force = sensors.latest(imu).value.specificForce;
    assert(force.x > 0.89 && force.x < 1.11);
    assert(length(copy.latest(imu).value.specificForce - force) == 0);
}

static void faults() {
    sim::World world;
    world.bodies.resize(2);
    Sensors sensors({quadLens});
    sensors.sample({world,1,0,dt,SensorFault::offline});
    sensors.sample({world,1,framePeriod,dt,SensorFault::offline});
    assert(sensors.latest(camera).tick == 0 && sensors.latest(imu).tick == 0);
    sensors.sample({world,1,framePeriod+1,dt,SensorFault::bias});
    assert(sensors.latest(imu).value.angularRate.z == 0.01);
    sensors.sample({world,1,framePeriod+2,dt});
    assert(sensors.latest(imu).value.angularRate.z == 0);
    assert(sensors.latest(camera).tick == 0);
}

int main() {
    configuredStreams();
    independentCopies();
    faults();
    std::puts("Robot sensor configuration tests passed");
}
