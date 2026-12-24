#include "../demo/scene.hpp"
#include "../demo/paint.hpp"
#include <cassert>
#include <cstdio>

using namespace demo;
using namespace robots;

static void advanceTo(Scene& s, int tick) {
    while (s.ticks < tick) s.step();
}

static const robots::Streams& feeds(const Scene& s, std::size_t body) {
    return body == 0 ? s.rover->sensors : s.quad.sensors;
}

// Once the robots react, compare with ideal sensors on their actual trajectories.
static void measurements(const char* id, SensorFault fault) {
    Scene scene(findScenario(id));
    assert(scene.scenario && !scene.scenario->mask && scene.scenario->sensor == fault);
    robots::Imu ideal[2];
    robots::ImuReading previousError[2];
    for (int tick = 0; tick <= 3*Scene::hz; ++tick) {
        const bool spike = fault == SensorFault::spikes && tick >= 2*Scene::hz && tick%Scene::hz < framePeriod;
        const bool noisy = fault == SensorFault::noise || spike;
        for (std::size_t body = 0; body < 2; ++body) {
            const robots::SensorInput in{scene.world, body, tick, Scene::dt};
            const auto& sensors = feeds(scene, body);
            assert(sensors.latest(imu).tick == tick);
            const auto& reading = sensors.latest(imu).value;
            const auto clean = ideal[body](in);
            const auto accel = reading.specificForce - clean.specificForce;
            const auto gyro = reading.angularRate - clean.angularRate;
            const bool affected = noisy || fault == SensorFault::bias;
            assert((length(accel) > 1e-9) == affected);
            assert((length(gyro) > 1e-9) == affected);
            if (tick && affected) {
                assert((length(accel - previousError[body].specificForce) > 1e-9) == noisy);
                assert((length(gyro - previousError[body].angularRate) > 1e-9) == noisy);
            }
            previousError[body] = {accel, gyro};
            assert(sensors.latest(camera).tick == tick - tick%framePeriod);
            if (tick%framePeriod == 0) {
                const robots::Camera lens{body ? quadLens : roverLens, {paint,
                    [](std::size_t i) { return i == 0 ? orange : teal; }}};
                const auto original = lens(in);
                const auto& image = sensors.latest(camera).value;
                int changed = 0;
                for (int y = 0; y < image.height; ++y)
                    for (int x = 0; x < image.width; ++x)
                        changed += image.pixel(x,y) != original.pixel(x,y);
                const double fraction = double(changed) / (image.width * image.height);
                if (spike) assert(fraction > 0.6 && fraction < 0.8);
                else if (noisy) assert(fraction > 0.04 && fraction < 0.12);
                else assert(!changed);
            }
        }
        scene.step();
    }
}

static void feedback() {
    Scene spiky(findScenario("spiky")), replay(findScenario("spiky")), healthy;
    for (Scene* s : {&spiky, &healthy, &replay}) advanceTo(*s, 2*Scene::hz);
    for (std::size_t body = 0; body < 2; ++body) {
        const auto& a = feeds(spiky, body);
        const auto& b = feeds(replay, body);
        assert(a.latest(camera).value.pixels == b.latest(camera).value.pixels);
        assert(length(a.latest(imu).value.angularRate - b.latest(imu).value.angularRate) == 0);
    }
    // The first bad sample only affects commands on the following step.
    assert(spiky.quad.outputs.speed == healthy.quad.outputs.speed);
    assert(spiky.rover->outputs.wheels[0].steer == healthy.rover->outputs.wheels[0].steer);
    healthy.step();
    spiky.step();
    assert(spiky.quad.outputs.speed != healthy.quad.outputs.speed);
    assert(spiky.rover->outputs.wheels[0].steer != healthy.rover->outputs.wheels[0].steer);
}

static void roomNoise() {
    Scenario room = *findScenario("room");
    Scenario full = room;
    full.room->guided = true;
    full.room->noise = {100,100};
    Scene clean(&room), noisy(&full);
    // Sample a second exposure before takeoff, while all poses still agree.
    const int tick = framePeriod+1;
    advanceTo(clean,tick);
    advanceTo(noisy,tick);
    const auto& ideal = clean.quad.sensors;
    const auto& replay = noisy.quad.sensors;
    auto check = [&](SensorNoise levels) {
        Scenario preset = room;
        preset.room->noise = levels;
        Scene scene(&preset);
        advanceTo(scene,tick);
        const auto& sensors = scene.quad.sensors;
        assert(sensors.latest(imu).tick == tick);
        assert(sensors.latest(camera).tick == framePeriod);

        const auto& base = ideal.latest(imu).value;
        const auto& reading = sensors.latest(imu).value;
        const auto& max = replay.latest(imu).value;
        auto jitter = [&](sim::Vec3 error, sim::Vec3 peak, double limit) {
            assert(length(peak) > 0 && length(error - (levels.imu/100.0)*peak) < 1e-12);
            for (int i = 0; i < 3; ++i) assert(std::abs(peak[i]) <= limit);
        };
        jitter(reading.specificForce-base.specificForce,max.specificForce-base.specificForce,0.2);
        jitter(reading.angularRate-base.angularRate,max.angularRate-base.angularRate,0.006);

        const auto& original = ideal.latest(camera).value;
        const auto& image = sensors.latest(camera).value;
        if (levels.camera == 100) assert(image.pixels == replay.latest(camera).value.pixels);
        int changed = 0;
        for (int y = 0; y < image.height; ++y)
            for (int x = 0; x < image.width; ++x) {
                const auto pixel = image.pixel(x,y);
                if (pixel == original.pixel(x,y)) continue;
                assert(pixel == 0 || pixel == 0xffffff);
                ++changed;
            }
        const double fraction = double(changed)/(image.width*image.height);
        assert(std::abs(fraction - 0.0016*levels.camera) <= 0.0002*levels.camera);
    };
    check({1,1});
    check({50,50});
    check({100,0});
    check({0,100});
}

static void outages() {
    constexpr auto immediate = sensorCase("startup", "STARTUP", SensorFault::offline);
    Scene startup(&immediate);
    advanceTo(startup, framePeriod);
    assert(startup.rover->sensors.latest(imu).tick == 0);
    assert(startup.quad.sensors.latest(camera).tick == 0);

    Scene dropout(findScenario("dropout")), offline(findScenario("offline"));
    constexpr int start = ticksAt(3600), end = ticksAt(4000);
    for (Scene* s : {&dropout, &offline}) {
        advanceTo(*s, start - 1);
        for (int tick = start; tick <= end + framePeriod; ++tick) {
            s->step();
            const int last = s == &offline || tick < end ? start - 1 : tick;
            for (const auto* sensors : {&s->rover->sensors, &s->quad.sensors}) {
                assert(sensors->latest(imu).tick == last);
                assert(sensors->latest(camera).tick == last - last%framePeriod);
            }
        }
    }
    advanceTo(offline, Scene::duration*Scene::hz);
    assert(offline.rover->sensors.latest(imu).tick == start - 1);
    assert(offline.quad.sensors.latest(camera).tick == start - framePeriod);
}

int main() {
    measurements("noisy", SensorFault::noise);
    measurements("spiky", SensorFault::spikes);
    measurements("bias", SensorFault::bias);
    feedback();
    roomNoise();
    outages();
    std::puts("Sensor fault tests passed");
}
