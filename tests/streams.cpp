#include "../robots/imu.hpp"
#include <cassert>
#include <cstdio>

using namespace robots;
using namespace sim;

template<class Error, class F>
static void expectError(F f) {
    try { f(); }
    catch (const Error&) { return; }
    assert(false);
}

static void streams() {
    struct Packet { int serial; std::size_t body; };
    const Stream<Packet> key{"counter"};
    auto counter = [n = 0](const SensorInput& in) mutable { return Packet{++n, in.body}; };
    Streams feeds;
    expectError<std::invalid_argument>([&] { feeds.add(key, 0, counter); });
    expectError<std::invalid_argument>([&] { feeds.add(key, 1, counter, 0); });
    feeds.add(key, 2, counter, 2);
    const Stream<double> clock{"seconds"};
    feeds.add(clock, 1, [](const SensorInput& in) { return in.tick * in.dt; });
    expectError<std::invalid_argument>([&] { feeds.add(key, 1, counter); });
    expectError<std::out_of_range>([&] { feeds.latest(key); });
    expectError<std::bad_any_cast>([&] { feeds.history(Stream<int>{key.name}); });

    World world;
    world.bodies.resize(2);
    feeds.sample({world, 0, 0, 0.01});
    auto copy = feeds;
    for (int tick = 0; tick <= 5; ++tick) feeds.sample({world, 0, tick, 0.01});
    const auto& recent = feeds.history(key);
    assert(recent.size() == 2 && recent.front().tick == 2);
    assert(feeds.latest(key).tick == 4 && feeds.latest(key).value.serial == 3);
    assert(feeds.latest(clock).tick == 5 && feeds.latest(clock).value == 0.05);
    assert(copy.latest(key).tick == 0);
    copy.sample({world, 1, 2, 0.01});
    assert(copy.latest(key).value.serial == 2 && copy.latest(key).value.body == 1);
    assert(feeds.latest(key).value.body == 0);
}

static void inertial() {
    World world;
    world.bodies.resize(2);
    Body& b = world.bodies[1];
    b.orientation = Quat::axisAngle({1,0,0}, pi/2);
    const Stream<ImuReading> imu{"imu"};
    Streams feeds;
    feeds.add(imu, 2, Imu{});
    constexpr double dt = 0.01;
    feeds.sample({world, 1, 0, dt});
    const auto& rest = feeds.latest(imu).value;
    assert(length(rest.specificForce - Vec3{0,9.81,0}) < 1e-9);
    assert(length(rest.angularRate) < 1e-9);

    // Two ticks of free fall with a turn around the body's local Z axis.
    b.velocity += world.gravity * (2*dt);
    b.orientation = b.orientation * Quat::axisAngle({0,0,1}, -4*dt);
    feeds.sample({world, 1, 2, dt});
    const auto& falling = feeds.latest(imu).value;
    assert(length(falling.specificForce) < 1e-9);
    assert(length(falling.angularRate - Vec3{0,0,-2}) < 1e-9);

    b.velocity += (world.gravity + b.orientation.rotate({3,0,0})) * (2*dt);
    feeds.sample({world, 1, 4, dt});
    assert(length(feeds.latest(imu).value.specificForce - Vec3{3,0,0}) < 1e-9);
    assert(length(feeds.latest(imu).value.angularRate) < 1e-9);
    assert(feeds.history(imu).size() == 1);
}

int main() {
    streams();
    inertial();
    std::puts("Stream and IMU tests passed");
}
