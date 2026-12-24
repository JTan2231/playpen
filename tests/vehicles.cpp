#include "../physics/world.hpp"
#include "../robots/vehicles.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace sim;
using namespace robots;

constexpr double dt = 1.0 / 240;

static void check(bool ok, const char* message) {
    if (!ok) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        std::exit(1);
    }
}

static void rigidBody() {
    World world;
    Body& b = world.bodies.emplace_back(2.0);
    b.applyForce({4, 0, 0}, {0, 1, 0});
    b.applyTorque({0, 1, 0});
    world.step(dt);
    check(length(b.velocity - dt*Vec3{2, 0, -9.81}) < 1e-10, "force and gravity");
    check(length(b.omega - dt*Vec3{0, 3, -12}) < 1e-10, "torque and force lever arm");
    world.step(dt);
    check(length(b.velocity - dt*Vec3{2, 0, -19.62}) < 1e-10, "forces reset between steps");

    Body other(2.0);
    other.applyImpulse({0, 2, 0}, {1, 0, 0});
    check(other.velocity.y == 1 && other.omega.z == 6, "off-center impulse");
}

static void flight() {
    World world;
    world.bodies.push_back(Quadcopter::chassis({}));
    Body& b = world.bodies.front();
    Quadcopter quad;
    quad.fly(b, {}, dt);
    world.step(dt);
    check(b.velocity.z < 0, "motors off give free fall");

    b = Quadcopter::chassis({});
    const double hover = std::sqrt(-world.gravity.z / (4*b.invMass*Quadcopter::thrustCoeff));
    quad.speed.fill(hover);
    for (int i = 0; i < 240; ++i) {
        quad.fly(b, quad.speed, dt);
        world.step(dt);
    }
    check(length(b.velocity) < 1e-9 && length(b.omega) < 1e-9, "balanced hover");

    quad.fly(b, {1.2*hover, hover, hover, hover}, dt);
    world.step(dt);
    check(quad.speed[0] > hover && quad.speed[0] < 1.2*hover, "finite motor spin-up");
    check(b.velocity.z > 0 && b.omega.x > 0 && b.omega.y < 0 && b.omega.z < 0,
          "front-left rotor lift, roll, pitch and reaction torque");
}

static void drive(double friction, double steering) {
    World world;
    world.obstacles.push_back({{0, 0, -1}, {10, 10, 1}, friction});
    world.bodies.push_back(Rover::chassis({0, 0, Rover::rideHeight}));
    Body& b = world.bodies.front();
    Rover rover;
    for (int i = 0; i < 240; ++i) {
        rover.drive(b, world.obstacles, {1, 1, 1, 1}, steering, dt);
        world.step(dt);
    }
    check(rover.wheels[0].speed > 0, "motor torque spins the wheel");
    if (friction == 0)
        check(std::abs(b.velocity.x) < 1e-9, "no traction on frictionless terrain");
    else {
        check(b.position.x > 0.3, "tire grip propels chassis");
        if (steering == 0) check(std::abs(b.position.y) < 1e-9, "symmetric straight drive");
        else check(b.position.y > 0.05 && b.omega.z > 0, "steering turns chassis left");
    }
}

static void airborne() {
    Body b = Rover::chassis({0,0,2});
    Rover rover;
    for (int i = 0; i < 60; ++i) {
        rover.drive(b, {}, {1,1,1,1}, 0.25, dt);
        b.integrateForces({0,0,-9.81},dt);
        b.integratePose(dt);
    }
    check(rover.wheels[0].speed > 1 && b.velocity.x == 0 && b.velocity.y == 0,
          "free-spinning wheels cannot propel an airborne rover");
}

int main() {
    rigidBody();
    flight();
    airborne();
    drive(0.9, 0);
    drive(0.9, 0.35);
    drive(0, 0);
    std::puts("Body and vehicle tests passed");
}
