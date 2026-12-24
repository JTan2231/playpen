#include "../physics/world.hpp"
#include <cassert>

using namespace sim;

constexpr double dt = 1.0 / 240;
constexpr Box floorBox{{0,0,-1}, {10,10,1}};

static void dropAndSlide() {
    World world;
    world.obstacles.push_back(floorBox);
    Body& box = world.bodies.emplace_back(1, Vec3{0.5,0.5,0.5}, Vec3{0,0,3});
    box.orientation = Quat::axisAngle(normalized({1,2,3}), 0.6);
    box.velocity.x = 1;
    for (int i = 0; i < 960; ++i) world.step(dt);
    assert(std::abs(box.position.z - 0.5) < 0.002);
    assert(length(box.velocity) < 0.001 && length(box.omega) < 0.001);

    // The same floor must let a frictionless body coast.
    box = Body(1, {0.5,0.5,0.5}, {0,0,0.5});
    box.friction = 0;
    box.velocity.x = 1;
    for (int i = 0; i < 240; ++i) world.step(dt);
    assert(std::abs(box.position.x - 1) < 1e-9);
}

static void impact(double offset) {
    World world;
    world.gravity = {};
    world.bodies.resize(2);
    Body& a = world.bodies[0];
    Body& b = world.bodies[1];
    b.position = {1,offset,0};
    a.velocity.x = 2;
    a.restitution = 1;
    world.step(dt);
    assert(length(a.velocity + b.velocity - Vec3{2,0,0}) < 1e-9);
    if (offset == 0) {
        assert(length(a.velocity) < 1e-6);
        assert(length(a.omega) + length(b.omega) < 1e-6);
    } else {
        assert(a.omega.z > 0.5 && b.omega.z > 0.5);
    }
}

static void skewEdges() {
    // Two thin bars crossing at a skew angle. The separating axis is
    // perpendicular to both long edges, parallel to neither face normal.
    World world;
    world.gravity = {};
    constexpr Vec3 half{1,0.05,0.05};
    world.obstacles.push_back({{}, half});
    Body& rod = world.bodies.emplace_back(1, half);
    Vec3 n = normalized({0,-1,1});
    rod.orientation = Quat::axisAngle(n, pi/2);
    rod.position = n * 0.16;
    rod.velocity = -n;
    world.step(dt);
    assert(length(rod.velocity + n) < 1e-9);
    rod.position = n * 0.141;
    world.step(dt);
    assert(length(rod.velocity) < 1e-9 && length(rod.omega) < 1e-9);
}

int main() {
    dropAndSlide();
    impact(0);
    impact(0.5);
    skewEdges();
}
