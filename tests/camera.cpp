#include "../robots/camera.hpp"
#include <cassert>
#include <cstdio>

using namespace sim;
using namespace robots;

static void perspective() {
    World world;
    world.bodies.emplace_back();
    const SensorInput input{world, 0, 0, 1.0/240};
    Camera camera;
    camera.bodyColor = [](std::size_t i) { return i == 1 ? 0x12ab34u : 0u; };
    const auto empty = camera(input);
    // Even from behind the mount, the sensor never sees its own chassis.
    const Camera rear{{{-1,0,0}}};
    assert(empty.pixels == rear(input).pixels);

    // Forward, left and above should project to the upper left.
    world.bodies.emplace_back(1, Vec3{0.15,0.15,0.15}, Vec3{3,1,0.75});
    const auto visible = camera(input);
    assert(visible.pixel(21,16) == 0x12ab34);
    assert(visible.pixel(42,31) == empty.pixel(42,31));
    world.obstacles.push_back({{6,2,1.5},{0.6,0.6,0.6}});
    assert(camera(input).pixel(21,16) == 0x12ab34);
    world.obstacles.push_back({{1.5,0.5,0.375},{0.3,0.3,0.3}});
    const auto wall = camera(input).pixel(21,16);
    assert(wall != 0x12ab34 && wall != empty.pixel(21,16));

    const Quat turn = Quat::axisAngle({0,0,1},pi);
    world.bodies[0].orientation = turn;
    assert(camera(input).pixels == empty.pixels);
    camera.mount.rotation = turn;
    assert(camera(input).pixel(21,16) == wall);

    // A long body across the view obscures the wall until it turns end-on.
    auto& other = world.bodies.emplace_back(1, Vec3{0.08,0.45,0.35}, Vec3{1,0,0.25});
    assert(camera(input).pixel(21,16) == 0);
    other.orientation = Quat::axisAngle({0,0,1},pi/2);
    assert(camera(input).pixel(21,16) == wall);
}

static void floorTexture() {
    World world;
    world.bodies.emplace_back(1,Vec3{0.1,0.1,0.1},Vec3{0,0,1});
    world.obstacles.push_back({{0,0,-0.1},{2,2,0.1}});
    Camera camera{{{}, Quat::axisAngle({0,1,0},pi/2)}};
    camera.floorPaint = [](double x, double y) {
        return x > 0.5 && y > 0.5 ? 0xfe3210u : 0x123456u;
    };
    // At a height of one meter each pixel spans 1/32 meter.
    const auto image = camera({world,0,0,1.0/240});
    assert(image.pixel(15,7) == 0xfe3210);
    assert(image.pixel(16,7) == 0x123456);
    assert(image.pixel(15,8) == 0x123456);
}

int main() {
    perspective();
    floorTexture();
    std::puts("Camera tests passed");
}
