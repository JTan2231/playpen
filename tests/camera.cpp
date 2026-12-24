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
    static_assert(RgbFrame::width == 640 && RgbFrame::height == 480);
    assert(empty.pixels.size() == 640*480*3);
    // Even from behind the mount, the sensor never sees its own chassis.
    const Camera rear{{{-1,0,0}}};
    assert(empty.pixels == rear(input).pixels);

    // Forward, left and above should project to the upper left.
    world.bodies.emplace_back(1, Vec3{0.15,0.15,0.15}, Vec3{3,1,0.75});
    constexpr int x = 213, y = 160;
    const auto visible = camera(input);
    assert(visible.pixel(x,y) == 0x12ab34);
    assert(visible.pixel(639-x,479-y) == empty.pixel(639-x,479-y));
    world.obstacles.push_back({{6,2,1.5},{0.6,0.6,0.6}});
    assert(camera(input).pixel(x,y) == 0x12ab34);
    world.obstacles.push_back({{1.5,0.5,0.375},{0.3,0.3,0.3}});
    const auto wall = camera(input).pixel(x,y);
    assert(wall != 0x12ab34 && wall != empty.pixel(x,y));

    const Quat turn = Quat::axisAngle({0,0,1},pi);
    world.bodies[0].orientation = turn;
    assert(camera(input).pixels == empty.pixels);
    camera.mount.rotation = turn;
    assert(camera(input).pixel(x,y) == wall);

    // A long body across the view obscures the wall until it turns end-on.
    auto& other = world.bodies.emplace_back(1, Vec3{0.08,0.45,0.35}, Vec3{1,0,0.25});
    assert(camera(input).pixel(x,y) == 0);
    other.orientation = Quat::axisAngle({0,0,1},pi/2);
    assert(camera(input).pixel(x,y) == wall);
}

static void floorTexture() {
    World world;
    world.bodies.emplace_back(1,Vec3{0.1,0.1,0.1},Vec3{0,0,1});
    world.obstacles.push_back({{0,0,-0.1},{2,2,0.1}});
    Camera camera{{{}, Quat::axisAngle({0,1,0},pi/2)}};
    camera.floorPaint = [](double x, double y) {
        return x > 0.5 && y > 0.5 ? 0xfe3210u : 0x123456u;
    };
    // At a height of one meter each pixel spans 1/320 meter.
    const auto image = camera({world,0,0,1.0/240});
    assert(image.pixel(159,79) == 0xfe3210);
    assert(image.pixel(160,79) == 0x123456);
    assert(image.pixel(159,80) == 0x123456);
}

int main() {
    perspective();
    floorTexture();
    std::puts("Camera tests passed");
}
