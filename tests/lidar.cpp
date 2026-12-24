#include "../robots/lidar.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace robots;
using namespace sim;

static void ranges() {
    World world;
    world.bodies.resize(2);
    auto& quad = world.bodies[1];
    quad.position = {4,-3,2};
    const SensorInput input{world,1,0,1.0/240};
    Lidar lidar;
    const auto empty = lidar(input);
    for (float distance : empty.distances) assert(distance == LidarScan::range);
    assert(length(LidarScan::direction(90)-Vec3{0,1,0}) < 1e-9);

    world.obstacles = {
        {{6.1,-3,2},{0.1,4,0.1}}, // Thin strip at the scanner height.
        {{8.1,-3,2},{0.1,4,1}},   // Occluded.
        {{4,0.5,2},{4,0.5,1}},
        {{-2,-3,2},{0.5,4,1}}     // Beyond range.
    };
    const auto scan = lidar(input);
    assert(scan.distances[0] == 2 && scan.distances[90] == 3);
    assert(scan.distances[180] == 5 && scan.distances[270] == 5);
    assert(std::abs(scan.distances[45]-std::sqrt(8.0)) < 1e-6);
    quad.orientation = Quat::axisAngle({0,0,1},pi/2)*Quat::axisAngle({0,1,0},pi/4)
                     * Quat::axisAngle({1,0,0},pi/6);
    const auto turned = lidar(input);
    for (int i = 0; i < LidarScan::beams; ++i)
        assert(std::abs(turned.distances[i]-scan.distances[(i+90)%LidarScan::beams]) < 1e-6);
}

static void doorway() {
    World world;
    world.bodies.emplace_back();
    world.obstacles = {
        {{2.1,2,1.5},{0.1,1,1.5}}, {{2.1,-2,1.5},{0.1,1,1.5}},
        {{2.1,0,2.75},{0.1,1,0.25}}, // Lintel.
        {{1.1,0,0.5},{0.1,1,0.5}},   // Low carton.
        {{4.1,0,1.5},{0.1,3,1.5}}
    };
    auto scanAt = [&](double height) {
        world.bodies[0].position.z = height;
        return Lidar{}({world,0,0,1.0/240});
    };
    const auto scan = scanAt(2);
    assert(scan.distances[0] == 4);
    assert(scan.distances[45] < 3 && scan.distances[315] < 3);
    assert(scanAt(0.75).distances[0] == 1);
    assert(scanAt(2.75).distances[0] == 2);
    assert(scanAt(3.5).distances[0] == 5);
}

int main() {
    ranges();
    doorway();
    std::puts("Planar lidar tests passed");
}
