#include "../robots/discovery.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using robots::Discovery;
using sim::Quat;
using sim::Vec3;

static const Quat east{}, west = Quat::axisAngle({0,0,1},sim::pi);

static void directions() {
    Discovery map;
    const Vec3 eye{0,0,2};
    auto score = [&](Quat view) { return map.score(eye,view); };

    map.beginView(eye,east);
    for (double y : {-0.2,0.0,0.2}) map.observe({2,y,2},0,-1);
    map.observe({2.01,0,2.02},0,-1); // Another pixel on the same surface sample.
    assert(map.learned() == 3 && map.total() == 3);

    map.beginView(eye,west);
    map.observe({-2,-0.2,2},0,1);
    map.observe({-2,0,2},0,1);
    assert(map.learned() == 2 && map.total() == 5);
    assert(score(east) == 3 && score(west) == 2);

    // A less productive return visit reverses the priority even though
    // the east side still has more accumulated information.
    map.beginView(eye,east);
    map.observe({2,0,2},0,-1);
    map.observe({2,0,2.2},0,-1);
    assert(map.learned() == 1 && map.total() == 6);
    assert(score(east) == 1 && score(west) == 2);

    map.beginView(eye,west); // No successful matches.
    assert(map.learned() == 0 && score(west) == 0 && score(east) == 1);
    map.beginView(eye,east);
    map.observe({2,0,2.2},0,-1);
    assert(score(east) == 0 && map.learned() == 0 && map.total() == 6);
}

static void overlap() {
    Discovery map;
    // The map follows observations, even far from the planned orbit.
    const Vec3 eye{30,0,2};
    map.beginView(eye,east);
    map.observe({32,-1,2},0,-1);
    map.observe({32, 1,2},0,-1);
    assert(map.score(eye,east) == 2);

    const auto left = Quat::axisAngle({0,0,1},sim::pi/4);
    const auto right = Quat::axisAngle({0,0,1},-sim::pi/4);
    map.beginView(eye,left);
    assert(map.score(eye,left) == 0 && map.score(eye,right) == 1);
    assert(map.score(eye,east) == 1);
}

static void faces() {
    Discovery map;
    const Vec3 left{-3,0,2}, right{3,0,2}, point{0,0,1};
    map.beginView(left,east);
    map.observe(point,0,-1);
    map.observe(point,2,1); // A horizontal face in the same cell.
    assert(map.score(left,east) == 2 && map.score(right,west) == 1);

    // From the opposite side only the horizontal face is revisited.
    map.beginView(right,west);
    map.observe(point,0,1);
    assert(map.learned() == 1 && map.total() == 3);
    assert(map.score(left,east) == 1 && map.score(right,west) == 1);
    map.beginView(right,west);
    assert(map.score(left,east) == 1 && map.score(right,west) == 0);
}

static void destinations() {
    Discovery map;
    const robots::Viewpoint start{{3.4,0,2},0};
    const robots::CameraMount lens{{},Quat::axisAngle({0,1,0},sim::pi/2)};
    const Vec3 left{3.4,2,2.6}, right{3.4,-2,2.6};
    map.beginView(left,lens.rotation);
    for (int i = -5; i <= 5; ++i) map.observe({3.4+i*0.1,2.7,1.4},2,1);
    map.beginView(right,lens.rotation);
    map.observe({3.4,-2.7,1.4},2,1);

    // Same pose and lens. Only which surfaces yielded new information
    // changes. With a downward lens this requires a lateral translation.
    const auto first = map.nextView(start,lens);
    assert(first.position.y > 0.5);
    map.beginView(left,lens.rotation);
    const auto next = map.nextView(start,lens);
    assert(next.position.y < -0.5);

    // With no remaining gain, explore fresh space rather than hovering
    // or repeatedly choosing the same fallback.
    map.beginView(right,lens.rotation);
    const auto explore = map.nextView(start,lens);
    map.beginView(explore.position,lens.rotation);
    const auto other = map.nextView(start,lens);
    assert(length(other.position-explore.position) > 1);
    assert(std::hypot(other.position.x-start.position.x,other.position.y) > 1);
}

int main() {
    directions();
    overlap();
    faces();
    destinations();
    std::puts("Room discovery tests passed");
}
