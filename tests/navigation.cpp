#include "../demo/navigation.hpp"
#include "../demo/discovery.hpp"
#include "../demo/indoor.hpp"
#include <cassert>
#include <cstdio>

using namespace demo;
using sim::Vec3;

constexpr Vec3 start{3,5,roomHeight}, corner{7,5,roomHeight}, beyond{7,8,roomHeight};

// A room west of x=5 opens into a hallway running north. Observing from
// both sides reveals the turn even when the opening is too narrow to fly.
static Navigation mapCorner(double width) {
    sim::World world;
    world.bodies.emplace_back();
    world.obstacles = {
        {{1,5,1.5},{0.1,2,1.5}}, {{5,3,1.5},{4,0.1,1.5}},
        {{3,7,1.5},{2,0.1,1.5}}, {{9,10,1.5},{0.1,7,1.5}},
        {{5,4-width/4,1.5},{0.1,1-width/4,1.5}},
        {{5,11+width/4,1.5},{0.1,6-width/4,1.5}},
        {{5,5,2.75},{0.1,width/2,0.25}}
    };
    Navigation nav;
    auto& body = world.bodies.front();
    for (Vec3 p : {start,corner}) {
        body.position = p;
        body.orientation = sim::Quat::axisAngle({0,0,1},p.x);
        const auto scan = robots::Lidar{}({world,0,0,1.0/tickRate});
        nav.observe(p,body.orientation,scan);
    }
    return nav;
}

static void clearance() {
    Navigation empty;
    assert(empty.clear(surveyMin,surveyMax));
    assert(!empty.clear(start,corner) && empty.routes(start).empty());

    const auto nav = mapCorner(2.2);
    assert(nav.clear(start,corner) && nav.clear(corner,beyond));
    assert(!nav.clear(corner,{7,12,roomHeight})); // Beyond sensor range.
    assert(!nav.clear(start,{7,5,2.8}));          // Above the lintel opening.
    assert(!nav.clear(start,{7,6.8,roomHeight})); // Center fits, rotors do not.
    const auto narrow = mapCorner(0.8);
    assert(!narrow.clear(start,corner));
    for (const auto& r : narrow.routes(start)) assert(r.goal.x < 5);
}

static void aroundCorner() {
    const auto nav = mapCorner(2.2);
    assert(!nav.clear(start,beyond));
    bool found = false;
    for (const auto& r : nav.routes(start)) {
        assert(nav.clear(start,r.step) && length(r.step-start) <= maxStep);
        if (r.goal.x > 5 && r.goal.y > 7 && !nav.clear(start,r.goal)) {
            assert(r.step.x > start.x && r.weight > 0);
            found = true;
        }
    }
    assert(found);
}

static void discoveryPriority() {
    Navigation nav;
    const Viewpoint origin{{0,10,roomHeight},0};
    robots::LidarScan scan;
    scan.distances.fill(scan.range);
    nav.observe(origin.position,{},scan);
    const robots::CameraMount lens{{},sim::Quat::axisAngle({0,1,0},sim::pi/2)};
    Discovery discovery;
    // The same map has openings in both directions. Change only which
    // patch of the floor yielded new observations on the last look.
    for (int sign : {1,-1}) {
        const Vec3 p = origin.position+Vec3{0,sign*2.75,0};
        discovery.beginView(p,lens.rotation);
        for (int i = -5; i <= 5; ++i)
            for (int j = -5; j <= 5; ++j)
                discovery.observe({p.x+0.1*i,p.y+0.1*j,1},2,1);
        const auto next = discovery.nextView(origin,lens,nav);
        assert(sign*(next.position.y-origin.position.y) > 2);
        discovery.beginView(p,lens.rotation);
    }
}

// Give the planner only range readings from a baseline lap and from the
// legs it selects. With equal RGB scores it should explore new openings.
static void explore(unsigned seed) {
    Room room;
    room.seed = seed;
    sim::World world;
    const auto indoor = makeIndoor(room,world.obstacles);
    auto& quad = world.bodies.emplace_back();
    Navigation nav;
    Discovery discovery;
    auto observe = [&](Vec3 p, double yaw) {
        quad.position = p+roomPad;
        quad.orientation = sim::Quat::axisAngle({0,0,1},yaw);
        nav.observe(p,quad.orientation,robots::Lidar{}({world,0,0,1.0/tickRate}));
    };
    for (int i = 0; i < 80; ++i) {
        const double a = 2*sim::pi*i/80;
        observe({roomRadiusX*(1-std::cos(a)),-roomRadiusY*std::sin(a),roomHeight},a);
    }
    Viewpoint view;
    bool entered = false;
    // Exercise a fixed sample of decisions with no live discovery signal.
    for (int leg = 0; leg < 30; ++leg) {
        const auto next = discovery.nextView(view,{},nav);
        const auto step = next.position-view.position;
        assert(length(step) <= maxStep && std::abs(next.yaw-view.yaw) <= maxTurn+1e-9);
        assert(nav.clear(view.position,next.position));
        for (int i = 1; i <= 12; ++i) {
            const double u = i/12.;
            observe(view.position+u*step,view.yaw+u*(next.yaw-view.yaw));
            for (const auto& w : indoor.walls) {
                const auto& b = world.obstacles[w.obstacle];
                const auto d = quad.position-b.center;
                assert(std::abs(d.z) >= b.half.z+0.18 || std::abs(d.x) >= b.half.x+0.52 ||
                       std::abs(d.y) >= b.half.y+0.52);
            }
        }
        for (std::size_t i = 3; i < indoor.spaces.size(); ++i) {
            const auto& s = indoor.spaces[i];
            const auto d = quad.position-s.center;
            if (std::abs(d.x) < s.half.x-0.5 && std::abs(d.y) < s.half.y-0.5) entered = true;
        }
        view = next;
    }
    assert(entered);
}

int main() {
    clearance();
    aroundCorner();
    discoveryPriority();
    for (unsigned seed : {1,4,7,17,23,42,57,58,125}) explore(seed);
    std::puts("Indoor navigation tests passed");
}
