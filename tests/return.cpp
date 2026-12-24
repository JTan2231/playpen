#include "../demo/routes.hpp"
#include "../demo/scene.hpp"
#include <cassert>
#include <cstdio>

using namespace demo;
using namespace robots;
using sim::Vec3;

// Ignore floor contact at landing. Check walls, lintels, ceilings and cartons.
static bool clear(const Scene& scene, Vec3 p, Vec3 half) {
    const auto& boxes = scene.world.obstacles;
    for (std::size_t i = scene.indoor.spaces.size(); i < boxes.size(); ++i) {
        const auto d = boxes[i].center-p, h = boxes[i].half+half;
        if (std::abs(d.x) < h.x && std::abs(d.y) < h.y && std::abs(d.z) < h.z) return false;
    }
    return true;
}

static void fly(Scene& scene, const std::optional<ScanHint>& hint = {}) {
    scene.quad.nodes.hint = hint;
    scene.step();
    // A conservative envelope for the chassis and four spinning propellers.
    const auto up = scene.drone().orientation.rotate({0,0,1});
    const double radius = length(scene.drone().half);
    const double vertical = robots::Quadcopter::halfHeight + radius*std::hypot(up.x,up.y);
    assert(clear(scene,scene.drone().position,{radius,radius,vertical}));
}

static void aim(Scene& scene, Vec3 target, double yaw) {
    const bool extend = (scene.ticks-orbitEnd)%passTicks == 0;
    const auto action = extend ? ScanAction::extend : ScanAction::survey;
    fly(scene,ScanHint{scene.ticks-1,{target-roomPad,yaw},action});
}

int main() {
    Scenario preset = *findScenario("room");
    preset.room->map.seed = 17;
    preset.room->guided = true;
    Scene scene(&preset);
    scene.quad.nodes.network.reset(); // Use scripted guidance instead of the scan host.

    while (scene.ticks < orbitEnd) fly(scene);

    // Turn from the main hallway into its side branch and continue into
    // the room beyond. Only the test uses the floor plan to send hints.
    const Vec3 home = roomPad + Viewpoint{}.position;
    // Face the branch during the approach so the onboard camera sees
    // the floor through the doorway before the first crossing request.
    const Vec3 branch = scene.indoor.spaces[3].center-scene.indoor.spaces[1].center;
    const double yaw = std::atan2(branch.y,branch.x);
    Vec3 from = home;
    for (int i : {1,3,4}) {
        Vec3 goal = scene.indoor.spaces[i].center;
        goal.z = roomHeight;
        // Stop inside the doorway while the floor is still visible.
        // Cartons at the center of the last room obscure the approach.
        if (i == 4) goal.y += scene.indoor.spaces[i].half.y - 1.0;
        const int legs = int(std::ceil(length(goal-from)/2.4));
        for (int leg = 1; leg <= legs; ++leg) {
            const Vec3 target = from + (goal-from)*(double(leg)/legs);
            aim(scene,target,yaw);
            for (int t = 1; t < legTicks; ++t) fly(scene);
            assert(!scene.returning() && length(scene.drone().position-target) < 0.1);
        }
        if (i == 3) {
            // A fresh hint through the side wall must also trigger a return.
            Scene unsafe = scene;
            aim(unsafe,goal+Vec3{2.4,0,0},yaw);
            assert(unsafe.unsafeHint() && unsafe.returning());
        }
        from = goal;
    }

    // Confirm that a straight flight home would pass through a wall.
    bool blocked = false;
    for (int i = 1; i < 1000; ++i)
        if (!clear(scene,from+(home-from)*(i/1000.),{})) blocked = true;
    assert(blocked);

    // The link goes silent. Require a safe return without another hint.
    const int lost = scene.ticks;
    constexpr int landing = Scene::duration*Scene::hz-orbitEnd;
    while (scene.ticks < scene.endTick()) {
        fly(scene);
        assert(scene.returning() && !scene.landingCommand() && !scene.unsafeHint());
        assert(scene.ticks-lost <= 2*(lost-orbitEnd)+landing);
        const Vec3 p = scene.drone().position-roomPad;
        if (scene.endTick()-scene.ticks > landing) assert(p.z > 1.8);
        else assert(std::hypot(p.x,p.y) < 0.1);
    }
    assert(length(scene.drone().position-roomStart) < 0.05);
    assert(length(scene.drone().velocity) < 0.01);
    std::puts("Indoor lost-link return test passed");
}
