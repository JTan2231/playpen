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

// Substitute a scripted host so the test can force a route around a
// corner. Only the host sees the destinations. The quad gets motor speeds.
struct ScriptedHost {
    Pilot pilot;
    SurveyRoute route;
    RoomScan scan;

    void fly(Scene& scene, std::optional<Viewpoint> goal = {}) {
        const auto& sensors = scene.quad.sensors;
        const auto& motion = sensors.latest(imu);
        const auto& frame = sensors.latest(camera);
        const auto* image = frame.tick == motion.tick ? &frame : nullptr;
        scan.read(motion,image);
        route.nextLeg(motion.tick,goal,scan.map(),sensors.config().cameraPeriod);
        const auto target = route.target(motion.tick,pilot.plan);
        scene.quad.nodes.motors = pilot.fly(motion,image,sensors.config().lens,target);
        scene.step();

        // A conservative envelope for the chassis and four spinning propellers.
        const auto up = scene.drone().orientation.rotate({0,0,1});
        const double radius = length(scene.drone().half);
        const double vertical = Quadcopter::halfHeight + radius*std::hypot(up.x,up.y);
        assert(clear(scene,scene.drone().position,{radius,radius,vertical}));
    }
};

int main() {
    Scenario preset = *findScenario("room");
    preset.room->map.seed = 17;
    preset.room->guided = true;
    auto setup = setupFor(&preset);
    setup.network = {};
    Scene scene(setup);
    ScriptedHost host{{survey},{},RoomScan(scene.quad.sensors.config().lens,survey.surfaces)};

    while (scene.ticks < orbitEnd) host.fly(scene);

    // Turn from the main hallway into its side branch and continue into
    // the room beyond. Only the test uses the floor plan to select goals.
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
            host.fly(scene,Viewpoint{target-roomPad,yaw});
            for (int t = 1; t < legTicks; ++t) host.fly(scene);
            assert(host.route.returnStart < 0 && length(scene.drone().position-target) < 0.1);
        }
        if (i == 3) {
            // The host rejects an attempted shortcut through the side wall.
            auto unsafe = host.route;
            unsafe.nextLeg(scene.ticks,Viewpoint{goal-roomPad+Vec3{2.4,0,0},yaw},
                           host.scan.map(),framePeriod);
            assert(unsafe.blocked && unsafe.returnStart == scene.ticks);
        }
        from = goal;
    }

    // Confirm that a straight flight home would pass through a wall.
    bool blocked = false;
    for (int i = 1; i < 1000; ++i)
        if (!clear(scene,from+(home-from)*(i/1000.),{})) blocked = true;
    assert(blocked);

    // Stop exploring. The host must fly back around the corner before descent.
    const int start = scene.ticks;
    constexpr int landing = Scene::duration*Scene::hz-orbitEnd;
    do {
        host.fly(scene);
        assert(host.route.returnStart == start && !host.route.blocked);
        assert(scene.ticks-start <= 2*(start-orbitEnd)+landing);
        const Vec3 p = scene.drone().position-roomPad;
        if (scene.ticks < host.route.descentTick()) assert(p.z > 1.8);
        else assert(std::hypot(p.x,p.y) < 0.1);
    } while (scene.ticks < host.route.descentTick()+landing);
    assert(length(scene.drone().position-roomStart) < 0.05);
    assert(length(scene.drone().velocity) < 0.01);
    std::puts("Indoor host-directed return test passed");
}
