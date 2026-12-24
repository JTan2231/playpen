#include "../demo/render.hpp"
#include "../demo/paint.hpp"
#include <cassert>
#include <cstdio>

using namespace demo;

static bool sameLayout(const Scene& a, const Scene& b) {
    const auto& left = a.world.obstacles;
    const auto& right = b.world.obstacles;
    return std::equal(left.begin(), left.end(), right.begin(), right.end(),
                      [](const sim::Box& x, const sim::Box& y) {
                          return length(x.center-y.center) == 0 && length(x.half-y.half) == 0;
                      });
}

static void layout(Scenario preset) {
    Scene scene(&preset), replay(&preset);
    assert(sameLayout(scene, replay));
    auto other = preset;
    other.room->cameraAngle = 0;
    assert(sameLayout(scene, Scene(&other)));
    ++other.room->seed;
    assert(!sameLayout(scene, Scene(&other)));
    const auto& boxes = scene.world.obstacles;
    assert(boxes.size() > Room::firstBox + 1);
    bool varied = false;
    for (std::size_t i = Room::firstBox; i < boxes.size(); ++i) {
        const auto& box = boxes[i];
        const auto h = box.half;
        if (length(h - boxes[Room::firstBox].half) > 0.01) varied = true;
        assert(h.x > 0 && h.y > 0 && h.z > 0 && box.center.z == h.z);
        assert(box.center.z + h.z < 1.5); // Clearance below the flight path.
        assert(std::abs(box.center.x) + h.x <= boxes.front().half.x);
        assert(std::abs(box.center.y) + h.y <= boxes.front().half.y);
        const auto offset = box.center - roomPad;
        assert(std::abs(offset.x) > markRadius + h.x || std::abs(offset.y) > markRadius + h.y);
        for (std::size_t j = 1; j < i; ++j) {
            const auto d = box.center - boxes[j].center, reach = h + boxes[j].half;
            assert(std::abs(d.x) >= reach.x || std::abs(d.y) >= reach.y || std::abs(d.z) >= reach.z);
        }
    }
    assert(varied);

    Renderer display(scene);
    const auto* frame = display.frame(scene);
    const std::vector<Color> initial(frame, frame + width*height);
    while (scene.ticks < 8*Scene::hz) scene.step();
    assert(!std::equal(initial.begin(),initial.end(),display.frame(scene)));
    assert(std::equal(initial.begin(),initial.end(),display.frame(replay)));
}

static void circuit(Scenario preset, double degrees) {
    preset.room->cameraAngle = degrees;
    Scene scene(&preset);
    assert(!scene.hasRover() && scene.world.bodies.size() == 1);
    assert(length(scene.drone().position - roomStart) < 1e-9);
    const robots::CameraMount mount{quadLens.offset, Quat::axisAngle({0,1,0}, degrees*sim::pi/180)};
    const robots::Camera lens{mount, roomPaint, nullptr, roomColors};
    double sweep = 0;
    while (scene.ticks < Scene::duration*Scene::hz) {
        const auto last = scene.drone().position;
        scene.step();
        const auto p = scene.drone().position;
        // Count the actual turns about the center, independent of flight speed.
        sweep += std::atan2(cross(last,p).z, last.x*p.x + last.y*p.y);
        assert(std::abs(std::hypot(p.x/3.4,p.y/1.85) - 1) < 0.2);
        if (scene.time() >= 4 && scene.time() <= 19) {
            assert(std::abs(p.z - 2) < 0.2);
            const auto front = scene.drone().orientation.rotate({1,0,0});
            assert(dot(front,sim::normalized({-p.x,-p.y,0})) > 0.96);
        }
        if (scene.ticks % Scene::hz == 0) {
            const auto& frame = scene.quad.sensors.latest(camera);
            assert(frame.tick == scene.ticks);
            assert(frame.value.pixels == lens({scene.world,0,scene.ticks,Scene::dt}).pixels);
        }
    }
    assert(std::abs(std::abs(sweep) - 2*sim::pi) < 0.05);
    assert(length(scene.drone().position - roomStart) < 0.05);
    assert(length(scene.drone().velocity) < 0.01);
}

int main() {
    const auto* room = findScenario("room");
    assert(room && room->room && !room->hasFault());
    Scenario preset = *room;
    preset.room->seed = 17;
    layout(preset);
    for (double degrees : {0.0, 45.5, 90.0}) circuit(preset, degrees);
    std::puts("Room circuit tests passed");
}
