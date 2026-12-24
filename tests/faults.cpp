#include "../demo/scene.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace demo;

static void advanceTo(Scene& s, double seconds) {
    const int tick = std::lround(seconds * Scene::hz);
    while (s.ticks < tick) s.step();
}

static void singleMotor() {
    Scene healthy(findScenario("healthy")), weak(findScenario("weak")), cut(findScenario("single"));
    for (Scene* s : {&healthy, &weak, &cut}) {
        advanceTo(*s, 0.65);
        s->step();
    }
    // Launch saturates the drive command. Only the front-left motor is affected.
    const double full = healthy.rover->outputs.wheels[0].speed;
    assert(full > 0 && std::abs(weak.rover->outputs.wheels[0].speed / full - 0.8) < 0.01);
    assert(std::abs(cut.rover->outputs.wheels[0].speed) < 1e-6);
    assert(cut.rover->outputs.wheels[1].speed == healthy.rover->outputs.wheels[1].speed);
    assert(weak.quad.outputs.speed[0] < healthy.quad.outputs.speed[0]);

    advanceTo(healthy, 3.2);
    advanceTo(cut, 3.2);
    assert(cut.distance < healthy.distance && cut.rover->outputs.wheels[0].speed > 5); // Free rolling.
    assert(cut.quad.outputs.speed == healthy.quad.outputs.speed);
    cut.step();
    assert(cut.quad.outputs.speed[0] > 0 && cut.quad.outputs.speed[0] < healthy.quad.outputs.speed[0]);
    advanceTo(cut, 3.7);
    assert(cut.quad.outputs.speed[0] < 1);
}

static void dropout() {
    Scene brief(findScenario("short")), extended(findScenario("long"));
    advanceTo(brief, 3.7);
    advanceTo(extended, 3.7);
    assert(brief.quad.outputs.speed[0] > 100 && extended.quad.outputs.speed[0] < 1);
    advanceTo(extended, 3.9);
    assert(extended.quad.outputs.speed[0] > 100);
    advanceTo(brief, 7);
    advanceTo(extended, 7);
    assert(brief.drone().position.z > 1.2 && extended.drone().position.z < 0.7);
}

int main() {
    assert(findScenario("healthy") && !findScenario("unknown"));
    singleMotor();
    dropout();

    // Compare before impact. Losing the left pair tips the body, while
    // losing a diagonal pair leaves two rotors spinning in the same direction.
    Scene left(findScenario("left")), diagonal(findScenario("diagonal"));
    advanceTo(left, 3.75);
    advanceTo(diagonal, 3.75);
    assert(left.distance > 4 && left.distance < 6);
    assert(diagonal.distance > 4 && diagonal.distance < 6);
    assert(left.drone().orientation.rotate({0,0,1}).z < 0.75);
    assert(diagonal.drone().orientation.rotate({0,0,1}).z > 0.95);
    assert(diagonal.drone().omega.z > 0.3);

    Scene blackout(findScenario("blackout"));
    advanceTo(blackout, 19);
    for (double w : blackout.quad.outputs.speed) assert(w < 1);
    advanceTo(blackout, Scene::duration);
    assert(blackout.distance > 2*lap + 2 && sim::length(blackout.car().velocity) > 1);
    std::puts("Motor fault tests passed");
}
