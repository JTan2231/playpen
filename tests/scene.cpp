#include "../demo/render.hpp"
#include <cassert>
#include <cstdio>

static void sensorFeedback() {
    using namespace demo;
    Scene reference;
    assert(reference.rover.sensors.latest(imu).tick == 0);
    assert(reference.quad.sensors.latest(camera).tick == 0);
    while (reference.ticks < 2*Scene::hz) reference.step();

    // Move each robot sideways relative to a visible landmark without
    // changing its velocity. Neither IMU can sense a position offset.
    Scene shifted = reference;
    shifted.world.bodies[0].position.y += 0.12;
    shifted.world.bodies[1].position.x += 0.12;
    const int lastFrame = reference.ticks;
    const int nextFrame = lastFrame + Scene::hz/15;
    while (shifted.ticks < nextFrame) {
        assert(shifted.rover.sensors.latest(camera).tick == lastFrame);
        assert(shifted.quad.sensors.latest(camera).tick == lastFrame);
        reference.step();
        shifted.step();
        assert(shifted.rover.sensors.latest(imu).tick == shifted.ticks);
        assert(shifted.quad.sensors.latest(imu).tick == shifted.ticks);
        assert(std::abs(shifted.rover.wheels[0].steer - reference.rover.wheels[0].steer) < 1e-9);
        assert(std::abs(shifted.quad.speed[0] - reference.quad.speed[0]) < 1e-9);
    }
    // The next commands should now respond to the new views.
    assert(shifted.rover.sensors.latest(camera).tick == nextFrame);
    assert(shifted.quad.sensors.latest(camera).tick == nextFrame);
    shifted.step();
    reference.step();
    assert(shifted.rover.wheels[0].steer < reference.rover.wheels[0].steer - 0.01);
    assert(std::abs(shifted.quad.speed[0] - reference.quad.speed[0]) > 0.01);
}

int main() {
    sensorFeedback();
    demo::Scene scene;
    demo::Renderer display(scene);
    const auto* frame = display.frame(scene);
    const std::vector<demo::Color> initial(frame,frame + demo::width*demo::height);
    double peak = 0, maxSpeed = 0;
    while (scene.ticks < demo::Scene::duration * demo::Scene::hz) {
        scene.step();
        auto& car = scene.car();
        auto& drone = scene.drone();
        const auto rear = car.localToWorld({-robots::Rover::axle,0,0});
        assert(sim::length(rear - demo::course(scene.distance + demo::startLine)) < 0.35);
        assert(drone.position.z > 0.09 && drone.position.z < 2.0);
        assert(drone.orientation.rotate({0,0,1}).z > 0.92);
        peak = std::max(peak, drone.position.z);
        maxSpeed = std::max(maxSpeed, sim::length(car.velocity));
        if (scene.ticks % demo::Scene::hz == 0) display.frame(scene);
    }
    const demo::Scene reset;
    assert(maxSpeed > 2.2 && peak > 1.7);
    assert(std::abs(scene.distance - 2*demo::lap) < 0.02);
    assert(sim::length(scene.car().position - reset.car().position) < 0.02);
    assert(sim::length(scene.drone().position - reset.drone().position) < 0.01);
    assert(sim::length(scene.car().velocity) < 0.01);
    assert(sim::length(scene.drone().velocity) < 0.01);
    scene.world.bodies[0].position = {-15,0,0};
    scene.world.bodies[1].position = {7,0,10};
    display.frame(scene);
    // The reference belongs to another world. It appears when positions
    // diverge and disappears without changing subsequent frames.
    demo::Scene damaged(demo::findScenario("left")), healthy;
    while (damaged.ticks < 4*demo::Scene::hz) {
        damaged.step();
        healthy.step();
    }
    frame = display.frame(damaged);
    const std::vector<demo::Color> plain(frame,frame + demo::width*demo::height);
    assert(!std::equal(plain.begin(),plain.end(),display.frame(damaged,&healthy)));
    assert(std::equal(plain.begin(),plain.end(),display.frame(damaged,&damaged)));
    // Redrawing the opening pose must leave no trails from previous frames.
    assert(std::equal(initial.begin(),initial.end(),display.frame(reset)));
    std::puts("Choreography and rendering tests passed");
}
