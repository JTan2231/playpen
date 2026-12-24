#include "../demo/render.hpp"
#include <cassert>
#include <cstdio>

int main() {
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
    // Redrawing the opening pose must leave no trails from previous frames.
    assert(std::equal(initial.begin(),initial.end(),display.frame(reset)));
    std::puts("Choreography and rendering tests passed");
}
