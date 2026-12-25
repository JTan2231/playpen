#include "../robots/robot.hpp"
#include "../robots/network.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace robots;

static void motorOnly() {
    sim::World world;
    world.bodies.push_back(Quadcopter::chassis({1,2,3}));
    world.bodies[0].omega = {0.5,-1,2};
    auto quad = makeGuidedQuadcopter();
    assert(!quad.nodes.local);
    quad.sample(world,0,0);
    quad.apply(world,0);
    assert(quad.outputs.speed == Motors{});

    // Even with a disturbed IMU, the response is exactly that of the
    // bare motors driven by the supplied four independent speeds.
    const Motors speeds{120,750,300,410};
    Quadcopter reference;
    auto body = world.bodies[0];
    reference.fly(body,speeds,1.0/tickRate);
    quad.sample(world,0,1,SensorFault::bias);
    quad.nodes.motors = speeds;
    quad.apply(world,0);
    assert(quad.outputs.speed == reference.speed);

    // With no new command, all four rotors spin down.
    quad.sample(world,0,2);
    quad.apply(world,0);
    reference.fly(body,{},1.0/tickRate);
    assert(quad.outputs.speed == reference.speed);
}

int main() {
    motorOnly();
    // The host and local pilot run the same climb from different pads.
    const FlightPlan climb{localStart, {}, [](double) {
        return Target{{0,0,1.5}, {}, {}, 0, 0};
    }};
    const DrivePlan straight{{Rover::axle,0,Rover::rideHeight}, {},
                             [](double s) { return Vec3{s,0,0}; }, 0, 5, 0};
    sim::World world;
    world.obstacles.push_back({{0,0,-0.1},{8,6,0.1}});
    world.bodies = {Quadcopter::chassis(localStart + Vec3{0,-3,0}),
                    Rover::chassis(straight.start),
                    Quadcopter::chassis(localStart + Vec3{0,3,0})};

    auto guided = makeGuidedQuadcopter();
    auto rover = makeRover(straight);
    auto scan = makeQuadcopter(climb);
    RoomNetwork control({},quadSensors,climb), passive({},quadSensors.lens);
    assert(scan.nodes.local && !guided.nodes.local);
    auto receive = [](QuadRobot& quad, RoomNetwork& network, int tick) {
        network.step(tick,quad.sensors);
        assert(network.command() && network.command()->tick == tick);
        quad.nodes.motors = network.command()->value;
    };
    constexpr int stop = 8*framePeriod;
    for (int tick = 0; tick <= stop; ++tick) {
        guided.sample(world,0,tick);
        receive(guided,control,tick);
        rover.sample(world,1,tick);
        scan.sample(world,2,tick);
        passive.step(tick,scan.sensors);
        for (int i = 0; i < 4; ++i)
            assert(std::abs(guided.nodes.motors[i]-scan.nodes.motors[i]) < 1e-9);
        if (tick == stop) break;
        guided.apply(world,0);
        rover.apply(world,1);
        scan.apply(world,2);
        world.step(1.0/tickRate);
    }
    assert(rover.outputs.wheels[0].speed > 0 && world.bodies[1].position.x > straight.start.x);
    assert(guided.outputs.speed[0] > 0 && world.bodies[0].position.z > localStart.z);
    assert(std::abs(world.bodies[0].position.z - world.bodies[2].position.z) < 1e-9);

    const int frames = passive.host().frames();
    assert(frames > 0 && control.host().frames() == frames);
    assert(!passive.command() && passive.stats().commands == 0);
    assert(control.stats().commands == stop+1);
    assert(guided.sensors.latest(camera).tick == stop);

    // Cut a rotor and advance only the copy through the next exposure.
    auto copy = guided;
    auto copiedControl = control;
    auto future = world;
    copy.apply(future,0,{1,0});
    future.step(1.0/tickRate);
    copy.sample(future,0,stop+1);
    receive(copy,copiedControl,stop+1);
    assert(copy.outputs.speed[0] < guided.outputs.speed[0]);
    assert(copy.nodes.motors != guided.nodes.motors);
    assert(copy.sensors.latest(imu).tick == stop+1 && guided.sensors.latest(imu).tick == stop);
    for (int tick = stop+2; tick <= stop+framePeriod; ++tick) {
        copy.apply(future,0,{1,0});
        future.step(1.0/tickRate);
        copy.sample(future,0,tick);
        receive(copy,copiedControl,tick);
    }
    assert(copiedControl.host().frames() == frames+1);
    assert(control.host().frames() == frames);
    assert(copiedControl.command()->tick == stop+framePeriod);
    assert(control.command()->tick == stop);
    std::puts("Standalone robot tests passed");
}
