#include "../robots/robot.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace robots;

int main() {
    // The two pilots run the same launch-relative climb from different pads.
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

    auto guided = makeGuidedQuadcopter(climb);
    auto rover = makeRover(straight);
    auto scan = makeQuadcopter(climb,quadSensors,{},WifiSettings{});
    assert(!makeQuadcopter(climb).nodes.network);
    assert(scan.nodes.network && guided.nodes.network);
    constexpr int stop = 8*framePeriod;
    for (int tick = 0; tick <= stop; ++tick) {
        guided.sample(world,0,tick);
        rover.sample(world,1,tick);
        scan.sample(world,2,tick);
        if (tick == stop) break;
        guided.apply(world,0);
        rover.apply(world,1);
        scan.apply(world,2);
        world.step(1.0/tickRate);
    }
    assert(rover.outputs.wheels[0].speed > 0 && world.bodies[1].position.x > straight.start.x);
    assert(guided.outputs.speed[0] > 0 && world.bodies[0].position.z > localStart.z);
    assert(std::abs(world.bodies[0].position.z - world.bodies[2].position.z) < 1e-9);

    // Both hosts consume published frames. Only the guided pilot gets replies.
    const int frames = scan.nodes.network->host().frames();
    assert(frames > 0 && guided.nodes.network->host().frames() == frames);
    assert(!scan.nodes.hint && scan.nodes.network->stats().feedback == 0);
    assert(guided.nodes.hint && guided.nodes.hint->tick == stop-framePeriod);
    assert(guided.sensors.latest(camera).tick == stop);

    // Fork with one exposure in transit. Cut a rotor and drain only the copy.
    auto copy = guided;
    auto future = world;
    copy.apply(future,0,{1,0});
    future.step(1.0/tickRate);
    copy.sample(future,0,stop+1);
    copy.nodes.network->finish();
    assert(copy.outputs.speed[0] < guided.outputs.speed[0]);
    assert(copy.nodes.pilot.state.tick == stop && guided.nodes.pilot.state.tick == stop-1);
    assert(copy.sensors.latest(imu).tick == stop+1 && guided.sensors.latest(imu).tick == stop);
    assert(copy.nodes.network->host().frames() == frames+1);
    assert(guided.nodes.network->host().frames() == frames);
    std::puts("Standalone robot tests passed");
}
