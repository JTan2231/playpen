# Playpen

A small C++17 rigid-body simulator and a 24-second robotics demo. An orange rover drives two laps and brakes. A turquoise quadcopter takes off, flies over the obstacles and lands on the pad. The controllers send motor and steering commands. The simulation computes both poses.

## Run

A C++17 compiler and GNU Make are enough to build it. There are no external libraries, assets or package downloads.

```sh
make run
```

The demo loops. Press **Q** or **Escape** in the window, or **Ctrl+C** in the terminal. The display shows speed, height above the starting floor and average RPM. Each group of four bars shows individual wheel or rotor speeds.

| Command | Result |
| --- | --- |
| `make` | Build `./playpen` |
| `./playpen --once` | Play one cycle and exit |
| `./playpen --terminal` | Force the lower-resolution ANSI true-color view |
| `./playpen --frame 10 > shot.ppm` | Render the scene at 10 seconds to a binary PPM |
| `./playpen --headless` | Run one cycle at full speed and print measurements |
| `make bench` | Time 100 cycles of physics and control without graphics |
| `make test` | Run contact, vehicle, flight, choreography and rendering tests |
| `make clean` | Remove the executable and build products |

The Linux window uses a local X11 or XWayland display directly over a Unix socket. It supports little-endian hosts with a 24-bit display and 32-bit pixel storage. If the window is unavailable, the demo uses the terminal. On Unix with neither a window nor an interactive terminal, it runs headless.

## Change the simulation

- [physics/](physics/) contains the reusable engine. Create a `sim::World`, add bodies and static boxes, apply forces or impulses, and call `world.step(dt)`. Use SI units and a fixed positive timestep. World Z points up. A robot's local X points forward and Y points left.
- [robots/vehicles.cpp](robots/vehicles.cpp) contains the two vehicle models. `Rover::drive` takes four motor torques in N·m and steering in radians. `Quadcopter::fly` takes four target angular speeds in rad/s. Both use front left, front right, rear left, rear right order.
- [demo/scene.cpp](demo/scene.cpp) defines the map, route and feedback controllers. Edit the boxes in `Scene::Scene` or the timed waypoints in `pilot`. The first box is the floor. Coordinates of the remaining boxes give centers and half-extents in meters. The renderer caches this static geometry at startup.
- [demo/main.cpp](demo/main.cpp) runs the display or benchmark. Physics advances at 240 Hz, with four steps per window frame at 60 fps. Neither the engine nor the vehicle models need a display.

For example, this applies a force one meter forward of a body's center for one step.

```cpp
#include "physics/world.hpp"

int main() {
    sim::World world;
    world.obstacles.push_back({{0,0,-0.1}, {5,5,0.1}});
    auto& body = world.bodies.emplace_back(2.0, sim::Vec3{1,0.4,0.2}, sim::Vec3{0,0,1});
    body.applyForce({0,0,12}, body.localToWorld({1,0,0}));
    world.step(1.0 / 240);
}
```

Compile the example with `physics/contacts.cpp`. Forces and torques clear after each step. Impulses take effect immediately.

## Model and limits

The engine integrates linear and angular motion with quaternion orientation and solid-box inertia. It tests oriented boxes for overlap, clips contact faces, then applies eight passes of normal and friction impulses. It reuses the contact buffer across steps. Collision detection is discrete, so fast objects can cross thin obstacles in a single step. Dynamic pair checks grow quadratically with body count.

Each wheel has inertia, motor torque, spring-damper suspension and a friction limit shared between driving and cornering. Wheels contact horizontal tops of static boxes. The chassis handles wall impacts. Steering uses Ackermann geometry.

Each rotor spins up over time. Thrust scales with angular speed squared and acts at the rotor mount. Opposite pairs counter-rotate, producing reaction torques for yaw. A feedback controller changes individual motor commands to stabilize the drone. Drag and lift are simplified. The model omits blade aerodynamics, propeller wash, ground effect and battery dynamics.
