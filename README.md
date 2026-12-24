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
| `make faults` | Play the healthy run and seven motor fault cases once |
| `./playpen --once` | Play one cycle and exit |
| `./playpen --terminal` | Force the lower-resolution ANSI true-color view |
| `./playpen --frame 10 > shot.ppm` | Render the scene at 10 seconds to a binary PPM |
| `./playpen --headless` | Run one cycle at full speed and print measurements |
| `make bench` | Time 100 cycles of physics and control without graphics |
| `make test` | Run contact, vehicle, flight, motor fault, choreography and rendering tests |
| `make clean` | Remove the executable and build products |

The Linux window uses a local X11 or XWayland display directly over a Unix socket. It supports little-endian hosts with a 24-bit display and 32-bit pixel storage. If the window is unavailable, the demo uses the terminal. On Unix with neither a window nor an interactive terminal, it runs headless.

## Motor fault scenarios

Run `make faults` for eight short comparisons on the original course. Each case starts from the same initial state and keeps both controllers running. The first seven clips show seconds 0–8. The last shows seconds 16–24 as the vehicles approach the same bend. The clock always shows simulation time.

The orange rover and turquoise quadcopter share the course. Pale blue copies show where each healthy robot would be at the same instant. They run in a separate world and disappear when the vehicles coincide. Red treads or rotor tips mark the affected motors. The matching speed bars show how fast each wheel or rotor is actually turning. In the terminal, an asterisk marks an active fault.

| Name | Fault on each robot | What to watch |
| --- | --- | --- |
| `healthy` | None | At 8 s the rover has covered 16.54 m and the quadcopter is flying across the course. |
| `weak` | Front left at 80% from 0.65 s | The rover trails by 8 cm at 8 s. The quadcopter flies about 35 cm lower. |
| `short` | Front left out for 400 ms | The rover loses 18 cm by 8 s. The quadcopter clips the wall but regains its path. |
| `long` | Front left out for 600 ms | The rover loses 24 cm by 8 s. The quadcopter hits the floor and wall and ends up on its side. |
| `single` | Front left out for the rest of the run | The unpowered wheel rolls along. The quadcopter tips against the wall. |
| `left` | Both left motors out | The rover follows the bend on right-side drive. The quadcopter tilts about 58° at 3.75 s. |
| `diagonal` | Front left and rear right out | The rover falls about as far behind as in `left`. The quadcopter turns as it falls, with only 6° of tilt at 3.75 s. |
| `blackout` | All four motors on each robot out at 18 s | The quadcopter hits the rover near 18.4 s. Without motor braking, the rover passes its stopping point by 6.25 m at 24 s. |

For `short`, `long`, `single`, `left` and `diagonal`, the rover loses power at launch (0.65 s) and the quadcopter loses power in flight (3.20 s). The two start times expose the effect on acceleration and airborne stability. These outcomes depend on the flight path, obstacles and controller. The two dropout lengths do not establish a general recovery threshold.

```sh
./playpen --faults                       # Loop the reel
./playpen --faults --headless            # Compare all cases at fixed times
./playpen --scenario short --once        # Watch one full 24 s run
./playpen --scenario left --frame 3.75 > left.ppm
./playpen --scenario diagonal --frame 3.75 > diagonal.ppm
```

In [demo/scenarios.hpp](demo/scenarios.hpp), each preset selects front left (FL), front right (FR), rear left (RL) or rear right (RR) motors. The gain scales each selected motor's bounded command, including braking torque on the rover. On the quadcopter it scales target rotor speed. For the same original command, 80% speed gives 64% steady thrust. The controller can still change its commands. Zero torque allows the wheel to roll, and a zero speed target lets a rotor spin down. Steering stays active. The simulation models neither seized bearings nor crash damage.

In these comparisons, course progress follows the rover's rear axle. Quadcopter altitude is the height of its body center above the floor. Tilt is the angle between the body’s up axis and vertical, so turning about vertical alone adds no tilt.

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
