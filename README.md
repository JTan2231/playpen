# Playpen

A simple physics simulator to serve as a probe for my interest in robotics and more "physical" programming.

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
| `make sensors` | Play the healthy run and five sensor fault cases once |
| `make room` | Fly the quadcopter through a random indoor layout, then explore its Gaussian splat in the same window |
| `./playpen --once` | Play one cycle and exit |
| `./playpen --terminal` | Force the lower-resolution ANSI true-color view |
| `./playpen --frame 10 > shot.ppm` | Render the scene at 10 seconds to a binary PPM |
| `./playpen --headless` | Run one cycle at full speed and print measurements |
| `make bench` | Time 100 cycles of physics and control without graphics |
| `make test` | Run contact, vehicle, sensor, motor fault, choreography, network, reconstruction and rendering tests |
| `make clean` | Remove the executable and build products |

The Linux window uses a local X11 or XWayland display directly over a Unix socket. It supports little-endian hosts with a 24-bit display and 32-bit pixel storage. If the window is unavailable, the demo uses the terminal. On Unix with neither a window nor an interactive terminal, it runs headless.

## Robots and demos

[`robots/robot.hpp`](robots/robot.hpp) defines a robot as its node network, configured sensor streams and physical outputs. Each instance owns its state, including sensor history, noise generators and any Wi-Fi queues. The physics world owns the moving bodies.

| Factory | Nodes | Outputs |
| --- | --- | --- |
| `makeRover` | Driver following a `DrivePlan` | Wheel torques and steering |
| `makeQuadcopter` | Pilot following a `FlightPlan`, with an optional scan host | Four rotors |
| `makeGuidedQuadcopter` | Pilot, onboard navigation and a scan host that sends guidance over Wi-Fi | Four rotors |

Start with `roverSensors` or `quadSensors` and change the mount, sample periods, history lengths, seed or noise levels in `SensorConfig`. Both the pilot and scan host use that mount. Guided plans use launch-relative coordinates and reach the hover point `Viewpoint{}` at `orbitEnd`. The pilot inserts any survey legs there before resuming the planned descent.

To run robots in your own world, add their chassis, then call `sample(world, bodyIndex, 0)` on each robot. For each tick, call `apply(world, bodyIndex)` on all robots, advance the world once by `1.0 / robots::tickRate`, then sample all robots at the new tick. Sampling also advances network deliveries. Call `finish()` on the network after the last sample to drain pending packets. [The standalone test](tests/robots.cpp) runs all three robots together without demo code.

[`demo/setup.cpp`](demo/setup.cpp) pairs robot factories and starting positions with a `MapSource`. A source returns a fresh map containing obstacles, camera appearance and any indoor layout data. The built-in sources are the fixed `courseMap` and the seeded `IndoorSource`. [Routes](demo/routes.cpp) supply motion targets, and [scenarios](demo/scenarios.hpp) schedule faults. A demo can change maps while keeping the same robots and routes.

```cpp
auto setup = demo::setupFor(demo::findScenario("room"));
setup.map = demo::IndoorSource{42, 5};
demo::Scene scene(setup);
```

## Indoor quadcopter circuit

`./playpen --scenario room` generates **6 to 10 connected rooms and hallways in total**. Use `--spaces N` to choose an exact total from 3 to 12. Each new space can attach to either a room or a hallway. Doorways line up on both sides of a shared wall, and each space has its own ceiling.

| Space | Floor dimensions including walls | Ceiling height |
| --- | --- | --- |
| Room | 4.5–8 m per side | 3–5 m |
| Main hallway | 5–6.5 m long, 4.25–4.5 m wide | 3.5–4 m |
| Branch hallway | 4–8 m long, 2–3 m wide | 2.75–3.5 m |

The 24 s flight starts in one room, crosses the main hallway to a second room and returns through the hallway to land on the same pad. The quad flies an inward-facing ellipse at a center height of 2 m. The generator keeps the pad and doorways clear and all cartons below 1.4 m. The overview shows hallways in teal and cuts away ceilings and walls that would hide the floor. The physics and live 15 Hz camera use the full structure.

Add **`--guided`** to explore the rest of the building after the initial lap. The quad can follow branches through multiple turns and return through doorways. The floor plan counts a visit when the quad enters the interior of a space. A flight can end before every space has been visited.

After landing, the window switches to the **Gaussian splat viewer**, including with `--once`. Drag with the left mouse button to orbit, the right or middle button to pan, and scroll to zoom. The arrow keys, **WASD** and **+ / −** do the same. Press **R** to reset the view or **Q** or **Escape** to quit. Near walls cut away as you orbit. The terminal fallback only shows the flight.

The quad sends RGB frames and IMU samples over simulated Wi-Fi to a **host node**. The host runs `RoomScan` on delivered samples. It estimates camera motion from the IMU, matches color boundaries across views, then fits axis-aligned planes. Repeated observations become colored, oriented 3D Gaussians. The CPU viewer projects them as ellipses and blends them in depth order. Expect gaps where the camera had little coverage and occasional depth errors near occlusions or repeated patterns.

The host and pilot each track motion relative to the launch marker, starting at rest. They know the baseline circuit, survey limits and camera calibration. The pilot can also recognize the marker in the onboard image. Neither node receives the room seed, layout, depth buffer or true vehicle pose. The simulator uses those details to generate sensor readings and draw the overview. Only tests compare the scan with the actual surfaces.

Each launch picks a random seed and a fixed camera angle. The seed also sets the prints on the cartons and the stripes on the wall panels. These patterns stay fixed throughout the flight in both views. Use `--seed` with the same space count to replay a layout and angle, or add `--camera-angle` to change only the view. Angles are relative to the quadcopter body, from 0° forward to 90° straight down. Put these options before the playback or capture command.

```sh
./playpen --scenario room --seed 42 --camera-angle 35 --once
./playpen --scenario room --spaces 12 --seed 42 --once
./playpen --scenario room --seed 42 --camera-angle 35 --camera quad 8 > onboard.ppm
./playpen --scenario room --seed 42 --camera-angle 90 --frame 8 > overview.ppm
./playpen --scenario room --seed 42 --camera-angle 35 --splat > scan.ppm
./playpen --scenario room --headless
```

`--splat` runs the full flight without a window and writes the initial viewer image. `--headless` reports the host's received samples, dropped frames and Gaussian count alongside the flight measurements.

### Room sensor noise

The quad uses only the camera and IMU, including on guided flights. Both are clean by default. Add `--noisy` to set both to **level 50**, or set individual levels with whole numbers from **1 to 100**. Without `--noisy`, sensors you leave out stay clean. With `--noisy`, explicit levels override the preset in either order.

```sh
./playpen --scenario room --seed 42 --camera-angle 35 --noisy --once
./playpen --scenario room --seed 42 --camera-noise 25 --once
./playpen --scenario room --seed 42 --camera-angle 35 --noisy --imu-noise 2 --headless
./playpen --scenario room --seed 17 --camera-angle 45.5 --min-gain 100 \
    --imu-noise 1 --camera-noise 5 --headless
```

Each level scales the noise linearly. Level 50 matches the IMU and camera noise in `--scenario noisy`.

| Option | Level 50 | Level 100 |
| --- | --- | --- |
| `--imu-noise N` | Up to ±0.1 m/s² and ±0.003 rad/s per axis | Up to ±0.2 m/s² and ±0.006 rad/s per axis |
| `--camera-noise N` | About 8% of pixels turn black or white | About 16% of pixels turn black or white |

Each sensor has its own repeatable noise sequence. The pilot, onboard preview and Wi-Fi upload use the same readings. The display and `--headless` report show the active noise levels.

IMU errors accumulate over time and can make the quad miss the pad. Camera noise can make familiar surfaces look new and prolong a guided search.

### Discovery and guided flight

With `--guided` the quad flies **one baseline ellipse** exactly as in the default run. At 20 s it finishes the lap above the pad. The host then chooses where to fly and which way to look from the scan so far. Change the seed while keeping the camera angle fixed to see how different layouts lead to different routes.

```sh
./playpen --scenario room --seed 17 --camera-angle 45.5 --headless
./playpen --scenario room --seed 17 --camera-angle 45.5 --guided --headless
./playpen --scenario room --seed 17 --camera-angle 45.5 --min-gain 2 --headless
./playpen --scenario room --seed 17 --camera-angle 45.5 --guided --once
```

**Discovery** estimates how much more a view might reveal from what the host learned there last time. The host divides 3D space into 10 cm cells and distinguishes the six possible surface orientations in each cell. A sample counts once, when the host first reconstructs that face in that cell. Multiple pixels and repeated sightings add nothing.

When enough camera motion allows another keyframe to be reconstructed, the host replaces the gain for the surfaces facing that view. It uses the same plane checks as the Gaussian scan, with only the evidence received so far. A view that reveals nothing clears its previous gain. Surfaces outside the view keep theirs. For example, if the last look left revealed 30 new samples and the last look right revealed 8, the host favors the left. If another look left adds only 2, the right now has priority.

**Finding openings.** The pilot and host each use their own IMU pose estimate and RGB frames to map where the quad can fly at 2 m. They recognize the floor paint and carton lid colors. Using the camera calibration, they project each candidate location into the image at floor level and at the maximum carton height of 1.4 m. A clear view of the floor or a low surface past that location gives evidence that a wall does not block the path. The quad turns toward openings to check them. Occluded areas may remain unexplored.

**Choosing the next view.** The host searches connected free space for frontiers, the edges where another camera view could reveal an unexplored area. It favors wider, closer openings and evaluates five headings for each proposed move. It scores the view using recent discoveries, distance from previous perspectives and how well the camera faces the route. A path can lead back through a familiar hallway to reach a new branch. When no reachable frontier remains, the host looks for productive views nearby using moves of 1.6 m and 2.4 m in 16 directions.

Each 2.8 s leg covers up to 2.8 m and turns up to 60°. The host checks the whole segment for rotor clearance and the pilot verifies it independently. Outside the known clear area of the baseline lap, the quad stays at 2 m and only crosses space it has judged clear from the camera frames. Inside that area it can climb to 3 m, or 2.6 m for shallow camera angles.

**When to land.** The host measures new surface samples per usable keyframe. The baseline orbit sets the reference rate. Each 16.8 s search pass covers six moves. The quad keeps exploring as long as the rate exceeds the cutoff, with no limit on flight time or number of passes.

The default cutoff is **5% of the baseline rate**. If the baseline averaged 200 new samples per keyframe, a pass averaging 10 or fewer triggers a return. Use `--min-gain 2` for a 2% cutoff or `--min-gain 0` to wait for a pass with no discoveries. A zero cutoff can lead to very long flights if even one new sample appears each pass.

The host makes the decision one second before each pass ends. Only keyframes reconstructed by then with at least one supported surface count. A view of familiar surfaces can contribute zero discoveries. Missing images and failed matches contribute no keyframes. The host needs at least three usable keyframes in each quarter of the measurement window and a nonzero baseline rate. Otherwise it ends the search for insufficient evidence.

**Returning home.** The pilot records each accepted leg locally. When the search ends, a proposed path is unsafe or a command is missing or at least half a second old, the pilot retraces the route without further guidance. It skips stops only when it can verify a clear shortcut. A direct return within the baseline area takes 6 s. A return through several doorways can take longer. The quad descends only after reaching the pad. If the baseline ends without a fresh request to continue, it is already over the pad and lands directly.

The **Host WiFi** panel shows the current view's discovery score. The guided display also shows the flight phase, latest rate relative to the baseline and cutoff. `--headless` reports each pass, spaces visited, why the search ended and the time to return. The viewer's total includes samples acquired during takeoff, return and landing, outside the rate measurements. A low discovery rate cannot establish that the scan is complete. Occlusions can hide surfaces, and triangulation errors can make familiar surfaces appear new.

### Room Wi-Fi

The simulator advances the world and the link in one process. The quad and host are the two simulated network endpoints. No real Wi-Fi adapter, driver setup or sockets are needed. The pilot, onboard preview and `--camera quad` always use the quad's local sensors. The **Host WiFi** panel shows what reached the host and, in guided mode, how many hints reached the quad.

| Room option | Default | Effect |
| --- | --- | --- |
| `--quad-network N` | `1` | Set the quad's network ID. Zero disconnects it. |
| `--host-network N` | `1` | The host can receive only on the same nonzero ID. |
| `--publish STREAMS` | `camera,imu` | Share `camera,imu`, `camera`, `imu` or `none`. Reconstruction needs both. |
| `--wifi-mbps N` | `150` | Set the independent payload rate in each direction in whole Mbps, from 1 to 10000. |
| `--guided` | off | Fly one baseline orbit, then follow host-selected viewpoints until discovery slows. Both streams and a connected link are required. |
| `--min-gain PCT` | `5` | Set the stopping threshold from 0 to 100 percent of the first orbit's discovery rate. Enables guided flight. |

The uncompressed 640×480 RGB8 camera at 15 Hz needs about 111 Mbps. The quad sends fresh samples in capture order with their original timestamps. If an upload is still in progress at the next exposure, the quad skips that frame and queues the IMU reading. The host finishes receiving queued samples after landing. The link models transmission time and congestion, without radio interference or protocol overhead.

In guided mode the host sends one reply for each accepted RGB frame paired with its IMU sample. The reply carries the exposure tick, a target position relative to launch, a heading and a survey, extend or land command. The return link starts transmission when the host receives the upload. The received count includes neutral hints, stale replies and any delivered after landing.

Try the same flight on a slower link, with a disconnected host or with only the camera published. The last two runs produce zero Gaussians.

```sh
./playpen --scenario room --seed 42 --wifi-mbps 60 --headless
./playpen --scenario room --seed 42 --host-network 2 --headless
./playpen --scenario room --seed 42 --publish camera --headless
```

## Sensor scenarios

`make sensors` shows the first eight seconds of each run. Pale blue copies follow the healthy trajectories. In the five fault cases, the display shows each robot's measured angular speed and the camera image its controller receives. An asterisk marks an active fault in the terminal.

| Scenario | What changes on both robots |
| --- | --- |
| `noisy` | Continuous jitter of up to ±0.1 m/s² and ±0.003 rad/s per IMU axis. About 8% of camera pixels turn black or white. |
| `spiky` | Starting at 2 s, one burst per second affects 16 IMU readings and one camera frame. Jitter reaches ±10 m/s² and ±0.25 rad/s, with about 70% of pixels corrupted. |
| `bias` | Fixed accelerometer offsets of (+0.007, −0.003, +0.004) m/s² and a +0.01 rad/s yaw rate offset. The camera stays clean. |
| `dropout` | The IMU and camera stop at 3.6 s and resume at 4 s. |
| `offline` | Both streams stop at 3.6 s for the rest of the run. |

The 240 Hz IMUs and 15 Hz cameras use separate, repeatable noise sequences. All cameras emit 640×480 RGB8 with a 90° horizontal field of view. The dashboard shows scaled previews. During outages the controllers keep the last samples with their original timestamps. The motors and physics keep running.

```sh
./playpen --sensors --headless                      # Compare full 24 s runs
./playpen --scenario dropout --once                 # Watch a full run
./playpen --scenario spiky --camera rover 2 > spike.ppm
```
