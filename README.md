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
| `make room` | Fly the quadcopter through a random room, then explore its Gaussian splat in the same window |
| `./playpen --once` | Play one cycle and exit |
| `./playpen --terminal` | Force the lower-resolution ANSI true-color view |
| `./playpen --frame 10 > shot.ppm` | Render the scene at 10 seconds to a binary PPM |
| `./playpen --headless` | Run one cycle at full speed and print measurements |
| `make bench` | Time 100 cycles of physics and control without graphics |
| `make test` | Run contact, vehicle, sensor, motor fault, choreography, network, reconstruction and rendering tests |
| `make clean` | Remove the executable and build products |

The Linux window uses a local X11 or XWayland display directly over a Unix socket. It supports little-endian hosts with a 24-bit display and 32-bit pixel storage. If the window is unavailable, the demo uses the terminal. On Unix with neither a window nor an interactive terminal, it runs headless.

## Quadcopter room circuit

`./playpen --scenario room` flies a 24 s circuit. By default the quadcopter takes off, flies one ellipse at a center height of 2 m while facing inward, then lands on the same pad. Boxes vary in size and placement. The generator keeps the pad clear and all boxes below 1.4 m so the quad can survey above them. The overview cuts away the ceiling and two walls. All four walls and the ceiling are still present in the physics and the live 15 Hz camera view.

After landing, the window switches to the **Gaussian splat viewer**, including with `--once`. Drag with the left mouse button to orbit, the right or middle button to pan, and scroll to zoom. The arrow keys, **WASD** and **+ / −** do the same. Press **R** to reset the view or **Q** or **Escape** to quit. Near walls cut away as you orbit. The terminal fallback only shows the flight.

The quad sends RGB frames and IMU samples over simulated Wi-Fi to a **host node**. The host runs `RoomScan` on delivered samples. It estimates camera motion from the IMU, matches color boundaries across views, then fits axis-aligned planes. Repeated observations become colored, oriented 3D Gaussians. The CPU viewer projects them as ellipses and blends them in depth order. Expect gaps where the camera had little coverage and occasional depth errors near occlusions or repeated patterns.

The host and pilot each track motion relative to the launch marker, starting at rest. They know the baseline circuit, survey limits and camera calibration. The pilot can also recognize the marker in the onboard image. Neither node receives the room seed, layout, depth buffer or true vehicle pose. The simulator uses those details to generate sensor readings and draw the overview. Only tests compare the scan with the actual surfaces.

Each launch picks a random seed and a fixed camera angle. The seed also sets the prints on the cartons and the stripes on the wall panels. These patterns stay fixed throughout the flight in both views. Use `--seed` to replay the same room and angle, or add `--camera-angle` to change only the view. Angles are relative to the quadcopter body, from 0° forward to 90° straight down. Put these options before the playback or capture command.

```sh
./playpen --scenario room --seed 42 --camera-angle 35 --once
./playpen --scenario room --seed 42 --camera-angle 35 --camera quad 8 > onboard.ppm
./playpen --scenario room --seed 42 --camera-angle 90 --frame 8 > overview.ppm
./playpen --scenario room --seed 42 --camera-angle 35 --splat > scan.ppm
./playpen --scenario room --headless
```

`--splat` runs the full flight without a window and writes the initial viewer image. `--headless` reports the host's received samples, dropped frames and Gaussian count alongside the flight measurements.

### Discovery and guided flight

With `--guided` the quad flies **one baseline ellipse** exactly as in the default run. At 20 s it finishes the lap above the pad. The host then chooses where to fly and which way to look from the scan so far. Change the seed while keeping the camera angle fixed to see how different rooms lead to different routes.

```sh
./playpen --scenario room --seed 17 --camera-angle 45.5 --headless
./playpen --scenario room --seed 17 --camera-angle 45.5 --guided --headless
./playpen --scenario room --seed 17 --camera-angle 45.5 --min-gain 2 --headless
./playpen --scenario room --seed 17 --camera-angle 45.5 --guided --once
```

**Discovery** estimates how much more a view might reveal from what the host learned there last time. The host divides 3D space into 10 cm cells and distinguishes the six possible surface orientations in each cell. A sample counts once, when the host first reconstructs that face in that cell. Multiple pixels and repeated sightings add nothing.

When enough camera motion allows another keyframe to be reconstructed, the host replaces the gain for the surfaces facing that view. It uses the same plane checks as the Gaussian scan, with only the evidence received so far. A view that reveals nothing clears its previous gain. Surfaces outside the view keep theirs. For example, if the last look left revealed 30 new samples and the last look right revealed 8, the host favors the left. If another look left adds only 2, the right now has priority.

**Choosing the next view.** The host plans one 2.8 s flight segment at a time. From the estimated position it considers moves of 1.6 m and 2.4 m in 16 directions. For each position inside the survey area it checks three heights and five headings, accounting for the camera mount. The movement gives the camera enough separation between views to estimate depth.

Each candidate earns a point for every surface sample in view that was new on its last observation. The host gives a bonus to viewpoints farther from previous camera positions and pointing directions. If no candidate sees any recent discoveries, the least familiar view wins. The pilot flies smoothly to the chosen position and turns up to 60° during the move. It stays between 2 and 3 m high, with a lower maximum of 2.6 m for shallow camera angles.

**When to land.** The host compares new samples per usable keyframe over 16.8 s passes. The baseline orbit sets the reference rate. Each search pass covers six moves and can end anywhere in the survey area. At **5% or less of the baseline rate**, the host ends the search. For example, if the baseline averaged 200 new samples per keyframe, a pass averaging 10 or fewer triggers a return. Use `--min-gain 2` for a 2% threshold or `--min-gain 0` to wait for a pass with no discoveries. The pilot allows at most five search passes after the baseline.

The host makes the decision one second before each pass ends. Only keyframes reconstructed by then with at least one supported surface count. A view of familiar surfaces can contribute zero discoveries. Missing images and failed matches contribute no keyframes. The host needs at least three usable keyframes in each quarter of the measurement window and a nonzero baseline rate. Otherwise it ends the search for insufficient evidence.

The pilot checks for a fresh command at the end of the baseline and each subsequent move. It ignores replies half a second old or older. If guidance is missing or the search ends, the pilot returns to the pad at altitude over 6 s and lands. If the baseline ends without a fresh request to continue, the pilot is already over the pad and lands directly.

The **Host WiFi** panel shows the current view's discovery score. The guided display also shows the flight phase, latest rate relative to the baseline and cutoff. `--headless` reports each pass and why the search ended. The viewer's total includes samples acquired during takeoff, return and landing, outside the rate measurements. A low discovery rate cannot establish that the room is complete. Occlusions can hide surfaces, and triangulation errors can make familiar surfaces appear new.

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
