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

`./playpen --scenario room` flies a 24 s circuit. By default the quadcopter takes off, flies one ellipse at a center height of 2 m while facing inward, then lands on the same pad. Boxes vary in size and placement. The generator keeps the pad clear and all boxes below 1.4 m so the flight can follow a fixed path. The overview cuts away the ceiling and two walls. All four walls and the ceiling are still present in the physics and the live 15 Hz camera view.

After landing, the window switches to the **Gaussian splat viewer**, including with `--once`. Drag with the left mouse button to orbit, the right or middle button to pan, and scroll to zoom. The arrow keys, **WASD** and **+ / −** do the same. Press **R** to reset the view or **Q** or **Escape** to quit. Near walls cut away as you orbit. The terminal fallback only shows the flight.

The quad sends RGB frames and IMU samples over simulated Wi-Fi to a **host node**. The node runs `RoomScan` using the delivered samples, launch pose and camera calibration. It estimates camera motion from the IMU, matches color boundaries across views, then fits axis-aligned planes to the room's flat surfaces. Repeated observations become colored, oriented 3D Gaussians. The CPU viewer projects them as ellipses and blends them in depth order. The scan has no access to the simulator's geometry or depth buffer. Expect gaps where the camera had little coverage and occasional depth errors near occlusions or repeated patterns.

Each launch picks a random seed and a fixed camera angle. The seed also sets the prints on the cartons and the stripes on the wall panels. These patterns stay fixed throughout the flight in both views. Use `--seed` to replay the same room and angle, or add `--camera-angle` to change only the view. Angles are relative to the quadcopter body, from 0° forward to 90° straight down. Put these options before the playback or capture command.

```sh
./playpen --scenario room --seed 42 --camera-angle 35 --once
./playpen --scenario room --seed 42 --camera-angle 35 --camera quad 8 > onboard.ppm
./playpen --scenario room --seed 42 --camera-angle 90 --frame 8 > overview.ppm
./playpen --scenario room --seed 42 --camera-angle 35 --splat > scan.ppm
./playpen --scenario room --headless
```

`--splat` runs the full flight without a window and writes the initial viewer image. `--headless` reports the host's received samples, dropped frames and Gaussian count alongside the flight measurements.

### Surface completeness and guided flight

Use `--guided` to let the host suggest changes to the quad's altitude and heading. To compare the two flights, keep the seed, camera mount and Wi-Fi settings the same.

```sh
./playpen --scenario room --seed 17 --camera-angle 45.5 --headless
./playpen --scenario room --seed 17 --camera-angle 45.5 --guided --headless
./playpen --scenario room --seed 17 --camera-angle 45.5 --guided --once
```

**Completeness** is the percentage of exposed interior surface area reconstructed within 5 cm. After landing and network delivery, the simulator samples the floor, walls, ceiling and carton tops and sides on a grid with cells at most 3.5 cm across. It excludes floor under cartons and carton bottoms. A cell counts once, weighted by its area, if its center is within 5 cm of a positive-opacity Gaussian center with the same signed surface normal. Surfaces outside the camera's view still count toward the total, so a downward camera can miss the entire ceiling.

The viewer shows overall completeness. `--headless` also reports coverage by surface and **precision**, the percentage of Gaussians that match at least one surface sample. Both scores are zero for an empty scan. They measure geometry, independent of color and splat size.

During flight the host has no access to these scores or the room geometry. It estimates coverage from triangulated floor and carton lid points in 25 cm tiles around the planned orbit. Each keyframe counts once per tile. The host looks half a second ahead and compares two heights and three headings, favoring tiles that still need observations to reach three views. This estimate ignores occlusions and can miss gaps on vertical surfaces. Gains vary with the room, camera angle and link.

The pilot keeps the same horizontal circuit, camera mount and flight time. From 3.2 s until 18 s it accepts hints less than half a second old, limits the climb to 1 m above the usual orbit and caps the heading offset at 60° with a 45°/s rate limit. With missing or expired hints the pilot returns to the normal circuit. Takeoff and landing stay under local control.

### Room Wi-Fi

The simulator advances the world and the link in one process. The quad and host are the two simulated network endpoints. No real Wi-Fi adapter, driver setup or sockets are needed. The pilot, onboard preview and `--camera quad` always use the quad's local sensors. The **Host WiFi** panel shows what reached the host and, in guided mode, how many hints reached the quad.

| Room option | Default | Effect |
| --- | --- | --- |
| `--quad-network N` | `1` | Set the quad's network ID. Zero disconnects it. |
| `--host-network N` | `1` | The host can receive only on the same nonzero ID. |
| `--publish STREAMS` | `camera,imu` | Share `camera,imu`, `camera`, `imu` or `none`. Reconstruction needs both. |
| `--wifi-mbps N` | `150` | Set the independent payload rate in each direction in whole Mbps, from 1 to 10000. |
| `--guided` | off | Enable host feedback. Both streams and a connected link are required. |

The uncompressed 640×480 RGB8 camera at 15 Hz needs about 111 Mbps. The quad sends fresh samples in capture order with their original timestamps. If an upload is still in progress at the next exposure, the quad skips that frame and queues the IMU reading. The host finishes receiving queued samples after landing. The link models transmission time and congestion, without radio interference or protocol overhead.

In guided mode the host sends one reply for each accepted RGB frame paired with its IMU sample. The reply carries the exposure tick and the requested height and heading offsets. The return link starts transmission when the host receives the upload. The received count includes neutral hints, stale replies and any delivered after landing.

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
