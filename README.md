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
| `make test` | Run contact, vehicle, sensor, motor fault, choreography, reconstruction and rendering tests |
| `make clean` | Remove the executable and build products |

The Linux window uses a local X11 or XWayland display directly over a Unix socket. It supports little-endian hosts with a 24-bit display and 32-bit pixel storage. If the window is unavailable, the demo uses the terminal. On Unix with neither a window nor an interactive terminal, it runs headless.

## Quadcopter room circuit

`./playpen --scenario room` flies a 24 s circuit. The quadcopter takes off, flies one ellipse at a center height of 2 m while facing inward, then lands on the same pad. Boxes vary in size and placement. The generator keeps the pad clear and all boxes below 1.4 m so the flight can follow a fixed path. The overview cuts away the ceiling and two walls. All four walls and the ceiling are still present in the physics and the live 15 Hz camera view.

After landing, the window switches to the **Gaussian splat viewer**, including with `--once`. Drag with the left mouse button to orbit, the right or middle button to pan, and scroll to zoom. The arrow keys, **WASD** and **+ / −** do the same. Press **R** to reset the view or **Q** or **Escape** to quit. Near walls cut away as you orbit. The terminal fallback only shows the flight.

`RoomScan` reads the quad's 640×480 RGB frames and IMU samples independently of the pilot. It estimates camera motion from the launch pose, mount and IMU, matches color boundaries across views, then fits axis-aligned planes to the room's flat surfaces. Repeated observations become colored, oriented 3D Gaussians. The CPU viewer projects them as ellipses and blends them in depth order. The scan has no access to the simulator's geometry or depth buffer. Expect gaps where the camera had little coverage and occasional depth errors near occlusions or repeated patterns.

Each launch picks a random seed and a fixed camera angle. The seed also sets the prints on the cartons and the stripes on the wall panels. These patterns stay fixed throughout the flight in both views. Use `--seed` to replay the same room and angle, or add `--camera-angle` to change only the view. Angles are relative to the quadcopter body, from 0° forward to 90° straight down. Put these options before the playback or capture command.

```sh
./playpen --scenario room --seed 42 --camera-angle 35 --once
./playpen --scenario room --seed 42 --camera-angle 35 --camera quad 8 > onboard.ppm
./playpen --scenario room --seed 42 --camera-angle 90 --frame 8 > overview.ppm
./playpen --scenario room --seed 42 --camera-angle 35 --splat > scan.ppm
./playpen --scenario room --headless
```

`--splat` runs the full flight without a window and writes the initial viewer image. `--headless` reports the frame and Gaussian counts alongside the flight measurements.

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
