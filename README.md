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
| `./playpen --once` | Play one cycle and exit |
| `./playpen --terminal` | Force the lower-resolution ANSI true-color view |
| `./playpen --frame 10 > shot.ppm` | Render the scene at 10 seconds to a binary PPM |
| `./playpen --headless` | Run one cycle at full speed and print measurements |
| `make bench` | Time 100 cycles of physics and control without graphics |
| `make test` | Run contact, vehicle, sensor, motor fault, choreography and rendering tests |
| `make clean` | Remove the executable and build products |

The Linux window uses a local X11 or XWayland display directly over a Unix socket. It supports little-endian hosts with a 24-bit display and 32-bit pixel storage. If the window is unavailable, the demo uses the terminal. On Unix with neither a window nor an interactive terminal, it runs headless.

## Sensor scenarios

`make sensors` shows the first eight seconds of each run. Pale blue copies follow the healthy trajectories. In the five fault cases, the display shows each robot's measured angular speed and the camera image its controller receives. An asterisk marks an active fault in the terminal.

| Scenario | What changes on both robots |
| --- | --- |
| `noisy` | Continuous jitter of up to ±0.1 m/s² and ±0.003 rad/s per IMU axis. About 8% of camera pixels turn black or white. |
| `spiky` | Starting at 2 s, one burst per second affects 16 IMU readings and one camera frame. Jitter reaches ±10 m/s² and ±0.25 rad/s, with about 70% of pixels corrupted. |
| `bias` | Fixed accelerometer offsets of (+0.007, −0.003, +0.004) m/s² and a +0.01 rad/s yaw rate offset. The camera stays clean. |
| `dropout` | The IMU and camera stop at 3.6 s and resume at 4 s. |
| `offline` | Both streams stop at 3.6 s for the rest of the run. |

The 240 Hz IMUs and 15 Hz cameras use separate, repeatable noise sequences. During outages the controllers keep the last samples with their original timestamps. The motors and physics keep running.

```sh
./playpen --sensors --headless                      # Compare full 24 s runs
./playpen --scenario dropout --once                 # Watch a full run
./playpen --scenario spiky --camera rover 2 > spike.ppm
```
