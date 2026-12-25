# Playpen

A simple physics simulator to serve as a probe for my interest in robotics and more "physical" programming.

## Run

Build with a C++17 compiler and GNU Make on a system with POSIX sockets. There are no external libraries, assets or package downloads.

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
| `./playpen --scenario room --guided` | Let the host fly one orbit, explore the layout and return to the launch pad |
| `./playpen --once` | Play one cycle and exit |
| `./playpen --terminal` | Force the lower-resolution ANSI true-color view |
| `./playpen --frame 10 > shot.ppm` | Render the scene at 10 seconds to a binary PPM |
| `./playpen --headless` | Run one cycle at full speed and print measurements |
| `make bench` | Time 100 cycles of physics and control without graphics |
| `make test` | Run contact, vehicle, sensor, motor fault, choreography, network, reconstruction and rendering tests |
| `make clean` | Remove the executable and build products |

The Linux window uses a local X11 or XWayland display directly over a Unix socket. It supports little-endian hosts with a 24-bit display and 32-bit pixel storage. If the window is unavailable, the demo uses the terminal. On Unix with neither a window nor an interactive terminal, it runs headless.

## Room Wi-Fi

The quad and scan host run in one process and exchange data over a TCP connection on `127.0.0.1`. The OS picks a free port. The quad sends timestamped RGB frames and IMU readings to the host. Each step waits for the transfer to complete. Traffic stays on the machine and requires no Wi-Fi adapter.

In `--guided` mode, the host estimates the quad's motion, maps clear paths and controls the entire flight from takeoff through landing. For every new IMU sample, it sends a timestamp and four target rotor speeds back over the same connection. The quad executes those motor commands. In the default room circuit, the quad follows its local flight plan and the host only reconstructs the scene.

The network IDs (`--quad-network` and `--host-network`) default to `1` and must match and be nonzero to connect. Use `--publish camera`, `--publish imu` or `--publish none` to restrict the default streams. Reconstruction and guided flight require both streams. If the host is offline or either stream is disabled, the guided quad's motors stay off.

Each motor command lasts until the next scheduled IMU reading. If commands stop mid-flight, the simulated rotors spin down. Returning to the pad requires the host to keep sending commands.

