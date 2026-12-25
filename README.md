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
| `make room` | Fly the quadcopter through a random indoor layout and watch the Gaussian splat grow |
| `make apartment` | Tour a furnished apartment and return to the living room launch pad |
| `./playpen --scenario room --guided` | Let the host fly one orbit, explore the layout and return to the launch pad |
| `./playpen --once` | Play one cycle and exit |
| `./playpen --terminal` | Force the lower-resolution ANSI true-color view |
| `./playpen --frame 10 > shot.ppm` | Render the scene at 10 seconds to a binary PPM |
| `./playpen --headless` | Run one cycle at full speed and print measurements |
| `make bench` | Time 100 cycles of physics and control without graphics |
| `make test` | Run contact, vehicle, sensor, motor fault, choreography, network, reconstruction and rendering tests |
| `make clean` | Remove the executable and build products |

## Live Gaussian scans

The room and apartment flights show a **Live Splat** above the onboard camera, including with `--guided`. Press **G** in the window to swap the scan and floor plan. The flight continues in either view.

The host needs both camera and IMU data. It starts drawing once it has confirmed surfaces from multiple viewpoints. The preview refreshes up to four times per second using a coarser grid, so its Gaussian count can differ from the final scan.

After landing, the full-resolution scan opens automatically. Left-drag to orbit, right-drag to pan, scroll to zoom and press **R** to reset. Use `./playpen --scenario apartment --frame 10 > flight.ppm` to capture the in-flight view or `./playpen --scenario apartment --splat > scan.ppm` for the final scan.

## Display

The Linux window uses a local X11 or XWayland display directly over a Unix socket. It supports little-endian hosts with a 24-bit display and 32-bit pixel storage. If the window is unavailable, the demo uses the terminal. On Unix with neither a window nor an interactive terminal, it runs headless.

