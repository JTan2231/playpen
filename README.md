# Playpen

A simple physics simulator to serve as a probe for my interest in robotics and more "physical" programming.

## Run

Build with a C++17 compiler and GNU Make on a system with POSIX sockets. The simulator requires no external libraries or package downloads.

```sh
make run
```

Press **Q** or **Escape** in the window, or **Ctrl+C** in the terminal. The display shows speed, height above the starting floor and average RPM.

| Command | Result |
| --- | --- |
| `make` | Build `./playpen` |
| `make apartment` | Turn 360° above the living room pad, explore the furnished apartment and fly home |
| `./playpen --once` | Play one cycle and exit |
| `./playpen --terminal` | Force the lower-resolution ANSI true-color view |
| `./playpen --frame 10 > shot.ppm` | Render the scene at 10 seconds to a binary PPM |
| `./playpen --headless` | Run one cycle at full speed and print measurements |
| `make bench` | Time physics and control without graphics |
| `make clean` | Remove the executable and build products |

## SLAM-Former weights

The standalone Metal runtime uses `slamformer/data/weights.bin` (1.8 GiB). Git ignores this file. Run `make slamformer-weights` to download the [V1.1-long checkpoint](https://huggingface.co/Jarrome/SLAM-Former/blob/0af12207dc1e79fc4d3fd2a191aa72085cabeda9/224/V1.1-long.pth), verify its SHA-256 and pack it as FP16. The [weights license](slamformer/NOTICE) allows noncommercial use only.
