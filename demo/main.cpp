#include "render.hpp"
#include "window.hpp"
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#if defined(__unix__) || defined(__APPLE__)
#include <sys/ioctl.h>
#include <unistd.h>
#endif

namespace {
using namespace demo;
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t quit = 0;

int headless(int runs) {
    double peak = 0, distance = 0;
    auto start = Clock::now();
    for (int run = 0; run < runs; ++run) {
        Scene s;
        while (s.ticks < Scene::duration * Scene::hz) {
            s.step();
            peak = std::max(peak,s.drone().position.z - s.drone().half.z);
        }
        distance = s.distance;
    }
    double seconds = std::chrono::duration<double>(Clock::now() - start).count();
    const int steps = runs * Scene::duration * Scene::hz;
    std::printf("Rover %.2f m along course, peak quadcopter height %.2f m\n"
                "%d steps in %.3f s, %.0f steps/s (%.2f us/step, physics + control)\n",
                distance,peak,steps,seconds,steps/seconds,1e6*seconds/steps);
    return 0;
}

int snapshot(double time) {
    Scene s;
    while (s.ticks < std::lround(time*Scene::hz)) s.step();
    Renderer renderer(s);
    const Color* pixels = renderer.frame(s);
    std::printf("P6\n%d %d\n255\n",width,height);
    for (int y = 0; y < height; ++y) {
        unsigned char row[3*width];
        for (int x = 0; x < width; ++x) {
            const Color c = pixels[y*width+x];
            row[3*x] = c >> 16;
            row[3*x+1] = c >> 8;
            row[3*x+2] = c;
        }
        if (std::fwrite(row,1,sizeof row,stdout) != sizeof row) return 1;
    }
    return 0;
}

// Small true-color terminal fallback for machines without a local X server.
void terminal(const Color* pixels, const Scene& scene) {
    int cols = 80, rows = 24;
#if defined(__unix__) || defined(__APPLE__)
    winsize size{};
    if (ioctl(STDOUT_FILENO,TIOCGWINSZ,&size) == 0 && size.ws_col && size.ws_row) {
        cols = size.ws_col;
        rows = size.ws_row;
    }
#endif
    cols = std::clamp(std::min(cols,4*(rows-2)),4,200);
    rows = cols/4;
    std::string out = "\033[H";
    char buf[128];
    for (int y = 0; y < rows; ++y) {
        for (int x = 0; x < cols; ++x) {
            auto sample = [&](int dy) {
                int v = 48 + (2*y+dy)*512/(2*rows);
                return pixels[v*width + x*width/cols];
            };
            Color a = sample(0), b = sample(1);
            std::snprintf(buf,sizeof buf,"\033[38;2;%u;%u;%u;48;2;%u;%u;%um▀",
                          a>>16,(a>>8)&255,a&255,b>>16,(b>>8)&255,b&255);
            out += buf;
        }
        out += "\033[0m\r\n";
    }
    std::snprintf(buf,sizeof buf,"%4.1f s   Rover %.2f m/s   Drone %.2f m   Ctrl+C to exit",
                  scene.time(),sim::length(scene.car().velocity),
                  std::max(0.0,scene.drone().position.z-scene.drone().half.z));
    out.append(buf, std::min(std::strlen(buf),static_cast<std::size_t>(cols)));
    std::fputs(out.c_str(),stdout);
    std::fflush(stdout);
}

int play(bool useTerminal, bool once) {
    Window window;
    if (!useTerminal && !window.open(width,height,"Playpen | Robotics")) {
#if defined(__unix__) || defined(__APPLE__)
        if (!isatty(STDOUT_FILENO)) {
            std::fprintf(stderr,"No local display or terminal. Running headless.\n");
            return headless(1);
        }
#endif
        useTerminal = true;
    }
    std::signal(SIGINT, [](int) { quit = 1; });
    std::signal(SIGTERM, [](int) { quit = 1; });
    Scene scene;
    Renderer renderer(scene);
    const int fps = useTerminal ? 24 : 60;
    if (useTerminal) std::fputs("\033[?1049h\033[?25l",stdout);
    auto deadline = Clock::now();
    while (!quit) {
        const Color* pixels = renderer.frame(scene);
        if (useTerminal) terminal(pixels,scene);
        else if (!window.present(pixels)) break;
        for (int n = 0; n < Scene::hz/fps; ++n) scene.step();
        if (scene.ticks == Scene::duration * Scene::hz) {
            if (once) break;
            scene = Scene{};
        }
        deadline += std::chrono::nanoseconds(1000000000/fps);
        std::this_thread::sleep_until(deadline);
        if (Clock::now() - deadline > std::chrono::milliseconds(100)) deadline = Clock::now();
    }
    if (useTerminal) std::fputs("\033[0m\033[?25h\033[?1049l",stdout);
    return 0;
}
} // namespace

int main(int argc, char** argv) {
    if (argc == 1) return play(false,false);
    auto option = [&](const char* name) { return std::strcmp(argv[1],name) == 0; };
    if (argc == 2 && option("--once")) return play(false,true);
    if (argc == 2 && option("--terminal")) return play(true,false);
    if (argc == 2 && option("--headless")) return headless(1);
    if (argc == 3) {
        char* end;
        double n = std::strtod(argv[2],&end);
        if (end != argv[2] && !*end) {
            if (option("--frame") && n >= 0 && n <= Scene::duration) return snapshot(n);
            if (option("--headless") && n >= 1 && n <= 10000 && n == std::floor(n))
                return headless(int(n));
        }
    }
    std::puts("Usage: ./playpen [--once | --terminal | --headless [runs] | --frame seconds > shot.ppm]\n"
              "Default: loop the 24 s demo. Quit with Q or Escape, or Ctrl+C in a terminal.");
    return argc == 2 && option("--help") ? 0 : 1;
}
