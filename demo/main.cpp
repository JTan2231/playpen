#include "completeness.hpp"
#include "network.hpp"
#include "render.hpp"
#include "viewer.hpp"
#include "window.hpp"
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>
#if defined(__unix__) || defined(__APPLE__)
#include <sys/ioctl.h>
#include <unistd.h>
#endif

namespace {
using namespace demo;
using Clock = std::chrono::steady_clock;
using Cases = std::vector<const Scenario*>;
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
                "%d steps in %.3f s, %.0f steps/s (%.2f us/step, physics + sensors + control)\n",
                distance,peak,steps,seconds,steps/seconds,1e6*seconds/steps);
    return 0;
}

int writeImage(const Color* pixels) {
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

// The reference advances in an independent world, so it cannot collide
// with the real robots. Ordinary demo playback only steps one world.
struct Playback {
    Scene scene;
    std::optional<Scene> healthy;
    std::optional<RoomNetwork> network;
    int stop;

    Playback(const Scenario* preset, bool reel, bool cameraOnly = false) : scene(preset) {
        if (!cameraOnly && preset && preset->hasFault()) healthy.emplace();
        if (preset && preset->room && (!cameraOnly || preset->room->guided)) {
            network.emplace(*preset->room);
            network->step(scene.ticks,scene.quad.sensors);
        }
        constexpr int clip = 8 * Scene::hz;
        const int end = Scene::duration * Scene::hz;
        stop = reel && preset->quadStart < clip ? clip : end;
        if (reel) advance(stop - clip);
    }

    void advance(int ticks) {
        for (int i = 0; i < ticks; ++i) {
            scene.step(network ? network->feedback() : std::nullopt);
            if (network) network->step(scene.ticks,scene.quad.sensors);
            if (healthy) healthy->step();
        }
        if (network && scene.ticks == stop) network->finish();
    }

    const Color* frame(Renderer& renderer) const {
        return renderer.frame(scene, healthy ? &*healthy : nullptr, network ? &network->stats() : nullptr);
    }

    SplatViewer viewer() const {
        const auto& wifi = scene.scenario->room->wifi;
        const char* message = !wifi.connected() ? "HOST WIFI OFFLINE"
                            : !wifi.publishCamera || !wifi.publishImu ? "HOST NEEDS CAMERA AND IMU"
                            : "NO SURFACES RECONSTRUCTED";
        auto model = network->host().splats();
        const auto score = measureCompleteness(scene.world.obstacles,model);
        return SplatViewer(std::move(model),message,score.total().fraction());
    }
};

int roomReport(const Scenario* preset, bool capture = false) {
    Playback run(preset,false);
    const auto& s = run.scene;
    const auto& room = *preset->room;
    double peak = 0, travel = 0;
    while (s.ticks < run.stop) {
        const auto previous = s.drone().position;
        run.advance(1);
        peak = std::max(peak,s.drone().position.z);
        travel += sim::length(s.drone().position - previous);
    }
    if (capture) {
        auto viewer = run.viewer();
        return writeImage(viewer.frame());
    }
    const auto& host = run.network->host();
    const auto& wifi = room.wifi;
    const auto& stats = run.network->stats();
    const auto model = host.splats();
    const auto score = measureCompleteness(s.world.obstacles,model);
    const auto total = score.total();
    std::printf("Room circuit: seed %u, %zu boxes, camera %g deg down\n"
                "Quadcopter: %.2f m traveled, peak center Z %.2f m, final distance from launch %.3f m\n"
                "Wi-Fi: quad network %u, host network %u, %s, %d Mbps, camera %s, IMU %s\n"
                "Host received: %d RGB frames, %d IMU samples, %d RGB frames dropped on upload\n"
                "Guidance: %s, %d hints received by quad\n"
                "Room scan: %d RGB frames, %zu Gaussians\n"
                "Completeness at 5 cm: %.2f%% (%.2f / %.2f m^2), precision %.2f%%\n"
                "Surface coverage: floor %.2f%%, walls %.2f%%, ceiling %.2f%%, cartons %.2f%%\n",
                room.seed, s.world.obstacles.size()-Room::firstBox, room.cameraAngle, travel, peak,
                sim::length(s.drone().position - roomStart),wifi.quadNetwork,wifi.hostNetwork,
                wifi.connected() ? "connected" : "offline",wifi.mbps,
                wifi.publishCamera ? "on" : "off",wifi.publishImu ? "on" : "off",
                stats.camera,stats.imu,stats.dropped,room.guided ? "on" : "off",stats.feedback,
                host.frames(),model.size(),100*total.fraction(),total.covered,total.area,100*score.precision,
                100*score.floor.fraction(),100*score.walls.fraction(),100*score.ceiling.fraction(),
                100*score.cartons.fraction());
    return 0;
}

// Use the same checkpoints for every fault, including the full run
// after the excerpt shown in the reel.
int report(const Cases& cases) {
    if (!cases.front()) return headless(1);
    if (cases.front()->room) return roomReport(cases.front());
    std::puts("            Rover course (m)    Quad tilt     Quad center Z (m)    Rover at 24 s"
              "\nCase          2 s      8 s       3.75 s         4 s      8 s       course   speed");
    for (const auto* preset : cases) {
        Scene s(preset);
        auto advance = [&](int ms) { while (s.ticks < ticksAt(ms)) s.step(); };
        advance(2000);
        const double launchDistance = s.distance;
        advance(3750);
        const double tilt = s.tiltDegrees();
        advance(4000);
        const double z = s.drone().position.z;
        advance(8000);
        std::printf("%-10s %6.2f   %6.2f     %6.1f deg      %6.2f   %6.2f",preset->id,
                    launchDistance,s.distance,tilt,z,s.drone().position.z);
        advance(Scene::duration*1000);
        std::printf("      %5.2f m  %.2f m/s\n",s.distance,sim::length(s.car().velocity));
    }
    return 0;
}

int snapshot(double time, const Scenario* preset) {
    Playback run(preset,false);
    run.advance(std::lround(time*Scene::hz));
    Renderer renderer(run.scene);
    return writeImage(run.frame(renderer));
}

int cameraSnapshot(double time, const Scenario* preset, bool rover) {
    Playback run(preset,false,true);
    const auto& scene = run.scene;
    if (rover && !scene.hasRover()) {
        std::fprintf(stderr,"The room scenario only has a quadcopter. Use --camera quad.\n");
        return 1;
    }
    run.advance(std::lround(time*Scene::hz));
    const auto& sensors = rover ? scene.rover.sensors : scene.quad.sensors;
    const auto& frame = sensors.latest(camera).value;
    std::printf("P6\n%d %d\n255\n",frame.width,frame.height);
    return std::fwrite(frame.pixels.data(),1,frame.pixels.size(),stdout) == frame.pixels.size() ? 0 : 1;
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
    const auto* p = scene.scenario;
    if (!scene.hasRover()) {
        std::snprintf(buf,sizeof buf,"%5.2f s  Quad %.2f m  Camera %g deg down  Seed %u  Ctrl+C to exit",
                      scene.time(),scene.drone().position.z,p->room->cameraAngle,p->room->seed);
    } else if (p) {
        std::snprintf(buf,sizeof buf,"%5.2f s  %-27s Rover %.2f m/s%s  Quad %.2f m%s",
                      scene.time(),p->title,sim::length(scene.car().velocity),
                      p->active(scene.ticks,p->roverStart) ? " *" : "  ",scene.drone().position.z,
                      p->active(scene.ticks,p->quadStart) ? " *" : "  ");
    } else {
        std::snprintf(buf,sizeof buf,"%4.1f s   Rover %.2f m/s   Drone %.2f m   Ctrl+C to exit",
                      scene.time(),sim::length(scene.car().velocity),
                      std::max(0.0,scene.drone().position.z-scene.drone().half.z));
    }
    out.append(buf, std::min(std::strlen(buf),static_cast<std::size_t>(cols)));
    std::fputs(out.c_str(),stdout);
    std::fflush(stdout);
}

void inspect(Window& window, SplatViewer viewer) {
    ViewInput input;
    if (!window.present(viewer.frame())) return;
    while (!quit && window.poll(input)) {
        if (viewer.update(input)) {
            if (!window.present(viewer.frame())) return;
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
}

int play(bool useTerminal, bool once, const Cases& cases) {
    Window window;
    if (!useTerminal && !window.open(width,height,"Playpen | Robotics")) {
#if defined(__unix__) || defined(__APPLE__)
        if (!isatty(STDOUT_FILENO)) {
            std::fprintf(stderr,"No local display or terminal. Running headless.\n");
            return report(cases);
        }
#endif
        useTerminal = true;
    }
    std::signal(SIGINT, [](int) { quit = 1; });
    std::signal(SIGTERM, [](int) { quit = 1; });
    std::size_t index = 0;
    auto nextRun = [&] { return Playback(cases[index],cases.size() > 1); };
    auto run = nextRun();
    Renderer renderer(run.scene);
    const int fps = useTerminal ? 24 : 60;
    if (useTerminal) std::fputs("\033[?1049h\033[?25l",stdout);
    auto deadline = Clock::now();
    while (!quit) {
        ViewInput input;
        if (!useTerminal && !window.poll(input)) break;
        const Color* pixels = run.frame(renderer);
        if (useTerminal) terminal(pixels,run.scene);
        else if (!window.present(pixels)) break;
        run.advance(Scene::hz/fps);
        if (run.scene.ticks == run.stop) {
            if (!useTerminal && run.network) {
                inspect(window,run.viewer());
                break;
            }
            index = (index + 1) % cases.size();
            if (once && index == 0) break;
            run = nextRun();
        }
        deadline += std::chrono::nanoseconds(1000000000/fps);
        std::this_thread::sleep_until(deadline);
        if (Clock::now() - deadline > std::chrono::milliseconds(100)) deadline = Clock::now();
    }
    if (useTerminal) std::fputs("\033[0m\033[?25h\033[?1049l",stdout);
    return 0;
}

bool roomOptions(Room& room, int& argc, char**& argv) {
    auto& wifi = room.wifi;
    std::set<std::string_view> seen;
    while (argc > 1) {
        const std::string_view name = argv[1];
        const char* value = argc > 2 ? argv[2] : "";
        if (name == "--seed" || name == "--quad-network" || name == "--host-network" ||
            name == "--wifi-mbps") {
            std::uint32_t number;
            const auto* end = value + std::strlen(value);
            const auto parsed = std::from_chars(value,end,number);
            if (parsed.ec != std::errc{} || parsed.ptr != end) {
                std::fprintf(stderr,"Expected an unsigned integer after %s.\n",argv[1]);
                return false;
            }
            if (name == "--seed") room.seed = number;
            else if (name == "--quad-network") wifi.quadNetwork = number;
            else if (name == "--host-network") wifi.hostNetwork = number;
            else if (number >= 1 && number <= 10000) wifi.mbps = number;
            else {
                std::fprintf(stderr,"Expected --wifi-mbps from 1 to 10000.\n");
                return false;
            }
        } else if (name == "--guided") {
            room.guided = true;
        } else if (name == "--publish") {
            const std::string_view streams = value;
            const bool both = streams == "camera,imu" || streams == "imu,camera";
            wifi.publishCamera = both || streams == "camera";
            wifi.publishImu = both || streams == "imu";
            if (!wifi.publishCamera && !wifi.publishImu && streams != "none") {
                std::fprintf(stderr,"Expected --publish camera,imu|camera|imu|none.\n");
                return false;
            }
        } else if (name == "--camera-angle") {
            char* end;
            const double angle = std::strtod(value,&end);
            if (end == value || *end || !(angle >= 0 && angle <= 90)) {
                std::fprintf(stderr,"Expected --camera-angle from 0 to 90 degrees.\n");
                return false;
            }
            room.cameraAngle = angle;
        } else break;
        if (!seen.insert(name).second) {
            std::fprintf(stderr,"Duplicate room option %s.\n",argv[1]);
            return false;
        }
        const int consumed = name == "--guided" ? 1 : 2;
        argv += consumed;
        argc -= consumed;
    }
    // Choose once per invocation. A loop or snapshot with the same
    // seed sees the same room, regardless of any angle override.
    if (!seen.count("--seed")) room.seed = std::random_device{}();
    if (!seen.count("--camera-angle")) room.cameraAngle = (std::mt19937(~room.seed)() % 901) / 10.0;
    return true;
}

} // namespace

int main(int argc, char** argv) {
    auto option = [&](const char* name) { return argc > 1 && std::strcmp(argv[1],name) == 0; };
    const bool sensorReel = option("--sensors");
    const bool reel = option("--faults") || sensorReel;
    Cases cases;
    const Scenario* preset = nullptr;
    Scenario configured{};
    if (reel) {
        // Each reel starts with the same healthy reference.
        for (const auto& entry : scenarios) {
            if (entry.room) continue;
            const bool sensor = entry.sensor != SensorFault::none;
            if (!entry.hasFault() || sensor == sensorReel) cases.push_back(&entry);
        }
        ++argv;
        --argc;
    } else if (option("--scenario")) {
        if (argc < 3 || !(preset = findScenario(argv[2]))) {
            std::fprintf(stderr,"Expected a scenario name. See ./playpen --help for the list.\n");
            return 1;
        }
        argv += 2;
        argc -= 2;
        if (preset->room) {
            configured = *preset;
            preset = &configured;
            if (!roomOptions(*configured.room,argc,argv)) return 1;
        }
    }
    if (!reel) cases.push_back(preset);
    if (argc == 1 || (argc == 2 && (option("--once") || option("--terminal"))))
        return play(option("--terminal"),option("--once"),cases);
    if (argc == 2 && option("--headless")) return report(cases);
    if (argc == 2 && option("--splat") && preset && preset->room) return roomReport(preset,true);
    if (!reel && (argc == 3 || (argc == 4 && option("--camera")))) {
        const char* number = argv[argc-1];
        char* end;
        double n = std::strtod(number,&end);
        if (end != number && !*end) {
            if (n >= 0 && n <= Scene::duration) {
                if (option("--frame")) return snapshot(n,preset);
                if (argc == 4) {
                    if (!std::strcmp(argv[2],"rover")) return cameraSnapshot(n,preset,true);
                    if (!std::strcmp(argv[2],"quad")) return cameraSnapshot(n,preset,false);
                }
            }
            if (!preset && option("--headless") && n >= 1 && n <= 10000 && n == std::floor(n))
                return headless(int(n));
        }
    }
    std::puts("Usage: ./playpen [--once | --terminal | --headless [runs] | --frame seconds]\n"
              "       ./playpen --faults [--once | --terminal | --headless]\n"
              "       ./playpen --sensors [--once | --terminal | --headless]\n"
              "       ./playpen --scenario NAME [--once | --terminal | --headless | --frame seconds]\n"
              "       ./playpen [--scenario NAME] --camera rover|quad seconds\n"
              "Room only: add [--seed N] [--camera-angle degrees] after --scenario room.\n"
              "Both default to random. 0 looks forward, 90 looks straight down. Only --camera quad is available.\n"
              "  --quad-network N --host-network N    Matching Wi-Fi IDs connect (default 1, 0 disconnects).\n"
              "  --publish camera,imu|camera|imu|none  The host scan needs both streams (default camera,imu).\n"
              "  --wifi-mbps N                        Payload rate from 1 to 10000 Mbps (default 150).\n"
              "  --guided                             Let the host suggest altitude and heading during the orbit.\n"
              "Room --headless reports surface completeness and precision at 5 cm.\n"
              "The room window opens the Gaussian viewer after landing. --splat writes that view as PPM.\n"
              "Default: loop the 24 s demo. --faults (motors) and --sensors play eight seconds per case.\n"
              "Quit with Q or Escape, or Ctrl+C in a terminal. --frame and --camera write PPM to stdout.");
    for (const auto& entry : scenarios) std::printf("  %-10s %s\n",entry.id,entry.title);
    return argc == 2 && option("--help") ? 0 : 1;
}
