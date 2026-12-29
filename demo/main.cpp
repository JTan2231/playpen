#include "hud.hpp"
#include "render.hpp"
#include "../environments/indoor.hpp"
#include "../graphics/viewer.hpp"
#include "../graphics/window.hpp"
#include "../simulation/scene.hpp"
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cctype>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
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
using namespace graphics;
using namespace robots;
using namespace simulation;
using environments::IndoorSource;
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
    int stop;

    Playback(const Scenario* preset, bool reel, bool cameraOnly = false)
        : scene(setupFor(preset, cameraOnly)) {
        if (!cameraOnly && preset && preset->hasFault()) healthy.emplace();
        constexpr int clip = 8 * Scene::hz;
        const int end = Scene::duration * Scene::hz;
        stop = reel && preset->quadStart < clip ? clip : end;
        if (reel) advance(stop - clip);
    }

    void advance(int ticks) {
        for (int i = 0; i < ticks && scene.ticks < stop; ++i) {
            scene.step();
            if (scene.guided()) stop = scene.endTick();
            if (healthy) healthy->step();
        }
    }

    const Color* frame(Renderer& renderer) const {
        return renderer.frame(scene, healthy ? &*healthy : nullptr);
    }

    bool seek(double time) {
        const int target = std::lround(time*Scene::hz);
        advance(target);
        if (scene.ticks == target) return true;
        std::fprintf(stderr,"Flight ended at %.2f s, before the requested time.\n",scene.time());
        return false;
    }

    SplatViewer viewer(bool points) const {
        const auto& wifi = scene.scenario->room->wifi;
        const char* message = !wifi.connected() ? "HOST WIFI OFFLINE"
                            : !wifi.publishCamera || !wifi.publishImu ? "HOST NEEDS CAMERA AND IMU"
                            : "NO SURFACES RECONSTRUCTED";
        const auto& host = scene.network->host();
        return SplatViewer(host.splats(),message,host.discovery().total(),points);
    }
};

enum class RoomOutput { report, splat, points };

int roomReport(const Scenario* preset, RoomOutput output = RoomOutput::report) {
    Playback run(preset,false);
    const auto& s = run.scene;
    const auto& room = *preset->room;
    const auto launchPosition = s.drone().position;
    double peak = 0, travel = 0;
    // Observer only. Distinguish a brief doorway crossing from flight with
    // the entire quad inside the space at survey height.
    constexpr double inset = 0.6;
    std::vector<int> interiorTicks(s.indoor.spaces.size());
    while (s.ticks < run.stop) {
        const auto previous = s.drone().position;
        run.advance(1);
        peak = std::max(peak,s.drone().position.z);
        travel += sim::length(s.drone().position - previous);
        if (room.guided && std::abs(s.drone().position.z-surveyAltitude) <= 0.25) {
            const auto& space = s.indoor.spaces[s.currentSpace];
            const auto d = s.drone().position-space.center;
            if (std::abs(d.x) < space.half.x-inset && std::abs(d.y) < space.half.y-inset)
                ++interiorTicks[s.currentSpace];
        }
    }
    if (output != RoomOutput::report) {
        auto viewer = run.viewer(output == RoomOutput::points);
        return writeImage(viewer.frame());
    }
    const auto& host = s.network->host();
    const auto& noise = s.quad.sensors.config().noise;
    const auto& wifi = room.wifi;
    const auto& stats = s.network->stats();
    const auto model = host.splats();
    const auto& discovery = host.discovery();
    const auto halls = s.indoor.hallCount();
    if (room.apartment) {
        std::printf("Apartment %s: %zu rooms, %zu hallway%s, camera %g deg down\n",
                    room.guided ? "survey" : "tour",s.indoor.spaces.size()-halls,halls,halls == 1 ? "" : "s",room.cameraAngle);
        if (s.indoor.trashArea > 0) {
            std::printf("Trash levels (0-100): ");
            bool first = true;
            for (const auto& space : s.indoor.spaces) {
                std::string name = space.name;
                for (char& c : name) c = char(std::tolower(static_cast<unsigned char>(c)));
                std::printf("%s%s %g",first ? "" : ", ",name.c_str(),space.trashLevel);
                first = false;
            }
            std::putchar('\n');
            std::printf("Scattered trash covers %.2f of %.2f m² of usable flat surfaces (%.2f%%)\n",
                        s.indoor.trashArea,s.indoor.flatArea,100*s.indoor.trashArea/s.indoor.flatArea);
        }
    } else {
        std::printf("Room %s: seed %u, %zu rooms, %zu hallway%s, %zu boxes, camera %g deg down\n",
                    room.guided ? "survey" : "circuit",s.indoor.seed,s.indoor.spaces.size()-halls,halls,
                    halls == 1 ? "" : "s",s.world.obstacles.size()-s.indoor.firstBox,room.cameraAngle);
    }
    std::printf("Quadcopter: %.2f m traveled, peak center Z %.2f m, final distance from launch %.3f m\n"
                "Wi-Fi: quad network %u, host network %u, %s, camera %s, IMU %s\n"
                "Host received: %d RGB frames, %d IMU samples\n"
                "Host control: %s, %d motor commands received by quad\n"
                "Host discovery: %d new surface samples in last keyframe, %zu total, current view score %d\n"
                "Room scan: %d RGB frames, %zu Gaussians\n",
                travel,peak,sim::length(s.drone().position - launchPosition),wifi.quadNetwork,wifi.hostNetwork,
                wifi.connected() ? "connected via TCP loopback" : "offline",
                wifi.publishCamera ? "on" : "off",wifi.publishImu ? "on" : "off",
                stats.camera,stats.imu,stats.commands ? "on" : room.guided ? "unavailable" : "off",stats.commands,
                discovery.learned(),discovery.total(),host.score(),host.frames(),model.size());
    if (noise.enabled())
        std::printf("Sensor noise (1-100): %s\n",noiseLevels(noise).c_str());
    if (room.guided)
        std::printf("Actuator noise (0-100): %u\n",s.quad.outputs.actuatorNoise());
    if (room.guided && !stats.commands) {
        std::puts(!wifi.connected() ? "Motors stayed off because the host was offline."
                                    : "Motors stayed off because the host needs both camera and IMU data.");
        return 0;
    }
    if (room.guided || room.apartment)
        std::printf("Flight visited %zu of %zu spaces\n",s.spacesVisited(),s.indoor.spaces.size());
    if (room.guided) {
        std::size_t roomsInside = 0, hallsInside = 0;
        std::printf("Time at survey height (at least %.2f m inside) and map points by space\n",inset);
        for (std::size_t i = 0; i < interiorTicks.size(); ++i) {
            const auto& space = s.indoor.spaces[i];
            if (interiorTicks[i]) ++(space.hall ? hallsInside : roomsInside);
            const auto count = std::count_if(model.begin(),model.end(),[&](const Gaussian& g) {
                const auto d = g.center + s.indoor.launchPad - space.center;
                return std::abs(d.x) < space.half.x && std::abs(d.y) < space.half.y &&
                       std::abs(d.z) < space.half.z + 0.1; // Allow for floor depth uncertainty.
            });
            const std::string name = !space.name.empty() ? space.name :
                (space.hall ? "Hall " : "Room ") + std::to_string(i+1);
            std::printf("  %-12s %5.1f s, %td Gaussians\n",name.c_str(),interiorTicks[i]*Scene::dt,count);
        }
        std::printf("Surveyed interiors of %zu of %zu rooms and %zu of %zu hallways\n",
                    roomsInside,s.indoor.spaces.size()-halls,hallsInside,halls);
        const auto& search = host.progress();
        const auto& groups = search.history();
        if (room.apartment) std::puts("Completed a 360 degree survey over the launch pad.");
        std::printf("Host found %d distinct candidate%s, %d still reachable and unvisited\n",
                    search.total(),search.total() == 1 ? "" : "s",search.available());
        int visits = 0;
        for (std::size_t i = 0; i < groups.size(); ++i) {
            const auto& group = groups[i];
            visits += group.visits;
            const bool complete = group.visits == SurveySearch::groupSize;
            std::printf("Group %zu%s had %d completed visit%s and %d new candidate%s",i+1,
                        !complete ? " (partial)" : i ? "" : " (baseline)",
                        group.visits,group.visits == 1 ? "" : "s",
                        group.candidates,group.candidates == 1 ? "" : "s");
            if (complete && i && groups.front().candidates)
                std::printf(", %.2f%% of baseline rate",100*group.rate()/groups.front().rate());
            else if (group.visits)
                std::printf(", %.2f new per visit",group.rate());
            std::putchar('\n');
        }
        const char* reason = s.blocked() ? "host could not verify a clear path"
                           : search.reason() == SurveySearch::Stop::diminishing ? "new candidate rate at or below cutoff"
                           : "no reachable candidates left";
        std::printf("Search ended after %d visit%s (%s, cutoff %g%%)\n",
                    visits,visits == 1 ? "" : "s",reason,100*room.minGain);
        std::printf("Total flight %.1f s",s.time());
        if (host.route().holding) std::printf(", holding because the route home is blocked");
        else if (s.returning()) std::printf(", including %.1f s to return to the pad",s.returnDuration()*Scene::dt);
        std::putchar('\n');
    }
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
    if (!run.seek(time)) return 1;
    Renderer renderer(run.scene);
    return writeImage(run.frame(renderer));
}

int cameraSnapshot(double time, const Scenario* preset, bool rover) {
    Playback run(preset,false,true);
    const auto& scene = run.scene;
    if (rover && !scene.hasRover()) {
        std::fprintf(stderr,"The %s scenario only has a quadcopter. Use --camera quad.\n",preset->id);
        return 1;
    }
    if (!run.seek(time)) return 1;
    const auto& sensors = rover ? scene.rover->sensors : scene.quad.sensors;
    const auto& frame = sensors.latest(camera).value;
    std::printf("P6\n%d %d\n255\n",frame.width,frame.height);
    return std::fwrite(frame.pixels.data(),1,frame.pixels.size(),stdout) == frame.pixels.size() ? 0 : 1;
}

// Small true-color terminal fallback for machines without a local display.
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
    const auto& p = scene.scenario;
    if (p && p->room) {
        std::string label = p->room->apartment ? "Apartment" : "Seed " + std::to_string(scene.indoor.seed);
        if (scene.guided()) label += "  " + std::string(surveyPhase(scene).label);
        std::snprintf(buf,sizeof buf,"%5.2f s  %s  Quad %.2f m  Camera %g deg down  Ctrl+C to exit",
                      scene.time(),label.c_str(),scene.drone().position.z,p->room->cameraAngle);
    } else if (!scene.hasRover()) {
        std::snprintf(buf,sizeof buf,"%5.2f s  Quad %.2f m  Ctrl+C to exit",
                      scene.time(),scene.drone().position.z);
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
    const auto noise = noiseLevels(scene.quad.sensors.config().noise,scene.quad.outputs.actuatorNoise());
    if (!noise.empty()) {
        out += "\r\n";
        out.append("Noise " + noise,0,cols);
    }
    std::fputs(out.c_str(),stdout);
    std::fflush(stdout);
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
        if (input.swapViews && run.scene.network) renderer.swapViews();
        if (input.toggleMap && run.scene.guided()) renderer.toggleMap();
        if (input.togglePoints && run.scene.network) renderer.togglePoints();
        const Color* pixels = run.frame(renderer);
        if (useTerminal) terminal(pixels,run.scene);
        else if (!window.present(pixels)) break;
        run.advance(Scene::hz/fps);
        if (run.scene.ticks == run.stop) {
            if (!useTerminal && run.scene.network) {
                run.viewer(renderer.points()).inspect(window,&quit);
                break;
            }
            index = (index + 1) % cases.size();
            if (once && index == 0) break;
            run = nextRun();
            // A new apartment can have different litter beneath the flight.
            const auto* preset = cases[index];
            if (preset && preset->room && preset->room->apartment) renderer = Renderer(run.scene);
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
    auto& noise = room.noise;
    std::set<std::string_view> seen;
    while (argc > 1) {
        const std::string_view name = argv[1];
        const char* value = argc > 2 ? argv[2] : "";
        int consumed = 2;
        const bool noiseLevel = name == "--imu-noise" || name == "--camera-noise" || name == "--actuator-noise";
        const bool layout = name == "--seed" || name == "--spaces";
        std::optional<unsigned>* trashLevel = nullptr;
        if (name == "--trash") trashLevel = &room.trash.all;
        else if (name == "--living-room-trash") trashLevel = &room.trash.livingRoom;
        else if (name == "--kitchen-trash") trashLevel = &room.trash.kitchen;
        else if (name == "--bedroom-trash") trashLevel = &room.trash.bedroom;
        else if (name == "--bathroom-trash") trashLevel = &room.trash.bathroom;
        if ((trashLevel || name == "--scene") && !room.apartment) {
            std::fprintf(stderr,"Use %s with --scenario apartment.\n",argv[1]);
            return false;
        }
        if (layout && room.apartment) {
            std::fprintf(stderr,"Use %s with --scenario room. Apartment layouts come from --scene.\n",argv[1]);
            return false;
        }
        if (name == "--scene") {
            if (!*value) {
                std::fprintf(stderr,"Expected a YAML file after --scene.\n");
                return false;
            }
            room.sceneFile = value;
        } else if (trashLevel || noiseLevel || layout || name == "--quad-network" || name == "--host-network") {
            std::uint32_t number;
            const auto* end = value + std::strlen(value);
            const auto parsed = std::from_chars(value,end,number);
            if (parsed.ec != std::errc{} || parsed.ptr != end) {
                std::fprintf(stderr,"Expected an unsigned integer after %s.\n",argv[1]);
                return false;
            }
            if (trashLevel) {
                if (number > 100) {
                    std::fprintf(stderr,"Expected %s from 0 to 100.\n",argv[1]);
                    return false;
                }
                *trashLevel = number;
            } else if (noiseLevel) {
                const unsigned minimum = name == "--actuator-noise" ? 0 : 1;
                if (number < minimum || number > 100) {
                    std::fprintf(stderr,"Expected %s from %u to 100.\n",argv[1],minimum);
                    return false;
                }
                if (name == "--imu-noise") noise.imu = number;
                else if (name == "--camera-noise") noise.camera = number;
                else room.actuatorNoise = number;
            } else if (name == "--seed") room.map.seed = number;
            else if (name == "--spaces") {
                if (number < IndoorSource::minSpaces || number > IndoorSource::maxSpaces) {
                    std::fprintf(stderr,"Expected --spaces from %u to %u.\n",IndoorSource::minSpaces,IndoorSource::maxSpaces);
                    return false;
                }
                room.map.spaces = number;
            } else if (name == "--quad-network") wifi.quadNetwork = number;
            else wifi.hostNetwork = number;
        } else if (name == "--guided" || name == "--noisy" || (name == "--tour" && room.apartment)) {
            consumed = 1;
        } else if (name == "--publish") {
            const std::string_view streams = value;
            const bool both = streams == "camera,imu" || streams == "imu,camera";
            wifi.publishCamera = both || streams == "camera";
            wifi.publishImu = both || streams == "imu";
            if (!wifi.publishCamera && !wifi.publishImu && streams != "none") {
                std::fprintf(stderr,"Expected --publish camera,imu|camera|imu|none.\n");
                return false;
            }
        } else if (name == "--min-gain") {
            char* end;
            const double percent = std::strtod(value,&end);
            if (end == value || *end || !(percent >= 0 && percent <= 100)) {
                std::fprintf(stderr,"Expected --min-gain from 0 to 100 percent.\n");
                return false;
            }
            room.minGain = percent/100;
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
            std::fprintf(stderr,"Duplicate indoor option %s.\n",argv[1]);
            return false;
        }
        argv += consumed;
        argc -= consumed;
    }
    if (seen.count("--guided") || seen.count("--min-gain") || seen.count("--actuator-noise")) {
        if (seen.count("--tour")) {
            std::fprintf(stderr,"Use --tour without --guided, --min-gain or --actuator-noise.\n");
            return false;
        }
        room.guided = true;
    } else if (seen.count("--tour")) room.guided = false;
    if (seen.count("--noisy")) {
        if (!seen.count("--imu-noise")) noise.imu = SensorNoise::standard;
        if (!seen.count("--camera-noise")) noise.camera = SensorNoise::standard;
        if (room.guided && !seen.count("--actuator-noise")) room.actuatorNoise = SensorNoise::standard;
    }
    // Choose once per invocation. The same seed and space count reproduce
    // the layout regardless of any camera angle override.
    if (room.apartment) {
        if (!room.guided && !seen.count("--camera-angle")) room.cameraAngle = 40;
    } else {
        if (!seen.count("--seed")) room.map.seed = std::random_device{}();
        if (!seen.count("--camera-angle")) room.cameraAngle = (std::mt19937(~room.map.seed)() % 901) / 10.0;
    }
    return true;
}

} // namespace

int main(int argc, char** argv) try {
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
    if (option("--splat") && preset && preset->room) {
        if (argc == 2) return roomReport(preset,RoomOutput::splat);
        if (argc == 3 && !std::strcmp(argv[2],"--points")) return roomReport(preset,RoomOutput::points);
    }
    if (!reel && (argc == 3 || (argc == 4 && option("--camera")))) {
        const char* number = argv[argc-1];
        char* end;
        double n = std::strtod(number,&end);
        if (end != number && !*end) {
            const bool guided = preset && preset->room && preset->room->guided;
            // Guided playback discovers its end as it flies. Only require
            // that seek() can represent the requested tick.
            if (n >= 0 && n*Scene::hz <= std::numeric_limits<int>::max() &&
                (guided || n <= Scene::duration)) {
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
    std::printf("Usage: ./playpen [--once | --terminal | --headless [runs] | --frame seconds]\n"
              "       ./playpen --faults [--once | --terminal | --headless]\n"
              "       ./playpen --sensors [--once | --terminal | --headless]\n"
              "       ./playpen --scenario NAME [--once | --terminal | --headless | --frame seconds]\n"
              "       ./playpen [--scenario NAME] --camera rover|quad seconds\n"
              "Options for --scenario room only\n"
              "  --seed N                             Reproduce a random layout and camera angle.\n"
              "  --spaces N                           Total rooms and hallways from %u to %u (default random 6 to 10).\n"
              "Options for --scenario apartment only (trash levels from 0 to 100)\n"
              "  --scene FILE                         Load an apartment YAML file (default scenes/apartment.yaml).\n"
              "  --tour                               Fly the original scripted tour instead of exploring.\n"
              "  --trash N                            Randomly cover usable flat surfaces (50 = 45%%, 100 = 90%%).\n"
              "                                       Overrides scene defaults. Hallways use the average room level.\n"
              "  --living-room-trash N                Override the living room floor, tables and couch.\n"
              "  --kitchen-trash N                    Override the kitchen floor and counters.\n"
              "  --bedroom-trash N                    Override the bedroom floor, bed and furniture.\n"
              "  --bathroom-trash N                   Override the bathroom floor and fixture rims.\n"
              "Options for --scenario room or --scenario apartment (quadcopter only)\n"
              "  --camera-angle degrees               0 looks forward, 90 straight down. Default random in room.\n"
              "                                       Apartment defaults to 52 degrees, or 40 with --tour.\n"
              "  --noisy                              Set camera, IMU and guided actuator noise to 50 unless overridden.\n"
              "  --imu-noise N                        Accelerometer and gyro jitter, 1 to 100 (default 5).\n"
              "  --camera-noise N                     Black and white pixel noise, 1 to 100 (default clean).\n"
              "  --actuator-noise N                   Enable guidance and vary each rotor's target speed independently.\n"
              "                                       0 to 100 (default 5, 0 disables jitter). Up to +/-10%% at 100.\n"
              "  --quad-network N --host-network N    Matching Wi-Fi IDs connect over TCP loopback (default 1, 0 disconnects).\n"
              "  --publish camera,imu|camera|imu|none  Scanning and guided flight need both streams (default camera,imu).\n"
              "  --guided                             The host plans the flight. Enabled by default in the apartment.\n"
              "                                       Start with a 360 degree turn in place in the apartment, an orbit in room.\n"
              "                                       Explore reachable candidates, then return to the pad.\n"
              "                                       Motors stay off if the host is offline or either stream is disabled.\n"
              "  --min-gain PCT                       Stop when new candidates per visit fall to or below PCT of baseline.\n"
              "                                       Compare groups of %d completed visits against the first group.\n"
              "                                       Exclude candidates found during the opening survey.\n"
              "                                       Accepts 0 to 100%% and enables guidance.\n"
              "                                       Default %g%% visits all reachable candidates.\n"
              "For both indoor scenarios, --headless reports motor commands, new samples and the host's current view score.\n"
              "Guided flights also report new candidates per visit and the reason the search ended.\n"
              "Both indoor flights show a live Gaussian preview. Press G in the window to swap it with the floor plan.\n"
              "During guided flight, press M to switch between the floor plan and the host's occupancy grid.\n"
              "Press P in the live preview or after landing to toggle opaque, one-pixel Gaussian centers.\n"
              "After landing, the full viewer opens. --splat writes it as PPM. Use --splat --points for centers.\n"
              "Default: loop the 24 s demo. --faults (motors) and --sensors play eight seconds per case.\n"
              "Quit with Q or Escape, or Ctrl+C in a terminal. --frame and --camera write PPM to stdout.\n",
              IndoorSource::minSpaces,IndoorSource::maxSpaces,SurveySearch::groupSize,
              100*defaultMinGain);
    for (const auto& entry : scenarios) std::printf("  %-10s %s\n",entry.id,entry.title);
    return argc == 2 && option("--help") ? 0 : 1;
} catch (const std::runtime_error& error) {
    std::fprintf(stderr,"playpen: %s\n",error.what());
    return 1;
}
