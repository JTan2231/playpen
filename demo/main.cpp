#include "editor.hpp"
#include "hud.hpp"
#include "render.hpp"
#include "../graphics/viewer.hpp"
#include "../graphics/window.hpp"
#include "../simulation/scene.hpp"
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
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
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t quit = 0;

int benchmark(const Settings& settings, int runs) {
    unsigned long long steps = 0;
    const auto start = Clock::now();
    for (int run = 0; run < runs; ++run) {
        Scene scene(settings);
        while (!scene.finished()) scene.step();
        steps += scene.ticks;
    }
    const double seconds = std::chrono::duration<double>(Clock::now() - start).count();
    std::printf("%d %s survey%s, %llu steps in %.3f s, %.0f steps/s (%.2f us/step)\n",
                runs,settings.scenarioName(),runs == 1 ? "" : "s",steps,seconds,steps/seconds,1e6*seconds/steps);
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

SplatViewer viewer(const Scene& scene, bool points) {
    const auto& wifi = scene.settings.wifi;
    const char* message = !scene.quad.battery.powered() ? "DRONE POWER LOSS"
                        : !wifi.connected() ? "HOST WIFI OFFLINE"
                        : !wifi.publishCamera || !wifi.publishImu ? "HOST NEEDS CAMERA AND IMU"
                        : "NO SURFACES RECONSTRUCTED";
    const auto& host = scene.network.host();
    return SplatViewer(host.splats(),message,host.discovery().total(),points);
}

int report(const Settings& settings) {
    Scene s(settings);
    const auto launchPosition = s.drone().position;
    const auto& battery = s.quad.battery;
    double peak = 0, travel = 0;
    // Observer only. Distinguish a brief doorway crossing from flight with
    // the entire quad inside the space at survey height.
    constexpr double inset = environments::wallThickness + Quadcopter::radius;
    std::vector<int> interiorTicks(s.indoor.spaces.size());
    while (!s.finished()) {
        const auto previous = s.drone().position;
        s.step();
        peak = std::max(peak,s.drone().position.z);
        travel += sim::length(s.drone().position - previous);
        if (std::abs(s.drone().position.z-surveyAltitude) <= 0.25) {
            const auto& space = s.indoor.spaces[s.currentSpace];
            const auto d = s.drone().position-space.center;
            if (std::abs(d.x) < space.half.x-inset && std::abs(d.y) < space.half.y-inset)
                ++interiorTicks[s.currentSpace];
        }
    }
    const auto& host = s.network.host();
    const auto& noise = s.quad.sensors.config().noise;
    const auto& wifi = settings.wifi;
    const auto& stats = s.network.stats();
    const auto model = host.splats();
    const auto& discovery = host.discovery();
    const auto halls = s.indoor.hallCount();
    const bool powered = battery.powered();
    std::printf("%s survey: %zu rooms, %zu hallway%s, camera %g deg down\n",
                settings.scenarioName(),s.indoor.spaces.size()-halls,halls,halls == 1 ? "" : "s",settings.cameraAngle);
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
    std::printf("Quadcopter: %.2f m traveled, peak center Z %.2f m, final distance from launch %.3f m\n"
                "Wi-Fi: quad network %u, host network %u, %s, camera %s, IMU %s\n"
                "Host received: %d RGB frames, %d IMU samples\n"
                "Host control: %s, %d rate setpoints received by quad\n"
                "Host discovery: %d new surface samples in last keyframe, %zu total, current view score %d\n"
                "%s scan: %d RGB frames, %zu Gaussians\n",
                travel,peak,sim::length(s.drone().position - launchPosition),wifi.quadNetwork,wifi.hostNetwork,
                !powered ? "quad unpowered" : wifi.connected() ? "connected via TCP loopback" : "offline",
                powered && wifi.publishCamera ? "on" : "off",powered && wifi.publishImu ? "on" : "off",
                stats.camera,stats.imu,powered && stats.commands ? "on" : "unavailable",stats.commands,
                discovery.learned(),discovery.total(),host.score(),settings.scenarioName(),host.frames(),model.size());
    std::printf("Battery: %.2f%% to %.2f%%, %.2f V final, %.3f Wh delivered, peak %.1f W and %.2f A\n",
                100*settings.initialCharge,100*battery.charge(),battery.voltage(),battery.usedWh(),
                battery.peakWatts(),battery.peakCurrent());
    if (noise.enabled())
        std::printf("Sensor noise (1-100): %s\n",noiseLevels(noise).c_str());
    std::printf("Actuator noise (0-100): %u\n",s.quad.outputs.actuatorNoise());
    if (s.powerLossTick >= 0) {
        std::printf("Power loss at %.2f s. Motors, sensors and Wi-Fi shut down.\n",s.powerLossTick*Scene::dt);
        return 0;
    }
    if (!stats.commands) {
        std::puts(!wifi.connected() ? "Motors stayed off because the host was offline."
                                    : "Motors stayed off because the host needs both camera and IMU data.");
        return 0;
    }
    std::printf("Flight visited %zu of %zu spaces\n",s.spacesVisited(),s.indoor.spaces.size());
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
        std::printf("  %-12s %5.1f s, %td Gaussians\n",space.name.c_str(),interiorTicks[i]*Scene::dt,count);
    }
    std::printf("Surveyed interiors of %zu of %zu rooms and %zu of %zu hallways\n",
                roomsInside,s.indoor.spaces.size()-halls,hallsInside,halls);
    const auto& search = host.progress();
    const auto& groups = search.history();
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
                       : search.reason() == SurveySearch::Stop::reserve ? "time reserved for return and landing"
                       : search.reason() == SurveySearch::Stop::diminishing ? "new candidate rate at or below cutoff"
                       : "no reachable candidates left";
    std::printf("Search ended after %d visit%s (%s, cutoff %g%%)\n",
                visits,visits == 1 ? "" : "s",reason,100*settings.minGain);
    std::printf("Total flight %.1f s",s.time());
    if (host.route().holding) std::printf(", holding because the route home is blocked");
    else if (s.returning()) std::printf(", including %.1f s to return to the pad",s.returnDuration()*Scene::dt);
    std::putchar('\n');
    return 0;
}

int snapshot(const Settings& settings, double time, bool onboard) {
    Scene scene(settings);
    const int target = std::lround(time*Scene::hz);
    while (scene.ticks < target && !scene.finished()) scene.step();
    if (onboard && !scene.quad.battery.powered()) {
        std::fprintf(stderr,"Camera unavailable after power loss at %.2f s.\n",scene.powerLossTick*Scene::dt);
        return 1;
    }
    if (scene.ticks != target) {
        std::fprintf(stderr,"Flight ended at %.2f s, before the requested time.\n",scene.time());
        return 1;
    }
    if (!onboard) {
        Renderer renderer(scene);
        return writeImage(renderer.frame(scene));
    }
    const auto& frame = scene.quad.sensors.latest(camera).value;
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
    cols = std::clamp(std::min(cols,4*(rows-3)),4,200);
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
    std::snprintf(buf,sizeof buf,"%5.2f s  %s  %s  Quad %.2f m  Camera %g deg down  Ctrl+C to exit",
                  scene.time(),scene.settings.scenarioName(),surveyPhase(scene).label,
                  scene.drone().position.z,scene.settings.cameraAngle);
    out.append(buf, std::min(std::strlen(buf),static_cast<std::size_t>(cols)));
    out += "\033[K\r\n";
    const auto& battery = scene.quad.battery;
    const auto noise = noiseLevels(scene.quad.sensors.config().noise,scene.quad.outputs.actuatorNoise());
    std::snprintf(buf,sizeof buf,"Battery %.1f%%  %.2f V  %.1f A",100*battery.charge(),
                  battery.voltage(),battery.current());
    std::string status = buf;
    if (!noise.empty()) status += "  Noise " + noise;
    out.append(status,0,cols);
    out += "\033[K\r\n\033[K";

    const int scale = powerScale(scene);
    const int prefix = std::snprintf(buf,sizeof buf,"Power %6.1f W  %6.3f Wh used  %d s  0 - %4d W  ",
                                     battery.watts(),battery.usedWh(),Scene::powerSeconds,scale);
    out.append(buf,std::min(cols,prefix));
    // Preserve peaks when several samples share a terminal column.
    constexpr const char* levels[] = {"·","▁","▂","▃","▄","▅","▆","▇","█"};
    const int bars = std::min(cols-prefix,Scene::powerSamples);
    const int missing = Scene::powerSamples - int(scene.recentWatts.size());
    const auto first = scene.recentWatts.begin();
    for (int i = 0; i < bars; ++i) {
        const int begin = std::max(0,i*Scene::powerSamples/bars - missing);
        const int end = (i+1)*Scene::powerSamples/bars - missing;
        if (end <= 0) {
            out += ' ';
            continue;
        }
        const double peak = *std::max_element(first+begin,first+end);
        out += levels[int(std::ceil(8*peak/scale))];
    }
    std::fputs(out.c_str(),stdout);
    std::fflush(stdout);
}

int play(const Settings& settings, bool useTerminal, bool once) {
    Window window;
    const auto title = std::string("Playpen | ") + settings.scenarioName() + " survey";
    if (!useTerminal && !window.open(width,height,title.c_str())) {
#if defined(__unix__) || defined(__APPLE__)
        if (!isatty(STDOUT_FILENO)) {
            std::fprintf(stderr,"No local display or terminal. Running headless.\n");
            return report(settings);
        }
#endif
        useTerminal = true;
    }
    std::signal(SIGINT, [](int) { quit = 1; });
    std::signal(SIGTERM, [](int) { quit = 1; });
    Scene scene(settings,once || useTerminal ? Scene::Start::survey : Scene::Start::landed);
    Renderer renderer(scene);
    LayoutEditor editor(scene);
    std::optional<SplatViewer> scan;
    bool redraw = true;
    const int fps = useTerminal ? 24 : 60;
    if (useTerminal) std::fputs("\033[?1049h\033[?25l",stdout);
    auto deadline = Clock::now();
    while (!quit) {
        ViewInput input;
        if (!useTerminal && !window.poll(input)) break;
        bool changed = false;
        for (auto key : input.apartmentKeys) {
            using Key = ApartmentKey;
            if (key == Key::resetDrone || key == Key::resetApartment ||
                (scan && (key == Key::launch || key == Key::next))) {
                scan.reset();
                scene.resetDrone();
                renderer.resetView();
            }
            if (scan) continue; // Arrows and R control the completed scan.
            if (key == Key::launch) {
                if (scene.parked()) editor.selected.reset();
                scene.launch();
            } else if (editor.edit(scene,key)) changed = true;
        }
        if (changed) renderer.refreshFurniture(scene);

        if (scan) {
            if (scan->update(input) && !window.present(scan->frame())) break;
        } else if (!scene.parked() || redraw || input.redraw || !input.apartmentKeys.empty()) {
            if (!scene.parked()) {
                if (input.swapViews) renderer.swapViews();
                if (input.toggleMap) renderer.toggleMap();
                if (input.togglePoints) renderer.togglePoints();
                if (editor.selected && !input.apartmentKeys.empty()) renderer.showPlan();
            }
            const Color* pixels = renderer.frame(scene,editor.selected);
            if (useTerminal) terminal(pixels,scene);
            else if (!window.present(pixels)) break;
            redraw = false;
            for (int i = 0; i < Scene::hz/fps && !scene.parked() && !scene.finished(); ++i) scene.step();
            if (scene.finished()) {
                if (useTerminal) {
                    if (once) break;
                    scene = Scene(settings);
                    renderer = Renderer(scene);
                } else {
                    editor.selected.reset();
                    scan.emplace(viewer(scene,renderer.points()));
                    if (!window.present(scan->frame())) break;
                }
            }
        }
        deadline += std::chrono::nanoseconds(1000000000/fps);
        std::this_thread::sleep_until(deadline);
        if (Clock::now() - deadline > std::chrono::milliseconds(100)) deadline = Clock::now();
    }
    if (useTerminal) std::fputs("\033[0m\033[?25h\033[?1049l",stdout);
    return 0;
}

bool options(Settings& settings, int& argc, char**& argv) {
    auto& wifi = settings.wifi;
    auto& noise = settings.noise;
    std::set<std::string_view> seen;
    while (argc > 1) {
        const std::string_view name = argv[1];
        const char* value = argc > 2 ? argv[2] : "";
        int consumed = 2;
        const bool noiseLevel = name == "--imu-noise" || name == "--camera-noise" || name == "--actuator-noise";
        std::optional<unsigned>* trashLevel = nullptr;
        if (name == "--trash") trashLevel = &settings.trash.all;
        else if (name == "--living-room-trash") trashLevel = &settings.trash.livingRoom;
        else if (name == "--kitchen-trash") trashLevel = &settings.trash.kitchen;
        else if (name == "--bedroom-trash") trashLevel = &settings.trash.bedroom;
        else if (name == "--bathroom-trash") trashLevel = &settings.trash.bathroom;
        if (name == "--scenario") {
            if (std::string_view(value) == "hotel") settings.scenario = environments::Scenario::hotel;
            else if (std::string_view(value) != "apartment") {
                std::fprintf(stderr,"Expected --scenario apartment|hotel.\n");
                return false;
            }
        } else if (name == "--guided" || name == "--noisy") {
            consumed = 1;
        } else if (name == "--scene") {
            if (!*value) {
                std::fprintf(stderr,"Expected a YAML file after --scene.\n");
                return false;
            }
            settings.sceneFile = value;
        } else if (trashLevel || noiseLevel || name == "--quad-network" || name == "--host-network") {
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
                else settings.actuatorNoise = number;
            } else if (name == "--quad-network") wifi.quadNetwork = number;
            else wifi.hostNetwork = number;
        } else if (name == "--publish") {
            const std::string_view streams = value;
            const bool both = streams == "camera,imu" || streams == "imu,camera";
            wifi.publishCamera = both || streams == "camera";
            wifi.publishImu = both || streams == "imu";
            if (!wifi.publishCamera && !wifi.publishImu && streams != "none") {
                std::fprintf(stderr,"Expected --publish camera,imu|camera|imu|none.\n");
                return false;
            }
        } else if (name == "--min-gain" || name == "--battery") {
            char* end;
            const double percent = std::strtod(value,&end);
            if (end == value || *end || !(percent >= 0 && percent <= 100)) {
                std::fprintf(stderr,"Expected %s from 0 to 100 percent.\n",argv[1]);
                return false;
            }
            if (name == "--battery") settings.initialCharge = percent/100;
            else settings.minGain = percent/100;
        } else if (name == "--camera-angle") {
            char* end;
            const double angle = std::strtod(value,&end);
            if (end == value || *end || !(angle >= 0 && angle <= 90)) {
                std::fprintf(stderr,"Expected --camera-angle from 0 to 90 degrees.\n");
                return false;
            }
            settings.cameraAngle = angle;
        } else break;
        if (!seen.insert(name).second) {
            std::fprintf(stderr,"Duplicate option %s.\n",argv[1]);
            return false;
        }
        argv += consumed;
        argc -= consumed;
    }
    if (settings.sceneFile) {
        // A direct path to a built-in layout should also select its display name.
        const auto file = std::filesystem::path(settings.sceneFile).filename();
        if (file == "hotel.yaml") settings.scenario = environments::Scenario::hotel;
        if (file == "apartment.yaml") settings.scenario = environments::Scenario::apartment;
    }
    if (seen.count("--noisy")) {
        if (!seen.count("--imu-noise")) noise.imu = SensorNoise::standard;
        if (!seen.count("--camera-noise")) noise.camera = SensorNoise::standard;
        if (!seen.count("--actuator-noise")) settings.actuatorNoise = SensorNoise::standard;
    }
    return true;
}

} // namespace

int main(int argc, char** argv) try {
    auto option = [&](const char* name) { return argc > 1 && std::strcmp(argv[1],name) == 0; };
    Settings settings;
    if (!options(settings,argc,argv)) return 1;
    if (argc == 1 || (argc == 2 && (option("--once") || option("--terminal"))))
        return play(settings,option("--terminal"),option("--once"));
    if (argc == 2 && option("--headless")) return report(settings);
    if (argc == 3 && option("--headless")) {
        int runs;
        const auto* end = argv[2] + std::strlen(argv[2]);
        const auto parsed = std::from_chars(argv[2],end,runs);
        if (parsed.ec == std::errc{} && parsed.ptr == end && runs >= 1 && runs <= 10000)
            return benchmark(settings,runs);
        std::fprintf(stderr,"Expected a run count from 1 to 10000.\n");
        return 1;
    }
    if (option("--splat") && (argc == 2 || (argc == 3 && !std::strcmp(argv[2],"--points")))) {
        Scene scene(settings);
        while (!scene.finished()) scene.step();
        return writeImage(viewer(scene,argc == 3).frame());
    }
    if ((argc == 3 && (option("--frame") || option("--camera"))) ||
        (argc == 4 && option("--camera") && !std::strcmp(argv[2],"quad"))) {
        const char* number = argv[argc-1];
        char* end;
        const double time = std::strtod(number,&end);
        if (end != number && !*end && time >= 0 && time*Scene::hz <= std::numeric_limits<int>::max())
            return snapshot(settings,time,option("--camera"));
        std::fprintf(stderr,"Expected a valid time in seconds.\n");
        return 1;
    }
    std::printf("Usage: ./playpen [options] [--once | --terminal | --headless [runs] | --frame seconds | --camera seconds | --splat [--points]]\n"
              "The guided drone takes off, explores while mapping and returns home.\n"
              "Scene options (trash levels from 0 to 100)\n"
              "  --scenario apartment|hotel           Choose a furnished layout (default apartment).\n"
              "  --scene FILE                         Load a YAML file in place of the chosen layout.\n"
              "  --trash N                            Randomly cover usable flat surfaces (50 = 45%%, 100 = 90%%).\n"
              "                                       Overrides scene defaults. Hallways use the average room level.\n"
              "  --living-room-trash N                Override the living room floor, tables and couch.\n"
              "  --kitchen-trash N                    Override the kitchen floor and counters.\n"
              "  --bedroom-trash N                    Override the bedroom floor, bed and furniture.\n"
              "  --bathroom-trash N                   Override the bathroom floor and fixture rims.\n"
              "Drone and host options\n"
              "  --battery PCT                        Initial battery charge, 0 to 100%% (default 100%%).\n"
              "  --camera-angle degrees               0 looks forward, 90 straight down (default %g).\n"
              "  --noisy                              Set camera, IMU and actuator noise to 50 unless overridden.\n"
              "  --imu-noise N                        Accelerometer and gyro jitter, 1 to 100 (default 5).\n"
              "  --camera-noise N                     Black and white pixel noise, 1 to 100 (default clean).\n"
              "  --actuator-noise N                   Vary each rotor's target speed independently.\n"
              "                                       0 to 100 (default 5, 0 disables jitter). Up to +/-10%% at 100.\n"
              "  --quad-network N --host-network N    Matching Wi-Fi IDs connect over TCP loopback (default 1, 0 disconnects).\n"
              "  --publish camera,imu|camera|imu|none  Scanning and guided flight need both streams (default camera,imu).\n"
              "                                       Motors stay off if the host is offline or either stream is disabled.\n"
              "  --min-gain PCT                       Stop when new candidates per visit fall to or below PCT of baseline.\n"
              "                                       Compare groups of %d completed visits against the first group.\n"
              "                                       Exclude candidates found during takeoff and the first leg.\n"
              "                                       Accepts 0 to 100%%.\n"
              "                                       Default %g%%. Use 0 to disable the gain cutoff.\n"
              "The host reserves time to return and land within a %d s flight budget.\n"
              "--headless reports the survey results. Supply a run count to time complete flights instead.\n"
              "The default window starts on the pad. Press L to launch a survey with the current layout.\n"
              "Tab selects the next item. Use arrows to move it, hold R to rotate in 1 degree steps,\n"
              "and press Escape to deselect. Shift+R returns the drone to the pad and ends the run.\n"
              "Ctrl+Shift+R also restores the original layout. Edits last until the window closes.\n"
              "Press G to swap the live Gaussian preview with the floor plan.\n"
              "Press M to switch between the floor plan and the host's occupancy grid.\n"
              "Press P in the live preview or after landing to toggle opaque, one-pixel Gaussian centers.\n"
              "After landing, the full viewer opens. --splat writes it as PPM. Use --splat --points for centers.\n"
              "Quit with Q, or Ctrl+C in a terminal. --frame and --camera write PPM to stdout.\n",
              defaultCameraAngle,SurveySearch::groupSize,100*defaultMinGain,flightBudget/tickRate);
    return argc == 2 && option("--help") ? 0 : 1;
} catch (const std::runtime_error& error) {
    std::fprintf(stderr,"playpen: %s\n",error.what());
    return 1;
}
