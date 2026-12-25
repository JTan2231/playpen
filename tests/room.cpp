#include "../demo/routes.hpp"
#include "ground_truth.hpp"
#include "../demo/render.hpp"
#include "../demo/hud.hpp"
#include "../demo/viewer.hpp"
#include "../demo/paint.hpp"
#include "../robots/network.hpp"
#include <cassert>
#include <cstdio>

using namespace demo;
using namespace robots;

static bool sameLayout(const Scene& a, const Scene& b) {
    const auto& left = a.world.obstacles;
    const auto& right = b.world.obstacles;
    return std::equal(left.begin(), left.end(), right.begin(), right.end(),
                      [](const sim::Box& x, const sim::Box& y) {
                          return length(x.center-y.center) == 0 && length(x.half-y.half) == 0;
                      });
}

static void layout(Scenario preset) {
    Scene scene(&preset), replay(&preset);
    assert(sameLayout(scene, replay));
    auto other = preset;
    other.room->cameraAngle = 0;
    assert(sameLayout(scene, Scene(&other)));
    other.room->map.spaces = scene.indoor.spaces.size();
    assert(sameLayout(scene, Scene(&other)));
    ++other.room->map.seed;
    assert(!sameLayout(scene, Scene(&other)));
    const auto& boxes = scene.world.obstacles;
    const auto first = scene.indoor.firstBox;
    assert(boxes.size() > first + 1);
    bool varied = false;
    for (std::size_t i = first; i < boxes.size(); ++i) {
        const auto& box = boxes[i];
        const auto h = box.half;
        if (length(h - boxes[first].half) > 0.01) varied = true;
        assert(h.x > 0 && h.y > 0 && h.z > 0 && box.center.z == h.z);
        assert(box.center.z + h.z < 1.5); // Clearance below the flight path.
        const auto& spaces = scene.indoor.spaces;
        const auto space = std::find_if(spaces.begin(),spaces.end(),[&](const Space& s) {
            const auto d = box.center-s.center;
            return std::abs(d.x)+h.x <= s.half.x-wallThickness &&
                   std::abs(d.y)+h.y <= s.half.y-wallThickness;
        });
        assert(space != spaces.end());
        if (space->hall) assert(space == spaces.begin()+1 && std::abs(box.center.y) >= h.y+0.85);
        const auto offset = box.center - roomPad;
        assert(std::abs(offset.x) > markRadius + h.x || std::abs(offset.y) > markRadius + h.y);
        for (std::size_t j = first; j < i; ++j) {
            const auto d = box.center - boxes[j].center, reach = h + boxes[j].half;
            assert(std::abs(d.x) >= reach.x || std::abs(d.y) >= reach.y || std::abs(d.z) >= reach.z);
        }
    }
    assert(varied);

    Renderer display(scene);
    const auto* frame = display.frame(scene);
    const std::vector<Color> initial(frame, frame + width*height);
    auto checkScan = [&](Panel panel) {
        const auto model = scene.network->host().preview();
        std::vector<Color> expected;
        SplatViewer::preview(expected,panel.w,panel.h,model);
        const auto* image = display.frame(scene);
        for (int y = 0; y < panel.h; ++y) {
            const auto row = expected.begin()+y*panel.w;
            assert(std::equal(row,row+panel.w,image+(panel.y+y)*width+panel.x));
        }
        return model.size();
    };
    while (scene.ticks < 4*Scene::hz) scene.step();
    const auto firstScan = checkScan(inset);
    assert(firstScan > 0);
    display.swapViews();
    assert(checkScan(overview) == firstScan);
    while (scene.ticks < 8*Scene::hz) scene.step();
    assert(checkScan(overview) > firstScan);
    display.swapViews();
    checkScan(inset);
    assert(std::equal(initial.begin(),initial.end(),display.frame(replay)));
}

static void textures(Scenario preset) {
    Scene scene(&preset);
    auto& world = scene.world;
    auto& eye = world.bodies.front();
    const auto seed = preset.room->map.seed;
    // With cartons removed, the floor grid must line up in world coordinates
    // even when the camera moves from one floor slab to another.
    world.obstacles.resize(scene.indoor.firstBox);
    const auto down = roomCamera({{},Quat::axisAngle({0,1,0},sim::pi/2)},seed,scene.indoor);
    for (const auto& space : scene.indoor.spaces) {
        for (double x : {std::round(space.center.x), space.center.x+0.31}) {
            eye.position = {x,space.center.y+0.8,1.5};
            const auto image = down({world,0,0,Scene::dt});
            assert(image.pixel(319,239) == roomPaint(x,eye.position.y,space.hall));
        }
    }
    IndoorLayout sample;
    sample.firstBox = 1;
    const auto lens = roomCamera({},seed,sample);
    const auto other = roomCamera({},seed+1,sample);
    auto check = [&](double depth) {
        const auto image = lens({world,0,0,Scene::dt});
        assert(image.pixels == lens({world,0,framePeriod,Scene::dt}).pixels);
        assert(image.pixels != other({world,0,0,Scene::dt}).pixels);

        // Moving the lens left by four pixels must shift the same print right.
        eye.position.y += 4*depth/(image.width/2);
        const auto shifted = lens({world,0,0,Scene::dt});

        // A printed pattern has edges but most neighboring pixels agree.
        int edges = 0;
        for (int y = 0; y < image.height; ++y)
            for (int x = 0; x < image.width; ++x) {
                const auto c = image.pixel(x,y);
                if (x+4 < image.width) assert(c == shifted.pixel(x+4,y));
                if (x && c != image.pixel(x-1,y)) ++edges;
                if (y && c != image.pixel(x,y-1)) ++edges;
            }
        assert(edges > 0 && edges < image.width*image.height/3);
    };

    // Fill the view with one face so the layout cannot account for variation.
    world.obstacles = {{{5.26,0,1.75},{0.06,3,1.75}}};
    eye.position = {3.2,0,1.75};
    check(2.0);
    world.obstacles.push_back({{0,0,0.375},{0.5,0.5,0.375}});
    eye.position = {-1,0,0.375};
    check(0.5);
    eye.position = {0,0,1.25};
    eye.orientation = Quat::axisAngle({0,1,0},sim::pi/2);
    check(0.5);
}

struct Result {
    std::size_t discoveries, baseline;
    Completeness quality;
};

static Result circuit(Scenario preset, double degrees) {
    preset.room->cameraAngle = degrees;
    const bool guided = preset.room->guided;
    Scene scene(&preset);
    assert(!scene.hasRover() && scene.world.bodies.size() == 1);
    assert(length(scene.drone().position - roomStart) < 1e-9);
    const robots::CameraMount mount{quadLens.offset, Quat::axisAngle({0,1,0}, degrees*sim::pi/180)};
    const auto lens = roomCamera(mount,preset.room->map.seed,scene.indoor);
    auto& network = *scene.network;
    double sweep = 0, peak = 0, minInward = 1;
    bool leftEllipse = false, crossedHall = false, reachedRoom = false;
    std::size_t baseline = 0;
    auto target = roomPad + Viewpoint{}.position;
    while (scene.ticks < scene.endTick()) {
        const auto last = scene.drone().position;
        if (guided) {
            assert(network.command() && network.command()->tick == scene.ticks);
            assert(scene.quad.nodes.motors == network.command()->value);
            // Check the flown leg against the host's planned destination.
            const auto& route = network.host().route();
            if (scene.ticks >= orbitEnd && (scene.ticks-orbitEnd)%legTicks == 0 &&
                (!scene.returning() || scene.ticks == route.returnStart)) {
                assert(length(last-target) < 0.1);
                if (!scene.returning()) {
                    target = roomPad + route.to.position;
                    assert(std::hypot(target.x-last.x,target.y-last.y) > 0.05);
                    assert(length(target-last) <= maxStep+0.1);
                }
            }
        }
        scene.step();
        const auto p = scene.drone().position;
        peak = std::max(peak,p.z);
        const double radius = std::hypot(p.x/roomRadiusX,p.y/roomRadiusY);
        if (scene.ticks <= orbitEnd) {
            sweep += std::atan2(cross(last,p).z, last.x*p.x + last.y*p.y);
            assert(std::abs(radius-1) < 0.2);
            if (scene.ticks == orbitEnd) baseline = network.host().discovery().total();
        } else if (guided && !scene.returning() && std::abs(radius-1) > 0.35) {
            leftEllipse = true;
        }
        if (scene.time() >= 4 && scene.ticks <= scene.endTick()-4*Scene::hz) {
            assert(p.z > 1.8 && p.z < (scene.ticks <= orbitEnd ? 2.2 : 3.2));
            // Verify the entire flown path against the physical walls,
            // including the host-directed return.
            for (const auto& wall : scene.indoor.walls) {
                const auto& b = scene.world.obstacles[wall.obstacle];
                const auto d = p-b.center;
                assert(std::abs(d.z) >= b.half.z+0.18 || std::abs(d.x) >= b.half.x+0.52 ||
                       std::abs(d.y) >= b.half.y+0.52);
            }
            const auto& hall = scene.indoor.spaces[1];
            if (std::abs(p.x) < hall.half.x-wallThickness) crossedHall = true;
            if (p.x > hall.half.x+wallThickness) reachedRoom = true;
            const auto front = scene.drone().orientation.rotate({1,0,0});
            minInward = std::min(minInward,dot(front,sim::normalized({-p.x,-p.y,0})));
            if (scene.ticks == orbitEnd) assert(minInward > 0.96);
        } else if (scene.time() > 4) {
            assert(std::hypot(p.x-roomPad.x,p.y-roomPad.y) < 0.1);
        }
        if (scene.ticks % Scene::hz == 0) {
            const auto& frame = scene.quad.sensors.latest(camera);
            assert(frame.tick == scene.ticks);
            assert(frame.value.pixels == lens({scene.world,0,scene.ticks,Scene::dt}).pixels);
        }
    }
    if (guided) {
        assert(leftEllipse && scene.returning() && !scene.blocked());
        assert(scene.spacesVisited() == scene.indoor.spaces.size());
        // The gain cutoff can be reached back in the main corridor,
        // where the host can plan a direct approach to the pad.
        assert(scene.returnDuration() >= returnTicks);
        assert(peak > 2.4 && peak < 3.2); // Climb in the main corridor.
        assert(minInward < 0.96);         // The host also commanded a turn.
        const auto& search = network.host().progress();
        // Seed 17 is still productive after the fifth adaptive pass.
        assert(scene.passes()-1 > 5);
        assert(int(search.history().size()) == scene.passes());
        assert(search.reason() == SurveySearch::Stop::diminishing);
        const auto& passes = search.history();
        for (std::size_t i = 1; i+1 < passes.size(); ++i)
            assert(passes[i].rate()/passes.front().rate() > preset.room->minGain);
        assert(search.relativeGain() <= preset.room->minGain);
    } else {
        assert(scene.spacesVisited() == 3);
        assert(minInward > 0.96 && scene.passes() == 1);
        assert(network.host().progress().history().empty());
    }
    assert(crossedHall && reachedRoom);
    assert(std::abs(std::abs(sweep) - 2*sim::pi) < 0.05);
    assert(length(scene.drone().position - roomStart) < 0.05);
    assert(length(scene.drone().velocity) < 0.01);

    assert(network.stats().camera == 1 + scene.ticks/framePeriod);
    assert(network.stats().imu == 1 + scene.ticks);
    const auto& scan = network.host();
    assert(scan.frames() == 1 + scene.ticks/framePeriod);
    assert(network.stats().commands == (guided ? scene.ticks+1 : 0));
    assert(scan.discovery().total() > 0);
    // Only the test translates the host's local map into the simulator frame.
    auto model = scan.splats();
    for (auto& g : model) g.center += roomPad;
    int floor = 0, lids = 0;
    for (const auto& g : model) {
        assert(std::isfinite(length(g.center)) && length(g.normal) == 1);
        if (g.normal.z != 1) continue;
        if (std::abs(g.center.z) < 0.05) ++floor;
        for (std::size_t i = scene.indoor.firstBox; i < scene.world.obstacles.size(); ++i) {
            const auto& box = scene.world.obstacles[i];
            const auto d = g.center-box.center;
            if (std::abs(d.x) < box.half.x && std::abs(d.y) < box.half.y &&
                std::abs(d.z-box.half.z) < 0.05) ++lids;
        }
    }
    assert(floor > 1000 && lids > 1000);
    // Include the entire structure in both guided and baseline coverage.
    return {scan.discovery().total(),baseline,measureCompleteness(scene.indoor,scene.world.obstacles,model)};
}

static void lostLink(Scenario preset) {
    preset.room->guided = true;
    Scene scene(&preset);
    while (scene.ticks < orbitStart) scene.step();
    assert(scene.drone().position.z > 1.8 && scene.quad.outputs.speed[0] > 0);
    // The already-delivered command executes once. Without a host, even
    // fresh sensor data cannot generate another command or a return flight.
    scene.network.reset();
    scene.step();
    assert(scene.quad.nodes.motors == Motors{});
    const auto speeds = scene.quad.outputs.speed;
    for (int i = 0; i < framePeriod; ++i) {
        scene.step();
        assert(scene.quad.nodes.motors == Motors{});
    }
    for (int i = 0; i < 4; ++i) assert(scene.quad.outputs.speed[i] < speeds[i]);
    assert(!scene.returning());

    for (auto wifi : {WifiSettings{1,2}, WifiSettings{1,1,false,true}, WifiSettings{1,1,true,false}}) {
        preset.room->wifi = wifi;
        Scene idle(&preset);
        while (idle.ticks < Scene::hz) idle.step();
        assert(idle.network->stats().commands == 0);
        assert(idle.network->host().preview().empty());
        assert(idle.quad.outputs.speed == Motors{});
        assert(length(idle.drone().position-roomStart) < 0.01);
    }
}

int main() {
    const auto* room = findScenario("room");
    assert(room && room->room && !room->hasFault());
    Scenario preset = *room;
    preset.room->map.seed = 17;
    layout(preset);
    textures(preset);
    lostLink(preset);
    circuit(preset,0);
    circuit(preset,90);
    const auto baseline = circuit(preset,45.5);
    preset.room->guided = true;
    const auto guided = circuit(preset,45.5);
    assert(guided.baseline == baseline.baseline && baseline.baseline > 0);
    assert(guided.discoveries > baseline.discoveries);
    assert(guided.quality.total().fraction() > baseline.quality.total().fraction() + 0.05);
    assert(guided.quality.precision > 0.85);
    std::puts("Room circuit tests passed");
}
