#include "ground_truth.hpp"
#include "../demo/render.hpp"
#include "../demo/paint.hpp"
#include "../demo/network.hpp"
#include <cassert>
#include <cstdio>

using namespace demo;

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
    ++other.room->seed;
    assert(!sameLayout(scene, Scene(&other)));
    const auto& boxes = scene.world.obstacles;
    assert(boxes.size() > Room::firstBox + 1);
    bool varied = false;
    for (std::size_t i = Room::firstBox; i < boxes.size(); ++i) {
        const auto& box = boxes[i];
        const auto h = box.half;
        if (length(h - boxes[Room::firstBox].half) > 0.01) varied = true;
        assert(h.x > 0 && h.y > 0 && h.z > 0 && box.center.z == h.z);
        assert(box.center.z + h.z < 1.5); // Clearance below the flight path.
        assert(std::abs(box.center.x) + h.x <= boxes.front().half.x);
        assert(std::abs(box.center.y) + h.y <= boxes.front().half.y);
        const auto offset = box.center - roomPad;
        assert(std::abs(offset.x) > markRadius + h.x || std::abs(offset.y) > markRadius + h.y);
        for (std::size_t j = 1; j < i; ++j) {
            const auto d = box.center - boxes[j].center, reach = h + boxes[j].half;
            assert(std::abs(d.x) >= reach.x || std::abs(d.y) >= reach.y || std::abs(d.z) >= reach.z);
        }
    }
    assert(varied);

    Renderer display(scene);
    const auto* frame = display.frame(scene);
    const std::vector<Color> initial(frame, frame + width*height);
    while (scene.ticks < 8*Scene::hz) scene.step();
    assert(!std::equal(initial.begin(),initial.end(),display.frame(scene)));
    assert(std::equal(initial.begin(),initial.end(),display.frame(replay)));
}

static void textures(Scenario preset) {
    Scene scene(&preset);
    auto& world = scene.world;
    auto& eye = world.bodies.front();
    const auto seed = preset.room->seed;
    const robots::Camera lens{{}, roomPaint, nullptr, roomColors, RoomTexture{seed}};
    const robots::Camera other{{}, roomPaint, nullptr, roomColors, RoomTexture{seed+1}};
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
    world.obstacles.resize(Room::firstBox);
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
    const robots::Camera lens{mount, roomPaint, nullptr, roomColors, RoomTexture{preset.room->seed}};
    RoomNetwork network(preset.room->wifi,degrees,guided,preset.room->minGain);
    network.step(scene.ticks,scene.quad.sensors);
    double sweep = 0, peak = 0, minInward = 1;
    bool leftEllipse = false;
    std::size_t baseline = 0;
    auto target = roomPad + Viewpoint{}.position;
    while (scene.ticks < scene.endTick()) {
        const auto last = scene.drone().position;
        if (guided && scene.ticks >= orbitEnd && !scene.returning() &&
            (scene.ticks-orbitEnd)%legTicks == 0) {
            // Check actual motion against the last delivered destination.
            assert(length(last-target) < 0.1);
            assert(network.feedback());
            const auto& hint = *network.feedback();
            target = roomPad + hint.target.position;
            if (hint.action != ScanAction::land)
                assert(std::hypot(target.x-last.x,target.y-last.y) > 1);
        }
        scene.step(network.feedback());
        network.step(scene.ticks,scene.quad.sensors);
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
            assert(std::abs(p.x) < 4.4 && std::abs(p.y) < 2.4);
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
        assert(leftEllipse && scene.returning());
        assert(peak > 2.5 && peak < 3.2); // Climb without reaching the ceiling.
        assert(minInward < 0.96);         // The pilot also followed a turn request.
        const auto& search = network.host().progress();
        assert(scene.passes() >= 2 && scene.passes() <= maxPasses && scene.landingCommand());
        assert(int(search.history().size()) == scene.passes());
        if (search.reason() == SurveySearch::Stop::limit) {
            assert(scene.passes() == maxPasses && search.relativeGain() > preset.room->minGain);
        } else {
            assert(search.reason() == SurveySearch::Stop::diminishing);
            assert(search.relativeGain() <= preset.room->minGain);
        }
    } else {
        assert(minInward > 0.96 && scene.passes() == 1);
        assert(network.host().progress().history().empty());
    }
    assert(std::abs(std::abs(sweep) - 2*sim::pi) < 0.05);
    assert(length(scene.drone().position - roomStart) < 0.05);
    assert(length(scene.drone().velocity) < 0.01);

    // The last exposure is still in transit at the end of the flight.
    assert(network.stats().camera == scene.ticks/framePeriod);
    network.finish();
    assert(network.stats().imu == 1 + scene.ticks && !network.stats().dropped);
    const auto& scan = network.host();
    assert(scan.frames() == 1 + scene.ticks/framePeriod);
    assert(network.stats().feedback == (guided ? scan.frames() : 0));
    assert(scan.discovery().total() > 0);
    // Only the test translates the host's local map into the simulator frame.
    auto model = scan.splats();
    for (auto& g : model) g.center += roomPad;
    int floor = 0, lids = 0;
    for (const auto& g : model) {
        assert(std::isfinite(length(g.center)) && length(g.normal) == 1);
        if (g.normal.z != 1) continue;
        if (std::abs(g.center.z) < 0.05) ++floor;
        for (std::size_t i = Room::firstBox; i < scene.world.obstacles.size(); ++i) {
            const auto& box = scene.world.obstacles[i];
            const auto d = g.center-box.center;
            if (std::abs(d.x) < box.half.x && std::abs(d.y) < box.half.y &&
                std::abs(d.z-box.half.z) < 0.05) ++lids;
        }
    }
    assert(floor > 1000 && lids > 1000);
    return {scan.discovery().total(),baseline,measureCompleteness(scene.world.obstacles,model)};
}

// Lose guidance at the far corner, before the first search pass ends.
// The local pilot must cross the entire room before descending.
static void lostLink(Scenario preset) {
    preset.room->guided = true;
    Scene scene(&preset);
    const int lost = orbitEnd + 3*legTicks;
    while (scene.ticks < scene.endTick()) {
        std::optional<ScanHint> hint;
        if (scene.ticks >= orbitEnd && scene.ticks < lost) {
            const auto action = scene.ticks == orbitEnd ? ScanAction::extend : ScanAction::survey;
            hint = ScanHint{scene.ticks-1,{surveyMax,sim::pi},action};
        }
        scene.step(hint);
        const auto p = scene.drone().position-roomPad;
        if (scene.ticks == lost) assert(length(p-surveyMax) < 0.1);
        if (scene.ticks > lost && scene.ticks < lost+returnTicks) assert(p.z > 1.8);
        if (scene.ticks >= lost+returnTicks) assert(std::hypot(p.x,p.y) < 0.1);
    }
    assert(scene.returning() && !scene.landingCommand());
    assert(scene.ticks == lost + returnTicks + Scene::duration*Scene::hz - orbitEnd);
    assert(length(scene.drone().position-roomStart) < 0.05);
}

int main() {
    const auto* room = findScenario("room");
    assert(room && room->room && !room->hasFault());
    Scenario preset = *room;
    preset.room->seed = 17;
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
