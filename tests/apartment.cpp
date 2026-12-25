#include "../demo/render.hpp"
#include "../demo/routes.hpp"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <set>
#include <string_view>

using namespace demo;
using sim::Box;
using sim::Vec3;

static bool intersects(const Box& a, const Box& b) {
    const auto d = a.center-b.center, h = a.half+b.half;
    for (int i = 0; i < 3; ++i)
        if (std::abs(d[i]) >= h[i]-1e-9) return false;
    return true;
}

static void layout(const Scene& scene) {
    const auto& plan = scene.indoor;
    const auto& rooms = plan.spaces;
    const auto& boxes = scene.world.obstacles;
    assert(rooms.size() == 5 && plan.hallCount() == 1 && rooms[1].hall);
    assert(plan.doors.size() == 4);
    assert(rooms[0].center.x < rooms[1].center.x && rooms[1].center.x < rooms[2].center.x);
    assert(rooms[0].center.y == rooms[2].center.y && length(rooms[0].half-rooms[2].half) < 1e-9);
    assert(rooms[0].center.y < rooms[3].center.y && rooms[3].center.y < rooms[4].center.y);
    assert(rooms[4].center.y-rooms[4].half.y == rooms[1].center.y+rooms[1].half.y);

    // Check both halves of the shared walls. The hall's left side has
    // two openings with a solid partition between them.
    auto solid = [&](Vec3 p) {
        return std::any_of(boxes.begin(),boxes.end(),[&](const Box& box) { return intersects(box,{p,{}}); });
    };
    for (double d : {-wallThickness/2,wallThickness/2}) {
        const double x = rooms[1].half.x+d;
        assert(!solid({-x,0,1}) && !solid({x,0,1}));
        assert(solid({-x,2.5,1}) && solid({x,2.5,1}));
        assert(!solid({-x,5,1}) && solid({-x,5,2.6}));
        assert(!solid({0,7+d,1}) && solid({0,7+d,2.6}));
    }
    assert(solid({rooms[1].half.x-wallThickness/2,5,1}));

    // The guided orbit and launch column stay clear even at full rotor width.
    using namespace robots;
    const Box orbit{roomPad+(surveyMin+surveyMax)/2,(surveyMax-surveyMin)/2+Vec3{0.52,0.52,0.18}};
    // The host can turn while crossing back from the kitchen just
    // outside the orbit. Check the diagonal of the yawed chassis too.
    const double radius = length(scene.drone().half);
    const Box approach{{rooms[1].half.x,1.41,roomHeight},{radius,radius,0.18}};
    for (const auto& box : boxes) {
        assert(!intersects(box,orbit));
        assert(!intersects(box,approach));
        assert(!intersects(box,{roomPad+Vec3{0,0,1.1},{1,1,1.1}}));
    }
    for (std::size_t i = plan.firstBox; i < boxes.size(); ++i) {
        const auto& box = boxes[i];
        for (std::size_t j = rooms.size(); j < i; ++j) assert(!intersects(box,boxes[j]));
        assert(!intersects(box,{rooms[1].center,rooms[1].half}));
    }

    // Furniture is solid geometry at seat, tabletop and keyboard heights.
    assert(solid({-5.2,2.2,0.4}) && solid({-5.2,1.29,0.4}));
    assert(solid({-2.55,2.44,0.72}) && solid({-2.55,1.58,0.48}));
    assert(solid({-2.55,2.24,0.78}) && solid({-2.9,-1.44,0.83}));
    assert(solid({-4.55,3.4,0.43}) && solid({-3.75,3.4,0.43})); // Both bench cushions
    assert(solid({-2.58,3.53,0.43}) && solid({-2.58,3.26,0.92})); // Chair seat and back
}

static void appearance(const Scene& scene) {
    Renderer renderer(scene);
    const auto* pixels = renderer.frame(scene);
    assert(std::count(pixels,pixels+width*height,apartmentRunner) > 1000);

    // The camera sees the same hallway runner and both sets of keys.
    auto world = scene.world;
    const robots::Camera down({{},sim::Quat::axisAngle({0,1,0},sim::pi/2)},scene.appearance);
    auto view = [&](Vec3 p) {
        world.bodies.front().position = p;
        return down({world,0,0,Scene::dt});
    };
    assert(view({0,5,2}).pixel(320,240) == apartmentRunner);
    for (auto p : {Vec3{-2.55,2.24,1.15},Vec3{-2.9,-1.44,1.6}}) {
        const auto image = view(p);
        int changes = 0;
        // World X runs down the image with this camera mount.
        for (int y = 1; y < image.height; ++y)
            changes += image.pixel(320,y) != image.pixel(320,y-1);
        assert(changes > 20);
    }

    // Look at each decoration from two metres away. Its colors must not
    // identify the partition as a surface the drone can fly over.
    const auto surfaces = apartmentSurfaces();
    auto wallArt = [&](Vec3 p, int sign) {
        world.bodies.front().position = p;
        const robots::Camera camera({{},sim::Quat::axisAngle({0,0,1},sign*sim::pi/2)},scene.appearance);
        const auto image = camera({world,0,0,Scene::dt});
        std::set<Color> colors;
        for (int y = 192; y < 288; ++y)
            for (int x = 272; x < 368; ++x) colors.insert(image.pixel(x,y));
        assert(colors.size() >= 3); // More than the two-tone wallpaper.
        for (Color c : colors) {
            assert(std::find(surfaces.floor.begin(),surfaces.floor.end(),c) == surfaces.floor.end());
            assert(std::find(surfaces.low.begin(),surfaces.low.end(),c) == surfaces.low.end());
        }
    };
    wallArt({-3.39,0.88,1.78},1);  // Calendar, left of monitor
    wallArt({-1.84,0.88,1.94},1);  // Poster, right of monitor
    wallArt({-4.15,5.12,1.94},-1); // Poster above the bench
}

static void trashLevels(const Scene& clean) {
    const auto first = clean.world.obstacles.size();
    assert(apartmentMap({0,0,0,0}).obstacles.size() == first);
    auto preset = *clean.scenario;
    preset.room->trash = {100,100,100,100};
    const Scene full(setupFor(&preset,true));
    layout(full);
    const auto& boxes = full.world.obstacles;
    assert(boxes.size() > first);

    // Each room contributes the same clutter whether alone or combined.
    std::size_t total = first;
    const double maxHeight = apartmentSurfaces().maxHeight;
    auto same = [](const Box& a, const Box& b) {
        return length(a.center-b.center) < 1e-9 && length(a.half-b.half) < 1e-9;
    };
    auto check = [&](unsigned ApartmentTrash::*level, std::size_t index) {
        const auto& room = clean.indoor.spaces[index];
        ApartmentTrash trash{};
        trash.*level = 50;
        const auto half = apartmentMap(trash).obstacles;
        trash.*level = 100;
        const auto alone = apartmentMap(trash).obstacles;
        assert(first < half.size() && half.size() < alone.size());
        assert(std::equal(half.begin()+first,half.end(),alone.begin()+first,same));
        total += alone.size()-first;
        for (std::size_t i = first; i < alone.size(); ++i) {
            const auto& box = alone[i];
            assert(box.center.z+box.half.z <= maxHeight+1e-9);
            for (int axis = 0; axis < 3; ++axis) {
                assert(box.half[axis] > 0);
                assert(std::abs(box.center[axis]-room.center[axis])+box.half[axis] <= room.half[axis]+1e-9);
            }
            assert(std::any_of(boxes.begin()+first,boxes.end(),[&](const Box& b) { return same(box,b); }));
        }
    };
    check(&ApartmentTrash::livingRoom,0);
    check(&ApartmentTrash::kitchen,2);
    check(&ApartmentTrash::bedroom,3);
    check(&ApartmentTrash::bathroom,4);
    assert(total == boxes.size());

    auto clutter = [&](Vec3 center, Vec3 half) {
        return std::any_of(boxes.begin()+first,boxes.end(),[&](const Box& box) {
            return intersects(box,{center,half});
        });
    };
    assert(clutter({-2.55,2.1,0.5},{1.1,0.7,0.5})); // Desk
    assert(clutter({-5.2,2.2,0.48},{1.15,0.34,0.01})); // Couch seats
    assert(clutter({-5.2,1.29,0.3},{1.3,0.55,0.3})); // Coffee table
    assert(clutter({3.85,2.46,0.94},{2.06,0.39,0.01})); // Kitchen counter
    assert(clutter({4.34,-0.66,1.01},{1.16,0.57,0.01})); // Island
    assert(clutter({-3.625,5,0.01},{2.375,2,0.01})); // Bedroom floor
    assert(clutter({1.56,9.16,0.94},{0.425,0.37,0.01})); // Vanity
}

int main() {
    const auto* preset = findScenario("apartment");
    assert(preset && preset->room && !preset->hasFault());
    Scene scene(preset);
    assert(!scene.hasRover() && scene.network && !scene.guided());
    layout(scene);
    appearance(scene);
    trashLevels(scene);

    std::vector<std::string_view> visits;
    while (scene.ticks < scene.endTick()) {
        const auto& body = scene.drone();
        const auto up = body.orientation.rotate({0,0,1});
        // Include the corners of the collision body at every yaw angle.
        const double radius = length(body.half);
        const double height = robots::Quadcopter::halfHeight + radius*std::hypot(up.x,up.y);
        const Box sweep{body.position,{radius,radius,height}};
        for (std::size_t i = scene.indoor.spaces.size(); i < scene.world.obstacles.size(); ++i)
            assert(!intersects(scene.world.obstacles[i],sweep));
        const auto name = scene.indoor.spaces[scene.currentSpace].name;
        if (visits.empty() || visits.back() != name) visits.emplace_back(name);
        scene.step();
    }
    const std::vector<std::string_view> expected{"LIVING ROOM","HALLWAY","KITCHEN","HALLWAY",
                                                "BEDROOM","HALLWAY","BATHROOM","HALLWAY","LIVING ROOM"};
    assert(visits == expected && scene.spacesVisited() == 5);
    assert(length(scene.drone().position-roomStart) < 0.05 && length(scene.drone().velocity) < 0.01);
    assert(scene.network->host().discovery().total() > 0);
    std::puts("Apartment layout and tour tests passed");
}
