#include "../demo/render.hpp"
#include "../demo/routes.hpp"
#include <cassert>
#include <cstdio>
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
}

int main() {
    const auto* preset = findScenario("apartment");
    assert(preset && preset->room && !preset->hasFault());
    Scene scene(preset);
    assert(!scene.hasRover() && scene.network && !scene.guided());
    layout(scene);
    appearance(scene);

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
