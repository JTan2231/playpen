#include "ground_truth.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace demo;
using sim::Vec3;

// A 2 x 1 x 1 m interior with one 50 x 25 x 40 cm carton.
constexpr double t = wallThickness;
static const IndoorLayout indoor{
    {{{0,0,0.5},{1+t,0.5+t,0.5},false}},
    {},
    {{2,0,0,-1},{3,0,0,1},{4,0,1,-1},{5,0,1,1}},
    6
};
static const std::vector<sim::Box> room{
    {{0,0,-0.1},{1+t,0.5+t,0.1}}, {{0,0,1.1},{1+t,0.5+t,0.1}},
    {{-1-t/2,0,0.5},{t/2,0.5+t,0.5}}, {{1+t/2,0,0.5},{t/2,0.5+t,0.5}},
    {{0,-0.5-t/2,0.5},{1+t,t/2,0.5}}, {{0,0.5+t/2,0.5},{1+t,t/2,0.5}},
    {{0,0,0.2},{0.25,0.125,0.2}}
};

static bool near(double a, double b) { return std::abs(a-b) < 1e-10; }

static Gaussian splat(Vec3 center, Vec3 normal = {0,0,1}, double opacity = 1) {
    return {center,normal,0.035,0xffffff,opacity};
}

static void areas() {
    const auto empty = measureCompleteness(indoor,room,{});
    assert(empty.total().fraction() == 0 && empty.precision == 0);
    assert(near(empty.floor.area,2-0.125));
    assert(near(empty.walls.area,6) && near(empty.ceiling.area,2));
    assert(near(empty.cartons.area,0.125+0.6));
    assert(near(empty.total().area,10.6));

    // Densely cover just the two horizontal, upward-facing surfaces.
    std::vector<Gaussian> splats;
    for (int y = -20; y <= 20; ++y)
        for (int x = -40; x <= 40; ++x)
            splats.push_back(splat({x/40.,y/40.,std::abs(x) <= 10 && std::abs(y) <= 5 ? 0.4 : 0}));
    const auto top = measureCompleteness(indoor,room,splats);
    assert(top.floor.fraction() == 1 && near(top.cartons.covered,0.125));
    assert(top.walls.covered == 0 && top.ceiling.covered == 0);
    assert(near(top.total().fraction(),2/10.6) && top.precision == 1);
}

static void matches() {
    std::vector<Gaussian> splats{
        splat({-1,0,0.5},{1,0,0}), splat({0,0,1},{0,0,-1}),
        splat({0,-0.125,0.2},{0,-1,0}), splat({0.5,0,0})
    };
    const auto good = measureCompleteness(indoor,room,splats);
    assert(good.precision == 1 && good.walls.covered > 0 && good.ceiling.covered > 0);
    assert(good.cartons.covered > 0 && good.floor.covered > 0);
    splats.push_back(splats.back());                 // Duplicate.
    splats.push_back(splat({0,0,0}));                // Floor under carton.
    splats.push_back(splat({0,0,0},{0,0,-1}));       // Carton underside.
    splats.push_back(splat({1,0,0.5},{1,0,0}));      // Reversed wall.
    splats.push_back(splat({0,0,0.4},{0,0,1},0));    // Transparent lid.
    splats.push_back(splat({0.75,0,0.051}));         // Too far above floor.
    const auto noisy = measureCompleteness(indoor,room,splats);
    assert(noisy.total().covered == good.total().covered);
    assert(near(noisy.precision,0.5));
}

static void distance() {
    // The small lid has a single sample. A 5 cm offset qualifies,
    // but a 3 cm offset on each of three axes is outside the sphere.
    auto layout = room;
    layout.push_back({{0.5,0.25,0.125},{0.015,0.015,0.125}});
    const auto result = measureCompleteness(indoor,layout,{
        splat({0.5,0.25,0.30}), splat({0.53,0.28,0.28})
    });
    assert(near(result.cartons.covered,0.03*0.03));
    assert(result.precision == 0.5);
}

static void doorway() {
    // A 50 x 75 cm opening connects two interiors of different heights.
    IndoorLayout joined;
    joined.doors.push_back({0,1,0,1,0.5,0.75});
    std::vector<sim::Box> boxes{
        {{-1-t,0,-0.1},{1+t,0.5+t,0.1}}, {{1+t,0,-0.1},{1+t,0.5+t,0.1}},
        {{-1-t,0,1.1},{1+t,0.5+t,0.1}}, {{1+t,0,1.35},{1+t,0.5+t,0.1}}
    };
    for (int sign : {-1,1}) {
        const double x = sign*(1+t), h = sign < 0 ? 0.5 : 0.625;
        joined.spaces.push_back({{x,0,h},{1+t,0.5+t,h},sign > 0});
        auto wall = [&](int axis, int outward, Vec3 center, Vec3 half) {
            joined.walls.push_back({boxes.size(),joined.spaces.size()-1,axis,outward});
            boxes.push_back({center,half});
        };
        wall(0,sign,{x+sign*(1+t/2),0,h},{t/2,0.5+t,h});
        for (int y : {-1,1}) {
            wall(1,y,{x,y*(0.5+t/2),h},{1+t,t/2,h});
            wall(0,-sign,{sign*t/2,y*(0.375+t/2),h},{t/2,0.125+t/2,h});
        }
        wall(0,-sign,{sign*t/2,0,h+0.375},{t/2,0.25,h-0.375});
    }
    joined.firstBox = boxes.size();
    const std::vector<Gaussian> splats{
        splat({0,0,0}), splat({0,0,0.75},{0,0,-1}), splat({0,0.25,0.5},{0,-1,0}),
        splat({1,0,1.25},{0,0,-1}), splat({-t,0,0.5},{-1,0,0}) // No wall across the opening.
    };
    const auto both = measureCompleteness(joined,boxes,splats);
    assert(near(both.floor.area,4+t) && near(both.ceiling.area,4+t));
    assert(near(both.walls.area,6*2.25-2*0.5*0.75+4*t*0.75));
    assert(near(both.precision,0.8));
    const auto first = measureCompleteness(joined,boxes,splats,1);
    assert(near(first.walls.area,6-0.5*0.75+2*t*0.75));
    assert(first.precision == both.precision);
}

int main() {
    areas();
    matches();
    distance();
    doorway();
    std::puts("Room surface completeness tests passed");
}
