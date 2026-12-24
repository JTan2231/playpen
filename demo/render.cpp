#include "render.hpp"
#include "hud.hpp"

namespace demo {

using namespace sim;
using namespace robots;
namespace {

constexpr Color orange = 0xff7826, teal = 0x08dfcd, rubber = 0x222733, steel = 0x535e6b;
constexpr Color white = 0xf8fbff, fault = 0xff5250;
const Quat sideways = Quat::axisAngle({1,0,0}, pi/2);

Color paint(double x, double y) {
    const double ax = std::abs(x), ay = std::abs(y);
    const double dx = std::max(0.0, ax - straight/2);
    const double lane = std::sqrt(dx*dx + y*y) - bend;
    const double offset = std::abs(lane);
    Color c = offset < 0.77 ? 0x91a3b1 : 0xc3cfd5;
    if (std::abs(offset - 0.69) < 0.018) c = 0xf3f6f6;
    if (offset < 0.020) {
        const double arc = dx ? straight/2 + bend*std::atan2(dx,ay) : ax;
        if (std::cos(arc * (36 * 2*pi/lap)) > 0.05) c = 0xe2eaee;
    }
    if (offset > 0.77 && (std::abs(x - std::round(x)) < 0.008 ||
                          std::abs(y - std::round(y)) < 0.008)) c = 0xaebec7;

    const double px = std::abs(x - pad.x), py = std::abs(y - pad.y);
    const double r2 = px*px + py*py;
    if (r2 < 0.72*0.72) {
        c = 0x425866;
        if ((r2 < 0.62*0.62 && r2 > 0.58*0.58) ||
            (py < 0.26 && px < 0.22 && (px > 0.12 || py < 0.045))) c = white;
        if (r2 > 0.66*0.66 && (px < 0.065 || py < 0.065)) c = teal;
    }
    if (ax > 5.52 || ay > 3.12) c = 0x596a7a;
    if ((ax > 5.55 && ay < 3 && std::abs(y-std::round(y)) < 0.10) ||
        (ay > 3.15 && ax < 5.25 && std::abs(x-std::round(x)) < 0.10)) c = 0xeaf4fa;
    return c;
}

// Paint and shade the static floor once by projecting samples back to Z=0.
void ground(Raster& r, const std::vector<Box>& map) {
    const Box& slab = map.front();
    for (int y = 0; y < height*2; ++y) {
        const double v = (y-originY)/(2*scale*se);
        for (int x = 0; x < pitch; ++x) {
            const double u = (x-width)/(2*scale);
            const Vec3 p{ca*u + sa*v, sa*u - ca*v, 0};
            const double edge = std::max(std::abs(p.x - 0.09) - slab.half.x,
                                         std::abs(p.y + 0.36) - slab.half.y);
            // A little static grain breaks up banding in the dark backdrop.
            unsigned seed = 2654435761u * (x + pitch*y);
            seed ^= seed >> 16;
            Color c = mix(0x24354a, 0x101925, (u*u+v*v)*0.011 + (seed%256-128.0)/2200);
            c = mix(c,0x040810,0.66 - edge*1.4);
            r.samples[y*pitch + x] = {c, -100};
            if (std::abs(p.x) > slab.half.x || std::abs(p.y) > slab.half.y) continue;
            c = paint(p.x, p.y);
            for (std::size_t i = 1; i < map.size(); ++i) {
                const Box& box = map[i];
                const Vec3 q = p - box.center;
                const double d = std::max(std::abs(q.x) - box.half.x, std::abs(q.y) - box.half.y);
                if (d > 0.65) continue;
                const double h = box.half.z;
                const double cast = std::max(std::abs(q.x - 0.44*h) - box.half.x - 0.44*h,
                                             std::abs(q.y - 0.3*h) - box.half.y - 0.3*h);
                c = mix(c,0x243348, (0.25 * std::clamp(0.5-cast*9, 0.0, 1.0))
                          + 0.32 * std::max(0.0, 1-d*6));
            }
            r.samples[y*pitch + x] = {c, float(v*ce)};
        }
    }
    r.box(slab.center - Vec3{0,0,0.001}, slab.half, 0x4e6174);
    r.box({0,0,-0.075}, {slab.half.x+0.002,slab.half.y+0.002,0.014}, 0x253343);
    for (std::size_t i = 1; i < map.size(); ++i) {
        const Box& b = map[i];
        const Vec3 top = b.center + Vec3{0,0,b.half.z};
        r.box(b.center, b.half, 0x8b9cae);
        r.box(top, {b.half.x, b.half.y, 0.012}, 0xe7eff3);
        r.box(top + Vec3{0,0,0.013}, {b.half.x-0.045,b.half.y-0.045,0.002}, 0xc1cfdc);
        for (int dx : {-1,1})
            for (int dy : {-1,1})
                r.cylinder(top+Vec3{dx*(b.half.x-0.09),dy*(b.half.y-0.09),0.016},
                           0.024, 0.003, steel, {}, 1, 8);
        r.box(top - Vec3{0,0,0.10}, {b.half.x+0.003,b.half.y+0.003,0.045}, 0x384656);
        for (double x = -b.half.x + 0.04; x < b.half.x - 0.1; x += 0.17) {
            const Vec3 p = top + Vec3{x,-b.half.y-0.005,-0.145};
            r.quad(project(p), project(p + Vec3{0.085,0,0}), project(p + Vec3{0.14,0,0.09}),
                   project(p + Vec3{0.055,0,0.09}), 0xffc454);
        }
    }
}

void drawRover(Raster& r, const Body& b, const Rover& model, unsigned faults = 0) {
    const Quat q = b.orientation;
    auto part = [&](Vec3 p, Vec3 half, Color c) { r.box(b.localToWorld(p), half, c, q); };
    part({0,0,-0.052}, {0.48,0.24,0.079}, rubber);
    part({0,0,0.044}, {0.45,0.241,0.075}, orange);
    part({-0.02,0,0.132}, {0.265,0.21,0.031}, 0xff9838);
    part({-0.05,0,0.175}, {0.13,0.17,0.014}, rubber);
    for (int s : {-1,1}) {
        part({0,0.245*s,0.11}, {0.40,0.016,0.016}, steel);
        part({0.455,0.155*s,0.048}, {0.015,0.061,0.03}, 0xfffee4);
        part({-0.46,0.155*s,0.05}, {0.015,0.05,0.025}, 0xff351c);
        part({0.338,0.095*s,0.122}, {0.078,0.024,0.004}, white);
    }
    r.cylinder(b.localToWorld({-0.05,0,0.218}),0.105,0.036,steel,q);
    r.cylinder(b.localToWorld({-0.05,0,0.254}),0.083,0.007,white,q);

    for (int i = 0; i < 4; ++i) {
        const bool failed = faults & (1u << i);
        const auto& wheel = model.wheels[i];
        const Vec3 center = b.localToWorld(Rover::mount(i)) - Vec3{0,0,wheel.extension};
        const Quat steer = q * Quat::axisAngle({0,0,1},wheel.steer);
        const Vec3 outside = steer.rotate({0, i%2 ? -1.0 : 1.0, 0});
        r.cylinder(center, Rover::radius-0.008,0.068,rubber,steer*sideways);
        r.cylinder(center+outside*0.07,0.094,0.008,steel,steer*sideways);
        r.cylinder(center+outside*0.08,0.053,0.009,failed ? fault : orange,steer*sideways);
        for (int j = 0; j < 12; ++j) {
            const Quat spin = steer * Quat::axisAngle({0,1,0},wheel.angle + j*pi/6);
            r.box(center+spin.rotate({0,0,0.15}), {0.022,0.069,0.010}, failed ? fault : 0x373f4c, spin);
        }
    }
}

void drawDrone(Raster& r, const Body& b, const Quadcopter& model, unsigned faults = 0) {
    const Quat q = b.orientation;
    for (int sign : {-1,1}) {
        r.box(b.position,{0.35,0.033,0.024},rubber, q * Quat::axisAngle({0,0,1},sign*pi/4));
        r.box(b.localToWorld({0,sign*0.12,-0.077}), {0.15,0.018,0.018}, rubber, q);
    }
    r.box(b.position,{0.188,0.113,0.061},steel,q);
    r.box(b.localToWorld({0,0,0.063}),{0.16,0.098,0.034},teal,q);
    r.box(b.localToWorld({0.176,0,0.032}),{0.03,0.075,0.045},rubber,q);
    r.box(b.localToWorld({0.201,0,0.033}),{0.01,0.036,0.018},white,q);
    r.box(b.localToWorld({0.067,0,0.10}),{0.025,0.098,0.005},white,q);
    for (int i = 0; i < 4; ++i) {
        const bool failed = faults & (1u << i);
        const Vec3 hub = b.localToWorld(Quadcopter::mount(i));
        const Vec3 up = q.rotate({0,0,1});
        const Quat rot = q * Quat::axisAngle({0,0,1}, model.angle[i]);
        r.cylinder(hub - 0.043*up,0.055,0.042,steel,q);
        if (model.speed[i] > 30)
            r.cylinder(hub,Quadcopter::propRadius,0,rubber,q,0.25);
        r.box(hub + 0.009*up,{Quadcopter::propRadius,0.022,0.006},rubber,rot);
        for (double x : {-0.16,0.16})
            r.box(hub + rot.rotate({x,0,0.012}),{0.018,0.022,0.004},failed ? fault : teal,rot);
        r.cylinder(hub+0.019*up,0.033,0.018,failed ? fault : (i < 2 ? white : teal),q);
    }
}

// Reconstruct the receiving surface from depth so the shadow climbs blocks.
void shadow(Raster& r, Vec3 p, bool aerial) {
    const Vec3 screen = project(p);
    const Vec3 foot = project({p.x,p.y,0});
    const int left = std::max(0, int(screen.x)-90), right = std::min(pitch, int(screen.x)+121);
    const int bottom = std::min(2*height, int(foot.y)+91);
    for (int y = std::max(0, int(screen.y)-90); y < bottom; ++y) {
        const double v = (y-originY)/(2*scale);
        for (int x = left; x < right; ++x) {
            Sample& s = r.samples[y*pitch+x];
            const double h = p.z - (s.depth*se - v*ce);
            if (h < 0) continue;
            const double across = (x-screen.x)/(2*scale) - 0.11*h;
            const double along = (y-screen.y)/(2*scale) - ce*h;
            const double d2 = across*across + along*along;
            const double opacity = aerial ? (0.26-1.20*d2)/(0.57+0.40*h) : 0.85-2.3*d2;
            if (opacity > 0) s.rgb = mix(s.rgb,0x0b1825,opacity);
        }
    }
    if (aerial && p.z > 0.36) {
        for (double z = 0.04; z < p.z-0.09; z += 0.13)
            r.cylinder({p.x,p.y,z},0.015,0.025,0x037570,{},1,8);
        r.cylinder({p.x,p.y,0.012},0.085,0,0x037570);
        r.cylinder({p.x,p.y,0.014},0.048,0,teal);
    }
}

} // namespace

Renderer::Renderer(const Scene& scene) : background(width*height), pixels(width*height) {
    ground(raster, scene.world.obstacles);
    raster.resolve(background.data(), 0, 0, width, height);
}

// The camera and scenery never move. Save and restore only the patches
// containing robots and their shadows, even when the patches overlap.
const Color* Renderer::frame(const Scene& scene, const Scene* healthy) {
    struct Patch { int l,t,r,b; };
    auto patch = [](Vec3 p) {
        Vec3 hi = project(p);
        p.z = 0;
        Vec3 lo = project(p);
        return Patch{std::clamp(int(hi.x/2)-64, 0, width),
                     std::clamp(int(std::min(hi.y,lo.y)/2)-64, 0, height),
                     std::clamp(int(lo.x/2)+74, 0, width),
                     std::clamp(int(std::max(hi.y,lo.y)/2)+64, 0, height)};
    };
    // Suppress the reference near coincidence (about one screen pixel).
    const bool ghostCar = healthy && length(healthy->car().position - scene.car().position) > 0.02;
    const bool ghostDrone = healthy && length(healthy->drone().position - scene.drone().position) > 0.02;
    Patch areas[] = {patch(scene.car().position), patch(scene.drone().position),
                     ghostCar ? patch(healthy->car().position) : Patch{},
                     ghostDrone ? patch(healthy->drone().position) : Patch{}};
    auto rows = [&](auto visit) {
        for (auto a : areas)
            for (int y = 2*a.t; y < 2*a.b; ++y)
                visit(raster.samples.data() + y*pitch + 2*a.l, 2*(a.r-a.l));
    };
    pixels = background;
    saved.clear();
    rows([&](Sample* row, int n) { saved.insert(saved.end(),row,row+n); });
    if (ghostCar || ghostDrone) {
        if (ghostCar) drawRover(raster,healthy->car(),healthy->rover);
        if (ghostDrone) drawDrone(raster,healthy->drone(),healthy->quad);
        // Tint only visible reference geometry. Restoring depth prevents double
        // blending on overlaps and keeps the real robots in the foreground.
        auto base = saved.begin();
        rows([&](Sample* row, int n) {
            for (int i = 0; i < n; ++i, ++base) {
                Sample& s = row[i];
                if (s.depth <= base->depth) continue;
                const auto value = std::max(s.rgb >> 16, (s.rgb >> 8) & 255);
                const Color tint = mix(0x12194b, 0xd2e1ff, value/255.0);
                s = {mix(base->rgb, tint, 0.68), base->depth};
            }
        });
    }
    shadow(raster,scene.car().position,false);
    shadow(raster,scene.drone().position,true);
    const auto* p = scene.scenario;
    const unsigned wheels = p && p->active(scene.ticks,p->roverStart) ? p->mask : 0;
    const unsigned rotors = p && p->active(scene.ticks,p->quadStart) ? p->mask : 0;
    drawRover(raster,scene.car(),scene.rover,wheels);
    drawDrone(raster,scene.drone(),scene.quad,rotors);
    for (auto area : areas)
        raster.resolve(pixels.data(), area.l, area.t, area.r, area.b);
    auto src = saved.begin();
    rows([&](Sample* row, int n) {
        std::copy_n(src,n,row);
        src += n;
    });
    telemetry(pixels.data(),scene);
    return pixels.data();
}

} // namespace demo
