#include "render.hpp"
#include "hud.hpp"
#include "../environments/paint.hpp"
#include "../graphics/viewer.hpp"

namespace demo {

using namespace environments;
using namespace graphics;
using namespace sim;
using robots::Quadcopter;
using robots::Rover;

namespace {

constexpr Color rubber = 0x222733, steel = 0x535e6b;
constexpr Color fault = 0xff5250;
const Quat sideways = Quat::axisAngle({1,0,0}, pi/2);

// Fit the projected corners of the individual spaces. Using one enclosing
// box would leave a lot of empty space on an L-shaped floor plan.
void fitIndoor(Raster& r, const IndoorLayout& indoor) {
    r.originX = r.originY = 0;
    r.scale = 0.5; // One sample per metre.
    Vec3 lo = r.project(indoor.spaces.front().center), hi = lo;
    for (const auto& space : indoor.spaces) {
        const auto h = space.half;
        for (int x : {-1,1}) for (int y : {-1,1}) for (int z : {-1,1}) {
            const Vec3 p = r.project(space.center + Vec3{x*h.x,y*h.y,z*h.z});
            lo.x = std::min(lo.x,p.x);
            lo.y = std::min(lo.y,p.y);
            hi.x = std::max(hi.x,p.x);
            hi.y = std::max(hi.y,p.y);
        }
    }
    // Leave space for the live scan, onboard camera and telemetry.
    r.scale = std::min((overview.w-8)/(hi.x-lo.x),(overview.h-12)/(hi.y-lo.y));
    r.originX = std::lround(2*overview.x + overview.w - r.scale*(lo.x+hi.x));
    r.originY = std::lround(2*overview.y + overview.h - r.scale*(lo.y+hi.y));
}

// Cut down a back wall if a floor on its far side is close enough
// to be hidden behind it in the overview.
bool hidesFloor(const IndoorLayout& indoor, const Wall& side, const Box& wall) {
    Vec3 offset = (-wall.half.z/eye.z)*eye;
    // The camera looks mostly along Y. Preserve the back of a hallway
    // even when its end casts a small shadow into the room beside it.
    if (side.axis == 1) offset.x = 0;
    const Vec3 half = wall.half + Vec3{std::abs(offset.x),std::abs(offset.y),0};
    for (std::size_t i = 0; i < indoor.spaces.size(); ++i) {
        if (i == side.space) continue;
        const auto& space = indoor.spaces[i];
        const Vec3 d = space.center-wall.center-offset, reach = space.half+half;
        if (std::abs(d.x) < reach.x && std::abs(d.y) < reach.y) return true;
    }
    return false;
}

void drawRoom(Raster& r, const Scene& scene) {
    const auto& indoor = scene.indoor;
    const auto& map = scene.world.obstacles;
    const auto& texture = scene.appearance.obstacleTexture;
    auto paintedBox = [&](std::size_t i, Color base) {
        const Box& b = map[i];
        r.box(b.center,b.half,[&](int axis, Vec3 p) {
            return texture ? texture(i,axis,p,b.half,base) : base;
        },b.orientation);
    };
    // Cut away ceilings and lintels. Keep the silhouette of each divider
    // and leave the floor visible through the openings between spaces.
    for (const auto& side : indoor.walls) {
        const Box& wall = map[side.obstacle];
        Vec3 h = wall.half, p = wall.center;
        if (p.z-h.z > 0.01) continue;
        const bool near = side.sign*eye[side.axis] > 0;
        const bool cut = near || hidesFloor(indoor,side,wall);
        if (cut) {
            p.z = h.z = near ? 0.10 : 0.26;
            r.box(p,h,0x546f88);
        } else paintedBox(side.obstacle,0x859eb3);
        r.box(p + Vec3{0,0,h.z}, {h.x+0.01,h.y+0.01,0.018}, 0xcddae4);
        if (cut) continue;
        r.box({p.x,p.y,0.10}, {h.x+0.012,h.y+0.012,0.10}, 0x445b70);
        r.box({p.x,p.y,2*h.z-0.20}, {h.x+0.01,h.y+0.01,0.07}, 0x41556d);
    }
    const auto& mesh = scene.appearance.obstacleMesh;
    const auto end = mesh ? std::min(mesh->first,map.size()) : map.size();
    for (std::size_t i = indoor.firstBox; i < end; ++i)
        paintedBox(i,scene.appearance.obstacleColors ? scene.appearance.obstacleColors(i)[2] : white);
    if (mesh)
        for (const auto& f : mesh->faces)
            r.triangle(r.project(f.a),r.project(f.b),r.project(f.c),f.color);
}

// Paint and shade the static floor once by projecting samples back to Z=0.
void ground(Raster& r, const Scene& scene) {
    const auto& map = scene.world.obstacles;
    const bool room = !scene.indoor.spaces.empty();
    const auto& indoor = scene.indoor;
    const std::size_t floors = room ? indoor.spaces.size() : !map.empty();
    // Compute the shadow footprints once, including tilted pieces of litter.
    struct Shadow { Vec3 center, half; };
    std::vector<Shadow> shadows;
    for (std::size_t i = room ? indoor.firstBox : 1; i < map.size(); ++i)
        shadows.push_back({map[i].center,map[i].bounds()});
    for (int y = 0; y < height*2; ++y) {
        const double v = (y-r.originY)/(2*r.scale*se);
        for (int x = 0; x < pitch; ++x) {
            const double u = (x-r.originX)/(2*r.scale);
            const Vec3 p{ca*u + sa*v, sa*u - ca*v, 0};
            double edge = 1;
            std::size_t floor = floors;
            for (std::size_t i = 0; i < floors; ++i) {
                const Box& slab = map[i];
                const auto d = p-slab.center;
                edge = std::min(edge,std::max(std::abs(d.x - 0.09) - slab.half.x,
                                              std::abs(d.y + 0.36) - slab.half.y));
                if (std::abs(d.x) <= slab.half.x && std::abs(d.y) <= slab.half.y) {
                    floor = i;
                    break;
                }
            }
            // A little static grain breaks up banding in the dark backdrop.
            unsigned seed = 2654435761u * (x + pitch*y);
            seed ^= seed >> 16;
            Color c = mix(0x24354a, 0x101925, (u*u+v*v)*0.011 + (seed%256-128.0)/2200);
            c = mix(c,0x040810,0.66 - edge*1.4);
            r.samples[y*pitch + x] = {c, -100};
            if (floor == floors) continue;
            if (room && scene.appearance.obstacleTexture) {
                const auto& slab = map[floor];
                c = scene.appearance.obstacleTexture(floor,2,p-slab.center,slab.half,roomFloor);
            } else if (scene.appearance.floorPaint) c = scene.appearance.floorPaint(p.x,p.y);
            else c = 0xc1cfdc;
            for (const auto& box : shadows) {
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
    for (std::size_t i = 0; i < floors; ++i) {
        const Box& slab = map[i];
        r.box(slab.center - Vec3{0,0,0.001}, slab.half, 0x4e6174);
        r.box({slab.center.x,slab.center.y,-0.075}, {slab.half.x+0.002,slab.half.y+0.002,0.014}, 0x253343);
    }
    if (room) return drawRoom(r,scene);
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
            r.quad(r.project(p), r.project(p + Vec3{0.085,0,0}), r.project(p + Vec3{0.14,0,0.09}),
                   r.project(p + Vec3{0.055,0,0.09}), 0xffc454);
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

// Top-down view of the host's local grid. The corrected pose, cell colors
// and destination all come from the host, independent of the scene geometry.
void drawGrid(Color* image, const robots::ScanNode& host, Panel panel) {
    const auto pose = host.estimate();
    constexpr double cell = robots::Navigation::resolution;
    const int size = panel.w/112;
    const int cx = panel.w/2, cy = panel.h/2;
    const int gx = std::lround(pose.position.x/cell), gy = std::lround(pose.position.y/cell);
    for (int y = -cy/size-1; y <= cy/size+1; ++y) {
        for (int x = -cx/size-1; x <= cx/size+1; ++x) {
            const int left = cx+x*size-size/2, top = cy+y*size-size/2;
            const Vec3 p{(gx+x)*cell,(gy-y)*cell,robots::surveyAltitude};
            const Color c = gridColor(host.occupancy(p));
            for (int v = std::max(0,top); v < std::min(panel.h,top+size); ++v) {
                Color* row = image+(panel.y+v)*width+panel.x;
                for (int u = std::max(0,left); u < std::min(panel.w,left+size); ++u) {
                    // A subtle metre grid keeps distance visible in unknown space.
                    const bool line = (u == left && (gx+x)%8 == 0) || (v == top && (gy-y)%8 == 0);
                    row[u] = line ? mix(c,white,0.12) : c;
                }
            }
        }
    }

    // Mark the current survey destination and the vehicle's heading.
    const auto goal = host.route().to.position;
    const int tx = cx+std::lround((goal.x/cell-gx)*size);
    const int ty = cy-std::lround((goal.y/cell-gy)*size);
    for (int j = -7; j <= 7; ++j) for (int i = -7; i <= 7; ++i) {
        if (tx+i < 0 || tx+i >= panel.w || ty+j < 0 || ty+j >= panel.h) continue;
        if (std::abs(i*i+j*j-30) < 12) image[(panel.y+ty+j)*width+panel.x+tx+i] = 0xffdd86;
    }
    const Vec3 nose = pose.orientation.rotate({1,0,0});
    const int radius = size+5;
    for (int j = -radius; j <= radius; ++j) for (int i = -radius; i <= radius; ++i) {
        const double along = i*nose.x-j*nose.y, across = std::abs(i*nose.y+j*nose.x);
        const double edge = std::max(-0.6*radius-along,0.5*(along-radius)+across);
        if (edge <= 1) image[(panel.y+cy+j)*width+panel.x+cx+i] = edge <= -1 ? white : 0x0e1722;
    }
}

// On large floor plans the quad can be just a few pixels across.
void highlightDrone(Color* image, const Raster& r, const Body& drone, Panel panel) {
    const Vec3 p = r.project(drone.position);
    const double ratio = double(panel.w)/overview.w;
    const int x = panel.x + std::lround((p.x/2-overview.x)*ratio);
    const int y = panel.y + std::lround((p.y/2-overview.y)*ratio);
    const int radius = std::max(9,int(0.54*r.scale*ratio)+2);
    if (x <= radius || x >= width-radius-1 || y <= radius || y >= height-radius-1) return;
    for (int sx : {-1,1}) for (int sy : {-1,1}) {
        for (int j = -1; j <= 6; ++j) for (int i = -1; i <= 6; ++i) {
            if (i > 1 && j > 1) continue;
            const bool line = (i == 0 && j >= 0 && j < 6) || (j == 0 && i >= 0 && i < 6);
            image[(y+sy*(radius-j))*width + x+sx*(radius-i)] = line ? 0x36edd9 : 0x142637;
        }
    }

    // Project the nose onto the floor plan so a turn in place is visible
    // even when the plan is in the small inset.
    Vec3 nose = drone.orientation.rotate({1,0,0});
    nose.z = 0;
    const auto d = r.project(drone.position+nose)-p;
    const auto dir = normalized(Vec3{d.x,d.y,0});
    const int cx = x + std::lround((radius+6)*dir.x);
    const int cy = y + std::lround((radius+6)*dir.y);
    if (cx < panel.x+7 || cx >= panel.x+panel.w-7 || cy < panel.y+7 || cy >= panel.y+panel.h-7) return;
    for (int j = -7; j <= 7; ++j) for (int i = -7; i <= 7; ++i) {
        const double along = i*dir.x+j*dir.y, across = std::abs(i*dir.y-j*dir.x);
        const double edge = std::max(-3-along,0.5*along+across-2.5);
        if (edge < 1) image[(cy+j)*width+cx+i] = edge < 0 ? 0x36edd9 : 0x142637;
    }
}

// Reconstruct the receiving surface from depth so the shadow climbs blocks.
void shadow(Raster& r, Vec3 p, bool aerial) {
    const Vec3 screen = r.project(p);
    const Vec3 foot = r.project({p.x,p.y,0});
    const int left = std::max(0, int(screen.x)-90), right = std::min(pitch, int(screen.x)+121);
    const int bottom = std::min(2*height, int(foot.y)+91);
    for (int y = std::max(0, int(screen.y)-90); y < bottom; ++y) {
        const double v = (y-r.originY)/(2*r.scale);
        for (int x = left; x < right; ++x) {
            Sample& s = r.samples[y*pitch+x];
            const double h = p.z - (s.depth*se - v*ce);
            if (h < 0) continue;
            const double across = (x-screen.x)/(2*r.scale) - 0.11*h;
            const double along = (y-screen.y)/(2*r.scale) - ce*h;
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
    if (!scene.indoor.spaces.empty()) fitIndoor(raster,scene.indoor);
    ground(raster,scene);
    raster.resolve(background.data(), 0, 0, width, height);
}

void Renderer::indoorViews(const Scene& scene) {
    const auto panel = expanded ? overview : inset;
    const int tick = scene.network ? scene.network->host().previewTick() : -1;
    // The flight keeps its normal frame rate. Refit and rasterize only
    // when the host has fused more data, at most four times per second.
    if (scanPixels.size() != std::size_t(panel.w*panel.h) || tick < scanTick ||
        scene.ticks < refreshTick || (tick != scanTick && scene.ticks-refreshTick >= Scene::hz/4)) {
        const auto model = tick < 0 ? std::vector<Gaussian>{} : scene.network->host().preview();
        SplatViewer::preview(scanPixels,panel.w,panel.h,model,showPoints);
        scanCount = model.size();
        scanTick = tick;
        refreshTick = scene.ticks;
    }
    if (expanded) {
        // Copy the flight view into the inset before covering it with the scan.
        for (int y = 0; y < inset.h; ++y) {
            const int v = overview.y + (2*y+1)*overview.h/(2*inset.h)-1;
            for (int x = 0; x < inset.w; ++x) {
                const int u = overview.x + (2*x+1)*overview.w/(2*inset.w)-1;
                const Color* p = pixels.data()+v*width+u;
                pixels[(inset.y+y)*width+inset.x+x] = average(p[0],p[1],p[width],p[width+1]);
            }
        }
    }
    for (int y = 0; y < panel.h; ++y)
        std::copy_n(scanPixels.data()+y*panel.w,panel.w,pixels.data()+(panel.y+y)*width+panel.x);
}

// The camera and scenery never move. Save and restore only the patches
// containing robots and their shadows, even when the patches overlap.
const Color* Renderer::frame(const Scene& scene, const Scene* healthy) {
    struct Patch { int l,t,r,b; };
    auto patch = [&](Vec3 p) {
        Vec3 hi = raster.project(p);
        p.z = 0;
        Vec3 lo = raster.project(p);
        return Patch{std::clamp(int(hi.x/2)-64, 0, width),
                     std::clamp(int(std::min(hi.y,lo.y)/2)-64, 0, height),
                     std::clamp(int(lo.x/2)+74, 0, width),
                     std::clamp(int(std::max(hi.y,lo.y)/2)+64, 0, height)};
    };
    // Suppress the reference near coincidence (about one screen pixel).
    const bool ghostCar = scene.hasRover() && healthy && healthy->hasRover() &&
                          length(healthy->car().position - scene.car().position) > 0.02;
    const bool ghostDrone = healthy && length(healthy->drone().position - scene.drone().position) > 0.02;
    Patch areas[] = {scene.hasRover() ? patch(scene.car().position) : Patch{}, patch(scene.drone().position),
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
        if (ghostCar) drawRover(raster,healthy->car(),healthy->rover->outputs);
        if (ghostDrone) drawDrone(raster,healthy->drone(),healthy->quad.outputs);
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
    if (scene.hasRover()) shadow(raster,scene.car().position,false);
    shadow(raster,scene.drone().position,true);
    const auto& p = scene.scenario;
    const unsigned wheels = p && p->active(scene.ticks,p->roverStart) ? p->mask : 0;
    const unsigned rotors = p && p->active(scene.ticks,p->quadStart) ? p->mask : 0;
    if (scene.hasRover()) drawRover(raster,scene.car(),scene.rover->outputs,wheels);
    drawDrone(raster,scene.drone(),scene.quad.outputs,rotors);
    for (auto area : areas)
        raster.resolve(pixels.data(), area.l, area.t, area.r, area.b);
    auto src = saved.begin();
    rows([&](Sample* row, int n) {
        std::copy_n(src,n,row);
        src += n;
    });
    if (scene.scenario && scene.scenario->room) indoorViews(scene);
    if (showGrid && scene.guided())
        drawGrid(pixels.data(),scene.network->host(),expanded ? inset : overview);
    else if (!scene.hasRover())
        highlightDrone(pixels.data(),raster,scene.drone(),expanded ? inset : overview);
    telemetry(pixels.data(),scene,expanded,scanCount,showGrid && scene.guided(),showPoints);
    return pixels.data();
}

} // namespace demo
