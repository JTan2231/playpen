#include "render.hpp"
#include "hud.hpp"
#include "../environments/paint.hpp"
#include "../graphics/viewer.hpp"

namespace demo {

using namespace environments;
using namespace graphics;
using namespace sim;
using robots::Quadcopter;

namespace {

constexpr Color rubber = 0x222733, steel = 0x535e6b;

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

void paintedBox(Raster& r, const Scene& scene, std::size_t i, Color base) {
    const auto& b = scene.world.obstacles[i];
    r.box(b.center,b.half,[&](int axis, Vec3 p) {
        return scene.appearance.obstacleTexture(i,axis,p,b.half,base);
    },b.orientation);
}

// Only visit the projected footprint plus its penumbra. Work in the box's
// local axes so the footprint rotates while the light stays fixed.
void floorShadow(Raster& r, const Box& box) {
    // A leaning part also projects some of its height onto the floor.
    const bool tilted = box.orientation.v.x != 0 || box.orientation.v.y != 0;
    const auto h = tilted ? box.bounds() : box.half;
    const auto turn = tilted ? Quat{} : box.orientation;
    const auto right = turn.inverseRotate({ca,sa,0});
    const auto down = turn.inverseRotate({sa,-ca,0});
    const auto offset = turn.inverseRotate({0.44*h.z,0.3*h.z,0});
    const auto p = r.project({box.center.x,box.center.y,0});
    const double scale = 2*r.scale;
    const double dx = h.x + 2*std::abs(offset.x) + 1./6;
    const double dy = h.y + 2*std::abs(offset.y) + 1./6;
    const double rx = scale*(std::abs(right.x)*dx + std::abs(right.y)*dy);
    const double ry = scale*se*(std::abs(down.x)*dx + std::abs(down.y)*dy);
    const int left = std::max(0,int(p.x-rx)), end = std::min(pitch,int(p.x+rx)+1);
    const int top = std::max(0,int(p.y-ry)), bottom = std::min(2*height,int(p.y+ry)+1);
    for (int y = top; y < bottom; ++y) {
        // Match the depth written by ground(), skipping walls and other surfaces.
        const float floorDepth = float((y-r.originY)/(scale*se)*ce);
        const auto row = down*((y-p.y)/(scale*se));
        for (int x = left; x < end; ++x) {
            auto& s = r.samples[y*pitch+x];
            if (s.depth != floorDepth) continue;
            const Vec3 q = row + right*((x-p.x)/scale);
            const double d = std::max(std::abs(q.x)-h.x,std::abs(q.y)-h.y);
            const double cast = std::max(std::abs(q.x-offset.x)-h.x-std::abs(offset.x),
                                         std::abs(q.y-offset.y)-h.y-std::abs(offset.y));
            s.rgb = mix(s.rgb,0x243348,0.25*std::clamp(0.5-cast*9,0.0,1.0)
                                      + 0.32*std::max(0.0,1-d*6));
        }
    }
}

void drawRoom(Raster& r, const Scene& scene) {
    const auto& indoor = scene.indoor;
    const auto& map = scene.world.obstacles;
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
        } else paintedBox(r,scene,side.obstacle,0x859eb3);
        r.box(p + Vec3{0,0,h.z}, {h.x+0.01,h.y+0.01,0.018}, 0xcddae4);
        if (cut) continue;
        r.box({p.x,p.y,0.10}, {h.x+0.012,h.y+0.012,0.10}, 0x445b70);
        r.box({p.x,p.y,2*h.z-0.20}, {h.x+0.01,h.y+0.01,0.07}, 0x41556d);
    }
    if (const auto& mesh = scene.appearance.obstacleMesh) {
        for (auto i = mesh->first; i < map.size(); ++i) floorShadow(r,map[i]);
        for (const auto& f : mesh->faces)
            r.triangle(r.project(f.a),r.project(f.b),r.project(f.c),f.color);
    }
}

// Paint the static floor once by projecting samples back to Z=0.
void ground(Raster& r, const Scene& scene) {
    const auto& map = scene.world.obstacles;
    const auto& indoor = scene.indoor;
    const std::size_t floors = indoor.spaces.size();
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
            const auto& slab = map[floor];
            c = scene.appearance.obstacleTexture(floor,2,p-slab.center,slab.half,apartmentWood);
            r.samples[y*pitch + x] = {c, float(v*ce)};
        }
    }
    for (std::size_t i = 0; i < floors; ++i) {
        const Box& slab = map[i];
        r.box(slab.center - Vec3{0,0,0.001}, slab.half, 0x4e6174);
        r.box({slab.center.x,slab.center.y,-0.075}, {slab.half.x+0.002,slab.half.y+0.002,0.014}, 0x253343);
    }
    drawRoom(r,scene);
}

// Open guard around the propeller, visible from inside and outside.
void propGuard(Raster& r, Vec3 hub, Quat q) {
    const Vec3 half = q.rotate({0,0,0.0025});
    const Vec3 height = r.project(hub+half)-r.project(hub-half);
    Vec3 a = r.project(hub-half + q.rotate({Quadcopter::guardRadius,0,0}));
    for (int i = 1; i <= 16; ++i) {
        const double angle = i*2*pi/16;
        const Vec3 radial = q.rotate({std::cos(angle),std::sin(angle),0});
        const Vec3 b = r.project(hub-half + Quadcopter::guardRadius*radial);
        r.quad(a,b,b+height,a+height,shade(rubber,radial));
        a = b;
    }
}

void drawDrone(Raster& r, const Body& b, const robots::QuadRobot& quad) {
    const auto& model = quad.outputs;
    const Quat q = b.orientation;
    const Vec3 up = q.rotate({0,0,1});
    for (int sign : {-1,1})
        r.box(b.position-0.009*up,{Quadcopter::wheelbase/2,0.0015,0.005},rubber,
              q * Quat::axisAngle({0,0,1},sign*pi/4));
    r.box(b.position-(Quadcopter::halfHeight-0.003)*up,{0.027,0.005,0.003},0xcce240,q);
    r.box(b.position-0.004*up,{0.013,0.013,0.002},rubber,q*Quat::axisAngle({0,0,1},pi/4));

    // The lens is offset on the 45 x 20 mm board. Follow the sensor's actual pose.
    const auto& lens = quad.sensors.config().lens;
    const Vec3 origin = b.localToWorld(lens.offset);
    const Quat camera = q*lens.rotation;
    r.box(b.localToWorld({0.003,0,0}),{0.004,0.010,0.003},steel,q);
    r.box(origin+camera.rotate({-0.005,0.010,0}),{0.001,0.0225,0.010},rubber,camera);
    r.cylinder(origin+camera.rotate({-0.002,0,0}),0.004,0.002,steel,
               camera*Quat::axisAngle({0,1,0},pi/2));

    for (int i = 0; i < 4; ++i) {
        const Vec3 hub = b.localToWorld(Quadcopter::mount(i));
        propGuard(r,hub,q);
        r.cylinder(hub-0.007*up,0.005,0.006,steel,q);
        if (model.speed[i] > 30)
            r.cylinder(hub,Quadcopter::propRadius,0,white,q,0.25);
        for (int blade = 0; blade < 3; ++blade) {
            const Quat rot = q*Quat::axisAngle({0,0,1},model.angle[i]+blade*2*pi/3);
            constexpr double half = Quadcopter::propRadius/2;
            r.box(hub+rot.rotate({half,0,0}),{half,0.0025,0.0005},white,rot);
        }
        r.cylinder(hub,0.002,0.0015,teal,q);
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

void brackets(Color* image, int left, int top, int right, int bottom, Color ink) {
    for (int sx : {-1,1}) for (int sy : {-1,1}) {
        for (int j = -1; j <= 6; ++j) for (int i = -1; i <= 6; ++i) {
            if (i > 1 && j > 1) continue;
            const int x = (sx < 0 ? left : right) - sx*i;
            const int y = (sy < 0 ? top : bottom) - sy*j;
            if (x < 0 || x >= width || y < 0 || y >= height) continue;
            const bool line = (i == 0 && j >= 0 && j < 6) || (j == 0 && i >= 0 && i < 6);
            image[y*width+x] = line ? ink : 0x142637;
        }
    }
}

// Include even obscured parts so a small or overlapping item stays identifiable.
void highlightFurniture(Color* image, const Raster& r, const Scene& scene, const Furniture& item) {
    Vec3 lo = r.project(scene.world.obstacles[item.first].center), hi = lo;
    for (auto i = item.first; i < item.first+item.count; ++i) {
        const auto& b = scene.world.obstacles[i];
        for (int x : {-1,1}) for (int y : {-1,1}) for (int z : {-1,1}) {
            const auto p = r.project(b.center + b.orientation.rotate({x*b.half.x,y*b.half.y,z*b.half.z}));
            lo.x = std::min(lo.x,p.x);
            lo.y = std::min(lo.y,p.y);
            hi.x = std::max(hi.x,p.x);
            hi.y = std::max(hi.y,p.y);
        }
    }
    brackets(image,int(lo.x/2)-6,int(lo.y/2)-6,int(hi.x/2)+6,int(hi.y/2)+6,0xffb341);
}

// On large floor plans the quad can be just a few pixels across.
void highlightDrone(Color* image, const Raster& r, const Body& drone, Panel panel) {
    const Vec3 p = r.project(drone.position);
    const double ratio = double(panel.w)/overview.w;
    const int x = panel.x + std::lround((p.x/2-overview.x)*ratio);
    const int y = panel.y + std::lround((p.y/2-overview.y)*ratio);
    const int radius = std::max(9,int(Quadcopter::radius*r.scale*ratio)+2);
    if (x <= radius || x >= width-radius-1 || y <= radius || y >= height-radius-1) return;
    brackets(image,x-radius,y-radius,x+radius,y+radius,0x36edd9);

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

// Reconstruct the receiving surface from depth so the shadow falls on furniture.
void shadow(Raster& r, Vec3 p) {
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
            const double opacity = 0.45*(1-d2/(Quadcopter::radius*Quadcopter::radius))/(1+0.70*h);
            if (opacity > 0) s.rgb = mix(s.rgb,0x0b1825,opacity);
        }
    }
    if (p.z > 0.36) {
        for (double z = 0.04; z < p.z-0.09; z += 0.13)
            r.cylinder({p.x,p.y,z},0.015,0.025,0x037570,{},1,8);
        r.cylinder({p.x,p.y,0.012},Quadcopter::radius,0,0x037570);
        r.cylinder({p.x,p.y,0.014},Quadcopter::radius*0.55,0,teal);
    }
}

} // namespace

Renderer::Renderer(const Scene& scene) : background(width*height), pixels(width*height) {
    fitIndoor(raster,scene.indoor);
    ground(raster,scene);
    room.swap(raster.samples);
    refreshFurniture(scene);
}

void Renderer::refreshFurniture(const Scene& scene) {
    raster.samples = room;
    const auto& map = scene.world.obstacles;
    const auto& mesh = scene.appearance.obstacleMesh;
    const auto end = mesh ? std::min(mesh->first,map.size()) : map.size();
    for (auto i = scene.indoor.firstBox; i < end; ++i) floorShadow(raster,map[i]);
    for (auto i = scene.indoor.firstBox; i < end; ++i) paintedBox(raster,scene,i,white);
    raster.resolve(background.data(), 0, 0, width, height);
}

void Renderer::indoorViews(const Scene& scene) {
    const auto panel = expanded ? overview : inset;
    const int tick = scene.network.host().previewTick();
    // The flight keeps its normal frame rate. Refit and rasterize only
    // when the host has fused more data, at most four times per second.
    if (scanPixels.size() != std::size_t(panel.w*panel.h) || tick < scanTick ||
        scene.ticks < refreshTick || (tick != scanTick && scene.ticks-refreshTick >= Scene::hz/4)) {
        const auto model = scene.network.host().preview();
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

// Between edits, save and restore just the patch containing the drone and its shadow.
const Color* Renderer::frame(const Scene& scene, std::optional<std::size_t> selected) {
    const auto& drone = scene.drone();
    const auto p = drone.position;
    const Vec3 hi = raster.project(p), lo = raster.project({p.x,p.y,0});
    const int left = std::clamp(int(hi.x/2)-64, 0, width);
    const int top = std::clamp(int(std::min(hi.y,lo.y)/2)-64, 0, height);
    const int right = std::clamp(int(lo.x/2)+74, 0, width);
    const int bottom = std::clamp(int(std::max(hi.y,lo.y)/2)+64, 0, height);
    auto rows = [&](auto visit) {
        for (int y = 2*top; y < 2*bottom; ++y)
            visit(raster.samples.data() + y*pitch + 2*left, 2*(right-left));
    };
    pixels = background;
    saved.clear();
    rows([&](Sample* row, int n) { saved.insert(saved.end(),row,row+n); });
    shadow(raster,p);
    drawDrone(raster,drone,scene.quad);
    raster.resolve(pixels.data(),left,top,right,bottom);
    auto src = saved.begin();
    rows([&](Sample* row, int n) {
        std::copy_n(src,n,row);
        src += n;
    });

    if (selected) highlightFurniture(pixels.data(),raster,scene,scene.indoor.furniture[*selected]);
    if (!scene.parked()) indoorViews(scene);
    const auto plan = expanded ? inset : overview;
    if (showGrid) drawGrid(pixels.data(),scene.network.host(),plan);
    else highlightDrone(pixels.data(),raster,drone,plan);
    telemetry(pixels.data(),scene,expanded,scanCount,showGrid,showPoints,selected);
    return pixels.data();
}

} // namespace demo
