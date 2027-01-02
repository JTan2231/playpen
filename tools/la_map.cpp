#include "../environments/city.hpp"
#include "../graphics/raster.hpp"
#include "../graphics/window.hpp"
#include <array>
#include <cstdio>
#include <cstring>
#include <optional>
#include <string_view>
#include <thread>
#include <unordered_set>

namespace {

using environments::City;
using namespace graphics;

constexpr Color colors[] = {
    0xcebfac, 0xbdaea1, 0xb2aba4, 0x948d83, 0x97b97c, 0xb4b380, 0x739470, 0xcb9e74,
    0xa7a59d, 0x77aa6a, 0x318999, 0x4699a9, 0xe2d7bc, 0xbbb8aa, 0xf6edda, 0xffe9b2,
    0xe28447, 0x615a65, 0x9bb3b0
};
constexpr Color ink = 0x16292f, white = 0xfff9e8, gold = 0xffb967, mint = 0x86dac7;

// Rasterize the measured centerlines at 1 m, keeping the vector geometry
// in the City. Build coarser levels once so narrow roads survive zooming out.
struct Ground {
    std::vector<unsigned char> cells;
    std::vector<float> light;
    std::array<std::vector<Color>, 5> levels;
    std::array<Color, 256> palette{};

    explicit Ground(const City& map) : cells(City::width * City::height) {
        for (int y = 0; y < City::height; ++y) {
            auto* row = &cells[y*City::width];
            const auto* src = &map.cover[y/2*(City::width/2)];
            for (int x = 0; x < City::width; x+=2) row[x] = row[x+1] = src[x/2];
        }
        for (const auto& way : map.ways) {
            if (way.bridge) continue;
            for (std::size_t i = 1; i < way.points.size(); ++i)
                stroke(way.points[i-1], way.points[i], way.width*.5, way.surface);
        }
        for (unsigned i = 0; i < palette.size(); ++i) {
            const unsigned id = i & 31;
            if (id > City::channel) continue;
            Color c = colors[id];
            if (i & City::canopy) c = mix(c,0x517e56,id >= City::path ? .32 : .91);
            if (i & City::shadow) c = mix(c,0x303c4b,.35);
            palette[i] = c;
        }
        // Compute continuous hillshade from the original relief, independent
        // of how finely the surface needs to be tessellated on screen.
        light.resize(map.dem.size());
        for (int y = 1; y < City::rows-1; ++y) {
            for (int x = 1; x < City::cols-1; ++x) {
                int i = y*City::cols+x;
                auto p = &map.dem[i];
                Vec3 n = sim::normalized({double(p[-1]-p[1]),double(p[-City::cols]-p[City::cols]),80});
                light[i] = float(.61*(n.y-n.x) + .44*(n.z-1.));
            }
        }
        int w = City::width, h = City::height;
        for (int level = 0; level < int(levels.size()); ++level) {
            auto& next = levels[level];
            next.resize((w/2)*(h/2));
            auto fetch = [&](int i) { return level ? levels[level-1][i] : palette[cells[i]]; };
            for (int y = 0; y < h/2; ++y) {
                for (int x = 0; x < w/2; ++x) {
                    int i = (2*y)*w+2*x;
                    Color c = average(fetch(i),fetch(i+1),fetch(i+w),fetch(i+w+1));
                    next[y*(w/2)+x] = level ? c : illuminate(c,2*x+1,2*y+1);
                }
            }
            w /= 2;
            h /= 2;
        }
    }

    Color illuminate(Color color, double x, double y) const {
        x = std::clamp(x,0.,double(City::width))*.25;
        y = std::clamp(y,0.,double(City::height))*.25;
        int i = std::min(int(x),City::cols-2), j = std::min(int(y),City::rows-2);
        const float* v = &light[j*City::cols+i];
        double a = x-i, b = y-j;
        double sun = (v[0]*(1-a)+v[1]*a)*(1-b) + (v[City::cols]*(1-a)+v[City::cols+1]*a)*b;
        return sun < 0 ? mix(color,0x273447,-sun) : mix(color,0xfff8db,sun);
    }

    void stroke(Vec3 a, Vec3 b, double radius, City::Surface id) {
        const double dx = b.x-a.x, dy = b.y-a.y, r2 = radius*radius;
        const double inv = 1 / std::max(1.e-6,dx*dx+dy*dy);
        const int x0 = std::max(0,int(std::min(a.x,b.x)-radius));
        const int x1 = std::min(City::width-1,int(std::max(a.x,b.x)+radius));
        const int y0 = std::max(0,int(std::min(a.y,b.y)-radius));
        const int y1 = std::min(City::height-1,int(std::max(a.y,b.y)+radius));
        for (int y = y0; y <= y1; ++y) {
            const double v = y+.5-a.y;
            for (int x = x0; x <= x1; ++x) {
                const double u = x+.5-a.x;
                const double t = std::clamp((u*dx+v*dy)*inv,0.,1.);
                const double l = u-dx*t, m = v-dy*t;
                if (l*l + m*m > r2) continue;
                auto& cell = cells[y*City::width+x];
                if (id != City::stream || (cell & 31) != City::channel)
                    cell = (cell & ~31) | id;
            }
        }
    }

    Color sample(double x, double y, int level) const {
        int w = City::width >> level, h = City::height >> level;
        x = std::clamp(x/(1<<level)-.5,0.,double(w-1));
        y = std::clamp(y/(1<<level)-.5,0.,double(h-1));
        int col = std::min(int(x),w-2), row = std::min(int(y),h-2);
        int i = row*w+col;
        auto get = [&](int k) { return level ? levels[level-1][k] : palette[cells[k]]; };
        Color c = mix(mix(get(i),get(i+1),x-col),mix(get(i+w),get(i+w+1),x-col),y-row);
        return level ? c : illuminate(c,x+.5,y+.5);
    }
};

struct View {
    double x, y, scale, bearing, tilt; // tilt measured down from the horizon
};

constexpr View views[] = {
    {8000,9400,.055,0,.53},        // Entire map
    {7360,12300,.55,-.31,.67},     // Glendale
    {6620,8500,.44,-.49,.76},      // Atwater and the river
    {8550,4000,1.55,.57,.74},      // Dodger Stadium
    {8840,2910,.78,-.50,.73},      // Chinatown
    {9100,2030,.85,.26,.62},       // Union Station
    {3080,9050,2.5,-2.98,.62},     // Griffith Observatory
    {7480,1310,.45,.46,.50}        // Downtown
};

struct Frame {
    Raster raster;
    std::vector<Color> pixels = std::vector<Color>(width*height);
    const City& map;
    Ground ground;
    View view = views[0];
    Vec3 target, right, down, eye;
    bool labels = true;
    std::optional<Vec3> anchor;
    int stride = width;

    explicit Frame(const City& city) : map(city), ground(city) {}

    // Orthographic projection. Raster uses two samples along each axis.
    Vec3 project(Vec3 p) const {
        const Vec3 d = p-target;
        return {width + 2*view.scale*dot(d,right), height + 2*view.scale*dot(d,down), dot(d,eye)};
    }

    bool update(const ViewInput& input) {
        if (input.reset) {
            view = views[0];
            anchor.reset();
        }
        if (input.preset && input.preset < int(std::size(views))) view = views[input.preset];
        if (input.toggleMap) labels = !labels;
        if (input.togglePoints) {
            view.tilt = view.tilt == sim::pi/2 ? .67 : sim::pi/2;
            view.bearing = 0;
            if (view.scale <= views[0].scale)
                view = view.tilt == sim::pi/2 ? View{8000,9000,.03,0,sim::pi/2} : views[0];
        }
        view.bearing -= input.orbitX * .006;
        view.tilt = std::clamp(view.tilt + input.orbitY*.006,.24,sim::pi/2);
        view.scale = std::clamp(view.scale * std::pow(1.2,input.zoom),.02,5.);
        const double c = std::cos(view.bearing), s = std::sin(view.bearing);
        right = {c,s,0};
        eye = {s*std::cos(view.tilt),-c*std::cos(view.tilt),std::sin(view.tilt)};
        down = cross(right,eye);
        const Vec3 shift = (input.panX*right + input.panY*Vec3{s,-c,0}/eye.z)/view.scale;
        view.x = std::clamp(view.x-shift.x,0.,double(City::width));
        view.y = std::clamp(view.y-shift.y,0.,double(City::height));
        target = {view.x,view.y,map.elevation(view.x,view.y)};
        if (input.swapViews) {
            if (anchor) anchor.reset();
            else anchor = target;
        }
        return input.redraw || input.reset || input.toggleMap || input.togglePoints || input.preset
            || input.orbitX || input.orbitY || input.panX || input.panY || input.zoom || input.swapViews;
    }

    void landscape() {
        // Coarsen distant relief, keeping the full-resolution projected land
        // cover. The inverse projection samples the same UTM grid at any tilt.
        int step = 4;
        while (step < 64 && step * view.scale < 2.5) step *= 2;
        int level = 0;
        while (level < 5 && (1<<level) * view.scale < .37) ++level;
        const Vec3 dx = right/(2*view.scale), dy = down/(2*view.scale);
        const Vec3 origin = target - width*dx - height*dy;
        // Back-project the viewport over the range of terrain elevations.
        const double half = width/(2*view.scale);
        const double along = (height/(2*view.scale) + 850*std::cos(view.tilt)) / eye.z;
        const double rx = std::abs(right.x)*half + std::abs(right.y)*along;
        const double ry = std::abs(right.y)*half + std::abs(right.x)*along;
        const int x0 = std::max(0,int((view.x-rx)/step)*step);
        const int y0 = std::max(0,int((view.y-ry)/step)*step);
        int x1 = std::min(City::width,int(view.x+rx)+step);
        int y1 = std::min(City::height,int(view.y+ry)+step);
        auto point = [&](int x, int y) -> Vec3 {
            return {double(x),double(y),.1*map.dem[(y/4)*City::cols+x/4]};
        };
        for (int y = y0; y < y1; y += step) {
            int next = std::min(City::height,y+step);
            auto a = point(x0,y), d = point(x0,next);
            for (int x = x0; x < x1; x += step) {
                int end = std::min(City::width,x+step);
                auto b = point(end,y), c = point(end,next);
                const Vec3 A = project(a), B = project(b), C = project(c), D = project(d);
                if (A.x >= -4*step*view.scale && A.x <= pitch + 4*step*view.scale) {
                    auto paint = [&](int u, int v, double z) {
                        const Vec3 p = origin + u*dx + v*dy + z*eye;
                        return ground.sample(p.x,p.y,level);
                    };
                    raster.paintTriangle(A,B,C,paint);
                    raster.paintTriangle(A,C,D,paint);
                    auto skirt = [&](Vec3 p,Vec3 q) {
                        auto r=p, s=q;
                        p.z=q.z=0;
                        raster.quad(project(p),project(q),project(s),project(r),0x867665);
                    };
                    if (!x) skirt(a,d);
                    if (!y) skirt(a,b);
                    if (end==City::width) skirt(b,c);
                    if (next==City::height) skirt(c,d);
                }
                a=b;
                d=c;
            }
        }
    }

    void bridges() {
        for (const auto& way : map.ways) {
            if (!way.bridge) continue;
            auto& points = way.points;
            Vec3 left, rightEdge;
            auto normal = [&](std::size_t i) {
                return normalized(cross({0,0,1},points[i+1]-points[i]));
            };
            auto side = normal(0);
            for (std::size_t i = 0; i < points.size(); ++i) {
                auto next = i+1 < points.size() ? normal(i) : side;
                auto delta = (side + next)*(.5*way.width/std::max(.7,1.+dot(side,next)));
                side = next;
                auto a = project(points[i]+delta), b = project(points[i]-delta);
                if (i) {
                    const auto thickness = project(target+Vec3{0,0,1.2}) - project(target);
                    raster.quad(left,a,a-thickness,left-thickness,0x8f8070);
                    raster.quad(rightEdge,b,b-thickness,rightEdge-thickness,0x8f8070);
                    raster.quad(left,rightEdge,b,a,colors[way.surface]);
                }
                left=a;
                rightEdge=b;
            }
        }
    }

    void architecture() {
        std::vector<Vec3> roof;
        for (const auto& b : map.buildings) {
            const double radius = 2*b.radius*view.scale;
            if (radius < 2.8) continue;
            const Vec3 center = project(b.center);
            if (center.x < -radius || center.x > pitch+radius ||
                center.y < -radius || center.y > 2*height+radius) continue;
            const double tall = std::clamp((b.height-10.)/30.,0.,1.);
            constexpr Color roofs[] = {0xb3aca3,0xd9cdbc,0xebe1cb,0xfffae9,0xd28d65};
            const Color top = mix(roofs[std::min(b.tone,4)],0xe1e9e8,tall*.56);
            const Color wall = mix(0xd2ba9e,0x98b1bc,tall);
            const auto& p = b.corners;
            roof.resize(p.size());
            for (std::size_t i = 0; i < p.size(); ++i)
                roof[i] = project({p[i].x,p[i].y,b.roof});
            for (std::size_t i = 0; i < b.triangles.size(); i+=3) {
                auto t = b.triangles.data()+i;
                raster.triangle(roof[t[0]],roof[t[1]],roof[t[2]],top);
            }
            if (eye.z == 1) continue;
            unsigned first = 0;
            for (auto end : b.ends) {
                for (unsigned i = first; i < end; ++i) {
                    unsigned j = i+1 == end ? first : i+1;
                    const auto d = p[j]-p[i];
                    const Vec3 n{d.y,-d.x,0};
                    if (dot(n,eye) <= 0) continue;
                    const auto unit = normalized(n);
                    const double sun = .2 + .22*(unit.x-unit.y);
                    Color color = sun > 0 ? mix(wall,0x24303e,sun) : mix(wall,white,-sun);
                    raster.quad(project(p[i]),project(p[j]),roof[j],roof[i],color);
                }
                first = end;
            }
        }
        for (auto& f : map.landmarks) {
            const Vec3 n = normalized(cross(f.b-f.a,f.c-f.a));
            if (dot(n,eye) > 0)
                raster.triangle(project(f.a),project(f.b),project(f.c),shade(f.color,n));
        }
    }

    void foliage() {
        if (view.scale < .18) return;
        const Vec3 light = normalized(Vec3{-1,1,1.5});
        Vec3 sun{dot(light,right),dot(light,down),dot(light,eye)};
        for (auto tree : map.trees) {
            Vec3 p{double(tree.x),double(tree.y),0};
            if (std::abs(dot(p-target,right)) > width/(2*view.scale)+10) continue;
            const double h = .1*tree.decimetres, r = std::min(6.,.34*h);
            p.z = map.elevation(p.x,p.y) + h-r;
            const Vec3 center = project(p);
            double radius = 2*view.scale*r;
            if (center.y < -radius || center.y > 2*height+radius) continue;
            if (view.scale > .75) {
                Vec3 base = project(p-Vec3{0,0,h-r});
                Vec3 edge{std::max(.5,.32*view.scale),0,0};
                raster.quad(center-edge,center+edge,base+edge,base-edge,0x735e46);
            }
            const int x0 = std::max(0,int(std::ceil(center.x-radius)));
            const int y0 = std::max(0,int(std::ceil(center.y-radius)));
            const Color leaf = mix(0x59845e,0x95a958,((tree.x*13+tree.y*7)%29)/29.);
            for (int y = y0; y <= center.y+radius && y < 2*height; ++y) {
                double v = (y-center.y)/radius;
                for (int x = x0; x <= center.x+radius && x < pitch; ++x) {
                    double u = (x-center.x)/radius, w = 1-u*u-v*v;
                    if (w <= 0) continue;
                    Vec3 n{u,v,std::sqrt(w)};
                    auto& sample = raster.samples[y*pitch+x];
                    double depth = center.z + r*n.z;
                    if (depth < sample.depth) continue;
                    sample = {mix(leaf,0x1e443a,.35-.44*dot(n,sun)),float(depth)};
                }
            }
        }
    }

    void rect(int x, int y, int w, int h, Color c) {
        for (int i = 0; i < h; ++i) std::fill_n(&pixels[(y+i)*stride+x],w,c);
    }

    void caption(int x, int y, const char* name, Color c, int size = 1) {
        text(pixels.data(),x,y,name,c,size,stride);
    }

    void annotate(bool plan = false) {
        struct Box { int x, y, w, h; };
        std::vector<Box> placed{{0,0,width,37},{0,height-46,width,46},{0,545,200,52},{944,32,80,84}};
        const int factor = plan ? 3 : 1;
        if (plan) placed.clear();
        std::unordered_set<std::string_view> used;
        constexpr double minScale[] = {0,0,.095,.05,.23,.34,.95};
        std::vector<const City::Label*> candidates;
        for (const auto& label : map.labels) {
            int rank = label.rank;
            if (view.scale < minScale[rank] && label.text != "LOS ANGELES RIVER") continue;
            if (rank == 3 && (view.scale < .1 || plan) && label.text.size() > 6) continue;
            Vec3 p = project(label.point);
            if (plan || (p.x >= 0 && p.x < pitch && p.y >= 0 && p.y < 2*height))
                candidates.push_back(&label);
        }
        std::stable_sort(candidates.begin(),candidates.end(),[&](auto a,auto b) {
            if (a->rank != b->rank) return a->rank < b->rank;
            auto u = a->point-target, v = b->point-target;
            return dot(u,u) < dot(v,v);
        });
        for (const auto* candidate : candidates) {
            const auto& label = *candidate;
            if (used.count(label.text)) continue;
            int rank = label.rank;
            Vec3 p = project(label.point);
            int size = factor * (rank == 0 ? 2 : 1);
            if (plan && rank == 1) size = 4;
            int w = int(label.text.size())*6*size, h = 7*size;
            int x = int(p.x/2)+(stride-width)/2-w/2;
            int y = int(p.y/2)+(int(pixels.size()/stride)-height)/2-h/2;
            int margin = plan ? 18 : 10;
            if (x < margin || x+w > stride-margin || y < (plan ? 150 : 40)
                || y+h > int(pixels.size()/stride)-(plan ? 150 : 50)) continue;
            if (!plan && rank >= 5 && raster.samples[int(p.y)*pitch+int(p.x)].depth > p.z+6) continue;
            int gap = rank >= 5 ? 45 : 12*factor;
            bool clear = true;
            for (auto b : placed) {
                if (x+w+gap >= b.x && b.x+b.w+gap >= x &&
                    y+h+gap*.7 >= b.y && b.y+b.h+gap*.7 >= y) {
                    clear = false;
                    break;
                }
            }
            if (!clear) continue;
            used.insert(label.text);
            placed.push_back({x,y,w,h});
            if (!rank || rank == 3) {
                rect(x-5*factor,y-4*factor,w+9*factor,h+8*factor,ink);
                caption(x,y,label.text.c_str(),rank ? gold : white,size);
            } else {
                for (int u=-factor; u<=factor; ++u)
                    for (int v=-factor; v<=factor; ++v) caption(x+u,y+v,label.text.c_str(),white,size);
                caption(x,y,label.text.c_str(),rank == 2 ? 0x075e66 : ink,size);
            }
        }
    }

    void controls() {
        rect(0,0,width,33,ink);
        rect(0,0,5,33,gold);
        caption(16,10,"GLENDALE / CHINATOWN",white,2);
        char metric[96];
        std::snprintf(metric,sizeof metric,"UTM 11N    E %.0f M    N %.0f M    ELEV %.1f M",City::west+view.x,
                      City::south+view.y,target.z);
        caption(536,13,metric,mint);
        caption(886,13,view.tilt == sim::pi/2 ? "PLAN" : "3D",white);
        caption(925,13,"1X RELIEF",gold);
        if (anchor) {
            Vec3 d = target-*anchor, offset = project(*anchor)*.5-Vec3{width/2,height/2,0};
            double span = std::hypot(offset.x,offset.y);
            for (double i = 0; i < span; i+=6) {
                int x = width/2+int(i*offset.x/span), y = height/2+int(i*offset.y/span);
                if (x < 2 || x >= width-2 || y < 36 || y >= 593) break;
                rect(x-2,y-2,4,4,ink);
                rect(x-1,y-1,2,2,gold);
            }
            std::snprintf(metric,sizeof metric,"DIST %.1f M   RISE %+.1f M",std::hypot(d.x,d.y),d.z);
            caption(298,13,metric,gold);
            rect(503,319,19,3,ink);
            rect(511,311,3,19,ink);
            rect(504,320,17,1,gold);
            rect(512,312,1,17,gold);
        }

        // Scale along the horizontal screen axis, true in both axes in plan.
        double distance = 1;
        for (double d : {5,10,20,50,100,200,500,1000,2000,5000})
            if (d*view.scale <= 135) distance=d;
        const int span = int(std::round(distance*view.scale));
        rect(14,561,span+20,27,ink);
        std::snprintf(metric,sizeof metric,distance >= 1000 ? "%.0f KM" : "%.0f M",
                      distance >= 1000 ? distance/1000 : distance);
        caption(24,566,metric,white);
        rect(24,578,span,3,white);
        rect(24,578,span/2,3,gold);
        rect(956,45,54,54,ink);
        const Vec3 north = normalized(Vec3{right.y,down.y,0});
        caption(981+int(19*north.x),69+int(19*north.y),"N",white);
        for (int i = -13; i <= 13; ++i) {
            const int r = (13-std::abs(i))/4;
            rect(983+int(north.x*i)-r,72+int(north.y*i)-r,2*r+1,2*r+1,i<0 ? white : gold);
        }

        rect(0,596,width,44,ink);
        caption(15,605,"1 GLENDALE   2 RIVER   3 STADIUM   4 CHINATOWN   5 UNION STATION   6 OBSERVATORY   7 DOWNTOWN",gold);
        caption(625,605,"M LABELS   P PLAN/3D   G MEASURE   R RESET   Q QUIT",white);
        caption(15,623,"LEFT DRAG ORBIT    RIGHT DRAG PAN    SCROLL ZOOM",white);
        caption(510,623,"LA COUNTY / USGS / NASA WERK / USDA / OPENSTREETMAP.ORG/COPYRIGHT   ODBL",mint);
    }

    const Color* render(bool raw = false) {
        std::fill(raster.samples.begin(),raster.samples.end(),Sample{0x233942,-1e9f});
        landscape();
        bridges();
        architecture();
        foliage();
        raster.resolve(pixels.data(),0,0,width,height);
        if (!raw) {
            if (labels) annotate();
            controls();
        }
        return pixels.data();
    }

    // North-up sheet with exactly 4 m per pixel. Render with the same
    // depth buffer as the window and lay out labels once across all tiles.
    void plan() {
        constexpr int w = City::width/4, h = City::height/4, margin = 128;
        std::vector<Color> sheet(w*(h+2*margin),ink);
        for (int y = 0; y < h; y += height) {
            for (int x = 0; x < w; x += width) {
                int u = std::min(x,w-width), v = std::min(y,h-height);
                view = {4.*(u+width/2),4.*(h-v-height/2),.25,0,sim::pi/2};
                update({});
                render(true);
                for (int j = 0; j < height; ++j)
                    std::copy_n(&pixels[j*width],width,&sheet[(v+j+margin)*w+u]);
            }
        }
        stride = w;
        pixels.swap(sheet);
        view = {City::width/2,City::height/2,.25,0,sim::pi/2};
        update({});
        annotate(true);
        caption(48,39,"GLENDALE / CHINATOWN",white,7);
        caption(1070,52,"LOS ANGELES COUNTY     /     CALIFORNIA",mint,4);
        caption(2680,52,"GRID NORTH UP     UTM 11N     4 M / PIXEL",white,4);
        int bottom = h+margin;
        caption(48,bottom+48,"0",white,4);
        rect(100,bottom+53,250,14,white);
        rect(350,bottom+53,250,14,gold);
        caption(635,bottom+48,"2 KM",white,4);
        caption(956,bottom+48,"16 KM X 18 KM",gold,4);
        caption(2030,bottom+48,"LA COUNTY / USGS / NASA WERK / USDA / OPENSTREETMAP.ORG/COPYRIGHT   ODBL",mint,4);
    }
};

} // namespace

int main(int argc, char** argv) try {
    const bool snapshot = argc >= 2 && std::strcmp(argv[1],"--frame") == 0;
    const bool plan = argc == 2 && std::strcmp(argv[1],"--plan") == 0;
    if ((argc > 1 && !snapshot && !plan) || argc > 3 ||
        (argc == 3 && (std::strlen(argv[2]) != 1 || argv[2][0] < '0' || argv[2][0] > '7'))) {
        std::fprintf(stderr,"Usage: build/la-map [--frame [0-7] | --plan] > map.ppm\n");
        return 1;
    }
    City city("build/la/city.bin");
    Frame frame(city);
    ViewInput input;
    input.preset = argc == 3 ? argv[2][0]-'0' : 0;
    frame.update(input);
    if (snapshot || plan) {
        if (plan) frame.plan();
        else frame.render();
        std::printf("P6\n%d %zu\n255\n",frame.stride,frame.pixels.size()/frame.stride);
        for (auto pixel : frame.pixels) {
            std::putchar((pixel>>16)&255);
            std::putchar((pixel>>8)&255);
            std::putchar(pixel&255);
        }
        return 0;
    }
    Window window;
    if (!window.open(width,height,"Glendale to Chinatown")) {
        std::fprintf(stderr,"No display. Use build/la-map --frame > map.ppm\n");
        return 1;
    }
    window.present(frame.render());
    while (window.poll(input)) {
        if (frame.update(input) && !window.present(frame.render())) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(12));
    }
    return 0;
} catch (const std::exception& error) {
    std::fprintf(stderr,"LA map: %s\n",error.what());
    return 1;
}
