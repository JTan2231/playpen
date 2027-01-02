#include "apartment.hpp"
#include "paint.hpp"
#include <algorithm>
#include <array>
#include <memory>
#include <random>
#include <utility>

namespace environments::apartment {
namespace {

using sim::Vec3;
using sim::Quat;

constexpr double maxClutterHeight = 1.4; // Keep scattered piles below the survey flight path.
constexpr Color ink = 0x253348, cream = 0xfff3db, gold = 0xffb341;

// Exposed horizontal rectangles, in metres. Only level parts can support clutter.
struct Surface {
    Vec3 lo, hi;
    double priority = 0;

    double area() const { return (hi.x-lo.x)*(hi.y-lo.y); }
    Vec3 center() const { return {(lo.x+hi.x)/2,(lo.y+hi.y)/2,hi.z}; }
};

void subtractFootprint(std::vector<Surface>& surfaces, Vec3 center, Vec3 half) {
    const Vec3 lo = center-half, hi = center+half;
    if (lo.z >= maxClutterHeight) return; // Ceilings and lintels.
    std::vector<Surface> exposed;
    for (auto s : surfaces) {
        if (hi.z <= s.hi.z+1e-9 || lo.x >= s.hi.x || hi.x <= s.lo.x ||
            lo.y >= s.hi.y || hi.y <= s.lo.y) {
            exposed.push_back(s);
            continue;
        }
        // Cut along the long edge of the obstruction first, so a sofa
        // or countertop doesn't leave thin strips across the entire floor.
        const int first = half.x > half.y ? 1 : 0;
        for (int axis : {first,1-first}) {
            if (lo[axis] > s.lo[axis]) {
                auto strip = s;
                strip.hi[axis] = s.lo[axis] = lo[axis];
                exposed.push_back(strip);
            }
            if (hi[axis] < s.hi[axis]) {
                auto strip = s;
                strip.lo[axis] = s.hi[axis] = hi[axis];
                exposed.push_back(strip);
            }
        }
    }
    surfaces.swap(exposed);
}

struct Piles {
    std::vector<sim::Box>& boxes;
    const Clutter& clutter;
    robots::ObstacleMesh mesh{};
    std::mt19937 rng{};

    double random(double lo, double hi) { return lo+(hi-lo)*rng()/(rng.max()+1.0); }
    Color pick(const std::vector<Color>& colors) { return colors[rng()%colors.size()]; }

    void face(Vec3 a, Vec3 b, Vec3 c, Color color) {
        mesh.faces.push_back({a,b,c,color});
    }

    using Ring = std::array<Vec3,8>;

    // The first band of a bag joins its eight footprint corners to an
    // arbitrary number of folds. Advance whichever edge ends first.
    template<class Points>
    void band(const Points& a, const Points& b, Color color) {
        std::size_t i = 0, j = 0;
        while (i < a.size() || j < b.size()) {
            const Vec3 u = a[i%a.size()], v = b[j%b.size()];
            if ((i+1)*b.size() <= (j+1)*a.size()) {
                ++i;
                face(u,a[i%a.size()],v,color);
            } else {
                ++j;
                face(v,u,b[j%b.size()],color);
            }
        }
    }

    template<class Points>
    void cap(const Points& ring, Vec3 p, Color color, bool bottom = false) {
        for (std::size_t i = 0; i < ring.size(); ++i) {
            const Vec3 a = ring[i], b = ring[(i+1)%ring.size()];
            if (bottom) face(b,a,p,color);
            else face(a,b,p,color);
        }
    }

    // Dented drink containers with a printed sleeve and a rolled metal rim
    // or a screw cap. Local Z runs along the container.
    void drink(Vec3 p, Quat turn, double r, Color color) {
        const bool bottle = rng()%2;
        const Color metal = 0xc4d1dc, body = bottle ? 0xafd4df : metal;
        Ring ring;
        bool bottom = true;
        auto slice = [&](double z, double radius, Color finish, double dent = 0) {
            Ring next;
            for (int i = 0; i < 8; ++i) {
                const double a = i*sim::pi/4;
                const double d = radius*random(1-dent,1);
                next[i] = p + turn.rotate({d*std::cos(a),d*std::sin(a),z+random(-dent,dent)*0.22})*r;
            }
            if (bottom) cap(next,p+turn.rotate({0,0,z*r}),metal,true);
            else band(ring,next,finish);
            bottom = false;
            ring = next;
        };
        const double width = bottle ? 0.32 : 0.41;
        slice(-0.8,0.82*width,body);
        slice(-0.68,width,body);
        slice(-0.32,width,bottle ? body : color,0.24);
        slice(-0.17,width,white,0.38);
        slice(0.31,width,color,0.17);
        slice(bottle ? 0.40 : 0.54,width,bottle ? body : color);
        slice(0.65,bottle ? 0.13 : 0.34,body);
        slice(0.79,bottle ? 0.14 : 0.36,bottle ? color : white);
        if (!bottle) slice(0.78,0.30,metal);
        cap(ring,p+turn.rotate({0,0,0.77*r}),bottle ? color : 0x8995a5);
    }

    // Foil packets bow out in the middle and flatten to crimped seams at
    // both ends. The printed bands follow the folds in the film.
    void packet(Vec3 p, Quat turn, double r, Color color) {
        const double width = random(0.36,0.53);
        const double bulge = random(0.17,0.37);
        const double twist = random(-0.45,0.45);
        Ring ring;
        bool first = true;
        auto seam = [&](double x, double thickness, Color finish) {
            Ring next;
            for (int k = 0; k < 4; ++k) {
                const double y = (k/1.5-1)*width*random(0.78,1);
                const double z = twist*x*y + random(-0.12,0.12);
                const Vec3 mid{x+random(-0.04,0.04),y,z};
                const Vec3 dz{0,0,thickness*random(0.45,1.15)};
                next[k] = p + turn.rotate(mid-dz)*r;
                next[7-k] = p + turn.rotate(mid+dz)*r;
            }
            if (!first) band(ring,next,finish);
            first = false;
            ring = next;
        };
        const bool printed = rng()%3;
        if (!printed) color = rng()%2 ? 0xd7b17d : 0xf5f2e4;
        const Color foil = printed ? 0xd2d5d9 : color;
        seam(-0.75,0,foil);
        seam(-0.64,0.025,foil);
        seam(-0.35,bulge,color);
        seam(-0.21,bulge,printed ? cream : color);
        seam(0.24,bulge,color);
        seam(0.61,0.025,mix(color,ink,0.24));
        seam(0.75,0,foil);
    }

    void bag(const Ring& edge, Vec3 peak, double h, Color color, int folds) {
        // Sample the original outline without changing its area on the floor.
        std::vector<Vec3> ring(edge.begin(),edge.end()), next(folds), seams(folds);
        for (int i = 0; i < folds; ++i) {
            const double t = 8.0*i/folds;
            const int j = int(t);
            seams[i] = edge[j]+(edge[(j+1)%8]-edge[j])*(t-j);
        }
        // Draw the folds up to an off-center tie, then flare the loose end.
        auto fold = [&](double radius, double z, double jitter, Color finish) {
            for (int i = 0; i < folds; ++i) {
                next[i] = peak + (seams[i]-peak)*(radius*random(0.64,1));
                next[i].z += h*(z+random(-jitter,jitter));
            }
            band(ring,next,finish);
            ring = next;
        };
        fold(1,0.16,0.12,mix(color,ink,0.45));
        fold(0.98,0.39,0.14,color);
        fold(0.78,0.58,0.13,color);
        fold(0.51,0.68,0.10,color);
        fold(0.12,0.79,0.022,color);
        fold(0.12,0.85,0.015,gold);
        peak += (edge[rng()%8]-peak)*random(0.05,0.25);
        fold(0.38,0.94,0.06,color);
        cap(ring,peak+Vec3{0,0,0.87*h},ink);
    }

    void paperScraps(const Ring& edge, Vec3 peak, double h, Color color, const std::vector<Color>& scraps) {
        // Creased sheets overlap across the center with loose, lifted ends.
        cap(edge,peak+Vec3{0,0,0.05*h},color);
        const int start = rng()%8;
        for (int i = 0; i < 8;) {
            const Color sheet = pick(scraps);
            const int end = std::min(8,i+2+int(rng()%3));
            const Vec3 tip = edge[(start+i+5)%8];
            const Vec3 flap = peak+(tip-peak)*random(0.3,0.75)+Vec3{0,0,h*random(0.2,1)};
            for (; i < end; ++i) {
                const auto a = edge[(start+i)%8], b = edge[(start+i+1)%8];
                const Vec3 crease = (a+b+peak)/3 + Vec3{0,0,h*random(0.08,0.89)};
                face(a,b,crease,mix(sheet,ink,0.25));
                face(a,crease,flap,sheet);
                face(crease,b,flap,sheet);
            }
        }
    }

    // Drape successive garments toward different corners of the pile.
    void laundry(const Ring& edge, Vec3 peak, double h, const std::vector<Color>& colors) {
        const int start = rng()%8;
        for (int layer = 0; layer < 3; ++layer) {
            const Color cloth = pick(colors);
            const auto corner = edge[(start+3*layer)%8];
            const Vec3 center = peak+(corner-peak)*0.55;
            Ring hem, folds, top;
            for (int i = 0; i < 8; ++i) {
                const Vec3 reach = edge[i]-center;
                const double radius = 1-layer*random(0.07,0.29);
                hem[i] = center + reach*radius;
                folds[i] = center + reach*(radius*random(0.66,1));
                top[i] = center + reach*(radius*random(0.22,0.75));
                hem[i].z += h*layer*random(0,0.21);
                folds[i].z += h*(0.23*layer+random(0.05,0.27));
                top[i].z += h*(0.25*layer+random(0.18,0.5));
            }
            band(hem,folds,mix(cloth,ink,0.18));
            band(folds,top,cloth);
            cap(top,center+Vec3{0,0,h*(0.25*layer+0.36)},cloth);
        }
    }

    // Interpolate the highest triangle under a new piece of litter.
    double pileHeight(std::size_t first, Vec3 center) const {
        for (auto j = first; j < mesh.faces.size(); ++j) {
            const auto& f = mesh.faces[j];
            const Vec3 u = f.b-f.a, v = f.c-f.a, q = center-f.a;
            const double det = cross(u,v).z;
            if (std::abs(det) < 1e-12) continue;
            const double a = cross(q,v).z/det, b = cross(u,q).z/det;
            if (a >= 0 && b >= 0 && a+b <= 1)
                center.z = std::max(center.z,f.a.z + a*u.z + b*v.z);
        }
        return center.z;
    }

    const Generator& choose(double width) {
        if (!clutter.litter || (clutter.bag && width > 0.26 && rng()%5 == 0)) return *clutter.bag;
        return *clutter.litter;
    }

    void heap(Vec3 p, Vec3 size, double area, const Generator* placed = nullptr) {
        // Cut each corner independently. The removed right triangles have
        // known area, so even dense piles can meet the coverage budget.
        double cut[8], loss = 0;
        for (double& v : cut) v = random(0.12,0.49);
        for (int i = 0; i < 8; i += 2) loss += cut[i]*cut[i+1]/2;
        if (placed) {
            area = size.x*size.y*(1-loss);
        } else {
            const double fraction = area/(size.x*size.y);
            if (loss > 1-fraction) {
                for (double& v : cut) v *= std::sqrt((1-fraction)/loss);
                loss = 1-fraction;
            }
            const double scale = std::sqrt(fraction/(1-loss));
            p.x += size.x*(1-scale)*random(-0.5,0.5);
            p.y += size.y*(1-scale)*random(-0.5,0.5);
            size.x *= scale;
            size.y *= scale;
        }
        const double w = size.x, d = size.y;
        Ring edge = {{
            {cut[0]-0.5,-0.5}, {0.5-cut[2],-0.5}, {0.5,cut[3]-0.5}, {0.5,0.5-cut[4]},
            {0.5-cut[5],0.5}, {cut[6]-0.5,0.5}, {-0.5,0.5-cut[7]}, {-0.5,cut[1]-0.5}
        }};
        for (auto& v : edge) v = p + product(v,{w,d,0});

        const double width = std::min(w,d), ceiling = placed ? p.z+size.z : maxClutterHeight;
        const Generator& generator = placed ? *placed : choose(width);
        const bool tied = generator.kind == Generator::Kind::bag;
        const Color color = pick(generator.colors);
        const double h = placed ? size.z : std::min(ceiling-p.z,
            width*(tied ? random(0.72,1.30) : random(0.10,0.34)));
        const Vec3 peak = p + Vec3{w*random(-0.18,0.18),d*random(-0.18,0.18),0};
        const auto first = mesh.faces.size();
        if (tied) bag(edge,peak,h,color,generator.folds);
        else if (generator.kind == Generator::Kind::laundry) laundry(edge,peak,h,generator.colors);
        else paperScraps(edge,peak,h,color,generator.colors);

        // Loose packaging sits partly buried in the folds. Keep it inside
        // the same outline so the overlap never counts twice toward coverage.
        const int count = generator.kind != Generator::Kind::litter || width < 0.12 ? 0 :
                          int(random(0.2,1.6)+area*random(5,15));
        for (int i = 0; i < count; ++i) {
            const double x = random(-0.26,0.26)*(w > d ? 1 : 0.5);
            const double y = random(-0.26,0.26)*(w > d ? 0.5 : 1);
            Vec3 center = p+Vec3{w*x,d*y,0};
            double r = random(0.21,0.32);
            for (int j = 0; j < 8; ++j) {
                const Vec3 side = edge[(j+1)%8]-edge[j];
                r = std::min(r,cross(side,center-edge[j]).z/length(side));
            }
            center.z = pileHeight(first,center);
            r = std::min(r,ceiling-center.z);
            if (r < 0.05) continue;
            const Quat turn = Quat::axisAngle({0,0,1},random(0,2*sim::pi)) *
                              Quat::axisAngle({1,0,0},random(-0.7,0.7));
            const Color label = pick(generator.labels);
            if (rng()%3 == 0)
                drink(center,turn*Quat::axisAngle({0,1,0},random(0.78,2.36)),std::min(r,0.16),label);
            else
                packet(center,turn*Quat::axisAngle({0,1,0},random(-0.6,0.6)),r,label);
        }
        // Explicit placements fill the requested height, even for a loose pile.
        double stretch = 1;
        if (placed) {
            double highest = p.z;
            for (auto i = first; i < mesh.faces.size(); ++i) {
                const auto& f = mesh.faces[i];
                highest = std::max({highest,f.a.z,f.b.z,f.c.z});
            }
            if (highest > p.z) stretch = size.z/(highest-p.z);
        }
        // Flatten any buried tips, shade the creases once for both views
        // and keep a single enclosing box for collisions.
        double top = p.z;
        for (auto i = first; i < mesh.faces.size(); ++i) {
            auto& f = mesh.faces[i];
            for (auto* v : {&f.a,&f.b,&f.c}) {
                if (placed) v->z = p.z+(v->z-p.z)*stretch;
                v->z = std::clamp(v->z,p.z,ceiling);
                top = std::max(top,v->z);
            }
            const Vec3 n = normalized(cross(f.b-f.a,f.c-f.a));
            const double light = 0.65 + 0.30*n.z - 0.37*n.x - 0.24*n.y;
            f.color = light < 1 ? mix(0x0b1523,f.color,light) : mix(f.color,white,2*(light-1));
        }
        boxes.push_back({{p.x,p.y,(top+p.z)/2},{w/2,d/2,(top-p.z)/2}});
    }

    // Reserve disjoint patches for the piles. Break long, narrow strips
    // into smaller scraps along furniture edges.
    void divide(Surface s, std::vector<Surface>& pieces) {
        const Vec3 size = s.hi-s.lo;
        if (std::min(size.x,size.y) < 1e-8) return;
        const int axis = size.x > size.y ? 0 : 1;
        if (size[axis] <= std::clamp(2.1*size[1-axis],0.35,0.93)) {
            pieces.push_back(s);
            return;
        }
        auto other = s;
        other.lo[axis] = s.hi[axis] = s.lo[axis]+random(0.3,0.7)*size[axis];
        divide(s,pieces);
        divide(other,pieces);
    }

    void scatter(IndoorLayout& layout, const std::vector<Finish>& finishes) {
        if (!clutter.objects.empty() || std::any_of(layout.spaces.begin(),layout.spaces.end(),
                                                   [](const Space& s) { return s.trashLevel > 0; }))
            rng.seed(std::random_device{}());

        // Explicit piles occlude surfaces like fixed furniture, but every pile
        // is drawn from triangles instead of its collision box.
        mesh.first = boxes.size();
        for (const auto& object : clutter.objects)
            heap(object.position,object.size,0,&object.generator);

        // Remove tabletops before legs and other small details.
        std::vector<sim::Box> footprints(boxes.begin()+2*layout.spaces.size(),boxes.end());
        std::sort(footprints.begin(),footprints.end(),[](const auto& a, const auto& b) {
            return a.half.x*a.half.y > b.half.x*b.half.y;
        });
        for (std::size_t r = 0; r < layout.spaces.size(); ++r) {
            const auto& floor = boxes[r];
            std::vector<Surface> surfaces{{floor.center-floor.half,floor.center+floor.half}};
            for (auto i = layout.firstBox; i < mesh.first; ++i) {
                const auto& box = boxes[i];
                const Vec3 delta = box.center-floor.center;
                if (std::abs(delta.x) >= floor.half.x || std::abs(delta.y) >= floor.half.y) continue;
                const auto support = finishes[i-layout.firstBox].support;
                if (support == Support::none || box.center.z+box.half.z >= maxClutterHeight) continue;
                const auto half = box.bounds();
                surfaces.push_back({box.center-half,box.center+half});
                if (support == Support::rim) {
                    auto basin = box;
                    basin.half = {box.half.x*basinWidth,box.half.y*basinDepth,1};
                    subtractFootprint(surfaces,box.center,basin.bounds());
                }
            }
            subtractFootprint(surfaces,layout.launchPad,{1,1,maxClutterHeight});
            for (const auto& box : footprints) subtractFootprint(surfaces,box.center,box.bounds());

            double available = 0;
            for (const auto& s : surfaces) available += s.area();
            layout.flatArea += available;
            const double level = layout.spaces[r].trashLevel;
            if (!level) continue;
            std::vector<Surface> pieces;
            for (const auto& s : surfaces) divide(s,pieces);
            std::shuffle(pieces.begin(),pieces.end(),rng);
            const double fraction = 0.9*std::min(level,100.0)/100;
            // Concentrate the mess near a few random spots, with outliers.
            double remaining = fraction*available;
            const auto centers = std::min(pieces.size(),std::size_t(1+remaining/3));
            for (auto& piece : pieces) {
                double distance = length(piece.center()-pieces.front().center());
                for (std::size_t i = 1; i < centers; ++i)
                    distance = std::min(distance,length(piece.center()-pieces[i].center()));
                // Fill narrow gaps last so scraps don't trace furniture outlines.
                const auto size = piece.hi-piece.lo;
                const double narrow = std::max(0.0,0.2-std::min(size.x,size.y));
                piece.priority = distance + random(0,0.85) + 20*narrow;
            }
            std::sort(pieces.begin(),pieces.end(),[](const auto& a, const auto& b) {
                return a.priority < b.priority;
            });
            for (const auto& piece : pieces) {
                if (remaining <= 1e-9) break;
                // Every piece can supply at least its share. Trim the last to fit.
                const double fill = random(std::max(0.48,fraction),std::max(0.88,fraction+0.08));
                const double area = std::min(remaining,piece.area()*fill);
                heap(piece.center(),piece.hi-piece.lo,area);
                layout.trashArea += area;
                remaining -= area;
            }
        }
    }
};

} // namespace

void addClutter(Map& map, const std::vector<Finish>& finishes, const Clutter& clutter) {
    Piles piles{map.obstacles,clutter};
    piles.scatter(map.indoor,finishes);
    if (!piles.mesh.faces.empty())
        map.appearance.obstacleMesh = std::make_shared<robots::ObstacleMesh>(std::move(piles.mesh));
}

} // namespace environments::apartment
