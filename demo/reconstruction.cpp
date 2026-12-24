#include "reconstruction.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>

namespace demo {
namespace {

using namespace sim;
using robots::RgbFrame;
constexpr int w = RgbFrame::width, h = RgbFrame::height;
constexpr double focal = w*0.5, spacing = 0.035;
constexpr int requiredViews = 3;

// Homogeneous pixel coordinates. Division by the forward component
// gives top-left based coordinates, with the first pixel centered at 0.5.
Vec3 project(Vec3 p) {
    return {p.x, w*0.5*p.x - focal*p.y, h*0.5*p.x - focal*p.z};
}

// Pixel-center rays with unit forward depth in the camera frame.
struct Rays {
    Vec3 first, right, down;

    explicit Rays(Quat q) : first(q.rotate(robots::Camera::ray(0,0))/focal),
                            right(q.rotate({0,-1/focal,0})), down(q.rotate({0,0,-1/focal})) {}
    Vec3 operator()(double x, double y) const { return first + x*right + y*down; }
};

struct Edge {
    double x, y;
    Color outside;
};

// The scene has axis-aligned planar surfaces. Each possible match of
// a boundary point votes for one plane per axis. Parameterize each plane
// by the inverse depth where it crosses the region's central ray.
struct PlaneVotes {
    static constexpr int bins = 400;
    static constexpr double scale = 200;
    struct Vote { double sum = 0; int weight = 0; };
    Vote histogram[3][bins]{};
    Vec3 center;

    void vote(Vec3 ray, double inverseDepth, int weight) {
        for (int axis = 0; axis < 3; ++axis) {
            if (std::abs(ray[axis]) < 0.12) continue;
            const double d = inverseDepth * center[axis]/ray[axis];
            if (!(d >= 0.07 && d < bins/scale)) continue;
            auto& bin = histogram[axis][int(d*scale)];
            bin.sum += weight*d;
            bin.weight += weight;
        }
    }

    // Search on the epipolar line in a second image. For a point at
    // depth z its homogeneous projection is a + b/z. Only transitions
    // into or out of this patch's color can correspond to the edge.
    void match(Vec3 ray, Color color, Color outside, const RgbFrame& image, Vec3 a, Vec3 b) {
        // Walk by one pixel on the longer axis of the line segment.
        // Solve for inverse depth only at color changes.
        const Vec3 far = a + 0.06*b;
        const Vec3 near = a + (bins/scale)*b;
        if (far.x <= 0 || near.x <= 0) return;
        const Vec3 start = far/far.x, span = near/near.x - start;
        const int k = std::abs(span.y) > std::abs(span.z) ? 1 : 2;
        const double pixels = std::abs(span[k]);
        if (pixels < 2) return;
        const Vec3 step = span/pixels;
        Color last = 0;
        bool valid = false;
        Vec3 p = start;
        for (int i = 0; i <= pixels; ++i, p += step) {
            if (p.y < 0 || p.z < 0 || p.y >= w || p.z >= h) {
                if (valid || (p.y < 0 && step.y <= 0) || (p.y >= w && step.y >= 0)
                          || (p.z < 0 && step.z <= 0) || (p.z >= h && step.z >= 0)) break;
                continue;
            }
            const Color c = image.pixel(int(p.y),int(p.z));
            if (valid && c != last && (c == color || last == color)) {
                // The transition lies on the shared pixel boundary.
                const double u = std::round(p[k] - step[k]*0.5);
                const double d = (a[k]-u*a.x)/(u*b.x-b[k]);
                vote(ray,d,c == outside || last == outside ? 2 : 1);
            }
            last = c;
            valid = true;
        }
    }

    // Pool a small neighborhood to allow about a pixel of disparity error.
    bool best(int& axis, double& offset, int threshold) const {
        int score = 0;
        for (int i = 0; i < 3; ++i) {
            if (std::abs(center[i]) < 0.15) continue;
            Vote window;
            for (int j = 0; j < bins; ++j) {
                window.weight += histogram[i][j].weight;
                window.sum += histogram[i][j].sum;
                if (j >= 5) {
                    window.weight -= histogram[i][j-5].weight;
                    window.sum -= histogram[i][j-5].sum;
                }
                if (window.weight > score) {
                    score = window.weight;
                    axis = i;
                    offset = center[i]*score/window.sum;
                }
            }
        }
        return score >= threshold;
    }
};

// Reject chance matches by looking for the same surface in other frames.
// For each observed color, find the densest 6 cm band on any axis, keep
// its median and repeat for other well-supported planes of the same color.
using Levels = std::array<std::vector<double>,3>;

Levels consensus(Levels& samples) {
    for (auto& a : samples) std::sort(a.begin(),a.end());
    Levels result;
    std::size_t minimum = 3;
    for (;;) {
        int axis = 0;
        std::size_t best = 0, count = 0;
        for (int i = 0; i < 3; ++i) {
            const auto& a = samples[i];
            for (std::size_t j = 0, k = 0; j < a.size(); ++j) {
                while (k < a.size() && a[k]-a[j] < 0.06) ++k;
                if (k-j > count) {
                    axis = i;
                    best = j;
                    count = k-j;
                }
            }
        }
        if (count < minimum) return result;
        minimum = std::max(minimum,(count+4)/5); // At least 20% of the strongest peak.
        auto& a = samples[axis];
        const double level = a[best+count/2];
        result[axis].push_back(level);
        // Distant surfaces have larger triangulation errors. Suppress
        // nearby secondary peaks to avoid several layers on the same wall.
        a.erase(std::lower_bound(a.begin(),a.end(),level-0.13),
                std::upper_bound(a.begin(),a.end(),level+0.13));
    }
}

} // namespace

std::optional<int> RoomScan::read(const robots::Sample<robots::ImuReading>& motion,
                                  const robots::Sample<RgbFrame>* image) {
    pose.update(motion);
    if (!image || image->tick != motion.tick) return std::nullopt;
    const auto& frame = *image;
    if (frame.tick <= pose.frameTick || frame.tick != pose.tick) return std::nullopt;
    pose.frameTick = frame.tick;
    ++frameCount;
    const Vec3 origin = pose.position + pose.orientation.rotate(lens.offset);
    // Wait for parallax. Use two supporting views on opposite sides
    // of the reference frame without storing a flight's worth of RGB.
    if (!views.empty() && length(origin-views.back().origin) < 0.16) return std::nullopt;
    views.push_back({origin, pose.orientation*lens.rotation, frame.tick, frame.value});
    if (views.size() < 5) return std::nullopt;
    const int tick = views[2].tick;
    const bool usable = reconstruct();
    views.pop_front();
    if (usable) return tick;
    return std::nullopt;
}

bool RoomScan::reconstruct() {
    const auto& ref = views[2];
    const auto& image = ref.image;
    const Rays ray(ref.rotation);
    const auto first = patches.size();

    // Flood fill constant-color regions. Fitting their boundaries together
    // lets even the untextured interiors contribute observations.
    std::vector<unsigned char> seen(w*h);
    std::vector<int> region;
    std::vector<Edge> edges;
    for (int start = 0; start < w*h; ++start) {
        if (seen[start]) continue;
        const Color color = image.pixel(start%w,start/w);
        region.clear();
        edges.clear();
        region.push_back(start);
        seen[start] = 1;
        for (std::size_t i = 0; i < region.size(); ++i) {
            const int index = region[i], x = index%w, y = index/w;
            auto visit = [&](int dx, int dy) {
                const int j = index+dx+w*dy;
                const Color other = image.pixel(x+dx,y+dy);
                if (other != color) edges.push_back({x+0.5*dx,y+0.5*dy,other});
                else if (!seen[j]) {
                    seen[j] = 1;
                    region.push_back(j);
                }
            };
            if (x) visit(-1,0);
            if (x+1 < w) visit(1,0);
            if (y) visit(0,-1);
            if (y+1 < h) visit(0,1);
        }
        if (region.size() < 48 || edges.size() < 12) continue;

        PlaneVotes planes;
        const int count = std::min<int>(32,edges.size());
        for (int i = 0; i < count; ++i) {
            const Edge& edge = edges[i*edges.size()/count];
            planes.center += ray(edge.x,edge.y)/count;
        }
        for (const auto* view : {&views.front(), &views.back()}) {
            const Vec3 b = project(view->rotation.inverseRotate(ref.origin-view->origin));
            for (int i = 0; i < count; ++i) {
                const Edge& edge = edges[i*edges.size()/count];
                const Vec3 r = ray(edge.x,edge.y);
                const Vec3 a = project(view->rotation.inverseRotate(r));
                planes.match(r,color,edge.outside,view->image,a,b);
            }
        }
        int axis = 0;
        double offset = 0;
        if (!planes.best(axis,offset,count)) continue;
        patches.push_back({ref.origin,ref.rotation,ref.tick,axis,
                           ref.origin[axis]+offset,color,{}});
        for (int i : region)
            if ((i%w)%2 == 0 && (i/w)%2 == 0) patches.back().pixels.push_back(i);
    }

    // Score only this keyframe, using plane consensus available so far.
    // A coarser pixel stride suffices for the 10 cm discovery cells.
    survey.beginView(ref.origin,ref.rotation);
    bool usable = false;
    sampleSurfaces(first,4,[&](const Patch& patch, Vec3 point, int sign, double) {
        usable = true;
        survey.observe(point,patch.axis,sign);
    });
    return usable;
}

ScanPlan RoomScan::plan() const {
    ScanPlan best{{pose.frameTick,0,0},0};
    if (!survey.total()) return best;

    // Project each candidate half a second ahead along the estimated
    // flight path. Include the nominal view and prefer it on ties.
    const Vec3 ahead = pose.position + 0.5*pose.velocity;
    const double inward = std::atan2(-ahead.y,roomRadiusX-ahead.x);
    const double down = -lens.rotation.rotate({1,0,0}).z;
    const double turn = (pi/3)*std::max(0.25,down*down);
    const bool overhead = lens.rotation.rotate(robots::Camera::ray(w/2,h/6)).z > 0;
    const double high = overhead ? 0.6 : 1.0;
    for (double climb : {0.0,high/2,high}) {
        for (double yaw : {0.0,-turn,turn}) {
            const Quat body = Quat::axisAngle({0,0,1},inward+yaw);
            const Vec3 origin = Vec3{ahead.x,ahead.y,roomHeight+climb} + body.rotate(lens.offset);
            const int score = survey.score(origin,body*lens.rotation);
            if (score > best.score) best = {{pose.frameTick,climb,yaw},score};
        }
    }
    return best;
}

// Use the same plane support test for online discovery and the final model.
template<class F>
void RoomScan::sampleSurfaces(std::size_t first, int stride, F emit) const {
    if (first == patches.size()) return;
    std::unordered_map<Color,Levels> groups;
    for (const auto& patch : patches)
        groups[patch.color][patch.axis].push_back(patch.level);
    for (auto& group : groups) group.second = consensus(group.second);

    for (auto i = first; i < patches.size(); ++i) {
        const auto& patch = patches[i];
        const int axis = patch.axis;
        const auto& levels = groups.at(patch.color)[axis];
        auto error = [&](double level) { return std::abs(level-patch.level); };
        const auto nearest = std::min_element(levels.begin(),levels.end(),
            [&](double a, double b) { return error(a) < error(b); });
        if (nearest == levels.end() || error(*nearest) > 0.09) continue;
        const double offset = *nearest-patch.origin[axis];
        const Rays ray(patch.rotation);
        for (int index : patch.pixels) {
            const int x = index%w, y = index/w;
            if (x%stride || y%stride) continue;
            const Vec3 r = ray(x,y);
            if (std::abs(r[axis]) < 0.12) continue;
            const double distance = offset/r[axis];
            if (distance < 0.4 || distance > 14) continue;
            const Vec3 point = patch.origin + distance*r;
            // Project the area of a 2x2 pixel sample onto its plane.
            const double step = 2*distance/focal;
            emit(patch,point,offset > 0 ? -1 : 1,step*step/std::abs(r[axis]));
        }
    }
}

std::vector<Gaussian> RoomScan::splats() const {
    struct Cell {
        Vec3 sum, normal;
        Color color = 0;
        double footprint = 0;
        int tick = -1, views = 0;
    };
    std::unordered_map<std::uint64_t,Cell> cells;
    sampleSurfaces(0,2,[&](const Patch& patch, Vec3 point, int sign, double footprint) {
        // Merge observations by position and orientation. Repeated
        // pixels in one exposure count as only one independent vote.
        std::uint64_t key = 2*patch.axis + (sign < 0);
        for (int j = 0; j < 3; ++j)
            key = (key << 16) | std::uint16_t(std::lround(point[j]/spacing));
        auto& cell = cells[key];
        if (cell.tick == patch.tick) return;
        cell.tick = patch.tick;
        cell.normal[patch.axis] = sign;
        cell.sum += point;
        cell.footprint += footprint;
        cell.color = mix(cell.color,patch.color,1.0/++cell.views);
    });
    std::vector<Gaussian> result;
    for (const auto& entry : cells) {
        const Cell& c = entry.second;
        if (c.views < requiredViews) continue;
        const double size = std::sqrt(c.footprint/c.views);
        const double sigma = std::clamp(0.7*size,0.82*spacing,1.5*spacing);
        const double opacity = std::min(0.95,0.5+0.1*c.views);
        result.push_back({c.sum/c.views,c.normal,sigma,c.color,opacity});
    }
    return result;
}

} // namespace demo
