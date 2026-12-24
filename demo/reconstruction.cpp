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

void RoomScan::read(const robots::Sample<robots::ImuReading>& motion,
                    const robots::Sample<RgbFrame>* image) {
    pose.update(motion);
    if (!image || image->tick != motion.tick) return;
    const auto& frame = *image;
    if (frame.tick <= pose.frameTick || frame.tick != pose.tick) return;
    pose.frameTick = frame.tick;
    ++frameCount;
    const Vec3 origin = pose.position + pose.orientation.rotate(lens.offset);
    // Wait for parallax. Use two supporting views on opposite sides
    // of the reference frame without storing a flight's worth of RGB.
    if (!views.empty() && length(origin-views.back().origin) < 0.16) return;
    views.push_back({origin, pose.orientation*lens.rotation, frame.tick, frame.value});
    if (views.size() == 5) {
        reconstruct();
        views.pop_front();
    }
}

void RoomScan::reconstruct() {
    const auto& ref = views[2];
    const auto& image = ref.image;
    const Rays ray(ref.rotation);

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
}

// Estimate coverage without rebuilding the splats in flight. Bin a subset
// of triangulated floor and lid points, counting each keyframe only once.
void RoomScan::observe(const Patch& patch) {
    if (patch.axis != 2 || patch.level >= patch.origin.z) return;
    const Rays ray(patch.rotation);
    for (std::size_t i = 0; i < patch.pixels.size(); i += 16) {
        const int index = patch.pixels[i];
        const Vec3 r = ray(index%w,index/w);
        if (r.z > -0.12) continue;
        const double distance = (patch.level-patch.origin.z)/r.z;
        if (distance < 0.4 || distance > 14) continue;
        const Vec3 point = patch.origin + distance*r;
        const int x = nx + int(std::floor(point.x/tile)), y = ny + int(std::floor(point.y/tile));
        if (x < 0 || x >= 2*nx || y < 0 || y >= 2*ny) continue;
        auto& cell = coverage[y*2*nx+x];
        if (cell.tick != patch.tick) {
            cell.tick = patch.tick;
            ++cell.views;
        }
    }
}

// A tile contributes its remaining view deficit if its center projects
// inside the camera. Approximate the survey region by the launch plane.
int RoomScan::gain(Vec3 origin, Quat view) const {
    int score = 0;
    for (int y = 0; y < 2*ny; ++y) {
        for (int x = 0; x < 2*nx; ++x) {
            const int missing = requiredViews - coverage[y*2*nx+x].views;
            if (missing <= 0) continue;
            const Vec3 point{(x-nx+0.5)*tile,(y-ny+0.5)*tile,0};
            const Vec3 p = view.inverseRotate(point-origin);
            if (std::abs(p.y) <= p.x && std::abs(p.z) <= (h*0.5/focal)*p.x)
                score += missing;
        }
    }
    return score;
}

ScanHint RoomScan::hint() {
    ScanHint best{pose.frameTick,0,0};
    if (patches.empty()) return best;
    for (; nextPatch < patches.size(); ++nextPatch) observe(patches[nextPatch]);

    // Look half a second ahead. A shallow mount needs less yaw and more
    // clearance to keep the ceiling in view when the upper sixth of the
    // frame points above the horizon.
    const Vec3 ahead = pose.position + 0.5*pose.velocity;
    const double inward = std::atan2(-ahead.y,-ahead.x);
    const double down = -lens.rotation.rotate({1,0,0}).z;
    const double turn = (pi/3)*down*down;
    const bool overhead = lens.rotation.rotate(robots::Camera::ray(w/2,h/6)).z > 0;
    const double high = overhead ? 0.6 : 1.0;
    int most = 0;
    for (double climb : {high/2,high}) {
        for (double yaw : {0.0,-turn,turn}) {
            const Quat body = Quat::axisAngle({0,0,1},inward+yaw);
            const Vec3 origin = Vec3{ahead.x,ahead.y,roomHeight+climb} + body.rotate(lens.offset);
            const int score = gain(origin,body*lens.rotation);
            if (score > most) {
                most = score;
                best = {pose.frameTick,climb,yaw};
            }
        }
    }
    return best;
}

std::vector<Gaussian> RoomScan::splats() const {
    std::unordered_map<Color,Levels> groups;
    for (const auto& patch : patches)
        groups[patch.color][patch.axis].push_back(patch.level);
    for (auto& group : groups) group.second = consensus(group.second);

    struct Cell {
        Vec3 sum, normal;
        Color color = 0;
        double footprint = 0;
        int tick = -1, views = 0;
    };
    std::unordered_map<std::uint64_t,Cell> cells;
    for (const auto& patch : patches) {
        const int axis = patch.axis;
        const auto& levels = groups.at(patch.color)[axis];
        auto error = [&](double level) { return std::abs(level-patch.level); };
        const auto nearest = std::min_element(levels.begin(),levels.end(),
            [&](double a, double b) { return error(a) < error(b); });
        if (nearest == levels.end() || error(*nearest) > 0.09) continue;
        const double offset = *nearest-patch.origin[axis];
        Vec3 normal;
        normal[axis] = offset > 0 ? -1 : 1;
        const Rays ray(patch.rotation);
        for (int index : patch.pixels) {
            const Vec3 r = ray(index%w,index/w);
            if (std::abs(r[axis]) < 0.12) continue;
            const double distance = offset/r[axis];
            if (distance < 0.4 || distance > 14) continue;
            const Vec3 point = patch.origin + distance*r;
            // Merge observations by position and orientation. Repeated
            // pixels in one exposure count as only one independent vote.
            std::uint64_t key = 2*axis + (offset > 0);
            for (int j = 0; j < 3; ++j)
                key = (key << 16) | std::uint16_t(std::lround(point[j]/spacing));
            auto& cell = cells[key];
            if (cell.tick == patch.tick) continue;
            cell.tick = patch.tick;
            cell.normal = normal;
            cell.sum += point;
            // Project the area of a 2x2 pixel sample onto its plane.
            const double step = 2*distance/focal;
            cell.footprint += step*step/std::abs(r[axis]);
            cell.color = mix(cell.color,patch.color,1.0/++cell.views);
        }
    }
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
