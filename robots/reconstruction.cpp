#include "reconstruction.hpp"
#include <algorithm>
#include <cmath>
#include <random>

namespace robots {
namespace {

using namespace sim;
constexpr int w = RgbFrame::width, h = RgbFrame::height;
constexpr double focal = w*0.5;
constexpr int requiredViews = 3;

// Homogeneous pixel coordinates. Division by the forward component
// gives top-left based coordinates, with the first pixel centered at 0.5.
Vec3 project(Vec3 p) {
    return {p.x, w*0.5*p.x - focal*p.y, h*0.5*p.x - focal*p.z};
}

// Pixel-center rays with unit forward depth in the camera frame.
struct Rays {
    Vec3 first, right, down;

    explicit Rays(Quat q) : first(q.rotate(Camera::ray(0,0))/focal),
                            right(q.rotate({0,-1/focal,0})), down(q.rotate({0,0,-1/focal})) {}
    Vec3 operator()(double x, double y) const { return first + x*right + y*down; }
};

struct Edge {
    double x, y;
    Color outside;
};

struct Depth {
    double inverse, precision;
    int weight;
};

// In another exposure the homogeneous projection of a reference ray
// at inverse depth d is a + d*b. The translation comes from the IMU.
struct Support {
    const RgbFrame& image;
    Quat rotation;
    Vec3 b;

    Support(const RgbFrame& image, Quat rotation, Vec3 translation)
        : image(image), rotation(rotation), b(project(rotation.inverseRotate(translation))) {}

    // Walk the visible part of the epipolar line. Retain all plausible
    // correspondences, since the same pair of colors can occur many times.
    void match(Vec3 ray, Color color, Color outside, std::vector<Depth>& depths) const {
        depths.clear();
        const Vec3 a = project(rotation.inverseRotate(ray));
        double lo = 0, hi = 10; // 10 cm near clip, no far plane.
        auto clip = [&](double p, double q) {
            if (q > 0) lo = std::max(lo,-p/q);
            else if (q < 0) hi = std::min(hi,-p/q);
            else if (p < 0) hi = -1;
        };
        clip(a.y,b.y);
        clip(w*a.x-a.y,w*b.x-b.y);
        clip(a.z,b.z);
        clip(h*a.x-a.z,h*b.x-b.z);
        if (lo >= hi) return;
        const Vec3 far = a + lo*b, near = a + hi*b;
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
            if (p.y < 0 || p.z < 0 || p.y >= w || p.z >= h) continue;
            const Color c = image.pixel(int(p.y),int(p.z));
            if (valid && c != last && (c == color || last == color)) {
                const double u = std::round(p[k] - step[k]*0.5);
                const double d = (a[k]-u*a.x)/(u*b.x-b[k]);
                // Pixels of disparity per unit inverse depth. Discard
                // matches indistinguishable from rotation alone.
                const double precision = std::abs(b[k]-u*b.x)/(a.x+d*b.x);
                if (d > 0 && d <= hi && std::isfinite(precision) && d*precision >= 2)
                    depths.push_back({d,precision,c == outside || last == outside ? 2 : 1});
            }
            last = c;
            valid = true;
        }
    }

    bool sees(Vec3 ray, double inverse, Color color) const {
        const Vec3 p = project(rotation.inverseRotate(ray)) + inverse*b;
        if (p.x <= 0) return false;
        const double u = p.y/p.x, v = p.z/p.x;
        return u >= 0 && u < w && v >= 0 && v < h && image.pixel(int(u),int(v)) == color;
    }
};

struct Match {
    Vec3 ray;
    double inverse, precision;
    int weight;
};

// Merge the two ordered lists of candidate depths for a single edge.
// Both support views must place the edge within a pixel or so.
void triangulate(Vec3 ray, const std::vector<Depth>& left, const std::vector<Depth>& right,
                 std::vector<Match>& matches) {
    std::size_t i = 0, j = 0;
    while (i < left.size() && j < right.size()) {
        const auto& a = left[i];
        const auto& b = right[j];
        const double error = a.inverse-b.inverse;
        if (std::abs(error) <= 1.5*(1/a.precision+1/b.precision)) {
            const double sum = a.precision+b.precision;
            const double d = (a.inverse*a.precision+b.inverse*b.precision)/sum;
            matches.push_back({ray,d,0.5*sum,a.weight+b.weight});
            ++i;
            ++j;
        } else if (error < 0) ++i;
        else ++j;
    }
}

// A local plane has inverse depth dot(q,ray). Solve three constraints
// without choosing a preferred normal or a known surface elevation.
Vec3 solve(Vec3 a, Vec3 b, Vec3 c, Vec3 rhs) {
    const Vec3 bc = cross(b,c);
    const double det = dot(a,bc);
    if (std::abs(det) < 1e-12) return {};
    return (rhs.x*bc + rhs.y*cross(c,a) + rhs.z*cross(a,b))/det;
}

Vec3 fit(const std::vector<Match>& matches, int minimum) {
    if (int(matches.size()) < minimum) return {};
    // RANSAC over triples of triangulated boundary points. Score in
    // pixels so a distant feature needn't meet a near feature's depth error.
    std::minstd_rand rng;
    auto pick = [&]() -> const Match& { return matches[rng()%matches.size()]; };
    Vec3 q;
    double best = 0;
    for (int trial = 0; trial < 80; ++trial) {
        const auto& a = pick();
        const auto& b = pick();
        const auto& c = pick();
        const Vec3 plane = solve(a.ray,b.ray,c.ray,{a.inverse,b.inverse,c.inverse});
        double score = 0;
        for (const auto& m : matches) {
            const double error = std::abs(dot(plane,m.ray)-m.inverse)*m.precision;
            if (error < 1.5) score += m.weight*(1-error*error/2.25);
        }
        if (score > best) {
            best = score;
            q = plane;
        }
    }
    // Refit the winning consensus by weighted least squares.
    for (int pass = 0; pass < 2; ++pass) {
        Vec3 rows[3], rhs;
        int count = 0;
        for (const auto& m : matches) {
            if (std::abs(dot(q,m.ray)-m.inverse)*m.precision > 1.5) continue;
            const Vec3 r = m.weight*m.precision*m.precision*m.ray;
            for (int k = 0; k < 3; ++k) rows[k] += r[k]*m.ray;
            rhs += m.inverse*r;
            ++count;
        }
        if (count < minimum) return {};
        q = solve(rows[0],rows[1],rows[2],rhs);
    }
    return q;
}

} // namespace

std::optional<RoomScan::Keyframe> RoomScan::read(const Sample<ImuReading>& motion,
                                                const Sample<RgbFrame>* image) {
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
    auto result = reconstruct();
    views.pop_front();
    return result;
}

RoomScan::Keyframe RoomScan::reconstruct() {
    const auto& ref = views[2];
    const auto& image = ref.image;
    const Rays ray(ref.rotation);
    const auto support = [&](const Exposure& view) {
        return Support(view.image,view.rotation,ref.origin-view.origin);
    };
    const Support left = support(views.front()), right = support(views.back());
    Keyframe result{ref.tick,ref.origin,ref.rotation,{}};

    // Group neighboring equal pixels in this exposure only. A fitted
    // boundary lets untextured interiors contribute depth observations.
    std::vector<unsigned char> seen(w*h);
    std::vector<int> region;
    std::vector<Edge> edges;
    std::vector<Depth> before, after;
    std::vector<Match> matches;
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

        matches.clear();
        const int count = std::min<int>(32,edges.size());
        for (int i = 0; i < count; ++i) {
            const Edge& edge = edges[i*edges.size()/count];
            const Vec3 r = ray(edge.x,edge.y);
            left.match(r,color,edge.outside,before);
            if (before.empty()) continue;
            right.match(r,color,edge.outside,after);
            triangulate(r,before,after,matches);
        }
        const Vec3 plane = fit(matches,std::max(6,count/4));
        const Vec3 normal = -normalized(plane);
        if (dot(normal,normal) == 0) continue;
        for (int index : region) {
            const int x = index%w, y = index/w;
            if (x%2 || y%2) continue;
            const Vec3 r = ray(x,y);
            const double d = dot(plane,r), incidence = -dot(normal,r);
            if (!(d > 0 && incidence >= 0.1)) continue;
            if (!left.sees(r,d,color) || !right.sees(r,d,color)) continue;
            const SurfacePoint sample{ref.origin + r/d,normal};
            const double step = 2/(focal*d);
            const double area = step*step/incidence;
            model.observe(ref.tick,sample,color,area);
            if (x%4 || y%4) continue;
            if (live.observe(ref.tick,sample,color,4*area)) result.points.push_back(sample);
        }
    }
    return result;
}

bool RoomScan::Fusion::observe(int tick, SurfacePoint sample, Color color, double footprint) {
    // Each exposure gets at most one vote in a voxel, even when
    // many adjacent pixels fall into it.
    std::uint64_t key = sample.face();
    for (int j = 0; j < 3; ++j)
        key = (key << 16) | std::uint16_t(std::lround(sample.point[j]/spacing));
    auto& cell = cells[key];
    if (cell.tick == tick) return false;
    lastTick = cell.tick = tick;
    cell.normal += sample.normal;
    cell.sum += sample.point;
    cell.footprint += footprint;
    cell.color = mix(cell.color,color,1.0/++cell.views);
    // Keep isolated depth guesses out of discovery and navigation.
    return cell.views >= 2;
}

std::vector<Gaussian> RoomScan::Fusion::splats() const {
    std::vector<Gaussian> result;
    result.reserve(cells.size());
    for (const auto& entry : cells) {
        const Cell& c = entry.second;
        if (c.views < requiredViews) continue;
        const double size = std::sqrt(c.footprint/c.views);
        const double sigma = std::clamp(0.7*size,0.82*spacing,1.5*spacing);
        const double opacity = std::min(0.95,0.5+0.1*c.views);
        result.push_back({c.sum/c.views,normalized(c.normal),sigma,c.color,opacity});
    }
    return result;
}

} // namespace robots
