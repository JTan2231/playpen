#include "reconstruction.hpp"
#include "vehicles.hpp"
#include <algorithm>
#include <cmath>
#include <random>

namespace robots {
namespace {

using namespace sim;
constexpr int w = RgbFrame::width, h = RgbFrame::height;
constexpr double focal = w*0.5;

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

Estimate MapFrame::apply(Estimate local) const {
    const Quat q = rotation();
    local.position = q.rotate(local.position) + offset;
    local.orientation = q * local.orientation;
    local.velocity = q.rotate(local.velocity);
    return local;
}

std::optional<RoomScan::Keyframe> RoomScan::read(const Sample<ImuReading>& motion,
                                                const Sample<RgbFrame>* image) {
    const auto up = local.orientation.rotate({0,0,1});
    const auto v = local.velocity;
    const double dt = double(motion.tick-local.tick)/tickRate;
    local.update(motion);
    // Thrust acts along body Z at the start of the IMU interval. The
    // remaining specific force measures drag and constrains horizontal
    // velocity even when the map has no nearby landmarks.
    if (dt > 0 && local.position.z > 0.3) {
        const auto residual = local.orientation.rotate(motion.value.specificForce)
                            + (Quadcopter::drag/Quadcopter::mass)*length(v)*v;
        auto lateral = residual-dot(residual,up)*up;
        lateral.z = 0;
        // Correct speed and learn the slowly varying acceleration error.
        // Drag is unreliable near hover and during contact impulses.
        if (length(v) > 0.3 && length(lateral) < 0.2) {
            accelerationBias += 0.6*dt*lateral;
            local.velocity -= 4*dt*lateral;
        }
        local.velocity -= dt*accelerationBias;
    }
    if (!image || image->tick != motion.tick) return std::nullopt;
    if (image->tick <= local.frameTick || image->tick != local.tick) return std::nullopt;
    local.frameTick = image->tick;
    ++frameCount;
    const Vec3 origin = local.position + local.orientation.rotate(lens.offset);
    // Keep the whole parallax window in odometry. A visual correction
    // must never appear to be a baseline between two exposures.
    if (!views.empty() && length(origin-views.back().origin) < 0.16) return std::nullopt;
    views.push_back({origin,local.orientation*lens.rotation,image->tick,image->value});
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
    const Quat predicted = frame.rotation();
    const Vec3 origin = predicted.rotate(ref.origin) + frame.offset;
    std::vector<Observation> observations;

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
            const SurfacePoint sample{origin + predicted.rotate(r)/d,predicted.rotate(normal)};
            const double step = 2/(focal*d);
            observations.push_back({sample,color,step*step/incidence,x%4 == 0 && y%4 == 0});
        }
    }

    // Register against earlier keyframes only. Correct the buffered
    // reference and current odometry by the same rigid motion. The map,
    // flown path and home coordinates stay anchored to launch.
    Correction correction = live.align(origin,observations);
    // The launch floor defines zero height. Use the median of nearly
    // horizontal samples near that plane to limit vertical drift.
    std::vector<double> heights;
    for (const auto& obs : observations) {
        const auto& s = obs.surface;
        if (obs.coarse && s.normal.z > 0.99 && std::abs(s.point.z) < 0.25)
            heights.push_back(s.point.z);
    }
    if (heights.size() >= 100) {
        auto median = heights.begin() + heights.size()/2;
        std::nth_element(heights.begin(),median,heights.end());
        correction.shift.z = std::clamp(-0.2 * *median,-0.015,0.015);
    }
    const Quat turn = Quat::axisAngle({0,0,1},correction.yaw);
    Keyframe result{ref.tick,origin+correction.shift,turn*predicted*ref.rotation,{}};
    frame.offset = result.origin + turn.rotate(frame.offset-origin);
    frame.yaw += correction.yaw;

    for (const auto& obs : observations) {
        const SurfacePoint sample{result.origin + turn.rotate(obs.surface.point-origin),
                                  turn.rotate(obs.surface.normal)};
        model.observe(ref.tick,sample,obs.color,obs.area);
        if (obs.coarse) live.observe(ref.tick,sample,obs.color,4*obs.area,&result.changes);
    }
    return result;
}

} // namespace robots
