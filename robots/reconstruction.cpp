#include "reconstruction.hpp"
#include <algorithm>
#include <cmath>
#include <random>

namespace robots {
namespace {

using namespace sim;
constexpr int w = RgbFrame::width, h = RgbFrame::height;

// Homogeneous pixel coordinates. Division by the forward component
// gives top-left based coordinates, with the first pixel centered at 0.5.
Vec3 project(Vec3 p) {
    return {p.x, w*0.5*p.x - Camera::focal*p.y, h*0.5*p.x - Camera::focal*p.z};
}

// Pixel-center rays with unit forward depth in the camera frame.
struct Rays {
    Vec3 first, right, down;

    explicit Rays(Quat q) : first(q.rotate(Camera::ray(0,0))/Camera::focal),
                            right(q.rotate({0,-1/Camera::focal,0})),
                            down(q.rotate({0,0,-1/Camera::focal})) {}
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
// at inverse depth d is a + d*b. Use the relative visual-inertial pose.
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

    int difference(Vec3 ray, double inverse, Color color) const {
        const Vec3 p = project(rotation.inverseRotate(ray)) + inverse*b;
        if (p.x <= 0) return 256;
        const double u = p.y/p.x, v = p.z/p.x;
        if (!(u >= 0 && u < w && v >= 0 && v < h)) return 256;
        const Color other = image.pixel(int(u),int(v));
        int error = 0;
        for (int shift : {0,8,16})
            error = std::max(error,std::abs(int((other>>shift)&255)-int((color>>shift)&255)));
        return error;
    }

    bool sees(Vec3 ray, double inverse, Color color) const {
        return difference(ray,inverse,color) == 0;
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
    vio.predict(motion);
    if (!image || image->tick != motion.tick) return std::nullopt;
    if (!vio.observe(*image)) return std::nullopt;
    ++frameCount;
    const auto& local = odometry();
    const Vec3 origin = local.position + local.orientation.rotate(lens.offset);
    // Reuse the corrected poses for triangulation. A common position
    // correction must never look like a baseline between two exposures.
    for (auto& view : keyframes) vio.refine(view.tick,view.origin,view.rotation);
    for (auto& view : closeups) vio.refine(view.tick,view.origin,view.rotation);
    // Reserve wider baselines for tracking. In between, shorter baselines
    // can keep nearby surfaces in frame for the final reconstruction.
    const bool key = keyframes.empty() || length(origin-keyframes.back().origin) >= 0.10;
    if (closeups.empty() || length(origin-closeups.back().origin) >= 0.05) {
        closeups.push_back({origin,local.orientation*lens.rotation,image->tick,image->value,key});
        if (closeups.size() == 5) {
            if (!closeups[2].keyframe) reconstruct(closeups);
            closeups.pop_front();
        }
    }
    if (!key) return std::nullopt;
    keyframes.push_back({origin,local.orientation*lens.rotation,image->tick,image->value,true});
    if (keyframes.size() < 5) return std::nullopt;
    auto result = reconstruct(keyframes);
    keyframes.pop_front();
    return result;
}

RoomScan::Keyframe RoomScan::reconstruct(const std::deque<Exposure>& views) {
    const auto& ref = views[2];
    const auto& image = ref.image;
    const Rays ray(ref.rotation);
    const auto support = [&](const Exposure& view) {
        return Support(view.image,view.rotation,ref.origin-view.origin);
    };
    const Support left = support(views.front()), right = support(views.back());
    const Support beforeRef = support(views[1]), afterRef = support(views[3]);
    const Quat predicted = frame.rotation();
    const Vec3 origin = predicted.rotate(ref.origin) + frame.offset;
    std::vector<Observation> observations;
    std::vector<Observation> detail;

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

        const int count = std::min<int>(32,edges.size());
        auto estimate = [&](const Support& a, const Support& b) {
            matches.clear();
            for (int i = 0; i < count; ++i) {
                const Edge& edge = edges[i*edges.size()/count];
                const Vec3 r = ray(edge.x,edge.y);
                a.match(r,color,edge.outside,before);
                if (before.empty()) continue;
                b.match(r,color,edge.outside,after);
                triangulate(r,before,after,matches);
            }
            return fit(matches,std::max(6,count/4));
        };
        Vec3 plane = estimate(left,right);
        const bool shortBaseline = dot(plane,plane) == 0;
        if (shortBaseline) plane = estimate(beforeRef,afterRef);
        const Vec3 normal = -normalized(plane);
        if (dot(normal,normal) == 0) continue;
        // Repeated textures can agree at both endpoints at the wrong
        // depth. Check a sample across the region in both intermediate
        // views before accepting individual pixels from it.
        int supported = 0;
        for (int i = 0; i < count; ++i) {
            const int index = region[i*region.size()/count];
            const Vec3 r = ray(index%w,index/w);
            const double d = dot(plane,r);
            if (d > 0 && beforeRef.sees(r,d,color) && afterRef.sees(r,d,color)) ++supported;
        }
        if (2*supported < count) continue;
        for (int index : region) {
            const int x = index%w, y = index/w;
            if (x%2 || y%2) continue;
            const Vec3 r = ray(x,y);
            const double d = dot(plane,r), incidence = -dot(normal,r);
            if (!(d > 0 && incidence >= 0.1)) continue;
            if ((shortBaseline || !ref.keyframe) && d < 1./3) continue;
            if (shortBaseline && !left.sees(r,d,color) && !right.sees(r,d,color)) continue;
            const bool full = !shortBaseline && left.sees(r,d,color) && right.sees(r,d,color);
            // Near the edge of a frame, the full baseline can lose part
            // of a supported plane. Keep the inner pair for display only.
            if (!full && (!beforeRef.sees(r,d,color) || !afterRef.sees(r,d,color))) continue;
            const SurfacePoint sample{origin + predicted.rotate(r)/d,predicted.rotate(normal)};
            const double step = 2/(Camera::focal*d);
            const bool coarse = ref.keyframe && full && x%4 == 0 && y%4 == 0;
            (full ? observations : detail).push_back({sample,color,step*step/incidence,coarse});
        }
    }

    // Register against earlier keyframes only. Correct the buffered
    // reference and current odometry by the same rigid motion. The map,
    // flown path and home coordinates stay anchored to launch.
    Correction correction = ref.keyframe ? live.align(origin,observations) : Correction{};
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
    if (ref.keyframe) {
        frame.offset = result.origin + turn.rotate(frame.offset-origin);
        frame.yaw += correction.yaw;
    }

    auto fuse = [&](const Observation& obs) {
        SurfacePoint sample{result.origin + turn.rotate(obs.surface.point-origin),
                            turn.rotate(obs.surface.normal)};
        if (obs.coarse) live.observe(ref.tick,sample,obs.color,4*obs.area,&result.changes);
        // Fuse nearly coplanar floor returns along their original rays.
        if (sample.normal.z > 0.97 && std::abs(sample.point.z) < 0.18 && result.origin.z > 0.5) {
            const Vec3 delta = sample.point-result.origin;
            sample.point = result.origin - (result.origin.z/delta.z)*delta;
            sample.normal = {0,0,1};
        }
        model.observe(ref.tick,sample,obs.color,obs.area);
    };
    for (const auto& obs : observations) fuse(obs);
    for (const auto& obs : detail) fuse(obs);

    // Grain can split a floor into regions too small for a plane fit.
    // Check small patches against the launch plane. At the bottom edge
    // of the image, only the earlier or later pair may see the floor.
    // Keep this extra texture out of the flight map.
    if (result.origin.z > 0.5) {
        for (int y = 0; y < h; y += 4) for (int x = 0; x < w; x += 4) {
            const Vec3 r = ray(x,y);
            if (r.z > -0.3) continue;
            const double inverse = -r.z/result.origin.z;
            const Color color = image.pixel(x,y);
            const auto supportsFloor = [&](const Support& other) {
                if (other.difference(r,inverse,color) > 6) return false;
                // The patch must fit better here than at either alternative
                // depth. A pixel outside the image cannot distinguish them.
                int error = 0, nearError = 0, farError = 0;
                for (int u = std::max(0,x-8); u <= std::min(x+8,w-1); u += 4) {
                    const Vec3 v = ray(u,y);
                    const double d = -v.z/result.origin.z;
                    const Color c = image.pixel(u,y);
                    error += other.difference(v,d,c);
                    if (error > 16) return false;
                    const int a = other.difference(v,d*1.2,c), b = other.difference(v,d*0.8,c);
                    if (a == 256 || b == 256) return false;
                    nearError += std::min(24,a);
                    farError += std::min(24,b);
                }
                return std::min(nearError,farError) >= error+12;
            };
            int supportCount = 0;
            for (const Support* other : {&left,&right,&beforeRef,&afterRef})
                if (supportsFloor(*other) && ++supportCount == 2) break;
            if (supportCount < 2) continue;
            const Vec3 point = result.origin + (turn*predicted).rotate(r)/inverse;
            const double step = 4/(Camera::focal*inverse);
            model.observe(ref.tick,{point,{0,0,1}},color,step*step/(-r.z));
        }
    }
    return result;
}

} // namespace robots
