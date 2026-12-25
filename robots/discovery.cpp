#include "discovery.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robots {

using namespace sim;

static bool visible(SurfacePoint sample, Vec3 origin, Quat view) {
    if (dot(sample.normal,origin-sample.point) <= 0) return false;
    const Vec3 p = view.inverseRotate(sample.point-origin);
    constexpr double aspect = double(RgbFrame::height)/RgbFrame::width;
    return p.x > 0 && std::abs(p.y) <= p.x && std::abs(p.z) <= aspect*p.x;
}

void Discovery::beginView(Vec3 origin, Quat view) {
    // Replace the gain in this footprint, even if reconstruction finds
    // nothing. Off-screen surfaces keep the gain from their own last look.
    looks.push_back({origin,view.rotate({1,0,0})});
    newSamples = 0;
    recent.erase(std::remove_if(recent.begin(),recent.end(),[&](const SurfacePoint& s) {
        return visible(s,origin,view);
    }),recent.end());
}

void Discovery::observe(SurfacePoint sample) {
    // Quantize more coarsely than the final splats to tolerate small
    // triangulation errors. Opposite faces can occupy the same voxel.
    constexpr double spacing = 0.10;
    const Vec3 point = sample.point;
    const std::array<int,4> key{int(std::lround(point.x/spacing)),int(std::lround(point.y/spacing)),
                                int(std::lround(point.z/spacing)),sample.face()};
    if (!seen.insert(key).second) return;
    recent.push_back(sample);
    ++newSamples;
}

int Discovery::score(Vec3 origin, Quat view) const {
    return std::count_if(recent.begin(),recent.end(),[&](const SurfacePoint& s) {
        return visible(s,origin,view);
    });
}

double Discovery::utility(Vec3 origin, Quat view) const {
    const int gain = score(origin,view);
    if (looks.empty()) return gain;

    // Distance to the most similar previous view. A change in pointing
    // direction counts as the displacement it produces at 2 m range.
    const Vec3 direction = view.rotate({1,0,0});
    double nearest = std::numeric_limits<double>::infinity();
    for (const auto& look : looks) {
        const Vec3 d = origin-look.origin, a = direction-look.direction;
        nearest = std::min(nearest,dot(d,d) + 4*dot(a,a));
    }
    // Favor new perspectives on productive surfaces. The bonus for an
    // empty view stays below one sample, breaking ties if all gains vanish.
    const double distance = std::sqrt(nearest);
    return gain + (gain+1)*distance/(1+distance);
}

Viewpoint Discovery::nextView(Viewpoint start, const CameraMount& lens,
                               const Navigation& navigation) const {
    Viewpoint best = start;
    double highest = -1;

    auto consider = [&](Vec3 p, const Navigation::Route* route) {
        if (length(p-start.position) > maxStep || !navigation.clear(start.position,p)) return;
        for (double turn : {0.0,-maxTurn/2,maxTurn/2,-maxTurn,maxTurn}) {
            const double yaw = start.yaw+turn;
            const Quat body = Quat::axisAngle({0,0,1},yaw);
            double value = utility(p+body.rotate(lens.offset),body*lens.rotation);
            if (route) {
                // Keep the direction of travel in view for depth matching,
                // turning towards the opening as we approach it.
                auto along = normalized(route->step-start.position);
                if (length(route->goal-route->step) < 1.5)
                    along = normalized(along + 0.6*route->direction);
                const double facing = dot(along,body.rotate({1,0,0}));
                value = route->weight*(2 + 1.5*facing + 0.2*std::log1p(value));
            }
            if (value > highest) {
                best = {p,yaw};
                highest = value;
            }
        }
    };

    // Compare paths to observed edges of open space first, even when
    // reaching the next opening requires flying back around a corner.
    for (const auto& route : navigation.routes(start.position)) consider(route.step,&route);
    if (highest >= 0) return best;

    // Once no reachable frontier remains, revisit productive surfaces.
    for (int i = 0; i < 16; ++i) {
        const double angle = i*pi/8;
        for (double step : {2.4,1.6})
            consider(start.position + step*Vec3{std::cos(angle),std::sin(angle),0},nullptr);
    }
    return best;
}

} // namespace robots
