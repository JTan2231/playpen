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

} // namespace robots
