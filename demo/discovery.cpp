#include "discovery.hpp"
#include "../robots/camera.hpp"
#include <algorithm>
#include <cmath>

namespace demo {

using namespace sim;

bool Discovery::Surface::visible(Vec3 origin, Quat view) const {
    if (sign*(origin[axis]-point[axis]) <= 0) return false;
    const Vec3 p = view.inverseRotate(point-origin);
    constexpr double aspect = double(robots::RgbFrame::height)/robots::RgbFrame::width;
    return p.x > 0 && std::abs(p.y) <= p.x && std::abs(p.z) <= aspect*p.x;
}

void Discovery::beginView(Vec3 origin, Quat view) {
    // Replace the gain in this footprint, even if reconstruction finds
    // nothing. Off-screen surfaces keep the gain from their own last look.
    newSamples = 0;
    recent.erase(std::remove_if(recent.begin(),recent.end(),[&](const Surface& s) {
        return s.visible(origin,view);
    }),recent.end());
}

void Discovery::observe(Vec3 point, int axis, int sign) {
    // Quantize more coarsely than the final splats to tolerate small
    // triangulation errors. Opposite faces can occupy the same voxel.
    constexpr double spacing = 0.10;
    const std::array<int,4> key{int(std::lround(point.x/spacing)),int(std::lround(point.y/spacing)),
                                int(std::lround(point.z/spacing)),2*axis + (sign > 0)};
    if (!seen.insert(key).second) return;
    recent.push_back({point,axis,sign});
    ++newSamples;
}

int Discovery::score(Vec3 origin, Quat view) const {
    return std::count_if(recent.begin(),recent.end(),[&](const Surface& s) {
        return s.visible(origin,view);
    });
}

} // namespace demo
