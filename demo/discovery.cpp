#include "discovery.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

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
    looks.push_back({origin,view.rotate({1,0,0})});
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

Viewpoint Discovery::nextView(Viewpoint start, const robots::CameraMount& lens) const {
    Viewpoint best = start;
    double highest = -1;
    // For shallow mounts keep some distance from the ceiling for stereo.
    using robots::RgbFrame;
    const auto ray = robots::Camera::ray(RgbFrame::width/2,RgbFrame::height/6);
    const double climb = lens.rotation.rotate(ray).z > 0 ? 0.6 : 1.0;
    // Translate far enough for stereo even if the current view still
    // scores well. Sample the reachable neighborhood in every direction.
    for (int i = 0; i < 16; ++i) {
        const double angle = i*pi/8;
        for (double step : {2.4,1.6}) {
            Vec3 p = start.position + step*Vec3{std::cos(angle),std::sin(angle),0};
            if (p.x < surveyMin.x || p.x > surveyMax.x ||
                p.y < surveyMin.y || p.y > surveyMax.y) continue;
            for (double turn : {0.0,-maxTurn/2,maxTurn/2,-maxTurn,maxTurn}) {
                const double yaw = start.yaw+turn;
                const Quat body = Quat::axisAngle({0,0,1},yaw);
                const Quat view = body*lens.rotation;
                const Vec3 offset = body.rotate(lens.offset);
                for (double height : {roomHeight,roomHeight+climb/2,roomHeight+climb}) {
                    p.z = height;
                    const double value = utility(p+offset,view);
                    if (value > highest) {
                        best = {p,yaw};
                        highest = value;
                    }
                }
            }
        }
    }
    return best;
}

} // namespace demo
