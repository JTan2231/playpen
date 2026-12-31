#include "discovery.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robots {

using namespace sim;

static bool visible(SurfacePoint sample, Vec3 origin, Quat view) {
    if (dot(sample.normal,origin-sample.point) <= 0) return false;
    const Vec3 p = view.inverseRotate(sample.point-origin);
    return p.x > 0 && Camera::focal*std::abs(p.y) <= RgbFrame::width*0.5*p.x
                   && Camera::focal*std::abs(p.z) <= RgbFrame::height*0.5*p.x;
}

void Discovery::beginView(Vec3 origin, Quat view) {
    // Replace the gain in this footprint, even if reconstruction finds
    // nothing. Off-screen surfaces keep the gain from their own last look.
    looks.push_back({origin,view.rotate({1,0,0})});
    newSamples = 0;
    recent.erase(std::remove_if(recent.begin(),recent.end(),[&](std::size_t i) {
        return visible(patches[i].surface,origin,view);
    }),recent.end());
}

// A roughly 40 degree change gives full credit for a second perspective.
static double diversity(Vec3 first, Vec3 direction) {
    return std::clamp(4*(1-dot(first,direction)),0.,1.);
}

void Discovery::observe(const GaussianUpdate& update) {
    // A change in the fitted center doesn't create a new discovery.
    const Vec3 point = update.current.center;
    const SurfacePoint sample{point,update.current.normal};
    const Vec3 direction = normalized(looks.back().origin-point);
    auto [it,added] = seen.try_emplace(update.id,patches.size());
    if (added) patches.push_back({sample,direction});
    auto& patch = patches[it->second];
    patch.surface = sample;
    patch.views = update.views;
    patch.diversity = std::max(patch.diversity,diversity(patch.firstDirection,direction));
    if (!added) return;
    recent.push_back(it->second);
    ++newSamples;
}

int Discovery::score(Vec3 origin, Quat view) const {
    return std::count_if(recent.begin(),recent.end(),[&](std::size_t i) {
        return visible(patches[i].surface,origin,view);
    });
}

double Discovery::novelty(Vec3 origin, Quat view, double radius) const {
    const auto direction = view.rotate({1,0,0});
    double nearest = radius;
    int repeats = 0;
    for (const auto& look : looks) {
        const double distance = length(origin-look.origin);
        nearest = std::min(nearest,distance);
        if (distance < radius && dot(direction,look.direction) > 0.9) ++repeats;
    }
    // Reward a new area, while allowing a fresh look from a familiar spot.
    return std::max(1.,nearest*nearest)/(1+repeats);
}

double Discovery::utility(Vec3 origin, Quat view) const {
    double gain = score(origin,view);
    if (looks.empty()) return gain;

    // Revisiting a poorly constrained patch is useful when this camera
    // adds angular coverage. Repeated views of a mature patch add little.
    for (const auto& patch : patches) {
        if (patch.diversity >= 1 || !visible(patch.surface,origin,view)) continue;
        const Vec3 ray = normalized(origin-patch.surface.point);
        const double improvement = diversity(patch.firstDirection,ray)-patch.diversity;
        if (improvement > 0) gain += improvement/patch.views;
    }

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
