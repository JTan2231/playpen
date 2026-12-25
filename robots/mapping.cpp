#include "mapping.hpp"
#include <algorithm>
#include <cmath>

namespace robots {

std::optional<std::uint64_t> GaussianMap::key(sim::Vec3 point, int face) const {
    std::uint64_t id = face;
    for (int j = 0; j < 3; ++j) {
        const double coordinate = point[j]/spacing;
        // A nearly parallel triangulation mustn't wrap into a nearby voxel.
        if (!(std::abs(coordinate) <= 32767)) return std::nullopt;
        id = (id << 16) | std::uint16_t(std::lround(coordinate));
    }
    return id;
}

Gaussian GaussianMap::splat(const Cell& c) const {
    const double size = std::sqrt(c.footprint/c.views);
    const double sigma = std::clamp(0.7*size,0.82*spacing,1.5*spacing);
    const double opacity = std::min(0.95,0.5+0.1*c.views);
    return {c.sum/c.views,normalized(c.normal),sigma,c.color,opacity};
}

std::optional<Gaussian> GaussianMap::find(sim::Vec3 point, int face) const {
    const auto id = key(point,face);
    if (!id) return std::nullopt;
    const auto it = cells.find(*id);
    if (it == cells.end() || it->second.views < minimumViews) return std::nullopt;
    return splat(it->second);
}

void GaussianMap::observe(int tick, SurfacePoint sample, Color color, double footprint,
                          std::vector<GaussianUpdate>* changes) {
    const auto id = key(sample.point,sample.face());
    if (!id) return;
    auto& c = cells[*id];
    // Count independent exposures, regardless of pixel density.
    if (c.tick == tick) return;
    std::optional<Gaussian> previous;
    if (changes && c.views >= minimumViews) previous = splat(c);
    c.tick = tick;
    c.normal += sample.normal;
    c.sum += sample.point;
    c.footprint += footprint;
    c.color = mix(c.color,color,1.0/++c.views);
    if (c.views < minimumViews) return;
    lastTick = tick;
    if (changes) changes->push_back({*id,sample.point,splat(c),previous,c.views});
}

std::vector<Gaussian> GaussianMap::splats() const {
    std::vector<Gaussian> result;
    result.reserve(cells.size());
    for (const auto& entry : cells)
        if (entry.second.views >= minimumViews) result.push_back(splat(entry.second));
    return result;
}

} // namespace robots
