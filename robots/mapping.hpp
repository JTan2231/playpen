#pragma once

#include "splat.hpp"
#include <unordered_map>
#include <vector>

namespace robots {

struct Observation {
    SurfacePoint surface;
    Color color;
    double area;
    bool coarse; // Also sampled at the online map's resolution.
};

// Gravity fixes roll and pitch. Rotate about the reference camera, then translate.
struct Correction {
    sim::Vec3 shift;
    double yaw = 0;
};

class GaussianMap {
public:
    GaussianMap(double spacing, int minimumViews) : spacing(spacing), minimumViews(minimumViews) {}
    Correction align(sim::Vec3 origin, const std::vector<Observation>& observations) const;
    void observe(int tick, SurfacePoint sample, Color color, double footprint,
                 std::vector<GaussianUpdate>* changes = nullptr);
    std::vector<Gaussian> splats() const;
    int tick() const { return lastTick; }

private:
    struct Cell {
        sim::Vec3 sum, normal;
        Color color = 0;
        double footprint = 0;
        int tick = -1, views = 0;
    };
    double spacing;
    int minimumViews, lastTick = -1;
    std::unordered_map<std::uint64_t,Cell> cells;

    std::optional<std::uint64_t> key(sim::Vec3 point, int face) const;
    std::optional<Gaussian> find(sim::Vec3 point, int face) const;
    Gaussian splat(const Cell& cell) const;
};

} // namespace robots
