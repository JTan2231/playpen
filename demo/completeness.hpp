#pragma once

#include "splat.hpp"
#include "../physics/body.hpp"
#include <vector>

namespace demo {

struct SurfaceCoverage {
    double covered = 0, area = 0; // Square metres.
    double fraction() const { return area > 0 ? covered/area : 0; }
};

struct Completeness {
    SurfaceCoverage floor, walls, ceiling, cartons;
    SurfaceCoverage total() const;
    double precision = 0;
};

// Offline evaluation against the simulator's room, after reconstruction.
Completeness measureCompleteness(const std::vector<sim::Box>& obstacles,
                                 const std::vector<Gaussian>& splats);

} // namespace demo
