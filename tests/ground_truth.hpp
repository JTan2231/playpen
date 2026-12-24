#pragma once

#include "../demo/indoor.hpp"
#include "../robots/splat.hpp"
#include <limits>
#include <vector>

namespace demo {

using robots::Gaussian;

struct SurfaceCoverage {
    double covered = 0, area = 0; // Square metres.
    double fraction() const { return area > 0 ? covered/area : 0; }
};

struct Completeness {
    SurfaceCoverage floor, walls, ceiling, cartons;
    SurfaceCoverage total() const;
    double precision = 0;
};

// Test-only evaluation against the simulator geometry after the flight.
// Optionally measure coverage of just the first spaceCount spaces. Precision
// always checks the whole scan, including glimpses through doorways.
Completeness measureCompleteness(const IndoorLayout& indoor, const std::vector<sim::Box>& obstacles,
                                 const std::vector<Gaussian>& splats,
                                 std::size_t spaceCount = std::numeric_limits<std::size_t>::max());

} // namespace demo
