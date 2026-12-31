#pragma once

#include "camera.hpp"
#include "splat.hpp"
#include <unordered_map>
#include <vector>

namespace robots {

// Keep discovery and viewing-angle history for confirmed Gaussian surfaces.
class Discovery {
public:
    void beginView(sim::Vec3 origin, sim::Quat view);
    void observe(const GaussianUpdate& update);
    int score(sim::Vec3 origin, sim::Quat view) const;
    double novelty(sim::Vec3 origin, sim::Quat view, double radius) const;
    double utility(sim::Vec3 origin, sim::Quat view) const;
    int learned() const { return newSamples; }
    std::size_t total() const { return seen.size(); }

private:
    struct Look { sim::Vec3 origin, direction; };
    struct Patch {
        SurfacePoint surface;
        sim::Vec3 firstDirection;
        double diversity = 0;
        int views = 0;
    };
    std::vector<Look> looks;
    std::unordered_map<std::uint64_t,std::size_t> seen;
    std::vector<Patch> patches;
    std::vector<std::size_t> recent;
    int newSamples = 0;
};

} // namespace robots
