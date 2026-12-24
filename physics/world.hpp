#pragma once

#include "contacts.hpp"
#include <vector>

namespace sim {

struct World {
    Vec3 gravity{0, 0, -9.81};
    std::vector<Body> bodies;
    std::vector<Box> obstacles;

    // Accumulate external forces before stepping. All units are SI.
    void step(double dt) {
        for (Body& b : bodies) b.integrateForces(gravity, dt);
        solver.solve(bodies.data(), static_cast<int>(bodies.size()),
                     obstacles.data(), static_cast<int>(obstacles.size()), dt);
        for (Body& b : bodies) b.integratePose(dt);
    }

private:
    ContactSolver solver;
};

} // namespace sim
