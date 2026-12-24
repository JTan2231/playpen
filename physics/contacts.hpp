#pragma once

#include "body.hpp"
#include <vector>

namespace sim {

// Reuse the solver across steps. Its scratch buffer grows with peak contact count.
class ContactSolver {
public:
    // Call after integrating forces and before integrating poses.
    void solve(Body* bodies, int count, const Box* obstacles, int obstacleCount, double dt);

private:
    struct Shape;
    struct Contact {
        Body *a, *b;
        Vec3 point, normal;
        double friction, target = 0, normalMass = 0, normalImpulse = 0;
        Vec3 tangentImpulse{};

        Vec3 velocity() const;
        double inverseMass(Vec3 direction) const;
        void apply(Vec3 impulse);
        void resolve();
    };

    void collide(const Shape& a, const Shape& b, double dt);
    std::vector<Contact> contacts;
};

} // namespace sim
