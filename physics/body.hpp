#pragma once

#include "math.hpp"

namespace sim {

struct Box {
    Vec3 center, half;
    double friction = 0.75;
    double restitution = 0;
};

struct Body {
    Vec3 position, velocity, omega;
    Quat orientation;
    Vec3 half;
    double invMass;
    double friction = 0.6, restitution = 0;

    // Mass and half-extents must be positive. Principal axes follow the box.
    Body(double mass = 1, Vec3 halfExtents = {0.5, 0.5, 0.5}, Vec3 start = {})
        : position(start), half(halfExtents), invMass(1 / mass) {
        const Vec3 h2 = product(half, half);
        inertia = (mass / 3) * Vec3{h2.y+h2.z, h2.x+h2.z, h2.x+h2.y};
        inverse = {1/inertia.x, 1/inertia.y, 1/inertia.z};
    }

    Vec3 localToWorld(Vec3 p) const { return position + orientation.rotate(p); }
    Vec3 pointVelocity(Vec3 p) const { return velocity + cross(omega, p - position); }
    Vec3 invInertia(Vec3 v) const {
        return orientation.rotate(product(inverse, orientation.inverseRotate(v)));
    }
    void applyForce(Vec3 f) { force += f; }
    void applyTorque(Vec3 t) { torque += t; }
    void applyForce(Vec3 f, Vec3 p) {
        force += f;
        torque += cross(p - position, f);
    }
    void applyImpulse(Vec3 impulse, Vec3 p) {
        velocity += invMass * impulse;
        omega += invInertia(cross(p - position, impulse));
    }

    void integrateForces(Vec3 gravity, double dt) {
        velocity += (gravity + invMass * force) * dt;
        omega += invInertia(torque) * dt;
        force = torque = {};
    }
    void integratePose(double dt) {
        position += velocity * dt;
        // Reorient the inertia tensor while conserving world angular momentum.
        const Vec3 momentum = orientation.rotate(product(inertia, orientation.inverseRotate(omega)));
        orientation.advance(omega, dt);
        omega = invInertia(momentum);
    }

private:
    Vec3 inertia, inverse, force, torque;
};

} // namespace sim
