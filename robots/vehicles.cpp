#include "vehicles.hpp"
#include <algorithm>
#include <stdexcept>

namespace robots {

using namespace sim;

Body Rover::chassis(Vec3 start) {
    return Body(16, {0.51, 0.388, 0.13}, start);
}

Vec3 Rover::mount(int i) {
    return {i < 2 ? axle : -axle, i % 2 ? -track : track, 0};
}

// Ray suspension on horizontal box tops. Walls and the underbody are
// handled independently by the rigid-body solver.
struct Ground { double gap = Rover::travel + Rover::radius, friction = 0; };

static Ground groundBelow(Vec3 p, const std::vector<Box>& terrain) {
    Ground hit;
    for (const Box& box : terrain) {
        const Vec3 offset = p - box.center;
        const double gap = offset.z - box.half.z;
        if (gap >= 0 && gap < hit.gap && std::abs(offset.x) <= box.half.x &&
            std::abs(offset.y) <= box.half.y) hit = {gap, box.friction};
    }
    return hit;
}

void Rover::drive(Body& b, const std::vector<Box>& terrain, const Motors& torque,
                  double steering, double dt) {
    constexpr double wheelInertia = 0.012, spring = 785, damper = 73;
    const double turn = std::tan(std::clamp(steering, -maxSteering, maxSteering));
    for (int i = 0; i < 4; ++i) {
        Wheel& w = wheels[i];
        const Vec3 m = mount(i);
        // The inside front wheel steers through a larger angle (Ackermann).
        w.steer = i < 2 ? std::atan(turn / (1 - m.y * turn / (2*axle))) : 0;
        w.speed += dt * (std::clamp(torque[i], -maxTorque, maxTorque) - 0.004*w.speed) / wheelInertia;

        const Vec3 hub = b.localToWorld(m);
        const auto [gap, friction] = groundBelow(hub, terrain);
        w.extension = std::clamp(gap - radius, 0.0, travel);
        if (gap < travel + radius && b.orientation.rotate({0,0,1}).z > 0) {
            const Vec3 contact = hub - Vec3{0, 0, gap};
            const Vec3 velocity = b.pointVelocity(contact);
            const double load = std::max(0.0, spring*(travel - w.extension) - damper*velocity.z);
            Vec3 forward = b.orientation.rotate({std::cos(w.steer), std::sin(w.steer), 0});
            forward.z = 0;
            forward = normalized(forward);
            const Vec3 side{-forward.y, forward.x, 0};

            // Solve end-of-step wheel slip including the tire's reaction torque.
            // The friction circle shares grip between driving and cornering.
            const double slip = radius*w.speed - dot(velocity, forward);
            double longitudinal = slip / (1.0/170 + dt*radius*radius/wheelInertia);
            double lateral = -220 * dot(velocity, side);
            const double demand = std::sqrt(longitudinal*longitudinal + lateral*lateral);
            const double grip = friction * load;
            if (demand > grip) {
                longitudinal *= grip / demand;
                lateral *= grip / demand;
            }
            b.applyForce(longitudinal*forward + lateral*side + Vec3{0,0,load}, contact);
            w.speed -= dt * radius * longitudinal / wheelInertia;
        }
        w.angle = std::remainder(w.angle + dt*w.speed, 2*pi);
    }
    b.applyForce(-0.35 * length(b.velocity) * b.velocity);
}

Quadcopter::Quadcopter(unsigned actuatorNoise, unsigned seed) : noise(actuatorNoise), rng(seed) {
    if (noise > 100) throw std::invalid_argument("actuator noise must be between 0 and 100");
}

Body Quadcopter::chassis(Vec3 start) {
    return Body(mass, {0.39, 0.39, halfHeight}, start);
}

Vec3 Quadcopter::mount(int i) {
    return {i < 2 ? arm : -arm, i % 2 ? -arm : arm, 0.06};
}

void Quadcopter::fly(Body& b, const Motors& targetSpeed, double dt) {
    const Vec3 up = b.orientation.rotate({0,0,1});
    const double response = 1 - std::exp(-dt / 0.045);
    // Vary each rotor's target by up to 0.1% per level. A stopped motor stays off.
    const double spread = 0.001 * noise;
    std::uniform_real_distribution<double> gain(1 - spread, 1 + spread);
    for (int i = 0; i < 4; ++i) {
        double target = targetSpeed[i];
        if (noise) target *= gain(rng);
        speed[i] += response * (std::clamp(target, 0.0, maxSpeed) - speed[i]);
        angle[i] = std::remainder(angle[i] + dt*spin(i)*speed[i], 2*pi);
        const double thrust = thrustCoeff * speed[i]*speed[i];
        b.applyForce(thrust * up, b.localToWorld(mount(i)));
        b.applyTorque((-spin(i) * reactionArm * thrust) * up);
    }
    b.applyForce(-drag * length(b.velocity) * b.velocity);
    b.applyTorque(-0.035 * b.omega);
}

} // namespace robots
