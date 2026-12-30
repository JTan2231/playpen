#include "vehicles.hpp"
#include <algorithm>
#include <stdexcept>

namespace robots {

using namespace sim;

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
