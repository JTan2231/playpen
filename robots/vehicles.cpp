#include "vehicles.hpp"
#include <algorithm>
#include <stdexcept>

namespace robots {

using namespace sim;

Quadcopter::Quadcopter(unsigned actuatorNoise, unsigned seed) : noise(actuatorNoise), rng(seed) {
    if (noise > 100) throw std::invalid_argument("actuator noise must be between 0 and 100");
}

Body Quadcopter::chassis(Vec3 start) {
    return Body(mass, {halfWidth, halfWidth, halfHeight}, start);
}

Vec3 Quadcopter::mount(int i) {
    return {i < 2 ? arm : -arm, i % 2 ? -arm : arm, -0.002};
}

namespace {

// Averaged motor and ESC. Kt = Ke in SI units. Inertia includes the prop.
// Use the 40 mm bench chart's 5.9 A peak as a provisional motor limit.
constexpr double motorK = 60 / (2*pi*Quadcopter::motorKv);
constexpr double inertia = 3e-8, friction = 2e-7;
constexpr double windingOhms = 0.32, currentLimit = 5.9, escEfficiency = 0.90;

double loadTorque(double speed) {
    return Quadcopter::reactionArm * Quadcopter::thrustCoeff * speed*speed + friction * speed;
}

struct Drive {
    double requested, emf, impedance;

    Drive(double speed, double target, double dt) {
        // Compensate present drag, then approach the target with an
        // estimated 15 ms time constant until voltage or current limits it.
        constexpr double speedGain = inertia / 0.015;
        requested = (loadTorque(speed) + speedGain * (target - speed)) / motorK;

        // Use mean speed over the tick for back EMF. With drag fixed at
        // the start of the tick, Vmotor = K * (w + dt/2 * dw/dt) + R * I
        // is linear in current. This includes the change in rotor energy.
        const double halfStep = dt / (2 * inertia);
        emf = motorK * (speed - halfStep * loadTorque(speed));
        impedance = windingOhms + halfStep * motorK * motorK;
    }

    double current(double voltage) const {
        if (voltage <= 0) return 0; // No active braking without electronics.
        const double drive = std::max(0.0,voltage - emf) / impedance;
        const double brake = emf / impedance; // Shorted windings at most.
        return std::clamp(requested,-std::min(currentLimit,brake),std::min(currentLimit,drive));
    }

    double watts(double voltage) const {
        // Braking dissipates energy locally. Winding current differs from
        // pack current because the ESC modulates the motor voltage.
        const double amps = std::max(0.0,current(voltage));
        return (emf + impedance * amps) * amps / escEfficiency;
    }
};

} // namespace

void Quadcopter::fly(Body& b, const Motors& targetSpeed, Battery& battery, double avionicsWatts, double dt) {
    // Vary each rotor's target by up to 0.1% per level. A stopped motor stays off.
    const double spread = 0.001 * noise;
    std::uniform_real_distribution<double> gain(1 - spread, 1 + spread);
    auto drive = [&](int i) {
        double target = targetSpeed[i];
        if (noise) target *= gain(rng);
        return Drive(speed[i],std::clamp(target,0.0,maxSpeed),dt);
    };
    const Drive drives[] = {drive(0),drive(1),drive(2),drive(3)};
    const auto supply = battery.supply(dt,[&](double voltage) {
        double watts = avionicsWatts;
        for (const auto& motor : drives) watts += motor.watts(voltage);
        return watts;
    });

    const Vec3 up = b.orientation.rotate({0,0,1});
    for (int i = 0; i < 4; ++i) {
        const double initial = speed[i];
        const double amps = drives[i].current(supply.voltage) * supply.fraction;
        const double torque = motorK * amps - friction * initial;
        const double thrust = thrustCoeff * initial*initial;
        speed[i] = std::clamp(initial + dt * (torque - reactionArm * thrust) / inertia,0.0,maxSpeed);
        angle[i] = std::remainder(angle[i] + dt*spin(i)*(initial + speed[i])/2, 2*pi);
        b.applyForce(thrust * up, b.localToWorld(mount(i)));
        // The chassis reacts to both propeller drag and rotor acceleration.
        b.applyTorque((-spin(i) * torque) * up);
    }
    b.applyForce(-drag * length(b.velocity) * b.velocity);
    b.applyTorque(-1e-5 * b.omega);
}

} // namespace robots
