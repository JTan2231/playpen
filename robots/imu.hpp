#pragma once

#include "streams.hpp"
#include "timing.hpp"

namespace robots {

// Ideal six-axis IMU at the center of mass. Both vectors use body axes.
struct ImuReading {
    sim::Vec3 specificForce; // m/s^2, +9.81 on Z when upright at rest
    sim::Vec3 angularRate;   // rad/s
};

// Dead reckoning in a local frame, initially stationary and level.
struct Estimate {
    static constexpr sim::Vec3 gravity{0,0,-9.81};
    sim::Vec3 position, velocity{};
    sim::Quat orientation{};
    int tick = 0, frameTick = -1;

    void update(const Sample<ImuReading>& sample) {
        if (sample.tick <= tick) return;
        const double dt = double(sample.tick - tick) / tickRate;
        tick = sample.tick;
        // Integrate the full rotation over the measurement interval in body axes.
        const auto rate = sample.value.angularRate;
        orientation = orientation * sim::Quat::axisAngle(normalized(rate),length(rate)*dt);
        velocity += (orientation.rotate(sample.value.specificForce) + gravity) * dt;
        position += velocity * dt;
    }
};

class Imu {
public:
    ImuReading operator()(const SensorInput& input) {
        const auto& b = input.world.bodies.at(input.body);
        const auto q = b.orientation;
        // At startup no velocity interval is available. Assume zero acceleration.
        sim::Vec3 acceleration{};
        auto rate = q.inverseRotate(b.omega);
        if (previousTick >= 0) {
            const double elapsed = (input.tick - previousTick) * input.dt;
            acceleration = (b.velocity - previousVelocity) / elapsed;
            // Measure the rotation over the same interval, taking the short arc.
            auto delta = sim::Quat{previousOrientation.w, -previousOrientation.v} * q;
            if (delta.w < 0) delta = {-delta.w, -delta.v};
            const double angle = 2 * std::atan2(sim::length(delta.v), delta.w);
            rate = sim::normalized(delta.v) * (angle / elapsed);
        }
        previousTick = input.tick;
        previousVelocity = b.velocity;
        previousOrientation = q;
        return {q.inverseRotate(acceleration - input.world.gravity), rate};
    }

private:
    int previousTick = -1;
    sim::Vec3 previousVelocity;
    sim::Quat previousOrientation;
};

} // namespace robots
