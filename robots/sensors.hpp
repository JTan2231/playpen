#pragma once

#include "camera.hpp"
#include "imu.hpp"
#include "timing.hpp"

namespace robots {

inline const Stream<ImuReading> imu{"imu"};
inline const Stream<RgbFrame> camera{"camera"};

// The U082 board sits across the frame, above the rotor plane. The
// off-center lens is on the right as seen from behind the vehicle.
inline constexpr double defaultCameraAngle = 15; // Degrees down from forward.
inline CameraMount quadCameraMount(double degrees) {
    return {{0.008,-0.010,0.009}, sim::Quat::axisAngle({0,1,0},degrees*sim::pi/180)};
}

// Zero leaves a stream clean. Levels 1–100 scale linearly.
struct SensorNoise {
    static constexpr unsigned standard = 50;
    unsigned imu = 5, camera = 0;

    bool enabled() const { return imu || camera; }
};

struct SensorConfig {
    CameraMount lens{};
    unsigned seed = 1;
    SensorNoise noise{};
    int imuPeriod = 1, cameraPeriod = framePeriod; // Physics ticks per sample.
    std::size_t imuHistory = 1, cameraHistory = 1;
};

struct Sensors : Streams {
    explicit Sensors(SensorConfig config, CameraAppearance appearance = {});
    const SensorConfig& config() const { return settings; }

private:
    SensorConfig settings;
};

} // namespace robots
