#include "sensors.hpp"
#include <algorithm>
#include <random>
#include <stdexcept>
#include <utility>

namespace robots {

static double jitter(std::minstd_rand& rng) {
    return 2.0 * rng() / (rng.max() + 1.0) - 1.0;
}

Sensors::Sensors(SensorConfig config, CameraAppearance appearance) : settings(config) {
    if (config.noise.imu > 100 || config.noise.camera > 100)
        throw std::invalid_argument("sensor noise must be between 0 and 100");

    // Each source owns its calibration and random sequence. Copies can
    // advance independently even after the original robot is gone.
    add(imu, config.imuPeriod,
        [unit = Imu{}, noise = config.noise.imu, rng = std::minstd_rand(config.seed)]
        (const SensorInput& input) mutable {
            auto reading = unit(input);
            const auto fault = input.fault;
            const auto level = fault == SensorFault::noise ? SensorNoise::standard : noise;
            if (fault == SensorFault::bias) {
                reading.specificForce += {0.007, -0.003, 0.004}; // m/s^2
                reading.angularRate.z += 0.01; // rad/s
            } else if (level || fault == SensorFault::spikes) {
                const bool spike = fault == SensorFault::spikes;
                const double scale = double(level) / SensorNoise::standard;
                for (int i = 0; i < 3; ++i) {
                    reading.specificForce[i] += jitter(rng) * (spike ? 10.0 : 0.1*scale);
                    reading.angularRate[i] += jitter(rng) * (spike ? 0.25 : 0.003*scale);
                }
            }
            return reading;
        }, config.imuHistory);

    add(camera, config.cameraPeriod,
        [view = Camera{config.lens, std::move(appearance)}, noise = config.noise.camera,
         rng = std::minstd_rand(config.seed + 1)](const SensorInput& input) mutable {
            auto frame = view(input);
            const auto fault = input.fault;
            const auto level = fault == SensorFault::noise ? SensorNoise::standard : noise;
            if (level || fault == SensorFault::spikes) {
                // Split each black/white pair of 1% buckets into 100 parts.
                // This retains the same corrupted pixels at 8% and during 70% spikes.
                const unsigned threshold = fault == SensorFault::spikes ? 3500 : 8*level;
                for (std::size_t i = 0; i < frame.pixels.size(); i += 3) {
                    const unsigned r = rng() % 10000;
                    const unsigned rank = (r%100 / 2)*100 + r/100;
                    if (rank < threshold) std::fill_n(frame.pixels.data() + i, 3, r % 2 ? 255 : 0);
                }
            }
            return frame;
        }, config.cameraHistory);
}

} // namespace robots
