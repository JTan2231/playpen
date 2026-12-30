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
            if (noise) {
                const double scale = double(noise) / SensorNoise::standard;
                for (int i = 0; i < 3; ++i) {
                    reading.specificForce[i] += jitter(rng) * (0.1*scale);
                    reading.angularRate[i] += jitter(rng) * (0.003*scale);
                }
            }
            return reading;
        }, config.imuHistory);

    add(camera, config.cameraPeriod,
        [view = Camera{config.lens, std::move(appearance)}, noise = config.noise.camera,
         rng = std::minstd_rand(config.seed + 1)](const SensorInput& input) mutable {
            auto frame = view(input);
            if (noise) {
                // Split each black/white pair of 1% buckets into 100 parts.
                const unsigned threshold = 8*noise;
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
