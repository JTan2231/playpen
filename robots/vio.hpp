#pragma once

#include "features.hpp"
#include "imu.hpp"
#include <array>
#include <map>

namespace robots {

// Diagnostics for the most recent exposure. Only completed tracks can
// contribute a measurement, so some frames have no visual update.
struct TrackingStats {
    int tracked = 0, accepted = 0;
    double pixelRms = 0, positionSigma = 0, angleSigma = 0; // pixels, m, rad
};

// Multi-State Constraint Kalman Filter (Mourikis and Roumeliotis, 2007).
// A track constrains the recent body poses without retaining a landmark.
class VisualOdometry {
public:
    VisualOdometry(CameraMount lens, sim::Vec3 start);
    void predict(const Sample<ImuReading>& motion);
    bool observe(const Sample<RgbFrame>& image);
    // Apply the most recent visual update once to a buffered exposure.
    void refine(int tick, sim::Vec3& origin, sim::Quat& orientation) const;
    const Estimate& estimate() const { return state; }
    const TrackingStats& stats() const { return tracking; }

private:
    // Local-frame position, velocity and small left rotation errors, then
    // body-frame accelerometer and gyro bias errors. Each exposure adds a
    // copy of position and orientation with all their cross-covariances.
    static constexpr int p = 0, v = 3, angle = 6, accel = 9, gyro = 12;
    static constexpr int base = 15, window = 8, size = base + 6*window;
    using Row = std::array<double,size>;
    std::array<Row,size> covariance{};
    struct Pose {
        sim::Vec3 position;
        sim::Quat orientation;
        int tick = 0;
    };
    struct Track {
        std::array<sim::Vec3,window> rays;
        int count = 0, tick = -1;
    };
    CameraMount lens;
    Estimate state;
    sim::Vec3 accelBias, gyroBias;
    double forceVariance = 0.02*0.02, rateVariance = 0.0006*0.0006;
    int stationary = 0;
    std::array<Pose,window> poses, corrections;
    int count = 0;
    FeatureTracker tracker;
    std::map<unsigned,Track> tracks;
    TrackingStats tracking;

    int dimension() const { return base + 6*count; }
    void clonePose();
    void constrain(const Track& track, int first, Row& delta);
    void correct(const Row& h, double residual, double variance, Row& delta);
    void inject(const Row& delta);
};

} // namespace robots
