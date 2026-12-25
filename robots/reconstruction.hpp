#pragma once

#include "camera.hpp"
#include "imu.hpp"
#include "splat.hpp"
#include <deque>
#include <optional>
#include <unordered_map>
#include <vector>

namespace robots {

// The initial IMU pose defines the coordinate frame. Only camera calibration
// and timestamped sensor samples enter reconstruction.
class RoomScan {
public:
    explicit RoomScan(CameraMount lens) : lens(lens) {}
    struct Keyframe {
        int tick;
        sim::Vec3 origin;
        sim::Quat rotation;
        std::vector<SurfacePoint> points;
    };
    std::optional<Keyframe> read(const Sample<ImuReading>& motion,
                                 const Sample<RgbFrame>* image);
    int frames() const { return frameCount; }
    const Estimate& estimate() const { return pose; }
    int previewTick() const { return live.lastTick; }
    std::vector<Gaussian> preview() const { return live.splats(); }
    std::vector<Gaussian> splats() const { return model.splats(); }

private:
    struct Exposure {
        sim::Vec3 origin;
        sim::Quat rotation;
        int tick;
        RgbFrame image;
    };
    struct Fusion {
        struct Cell {
            sim::Vec3 sum, normal;
            Color color = 0;
            double footprint = 0;
            int tick = -1, views = 0;
        };
        explicit Fusion(double spacing) : spacing(spacing) {}
        bool observe(int tick, SurfacePoint sample, Color color, double footprint);
        std::vector<Gaussian> splats() const;

        double spacing;
        int lastTick = -1;
        std::unordered_map<std::uint64_t,Cell> cells;
    };

    CameraMount lens;
    Estimate pose{};
    int frameCount = 0;
    std::deque<Exposure> views;
    static constexpr double spacing = 0.035;
    Fusion model{spacing}, live{2*spacing};

    Keyframe reconstruct();
};

} // namespace robots
