#pragma once

#include "camera.hpp"
#include "vio.hpp"
#include "mapping.hpp"
#include <deque>
#include <optional>
#include <vector>

namespace robots {

// Rigid transform from visual-inertial odometry to the launch map.
struct MapFrame {
    sim::Vec3 offset;
    double yaw = 0;

    sim::Quat rotation() const { return sim::Quat::axisAngle({0,0,1},yaw); }
    Estimate apply(Estimate local) const;
};

// Only camera calibration, initial height and timestamped sensor samples
// enter reconstruction. All published geometry is in the launch map.
class RoomScan {
public:
    explicit RoomScan(CameraMount lens, sim::Vec3 start = {}) : lens(lens), vio(lens,start) {}
    struct Keyframe {
        int tick;
        sim::Vec3 origin;
        sim::Quat rotation;
        std::vector<GaussianUpdate> changes;
    };
    std::optional<Keyframe> read(const Sample<ImuReading>& motion,
                                 const Sample<RgbFrame>* image);
    int frames() const { return frameCount; }
    const Estimate& odometry() const { return vio.estimate(); }
    const TrackingStats& tracking() const { return vio.stats(); }
    const MapFrame& alignment() const { return frame; }
    Estimate estimate() const { return frame.apply(odometry()); }
    int previewTick() const { return live.tick(); }
    std::vector<Gaussian> preview() const { return live.splats(); }
    std::vector<Gaussian> splats() const { return model.splats(); }

private:
    struct Exposure {
        sim::Vec3 origin;
        sim::Quat rotation;
        int tick;
        RgbFrame image;
        bool keyframe;
    };
    CameraMount lens;
    VisualOdometry vio;
    MapFrame frame;
    int frameCount = 0;
    std::deque<Exposure> keyframes, closeups;
    // Tracking, navigation, discovery and the preview share the online
    // map. Keep a finer, more selective reconstruction for final display.
    GaussianMap live{0.07,2}, model{0.035,3};

    Keyframe reconstruct(const std::deque<Exposure>& views);
};

} // namespace robots
