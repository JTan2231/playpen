#pragma once

#include "control.hpp"
#include "discovery.hpp"
#include "sensors.hpp"
#include "splat.hpp"
#include <deque>
#include <optional>
#include <vector>

namespace robots {

// The host works in launch-relative coordinates using the camera
// calibration and delivered sensor samples.
class RoomScan {
public:
    explicit RoomScan(CameraMount lens, const SurfaceModel& surfaces = {})
        : lens(lens), navigation(surfaces) {}
    // Return the timestamp of a newly reconstructed, usable keyframe.
    std::optional<int> read(const Sample<ImuReading>& motion,
                            const Sample<RgbFrame>* image);
    int frames() const { return frameCount; }
    const Discovery& discovery() const { return survey; }
    const Navigation& map() const { return navigation; }
    Viewpoint nextView(std::optional<Viewpoint> start = {}) const;
    int viewScore() const;
    std::vector<Gaussian> splats() const;

private:
    struct Exposure {
        sim::Vec3 origin;
        sim::Quat rotation;
        int tick;
        RgbFrame image;
    };
    struct Patch {
        sim::Vec3 origin;
        sim::Quat rotation;
        int tick, axis;
        double level;
        Color color;
        std::vector<int> pixels;
    };

    CameraMount lens;
    Estimate pose{localStart};
    int frameCount = 0;
    std::deque<Exposure> views;
    std::vector<Patch> patches;

    Discovery survey;
    Navigation navigation;

    bool reconstruct();
    template<class F>
    void sampleSurfaces(std::size_t first, int stride, F emit) const;
};

} // namespace robots
