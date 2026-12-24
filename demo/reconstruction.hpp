#pragma once

#include "control.hpp"
#include "discovery.hpp"
#include "splat.hpp"
#include <deque>
#include <vector>

namespace demo {

// The host works in launch-relative coordinates using the camera
// calibration and delivered sensor samples.
class RoomScan {
public:
    explicit RoomScan(double degrees) : lens(roomLens(degrees)) {}
    // Return the timestamp of a newly reconstructed, usable keyframe.
    std::optional<int> read(const robots::Sample<robots::ImuReading>& motion,
                            const robots::Sample<robots::RgbFrame>* image,
                            const robots::Sample<robots::LidarScan>* ranges = nullptr);
    int frames() const { return frameCount; }
    const Discovery& discovery() const { return survey; }
    Viewpoint nextView(std::optional<Viewpoint> start = {}) const;
    int viewScore() const;
    std::vector<Gaussian> splats() const;

private:
    struct Exposure {
        sim::Vec3 origin;
        sim::Quat rotation;
        int tick;
        robots::RgbFrame image;
    };
    struct Patch {
        sim::Vec3 origin;
        sim::Quat rotation;
        int tick, axis;
        double level;
        Color color;
        std::vector<int> pixels;
    };

    robots::CameraMount lens;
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

} // namespace demo
