#pragma once

#include "control.hpp"
#include "discovery.hpp"
#include "splat.hpp"
#include <deque>
#include <vector>

namespace demo {

struct ScanPlan {
    ScanHint hint;
    int score;
};

// The host works in launch-relative coordinates using the camera
// calibration, nominal flight plan and delivered sensor samples.
class RoomScan {
public:
    explicit RoomScan(double degrees) : lens(roomLens(degrees)) {}
    // Return the timestamp of a newly reconstructed, usable keyframe.
    std::optional<int> read(const robots::Sample<robots::ImuReading>& motion,
                            const robots::Sample<robots::RgbFrame>* image);
    int frames() const { return frameCount; }
    const Discovery& discovery() const { return survey; }
    ScanPlan plan() const;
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

    bool reconstruct();
    template<class F>
    void sampleSurfaces(std::size_t first, int stride, F emit) const;
};

} // namespace demo
