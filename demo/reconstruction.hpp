#pragma once

#include "control.hpp"
#include "splat.hpp"
#include <deque>
#include <vector>

namespace demo {

// Only the launch pose and camera calibration are known in advance.
class RoomScan {
public:
    explicit RoomScan(double degrees) : lens(roomLens(degrees)) {}
    void read(const robots::Sample<robots::ImuReading>& motion,
              const robots::Sample<robots::RgbFrame>* image);
    int frames() const { return frameCount; }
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
    Estimate pose{roomStart};
    int frameCount = 0;
    std::deque<Exposure> views;
    std::vector<Patch> patches;

    void reconstruct();
};

} // namespace demo
