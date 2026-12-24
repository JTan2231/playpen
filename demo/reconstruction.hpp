#pragma once

#include "control.hpp"
#include "splat.hpp"
#include <array>
#include <deque>
#include <vector>

namespace demo {

// The host knows the launch pose, camera calibration and nominal circuit.
class RoomScan {
public:
    explicit RoomScan(double degrees) : lens(roomLens(degrees)) {}
    void read(const robots::Sample<robots::ImuReading>& motion,
              const robots::Sample<robots::RgbFrame>* image);
    int frames() const { return frameCount; }
    ScanHint hint();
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

    // Survey the orbit plus one cruise height on each side. No room
    // dimensions, obstacles or depth measurements are known to the host.
    static constexpr double tile = 0.25;
    static constexpr int nx = int((roomHeight-roomPad.x)/tile)+1;
    static constexpr int ny = int((roomHeight+roomRadiusY)/tile)+1;
    struct Tile { int tick = -1, views = 0; };
    std::array<Tile,4*nx*ny> coverage{};
    std::size_t nextPatch = 0;

    void observe(const Patch& patch);
    int gain(sim::Vec3 origin, sim::Quat view) const;
    void reconstruct();
};

} // namespace demo
