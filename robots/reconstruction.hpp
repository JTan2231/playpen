#pragma once

#include "control.hpp"
#include "discovery.hpp"
#include "sensors.hpp"
#include "splat.hpp"
#include <deque>
#include <optional>
#include <unordered_map>
#include <vector>

namespace robots {

// The host works in launch-relative coordinates using the camera
// calibration and delivered sensor samples.
class RoomScan {
public:
    explicit RoomScan(CameraMount lens, const SurfaceModel& surfaces = {},
                      SurveyStart opening = SurveyStart::orbit)
        : lens(lens), navigation(surfaces,opening) {}
    // Return the timestamp of a newly reconstructed, usable keyframe.
    std::optional<int> read(const Sample<ImuReading>& motion,
                            const Sample<RgbFrame>* image);
    int frames() const { return frameCount; }
    const Discovery& discovery() const { return survey; }
    const Navigation& map() const { return navigation; }
    Viewpoint nextView(std::optional<Viewpoint> start = {}) const;
    int viewScore() const;
    int previewTick() const { return live.lastTick; }
    std::vector<Gaussian> preview() const { return live.splats(); }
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
    struct Fusion {
        struct Cell {
            sim::Vec3 sum, normal;
            Color color = 0;
            double footprint = 0;
            int tick = -1, views = 0;
        };
        explicit Fusion(double spacing) : spacing(spacing) {}
        void observe(const Patch& patch, sim::Vec3 point, int sign, double footprint);
        std::vector<Gaussian> splats() const;

        double spacing;
        int lastTick = -1;
        std::unordered_map<std::uint64_t,Cell> cells;
    };

    CameraMount lens;
    Estimate pose{localStart};
    int frameCount = 0;
    std::deque<Exposure> views;
    std::vector<Patch> patches;

    Discovery survey;
    Navigation navigation;
    static constexpr double spacing = 0.035;
    Fusion live{2*spacing};

    bool reconstruct();
    template<class F>
    void sampleSurfaces(std::size_t first, int stride, F emit) const;
};

} // namespace robots
