#pragma once

#include "survey.hpp"
#include "camera.hpp"
#include <vector>

namespace robots {

// Known surface colors and a height bound for low obstacles. These are
// recognition cues only, without any obstacle or wall positions.
struct SurfaceModel {
    std::vector<std::uint32_t> floor, low;
    double maxHeight = 0;
};

// The host maps free space from the camera poses and RGB frames used for reconstruction.
class Navigation {
public:
    Navigation() = default;
    explicit Navigation(const SurfaceModel& model, SurveyStart opening = SurveyStart::orbit)
        : surfaces(model), knownCorridor(opening == SurveyStart::orbit) {}
    void observe(sim::Vec3 origin, sim::Quat view, const RgbFrame& image);
    bool empty() const { return cells.empty(); }
    bool clear(sim::Vec3 a, sim::Vec3 b) const;
    struct Route {
        sim::Vec3 step, goal, direction;
        double weight;
    };
    std::vector<Route> routes(sim::Vec3 start) const;

private:
    enum Cell : unsigned char { unknown, open, occluded };
    SurfaceModel surfaces;
    bool knownCorridor = true;
    std::vector<Cell> cells;
    bool fits(int index) const;
    double frontier(int index, sim::Vec3& direction) const;
};

} // namespace robots
