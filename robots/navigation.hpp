#pragma once

#include "camera.hpp"
#include "splat.hpp"
#include "survey.hpp"
#include <unordered_map>
#include <vector>

namespace robots {

// The occupied layer mirrors the online Gaussian map. Only observations
// made from a specific camera pose and the flown path establish free space.
class Navigation {
public:
    static constexpr double resolution = 0.125;
    static constexpr int margin = 5; // 0.625 m for rotor reach and tracking error.
    enum class Occupancy { unknown, blocked, margin, clear, flown };
    Occupancy occupancy(sim::Vec3 point) const;
    // Returns the current cell center at survey height, if in the flight band.
    std::optional<sim::Vec3> track(sim::Vec3 position);
    void missed(sim::Vec3 position, sim::Vec3 target);
    void observe(int tick, sim::Vec3 origin, const std::vector<GaussianUpdate>& changes);
    void view(sim::Vec3 origin, sim::Quat rotation, const RgbFrame& image);
    double minimumTravel() const { return calibrated ? 2*resolution : minTravel; }
    bool mappedFloor() const { return calibrated; }
    bool advances(sim::Vec3 point, sim::Vec3 direction) const;
    int extraClearance(sim::Vec3 point) const; // In cells, capped at margin.
    bool clear(sim::Vec3 a, sim::Vec3 b) const;
    struct Route {
        sim::Vec3 step, goal, direction;
        double weight;
        sim::Vec3 opening() const;
    };
    std::vector<Route> routes(sim::Vec3 start) const;
    std::vector<sim::Vec3> pathHome(sim::Vec3 start) const;

private:
    struct Cell {
        int obstacles = 0, walls = 0, hits = 0;
        unsigned char views = 0, rays = 0, ground = 0;
        bool flown = false, endpoint = false;
        bool rejected = false, floor = false;
        bool verifiedPath = false; // Swept after floor calibration.

        // Four dense observations can resolve ambiguous splat margins.
        // Direct hits in the flight band and missed legs are stronger
        // evidence. Keep the measured path through the calibrated map.
        bool barrier() const { return rejected || (!verifiedPath && hits >= 12); }
        bool blocked() const {
            return barrier() || (!verifiedPath && ground < 4 && (obstacles >= 2 || (walls >= 3 && !flown)));
        }
        bool open() const { return !blocked() && (flown || views >= 2 || ground >= 2); }
    };
    std::vector<Cell> cells;
    struct Material {
        int samples = 0, floor = 0, highOrVertical = 0;
        double highest = 0;
    };
    std::unordered_map<Color,Material> materials;
    bool calibrated = false;
    int lastTick = -1;
    void project(const Gaussian& g, int views, int change);
    void trace(sim::Vec3 origin, sim::Vec3 hit, std::vector<int>& touched, bool ground = false);
    bool fits(int index) const;
    int frontier(int index, int step) const;
};

} // namespace robots
