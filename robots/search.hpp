#pragma once

#include "discovery.hpp"
#include "navigation.hpp"
#include <optional>
#include <vector>

namespace robots {

// A candidate identifies an opening, not a waypoint on the way to it.
// Keep its location for the whole flight, but only fly a freshly checked route.
class SurveySearch {
public:
    // Compare equal numbers of investigations. Long approaches should
    // not reduce the rate, even when they span several flight legs.
    static constexpr int groupSize = 6;
    struct Gain {
        int candidates = 0, visits = 0;
        double rate() const { return visits ? double(candidates)/visits : 0; }
    };
    enum class Stop { none, diminishing, exhausted, reserve };

    explicit SurveySearch(double minGain = defaultMinGain) : minGain(minGain) {}
    std::optional<Viewpoint> nextView(int tick, Viewpoint start, const CameraMount& lens,
                                      const Navigation& map, const Discovery& discovery);
    Stop reason() const { return stop; }
    const std::vector<Gain>& history() const { return groups; }
    double relativeGain() const { return lastGain; }
    int available() const { return pending; }
    int generated() const { return added; }
    int total() const { return int(candidates.size()); }

private:
    struct Candidate {
        sim::Vec3 opening, direction;
        std::optional<Navigation::Route> route{};
        std::vector<sim::Vec3> approach{};
        std::optional<sim::Vec3> inspected{}; // Actual edge at arrival, if visited.
        int generated = 0;
        bool shifted = false;
    };
    std::vector<Candidate> candidates;
    int target = -1, pending = 0, added = 0;
    int sinceVisit = 0;

    double minGain, lastGain = -1;
    Stop stop = Stop::none;
    std::vector<Gain> groups;
    void recordVisit();
    void refresh(const Navigation& map, sim::Vec3 start);
};

} // namespace robots
