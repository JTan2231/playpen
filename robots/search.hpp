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
    // not reduce the rate, even when they span several flight passes.
    static constexpr int groupSize = passTicks/legTicks;
    struct Gain {
        int candidates = 0, visits = 0;
        double rate() const { return visits ? double(candidates)/visits : 0; }
    };
    enum class Stop { none, diminishing, exhausted };

    explicit SurveySearch(double minGain = defaultMinGain) : minGain(minGain) {}
    std::optional<Viewpoint> nextView(Viewpoint start, const CameraMount& lens,
                                      const Navigation& map, const Discovery& discovery);
    Stop reason() const { return stop; }
    const std::vector<Gain>& history() const { return groups; }
    double relativeGain() const { return lastGain; }
    int available() const { return pending; }
    int generated() const { return added; }
    int total() const { return int(candidates.size()); }

private:
    struct Candidate {
        sim::Vec3 opening;
        std::optional<Navigation::Route> route{};
        std::vector<sim::Vec3> approach{};
        std::optional<sim::Vec3> inspected{}; // Actual edge at arrival, if visited.
        int generated = 0;
    };
    std::vector<Candidate> candidates;
    int target = -1, pending = 0, added = 0;
    int sinceVisit = 0;

    double minGain, lastGain = -1;
    Stop stop = Stop::none;
    std::vector<Gain> groups;
    void recordVisit();
    void refresh(const std::vector<Navigation::Route>& routes);
};

} // namespace robots
