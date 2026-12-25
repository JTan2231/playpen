#pragma once

#include "survey.hpp"
#include <algorithm>
#include <array>
#include <vector>

namespace robots {

// Compare equal time windows of moving flight. Turning in place provides
// floor visibility for navigation but too little parallax for reconstruction.
class SurveySearch {
public:
    struct Gain {
        int samples = 0, keyframes = 0;
        double rate() const { return keyframes ? double(samples)/keyframes : 0; }
    };
    enum class Stop { none, diminishing, insufficient };

    explicit SurveySearch(double minGain = defaultMinGain, SurveyStart opening = SurveyStart::orbit)
        : minGain(minGain), delay(opening == SurveyStart::panorama ? passTicks : 0) {}

    // Count a reconstructed keyframe once, at its reference exposure.
    // Reobserving known surfaces is evidence. A missing view isn't.
    void observe(int tick, int learned) {
        const int phase = tick - elapsed();
        if (stop != Stop::none || phase < orbitStart || phase >= decisionTick) return;
        ++quarters[quarters.size()*(phase-orbitStart)/(decisionTick-orbitStart)];
        ++current.keyframes;
        current.samples += learned;
    }

    // Close each pass once, leaving time to plan the next leg.
    void update(int tick) {
        const int phase = tick - elapsed();
        if (stop != Stop::none || phase < decisionTick) return;

        passes.push_back(current);
        constexpr int minimumViewsPerQuarter = 3;
        if (phase >= orbitEnd ||
            *std::min_element(quarters.begin(),quarters.end()) < minimumViewsPerQuarter ||
            !passes.front().samples) {
            stop = Stop::insufficient;
        } else if (passes.size() > 1 && relativeGain() <= minGain) {
            stop = Stop::diminishing;
        }
        current = {};
        quarters = {};
    }

    Stop reason() const { return stop; }
    const std::vector<Gain>& history() const { return passes; }
    double relativeGain() const {
        if (passes.empty() || stop == Stop::insufficient) return -1;
        return passes.back().rate()/passes.front().rate();
    }

private:
    double minGain;
    int delay;
    Stop stop = Stop::none;
    std::vector<Gain> passes;
    Gain current;
    std::array<int,4> quarters{};
    int elapsed() const { return delay + int(passes.size())*passTicks; }
};

} // namespace robots
