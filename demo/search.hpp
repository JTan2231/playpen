#pragma once

#include "control.hpp"
#include <algorithm>
#include <array>
#include <vector>

namespace demo {

// Compare passes because a productive direction can disappear from
// the camera for most of a circuit and then return.
class OrbitSearch {
public:
    struct Gain {
        int samples = 0, keyframes = 0;
        double rate() const { return keyframes ? double(samples)/keyframes : 0; }
    };
    enum class Stop { none, diminishing, insufficient, limit };

    explicit OrbitSearch(double minGain = defaultMinGain) : minGain(minGain) {}

    // Count a reconstructed keyframe once, at its reference exposure.
    // Reobserving known surfaces is evidence. A missing view isn't.
    void observe(int tick, int learned) {
        const int phase = tick - elapsed();
        if (stop != Stop::none || phase < orbitStart || phase >= decisionTick) return;
        ++quarters[quarters.size()*(phase-orbitStart)/(decisionTick-orbitStart)];
        ++current.keyframes;
        current.samples += learned;
    }

    // Repeat the decision throughout the last second so the downlink can
    // deliver a fresh command. Never reconsider it during the approach.
    ScanAction command(int tick) {
        if (stop != Stop::none) return ScanAction::land;
        const int phase = tick - elapsed();
        if (phase < orbitStart && !passes.empty()) return ScanAction::repeat;
        if (phase < decisionTick) return ScanAction::survey;

        passes.push_back(current);
        constexpr int minimumViewsPerQuarter = 3;
        if (phase >= orbitEnd ||
            *std::min_element(quarters.begin(),quarters.end()) < minimumViewsPerQuarter ||
            !passes.front().samples) {
            stop = Stop::insufficient;
        } else if (passes.size() > 1 && relativeGain() <= minGain) {
            stop = Stop::diminishing;
        } else if (passes.size() >= maxOrbits) {
            stop = Stop::limit;
        }
        current = {};
        quarters = {};
        return stop == Stop::none ? ScanAction::repeat : ScanAction::land;
    }

    Stop reason() const { return stop; }
    const std::vector<Gain>& history() const { return passes; }
    double relativeGain() const {
        if (passes.empty() || stop == Stop::insufficient) return -1;
        return passes.back().rate()/passes.front().rate();
    }

private:
    double minGain;
    Stop stop = Stop::none;
    std::vector<Gain> passes;
    Gain current;
    std::array<int,4> quarters{};
    int elapsed() const { return int(passes.size())*orbitTicks; }
};

} // namespace demo
