#pragma once

#include "../robots/vehicles.hpp"
#include <algorithm>
#include <cstring>

namespace demo {

inline constexpr int tickRate = 240;
constexpr int ticksAt(int ms) { return (ms * tickRate + 500) / 1000; }

// Both robots use FL, FR, RL, RR order. A fault affects the same corners
// on each, with separate start ticks for launch and airborne failures.
struct Scenario {
    const char* id;
    const char* title;
    unsigned mask;
    double gain;
    int roverStart, quadStart, duration = 0; // zero lasts to the end

    bool affected(int i) const { return mask & (1u << i); }
    bool active(int tick, int start) const {
        return mask && tick >= start && (!duration || tick < start + duration);
    }

    // Scale the bounded command. A dead wheel is free to roll and a rotor
    // spins down through the normal motor response. Never change body state.
    void apply(robots::Motors& command, int tick, int start, double limit) const {
        if (!active(tick, start)) return;
        for (int i = 0; i < 4; ++i)
            if (affected(i)) command[i] = gain * std::clamp(command[i], -limit, limit);
    }
};

constexpr unsigned fl = 1, fr = 2, rl = 4, rr = 8, allMotors = fl | fr | rl | rr;
constexpr int launch = ticksAt(650), airborne = ticksAt(3200), crossing = ticksAt(18000);
inline constexpr Scenario scenarios[] = {
    {"healthy",  "HEALTHY REFERENCE",           0,         1,   0,        0},
    {"weak",     "FRONT LEFT AT 80%",           fl,        0.8, launch,   launch},
    {"short",    "FRONT LEFT OFF 400 MS",       fl,        0,   launch,   airborne, ticksAt(400)},
    {"long",     "FRONT LEFT OFF 600 MS",       fl,        0,   launch,   airborne, ticksAt(600)},
    {"single",   "FRONT LEFT OFF",              fl,        0,   launch,   airborne},
    {"left",     "BOTH LEFT MOTORS OFF",        fl | rl,   0,   launch,   airborne},
    {"diagonal", "FRONT LEFT / REAR RIGHT OFF", fl | rr,   0,   launch,   airborne},
    {"blackout", "ALL MOTORS OFF AT 18 S",      allMotors, 0,   crossing, crossing}
};

inline const Scenario* findScenario(const char* id) {
    for (const auto& scenario : scenarios)
        if (std::strcmp(id, scenario.id) == 0) return &scenario;
    return nullptr;
}

} // namespace demo
