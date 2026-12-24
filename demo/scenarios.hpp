#pragma once

#include "../robots/vehicles.hpp"
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <optional>

namespace demo {

inline constexpr int tickRate = 240;
inline constexpr int framePeriod = tickRate / 15;
constexpr int ticksAt(int ms) { return (ms * tickRate + 500) / 1000; }

enum class SensorFault { none, noise, spikes, bias, offline };

struct WifiSettings {
    unsigned quadNetwork = 1, hostNetwork = 1; // Zero disconnects an endpoint.
    bool publishCamera = true, publishImu = true;
    int mbps = 150; // Effective payload rate.

    bool connected() const { return quadNetwork && quadNetwork == hostNetwork; }
};

struct NetworkStats {
    int camera = 0, imu = 0, dropped = 0, feedback = 0;
    int discovery = 0; // Host telemetry only, never part of the reply.
    double lastGain = -1; // Relative to the first orbit, when available.
};

inline constexpr double defaultMinGain = 0.05;

// Zero leaves a stream clean. Levels 1–100 scale linearly, with 50
// matching the IMU and camera in the noisy course scenario.
struct SensorNoise {
    static constexpr unsigned standard = 50;
    unsigned imu = 0, camera = 0;

    bool enabled() const { return imu || camera; }
};

struct Room {
    std::uint32_t seed = 1;
    double cameraAngle = 45; // Degrees down from body forward.
    WifiSettings wifi{};
    bool guided = false;
    double minGain = defaultMinGain;
    unsigned spaces = 0; // Zero draws a random total, including the two rooms and connecting hall.
    SensorNoise noise{};
    static constexpr unsigned minSpaces = 3, maxSpaces = 12;
    static constexpr double maxSpaceSide = 8; // Metres along either floor axis.
};

// Both robots use FL, FR, RL, RR motor order. Sensor faults leave the
// motor mask empty and affect the observations sent to the controllers.
struct Scenario {
    const char* id;
    const char* title;
    unsigned mask;
    double gain;
    int roverStart, quadStart, duration = 0; // zero lasts to the end
    SensorFault sensor = SensorFault::none;
    std::optional<Room> room = std::nullopt;

    bool hasFault() const { return mask || sensor != SensorFault::none; }
    bool affected(int i) const { return mask & (1u << i); }
    bool active(int tick, int start) const {
        if (!hasFault() || tick < start) return false;
        if (sensor == SensorFault::spikes) return (tick - start) % tickRate < duration;
        return !duration || tick < start + duration;
    }

    // Scale the bounded command. A dead wheel is free to roll and a rotor
    // spins down through the normal motor response. Never change body state.
    void apply(robots::Motors& command, int tick, int start, double limit) const {
        if (!mask || !active(tick, start)) return;
        for (int i = 0; i < 4; ++i)
            if (affected(i)) command[i] = gain * std::clamp(command[i], -limit, limit);
    }
};

constexpr Scenario sensorCase(const char* id, const char* title, SensorFault fault,
                              int start = 0, int duration = 0) {
    return {id, title, 0, 1, start, start, duration, fault};
}

constexpr unsigned fl = 1, fr = 2, rl = 4, rr = 8, allMotors = fl | fr | rl | rr;
constexpr int launch = ticksAt(650), airborne = ticksAt(3200), crossing = ticksAt(18000);
constexpr int outage = ticksAt(3600); // Mid-turn on the rover, accelerating away from the pad on the quad.
inline constexpr Scenario scenarios[] = {
    {"healthy",  "HEALTHY REFERENCE",           0,         1,   0,        0},
    {"weak",     "FRONT LEFT AT 80%",           fl,        0.8, launch,   launch},
    {"short",    "FRONT LEFT OFF 400 MS",       fl,        0,   launch,   airborne, ticksAt(400)},
    {"long",     "FRONT LEFT OFF 600 MS",       fl,        0,   launch,   airborne, ticksAt(600)},
    {"single",   "FRONT LEFT OFF",              fl,        0,   launch,   airborne},
    {"left",     "BOTH LEFT MOTORS OFF",        fl | rl,   0,   launch,   airborne},
    {"diagonal", "FRONT LEFT / REAR RIGHT OFF", fl | rr,   0,   launch,   airborne},
    {"blackout", "ALL MOTORS OFF AT 18 S",      allMotors, 0,   crossing, crossing},
    sensorCase("noisy",   "STEADY SENSOR NOISE", SensorFault::noise),
    sensorCase("spiky",   "SENSOR SPIKES EVERY SECOND", SensorFault::spikes, ticksAt(2000), framePeriod),
    sensorCase("bias",    "CONSTANT IMU BIAS", SensorFault::bias),
    sensorCase("dropout", "SENSORS OFF FOR 400 MS", SensorFault::offline, outage, ticksAt(400)),
    sensorCase("offline", "SENSORS OFFLINE", SensorFault::offline, outage),
    {"room", "ROOM CIRCUIT", 0, 1, 0, 0, 0, SensorFault::none, Room{}}
};

inline const Scenario* findScenario(const char* id) {
    for (const auto& scenario : scenarios)
        if (std::strcmp(id, scenario.id) == 0) return &scenario;
    return nullptr;
}

} // namespace demo
