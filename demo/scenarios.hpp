#pragma once

#include "maps.hpp"
#include "../robots/robot.hpp"
#include "../robots/network.hpp"
#include <cstring>
#include <optional>

namespace demo {

using robots::SensorFault;
using robots::ticksAt;

struct Room {
    IndoorSource map{};
    double cameraAngle = 45; // Degrees down from body forward.
    bool apartment = false; // Use the fixed floor plan instead of the generated map.
    robots::WifiSettings wifi{};
    bool guided = false;
    // Long corridors can lead to new rooms after several quiet visits.
    double minGain = 0;
    robots::SensorNoise noise{};
    unsigned actuatorNoise = robots::defaultActuatorNoise;
    ApartmentTrash trash{};
};

inline constexpr Room apartmentPreset = [] {
    Room room;
    room.apartment = true;
    room.guided = true;
    room.minGain = robots::defaultMinGain;
    room.cameraAngle = 52; // See the floor through the end doorway.
    return room;
}();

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
        if (sensor == SensorFault::spikes) return (tick - start) % robots::tickRate < duration;
        return !duration || tick < start + duration;
    }

    robots::MotorFault motors(int tick, int start) const {
        return active(tick, start) ? robots::MotorFault{mask, gain} : robots::MotorFault{};
    }

    SensorFault sensors(int tick, int start) const {
        return active(tick, start) ? sensor : SensorFault::none;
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
    sensorCase("spiky",   "SENSOR SPIKES EVERY SECOND", SensorFault::spikes, ticksAt(2000), robots::framePeriod),
    sensorCase("bias",    "CONSTANT IMU BIAS", SensorFault::bias),
    sensorCase("dropout", "SENSORS OFF FOR 400 MS", SensorFault::offline, outage, ticksAt(400)),
    sensorCase("offline", "SENSORS OFFLINE", SensorFault::offline, outage),
    {"room", "ROOM CIRCUIT", 0, 1, 0, 0, 0, SensorFault::none, Room{}},
    {"apartment", "APARTMENT SURVEY", 0, 1, 0, 0, 0, SensorFault::none, apartmentPreset}
};

inline const Scenario* findScenario(const char* id) {
    for (const auto& scenario : scenarios)
        if (std::strcmp(id, scenario.id) == 0) return &scenario;
    return nullptr;
}

} // namespace demo
