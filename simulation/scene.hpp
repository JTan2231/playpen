#pragma once

#include "../environments/maps.hpp"
#include "../robots/network.hpp"
#include "../robots/robot.hpp"
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

namespace simulation {

struct Settings {
    const char* sceneFile = nullptr;
    environments::ApartmentTrash trash{};
    double cameraAngle = robots::defaultCameraAngle;
    robots::SensorNoise noise{};
    unsigned actuatorNoise = robots::defaultActuatorNoise;
    robots::WifiSettings wifi{};
    double minGain = robots::defaultMinGain;
    double initialCharge = 1;
};

struct Scene {
    static constexpr int hz = robots::tickRate, descentTicks = 4*hz;
    static constexpr double dt = 1.0 / hz;
    static constexpr int powerHz = 16, powerSeconds = 10, powerSamples = powerHz * powerSeconds;

    Settings settings;
    sim::World world;
    environments::IndoorLayout indoor;
    robots::CameraAppearance appearance;
    robots::QuadRobot quad;
    robots::RoomNetwork network;
    int ticks = 0, powerLossTick = -1;
    std::size_t currentSpace = 0;
    std::deque<double> recentWatts;

    enum class Start { landed, survey };
    explicit Scene(const Settings& settings = {}, Start start = Start::survey);
    bool parked() const { return !launched; }
    void launch();
    void resetDrone();
    double time() const { return ticks * dt; }
    int passes() const { return network.host().route().passes; }
    bool returning() const { return network.host().route().returnStart >= 0; }
    int returnDuration() const {
        if (!returning()) return 0;
        const auto& route = network.host().route();
        return route.descentTick() - route.returnStart;
    }
    int endTick() const {
        // Leave time for an unpowered quad to coast and fall under gravity.
        return (powerLossTick >= 0 ? powerLossTick : network.host().route().descentTick()) + descentTicks;
    }
    bool finished() const { return ticks >= endTick(); }
    bool blocked() const { return network.host().route().blocked; }
    std::size_t spacesVisited() const { return std::count(visited.begin(), visited.end(), true); }
    const sim::Body& drone() const { return world.bodies.front(); }
    double tiltDegrees() const {
        const double up = drone().orientation.rotate({0,0,1}).z;
        return std::acos(std::clamp(up,-1.0,1.0))*180/sim::pi;
    }
    void step();

private:
    Scene(const Settings& settings, environments::Map map, const robots::SensorConfig& sensors);
    bool launched = false;
    double previousWh = 0;
    std::vector<bool> visited;
    void sampleSensors();
    void recordVisit();
};

} // namespace simulation
