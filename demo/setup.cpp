#include "setup.hpp"
#include "routes.hpp"

namespace demo {

using namespace robots;

Setup setupFor(const Scenario* scenario, bool cameraOnly) {
    if (scenario && scenario->room) {
        const auto& room = *scenario->room;
        auto sensors = quadSensors;
        sensors.lens = quadCameraMount(room.cameraAngle);
        sensors.noise = room.noise;
        auto build = [sensors, cameraOnly, wifi = room.wifi, guided = room.guided, gain = room.minGain]
                     (const CameraAppearance& appearance) {
            if (guided) return makeGuidedQuadcopter(survey, sensors, appearance, wifi, gain);
            // Camera captures can skip a passive host. A guided quad always
            // needs its network, including while seeking to an exposure.
            if (cameraOnly) return makeQuadcopter(survey, sensors, appearance);
            return makeQuadcopter(survey, sensors, appearance, wifi);
        };
        return {room.map, {roomStart, build}, std::nullopt, *scenario};
    }

    auto quad = [](const CameraAppearance& appearance) {
        return makeQuadcopter(flyCourse, quadSensors, appearance);
    };
    auto rover = [](const CameraAppearance& appearance) {
        return makeRover(laps, roverSensors, appearance);
    };
    Setup setup{courseMap, {quadStart, quad}, Spawn<RoverRobot>{roverStart, rover}};
    if (scenario) setup.scenario = *scenario;
    return setup;
}

} // namespace demo
