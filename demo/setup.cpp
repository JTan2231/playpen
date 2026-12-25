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
        auto build = [sensors, guided = room.guided](const CameraAppearance& appearance) {
            if (guided) return makeGuidedQuadcopter(sensors, appearance);
            return makeQuadcopter(survey, sensors, appearance);
        };
        Setup setup{room.map, {roomStart, build}, std::nullopt, *scenario};
        // A guided flight needs the host even when seeking to a camera frame.
        if (room.guided) {
            setup.network = [wifi = room.wifi, sensors, gain = room.minGain] {
                return RoomNetwork(wifi, sensors, survey, gain);
            };
        } else if (!cameraOnly) {
            setup.network = [wifi = room.wifi, lens = sensors.lens] {
                return RoomNetwork(wifi, lens, survey.surfaces);
            };
        }
        return setup;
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
