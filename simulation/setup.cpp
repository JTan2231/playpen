#include "setup.hpp"
#include "routes.hpp"

namespace simulation {

using namespace robots;
using namespace environments;

Setup setupFor(const Scenario* scenario, bool cameraOnly) {
    if (scenario && scenario->room) {
        const auto& room = *scenario->room;
        auto sensors = quadSensors;
        sensors.lens = quadCameraMount(room.cameraAngle);
        sensors.noise = room.noise;
        MapSource map = room.map;
        if (room.apartment)
            map = [trash = room.trash, file = room.sceneFile] { return apartmentMap(trash,file); };
        auto build = [sensors, guided = room.guided, tour = room.apartment,
                      actuatorNoise = room.actuatorNoise](const CameraAppearance& appearance) {
            if (guided) return makeGuidedQuadcopter(sensors, appearance, actuatorNoise);
            auto plan = survey;
            if (tour) plan.trajectory = apartmentTour;
            return makeQuadcopter(plan, sensors, appearance);
        };
        Setup setup{map, {roomStart, build}, std::nullopt, *scenario};
        // A guided flight needs the host even when seeking to a camera frame.
        if (room.guided) {
            const auto opening = room.apartment ? SurveyStart::panorama : SurveyStart::orbit;
            setup.network = [wifi = room.wifi, lens = sensors.lens, opening, gain = room.minGain,
                             cameraPeriod = sensors.cameraPeriod, imuPeriod = sensors.imuPeriod] {
                return RoomNetwork(wifi, ScanNode(lens,opening,gain,cameraPeriod), imuPeriod);
            };
        } else if (!cameraOnly) {
            setup.network = [wifi = room.wifi, lens = sensors.lens] {
                return RoomNetwork(wifi, ScanNode(lens));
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

} // namespace simulation
