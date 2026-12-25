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
        MapSource map = room.map;
        auto plan = survey;
        if (room.apartment) {
            map = [trash = room.trash] { return apartmentMap(trash); };
            plan.surfaces = apartmentSurfaces();
            if (room.guided) plan.opening = SurveyStart::panorama;
            else plan.trajectory = apartmentTour;
        }
        auto build = [sensors, plan, guided = room.guided](const CameraAppearance& appearance) {
            if (guided) return makeGuidedQuadcopter(sensors, appearance);
            return makeQuadcopter(plan, sensors, appearance);
        };
        Setup setup{map, {roomStart, build}, std::nullopt, *scenario};
        // A guided flight needs the host even when seeking to a camera frame.
        if (room.guided) {
            setup.network = [wifi = room.wifi, sensors, plan, gain = room.minGain] {
                return RoomNetwork(wifi, sensors, plan, gain);
            };
        } else if (!cameraOnly) {
            setup.network = [wifi = room.wifi, lens = sensors.lens, surfaces = plan.surfaces] {
                return RoomNetwork(wifi, lens, surfaces);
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
