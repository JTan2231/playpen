#pragma once

#include "indoor.hpp"
#include "../robots/camera.hpp"
#include <cstdint>
#include <optional>
#include <vector>

namespace environments {

struct Map {
    std::vector<sim::Box> obstacles;
    robots::CameraAppearance appearance;
    IndoorLayout indoor;
};

constexpr std::uint32_t apartmentWood = 0xe6bb8b, apartmentRunner = 0x6ea9aa;
struct ApartmentTrash {
    // An explicit zero clears the scene's clutter. Unset levels use its defaults.
    std::optional<unsigned> livingRoom, kitchen, bedroom, bathroom, all;
};

enum class Scenario { apartment, hotel };
Map indoorMap(Scenario scenario, ApartmentTrash trash = {}, const char* sceneFile = nullptr);

} // namespace environments
