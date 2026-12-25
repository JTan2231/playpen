#pragma once

#include "indoor.hpp"
#include "../robots/camera.hpp"
#include <cstdint>
#include <functional>
#include <vector>

namespace demo {

// Each source builds a fresh environment, including the surfaces cameras see.
struct Map {
    std::vector<sim::Box> obstacles;
    robots::CameraAppearance appearance;
    IndoorLayout indoor; // Empty for maps without rooms.
};

using MapSource = std::function<Map()>;

// The route and floor paint use the same lane and landing marker geometry.
constexpr double bend = 2.05, straight = 4.8;
constexpr double lap = 2*straight + 2*sim::pi*bend;
constexpr sim::Vec3 pad{-2.35, 0, 0};
constexpr std::uint32_t centerDash = 0xe2eaee, padMark = 0x08dfcd;
constexpr double markRadius = 0.69;

Map courseMap();
constexpr std::uint32_t apartmentWood = 0xe6bb8b, apartmentRunner = 0x6ea9aa;
struct ApartmentTrash {
    unsigned livingRoom = 0, kitchen = 0, bedroom = 0, bathroom = 0; // 0–100 per room
};

Map apartmentMap(ApartmentTrash trash = {});
robots::SurfaceModel apartmentSurfaces();

} // namespace demo
