#pragma once

#include "../graphics/window.hpp"
#include "../simulation/scene.hpp"
#include <optional>
#include <vector>

namespace demo {

class LayoutEditor {
    using Key = graphics::ApartmentKey;
    const std::vector<environments::Furniture> furniture;
    const std::vector<sim::Box> boxes;

public:
    std::optional<std::size_t> selected;

    explicit LayoutEditor(const simulation::Scene& scene)
        : furniture(scene.indoor.furniture), boxes(scene.world.obstacles) {}

    // Return true when the rendered room needs to be refreshed.
    bool edit(simulation::Scene& scene, Key key) {
        if (key == Key::resetApartment) {
            selected.reset();
            scene.indoor.furniture = furniture;
            scene.world.obstacles = boxes;
            return true;
        }
        if (key == Key::next) {
            if (!furniture.empty()) selected = selected ? (*selected+1)%furniture.size() : 0;
            return false;
        }
        if (key == Key::deselect) selected.reset();
        if (!selected) return false;

        auto& item = scene.indoor.furniture[*selected];
        constexpr double step = 0.05; // Metres along the room axes, relative to the current position.
        switch (key) {
            case Key::left:  item.origin.x -= step; break;
            case Key::right: item.origin.x += step; break;
            case Key::up:    item.origin.y += step; break;
            case Key::down:  item.origin.y -= step; break;
            case Key::rotate: item.degrees = (item.degrees+1)%360; break;
            default: return false;
        }

        // Reapply the pose from the configured offsets to avoid accumulating
        // rotation error or turning each part around its own center.
        const auto& original = furniture[*selected];
        const auto rotation = sim::Quat::axisAngle({0,0,1},(item.degrees-original.degrees)*sim::pi/180);
        for (auto i = item.first; i < item.first+item.count; ++i) {
            auto& box = scene.world.obstacles[i];
            box.center = item.origin + rotation.rotate(boxes[i].center-original.origin);
            box.orientation = rotation * boxes[i].orientation;
        }
        return true;
    }
};

} // namespace demo
