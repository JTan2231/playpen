#pragma once

#include "maps.hpp"
#include "../robots/color.hpp"

namespace environments::apartment {

using robots::Color;

// Surface paint and the area available for clutter are independent.
enum class Detail { plain, monitor, keyboard, piano, burners, basin, bowl, quilt, grille, walnut };
enum class Support { none, top, rim };
constexpr double basinWidth = 0.81, basinDepth = 0.7;
struct Finish {
    Color color;
    Detail detail = Detail::plain;
    Support support = Support::none;
};

enum class DecorationPaint {
    rug, runner, mirror, window, landscape, calendar, planet, sailboat,
    entryDoor, abstract, curtains, television, litMirror
};
struct Decoration {
    DecorationPaint paint;
    int axis, sign; // Outward wall normal, or axis 2 for the floor.
    double x, y, width, height;
};

enum class FloorPaint { wood, paleOak, tiles, hexTiles };
enum class WallPaint { wallpaper, paneling, tiles, warmGray, stoneTiles };
struct RoomPaint {
    FloorPaint floor = FloorPaint::wood;
    double tileSize = 0.6;
    WallPaint walls = WallPaint::wallpaper;
    std::vector<Decoration> decorations;
};

void applyPaint(Map& map, std::vector<RoomPaint> rooms, std::vector<Finish> finishes);

struct Generator {
    bool tied;
    int folds = 8;
    std::vector<Color> colors, labels;
};

struct Clutter {
    std::optional<Generator> bag, litter;
    struct Object {
        Generator generator;
        sim::Vec3 position, size;
    };
    std::vector<Object> objects;
};

void addClutter(Map& map, const std::vector<Finish>& finishes, const Clutter& clutter);

} // namespace environments::apartment
