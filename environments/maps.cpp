#include "maps.hpp"
#include "paint.hpp"

namespace environments {

Map courseMap() {
    Map map;
    map.obstacles = {
        {{0, 0, -0.12}, {5.65, 3.25, 0.12}, 1.0},    // ground
        {{-0.48, 0.58, 0.37}, {0.86, 0.23, 0.37}},  // short wall
        {{1.32, -0.49, 0.28}, {0.42, 0.42, 0.28}},
        {{2.36, -0.49, 0.46}, {0.42, 0.42, 0.46}},
        {{2.36, 0.55, 0.21}, {0.42, 0.42, 0.21}},
        {{-4.68, 2.66, 0.21}, {0.65, 0.24, 0.21}},
        {{4.68, -2.66, 0.21}, {0.65, 0.24, 0.21}}
    };
    map.appearance.floorPaint = paint;
    map.appearance.bodyColor = [](std::size_t body) { return body == 0 ? orange : teal; };
    return map;
}

Map IndoorSource::operator()() const {
    Map map;
    map.indoor = makeIndoor(*this,map.obstacles);
    map.appearance = roomAppearance(seed,map.indoor);
    return map;
}

} // namespace environments
