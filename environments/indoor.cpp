#include "indoor.hpp"
#include <algorithm>
#include <random>

namespace environments {
namespace {

using sim::Box;
using sim::Vec3;

void floorPlan(IndoorLayout& layout, const IndoorSource& source, std::mt19937& rng) {
    // Consume the same draw when replaying with an explicit space count.
    const unsigned randomCount = 6 + rng()%5;
    const unsigned count = source.spaces
        ? std::clamp(source.spaces,IndoorSource::minSpaces,IndoorSource::maxSpaces) : randomCount;
    constexpr double maxSide = IndoorSource::maxSpaceSide;
    // Quarter-metre steps keep adjoining faces exactly coincident.
    auto size = [&](double lo, double hi) { return lo + 0.25*(rng() % (1 + int(4*(hi-lo)))); };
    auto& spaces = layout.spaces;

    // Both the baseline and the host-directed search can cross the main
    // hallway without knowing this seed or the positions of the walls.
    const Vec3 hall = 0.5*Vec3{size(5,6.5),size(4.25,4.5),size(3.5,4)};
    auto endRoom = [&](int sign) {
        const Vec3 h = 0.5*Vec3{size(4.5,maxSide),size(5.5,maxSide),size(3.5,5)};
        return Space{{sign*(hall.x+h.x),0,h.z},h,false};
    };
    spaces = {endRoom(-1), {{0,0,hall.z},hall,true}, endRoom(1)};
    for (std::size_t i : {0,1})
        layout.doors.push_back({i,i+1,0,1,2*hall.y-0.5,3.35});

    // Try each side at most once. A side on the outermost edge always
    // works, so growth needs neither retries nor a truncated fallback.
    struct Side { std::size_t space; int axis, sign; };
    for (std::size_t i = spaces.size(); i < count; ++i) {
        const bool corridor = i == 3 || (i+1 < count && rng()%2);
        const Vec3 half = corridor ? 0.5*Vec3{size(4,maxSide),size(2,3),size(2.75,3.5)}
                                   : 0.5*Vec3{size(4.5,maxSide),size(4.5,maxSide),size(3,5)};
        std::vector<Side> sides;
        for (std::size_t j = 0; j < i; ++j)
            for (int axis : {0,1})
                for (int sign : {-1,1}) sides.push_back({j,axis,sign});
        std::shuffle(sides.begin(),sides.end(),rng);
        // Prefer continuing the last corridor to leaving a dead end.
        if (spaces.back().hall)
            std::stable_partition(sides.begin(),sides.end(),[&](Side s) { return s.space == i-1; });

        for (const auto& side : sides) {
            const auto& parent = spaces[side.space];
            const int axis = side.axis, across = 1-axis;
            Vec3 h = half, p = parent.center;
            if (axis == 1) std::swap(h.x,h.y);
            p.z = h.z;
            p[axis] += side.sign*(parent.half[axis]+h[axis]);
            if (std::any_of(spaces.begin(),spaces.end(),[&](const Space& other) {
                const Vec3 d = p-other.center, reach = h+other.half;
                return std::abs(d.x) < reach.x && std::abs(d.y) < reach.y;
            })) continue;
            const double width = std::min(2.25,2*std::min(parent.half[across],h[across])-0.4);
            layout.doors.push_back({side.space,i,axis,side.sign,width,2.4});
            spaces.push_back({p,h,corridor});
            break;
        }
    }
}

} // namespace

void IndoorLayout::enclose(std::vector<Box>& map) {
    map.clear();
    walls.clear();
    for (const auto& s : spaces)
        map.push_back({{s.center.x,s.center.y,-0.12},{s.half.x,s.half.y,0.12},1.0});
    constexpr double t = wallThickness/2;
    for (const auto& s : spaces)
        map.push_back({{s.center.x,s.center.y,2*s.half.z+t},{s.half.x,s.half.y,t}});

    for (std::size_t i = 0; i < spaces.size(); ++i) {
        const auto& s = spaces[i];
        for (int axis : {0,1}) for (int sign : {-1,1}) {
            const int across = 1-axis;
            auto segment = [&](double left, double right, double bottom) {
                Vec3 h, p = s.center;
                p[axis] += sign*(s.half[axis]-t);
                h[axis] = t;
                p[across] += (left+right)/2;
                h[across] = (right-left)/2;
                h.z = s.half.z-bottom/2;
                p.z = bottom+h.z;
                walls.push_back({map.size(),i,axis,sign});
                map.push_back({p,h});
            };
            // A long hallway can serve several rooms on the same side.
            // Both faces of each opening must share its world coordinate.
            struct Opening { double left, right, height; };
            std::vector<Opening> openings;
            for (const auto& d : doors) {
                if (d.axis != axis || (d.sign == sign ? d.a : d.b) != i) continue;
                const double x = spaces[d.a].center[across] - s.center[across];
                openings.push_back({x-d.width/2,x+d.width/2,d.height});
            }
            std::sort(openings.begin(),openings.end(),[](Opening a, Opening b) { return a.left < b.left; });
            const double edge = s.half[across];
            double left = -edge;
            for (const auto& opening : openings) {
                if (left < opening.left) segment(left,opening.left,0);
                left = opening.right;
            }
            if (left < edge) segment(left,edge,0);
            for (const auto& opening : openings)
                segment(opening.left,opening.right,opening.height);
        }
    }
    firstBox = map.size();
}

namespace {

void furnish(const IndoorLayout& layout, std::vector<Box>& map, std::mt19937& rng) {
    auto random = [&](double lo, double hi) { return lo + (hi-lo)*rng()/(rng.max()+1.0); };
    for (std::size_t i = 0; i < layout.spaces.size(); ++i) {
        const auto& s = layout.spaces[i];
        // The wide main hall has cartons along its sides. Leave a clear
        // central aisle and keep the narrower branch hallways empty.
        if (s.hall && i != 1) continue;
        const auto start = map.size();
        const double area = 4*s.half.x*s.half.y;
        const auto count = std::size_t(0.375*area);
        for (int attempt = 0; attempt < 200 && map.size() < start+count; ++attempt) {
            const Vec3 h{random(0.20,0.68),random(0.18,0.55),random(0.13,maxCartonHeight/2)};
            const Vec3 reach = s.half - h - Vec3{wallThickness+0.12,wallThickness+0.12,0};
            const Vec3 p{s.center.x+random(-reach.x,reach.x),s.center.y+random(-reach.y,reach.y),h.z};
            if (s.hall && std::abs(p.y) < h.y+0.85) continue;
            auto overlaps = [&](Vec3 center, Vec3 half) {
                return std::abs(p.x-center.x) < h.x+half.x && std::abs(p.y-center.y) < h.y+half.y;
            };
            if (overlaps(roomPad,{1,1,0})) continue;
            if (std::any_of(layout.doors.begin(),layout.doors.end(),[&](const Door& d) {
                if (d.a != i && d.b != i) return false;
                const int axis = d.axis, across = 1-axis;
                const int sign = d.a == i ? d.sign : -d.sign;
                const Vec3 offset = p-s.center;
                return sign*offset[axis]+h[axis] > s.half[axis]-0.85 &&
                       std::abs(offset[across]) < d.width/2+h[across];
            })) continue;
            if (std::any_of(map.begin()+start,map.end(),[&](const Box& b) {
                return overlaps(b.center,b.half + Vec3{0.12,0.12,0});
            })) continue;
            map.push_back({p,h});
        }
    }
}

} // namespace

IndoorLayout makeIndoor(const IndoorSource& source, std::vector<sim::Box>& obstacles) {
    std::mt19937 rng(source.seed);
    IndoorLayout layout;
    layout.seed = source.seed;
    floorPlan(layout,source,rng);
    layout.enclose(obstacles);
    furnish(layout,obstacles,rng);
    return layout;
}

} // namespace environments
