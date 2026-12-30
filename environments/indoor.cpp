#include "indoor.hpp"
#include <algorithm>

namespace environments {

using sim::Box;
using sim::Vec3;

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

} // namespace environments
