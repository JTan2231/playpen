#include "../demo/indoor.hpp"
#include "../robots/survey.hpp"
#include <cassert>
#include <cstdio>
#include <set>

using namespace demo;
using namespace robots;
using sim::Box;
using sim::Vec3;

static bool overlaps(const Box& a, const Box& b) {
    const Vec3 d = a.center-b.center, h = a.half+b.half;
    for (int axis = 0; axis < 3; ++axis)
        if (std::abs(d[axis]) >= h[axis]-1e-9) return false;
    return true;
}

static void enclosure(const IndoorLayout& layout, const std::vector<Box>& boxes, std::size_t i) {
    const auto& s = layout.spaces[i];
    const auto& floor = boxes[i];
    const auto& ceiling = boxes[i+layout.spaces.size()];
    assert(std::abs(floor.center.z+floor.half.z) < 1e-9);
    assert(std::abs(ceiling.center.z-ceiling.half.z-2*s.half.z) < 1e-9);
    for (int axis : {0,1}) {
        for (const Box& slab : {floor,ceiling}) {
            assert(slab.half.z > 0);
            assert(slab.center[axis] == s.center[axis]);
            assert(slab.half[axis] == s.half[axis]);
        }
        // Probe both halves of every shared wall, plus all exterior walls.
        for (int sign : {-1,1}) {
            const Door* door = nullptr;
            for (const auto& d : layout.doors)
                if (d.axis == axis && ((d.a == i && d.sign == sign) || (d.b == i && d.sign == -sign)))
                    door = &d;
            Vec3 p = s.center;
            p[axis] += sign*(s.half[axis]-wallThickness/2);
            const double extent = s.half[1-axis];
            for (double offset = -extent+0.03; offset < extent; offset += 0.125) {
                p[1-axis] = s.center[1-axis]+offset;
                for (double z : {roomHeight,door ? door->height-0.01 : 0.01,2*s.half.z-0.01}) {
                    p.z = z;
                    const bool open = door && 2*std::abs(offset) < door->width && z < door->height;
                    const bool solid = std::any_of(boxes.begin(),boxes.end(),[&](const Box& b) {
                        return overlaps(b,{p,{}});
                    });
                    assert(open != solid);
                }
            }
        }
    }
}

static void passages(const IndoorLayout& layout, const std::vector<Box>& boxes) {
    const auto& spaces = layout.spaces;
    std::vector<bool> reached(spaces.size());
    reached[0] = true;
    for (const auto& d : layout.doors) {
        assert(d.a < spaces.size() && d.b < spaces.size());
        assert((d.axis == 0 || d.axis == 1) && std::abs(d.sign) == 1);
        assert(d.width >= 1.6 && d.height >= 2.4);
        const auto& a = spaces[d.a];
        const auto& b = spaces[d.b];
        const Vec3 step = b.center-a.center;
        assert(std::abs(d.sign*step[d.axis]-a.half[d.axis]-b.half[d.axis]) < 1e-9);
        assert(std::abs(step[1-d.axis]) < 1e-9);
        // Sweep the quad including the rotor disks between the two centers.
        Box sweep{(a.center+b.center)/2,{0.52,0.52,0.18}};
        sweep.center.z = roomHeight;
        sweep.half[d.axis] += std::abs(step[d.axis])/2;
        for (const auto& obstacle : boxes) assert(!overlaps(sweep,obstacle));
    }
    for (std::size_t pass = 1; pass < spaces.size(); ++pass)
        for (const auto& d : layout.doors)
            if (reached[d.a] || reached[d.b]) reached[d.a] = reached[d.b] = true;
    assert(std::count(reached.begin(),reached.end(),false) == 0);

    const Box survey{roomPad+(surveyMin+surveyMax)/2,(surveyMax-surveyMin)/2+Vec3{0.52,0.52,0.18}};
    const Box launch{roomPad+Vec3{0,0,1.1},{1,1,1.1}};
    for (const auto& b : boxes) assert(!overlaps(survey,b) && !overlaps(launch,b));
}

int main() {
    std::set<std::size_t> counts;
    std::set<int> connections;
    std::set<double> roomSizes, hallLengths, roomHeights, hallHeights;
    for (unsigned seed = 0; seed < 256; ++seed) {
        IndoorSource source{seed};
        constexpr unsigned choices = IndoorSource::maxSpaces-IndoorSource::minSpaces+1;
        if (seed % 2) source.spaces = IndoorSource::minSpaces + (seed/2)%choices;
        std::vector<Box> boxes;
        const auto layout = makeIndoor(source,boxes);
        const auto& spaces = layout.spaces;
        if (source.spaces) assert(spaces.size() == source.spaces);
        else {
            assert(spaces.size() >= 6 && spaces.size() <= 10);
            counts.insert(spaces.size());
        }
        assert(!spaces[0].hall && spaces[1].hall && !spaces[2].hall);
        assert(layout.firstBox >= 2*spaces.size() && layout.firstBox <= boxes.size());
        for (std::size_t i = 0; i < spaces.size(); ++i) {
            const auto& s = spaces[i];
            const double x = 2*std::max(s.half.x,s.half.y), y = 2*std::min(s.half.x,s.half.y);
            const double height = 2*s.half.z;
            assert(s.center.z == s.half.z);
            if (s.hall) {
                assert(x >= 4 && x <= 8 && y >= 2 && y <= 4.5 && height >= 2.75 && height <= 4);
                hallLengths.insert(x);
                hallHeights.insert(height);
            } else {
                assert(y >= 4.5 && x <= 8 && height >= 3 && height <= 5);
                roomSizes.insert(x*y);
                roomHeights.insert(height);
            }
            for (std::size_t j = 0; j < i; ++j)
                assert(!overlaps({s.center,s.half},{spaces[j].center,spaces[j].half}));
            enclosure(layout,boxes,i);
        }
        passages(layout,boxes);
        for (const auto& d : layout.doors) connections.insert(spaces[d.a].hall + spaces[d.b].hall);
    }
    assert(connections.size() == 3); // Room-room, room-hall, hall-hall.
    assert(counts.size() > 1 && roomSizes.size() > 1 && hallLengths.size() > 1);
    assert(roomHeights.size() > 1 && hallHeights.size() > 1);
    std::puts("Indoor layout tests passed");
}
