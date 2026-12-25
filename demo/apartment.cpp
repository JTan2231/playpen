#include "maps.hpp"
#include "paint.hpp"
#include <initializer_list>
#include <random>
#include <utility>

namespace demo {
namespace {

using sim::Vec3;

enum RoomIndex : std::size_t { living, hall, kitchen, bedroom, bathroom };

void floorPlan(IndoorLayout& layout) {
    auto space = [](const char* name, double left, double right, double front, double back, bool hall = false) {
        return Space{{(left+right)/2,(front+back)/2,1.75}, {(right-left)/2,(back-front)/2,1.75}, hall, name};
    };
    layout.spaces = {
        space("LIVING ROOM", -7,-1.25, -3,3),
        space("HALLWAY", -1.25,1.25, -3,7, true),
        space("KITCHEN", 1.25,7, -3,3),
        space("BEDROOM", -6,-1.25, 3,7),
        space("BATHROOM", -1.25,2.25, 7,9.75)
    };
    // The two wide openings line up with the guided flight's baseline orbit.
    layout.doors = {
        {living,hall,0,1,4.0,3.35},
        {kitchen,hall,0,-1,4.0,3.35},
        {bedroom,hall,0,1,2.5,2.5},
        {hall,bathroom,1,1,2,2.5}
    };
}

constexpr Color maple = 0xf2cfa0, plank = 0xc5956c;
constexpr Color tile = 0xe6e9de, stone = 0xc8d6d4, grout = 0x9dafae;
constexpr Color border = 0x3c747f, rug = 0xcb7554, weave = 0xffdbad;
constexpr Color walnut = 0x875134, wood = 0xd78746, ink = 0x253348, cream = 0xfff3db;
constexpr Color sea = 0x318588, mint = 0x69bcad, gold = 0xffb341, blue = 0x5073a3;
constexpr Color kraft = 0xc18b55, cardboard = 0xe2b47a, tape = 0xf6d796;
constexpr Color charcoal = 0x29303f, slate = 0x465872, plastic = 0xc3d3e0;

Color floorColor(std::size_t room, double x, double y) {
    if (room == hall) {
        const double d = std::abs(x);
        if (d < 0.82) {
            const double v = y - std::round(y);
            if (d > 0.73 || std::abs(d+std::abs(v)-0.38) < 0.035) return border;
            return d > 0.67 ? weave : apartmentRunner;
        }
    }
    if (room == kitchen || room == bathroom) {
        const double size = room == kitchen ? 0.6 : 0.32;
        const double u = x/size, v = y/size;
        if (std::abs(u-std::round(u)) < 0.016 || std::abs(v-std::round(v)) < 0.016) return grout;
        return (int(std::floor(u))+int(std::floor(v)))%2 ? stone : tile;
    }
    if (room == living || room == bedroom) {
        const double u = room == living ? (x+5.2)/1.55 : (x+4.15)/1.5;
        const double v = room == living ? (y-1.68)/0.92 : (y-5.15)/1.52;
        const double edge = std::max(std::abs(u),std::abs(v));
        if (edge < 1) {
            const bool diamond = std::abs(std::abs(u)+std::abs(v)-0.6) < 0.04;
            return diamond || (edge > 0.86 && edge < 0.93) ? weave : rug;
        }
    }
    // Stagger the joints in the floorboards.
    const double row = y/0.27, board = x/1.7 + 0.43*std::floor(row);
    const bool joint = row-std::floor(row) < 0.045 || board-std::floor(board) < 0.009;
    const bool dark = (int(std::floor(row))+int(std::floor(board)))%2;
    const Color c = joint ? plank : dark ? apartmentWood : maple;
    return room == living ? padPaint(x,y,roomPad,c) : c;
}

Color wallColor(const Wall& wall, int axis, Vec3 p, Vec3 h) {
    const double z = p.z+h.z;
    if (wall.space == bathroom) {
        // A framed mirror above the vanity and glazed wall tiles.
        const double edge = std::max(std::abs(p.x-1.06),0.74*std::abs(z-1.72));
        if (axis == 1 && wall.sign > 0 && edge < 0.43) return edge < 0.38 ? 0xb2d9e6 : 0x436779;
        const double u = p[1-axis]/0.4, v = z/0.4;
        return u-std::floor(u) < 0.04 || v-std::floor(v) < 0.04 ? 0xeafaf6 : 0xa5d4cb;
    }
    if (axis == 1 && wall.sign > 0 && wall.space == kitchen) {
        // Four window panes above the counter.
        const double x = std::abs(p.x), y = std::abs(z-2.02);
        if (x < 1.34 && y < 0.78) {
            if (x > 1.26 || y > 0.7 || x < 0.045 || y < 0.045) return 0xfff9ef;
            return z < 1.55+0.20*x ? 0x699e96 : 0x99d7ed;
        }
    }
    if (axis == 1 && wall.sign > 0 && (wall.space == bedroom || wall.space == living)) {
        // Landscape print above the headboard or sofa.
        const double x = p.x + (wall.space == bedroom ? 0.525 : 1.075), y = z-1.98;
        if (std::abs(x) < 1.07 && std::abs(y) < 0.59) {
            if (std::abs(x) > 1 || std::abs(y) > 0.52) return 0x814e3a;
            if (y < -0.13+0.29*std::abs(x-0.23)) return 0x458987;
            return std::hypot(x-0.44,y-0.24) < 0.19 ? 0xf99a38 : 0xffdfb7;
        }
    }
    if (z < 0.16 || (z > 1.04 && z < 1.11)) return 0xfff7e7;
    return z < 1.04 ? 0x9eb7b3 : 0xf1e4ce;
}

// Small surface details stay on a single collision shape, even for the keys.
enum class Detail { plain, monitor, keyboard, piano, burners, basin, bowl, carton, bag };
struct Finish {
    Color color;
    Detail detail;
};

Color furnitureColor(Finish finish, int axis, Vec3 p, Vec3 h) {
    if (finish.detail == Detail::carton) {
        // Packing tape wraps over the short ends. A label sits beside the seam.
        const int across = h.x < h.y ? 0 : 1;
        const double u = p[across]/h[across], v = p[1-across]/h[1-across];
        if (axis == 2 && std::abs(u-0.56) < 0.24 && std::abs(v+0.4) < 0.31)
            return std::abs(u-0.61) < 0.05 && std::abs(v+0.4) < 0.2 ? ink : white;
        if (std::abs(u) < 0.18 && p.z > 0.38*h.z)
            return axis == 2 && std::abs(u) < 0.02 ? walnut : tape;
    }
    if (finish.detail == Detail::bag) {
        // Narrow, uneven reflections run up the sides toward the tie.
        const double u = p.x/h.x, v = p.y/h.y;
        const double across = axis == 2 ? (std::abs(u) > std::abs(v) ? v : u) : p[1-axis]/h[1-axis];
        const double fold = across + 0.08*p.z/h.z;
        if (std::abs(across) > 0.78) return mix(finish.color,0x101825,0.25);
        if (std::abs(fold+0.42) < 0.10 || std::abs(fold-0.26) < 0.045)
            return mix(finish.color,white,0.23);
    }
    if (finish.detail == Detail::monitor && axis == 1 && p.y < 0) {
        const double u = p.x/h.x, v = p.z/h.z;
        if (std::abs(u) < 0.93 && std::abs(v) < 0.88)
            return v < 0.6*std::abs(u-0.35)-0.36 ? 0x78e1da : 0x4185cf;
    }
    if (axis != 2) return mix(finish.color,ink,axis == 0 ? 0.32 : 0.16);
    const double u = p.x/h.x, v = p.y/h.y;
    switch (finish.detail) {
        case Detail::keyboard: {
            const double x = 8*(1+u), y = 3*(1+v);
            if (std::abs(u) < 0.96 && std::abs(v) < 0.9 && y-std::floor(y) > 0.2 &&
                (x-std::floor(x) > 0.15 || (y < 1 && std::abs(u) < 0.35))) return cream;
            break;
        }
        case Detail::piano:
            if (std::abs(u) < 0.94 && v > -0.9 && v < 0.48) {
                const double x = (0.94+u)*35/1.88;
                const int key = int(std::round(x))%7;
                const double d = std::abs(x-std::round(x));
                return d < 0.035 || (v > -0.34 && key != 0 && key != 3 && d < 0.29) ? ink : cream;
            }
            break;
        case Detail::burners:
            return std::hypot(std::abs(u)-0.48,std::abs(v)-0.47) < 0.34 ? ink : 0x536271;
        case Detail::basin:
            if (std::abs(u) < 0.81 && std::abs(v) < 0.7) return 0x89baca;
            break;
        case Detail::bowl:
            if (u*u+v*v < 0.52) return 0x89baca;
            break;
        default: break;
    }
    return finish.color;
}

struct Furniture {
    std::vector<sim::Box>& boxes;
    std::vector<Finish> finishes;

    // Position is the base center. Dimensions are full widths in metres.
    void add(Vec3 base, Vec3 size, Color color, Detail detail = Detail::plain) {
        base.z += size.z/2;
        boxes.push_back({base,size/2});
        finishes.push_back({color,detail});
    }

    void table(double x, double y, double w, double d, double h) {
        for (int a : {-1,1}) for (int b : {-1,1})
            add({x+a*(w/2-0.09),y+b*(d/2-0.09),0},{0.08,0.08,h-0.08},walnut);
        add({x,y,h-0.08},{w,d,0.08},wood);
    }

    void livingRoom() {
        // Three separate seats, back cushions, arms and throw pillows.
        add({-5.2,2.35,0},{2.76,0.98,0.29},sea);
        for (int i : {-1,0,1}) {
            add({-5.2+0.78*i,2.2,0.29},{0.76,0.68,0.18},mint);
            add({-5.2+0.78*i,2.69,0.29},{0.76,0.30,0.68},sea);
        }
        for (int sign : {-1,1}) {
            add({-5.2+1.27*sign,2.35,0.29},{0.22,0.98,0.4},sea);
            add({-5.2+0.93*sign,2.43,0.47},{0.4,0.22,0.38},sign < 0 ? gold : cream);
        }
        table(-5.2,1.29,1.42,0.58,0.43);
        add({-5.51,1.3,0.43},{0.34,0.24,0.04},ink);
        add({-5.51,1.3,0.47},{0.32,0.22,0.03},cream);

        // Workstation, keyboard, mouse and swivel chair facing the monitor.
        table(-2.55,2.44,1.92,0.8,0.76);
        add({-2.55,2.65,0.76},{0.11,0.10,0.13},ink);
        add({-2.55,2.65,0.89},{0.89,0.07,0.50},ink,Detail::monitor);
        add({-2.55,2.24,0.76},{0.54,0.2,0.035},ink,Detail::keyboard);
        add({-2.09,2.24,0.76},{0.09,0.14,0.04},cream);
        add({-2.55,1.58,0},{0.54,0.46,0.06},ink);
        add({-2.55,1.58,0.06},{0.1,0.1,0.36},ink);
        add({-2.55,1.58,0.42},{0.62,0.56,0.12},blue);
        add({-2.55,1.36,0.54},{0.62,0.12,0.54},ink);

        // Electronic keyboard and bench along the front wall.
        for (int sign : {-1,1})
            add({-2.9+sign*0.66,-1.44,0},{0.09,0.44,0.76},ink);
        add({-2.9,-1.44,0.76},{1.6,0.5,0.12},ink,Detail::piano);
        add({-2.9,-2.1,0},{0.48,0.29,0.38},walnut);
        add({-2.9,-2.1,0.38},{0.74,0.36,0.09},ink);
    }

    void kitchenette() {
        // Counter with cabinet fronts, cooktop and sink.
        for (int i = 0; i < 5; ++i) {
            const double x = 2.25+0.8*i;
            add({x,2.49,0},{0.79,0.68,0.85},sea);
            add({x,2.125,0.71},{0.28,0.05,0.035},gold);
        }
        add({3.85,2.46,0.85},{4.12,0.78,0.08},cream);
        add({2.63,2.45,0.93},{0.78,0.65,0.035},ink,Detail::burners);
        add({4.83,2.45,0.93},{0.87,0.61,0.035},white,Detail::basin);
        add({4.83,2.79,0.93},{0.07,0.07,0.28},ink);
        add({4.83,2.68,1.21},{0.07,0.29,0.055},ink);
        add({6.38,2.41,0},{0.88,0.86,1.94},0xc4d1d6);
        add({6.38,1.96,1.31},{0.87,0.04,0.045},ink);
        add({6.07,1.95,0.71},{0.05,0.06,0.46},ink);

        // Butcher block island with two stools.
        add({4.34,-0.57,0},{2.06,0.82,0.9},sea);
        add({4.34,-0.66,0.9},{2.32,1.14,0.1},wood);
        for (double x : {3.8,4.88}) {
            add({x,-1.59,0},{0.37,0.37,0.06},ink);
            add({x,-1.59,0.06},{0.10,0.10,0.53},ink);
            add({x,-1.59,0.59},{0.48,0.46,0.10},gold);
        }
    }

    void backRooms() {
        // Bed with headboard, quilt, pillows and nightstands.
        add({-4.15,5.55,0},{1.98,2.24,0.32},walnut);
        add({-4.15,6.75,0},{2.06,0.16,1.04},walnut);
        add({-4.15,5.55,0.32},{1.96,2.24,0.24},cream);
        add({-4.15,5.18,0.56},{2.0,1.50,0.12},blue);
        add({-4.15,5.81,0.68},{2.0,0.24,0.05},mint);
        for (int sign : {-1,1}) {
            add({-4.15+0.46*sign,6.3,0.56},{0.82,0.48,0.16},white);
            add({-4.15+1.35*sign,6.42,0},{0.56,0.59,0.55},wood);
            add({-4.15+1.35*sign,6.42,0.55},{0.12,0.12,0.25},walnut);
            add({-4.15+1.35*sign,6.42,0.8},{0.31,0.31,0.25},gold);
        }

        // Bathtub, vanity and toilet. Leave the end doorway unobstructed.
        add({0,9.09,0},{2.02,0.94,0.6},white,Detail::basin);
        add({1.56,9.16,0},{0.8,0.68,0.83},sea);
        add({1.56,9.16,0.83},{0.85,0.74,0.10},white,Detail::basin);
        add({1.89,7.78,0},{0.27,0.54,0.79},white);
        add({1.45,7.78,0},{0.61,0.49,0.42},white,Detail::bowl);
    }

    void bag(Vec3 base, Vec3 size, Color color) {
        // Taper the sack toward a cinched neck and a short, flared knot.
        auto layer = [&](double width, double height) {
            const double h = height*size.z;
            add(base,{width*size.x,width*size.y,h},color,Detail::bag);
            base.z += h;
        };
        layer(0.82,0.09);
        layer(1.00,0.38);
        base.x += 0.07*size.x;
        layer(0.78,0.16);
        layer(0.48,0.12);
        add(base,{0.24*size.x,0.22*size.y,0.10*size.z},gold);
        base.z += 0.10*size.z;
        add(base,{0.39*size.x,0.19*size.y,0.15*size.z},color);
    }

    struct Area {
        Vec3 base; // Center of the supporting surface.
        double width, depth, maxItemWidth;
    };

    void scatter(RoomIndex room, unsigned level, unsigned capacity, std::initializer_list<Area> areas) {
        if (!level) return;
        // Replay each room's own sequence so increasing a level only adds items.
        std::mt19937 rng(room);
        auto random = [&](double lo, double hi) { return lo+(hi-lo)*rng()/(rng.max()+1.0); };
        const unsigned count = (std::min(level,100u)*capacity+99)/100;
        for (unsigned i = 0; i < count; ++i) {
            const auto& area = areas.begin()[i%areas.size()];
            const bool sack = rng()%3 != 0;
            for (int attempt = 0; attempt < 150; ++attempt) {
                const double width = area.maxItemWidth*random(0.45,1);
                const double height = width*(sack ? random(1.0,1.3) : random(0.35,0.85));
                Vec3 size{width,width*random(0.68,1),std::min(height,maxCartonHeight-area.base.z)};
                if (rng()%2) std::swap(size.x,size.y);
                Vec3 base = area.base;
                base.x += random(-0.5,0.5)*(area.width-size.x);
                base.y += random(-0.5,0.5)*(area.depth-size.y);
                // Leave a small gap between items, but allow contact with the surface.
                const Vec3 center = base+Vec3{0,0,size.z/2};
                auto overlaps = [&](const sim::Box& box) {
                    const Vec3 d = center-box.center, reach = box.half+size/2;
                    return std::abs(d.x) < reach.x+0.01 && std::abs(d.y) < reach.y+0.01 &&
                           std::abs(d.z) < reach.z-1e-9;
                };
                if (std::any_of(boxes.begin(),boxes.end(),overlaps)) continue;
                if (sack) {
                    constexpr Color colors[] = {charcoal,slate,plastic};
                    bag(base,size,colors[rng()%3]);
                } else add(base,size,rng()%2 ? kraft : cardboard,Detail::carton);
                break;
            }
        }
    }

    void clutter(ApartmentTrash trash) {
        scatter(living,trash.livingRoom,30,{
            {{-5.2,2.2,0.47},2.32,0.68,0.52},  // Sofa seats
            {{-2.5,1.58,0},2.0,0.92,0.50},     // Either side of the desk chair
            {{-6.34,1.23,0},0.84,1.18,0.49},   // Left of the coffee table
            {{-2.55,2.44,0.76},1.92,0.8,0.33}, // Desktop
            {{-4.0,1.42,0},0.94,0.84,0.49},    // Right of the coffee table
            {{-5.2,1.29,0.43},1.42,0.58,0.31}  // Coffee table
        });
        scatter(kitchen,trash.kitchen,26,{
            {{3.85,2.46,0.93},4.12,0.78,0.40}, // Counter, avoiding the sink and stove
            {{4.34,-0.66,1},2.32,1.14,0.40}    // Island
        });
        scatter(bedroom,trash.bedroom,26,{{{-3.75,4.95,0},4.16,3.5,0.64}});
        scatter(bathroom,trash.bathroom,10,{{{1.56,9.16,0.93},0.85,0.74,0.24}});
    }
};

} // namespace

robots::SurfaceModel apartmentSurfaces() {
    return {{apartmentWood,maple,plank,tile,stone,grout,apartmentRunner,border,rug,weave},
            {walnut,wood,ink,cream,sea,mint,gold,blue,white,kraft,cardboard,tape,charcoal,slate,plastic},
            maxCartonHeight};
}

Map apartmentMap(ApartmentTrash trash) {
    Map map;
    auto& layout = map.indoor;
    floorPlan(layout);
    layout.enclose(map.obstacles);
    Furniture furniture{map.obstacles,{}};
    furniture.livingRoom();
    furniture.kitchenette();
    furniture.backRooms();
    furniture.clutter(trash);

    map.appearance.obstacleTexture =
        [spaces = layout.spaces, walls = layout.walls, first = layout.firstBox, finishes = std::move(furniture.finishes)]
        (std::size_t i, int axis, Vec3 p, Vec3 h, Color) {
            if (i < spaces.size()) return floorColor(i,p.x+spaces[i].center.x,p.y+spaces[i].center.y);
            if (i >= first) return furnitureColor(finishes[i-first],axis,p,h);
            if (axis == 2 || i < 2*spaces.size()) return 0xfff7e7u;
            return wallColor(walls[i-2*spaces.size()],axis,p,h);
        };
    return map;
}

} // namespace demo
