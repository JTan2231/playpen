#include "maps.hpp"
#include "font.hpp"
#include "paint.hpp"
#include <algorithm>
#include <random>
#include <string_view>
#include <utility>

namespace demo {
namespace {

using sim::Vec3;
using sim::Quat;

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
    // The living room and kitchen open onto opposite sides of the hall.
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
constexpr Color frame = 0x814e3a, paper = 0xfffdf5;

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

Color wallpaper(double x) {
    // Wall segments start on a 25 cm grid, so stripes line up over doorways.
    const double u = x/0.25;
    const double d = std::abs(u-std::floor(u)-0.5);
    if (d < 0.18) return 0xe5d5bd;
    return d < 0.23 ? 0xfaf0df : 0xf1e4ce;
}

Color calendar(double x, double y, Color background) {
    constexpr Color red = 0xd84a3e, graphite = 0x34445a;
    // Sample the same 5x7 type as the HUD, centered on each label.
    auto printed = [](std::string_view label, double x, double y) {
        const double u = x+3*label.size()-0.5, v = y+3.5;
        if (u < 0 || u >= 6*label.size() || v < 0 || v >= 7) return false;
        const int col = int(u)%6;
        return col < 5 && (glyph(label[int(u)/6])[col] & (1 << int(v)));
    };
    if (y > 0.25 && std::abs(std::abs(x)-0.25) < 0.025) return graphite;
    if (y > 0.32) return background;
    if (y > 0.16) return printed("DEC",x/0.015,(0.24-y)/0.015) ? paper : red;
    if (std::abs(x) > 0.39 || y < -0.34) return graphite;

    // December 2026 starts on a Tuesday in a Monday-first grid.
    const double u = x/0.1+3.5, v = (0.13-y)/0.09;
    const int day = 7*int(v)+int(u);
    if (u < 0 || u >= 7 || v < 0 || v >= 5 || day < 1 || day > 31) return paper;
    const double dx = u-int(u)-0.5, dy = v-int(v)-0.5;
    const char digits[] = {char('0'+day/10),char('0'+day%10)};
    std::string_view label(digits,2);
    if (day < 10) label.remove_prefix(1);
    const bool number = printed(label,dx*15,dy*11);
    if (day == 25 && dx*dx+dy*dy < 0.23) return number ? paper : red;
    return number ? (int(u) == 6 ? red : graphite) : paper;
}

Color planet(double x, double y) {
    // Tilt the rings and hide their far side behind the planet.
    const double v = y-0.4*x, ring = x*x+10*v*v;
    const bool disk = x*x+y*y < 0.25;
    if ((!disk || v < 0) && ring > 0.41 && ring < 0.62) return 0xffedb2;
    if (disk) return v > 0.12 ? 0xffc354 : v > -0.16 ? 0xff8d40 : 0xda5045;
    if (std::abs(x+0.53)+std::abs(y-0.64) < 0.09 ||
        std::abs(x-0.34)+std::abs(y-0.88) < 0.06 ||
        std::abs(x-0.55)+std::abs(y+0.58) < 0.08) return paper;
    return y < -0.78-0.35*x*x ? 0x427e9d : 0x222e56;
}

Color sailboat(double x, double y) {
    // Two sails against the sunset, with the hull just below the horizon.
    if (y > -0.29 && y < 0.66 && std::abs(x+0.18) < 0.018) return 0x30304a;
    if (y > -0.22 && ((x < -0.22 && y < 0.58+1.8*(x+0.22)) ||
                      (x > -0.14 && y < 0.38-1.3*(x+0.14)))) return paper;
    if (y > -0.48 && y < -0.29 && std::abs(x+0.18) < 0.81+y) return 0x30304a;
    if (y < -0.38) {
        if (std::abs(x-0.4) < 0.31+0.24*y && y < -0.49 && y > -0.96 &&
            std::abs(y/0.14-std::round(y/0.14)) < 0.27) return 0xffcf76;
        return y < -0.8+0.12*x ? 0x235c71 : 0x389b9c;
    }
    return std::hypot(x-0.4,y-0.57) < 0.3 ? 0xffdf83 : 0xee775a;
}

Color wallColor(const Wall& wall, const Space& room, int axis, Vec3 p, Vec3 h) {
    // Measure from the ceiling so the pattern stays level over doorways.
    const double z = 2*room.half.z-h.z+p.z;
    const bool facingY = wall.axis == 1 && axis == 1 && wall.sign*p.y < 0;
    if (wall.space == bathroom) {
        // A framed mirror above the vanity and glazed wall tiles.
        const double edge = std::max(std::abs(p.x-1.06),0.74*std::abs(z-1.72));
        if (facingY && wall.sign > 0 && edge < 0.43) return edge < 0.38 ? 0xb2d9e6 : 0x436779;
        const double u = p[1-axis]/0.4, v = z/0.4;
        return u-std::floor(u) < 0.04 || v-std::floor(v) < 0.04 ? 0xeafaf6 : 0xa5d4cb;
    }
    if (facingY && wall.sign > 0 && wall.space == kitchen) {
        // Four window panes above the counter.
        const double x = std::abs(p.x), y = std::abs(z-2.02);
        if (x < 1.34 && y < 0.78) {
            if (x > 1.26 || y > 0.7 || x < 0.045 || y < 0.045) return 0xfff9ef;
            return z < 1.55+0.20*x ? 0x699e96 : 0x99d7ed;
        }
    }
    if (facingY && wall.sign > 0 && (wall.space == bedroom || wall.space == living)) {
        // Landscape print above the headboard or sofa.
        const double x = p.x+room.center.x+(wall.space == bedroom ? 4.15 : 5.2), y = z-1.98;
        if (std::abs(x) < 1.07 && std::abs(y) < 0.59) {
            if (std::abs(x) > 1 || std::abs(y) > 0.52) return frame;
            if (y < -0.13+0.29*std::abs(x-0.23)) return 0x458987;
            return std::hypot(x-0.44,y-0.24) < 0.19 ? 0xf99a38 : 0xffdfb7;
        }
    }
    const double across = p[1-axis]+h[1-axis];
    // On the shared partition, measure rightward from the desk or bench.
    const bool desk = wall.space == living && wall.sign > 0;
    if (facingY && (desk || (wall.space == bedroom && wall.sign < 0))) {
        const double x = wall.sign*(p.x+room.center.x+(desk ? 2.55 : 4.15));
        if (desk && std::abs(x+0.84) < 0.4 && std::abs(z-1.78) < 0.35)
            return calendar(x+0.84,z-1.78,wallpaper(across));
        const double size = desk ? 0.38 : 0.52;
        const double u = (x-(desk ? 0.71 : 0))/size, v = (z-1.94)/size;
        const double edge = std::min(1-std::abs(u),1.35-std::abs(v));
        if (edge > 0) {
            if (edge < 0.06) return frame;
            if (edge < 0.14) return paper;
            return desk ? planet(u,v) : sailboat(u,v);
        }
    }
    if (z < 0.16 || (z > 1.04 && z < 1.11)) return 0xfff7e7;
    if (z >= 1.04) return wallpaper(across);
    if (wall.space == living || wall.space == bedroom) {
        // Beaded panels below the rail.
        const double u = p[1-axis]/0.32;
        const double seam = u-std::round(u);
        if (std::abs(seam) < 0.05) return seam < 0 ? 0x839f9b : 0xb9cfca;
    }
    return 0x9eb7b3;
}

// Small surface details stay on a single collision shape, even for the keys.
enum class Detail { plain, support, monitor, keyboard, piano, burners, basin, bowl, carton, bag };
constexpr double basinWidth = 0.81, basinDepth = 0.7;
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
            if (std::abs(u) < basinWidth && std::abs(v) < basinDepth) return 0x89baca;
            break;
        case Detail::bowl:
            if (u*u+v*v < 0.52) return 0x89baca;
            break;
        default: break;
    }
    return finish.color;
}

// Exposed horizontal rectangles, in metres. The fixed furniture is axis aligned.
struct Surface {
    Vec3 lo, hi;

    double area() const { return (hi.x-lo.x)*(hi.y-lo.y); }
};

void subtractFootprint(std::vector<Surface>& surfaces, Vec3 center, Vec3 half) {
    const Vec3 lo = center-half, hi = center+half;
    if (lo.z >= maxCartonHeight) return; // Ceilings and lintels.
    std::vector<Surface> exposed;
    for (auto s : surfaces) {
        if (hi.z <= s.hi.z+1e-9 || lo.x >= s.hi.x || hi.x <= s.lo.x ||
            lo.y >= s.hi.y || hi.y <= s.lo.y) {
            exposed.push_back(s);
            continue;
        }
        // Peel off the strips outside the footprint, leaving the covered center.
        for (int axis : {0,1}) {
            if (lo[axis] > s.lo[axis]) {
                auto strip = s;
                strip.hi[axis] = s.lo[axis] = lo[axis];
                exposed.push_back(strip);
            }
            if (hi[axis] < s.hi[axis]) {
                auto strip = s;
                strip.lo[axis] = s.hi[axis] = hi[axis];
                exposed.push_back(strip);
            }
        }
    }
    surfaces.swap(exposed);
}

struct Furniture {
    std::vector<sim::Box>& boxes;
    std::vector<Finish> finishes;
    std::mt19937 rng{};

    double random(double lo, double hi) { return lo+(hi-lo)*rng()/(rng.max()+1.0); }

    // Position is the base center. Dimensions are full widths in metres.
    void add(Vec3 base, Vec3 size, Color color, Detail detail = Detail::plain, Quat turn = {}) {
        sim::Box box{base,size/2};
        box.orientation = turn;
        box.center.z += box.bounds().z;
        boxes.push_back(box);
        finishes.push_back({color,detail});
    }

    void woodBase(double x, double y, double w, double d, double h) {
        for (int a : {-1,1}) for (int b : {-1,1})
            add({x+a*(w/2-0.09),y+b*(d/2-0.09),0},{0.08,0.08,h-0.08},walnut);
        add({x,y,h-0.08},{w,d,0.08},wood,Detail::support);
    }

    void livingRoom() {
        // Three separate seats, back cushions, arms and throw pillows.
        add({-5.2,2.35,0},{2.76,0.98,0.29},sea);
        for (int i : {-1,0,1}) {
            add({-5.2+0.78*i,2.2,0.29},{0.76,0.68,0.18},mint,Detail::support);
            add({-5.2+0.78*i,2.69,0.29},{0.76,0.30,0.68},sea);
        }
        for (int sign : {-1,1}) {
            add({-5.2+1.27*sign,2.35,0.29},{0.22,0.98,0.4},sea);
            add({-5.2+0.93*sign,2.43,0.47},{0.4,0.22,0.38},sign < 0 ? gold : cream);
        }
        woodBase(-5.2,1.29,1.42,0.58,0.43);
        add({-5.51,1.3,0.43},{0.34,0.24,0.04},ink);
        add({-5.51,1.3,0.47},{0.32,0.22,0.03},cream);

        // Workstation, keyboard, mouse and swivel chair facing the monitor.
        woodBase(-2.55,2.44,1.92,0.8,0.76);
        add({-2.55,2.65,0.76},{0.11,0.10,0.13},ink);
        add({-2.55,2.65,0.89},{0.89,0.07,0.50},ink,Detail::monitor);
        add({-2.55,2.24,0.76},{0.54,0.2,0.035},ink,Detail::keyboard);
        add({-2.09,2.24,0.76},{0.09,0.14,0.04},cream);
        add({-2.55,1.58,0},{0.54,0.46,0.06},ink);
        add({-2.55,1.58,0.06},{0.1,0.1,0.36},ink);
        add({-2.55,1.58,0.42},{0.62,0.56,0.12},blue,Detail::support);
        add({-2.55,1.36,0.54},{0.62,0.12,0.54},ink);

        // Electronic keyboard and bench along the front wall.
        for (int sign : {-1,1})
            add({-2.9+sign*0.66,-1.44,0},{0.09,0.44,0.76},ink);
        add({-2.9,-1.44,0.76},{1.6,0.5,0.12},ink,Detail::piano);
        add({-2.9,-2.1,0},{0.48,0.29,0.38},walnut);
        add({-2.9,-2.1,0.38},{0.74,0.36,0.09},ink,Detail::support);
    }

    void kitchenette() {
        // Counter with cabinet fronts, cooktop and sink.
        for (int i = 0; i < 5; ++i) {
            const double x = 2.25+0.8*i;
            add({x,2.49,0},{0.79,0.68,0.85},sea);
            add({x,2.125,0.71},{0.28,0.05,0.035},gold);
        }
        add({3.85,2.46,0.85},{4.12,0.78,0.08},cream,Detail::support);
        add({2.63,2.45,0.93},{0.78,0.65,0.035},ink,Detail::burners);
        add({4.83,2.45,0.93},{0.87,0.61,0.035},white,Detail::basin);
        add({4.83,2.79,0.93},{0.07,0.07,0.28},ink);
        add({4.83,2.68,1.21},{0.07,0.29,0.055},ink);
        add({6.38,2.41,0},{0.88,0.86,1.94},0xc4d1d6);
        add({6.38,1.96,1.31},{0.87,0.04,0.045},ink);
        add({6.07,1.95,0.71},{0.05,0.06,0.46},ink);

        // Butcher block island with two stools.
        add({4.34,-0.57,0},{2.06,0.82,0.9},sea);
        add({4.34,-0.66,0.9},{2.32,1.14,0.1},wood,Detail::support);
        for (double x : {3.8,4.88}) {
            add({x,-1.59,0},{0.37,0.37,0.06},ink);
            add({x,-1.59,0.06},{0.10,0.10,0.53},ink);
            add({x,-1.59,0.59},{0.48,0.46,0.10},gold,Detail::support);
        }
    }

    void backRooms() {
        // Bed with headboard, quilt, pillows and nightstands.
        add({-4.15,5.55,0},{1.98,2.24,0.32},walnut);
        add({-4.15,6.75,0},{2.06,0.16,1.04},walnut);
        add({-4.15,5.55,0.32},{1.96,2.24,0.24},cream,Detail::support);
        add({-4.15,5.18,0.56},{2.0,1.50,0.12},blue,Detail::support);
        add({-4.15,5.81,0.68},{2.0,0.24,0.05},mint,Detail::support);
        for (int sign : {-1,1}) {
            add({-4.15+0.46*sign,6.3,0.56},{0.82,0.48,0.16},white);
            add({-4.15+1.35*sign,6.42,0},{0.56,0.59,0.55},wood,Detail::support);
            add({-4.15+1.35*sign,6.42,0.55},{0.12,0.12,0.25},walnut);
            add({-4.15+1.35*sign,6.42,0.8},{0.31,0.31,0.25},gold);
        }

        // Cushioned bench and a slat-back chair facing the foot of the bed.
        woodBase(-4.15,3.4,1.62,0.46,0.37);
        for (int sign : {-1,1})
            add({-4.15+sign*0.4,3.4,0.37},{0.78,0.44,0.12},sea,Detail::support);
        woodBase(-2.58,3.47,0.62,0.60,0.38);
        add({-2.58,3.53,0.38},{0.58,0.44,0.11},gold,Detail::support);
        for (int sign : {-1,1})
            add({-2.58+sign*0.22,3.26,0.38},{0.08,0.08,0.64},walnut);
        for (double z : {0.66,0.86})
            add({-2.58,3.26,z},{0.36,0.07,0.14},wood);

        // Bathtub, vanity and toilet. Leave the end doorway unobstructed.
        add({0,9.09,0},{2.02,0.94,0.6},white,Detail::basin);
        add({1.56,9.16,0},{0.8,0.68,0.83},sea);
        add({1.56,9.16,0.83},{0.85,0.74,0.10},white,Detail::basin);
        add({1.89,7.78,0},{0.27,0.54,0.79},white);
        add({1.45,7.78,0},{0.61,0.49,0.42},white,Detail::bowl);
    }

    void bag(Vec3 base, Vec3 size, Color color, Quat turn) {
        // Taper the sack toward a cinched neck and a short, flared knot.
        auto layer = [&](double width, double height) {
            const double h = height*size.z;
            add(base,{width*size.x,width*size.y,h},color,Detail::bag,turn);
            base.z += h;
        };
        layer(0.82,0.09);
        layer(1.00,0.38);
        base += turn.rotate({0.07*size.x,0,0});
        layer(0.78,0.16);
        layer(0.48,0.12);
        add(base,{0.24*size.x,0.22*size.y,0.10*size.z},gold,Detail::plain,turn);
        base.z += 0.10*size.z;
        add(base,{0.39*size.x,0.19*size.y,0.15*size.z},color,Detail::plain,turn);
    }

    void debris(Vec3 p, Quat turn, double w, double d) {
        // Fit a tilted section between two cuts along the footprint.
        // The thickness also contributes to its horizontal span.
        auto section = [&](double left, double right, double depth, double z,
                           double thickness, double tilt, Color color, Detail detail) {
            const double length = (right-left-thickness*std::abs(std::sin(tilt)))/std::cos(tilt);
            const Vec3 offset{(left+right-w)/2,random(-0.5,0.5)*(d-depth),z};
            add(p+turn.rotate(offset),{length,depth,thickness},color,detail,
                turn*Quat::axisAngle({0,1,0},tilt));
        };
        if (rng()%2) {
            // Crushed carton with two uneven flaps rising from the crease.
            const double h = w*random(0.05,0.42), split = w*random(0.27,0.73);
            add(p,{w,d,h},kraft,Detail::plain,turn);
            section(0,split,d,h,0.018*w,random(0.08,0.40),cardboard,Detail::carton);
            section(split,w,d*random(0.65,1),h,0.018*w,-random(0.08,0.40),kraft,Detail::plain);
        } else {
            // Keep both sloping ends full depth so the projected sack covers w × d.
            constexpr Color colors[] = {charcoal,slate,plastic,0x80b9ce,0xe9ece3,0x438d83};
            const Color color = colors[rng()%std::size(colors)];
            const double h = w*random(0.12,0.57);
            const double a = w*random(0.16,0.35), b = w*random(0.16,0.35);
            section(a,w-b,d,0,h,0,color,Detail::bag);
            section(0,a,d,0,0.45*a,-std::atan2(0.8*h,a),color,Detail::bag);
            section(w-b,w,d,0,0.45*b,std::atan2(0.8*h,b),color,Detail::bag);
        }
    }

    // Random cuts leave room for one independently positioned item per piece.
    // This lets even a dense draw fill its budget without overlapping or retrying.
    void divide(Surface s, std::vector<Surface>& pieces) {
        const Vec3 size = s.hi-s.lo;
        if (std::min(size.x,size.y) < 1e-8) return;
        const int axis = size.x > size.y ? 0 : 1;
        if (size[axis] <= 0.85) {
            pieces.push_back(s);
            return;
        }
        auto other = s;
        other.lo[axis] = s.hi[axis] = s.lo[axis]+random(0.3,0.7)*size[axis];
        divide(s,pieces);
        divide(other,pieces);
    }

    double litter(Surface s, double area) {
        const double scale = std::sqrt(area/s.area());
        const double w = scale*(s.hi.x-s.lo.x), d = scale*(s.hi.y-s.lo.y);
        // Allow yaw in the remaining margin. Each rotated side extends by at
        // most the other side times the angle in radians.
        const double limit = std::min(sim::pi/4,(1/scale-1)*std::min(w/d,d/w));
        const double angle = random(-limit,limit);
        const double c = std::cos(angle), a = std::abs(std::sin(angle));
        const double rx = (w*c+d*a)/2, ry = (d*c+w*a)/2;
        const Vec3 p{random(s.lo.x+rx,s.hi.x-rx),random(s.lo.y+ry,s.hi.y-ry),s.hi.z};
        const Quat turn = Quat::axisAngle({0,0,1},angle+(rng()%2)*sim::pi);
        const double clearance = maxCartonHeight-p.z, width = std::min(w,d);
        // Base heights on the short side, even on narrow counter rims.
        // The tallest folded lid stays below 0.75 times its width.
        if (rng()%2 && 0.75*width <= clearance) {
            if (w > d) debris(p,turn*Quat::axisAngle({0,0,1},sim::pi/2),d,w);
            else debris(p,turn,w,d);
        } else if (rng()%2) {
            constexpr Color colors[] = {charcoal,slate,plastic};
            bag(p,{w,d,std::min(clearance,width*random(1,1.3))},colors[rng()%3],turn);
        } else {
            const double height = std::min(clearance,width*random(0.35,0.85));
            add(p,{w,d,height},rng()%2 ? kraft : cardboard,Detail::carton,turn);
        }
        return w*d;
    }

    void clutter(ApartmentTrash trash, IndoorLayout& layout) {
        const double shared = (trash.livingRoom+trash.kitchen+trash.bedroom+trash.bathroom)/4.0;
        const double levels[] = {double(trash.livingRoom),shared,double(trash.kitchen),
                                 double(trash.bedroom),double(trash.bathroom)};
        if (shared > 0) rng.seed(std::random_device{}());
        const auto fixed = boxes.size();
        for (std::size_t r = 0; r < layout.spaces.size(); ++r) {
            const auto& floor = boxes[r];
            std::vector<Surface> surfaces{{floor.center-floor.half,floor.center+floor.half}};
            for (auto i = layout.firstBox; i < fixed; ++i) {
                const auto& box = boxes[i];
                const Vec3 delta = box.center-floor.center;
                if (std::abs(delta.x) >= floor.half.x || std::abs(delta.y) >= floor.half.y) continue;
                const auto detail = finishes[i-layout.firstBox].detail;
                if (detail != Detail::support && detail != Detail::basin) continue;
                surfaces.push_back({box.center-box.half,box.center+box.half});
                if (detail == Detail::basin)
                    subtractFootprint(surfaces,box.center,{box.half.x*basinWidth,box.half.y*basinDepth,1});
            }
            if (r == living) subtractFootprint(surfaces,roomPad,{1,1,1});
            for (std::size_t i = 2*layout.spaces.size(); i < fixed; ++i)
                subtractFootprint(surfaces,boxes[i].center,boxes[i].half);

            double available = 0;
            for (const auto& s : surfaces) available += s.area();
            layout.flatArea += available;
            if (!levels[r]) continue;
            std::vector<Surface> pieces;
            for (const auto& s : surfaces) divide(s,pieces);
            std::shuffle(pieces.begin(),pieces.end(),rng);
            const double fraction = 0.9*std::min(levels[r],100.0)/100;
            double remaining = fraction*available;
            for (const auto& piece : pieces) {
                if (remaining <= 1e-9) break;
                // Every piece can supply at least its share. Trim the last to fit.
                const double area = litter(piece,std::min(remaining,piece.area()*random(fraction,1)));
                layout.trashArea += area;
                remaining -= area;
            }
        }
    }
};

} // namespace

Map apartmentMap(ApartmentTrash trash) {
    Map map;
    auto& layout = map.indoor;
    floorPlan(layout);
    layout.enclose(map.obstacles);
    Furniture furniture{map.obstacles,{}};
    furniture.livingRoom();
    furniture.kitchenette();
    furniture.backRooms();
    furniture.clutter(trash,layout);

    map.appearance.obstacleTexture =
        [spaces = layout.spaces, walls = layout.walls, first = layout.firstBox, finishes = std::move(furniture.finishes)]
        (std::size_t i, int axis, Vec3 p, Vec3 h, Color) {
            if (i < spaces.size()) return floorColor(i,p.x+spaces[i].center.x,p.y+spaces[i].center.y);
            if (i >= first) return furnitureColor(finishes[i-first],axis,p,h);
            if (axis == 2 || i < 2*spaces.size()) return 0xfff7e7u;
            const auto& wall = walls[i-2*spaces.size()];
            return wallColor(wall,spaces[wall.space],axis,p,h);
        };
    return map;
}

} // namespace demo
