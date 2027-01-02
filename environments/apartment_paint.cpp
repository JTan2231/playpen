#include "apartment.hpp"
#include "paint.hpp"
#include "../graphics/font.hpp"
#include <algorithm>
#include <cmath>
#include <string_view>
#include <utility>

namespace environments::apartment {
namespace {

using sim::Vec3;

constexpr Color maple = 0xf2cfa0, plank = 0xc5956c;
constexpr Color tile = 0xe6e9de, stone = 0xc8d6d4, grout = 0x9dafae;
constexpr Color border = 0x3c747f, rug = 0xcb7554, weave = 0xffdbad;
constexpr Color ink = 0x253348, cream = 0xfff3db;
constexpr Color frame = 0x814e3a, paper = 0xfffdf5;

double grain(double along, double across) {
    const double rings = 98*across+2*std::sin(3*along+15*across);
    return 0.6*std::sin(rings)+0.4*std::sin(2.7*rings);
}

double fleck(double x, double y) {
    unsigned n = unsigned(int(std::floor(x)))*2654435761u ^ unsigned(int(std::floor(y)))*2246822519u;
    n ^= n >> 16;
    return (n & 255)/255.0;
}

Color carpet(double x, double y) {
    return mix(0x92806d,0xe0d3be,0.6*fleck(120*x,120*y)+0.4*fleck(40*x,40*y));
}

Color floorColor(const RoomPaint& room, double x, double y) {
    if (room.floor == FloorPaint::carpet) return carpet(x,y);
    if (room.floor == FloorPaint::hexTiles) {
        // Two staggered rows of centers. Tile size is the distance across flats.
        for (double offset : {0.0,0.5}) {
            const double u = x/room.tileSize-offset, v = y/(std::sqrt(3.0)*room.tileSize)-offset;
            const double dx = std::abs(u-std::round(u)), dy = std::abs(v-std::round(v));
            if (dx < 0.49 && dx+3*dy < 0.98) {
                const double tone = 0.5+0.5*std::sin(13*std::round(u)+7*std::round(v)+3*offset);
                return mix(0x716b64,0x9b9287,tone);
            }
        }
        return 0xc6bcb0;
    }
    if (room.floor == FloorPaint::tiles) {
        const double u = x/room.tileSize, v = y/room.tileSize;
        if (std::abs(u-std::round(u)) < 0.016 || std::abs(v-std::round(v)) < 0.016) return grout;
        return (int(std::floor(u))+int(std::floor(v)))%2 ? stone : tile;
    }
    // Stagger the joints in the floorboards.
    const bool oak = room.floor == FloorPaint::paleOak;
    if (oak) std::swap(x,y);
    const double row = y/0.27, board = x/1.7 + 0.43*std::floor(row);
    const bool joint = row-std::floor(row) < 0.045 || board-std::floor(board) < 0.009;
    const bool dark = (int(std::floor(row))+int(std::floor(board)))%2;
    if (oak) {
        if (joint) return 0xa29481;
        return mix(0xb3a28e,0xece2d2,(dark ? 0.38 : 0.68)+0.12*grain(x,y));
    }
    return joint ? plank : dark ? apartmentWood : maple;
}

Color wallColor(WallPaint paint, double x, double half, double z) {
    if (paint == WallPaint::warmGray) return z < 0.12 ? 0xfffdf8 : 0xe3dfda;
    if (paint == WallPaint::stoneTiles) {
        const double u = x/0.6, v = z/0.3;
        return u-std::floor(u) < 0.01 || v-std::floor(v) < 0.02 ? 0x908981 : 0xb9b3aa;
    }
    if (paint == WallPaint::tiles) {
        const double u = x/0.4, v = z/0.4;
        return u-std::floor(u) < 0.04 || v-std::floor(v) < 0.04 ? 0xeafaf6 : 0xa5d4cb;
    }
    if (z < 0.16 || (z > 1.04 && z < 1.11)) return 0xfff7e7;
    if (z >= 1.04) {
        // Wall segments start on a 25 cm grid, so stripes line up over doorways.
        const double u = (x+half)/0.25;
        const double d = std::abs(u-std::floor(u)-0.5);
        if (d < 0.18) return 0xe5d5bd;
        return d < 0.23 ? 0xfaf0df : 0xf1e4ce;
    }
    if (paint == WallPaint::paneling) {
        const double u = x/0.32;
        const double seam = u-std::round(u);
        if (std::abs(seam) < 0.05) return seam < 0 ? 0x839f9b : 0xb9cfca;
    }
    return 0x9eb7b3;
}

// Sample the same 5x7 type as the HUD, centered on each label.
bool printed(std::string_view label, double x, double y) {
    const double u = x+3*label.size()-0.5, v = y+3.5;
    if (u < 0 || u >= 6*label.size() || v < 0 || v >= 7) return false;
    const int col = int(u)%6;
    return col < 5 && (graphics::glyph(label[int(u)/6])[col] & (1 << int(v)));
}

Color calendar(double x, double y, Color background) {
    constexpr Color red = 0xd84a3e, graphite = 0x34445a;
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

// Use world coordinates so a decoration lines up across separate wall segments.
// On a wall, positive u points to the right when viewed from inside the room.
Color decorate(const RoomPaint& room, int axis, int sign, double x, double y, Color background) {
    const int right = axis == 2 ? 1 : axis == 1 ? sign : -sign;
    for (const auto& d : room.decorations) {
        if (d.axis != axis || (axis != 2 && d.sign != sign)) continue;
        const double u = right*(x-d.x)/(d.width/2), v = (y-d.y)/(d.height/2);
        const double edge = std::max(std::abs(u),std::abs(v));
        if (edge >= 1) continue;
        switch (d.paint) {
            case DecorationPaint::carpet:
                return mix(carpet(x,y),0xe3dccc,0.42);
            case DecorationPaint::blinds: {
                const double panel = d.width > 1.6 ? 2*std::abs(u)-1 : u;
                if (v < -0.94 || std::abs(panel) > 0.985) return 0x79736c;
                if (v > 0.92) return 0xe3dfd6;
                if (std::abs(std::abs(panel)-0.73) < 0.01) return 0xfaf9ed;
                const double slat = (y-d.y)/0.045;
                return mix(0xaaa69e,0xf7f6ee,slat-std::floor(slat));
            }
            case DecorationPaint::panelDoor:
            case DecorationPaint::louverDoor:
            case DecorationPaint::closet: {
                const bool closet = d.paint == DecorationPaint::closet;
                if (edge > 0.94) return 0x706962;
                const double leaf = closet ? std::abs(4*std::abs(u)-1.88)-0.94 : u;
                if (std::abs(leaf) > 0.92) return 0x49423e;
                const double knob = closet ? std::abs(u)-0.49 : u-0.74;
                if (std::hypot(knob*d.width,(v+0.08)*d.height) < 0.075) return 0xd2cabb;
                const double inset = std::min(0.72-std::abs(leaf),0.4-std::abs(std::abs(v-0.09)-0.48));
                if (inset < 0) return 0x9e9790;
                if (d.paint == DecorationPaint::louverDoor)
                    return y/0.033-std::floor(y/0.033) < 0.36 ? 0x605b56 : 0x8a837c;
                return inset < 0.035 ? 0x746d65 : inset < 0.06 ? 0xbab3aa : 0x948e88;
            }
            case DecorationPaint::towelBar:
                if (std::hypot((std::abs(u)-0.9)*d.width/d.height,v) < 0.92) return 0x92887d;
                return std::abs(u) < 0.9 && std::abs(v) < 0.2 ? 0x746d62 : background;
            case DecorationPaint::rug: {
                const bool diamond = std::abs(std::abs(u)+std::abs(v)-0.6) < 0.04;
                return diamond || (edge > 0.86 && edge < 0.93) ? weave : rug;
            }
            case DecorationPaint::runner: {
                const double across = std::abs(u)*0.82, along = y-d.y;
                const double wave = std::abs(along-std::round(along));
                if (across > 0.73 || std::abs(across+wave-0.38) < 0.035) return border;
                return across > 0.67 ? weave : apartmentRunner;
            }
            case DecorationPaint::mirror:
                return edge < 0.38/0.43 ? 0xb2d9e6 : 0x436779;
            case DecorationPaint::litMirror:
                if (edge > 0.95) return 0x99a3a5;
                if (edge > 0.88) return white;
                return mix(0x94a4ad,0xdee4e6,0.5+0.3*v-0.2*u);
            case DecorationPaint::entryDoor:
                if (edge > 0.94) return 0xb6afa3;
                if (std::abs(u+0.76) < 0.08 && std::abs(v) < 0.12) return 0x424149;
                if (std::abs(u) < 0.03 && std::abs(v-0.5) < 0.015) return ink;
                if (std::abs(u) < 0.23 && std::abs(v-0.28) < 0.15)
                    return std::abs(v-0.38) < 0.018 ? 0xb75a47 : 0xfefdf8;
                return 0xe4e0d7;
            case DecorationPaint::curtains: {
                const double pleat = 10*u;
                if (v > 0.94 && v < 0.96 && std::abs(pleat-std::round(pleat)) < 0.26)
                    return 0xc4bca7;
                return mix(0x282733,0x534f59,0.5+0.5*std::cos(sim::pi*pleat));
            }
            case DecorationPaint::television:
                if (edge > 0.96) return 0x101017;
                return mix(0x171822,0x383640,0.46+0.3*v-0.18*u);
            case DecorationPaint::abstract: {
                if (edge > 0.96) return 0x585250;
                const double wave = 0.18*std::sin(5*u)+0.09*std::cos(28*u);
                const double brush = std::abs(v-wave+0.09*std::sin(39*u+5*v));
                return brush < 0.11 ? 0x536580 : brush < 0.29 ? 0xa0b1c4 : paper;
            }
            case DecorationPaint::window: {
                const double dx = 1.34*std::abs(u), dy = 0.78*std::abs(v);
                if (dx > 1.26 || dy > 0.7 || dx < 0.045 || dy < 0.045) return 0xfff9ef;
                return 0.78*v < -0.47+0.20*dx ? 0x699e96 : 0x99d7ed;
            }
            case DecorationPaint::landscape: {
                const double dx = 1.07*u, dy = 0.59*v;
                if (std::abs(dx) > 1 || std::abs(dy) > 0.52) return frame;
                if (dy < -0.13+0.29*std::abs(dx-0.23)) return 0x458987;
                return std::hypot(dx-0.44,dy-0.24) < 0.19 ? 0xf99a38 : 0xffdfb7;
            }
            case DecorationPaint::calendar:
                return calendar(0.4*u,0.35*v,background);
            case DecorationPaint::planet:
            case DecorationPaint::sailboat: {
                const double inset = std::min(1-std::abs(u),1.35*(1-std::abs(v)));
                if (inset < 0.06) return frame;
                if (inset < 0.14) return paper;
                return d.paint == DecorationPaint::planet ? planet(u,1.35*v) : sailboat(u,1.35*v);
            }
        }
    }
    return background;
}

Color furnitureColor(Finish finish, int axis, Vec3 p, Vec3 h) {
    if (finish.detail == Detail::granite) {
        const double x = p[axis == 0 ? 1 : 0], y = p[axis == 2 ? 1 : 2];
        const double stone = 0.7*fleck(90*x,90*y)+0.3*fleck(220*x,220*y);
        finish.color = stone < 0.28 ? 0x514e4c : mix(finish.color,white,stone);
    }
    if (axis == 1 && p.y < 0) {
        const double inset = std::min(h.x-std::abs(p.x),h.z-std::abs(p.z));
        if (finish.detail == Detail::mirror && inset > 0.03)
            return mix(0x8b9396,0xe8e6e0,0.55+0.23*p.z/h.z-0.12*p.x/h.x);
        if (finish.detail == Detail::shaker && inset > 0.06)
            return mix(finish.color,0x80796f,inset < 0.07 ? 0.5 : 0.22);
    }
    if (finish.detail == Detail::walnut && axis == 1)
        finish.color = mix(finish.color,0x372d2b,0.2+0.2*grain(p.x,p.z));
    if (finish.detail == Detail::quilt) {
        const double x = p[axis == 0 ? 1 : 0]/0.24, y = p[axis == 2 ? 1 : 2]/0.24;
        const double dx = x-std::round(x), dy = y-std::round(y);
        if (std::abs(dx*dx+dy*dy-0.29) < 0.04) finish.color = paper;
    }
    if (finish.detail == Detail::grille && axis != 0) {
        const double slat = p[axis == 2 ? 1 : 2]/0.045;
        if (slat-std::floor(slat) < 0.56) return 0x414148;
    }
    if (finish.detail == Detail::monitor && axis == 1 && p.y < 0) {
        const double u = p.x/h.x, v = p.z/h.z;
        if (std::abs(u) < 0.94 && std::abs(v) < 0.9) {
            if (u < -0.77 || u > 0.47 || v < -0.56 || v > 0.64) return 0xeceef5;
            if (u < -0.24 && u > -0.73 && v > 0.28 && std::fmod(v,0.09) < 0.02) return paper;
            return 0x272730;
        }
    }
    if (axis != 2) return mix(finish.color,ink,axis == 0 ? 0.32 : 0.16);
    const double u = p.x/h.x, v = p.y/h.y;
    switch (finish.detail) {
        case Detail::pizza:
            if (printed("PIZZA",u/0.05,-v/0.075)) return paper;
            if (std::max(std::abs(u),std::abs(v)) > 0.9) break;
            return std::abs(v) < 0.38 || std::abs(v) > 0.8 || std::abs(u) > 0.8 ? 0x9c3033 : paper;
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
        case Detail::burners: {
            const double r = std::hypot(std::abs(u)-0.48,std::abs(v)-0.47);
            return r < 0.34 && std::fmod(r,0.08) < 0.04 ? 0x85817e : 0x222226;
        }
        case Detail::sink: {
            const double x = u/basinWidth, y = v/basinDepth;
            const double r = x*x+y*y;
            if (r > 1) break;
            if (r < 0.015) return 0x595656;
            return mix(finish.color,0x6c604c,0.1+0.4*r*r+0.12*y);
        }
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

} // namespace

void applyPaint(Map& map, std::vector<RoomPaint> rooms, std::vector<Finish> finishes) {
    std::vector<Vec3> centers;
    for (std::size_t i = 0; i < map.indoor.firstBox; ++i)
        centers.push_back(map.obstacles[i].center);

    map.appearance.obstacleTexture =
        [rooms = std::move(rooms), walls = map.indoor.walls, centers = std::move(centers), pad = map.indoor.launchPad,
         finishes = std::move(finishes)](std::size_t i, int axis, Vec3 p, Vec3 h, Color base) {
            if (i >= centers.size()) {
                const auto part = i-centers.size();
                return part < finishes.size() ? furnitureColor(finishes[part],axis,p,h) : base;
            }
            const auto world = p+centers[i];
            if (i < rooms.size()) {
                const auto& room = rooms[i];
                const auto c = floorColor(room,world.x,world.y);
                return padPaint(world.x,world.y,pad,decorate(room,2,0,world.x,world.y,c));
            }
            if (axis == 2 || i < 2*rooms.size()) return 0xfff7e7u;
            const auto& wall = walls[i-2*rooms.size()];
            const auto& room = rooms[wall.space];
            const auto c = wallColor(room.walls,p[1-axis],h[1-axis],world.z);
            if (wall.axis != axis || wall.sign*p[axis] >= 0) return c;
            return decorate(room,axis,wall.sign,world[1-axis],world.z,c);
        };
}

} // namespace environments::apartment
