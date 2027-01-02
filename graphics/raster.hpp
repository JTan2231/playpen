#pragma once

#include "color.hpp"
#include "font.hpp"
#include "../physics/math.hpp"
#include <algorithm>
#include <type_traits>
#include <vector>

namespace graphics {

using sim::Vec3;
using sim::Quat;

constexpr int width = 1024, height = 640;
constexpr int pitch = 2*width;
constexpr double ca = 0.9659258263, sa = 0.2588190451;
constexpr double ce = 0.7547095802, se = 0.6560590290;
constexpr Vec3 eye{sa*ce, -ca*ce, se};

inline void text(Color* image, int x, int y, const char* str, Color ink, int size = 2, int stride = width) {
    for (; *str && x+5*size <= stride; ++str, x += 6*size) {
        const auto* columns = glyph(*str);
        for (int j = 0; j < 7*size; ++j)
            for (int i = 0; i < 5*size; ++i)
                if (columns[i/size] & (1 << (j/size))) image[(y+j)*stride + x+i] = ink;
    }
}

inline Color average(Color a, Color b, Color c, Color d) {
    constexpr Color rb = 0xff00ff, g = 0x00ff00;
    return ((((a&rb) + (b&rb) + (c&rb) + (d&rb)) >> 2) & rb) |
           ((((a&g) + (b&g) + (c&g) + (d&g)) >> 2) & g);
}

inline Color shade(Color c, Vec3 normal) {
    const double light = 0.70 + 0.27*normal.z - 0.22*normal.x - 0.13*normal.y;
    return light <= 1 ? mix(0,c,light) : mix(c,0xffffff,light-1);
}

struct Sample { Color rgb; float depth; };

struct Raster {
    std::vector<Sample> samples = std::vector<Sample>(pitch * height*2);
    int originX = width, originY = 606;
    double scale = 74;

    // Orthographic camera, two samples per axis.
    Vec3 project(Vec3 p) const {
        return {originX + 2*scale*(ca*p.x + sa*p.y),
                originY + 2*scale*(se*(sa*p.x - ca*p.y) - ce*p.z), dot(p,eye)};
    }

    Vec3 unproject(int x, int y, double depth) const {
        const double u = (x-originX)/(2*scale), v = (y-originY)/(2*scale);
        const double along = se*v + ce*depth;
        return {ca*u + sa*along, sa*u - ca*along, se*depth - ce*v};
    }

    // Scanline interpolation of screen-space triangles, including depth.
    template<class Paint>
    void paintTriangle(Vec3 a, Vec3 b, Vec3 c, Paint paint, double opacity = 1) {
        if (a.y > b.y) std::swap(a,b);
        if (a.y > c.y) std::swap(a,c);
        if (b.y > c.y) std::swap(b,c);
        const int start = std::max(0, int(std::ceil(a.y)));
        const int end = std::min(2*height, int(std::ceil(c.y)));
        if (start >= end) return;
        const Vec3 slope = (c-a)/(c.y-a.y);
        for (int y = start; y < end; ++y) {
            const Vec3 u = y < b.y ? a : b, v = y < b.y ? b : c;
            Vec3 l = a + slope*(y-a.y), r = u + (v-u)*((y-u.y)/(v.y-u.y));
            if (l.x > r.x) std::swap(l,r);
            const int x0 = std::max(0, int(std::ceil(l.x)));
            const int x1 = std::min(pitch, int(std::ceil(r.x)));
            if (x0 >= x1) continue;
            const double dz = (r.z-l.z)/(r.x-l.x);
            double z = l.z + (x0-l.x)*dz;
            for (int x = x0; x < x1; ++x, z += dz) {
                Sample& s = samples[y*pitch + x];
                if (z <= s.depth) continue;
                const Color color = paint(x,y,z);
                s = {opacity < 1 ? mix(s.rgb, color, opacity) : color, float(z)};
            }
        }
    }

    void triangle(Vec3 a, Vec3 b, Vec3 c, Color color, double opacity = 1) {
        paintTriangle(a,b,c,[color](int,int,double) { return color; },opacity);
    }

    void quad(Vec3 a, Vec3 b, Vec3 c, Vec3 d, Color color) {
        triangle(a,b,c,color);
        triangle(a,c,d,color);
    }

    // Paint can be a solid color or a function of the face axis and local point.
    template<class Paint>
    void box(Vec3 center, Vec3 half, Paint paint, Quat q = {}) {
        const Vec3 axis[] = {q.rotate({1,0,0}), q.rotate({0,1,0}), q.rotate({0,0,1})};
        for (int i = 0; i < 3; ++i) {
            const int j = (i+1)%3, k = (i+2)%3;
            const Vec3 n = dot(axis[i],eye) < 0 ? -axis[i] : axis[i];
            const Vec3 p = center + half[i]*n;
            const Vec3 u = half[j]*axis[j], v = half[k]*axis[k];
            const Vec3 a = project(p-u-v), b = project(p+u-v), c = project(p+u+v), d = project(p-u+v);
            if constexpr (std::is_integral_v<Paint>) {
                quad(a,b,c,d,shade(paint,n));
            } else {
                auto sample = [&](int x, int y, double depth) {
                    const Vec3 local = q.inverseRotate(unproject(x,y,depth) - center);
                    return shade(paint(i,local),n);
                };
                paintTriangle(a,b,c,sample);
                paintTriangle(a,c,d,sample);
            }
        }
    }

    // Local Z is the cylinder axis. A zero thickness gives a flat disc.
    void cylinder(Vec3 center, double radius, double half, Color color, Quat q = {},
                  double opacity = 1, int sides = 20) {
        Vec3 n = q.rotate({0,0,1});
        if (dot(n, eye) < 0) n = -n;
        const Vec3 cap = project(center + n*half);
        const Vec3 delta = project(center - n*half) - cap;
        const double step = 2*sim::pi/sides;
        const double co = std::cos(step), si = std::sin(step);
        const Color top = shade(color,n);
        Vec3 u{1,0,0};
        Vec3 a = project(center + q.rotate(u)*radius + n*half);
        for (int i = 0; i < sides; ++i) {
            const Vec3 v{u.x*co - u.y*si, u.y*co + u.x*si, 0};
            const Vec3 b = project(center + q.rotate(v)*radius + n*half);
            const Vec3 side = q.rotate(0.5*(u+v));
            if (half && dot(side,eye) > 0)
                quad(a,b,b+delta,a+delta,shade(color,side));
            triangle(cap,a,b,top,opacity);
            a = b;
            u = v;
        }
    }

    void resolve(Color* out, int left, int top, int right, int bottom) const {
        for (int y = top; y < bottom; ++y) {
            const Sample* src = samples.data() + 2*y*pitch;
            for (int x = left; x < right; ++x) {
                const Sample* p = src + 2*x;
                out[y*width+x] = average(p[0].rgb,p[1].rgb,p[pitch].rgb,p[pitch+1].rgb);
            }
        }
    }
};

} // namespace graphics
