#pragma once

#include <cmath>

namespace sim {

constexpr double pi = 3.14159265358979323846;

struct Vec3 {
    double x = 0, y = 0, z = 0;

    double& operator[](int i) { return i == 0 ? x : i == 1 ? y : z; }
    double operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3& operator+=(Vec3 b) { x += b.x; y += b.y; z += b.z; return *this; }
    Vec3& operator-=(Vec3 b) { x -= b.x; y -= b.y; z -= b.z; return *this; }
    Vec3& operator*=(double s) { x *= s; y *= s; z *= s; return *this; }
};

inline Vec3 operator+(Vec3 a, Vec3 b) { return a += b; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return a -= b; }
inline Vec3 operator*(Vec3 a, double s) { return a *= s; }
inline Vec3 operator*(double s, Vec3 a) { return a *= s; }
inline Vec3 operator/(Vec3 a, double s) { return a *= 1 / s; }
inline Vec3 product(Vec3 a, Vec3 b) { return {a.x*b.x, a.y*b.y, a.z*b.z}; }
inline double dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}
inline double length(Vec3 v) { return std::sqrt(dot(v, v)); }
inline Vec3 normalized(Vec3 v) {
    const double n = length(v);
    return n > 0 ? v / n : Vec3{};
}

// A unit quaternion maps local directions to world directions.
struct Quat {
    double w = 1;
    Vec3 v;

    static Quat axisAngle(Vec3 unitAxis, double angle) {
        return {std::cos(angle * 0.5), unitAxis * std::sin(angle * 0.5)};
    }
    Quat operator*(Quat b) const {
        return {w*b.w - dot(v, b.v), w*b.v + b.w*v + cross(v, b.v)};
    }
    Vec3 rotate(Vec3 p) const {
        const Vec3 t = 2 * cross(v, p);
        return p + w*t + cross(v, t);
    }
    Vec3 inverseRotate(Vec3 p) const { return Quat{w, -v}.rotate(p); }

    void advance(Vec3 worldOmega, double dt) {
        const Quat delta = Quat{0, worldOmega * (dt * 0.5)} * *this;
        w += delta.w;
        v += delta.v;
        const double scale = 1 / std::sqrt(w*w + dot(v, v));
        w *= scale;
        v *= scale;
    }
};

} // namespace sim
