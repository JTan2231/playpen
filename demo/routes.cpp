#include "routes.hpp"
#include <algorithm>

namespace demo {

using namespace sim;
using namespace robots;

Vec3 course(double distance) {
    double s = std::fmod(distance, lap);
    const double sign = s < lap/2 ? 1 : -1;
    if (sign < 0) s -= lap/2;
    if (s < straight) return sign * Vec3{s - straight/2, -bend, 0};
    const double a = (s - straight) / bend;
    return sign * Vec3{straight/2 + bend*std::sin(a), -bend*std::cos(a), 0};
}

constexpr double takeoff = 0.4, shutdown = 22.8;

std::optional<Target> roomCircuit(double t) {
    if (t < takeoff || t >= shutdown) return std::nullopt;
    constexpr Waypoint start{double(orbitStart)/tickRate, {0, 0, roomHeight}, 0};
    constexpr Waypoint end{double(orbitEnd)/tickRate, start.p, 2*pi};
    if (t <= start.t) return transit(t, {takeoff, localStart, 0}, start);
    if (t >= end.t) return transit(t, end, {shutdown, {0, 0, 0.085}, 2*pi});

    // Integrate a smooth ramp up to cruising angular speed. Mirror it at
    // the end so the ellipse closes over the launch pad at rest.
    constexpr double ramp = 1.8, cruise = 2*pi / (end.t - start.t - ramp);
    const double elapsed = std::min(t - start.t, end.t - t);
    const double sign = t - start.t < end.t - t ? 1 : -1;
    const double u = std::min(elapsed/ramp, 1.0);
    const double w = cruise*u*u*(3-2*u);
    const double alpha = sign*cruise*6*u*(1-u)/ramp;
    const double angle = sign*cruise*(elapsed < ramp ? ramp*u*u*u*(1-0.5*u) : elapsed - ramp/2);
    const double c = std::cos(angle), s = std::sin(angle);
    const Vec3 radial{-roomRadiusX*c, -roomRadiusY*s, 0};
    const Vec3 tangent{roomRadiusX*s, -roomRadiusY*c, 0};
    // The orbit center is one X radius ahead of the launch marker.
    return Target{{roomRadiusX + radial.x, radial.y, start.p.z}, w*tangent, alpha*tangent - w*w*radial,
            std::atan2(-radial.y, -radial.x), cross(radial, w*tangent).z / dot(radial, radial)};
}

std::optional<Target> apartmentTour(double t) {
    if (t < takeoff || t >= shutdown) return std::nullopt;

    // Overlap perpendicular legs to round the hallway turns. Sum the
    // displacement along each leg in the pilot's pad-relative frame.
    Target aim{localStart, {}, {}, 0, 0};
    Vec3 from = localStart;
    double heading = 0;
    auto leg = [&](double start, double end, Vec3 to, double yaw) {
        const auto step = transit(std::clamp(t,start,end), {start,{},0}, {end,to-from,yaw-heading});
        aim.position += step.position;
        aim.velocity += step.velocity;
        aim.acceleration += step.acceleration;
        aim.yaw += step.yaw;
        aim.yawRate += step.yawRate;
        from = to;
        heading = yaw;
    };
    constexpr double hall = -roomPad.x;
    leg(takeoff, 2.6, {0,0,roomHeight}, 0.9);
    leg(2.0, 5.8, {hall+2.5,0,roomHeight}, 0.35); // Kitchen
    leg(5.8, 8.4, {hall,0,roomHeight}, 1.5);
    leg(6.7, 10.3, {hall,5,roomHeight}, 3.0);
    leg(9.0, 11.4, {hall-2.2,5,roomHeight}, 3.1); // Bedroom
    leg(11.4, 13.9, {hall,5,roomHeight}, 1.8);
    leg(12.8, 15.4, {hall,7.8,roomHeight}, 1.5);  // Bathroom
    leg(15.4, 19.4, {hall,0,roomHeight}, 2.9);
    leg(17.6, 20.9, {0,0,roomHeight}, 2.0);       // Living room
    leg(20.4, shutdown, {0,0,0.085}, 1.0);
    return aim;
}

std::optional<Target> courseFlight(double t) {
    if (t < takeoff || t >= shutdown) return std::nullopt;
    constexpr Waypoint path[] = {
        {takeoff, quadStart, 0},
        {3.2,  {pad.x, 0, 1.65}, 0},
        {7.2,  {1.9, -1.3, 1.45}, 0.45},
        {10.4, {3.5, 0.6, 1.8}, 1.5},
        {14.5, {-0.1, 0.8, 1.55}, 3.0},
        {18.0, {-3.4, -1.15, 1.3}, 4.0},
        {20.4, {pad.x, 0, 1.1}, 5.4},
        {shutdown, {pad.x, 0, 0.085}, 2*pi}
    };
    int i = 1;
    while (path[i].t < t) ++i;
    return transit(t, path[i-1], path[i]);
}

} // namespace demo
