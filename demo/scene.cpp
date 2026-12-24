#include "scene.hpp"
#include <algorithm>
#include <iterator>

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

Scene::Scene(const Scenario* preset) : scenario(preset) {
    world.obstacles = {
        {{0, 0, -0.12}, {5.65, 3.25, 0.12}, 1.0},    // ground
        {{-0.48, 0.58, 0.37}, {0.86, 0.23, 0.37}},  // short wall
        {{1.32, -0.49, 0.28}, {0.42, 0.42, 0.28}},
        {{2.36, -0.49, 0.46}, {0.42, 0.42, 0.46}},
        {{2.36, 0.55, 0.21}, {0.42, 0.42, 0.21}},
        {{-4.68, 2.66, 0.21}, {0.65, 0.24, 0.21}},
        {{4.68, -2.66, 0.21}, {0.65, 0.24, 0.21}}
    };
    world.bodies = {Rover::chassis(course(startLine) + Vec3{Rover::axle, 0, Rover::rideHeight}),
                    Quadcopter::chassis(pad + Vec3{0,0,0.095})};
}

// Pure pursuit steers towards a point ahead of the rear axle. Only the
// steering angle and four motor torques go to the vehicle model.
static void drive(Scene& scene) {
    Body& b = scene.world.bodies[0];
    const Vec3 rear = b.localToWorld({-Rover::axle,0,0});
    double& s = scene.distance;
    const Vec3 here = course(s + startLine);
    const Vec3 tangent = normalized(course(s + startLine + 0.001) - here);
    s = std::max(0.0, s + dot(rear - here, tangent));
    const Vec3 goal = b.orientation.inverseRotate(course(s + startLine + 0.90) - rear);
    const double curvature = 2*goal.y / std::max(0.01, goal.x*goal.x + goal.y*goal.y);
    const double steer = std::atan(2*Rover::axle*curvature);
    const double cruise = std::clamp(1.6*(2*lap - s) - 0.68*dot(tangent, b.velocity), -0.5, 2.5);
    Motors torque;
    for (int i = 0; i < 4; ++i) {
        const Vec3 m = Rover::mount(i);
        const double speed = cruise * std::hypot(1 - m.y*curvature, (m.x + Rover::axle)*curvature);
        torque[i] = 1.65 * (speed - Rover::radius*scene.rover.wheels[i].speed);
    }
    if (scene.ticks < launch) torque = {};
    if (const auto* preset = scene.scenario)
        preset->apply(torque, scene.ticks, preset->roverStart, Rover::maxTorque);
    scene.rover.drive(b, scene.world.obstacles, torque, steer, Scene::dt);
}

struct Waypoint { double t; Vec3 p; double yaw; };

static Motors pilot(const Body& b, Vec3 gravity, double t) {
    // Stop at each waypoint with zero reference velocity and acceleration.
    constexpr Waypoint path[] = {
        {0.4,  {pad.x, 0, 0.095}, 0},
        {3.2,  {pad.x, 0, 1.65}, 0},
        {7.2,  {1.9, -1.3, 1.45}, 0.45},
        {10.4, {3.5, 0.6, 1.8}, 1.5},
        {14.5, {-0.1, 0.8, 1.55}, 3.0},
        {18.0, {-3.4, -1.15, 1.3}, 4.0},
        {20.4, {pad.x, 0, 1.1}, 5.4},
        {22.8, {pad.x, 0, 0.085}, 2*pi}
    };
    if (t < path[0].t || t >= path[std::size(path)-1].t) return {};
    int i = 1;
    while (path[i].t < t) ++i;
    const auto& a = path[i-1];
    const auto& z = path[i];
    const double span = z.t - a.t;
    const double u = (t - a.t) / span;
    const double f = u*u*u*(10 + u*(-15 + 6*u));
    const double df = 30*u*u*(1-u)*(1-u) / span;
    const double ddf = 60*u*(1-u)*(1-2*u) / (span*span);
    const Vec3 step = z.p - a.p;
    const Vec3 error = a.p + f*step - b.position;
    const Vec3 demand = ddf*step + 4.0*error + 3.1*(df*step - b.velocity) - gravity;

    // Tilt the thrust axis to control horizontal acceleration. Differential
    // thrust controls roll/pitch and counter-rotating pairs control yaw.
    const Quat q = b.orientation;
    const Vec3 local = q.inverseRotate(demand);
    const Vec3 rate = q.inverseRotate(b.omega);
    const Vec3 front = q.rotate({1,0,0});
    const double yaw = a.yaw + f*(z.yaw - a.yaw);
    const double headingError = std::remainder(yaw - std::atan2(front.y, front.x), 2*pi);
    Vec3 moment = 6.5*cross({0,0,1}, normalized(local)) - 1.06*rate;
    moment.z = 0.45*headingError + 0.35*(df*(z.yaw - a.yaw) - rate.z);
    const double collective = local.z / b.invMass;
    Motors command;
    for (int j = 0; j < 4; ++j) {
        const Vec3 m = Quadcopter::mount(j);
        const double lift = 0.25*(collective + moment.x/m.y - moment.y/m.x
                            - Quadcopter::spin(j)*moment.z/Quadcopter::reactionArm);
        command[j] = std::sqrt(std::max(0.0, lift) / Quadcopter::thrustCoeff);
    }
    return command;
}

void Scene::step() {
    drive(*this);
    auto command = pilot(drone(), world.gravity, time());
    if (scenario) scenario->apply(command, ticks, scenario->quadStart, Quadcopter::maxSpeed);
    quad.fly(world.bodies[1], command, dt);
    world.step(dt);
    ++ticks;
}

} // namespace demo
