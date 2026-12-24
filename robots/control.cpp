#include "control.hpp"
#include <algorithm>

namespace robots {

using namespace sim;

constexpr Vec3 gravity{0,0,-9.81};

Vec3 DrivePlan::tangent(double distance) const {
    return normalized(path(distance + 0.001) - path(distance));
}

double DrivePlan::progress(double distance, Vec3 rear) const {
    const double s = distance + startLine;
    return std::max(0.0, distance + dot(rear - path(s), tangent(s)));
}

void Estimate::update(const Sample<ImuReading>& sample) {
    if (sample.tick <= tick) return;
    const double dt = double(sample.tick - tick) / tickRate;
    tick = sample.tick;
    const auto& measurement = sample.value;
    // The IMU reports the angle traversed over this interval in body
    // axes. Integrate that full rotation to avoid drift on long routes.
    const auto rate = measurement.angularRate;
    orientation = orientation * Quat::axisAngle(normalized(rate),length(rate)*dt);
    velocity += (orientation.rotate(measurement.specificForce) + gravity) * dt;
    position += velocity * dt;
}

// Project visible paint back onto the floor using only the estimated pose.
// Both the dashed lane and the pad marks lie at a known radius from a line
// segment (a single point for the pad). Only correct across the marking.
static void align(Estimate& state, const Sample<RgbFrame>& frame, const CameraMount& lens,
                  const Marking& marking) {
    const auto& [color, center, radius, halfLength] = marking;
    if (frame.tick <= state.frameTick) return;
    state.frameTick = frame.tick;
    const Vec3 origin = state.position + state.orientation.rotate(lens.offset);
    const Quat view = state.orientation * lens.rotation;
    Vec3 correction;
    int count = 0;
    const auto& image = frame.value;
    for (int y = 0; y < image.height; ++y) {
        for (int x = 0; x < image.width; ++x) {
            if (image.pixel(x,y) != color) continue;
            const Vec3 ray = view.rotate(Camera::ray(x,y));
            if (ray.z > -0.2*image.width) continue; // Ignore grazing angles.
            Vec3 offset = origin - (origin.z/ray.z)*ray - center;
            offset.x -= std::clamp(offset.x, -halfLength, halfLength);
            offset.z = 0;
            const double error = radius - length(offset);
            if (std::abs(error) > 0.25) continue;
            correction += error * normalized(offset);
            ++count;
        }
    }
    if (count >= 4) state.position += (0.25/count)*correction;
}

void Driver::observe(int, const Sensors& sensors) {
    state.update(sensors.latest(imu));
    align(state, sensors.latest(camera), sensors.config().lens, plan.lane);
}

// Pure pursuit towards a point ahead of the estimated rear axle.
DriveCommand Driver::command(const Sensors& sensors) {
    const auto& reading = sensors.latest(imu);
    const Vec3 rear = state.position + state.orientation.rotate({-Rover::axle,0,0});
    distance = plan.progress(distance, rear);
    const Vec3 tangent = plan.tangent(distance + plan.startLine);
    const Vec3 goal = state.orientation.inverseRotate(plan.path(distance + plan.startLine + 0.90) - rear);
    const double curvature = 2*goal.y / std::max(0.01, goal.x*goal.x + goal.y*goal.y);
    const double steer = std::atan(2*Rover::axle*curvature);
    const double cruise = std::clamp(1.6*(plan.distance - distance) - 0.68*dot(tangent, state.velocity), -0.5, 2.5);
    Motors torque{};
    if (state.tick < plan.launchTick) return {torque, steer};
    // Without wheel encoders, project each estimated contact velocity onto
    // its rolling direction. This assumes little longitudinal tire slip.
    const Vec3 velocity = state.orientation.inverseRotate(state.velocity);
    for (int i = 0; i < 4; ++i) {
        const Vec3 m = Rover::mount(i);
        const Vec3 rolling{1 - m.y*curvature, (m.x + Rover::axle)*curvature, 0};
        const Vec3 contact{m.x,m.y,-Rover::rideHeight};
        const Vec3 v = velocity + cross(reading.value.angularRate, contact);
        torque[i] = 1.56 * (cruise*length(rolling) - dot(v, normalized(rolling)));
    }
    return {torque, steer};
}

// Stop at each waypoint with zero reference velocity and acceleration.
Target transit(double t, const Waypoint& a, const Waypoint& z) {
    const double span = z.t - a.t;
    const double u = (t - a.t) / span;
    const double f = u*u*u*(10 + u*(-15 + 6*u));
    const double df = 30*u*u*(1-u)*(1-u) / span;
    const double ddf = 60*u*(1-u)*(1-2*u) / (span*span);
    const Vec3 step = z.p - a.p;
    return {a.p + f*step, df*step, ddf*step, a.yaw + f*(z.yaw - a.yaw), df*(z.yaw - a.yaw)};
}

// Skip back to the earliest reachable stop. The preceding leg has already
// been checked and flown, so it remains a fallback even without the host.
void Pilot::planReturn(int cameraPeriod) {
    returnStart = state.tick;
    from.yaw = std::remainder(from.yaw,2*pi);
    home.push_back({returnStart,from});
    for (std::size_t i = trail.size(); i > 0;) {
        const Vec3 p = home.back().view.position;
        std::size_t next = 0;
        while (next+1 < i && !navigation.clear(p,trail[next])) ++next;

        // Outside the central lane, keep the survey speed and acceleration
        // limits even on long shortcuts. Finish on a camera exposure tick.
        const double distance = length(trail[next]-p);
        int span = std::max(legTicks,int(std::ceil(distance*legTicks/maxStep)));
        if (!next) span = inSurvey(p) ? returnTicks : std::max(returnTicks,span);
        const int arrival = home.back().tick + span;
        const int exposure = ((arrival+cameraPeriod-1)/cameraPeriod)*cameraPeriod;
        home.push_back({exposure,{trail[next],next ? from.yaw : 0}});
        i = next;
    }
}

// A new leg starts at rest. Commit to one destination until the next
// boundary, so late packets cannot redirect a turn or interrupt landing.
void Pilot::nextLeg(int boundary, int cameraPeriod, const std::optional<ScanHint>& hint) {
    const bool fresh = hint && hint->tick <= state.tick && state.tick-hint->tick < hintLifetime;
    const bool end = boundary == descentTick();
    from = to;
    if (fresh && (end ? hint->action == ScanAction::extend
                      : hint->action == ScanAction::survey)) {
        Vec3 goal = hint->target.position;
        if (navigation.empty()) {
            for (int i = 0; i < 3; ++i) goal[i] = std::clamp(goal[i],surveyMin[i],surveyMax[i]);
        }
        const Vec3 step = goal-from.position;
        const double distance = length(step);
        if (distance > maxStep) goal = from.position + (maxStep/distance)*step;
        const double turn = std::remainder(hint->target.yaw-from.yaw,2*pi);
        if (std::isfinite(turn) && std::isfinite(distance) && navigation.clear(from.position,goal)) {
            if (end) ++passes;
            trail.push_back(from.position);
            to = {goal,from.yaw + std::clamp(turn,-maxTurn,maxTurn)};
            return;
        }
        unsafeHint = true;
    }

    // Missing guidance also ends the search. The baseline already ends
    // over the pad. From anywhere else, return at altitude before descent.
    landingCommand = fresh && hint->action == ScanAction::land;
    if (!trail.empty()) planReturn(cameraPeriod);
}

Motors Pilot::fly(const Sample<ImuReading>& reading, const Sample<RgbFrame>& image,
                  const SensorConfig& sensors, const std::optional<ScanHint>& hint) {
    const auto& lens = sensors.lens;
    const int previousTick = state.tick;
    state.update(reading);
    const bool fresh = image.tick == state.tick && image.tick > state.frameTick;
    align(state, image, lens, plan.pad);
    if (guided && fresh)
        navigation.observe(state.position + state.orientation.rotate(lens.offset),
                           state.orientation*lens.rotation,image.value);
    if (guided && returnStart < 0 && state.tick >= orbitEnd) {
        // An IMU period need not divide the leg length. Decide exactly once
        // on the first reading that reaches or crosses the boundary.
        const int boundary = state.tick - (state.tick-orbitEnd)%legTicks;
        if (previousTick < boundary && boundary <= descentTick())
            nextLeg(boundary, sensors.cameraPeriod, hint);
    }

    Target aim;
    if (guided && state.tick >= orbitEnd && state.tick < descentTick()) {
        int span = legTicks, elapsed = (state.tick-orbitEnd)%legTicks;
        if (returnStart >= 0) {
            const auto next = std::find_if(home.begin(),home.end(),[&](const Stop& s) {
                return s.tick > state.tick;
            });
            const auto& previous = *(next-1);
            from = previous.view;
            to = next->view;
            span = next->tick - previous.tick;
            elapsed = state.tick - previous.tick;
        }
        aim = transit(double(elapsed)/tickRate, {0,from.position,from.yaw},
                      {double(span)/tickRate,to.position,to.yaw});
    } else {
        const int delay = state.tick < orbitEnd ? 0 : descentTick()-orbitEnd;
        const double t = double(state.tick-delay)/tickRate;
        const auto target = plan.trajectory(t);
        if (!target) return {};
        aim = *target;
    }
    const Vec3 demand = aim.acceleration + 4.0*(aim.position - state.position)
                        + 3.1*(aim.velocity - state.velocity) - gravity;

    // Tilt the thrust axis to control horizontal acceleration. Differential
    // thrust controls roll/pitch and counter-rotating pairs control yaw.
    const Quat q = state.orientation;
    const Vec3 local = q.inverseRotate(demand);
    const Vec3 rate = reading.value.angularRate;
    const Vec3 front = q.rotate({1,0,0});
    const double headingError = std::remainder(aim.yaw - std::atan2(front.y, front.x), 2*pi);
    Vec3 moment = 6.5*cross({0,0,1}, normalized(local)) - 1.06*rate;
    moment.z = 0.45*headingError + 0.35*(aim.yawRate - rate.z);
    const double collective = local.z * Quadcopter::mass;
    Motors command;
    for (int j = 0; j < 4; ++j) {
        const Vec3 m = Quadcopter::mount(j);
        const double lift = 0.25*(collective + moment.x/m.y - moment.y/m.x
                            - Quadcopter::spin(j)*moment.z/Quadcopter::reactionArm);
        command[j] = std::sqrt(std::max(0.0, lift) / Quadcopter::thrustCoeff);
    }
    return command;
}

} // namespace robots
