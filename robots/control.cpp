#include "control.hpp"
#include <algorithm>

namespace robots {

using namespace sim;

Vec3 DrivePlan::tangent(double distance) const {
    return normalized(path(distance + 0.001) - path(distance));
}

double DrivePlan::progress(double distance, Vec3 rear) const {
    const double s = distance + startLine;
    return std::max(0.0, distance + dot(rear - path(s), tangent(s)));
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

std::optional<Target> surveyFlight(double t) {
    constexpr double takeoff = 0.4, shutdown = 22.8;
    if (t < takeoff || t >= shutdown) return std::nullopt;
    constexpr Waypoint start{double(orbitStart)/tickRate, {0, 0, surveyAltitude}, 0};
    constexpr Waypoint end{double(orbitEnd)/tickRate, start.p, 2*pi};
    if (t <= start.t) return transit(t, {takeoff, localStart, 0}, start);
    if (t >= end.t) return transit(t, end, {shutdown, {0, 0, 0.085}, 2*pi});

    // Integrate a smooth ramp up to cruising angular speed. Mirror it at
    // the end so the ellipse closes over the launch point at rest.
    constexpr double ramp = 1.8, cruise = 2*pi / (end.t - start.t - ramp);
    const double elapsed = std::min(t - start.t, end.t - t);
    const double sign = t - start.t < end.t - t ? 1 : -1;
    const double u = std::min(elapsed/ramp, 1.0);
    const double w = cruise*u*u*(3-2*u);
    const double alpha = sign*cruise*6*u*(1-u)/ramp;
    const double angle = sign*cruise*(elapsed < ramp ? ramp*u*u*u*(1-0.5*u) : elapsed - ramp/2);
    const double c = std::cos(angle), s = std::sin(angle);
    const Vec3 radial{-orbitRadiusX*c, -orbitRadiusY*s, 0};
    const Vec3 tangent{orbitRadiusX*s, -orbitRadiusY*c, 0};
    // The orbit center is one X radius ahead of the launch point.
    return Target{{orbitRadiusX + radial.x, radial.y, start.p.z}, w*tangent, alpha*tangent - w*w*radial,
            std::atan2(-radial.y, -radial.x), cross(radial, w*tangent).z / dot(radial, radial)};
}

// Estimate the return duration, but commit only the next clear leg.
// The next waypoint will use the latest map, just like exploration.
void SurveyRoute::planReturn(int tick, std::optional<Vec3> position, const Navigation& map,
                             int cameraPeriod) {
    if (returnStart < 0) returnStart = tick;
    from.yaw = std::remainder(from.yaw,2*pi);
    const auto path = position ? map.pathHome(*position) : std::vector<Vec3>{};
    departure = arrival = tick;
    finished = path.size() <= 1;
    if (path.empty() || !map.clear(from.position,path.front())) {
        // No known route to the pad. Hold instead of descending elsewhere.
        if (position) from.position = *position;
        to = from;
        finished = blocked = holding = true;
        return;
    }
    to = {path.front(),finished ? 0 : from.yaw};
    Vec3 p = from.position;
    for (std::size_t i = 0; i < path.size(); ++i) {
        // Keep the speed limit on long shortcuts and finish on a camera exposure.
        const int minimum = i+1 == path.size() ? returnTicks : legTicks;
        arrival += std::max(minimum,int(std::ceil(length(path[i]-p)*legTicks/maxStep)));
        arrival = ((arrival+cameraPeriod-1)/cameraPeriod)*cameraPeriod;
        if (!i) boundary = arrival;
        p = path[i];
    }
}

// Commit to one destination per leg. A missing or obstructed destination
// ends the survey and starts the return before the scheduled descent.
void SurveyRoute::nextLeg(int tick, std::optional<Vec3> position, std::optional<Viewpoint> goal,
                          const Navigation& map, int cameraPeriod) {
    if (!legDue(tick)) return;
    from = to;
    if (returnStart < 0 && position && goal) {
        Vec3 p = goal->position;
        const Vec3 step = p-from.position;
        const double distance = length(step);
        if (distance > maxStep) p = from.position + (maxStep/distance)*step;
        const double turn = std::remainder(goal->yaw-from.yaw,2*pi);
        // Preserve continuity of the reference, and check the segment
        // from the observed position as well as the commanded waypoint.
        if (std::isfinite(turn) && std::isfinite(distance) && (distance > 0 || turn != 0) &&
            map.clear(from.position,p) && map.clear(*position,p)) {
            if (boundary == descentTick()) ++passes;
            departure = boundary;
            to = {p,from.yaw + std::clamp(turn,-maxTurn,maxTurn)};
            boundary += legTicks;
            return;
        }
        blocked = true;
    }

    if (passes == 1 && position && length(*position-from.position) == 0) finished = true;
    else planReturn(tick,position,map,cameraPeriod);
}

std::optional<Target> SurveyRoute::target(int tick) const {
    if (opening == SurveyStart::panorama && tick >= orbitStart && tick < orbitEnd) {
        constexpr Vec3 hover{0,0,surveyAltitude};
        const int elapsed = tick-orbitStart;
        const auto turn = transit(double(elapsed)/tickRate, {0,hover,0},
                                  {double(passTicks)/tickRate,hover,2*pi});
        // Yaw alone provides almost no parallax. Vary height within the
        // launch column so each bearing can be reconstructed in depth.
        constexpr Vec3 low{0,0,surveyAltitude-0.9};
        const bool down = (elapsed/legTicks)%2 == 0;
        const auto lift = transit(double(elapsed%legTicks)/tickRate,
                                  {0,down ? hover : low,0},
                                  {double(legTicks)/tickRate,down ? low : hover,0});
        return Target{lift.position,lift.velocity,lift.acceleration,turn.yaw,turn.yawRate};
    }
    if (tick < orbitEnd) return surveyFlight(double(tick)/tickRate);
    if (holding) return Target{from.position,{},{},from.yaw,0};
    if (tick >= descentTick())
        return surveyFlight(double(tick-descentTick()+orbitEnd)/tickRate);

    return transit(double(tick-departure)/tickRate, {0,from.position,from.yaw},
                   {double(boundary-departure)/tickRate,to.position,to.yaw});
}

Motors Pilot::fly(const Sample<ImuReading>& reading, const Sample<RgbFrame>* image,
                  const CameraMount& lens, const std::optional<Target>& target) {
    state.update(reading);
    if (image) align(state,*image,lens,plan.pad);
    return stabilize(state,reading.value,target);
}

Motors stabilize(const Estimate& state, const ImuReading& reading,
                 const std::optional<Target>& target) {
    if (!target) return {};
    const auto& aim = *target;
    const Vec3 demand = aim.acceleration + 4.0*(aim.position - state.position)
                        + 3.1*(aim.velocity - state.velocity) - Estimate::gravity;

    // Tilt the thrust axis to control horizontal acceleration. Differential
    // thrust controls roll/pitch and counter-rotating pairs control yaw.
    const Quat q = state.orientation;
    const Vec3 local = q.inverseRotate(demand);
    const Vec3 rate = reading.angularRate;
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
        command[j] = std::min(Quadcopter::maxSpeed,
                              std::sqrt(std::max(0.0, lift) / Quadcopter::thrustCoeff));
    }
    return command;
}

} // namespace robots
