#include "control.hpp"
#include <algorithm>
#include <vector>

namespace robots {

using namespace sim;

struct Waypoint { double t; Vec3 p; double yaw; };

// Stop at each waypoint with zero reference velocity and acceleration.
static Target transit(double t, const Waypoint& a, const Waypoint& z) {
    const double span = z.t - a.t;
    const double u = (t - a.t) / span;
    const double f = u*u*u*(10 + u*(-15 + 6*u));
    const double df = 30*u*u*(1-u)*(1-u) / span;
    const double ddf = 60*u*(1-u)*(1-2*u) / (span*span);
    const Vec3 step = z.p - a.p;
    return {a.p + f*step, df*step, ddf*step, a.yaw + f*(z.yaw - a.yaw), df*(z.yaw - a.yaw)};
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
    constexpr Vec3 hover{0,0,surveyAltitude};
    if (tick < panoramaStart) {
        constexpr double takeoff = 0.4;
        const double t = double(tick)/tickRate;
        if (t < takeoff) return std::nullopt;
        return transit(t, {takeoff,localStart,0}, {double(panoramaStart)/tickRate,hover,0});
    }
    if (tick < panoramaEnd) {
        const int elapsed = tick-panoramaStart;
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
    if (holding) return Target{from.position,{},{},from.yaw,0};
    if (tick >= descentTick()) {
        // Exclude the variable exploration and return time from the landing clock.
        constexpr double start = double(panoramaEnd)/tickRate, shutdown = start + 2.8;
        const double t = double(tick-descentTick()+panoramaEnd)/tickRate;
        if (t >= shutdown) return std::nullopt;
        return transit(t, {start,hover,2*pi}, {shutdown,{0,0,0.085},2*pi});
    }

    return transit(double(tick-departure)/tickRate, {0,from.position,from.yaw},
                   {double(boundary-departure)/tickRate,to.position,to.yaw});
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
