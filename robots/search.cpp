#include "search.hpp"
#include <algorithm>
#include <cmath>

namespace robots {

using namespace sim;

// A doorway can look like a dead end until the camera reaches its edge.
// Follow newly cleared space on the same bearing, including the interior
// of a small area that is already fully visible from its entrance.
static std::optional<Vec3> throughOpening(const Navigation& map, Vec3 start, Vec3 direction) {
    const Vec3 lateral{-direction.y,direction.x,0};
    constexpr double cell = Navigation::resolution;
    constexpr int sideCells = int(0.5/cell);
    std::optional<Vec3> best;
    int score = 0;
    // Trade a little forward progress for breathing room on both
    // sides of a doorway. The clearance bonus is bounded.
    constexpr int maxBonus = 2*Navigation::margin;
    for (int i = int(maxStep/cell); i*cell >= Navigation::minimumTravel && i+maxBonus > score; --i) {
        for (int j = 0; j <= std::min(i,2*sideCells); ++j) {
            const int offset = j%2 ? (j+1)/2 : -j/2;
            const Vec3 next = start + cell*(i*direction + offset*lateral);
            if (length(next-start) > maxStep || !map.advances(next,direction) || !map.clear(start,next)) continue;
            const int value = i + 2*map.extraClearance(next);
            if (value > score) {
                score = value;
                best = next;
            }
        }
    }
    return best;
}

void SurveySearch::refresh(const Navigation& map, Vec3 start) {
    constexpr double groupRadius = 1.5;
    constexpr double inspectedRadius = 0.5;
    const auto routes = map.routes(start);
    pending = added = 0;
    for (auto& c : candidates) c.route.reset();
    for (const auto& route : routes) {
        // Match the unknown edge beyond the rotors. Fixed anchors keep a
        // moving viewpoint or a few cells of map jitter from creating work.
        const auto opening = route.opening();
        double nearest = groupRadius;
        Candidate* match = nullptr;
        for (auto& c : candidates) {
            // The two sides of a narrow flight path are independent views.
            if (dot(c.direction,route.direction) <= 0) continue;
            // A corner can sit between two anchors. Don't let its inspected
            // edge reappear under the other one after an unproductive visit.
            if (c.inspected && c.generated <= 1 && length(*c.inspected-opening) < inspectedRadius) {
                match = &c;
                break;
            }
            const double distance = length(c.opening-opening);
            if (distance < nearest) {
                nearest = distance;
                match = &c;
            }
        }
        if (!match) {
            candidates.push_back({opening,route.direction});
            match = &candidates.back();
            ++added;
        }
        // Prefer the highest-weight route. If the representative shifts,
        // don't loop back through a step already taken for this candidate.
        if (match->inspected || match->route) continue;
        if (std::any_of(match->approach.begin(),match->approach.end(),[&](Vec3 p) {
            return length(p-route.step) == 0;
        })) continue;
        match->route = route;
        ++pending;
    }

    // Following an opening can take us well beyond its original anchor.
    // Before declaring the search exhausted, check for a clear, unflown
    // approach outside the areas we actually inspected. Keep one new
    // anchor at a time so the next observation can update the others.
    if (pending) return;
    for (const auto& route : routes) {
        if (map.occupancy(route.goal) != Navigation::Occupancy::clear) continue;
        const auto opening = route.opening();
        if (std::any_of(candidates.begin(),candidates.end(),[&](const Candidate& c) {
            if (dot(c.direction,route.direction) <= 0) return false;
            return (c.inspected && length(*c.inspected-opening) < groupRadius) ||
                   length(c.opening-opening) < inspectedRadius;
        })) continue;
        candidates.push_back({opening,route.direction,route});
        ++added;
        ++pending;
        break;
    }
}

void SurveySearch::recordVisit() {
    if (groups.empty() || groups.back().visits == groupSize) groups.emplace_back();
    auto& group = groups.back();
    group.candidates += sinceVisit;
    sinceVisit = 0;
    if (++group.visits < groupSize) return;

    const auto& baseline = groups.front();
    if (baseline.candidates) lastGain = group.rate()/baseline.rate();
    // With no baseline discoveries, a positive gain is still progress.
    if (groups.size() > 1 && minGain > 0 && group.candidates <= minGain*baseline.candidates)
        stop = Stop::diminishing;
}

std::optional<Viewpoint> SurveySearch::nextView(int tick, Viewpoint start, const CameraMount& lens,
                                                const Navigation& map, const Discovery& discovery) {
    if (stop != Stop::none) return std::nullopt;
    // Only sensor timestamps are available on the host. Leave time for the
    // next leg in both directions, the verified route home and descent.
    const int homeLegs = int(map.pathHome(start.position).size());
    if (!homeLegs) return std::nullopt; // Let the controller handle a blocked return.
    const int reserve = (homeLegs + 1)*legTicks + returnTicks + landingTicks;
    if (tick + reserve >= flightBudget) {
        stop = Stop::reserve;
        return std::nullopt;
    }
    if (target >= 0) {
        auto& current = candidates[target];
        if (length(current.route->goal-start.position) < Navigation::minimumTravel) {
            const auto direction = current.direction;
            auto next = throughOpening(map,start.position,direction);
            // A turn or a short approach alone may not have yielded any
            // depth. Take one longer look from within known free space.
            if (!next && !current.shifted) {
                current.shifted = true;
                const Vec3 side{-direction.y,direction.x,0};
                for (const auto delta : {side,-side,-direction}) {
                    const auto end = start.position + delta;
                    if (map.clear(start.position,end)) {
                        next = end;
                        break;
                    }
                }
            }
            if (next) {
                // Keep the camera on this bearing and recheck at arrival.
                added = 0;
                current.route->step = current.route->goal = *next;
                return Viewpoint{*next,std::atan2(direction.y,direction.x)};
            }
            current.inspected = current.route->opening();
        }
    }
    refresh(map,start.position);
    // The first leg seeds the list. Count subsequent additions once,
    // including those discovered on the way to a more distant opening.
    if (target >= 0) {
        auto& current = candidates[target];
        current.generated += added;
        sinceVisit += added;
        if (current.inspected) recordVisit();
        // A temporarily unreachable opening remains in memory unvisited.
        if (!current.route) target = -1;
    }
    if (stop != Stop::none) return std::nullopt;

    Viewpoint best = start;
    double highest = -1;
    int selected = -1;
    for (int i = 0; i < total(); ++i) {
        if (!candidates[i].route || (target >= 0 && i != target)) continue;
        const auto& route = *candidates[i].route;
        const double yaw = std::atan2(route.direction.y,route.direction.x);
        const double turn = std::remainder(yaw-start.yaw,2*pi);
        const Quat body = Quat::axisAngle({0,0,1},yaw);
        const double gain = discovery.utility(route.step+body.rotate(lens.offset),body*lens.rotation);
        // Keep the turn cost proportional even in densely mapped areas.
        double value = route.weight*(3 + std::cos(turn))*(1 + 0.05*std::log1p(gain));
        // Favor bearings that have not yet had a moving view in this area.
        value *= discovery.novelty(route.goal,body*lens.rotation,maxStep);
        if (value > highest) {
            best = {route.step,yaw};
            highest = value;
            selected = i;
        }
    }
    if (selected < 0) {
        stop = Stop::exhausted;
        return std::nullopt;
    }
    target = selected;
    // Face the opening before translating so the depth views overlap.
    if (std::abs(std::remainder(best.yaw-start.yaw,2*pi)) > 0.01)
        return Viewpoint{start.position,best.yaw};
    candidates[target].approach.push_back(start.position);
    return best;
}

} // namespace robots
