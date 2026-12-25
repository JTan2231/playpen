#include "search.hpp"
#include <algorithm>
#include <cmath>

namespace robots {

using namespace sim;

void SurveySearch::refresh(const std::vector<Navigation::Route>& routes) {
    pending = added = 0;
    for (auto& c : candidates) c.route.reset();
    for (const auto& route : routes) {
        // Match the unknown edge beyond the rotors. Fixed anchors keep a
        // moving viewpoint or a few cells of map jitter from creating work.
        const auto opening = route.opening();
        double nearest = 1.5;
        Candidate* match = nullptr;
        for (auto& c : candidates) {
            // A corner can sit between two anchors. Don't let its inspected
            // edge reappear under the other one after an unproductive visit.
            if (c.inspected && c.generated <= 1 && length(*c.inspected-opening) < minTravel) {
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
            candidates.push_back({opening});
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

std::optional<Viewpoint> SurveySearch::nextView(Viewpoint start, const CameraMount& lens,
                                                const Navigation& map, const Discovery& discovery) {
    if (stop != Stop::none) return std::nullopt;
    if (target >= 0) {
        auto& current = candidates[target];
        // Inside the minimum parallax distance there's no further approach.
        if (length(current.route->goal-start.position) < minTravel)
            current.inspected = current.route->opening();
    }
    refresh(map.routes(start.position));
    // The initial survey seeds the list. Count subsequent additions once,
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
        // Keep the direction of travel in view for depth matching,
        // turning towards the opening as we approach it.
        auto along = normalized(route.step-start.position);
        if (length(route.goal-route.step) < maxStep)
            along = normalized(route.opening()-route.step);
        for (double turn : {0.0,-maxTurn/2,maxTurn/2,-maxTurn,maxTurn}) {
            const double yaw = start.yaw+turn;
            const Quat body = Quat::axisAngle({0,0,1},yaw);
            const double gain = discovery.utility(route.step+body.rotate(lens.offset),body*lens.rotation);
            const double facing = dot(along,body.rotate({1,0,0}));
            const double value = route.weight*(2 + 1.5*facing + 0.2*std::log1p(gain));
            if (value > highest) {
                best = {route.step,yaw};
                highest = value;
                selected = i;
            }
        }
    }
    if (selected < 0) {
        stop = Stop::exhausted;
        return std::nullopt;
    }
    target = selected;
    candidates[target].approach.push_back(start.position);
    return best;
}

} // namespace robots
