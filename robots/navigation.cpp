#include "navigation.hpp"
#include <algorithm>
#include <cmath>

namespace robots {
namespace {

using sim::Vec3;

constexpr double cell = 0.125;
constexpr int margin = 5; // 0.625 m for rotor reach and tracking error.
// The grid spans 96 metres in each direction from launch.
constexpr double reach = 96;
constexpr int radius = int(reach/cell)+margin+2;
constexpr int width = 2*radius+1, center = radius*width+radius;

constexpr int confirmed = 2, limit = 4, flown = limit+1;

bool inside(Vec3 p) {
    return std::abs(p.x) <= reach && std::abs(p.y) <= reach && std::isfinite(p.z);
}

int index(Vec3 p) {
    return center + int(std::round(p.x/cell)) + int(std::round(p.y/cell))*width;
}

Vec3 position(int i) {
    return {(i%width-radius)*cell,(i/width-radius)*cell,surveyAltitude};
}

} // namespace

void Navigation::track(Vec3 p) {
    if (!inside(p) || std::abs(p.z-surveyAltitude) > 0.15) return;
    if (cells.empty()) cells.resize(width*width);
    // Direct experience of the swept footprint survives bad depth estimates.
    const int root = index(p);
    for (int dy = -margin; dy <= margin; ++dy)
        for (int dx = -margin; dx <= margin; ++dx)
            cells[root+dy*width+dx].score = flown;
}

void Navigation::observe(Vec3 origin, const std::vector<SurfacePoint>& points) {
    if (!inside(origin) || points.empty()) return;
    if (cells.empty()) cells.resize(width*width);

    // A low upward-facing surface allows flight over its measured position.
    // Vertical faces below flight height give no evidence of headroom.
    // Include views acquired during ascent to bootstrap a stationary panorama.
    constexpr double clearance = 0.25;
    std::vector<int> touched;
    for (const auto& sample : points) {
        const Vec3 p = sample.point;
        if (!inside(p) || p.z > surveyAltitude+clearance) continue;
        const bool obstacle = p.z >= surveyAltitude-clearance || std::abs(sample.normal.z) < 0.35;
        if (!obstacle && sample.normal.z < 0.8) continue;
        const int i = index(p);
        auto& vote = cells[i].vote;
        if (!vote) touched.push_back(i);
        if (obstacle) vote = -1;
        else if (!vote) vote = 1;
    }

    // Only clear rays ending on confirmed, upward-facing surfaces below
    // the flight path. A poorly localized wall mustn't open a path through it.
    const auto endpoints = touched.size();
    for (std::size_t j = 0; j < endpoints; ++j) {
        if (cells[touched[j]].vote < 0) continue;
        Vec3 d = position(touched[j])-origin;
        d.z = 0;
        // Reserve some range for depth error, which grows with distance.
        // Stay within one leg plus the vehicle's footprint.
        const double range = length(d);
        if (range == 0) continue;
        d *= std::min(0.9,(maxStep+margin*cell)/range);
        const int steps = int(std::ceil(2*std::max(std::abs(d.x),std::abs(d.y))/cell));
        int previous = -1;
        for (int k = 0; k < steps; ++k) {
            const int i = index(origin + (double(k)/steps)*d);
            if (i == previous) continue;
            previous = i;
            auto& vote = cells[i].vote;
            if (!vote) touched.push_back(i);
            if (vote >= 0 && vote < 3) ++vote;
        }
    }
    for (int i : touched) {
        auto& c = cells[i];
        // A single ray along a doorway edge cannot establish clearance.
        if (c.score != flown && (c.vote < 0 || c.vote >= 3))
            c.score = std::clamp(c.score+(c.vote < 0 ? -2 : 1),-limit,limit);
        c.vote = 0;
    }
}

bool Navigation::fits(int i) const {
    for (int dy = -margin; dy <= margin; ++dy)
        for (int dx = -margin; dx <= margin; ++dx)
            if (cells[i+dy*width+dx].score < confirmed) return false;
    return true;
}

bool Navigation::clear(Vec3 a, Vec3 b) const {
    if (cells.empty()) return false;
    for (auto p : {a,b})
        if (!inside(p) || std::abs(p.z-surveyAltitude) > 1e-6) return false;
    const int n = std::max(1,int(std::ceil(length(b-a)/(cell/2))));
    for (int i = 0; i <= n; ++i) {
        const auto p = a+(b-a)*(double(i)/n);
        // With only camera-derived clearance, round the footprint outwards
        // on both axes so diagonal shortcuts don't clip doorway corners.
        constexpr double epsilon = 1e-9; // Ignore roundoff along a grid line.
        const int left = int(std::floor(p.x/cell+epsilon)), right = int(std::ceil(p.x/cell-epsilon));
        const int bottom = int(std::floor(p.y/cell+epsilon)), top = int(std::ceil(p.y/cell-epsilon));
        for (int y = bottom; y <= top; ++y)
            for (int x = left; x <= right; ++x)
                if (!fits(center + y*width + x)) return false;
    }
    return true;
}

// A frontier is a stretch of unseen space just beyond the swept footprint.
// Count its width along each edge, stopping at walls even for a narrow slit.
int Navigation::frontier(int i, int step) const {
    const int across = std::abs(step) == 1 ? width : 1;
    int best = 0, opening = 0;
    for (int j = -margin; j <= margin; ++j) {
        const auto score = cells[i+(margin+1)*step+j*across].score;
        opening = score >= 0 && score < confirmed ? opening+1 : 0;
        best = std::max(best,opening);
    }
    return best;
}

Vec3 Navigation::Route::opening() const {
    return goal + ((margin+1)*cell)*direction;
}

std::vector<Navigation::Route> Navigation::routes(Vec3 start) const {
    if (cells.empty() || !inside(start)) return {};
    const int root = index(start);
    if (!fits(root)) return {};

    // Carry the farthest directly reachable step along each path through
    // known free space. All openings beyond the same bend share a shortcut.
    std::vector<Route> result;
    std::vector<int> shortcut(cells.size(),-1), queue{root};
    shortcut[root] = root;
    double distance = 0;
    for (std::size_t head = 0; head < queue.size(); distance += cell) {
        const auto end = queue.size();
        for (; head < end; ++head) {
            const int i = queue[head];
            const auto goal = position(i);
            if (i != root && length(goal-start) <= maxStep && clear(start,goal))
                shortcut[i] = i;
            for (int j : {i-1,i+1,i-width,i+width}) {
                if (shortcut[j] != -1) continue;
                shortcut[j] = shortcut[i];
                if (fits(j)) queue.push_back(j);
            }
            if (distance < minTravel || shortcut[i] == root) continue;

            // Different openings can share an approach. Keep all directions
            // until the search has matched them to previous observations.
            for (int step : {1,-1,width,-width}) {
                const int opening = frontier(i,step);
                if (!opening) continue;
                const auto direction = normalized(position(i+step)-goal);
                // Prefer a full baseline over creeping along the nearest
                // unknown edge. Longer paths still pay for backtracking.
                const double weight = opening*std::min(distance,maxStep)/(2+distance);
                result.push_back({position(shortcut[i]),goal,direction,
                                  cells[i].score == flown ? 0.25*weight : weight});
            }
        }
    }
    std::sort(result.begin(),result.end(),[](const Route& a, const Route& b) {
        return a.weight > b.weight;
    });
    return result;
}

} // namespace robots
