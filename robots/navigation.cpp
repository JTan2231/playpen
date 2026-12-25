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
double Navigation::frontier(int i, Vec3& direction) const {
    int best = 0;
    for (int step : {1,-1,width,-width}) {
        const int across = std::abs(step) == 1 ? width : 1;
        int opening = 0;
        for (int j = -margin; j <= margin; ++j) {
            const auto score = cells[i+(margin+1)*step+j*across].score;
            opening = score >= 0 && score < confirmed ? opening+1 : 0;
            if (opening > best) {
                best = opening;
                direction = normalized(position(i+step)-position(i));
            }
        }
    }
    // Even a narrow glimpse through a doorway can reveal a new cell.
    return best;
}

std::vector<Navigation::Route> Navigation::routes(Vec3 start) const {
    if (cells.empty() || !inside(start)) return {};
    const int root = index(start);
    if (!fits(root)) return {};

    // Flood through known free space only. Keep the predecessor of each
    // cell so a promising opening across a partition can be approached
    // from the correct side, including backtracking around corners.
    struct Candidate { int index; double weight; Vec3 direction; };
    std::vector<Candidate> goals;
    std::vector<int> parent(cells.size(),-1), queue{root};
    parent[root] = root;
    double distance = 0;
    for (std::size_t head = 0; head < queue.size(); distance += cell) {
        const auto end = queue.size();
        for (; head < end; ++head) {
            const int i = queue[head];
            Vec3 direction;
            // A new viewpoint needs enough travel to generate parallax.
            const auto opening = distance < 0.5 ? 0 : frontier(i,direction);
            if (opening > 0) {
                // Prefer a full baseline over creeping along the nearest
                // unknown edge. Longer paths still pay for backtracking.
                const double weight = opening*std::min(distance,maxStep)/(2+distance);
                goals.push_back({i,cells[i].score == flown ? 0.25*weight : weight,direction});
            }
            for (int j : {i-1,i+1,i-width,i+width}) {
                if (parent[j] != -1) continue;
                parent[j] = i;
                if (fits(j)) queue.push_back(j);
            }
        }
    }
    std::sort(goals.begin(),goals.end(),[](Candidate a, Candidate b) { return a.weight > b.weight; });

    std::vector<Route> result;
    for (const auto& candidate : goals) {
        const auto goal = position(candidate.index);
        if (std::any_of(result.begin(),result.end(),[&](const Route& r) {
            return length(r.goal-goal) < 1.5;
        })) continue;
        // Shortcut the grid path only as far as the drone can fly directly.
        for (int i = candidate.index; i != root; i = parent[i]) {
            const auto step = position(i);
            if (length(step-start) > maxStep || !clear(start,step)) continue;
            result.push_back({step,goal,candidate.direction,candidate.weight});
            break;
        }
        if (result.size() >= 16) break;
    }
    return result;
}

} // namespace robots
