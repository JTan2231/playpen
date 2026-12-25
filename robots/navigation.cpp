#include "navigation.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robots {
namespace {

using sim::Vec3;

constexpr double cell = Navigation::resolution;
constexpr int margin = 5; // 0.625 m for rotor reach and tracking error.
constexpr int lookahead = 2*margin; // One footprint beyond the cleared edge.
// The grid spans 96 metres in each direction from launch.
constexpr double reach = 96;
constexpr int radius = int(reach/cell)+margin+lookahead+2;
constexpr int width = 2*radius+1, center = radius*width+radius;

constexpr double clearance = 0.25; // Half-height of the flight band.

// Axis bounds of the two-sigma ellipsoid. Each axis sees only the
// projected tangent variance plus the thin normal component.
double extent(const Gaussian& g, int axis) {
    const double n = g.normal[axis];
    return 2*g.sigma*std::sqrt(std::max(0.,1-(1-Gaussian::thickness*Gaussian::thickness)*n*n));
}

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

Navigation::Occupancy Navigation::occupancy(Vec3 p) const {
    if (cells.empty() || !inside(p)) return Occupancy::unknown;
    const int i = index(p);
    const auto& c = cells[i];
    if (c.blocked()) return Occupancy::blocked;
    if (!c.open()) return Occupancy::unknown;
    if (!fits(i)) return Occupancy::margin;
    return c.flown ? Occupancy::flown : Occupancy::clear;
}

std::optional<Vec3> Navigation::track(Vec3 p) {
    if (!inside(p) || std::abs(p.z-surveyAltitude) > 0.15) return std::nullopt;
    if (cells.empty()) cells.resize(width*width);
    // Flight establishes headroom over low faces. It cannot erase a
    // confirmed intersection with the flight band.
    const int root = index(p);
    for (int dy = -margin; dy <= margin; ++dy)
        for (int dx = -margin; dx <= margin; ++dx)
            cells[root+dy*width+dx].flown = true;
    return position(root);
}

void Navigation::project(const Gaussian& g, int views, int change) {
    const Vec3 p = g.center;
    if (!inside(p)) return;
    const double dz = extent(g,2);
    if (p.z-dz > surveyAltitude+clearance) return;
    const bool low = p.z+dz < surveyAltitude-clearance;
    // A downward camera often sees only the lower part of a wall. Avoid
    // extending every vertical face of low furniture up to flight height.
    if (low && (std::abs(g.normal.z) >= 0.35 || p.z < 0.75)) return;

    // Cover every cell intersecting the bounds. Rotor clearance is applied
    // separately in fits(), once for the entire footprint.
    const double dx = extent(g,0), dy = extent(g,1);
    const int left = int(std::round(std::max(-reach,p.x-dx)/cell));
    const int right = int(std::round(std::min(reach,p.x+dx)/cell));
    const int bottom = int(std::round(std::max(-reach,p.y-dy)/cell));
    const int top = int(std::round(std::min(reach,p.y+dy)/cell));
    for (int y = bottom; y <= top; ++y) {
        for (int x = left; x <= right; ++x) {
            auto& c = cells[center+y*width+x];
            if (low) c.walls += change;
            else c.obstacles += views >= 3 ? 2*change : change;
            if (change > 0 && c.blocked()) c.views = 0; // Require fresh rays if this obstruction moves.
        }
    }
}

void Navigation::observe(int tick, Vec3 origin, const std::vector<GaussianUpdate>& changes) {
    if (tick <= lastTick) return;
    lastTick = tick;
    if (changes.empty()) return;
    if (cells.empty()) cells.resize(width*width);

    // Replace the old footprint before tracing rays. Counts retain overlapping
    // splats, including those outside this camera's field of view.
    for (const auto& update : changes) {
        if (update.previous) project(*update.previous,update.views-1,-1);
        project(update.current,update.views,1);
    }
    if (!inside(origin)) return;

    // Use measured lines of sight, including those to the lower part of
    // a wall. The segment up to a blocked endpoint is useful evidence of
    // free space. trace() stops at the first obstruction in the grid.
    std::vector<int> touched;
    for (const auto& update : changes) {
        const auto& g = update.current;
        const Vec3 hit = update.hit;
        if (!inside(hit)) continue;
        const bool level = std::abs(origin.z-surveyAltitude) <= clearance &&
                           std::abs(hit.z-surveyAltitude) <= clearance;
        const bool below = hit.z < origin.z &&
                           g.center.z+extent(g,2) < surveyAltitude-clearance;
        if (!level && !below) continue;
        const int i = index(hit);
        auto& end = cells[i];
        if (end.endpoint) continue;
        if (!end.rays) touched.push_back(i);
        end.endpoint = true;
        trace(origin,hit,touched);
    }
    for (int i : touched) {
        auto& c = cells[i];
        // Several distinct endpoints must agree, in two independent views.
        if (c.rays >= 3 && c.views < 2) ++c.views;
        c.rays = 0;
        c.endpoint = false;
    }
}

void Navigation::trace(Vec3 origin, Vec3 hit, std::vector<int>& touched) {
    const Vec3 d = hit-origin;
    const double range = std::hypot(d.x,d.y);
    if (range == 0) return;
    // Stop short of the estimated depth and within one leg plus clearance.
    const double limit = std::min(0.9,(maxStep+margin*cell)/range);
    int i = index(origin);
    const Vec3 p = position(i);
    const int dx = d.x > 0 ? 1 : -1, dy = d.y > 0 ? 1 : -1;
    constexpr double inf = std::numeric_limits<double>::infinity();
    const double stepX = d.x ? cell/std::abs(d.x) : inf;
    const double stepY = d.y ? cell/std::abs(d.y) : inf;
    double x = d.x ? (p.x+dx*cell/2-origin.x)/d.x : inf;
    double y = d.y ? (p.y+dy*cell/2-origin.y)/d.y : inf;

    // Walk grid crossings in ray order. Fixed-distance samples can skip a
    // narrow obstruction where a line clips the corner of a doorway.
    while (!cells[i].blocked()) {
        auto& c = cells[i];
        if (!c.rays && !c.endpoint) touched.push_back(i);
        if (c.rays < 3) ++c.rays;
        if (std::min(x,y) >= limit) break;
        if (x == y) {
            if (cells[i+dx].blocked() || cells[i+dy*width].blocked()) break;
            i += dx+dy*width;
            x += stepX;
            y += stepY;
        } else if (x < y) {
            i += dx;
            x += stepX;
        } else {
            i += dy*width;
            y += stepY;
        }
    }
}

bool Navigation::fits(int i) const {
    for (int dy = -margin; dy <= margin; ++dy)
        for (int dx = -margin; dx <= margin; ++dx)
            if (!cells[i+dy*width+dx].open()) return false;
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

// A newly resolved obstacle can invalidate even the last outbound leg.
// Search the current clearance grid and shortcut only verified segments.
std::vector<Vec3> Navigation::pathHome(Vec3 start) const {
    if (cells.empty() || !inside(start)) return {};
    const int root = index(start);
    if (!fits(root) || !fits(center)) return {};
    const auto reachable = [&](int i) {
        return length(position(i)-start) <= maxStep && clear(start,position(i));
    };
    if (reachable(center)) return {position(center)};

    std::vector<int> parent(cells.size(),-1), queue{root};
    parent[root] = root;
    for (std::size_t head = 0; head < queue.size() && parent[center] < 0; ++head) {
        const int i = queue[head];
        for (int j : {i-1,i+1,i-width,i+width}) {
            if (parent[j] != -1) continue;
            parent[j] = fits(j) ? i : -2;
            if (parent[j] >= 0) queue.push_back(j);
        }
    }
    if (parent[center] < 0) return {};

    std::vector<Vec3> path;
    for (int i = root; i != center;) {
        int next = center;
        while (next != i && !reachable(next)) next = parent[next];
        if (next == i) return {};
        i = next;
        start = position(i);
        path.push_back(start);
    }
    return path;
}

// Look for a substantial unseen area beyond the swept footprint. Count
// only up to the first obstacle in each column, ignoring small gaps in
// otherwise well-observed surfaces.
int Navigation::frontier(int i, int step) const {
    const int across = std::abs(step) == 1 ? width : 1;
    int unknown = 0;
    for (int j = -margin; j <= margin; ++j) {
        for (int k = margin+1; k <= margin+lookahead; ++k) {
            const auto& c = cells[i+k*step+j*across];
            if (c.blocked()) break;
            if (!c.open()) ++unknown;
        }
    }
    return 2*unknown >= (2*margin+1)*lookahead ? unknown : 0;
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
            if (length(goal-start) < minTravel || shortcut[i] == root) continue;

            // Different openings can share an approach. Keep all directions
            // until the search has matched them to previous observations.
            for (int step : {1,-1,width,-width}) {
                const int opening = frontier(i,step);
                if (!opening) continue;
                const auto direction = normalized(position(i+step)-goal);
                // Prefer a full baseline looking into the opening. Longer
                // paths and approaches from the side get less weight.
                const double weight = opening*std::min(distance,maxStep)/(2+distance)
                                      * (1 + 0.5*dot(normalized(goal-start),direction));
                result.push_back({position(shortcut[i]),goal,direction,
                                  cells[i].flown ? 0.25*weight : weight});
            }
        }
    }
    std::sort(result.begin(),result.end(),[](const Route& a, const Route& b) {
        return a.weight > b.weight;
    });
    return result;
}

} // namespace robots
