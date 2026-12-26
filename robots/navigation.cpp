#include "navigation.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robots {
namespace {

using sim::Vec3;

constexpr double cell = Navigation::resolution;
constexpr int margin = Navigation::margin;
constexpr int lookahead = 2*margin; // One footprint beyond the cleared edge.
// The grid spans 96 metres in each direction from launch.
constexpr double reach = 96;
constexpr int floorLookahead = 3*lookahead;
constexpr int radius = int(reach/cell)+2*margin+floorLookahead+2;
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
    // Remember the footprint actually swept. In a map with floor
    // support, preserve this corridor against later depth outliers.
    const int root = index(p);
    for (int dy = -margin; dy <= margin; ++dy) {
        for (int dx = -margin; dx <= margin; ++dx) {
            auto& c = cells[root+dy*width+dx];
            c.flown = true;
            c.rejected = false;
            if (calibrated) c.verifiedPath = true;
        }
    }
    return position(root);
}

// A missed leg invalidates the attempted crossing. Reject one point
// ahead of the swept footprint. fits() already expands it by the rotor
// margin, so painting a full strip here can seal the way home.
void Navigation::missed(Vec3 p, Vec3 target) {
    if (cells.empty() || !inside(p)) return;
    const auto delta = target-p;
    const int axis = std::abs(delta.x) > std::abs(delta.y) ? 0 : 1;
    const int step = (delta[axis] > 0 ? 1 : -1)*(axis == 0 ? 1 : width);
    cells[index(p)+(margin+1)*step].rejected = true;
}

void Navigation::project(const Gaussian& g, int views, int change) {
    const Vec3 p = g.center;
    if (!inside(p)) return;
    const double dz = extent(g,2);
    if (p.z-dz > surveyAltitude+clearance) return;
    const bool low = p.z+dz < surveyAltitude-clearance;
    // Count direct flight-band hits separately from the outer support of
    // adjacent splats. The latter can narrow both sides of a doorway.
    if (std::abs(p.z-surveyAltitude) <= clearance && views >= 3)
        cells[index(p)].hits += change;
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

        // Learn the appearance of horizontal surfaces from triangulated
        // samples. Only use a floor model established during the opening
        // scan, with horizontal parallax away from the launch column.
        if (!calibrated && tick > orbitEnd) continue;
        const auto& g = update.current;
        auto& mat = materials[g.color];
        ++mat.samples;
        if (g.normal.z > 0.95 && std::abs(g.center.z) < 0.15) {
            ++mat.floor;
            if (tick <= orbitEnd && mat.floor >= 30 && mat.floor > 0.8*mat.samples &&
                std::hypot(origin.x,origin.y) > minTravel) calibrated = true;
        }
        if (g.center.z > surveyAltitude-clearance || g.normal.z < 0.7) ++mat.highOrVertical;
        else mat.highest = std::max(mat.highest,g.center.z);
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
        // When the floor is calibrated, rely on the dense rays for
        // range. Retain short, well-supported segments from other
        // surfaces and the endpoints on nearby horizontal tops.
        const bool top = calibrated && below && g.normal.z > 0.95 && length(hit-origin) <= maxStep;
        if (calibrated && !top && (update.views < 3 || length(hit-origin) > 5)) continue;
        const int i = index(hit);
        auto& end = cells[i];
        if (end.endpoint) continue;
        if (!end.rays) touched.push_back(i);
        end.endpoint = true;
        if (top) end.rays = 3;
        trace(origin,calibrated && !top ? origin+0.7*(hit-origin) : hit,touched);
    }
    for (int i : touched) {
        auto& c = cells[i];
        // Each view contributes at most once per cell.
        if (c.rays >= 3 && c.views < 2) ++c.views;
        c.rays = 0;
        c.endpoint = false;
    }
}

// Back-project a dense set of floor pixels. A single long ray along a
// wall edge is unreliable. Require lateral support in the same exposure
// before combining observations from different sides of an opening.
void Navigation::view(Vec3 origin, sim::Quat rotation, const RgbFrame& image) {
    if (!calibrated || !inside(origin) || std::abs(origin.z-surveyAltitude) > clearance) return;
    // At the limits of the field of view, either the near or the far
    // floor is missing. Permit one missing neighbor in the ray mask.
    const double forwardZ = rotation.rotate({1,0,0}).z;
    const bool down = forwardZ < -0.95;
    const bool horizon = forwardZ > -0.6;
    std::vector<int> touched;
    for (int y = 2; y < image.height; y += 6) {
        for (int x = 2; x < image.width; x += 6) {
            const auto it = materials.find(image.pixel(x,y));
            if (it == materials.end()) continue;
            const auto& mat = it->second;
            if (mat.samples < 20 || mat.samples < 10*mat.highOrVertical) continue;
            // Only the floor has a common reference elevation. Treat
            // other horizontal finishes as short-range evidence, since
            // objects of different heights can share a finish.
            const bool floor = 6*mat.floor > 5*mat.samples;
            const double z = floor ? 0.05 : std::max(mat.highest,down ? 0.95 : 1.15);
            const auto d = rotation.rotate(Camera::ray(x,y));
            if (d.z > -0.1*image.width || z > origin.z-clearance) continue;
            const Vec3 hit = origin - ((origin.z-z)/d.z)*d;
            if (!inside(hit) || (!floor && length(hit-origin) > 2.0)) continue;
            const int i = index(hit);
            auto& end = cells[i];
            if (end.endpoint) continue;
            if (floor) end.floor = true;
            if (!end.rays) touched.push_back(i);
            end.endpoint = true;
            trace(origin,hit,touched,true);
        }
    }
    for (int i : touched) {
        auto& c = cells[i];
        const int support = (cells[i-1].rays > 0) + (cells[i+1].rays > 0) +
                            (cells[i-width].rays > 0) + (cells[i+width].rays > 0);
        if (c.rays && c.ground < 4 && support >= (down || horizon ? 3 : 4)) ++c.ground;
    }
    for (int i : touched) {
        cells[i].rays = 0;
        cells[i].endpoint = false;
    }
}

void Navigation::trace(Vec3 origin, Vec3 hit, std::vector<int>& touched, bool ground) {
    const Vec3 d = hit-origin;
    const double range = std::hypot(d.x,d.y);
    if (range == 0) return;
    // Stop short of triangulated endpoints. Limit both sources to one leg plus clearance.
    const double limit = std::min(ground ? 1.0 : 0.9,(maxStep+margin*cell)/range);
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
    const auto obstructed = [&](int j) {
        return ground ? cells[j].barrier() : cells[j].blocked();
    };
    while (!obstructed(i)) {
        auto& c = cells[i];
        if (!c.rays && !c.endpoint) touched.push_back(i);
        if (c.rays < 3) ++c.rays;
        if (std::min(x,y) >= limit) break;
        if (x == y) {
            if (obstructed(i+dx) || obstructed(i+dy*width)) break;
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
    for (int dy = -margin; dy <= margin; ++dy) {
        for (int dx = -margin; dx <= margin; ++dx) {
            const int j = i+dy*width+dx;
            if (cells[j].open()) continue;
            // Bridge isolated sampling holes surrounded by free cells.
            // Never interpolate through a mapped obstacle.
            if (!calibrated || cells[j].blocked() || !cells[j+1].open() || !cells[j-1].open() ||
                !cells[j+width].open() || !cells[j-width].open()) return false;
        }
    }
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
    if (calibrated && fits(i+step)) return 0;
    int unknown = 0, visible = 0;
    const int depth = calibrated ? lookahead+margin : lookahead;
    for (int j = -margin; j <= margin; ++j) {
        for (int k = margin+1; k <= margin+depth; ++k) {
            const auto& c = cells[i+k*step+j*across];
            if (c.rejected || (calibrated && c.flown)) break;
            if (c.blocked() && (!calibrated || c.obstacles >= 2)) break;
            if (!c.open()) ++unknown;
            else ++visible;
        }
    }
    if (!calibrated) return 2*unknown >= (2*margin+1)*lookahead ? unknown : 0;
    // An open stretch of floor beyond the edge is a stronger reason to
    // investigate than an equally large patch of unobserved space.
    int span = 0;
    for (int k = 1; k <= margin && fits(i+k*across) && fits(i-k*across); ++k) ++span;
    // A floor patch visible beyond a tight gap can justify taking a
    // closer look even before the gap itself is safe to fly through.
    int distant = 0;
    for (int j = -margin; j <= margin; ++j) {
        for (int k = margin+1; k <= floorLookahead; ++k) {
            const auto& c = cells[i+k*step+j*across];
            if (c.barrier() || c.flown) break;
            if (c.floor) ++distant;
        }
    }
    return (3+span)*(unknown+3*visible+8*distant);
}

int Navigation::extraClearance(Vec3 p) const {
    if (cells.empty() || !inside(p)) return 0;
    const int i = index(p);
    for (int r = margin+1; r <= 2*margin; ++r) {
        for (int k = -r; k <= r; ++k) {
            for (int j : {i-r+k*width,i+r+k*width,i+k-r*width,i+k+r*width})
                if (!cells[j].open()) return r-margin-1;
        }
    }
    return margin;
}

bool Navigation::advances(Vec3 p, Vec3 direction) const {
    if (cells.empty()) return false;
    if (!calibrated) return occupancy(p) == Occupancy::clear;
    return inside(p) && !cells[index(p+margin*cell*direction)].flown;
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
            if (length(goal-start) < minimumTravel() || shortcut[i] == root) continue;

            // Different openings can share an approach. Keep all directions
            // until the search has matched them to previous observations.
            for (int step : {1,-1,width,-width}) {
                const int opening = frontier(i,step);
                if (!opening) continue;
                const auto direction = normalized(position(i+step)-goal);
                // With dense floor support, a short advance to the edge
                // can reveal a passage. Sparse depth needs more parallax.
                double weight = calibrated ? opening*maxStep/(8+distance)
                                           : opening*std::min(distance,maxStep)/(2+distance);
                weight *= 1 + 0.5*dot(normalized(goal-start),direction);
                if (cells[i].flown) weight *= calibrated ? 0.5 : 0.25;
                result.push_back({position(shortcut[i]),goal,direction,weight});
            }
        }
    }
    std::sort(result.begin(),result.end(),[](const Route& a, const Route& b) {
        return a.weight > b.weight;
    });
    return result;
}

} // namespace robots
