#include "navigation.hpp"
#include <algorithm>
#include <cmath>

namespace demo {
namespace {

using sim::Vec3;
using robots::LidarScan;

constexpr double cell = 0.125;
constexpr int margin = 5; // 0.625 m for the 0.52 m rotor footprint and tracking error.
// Even end-to-end, the longest possible layout fits regardless of flight time.
constexpr double reach = Room::maxSpaces * Room::maxSpaceSide;
constexpr int radius = int((reach + LidarScan::range + 4)/cell);
constexpr int width = 2*radius+1, center = radius*width+radius;

int index(Vec3 p) {
    return center + int(std::round(p.x/cell)) + int(std::round(p.y/cell))*width;
}

Vec3 position(int i) {
    return {(i%width-radius)*cell,(i/width-radius)*cell,roomHeight};
}

} // namespace

void Navigation::observe(Vec3 p, sim::Quat orientation, const LidarScan& scan) {
    // At crossing height every carton is below the scanner and every
    // doorway is above it. Ignore the floor, lintels and ceilings on climbs.
    if (std::abs(p.z-roomHeight) > 0.15 || std::abs(p.x) > reach || std::abs(p.y) > reach) return;
    if (cells.empty()) cells.resize(width*width);
    auto forward = orientation.rotate({1,0,0});
    forward.z = 0;
    forward = normalized(forward);
    const Vec3 left{-forward.y,forward.x,0};
    for (int i = 0; i < LidarScan::beams; ++i) {
        const auto d = LidarScan::direction(i);
        const auto ray = d.x*forward + d.y*left;
        const double distance = scan.distances[i];
        if (!(distance >= 0 && distance <= LidarScan::range)) continue;
        // No evidence behind a return. Never erase a wall with an adjacent beam.
        for (double t = 0; t < distance; t += cell/2) {
            auto& c = cells[index(p+t*ray)];
            if (c == unknown) c = open;
        }
        if (distance < LidarScan::range) cells[index(p+distance*ray)] = wall;
    }
}

bool Navigation::fits(int i) const {
    for (int dy = -margin; dy <= margin; ++dy)
        for (int dx = -margin; dx <= margin; ++dx)
            if (cells[i+dy*width+dx] != open) return false;
    return true;
}

bool Navigation::clear(Vec3 a, Vec3 b) const {
    if (inSurvey(a) && inSurvey(b)) return true;
    if (cells.empty()) return false;
    for (auto p : {a,b})
        if (std::abs(p.x) > reach || std::abs(p.y) > reach ||
            std::abs(p.z-roomHeight) > 1e-6) return false;
    const int n = std::max(1,int(std::ceil(length(b-a)/(cell/2))));
    for (int i = 0; i <= n; ++i)
        if (!fits(index(a+(b-a)*(double(i)/n)))) return false;
    return true;
}

// A frontier is a stretch of unseen space just beyond the swept footprint.
// Count its width along each edge, stopping at walls even for a narrow slit.
double Navigation::frontier(int i) const {
    int best = 0;
    for (int step : {1,-1,width,-width}) {
        const int across = std::abs(step) == 1 ? width : 1;
        int opening = 0;
        for (int j = -margin; j <= margin; ++j) {
            const auto c = cells[i+(margin+1)*step+j*across];
            opening = c == unknown ? opening+1 : 0;
            best = std::max(best,opening);
        }
    }
    // A curved scan boundary seen through a narrow doorway can expose
    // just one new cell. Keep it as a low priority approach.
    return best;
}

std::vector<Navigation::Route> Navigation::routes(Vec3 start) const {
    if (cells.empty() || std::abs(start.x) > reach || std::abs(start.y) > reach) return {};
    const int root = index(start);
    if (!fits(root)) return {};

    // Flood through known free space only. Keep the predecessor of each
    // cell so a promising opening across a partition can be approached
    // from the correct side, including backtracking around corners.
    struct Candidate { int index; double weight; };
    std::vector<Candidate> goals;
    std::vector<int> parent(cells.size(),-1), queue{root};
    parent[root] = root;
    double distance = 0;
    for (std::size_t head = 0; head < queue.size(); distance += cell) {
        const auto end = queue.size();
        for (; head < end; ++head) {
            const int i = queue[head];
            const auto opening = frontier(i);
            if (opening > 0) goals.push_back({i,opening/(2+distance)});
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
            result.push_back({step,goal,candidate.weight});
            break;
        }
        if (result.size() >= 16) break;
    }
    return result;
}

} // namespace demo
