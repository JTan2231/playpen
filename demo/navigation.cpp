#include "navigation.hpp"
#include <algorithm>
#include <cmath>

namespace demo {
namespace {

using sim::Vec3;

constexpr double cell = 0.125;
constexpr int margin = 5; // 0.625 m for the 0.52 m rotor footprint and tracking error.
// Even end-to-end, the longest possible layout fits regardless of flight time.
constexpr double reach = Room::maxSpaces * Room::maxSpaceSide;
constexpr int extent = int(8/cell); // Limit floor projection at grazing angles.
constexpr int nearby = int(2.5/cell);
constexpr int radius = int(reach/cell)+extent+margin+2;
constexpr int width = 2*radius+1, center = radius*width+radius;

int index(Vec3 p) {
    return center + int(std::round(p.x/cell)) + int(std::round(p.y/cell))*width;
}

Vec3 position(int i) {
    return {(i%width-radius)*cell,(i/width-radius)*cell,roomHeight};
}

} // namespace

void Navigation::observe(Vec3 origin, sim::Quat view, const robots::RgbFrame& image) {
    if (origin.z < roomHeight-0.2 || origin.z > surveyMax.z+0.2 ||
        std::abs(origin.x) > reach || std::abs(origin.y) > reach) return;
    const int root = index(origin);
    const auto top = view.inverseRotate({0,0,maxCartonHeight});
    const auto dx = view.inverseRotate({cell,0,0});
    const auto dy = view.inverseRotate({0,cell,0});
    Vec3 floor = position(root);
    floor.z = 0;
    const auto base = view.inverseRotate(floor-origin);
    constexpr double focal = robots::RgbFrame::width*0.5;
    constexpr double aspect = double(robots::RgbFrame::height)/robots::RgbFrame::width;

    auto sample = [&](Vec3 p) -> std::uint32_t {
        if (p.x <= 0 || std::abs(p.y) >= p.x || std::abs(p.z) >= aspect*p.x) return 0;
        const int u = int(focal - focal*p.y/p.x);
        const int v = int(image.height*0.5 - focal*p.z/p.x);
        if (u < 0 || v < 0 || u >= image.width || v >= image.height) return 0;
        return image.pixel(u,v);
    };
    auto floorPixel = [](std::uint32_t c) {
        return c == roomFloor || c == hallFloor || c == roomSeam || c == hallSeam;
    };
    auto lowSurface = [&](std::uint32_t c) {
        if (floorPixel(c)) return true;
        for (const auto& box : cartonColors)
            if (box[2] == c) return true;
        return false;
    };

    // Project each cell into the image at floor level and at the maximum
    // carton height. A ray seeing floor at the first projection, or floor
    // or a carton lid at the second, reaches at least as far as the cell.
    // A full-height wall would have blocked it. Unknown colors never clear a path.
    for (int y = -extent; y <= extent; ++y) {
        Vec3 p = base + y*dy - extent*dx;
        for (int x = -extent; x <= extent; ++x, p += dx) {
            const int i = root + y*width + x;
            const Vec3 target = position(i);
            if (std::abs(target.x) > reach || std::abs(target.y) > reach) continue;
            const auto color = sample(p);
            if (!floorPixel(color) && !lowSurface(sample(p+top))) {
                // Avoid repeatedly targeting nearby occlusions. A clearer
                // view from another angle can still reveal a passage.
                if (!cells.empty() && x*x+y*y <= nearby*nearby && cells[i] == unknown &&
                    color != 0 && color != 0xffffff) cells[i] = occluded;
                continue;
            }
            if (cells.empty()) {
                cells.resize(width*width);
                // The baseline survey corridor already allows rotor clearance.
                const int left = int(surveyMin.x/cell)-margin, right = int(surveyMax.x/cell)+margin;
                for (int row = int(surveyMin.y/cell)-margin; row <= int(surveyMax.y/cell)+margin; ++row)
                    std::fill_n(&cells[center+row*width+left],right-left+1,open);
            }
            const Vec3 d = target-origin;
            const int steps = 2*std::max(std::abs(x),std::abs(y));
            cells[i] = open;
            for (int j = 0; j < steps; ++j)
                cells[index(origin + (double(j)/steps)*d)] = open;
        }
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
double Navigation::frontier(int i, Vec3& direction) const {
    int best = 0;
    for (int step : {1,-1,width,-width}) {
        const int across = std::abs(step) == 1 ? width : 1;
        int opening = 0;
        for (int j = -margin; j <= margin; ++j) {
            const auto c = cells[i+(margin+1)*step+j*across];
            opening = c == unknown ? opening+1 : 0;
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
    if (cells.empty() || std::abs(start.x) > reach || std::abs(start.y) > reach) return {};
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
            const auto opening = frontier(i,direction);
            if (opening > 0) goals.push_back({i,opening/(2+distance),direction});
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

} // namespace demo
