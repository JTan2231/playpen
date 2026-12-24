#include "ground_truth.hpp"
#include "../demo/scenarios.hpp"
#include <algorithm>
#include <cmath>

namespace demo {
namespace {

using sim::Box;
using sim::Vec3;
constexpr double spacing = 0.035, tolerance = 0.05;

struct Interval { double center, width; };

// Split the floor at every carton edge before subdividing. No sample
// represents a cell that is only partially under a carton.
std::vector<Interval> grid(double lo, double hi, int axis, const std::vector<Box>& holes) {
    std::vector<double> cuts{lo,hi};
    for (const auto& box : holes) {
        cuts.push_back(box.center[axis]-box.half[axis]);
        cuts.push_back(box.center[axis]+box.half[axis]);
    }
    std::sort(cuts.begin(),cuts.end());
    std::vector<Interval> cells;
    for (std::size_t i = 1; i < cuts.size(); ++i) {
        const double span = cuts[i]-cuts[i-1];
        if (span <= 0) continue;
        const int n = int(std::ceil(span/spacing));
        const double width = span/n;
        for (int j = 0; j < n; ++j)
            cells.push_back({cuts[i-1]+(j+0.5)*width,width});
    }
    return cells;
}

} // namespace

SurfaceCoverage Completeness::total() const {
    return {floor.covered + walls.covered + ceiling.covered + cartons.covered,
            floor.area + walls.area + ceiling.area + cartons.area};
}

Completeness measureCompleteness(const std::vector<Box>& obstacles,
                                 const std::vector<Gaussian>& splats) {
    Completeness result;
    if (obstacles.size() < Room::firstBox) return result;
    std::vector<bool> matched(splats.size());

    auto face = [&](SurfaceCoverage& score, Vec3 lo, Vec3 hi, int axis, int sign,
                    double level, const std::vector<Box>& holes = {}) {
        const int u = (axis+1)%3, v = (axis+2)%3;
        const auto xs = grid(lo[u],hi[u],u,holes), ys = grid(lo[v],hi[v],v,holes);
        enum State : unsigned char { missing, covered, hidden };
        std::vector<State> cells(xs.size()*ys.size(),missing);
        for (const auto& box : holes) {
            for (std::size_t y = 0; y < ys.size(); ++y) {
                if (std::abs(ys[y].center-box.center[v]) >= box.half[v]) continue;
                for (std::size_t x = 0; x < xs.size(); ++x)
                    if (std::abs(xs[x].center-box.center[u]) < box.half[u])
                        cells[y*xs.size()+x] = hidden;
            }
        }

        // Visit only the nearby grid samples. A sample scores once, but
        // every splat that matches it counts toward precision.
        auto first = [](const std::vector<Interval>& line, double center) {
            const auto start = std::lower_bound(line.begin(),line.end(),center-tolerance,
                [](Interval cell, double edge) { return cell.center < edge; });
            return std::size_t(start-line.begin());
        };
        for (std::size_t i = 0; i < splats.size(); ++i) {
            const auto& g = splats[i];
            if (!(g.opacity > 0) || g.normal[axis] != sign || g.normal[u] || g.normal[v]) continue;
            const double cx = g.center[u], cy = g.center[v], dz = g.center[axis]-level;
            if (std::abs(dz) > tolerance) continue;
            const auto left = first(xs,cx), top = first(ys,cy);
            for (auto y = top; y < ys.size() && ys[y].center <= cy+tolerance; ++y) {
                const double dy = ys[y].center-cy;
                for (auto x = left; x < xs.size() && xs[x].center <= cx+tolerance; ++x) {
                    auto& cell = cells[y*xs.size()+x];
                    const double dx = xs[x].center-cx;
                    if (cell != hidden && dx*dx+dy*dy+dz*dz <= tolerance*tolerance) {
                        cell = covered;
                        matched[i] = true;
                    }
                }
            }
        }
        for (std::size_t y = 0; y < ys.size(); ++y) {
            for (std::size_t x = 0; x < xs.size(); ++x) {
                const auto cell = cells[y*xs.size()+x];
                const double area = xs[x].width*ys[y].width;
                if (cell != hidden) score.area += area;
                if (cell == covered) score.covered += area;
            }
        }
    };

    // Room walls overlap at the corners. Clip every face to the interior.
    auto lower = [&](int i) { return obstacles[i].center-obstacles[i].half; };
    auto upper = [&](int i) { return obstacles[i].center+obstacles[i].half; };
    const Vec3 lo{upper(1).x,upper(3).y,upper(0).z}, hi{lower(2).x,lower(4).y,lower(5).z};
    const std::vector<Box> cartons(obstacles.begin()+Room::firstBox,obstacles.end());
    face(result.floor,lo,hi,2,1,lo.z,cartons);
    face(result.ceiling,lo,hi,2,-1,hi.z);
    for (int axis : {0,1}) {
        face(result.walls,lo,hi,axis,1,lo[axis]);
        face(result.walls,lo,hi,axis,-1,hi[axis]);
    }
    for (const auto& box : cartons) {
        const Vec3 a = box.center-box.half, b = box.center+box.half;
        for (int axis : {0,1}) {
            face(result.cartons,a,b,axis,-1,a[axis]);
            face(result.cartons,a,b,axis,1,b[axis]);
        }
        face(result.cartons,a,b,2,1,b.z);
    }
    if (!matched.empty())
        result.precision = double(std::count(matched.begin(),matched.end(),true))/matched.size();
    return result;
}

} // namespace demo
