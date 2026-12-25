#include "mapping.hpp"
#include <algorithm>
#include <cmath>

namespace robots {
namespace {

using sim::Vec3;

bool compatible(Color a, Color b) {
    for (int shift : {0,8,16})
        if (std::abs(int((a>>shift)&255)-int((b>>shift)&255)) > 24) return false;
    return true;
}

struct Match {
    Vec3 arm, normal;
    double residual = 0, weight = 0;
};

} // namespace

Correction GaussianMap::align(Vec3 origin, const std::vector<Observation>& observations) const {
    if (cells.empty()) return {};

    // Keep the best correspondence per confirmed map voxel. A large patch
    // near the lens shouldn't acquire extra influence from its pixel density.
    std::unordered_map<std::uint64_t,Match> matches;
    const auto stride = std::max<std::size_t>(1,(observations.size()+1023)/1024);
    for (std::size_t i = 0; i < observations.size(); i += stride) {
        const auto& observation = observations[i];
        const auto& sample = observation.surface;
        const auto arm = sample.point-origin;
        if (dot(arm,arm) > 64) continue; // Distant triangulations have poor depth precision.
        const int face = sample.face();
        double best = 2.5*2.5;
        std::optional<Gaussian> match;
        for (int j = 0; j < 27; ++j) {
            const Vec3 offset{j%3-1.,j/3%3-1.,j/9-1.};
            const auto g = find(sample.point+spacing*offset,face);
            if (!g || dot(g->normal,sample.normal) < 0.9 || !compatible(g->color,observation.color))
                continue;
            // Mahalanobis distance with 2 cm of depth noise added along the normal.
            const Vec3 d = g->center-sample.point;
            const double r = dot(g->normal,d), thickness = Gaussian::thickness*g->sigma;
            const double cost = (dot(d,d)-r*r)/(g->sigma*g->sigma)
                              + r*r/(thickness*thickness+0.02*0.02);
            if (cost < best) {
                best = cost;
                match = g;
            }
        }
        if (!match) continue;
        const auto id = key(match->center,face);
        if (!id) continue;
        const double weight = std::exp(-0.5*best);
        auto& m = matches[*id];
        if (weight > m.weight)
            m = {arm,match->normal,dot(match->normal,match->center-sample.point),weight};
    }

    // One point-to-plane step about the camera. Nearly horizontal patches
    // constrain height only, so a tilted floor estimate can't steer the quad.
    double a[4][5]{}, support = 0, error = 0;
    for (const auto& entry : matches) {
        const auto& m = entry.second;
        Vec3 n = m.normal;
        if (std::abs(n.z) > 0.95) n.x = n.y = 0;
        const double row[] = {n.x,n.y,n.z,cross(m.arm,n).z,m.residual};
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 5; ++j) a[i][j] += m.weight*row[i]*row[j];
        support += m.weight;
        error += m.weight*m.residual*m.residual;
    }
    if (support < 20) return {};

    // An IMU prior keeps weak directions close to the prediction and
    // makes the normal equations positive definite even for a single wall.
    double rhs[4];
    for (int i = 0; i < 4; ++i) {
        rhs[i] = a[i][4];
        a[i][i] += support*(i == 3 ? 1.0 : 0.1);
    }
    for (int i = 0; i < 4; ++i) {
        const double pivot = a[i][i];
        for (int j = i; j < 5; ++j) a[i][j] /= pivot;
        for (int k = 0; k < 4; ++k) {
            if (k == i) continue;
            const double factor = a[k][i];
            for (int j = i; j < 5; ++j) a[k][j] -= factor*a[i][j];
        }
    }
    double reduction = 0;
    for (int i = 0; i < 4; ++i) reduction += rhs[i]*a[i][4];
    if (!(reduction > 0.01*error)) return {};

    const Vec3 shift{a[0][4],a[1][4],a[2][4]};
    const double yaw = a[3][4];
    // Blend in at most 2 cm and 0.2 degrees per reconstructed keyframe.
    const double scale = 1/std::max({3.,length(shift)/0.02,std::abs(yaw)/(sim::pi/900)});
    return {scale*shift,scale*yaw};
}

} // namespace robots
