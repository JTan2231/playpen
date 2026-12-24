#pragma once

#include "streams.hpp"
#include <array>
#include <cmath>

namespace robots {

struct LidarScan {
    static constexpr int beams = 360;
    static constexpr double range = 5.0; // Metres, also returned for no hit.
    std::array<float,beams> distances;

    // Counterclockwise from the horizontal projection of body forward.
    static sim::Vec3 direction(int i) {
        const double angle = i*(2*sim::pi/beams);
        return {std::cos(angle),std::sin(angle),0};
    }
};

// Ideal level-stabilized scanner at the center of mass. Only the static
// obstacles intersecting the horizontal scan plane can return a beam.
struct Lidar {
    LidarScan operator()(const SensorInput& input) const {
        const auto& body = input.world.bodies.at(input.body);
        const auto forward = body.orientation.rotate({1,0,0});
        const double yaw = std::atan2(forward.y,forward.x);
        const double c = std::cos(yaw), s = std::sin(yaw);
        LidarScan scan;
        scan.distances.fill(LidarScan::range);
        std::array<sim::Vec3,LidarScan::beams> rays;
        for (int i = 0; i < LidarScan::beams; ++i) {
            const auto d = LidarScan::direction(i);
            rays[i] = {c*d.x-s*d.y,s*d.x+c*d.y,0};
        }

        for (const auto& box : input.world.obstacles) {
            const auto p = box.center-body.position, h = box.half;
            if (std::abs(p.z) > h.z || std::abs(p.x) > h.x+LidarScan::range ||
                std::abs(p.y) > h.y+LidarScan::range) continue;
            if (std::abs(p.x) <= h.x && std::abs(p.y) <= h.y) {
                scan.distances.fill(0);
                return scan;
            }
            // A ray can enter the rectangle only on a face facing the scanner.
            for (int axis : {0,1}) {
                if (std::abs(p[axis]) <= h[axis]) continue;
                const double face = p[axis]-std::copysign(h[axis],p[axis]);
                const int across = 1-axis;
                for (int i = 0; i < LidarScan::beams; ++i) {
                    if (face*rays[i][axis] <= 0) continue;
                    const double t = face/rays[i][axis];
                    if (t < scan.distances[i] && std::abs(t*rays[i][across]-p[across]) <= h[across]+1e-12)
                        scan.distances[i] = float(t);
                }
            }
        }
        return scan;
    }
};

} // namespace robots
