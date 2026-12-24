#include "camera.hpp"
#include <algorithm>
#include <limits>

namespace robots {
namespace {

using namespace sim;
using Color = std::uint32_t;
constexpr int width = RgbFrame::width, height = RgbFrame::height;

void put(RgbFrame& image, int i, Color rgb) {
    auto* dst = &image.pixels[3*i];
    dst[0] = rgb >> 16;
    dst[1] = rgb >> 8;
    dst[2] = rgb;
}

// Intersect a row with the four projected edges of a face. Each edge
// keeps the half-plane e.x + x*e.y + y*e.z >= 0.
struct Span {
    double left = 0, right = width-1;

    void clip(Vec3 e, int y) {
        const double d = e.x + y*e.z;
        if (e.y > 0) left = std::max(left, -d/e.y);
        else if (e.y < 0) right = std::min(right, -d/e.y);
        else if (d < 0) right = -1;
    }
};

struct View {
    RgbFrame& image;
    Vec3 origin, first, right, down;
    std::vector<double> inverseDepth = std::vector<double>(width*height);

    void box(Vec3 center, Vec3 half, Quat q, std::array<Color,3> colors,
             const Camera* camera = nullptr, std::size_t obstacle = 0) {
        const Vec3 p = q.inverseRotate(origin - center);
        if (std::abs(p.x) < half.x && std::abs(p.y) < half.y && std::abs(p.z) < half.z) {
            // A protruding lens can be inside an opaque obstacle after an impact.
            std::fill(inverseDepth.begin(), inverseDepth.end(), std::numeric_limits<double>::infinity());
            for (int i = 0; i < width*height; ++i) put(image,i,colors[0]);
            return;
        }
        // In box coordinates each ray component is linear in pixel x and y.
        const Vec3 a = q.inverseRotate(first), b = q.inverseRotate(right), c = q.inverseRotate(down);
        const Vec3 ray[] = {{a.x,b.x,c.x},{a.y,b.y,c.y},{a.z,b.z,c.z}};
        for (int i = 0; i < 3; ++i) {
            if (std::abs(p[i]) <= half[i]) continue;
            // The ray meets the facing plane at t = delta / ray[i].
            // Multiplying the other two slab tests by 1/t makes them linear.
            const double delta = std::copysign(half[i], p[i]) - p[i];
            const Vec3 inv = ray[i] / delta;
            const int j = (i+1)%3, k = (i+2)%3;
            const Vec3 u = ray[j] + p[j]*inv, v = ray[k] + p[k]*inv;
            const Vec3 edges[] = {half[j]*inv+u, half[j]*inv-u, half[k]*inv+v, half[k]*inv-v};
            for (int y = 0; y < height; ++y) {
                Span span;
                for (Vec3 e : edges) span.clip(e,y);
                if (span.left > span.right) continue;
                for (int x = int(std::ceil(span.left)); x <= span.right; ++x) {
                    const int index = y*width + x;
                    const double z = inv.x + x*inv.y + y*inv.z;
                    if (z <= inverseDepth[index]) continue;
                    inverseDepth[index] = z;
                    Color rgb = colors[i];
                    if (camera && obstacle == 0 && camera->floorPaint && i == 2 && p.z > 0) {
                        const Vec3 point = origin + (first + x*right + y*down)/z;
                        rgb = camera->floorPaint(point.x, point.y);
                    } else if (camera && camera->obstacleTexture) {
                        // u and v already contain the face coordinates times inverse depth.
                        Vec3 point;
                        point[i] = std::copysign(half[i], p[i]);
                        point[j] = (u.x + x*u.y + y*u.z)/z;
                        point[k] = (v.x + x*v.y + y*v.z)/z;
                        rgb = camera->obstacleTexture(obstacle,i,point,half,rgb);
                    }
                    put(image,index,rgb);
                }
            }
        }
    }
};

} // namespace

RgbFrame Camera::operator()(const SensorInput& input) const {
    const auto& world = input.world;
    const Body& body = world.bodies.at(input.body);
    const Quat q = body.orientation * mount.rotation;
    RgbFrame image;
    for (int i = 0; i < width*height; ++i) put(image,i,0x24354a);
    View view{image, body.localToWorld(mount.offset), q.rotate(ray(0,0)),
              q.rotate({0,-1,0}), q.rotate({0,0,-1})};
    for (std::size_t i = 0; i < world.obstacles.size(); ++i) {
        const Box& obstacle = world.obstacles[i];
        constexpr std::array<Color,3> gray{0x8b9cae,0x738698,0xc1cfdc};
        view.box(obstacle.center, obstacle.half, {}, obstacleColors ? obstacleColors(i) : gray,
                 this, i);
    }
    for (std::size_t i = 0; i < world.bodies.size(); ++i) {
        if (i == input.body) continue;
        const Body& body = world.bodies[i];
        const Color c = bodyColor ? bodyColor(i) : 0x535e6b;
        view.box(body.position, body.half, body.orientation, {c,c,c});
    }
    return image;
}

} // namespace robots
