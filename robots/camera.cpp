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

// Intersect a span with the half-line offset + position*slope >= 0.
struct Span {
    double first, last;

    void clip(double offset, double slope) {
        if (slope > 0) first = std::max(first, -offset/slope);
        else if (slope < 0) last = std::min(last, -offset/slope);
        else if (offset < 0) last = -1;
    }
};

struct View {
    RgbFrame& image;
    Vec3 origin, first, right, down;
    Vec3 depth = cross(right,down)/(0.5*width);
    std::vector<double> inverseDepth = std::vector<double>(width*height);

    template<std::size_t N, class Paint>
    void rasterize(const Vec3 (&edges)[N], Span rows, Vec3 inv, Paint paint) {
        for (int y = int(std::floor(rows.first)); y <= std::ceil(rows.last); ++y) {
            Span span{0,width-1};
            for (Vec3 e : edges) span.clip(e.x + y*e.z,e.y);
            if (span.first > span.last) continue;
            for (int x = int(std::ceil(span.first)); x <= span.last; ++x) {
                const int index = y*width + x;
                const double z = inv.x + x*inv.y + y*inv.z;
                if (z <= inverseDepth[index]) continue;
                inverseDepth[index] = z;
                put(image,index,paint(x,y,z));
            }
        }
    }

    // Homogeneous pixel coordinates (t, x*t, y*t) for a point at ray parameter t.
    Vec3 project(Vec3 p) const {
        p -= origin;
        const double t = dot(p,depth);
        return {t,dot(p,right)+(width-1)*0.5*t,dot(p,down)+(height-1)*0.5*t};
    }

    void triangle(const ObstacleMesh::Face& face) {
        const Vec3 a = project(face.a), b = project(face.b), c = project(face.c);
        if (a.x <= 0 && b.x <= 0 && c.x <= 0) return;
        for (int i : {1,2}) {
            const double end = i == 1 ? width-1 : height-1;
            if (a[i] < 0 && b[i] < 0 && c[i] < 0) return;
            if (a[i] > end*a.x && b[i] > end*b.x && c[i] > end*c.x) return;
        }
        Span rows{0,height-1};
        if (a.x > 0 && b.x > 0 && c.x > 0) {
            const double u = a.z/a.x, v = b.z/b.x, w = c.z/c.x;
            rows.first = std::max(0.0,std::min({u,v,w}));
            rows.last = std::min(rows.last,std::max({u,v,w}));
        }
        // The three edge functions are barycentric weights divided by t.
        // Their sum gives inverse depth even for faces crossing the lens plane.
        const Vec3 bc = cross(b,c);
        const double det = dot(a,bc);
        if (det == 0) return;
        const Vec3 edges[] = {bc/det,cross(c,a)/det,cross(a,b)/det};
        rasterize(edges,rows,edges[0]+edges[1]+edges[2],
                  [&](int,int,double) { return face.color; });
    }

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
            // Each edge keeps e.x + x*e.y + y*e.z >= 0. Maximize over x
            // to skip rows where even the best endpoint lies outside.
            Span rows{0,height-1};
            for (Vec3 e : edges) rows.clip(e.x + std::max(0.0,(width-1)*e.y),e.z);
            if (rows.first > rows.last) continue;
            rasterize(edges,rows,inv,[&](int x, int y, double z) {
                if (camera && obstacle == 0 && camera->floorPaint && i == 2 && p.z > 0) {
                    const Vec3 point = origin + (first + x*right + y*down)/z;
                    return camera->floorPaint(point.x, point.y);
                }
                if (camera && camera->obstacleTexture) {
                    // u and v already contain the face coordinates times inverse depth.
                    Vec3 point;
                    point[i] = std::copysign(half[i], p[i]);
                    point[j] = (u.x + x*u.y + y*u.z)/z;
                    point[k] = (v.x + x*v.y + y*v.z)/z;
                    return camera->obstacleTexture(obstacle,i,point,half,colors[i]);
                }
                return colors[i];
            });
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
    const auto boxes = obstacleMesh ? std::min(obstacleMesh->first,world.obstacles.size())
                                    : world.obstacles.size();
    for (std::size_t i = 0; i < boxes; ++i) {
        const Box& obstacle = world.obstacles[i];
        constexpr std::array<Color,3> gray{0x8b9cae,0x738698,0xc1cfdc};
        view.box(obstacle.center, obstacle.half, obstacle.orientation,
                 obstacleColors ? obstacleColors(i) : gray, this, i);
    }
    if (obstacleMesh)
        for (const auto& face : obstacleMesh->faces) view.triangle(face);
    for (std::size_t i = 0; i < world.bodies.size(); ++i) {
        if (i == input.body) continue;
        const Body& body = world.bodies[i];
        const Color c = bodyColor ? bodyColor(i) : 0x535e6b;
        view.box(body.position, body.half, body.orientation, {c,c,c});
    }
    return image;
}

} // namespace robots
