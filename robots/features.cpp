#include "features.hpp"
#include <algorithm>
#include <cmath>
#include <utility>

namespace robots {
namespace {

constexpr int w = RgbFrame::width, h = RgbFrame::height;
constexpr int capacity = 150;

std::vector<float> grayscale(const RgbFrame& frame) {
    std::vector<float> gray(w*h);
    for (int i = 0; i < w*h; ++i) {
        const auto* p = &frame.pixels[3*i];
        gray[i] = (p[0]+2*p[1]+p[2])*0.25f;
    }
    // Suppress isolated impulses before taking image derivatives.
    for (int y = 1; y < h-1; ++y)
        for (int i = y*w+1; i < (y+1)*w-1; ++i)
            if (gray[i] == 0 || gray[i] == 255)
                gray[i] = (gray[i-1]+gray[i+1]+gray[i-w]+gray[i+w])*0.25f;

    auto smooth = gray;
    const auto row = [&](int j) { return gray[j-1]+2*gray[j]+gray[j+1]; };
    for (int y = 1; y < h-1; ++y)
        for (int i = y*w+1; i < (y+1)*w-1; ++i)
            smooth[i] = (row(i-w)+2*row(i)+row(i+w))*(1.f/16);
    return smooth;
}

// Bilinear sampling at a subpixel center, with one common fractional offset.
template<int n>
bool patch(const std::vector<float>& image, int width, double x, double y, float (&out)[n][n]) {
    const int height = int(image.size())/width;
    if (!(x >= n/2 && x < width-n/2-1 && y >= n/2 && y < height-n/2-1)) return false;
    const float u = x-int(x), v = y-int(y);
    for (int j = 0; j < n; ++j) {
        const float* p = &image[(int(y)+j-n/2)*width+int(x)-n/2];
        for (int i = 0; i < n; ++i)
            out[j][i] = (1-v)*((1-u)*p[i]+u*p[i+1]) + v*((1-u)*p[i+width]+u*p[i+width+1]);
    }
    return true;
}

// Lucas-Kanade translation at one level. Keeping the gradients on the
// source patch lets us reuse the same 2x2 system through the iterations.
bool refine(const std::vector<float>& from, const std::vector<float>& to, int width,
            double x, double y, double& u, double& v) {
    constexpr int n = 9;
    float source[n+2][n+2], target[n][n], dx[n][n], dy[n][n];
    if (!patch(from,width,x,y,source)) return false;
    float xx = 0, xy = 0, yy = 0;
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            const float a = dx[j][i] = (source[j+1][i+2]-source[j+1][i])*0.5f;
            const float b = dy[j][i] = (source[j+2][i+1]-source[j][i+1])*0.5f;
            xx += a*a;
            xy += a*b;
            yy += b*b;
        }
    const float det = xx*yy-xy*xy;
    if (det <= 100*(xx+yy)) return false;
    for (int iteration = 0; iteration < 9; ++iteration) {
        if (!patch(to,width,u,v,target)) return false;
        float bx = 0, by = 0, error = 0;
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                const float r = source[j+1][i+1]-target[j][i];
                bx += dx[j][i]*r;
                by += dy[j][i]*r;
                error += std::abs(r);
            }
        const double du = (yy*bx-xy*by)/det, dv = (xx*by-xy*bx)/det;
        u += du;
        v += dv;
        if (du*du+dv*dv < 0.001) return error < 14*n*n;
    }
    return false;
}

double distanceSquared(Feature a, Feature b) {
    return (a.x-b.x)*(a.x-b.x)+(a.y-b.y)*(a.y-b.y);
}

} // namespace

bool FeatureTracker::follow(const Pyramid& from, const Pyramid& to, sim::Quat rotation,
                            Feature& point) {
    constexpr double f = w*0.5, cx = (w-1)*0.5, cy = (h-1)*0.5;
    const auto ray = rotation.rotate(Camera::ray(point.x,point.y));
    if (ray.x <= 0) return false;
    double x = cx-f*ray.y/ray.x, y = cy-f*ray.z/ray.x;
    for (int level = int(from.size())-1; level >= 0; --level) {
        const int scale = 1<<level;
        // The center of a downsampled pixel is halfway between its inputs.
        auto down = [scale](double p) { return (p+0.5)/scale-0.5; };
        double u = down(x), v = down(y);
        if (refine(from[level],to[level],w/scale,down(point.x),down(point.y),u,v)) {
            x = (u+0.5)*scale-0.5;
            y = (v+0.5)*scale-0.5;
        } else if (!level) return false;
    }
    point = {point.id,x,y};
    return true;
}

void FeatureTracker::replenish(const std::vector<float>& half) {
    // Choose the strongest Shi-Tomasi corner per 32x32 full-resolution tile.
    constexpr int width = w/2, tile = 16;
    struct Corner { float score; Feature point; };
    std::array<Corner,(width/tile)*(h/2/tile)> corners{};
    for (int y = 4; y < h/2-4; ++y)
        for (int x = 4; x < width-4; ++x) {
            float xx = 0, xy = 0, yy = 0;
            for (int j = -1; j <= 1; ++j)
                for (int i = -1; i <= 1; ++i) {
                    const int p = (y+j)*width+x+i;
                    const float a = half[p+1]-half[p-1], b = half[p+width]-half[p-width];
                    xx += a*a;
                    xy += a*b;
                    yy += b*b;
                }
            const float score = xx+yy-std::sqrt((xx-yy)*(xx-yy)+4*xy*xy);
            auto& best = corners[(y/tile)*(width/tile)+x/tile];
            if (score > best.score) best = {score,{0,2*x+0.5,2*y+0.5}};
        }
    std::sort(corners.begin(),corners.end(),[](const Corner& a, const Corner& b) {
        return a.score > b.score;
    });
    for (auto& corner : corners) {
        if (features.size() >= capacity || corner.score < 500) break;
        auto close = [&](Feature p) { return distanceSquared(p,corner.point) < 16*16; };
        if (std::any_of(features.begin(),features.end(),close)) continue;
        corner.point.id = nextId++;
        features.push_back(corner.point);
    }
}

const std::vector<Feature>& FeatureTracker::track(const RgbFrame& image, sim::Quat previousToCurrent) {
    Pyramid current;
    current[0] = grayscale(image);
    for (std::size_t level = 1; level < current.size(); ++level) {
        const int width = w>>level, height = h>>level;
        current[level].resize(width*height);
        const auto& src = current[level-1];
        for (int y = 0; y < height; ++y)
            for (int x = 0; x < width; ++x) {
                const int i = 4*y*width+2*x;
                current[level][y*width+x] = (src[i]+src[i+1]+src[i+2*width]+src[i+2*width+1])*0.25f;
            }
    }
    const sim::Quat inverse{previousToCurrent.w,-previousToCurrent.v};
    std::size_t kept = 0;
    for (Feature old : features) {
        Feature next = old;
        if (!follow(previous,current,previousToCurrent,next)) continue;
        Feature back = next;
        if (!follow(current,previous,inverse,back) || distanceSquared(old,back) > 0.8*0.8) continue;
        features[kept++] = next;
    }
    features.resize(kept);
    if (kept < capacity) replenish(current[1]);
    previous = std::move(current);
    return features;
}

} // namespace robots
