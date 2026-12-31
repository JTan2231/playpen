#include "viewer.hpp"
#include "raster.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <limits>
#include <thread>
#include <utility>

namespace graphics {
namespace {

constexpr int top = 56, bottom = height - 56;
constexpr float cutoff = 2.5f; // Gaussian radius in standard deviations.

struct Axes {
    Vec3 right, down, eye;

    Axes(double azimuth, double elevation) {
        const double c = std::cos(azimuth), s = std::sin(azimuth);
        right = {c,s,0};
        eye = {s*std::cos(elevation),-c*std::cos(elevation),std::sin(elevation)};
        down = cross(right,eye);
    }

    Vec3 project(Vec3 p) const { return {dot(right,p),dot(down,p),dot(eye,p)}; }
};

struct Ellipse {
    float x, y, depth, xx, xy, yy, opacity;
    Color color;
};

void draw(Color* pixels, const Ellipse& e, int w, int top, int bottom) {
    // Tabulate exp(-r^2/2) by squared distance for the inner loop.
    constexpr int steps = 64;
    static const auto falloff = [] {
        std::array<float,int(cutoff*cutoff*steps)+1> values;
        for (std::size_t i = 0; i < values.size(); ++i) values[i] = std::exp(-0.5f*i/steps);
        return values;
    }();

    // Complete the square in x. Each row has a shifted center and the
    // same conditional variance, even for a tilted Gaussian.
    const float slope = e.xy/e.yy, variance = e.xx - slope*e.xy;
    const float inv = steps/variance, radius = cutoff*std::sqrt(e.yy);
    const int y0 = std::max(top,int(std::ceil(e.y-radius)));
    const int y1 = std::min(bottom-1,int(e.y+radius));
    for (int y = y0; y <= y1; ++y) {
        const float dy = y-e.y, row = dy*dy/e.yy;
        const float center = e.x + slope*dy;
        const float span = std::sqrt(std::max(0.f,(cutoff*cutoff-row)*variance));
        const int x0 = std::max(0,int(std::ceil(center-span)));
        const int x1 = std::min(w-1,int(std::floor(center+span)));
        for (int x = x0; x <= x1; ++x) {
            const float dx = x-center;
            const int index = int(steps*row + dx*dx*inv);
            const float alpha = e.opacity * falloff[std::min(index,int(falloff.size())-1)];
            Color& c = pixels[y*w+x];
            c = mix(c,e.color,alpha);
        }
    }
}

void controls(Color* pixels, std::size_t count, double zoom, bool points, bool cloud) {
    constexpr Color light = 0xe3edf8, muted = 0x8fa5bc, aqua = 0x36edd9;
    char label[48];
    text(pixels,28,18,cloud ? "POINTS" : points ? "CENTERS" : "SPLATS",light,3);
    std::snprintf(label,sizeof label,"%zu %s",count,cloud ? "POINTS" : "GAUSSIANS");
    text(pixels,228,22,label,aqua);
    std::snprintf(label,sizeof label,"%4.0f%%",100*zoom);
    text(pixels,876,22,"ZOOM",muted);
    text(pixels,938,22,label,light);

    auto hint = [&](int x, const char* key, const char* action) {
        text(pixels,x,606,key,aqua);
        text(pixels,x+12*(int(std::strlen(key))+1),606,action,light);
    };
    hint(28,"LEFT DRAG","ORBIT");
    hint(255,"RIGHT DRAG","PAN");
    hint(470,"SCROLL","ZOOM");
    hint(649,"P",points ? "SPLATS" : "POINTS");
    hint(792,"R","RESET");
    hint(924,"Q","QUIT");
}

} // namespace

SplatViewer::SplatViewer(std::vector<Gaussian> splats, const char* emptyMessage,
                         std::optional<std::size_t> discoveries, bool points)
    : model(std::move(splats)), background(width*height,0x0e1722), showPoints(points) {
    for (int y = top; y < bottom; ++y) {
        for (int x = 0; x < width; ++x) {
            const int u = x-width/2, v = y-height/2;
            background[y*width+x] = mix(0x24354a,0x101925,(u*u+v*v)/310000.);
        }
    }
    for (int y : {top-1,bottom}) std::fill_n(background.data()+y*width,width,0x304053);
    if (discoveries) {
        char label[32];
        std::snprintf(label,sizeof label,"%zu SURFACE SAMPLES",*discoveries);
        text(background.data(),524,22,label,0xe3edf8);
    }
    if (model.empty()) {
        const int x = std::max(0,width/2 - 6*int(std::strlen(emptyMessage)));
        text(background.data(),x,316,emptyMessage,0xe3edf8);
        return;
    }

    reset();
}

SplatViewer::SplatViewer(std::vector<Gaussian> cloud, std::size_t cameraFrames)
    : SplatViewer(std::move(cloud),"NO POINTS RECONSTRUCTED",{},true) {
    pointCloud = true;
    char label[48];
    std::snprintf(label,sizeof label,"SLAMFORMER / %zu FRAMES",cameraFrames);
    text(background.data(),524,22,label,0xe3edf8);
}

void SplatViewer::reset() {
    view = {};
    view.fit(model,width-72,bottom-top-56,showPoints || pointCloud);
    homeScale = view.scale;
}

bool SplatViewer::View::fit(const std::vector<Gaussian>& model, int w, int h, bool allCenters) {
    // Normally frame the middle 99% of front-facing splats. In the
    // diagnostic view the outliers themselves are worth inspecting.
    const Axes axes(azimuth,elevation);
    std::vector<Vec3> points;
    points.reserve(model.size());
    for (const auto& g : model) {
        if (allCenters || dot(g.normal,axes.eye) > 0) points.push_back(axes.project(g.center));
    }
    if (points.empty()) return false;
    Vec3 lo, hi;
    const auto trim = allCenters ? 0 : points.size()/200;
    for (int i = 0; i < 3; ++i) {
        auto less = [i](const Vec3& a, const Vec3& b) { return a[i] < b[i]; };
        std::nth_element(points.begin(),points.begin()+trim,points.end(),less);
        lo[i] = points[trim][i];
        std::nth_element(points.begin(),points.end()-trim-1,points.end(),less);
        hi[i] = points[points.size()-trim-1][i];
    }
    const Vec3 mid = (lo+hi)*0.5;
    target = mid.x*axes.right + mid.y*axes.down + mid.z*axes.eye;
    scale = std::min(w/std::max(1.,hi.x-lo.x), h/std::max(1.,hi.y-lo.y));
    return true;
}

bool SplatViewer::update(const ViewInput& input) {
    if (input.togglePoints) showPoints = !showPoints;
    if (input.reset) reset();
    if (!(input.orbitX || input.orbitY || input.panX || input.panY || input.zoom))
        return input.reset || input.redraw || input.togglePoints;
    view.azimuth -= input.orbitX*0.007;
    view.elevation = std::clamp(view.elevation + input.orbitY*0.007,-sim::pi/2,sim::pi/2);
    view.scale = std::clamp(view.scale*std::pow(1.16,input.zoom),0.2*homeScale,10*homeScale);
    const Axes axes(view.azimuth,view.elevation);
    view.target -= (input.panX*axes.right + input.panY*axes.down)/view.scale;
    return true;
}

void SplatViewer::View::render(const std::vector<Gaussian>& model, Color* pixels,
                               int w, int h, int margin, bool points) const {
    const Axes axes(azimuth,elevation);
    if (points) {
        // Include back faces. Only the nearest center owns a shared pixel.
        std::vector<double> depth(w*h,-std::numeric_limits<double>::infinity());
        for (const auto& g : model) {
            const Vec3 p = axes.project(g.center-target);
            const int x = std::lround(w/2 + scale*p.x), y = std::lround(h/2 + scale*p.y);
            if (x < 0 || x >= w || y < margin || y >= h-margin) continue;
            const int i = y*w+x;
            if (p.z <= depth[i]) continue;
            depth[i] = p.z;
            pixels[i] = g.color;
        }
        return;
    }
    std::vector<Ellipse> visible;
    visible.reserve(model.size());
    for (const auto& g : model) {
        // Hide surfaces viewed from behind so the near walls cut away as we orbit.
        const Vec3 n = axes.project(g.normal);
        if (n.z <= 0) continue;
        const Vec3 p = axes.project(g.center-target);
        const float x = w/2 + scale*p.x, y = h/2 + scale*p.y;
        const float sigma = g.sigma*scale, radius = cutoff*sigma + 2;
        if (x < -radius || x > w+radius || y < margin-radius || y > h-margin+radius) continue;
        // Project the covariance onto the screen axes. Thickness along
        // the normal is 15% of the tangent sigma. Add a subpixel filter.
        const float variance = sigma*sigma + 0.2f;
        const float thin = (1-Gaussian::thickness*Gaussian::thickness)*sigma*sigma;
        const float nx = n.x, ny = n.y;
        visible.push_back({x,y,float(p.z),variance-thin*nx*nx,-thin*nx*ny,
                           variance-thin*ny*ny,float(g.opacity),g.color});
    }
    std::sort(visible.begin(),visible.end(),[](const Ellipse& a, const Ellipse& b) {
        return a.depth < b.depth;
    });
    for (const auto& e : visible) draw(pixels,e,w,margin,h-margin);
}

void SplatViewer::preview(std::vector<Color>& pixels, int w, int h, const std::vector<Gaussian>& model,
                          bool points) {
    pixels.assign(w*h,0x19283a);
    if (model.empty()) return;
    View camera;
    // The first patch can be a wall facing away from the usual view.
    if (!camera.fit(model,w*5/6,h*5/6,points)) {
        camera.azimuth += sim::pi;
        camera.elevation = -camera.elevation;
        camera.fit(model,w*5/6,h*5/6,points);
    }
    // Leave room for the scan to grow during takeoff.
    camera.scale = std::min(camera.scale,w/6.);
    camera.render(model,pixels.data(),w,h,0,points);
}

void SplatViewer::inspect(Window& window, const volatile std::sig_atomic_t* quit) {
    ViewInput input;
    if (!window.present(frame())) return;
    while ((!quit || !*quit) && window.poll(input)) {
        if (std::find(input.apartmentKeys.begin(),input.apartmentKeys.end(),ApartmentKey::deselect)
            != input.apartmentKeys.end()) return;
        if (update(input)) {
            if (!window.present(frame())) return;
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
}

const Color* SplatViewer::frame() {
    pixels = background;
    view.render(model,pixels.data(),width,height,top,showPoints);
    controls(pixels.data(),model.size(),view.scale/homeScale,showPoints,pointCloud);
    return pixels.data();
}

} // namespace graphics
