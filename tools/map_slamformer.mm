// Offline mapping only sees a camera recording, never the simulator scene.
#include "recording.hpp"
#include "../graphics/raster.hpp"
#include "../graphics/viewer.hpp"
#ifdef __APPLE__
#import <AppKit/AppKit.h>
#endif
#include <cstdio>
#include <map>
#include <string>

namespace {

using namespace slamformer;
using sim::Vec3;
using robots::Gaussian;

std::vector<Prediction> reconstruct(const char* weights, const Recording& stream) {
    Model model(weights,stream.count);
    // Cache the frontend features. Only the joint pass needs dense points.
    model.forward(stream.frame(0),2,true);
    for (unsigned i = 2; i < stream.count; ++i)
        model.forward(stream.frame(i),1,true);
    std::fprintf(stderr,"Refining %u camera frames together...\n",stream.count);
    return model.refine();
}

Vec3 poseColumn(const Prediction& frame, int col) {
    const auto& m = frame.camera_pose;
    return {m[col],m[col+4],m[col+8]};
}

std::vector<Gaussian> cloud(const Recording& stream, const std::vector<Prediction>& frames) {
    // Model camera axes are right, down, forward. Undo the tour's 40 degree
    // downward mount and average the predicted up vectors to level the map.
    constexpr double tilt = 40*sim::pi/180;
    Vec3 up;
    for (const auto& f : frames)
        up -= std::cos(tilt)*poseColumn(f,1) + std::sin(tilt)*poseColumn(f,2);
    up = normalized(up);
    // Put the first straight leg of the tour along +X, using estimated poses.
    Vec3 travel = poseColumn(frames[std::max(1u,stream.count/5)],3) - poseColumn(frames.front(),3);
    if (length(cross(up,travel)) < 1e-6) travel = poseColumn(frames.front(),0);
    const Vec3 forward = normalized(cross(up,travel));
    const Vec3 right = cross(forward,up);

    // Keep the most confident RGB sample per voxel across all views.
    constexpr float minLogit = 2.2f; // About 90% after sigmoid.
    constexpr double cell = 0.005;   // SLAM-Former model units, not meters.
    struct Sample { float confidence; Gaussian point; };
    std::map<std::array<double,3>,Sample> best;
    for (unsigned i = 0; i < stream.count; ++i) {
        const auto& f = frames[i];
        auto point = [&](unsigned j) {
            const float* xyz = &f.points[3*j]; // Already in the joint world frame.
            const Vec3 v{xyz[0],xyz[1],xyz[2]};
            return Vec3{dot(v,right),dot(v,forward),dot(v,up)};
        };
        for (unsigned y = 0; y+1 < height; ++y) {
            for (unsigned x = 0; x+1 < width; ++x) {
                const unsigned j = y*width+x;
                const float score = f.confidence[j];
                if (!std::isfinite(score) || score < minLogit) continue;
                const Vec3 p = point(j);
                // The two neighboring rays give the optional splat view a
                // surface normal facing back toward the recording camera.
                const Vec3 normal = normalized(cross(point(j+width)-p,point(j+1)-p));
                if (!std::isfinite(dot(p,p)) || !(dot(normal,normal)>0)) continue;
                auto& sample = best[{std::floor(p.x/cell),std::floor(p.y/cell),std::floor(p.z/cell)}];
                if (score <= sample.confidence) continue;
                const auto* rgb = stream.frame(i)+3*j;
                const auto color = unsigned(rgb[0])<<16 | rgb[1]<<8 | rgb[2];
                sample = {score,{p,normal,0.7*cell,color,0.9}};
            }
        }
    }
    if (best.empty()) throw std::runtime_error("SLAM-Former returned no usable points");
    std::vector<Gaussian> map;
    map.reserve(best.size());
    for (const auto& item : best) map.push_back(item.second.point);
    return map;
}

void saveCloud(const std::string& path, const std::vector<Gaussian>& points) {
    std::ofstream file(path,std::ios::binary);
    file << "ply\nformat binary_little_endian 1.0\nelement vertex " << points.size()
         << "\nproperty float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
    for (const auto& p : points) {
        const float xyz[] = {float(p.center.x),float(p.center.y),float(p.center.z)};
        file.write(reinterpret_cast<const char*>(xyz),sizeof xyz);
        for (int shift : {16,8,0}) file.put(static_cast<char>(p.color >> shift));
    }
    file.close();
    if (!file) throw std::runtime_error("cannot write " + path);
}

#ifdef __APPLE__
constexpr auto viewExtension = ".png";
void saveView(const std::string& path, const graphics::Color* pixels) {
    @autoreleasepool {
        auto* image = [[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nullptr
            pixelsWide:graphics::width pixelsHigh:graphics::height bitsPerSample:8 samplesPerPixel:3
            hasAlpha:NO isPlanar:NO colorSpaceName:NSCalibratedRGBColorSpace
            bytesPerRow:3*graphics::width bitsPerPixel:24];
        auto* rgb = image.bitmapData;
        if (!rgb) throw std::runtime_error("cannot allocate preview image");
        for (int i = 0; i < graphics::width*graphics::height; ++i) {
            *rgb++ = pixels[i] >> 16;
            *rgb++ = pixels[i] >> 8;
            *rgb++ = pixels[i];
        }
        auto* png = [image representationUsingType:NSBitmapImageFileTypePNG properties:@{}];
        if (![png writeToFile:[NSString stringWithUTF8String:path.c_str()] atomically:YES])
            throw std::runtime_error("cannot write " + path);
    }
}
#else
constexpr auto viewExtension = ".ppm";
void saveView(const std::string& path, const graphics::Color* pixels) {
    std::ofstream file(path,std::ios::binary);
    file << "P6\n" << graphics::width << ' ' << graphics::height << "\n255\n";
    for (int i = 0; i < graphics::width*graphics::height; ++i)
        for (int shift : {16,8,0}) file.put(static_cast<char>(pixels[i] >> shift));
    file.close();
    if (!file) throw std::runtime_error("cannot write " + path);
}
#endif

} // namespace

int main(int argc, char** argv) try {
    const bool save = argc >= 5 && !std::strcmp(argv[3],"--save");
    const bool headless = argc == 6 && !std::strcmp(argv[5],"--no-view");
    if (argc != 3 && !(save && (argc == 5 || headless))) {
        std::fprintf(stderr,"Usage: %s weights.bin stream.rgb [--save directory [--no-view]]\n",argv[0]);
        return 1;
    }
    Recording stream(argv[2]);
    std::fprintf(stderr,"Running SLAM-Former on %u frames...\n",stream.count);
    auto points = cloud(stream,reconstruct(argv[1],stream));
    std::fprintf(stderr,"%zu colored points\n",points.size());
    const std::string base = save ? std::string(argv[4]) + "/apartment" : "";
    if (save) saveCloud(base+".ply",points);
    graphics::SplatViewer viewer(std::move(points),stream.count);
    if (save) {
        saveView(base+viewExtension,viewer.frame());
        std::fprintf(stderr,"Saved %s.ply and %s%s\n",base.c_str(),base.c_str(),viewExtension);
    }
    if (!headless) {
        graphics::Window window;
        if (!window.open(graphics::width,graphics::height,"Playpen | SLAM-Former apartment map"))
            throw std::runtime_error("no display available. Use make apartment-map SAVE=build/map HEADLESS=1");
        viewer.inspect(window);
    }
} catch (const std::exception& error) {
    std::fprintf(stderr,"map-slamformer: %s\n",error.what());
    return 1;
}
