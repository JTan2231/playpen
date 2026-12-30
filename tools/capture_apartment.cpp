#include "../simulation/scene.hpp"
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <vector>

namespace {

using robots::RgbFrame;
constexpr int width = 224, height = 168;

// Integrate each output pixel over its footprint. In common units, a source
// pixel spans 7 and a destination pixel spans 20 along either axis.
void downsample(const RgbFrame& image, std::uint8_t* out) {
    constexpr int src = 7, dst = 20;
    static_assert(RgbFrame::width*src == width*dst && RgbFrame::height*src == height*dst);
    for (int y = 0; y < height*dst; y += dst) {
        for (int x = 0; x < width*dst; x += dst) {
            int sum[3]{};
            for (int j = y/src; j*src < y+dst; ++j) {
                const int dy = std::min((j+1)*src,y+dst) - std::max(j*src,y);
                for (int i = x/src; i*src < x+dst; ++i) {
                    const int dx = std::min((i+1)*src,x+dst) - std::max(i*src,x);
                    const auto* p = &image.pixels[3*(j*RgbFrame::width+i)];
                    for (int c = 0; c < 3; ++c) sum[c] += dx*dy*p[c];
                }
            }
            for (int s : sum) *out++ = (s+dst*dst/2)/(dst*dst);
        }
    }
}

} // namespace

int main(int argc, char** argv) try {
    const bool full = argc > 2 && !std::strcmp(argv[2],"--full");
    const int next = full ? 3 : 2;
    unsigned trash = 0;
    if (argc == next+2 && !std::strcmp(argv[next],"--trash")) {
        const char* value = argv[next+1];
        const char* end = value + std::strlen(value);
        const auto parsed = std::from_chars(value,end,trash);
        if (parsed.ec != std::errc{} || parsed.ptr != end || trash > 100) {
            std::fprintf(stderr,"Expected --trash to be an integer from 0 to 100.\n");
            return 1;
        }
    } else if (argc != next) {
        std::fprintf(stderr,"Usage: %s output.rgb [--full] [--trash 0-100]\n",argv[0]);
        return 1;
    }
    simulation::Settings settings;
    if (argc == next+2) settings.trash.all = trash;
    simulation::Scene scene(settings);
    std::ofstream file(argv[1], std::ios::binary);
    if (!file) {
        std::perror(argv[1]);
        return 1;
    }
    const auto& layout = scene.indoor;
    std::printf("Scattered trash covers %.4f of %.4f m² of usable flat surfaces (%.2f%%)\n",
                layout.trashArea,layout.flatArea,layout.flatArea ? 100*layout.trashArea/layout.flatArea : 0);
    constexpr int first = 2*robots::tickRate;
    static_assert(first%robots::framePeriod == 0);
    int stride = 3*robots::framePeriod;
    // The benchmark uses the first 48 samples. For a full survey, keep
    // evenly spaced frames through the return without growing the model's
    // cache beyond the original 96 frames. The host decides when to land.
    constexpr int capacity = 96;
    std::vector<std::array<std::uint8_t,width*height*3>> frames;
    frames.reserve(capacity);
    while (scene.ticks < scene.network.host().route().descentTick()) {
        scene.step();
        if (!scene.quad.battery.powered()) break;
        if (scene.ticks < first || (scene.ticks-first)%stride) continue;
        if (frames.size() == capacity) {
            for (int i = 1; i < capacity/2; ++i) frames[i] = frames[2*i];
            frames.resize(capacity/2);
            stride *= 2;
        }
        downsample(scene.quad.sensors.latest(robots::camera).value,frames.emplace_back().data());
        if (!full && frames.size() == 48) break;
    }

    // RGB8v2 appends the camera's downward tilt in millidegrees to the
    // original 32-byte header. Frame n was captured at (first + n*stride) / tickRate.
    file.write("RGB8v2\0",8);
    const int count = static_cast<int>(frames.size());
    const int tilt = int(std::lround(settings.cameraAngle * 1000));
    for (std::uint32_t v : {width, height, count, robots::tickRate, first, stride, tilt})
        for (int b = 0; b < 32; b += 8) file.put(static_cast<char>(v >> b));
    for (const auto& frame : frames)
        file.write(reinterpret_cast<const char*>(frame.data()),frame.size());
    file.close();
    if (!file) {
        std::fprintf(stderr,"Failed to write %s\n",argv[1]);
        return 1;
    }
} catch (const std::runtime_error& error) {
    std::fprintf(stderr,"capture-apartment: %s\n",error.what());
    return 1;
}
