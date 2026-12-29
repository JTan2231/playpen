#include "../simulation/scene.hpp"
#include <algorithm>
#include <charconv>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>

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
    const bool tour = argc > 2 && !std::strcmp(argv[2],"--tour");
    const int next = tour ? 3 : 2;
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
        std::fprintf(stderr,"Usage: %s output.rgb [--tour] [--trash 0-100]\n",argv[0]);
        return 1;
    }
    // Match --scenario apartment --tour. Capture every third quad camera
    // sample after takeoff and skip the network and reconstruction.
    auto apartment = *simulation::findScenario("apartment");
    apartment.room->guided = false;
    apartment.room->cameraAngle = 40;
    if (argc == next+2) apartment.room->trash.all = trash;
    simulation::Scene scene(simulation::setupFor(&apartment, true));
    std::ofstream file(argv[1], std::ios::binary);
    if (!file) {
        std::perror(argv[1]);
        return 1;
    }
    const auto& layout = scene.indoor;
    std::printf("Scattered trash covers %.4f of %.4f m² of usable flat surfaces (%.2f%%)\n",
                layout.trashArea,layout.flatArea,layout.flatArea ? 100*layout.trashArea/layout.flatArea : 0);
    constexpr int first = 2*robots::tickRate, stride = 3*robots::framePeriod;
    // The short benchmark stops at the bedroom. For mapping, keep recording
    // through the bathroom and the return to the living room before landing.
    const int count = tour ? 1 + (21*robots::tickRate - first)/stride : 48;
    static_assert(first%robots::framePeriod == 0);

    // 32-byte header followed by tight top-left RGB8 frames. Frame n was
    // captured at (first + n*stride) / tickRate seconds.
    file.write("RGB8v1\0",8);
    for (std::uint32_t v : {width, height, count, robots::tickRate, first, stride})
        for (int b = 0; b < 32; b += 8) file.put(static_cast<char>(v >> b));
    std::uint8_t rgb[width*height*3];
    for (int n = 0; n < count && file; ++n) {
        while (scene.ticks < first + n*stride) scene.step();
        downsample(scene.quad.sensors.latest(robots::camera).value, rgb);
        file.write(reinterpret_cast<const char*>(rgb), sizeof rgb);
    }
    file.close();
    if (!file) {
        std::fprintf(stderr,"Failed to write %s\n",argv[1]);
        return 1;
    }
} catch (const std::runtime_error& error) {
    std::fprintf(stderr,"capture-apartment: %s\n",error.what());
    return 1;
}
