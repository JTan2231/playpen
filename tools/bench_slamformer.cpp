// Offline replay. No dependency on a scene, vehicle or camera implementation.
#include "../slamformer/model.hpp"
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <stdexcept>

using namespace slamformer;
using Clock = std::chrono::steady_clock;

static double elapsed(Clock::time_point start) {
    return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
}

int main(int argc, char** argv) try {
    if (argc<3 || argc>4) {
        std::fprintf(stderr,"Usage: %s weights.bin stream.rgb [frame_count]\n",argv[0]);
        return 1;
    }
    std::ifstream file(argv[2],std::ios::binary);
    char magic[8];
    std::uint32_t header[6];
    file.read(magic,sizeof(magic));
    file.read(reinterpret_cast<char*>(header),sizeof(header));
    if (!file || std::memcmp(magic,"RGB8v1\0",8) || header[0]!=width || header[1]!=height)
        throw std::runtime_error("expected a 224x168 RGB8v1 recording");
    auto n = argc==4 ? std::stoul(argv[3]) : header[2];
    if (n<2 || n>header[2]) throw std::runtime_error("invalid frame count");
    Model model(argv[1],n);
    std::vector<std::uint8_t> rgb(n*3*pixels);
    if (!file.read(reinterpret_cast<char*>(rgb.data()),rgb.size()))
        throw std::runtime_error("truncated stream");

    auto start = Clock::now();
    auto output = model.forward(rgb.data(),2);
    std::printf("Initial pair %.1f ms\n",elapsed(start));
    start = Clock::now();
    for (unsigned i=2; i<n; ++i)
        output = model.forward(rgb.data()+i*3*pixels);
    if (n>2) {
        double ms = elapsed(start)/(n-2);
        std::printf("%zu streaming frames, %.2f ms/frame, %.2f fps\n",n-2,ms,1000/ms);
    }
    auto report = [](const Prediction& p) {
        auto& m = p.camera_pose;
        constexpr unsigned center = width*(height/2)+width/2;
        std::printf("Last pose t=(%.5f %.5f %.5f), center depth %.5f, confidence %.5f\n",
                    m[3],m[7],m[11],p.local_points[3*center+2],p.confidence[center]);
    };
    report(output.back());
    start = Clock::now();
    output = model.refine();
    std::printf("Joint refinement of %zu frames %.1f ms\n",n,elapsed(start));
    report(output.back());
} catch (const std::exception& error) {
    std::fprintf(stderr,"%s\n",error.what());
    return 1;
}
