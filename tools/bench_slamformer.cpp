// Offline replay. No dependency on a scene, vehicle or camera implementation.
#include "recording.hpp"
#include <chrono>
#include <cstdio>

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
    Recording stream(argv[2],argv[3]);
    const std::size_t n = stream.count;
    Model model(argv[1],n);

    auto start = Clock::now();
    auto output = model.forward(stream.frame(0),2);
    std::printf("Initial pair %.1f ms\n",elapsed(start));
    start = Clock::now();
    for (unsigned i=2; i<n; ++i)
        output = model.forward(stream.frame(i));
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
