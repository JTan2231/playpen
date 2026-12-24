#include "../robots/network.hpp"
#include "../demo/viewer.hpp"
#include "../demo/raster.hpp"
#include <cassert>
#include <cstdio>

using namespace demo;
using namespace robots;

// No simulated bodies or obstacles. Move the camera sideways 20 cm per
// exposure and supply a patch of known disparity in the RGB stream.
static void stereo(int shift, double depth) {
    sim::World empty;
    robots::Streams sensors;
    sensors.add(imu,1,[shift](const robots::SensorInput& in) {
        const double acceleration = in.tick == 1 ? std::copysign(3,shift)/in.dt : 0;
        return robots::ImuReading{{0,acceleration,9.81},{}};
    });
    sensors.add(camera,framePeriod,[shift](const robots::SensorInput& in) {
        robots::RgbFrame image;
        const int left = (shift > 0 ? 100 : image.width-100-96) + shift*(in.tick/framePeriod);
        for (int y = 200; y < 280; ++y)
            for (int x = left; x < left+96; ++x)
                image.pixels[3*(y*image.width+x)] = 255;
        return image;
    });

    RoomScan scan(quadCameraMount(0));
    RoomNetwork network({},{quadCameraMount(0),true});
    int firstScore = 0, firstTick = -1;
    bool delivered = false;
    for (int tick = 0; tick <= 8*framePeriod; ++tick) {
        sensors.sample({empty,0,tick,1.0/tickRate});
        scan.read(sensors.latest(imu), &sensors.latest(camera));
        const auto total = scan.discovery().total();
        scan.read(sensors.latest(imu), &sensors.latest(camera));
        assert(scan.discovery().total() == total);
        assert(scan.frames() == 1 + tick/framePeriod);
        if (tick == 0) assert(scan.splats().empty());
        if (firstTick < 0 && total) {
            firstTick = tick;
            firstScore = scan.viewScore();
            // A proposed move should keep the newly triangulated patch in view.
            const auto target = scan.nextView();
            const auto body = sim::Quat::axisAngle({0,0,1},target.yaw);
            assert(scan.discovery().score(target.position + body.rotate(quadLens.offset),body) > 0);
        }

        // The host should score the same surfaces as the direct scan
        // without access to a scene. Baseline replies are neutral.
        network.step(tick,sensors);
        const auto& hint = network.feedback();
        if (!delivered && hint && hint->tick == firstTick) {
            assert(network.stats().discovery == firstScore);
            assert(hint->target.yaw == 0 && length(hint->target.position-Viewpoint{}.position) == 0);
            delivered = true;
        }
    }
    network.finish();
    assert(delivered && firstScore > scan.viewScore());
    assert(network.host().discovery().total() == scan.discovery().total());
    assert(network.stats().discovery == scan.viewScore());
    const auto model = scan.splats();
    int red = 0;
    for (const auto& g : model) {
        if (g.color != 0xff0000) continue;
        ++red;
        assert(std::abs(g.center.x - depth) < 0.04);
        assert(g.normal.x == -1 && g.sigma > 0 && g.opacity > 0 && g.opacity <= 1);
    }
    assert(red > 100);
}

static void viewer() {
    SplatViewer view({{{0,0,0},{0,0,1},0.05,0xff0000,1},
                      {{0.4,0.3,0.2},{0,0,1},0.06,0x00ff00,1}});
    const auto* pixels = view.frame();
    const std::vector<Color> initial(pixels,pixels+width*height);
    assert(!view.update({}));
    for (ViewInput input : {ViewInput{60,20}, ViewInput{0,0,50,0}, ViewInput{0,0,0,0,2}}) {
        assert(view.update(input));
        assert(!std::equal(initial.begin()+width*56,initial.end()-width*56,view.frame()+width*56));
        ViewInput reset;
        reset.reset = true;
        assert(view.update(reset));
        assert(std::equal(initial.begin(),initial.end(),view.frame()));
    }
}

int main() {
    stereo(32,2.0);
    stereo(16,4.0);
    stereo(-16,4.0);
    viewer();
    std::puts("RGB reconstruction and Gaussian viewer tests passed");
}
