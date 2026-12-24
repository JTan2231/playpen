#include "../demo/network.hpp"
#include <cassert>
#include <cstdio>

using namespace demo;

static robots::Streams onboard() {
    robots::Streams sensors;
    sensors.add(imu,1,[](const robots::SensorInput&) {
        return robots::ImuReading{{0,0,9.81},{}};
    });
    sensors.add(camera,framePeriod,[](const robots::SensorInput&) { return robots::RgbFrame{}; });
    return sensors;
}

static void routing(WifiSettings wifi, bool getsCamera, bool getsImu) {
    Room room;
    room.wifi = wifi;
    RoomNetwork network(room);
    auto sensors = onboard();
    sim::World empty;
    for (int tick = 0; tick <= 2*framePeriod; ++tick) {
        // Miss one exposure and its IMU sample. Both old readings are
        // still available to the pilot but must not be sent again.
        if (tick != framePeriod) sensors.sample({empty,0,tick,1.0/tickRate});
        network.step(tick,sensors);
        network.step(tick,sensors); // Revisiting a tick cannot republish it.
    }
    assert(sensors.latest(camera).tick == 2*framePeriod);
    assert(sensors.latest(imu).tick == 2*framePeriod);
    network.finish();
    assert(network.stats().camera == (getsCamera ? 2 : 0));
    assert(network.stats().imu == (getsImu ? 2*framePeriod : 0));
    assert(network.stats().dropped == 0);
    assert(network.host().frames() == (getsCamera && getsImu ? 2 : 0));
}

static void slowLink() {
    Room room;
    room.wifi.mbps = 60;
    RoomNetwork network(room);
    auto sensors = onboard();
    sim::World empty;
    for (int tick = 0; tick <= 4*framePeriod; ++tick) {
        sensors.sample({empty,0,tick,1.0/tickRate});
        network.step(tick,sensors);
        // A 640x480 RGB frame needs almost two frame periods at 60 Mbps.
        if (tick == framePeriod) {
            assert(network.stats().camera == 0);
            assert(network.host().frames() == 0);
        }
    }
    assert(network.stats().camera == 2 && network.stats().dropped == 2);
    assert(network.host().frames() == 2);
    for (int i = 0; i < 2; ++i) {
        network.finish(); // Draining a second time cannot replay the tail.
        assert(network.stats().camera == 3 && network.stats().dropped == 2);
        assert(network.stats().imu == 4*framePeriod+1);
        assert(network.host().frames() == 3);
    }
}

int main() {
    routing({7,7},true,true);
    routing({7,8},false,false);
    routing({0,0},false,false);
    routing({7,7,true,false},true,false);
    routing({7,7,false,true},false,true);
    routing({7,7,false,false},false,false);
    slowLink();
    std::puts("Wi-Fi stream and scan node tests passed");
}
