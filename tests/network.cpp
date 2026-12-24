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
    room.guided = true;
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
    assert(network.stats().feedback == network.host().frames());
    assert(network.feedback().has_value() == (getsCamera && getsImu));
    if (network.feedback()) assert(network.feedback()->tick == 2*framePeriod);
}

static void roundTrip() {
    Room room;
    RoomNetwork baseline(room);
    room.guided = true;
    RoomNetwork guided(room);
    auto sensors = onboard();
    sim::World empty;
    // At 150 Mbps, RGB + IMU takes 11.8 ticks. A reply to the host's
    // first delivery at tick 12 cannot reach the quad until tick 13.
    for (int tick = 0; tick <= framePeriod+13; ++tick) {
        sensors.sample({empty,0,tick,1.0/tickRate});
        baseline.step(tick,sensors);
        guided.step(tick,sensors);
        assert(!baseline.feedback() && baseline.stats().feedback == 0);
        assert(guided.host().frames() == baseline.host().frames());
        assert(guided.host().frames() == (tick >= 12) + (tick >= framePeriod+12));
        if (tick < 13) {
            assert(!guided.feedback() && guided.stats().feedback == 0);
        } else {
            const bool second = tick >= framePeriod+13;
            assert(guided.stats().feedback == (second ? 2 : 1));
            assert(guided.feedback() && guided.feedback()->tick == (second ? framePeriod : 0));
        }
    }
}

static void pairing() {
    ScanNode host(45, true);
    QuadPacket packet{robots::Sample<robots::ImuReading>{0, {{0,0,9.81},{}}},
                      robots::Sample<robots::RgbFrame>{framePeriod, {}}};
    assert(!host.receive(packet)); // Mismatched timestamps.
    packet.image->tick = 0;
    auto first = host.receive(packet);
    assert(first && first->tick == 0);
    assert(!host.receive(packet)); // The scan rejects duplicate deliveries.
    assert(host.frames() == 1);
}

static void slowLink() {
    Room room;
    room.wifi.mbps = 60;
    room.guided = true;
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
    assert(network.stats().feedback == 2);
    assert(network.feedback() && network.feedback()->tick == 2*framePeriod);
    for (int i = 0; i < 2; ++i) {
        network.finish(); // Draining a second time cannot replay the tail.
        assert(network.stats().camera == 3 && network.stats().dropped == 2);
        assert(network.stats().imu == 4*framePeriod+1);
        assert(network.host().frames() == 3);
        assert(network.stats().feedback == 3);
        assert(network.feedback() && network.feedback()->tick == 4*framePeriod);
    }
}

static void pilotFeedback() {
    auto sensors = onboard();
    sim::World empty;
    for (int second : {2, 8, 20}) {
        const int tick = second*tickRate;
        sensors.sample({empty,0,tick,1.0/tickRate});
        auto fly = [&](std::optional<ScanHint> hint) {
            Pilot pilot(true);
            pilot.state.position.z = roomHeight;
            return pilot.fly(sensors,hint);
        };
        const auto nominal = fly({});
        const auto fresh = fly(ScanHint{tick-1,1,sim::pi/3});
        assert((fresh != nominal) == (second == 8)); // No changes during takeoff or landing.
        assert(fresh == fly(ScanHint{tick-1,10,sim::pi}));
        assert(nominal == fly(ScanHint{tick+1,1,1}));
        assert(nominal == fly(ScanHint{tick-tickRate/2,1,1}));
    }
}

int main() {
    routing({7,7},true,true);
    routing({7,8},false,false);
    routing({0,0},false,false);
    routing({7,7,true,false},true,false);
    routing({7,7,false,true},false,true);
    routing({7,7,false,false},false,false);
    pairing();
    roundTrip();
    slowLink();
    pilotFeedback();
    std::puts("Wi-Fi stream and scan node tests passed");
}
