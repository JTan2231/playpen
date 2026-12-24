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
    RoomNetwork network(wifi,45,true);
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
    assert(network.host().discovery().total() == 0 && network.host().score() == 0);
    assert(network.stats().feedback == network.host().frames());
    assert(network.feedback().has_value() == (getsCamera && getsImu));
    if (network.feedback()) {
        assert(network.feedback()->tick == 2*framePeriod);
        assert(network.feedback()->climb == 0 && network.feedback()->yaw == 0);
    }
}

static void roundTrip() {
    RoomNetwork baseline({},45,false);
    RoomNetwork guided({},45,true);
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
    WifiSettings wifi;
    wifi.mbps = 60;
    RoomNetwork network(wifi,45,true);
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
            return pilot.fly(sensors.latest(imu),sensors.latest(camera),hint);
        };
        const auto nominal = fly({});
        const auto fresh = fly(ScanHint{tick-1,1,sim::pi/3});
        assert((fresh != nominal) == (second == 8)); // No changes during takeoff or landing.
        assert(fresh == fly(ScanHint{tick-1,10,sim::pi}));
        assert(nominal == fly(ScanHint{tick+1,1,1}));
        assert(nominal == fly(ScanHint{tick-tickRate/2,1,1}));
    }
}

static void searchDecisions() {
    // Synthetic keyframes span all four quarters of the survey.
    auto pass = [](OrbitSearch& search, int orbit, int views, int gain) {
        const int start = orbit*orbitTicks + orbitStart;
        for (int i = 0; i < views; ++i) {
            const int tick = start + i*(decisionTick-orbitStart)/views;
            search.observe(tick,gain);
            assert(search.command(tick) == ScanAction::survey);
        }
        return search.command(orbit*orbitTicks + decisionTick);
    };
    OrbitSearch search;
    search.observe(orbitStart-1,100000); // Takeoff cannot inflate the reference.
    assert(pass(search,0,48,100) == ScanAction::repeat);
    assert(search.relativeGain() == 1);
    for (int t = decisionTick; t < orbitEnd; t += framePeriod)
        assert(search.command(t) == ScanAction::repeat);
    assert(search.history().size() == 1);
    // Fewer usable frames alone don't lower the rate. This pass is
    // still productive despite having less than 5% of the raw samples.
    assert(pass(search,1,12,10) == ScanAction::repeat);
    assert(search.relativeGain() == 0.1);
    assert(pass(search,2,24,5) == ScanAction::land);
    assert(search.reason() == OrbitSearch::Stop::diminishing);
    assert(search.command(orbitEnd+2*orbitTicks) == ScanAction::land);

    OrbitSearch flat;
    assert(pass(flat,0,24,1) == ScanAction::repeat);
    assert(pass(flat,1,24,0) == ScanAction::land);
    assert(flat.reason() == OrbitSearch::Stop::diminishing);

    OrbitSearch early(0.15);
    assert(pass(early,0,24,100) == ScanAction::repeat);
    assert(pass(early,1,24,10) == ScanAction::land);
    assert(early.reason() == OrbitSearch::Stop::diminishing);

    OrbitSearch blank;
    assert(pass(blank,0,24,0) == ScanAction::land);
    assert(blank.reason() == OrbitSearch::Stop::insufficient && blank.relativeGain() < 0);

    OrbitSearch missing;
    assert(pass(missing,0,24,1) == ScanAction::repeat);
    for (int i = 0; i < 30; ++i) missing.observe(orbitEnd+i*framePeriod,0);
    assert(missing.command(decisionTick+orbitTicks) == ScanAction::land);
    assert(missing.reason() == OrbitSearch::Stop::insufficient && missing.relativeGain() < 0);

    OrbitSearch capped;
    for (int i = 0; i < maxOrbits; ++i)
        assert(pass(capped,i,24,100) == (i+1 < maxOrbits ? ScanAction::repeat : ScanAction::land));
    assert(capped.reason() == OrbitSearch::Stop::limit);
}

static void orbitCommands() {
    const robots::Sample<robots::RgbFrame> image{0,{}};
    auto fly = [&](Pilot& pilot, int tick, std::optional<ScanHint> hint = {}) {
        return pilot.fly({tick,{{0,0,9.81},{}}},image,hint);
    };
    auto repeat = [](int tick) { return ScanHint{tick,0,0,ScanAction::repeat}; };
    for (auto hint : {repeat(orbitEnd-tickRate/2), repeat(orbitEnd+1),
                      ScanHint{orbitEnd-1,0,0}, ScanHint{decisionTick,0,0,ScanAction::land}}) {
        Pilot pilot(true);
        fly(pilot,orbitEnd,hint);
        assert(pilot.orbits == 1 && !pilot.landingCommand);
    }
    Pilot fallback(true);
    fly(fallback,orbitEnd);
    fly(fallback,orbitEnd,repeat(orbitEnd-1)); // Same sample cannot reopen the decision.
    fly(fallback,orbitEnd+1,repeat(orbitEnd));
    assert(fallback.orbits == 1 && !fallback.landingCommand);

    Pilot pilot(true);
    fly(pilot,orbitEnd-1,repeat(orbitEnd-2));
    assert(pilot.orbits == 1);
    fly(pilot,orbitEnd,repeat(orbitEnd-tickRate/2+1));
    assert(pilot.orbits == 2 && !pilot.landingCommand);
    // The new orbit has its own cruise window, with absolute sensor timestamps.
    const int cruise = orbitTicks + ticksAt(8000);
    Pilot nominal = pilot;
    const auto guided = fly(pilot,cruise,ScanHint{cruise-1,1,sim::pi/3});
    assert(guided != fly(nominal,cruise));
    const int end = orbitEnd + orbitTicks;
    fly(pilot,end,ScanHint{end-1,0,0,ScanAction::land});
    fly(pilot,end+1,repeat(end));
    assert(pilot.orbits == 2 && pilot.landingCommand);

    Pilot capped(true);
    for (int i = 0; i < maxOrbits; ++i) {
        const int tick = orbitEnd + i*orbitTicks;
        fly(capped,tick,repeat(tick-1));
        assert(capped.orbits == std::min(i+2,maxOrbits));
    }
    assert(!capped.landingCommand);
    Pilot course;
    fly(course,orbitEnd,repeat(orbitEnd-1));
    assert(course.orbits == 1 && !course.landingCommand);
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
    searchDecisions();
    orbitCommands();
    std::puts("Wi-Fi stream and scan node tests passed");
}
