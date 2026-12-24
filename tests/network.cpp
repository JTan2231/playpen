#include "../robots/network.hpp"
#include <cassert>
#include <cstdio>

using namespace robots;

static Streams onboard() {
    Streams sensors;
    sensors.add(imu,1,[](const SensorInput&) {
        return ImuReading{{0,0,9.81},{}};
    });
    sensors.add(camera,framePeriod,[](const SensorInput&) { return RgbFrame{}; });
    return sensors;
}

static void routing(WifiSettings wifi, bool getsCamera, bool getsImu) {
    RoomNetwork network(wifi,{quadCameraMount(45),true});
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
        const auto& hint = *network.feedback();
        assert(hint.tick == 2*framePeriod && hint.action == ScanAction::survey);
        assert(length(hint.target.position-Viewpoint{}.position) == 0 && hint.target.yaw == 0);
    }
}

static void roundTrip(int mbps, int uploadTicks) {
    WifiSettings wifi;
    wifi.mbps = mbps;
    RoomNetwork baseline(wifi,{quadCameraMount(45)});
    RoomNetwork guided(wifi,{quadCameraMount(45),true});
    auto sensors = onboard();
    sim::World empty;
    // Guidance adds a reply one tick later. The upload is identical.
    const int reply = uploadTicks+1;
    for (int tick = 0; tick <= framePeriod+reply; ++tick) {
        sensors.sample({empty,0,tick,1.0/tickRate});
        baseline.step(tick,sensors);
        guided.step(tick,sensors);
        assert(!baseline.feedback() && baseline.stats().feedback == 0);
        assert(guided.host().frames() == baseline.host().frames());
        assert(guided.stats().imu == baseline.stats().imu);
        assert(guided.host().frames() == (tick >= uploadTicks) + (tick >= framePeriod+uploadTicks));
        if (tick < reply) {
            assert(!guided.feedback() && guided.stats().feedback == 0);
        } else {
            const bool second = tick >= framePeriod+reply;
            assert(guided.stats().feedback == (second ? 2 : 1));
            assert(guided.feedback() && guided.feedback()->tick == (second ? framePeriod : 0));
        }
    }
}

static void pairing() {
    ScanNode host({quadCameraMount(45),true});
    QuadPacket packet{Sample<ImuReading>{0, {{0,0,9.81},{}}},
                      Sample<RgbFrame>{framePeriod, {}}};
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
    RoomNetwork network(wifi,{quadCameraMount(45),true});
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

static void searchDecisions() {
    // Synthetic keyframes span all four quarters of the survey.
    auto pass = [](SurveySearch& search, int index, int views, int gain) {
        const int start = index*passTicks + orbitStart;
        for (int i = 0; i < views; ++i) {
            const int tick = start + i*(decisionTick-orbitStart)/views;
            search.observe(tick,gain);
            assert(search.command(tick) == ScanAction::survey);
        }
        return search.command(index*passTicks + decisionTick);
    };
    SurveySearch search;
    search.observe(orbitStart-1,100000); // Takeoff cannot inflate the reference.
    assert(pass(search,0,48,100) == ScanAction::extend);
    assert(search.relativeGain() == 1);
    for (int t = decisionTick; t < orbitEnd; t += framePeriod)
        assert(search.command(t) == ScanAction::extend);
    assert(search.history().size() == 1);
    // Fewer usable frames alone don't lower the rate. This pass is
    // still productive despite having less than 5% of the raw samples.
    assert(pass(search,1,12,10) == ScanAction::extend);
    assert(search.relativeGain() == 0.1);
    assert(pass(search,2,24,5) == ScanAction::land);
    assert(search.reason() == SurveySearch::Stop::diminishing);
    assert(search.command(orbitEnd+2*passTicks) == ScanAction::land);

    SurveySearch flat;
    assert(pass(flat,0,24,1) == ScanAction::extend);
    assert(pass(flat,1,24,0) == ScanAction::land);
    assert(flat.reason() == SurveySearch::Stop::diminishing);

    SurveySearch early(0.15);
    assert(pass(early,0,24,100) == ScanAction::extend);
    assert(pass(early,1,24,10) == ScanAction::land);
    assert(early.reason() == SurveySearch::Stop::diminishing);

    SurveySearch blank;
    assert(pass(blank,0,24,0) == ScanAction::land);
    assert(blank.reason() == SurveySearch::Stop::insufficient && blank.relativeGain() < 0);

    SurveySearch missing;
    assert(pass(missing,0,24,1) == ScanAction::extend);
    for (int i = 0; i < 30; ++i) missing.observe(orbitEnd+i*framePeriod,0);
    assert(missing.command(decisionTick+passTicks) == ScanAction::land);
    assert(missing.reason() == SurveySearch::Stop::insufficient && missing.relativeGain() < 0);

    // A small but steady gain stays productive for as long as it exceeds
    // the cutoff. The reference is still the original baseline.
    SurveySearch steady;
    assert(pass(steady,0,24,100) == ScanAction::extend);
    for (int i = 1; i <= 64; ++i)
        assert(pass(steady,i,24,6) == ScanAction::extend);
    assert(steady.reason() == SurveySearch::Stop::none && steady.history().size() == 65);
    assert(pass(steady,65,24,5) == ScanAction::land);
    assert(steady.reason() == SurveySearch::Stop::diminishing && steady.relativeGain() == 0.05);

    SurveySearch zero(0);
    assert(pass(zero,0,24,100) == ScanAction::extend);
    assert(pass(zero,1,24,1) == ScanAction::extend);
    assert(pass(zero,2,24,0) == ScanAction::land);
    assert(zero.reason() == SurveySearch::Stop::diminishing);
}

// A simple hover reference isolates pilot decisions from the demo routes.
static const FlightPlan hover{localStart, {0x08dfcd,{},0.69}, [](double) {
    return Target{{0,0,roomHeight},{},{},0,0};
}};

static Motors fly(Pilot& pilot, int tick, std::optional<ScanHint> hint = {}) {
    static const Sample<RgbFrame> image{0,{}};
    return pilot.fly({tick,{{0,0,9.81},{}}},image,SensorConfig{quadLens},hint);
}

constexpr Viewpoint left{{1.5,1,2.5}}, right{{1.5,-1,2.5}};

static void baseline() {
    Pilot nominal(hover,false), guided(hover,true);
    for (int tick : {2*tickRate, 8*tickRate, orbitEnd-1}) {
        auto action = tick < decisionTick ? ScanAction::survey : ScanAction::extend;
        assert(fly(nominal,tick) == fly(guided,tick,ScanHint{tick-1,{{1,1,3},1},action}));
        assert(guided.passes == 1);
    }
    fly(guided,orbitEnd,ScanHint{orbitEnd-1,{},ScanAction::land});
    assert(guided.landingCommand && guided.descentTick() == orbitEnd);

    auto extend = [](int tick) { return ScanHint{tick,left,ScanAction::extend}; };
    for (auto hint : {extend(orbitEnd-hintLifetime), extend(orbitEnd+1),
                      ScanHint{orbitEnd-1,left}, ScanHint{decisionTick,{},ScanAction::land}}) {
        Pilot pilot(hover,true);
        fly(pilot,orbitEnd,hint);
        assert(pilot.passes == 1 && !pilot.landingCommand);
    }
    Pilot fallback(hover,true);
    fly(fallback,orbitEnd);
    fly(fallback,orbitEnd,extend(orbitEnd-1)); // Same sample cannot reopen the decision.
    fly(fallback,orbitEnd+1,extend(orbitEnd));
    assert(fallback.passes == 1 && !fallback.landingCommand);
    Pilot course(hover,false);
    fly(course,orbitEnd,extend(orbitEnd-1));
    assert(course.passes == 1 && !course.landingCommand);
}

static void pilotFeedback() {
    Pilot pilot(hover,true), mirrored(hover,true);
    fly(pilot,orbitEnd,ScanHint{orbitEnd-hintLifetime+1,left,ScanAction::extend});
    fly(mirrored,orbitEnd,ScanHint{orbitEnd-1,right,ScanAction::extend});
    assert(pilot.passes == 2 && length(pilot.to.position-left.position) == 0);
    // Only the horizontal destination differs. A mid-leg hint cannot redirect the pilot.
    const int middle = orbitEnd + legTicks/2, next = orbitEnd + legTicks;
    Pilot committed = pilot;
    const auto motors = fly(pilot,middle,ScanHint{middle-1,right});
    assert(motors == fly(committed,middle) && motors != fly(mirrored,middle));
    fly(pilot,next,ScanHint{next-1,right});
    assert(length(pilot.from.position-left.position) == 0 && length(pilot.to.position-right.position) == 0);
    assert(pilot.passes == 2 && pilot.returnStart < 0);

    const int lost = next + legTicks;
    auto checkLoss = [&](std::optional<ScanHint> hint) {
        Pilot offline = pilot;
        fly(offline,lost,hint);
        assert(!offline.landingCommand && offline.returnStart == lost);
        assert(length(offline.from.position-right.position) == 0);
        assert(length(offline.to.position-Viewpoint{}.position) == 0);
        fly(offline,lost+legTicks,ScanHint{lost+legTicks-1,left});
        assert(offline.returnStart == lost && offline.descentTick() == lost+returnTicks);
        assert(length(offline.to.position-Viewpoint{}.position) == 0);
    };
    checkLoss({});
    checkLoss(ScanHint{lost-hintLifetime,left});
    checkLoss(ScanHint{lost+1,left});

    const int end = orbitEnd + passTicks;
    fly(pilot,end,ScanHint{end-1,{},ScanAction::land});
    fly(pilot,end+1,ScanHint{end,left,ScanAction::extend});
    assert(pilot.passes == 2 && pilot.landingCommand && pilot.returnStart == end);
}

static void asynchronousSensors() {
    Pilot pilot(hover,true);
    SensorConfig sensors{quadLens};
    sensors.imuPeriod = 5;
    sensors.cameraPeriod = 17;
    const Sample<RgbFrame> image{0,{}};
    auto observe = [&](int tick, const ScanHint& hint) {
        assert(tick % sensors.imuPeriod == 0);
        pilot.fly({tick,{{0,0,9.81},{}}},image,sensors,hint);
    };

    observe(orbitEnd,{orbitEnd-1,left,ScanAction::extend});
    const int next = orbitEnd+legTicks;
    observe(next-2,{next-3,right});
    assert(length(pilot.to.position-left.position) == 0);
    observe(next+3,{next-3,right});
    assert(length(pilot.to.position-right.position) == 0);
    observe(next+8,{next+2,left});
    assert(length(pilot.to.position-right.position) == 0);
    observe(next+legTicks+1,{next+legTicks,{},ScanAction::land});
    assert(pilot.landingCommand && pilot.returnStart == next+legTicks+1);
    assert(pilot.descentTick() >= pilot.returnStart+returnTicks);
    assert(pilot.descentTick()%sensors.cameraPeriod == 0);
}

static void pilotLimits() {
    Pilot pilot(hover,true);
    fly(pilot,orbitEnd,ScanHint{orbitEnd-1,{{-10,-10,-10},2},ScanAction::extend});
    assert(length(pilot.to.position-surveyMin) == 0 && pilot.to.yaw == maxTurn);
    for (int i = 1; i <= 4; ++i) {
        const int tick = orbitEnd + i*legTicks;
        fly(pilot,tick,ScanHint{tick-1,{{10,10,10},-2}});
        assert(length(pilot.to.position-pilot.from.position) <= maxStep + 1e-9);
        assert(std::abs(pilot.to.yaw-pilot.from.yaw) <= maxTurn + 1e-9);
    }
    assert(length(pilot.to.position-surveyMax) == 0);

    // The pilot accepts fresh extensions until the host orders a return.
    Pilot ongoing(hover,true);
    constexpr int finish = orbitEnd + 64*passTicks;
    for (int tick = orbitEnd; tick < finish; tick += legTicks) {
        const int elapsed = tick-orbitEnd;
        const auto action = elapsed%passTicks ? ScanAction::survey : ScanAction::extend;
        const auto target = (elapsed/legTicks)%2 ? right : left;
        fly(ongoing,tick,ScanHint{tick-1,target,action});
        assert(ongoing.passes == 2 + elapsed/passTicks && ongoing.returnStart < 0);
        assert(length(ongoing.to.position-target.position) == 0);
    }
    fly(ongoing,finish,ScanHint{finish-1,{},ScanAction::land});
    assert(ongoing.landingCommand && ongoing.returnStart == finish);
    assert(ongoing.descentTick() == finish + returnTicks);
}

int main() {
    routing({7,7},true,true);
    routing({7,8},false,false);
    routing({0,0},false,false);
    routing({7,7,true,false},true,false);
    routing({7,7,false,true},false,true);
    routing({7,7,false,false},false,false);
    pairing();
    roundTrip(150,12);
    // At 177 Mbps the 921,648-byte RGB + IMU packet fits in 10 ticks
    // with just 227 bytes to spare. An extra kilobyte would delay the reply.
    roundTrip(177,10);
    slowLink();
    searchDecisions();
    baseline();
    pilotFeedback();
    asynchronousSensors();
    pilotLimits();
    std::puts("Wi-Fi stream and scan node tests passed");
}
