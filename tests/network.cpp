#include "../robots/network.hpp"
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <vector>

using namespace robots;

static const FlightPlan hover{localStart, {0x08dfcd,{},0.69}, [](double) {
    return Target{{0,0,roomHeight},{},{},0,0};
}};

static Streams onboard() {
    Streams sensors;
    sensors.add(imu,1,[](const SensorInput& in) {
        // A yaw disturbance between camera exposures requires a motor update.
        return ImuReading{{0,0,9.81},{0,0,in.tick == 1 ? 0.1 : 0}};
    });
    sensors.add(camera,framePeriod,[](const SensorInput&) { return RgbFrame{}; });
    return sensors;
}

static void routing(WifiSettings wifi, bool getsCamera, bool getsImu) {
    RoomNetwork network(wifi,SensorConfig{quadCameraMount(45)},hover);
    auto sensors = onboard();
    sim::World empty;
    for (int tick = 0; tick <= 2*framePeriod; ++tick) {
        // Miss one exposure and its IMU sample. Neither stale sensor
        // samples nor the previous motor command should be reused.
        if (tick != framePeriod) sensors.sample({empty,0,tick,1.0/tickRate});
        network.step(tick,sensors);
        network.step(tick,sensors); // Revisiting a tick cannot republish it.
        assert(network.command().has_value() == (getsCamera && getsImu && tick != framePeriod));
        if (network.command()) assert(network.command()->tick == tick);
    }
    assert(sensors.latest(camera).tick == 2*framePeriod);
    assert(sensors.latest(imu).tick == 2*framePeriod);
    assert(network.stats().camera == (getsCamera ? 2 : 0));
    assert(network.stats().imu == (getsImu ? 2*framePeriod : 0));
    assert(network.host().frames() == (getsCamera && getsImu ? 2 : 0));
    assert(network.host().discovery().total() == 0 && network.host().score() == 0);
    assert(network.stats().commands == (getsCamera && getsImu ? 2*framePeriod : 0));
}

static void transfer() {
    // Larger than a camera frame and typical TCP send/receive buffers.
    net::WifiLink link;
    std::vector<std::uint8_t> payload(8*1024*1024+37), received(payload.size());
    for (std::size_t i = 0; i < payload.size(); ++i)
        payload[i] = std::uint8_t(i*31 + i/257);
    link.upload(payload.data(),received.data(),payload.size());
    assert(received == payload);

    std::reverse(received.begin(),received.end());
    std::fill(payload.begin(),payload.end(),0);
    link.reply(received.data(),payload.data(),received.size());
    assert(received == payload);
}

static void roundTrip() {
    RoomNetwork baseline({},quadCameraMount(45));
    RoomNetwork guided({},SensorConfig{quadCameraMount(45)},hover);
    auto sensors = onboard();
    sim::World empty;
    for (int tick = 0; tick <= 2*framePeriod; ++tick) {
        sensors.sample({empty,0,tick,1.0/tickRate});
        baseline.step(tick,sensors);
        guided.step(tick,sensors);
        assert(!baseline.command() && baseline.stats().commands == 0);
        const int frames = tick/framePeriod + 1;
        for (auto network : {&baseline,&guided}) {
            assert(network->stats().imu == tick+1);
            assert(network->stats().camera == frames);
            assert(network->host().frames() == frames);
        }
        assert(guided.stats().commands == tick+1);
        assert(guided.command() && guided.command()->tick == tick);
        const auto& speed = guided.command()->value;
        for (double rotor : speed) assert(rotor > 0 && rotor <= Quadcopter::maxSpeed);
        assert(speed[0] == speed[3] && speed[1] == speed[2]);
        if (tick == 0) assert(speed[0] == speed[1]);
        if (tick == 1) assert(speed[0] > speed[1]); // Oppose positive yaw.
    }
}

static void pairing() {
    ScanNode host(SensorConfig{quadCameraMount(45)},hover);
    QuadPacket packet{Sample<ImuReading>{0, {{0,0,9.81},{}}},
                      Sample<RgbFrame>{framePeriod, {}}};
    assert(!host.receive(packet)); // Mismatched timestamps.
    packet.image->tick = 0;
    auto first = host.receive(packet);
    assert(first && first->tick == 0);
    assert(!host.receive(packet)); // Duplicate IMU samples cannot issue another command.
    packet.image.reset();
    packet.motion->tick = 1;
    auto next = host.receive(packet);
    assert(next && next->tick == 1 && next->value == first->value);
    assert(!host.receive(packet));
    // Even extreme demands arrive at the quad as attainable rotor speeds.
    packet.motion->tick = 2;
    packet.motion->value.angularRate.z = 10;
    auto saturated = host.receive(packet);
    assert(saturated && saturated->value[0] == Quadcopter::maxSpeed && saturated->value[1] == 0);
    assert(host.frames() == 1);
}

static void panorama() {
    auto plan = hover;
    plan.opening = SurveyStart::panorama;
    plan.surfaces.floor = {0x808080};
    for (bool visible : {false,true}) {
        ScanNode host(SensorConfig{quadCameraMount(52)},plan);
        auto capture = [&](int tick, double acceleration = 0) {
            QuadPacket packet{Sample<ImuReading>{tick,{{0,0,9.81+acceleration},{}}},
                              Sample<RgbFrame>{tick,{}}};
            // Only the final frame can reveal a way forward.
            if (visible && tick == orbitEnd) {
                auto& pixels = packet.image->value.pixels;
                std::fill(pixels.begin(),pixels.end(),0x80);
            }
            assert(host.receive(packet));
        };
        // Two one-second IMU intervals bring the estimate to a hover.
        const double rise = roomHeight-localStart.z;
        capture(0);
        capture(tickRate,rise);
        capture(2*tickRate,-rise);
        capture(orbitEnd-framePeriod);
        capture(orbitEnd);
        const auto& route = host.route();
        assert(host.progress().history().empty());
        assert(route.blocked == !visible);
        if (visible) assert(route.to.position.x > 0 && route.passes == 2);
        else assert(route.descentTick() == orbitEnd && route.passes == 1);
    }
}

static void searchDecisions() {
    // Synthetic keyframes span all four quarters of the survey.
    auto pass = [](SurveySearch& search, int index, int views, int gain) {
        const int start = index*passTicks + orbitStart;
        for (int i = 0; i < views; ++i) {
            const int tick = start + i*(decisionTick-orbitStart)/views;
            search.observe(tick,gain);
            search.update(tick);
            assert(search.reason() == SurveySearch::Stop::none);
        }
        search.update(index*passTicks + decisionTick);
        return search.reason();
    };
    SurveySearch search;
    search.observe(orbitStart-1,100000); // Takeoff cannot inflate the reference.
    assert(pass(search,0,48,100) == SurveySearch::Stop::none);
    assert(search.relativeGain() == 1);
    for (int t = decisionTick; t <= orbitEnd+2; ++t) search.update(t);
    assert(search.history().size() == 1);
    // Fewer usable frames alone don't lower the rate. This pass is
    // still productive despite having less than 5% of the raw samples.
    assert(pass(search,1,12,10) == SurveySearch::Stop::none);
    assert(search.relativeGain() == 0.1);
    assert(pass(search,2,24,5) == SurveySearch::Stop::diminishing);
    search.update(orbitEnd+2*passTicks);
    assert(search.history().size() == 3);

    SurveySearch flat;
    assert(pass(flat,0,24,1) == SurveySearch::Stop::none);
    assert(pass(flat,1,24,0) == SurveySearch::Stop::diminishing);

    SurveySearch early(0.15);
    assert(pass(early,0,24,100) == SurveySearch::Stop::none);
    assert(pass(early,1,24,10) == SurveySearch::Stop::diminishing);

    SurveySearch blank;
    assert(pass(blank,0,24,0) == SurveySearch::Stop::insufficient);
    assert(blank.relativeGain() < 0);

    SurveySearch missing;
    assert(pass(missing,0,24,1) == SurveySearch::Stop::none);
    for (int i = 0; i < 30; ++i) missing.observe(orbitEnd+i*framePeriod,0);
    missing.update(decisionTick+passTicks);
    assert(missing.reason() == SurveySearch::Stop::insufficient && missing.relativeGain() < 0);

    // A small but steady gain stays productive for as long as it exceeds
    // the cutoff. The reference is still the original baseline.
    SurveySearch steady;
    assert(pass(steady,0,24,100) == SurveySearch::Stop::none);
    for (int i = 1; i <= 64; ++i)
        assert(pass(steady,i,24,6) == SurveySearch::Stop::none);
    assert(steady.reason() == SurveySearch::Stop::none && steady.history().size() == 65);
    assert(pass(steady,65,24,5) == SurveySearch::Stop::diminishing);
    assert(steady.reason() == SurveySearch::Stop::diminishing && steady.relativeGain() == 0.05);

    SurveySearch zero(0);
    assert(pass(zero,0,24,100) == SurveySearch::Stop::none);
    assert(pass(zero,1,24,1) == SurveySearch::Stop::none);
    assert(pass(zero,2,24,0) == SurveySearch::Stop::diminishing);
}

constexpr Viewpoint left{{1.5,1,2.5}}, right{{1.5,-1,2.5}};

static void hostRoute() {
    SurveyRoute route;
    route.nextLeg(orbitEnd-1,left,{},framePeriod);
    assert(route.passes == 1 && route.descentTick() == orbitEnd);
    SurveyRoute landing = route;
    landing.nextLeg(orbitEnd,{}, {},framePeriod);
    landing.nextLeg(orbitEnd+1,left,{},framePeriod);
    assert(landing.passes == 1 && !landing.legDue(orbitEnd+1));

    route.nextLeg(orbitEnd,left,{},framePeriod);
    assert(route.passes == 2 && length(route.to.position-left.position) == 0);
    // The planned destination cannot change halfway through a leg.
    const int middle = orbitEnd + legTicks/2, next = orbitEnd + legTicks;
    route.nextLeg(middle,right,{},framePeriod);
    const auto aim = route.target(middle,hover);
    assert(aim && length(aim->position - (left.position+Viewpoint{}.position)*0.5) < 1e-9);
    route.nextLeg(next,right,{},framePeriod);
    assert(length(route.from.position-left.position) == 0 && length(route.to.position-right.position) == 0);
    assert(route.passes == 2 && route.returnStart < 0);

    const int end = next + legTicks;
    route.nextLeg(end,{}, {},framePeriod);
    route.nextLeg(end+1,left,{},framePeriod);
    assert(route.returnStart == end && route.descentTick() == end+returnTicks);
    const auto returning = route.target(end+returnTicks/2,hover);
    assert(returning && length(returning->position - (right.position+Viewpoint{}.position)*0.5) < 1e-9);
}

static void asynchronousSensors() {
    SensorConfig config{quadLens};
    config.imuPeriod = 5;
    config.cameraPeriod = 17;
    RoomNetwork network({},config,hover);
    Streams samples;
    samples.add(imu,config.imuPeriod,[](const SensorInput&) { return ImuReading{{0,0,9.81},{}}; });
    samples.add(camera,config.cameraPeriod,[](const SensorInput&) { return RgbFrame{}; });
    sim::World empty;
    for (int tick = 0; tick <= 85; ++tick) {
        // A command spans exactly one IMU interval, even across an exposure.
        if (tick != 20) samples.sample({empty,0,tick,1.0/tickRate});
        network.step(tick,samples);
        const int reading = tick-tick%config.imuPeriod;
        assert(network.command().has_value() == (reading != 20));
        if (network.command()) assert(network.command()->tick == reading);
    }
    assert(network.stats().commands == 17 && network.host().frames() == 2);

    SurveyRoute route;
    auto observe = [&](int tick, std::optional<Viewpoint> goal) {
        assert(tick % config.imuPeriod == 0);
        route.nextLeg(tick,goal,{},config.cameraPeriod);
    };
    observe(orbitEnd,left);
    const int next = orbitEnd+legTicks;
    observe(next-2,right);
    assert(length(route.to.position-left.position) == 0);
    observe(next+3,right);
    assert(length(route.to.position-right.position) == 0);
    observe(next+8,left);
    assert(length(route.to.position-right.position) == 0);
    observe(next+legTicks+1,{});
    assert(route.returnStart == next+legTicks+1);
    assert(route.descentTick() >= route.returnStart+returnTicks);
    assert(route.descentTick()%config.cameraPeriod == 0);
}

static void routeLimits() {
    SurveyRoute route;
    route.nextLeg(orbitEnd,Viewpoint{{-10,-10,-10},2},{},framePeriod);
    assert(length(route.to.position-surveyMin) == 0 && route.to.yaw == maxTurn);
    for (int i = 1; i <= 4; ++i) {
        const int tick = orbitEnd + i*legTicks;
        route.nextLeg(tick,Viewpoint{{10,10,10},-2},{},framePeriod);
        assert(length(route.to.position-route.from.position) <= maxStep + 1e-9);
        assert(std::abs(route.to.yaw-route.from.yaw) <= maxTurn + 1e-9);
    }
    assert(length(route.to.position-surveyMax) == 0);

    // The host can schedule as many productive passes as needed.
    SurveyRoute ongoing;
    constexpr int finish = orbitEnd + 64*passTicks;
    for (int tick = orbitEnd; tick < finish; tick += legTicks) {
        const int elapsed = tick-orbitEnd;
        const auto target = (elapsed/legTicks)%2 ? right : left;
        ongoing.nextLeg(tick,target,{},framePeriod);
        assert(ongoing.passes == 2 + elapsed/passTicks && ongoing.returnStart < 0);
        assert(length(ongoing.to.position-target.position) == 0);
    }
    ongoing.nextLeg(finish,{}, {},framePeriod);
    assert(ongoing.returnStart == finish && ongoing.descentTick() == finish + returnTicks);
}

int main() {
    routing({7,7},true,true);
    routing({7,8},false,false);
    routing({0,0},false,false);
    routing({7,7,true,false},true,false);
    routing({7,7,false,true},false,true);
    routing({7,7,false,false},false,false);
    pairing();
    panorama();
    transfer();
    roundTrip();
    searchDecisions();
    hostRoute();
    asynchronousSensors();
    routeLimits();
    std::puts("Wi-Fi stream and scan node tests passed");
}
