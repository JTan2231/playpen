#pragma once

#include "../environments/maps.hpp"
#include "../graphics/raster.hpp"
#include "../simulation/scene.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <optional>
#include <string>

namespace demo {

using graphics::Color;
using graphics::text;
using graphics::width;
using simulation::Scene;

struct Panel { int x, y, w, h; };
constexpr Panel overview{28,92,672,441}, inset{738,92,256,168};

inline Color gridColor(robots::Navigation::Occupancy status) {
    using Cell = robots::Navigation::Occupancy;
    switch (status) {
        case Cell::blocked: return 0xff9069;
        case Cell::margin: return 0x506581;
        case Cell::clear: return 0x218c7e;
        case Cell::flown: return 0x58b8d5;
        default: return 0x1a2a3d;
    }
}

// Sample the center of each preview pixel from the latest on-board frame.
inline void preview(Color* image, const robots::RgbFrame& view, int x, int y, int w, int h) {
    for (int j = 0; j < h; ++j) {
        const int v = (2*j+1)*view.height/(2*h);
        for (int i = 0; i < w; ++i)
            image[(y+j)*width + x+i] = view.pixel((2*i+1)*view.width/(2*w),v);
    }
}

inline std::string noiseLevels(const robots::SensorNoise& noise, unsigned actuator = 0) {
    std::string levels;
    auto add = [&](const char* label, unsigned level) {
        if (!level) return;
        if (!levels.empty()) levels += "  ";
        levels += label + std::to_string(level);
    };
    add("IMU ",noise.imu);
    add("CAMERA ",noise.camera);
    add("ACTUATOR ",actuator);
    return levels;
}

// The guided flight can end after any leg, so show progress within the current phase.
struct SurveyPhase {
    char label[24];
    double progress;
};

inline SurveyPhase surveyPhase(const Scene& scene) {
    using namespace robots;
    if (!scene.quad.battery.powered()) return {"POWER LOSS",0};
    if (!scene.network.command()) return {"MOTORS OFF",0};
    if (scene.network.host().route().holding) return {"HOLD",1};
    if (scene.ticks < takeoffEnd) return {"TAKEOFF",double(scene.ticks)/takeoffEnd};
    constexpr int descent = Scene::descentTicks;
    const int remaining = scene.endTick() - scene.ticks;
    if (remaining <= descent) return {"LANDING",1 - double(remaining)/descent};
    if (scene.returning()) return {"RETURN",1 - double(remaining-descent)/scene.returnDuration()};
    const auto& route = scene.network.host().route();
    SurveyPhase phase{"",1 - double(remaining-descent)/route.legDuration()};
    std::snprintf(phase.label,sizeof phase.label,"SEARCH %d",route.legs);
    return phase;
}

// Leave room for takeoff spikes while keeping idle loads visible with the motors off.
inline int powerScale(const Scene& scene) {
    double peak = 0;
    for (double watts : scene.recentWatts) peak = std::max(peak,watts);
    return std::max(10,10 * int(std::ceil(peak / 10)));
}

inline void telemetry(Color* image, const Scene& scene, bool expanded, std::size_t scanCount,
                      bool showGrid, bool showPoints, std::optional<std::size_t> selected) {
    using namespace robots;
    constexpr Color light = 0xe3edf8, muted = 0x8fa5bc, rule = 0x304053;
    constexpr Color aqua = 0x36edd9, amber = 0xff994a;
    auto rect = [&](int x, int y, int w, int h, Color c) {
        for (int j = y; j < y+h; ++j) std::fill_n(image+j*width+x,w,c);
    };
    char number[48];
    rect(28,28,6,14,amber);
    rect(38,20,6,22,light);
    rect(48,24,6,18,aqua);
    text(image,68,21,"PLAYPEN",light,3);
    rect(0,560,width,80,0x0e1722);
    rect(0,560,width,1,rule);
    const auto& battery = scene.quad.battery;
    const bool powered = battery.powered();
    const bool lowBattery = !powered || battery.charge() <= 0.2;
    const bool hotel = scene.settings.scenario == environments::Scenario::hotel;
    if (scene.parked()) {
        text(image,236,24,hotel ? "HOTEL LAYOUT" : "APARTMENT LAYOUT",light);
        std::snprintf(number,sizeof number,"BATTERY %.1f%%",100*battery.charge());
        text(image,506,24,number,lowBattery ? amber : light);
        text(image,738,24,"DRONE",muted);
        text(image,924,24,"LANDED",aqua);
        rect(28,62,966,1,rule);

        constexpr int x = inset.x, w = inset.w;
        const auto& items = scene.indoor.furniture;
        text(image,x,96,"FURNITURE",aqua);
        if (selected) {
            const auto& item = items[*selected];
            std::snprintf(number,sizeof number,"%zu / %zu",*selected+1,items.size());
            text(image,x+w-12*int(std::strlen(number)),96,number,muted);
            text(image,x,142,item.name.c_str(),amber,item.name.size() > 14 ? 2 : 3);
            std::snprintf(number,sizeof number,"X %.2f M   Y %.2f M",item.origin.x,item.origin.y);
            text(image,x,191,number,light);
            std::snprintf(number,sizeof number,"ROTATION  %d DEG",item.degrees);
            text(image,x,225,number,light);
        } else {
            std::snprintf(number,sizeof number,"%zu ITEMS",items.size());
            text(image,x,142,number,light,3);
            text(image,x,191,"NO SELECTION",muted);
        }
        rect(x,276,w,1,rule);
        auto hint = [&](int left, int top, const char* key, const char* label) {
            const int size = 12*int(std::strlen(key))+14;
            rect(left,top-7,size,28,rule);
            text(image,left+8,top,key,aqua);
            text(image,left+size+12,top,label,light);
        };
        hint(x,315,"TAB",selected ? "NEXT ITEM" : "SELECT ITEM");
        hint(x,371,"ARROWS","MOVE");
        hint(x,427,"R","ROTATE 1 DEG");
        hint(x,483,"ESC","DESELECT");
        hint(28,593,"L","LAUNCH");
        hint(202,593,"SHIFT+R","RESET DRONE");
        hint(514,593,"CTRL+SHIFT+R","RESET LAYOUT");
        hint(910,593,"Q","QUIT");
        return;
    }

    std::snprintf(number,sizeof number,"%d HZ",Scene::hz);
    text(image,748,25,number,muted);
    rect(840,21,1,21,rule);
    text(image,236,24,hotel ? "HOTEL SURVEY" : "APARTMENT SURVEY",light);
    text(image,452,25,scene.indoor.spaces[scene.currentSpace].name.c_str(),aqua);
    const auto noise = noiseLevels(scene.quad.sensors.config().noise,scene.quad.outputs.actuatorNoise());
    if (!noise.empty()) text(image,236,48,("NOISE  " + noise).c_str(),amber,1);
    const auto phase = surveyPhase(scene);
    text(image,604,25,phase.label,powered ? muted : amber);
    std::snprintf(number,sizeof number,"T %05.2f S",scene.time());
    text(image,864,25,number,light);
    rect(864,47,130,3,rule);
    rect(864,47,int(130*std::clamp(phase.progress,0.0,1.0)),3,aqua);

    if (selected) {
        const auto& item = scene.indoor.furniture[*selected];
        std::snprintf(number,sizeof number,"%.20s  %d DEG",item.name.c_str(),item.degrees);
        text(image,530,48,number,amber,1);
    }
    text(image,728,48,"SHIFT+R RESET DRONE",muted,1);

    const auto& wifi = scene.settings.wifi;
    const auto scan = expanded ? overview : inset, plan = expanded ? inset : overview;
    auto title = [&](Panel panel, const char* label, const char* detail) {
        text(image,panel.x,68,label,aqua);
        const int end = panel.x + inset.w;
        text(image,end-6*int(std::strlen(detail)),72,detail,muted,1);
    };
    if (showGrid) {
        title(plan,"OCCUPANCY","12.5 CM CELLS");
        int x = 292;
        auto key = [&](Navigation::Occupancy state, const char* label) {
            rect(x,71,8,9,gridColor(state));
            text(image,x+11,72,label,light,1);
            x += 15+6*int(std::strlen(label));
        };
        using Cell = Navigation::Occupancy;
        key(Cell::unknown,"UNSEEN");
        key(Cell::blocked,"BLOCK");
        key(Cell::margin,"MARGIN");
        key(Cell::clear,"CLEAR");
        key(Cell::flown,"FLOWN");
    } else {
        std::snprintf(number,sizeof number,"%zu/%zu VISITED",scene.spacesVisited(),scene.indoor.spaces.size());
        title(plan,"FLOOR PLAN",number);
        const auto halls = scene.indoor.hallCount(), rooms = scene.indoor.spaces.size()-halls;
        rect(334,71,9,9,environments::apartmentWood);
        std::snprintf(number,sizeof number,"%zu ROOM%s",rooms,rooms == 1 ? "" : "S");
        text(image,351,72,number,light,1);
        rect(426,71,9,9,environments::apartmentRunner);
        std::snprintf(number,sizeof number,"%zu HALL%s",halls,halls == 1 ? "" : "S");
        text(image,443,72,number,light,1);
    }
    std::snprintf(number,sizeof number,"%zu GAUSSIANS",scanCount);
    title(scan,showPoints ? "LIVE POINTS" : "LIVE SPLAT",number);
    auto shortcut = [&](int x, const char* key, const char* action) {
        rect(x,65,20,20,aqua);
        text(image,x+5,68,key,0x0e1722);
        text(image,x+26,72,action,light,1);
    };
    shortcut(536,"P",showPoints ? "SPLATS" : "POINTS");
    shortcut(604,"M",showGrid ? "PLAN" : "GRID");
    shortcut(660,"G","SWAP");

    rect(inset.x-2,inset.y-2,inset.w+4,2,rule);
    rect(inset.x-2,inset.y+inset.h,inset.w+4,2,rule);
    rect(inset.x-2,inset.y,2,inset.h,rule);
    rect(inset.x+inset.w,inset.y,2,inset.h,rule);
    if (!scanCount) {
        const bool offline = !wifi.connected();
        const bool missing = !wifi.publishCamera || !wifi.publishImu;
        const char* message = !powered ? "DRONE UNPOWERED" : offline ? "HOST WIFI OFFLINE"
                             : missing ? "NEEDS CAMERA AND IMU"
                             : "GATHERING VIEWS";
        const int left = scan.x+scan.w/2-6*int(std::strlen(message));
        text(image,left,scan.y+scan.h/2-7,message,!powered || offline || missing ? amber : muted);
    }

    constexpr int x = inset.x, y = 300, w = inset.w, h = 192;
    text(image,x,275,"QUAD CAM",aqua);
    const int n = std::snprintf(number,sizeof number,"%d HZ   %.1f DEG DOWN",
                                tickRate/scene.quad.sensors.config().cameraPeriod,scene.settings.cameraAngle);
    text(image,x+w-6*n,279,number,muted,1);
    rect(x-2,y-2,w+4,h+4,rule);
    if (powered) preview(image,scene.quad.sensors.latest(camera).value,x,y,w,h);
    else text(image,x+w/2-6*10,y+h/2-7,"CAMERA OFF",amber);

    const auto& network = scene.network.stats();
    text(image,x,508,"HOST WIFI",aqua);
    if (powered && wifi.connected()) text(image,x+148,508,"LOCAL TCP",muted);
    else text(image,x+172,508,"OFFLINE",amber);

    auto count = [&](int offset, const char* label, int value, bool published) {
        text(image,x+offset,539,label,muted,1);
        std::snprintf(number,sizeof number,"%d",value);
        text(image,x+offset+72,535,published ? number : "OFF",published ? light : amber);
    };
    count(0,"RGB FRAMES",network.camera,wifi.publishCamera);
    count(126,"IMU SAMPLES",network.imu,wifi.publishImu);
    std::snprintf(number,sizeof number,"DISCOVERY %d",network.discovery);
    text(image,28,541,number,aqua,1);
    const auto& search = scene.network.host().progress();
    std::snprintf(number,sizeof number,"CANDIDATES %d OPEN  %d NEW",search.available(),search.generated());
    text(image,144,541,number,aqua,1);
    if (network.lastGain >= 0)
        std::snprintf(number,sizeof number,"LAST GAIN %.2f%%  CUTOFF %.2f%%",
                      100*network.lastGain,100*scene.settings.minGain);
    else
        std::snprintf(number,sizeof number,"CANDIDATE GAIN CUTOFF %.2f%%",100*scene.settings.minGain);
    text(image,348,541,number,muted,1);
    std::snprintf(number,sizeof number,"%d RATE SETPOINTS",network.commands);
    text(image,564,541,number,aqua,1);

    rect(28,578,4,40,aqua);
    auto reading = [&](int x, const char* label, const char* format, double value) {
        text(image,x,576,label,muted,1);
        std::snprintf(number,sizeof number,format,value);
        text(image,x,592,number,light);
    };
    reading(46,"SPEED","%.2f M/S",sim::length(scene.drone().velocity));
    reading(166,"CENTER Z","%.2f M",scene.drone().position.z);
    reading(266,"TILT","%.1f DEG",scene.tiltDegrees());
    rect(388,578,4,40,lowBattery ? amber : aqua);
    reading(406,"BATTERY","%.1f%%",100*battery.charge());
    std::snprintf(number,sizeof number,"%.2f V  %.1f A",battery.voltage(),battery.current());
    text(image,406,616,number,muted,1);
    reading(508,"POWER",battery.watts() < 100 ? "%.1f W" : "%.0f W",battery.watts());
    std::snprintf(number,sizeof number,"USED %.3f WH",battery.usedWh());
    text(image,508,616,number,muted,1);

    // One column per interval, with the newest sample at the right edge.
    constexpr int right = 764, left = right - Scene::powerSamples, bottom = 623, plotHeight = 32;
    const int scale = powerScale(scene);
    std::snprintf(number,sizeof number,"LAST %d S",Scene::powerSeconds);
    text(image,left,576,number,muted,1);
    const int digits = std::snprintf(number,sizeof number,"0-%d W",scale);
    text(image,right-6*digits,576,number,muted,1);
    for (int offset : {0,plotHeight/2,plotHeight}) rect(left,bottom-offset,Scene::powerSamples,1,rule);
    int column = right - int(scene.recentWatts.size());
    int previous = -1;
    for (double watts : scene.recentWatts) {
        const int row = bottom - std::lround(plotHeight * watts / scale);
        rect(column,row,1,bottom-row,0x18454c);
        if (previous < 0) previous = row;
        rect(column,std::min(row,previous),1,1+std::abs(row-previous),aqua);
        previous = row;
        ++column;
    }
    if (previous >= 0) rect(right-2,previous-1,3,3,light);

    double rpm = 0;
    for (int i = 0; i < 4; ++i) {
        const double w = scene.quad.outputs.speed[i];
        rpm += 0.25*w*30/sim::pi;
        const int h = int(w*36/robots::Quadcopter::maxSpeed);
        rect(912+23*i,582,12,36,rule);
        rect(912+23*i,618-h,12,h,aqua);
    }
    reading(780,"ROTORS","%.0f RPM",rpm);
}

} // namespace demo
