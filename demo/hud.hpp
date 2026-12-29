#pragma once

#include "font.hpp"
#include "raster.hpp"
#include "scene.hpp"
#include "paint.hpp"
#include <cstdio>
#include <cstring>
#include <string>

namespace demo {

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

inline void text(Color* image, int x, int y, const char* str, Color ink, int size = 2) {
    for (; *str && x+5*size <= width; ++str, x += 6*size) {
        const auto* columns = glyph(*str);
        for (int j = 0; j < 7*size; ++j)
            for (int i = 0; i < 5*size; ++i)
                if (columns[i/size] & (1 << (j/size))) image[(y+j)*width + x+i] = ink;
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
    if (!scene.network || !scene.network->command()) return {"MOTORS OFF",0};
    if (scene.network->host().route().holding) return {"HOLD",1};
    if (scene.ticks < orbitStart) return {"TAKEOFF",double(scene.ticks)/orbitStart};
    constexpr int descent = Scene::duration*Scene::hz - orbitEnd;
    const int remaining = scene.endTick() - scene.ticks;
    if (remaining < descent) return {"LANDING",1 - double(remaining)/descent};
    if (scene.returning()) return {"RETURN",1 - double(remaining-descent)/scene.returnDuration()};
    const int pass = scene.passes()-1;
    SurveyPhase phase{"ORBIT",double(scene.ticks - orbitStart - pass*passTicks)/passTicks};
    if (!pass && scene.network->host().route().opening == SurveyStart::panorama)
        return {"360 SCAN",phase.progress};
    if (pass) std::snprintf(phase.label,sizeof phase.label,"SEARCH %d",pass);
    return phase;
}

inline void telemetry(Color* image, const Scene& scene, bool expanded, std::size_t scanCount,
                      bool showGrid, bool showPoints) {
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
    std::snprintf(number,sizeof number,"%d HZ",Scene::hz);
    text(image,748,25,number,muted);
    rect(840,21,1,21,rule);
    const auto& preset = scene.scenario;
    if (preset) {
        const char* title = preset->title;
        if (preset->room && preset->room->apartment && !preset->room->guided)
            title = "APARTMENT TOUR";
        else if (preset->room && preset->room->guided && !preset->room->apartment)
            title = "ROOM SURVEY";
        text(image,236,24,title,light);
        if (preset->hasFault()) {
            rect(604,26,11,11,0xb8cbff);
            text(image,623,25,"HEALTHY",0xb8cbff);
        }
        std::snprintf(number,sizeof number,"T %05.2f S",scene.time());
    } else {
        std::snprintf(number,sizeof number,"%04.1f / %d S",scene.time(),Scene::duration);
    }
    text(image,864,25,number,light);
    rect(864,47,130,3,rule);
    double progress = scene.time()/Scene::duration;
    if (preset && preset->room) {
        const auto& room = *preset->room;
        if (room.apartment) {
            text(image,452,25,scene.indoor.spaces[scene.currentSpace].name.c_str(),aqua);
        } else {
            std::snprintf(number,sizeof number,"SEED %u",scene.indoor.seed);
            text(image,room.guided ? 400 : 420,25,number,muted);
        }
        const auto noise = noiseLevels(scene.quad.sensors.config().noise,scene.quad.outputs.actuatorNoise());
        if (!noise.empty()) text(image,236,48,("NOISE  " + noise).c_str(),amber,1);
        if (room.guided) {
            const auto phase = surveyPhase(scene);
            text(image,604,25,phase.label,muted);
            progress = phase.progress;
        } else if (!room.apartment) {
            std::snprintf(number,sizeof number,"%zu BOXES",scene.world.obstacles.size()-scene.indoor.firstBox);
            text(image,624,25,number,muted);
        }
    }
    rect(864,47,int(130*std::clamp(progress,0.0,1.0)),3,aqua);

    rect(0,560,width,80,0x0e1722);
    rect(0,560,width,1,rule);
    if (preset && preset->room) {
        const auto& room = *preset->room;
        const auto& view = scene.quad.sensors.latest(camera).value;
        const auto& wifi = room.wifi;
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
            rect(334,71,9,9,room.apartment ? apartmentWood : roomFloor);
            std::snprintf(number,sizeof number,"%zu ROOM%s",rooms,rooms == 1 ? "" : "S");
            text(image,351,72,number,light,1);
            rect(426,71,9,9,room.apartment ? apartmentRunner : hallFloor);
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
        if (room.guided) shortcut(604,"M",showGrid ? "PLAN" : "GRID");
        shortcut(660,"G","SWAP");

        rect(inset.x-2,inset.y-2,inset.w+4,2,rule);
        rect(inset.x-2,inset.y+inset.h,inset.w+4,2,rule);
        rect(inset.x-2,inset.y,2,inset.h,rule);
        rect(inset.x+inset.w,inset.y,2,inset.h,rule);
        if (!scanCount) {
            const bool offline = !scene.network || !wifi.connected();
            const bool missing = !wifi.publishCamera || !wifi.publishImu;
            const char* message = offline ? "HOST WIFI OFFLINE" : missing ? "NEEDS CAMERA AND IMU"
                                 : "GATHERING VIEWS";
            const int left = scan.x+scan.w/2-6*int(std::strlen(message));
            text(image,left,scan.y+scan.h/2-7,message,offline || missing ? amber : muted);
        }

        constexpr int x = inset.x, y = 300, w = inset.w, h = 192;
        text(image,x,275,"QUAD CAM",aqua);
        const int n = std::snprintf(number,sizeof number,"%d HZ   %.1f DEG DOWN",
                                    tickRate/scene.quad.sensors.config().cameraPeriod,room.cameraAngle);
        text(image,x+w-6*n,279,number,muted,1);
        rect(x-2,y-2,w+4,h+4,rule);
        preview(image,view,x,y,w,h);

        if (scene.network) {
            const auto& network = scene.network->stats();
            text(image,x,508,"HOST WIFI",aqua);
            if (wifi.connected()) text(image,x+148,508,"LOCAL TCP",muted);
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
            if (room.guided) {
                const auto& search = scene.network->host().progress();
                std::snprintf(number,sizeof number,"CANDIDATES %d OPEN  %d NEW",search.available(),search.generated());
                text(image,144,541,number,aqua,1);
                if (network.lastGain >= 0)
                    std::snprintf(number,sizeof number,"LAST GAIN %.2f%%  CUTOFF %.2f%%",
                                  100*network.lastGain,100*room.minGain);
                else
                    std::snprintf(number,sizeof number,"CANDIDATE GAIN CUTOFF %.2f%%",100*room.minGain);
                text(image,348,541,number,muted,1);
                std::snprintf(number,sizeof number,"%d MOTOR COMMANDS",network.commands);
                text(image,564,541,number,aqua,1);
            }
        }

        rect(28,584,4,32,aqua);
        text(image,46,593,"QUADCOPTER",aqua);
        auto reading = [&](int x, const char* label, const char* format, double value) {
            text(image,x,580,label,muted,1);
            std::snprintf(number,sizeof number,format,value);
            text(image,x,598,number,light);
        };
        reading(226,"SPEED","%.2f M/S",sim::length(scene.drone().velocity));
        reading(402,"CENTER Z","%.2f M",scene.drone().position.z);
        reading(574,"TILT","%.1f DEG",scene.tiltDegrees());
        double rpm = 0;
        for (int i = 0; i < 4; ++i) {
            const double w = scene.quad.outputs.speed[i];
            rpm += 0.25*w*30/sim::pi;
            const int h = int(w*36/robots::Quadcopter::maxSpeed);
            rect(912+23*i,582,12,36,rule);
            rect(912+23*i,618-h,12,h,aqua);
        }
        reading(758,"ROTORS","%.0f RPM",rpm);
        return;
    }
    rect(512,576,1,48,rule);
    for (int side = scene.hasRover() ? 0 : 1; side < 2; ++side) {
        const int x = 28 + 512*side;
        const Color accent = side ? aqua : amber;
        rect(x,584,4,32,accent);
        text(image,x+17,preset ? 578 : 593,side ? "QUADCOPTER" : "ROVER",accent);
        constexpr Color fault = 0xff756d;
        const int start = preset ? (side ? preset->quadStart : preset->roverStart) : 0;
        const bool active = preset && preset->active(scene.ticks, start);
        const auto sensor = preset ? preset->sensor : SensorFault::none;
        if (preset) {
            const char* state = "NORMAL";
            if (scene.ticks < start) {
                std::snprintf(number,sizeof number,"AT %.2f S",start*Scene::dt);
                state = number;
            } else if (!active) {
                if (preset->duration && sensor != SensorFault::spikes) state = "RESTORED";
            } else if (preset->mask) {
                int count = 0;
                for (int i = 0; i < 4; ++i) count += preset->affected(i);
                std::snprintf(number,sizeof number,"%d OF 4 %s",count,preset->gain ? "WEAK" : "OFF");
                state = number;
            } else if (sensor == SensorFault::noise) state = "NOISY";
            else if (sensor == SensorFault::spikes) state = "SPIKE";
            else if (sensor == SensorFault::bias) state = "IMU BIAS";
            else if (sensor == SensorFault::offline) state = "OFFLINE";
            text(image,x+17,603,state,active ? fault : muted);
        }
        const double altitude = scene.drone().position.z;
        const double value = !side ? sim::length(scene.car().velocity)
                           : preset ? altitude : std::max(0.0,altitude-scene.drone().half.z);
        std::snprintf(number,sizeof number,side ? "%.2f M" : "%.2f M/S",value);
        text(image,x+165,580,side ? (preset ? "CENTER Z" : "HEIGHT") : "SPEED",muted,1);
        text(image,x+165,598,number,light);
        if (sensor != SensorFault::none) {
            // Show the same measurements the controller receives, even when stale.
            const auto& feeds = side ? scene.quad.sensors : scene.rover->sensors;
            const double rate = sim::length(feeds.latest(imu).value.angularRate);
            std::snprintf(number,sizeof number,"%.3f",rate);
            text(image,x+291,580,"GYRO RAD/S",muted,1);
            text(image,x+291,598,number,light);
            const auto& view = feeds.latest(camera).value;
            const bool frozen = active && sensor == SensorFault::offline;
            constexpr int w = 64, h = 48;
            rect(x+399,569,w+2,h+2,frozen ? fault : rule);
            preview(image,view,x+400,570,w,h);
            text(image,x+415,623,frozen ? "FROZEN" : "CAMERA",frozen ? fault : muted,1);
            continue;
        }
        double rpm = 0;
        for (int i = 0; i < 4; ++i) {
            const double w = side ? scene.quad.outputs.speed[i] : std::abs(scene.rover->outputs.wheels[i].speed);
            rpm += 0.25*w*30/sim::pi;
            const int h = int(std::min(36.0, w * (side ? 36/robots::Quadcopter::maxSpeed : 1.6)));
            if (preset) {
                constexpr const char* labels[] = {"FL","FR","RL","RR"};
                const bool failed = active && preset->affected(i);
                const int bar = x+390+23*i;
                rect(bar,575,12,36,failed ? 0x723738 : rule);
                rect(bar,611-h,12,h,failed ? fault : accent);
                text(image,bar,618,labels[i],failed ? fault : light,1);
            } else {
                rect(x+410+12*i,582,7,36,rule);
                rect(x+410+12*i,618-h,7,h,accent);
            }
        }
        if (preset) {
            std::snprintf(number,sizeof number,side ? "%.0f DEG" : "%.2f M",side ? scene.tiltDegrees() : scene.distance);
            text(image,x+291,580,side ? "TILT" : "COURSE",muted,1);
        } else {
            std::snprintf(number,sizeof number,"%.0f RPM",rpm);
            text(image,x+291,580,side ? "ROTORS" : "WHEELS",muted,1);
        }
        text(image,x+291,598,number,light);
    }
}

} // namespace demo
