#pragma once

#include "raster.hpp"
#include "scene.hpp"
#include <cstdio>

namespace demo {

// Five vertical columns, low bit at the top.
inline void text(Color* image, int x, int y, const char* str, Color ink, int size = 2) {
    static constexpr unsigned char font[][5] = {
        {62,81,73,69,62}, {0,66,127,64,0}, {98,81,73,73,70}, {34,65,73,73,54},
        {24,20,18,127,16}, {39,69,69,69,57}, {62,73,73,73,50}, {1,113,9,5,3},
        {54,73,73,73,54}, {38,73,73,73,62},
        {126,9,9,9,126}, {127,73,73,73,54}, {62,65,65,65,34}, {127,65,65,65,62},
        {127,73,73,73,65}, {127,9,9,9,1}, {62,65,73,73,58}, {127,8,8,8,127},
        {0,65,127,65,0}, {32,64,64,64,63}, {127,8,20,34,65}, {127,64,64,64,64},
        {127,2,12,2,127}, {127,4,8,16,127}, {62,65,65,65,62}, {127,9,9,9,6},
        {62,65,81,33,94}, {127,9,25,41,70}, {38,73,73,73,50}, {1,1,127,1,1},
        {63,64,64,64,63}, {31,32,64,32,31}, {63,64,56,64,63}, {99,20,8,20,99},
        {7,8,112,8,7}, {97,81,73,69,67},
        {0,96,96,0,0}, {96,16,8,4,3}, {}
    };
    for (; *str && x+5*size <= width; ++str, x += 6*size) {
        const char c = *str;
        const auto& glyph = font[c >= '0' && c <= '9' ? c-'0' : c >= 'A' && c <= 'Z'
                                  ? c-'A'+10 : c == '.' ? 36 : c == '/' ? 37 : 38];
        for (int j = 0; j < 7*size; ++j)
            for (int i = 0; i < 5*size; ++i)
                if (glyph[i/size] & (1 << (j/size))) image[(y+j)*width + x+i] = ink;
    }
}

inline void telemetry(Color* image, const Scene& scene) {
    constexpr Color light = 0xe3edf8, muted = 0x8fa5bc, rule = 0x304053;
    constexpr Color aqua = 0x36edd9, amber = 0xff994a;
    auto rect = [&](int x, int y, int w, int h, Color c) {
        for (int j = y; j < y+h; ++j) std::fill_n(image+j*width+x,w,c);
    };
    char number[24];
    rect(28,28,6,14,amber);
    rect(38,20,6,22,light);
    rect(48,24,6,18,aqua);
    text(image,68,21,"PLAYPEN",light,3);
    std::snprintf(number,sizeof number,"%d HZ",Scene::hz);
    text(image,748,25,number,muted);
    rect(840,21,1,21,rule);
    std::snprintf(number,sizeof number,"%04.1f / %d S",scene.time(),Scene::duration);
    text(image,864,25,number,light);
    rect(864,47,130,3,rule);
    rect(864,47,int(130*std::clamp(scene.time()/Scene::duration,0.0,1.0)),3,aqua);

    rect(0,560,width,80,0x0e1722);
    rect(0,560,width,1,rule);
    rect(512,576,1,48,rule);
    for (int side = 0; side < 2; ++side) {
        const int x = 28 + 512*side;
        const Color accent = side ? aqua : amber;
        rect(x,584,4,32,accent);
        text(image,x+17,593,side ? "QUADCOPTER" : "ROVER",accent);
        double rpm = 0;
        for (int i = 0; i < 4; ++i) {
            const double w = side ? scene.quad.speed[i] : std::abs(scene.rover.wheels[i].speed);
            rpm += 0.25*w*30/sim::pi;
            const int h = int(std::min(36.0, w * (side ? 36/robots::Quadcopter::maxSpeed : 1.6)));
            rect(x+410+12*i,582,7,36,rule);
            rect(x+410+12*i,618-h,7,h,accent);
        }
        const double value = side ? std::max(0.0,scene.drone().position.z-scene.drone().half.z)
                                  : sim::length(scene.car().velocity);
        std::snprintf(number,sizeof number,side ? "%.2f M" : "%.2f M/S",value);
        text(image,x+165,580,side ? "HEIGHT" : "SPEED",muted,1);
        text(image,x+165,598,number,light);
        std::snprintf(number,sizeof number,"%.0f RPM",rpm);
        text(image,x+291,580,side ? "ROTORS" : "WHEELS",muted,1);
        text(image,x+291,598,number,light);
    }
}

} // namespace demo
