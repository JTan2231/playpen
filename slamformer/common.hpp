#pragma once

#include "format.hpp"
#include "model.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <unordered_map>

namespace slamformer {

constexpr unsigned patches = pixels / (14*14), tokens = patches+5;
enum class Activation { None, Relu, Gelu };

// Both backends read the same packed checkpoint. The CPU repacks it during
// construction. On Apple silicon the Metal buffer takes ownership of the map.
class Weights {
    struct Unmap {
        size_t length;
        void operator()(void* p) const { munmap(p,length); }
    };
    std::unique_ptr<void, Unmap> memory{nullptr, Unmap{}};
    std::unordered_map<std::string, Record> tensors;

public:
    explicit Weights(const char* path, size_t limit=SIZE_MAX) {
        int fd = path ? open(path, O_RDONLY) : -1;
        if (fd < 0) throw std::runtime_error("cannot open SLAM-Former weights");
        struct stat info{};
        if (fstat(fd, &info) || info.st_size < 16384 || info.st_size%16384 ||
            size_t(info.st_size) > limit) {
            close(fd);
            throw std::runtime_error("invalid SLAM-Former weight file size");
        }
        size_t length = info.st_size;
        void* p = mmap(nullptr, length, PROT_READ|PROT_WRITE, MAP_PRIVATE, fd, 0);
        close(fd);
        if (p == MAP_FAILED) throw std::runtime_error("cannot map weights");
        memory.get_deleter().length = length;
        memory.reset(p);
        auto* h = static_cast<const Header*>(p);
        if (std::memcmp(h->magic,magic,sizeof(magic)) || h->count != 1276 ||
            sizeof(Header)+h->count*sizeof(Record) > length)
            throw std::runtime_error("expected packed V1.1-long weights");
        auto* records = reinterpret_cast<const Record*>(h+1);
        size_t end = sizeof(Header)+h->count*sizeof(Record);
        for (unsigned i=0; i<h->count; ++i) {
            auto& r = records[i];
            if (r.name[sizeof(r.name)-1] || r.offset%256 || r.offset<end || r.offset>length ||
                r.elements>(length-r.offset)/2 || !tensors.emplace(r.name,r).second)
                throw std::runtime_error("invalid weight directory");
            end = r.offset+r.elements*2;
        }
    }

    size_t length() const { return memory.get_deleter().length; }
    void* release() { return memory.release(); }

    size_t offset(const std::string& name, size_t count) const {
        auto it = tensors.find(name);
        if (it==tensors.end() || it->second.elements!=count)
            throw std::runtime_error("missing or misshapen weight: "+name);
        return it->second.offset;
    }

    const _Float16* get(const std::string& name, size_t count) const {
        return static_cast<const _Float16*>(memory.get()) + offset(name,count)/2;
    }
};

// Closest proper rotation of the row-normalized 3x3 prediction. Maximizing
// its inner product with R(q) over unit quaternions gives the same SO(3)
// projection as the determinant-corrected SVD, including reflections.
static std::array<float,16> pose(const float* raw) {
    float m[9];
    for (int i=0; i<9; i+=3) {
        const float* a = raw+i;
        float n = std::max(1.e-12f,std::sqrt(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]));
        for (int j=0; j<3; ++j) m[i+j] = a[j]/n;
    }
    float a[4][4] = {
        {m[0]+m[4]+m[8], m[7]-m[5], m[2]-m[6], m[3]-m[1]},
        {m[7]-m[5], m[0]-m[4]-m[8], m[1]+m[3], m[2]+m[6]},
        {m[2]-m[6], m[1]+m[3], m[4]-m[0]-m[8], m[5]+m[7]},
        {m[3]-m[1], m[2]+m[6], m[5]+m[7], m[8]-m[0]-m[4]}
    };
    float v[4][4] = {{1},{0,1},{0,0,1},{0,0,0,1}};
    for (int sweep=0; sweep<8; ++sweep) {
        for (int p=0; p<3; ++p) for (int q=p+1; q<4; ++q) {
            if (std::abs(a[p][q])<1.e-7f) continue;
            float angle = 0.5f*std::atan2(2*a[p][q], a[q][q]-a[p][p]);
            float c = std::cos(angle), s = std::sin(angle);
            auto rotate = [=](float& u, float& w) {
                float t = c*u-s*w;
                w = s*u+c*w;
                u = t;
            };
            for (int i=0; i<4; ++i) {
                rotate(a[i][p],a[i][q]);
                rotate(v[i][p],v[i][q]);
            }
            for (int i=0; i<4; ++i) rotate(a[p][i],a[q][i]);
        }
    }
    int k=0;
    for (int i=1; i<4; ++i) if (a[i][i]>a[k][k]) k=i;
    float w=v[0][k], x=v[1][k], y=v[2][k], z=v[3][k];
    return {1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y), raw[9],
            2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x), raw[10],
            2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y), raw[11],
            0,0,0,1};
}

// DINOv2-reg uses antialiased bicubic interpolation, centered on pixels.
static float cubic(float distance) {
    float d = std::abs(distance);
    if (d<1) return ((1.5f*d-2.5f)*d)*d+1;
    if (d<2) return ((-0.5f*d+2.5f)*d-4)*d+2;
    return 0;
}

template<class T>
static void positions(const _Float16* src, const _Float16* cls, const _Float16* registers,
                      T* dst, float* rope) {
    for (int j=0; j<1024; ++j) dst[j] = cls[j]+src[j];
    std::copy_n(registers,4*1024,dst+1024);
    for (unsigned t=0; t<tokens; ++t) {
        int x = t<5 ? 0 : 1+(t-5)%16, y = t<5 ? 0 : 1+(t-5)/16;
        for (int i=0; i<32; ++i) {
            float angle = (i<16 ? y : x)*std::pow(100.f,-float(i%16)/16);
            auto* cs = rope+(t*32+i)*2;
            cs[0] = std::cos(angle);
            cs[1] = std::sin(angle);
        }
        if (t<5) continue;
        float sum[1024]{}, total=0;
        for (int r=0; r<37; ++r) {
            float wy = cubic((r+0.5f)*12/37 - (y-0.5f));
            if (wy==0) continue;
            for (int c=0; c<37; ++c) {
                float weight = wy*cubic((c+0.5f)*16/37 - (x-0.5f));
                if (weight==0) continue;
                auto* patch = src+(1+r*37+c)*1024;
                for (int j=0; j<1024; ++j) sum[j] += weight*patch[j];
                total += weight;
            }
        }
        for (int j=0; j<1024; ++j) dst[t*1024+j] = sum[j]/total;
    }
}

static void worldPoints(Prediction& out) {
    const auto* xyz = out.local_points.data();
    out.points.resize(3*pixels);
    for (unsigned i=0; i<3*pixels; i+=3)
        for (int j=0; j<3; ++j) {
            const auto* r = out.camera_pose.data()+4*j;
            out.points[i+j] = r[0]*xyz[i]+r[1]*xyz[i+1]+r[2]*xyz[i+2]+r[3];
        }
}

} // namespace slamformer
