#include "model.hpp"
#include "format.hpp"

#import <Metal/Metal.h>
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

// Keep the precompiled Metal library inside the static library.
asm(".section __TEXT,__const\n.balign 16\n_sf_start:\n"
    ".incbin \"build/slamformer/kernels.metallib\"\n_sf_end:\n.text");
extern "C" const unsigned char sf_start[], sf_end[];

namespace slamformer {
using std::string;
using std::to_string;
using std::runtime_error;

constexpr unsigned patches = pixels / (14*14), tokens = patches+5;
constexpr unsigned rowBytes = 1024*2;
static unsigned padded(unsigned n) { return (n+31)&~31u; }
static MTLSize grid(unsigned n) { return MTLSizeMake(n,1,1); }

struct Buf {
    id<MTLBuffer> buffer = nil;
    size_t offset = 0;
    Buf sub(size_t bytes) const { return {buffer, offset+bytes}; }
    template<class T> T* data() const {
        return reinterpret_cast<T*>(static_cast<char*>(buffer.contents)+offset);
    }
};

enum class Activation { None, Relu, Gelu };

struct GPU {
    id<MTLDevice> device = MTLCreateSystemDefaultDevice();
    id<MTLCommandQueue> queue = [device newCommandQueue];
    id<MTLCommandBuffer> command;
    id<MTLComputeCommandEncoder> encoder;
    std::unordered_map<string, id<MTLComputePipelineState>> pipelines;
    std::unordered_map<string, Record> tensors;
    Buf weights;

    explicit GPU(const char* path) {
        if (!queue || ![device supportsFamily:MTLGPUFamilyApple7])
            throw runtime_error("SLAM-Former requires an Apple silicon GPU");
        load(path);
        NSError* error = nil;
        auto data = dispatch_data_create(sf_start, sf_end-sf_start, nullptr, ^{});
        id<MTLLibrary> lib = [device newLibraryWithData:data error:&error];
        if (!lib) throw runtime_error(error.localizedDescription.UTF8String);
        for (NSString* name in lib.functionNames) {
            id<MTLFunction> fn = [lib newFunctionWithName:name];
            auto pipeline = [device newComputePipelineStateWithFunction:fn error:&error];
            if (!pipeline) throw runtime_error(error.localizedDescription.UTF8String);
            pipelines.emplace(name.UTF8String, pipeline);
        }
    }

    void load(const char* path) {
        int fd = path ? open(path, O_RDONLY) : -1;
        if (fd < 0) throw runtime_error("cannot open SLAM-Former weights");
        struct stat info{};
        if (fstat(fd, &info) || info.st_size < 16384 || info.st_size%16384 ||
            size_t(info.st_size) > device.maxBufferLength) {
            close(fd);
            throw runtime_error("invalid SLAM-Former weight file size");
        }
        size_t length = info.st_size;
        void* memory = mmap(nullptr, length, PROT_READ|PROT_WRITE, MAP_PRIVATE, fd, 0);
        close(fd);
        if (memory == MAP_FAILED) throw runtime_error("cannot map weights");
        weights.buffer = [device newBufferWithBytesNoCopy:memory length:length options:MTLResourceStorageModeShared
                                             deallocator:^(void* p, NSUInteger n) { munmap(p,n); }];
        if (!weights.buffer) {
            munmap(memory,length);
            throw runtime_error("cannot bind weights to Metal");
        }
        auto* h = static_cast<const Header*>(memory);
        if (std::memcmp(h->magic,magic,sizeof(magic)) || h->count != 1276 ||
            sizeof(Header)+h->count*sizeof(Record) > length)
            throw runtime_error("expected packed V1.1-long weights");
        auto* records = reinterpret_cast<const Record*>(h+1);
        size_t end = sizeof(Header)+h->count*sizeof(Record);
        for (unsigned i=0; i<h->count; ++i) {
            auto& r = records[i];
            if (r.name[sizeof(r.name)-1] || r.offset%256 || r.offset<end || r.offset>length ||
                r.elements>(length-r.offset)/2 || !tensors.emplace(r.name,r).second)
                throw runtime_error("invalid weight directory");
            end = r.offset+r.elements*2;
        }
    }

    Buf weight(const string& name, size_t count) const {
        auto it = tensors.find(name);
        if (it==tensors.end() || it->second.elements!=count)
            throw runtime_error("missing or misshapen weight: "+name);
        return weights.sub(it->second.offset);
    }

    Buf alloc(size_t bytes) const {
        auto buffer = [device newBufferWithLength:bytes options:MTLResourceStorageModeShared];
        if (!buffer) throw runtime_error("Metal buffer allocation failed");
        return {buffer};
    }

    void begin() {
        command = [queue commandBuffer];
        encoder = [command computeCommandEncoder];
        if (!encoder) throw runtime_error("cannot start Metal command buffer");
    }

    void dispatch(const char* kernel, std::initializer_list<Buf> buffers,
                  MTLSize groups, MTLSize threads, std::initializer_list<unsigned> params = {}) {
        [encoder setComputePipelineState:pipelines.at(kernel)];
        unsigned i=0;
        for (auto& b : buffers)
            [encoder setBuffer:b.buffer offset:b.offset atIndex:i++];
        if (params.size())
            [encoder setBytes:params.begin() length:params.size()*sizeof(unsigned) atIndex:i];
        [encoder dispatchThreadgroups:groups threadsPerThreadgroup:threads];
    }

    void linear(Buf x, Buf w, Buf b, Buf y, unsigned rows, unsigned in, unsigned out,
                Activation act = Activation::None, Buf skip = {}, Buf scale = {}) {
        unsigned flags = unsigned(act) | (skip.buffer ? 4u : 0u) | (scale.buffer ? 8u : 0u);
        dispatch("linear",
                 {x,w,b,y,skip.buffer ? skip : b,scale.buffer ? scale : b},
                 MTLSizeMake(padded(rows)/32, out/32, 1), grid(32), {in,out,flags,rows});
    }

    void finish() {
        [encoder endEncoding];
        [command commit];
        [command waitUntilCompleted];
        if (command.status != MTLCommandBufferStatusCompleted)
            throw runtime_error(command.error.localizedDescription.UTF8String);
        encoder = nil;
        command = nil;
    }
};

#include "conv.inc"

struct Layer {
    Buf w, b;
    unsigned in, out;
    Layer() = default;
    Layer(const GPU& gpu, const string& name, unsigned in, unsigned out)
      : w(gpu.weight(name+".weight", in*out)), b(gpu.weight(name+".bias", out)), in(in), out(out) {}
    void apply(GPU& gpu, Buf x, Buf y, unsigned rows, Activation a=Activation::None,
               Buf skip={}, Buf scale={}) const {
        gpu.linear(x,w,b,y,rows,in,out,a,skip,scale);
    }
    void norm(GPU& gpu, Buf x, Buf y, unsigned rows) const {
        gpu.dispatch("layer_norm", {x,w,b,y}, grid(rows), grid(128));
    }
};

struct KV { Buf k,v; unsigned pitch; };

// Only cross-frame attention retains KV. All other layers reuse this scratch.
struct Scratch {
    unsigned frames = 0;
    Buf rgb, x, norm, work, attention, previous, joined, camera, xyz, conf;
    KV local;

    void reserve(GPU& gpu, unsigned count) {
        if (count <= frames) return;
        frames = 0;
        unsigned rows = padded(count*tokens);
        size_t bytes = rows*rowBytes;
        rgb = gpu.alloc(count*pixels*3);
        x = gpu.alloc(bytes);
        norm = gpu.alloc(bytes);
        work = gpu.alloc(4*bytes); // QKV, then feed-forward activation.
        attention = gpu.alloc(bytes);
        previous = gpu.alloc(bytes);
        joined = gpu.alloc(2*bytes);
        unsigned pitch = count*padded(tokens);
        local = {gpu.alloc(pitch*rowBytes),gpu.alloc(pitch*rowBytes),pitch};
        camera = gpu.alloc(count*16*sizeof(float));
        xyz = gpu.alloc(count*3*pixels*sizeof(float));
        conf = gpu.alloc(count*pixels*sizeof(float));
        frames = count;
    }
};

enum class Kind { Encoder, Head, Decoder };

struct Block {
    Kind kind;
    Layer ln1, ln2, qkv, proj, fc1, fc2, qn, kn;
    Buf ls1, ls2;
    Block(const GPU& gpu, const string& name, Kind kind) : kind(kind),
        ln1(gpu,name+"norm1",1,1024), ln2(gpu,name+"norm2",1,1024),
        qkv(gpu,name+"attn.qkv",1024,3072), proj(gpu,name+"attn.proj",1024,1024),
        fc1(gpu,name+"mlp.fc1",1024,4096), fc2(gpu,name+"mlp.fc2",4096,1024) {
        if (kind!=Kind::Head) {
            ls1 = gpu.weight(name+"ls1.gamma",1024);
            ls2 = gpu.weight(name+"ls2.gamma",1024);
        }
        if (kind==Kind::Decoder) {
            qn = Layer(gpu,name+"attn.q_norm",1,64);
            kn = Layer(gpu,name+"attn.k_norm",1,64);
        } else {
            qn = kn = ln1; // Unused bindings in the non-normalizing variants.
        }
    }

    void run(GPU& gpu, Scratch& s, Buf rope, unsigned count, KV* cache=nullptr, unsigned past=0) const {
        const unsigned rows = count*tokens;
        ln1.norm(gpu,s.x,s.norm,rows);
        qkv.apply(gpu,s.norm,s.work,rows);
        auto& kv = cache ? *cache : s.local;
        gpu.dispatch("split_qkv",{s.work,s.norm,kv.k,kv.v,qn.w,qn.b,kn.w,kn.b,rope},
                     grid(rows*4),grid(128),{unsigned(kind),kv.pitch,past});
        unsigned n = cache ? rows : tokens;
        gpu.dispatch("flash",{s.norm,kv.k,kv.v,s.attention},
                     MTLSizeMake(padded(n)/32,16,cache ? 1 : count),grid(64),{n,n+past,kv.pitch});
        proj.apply(gpu,s.attention,s.norm,rows,Activation::None,s.x,ls1);
        ln2.norm(gpu,s.norm,s.x,rows);
        fc1.apply(gpu,s.x,s.work,rows,Activation::Gelu);
        fc2.apply(gpu,s.work,s.x,rows,Activation::None,s.norm,ls2);
    }
};

struct Head {
    Layer project, out;
    std::vector<Block> blocks;
    Head(const GPU& gpu, const string& name, unsigned channels)
        : project(gpu,name+".projects",2048,1024), out(gpu,name+".linear_out",1024,channels) {
        for (unsigned i=0; i<5; ++i)
            blocks.emplace_back(gpu,name+".blocks."+to_string(i)+".",Kind::Head);
    }

    void run(GPU& gpu, Scratch& s, Buf rope, unsigned count) const {
        project.apply(gpu,s.joined,s.x,count*tokens);
        for (const auto& block : blocks) block.run(gpu,s,rope,count);
        for (unsigned i=0; i<count; ++i)
            out.apply(gpu,s.x.sub((i*tokens+5)*rowBytes),s.norm.sub(i*patches*out.out*2),patches);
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

static void positions(GPU& gpu, Buf pos, Buf rope) {
    auto* src = gpu.weight("encoder.pos_embed",1370*1024).data<_Float16>();
    auto* cls = gpu.weight("encoder.cls_token",1024).data<_Float16>();
    auto* dst = pos.data<_Float16>();
    for (int j=0; j<1024; ++j) dst[j] = cls[j]+src[j];
    std::memcpy(dst+1024,gpu.weight("encoder.register_tokens",4*1024).data<_Float16>(),4*rowBytes);
    for (unsigned t=0; t<tokens; ++t) {
        int x = t<5 ? 0 : 1+(t-5)%16, y = t<5 ? 0 : 1+(t-5)/16;
        for (int i=0; i<32; ++i) {
            float angle = (i<16 ? y : x)*std::pow(100.f,-float(i%16)/16);
            auto* cs = rope.data<float>()+(t*32+i)*2;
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

struct Model::Impl {
    GPU gpu;
    unsigned capacity, used = 0;
    Buf pos, rope, registers, history;
    Layer patch, norm;
    std::vector<Block> encoder, decoder;
    KV cache[18];
    Head camera, point, confidence;
    Layer conf, residual[6], mlp[2], rotation, translation;
    ConvHead conv;
    Scratch s;

    Impl(const char* path, unsigned capacity) : gpu(path), capacity(capacity),
        pos(gpu.alloc(tokens*rowBytes)), rope(gpu.alloc(tokens*64*sizeof(float))),
        registers(gpu.weight("register_token",5*1024)),
        patch(gpu,"encoder.patch_embed.proj",592,1024), norm(gpu,"encoder.norm",1,1024),
        camera(gpu,"camera_decoder",512), point(gpu,"point_decoder",1024),
        confidence(gpu,"conf_decoder",1024), conf(gpu,"conf_head.proj",1024,224),
        rotation(gpu,"camera_head.fc_rot",512,9), translation(gpu,"camera_head.fc_t",512,3),
        conv(gpu) {
        if (!capacity || capacity>gpu.device.recommendedMaxWorkingSetSize/(36*tokens*rowBytes))
            throw std::invalid_argument("invalid SLAM-Former cache capacity");
        positions(gpu,pos,rope);
        for (unsigned i=0; i<24; ++i)
            encoder.emplace_back(gpu,"encoder.blocks."+to_string(i)+".",Kind::Encoder);
        for (unsigned i=0; i<36; ++i)
            decoder.emplace_back(gpu,"decoder."+to_string(i)+".",Kind::Decoder);
        for (unsigned i=0; i<6; ++i)
            residual[i] = Layer(gpu,"camera_head.res_conv."+to_string(i/3)+".res_conv"+to_string(i%3+1),512,512);
        for (unsigned i=0; i<2; ++i)
            mlp[i] = Layer(gpu,"camera_head.more_mlps."+to_string(i*2),512,512);
        unsigned pitch = padded(capacity*tokens);
        size_t bytes = pitch*rowBytes;
        history = gpu.alloc(bytes);
        for (auto& kv : cache) kv = {gpu.alloc(bytes),gpu.alloc(bytes),pitch};
    }

    void copy(Buf src, Buf dst, unsigned rows) {
        gpu.dispatch("copy_tokens",{src,dst},grid(rows),grid(256));
    }

    void encode(unsigned count) {
        gpu.dispatch("patchify",{s.rgb,s.work},grid(count*patches*592/128),grid(128));
        for (unsigned f=0; f<count; ++f) {
            Buf x = s.x.sub(f*tokens*rowBytes);
            copy(pos,x,5);
            patch.apply(gpu,s.work.sub(f*patches*592*2),x.sub(5*rowBytes),patches,
                        Activation::None,pos.sub(5*rowBytes));
        }
        for (auto& block : encoder) block.run(gpu,s,rope,count);
        norm.norm(gpu,s.x,s.norm,count*tokens);
        std::swap(s.x,s.norm);
        for (unsigned f=0; f<count; ++f) copy(registers,s.x.sub(f*tokens*rowBytes),5);
    }

    void decode(unsigned count, bool refine) {
        unsigned past = refine ? 0 : used*tokens;
        Buf prev = refine ? s.previous : history.sub(past*rowBytes);
        if (refine) copy(history,s.x,count*tokens);
        for (unsigned i=0; i<36; ++i) {
            if (i==35) copy(s.x,prev,count*tokens);
            if (i%2) decoder[i].run(gpu,s,rope,count,&cache[i/2],past);
            else decoder[i].run(gpu,s,rope,count);
        }
        gpu.dispatch("join_tokens",{prev,s.x,s.joined},grid(count*tokens),grid(256));
    }

    void cameraHead(unsigned count) {
        camera.run(gpu,s,rope,count);
        for (int j=0; j<6; j+=3) {
            residual[j].apply(gpu,s.norm,s.work,count*patches,Activation::Relu);
            residual[j+1].apply(gpu,s.work,s.x,count*patches,Activation::Relu);
            residual[j+2].apply(gpu,s.x,s.attention,count*patches,Activation::Relu,s.norm);
            std::swap(s.norm,s.attention);
        }
        auto fc = [&](Layer& layer, Buf x, Buf y, bool relu) {
            gpu.dispatch("camera_fc",{x,layer.w,layer.b,y},grid(layer.out),grid(32),{relu});
        };
        for (unsigned f=0; f<count; ++f) {
            Buf pose = s.camera.sub(f*16*sizeof(float));
            gpu.dispatch("pool_camera",{s.norm.sub(f*patches*512*2),s.x},grid(4),grid(128));
            fc(mlp[0],s.x,s.work,true);
            fc(mlp[1],s.work,s.x,true);
            fc(rotation,s.x,pose,false);
            fc(translation,s.x,pose.sub(9*sizeof(float)),false);
        }
    }

    void denseHeads(unsigned count) {
        confidence.run(gpu,s,rope,count);
        conf.apply(gpu,s.norm,s.work,count*patches);
        gpu.dispatch("unshuffle_conf",{s.work,s.conf},grid(count*pixels/128),grid(128));
        point.run(gpu,s,rope,count);
        for (unsigned f=0; f<count; ++f)
            conv.run(gpu,s.norm.sub(f*patches*rowBytes),s.xyz.sub(f*pixels*3*sizeof(float)));
    }

    std::vector<Prediction> run(const std::uint8_t* rgb, unsigned count, bool posesOnly) {
        bool refine = !rgb;
        s.reserve(gpu,count);
        if (rgb) std::memcpy(s.rgb.data<void>(),rgb,count*pixels*3);
        gpu.begin();
        if (rgb) encode(count);
        decode(count,refine);
        cameraHead(count);
        if (!posesOnly) denseHeads(count);
        if (refine) used = 0; // A failed rebuild invalidates the previous cache.
        gpu.finish();
        std::vector<Prediction> result(count);
        for (unsigned f=0; f<count; ++f) {
            auto& out = result[f];
            out.camera_pose = pose(s.camera.data<float>()+f*16);
            if (posesOnly) continue;
            auto* xyz = s.xyz.data<float>()+3*pixels*f;
            auto* logits = s.conf.data<float>()+pixels*f;
            out.confidence.assign(logits,logits+pixels);
            out.local_points.assign(xyz,xyz+3*pixels);
            out.points.resize(3*pixels);
            for (unsigned i=0; i<3*pixels; i+=3)
                for (int j=0; j<3; ++j) {
                    const auto* r = out.camera_pose.data()+4*j;
                    out.points[i+j] = r[0]*xyz[i]+r[1]*xyz[i+1]+r[2]*xyz[i+2]+r[3];
                }
        }
        used += count;
        return result;
    }
};

Model::Model(const char* weights, unsigned capacity) {
    @autoreleasepool { impl = std::make_unique<Impl>(weights,capacity); }
}
Model::~Model() = default;

std::vector<Prediction> Model::forward(const std::uint8_t* rgb, unsigned count, bool posesOnly) {
    if (!rgb || !count) throw std::invalid_argument("expected one or more RGB frames");
    if (count > impl->capacity-impl->used) throw std::length_error("SLAM-Former cache full");
    @autoreleasepool { return impl->run(rgb,count,posesOnly); }
}

std::vector<Prediction> Model::refine(bool posesOnly) {
    if (!impl->used) return {};
    @autoreleasepool { return impl->run(nullptr,impl->used,posesOnly); }
}

void Model::reset() noexcept { impl->used = 0; }

} // namespace slamformer
