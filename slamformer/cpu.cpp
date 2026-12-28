#include "common.hpp"
#include <atomic>
#include <condition_variable>
#include <cpuid.h>
#include <immintrin.h>
#include <mutex>
#include <thread>

#if !defined(__AVX512VNNI__) || !defined(__AVX512BW__) || !defined(__AVX512DQ__)
#error "The SLAM-Former CPU backend requires AVX-512 VNNI, BW and DQ"
#endif

namespace slamformer {
namespace cpu {
using std::string;
using std::to_string;
using Floats = std::vector<float>;

// One team for the entire model. The caller also takes work. Spin briefly
// between adjacent kernels, then park while the model is idle.
class Pool {
    std::vector<std::thread> workers;
    std::mutex mutex;
    std::condition_variable wake;
    std::atomic<unsigned> epoch{0}, done{0};
    const void* job = nullptr;
    void (*run)(const void*, unsigned) = nullptr;
    unsigned total, grain;
    alignas(64) std::atomic<unsigned> next{0};

    void work() {
        for (;;) {
            unsigned first = next.fetch_add(grain,std::memory_order_relaxed);
            if (first >= total) break;
            for (unsigned i=first; i<std::min(first+grain,total); ++i) run(job,i);
        }
    }

    void worker() {
        unsigned seen = 0;
        for (;;) {
            for (unsigned i=0; i<8000 && epoch.load()==seen; ++i) _mm_pause();
            if (epoch.load()==seen) {
                std::unique_lock lock(mutex);
                wake.wait(lock,[&]{return epoch.load()!=seen;});
            }
            seen = epoch.load();
            if (!job) return;
            work();
            ++done;
        }
    }

    void dispatch(const void* f) {
        {
            std::lock_guard lock(mutex);
            job = f;
            ++epoch;
        }
        wake.notify_all();
    }

    void stop() {
        dispatch(nullptr);
        for (auto& t : workers) t.join();
    }

public:
    Pool() {
        // Logical siblings share the same vector units.
        unsigned a,b,c,d;
        unsigned smt = __get_cpuid_count(11,0,&a,&b,&c,&d) ? std::max(1u,b&65535u) : 1;
        unsigned n = std::max(1u,std::thread::hardware_concurrency()/smt);
        try {
            for (unsigned i=1; i<n; ++i) workers.emplace_back([this]{worker();});
        } catch (...) {
            stop();
            throw;
        }
    }

    ~Pool() { stop(); }

    template<class F>
    void parallel(unsigned count, const F& f) {
        if (count==1) {
            f(0);
            return;
        }
        total = count;
        grain = std::max(1u,count/(8u*unsigned(workers.size()+1)));
        run = [](const void* fn, unsigned i) { (*static_cast<const F*>(fn))(i); };
        next = 0;
        done = 0;
        dispatch(&f);
        work();
        while (done.load()!=workers.size()) _mm_pause();
    }
};

// exp(x) for nonpositive arguments, used by both softmax and GELU.
// Reduce to [-ln(2)/2,ln(2)/2] and restore the exponent with VSCALEFPS.
static inline __m512 exp_ps(__m512 x) {
    x = _mm512_max_ps(x,_mm512_set1_ps(-104));
    auto n = _mm512_roundscale_ps(x*_mm512_set1_ps(1.44269504089f),_MM_FROUND_TO_NEAREST_INT);
    auto r = _mm512_fnmadd_ps(n,_mm512_set1_ps(0.69314575195f),x);
    r = _mm512_fnmadd_ps(n,_mm512_set1_ps(1.42860677e-6f),r);
    auto p = _mm512_set1_ps(1.f/720);
    for (float a : {1.f/120,1.f/24,1.f/6,0.5f,1.f,1.f})
        p = _mm512_fmadd_ps(p,r,_mm512_set1_ps(a));
    return _mm512_scalef_ps(p,n);
}

static inline __m512 gelu(__m512 x) {
    const auto one = _mm512_set1_ps(1);
    auto t = one / (one + _mm512_set1_ps(0.2316419f)*_mm512_abs_ps(x));
    auto p = _mm512_set1_ps(1.330274429f);
    for (float a : {-1.821255978f,1.781477937f,-0.356563782f,0.319381530f})
        p = _mm512_fmadd_ps(p,t,_mm512_set1_ps(a));
    auto tail = _mm512_set1_ps(0.39894228f)*exp_ps(_mm512_set1_ps(-0.5f)*x*x)*t*p;
    return x*_mm512_mask_sub_ps(tail,_mm512_cmp_ps_mask(x,_mm512_setzero_ps(),_CMP_GT_OQ),one,tail);
}

static Floats values(Weights& w, const string& name, size_t n) {
    const auto* p = w.get(name,n);
    return Floats(p,p+n);
}

struct Affine {
    Floats w,b;
    Affine() = default;
    Affine(Weights& data, const string& name, unsigned out, unsigned in=1)
        : w(values(data,name+".weight",in*out)), b(values(data,name+".bias",out)) {}

    void norm(Pool& pool, const float* x, float* y, unsigned rows) const {
        pool.parallel(rows,[&](unsigned r) {
            const auto* src = x + r*1024;
            auto sum = _mm512_setzero_ps();
            for (unsigned i=0; i<1024; i+=16) sum += _mm512_loadu_ps(src+i);
            auto mean = _mm512_set1_ps(_mm512_reduce_add_ps(sum)/1024);
            auto ss = _mm512_setzero_ps();
            for (unsigned i=0; i<1024; i+=16) {
                auto t = _mm512_loadu_ps(src+i)-mean;
                ss = _mm512_fmadd_ps(t,t,ss);
            }
            auto inv = _mm512_set1_ps(1/std::sqrt(_mm512_reduce_add_ps(ss)/1024 + 1.e-6f));
            for (unsigned i=0; i<1024; i+=16) {
                auto t = (_mm512_loadu_ps(src+i)-mean)*inv;
                _mm512_storeu_ps(y+r*1024+i,t*_mm512_loadu_ps(w.data()+i)+_mm512_loadu_ps(b.data()+i));
            }
        });
    }

    // The camera MLP uses ordinary row-major (output, input) weights.
    void fc(const float* x, float* y, bool relu) const {
        for (unsigned i=0; i<b.size(); ++i) {
            auto sum = _mm512_setzero_ps();
            for (unsigned k=0; k<512; k+=16)
                sum = _mm512_fmadd_ps(_mm512_loadu_ps(w.data()+i*512+k),_mm512_loadu_ps(x+k),sum);
            float v = _mm512_reduce_add_ps(sum) + b[i];
            y[i] = relu ? std::max(v,0.f) : v;
        }
    }
};

#include "cpu_linear.inc"
#include "cpu_attention.inc"
#include "cpu_conv.inc"

// Only alternate decoder blocks own persistent KV. Reuse the same storage
// for frame-local attention, QKV, and the feed-forward inner layer.
struct Scratch {
    Pool pool;
    KV local;
    Packed packed;
    Floats x, norm, work, joined;

    explicit Scratch(unsigned capacity) : local(capacity,true) {}

    void reserve(unsigned count) {
        size_t n = size_t(count)*tokens*1024;
        if (x.size()>=n) return;
        norm.resize(n);
        work.resize(4*n);
        joined.resize(2*n);
        x.resize(n);
    }

    void linear(const Linear& layer, const Floats& src, Floats& dst, unsigned rows,
                Activation act=Activation::None, const Floats* skip=nullptr, const Floats* scale=nullptr) {
        layer.apply(pool,packed,src.data(),dst.data(),rows,act,
                    skip ? skip->data() : nullptr,scale && !scale->empty() ? scale->data() : nullptr);
    }
};

enum class Kind { Encoder, Decoder, Head };

struct Block {
    Affine ln1, ln2, qn, kn;
    Linear qkv, proj, fc1, fc2;
    Floats ls1,ls2;

    Block(Pool& pool, Weights& w, const string& name, Kind kind)
        : ln1(w,name+"norm1",1024), ln2(w,name+"norm2",1024),
          qkv(pool,w,name+"attn.qkv",1024,3072), proj(pool,w,name+"attn.proj",1024,1024),
          fc1(pool,w,name+"mlp.fc1",1024,4096), fc2(pool,w,name+"mlp.fc2",4096,1024) {
        if (kind!=Kind::Head) {
            ls1 = values(w,name+"ls1.gamma",1024);
            ls2 = values(w,name+"ls2.gamma",1024);
        }
        if (kind==Kind::Decoder) {
            qn = Affine(w,name+"attn.q_norm",64);
            kn = Affine(w,name+"attn.k_norm",64);
        }
    }

    void run(Scratch& s, unsigned count, const float* rope=nullptr,
             KV* cache=nullptr, unsigned past=0) const {
        unsigned rows = count*tokens;
        ln1.norm(s.pool,s.x.data(),s.norm.data(),rows);
        s.linear(qkv,s.norm,s.work,rows);
        auto& kv = cache ? *cache : s.local;
        kv.apply(s.pool,s.work.data(),s.norm.data(),count,past,cache!=nullptr,rope,qn,kn);
        s.linear(proj,s.norm,s.norm,rows,Activation::None,&s.x,&ls1);
        ln2.norm(s.pool,s.norm.data(),s.x.data(),rows);
        s.linear(fc1,s.x,s.work,rows,Activation::Gelu);
        s.linear(fc2,s.work,s.x,rows,Activation::None,&s.norm,&ls2);
    }
};

struct Head {
    Linear project, out;
    std::vector<Block> blocks;

    Head(Pool& pool, Weights& w, const string& name, unsigned channels)
        : project(pool,w,name+".projects",2048,1024),
          out(pool,w,name+".linear_out",1024,channels) {
        for (unsigned i=0; i<5; ++i)
            blocks.emplace_back(pool,w,name+".blocks."+to_string(i)+".",Kind::Head);
    }

    void run(Scratch& s, unsigned count, const float* rope) const {
        s.linear(project,s.joined,s.x,count*tokens);
        for (const auto& block : blocks) block.run(s,count,rope);
        for (unsigned f=0; f<count; ++f)
            out.apply(s.pool,s.packed,s.x.data()+(f*tokens+5)*1024,
                      s.norm.data()+f*patches*out.out,patches);
    }
};

} // namespace cpu

using namespace cpu;

struct Model::Impl {
    unsigned capacity, used = 0;
    Scratch s;
    Linear patch;
    Affine norm;
    Floats pos,rope,registers;
    std::unique_ptr<float[]> history;
    std::vector<Block> encoder, decoder;
    std::vector<KV> cache;
    Head camera, point, confidence;
    Linear conf, residual[6];
    Affine mlp[2], rotation, translation;
    ConvHead conv;

    Impl(Weights& w, unsigned capacity) : capacity(capacity), s(capacity),
        patch(s.pool,w,"encoder.patch_embed.proj",592,1024), norm(w,"encoder.norm",1024),
        pos(tokens*1024), rope(tokens*64), registers(values(w,"register_token",5*1024)),
        history(new float[size_t(capacity)*tokens*1024]),
        camera(s.pool,w,"camera_decoder",512), point(s.pool,w,"point_decoder",1024),
        confidence(s.pool,w,"conf_decoder",1024), conf(s.pool,w,"conf_head.proj",1024,224),
        rotation(w,"camera_head.fc_rot",9,512), translation(w,"camera_head.fc_t",3,512), conv(w) {
        positions(w.get("encoder.pos_embed",1370*1024),w.get("encoder.cls_token",1024),
                  w.get("encoder.register_tokens",4*1024),pos.data(),rope.data());
        for (unsigned i=0; i<24; ++i)
            encoder.emplace_back(s.pool,w,"encoder.blocks."+to_string(i)+".",Kind::Encoder);
        for (unsigned i=0; i<36; ++i) {
            decoder.emplace_back(s.pool,w,"decoder."+to_string(i)+".",Kind::Decoder);
            if (i%2) cache.emplace_back(capacity);
        }
        for (unsigned i=0; i<6; ++i)
            residual[i] = Linear(s.pool,w,"camera_head.res_conv."+to_string(i/3)+".res_conv"+
                                 to_string(i%3+1),512,512);
        for (unsigned i=0; i<2; ++i)
            mlp[i] = Affine(w,"camera_head.more_mlps."+to_string(i*2),512,512);
    }

    void encode(const std::uint8_t* rgb, unsigned count) {
        constexpr float mean[] = {0.485f,0.456f,0.406f}, stddev[] = {0.229f,0.224f,0.225f};
        for (unsigned f=0; f<count; ++f) {
            for (unsigned p=0; p<patches; ++p) {
                float* a = s.work.data()+p*592;
                for (unsigned c=0; c<3; ++c)
                    for (unsigned j=0; j<14; ++j) {
                        unsigned y = (p/16)*14+j, x = (p%16)*14;
                        for (unsigned i=0; i<14; ++i)
                            *a++ = (rgb[3*(y*width+x+i)+c]/255.f-mean[c])/stddev[c];
                    }
                std::fill_n(a,4,0.f);
            }
            auto* dst = s.x.data()+f*tokens*1024;
            std::copy_n(pos.data(),5*1024,dst);
            patch.apply(s.pool,s.packed,s.work.data(),dst+5*1024,patches,
                        Activation::None,pos.data()+5*1024);
            rgb += 3*pixels;
        }
        for (const auto& block : encoder) block.run(s,count);
        norm.norm(s.pool,s.x.data(),s.x.data(),count*tokens);
        for (unsigned f=0; f<count; ++f)
            std::copy(registers.begin(),registers.end(),s.x.data()+f*tokens*1024);
    }

    void decode(unsigned count, bool refine) {
        const unsigned rows = count*tokens, past = refine ? 0 : used*tokens;
        if (refine) std::copy_n(history.get(),rows*1024,s.x.data());
        for (unsigned i=0; i<36; ++i) {
            // As on Metal, refinement starts from the streaming frontend's
            // penultimate decoder features. Never overwrite them on refine.
            if (i==35) {
                if (!refine) std::copy_n(s.x.data(),rows*1024,history.get()+past*1024);
                for (unsigned j=0; j<rows; ++j)
                    std::copy_n(s.x.data()+j*1024,1024,s.joined.data()+j*2048);
            }
            if (i%2) decoder[i].run(s,count,rope.data(),&cache[i/2],past);
            else decoder[i].run(s,count,rope.data());
        }
        for (unsigned j=0; j<rows; ++j)
            std::copy_n(s.x.data()+j*1024,1024,s.joined.data()+j*2048+1024);
    }

    void cameraHead(unsigned count, Prediction* result) {
        camera.run(s,count,rope.data());
        for (unsigned i=0; i<6; i+=3) {
            s.linear(residual[i],s.norm,s.work,count*patches,Activation::Relu);
            s.linear(residual[i+1],s.work,s.x,count*patches,Activation::Relu);
            s.linear(residual[i+2],s.x,s.norm,count*patches,Activation::Relu,&s.norm);
        }
        s.pool.parallel(count,[&](unsigned f) {
            float x[512]{}, y[512], raw[12];
            for (unsigned i=0; i<patches; ++i) {
                const auto* row = s.norm.data()+(f*patches+i)*512;
                for (unsigned j=0; j<512; ++j) x[j] += row[j];
            }
            for (auto& v : x) v /= patches;
            mlp[0].fc(x,y,true);
            mlp[1].fc(y,x,true);
            rotation.fc(x,raw,false);
            translation.fc(x,raw+9,false);
            result[f].camera_pose = pose(raw);
        });
    }

    void denseHeads(unsigned count, Prediction* result) {
        confidence.run(s,count,rope.data());
        s.linear(conf,s.norm,s.work,count*patches);
        for (unsigned f=0; f<count; ++f) {
            auto& logits = result[f].confidence;
            logits.resize(pixels);
            for (unsigned p=0; p<patches; ++p)
                for (unsigned j=0; j<14; ++j)
                    std::copy_n(s.work.data()+(f*patches+p)*224+j*14,14,
                                logits.data()+((p/16)*14+j)*width+(p%16)*14);
        }
        point.run(s,count,rope.data());
        for (unsigned f=0; f<count; ++f) {
            auto& out = result[f];
            out.local_points.resize(3*pixels);
            conv.run(s.pool,s.norm.data()+f*patches*1024,out.local_points.data());
            worldPoints(out);
        }
    }

    std::vector<Prediction> run(const std::uint8_t* rgb, unsigned count, bool posesOnly) {
        s.reserve(count);
        std::vector<Prediction> result(count);
        if (rgb) encode(rgb,count);
        else used = 0; // A failed rebuild invalidates the previous cache.
        decode(count,!rgb);
        cameraHead(count,result.data());
        if (!posesOnly) denseHeads(count,result.data());
        used += count;
        return result;
    }
};

Model::Model(const char* path, unsigned capacity) {
    // Bound both total cache storage and 32-bit activation offsets.
    auto memory = size_t(sysconf(_SC_PHYS_PAGES))*sysconf(_SC_PAGESIZE);
    constexpr size_t cachePerToken = 18*16*(64*sizeof(int)+2*sizeof(float))+1024*sizeof(float);
    if (!capacity || capacity>memory/(cachePerToken*tokens) || capacity>UINT32_MAX/(tokens*4096))
        throw std::invalid_argument("invalid SLAM-Former cache capacity");
    Weights w(path);
    impl = std::make_unique<Impl>(w,capacity);
}

Model::~Model() = default;

std::vector<Prediction> Model::forward(const std::uint8_t* rgb, unsigned count, bool posesOnly) {
    if (!rgb || !count) throw std::invalid_argument("expected one or more RGB frames");
    if (count > impl->capacity-impl->used) throw std::length_error("SLAM-Former cache full");
    return impl->run(rgb,count,posesOnly);
}

std::vector<Prediction> Model::refine(bool posesOnly) {
    if (!impl->used) return {};
    return impl->run(nullptr,impl->used,posesOnly);
}

void Model::reset() noexcept { impl->used = 0; }

} // namespace slamformer
