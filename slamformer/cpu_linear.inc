// Undo pack.cpp's 8x32 fragment layout. Each of four Metal lanes holds
// four pairs for a given input channel, spaced eight outputs apart.
static inline void unpackRow(const _Float16* tile, unsigned k, float* dst) {
    const auto* row = tile+(k/8)*256+(k%4)*16+(k%8/4)*128;
    auto pairs = _mm512_castsi256_si512(_mm256_loadu_si256(reinterpret_cast<const __m256i*>(row)));
    pairs = _mm512_inserti64x4(pairs,_mm256_loadu_si256(reinterpret_cast<const __m256i*>(row+64)),1);
    pairs = _mm512_permutexvar_epi32(_mm512_setr_epi32(
        0,4,8,12,1,5,9,13,2,6,10,14,3,7,11,15),pairs);
    _mm512_storeu_ps(dst,_mm512_cvtph_ps(_mm512_castsi512_si256(pairs)));
    _mm512_storeu_ps(dst+16,_mm512_cvtph_ps(_mm512_extracti64x4_epi64(pairs,1)));
}

// A VNNI dot product multiplies four unsigned activation bytes by four
// signed weight bytes. Each group of K channels has independent scales
// per token and output. Keep residuals and inter-group sums in FP32.
namespace dense {
constexpr unsigned M = 6, N = 64, K = 256;

struct alignas(64) Input {
    float scale[M], low[M];
    int words[M][K/4];

    void pack(const float* x, unsigned stride, unsigned count, unsigned cols) {
        for (unsigned m=0; m<M; ++m) {
            const float* row = x + std::min(m,count-1)*stride;
            auto lo = _mm512_setzero_ps(), hi = lo;
            for (unsigned k=0; k<cols; k+=16) {
                auto v = _mm512_loadu_ps(row+k);
                lo = _mm512_min_ps(lo,v);
                hi = _mm512_max_ps(hi,v);
            }
            low[m] = _mm512_reduce_min_ps(lo);
            scale[m] = std::max((_mm512_reduce_max_ps(hi)-low[m])/255,1.e-30f);
            auto inv = _mm512_set1_ps(1/scale[m]);
            for (unsigned k=0; k<cols; k+=16) {
                auto q = (_mm512_loadu_ps(row+k)-_mm512_set1_ps(low[m]))*inv;
                _mm_storeu_si128(reinterpret_cast<__m128i*>(words[m]+k/4),
                                 _mm512_cvtepi32_epi8(_mm512_cvtps_epi32(q)));
            }
            if (cols<K) std::fill(words[m]+cols/4,words[m]+K/4,0);
        }
    }
};

struct alignas(64) Panel {
    __m512 scale[4], sum[4];
    __m512i words[K/4][4];

    void pack(const _Float16* src, unsigned in, unsigned cols, unsigned depth) {
        alignas(64) float tile[K][N];
        __m512 peak[4]{};
        for (unsigned k=0; k<depth; ++k) {
            for (unsigned j=0; j<cols; j+=32) unpackRow(src+j*in,k,tile[k]+j);
            if (cols<N) std::fill(tile[k]+cols,tile[k]+N,0.f);
            for (unsigned j=0; j<4; ++j)
                peak[j] = _mm512_max_ps(peak[j],_mm512_abs_ps(_mm512_load_ps(tile[k]+j*16)));
        }
        for (unsigned j=0; j<4; ++j) {
            scale[j] = _mm512_max_ps(peak[j],_mm512_set1_ps(1.e-30f))/_mm512_set1_ps(127);
            auto inv = _mm512_set1_ps(1)/scale[j];
            auto total = _mm512_setzero_si512();
            for (unsigned k=0; k<depth; k+=4) {
                auto word = _mm512_setzero_si512();
                for (int i=3; i>=0; --i) {
                    auto q = _mm512_cvtps_epi32(_mm512_load_ps(tile[k+i]+j*16)*inv);
                    total = _mm512_add_epi32(total,q);
                    word = _mm512_or_si512(_mm512_slli_epi32(word,8),
                                           _mm512_and_si512(q,_mm512_set1_epi32(255)));
                }
                words[k/4][j] = word;
            }
            for (unsigned k=depth; k<K; k+=4) words[k/4][j] = _mm512_setzero_si512();
            sum[j] = _mm512_cvtepi32_ps(total)*scale[j];
        }
    }
};

// Keep all 24 partial sums in registers. The precomputed weight sum
// compensates for the token's offset after the integer dot products.
static inline void product(const Input& x, const Panel& w, float* dst, bool add) {
    // Match the 16 x int32 accumulator type of VPDPBUSD to prevent register spills in GCC.
    __v16si acc[M][4]{};
    for (unsigned k=0; k<K/4; ++k) {
        #pragma GCC unroll 6
        for (unsigned m=0; m<M; ++m) {
            auto a = _mm512_set1_epi32(x.words[m][k]);
            for (unsigned j=0; j<4; ++j)
                acc[m][j] = (__v16si)_mm512_dpbusd_epi32((__m512i)acc[m][j],a,w.words[k][j]);
        }
    }
    #pragma GCC unroll 6
    for (unsigned m=0; m<M; ++m)
        for (unsigned j=0; j<4; ++j) {
            auto* d = dst+m*N+j*16;
            auto v = _mm512_cvtepi32_ps((__m512i)acc[m][j])*w.scale[j];
            auto sum = add ? _mm512_load_ps(d) : _mm512_setzero_ps();
            sum = _mm512_fmadd_ps(_mm512_set1_ps(x.low[m]),w.sum[j],sum);
            _mm512_store_ps(d,_mm512_fmadd_ps(_mm512_set1_ps(x.scale[m]),v,sum));
        }
}
} // namespace dense

using Packed = std::vector<dense::Input>;

struct Linear {
    unsigned in, out, groups, panels;
    Floats bias;
    std::unique_ptr<dense::Panel[]> weights;

    Linear() = default;
    Linear(Pool& pool, Weights& w, const string& name, unsigned in, unsigned out)
        : in(in), out(out), groups((in+dense::K-1)/dense::K), panels((out+dense::N-1)/dense::N),
          bias(values(w,name+".bias",out)), weights(new dense::Panel[groups*panels]) {
        using namespace dense;
        const auto* src = w.get(name+".weight",in*out);
        pool.parallel(groups*panels,[&](unsigned i) {
            unsigned col = i/groups*N, k = i%groups*K;
            weights[i].pack(src+col*in+k*32,in,std::min(N,out-col),std::min(K,in-k));
        });
    }

    void apply(Pool& pool, Packed& packed, const float* x, float* y, unsigned rows,
               Activation act=Activation::None, const float* skip=nullptr, const float* scale=nullptr) const {
        using namespace dense;
        // Pack all rows before writing any results so a projection can
        // replace its input in place, even when split across workers.
        unsigned tiles = (rows+M-1)/M;
        if (packed.size()<tiles*groups) packed.resize(tiles*groups);
        pool.parallel(tiles,[&](unsigned t) {
            for (unsigned g=0; g<groups; ++g)
                packed[g*tiles+t].pack(x+t*M*in+g*K,in,std::min(M,rows-t*M),std::min(K,in-g*K));
        });

        // A panel and its working sums fit together in L1. Eleven tiles
        // divide the 197 tokens of a single frame almost exactly in three.
        constexpr unsigned block = 11;
        pool.parallel(panels*((tiles+block-1)/block),[&](unsigned i) {
            unsigned first = i/panels*block, j = i%panels*N;
            unsigned size = std::min(block,tiles-first);
            alignas(64) float sum[block*M*N];
            for (unsigned g=0; g<groups; ++g) {
                const auto& w = weights[i%panels*groups+g];
                for (unsigned t=0; t<size; ++t)
                    product(packed[g*tiles+first+t],w,sum+t*M*N,g!=0);
            }
            for (unsigned m=0; m<std::min(size*M,rows-first*M); ++m) {
                for (unsigned n=0; n<std::min(N,out-j); n+=16) {
                    unsigned offset = (first*M+m)*out+j+n;
                    auto v = _mm512_load_ps(sum+m*N+n)+_mm512_loadu_ps(bias.data()+j+n);
                    if (act==Activation::Gelu) v = gelu(v);
                    if (act==Activation::Relu) v = _mm512_max_ps(v,_mm512_setzero_ps());
                    if (scale) v *= _mm512_loadu_ps(scale+j+n);
                    if (skip) v += _mm512_loadu_ps(skip+offset);
                    _mm512_storeu_ps(y+offset,v);
                }
            }
        });
    }
};
