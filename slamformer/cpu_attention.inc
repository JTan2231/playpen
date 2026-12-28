// Each head caches signed 16-bit K and V, packed once into dot-product
// pairs. K is transposed in 64-token tiles, V interleaves consecutive rows.
struct KV {
    // Global layers append to one continuous sequence. Frame-local layers
    // need independent padding so consecutive frames never share a tile.
    explicit KV(unsigned capacity, bool local=false)
        : pitch(local ? capacity*aligned(tokens) : aligned(capacity*tokens)),
          data(new int[size_t(pitch)*16*64]), scales(new float[size_t(pitch)*16*2]) {}

    void apply(Pool& pool, const float* qkv, float* out, unsigned count,
               unsigned past, bool global, const float* rope,
               const Affine& qn, const Affine& kn) {
        const unsigned nq = global ? count*tokens : tokens;
        const unsigned groups = global ? 1 : count, stride = aligned(nq);
        const unsigned first = past/64, tiles = (past+nq+63)/64-first;
        pool.parallel(16*tiles*groups,[&](unsigned task) {
            unsigned h = task/tiles%16, frame = task/tiles/16;
            unsigned start = (first+task%tiles)*64;
            size_t index = size_t(h)*pitch + frame*stride + start;
            int* k = data.get() + index*32;
            int* v = k + size_t(pitch)*16*32;
            float* ks = scales.get()+index;
            float* vs = ks+size_t(pitch)*16;
            unsigned end = std::min(64u,nq+past-start);
            if (end<64) {
                std::fill_n(k,2048,0);
                std::fill_n(v,2048,0);
                std::fill_n(ks,64,0.f);
                std::fill_n(vs,64,0.f);
            }
            for (unsigned t=std::max(start,past)-start; t<end; ++t) {
                unsigned i = frame*nq + start+t-past;
                const float* cs = rope ? rope + i%tokens*64 : nullptr;
                const float* x = qkv + size_t(i)*3072 + h*64;
                __m512 q[4], a[4], b[4];
                transform(x,q,cs,qn);
                transform(x+1024,a,cs,kn);
                for (unsigned d=0; d<4; ++d) {
                    _mm512_storeu_ps(out+size_t(i)*1024+h*64+d*16, q[d]);
                    b[d] = _mm512_loadu_ps(x+2048+d*16);
                }
                ks[t] = step(a,5792);
                vs[t] = step(b,2047);
                auto sa = _mm512_set1_ps(1/ks[t]), sb = _mm512_set1_ps(1/vs[t]);
                auto offset = _mm512_slli_epi32(_mm512_setr_epi32(
                    0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15),6);
                for (unsigned d=0; d<4; ++d) {
                    auto av = _mm512_cvtepi32_epi16(_mm512_cvtps_epi32(a[d]*sa));
                    _mm512_mask_i32scatter_epi32(k+t+d*8*64,0xff,offset,_mm512_castsi256_si512(av),4);
                    auto bv = _mm512_cvtps_epi32(b[d]*sb);
                    _mm512_mask_storeu_epi16(v+t/2*64+d*16, t%2 ? 0xaaaaaaaa : 0x55555555,
                                             t%2 ? _mm512_slli_epi32(bv,16) : bv);
                }
            }
        });

        const unsigned blocks = (nq+queries-1)/queries;
        pool.parallel(16*blocks*groups,[&](unsigned task) {
            unsigned h = task/blocks%16, frame = task/blocks/16;
            unsigned start = (task%blocks)*queries;
            size_t index = size_t(h)*pitch + frame*stride;
            const int* k = data.get()+index*32;
            const float* ks = scales.get()+index;
            attend(k,k+size_t(pitch)*16*32,ks,ks+size_t(pitch)*16,nq+past,
                   out+size_t(frame*nq+start)*1024+h*64,std::min(queries,nq-start));
        });
    }

private:
    static unsigned aligned(unsigned n) { return (n+63)&~63u; }
    unsigned pitch;
    std::unique_ptr<int[]> data;
    std::unique_ptr<float[]> scales;
    static constexpr unsigned rows = 6, queries = 198, keys = 512;

    // 64 * 5792^2 fits in signed int32 even at full-scale Q and K.
    static float step(const __m512 (&x)[4], float limit) {
        __m512 m = _mm512_max_ps(_mm512_abs_ps(x[0]),_mm512_abs_ps(x[1]));
        __m512 n = _mm512_max_ps(_mm512_abs_ps(x[2]),_mm512_abs_ps(x[3]));
        return std::max(1.e-20f,_mm512_reduce_max_ps(_mm512_max_ps(m,n)))/limit;
    }

    static void transform(const float* x, __m512 (&a)[4], const float* cs, const Affine& norm) {
        for (unsigned i=0; i<4; ++i) a[i] = _mm512_loadu_ps(x+16*i);
        if (!norm.w.empty()) {
            float mean = _mm512_reduce_add_ps((a[0]+a[1])+(a[2]+a[3]))/64;
            for (auto& v : a) v -= _mm512_set1_ps(mean);
            __m512 squares = (a[0]*a[0]+a[1]*a[1]) + (a[2]*a[2]+a[3]*a[3]);
            float inv = 1/std::sqrt(_mm512_reduce_add_ps(squares)/64+1.e-5f);
            for (unsigned i=0; i<4; ++i)
                a[i] = a[i]*_mm512_set1_ps(inv)*_mm512_loadu_ps(norm.w.data()+16*i)
                     + _mm512_loadu_ps(norm.b.data()+16*i);
        }
        if (!cs) return;
        // RoPE pairs the two halves of each 32-component spatial axis.
        for (unsigned i=0; i<4; i+=2) {
            __m512 lo = _mm512_loadu_ps(cs+16*i), hi = _mm512_loadu_ps(cs+16*i+16);
            __m512 c = _mm512_permutex2var_ps(lo,_mm512_setr_epi32(
                0,2,4,6,8,10,12,14,16,18,20,22,24,26,28,30),hi);
            __m512 s = _mm512_permutex2var_ps(lo,_mm512_setr_epi32(
                1,3,5,7,9,11,13,15,17,19,21,23,25,27,29,31),hi);
            __m512 t = a[i];
            a[i] = c*t - s*a[i+1];
            a[i+1] = s*t + c*a[i+1];
        }
    }

    // Both QK' and PV keep a 6 x 64 tile in 24 vector accumulators.
    template<bool pv>
    static void multiply(const int* a, const int* b, int* dst, unsigned n) {
        constexpr unsigned as = pv ? keys/2 : 32, ds = pv ? 64 : keys;
        // Match VPDPWSSD's 16 x int32 accumulator type to avoid GCC spills.
        __v16si sums[rows][4]{};
        for (unsigned d=0; d<n; ++d) {
            __m512i w[4];
            for (unsigned j=0; j<4; ++j) w[j] = _mm512_loadu_si512(b+64*d+16*j);
            #pragma GCC unroll 6
            for (unsigned i=0; i<rows; ++i) {
                __m512i t = _mm512_set1_epi32(a[i*as+d]);
                for (unsigned j=0; j<4; ++j)
                    sums[i][j] = (__v16si)_mm512_dpwssd_epi32((__m512i)sums[i][j],t,w[j]);
            }
        }
        for (unsigned i=0; i<rows; ++i)
            for (unsigned j=0; j<4; ++j) _mm512_store_si512(dst+i*ds+j*16,(__m512i)sums[i][j]);
    }

    static void attend(const int* k, const int* v, const float* ks, const float* vs,
                       unsigned nk, float* out, unsigned nq) {
        alignas(64) int query[queries*32]{}, score[rows*keys], prob[rows*keys/2]{}, value[rows*64];
        alignas(64) float acc[queries*64]{}, p[keys];
        float peak[queries], denom[queries]{}, qs[queries], ps[rows];
        std::fill_n(peak,nq,-1.e30f);
        for (unsigned i=0; i<nq; ++i) {
            __m512 q[4];
            for (unsigned d=0; d<4; ++d) q[d] = _mm512_loadu_ps(out+i*1024+d*16);
            float s = step(q,5792);
            qs[i] = s/8;
            for (unsigned d=0; d<4; ++d)
                _mm256_storeu_si256(reinterpret_cast<__m256i*>(query+i*32+d*8),
                    _mm512_cvtepi32_epi16(_mm512_cvtps_epi32(q[d]*_mm512_set1_ps(1/s))));
        }

        // Online softmax only needs a tile of scores. When the running
        // maximum rises, rescale both the denominator and accumulated PV.
        for (unsigned base=0; base<nk; base+=keys) {
            const unsigned n = std::min(keys,nk-base);
            for (unsigned i=0; i<nq; i+=rows) {
                for (unsigned j=0; j<n; j+=64)
                    multiply<false>(query+i*32,k+size_t(base+j)*32,score+j,32);
                const unsigned nr = std::min(rows,nq-i);
                for (unsigned r=0; r<nr; ++r) {
                    __m512 high = _mm512_set1_ps(peak[i+r]);
                    for (unsigned j=0; j<n; j+=16) {
                        __m512 dot = _mm512_cvtepi32_ps(_mm512_load_si512(score+r*keys+j));
                        __m512 z = dot*_mm512_set1_ps(qs[i+r])*_mm512_loadu_ps(ks+base+j);
                        if (j+16>n)
                            z = _mm512_mask_mov_ps(_mm512_set1_ps(-1.e30f),(1u<<(n-j))-1,z);
                        _mm512_store_ps(p+j,z);
                        high = _mm512_max_ps(high,z);
                    }
                    float next = _mm512_reduce_max_ps(high);
                    if (base && next>peak[i+r]) {
                        float factor = std::exp(peak[i+r]-next);
                        denom[i+r] *= factor;
                        for (unsigned d=0; d<64; d+=16) {
                            float* y = acc+(i+r)*64+d;
                            _mm512_store_ps(y,_mm512_load_ps(y)*_mm512_set1_ps(factor));
                        }
                    }
                    peak[i+r] = next;
                    __m512 sum = _mm512_setzero_ps(), mass = sum, top = sum;
                    for (unsigned j=0; j<n; j+=16) {
                        __m512 weight = exp_ps(_mm512_load_ps(p+j)-_mm512_set1_ps(next));
                        sum += weight;
                        weight *= _mm512_loadu_ps(vs+base+j);
                        mass += weight;
                        top = _mm512_max_ps(top,weight);
                        _mm512_store_ps(p+j,weight);
                    }
                    denom[i+r] += _mm512_reduce_add_ps(sum);
                    // Fold each V row's scale into its probability. Bound
                    // both individual words and the total rounded mass:
                    // (1040000 + 512/2) * 2047 < INT32_MAX.
                    ps[r] = std::max({1.e-30f,_mm512_reduce_max_ps(top)/32767,
                                      _mm512_reduce_add_ps(mass)/1040000});
                    auto scale = _mm512_set1_ps(1/ps[r]);
                    for (unsigned j=0; j<n; j+=16)
                        _mm256_storeu_si256(reinterpret_cast<__m256i*>(prob+(r*keys+j)/2),
                            _mm512_cvtepi32_epi16(_mm512_cvtps_epi32(_mm512_load_ps(p+j)*scale)));
                }
                multiply<true>(prob,v+size_t(base)*32,value,(n+1)/2);
                for (unsigned r=0; r<nr; ++r)
                    for (unsigned d=0; d<64; d+=16) {
                        float* y = acc+(i+r)*64+d;
                        auto t = _mm512_cvtepi32_ps(_mm512_load_si512(value+r*64+d));
                        _mm512_store_ps(y,_mm512_load_ps(y)+t*_mm512_set1_ps(ps[r]));
                    }
            }
        }
        for (unsigned i=0; i<nq; ++i) {
            __m512 inv = _mm512_set1_ps(1/denom[i]);
            for (unsigned d=0; d<64; d+=16)
                _mm512_storeu_ps(out+i*1024+d,_mm512_load_ps(acc+i*64+d)*inv);
        }
    }
};
