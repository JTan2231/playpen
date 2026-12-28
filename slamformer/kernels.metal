#include <metal_stdlib>
#include <metal_simdgroup_matrix>
using namespace metal;

// A lane owns two adjacent columns of an Apple GPU 8x8 fragment.
static inline ushort2 matrix_rc(ushort lane) {
    return ushort2(((lane >> 1) & 3) | ((lane >> 2) & 4),
                   ((lane & 1) << 1) | ((lane >> 1) & 4));
}

#include "attention.metal"

// One SIMD group keeps a 32x32 tile in registers. The packed weights
// supply four pairs per lane with no transpose or threadgroup barriers.
template<ushort M>
inline void dense(device const half* x, device const half* w,
                  device const half2* bias, device half2* y,
                  device const half2* skip, device const half2* scale,
                  constant uint* p, uint2 group, ushort lane) {
    const uint in = p[0], out = p[1], flags = p[2];
    const uint row = group.x*32, col = group.y*32;
    x += row*in;
    w += col*in+lane*8;
    simdgroup_float8x8 acc[M/8][4];
    #pragma clang loop unroll(full)
    for (ushort i=0; i<M/8; ++i)
        for (ushort j=0; j<4; ++j)
            acc[i][j] = make_filled_simdgroup_matrix<float,8,8>(0.f);
    #pragma clang loop unroll_count(2)
    for (uint k=0; k<in; k+=8) {
        simdgroup_half8x8 av[M/8], bv[4];
        device const half2* tile = (device const half2*)(w+k*32);
        #pragma clang loop unroll(full)
        for (ushort i=0; i<4; ++i) {
            if (i<M/8) simdgroup_load(av[i], x+i*8*in+k, in);
            bv[i].thread_elements().xy = tile[i];
        }
        #pragma clang loop unroll(full)
        for (ushort i=0; i<M/8; ++i)
            for (ushort j=0; j<4; ++j)
                simdgroup_multiply_accumulate(acc[i][j], av[i], bv[j], acc[i][j]);
    }

    ushort2 rc = matrix_rc(lane);
    #pragma clang loop unroll(full)
    for (ushort j=0; j<4; ++j) {
        uint c = (col+j*8+rc.y)/2;
        float2 offset = float2(bias[c]);
        float2 gamma = (flags & 8) ? float2(scale[c]) : 1.f;
        #pragma clang loop unroll(full)
        for (ushort i=0; i<M/8; ++i) {
            uint index = (row+i*8+rc.x)*(out/2)+c;
            float2 f = acc[i][j].thread_elements().xy + offset;
            if (flags & 1) f = max(f, 0.f);
            if (flags & 2) {
                // GELU. Evaluate the smaller normal tail directly (A&S 26.2.17).
                float2 t = 1.f / (1.f + 0.2316419f*abs(f));
                float2 tail = 0.39894228f*exp(-0.5f*f*f)*t*
                    (0.319381530f+t*(-0.356563782f+t*(1.781477937f+
                    t*(-1.821255978f+t*1.330274429f))));
                f *= select(tail,1.f-tail,f>0.f);
            }
            if (flags & 4) f = f*gamma + float2(skip[index]);
            y[index] = half2(f);
        }
    }
}

kernel void linear(device const half* x, device const half* w, device const half2* bias,
                   device half2* y, device const half2* skip, device const half2* scale,
                   constant uint* p, uint2 g [[threadgroup_position_in_grid]],
                   ushort lane [[thread_index_in_simdgroup]]) {
    // 197 tokens per image. Use just one row fragment for the final five.
    if (p[3] - g.x*32 <= 8) dense<8>(x,w,bias,y,skip,scale,p,g,lane);
    else dense<32>(x,w,bias,y,skip,scale,p,g,lane);
}

// RGB8 -> channel-major 14x14 patches, padded to the K tile.
kernel void patchify(device const uchar* rgb, device half* patches,
                     uint i [[thread_position_in_grid]]) {
    uint patch = i / 592, f = i % 592;
    uint channel = f / 196, pixel = f % 196;
    uint x = (patch%16)*14 + pixel%14, y = (patch/16)*14 + pixel/14;
    constexpr float3 mean(0.485f,0.456f,0.406f), std(0.229f,0.224f,0.225f);
    patches[i] = f < 588 ? half((float(rgb[3*(224*y+x)+channel])/255.f-mean[channel])/std[channel]) : 0.h;
}

kernel void copy_tokens(device const half4* src, device half4* dst, uint i [[thread_position_in_grid]]) {
    dst[i] = src[i];
}

kernel void join_tokens(device const half4* a, device const half4* b, device half4* dst,
                        uint i [[thread_position_in_grid]]) {
    uint j = (i/256)*512+i%256;
    dst[j] = a[i];
    dst[j+256] = b[i];
}

kernel void layer_norm(device const half4* x, device const half4* weight, device const half4* bias,
                       device half4* y, uint row [[threadgroup_position_in_grid]],
                       ushort lane [[thread_index_in_simdgroup]], ushort sg [[simdgroup_index_in_threadgroup]],
                       ushort t [[thread_index_in_threadgroup]]) {
    threadgroup float sums[4];
    uint i = row*256+t;
    float4 a = float4(x[i]), b = float4(x[i+128]);
    float s = simd_sum(dot(a+b, float4(1)));
    if (!lane) sums[sg] = s;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    float m = (sums[0]+sums[1]+sums[2]+sums[3])/1024;
    a -= m;
    b -= m;
    s = simd_sum(dot(a,a)+dot(b,b));
    threadgroup_barrier(mem_flags::mem_threadgroup);
    if (!lane) sums[sg] = s;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    float inv = rsqrt((sums[0]+sums[1]+sums[2]+sums[3])/1024 + 1.e-6f);
    y[i] = half4(a*inv*float4(weight[t]) + float4(bias[t]));
    y[i+128] = half4(b*inv*float4(weight[t+128]) + float4(bias[t+128]));
}

inline float2 qk_norm(float2 x, device const half* w, device const half* b, uint i) {
    x -= simd_sum(x.x+x.y)/64;
    x *= rsqrt(simd_sum(dot(x,x))/64 + 1.e-5f);
    return x*float2(w[i],w[i+16]) + float2(b[i],b[i+16]);
}

// One SIMD group per head and token. Normalize and rotate Q and K in
// registers, writing the new KV slice directly into its final location.
kernel void split_qkv(device const half* x, device half* q, device half* k, device half* v,
                      device const half* qw, device const half* qb, device const half* kw,
                      device const half* kb, device const float2* rope, constant uint* params,
                      uint id [[thread_position_in_grid]], ushort lane [[thread_index_in_simdgroup]]) {
    uint token = id/512, head = id/32%16, i = lane + (lane & 16);
    uint mode = params[0], pitch = params[1], start = params[2];
    x += token*3072 + head*64;
    float2 a(x[i],x[i+16]), b(x[1024+i],x[1040+i]);
    if (mode == 2) {
        a = qk_norm(a,qw,qb,i);
        b = qk_norm(b,kw,kb,i);
    }
    if (mode) {
        float2 cs = rope[(token%197)*32+lane];
        a = cs.x*a + cs.y*float2(-a.y,a.x);
        b = cs.x*b + cs.y*float2(-b.y,b.x);
    }
    q += token*1024+head*64;
    uint dest = (head*pitch + start+token)*64;
    q[i] = half(a.x); q[i+16] = half(a.y);
    k[dest+i] = half(b.x); k[dest+i+16] = half(b.y);
    *(device half2*)(v+dest+2*lane) = *(device const half2*)(x+2048+2*lane);
}

// Pool over the 192 image patches. The small camera MLP uses float between
// layers to retain precision in the final translation and orientation.
kernel void pool_camera(device const half* x, device float* out, uint c [[thread_position_in_grid]]) {
    float sum = 0.f;
    for (uint i=0; i<192; ++i) sum += float(x[512*i+c]);
    out[c] = sum/192;
}

kernel void camera_fc(device const float4* x, device const half4* w, device const half* b,
                      device float* out, constant uint* relu, uint id [[thread_position_in_grid]],
                      ushort lane [[thread_index_in_simdgroup]]) {
    uint i = id/32;
    float sum = 0.f;
    for (uint j=lane; j<128; j+=32)
        sum += dot(x[j], float4(w[i*128+j]));
    sum = simd_sum(sum) + float(b[i]);
    if (!lane) out[i] = *relu ? max(sum,0.f) : sum;
}

kernel void unshuffle_conf(device const half* logits, device float* out,
                           uint i [[thread_position_in_grid]]) {
    uint y = i/224, x = i%224;
    out[i] = float(logits[(y/14*16+x/14)*224 + y%14*14+x%14]);
}

#include "conv.metal"
