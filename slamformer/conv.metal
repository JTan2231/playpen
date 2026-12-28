// The point head uses NHWC activations and [dy, dx, in, out] filters.
// A SIMD group accumulates 32 pixels x 32 channels without materializing
// patches, replicated borders, or the two extra view-plane channels.
template<bool Upsample, bool UV>
inline void conv_tile(thread simdgroup_float8x8 (&sum)[4][4],
                      device const half* x, device const half* w, device const half* bias,
                      uint width, uint height, uint ci, uint co, uint3 tile, ushort2 rc) {
    const uint pixel = tile.y * 32 + rc.x;
    const uint channel = tile.x * 32 + rc.y;
    #pragma clang loop unroll(full)
    for (int j = 0; j < 4; ++j) {
        float2 b = float2(*(device const half2*)(bias + channel + 8*j));
        #pragma clang loop unroll(full)
        for (int i = 0; i < 4; ++i) sum[i][j].thread_elements().xy = b;
    }

    // Stride and kernel size are both 2 in the transposed convolution,
    // so an output pixel has just one contributing input pixel.
    for (uint t = 0; t < (Upsample ? 1u : 9u); ++t) {
        device const half* filter = w + (Upsample ? tile.z : t) * (ci + (UV ? 2 : 0)) * co;
        uint src[4];
        #pragma clang loop unroll(full)
        for (int i = 0; i < 4; ++i) {
            uint p = pixel + 8*i;
            int2 pos = int2(p % width, p / width);
            if (!Upsample)
                pos = clamp(pos + int2(t % 3, t / 3) - 1, int2(0), int2(width, height) - 1);
            src[i] = (pos.y * width + pos.x) * ci + rc.y;
            if (UV) {
                float2 uv = ((float2(pos) + 0.5f) / float2(width, height) - 0.5f) * float2(1.6f, 1.2f);
                #pragma clang loop unroll(full)
                for (int j = 0; j < 4; ++j) {
                    device const half* u = filter + ci * co + channel + 8*j;
                    sum[i][j].thread_elements().xy += uv.x * float2(*(device const half2*)u)
                        + uv.y * float2(*(device const half2*)(u + co));
                }
            }
        }
        for (uint k = 0; k < ci; k += 8) {
            simdgroup_half8x8 a[4];
            #pragma clang loop unroll(full)
            for (int i = 0; i < 4; ++i)
                a[i].thread_elements().xy = *(device const half2*)(x + src[i] + k);
            #pragma clang loop unroll(full)
            for (int j = 0; j < 4; ++j) {
                simdgroup_half8x8 b;
                simdgroup_load(b, filter + k * co + tile.x * 32 + 8*j, co);
                #pragma clang loop unroll(full)
                for (int i = 0; i < 4; ++i)
                    simdgroup_multiply_accumulate(sum[i][j], a[i], b, sum[i][j]);
            }
        }
    }
}

template<bool Up>
kernel void conv(device const half* x [[buffer(0)]], device const half* w [[buffer(1)]],
                 device const half* bias [[buffer(2)]], device half* y [[buffer(3)]],
                 constant uint* params [[buffer(4)]], uint3 tile [[threadgroup_position_in_grid]],
                 ushort lane [[thread_index_in_simdgroup]]) {
    ushort2 rc = matrix_rc(lane);
    uint width = params[0], height = params[1], ci = params[2], co = params[3];
    simdgroup_float8x8 sum[4][4];
    conv_tile<Up, Up>(sum, x, w, bias, width, height, ci, co, tile, rc);
    #pragma clang loop unroll(full)
    for (int i = 0; i < 4; ++i) {
        uint p = tile.y * 32 + rc.x + 8*i;
        if (Up) p = (2*(p/width) + tile.z/2) * (width*2) + 2*(p%width) + tile.z%2;
        #pragma clang loop unroll(full)
        for (int j = 0; j < 4; ++j) {
            device half2* dst = (device half2*)(y + p * co + tile.x * 32 + rc.y + 8*j);
            float2 v = sum[i][j].thread_elements().xy;
            if (!Up && params[4]) v += float2(*dst);
            *dst = half2(v);
        }
    }
}

template [[host_name("conv_up")]] kernel void conv<true>(device const half*, device const half*,
    device const half*, device half*, constant uint*, uint3, ushort);
template [[host_name("conv_3x3")]] kernel void conv<false>(device const half*, device const half*,
    device const half*, device half*, constant uint*, uint3, ushort);

// GroupNorm uses either a single group or groups of 32 channels. Divide
// each group into tiles of 2048 values, with four half4 vectors per lane.
inline uint norm_base(uint2 tile, uint tid, uint channels4, uint group4) {
    uint v = tile.x * 512 + tid;
    return (v / group4) * channels4 + tile.y * group4 + (v % group4);
}

inline float2 norm_sum(float2 v, uint tid, threadgroup float2* scratch) {
    v = simd_sum(v);
    if (tid % 32 == 0) scratch[tid / 32] = v;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    return (scratch[0] + scratch[1]) + (scratch[2] + scratch[3]);
}

kernel void conv_moments(device const half4* x [[buffer(0)]], device float2* parts [[buffer(1)]],
                         constant uint* p [[buffer(2)]], uint2 tile [[threadgroup_position_in_grid]],
                         uint tid [[thread_index_in_threadgroup]]) {
    uint base = norm_base(tile, tid, p[0], p[1]), stride = (128 / p[1]) * p[0];
    float4 s = 0, ss = 0;
    for (uint i = 0; i < 4; ++i) {
        float4 v = float4(x[base + i*stride]);
        s += v;
        ss += v*v;
    }
    threadgroup float2 scratch[4];
    float2 sum = norm_sum(float2(dot(s, float4(1)), dot(ss, float4(1))), tid, scratch);
    if (tid == 0) parts[tile.y * p[2] + tile.x] = sum;
}

kernel void conv_norm_relu(device const half4* x [[buffer(0)]], device const float2* parts [[buffer(1)]],
                           device const half4* gamma [[buffer(2)]], device const half4* beta [[buffer(3)]],
                           device half4* y [[buffer(4)]], constant uint* p [[buffer(5)]],
                           uint2 tile [[threadgroup_position_in_grid]], uint tid [[thread_index_in_threadgroup]]) {
    float2 sum = 0;
    for (uint i = tid; i < p[2]; i += 128) sum += parts[tile.y * p[2] + i];
    threadgroup float2 scratch[4];
    float2 m = norm_sum(sum, tid, scratch) / float(p[2] * 2048);
    float inv = rsqrt(max(m.y - m.x*m.x, 0.f) + 1e-5f);
    uint base = norm_base(tile, tid, p[0], p[1]), stride = (128 / p[1]) * p[0];
    float4 scale = inv * float4(gamma[base % p[0]]);
    float4 offset = float4(beta[base % p[0]]) - m.x * scale;
    for (uint i = 0; i < 4; ++i) {
        uint n = base + i * stride;
        y[n] = half4(max(float4(x[n]) * scale + offset, 0.f));
    }
}

kernel void conv_resize(device const half4* x [[buffer(0)]], device half4* y [[buffer(1)]],
                        uint n [[thread_position_in_grid]]) {
    // 128x96 to 224x168, bilinear with align_corners=false.
    uint p = n / 16;
    float2 pos = max((float2(p % 224, p / 224) + 0.5f) * (4.f/7.f) - 0.5f, 0.f);
    uint2 a = uint2(pos), b = min(a + 1, uint2(127, 95));
    float2 f = fract(pos);
    x += n % 16;
    float4 top = mix(float4(x[(a.y*128 + a.x)*16]), float4(x[(a.y*128 + b.x)*16]), f.x);
    float4 bot = mix(float4(x[(b.y*128 + a.x)*16]), float4(x[(b.y*128 + b.x)*16]), f.x);
    y[n] = half4(mix(top, bot, f.y));
}

// Reduce each 32-channel ReLU tile through the two 1x1 projections
// while it is still resident in the SIMD group's registers.
kernel void conv_xyz(device const half* x [[buffer(0)]],
                     device const half* wxy [[buffer(1)]], device const half* bxy [[buffer(2)]],
                     device const half2* projxy [[buffer(3)]], device const half* offsetxy [[buffer(4)]],
                     device const half* wz [[buffer(5)]], device const half* bz [[buffer(6)]],
                     device const half* projz [[buffer(7)]], device const half* offsetz [[buffer(8)]],
                     device packed_float3* xyz [[buffer(9)]],
                     uint3 tile [[threadgroup_position_in_grid]], ushort lane [[thread_index_in_simdgroup]]) {
    ushort2 rc = matrix_rc(lane);
    float3 prediction[4] = {};
    for (uint h = 0; h < 2; ++h) {
        simdgroup_float8x8 sum[4][4];
        conv_tile<false, true>(sum, x, h ? wz : wxy, h ? bz : bxy, 224, 168, 64, 32, tile, rc);
        #pragma clang loop unroll(full)
        for (int i = 0; i < 4; ++i) {
            #pragma clang loop unroll(full)
            for (int j = 0; j < 4; ++j) {
                uint c = rc.y + 8*j;
                float2 v = max(sum[i][j].thread_elements().xy, 0.f);
                if (h) prediction[i].z += dot(v, float2(projz[c], projz[c+1]));
                else prediction[i].xy += v.x * float2(projxy[c]) + v.y * float2(projxy[c+1]);
            }
        }
    }
    for (int i = 0; i < 4; ++i) {
        float3 r = prediction[i];
        r += simd_shuffle_xor(r, 1);
        r += simd_shuffle_xor(r, 8);
        if (rc.y == 0) {
            r += float3(offsetxy[0], offsetxy[1], offsetz[0]);
            float z = exp(min(r.z, 15.f));
            xyz[tile.y * 32 + rc.x + i*8] = packed_float3(r.x*z, r.y*z, z);
        }
    }
}
