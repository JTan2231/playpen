// One SIMD group keeps 16 x 64 Q and O in registers and streams 32 keys
// at a time. The z axis separates images in frame-local attention.
kernel void flash(device const half* q [[buffer(0)]],
                  device const half* k [[buffer(1)]],
                  device const half* v [[buffer(2)]],
                  device half* out [[buffer(3)]],
                  constant uint* params [[buffer(4)]],
                  uint3 group [[threadgroup_position_in_grid]],
                  ushort sg [[simdgroup_index_in_threadgroup]],
                  ushort lane [[thread_index_in_simdgroup]]) {
    const uint nq = params[0], nk = params[1], pitch = params[2];
    const uint first = group.x*32 + sg*16;
    if (first >= nq) return;
    const uint head = group.y, offset = group.z*nq;
    q += (offset + first)*1024 + head*64;
    out += (offset + first)*1024 + head*64;
    k += (head*pitch + offset)*64;
    v += (head*pitch + offset)*64;

    // Apple GPU 8x8 fragments hold two adjacent elements per lane.
    // XOR 1 and 8 span all four lanes belonging to the same row.
    const uint row = matrix_rc(lane).x, col = matrix_rc(lane).y;
    constexpr float scale = 1.44269504089f / 8; // log2(e) / sqrt(head width)
    constexpr float masked = -1.0e30f;
    float peak[2] = {masked, masked}, denom[2] = {};
    simdgroup_half8x8 query[2][8];
    simdgroup_float8x8 acc[2][8];
    #pragma clang loop unroll(full)
    for (int i = 0; i < 2; ++i) {
        const uint r = min(i*8 + row, nq - first - 1);
        #pragma clang loop unroll(full)
        for (int d = 0; d < 8; ++d) {
            query[i][d].thread_elements().xy = *(device const half2*)(q + r*1024 + d*8 + col);
            acc[i][d] = make_filled_simdgroup_matrix<float,8,8>(0.f);
        }
    }
    for (uint base = 0; base < nk; base += 32) {
        simdgroup_float8x8 score[2][4];
        #pragma clang loop unroll(full)
        for (int j = 0; j < 4; ++j) {
            score[0][j] = score[1][j] = make_filled_simdgroup_matrix<float,8,8>(0.f);
            #pragma clang loop unroll(full)
            for (int d = 0; d < 8; ++d) {
                simdgroup_half8x8 key;
                simdgroup_load(key, k + (base + j*8)*64 + d*8, 64, ulong2(0), true);
                simdgroup_multiply_accumulate(score[0][j], query[0][d], key, score[0][j]);
                simdgroup_multiply_accumulate(score[1][j], query[1][d], key, score[1][j]);
            }
        }
        simdgroup_half8x8 prob[2][4];
        #pragma clang loop unroll(full)
        for (int i = 0; i < 2; ++i) {
            float2 x[4], hi = masked;
            #pragma clang loop unroll(full)
            for (int j = 0; j < 4; ++j) {
                x[j] = score[i][j].thread_elements().xy * scale;
                if (base + 32 > nk) {
                    const uint c = base + j*8 + col;
                    x[j] = select(float2(masked), x[j], uint2(c,c+1) < nk);
                }
                hi = max(hi, x[j]);
            }
            float next = max(max(hi.x,hi.y), peak[i]);
            next = max(next, simd_shuffle_xor(next, 1));
            next = max(next, simd_shuffle_xor(next, 8));
            const float rescale = exp2(peak[i] - next);
            peak[i] = next;
            float2 sum = 0.f;
            #pragma clang loop unroll(full)
            for (int j = 0; j < 4; ++j) {
                const float2 p = exp2(x[j] - next);
                prob[i][j].thread_elements().xy = half2(p);
                sum += p;
            }
            float s = sum.x + sum.y;
            s += simd_shuffle_xor(s, 1);
            s += simd_shuffle_xor(s, 8);
            denom[i] = denom[i]*rescale + s;
            #pragma clang loop unroll(full)
            for (int d = 0; d < 8; ++d)
                acc[i][d].thread_elements().xy *= rescale;
        }

        #pragma clang loop unroll(full)
        for (int j = 0; j < 4; ++j) {
            // Avoid 0 * NaN from uninitialized padding on the last V tile.
            const uint r = min(base + j*8 + row, nk-1);
            #pragma clang loop unroll(full)
            for (int d = 0; d < 8; ++d) {
                simdgroup_half8x8 value;
                value.thread_elements().xy = *(device const half2*)(v + r*64 + d*8 + col);
                simdgroup_multiply_accumulate(acc[0][d], prob[0][j], value, acc[0][d]);
                simdgroup_multiply_accumulate(acc[1][d], prob[1][j], value, acc[1][d]);
            }
        }
    }

    #pragma clang loop unroll(full)
    for (int i = 0; i < 2; ++i) {
        const uint r = i*8 + row;
        if (first + r >= nq) continue;
        const float inv = 1.f / denom[i];
        #pragma clang loop unroll(full)
        for (int d = 0; d < 8; ++d)
            *(device half2*)(out + r*1024 + d*8 + col) = half2(acc[i][d].thread_elements().xy * inv);
    }
}
