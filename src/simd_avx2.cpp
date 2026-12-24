/**
 * @file simd_avx2.cpp
 * @brief AVX2/FMA kernels. The only translation unit compiled with AVX2 code
 *        generation, and only ever entered after a runtime CPU check.
 *
 * With ENABLE_SIMD the build compiles THIS file with -mavx2 -mfma (GCC/Clang)
 * or /arch:AVX2 (MSVC) and everything else for the compiler's baseline
 * x86-64 instruction set, so the program starts — and runs its scalar paths —
 * on any x86-64 CPU. The kernels below are reached only through the
 * dispatchers in src/simd_helpers.cpp, which call them when
 * gw::simd::avx2Available() says the CPU and the operating system support
 * AVX2 and FMA.
 *
 * Keep this file free of code shared with other translation units: it
 * includes <cstddef> and <immintrin.h> and nothing else. An inline function
 * or template instantiated here would be emitted with VEX encodings, and the
 * linker keeps ONE copy of each such function for the whole program — possibly
 * this one — which would put AVX instructions into baseline code that runs
 * without the check.
 */
#include <cstddef>
#include <cstdint>
#include <immintrin.h>

namespace gw {
namespace simd {
namespace detail {

void distSquaredAvx2(float r_re, float r_im, const float* s_i,
                     const float* s_q, float* d_out, std::size_t n) {
    const __m256 r_re_v = _mm256_set1_ps(r_re);
    const __m256 r_im_v = _mm256_set1_ps(r_im);
    std::size_t i = 0;
    for (; i + 8 <= n; i += 8) {
        const __m256 dr = _mm256_sub_ps(r_re_v, _mm256_loadu_ps(s_i + i));
        const __m256 dq = _mm256_sub_ps(r_im_v, _mm256_loadu_ps(s_q + i));
        _mm256_storeu_ps(d_out + i, _mm256_fmadd_ps(dr, dr, _mm256_mul_ps(dq, dq)));
    }
    for (; i < n; ++i) {
        const float dr = r_re - s_i[i];
        const float dq = r_im - s_q[i];
        d_out[i] = dr * dr + dq * dq;
    }
    // Leave the upper YMM halves clean for the SSE code the caller returns
    // to (avoids the AVX-SSE transition penalty whatever the compiler does).
    _mm256_zeroupper();
}

void stockhamPassAvx2(const float* cr, const float* ci, float* dr, float* di,
                      const float* twr, const float* twi, std::size_t M,
                      std::size_t n, std::size_t s) {
    const std::size_t m = n / 2, stride = M / n;
    if (s == 1) {
        // Eight starts of p at a time, the sum and the twiddled difference
        // interleaved on the way out.
        for (std::size_t p = 0; p < m; p += 8) {
            const __m256 wr = _mm256_loadu_ps(twr + p), wi = _mm256_loadu_ps(twi + p);
            const __m256 a_r = _mm256_loadu_ps(cr + p), a_i = _mm256_loadu_ps(ci + p);
            const __m256 b_r = _mm256_loadu_ps(cr + p + m), b_i = _mm256_loadu_ps(ci + p + m);
            const __m256 tr = _mm256_sub_ps(a_r, b_r), ti = _mm256_sub_ps(a_i, b_i);
            const __m256 sr = _mm256_add_ps(a_r, b_r), si = _mm256_add_ps(a_i, b_i);
            const __m256 d_r = _mm256_fmsub_ps(tr, wr, _mm256_mul_ps(ti, wi));
            const __m256 d_i = _mm256_fmadd_ps(tr, wi, _mm256_mul_ps(ti, wr));
            const __m256 lr = _mm256_unpacklo_ps(sr, d_r), hr = _mm256_unpackhi_ps(sr, d_r);
            const __m256 li = _mm256_unpacklo_ps(si, d_i), hi = _mm256_unpackhi_ps(si, d_i);
            _mm256_storeu_ps(dr + 2 * p, _mm256_permute2f128_ps(lr, hr, 0x20));
            _mm256_storeu_ps(dr + 2 * p + 8, _mm256_permute2f128_ps(lr, hr, 0x31));
            _mm256_storeu_ps(di + 2 * p, _mm256_permute2f128_ps(li, hi, 0x20));
            _mm256_storeu_ps(di + 2 * p + 8, _mm256_permute2f128_ps(li, hi, 0x31));
        }
        _mm256_zeroupper();
        return;
    }
    if (s == 2) {
        // Four starts of p at a time (two samples each).
        for (std::size_t p = 0; p < m; p += 4) {
            const float* w_r = twr + p * stride;
            const float* w_i = twi + p * stride;
            const __m256 wr = _mm256_setr_ps(w_r[0], w_r[0], w_r[stride], w_r[stride], w_r[2 * stride], w_r[2 * stride],
                                             w_r[3 * stride], w_r[3 * stride]);
            const __m256 wi = _mm256_setr_ps(w_i[0], w_i[0], w_i[stride], w_i[stride], w_i[2 * stride], w_i[2 * stride],
                                             w_i[3 * stride], w_i[3 * stride]);
            const __m256 a_r = _mm256_loadu_ps(cr + 2 * p), a_i = _mm256_loadu_ps(ci + 2 * p);
            const __m256 b_r = _mm256_loadu_ps(cr + 2 * (p + m)), b_i = _mm256_loadu_ps(ci + 2 * (p + m));
            const __m256 tr = _mm256_sub_ps(a_r, b_r), ti = _mm256_sub_ps(a_i, b_i);
            const __m256d sr = _mm256_castps_pd(_mm256_add_ps(a_r, b_r)), si = _mm256_castps_pd(_mm256_add_ps(a_i, b_i));
            const __m256d d_r = _mm256_castps_pd(_mm256_fmsub_ps(tr, wr, _mm256_mul_ps(ti, wi)));
            const __m256d d_i = _mm256_castps_pd(_mm256_fmadd_ps(tr, wi, _mm256_mul_ps(ti, wr)));
            const __m256 lr = _mm256_castpd_ps(_mm256_unpacklo_pd(sr, d_r)), hr = _mm256_castpd_ps(_mm256_unpackhi_pd(sr, d_r));
            const __m256 li = _mm256_castpd_ps(_mm256_unpacklo_pd(si, d_i)), hi = _mm256_castpd_ps(_mm256_unpackhi_pd(si, d_i));
            _mm256_storeu_ps(dr + 4 * p, _mm256_permute2f128_ps(lr, hr, 0x20));
            _mm256_storeu_ps(dr + 4 * p + 8, _mm256_permute2f128_ps(lr, hr, 0x31));
            _mm256_storeu_ps(di + 4 * p, _mm256_permute2f128_ps(li, hi, 0x20));
            _mm256_storeu_ps(di + 4 * p + 8, _mm256_permute2f128_ps(li, hi, 0x31));
        }
        _mm256_zeroupper();
        return;
    }
    if (s == 4) {
        // Two starts of p at a time (four samples each).
        for (std::size_t p = 0; p < m; p += 2) {
            const float w0r = twr[p * stride], w1r = twr[(p + 1) * stride];
            const float w0i = twi[p * stride], w1i = twi[(p + 1) * stride];
            const __m256 wr = _mm256_insertf128_ps(_mm256_castps128_ps256(_mm_set1_ps(w0r)), _mm_set1_ps(w1r), 1);
            const __m256 wi = _mm256_insertf128_ps(_mm256_castps128_ps256(_mm_set1_ps(w0i)), _mm_set1_ps(w1i), 1);
            const __m256 a_r = _mm256_loadu_ps(cr + 4 * p), a_i = _mm256_loadu_ps(ci + 4 * p);
            const __m256 b_r = _mm256_loadu_ps(cr + 4 * (p + m)), b_i = _mm256_loadu_ps(ci + 4 * (p + m));
            const __m256 tr = _mm256_sub_ps(a_r, b_r), ti = _mm256_sub_ps(a_i, b_i);
            const __m256 sr = _mm256_add_ps(a_r, b_r), si = _mm256_add_ps(a_i, b_i);
            const __m256 d_r = _mm256_fmsub_ps(tr, wr, _mm256_mul_ps(ti, wi));
            const __m256 d_i = _mm256_fmadd_ps(tr, wi, _mm256_mul_ps(ti, wr));
            _mm256_storeu_ps(dr + 8 * p, _mm256_permute2f128_ps(sr, d_r, 0x20));
            _mm256_storeu_ps(dr + 8 * p + 8, _mm256_permute2f128_ps(sr, d_r, 0x31));
            _mm256_storeu_ps(di + 8 * p, _mm256_permute2f128_ps(si, d_i, 0x20));
            _mm256_storeu_ps(di + 8 * p + 8, _mm256_permute2f128_ps(si, d_i, 0x31));
        }
        _mm256_zeroupper();
        return;
    }
    for (std::size_t p = 0; p < m; ++p) {
        const __m256 wr = _mm256_set1_ps(twr[p * stride]);
        const __m256 wi = _mm256_set1_ps(twi[p * stride]);
        const float* ar = cr + s * p;
        const float* ai = ci + s * p;
        const float* br = cr + s * (p + m);
        const float* bi = ci + s * (p + m);
        float* e0r = dr + s * 2 * p;
        float* e0i = di + s * 2 * p;
        float* e1r = dr + s * (2 * p + 1);
        float* e1i = di + s * (2 * p + 1);
        for (std::size_t q = 0; q < s; q += 8) {
            const __m256 a_r = _mm256_loadu_ps(ar + q), a_i = _mm256_loadu_ps(ai + q);
            const __m256 b_r = _mm256_loadu_ps(br + q), b_i = _mm256_loadu_ps(bi + q);
            const __m256 tr = _mm256_sub_ps(a_r, b_r), ti = _mm256_sub_ps(a_i, b_i);
            _mm256_storeu_ps(e0r + q, _mm256_add_ps(a_r, b_r));
            _mm256_storeu_ps(e0i + q, _mm256_add_ps(a_i, b_i));
            _mm256_storeu_ps(e1r + q, _mm256_fmsub_ps(tr, wr, _mm256_mul_ps(ti, wi)));
            _mm256_storeu_ps(e1i + q, _mm256_fmadd_ps(tr, wi, _mm256_mul_ps(ti, wr)));
        }
    }
    _mm256_zeroupper();
}

void conjMulAvx2(const float* ar, const float* ai, const float* rr, const float* ri,
                 float* pr, float* pi, std::size_t n) {
    std::size_t k = 0;
    for (; k + 8 <= n; k += 8) {
        const __m256 a_r = _mm256_loadu_ps(ar + k), a_i = _mm256_loadu_ps(ai + k);
        const __m256 r_r = _mm256_loadu_ps(rr + k), r_i = _mm256_loadu_ps(ri + k);
        _mm256_storeu_ps(pr + k, _mm256_fmadd_ps(a_r, r_r, _mm256_mul_ps(a_i, r_i)));
        _mm256_storeu_ps(pi + k, _mm256_fmsub_ps(a_i, r_r, _mm256_mul_ps(a_r, r_i)));
    }
    for (; k < n; ++k) {
        pr[k] = ar[k] * rr[k] + ai[k] * ri[k];
        pi[k] = ai[k] * rr[k] - ar[k] * ri[k];
    }
    _mm256_zeroupper();
}

void addPowerAvx2(const float* cr, const float* ci, float* acc, std::size_t n) {
    std::size_t j = 0;
    for (; j + 8 <= n; j += 8) {
        const __m256 r = _mm256_loadu_ps(cr + j), i = _mm256_loadu_ps(ci + j);
        const __m256 a = _mm256_loadu_ps(acc + j);
        _mm256_storeu_ps(acc + j, _mm256_fmadd_ps(r, r, _mm256_fmadd_ps(i, i, a)));
    }
    for (; j < n; ++j) acc[j] += cr[j] * cr[j] + ci[j] * ci[j];
    _mm256_zeroupper();
}

std::size_t rampPeakAvx2(const float* cr, const float* ci, std::size_t stride, std::size_t K,
                         std::size_t G, const float* cosT, const float* sinT, float* best,
                         std::size_t n) {
    std::size_t j = 0;
    for (; j + 8 <= n; j += 8) {
        __m256 top = _mm256_setzero_ps();
        for (std::size_t q = 0; q <= G / 2; ++q) {
            const float* c = cosT + q * K;
            const float* s = sinT + q * K;
            __m256 rc = _mm256_setzero_ps(), rs = rc, ic = rc, is = rc;
            for (std::size_t k = 0; k < K; ++k) {
                const __m256 r = _mm256_loadu_ps(cr + j + k * stride);
                const __m256 i = _mm256_loadu_ps(ci + j + k * stride);
                const __m256 cc = _mm256_broadcast_ss(c + k), ss = _mm256_broadcast_ss(s + k);
                rc = _mm256_fmadd_ps(r, cc, rc);
                rs = _mm256_fmadd_ps(r, ss, rs);
                ic = _mm256_fmadd_ps(i, cc, ic);
                is = _mm256_fmadd_ps(i, ss, is);
            }
            const __m256 ar = _mm256_add_ps(rc, is), ai = _mm256_sub_ps(ic, rs);
            const __m256 br = _mm256_sub_ps(rc, is), bi = _mm256_add_ps(ic, rs);
            top = _mm256_max_ps(top, _mm256_fmadd_ps(ar, ar, _mm256_mul_ps(ai, ai)));
            top = _mm256_max_ps(top, _mm256_fmadd_ps(br, br, _mm256_mul_ps(bi, bi)));
        }
        _mm256_storeu_ps(best + j, top);
    }
    _mm256_zeroupper();
    return j;
}

namespace {

/// (a1, a2) and (b1, b2) hold the smallest and the second smallest of two sets, place by place: those of the union.
inline void mergeLeastTwo(__m256& a1, __m256& a2, __m256 b1, __m256 b2) {
    const __m256 high = _mm256_max_ps(a1, b1);
    a1 = _mm256_min_ps(a1, b1);
    a2 = _mm256_min_ps(high, _mm256_min_ps(a2, b2));
}

}  // namespace

void minSumLayerAvx2(const std::uint32_t* var, float* msg, const std::uint32_t* blocks,
                     std::size_t rows, float* post, float norm) {
    const __m256 sign = _mm256_set1_ps(-0.f), zero = _mm256_setzero_ps();
    const __m256 limit = _mm256_set1_ps(50.f), nf = _mm256_set1_ps(norm);
    constexpr std::size_t kMost = 32;   // blocks whose values are kept between the passes
    __m256 keep[kMost];
    for (std::size_t c = 0; c < rows; ++c) {
        const std::size_t nb = blocks[c];
        __m256 min1 = _mm256_set1_ps(3.402823466e+38f), min2 = min1, flips = zero;
        for (std::size_t b = 0; b < nb; ++b) {
            const std::uint32_t* v = var + 8 * b;
            const __m256 p = _mm256_set_ps(post[v[7]], post[v[6]], post[v[5]], post[v[4]],
                                           post[v[3]], post[v[2]], post[v[1]], post[v[0]]);
            const __m256 x = _mm256_sub_ps(p, _mm256_loadu_ps(msg + 8 * b));
            const __m256 neg = _mm256_and_ps(_mm256_cmp_ps(x, zero, _CMP_NGE_UQ), sign);
            const __m256 mag = _mm256_andnot_ps(sign, x);
            flips = _mm256_xor_ps(flips, neg);
            keep[b] = _mm256_or_ps(mag, neg);
            // Operand order: a value that is not a number changes neither.
            const __m256 other = _mm256_max_ps(min1, mag);
            min1 = _mm256_min_ps(mag, min1);
            min2 = _mm256_min_ps(other, min2);
        }
        // The two smallest of all eight places, in every place.
        mergeLeastTwo(min1, min2, _mm256_permute2f128_ps(min1, min1, 1), _mm256_permute2f128_ps(min2, min2, 1));
        mergeLeastTwo(min1, min2, _mm256_permute_ps(min1, 0x4E), _mm256_permute_ps(min2, 0x4E));
        mergeLeastTwo(min1, min2, _mm256_permute_ps(min1, 0xB1), _mm256_permute_ps(min2, 0xB1));
        const int odd = _mm256_movemask_ps(flips);
        int parity = odd ^ (odd >> 4);
        parity ^= parity >> 2;
        parity ^= parity >> 1;
        const __m256 all = (parity & 1) ? sign : zero;
        const __m256 out1 = _mm256_min_ps(_mm256_mul_ps(nf, min1), limit);
        const __m256 out2 = _mm256_min_ps(_mm256_mul_ps(nf, min2), limit);
        for (std::size_t b = 0; b < nb; ++b) {
            const std::uint32_t* v = var + 8 * b;
            const __m256 mag = _mm256_andnot_ps(sign, keep[b]);
            const __m256 neg = _mm256_xor_ps(_mm256_and_ps(keep[b], sign), all);
            // Two equal smallest values make min2 = min1, so it does not matter which of them counts.
            const __m256 out = _mm256_blendv_ps(out1, out2, _mm256_cmp_ps(mag, min1, _CMP_EQ_OQ));
            const __m256 next = _mm256_or_ps(out, neg);
            alignas(32) float d[8];
            _mm256_store_ps(d, _mm256_sub_ps(next, _mm256_loadu_ps(msg + 8 * b)));
            _mm256_storeu_ps(msg + 8 * b, next);
            for (int i = 0; i < 8; ++i) post[v[i]] += d[i];
        }
        var += 8 * nb;
        msg += 8 * nb;
    }
    _mm256_zeroupper();
}

namespace {

// Walsh-Hadamard of 256 vectors of 8 floats, two stages at a time.
void hadamard256(float* x) {
    for (std::size_t h = 1; h < 256; h <<= 2)
        for (std::size_t i = 0; i < 256; i += h << 2)
            for (std::size_t j = i; j < i + h; ++j) {
                float* p0 = x + j * 8;
                float* p1 = x + (j + h) * 8;
                float* p2 = x + (j + 2 * h) * 8;
                float* p3 = x + (j + 3 * h) * 8;
                const __m256 a = _mm256_loadu_ps(p0), b = _mm256_loadu_ps(p1);
                const __m256 c = _mm256_loadu_ps(p2), d = _mm256_loadu_ps(p3);
                const __m256 ab = _mm256_add_ps(a, b), anb = _mm256_sub_ps(a, b);
                const __m256 cd = _mm256_add_ps(c, d), cnd = _mm256_sub_ps(c, d);
                _mm256_storeu_ps(p0, _mm256_add_ps(ab, cd));
                _mm256_storeu_ps(p1, _mm256_add_ps(anb, cnd));
                _mm256_storeu_ps(p2, _mm256_sub_ps(ab, cd));
                _mm256_storeu_ps(p3, _mm256_sub_ps(anb, cnd));
            }
}

} // namespace

void hadamardPeak256x8Avx2(float* re, float* im, float* best) {
    hadamard256(re);
    hadamard256(im);
    __m256 top = _mm256_setzero_ps();
    for (std::size_t w = 0; w < 256; ++w) {
        const __m256 r = _mm256_loadu_ps(re + w * 8), q = _mm256_loadu_ps(im + w * 8);
        top = _mm256_max_ps(top, _mm256_fmadd_ps(r, r, _mm256_mul_ps(q, q)));
    }
    _mm256_storeu_ps(best, top);
}

// Sixteen rows at a time stay in registers. A product with 1 or -1 is exact, so
// one rounding or two give the same sum.
void signedSums64Avx2(const double* sign, const double* vr, const double* vi, std::size_t n, double* re, double* im) {
    for (std::size_t row = 0; row < 64; row += 16) {
        __m256d r[4], q[4];
        for (int v = 0; v < 4; ++v) r[v] = q[v] = _mm256_setzero_pd();
        const double* c = sign + row;
        for (std::size_t k = 0; k < n; ++k, c += 64) {
            const __m256d a = _mm256_set1_pd(vr[k]), b = _mm256_set1_pd(vi[k]);
            const __m256d c0 = _mm256_loadu_pd(c), c1 = _mm256_loadu_pd(c + 4);
            const __m256d c2 = _mm256_loadu_pd(c + 8), c3 = _mm256_loadu_pd(c + 12);
            r[0] = _mm256_fmadd_pd(c0, a, r[0]); q[0] = _mm256_fmadd_pd(c0, b, q[0]);
            r[1] = _mm256_fmadd_pd(c1, a, r[1]); q[1] = _mm256_fmadd_pd(c1, b, q[1]);
            r[2] = _mm256_fmadd_pd(c2, a, r[2]); q[2] = _mm256_fmadd_pd(c2, b, q[2]);
            r[3] = _mm256_fmadd_pd(c3, a, r[3]); q[3] = _mm256_fmadd_pd(c3, b, q[3]);
        }
        for (std::size_t v = 0; v < 4; ++v) {
            _mm256_storeu_pd(re + row + 4 * v, r[v]);
            _mm256_storeu_pd(im + row + 4 * v, q[v]);
        }
    }
}

}  // namespace detail
}  // namespace simd
}  // namespace gw
