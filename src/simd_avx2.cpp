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

}  // namespace detail
}  // namespace simd
}  // namespace gw
