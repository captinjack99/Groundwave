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

}  // namespace detail
}  // namespace simd
}  // namespace gw
