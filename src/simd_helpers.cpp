/**
 * @file simd_helpers.cpp
 * @brief Run-time dispatch to the AVX2 kernels (baseline code generation).
 *
 * GW_ENABLE_SIMD is defined for gw_core when the build carries
 * src/simd_avx2.cpp (ENABLE_SIMD on an x86-64 target). This file is compiled
 * for the baseline instruction set like the rest of the tree; only the
 * kernels it calls after the CPU check are AVX2 code.
 */
#include "simd_helpers.hpp"
#include "cpu_features.hpp"

namespace gw {
namespace simd {

#if defined(GW_ENABLE_SIMD)
namespace detail {
// Defined in src/simd_avx2.cpp. Call only when avx2Available().
void distSquaredAvx2(float r_re, float r_im, const float* s_i,
                     const float* s_q, float* d_out, std::size_t n);
}  // namespace detail
#endif

bool avx2Available() noexcept {
#if defined(GW_ENABLE_SIMD)
    static const bool available = cpuHasAvx2Fma();
    return available;
#else
    return false;
#endif
}

void distSquared(float r_re, float r_im, const float* s_i, const float* s_q,
                 float* d_out, std::size_t n) {
#if defined(GW_ENABLE_SIMD)
    if (avx2Available()) {
        detail::distSquaredAvx2(r_re, r_im, s_i, s_q, d_out, n);
        return;
    }
#endif
    for (std::size_t i = 0; i < n; ++i) {
        const float dr = r_re - s_i[i];
        const float dq = r_im - s_q[i];
        d_out[i] = dr * dr + dq * dq;
    }
}

}  // namespace simd
}  // namespace gw
