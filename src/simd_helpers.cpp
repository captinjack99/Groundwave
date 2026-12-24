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
void stockhamPassAvx2(const float* cr, const float* ci, float* dr, float* di,
                      const float* twr, const float* twi, std::size_t M,
                      std::size_t n, std::size_t s);
void conjMulAvx2(const float* ar, const float* ai, const float* rr, const float* ri,
                 float* pr, float* pi, std::size_t n);
void addPowerAvx2(const float* cr, const float* ci, float* acc, std::size_t n);
void hadamardPeak256x8Avx2(float* re, float* im, float* best);
void signedSums64Avx2(const double* sign, const double* vr, const double* vi, std::size_t n, double* re, double* im);
std::size_t rampPeakAvx2(const float* cr, const float* ci, std::size_t stride, std::size_t K,
                         std::size_t G, const float* cosT, const float* sinT, float* best,
                         std::size_t n);
void minSumLayerAvx2(const std::uint32_t* var, float* msg, const std::uint32_t* blocks,
                     std::size_t rows, float* post, float norm);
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

bool stockhamPass(const float* cr, const float* ci, float* dr, float* di,
                  const float* twr, const float* twi, std::size_t M,
                  std::size_t n, std::size_t s) {
#if defined(GW_ENABLE_SIMD)
    const std::size_t m = n / 2;
    const bool fits = s >= 8 || (s == 4 && m % 2 == 0) || (s == 2 && m % 4 == 0) || (s == 1 && m % 8 == 0);
    if (fits && avx2Available()) {
        detail::stockhamPassAvx2(cr, ci, dr, di, twr, twi, M, n, s);
        return true;
    }
#else
    (void)cr; (void)ci; (void)dr; (void)di; (void)twr; (void)twi; (void)M; (void)n; (void)s;
#endif
    return false;
}

void conjMul(const float* ar, const float* ai, const float* rr, const float* ri,
             float* pr, float* pi, std::size_t n) {
#if defined(GW_ENABLE_SIMD)
    if (avx2Available()) {
        detail::conjMulAvx2(ar, ai, rr, ri, pr, pi, n);
        return;
    }
#endif
    for (std::size_t k = 0; k < n; ++k) {
        pr[k] = ar[k] * rr[k] + ai[k] * ri[k];
        pi[k] = ai[k] * rr[k] - ar[k] * ri[k];
    }
}

void addPower(const float* cr, const float* ci, float* acc, std::size_t n) {
#if defined(GW_ENABLE_SIMD)
    if (avx2Available()) {
        detail::addPowerAvx2(cr, ci, acc, n);
        return;
    }
#endif
    for (std::size_t j = 0; j < n; ++j) acc[j] += cr[j] * cr[j] + ci[j] * ci[j];
}

void rampPeak(const float* cr, const float* ci, std::size_t stride, std::size_t K,
              std::size_t G, const float* cosT, const float* sinT, float* best,
              std::size_t n) {
    std::size_t j = 0;
#if defined(GW_ENABLE_SIMD)
    if (avx2Available()) j = detail::rampPeakAvx2(cr, ci, stride, K, G, cosT, sinT, best, n);
#endif
    for (; j < n; ++j) {
        float top = 0.f;
        for (std::size_t q = 0; q <= G / 2; ++q) {
            const float* c = cosT + q * K;
            const float* s = sinT + q * K;
            float rc = 0.f, rs = 0.f, ic = 0.f, is = 0.f;
            for (std::size_t k = 0; k < K; ++k) {
                const float r = cr[j + k * stride], i = ci[j + k * stride];
                rc += r * c[k];
                rs += r * s[k];
                ic += i * c[k];
                is += i * s[k];
            }
            const float ar = rc + is, ai = ic - rs;   // ramp q
            const float br = rc - is, bi = ic + rs;   // ramp G - q
            const float a = ar * ar + ai * ai, b = br * br + bi * bi;
            top = a > top ? a : top;
            top = b > top ? b : top;
        }
        best[j] = top;
    }
}

bool minSumLayer(const std::uint32_t* var, float* msg, const std::uint32_t* blocks,
                 std::size_t rows, float* post, float norm) {
#if defined(GW_ENABLE_SIMD)
    if (avx2Available()) {
        detail::minSumLayerAvx2(var, msg, blocks, rows, post, norm);
        return true;
    }
#endif
    (void)var; (void)msg; (void)blocks; (void)rows; (void)post; (void)norm;
    return false;
}

bool hadamardPeak256x8(float* re, float* im, float* best) {
#ifdef GW_ENABLE_SIMD
    if (avx2Available()) {
        detail::hadamardPeak256x8Avx2(re, im, best);
        return true;
    }
#else
    (void)re;
    (void)im;
    (void)best;
#endif
    return false;
}

bool signedSums64(const double* sign, const double* vr, const double* vi, std::size_t n, double* re, double* im) {
#ifdef GW_ENABLE_SIMD
    if (avx2Available()) {
        detail::signedSums64Avx2(sign, vr, vi, n, re, im);
        return true;
    }
#else
    (void)sign;
    (void)vr;
    (void)vi;
    (void)n;
    (void)re;
    (void)im;
#endif
    return false;
}

}  // namespace simd
}  // namespace gw
