/**
 * @file simd_helpers.hpp
 * @brief Runtime-dispatched SIMD primitives for the hot DSP loops.
 *
 * With ENABLE_SIMD on an x86-64 build the AVX2/FMA kernels live in
 * src/simd_avx2.cpp — the only translation unit compiled with AVX2 code
 * generation — and the functions declared here (defined in
 * src/simd_helpers.cpp, compiled for the baseline instruction set) call them
 * only when avx2Available() says the running CPU and OS support AVX2 and FMA.
 * Otherwise, and in every build without the kernels, they run a scalar loop.
 *
 * The dispatchers are deliberately out of line: an inline function whose
 * body depended on the build's SIMD setting could be compiled two different
 * ways in two translation units, and the program would keep only one.
 */
#pragma once

#include <cstddef>

namespace gw {
namespace simd {

/** True when this build carries the AVX2 kernels AND the running CPU and
 *  operating system can execute them. Probed once, on first use. */
bool avx2Available() noexcept;

/** |r - s_k|² for k = 0..n-1: the squared distances from one received point
 *  to n constellation points given as separate real and imaginary arrays
 *  (the soft demapper's inner loop). */
void distSquared(float r_re, float r_im, const float* s_i, const float* s_q,
                 float* d_out, std::size_t n);

/** One radix-2 Stockham pass of a split real/imaginary FFT of M points over
 *  sub-transforms of n points and stride s (twiddles twr/twi of M/2 entries).
 *  Does the work and returns true only when the AVX2 kernel is available and
 *  the pass shape suits it (s >= 8, or s = 1, 2, 4 with enough starts);
 *  otherwise returns false and does nothing. */
bool stockhamPass(const float* cr, const float* ci, float* dr, float* di,
                  const float* twr, const float* twi, std::size_t M,
                  std::size_t n, std::size_t s);

/** p[k] = a[k] conj(r[k]) on split real/imaginary arrays. */
void conjMul(const float* ar, const float* ai, const float* rr, const float* ri,
             float* pr, float* pi, std::size_t n);

/** acc[j] += c_re[j]^2 + c_im[j]^2. */
void addPower(const float* cr, const float* ci, float* acc, std::size_t n);

}  // namespace simd
}  // namespace gw
