/**
 * @file cpu_features.hpp
 * @brief Runtime detection of the optional x86 instruction-set extensions
 *        the SIMD kernels use.
 *
 * The tree is compiled for the compiler's baseline instruction set; with
 * ENABLE_SIMD the AVX2/FMA kernels are compiled into one translation unit of
 * their own (src/simd_avx2.cpp) and called only when cpuHasAvx2Fma() is true
 * (see src/simd_helpers.cpp). A CPU without AVX2 — or a VM that masks it out of
 * CPUID — therefore runs the scalar paths instead of faulting.
 *
 * Header-only and dependency-free.
 */
#ifndef GW_CPU_FEATURES_HPP
#define GW_CPU_FEATURES_HPP

#if defined(_M_X64) || defined(_M_IX86) || defined(__x86_64__) || defined(__i386__)
#define GW_CPU_FEATURES_X86 1
#else
#define GW_CPU_FEATURES_X86 0
#endif

#if GW_CPU_FEATURES_X86 && defined(_MSC_VER)
#include <intrin.h>     // __cpuid, __cpuidex
#include <immintrin.h>  // _xgetbv
#endif

namespace gw {

/**
 * @brief True when the running CPU implements AVX2 and FMA AND the operating
 *        system saves the YMM state across context switches.
 *
 * Both halves matter: a CPU with AVX2 under an OS that has not enabled XSAVE
 * of the YMM registers (XCR0 bits 1 and 2) faults exactly as a CPU without
 * AVX2 does. Always false on non-x86 targets.
 */
inline bool cpuHasAvx2Fma() noexcept {
#if !GW_CPU_FEATURES_X86
    return false;
#elif defined(_MSC_VER)
    int regs[4] = {0, 0, 0, 0};
    __cpuid(regs, 0);
    const int max_leaf = regs[0];
    if (max_leaf < 7) {
        return false;
    }
    __cpuid(regs, 1);
    const bool has_osxsave = (regs[2] & (1 << 27)) != 0;
    const bool has_fma     = (regs[2] & (1 << 12)) != 0;
    const bool has_avx     = (regs[2] & (1 << 28)) != 0;
    if (!has_osxsave || !has_fma || !has_avx) {
        return false;
    }
    // XCR0 bits 1 (SSE state) and 2 (AVX state) must both be set, otherwise
    // the OS does not preserve YMM registers across a context switch.
    // (_xgetbv is only reached with OSXSAVE set, where XGETBV is legal.)
    const unsigned long long xcr0 = _xgetbv(0);
    if ((xcr0 & 0x6ULL) != 0x6ULL) {
        return false;
    }
    __cpuidex(regs, 7, 0);
    const bool has_avx2 = (regs[1] & (1 << 5)) != 0;
    return has_avx2;
#elif defined(__GNUC__)
    // GCC's and Clang's runtime CPU model folds the OS-support (XGETBV) test
    // into the AVX-family answers.
    __builtin_cpu_init();
    return __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma");
#else
    return false;  // Unknown compiler: no way to probe, so no AVX2 kernels.
#endif
}

}  // namespace gw

#endif  // GW_CPU_FEATURES_HPP
