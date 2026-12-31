#pragma once

// Four floats side by side, for loops that spend most of the receiver's time.
//
// SSE2, which every x86-64 has, NEON, which every 64-bit ARM has, or a loop
// with the same operations in the same order: on x86-64 both give the same
// bits, on ARM a compiler may join a product and a sum into one rounding.
// GW_FOUR_PLAIN takes the loop anywhere.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>

#if !defined(GW_FOUR_PLAIN)
#if defined(_M_X64) || defined(__SSE2__)
#include <emmintrin.h>
#define GW_FOUR_SSE2 1
#elif defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#define GW_FOUR_NEON 1
#endif
#endif

namespace gw {

struct Four {
#if defined(GW_FOUR_SSE2)
    __m128 v;
    static Four of(float x) { return {_mm_set1_ps(x)}; }
    static Four at(const float* p) { return {_mm_loadu_ps(p)}; }
    static Four set(float a, float b, float c, float d) { return {_mm_setr_ps(a, b, c, d)}; }
    void to(float* p) const { _mm_storeu_ps(p, v); }
    friend Four operator+(Four a, Four b) { return {_mm_add_ps(a.v, b.v)}; }
    friend Four operator-(Four a, Four b) { return {_mm_sub_ps(a.v, b.v)}; }
    friend Four operator*(Four a, Four b) { return {_mm_mul_ps(a.v, b.v)}; }
    /** a > b ? a : b, and a < b ? a : b: a value that is no number gives b. */
    static Four larger(Four a, Four b) { return {_mm_max_ps(a.v, b.v)}; }
    static Four smaller(Four a, Four b) { return {_mm_min_ps(a.v, b.v)}; }
    static Four magnitude(Four a) { return {_mm_andnot_ps(_mm_set1_ps(-0.f), a.v)}; }
    /** The sign bit alone, where a is not 0 or more: what is no number too. */
    static Four minus(Four a) { return {_mm_and_ps(_mm_cmpnge_ps(a.v, _mm_setzero_ps()), _mm_set1_ps(-0.f))}; }
    /** The sign bit alone, where a is below 0. */
    static Four below(Four a) { return {_mm_and_ps(_mm_cmplt_ps(a.v, _mm_setzero_ps()), _mm_set1_ps(-0.f))}; }
    /** The bits of a, those set in b turned over. */
    static Four flip(Four a, Four b) { return {_mm_xor_ps(a.v, b.v)}; }
    /** x where a and b are equal, y elsewhere. */
    static Four pick(Four a, Four b, Four x, Four y) {
        const __m128 m = _mm_cmpeq_ps(a.v, b.v);
        return {_mm_or_ps(_mm_and_ps(m, x.v), _mm_andnot_ps(m, y.v))};
    }
    /** Any of the four with its sign bit set. */
    bool anySign() const { return _mm_movemask_ps(v) != 0; }
    /** 2^n for whole n of -126 to 127, given as floats. */
    static Four powerOfTwo(Four n) {
        return {_mm_castsi128_ps(_mm_slli_epi32(_mm_add_epi32(_mm_cvttps_epi32(n.v), _mm_set1_epi32(127)), 23))};
    }
    /** Cut off toward 0. */
    static Four whole(Four a) { return {_mm_cvtepi32_ps(_mm_cvttps_epi32(a.v))}; }
#elif defined(GW_FOUR_NEON)
    float32x4_t v;
    static uint32x4_t signBit() { return vdupq_n_u32(0x80000000u); }
    static uint32x4_t bits(Four a) { return vreinterpretq_u32_f32(a.v); }
    static Four fromBits(uint32x4_t a) { return {vreinterpretq_f32_u32(a)}; }
    static Four of(float x) { return {vdupq_n_f32(x)}; }
    static Four at(const float* p) { return {vld1q_f32(p)}; }
    static Four set(float a, float b, float c, float d) { const float p[4] = {a, b, c, d}; return {vld1q_f32(p)}; }
    void to(float* p) const { vst1q_f32(p, v); }
    friend Four operator+(Four a, Four b) { return {vaddq_f32(a.v, b.v)}; }
    friend Four operator-(Four a, Four b) { return {vsubq_f32(a.v, b.v)}; }
    friend Four operator*(Four a, Four b) { return {vmulq_f32(a.v, b.v)}; }
    static Four larger(Four a, Four b) { return {vbslq_f32(vcgtq_f32(a.v, b.v), a.v, b.v)}; }
    static Four smaller(Four a, Four b) { return {vbslq_f32(vcltq_f32(a.v, b.v), a.v, b.v)}; }
    static Four magnitude(Four a) { return {vabsq_f32(a.v)}; }
    static Four minus(Four a) { return fromBits(vbicq_u32(signBit(), vcgeq_f32(a.v, vdupq_n_f32(0.f)))); }
    static Four below(Four a) { return fromBits(vandq_u32(signBit(), vcltq_f32(a.v, vdupq_n_f32(0.f)))); }
    static Four flip(Four a, Four b) { return fromBits(veorq_u32(bits(a), bits(b))); }
    static Four pick(Four a, Four b, Four x, Four y) { return {vbslq_f32(vceqq_f32(a.v, b.v), x.v, y.v)}; }
    bool anySign() const { return (vmaxvq_u32(vreinterpretq_u32_f32(v)) & 0x80000000u) != 0; }
    static Four powerOfTwo(Four n) {
        return {vreinterpretq_f32_s32(vshlq_n_s32(vaddq_s32(vcvtq_s32_f32(n.v), vdupq_n_s32(127)), 23))};
    }
    static Four whole(Four a) { return {vcvtq_f32_s32(vcvtq_s32_f32(a.v))}; }
#else
    float v[4];
    static Four of(float x) { return {{x, x, x, x}}; }
    static Four at(const float* p) { return {{p[0], p[1], p[2], p[3]}}; }
    static Four set(float a, float b, float c, float d) { return {{a, b, c, d}}; }
    void to(float* p) const { for (int i = 0; i < 4; ++i) p[i] = v[i]; }
    friend Four operator+(Four a, Four b) { for (int i = 0; i < 4; ++i) a.v[i] += b.v[i]; return a; }
    friend Four operator-(Four a, Four b) { for (int i = 0; i < 4; ++i) a.v[i] -= b.v[i]; return a; }
    friend Four operator*(Four a, Four b) { for (int i = 0; i < 4; ++i) a.v[i] *= b.v[i]; return a; }
    static Four larger(Four a, Four b) { for (int i = 0; i < 4; ++i) a.v[i] = a.v[i] > b.v[i] ? a.v[i] : b.v[i]; return a; }
    static Four smaller(Four a, Four b) { for (int i = 0; i < 4; ++i) a.v[i] = a.v[i] < b.v[i] ? a.v[i] : b.v[i]; return a; }
    static Four magnitude(Four a) { for (int i = 0; i < 4; ++i) a.v[i] = std::fabs(a.v[i]); return a; }
    static Four minus(Four a) { for (int i = 0; i < 4; ++i) a.v[i] = a.v[i] >= 0.f ? 0.f : -0.f; return a; }
    static Four below(Four a) { for (int i = 0; i < 4; ++i) a.v[i] = a.v[i] < 0.f ? -0.f : 0.f; return a; }
    static Four flip(Four a, Four b) { for (int i = 0; i < 4; ++i) if (std::signbit(b.v[i])) a.v[i] = -a.v[i]; return a; }
    static Four pick(Four a, Four b, Four x, Four y) { for (int i = 0; i < 4; ++i) a.v[i] = a.v[i] == b.v[i] ? x.v[i] : y.v[i]; return a; }
    bool anySign() const { return std::signbit(v[0]) || std::signbit(v[1]) || std::signbit(v[2]) || std::signbit(v[3]); }
    static Four powerOfTwo(Four n) { for (int i = 0; i < 4; ++i) n.v[i] = std::ldexp(1.f, static_cast<int>(n.v[i])); return n; }
    static Four whole(Four a) { for (int i = 0; i < 4; ++i) a.v[i] = static_cast<float>(static_cast<int>(a.v[i])); return a; }
#endif
    float sum() const { float p[4]; to(p); return (p[0] + p[2]) + (p[1] + p[3]); }
    /** e^a for a of -80 to 0, to 3 parts in 10^7; below -80 it is e^-80. */
    static Four exp(Four a) {
        a = larger(a, of(-80.f));
        const Four n = whole(a * of(1.44269504f) - of(0.5f));
        const Four x = (a - n * of(0.693359375f)) + n * of(2.12194440e-4f);
        Four y = of(1.f / 720.f);
        for (const float c : {1.f / 120.f, 1.f / 24.f, 1.f / 6.f, 0.5f, 1.f, 1.f}) y = y * x + of(c);
        return y * powerOfTwo(n);
    }
};

} // namespace gw
