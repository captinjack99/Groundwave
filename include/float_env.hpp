/**
 * @file float_env.hpp
 * @brief Values too small for a normal float count as zero while this lives.
 *
 * A filter that runs out after its input went silent, or a source that sends
 * such values, fills buffers with subnormal numbers (below 1.2e-38), and most
 * processors take a hundred times as long over each of them: a receiver that
 * searches FFT 256 at 48 kHz then needs two processors. No sample means
 * anything at that level.
 */
#ifndef GW_FLOAT_ENV_HPP
#define GW_FLOAT_ENV_HPP

#include <cstdint>

#if defined(_M_X64) || defined(__SSE2__)
#include <xmmintrin.h>
#endif

namespace gw {

/** Sets the calling thread's floating-point unit to take and give zero for
 *  subnormal numbers, and puts its setting back at the end. Does nothing on
 *  processors other than x86-64 and 64-bit ARM. */
class FlushTinyFloats {
public:
    FlushTinyFloats() : before_(read()) { write(before_ | kBits); }
    ~FlushTinyFloats() { write(before_); }
    FlushTinyFloats(const FlushTinyFloats&) = delete;
    FlushTinyFloats& operator=(const FlushTinyFloats&) = delete;

private:
#if defined(_M_X64) || defined(__SSE2__)
    static constexpr std::uint64_t kBits = 0x8040;   // results and operands
    static std::uint64_t read() { return _mm_getcsr(); }
    static void write(std::uint64_t v) { _mm_setcsr(static_cast<unsigned>(v)); }
#elif defined(__aarch64__) && defined(__GNUC__)
    static constexpr std::uint64_t kBits = std::uint64_t{1} << 24;
    static std::uint64_t read() { std::uint64_t v; __asm__ volatile("mrs %0, fpcr" : "=r"(v)); return v; }
    static void write(std::uint64_t v) { __asm__ volatile("msr fpcr, %0" : : "r"(v)); }
#else
    static constexpr std::uint64_t kBits = 0;
    static std::uint64_t read() { return 0; }
    static void write(std::uint64_t) {}
#endif
    std::uint64_t before_;
};

}  // namespace gw

#endif  // GW_FLOAT_ENV_HPP
