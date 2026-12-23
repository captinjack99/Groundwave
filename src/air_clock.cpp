/**
 * @file air_clock.cpp
 * @brief The transmitter's frame clock (air_clock.hpp).
 */
#include "air_clock.hpp"

#include <chrono>
#include <limits>
#include <stdexcept>

namespace gw {

AirTxPosition airPositionAt(const AirPlan& plan, const AirFrame& frame, uint32_t K, uint32_t P_pre,
                            uint64_t unix_ns) {
    constexpr uint64_t kNsPerSecond = 1000000000ull;
    const uint64_t fs = plan.sample_rate;
    const uint64_t Ls = plan.symbolSamples();
    if (!frame.ok || fs == 0 || Ls == 0 || frame.frame_samples == 0)
        throw std::invalid_argument("The frame clock needs a plan with a sample rate and an accepted frame.");
    if (P_pre == 0 || (P_pre & (P_pre - 1)) != 0 || P_pre > kAirSuperframeFrames)
        throw std::invalid_argument("The frame clock needs a preamble interval that is a power of two of at most 64 frames.");

    const uint64_t sec = unix_ns / kNsPerSecond;
    const uint64_t ns_part = unix_ns % kNsPerSecond;
    // ns_part x fs is below 1e9 x 2^32, which fits. sec x fs is checked.
    const uint64_t part = ns_part * fs / kNsPerSecond;
    if (sec > (std::numeric_limits<uint64_t>::max() - part) / fs)
        throw std::invalid_argument("The clock time is too far from 1970 to count in samples at this sample rate.");
    const uint64_t T = sec * fs + part;

    const uint64_t slot_samples = P_pre * frame.frame_samples +
                                  (static_cast<uint64_t>(kAirPreambleShortSymbols) + K) * Ls;
    const uint64_t slot = T / slot_samples + (T % slot_samples != 0 ? 1 : 0);
    const uint64_t slots_per_superframe = kAirSuperframeFrames / P_pre;

    AirTxPosition at;
    at.superframe = slot / slots_per_superframe;
    at.frame = static_cast<uint32_t>(slot % slots_per_superframe) * P_pre;
    return at;
}

uint64_t airClockNowNs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::system_clock::now().time_since_epoch())
                                     .count());
}

}  // namespace gw
