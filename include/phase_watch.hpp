/**
 * @file phase_watch.hpp
 * @brief Tells a two-channel program whose channels are in opposite phase, which
 *        loses its sound when the two are mixed to mono.
 */
#pragma once

#include <cstddef>

namespace gw {

/** Judges blocks of half a second. The mix (L+R)/2 of a block is lost when it
 *  is more than 10 dB under the channels' own level. It takes 3 s of such
 *  blocks in a row to say so, and 3 s of sound that mixes well to take it
 *  back; silent blocks count for neither. */
class PhaseWatch {
public:
    static constexpr double kBlockSeconds = 0.5;
    static constexpr int    kBlocks       = 6;

    /** Take `frames` interleaved L, R frames at `rate_hz`. True once, when the
     *  program is found to cancel. */
    bool push(const float* lr, size_t frames, double rate_hz) {
        const size_t block = static_cast<size_t>(rate_hz * kBlockSeconds);
        bool found = false;
        for (size_t i = 0; i < frames && block > 0; ++i) {
            const double l = lr[2 * i], r = lr[2 * i + 1];
            both_ += 0.5 * (l * l + r * r);
            mix_  += 0.25 * (l + r) * (l + r);
            if (++n_ < block) continue;
            if (both_ > kSilence * static_cast<double>(n_)) {
                const bool bad = mix_ < 0.1 * both_;
                run_ = bad != said_ ? run_ + 1 : 0;
                if (run_ >= kBlocks) {
                    said_ = bad;
                    run_ = 0;
                    found = found || bad;
                }
            }
            n_ = 0;
            both_ = mix_ = 0.0;
        }
        return found;
    }

    /** The program cancels, as last judged. */
    bool cancels() const { return said_; }

private:
    static constexpr double kSilence = 1e-6;   ///< mean square, -60 dBFS
    size_t n_    = 0;
    double both_ = 0.0, mix_ = 0.0;
    int    run_  = 0;
    bool   said_ = false;
};

} // namespace gw
