/**
 * @file sample_rate_offset.hpp
 * @brief FFT-window position from pilot phase slope, and the sample-rate
 *        offset (SRO) derived from how that position drifts.
 *
 * A channel whose impulse response sits δ samples after the start of the FFT
 * window looks like a phase ramp across the subcarriers:
 *
 *     H(f) = |H| · e^{-j·2π·f·δ/N}          (f = SIGNED subcarrier index)
 *
 * so regressing pilot phase against f measures δ — a POSITION, in samples.
 * A clock mismatch between TX and RX makes δ ramp linearly with symbol index;
 * the RATE of that ramp is the sample-rate offset:
 *
 *     ε = (δ_s − δ_{s−1}) / symbol_length      (fraction; ×1e6 for ppm)
 *
 * The position drives the `SFOResampler` (include/sfo_resampler.hpp) PI
 * timing-recovery loop (position error in, rate out); the rate is the honest
 * "clock ppm" number for a display.
 *
 * TWO THINGS THAT ARE EASY TO GET WRONG AND ARE HANDLED HERE:
 *
 *  1. The allocation is DC-centered, so the pilots sorted by physical FFT bin
 *     form two clusters separated by the guard bands. Unwrapping straight
 *     through that gap injects a spurious 2π step (at narrow bandwidths the
 *     estimate then comes out sign-inverted and several times too small), and
 *     a single pooled regression is biased by the constant 2πδ offset between
 *     the two clusters. pilotPhaseSlope() therefore unwraps INSIDE each
 *     contiguous run only and centers x and y PER RUN before accumulating, so
 *     per-run phase intercepts cancel and no unwrap crosses a gap.
 *
 *  2. Unwrapping of any kind assumes |Δφ| ≤ π between adjacent pilots, i.e.
 *     |δ| ≤ N / (2·pilot_spacing). Beyond that a regression cannot be
 *     rescued; the caller must first remove a coarse δ estimate obtained some
 *     other way. OFDMDemodulator does exactly that: it searches the legal
 *     window range for the coarse peak and uses this regression only for the
 *     sub-sample refinement.
 */
#pragma once

#include "types.hpp"
#include <vector>
#include <algorithm>
#include <cmath>

namespace gw {

/** Unwrap `phases` inside each contiguous run and regress against `freq`
 *  with PER-RUN centering, returning the slope in radians per subcarrier.
 *  `run_ends` holds the exclusive end index of each run (the last entry must
 *  equal the number of pilots). Returns 0 when the geometry is degenerate. */
inline float pilotPhaseSlope(const std::vector<int>& freq,
                             const std::vector<float>& phases,
                             const std::vector<size_t>& run_ends) {
    const float PI_F  = static_cast<float>(M_PI);
    const float TWO_PI = 2.f * PI_F;
    const size_t n = std::min(freq.size(), phases.size());
    if (n < 2) return 0.f;

    double num = 0.0, den = 0.0;
    size_t begin = 0;
    for (size_t r = 0; r < run_ends.size(); ++r) {
        const size_t end = std::min(run_ends[r], n);
        if (end <= begin) { begin = end; continue; }
        const size_t m = end - begin;
        if (m < 2) { begin = end; continue; }

        // Unwrap within the run only: the phase of pilot i next to that of the
        // pilot before it.
        auto unwrapped = [&](size_t i, float before) {
            float v = phases[begin + i];
            if (i == 0) return v;
            float d = v - before;
            while (d >  PI_F) { v -= TWO_PI; d -= TWO_PI; }
            while (d < -PI_F) { v += TWO_PI; d += TWO_PI; }
            return v;
        };
        float phi = 0.f;
        // Center x and y within the run, so the run's own phase intercept
        // (2πδ between the negative- and positive-frequency clusters) drops
        // out instead of biasing the pooled slope.
        double xs = 0.0, ys = 0.0;
        for (size_t i = 0; i < m; ++i) {
            phi = unwrapped(i, phi);
            xs += static_cast<double>(freq[begin + i]);
            ys += static_cast<double>(phi);
        }
        const double xm = xs / static_cast<double>(m);
        const double ym = ys / static_cast<double>(m);
        for (size_t i = 0; i < m; ++i) {
            const double dx = static_cast<double>(freq[begin + i]) - xm;
            phi = unwrapped(i, phi);
            num += dx * (static_cast<double>(phi) - ym);
            den += dx * dx;
        }
        begin = end;
    }
    if (den < 1e-12) return 0.f;
    return static_cast<float>(num / den);
}

struct SROConfig {
    float ema_alpha = 0.05f;  ///< EMA on the slope (position) estimate
    float rate_alpha = 0.05f; ///< EMA on the derived clock-rate estimate
    bool  enabled   = true;
};

class SROEstimator {
public:
    explicit SROEstimator(const SROConfig& cfg = SROConfig()) : cfg_(cfg) {}

    /** Run-aware slope estimate (radians per subcarrier), EMA-smoothed.
     *  @param pilot_freq   SIGNED subcarrier index of each pilot, ascending
     *                      frequency.
     *  @param pilot_phases arg(H_LS) at those pilots, same order.
     *  @param run_ends     Exclusive end index of each contiguous run. */
    float estimateSlopeRuns(const std::vector<int>& pilot_freq,
                            const std::vector<float>& pilot_phases,
                            const std::vector<size_t>& run_ends) {
        if (std::min(pilot_freq.size(), pilot_phases.size()) < 2)
            return slope_ema_;
        const float instant = pilotPhaseSlope(pilot_freq, pilot_phases, run_ends);
        slope_ema_ = (1.f - cfg_.ema_alpha) * slope_ema_ +
                     cfg_.ema_alpha * instant;
        return slope_ema_;
    }

    /** Legacy entry point: pilots identified by whatever monotone-per-run
     *  numbering the caller has (physical FFT bins, historically). Runs are
     *  recovered from the index gaps — a gap more than four times the median
     *  step is a guard band, not a pilot step — and the regression is the
     *  same per-run-centered one, which makes the slope correct for both the
     *  signed-frequency and the raw-bin numbering. Prefer
     *  estimateSlopeRuns(), which does not have to guess. */
    float estimateSlope(const std::vector<size_t>& pilot_indices,
                        const std::vector<float>& pilot_phases) {
        const size_t n = std::min(pilot_indices.size(), pilot_phases.size());
        if (n < 2) return slope_ema_;

        std::vector<size_t> steps;
        steps.reserve(n - 1);
        for (size_t i = 1; i < n; ++i)
            steps.push_back(pilot_indices[i] - pilot_indices[i - 1]);
        std::vector<size_t> sorted = steps;
        std::nth_element(sorted.begin(), sorted.begin() + static_cast<ptrdiff_t>(sorted.size() / 2),
                         sorted.end());
        const size_t median = sorted[sorted.size() / 2];
        const size_t split  = (median > 0) ? median * 4 : 1;

        std::vector<int>    freq(n);
        std::vector<size_t> run_ends;
        for (size_t i = 0; i < n; ++i)
            freq[i] = static_cast<int>(pilot_indices[i]);
        for (size_t i = 1; i < n; ++i)
            if (steps[i - 1] > split) run_ends.push_back(i);
        run_ends.push_back(n);

        const float instant = pilotPhaseSlope(freq, pilot_phases, run_ends);
        slope_ema_ = (1.f - cfg_.ema_alpha) * slope_ema_ +
                     cfg_.ema_alpha * instant;
        return slope_ema_;
    }

    /** Feed a window position measured some other way (e.g. the coarse search
     *  plus refinement in OFDMDemodulator, which stays valid past the
     *  |δ| ≤ N/(2·spacing) limit a bare regression is stuck with). Keeps
     *  slope_ema_ in the same units — radians per subcarrier — as the
     *  regression entry points, so timingSlopeNorm() is unchanged. */
    float setWindowOffset(float delta_samples, size_t fft_size) {
        if (fft_size == 0) return slope_ema_;
        const float instant = -2.f * static_cast<float>(M_PI) * delta_samples /
                              static_cast<float>(fft_size);
        slope_ema_ = (1.f - cfg_.ema_alpha) * slope_ema_ +
                     cfg_.ema_alpha * instant;
        return slope_ema_;
    }

    /** The caller moved its read pointer by `samples` (positive = advanced):
     *  every window position measured from now on is `samples` smaller, so
     *  the smoothed position moves with it instead of carrying the old frame
     *  of reference for the next few symbols. */
    void shiftWindow(float samples, size_t fft_size) {
        if (fft_size == 0) return;
        slope_ema_ += 2.f * static_cast<float>(M_PI) * samples /
                      static_cast<float>(fft_size);
    }

    /** Update the clock-RATE estimate from the drift of the window position
     *  between two consecutive symbols. `delta_samples` must be the running
     *  position INCLUDING any integer window corrections already applied by
     *  the caller, otherwise each correction reads as a rate impulse.
     *  Returns the smoothed rate in ppm. */
    float updateRate(float delta_samples, size_t symbol_len) {
        if (symbol_len == 0) return rate_ppm_;
        if (!have_prev_) {
            prev_delta_ = delta_samples;
            have_prev_  = true;
            return rate_ppm_;
        }
        const float drift = delta_samples - prev_delta_;
        prev_delta_ = delta_samples;
        const float instant = drift / static_cast<float>(symbol_len) * 1.0e6f;
        rate_ppm_ = (1.f - cfg_.rate_alpha) * rate_ppm_ +
                    cfg_.rate_alpha * instant;
        return rate_ppm_;
    }

    /** Sample-rate offset in TRUE parts per million (see updateRate). */
    float ratePpm() const { return rate_ppm_; }

    /** The pilot slope expressed as a normalized timing POSITION:
     *  −δ/N² × 1e6, where δ is the window error in samples. This is the error
     *  signal the SFO PI loop wants (it drives δ to zero); it is NOT a clock
     *  rate — see ratePpm() for that. */
    float timingSlopeNorm(size_t fft_size) const {
        if (fft_size == 0) return 0.f;
        const float frac = slope_ema_ /
            (2.f * static_cast<float>(M_PI) * static_cast<float>(fft_size));
        return frac * 1.0e6f;
    }

    /** Deprecated spelling of timingSlopeNorm(). The name says parts per
     *  million but the quantity is a window position, not a rate; kept so the
     *  existing SFO loop call sites keep compiling unchanged. */
    float slopePpm(size_t fft_size) const { return timingSlopeNorm(fft_size); }

    /** Window position in samples implied by the smoothed slope. */
    float windowOffsetSamples(size_t fft_size) const {
        return -slope_ema_ * static_cast<float>(fft_size) /
               (2.f * static_cast<float>(M_PI));
    }

    float slope() const { return slope_ema_; }

    void reset() {
        slope_ema_  = 0.f;
        rate_ppm_   = 0.f;
        prev_delta_ = 0.f;
        have_prev_  = false;
    }

    /** Forget the previous position only, keeping the smoothed slope and
     *  rate: the next updateRate() starts a new difference. For a gap in the
     *  symbol stream (a periodic preamble) that is not a new acquisition. */
    void restartRate() { have_prev_ = false; }

private:
    SROConfig cfg_;
    float slope_ema_  = 0.f;
    float rate_ppm_   = 0.f;
    float prev_delta_ = 0.f;
    bool  have_prev_  = false;
};

} // namespace gw
