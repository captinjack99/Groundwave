/**
 * @file sfo_resampler.hpp
 * @brief Arbitrary-ratio fractional resampler + sample-rate-offset (SFO)
 *        control loop for the RX path.
 *
 * Two soundcard clocks are never identical: the RX samples the air at
 * f_rx = (1 + ε)·f_tx for some small ε (tens of ppm). Left uncorrected the
 * fixed-length OFDM symbol extraction slides off the true symbol grid, the
 * FFT window misaligns, ICI grows, and a long transmission periodically
 * loses lock. The demodulator measures where its FFT window sits against
 * the set point in the cyclic prefix (OFDMDemodulator::
 * smoothedWindowOffsetSamples(), from the pilot phase slope); under a clock
 * offset that position ramps. This class is the actuator that closes the
 * loop.
 *
 * Mechanism: a streaming cubic (Catmull-Rom) interpolator resamples the
 * incoming baseband by a ratio of `step_` input samples per output sample.
 * `step_ = 1` is pass-through (a fixed group delay). A second-order PI loop
 * (trackWindow(), or the older nudge()) sets `step_` from the position
 * error: the integral term converges to ε and stops the ramp, the
 * proportional term damps the loop, so once the error is driven to zero the
 * corrector holds the exact clock ratio.
 *
 * The interpolation kernel is cubic Catmull-Rom (4-tap). The correction is a
 * tiny, slowly-varying fractional delay, so the interpolation error is
 * negligible and any static passband coloration is absorbed by the channel
 * equalizer.
 */
#pragma once

#include "types.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace gw {

class SFOResampler {
public:
    SFOResampler() { reset(); }

    /** Clear all filter + loop state. */
    void reset() {
        h0_ = h1_ = h2_ = h3_ = ComplexSample(0.f, 0.f);
        mu_ = 0.0;
        primed_ = 0;
        step_ = 1.0;
        correction_ppm_ = 0.0;
        integ_ = 0.0;
    }

    /** Back to the nominal ratio with nothing in the loop. The filter keeps
     *  its samples and its phase, so the output goes on without a break. */
    void clearLoop() {
        step_ = 1.0;
        correction_ppm_ = 0.0;
        integ_ = 0.0;
    }

    /** No update to make: hold the clock offset rateEstimatePpm() reads and
     *  correct no window error. The loop goes on from there. */
    void rest() {
        correction_ppm_ = integ_;
        step_ = 1.0 + correction_ppm_ * 1e-6;
    }

    /** Resample `in` (n_in samples) into `out` (appended). The number of
     *  outputs is approximately n_in / step_; it varies by ±1 as the
     *  fractional phase carries. State persists across calls (streaming). */
    void process(const ComplexSample* in, size_t n_in, ComplexBuf& out) {
        for (size_t i = 0; i < n_in; ++i) {
            // Slide the 4-sample history window: h0 oldest .. h3 newest.
            h0_ = h1_; h1_ = h2_; h2_ = h3_; h3_ = in[i];
            if (primed_ < 3) { ++primed_; continue; }  // need 4 taps
            // Emit every output whose position falls in the [h1,h2) segment.
            while (mu_ < 1.0) {
                out.push_back(cubic(h0_, h1_, h2_, h3_, static_cast<float>(mu_)));
                mu_ += step_;
            }
            mu_ -= 1.0;  // advance to the next input segment
        }
    }

    void process(const ComplexBuf& in, ComplexBuf& out) {
        process(in.data(), in.size(), out);
    }

    /** Drive the resampling ratio from a residual SFO measurement (the
     *  pilot-slope `clockPpm()`), via a 2nd-order PI timing-recovery loop.
     *
     *  Under a clock offset ε the window timing error δ RAMPS (∝ symbol
     *  index) and the pilot slope `y` measures δ. This is the classic
     *  phase(δ)/frequency(ε) tracking problem: the integral term supplies the
     *  constant rate r→ε that stops the ramp (zeroing the steady-state slope),
     *  and the proportional term damps the 2nd-order loop. `kp`/`ki` carry the
     *  loop sign. Feed the RAW slope (run the SRO with ema_alpha≈1) — the loop
     *  does its own filtering. Call once per demodulated symbol/codeword. */
    void nudge(float y, float kp, float ki) {
        integ_ += static_cast<double>(ki) * static_cast<double>(y);
        if (integ_ >  600.0) integ_ =  600.0;   // anti-windup
        if (integ_ < -600.0) integ_ = -600.0;
        double r = static_cast<double>(kp) * static_cast<double>(y) + integ_;
        if (r >  600.0) r =  600.0;
        if (r < -600.0) r = -600.0;
        correction_ppm_ = r;
        step_ = 1.0 + correction_ppm_ * 1e-6;
    }

    /** The same PI loop with its gains expressed per OFDM symbol, so that it
     *  behaves the same at every FFT size and however many symbols pass
     *  between updates. nudge() takes the pilot-slope position scaled by
     *  1/N² and fixed per-call gains, so its gain grows with the update
     *  interval and falls with the square of the FFT size (measured at
     *  ±150 ppm, updated once per codeword: 109–439 symbols to settle within
     *  10 % at FFT 64 and 256, 731 symbols with a 9.6-sample window
     *  excursion at FFT 1024).
     *
     *  @param err_samples     FFT-window position minus its set point, in
     *                         samples, positive = the window opens early
     *                         (OFDMDemodulator::smoothedWindowOffsetSamples():
     *                         measured at 5 dB per-sample SNR, QPSK, FFT 256,
     *                         the rate estimate jitters 30-45 % less than with
     *                         the per-symbol windowOffsetSamples(), at the
     *                         same settling time).
     *  @param interval_samples samples (at this resampler's output) since the
     *                         previous update: the frame just decoded,
     *                         its preamble included.
     *  @param symbol_samples  samples per OFDM symbol (FFT + CP).
     *
     *  Per update of S = interval/symbol symbols the proportional gain is
     *  a = min(kTrackGainPerSymbol · S, 1) and the integral gain b = a²/4,
     *  the critically damped choice for this loop (double pole at 1 − a/2),
     *  so the window error decays with a time constant of about
     *  2 / kTrackGainPerSymbol symbols whatever the cadence, and never
     *  oscillates. a is capped at 1 (the whole error corrected in one update)
     *  for very long frames. */
    void trackWindow(float err_samples, double interval_samples,
                     double symbol_samples) {
        if (!(interval_samples > 0.0) || !(symbol_samples > 0.0) ||
            !std::isfinite(err_samples)) {
            return;
        }
        const double S = interval_samples / symbol_samples;
        const double a = std::min(kTrackGainPerSymbol * S, 1.0);
        const double b = 0.25 * a * a;
        // Error in samples over the interval, as a rate in ppm.
        const double e_ppm = static_cast<double>(err_samples) * 1e6 /
                             interval_samples;
        integ_ += b * e_ppm;
        if (integ_ >  kMaxCorrectionPpm) integ_ =  kMaxCorrectionPpm;
        if (integ_ < -kMaxCorrectionPpm) integ_ = -kMaxCorrectionPpm;
        double r = a * e_ppm + integ_;
        if (r >  kMaxCorrectionPpm) r =  kMaxCorrectionPpm;
        if (r < -kMaxCorrectionPpm) r = -kMaxCorrectionPpm;
        correction_ppm_ = r;
        step_ = 1.0 + correction_ppm_ * 1e-6;
    }

    /** Per-symbol proportional gain of trackWindow(): the error time
     *  constant is about 2 / kTrackGainPerSymbol = 80 symbols. At FFT 256
     *  with an update every 12 symbols (the cadence sfo_test validates
     *  nudge() at) it gives a = 0.30, b = 0.0225, against nudge()'s
     *  a = 0.316, b = 0.026 there. */
    static constexpr double kTrackGainPerSymbol = 0.025;
    /** Largest correction either loop applies, in ppm. */
    static constexpr double kMaxCorrectionPpm = 600.0;

    /** The loop's estimate of the clock offset: the integral term alone, in
     *  ppm. The applied correction (correctionPpm()) adds the proportional
     *  term, which follows every wobble of the position measurement. */
    double rateEstimatePpm() const { return integ_; }

    /** Directly set the resampling ratio (input samples per output). Used by
     *  test harnesses to inject a known offset. */
    void setStep(double step) { step_ = step; }

    double step() const { return step_; }
    /** The correction being applied, in ppm: the loop's proportional term
     *  plus its integral (rateEstimatePpm(), the running estimate of ε). */
    double correctionPpm() const { return correction_ppm_; }

private:
    // Catmull-Rom cubic interpolation at fractional position mu in [0,1)
    // between y1 and y2 (using neighbours y0,y3). Real coefficients applied
    // to complex samples.
    static ComplexSample cubic(const ComplexSample& y0, const ComplexSample& y1,
                               const ComplexSample& y2, const ComplexSample& y3,
                               float mu) {
        float mu2 = mu * mu;
        float mu3 = mu2 * mu;
        float c0 = -0.5f * mu3 + mu2 - 0.5f * mu;           // weight y0
        float c1 =  1.5f * mu3 - 2.5f * mu2 + 1.0f;         // weight y1
        float c2 = -1.5f * mu3 + 2.0f * mu2 + 0.5f * mu;    // weight y2
        float c3 =  0.5f * mu3 - 0.5f * mu2;                // weight y3
        return c0 * y0 + c1 * y1 + c2 * y2 + c3 * y3;
    }

    ComplexSample h0_, h1_, h2_, h3_;
    double mu_;             // fractional phase within the current [h1,h2) segment
    double step_;           // input samples consumed per output sample
    double correction_ppm_; // current loop correction (ppm) = resampler rate
    double integ_ = 0.0;    // PI integral state (ppm), ≈ ε at lock
    int    primed_;         // history fill counter (0..3)
};

} // namespace gw
