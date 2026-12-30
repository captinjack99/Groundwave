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
 * Mechanism: a streaming windowed-sinc interpolator resamples the incoming
 * baseband by a ratio of `step_` input samples per output sample. `step_ = 1`
 * is pass-through, exact, kDelay samples late. A second-order PI loop
 * (trackWindow(), or the older nudge()) sets `step_` from the position
 * error: the integral term converges to ε and stops the ramp, the
 * proportional term damps the loop, so once the error is driven to zero the
 * corrector holds the exact clock ratio.
 *
 * The place between two input samples runs through its whole range all the
 * time, once a second at 20 ppm and 48 kHz, so whatever the kernel does to the
 * band's edges between samples moves the channel under the equalizer. The used
 * carriers reach 0.45 of the sample rate: up to there the kernel (48 taps,
 * Kaiser window) is a pure delay to within -65 dB. A 4-tap cubic is 12.7 dB down
 * there halfway between samples, and cost a tenth of the codewords of 64-QAM
 * 2/3 at any clock offset.
 */
#pragma once

#include "types.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace gw {

class SFOResampler {
public:
    /** Inputs that have to follow a sample before it can come out. The first
     *  output is the first input, and output k of a pass-through is input k. */
    static constexpr size_t kDelay = 24;

    SFOResampler() { reset(); }

    /** Clear all filter + loop state. */
    void reset() {
        re_.fill(0.f);
        im_.fill(0.f);
        pos_ = 0;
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
            // Every sample is held twice, so that the last kTaps stand in one
            // piece from pos_ on, the oldest first.
            re_[pos_] = re_[pos_ + kTaps] = in[i].real();
            im_[pos_] = im_[pos_ + kTaps] = in[i].imag();
            pos_ = (pos_ + 1) % kTaps;
            if (primed_ < kDelay) { ++primed_; continue; }
            // Emit every output whose position falls between the two middle samples.
            while (mu_ < 1.0) {
                out.push_back(between(mu_));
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
    static constexpr size_t kTaps   = 2 * kDelay;
    static constexpr size_t kPhases = 256;   // linear between them: -94 dB
    static constexpr double kBeta   = 7.0;   // the least error up to 0.45 of the rate

    /// The kernel at kPhases + 1 places between two samples, kTaps values each,
    /// each place's values summing to 1.
    static const std::vector<float>& kernel() {
        static const std::vector<float> table = [] {
            const double pi = 3.14159265358979323846;
            auto bessel = [](double x) {   // I0
                double sum = 1.0, term = 1.0;
                for (int k = 1; k < 40; ++k) { term *= (x / (2.0 * k)) * (x / (2.0 * k)); sum += term; }
                return sum;
            };
            std::vector<float> t((kPhases + 1) * kTaps);
            for (size_t p = 0; p <= kPhases; ++p) {
                std::array<double, kTaps> v{};
                double sum = 0.0;
                for (size_t k = 0; k < kTaps; ++k) {
                    const double x = static_cast<double>(k) - static_cast<double>(kDelay - 1) -
                                     static_cast<double>(p) / static_cast<double>(kPhases);
                    const double r = x / static_cast<double>(kDelay);
                    const double w = bessel(kBeta * std::sqrt(std::max(0.0, 1.0 - r * r))) / bessel(kBeta);
                    const bool whole = p == 0 || p == kPhases;   // on a sample: that sample
                    v[k] = whole ? (std::fabs(x) < 0.5 ? 1.0 : 0.0) : w * std::sin(pi * x) / (pi * x);
                    sum += v[k];
                }
                for (size_t k = 0; k < kTaps; ++k) t[p * kTaps + k] = static_cast<float>(v[k] / sum);
            }
            return t;
        }();
        return table;
    }

    /// The signal at `mu`, 0 to 1, of the way between the two middle samples held.
    ComplexSample between(double mu) const {
        const double at = mu * static_cast<double>(kPhases);
        const size_t p = std::min(static_cast<size_t>(at), kPhases - 1);
        const float  f = static_cast<float>(at - static_cast<double>(p));
        const float* a = kernel().data() + p * kTaps;
        const float* b = a + kTaps;
        const float* r = re_.data() + pos_;
        const float* i = im_.data() + pos_;
        float sr[4] = {}, si[4] = {};
        for (size_t k = 0; k < kTaps; k += 4)
            for (size_t l = 0; l < 4; ++l) {
                const float c = a[k + l] + f * (b[k + l] - a[k + l]);
                sr[l] += c * r[k + l];
                si[l] += c * i[k + l];
            }
        return ComplexSample((sr[0] + sr[1]) + (sr[2] + sr[3]), (si[0] + si[1]) + (si[2] + si[3]));
    }

    std::array<float, 2 * kTaps> re_, im_;   // the last kTaps inputs, twice
    size_t pos_;            // the oldest of them
    double mu_;             // fractional phase between the two middle samples
    double step_;           // input samples consumed per output sample
    double correction_ppm_; // current loop correction (ppm) = resampler rate
    double integ_ = 0.0;    // PI integral state (ppm), ≈ ε at lock
    size_t primed_;         // inputs held back so far, up to kDelay
};

} // namespace gw
