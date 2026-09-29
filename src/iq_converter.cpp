/**
 * @file iq_converter.cpp
 * @brief I/Q upconversion, downconversion, and AGC
 */

#include "iq_converter.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <numeric>

namespace gw {

// =========================================================================
// Converter lowpass design
// =========================================================================

namespace {

constexpr double kPi = 3.14159265358979323846;

// Zeroth-order modified Bessel function of the first kind (power series;
// converges quickly for the beta range a Kaiser window uses).
double besselI0(double x) {
    const double q = 0.25 * x * x;
    double term = 1.0, sum = 1.0;
    for (int k = 1; k < 64; ++k) {
        term *= q / (static_cast<double>(k) * static_cast<double>(k));
        sum += term;
        if (term < 1e-12 * sum) break;
    }
    return sum;
}

// Kaiser's empirical window shape for a stopband attenuation of `atten_db`.
double kaiserBetaFor(double atten_db) {
    if (atten_db > 50.0) return 0.1102 * (atten_db - 8.7);
    if (atten_db >= 21.0)
        return 0.5842 * std::pow(atten_db - 21.0, 0.4) +
               0.07886 * (atten_db - 21.0);
    return 0.0;
}

// Kaiser's length estimate, N - 1 = (A - 8) / (2.285 * dw), with dw the
// transition width in radians/sample. Returns the odd length >= 1.
size_t kaiserLengthFor(double atten_db, double transition_hz, double fs) {
    const double dw = 2.0 * kPi * transition_hz / fs;
    if (!(dw > 0.0)) return 0;                     // no finite length exists
    const double order = std::ceil(std::max(atten_db - 8.0, 0.0) /
                                   (2.285 * dw));
    if (order > 1.0e6) return 0;                   // treat as unbounded
    size_t n = static_cast<size_t>(order) + 1;
    if (n % 2 == 0) ++n;
    return n;
}

// Transition width (Hz) a length-n Kaiser design achieves at `atten_db`
// (the same estimate solved for the width).
double kaiserTransitionFor(double atten_db, size_t n, double fs) {
    if (n < 2) return fs;                          // a single tap: none
    const double order = static_cast<double>(n - 1);
    return std::max(atten_db - 8.0, 0.0) / (2.285 * order) * fs / (2.0 * kPi);
}

// |H(f)| of a symmetric FIR, evaluated about its centre (real-valued).
double symmetricGain(const std::vector<float>& h, double f, double fs) {
    const double centre = 0.5 * static_cast<double>(h.size() - 1);
    const double w = 2.0 * kPi * f / fs;
    double acc = 0.0;
    for (size_t i = 0; i < h.size(); ++i)
        acc += static_cast<double>(h[i]) *
               std::cos(w * (static_cast<double>(i) - centre));
    return std::fabs(acc);
}

} // anonymous

IQFilterDesign designIQLowpass(double sample_rate, float pass_edge_hz,
                               float stop_edge_hz, float atten_db,
                               size_t max_taps, size_t forced_taps) {
    IQFilterDesign d;
    d.sample_rate       = sample_rate;
    d.pass_edge_hz      = std::max(pass_edge_hz, 0.f);
    d.requested_stop_hz = stop_edge_hz;
    d.target_atten_db   = std::max(atten_db, 0.f);
    if (!(sample_rate > 0.0)) return d;            // nothing sensible to do
    const double fs  = sample_rate;
    const double nyq = 0.5 * fs;
    const double fp  = static_cast<double>(d.pass_edge_hz);
    const double A   = static_cast<double>(d.target_atten_db);

    // Length: forced, or from the requested transition (bounded).
    size_t n = 0;
    if (forced_taps > 0) {
        n = forced_taps | 1u;                      // odd: integer group delay
        d.forced_length = true;
        d.required_taps = n;
    } else {
        const double tw = static_cast<double>(stop_edge_hz) - fp;
        d.required_taps = kaiserLengthFor(A, tw, fs);   // 0 = unbounded
        n = d.required_taps;
        if (n == 0 || (max_taps > 0 && n > max_taps)) {
            // No bound and no finite length (the stop edge is not above the
            // pass edge) degenerates to the pass-through below.
            n = std::max<size_t>(max_taps, 1);
            if (n % 2 == 0) --n;                   // stay within the bound
            d.length_limited = true;
        }
    }

    // Transition actually used: the requested one when the length allows
    // it, otherwise what this length achieves at the target attenuation —
    // anchored at the passband edge either way.
    const double tw = (d.forced_length || d.length_limited)
                    ? kaiserTransitionFor(A, n, fs)
                    : static_cast<double>(stop_edge_hz) - fp;
    const double cutoff = fp + 0.5 * tw;
    d.stop_edge_hz = static_cast<float>(fp + tw);
    d.cutoff_hz    = static_cast<float>(cutoff);
    d.kaiser_beta  = static_cast<float>(kaiserBetaFor(A));

    // A cutoff at or past Nyquist passes everything: the filter would only
    // add delay, so leave the design as a pass-through.
    if (n < 3 || cutoff >= nyq) return d;

    d.taps.assign(n, 0.f);
    const double fc_norm = cutoff / fs;
    const double centre  = 0.5 * static_cast<double>(n - 1);
    const double beta    = static_cast<double>(d.kaiser_beta);
    const double i0b     = besselI0(beta);
    double sum = 0.0;
    std::vector<double> h(n);
    for (size_t i = 0; i < n; ++i) {
        const double m = static_cast<double>(i) - centre;
        const double sinc = (std::fabs(m) < 1e-9) ? 2.0 * fc_norm
                          : std::sin(2.0 * kPi * fc_norm * m) / (kPi * m);
        const double r = m / centre;               // -1 .. 1
        const double w = besselI0(beta * std::sqrt(std::max(0.0, 1.0 - r * r))) / i0b;
        h[i] = sinc * w;
        sum += h[i];
    }
    for (size_t i = 0; i < n; ++i)                 // exact unity DC gain
        d.taps[i] = static_cast<float>(h[i] / sum);

    // Measure what the taps really do.
    constexpr int kGrid = 128;
    double worst_pass = 0.0;
    for (int k = 0; k <= kGrid; ++k) {
        const double f = fp * static_cast<double>(k) / kGrid;
        const double g = symmetricGain(d.taps, f, fs);
        worst_pass = std::max(worst_pass,
                              std::fabs(20.0 * std::log10(std::max(g, 1e-12))));
    }
    d.passband_dev_db = static_cast<float>(worst_pass);
    const double s0 = std::clamp(static_cast<double>(stop_edge_hz), 0.0, nyq);
    double worst_stop = 0.0;
    for (int k = 0; k <= kGrid; ++k) {
        const double f = s0 + (nyq - s0) * static_cast<double>(k) / kGrid;
        worst_stop = std::max(worst_stop, symmetricGain(d.taps, f, fs));
    }
    d.stopband_db = static_cast<float>(20.0 * std::log10(std::max(worst_stop, 1e-12)));
    return d;
}

size_t iqLowpassLength(double sample_rate, double transition_hz,
                       double atten_db) {
    if (!(sample_rate > 0.0)) return 0;
    return kaiserLengthFor(atten_db, transition_hz, sample_rate);
}

float iqFilterMeanGainDb(const IQFilterDesign& design, float f_lo_hz,
                         float f_hi_hz) {
    if (design.taps.empty() || !(design.sample_rate > 0.0)) return 0.f;
    constexpr int kGrid = 200;
    const double lo = static_cast<double>(f_lo_hz);
    const double hi = std::max(static_cast<double>(f_hi_hz), lo);
    double acc = 0.0;
    for (int k = 0; k <= kGrid; ++k) {
        const double f = lo + (hi - lo) * static_cast<double>(k) / kGrid;
        const double g = symmetricGain(design.taps, f, design.sample_rate);
        acc += g * g;
    }
    acc /= static_cast<double>(kGrid + 1);
    return static_cast<float>(10.0 * std::log10(std::max(acc, 1e-30)));
}

// =========================================================================
// IQUpconverter
// =========================================================================

IQUpconverter::IQUpconverter(uint32_t sample_rate, float center_freq)
    : fs_(sample_rate), fc_(center_freq)
{
    if (center_freq >= static_cast<float>(sample_rate) / 2.0f) {
        throw std::invalid_argument("Center freq must be < Nyquist");
    }
    nco_.setFrequency(fc_, static_cast<double>(fs_));
}

void IQUpconverter::upconvert(const ComplexBuf& baseband,
                               std::vector<float>& passband) {
    passband.resize(baseband.size());

    const bool filter = !lpf_taps_.empty();
    const size_t N = lpf_taps_.size();

    for (size_t n = 0; n < baseband.size(); ++n) {
        float i_in = baseband[n].real();
        float q_in = baseband[n].imag();

        if (filter) {
            // Push into circular delay lines and compute FIR output.
            bb_delay_i_[bb_delay_pos_] = i_in;
            bb_delay_q_[bb_delay_pos_] = q_in;
            float acc_i = 0.f, acc_q = 0.f;
            size_t idx = bb_delay_pos_;
            for (size_t k = 0; k < N; ++k) {
                acc_i += lpf_taps_[k] * bb_delay_i_[idx];
                acc_q += lpf_taps_[k] * bb_delay_q_[idx];
                idx = (idx == 0) ? (N - 1) : (idx - 1);
            }
            i_in = acc_i;
            q_in = acc_q;
            bb_delay_pos_ = (bb_delay_pos_ + 1) % N;
        }

        float cos_val, sin_val;
        nco_.stepRealImag(cos_val, sin_val);   // table NCO; advances phase (#67)

        // y[n] = I[n]*cos(ωn) - Q[n]*sin(ωn)
        passband[n] = i_in * cos_val - q_in * sin_val;
    }
}

void IQUpconverter::setLPF(const IQFilterDesign& design) {
    lpf_taps_ = design.taps;
    bb_delay_i_.assign(lpf_taps_.size(), 0.f);
    bb_delay_q_.assign(lpf_taps_.size(), 0.f);
    bb_delay_pos_ = 0;
}

void IQUpconverter::setLPF(float signal_bw, size_t num_taps) {
    if (num_taps == 0) {
        lpf_taps_.clear();
        bb_delay_i_.clear();
        bb_delay_q_.clear();
        bb_delay_pos_ = 0;
        return;
    }
    if (num_taps < 3) num_taps = 3;
    if (num_taps % 2 == 0) ++num_taps;  // keep symmetric for linear phase

    // The baseband LPF cutoff = one-sided signal bandwidth + 10% guard.
    // After upconvert this becomes a bandpass centered at fc with the
    // same cutoff per side, so signal_bw maps directly to mask edges.
    float cutoff = signal_bw * 1.1f;
    designLPF(cutoff, num_taps);
    bb_delay_i_.assign(num_taps, 0.f);
    bb_delay_q_.assign(num_taps, 0.f);
    bb_delay_pos_ = 0;
}

void IQUpconverter::designLPF(float cutoff_hz, size_t num_taps) {
    lpf_taps_.assign(num_taps, 0.f);
    double fc_norm = static_cast<double>(cutoff_hz) /
                     static_cast<double>(fs_);
    int M = static_cast<int>(num_taps - 1);
    double center = static_cast<double>(M) / 2.0;
    double sum = 0.0;
    for (size_t i = 0; i < num_taps; ++i) {
        double n = static_cast<double>(i) - center;
        double h;
        if (std::abs(n) < 1e-10) {
            h = 2.0 * fc_norm;
        } else {
            h = std::sin(2.0 * 3.14159265358979 * fc_norm * n) /
                (3.14159265358979 * n);
        }
        // Blackman window — same shape as the RX LPF for consistent
        // stopband suppression on both ends of the chain.
        double w = 0.42 - 0.5 * std::cos(2.0 * 3.14159265358979 *
                   static_cast<double>(i) / static_cast<double>(M)) +
                   0.08 * std::cos(4.0 * 3.14159265358979 *
                   static_cast<double>(i) / static_cast<double>(M));
        lpf_taps_[i] = static_cast<float>(h * w);
        sum += h * w;
    }
    if (sum != 0.0) {
        for (auto& t : lpf_taps_) t /= static_cast<float>(sum);
    }
}

void IQUpconverter::reset() {
    nco_.reset();
    std::fill(bb_delay_i_.begin(), bb_delay_i_.end(), 0.f);
    std::fill(bb_delay_q_.begin(), bb_delay_q_.end(), 0.f);
    bb_delay_pos_ = 0;
}

// =========================================================================
// IQDownconverter
// =========================================================================

IQDownconverter::IQDownconverter(uint32_t sample_rate, float center_freq,
                                  const IQFilterDesign& lpf)
    : fs_(sample_rate), fc_(center_freq), lpf_taps_(lpf.taps),
      delay_pos_(0)
{
    if (center_freq >= static_cast<float>(sample_rate) / 2.0f) {
        throw std::invalid_argument("Center freq must be < Nyquist");
    }
    nco_.setFrequency(fc_, static_cast<double>(fs_));
    delay_i_.assign(lpf_taps_.size(), 0.f);
    delay_q_.assign(lpf_taps_.size(), 0.f);
}

IQDownconverter::IQDownconverter(uint32_t sample_rate, float center_freq,
                                  float signal_bw, size_t filter_taps)
    : fs_(sample_rate), fc_(center_freq), delay_pos_(0)
{
    if (center_freq >= static_cast<float>(sample_rate) / 2.0f) {
        throw std::invalid_argument("Center freq must be < Nyquist");
    }
    nco_.setFrequency(fc_, static_cast<double>(fs_));

    // Ensure an odd number of taps, at least 3 (a 1-tap Blackman window has
    // M = 0 and divides by zero; the upconverter's legacy path clamps too).
    if (filter_taps < 3) filter_taps = 3;
    if (filter_taps % 2 == 0) filter_taps++;

    // Design LPF with cutoff at signal bandwidth + 10% guard
    float cutoff = signal_bw * 1.1f;
    designLPF(cutoff, filter_taps);

    delay_i_.resize(filter_taps, 0.f);
    delay_q_.resize(filter_taps, 0.f);
}

void IQDownconverter::designLPF(float cutoff_hz, size_t num_taps) {
    lpf_taps_.resize(num_taps);

    double fc_norm = static_cast<double>(cutoff_hz) / static_cast<double>(fs_);
    int M = static_cast<int>(num_taps - 1);
    double center = static_cast<double>(M) / 2.0;

    double sum = 0.0;
    for (size_t i = 0; i < num_taps; ++i) {
        double n = static_cast<double>(i) - center;

        // Sinc function
        double h;
        if (std::abs(n) < 1e-10) {
            h = 2.0 * fc_norm;
        } else {
            h = std::sin(2.0 * 3.14159265358979 * fc_norm * n) /
                (3.14159265358979 * n);
        }

        // Blackman window
        double w = 0.42 - 0.5 * std::cos(2.0 * 3.14159265358979 *
                   static_cast<double>(i) / static_cast<double>(M)) +
                   0.08 * std::cos(4.0 * 3.14159265358979 *
                   static_cast<double>(i) / static_cast<double>(M));

        lpf_taps_[i] = static_cast<float>(h * w);
        sum += h * w;
    }

    // Normalize for unity gain at DC
    for (auto& t : lpf_taps_) t /= static_cast<float>(sum);
}

void IQDownconverter::downconvert(const float* passband, size_t num_samples,
                                   ComplexBuf& baseband) {
    baseband.resize(num_samples);

    size_t ntaps = lpf_taps_.size();

    for (size_t n = 0; n < num_samples; ++n) {
        float cos_val, sin_val;
        nco_.stepRealImag(cos_val, sin_val);   // table NCO; advances phase (#67)

        // Mix down: multiply by 2*cos and -2*sin
        float mix_i =  2.0f * passband[n] * cos_val;
        float mix_q = -2.0f * passband[n] * sin_val;

        if (ntaps == 0) {                     // pass-through design
            baseband[n] = ComplexSample(mix_i, mix_q);
            continue;
        }

        // Push into delay lines
        delay_i_[delay_pos_] = mix_i;
        delay_q_[delay_pos_] = mix_q;

        // FIR filter (circular buffer convolution)
        float out_i = 0.f, out_q = 0.f;
        size_t idx = delay_pos_;
        for (size_t t = 0; t < ntaps; ++t) {
            out_i += delay_i_[idx] * lpf_taps_[t];
            out_q += delay_q_[idx] * lpf_taps_[t];
            if (idx == 0) idx = ntaps - 1;
            else idx--;
        }

        baseband[n] = ComplexSample(out_i, out_q);

        delay_pos_ = (delay_pos_ + 1) % ntaps;
    }
}

void IQDownconverter::reset() {
    nco_.reset();
    delay_pos_ = 0;
    std::fill(delay_i_.begin(), delay_i_.end(), 0.f);
    std::fill(delay_q_.begin(), delay_q_.end(), 0.f);
}

// =========================================================================
// AGC
// =========================================================================

AGC::AGC(uint32_t sample_rate, const AGCConfig& cfg)
    : fs_(sample_rate), cfg_(cfg), est_rms_(0.f)
{
    gain_db_ = cfg_.initial_gain;
    min_gain_db_ = std::min(cfg_.min_gain, cfg_.max_gain);
    max_gain_db_ = std::max(cfg_.min_gain, cfg_.max_gain);
    gain_db_ = std::clamp(gain_db_, min_gain_db_, max_gain_db_);
    gain_ = std::pow(10.f, gain_db_ / 20.f);

    // Smoothing coefficients from time constants
    // alpha = 1 - exp(-1 / (fs * tau))
    float tau_attack  = std::max(cfg_.attack_ms, 1e-3f) / 1000.f;
    float tau_release = std::max(cfg_.release_ms, 1e-3f) / 1000.f;
    alpha_attack_  = 1.f - std::exp(-1.f / (static_cast<float>(fs_) * tau_attack));
    alpha_release_ = 1.f - std::exp(-1.f / (static_cast<float>(fs_) * tau_release));

    block_size_ = cfg_.block_size ? static_cast<size_t>(cfg_.block_size)
                                  : kDefaultBlock;
}

namespace {
inline float compoundAlpha(float per_sample_alpha, size_t n) {
    // 1 - (1-a)^n without pow() blowups for large n.
    if (per_sample_alpha >= 1.f) return 1.f;
    double keep = std::pow(1.0 - static_cast<double>(per_sample_alpha),
                           static_cast<double>(n));
    return static_cast<float>(1.0 - keep);
}
} // anonymous

void AGC::setBlockSize(size_t n) {
    if (n == 0) n = kDefaultBlock;
    if (n == block_size_) return;
    block_size_ = n;
    // Drop the partial block rather than fold a differently-sized average
    // into the level estimate.
    block_fill_ = 0;
    block_acc_  = 0.0;
}

// Fold one completed block into the level estimate, then step the gain in
// the dB domain by at most cfg_.max_step_db. Working in dB makes the step
// limit a constant ratio per block regardless of how far off the level is,
// so a 40 dB error is corrected at a fixed dB/second instead of collapsing
// almost entirely inside the first block.
void AGC::updateGain(float block_power, size_t n) {
    // Digital silence carries no level information: it never primes the
    // level estimate or seeds the gain, so the first real measurement still
    // gets to do both.
    const bool has_level = block_power > 1e-20f;

    // The gain is seeded outright from the first block that is measured
    // while the loop is free to move — not from the first block measured at
    // all. A loop locked before it has ever set a gain (SoundcardModem locks
    // it while the squelch is shut, and the squelch starts shut) would
    // otherwise come out of the lock with the arbitrary initial gain and
    // slew from there at max_step_db per block: about 60 blocks for a 30 dB
    // error, with the preamble arriving while the gain is still walking.
    const bool seed_gain = !gain_primed_ && !locked_ && has_level;

    if (!level_primed_ || seed_gain) {
        // Nothing to smooth against yet (or the gain is being seeded and must
        // be set from THIS block, not from a level estimate that spent the
        // lock averaging the idle floor): take the block's level outright.
        // Smoothing it up from zero instead left the loop several dB off for
        // the first frames, and the gain was then still walking while the
        // preamble channel estimate was taken.
        if (!has_level) return;
        est_rms_ = std::sqrt(block_power);
        level_primed_ = true;
    } else {
        const float alpha = compoundAlpha(
            (block_power > est_rms_ * est_rms_) ? alpha_attack_
                                                : alpha_release_, n);
        float est_power = est_rms_ * est_rms_;
        est_power = (1.f - alpha) * est_power + alpha * block_power;
        est_rms_ = std::sqrt(std::max(est_power, 1e-20f));
    }

    // Locked: the level estimate keeps running, the gain does not move. Nor
    // does a gain that has not been seeded yet, on a block that cannot seed
    // it (digital silence): the next real measurement sets it outright.
    if (locked_) return;
    if (!gain_primed_ && !seed_gain) return;
    if (est_rms_ <= 1e-10f) return;

    const float target_db = 20.f * std::log10(std::max(cfg_.target_rms, 1e-10f));
    const float level_db  = 20.f * std::log10(est_rms_);
    const float desired_db = target_db - level_db;
    const float err_db = desired_db - gain_db_;

    // err < 0 means the input got louder and the gain must come down: that
    // is the attack direction.
    const float loop_alpha = compoundAlpha(
        (err_db < 0.f) ? alpha_attack_ : alpha_release_, n);
    float step;
    if (seed_gain) {
        // First measurement the loop may act on since a reset: there is no
        // prior gain decision to rate-limit against, so seed the loop from it
        // directly instead of slewing from an arbitrary initial gain across
        // the first frames.
        step = err_db;
        gain_primed_ = true;
    } else {
        const float step_cap = std::max(cfg_.max_step_db, 1e-3f);
        step = std::clamp(loop_alpha * err_db, -step_cap, step_cap);
    }

    gain_db_ = std::clamp(gain_db_ + step, min_gain_db_, max_gain_db_);
    gain_ = std::pow(10.f, gain_db_ / 20.f);
}

void AGC::process(float* samples, size_t num_samples) {
    size_t i = 0;
    while (i < num_samples) {
        const size_t take = std::min(block_size_ - block_fill_, num_samples - i);
        // Measure and scale with the SAME constant gain across the block.
        for (size_t k = 0; k < take; ++k) {
            const float x = samples[i + k];
            block_acc_ += static_cast<double>(x) * x;
            samples[i + k] = x * gain_;
        }
        block_fill_ += take;
        i += take;
        if (block_fill_ == block_size_) {
            updateGain(static_cast<float>(block_acc_ /
                                          static_cast<double>(block_size_)),
                       block_size_);
            block_fill_ = 0;
            block_acc_  = 0.0;
        }
    }
}

void AGC::process(ComplexBuf& samples) {
    const size_t num_samples = samples.size();
    size_t i = 0;
    while (i < num_samples) {
        const size_t take = std::min(block_size_ - block_fill_, num_samples - i);
        for (size_t k = 0; k < take; ++k) {
            ComplexSample& s = samples[i + k];
            block_acc_ += static_cast<double>(std::norm(s));
            s *= gain_;
        }
        block_fill_ += take;
        i += take;
        if (block_fill_ == block_size_) {
            updateGain(static_cast<float>(block_acc_ /
                                          static_cast<double>(block_size_)),
                       block_size_);
            block_fill_ = 0;
            block_acc_  = 0.0;
        }
    }
}

void AGC::reset() {
    gain_db_ = std::clamp(cfg_.initial_gain, min_gain_db_, max_gain_db_);
    gain_ = std::pow(10.f, gain_db_ / 20.f);
    est_rms_ = 0.f;
    block_fill_ = 0;
    block_acc_  = 0.0;
    level_primed_ = false;
    gain_primed_  = false;
    locked_ = false;
}

} // namespace gw
