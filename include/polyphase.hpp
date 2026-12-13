/**
 * @file polyphase.hpp
 * @brief Polyphase decimator, interpolator, and rational-rate resampler.
 *
 * All three share one prototype design rule. The prototype always runs at
 * the HIGH rate of the conversion (input rate for a decimator, L-upsampled
 * rate for an interpolator or a rational resampler) and must suppress
 * everything above the LOW rate's Nyquist:
 *
 *   ratio r        = M (decimator), L (interpolator), max(L,M) (rational)
 *   stopband edge  = 0.5 / r        (cycles/sample of the high rate)
 *   transition     = `transition_bw` / r
 *   -6 dB cutoff   = stopband edge - transition/2
 *
 * `transition_bw` is a fraction of the LOW rate, so the realised transition
 * band is the same fraction of the usable output bandwidth at every ratio.
 * The Kaiser length therefore scales with r: at the defaults (0.05, 80 dB)
 * the prototype is ~102 taps per polyphase branch whatever L and M are.
 * Fixing the length instead (the old behaviour) made the design spec
 * infeasible as the ratio grew — at r >= 102 a branch held a single tap and
 * an "interpolator" degenerated into a zero-order hold.
 *
 * Each object measures the stopband attenuation its own taps actually
 * achieve (`measuredStopbandDb()`) and complains on stderr if the design
 * fell short of the requested `stopband_db`, so an infeasible spec fails
 * loudly instead of silently aliasing.
 */
#pragma once

#include "types.hpp"
#include <vector>
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <cstdint>
#include <numeric>
#include <stdexcept>

namespace gw {

struct PolyphaseConfig {
    float transition_bw = 0.05f;  ///< Transition band as a fraction of the LOW rate
    float stopband_db   = 80.0f;  ///< Stopband attenuation
    float gain          = 1.0f;   ///< DC gain of prototype
};

namespace polyphase_detail {

/// Upper bound on prototype length. 2^19 taps is 2 MiB of float; beyond
/// that the design is widened (with a warning) rather than allocated.
constexpr size_t MAX_PROTO_TAPS = 1u << 19;

// Modified Bessel I0 series — accurate enough for window design
inline double besselI0(double x) {
    double sum = 1.0, term = 1.0;
    double xh2 = x * x * 0.25;
    for (int k = 1; k < 60; ++k) {
        term *= xh2 / static_cast<double>(k * k);
        sum += term;
        if (term < sum * 1e-12) break;
    }
    return sum;
}

inline std::vector<float> kaiserSinc(size_t length, double cutoff_norm,
                                      double beta, double gain) {
    std::vector<float> taps(length);
    double i0_beta = besselI0(beta);
    double mid = (length - 1) * 0.5;
    double sum = 0.0;
    std::vector<double> tmp(length);
    for (size_t i = 0; i < length; ++i) {
        double x = static_cast<double>(i) - mid;
        double arg = M_PI * 2.0 * cutoff_norm * x;
        double sinc = (std::abs(arg) < 1e-12) ? 1.0 : std::sin(arg) / arg;
        double r = (length > 1) ? (2.0 * x / static_cast<double>(length - 1)) : 0.0;
        double w = besselI0(beta * std::sqrt(std::max(0.0, 1.0 - r * r))) / i0_beta;
        tmp[i] = 2.0 * cutoff_norm * sinc * w;
        sum += tmp[i];
    }
    // Normalise to an exact DC gain. Truncation and windowing otherwise
    // leave a ratio-dependent DC error (it reached 0.42 at M=147 before).
    double norm = (std::abs(sum) > 1e-12) ? gain / sum : gain;
    for (size_t i = 0; i < length; ++i)
        taps[i] = static_cast<float>(tmp[i] * norm);
    return taps;
}

inline double kaiserBeta(double stopband_db) {
    double A = stopband_db;
    if (A > 50.0) return 0.1102 * (A - 8.7);
    if (A >= 21.0) return 0.5842 * std::pow(A - 21.0, 0.4) + 0.07886 * (A - 21.0);
    return 0.0;
}

/** Kaiser length for a transition width expressed in cycles/sample of the
 *  rate the filter actually runs at. */
inline size_t kaiserLength(double transition_norm, double stopband_db) {
    double df = std::max(transition_norm, 1e-9);
    double n = std::ceil((stopband_db - 8.0) / (14.36 * df)) + 1.0;
    if (n < 3.0) n = 3.0;
    return static_cast<size_t>(n);
}

/** Magnitude response in dB, relative to `dc_gain`, at normalised
 *  frequency `f` (cycles/sample of the rate the taps run at). */
inline double responseDb(const std::vector<float>& taps, double f,
                         double dc_gain) {
    double re = 0.0, im = 0.0;
    const double w = 2.0 * M_PI * f;
    for (size_t n = 0; n < taps.size(); ++n) {
        double ph = w * static_cast<double>(n);
        re += taps[n] * std::cos(ph);
        im -= taps[n] * std::sin(ph);
    }
    double mag = std::sqrt(re * re + im * im) / std::max(1e-30, std::abs(dc_gain));
    return 20.0 * std::log10(std::max(mag, 1e-30));
}

/** Worst (least negative) response anywhere in [stop_start, 0.5]. */
inline float measureStopbandDb(const std::vector<float>& taps,
                               double stop_start, double dc_gain) {
    constexpr int NPTS = 33;
    double worst = -1e30;
    for (int i = 0; i < NPTS; ++i) {
        double f = stop_start + (0.5 - stop_start) *
                   (static_cast<double>(i) / static_cast<double>(NPTS - 1));
        worst = std::max(worst, responseDb(taps, f, dc_gain));
    }
    return static_cast<float>(worst);
}

/** Designed prototype plus the numbers needed to check it. */
struct Prototype {
    std::vector<float> taps;
    double cutoff_norm   = 0.0;   ///< -6 dB point (cycles/sample, high rate)
    double stop_start    = 0.5;   ///< First stopband frequency
    float  measured_db   = 0.f;   ///< Realised worst-case stopband (dB, negative)
};

/**
 * Design the anti-alias / anti-image prototype for a rate change of `ratio`.
 * @param ratio  M, L, or max(L,M) — the factor whose Nyquist must survive.
 * @param align  Round the length up to a multiple of this (the polyphase
 *               branch count).
 * @param gain   Required DC gain of the whole prototype.
 * @param who    Label used in the warning if the spec cannot be met.
 */
inline Prototype designPrototype(size_t ratio, size_t align,
                                 const PolyphaseConfig& cfg,
                                 double gain, const char* who) {
    Prototype p;
    if (ratio == 0) ratio = 1;
    if (align == 0) align = 1;

    const double r = static_cast<double>(ratio);
    // transition_bw is a fraction of the LOW rate; convert to the high rate.
    double tb = static_cast<double>(cfg.transition_bw);
    if (!(tb > 0.0)) tb = 0.05;
    if (tb > 0.5) tb = 0.5;          // keep a real passband at every ratio
    double trans = tb / r;

    p.stop_start  = 0.5 / r;
    p.cutoff_norm = p.stop_start - 0.5 * trans;

    size_t len = kaiserLength(trans, cfg.stopband_db);
    if (len > MAX_PROTO_TAPS) {
        // Widen the transition band rather than allocate unboundedly, and
        // say so — the caller's stopband spec is still met, over a wider
        // transition than requested.
        double widened = (cfg.stopband_db - 8.0) /
                         (14.36 * static_cast<double>(MAX_PROTO_TAPS - 1));
        std::fprintf(stderr,
            "[polyphase] %s: ratio %zu needs %zu taps for a %.3f%% transition; "
            "capping at %zu and widening the transition to %.3f%% of the low rate\n",
            who, ratio, len, 100.0 * tb, MAX_PROTO_TAPS, 100.0 * widened * r);
        trans = widened;
        p.cutoff_norm = p.stop_start - 0.5 * trans;
        len = MAX_PROTO_TAPS;
    }
    if (p.cutoff_norm <= 0.0) {
        // Only reachable for an absurd transition_bw; fall back to a
        // half-band-ish design instead of an empty passband.
        p.cutoff_norm = 0.5 * p.stop_start;
    }
    len = ((len + align - 1) / align) * align;
    if (len == 0) len = align;

    p.taps = kaiserSinc(len, p.cutoff_norm, kaiserBeta(cfg.stopband_db), gain);

    // Numeric self-check: measure what the taps actually do in the
    // stopband instead of trusting the design formula.
    p.measured_db = measureStopbandDb(p.taps, p.stop_start, gain);
    if (p.measured_db > -cfg.stopband_db + 3.f) {
        std::fprintf(stderr,
            "[polyphase] %s: ratio %zu prototype reaches only %.1f dB of "
            "stopband attenuation (requested %.1f dB, %zu taps)\n",
            who, ratio, static_cast<double>(-p.measured_db),
            static_cast<double>(cfg.stopband_db), p.taps.size());
    }
    return p;
}

} // namespace polyphase_detail

// =========================================================================
// Polyphase decimator: input rate -> input rate / M
// =========================================================================
class PolyphaseDecimator {
public:
    PolyphaseDecimator(size_t M, const PolyphaseConfig& cfg = PolyphaseConfig())
        : M_(M ? M : 1)
    {
        auto p = polyphase_detail::designPrototype(M_, M_, cfg, cfg.gain,
                                                   "decimator");
        taps_          = std::move(p.taps);
        stopband_db_   = p.measured_db;
        delay_.assign(taps_.size(), 0.f);
        delay_c_.assign(taps_.size(), ComplexSample(0.f, 0.f));
    }

    /** Process input samples; output count is input/M (truncated). */
    size_t process(const float* in, size_t n_in, float* out) {
        const size_t N = taps_.size();
        size_t n_out = 0;
        for (size_t i = 0; i < n_in; ++i) {
            pos_ = (pos_ + 1) % N;
            delay_[pos_] = in[i];
            if (++count_ == M_) {
                count_ = 0;
                float acc = 0.f;
                size_t idx = pos_;
                for (size_t j = 0; j < N; ++j) {
                    acc += taps_[j] * delay_[idx];
                    idx = (idx == 0) ? (N - 1) : (idx - 1);
                }
                out[n_out++] = acc;
            }
        }
        return n_out;
    }

    size_t process(const ComplexSample* in, size_t n_in, ComplexSample* out) {
        const size_t N = taps_.size();
        size_t n_out = 0;
        for (size_t i = 0; i < n_in; ++i) {
            pos_c_ = (pos_c_ + 1) % N;
            delay_c_[pos_c_] = in[i];
            if (++count_c_ == M_) {
                count_c_ = 0;
                ComplexSample acc(0.f, 0.f);
                size_t idx = pos_c_;
                for (size_t j = 0; j < N; ++j) {
                    acc += taps_[j] * delay_c_[idx];
                    idx = (idx == 0) ? (N - 1) : (idx - 1);
                }
                out[n_out++] = acc;
            }
        }
        return n_out;
    }

    void reset() {
        std::fill(delay_.begin(), delay_.end(), 0.f);
        std::fill(delay_c_.begin(), delay_c_.end(), ComplexSample(0.f, 0.f));
        pos_ = pos_c_ = 0;
        count_ = count_c_ = 0;
    }

    size_t M() const { return M_; }
    size_t protoLength() const { return taps_.size(); }
    /** Measured worst-case stopband response in dB (negative). */
    float  measuredStopbandDb() const { return stopband_db_; }

private:
    size_t M_;
    std::vector<float> taps_;
    std::vector<float> delay_;
    std::vector<ComplexSample> delay_c_;
    size_t pos_     = 0;
    size_t pos_c_   = 0;
    size_t count_   = 0;
    size_t count_c_ = 0;
    float  stopband_db_ = 0.f;
};

// =========================================================================
// Polyphase interpolator: input rate -> input rate * L
// =========================================================================
class PolyphaseInterpolator {
public:
    PolyphaseInterpolator(size_t L, const PolyphaseConfig& cfg = PolyphaseConfig())
        : L_(L ? L : 1)
    {
        // Zero-stuffing by L divides the average power by L; the prototype
        // carries the compensating gain so each phase has unity DC gain.
        auto p = polyphase_detail::designPrototype(
            L_, L_, cfg, static_cast<double>(cfg.gain) * static_cast<double>(L_),
            "interpolator");
        stopband_db_ = p.measured_db;
        const size_t flen = p.taps.size();
        taps_per_phase_ = flen / L_;
        phase_taps_.assign(L_, std::vector<float>(taps_per_phase_, 0.f));
        for (size_t i = 0; i < flen; ++i) {
            phase_taps_[i % L_][i / L_] = p.taps[i];
        }
        delay_.assign(taps_per_phase_, 0.f);
        delay_c_.assign(taps_per_phase_, ComplexSample(0.f, 0.f));
    }

    /** Produce L output samples per input sample. */
    size_t process(const float* in, size_t n_in, float* out) {
        const size_t P = taps_per_phase_;
        size_t n_out = 0;
        for (size_t i = 0; i < n_in; ++i) {
            pos_ = (pos_ + 1) % P;
            delay_[pos_] = in[i];
            for (size_t p = 0; p < L_; ++p) {
                const std::vector<float>& h = phase_taps_[p];
                float acc = 0.f;
                size_t idx = pos_;
                for (size_t k = 0; k < P; ++k) {
                    acc += h[k] * delay_[idx];
                    idx = (idx == 0) ? (P - 1) : (idx - 1);
                }
                out[n_out++] = acc;
            }
        }
        return n_out;
    }

    size_t process(const ComplexSample* in, size_t n_in, ComplexSample* out) {
        const size_t P = taps_per_phase_;
        size_t n_out = 0;
        for (size_t i = 0; i < n_in; ++i) {
            pos_c_ = (pos_c_ + 1) % P;
            delay_c_[pos_c_] = in[i];
            for (size_t p = 0; p < L_; ++p) {
                const std::vector<float>& h = phase_taps_[p];
                ComplexSample acc(0.f, 0.f);
                size_t idx = pos_c_;
                for (size_t k = 0; k < P; ++k) {
                    acc += h[k] * delay_c_[idx];
                    idx = (idx == 0) ? (P - 1) : (idx - 1);
                }
                out[n_out++] = acc;
            }
        }
        return n_out;
    }

    void reset() {
        std::fill(delay_.begin(), delay_.end(), 0.f);
        std::fill(delay_c_.begin(), delay_c_.end(), ComplexSample(0.f, 0.f));
        pos_ = pos_c_ = 0;
    }

    size_t L() const { return L_; }
    size_t tapsPerPhase() const { return taps_per_phase_; }
    float  measuredStopbandDb() const { return stopband_db_; }

private:
    size_t L_;
    size_t taps_per_phase_ = 0;
    std::vector<std::vector<float>> phase_taps_;
    std::vector<float> delay_;
    std::vector<ComplexSample> delay_c_;
    size_t pos_   = 0;
    size_t pos_c_ = 0;
    float  stopband_db_ = 0.f;
};

// =========================================================================
// Rational L/M resampler
// =========================================================================
/**
 * Single-prototype polyphase rational resampler. One filter, designed at
 * cutoff 0.5/max(L,M) of the L-upsampled rate, evaluated only at the phases
 * an output actually needs — so the cost is taps-per-phase multiplies per
 * OUTPUT sample and no n_in·L intermediate buffer is ever materialised.
 */
class RationalResampler {
public:
    RationalResampler(size_t L, size_t M,
                      const PolyphaseConfig& cfg = PolyphaseConfig())
        : L_(L ? L : 1), M_(M ? M : 1)
    {
        auto p = polyphase_detail::designPrototype(
            std::max(L_, M_), L_,
            cfg, static_cast<double>(cfg.gain) * static_cast<double>(L_),
            "resampler");
        taps_        = std::move(p.taps);
        stopband_db_ = p.measured_db;
        taps_per_phase_ = taps_.size() / L_;
        hist_.assign(taps_per_phase_, 0.f);
        hist_c_.assign(taps_per_phase_, ComplexSample(0.f, 0.f));
    }

    size_t outputCount(size_t n_in) const {
        // Floor of the exact rate; process() may emit one more, which is
        // why callers are asked for outputCount(n) + L slack.
        return (n_in * L_) / M_;
    }

    /** Process input through the L/M rational rate change.
     *  Returns the number of output samples written. Caller must allocate
     *  out with at least outputCount(n_in) + L slack. */
    size_t process(const float* in, size_t n_in, float* out) {
        const size_t P = taps_per_phase_;
        size_t n_out = 0;
        for (size_t i = 0; i < n_in; ++i) {
            pos_ = (pos_ + 1) % P;
            hist_[pos_] = in[i];
            while (phase_ < L_) {
                float acc = 0.f;
                size_t idx = pos_;
                for (size_t k = 0; k < P; ++k) {
                    acc += taps_[phase_ + k * L_] * hist_[idx];
                    idx = (idx == 0) ? (P - 1) : (idx - 1);
                }
                out[n_out++] = acc;
                phase_ += M_;
            }
            phase_ -= L_;
        }
        return n_out;
    }

    size_t process(const ComplexSample* in, size_t n_in, ComplexSample* out) {
        const size_t P = taps_per_phase_;
        size_t n_out = 0;
        for (size_t i = 0; i < n_in; ++i) {
            pos_c_ = (pos_c_ + 1) % P;
            hist_c_[pos_c_] = in[i];
            while (phase_c_ < L_) {
                ComplexSample acc(0.f, 0.f);
                size_t idx = pos_c_;
                for (size_t k = 0; k < P; ++k) {
                    acc += taps_[phase_c_ + k * L_] * hist_c_[idx];
                    idx = (idx == 0) ? (P - 1) : (idx - 1);
                }
                out[n_out++] = acc;
                phase_c_ += M_;
            }
            phase_c_ -= L_;
        }
        return n_out;
    }

    void reset() {
        std::fill(hist_.begin(), hist_.end(), 0.f);
        std::fill(hist_c_.begin(), hist_c_.end(), ComplexSample(0.f, 0.f));
        pos_ = pos_c_ = 0;
        phase_ = phase_c_ = 0;
    }

    size_t L() const { return L_; }
    size_t M() const { return M_; }
    size_t tapsPerPhase() const { return taps_per_phase_; }
    /** Group delay in HIGH-rate (L-upsampled) samples. */
    double groupDelayHighRate() const {
        return 0.5 * static_cast<double>(taps_.size() - 1);
    }
    float  measuredStopbandDb() const { return stopband_db_; }

private:
    size_t L_, M_;
    size_t taps_per_phase_ = 0;
    std::vector<float> taps_;          ///< phase p, branch k at [p + k*L]
    std::vector<float> hist_;
    std::vector<ComplexSample> hist_c_;
    size_t pos_     = 0;
    size_t pos_c_   = 0;
    size_t phase_   = 0;
    size_t phase_c_ = 0;
    float  stopband_db_ = 0.f;
};

// =========================================================================
// Exact-position arbitrary-ratio resampler
// =========================================================================
/**
 * Resampler for any pair of integer rates, with the output instants tracked
 * exactly (no drift, no approximation of the ratio). A Kaiser-windowed sinc
 * prototype is tabulated at `table_points` points per input sample; each
 * output evaluates the prototype at its own fractional position, linearly
 * interpolating the table, and sums 2H input samples.
 *
 * Contract:
 *   - out/in = up/down after reduction by the greatest common divisor;
 *   - output k represents the input signal at time k x down / up - H input
 *     samples, exactly: the delay is the constant delayInputSamples() = H,
 *     whatever the ratio. The position is advanced in integers (num += down;
 *     n0 += num / up; num %= up), so it never drifts;
 *   - the history before the first input is zeros;
 *   - the output for an input stream does not depend on how it is cut into
 *     calls, bit for bit;
 *   - the DC gain is 1 (not scaled by the ratio);
 *   - the real and the complex overloads keep separate state; use one kind
 *     per object.
 * Output k is emitted as soon as the input sample at index
 * floor(k x down / up) has arrived, so a stream of n inputs yields
 * ceil(n x up / down) outputs. Callers allocate outputCount(n_in) outputs.
 */
class ExactRatioResampler {
public:
    /** Half span in input samples of a design: the Kaiser estimate of the
     *  transition from pass_hz to stop_hz at atten_db, relative to in_rate.
     *  Static so a planner can size the stage without building the table. */
    static size_t designHalfSpan(uint32_t in_rate, double pass_hz, double stop_hz,
                                 double atten_db) {
        if (in_rate == 0 || !(pass_hz > 0.0) || !(stop_hz > pass_hz) || !(atten_db >= 40.0))
            throw std::invalid_argument("ExactRatioResampler: the rates must be above 0, the "
                                        "stop edge above the pass edge, and the attenuation "
                                        "at least 40 dB.");
        const double df = (stop_hz - pass_hz) / static_cast<double>(in_rate);
        const double n = (atten_db - 8.0) / (2.285 * 2.0 * M_PI * df);
        return static_cast<size_t>(std::ceil(0.5 * n)) + 1;
    }

    ExactRatioResampler(uint32_t in_rate, uint32_t out_rate,
                        double pass_hz, double stop_hz, double atten_db,
                        uint32_t table_points = 256)
        : P_(table_points ? table_points : 256)
    {
        if (out_rate == 0)
            throw std::invalid_argument("ExactRatioResampler: the rates must be above 0.");
        H_ = designHalfSpan(in_rate, pass_hz, stop_hz, atten_db);
        const uint64_t g = std::gcd<uint64_t, uint64_t>(in_rate, out_rate);
        up_ = out_rate / g;
        down_ = in_rate / g;
        const double fc = 0.5 * (pass_hz + stop_hz) / static_cast<double>(in_rate);
        const double beta = polyphase_detail::kaiserBeta(atten_db);
        const double i0b = polyphase_detail::besselI0(beta);
        const long long HP = static_cast<long long>(H_) * static_cast<long long>(P_);
        tab_.assign(static_cast<size_t>(2 * HP + 2), 0.f);
        for (long long j = -HP; j <= HP + 1; ++j) {
            const double t = static_cast<double>(j) / static_cast<double>(P_);
            const double a = 2.0 * M_PI * fc * t;
            const double s = (j == 0) ? 1.0 : std::sin(a) / a;
            const double r = t / static_cast<double>(H_);
            const double w = (std::fabs(r) <= 1.0)
                ? polyphase_detail::besselI0(beta * std::sqrt(1.0 - r * r)) / i0b : 0.0;
            tab_[static_cast<size_t>(j + HP)] = static_cast<float>(2.0 * fc * s * w);
        }
        coef_.assign(2 * H_, 0.f);
        // The working buffers hold the history and one input sample from the
        // start, so a stage fed one sample at a time never allocates in
        // process(); a stage fed blocks calls reserveBlock() with the largest.
        c_.work.reserve(2 * H_ + 1);
        r_.work.reserve(2 * H_ + 1);
        reset();
    }

    /** Make process() calls of up to `max_block` inputs allocation free. Call
     *  it where the stage is built; a larger block still works (it grows). */
    void reserveBlock(size_t max_block) {
        c_.work.reserve(2 * H_ + max_block);
        r_.work.reserve(2 * H_ + max_block);
    }

    /** Outputs the next process(n_in) call will write (exact). */
    size_t outputCount(size_t n_in) const {
        const uint64_t t_c = c_.total, t_r = r_.total;
        return t_r > t_c ? countFor(r_, n_in) : countFor(c_, n_in);
    }

    size_t process(const ComplexSample* in, size_t n_in, ComplexSample* out) {
        return run(c_, in, n_in, out);
    }
    size_t process(const float* in, size_t n_in, float* out) {
        return run(r_, in, n_in, out);
    }

    void reset() {
        c_.hist.assign(2 * H_, ComplexSample(0.f, 0.f));
        r_.hist.assign(2 * H_, 0.f);
        c_.total = r_.total = 0;
        c_.n0 = r_.n0 = 0;
        c_.num = r_.num = 0;
    }

    double   delayInputSamples() const { return static_cast<double>(H_); }
    size_t   tapsPerOutput() const { return 2 * H_; }
    size_t   halfSpan() const { return H_; }
    uint32_t up() const { return static_cast<uint32_t>(up_); }
    uint32_t down() const { return static_cast<uint32_t>(down_); }

private:
    template <class T> struct State {
        std::vector<T> hist;      ///< the last 2H inputs, oldest first
        std::vector<T> work;
        uint64_t total = 0;       ///< inputs received
        uint64_t n0 = 0;          ///< index of the newest input the next output needs
        uint64_t num = 0;         ///< fractional position, in 1/up of an input sample
    };

    template <class T> size_t countFor(const State<T>& s, size_t n_in) const {
        const uint64_t t = s.total + n_in;
        if (t <= s.n0) return 0;
        const uint64_t r = (t - s.n0) * up_;
        if (r <= s.num) return 0;
        return static_cast<size_t>((r - s.num + down_ - 1) / down_);
    }

    void coefficients(uint64_t num) {
        const double pos = static_cast<double>(num) * static_cast<double>(P_) /
                           static_cast<double>(up_);
        const size_t ip = static_cast<size_t>(pos);
        const double f = pos - static_cast<double>(ip);
        const float* t = tab_.data() + ip;
        for (size_t d = 0; d < 2 * H_; ++d) {
            const size_t j = d * P_;
            coef_[d] = static_cast<float>(static_cast<double>(t[j]) * (1.0 - f) +
                                          static_cast<double>(t[j + 1]) * f);
        }
    }

    template <class T> size_t run(State<T>& s, const T* in, size_t n_in, T* out) {
        const size_t W = 2 * H_;
        s.work.resize(W + n_in);
        std::copy(s.hist.begin(), s.hist.end(), s.work.begin());
        std::copy(in, in + n_in, s.work.begin() + static_cast<std::ptrdiff_t>(W));
        const uint64_t base = s.total;            // absolute index of work[W]
        const uint64_t end = s.total + n_in;
        size_t n_out = 0;
        while (s.n0 < end) {
            coefficients(s.num);
            const T* newest = s.work.data() + (s.n0 - base) + W;
            T acc{};
            for (size_t d = 0; d < W; ++d) acc += coef_[d] * newest[-static_cast<std::ptrdiff_t>(d)];
            out[n_out++] = acc;
            s.num += down_;
            s.n0 += s.num / up_;
            s.num %= up_;
        }
        s.total = end;
        s.hist.assign(s.work.end() - static_cast<std::ptrdiff_t>(W), s.work.end());
        return n_out;
    }

    uint64_t up_ = 1, down_ = 1;
    size_t   H_ = 1;
    size_t   P_ = 256;
    std::vector<float> tab_;     ///< prototype at j / P_, j from -H P_, index j + H P_
    std::vector<float> coef_;
    State<ComplexSample> c_;
    State<float> r_;
};

} // namespace gw
