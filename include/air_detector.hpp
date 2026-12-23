/**
 * @file air_detector.hpp
 * @brief Per-symbol impulse and dropout detector for the receiver.
 *
 * The detector works on the equalized data cells of one OFDM symbol and the
 * noise variance the receiver holds for each cell. It acts only through the
 * per-cell value and noise variance the demapper already takes: a symbol is
 * clean, an impulse (variances raised), low (rescaled), or erased.
 *
 * The mean powers over a symbol's cells are weighted by what each cell is worth,
 * so the few cells of a notch, whose equalized values are mostly noise, do not
 * speak for the symbol. The residual is a plain mean of each cell's noise over
 * the variance held for it, and one cell whose variance is held far too low
 * shows in it. An impulse raises every variance by one factor, never by one
 * amount: an amount that is right for the weak cells would drown the strong ones.
 *
 * Use: feed symbols one at a time in order with push(); read a symbol's
 * result with judge(s, last) once the symbols up to `last` have been pushed;
 * apply() the result to the cells of that symbol before the demap. A reset()
 * starts a new stream (restart, or loss of signal).
 */
#pragma once

#include "types.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace gw {

/** Impulse test threshold: standard deviations of the symbol's own statistic. */
inline constexpr double kImpSigma = 5.0;
/** Non-BPSK impulse test: residual alone, multiple of the noise variance
 *  (floored at 1 + kImpSigma / sqrt(n)). */
inline constexpr double kImpRatioDD = 2.0;
/** Non-BPSK impulse test: residual bar when the power excess is also significant. */
inline constexpr double kImpRatioDDLow = 1.2;
/** Non-BPSK: cells of a flagged symbol its noise is measured on, evenly spread. */
inline constexpr size_t kImpFitCells = 256;
/** Non-BPSK: log likelihood by which a fitted gain must beat the gain expected
 *  before the noise of a flagged symbol is measured with it. */
inline constexpr double kImpGainEvidence = 3.0;
/** Low-signal window mean, fraction of the expected signal power. */
inline constexpr double kDropFrac = 0.5;
/** Low-signal deficit, standard deviations of the window mean. */
inline constexpr double kDropSigma = 4.0;
/** The symbol's own signal estimate must also be below this. */
inline constexpr double kDropOwn = 0.75;
/** Cells in the longest low-signal window. */
inline constexpr size_t kDropCells = 600;
/** Below this window signal power a low symbol is erased, above it rescaled. */
inline constexpr double kEraseFloor = 0.1;
/** Symbols past the last-arriving symbol of a codeword that the windows may
 *  reach: no delay is added to any decode. */
inline constexpr int64_t kLookAhead = 0;
/** Symbols of statistics kept; older ones are dropped by push(). */
inline constexpr size_t kAirDetHistory = 4096;

enum class AirDetState : uint8_t { Clean = 0, Impulse = 1, Rescaled = 2, Erased = 3 };

struct AirDetResult {
    AirDetState state = AirDetState::Clean;
    /** Mean signal power of the window that decided the low test, or 1 when no
     *  window was low. The symbol is low only if it is also below kDropOwn. */
    double m_low = 1.0;
    /** Rescaled: amplitude the cells are divided by, sqrt(min(1, m_low)); else 1. */
    float scale = 1.f;
    /** Impulse: every cell's noise variance is multiplied by this, the noise
     *  measured in the symbol over the noise the receiver holds; at least 1. */
    float var_scale = 1.f;
};

class AirDetector {
public:
    /** `constellation` is the transmit constellation (unit mean power);
     *  `cellsPerSymbol` is D, the data cells of one symbol. Throws
     *  std::invalid_argument on an empty constellation or zero cells. */
    AirDetector(const ComplexBuf& constellation, size_t cellsPerSymbol);

    /** Window lengths in symbols tried for a symbol of `cells` data cells, in order. */
    static std::vector<size_t> windowLengths(size_t cells);

    /** Data cells a symbol carries. */
    size_t cellsPerSymbol() const { return cells_; }
    /** W = ceil(kDropCells / D): the longest look-ahead a window can use. */
    size_t windowSymbols() const { return w_; }
    /** E|x|^4 / (E|x|^2)^2 of the constellation. */
    double kappa() const { return kappa_; }

    /** Forgets every symbol; the next push is symbol 0. */
    void reset();

    /** Takes the next symbol's `cellsPerSymbol()` cells and variances; returns its index. */
    int64_t push(const ComplexSample* y, const float* nv);

    /** Index the next push will get; symbols 0 .. pushed() - 1 are known. */
    int64_t pushed() const { return next_; }

    /** True when symbol `s` is still held. */
    bool known(int64_t s) const { return s >= first_ && s < next_; }

    /** Drops the statistics of every symbol before `s`. Windows of later
     *  symbols that would reach a dropped symbol are not used. */
    void release(int64_t s);

    /** Result for symbol `s` with the low-signal windows limited to symbols at
     *  or before `last` (look-ahead min(W, last - s), `last` at most the newest
     *  symbol). Throws std::out_of_range when `s` is not held. */
    AirDetResult judge(int64_t s, int64_t last) const;

    /** Result with no look-ahead: what the receiver can know when `s` arrives. */
    AirDetResult provisional(int64_t s) const { return judge(s, s); }

    /** Applies a result to the `n` cells of its symbol: Impulse raises each
     *  variance, Rescaled divides each value by `scale` and each variance by
     *  scale^2, Erased sets each variance to +infinity (the erasure rule). */
    static void apply(const AirDetResult& r, ComplexSample* y, float* nv, size_t n);

private:
    struct Stat {
        double S = 0;       ///< signal power
        double v = 0;       ///< variance of S
        double noise = 1;   ///< measured noise over the receiver's, at least 1
        bool imp = false, usable = false;
    };
    const Stat& stat(int64_t s) const { return stats_[static_cast<size_t>(s - first_)]; }
    double likelihood(const ComplexSample* y, const float* nv, double level, double f, size_t step) const;
    double likelyNoise(const ComplexSample* y, const float* nv, double level, double from, double to,
                       double& best) const;

    size_t cells_, w_;
    bool bpsk_;
    double kappa_;
    ComplexBuf pts_;
    std::vector<double> re_, im_;   ///< not BPSK: the points are every pairing of these, ascending
    std::vector<size_t> lens_;
    ComplexBuf near_;   ///< push(): the point nearest each cell
    std::deque<Stat> stats_;
    int64_t first_ = 0, next_ = 0;
};

}  // namespace gw
