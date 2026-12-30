// air_search.hpp: finding a signal of the stream air interface from its cyclic
// prefix and its pilots, without detecting a preamble.
//
// Two stages. Stage 1 (AirPrefixSearch) correlates every cyclic prefix with the
// end of its symbol and keeps the sum for each of the Ls timing phases. It
// gives the symbol timing and the fraction of the carrier offset, and it is a
// gate only: noise with a band shape, speech, and tones pass it too. Stage 2
// (AirAligner) reads the pilots of the same samples and, for every whole
// subcarrier offset and every position in the frame (or in the repeating
// pattern of preambles and frames), asks how well any word of the pilot word's
// code fits the pair products of neighboring symbols. The alignment stands when
// the best trial beats every trial that says something else by a threshold.
//
// The thresholds are arguments, one value a look for each stage;
// airSearchThresholds() makes them for any plan.
//
// Beside a narrow interferer inside the band both stages would hear nothing
// else. Stage 1 looks at the spectrum of each cycle's first symbols, and when
// something stands far above the rest of the band the cycle goes through a short
// filter that takes it down; stage 2 and the readers behind it use the same
// filter. The peaks of a channel over several paths and the slope of a receive
// filter stay under the level at which it is put in. A line too weak for it is
// met in two ways: stage 1 takes out what it adds to every timing phase alike,
// and stage 2 weighs every bin by its own power. Where nothing stands out no
// sample and no value is changed.
//
// No input or output, no threads, no global state. Every buffer is sized at
// construction. A sample that is not finite is read as zero.
#pragma once

#include "air_pilots.hpp"
#include "fft_engine.hpp"
#include "types.hpp"

#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace gw {

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

/** Looks of one search cycle. */
inline constexpr size_t kAirSearchLookCount = 15;
/** Symbols of the cycle at which each look is taken. */
inline constexpr std::array<uint32_t, kAirSearchLookCount> kAirSearchLooks = {
    4, 6, 8, 12, 16, 24, 32, 48, 64, 96, 128, 192, 256, 384, 512};
/** Symbols of one cycle of stage 1; its sums start again from zero after them. */
inline constexpr uint32_t kAirSearchCycleSymbols = 512;
/** Most symbols stage 2 reads. Of a longer look the receiver hands it the last
 *  this many: a station may have come on in the middle of it. */
inline constexpr uint32_t kAirAlignMaxSymbols = 256;
/** Whole subcarrier offsets searched on each side of zero unless told otherwise. */
inline constexpr int kAirAlignOffset = 17;
/** Most frame positions or pattern phases one alignment hands on. */
inline constexpr size_t kAirAlignMaxPhases = 15;

/** One threshold a look for each stage, in the order of kAirSearchLooks. */
struct AirSearchThresholds {
    std::array<double, kAirSearchLookCount> gate{};    ///< u squared over the spread, stage 1
    std::array<double, kAirSearchLookCount> align{};   ///< score ratio, stage 2, over every other trial
    /** Score ratio over the other trials at the same offset. Noise passes `align`
     *  as seldom as stated; the pilots of another plan's signal pass it more
     *  often, because their products are all in phase and only their signs are
     *  random, and this holds them. */
    std::array<double, kAirSearchLookCount> own{};
};

/** How preambles stand in the stream: one before every frame whose counter is a
 *  multiple of `interval_frames`. `interval_frames` 0 is a stream without any. */
struct AirPreamblePattern {
    uint32_t interval_frames = 0;
    uint32_t long_symbols = 0;    ///< K, each a whole symbol
    uint32_t short_samples = 0;   ///< short block and pad together; a whole number of symbols
};

/** What the thresholds allow on noise. */
struct AirSearchRates {
    /** False alignments an hour of listening to noise, counted as if stage 1 let
     *  every look through. */
    double false_alignments_per_hour = 1.0;
    /** Share of the cycles in which noise opens stage 1. */
    double gate_openings_per_cycle = 0.1;
    /** Chance that the signal of another plan with the same carriers aligns
     *  somewhere in a cycle. */
    double other_plan = 0.001;
};

/** The thresholds of a plan, from its own numbers, for the stated rates on
 *  noise. A calculation of a few milliseconds, no simulation. `max_offset` is
 *  the aligner's. Throws std::invalid_argument for rates that are not above
 *  zero and for what AirAligner refuses. */
AirSearchThresholds airSearchThresholds(const AirPilotPlan& plan, const AirPreamblePattern& preamble,
                                        const AirSearchRates& rates = {}, int max_offset = kAirAlignOffset);

// ---------------------------------------------------------------------------
// A narrow interferer
// ---------------------------------------------------------------------------

/** How many times the median of its neighbors a mean of `averages` powers must
 *  reach to count as an interferer. Means of few powers scatter widely on noise,
 *  and noise is to pass untouched. */
double airLoudLimit(double averages);

/** A short filter that takes down what stands far above the rest of the band.
 *  Its response is the weight a sum over the band is best taken with, the power
 *  over the limit to the minus two, and one everywhere else: a part of the band
 *  that is weak (a notch, the slope of a receive filter) is never raised. */
class AirLoudFilter {
public:
    /** `edge`: the outermost carrier, as a share of the sample rate. Throws
     *  std::invalid_argument for one that is not above zero or above a half. */
    explicit AirLoudFilter(double edge);

    /** Look at `count` samples and make the filter. Returns false, and there are
     *  no taps, when nothing stands far enough out to be filtered or they are too
     *  few to tell. */
    bool design(const ComplexSample* samples, size_t count);

    /** Something stood out at the last design(), if only a little: a channel's
     *  peak, or a line too weak for the filter. */
    bool uneven() const { return uneven_; }

    /** Taps 1 .. order; tap 0 is one. */
    const ComplexBuf& taps() const { return taps_; }

    /** Filter samples x[skip] .. x[skip + count - 1] into `out`. The samples
     *  before them serve the filter; outputs for which there are too few of them
     *  are zero, since they would hold the interferer whole. Throws
     *  std::invalid_argument for more than kMostTaps taps. */
    static constexpr size_t kMostTaps = 128;
    static void run(const ComplexBuf& taps, const ComplexSample* x, size_t skip, size_t count, ComplexSample* out);
    /** The filter's response at `frequency`, a share of the sample rate. */
    static std::complex<double> response(const ComplexBuf& taps, double frequency);

private:
    FFTEngine fft_;
    double edge_ = 0.0;
    bool uneven_ = false;
    std::vector<float> window_;
    ComplexBuf in_, out_, taps_;
    std::vector<double> power_, sorted_;
    std::vector<std::complex<double>> r_, a_, b_;   ///< correlation and prediction of the spectrum
};

// ---------------------------------------------------------------------------
// Stage 1: the prefix correlation
// ---------------------------------------------------------------------------

/** What stage 1 holds at one look. */
struct AirPrefixLook {
    size_t   look = 0;            ///< index into kAirSearchLooks
    uint32_t symbols = 0;         ///< symbols summed
    uint64_t window_start = 0;    ///< sample index, counted from reset(), of the first symbol at theta
    uint32_t theta = 0;           ///< best timing phase, 0 .. Ls - 1, within the cycle
    double   fraction = 0.0;      ///< carrier offset modulo one subcarrier, -0.5 .. 0.5 subcarriers
    double   r2 = 0.0;            ///< squared normalized correlation at theta
    double   u = 0.0;             ///< r at theta minus the median of r over all phases
    double   spread = 0.0;        ///< mean square of r that noise with the measured symbol to symbol scatter would give
    bool     gate = false;        ///< u^2 / spread has reached the gate at this look or an earlier one of the cycle
};

/** The prefix correlation of every timing phase, summed as samples arrive. The
 *  cost of a sample does not depend on how many symbols have been summed. */
class AirPrefixSearch {
public:
    /** `fft_size` N and a cyclic prefix of `cp_samples` L. `gate` holds the
     *  u squared over the spread each look must reach. Throws std::invalid_argument for an
     *  FFT size or a prefix of zero. */
    AirPrefixSearch(size_t fft_size, size_t cp_samples,
                    const std::array<double, kAirSearchLookCount>& gate);
    /** The search for a plan. It knows the plan's band, and so takes down an
     *  interferer that stands inside it: at the start of each cycle it looks at
     *  the first symbols and filters the cycle if something stands out. */
    AirPrefixSearch(const AirPilotPlan& plan, const std::array<double, kAirSearchLookCount>& gate);

    /** Forget every sample. The next sample is sample 0. */
    void reset();

    /** Take samples until a look is complete or all `count` are used. Returns
     *  the number taken; `ready` says that `out` holds a look. Call again with
     *  the rest. */
    size_t push(const ComplexSample* samples, size_t count, bool& ready, AirPrefixLook& out);

    uint64_t samplesTaken() const { return taken_; }
    /** Samples taken when the next look is complete. */
    uint64_t nextLookAt() const {
        return cycle_start_ + static_cast<uint64_t>(kAirSearchLooks[next_look_]) * ls_ + ls_ - 1;
    }
    /** First sample of the present cycle: no later look's window starts before it. */
    uint64_t cycleStart() const { return cycle_start_; }
    size_t symbolSamples() const { return ls_; }

    /** The filter the last look was made through (taps 1 .. of it, see
     *  AirLoudFilter), for AirAligner::align() and AirTuneIn::start(); empty
     *  when nothing stood out. */
    const ComplexBuf& taps() const { return taps_; }

private:
    void newCycle();
    void evaluate(AirPrefixLook& out);
    std::complex<double> common();
    size_t take(const ComplexSample* samples, size_t count, bool& ready, AirPrefixLook& out);
    void correlate(std::complex<double> y);

    size_t n_ = 0, l_ = 0, ls_ = 0;
    std::unique_ptr<AirLoudFilter> filter_;       ///< none: the band is not known
    ComplexBuf taps_;                             ///< of the cycle in progress; empty: not filtered
    ComplexBuf raw_, clean_;                      ///< the last samples as received; the head of a cycle, filtered
    size_t head_ = 0;                             ///< samples of a cycle looked at before any is used
    uint64_t used_ = 0;                           ///< samples of the cycle that have entered the sums
    bool uneven_ = false;                         ///< something stands out in the cycle's spectrum
    std::array<double, kAirSearchLookCount> gate_{};
    std::vector<std::complex<double>> delay_;     ///< the last N samples
    std::vector<std::complex<double>> product_;   ///< the last L lag products
    std::vector<double> power_;                   ///< and their powers
    std::complex<double> run_product_{0.0, 0.0};  ///< sum over product_
    double run_power_ = 0.0;
    std::vector<std::complex<double>> g_;         ///< correlation, per timing phase
    std::vector<double> pw_;                      ///< power, per timing phase
    std::vector<double> r_;                       ///< scratch for the medians
    size_t at_delay_ = 0, at_product_ = 0;
    uint64_t taken_ = 0;
    uint64_t cycle_start_ = 0;                    ///< first sample of the cycle's symbol 0, phase 0
    size_t theta_ = 0;                            ///< phase of the next window
    double scatter_ = 0.0;                        ///< sum of |one symbol's correlation|^2 over phases and symbols
    size_t next_look_ = 0;
    bool gated_ = false;
};

// ---------------------------------------------------------------------------
// Stage 2: alignment on the pilots
// ---------------------------------------------------------------------------

/** The outcome of one stage 2 look. */
struct AirAlignment {
    bool     aligned = false;     ///< both ratios have reached their thresholds
    int      offset = 0;          ///< whole subcarriers of the best trial
    /** Position of the window's first symbol in the pattern of the best trial.
     *  Without preambles it is the symbol's index in its frame. With them,
     *  positions 0 .. preambleSlots() - 1 are the preamble, and position p
     *  above that is symbol (p - preambleSlots()) mod S of frame
     *  (p - preambleSlots()) / S after it. */
    uint32_t phase = 0;
    double   score = 0.0;         ///< |correlation|^2 of the best trial
    double   ratio = 0.0;         ///< score over the best incompatible trial's
    double   own_ratio = 0.0;     ///< the same among the trials at its own offset
    /** When aligned: the best phase and every phase at the same offset that is
     *  compatible with it (some symbol of the window gets the same label) and
     *  that it does not beat by the threshold, best first. */
    size_t phase_count = 0;
    std::array<uint32_t, kAirAlignMaxPhases> phases{};
};

/** Stage 2 for one plan and one preamble pattern. */
class AirAligner {
public:
    /** Searches whole offsets -max_offset .. max_offset. Throws
     *  std::invalid_argument for no plan, a negative range or one of half the
     *  FFT or more, or a preamble that is not a whole number of symbols. */
    AirAligner(std::shared_ptr<const AirPilotPlan> plan, const AirPreamblePattern& preamble,
               int max_offset = kAirAlignOffset);

    /** Symbol positions of the pattern: S without preambles, and interval
     *  frames of S symbols plus one preamble with them. */
    uint32_t period() const { return period_; }
    /** Symbol positions of one preamble (0 without preambles). */
    uint32_t preambleSlots() const { return slots_; }

    /** One look. `window` holds `count` samples from the first symbol at the
     *  stage 1 timing (AirPrefixLook::window_start), `fraction` is its carrier
     *  offset fraction, and `symbols` the look's symbol count; at most
     *  kAirAlignMaxSymbols, and no more than the samples hold, are read.
     *  `threshold` and `own_threshold` are the look's `align` and `own`.
     *  `taps` are those stage 1 used (AirPrefixSearch::taps()). */
    AirAlignment align(const ComplexSample* window, size_t count, double fraction,
                       uint32_t symbols, double threshold, double own_threshold = 0.0,
                       const ComplexBuf& taps = {});

    /** Off: stage 2 runs its portable code even where the vector kernel could
     *  run. The decisions are the same; the test holds the two against each
     *  other. On by default. */
    void useVectorCode(bool on) { vector_ = on; }

private:
    void transformSymbols(const ComplexSample* window, double fraction, uint32_t symbols, const ComplexBuf& taps);
    void weighBins(uint32_t symbols);     ///< takes down the bins an interferer stands on
    void scoreOffset(int offset_index, uint32_t symbols);
    bool compatible(uint32_t a, uint32_t b, uint32_t symbols) const;

    std::shared_ptr<const AirPilotPlan> plan_;
    FFTEngine fft_;
    int max_offset_ = 0;
    bool vector_ = true;
    size_t outer_ = 0;                    ///< bin of the outermost pilot
    uint32_t period_ = 0, slots_ = 0;
    std::vector<int16_t> label_;          ///< symbol index in the frame per position, -1 preamble
    std::vector<uint8_t> column_;         ///< code column per soft-vector entry
    std::vector<size_t> pilot_;           ///< pilots that carry the word
    std::vector<uint32_t> entry_;         ///< (s - 1) G + g(k) per symbol s >= 1 and such pilot
    std::vector<float> sign_;             ///< p(s, k) p(s - 1, k), likewise
    ComplexBuf in_, out_, clean_;
    std::vector<std::complex<float>> rotation_;
    std::vector<std::complex<float>> bins_;    ///< FFT of every symbol read
    std::vector<double> loud_, near_, sorted_; ///< power of each bin, with its neighbors, and scratch for the median
    std::vector<float> dre_, dim_;             ///< one pilot's pair products, symbol by symbol
    std::vector<float> zre_, zim_;             ///< their sums, per soft-vector entry and symbol
    std::vector<float> yre_, yim_;             ///< those folded onto one period, per entry
    std::vector<float> xre_, xim_;             ///< soft vector, per entry and position
    std::vector<float> wre_, wim_;             ///< transforms, several positions side by side
    std::vector<double> scores_;               ///< per offset and position
    std::vector<uint8_t> same_;                ///< positions compatible with the best
};

/**
 * One alignment from two of the same look: one made for the full cadence of
 * preambles (`aligner`, frames of `rows` symbols, a preamble every `every`
 * frames) and one without preambles. Positions of the second are given behind
 * the first one's period (AirTuneIn has them so). The two agree on a look no
 * preamble stands in, and one preamble alone does not say whether more follow:
 * then the phases of both kinds are named.
 */
inline AirAlignment airEitherPattern(const AirAlignment& cadence, const AirAlignment& bare, uint32_t symbols,
                                     const AirAligner& aligner, uint32_t rows, uint32_t every) {
    const uint32_t T = aligner.period(), slots = aligner.preambleSlots();
    const bool first_bare = bare.aligned && (!cadence.aligned || bare.score >= 0.98 * cadence.score);
    AirAlignment out = first_bare ? bare : cadence;
    if (!out.aligned) return out;
    out.phase_count = 0;
    const auto add = [&](uint32_t p) {
        uint32_t* const end = out.phases.data() + out.phase_count;
        uint32_t* at = out.phases.data();
        while (at != end && *at != p) ++at;
        if (at == end && out.phase_count < out.phases.size()) out.phases[out.phase_count++] = p;
    };
    const auto takeBare = [&] { for (size_t i = 0; i < bare.phase_count; ++i) add(T + bare.phases[i]); };
    const auto takeCadence = [&] { for (size_t i = 0; i < cadence.phase_count; ++i) add(cadence.phases[i]); };
    const bool both = bare.aligned && cadence.aligned && bare.offset == cadence.offset;
    if (first_bare) takeBare(); else takeCadence();
    if (both && first_bare) takeCadence();
    if (both && !first_bare) takeBare();
    // The same symbols under the other kind, where no preamble is among them.
    const AirAlignment& a = first_bare ? bare : cadence;
    for (size_t i = 0; i < a.phase_count; ++i) {
        if (first_bare) {
            for (uint32_t f = 0; f < every; ++f)
                if (T - (slots + f * rows + a.phases[i]) >= symbols) add(slots + f * rows + a.phases[i]);
        } else if (a.phases[i] >= slots && T - a.phases[i] >= symbols) {
            add(T + (a.phases[i] - slots) % rows);
        } else {
            // One preamble in the look: before every frame of the cadence, or a
            // beacon, as each transmission begins with. The frame behind it
            // begins at the same symbol for both.
            const uint32_t before = a.phases[i] < slots ? 0 : T - a.phases[i];   // symbols to its first
            const uint32_t frame = before + slots - (a.phases[i] < slots ? a.phases[i] : 0);
            if (before + T - (a.phases[i] < slots ? a.phases[i] : 0) >= symbols) add(T + (rows - frame % rows) % rows);
        }
    }
    out.phase = first_bare ? T + bare.phase : cadence.phase;
    return out;
}

} // namespace gw
