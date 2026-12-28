// air_tune_in.hpp: from an alignment found by the search to a confirmed word,
// counter, and timing, with every phase the search handed over read side by
// side.
//
// A phase is a position of the alignment window's first symbol in the pattern of
// the stream: in interval_frames frames of S symbols and one preamble, or, in a
// stream without preambles, the symbol's place in its frame. Each phase has its
// own pilot reader and its own decisions. All read the same symbols of one
// grid, so a symbol is transformed once whatever the number of phases; a phase
// leaves out the symbols it takes for a preamble.
//
// The rules:
//  - A phase ends when its own decisions fail (the deadlines of AirAcquire, two
//    words or counters that disagree, the timing check below), or when its word
//    names a mode the caller refuses.
//  - While another phase lives, a phase ends at once when it has no counter and
//    a decision that passed its threshold put frame 0 off its place against the
//    preambles.
//  - While another phase lives, a phase with neither word nor counter ends once
//    another holds both. A phase at a wrong place in the frame reads no word, so
//    one that holds a word and a fitting counter has the place in the frame.
//  - The first phase to confirm is taken and the rest are dropped. Two that
//    confirm on the same symbol say different things about one signal: neither
//    is taken, and the attempt fails as ambiguous.
//  - With no phase left the attempt fails; nothing else ends it. Every phase
//    ends by symbol m1 + 20 S of its own frames.
//
// Timing. The window of the first symbol is the one the search measured. An
// early look can be out by a large part of a symbol, and on short frames a phase
// confirms before 64 symbols: so every later reading of the same prefix
// correlation, at each look up to the one at 64 symbols, is given to retime()
// as soon as it is there. A counter decision gives the clock slip, which is applied from then
// on; with word and counter known the pilot timing is read at every frame's end.
// The window follows the pilots, but no further than a quarter prefix from the
// prefix correlation's timing: over two paths of like strength the pilots sit on
// one of them and the correlation between them. A phase that confirms is
// checked: its second counter decision must read no more slip than
// kAirSlipAgainLimitShare of the range, and the two timings must differ by no
// more than three quarters of a prefix.
//
// Beside a narrow interferer. The samples go through the search's filter when
// there is one, and each pilot is weighed by its own power over the symbols read
// so far. The filter turns the phase of the pilots beside its notch, which would
// read as a timing error; it is known and taken out.
//
// Samples are addressed by an index the caller counts. Nothing here reads
// preambles: a receiver that finds one gives its timing to retime() and its
// carrier offset to setReadOffset().
#pragma once

#include "air_acquire.hpp"
#include "air_pilot_reader.hpp"
#include "air_search.hpp"
#include "types.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <utility>
#include <vector>

namespace gw {

/** What a confirmed phase knows, as of the next symbol of its stream. */
struct AirTuneInResult {
    size_t   index = 0;            ///< which of the phases handed to start()
    uint32_t phase = 0;            ///< its position in the pattern
    CarrierAcquireInfo info;       ///< word, mode, counter of frame 0, times
    /** First sample of the prefix of the next symbol not yet read, under the
     *  timing found (the pilots'). */
    int64_t  next_symbol_start = 0;
    uint8_t  next_counter = 0;     ///< frame counter of that symbol's frame
    uint32_t next_symbol = 0;      ///< its place in the frame
    /** Frames from the last preamble to that frame; 0 without preambles. */
    uint32_t next_frame_in_interval = 0;
    double   rate = 0.0;           ///< samples a symbol duration the timing moves
};

class AirTuneIn {
public:
    enum class Status : uint8_t { Running, NeedSamples, Confirmed, Failed };

    /** The stream of one plan; `preamble` as given to AirAligner. Throws as
     *  AirPilotReader and AirAcquire do, and for a preamble that is not a whole
     *  number of symbols. */
    AirTuneIn(const OFDMParams& ofdm, std::shared_ptr<const AirPilotPlan> plan,
              const AirPreamblePattern& preamble);

    /** Samples before needFrom() that the filter of this attempt can use. */
    size_t leadIn() const { return taps_.size(); }

    /** Symbol positions of the pattern (as AirAligner::period). */
    uint32_t period() const { return period_; }
    /** Positions beyond the pattern, period() + s: symbol s of a frame of a
     *  stream without preambles. A receiver that does not know which it hears
     *  starts phases of both kinds. */
    bool bare(size_t i) const { return slot_.at(i)->bare; }
    /** The position `symbols` on from `phase`. */
    uint32_t advanced(uint32_t phase, uint32_t symbols) const {
        const uint32_t S = static_cast<uint32_t>(plan_->symbols);
        return phase < period_ ? (phase + symbols) % period_ : period_ + (phase - period_ + symbols) % S;
    }

    /** A new attempt. `window_start` is the sample index of the first symbol at
     *  the search's timing (AirPrefixLook::window_start plus whatever the
     *  caller's count differs by), `offset_hz` the whole carrier offset,
     *  `look_symbols` the symbols of the look that aligned, and `phases` those
     *  of the alignment, best first. `taps` are those of the search
     *  (AirPrefixSearch::taps()): the samples of the attempt go through the same
     *  filter. Throws std::invalid_argument for no phase, more than
     *  kAirAlignMaxPhases, or one outside the pattern. */
    void start(int64_t window_start, double offset_hz, uint32_t look_symbols,
               const uint32_t* phases, size_t count, const ComplexBuf& taps = {});

    /** A word whose mode this says no to ends its phase. Survives start(). */
    void setModeCheck(std::function<bool(uint8_t)> allowed) { allowed_ = std::move(allowed); }

    /** The first sample any later step() may read, and one past the last the
     *  next one reads. */
    int64_t needFrom() const;
    int64_t needEnd() const;

    /** Read the next symbol of the grid for every phase that wants it.
     *  samples[i] is sample `first` + i, `count` of them. NeedSamples: they do
     *  not reach needEnd() yet, and nothing was done. With a filter the samples
     *  before needFrom(), as many as it has taps, are used where they are given.
     *  Once Confirmed or Failed nothing more happens. Throws std::invalid_argument when `first` is past
     *  needFrom(). */
    Status step(const ComplexSample* samples, int64_t first, size_t count);

    /** The timing was measured again: symbols at `at_symbol` symbol durations
     *  after window_start arrive `shift` samples later than window_start says.
     *  Moves the windows read from now on. */
    void retime(int64_t shift, double at_symbol);
    /** The carrier offset turned out from the next symbol on. */
    void setReadOffset(double offset_hz);

    Status status() const { return status_; }
    /** The winning phase, once Confirmed. */
    const AirTuneInResult& result() const { return result_; }
    /** Why the last phase to end did; Ambiguous is said by ambiguous(). */
    CarrierAcquireFail failure() const { return failure_; }
    bool ambiguous() const { return ambiguous_; }
    /** Whether any phase has declared a word in this attempt. A signal of
     *  another plan aligns and never gets one. */
    bool sawWord() const { return saw_word_; }

    size_t phases() const { return count_; }
    size_t livePhases() const;
    bool   live(size_t i) const { return i < count_ && live_[i]; }
    uint32_t phase(size_t i) const { return slot_.at(i)->position; }
    const CarrierAcquireInfo& info(size_t i) const { return slot_.at(i)->info; }
    /** The values read by phase i. Beside an interferer they are weighed and are
     *  not the channel's gains. */
    const AirPilotReader& reader(size_t i) const { return slot_.at(i)->reader; }

    /** A codeword decoded from the frames held for phase i passed its CRC:
     *  confirms it if it holds word and counter and passes the timing check. */
    Status confirmByPayload(size_t i);

    /** Transforms done since start(). */
    uint64_t transforms() const { return transforms_; }

private:
    struct Slot {
        Slot(const OFDMParams& ofdm, std::shared_ptr<const AirPilotPlan> plan, uint32_t P_pre,
             uint32_t preamble_symbols, std::shared_ptr<AirTimingTurns> turns)
            : reader(ofdm, plan, P_pre, preamble_symbols, std::move(turns)), acquire(plan, P_pre, preamble_symbols) {
            reader.holdLoud(true);
        }
        AirPilotReader reader;
        AirAcquire acquire;
        CarrierAcquireInfo info;
        uint32_t position = 0;
        bool     bare = false;   ///< read as a stream without preambles
        uint32_t skip = 0;             ///< grid symbols before its first: the rest of a preamble
    };

    int64_t window(size_t i) const;    ///< first sample of the FFT window of phase i's next symbol
    double  prefixCorrection(const Slot& s) const;
    double  heldCorrection(const Slot& s, double pilots) const;
    AirPilotTiming pilotTiming(const Slot& s) const;
    PilotValues read(Slot& s, const ComplexSample* samples, int64_t first, int64_t at);
    void    weigh(const PilotValues& q);
    void    feed(size_t i, const PilotValues& q, int64_t symbol_end, bool& confirmed);
    bool    checkTiming(size_t i);     ///< and fills result_
    void    drop(size_t i, CarrierAcquireFail why);
    void    settle(const size_t* confirmed, size_t n);

    std::shared_ptr<const AirPilotPlan> plan_;
    size_t n_, cp_, ls_;
    uint32_t p_pre_ = 0, pre_symbols_ = 0, period_ = 0;
    double slip_limit_ = 0.0;
    std::function<bool(uint8_t)> allowed_;

    std::vector<std::unique_ptr<Slot>> slot_;   ///< kAirAlignMaxPhases of them
    std::vector<uint8_t> live_;
    size_t count_ = 0;
    int64_t start_ = 0;                ///< window_start
    double shift_ = 0.0, shift_at_ = 0.0;
    Status status_ = Status::Failed;
    CarrierAcquireFail failure_ = CarrierAcquireFail::None;
    bool ambiguous_ = false, saw_word_ = false;
    AirTuneInResult result_;
    uint64_t transforms_ = 0;
    double sample_rate_ = 0.0;
    ComplexBuf taps_, clean_;          ///< the search's filter, and one window through it
    PilotValues unturn_;               ///< what takes the filter's phase out at each pilot
    std::vector<double> power_, weight_, sorted_;  ///< of each pilot, over the symbols read, and scratch
    size_t powers_ = 0;                ///< symbols in power_
    AirLoudSymbols loud_;              ///< of those
    std::vector<double> each_;         ///< the power of every pilot in every one, symbol by symbol
};

// ---------------------------------------------------------------------------
// Places that failed
// ---------------------------------------------------------------------------

/** How long a failed place is left alone unless the caller says otherwise. */
inline constexpr double kAirFailedPlaceSeconds = 30.0;
/** Attempts remembered; the oldest gives way. */
inline constexpr size_t kAirFailedPlaces = 16;

/**
 * Alignments that led nowhere. A signal of another plan that aligns does so
 * again every cycle of the search, at the same offset and the same place of its
 * own pattern; the caller asks before it starts an attempt.
 *
 * A place is a plan (a number of the caller's), a carrier offset in
 * subcarriers, and the sample at which the pattern began, window_start - phase x
 * Ls, known modulo the pattern. Two places are one when the plans are equal, the
 * offsets differ by less than half a subcarrier, and the pattern starts differ
 * by at most half a symbol plus what a clock 250 ppm off has moved since.
 *
 * Meant for attempts in which no phase declared a word (AirTuneIn::sawWord()
 * false): an attempt that had a word was at a signal of this plan.
 */
class AirFailedPlaces {
public:
    /** `hold_samples`: how long a place is skipped. `symbol_samples` Ls and
     *  `period` symbols of the pattern. Throws std::invalid_argument for a zero
     *  length. */
    AirFailedPlaces(uint64_t hold_samples, size_t symbol_samples, uint32_t period);

    void clear() { entries_.clear(); }
    void remember(uint32_t plan, double offset_subcarriers, int64_t window_start,
                  const uint32_t* phases, size_t count, int64_t now);
    /** Whether this place is among those remembered less than the hold time
     *  before `now`. */
    bool known(uint32_t plan, double offset_subcarriers, int64_t window_start,
               uint32_t phase, int64_t now) const;

private:
    struct Entry {
        uint32_t plan = 0;
        double offset = 0.0;
        int64_t at = 0;
        std::vector<int64_t> origin;
    };
    int64_t origin(int64_t window_start, uint32_t phase) const;

    uint64_t hold_;
    size_t ls_;
    uint32_t period_;
    std::vector<Entry> entries_;
};

} // namespace gw
