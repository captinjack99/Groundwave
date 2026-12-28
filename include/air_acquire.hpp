// air_acquire.hpp: the decisions a receiver takes from pilot values between a
// preamble and a confirmed lock on the broadcast air interface.
//
// Nothing here processes signals. The caller gives the pilot values of one
// symbol at a time; this code declares the mode word, the frame counter, and
// the lock.
#pragma once

#include "air_pilots.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

namespace gw {

// ---------------------------------------------------------------------------
// Constants. Frame 0 is the frame that holds the first symbol pushed; preamble
// symbols are not counted. m1 is the first symbol pushed that starts a frame: 0
// for an attempt that starts right after a preamble, later for one that starts
// inside a frame. A deadline of n frames means symbol m1 + n S is the last one
// that may still meet it.
// ---------------------------------------------------------------------------

/** The word must be declared by symbol m1 + 8 S. */
inline constexpr uint32_t kAirWordDeadlineFrames = 8;
/** The counter must be decided by symbol m1 + 12 S. */
inline constexpr uint32_t kAirCounterDeadlineFrames = 12;
/** The counter must have been decided a second time by symbol m1 + 18 S. */
inline constexpr uint32_t kAirRepeatDeadlineFrames = 18;
/** A declared word must have been read a second time within 5 S of the later
 *  of its declaration and the counter in force being decided. */
inline constexpr uint32_t kAirWordAgainDeadlineFrames = 5;
/** An attempt in a clear signal confirms its lock after this many frames when
 *  nothing it holds decodes; a container that decodes confirms it sooner. */
inline constexpr uint32_t kAirAcquireMinFrames = 5;
/** Containers decoded from the held frames that confirm a lock. One is enough
 *  in every mode, from either layer of a layered one. Noise, a wrong word, or a
 *  counter that cuts the codewords in the wrong places gives random bits, which
 *  the CRC-32 passes once in 2^32. A counter wrong by a whole number of
 *  codewords cuts them in the right places, and the scrambler then tells them
 *  apart: two codewords have one seed once in 2^15, and about 3 % of the wrong
 *  counters are of this kind. A weak layer can decode under the word of another
 *  mode, so for it the caller reads the word again from that frame's pilots. */
inline constexpr uint32_t kAirConfirmContainers = 1;
/** No attempt runs past symbol m1 + 20 S. */
inline constexpr uint32_t kAirAcquireEndFrames = 20;
/** A counter decision takes the latest min(available, 4) boundaries, never
 *  fewer than 2. */
inline constexpr size_t kAirCounterMinBoundaries = 2;
inline constexpr size_t kAirCounterMaxBoundaries = 4;
/** Once the caller's timing model has taken the slip of the counter in force
 *  (replaceStored), the second counter decision should read no slip. When it
 *  reads more than this share of the slips searched (AirSlipGrid::dmax), the
 *  two decisions agree on the counter by chance and the lock is refused. Over
 *  two paths that fade independently from pilot to pilot no right lock of
 *  288,000 read more than 0.47 of the range. An echo about dmax samples late
 *  can still refuse a right lock; the next preamble opens a new attempt. The
 *  check is the caller's; it reports through failTiming(). */
inline constexpr double kAirSlipAgainLimitShare = 0.5;

/** Share of noise-only counter decisions that may pass a threshold. */
inline constexpr double kAirCounterFalsePass = 1e-4;

/** The threshold the counter statistic x of decideCounter must reach.
 *
 *  `terms` is the number of boundary vectors given to the decision: K for the
 *  coherent form, K floor(S / 3) for the sub-block form. `slip_points` is the
 *  number of slips searched (AirSlipGrid::points).
 *
 *  On noise, for one counter and one slip, x is Beta(a, a (P - 1)) with
 *  a = terms and P = pilots. The result is the t at which
 *  P(x > t) = kAirCounterFalsePass / (64 slip_points), a union bound over every
 *  hypothesis searched. Throws std::invalid_argument for fewer than 2 pilots,
 *  no terms, or no slip points. */
double airCounterThreshold(size_t pilots, size_t terms, size_t slip_points);

// ---------------------------------------------------------------------------
// The attempt
// ---------------------------------------------------------------------------

/** Why an attempt ended without a lock. A counter decision that does not fit
 *  never ends an attempt by itself: the attempt runs on to a deadline, and
 *  CounterOffPreamble or CounterDisagrees says then what was seen on the way. */
enum class CarrierAcquireFail : uint8_t {
    None,
    WordDeadline,        ///< no word within 8 frames
    CounterDeadline,     ///< no counter within 12 frames, and no decision passed
    CounterOffPreamble,  ///< no counter within 12 frames: every passing decision put no preamble where one was found
    CounterDisagrees,    ///< no two decisions agreed within 18 frames, and a later one read another value than an earlier one
    WordDisagrees,       ///< the second word read gives another legal word
    RepeatDeadline,      ///< a second read did not arrive in time
    Timing,              ///< the second counter decision read another clock slip than the first
    PreambleAbsent,      ///< set by the carrier
    SamplesLost,         ///< set by the carrier
    Requested            ///< set by the carrier
};

/** The attempt in progress, or the last one. */
struct CarrierAcquireInfo {
    bool     word_known = false;
    uint8_t  mode = 0;
    uint8_t  version = 0;
    bool     counter_known = false;
    /** Frame counter of frame 0. May change while the attempt runs, see
     *  counter_replaced. */
    uint8_t  counter = 0;
    uint32_t frames_read = 0;        ///< whole frames read since the preamble
    /** From the counter decision in force: samples per S symbols, preambles not
     *  included (a boundary that holds a preamble slips by more, in
     *  proportion to its span). Read from the values as they were referenced
     *  then: after replaceStored(), a replacing decision gives the slip left
     *  over by the caller's timing model. */
    double   slip_samples = 0.0;
    /** The same from the second counter decision, 0 until that rule is met.
     *  Both are read from the values as they were referenced then: after
     *  replaceStored() this one is the slip left over by the caller's timing
     *  model. */
    double   slip_again_samples = 0.0;
    /** How often a later decision that read another value took the counter's
     *  place. counter, slip_samples, and the time of the decision are then the
     *  later one's. */
    uint32_t counter_replaced = 0;
    bool     by_payload = false;     ///< confirmed by a container that decoded, not by the second reads
    CarrierAcquireFail last_fail = CarrierAcquireFail::None;
    uint64_t at_preamble = 0;        ///< input sample indices; the carrier fills
    uint64_t at_word = 0;            ///< them in, AirAcquire leaves them at 0
    uint64_t at_counter = 0;
    uint64_t at_confirmed = 0;
};

/** The latest counter decisions and what they were made from. The phases of one
 *  attempt read the same frames until the pattern tells them apart, and one
 *  decision then serves them all: the search over counters and slips is most of
 *  what a phase costs. */
class AirCounterMemo {
public:
    /** decideCounter() over the grid of `plan`, always the same one. */
    const AirCounterDecision& decide(const AirPilotPlan& plan, const AirSlipGrid& grid, const std::vector<PilotValues>& e,
                                     const std::vector<int>& boundary_of, const std::vector<double>& factor);

private:
    struct Entry {
        std::vector<PilotValues> e;
        std::vector<int> boundary_of;
        std::vector<double> factor;
        AirCounterDecision d;
    };
    static constexpr size_t kEntries = 8;
    std::vector<Entry> entry_;
    size_t next_ = 0;   ///< the one replaced next, once all are used
};

/** The decisions from the first symbol read to a confirmed lock.
 *
 *  Push the pilot values of one symbol at a time, in stream order, from the
 *  symbol given to reset(): symbol 0 of the first frame after a preamble unless
 *  told otherwise. The mode word is declared from the
 *  pair products, the frame counter from the boundary products between frames,
 *  and the lock is confirmed when the counter has been decided again on later
 *  boundaries and the word read again from later symbols. A status other than
 *  Running is final until reset(), except that failTiming() may still refuse a
 *  confirmed lock.
 *
 *  A channel that fades differently from pilot to pilot can make one counter
 *  decision wrong. So a passing decision that puts no preamble at frame 0 is
 *  ignored, and a later one that reads another value than the counter in force
 *  replaces it; the wait for a second, agreeing decision, on boundaries that
 *  do not overlap the first's, starts again from there. */
class AirAcquire {
public:
    enum class Status : uint8_t { Running, Confirmed, Failed };

    /** `P_pre` is the number of frames between preambles and
     *  `preamble_symbols` the symbol durations of one padded preamble, 3 + K.
     *  A `P_pre` of 0 is a stream without preambles: any counter may stand on
     *  any frame. Throws std::invalid_argument for no plan, or a P_pre that is
     *  neither 0 nor a power of two dividing kPilotSuperframeFrames. */
    AirAcquire(std::shared_ptr<const AirPilotPlan> plan, uint32_t P_pre, uint32_t preamble_symbols);

    /** A new attempt. The first symbol to be pushed is symbol `s0` of frame 0,
     *  which is `frame_in_interval` frames after a preamble. Every counter in
     *  this class is that of frame 0, so it is `frame_in_interval` modulo
     *  P_pre; a decision that says otherwise is not taken. The counter is read
     *  from whole frames only. Throws std::invalid_argument for an s0 of a
     *  frame's length or more, or a frame_in_interval of P_pre or more (any but
     *  0 without preambles). */
    void reset(uint32_t s0 = 0, uint32_t frame_in_interval = 0, bool without = false);

    /** The preamble P_pre puts before frame `frame` was not sent. Where the
     *  others may stand holds as before. */
    void preambleAbsent(uint64_t frame) { absent_.push_back(frame); }

    /** True once a counter decision that passed its threshold put frame 0
     *  somewhere else than `frame_in_interval` says, taken or not. */
    bool offPreambleSeen() const { return off_seen_; }

    /** The next symbol's pilot values, referenced to the caller's current
     *  timing model. Ignored unless Running. Throws std::invalid_argument for a
     *  wrong number of pilots. */
    Status push(const PilotValues& q);

    /** Rewrite the values kept, after the caller's timing model changed.
     *  frames[i][s] is symbol s of frame i, every symbol pushed so far and no
     *  other (the last frame may be partial, and so is the first when the
     *  attempt began inside it: its first entry is then symbol s0). Later counter decisions use the
     *  new values; the word accumulators are not rebuilt. Ignored unless
     *  Running. Throws std::invalid_argument for another shape. */
    void replaceStored(const std::vector<std::vector<PilotValues>>& frames);

    /** The same after some symbols have changed their share (AirLoudSymbols):
     *  the word accumulators are built again from the values given. */
    void rebuildFrom(const std::vector<std::vector<PilotValues>>& frames);

    /** A codeword decoded from the held frames passed its CRC: confirms the
     *  lock when word and counter are known, and does nothing otherwise. The
     *  counter then in force is the lock's. A counter may have been replaced
     *  after it was announced, so a caller that decodes before the lock is
     *  confirmed must follow info() and frame0Counter() and not keep the first
     *  value it saw. */
    Status confirmByPayload();

    /** The caller's check of the timing did not pass
     *  (kAirSlipAgainLimitShare). Fails a running or a confirmed attempt. */
    Status failTiming();

    Status status() const { return status_; }
    const CarrierAcquireInfo& info() const { return info_; }

    /** Frame counter of frame 0, (c0 - b0) mod 64. 0 until the counter is known.
     *  Until the status is Confirmed a later decision may change it. */
    uint32_t frame0Counter() const { return info_.counter; }

    /** Test control only: read the word the second time from the first
     *  accumulator instead of from fresh symbols. Survives reset(). */
    void reuseFirstWordForTest() { reuse_first_word_ = true; }

    /** Counter decisions are looked up in `memo` first, which others of the
     *  same plan may use too. */
    void shareCounters(std::shared_ptr<AirCounterMemo> memo) { memo_ = std::move(memo); }

private:
    struct WordAccumulator {
        PilotValues x;                 ///< soft vector, (S - 1) G
        std::vector<uint32_t> seen;    ///< pairs added at in-frame index s
        size_t missing = 0;            ///< in-frame indices still without one
        void clear(size_t symbols, size_t groups);
        void add(const AirPilotPlan& plan, uint32_t s, const PilotValues& now, const PilotValues& prev);
    };
    struct Read {
        bool passes = false;
        size_t first = 0;              ///< first boundary used
        size_t count = 0;              ///< boundaries used
        AirCounterDecision decision;
    };

    const PilotValues& stored(size_t m) const;
    size_t firstWholeFrame() const { return s0_ == 0 ? 0 : 1; }
    Read readCounter(size_t first_allowed) const;
    void fail(CarrierAcquireFail why);

    std::shared_ptr<const AirPilotPlan> plan_;
    uint32_t p_pre_ = 1;
    double preamble_factor_ = 1.0;     ///< slip of a boundary that holds a preamble, (S + M) / S
    AirSlipGrid grid_;
    double tau_coherent_[kAirCounterMaxBoundaries + 1] = {};
    double tau_sub_block_[kAirCounterMaxBoundaries + 1] = {};
    bool reuse_first_word_ = false;
    std::shared_ptr<AirCounterMemo> memo_;

    Status status_ = Status::Running;
    CarrierAcquireInfo info_;
    std::vector<std::vector<PilotValues>> frames_;
    size_t symbols_ = 0;               ///< symbols pushed
    uint32_t s0_ = 0, frame_in_interval_ = 0;
    bool off_seen_ = false;
    bool without_ = false;              ///< a stream without preambles, whatever P_pre is
    std::vector<uint64_t> absent_;      ///< frames whose preamble was not sent
    WordAccumulator first_word_, fresh_word_;
    bool off_preamble_ = false;        ///< a passing decision was ignored: frame 0 off the preamble interval
    bool disagreed_ = false;           ///< a later decision read another value than the counter in force
    uint8_t message_ = 0;              ///< the declared word
    size_t word_symbol_ = 0;           ///< symbol at which it was declared
    bool word_again_ = false;          ///< rule: the word read a second time
    bool counter_again_ = false;       ///< rule: the counter decided a second time
    size_t counter_symbol_ = 0;        ///< symbol at which the counter was decided
    size_t c0_ = 0, b0_ = 0, used_ = 0;  ///< counter of the frame before boundary b0; boundaries used

    uint8_t frame0Of(const Read& r) const;
    void takeCounter(const Read& r, size_t m);
};

} // namespace gw
