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
#include <vector>

namespace gw {

// ---------------------------------------------------------------------------
// Constants. Frames are counted from the first frame after the preamble
// (frame 0, symbol m1 = 0); preamble symbols are not counted. A deadline of
// n frames means symbol n S is the last one that may still meet it.
// ---------------------------------------------------------------------------

/** The word must be declared by symbol m1 + 8 S. */
inline constexpr uint32_t kAirWordDeadlineFrames = 8;
/** The counter must be decided by symbol m1 + 12 S. */
inline constexpr uint32_t kAirCounterDeadlineFrames = 12;
/** The counter must have been decided a second time by symbol m1 + 18 S. */
inline constexpr uint32_t kAirRepeatDeadlineFrames = 18;
/** A declared word must have been read a second time within 5 S of the
 *  counter being known. */
inline constexpr uint32_t kAirWordAgainDeadlineFrames = 5;
/** No attempt runs past symbol m1 + 20 S. */
inline constexpr uint32_t kAirAcquireEndFrames = 20;
/** A counter decision takes the latest min(available, 4) boundaries, never
 *  fewer than 2. */
inline constexpr size_t kAirCounterMinBoundaries = 2;
inline constexpr size_t kAirCounterMaxBoundaries = 4;
/** The pilot timing check fails when |bd| exceeds this share of the cyclic
 *  prefix. The check is the caller's; it reports through failTiming(). */
inline constexpr double kAirTimingLimitPrefixShare = 0.5;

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

/** Why an attempt ended without a lock. */
enum class CarrierAcquireFail : uint8_t {
    None,
    WordDeadline,        ///< no word within 8 frames
    CounterDeadline,     ///< no counter within 12 frames
    CounterOffPreamble,  ///< the counter does not put a preamble where one was found
    CounterDisagrees,    ///< the second counter decision reads another value
    WordDisagrees,       ///< the second word read gives another legal word
    RepeatDeadline,      ///< a second read did not arrive in time
    Timing,              ///< the pilot timing check did not pass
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
    uint8_t  counter = 0;            ///< frame counter of frame 0
    uint32_t frames_read = 0;        ///< whole frames read since the preamble
    /** From the counter decision: samples per S symbols, preambles not
     *  included (a boundary that holds a preamble slips by more, in
     *  proportion to its span). */
    double   slip_samples = 0.0;
    /** The same from the second counter decision, 0 until that rule is met.
     *  Both are read from the values as they were referenced then: after
     *  replaceStored() this one is the slip left over by the caller's timing
     *  model. */
    double   slip_again_samples = 0.0;
    CarrierAcquireFail last_fail = CarrierAcquireFail::None;
    uint64_t at_preamble = 0;        ///< input sample indices; the carrier fills
    uint64_t at_word = 0;            ///< them in, AirAcquire leaves them at 0
    uint64_t at_counter = 0;
    uint64_t at_confirmed = 0;
};

/** The decisions from a preamble to a confirmed lock.
 *
 *  Push the pilot values of one symbol at a time, in stream order, from symbol
 *  0 of the first frame after the preamble. The mode word is declared from the
 *  pair products, the frame counter from the boundary products between frames,
 *  and the lock is confirmed when the counter has been decided again on later
 *  boundaries and the word read again from later symbols. A status other than
 *  Running is final until reset(), except that failTiming() may still refuse a
 *  confirmed lock. */
class AirAcquire {
public:
    enum class Status : uint8_t { Running, Confirmed, Failed };

    /** `P_pre` is the number of frames between preambles and
     *  `preamble_symbols` the symbol durations of one padded preamble, 3 + K.
     *  Throws std::invalid_argument for no plan, or a P_pre that is not a power
     *  of two dividing kPilotSuperframeFrames. */
    AirAcquire(std::shared_ptr<const AirPilotPlan> plan, uint32_t P_pre, uint32_t preamble_symbols);

    void reset();

    /** The next symbol's pilot values, referenced to the caller's current
     *  timing model. Ignored unless Running. Throws std::invalid_argument for a
     *  wrong number of pilots. */
    Status push(const PilotValues& q);

    /** Rewrite the values kept, after the caller's timing model changed.
     *  frames[i][s] is symbol s of frame i, every symbol pushed so far and no
     *  other (the last frame may be partial). Later counter decisions use the
     *  new values; the word accumulators are not rebuilt. Ignored unless
     *  Running. Throws std::invalid_argument for another shape. */
    void replaceStored(const std::vector<std::vector<PilotValues>>& frames);

    /** A codeword decoded from the held frames passed its CRC: confirms the
     *  lock when word and counter are known, and does nothing otherwise. */
    Status confirmByPayload();

    /** The pilot timing check did not pass. Fails a running or a confirmed
     *  attempt. */
    Status failTiming();

    Status status() const { return status_; }
    const CarrierAcquireInfo& info() const { return info_; }

    /** Frame counter of frame 0, (c0 - b0) mod 64. 0 until the counter is known. */
    uint32_t frame0Counter() const { return info_.counter; }

    /** Test control only: read the word the second time from the first
     *  accumulator instead of from fresh symbols. Survives reset(). */
    void reuseFirstWordForTest() { reuse_first_word_ = true; }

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
    Read readCounter(size_t first_allowed) const;
    void fail(CarrierAcquireFail why);

    std::shared_ptr<const AirPilotPlan> plan_;
    uint32_t p_pre_ = 1;
    double preamble_factor_ = 1.0;     ///< slip of a boundary that holds a preamble, (S + M) / S
    AirSlipGrid grid_;
    double tau_coherent_[kAirCounterMaxBoundaries + 1] = {};
    double tau_sub_block_[kAirCounterMaxBoundaries + 1] = {};
    bool reuse_first_word_ = false;

    Status status_ = Status::Running;
    CarrierAcquireInfo info_;
    std::vector<std::vector<PilotValues>> frames_;
    size_t symbols_ = 0;               ///< symbols pushed
    WordAccumulator first_word_, fresh_word_;
    uint8_t message_ = 0;              ///< the declared word
    size_t word_symbol_ = 0;           ///< symbol at which it was declared
    bool word_again_ = false;          ///< rule: the word read a second time
    bool counter_again_ = false;       ///< rule: the counter decided a second time
    size_t counter_symbol_ = 0;        ///< symbol at which the counter was decided
    size_t c0_ = 0, b0_ = 0, used_ = 0;  ///< counter of the frame before boundary b0; boundaries used
};

} // namespace gw
