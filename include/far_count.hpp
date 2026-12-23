/**
 * @file far_count.hpp
 * @brief How many long preamble symbols another station on the frequency sends.
 *
 * A preamble is a padded short part and K identical long symbols. One look at a
 * preamble whose first long symbol has been placed reads the single-body
 * statistic at kFarCountPositions symbols from there, and turns them into
 * evidence over K = 2 .. 16:
 *
 *   V(k) = sum over j < k of l(s_j)
 *   l(s) = clamp(ln N(s; mu, mu) - ln Exp(s; 1), -kFarCountClampNeg, +kFarCountClampPos)
 *
 * mu is the level of the transmitter's bodies, the mean of positions 0 and 1
 * (bodies under every K) over the looks of the accumulation. The vectors of
 * DISTINCT preambles are added, one accumulation a transmitter (two slots, told
 * apart by their carrier offset; a second look at one run is dropped, also when
 * it reads another offset). A count is decided when at least
 * kFarCountMinLooks preambles are in and the best K leads every other by
 * kFarCountMargin. This end's own K is one of the hypotheses: a station that
 * matches ends there and reports nothing.
 *
 * Positions are sample counts on the receiver's stream; nothing here depends on
 * the preamble period, only on two preambles being farther apart than
 * same_preamble_span. Not thread safe.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace gw {

constexpr int    kFarCountMinK      = 2;
constexpr int    kFarCountMaxK      = 16;
constexpr int    kFarCountPositions = kFarCountMaxK + 1; ///< symbols read a look: 16 possible bodies and one past them
constexpr double kFarCountClampPos  = 6.0;
constexpr double kFarCountClampNeg  = 2.0;
constexpr double kFarCountMargin    = 20.0;
constexpr int    kFarCountMinLooks  = 2;
constexpr double kFarCountOffsetTol = 0.25;              ///< subcarriers: the same transmitter
constexpr double kFarCountSameRunTol = 1.5;              ///< subcarriers: two looks at one time are at one run
constexpr int    kFarCountSlots     = 2;

/** One look at one preamble. */
struct FarCountLook {
    uint64_t start = 0;          ///< stream position of the first long symbol
    double   offset_sc = 0.0;    ///< carrier offset, subcarriers
    std::array<double, kFarCountPositions> body{}; ///< single-body statistic of symbol j from start
};

class FarCount {
public:
    /** `own_k` is this end's long symbol count. A look within
     *  `same_preamble_span` samples of a slot's last one, and within
     *  kFarCountSameRunTol of its offset, is the same preamble.
     *  A slot without a new preamble for `gone_after` samples, or for six of its
     *  own preamble intervals when that is longer, is forgotten. */
    FarCount(size_t own_k, uint64_t same_preamble_span, uint64_t gone_after);

    enum class Result {
        SamePreamble,   ///< dropped: a preamble already counted
        Added,          ///< added, nothing decided by it
        Matches,        ///< the accumulation was decided on this end's own K
        Reported        ///< the accumulation was decided on another K: a new report
    };
    Result add(const FarCountLook& look);

    /** Forget the slots whose signal is gone at stream position `now`. */
    void expire(uint64_t now);
    /** A station at this carrier offset has been found to have this end's plan. */
    void matched(double offset_sc);
    /** Forget everything (a retune, or a receiver reset). */
    void reset();

    /** The other count of the latest report still standing, 0 for none. */
    int report() const;
    /** The count slot `slot` reports, 0 for none. */
    int slotReport(int slot) const;
    /** Carrier offset of slot `slot`, subcarriers (0 when it is empty). */
    double slotOffset(int slot) const;
    /** Preambles in the running accumulation of slot `slot`. */
    int slotLooks(int slot) const;
    /** The summed evidence for `k` in slot `slot`. */
    double slotEvidence(int slot, int k) const;

    /** The evidence of one body statistic at body level `mu`. */
    static double bodyLlr(double s, double mu);

private:
    struct Slot {
        bool     used = false;
        double   offset_sc = 0.0;
        uint64_t last = 0;        ///< start of the last preamble counted
        uint64_t interval = 0;    ///< smallest distance between two counted preambles, 0: one so far
        double   level_sum = 0.0;
        int      level_n = 0;
        int      looks = 0;
        std::array<double, kFarCountMaxK + 1> evidence{};
        int      report = 0;
        uint64_t report_seq = 0;
        void restartAccumulation() { level_sum = 0.0; level_n = 0; looks = 0; evidence.fill(0.0); }
    };
    size_t   own_k_;
    uint64_t same_span_, gone_after_, seq_ = 0;
    std::array<Slot, kFarCountSlots> slots_{};
};

} // namespace gw
