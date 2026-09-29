/**
 * @file orbgrand.hpp
 * @brief ORBGRAND (Ordered Reliability Bits GRAND) decoder for Groundwave v2
 *
 * Universal decoder for any linear block code. It is OPT-IN: the default
 * receive decoder for every rate and block size is the layered normalized
 * min-sum BP decoder (LDPCDecoder, ldpc.hpp).
 *
 * Where it may be used
 *   A GRAND search only ever corrects error patterns of Hamming weight up
 *   to cfg.max_weight, and only within the least-reliable positions its
 *   query budget reaches. At the shipped budget (5000 queries, weight 4)
 *   the logistic-weight sweep gets to rank ~38 of n=2160, so it can repair
 *   at most 4 errors among 38 bits. The number of hard-decision errors a
 *   code must absorb at its own operating point grows as the rate falls —
 *   measured at Rate_1_2 Short, the channel delivers 27-100 bit errors per
 *   block between 4.0 and 1.5 dB Es/N0, and ORBGRAND's frame-error rate is
 *   1.000 over that whole range while BP is already error-free. Only the
 *   two highest rates are thin enough for this budget.
 *   Call budgetSufficient() / budgetError() before selecting this decoder
 *   and fall back to BP (or refuse, showing the string) when it says no.
 *
 * There is no measured SNR advantage over BP at any rate or block size in
 * this codebase; the value of GRAND here is a near-ML search at the error
 * floor of the high-rate codes, and a soft-output list (SOGRAND).
 *
 * Reference:
 *   Duffy, Solomon, Médard — "Ordered Reliability Bits GRAND"
 *   (IEEE Trans. Signal Processing, 2022)
 *
 * Algorithm:
 *   1. Hard decision from channel LLRs
 *   2. Sort bit positions by |LLR| ascending (least reliable first)
 *   3. Compute syndrome of hard decision
 *   4. Enumerate candidate noise patterns in logistic-weight order
 *      (sum of reliability-sorted indices, lower Hamming weight first)
 *   5. For each candidate: XOR relevant syndrome columns, check == 0
 *   6. First valid codeword is returned (near-ML guarantee)
 *
 * Properties:
 *   - Near-ML within its search radius (weight <= max_weight)
 *   - No Tanner graph cycles to worry about
 *   - Deterministic worst-case runtime (hard query cap)
 *   - Works with ANY linear code — encoder is unchanged
 *
 * Complexity:
 *   - Per candidate: O(max_column_weight) for syndrome update
 *   - Total: O(max_queries × max_column_weight)
 *   - At high SNR (few errors), converges very quickly
 */
#pragma once

#include "types.hpp"
#include "ldpc.hpp"
#include "soft_decoder.hpp"
#include <vector>
#include <memory>
#include <string>

namespace gw {

// =========================================================================
// ORBGRAND Decoder
// =========================================================================

struct ORBGRANDConfig {
    size_t max_queries   = 5000;  ///< Hard cap on syndrome queries (RT guarantee)
    size_t max_weight    = 4;     ///< Max Hamming weight of error patterns
    size_t max_lw        = 0;     ///< Max logistic weight (0 = auto from max_queries)
};

/** Whether a given (config, code) pair is worth running at all.
 *  Computed once in the constructor; see ORBGRANDDecoder::budget(). */
struct ORBGRANDBudget {
    /// True when the search radius covers the code's operating point.
    bool   sufficient = false;
    /// Deepest reliability rank the query budget reaches (exact: derived
    /// by counting the enumeration this decoder actually performs).
    size_t reachable_rank = 0;
    /// Largest Hamming weight the search will try (= cfg.max_weight).
    size_t correctable_weight = 0;
    /// Hard-decision bit errors per block expected at this code's own
    /// operating point (see orbgrand.cpp for the derivation).
    size_t expected_errors = 0;
    /// Empty when sufficient; otherwise a message fit to show a user.
    std::string reason;
};

// =========================================================================
// List-GRAND / SOGRAND output types
// =========================================================================

/** One codeword candidate found during a List-GRAND search.
 *  bits = full codeword (n bits) packed MSB-first, ceil(n/8) bytes.
 *  cost = sum of |LLR| over the flipped (least-reliable) positions — i.e.
 *  the soft Hamming distance of this candidate from the channel hard
 *  decision. Lower cost = more likely (closer to ML). */
struct GRANDCandidate {
    std::vector<uint8_t> bits;
    float                cost = 0.f;
};

/** Result of a List-GRAND decode: the hard-output base result plus a
 *  cost-ranked list of up to L valid codewords (ascending cost). */
struct GRANDListResult {
    LDPCDecodeResult            base;
    std::vector<GRANDCandidate> list;
};

class ORBGRANDDecoder : public ISoftDecoder {
public:
    ORBGRANDDecoder(FECRate rate, LDPCBlockSize blk,
                    const ORBGRANDConfig& cfg = {});

    /** Decode from channel LLRs, returning info bits.
     *  @param llr_in   Input LLRs (n values, positive = bit 0 more likely)
     *  @param info_out Decoded info bits as packed bytes, ceil(k/8) bytes
     *  @return Decode result (converged, iterations=queries used) */
    LDPCDecodeResult decode(const float* llr_in, uint8_t* info_out);

    /** Decode from channel LLRs, returning full codeword.
     *  @param llr_in    Input LLRs (n values)
     *  @param hard_out  Decoded codeword as packed bytes, ceil(n/8) bytes */
    LDPCDecodeResult decodeFull(const float* llr_in, uint8_t* hard_out);

    /** List-GRAND: return up to L valid codewords ranked by ascending cost
     *  (soft Hamming distance from the channel hard decision). The first
     *  entry, when present, is the ML codeword and matches decodeFull().
     *  @param llr_in Input channel LLRs (n values).
     *  @param L      Maximum list size.
     *  @return base hard-output result + cost-ranked candidate list. */
    GRANDListResult decodeList(const float* llr_in, size_t L);

    /** SOGRAND: per-bit max-log a-posteriori LLRs (size n) derived from a
     *  List-GRAND search. Matches the BP decodePosterior() contract:
     *  post_out[i] > 0 => bit i more likely 0. Bits on which the whole list
     *  agrees fall back to the (clamped) channel LLR.
     *
     *  When the search finds no codeword — the normal outcome below the
     *  budget's reach, i.e. wherever budgetSufficient() is false — the
     *  list is empty, no error correction has taken place, and the output
     *  is the clamped CHANNEL LLR with converged=false. A caller that
     *  feeds this into an iterative loop (BICMDecoder) must fall back to
     *  the BP decoder on converged=false, exactly as the standalone
     *  ORBGRAND receive path does; using it as-is delivers uncorrected
     *  hard decisions.
     *  @param llr_in   Input channel LLRs (n values).
     *  @param post_out Output posterior LLRs (resized to n).
     *  @return Decode result; converged = list non-empty. */
    LDPCDecodeResult decodePosterior(const float* llr_in,
                                     std::vector<float>& post_out) override;

    /** Can this decoder's query budget cover this code?
     *  Evaluated once in the constructor from the configured budget and
     *  the code's (n, k). Callers MUST consult this before selecting
     *  ORBGRAND and fall back to BP — or refuse and show budgetError() —
     *  when it is false. The decoder still runs if asked: the decode
     *  entry points detect the hopeless case cheaply (see below) and
     *  return converged=false without burning the query budget. */
    bool budgetSufficient() const { return budget_.sufficient; }

    /** Human-readable explanation, empty when budgetSufficient(). */
    const std::string& budgetError() const { return budget_.reason; }

    /** Full budget report (ranks, weights, expected error count). */
    const ORBGRANDBudget& budget() const { return budget_; }

    /** Largest number of unsatisfied parity checks a reachable codeword
     *  can leave behind: max_weight × the largest variable-node degree of
     *  H. Flipping e bits toggles at most Σdeg(v) checks, so a hard
     *  decision whose syndrome weight exceeds this bound is provably more
     *  than max_weight bits from every codeword and the search cannot
     *  succeed — the decode paths use this to bail out before the
     *  O(n log n) reliability sort. */
    size_t maxReachableSyndromeWeight() const { return max_reachable_unsat_; }

    size_t infoBits()     const override { return H_->k; }
    size_t codewordBits() const override { return H_->n; }
    size_t parityChecks() const { return H_->m; }

    const LDPCMatrix& matrix() const { return *H_; }

private:
    // Syndrome helpers
    void computeSyndrome(const std::vector<uint8_t>& hard,
                         std::vector<uint8_t>& syndrome,
                         size_t& unsatisfied) const;

    void flipBit(std::vector<uint8_t>& hard, size_t bit_idx,
                 std::vector<uint8_t>& syndrome,
                 size_t& unsatisfied) const;

    // Pattern enumeration
    bool enumeratePatterns(std::vector<uint8_t>& hard,
                           std::vector<uint8_t>& syndrome,
                           size_t& unsatisfied,
                           LDPCDecodeResult& result);

    // Weight-specific pattern generators (return true if codeword found)
    bool tryWeight1(std::vector<uint8_t>& hard,
                    std::vector<uint8_t>& syndrome,
                    size_t& unsatisfied,
                    size_t lw, size_t& queries);

    bool tryWeight2(std::vector<uint8_t>& hard,
                    std::vector<uint8_t>& syndrome,
                    size_t& unsatisfied,
                    size_t lw, size_t& queries);

    bool tryWeight3(std::vector<uint8_t>& hard,
                    std::vector<uint8_t>& syndrome,
                    size_t& unsatisfied,
                    size_t lw, size_t& queries);

    bool tryWeight4(std::vector<uint8_t>& hard,
                    std::vector<uint8_t>& syndrome,
                    size_t& unsatisfied,
                    size_t lw, size_t& queries);

    // -----------------------------------------------------------------
    // List-GRAND collection (parallel path; preserves flip/unflip
    // invariant after every recorded candidate so the search continues).
    // -----------------------------------------------------------------
    struct ListCollector {
        size_t cap = 0;                     ///< Max list size (L)
        size_t n_bytes = 0;                 ///< ceil(n/8) snapshot size
        std::vector<GRANDCandidate> items;  ///< kept ascending by cost

        /** Insert a candidate (snapshot of `hard`, given cost) keeping the
         *  list sorted ascending by cost and capped at `cap`. */
        void offer(const std::vector<uint8_t>& hard, float cost);
        bool full() const { return items.size() >= cap; }
    };

    // Returns true to STOP the search (list full or query budget hit).
    bool collectWeight1(std::vector<uint8_t>& hard,
                        std::vector<uint8_t>& syndrome,
                        size_t& unsatisfied,
                        size_t lw, size_t& queries, ListCollector& col);
    bool collectWeight2(std::vector<uint8_t>& hard,
                        std::vector<uint8_t>& syndrome,
                        size_t& unsatisfied,
                        size_t lw, size_t& queries, ListCollector& col);
    bool collectWeight3(std::vector<uint8_t>& hard,
                        std::vector<uint8_t>& syndrome,
                        size_t& unsatisfied,
                        size_t lw, size_t& queries, ListCollector& col);
    bool collectWeight4(std::vector<uint8_t>& hard,
                        std::vector<uint8_t>& syndrome,
                        size_t& unsatisfied,
                        size_t lw, size_t& queries, ListCollector& col);

    std::shared_ptr<LDPCMatrix> H_;
    ORBGRANDConfig cfg_;
    ORBGRANDBudget budget_;
    size_t         max_reachable_unsat_ = 0;

    // Pre-allocated working storage
    std::vector<size_t> sorted_indices_;   ///< Reliability-sorted: index into original bits
    std::vector<float>  sorted_absllr_;    ///< |LLR| for sorted positions
    std::vector<uint8_t> hard_bits_;       ///< Working hard decision (n bits packed)
    std::vector<uint8_t> syndrome_;        ///< Working syndrome (m bits)
};

} // namespace gw
