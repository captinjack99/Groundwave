/**
 * @file ldpc.hpp
 * @brief LDPC Forward Error Correction for Groundwave v2
 *
 * Quasi-Cyclic LDPC with IRA (Irregular Repeat-Accumulate) structure:
 *   H = [ H_info | H_parity ]
 * where H_parity has a staircase (dual-diagonal) structure enabling
 * linear-time systematic encoding.
 *
 * Block sizes chosen for soundcard modem latency:
 *   Short:  n=2160 bits (270 bytes) — ~3 OFDM symbols @ QAM16/FFT256
 *   Normal: n=8640 bits (1080 bytes) — ~11 OFDM symbols
 *
 * Decoder: Normalized min-sum belief propagation.
 *
 * LDPCDecoder (layered normalized min-sum BP) is the DEFAULT receive
 * decoder for every rate and block size. ORBGRANDDecoder (orbgrand.hpp) is
 * opt-in and is only usable where its query budget covers the code — ask
 * ORBGRANDDecoder::budgetSufficient() before selecting it.
 *
 * Payload capacity is payloadBytes() = floor(k/8) bytes on both ends.
 * infoBytes() = ceil(k/8) is a BUFFER size and must never be used as a
 * capacity.
 *
 * Frame acceptance is decided by the Reed-Solomon outer code plus the
 * frame CRC32, never by LDPCDecodeResult::converged.
 */
#pragma once

#include "types.hpp"
#include "soft_decoder.hpp"
#include <cmath>
#include <stdexcept>
#include <vector>
#include <memory>
#include <string>

namespace gw {

// =========================================================================
// Block Size
// =========================================================================

enum class LDPCBlockSize : uint8_t {
    Short  = 0,  // n=2160  (q=90)
    Normal = 1,  // n=8640  (q=360)
};

// =========================================================================
// Code-construction method
// =========================================================================
//
// Legacy:     the original LCG-random base-matrix generator. For the
//             high rates (8/9, 9/10) the base has only m_base=3 check rows,
//             so every info column connects all 3 rows — a dense,
//             repetition-like protograph riddled with unavoidable lifted
//             4-cycles → high error floor.
//
// Protograph: a girth-conditioned QC-LDPC construction. For the degenerate
//             high rates it uses a TALLER base (more check rows, smaller
//             circulant q) carrying the SAME lifted dimensions (n, k, m are
//             bit-identical to Legacy for every rate) so nothing downstream
//             changes, while the finer base gives the shift-assignment room
//             to eliminate 4-cycles (girth >= 6). The IRA staircase parity
//             is unchanged, so the systematic encoder is identical and
//             Hc^T = 0 holds by construction.
//
// LowRate:    codes designed for rates 1/4, 1/3 and 2/5 at the Short block
//             only (buildLDPCMatrix throws std::invalid_argument for any
//             other rate or block). Their k is a multiple of 8, so the
//             payload is exactly k/8 bytes, and their dimensions differ from
//             the Legacy/Protograph codes of the same rate (see
//             lowRateLDPCProtograph()). Rate 1/4 has information columns
//             of degree 5 to 7; rates 1/3 and 2/5 have one punctured
//             information column of degree 16 (never transmitted) and the
//             rest of degree 3 to 8. The parity part is lower triangular
//             (degree-2 columns, plus one degree-3 parity block at 1/3 and
//             2/5) and its last block is closed by a bit-level accumulator,
//             so no block of degree-1 variable nodes exists (exactly one
//             degree-1 bit, the accumulator end). Circulant shifts come from
//             a girth-conditioned search with a fixed seed (girth 8 for all
//             three). Encoding is the same forward substitution as the
//             other constructions.
enum class LDPCConstruction : uint8_t {
    Legacy     = 0,
    Protograph = 1,
    LowRate    = 2,
};

// =========================================================================
// LDPC Matrix (sparse H)
// =========================================================================

struct LDPCMatrix {
    size_t n;  // codeword bits
    size_t k;  // information bits
    size_t m;  // parity bits (n - k)
    size_t q;  // circulant expansion factor

    // Sparse H: rows[check_idx] = list of variable indices
    std::vector<std::vector<uint32_t>> rows;
    // Sparse H: cols[var_idx] = list of check indices
    std::vector<std::vector<uint32_t>> cols;

    // Leading codeword positions [0, punctured) that are information bits
    // but are never transmitted. 0 for every code that punctures nothing.
    // When nonzero, LDPCEncoder/LDPCDecoder::codewordBits() is n - punctured
    // (the transmitted length) while n stays the length of the mother code.
    size_t punctured = 0;
};

/** Build LDPC matrix for given rate and block size.
 *  Deterministic — always produces the same matrix for the same params.
 *  @param construction  Legacy, girth-conditioned Protograph, or LowRate
 *         (see enum). All encoder/decoder paths default to the same value so
 *         a frame's encoder and every decoder always share one H.
 *  @throws std::invalid_argument for LowRate at a rate or block it does not
 *         define. */
std::shared_ptr<LDPCMatrix> buildLDPCMatrix(
    FECRate rate, LDPCBlockSize blk,
    LDPCConstruction construction = LDPCConstruction::Protograph);

/** A base matrix to be lifted by liftLDPCProtograph().
 *
 *  rows[r][c]: '.' no edge, '1' one q x q circulant, '2' only at the
 *  bottom-right cell: identity plus the bit-level accumulator (row t of the
 *  block also holds column t-1, t >= 1). Columns [0, k_b) are information,
 *  [k_b, n_b) parity with k_b = n_b - m_b. The parity part must be lower
 *  triangular with a '1' on its diagonal (lifted as the identity), so the
 *  encoder solves it by forward substitution. The first `punctured` base
 *  columns must be information columns; their q x punctured bits are not
 *  transmitted. */
struct LDPCProtograph {
    std::vector<std::string> rows;
    size_t   q         = 0;
    size_t   punctured = 0;   // base columns, from column 0
    uint32_t seed      = 0;   // shift-search seed
};

/** Lift a base matrix: every '1' cell that is not on the parity diagonal
 *  gets the circulant shift that creates no 4-cycle and the fewest 6-cycles
 *  in the lifted graph built so far (cells taken in order of increasing
 *  column degree; ties broken by a fixed-seed shuffle). Deterministic.
 *  @throws std::invalid_argument for a malformed base, or when no shift
 *          avoids a 4-cycle. */
std::shared_ptr<LDPCMatrix> liftLDPCProtograph(const LDPCProtograph& proto);

/** The base matrix, circulant size and seed of the LowRate code for
 *  `rate` at the Short block (exposed so a measurement harness can relift
 *  or inspect it). @throws std::invalid_argument where LowRate is undefined. */
LDPCProtograph lowRateLDPCProtograph(FECRate rate);

/** True when LowRate defines a code for (rate, blk). */
bool hasLowRateLDPC(FECRate rate, LDPCBlockSize blk);

/** The min-sum normalization factor measured best for a code (lowest
 *  Eb/N0 at frame error rate 1e-2 on BPSK/AWGN, 25 iterations, among
 *  0.70 to 0.95 in steps of 0.05). Measured for the Short block of the
 *  Protograph construction (the default) and for LowRate; 0.75, today's
 *  decoder default, everywhere else. Every LDPCDecoder built from
 *  (rate, blk, iters, construction) starts with this value; an explicit
 *  matrix decoder starts at 0.75 (see LDPCDecoder::setNormalization). */
float ldpcRecommendedNormalization(FECRate rate, LDPCBlockSize blk,
                                   LDPCConstruction construction);

/** Count the number of length-4 cycles (girth-4 events) in the lifted
 *  Tanner graph of H. A 4-cycle is a pair of variable nodes sharing two
 *  common check nodes; the count is sum over variable-pairs of
 *  C(common_checks, 2). Zero means girth >= 6. Diagnostic / test use. */
size_t countLDPCShortCycles(const LDPCMatrix& H);

// =========================================================================
// LDPC Encoder
// =========================================================================

class LDPCEncoder {
public:
    LDPCEncoder(FECRate rate, LDPCBlockSize blk,
                LDPCConstruction construction = LDPCConstruction::Protograph);

    /** Encoder for an explicit matrix (for example one from
     *  liftLDPCProtograph()). @throws std::invalid_argument unless every
     *  check row c holds parity position k + c and no later parity
     *  position, which is what forward-substitution encoding needs. */
    explicit LDPCEncoder(std::shared_ptr<LDPCMatrix> H);

    /** Systematic encode: first k bits = info, remaining m bits = parity.
     *
     *  Only the first k bits of `info` are systematic. When k is not a
     *  multiple of 8 the bits above k in the final info byte are codeword
     *  PARITY positions, so the encoder masks them off before the
     *  systematic copy and derives the parity from the k real bits — the
     *  caller's bits above k are never read and never transmitted.
     *
     *  The k % 8 bits BELOW k in that byte (the "tail" past payloadBytes())
     *  are information bits and are encoded and transmitted as the caller
     *  left them, unless setZeroTail(true) was called. Every transmitter in
     *  this tree zero-fills them (the frame is payloadBytes() long and is
     *  resized to infoBytes() with zeros before encode()).
     *
     *  With punctured positions (matrix().punctured > 0) the codeword is
     *  computed in full and only positions [punctured, n) are written to
     *  `cw`, from bit 0: codewordBits() bits.
     *
     *  @param info  Packed bytes, at least infoBytes() = ceil(k/8) bytes.
     *               Only the first payloadBytes() bytes are usable payload
     *               (see payloadBytes()).
     *  @param cw    Output packed bytes, at least codewordBytes() bytes
     *  @return true on success */
    bool encode(const uint8_t* info, uint8_t* cw) const;

    /** When on, the k % 8 information bits past payloadBytes() are encoded
     *  as zero whatever the caller left there, so a decoder may treat them
     *  as known (LDPCDecoder::setKnownZeroTail). Off by default (today's
     *  behavior). No effect when k is a multiple of 8. */
    void setZeroTail(bool on) { zero_tail_ = on; }
    bool zeroTail() const { return zero_tail_; }

    size_t infoBits()      const { return H_->k; }
    /** Transmitted codeword length: n minus the punctured positions. */
    size_t codewordBits()  const { return H_->n - H_->punctured; }
    size_t parityBits()    const { return H_->m; }

    /** Size of the info BUFFER in bytes, ceil(k/8).
     *  This is a buffer size, never a capacity: when k is not a multiple
     *  of 8 the last byte is only partly systematic. Use payloadBytes()
     *  for capacity. */
    size_t infoBytes()     const { return (H_->k + 7) / 8; }

    /** Usable payload capacity in whole bytes, floor(k/8).
     *  This is the ONLY capacity a frame layer may use. Five of the eleven
     *  Short-block rates have k not a multiple of 8 (1/4 k=540, 2/5 k=900,
     *  3/5 k=1350, 3/4 k=1620, 9/10 k=2430); sizing a frame from
     *  infoBytes() there puts the last payload byte — in practice the low
     *  byte of the frame CRC32 — partly into parity positions and the
     *  frame cannot round-trip. */
    size_t payloadBytes()  const { return H_->k / 8; }

    size_t codewordBytes() const { return (codewordBits() + 7) / 8; }
    float  codeRate()      const { return float(H_->k) / float(codewordBits()); }

    const LDPCMatrix& matrix() const { return *H_; }

private:
    std::shared_ptr<LDPCMatrix> H_;
    bool zero_tail_ = false;
};

// =========================================================================
// LDPC Decoder (Normalized Min-Sum BP)
// =========================================================================

struct LDPCDecodeResult {
    /** Syndrome-clean: the decoder's hard decision satisfies every parity
     *  check. This is a DECODER DIAGNOSTIC, not frame acceptance.
     *  A codeword can be syndrome-clean and still be the wrong codeword,
     *  and — far more often — a non-converged block can carry bit-exact
     *  information bits, because the IRA parity staircase leaves the last
     *  circulant block of parity columns at variable-node degree 1 and the
     *  residual errors concentrate there, outside the payload. Gating
     *  delivery on this flag throws away good frames. */
    bool   converged  = false;

    /** Parity checks still unsatisfied when the decoder stopped; 0 exactly
     *  when converged. A small count means "nearly decoded" — useful for
     *  quality displays and for deciding whether a retry is worthwhile,
     *  never for accepting or rejecting a frame. */
    size_t unsatisfied_checks = 0;

    size_t iterations = 0;
    float  avg_magnitude = 0.f; // average |LLR| after decoding (confidence)

    /** Frame acceptance. No decoder in this file ever sets this: an inner
     *  code cannot know whether a payload is acceptable. The frame layer
     *  sets it after the Reed-Solomon outer decode and the frame CRC32
     *  have both passed, and callers gate delivery, counters and status on
     *  THIS field — not on `converged`. */
    bool   accepted = false;
};

class LDPCDecoder : public ISoftDecoder {
public:
    LDPCDecoder(FECRate rate, LDPCBlockSize blk, size_t max_iter = 50,
                LDPCConstruction construction = LDPCConstruction::Protograph);

    /** Decoder for an explicit matrix (for example one from
     *  liftLDPCProtograph()). */
    explicit LDPCDecoder(std::shared_ptr<LDPCMatrix> H, size_t max_iter = 50);

    // Every decode entry point takes codewordBits() channel LLRs: the
    // transmitted positions, in the order LDPCEncoder::encode() writes them.
    // Punctured positions (matrix().punctured) start at LLR 0 internally.

    /** Decode from channel LLRs.
     *  @param llr_in   Input LLRs (codewordBits() values, positive = bit 0
     *                  more likely)
     *  @param info_out Decoded info bits as packed bytes, ceil(k/8) bytes
     *  @return Decode result (converged, iterations) */
    LDPCDecodeResult decode(const float* llr_in, uint8_t* info_out);

    /** Decode and hand back the payload REGARDLESS of convergence.
     *  Identical to decode() except that it writes exactly payloadBytes()
     *  bytes and its contract is explicit: the bytes are always written,
     *  including when result.converged is false, so the caller can run the
     *  Reed-Solomon outer decode and the frame CRC32 over them and let
     *  those decide acceptance (see LDPCDecodeResult::accepted).
     *  @param llr_in      Input LLRs (codewordBits() values)
     *  @param payload_out At least payloadBytes() bytes. */
    LDPCDecodeResult decodePayload(const float* llr_in, uint8_t* payload_out);

    /** Decode from channel LLRs, returning hard bits for the transmitted
     *  codeword (the layout LDPCEncoder::encode() writes).
     *  @param llr_in    Input LLRs (codewordBits() values)
     *  @param hard_out  Decoded codeword as packed bytes, ceil(codewordBits()/8) */
    LDPCDecodeResult decodeFull(const float* llr_in, uint8_t* hard_out);

    /** Decode and return per-bit POSTERIOR LLRs of the transmitted positions
     *  (size codewordBits()). Used by BICM-ID to compute extrinsic feedback
     *  to the demapper.
     *  Posterior[i] = channel_llr[i] + sum(check-to-variable messages incoming to var i).
     *
     *  @param llr_in   Input LLRs (codewordBits() values)
     *  @param post_out Output posterior LLRs (resized to codewordBits())
     *  @return Decode result with converged/iterations/avg_magnitude. */
    LDPCDecodeResult decodePosterior(const float* llr_in,
                                      std::vector<float>& post_out) override;

    /** When on, the k % 8 information bits past payloadBytes() are taken as
     *  known zeros: they get a fixed strong prior (+kKnownBitLLR) in place
     *  of their channel LLR before decoding. Valid only when the transmitter
     *  zero-fills those bits (every transmitter in this tree does; an
     *  encoder can be made to guarantee it with LDPCEncoder::setZeroTail).
     *  Off by default (today's behavior). No effect when k % 8 == 0. */
    void setKnownZeroTail(bool on) { known_zero_tail_ = on; }
    bool knownZeroTail() const { return known_zero_tail_; }
    static constexpr float kKnownBitLLR = 100.f;

    /** Min-sum normalization factor applied to every check-to-variable
     *  message. A decoder built from (rate, blk, iters, construction)
     *  starts at ldpcRecommendedNormalization() for its code (0.75 except
     *  the Short Protograph rates 1/4, 1/3, 2/5, 1/2 and the LowRate codes);
     *  one built from an explicit matrix starts at 0.75. @throws
     *  std::invalid_argument for a value that is not finite and positive. */
    void setNormalization(float a) {
        if (!(a > 0.f) || !std::isfinite(a))
            throw std::invalid_argument("LDPCDecoder::setNormalization: need a finite value above 0");
        norm_factor_ = a;
    }
    float normalization() const { return norm_factor_; }

    size_t infoBits()     const override { return H_->k; }
    /** Transmitted codeword length: n minus the punctured positions. */
    size_t codewordBits() const override { return H_->n - H_->punctured; }

    /** Info BUFFER size, ceil(k/8) — never a capacity (see payloadBytes). */
    size_t infoBytes()    const { return (H_->k + 7) / 8; }

    /** Usable payload capacity in whole bytes, floor(k/8) — the only
     *  capacity a frame layer may use, matching LDPCEncoder::payloadBytes(). */
    size_t payloadBytes() const { return H_->k / 8; }

    const LDPCMatrix& matrix() const { return *H_; }

private:
    void init();
    // Runs the decoder; leaves the full-length hard decision in hard_bits_
    // and the posteriors in posterior_.
    LDPCDecodeResult decodeCore(const float* llr_in);
    bool checkParity() const;   ///< every check satisfied by the signs of posterior_
    size_t countUnsatisfied(const std::vector<uint8_t>& hard) const;
    void hardDecision(const std::vector<float>& llr,
                      std::vector<uint8_t>& hard) const;

    std::shared_ptr<LDPCMatrix> H_;
    size_t max_iter_;
    float  norm_factor_; // min-sum normalization (0.75 typical)
    bool   known_zero_tail_ = false;

    // Working storage (pre-allocated)
    /// Checks decoded at once: four that follow each other and share no
    /// variable, or a single one.
    struct RowGroup {
        uint32_t lanes;    ///< 4 or 1
        uint32_t degree;   ///< edges of each check
        size_t   first;    ///< of its edges in edge_var_ and edge_msg_, the checks side by side
    };
    std::vector<float>         posterior_;
    std::vector<RowGroup>      groups_;
    std::vector<uint32_t>      edge_var_;       // variable of each edge
    std::vector<uint8_t>       edge_run_;       // by edge of a group (at its first / 4): the four variables follow each other
    std::vector<float>         edge_msg_;       // last check-to-variable message of each edge
    std::vector<float>         v2c_;            // the group at hand
    std::vector<uint8_t>       hard_bits_;      // n packed bytes
};

} // namespace gw
