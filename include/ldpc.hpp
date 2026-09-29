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
#include <vector>
#include <memory>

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
//             4-cycles → high error floor (audit #11 / SOTA-1).
//
// Protograph: a girth-conditioned QC-LDPC construction. For the degenerate
//             high rates it uses a TALLER base (more check rows, smaller
//             circulant q) carrying the SAME lifted dimensions (n, k, m are
//             bit-identical to Legacy for every rate) so nothing downstream
//             changes, while the finer base gives the shift-assignment room
//             to eliminate 4-cycles (girth >= 6). The IRA staircase parity
//             is unchanged, so the systematic encoder is identical and
//             Hc^T = 0 holds by construction.
enum class LDPCConstruction : uint8_t {
    Legacy     = 0,
    Protograph = 1,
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
};

/** Build LDPC matrix for given rate and block size.
 *  Deterministic — always produces the same matrix for the same params.
 *  @param construction  Legacy or girth-conditioned Protograph (see enum).
 *         All encoder/decoder paths default to the same value so a frame's
 *         encoder and every decoder always share one H. */
std::shared_ptr<LDPCMatrix> buildLDPCMatrix(
    FECRate rate, LDPCBlockSize blk,
    LDPCConstruction construction = LDPCConstruction::Protograph);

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

    /** Systematic encode: first k bits = info, remaining m bits = parity.
     *
     *  Only the first k bits of `info` are systematic. When k is not a
     *  multiple of 8 the bits above k in the final info byte are codeword
     *  PARITY positions, so the encoder masks them off before the
     *  systematic copy and derives the parity from the k real bits — the
     *  caller's bits above k are never read and never transmitted.
     *
     *  @param info  Packed bytes, at least infoBytes() = ceil(k/8) bytes.
     *               Only the first payloadBytes() bytes are usable payload
     *               (see payloadBytes()).
     *  @param cw    Output packed bytes, at least ceil(n/8) bytes
     *  @return true on success */
    bool encode(const uint8_t* info, uint8_t* cw) const;

    size_t infoBits()      const { return H_->k; }
    size_t codewordBits()  const { return H_->n; }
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

    size_t codewordBytes() const { return (H_->n + 7) / 8; }
    float  codeRate()      const { return float(H_->k) / float(H_->n); }

    const LDPCMatrix& matrix() const { return *H_; }

private:
    std::shared_ptr<LDPCMatrix> H_;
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

    /** Decode from channel LLRs.
     *  @param llr_in   Input LLRs (n values, positive = bit 0 more likely)
     *  @param info_out Decoded info bits as packed bytes, ceil(k/8) bytes
     *  @return Decode result (converged, iterations) */
    LDPCDecodeResult decode(const float* llr_in, uint8_t* info_out);

    /** Decode and hand back the payload REGARDLESS of convergence.
     *  Identical to decode() except that it writes exactly payloadBytes()
     *  bytes and its contract is explicit: the bytes are always written,
     *  including when result.converged is false, so the caller can run the
     *  Reed-Solomon outer decode and the frame CRC32 over them and let
     *  those decide acceptance (see LDPCDecodeResult::accepted).
     *  @param llr_in      Input LLRs (n values)
     *  @param payload_out At least payloadBytes() bytes. */
    LDPCDecodeResult decodePayload(const float* llr_in, uint8_t* payload_out);

    /** Decode from channel LLRs, returning hard bits for full codeword.
     *  @param llr_in    Input LLRs (n values)
     *  @param hard_out  Decoded codeword as packed bytes, ceil(n/8) bytes */
    LDPCDecodeResult decodeFull(const float* llr_in, uint8_t* hard_out);

    /** Decode and return full per-bit POSTERIOR LLRs (size n).
     *  Used by BICM-ID to compute extrinsic feedback to the demapper.
     *  Posterior[i] = channel_llr[i] + sum(check-to-variable messages incoming to var i).
     *
     *  @param llr_in   Input LLRs (n values)
     *  @param post_out Output posterior LLRs (size n; resized as needed)
     *  @return Decode result with converged/iterations/avg_magnitude. */
    LDPCDecodeResult decodePosterior(const float* llr_in,
                                      std::vector<float>& post_out) override;

    size_t infoBits()     const override { return H_->k; }
    size_t codewordBits() const override { return H_->n; }

    /** Info BUFFER size, ceil(k/8) — never a capacity (see payloadBytes). */
    size_t infoBytes()    const { return (H_->k + 7) / 8; }

    /** Usable payload capacity in whole bytes, floor(k/8) — the only
     *  capacity a frame layer may use, matching LDPCEncoder::payloadBytes(). */
    size_t payloadBytes() const { return H_->k / 8; }

    const LDPCMatrix& matrix() const { return *H_; }

private:
    bool checkParity(const std::vector<uint8_t>& hard) const;
    size_t countUnsatisfied(const std::vector<uint8_t>& hard) const;
    void hardDecision(const std::vector<float>& llr,
                      std::vector<uint8_t>& hard) const;

    std::shared_ptr<LDPCMatrix> H_;
    size_t max_iter_;
    float  norm_factor_; // min-sum normalization (0.75 typical)

    // Working storage (pre-allocated)
    std::vector<float>         posterior_;      // n
    std::vector<std::vector<float>> msg_c2v_;   // per check → variables
    std::vector<uint8_t>       hard_bits_;      // n packed bytes
};

} // namespace gw
