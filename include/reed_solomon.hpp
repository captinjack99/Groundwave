/**
 * @file reed_solomon.hpp
 * @brief Reed-Solomon outer code over GF(256), 16 parity bytes per block.
 *
 * Concatenated with LDPC: LDPC handles soft-decision channel bits, RS
 * mops up the rare residual byte errors that survive the LDPC waterfall.
 * Standard concatenation strategy from DVB-T (RS(204,188), CCSDS, etc.)
 * — produces a meaningfully steeper waterfall slope on the post-FEC
 * error rate at a small (~8% at typical block sizes) bitrate cost.
 *
 * Implementation:
 *   - Field: GF(256) with primitive polynomial 0x11D (CCSDS standard).
 *   - Generator polynomial: product of (x − α^i) for i in [1..16].
 *   - Encoder: long-division by g(x) using LFSR.
 *   - Decoder: Berlekamp-Massey error locator + Chien search + Forney.
 *
 * Each block carries `data_bytes` message bytes followed by 16 parity
 * bytes. The block length is variable (shortened-RS) up to 255 bytes
 * total. Block lengths < 17 are not useful (no room for data + parity).
 *
 * A block without errors, which is nearly every block, is known by its parity
 * bytes alone: they are computed anew by table, a byte of the message at a
 * time, and compared. Only a block that differs goes through the decoder.
 */
#pragma once

#include <cstdint>
#include <cstddef>
#include <array>
#include <vector>

namespace gw {

class ReedSolomon {
public:
    static constexpr size_t PARITY_BYTES = 16;
    static constexpr size_t MAX_BLOCK    = 255;

    ReedSolomon();

    /** Encode `data_len` bytes of input followed by 16 parity bytes
     *  written into the same `block` buffer at offset data_len.
     *  Caller must size `block` to at least data_len + 16 bytes.
     *
     *  @return true on success (data_len >= 1 and data_len + 16 ≤ 255). */
    bool encode(uint8_t* block, size_t data_len) const;

    /** Decode `block` of size data_len + 16. On output, the first
     *  data_len bytes contain the corrected message. Returns the
     *  number of byte errors corrected, or -1 if the block is
     *  uncorrectable (more than 8 errors).
     *
     *  Decoder is in-place: input bytes are overwritten with corrected
     *  values. The parity bytes are also corrected (they're part of the
     *  codeword) but typically the caller discards them. When it returns
     *  -1 the block is left exactly as received, never half-corrected, so
     *  a caller that still hands the bytes to a CRC check sees the channel
     *  output rather than the decoder's spurious guesses. */
    int decode(uint8_t* block, size_t data_len) const;

    /** Convenience wrapper: copy data to a temporary buffer, encode,
     *  and return the {data | parity} block.
     *  Returns an EMPTY vector when encode() would reject the length
     *  (data_len < 1, or data_len + 16 > 255) — callers must check,
     *  because a same-length block with zero parity is indistinguishable
     *  from a valid one until the receiver fails to decode it. */
    std::vector<uint8_t> encodeCopy(const uint8_t* data, size_t data_len) const;

private:
    // GF(256) arithmetic tables. Built once in the ctor.
    std::array<uint8_t, 512> exp_;   // antilog table (with wrap-around for mul)
    std::array<uint8_t, 256> log_;   // discrete log table

    // Generator polynomial coefficients: g(x) = ∏(x - α^i), i=1..16.
    // Stored as 17 coefficients g_[0..16] with g_[16] = 1 (leading).
    std::array<uint8_t, PARITY_BYTES + 1> gen_;

    /// What one byte of the division leaves on the remainder: the 16 parity
    /// bytes in two words, the first byte lowest.
    struct Remainder { uint64_t lo = 0, hi = 0; };
    std::array<Remainder, 256> step_;

    /** Remainder of `data_len` message bytes: the parity bytes encode() sends. */
    Remainder divide(const uint8_t* data, size_t data_len) const;

    uint8_t mul(uint8_t a, uint8_t b) const {
        if (a == 0 || b == 0) return 0;
        return exp_[log_[a] + log_[b]];
    }
    uint8_t div(uint8_t a, uint8_t b) const {
        if (a == 0) return 0;
        return exp_[(log_[a] + 255 - log_[b]) % 255];
    }
    // (pow_field removed — it had no callers. mul/div already guard the
    // log_[0]=0 aliasing via their explicit zero checks above.)
};

// =========================================================================
// Outer code over an LDPC payload of any size
// =========================================================================

/**
 * How the Reed-Solomon outer code covers one LDPC payload.
 *
 * A single RS codeword spans at most MAX_BLOCK = 255 bytes, but two of the
 * shipped Short-block rates carry more than that (8/9: 270 bytes, 9/10:
 * 303), and those were silently sent with no outer code at all. The payload
 * is now split into ceil(payload / 255) shortened RS codewords that are
 * BYTE-INTERLEAVED over it (byte i of the block belongs to codeword i mod m),
 * so a burst of residual LDPC byte errors is shared between the codewords
 * instead of exhausting one of them. Codeword lengths differ by at most one
 * byte; each carries 16 parity bytes. With one codeword the layout is the
 * original [data | parity].
 */
struct RSOuterPlan {
    size_t block_bytes = 0;  ///< Payload bytes the outer code spans
    size_t codewords   = 0;  ///< RS codewords over the block; 0 = outer code off
    size_t data_bytes  = 0;  ///< Frame bytes carried: block - 16 x codewords
                             ///< (the whole block when the code is off)
    bool   active() const { return codewords > 0; }
    size_t parityBytes() const { return codewords * ReedSolomon::PARITY_BYTES; }
};

/** Plan the outer code for an LDPC payload of `payload_bytes` (the
 *  LDPCEncoder::payloadBytes() capacity, never infoBytes()). Returns an
 *  inactive plan when `enabled` is false or the payload is too small to
 *  leave any message byte in every codeword. */
RSOuterPlan planRSOuter(size_t payload_bytes, bool enabled);

/** Encode in place: `block` holds plan.data_bytes frame bytes on input and
 *  plan.block_bytes interleaved RS bytes on output. Buffer must hold
 *  plan.block_bytes. No-op returning true for an inactive plan. */
bool rsOuterEncode(const ReedSolomon& rs, const RSOuterPlan& plan,
                   uint8_t* block);

/** Decode in place: `block` holds plan.block_bytes received bytes on input
 *  and the plan.data_bytes frame bytes on output — corrected where every
 *  codeword decoded, as received where one did not (the frame CRC then
 *  decides). Returns the byte errors corrected, or -1 when any codeword was
 *  uncorrectable. Returns 0 for an inactive plan. */
int rsOuterDecode(const ReedSolomon& rs, const RSOuterPlan& plan,
                  uint8_t* block);

} // namespace gw
