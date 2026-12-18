/**
 * @file air_codeword.hpp
 * @brief The codeword codec of the stream air interface: container bytes to
 *        the cells of one codeword of the codeword grid (a full word, or a
 *        shortened word) and the repetition cells that follow it, the receive
 *        side back to container bytes, and the filler cell sequence.
 *
 * The codec works on cells only: no frame, no interleaver, no carrier. For a
 * full word it produces exactly the bits and cells the frame codec produces
 * for the same container, scrambler seed, and mode, in codeword order (before
 * any cell permutation), and it decodes them the same way. It shares today's
 * building blocks (scrambler, outer code, LDPC code, bit permutations, Gray
 * map, demapper, container seal and open) and adds the shortening and the
 * repetition cells.
 *
 * Terms
 *   word       one codeword: `n_t` transmitted bits, in codeword order t[0 ..
 *              n_t). A full word has n_t = n_tx; a shortened word has dropped
 *              its first Delta transmitted bits (they are known zeros).
 *   cells      the word's cells: ceil(n_t / bps) cells, sent `r` times back to
 *              back.
 *   repetition E cells that follow the word, carrying
 *              e[i] = t[(k_t + i) mod n_t], i = 0 .. E bps - 1.
 */
#pragma once

#include "air_frame.hpp"
#include "ldpc.hpp"
#include "link_frame.hpp"
#include "reed_solomon.hpp"
#include "symbol_mapper.hpp"
#include "types.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace gw {

/** Tag of the bit permutation of a shortened word:
 *  linkPermutation(n_sh, mix32(interleaver_seed, n_sh, kAirBitPermTag)). */
inline constexpr uint32_t kAirBitPermTag = 0xB175u;

/** Codeword index of the filler sequence's generator seed. */
inline constexpr uint16_t kAirFillerIndex = 0x7F;

/** Today's default interleaver seed (`LinkFrameConfig::interleaver_seed`). */
inline constexpr uint32_t kAirDefaultInterleaverSeed = 0x47574C4Bu;

/** The size of one word of a mode: a full word (`Delta` 0) or a word shortened
 *  by `Delta` bits. */
struct AirCwShape {
    bool        ok = false;
    std::string reason;          ///< a sentence when !ok
    uint64_t    Delta = 0;       ///< transmitted bits dropped (a multiple of 8)
    uint64_t    n_t = 0;         ///< bits of the word, n_tx - Delta
    uint64_t    k_t = 0;         ///< index in t of the first parity bit, k - p0 - Delta
    uint64_t    U = 0;           ///< cells of one copy, ceil(n_t / bps)
    uint64_t    cells = 0;       ///< cells of the word, U r
    uint64_t    container_bytes = 0;  ///< container size, B + 6
    uint64_t    payload_bytes = 0;    ///< B
};

/** What the decoder reports about one word. The container's CRC-32 check is
 *  the caller's (`linkContainerOpen`); a word counts as received when
 *  `outer_ok` and that check both pass. */
struct AirCwDecodeResult {
    bool   outer_ok = false;       ///< the Reed-Solomon decode succeeded (true when the mode has none)
    int    rs_corrected = 0;       ///< byte errors the outer decode corrected
    bool   converged = false;      ///< LDPC syndrome clean (a diagnostic, not acceptance)
    size_t unsatisfied_checks = 0;
    size_t iterations = 0;
    float  avg_magnitude = 0.f;
};

/**
 * One mode's codeword codec. Not thread safe: one instance per thread.
 *
 * Reusable across codewords and kept for the object's life: the mode's LDPC
 * encoder and decoder, the Reed-Solomon tables, the Gray mapper, the full word's
 * bit permutation, and every scratch buffer. Built the first time a shape is
 * used and then kept: the bit permutation and outer-code plan of that shape
 * (`prepare` builds them ahead, off the real-time path). Allocated per call:
 * nothing of this class's own once `prepare` has run for the shape and the
 * repetition count is at most one full word's cells; the LDPC decoder,
 * Reed-Solomon, and mapper calls are used as the frame codec uses them and
 * were not audited for their own allocations.
 */
class AirCodewordCodec {
public:
    /** `mode` is a mode index of the mode table. `ok()` is false for an
     *  undefined mode. */
    explicit AirCodewordCodec(uint8_t mode,
                              uint32_t interleaver_seed = kAirDefaultInterleaverSeed);
    ~AirCodewordCodec();
    AirCodewordCodec(const AirCodewordCodec&) = delete;
    AirCodewordCodec& operator=(const AirCodewordCodec&) = delete;

    bool ok() const { return ok_; }
    const AirModeInfo& info() const { return info_; }

    /** The shape of a word shortened by `delta` bits (0: a full word). Not ok
     *  when `delta` is not a multiple of 8, exceeds `k - p0`, or leaves no
     *  room for a container with one payload byte or no valid outer code. The
     *  period rule (when to shorten) is `airPeriod`'s, not this function's. */
    AirCwShape shape(uint64_t delta) const;

    /** The shape the period's tail names: `period.Delta` when the tail is a
     *  shortened word, 0 otherwise. Not ok when the period's `n_sh`, `C_sh`, or
     *  `B_sh` disagree with the shape computed here. */
    AirCwShape shapeOfTail(const AirPeriod& period) const;

    /** Build the tables of `shape` (bit permutation, outer-code plan). */
    bool prepare(const AirCwShape& shape);

    /** Encode one word. `container` holds `shape.container_bytes` sealed bytes
     *  (`linkContainerSeal`); the codec scrambles a copy with seed
     *  `linkScramblerSeed(f_r, w)`, adds the outer code, shortens, encodes,
     *  permutes, and maps. Writes `shape.cells` cells to `cells`, and when
     *  `rep_count` > 0 the `rep_count` repetition cells that follow the word
     *  to `rep_cells`. False for a shape that is not ok or a null pointer. */
    bool encode(const AirCwShape& shape, const uint8_t* container, uint8_t f_r, uint16_t w,
                ComplexSample* cells, ComplexSample* rep_cells = nullptr,
                size_t rep_count = 0);

    /** Decode one word from equalized cells and per-cell noise variances
     *  (`shape.cells` of each), and, when `rep_count` > 0, its repetition
     *  cells. A variance that is not finite or not above 0 marks an erased
     *  cell. Writes `shape.container_bytes` bytes to `container_out` (the
     *  descrambled container; the caller checks its CRC-32). */
    AirCwDecodeResult decode(const AirCwShape& shape, const ComplexSample* cells,
                             const float* noise_var, const ComplexSample* rep_cells,
                             const float* rep_noise_var, size_t rep_count,
                             uint8_t f_r, uint16_t w, uint8_t* container_out);

    /** Demap with the piecewise-linear demapper (the default, as the frame
     *  codec) or the exact one. */
    void setUsePWL(bool on) { use_pwl_ = on; }

private:
    struct Tables {
        std::vector<uint32_t> perm;   ///< sent bit i = word bit perm[i], n_t entries
        RSOuterPlan           rs;     ///< outer-code plan of the word's block
        size_t                block_bytes = 0;   ///< floor(k / 8) - Delta / 8
    };
    const Tables* tablesFor(const AirCwShape& shape);

    bool ok_ = false;
    uint8_t mode_ = 0;
    uint32_t seed_ = 0;
    bool use_pwl_ = true;
    AirModeInfo info_;
    LinkMode lm_;
    size_t n_ = 0, k_ = 0, p0_ = 0, bps_ = 0, info_bytes_ = 0, n_bytes_ = 0;
    std::unique_ptr<LDPCEncoder> enc_;
    std::unique_ptr<LDPCDecoder> dec_;
    std::unique_ptr<SymbolMapper> mapper_;
    ReedSolomon rs_;
    std::map<uint64_t, Tables> tables_;   ///< by Delta

    // scratch, reused by every call
    std::vector<uint8_t> block_, info_buf_, cw_, tbits_, pbits_, rep_bits_, payload_;
    ComplexBuf word_cells_, rep_cells_buf_, dem_cells_;
    std::vector<float> dem_nv_, llrs_, rep_llrs_, acc_, llr_tx_;
};

/** Filler cells `first .. first + count - 1` of the sequence for frame counter
 *  `f`: the cell at `(f, s, d)` is number `s D + d`. */
void airFillerCells(uint8_t f, uint64_t first, size_t count, ComplexBuf& out);

/** The single filler cell number `cell_number` of frame counter `f` (builds the
 *  sequence up to that cell: use `airFillerCells` for a run of cells). */
ComplexSample airFillerCell(uint8_t f, uint64_t cell_number);

} // namespace gw
