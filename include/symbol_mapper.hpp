/**
 * @file symbol_mapper.hpp
 * @brief QAM constellation mapping / demapping with soft LLR output
 */
#pragma once

#include "types.hpp"
#include <vector>

namespace gw {

/** Bit-pattern <-> constellation-point labeling for square QAM.
 *
 *  Gray (default): adjacent constellation points differ in exactly one bit.
 *    Minimizes uncoded BER (a symbol error usually flips one bit) and makes
 *    each bit's max-log LLR depend on a single I/Q coordinate. That same
 *    separability flattens the BICM-ID demapper EXIT curve: feeding back the
 *    other bits' a-priori information cannot change a bit's max-log decision,
 *    so the iterative loop has nothing to exchange (I_E ~ const vs I_A).
 *
 *  AntiGray: a labeling whose Euclidean-nearest neighbors differ in MANY bits
 *    (maximizes the average Hamming distance between adjacent points). The
 *    first (prior-free) pass is worse, but every bit now COUPLES to the others
 *    through the constellation, giving the prior-aware demapper a positive-slope
 *    EXIT curve — the textbook BICM-ID-friendly labeling. Geometry, energy
 *    normalization and all LLR machinery are unchanged; only the level<->label
 *    permutation differs. BPSK/QPSK (1-2 bits) are identical to Gray.
 *
 *    The per-dimension permutation is built in closed form (O(2^bits_dim)),
 *    so every square QAM up to 4096 is constructed in microseconds; see
 *    antiGrayLevels() in symbol_mapper.cpp for the construction and the
 *    optimality argument.
 */
enum class Labeling : uint8_t { Gray = 0, AntiGray = 1 };

class SymbolMapper {
public:
    explicit SymbolMapper(Modulation mod, Labeling labeling = Labeling::Gray);

    /** Map packed bytes → complex symbols (MSB first). Emits
     *  ceil(num_bits / bitsPerSymbol()) symbols: a trailing partial symbol
     *  carries the remaining bits in its high positions, zero-padded below. */
    void mapBytes(const uint8_t* bytes, size_t num_bits, ComplexBuf& symbols) const;

    /** Hard-demap a single symbol → bit index */
    uint16_t demapHard(ComplexSample sym) const;

    /** Soft-demap: compute LLRs for all bits of one symbol (max-log-MAP) */
    void demapSoft(ComplexSample sym, float noise_var,
                   std::vector<float>& llrs) const;

    /** Batch soft-demap */
    void demapSoft(const ComplexBuf& symbols, float noise_var,
                   std::vector<float>& llrs) const;

    /** Batch soft-demap with PER-SUBCARRIER noise variance. After ZF
     *  equalization each bin's effective noise is sigma^2/|H(k)|^2, so faded
     *  subcarriers must get a larger noise (smaller-magnitude LLRs). Pass one
     *  noise value per symbol; the LLR clamp is then applied at the correct
     *  per-bin scale.
     *
     *  Contract (enforced): noise_var.size() == symbols.size(), or exactly 1
     *  entry which is broadcast to every symbol. Any other size throws
     *  std::invalid_argument - a short vector used to be padded with a
     *  fabricated variance, which demapped the trailing symbols as maximally
     *  confident and steered the decoder to a wrong codeword in silence. */
    void demapSoft(const ComplexBuf& symbols,
                   const std::vector<float>& noise_var,
                   std::vector<float>& llrs) const;

    /** Piecewise-linear soft-demap: O(bps) per symbol instead of O(M*bps).
     *  Exploits Gray-coded rectangular QAM structure.
     *  For BPSK/QPSK: identical to demapSoft (already O(1)).
     *  For M-QAM (M>=16): uses precomputed breakpoints. */
    void demapSoftPWL(ComplexSample sym, float noise_var,
                      std::vector<float>& llrs) const;

    /** Batch piecewise-linear soft-demap */
    void demapSoftPWL(const ComplexBuf& symbols, float noise_var,
                      std::vector<float>& llrs) const;

    /** Batch PWL soft-demap with PER-SUBCARRIER noise variance. Same
     *  enforced contract as the demapSoft per-bin overload:
     *  noise_var.size() == symbols.size() or exactly 1 (broadcast);
     *  anything else throws std::invalid_argument. */
    void demapSoftPWL(const ComplexBuf& symbols,
                      const std::vector<float>& noise_var,
                      std::vector<float>& llrs) const;

    Modulation  modulation()     const { return mod_; }
    Labeling    labeling()       const { return labeling_; }
    size_t      bitsPerSymbol()  const { return bps_; }
    float       normalization()  const { return norm_; }
    const ComplexBuf& constellation() const { return const_; }

private:
    void initBPSK();
    void initQPSK();
    void initSquareQAM(size_t order);
    void initPWLTables();

    /** Fill pack_i_ / pack_q_ from const_ (called once, from the ctor). */
    void packConstellation();

    // Per-dimension labeling permutation for square QAM. label2level_[g] gives
    // the I/Q LEVEL index (0 = most positive coordinate) carried by the
    // bits_dim-bit label g; level2label_ is its inverse. For Gray these are the
    // standard Gray decode/encode; for AntiGray they are a fixed anti-Gray
    // permutation. Everything else (geometry, LLR math, PWL tables) reads the
    // labeling exclusively through these tables, so the rest of the code is
    // labeling-agnostic.
    void buildDimLabeling(size_t bits_dim);

    Modulation mod_;
    Labeling   labeling_;
    size_t     bps_;   // bits per symbol
    float      norm_;  // normalization factor (spacing = 2*norm_)
    ComplexBuf const_; // constellation points indexed by bit pattern
    std::vector<size_t> label2level_; // size grid: label g -> level k
    std::vector<size_t> level2label_; // size grid: level k -> label g

    // Precomputed bit patterns for exact LLR calculation
    std::vector<std::vector<uint8_t>> bit_patterns_;

    /** The soft bits of one square QAM cell, 1 / noise given. Writes up to 8
     *  places from each axis's first bit: what lies behind the bits of a cell
     *  is written over, and the last one needs that room. */
    void demapCell(ComplexSample sym, float inv_nv, float* out) const;

    // Piecewise-linear LLR data of an axis of square QAM, the same for both.
    // The coordinate's breakpoints are where the nearest level changes, for
    // every bit alike: segment s begins at seg_start_[s], and bit b has there
    // the LLR seg_llr_[8 s + b] and the slope seg_slope_[8 s + b], both to be
    // multiplied by 1/noise.
    std::vector<float> seg_start_, seg_llr_, seg_slope_;
    float  seg_per_unit_ = 0.f;   ///< segments per unit of the coordinate, on average
    size_t grid_size_ = 0; // sqrt(M) for square QAM, 0 for BPSK/QPSK

    // Constellation packed as separate I/Q arrays for the SIMD exact
    // demapper, padded by one 8-wide lane so the tail load stays in bounds.
    // These are per-instance on purpose: the previous thread_local cache was
    // validated against the `this` pointer, and a mapper constructed at a
    // recycled address was handed the previous mapper's constellation.
    std::vector<float> pack_i_;
    std::vector<float> pack_q_;
};

} // namespace gw
