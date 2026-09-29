/**
 * @file hierarchical_mod.hpp
 * @brief Hierarchical (layered) modulation for multi-priority streaming
 *
 * Implements DVB-T style hierarchical modulation where a single QAM
 * constellation encodes two separate bit streams:
 *
 *   - HP (High Priority): robust base layer (e.g., mono audio)
 *   - LP (Low Priority):  enhancement layer (e.g., stereo difference)
 *
 * The constellation is parameterized by α (alpha), which scales the HP
 * cluster spacing relative to the LP grid. α is NOT itself the HP/LP
 * minimum-distance ratio. With the per-axis construction used here
 * (axis = α × PAM(hp) × M_lp + PAM(lp), see hierarchical_mod.cpp), the
 * realised ratio on an axis carrying M_lp = 2^(LP bits on that axis) LP
 * levels is
 *
 *   d_HP / d_LP = (α − 1) × M_lp + 1
 *
 * and the constellation's overall ratio is the smallest such value over the
 * axes that carry HP bits (hierRealizedAlpha() below computes it). Examples:
 * HP=QPSK/LP=QPSK at α=2 gives 3.0; HP=QPSK/LP=16-QAM at α=2 gives 5.0.
 * α=1 always gives 1.0, i.e. a uniform constellation. Because of this,
 * α here is not interchangeable with the ETSI EN 300 744 α parameter:
 * use hierRealizedAlpha() whenever a true distance ratio is wanted.
 *
 * Supported modes:
 *   - QPSK/QAM16:  HP = 2 bits (QPSK quadrant), LP = 2 bits (position within)
 *   - QPSK/QAM64:  HP = 2 bits, LP = 4 bits
 *   - QAM16/QAM64: HP = 4 bits, LP = 2 bits
 *
 * The HP stream is decodable at lower SNR (even if LP is corrupted).
 * The LP stream requires higher SNR but carries additional capacity.
 *
 * For M/S stereo: HP carries Mid (mono-compatible), LP carries Side.
 *
 * Reference: ETSI EN 300 744 (DVB-T), Section 4.3.5
 */
#pragma once

#include "types.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>
#include <string>
#include <utility>

namespace gw {

// =========================================================================
// Configuration
// =========================================================================

/** Hierarchical modulation mode */
enum class HierarchicalMode : uint8_t {
    None         = 0,    ///< Uniform (standard) modulation — no hierarchy
    QPSK_QAM16   = 1,    ///< HP: 2 bits (QPSK), LP: 2 bits → 16-QAM
    QPSK_QAM64   = 2,    ///< HP: 2 bits, LP: 4 bits → 64-QAM
    QAM16_QAM64  = 3,    ///< HP: 4 bits, LP: 2 bits → 64-QAM
    // QAM-256 base (8 bps total)
    QPSK_QAM256  = 4,    ///< HP: 2, LP: 6 → 256-QAM
    QAM16_QAM256 = 5,    ///< HP: 4, LP: 4 → 256-QAM (symmetric)
    QAM64_QAM256 = 6,    ///< HP: 6, LP: 2 → 256-QAM
    // QAM-1024 base (10 bps total)
    QPSK_QAM1024  = 7,   ///< HP: 2, LP: 8 → 1024-QAM
    QAM16_QAM1024 = 8,   ///< HP: 4, LP: 6 → 1024-QAM
    QAM64_QAM1024 = 9,   ///< HP: 6, LP: 4 → 1024-QAM
    QAM256_QAM1024 = 10, ///< HP: 8, LP: 2 → 1024-QAM
    // QAM-4096 base (12 bps total)
    QPSK_QAM4096   = 11, ///< HP: 2, LP: 10 → 4096-QAM
    QAM16_QAM4096  = 12, ///< HP: 4, LP: 8  → 4096-QAM
    QAM64_QAM4096  = 13, ///< HP: 6, LP: 6  → 4096-QAM (symmetric)
    QAM256_QAM4096 = 14, ///< HP: 8, LP: 4  → 4096-QAM
    QAM1024_QAM4096 = 15, ///< HP: 10, LP: 2 → 4096-QAM

    Custom      = 255,   ///< User-defined HP/LP split for any constellation
};

/** Resolve a preset mode into the equivalent uniform modulation of each
 *  hierarchical layer. Used by `hierarchicalModeName()` and the GUI to
 *  render unambiguous layer names ("HP=QPSK, LP=16-QAM") rather than
 *  the DVB-T "HP / total constellation" shorthand that users routinely
 *  mis-read. */
inline const char* hierLayerName(uint8_t bps) {
    switch (bps) {
        case 1:  return "BPSK";
        case 2:  return "QPSK";
        case 4:  return "16-QAM";
        case 6:  return "64-QAM";
        case 8:  return "256-QAM";
        case 10: return "1024-QAM";
        case 12: return "4096-QAM";
        default: return "—";
    }
}

inline const char* hierarchicalModeName(HierarchicalMode m) {
    // Names are now in "HP=X, LP=Y" form (the natural reading) instead
    // of the DVB-T "X-in-Y" shorthand. The constellation in the air is
    // X+Y bits per symbol; the user picks based on what HP and LP each
    // carry, not what the total looks like.
    switch (m) {
        case HierarchicalMode::None:            return "None (Uniform)";
        case HierarchicalMode::QPSK_QAM16:      return "HP=QPSK, LP=QPSK   (2+2 = 16-QAM)";
        case HierarchicalMode::QPSK_QAM64:      return "HP=QPSK, LP=16-QAM   (2+4 = 64-QAM)";
        case HierarchicalMode::QAM16_QAM64:     return "HP=16-QAM, LP=QPSK   (4+2 = 64-QAM)";
        case HierarchicalMode::QPSK_QAM256:     return "HP=QPSK, LP=64-QAM   (2+6 = 256-QAM)";
        case HierarchicalMode::QAM16_QAM256:    return "HP=16-QAM, LP=16-QAM   (4+4 = 256-QAM)";
        case HierarchicalMode::QAM64_QAM256:    return "HP=64-QAM, LP=QPSK   (6+2 = 256-QAM)";
        case HierarchicalMode::QPSK_QAM1024:    return "HP=QPSK, LP=256-QAM   (2+8 = 1024-QAM)";
        case HierarchicalMode::QAM16_QAM1024:   return "HP=16-QAM, LP=64-QAM   (4+6 = 1024-QAM)";
        case HierarchicalMode::QAM64_QAM1024:   return "HP=64-QAM, LP=16-QAM   (6+4 = 1024-QAM)";
        case HierarchicalMode::QAM256_QAM1024:  return "HP=256-QAM, LP=QPSK   (8+2 = 1024-QAM)";
        case HierarchicalMode::QPSK_QAM4096:    return "HP=QPSK, LP=1024-QAM   (2+10 = 4096-QAM)";
        case HierarchicalMode::QAM16_QAM4096:   return "HP=16-QAM, LP=256-QAM   (4+8 = 4096-QAM)";
        case HierarchicalMode::QAM64_QAM4096:   return "HP=64-QAM, LP=64-QAM   (6+6 = 4096-QAM)";
        case HierarchicalMode::QAM256_QAM4096:  return "HP=256-QAM, LP=16-QAM   (8+4 = 4096-QAM)";
        case HierarchicalMode::QAM1024_QAM4096: return "HP=1024-QAM, LP=QPSK   (10+2 = 4096-QAM)";
        case HierarchicalMode::Custom:          return "Custom";
        default: return "Unknown";
    }
}

/** Get HP bits per symbol for a hierarchical mode */
inline uint8_t hierHP_BPS(HierarchicalMode m, uint8_t custom_hp = 0) {
    switch (m) {
        case HierarchicalMode::QPSK_QAM16:      return 2;
        case HierarchicalMode::QPSK_QAM64:      return 2;
        case HierarchicalMode::QAM16_QAM64:     return 4;
        case HierarchicalMode::QPSK_QAM256:     return 2;
        case HierarchicalMode::QAM16_QAM256:    return 4;
        case HierarchicalMode::QAM64_QAM256:    return 6;
        case HierarchicalMode::QPSK_QAM1024:    return 2;
        case HierarchicalMode::QAM16_QAM1024:   return 4;
        case HierarchicalMode::QAM64_QAM1024:   return 6;
        case HierarchicalMode::QAM256_QAM1024:  return 8;
        case HierarchicalMode::QPSK_QAM4096:    return 2;
        case HierarchicalMode::QAM16_QAM4096:   return 4;
        case HierarchicalMode::QAM64_QAM4096:   return 6;
        case HierarchicalMode::QAM256_QAM4096:  return 8;
        case HierarchicalMode::QAM1024_QAM4096: return 10;
        case HierarchicalMode::Custom:          return custom_hp;
        default: return 0;
    }
}

/** Get LP bits per symbol for a hierarchical mode */
inline uint8_t hierLP_BPS(HierarchicalMode m, uint8_t custom_lp = 0) {
    switch (m) {
        case HierarchicalMode::QPSK_QAM16:      return 2;
        case HierarchicalMode::QPSK_QAM64:      return 4;
        case HierarchicalMode::QAM16_QAM64:     return 2;
        case HierarchicalMode::QPSK_QAM256:     return 6;
        case HierarchicalMode::QAM16_QAM256:    return 4;
        case HierarchicalMode::QAM64_QAM256:    return 2;
        case HierarchicalMode::QPSK_QAM1024:    return 8;
        case HierarchicalMode::QAM16_QAM1024:   return 6;
        case HierarchicalMode::QAM64_QAM1024:   return 4;
        case HierarchicalMode::QAM256_QAM1024:  return 2;
        case HierarchicalMode::QPSK_QAM4096:    return 10;
        case HierarchicalMode::QAM16_QAM4096:   return 8;
        case HierarchicalMode::QAM64_QAM4096:   return 6;
        case HierarchicalMode::QAM256_QAM4096:  return 4;
        case HierarchicalMode::QAM1024_QAM4096: return 2;
        case HierarchicalMode::Custom:          return custom_lp;
        default: return 0;
    }
}

/** Total bits per symbol in hierarchical mode. Returns uint16_t: a Custom
 *  split arriving from a config file can hold two 8-bit values whose sum
 *  overflows a uint8_t, and an implicit wrap to 0 there used to make an
 *  unbuildable constellation look like a legal one. */
inline uint16_t hierTotalBPS(HierarchicalMode m, uint8_t custom_hp = 0, uint8_t custom_lp = 0) {
    return static_cast<uint16_t>(static_cast<uint16_t>(hierHP_BPS(m, custom_hp)) +
                                 static_cast<uint16_t>(hierLP_BPS(m, custom_lp)));
}

struct HierarchicalConfig {
    HierarchicalMode mode    = HierarchicalMode::None;
    ///< HP cluster-spacing scale, NOT the HP/LP distance ratio itself.
    ///< 1 = uniform constellation; larger = more HP protection at the LP
    ///< layer's expense. The realised ratio is (α−1)×M_lp+1 — call
    ///< hierRealizedAlpha(hp_bits, lp_bits, alpha) for the true figure.
    float            alpha   = 2.0f;
    bool             enabled = false;

    // Custom mode: user-defined HP/LP bit split
    uint8_t          hp_bits = 0;     ///< HP bits per symbol (1..total-1)
    uint8_t          lp_bits = 0;     ///< LP bits per symbol (1..total-1)

    /** Effective HP bits (resolves legacy presets or custom) */
    uint8_t effectiveHP() const { return hierHP_BPS(mode, hp_bits); }
    /** Effective LP bits (resolves legacy presets or custom) */
    uint8_t effectiveLP() const { return hierLP_BPS(mode, lp_bits); }
    /** Total bits per symbol (16-bit: see hierTotalBPS) */
    uint16_t effectiveTotal() const {
        return static_cast<uint16_t>(static_cast<uint16_t>(effectiveHP()) +
                                     static_cast<uint16_t>(effectiveLP()));
    }
};

// =========================================================================
// Validation helpers
// =========================================================================

/** Widest constellation the hierarchical mapper builds: 4096-QAM, 12 bits
 *  per symbol. The mapper's table is 2^hp x 2^lp complex points, so this is
 *  also the hard bound that keeps that table at 4096 points (64 kB) instead
 *  of an allocation sized by whatever a config file happened to contain. */
constexpr uint8_t kMaxHierTotalBits = 12;

/** Largest alpha the mapper accepts. Beyond this the LP grid collapses into
 *  the quantisation noise of the HP clusters and the LP layer is useless. */
constexpr float kMaxHierAlpha = 16.0f;

/** Check a hierarchical split on its own terms, with no reference modulation.
 *  This is the check to run on a config that arrived from JSON, a preset
 *  file, or any other untrusted source before it reaches HierarchicalMapper:
 *  both layers need at least one bit, and the total must fit a constellation
 *  the mapper can actually build.
 *
 *  Requirements: hp >= 1, lp >= 1, 2 <= hp + lp <= kMaxHierTotalBits. */
inline bool isValidHierSplit(uint8_t hp, uint8_t lp) {
    if (hp < 1 || lp < 1) return false;
    const unsigned total = static_cast<unsigned>(hp) + static_cast<unsigned>(lp);
    return total >= 2u && total <= static_cast<unsigned>(kMaxHierTotalBits);
}

/** Check if a hierarchical split is valid for a given modulation.
 *  Requirements: total_bps >= 2, hp >= 1, lp >= 1, hp+lp = total_bps. */
inline bool isValidHierSplit(Modulation mod, uint8_t hp, uint8_t lp) {
    uint8_t total = bitsPerSymbol(mod);
    if (total < 2) return false;          // BPSK can't do hierarchy
    if (!isValidHierSplit(hp, lp)) return false;
    if (static_cast<unsigned>(hp) + static_cast<unsigned>(lp) != total)
        return false;                      // Must use all constellation bits
    return true;
}

/** Validate a whole HierarchicalConfig the way HierarchicalMapper does.
 *  A disabled config is trivially valid (the mapper stays inert). An enabled
 *  one must resolve to a split isValidHierSplit() accepts and to a finite
 *  alpha >= 1. Call this before handing a config to the engine so a bad
 *  file is refused with a message instead of producing a dead DSP chain. */
inline bool isValidHierConfig(const HierarchicalConfig& cfg) {
    if (!cfg.enabled) return true;
    if (!(cfg.alpha >= 1.0f) || cfg.alpha > kMaxHierAlpha) return false;
    return isValidHierSplit(cfg.effectiveHP(), cfg.effectiveLP());
}

/** Human-readable reason a config is rejected, or nullptr when it is fine.
 *  Intended for the config loader and the GUI so the user sees why a loaded
 *  file dropped back to uniform modulation. */
inline const char* hierConfigError(const HierarchicalConfig& cfg) {
    if (!cfg.enabled) return nullptr;
    if (!(cfg.alpha >= 1.0f))       return "alpha must be >= 1";
    if (cfg.alpha > kMaxHierAlpha)  return "alpha exceeds the supported maximum";
    const uint8_t hp = cfg.effectiveHP();
    const uint8_t lp = cfg.effectiveLP();
    if (hp < 1 || lp < 1)           return "both HP and LP need at least 1 bit";
    if (static_cast<unsigned>(hp) + static_cast<unsigned>(lp) >
        static_cast<unsigned>(kMaxHierTotalBits))
        return "HP+LP exceeds 12 bits per symbol (4096-QAM)";
    return nullptr;
}

/** Force a config into a state the mapper will accept: an invalid enabled
 *  config is disabled (falling back to uniform modulation) and the offending
 *  split is zeroed. Returns true when the config was already valid. */
inline bool sanitizeHierConfig(HierarchicalConfig& cfg) {
    if (isValidHierConfig(cfg)) {
        if (cfg.enabled && cfg.alpha < 1.0f) cfg.alpha = 1.0f;
        return true;
    }
    cfg.enabled = false;
    cfg.mode    = HierarchicalMode::None;
    cfg.hp_bits = 0;
    cfg.lp_bits = 0;
    if (!(cfg.alpha >= 1.0f) || cfg.alpha > kMaxHierAlpha) cfg.alpha = 1.0f;
    return false;
}

// -------------------------------------------------------------------------
// Axis split and the realised HP/LP distance ratio
// -------------------------------------------------------------------------

/** How a hp/lp split is distributed over the I and Q axes. This is the same
 *  arithmetic HierarchicalMapper::buildConstellation() performs, exposed so
 *  the GUI and the link-budget panel can predict the geometry without
 *  building the table. */
struct HierAxisSplit {
    uint8_t hp_i = 0;  ///< HP bits on the I axis
    uint8_t hp_q = 0;  ///< HP bits on the Q axis
    uint8_t lp_i = 0;  ///< LP bits on the I axis
    uint8_t lp_q = 0;  ///< LP bits on the Q axis
};

inline HierAxisSplit hierAxisSplit(uint8_t hp_bits, uint8_t lp_bits) {
    HierAxisSplit s;
    const int total  = static_cast<int>(hp_bits) + static_cast<int>(lp_bits);
    const int i_bits = (total + 1) / 2;   // ceil
    const int q_bits = total / 2;         // floor
    int hp_i = std::min((static_cast<int>(hp_bits) + 1) / 2, i_bits);
    int hp_q = static_cast<int>(hp_bits) - hp_i;
    if (hp_q > q_bits) { hp_i += hp_q - q_bits; hp_q = q_bits; }
    s.hp_i = static_cast<uint8_t>(hp_i);
    s.hp_q = static_cast<uint8_t>(hp_q);
    s.lp_i = static_cast<uint8_t>(i_bits - hp_i);
    s.lp_q = static_cast<uint8_t>(q_bits - hp_q);
    return s;
}

/** The ACTUAL HP/LP minimum-distance ratio the constellation realises for a
 *  configured alpha, i.e. the number the DVB-T literature calls alpha.
 *
 *  On an axis the construction is  α × PAM(hp) × M_lp + PAM(lp)  with PAM
 *  levels spaced by 2, so the LP spacing is 2 while the gap between adjacent
 *  HP clusters is 2×(α×M_lp − (M_lp − 1)). The ratio on that axis is
 *  therefore (α−1)×M_lp + 1, and the constellation's ratio is the minimum
 *  over the axes that carry HP bits. Returns 1.0 for a split the mapper
 *  would refuse. */
inline float hierRealizedAlpha(uint8_t hp_bits, uint8_t lp_bits, float alpha) {
    if (!isValidHierSplit(hp_bits, lp_bits)) return 1.0f;
    if (!(alpha >= 1.0f)) return 1.0f;
    const HierAxisSplit s = hierAxisSplit(hp_bits, lp_bits);
    float ratio = 0.0f;
    bool  have  = false;
    if (s.hp_i > 0) {
        const float m_lp = static_cast<float>(1u << s.lp_i);
        ratio = (alpha - 1.0f) * m_lp + 1.0f;
        have  = true;
    }
    if (s.hp_q > 0) {
        const float m_lp = static_cast<float>(1u << s.lp_q);
        const float r    = (alpha - 1.0f) * m_lp + 1.0f;
        if (!have || r < ratio) { ratio = r; have = true; }
    }
    return have ? ratio : 1.0f;
}

/** Realised HP/LP distance ratio for a whole config. */
inline float hierRealizedAlpha(const HierarchicalConfig& cfg) {
    return hierRealizedAlpha(cfg.effectiveHP(), cfg.effectiveLP(), cfg.alpha);
}

// -------------------------------------------------------------------------
// TX/RX bit- and symbol-count contract (both ends MUST use these)
// -------------------------------------------------------------------------
//
//   hpBits    = cfg.effectiveHP()          HP bits carried per symbol
//   lpBits    = cfg.effectiveLP()          LP bits carried per symbol
//   totalBits = hpBits + lpBits            constellation bits per symbol,
//                                          always 2..kMaxHierTotalBits
//
// Single-codeword bit-split mode (one LDPC codeword split across the two
// layers, used whenever the split is asymmetric):
//
//   symbols = hierSymbolsPerCodeword(codeword_bits, totalBits)
//   hp_span = symbols * hpBits   -> codeword bits [0, hp_span)
//   lp_span = symbols * lpBits   -> codeword bits [hp_span, hp_span+lp_span)
//
// The LP partition starts at the exact BIT offset hp_span, never at a
// byte-aligned offset: rounding it up to a byte skips (8 - hp_span%8) bits
// and corrupts the whole LP layer whenever hp_span is not a multiple of 8.
// RX reconstructs the codeword by concatenating hp_span HP LLRs followed by
// lp_span LP LLRs and zero-filling the trailing
// codeword_bits - hp_span - lp_span bits the TX left unmapped.
//
// Parallel two-codeword (M/S) mode, Mid on HP and Side on LP:
//
//   symbols = hierSymbolsForLayers(mid_bits, side_bits, hpBits, lpBits)
//   the mapper then consumes symbols*hpBits Mid bits and symbols*lpBits
//   Side bits, both starting at bit 0 of their own codeword.

/** Symbols one codeword of `codeword_bits` bits fills in bit-split mode. */
inline size_t hierSymbolsPerCodeword(size_t codeword_bits, uint16_t total_bits) {
    return (total_bits == 0) ? 0 : codeword_bits / total_bits;
}

/** Symbols two parallel layer streams can fill; the shorter one limits. */
inline size_t hierSymbolsForLayers(size_t hp_bits_available,
                                   size_t lp_bits_available,
                                   uint8_t hp_bits, uint8_t lp_bits) {
    if (hp_bits == 0 || lp_bits == 0) return 0;
    return std::min(hp_bits_available / hp_bits,
                    lp_bits_available / lp_bits);
}

/** Return all valid HP/LP splits for a modulation.
 *  Each pair is {hp_bits, lp_bits}. */
inline std::vector<std::pair<uint8_t, uint8_t>> validHierSplits(Modulation mod) {
    std::vector<std::pair<uint8_t, uint8_t>> splits;
    uint8_t total = bitsPerSymbol(mod);
    if (total < 2) return splits;
    for (uint8_t hp = 1; hp < total; ++hp) {
        splits.push_back({hp, static_cast<uint8_t>(total - hp)});
    }
    return splits;
}

/** Create a custom hierarchical config for any modulation + split */
inline HierarchicalConfig makeHierConfig(Modulation mod, uint8_t hp, float alpha = 2.0f) {
    HierarchicalConfig cfg;
    uint8_t total = bitsPerSymbol(mod);
    if (hp < 1 || hp >= total || total < 2) return cfg; // Invalid
    if (!isValidHierSplit(hp, static_cast<uint8_t>(total - hp))) return cfg;
    cfg.mode = HierarchicalMode::Custom;
    cfg.alpha = (alpha >= 1.0f)
        ? std::min(alpha, kMaxHierAlpha)
        : 1.0f;
    cfg.enabled = true;
    cfg.hp_bits = hp;
    cfg.lp_bits = static_cast<uint8_t>(total - hp);
    return cfg;
}

// =========================================================================
// HierarchicalMapper
// =========================================================================

class HierarchicalMapper {
public:
    /**
     * @param cfg  Hierarchical modulation configuration
     */
    explicit HierarchicalMapper(const HierarchicalConfig& cfg = HierarchicalConfig());
    ~HierarchicalMapper();

    /**
     * Map HP and LP bit streams to hierarchical constellation symbols.
     *
     * @param hp_bits      High-priority bit stream
     * @param hp_num_bits  Number of HP bits
     * @param lp_bits      Low-priority bit stream
     * @param lp_num_bits  Number of LP bits
     * @param out          Output constellation symbols
     *
     * The number of output symbols = min(hp_num_bits/hp_bps, lp_num_bits/lp_bps).
     * If streams are different lengths, the shorter one limits output.
     */
    void map(const uint8_t* hp_bits, size_t hp_num_bits,
             const uint8_t* lp_bits, size_t lp_num_bits,
             ComplexBuf& out) const;

    /**
     * Demap received symbols to HP bits (robust — ignores LP).
     * Only needs the quadrant information, so works at lower SNR.
     *
     * @param symbols   Received equalized symbols
     * @param hp_bits   Output HP hard-decision bits
     */
    void demapHP(const ComplexBuf& symbols, std::vector<uint8_t>& hp_bits) const;

    /**
     * Demap received symbols to LP bits (requires higher SNR).
     * Needs the full symbol position within each quadrant.
     *
     * @param symbols   Received equalized symbols
     * @param lp_bits   Output LP hard-decision bits
     */
    void demapLP(const ComplexBuf& symbols, std::vector<uint8_t>& lp_bits) const;

    /**
     * Soft demap HP stream — LLR output for FEC.
     *
     * @param symbols        Received equalized symbols
     * @param noise_variance Noise variance estimate (σ²)
     * @param llrs           Output LLRs (size = symbols.size() * hp_bps)
     */
    void demapSoftHP(const ComplexBuf& symbols, float noise_variance,
                     std::vector<float>& llrs) const;

    /**
     * Soft demap LP stream — LLR output for FEC.
     *
     * @param symbols        Received equalized symbols
     * @param noise_variance Noise variance estimate (σ²)
     * @param llrs           Output LLRs (size = symbols.size() * lp_bps)
     */
    void demapSoftLP(const ComplexBuf& symbols, float noise_variance,
                     std::vector<float>& llrs) const;

    /** Get the total bits per symbol */
    uint16_t totalBPS() const { return cfg_.effectiveTotal(); }
    uint8_t  hpBPS()    const { return cfg_.effectiveHP(); }
    uint8_t  lpBPS()    const { return cfg_.effectiveLP(); }

    /** The configuration actually in force. If the caller's config carried an
     *  out-of-range split or alpha, this is the sanitized version and
     *  isEnabled() is false. */
    const HierarchicalConfig& config() const { return cfg_; }

    /** True only when a constellation was actually built. A split the mapper
     *  cannot build (an out-of-range hp/lp pair from a config file, say)
     *  leaves the mapper inert rather than advertising a table that isn't
     *  there: every map/demap entry point returns immediately, and the caller
     *  falls back to uniform modulation. */
    bool isEnabled() const { return cfg_.enabled && !constellation_.empty(); }

    /** The realised HP/LP minimum-distance ratio (see hierRealizedAlpha).
     *  This, not config().alpha, is the number to quote in a link budget. */
    float realizedAlpha() const { return hierRealizedAlpha(cfg_); }

    /** Symbols one bit-split codeword of `codeword_bits` bits produces. */
    size_t symbolsPerCodeword(size_t codeword_bits) const {
        return hierSymbolsPerCodeword(codeword_bits, totalBPS());
    }

    /** Symbols the parallel (M/S) mode produces from two layer streams. */
    size_t symbolsForLayers(size_t hp_bits_available,
                            size_t lp_bits_available) const {
        return hierSymbolsForLayers(hp_bits_available, lp_bits_available,
                                    hpBPS(), lpBPS());
    }

private:
    /** Build the constellation using generic PAM-based construction */
    void buildConstellation();

    /** Generic PAM level: Gray-coded, unit spacing */
    static float pamLevel(uint8_t index, uint8_t num_bits);

    /** Gray decode (binary reflected Gray → natural binary) */
    static uint8_t grayDecode(uint8_t gray);

    HierarchicalConfig cfg_;

    // I/Q axis bit allocation (derived from hp/lp split)
    uint8_t hp_i_ = 0;  ///< HP bits on I-axis
    uint8_t hp_q_ = 0;  ///< HP bits on Q-axis
    uint8_t lp_i_ = 0;  ///< LP bits on I-axis
    uint8_t lp_q_ = 0;  ///< LP bits on Q-axis

    // Precomputed constellation points: constellation_[hp_val][lp_val]
    std::vector<std::vector<ComplexSample>> constellation_;

    // Normalization factor (for unit average power)
    float norm_factor_ = 1.0f;
};

} // namespace gw
