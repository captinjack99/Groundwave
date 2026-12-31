/**
 * @file symbol_mapper.cpp
 * @brief QAM symbol mapping / demapping
 *
 * All constellations normalized to unit average power.
 * Gray coding applied to I/Q dimensions independently.
 * Soft demapper uses piecewise-linear approximation for M>=16.
 */

#include "symbol_mapper.hpp"
#include "four.hpp"
#include "simd_helpers.hpp"
#include <cmath>
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace gw {

// =========================================================================
// Construction
// =========================================================================

namespace {

// Build a per-dimension ANTI-GRAY label permutation: level k carries the
// bits_dim-bit label returned at index k.
//
// Goal: assign one label to each of the G = 2^bits_dim equispaced levels so
// that Euclidean-adjacent levels (k, k+1) carry labels of LARGE Hamming
// distance. This is the per-dimension half of an anti-Gray square-QAM
// labeling; because square QAM is separable, doing it independently on I and
// Q yields a 2D map whose nearest neighbors differ in many bits.
//
// Construction (closed form, O(G)). Take the (bits_dim-1)-bit binary
// reflected Gray sequence g_0 .. g_{G/2-1} and emit, for each i:
//
//     level 2i      ->  0 || g_i
//     level 2i + 1  ->  1 || ~g_i          (complement over bits_dim-1 bits)
//
// Successive levels then always flip the MSB plus either every low bit
// (2i -> 2i+1: distance bits_dim) or every low bit except the single one the
// Gray step changed (2i+1 -> 2i+2: distance bits_dim-1). The map is a
// bijection and its total adjacent Hamming distance
//   sum_k popcount(label[k] ^ label[k+1])
// is 1, 5, 18, 53 for bits_dim = 1, 2, 3, 4 - the exact optimum of that
// objective, verified against an exhaustive permutation search. For
// bits_dim = 1..3 it reproduces the optimal sequence itself; at bits_dim = 4
// it is a different sequence of the same optimal cost.
//
// This replaces an exhaustive branch-and-bound over all (G-1)! orderings
// whose only bound assumed every remaining adjacency scored the maximum
// bits_dim and therefore almost never pruned: bits_dim = 4 took 0.2 s and
// 17.3M nodes, bits_dim = 5 (QAM-1024) was still far from optimal after
// 2e10 nodes, and bits_dim = 6 (QAM-4096) never terminated at all, so the
// constructor hung indefinitely on those two modulations.
std::vector<size_t> antiGrayLevels(size_t bits_dim) {
    const size_t G = static_cast<size_t>(1) << bits_dim;
    std::vector<size_t> label(G, 0);
    if (bits_dim == 0) return label;

    const size_t half = G >> 1;      // 2^(bits_dim-1)
    const size_t mask = half - 1;    // the low bits_dim-1 bits
    for (size_t i = 0; i < half; ++i) {
        const size_t g = i ^ (i >> 1);              // Gray code of i
        label[2 * i]     = g;                       // MSB 0, Gray low bits
        label[2 * i + 1] = half | ((~g) & mask);    // MSB 1, low bits inverted
    }
    return label;
}

// Resolve the per-symbol noise variance for symbol s under the vector
// overloads' contract: exactly one entry per symbol, or a single entry
// broadcast to every symbol.
inline float noiseVarAt(const std::vector<float>& noise_var, size_t s) {
    return (noise_var.size() == 1) ? noise_var[0] : noise_var[s];
}

// Enforce that contract. A short vector used to be padded with a fabricated
// 1e-3 (about 30 dB SNR for a unit-power constellation), which silently
// demapped every trailing symbol as maximally confident - worse than an
// erasure, because it pulls the decoder toward a wrong codeword with no
// exception, log or statistic. Fail loud instead.
void requireNoiseVarSize(const std::vector<float>& noise_var, size_t n_sym,
                         const char* fn) {
    if (noise_var.size() == n_sym || noise_var.size() == 1) return;
    throw std::invalid_argument(
        std::string("SymbolMapper::") + fn + ": noise_var.size()=" +
        std::to_string(noise_var.size()) + " must equal symbols.size()=" +
        std::to_string(n_sym) + " or 1 (broadcast)");
}

} // anonymous namespace

void SymbolMapper::buildDimLabeling(size_t bits_dim) {
    // The per-dimension grid is 2^bits_dim; the widest square QAM this mapper
    // supports (4096) needs bits_dim = 6. Bound the shift explicitly so a
    // future caller cannot reach undefined behavior through it.
    if (bits_dim == 0 || bits_dim > 8) {
        throw std::invalid_argument(
            "SymbolMapper: per-dimension bit count out of range (1..8)");
    }
    const size_t G = static_cast<size_t>(1) << bits_dim;
    label2level_.assign(G, 0);
    level2label_.assign(G, 0);

    if (labeling_ == Labeling::Gray) {
        // Standard binary-reflected Gray: level k carries label gray(k).
        auto natToGray = [](size_t n) -> size_t { return n ^ (n >> 1); };
        for (size_t k = 0; k < G; ++k) {
            size_t g = natToGray(k);
            level2label_[k] = g;
            label2level_[g] = k;
        }
    } else {
        // AntiGray: level k carries the label from the closed-form
        // construction above.
        std::vector<size_t> lvl2lab = antiGrayLevels(bits_dim);
        for (size_t k = 0; k < G; ++k) {
            size_t g = lvl2lab[k];
            level2label_[k] = g;
            label2level_[g] = k;
        }
    }
}

SymbolMapper::SymbolMapper(Modulation mod, Labeling labeling)
    : mod_(mod), labeling_(labeling) {
    switch (mod) {
        case Modulation::BPSK:    initBPSK(); break;
        case Modulation::QPSK:    initQPSK(); break;
        case Modulation::QAM16:   initSquareQAM(16);   break;
        case Modulation::QAM64:   initSquareQAM(64);   break;
        case Modulation::QAM256:  initSquareQAM(256);  break;
        case Modulation::QAM1024: initSquareQAM(1024); break;
        case Modulation::QAM4096: initSquareQAM(4096); break;
        default: throw std::invalid_argument("Unsupported modulation");
    }
    bps_ = gw::bitsPerSymbol(mod);

    // Precompute bit patterns
    size_t M = const_.size();
    bit_patterns_.resize(M);
    for (size_t i = 0; i < M; ++i) {
        bit_patterns_[i].resize(bps_);
        for (size_t b = 0; b < bps_; ++b) {
            bit_patterns_[i][b] = static_cast<uint8_t>(
                (i >> (bps_ - 1 - b)) & 1);
        }
    }

    // Build piecewise-linear LLR tables for square QAM
    initPWLTables();

    // Pack the constellation for the SIMD exact demapper (per instance).
    packConstellation();
}

// =========================================================================
// Constellation Init
// =========================================================================

void SymbolMapper::initBPSK() {
    const_.resize(2);
    const_[0] = ComplexSample( 1.0f, 0.0f); // bit 0
    const_[1] = ComplexSample(-1.0f, 0.0f); // bit 1
    norm_ = 1.0f;
}

void SymbolMapper::initQPSK() {
    const_.resize(4);
    float s = 1.0f / std::sqrt(2.0f);
    // Bit 0 → I dimension: 0=+s, 1=-s
    // Bit 1 → Q dimension: 0=+s, 1=-s
    // Matches soft demapper: LLR[0] = sc*Re, LLR[1] = sc*Im
    const_[0] = ComplexSample( s,  s); // 00
    const_[1] = ComplexSample( s, -s); // 01
    const_[2] = ComplexSample(-s,  s); // 10
    const_[3] = ComplexSample(-s, -s); // 11
    norm_ = s;
}

void SymbolMapper::initSquareQAM(size_t order) {
    size_t grid = static_cast<size_t>(std::round(std::sqrt(static_cast<double>(order))));
    if (grid * grid != order) {
        throw std::invalid_argument("QAM order must be perfect square");
    }

    size_t bits_dim = 0;
    { size_t g = grid; while (g > 1) { g >>= 1; bits_dim++; } }

    // Normalization: E[|s|^2] = 1
    // For MxM QAM with levels -(M-1), -(M-3), ..., (M-3), (M-1):
    //   E[|s|^2] = (2/3)(M^2 - 1)
    float m = static_cast<float>(grid);
    float avg_power = (2.0f / 3.0f) * (m * m - 1.0f);
    norm_ = 1.0f / std::sqrt(avg_power);

    // Build the per-dimension label<->level permutation (Gray or AntiGray).
    // label2level_[g] = level carried by the bits_dim-bit label g.
    buildDimLabeling(bits_dim);

    // Build the constellation.
    // Symbol index bits: [I-bits(high) | Q-bits(low)]
    // For each dimension: the label's level index gives the coordinate.
    // Level 0 = most positive coordinate, matching soft demapper convention
    // where (Gray) MSB=0 → positive coordinate → positive LLR.
    //
    // Coordinate = ((grid-1) - 2*level) * norm_
    //   level 0 → +(grid-1), level 1 → +(grid-3), ..., level grid-1 → -(grid-1)
    const_.resize(order);
    for (size_t idx = 0; idx < order; ++idx) {
        size_t i_lab = idx >> bits_dim;          // high bits → I dimension label
        size_t q_lab = idx & (grid - 1);         // low bits  → Q dimension label

        size_t i_level = label2level_[i_lab];
        size_t q_level = label2level_[q_lab];

        float i_coord = (static_cast<float>(grid - 1) - 2.0f * static_cast<float>(i_level));
        float q_coord = (static_cast<float>(grid - 1) - 2.0f * static_cast<float>(q_level));

        const_[idx] = ComplexSample(i_coord * norm_, q_coord * norm_);
    }
}

void SymbolMapper::packConstellation() {
    const size_t M = const_.size();
    // Separate real and imaginary arrays for simd::distSquared, which handles
    // any length (whole 8-wide lanes, then a scalar tail).
    pack_i_.assign(M, 0.f);
    pack_q_.assign(M, 0.f);
    for (size_t i = 0; i < M; ++i) {
        pack_i_[i] = const_[i].real();
        pack_q_[i] = const_[i].imag();
    }
}

// =========================================================================
// Mapping
// =========================================================================

void SymbolMapper::mapBytes(const uint8_t* bytes, size_t num_bits,
                            ComplexBuf& symbols) const {
    // ceil, not floor: every one of the num_bits bits is transmitted. When
    // num_bits is not a multiple of bits-per-symbol the last symbol carries
    // the remaining bits in its most significant positions and zeros below
    // them. Mapping floor(num_bits / bps) symbols silently dropped the last
    // 1..bps-1 bits of every codeword whose length is not a multiple of the
    // constellation order (16-QAM at n = 2250 and 2430, 256-QAM at 2250, 2430
    // and 2700, ...): the receiver then demapped an empty carrier for them,
    // and at 256-QAM 8/9 and 9/10 the decoder never converged even on a
    // noiseless channel because the lost bits were parity. It also made the
    // transmitted symbol count disagree with the ceil(n / bits-per-OFDM-symbol)
    // every receiver slices. Receivers need no change: they keep the first n
    // LLRs and ignore the pad.
    const size_t num_sym = (num_bits + bps_ - 1) / bps_;
    symbols.resize(num_sym);

    size_t bit_idx = 0;
    for (size_t s = 0; s < num_sym; ++s) {
        uint16_t val = 0;
        for (size_t b = 0; b < bps_; ++b) {
            uint8_t bit = 0;
            if (bit_idx < num_bits) {                // pad bits are zero and
                const size_t byte_i  = bit_idx / 8;  // never read past the input
                const size_t bit_pos = 7 - (bit_idx % 8); // MSB first
                bit = static_cast<uint8_t>((bytes[byte_i] >> bit_pos) & 1);
            }
            val = static_cast<uint16_t>((val << 1) | bit);
            ++bit_idx;
        }
        symbols[s] = const_[val & (static_cast<uint16_t>(const_.size()) - 1)];
    }
}

// =========================================================================
// Hard Demapping
// =========================================================================

uint16_t SymbolMapper::demapHard(ComplexSample sym) const {
    if (!std::isfinite(sym.real()) || !std::isfinite(sym.imag())) return 0;
    if (grid_size_ != 0) {
        // Square QAM: the nearest level of each axis by itself. The levels are
        // coord = (grid-1 - 2*level) * norm_; the one the formula names and its
        // two neighbors are compared, for a coordinate halfway between two.
        const size_t bits_dim = bps_ / 2;
        const float top = static_cast<float>(grid_size_ - 1);
        const auto label = [&](float r, bool imag) {
            const float at = std::clamp(0.5f * top - r / (norm_ * 2.0f), 0.f, top);
            const size_t near = static_cast<size_t>(at + 0.5f);
            size_t best = 0;
            float best_d = std::numeric_limits<float>::max();
            for (size_t k = near > 0 ? near - 1 : 0; k <= std::min(near + 1, grid_size_ - 1); ++k) {
                const size_t lab = level2label_[k];
                const float d = std::abs(r - (imag ? const_[lab].imag() : const_[lab << bits_dim].real()));
                if (d < best_d) { best_d = d; best = lab; }
            }
            return best;
        };
        return static_cast<uint16_t>((label(sym.real(), false) << bits_dim) | label(sym.imag(), true));
    }
    size_t best = 0;
    float best_d = std::numeric_limits<float>::max();
    for (size_t i = 0; i < const_.size(); ++i) {
        const float dr = sym.real() - const_[i].real();
        const float di = sym.imag() - const_[i].imag();
        const float d = dr * dr + di * di;
        if (d < best_d) { best_d = d; best = i; }
    }
    return static_cast<uint16_t>(best);
}

// =========================================================================
// Soft Demapping (LLR)
// =========================================================================

void SymbolMapper::demapSoft(ComplexSample sym, float noise_var,
                             std::vector<float>& llrs) const {
    llrs.resize(bps_);
    float nv = std::max(noise_var, 1e-10f);

    if (bps_ == 1) {
        // BPSK: LLR = 4*Re(r)/σ²
        llrs[0] = std::clamp(4.0f * sym.real() / nv, -20.0f, 20.0f);
        return;
    }
    if (bps_ == 2) {
        // QPSK: independent I/Q
        float sc = 4.0f * norm_ / nv;
        llrs[0] = std::clamp(sc * sym.real(), -20.0f, 20.0f);
        llrs[1] = std::clamp(sc * sym.imag(), -20.0f, 20.0f);
        return;
    }

    // For M >= 4: exact max-log-MAP, AVX2-accelerated when available.
    // LLR(b) = (min |r-s|² over s with bit_b=1) − (min |r-s|² over s with bit_b=0)
    // divided by σ². Positive LLR → bit=0 more likely (LDPC convention).
    const size_t M = const_.size();

    // The packed I/Q arrays are per-instance members built in the
    // constructor. They used to be a thread_local cache validated against the
    // `this` pointer, which is recyclable: a mapper allocated at a freed
    // mapper's address (the make_unique-on-reconfigure pattern the OFDM and
    // engine paths use) was served the previous mapper's constellation, so a
    // labeling change at the same order returned the wrong LLRs.

    // First pass: all M squared distances (AVX2 when the CPU has it, chosen
    // at run time; see simd_helpers.hpp).
    static thread_local std::vector<float> d_buf;
    d_buf.resize(M);
    simd::distSquared(sym.real(), sym.imag(), pack_i_.data(), pack_q_.data(),
                      d_buf.data(), M);

    // Second pass: per-bit min over indices that have that bit value.
    for (size_t b = 0; b < bps_; ++b) {
        float min_d0 = std::numeric_limits<float>::max();
        float min_d1 = std::numeric_limits<float>::max();
        for (size_t i = 0; i < M; ++i) {
            float d = d_buf[i];
            if (bit_patterns_[i][b]) { if (d < min_d1) min_d1 = d; }
            else                      { if (d < min_d0) min_d0 = d; }
        }
        llrs[b] = std::clamp((min_d1 - min_d0) / nv, -20.0f, 20.0f);
    }
}

void SymbolMapper::demapSoft(const ComplexBuf& symbols, float noise_var,
                             std::vector<float>& llrs) const {
    llrs.resize(symbols.size() * bps_);
    std::vector<float> tmp;
    for (size_t s = 0; s < symbols.size(); ++s) {
        demapSoft(symbols[s], noise_var, tmp);
        for (size_t b = 0; b < bps_; ++b) {
            llrs[s * bps_ + b] = tmp[b];
        }
    }
}

void SymbolMapper::demapSoft(const ComplexBuf& symbols,
                             const std::vector<float>& noise_var,
                             std::vector<float>& llrs) const {
    requireNoiseVarSize(noise_var, symbols.size(), "demapSoft");
    llrs.resize(symbols.size() * bps_);
    std::vector<float> tmp;
    for (size_t s = 0; s < symbols.size(); ++s) {
        demapSoft(symbols[s], noiseVarAt(noise_var, s), tmp);
        for (size_t b = 0; b < bps_; ++b) {
            llrs[s * bps_ + b] = tmp[b];
        }
    }
}

// =========================================================================
// Piecewise-Linear LLR Tables
// =========================================================================
//
// For Gray-coded square QAM, each bit's max-log LLR depends on only one
// dimension (I or Q). Between adjacent decision boundaries the LLR is
// exactly linear in the received coordinate:
//
//   LLR(b|r) = [d²(r, nearest bit=1) - d²(r, nearest bit=0)] / σ²
//
// Since d²(r,s) = (r-s)², the difference (r-s₁)²-(r-s₀)² = 2r(s₀-s₁)+(s₁²-s₀²)
// is linear in r. Breakpoints occur at midpoints between constellation levels
// (where nearest-neighbor assignments change).
//
// This gives O(bps) per symbol instead of O(M·bps) for the exact method.
// =========================================================================

void SymbolMapper::initPWLTables() {
    // Only for square QAM (bps >= 4, even)
    if (bps_ < 4 || (bps_ & 1) != 0) {
        grid_size_ = 0;
        return;
    }

    size_t G = static_cast<size_t>(1) << (bps_ / 2); // grid dimension
    grid_size_ = G;
    size_t bits_dim = bps_ / 2;

    // Constellation levels in one dimension (descending: most positive first)
    // level[k] = (G-1-2k) * norm_  for k = 0..G-1
    std::vector<float> levels(G);
    for (size_t k = 0; k < G; ++k) {
        levels[k] = (static_cast<float>(G - 1) - 2.0f * static_cast<float>(k)) * norm_;
    }

    // Decision boundaries = midpoints between adjacent levels
    // boundary[k] = (levels[k] + levels[k+1]) / 2 for k = 0..G-2
    std::vector<float> boundaries(G - 1);
    for (size_t k = 0; k + 1 < G; ++k) {
        boundaries[k] = (levels[k] + levels[k + 1]) * 0.5f;
    }

    // For each bit in this dimension, determine which levels have bit=0 vs bit=1
    // Bit patterns: for dimension's bits (bits_dim bits), level k carries label
    // level2label_[k]; bit b of that label determines if level has bit b = 0/1.
    // This makes the PWL demapper exact for ANY labeling (Gray or AntiGray):
    // it still derives each bit's nearest-0/nearest-1 levels from the true
    // label assignment, just over a possibly non-monotone level->label map.

    // The outer ends, past every level by one and a half spacings.
    const float lo = -(static_cast<float>(G) + 1.0f) * norm_;
    const float hi =  (static_cast<float>(G) + 1.0f) * norm_;

    // Collect all breakpoints, sorted ascending.
    //
    // For GRAY the level<->label map is monotone, so each bit's
    // nearest-bit-0 and nearest-bit-1 levels change only at adjacent-
    // level midpoints: the original boundary set is sufficient AND we
    // keep it EXACTLY as before so the Gray PWL output is byte-for-byte
    // identical to the legacy code (no roundoff perturbation of any
    // existing test).
    //
    // For ANTIGRAY the map is non-monotone, so the nearest same-bit
    // level can switch at midpoints between NON-adjacent levels too.
    // We therefore add the midpoint of every pair of levels; the LLR is
    // then exactly linear on each resulting interval. (These extra knots
    // are only added for anti-Gray, so Gray is untouched.)
    std::vector<float> bkpts;
    bkpts.push_back(lo);
    bkpts.push_back(hi);
    for (auto bp : boundaries) bkpts.push_back(bp);
    if (labeling_ != Labeling::Gray) {
        for (size_t a = 0; a < G; ++a)
            for (size_t c = a + 1; c < G; ++c)
                bkpts.push_back((levels[a] + levels[c]) * 0.5f);
    }
    std::sort(bkpts.begin(), bkpts.end());
    bkpts.erase(std::unique(bkpts.begin(), bkpts.end(),
                [](float x, float y){ return std::abs(x - y) < 1e-6f; }),
                bkpts.end());

    const size_t S = bkpts.size() - 1;
    seg_start_.assign(bkpts.begin(), bkpts.end() - 1);
    seg_llr_.assign(8 * S, 0.f);
    seg_slope_.assign(8 * S, 0.f);
    seg_per_unit_ = static_cast<float>(S - 2) / (seg_start_[S - 1] - seg_start_[1]);

    for (size_t r = 0; r < S; ++r) {
        const float seg_start = bkpts[r];
        const float seg_mid = (bkpts[r] + bkpts[r + 1]) * 0.5f;
        for (size_t b = 0; b < bits_dim; ++b) {
            // Nearest level with bit=0 and bit=1 at seg_mid
            float min_d0 = std::numeric_limits<float>::max();
            float min_d1 = std::numeric_limits<float>::max();
            float best_s0 = 0.f, best_s1 = 0.f;
            for (size_t k = 0; k < G; ++k) {
                const float dist = std::abs(seg_mid - levels[k]);
                if (((level2label_[k] >> (bits_dim - 1 - b)) & 1) == 0) {
                    if (dist < min_d0) { min_d0 = dist; best_s0 = levels[k]; }
                } else {
                    if (dist < min_d1) { min_d1 = dist; best_s1 = levels[k]; }
                }
            }

            // LLR(r) = [(r-best_s1)² - (r-best_s0)²] / σ²
            //         = [2r(best_s0 - best_s1) + (best_s1² - best_s0²)] / σ²
            // Its value at the segment's start and its slope, times σ².
            seg_slope_[8 * r + b] = 2.0f * (best_s0 - best_s1);
            seg_llr_[8 * r + b]   = 2.0f * seg_start * (best_s0 - best_s1)
                                  + (best_s1 * best_s1 - best_s0 * best_s0);
        }
    }
}

// =========================================================================
// Piecewise-Linear Soft Demapping
// =========================================================================

void SymbolMapper::demapSoftPWL(ComplexSample sym, float noise_var,
                                std::vector<float>& llrs) const {
    llrs.resize(bps_);
    float nv = std::max(noise_var, 1e-10f);
    float inv_nv = 1.0f / nv;

    // BPSK / QPSK: same as exact (already O(1) per bit)
    if (bps_ == 1) {
        llrs[0] = std::clamp(4.0f * sym.real() * inv_nv, -20.0f, 20.0f);
        return;
    }
    if (bps_ == 2) {
        float sc = 4.0f * norm_ * inv_nv;
        llrs[0] = std::clamp(sc * sym.real(), -20.0f, 20.0f);
        llrs[1] = std::clamp(sc * sym.imag(), -20.0f, 20.0f);
        return;
    }

    float out[16];
    demapCell(sym, inv_nv, out);
    std::copy(out, out + bps_, llrs.begin());
}

void SymbolMapper::demapCell(ComplexSample sym, float inv_nv, float* out) const {
    const size_t bits_dim = bps_ / 2, last = seg_start_.size() - 1;
    const float* const start = seg_start_.data();
    const Four inv = Four::of(inv_nv), least = Four::of(-20.0f), most = Four::of(20.0f);
    const float coords[2] = { sym.real(), sym.imag() };
    for (size_t dim = 0; dim < 2; ++dim) {
        const float r = coords[dim];
        // The last segment that starts at r or below, or the first one. The
        // breakpoints are evenly spaced or nearly so: a guess, then the steps
        // that are left.
        size_t s = 0;
        if (r >= start[last]) {
            s = last;
        } else if (r >= start[1]) {
            s = std::min(last, 1 + static_cast<size_t>((r - start[1]) * seg_per_unit_));
            while (start[s] > r) --s;
            while (s < last && start[s + 1] <= r) ++s;
        }
        // LLR(r) = [LLR(start) σ² + slope σ² (r - start)] / σ², clipped.
        const Four off = Four::of(r - start[s]);
        float* const to = out + dim * bits_dim;
        for (size_t b = 0; b < bits_dim; b += 4) {
            const Four raw = (Four::at(&seg_llr_[8 * s + b]) + Four::at(&seg_slope_[8 * s + b]) * off) * inv;
            Four::smaller(most, Four::larger(least, raw)).to(to + b);
        }
    }
}

void SymbolMapper::demapSoftPWL(const ComplexBuf& symbols, float noise_var,
                                std::vector<float>& llrs) const {
    demapSoftPWL(symbols, std::vector<float>(1, noise_var), llrs);
}

void SymbolMapper::demapSoftPWL(const ComplexBuf& symbols,
                                const std::vector<float>& noise_var,
                                std::vector<float>& llrs) const {
    requireNoiseVarSize(noise_var, symbols.size(), "demapSoftPWL");
    if (bps_ < 4) {
        llrs.resize(symbols.size() * bps_);
        std::vector<float> tmp;
        for (size_t s = 0; s < symbols.size(); ++s) {
            demapSoftPWL(symbols[s], noiseVarAt(noise_var, s), tmp);
            for (size_t b = 0; b < bps_; ++b) llrs[s * bps_ + b] = tmp[b];
        }
        return;
    }
    llrs.resize(symbols.size() * bps_ + 8);   // room for what demapCell() writes past a cell
    for (size_t s = 0; s < symbols.size(); ++s)
        demapCell(symbols[s], 1.0f / std::max(noiseVarAt(noise_var, s), 1e-10f), &llrs[s * bps_]);
    llrs.resize(symbols.size() * bps_);
}

} // namespace gw
