/**
 * @file hier_contract_test.cpp
 * @brief TX/RX bit- and symbol-count contract of hierarchical modulation.
 *
 * A hierarchical link splits every codeword (bit-split mode) or a pair of
 * codewords (parallel Mid/Side mode) across the HP and LP layers of one
 * constellation. The transmitter and the receiver each work out how many
 * symbols that produces and where each layer's bits start; if they disagree
 * by one symbol, or the LP partition starts at a byte-rounded offset instead
 * of the exact bit offset, the whole LP layer — or everything after the
 * first slip — decodes as noise while the HP layer still looks healthy.
 *
 * include/hierarchical_mod.hpp defines that contract once
 * (hierSymbolsPerCodeword, hierSymbolsForLayers and the mapper's
 * symbolsPerCodeword / symbolsForLayers). This test holds both ends to it,
 * for EVERY hierarchical preset (HierarchicalMode 1..15) and every LDPC
 * Short codeword length:
 *
 *   1. Bit-split mode: the symbol count the TX mapper actually produces from
 *      [0, hp_span) and [hp_span, hp_span + lp_span) equals the count the RX
 *      computes from the codeword length alone; the RX reassembles the
 *      codeword as hp_span HP LLRs then lp_span LP LLRs at the exact bit
 *      offset, and on a noiseless channel every one of those LLRs carries
 *      the transmitted bit's sign; the unmapped tail (fewer bits than one
 *      symbol) is zero-filled. A byte-aligned LP offset is also evaluated
 *      and must be caught wherever hp_span is not a multiple of 8 — that is
 *      the regression this contract exists to prevent.
 *   2. Parallel M/S mode: TX and RX agree on min(mid/hp, side/lp) symbols and
 *      each layer's LLRs line up with its own codeword from bit 0.
 *   3. The mapper refuses splits it cannot build (hp=40/lp=8, hp=128/lp=128,
 *      hp=0/lp=8) and builds every legal 12-bit split.
 *
 * Run with:  ./hier_contract_test
 * Exits non-zero if any assertion fails.
 */

#include "hierarchical_mod.hpp"
#include "ldpc.hpp"

#include <cstdio>
#include <random>
#include <set>
#include <vector>

using namespace gw;

namespace {

int g_passed = 0;
int g_failed = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) { ++g_passed; std::printf("  [PASS] %s\n", msg); }            \
        else      { ++g_failed; std::printf("  [FAIL] %s\n", msg); }            \
    } while (0)

inline bool bitAt(const std::vector<uint8_t>& v, size_t i) {
    return (v[i >> 3] >> (7 - (i & 7))) & 1u;
}
inline void setBitAt(std::vector<uint8_t>& v, size_t i, bool b) {
    if (b) v[i >> 3] |= static_cast<uint8_t>(1u << (7 - (i & 7)));
}

// Copy bits [from, from + n) of `src` into a fresh buffer starting at bit 0.
std::vector<uint8_t> extract(const std::vector<uint8_t>& src, size_t from, size_t n) {
    std::vector<uint8_t> out((n + 7) / 8 + 1, 0);
    for (size_t i = 0; i < n; ++i) setBitAt(out, i, bitAt(src, from + i));
    return out;
}

std::vector<uint8_t> randomBits(size_t n, uint32_t seed) {
    std::vector<uint8_t> v((n + 7) / 8 + 1, 0);
    std::mt19937 rng(seed);
    for (auto& b : v) b = static_cast<uint8_t>(rng() & 0xFF);
    return v;
}

// Positive LLR means bit 0 (the convention the mapper and LDPC share).
inline bool llrAgrees(float llr, bool bit) {
    return bit ? (llr < 0.f) : (llr > 0.f);
}

constexpr float kNoiseVar = 0.01f;

// Every distinct Short-block codeword length.
std::vector<size_t> codewordLengths() {
    const FECRate rates[] = {
        FECRate::Rate_1_4, FECRate::Rate_1_3, FECRate::Rate_2_5,
        FECRate::Rate_1_2, FECRate::Rate_3_5, FECRate::Rate_2_3,
        FECRate::Rate_3_4, FECRate::Rate_4_5, FECRate::Rate_5_6,
        FECRate::Rate_8_9, FECRate::Rate_9_10,
    };
    std::set<size_t> n;
    for (auto r : rates) n.insert(LDPCEncoder(r, LDPCBlockSize::Short).codewordBits());
    return std::vector<size_t>(n.begin(), n.end());
}

void testBitSplit(const std::vector<size_t>& lengths) {
    std::printf("\n=== 1. Bit-split mode: every preset x every codeword length ===\n");
    size_t cases = 0, count_bad = 0, sign_bad = 0, tail_bad = 0;
    size_t unaligned_cases = 0, byte_offset_caught = 0;
    char first[200] = {0};

    for (int m = 1; m <= 15; ++m) {
        HierarchicalConfig cfg;
        cfg.mode    = static_cast<HierarchicalMode>(m);
        cfg.alpha   = 2.0f;
        cfg.enabled = true;
        HierarchicalMapper mapper(cfg);
        if (!mapper.isEnabled()) {
            ++count_bad;
            if (!first[0]) std::snprintf(first, sizeof(first),
                                         "preset %d did not build", m);
            continue;
        }
        const uint8_t hp = cfg.effectiveHP(), lp = cfg.effectiveLP();
        const uint16_t total = cfg.effectiveTotal();

        for (size_t n : lengths) {
            ++cases;
            const std::vector<uint8_t> cw = randomBits(n, 0x41E0000u + static_cast<uint32_t>(m * 7 + n));

            // ---- TX: exactly what the contract prescribes ----
            const size_t syms    = hierSymbolsPerCodeword(n, total);
            const size_t hp_span = syms * hp;
            const size_t lp_span = syms * lp;
            const std::vector<uint8_t> hp_stream = extract(cw, 0, hp_span);
            const std::vector<uint8_t> lp_stream = extract(cw, hp_span, lp_span);
            ComplexBuf tx;
            mapper.map(hp_stream.data(), hp_span, lp_stream.data(), lp_span, tx);

            // ---- RX: symbol count from the codeword length alone ----
            const size_t rx_syms = mapper.symbolsPerCodeword(n);
            if (tx.size() != syms || rx_syms != syms) {
                ++count_bad;
                if (!first[0]) std::snprintf(first, sizeof(first),
                    "preset %d n=%zu: TX mapped %zu symbols, contract %zu, RX expects %zu",
                    m, n, tx.size(), syms, rx_syms);
                continue;
            }

            std::vector<float> l_hp, l_lp;
            mapper.demapSoftHP(tx, kNoiseVar, l_hp);
            mapper.demapSoftLP(tx, kNoiseVar, l_lp);
            if (l_hp.size() != hp_span || l_lp.size() != lp_span) {
                ++count_bad;
                if (!first[0]) std::snprintf(first, sizeof(first),
                    "preset %d n=%zu: %zu HP / %zu LP LLRs, expected %zu / %zu",
                    m, n, l_hp.size(), l_lp.size(), hp_span, lp_span);
                continue;
            }

            // Reassemble at the exact bit offset, zero-fill the tail.
            std::vector<float> llr(n, 0.f);
            for (size_t i = 0; i < hp_span; ++i) llr[i] = l_hp[i];
            for (size_t i = 0; i < lp_span; ++i) llr[hp_span + i] = l_lp[i];

            size_t wrong = 0;
            for (size_t i = 0; i < hp_span + lp_span; ++i)
                if (!llrAgrees(llr[i], bitAt(cw, i))) ++wrong;
            if (wrong) {
                ++sign_bad;
                if (!first[0]) std::snprintf(first, sizeof(first),
                    "preset %d n=%zu: %zu of %zu LLRs disagree with the TX bit",
                    m, n, wrong, hp_span + lp_span);
            }
            const size_t tail = n - hp_span - lp_span;
            bool tail_ok = tail < total;
            for (size_t i = hp_span + lp_span; i < n; ++i)
                if (llr[i] != 0.f) tail_ok = false;
            if (!tail_ok) ++tail_bad;

            // Sensitivity: an LP partition rounded up to a byte boundary.
            if (hp_span % 8 != 0) {
                ++unaligned_cases;
                const size_t lp_off = (hp_span + 7) / 8 * 8;
                size_t mis = 0;
                for (size_t i = 0; i < lp_span && lp_off + i < n; ++i)
                    if (!llrAgrees(l_lp[i], bitAt(cw, lp_off + i))) ++mis;
                if (mis > lp_span / 4) ++byte_offset_caught;
            }
        }
    }

    char msg[260];
    std::snprintf(msg, sizeof(msg),
                  "TX symbol count == RX symbol count == contract in all %zu "
                  "preset x length cases (%zu bad)%s%s",
                  cases, count_bad, first[0] ? ": " : "", first);
    CHECK(cases == 15 * lengths.size() && count_bad == 0, msg);
    std::snprintf(msg, sizeof(msg),
                  "HP LLRs at [0, hp_span) and LP LLRs at the exact bit offset "
                  "hp_span carry every TX bit (%zu cases with a mismatch)",
                  sign_bad);
    CHECK(sign_bad == 0, msg);
    std::snprintf(msg, sizeof(msg),
                  "unmapped tail is shorter than one symbol and zero-filled "
                  "(%zu cases wrong)", tail_bad);
    CHECK(tail_bad == 0, msg);
    std::snprintf(msg, sizeof(msg),
                  "a byte-rounded LP offset is detected in every one of the "
                  "%zu cases whose hp_span is not a multiple of 8 (%zu caught)",
                  unaligned_cases, byte_offset_caught);
    CHECK(unaligned_cases > 0 && byte_offset_caught == unaligned_cases, msg);
}

void testParallel(const std::vector<size_t>& lengths) {
    std::printf("\n=== 2. Parallel Mid/Side mode ===\n");
    size_t cases = 0, bad = 0;
    char first[200] = {0};
    for (int m = 1; m <= 15; ++m) {
        HierarchicalConfig cfg;
        cfg.mode    = static_cast<HierarchicalMode>(m);
        cfg.enabled = true;
        HierarchicalMapper mapper(cfg);
        if (!mapper.isEnabled()) { ++bad; continue; }
        const uint8_t hp = cfg.effectiveHP(), lp = cfg.effectiveLP();
        for (size_t n : lengths) {
            ++cases;
            const std::vector<uint8_t> mid  = randomBits(n, 0x3100u + static_cast<uint32_t>(m + n));
            const std::vector<uint8_t> side = randomBits(n, 0x5100u + static_cast<uint32_t>(m + n));
            const size_t syms = hierSymbolsForLayers(n, n, hp, lp);
            ComplexBuf tx;
            mapper.map(mid.data(), syms * hp, side.data(), syms * lp, tx);
            const size_t rx_syms = mapper.symbolsForLayers(n, n);
            std::vector<float> l_hp, l_lp;
            mapper.demapSoftHP(tx, kNoiseVar, l_hp);
            mapper.demapSoftLP(tx, kNoiseVar, l_lp);
            size_t wrong = 0;
            if (tx.size() != syms || rx_syms != syms ||
                l_hp.size() != syms * hp || l_lp.size() != syms * lp) {
                wrong = 1;
            } else {
                for (size_t i = 0; i < l_hp.size(); ++i)
                    if (!llrAgrees(l_hp[i], bitAt(mid, i))) ++wrong;
                for (size_t i = 0; i < l_lp.size(); ++i)
                    if (!llrAgrees(l_lp[i], bitAt(side, i))) ++wrong;
            }
            if (wrong) {
                ++bad;
                if (!first[0]) std::snprintf(first, sizeof(first),
                    "preset %d n=%zu: TX %zu / contract %zu / RX %zu symbols, "
                    "%zu LLR mismatches", m, n, tx.size(), syms, rx_syms, wrong);
            }
        }
    }
    char msg[260];
    std::snprintf(msg, sizeof(msg),
                  "M/S: TX and RX agree on the symbol count and both layers "
                  "decode from bit 0 in all %zu cases (%zu bad)%s%s",
                  cases, bad, first[0] ? ": " : "", first);
    CHECK(cases == 15 * lengths.size() && bad == 0, msg);
}

void testRefusals() {
    std::printf("\n=== 3. Unbuildable splits refused, legal ones built ===\n");
    struct Bad { uint8_t hp, lp; };
    const Bad bad[] = { {40, 8}, {128, 128}, {0, 8}, {8, 0}, {7, 6} };
    size_t refused = 0;
    for (const auto& b : bad) {
        HierarchicalConfig cfg;
        cfg.mode = HierarchicalMode::Custom;
        cfg.enabled = true;
        cfg.hp_bits = b.hp;
        cfg.lp_bits = b.lp;
        HierarchicalMapper mapper(cfg);
        if (!mapper.isEnabled() && hierConfigError(cfg) != nullptr) ++refused;
    }
    char msg[160];
    std::snprintf(msg, sizeof(msg),
                  "hp/lp = 40/8, 128/128, 0/8, 8/0, 7/6 all refused (%zu of 5)",
                  refused);
    CHECK(refused == 5, msg);

    size_t built = 0, legal = 0;
    for (uint8_t hp = 1; hp < kMaxHierTotalBits; ++hp) {
        ++legal;
        HierarchicalConfig cfg;
        cfg.mode = HierarchicalMode::Custom;
        cfg.enabled = true;
        cfg.hp_bits = hp;
        cfg.lp_bits = static_cast<uint8_t>(kMaxHierTotalBits - hp);
        HierarchicalMapper mapper(cfg);
        if (mapper.isEnabled() && mapper.totalBPS() == kMaxHierTotalBits) ++built;
    }
    std::snprintf(msg, sizeof(msg), "every legal 12-bit split builds (%zu of %zu)",
                  built, legal);
    CHECK(built == legal && legal == 11, msg);
}

} // namespace

int main() {
    std::printf("=== Hierarchical TX/RX contract ===\n");
    const std::vector<size_t> lengths = codewordLengths();
    std::printf("Short codeword lengths:");
    for (size_t n : lengths) std::printf(" %zu", n);
    std::printf("\n");
    testBitSplit(lengths);
    testParallel(lengths);
    testRefusals();
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
