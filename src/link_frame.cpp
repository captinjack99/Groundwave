/**
 * @file link_frame.cpp
 * @brief Cell-level frame codec of air interface v2 (see link_frame.hpp).
 */
#include "link_frame.hpp"

#include "carrier_link.hpp"   // kCarrierDriftLimitSubcarriers
#include "interleaver.hpp"    // BitInterleaver (LinkMode::bit_perm 1)
#include "ofdm.hpp"           // computeAllocation, preambleSearchHypotheses
#include "pls.hpp"            // plsCRC8
#include "reed_solomon.hpp"
#include "snr_calculator.hpp"  // linkModeRequiredEsN0Db
#include "symbol_mapper.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <mutex>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace gw {

namespace {

// -------------------------------------------------------------------------
// Fixed seeds and constants (documented in link_frame.hpp)
// -------------------------------------------------------------------------
constexpr uint32_t kPlsPermSeed = 0x504C5332u;
constexpr uint32_t kPlsMaskSeed = 0x4D41534Bu;
constexpr uint32_t kBitPermTag  = 0xB175u;
constexpr uint32_t kCellPermTag = 0xCE11u;
constexpr uint16_t kFillerIndex = 0x7F;
constexpr size_t   kBpIterations = 25;
constexpr float    kNoiseVarMin = 1e-6f;   // floor of a cell's noise variance
constexpr float    kNoiseVarMax = 1e6f;    // erasure
constexpr float    kPlsLlrClamp = 50.f;    // per-cell PLS LLR limit
constexpr size_t   kPlsBlocks   = 4;       // RM(32,6) codewords per PLS copy
constexpr size_t   kRmLen       = 32;

// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final XOR).
// Known answer: crc16Ccitt("123456789") == 0x29B1. types.hpp has no 16-bit CRC.
uint16_t crc16Ccitt(const uint8_t* d, size_t len, uint16_t crc = 0xFFFFu) {
    for (size_t i = 0; i < len; ++i) {
        crc = static_cast<uint16_t>(crc ^ (static_cast<unsigned>(d[i]) << 8));
        for (int b = 0; b < 8; ++b)
            crc = static_cast<uint16_t>((crc & 0x8000u) ? ((crc << 1) ^ 0x1021u) : (crc << 1));
    }
    return crc;
}

}  // namespace

uint32_t mix32(uint32_t a, uint32_t b, uint32_t c) {
    const uint32_t in[3] = {a, b, c};
    uint32_t h = 0x811C9DC5u;
    for (uint32_t v : in) {
        h ^= v;
        h *= 0x01000193u;
        h ^= h >> 15;
        h *= 0x2C1B3C6Du;
        h ^= h >> 12;
    }
    return h;
}

namespace {

// -------------------------------------------------------------------------
// Mode table
// -------------------------------------------------------------------------
struct ModeTable {
    std::array<LinkMode, kLinkModeCapacity> m{};
    std::array<bool, kLinkModeCapacity>     defined{};
};

ModeTable buildModeTable() {
    ModeTable t;
    size_t i = 0;
    auto add = [&](Modulation mod, FECRate rate, uint8_t repeat) {
        LinkMode& e = t.m[i];
        e.mod          = mod;
        e.rate         = rate;
        e.block        = LDPCBlockSize::Short;
        e.construction = LDPCConstruction::Protograph;
        e.repeat       = repeat;
        e.rs_outer     = true;
        t.defined[i]   = true;
        ++i;
    };
    add(Modulation::BPSK, FECRate::Rate_1_2, 4);
    add(Modulation::BPSK, FECRate::Rate_1_2, 2);
    add(Modulation::QPSK, FECRate::Rate_1_2, 4);
    add(Modulation::QPSK, FECRate::Rate_1_2, 2);

    const FECRate lo[]  = {FECRate::Rate_1_2, FECRate::Rate_3_5, FECRate::Rate_2_3,
                           FECRate::Rate_3_4};
    const FECRate q16[] = {FECRate::Rate_1_2, FECRate::Rate_3_5, FECRate::Rate_2_3,
                           FECRate::Rate_3_4, FECRate::Rate_4_5, FECRate::Rate_5_6};
    const FECRate q64[] = {FECRate::Rate_1_2, FECRate::Rate_3_5, FECRate::Rate_2_3,
                           FECRate::Rate_3_4, FECRate::Rate_4_5, FECRate::Rate_5_6,
                           FECRate::Rate_8_9, FECRate::Rate_9_10};
    const FECRate hi[]  = {FECRate::Rate_2_3, FECRate::Rate_3_4, FECRate::Rate_4_5,
                           FECRate::Rate_5_6, FECRate::Rate_8_9, FECRate::Rate_9_10};
    for (FECRate r : lo)  add(Modulation::BPSK,    r, 1);
    for (FECRate r : lo)  add(Modulation::QPSK,    r, 1);
    for (FECRate r : q16) add(Modulation::QAM16,   r, 1);
    for (FECRate r : q64) add(Modulation::QAM64,   r, 1);
    for (FECRate r : hi)  add(Modulation::QAM256,  r, 1);
    for (FECRate r : hi)  add(Modulation::QAM1024, r, 1);
    for (FECRate r : hi)  add(Modulation::QAM4096, r, 1);

    // Bit permutation per mode. Both orders were measured on every mode of
    // 256-QAM and above (AWGN, Es/N0 at FER 1e-2, two seeds, both arms on the
    // same payloads and noise). The seeded permutation is never better than
    // the BitInterleaver order by more than 0.03 dB; the BitInterleaver order
    // is better on these seven modes, by the dB given:
    //   26 256-QAM 2/3 0.11, 29 256-QAM 5/6 0.05,
    //   38 4096-QAM 2/3 0.42, 39 4096-QAM 3/4 0.15, 41 4096-QAM 5/6 0.17,
    //   42 4096-QAM 8/9 0.09, 43 4096-QAM 9/10 0.06.
    // Modes 29 and 43 are within the spread between seeds (0.05 dB floor).
    for (size_t k : {26u, 29u, 38u, 39u, 41u, 42u, 43u}) t.m[k].bit_perm = 1;

    // LowRate codes (decided 2026-11-29): BPSK and QPSK at 1/4 and 1/3, no
    // outer code, repeat 1, from index kLinkModeLowRateFrom. 44..47 stay free.
    i = kLinkModeLowRateFrom;
    const FECRate low[] = {FECRate::Rate_1_4, FECRate::Rate_1_3};
    for (FECRate r : low) {
        for (Modulation mod : {Modulation::BPSK, Modulation::QPSK}) {
            add(mod, r, 1);
            LinkMode& e = t.m[i - 1];
            e.construction = LDPCConstruction::LowRate;
            e.rs_outer     = false;
        }
    }
    return t;
}

// Test hook state (linkTestOverrideBitPerm): -1 = use the table entry.
struct BitPermOverride {
    std::array<std::atomic<int>, kLinkModeCapacity> v;
    BitPermOverride() { for (auto& e : v) e.store(-1); }
};

std::array<std::atomic<int>, kLinkModeCapacity>& bitPermOverride() {
    static BitPermOverride o;
    return o.v;
}

const ModeTable& modeTable() {
    static const ModeTable t = buildModeTable();
    return t;
}

}  // namespace

// -------------------------------------------------------------------------
// LDPC dimensions per code, cached (building H is not free)
// -------------------------------------------------------------------------
CodeDims codeDims(const LinkMode& m) {
    static std::mutex mtx;
    static std::map<uint32_t, CodeDims> cache;
    const uint32_t key = (static_cast<uint32_t>(m.rate) << 16) |
                         (static_cast<uint32_t>(m.block) << 8) |
                         static_cast<uint32_t>(m.construction);
    std::lock_guard<std::mutex> lk(mtx);
    auto it = cache.find(key);
    if (it != cache.end()) return it->second;
    const auto H = buildLDPCMatrix(m.rate, m.block, m.construction);
    CodeDims d;
    d.n = H->n - H->punctured;   // transmitted length (LowRate punctures leading info bits)
    d.k = H->k;
    cache.emplace(key, d);
    return d;
}

namespace {

// -------------------------------------------------------------------------
// PRBS x^15 + x^14 + 1
// -------------------------------------------------------------------------
class Prbs {
public:
    explicit Prbs(uint16_t seed) : s_(static_cast<uint16_t>(seed & 0x7FFF)) {
        if (s_ == 0) s_ = 1;
    }
    unsigned nextBit() {
        const unsigned fb = ((s_ >> 14) ^ (s_ >> 13)) & 1u;
        s_ = static_cast<uint16_t>(((s_ << 1) | fb) & 0x7FFF);
        return fb;
    }
    uint8_t nextByte() {
        unsigned v = 0;
        for (int i = 0; i < 8; ++i) v = (v << 1) | nextBit();
        return static_cast<uint8_t>(v);
    }
private:
    uint16_t s_;
};

// -------------------------------------------------------------------------
// Bit helpers
// -------------------------------------------------------------------------
inline unsigned getBit(const uint8_t* d, size_t i) {
    return (d[i >> 3] >> (7 - (i & 7))) & 1u;
}
inline void setBit(uint8_t* d, size_t i, unsigned v) {
    const uint8_t m = static_cast<uint8_t>(1u << (7 - (i & 7)));
    if (v) d[i >> 3] |= m; else d[i >> 3] &= static_cast<uint8_t>(~m);
}

inline unsigned parity5(unsigned v) {
    v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
    return v & 1u;
}

// -------------------------------------------------------------------------
// PLS pieces
// -------------------------------------------------------------------------
const std::array<uint8_t, kPlsBlocks * kRmLen>& plsMask() {
    static const std::array<uint8_t, kPlsBlocks * kRmLen> mask = [] {
        std::array<uint8_t, kPlsBlocks * kRmLen> m{};
        uint64_t s = static_cast<uint64_t>(kPlsMaskSeed) * 0x9E3779B97F4A7C15ull + 1;
        for (auto& b : m) {
            s = s * 6364136223846793005ull + 1442695040888963407ull;
            b = static_cast<uint8_t>((s >> 40) & 1u);
        }
        return m;
    }();
    return mask;
}

const std::vector<uint32_t>& plsPerm(size_t cells) {
    static std::mutex mtx;
    static std::map<size_t, std::vector<uint32_t>> cache;
    std::lock_guard<std::mutex> lk(mtx);
    auto it = cache.find(cells);
    if (it == cache.end())
        it = cache.emplace(cells, linkPermutation(cells, kPlsPermSeed)).first;
    return it->second;
}

uint32_t plsWord(const LinkPls& p) {
    const unsigned v16 = ((static_cast<unsigned>(p.mode) & 0x3Fu) << 10) |
                         ((static_cast<unsigned>(p.counter) & 0x3Fu) << 4) |
                         (static_cast<unsigned>(p.plan_check) & 0xFu);
    const uint8_t b[2] = {static_cast<uint8_t>(v16 >> 8),
                          static_cast<uint8_t>(v16 & 0xFFu)};
    const uint8_t crc = plsCRC8(b, 2);
    return (static_cast<uint32_t>(v16) << 8) | crc;
}

// In-place 32-point Walsh-Hadamard transform (natural order):
// v[a] = sum_x v_in[x] * (-1)^popcount(a & x).
void fht32(float* v) {
    for (size_t h = 1; h < kRmLen; h <<= 1) {
        for (size_t i = 0; i < kRmLen; i += 2 * h) {
            for (size_t j = i; j < i + h; ++j) {
                const float a = v[j], b = v[j + h];
                v[j]     = a + b;
                v[j + h] = a - b;
            }
        }
    }
}

// -------------------------------------------------------------------------
// Per-mode context shared by encoder and decoder
// -------------------------------------------------------------------------
struct ModeCtx {
    LinkMode              mode;
    LinkFrameGeometry     g;
    size_t                n = 0, k = 0, bps = 0;
    size_t                unique_cells = 0;    // cells of one copy
    RSOuterPlan           rs;
    size_t                payload_bytes = 0;   // floor(k / 8)
    size_t                info_bytes    = 0;   // ceil(k / 8)
    size_t                n_bytes       = 0;   // ceil(n / 8)
    std::vector<uint32_t> bit_perm;            // sent bit i = codeword bit bit_perm[i]
    std::vector<uint32_t> cell_perm;           // frame region cell i = codeword-order cell cell_perm[i]
    std::unique_ptr<SymbolMapper> mapper;
};

std::unique_ptr<ModeCtx> buildCtx(const LinkFrameConfig& cfg, uint8_t mode_index) {
    const LinkFrameGeometry g = linkFrameGeometry(cfg, mode_index);
    if (!g.ok) return nullptr;
    const LinkMode* m = linkMode(mode_index);
    auto c = std::make_unique<ModeCtx>();
    c->mode = *m;
    c->g    = g;
    const CodeDims d = codeDims(*m);
    c->n = d.n;
    c->k = d.k;
    c->bps = bitsPerSymbol(m->mod);
    c->unique_cells = (d.n + c->bps - 1) / c->bps;
    c->payload_bytes = d.k / 8;
    c->info_bytes    = (d.k + 7) / 8;
    c->n_bytes       = (d.n + 7) / 8;
    c->rs = planRSOuter(c->payload_bytes, m->rs_outer);
    const int ov = bitPermOverride()[mode_index].load();
    if (ov >= 0) c->mode.bit_perm = static_cast<uint8_t>(ov);
    c->bit_perm = linkModeBitPermutation(mode_index, cfg.interleaver_seed);
    if (c->bit_perm.empty()) return nullptr;   // unknown selector: the mode cannot be built
    const size_t region = g.codewords * g.cells_per_codeword;
    c->cell_perm = linkPermutation(
        region, mix32(cfg.interleaver_seed, static_cast<uint32_t>(region), kCellPermTag));
    c->mapper = std::make_unique<SymbolMapper>(m->mod);
    return c;
}

} // anonymous namespace

std::vector<uint32_t> linkModeBitPermutation(uint8_t mode_index, uint32_t interleaver_seed) {
    const LinkMode* m = linkMode(mode_index);
    if (!m) return {};
    const CodeDims d = codeDims(*m);
    uint8_t selector = m->bit_perm;
    const int ov = bitPermOverride()[mode_index].load();
    if (ov >= 0) selector = static_cast<uint8_t>(ov);
    std::vector<uint32_t> perm;
    if (selector == 0) {
        perm = linkPermutation(
            d.n, mix32(interleaver_seed, static_cast<uint32_t>(d.n), kBitPermTag));
    } else if (selector == 1) {
        // BitInterleaver default order: pass the indices through it, so that
        // sent bit i = codeword bit perm[i], as interleave() does.
        BitInterleaver bi(d.n);
        std::vector<float> in(d.n), out(d.n);
        for (size_t i = 0; i < d.n; ++i) in[i] = static_cast<float>(i);
        bi.interleave(in.data(), out.data());
        perm.resize(d.n);
        for (size_t i = 0; i < d.n; ++i) perm[i] = static_cast<uint32_t>(out[i]);
    }
    return perm;
}

void linkFillerCells(uint8_t counter, size_t first, size_t count, ComplexBuf& out) {
    out.clear();
    if (count == 0) return;
    SymbolMapper qpsk(Modulation::QPSK);
    const size_t total = first + count;
    std::vector<uint8_t> bytes((total * 2 + 7) / 8);
    Prbs prbs(linkScramblerSeed(counter, kFillerIndex));
    for (auto& b : bytes) b = prbs.nextByte();
    ComplexBuf all;
    qpsk.mapBytes(bytes.data(), total * 2, all);
    out.assign(all.begin() + static_cast<std::ptrdiff_t>(first), all.end());
}

void linkSanitizeCell(ComplexSample& y, float& nv) {
    if (!std::isfinite(nv) || !(nv > 0.f) || !std::isfinite(y.real()) ||
        !std::isfinite(y.imag())) {
        y = ComplexSample(0.f, 0.f);
        nv = kNoiseVarMax;
    }
    nv = std::min(std::max(nv, kNoiseVarMin), kNoiseVarMax);
}

// =========================================================================
// Mode table, geometry, plan check
// =========================================================================

const LinkMode* linkMode(uint8_t index) {
    if (index >= kLinkModeCapacity) return nullptr;
    const ModeTable& t = modeTable();
    return t.defined[index] ? &t.m[index] : nullptr;
}

int linkModeIndex(Modulation mod, FECRate rate, uint8_t repeat,
                  LDPCConstruction construction) {
    const ModeTable& t = modeTable();
    for (size_t i = 0; i < kLinkModeCapacity; ++i) {
        if (!t.defined[i]) continue;
        const LinkMode& m = t.m[i];
        if (m.mod == mod && m.rate == rate && m.repeat == repeat &&
            m.construction == construction && m.block == LDPCBlockSize::Short)
            return static_cast<int>(i);
    }
    return -1;
}

int linkModeFor(Modulation mod, FECRate rate) {
    const int standard = linkModeIndex(mod, rate, 1, LDPCConstruction::Protograph);
    if (standard >= 0) return standard;
    return linkModeIndex(mod, rate, 1, LDPCConstruction::LowRate);
}

LinkFrameGeometry linkFrameGeometry(const LinkFrameConfig& cfg, uint8_t mode_index) {
    LinkFrameGeometry g;
    g.symbols   = cfg.symbols_per_frame;
    g.cells     = cfg.data_cells_per_symbol * cfg.symbols_per_frame;
    g.pls_cells = kLinkPlsCellsPerCopy * cfg.pls_copies;

    const LinkMode* m = linkMode(mode_index);
    if (!m) { g.reason = "mode index is not defined in the mode table"; return g; }
    if (m->repeat == 0) { g.reason = "repeat is zero"; return g; }
    if (cfg.pls_copies == 0) { g.reason = "pls_copies is zero"; return g; }
    if (g.cells == 0) { g.reason = "frame has no cells"; return g; }

    const CodeDims d = codeDims(*m);
    const size_t bps = bitsPerSymbol(m->mod);
    g.cells_per_codeword = ((d.n + bps - 1) / bps) * m->repeat;

    const RSOuterPlan rs = planRSOuter(d.k / 8, m->rs_outer);
    if (m->rs_outer && !rs.active()) {
        g.reason = "outer code does not fit the LDPC payload";
        return g;
    }
    g.container_bytes = rs.data_bytes;
    if (g.container_bytes <= kLinkContainerOverhead) {
        g.reason = "container has no room for data";
        return g;
    }
    g.payload_bytes_per_codeword = g.container_bytes - kLinkContainerOverhead;
    if (g.payload_bytes_per_codeword > kLinkNoPointer) {
        g.reason = "container data does not fit the 11-bit pointer";
        g.payload_bytes_per_codeword = 0;
        return g;
    }
    if (g.cells < g.pls_cells) {
        g.reason = "frame is shorter than its PLS";
        return g;
    }
    g.codewords = (g.cells - g.pls_cells) / g.cells_per_codeword;
    if (g.codewords == 0) {
        g.reason = "frame holds no whole codeword of this mode";
        return g;
    }
    g.filler_cells = g.cells - g.pls_cells - g.codewords * g.cells_per_codeword;
    g.payload_bytes_per_frame = g.codewords * g.payload_bytes_per_codeword;
    g.ok = true;
    return g;
}

double linkNetBitrate(const LinkFrameGeometry& g, double symbol_duration_s,
                      size_t preamble_samples, double preamble_interval_s,
                      double sample_rate) {
    if (!g.ok || symbol_duration_s <= 0.0 || g.symbols == 0) return 0.0;
    const double t_frame = static_cast<double>(g.symbols) * symbol_duration_s;
    double keep = 1.0;
    if (preamble_interval_s > 0.0) {
        if (sample_rate <= 0.0) return 0.0;
        const double tp = static_cast<double>(preamble_samples) / sample_rate;
        if (preamble_interval_s <= tp) return 0.0;
        keep = (preamble_interval_s - tp) / preamble_interval_s;
    }
    return static_cast<double>(g.payload_bytes_per_frame) * 8.0 / t_frame * keep;
}

uint8_t linkPlanCheck(const LinkFrameConfig& cfg) {
    uint32_t h = mix32(static_cast<uint32_t>(cfg.data_cells_per_symbol),
                       static_cast<uint32_t>(cfg.symbols_per_frame),
                       static_cast<uint32_t>(cfg.pls_copies) |
                           (static_cast<uint32_t>(kLinkModeTableId) << 8));
    h = mix32(h, cfg.interleaver_seed, 0x504Cu);
    if (cfg.preamble_long_syms != 2) h = mix32(h, cfg.preamble_long_syms, 0x4B4Cu);
    h ^= h >> 16;
    h ^= h >> 8;
    h ^= h >> 4;
    return static_cast<uint8_t>(h & 0xFu);
}

uint8_t linkPlsCopiesFor(uint8_t mode_index) {
    // Measured 2026-11-29 with link_pls_test --full (PLS word error against
    // Es/N0); loss points from link_frame_test --losspoints.
    // Rule: the PLS word error reaches 1e-3 at an Es/N0 at
    // least 2 dB below the mode's 1 % codeword-loss point, on the flat channel
    // and on the channel with 16 adjacent cells faded to |H| = 0.05. Es/N0 at
    // 1e-3, flat / faded: 1 copy -2.03 / -1.42 dB, 2 copies -5.24 / -4.81,
    // 3 copies -6.93 / -6.69, 4 copies -8.03 / -7.95, 5 copies -9.15 / -9.06,
    // 6 copies -10.02 / -9.91, 8 copies -11.09 / -11.05 (the 5 and 6 copy values at 0.25 dB steps,
    // 20,000 trials a point, as link_pls_test does).
    // Copies are the smallest of {1, 2, 3, 4, 6, 8} that meets the rule. Modes
    // not listed here have a 1 % point above 6.9 dB (mode 12 measured 6.93 dB;
    // the point rises with the rate and the constellation) and need one copy.
    //   mode  1 % loss dB   rule dB   copies
    //      0       -7.47      -9.47        6   BPSK 1/2 x4 (5 copies: faded -9.06)
    //      1       -4.47      -6.47        3   BPSK 1/2 x2
    //      2       -4.38      -6.38        3   QPSK 1/2 x4
    //      3       -1.31      -3.31        2   QPSK 1/2 x2
    //      4       -1.46      -3.46        2   BPSK 1/2
    //      5       -0.25      -2.25        2   BPSK 3/5
    //      6        0.45      -1.55        2   BPSK 2/3 (1 copy: faded -1.42)
    //      7        1.53      -0.47        1   BPSK 3/4
    //     48       -4.79      -6.79        4   BPSK LowRate 1/4 (3 copies: faded -6.69)
    //     49       -1.83      -3.83        2   QPSK LowRate 1/4
    //     50       -3.63      -5.63        3   BPSK LowRate 1/3
    //     51       -0.64      -2.64        2   QPSK LowRate 1/3
    if (!linkMode(mode_index)) return 0;
    switch (mode_index) {
        case 0:  return 6;
        case 1:
        case 2:
        case 50: return 3;
        case 3:
        case 4:
        case 5:
        case 6:
        case 49:
        case 51: return 2;
        case 48: return 4;
        default: return 1;
    }
}

float linkModeLossPointDb(uint8_t mode_index) {
    const LinkMode* m = linkMode(mode_index);
    if (!m) return std::numeric_limits<float>::quiet_NaN();
    // Through CarrierTx, noise, and CarrierRx (carrier_link_basic_test --losspoints).
    if (mode_index == 0) return -6.30f;
    if (mode_index == 48) return -4.37f;
    const int qpsk_half = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    const int qam64_23  = linkModeFor(Modulation::QAM64, FECRate::Rate_2_3);
    if (qpsk_half >= 0 && mode_index == qpsk_half) return 2.38f;
    if (qam64_23 >= 0 && mode_index == qam64_23) return 14.93f;
    // Codec points (the table in linkPlsCopiesFor); they sit 0.4 to 1.2 dB
    // below the through-receiver points, so a K from them is on the safe side.
    switch (mode_index) {
        case 1:  return -4.47f;
        case 2:  return -4.38f;
        case 3:  return -1.31f;
        case 4:  return -1.46f;
        case 5:  return -0.25f;
        case 6:  return 0.45f;
        case 7:  return 1.53f;
        case 49: return -1.83f;
        case 50: return -3.63f;
        case 51: return -0.64f;
        default: break;
    }
    return linkModeRequiredEsN0Db(m->mod, m->rate, m->repeat);
}

static_assert(kLinkDefaultAcceptRangeSubcarriers == kCarrierDriftLimitSubcarriers,
              "the default accept range of linkPreambleMinLongSyms is the carrier's drift limit");

namespace {
/** The smallest K (2 to 16) with K x n_data >= 2 ln(4 K H / pfa), the
 *  threshold the receiver's search applies (preambleSearchThresholdA with
 *  kAcquirePfaA) for `h` offset hypotheses; 0 when none is. */
uint8_t minLongSymsFor(size_t n_data, size_t h) {
    for (unsigned k = 2; k <= 16; ++k)
        if (static_cast<double>(k) * static_cast<double>(n_data) >=
            2.0 * preambleSearchThresholdA(k, h, kAcquirePfaA))
            return static_cast<uint8_t>(k);
    return 0;
}

uint8_t longSymsRule(uint8_t floor_mode, size_t n_data, uint8_t minimum) {
    const float s = linkModeLossPointDb(floor_mode);
    if (n_data == 0 || std::isnan(s)) return 2;
    const double energy = static_cast<double>(n_data) * std::pow(10.0, static_cast<double>(s) / 10.0);
    const double k = std::ceil(static_cast<double>(kLinkPreambleEnergyTarget) / energy - 1e-9);
    const uint8_t rule = static_cast<uint8_t>(std::clamp(k, 2.0, 16.0));
    if (minimum == 0) return 0;
    return std::max(rule, minimum);
}
} // namespace

uint8_t linkPreambleMinLongSyms(size_t n_data, double accept_range_subcarriers) {
    return minLongSymsFor(n_data, preambleSearchHypotheses(accept_range_subcarriers + kSearchGuardSubcarriers));
}

uint8_t linkPreambleMinLongSyms(const OFDMParams& ofdm, double accept_range_subcarriers) {
    const SubcarrierAllocation a = computeAllocation(ofdm);
    return linkPreambleMinLongSymsOfCounts(a.dataCount(), a.dataCount() + a.pilotCount(), ofdm.fft_size,
                                           accept_range_subcarriers);
}

uint8_t linkPreambleMinLongSymsOfCounts(size_t n_data, size_t n_active, size_t fft_size,
                                        double accept_range_subcarriers) {
    return minLongSymsFor(n_data, preambleSearchHypothesesFor(
                                      n_active, fft_size, accept_range_subcarriers + kSearchGuardSubcarriers));
}

uint8_t linkPreambleLongSymsFor(uint8_t floor_mode, size_t n_data) {
    return longSymsRule(floor_mode, n_data, linkPreambleMinLongSyms(n_data));
}

uint8_t linkPreambleLongSymsFor(uint8_t floor_mode, const OFDMParams& ofdm) {
    return longSymsRule(floor_mode, computeAllocation(ofdm).dataCount(), linkPreambleMinLongSyms(ofdm));
}

size_t linkMinFrameSymbols(const LinkFrameConfig& cfg, uint8_t mode_index,
                           size_t first_symbols, std::string* reason) {
    constexpr size_t kMaxSymbols = 4096;
    LinkFrameConfig c = cfg;
    std::string last;
    for (size_t sy = std::max<size_t>(1, first_symbols); sy <= kMaxSymbols; ++sy) {
        c.symbols_per_frame = sy;
        const LinkFrameGeometry g = linkFrameGeometry(c, mode_index);
        if (g.ok && g.codewords >= 1) return sy;
        last = g.reason;
    }
    if (reason) *reason = last;
    return 0;
}

LinkFrameProfile linkFrameProfileFor(const OFDMParams& ofdm,
                                     const std::vector<uint8_t>& declared_modes,
                                     double frame_target_s,
                                     uint8_t override_K, size_t override_symbols) {
    if (declared_modes.empty())
        throw std::invalid_argument("linkFrameProfileFor: the carrier declares no mode.");
    if (override_K != 0 && (override_K < 2 || override_K > 16))
        throw std::invalid_argument("The preamble must have between 2 and 16 long symbols (asked for " +
                                    std::to_string(override_K) + ").");
    std::vector<uint8_t> modes = declared_modes;
    std::sort(modes.begin(), modes.end());
    modes.erase(std::unique(modes.begin(), modes.end()), modes.end());
    for (const uint8_t m : modes)
        if (!linkMode(m))
            throw std::invalid_argument("linkFrameProfileFor: mode " + std::to_string(m) +
                                        " is not defined in the link mode table.");
    const SubcarrierAllocation alloc = computeAllocation(ofdm);  // throws on an invalid plan
    const size_t n_data = alloc.dataCount();
    if (n_data == 0)
        throw std::invalid_argument("linkFrameProfileFor: the allocation has no data carriers.");

    // The floor is the declared mode with the lowest loss point (the modes are
    // sorted, so the first of equals is the lowest index). K and the PLS copies
    // are the largest any declared mode needs: the loss points and the PLS
    // table are measured separately, so the mode with the lowest loss point is
    // not always the one that needs the most copies, and no ordering of the
    // modes is relied on for either.
    LinkFrameProfile prof;
    float lowest = 0.f;
    uint8_t copies = 1, k_need = 2;
    for (const uint8_t m : modes) {
        const float s = linkModeLossPointDb(m);
        if (prof.floor_mode < 0 || s < lowest) { prof.floor_mode = m; lowest = s; }
        copies = std::max(copies, linkPlsCopiesFor(m));
        k_need = std::max(k_need, linkPreambleLongSymsFor(m, ofdm));
    }
    prof.pls_copies = copies;

    if (override_K != 0) {
        prof.K = override_K;
    } else {
        if (linkPreambleLongSymsFor(static_cast<uint8_t>(prof.floor_mode), ofdm) == 0)
            throw std::invalid_argument(
                "The carrier has " + std::to_string(n_data) + " data carriers, too few for a preamble "
                "the receiver can acquire (16 long symbols give at most " + std::to_string(16 * n_data) +
                "). Widen the carrier.");
        prof.K = std::max<uint8_t>(k_need, 2);
    }

    LinkFrameConfig fc;
    fc.data_cells_per_symbol = n_data;
    fc.pls_copies = prof.pls_copies;
    fc.preamble_long_syms = prof.K;
    const double sym_s = ofdm.symbolDuration();
    size_t s0 = 1;
    if (frame_target_s > 0.0 && sym_s > 0.0)
        s0 = std::max<size_t>(1, static_cast<size_t>(std::ceil(frame_target_s / sym_s - 1e-9)));
    if (override_symbols != 0) {
        prof.symbols = override_symbols;
        fc.symbols_per_frame = override_symbols;
        for (const uint8_t m : modes) {
            const LinkFrameGeometry g = linkFrameGeometry(fc, m);
            if (!g.ok || g.codewords < 1)
                throw std::invalid_argument("A frame of " + std::to_string(override_symbols) +
                                            " OFDM symbols holds no codeword of mode " + std::to_string(m) +
                                            " (" + g.reason + "). Lengthen the frame, or clear the override.");
        }
        return prof;
    }
    for (const uint8_t m : modes) {
        std::string why;
        const size_t sy = linkMinFrameSymbols(fc, m, s0, &why);
        if (sy == 0)
            throw std::invalid_argument("No frame of up to 4096 OFDM symbols holds a codeword of mode " +
                                        std::to_string(m) + " (" + why + "). The carrier has " +
                                        std::to_string(n_data) + " data carriers, too few for that mode. "
                                        "Widen the carrier, or drop that mode from the plan.");
        prof.symbols = std::max(prof.symbols, sy);
    }
    return prof;
}

void linkTestOverrideBitPerm(uint8_t mode_index, int bit_perm) {
    if (mode_index >= kLinkModeCapacity) return;
    bitPermOverride()[mode_index].store(bit_perm);
}

std::vector<size_t> linkCodewordCellIndices(const LinkFrameConfig& cfg,
                                            uint8_t mode_index, size_t cw) {
    std::vector<size_t> out;
    const auto c = buildCtx(cfg, mode_index);
    if (!c || cw >= c->g.codewords) return out;
    const size_t cpc = c->g.cells_per_codeword;
    const size_t lo = cw * cpc, hi = lo + cpc;
    for (size_t i = 0; i < c->cell_perm.size(); ++i) {
        const size_t p = c->cell_perm[i];
        if (p >= lo && p < hi) out.push_back(c->g.pls_cells + i);
    }
    return out;
}

// =========================================================================
// Seeded building blocks
// =========================================================================

std::vector<uint32_t> linkPermutation(size_t len, uint32_t seed) {
    std::vector<uint32_t> p(len);
    std::iota(p.begin(), p.end(), 0u);
    uint64_t s = static_cast<uint64_t>(seed) * 0x9E3779B97F4A7C15ull +
                 0xD1B54A32D192ED03ull;
    for (size_t i = len; i > 1; --i) {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        const uint32_t r = static_cast<uint32_t>(s >> 32);
        const size_t j = static_cast<size_t>((static_cast<uint64_t>(r) * i) >> 32);
        std::swap(p[i - 1], p[j]);
    }
    return p;
}

uint16_t linkScramblerSeed(uint8_t counter, uint16_t index) {
    uint32_t h = mix32(static_cast<uint32_t>(counter & 0x3Fu), index, 0x5CA3u);
    h ^= h >> 15;
    const uint16_t s = static_cast<uint16_t>(h & 0x7FFFu);
    return s ? s : static_cast<uint16_t>(1);
}

void linkScramble(uint8_t* data, size_t len, uint8_t counter, uint16_t index) {
    Prbs prbs(linkScramblerSeed(counter, index));
    for (size_t i = 0; i < len; ++i) data[i] ^= prbs.nextByte();
}

// =========================================================================
// PLS v2
// =========================================================================

void linkPlsEncode(const LinkPls& pls, uint8_t pls_copies, ComplexSample* out) {
    const uint32_t word = plsWord(pls);
    const auto& mask = plsMask();
    std::array<float, kLinkPlsCellsPerCopy> one{};
    for (size_t b = 0; b < kPlsBlocks; ++b) {
        const unsigned msg = (word >> (18 - 6 * b)) & 0x3Fu;
        const unsigned c = (msg >> 5) & 1u;
        const unsigned a = msg & 31u;
        for (unsigned x = 0; x < kRmLen; ++x) {
            const unsigned bit = (parity5(a & x) ^ c) ^ mask[b * kRmLen + x];
            one[b * kRmLen + x] = bit ? -1.f : 1.f;
        }
    }
    const size_t n = kLinkPlsCellsPerCopy * pls_copies;
    const auto& perm = plsPerm(n);
    for (size_t i = 0; i < n; ++i)
        out[i] = ComplexSample(one[perm[i] % kLinkPlsCellsPerCopy], 0.f);
}

namespace {

// The PLS word of the cells: CRC-8 valid and mode defined; any plan check.
bool plsDecodeWord(const float* cell_llr, uint8_t pls_copies, LinkPls& out) {
    if (pls_copies == 0) return false;
    const size_t n = kLinkPlsCellsPerCopy * pls_copies;
    const auto& perm = plsPerm(n);
    std::array<float, kLinkPlsCellsPerCopy> acc{};
    for (size_t i = 0; i < n; ++i) acc[perm[i] % kLinkPlsCellsPerCopy] += cell_llr[i];
    const auto& mask = plsMask();
    uint32_t word = 0;
    for (size_t b = 0; b < kPlsBlocks; ++b) {
        float v[kRmLen];
        for (size_t x = 0; x < kRmLen; ++x)
            v[x] = mask[b * kRmLen + x] ? -acc[b * kRmLen + x] : acc[b * kRmLen + x];
        fht32(v);
        size_t best = 0;
        float best_mag = std::fabs(v[0]);
        for (size_t a = 1; a < kRmLen; ++a) {
            const float mag = std::fabs(v[a]);
            if (mag > best_mag) { best_mag = mag; best = a; }
        }
        const unsigned c = (v[best] < 0.f) ? 1u : 0u;
        word = (word << 6) | (c << 5) | static_cast<unsigned>(best);
    }
    const unsigned v16 = (word >> 8) & 0xFFFFu;
    const uint8_t crc = static_cast<uint8_t>(word & 0xFFu);
    const uint8_t bytes[2] = {static_cast<uint8_t>(v16 >> 8),
                              static_cast<uint8_t>(v16 & 0xFFu)};
    if (crc != plsCRC8(bytes, 2)) return false;
    LinkPls p;
    p.mode       = static_cast<uint8_t>((v16 >> 10) & 0x3Fu);
    p.counter    = static_cast<uint8_t>((v16 >> 4) & 0x3Fu);
    p.plan_check = static_cast<uint8_t>(v16 & 0xFu);
    if (!linkMode(p.mode)) return false;
    out = p;
    return true;
}

}  // namespace

bool linkPlsDecodeLlr(const float* cell_llr, uint8_t pls_copies,
                      uint8_t expected_plan_check, LinkPls& out) {
    LinkPls p;
    if (!plsDecodeWord(cell_llr, pls_copies, p)) return false;
    if (p.plan_check != (expected_plan_check & 0xFu)) return false;
    out = p;
    return true;
}

int linkPlsFindPlanCheck(const float* cell_llr, uint8_t pls_copies, LinkPls& out) {
    LinkPls p;
    if (!plsDecodeWord(cell_llr, pls_copies, p)) return -1;
    out = p;
    return static_cast<int>(p.plan_check);
}

bool linkPlsDecode(const ComplexSample* cells, const float* cell_noise_var,
                   uint8_t pls_copies, uint8_t expected_plan_check, LinkPls& out) {
    const size_t n = kLinkPlsCellsPerCopy * pls_copies;
    std::vector<float> llr(n);
    for (size_t i = 0; i < n; ++i) {
        float nv = cell_noise_var[i];
        const float re = cells[i].real();
        // A variance that is not finite or not above 0 is a broken estimate:
        // an erasure, not a maximally confident cell.
        if (!std::isfinite(nv) || !(nv > 0.f) || !std::isfinite(re)) { llr[i] = 0.f; continue; }
        nv = std::min(std::max(nv, kNoiseVarMin), kNoiseVarMax);
        // Same scale and clamp as the data path (SymbolMapper BPSK, +-20 there).
        llr[i] = std::min(std::max(4.f * re / nv, -kPlsLlrClamp), kPlsLlrClamp);
    }
    return linkPlsDecodeLlr(llr.data(), pls_copies, expected_plan_check, out);
}

// =========================================================================
// Container
// =========================================================================

void linkContainerSeal(uint8_t* container, size_t container_bytes,
                       uint16_t pointer, uint8_t seq) {
    container[0] = static_cast<uint8_t>((pointer >> 3) & 0xFFu);
    container[1] = static_cast<uint8_t>(((pointer & 7u) << 5) | (seq & 31u));
    const uint32_t crc = crc32(container, container_bytes - 4);
    uint8_t* t = container + container_bytes - 4;
    t[0] = static_cast<uint8_t>(crc >> 24);
    t[1] = static_cast<uint8_t>(crc >> 16);
    t[2] = static_cast<uint8_t>(crc >> 8);
    t[3] = static_cast<uint8_t>(crc);
}

bool linkContainerOpen(const uint8_t* container, size_t container_bytes,
                       uint16_t& pointer, uint8_t& seq) {
    if (container_bytes <= kLinkContainerOverhead) return false;
    const uint32_t crc = crc32(container, container_bytes - 4);
    const uint8_t* t = container + container_bytes - 4;
    const uint32_t got = (static_cast<uint32_t>(t[0]) << 24) |
                         (static_cast<uint32_t>(t[1]) << 16) |
                         (static_cast<uint32_t>(t[2]) << 8) | t[3];
    if (crc != got) return false;
    pointer = static_cast<uint16_t>((static_cast<unsigned>(container[0]) << 3) |
                                    (container[1] >> 5));
    seq = static_cast<uint8_t>(container[1] & 31u);
    return true;
}

// =========================================================================
// Packetizer
// =========================================================================

bool LinkPacketizer::push(uint8_t stream, const uint8_t* data, size_t len) {
    if (stream >= kLinkMaxStreams || len == 0 || len > kLinkMaxPacketBytes || !data)
        return false;
    std::vector<uint8_t> p(2 + len + kLinkPacketCrcBytes);
    const unsigned hdr = (static_cast<unsigned>(stream) << 13) |
                         (static_cast<unsigned>(len) << 2);
    p[0] = static_cast<uint8_t>(hdr >> 8);
    p[1] = static_cast<uint8_t>(hdr & 0xFFu);
    std::memcpy(p.data() + 2, data, len);
    const uint16_t crc = crc16Ccitt(p.data(), 2 + len);
    p[2 + len] = static_cast<uint8_t>(crc >> 8);
    p[3 + len] = static_cast<uint8_t>(crc & 0xFFu);
    bytes_ += p.size();
    q_.push_back(std::move(p));
    return true;
}

void LinkPacketizer::clear() {
    q_.clear();
    bytes_ = 0;
    off_ = 0;
}

size_t LinkPacketizer::fillContainer(uint8_t* data, size_t data_bytes,
                                     uint16_t& pointer) {
    pointer = kLinkNoPointer;
    size_t pos = 0, taken = 0;

    // The packet left over from the previous container comes first.
    if (!q_.empty() && off_ > 0) {
        const auto& f = q_.front();
        const size_t take = std::min(f.size() - off_, data_bytes);
        std::memcpy(data, f.data() + off_, take);
        off_ += take;
        pos += take;
        taken += take;
        if (off_ == f.size()) { bytes_ -= f.size(); q_.pop_front(); off_ = 0; }
    }
    while (pos < data_bytes && !q_.empty()) {
        const size_t rem = data_bytes - pos;
        if (rem < 2) {             // a header never straddles two containers
            data[pos++] = 0;
            break;
        }
        if (pointer == kLinkNoPointer) pointer = static_cast<uint16_t>(pos);
        const auto& f = q_.front();
        const size_t take = std::min(f.size(), rem);
        std::memcpy(data + pos, f.data(), take);
        pos += take;
        taken += take;
        if (take == f.size()) { bytes_ -= f.size(); q_.pop_front(); } else off_ = take;
    }
    if (pos < data_bytes) std::memset(data + pos, 0, data_bytes - pos);
    return taken;
}

// =========================================================================
// Depacketizer
// =========================================================================

void LinkDepacketizer::reset() {
    out_.clear();
    stats_ = LinkDepacketizerStats();
    resync_ = true;
    have_seq_ = false;
    expect_seq_ = 0;
    partial_ = false;
    partial_pkt_ = LinkPacket();
    partial_need_ = 0;
    partial_len_ = 0;
}

bool LinkDepacketizer::pop(LinkPacket& out) {
    if (out_.empty()) return false;
    out = std::move(out_.front());
    out_.pop_front();
    return true;
}

void LinkDepacketizer::dropPartial() {
    if (partial_) ++stats_.partials_dropped;
    partial_ = false;
    partial_pkt_.data.clear();
    partial_need_ = 0;
    partial_len_ = 0;
}

// partial_pkt_ holds the packet's data followed by its CRC-16 (partial_len_ + 2
// bytes). Queue the packet when the CRC over header and data matches, count a
// failure otherwise. Either way partial_pkt_ is emptied.
void LinkDepacketizer::finishPacket() {
    std::vector<uint8_t>& d = partial_pkt_.data;
    const size_t len = partial_len_;
    bool ok = (d.size() == len + kLinkPacketCrcBytes);
    if (ok) {
        const unsigned hdr = (static_cast<unsigned>(partial_pkt_.stream) << 13) |
                             (static_cast<unsigned>(len) << 2);
        const uint8_t h[2] = {static_cast<uint8_t>(hdr >> 8),
                              static_cast<uint8_t>(hdr & 0xFFu)};
        uint16_t crc = crc16Ccitt(h, 2);
        crc = crc16Ccitt(d.data(), len, crc);
        const uint16_t got = static_cast<uint16_t>((static_cast<unsigned>(d[len]) << 8) |
                                                   d[len + 1]);
        ok = (crc == got);
    }
    if (ok) {
        d.resize(len);
        out_.push_back(std::move(partial_pkt_));
        ++stats_.packets;
        if (out_.size() > kLinkMaxPendingPackets) {   // nobody is popping: drop the oldest, loudly
            out_.pop_front();
            ++stats_.packets_dropped_full;
        }
    } else {
        ++stats_.packet_crc_failures;
    }
    partial_pkt_ = LinkPacket();
    partial_len_ = 0;
}

void LinkDepacketizer::onLost(unsigned count) {
    if (count == 0) count = 1;
    stats_.containers_lost += count;
    dropPartial();
    resync_ = true;
    expect_seq_ = static_cast<uint8_t>((expect_seq_ + count) & 31u);
}

void LinkDepacketizer::onStreamBreak() {
    dropPartial();
    resync_ = true;
}

void LinkDepacketizer::parseFrom(const uint8_t* data, size_t data_bytes, size_t pos) {
    while (pos < data_bytes) {
        if (data_bytes - pos < 2) break;                 // pad byte
        const unsigned hdr = (static_cast<unsigned>(data[pos]) << 8) | data[pos + 1];
        if (hdr == 0) break;                             // padding to the end
        if (hdr & 3u) {                                  // flag bits are zero
            ++stats_.bad_containers;
            resync_ = true;
            return;
        }
        const size_t len = (hdr >> 2) & 0x7FFu;
        if (len == 0) {                                  // only 0x0000 is padding
            ++stats_.bad_containers;
            resync_ = true;
            return;
        }
        const uint8_t stream = static_cast<uint8_t>((hdr >> 13) & 7u);
        pos += 2;
        const size_t total = len + kLinkPacketCrcBytes;  // data, then CRC-16
        const size_t take = std::min(total, data_bytes - pos);
        partial_pkt_.stream = stream;
        partial_pkt_.data.assign(data + pos, data + pos + take);
        partial_len_ = len;
        pos += take;
        if (take == total) {
            finishPacket();
        } else {
            partial_ = true;
            partial_need_ = total - take;
            return;                                      // container is used up
        }
    }
}

void LinkDepacketizer::onContainer(const uint8_t* data, size_t data_bytes,
                                   uint16_t pointer, uint8_t seq) {
    ++stats_.containers;
    seq = static_cast<uint8_t>(seq & 31u);
    if (!resync_ && have_seq_ && seq != expect_seq_) {
        ++stats_.seq_gaps;
        dropPartial();
        resync_ = true;
    }
    expect_seq_ = static_cast<uint8_t>((seq + 1) & 31u);
    have_seq_ = true;

    if (pointer != kLinkNoPointer && pointer >= data_bytes) {
        ++stats_.bad_containers;
        dropPartial();
        resync_ = true;
        return;
    }

    size_t pos = 0;
    if (resync_) {
        dropPartial();
        if (pointer == kLinkNoPointer) return;           // nothing starts here
        resync_ = false;
        ++stats_.resyncs;
        pos = pointer;
    } else if (partial_) {
        const size_t avail = (pointer == kLinkNoPointer) ? data_bytes : pointer;
        const size_t take = std::min(partial_need_, avail);
        partial_pkt_.data.insert(partial_pkt_.data.end(), data, data + take);
        partial_need_ -= take;
        if (partial_need_ > 0) {
            if (pointer == kLinkNoPointer) return;       // still in the same packet
            // The pointer says a header starts before this packet could end.
            ++stats_.bad_containers;
            dropPartial();
        } else {
            partial_ = false;
            finishPacket();
            if (pointer == kLinkNoPointer) return;       // the rest is padding
        }
        pos = pointer;
    } else {
        if (pointer == kLinkNoPointer) return;           // all padding
        pos = pointer;
    }
    parseFrom(data, data_bytes, pos);
}

// =========================================================================
// Encoder
// =========================================================================

struct LinkFrameEncoder::Impl {
    struct EncMode {
        std::unique_ptr<ModeCtx>     ctx;
        std::unique_ptr<LDPCEncoder> enc;
    };
    std::map<uint8_t, EncMode> modes;
    ReedSolomon rs;
    uint8_t seq = 0;

    EncMode* get(const LinkFrameConfig& cfg, uint8_t mode_index) {
        auto it = modes.find(mode_index);
        if (it != modes.end()) return it->second.ctx ? &it->second : nullptr;
        EncMode e;
        e.ctx = buildCtx(cfg, mode_index);
        if (e.ctx) {
            e.enc = std::make_unique<LDPCEncoder>(e.ctx->mode.rate, e.ctx->mode.block,
                                                  e.ctx->mode.construction);
        }
        auto ins = modes.emplace(mode_index, std::move(e));
        return ins.first->second.ctx ? &ins.first->second : nullptr;
    }
};

LinkFrameEncoder::LinkFrameEncoder(const LinkFrameConfig& cfg)
    : cfg_(cfg), impl_(std::make_unique<Impl>()) {}
LinkFrameEncoder::~LinkFrameEncoder() = default;

uint8_t LinkFrameEncoder::sequence() const { return impl_->seq; }
void LinkFrameEncoder::reset() { impl_->seq = 0; }

bool LinkFrameEncoder::encodeFrame(uint8_t mode_index, uint8_t counter,
                                   LinkPacketizer& src, ComplexBuf& cells_out) {
    Impl::EncMode* em = impl_->get(cfg_, mode_index);
    if (!em) return false;
    const ModeCtx& c = *em->ctx;
    const LinkFrameGeometry& g = c.g;
    counter = static_cast<uint8_t>(counter & 0x3Fu);

    ComplexBuf frame(g.cells);

    // PLS
    LinkPls pls;
    pls.mode = mode_index;
    pls.counter = counter;
    pls.plan_check = linkPlanCheck(cfg_);
    linkPlsEncode(pls, cfg_.pls_copies, frame.data());

    // Codewords, in codeword order
    const size_t cpc = g.cells_per_codeword;
    const size_t uc  = c.unique_cells;
    const size_t cont = g.container_bytes;
    ComplexBuf pre(g.codewords * cpc);
    std::vector<uint8_t> block(std::max(c.rs.block_bytes, c.info_bytes));
    std::vector<uint8_t> cw(c.n_bytes), pcw(c.n_bytes);
    ComplexBuf cw_cells;
    for (size_t w = 0; w < g.codewords; ++w) {
        std::fill(block.begin(), block.end(), static_cast<uint8_t>(0));
        uint16_t pointer = kLinkNoPointer;
        src.fillContainer(block.data() + 2, cont - kLinkContainerOverhead, pointer);
        linkContainerSeal(block.data(), cont, pointer, impl_->seq);
        impl_->seq = static_cast<uint8_t>((impl_->seq + 1) & 31u);
        linkScramble(block.data(), cont, counter, static_cast<uint16_t>(w));
        if (!rsOuterEncode(impl_->rs, c.rs, block.data())) return false;
        if (!em->enc->encode(block.data(), cw.data())) return false;
        std::fill(pcw.begin(), pcw.end(), static_cast<uint8_t>(0));
        for (size_t i = 0; i < c.n; ++i) setBit(pcw.data(), i, getBit(cw.data(), c.bit_perm[i]));
        c.mapper->mapBytes(pcw.data(), c.n, cw_cells);
        for (size_t r = 0; r < c.mode.repeat; ++r)
            std::copy(cw_cells.begin(), cw_cells.end(),
                      pre.begin() + static_cast<std::ptrdiff_t>(w * cpc + r * uc));
    }

    // One cell permutation over all codeword cells, after the PLS
    for (size_t i = 0; i < pre.size(); ++i)
        frame[g.pls_cells + i] = pre[c.cell_perm[i]];

    // Filler: QPSK from the scrambler generator
    if (g.filler_cells > 0) {
        ComplexBuf fill;
        linkFillerCells(counter, 0, g.filler_cells, fill);
        std::copy(fill.begin(), fill.end(),
                  frame.begin() + static_cast<std::ptrdiff_t>(g.cells - g.filler_cells));
    }
    cells_out = std::move(frame);
    return true;
}

// =========================================================================
// Decoder
// =========================================================================

struct LinkFrameDecoder::Impl {
    struct DecMode {
        std::unique_ptr<ModeCtx>     ctx;
        std::unique_ptr<LDPCDecoder> dec;
    };
    std::map<uint8_t, DecMode> modes;
    ReedSolomon rs;
    LinkCounterTracker tracker;
    size_t last_codewords = 0;     // codewords per frame of the last mode decoded

    DecMode* get(const LinkFrameConfig& cfg, uint8_t mode_index) {
        auto it = modes.find(mode_index);
        if (it != modes.end()) return it->second.ctx ? &it->second : nullptr;
        DecMode d;
        d.ctx = buildCtx(cfg, mode_index);
        if (d.ctx) {
            d.dec = std::make_unique<LDPCDecoder>(d.ctx->mode.rate, d.ctx->mode.block,
                                                  kBpIterations, d.ctx->mode.construction);
        }
        auto ins = modes.emplace(mode_index, std::move(d));
        return ins.first->second.ctx ? &ins.first->second : nullptr;
    }
};

LinkFrameDecoder::LinkFrameDecoder(const LinkFrameConfig& cfg)
    : cfg_(cfg), impl_(std::make_unique<Impl>()) {}
LinkFrameDecoder::~LinkFrameDecoder() = default;

// =========================================================================
// Counter tracking
// =========================================================================

void LinkCounterTracker::advance() {
    if (locked_) expected_ = static_cast<uint8_t>((expected_ + 1) & 0x3Fu);
    if (pend_) {
        pend_next_ = static_cast<uint8_t>((pend_next_ + 1) & 0x3Fu);
        if (++pend_age_ > kPendingFrames) pend_ = false;
    }
}

bool LinkCounterTracker::onPls(uint8_t counter) {
    counter = static_cast<uint8_t>(counter & 0x3Fu);
    if (!locked_ || counter == expected_ || (pend_ && counter == pend_next_)) {
        locked_   = true;
        pend_     = false;
        expected_ = static_cast<uint8_t>((counter + 1) & 0x3Fu);
        return true;
    }
    advance();                    // the frame passed; the tracked counter is not overwritten
    pend_      = true;
    pend_next_ = static_cast<uint8_t>((counter + 1) & 0x3Fu);
    pend_age_  = 0;
    return false;
}

void LinkCounterTracker::onNoPls() { advance(); }

void LinkCounterTracker::skip(unsigned n) {
    // 64 steps bring the counter round; a pending value is gone long before.
    const unsigned steps = std::min(n, 64u);
    for (unsigned i = 0; i < steps; ++i) advance();
}

void LinkCounterTracker::reset() { *this = LinkCounterTracker(); }

// =========================================================================
// Decoder
// =========================================================================

void LinkFrameDecoder::reset() {
    impl_->tracker.reset();
    impl_->last_codewords = 0;
}

void LinkFrameDecoder::onFramesSkipped(unsigned n, LinkDepacketizer& sink) {
    if (n == 0) return;
    impl_->tracker.skip(n);
    const size_t per = impl_->last_codewords > 0 ? impl_->last_codewords : 1;
    const size_t lost = per * static_cast<size_t>(n);
    sink.onLost(static_cast<unsigned>(std::min<size_t>(lost, 0x7FFFFFFFu)));
}

LinkFrameResult LinkFrameDecoder::decodeFrame(const ComplexSample* cells,
                                              const float* cell_noise_var,
                                              size_t count,
                                              const uint8_t* fallback_mode,
                                              LinkDepacketizer& sink) {
    LinkFrameResult r;
    const size_t total = cfg_.data_cells_per_symbol * cfg_.symbols_per_frame;
    const size_t pls_cells = kLinkPlsCellsPerCopy * cfg_.pls_copies;
    const uint8_t plan = linkPlanCheck(cfg_);
    LinkCounterTracker& trk = impl_->tracker;

    if (count != total || !cells || !cell_noise_var) {
        r.bad_input = true;
        trk.onNoPls();
        sink.onLost(1);
        return r;
    }

    uint8_t mode = 0, counter = 0;
    LinkPls pls;
    bool have_pls = total >= pls_cells && cfg_.pls_copies > 0 &&
                    linkPlsDecode(cells, cell_noise_var, cfg_.pls_copies, plan, pls);
    if (have_pls) {
        const bool as_expected = !trk.locked() || pls.counter == trk.expected();
        if (trk.onPls(pls.counter)) {
            r.pls_ok = true;
            r.pls = pls;
            r.counter_as_expected = as_expected;
            mode = pls.mode;
            counter = pls.counter;
        } else {
            r.pls_rejected = true;
            r.pls = pls;
            r.counter_as_expected = false;
            have_pls = false;
        }
    } else {
        trk.onNoPls();
    }
    if (!r.pls_ok) {
        if (fallback_mode && linkMode(*fallback_mode)) {
            r.used_fallback = true;
            mode = *fallback_mode;
            // The tracker has already moved on by this frame; the frame's own
            // counter is one behind it.
            counter = trk.locked() ? static_cast<uint8_t>((trk.expected() + 63u) & 0x3Fu)
                                   : static_cast<uint8_t>(0);
            r.counter_unknown = !trk.locked();
        } else {
            // The frame held a whole number of codewords of a mode nobody
            // knows: as many as the last frame decoded had, one when none was.
            sink.onLost(static_cast<unsigned>(std::max<size_t>(impl_->last_codewords, 1)));
            return r;
        }
    }
    r.mode_used = mode;
    r.counter_used = counter;

    Impl::DecMode* dm = impl_->get(cfg_, mode);
    if (!dm) {
        sink.onLost(1);
        return r;
    }
    r.decoded = true;
    const ModeCtx& c = *dm->ctx;
    const LinkFrameGeometry& g = c.g;
    const size_t cpc = g.cells_per_codeword;
    const size_t uc  = c.unique_cells;
    const size_t cont = g.container_bytes;
    r.codewords = g.codewords;
    impl_->last_codewords = g.codewords;
    r.cw_ok.assign(g.codewords, 0);
    r.cw_iterations.assign(g.codewords, 0);

    // Back to codeword order, with sanitized variances.
    ComplexBuf pre(g.codewords * cpc);
    std::vector<float> pre_nv(pre.size());
    for (size_t i = 0; i < pre.size(); ++i) {
        const size_t p = c.cell_perm[i];
        ComplexSample y = cells[pls_cells + i];
        float nv = cell_noise_var[pls_cells + i];
        linkSanitizeCell(y, nv);
        pre[p] = y;
        pre_nv[p] = nv;
    }

    ComplexBuf cw_cells(cpc);
    std::vector<float> nvv(cpc), llrs, acc(c.n), llr_cw(c.n);
    std::vector<uint8_t> block(std::max(c.payload_bytes, c.info_bytes));
    for (size_t w = 0; w < g.codewords; ++w) {
        for (size_t i = 0; i < cpc; ++i) {
            cw_cells[i] = pre[w * cpc + i];
            nvv[i] = pre_nv[w * cpc + i];
        }
        if (use_pwl_) c.mapper->demapSoftPWL(cw_cells, nvv, llrs);
        else          c.mapper->demapSoft(cw_cells, nvv, llrs);
        // Add the LLRs of the copies; the pad bits of the last cell are skipped.
        const size_t stride = uc * c.bps;
        for (size_t j = 0; j < c.n; ++j) {
            float s = 0.f;
            for (size_t rp = 0; rp < c.mode.repeat; ++rp) s += llrs[rp * stride + j];
            acc[j] = s;
        }
        for (size_t i = 0; i < c.n; ++i) llr_cw[c.bit_perm[i]] = acc[i];

        const LDPCDecodeResult dr = dm->dec->decodePayload(llr_cw.data(), block.data());
        r.cw_iterations[w] = static_cast<uint16_t>(std::min<size_t>(dr.iterations, 0xFFFF));

        bool ok = true;
        if (c.rs.active()) ok = rsOuterDecode(impl_->rs, c.rs, block.data()) >= 0;
        uint16_t pointer = 0;
        uint8_t seq = 0;
        if (ok) {
            linkScramble(block.data(), cont, counter, static_cast<uint16_t>(w));
            ok = linkContainerOpen(block.data(), cont, pointer, seq);
        }
        if (ok) {
            r.cw_ok[w] = 1;
            ++r.codewords_ok;
            sink.onContainer(block.data() + 2, cont - kLinkContainerOverhead, pointer, seq);
        } else {
            sink.onLost(1);
        }
    }
    return r;
}

} // namespace gw
