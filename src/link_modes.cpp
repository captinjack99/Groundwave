/**
 * @file link_modes.cpp
 * @brief Mode table, packet format, and preamble rules (see link_modes.hpp).
 */
#include "link_modes.hpp"

#include "carrier_link.hpp"   // kCarrierDriftLimitSubcarriers
#include "interleaver.hpp"    // BitInterleaver (LinkMode::bit_perm 1)
#include "ofdm.hpp"           // computeAllocation, preambleSearchHypotheses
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
#include <utility>

namespace gw {

namespace {

// -------------------------------------------------------------------------
// Fixed seeds and constants (documented in link_modes.hpp)
// -------------------------------------------------------------------------
constexpr uint32_t kBitPermTag  = 0xB175u;
constexpr uint16_t kFillerIndex = 0x7F;
constexpr float    kNoiseVarMin = 1e-6f;   // floor of a cell's noise variance
constexpr float    kNoiseVarMax = 1e6f;    // erasure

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

    // Layered modes, in pairs: alpha 2 then alpha 1 for each pair of base modes.
    const uint8_t pairs[][2] = {{49, 49}, {51, 51}, {8, 51}, {10, 8}, {10, 10}, {11, 10}};
    i = kLinkModeLayeredFrom;
    for (const auto& p : pairs) {
        for (uint8_t alpha : {uint8_t(2), uint8_t(1)}) {
            LinkMode& e = t.m[i];
            e           = t.m[p[0]];
            e.mod       = Modulation::QAM16;
            e.hierarchy = alpha;
            e.bit_perm  = 0;
            e.hp_mode   = p[0];
            e.lp_mode   = p[1];
            t.defined[i] = true;
            ++i;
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

} // anonymous namespace

std::vector<uint32_t> linkModeBitPermutation(uint8_t mode_index, uint32_t interleaver_seed) {
    const LinkMode* m = linkMode(mode_index);
    if (!m || m->hierarchy) return {};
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

void linkFillerCells(uint8_t counter, size_t first, size_t count, ComplexBuf& out, uint16_t index) {
    out.clear();
    if (count == 0) return;
    SymbolMapper qpsk(Modulation::QPSK);
    const size_t total = first + count;
    std::vector<uint8_t> bytes((total * 2 + 7) / 8);
    Prbs prbs(linkScramblerSeed(counter, index));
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
// Mode table and preamble rules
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
        if (!t.defined[i] || t.m[i].hierarchy) continue;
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

int linkModeOf(const OFDMParams& ofdm, const FrameParams& frame) {
    if (frame.layered_mode == 0) return linkModeFor(ofdm.modulation, frame.fec_rate);
    const LinkMode* m = linkMode(frame.layered_mode);
    return m && m->hierarchy != 0 ? frame.layered_mode : -1;
}

uint8_t linkModeOfLayer(uint8_t mode, int layer) {
    const LinkMode* m = linkMode(mode);
    return !m || m->hierarchy == 0 ? mode : layer == 0 ? m->hp_mode : m->lp_mode;
}

int linkModeForLayers(FECRate strong, FECRate weak, int alpha) {
    for (size_t i = 0; i < kLinkModeLayeredCount; ++i) {
        const LinkMode* m = linkMode(static_cast<uint8_t>(kLinkModeLayeredFrom + i));
        if (m && m->hierarchy == alpha && linkMode(m->hp_mode)->rate == strong && linkMode(m->lp_mode)->rate == weak)
            return static_cast<int>(kLinkModeLayeredFrom + i);
    }
    return -1;
}

uint8_t linkModeRefHeaderCopies(uint8_t mode_index) {
    // The reference header is a count of 128-cell copies that the frame-length
    // rule (air_frame.cpp) and the plan's identity bytes (air_pilots.cpp) use.
    // A mode has more copies the lower its 1 % codeword-loss point; the counts
    // hold the header's error rate at 1e-3 at least 2 dB below that point.
    //   mode  1 % loss dB   copies
    //      0       -7.47         6   BPSK 1/2 x4
    //      1       -4.47         3   BPSK 1/2 x2
    //      2       -4.38         3   QPSK 1/2 x4
    //      3       -1.31         2   QPSK 1/2 x2
    //      4       -1.46         2   BPSK 1/2
    //      5       -0.25         2   BPSK 3/5
    //      6        0.45         2   BPSK 2/3
    //      7        1.53         1   BPSK 3/4
    //     48       -4.79         4   BPSK LowRate 1/4
    //     49       -1.83         2   QPSK LowRate 1/4
    //     50       -3.63         3   BPSK LowRate 1/3
    //     51       -0.64         2   QPSK LowRate 1/3
    // Modes not listed have a 1 % point above 6.9 dB and need one copy.
    const LinkMode* m = linkMode(mode_index);
    if (!m) return 0;
    if (m->hierarchy) return linkModeRefHeaderCopies(m->hp_mode);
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
    // Layered: the strong layer's point. Modes 52 to 55 the uniform base mode's
    // plus its price; from 56 on through CarrierTx, noise, and CarrierRx, rounded
    // up to 0.1 dB (carrier_rx_layered_test loss).
    if (m->hierarchy) {
        static constexpr float hp[kLinkModeLayeredCount] = {
            -1.02f, -0.01f, 0.25f, 1.41f, 2.9f, 4.5f, 5.2f, 7.6f, 5.2f, 7.6f, 6.6f, 9.3f};
        return hp[mode_index - kLinkModeLayeredFrom];
    }
    // Through CarrierTx, noise, and CarrierRx (carrier_link_basic_test --losspoints).
    if (mode_index == 0) return -6.30f;
    if (mode_index == 48) return -4.37f;
    const int qpsk_half = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    const int qam64_23  = linkModeFor(Modulation::QAM64, FECRate::Rate_2_3);
    if (qpsk_half >= 0 && mode_index == qpsk_half) return 2.38f;
    if (qam64_23 >= 0 && mode_index == qam64_23) return 14.93f;
    // Codec points (the table in linkModeRefHeaderCopies); they sit 0.4 to 1.2 dB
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

// From mode 56 on measured as the strong layer's.
float linkModeLpLossPointDb(uint8_t mode_index) {
    static constexpr float lp[kLinkModeLayeredCount] = {
        8.2f, 5.4f, 9.4f, 6.5f, 9.5f, 6.7f, 11.7f, 8.7f, 13.7f, 10.6f, 13.7f, 10.6f};
    const LinkMode* m = linkMode(mode_index);
    if (!m || !m->hierarchy) return std::numeric_limits<float>::quiet_NaN();
    return lp[mode_index - kLinkModeLayeredFrom];
}

std::string linkModeName(uint8_t mode_index) {
    const LinkMode* m = linkMode(mode_index);
    if (!m) return "mode " + std::to_string(mode_index);
    if (!m->hierarchy)   // " x4": every cell is sent four times
        return std::string(modulationName(m->mod)) + " " + fecRateName(m->rate) +
               (m->repeat > 1 ? " x" + std::to_string(m->repeat) : std::string());
    return std::string("Mid ") + fecRateName(linkMode(m->hp_mode)->rate) + " + Side " +
           fecRateName(linkMode(m->lp_mode)->rate) + ", ratio " + std::to_string(m->hierarchy);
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

void linkTestOverrideBitPerm(uint8_t mode_index, int bit_perm) {
    if (mode_index >= kLinkModeCapacity) return;
    bitPermOverride()[mode_index].store(bit_perm);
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

namespace {

}  // namespace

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

namespace {

bool packetFits(uint8_t stream, const uint8_t* data, size_t len) {
    return stream < kLinkMaxStreams && len != 0 && len <= kLinkMaxPacketBytes && data;
}

/** Write the CRC-16 over header and data. */
void sealPacket(std::vector<uint8_t>& p) {
    const size_t n = p.size() - kLinkPacketCrcBytes;
    const uint16_t crc = crc16Ccitt(p.data(), n);
    p[n]     = static_cast<uint8_t>(crc >> 8);
    p[n + 1] = static_cast<uint8_t>(crc & 0xFFu);
}

/** Header, data, and CRC-16: the packet as it goes into containers. */
std::vector<uint8_t> packetBytes(uint8_t stream, const uint8_t* data, size_t len, uint8_t flags = 0) {
    std::vector<uint8_t> p(2 + len + kLinkPacketCrcBytes);
    const unsigned hdr = (static_cast<unsigned>(stream) << 13) |
                         (static_cast<unsigned>(len) << 2) | flags;
    p[0] = static_cast<uint8_t>(hdr >> 8);
    p[1] = static_cast<uint8_t>(hdr & 0xFFu);
    std::memcpy(p.data() + 2, data, len);
    sealPacket(p);
    return p;
}

}  // namespace

bool LinkPacketizer::push(uint8_t stream, const uint8_t* data, size_t len, uint8_t flags) {
    if (!packetFits(stream, data, len) || flags > 3) return false;
    std::vector<uint8_t> p = packetBytes(stream, data, len, flags);
    bytes_ += p.size();
    q_.push_back({std::move(p), PacketRole::Ordinary, 0});
    return true;
}

bool LinkPacketizer::pushPair(uint8_t stream, const uint8_t* data, size_t len, PacketRole role, uint64_t n) {
    if (!push(stream, data, len)) return false;
    q_.back().role = role;
    q_.back().n = n;
    if (role == PacketRole::Side) ++sides_;
    return true;
}

/** The flags of a packet whose header goes into the next container. */
void LinkPacketizer::mark(Queued& p) const {
    const uint8_t was = p.bytes[1] & 3u;
    uint8_t flags = was;
    if (p.role != PacketRole::Ordinary)
        flags = layered_ ? kPairFlagSequence[p.n % 64] : static_cast<uint8_t>(p.role);
    else if (!layered_ && was == 3)
        flags = 0;
    if (flags == was) return;
    p.bytes[1] = static_cast<uint8_t>((p.bytes[1] & ~3u) | flags);
    sealPacket(p.bytes);
}

std::vector<LinkPacketizer::TakenSide> LinkPacketizer::takeSides() {
    std::vector<TakenSide> out;
    if (sides_ == 0) return out;
    out.reserve(sides_);
    std::deque<Queued> keep;
    size_t kept = 0, next = 0;   // bytes kept, and the first Side whose Mid was not met
    for (size_t i = 0; i < q_.size(); ++i) {
        Queued& p = q_[i];
        const uint8_t stream = static_cast<uint8_t>(p.bytes[0] >> 5);
        const bool started = i == 0 && off_ > 0;
        if (p.role == PacketRole::Side && !started) {
            TakenSide s;
            s.data.assign(p.bytes.begin() + 2, p.bytes.end() - static_cast<std::ptrdiff_t>(kLinkPacketCrcBytes));
            s.stream = stream;
            s.n = p.n;
            bytes_ -= p.bytes.size();
            out.push_back(std::move(s));
            continue;
        }
        kept += p.bytes.size() - (started ? off_ : 0);
        if (p.role == PacketRole::Mid) {
            for (size_t k = next; k < out.size(); ++k)
                if (out[k].mid_end == 0 && out[k].stream == stream && out[k].n == p.n) {
                    out[k].mid_end = kept;
                    break;
                }
            while (next < out.size() && out[next].mid_end != 0) ++next;
        }
        keep.push_back(std::move(p));
    }
    q_ = std::move(keep);
    sides_ = 0;
    return out;
}

bool LinkPacketizer::pushService(const uint8_t* data, size_t len) {
    if (!packetFits(kLinkServiceStream, data, len)) return false;
    std::vector<uint8_t> p = packetBytes(kLinkServiceStream, data, len);
    bytes_ += p.size();
    bytes_ -= svc_.size();
    svc_ = std::move(p);
    return true;
}

size_t LinkPacketizer::serviceBytes() const {
    return svc_.size() + (front_is_service_ && off_ > 0 ? q_.front().bytes.size() - off_ : 0);
}

LinkServiceShare LinkPacketizer::serviceShare() const {
    LinkServiceShare s;
    if (off_ > 0) {
        s.head = q_.front().bytes.size() - off_;
        s.head_is_service = front_is_service_;
    }
    s.waiting = svc_.size();
    return s;
}

void LinkServiceShare::container(size_t data_bytes) {
    size_t pos = std::min(head, data_bytes);
    head -= pos;
    if (head_is_service) taken += pos;
    // The rule of fillContainer: a header never straddles two containers.
    if (head == 0 && waiting > 0 && data_bytes - pos >= 2) {
        const size_t take = std::min(waiting, data_bytes - pos);
        head = waiting - take;
        head_is_service = true;
        waiting = 0;
        taken += take;
    }
}

void LinkPacketizer::clear() {
    q_.clear();
    svc_.clear();
    front_is_service_ = false;
    bytes_ = 0;
    off_ = 0;
    sides_ = 0;
}

size_t LinkPacketizer::fillContainer(uint8_t* data, size_t data_bytes,
                                     uint16_t& pointer) {
    pointer = kLinkNoPointer;
    if (data_bytes == 0) return 0;
    size_t pos = 0, taken = 0;

    // The packet left over from the previous container comes first.
    if (!q_.empty() && off_ > 0) {
        const auto& f = q_.front().bytes;
        const size_t take = std::min(f.size() - off_, data_bytes);
        std::memcpy(data, f.data() + off_, take);
        off_ += take;
        pos += take;
        taken += take;
        if (off_ == f.size()) { bytes_ -= f.size(); q_.pop_front(); off_ = 0; }
    }
    while (pos < data_bytes && !empty()) {
        const size_t rem = data_bytes - pos;
        if (rem < 2) {             // a header never straddles two containers
            data[pos++] = 0;
            break;
        }
        if (pointer == kLinkNoPointer) pointer = static_cast<uint16_t>(pos);
        // A packet boundary: the service message goes first.
        front_is_service_ = !svc_.empty();
        if (front_is_service_) {
            q_.push_front({std::move(svc_), PacketRole::Ordinary, 0});
            svc_.clear();
        }
        mark(q_.front());
        if (q_.front().role == PacketRole::Side) --sides_;
        const auto& f = q_.front().bytes;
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
    service_out_.clear();
    superframe_ = 0;
    stats_ = LinkDepacketizerStats();
    resync_ = true;
    gap_ = true;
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

bool LinkDepacketizer::popService(LinkPacket& out) {
    if (service_out_.empty()) return false;
    out = std::move(service_out_.front());
    service_out_.pop_front();
    return true;
}

void LinkDepacketizer::dropPartial() {
    if (partial_) {
        ++stats_.partials_dropped;
        gap_ = true;
    }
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
                             (static_cast<unsigned>(len) << 2) | partial_pkt_.flags;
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
        const bool service = service_apart_ && partial_pkt_.stream == kLinkServiceStream;
        std::deque<LinkPacket>& q = service ? service_out_ : out_;
        if (!service) {
            partial_pkt_.gap_before = std::exchange(gap_, false);
            if (observer_) observer_->packet(partial_pkt_);
        }
        q.push_back(std::move(partial_pkt_));
        ++(service ? stats_.service_packets : stats_.packets);
        if (q.size() > kLinkMaxPendingPackets) {   // nobody is popping: drop the oldest, loudly
            q.pop_front();
            q.front().gap_before = true;
            ++stats_.packets_dropped_full;
        }
    } else {
        ++stats_.packet_crc_failures;
        if (observer_) observer_->gap();
        gap_ = true;
    }
    partial_pkt_ = LinkPacket();
    partial_len_ = 0;
}

void LinkDepacketizer::onLost(unsigned count) {
    if (count == 0) count = 1;
    stats_.containers_lost += count;
    if (observer_) observer_->lost(count);
    dropPartial();
    resync_ = gap_ = true;
    expect_seq_ = static_cast<uint8_t>((expect_seq_ + count) & 31u);
}

bool LinkDepacketizer::amend(const PairPacket& packet) {
    for (auto p = out_.rbegin(); p != out_.rend() && p->tag >= packet.tag; ++p) {
        if (p->tag != packet.tag) continue;
        p->role = packet.role;
        p->pair_known = packet.pair_known;
        p->pair = packet.pair;
        return true;
    }
    return false;
}

void LinkDepacketizer::onStreamBreak() {
    if (observer_) observer_->gap();
    dropPartial();
    resync_ = gap_ = true;
}

void LinkDepacketizer::parseFrom(const uint8_t* data, size_t data_bytes, size_t pos) {
    while (pos < data_bytes) {
        if (data_bytes - pos < 2) break;                 // pad byte
        const unsigned hdr = (static_cast<unsigned>(data[pos]) << 8) | data[pos + 1];
        if (hdr == 0) break;                             // padding to the end
        if ((hdr & 3u) == 3u && !layered_) {             // no role has this value
            ++stats_.bad_containers;
            if (observer_) observer_->gap();
            resync_ = gap_ = true;
            return;
        }
        const size_t len = (hdr >> 2) & 0x7FFu;
        if (len == 0) {                                  // only 0x0000 is padding
            ++stats_.bad_containers;
            if (observer_) observer_->gap();
            resync_ = gap_ = true;
            return;
        }
        const uint8_t stream = static_cast<uint8_t>((hdr >> 13) & 7u);
        pos += 2;
        const size_t total = len + kLinkPacketCrcBytes;  // data, then CRC-16
        const size_t take = std::min(total, data_bytes - pos);
        partial_pkt_.stream = stream;
        partial_pkt_.superframe = superframe_;
        partial_pkt_.flags = static_cast<uint8_t>(hdr & 3u);
        partial_pkt_.layer = layer_;
        partial_pkt_.layered = layered_;
        partial_pkt_.confidence = confidence_;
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
                                   uint16_t pointer, uint8_t seq, uint64_t superframe,
                                   float confidence) {
    superframe_ = superframe;
    confidence_ = confidence;
    ++stats_.containers;
    seq = static_cast<uint8_t>(seq & 31u);
    if (observer_) {
        // A sequence number out of step tells of containers nobody reported.
        if (have_seq_ && seq != expect_seq_) observer_->gap();
        observer_->container();
    }
    if (!resync_ && have_seq_ && seq != expect_seq_) {
        ++stats_.seq_gaps;
        dropPartial();
        resync_ = gap_ = true;
    }
    expect_seq_ = static_cast<uint8_t>((seq + 1) & 31u);
    have_seq_ = true;

    if (pointer != kLinkNoPointer && pointer >= data_bytes) {
        ++stats_.bad_containers;
        if (observer_) observer_->gap();
        dropPartial();
        resync_ = gap_ = true;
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
        partial_pkt_.confidence = std::min(partial_pkt_.confidence, confidence);
        if (partial_need_ > 0) {
            if (pointer == kLinkNoPointer) return;       // still in the same packet
            // The pointer says a header starts before this packet could end.
            ++stats_.bad_containers;
            if (observer_) observer_->gap();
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

} // namespace gw
