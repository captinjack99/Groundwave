/**
 * @file air_codeword_test.cpp
 * @brief The codeword codec of the stream air interface (air_codeword.hpp): a
 *        full words and filler against recorded fingerprints (and, while it
 *        exists, against the frame codec), shortened words and repetition
 *        cells against a step-by-step reference, the golden vectors of the
 *        tail codewords and the seeds, loopback without noise on every mode,
 *        loopback through white noise, and tests that fail on the defect they
 *        name.
 *
 * GW_AIR_CW_PRINT=1 prints the pinned values instead of checking them.
 * GW_AIR_CW_WORDS=<n> sets the words a noise case runs (default 300).
 */
#include "air_codeword.hpp"

#include "air_frame.hpp"
#include "link_frame.hpp"
#include "reed_solomon.hpp"
#include "symbol_mapper.hpp"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;
bool g_print = false;
int g_words = 300;

void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

void checkEq(uint64_t got, uint64_t want, const std::string& what) {
    if (got != want) {
        ++g_failures;
        std::printf("  FAIL: %s: got %" PRIu64 ", want %" PRIu64 "\n", what.c_str(), got, want);
    }
}

// A pinned hash: printed in print mode, compared otherwise.
void pin(const std::string& name, uint32_t got, uint32_t want) {
    if (g_print) { std::printf("PIN %s 0x%08X\n", name.c_str(), got); return; }
    if (got != want) {
        ++g_failures;
        std::printf("  FAIL: pin %s: got 0x%08X, want 0x%08X\n", name.c_str(), got, want);
    }
}

struct Rng {
    std::mt19937 gen;
    std::normal_distribution<float> nd{0.f, 1.f};
    explicit Rng(uint32_t s) : gen(s) {}
    float gauss() { return nd(gen); }
    uint32_t u32() { return static_cast<uint32_t>(gen()); }
};

unsigned getBit(const uint8_t* d, size_t i) { return (d[i >> 3] >> (7 - (i & 7))) & 1u; }
void setBit(uint8_t* d, size_t i, unsigned v) {
    const uint8_t m = static_cast<uint8_t>(1u << (7 - (i & 7)));
    if (v) d[i >> 3] |= m; else d[i >> 3] &= static_cast<uint8_t>(~m);
}

uint32_t hashBytes(const std::vector<uint8_t>& v) { return crc32(v.data(), v.size()); }

// int8 of 64 times the real part, then of the imaginary part, per cell.
uint32_t hashCells(const ComplexSample* c, size_t n) {
    std::vector<uint8_t> b;
    for (size_t i = 0; i < n; ++i) {
        const long re = std::lround(64.0 * static_cast<double>(c[i].real()));
        const long im = std::lround(64.0 * static_cast<double>(c[i].imag()));
        b.push_back(static_cast<uint8_t>(static_cast<int8_t>(std::max(-128L, std::min(127L, re)))));
        b.push_back(static_cast<uint8_t>(static_cast<int8_t>(std::max(-128L, std::min(127L, im)))));
    }
    return hashBytes(b);
}

// Checks that a section adds for itself; main runs them.
std::vector<void (*)()>& liveChecks() {
    static std::vector<void (*)()> v;
    return v;
}

// A list of values written as little-endian uint32.
uint32_t hashList(const std::vector<uint32_t>& v) {
    std::vector<uint8_t> b;
    for (uint32_t x : v)
        for (int s = 0; s < 32; s += 8) b.push_back(static_cast<uint8_t>(x >> s));
    return hashBytes(b);
}

std::vector<uint8_t> definedModes() {
    std::vector<uint8_t> v;
    for (size_t i = 0; i < kLinkModeCapacity; ++i)
        if (linkMode(static_cast<uint8_t>(i)) && airModeInfo(static_cast<uint8_t>(i)).defined)
            v.push_back(static_cast<uint8_t>(i));
    return v;
}

// Random payload, a sealed container of the shape's size.
std::vector<uint8_t> makeContainer(const AirCwShape& s, Rng& rng, uint8_t seq) {
    std::vector<uint8_t> c(static_cast<size_t>(s.container_bytes));
    for (size_t i = 2; i + 4 < c.size(); ++i) c[i] = static_cast<uint8_t>(rng.u32());
    linkContainerSeal(c.data(), c.size(), static_cast<uint16_t>(rng.u32() & 0x7FFu), seq);
    return c;
}

bool sameCells(const ComplexSample* a, const ComplexSample* b, size_t n) {
    return std::memcmp(a, b, n * sizeof(ComplexSample)) == 0;
}

// The legal shortened tail whose word has about `frac` of a full word's cells
// (the closest one the rule allows). tail != Shortened when the mode has none.
AirPeriod shortenedNear(const AirModeInfo& mi, double frac) {
    AirPeriod best;
    double best_d = 1e9;
    for (uint64_t L = 1; L < mi.C; ++L) {
        const AirPeriod p = airTailForLeftover(mi, L, true);
        if (!p.ok || p.tail != AirTail::Shortened) continue;
        const double d = std::fabs(static_cast<double>(p.C_sh) / static_cast<double>(mi.C) - frac);
        if (d < best_d) { best_d = d; best = p; }
    }
    return best;
}

// One word through the codec and white noise: true when it comes back whole.
struct Word { std::vector<uint8_t> cont; ComplexBuf cells, rep; };

Word encodeWord(AirCodewordCodec& c, const AirCwShape& s, size_t rep, Rng& rng, uint8_t f_r,
                uint16_t w) {
    Word x;
    x.cont = makeContainer(s, rng, static_cast<uint8_t>(w & 31u));
    x.cells.resize(static_cast<size_t>(s.cells));
    x.rep.resize(rep);
    if (!c.encode(s, x.cont.data(), f_r, w, x.cells.data(), rep ? x.rep.data() : nullptr, rep)) x.cells.clear();
    return x;
}

void addNoise(ComplexBuf& cells, float nv, Rng& rng) {
    const float sd = std::sqrt(nv / 2.f);
    for (auto& v : cells) v += ComplexSample(sd * rng.gauss(), sd * rng.gauss());
}

bool decodesWhole(AirCodewordCodec& c, const AirCwShape& s, const Word& x, const ComplexBuf& cells,
                  const std::vector<float>& nv, const ComplexBuf& rep, const std::vector<float>& rnv,
                  size_t rep_used, uint8_t f_r, uint16_t w, AirCwDecodeResult* res_out = nullptr) {
    std::vector<uint8_t> out(static_cast<size_t>(s.container_bytes));
    const AirCwDecodeResult r = c.decode(s, cells.data(), nv.data(), rep_used ? rep.data() : nullptr,
                                         rep_used ? rnv.data() : nullptr, rep_used, f_r, w, out.data());
    if (res_out) *res_out = r;
    uint16_t ptr = 0; uint8_t seq = 0;
    return r.outer_ok && linkContainerOpen(out.data(), out.size(), ptr, seq) && out == x.cont;
}

struct RunStat { int words = 0; int fails = 0; };

// `words` words through white noise at `snr_db` (Es/N0 a cell); the
// repetition cells, when `rep` > 0, are used when `use_rep`.
RunStat runWords(AirCodewordCodec& c, const AirCwShape& s, size_t rep, bool use_rep, double snr_db,
                 int words, Rng& rng) {
    RunStat st;
    const float nv = static_cast<float>(std::pow(10.0, -snr_db / 10.0));
    for (int i = 0; i < words; ++i) {
        const uint16_t w = static_cast<uint16_t>(i);
        Word x = encodeWord(c, s, rep, rng, 0, w);
        ComplexBuf cells = x.cells, rp = x.rep;
        addNoise(cells, nv, rng);
        addNoise(rp, nv, rng);
        const std::vector<float> nvv(cells.size(), nv), rnv(rp.size(), nv);
        ++st.words;
        if (!decodesWhole(c, s, x, cells, nvv, rp, rnv, use_rep ? rep : 0, 0, w)) ++st.fails;
    }
    return st;
}

// -------------------------------------------------------------------------
// The reference: the word built step by step from the layers, bit by bit.
// -------------------------------------------------------------------------
struct Ref {
    std::vector<uint8_t> sealed, scrambled, block, info, cw, sent;
    std::vector<uint32_t> perm;
    ComplexBuf cells;
    size_t n_t = 0;
};

Ref refWord(uint8_t mode, uint64_t delta, const std::vector<uint8_t>& sealed, uint8_t f_r, uint16_t w) {
    Ref r;
    const LinkMode& lm = *linkMode(mode);
    const AirModeInfo mi = airModeInfo(mode);
    const size_t k = static_cast<size_t>(mi.k), p0 = static_cast<size_t>(mi.p0);
    const size_t n = static_cast<size_t>(mi.n_tx), d = static_cast<size_t>(delta);
    const size_t blk = k / 8 - d / 8;
    const RSOuterPlan rs = planRSOuter(blk, lm.rs_outer);
    r.sealed = sealed;
    r.scrambled = sealed;
    linkScramble(r.scrambled.data(), r.scrambled.size(), f_r, w);
    std::vector<uint8_t> block(std::max(rs.block_bytes, blk) + 1, 0);
    std::memcpy(block.data(), r.scrambled.data(), r.scrambled.size());
    ReedSolomon rsc;
    rsOuterEncode(rsc, rs, block.data());
    r.block.assign(block.begin(), block.begin() + static_cast<std::ptrdiff_t>(blk));
    r.info.assign((k + 7) / 8 + 1, 0);
    for (size_t b = 0; b < blk * 8; ++b)
        setBit(r.info.data(), b < p0 ? b : b + d, getBit(r.block.data(), b));
    LDPCEncoder enc(lm.rate, lm.block, lm.construction);
    r.cw.assign(enc.codewordBytes() + 1, 0);
    enc.encode(r.info.data(), r.cw.data());
    r.n_t = n - d;
    r.perm = d == 0 ? linkModeBitPermutation(mode, kAirDefaultInterleaverSeed)
                    : linkPermutation(r.n_t, mix32(kAirDefaultInterleaverSeed,
                                                   static_cast<uint32_t>(r.n_t), 0xB175u));
    r.sent.assign((r.n_t + 7) / 8 + 1, 0);
    for (size_t i = 0; i < r.n_t; ++i) setBit(r.sent.data(), i, getBit(r.cw.data(), d + r.perm[i]));
    SymbolMapper map(lm.mod);
    ComplexBuf one;
    map.mapBytes(r.sent.data(), r.n_t, one);
    for (size_t c = 0; c < mi.r; ++c) r.cells.insert(r.cells.end(), one.begin(), one.end());
    return r;
}

// The repetition cells of a word whose transmitted bits are t = cw[delta ..).
ComplexBuf refRepetition(uint8_t mode, const Ref& ref, uint64_t delta, size_t count) {
    const AirModeInfo mi = airModeInfo(mode);
    const size_t n_t = ref.n_t;
    const size_t k_t = static_cast<size_t>(mi.k - mi.p0 - delta);
    std::vector<uint8_t> bits((count * mi.bps + 7) / 8 + 1, 0);
    for (size_t i = 0; i < count * mi.bps; ++i)
        setBit(bits.data(), i, getBit(ref.cw.data(), static_cast<size_t>(delta) + (k_t + i) % n_t));
    SymbolMapper map(linkMode(mode)->mod);
    ComplexBuf out;
    map.mapBytes(bits.data(), count * mi.bps, out);
    return out;
}

// =========================================================================
// 1. Full words and filler against recorded fingerprints
//
// A fingerprint is a CRC-32 over constellation point indices (16 bits each,
// little-endian), so it does not depend on how a platform rounds a float. The
// containers come from the packetizer with a fixed seed, the frame counter is
// 37, and the words are numbered from 0.
// =========================================================================
constexpr uint8_t kRecordedCounter = 37;

void pushPackets(LinkPacketizer& p, Rng& rng) {
    const size_t lens[] = {20, 300, 7, 90};
    for (size_t len : lens) {
        std::vector<uint8_t> d(len);
        for (auto& b : d) b = static_cast<uint8_t>(rng.u32());
        p.push(static_cast<uint8_t>(len & 3u), d.data(), len);
    }
}

// Appends the index of the constellation point of every cell; false when a
// cell is not a point of the constellation.
bool pointIndices(Modulation mod, const ComplexSample* cells, size_t n, std::vector<uint8_t>& out) {
    const SymbolMapper map(mod);
    const size_t bps = bitsPerSymbol(mod);
    ComplexBuf points, one;
    for (size_t v = 0; v < (size_t(1) << bps); ++v) {
        const uint32_t x = static_cast<uint32_t>(v) << (16 - bps);
        const uint8_t packed[2] = {static_cast<uint8_t>(x >> 8), static_cast<uint8_t>(x)};
        map.mapBytes(packed, bps, one);
        points.push_back(one.at(0));
    }
    bool all = true;
    for (size_t i = 0; i < n; ++i) {
        size_t best = 0;
        for (size_t v = 1; v < points.size(); ++v)
            if (std::norm(cells[i] - points[v]) < std::norm(cells[i] - points[best])) best = v;
        all = all && std::norm(cells[i] - points[best]) < 1e-9f;
        out.push_back(static_cast<uint8_t>(best));
        out.push_back(static_cast<uint8_t>(best >> 8));
    }
    return all;
}

struct WordFingerprint {
    uint8_t  mode;
    uint32_t words, cells, container_bytes, payload_bytes, cells_crc, filler_cells, filler_crc;
};

const WordFingerprint kRecordedWords[] = {
    {0, 2, 8640, 119, 113, 0x3A80D41Eu, 0, 0x00000000u},
    {1, 2, 4320, 119, 113, 0x246F67D9u, 0, 0x00000000u},
    {2, 2, 4320, 119, 113, 0x816670E7u, 0, 0x00000000u},
    {3, 2, 2160, 119, 113, 0x7BD13A24u, 32, 0xCEB2F421u},
    {4, 2, 2160, 119, 113, 0xA024FA15u, 32, 0xCEB2F421u},
    {5, 2, 2250, 152, 146, 0xB878FA38u, 44, 0x8B74241Bu},
    {6, 2, 2160, 164, 158, 0xAC42EC65u, 32, 0xCEB2F421u},
    {7, 2, 2160, 186, 180, 0x528B598Eu, 32, 0xCEB2F421u},
    {8, 2, 1080, 119, 113, 0xD3356137u, 16, 0x131D8BBCu},
    {9, 2, 1125, 152, 146, 0xED8C9A1Eu, 54, 0x919FC1CCu},
    {10, 2, 1080, 164, 158, 0xBCEBCBB0u, 16, 0x131D8BBCu},
    {11, 2, 1080, 186, 180, 0xF28494A0u, 16, 0x131D8BBCu},
    {12, 2, 540, 119, 113, 0x57072417u, 8, 0xEDCAE438u},
    {13, 2, 563, 152, 146, 0xC8944374u, 26, 0x078790A6u},
    {14, 2, 540, 164, 158, 0x247DFF00u, 8, 0xEDCAE438u},
    {15, 2, 540, 186, 180, 0x6319712Au, 8, 0xEDCAE438u},
    {16, 2, 563, 209, 203, 0xBC42F1A7u, 26, 0x078790A6u},
    {17, 2, 540, 209, 203, 0xC09A3565u, 8, 0xEDCAE438u},
    {18, 2, 360, 119, 113, 0x30BDD03Au, 48, 0x8028390Cu},
    {19, 2, 375, 152, 146, 0xDB1B23F1u, 18, 0x54986B4Fu},
    {20, 2, 360, 164, 158, 0x8F1023D0u, 48, 0x8028390Cu},
    {21, 2, 360, 186, 180, 0x788A61EFu, 48, 0x8028390Cu},
    {22, 2, 375, 209, 203, 0xC8791BE0u, 18, 0x54986B4Fu},
    {23, 2, 360, 209, 203, 0xED976B04u, 48, 0x8028390Cu},
    {24, 2, 405, 238, 232, 0xDFBEBDA5u, 22, 0x939CE9E8u},
    {25, 2, 450, 271, 265, 0xAF86966Bu, 60, 0xCFB0C67Fu},
    {26, 2, 270, 164, 158, 0x7C72C91Fu, 36, 0x4FFF06A5u},
    {27, 2, 270, 186, 180, 0xF6CFAB50u, 36, 0x4FFF06A5u},
    {28, 2, 282, 209, 203, 0xD3314AC2u, 12, 0xE7ED58E7u},
    {29, 2, 270, 209, 203, 0x539C96AEu, 36, 0x4FFF06A5u},
    {30, 2, 304, 238, 232, 0x78A7FEF1u, 32, 0xCEB2F421u},
    {31, 2, 338, 271, 265, 0x1A892D78u, 28, 0x7AA1F7C7u},
    {32, 2, 216, 164, 158, 0x2C4582BDu, 16, 0x131D8BBCu},
    {33, 2, 216, 186, 180, 0x85322DEAu, 16, 0x131D8BBCu},
    {34, 2, 225, 209, 203, 0xC04D25A6u, 62, 0x903C02FEu},
    {35, 2, 216, 209, 203, 0x825E3BF8u, 16, 0x131D8BBCu},
    {36, 2, 243, 238, 232, 0x5F1B3EDCu, 26, 0x078790A6u},
    {37, 2, 270, 271, 265, 0x45D9D8D0u, 36, 0x4FFF06A5u},
    {38, 2, 180, 164, 158, 0xBF7F4DE1u, 24, 0xC79FFF38u},
    {39, 2, 180, 186, 180, 0x5C6CB3ADu, 24, 0xC79FFF38u},
    {40, 2, 188, 209, 203, 0x97216A47u, 8, 0xEDCAE438u},
    {41, 2, 180, 209, 203, 0x65608BF7u, 24, 0xC79FFF38u},
    {42, 2, 203, 238, 232, 0x2A9BC4E2u, 42, 0x82D6CD8Au},
    {43, 2, 225, 271, 265, 0x039CE4CAu, 62, 0x903C02FEu},
    {48, 2, 2112, 66, 60, 0xC5345149u, 0, 0x00000000u},
    {49, 2, 1056, 66, 60, 0x21DE46C9u, 0, 0x00000000u},
    {50, 2, 2160, 90, 84, 0xFCD58CF4u, 32, 0xCEB2F421u},
    {51, 2, 1080, 90, 84, 0x26DA9FD3u, 16, 0x131D8BBCu},
};

void testRecordedWords() {
    std::printf("=== 1: full words and filler against the recorded fingerprints ===\n");
    std::vector<uint8_t> seen;
    for (const WordFingerprint& t : kRecordedWords) {
        const std::string who = "mode " + std::to_string(t.mode);
        seen.push_back(t.mode);
        Rng rng(1000u + t.mode);
        LinkPacketizer pz;
        pushPackets(pz, rng);
        AirCodewordCodec codec(t.mode);
        check(codec.ok(), who + ": codec built");
        const AirCwShape s = codec.shape(0);
        checkEq(s.cells, t.cells, who + ": cells a word");
        checkEq(s.container_bytes, t.container_bytes, who + ": container bytes");
        checkEq(s.payload_bytes, t.payload_bytes, who + ": payload bytes");
        checkEq(codec.info().B_full, t.payload_bytes, who + ": B_full");
        std::vector<uint8_t> idx;
        ComplexBuf cells(static_cast<size_t>(s.cells));
        bool ok = true;
        for (size_t w = 0; w < t.words; ++w) {
            std::vector<uint8_t> cont(static_cast<size_t>(s.container_bytes), 0);
            uint16_t pointer = kLinkNoPointer;
            pz.fillContainer(cont.data() + 2, cont.size() - kLinkContainerOverhead, pointer);
            linkContainerSeal(cont.data(), cont.size(), pointer, static_cast<uint8_t>(w & 31u));
            ok = codec.encode(s, cont.data(), kRecordedCounter, static_cast<uint16_t>(w), cells.data()) && ok;
            ok = pointIndices(linkMode(t.mode)->mod, cells.data(), cells.size(), idx) && ok;
        }
        check(ok, who + ": words encoded onto constellation points");
        checkEq(hashBytes(idx), t.cells_crc, who + ": fingerprint of the cells");
        ComplexBuf fill;
        airFillerCells(kRecordedCounter, 0, t.filler_cells, fill);
        std::vector<uint8_t> fidx;
        check(pointIndices(Modulation::QPSK, fill.data(), fill.size(), fidx), who + ": filler is QPSK");
        checkEq(hashBytes(fidx), t.filler_crc, who + ": fingerprint of the filler");
    }
    check(seen == definedModes(), "one fingerprint for every defined mode");
}

// =========================================================================
// 2. Shapes and the period rule agree
// =========================================================================
void testShapes() {
    std::printf("=== 2: shapes ===\n");
    AirCodewordCodec c48(48), c12(12);
    check(c48.ok() && c12.ok(), "codecs for modes 48 and 12");
    AirCodewordCodec bad(47);
    check(!bad.ok(), "an undefined mode has no codec");
    AirCwShape s = c48.shape(392);
    check(s.ok, "mode 48, Delta 392");
    checkEq(s.n_t, 1720, "mode 48 Delta 392: n_sh");
    checkEq(s.payload_bytes, 11, "mode 48 Delta 392: B_sh");
    checkEq(s.k_t, 136, "mode 48 Delta 392: k_t");
    check(!c48.shape(7).ok, "Delta not a multiple of 8 is refused");
    check(!c48.shape(536).ok, "Delta above k - p0 is refused");
    check(!c48.shape(520).ok, "mode 48 Delta 520: no room for a container");
    check(!c12.shape(1080).ok, "mode 12: no room for a container");
    const AirModeInfo m50 = airModeInfo(50);
    check(m50.p0 > 0, "mode 50 punctures leading information bits");
    check(!AirCodewordCodec(50).shape(m50.k - m50.p0 + 8).ok, "mode 50: Delta above k - p0 refused");
    // The tail of every legal leftover of every mode agrees with the period rule.
    int checked = 0;
    for (uint8_t mode : definedModes()) {
        AirCodewordCodec c(mode);
        const AirModeInfo mi = airModeInfo(mode);
        for (uint64_t L = 1; L < mi.C; L += 1 + mi.C / 61) {
            const AirPeriod p = airTailForLeftover(mi, L, true);
            if (!p.ok || p.tail != AirTail::Shortened) continue;
            const AirCwShape t = c.shapeOfTail(p);
            if (!t.ok) check(false, "mode " + std::to_string(mode) + " L " + std::to_string(L) + ": " + t.reason);
            ++checked;
        }
    }
    check(checked > 100, "shortened tails were checked");
}

// =========================================================================
// 3. Golden vectors 9, 10, 11, 12
// =========================================================================
std::vector<uint8_t> modContainer(const AirCwShape& s) {
    std::vector<uint8_t> c(static_cast<size_t>(s.container_bytes), 0);
    for (size_t i = 0; i < static_cast<size_t>(s.payload_bytes); ++i) c[2 + i] = static_cast<uint8_t>(i % 251u);
    linkContainerSeal(c.data(), c.size(), 0, 0);
    return c;
}

void vector9(const char* name, uint64_t N, uint64_t want_F, uint64_t want_delta, uint64_t want_nsh,
             uint64_t want_csh, uint64_t want_bsh, uint32_t pins[6]) {
    std::printf("  vector 9, %s\n", name);
    const AirModeInfo mi = airModeInfo(12);
    const AirPeriod p = airPeriod(mi, N);
    checkEq(p.F, want_F, std::string(name) + ": F");
    check(p.tail == AirTail::Shortened, std::string(name) + ": tail is a shortened word");
    checkEq(p.Delta, want_delta, std::string(name) + ": Delta");
    checkEq(p.n_sh, want_nsh, std::string(name) + ": n_sh");
    checkEq(p.C_sh, want_csh, std::string(name) + ": C_sh");
    checkEq(p.B_sh, want_bsh, std::string(name) + ": B_sh");
    AirCodewordCodec codec(12);
    const AirCwShape s = codec.shapeOfTail(p);
    check(s.ok, std::string(name) + ": shape of the tail");
    checkEq(s.container_bytes, want_bsh + 6, std::string(name) + ": container size B_sh + 6");
    const uint16_t w = static_cast<uint16_t>(p.F);
    const std::vector<uint8_t> sealed = modContainer(s);
    const Ref ref = refWord(12, p.Delta, sealed, 0, w);
    checkEq(ref.block.size(), 135 - p.Delta / 8, std::string(name) + ": RS block bytes");
    bool zeros = true;
    for (size_t b = 0; b < p.Delta; ++b) zeros = zeros && getBit(ref.info.data(), b) == 0;
    check(zeros, std::string(name) + ": the first Delta information bits are zero");
    std::vector<uint8_t> info135(ref.info.begin(), ref.info.begin() + 135);
    std::vector<uint8_t> sent(ref.sent.begin(), ref.sent.begin() + static_cast<std::ptrdiff_t>((p.n_sh + 7) / 8));
    ComplexBuf cells(static_cast<size_t>(s.cells));
    check(codec.encode(s, sealed.data(), 0, w, cells.data()), std::string(name) + ": encode");
    check(sameCells(cells.data(), ref.cells.data(), cells.size()), std::string(name) + ": cells equal the reference");
    // The CRC-32 of a container that ends in its own big-endian CRC-32 is a constant:
    // the trailer value is what tells containers apart.
    const size_t sl = ref.sealed.size();
    pin(std::string(name) + " sealed trailer",
        (static_cast<uint32_t>(ref.sealed[sl - 4]) << 24) | (static_cast<uint32_t>(ref.sealed[sl - 3]) << 16) |
        (static_cast<uint32_t>(ref.sealed[sl - 2]) << 8) | ref.sealed[sl - 1], pins[0]);
    pin(std::string(name) + " scrambled", hashBytes(ref.scrambled), pins[1]);
    pin(std::string(name) + " rs block", hashBytes(ref.block), pins[2]);
    pin(std::string(name) + " info", hashBytes(info135), pins[3]);
    pin(std::string(name) + " sent bits", hashBytes(sent), pins[4]);
    pin(std::string(name) + " cells", hashCells(cells.data(), cells.size()), pins[5]);
    // Decode with no noise: the packet comes back.
    const std::vector<float> nv(cells.size(), 0.01f);
    Word x; x.cont = sealed;
    AirCwDecodeResult r;
    check(decodesWhole(codec, s, x, cells, nv, {}, {}, 0, 0, w, &r), std::string(name) + ": decodes at no noise");
    check(r.converged, std::string(name) + ": decoder converged");
}

void testVectors9to12() {
    std::printf("=== 3: golden vectors 9 to 12 ===\n");
    // default plan: S 17, D 197; FFT 64: S 59, D 45
    checkEq(64ull * 17 * 197, 214336, "default plan superframe cells");
    checkEq(64ull * 59 * 45, 169920, "FFT 64 superframe cells");
    uint32_t pa[6] = {0xBB4C4E88u, 0x89933654u, 0x8B205F04u, 0xE7595A3Eu, 0xDEF9C1ECu, 0x8ECE940Eu};
    uint32_t pb[6] = {0xAB8626D9u, 0x9E03BBE7u, 0x2305B99Fu, 0xE2EC2E20u, 0xC2C15E07u, 0xEC91F469u};
    vector9("default plan mode 12", 214336, 396, 176, 1984, 496, 91, pa);
    vector9("FFT 64 mode 12", 169920, 314, 720, 1440, 360, 23, pb);

    // Vector 10: repetition tail, default plan mode 48.
    std::printf("  vector 10\n");
    {
        const AirModeInfo mi = airModeInfo(48);
        const AirPeriod p = airPeriod(mi, 214336);
        checkEq(p.F, 101, "v10: F");
        check(p.tail == AirTail::Repeat, "v10: repetition tail");
        checkEq(p.repetition_cells, 1024, "v10: repetition cells");
        AirCodewordCodec codec(48);
        const AirCwShape s = codec.shape(0);
        Rng rng(77);
        const std::vector<uint8_t> sealed = makeContainer(s, rng, 100 & 31);
        const Ref ref = refWord(48, 0, sealed, 0, 100);
        ComplexBuf cells(static_cast<size_t>(s.cells)), rep(1024);
        check(codec.encode(s, sealed.data(), 0, 100, cells.data(), rep.data(), 1024), "v10: encode");
        check(sameCells(cells.data(), ref.cells.data(), cells.size()), "v10: word cells equal the reference");
        std::vector<uint32_t> idx;
        for (size_t i = 0; i < 1024; ++i) idx.push_back(static_cast<uint32_t>((528 + i) % 2112));
        checkEq(idx.front(), 528, "v10: first index"); checkEq(idx.back(), 1551, "v10: last index");
        pin("v10 index list", hashList(idx), 0x8DE947ECu);
        const ComplexBuf want = refRepetition(48, ref, 0, 1024);
        check(sameCells(rep.data(), want.data(), 1024), "v10: repetition cells equal the reference");
        // Cell i carries transmitted bit 528 + i: BPSK of the bit.
        bool bits = true;
        for (size_t i = 0; i < 1024; ++i) {
            const unsigned b = getBit(ref.cw.data(), 528 + i);
            bits = bits && ((rep[i].real() < 0.f) == (b == 1u));
        }
        check(bits, "v10: repetition cell i carries codeword bit 528 + i");
        pin("v10 cells", hashCells(rep.data(), rep.size()), 0xCCD028FAu);
        const std::vector<float> nv(cells.size(), 0.01f), rnv(1024, 0.01f);
        Word x; x.cont = sealed;
        check(decodesWhole(codec, s, x, cells, nv, rep, rnv, 1024, 0, 100), "v10: decodes at no noise with the tail");
        // The gain at the loss point is measured in the noise test below.
    }

    // Vector 11: shortened word with one repetition cell, stage a, SSB mode 12.
    std::printf("  vector 11\n");
    {
        const AirModeInfo mi = airModeInfo(12);
        const AirPeriod p = airPeriod(mi, 41ull * 65);
        checkEq(p.F, 4, "v11: F"); checkEq(p.Delta, 144, "v11: Delta"); checkEq(p.n_sh, 2016, "v11: n_sh");
        checkEq(p.C_sh, 504, "v11: C_sh"); checkEq(p.repetition_cells, 1, "v11: repetition cells");
        checkEq(p.B_sh, 95, "v11: B_sh");
        AirCodewordCodec codec(12);
        const AirCwShape s = codec.shapeOfTail(p);
        check(s.ok, "v11: shape");
        checkEq(s.k_t, 1080 - 144, "v11: k_t");
        Rng rng(78);
        const std::vector<uint8_t> sealed = makeContainer(s, rng, 4);
        const Ref ref = refWord(12, 144, sealed, 0, 4);
        ComplexBuf cells(static_cast<size_t>(s.cells)), rep(1);
        check(codec.encode(s, sealed.data(), 0, 4, cells.data(), rep.data(), 1), "v11: encode");
        check(sameCells(cells.data(), ref.cells.data(), cells.size()), "v11: word cells equal the reference");
        // The repetition cell carries t[k_t .. k_t + 3] = codeword bits 144 + 936 .. : 16-QAM of those four bits.
        uint8_t four = 0;
        for (size_t i = 0; i < 4; ++i) four = static_cast<uint8_t>((four << 1) | getBit(ref.cw.data(), 144 + 936 + i));
        const uint8_t packed = static_cast<uint8_t>(four << 4);
        ComplexBuf one;
        SymbolMapper(Modulation::QAM16).mapBytes(&packed, 4, one);
        check(sameCells(rep.data(), one.data(), 1), "v11: the repetition cell carries t[k_t .. k_t + 3]");
        pin("v11 cells", hashCells(cells.data(), cells.size()), 0xFA60A036u);
        pin("v11 rep cell", hashCells(rep.data(), 1), 0x1EA0C6C5u);
        const std::vector<float> nv(cells.size(), 0.01f), rnv(1, 0.01f);
        Word x; x.cont = sealed;
        check(decodesWhole(codec, s, x, cells, nv, rep, rnv, 1, 0, 4), "v11: decodes at no noise with the cell");
    }

    // Vector 12: seeds and the filler sequence.
    std::printf("  vector 12\n");
    {
        const uint16_t a = linkScramblerSeed(0, 0), b = linkScramblerSeed(0, 1);
        const uint16_t c = linkScramblerSeed(0, 396), d = linkScramblerSeed(10, 15);
        if (g_print) std::printf("PIN seeds %u %u %u %u\n", a, b, c, d);
        else {
            checkEq(a, 30277, "seed (0, 0)"); checkEq(b, 5504, "seed (0, 1)");
            checkEq(c, 32262, "seed (0, 396)"); checkEq(d, 29432, "seed (10, 15)");
        }
        check(a != b && a != c && b != c && a != d && a != 0 && b != 0 && c != 0 && d != 0, "seeds are distinct and nonzero");
        check(a <= 0x7FFF && b <= 0x7FFF && c <= 0x7FFF && d <= 0x7FFF, "seeds are 15 bit");
        // The filler's first 8 cells for f = 10: QPSK, two bits a cell from the generator.
        ComplexBuf f8;
        airFillerCells(10, 0, 8, f8);
        uint32_t signs = 0;
        for (size_t i = 0; i < 8; ++i) {
            signs = (signs << 2) | (f8[i].real() < 0.f ? 2u : 0u) | (f8[i].imag() < 0.f ? 1u : 0u);
        }
        if (g_print) std::printf("PIN filler signs 0x%04X\n", signs);
        else checkEq(signs, 0x99D9, "filler cells 0..7 for f = 10 (sign pattern)");
        ComplexBuf f4;
        airFillerCells(10, 3, 4, f4);
        check(sameCells(f4.data(), f8.data() + 3, 4), "filler cells 3..6 are cells 3..6 of the sequence");
        check(airFillerCell(10, 5) == f8[5], "single filler cell 5");
        // The cells of another counter differ.
        ComplexBuf g8;
        airFillerCells(11, 0, 8, g8);
        check(!sameCells(g8.data(), f8.data(), 8), "the filler of another counter differs");
    }
}

// =========================================================================
// 4. Loopback without noise, every mode
// =========================================================================
void testLoopbackNoNoise() {
    std::printf("=== 4: loopback without noise ===\n");
    int words = 0, shorts = 0, reps = 0;
    for (uint8_t mode : definedModes()) {
        AirCodewordCodec codec(mode);
        const AirModeInfo mi = airModeInfo(mode);
        Rng rng(9000u + mode);
        std::vector<std::pair<AirCwShape, size_t>> cases;   // shape, repetition cells
        const AirCwShape full = codec.shape(0);
        cases.emplace_back(full, 0);
        cases.emplace_back(full, 1);
        cases.emplace_back(full, static_cast<size_t>(std::max<uint64_t>(1, mi.C / 3)));
        cases.emplace_back(full, static_cast<size_t>(mi.C - 1));
        uint64_t last_delta = ~0ull;
        for (double f : {0.25, 0.5, 0.75}) {
            const AirPeriod p = shortenedNear(mi, f);
            if (p.tail != AirTail::Shortened || p.Delta == last_delta) continue;
            last_delta = p.Delta;
            const AirCwShape s = codec.shapeOfTail(p);
            check(s.ok, "mode " + std::to_string(mode) + ": shortened shape");
            cases.emplace_back(s, 0);
            cases.emplace_back(s, static_cast<size_t>(p.repetition_cells));
            cases.emplace_back(s, 3);
            ++shorts;
        }
        for (const auto& cs : cases) {
            const AirCwShape& s = cs.first;
            if (!s.ok) continue;
            const uint16_t w = static_cast<uint16_t>(17 + words);
            Word x = encodeWord(codec, s, cs.second, rng, static_cast<uint8_t>(words & 63), w);
            const std::vector<float> nv(x.cells.size(), 0.02f), rnv(x.rep.size(), 0.02f);
            AirCwDecodeResult r;
            const bool ok = decodesWhole(codec, s, x, x.cells, nv, x.rep, rnv, cs.second,
                                         static_cast<uint8_t>(words & 63), w, &r);
            check(ok && r.converged, "mode " + std::to_string(mode) + " Delta " + std::to_string(s.Delta) +
                                         " rep " + std::to_string(cs.second) + ": returns exactly");
            ++words;
            if (cs.second) ++reps;
        }
    }
    std::printf("  %d words (%d shortened shapes, %d with repetition cells)\n", words, shorts, reps);
}

// =========================================================================
// 5. Loopback through white noise
// =========================================================================
void testNoise() {
    std::printf("=== 5: loopback through white noise (%d words a case) ===\n", g_words);
    const uint8_t modes[] = {48, 12, 50, 26, 0, 8, 11, 25};
    for (uint8_t mode : modes) {
        AirCodewordCodec codec(mode);
        const AirModeInfo mi = airModeInfo(mode);
        const double loss = static_cast<double>(linkModeLossPointDb(mode));
        const AirPeriod p = shortenedNear(mi, 0.5);
        check(p.tail == AirTail::Shortened, "mode " + std::to_string(mode) + ": has a legal shortened word");
        const AirCwShape sh = codec.shapeOfTail(p);
        const AirCwShape full = codec.shape(0);
        Rng r1(300u + mode), r2(400u + mode), r3(500u + mode), r4(600u + mode);
        const RunStat f1 = runWords(codec, full, 0, false, loss + 1.0, g_words, r1);
        const RunStat s1 = runWords(codec, sh, 0, false, loss + 1.0, g_words, r2);
        // The stress point: the first point 0.25 dB below the loss point at which
        // a pilot run loses at least a quarter of the full words (at most 8 dB below).
        double stress = loss;
        {
            Rng rp(900u + mode);
            while (stress > loss - 8.0) {
                const RunStat pr = runWords(codec, full, 0, false, stress, 40, rp);
                if (pr.fails * 4 >= pr.words) break;
                stress -= 0.25;
            }
        }
        const RunStat f2 = runWords(codec, full, 0, false, stress, g_words, r3);
        const RunStat s2 = runWords(codec, sh, 0, false, stress, g_words, r4);
        std::printf("  mode %2u (loss point %.2f dB, shortened word %.0f %% of the cells, Delta %" PRIu64 "): "
                    "at +1 dB full %d / %d failed, shortened %d / %d; at %+.2f dB full %d / %d, shortened %d / %d\n",
                    static_cast<unsigned>(mode), loss, 100.0 * static_cast<double>(p.C_sh) / static_cast<double>(mi.C),
                    p.Delta, f1.fails, f1.words, s1.fails, s1.words, stress - loss, f2.fails, f2.words, s2.fails, s2.words);
        check(s1.fails <= f1.fails, "mode " + std::to_string(mode) + " at +1 dB: shortened decodes in at least as large a share");
        check(f2.fails * 10 >= f2.words, "mode " + std::to_string(mode) + ": the stress point loses full words");
        check(s2.fails <= f2.fails, "mode " + std::to_string(mode) + " at the stress point: shortened decodes in at least as large a share");
    }
    // The repetition tail of vector 10 at the mode 48 loss point.
    {
        AirCodewordCodec codec(48);
        const AirCwShape s = codec.shape(0);
        const double loss = static_cast<double>(linkModeLossPointDb(48));
        for (double off : {0.0, -1.0, -2.0}) {
            Rng ra(700), rb(700);
            const RunStat without = runWords(codec, s, 1024, false, loss + off, g_words, ra);
            const RunStat with = runWords(codec, s, 1024, true, loss + off, g_words, rb);
            std::printf("  mode 48 repetition tail of 1024 cells at the loss point %+.1f dB: failed without %d / %d, with %d / %d\n",
                        off, without.fails, without.words, with.fails, with.words);
            check(with.fails <= without.fails, "repetition tail does not raise the failure share");
            if (off == -2.0) check(with.fails < without.fails, "repetition tail lowers the failure share (loss point -2 dB)");
        }
    }
}

// =========================================================================
// 6. Tests that fail on the defect they name
// =========================================================================
void testDefects() {
    std::printf("=== 6: defects ===\n");
    // Scrambler index: a word decoded with another index or counter does not open;
    // the same cells with the right ones do.
    {
        AirCodewordCodec codec(12);
        const AirCwShape s = codec.shape(0);
        Rng rng(1);
        Word x = encodeWord(codec, s, 0, rng, 5, 396);
        const std::vector<float> nv(x.cells.size(), 0.02f);
        check(decodesWhole(codec, s, x, x.cells, nv, {}, {}, 0, 5, 396), "scrambler: the right (f_r, w) opens");
        check(!decodesWhole(codec, s, x, x.cells, nv, {}, {}, 0, 5, 395), "scrambler: another w does not open");
        check(!decodesWhole(codec, s, x, x.cells, nv, {}, {}, 0, 6, 396), "scrambler: another f_r does not open");
        Word y = x;
        codec.encode(s, x.cont.data(), 5, 397, y.cells.data());
        check(!sameCells(x.cells.data(), y.cells.data(), x.cells.size()), "scrambler: the index changes the cells");
        // The index is the one the seed function names: the reference with seed (5, 396) matches.
        const Ref ref = refWord(12, 0, x.cont, 5, 396);
        check(sameCells(ref.cells.data(), x.cells.data(), x.cells.size()), "scrambler: cells equal the reference at (5, 396)");
        const Ref bad = refWord(12, 0, x.cont, 5, 395);
        check(!sameCells(bad.cells.data(), x.cells.data(), x.cells.size()), "scrambler: the reference at (5, 395) differs");
    }
    // Repetition LLRs go to the bits the cells repeat: mode 48 with the cells of
    // codeword bits [0, 316) and [528, 2112) erased leaves 212 bits, too few for
    // 528 information bits; only the repetition cells (bits 528 .. 2111, 0 .. 315)
    // can bring the word back.
    {
        AirCodewordCodec codec(48);
        const AirCwShape s = codec.shape(0);
        const std::vector<uint32_t> perm = linkModeBitPermutation(48, kAirDefaultInterleaverSeed);
        Rng rng(2);
        const size_t E = 1900;
        Word x = encodeWord(codec, s, E, rng, 0, 9);
        std::vector<float> nv(x.cells.size(), 0.02f);
        const std::vector<float> rnv(E, 0.02f);
        size_t erased = 0;
        for (size_t i = 0; i < nv.size(); ++i) {
            const uint32_t bit = perm[i];
            if (bit < 316 || bit >= 528) { nv[i] = std::nanf(""); ++erased; }
        }
        check(erased == 2112 - 212, "repetition: erased the cells of 1900 bits");
        check(!decodesWhole(codec, s, x, x.cells, nv, x.rep, rnv, 0, 0, 9), "repetition: without the cells the word is lost");
        check(decodesWhole(codec, s, x, x.cells, nv, x.rep, rnv, E, 0, 9), "repetition: the cells restore the bits they repeat");
    }
    // Shortened bits are known zeros: mode 12 shortened by 808, 60 % of the cells
    // erased. 541 bits remain for 272 unknown information bits; with the dropped
    // bits left unknown the 1080-bit information vector is underdetermined.
    {
        AirCodewordCodec codec(12);
        const AirCwShape s = codec.shape(808);
        check(s.ok, "known zeros: shape");
        Rng rng(3);
        Word x = encodeWord(codec, s, 0, rng, 0, 31);
        std::vector<float> nv(x.cells.size(), 0.01f);
        std::vector<size_t> ids(nv.size());
        for (size_t i = 0; i < ids.size(); ++i) ids[i] = i;
        std::shuffle(ids.begin(), ids.end(), rng.gen);
        const size_t cut = ids.size() * 6 / 10;
        for (size_t i = 0; i < cut; ++i) nv[ids[i]] = std::nanf("");
        check(decodesWhole(codec, s, x, x.cells, nv, {}, {}, 0, 0, 31), "known zeros: the shortened word decodes with 60 % of its cells erased");
        // The control: the same cells decoded with the dropped bits unknown.
        const Ref ref = refWord(12, 808, x.cont, 0, 31);
        SymbolMapper map(Modulation::QAM16);
        ComplexBuf y = x.cells;
        std::vector<float> nvs = nv;
        for (size_t i = 0; i < y.size(); ++i) linkSanitizeCell(y[i], nvs[i]);
        std::vector<float> llr;
        map.demapSoftPWL(y, nvs, llr);
        std::vector<float> tx(2160, 0.f);
        for (size_t i = 0; i < ref.n_t; ++i) tx[808 + ref.perm[i]] = llr[i];
        LDPCDecoder dec(FECRate::Rate_1_2, LDPCBlockSize::Short, 25, LDPCConstruction::Protograph);
        std::vector<uint8_t> out(136, 0);
        dec.decodePayload(tx.data(), out.data());
        check(std::memcmp(out.data(), ref.info.data(), 135) != 0, "known zeros: without them the same cells do not decode");
        for (size_t i = 0; i < 808; ++i) tx[i] = LDPCDecoder::kKnownBitLLR;
        dec.decodePayload(tx.data(), out.data());
        check(std::memcmp(out.data(), ref.info.data(), 135) == 0, "known zeros: with them the control decodes too");
    }
    // An erased cell is not read: NaN, zero, and infinite variances all mark one.
    {
        AirCodewordCodec codec(48);
        const AirCwShape s = codec.shape(0);
        Rng rng(4);
        Word x = encodeWord(codec, s, 0, rng, 0, 1);
        std::vector<float> nv(x.cells.size(), 0.02f);
        ComplexBuf y = x.cells;
        for (size_t i = 0; i < 300; ++i) {
            y[i] = ComplexSample(-5.f, 5.f);   // garbage under an erasure mark
            nv[i] = i % 3 == 0 ? std::nanf("") : (i % 3 == 1 ? 0.f : INFINITY);
        }
        check(decodesWhole(codec, s, x, y, nv, {}, {}, 0, 0, 1), "erased cells are ignored");
    }
}

// >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
// Comparisons with the header-frame codec (LinkFrameEncoder and
// LinkFrameDecoder). Everything that needs it is between these two lines and
// registers itself: the section is removed whole with that codec.
// GW_AIR_CW_PRINT=1 also prints the recorded fingerprints from its frames.
// >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
namespace frame_codec_comparison {

struct FrameCase {
    LinkFrameConfig cfg;
    LinkFrameGeometry g;
};

bool frameCase(uint8_t mode, FrameCase& fc) {
    for (size_t S = 1; S <= 4096; ++S) {
        fc.cfg = LinkFrameConfig();
        fc.cfg.data_cells_per_symbol = 64;
        fc.cfg.symbols_per_frame = S;
        fc.g = linkFrameGeometry(fc.cfg, mode);
        if (fc.g.ok && fc.g.codewords >= 2) return true;
    }
    return false;
}

std::vector<uint32_t> cellPerm(const FrameCase& fc) {
    const size_t region = fc.g.codewords * fc.g.cells_per_codeword;
    return linkPermutation(region, mix32(fc.cfg.interleaver_seed, static_cast<uint32_t>(region), kAirCellPermTag));
}

void testEqualsFrameCodec() {
    std::printf("=== live: a full word equals the frame codec's, cell for cell ===\n");
    for (uint8_t mode : definedModes()) {
        FrameCase fc;
        if (!frameCase(mode, fc)) { check(false, "mode " + std::to_string(mode) + ": no frame holds two words"); continue; }
        Rng rng(1000u + mode);
        LinkPacketizer p1, p2;
        pushPackets(p1, rng);
        p2 = p1;
        LinkFrameEncoder enc(fc.cfg);
        const uint8_t counter = 37;
        ComplexBuf frame;
        check(enc.encodeFrame(mode, counter, p1, frame), "mode " + std::to_string(mode) + ": frame encoded");
        const std::vector<uint32_t> cp = cellPerm(fc);
        ComplexBuf pre(cp.size());
        for (size_t i = 0; i < cp.size(); ++i) pre[cp[i]] = frame[fc.g.pls_cells + i];

        AirCodewordCodec codec(mode);
        check(codec.ok(), "mode " + std::to_string(mode) + ": codec built");
        const AirCwShape s = codec.shape(0);
        checkEq(s.cells, fc.g.cells_per_codeword, "mode " + std::to_string(mode) + ": cells a word");
        checkEq(s.container_bytes, fc.g.container_bytes, "mode " + std::to_string(mode) + ": container bytes");
        checkEq(s.payload_bytes, fc.g.payload_bytes_per_codeword, "mode " + std::to_string(mode) + ": payload bytes");
        checkEq(codec.info().B_full, fc.g.payload_bytes_per_codeword, "mode " + std::to_string(mode) + ": B_full");
        bool all = true;
        ComplexBuf cells(static_cast<size_t>(s.cells));
        // The recorded fingerprint of this mode, taken from the frame's cells.
        std::vector<uint8_t> idx, fidx;
        bool points = pointIndices(linkMode(mode)->mod, pre.data(), pre.size(), idx);
        points = pointIndices(Modulation::QPSK, frame.data() + (frame.size() - fc.g.filler_cells),
                              fc.g.filler_cells, fidx) && points;
        check(points, "mode " + std::to_string(mode) + ": frame cells are constellation points");
        const WordFingerprint got{mode, static_cast<uint32_t>(fc.g.codewords),
                                  static_cast<uint32_t>(fc.g.cells_per_codeword),
                                  static_cast<uint32_t>(fc.g.container_bytes),
                                  static_cast<uint32_t>(fc.g.payload_bytes_per_codeword), hashBytes(idx),
                                  static_cast<uint32_t>(fc.g.filler_cells), hashBytes(fidx)};
        if (g_print)
            std::printf("    {%u, %u, %u, %u, %u, 0x%08Xu, %u, 0x%08Xu},\n", static_cast<unsigned>(got.mode), got.words,
                        got.cells, got.container_bytes, got.payload_bytes, got.cells_crc, got.filler_cells,
                        got.filler_crc);
        bool recorded = false;
        for (const WordFingerprint& t : kRecordedWords)
            recorded = recorded || (t.mode == got.mode && t.words == got.words && t.cells == got.cells &&
                                    t.container_bytes == got.container_bytes && t.payload_bytes == got.payload_bytes &&
                                    t.cells_crc == got.cells_crc && t.filler_cells == got.filler_cells &&
                                    t.filler_crc == got.filler_crc);
        check(g_print || recorded, "mode " + std::to_string(mode) + ": the recorded fingerprint is the frame codec's");
        for (size_t w = 0; w < fc.g.codewords; ++w) {
            std::vector<uint8_t> cont(static_cast<size_t>(s.container_bytes), 0);
            uint16_t pointer = kLinkNoPointer;
            p2.fillContainer(cont.data() + 2, cont.size() - kLinkContainerOverhead, pointer);
            linkContainerSeal(cont.data(), cont.size(), pointer, static_cast<uint8_t>(w & 31u));
            all = codec.encode(s, cont.data(), counter, static_cast<uint16_t>(w), cells.data()) && all;
            all = sameCells(cells.data(), pre.data() + w * cells.size(), cells.size()) && all;
        }
        check(all, "mode " + std::to_string(mode) + ": every word equals the frame codec's cells");
        if (fc.g.filler_cells > 0) {
            ComplexBuf fill;
            airFillerCells(counter, 0, fc.g.filler_cells, fill);
            check(sameCells(fill.data(), frame.data() + (frame.size() - fc.g.filler_cells), fill.size()),
                  "mode " + std::to_string(mode) + ": filler equals the frame codec's");
        }
    }
}

// The decoder agrees with the frame decoder on noisy cells: the same words
// accepted and the same belief-propagation iterations.
void testDecodeEqualsFrameCodec() {
    std::printf("=== live: decoding agrees with the frame decoder ===\n");
    const uint8_t modes[] = {48, 12, 0, 26, 50};
    for (uint8_t mode : modes) {
        FrameCase fc;
        check(frameCase(mode, fc), "frame case");
        AirCodewordCodec codec(mode);
        const AirCwShape s = codec.shape(0);
        const float loss = linkModeLossPointDb(mode);
        int words = 0, agree_ok = 0, agree_it = 0, ok_total = 0;
        for (double off : {1.0, -2.0}) {
            Rng rng(5000u + mode);
            LinkFrameDecoder dec(fc.cfg);
            LinkFrameEncoder enc(fc.cfg);
            for (int fr = 0; fr < 6; ++fr) {
                LinkPacketizer p;
                pushPackets(p, rng);
                const uint8_t counter = static_cast<uint8_t>(fr);
                ComplexBuf frame;
                enc.encodeFrame(mode, counter, p, frame);
                const float nvf = static_cast<float>(std::pow(10.0, -(static_cast<double>(loss) + off) / 10.0));
                ComplexBuf rx = frame;
                std::vector<float> nv(rx.size(), nvf);
                const float sd = std::sqrt(nvf / 2.f);
                for (size_t i = 0; i < rx.size(); ++i) {
                    if (i < fc.g.pls_cells) { nv[i] = 1e-3f; continue; }
                    rx[i] += ComplexSample(sd * rng.gauss(), sd * rng.gauss());
                }
                LinkDepacketizer sink;
                const LinkFrameResult r = dec.decodeFrame(rx.data(), nv.data(), rx.size(), nullptr, sink);
                check(r.pls_ok && r.decoded, "frame decoded with its PLS");
                if (!r.decoded) continue;
                const std::vector<uint32_t> cp = cellPerm(fc);
                ComplexBuf pre(cp.size());
                std::vector<float> pnv(cp.size());
                for (size_t i = 0; i < cp.size(); ++i) {
                    pre[cp[i]] = rx[fc.g.pls_cells + i];
                    pnv[cp[i]] = nv[fc.g.pls_cells + i];
                }
                for (size_t w = 0; w < fc.g.codewords; ++w) {
                    std::vector<uint8_t> out(static_cast<size_t>(s.container_bytes));
                    const AirCwDecodeResult a = codec.decode(
                        s, pre.data() + w * static_cast<size_t>(s.cells), pnv.data() + w * static_cast<size_t>(s.cells),
                        nullptr, nullptr, 0, counter, static_cast<uint16_t>(w), out.data());
                    uint16_t ptr = 0; uint8_t seq = 0;
                    const bool mine = a.outer_ok && linkContainerOpen(out.data(), out.size(), ptr, seq);
                    ++words;
                    ok_total += mine ? 1 : 0;
                    if (mine == (r.cw_ok[w] != 0)) ++agree_ok;
                    if (a.iterations == r.cw_iterations[w]) ++agree_it;
                }
            }
        }
        std::printf("  mode %2u: %d words, %d accepted, same verdict %d, same iterations %d\n",
                    static_cast<unsigned>(mode), words, ok_total, agree_ok, agree_it);
        checkEq(static_cast<uint64_t>(agree_ok), static_cast<uint64_t>(words), "mode " + std::to_string(mode) + ": same verdict");
        checkEq(static_cast<uint64_t>(agree_it), static_cast<uint64_t>(words), "mode " + std::to_string(mode) + ": same iterations");
    }
}

const bool kRegistered = (liveChecks().push_back(&testEqualsFrameCodec),
                          liveChecks().push_back(&testDecodeEqualsFrameCodec), true);

} // namespace frame_codec_comparison
// <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<

} // namespace

int main() {
    g_print = std::getenv("GW_AIR_CW_PRINT") != nullptr;
    if (const char* w = std::getenv("GW_AIR_CW_WORDS")) g_words = std::max(1, std::atoi(w));
    testShapes();
    testRecordedWords();
    for (void (*f)() : liveChecks()) f();
    testVectors9to12();
    testLoopbackNoNoise();
    testNoise();
    testDefects();
    if (g_failures == 0) std::printf("air_codeword_test: all checks passed\n");
    else std::printf("air_codeword_test: %d check(s) failed\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
