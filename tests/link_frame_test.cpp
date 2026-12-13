/**
 * @file link_frame_test.cpp
 * @brief Frame codec of air interface v2 (link_frame.hpp): geometry, packets
 *        and containers, noiseless round trips of every mode, loss of one
 *        codeword, AWGN gates, repetition gain, OFDM end to end, energy
 *        dispersal, and the PLS fallback.
 *
 * Es/N0 is per cell, signal power 1, complex noise variance 10^(-EsN0/10).
 */
#include "link_frame.hpp"
#include "carrier_link.hpp"

#include "ldpc.hpp"
#include "ofdm.hpp"
#include "reed_solomon.hpp"
#include "snr_calculator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;
void check(bool ok, const char* what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what); }
}

struct Rng {
    std::mt19937 gen;
    std::normal_distribution<float> nd{0.f, 1.f};
    explicit Rng(uint32_t s) : gen(s) {}
    float gauss() { return nd(gen); }
    uint32_t u32() { return static_cast<uint32_t>(gen()); }
    size_t range(size_t lo, size_t hi) { return lo + u32() % (hi - lo + 1); }  // inclusive
};

LinkFrameConfig makeCfg(size_t D, size_t S, uint8_t copies = 1) {
    LinkFrameConfig c;
    c.data_cells_per_symbol = D;
    c.symbols_per_frame = S;
    c.pls_copies = copies;
    return c;
}

// Indices of every defined mode, in table order.
std::vector<uint8_t> definedModes() {
    std::vector<uint8_t> v;
    for (unsigned i = 0; i < kLinkModeCapacity; ++i)
        if (linkMode(static_cast<uint8_t>(i))) v.push_back(static_cast<uint8_t>(i));
    return v;
}

bool isLowRateIndex(unsigned i) {
    return i >= kLinkModeLowRateFrom && i < kLinkModeLowRateFrom + kLinkModeLowRateCount;
}

int findMode(Modulation m, FECRate r, uint8_t repeat) {
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const LinkMode* lm = linkMode(static_cast<uint8_t>(i));
        if (lm && lm->mod == m && lm->rate == r && lm->repeat == repeat) return static_cast<int>(i);
    }
    return -1;
}

// Symbols per frame so that mode `mi` holds at least `k` codewords at D cells.
size_t symbolsFor(size_t D, uint8_t mi, size_t k, uint8_t copies = 1) {
    // cells_per_codeword does not depend on S, so read it from a frame that fits.
    LinkFrameConfig big = makeCfg(D, 100000, copies);
    const LinkFrameGeometry g = linkFrameGeometry(big, mi);
    const size_t need = 128u * copies + k * g.cells_per_codeword;
    return (need + D - 1) / D;
}

// BPSK LowRate 1/4 acceptance gate (testLowRate, 4 PLS copies, 400 codewords). Measured: the codeword
// loss crosses 1 % at Es/N0 -4.86 dB (Eb/N0 1.16 dB; the library measured the code at 1.21 dB) and was
// 0 of 400 at -4.25 dB. The gate is -4.25 dB, 0.6 dB above the 1 % crossing, and asks for 98 %
// of the codewords (at most 8 of 400 lost; 0 measured).
constexpr double kLowRateGateDb   = -4.25;
constexpr double kLowRateGateFrac = 0.98;

struct Pushed {
    std::vector<LinkPacket> pkts;
    std::vector<size_t> end;   // cumulative stream bytes (headers and CRCs included) after packet i
    size_t total = 0;
};

// Queue random packets until `bytes` stream bytes are queued.
void fillQueue(Rng& rng, LinkPacketizer& pz, Pushed& p, size_t bytes,
               size_t min_len, size_t max_len, bool zeros = false) {
    while (p.total < bytes) {
        LinkPacket pk;
        pk.stream = static_cast<uint8_t>(rng.u32() % 8);
        const size_t len = rng.range(min_len, max_len);
        pk.data.resize(len);
        for (auto& b : pk.data) b = zeros ? 0 : static_cast<uint8_t>(rng.u32());
        pz.push(pk.stream, pk.data.data(), pk.data.size());
        p.total += len + 2 + kLinkPacketCrcBytes;   // header, data, CRC-16
        p.pkts.push_back(std::move(pk));
        p.end.push_back(p.total);
    }
}

std::vector<LinkPacket> drain(LinkDepacketizer& d) {
    std::vector<LinkPacket> v;
    LinkPacket p;
    while (d.pop(p)) v.push_back(std::move(p));
    return v;
}

// Decoded packets must equal pushed ones at strictly increasing indices.
// On success `idx` holds those indices.
bool matchInOrder(const std::vector<LinkPacket>& dec, const std::vector<LinkPacket>& pushed,
                  std::vector<size_t>& idx) {
    idx.clear();
    size_t from = 0;
    for (const auto& d : dec) {
        size_t i = from;
        while (i < pushed.size() && !(pushed[i].stream == d.stream && pushed[i].data == d.data)) ++i;
        if (i == pushed.size()) return false;
        idx.push_back(i);
        from = i + 1;
    }
    return true;
}

void addNoise(ComplexBuf& cells, double es_n0_db, Rng& rng, std::vector<float>& nv_out) {
    const float nv = static_cast<float>(std::pow(10.0, -es_n0_db / 10.0));
    const float sd = std::sqrt(nv / 2.f);
    nv_out.assign(cells.size(), nv);
    for (auto& c : cells) c += ComplexSample(sd * rng.gauss(), sd * rng.gauss());
}

// =========================================================================
// 0. Mode table and PLS basics
// =========================================================================
void testModeTable() {
    std::printf("=== 0: mode table, PLS round trip, containers ===\n");
    size_t defined = 0;
    for (unsigned i = 0; i < 256; ++i) {
        const LinkMode* m = linkMode(static_cast<uint8_t>(i));
        const bool want = i < kLinkModeStandardCount || isLowRateIndex(i);
        check((m != nullptr) == want, "mode is defined exactly for 0..43 and 48..51");
        if (m) { ++defined; check(m->hierarchy == 0, "hierarchy is 0 in every entry"); }
    }
    check(defined == kLinkModeDefinedCount, "defined count matches kLinkModeDefinedCount");
    for (unsigned i = kLinkModeStandardCount; i < kLinkModeLowRateFrom; ++i)
        check(linkMode(static_cast<uint8_t>(i)) == nullptr, "unassigned index 44..47 is undefined");
    for (unsigned i = kLinkModeReservedFrom; i < kLinkModeCapacity; ++i)
        check(linkMode(static_cast<uint8_t>(i)) == nullptr, "reserved index 52..63 is undefined");
    {
        // The four LowRate entries: BPSK and QPSK, 1/4 then 1/3, no outer code, repeat 1.
        const FECRate rr[4] = {FECRate::Rate_1_4, FECRate::Rate_1_4, FECRate::Rate_1_3, FECRate::Rate_1_3};
        const Modulation mm[4] = {Modulation::BPSK, Modulation::QPSK, Modulation::BPSK, Modulation::QPSK};
        for (unsigned j = 0; j < 4; ++j) {
            const LinkMode* m = linkMode(static_cast<uint8_t>(kLinkModeLowRateFrom + j));
            check(m && m->rate == rr[j] && m->mod == mm[j] && m->repeat == 1 && !m->rs_outer &&
                  m->construction == LDPCConstruction::LowRate && m->block == LDPCBlockSize::Short,
                  "LowRate entry layout");
        }
    }
    check(findMode(Modulation::BPSK, FECRate::Rate_1_2, 2) >= 0 &&
          findMode(Modulation::BPSK, FECRate::Rate_1_2, 4) >= 0 &&
          findMode(Modulation::QPSK, FECRate::Rate_1_2, 2) >= 0 &&
          findMode(Modulation::QPSK, FECRate::Rate_1_2, 4) >= 0, "repeat modes present");
    check(findMode(Modulation::QAM4096, FECRate::Rate_9_10, 1) >= 0, "4096-QAM 9/10 present");
    check(findMode(Modulation::QAM16, FECRate::Rate_2_3, 1) >= 0, "16-QAM 2/3 present");
    std::printf("  %zu modes defined, table id %u\n", defined, kLinkModeTableId);

    // PLS clean round trip over all modes and counters, 1 copy.
    const LinkFrameConfig cfg = makeCfg(100, 10);
    const uint8_t plan = linkPlanCheck(cfg);
    check(plan < 16, "plan check is 4 bits");
    size_t bad = 0;
    for (unsigned mode : definedModes()) {
        for (unsigned ctr = 0; ctr < 64; ++ctr) {
            LinkPls p;
            p.mode = static_cast<uint8_t>(mode);
            p.counter = static_cast<uint8_t>(ctr);
            p.plan_check = plan;
            ComplexSample cells[128];
            linkPlsEncode(p, 1, cells);
            float nv[128];
            for (auto& v : nv) v = 0.1f;
            LinkPls got;
            if (!linkPlsDecode(cells, nv, 1, plan, got) || got.mode != p.mode ||
                got.counter != p.counter || got.plan_check != plan) ++bad;
            // wrong expected plan check must refuse
            if (linkPlsDecode(cells, nv, 1, static_cast<uint8_t>((plan + 1) & 15), got)) ++bad;
        }
    }
    check(bad == 0, "PLS clean round trip and plan-check refusal");
    // Undefined mode refused.
    {
        LinkPls p; p.mode = 60; p.counter = 3; p.plan_check = plan;
        ComplexSample cells[128];
        linkPlsEncode(p, 1, cells);
        float nv[128];
        for (auto& v : nv) v = 0.1f;
        LinkPls got;
        check(!linkPlsDecode(cells, nv, 1, plan, got), "PLS with an undefined mode is refused");
    }
    // Scrambler is self-inverse and seeds are nonzero.
    {
        std::vector<uint8_t> a(300), b;
        for (size_t i = 0; i < a.size(); ++i) a[i] = static_cast<uint8_t>(i * 7);
        b = a;
        linkScramble(b.data(), b.size(), 17, 5);
        check(b != a, "scrambler changes the data");
        linkScramble(b.data(), b.size(), 17, 5);
        check(b == a, "scrambler is self-inverse");
        bool nz = true;
        for (unsigned c = 0; c < 64; ++c)
            for (unsigned i = 0; i < 400; ++i) nz = nz && linkScramblerSeed(static_cast<uint8_t>(c), static_cast<uint16_t>(i)) != 0;
        check(nz, "scrambler seed is never zero");
    }
    // Packet layer: a header never straddles containers.
    {
        LinkPacketizer pz;
        std::vector<uint8_t> d1(5, 0xA1), d2(30, 0xB2), d3(5, 0xC3);
        pz.push(1, d1.data(), d1.size());   // 9 bytes on air (header, data, CRC-16): leaves one byte in a 10-byte container
        pz.push(2, d2.data(), d2.size());
        pz.push(7, d3.data(), d3.size());
        LinkDepacketizer dz;
        uint8_t seq = 0;
        std::vector<std::vector<uint8_t>> conts;
        while (!pz.empty()) {
            std::vector<uint8_t> c(10);
            uint16_t ptr = 0;
            pz.fillContainer(c.data(), c.size(), ptr);
            if (conts.empty()) check(ptr == 0 && c[9] == 0, "one-byte tail is a pad byte");
            else if (conts.size() == 1) check(ptr == 0, "header starts the next container");
            dz.onContainer(c.data(), c.size(), ptr, seq++);
            conts.push_back(c);
        }
        const auto got = drain(dz);
        check(got.size() == 3 && got[0].data == d1 && got[1].data == d2 && got[2].data == d3 &&
              got[0].stream == 1 && got[1].stream == 2 && got[2].stream == 7,
              "packet layer: three packets, one spanning several containers");
        check(!pz.push(8, d1.data(), 1) && !pz.push(0, d1.data(), 0) &&
              !pz.push(0, d1.data(), 2048), "push refuses stream 8, length 0, length 2048");
    }
    // Container seal and open, including a corrupted byte.
    {
        std::vector<uint8_t> c(50, 0x11);
        linkContainerSeal(c.data(), c.size(), 0x2A5, 19);
        uint16_t ptr = 0; uint8_t seq = 0;
        check(linkContainerOpen(c.data(), c.size(), ptr, seq) && ptr == 0x2A5 && seq == 19,
              "container header round trip");
        c[20] ^= 1;
        check(!linkContainerOpen(c.data(), c.size(), ptr, seq), "container CRC catches a flipped bit");
    }
}

// =========================================================================
// 1. Geometry against a brute-force count
// =========================================================================
void testGeometry() {
    std::printf("=== 1: geometry ===\n");
    struct Dims { size_t n, k; size_t bps; };
    std::vector<Dims> dims(kLinkModeCapacity);
    for (uint8_t i : definedModes()) {
        const LinkMode& m = *linkMode(i);
        LDPCEncoder e(m.rate, m.block, m.construction);
        dims[i] = {e.codewordBits(), e.payloadBytes(), bitsPerSymbol(m.mod)};
    }
    size_t combos = 0, fits = 0, mismatches = 0, enc_mismatch = 0;
    for (size_t D : {12u, 71u, 369u, 1489u}) {
        for (size_t S : {5u, 18u, 40u}) {
          for (uint8_t copies : {static_cast<uint8_t>(1), static_cast<uint8_t>(2), static_cast<uint8_t>(4)}) {
            const LinkFrameConfig cfg = makeCfg(D, S, copies);
            LinkFrameEncoder enc(cfg);
            for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
                const LinkFrameGeometry g = linkFrameGeometry(cfg, static_cast<uint8_t>(i));
                if (!linkMode(static_cast<uint8_t>(i))) { check(!g.ok, "undefined mode gives ok = false"); continue; }
                const LinkMode& m = *linkMode(static_cast<uint8_t>(i));
                const size_t cells = D * S, pls = 128u * copies;
                const size_t cpc = ((dims[i].n + dims[i].bps - 1) / dims[i].bps) * m.repeat;
                size_t K = 0;
                if (cells >= pls)
                    for (size_t used = 0; used + cpc <= cells - pls; used += cpc) ++K;
                const RSOuterPlan rs = planRSOuter(dims[i].k, m.rs_outer);
                bool same = g.cells == cells && g.pls_cells == pls && g.cells_per_codeword == cpc &&
                            g.codewords == K && g.ok == (K > 0) && g.container_bytes == rs.data_bytes;
                if (K > 0) {
                    same = same && g.filler_cells == cells - pls - K * cpc &&
                           g.payload_bytes_per_codeword == rs.data_bytes - 6 &&
                           g.payload_bytes_per_frame == K * (rs.data_bytes - 6);
                } else {
                    same = same && !g.reason.empty();
                }
                ++combos;
                if (!same) ++mismatches;
                if (K > 0) ++fits;
                LinkPacketizer pz;
                ComplexBuf out;
                const bool ok = enc.encodeFrame(static_cast<uint8_t>(i), 0, pz, out);
                if (ok != (K > 0) || (ok && out.size() != cells)) ++enc_mismatch;
            }
          }
        }
    }
    std::printf("  %zu (D, S, mode) combinations, %zu fit; geometry mismatches %zu, encodeFrame mismatches %zu\n",
                combos, fits, mismatches, enc_mismatch);
    check(mismatches == 0, "geometry formula equals the brute-force count");
    check(enc_mismatch == 0, "encodeFrame size and refusal agree with the geometry");
    // Net bit rate sanity: 100 ms frame of 1000 payload bytes, no preamble cost.
    LinkFrameGeometry g; g.ok = true; g.symbols = 10; g.payload_bytes_per_frame = 1000;
    check(std::fabs(linkNetBitrate(g, 0.01, 0, 0, 48000) - 80000.0) < 1e-6, "net rate, no preamble");
    check(std::fabs(linkNetBitrate(g, 0.01, 4800, 1.0, 48000) - 80000.0 * 0.9) < 1e-6, "net rate, preamble every 1 s");
}

// =========================================================================
// 2. Noiseless round trip of every mode
// =========================================================================
void testRoundTripAll() {
    std::printf("=== 2: noiseless round trip, every mode, 6 frames ===\n");
    Rng rng(0x2222);
    size_t total_pkts = 0;
    for (unsigned mi : definedModes()) {
        const size_t D = 71;
        const size_t S = symbolsFor(D, static_cast<uint8_t>(mi), 3);
        const LinkFrameConfig cfg = makeCfg(D, S);
        const LinkFrameGeometry g = linkFrameGeometry(cfg, static_cast<uint8_t>(mi));
        if (!g.ok) { check(false, "geometry for round trip"); continue; }
        LinkFrameEncoder enc(cfg);
        LinkFrameDecoder dec(cfg);
        LinkDepacketizer dz;
        LinkPacketizer pz;
        Pushed pushed;
        const size_t cap = 6 * g.payload_bytes_per_frame;
        fillQueue(rng, pz, pushed, cap + 2000, 1, 1500);
        bool all_ok = true;
        for (unsigned f = 0; f < 6; ++f) {
            ComplexBuf cells;
            if (!enc.encodeFrame(static_cast<uint8_t>(mi), static_cast<uint8_t>((58 + f) & 63), pz, cells)) {
                all_ok = false; break;
            }
            std::vector<float> nv(cells.size(), 0.01f);
            const LinkFrameResult r = dec.decodeFrame(cells.data(), nv.data(), cells.size(), nullptr, dz);
            if (!r.pls_ok || r.pls.mode != mi || r.codewords_ok != r.codewords || r.codewords != g.codewords)
                all_ok = false;
        }
        const auto got = drain(dz);
        std::vector<size_t> idx;
        const bool match = matchInOrder(got, pushed.pkts, idx) &&
                           (idx.empty() || idx.front() == 0);
        size_t hi = 0, lo = 0;
        for (size_t e : pushed.end) {
            if (e <= cap) ++hi;
            if (e + 6 * g.codewords <= cap) ++lo;
        }
        // Packets come out in order from the first, with none skipped.
        bool contiguous = true;
        for (size_t i = 0; i < idx.size(); ++i) contiguous = contiguous && idx[i] == i;
        const bool count_ok = got.size() >= lo && got.size() <= hi;
        if (!(all_ok && match && contiguous && count_ok)) {
            std::printf("  mode %u: all_ok=%d match=%d contiguous=%d count=%zu (expected %zu..%zu)\n",
                        mi, all_ok, match, contiguous, got.size(), lo, hi);
            ++g_failures;
        }
        total_pkts += got.size();
    }
    std::printf("  %zu modes, %zu packets delivered in order\n", definedModes().size(), total_pkts);
}

// =========================================================================
// 3. Loss of one codeword
// =========================================================================
void testLoss() {
    std::printf("=== 3: loss of one codeword ===\n");
    Rng rng(0x3333);
    const uint8_t mi = static_cast<uint8_t>(findMode(Modulation::QAM16, FECRate::Rate_1_2, 1));
    const size_t D = 71, S = symbolsFor(D, mi, 6);
    const LinkFrameConfig cfg = makeCfg(D, S);
    const LinkFrameGeometry g = linkFrameGeometry(cfg, mi);
    check(g.ok && g.codewords >= 6, "loss test geometry");
    for (size_t lost = 0; lost < 3; ++lost) {
        const size_t victim = (lost == 0) ? 0 : (lost == 1 ? g.codewords / 2 : g.codewords - 1);
        LinkPacketizer pz;
        Pushed pushed;
        fillQueue(rng, pz, pushed, 3 * g.payload_bytes_per_frame, 20, 400);
        LinkPacketizer mirror = pz;   // same queue, to learn where the containers cut
        // Stream byte range of every container of the frame.
        std::vector<size_t> a(g.codewords + 1, 0);
        for (size_t c = 0; c < g.codewords; ++c) {
            std::vector<uint8_t> buf(g.payload_bytes_per_codeword);
            uint16_t ptr;
            a[c + 1] = a[c] + mirror.fillContainer(buf.data(), buf.size(), ptr);
        }
        LinkFrameEncoder enc(cfg);
        LinkFrameDecoder dec(cfg);
        LinkDepacketizer dz;
        ComplexBuf cells;
        check(enc.encodeFrame(mi, 9, pz, cells), "encode");
        std::vector<float> nv(cells.size(), 0.01f);
        for (size_t i : linkCodewordCellIndices(cfg, mi, victim)) { cells[i] = ComplexSample(0, 0); nv[i] = 1e6f; }
        const LinkFrameResult r = dec.decodeFrame(cells.data(), nv.data(), cells.size(), nullptr, dz);
        bool flags = r.pls_ok && r.codewords == g.codewords;
        for (size_t c = 0; c < g.codewords; ++c) flags = flags && (r.cw_ok[c] == (c == victim ? 0 : 1));
        check(flags, "only the victim codeword fails");
        // Packets that do not touch [a[victim], a[victim+1]) and end inside the frame.
        std::vector<size_t> want;
        size_t s = 0;
        for (size_t i = 0; i < pushed.pkts.size(); ++i) {
            const size_t e = pushed.end[i];
            if (e > a[g.codewords]) break;
            const bool touches = s < a[victim + 1] && e > a[victim];
            if (!touches) want.push_back(i);
            s = e;
        }
        std::vector<size_t> idx;
        const auto got = drain(dz);
        const bool ok = matchInOrder(got, pushed.pkts, idx) && idx == want;
        std::printf("  codeword %zu of %zu lost: %zu packets delivered, %zu expected\n",
                    victim, g.codewords, got.size(), want.size());
        check(ok, "delivered packets are exactly those not touching the lost container");
    }

    // A whole frame lost to a failed PLS (no fallback), then a good one: no
    // corrupt packet comes out, and the next frame's packets do.
    {
        LinkPacketizer pz;
        Pushed pushed;
        fillQueue(rng, pz, pushed, 4 * g.payload_bytes_per_frame, 20, 400);
        LinkFrameEncoder enc(cfg);
        LinkFrameDecoder dec(cfg);
        LinkDepacketizer dz;
        ComplexBuf cells;
        std::vector<float> nv;
        size_t before_last = 0, after_last = 0;
        for (unsigned f = 0; f < 3; ++f) {
            enc.encodeFrame(mi, static_cast<uint8_t>(f), pz, cells);
            nv.assign(cells.size(), 0.01f);
            if (f == 1) for (size_t i = 0; i < 128; ++i) { cells[i] = ComplexSample(0, 0); nv[i] = 1e6f; }
            const LinkFrameResult r = dec.decodeFrame(cells.data(), nv.data(), cells.size(), nullptr, dz);
            check(r.pls_ok == (f != 1), "PLS fails only in the destroyed frame");
            if (f == 1) {
                check(r.codewords == 0 && !r.decoded, "no PLS and no fallback decodes nothing");
                // The frame's containers are reported lost: as many as the
                // last decoded frame held (this plan: every frame has g.codewords).
                check(dz.stats().containers_lost == g.codewords,
                      "the destroyed frame is reported to the depacketizer as the last frame's codewords lost");
            }
            if (f == 1) before_last = dz.available();
            if (f == 2) after_last = dz.available();
        }
        const auto got = drain(dz);
        std::vector<size_t> idx;
        check(matchInOrder(got, pushed.pkts, idx), "no corrupt packet after a lost frame");
        check(after_last > before_last && dz.stats().resyncs >= 2, "packets resume after the lost frame");
    }
}

// =========================================================================
// 4. AWGN gates
// =========================================================================
struct AwgnResult { size_t cw = 0, ok = 0, pls_fail = 0; };

AwgnResult runAwgn(uint8_t mi, double es_n0_db, size_t want_cw, size_t cw_per_frame, uint32_t seed,
                   uint8_t copies = 1) {
    Rng rng(seed);
    const size_t D = 369, S = symbolsFor(D, mi, cw_per_frame, copies);
    const LinkFrameConfig cfg = makeCfg(D, S, copies);
    const LinkFrameGeometry g = linkFrameGeometry(cfg, mi);
    LinkFrameEncoder enc(cfg);
    LinkFrameDecoder dec(cfg);
    LinkPacketizer pz;
    LinkDepacketizer dz;
    Pushed pushed;
    AwgnResult res;
    uint8_t counter = 0;
    while (res.cw < want_cw) {
        fillQueue(rng, pz, pushed, pushed.total + g.payload_bytes_per_frame + 2000, 100, 1500);
        ComplexBuf cells;
        enc.encodeFrame(mi, counter++, pz, cells);
        std::vector<float> nv;
        addNoise(cells, es_n0_db, rng, nv);
        const LinkFrameResult r = dec.decodeFrame(cells.data(), nv.data(), cells.size(), nullptr, dz);
        res.cw += g.codewords;          // a frame with no PLS loses all of them
        res.ok += r.codewords_ok;
        if (!r.pls_ok) ++res.pls_fail;
        drain(dz);
        pushed.pkts.clear(); pushed.end.clear(); pushed.total = 0;
        pz.clear();
    }
    return res;
}

void testAwgn() {
    std::printf("=== 4: AWGN at the cell level ===\n");
    struct Case { Modulation m; FECRate r; double snr; const char* name; };
    const Case cases[2] = {
        {Modulation::QPSK, FECRate::Rate_1_2, 4.5, "QPSK 1/2 at Es/N0 4.5 dB"},
        {Modulation::QAM64, FECRate::Rate_2_3, 16.0, "64-QAM 2/3 at Es/N0 16 dB"},
    };
    for (const Case& c : cases) {
        const int mi = findMode(c.m, c.r, 1);
        const AwgnResult r = runAwgn(static_cast<uint8_t>(mi), c.snr, 200, 20, 0x4444u);
        const double frac = static_cast<double>(r.ok) / static_cast<double>(r.cw);
        std::printf("  %s: %zu / %zu codewords accepted (%.1f %%), PLS failures %zu\n",
                    c.name, r.ok, r.cw, 100.0 * frac, r.pls_fail);
        check(frac >= 0.98, "at least 98 % of codewords accepted");
    }
}

// =========================================================================
// 5. Repetition gain
// =========================================================================
// Es/N0 where the codeword loss crosses `level`, by log-linear interpolation
// between the sweep points that bracket it.
double crossing(const std::vector<std::pair<double, double>>& pts, double level) {
    for (size_t i = 1; i < pts.size(); ++i) {
        if (pts[i - 1].second > level && pts[i].second <= level) {
            const double f0 = std::log10(pts[i - 1].second);
            const double f1 = std::log10(std::max(pts[i].second, 1e-4));
            const double t = (std::log10(level) - f0) / (f1 - f0);
            return pts[i - 1].first + t * (pts[i].first - pts[i - 1].first);
        }
    }
    return std::nan("");
}

void sweep(uint8_t mi, double start_db, size_t cw_per_point, size_t cw_per_frame, uint8_t copies,
           std::vector<std::pair<double, double>>& pts, double span_db = 6.0) {
    pts.clear();
    int quiet = 0;
    for (double snr = start_db; snr < start_db + span_db; snr += 0.25) {
        const AwgnResult r = runAwgn(mi, snr, cw_per_point, cw_per_frame, 0x5555u + static_cast<uint32_t>((snr + 20) * 100), copies);
        const double loss = 1.0 - static_cast<double>(r.ok) / static_cast<double>(r.cw);
        pts.emplace_back(snr, loss);
        if (loss <= 0.0) { if (++quiet >= 2) break; } else quiet = 0;
    }
}

void testRepeat() {
    std::printf("=== 5: repeat 2 against repeat 1, BPSK 1/2 ===\n");
    const uint8_t m1 = static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_2, 1));
    const uint8_t m2 = static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_2, 2));
    std::vector<std::pair<double, double>> p1, p2;
    sweep(m1, -3.0, 400, 20, 1, p1);
    sweep(m2, -6.0, 400, 10, 1, p2);
    for (int k = 0; k < 2; ++k) {
        const auto& p = k ? p2 : p1;
        std::printf("  repeat %d loss by Es/N0:", k + 1);
        for (const auto& q : p) std::printf(" %.2f:%.3f", q.first, q.second);
        std::printf("\n");
    }
    const double a50 = crossing(p1, 0.5), b50 = crossing(p2, 0.5);
    const double a01 = crossing(p1, 0.01), b01 = crossing(p2, 0.01);
    std::printf("  Es/N0 at 50 %% loss: repeat 1 %.2f dB, repeat 2 %.2f dB, gain %.2f dB\n", a50, b50, a50 - b50);
    std::printf("  Es/N0 at  1 %% loss: repeat 1 %.2f dB, repeat 2 %.2f dB, gain %.2f dB\n", a01, b01, a01 - b01);
    check(!std::isnan(a50) && !std::isnan(b50) && a50 - b50 >= 2.5, "repeat 2 gains at least 2.5 dB at 50 % loss");
    check(!std::isnan(a01) && !std::isnan(b01) && a01 - b01 >= 2.5, "repeat 2 gains at least 2.5 dB at 1 % loss");
}

// BPSK LowRate 1/4 and 1/3 at the cell level: codeword loss against Es/N0
// (400 codewords a point, 0.25 dB steps, 4 PLS copies so that the PLS does not
// dominate the loss) and the acceptance gate for 1/4.
void testLowRate() {
    std::printf("=== 4b: LowRate modes at the cell level ===\n");
    const struct { Modulation m; FECRate r; double start; } c[2] = {
        {Modulation::BPSK, FECRate::Rate_1_4, -7.0},
        {Modulation::BPSK, FECRate::Rate_1_3, -6.0},
    };
    for (const auto& k : c) {
        const uint8_t mi = static_cast<uint8_t>(findMode(k.m, k.r, 1));
        std::vector<std::pair<double, double>> pts;
        sweep(mi, k.start, 400, 20, 4, pts);
        std::printf("  mode %u loss by Es/N0:", static_cast<unsigned>(mi));
        for (const auto& q : pts) std::printf(" %.2f:%.3f", q.first, q.second);
        std::printf("\n  Es/N0 at 1 %% loss: %.2f dB\n", crossing(pts, 0.01));
    }
    const uint8_t m14 = static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_4, 1));
    const AwgnResult r = runAwgn(m14, kLowRateGateDb, 400, 20, 0x7777u, 4);
    const double frac = static_cast<double>(r.ok) / static_cast<double>(r.cw);
    std::printf("  BPSK LowRate 1/4 at Es/N0 %.2f dB: %zu / %zu codewords accepted (%.1f %%), PLS failures %zu\n",
                kLowRateGateDb, r.ok, r.cw, 100.0 * frac, r.pls_fail);
    check(frac >= kLowRateGateFrac, "BPSK LowRate 1/4 accepted at the gate level");
}

// =========================================================================
// 6. OFDM end to end
// =========================================================================
void runOfdm(const char* label, const OFDMParams& p, double snr_db, bool noisy, uint32_t seed) {
    std::unique_ptr<OFDMModulator> tx;
    std::unique_ptr<OFDMDemodulator> rx;
    try {
        tx = std::make_unique<OFDMModulator>(p);
        rx = std::make_unique<OFDMDemodulator>(p);
    } catch (const std::exception& e) {
        std::printf("  SKIP %s: %s\n", label, e.what());
        return;
    }
    Rng rng(seed);
    const size_t D = tx->dataSubcarriers();
    const uint8_t mi = static_cast<uint8_t>(findMode(Modulation::QAM16, FECRate::Rate_1_2, 1));
    const size_t S = symbolsFor(D, mi, 3);
    const LinkFrameConfig cfg = makeCfg(D, S);
    const LinkFrameGeometry g = linkFrameGeometry(cfg, mi);
    LinkFrameEncoder enc(cfg);
    LinkFrameDecoder dec(cfg);
    LinkDepacketizer dz;
    LinkPacketizer pz;
    Pushed pushed;
    fillQueue(rng, pz, pushed, 2 * g.payload_bytes_per_frame + 500, 30, 400);

    const size_t fft = p.fft_size, sym_len = p.symbolLength();
    const ComplexBuf preamble = tx->generatePreamble();
    size_t codewords = 0, accepted = 0;
    ComplexBuf rx_pre = preamble;
    std::vector<ComplexBuf> rx_frames;
    const size_t n_frames = 2;
    std::vector<ComplexBuf> tx_frames;
    for (size_t f = 0; f < n_frames; ++f) {
        ComplexBuf cells, samples;
        enc.encodeFrame(mi, static_cast<uint8_t>(f), pz, cells);
        tx->modulateSymbols(cells.data(), cells.size(), samples);
        tx_frames.push_back(std::move(samples));
    }
    double power = 0;
    size_t cnt = 0;
    for (const auto& fr : tx_frames) for (const auto& s : fr) { power += std::norm(s); ++cnt; }
    power /= static_cast<double>(cnt);
    const float sd = noisy ? static_cast<float>(std::sqrt(power * std::pow(10.0, -snr_db / 10.0) / 2.0)) : 0.f;
    auto noise = [&](ComplexBuf& b) {
        if (!noisy) return;
        for (auto& s : b) s += ComplexSample(sd * rng.gauss(), sd * rng.gauss());
    };
    noise(rx_pre);
    const size_t short_total = 10 * (fft / 4);
    const ComplexBuf long_syms(rx_pre.begin() + static_cast<std::ptrdiff_t>(short_total),
                               rx_pre.begin() + static_cast<std::ptrdiff_t>(short_total + 2 * sym_len));
    if (!rx->processPreamble(long_syms)) { check(false, "processPreamble"); return; }

    const auto& alloc = rx->allocation();
    const SampleBuf& nvbin = rx->noiseVariancePerBin();
    const ComplexBuf& ch = rx->channelEstimate();
    for (size_t f = 0; f < n_frames; ++f) {
        ComplexBuf frame = tx_frames[f];
        noise(frame);
        ComplexBuf cells;
        std::vector<float> nv;
        bool good = frame.size() == S * sym_len;
        for (size_t s = 0; good && s < S; ++s) {
            const ComplexBuf one(frame.begin() + static_cast<std::ptrdiff_t>(s * sym_len),
                                 frame.begin() + static_cast<std::ptrdiff_t>((s + 1) * sym_len));
            ComplexBuf eq;
            if (!rx->demodulate(one, eq) || eq.size() != D) { good = false; break; }
            for (size_t i = 0; i < D; ++i) {
                const size_t bin = alloc.data_indices[i];
                const float h2 = std::max(std::norm(ch[bin]), 1e-12f);
                const float v = nvbin.empty() ? rx->noiseVariance() : nvbin[bin];
                cells.push_back(eq[i]);
                nv.push_back(v / h2);
            }
        }
        if (!good) { check(false, "demodulate"); return; }
        const LinkFrameResult r = dec.decodeFrame(cells.data(), nv.data(), cells.size(), nullptr, dz);
        codewords += r.codewords;
        accepted += r.codewords_ok;
        check(r.pls_ok, "PLS through OFDM");
    }
    std::vector<size_t> idx;
    const auto got = drain(dz);
    const bool match = matchInOrder(got, pushed.pkts, idx);
    std::printf("  %s: D=%zu S=%zu, %zu / %zu codewords accepted, %zu packets out%s\n",
                label, D, S, accepted, codewords, got.size(), noisy ? "" : " (noiseless)");
    check(accepted == codewords && codewords > 0, "every codeword accepted through OFDM");
    check(match && !got.empty(), "packets out of OFDM equal the packets in");
}

void testOfdm() {
    std::printf("=== 6: OFDM end to end (complex baseband) ===\n");
    OFDMParams def;                 // default parameters
    runOfdm("default params", def, 0, false, 0x6001);
    runOfdm("default params", def, 20.0, true, 0x6002);
    OFDMParams ex;
    ex.fft_size = 256;
    CarrierRun a; a.first_freq = -60; a.count = 50;
    CarrierRun b; b.first_freq = 20;  b.count = 60;
    ex.explicit_runs = {a, b};
    runOfdm("explicit runs", ex, 0, false, 0x6003);
    runOfdm("explicit runs", ex, 20.0, true, 0x6004);
}

// =========================================================================
// 7. Energy dispersal
// =========================================================================
void testDispersal() {
    std::printf("=== 7: energy dispersal ===\n");
    const uint8_t mi = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const size_t D = 100, S = symbolsFor(D, mi, 5);
    const LinkFrameConfig cfg = makeCfg(D, S);
    const LinkFrameGeometry g = linkFrameGeometry(cfg, mi);
    for (int variant = 0; variant < 2; ++variant) {
        std::vector<ComplexBuf> frames;
        LinkFrameEncoder enc(cfg);
        LinkPacketizer pz;
        std::vector<uint8_t> zeros(variant == 0 ? 1 : 100, 0);
        for (unsigned f = 0; f < 20; ++f) {
            const size_t want = variant == 0 ? 1 : g.payload_bytes_per_frame / 104 + 2   /* 104 = on-air size of a 100-byte packet */;
            for (size_t i = 0; i < want; ++i) pz.push(0, zeros.data(), zeros.size());
            ComplexBuf cells;
            enc.encodeFrame(mi, static_cast<uint8_t>(f), pz, cells);
            pz.clear();
            frames.push_back(std::move(cells));
        }
        double sr = 0, si = 0;
        size_t n = 0;
        for (const auto& fr : frames) for (const auto& c : fr) { sr += c.real(); si += c.imag(); ++n; }
        const double sigma = std::sqrt(0.5 / static_cast<double>(n));
        const double mr = sr / static_cast<double>(n), mim = si / static_cast<double>(n);
        bool distinct = true;
        for (size_t i = 0; i < frames.size(); ++i)
            for (size_t j = i + 1; j < frames.size(); ++j) distinct = distinct && frames[i] != frames[j];
        std::printf("  %s: mean (%.4f, %.4f), 3 sigma = %.4f, distinct frames %s\n",
                    variant == 0 ? "mostly padding" : "full of zero packets", mr, mim, 3 * sigma,
                    distinct ? "yes" : "NO");
        check(std::fabs(mr) <= 3 * sigma && std::fabs(mim) <= 3 * sigma, "cell mean within 3 sigma of zero");
        check(distinct, "no two frames have equal cells");
    }
}

// =========================================================================
// 8. PLS fallback
// =========================================================================
void testFallback() {
    std::printf("=== 8: PLS fallback ===\n");
    Rng rng(0x8888);
    const uint8_t mi = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_3_4, 1));
    const size_t D = 100, S = symbolsFor(D, mi, 4);
    const LinkFrameConfig cfg = makeCfg(D, S);
    const LinkFrameGeometry g = linkFrameGeometry(cfg, mi);
    LinkFrameEncoder enc(cfg);
    LinkFrameDecoder dec(cfg);
    LinkPacketizer pz;
    Pushed pushed;
    fillQueue(rng, pz, pushed, 5 * g.payload_bytes_per_frame, 20, 300);
    LinkDepacketizer dz;
    ComplexBuf c0, c1, c2;
    enc.encodeFrame(mi, 5, pz, c0);
    enc.encodeFrame(mi, 6, pz, c1);
    enc.encodeFrame(mi, 7, pz, c2);
    std::vector<float> nv(c0.size(), 0.02f);
    const LinkFrameResult r0 = dec.decodeFrame(c0.data(), nv.data(), c0.size(), nullptr, dz);
    check(r0.pls_ok && r0.counter_used == 5 && r0.codewords_ok == g.codewords, "first frame, PLS ok");
    // Corrupt the PLS of frame 1 with noise: fallback decodes it with counter 6.
    for (size_t i = 0; i < 128; ++i) c1[i] = ComplexSample(rng.gauss(), rng.gauss());
    const LinkFrameResult r1 = dec.decodeFrame(c1.data(), nv.data(), c1.size(), &mi, dz);
    check(!r1.pls_ok && r1.used_fallback && r1.counter_used == 6 && r1.codewords_ok == g.codewords,
          "second frame decodes through the fallback mode");
    // Third frame has a good PLS again and the counter is as expected.
    const LinkFrameResult r2 = dec.decodeFrame(c2.data(), nv.data(), c2.size(), &mi, dz);
    check(r2.pls_ok && !r2.used_fallback && r2.counter_as_expected && r2.codewords_ok == g.codewords,
          "third frame, PLS ok, counter as expected");
    std::vector<size_t> idx;
    const auto got = drain(dz);
    check(matchInOrder(got, pushed.pkts, idx) && !got.empty() && idx.front() == 0,
          "packets of all three frames arrive");
    size_t n_expected = 0;
    for (size_t e : pushed.end) if (e <= 3 * g.payload_bytes_per_frame - 3 * g.codewords) ++n_expected;
    check(got.size() >= n_expected, "no packet of the fallback frame is missing");
    std::printf("  %zu packets over three frames, fallback frame decoded %zu / %zu codewords\n",
                got.size(), r1.codewords_ok, r1.codewords);

    // A wrong plan (different interleaver seed) is refused by the PLS plan check.
    LinkFrameConfig other = cfg;
    other.interleaver_seed ^= 0x1234u;
    if (linkPlanCheck(other) != linkPlanCheck(cfg)) {
        LinkFrameDecoder dec2(other);
        LinkDepacketizer dz2;
        pz.clear();
        fillQueue(rng, pz, pushed, pushed.total + g.payload_bytes_per_frame, 20, 300);
        ComplexBuf c3;
        enc.encodeFrame(mi, 8, pz, c3);
        const LinkFrameResult r3 = dec2.decodeFrame(c3.data(), nv.data(), c3.size(), nullptr, dz2);
        check(!r3.pls_ok, "PLS from a different plan is refused");
    }
}

// =========================================================================
// 9. Counter rule, skipped frames, input checks, PLS soft values
// =========================================================================
void destroyPls(ComplexBuf& cells, std::vector<float>& nv) {
    for (size_t i = 0; i < 128; ++i) { cells[i] = ComplexSample(0, 0); nv[i] = 1e6f; }
}

void testCounterRule() {
    std::printf("=== 9: counter rule, skipped frames, input checks ===\n");
    Rng rng(0x9999);
    const uint8_t mi = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const size_t D = 100, S = symbolsFor(D, mi, 5);
    const LinkFrameConfig cfg = makeCfg(D, S);
    const LinkFrameGeometry g = linkFrameGeometry(cfg, mi);

    // Frames 0..3 carry counters 10..13. Frame 1 never reaches the decoder;
    // frames 2 and 3 lose their PLS and are decoded by the fallback mode.
    for (int variant = 0; variant < 2; ++variant) {
        LinkFrameEncoder enc(cfg);
        LinkFrameDecoder dec(cfg);
        LinkPacketizer pz;
        Pushed pushed;
        fillQueue(rng, pz, pushed, 6 * g.payload_bytes_per_frame, 20, 300);
        LinkDepacketizer dz;
        ComplexBuf f[4];
        for (unsigned i = 0; i < 4; ++i) enc.encodeFrame(mi, static_cast<uint8_t>(10 + i), pz, f[i]);
        std::vector<float> nv(f[0].size(), 0.02f);
        const LinkFrameResult r0 = dec.decodeFrame(f[0].data(), nv.data(), f[0].size(), &mi, dz);
        check(r0.pls_ok && r0.codewords_ok == g.codewords, "frame 0 decodes");
        if (variant == 0) dec.onFramesSkipped(1, dz);                       // reported to the decoder
        else              dz.onLost(static_cast<unsigned>(g.codewords));    // reported to the sink only
        destroyPls(f[2], nv);
        const LinkFrameResult r2 = dec.decodeFrame(f[2].data(), nv.data(), f[2].size(), &mi, dz);
        nv.assign(f[3].size(), 0.02f);
        destroyPls(f[3], nv);
        const LinkFrameResult r3 = dec.decodeFrame(f[3].data(), nv.data(), f[3].size(), &mi, dz);
        if (variant == 0) {
            check(r2.used_fallback && r2.counter_used == 12 && r2.codewords_ok == g.codewords &&
                  r3.used_fallback && r3.counter_used == 13 && r3.codewords_ok == g.codewords,
                  "skip reported: fallback frames decode with the right counter");
            check(dz.stats().containers_lost == g.codewords,
                  "skip reported to the sink as one frame of containers");
        } else {
            check(r2.codewords_ok == 0 && r3.codewords_ok == 0,
                  "skip not reported to the decoder: fallback frames fail (the old behavior)");
        }
    }

    // A genuine counter jump (transmitter restart): the first frame with the new
    // counter is rejected, the second is accepted and decodes.
    {
        LinkFrameEncoder enc(cfg);
        LinkFrameDecoder dec(cfg);
        LinkPacketizer pz;
        Pushed pushed;
        fillQueue(rng, pz, pushed, 8 * g.payload_bytes_per_frame, 20, 300);
        LinkDepacketizer dz;
        const uint8_t ctrs[5] = {20, 21, 0, 1, 2};
        LinkFrameResult r[5];
        for (unsigned i = 0; i < 5; ++i) {
            ComplexBuf cells;
            enc.encodeFrame(mi, ctrs[i], pz, cells);
            std::vector<float> nv(cells.size(), 0.02f);
            r[i] = dec.decodeFrame(cells.data(), nv.data(), cells.size(), nullptr, dz);
        }
        check(r[0].pls_ok && r[1].pls_ok && r[1].counter_as_expected, "tracking before the restart");
        check(!r[2].pls_ok && r[2].pls_rejected && !r[2].decoded && r[2].pls.counter == 0,
              "first frame after the restart is rejected, not decoded");
        check(r[3].pls_ok && !r[3].counter_as_expected && r[3].codewords_ok == g.codewords,
              "second frame after the restart re-synchronizes and decodes");
        check(r[4].pls_ok && r[4].counter_as_expected && r[4].codewords_ok == g.codewords,
              "third frame is tracked as usual");
    }

    // A false PLS (valid word, wrong counter) between good frames never moves
    // the tracked counter; the next real frame is accepted as expected.
    {
        LinkFrameEncoder enc(cfg);
        LinkFrameDecoder dec(cfg);
        LinkPacketizer pz;
        Pushed pushed;
        fillQueue(rng, pz, pushed, 8 * g.payload_bytes_per_frame, 20, 300);
        LinkDepacketizer dz;
        const uint8_t ctrs[3] = {30, 55, 32};      // frame 1 carries a counter that is not 31
        LinkFrameResult r[3];
        for (unsigned i = 0; i < 3; ++i) {
            ComplexBuf cells;
            enc.encodeFrame(mi, ctrs[i], pz, cells);
            std::vector<float> nv(cells.size(), 0.02f);
            r[i] = dec.decodeFrame(cells.data(), nv.data(), cells.size(), nullptr, dz);
        }
        check(r[1].pls_rejected && r[2].pls_ok && r[2].counter_as_expected && r[2].codewords_ok == g.codewords,
              "a PLS with the wrong counter is rejected and the next frame is accepted as expected");
    }

    // Fallback before any counter was seen is flagged.
    {
        LinkFrameEncoder enc(cfg);
        LinkFrameDecoder dec(cfg);
        LinkPacketizer pz;
        Pushed pushed;
        fillQueue(rng, pz, pushed, 4 * g.payload_bytes_per_frame, 20, 300);
        LinkDepacketizer dz;
        ComplexBuf cells;
        enc.encodeFrame(mi, 0, pz, cells);
        std::vector<float> nv(cells.size(), 0.02f);
        destroyPls(cells, nv);
        const LinkFrameResult r = dec.decodeFrame(cells.data(), nv.data(), cells.size(), &mi, dz);
        check(r.used_fallback && r.counter_unknown && r.codewords_ok == g.codewords,
              "fallback with no counter seen is flagged (counter 0 is right here)");
    }

    // A cell count that does not match the frame is refused.
    {
        LinkFrameEncoder enc(cfg);
        LinkFrameDecoder dec(cfg);
        LinkPacketizer pz;
        Pushed pushed;
        fillQueue(rng, pz, pushed, 4 * g.payload_bytes_per_frame, 20, 300);
        LinkDepacketizer dz;
        ComplexBuf cells;
        enc.encodeFrame(mi, 0, pz, cells);
        std::vector<float> nv(cells.size(), 0.02f);
        const LinkFrameResult r = dec.decodeFrame(cells.data(), nv.data(), cells.size() - 1, nullptr, dz);
        check(r.bad_input && !r.decoded && !r.pls_ok && dz.stats().containers_lost == 1,
              "a wrong cell count is refused and reported lost");
    }

    // PLS soft values: a huge cell or a broken variance does not defeat a clean PLS.
    {
        const uint8_t plan = linkPlanCheck(cfg);
        LinkPls p; p.mode = mi; p.counter = 5; p.plan_check = plan;
        ComplexSample cells[128];
        linkPlsEncode(p, 1, cells);
        float nv[128];
        for (auto& v : nv) v = 0.1f;
        cells[7] = ComplexSample(-1e30f, 0.f); nv[7] = 0.f;      // zero variance: erasure
        cells[9] = ComplexSample(-1e30f, 0.f); nv[9] = 1e-6f;    // huge and confident: clamped
        nv[20] = -1.f;                                           // negative variance: erasure
        LinkPls got;
        check(linkPlsDecode(cells, nv, 1, plan, got) && got.mode == mi && got.counter == 5,
              "clean PLS survives a huge cell, a zero variance and a negative variance");
    }
}

} // anonymous

// =========================================================================
// 10. Packet CRC-16 and the 32-container splice (RB-07)
// =========================================================================
uint16_t refCrc16(const uint8_t* d, size_t len) {   // independent CRC-16/CCITT-FALSE
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        c = static_cast<uint16_t>(c ^ (d[i] << 8));
        for (int b = 0; b < 8; ++b) c = static_cast<uint16_t>((c & 0x8000) ? (c << 1) ^ 0x1021 : (c << 1));
    }
    return c;
}

void testPacketCrc() {
    std::printf("=== 10: packet CRC-16 and the 32-container splice ===\n");
    {
        const char* kat = "123456789";
        check(refCrc16(reinterpret_cast<const uint8_t*>(kat), 9) == 0x29B1,
              "reference CRC-16/CCITT-FALSE known answer 0x29B1");
    }
    // Wire format: header, data, CRC-16 big-endian over header and data.
    {
        LinkPacketizer pz;
        const uint8_t d[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
        pz.push(5, d, 9);
        check(pz.queuedBytes() == 9 + 2 + kLinkPacketCrcBytes, "queuedBytes counts header, data and CRC");
        std::vector<uint8_t> c(20);
        uint16_t ptr = 0;
        const size_t taken = pz.fillContainer(c.data(), c.size(), ptr);
        const uint16_t crc = refCrc16(c.data(), 2 + 9);
        check(taken == 13 && ptr == 0 && c[0] == (5 << 5) && c[1] == (9 << 2) &&
              c[11] == (crc >> 8) && c[12] == (crc & 0xFF) && c[13] == 0,
              "packet on the wire: header, 9 data bytes, CRC-16, then padding");
        LinkDepacketizer dz;
        dz.onContainer(c.data(), c.size(), ptr, 0);
        const auto got = drain(dz);
        check(got.size() == 1 && got[0].stream == 5 && got[0].data.size() == 9 &&
              dz.stats().packet_crc_failures == 0, "packet with a good CRC is delivered");
        // The same container with a flipped data byte (container CRC not involved here).
        std::vector<uint8_t> bad = c;
        bad[6] ^= 0x10;
        LinkDepacketizer dz2;
        dz2.onContainer(bad.data(), bad.size(), ptr, 0);
        check(drain(dz2).empty() && dz2.stats().packet_crc_failures == 1,
              "a corrupted packet is dropped and counted");
    }
    // The splice. 20-byte containers, packets of 4 data bytes (8 on air): the
    // layout repeats every two containers, so after an unreported loss of
    // exactly 32 containers the sequence number matches and the tail of an old
    // packet is completed with the wrong bytes.
    {
        const size_t D = 20, N = 40;
        LinkPacketizer pz;
        std::vector<LinkPacket> pushed;
        for (unsigned i = 0; i < 4 * N; ++i) {
            LinkPacket pk;
            pk.stream = static_cast<uint8_t>(i % 8);
            pk.data = {static_cast<uint8_t>(i), static_cast<uint8_t>(i * 7 + 1),
                       static_cast<uint8_t>(i * 13 + 5), static_cast<uint8_t>(0xA0 ^ i)};
            pz.push(pk.stream, pk.data.data(), pk.data.size());
            pushed.push_back(pk);
        }
        LinkDepacketizer dz;
        for (size_t c = 0; c < N; ++c) {
            std::vector<uint8_t> buf(D);
            uint16_t ptr = 0;
            pz.fillContainer(buf.data(), buf.size(), ptr);
            const bool gone = (c >= 1 && c <= 32);   // exactly 32 containers, not reported
            if (!gone) dz.onContainer(buf.data(), buf.size(), ptr, static_cast<uint8_t>(c & 31));
        }
        const auto got = drain(dz);
        std::vector<size_t> idx;
        check(!got.empty() && matchInOrder(got, pushed, idx),
              "after an unreported loss of 32 containers every delivered packet is an original");
        check(dz.stats().packet_crc_failures >= 1,
              "the spliced packet reached the CRC and was rejected");
        check(dz.stats().seq_gaps == 0, "the sequence number did not see the loss (32 = 0 mod 32)");
        std::printf("  %zu packets delivered, %llu CRC failures, %llu bad containers\n", got.size(),
                    static_cast<unsigned long long>(dz.stats().packet_crc_failures),
                    static_cast<unsigned long long>(dz.stats().bad_containers));
    }
}

// =========================================================================
// 11. Bit-permutation selector (LinkMode::bit_perm)
// =========================================================================
void testBitPerm() {
    std::printf("=== 11: bit-permutation selector ===\n");
    // The seven modes on which the BitInterleaver order measured better.
    bool table_as_measured = true;
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const bool old_order = (i == 26 || i == 29 || i == 38 || i == 39 ||
                                i == 41 || i == 42 || i == 43);
        if (const LinkMode* m = linkMode(static_cast<uint8_t>(i)))
            table_as_measured = table_as_measured && m->bit_perm == (old_order ? 1 : 0);
    }
    check(table_as_measured,
          "bit_perm is 1 on modes 26, 29, 38, 39, 41, 42, 43 and 0 on every other mode");
    const uint8_t modes[2] = {static_cast<uint8_t>(findMode(Modulation::QAM16, FECRate::Rate_1_2, 1)),
                              kLinkModeLowRateFrom};
    for (uint8_t mi : modes) {
        Rng rng(0x7001u + mi);
        const size_t D = 71, S = symbolsFor(D, mi, 3);
        const LinkFrameConfig cfg = makeCfg(D, S);
        const LinkFrameGeometry g = linkFrameGeometry(cfg, mi);
        std::vector<ComplexBuf> tx(2);
        Pushed pushed;
        LinkPacketizer base;
        fillQueue(rng, base, pushed, 2 * g.payload_bytes_per_frame, 20, 200);
        for (int sel = 0; sel < 2; ++sel) {
            linkTestOverrideBitPerm(mi, sel);
            LinkPacketizer pz = base;
            LinkFrameEncoder enc(cfg);
            check(enc.encodeFrame(mi, 4, pz, tx[static_cast<size_t>(sel)]), "encode");
        }
        check(tx[0] != tx[1], "selector 1 sends a different bit order than selector 0");
        // arms: TX selector / RX selector = 0/0, 1/1, 1/0
        const int txs[3] = {0, 1, 1}, rxs[3] = {0, 1, 0};
        for (int arm = 0; arm < 3; ++arm) {
            linkTestOverrideBitPerm(mi, rxs[arm]);
            LinkFrameDecoder dec(cfg);
            LinkDepacketizer dz;
            const ComplexBuf& cells = tx[static_cast<size_t>(txs[arm])];
            std::vector<float> nv(cells.size(), 0.01f);
            const LinkFrameResult r = dec.decodeFrame(cells.data(), nv.data(), cells.size(), nullptr, dz);
            std::printf("  mode %u: tx selector %d, rx selector %d: %zu / %zu codewords\n", mi,
                        txs[arm], rxs[arm], r.codewords_ok, r.codewords);
            if (arm < 2) check(r.pls_ok && r.codewords_ok == r.codewords && r.codewords > 0,
                               "round trip with matching selectors");
            else         check(r.codewords_ok == 0, "mismatched selectors do not decode");
        }
        linkTestOverrideBitPerm(mi, -1);
    }
}

// =========================================================================
// Loss points of the modes that decide the PLS copy count
//   link_frame_test --losspoints <file>
// For each listed mode: Es/N0 at 1 % and 50 % codeword loss (RS and CRC
// acceptance, 400 codewords a point, 0.25 dB steps, log-linear interpolation,
// 8 PLS copies so that the PLS does not add to the loss). Written to <file>.
// Mode numbers after the file name restrict the run to those modes.
// =========================================================================
int measureLossPoints(const char* out_path, const std::vector<unsigned>& only) {
    struct Item { uint8_t mode; double start; };
    const Item items[] = {
        {0, -11.0}, {1, -8.0}, {2, -9.0}, {3, -6.0}, {4, -4.0}, {5, -3.0}, {6, -2.0}, {7, -1.0},
        {8, -2.0}, {9, -1.0}, {10, 0.0}, {11, 1.0}, {12, 2.0},
        {48, -8.0}, {49, -5.0}, {50, -7.0}, {51, -4.0},
    };
    FILE* f = std::fopen(out_path, "w");
    if (!f) { std::fprintf(stderr, "cannot write %s\n", out_path); return 2; }
    std::fprintf(f, "Es/N0 (dB) at 1 %% and 50 %% codeword loss, 400 codewords a point, 0.25 dB steps, 8 PLS copies\n"
                    "mode  modulation rate repeat | 1 %% loss | 50 %% loss\n");
    int bad = 0;
    for (const Item& it : items) {
        if (!only.empty() && std::find(only.begin(), only.end(), static_cast<unsigned>(it.mode)) == only.end()) continue;
        const LinkMode* m = linkMode(it.mode);
        if (!m) { ++bad; continue; }
        std::vector<std::pair<double, double>> pts;
        sweep(it.mode, it.start, 400, 10, 8, pts, 9.0);
        const double l1 = crossing(pts, 0.01), l50 = crossing(pts, 0.5);
        std::printf("  mode %u: 1 %% at %.2f dB, 50 %% at %.2f dB\n", static_cast<unsigned>(it.mode), l1, l50);
        std::fflush(stdout);
        std::fprintf(f, "%4u  mod %u rate %u repeat %u | %8.2f | %8.2f\n", static_cast<unsigned>(it.mode),
                     static_cast<unsigned>(m->mod), static_cast<unsigned>(m->rate),
                     static_cast<unsigned>(m->repeat), l1, l50);
        if (std::isnan(l1) || std::isnan(l50)) ++bad;
    }
    std::fclose(f);
    std::printf("loss points written to %s (%d not found)\n", out_path, bad);
    return bad ? 1 : 0;
}

// =========================================================================
// 11. Depacketizer: the pending-packet cap and onStreamBreak
// =========================================================================
void testDepacketizerLimits() {
    std::printf("=== 11: depacketizer cap and stream break ===\n");
    const size_t D = 64;
    auto packetWithId = [](uint32_t id, size_t len, uint8_t fill) {
        LinkPacket p;
        p.stream = static_cast<uint8_t>(id % 7);
        p.data.assign(len, fill);
        std::memcpy(p.data.data(), &id, 4);
        return p;
    };
    auto idOf = [](const LinkPacket& p) { uint32_t id = 0; std::memcpy(&id, p.data.data(), 4); return id; };
    // The cap. N packets of 4 data bytes (8 on the wire, 8 per container),
    // fed without a single pop().
    {
        const size_t N = kLinkMaxPendingPackets + 100;
        LinkPacketizer pz;
        for (uint32_t i = 0; i < N; ++i) { const LinkPacket p = packetWithId(i, 4, 0); pz.push(p.stream, p.data.data(), p.data.size()); }
        LinkDepacketizer dz;
        size_t c = 0, max_avail = 0;
        while (!pz.empty()) {
            std::vector<uint8_t> buf(D);
            uint16_t ptr = 0;
            pz.fillContainer(buf.data(), buf.size(), ptr);
            dz.onContainer(buf.data(), buf.size(), ptr, static_cast<uint8_t>(c++ & 31));
            max_avail = std::max(max_avail, dz.available());
        }
        std::printf("  %zu packets fed unread: %zu waiting (cap %zu), %llu dropped, %llu counted\n", N, dz.available(),
                    kLinkMaxPendingPackets, static_cast<unsigned long long>(dz.stats().packets_dropped_full),
                    static_cast<unsigned long long>(dz.stats().packets));
        check(max_avail == kLinkMaxPendingPackets && dz.available() == kLinkMaxPendingPackets,
              "no more than kLinkMaxPendingPackets wait for pop()");
        check(dz.stats().packets_dropped_full == N - kLinkMaxPendingPackets,
              "packets_dropped_full counts every packet over the cap");
        check(dz.stats().packets == N, "stats().packets still counts every complete packet");
        const auto got = drain(dz);
        bool consecutive = got.size() == kLinkMaxPendingPackets;
        for (size_t i = 0; i < got.size(); ++i)
            if (idOf(got[i]) != N - kLinkMaxPendingPackets + i) { consecutive = false; break; }
        check(consecutive, "the oldest packets were dropped: the newest kLinkMaxPendingPackets come out in order");
        // A consumer that keeps popping loses nothing.
        LinkPacketizer pz2;
        for (uint32_t i = 0; i < N; ++i) { const LinkPacket p = packetWithId(i, 4, 0); pz2.push(p.stream, p.data.data(), p.data.size()); }
        LinkDepacketizer dz2;
        size_t popped = 0; c = 0;
        while (!pz2.empty()) {
            std::vector<uint8_t> buf(D);
            uint16_t ptr = 0;
            pz2.fillContainer(buf.data(), buf.size(), ptr);
            dz2.onContainer(buf.data(), buf.size(), ptr, static_cast<uint8_t>(c++ & 31));
            LinkPacket p;
            while (dz2.pop(p)) ++popped;
        }
        check(popped == N && dz2.stats().packets_dropped_full == 0, "a consumer that pops loses nothing to the cap");
    }
    // onStreamBreak. A is 100 data bytes (104 on the wire), B and C are 10
    // (14 each): container 0 holds the first 64 bytes of A, container 1 the
    // last 40 of A, all of B and the first 10 bytes of C, container 2 the rest of C.
    {
        auto build = [&](std::vector<std::vector<uint8_t>>& cs, std::vector<uint16_t>& ptrs) {
            LinkPacketizer pz;
            for (uint32_t i = 0; i < 3; ++i) {
                const LinkPacket p = packetWithId(i, i == 0 ? 100 : 10, static_cast<uint8_t>(0x30 + i));
                pz.push(p.stream, p.data.data(), p.data.size());
            }
            for (int k = 0; k < 3; ++k) {
                cs.emplace_back(D);
                ptrs.push_back(0);
                pz.fillContainer(cs.back().data(), D, ptrs.back());
            }
        };
        std::vector<std::vector<uint8_t>> cs; std::vector<uint16_t> ptrs;
        build(cs, ptrs);
        LinkDepacketizer brk;
        brk.onContainer(cs[0].data(), D, ptrs[0], 0);
        brk.onStreamBreak();
        brk.onContainer(cs[1].data(), D, ptrs[1], 1);
        brk.onContainer(cs[2].data(), D, ptrs[2], 2);
        const auto got = drain(brk);
        std::printf("  stream break: %zu packets, %llu partials dropped, %llu containers lost, %llu seq gaps\n", got.size(),
                    static_cast<unsigned long long>(brk.stats().partials_dropped),
                    static_cast<unsigned long long>(brk.stats().containers_lost),
                    static_cast<unsigned long long>(brk.stats().seq_gaps));
        check(got.size() == 2 && idOf(got[0]) == 1 && idOf(got[1]) == 2 && got[0].data.size() == 10,
              "after onStreamBreak the packet cut by the break is gone and the packets that follow arrive intact");
        check(brk.stats().partials_dropped == 1, "the partial packet is counted as dropped");
        check(brk.stats().containers_lost == 0 && brk.stats().seq_gaps == 0,
              "onStreamBreak counts no container as lost (the frame counter reports those)");
        // The same stream with onLost(1) counts the container.
        LinkDepacketizer lost;
        lost.onContainer(cs[0].data(), D, ptrs[0], 0);
        lost.onLost(1);
        check(lost.stats().containers_lost == 1, "onLost counts the container (the difference onStreamBreak is for)");
        // A break with no partial packet drops nothing.
        LinkDepacketizer idle;
        idle.onStreamBreak();
        check(idle.stats().partials_dropped == 0 && idle.available() == 0, "a break with nothing in flight drops nothing");
    }
}

// Preamble long symbols: the rule, the loss points it reads, and the plan
// check that carries K.
void testPreambleLongSyms() {
    std::printf("=== preamble long symbols ===\n");
    const int qpsk_half = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    const int qam64_23  = linkModeFor(Modulation::QAM64, FECRate::Rate_2_3);
    check(qpsk_half >= 0 && qam64_23 >= 0, "the modes the loss points name exist");
    check(std::fabs(linkModeLossPointDb(0) - (-6.30f)) < 1e-6f, "loss point of mode 0 is -6.30");
    check(std::fabs(linkModeLossPointDb(48) - (-4.37f)) < 1e-6f, "loss point of mode 48 is -4.37");
    check(std::fabs(linkModeLossPointDb(static_cast<uint8_t>(qpsk_half)) - 2.38f) < 1e-6f, "loss point of QPSK 1/2 is 2.38");
    check(std::fabs(linkModeLossPointDb(static_cast<uint8_t>(qam64_23)) - 14.93f) < 1e-6f, "loss point of 64-QAM 2/3 is 14.93");
    check(std::isnan(linkModeLossPointDb(47)) && std::isnan(linkModeLossPointDb(60)), "an undefined mode has no loss point");
    bool all_finite = true;
    for (unsigned m = 0; m < kLinkModeCapacity; ++m)
        if (linkMode(static_cast<uint8_t>(m)) && !std::isfinite(linkModeLossPointDb(static_cast<uint8_t>(m)))) all_finite = false;
    check(all_finite, "every defined mode has a finite loss point");
    // Less robust modes never get a longer preamble than the more robust ones
    // of the same family.
    check(linkModeLossPointDb(48) > linkModeLossPointDb(0), "mode 48 loss point above mode 0");

    struct Row { uint8_t mode; size_t n; unsigned want; };
    const Row rows[] = {
        {48, 45, 5}, {48, 97, 3}, {48, 64, 4}, {48, 197, 2}, {0, 45, 8},
        {static_cast<uint8_t>(qpsk_half), 45, 2}, {static_cast<uint8_t>(qpsk_half), 64, 2},
        {0, 64, 6},       // the SSB plan at mode 0: 6 (design table)
        {0, 1, 0},        // one data carrier: 16 long symbols cannot be acquired (was 16)
        {static_cast<uint8_t>(qam64_23), 45, 2},
        // The acquisition minimum (K x n >= 2 ln(4 K H / 1e-6), H = 89 offset
        // hypotheses of the default accept range) over the loss-point rule.
        // Old values were the rule alone (2 for QPSK 1/2); the minimum used
        // ln(4 K / 1e-9) before it followed the search (9 on 6 carriers).
        {static_cast<uint8_t>(qpsk_half), 19, 3},   // old 2
        {static_cast<uint8_t>(qpsk_half), 10, 5},   // old 2
        {static_cast<uint8_t>(qpsk_half), 6, 8},    // old 2, then 9
        {48, 19, 12},                               // the rule is already above the minimum
    };
    for (const Row& r : rows) {
        char b[96];
        std::snprintf(b, sizeof b, "linkPreambleLongSymsFor(%u, %zu) = %u", static_cast<unsigned>(r.mode), r.n, r.want);
        check(linkPreambleLongSymsFor(r.mode, r.n) == r.want, b);
    }
    {
        // The minimum is the smallest K the acquisition check accepts, and the
        // rule never returns less. The check is the search's own threshold:
        // ln(4 K H / 1e-6) with H = 89 (accept range 16 plus the guard 6, half
        // subcarrier steps), twice over for the half of the statistic that is
        // left at 0 dB.
        check(preambleSearchHypotheses(kLinkDefaultAcceptRangeSubcarriers + kSearchGuardSubcarriers) == 89 &&
                  kAcquirePfaA == 1e-6,
              "the minimum's hypotheses and false-alarm probability are the search's");
        bool ok = true;
        for (size_t n = 1; n <= 300; ++n) {
            const unsigned m = linkPreambleMinLongSyms(n);
            if (m != 0) {
                ok = ok && m >= 2 && m * n >= 2.0 * std::log(4.0 * m * 89.0 / 1e-6) &&
                     (m == 2 || (m - 1) * n < 2.0 * std::log(4.0 * (m - 1) * 89.0 / 1e-6));
                ok = ok && linkPreambleLongSymsFor(48, n) >= m && linkPreambleLongSymsFor(48, n) <= 16;
            } else {
                ok = ok && linkPreambleLongSymsFor(48, n) == 0;
            }
        }
        check(ok, "linkPreambleMinLongSyms is the smallest K passing the acquisition check, 1 to 300 carriers");
        check(linkPreambleMinLongSyms(18) == 0 || linkPreambleMinLongSyms(18) > 2, "18 carriers need more than two");
        check(linkPreambleMinLongSyms(21) == 2 && linkPreambleMinLongSyms(20) == 3, "two long symbols need 21 data carriers (23 under the old 1e-9 threshold)");
        // A wider accept range has more hypotheses and needs a longer block.
        check(linkPreambleMinLongSyms(21, 100.0) > 2 && linkPreambleMinLongSyms(21, 0.0) == 2, "the minimum grows with the accept range");
    }
    check(linkPreambleLongSymsFor(48, 0) == 2, "no data carriers gives 2");
    check(linkPreambleLongSymsFor(47, 45) == 2, "an undefined floor mode gives 2");

    // Plan check: K = 2 keeps its value bit for bit (pinned; the nibbles were
    // printed from the plan-check code before K was added and K = 2 takes the
    // same path), K other than 2 changes it.
    struct Plan { size_t cells, syms; uint8_t copies; uint32_t seed; unsigned pin; };
    const Plan plans[] = {
        {45, 40, 1, 0x47574C4Bu, 0x1u}, {45, 40, 4, 0x47574C4Bu, 0xBu},
        {97, 30, 2, 0x47574C4Bu, 0xBu}, {197, 12, 3, 0x47574C4Bu, 0x8u},
        {64, 77, 6, 0x47574C4Bu, 0xFu}, {110, 25, 1, 0x12345678u, 0xAu},
        {45, 41, 1, 0x47574C4Bu, 0xDu}, {1024, 9, 2, 0x47574C4Bu, 0xDu},
    };
    std::printf("  K = 2 plan checks:");
    size_t changed = 0, total = 0;
    for (const Plan& p : plans) {
        LinkFrameConfig c;
        c.data_cells_per_symbol = p.cells; c.symbols_per_frame = p.syms;
        c.pls_copies = p.copies; c.interleaver_seed = p.seed;
        const unsigned two = linkPlanCheck(c);
        std::printf(" %X", two);
        if (p.pin != 0xFFu) check(two == p.pin, "the K = 2 plan check keeps its pinned value");
        for (unsigned k : {3u, 4u, 5u, 8u, 16u}) {
            LinkFrameConfig d = c;
            d.preamble_long_syms = static_cast<uint8_t>(k);
            ++total;
            if (linkPlanCheck(d) != two) ++changed;
        }
    }
    std::printf("\n");
    // 4 bits: 15 of 16 expected to change; allow the binomial spread.
    check(changed * 16 >= total * 13, "a K other than 2 changes the plan check in at least 13 of 16 plans");
    std::printf("  plan check changed by K != 2 in %zu of %zu cases\n", changed, total);
    LinkFrameConfig a;
    a.data_cells_per_symbol = 45; a.symbols_per_frame = 40;
    LinkFrameConfig b2 = a; b2.preamble_long_syms = 2;
    check(linkPlanCheck(a) == linkPlanCheck(b2), "an explicit K = 2 equals the default");
}

// The frame profile: what both ends derive from the declared modes alone.
void testFrameProfile() {
    std::printf("=== frame profile ===\n");
    const uint8_t m48 = 48;
    const uint8_t q12 = static_cast<uint8_t>(linkModeFor(Modulation::QPSK, FECRate::Rate_1_2));
    const uint8_t q64 = static_cast<uint8_t>(linkModeFor(Modulation::QAM64, FECRate::Rate_2_3));
    const uint8_t m0 = 0;
    OFDMParams fft64; fft64.fft_size = 64; fft64.sample_rate = 12000; fft64.cp_samples = 8;
    OFDMParams ssb; ssb.fft_size = 256; ssb.sample_rate = 8000;
    CarrierRun ssb_run; ssb_run.first_freq = -38; ssb_run.count = 77;
    ssb.explicit_runs = {ssb_run};
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz", fft64}, {"SSB FFT 256 at 8 kHz", ssb}, {"default 256 at 48 kHz", OFDMParams{}} };
    for (const P& p : ps) {
        const std::vector<uint8_t> set = {q12, m48, q64};
        const LinkFrameProfile a = linkFrameProfileFor(p.o, set, 0.100);
        char msg[200];
        std::snprintf(msg, sizeof msg, "%s: floor mode %d, K %u, %zu symbols, %u PLS copies", p.name, a.floor_mode,
                      static_cast<unsigned>(a.K), a.symbols, static_cast<unsigned>(a.pls_copies));
        std::printf("  %s\n", msg);
        check(a.floor_mode == m48 && a.pls_copies == linkPlsCopiesFor(m48), msg);
        const size_t nd = computeAllocation(p.o).dataCount();
        check(a.K == linkPreambleLongSymsFor(m48, nd) && a.K >= 2, "K is the floor mode's rule");
        // Order, duplicates, and the set sent never change the profile.
        const LinkFrameProfile b = linkFrameProfileFor(p.o, {q64, q12, m48, q12, m48}, 0.100);
        const LinkFrameProfile c = linkFrameProfileFor(p.o, {m48, q64, q12}, 0.100);
        check(a.K == b.K && a.symbols == b.symbols && a.pls_copies == b.pls_copies && a.floor_mode == b.floor_mode &&
              a.K == c.K && a.symbols == c.symbols && a.pls_copies == c.pls_copies && a.floor_mode == c.floor_mode,
              "the profile does not depend on the order or repetition of the declared set");
        // The frame holds the PLS and a codeword of every declared mode, and
        // is the longest of the per-mode frames.
        LinkFrameConfig fc; fc.data_cells_per_symbol = nd; fc.pls_copies = a.pls_copies;
        fc.preamble_long_syms = a.K; fc.symbols_per_frame = a.symbols;
        bool holds = true;
        size_t longest = 0;
        const double sym_s = p.o.symbolDuration();
        const size_t s0 = std::max<size_t>(1, static_cast<size_t>(std::ceil(0.100 / sym_s - 1e-9)));
        for (const uint8_t m : set) {
            const LinkFrameGeometry g = linkFrameGeometry(fc, m);
            holds = holds && g.ok && g.codewords >= 1;
            longest = std::max(longest, linkMinFrameSymbols(fc, m, s0));
        }
        check(holds && a.symbols == longest && static_cast<double>(a.symbols) * sym_s >= 0.100 - 1e-9,
              "the frame holds a codeword of every declared mode and is the longest of the per-mode frames");
        // A single declared mode is its own floor.
        const LinkFrameProfile one = linkFrameProfileFor(p.o, {q12}, 0.100);
        check(one.floor_mode == q12 && one.pls_copies == linkPlsCopiesFor(q12) && one.K == linkPreambleLongSymsFor(q12, nd),
              "a set of one mode takes that mode's floor, K, and PLS copies");
        // A more robust mode in the set lengthens or keeps the frame and never
        // shortens it.
        const LinkFrameProfile deep = linkFrameProfileFor(p.o, {q12, m0}, 0.100);
        check(deep.floor_mode == m0 && deep.symbols >= one.symbols && deep.pls_copies == linkPlsCopiesFor(m0),
              "adding the most robust mode moves the floor to it and does not shorten the frame");
        // Same plan, two ends: equal profile, equal plan check. The adaptive
        // cap of either end is not an input.
        LinkFrameConfig ea = fc, eb;
        const LinkFrameProfile far_end = linkFrameProfileFor(p.o, {q64, m48, q12}, 0.100);
        eb.data_cells_per_symbol = nd; eb.symbols_per_frame = far_end.symbols;
        eb.pls_copies = far_end.pls_copies; eb.preamble_long_syms = far_end.K;
        check(linkPlanCheck(ea) == linkPlanCheck(eb), "two ends with the same plan get the same plan check");
        // Overrides win; an override that holds no codeword of a declared mode is refused.
        const LinkFrameProfile ov = linkFrameProfileFor(p.o, set, 0.100, 7, a.symbols + 3);
        check(ov.K == 7 && ov.symbols == a.symbols + 3 && ov.floor_mode == a.floor_mode && ov.pls_copies == a.pls_copies,
              "the K and frame-length overrides win");
        const LinkFrameProfile ovk = linkFrameProfileFor(p.o, set, 0.100, 3, 0);
        check(ovk.K == 3 && ovk.symbols == a.symbols, "an override of K alone leaves the frame length");
        bool threw = false;
        try { (void)linkFrameProfileFor(p.o, set, 0.100, 0, 1); } catch (const std::invalid_argument&) { threw = true; }
        check(threw, "a frame length that holds no codeword of a declared mode is refused");
    }
    bool t1 = false, t2 = false, t3 = false, t4 = false;
    try { (void)linkFrameProfileFor(OFDMParams{}, {}, 0.100); } catch (const std::invalid_argument&) { t1 = true; }
    try { (void)linkFrameProfileFor(OFDMParams{}, {47}, 0.100); } catch (const std::invalid_argument&) { t2 = true; }
    try { (void)linkFrameProfileFor(OFDMParams{}, {8}, 0.100, 17, 0); } catch (const std::invalid_argument&) { t3 = true; }
    try { (void)linkFrameProfileFor(OFDMParams{}, {8}, 0.100, 1, 0); } catch (const std::invalid_argument&) { t4 = true; }
    check(t1 && t2 && t3 && t4, "an empty set, an undefined mode, and a K outside 2 to 16 are refused");
}

// The preamble length and the PLS copies of a profile cover every declared
// mode, whichever table ranks the modes: the required Es/N0 and the loss point
// disagree on some pairs, and the floor must not depend on that.
void testFloorOrdering() {
    std::printf("=== frame profile covers every declared mode ===\n");
    // Pairs of defined modes whose two rankings disagree (a pair counts when the
    // mode with the lower required Es/N0 has the higher loss point).
    size_t inverted = 0, pairs = 0;
    for (unsigned a = 0; a < kLinkModeCapacity; ++a) {
        const LinkMode* la = linkMode(static_cast<uint8_t>(a));
        if (!la) continue;
        for (unsigned b = a + 1; b < kLinkModeCapacity; ++b) {
            const LinkMode* lb = linkMode(static_cast<uint8_t>(b));
            if (!lb) continue;
            ++pairs;
            const double ra = linkModeRequiredEsN0Db(la->mod, la->rate, la->repeat);
            const double rb = linkModeRequiredEsN0Db(lb->mod, lb->rate, lb->repeat);
            const double pa = linkModeLossPointDb(static_cast<uint8_t>(a));
            const double pb = linkModeLossPointDb(static_cast<uint8_t>(b));
            if ((ra < rb && pa > pb) || (rb < ra && pb > pa)) {
                ++inverted;
                std::printf("    modes %u (required %.2f dB, loss point %.2f dB) and %u (%.2f dB, %.2f dB)\n", a, ra, pa, b, rb, pb);
            }
        }
    }
    std::printf("  %zu of %zu pairs of defined modes rank differently by required Es/N0 and by loss point\n",
                inverted, pairs);
    check(inverted > 0, "the two tables still disagree somewhere (this test is about that)");

    OFDMParams fft64; fft64.fft_size = 64; fft64.sample_rate = 12000; fft64.cp_samples = 8;
    OFDMParams ssb; ssb.fft_size = 256; ssb.sample_rate = 8000;
    CarrierRun ssb_run; ssb_run.first_freq = -38; ssb_run.count = 77;
    ssb.explicit_runs = {ssb_run};
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz", fft64}, {"SSB FFT 256 at 8 kHz", ssb} };
    const uint8_t ladder[] = {0, 1, 2, 3, 4, 5, 6, 7, 48, 49, 50, 51};
    const size_t nl = sizeof ladder / sizeof ladder[0];
    for (const P& p : ps) {
        const size_t nd = computeAllocation(p.o).dataCount();
        size_t bad = 0, cases = 0, floor_bad = 0;
        std::string first_bad;
        auto probe = [&](const std::vector<uint8_t>& set) {
            ++cases;
            LinkFrameProfile prof;
            try { prof = linkFrameProfileFor(p.o, set, 0.100); } catch (const std::invalid_argument&) { return; }
            bool ok = true;
            float lowest = 1e9f;
            for (const uint8_t m : set) {
                if (prof.K < linkPreambleLongSymsFor(m, nd) || prof.pls_copies < linkPlsCopiesFor(m)) ok = false;
                lowest = std::min(lowest, linkModeLossPointDb(m));
            }
            // The reported floor is the declared mode with the lowest loss point.
            if (prof.floor_mode < 0 || linkModeLossPointDb(static_cast<uint8_t>(prof.floor_mode)) > lowest + 1e-6f)
                ++floor_bad;
            if (!ok) {
                ++bad;
                if (first_bad.empty()) {
                    first_bad = "{";
                    for (const uint8_t m : set) first_bad += std::to_string(m) + " ";
                    first_bad += "} K " + std::to_string(prof.K) + " copies " + std::to_string(prof.pls_copies);
                }
            }
        };
        for (size_t i = 0; i < nl; ++i)
            for (size_t j = i + 1; j < nl; ++j) {
                probe({ladder[i], ladder[j]});
                for (size_t k = j + 1; k < nl; k += 3) probe({ladder[i], ladder[j], ladder[k]});
            }
        std::printf("  %s: %zu declared sets, %zu with a K or PLS copy count below what one of its modes needs, "
                    "%zu with a floor that is not the lowest loss point%s%s\n",
                    p.name, cases, bad, floor_bad, first_bad.empty() ? "" : "; first: ", first_bad.c_str());
        check(bad == 0, "K and the PLS copies of every declared pair and triple are at least what each mode alone needs");
        check(floor_bad == 0, "the floor mode of a profile is the declared mode with the lowest loss point");
    }
    // What the correction moved: the profile the previous rule gave (floor by
    // required Es/N0, K and copies from that one mode) against the current one,
    // for every pair of modes that rank differently, on each plan, and for the
    // whole of the pairs and triples above.
    {
        OFDMParams fft128; fft128.fft_size = 128; fft128.sample_rate = 24000;
        struct Q { const char* name; OFDMParams o; };
        const Q qs[] = { {"FFT 64 at 12 kHz", fft64}, {"FFT 128 at 24 kHz", fft128}, {"SSB FFT 256 at 8 kHz", ssb},
                         {"default FFT 256 at 48 kHz", OFDMParams{}} };
        for (const Q& q : qs) {
            const size_t nd = computeAllocation(q.o).dataCount();
            const size_t s0 = std::max<size_t>(1, static_cast<size_t>(std::ceil(0.100 / q.o.symbolDuration() - 1e-9)));
            size_t moved = 0, total = 0;
            auto old_of = [&](const std::vector<uint8_t>& set, unsigned& K, unsigned& copies, size_t& symbols) {
                int fl = -1;
                double low = 0.0;
                for (const uint8_t m : set) {
                    const LinkMode* lm = linkMode(m);
                    const double s = linkModeRequiredEsN0Db(lm->mod, lm->rate, lm->repeat);
                    if (fl < 0 || s < low) { fl = m; low = s; }
                }
                K = linkPreambleLongSymsFor(static_cast<uint8_t>(fl), nd);
                copies = linkPlsCopiesFor(static_cast<uint8_t>(fl));
                LinkFrameConfig fc; fc.data_cells_per_symbol = nd; fc.pls_copies = static_cast<uint8_t>(copies);
                fc.preamble_long_syms = static_cast<uint8_t>(K);
                symbols = 0;
                for (const uint8_t m : set) symbols = std::max(symbols, linkMinFrameSymbols(fc, m, s0));
            };
            auto cmp = [&](const std::vector<uint8_t>& set, bool print) {
                unsigned oK = 0, oc = 0; size_t os = 0;
                LinkFrameProfile np;
                try { np = linkFrameProfileFor(q.o, set, 0.100); } catch (const std::invalid_argument&) { return; }
                old_of(set, oK, oc, os);
                ++total;
                const bool mv = oK != np.K || oc != np.pls_copies || os != np.symbols;
                if (mv) ++moved;
                if (print && mv)
                    std::printf("    %s {%u %u}: K %u -> %u, copies %u -> %u, symbols %zu -> %zu\n", q.name,
                                static_cast<unsigned>(set[0]), static_cast<unsigned>(set[1]), oK, static_cast<unsigned>(np.K), oc,
                                static_cast<unsigned>(np.pls_copies), os, np.symbols);
            };
            for (unsigned a = 0; a < kLinkModeCapacity; ++a)
                for (unsigned b = a + 1; b < kLinkModeCapacity; ++b) {
                    const LinkMode* la = linkMode(static_cast<uint8_t>(a));
                    const LinkMode* lb = linkMode(static_cast<uint8_t>(b));
                    if (!la || !lb) continue;
                    const double ra = linkModeRequiredEsN0Db(la->mod, la->rate, la->repeat);
                    const double rb = linkModeRequiredEsN0Db(lb->mod, lb->rate, lb->repeat);
                    const double pa = linkModeLossPointDb(static_cast<uint8_t>(a));
                    const double pb = linkModeLossPointDb(static_cast<uint8_t>(b));
                    if ((ra < rb && pa > pb) || (rb < ra && pb > pa))
                        cmp({static_cast<uint8_t>(a), static_cast<uint8_t>(b)}, true);
                }
            for (size_t i = 0; i < nl; ++i)
                for (size_t j = i + 1; j < nl; ++j) cmp({ladder[i], ladder[j]}, false);
            std::printf("  %s: %zu of %zu of the sets above (inverted pairs, then pairs of the 12-mode ladder) change K, "
                        "copies, or frame length\n", q.name, moved, total);
        }
    }
    // The case the ranking inversion broke: 5 (loss -0.25 dB) and 51 (-0.64 dB).
    const LinkFrameProfile both = linkFrameProfileFor(fft64, {5, 51}, 0.100);
    const LinkFrameProfile only51 = linkFrameProfileFor(fft64, {51}, 0.100);
    check(both.floor_mode == 51 && both.K >= only51.K && both.pls_copies >= only51.pls_copies,
          "modes 5 and 51 declared: the preamble is sized for mode 51");
}

// The offset hypotheses of the acquisition threshold: the search, the preamble
// length rule, and the plan validation count the same grid.
void testSearchHypothesesAgree() {
    std::printf("=== search hypotheses: one count for the search, the K rule, and the validation ===\n");
    OFDMParams fft64; fft64.fft_size = 64; fft64.sample_rate = 12000; fft64.cp_samples = 8;
    OFDMParams fft128; fft128.fft_size = 128; fft128.sample_rate = 24000;
    OFDMParams ssb; ssb.fft_size = 256; ssb.sample_rate = 8000;
    CarrierRun ssb_run; ssb_run.first_freq = -38; ssb_run.count = 77;
    ssb.explicit_runs = {ssb_run};
    OFDMParams big; big.fft_size = 4096; big.sample_rate = 192000;
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz", fft64}, {"FFT 128 at 24 kHz", fft128}, {"SSB FFT 256 at 8 kHz", ssb},
                     {"default FFT 256 at 48 kHz", OFDMParams{}}, {"FFT 4096 at 192 kHz", big} };
    const double range = kLinkDefaultAcceptRangeSubcarriers + kSearchGuardSubcarriers;
    for (const P& p : ps) {
        const SubcarrierAllocation al = computeAllocation(p.o);
        const size_t nd = al.dataCount();
        const size_t h_old = preambleSearchHypotheses(range);
        const size_t h_new = preambleSearchHypothesesFor(p.o, range);
        const unsigned k_old = linkPreambleMinLongSyms(nd);
        const unsigned k_new = linkPreambleMinLongSyms(p.o);
        const unsigned kp_old = linkPreambleLongSymsFor(48, nd);
        const unsigned kp_new = linkPreambleLongSymsFor(48, p.o);
        const unsigned kk = std::max(2u, k_new);
        const double thr_old = preambleSearchThresholdA(kp_old, h_old, kAcquirePfaA);
        const double thr_new = preambleSearchThresholdA(kp_new, h_new, kAcquirePfaA);
        std::printf("  %s: %zu data carriers, H %zu -> %zu, minimum K %u -> %u, K at mode 48 %u -> %u, "
                    "threshold of the K used %.2f -> %.2f, half the noiseless statistic %.1f -> %.1f\n",
                    p.name, nd, h_old, h_new, k_old, k_new, kp_old, kp_new, thr_old, thr_new,
                    0.5 * kp_old * static_cast<double>(nd), 0.5 * kp_new * static_cast<double>(nd));
        PreambleSearch search(p.o, kk, range);
        check(search.hypotheses() == h_new, "the search's grid is preambleSearchHypothesesFor");
        check(search.thresholdA(kAcquirePfaA) == preambleSearchThresholdA(kk, h_new, kAcquirePfaA),
              "the search's threshold uses that count");
        if (k_new != 0) {
            // The rule's K clears the threshold the search applies, and one fewer does not.
            check(static_cast<double>(k_new) * static_cast<double>(nd) >= 2.0 * search.thresholdA(kAcquirePfaA),
                  "the minimum K clears twice the search's own threshold");
            if (k_new > 2) {
                PreambleSearch fewer(p.o, k_new - 1u, range);
                check(static_cast<double>(k_new - 1u) * static_cast<double>(nd) < 2.0 * fewer.thresholdA(kAcquirePfaA),
                      "one long symbol fewer than the minimum does not");
            }
            // The validation of a plan agrees: the minimum is accepted, one fewer is refused.
            CarrierLinkConfig cfg = makeCarrierLinkConfig(p.o, 48, 0.100, 1.0, 48);
            cfg.frame.preamble_long_syms = static_cast<uint8_t>(std::max(2u, k_new));
            cfg.frame.symbols_per_frame = std::max<size_t>(cfg.frame.symbols_per_frame, 1);
            check(validateCarrierLinkConfig(cfg).find("cannot be acquired") == std::string::npos,
                  "the validation accepts the preamble the rule gives as the minimum");
            if (k_new > 2) {
                cfg.frame.preamble_long_syms = static_cast<uint8_t>(k_new - 1u);
                check(validateCarrierLinkConfig(cfg).find("cannot be acquired") != std::string::npos,
                      "the validation refuses one long symbol fewer than the minimum");
            }
        }
    }
    // A narrow plan whose data carriers put the minimum K between the two counts.
    size_t differ = 0, tried = 0;
    unsigned example_count = 0;
    for (int count = 14; count <= 60; ++count) {
        OFDMParams o; o.fft_size = 256; o.sample_rate = 8000;
        CarrierRun run; run.first_freq = -count / 2; run.count = static_cast<size_t>(count);
        o.explicit_runs = {run};
        size_t nd = 0;
        try { nd = computeAllocation(o).dataCount(); } catch (const std::exception&) { continue; }
        ++tried;
        if (linkPreambleMinLongSyms(nd) != linkPreambleMinLongSyms(o)) { ++differ; if (!example_count) example_count = static_cast<unsigned>(count); }
    }
    std::printf("  narrow plans (FFT 256, 14 to 60 carriers): the minimum K differs between the n_data count and the plan count on %zu of %zu\n",
                differ, tried);
    check(differ > 0, "on some narrow plan the plain count and the plan's count give different minimum K");
}

// The PLS search over plan checks: a PLS cut for another plan is found with the
// far end's check, a damaged one is not.
void testPlsFindPlanCheck() {
    std::printf("=== PLS plan-check search ===\n");
    std::mt19937 rng(0x504C53u);
    size_t found_all = 0, trials = 0, wrong_own = 0, bad_found = 0, bad_trials = 0;
    for (unsigned copies : {1u, 2u, 4u, 6u}) {
        for (unsigned check_v = 0; check_v < 16; ++check_v) {
            LinkPls pls;
            pls.mode = static_cast<uint8_t>(rng() % 8);
            pls.counter = static_cast<uint8_t>(rng() % 64);
            pls.plan_check = static_cast<uint8_t>(check_v);
            std::vector<ComplexSample> cells(kLinkPlsCellsPerCopy * copies);
            linkPlsEncode(pls, static_cast<uint8_t>(copies), cells.data());
            std::vector<float> llr(cells.size());
            for (size_t i = 0; i < cells.size(); ++i) llr[i] = 8.f * cells[i].real();
            LinkPls out;
            ++trials;
            const int v = linkPlsFindPlanCheck(llr.data(), static_cast<uint8_t>(copies), out);
            if (v == static_cast<int>(check_v) && out.mode == pls.mode && out.counter == pls.counter) ++found_all;
            // The receiver's own decode agrees with the search for the value found, and refuses another.
            LinkPls own;
            if (!linkPlsDecodeLlr(llr.data(), static_cast<uint8_t>(copies), static_cast<uint8_t>(check_v), own)) ++wrong_own;
            if (linkPlsDecodeLlr(llr.data(), static_cast<uint8_t>(copies), static_cast<uint8_t>((check_v + 1) & 15), own)) ++wrong_own;
            // Noise only: no word, in nearly every trial.
            std::vector<float> noise(cells.size());
            std::normal_distribution<float> nd(0.f, 8.f);
            for (float& x : noise) x = nd(rng);
            ++bad_trials;
            if (linkPlsFindPlanCheck(noise.data(), static_cast<uint8_t>(copies), out) >= 0) ++bad_found;
        }
    }
    std::printf("  found the plan check in %zu of %zu, own decode disagreed %zu times, noise passed %zu of %zu\n",
                found_all, trials, wrong_own, bad_found, bad_trials);
    check(found_all == trials, "the 16-value search finds every plan check of a clean PLS, every copy count");
    check(wrong_own == 0, "the receiver's own decode accepts its plan check and refuses another");
    check(bad_found * 100 <= bad_trials, "noise cells give no PLS word in at least 99 % of trials");
    LinkPls none;
    check(linkPlsFindPlanCheck(nullptr, 0, none) == -1, "zero copies give no word");
}

int main(int argc, char** argv) {
    if (argc >= 3 && std::string(argv[1]) == "--losspoints") {
        std::vector<unsigned> only;
        for (int i = 3; i < argc; ++i) only.push_back(static_cast<unsigned>(std::atoi(argv[i])));
        return measureLossPoints(argv[2], only);
    }
    if (argc != 1) { std::fprintf(stderr, "usage: link_frame_test [--losspoints <file> [mode ...]]\n"); return 2; }
    const auto t0 = std::chrono::steady_clock::now();
    testModeTable();
    testGeometry();
    testRoundTripAll();
    testLoss();
    testAwgn();
    testLowRate();
    testRepeat();
    testOfdm();
    testDispersal();
    testFallback();
    testCounterRule();
    testPacketCrc();
    testBitPerm();
    testDepacketizerLimits();
    testPreambleLongSyms();
    testFrameProfile();
    testFloorOrdering();
    testSearchHypothesesAgree();
    testPlsFindPlanCheck();
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("link_frame_test: %s (%d failed checks, %.1f s)\n",
                g_failures ? "FAILED" : "PASSED", g_failures, secs);
    return g_failures ? 1 : 0;
}
