/**
 * @file air_interleave_test.cpp
 * @brief The block and convolutional cell interleavers and de-interleavers
 *        (air_interleave.hpp): the golden vectors for the channel positions,
 *        the block order, and the convolutional start-up and flush; round
 *        trips with values and variances for every chunk size; the streaming
 *        interleaver against the closed-form positions; the burst spread;
 *        and controls that show each check fails on the defect it names.
 *
 * Run with the argument `--print` to list the pinned values as computed.
 */
#include "air_interleave.hpp"

#include "air_frame.hpp"
#include "link_frame.hpp"
#include "ofdm.hpp"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

using namespace gw;

namespace {

int  g_failures = 0;
bool g_print = false;

void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

void checkEq(uint64_t got, uint64_t want, const std::string& what) {
    if (got != want) {
        ++g_failures;
        std::printf("  FAIL: %s: got %" PRIu64 ", want %" PRIu64 "\n", what.c_str(), got, want);
    }
}

constexpr uint32_t kSeed = 0x47574C4Bu;   // today's default interleaver seed

// ---- plans ----------------------------------------------------------------

struct Setup {
    const char*   name = "";
    OFDMParams    ofdm;
    AirPlan       plan;
    AirFrame      frame;
    AirModeInfo   mode;
    AirInterleaver il;
};

OFDMParams paramsFft64() {
    OFDMParams p; p.fft_size = 64; p.sample_rate = 12000; p.cp_samples = 8; return p;
}
OFDMParams paramsFft128() {
    OFDMParams p; p.fft_size = 128; p.sample_rate = 24000; return p;
}
OFDMParams paramsDefault() { return OFDMParams(); }   // FFT 256 at 48 kHz

Setup makeSetup(const char* name, const OFDMParams& o, uint8_t mode, AirFraming fr) {
    Setup s;
    s.name = name;
    s.ofdm = o;
    s.plan = airPlanFromOfdm(o);
    s.frame = airFrame(s.plan);
    s.mode = airModeInfo(mode);
    s.il = airInterleaver(s.plan, s.mode, fr);
    return s;
}

// ---- cells and hashes -------------------------------------------------------

ComplexSample cellOf(uint64_t i) { return ComplexSample(static_cast<float>(i), -static_cast<float>(i)); }
float varOf(uint64_t i) { return 0.5f + static_cast<float>(i % 65536) / 64.0f; }
uint64_t indexOf(const ComplexSample& c) { return static_cast<uint64_t>(c.real()); }

uint32_t hashList(const std::vector<uint32_t>& v) {
    std::vector<uint8_t> b(v.size() * 4);
    for (size_t i = 0; i < v.size(); ++i)
        for (int k = 0; k < 4; ++k) b[i * 4 + k] = static_cast<uint8_t>(v[i] >> (8 * k));
    return crc32(b.data(), b.size());
}

void printList(const char* name, const std::vector<uint32_t>& v, size_t n) {
    std::printf("PIN %s first:", name);
    for (size_t i = 0; i < n && i < v.size(); ++i) std::printf(" %u", v[i]);
    std::printf(" hash: 0x%08X\n", hashList(v));
}

void checkPin(const std::vector<uint32_t>& got, const std::vector<uint32_t>& first, uint32_t hash,
              const std::string& what) {
    if (g_print) { printList(what.c_str(), got, first.size()); return; }
    bool ok = got.size() >= first.size();
    for (size_t i = 0; ok && i < first.size(); ++i) ok = (got[i] == first[i]);
    check(ok, what + ": first entries");
    if (hashList(got) != hash) {
        ++g_failures;
        std::printf("  FAIL: %s: hash 0x%08X, want 0x%08X\n", what.c_str(), hashList(got), hash);
    }
}

// ---- drivers ----------------------------------------------------------------

// Push `n` cells through a block stream in chunks, pulling after every push.
void driveBlock(AirBlockStream& s, const std::vector<ComplexSample>& in, const std::vector<float>& var,
                size_t chunk, std::vector<ComplexSample>& out, std::vector<float>& outvar, bool& stuck) {
    out.clear(); outvar.clear(); stuck = false;
    std::vector<ComplexSample> tmp(1 << 16);
    std::vector<float> tmpv(1 << 16);
    size_t pos = 0;
    while (pos < in.size()) {
        const size_t m = std::min(chunk, in.size() - pos);
        size_t off = 0;
        while (off < m) {
            const size_t t = s.push(in.data() + pos + off, var.data() + pos + off, m - off);
            off += t;
            while (s.ready() > 0) {
                const size_t k = s.pull(tmp.data(), tmpv.data(), tmp.size());
                out.insert(out.end(), tmp.begin(), tmp.begin() + k);
                outvar.insert(outvar.end(), tmpv.begin(), tmpv.begin() + k);
            }
            if (t == 0) { stuck = true; return; }
        }
        pos += m;
    }
}

// Count positions where either the value or the variance is not the expected input's.
size_t countMismatch(const std::vector<ComplexSample>& got, const std::vector<float>& gotvar,
                     size_t n) {
    size_t bad = 0;
    if (got.size() != n || gotvar.size() != n) return n + 1;
    for (size_t i = 0; i < n; ++i)
        if (got[i] != cellOf(i) || gotvar[i] != varOf(i)) ++bad;
    return bad;
}

std::vector<ComplexSample> countedCells(size_t n, uint64_t from = 0) {
    std::vector<ComplexSample> v(n);
    for (size_t i = 0; i < n; ++i) v[i] = cellOf(from + i);
    return v;
}
std::vector<float> countedVar(size_t n, uint64_t from = 0) {
    std::vector<float> v(n);
    for (size_t i = 0; i < n; ++i) v[i] = varOf(from + i);
    return v;
}

// Transmit `n` counted inputs from stream position `Q_s` in chunks of `chunk`. Channel cell k is
// channel position Q_s + k.
void txRun(AirConvInterleaver& tx, uint64_t Q_s, size_t n, size_t chunk,
           std::vector<ComplexSample>& chan, std::vector<uint8_t>& filler) {
    tx.start(Q_s);
    chan.assign(n, ComplexSample{});
    filler.assign(n, 0);
    size_t pos = 0;
    while (pos < n) {
        const size_t m = std::min(chunk, n - pos);
        const std::vector<ComplexSample> in = countedCells(m, Q_s + pos);
        tx.push(in.data(), nullptr, m, chan.data() + pos, filler.data() + pos);
        pos += m;
    }
}

// ---- vector 5 ---------------------------------------------------------------

void codewordPositions(const Setup& s, uint64_t w, std::vector<uint32_t>& pos) {
    const uint64_t C = s.mode.C;
    pos.resize(C);
    for (uint64_t i = 0; i < C; ++i)
        pos[i] = static_cast<uint32_t>(airConvChannelPosition(w * C + i, s.il.conv.B_c, s.il.conv.P));
}

void testVector5() {
    std::printf("[vector 5: channel positions of codewords 0, 1, 2 and the burst block]\n");
    const Setup def = makeSetup("default plan mode 48", paramsDefault(), 48, AirFraming::Broadcast);
    const Setup f64 = makeSetup("FFT 64 mode 12", paramsFft64(), 12, AirFraming::Broadcast);
    checkEq(def.il.conv.B_c, 2, "default m48 B_c");
    checkEq(def.il.conv.P, 2512, "default m48 P");
    checkEq(f64.il.conv.B_c, 2, "FFT 64 m12 B_c");
    checkEq(f64.il.conv.P, 574, "FFT 64 m12 P");

    // The quoted value: codeword 0 cell 1 at channel 2513, frame 0, symbol 12, cell 149.
    {
        const uint64_t X = airConvChannelPosition(1, 2, 2512);
        checkEq(X, 2513, "codeword 0 cell 1 channel position");
        const AirCell c = airCellOfIndex(def.frame.symbols, def.plan.data_cells, X);
        checkEq(c.frame, 0, "cell 1 frame");
        checkEq(c.symbol, 12, "cell 1 symbol");
        checkEq(c.carrier, 149, "cell 1 data carrier");
    }

    // The streaming transmitter puts the same cell there. A stream that has run since before
    // the superframe: start two periods of the branch earlier and look at the codewords.
    struct Pin { std::vector<uint32_t> first; uint32_t hash; };
    static const Pin defPins[3] = {
        {{0, 2513, 2, 2515, 4, 2517, 6, 2519}, 0xA2C72768u},
        {{2112, 4625, 2114, 4627, 2116, 4629, 2118, 4631}, 0x8BB911E3u},
        {{4224, 6737, 4226, 6739, 4228, 6741, 4230, 6743}, 0x9C0CBB29u}};
    static const Pin f64Pins[3] = {
        {{0, 575, 2, 577, 4, 579, 6, 581}, 0xB01D924Cu},
        {{540, 1115, 542, 1117, 544, 1119, 546, 1121}, 0xD658F0C1u},
        {{1080, 1655, 1082, 1657, 1084, 1659, 1086, 1661}, 0xC2C39383u}};
    const Setup* sets[2] = {&def, &f64};
    for (int k = 0; k < 2; ++k) {
        const Setup& s = *sets[k];
        for (uint64_t w = 0; w < 3; ++w) {
            std::vector<uint32_t> pos;
            codewordPositions(s, w, pos);
            const std::string nm = std::string(s.name) + " codeword " + std::to_string(w);
            const Pin& pin = (k == 0 ? defPins : f64Pins)[w];
            checkPin(pos, pin.first, pin.hash, nm);
            // Distinct positions, and the inverse mapping returns the input.
            std::vector<uint32_t> sorted = pos;
            std::sort(sorted.begin(), sorted.end());
            check(std::adjacent_find(sorted.begin(), sorted.end()) == sorted.end(), nm + ": positions distinct");
            bool inv = true;
            for (uint64_t i = 0; i < pos.size(); ++i)
                inv = inv && airConvInputOfChannel(pos[i], s.il.conv.B_c, s.il.conv.P) ==
                                 static_cast<int64_t>(w * s.mode.C + i);
            check(inv, nm + ": inverse mapping");
            // Streaming transmitter, whole first two codewords and a bit, from Q_s = 0.
            AirConvInterleaver tx(s.il.conv.B_c, s.il.conv.P);
            const size_t n = static_cast<size_t>(3 * s.mode.C + s.il.conv.D_il + 8);
            std::vector<ComplexSample> chan; std::vector<uint8_t> fl;
            txRun(tx, 0, n, 997, chan, fl);
            bool at = true;
            for (uint64_t i = 0; i < s.mode.C; ++i) {
                const uint64_t X = pos[i];
                if (X >= n || fl[X] || indexOf(chan[X]) != w * s.mode.C + i) at = false;
            }
            check(at, nm + ": streaming transmitter agrees with the positions");
        }
    }

    // The burst block of one codeword: default plan, mode 48, K_b = 1.
    {
        const Setup b = makeSetup("default plan mode 48 burst", paramsDefault(), 48, AirFraming::Burst);
        checkEq(b.il.K_b, 1, "burst K_b");
        const std::vector<uint32_t> perm = linkPermutation(2112, mix32(kSeed, 2112, 0xCE11));
        AirBlockPerm bp(kSeed, 2112);
        check(bp.perm() == perm, "AirBlockPerm is linkPermutation of mix32(seed, 2112, 0xCE11)");
        std::vector<uint32_t> sorted = perm;
        std::sort(sorted.begin(), sorted.end());
        bool isperm = true;
        for (uint32_t i = 0; i < 2112; ++i) isperm = isperm && sorted[i] == i;
        check(isperm, "burst permutation is a permutation of [0, 2112)");
        // Channel position t where perm[t] = i.
        std::vector<uint32_t> chanOf(2112);
        for (uint32_t t = 0; t < 2112; ++t) chanOf[perm[t]] = t;
        static const std::vector<uint32_t> first = {471, 1246, 918, 1316, 1605, 1849, 1572, 929, 1583, 759, 502, 401, 1756, 118, 208, 1376};
        checkPin(chanOf, first, 0x9DA15B6Cu, "burst block channel position of cell i");
        // The block stream puts cell i at channel position chanOf[i].
        AirBlockStream tx(AirBlockStream::Direction::Transmit, kSeed, {2112});
        const std::vector<ComplexSample> in = countedCells(2112);
        const std::vector<float> var = countedVar(2112);
        tx.push(in.data(), var.data(), 2112);
        std::vector<ComplexSample> out(2112); std::vector<float> ov(2112);
        tx.pull(out.data(), ov.data(), 2112);
        bool ok = true;
        for (uint32_t i = 0; i < 2112; ++i) ok = ok && indexOf(out[chanOf[i]]) == i;
        check(ok, "block stream: cell i sits at the channel position where perm[t] = i");
    }
}

// ---- vector 6 ---------------------------------------------------------------

void testVector6() {
    std::printf("[vector 6: block interleaver output order]\n");
    const Setup def = makeSetup("default plan mode 12", paramsDefault(), 12, AirFraming::Broadcast);
    const Setup f128 = makeSetup("FFT 128 mode 12", paramsFft128(), 12, AirFraming::Broadcast);
    checkEq(def.il.K_b, 6, "default K_b");
    checkEq(f128.il.K_b, 3, "FFT 128 K_b");
    checkEq(def.il.K_b * def.mode.C, 3240, "default block length");
    checkEq(f128.il.K_b * f128.mode.C, 1620, "FFT 128 block length");

    struct Case { const Setup* s; uint64_t L; std::vector<uint32_t> first; uint32_t hash; };
    const Case cases[2] = {{&def, 3240, {14, 2609, 466, 419, 1990, 2088, 116, 1701, 1148, 2819, 2934, 2867, 1696, 2922, 2553, 2416}, 0xAFD358FCu},
                         {&f128, 1620, {1508, 1082, 1220, 578, 869, 1301, 457, 101, 185, 14, 274, 1610, 960, 520, 936, 1339}, 0x536EF94Eu}};
    for (const Case& c : cases) {
        const uint32_t seed = mix32(kSeed, static_cast<uint32_t>(c.L), 0xCE11);
        check(airBlockSeed(kSeed, c.L) == seed, std::string(c.s->name) + ": block seed");
        const std::vector<ComplexSample> in = countedCells(static_cast<size_t>(c.L));
        AirBlockPerm bp(kSeed, c.L);
        std::vector<ComplexSample> out(static_cast<size_t>(c.L));
        bp.forward(in.data(), out.data());
        std::vector<uint32_t> order(static_cast<size_t>(c.L));
        for (size_t t = 0; t < order.size(); ++t) order[t] = static_cast<uint32_t>(indexOf(out[t]));
        check(order == linkPermutation(static_cast<size_t>(c.L), seed), std::string(c.s->name) + ": order is perm");
        std::vector<uint32_t> first = c.first;
        checkPin(order, first, c.hash, std::string(c.s->name) + " block output order");
    }

    // The last block of the default plan mode 12 superframe: the 496-cell tail alone.
    const AirPeriod per = airPeriod(def.mode, def.frame.superframe_cells);
    checkEq(per.F, 396, "default m12 F");
    checkEq(per.F % def.il.K_b, 0, "default m12 F mod 6");
    const std::vector<uint64_t> lens = airBlockLengths(def.frame.superframe_cells, def.il.K_b, def.mode.C);
    checkEq(lens.size(), 67, "default m12 blocks a superframe");
    checkEq(lens.back(), 496, "last block is the 496-cell tail");
    checkEq(lens[65], 3240, "second to last block is whole");
    AirBlockPerm tail(kSeed, 496);
    check(tail.perm() == linkPermutation(496, mix32(kSeed, 496, 0xCE11)), "tail permutation has its own seed");
    check(tail.length() == 496, "tail permutation length");
    {
        // The tail does not reuse a whole block's permutation, and a wrong seed (the whole block's
        // length) gives another order: the check above fails on that defect.
        const std::vector<uint32_t> wrong = linkPermutation(496, mix32(kSeed, 3240, 0xCE11));
        check(wrong != tail.perm(), "a seed from the wrong block length gives another permutation");
        const std::vector<uint32_t> wrongTag = linkPermutation(496, mix32(kSeed, 496, 0xCE12));
        check(wrongTag != tail.perm(), "a wrong tag gives another permutation");
        std::vector<uint32_t> order = tail.perm();
        static const std::vector<uint32_t> first = {262, 133, 191, 202, 106, 93, 61, 469, 214, 391, 348, 215, 403, 408, 71, 29};
        checkPin(order, first, 0x8C57C4C5u, "default plan mode 12 tail block output order");
    }
    // The stream over the whole superframe applies the per-block permutations in order.
    {
        AirBlockStream tx(AirBlockStream::Direction::Transmit, kSeed, lens);
        const size_t N = static_cast<size_t>(def.frame.superframe_cells);
        const std::vector<ComplexSample> in = countedCells(N);
        const std::vector<float> var = countedVar(N);
        std::vector<ComplexSample> out; std::vector<float> ov; bool stuck = false;
        driveBlock(tx, in, var, 3349, out, ov, stuck);
        check(!stuck && out.size() == N, "superframe through the block stream");
        bool ok = out.size() == N;
        uint64_t start = 0;
        for (size_t b = 0; ok && b < lens.size(); ++b) {
            AirBlockPerm pm(kSeed, lens[b]);
            for (uint64_t t = 0; ok && t < lens[b]; ++t) {
                ok = indexOf(out[start + t]) == start + pm.perm()[t] &&
                     ov[start + t] == varOf(start + pm.perm()[t]);
            }
            start += lens[b];
        }
        check(ok, "every block of the superframe is out[t] = in[perm[t]] with its own seed");
    }
}

// ---- block round trips --------------------------------------------------------

void blockRoundTrip(const std::vector<uint64_t>& lens, uint64_t periods, size_t chunk,
                    const std::string& what, uint32_t rxSeed = kSeed) {
    uint64_t N = 0;
    for (uint64_t L : lens) N += L;
    const size_t n = static_cast<size_t>(N * periods);
    AirBlockStream tx(AirBlockStream::Direction::Transmit, kSeed, lens);
    AirBlockStream rx(AirBlockStream::Direction::Receive, rxSeed, lens);
    const std::vector<ComplexSample> in = countedCells(n);
    const std::vector<float> var = countedVar(n);
    std::vector<ComplexSample> chan, back; std::vector<float> chv, bv; bool stuck = false;
    driveBlock(tx, in, var, chunk, chan, chv, stuck);
    check(!stuck, what + ": transmit side not stuck");
    check(chan.size() == n, what + ": every cell out");
    driveBlock(rx, chan, chv, chunk, back, bv, stuck);
    check(!stuck, what + ": receive side not stuck");
    const size_t bad = countMismatch(back, bv, n);
    if (rxSeed == kSeed) checkEq(bad, 0, what + ": cells and variances back in order");
    else check(bad > 0, what + ": a wrong receive seed does not return the cells (control)");
}

void testBlockRoundTrip() {
    std::printf("[block round trips: values and variances, chunks, periods]\n");
    const Setup f128 = makeSetup("FFT 128 mode 12", paramsFft128(), 12, AirFraming::Broadcast);
    const std::vector<uint64_t> lens =
        airBlockLengths(f128.frame.superframe_cells, f128.il.K_b, f128.mode.C);
    const Setup d48 = makeSetup("default plan mode 48", paramsDefault(), 48, AirFraming::Burst);
    const AirBurst burst = airBurst(d48.plan, 48, 42, AirBurstFloor::PilotWord);
    check(burst.ok, "burst of 42 symbols accepted");
    const std::vector<uint64_t> blens = airBlockLengths(burst.N, 1, d48.mode.C);
    checkEq(blens.size(), 4, "burst blocks");
    checkEq(blens.back(), 8274 - 3 * 2112, "burst last block is the tail");
    const size_t chunks[4] = {1, 997, static_cast<size_t>(f128.frame.cells_per_frame),
                              static_cast<size_t>(f128.frame.cells_per_frame) * 3 / 2 + 1};
    for (size_t c : chunks) {
        blockRoundTrip(lens, 2, c, "FFT 128 mode 12, two superframes, chunk " + std::to_string(c));
        blockRoundTrip(blens, 3, c, "burst K_b = 1, three periods, chunk " + std::to_string(c));
    }
    // Control: a receive stream with another seed returns scrambled cells.
    blockRoundTrip(blens, 1, 997, "burst control", kSeed + 1);

    // Backpressure: the block that completes while the previous one is unread holds its last cell.
    {
        AirBlockStream s(AirBlockStream::Direction::Transmit, kSeed, {8});
        const std::vector<ComplexSample> in = countedCells(20);
        const std::vector<float> var = countedVar(20);
        checkEq(s.push(in.data(), var.data(), 20), 15, "block 0 completes, block 1 holds its last cell back");
        checkEq(s.ready(), 8, "block ready");
        std::vector<ComplexSample> o(8); std::vector<float> ov(8);
        checkEq(s.pull(o.data(), ov.data(), 3), 3, "partial pull");
        checkEq(s.push(in.data() + 15, var.data() + 15, 5), 0, "still held while cells remain unread");
        checkEq(s.pull(o.data(), ov.data(), 8), 5, "rest of the block");
        checkEq(s.push(in.data() + 15, var.data() + 15, 5), 5, "last cell completes block 1, the period restarts");
        checkEq(s.ready(), 8, "second block ready");
        checkEq(s.collectingBlock(), 0, "period wrapped to block 0");
        checkEq(s.collected(), 4, "cells collected of the next block");
    }

    // A variance that is out of step with its value is caught: shift the variances by one cell.
    {
        AirBlockStream tx(AirBlockStream::Direction::Transmit, kSeed, blens);
        AirBlockStream rx(AirBlockStream::Direction::Receive, kSeed, blens);
        const size_t n = static_cast<size_t>(burst.N);
        std::vector<ComplexSample> chan, back; std::vector<float> chv, bv; bool stuck = false;
        driveBlock(tx, countedCells(n), countedVar(n), 997, chan, chv, stuck);
        std::vector<float> shifted(chv.size());
        for (size_t i = 0; i < shifted.size(); ++i) shifted[i] = chv[(i + 1) % chv.size()];
        driveBlock(rx, chan, shifted, 997, back, bv, stuck);
        check(countMismatch(back, bv, n) > 0, "variances out of step with values are detected (control)");
        bool valuesOk = true;
        for (size_t i = 0; i < n; ++i) valuesOk = valuesOk && back[i] == cellOf(i);
        check(valuesOk, "the values still come back with shifted variances (the control isolates the variance)");
    }
}

// ---- convolutional: vector 8, closed form, round trips -----------------------

void testVector8() {
    std::printf("[vector 8: convolutional output positions, start-up filler, flush]\n");
    const Setup def = makeSetup("default plan mode 48", paramsDefault(), 48, AirFraming::Broadcast);
    const Setup f64 = makeSetup("FFT 64 mode 48", paramsFft64(), 48, AirFraming::Broadcast);
    for (uint64_t n = 0; n < 16; ++n)
        checkEq(airConvChannelPosition(n, 2, 2512), n + (n % 2) * 2512, "position of input " + std::to_string(n));
    {
        AirConvInterleaver tx(def.il.conv.B_c, def.il.conv.P);
        std::vector<ComplexSample> chan; std::vector<uint8_t> fl;
        txRun(tx, 0, 6000, 1, chan, fl);
        for (uint64_t n = 0; n < 16; ++n) {
            const uint64_t X = n + (n % 2) * 2512;
            check(!fl[X] && indexOf(chan[X]) == n, "stream puts input " + std::to_string(n) + " at its position");
        }
    }
    // Start-up: Q_s = 26,550 on FFT 64 mode 48: filler on every odd channel position below 28,542.
    {
        checkEq(f64.il.conv.P, 1992, "FFT 64 m48 P");
        checkEq(f64.il.conv.D_il, 1992, "FFT 64 m48 D_il");
        AirConvInterleaver tx(f64.il.conv.B_c, f64.il.conv.P);
        std::vector<ComplexSample> chan; std::vector<uint8_t> fl;
        txRun(tx, 26550, 4000, 1000, chan, fl);
        bool ok = true; size_t nf = 0;
        for (size_t k = 0; k < chan.size(); ++k) {
            const uint64_t X = 26550 + k;
            const bool want = (X % 2 == 1) && X < 28542;
            ok = ok && ((fl[k] != 0) == want);
            if (fl[k]) ++nf;
            if (!fl[k]) ok = ok && indexOf(chan[k]) == X - (X % 2) * 1992;
            check(airConvChannelIsStartupFiller(X, 26550, 2, 1992) == want, "closed form agrees at " + std::to_string(X));
            if (!ok) break;
        }
        check(ok, "filler exactly on odd channel positions below 28,542, real inputs elsewhere");
        checkEq(nf, 996, "number of start-up filler cells");
        // An off-by-one in the pitch moves the boundary: a pitch of 1994 gives another set.
        AirConvInterleaver bad(2, 1994);
        std::vector<ComplexSample> c2; std::vector<uint8_t> f2;
        txRun(bad, 26550, 4000, 1000, c2, f2);
        check(f2 != fl, "a pitch off by two moves the filler set (control)");
    }
    // Flush: FFT 64, mode 48 to mode 12 at the next f = 0.
    {
        const uint64_t Nsf = f64.frame.superframe_cells;
        const uint64_t Nflush = Nsf - f64.il.conv.D_il;
        checkEq(Nflush, 167928, "N reduced by D_il");
        const AirPeriod p = airPeriod(f64.mode, Nflush);
        checkEq(p.F, 79, "flush period F");
        checkEq(p.F * f64.mode.C, 166848, "flush period full codeword cells");
        checkEq(p.L, 1080, "flush period L");
        check(p.tail == AirTail::Repeat, "flush period tail is repetition");
        checkEq(p.payload_bytes, 4740, "flush period payload bytes");

        // Two superframes: the first real, the second real up to the flush and then D_il filler inputs.
        const size_t total = static_cast<size_t>(2 * Nsf);
        AirConvInterleaver tx(2, f64.il.conv.P);
        tx.start(0);
        std::vector<ComplexSample> chan(total);
        std::vector<uint8_t> fl(total);
        const size_t realN = static_cast<size_t>(2 * Nsf - f64.il.conv.D_il);
        size_t pos = 0;
        while (pos < realN) {
            const size_t m = std::min<size_t>(realN - pos, 2655);
            const std::vector<ComplexSample> in = countedCells(m, pos);
            tx.push(in.data(), nullptr, m, chan.data() + pos, fl.data() + pos);
            pos += m;
        }
        tx.pushFiller(total - pos, chan.data() + pos, fl.data() + pos);
        checkEq(tx.nextPosition(), total, "transmitter next position after the flush");
        // Every real input lands before the restart, and appears exactly once.
        std::vector<uint8_t> seen(realN, 0);
        bool ok = true; size_t real = 0, filler = 0;
        for (size_t X = 0; X < total; ++X) {
            if (fl[X]) { ++filler; continue; }
            const uint64_t q = indexOf(chan[X]);
            ok = ok && q < realN && !seen[q] && airConvChannelPosition(q, 2, 1992) == X;
            if (q < realN) seen[q] = 1;
            ++real;
        }
        check(ok, "flush: real cells map to their positions, each once");
        bool all = true;
        for (size_t q = 0; q < realN; ++q) all = all && seen[q];
        check(all, "flush: every real input is out before the restart");
        // Filler marks: 996 start-up filler, plus the even-branch flush cells inside the superframe.
        checkEq(filler, 996 + 996, "filler cells: start-up and flush outputs before the restart");
        checkEq(real, total - 1992, "real cells");

        // The receiver of the old parameters releases every real input by the restart.
        AirConvDeinterleaver rx(2, f64.il.conv.P);
        rx.start(0, 0);
        std::vector<float> var(total);
        for (size_t X = 0; X < total; ++X) var[X] = varOf(X);
        std::vector<AirConvCell> out(total);
        const size_t got = rx.push(chan.data(), var.data(), total, out.data());
        checkEq(got, total - f64.il.conv.D_il, "released inputs through the restart");
        checkEq(out[got - 1].input, realN - 1, "last released input is the last real cell");
        bool vals = true;
        for (size_t i = 0; i < got; ++i)
            vals = vals && !out[i].missing && out[i].input == i && indexOf(out[i].value) == i &&
                   out[i].arrival == airConvChannelPosition(i, 2, 1992) &&
                   out[i].var == varOf(out[i].arrival);
        check(vals, "old receiver returns every real cell, tagged with its arrival position");
        // The new interleaver starts at the restart as after a transmitter start.
        const Setup f64b = makeSetup("FFT 64 mode 12", paramsFft64(), 12, AirFraming::Broadcast);
        AirConvInterleaver tx2(f64b.il.conv.B_c, f64b.il.conv.P);
        std::vector<ComplexSample> c2; std::vector<uint8_t> f2;
        txRun(tx2, total, 3000, 1000, c2, f2);
        bool st = true;
        for (size_t k = 0; k < c2.size(); ++k) {
            const uint64_t X = total + k;
            st = st && ((f2[k] != 0) == ((X % 2 == 1) && X < total + f64b.il.conv.P));
        }
        check(st, "new interleaver: start-up filler after the restart");
    }
}

void testClosedForm() {
    std::printf("[streaming against the closed-form positions over two superframes]\n");
    const Setup defs = makeSetup("default plan mode 48", paramsDefault(), 48, AirFraming::Broadcast);
    const Setup f64 = makeSetup("FFT 64 mode 12", paramsFft64(), 12, AirFraming::Broadcast);
    const Setup* sets[2] = {&defs, &f64};
    for (const Setup* s : sets) {
        const uint64_t B = s->il.conv.B_c, P = s->il.conv.P;
        const size_t total = static_cast<size_t>(2 * s->frame.superframe_cells);
        for (size_t chunk : {static_cast<size_t>(1), static_cast<size_t>(s->frame.cells_per_frame)}) {
            AirConvInterleaver tx(B, P);
            std::vector<ComplexSample> chan; std::vector<uint8_t> fl;
            txRun(tx, 0, total, chunk, chan, fl);
            size_t bad = 0, badf = 0, badi = 0;
            for (size_t X = 0; X < total; ++X) {
                const int64_t Q = airConvInputOfChannel(X, B, P);
                const bool want = airConvChannelIsStartupFiller(X, 0, B, P);
                if ((fl[X] != 0) != want) ++badf;
                if (fl[X]) continue;
                if (static_cast<int64_t>(indexOf(chan[X])) != Q) ++bad;
                if (airConvChannelPosition(indexOf(chan[X]), B, P) != X) ++badi;
            }
            const std::string nm = std::string(s->name) + ", chunk " + std::to_string(chunk);
            checkEq(bad, 0, nm + ": inputs at closed-form positions");
            checkEq(badf, 0, nm + ": start-up filler at closed-form positions");
            checkEq(badi, 0, nm + ": airConvChannelPosition of each output");
        }
    }
    // Control: a pitch off by one branch width fails the same comparison.
    {
        const uint64_t B = defs.il.conv.B_c, P = defs.il.conv.P;
        AirConvInterleaver tx(B, P + B);
        std::vector<ComplexSample> chan; std::vector<uint8_t> fl;
        txRun(tx, 0, 20000, 997, chan, fl);
        size_t bad = 0;
        for (size_t X = 0; X < chan.size(); ++X)
            if (!fl[X] && static_cast<int64_t>(indexOf(chan[X])) != airConvInputOfChannel(X, B, P)) ++bad;
        check(bad > 0, "a pitch off by one branch width disagrees with the closed form (control)");
    }
}

void convRoundTrip(const Setup& s, uint64_t Q_s, uint64_t first_offset_from_x0, bool mid, size_t chunk,
                   const std::string& what) {
    const uint64_t B = s.il.conv.B_c, P = s.il.conv.P, Dil = s.il.conv.D_il;
    const size_t total = static_cast<size_t>(2 * s.frame.superframe_cells) + 777;
    AirConvInterleaver tx(B, P);
    std::vector<ComplexSample> chan; std::vector<uint8_t> fl;
    txRun(tx, Q_s, total, chunk, chan, fl);
    // Receive: from the transmitter's first channel cell, or from a cell in the middle.
    const uint64_t X0 = mid ? Q_s + 100003 : Q_s;
    const uint64_t first = mid ? (first_offset_from_x0 ? X0 - Dil : X0) : Q_s;
    AirConvDeinterleaver rx(B, P);
    rx.start(X0, first);
    const size_t skip = static_cast<size_t>(X0 - Q_s);
    std::vector<float> var(total);
    for (size_t k = 0; k < total; ++k) var[k] = varOf(Q_s + k);
    std::vector<AirConvCell> all;
    std::vector<AirConvCell> buf(chunk);
    for (size_t pos = skip; pos < total;) {
        const size_t m = std::min(chunk, total - pos);
        const size_t g = rx.push(chan.data() + pos, var.data() + pos, m, buf.data());
        all.insert(all.end(), buf.begin(), buf.begin() + g);
        pos += m;
    }
    bool order = true, vals = true, miss = true;
    size_t nmiss = 0;
    for (size_t i = 0; i < all.size(); ++i) {
        const AirConvCell& c = all[i];
        order = order && c.input == (i == 0 ? c.input : all[i - 1].input + 1);
        const uint64_t XQ = airConvChannelPosition(c.input, B, P);
        vals = vals && c.arrival == XQ;
        const bool shouldMiss = XQ < X0;
        miss = miss && c.missing == shouldMiss;
        if (c.missing) {
            ++nmiss;
            vals = vals && c.value == ComplexSample{} && !std::isfinite(c.var);
        } else {
            vals = vals && indexOf(c.value) == c.input && c.var == varOf(XQ);
        }
    }
    check(!all.empty(), what + ": cells released");
    check(order, what + ": released in input order");
    check(vals, what + ": values, variances and arrival tags");
    check(miss, what + ": missing exactly where the channel cell came before the first");
    if (mid && first_offset_from_x0) check(nmiss > 0 && all.front().input == X0 - Dil, what + ": partly missing inputs are reported");
    if (mid && !first_offset_from_x0) { checkEq(nmiss, 0, what + ": whole inputs only"); checkEq(all.front().input, X0, what + ": first whole input"); }
    if (!mid) checkEq(all.front().input, Q_s, what + ": first input");
    checkEq(all.back().input, Q_s + total - 1 - Dil, what + ": last input");
}

void testConvRoundTrip() {
    std::printf("[convolutional round trips: chunks, mid-stream start]\n");
    const Setup defs = makeSetup("default plan mode 48", paramsDefault(), 48, AirFraming::Broadcast);
    const Setup f64 = makeSetup("FFT 64 mode 12", paramsFft64(), 12, AirFraming::Broadcast);
    const Setup* sets[2] = {&defs, &f64};
    for (const Setup* s : sets) {
        const size_t chunks[4] = {1, 997, static_cast<size_t>(s->frame.cells_per_frame),
                                  static_cast<size_t>(s->frame.cells_per_frame) * 3 / 2 + 1};
        for (size_t c : chunks) {
            const std::string nm = std::string(s->name) + " chunk " + std::to_string(c);
            convRoundTrip(*s, 0, 0, false, c, nm + " from stream start");
            convRoundTrip(*s, 26550, 0, false, c, nm + " transmitter start at 26,550");
            convRoundTrip(*s, 0, 1, true, c, nm + " mid-stream, partly missing first");
            convRoundTrip(*s, 0, 0, true, c, nm + " mid-stream, whole inputs only");
        }
    }
}

// ---- burst protection ---------------------------------------------------------

void testBurstSpread() {
    std::printf("[burst protection: the spread of adjacent erased channel symbols]\n");
    // Convolutional (cells map Q -> Q + (Q mod B_c) P): W adjacent channel cells, W <= P, hold
    // inputs on B_c combs of stride B_c that sit P apart. With C <= P, any window of C consecutive
    // inputs holds at most ceil(W / B_c) of them, and no two erased inputs are adjacent.
    const Setup defs = makeSetup("default plan mode 48", paramsDefault(), 48, AirFraming::Broadcast);
    const Setup f64 = makeSetup("FFT 64 mode 12", paramsFft64(), 12, AirFraming::Broadcast);
    const Setup* sets[2] = {&defs, &f64};
    for (const Setup* s : sets) {
        const uint64_t B = s->il.conv.B_c, P = s->il.conv.P, C = s->mode.C, D = s->plan.data_cells;
        check(C <= P, std::string(s->name) + ": codeword fits inside the pitch");
        for (uint64_t nsym : {1ull, 2ull, 4ull}) {
            const uint64_t W = nsym * D;
            check(W <= P, std::string(s->name) + ": run fits inside the pitch");
            for (uint64_t a0 : {uint64_t(3 * P), uint64_t(3 * P + 1), uint64_t(3 * P + 7 * D + 5)}) {
                // The channel run [a0, a0 + W): the erased inputs, as received.
                std::vector<uint64_t> inputs;
                for (uint64_t X = a0; X < a0 + W; ++X) inputs.push_back(static_cast<uint64_t>(airConvInputOfChannel(X, B, P)));
                std::sort(inputs.begin(), inputs.end());
                const std::string nm = std::string(s->name) + ", " + std::to_string(nsym) + " symbols at " + std::to_string(a0);
                checkEq(std::adjacent_find(inputs.begin(), inputs.end()) == inputs.end(), 1, nm + ": W distinct inputs");
                bool adj = false;
                for (size_t i = 1; i < inputs.size(); ++i) adj = adj || inputs[i] == inputs[i - 1] + 1;
                check(!adj, nm + ": no two erased inputs adjacent");
                uint64_t worst = 0;
                size_t lo = 0;
                for (size_t hi = 0; hi < inputs.size(); ++hi) {
                    while (inputs[hi] - inputs[lo] >= C) ++lo;
                    worst = std::max<uint64_t>(worst, hi - lo + 1);
                }
                check(worst <= (W + B - 1) / B, nm + ": at most ceil(W / B_c) erased in any codeword window");
                check(worst * 2 >= W / B, nm + ": and the bound is reached (the check is not vacuous)");
            }
        }
    }
    // Block (out[t] = in[perm[t]]): W adjacent channel cells hold W distinct block-order cells, so
    // each codeword of the block loses about W C / L_b of its cells. The count in a codeword is
    // hypergeometric; the test bounds it by its mean plus five standard deviations, and
    // requires every codeword of the block to be hit.
    {
        const Setup d12 = makeSetup("default plan mode 12", paramsDefault(), 12, AirFraming::Broadcast);
        const uint64_t C = d12.mode.C, L = d12.il.K_b * C, D = d12.plan.data_cells;
        AirBlockPerm bp(kSeed, L);
        for (uint64_t nsym : {1ull, 2ull, 4ull}) {
            const uint64_t W = nsym * D;
            const double mean = static_cast<double>(W) * C / L;
            const double var = mean * (1.0 - static_cast<double>(C) / L) * (L - W) / (L - 1.0);
            const double bound = mean + 5.0 * std::sqrt(var);
            size_t worst = 0, minHit = ~size_t(0);
            for (uint64_t a = 0; a + W <= L; a += 7) {
                std::vector<uint32_t> hit(d12.il.K_b, 0);
                for (uint64_t t = a; t < a + W; ++t) ++hit[bp.perm()[t] / C];
                for (uint32_t h : hit) { worst = std::max<size_t>(worst, h); minHit = std::min<size_t>(minHit, h); }
            }
            const std::string nm = "block default plan mode 12, " + std::to_string(nsym) + " symbols";
            check(static_cast<double>(worst) <= bound, nm + ": no codeword loses more than mean + 5 sigma");
            check(minHit >= 1, nm + ": every codeword of the block loses some cells (the burst is spread)");
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i)
        if (!std::strcmp(argv[i], "--print")) g_print = true;
    testVector5();
    testVector6();
    testBlockRoundTrip();
    testVector8();
    testClosedForm();
    testConvRoundTrip();
    testBurstSpread();
    if (g_print) return 0;
    if (g_failures) { std::printf("air_interleave_test: %d FAILED\n", g_failures); return 1; }
    std::printf("air_interleave_test: all passed\n");
    return 0;
}
