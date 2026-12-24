/**
 * @file air_codeword_channel_test.cpp
 * @brief The codeword codec and the interleavers of the stream air interface
 *        on a channel: every mode carries packets through the stream layer,
 *        one codeword lost behind the cell interleaver, the codeword gates in
 *        white noise, the repetition gain, energy dispersal, and refused or
 *        broken input.
 *
 * Es/N0 is per cell, signal power 1, complex noise variance 10^(-EsN0/10).
 *
 * air_codeword_channel_test --losspoints <file> [mode ...] writes the Es/N0 at
 * 1 % and 50 % codeword loss of the robust modes to <file>.
 */
#include "air_codeword.hpp"

#include "air_interleave.hpp"
#include "air_stream.hpp"
#include "link_modes.hpp"
#include "ofdm.hpp"

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <utility>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;
void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

struct Rng {
    std::mt19937 gen;
    std::normal_distribution<float> nd{0.f, 1.f};
    explicit Rng(uint32_t s) : gen(s) {}
    float gauss() { return nd(gen); }
    uint32_t u32() { return static_cast<uint32_t>(gen()); }
    size_t range(size_t lo, size_t hi) { return lo + u32() % (hi - lo + 1); }  // inclusive
};

// The modes of one codeword stream; air_layered_test covers those of two.
std::vector<uint8_t> definedModes() {
    std::vector<uint8_t> v;
    for (unsigned i = 0; i < kLinkModeCapacity; ++i)
        if (const LinkMode* m = linkMode(static_cast<uint8_t>(i)); m && !m->hierarchy) v.push_back(static_cast<uint8_t>(i));
    return v;
}

uint8_t findMode(Modulation m, FECRate r, uint8_t repeat) {
    for (uint8_t i : definedModes()) {
        const LinkMode& lm = *linkMode(i);
        if (lm.mod == m && lm.rate == r && lm.repeat == repeat) return i;
    }
    check(false, "a mode this test names does not exist");
    return 0;
}

struct Pushed {
    std::vector<LinkPacket> pkts;
    std::vector<size_t> end;   // cumulative stream bytes (headers and CRCs included) after packet i
    size_t total = 0;
};

// Queue random packets until `bytes` stream bytes are queued.
void fillQueue(Rng& rng, LinkPacketizer& pz, Pushed& p, size_t bytes, size_t min_len, size_t max_len) {
    while (p.total < bytes) {
        LinkPacket pk;
        pk.stream = static_cast<uint8_t>(rng.u32() % 8);
        const size_t len = rng.range(min_len, max_len);
        pk.data.resize(len);
        for (auto& b : pk.data) b = static_cast<uint8_t>(rng.u32());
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

// The containers of one group of words, sealed as the stream seals them.
std::vector<uint8_t> nextContainer(LinkPacketizer& pz, const AirCwShape& s, uint8_t seq) {
    std::vector<uint8_t> c(static_cast<size_t>(s.container_bytes), 0);
    uint16_t pointer = kLinkNoPointer;
    pz.fillContainer(c.data() + 2, c.size() - kLinkContainerOverhead, pointer);
    linkContainerSeal(c.data(), c.size(), pointer, seq);
    return c;
}

// Decode one word and hand its container to the depacketizer, or report it lost.
bool deliver(AirCodewordCodec& codec, const AirCwShape& s, const ComplexSample* cells, const float* nv,
             uint8_t f_r, uint16_t w, LinkDepacketizer& dz) {
    std::vector<uint8_t> out(static_cast<size_t>(s.container_bytes));
    const AirCwDecodeResult r = codec.decode(s, cells, nv, nullptr, nullptr, 0, f_r, w, out.data());
    uint16_t ptr = 0; uint8_t seq = 0;
    if (r.outer_ok && linkContainerOpen(out.data(), out.size(), ptr, seq)) {
        dz.onContainer(out.data() + 2, out.size() - kLinkContainerOverhead, ptr, seq);
        return true;
    }
    dz.onLost(1);
    return false;
}

// =========================================================================
// 1. Every mode carries packets through the stream layer
// =========================================================================
void testEveryModeStream() {
    std::printf("=== 1: noiseless stream round trip, every mode ===\n");
    OFDMParams fft64; fft64.fft_size = 64; fft64.sample_rate = 12000; fft64.cp_samples = 8;
    Rng rng(0x2222);
    size_t total = 0, modes = 0;
    for (uint8_t mode : definedModes()) {
        const std::string tag = "mode " + std::to_string(mode);
        AirStreamConfig cfg;
        cfg.plan = airPlanFromOfdm(fft64);
        cfg.mode = mode;
        AirStreamEncoder enc(cfg);
        AirStreamDecoder dec(cfg);
        const AirModeInfo mi = airModeInfo(mode);
        // Start two frames before the superframe wrap.
        if (!enc.ok() || !dec.ok() || !enc.start(0, 62)) { check(false, tag + ": stream built"); continue; }
        LinkPacketizer pz;
        LinkDepacketizer dz;
        Pushed pushed;
        fillQueue(rng, pz, pushed, static_cast<size_t>(std::max<uint64_t>(3 * mi.B_full, 600)), 1, 200);
        ComplexBuf frame(static_cast<size_t>(enc.frame().cells_per_frame));
        const std::vector<float> nv(frame.size(), 0.01f);
        uint64_t A = 62;
        bool ok = true;
        unsigned frames = 0;
        while (ok && frames < 200 && (frames < 4 || !pz.empty() || enc.framesUntilSent() > 0)) {
            const uint64_t Z = A / kAirSuperframeFrames;
            const uint32_t f = static_cast<uint32_t>(A % kAirSuperframeFrames);
            ok = enc.emitFrame(Z, f, pz, frame.data()) && dec.feedFrame(Z, f, frame.data(), nv.data(), dz).accepted;
            ++A;
            ++frames;
        }
        const auto got = drain(dz);
        std::vector<size_t> idx;
        ok = ok && matchInOrder(got, pushed.pkts, idx) && got.size() == pushed.pkts.size() &&
             dec.stats().failed == 0 && dec.stats().lost == 0;
        if (!ok) std::printf("  mode %u: %zu of %zu packets after %u frames, %" PRIu64 " failed, %" PRIu64 " lost\n",
                             static_cast<unsigned>(mode), got.size(), pushed.pkts.size(), frames,
                             dec.stats().failed, dec.stats().lost);
        check(ok, tag + ": every packet arrives, in order, with no codeword failed or lost");
        total += got.size();
        ++modes;
    }
    std::printf("  %zu modes, %zu packets delivered in order\n", modes, total);
    check(modes == kLinkModeUniformCount, "every uniform mode was run");
}

// =========================================================================
// The reference block of the noise and loss cases: D = data cells a symbol,
// the fewest symbols that hold `head` cells and k codewords, then as many
// codewords as fit behind one block interleaver, then filler. The head and
// filler cells draw their noise and are not used, which keeps the noise on
// every codeword cell the same as in the recorded figures.
// =========================================================================
struct Block {
    size_t cells = 0;   // D x S
    size_t head = 0;    // 128 x head_units
    size_t words = 0;
    size_t region = 0;  // words x C
};

Block blockFor(size_t D, const AirCwShape& s, size_t k, size_t head_units) {
    Block b;
    b.head = 128u * head_units;
    const size_t C = static_cast<size_t>(s.cells);
    b.cells = (b.head + k * C + D - 1) / D * D;
    b.words = (b.cells - b.head) / C;
    b.region = b.words * C;
    return b;
}

// =========================================================================
// 2. Loss of one codeword
// =========================================================================
void testLoss() {
    std::printf("=== 2: loss of one codeword ===\n");
    Rng rng(0x3333);
    const uint8_t mi = findMode(Modulation::QAM16, FECRate::Rate_1_2, 1);
    AirCodewordCodec codec(mi);
    const AirCwShape s = codec.shape(0);
    const Block b = blockFor(71, s, 6, 1);
    check(s.ok && b.words >= 6, "loss test block");
    const size_t C = static_cast<size_t>(s.cells), B = static_cast<size_t>(s.payload_bytes);
    const AirBlockPerm perm(kAirDefaultInterleaverSeed, b.region);
    // channel position t carries block cell from[t]
    std::vector<uint32_t> iota(b.region), from(b.region);
    for (size_t i = 0; i < b.region; ++i) iota[i] = static_cast<uint32_t>(i);
    perm.forward(iota.data(), from.data());

    for (size_t lost = 0; lost < 3; ++lost) {
        const size_t victim = (lost == 0) ? 0 : (lost == 1 ? b.words / 2 : b.words - 1);
        LinkPacketizer pz;
        Pushed pushed;
        fillQueue(rng, pz, pushed, 3 * b.words * B, 20, 400);
        std::vector<size_t> a(b.words + 1, 0);   // stream byte where each container starts
        ComplexBuf block(b.region), channel(b.region), rx(b.region);
        for (size_t w = 0; w < b.words; ++w) {
            const size_t before = pz.queuedBytes();
            const std::vector<uint8_t> c = nextContainer(pz, s, static_cast<uint8_t>(w & 31u));
            a[w + 1] = a[w] + (before - pz.queuedBytes());
            check(codec.encode(s, c.data(), 9, static_cast<uint16_t>(w), block.data() + w * C), "encode");
        }
        perm.forward(block.data(), channel.data());
        std::vector<float> nv(b.region, 0.01f), rnv(b.region);
        size_t hit = 0, first = b.region, last = 0;
        for (size_t t = 0; t < b.region; ++t)
            if (from[t] / C == victim) {
                channel[t] = ComplexSample(0, 0);
                nv[t] = 1e6f;
                ++hit;
                first = std::min(first, t);
                last = t;
            }
        check(hit == C && last - first + 1 > 2 * C, "the victim's cells are spread over the block");
        perm.inverse(channel.data(), rx.data());
        perm.inverse(nv.data(), rnv.data());
        LinkDepacketizer dz;
        bool flags = true;
        for (size_t w = 0; w < b.words; ++w) {
            const bool ok = deliver(codec, s, rx.data() + w * C, rnv.data() + w * C, 9, static_cast<uint16_t>(w), dz);
            flags = flags && (ok == (w != victim));
        }
        check(flags, "only the victim codeword fails");
        // Packets that do not touch [a[victim], a[victim+1]) and end inside the block.
        std::vector<size_t> want;
        size_t start = 0;
        for (size_t i = 0; i < pushed.pkts.size(); ++i) {
            const size_t e = pushed.end[i];
            if (e > a[b.words]) break;
            if (!(start < a[victim + 1] && e > a[victim])) want.push_back(i);
            start = e;
        }
        std::vector<size_t> idx;
        const auto got = drain(dz);
        const bool ok = matchInOrder(got, pushed.pkts, idx) && idx == want;
        std::printf("  codeword %zu of %zu lost: %zu packets delivered, %zu expected\n",
                    victim, b.words, got.size(), want.size());
        check(ok, "delivered packets are exactly those not touching the lost container");
    }
}

// =========================================================================
// 3. White noise at the cell level
// =========================================================================
struct AwgnResult { size_t cw = 0, ok = 0; };

AwgnResult runAwgn(uint8_t mi, double es_n0_db, size_t want_cw, size_t cw_per_block, uint32_t seed,
                   size_t head_units = 1) {
    Rng rng(seed);
    AirCodewordCodec codec(mi);
    const AirCwShape s = codec.shape(0);
    const Block b = blockFor(369, s, cw_per_block, head_units);
    const size_t C = static_cast<size_t>(s.cells), B = static_cast<size_t>(s.payload_bytes);
    const AirBlockPerm perm(kAirDefaultInterleaverSeed, b.region);
    const float nv = static_cast<float>(std::pow(10.0, -es_n0_db / 10.0));
    const float sd = std::sqrt(nv / 2.f);
    LinkPacketizer pz;
    Pushed pushed;
    AwgnResult res;
    uint8_t f_r = 0, seq = 0;
    ComplexBuf block(b.region), channel(b.region), rx(b.region);
    const std::vector<float> var(b.region, nv);
    while (res.cw < want_cw) {
        fillQueue(rng, pz, pushed, pushed.total + b.words * B + 2000, 100, 1500);
        std::vector<std::vector<uint8_t>> conts;
        for (size_t w = 0; w < b.words; ++w) {
            conts.push_back(nextContainer(pz, s, static_cast<uint8_t>(seq++ & 31u)));
            codec.encode(s, conts[w].data(), f_r, static_cast<uint16_t>(w), block.data() + w * C);
        }
        perm.forward(block.data(), channel.data());
        for (size_t i = 0; i < b.cells; ++i) {
            const ComplexSample n(sd * rng.gauss(), sd * rng.gauss());
            if (i >= b.head && i < b.head + b.region) channel[i - b.head] += n;
        }
        perm.inverse(channel.data(), rx.data());
        std::vector<uint8_t> out(static_cast<size_t>(s.container_bytes));
        for (size_t w = 0; w < b.words; ++w) {
            const AirCwDecodeResult r = codec.decode(s, rx.data() + w * C, var.data(), nullptr, nullptr, 0, f_r,
                                                     static_cast<uint16_t>(w), out.data());
            uint16_t ptr = 0; uint8_t got_seq = 0;
            if (r.outer_ok && linkContainerOpen(out.data(), out.size(), ptr, got_seq)) {
                if (out != conts[w]) check(false, "an accepted container differs from the one sent");
                ++res.ok;
            }
        }
        res.cw += b.words;
        ++f_r;
        pushed.pkts.clear(); pushed.end.clear(); pushed.total = 0;
        pz.clear();
    }
    return res;
}

void testAwgn() {
    std::printf("=== 3: white noise gates ===\n");
    struct Case { Modulation m; FECRate r; double snr; const char* name; };
    const Case cases[2] = {
        {Modulation::QPSK, FECRate::Rate_1_2, 4.5, "QPSK 1/2 at Es/N0 4.5 dB"},
        {Modulation::QAM64, FECRate::Rate_2_3, 16.0, "64-QAM 2/3 at Es/N0 16 dB"},
    };
    for (const Case& c : cases) {
        const AwgnResult r = runAwgn(findMode(c.m, c.r, 1), c.snr, 200, 20, 0x4444u);
        const double frac = static_cast<double>(r.ok) / static_cast<double>(r.cw);
        std::printf("  %s: %zu / %zu codewords accepted (%.1f %%)\n", c.name, r.ok, r.cw, 100.0 * frac);
        check(frac >= 0.98, "at least 98 % of codewords accepted");
    }
}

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

void sweep(uint8_t mi, double start_db, size_t cw_per_point, size_t cw_per_block, size_t head_units,
           std::vector<std::pair<double, double>>& pts, double span_db = 6.0) {
    pts.clear();
    int quiet = 0;
    for (double snr = start_db; snr < start_db + span_db; snr += 0.25) {
        const AwgnResult r = runAwgn(mi, snr, cw_per_point, cw_per_block,
                                     0x5555u + static_cast<uint32_t>((snr + 20) * 100), head_units);
        const double loss = 1.0 - static_cast<double>(r.ok) / static_cast<double>(r.cw);
        pts.emplace_back(snr, loss);
        if (loss <= 0.0) { if (++quiet >= 2) break; } else quiet = 0;
    }
}

// BPSK LowRate 1/4 gate: the codeword loss crosses 1 % near Es/N0 -4.86 dB and
// is 0 of 400 at -4.25 dB, the gate, which asks for 98 % of the codewords.
constexpr double kLowRateGateDb   = -4.25;
constexpr double kLowRateGateFrac = 0.98;

void testLowRate() {
    std::printf("=== 4: LowRate modes at the cell level ===\n");
    const struct { Modulation m; FECRate r; double start; } c[2] = {
        {Modulation::BPSK, FECRate::Rate_1_4, -7.0},
        {Modulation::BPSK, FECRate::Rate_1_3, -6.0},
    };
    for (const auto& k : c) {
        const uint8_t mi = findMode(k.m, k.r, 1);
        std::vector<std::pair<double, double>> pts;
        sweep(mi, k.start, 400, 20, 4, pts);
        std::printf("  mode %u loss by Es/N0:", static_cast<unsigned>(mi));
        for (const auto& q : pts) std::printf(" %.2f:%.3f", q.first, q.second);
        std::printf("\n  Es/N0 at 1 %% loss: %.2f dB\n", crossing(pts, 0.01));
    }
    const AwgnResult r = runAwgn(findMode(Modulation::BPSK, FECRate::Rate_1_4, 1), kLowRateGateDb, 400, 20, 0x7777u, 4);
    const double frac = static_cast<double>(r.ok) / static_cast<double>(r.cw);
    std::printf("  BPSK LowRate 1/4 at Es/N0 %.2f dB: %zu / %zu codewords accepted (%.1f %%)\n",
                kLowRateGateDb, r.ok, r.cw, 100.0 * frac);
    check(frac >= kLowRateGateFrac, "BPSK LowRate 1/4 accepted at the gate level");
}

void testRepeat() {
    std::printf("=== 5: repeat 2 against repeat 1, BPSK 1/2 ===\n");
    std::vector<std::pair<double, double>> p1, p2;
    sweep(findMode(Modulation::BPSK, FECRate::Rate_1_2, 1), -3.0, 400, 20, 1, p1);
    sweep(findMode(Modulation::BPSK, FECRate::Rate_1_2, 2), -6.0, 400, 10, 1, p2);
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

// =========================================================================
// 6. Energy dispersal
// =========================================================================
void testDispersal() {
    std::printf("=== 6: energy dispersal ===\n");
    AirStreamConfig cfg;
    cfg.plan = airPlanFromOfdm(OFDMParams{});
    cfg.mode = findMode(Modulation::QPSK, FECRate::Rate_1_2, 1);
    for (int variant = 0; variant < 2; ++variant) {
        AirStreamEncoder enc(cfg);
        check(enc.ok() && enc.start(0, 0), "stream built");
        LinkPacketizer pz;
        const std::vector<uint8_t> zeros(variant == 0 ? 1 : 100, 0);
        std::vector<ComplexBuf> frames;
        for (uint32_t f = 0; f < 20; ++f) {
            if (variant == 0) pz.push(0, zeros.data(), zeros.size());
            else while (pz.queuedBytes() < enc.nextFramePayloadBytes() + 208) pz.push(0, zeros.data(), zeros.size());
            ComplexBuf cells(static_cast<size_t>(enc.frame().cells_per_frame));
            check(enc.emitFrame(0, f, pz, cells.data()), "frame emitted");
            if (variant == 0) pz.clear();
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
// 7. Refused and broken input
// =========================================================================
void testBadInput() {
    std::printf("=== 7: refused and broken input ===\n");
    // A frame the decoder refuses changes nothing: the stream goes on whole.
    {
        AirStreamConfig cfg;
        cfg.plan = airPlanFromOfdm(OFDMParams{});
        cfg.mode = findMode(Modulation::QPSK, FECRate::Rate_1_2, 1);
        AirStreamEncoder enc(cfg);
        AirStreamDecoder dec(cfg);
        check(enc.ok() && dec.ok() && enc.start(0, 0), "stream built");
        Rng rng(0x9999);
        LinkPacketizer pz;
        LinkDepacketizer dz;
        Pushed pushed;
        fillQueue(rng, pz, pushed, 3000, 20, 300);
        ComplexBuf frame(static_cast<size_t>(enc.frame().cells_per_frame)), prev;
        const std::vector<float> nv(frame.size(), 0.02f);
        uint32_t f = 0;
        bool refused = true, taken = true;
        while (f < 64 && (f < 3 || !pz.empty() || enc.framesUntilSent() > 0)) {
            check(enc.emitFrame(0, f, pz, frame.data()), "frame emitted");
            if (f == 2) {
                const AirStreamDecoderStats before = dec.stats();
                const size_t waiting = dz.available();
                const uint64_t lost = dz.stats().containers_lost;
                refused = !dec.feedFrame(0, 1, prev.data(), nv.data(), dz).accepted &&       // an earlier frame
                          !dec.feedFrame(0, 64, frame.data(), nv.data(), dz).accepted &&     // no such frame
                          !dec.feedFrame(0, f, nullptr, nv.data(), dz).accepted &&
                          !dec.feedFrame(0, f, frame.data(), nullptr, dz).accepted;
                const AirStreamDecoderStats after = dec.stats();
                refused = refused && after.frames == before.frames && after.completed == before.completed &&
                          after.frames_missing == before.frames_missing && dz.available() == waiting &&
                          dz.stats().containers_lost == lost;
            }
            taken = taken && dec.feedFrame(0, f, frame.data(), nv.data(), dz).accepted;
            prev = frame;
            ++f;
        }
        const auto got = drain(dz);
        std::vector<size_t> idx;
        check(refused, "an earlier frame, a frame number of 64, and missing buffers are refused and change nothing");
        check(taken && matchInOrder(got, pushed.pkts, idx) && got.size() == pushed.pkts.size() && dec.stats().failed == 0,
              "every packet arrives after the refused calls");
    }
    // The codec refuses a shape that is not ok and missing buffers.
    {
        AirCodewordCodec codec(48);
        const AirCwShape s = codec.shape(0), bad = codec.shape(7);
        std::vector<uint8_t> c(static_cast<size_t>(s.container_bytes), 0), out(c.size(), 0);
        linkContainerSeal(c.data(), c.size(), 0, 0);
        ComplexBuf cells(static_cast<size_t>(s.cells));
        std::vector<float> nv(cells.size(), 0.1f);
        check(!bad.ok && !codec.encode(bad, c.data(), 0, 0, cells.data()) && !codec.encode(s, nullptr, 0, 0, cells.data()) &&
              !codec.encode(s, c.data(), 0, 0, nullptr), "encode refuses a bad shape and missing buffers");
        check(codec.encode(s, c.data(), 0, 0, cells.data()), "encode");
        check(!codec.decode(bad, cells.data(), nv.data(), nullptr, nullptr, 0, 0, 0, out.data()).outer_ok &&
              !codec.decode(s, nullptr, nv.data(), nullptr, nullptr, 0, 0, 0, out.data()).outer_ok &&
              !codec.decode(s, cells.data(), nullptr, nullptr, nullptr, 0, 0, 0, out.data()).outer_ok &&
              !codec.decode(s, cells.data(), nv.data(), nullptr, nullptr, 8, 0, 0, out.data()).outer_ok,
              "decode refuses a bad shape and missing buffers");
        // A huge cell or a broken variance does not defeat a clean word.
        cells[7] = ComplexSample(-1e30f, 0.f); nv[7] = 0.f;      // zero variance: erasure
        cells[9] = ComplexSample(-1e30f, 0.f); nv[9] = 1e-6f;    // huge and confident: clamped
        nv[20] = -1.f;                                           // negative variance: erasure
        const AirCwDecodeResult r = codec.decode(s, cells.data(), nv.data(), nullptr, nullptr, 0, 0, 0, out.data());
        uint16_t ptr = 0; uint8_t seq = 0;
        check(r.outer_ok && linkContainerOpen(out.data(), out.size(), ptr, seq) && out == c,
              "a clean word survives a huge cell, a zero variance, and a negative variance");
    }
}

// =========================================================================
// Loss points of the robust modes (--losspoints): Es/N0 at 1 % and 50 %
// codeword loss, 400 codewords a point, 0.25 dB steps, log-linear
// interpolation.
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
    std::fprintf(f, "Es/N0 (dB) at 1 %% and 50 %% codeword loss, 400 codewords a point, 0.25 dB steps\n"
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

} // namespace

int main(int argc, char** argv) {
    if (argc >= 3 && std::string(argv[1]) == "--losspoints") {
        std::vector<unsigned> only;
        for (int i = 3; i < argc; ++i) only.push_back(static_cast<unsigned>(std::atoi(argv[i])));
        return measureLossPoints(argv[2], only);
    }
    if (argc != 1) { std::fprintf(stderr, "usage: air_codeword_channel_test [--losspoints <file> [mode ...]]\n"); return 2; }
    const auto t0 = std::chrono::steady_clock::now();
    testEveryModeStream();
    testLoss();
    testAwgn();
    testLowRate();
    testRepeat();
    testDispersal();
    testBadInput();
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("air_codeword_channel_test: %s (%d failed checks, %.1f s)\n",
                g_failures ? "FAILED" : "PASSED", g_failures, secs);
    return g_failures ? 1 : 0;
}
