/**
 * @file carrier_tx_test.cpp
 * @brief CarrierTx and the configuration helpers of carrier_link.hpp: sample
 *        counts, preamble cadence, round trips through a plain OFDM
 *        demodulator at known timing, mode changes, net bit rate against
 *        counted air time, refusals, and makeCarrierLinkConfig.
 *
 * CarrierRx is not used here (it is tested with its own file).
 */
#include "carrier_link.hpp"
#include "snr_calculator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;
void check(bool ok, const char* what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what); }
}

int findMode(Modulation m, FECRate r, uint8_t repeat) {
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const LinkMode* lm = linkMode(static_cast<uint8_t>(i));
        if (lm && lm->mod == m && lm->rate == r && lm->repeat == repeat) return static_cast<int>(i);
    }
    return -1;
}

OFDMParams twoRunParams() {
    OFDMParams p;
    p.fft_size = 256;
    CarrierRun a; a.first_freq = -60; a.count = 50;
    CarrierRun b; b.first_freq = 20;  b.count = 60;
    p.explicit_runs = {a, b};
    return p;
}

// One emitted frame: where it sits in the sample stream.
struct Emitted {
    size_t offset = 0, len = 0;
    bool   preamble = false;
    uint8_t mode = 0, counter = 0;
};

// Plain receiver at known timing: processPreamble on the K long symbols of
// every preamble, demodulate each frame symbol, decode with LinkFrameDecoder.
struct Harness {
    CarrierLinkConfig cfg;
    OFDMDemodulator   demod;
    LinkFrameDecoder  dec;
    LinkDepacketizer  sink;
    bool have_pre = false;
    explicit Harness(const CarrierLinkConfig& c) : cfg(c), demod(c.ofdm), dec(c.frame) {}

    // Returns false when the demodulator refused something.
    bool feed(const ComplexBuf& stream, const Emitted& e, LinkFrameResult& res) {
        const size_t sym = cfg.ofdm.symbolLength();
        size_t pos = e.offset;
        if (e.preamble) {
            const size_t shortn = kCarrierShortReps * (cfg.ofdm.fft_size / 4);
            const ComplexBuf longs(stream.begin() + static_cast<std::ptrdiff_t>(pos + shortn),
                                   stream.begin() + static_cast<std::ptrdiff_t>(pos + shortn + cfg.frame.preamble_long_syms * sym));
            if (!demod.processPreamble(longs, PreambleUse::Acquire, cfg.frame.preamble_long_syms)) return false;
            have_pre = true;
            pos += carrierPreambleSamples(cfg);
        }
        if (!have_pre) return false;
        const SubcarrierAllocation& alloc = demod.allocation();
        const SampleBuf& nvbin = demod.noiseVariancePerBin();
        const ComplexBuf& ch = demod.channelEstimate();
        ComplexBuf cells;
        std::vector<float> nv;
        demod.beginFrame();   // the frame's first symbol is symbol 0 of the pilot polarity
        for (size_t s = 0; s < cfg.frame.symbols_per_frame; ++s) {
            const ComplexBuf one(stream.begin() + static_cast<std::ptrdiff_t>(pos + s * sym),
                                 stream.begin() + static_cast<std::ptrdiff_t>(pos + (s + 1) * sym));
            ComplexBuf eq;
            if (!demod.demodulate(one, eq) || eq.size() != alloc.dataCount()) return false;
            for (size_t i = 0; i < eq.size(); ++i) {
                const size_t bin = alloc.data_indices[i];
                const float h2 = std::max(std::norm(ch[bin]), 1e-12f);
                const float v = nvbin.empty() ? demod.noiseVariance() : nvbin[bin];
                cells.push_back(eq[i]);
                nv.push_back(v / h2);
            }
        }
        res = dec.decodeFrame(cells.data(), nv.data(), cells.size(), nullptr, sink);
        return true;
    }
};

std::vector<LinkPacket> drain(LinkDepacketizer& d) {
    std::vector<LinkPacket> v;
    LinkPacket p;
    while (d.pop(p)) v.push_back(std::move(p));
    return v;
}

// Queue random packets (streams 0..6) until `bytes` stream bytes are queued.
std::vector<LinkPacket> fillQueue(std::mt19937& rng, CarrierTx& tx, size_t bytes) {
    std::vector<LinkPacket> sent;
    size_t total = 0;
    while (total < bytes) {
        LinkPacket p;
        p.stream = static_cast<uint8_t>(rng() % 7);
        p.data.resize(20 + rng() % 300);
        for (auto& b : p.data) b = static_cast<uint8_t>(rng());
        if (!tx.push(p.stream, p.data.data(), p.data.size())) { check(false, "push accepted"); break; }
        total += p.data.size() + 2;
        sent.push_back(std::move(p));
    }
    return sent;
}

bool samePackets(const std::vector<LinkPacket>& a, const std::vector<LinkPacket>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i].stream != b[i].stream || a[i].data != b[i].data) return false;
    return true;
}

Emitted emit(CarrierTx& tx, ComplexBuf& stream) {
    Emitted e;
    e.offset = stream.size();
    e.preamble = tx.nextFrameHasPreamble();
    e.mode = tx.mode();
    e.counter = tx.frameCounter();
    const size_t predicted = tx.nextFrameSamples();
    const size_t n = tx.emitFrame(stream);
    e.len = n;
    check(n == predicted, "emitFrame returns nextFrameSamples()");
    check(stream.size() == e.offset + n, "emitFrame appends exactly what it returns");
    return e;
}

// ---------------------------------------------------------------------
void testCounts() {
    std::printf("=== 1: sample counts and preamble cadence ===\n");
    struct Case { const char* name; CarrierLinkConfig cfg; };
    OFDMParams big; big.fft_size = 4096; big.sample_rate = 192000;
    std::vector<Case> cases;
    cases.push_back({"default 256 / 48 kHz", makeCarrierLinkConfig(OFDMParams{}, 0)});
    cases.push_back({"two runs", makeCarrierLinkConfig(twoRunParams(), 0)});
    cases.push_back({"4096 / 192 kHz", makeCarrierLinkConfig(big, 0)});
    for (auto& c : cases) {
        CarrierTx tx(c.cfg);
        const size_t pre = carrierPreambleSamples(c.cfg), fr = carrierFrameSamples(c.cfg);
        check(pre == kCarrierShortReps * (c.cfg.ofdm.fft_size / 4) +
                        c.cfg.frame.preamble_long_syms * c.cfg.ofdm.symbolLength(),
              "preamble sample formula");
        ComplexBuf probe;
        {
            OFDMModulator m(c.cfg.ofdm);
            check(m.generatePreamble().size() == pre, "carrierPreambleSamples equals generatePreamble()");
        }
        check(fr == c.cfg.frame.symbols_per_frame * c.cfg.ofdm.symbolLength(), "frame sample formula");
        check(tx.nextFrameHasPreamble() && tx.nextFrameSamples() == pre + fr, "first frame carries a preamble");
        ComplexBuf buf;
        tx.emitFrame(buf);
        check(buf.size() == pre + fr, "first frame length");
        check(!tx.nextFrameHasPreamble() || c.cfg.preamble_every_frames == 1, "second frame without preamble");
        std::printf("  %s: frame %zu samples, preamble %zu, every %u frames\n", c.name, fr, pre,
                    c.cfg.preamble_every_frames);
    }

    // Cadence over 300 frames with a discontinuity in the middle, against a
    // plain model of the rule.
    CarrierLinkConfig cfg = makeCarrierLinkConfig(OFDMParams{}, 0);
    cfg.preamble_every_frames = 7;
    CarrierTx tx(cfg);
    ComplexBuf buf;
    long last = -1000000;
    bool disc = true;   // before the first frame
    size_t preambles = 0, wrong = 0, wrong_counter = 0;
    for (int i = 0; i < 300; ++i) {
        if (i == 150 || i == 151) { tx.markDiscontinuity(); disc = true; }
        if (i == 220) { tx.markDiscontinuity(); disc = true; tx.markDiscontinuity(); }
        const bool want = disc || (i - last >= 7);
        const uint8_t ctr = tx.frameCounter();
        if (ctr != (i & 63)) ++wrong_counter;
        buf.clear();
        const Emitted e = emit(tx, buf);
        if (e.preamble != want) ++wrong;
        if (e.preamble) { ++preambles; last = i; disc = false; }
        const size_t exp_len = carrierFrameSamples(cfg) + (want ? carrierPreambleSamples(cfg) : 0);
        if (e.len != exp_len) ++wrong;
    }
    check(wrong == 0, "preamble cadence matches the rule (every 7th, first, after a discontinuity)");
    check(wrong_counter == 0, "frame counter advances every frame and is not reset by a discontinuity");
    check(tx.stats().preambles == preambles && tx.stats().frames == 300, "stats count frames and preambles");
    std::printf("  300 frames, %zu preambles\n", preambles);

    // Cadence 0: first frame and discontinuities only.
    cfg.preamble_every_frames = 0;
    CarrierTx t0(cfg);
    size_t n0 = 0;
    for (int i = 0; i < 100; ++i) { buf.clear(); if (emit(t0, buf).preamble) ++n0; }
    check(n0 == 1, "cadence 0: one preamble in 100 frames");
}

// ---------------------------------------------------------------------
void roundTrip(const char* label, const OFDMParams& ofdm, uint8_t mode, uint32_t seed) {
    CarrierLinkConfig cfg = makeCarrierLinkConfig(ofdm, mode, 0.100, 0.3);
    cfg.tx_mode = mode;
    if (!validateCarrierLinkConfig(cfg).empty()) {
        check(false, "round-trip configuration valid");
        std::printf("    %s\n", validateCarrierLinkConfig(cfg).c_str());
        return;
    }
    CarrierTx tx(cfg);
    Harness rx(cfg);
    std::mt19937 rng(seed);
    const size_t pf = tx.framePayloadBytes();
    const auto sent = fillQueue(rng, tx, 2 * pf + pf / 2);
    ComplexBuf stream;
    size_t frames = 0, cw = 0, ok = 0;
    bool pls_all = true;
    while (tx.queuedBytes() > 0 && frames < 20) {
        const Emitted e = emit(tx, stream);
        LinkFrameResult r;
        if (!rx.feed(stream, e, r)) { check(false, "demodulation"); return; }
        pls_all = pls_all && r.pls_ok && r.mode_used == mode && r.counter_used == e.counter;
        cw += r.codewords; ok += r.codewords_ok;
        ++frames;
    }
    const auto got = drain(rx.sink);
    std::printf("  %s mode %u: %zu frames, %zu / %zu codewords, %zu / %zu packets\n", label,
                static_cast<unsigned>(mode), frames, ok, cw, got.size(), sent.size());
    check(pls_all, "PLS carries the mode and the counter of every frame");
    check(ok == cw && cw > 0, "every codeword accepted");
    check(samePackets(got, sent), "packets out equal packets in");
    check(tx.stats().frames == frames, "tx frame count");
}

void testRoundTrips() {
    std::printf("=== 2: round trips through a plain demodulator ===\n");
    const int m_bpsk4 = findMode(Modulation::BPSK, FECRate::Rate_1_2, 4);
    const int m_qpsk  = findMode(Modulation::QPSK, FECRate::Rate_1_2, 1);
    const int m_q64   = findMode(Modulation::QAM64, FECRate::Rate_2_3, 1);
    const int m_low   = static_cast<int>(kLinkModeLowRateFrom);   // BPSK LowRate 1/4
    check(m_bpsk4 >= 0 && m_qpsk >= 0 && m_q64 >= 0, "modes found");
    const uint8_t modes[] = {static_cast<uint8_t>(m_bpsk4), static_cast<uint8_t>(m_qpsk),
                             static_cast<uint8_t>(m_q64), static_cast<uint8_t>(m_low)};
    uint32_t seed = 0x1000;
    for (uint8_t m : modes) roundTrip("default allocation", OFDMParams{}, m, ++seed);
    for (uint8_t m : {modes[1], modes[2]}) roundTrip("two-run plan", twoRunParams(), m, ++seed);
    OFDMParams big; big.fft_size = 4096; big.sample_rate = 192000;
    roundTrip("4096 / 192 kHz", big, modes[1], ++seed);
}

// ---------------------------------------------------------------------
void testSetMode() {
    std::printf("=== 3: setMode mid-stream ===\n");
    const uint8_t lowest = static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_2, 4));
    CarrierLinkConfig cfg = makeCarrierLinkConfig(OFDMParams{}, lowest, 0.100, 0.5);
    CarrierTx tx(cfg);
    Harness rx(cfg);
    std::mt19937 rng(0x77);
    const uint8_t seq[] = {static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)),
                           static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_2_3, 1)),
                           lowest,
                           static_cast<uint8_t>(findMode(Modulation::QAM16, FECRate::Rate_3_4, 1))};
    check(!tx.setMode(60), "setMode refuses an undefined mode");
    std::vector<LinkPacket> sent;
    ComplexBuf stream;
    bool follow = true;
    size_t cw = 0, ok = 0;
    for (uint8_t m : seq) {
        check(tx.setMode(m) && tx.mode() == m, "setMode accepted");
        for (int k = 0; k < 2; ++k) {
            auto v = fillQueue(rng, tx, tx.framePayloadBytes());
            sent.insert(sent.end(), v.begin(), v.end());
            while (tx.queuedBytes() > 0) {
                const Emitted e = emit(tx, stream);
                LinkFrameResult r;
                if (!rx.feed(stream, e, r)) { check(false, "demodulation"); return; }
                follow = follow && r.pls_ok && !r.used_fallback && r.mode_used == e.mode;
                cw += r.codewords; ok += r.codewords_ok;
            }
        }
    }
    check(follow, "decoder follows every mode change through the PLS");
    check(ok == cw && cw > 0, "every codeword accepted across mode changes");
    check(samePackets(drain(rx.sink), sent), "packets out equal packets in across mode changes");
}

// ---------------------------------------------------------------------
void testNetBitrate() {
    std::printf("=== 4: carrierNetBitrate against counted air time ===\n");
    OFDMParams big; big.fft_size = 4096; big.sample_rate = 192000;
    const OFDMParams plans[] = {OFDMParams{}, twoRunParams(), big};
    for (const OFDMParams& p : plans) {
        CarrierLinkConfig cfg = makeCarrierLinkConfig(p, 0, 0.100, 1.0);
        const uint8_t m = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
        cfg.tx_mode = m;
        CarrierTx tx(cfg);
        const uint32_t cad = cfg.preamble_every_frames;
        const size_t frames = static_cast<size_t>(cad) * 40;
        ComplexBuf buf;
        size_t samples = 0;
        for (size_t i = 0; i < frames; ++i) {
            buf.clear();
            samples += tx.emitFrame(buf);
        }
        const double air = static_cast<double>(samples) / cfg.ofdm.sample_rate;
        const double measured = static_cast<double>(frames * tx.framePayloadBytes()) * 8.0 / air;
        const double predicted = carrierNetBitrate(cfg, m);
        const double err = std::fabs(predicted - measured) / measured;
        std::printf("  fft %u: predicted %.1f bit/s, measured %.1f bit/s (%.4f %%), cadence %u\n",
                    static_cast<unsigned>(cfg.ofdm.fft_size), predicted, measured, 100.0 * err, cad);
        check(err < 0.005, "net bit rate within 0.5 % of counted air time");
        check(tx.stats().preambles == 40, "forty preambles in forty periods");
    }
    const CarrierLinkConfig cfg = makeCarrierLinkConfig(OFDMParams{}, 0);
    check(carrierNetBitrate(cfg, 60) == 0.0, "undefined mode has no rate");
}

// ---------------------------------------------------------------------
// The net rate of every defined mode is the payload bytes of one frame over
// the frame time, with the preamble air time added to the period. A frame
// holds whole codewords only, so the rate is not monotone in the code rate: a
// larger codeword leaves a different filler remainder in the fixed frame, and
// a frame sized for a compact mode holds few codewords of a large one.
void netBitrateTable(const OFDMParams& ofdm, uint8_t most_robust) {
    std::printf("=== 4b: carrierNetBitrate equals payload bytes per frame over frame time, plan floor mode %u ===\n",
                static_cast<unsigned>(most_robust));
    CarrierLinkConfig cfg = makeCarrierLinkConfig(ofdm, most_robust, 0.100, 1.0);
    const double sym_s   = cfg.ofdm.symbolDuration();
    const double frame_s = static_cast<double>(cfg.frame.symbols_per_frame) * sym_s;
    const double pre_s   = static_cast<double>(carrierPreambleSamples(cfg)) /
                           static_cast<double>(cfg.ofdm.sample_rate);
    const double cad     = static_cast<double>(cfg.preamble_every_frames);
    std::printf("  frame %zu symbols of %zu data cells, %.6f s, preamble %.6f s every %.0f frames\n",
                cfg.frame.symbols_per_frame, cfg.frame.data_cells_per_symbol, frame_s, pre_s, cad);
    std::printf("  mode modulation rate rep codewords payload_B/frame net_bit/s(no preamble) net_bit/s(with preamble)\n");
    bool exact = true, exact_pre = true;
    unsigned defined = 0, counted = 0;
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const LinkMode* lm = linkMode(static_cast<uint8_t>(i));
        if (!lm) continue;
        ++defined;
        const uint8_t m = static_cast<uint8_t>(i);
        const LinkFrameGeometry g = linkFrameGeometry(cfg.frame, m);
        if (!g.ok) { std::printf("  %2u not ok: %s\n", i, g.reason.c_str()); continue; }
        ++counted;
        const double bits = static_cast<double>(g.payload_bytes_per_frame) * 8.0;
        CarrierLinkConfig nopre = cfg;
        nopre.preamble_every_frames = 0;
        const double rate_nopre = carrierNetBitrate(nopre, m);
        const double rate_pre   = carrierNetBitrate(cfg, m);
        const double want_nopre = bits / frame_s;
        const double want_pre   = bits * cad / (cad * frame_s + pre_s);
        exact     = exact     && std::fabs(rate_nopre - want_nopre) <= 1e-6 * want_nopre;
        exact_pre = exact_pre && std::fabs(rate_pre - want_pre) <= 1e-6 * want_pre;
        std::printf("  %2u %-8s %-4s x%u %2zu %6zu %10.1f %10.1f\n", i, modulationName(lm->mod),
                    fecRateName(lm->rate), static_cast<unsigned>(lm->repeat), g.codewords,
                    g.payload_bytes_per_frame, rate_nopre, rate_pre);
    }
    check(defined > 0, "the mode table defines modes");
    check(counted > 0, "the frame holds at least one mode");
    check(exact, "net rate without preamble equals payload bytes per frame over frame time, every mode");
    check(exact_pre, "net rate with preamble equals payload bytes over frame time plus preamble share, every mode");
}

void testNetBitrateTable() {
    const uint8_t qpsk_half = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    netBitrateTable(OFDMParams{}, 0);
    netBitrateTable(OFDMParams{}, qpsk_half);
    OFDMParams narrow;
    narrow.target_bw_hz = 6000.0f;
    netBitrateTable(narrow, qpsk_half);
}

// ---------------------------------------------------------------------
bool mentions(const std::string& s, const char* word) { return s.find(word) != std::string::npos; }

void testValidate() {
    std::printf("=== 5: validateCarrierLinkConfig ===\n");
    const CarrierLinkConfig good = makeCarrierLinkConfig(OFDMParams{}, 0);
    check(validateCarrierLinkConfig(good).empty(), "a made configuration validates");

    CarrierLinkConfig c = good;
    c.frame.data_cells_per_symbol += 1;
    std::string s = validateCarrierLinkConfig(c);
    check(mentions(s, "data cells"), "cell-count mismatch names the data cells");
    std::printf("  %s\n", s.c_str());

    c = good; c.frame.symbols_per_frame = 0;
    s = validateCarrierLinkConfig(c);
    check(mentions(s, "no OFDM symbols"), "empty frame");
    std::printf("  %s\n", s.c_str());

    c = good; c.frame.symbols_per_frame = 1;
    s = validateCarrierLinkConfig(c);
    check(mentions(s, "too short"), "frame too short for the PLS or a codeword");
    std::printf("  %s\n", s.c_str());

    c = good; c.frame.pls_copies = 0;
    s = validateCarrierLinkConfig(c);
    check(mentions(s, "PLS"), "no PLS copies");
    std::printf("  %s\n", s.c_str());

    c = good; c.tx_mode = 60;
    s = validateCarrierLinkConfig(c);
    check(mentions(s, "not defined"), "undefined mode");
    std::printf("  %s\n", s.c_str());

    c = good;
    CarrierRun r; r.first_freq = -5000; r.count = 20000;
    c.ofdm.explicit_runs = {r};
    s = validateCarrierLinkConfig(c);
    check(mentions(s, "allocation"), "invalid allocation");
    std::printf("  %s\n", s.c_str());

    bool threw = false;
    try { CarrierTx tx(c); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "CarrierTx throws std::invalid_argument on a bad configuration");

    CarrierTx tx(good);
    const uint8_t b[4] = {1, 2, 3, 4};
    check(!tx.push(7, b, 4), "push refuses stream 7");
    check(!tx.push(0, b, 0), "push refuses an empty packet");
    std::vector<uint8_t> huge(kLinkMaxPacketBytes + 1, 0);
    check(!tx.push(0, huge.data(), huge.size()), "push refuses an over-long packet");
    check(tx.queuedBytes() == 0, "refused packets leave nothing queued");
    check(tx.push(6, b, 4) && tx.queuedBytes() > 6, "stream 6 accepted (packet overhead counted)");
    tx.reset();
    check(tx.queuedBytes() == 0 && tx.frameCounter() == 0 && tx.nextFrameHasPreamble() &&
          tx.stats().frames == 0, "reset restores the construction state");
}

// ---------------------------------------------------------------------
void testMake() {
    std::printf("=== 6: makeCarrierLinkConfig ===\n");
    OFDMParams big; big.fft_size = 4096; big.sample_rate = 192000;
    struct Case { const char* name; OFDMParams p; uint8_t robust; };
    const Case cases[] = {
        {"256 / 48 kHz, mode 0", OFDMParams{}, 0},
        {"256 / 48 kHz, QPSK 1/2", OFDMParams{}, 8},
        {"256 / 48 kHz, LowRate 1/4", OFDMParams{}, kLinkModeLowRateFrom},
        {"4096 / 192 kHz, mode 0", big, 0},
    };
    for (const Case& c : cases) {
        const CarrierLinkConfig cfg = makeCarrierLinkConfig(c.p, c.robust);
        const double sym = c.p.symbolDuration();
        const double dur = static_cast<double>(cfg.frame.symbols_per_frame) * sym;
        const LinkFrameGeometry g = linkFrameGeometry(cfg.frame, c.robust);
        std::printf("  %s: %zu symbols = %.1f ms, %zu codewords, %u PLS copies, preamble every %u frames\n",
                    c.name, cfg.frame.symbols_per_frame, dur * 1000.0, g.codewords,
                    static_cast<unsigned>(cfg.frame.pls_copies), cfg.preamble_every_frames);
        check(g.ok && g.codewords >= 1, "frame holds a codeword of the most robust mode");
        check(cfg.frame.pls_copies == linkPlsCopiesFor(c.robust), "PLS copies from linkPlsCopiesFor");
        check(dur >= 0.100 - 1e-9, "frame reaches the target duration");
        // Smallest count: one symbol less is either under the target or too small for a codeword.
        LinkFrameConfig fewer = cfg.frame;
        fewer.symbols_per_frame -= 1;
        const bool minimal = (dur - sym < 0.100 - 1e-9) ||
                             (fewer.symbols_per_frame == 0) ||
                             linkFrameGeometry(fewer, c.robust).codewords < 1;
        check(minimal, "no shorter frame would do");
        const double want = std::max(1.0, std::round(1.0 / dur));
        check(cfg.preamble_every_frames == static_cast<uint32_t>(want), "preamble cadence rounds 1 s over the frame");
        check(validateCarrierLinkConfig(cfg).empty(), "made configuration validates");
        check(cfg.ofdm.fft_size == c.p.fft_size && cfg.ofdm.sample_rate == c.p.sample_rate, "ofdm copied unchanged");
    }
    const CarrierLinkConfig off = makeCarrierLinkConfig(OFDMParams{}, 0, 0.100, 0.0);
    check(off.preamble_every_frames == 0, "interval 0 gives cadence 0");
    const CarrierLinkConfig tiny = makeCarrierLinkConfig(OFDMParams{}, 0, 0.100, 0.001);
    check(tiny.preamble_every_frames == 1, "short interval gives cadence 1");
    bool threw = false;
    try { makeCarrierLinkConfig(OFDMParams{}, 60); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "undefined most robust mode throws");
}

// ---------------------------------------------------------------------
void testQueueLimit() {
    std::printf("=== 7: transmit queue limit ===\n");
    const CarrierLinkConfig cfg = makeCarrierLinkConfig(OFDMParams{}, 0);
    CarrierTx tx(cfg);
    const std::vector<uint8_t> data(kLinkMaxPacketBytes, 0x5A);
    size_t accepted = 0, per_packet = 0;
    for (; accepted < 4000 && tx.push(0, data.data(), data.size()); ++accepted)
        if (accepted == 0) per_packet = tx.queuedBytes();
    std::printf("  %zu packets of %zu queued bytes accepted, %zu queued, limit %zu\n",
                accepted, per_packet, tx.queuedBytes(), kLinkMaxQueuedBytes);
    check(per_packet > kLinkMaxPacketBytes, "a queued packet counts its header and CRC");
    check(accepted == kLinkMaxQueuedBytes / per_packet, "push accepts exactly as many full packets as fit under the limit");
    check(tx.queuedBytes() <= kLinkMaxQueuedBytes, "the queue never passes kLinkMaxQueuedBytes");
    check(tx.queuedBytes() + per_packet > kLinkMaxQueuedBytes, "the next full packet would have passed the limit");
    const size_t before = tx.queuedBytes();
    check(!tx.push(0, data.data(), data.size()), "a packet that would pass the limit is refused");
    check(tx.queuedBytes() == before, "a refused push queues nothing");
    // A packet that still fits is accepted (the refusal is about the limit,
    // not about the queue having been full once).
    const size_t overhead = per_packet - kLinkMaxPacketBytes;
    const bool fits = before + overhead + 1 <= kLinkMaxQueuedBytes;
    check(tx.push(0, data.data(), 1) == fits, "a one-byte packet is accepted exactly when it fits");
    // Frames drain the queue and push accepts again.
    ComplexBuf out;
    for (size_t f = 0; f < 100000 && tx.queuedBytes() > 0; ++f) tx.emitFrame(out);
    check(tx.queuedBytes() == 0, "emitFrame drains the queue");
    check(tx.push(0, data.data(), data.size()), "push accepts again after the queue drained");
}

// FNV-1a over the bit patterns of every sample.
uint64_t hashSamples(const ComplexBuf& x) {
    uint64_t h = 1469598103934665603ull;
    auto mix = [&h](float v) {
        uint32_t u;
        std::memcpy(&u, &v, 4);
        for (int i = 0; i < 4; ++i) { h ^= (u >> (8 * i)) & 0xFFu; h *= 1099511628211ull; }
    };
    for (const auto& c : x) { mix(c.real()); mix(c.imag()); }
    return h;
}

// A fingerprint of a sample stream that survives the last bit of a float. The
// FFT twiddles (fft_engine.cpp) are float cosf and sinf, and the C libraries
// disagree on a few of them by one ulp (the default plan below, MSVC against
// glibc: 4 of the 128 twiddles of the 256-point transform), so the transmitted
// samples differ between platforms by up to one float ulp (measured: 733 of
// 31808 floats differ, largest difference 1.49e-8 on a peak of 0.18, which is
// 1.2e-8 of the signal's rms). A bit-exact hash of the samples therefore only
// holds on the compiler it was measured with. This takes kProjections random
// +-1 projections of the stream (a fixed xorshift generator), each a sum in
// double over every float. Measured on the default plan below (L2 norm 7.955):
// MSVC against g++ moves a projection by 2.0e-7 at most (2.5e-8 of the norm).
// The tolerance (1e-6 of the norm, 8e-6) is 40 times that and still catches any
// single sample changed by more than 8e-6, or a gain change of about 1e-6; a
// changed pilot polarity moves the stream by a few percent of its norm.
constexpr size_t kProjections = 16;

struct Fingerprint {
    size_t floats = 0;
    double norm = 0.0;                  // L2 norm of the samples
    double proj[kProjections] = {};
};

Fingerprint fingerprint(const ComplexBuf& x) {
    Fingerprint f;
    f.floats = 2 * x.size();
    uint64_t s = 0x9E3779B97F4A7C15ull;
    auto sign = [&s]() {
        s ^= s >> 12; s ^= s << 25; s ^= s >> 27;
        return ((s * 0x2545F4914F6CDD1Dull) >> 63) ? 1.0 : -1.0;
    };
    for (size_t j = 0; j < kProjections; ++j) {
        double acc = 0.0, e = 0.0;
        for (const auto& c : x) {
            const double re = static_cast<double>(c.real()), im = static_cast<double>(c.imag());
            acc += sign() * re + sign() * im;
            e += re * re + im * im;
        }
        f.proj[j] = acc;
        f.norm = std::sqrt(e);
    }
    return f;
}

// ---------------------------------------------------------------------
void testPreambleLength() {
    std::printf("=== 8: preamble long symbols ===\n");
    // K = 2 plans transmit what they always did. The pin was taken from the
    // transmitter with the default two long symbols (the same generatePreamble
    // call as before K existed; ofdm_chain_test pins that call itself).
    {
        CarrierLinkConfig cfg = makeCarrierLinkConfig(OFDMParams{}, 8);
        check(cfg.frame.preamble_long_syms == 2, "default plan has two long symbols");
        CarrierTx tx(cfg);
        std::mt19937 rng(12345);
        fillQueue(rng, tx, 3000);
        ComplexBuf out;
        for (int i = 0; i < 3; ++i) tx.emitFrame(out);
        const uint64_t h = hashSamples(out);
        std::printf("  default FFT 256 plan, 3 frames: %zu samples, hash %016llx\n", out.size(),
                    static_cast<unsigned long long>(h));
        // The pin is the fingerprint (above) of the samples measured with MSVC;
        // the bit hash is printed for reference only: it is 00efc0f5de16ec58 with
        // MSVC and 651e954ffb404bb2 with g++ 13 on glibc, for the same input,
        // because of the one-ulp twiddle differences described at fingerprint().
        // History of the pin: 0xac2bfe8e2454b45d (before the preamble cover),
        // 0xa0805c61d7513e29 (before the pilot polarity), the polarity on the
        // pilots of every frame symbol (same 15904 samples, only the pilots
        // changed on the air), 0xffe4f51b82ba7f6d until the two pilots within
        // one subcarrier of the carrier's center were given a constant sign;
        // the fingerprint below was taken after that change (those two pilots
        // changed and nothing else, same 15904 samples).
        constexpr size_t kPinFloats = 31808;
        constexpr double kPinProj[kProjections] = {
            -10.6902203422, -3.18284841115, 2.18520034408, -3.57440112508,
            10.6287818563, 5.32139604189, -3.33789131744, -0.559730008015,
            6.11715472862, 7.38749674476, -5.44809670071, 5.55904691923,
            5.43743664655, 4.05019074887, -10.7379244296, -3.66099016741
        };
        constexpr double kRelTol = 1e-6;   // of the L2 norm; MSVC against g++ measured 2.0e-7 absolute, 2.5e-8 of the norm
        const Fingerprint fp = fingerprint(out);
        double worst = 0.0;
        for (size_t j = 0; j < kProjections; ++j) worst = std::max(worst, std::fabs(fp.proj[j] - kPinProj[j]));
        std::printf("  fingerprint: %zu floats, norm %.9g, largest projection error %.3e (tolerance %.3e)\n",
                    fp.floats, fp.norm, worst, kRelTol * fp.norm);
        for (size_t j = 0; j < kProjections; ++j) std::printf("    proj[%zu] = %.12g\n", j, fp.proj[j]);
        check(fp.floats == kPinFloats, "default plan's three frames are 15904 samples");
        check(worst <= kRelTol * fp.norm, "default plan's three frames match the stored fingerprint");
    }
    // K from the rule through makeCarrierLinkConfig.
    OFDMParams ssb;
    ssb.fft_size = 256; ssb.sample_rate = 8000;
    { CarrierRun r; r.first_freq = -38; r.count = 77; ssb.explicit_runs = {r}; }
    const int qpsk = findMode(Modulation::QPSK, FECRate::Rate_1_2, 1);
    {
        const CarrierLinkConfig k2 = makeCarrierLinkConfig(ssb, static_cast<uint8_t>(qpsk));
        const CarrierLinkConfig k2f = makeCarrierLinkConfig(ssb, static_cast<uint8_t>(qpsk), 0.1, 1.0, qpsk);
        const CarrierLinkConfig k4 = makeCarrierLinkConfig(ssb, static_cast<uint8_t>(qpsk), 0.1, 1.0, kLinkModeLowRateFrom);
        check(k2.frame.preamble_long_syms == 2, "no floor mode given: two long symbols");
        check(k2f.frame.preamble_long_syms == 2, "QPSK 1/2 floor on the SSB plan: two long symbols");
        check(k4.frame.preamble_long_syms == 4, "mode 48 floor on the SSB plan: four long symbols");
        check(carrierPreambleSamples(k4) == 640 + 4 * 288, "K = 4 SSB preamble is 640 + 4 x 288 samples");
        check(carrierPreambleSamples(k2) == 640 + 2 * 288, "K = 2 SSB preamble is 640 + 2 x 288 samples");
        check(validateCarrierLinkConfig(k4).empty(), "K = 4 plan validates");
        // The frame itself does not change with K.
        check(k4.frame.symbols_per_frame == k2.frame.symbols_per_frame && k4.frame.pls_copies == k2.frame.pls_copies &&
              k4.preamble_every_frames == k2.preamble_every_frames, "K does not change the frame or the cadence");
        CarrierTx tx(k4);
        ComplexBuf out;
        check(tx.nextFrameHasPreamble() && tx.nextFrameSamples() == carrierPreambleSamples(k4) + carrierFrameSamples(k4),
              "K = 4 first frame length");
        tx.emitFrame(out);
        check(out.size() == carrierPreambleSamples(k4) + carrierFrameSamples(k4), "K = 4 emitted length");
        OFDMModulator m(k4.ofdm);
        const ComplexBuf pre = m.generatePreamble(4);
        check(pre.size() == carrierPreambleSamples(k4) && std::equal(pre.begin(), pre.end(), out.begin()),
              "K = 4 frame starts with generatePreamble(4)");
        // Net bit rate counts the longer preamble.
        const double r4 = carrierNetBitrate(k4, static_cast<uint8_t>(qpsk));
        const double r2 = carrierNetBitrate(k2, static_cast<uint8_t>(qpsk));
        check(r4 > 0 && r4 < r2, "a longer preamble lowers the net bit rate");
        std::printf("  SSB QPSK 1/2: K=2 %.1f bit/s, K=4 %.1f bit/s, interval %u frames\n", r2, r4, k4.preamble_every_frames);
        // Round trip at K = 4 through the plain receiver at known timing.
        std::mt19937 rng(777);
        CarrierTx t2(k4);
        const std::vector<LinkPacket> sent = fillQueue(rng, t2, 600);
        Harness h(k4);
        ComplexBuf stream;
        std::vector<Emitted> es;
        while (t2.queuedBytes() > 0) es.push_back(emit(t2, stream));
        std::vector<LinkPacket> got;
        bool ok = true;
        for (const Emitted& e : es) {
            LinkFrameResult res;
            if (!h.feed(stream, e, res)) { ok = false; break; }
            for (auto& p : drain(h.sink)) got.push_back(std::move(p));
        }
        check(ok && samePackets(sent, got), "K = 4 round trip at known timing");
    }
    // Forced counts and refusals.
    {
        const CarrierLinkConfig f = makeCarrierLinkConfig(OFDMParams{}, 8, 0.1, 1.0, -1, 7);
        check(f.frame.preamble_long_syms == 7, "forced count of 7");
        const CarrierLinkConfig g = makeCarrierLinkConfig(OFDMParams{}, 8, 0.1, 1.0, kLinkModeLowRateFrom, 3);
        check(g.frame.preamble_long_syms == 3, "a forced count overrides the rule");
        for (unsigned bad : {1u, 17u, 200u}) {
            bool threw = false;
            std::string what;
            try { makeCarrierLinkConfig(OFDMParams{}, 8, 0.1, 1.0, -1, static_cast<uint8_t>(bad)); }
            catch (const std::invalid_argument& e) { threw = true; what = e.what(); }
            check(threw && what.find("between 2 and 16 long symbols") != std::string::npos,
                  "a forced count outside 2 to 16 throws the sentence");
        }
        bool threw = false;
        try { makeCarrierLinkConfig(OFDMParams{}, 8, 0.1, 1.0, 47); } catch (const std::invalid_argument&) { threw = true; }
        check(threw, "an undefined floor mode throws");
        CarrierLinkConfig v = f;
        v.frame.preamble_long_syms = 1;
        check(validateCarrierLinkConfig(v).find("between 2 and 16 long symbols") != std::string::npos, "validate refuses K = 1");
        v.frame.preamble_long_syms = 17;
        check(validateCarrierLinkConfig(v).find("between 2 and 16 long symbols") != std::string::npos, "validate refuses K = 17");
    }
}

// ---------------------------------------------------------------------
// The frame follows the profile built from the declared modes; the mode the
// transmitter starts in changes neither the frame length, nor K, nor the PLS
// copy count.
void testProfile() {
    std::printf("=== 9: configuration from a frame profile ===\n");
    const uint8_t q12 = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const uint8_t q64 = static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_2_3, 1));
    const uint8_t m48 = kLinkModeLowRateFrom;
    OFDMParams fft64; fft64.fft_size = 64; fft64.sample_rate = 12000; fft64.cp_samples = 8;
    OFDMParams ssb; ssb.fft_size = 256; ssb.sample_rate = 8000;
    { CarrierRun r; r.first_freq = -38; r.count = 77; ssb.explicit_runs = {r}; }
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz", fft64}, {"SSB FFT 256 at 8 kHz", ssb}, {"default 256 at 48 kHz", OFDMParams{}} };
    for (const P& p : ps) {
        const LinkFrameProfile prof = linkFrameProfileFor(p.o, {q12, m48, q64}, 0.100);
        CarrierLinkConfig base = makeCarrierLinkConfig(p.o, prof, 1.0);
        char msg[200];
        std::snprintf(msg, sizeof msg, "%s: K %u, %zu symbols, %u PLS copies", p.name,
                      static_cast<unsigned>(base.frame.preamble_long_syms), base.frame.symbols_per_frame,
                      static_cast<unsigned>(base.frame.pls_copies));
        std::printf("  %s\n", msg);
        check(base.frame.preamble_long_syms == prof.K && base.frame.symbols_per_frame == prof.symbols &&
              base.frame.pls_copies == prof.pls_copies, msg);
        check(validateCarrierLinkConfig(base).empty(), "a configuration from a profile validates");
        const double frame_s = static_cast<double>(prof.symbols) * p.o.symbolDuration();
        check(base.preamble_every_frames == static_cast<uint32_t>(std::max(1.0, std::round(1.0 / frame_s))),
              "preamble cadence rounds the interval over the profile's frame");
        // Whatever mode the transmitter starts in, the frame is the profile's.
        for (const uint8_t start : {q12, q64, m48}) {
            CarrierLinkConfig c = base;
            c.tx_mode = start;
            check(validateCarrierLinkConfig(c).empty(), "every declared mode validates on the profile's frame");
            CarrierTx tx(c);
            ComplexBuf out;
            tx.emitFrame(out);
            check(out.size() == carrierPreambleSamples(c) + carrierFrameSamples(c) &&
                  c.frame.preamble_long_syms == prof.K && c.frame.symbols_per_frame == prof.symbols &&
                  carrierFrameSamples(c) == prof.symbols * p.o.symbolLength(),
                  "the emitted frame and preamble follow the profile, not tx_mode");
            check(linkPlanCheck(c.frame) == linkPlanCheck(base.frame), "the plan check does not depend on tx_mode");
        }
        // A profile of one fast mode gives another frame and preamble.
        const LinkFrameProfile fast = linkFrameProfileFor(p.o, {q64}, 0.100);
        const CarrierLinkConfig fc = makeCarrierLinkConfig(p.o, fast, 1.0);
        check(fc.frame.symbols_per_frame <= base.frame.symbols_per_frame && fc.frame.preamble_long_syms <= base.frame.preamble_long_syms,
              "a set without the floor mode gets a frame and a preamble no longer than with it");
        // The overload with a most robust mode builds the same configuration as
        // the profile it stands for.
        const CarrierLinkConfig old = makeCarrierLinkConfig(p.o, q12, 0.100, 1.0, m48);
        LinkFrameProfile same;
        same.K = old.frame.preamble_long_syms; same.symbols = old.frame.symbols_per_frame;
        same.pls_copies = linkPlsCopiesFor(q12); same.floor_mode = q12;   // the frame is sized for it
        const CarrierLinkConfig viaProf = makeCarrierLinkConfig(p.o, same, 1.0);
        check(viaProf.frame.symbols_per_frame == old.frame.symbols_per_frame &&
              viaProf.frame.preamble_long_syms == old.frame.preamble_long_syms &&
              viaProf.frame.pls_copies == old.frame.pls_copies &&
              viaProf.preamble_every_frames == old.preamble_every_frames && viaProf.tx_mode == old.tx_mode,
              "the mode-and-floor overload gives the configuration of the profile it stands for");
    }
    // Refusals.
    LinkFrameProfile bad = linkFrameProfileFor(OFDMParams{}, {q12}, 0.100);
    auto throws = [&](const LinkFrameProfile& q) {
        try { (void)makeCarrierLinkConfig(OFDMParams{}, q, 1.0); } catch (const std::invalid_argument&) { return true; }
        return false;
    };
    LinkFrameProfile b1 = bad; b1.K = 1;
    LinkFrameProfile b2 = bad; b2.K = 17;
    LinkFrameProfile b3 = bad; b3.symbols = 0;
    LinkFrameProfile b4 = bad; b4.pls_copies = 0;
    LinkFrameProfile b5 = bad; b5.floor_mode = 47;
    LinkFrameProfile b6 = bad; b6.symbols = 1;           // holds no codeword of the floor mode
    check(throws(b1) && throws(b2) && throws(b3) && throws(b4) && throws(b5) && throws(b6),
          "a profile with K outside 2 to 16, no symbols, no PLS copies, an undefined floor mode, or a frame too short is refused");
    check(!throws(bad), "the unmodified profile is accepted");
}

} // namespace

int main() {
    try {
        testCounts();
        testRoundTrips();
        testSetMode();
        testNetBitrate();
        testNetBitrateTable();
        testValidate();
        testMake();
        testQueueLimit();
        testPreambleLength();
        testProfile();
    } catch (const std::exception& e) {
        std::printf("EXCEPTION: %s\n", e.what());
        return 2;
    }
    if (g_failures) { std::printf("carrier_tx_test: %d FAILED\n", g_failures); return 1; }
    std::printf("carrier_tx_test: all passed\n");
    return 0;
}
