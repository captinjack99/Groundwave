/**
 * @file carrier_tx_test.cpp
 * @brief CarrierTx and the configuration helpers of carrier_link.hpp on the
 *        stream air interface: preamble and frame lengths, round trips through
 *        a plain OFDM demodulator at known timing, a mode change received, net
 *        bit rate against counted air time, refusals, the queue limit, the
 *        preamble length, and makeCarrierLinkConfig.
 *
 * CarrierRx is not used here (it is tested with its own files). Every frame,
 * pilot, and data cell of the transmitter against a reference encoder is in
 * carrier_air_tx_test; restart(), holes, and mode change timing are in
 * carrier_air_restart_test.
 */
#include "carrier_link.hpp"
#include "snr_calculator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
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

OFDMParams bigParams() {
    OFDMParams p;
    p.fft_size = 4096;
    p.sample_rate = 192000;
    return p;
}

OFDMParams fft64Params() {
    OFDMParams p;
    p.fft_size = 64;
    p.sample_rate = 12000;
    p.cp_samples = 8;
    return p;
}

// The single-sideband plan with one run of 77 carriers (the capacity plan).
OFDMParams ssbOneRunParams() {
    OFDMParams p;
    p.fft_size = 256;
    p.sample_rate = 8000;
    CarrierRun r; r.first_freq = -38; r.count = 77;
    p.explicit_runs = {r};
    return p;
}

// A carrier that declares `declared` and starts in `start`.
CarrierLinkConfig configOf(const OFDMParams& o, const std::vector<uint8_t>& declared, uint8_t start,
                           uint8_t long_syms = 0) {
    CarrierModes m;
    m.declared = declared;
    m.preamble_long_syms = long_syms;
    CarrierLinkConfig c = makeCarrierLinkConfig(o, m);
    c.tx_mode = start;
    return c;
}

// Plain receiver at known timing: processPreamble on the K long symbols of
// every preamble, demodulate each frame symbol with the pilot signs of the
// frame's word and counter, decode with AirStreamDecoder.
struct Harness {
    CarrierLinkConfig cfg;
    OFDMDemodulator   demod;
    AirPilotSigns     signs;
    std::unique_ptr<AirStreamDecoder> dec;
    LinkDepacketizer  sink;
    bool have_pre = false;
    explicit Harness(const CarrierLinkConfig& c)
        : cfg(c), demod(c.ofdm), signs(c.air.pilots, airWordEncode(c.tx_mode, 0), 0) {
        demod.setPilotSignSource(signs.source());
        AirStreamConfig sc;
        sc.plan = c.air.plan;
        sc.mode = c.tx_mode;
        sc.interleaver_seed = c.air.interleaver_seed;
        sc.P_pre = c.air.preamble_every_frames;
        dec = std::make_unique<AirStreamDecoder>(sc);
    }

    // `x` is one emitted frame, with its preamble when `preamble`. Returns
    // false when the demodulator or the decoder refused something.
    bool feed(const ComplexBuf& x, bool preamble, uint64_t Z, uint32_t f, uint8_t mode) {
        const size_t sym = cfg.ofdm.symbolLength();
        const size_t S = cfg.air.frame.symbols, K = cfg.air.preamble_long_syms;
        size_t pos = 0;
        if (preamble) {
            const size_t shortn = carrierPreambleShortSamples(cfg);
            const ComplexBuf longs(x.begin() + static_cast<std::ptrdiff_t>(shortn),
                                   x.begin() + static_cast<std::ptrdiff_t>(shortn + K * sym));
            if (!demod.processPreamble(longs, have_pre ? PreambleUse::Refresh : PreambleUse::Acquire, K)) return false;
            have_pre = true;
            pos = carrierPreambleSamples(cfg);
        }
        if (!have_pre || x.size() != pos + S * sym) return false;
        signs.setWord(airWordEncode(mode, 0));
        signs.setFrame(f);
        const size_t D = demod.allocation().dataCount();
        ComplexBuf one(sym), eq, cells;
        demod.beginFrame();   // the frame's first symbol is symbol 0 of the pilot signs
        for (size_t s = 0; s < S; ++s) {
            one.assign(x.begin() + static_cast<std::ptrdiff_t>(pos + s * sym),
                       x.begin() + static_cast<std::ptrdiff_t>(pos + (s + 1) * sym));
            if (!demod.demodulate(one, eq) || eq.size() != D) return false;
            cells.insert(cells.end(), eq.begin(), eq.end());
        }
        const std::vector<float> nv(cells.size(), 1e-3f);
        return dec->feedFrame(Z, f, cells.data(), nv.data(), sink).accepted;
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

// Emit the next frame and give it to the receiver.
bool sendOne(CarrierTx& tx, Harness& rx) {
    const bool pre = tx.nextFrameHasPreamble();
    const uint64_t Z = tx.superframe();
    const uint32_t f = tx.frameCounter();
    const uint8_t mode = tx.mode();
    const size_t predicted = tx.nextFrameSamples();
    ComplexBuf x;
    const size_t n = tx.emitFrame(x);
    check(n == predicted && x.size() == n, "emitFrame appends and returns nextFrameSamples()");
    return rx.feed(x, pre, Z, f, mode);
}

// Frames until every packet pushed is on the air, received as they go.
bool sendAll(CarrierTx& tx, Harness& rx, size_t& frames) {
    while (tx.queuedBytes() > 0 || tx.framesUntilSent() > 0) {
        if (!sendOne(tx, rx) || ++frames > 4000) return false;
    }
    return true;
}

// ---------------------------------------------------------------------
void testCounts() {
    std::printf("=== 1: preamble and frame lengths ===\n");
    struct Case { const char* name; OFDMParams o; };
    const Case cases[] = { {"default 256 / 48 kHz", OFDMParams{}}, {"two runs", twoRunParams()},
                           {"4096 / 192 kHz", bigParams()} };
    for (const Case& c : cases) {
        for (AirPreambles how : {kCarrierPreamblesDefault, AirPreambles::Cadence}) {
            CarrierLinkConfig cfg = configOf(c.o, {48}, 48);
            cfg.air.preambles = how;
            CarrierTx tx(cfg);
            const size_t sym = cfg.ofdm.symbolLength(), K = cfg.air.preamble_long_syms;
            const size_t pre = carrierPreambleSamples(cfg), fr = carrierFrameSamples(cfg);
            const uint32_t P = cfg.air.preamble_every_frames;
            check(pre == (3 + K) * sym, "preamble sample formula");
            check(fr == cfg.air.frame.symbols * sym, "frame sample formula");
            {
                OFDMModulator m(cfg.ofdm);
                ComplexBuf padded;
                m.appendPreamble(K, 3 * sym, padded);
                check(padded.size() == pre, "carrierPreambleSamples equals the modulator's padded preamble");
            }
            // Two preamble places at the full cadence, one superframe otherwise.
            const uint32_t n = how == AirPreambles::Cadence ? 2 * P + 1 : kAirSuperframeFrames + 1;
            size_t wrong = 0, sent = 0;
            ComplexBuf buf;
            for (uint32_t i = 0; i < n; ++i) {
                // The transmission starts with one whatever the setting.
                const bool want = i == 0 || (how == AirPreambles::Cadence ? i % P == 0
                                                  : how == AirPreambles::Beacon && i % kAirSuperframeFrames == 0);
                if (want) ++sent;
                if (tx.nextFrameHasPreamble() != want) ++wrong;
                buf.clear();
                if (tx.emitFrame(buf) != fr + (want ? pre : 0)) ++wrong;
            }
            check(wrong == 0, "a preamble before the frames the setting names and no other");
            check(tx.stats().frames == n && tx.stats().preambles == sent, "stats count frames and preambles");
            std::printf("  %s: frame %zu samples, preamble %zu, %zu in %u frames\n", c.name, fr, pre, sent, n);
        }
    }
}

// ---------------------------------------------------------------------
void roundTrip(const char* label, const OFDMParams& ofdm, const std::vector<uint8_t>& declared, uint8_t mode,
               uint32_t seed) {
    const CarrierLinkConfig cfg = configOf(ofdm, declared, mode);
    const std::string why = validateCarrierLinkConfig(cfg);
    if (!why.empty()) {
        check(false, "round-trip configuration valid");
        std::printf("    %s\n", why.c_str());
        return;
    }
    CarrierTx tx(cfg);
    Harness rx(cfg);
    std::mt19937 rng(seed);
    const size_t superframe_bytes = static_cast<size_t>(carrierNetBitrate(cfg, mode) / 8.0 *
        64.0 * static_cast<double>(carrierFrameSamples(cfg)) / cfg.ofdm.sample_rate);
    const auto sent = fillQueue(rng, tx, std::min<size_t>(superframe_bytes / 4 + 600, 6000));
    size_t frames = 0;
    check(sendAll(tx, rx, frames), "demodulation and decoding of every frame");
    const auto got = drain(rx.sink);
    const AirStreamDecoderStats& st = rx.dec->stats();
    std::printf("  %s mode %u: %zu frames, %llu / %llu codewords, %zu / %zu packets\n", label,
                static_cast<unsigned>(mode), frames, static_cast<unsigned long long>(st.decoded),
                static_cast<unsigned long long>(st.completed), got.size(), sent.size());
    check(st.decoded == st.completed && st.completed > 0, "every codeword accepted");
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
    for (uint8_t m : modes) roundTrip("default allocation", OFDMParams{}, {m}, m, ++seed);
    for (uint8_t m : {modes[1], modes[2]}) roundTrip("two-run plan", twoRunParams(), {m}, m, ++seed);
    roundTrip("4096 / 192 kHz", bigParams(), {modes[1]}, modes[1], ++seed);
    // A preamble of the floor mode's length under a denser mode.
    roundTrip("SSB one run, K = 4", ssbOneRunParams(), {modes[3], modes[1]}, modes[1], ++seed);
}

// ---------------------------------------------------------------------
// The transmitter's side of a change (where it lands, holes, restarts) is in
// carrier_air_restart_test; this is the receiving side: a decoder told of each
// change loses nothing across it.
void testSetMode() {
    std::printf("=== 3: setMode mid-stream, received ===\n");
    const uint8_t lowest = static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_2, 4));
    const uint8_t seq[] = {static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)),
                           static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_2_3, 1)),
                           lowest,
                           static_cast<uint8_t>(findMode(Modulation::QAM16, FECRate::Rate_3_4, 1))};
    const CarrierLinkConfig cfg = configOf(OFDMParams{}, {lowest, seq[0], seq[1], seq[3]}, lowest);
    CarrierTx tx(cfg);
    Harness rx(cfg);
    std::mt19937 rng(0x77);
    check(!tx.setMode(46), "setMode refuses an undefined mode");
    std::vector<LinkPacket> sent;
    size_t frames = 0;
    bool ran = true;
    // The first frames go out in the starting mode.
    for (int k = 0; k < 3; ++k) { ran = ran && sendOne(tx, rx); ++frames; }
    for (uint8_t m : seq) {
        check(tx.setMode(m) && tx.pendingMode() == m, "setMode schedules a change");
        const uint64_t at = tx.pendingSuperframe();
        check(rx.dec->setMode(at, m), "the decoder takes the change");
        // Packets on the air in the old mode, over the change, and after it.
        while (ran && (tx.pendingMode() >= 0 || tx.superframe() < at)) {
            if (tx.queuedBytes() < 200 && tx.superframe() * 64 + tx.frameCounter() + 24 > at * 64) {
                const auto v = fillQueue(rng, tx, 400);
                sent.insert(sent.end(), v.begin(), v.end());
            }
            ran = sendOne(tx, rx) && ++frames < 4000;
        }
        check(tx.mode() == m, "the change took effect");
        const auto v = fillQueue(rng, tx, 600);
        sent.insert(sent.end(), v.begin(), v.end());
        ran = ran && sendAll(tx, rx, frames);
    }
    const AirStreamDecoderStats& st = rx.dec->stats();
    const auto got = drain(rx.sink);
    std::printf("  %zu frames, %llu codewords completed, %llu failed, %llu lost, %zu / %zu packets\n", frames,
                static_cast<unsigned long long>(st.completed), static_cast<unsigned long long>(st.failed),
                static_cast<unsigned long long>(st.lost), got.size(), sent.size());
    check(ran, "demodulation and decoding of every frame");
    check(st.failed == 0 && st.lost == 0 && st.decoded == st.completed && st.completed > 0,
          "every codeword accepted across mode changes");
    check(samePackets(got, sent), "packets out equal packets in across mode changes");
}

// ---------------------------------------------------------------------
struct SuperframeCount { uint64_t samples = 0, payload = 0; };

// What `n` superframes hold, counted: samples appended and container payload
// bytes (packet bytes and padding) pulled, with the queue kept full.
SuperframeCount countSuperframes(CarrierTx& tx, size_t n) {
    const std::vector<uint8_t> data(1000, 0x3C);
    const uint64_t before = tx.stats().payload_bytes + tx.stats().padding_bytes;
    SuperframeCount c;
    ComplexBuf buf;
    for (size_t i = 0; i < 64 * n; ++i) {
        while (tx.queuedBytes() < tx.framePayloadBytes() + 2000) tx.push(0, data.data(), data.size());
        buf.clear();
        c.samples += tx.emitFrame(buf);
    }
    c.payload = tx.stats().payload_bytes + tx.stats().padding_bytes - before;
    return c;
}

// carrierNetBitrate and airNetRate against what two superframes hold.
void checkRate(const CarrierLinkConfig& cfg, uint8_t mode, const char* label) {
    CarrierTx tx(cfg);
    // A layered mode carries two streams, each in its base mode, on the same
    // samples; the counted payload is that of both.
    const LinkMode& lm = *linkMode(mode);
    const AirRate rate = airNetRate(cfg.air.plan, lm.hierarchy ? lm.hp_mode : mode, cfg.air.preambles,
                                    kAirPreambleRestarts, cfg.air.preamble_long_syms);
    double both = rate.bitsPerSecond();
    if (lm.hierarchy)
        both += airNetRate(cfg.air.plan, lm.lp_mode, cfg.air.preambles, kAirPreambleRestarts,
                           cfg.air.preamble_long_syms).bitsPerSecond();
    (void)countSuperframes(tx, 1);   // past the first superframe
    const SuperframeCount c = countSuperframes(tx, 2);
    const double air = static_cast<double>(c.samples) / cfg.ofdm.sample_rate;
    const double measured = static_cast<double>(c.payload) * 8.0 / air;
    const double predicted = carrierNetBitrate(cfg, mode);
    const double err = std::fabs(predicted - measured) / measured;
    std::printf("  %s mode %2u: predicted %10.1f bit/s, counted %10.1f bit/s (%.4f %%)\n", label,
                static_cast<unsigned>(mode), predicted, measured, 100.0 * err);
    check(rate.ok && c.samples == 2 * rate.air_samples, "two superframes are 2 x airNetRate's samples");
    check(std::fabs(predicted - both) <= 1e-9 * predicted, "carrierNetBitrate is airNetRate's");
    check(err < 0.005, "net bit rate within 0.5 % of counted air time");
}

void testNetBitrate() {
    std::printf("=== 4: carrierNetBitrate against counted air time ===\n");
    const uint8_t q12 = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    for (const uint8_t m : {q12, static_cast<uint8_t>(kLinkModeLowRateFrom)}) {
        checkRate(configOf(OFDMParams{}, {m}, m), m, "default ");
        checkRate(configOf(twoRunParams(), {m}, m), m, "two runs");
    }
    checkRate(configOf(bigParams(), {q12}, q12), q12, "4096    ");
    const CarrierLinkConfig cfg = configOf(OFDMParams{}, {q12}, q12);
    check(carrierNetBitrate(cfg, 46) == 0.0, "undefined mode has no rate");
}

// ---------------------------------------------------------------------
// The same count for every mode a narrow carrier can send, K set by the mode.
void testNetBitrateTable() {
    std::printf("=== 4b: carrierNetBitrate against counted air time, every mode ===\n");
    OFDMParams narrow;
    narrow.target_bw_hz = 10000.0f;
    unsigned defined = 0, counted = 0;
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const uint8_t m = static_cast<uint8_t>(i);
        if (!linkMode(m)) continue;
        ++defined;
        CarrierLinkConfig cfg;
        try {
            cfg = configOf(narrow, {m}, m);
        } catch (const std::invalid_argument& e) {
            std::printf("  mode %2u not sent: %s\n", i, e.what());
            continue;
        }
        ++counted;
        checkRate(cfg, m, "10 kHz  ");
    }
    std::printf("  %u modes defined, %u counted\n", defined, counted);
    check(counted > 0 && counted == defined, "every defined mode is sent on this carrier");
}

// ---------------------------------------------------------------------
bool mentions(const std::string& s, const char* word) { return s.find(word) != std::string::npos; }

void testValidate() {
    std::printf("=== 5: validateCarrierLinkConfig ===\n");
    const CarrierLinkConfig good = configOf(OFDMParams{}, {48}, 48);
    check(validateCarrierLinkConfig(good).empty(), "a made configuration validates");

    CarrierLinkConfig c = good;
    c.air.plan.data_cells += 1;
    std::string s = validateCarrierLinkConfig(c);
    check(mentions(s, "data cells"), "cell-count mismatch names the data cells");
    std::printf("  %s\n", s.c_str());

    c = good; c.air.frame.symbols = 0;
    s = validateCarrierLinkConfig(c);
    check(mentions(s, "frame length in symbols"), "empty frame");
    std::printf("  %s\n", s.c_str());

    c = good; c.tx_mode = 46;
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
// The plans, K, the rates, and the refusals are in carrier_air_config_test
// (testPlans, testModesAndSeed, testFactoryRefusals). Here: every derived
// field against its rule on other plans, and the starting mode.
void testMake() {
    std::printf("=== 6: makeCarrierLinkConfig ===\n");
    const uint8_t low = kLinkModeLowRateFrom;
    struct Case { const char* name; OFDMParams p; std::vector<uint8_t> declared; };
    const Case cases[] = {
        {"256 / 48 kHz, mode 0", OFDMParams{}, {0}},
        {"256 / 48 kHz, three modes", OFDMParams{}, {26, 8, low}},
        {"two runs, QPSK 1/2", twoRunParams(), {8}},
        {"4096 / 192 kHz, mode 0 and 8", bigParams(), {8, 0}},
    };
    for (const Case& c : cases) {
        CarrierModes m;
        m.declared = c.declared;
        const CarrierLinkConfig cfg = makeCarrierLinkConfig(c.p, m);
        const AirPlan plan = airPlanFromOfdm(c.p);
        const AirFrame frame = airFrame(plan);
        uint8_t K = 0, start = c.declared[0];
        for (const uint8_t d : c.declared) {
            K = std::max(K, linkPreambleLongSymsFor(d, c.p));
            const float a = linkModeLossPointDb(d), b = linkModeLossPointDb(start);
            if (a < b || (a == b && d < start)) start = d;
        }
        std::printf("  %s: %u symbols, K %u, preamble every %u frames, starts in mode %u\n", c.name,
                    static_cast<unsigned>(frame.symbols), static_cast<unsigned>(K),
                    static_cast<unsigned>(cfg.air.preamble_every_frames), static_cast<unsigned>(cfg.tx_mode));
        check(cfg.air.frame.symbols == frame.symbols,
              "the frame is the plan's");
        check(cfg.air.preamble_long_syms == K,
              "K is the largest over the declared modes");
        check(cfg.air.preamble_every_frames == airPreamble(plan, K).P_pre, "the preamble interval is the plan's");
        check(cfg.tx_mode == start, "tx_mode is the declared mode with the lowest loss point");
        check(cfg.air.pilots != nullptr && validateCarrierLinkConfig(cfg).empty(), "made configuration validates");
        check(cfg.ofdm.fft_size == c.p.fft_size && cfg.ofdm.sample_rate == c.p.sample_rate &&
              cfg.ofdm.explicit_runs.size() == c.p.explicit_runs.size(), "ofdm copied unchanged");
    }
}

// ---------------------------------------------------------------------
void testQueueLimit() {
    std::printf("=== 7: transmit queue limit ===\n");
    const CarrierLinkConfig cfg = configOf(OFDMParams{}, {26}, 26);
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
// FFT twiddles (fft_engine.cpp) are float cosf and sinf, on which C libraries
// can differ by one ulp, so a bit-exact hash of the samples is not a portable
// pin. This takes kProjections random +-1 projections of the stream (a fixed
// xorshift generator), each a sum in double over every float. The tolerance
// (1e-6 of the L2 norm, about 8e-6 here) is far above one ulp a sample and
// still catches any single sample changed by more than that, or a gain change
// of about 1e-6.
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
    // What a K = 2 plan puts on the air. The pin covers one padded preamble
    // and three frames: the pilot signs, the interleaved cells, and the levels.
    {
        const CarrierLinkConfig cfg = configOf(OFDMParams{}, {8}, 8);
        check(cfg.air.preamble_long_syms == 2, "default plan has two long symbols");
        CarrierTx tx(cfg);
        std::mt19937 rng(12345);
        fillQueue(rng, tx, 3000);
        ComplexBuf out;
        for (int i = 0; i < 3; ++i) tx.emitFrame(out);
        const uint64_t h = hashSamples(out);
        std::printf("  default FFT 256 plan, 3 frames: %zu samples, hash %016llx\n", out.size(),
                    static_cast<unsigned long long>(h));
        // The pin is the fingerprint (above) of the samples measured with MSVC;
        // the bit hash is printed for reference only (MSVC gives
        // 5194028ce4629831). 16128 samples: (3 + 2) x 288 of preamble and
        // 3 x 17 x 288 of frames.
        constexpr size_t kPinFloats = 32256;
        constexpr double kPinProj[kProjections] = {
            -1.84244609688, -2.83293604077, 5.81730515295, 1.31245077932,
            -11.8430690242, 0.466163413074, 0.958640629947, 4.1302343937,
            3.79128820652, 6.8551731208, -1.22579813906, -10.5941177153,
            -7.01609512611, 0.40694721969, -13.6109397284, 0.153512630428
        };
        constexpr double kRelTol = 1e-6;   // of the L2 norm
        const Fingerprint fp = fingerprint(out);
        double worst = 0.0;
        for (size_t j = 0; j < kProjections; ++j) worst = std::max(worst, std::fabs(fp.proj[j] - kPinProj[j]));
        std::printf("  fingerprint: %zu floats, norm %.9g, largest projection error %.3e (tolerance %.3e)\n",
                    fp.floats, fp.norm, worst, kRelTol * fp.norm);
        for (size_t j = 0; j < kProjections; ++j) std::printf("    proj[%zu] = %.12g\n", j, fp.proj[j]);
        check(fp.floats == kPinFloats, "default plan's three frames are 16128 samples");
        check(worst <= kRelTol * fp.norm, "default plan's three frames match the stored fingerprint");
    }
    // K from the rule.
    const OFDMParams ssb = ssbOneRunParams();
    const uint8_t qpsk = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    {
        const CarrierLinkConfig k2 = configOf(ssb, {qpsk}, qpsk);
        const CarrierLinkConfig k4 = configOf(ssb, {qpsk, kLinkModeLowRateFrom}, qpsk);
        const size_t sym = ssb.symbolLength();
        check(k2.air.preamble_long_syms == 2, "SSB, one run, QPSK 1/2 alone: two long symbols");
        check(k4.air.preamble_long_syms == 4, "SSB, one run, with mode 48: four long symbols");
        check(carrierPreambleSamples(k4) == (3 + 4) * sym, "K = 4 SSB preamble is 7 symbols");
        check(carrierPreambleSamples(k2) == (3 + 2) * sym, "K = 2 SSB preamble is 5 symbols");
        check(validateCarrierLinkConfig(k4).empty(), "K = 4 plan validates");
        check(k4.air.frame.symbols == k2.air.frame.symbols, "K does not change the frame");
        CarrierTx tx(k4);
        ComplexBuf out;
        check(tx.nextFrameHasPreamble() && tx.nextFrameSamples() == carrierPreambleSamples(k4) + carrierFrameSamples(k4),
              "K = 4 first frame length");
        tx.emitFrame(out);
        check(out.size() == carrierPreambleSamples(k4) + carrierFrameSamples(k4), "K = 4 emitted length");
        OFDMModulator m(k4.ofdm);
        ComplexBuf pre;
        m.appendPreamble(4, 3 * sym, pre);
        check(pre.size() == carrierPreambleSamples(k4) && out.size() >= pre.size() &&
              std::equal(pre.begin(), pre.end(), out.begin()), "K = 4 frame starts with the padded preamble of 4");
        // Net bit rate counts the longer preamble.
        const double r4 = carrierNetBitrate(k4, qpsk);
        const double r2 = carrierNetBitrate(k2, qpsk);
        check(r4 > 0 && r4 < r2, "a longer preamble lowers the net bit rate");
        std::printf("  SSB (one run) QPSK 1/2: K=2 %.1f bit/s, K=4 %.1f bit/s, interval %u frames\n", r2, r4,
                    k4.air.preamble_every_frames);
    }
    // Forced counts and refusals.
    {
        const CarrierLinkConfig f = configOf(OFDMParams{}, {8}, 8, 7);
        check(f.air.preamble_long_syms == 7, "forced count of 7");
        const CarrierLinkConfig g = configOf(OFDMParams{}, {8, kLinkModeLowRateFrom}, 8, 3);
        check(g.air.preamble_long_syms == 3, "a forced count overrides the rule");
        for (unsigned bad : {1u, 17u, 200u}) {
            bool threw = false;
            std::string what;
            try { (void)configOf(OFDMParams{}, {8}, 8, static_cast<uint8_t>(bad)); }
            catch (const std::invalid_argument& e) { threw = true; what = e.what(); }
            check(threw && what.find("between 2 and 16 long symbols") != std::string::npos,
                  "a forced count outside 2 to 16 throws the sentence");
        }
        CarrierLinkConfig v = f;
        v.air.preamble_long_syms = 1;
        check(validateCarrierLinkConfig(v).find("between 2 and 16 long symbols") != std::string::npos, "validate refuses K = 1");
        v.air.preamble_long_syms = 17;
        check(validateCarrierLinkConfig(v).find("between 2 and 16 long symbols") != std::string::npos, "validate refuses K = 17");
    }
}

// ---------------------------------------------------------------------
// The declared modes set K, and through it the preamble interval. The frame is
// the plan's, and the mode the transmitter starts in changes nothing on the
// sample grid.
void testDeclaredModes() {
    std::printf("=== 9: configuration from the declared modes ===\n");
    const uint8_t q12 = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const uint8_t q64 = static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_2_3, 1));
    const uint8_t m48 = kLinkModeLowRateFrom;
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz", fft64Params()}, {"SSB (one run) FFT 256 at 8 kHz", ssbOneRunParams()},
                     {"default 256 at 48 kHz", OFDMParams{}} };
    for (const P& p : ps) {
        const CarrierLinkConfig base = configOf(p.o, {q12, m48, q64}, m48);
        const size_t frame = carrierFrameSamples(base), pre = carrierPreambleSamples(base);
        std::printf("  %s: K %u, %u symbols, preamble every %u frames\n", p.name,
                    static_cast<unsigned>(base.air.preamble_long_syms), static_cast<unsigned>(base.air.frame.symbols),
                    base.air.preamble_every_frames);
        for (const uint8_t start : {q12, q64, m48}) {
            CarrierLinkConfig c = base;
            c.tx_mode = start;
            check(validateCarrierLinkConfig(c).empty(), "every declared mode validates on the carrier");
            CarrierTx tx(c);
            ComplexBuf out;
            tx.emitFrame(out);
            check(tx.mode() == start && out.size() == pre + frame,
                  "the emitted preamble and frame do not depend on tx_mode");
        }
        // A set of one fast mode: the same frame, a preamble no longer.
        const CarrierLinkConfig fc = configOf(p.o, {q64}, q64);
        check(carrierFrameSamples(fc) == frame, "the frame does not depend on the declared modes");
        check(carrierPreambleSamples(fc) <= pre,
              "a set without the floor mode gets a preamble no longer than with it");
    }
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
        testDeclaredModes();
    } catch (const std::exception& e) {
        std::printf("EXCEPTION: %s\n", e.what());
        return 2;
    }
    if (g_failures) { std::printf("carrier_tx_test: %d FAILED\n", g_failures); return 1; }
    std::printf("carrier_tx_test: all passed\n");
    return 0;
}
