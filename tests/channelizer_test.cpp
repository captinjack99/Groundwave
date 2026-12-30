/**
 * @file channelizer_test.cpp
 * @brief The per-carrier channelizer: rate factors, the filter plan, passband,
 *        stopband, group delay, block independence, squelch and AGC, the wide
 *        and narrow filters, retune, the transmit lead-in and lead-out, the
 *        neighbor and composite gates, and the loopback through CarrierTx and
 *        CarrierRx at integer and rational rate ratios.
 *
 * Usage: channelizer_test [--full] [section ...]   (no section runs the default run)
 *        channelizer_test --list                   (prints the sections)
 *        channelizer_test --covers name ...        (checks that the names given are the
 *                                                   default run's sections, each once)
 * `channelizer_test sweep` prints the neighbor loss table without gates.
 */
#include "channelizer.hpp"

#include "band_plan.hpp"
#include "carrier_link.hpp"
#include "fft_engine.hpp"
#include "soundcard_modem.hpp"
#include "snr_calculator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <functional>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;
int g_checks   = 0;
bool g_full    = false;   // --full: the long sweeps and confirmations

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

std::string num(const char* f, double a = 0.0, double b = 0.0, double c = 0.0) {
    char buf[512];
    std::snprintf(buf, sizeof(buf), f, a, b, c);
    return std::string(buf);
}

constexpr double kPi = 3.14159265358979323846;

template <class E>
bool throwsWith(const std::function<void()>& fn, const std::string& text) {
    try { fn(); } catch (const E& e) { return std::string(e.what()) == text; }
    catch (...) { return false; }
    return false;
}

// ---------------------------------------------------------------------------
// Configurations A to E
// ---------------------------------------------------------------------------

struct Case {
    std::string name;
    uint32_t fd = 0, fo = 0;
    double fc = 0.0;
    OFDMParams ofdm;
    bool complex_route = false;
};

CarrierRun run(int first, size_t count) {
    CarrierRun r; r.first_freq = first; r.count = count; return r;
}

OFDMParams symmetricOfdm(size_t fft, uint32_t rate, int half_carriers, uint32_t cp = 0) {
    OFDMParams o;
    o.fft_size = static_cast<uint16_t>(fft);
    o.sample_rate = rate;
    o.dc_null = false;
    o.cp_samples = cp;
    o.explicit_runs = {run(-half_carriers, static_cast<size_t>(2 * half_carriers + 1))};
    return o;
}

Case caseA() {
    Case c; c.name = "A 48k/48k FFT256";
    c.fd = 48000; c.fo = 48000; c.fc = 12000.0;
    c.ofdm.fft_size = 256; c.ofdm.sample_rate = 48000; c.ofdm.target_bw_hz = 9600.f;
    c.ofdm.cyclic_prefix = CyclicPrefix::CP_1_8;
    return c;
}

Case caseB() {
    Case c; c.name = "B 192k/12k";
    CarrierSpec s;
    s.segments.push_back({63250.0, 70750.0});
    s.subcarrier_spacing_hz = 187.5;
    s.cp_duration_s = 0.000667;
    s.center_hz = 67000.0;
    // The filters are judged on this numerology; no link is built on it (the
    // stream air interface refuses its frame), so the link is not asked for one.
    const CarrierPlan p = derivePlanOfBand(192000, s);
    if (!p.ok || p.decimation != 16 || p.ofdm.sample_rate != 12000) {
        std::printf("case B: derivePlanOfBand did not give M = 16 at 12 kHz: ok=%d M=%u rate=%u (%s)\n",
                    p.ok ? 1 : 0, p.decimation, p.ofdm.sample_rate, p.refusal.c_str());
        std::exit(2);
    }
    c.fd = 192000; c.fo = 12000; c.fc = 67000.0; c.ofdm = p.ofdm;
    return c;
}

Case caseC() {
    Case c; c.name = "C 48k/32k (2/3)";
    c.fd = 48000; c.fo = 32000; c.fc = 12000.0;
    c.ofdm.fft_size = 256; c.ofdm.sample_rate = 32000; c.ofdm.target_bw_hz = 8000.f;
    c.ofdm.cyclic_prefix = CyclicPrefix::CP_1_8;
    return c;
}

Case caseD() {
    Case c; c.name = "D 44.1k/48k (160/147)";
    c.fd = 44100; c.fo = 48000; c.fc = 11000.0;
    c.ofdm.fft_size = 256; c.ofdm.sample_rate = 48000; c.ofdm.target_bw_hz = 9600.f;
    c.ofdm.cyclic_prefix = CyclicPrefix::CP_1_8;
    return c;
}

Case caseE() {
    Case c; c.name = "E 19.2k/19.2k FFT64";
    c.fd = 19200; c.fo = 19200; c.fc = 4800.0;
    c.ofdm.fft_size = 64; c.ofdm.sample_rate = 19200; c.ofdm.target_bw_hz = 3000.f;
    c.ofdm.cyclic_prefix = CyclicPrefix::CP_1_8;
    return c;
}

// 44.1 kHz device, 8 kHz OFDM: the ratio 80/441 is outside the rational
// resampler's range, so the exact-ratio stage converts it.
Case caseF() {
    Case c; c.name = "F 44.1k/8k (80/441)";
    c.fd = 44100; c.fo = 8000; c.fc = 6000.0;
    c.ofdm.fft_size = 64; c.ofdm.sample_rate = 8000; c.ofdm.target_bw_hz = 2400.f;
    c.ofdm.cyclic_prefix = CyclicPrefix::CP_1_8;
    return c;
}

// The same OFDM numerology with a whole-number factor (M = 6): the loopback floor of the
// plan's own filters, without the exact stage.
Case caseF0() {
    Case c = caseF();
    c.name = "F0 48k/8k (M=6)";
    c.fd = 48000;
    return c;
}

std::vector<Case> allCases() { return {caseA(), caseB(), caseC(), caseD(), caseE(), caseF()}; }

ChannelFilterRequest requestOf(const Case& c, bool complex_input, double R = 0.0) {
    ChannelFilterRequest q;
    q.device_rate_hz = c.fd;
    q.ofdm_rate_hz = c.fo;
    q.center_hz = complex_input ? 0.0 : c.fc;
    q.complex_input = complex_input;
    q.pass_edge_hz = channelPassEdgeHz(c.ofdm);
    q.acquisition_range_hz = R;
    q.cp_samples = c.ofdm.cpLength();
    return q;
}

ChannelFilterPlan planOf(const Case& c, bool complex_input, double R = 0.0) {
    return planChannelFilters(requestOf(c, complex_input, R));
}

RxChannelizerConfig rxCfg(const Case& c, const ChannelFilterPlan& p, bool complex_input) {
    RxChannelizerConfig r;
    r.filters = p;
    r.center_hz = complex_input ? 0.0 : c.fc;
    r.complex_input = complex_input;
    r.symbol_samples = c.ofdm.symbolLength();
    r.start_wide = false;
    // Filter measurements read the filter, not the AGC: pin the gain at 0 dB.
    r.agc.min_gain_db = 0.f;
    r.agc.max_gain_db = 0.f;
    r.agc.initial_gain_db = 0.f;
    return r;
}

// ---------------------------------------------------------------------------
// Signals
// ---------------------------------------------------------------------------

// Mean |z|^2 of the output of a fresh channelizer fed a tone, measured after
// the filter has settled. `f_in` is the input frequency (real route: the real
// tone's frequency; complex route: the offset from the mixer center).
double toneOutPower(const Case& c, const ChannelFilterPlan& p, bool complex_input,
                    double f_in, double amp, bool wide = false,
                    ComplexBuf* keep = nullptr) {
    RxChannelizer rx(rxCfg(c, p, complex_input));
    rx.setWide(wide);
    const double fd = static_cast<double>(c.fd);
    const double fo = static_cast<double>(c.fo);
    const size_t settle = static_cast<size_t>(3.0 * rx.totalDelaySamples()) + 200;
    const size_t want_out = settle + 4000;
    const size_t n_in = static_cast<size_t>(std::ceil(static_cast<double>(want_out) * fd / fo)) + 100;
    ComplexBuf all, out;
    const size_t chunk = 4096;
    std::vector<float> xr(chunk);
    ComplexBuf xc(chunk);
    for (size_t i0 = 0; i0 < n_in; i0 += chunk) {
        const size_t n = std::min(chunk, n_in - i0);
        if (!complex_input) {
            for (size_t i = 0; i < n; ++i) {
                const double ph = std::fmod(2.0 * kPi * f_in * static_cast<double>(i0 + i) / fd, 2.0 * kPi);
                xr[i] = static_cast<float>(amp * std::cos(ph));
            }
            rx.process(xr.data(), n, out);
        } else {
            for (size_t i = 0; i < n; ++i) {
                const double ph = std::fmod(2.0 * kPi * f_in * static_cast<double>(i0 + i) / fd, 2.0 * kPi);
                xc[i] = ComplexSample(static_cast<float>(amp * std::cos(ph)), static_cast<float>(amp * std::sin(ph)));
            }
            rx.process(xc.data(), n, out);
        }
        all.insert(all.end(), out.begin(), out.end());
    }
    if (all.size() <= settle + 100) return -1.0;
    double e = 0.0;
    size_t cnt = 0;
    for (size_t k = settle; k < all.size(); ++k) { e += std::norm(all[k]); ++cnt; }
    if (keep) keep->assign(all.begin() + static_cast<ptrdiff_t>(settle), all.end());
    return e / static_cast<double>(cnt);
}

double db10(double x) { return 10.0 * std::log10(std::max(x, 1e-30)); }

// Mean power gain over a set of probe tones, in dB, complex route.
double meanGainDb(const Case& c, const ChannelFilterPlan& p, double lo, double hi, int npts,
                  bool wide = false) {
    double acc = 0.0;
    for (int i = 0; i < npts; ++i) {
        const double u = lo + (hi - lo) * (static_cast<double>(i) + 0.5) / npts;
        acc += toneOutPower(c, p, true, u, 1.0, wide);
    }
    return db10(acc / npts);
}

// ---------------------------------------------------------------------------
// Link helpers
// ---------------------------------------------------------------------------

int findMode(Modulation m, FECRate r, uint8_t repeat, bool lowrate = false) {
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const LinkMode* lm = linkMode(static_cast<uint8_t>(i));
        if (lm && lm->mod == m && lm->rate == r && lm->repeat == repeat &&
            (i >= kLinkModeLowRateFrom) == lowrate)
            return static_cast<int>(i);
    }
    return -1;
}

uint8_t modeQpsk12() { return static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)); }
uint8_t modeQam64_23() { return static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_2_3, 1)); }

// The stream format needs at least 8 pilots and 33 data cells a symbol, which
// the narrow carriers here do not have. The sections that decode use the same
// carrier with a finer spacing: the FFT is doubled, the runs with it, until the
// configuration is accepted. The rates, the occupied band, and the prefix in
// samples, which are what the channel filters are designed from, stay. The
// sections that only measure filters keep the narrow carrier (plainBurst).
CarrierLinkConfig linkCfg(const OFDMParams& narrow, uint8_t mode) {
    CarrierModes m;
    m.declared = {mode};
    OFDMParams p = narrow;
    p.cp_samples = static_cast<uint32_t>(narrow.cpLength());
    for (;;) {
        try {
            const CarrierLinkConfig c = makeCarrierLinkConfig(p, m);
            const std::string why = validateCarrierLinkConfig(c);
            if (!why.empty()) throw std::invalid_argument(why);
            return c;
        } catch (const std::invalid_argument& e) {
            if (p.fft_size >= 1024) {
                std::printf("link configuration refused: %s\n", e.what());
                std::exit(2);
            }
        }
        p.fft_size = static_cast<uint16_t>(2 * p.fft_size);
        for (CarrierRun& r : p.explicit_runs) {
            r.first_freq = static_cast<decltype(r.first_freq)>(2 * r.first_freq);
            r.count = static_cast<decltype(r.count)>(2 * r.count - 1);
        }
    }
}

// Frames a burst has when the test decodes it: the receiver tunes in within 20,
// then decodes the frames it held.
constexpr size_t kDecodeFrames = 24;

// Stream frames that last as long as `tenths` tenths of a second, and no fewer
// than kDecodeFrames.
size_t framesFor(const CarrierLinkConfig& cfg, size_t tenths) {
    const double frame_s = static_cast<double>(carrierFrameSamples(cfg)) / cfg.ofdm.sample_rate;
    return std::max(kDecodeFrames, static_cast<size_t>(std::ceil(0.1 * static_cast<double>(tenths) / frame_s)));
}

// Fill the queue of `tx` with random packets.
void topUp(CarrierTx& tx, std::mt19937& rng) {
    while (tx.queuedBytes() < 2 * tx.framePayloadBytes() + 64) {
        std::vector<uint8_t> d(40);
        for (auto& b : d) b = static_cast<uint8_t>(rng());
        if (!tx.push(static_cast<uint8_t>(rng() % 7), d.data(), d.size())) break;
    }
}

ComplexBuf makeFrames(const CarrierLinkConfig& cfg, size_t nframes, uint32_t seed) {
    CarrierTx tx(cfg);
    std::mt19937 rng(seed);
    ComplexBuf x;
    for (size_t f = 0; f < nframes; ++f) {
        topUp(tx, rng);
        tx.emitFrame(x);
    }
    return x;
}

struct LinkResult {
    bool locked = false;
    uint64_t acquisitions = 0, locks_lost = 0;
    uint64_t frames = 0, codewords = 0, ok = 0;
    // Mean over decoded frames, the first frame of the burst left out: the receiver
    // reads it at about -31 dB even from a clean baseband signal with no channel
    // filter (every later frame there reads under -100 dB), and in a linear mean
    // that one frame would hide what the filters do.
    double evm_lin = 0.0;
    size_t evm_n = 0;
    double evmDb() const { return evm_n ? db10(evm_lin / static_cast<double>(evm_n)) : 0.0; }
    // One lock made, none lost, and every codeword decoded.
    bool clean() const { return acquisitions == 1 && locks_lost == 0 && codewords > 0 && ok == codewords; }
};

// A receiver fed in pieces. `sent` is the number of frames in the burst. Only
// those are counted: past the end of the burst the receiver reads frames of
// silence or noise, whose codewords were never transmitted.
struct Decoder {
    CarrierRx rx;
    size_t sent;
    LinkResult r;
    Decoder(const CarrierLinkConfig& cfg, size_t frames_sent) : rx(cfg), sent(frames_sent) {}
    void feed(const ComplexBuf& bb) {
        const size_t chunk = 1000;
        for (size_t i = 0; i < bb.size(); i += chunk) {
            rx.process(bb.data() + i, std::min(chunk, bb.size() - i));
            for (const CarrierRxFrame& f : rx.takeFrames()) {
                const uint64_t index = f.superframe * kAirSuperframeFrames + f.counter;
                if (index >= sent) continue;
                ++r.frames;
                r.codewords += f.stream.completed;
                r.ok += f.stream.decoded;
                if (index > 0 && std::isfinite(f.evm_db)) { r.evm_lin += std::pow(10.0, f.evm_db / 10.0); ++r.evm_n; }
            }
        }
    }
    LinkResult result() {
        const CarrierRxStats st = rx.stats();
        r.acquisitions = st.acquisitions;
        r.locks_lost = st.locks_lost;
        r.locked = st.acquisitions > 0;
        return r;
    }
};

LinkResult decode(const CarrierLinkConfig& cfg, const ComplexBuf& bb, size_t sent) {
    Decoder d(cfg, sent);
    d.feed(bb);
    return d.result();
}

// `c` for a receiver of `cfg`: the channelizer's AGC steps once a symbol, so it
// has to know the symbol of the carrier it receives (linkCfg may have made it longer).
Case onCarrier(const Case& c, const CarrierLinkConfig& cfg) {
    Case d = c;
    d.ofdm = cfg.ofdm;
    return d;
}

// The signal of the sections that only measure filters: `tenths` blocks of
// about 100 ms of OFDM symbols with random QPSK cells, a preamble before every
// tenth block. No link format, so any carrier can be measured.
ComplexBuf plainBurst(const OFDMParams& o, size_t tenths, uint32_t seed) {
    OFDMModulator mod(o);
    std::mt19937 rng(seed);
    const size_t D = mod.dataSubcarriers();
    const size_t symbols = static_cast<size_t>(std::ceil(0.1 * o.sample_rate / static_cast<double>(o.symbolLength())));
    const float a = static_cast<float>(std::sqrt(0.5));
    ComplexBuf x, part, cells(D * symbols);
    for (size_t f = 0; f < tenths; ++f) {
        if (f % 10 == 0) {
            const ComplexBuf pre = mod.generatePreamble(2);
            x.insert(x.end(), pre.begin(), pre.end());
        }
        for (ComplexSample& c : cells) {
            const uint32_t v = rng();
            c = ComplexSample((v & 1u) ? a : -a, (v & 2u) ? a : -a);
        }
        mod.beginFrame();
        part.clear();
        mod.modulateSymbols(cells.data(), cells.size(), part);
        x.insert(x.end(), part.begin(), part.end());
    }
    return x;
}

// Real device-rate samples of one burst of `nframes` frames.
std::vector<float> txBurst(const Case& c, const ComplexBuf& frames, uint16_t fft, bool ramp,
                           double center_hz, ChannelFilterPlan* plan_out, double tx_image_floor_db) {
    ChannelFilterRequest txq = requestOf(c, false);
    txq.tx_image_required_rejection_db = tx_image_floor_db;
    const ChannelFilterPlan p = planChannelFilters(txq);
    if (!p.ok) { std::printf("tx plan refused: %s\n", p.refusal.c_str()); std::exit(2); }
    if (plan_out) *plan_out = p;
    TxChannelizerConfig t;
    t.filters = p;
    t.center_hz = center_hz;
    t.short_period_samples = fft / 4;
    t.fft_size = fft;
    t.ramp_s = ramp ? channelizer::kDefaultRampSeconds : 0.0;
    TxChannelizer tx(t);
    std::vector<float> out;
    // One allocation: a burst of 80 frames of the narrow numerologies is 200 MB, and a vector that
    // grows by doubling holds up to three times that while it copies.
    out.reserve(static_cast<size_t>(1.02 * static_cast<double>(frames.size()) * static_cast<double>(c.fd) /
                                    static_cast<double>(c.fo)) + 65536);
    tx.keyUp();
    // Feed frame by frame the way the engine will (first call carries the preamble).
    const size_t chunk = 3000;
    for (size_t i = 0; i < frames.size(); i += chunk)
        tx.process(frames.data() + i, std::min(chunk, frames.size() - i), out);
    tx.keyDown(out);
    if (tx.leadInMismatches() != 0) std::printf("  note: lead-in mismatches %llu\n",
        static_cast<unsigned long long>(tx.leadInMismatches()));
    return out;
}

// A burst of `nframes` stream frames of `cfg`.
std::vector<float> txDevice(const Case& c, const CarrierLinkConfig& cfg, size_t nframes,
                            uint32_t seed, bool ramp, double center_hz,
                            ChannelFilterPlan* plan_out = nullptr, double tx_image_floor_db = 0.0) {
    return txBurst(c, makeFrames(cfg, nframes, seed), cfg.ofdm.fft_size, ramp, center_hz, plan_out,
                   tx_image_floor_db);
}

// A plainBurst of the carrier of `o`.
std::vector<float> txDevice(const Case& c, const OFDMParams& o, size_t tenths, uint32_t seed, bool ramp,
                            double center_hz, ChannelFilterPlan* plan_out = nullptr,
                            double tx_image_floor_db = 0.0) {
    return txBurst(c, plainBurst(o, tenths, seed), o.fft_size, ramp, center_hz, plan_out, tx_image_floor_db);
}

// Everything `rx` makes of `dev` followed by `pad` samples of silence, fed in chunks of 4096
// without copying the burst (the bursts of the long runs are hundreds of MB).
ComplexBuf feedPadded(RxChannelizer& rx, const std::vector<float>& dev, size_t pad) {
    const size_t total = dev.size() + pad, chunk = 4096;
    std::vector<float> zeros(chunk, 0.f);
    ComplexBuf bb, out;
    for (size_t i = 0; i < total; i += chunk) {
        const size_t n = std::min(chunk, total - i);
        if (i + n <= dev.size()) {
            rx.process(dev.data() + i, n, out);
        } else {
            std::vector<float> c(n, 0.f);
            if (i < dev.size()) std::copy(dev.begin() + static_cast<std::ptrdiff_t>(i), dev.end(), c.begin());
            rx.process(c.data(), n, out);
        }
        bb.insert(bb.end(), out.begin(), out.end());
    }
    return bb;
}

// `a` plus `b` delayed by 37 samples and scaled by `gain`, 2000 samples longer; `a` is consumed
// (its storage is reused), so a burst of hundreds of MB exists once, not twice.
std::vector<float> withNeighbor(std::vector<float>&& a, const std::vector<float>& b, float gain = 1.f,
                                size_t delay = 37) {
    std::vector<float> sum(std::move(a));
    sum.resize(sum.size() + delay + 2000, 0.f);
    for (size_t i = delay; i - delay < b.size() && i < sum.size(); ++i) sum[i] += b[i - delay] * gain;
    return sum;
}

// The channelizer's output for `dev` with `d` listening, as the engine does it:
// the gain stands still while the receiver reads the pilot word or is locked.
ComplexBuf rxGainHeld(const Case& c, const CarrierLinkConfig& cfg, const std::vector<float>& dev,
                      const ChannelFilterPlan& rxplan, double center_hz, Decoder& d) {
    RxChannelizerConfig rc = rxCfg(onCarrier(c, cfg), rxplan, false);
    rc.center_hz = center_hz;
    rc.agc = ChannelAgcConfig();
    RxChannelizer rx(rc);
    const size_t pad = static_cast<size_t>(5.0 * static_cast<double>(carrierPreambleSamples(cfg)) *
                                           static_cast<double>(c.fd) / static_cast<double>(c.fo));
    const size_t total = dev.size() + pad, chunk = 1024;
    std::vector<float> in;
    ComplexBuf bb, out;
    for (size_t i = 0; i < total; i += chunk) {
        in.assign(std::min(chunk, total - i), 0.f);
        if (i < dev.size())
            std::copy(dev.begin() + static_cast<std::ptrdiff_t>(i),
                      dev.begin() + static_cast<std::ptrdiff_t>(std::min(dev.size(), i + in.size())), in.begin());
        rx.process(in.data(), in.size(), out);
        d.feed(out);
        rx.lockAgc(d.rx.gainShouldHold());
        bb.insert(bb.end(), out.begin(), out.end());
    }
    return bb;
}

LinkResult rxDecode(const Case& c, const CarrierLinkConfig& cfg, const std::vector<float>& dev,
                    const ChannelFilterPlan& rxplan, double center_hz, size_t sent) {
    Decoder d(cfg, sent);
    (void)rxGainHeld(c, cfg, dev, rxplan, center_hz, d);
    return d.result();
}

// ---------------------------------------------------------------------------
// Sections
// ---------------------------------------------------------------------------

void testRate() {
    std::printf("=== 1: planRateFactor ===\n");
    struct W { uint32_t fd, fo; uint32_t dec, up, down; };
    const W good[] = {
        {48000, 48000, 1, 1, 1}, {96000, 48000, 2, 1, 2}, {192000, 48000, 4, 1, 4},
        {192000, 12000, 16, 1, 16}, {192000, 3000, 64, 1, 64},
        {48000, 32000, 0, 2, 3}, {44100, 48000, 0, 160, 147}, {48000, 44100, 0, 147, 160},
        {88200, 48000, 0, 80, 147}};
    for (const W& w : good) {
        const RateFactor r = planRateFactor(w.fd, w.fo);
        const std::string tag = num("%.0f -> %.0f", w.fd, w.fo);
        check(r.ok && r.refusal.empty(), tag + " ok");
        check(r.decimation == w.dec && r.up == w.up && r.down == w.down, tag + " fields");
        check(r.device_rate_hz == w.fd && r.ofdm_rate_hz == w.fo, tag + " rates echoed");
    }
    // The pairs the converter accepted before the exact stage keep their fields and get no
    // exact stage. The old rule, restated: whole-number decimation up to 64, or a reduced ratio
    // with a numerator above 1 and both terms at most 160.
    {
        const uint32_t rates[] = {1000, 2400, 3000, 4000, 8000, 8820, 9600, 11025, 12000, 16000,
                                  22050, 24000, 32000, 44100, 48000, 64000, 88200, 96000, 176400,
                                  192000, 352800, 384000};
        size_t same = 0, now_exact = 0, refused = 0;
        for (uint32_t fd : rates) {
            for (uint32_t fo : rates) {
                const RateFactor r = planRateFactor(fd, fo);
                uint32_t a = fd, b = fo;
                while (b) { const uint32_t t = a % b; a = b; b = t; }
                const uint32_t up = fo / a, down = fd / a;
                const bool old_dec = up == 1 && down <= 64;
                const bool old_rat = up > 1 && up <= 160 && down <= 160;
                const std::string tag = num("%.0f -> %.0f", fd, fo);
                if (old_dec || old_rat) {
                    check(r.ok && !r.exact_ratio_stage && r.up == up && r.down == down &&
                              r.decimation == (old_dec ? down : 0u) && r.refusal.empty(),
                          tag + ": accepted before, unchanged");
                    ++same;
                } else if (static_cast<uint64_t>(up) > 64ull * down) {
                    check(!r.ok && !r.refusal.empty(), tag + ": not accepted before, more than 64 times up, refused");
                    ++refused;
                } else {
                    check(r.ok && r.exact_ratio_stage && r.decimation == 0 && r.up == up &&
                              r.down == down, tag + ": refused before, exact stage now");
                    ++now_exact;
                }
            }
        }
        std::printf("  %zu pairs unchanged, %zu now converted by the exact stage, %zu refused\n",
                    same, now_exact, refused);
        check(same > 0 && now_exact > 0 && refused > 0, "rate sweep reaches all three classes");
    }
    // Refused before with "...which the channelizer does not convert...": 48000/44101,
    // 65000/1000 (1/65), 384000/4000 (1/96), 44100/8000 (80/441). Now converted:
    struct X { uint32_t fd, fo, up, down; };
    const X exact[] = {{48000, 44101, 44101, 48000}, {65000, 1000, 1, 65}, {384000, 4000, 1, 96},
                       {44100, 8000, 80, 441}, {88200, 8000, 40, 441}, {22050, 8000, 160, 441},
                       {8000, 44100, 441, 80}, {176400, 8000, 20, 441}};
    for (const X& x : exact) {
        const RateFactor r = planRateFactor(x.fd, x.fo);
        const std::string tag = num("%.0f -> %.0f", x.fd, x.fo);
        check(r.ok && r.refusal.empty() && r.exact_ratio_stage && r.decimation == 0, tag + " exact stage");
        check(r.up == x.up && r.down == x.down && r.device_rate_hz == x.fd && r.ofdm_rate_hz == x.fo,
              tag + " reduced terms");
    }
    const RateFactor big = planRateFactor(1000, 64001);
    check(!big.ok && big.refusal == "The OFDM rate of 64001 Hz is more than 64 times the device "
                                    "rate of 1000 Hz, which the channelizer does not convert. "
                                    "Choose an OFDM rate of at most 64 times the device rate.",
          "OFDM rate above 64 times the device rate refused, sentence");
    check(planRateFactor(1000, 64000).ok, "OFDM rate at 64 times the device rate accepted");
    const RateFactor z = planRateFactor(48000, 0);
    check(!z.ok && z.refusal == "The device rate and the OFDM rate must both be above 0 Hz "
                                "(device 48000 Hz, OFDM 0 Hz).", "rate 0 refused, sentence");
}

void testPlan() {
    std::printf("=== 2: planChannelFilters ===\n");
    for (const Case& c : allCases()) {
        const ChannelFilterPlan p = planOf(c, false);
        check(p.ok, c.name + ": plan ok " + p.refusal);
        if (!p.ok) continue;
        const double r = static_cast<double>(c.fd) / static_cast<double>(c.fo);
        const size_t nrx = p.rx_narrow.taps.size(), ntx = p.tx.taps.size();
        check(nrx == 0 || nrx % 2 == 1, c.name + ": rx length odd");
        check(ntx == 0 || ntx % 2 == 1, c.name + ": tx length odd");
        check(p.rx_wide.taps.size() == nrx, c.name + ": wide length = narrow length");
        const size_t nr = std::max<size_t>(nrx, 1), nt = std::max<size_t>(ntx, 1);
        const bool rational = p.rate.decimation == 0;
        if (!rational) {
            check(std::fabs(p.rx_span - static_cast<double>(nr - 1) / r) < 1e-9, c.name + ": rx_span");
            check(std::fabs(p.tx_span - static_cast<double>(nt - 1) / r) < 1e-9, c.name + ": tx_span");
        } else {
            check(p.rx_span >= static_cast<double>(nr - 1) / r - 1e-9, c.name + ": rx_span includes the rational stage");
            check(p.tx_span >= static_cast<double>(nt - 1) / r - 1e-9, c.name + ": tx_span includes the rational stage");
        }
        check(std::fabs(p.rx_group_delay - 0.5 * p.rx_span) < 1e-9, c.name + ": rx delay = span/2");
        check(std::fabs(p.tx_group_delay - 0.5 * p.tx_span) < 1e-9, c.name + ": tx delay = span/2");
        check(std::fabs(p.span_budget - 0.5 * static_cast<double>(c.ofdm.cpLength())) < 1e-9, c.name + ": budget");
        check(p.over_budget == (p.rx_span + p.tx_span > p.span_budget + 1e-3), c.name + ": over_budget flag");
        std::printf("  %-22s P=%.1f stop=%.1f src=%d rx %zu taps tx %zu taps span rx %.2f tx %.2f budget %.1f "
                    "img rej rx %.1f tx %.1f dB over=%d notes=%zu\n",
                    c.name.c_str(), p.pass_edge_hz, p.rx_stop_edge_hz, static_cast<int>(p.rx_stop_source),
                    nrx, ntx, p.rx_span, p.tx_span, p.span_budget, p.rx_image_rejection_db,
                    p.tx_image_rejection_db, p.over_budget ? 1 : 0, p.notes.size());
    }
    // Compatibility with planConverterFilters on A.
    {
        const Case c = caseA();
        ModemConfig m;
        m.sample_rate = 48000;
        m.center_freq = static_cast<float>(c.fc);
        const ConverterFilterPlan old = planConverterFilters(m, c.ofdm);
        const ChannelFilterPlan p = planOf(c, false);
        std::printf("  A: old rx %zu tx %zu taps; new rx %zu tx %zu taps\n",
                    old.rx.taps.size(), old.tx.taps.size(), p.rx_narrow.taps.size(), p.tx.taps.size());
        check(old.rx.taps.size() == p.rx_narrow.taps.size(), "A: same receive filter length as planConverterFilters");
        check(old.tx.taps.size() == p.tx.taps.size(), "A: same transmit filter length as planConverterFilters");
    }
    // A forced length is honored.
    {
        const Case c = caseA();
        ChannelFilterRequest q = requestOf(c, false);
        q.forced_rx_taps = 65; q.forced_tx_taps = 33;
        const ChannelFilterPlan p = planChannelFilters(q);
        check(p.ok && p.rx_narrow.taps.size() == 65 && p.tx.taps.size() == 33, "forced lengths");
        q.forced_rx_taps = 5000;
        const ChannelFilterPlan p2 = planChannelFilters(q);
        check(p2.ok && p2.rx_narrow.taps.size() == channelizer::kMaxTaps, "forced length cut to kMaxTaps");
    }
}

void testForeign() {
    std::printf("=== 3: foreign edge (keep-out) distance sweep on B ===\n");
    const Case c = caseB();
    const double P = channelPassEdgeHz(c.ofdm);
    const double sp = static_cast<double>(c.fo) / c.ofdm.fft_size;
    double prev_rej = 1.0;
    double closest = -1.0;
    bool monotone = true;
    bool seen_ok = false;
    for (int k = 1; k <= 80; ++k) {
        ChannelFilterRequest q = requestOf(c, false);
        const double S = P + 0.5 * sp * k;
        q.foreign_edge_hz = S;
        q.foreign_source = StopEdgeSource::KeepOut;
        const ChannelFilterPlan p = planChannelFilters(q);
        if (!p.ok) {
            check(p.refusal.find("The receive filter that keeps the keep-out ") == 0 ||
                  p.refusal.find("The acquisition range") == 0, "refusal sentence at S=" + num("%.1f", S));
            check(!seen_ok, "no refusal beyond the closest planned distance");
            continue;
        }
        if (!seen_ok) closest = S;
        seen_ok = true;
        if (p.rx_stop_source == StopEdgeSource::KeepOut) {
            if (p.rx_foreign_rejection_db > prev_rej + 0.5 && prev_rej <= 0.0) monotone = false;
            prev_rej = p.rx_foreign_rejection_db;
            check(p.rx_foreign_rejection_db <= -30.0 + 1e-6, "planned keep-out is rejected by 30 dB: " +
                  num("%.2f", p.rx_foreign_rejection_db));
        }
    }
    check(monotone, "rejection does not get worse as the keep-out moves away");
    check(seen_ok, "some keep-out distance plans");
    std::printf("  closest keep-out that plans: %.1f Hz from the center = %.1f Hz beyond the pass edge = %.2f spacings\n",
                closest, closest - P, (closest - P) / sp);
    // The refusal sentence itself.
    ChannelFilterRequest q = requestOf(c, false);
    q.foreign_edge_hz = P + 0.5 * sp;
    q.foreign_source = StopEdgeSource::KeepOut;
    const ChannelFilterPlan p = planChannelFilters(q);
    check(!p.ok && p.refusal.find("needs ") != std::string::npos &&
          p.refusal.find("lengthen the cyclic prefix, or move the band away from it.") != std::string::npos,
          "refusal text for a keep-out beside the band: " + p.refusal);
}

void testPass() {
    std::printf("=== 4: passband ===\n");
    for (const Case& c : allCases()) {
        for (int complex_in = 0; complex_in < 2; ++complex_in) {
            const double R = 400.0;
            const ChannelFilterPlan p = planOf(c, complex_in != 0, R);
            if (!p.ok) { check(false, c.name + ": plan refused " + p.refusal); continue; }
            std::printf("  %-22s %s rx taps %zu (narrow dev %.4f dB, wide dev %.4f dB), tx taps %zu\n", c.name.c_str(),
                        complex_in ? "complex" : "real", p.rx_narrow.length(), p.rx_narrow.passband_dev_db,
                        p.rx_wide.passband_dev_db, p.tx.length());
            for (int wide = 0; wide < 2; ++wide) {
                const double edge = wide ? p.wide_pass_edge_hz : p.pass_edge_hz;
                double worst = 0.0;
                for (int i = 0; i <= 8; ++i) {
                    const double f = -edge + 2.0 * edge * i / 8.0;
                    const double f_in = complex_in ? f : c.fc + f;
                    // The wanted component alone: a real input also puts its mixing
                    // image into the output, which a power reading would add in.
                    ComplexBuf kept;
                    toneOutPower(c, p, complex_in != 0, f_in, 0.5, wide != 0, &kept);
                    const size_t settle = static_cast<size_t>(3.0 * RxChannelizer(rxCfg(c, p, complex_in != 0)).totalDelaySamples()) + 200;
                    std::complex<double> acc(0.0, 0.0);
                    for (size_t k = 0; k < kept.size(); ++k) {
                        const double ph = -2.0 * kPi * std::fmod(f * static_cast<double>(settle + k) /
                                                                 static_cast<double>(c.fo), 1.0);
                        acc += std::complex<double>(kept[k].real(), kept[k].imag()) *
                               std::complex<double>(std::cos(ph), std::sin(ph));
                    }
                    const double amp = std::abs(acc) / static_cast<double>(kept.size()) / 0.5;
                    worst = std::max(worst, std::fabs(amp - 1.0));
                }
                check(worst <= 0.0035, c.name + (complex_in ? " complex" : " real") + (wide ? " wide" : " narrow") +
                      num(": passband deviation %.5f", worst));
            }
        }
    }
}

// FFT for the image check.
using cd = std::complex<double>;
void fft(std::vector<cd>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const double ang = -2.0 * kPi / static_cast<double>(len);
        const cd wl(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            cd w(1.0, 0.0);
            for (size_t j = 0; j < len / 2; ++j) {
                const cd u = a[i + j], v = a[i + j + len / 2] * w;
                a[i + j] = u + v;
                a[i + j + len / 2] = u - v;
                w *= wl;
            }
        }
    }
}

void testStop() {
    std::printf("=== 5: stopband, alias, and image ===\n");
    for (const Case& c : allCases()) {
        const ChannelFilterPlan p = planOf(c, true);
        if (!p.ok) { check(false, c.name + ": complex plan refused " + p.refusal); continue; }
        const double P = p.pass_edge_hz;
        // Alias: tones at u = fo - f for f over the band; they fold onto f.
        if (c.fo < c.fd) {
            const double S = static_cast<double>(c.fo) - P;
            const double g = meanGainDb(c, p, S, S + 2.0 * P > 0.5 * c.fd ? 0.5 * c.fd : S + 2.0 * P, 24);
            std::printf("  %-22s alias band [%.0f, ...]: measured %.1f dB, plan rx_image_rejection %.1f dB\n",
                        c.name.c_str(), S, g, p.rx_image_rejection_db);
            // The plan's figure is the mean over [S, S + 2P] with frequencies past
            // Nyquist folded; probe tones beyond the device Nyquist do not exist,
            // so the measurement covers the part below it.
            check(g <= p.rx_image_rejection_db + 1.0 + 6.0 || g < -29.0,
                  c.name + num(": alias rejection %.1f dB", g));
        }
        // Image on the real route: the mirror component of a tone at fc + f.
        if (!(c.fd == c.fo || c.fd % c.fo == 0)) continue;
        const ChannelFilterPlan pr = planOf(c, false);
        if (!pr.ok || pr.rx_stop_source != StopEdgeSource::Image) continue;
        const size_t M = c.fd / c.fo;
        const size_t nfft = 8192;
        double acc = 0.0;
        int cnt = 0;
        for (int i = 0; i < 16; ++i) {
            const double f = -P + 2.0 * P * (static_cast<double>(i) + 0.5) / 16.0;
            ComplexBuf kept;
            toneOutPower(c, pr, false, c.fc + f, 1.0, false, &kept);
            if (kept.size() < nfft) continue;
            // Component at the image frequency, wrapped to the OFDM rate.
            const double fo = static_cast<double>(c.fo);
            double u_img = -2.0 * c.fc - f;
            u_img = std::fmod(u_img, static_cast<double>(c.fd));
            // after decimation the device-rate frequency folds at fo
            double ub = std::fmod(u_img, fo);
            if (ub > 0.5 * fo) ub -= fo;
            if (ub < -0.5 * fo) ub += fo;
            (void)M;
            cd s(0.0, 0.0);
            for (size_t k = 0; k < nfft; ++k) {
                const double w = 0.5 - 0.5 * std::cos(2.0 * kPi * (static_cast<double>(k) + 0.5) / nfft);
                const double ph = -2.0 * kPi * ub * static_cast<double>(k) / fo;
                s += w * cd(kept[k].real(), kept[k].imag()) * cd(std::cos(ph), std::sin(ph));
            }
            s /= (0.5 * static_cast<double>(nfft));
            acc += std::norm(s);
            ++cnt;
        }
        if (cnt > 0) {
            const double g = db10(acc / cnt);
            std::printf("  %-22s image: measured %.1f dB, plan rx_image_rejection %.1f dB\n",
                        c.name.c_str(), g, pr.rx_image_rejection_db);
            check(g <= pr.rx_image_rejection_db + 1.0, c.name + num(": image rejection %.1f dB", g));
        }
    }
}

// Group delay from the phase slope of two tones, complex route.
void testDelay() {
    std::printf("=== 6: group delay ===\n");
    for (const Case& c : allCases()) {
        const ChannelFilterPlan p = planOf(c, true);
        if (!p.ok) { check(false, c.name + ": plan"); continue; }
        RxChannelizer probe(rxCfg(c, p, true));
        const double tau = probe.totalDelaySamples();
        const double fo = static_cast<double>(c.fo);
        const double fd = static_cast<double>(c.fd);
        const double df = fo / (4.0 * std::max(tau, 1.0));
        const double f1 = 0.1 * p.pass_edge_hz, f2 = f1 + df;
        double ph[2];
        for (int t = 0; t < 2; ++t) {
            const double f = t == 0 ? f1 : f2;
            ComplexBuf kept;
            toneOutPower(c, p, true, f, 1.0, false, &kept);
            // kept[0] is output index `settle`, found from the same rule as above
            const size_t settle = static_cast<size_t>(3.0 * tau) + 200;
            const double k = static_cast<double>(settle);
            // Expected input phase at the output sample's own time minus delay is
            // 2 pi f (k - tau) / fo, so the measured offset is -2 pi f tau / fo.
            const ComplexSample z = kept[0];
            double a = std::arg(z) - 2.0 * kPi * f * k / fo;
            a = std::fmod(a, 2.0 * kPi);
            ph[t] = a;
            (void)fd;
        }
        double d = ph[1] - ph[0];
        d = std::fmod(d + 3.0 * kPi, 2.0 * kPi) - kPi;
        const double tau_meas = -d * fo / (2.0 * kPi * df);
        const double tol = (p.rate.decimation == 0) ? 0.05 : 0.01;
        if (p.rate.exact_ratio_stage) {
            // The exact stage's delay is H input samples, exactly: the plan's group delay is the
            // filter's plus H x up / down OFDM samples (rx), and plus H OFDM samples (tx, whose
            // input is the OFDM rate).
            const double lo = 0.5 * static_cast<double>(std::min(p.rate.device_rate_hz, p.rate.ofdm_rate_hz));
            const ExactRatioResampler xr(p.rate.device_rate_hz, p.rate.ofdm_rate_hz, p.wide_pass_edge_hz, lo,
                                         channelizer::kExactStageAttenDb);
            const ExactRatioResampler xt(p.rate.ofdm_rate_hz, p.rate.device_rate_hz, p.wide_pass_edge_hz, lo,
                                         channelizer::kExactStageAttenDb);
            const double rx_fir = 0.5 * static_cast<double>(p.rx_narrow.taps.size() - 1) / (fd / fo);
            const double tx_fir = 0.5 * static_cast<double>(p.tx.taps.size() - 1) / (fd / fo);
            const double rx_stage = xr.delayInputSamples() * static_cast<double>(p.rate.up) / static_cast<double>(p.rate.down);
            std::printf("  %-22s exact stage delay: rx %.4f OFDM samples (%.0f device samples), tx %.0f OFDM samples\n",
                        c.name.c_str(), rx_stage, xr.delayInputSamples(), xt.delayInputSamples());
            check(std::fabs(p.rx_group_delay - (rx_fir + rx_stage)) < 1e-9, c.name + ": rx group delay = filter + exact stage H");
            check(std::fabs(p.tx_group_delay - (tx_fir + xt.delayInputSamples())) < 1e-9, c.name + ": tx group delay = filter + exact stage H");
        }
        std::printf("  %-22s expected %.4f measured %.4f OFDM samples\n", c.name.c_str(), tau, tau_meas);
        check(std::fabs(tau_meas - tau) <= tol, c.name + num(": group delay off by %.4f", tau_meas - tau));
    }
}

void testBlock() {
    std::printf("=== 7: block independence and output count ===\n");
    const size_t cuts[] = {1, 7, 480, 4096};
    for (const Case& c : {caseA(), caseB(), caseC(), caseD()}) {
        const ChannelFilterPlan prx = planOf(c, false);
        if (!prx.ok) { check(false, c.name + ": plan"); continue; }
        const double secs = (c.fd >= 100000) ? 4.0 : 10.0;
        const size_t n = static_cast<size_t>(secs * c.fd);
        std::mt19937 rng(5);
        std::normal_distribution<float> nd(0.f, 0.1f);
        std::vector<float> x(n);
        for (auto& v : x) v = nd(rng);
        RxChannelizerConfig rc = rxCfg(c, prx, false);
        rc.squelch.enabled = true;
        rc.squelch.open_dbfs = -30.f; rc.squelch.close_dbfs = -40.f;
        ComplexBuf ref;
        for (size_t ci = 0; ci < 4; ++ci) {
            RxChannelizer rx(rc);
            ComplexBuf all, out;
            for (size_t i = 0; i < n; i += cuts[ci]) {
                rx.process(x.data() + i, std::min(cuts[ci], n - i), out);
                all.insert(all.end(), out.begin(), out.end());
            }
            if (ci == 0) ref = all;
            else check(all.size() == ref.size() &&
                       std::memcmp(all.data(), ref.data(), all.size() * sizeof(ComplexSample)) == 0,
                       c.name + num(" rx: cut %.0f differs from cut 1", static_cast<double>(cuts[ci])));
            if (ci == 3) {
                const double expect = secs * c.fo;
                check(std::fabs(static_cast<double>(all.size()) - expect) <= 1.0,
                      c.name + num(" rx: output count %.0f", static_cast<double>(all.size())) + num(" vs %.1f", expect));
            }
        }
        // Transmit.
        const ChannelFilterPlan ptx = prx;
        TxChannelizerConfig tc;
        tc.filters = ptx; tc.center_hz = c.fc; tc.ramp_s = 0.0;
        const size_t nb = static_cast<size_t>(2.0 * c.fo);
        ComplexBuf bb(nb);
        for (auto& v : bb) v = ComplexSample(nd(rng), nd(rng));
        std::vector<float> tref;
        for (size_t ci = 0; ci < 4; ++ci) {
            TxChannelizer tx(tc);
            std::vector<float> all;
            for (size_t i = 0; i < nb; i += cuts[ci]) tx.process(bb.data() + i, std::min(cuts[ci], nb - i), all);
            if (ci == 0) tref = all;
            else check(all.size() == tref.size() &&
                       std::memcmp(all.data(), tref.data(), all.size() * sizeof(float)) == 0,
                       c.name + num(" tx: cut %.0f differs from cut 1", static_cast<double>(cuts[ci])));
            if (ci == 3) {
                const double expect = std::floor(static_cast<double>(nb) * c.fd / c.fo);
                check(std::fabs(static_cast<double>(all.size()) - expect) <= 1.0,
                      c.name + num(" tx: output count %.0f", static_cast<double>(all.size())) + num(" vs %.0f", expect));
            }
        }
    }
}

// Complex pass-through channelizer (no filter) for the squelch and AGC tests.
Case passCase(uint32_t rate) {
    Case c;
    c.name = "pass";
    c.fd = rate; c.fo = rate; c.fc = 0.0;
    c.ofdm.fft_size = 256; c.ofdm.sample_rate = rate; c.ofdm.target_bw_hz = 9600.f;
    c.complex_route = true;
    return c;
}

ChannelFilterPlan passPlan(const Case& c) {
    ChannelFilterRequest q;
    q.device_rate_hz = c.fd; q.ofdm_rate_hz = c.fo; q.complex_input = true;
    q.pass_edge_hz = 4800.0; q.cp_samples = 32;
    q.forced_rx_taps = 1; q.forced_tx_taps = 1;   // no filter: the squelch and AGC alone
    const ChannelFilterPlan p = planChannelFilters(q);
    if (!p.ok || !p.rx_narrow.taps.empty()) { std::printf("pass plan unexpected: %s\n", p.refusal.c_str()); std::exit(2); }
    return p;
}

void testSquelch() {
    std::printf("=== 11: squelch delay line ===\n");
    const Case c = passCase(48000);
    RxChannelizerConfig rc;
    rc.filters = passPlan(c);
    rc.complex_input = true;
    rc.symbol_samples = 288;
    rc.squelch.enabled = true;
    rc.squelch.open_dbfs = -50.f; rc.squelch.close_dbfs = -55.f;
    RxChannelizer rx(rc);
    const double fo = 48000.0;
    const size_t D = static_cast<size_t>(std::ceil((rc.squelch.attack_s + 5.0 * rc.squelch.time_constant_s) * fo));
    check(rx.squelchDelaySamples() == D, num("squelch delay %.0f", static_cast<double>(rx.squelchDelaySamples())) +
                                         num(" vs %.0f", static_cast<double>(D)));
    check(std::fabs(rx.totalDelaySamples() - static_cast<double>(D)) < 1e-9, "total delay = squelch delay for a pass-through");
    std::mt19937 rng(3);
    std::normal_distribution<float> nd(0.f, 1.f);
    const size_t quiet = 48000, burst = 6000;
    ComplexBuf x(quiet + burst + 2000, ComplexSample(0.f, 0.f));
    const double noise_amp = std::pow(10.0, -70.0 / 20.0);       // -70 dBFS, well below close
    for (size_t k = 0; k < x.size(); ++k)
        x[k] = ComplexSample(static_cast<float>(noise_amp * nd(rng) * 0.7071), static_cast<float>(noise_amp * nd(rng) * 0.7071));
    const double A = 0.01;                                       // -40 dBFS (complex amplitude)
    for (size_t k = 0; k < burst; ++k) {
        const double ph = 2.0 * kPi * 1000.0 * static_cast<double>(k) / fo;
        x[quiet + k] += ComplexSample(static_cast<float>(A * std::cos(ph)), static_cast<float>(A * std::sin(ph)));
    }
    ComplexBuf all, out;
    for (size_t i = 0; i < x.size(); i += 480) {
        rx.process(x.data() + i, std::min<size_t>(480, x.size() - i), out);
        all.insert(all.end(), out.begin(), out.end());
    }
    bool silent = true;
    for (size_t k = 0; k < quiet; ++k) if (all[k] != ComplexSample(0.f, 0.f)) { silent = false; break; }
    check(silent, "output is exactly 0 while the squelch is closed");
    const size_t first = quiet + D;
    const float gdb = rx.agcGainDbAt(first);
    check(std::isfinite(gdb), "gain at the burst's first output sample is available");
    const float g = std::pow(10.f, gdb / 20.f);
    double worst = 0.0;
    size_t zeroed = 0;
    for (size_t k = 0; k < 4000; ++k) {
        const ComplexSample want = x[quiet + k] * g;
        const ComplexSample got = all[first + k];
        if (got == ComplexSample(0.f, 0.f)) ++zeroed;
        worst = std::max(worst, static_cast<double>(std::abs(got - want)));
    }
    check(zeroed == 0, "no burst sample is zeroed");
    // Full scale is the sample value 1.0; the AGC target is 0.354.
    check(worst < 1e-4, num("output equals the input at the seeded gain, worst error %.2e", worst));
    // The sample before the burst is still the idle floor, not zero-forced.
    std::printf("  seeded gain %.2f dB\n", static_cast<double>(gdb));
}

void testAgc() {
    std::printf("=== 12/13: AGC seed, hold, and tracking ===\n");
    const Case c = passCase(48000);
    const double fo = 48000.0;
    // 12: seed and hold.
    {
        RxChannelizerConfig rc;
        rc.filters = passPlan(c);
        rc.complex_input = true;
        rc.symbol_samples = 288;
        rc.squelch.enabled = true;
        rc.agc.burst_hold_s = 0.2;
        RxChannelizer rx(rc);
        const double A = 0.01;
        auto tone = [&](size_t n, size_t start, double amp) {
            ComplexBuf v(n);
            for (size_t k = 0; k < n; ++k) {
                const double ph = 2.0 * kPi * 1000.0 * static_cast<double>(start + k) / fo;
                v[k] = ComplexSample(static_cast<float>(amp * std::cos(ph)), static_cast<float>(amp * std::sin(ph)));
            }
            return v;
        };
        ComplexBuf out;
        ComplexBuf idle(24000, ComplexSample(0.f, 0.f));
        rx.process(idle.data(), idle.size(), out);
        check(rx.agcState() == AgcState::SquelchHold, "state SquelchHold before the burst");
        size_t t = 0;
        std::vector<float> gains;
        bool saw_burst_hold = false;
        for (int i = 0; i < 20; ++i) {                                // 20 x 480 samples
            const ComplexBuf v = tone(480, t, A); t += 480;
            rx.process(v.data(), v.size(), out);
            if (rx.agcState() == AgcState::BurstHold) { saw_burst_hold = true; gains.push_back(rx.agcGainDb()); }
        }
        check(saw_burst_hold, "state BurstHold after the seed");
        const double target_db = 20.0 * std::log10(0.35355339);
        const double want = target_db + 40.0;
        check(!gains.empty() && std::fabs(static_cast<double>(gains.back()) - want) <= 0.5,
              num("seed gain %.2f dB vs target-implied %.2f dB", gains.empty() ? 0.0 : static_cast<double>(gains.back()), want));
        bool constant = true;
        for (size_t i = 1; i < gains.size(); ++i) if (gains[i] != gains[0]) constant = false;
        check(constant, "gain is bitwise constant during the hold");
        rx.lockAgc(true);
        check(rx.agcState() == AgcState::Locked, "state Locked");
        const float locked_gain = rx.agcGainDb();
        for (int i = 0; i < 40; ++i) {                                // level steps up by 6 dB, locked
            const ComplexBuf v = tone(480, t, 2.0 * A); t += 480;
            rx.process(v.data(), v.size(), out);
        }
        check(rx.agcGainDb() == locked_gain, "a locked gain does not move");
        rx.lockAgc(false);
        check(rx.agcState() == AgcState::Tracking, "state Tracking after unlocking");
        float prev = rx.agcGainDb();
        float worst_step = 0.f;
        for (int i = 0; i < 60; ++i) {
            const ComplexBuf v = tone(288, t, 2.0 * A); t += 288;
            rx.process(v.data(), v.size(), out);
            worst_step = std::max(worst_step, std::fabs(rx.agcGainDb() - prev));
            prev = rx.agcGainDb();
        }
        check(worst_step <= 0.5f + 1e-4f, num("tracking steps are at most max_step_db (worst %.3f)", static_cast<double>(worst_step)));
        check(rx.agcGainDb() < locked_gain - 0.5f, "tracking resumes and lowers the gain after the level rose");

        // No lock: tracks again after burst_hold_s.
        RxChannelizer ry(rc);
        ry.process(idle.data(), idle.size(), out);
        t = 0;
        AgcState last = AgcState::SquelchHold;
        bool order_ok = true;
        bool saw_hold = false, saw_track = false;
        for (int i = 0; i < 60; ++i) {
            const ComplexBuf v = tone(480, t, A); t += 480;
            ry.process(v.data(), v.size(), out);
            const AgcState s = ry.agcState();
            if (s == AgcState::BurstHold) saw_hold = true;
            if (s == AgcState::Tracking) saw_track = true;
            if (s == AgcState::BurstHold && last == AgcState::Tracking) order_ok = false;
            last = s;
        }
        check(saw_hold && saw_track && order_ok, "without a lock the state goes BurstHold then Tracking");
    }
    // 13: no squelch, same trajectory as AGC in iq_converter.hpp.
    {
        RxChannelizerConfig rc;
        rc.filters = passPlan(c);
        rc.complex_input = true;
        rc.symbol_samples = 288;
        RxChannelizer rx(rc);
        AGCConfig ac;
        ac.target_rms = 0.35355339f;
        ac.attack_ms = rc.agc.attack_s * 1000.f;
        ac.release_ms = rc.agc.release_s * 1000.f;
        ac.block_size = 288;
        AGC ref(48000, ac);
        std::mt19937 rng(11);
        std::normal_distribution<float> nd(0.f, 1.f);
        const double levels[] = {0.0, 0.05, 0.05, 0.2, 0.2, 0.01, 0.01, 0.4, 0.001};
        double worst = 0.0, worst_out = 0.0;
        for (double lv : levels) {
            for (int rep = 0; rep < 12; ++rep) {
                ComplexBuf v(300);
                for (auto& s : v) s = ComplexSample(static_cast<float>(lv * nd(rng)), static_cast<float>(lv * nd(rng)));
                ComplexBuf mine;
                rx.process(v.data(), v.size(), mine);
                ComplexBuf theirs = v;
                ref.process(theirs);
                worst = std::max(worst, static_cast<double>(std::fabs(rx.agcGainDb() - ref.gainDB())));
                for (size_t k = 0; k < v.size(); ++k)
                    worst_out = std::max(worst_out, static_cast<double>(std::abs(mine[k] - theirs[k])));
            }
        }
        check(worst <= 0.01, num("gain trajectory matches AGC (worst %.4f dB)", worst));
        check(worst_out < 1e-4, num("output matches AGC (worst %.2e)", worst_out));
    }
}

void testWide() {
    std::printf("=== 14: setWide ===\n");
    const Case c = caseB();
    const double R = 400.0;
    // A longer cyclic prefix gives the filters room; the case keeps its numerology.
    Case cw = c;
    // A neighbor 1.5 R beyond the passband edge gives the narrow filter a
    // transition steep enough to cut a tone at P + 0.9R; the long cyclic prefix
    // gives the filters the room that needs.
    ChannelFilterRequest wq = requestOf(cw, true, R);
    wq.cp_samples = 256;
    wq.foreign_edge_hz = wq.pass_edge_hz + 1.5 * R;
    wq.foreign_source = StopEdgeSource::Neighbor;
    const ChannelFilterPlan p = planChannelFilters(wq);
    if (!p.ok) { check(false, "wide plan: " + p.refusal); return; }
    check(p.rx_wide.taps.size() == p.rx_narrow.taps.size(), "same length");
    // Impulse response peak index with each filter.
    auto peak = [&](bool wide, bool switch_mid) {
        RxChannelizerConfig rc = rxCfg(cw, p, true);
        rc.start_wide = true;
        RxChannelizer rx(rc);
        rx.setWide(wide);
        const size_t n = 4000 * 16;
        ComplexBuf x(n, ComplexSample(0.f, 0.f));
        x[100] = ComplexSample(1.f, 0.f);
        ComplexBuf out, all;
        for (size_t i = 0; i < n; i += 480) {
            if (switch_mid && i >= 480 * 20) rx.setWide(!wide);
            rx.process(x.data() + i, std::min<size_t>(480, n - i), out);
            all.insert(all.end(), out.begin(), out.end());
        }
        size_t best = 0; float bv = 0.f;
        for (size_t k = 0; k < all.size(); ++k) if (std::abs(all[k]) > bv) { bv = std::abs(all[k]); best = k; }
        return best;
    };
    check(peak(true, false) == peak(false, false), "impulse peak index is the same wide and narrow");
    const double edge_w = p.pass_edge_hz + 0.9 * R;
    const double gw_ = std::sqrt(toneOutPower(cw, p, true, edge_w, 1.0, true));
    const double gn = std::sqrt(toneOutPower(cw, p, true, edge_w, 1.0, false));
    std::printf("  tone at P + 0.9R: wide %.4f (%.3f dB), narrow %.4f (%.3f dB)\n", gw_, 20 * std::log10(gw_), gn, 20 * std::log10(gn));
    check(std::fabs(20 * std::log10(gw_)) <= 0.03, "tone at P + 0.9R passes the wide filter within 0.03 dB");
    check(gn < gw_ * 0.98, "the same tone is attenuated by the narrow filter");
    // Transient: switch at an input sample; outputs settle within ceil(rx_span).
    {
        RxChannelizerConfig rc = rxCfg(cw, p, true);
        RxChannelizer rx(rc);
        rx.setWide(true);
        const double fo = cw.fo, fd = cw.fd;
        const double f = p.pass_edge_hz * 0.5;
        const size_t n = 20000;
        ComplexBuf x(n), out, all, outn;
        for (size_t k = 0; k < n; ++k) {
            const double ph = std::fmod(2.0 * kPi * f * static_cast<double>(k) / fd, 2.0 * kPi);
            x[k] = ComplexSample(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
        }
        const size_t sw = 8000 * 16 / 16;     // input index of the switch
        rx.process(x.data(), sw, out); all.insert(all.end(), out.begin(), out.end());
        rx.setWide(false);
        rx.process(x.data() + sw, n - sw, out); all.insert(all.end(), out.begin(), out.end());
        RxChannelizer rn(rxCfg(cw, p, true));
        rn.process(x.data(), n, outn);
        const size_t first_clean = static_cast<size_t>(std::ceil(static_cast<double>(sw) * fo / fd + p.rx_span)) + 2;
        size_t last_diff = 0;
        for (size_t k = 0; k < std::min(all.size(), outn.size()); ++k)
            if (std::abs(all[k] - outn[k]) > 1e-3f) last_diff = k;
        check(last_diff < first_clean, num("transient ends at output %.0f", static_cast<double>(last_diff)) +
                                       num(" (limit %.0f)", static_cast<double>(first_clean)));
        (void)fo;
    }
    // A plan without a range ignores setWide.
    {
        const ChannelFilterPlan p0 = planOf(cw, true, 0.0);
        RxChannelizer r0(rxCfg(cw, p0, true));
        r0.setWide(true);
        check(!r0.isWide(), "a plan without an acquisition range ignores setWide");
    }
}

// The wide filter's neighbor floor: at the first foreign edge the plan accepts, the
// wide filter removes at least kMinWideForeignRejectionDb as well. Before the floor
// existed the same four requests were accepted at 4328, 4325, 2362 and 2362 Hz with
// the wide filter removing 23.8, 12.9, 18.6 and 18.1 dB.
void testWideFloor() {
    std::printf("=== 14b: the wide filter's neighbor floor ===\n");
    struct W { uint32_t fd, fo; double P, R, fc; size_t cp; bool cplx; const char* name; double old_edge, old_wide; };
    const W ws[] = {
        {48000, 12000, 2600.0, 312.5, 5500.0, 64, false, "48k/12k real P2600 R312.5 cp64", 4328.0, -23.8},
        {48000, 12000, 2600.0, 1000.0, 5500.0, 64, false, "48k/12k real P2600 R1000 cp64", 4325.0, -12.9},
        {48000, 8000, 1250.0, 312.5, 0.0, 64, true, "48k/8k iq P1250 R312.5 cp64", 2362.0, -18.6},
        {8000, 8000, 1250.0, 312.5, 0.0, 64, true, "8k/8k iq P1250 R312.5 cp64 (SSB)", 2362.0, -18.1},
    };
    for (const W& w : ws) {
        bool saw_wide_refusal = false;
        double first = 0.0;
        ChannelFilterPlan fp;
        for (double edge = w.P + w.R + 5.0; edge < 0.5 * w.fd; edge += 5.0) {
            ChannelFilterRequest q;
            q.device_rate_hz = w.fd; q.ofdm_rate_hz = w.fo; q.center_hz = w.cplx ? 0.0 : w.fc;
            q.complex_input = w.cplx; q.pass_edge_hz = w.P; q.acquisition_range_hz = w.R;
            q.cp_samples = w.cp; q.foreign_edge_hz = edge; q.foreign_source = StopEdgeSource::Neighbor;
            const ChannelFilterPlan p = planChannelFilters(q);
            if (!p.ok) {
                if (p.refusal.find("The wide receive filter that keeps the neighbor carrier ") == 0) saw_wide_refusal = true;
                continue;
            }
            first = edge; fp = p;
            break;
        }
        std::printf("  %-36s first accepted edge %.0f Hz (was %.0f): narrow %.1f dB, wide %.1f dB (was %.1f), taps %zu, wide refusals on the way %d\n",
                    w.name, first, w.old_edge, fp.rx_foreign_rejection_db, fp.rx_wide_foreign_rejection_db, w.old_wide,
                    fp.rx_narrow.taps.size(), saw_wide_refusal ? 1 : 0);
        check(first > 0.0, std::string(w.name) + ": some edge is accepted");
        check(fp.rx_wide_foreign_rejection_db <= -static_cast<double>(channelizer::kMinWideForeignRejectionDb),
              std::string(w.name) + num(": wide filter removes %.1f dB at the first accepted edge", -fp.rx_wide_foreign_rejection_db));
        check(fp.rx_foreign_rejection_db <= -static_cast<double>(channelizer::kMinForeignRejectionDb),
              std::string(w.name) + ": narrow filter still removes 30 dB");
        // The figure is the filter's own: measured here on the final taps.
        const double S = first;
        const double m = static_cast<double>(iqFilterMeanGainDb(fp.rx_wide, static_cast<float>(S), static_cast<float>(S + 2.0 * w.P)));
        check(std::fabs(std::min(0.0, m) - fp.rx_wide_foreign_rejection_db) < 0.05, std::string(w.name) + ": the reported wide rejection is the measured one");
        // A request with the old edge is not accepted when the old wide figure was under the floor.
        if (w.old_wide > -static_cast<double>(channelizer::kMinWideForeignRejectionDb)) {
            ChannelFilterRequest q;
            q.device_rate_hz = w.fd; q.ofdm_rate_hz = w.fo; q.center_hz = w.cplx ? 0.0 : w.fc;
            q.complex_input = w.cplx; q.pass_edge_hz = w.P; q.acquisition_range_hz = w.R;
            q.cp_samples = w.cp; q.foreign_edge_hz = w.old_edge; q.foreign_source = StopEdgeSource::Neighbor;
            const ChannelFilterPlan p = planChannelFilters(q);
            check(!p.ok || p.rx_wide_foreign_rejection_db <= -static_cast<double>(channelizer::kMinWideForeignRejectionDb),
                  std::string(w.name) + ": the old edge is refused or now gets a filter that meets the wide floor");
        }
    }
    // A wide-filter refusal names the filter and the way out; one range-0 request is unchanged.
    {
        ChannelFilterRequest q;
        q.device_rate_hz = 48000; q.ofdm_rate_hz = 12000; q.center_hz = 5500.0;
        q.pass_edge_hz = 2600.0; q.acquisition_range_hz = 1000.0; q.cp_samples = 64;
        q.foreign_source = StopEdgeSource::Neighbor;
        std::string wide_sentence;
        for (double edge = 3700.0; edge < 5000.0 && wide_sentence.empty(); edge += 5.0) {
            q.foreign_edge_hz = edge;
            const ChannelFilterPlan p = planChannelFilters(q);
            if (!p.ok && p.refusal.find("The wide receive filter that keeps the neighbor carrier ") == 0) wide_sentence = p.refusal;
        }
        std::printf("  wide refusal: %s\n", wide_sentence.c_str());
        check(!wide_sentence.empty() &&
              wide_sentence.find("(passband to 3600 Hz)") != std::string::npos &&
              wide_sentence.find("at least 20 dB is needed); lengthen the cyclic prefix, reduce the acquisition range, "
                                 "or move the band away from it.") != std::string::npos,
              "the wide-filter refusal names the filter, the passband, the floor, and three ways out");
        q.acquisition_range_hz = 0.0;
        q.foreign_edge_hz = 4325.0;
        const ChannelFilterPlan p0 = planChannelFilters(q);
        check(p0.ok && p0.rx_wide_foreign_rejection_db == p0.rx_foreign_rejection_db, "a range of 0 plans as before (wide is the narrow filter)");
    }
}

void testRetune() {
    std::printf("=== 15: retune ===\n");
    for (const Case& c : {caseA(), caseB(), caseC()}) {
        const ChannelFilterPlan p = planOf(c, true);
        if (!p.ok) { check(false, c.name + ": plan"); continue; }
        RxChannelizerConfig rc = rxCfg(c, p, true);
        RxChannelizer rx(rc);
        const double fd = c.fd, fo = c.fo;
        const double f_tone = 0.4 * p.pass_edge_hz;      // input offset from the tuned center
        const double c2 = 0.3 * p.pass_edge_hz;          // retune target
        const size_t n = static_cast<size_t>(fd * 0.4);
        std::vector<ComplexSample> x(n);
        for (size_t k = 0; k < n; ++k) {
            const double ph = std::fmod(2.0 * kPi * f_tone * static_cast<double>(k) / fd, 2.0 * kPi);
            x[k] = ComplexSample(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
        }
        ComplexBuf out, all;
        const size_t sw = n / 2;
        rx.process(x.data(), sw, out); all.insert(all.end(), out.begin(), out.end());
        const uint64_t first = rx.retune(c2);
        rx.process(x.data() + sw, n - sw, out); all.insert(all.end(), out.begin(), out.end());
        check(rx.centerHz() == c2, c.name + ": centerHz");
        // The mixer phase is continuous: measured on a filter-free chain.
        // Slope from `first` on: the tone sits at f_tone - c2.
        const double want = (f_tone - c2) / fo;                 // cycles per output sample
        size_t cnt = 0;
        double worst = 0.0;
        // Residual phase (cycles) against the wanted slope, accumulated, then a
        // least-squares line through it: the slope of that line is the slope error.
        std::vector<double> resid;
        double acc = 0.0;
        for (size_t k = static_cast<size_t>(first) + 1; k + 1 < all.size() && cnt < 1500; ++k, ++cnt) {
            double d = std::arg(all[k + 1] * std::conj(all[k])) / (2.0 * kPi);
            d -= want;
            d -= std::round(d);
            worst = std::max(worst, std::fabs(d));
            acc += d;
            resid.push_back(acc);
        }
        double sk = 0.0, sy = 0.0, skk = 0.0, sky = 0.0;
        const double nn = static_cast<double>(resid.size());
        for (size_t i = 0; i < resid.size(); ++i) {
            const double kk = static_cast<double>(i);
            sk += kk; sy += resid[i]; skk += kk * kk; sky += kk * resid[i];
        }
        const double fit = nn > 2 ? (nn * sky - sk * sy) / (nn * skk - sk * sk) : 1.0;
        // A rational stage's imaging (-62 dB) phase-modulates the tone by up to
        // about 1e-3 rad, so only the fitted slope is gated for it; a whole-
        // multiple chain has no such modulation and is gated per sample too.
        const bool per_sample_ok = (p.rate.decimation == 0) || worst < 1e-6;
        check(cnt > 500 && std::fabs(fit) < 1e-6 && per_sample_ok,
              c.name + num(": slope error after the returned index %.2e cycles/sample fitted", fit) +
              num(", %.2e worst per sample", worst) + num(" (index %.0f)", static_cast<double>(first)));
    }
    // Phase continuity of the mixer itself: no filter.
    {
        const Case c = passCase(48000);
        RxChannelizerConfig rc;
        rc.filters = passPlan(c);
        rc.complex_input = true;
        rc.center_hz = 0.0;
        RxChannelizer rx(rc);
        const size_t n = 4000;
        ComplexBuf x(n, ComplexSample(1.f, 0.f)), out, all;     // DC input: output is the NCO conjugate
        rx.process(x.data(), 2000, out); all.insert(all.end(), out.begin(), out.end());
        rx.retune(3000.0);
        rx.process(x.data() + 2000, 2000, out); all.insert(all.end(), out.begin(), out.end());
        double worst = 0.0;
        for (size_t k = 1; k + 1 < all.size(); ++k) {
            const double step = std::arg(all[k + 1] * std::conj(all[k]));
            const double expect = (k + 1 < 2000 + 1 && k < 1999) ? 0.0 : -2.0 * kPi * 3000.0 / 48000.0;
            if (k == 1999) continue;
            worst = std::max(worst, std::fabs(step - expect));
        }
        check(worst < 1e-4, num("mixer phase step at the retune %.2e rad", worst));
    }
}

void testTx() {
    std::printf("=== 16: transmit lead-in and lead-out ===\n");
    for (const Case& c : {caseA(), caseE()}) {
        const ChannelFilterPlan p = planOf(c, false);
        if (!p.ok) { check(false, c.name + ": plan"); continue; }
        TxChannelizerConfig tc;
        tc.filters = p; tc.center_hz = c.fc;
        tc.short_period_samples = c.ofdm.fft_size / 4;
        tc.fft_size = c.ofdm.fft_size;
        TxChannelizer tx(tc);
        const size_t per = tc.short_period_samples;
        const size_t want_in = static_cast<size_t>(std::max(1.0, std::ceil(channelizer::kDefaultRampSeconds * c.fo / per))) * per;
        check(tx.leadInSamples() == want_in, c.name + num(": lead-in %.0f", static_cast<double>(tx.leadInSamples())) +
                                              num(" vs %.0f", static_cast<double>(want_in)));
        check(tx.leadOutSamples() == static_cast<size_t>(std::llround(channelizer::kDefaultRampSeconds * c.fo)),
              c.name + ": lead-out length");
        const ComplexBuf frames = plainBurst(c.ofdm, 2, 9);
        std::vector<float> burst, hard;
        tx.keyUp();
        check(tx.inBurst(), "inBurst after keyUp");
        tx.process(frames.data(), frames.size(), burst);
        const size_t down = tx.keyDown(burst);
        check(down > 0 && !tx.inBurst(), "keyDown appends the end of the burst");
        check(tx.leadInMismatches() == 0, c.name + ": lead-in mismatches");
        TxChannelizerConfig hc = tc;
        hc.ramp_s = 0.0;
        TxChannelizer th(hc);
        th.process(frames.data(), frames.size(), hard);
        const double r = static_cast<double>(c.fd) / c.fo;
        const size_t lead_dev = static_cast<size_t>(std::llround(static_cast<double>(want_in) * r));
        // After the lead-in and the filter span, the preamble matches the unramped reference.
        const size_t skip = static_cast<size_t>(std::ceil(p.tx_span * r)) + 8;
        double worst = 0.0;
        for (size_t k = skip; k < 3000 && lead_dev + k < burst.size() && k < hard.size(); ++k)
            worst = std::max(worst, static_cast<double>(std::fabs(burst[lead_dev + k] - hard[k])));
        check(worst < 1e-6, c.name + num(": preamble differs from the unramped reference by %.2e", worst));
        // Out-of-band energy over the key-up and key-down transients, ramped against hard.
        // The filter's own sidelobes put a floor of out-of-band energy under any
        // signal. The transient is what a key adds above that floor: the same kind
        // of content, keyed for a long time, measured through the same window and
        // scaled by how much of the window the burst fills.
        const size_t W = 512;
        auto oob = [&](const std::vector<float>& s, std::ptrdiff_t start) {
            std::vector<cd> a(W);
            for (size_t k = 0; k < W; ++k) {
                const double w = 0.5 - 0.5 * std::cos(2.0 * kPi * (static_cast<double>(k) + 0.5) / W);
                const std::ptrdiff_t at = start + static_cast<std::ptrdiff_t>(k);
                a[k] = cd(at >= 0 && static_cast<size_t>(at) < s.size() ? w * static_cast<double>(s[static_cast<size_t>(at)]) : 0.0, 0.0);
            }
            fft(a);
            const double fd = c.fd;
            const double P2 = 2.0 * p.pass_edge_hz;
            double e = 0.0;
            for (size_t b = 1; b < W / 2; ++b) {
                const double f = static_cast<double>(b) * fd / W;
                if (f < c.fc - P2 || f > c.fc + P2) e += std::norm(a[b]);
            }
            return e;
        };
        // The windows hold the step in their flat part: a quarter of zeros before
        // the first sample (key-up), and half of zeros after the last (key-down).
        const std::ptrdiff_t qW = static_cast<std::ptrdiff_t>(W / 4), hW = static_cast<std::ptrdiff_t>(W / 2);
        std::vector<float> hard_end;
        {
            TxChannelizer th2(hc);
            th2.keyUp();
            th2.process(frames.data(), frames.size(), hard_end);
            th2.keyDown(hard_end);
        }
        const double up_r = oob(burst, -qW), up_h = oob(hard, -qW);
        const double dn_r = oob(burst, static_cast<std::ptrdiff_t>(burst.size()) - hW);
        const double dn_h = oob(hard_end, static_cast<std::ptrdiff_t>(hard_end.size()) - hW);
        auto steadyOob = [&](const ComplexSample* period, size_t len) {
            ComplexBuf in;
            for (int rep = 0; rep < 40; ++rep) in.insert(in.end(), period, period + len);
            TxChannelizer ts(hc);
            std::vector<float> o;
            ts.process(in.data(), in.size(), o);
            return oob(o, static_cast<std::ptrdiff_t>(o.size() / 2) - static_cast<std::ptrdiff_t>(W / 2));
        };
        double w2_all = 0.0, w2_up = 0.0, w2_dn = 0.0;
        for (size_t k = 0; k < W; ++k) {
            const double w = 0.5 - 0.5 * std::cos(2.0 * kPi * (static_cast<double>(k) + 0.5) / W);
            w2_all += w * w;
            if (k >= W / 4) w2_up += w * w;
            if (k < W / 2) w2_dn += w * w;
        }
        const double floor_up = steadyOob(frames.data(), per) * w2_up / w2_all;
        const double floor_dn = steadyOob(frames.data() + frames.size() - c.ofdm.fft_size, c.ofdm.fft_size) * w2_dn / w2_all;
        std::printf("  %-22s key-up out-of-band: ramp %.1f dB, hard %.1f dB, floor %.1f dB; "
                    "key-down: ramp %.1f dB, hard %.1f dB, floor %.1f dB\n",
                    c.name.c_str(), db10(up_r), db10(up_h), db10(floor_up), db10(dn_r), db10(dn_h), db10(floor_dn));
        if (!(up_h > 0.0)) {
            std::printf("  %-22s no spectrum outside [fc - 2P, fc + 2P]: the out-of-band gate is vacuous here\n", c.name.c_str());
        } else {
            const double ex_up_r = std::max(up_r - floor_up, 0.0), ex_up_h = up_h - floor_up;
            const double ex_dn_r = std::max(dn_r - floor_dn, 0.0), ex_dn_h = dn_h - floor_dn;
            check(ex_up_h > 0.0 && ex_up_r <= 0.01 * ex_up_h, c.name + ": key-up transient above the floor is at least 20 dB below a hard key's");
            check(ex_dn_h > 0.0 && ex_dn_r <= 0.01 * ex_dn_h, c.name + ": key-down transient above the floor is at least 20 dB below a hard key's");
        }
    }
}

void testRefuse() {
    std::printf("=== 17: refusals ===\n");
    const Case c = caseA();
    ChannelFilterPlan bad;                      // ok = false
    bad.refusal = "no plan";
    RxChannelizerConfig rc;
    rc.filters = bad;
    check(throwsWith<std::invalid_argument>([&] { RxChannelizer r(rc); }, "no plan"), "rx constructor on a refused plan");
    TxChannelizerConfig tc;
    tc.filters = bad;
    check(throwsWith<std::invalid_argument>([&] { TxChannelizer t(tc); }, "no plan"), "tx constructor on a refused plan");
    {
        // The rational stage is checked on the passband plus the acquisition range; the
        // sentence used to print the passband alone (14800 Hz here, which is inside the
        // limit of 0.48 x 32000 = 15360 Hz), so a user could not see why it was refused;
        // the check used 15400 Hz. Device 48 kHz, OFDM 32 kHz (2/3), I/Q.
        ChannelFilterRequest q;
        q.device_rate_hz = 48000;
        q.ofdm_rate_hz = 32000;
        q.complex_input = true;
        q.pass_edge_hz = 14800.0;
        q.acquisition_range_hz = 600.0;
        q.cp_samples = 64;
        const ChannelFilterPlan rp = planChannelFilters(q);
        std::printf("  rational stage refusal: %s\n", rp.refusal.c_str());
        check(!rp.ok && rp.refusal.compare(0, 52, "The occupied band reaches 15400 Hz from the carrier ") == 0 &&
                  rp.refusal.find("(14800 Hz and the acquisition range of 600 Hz)") != std::string::npos,
              "rational-stage refusal prints the passband plus the range, and says so");
        q.acquisition_range_hz = 0.0;
        q.pass_edge_hz = 15500.0;
        const ChannelFilterPlan rq = planChannelFilters(q);
        check(!rq.ok && rq.refusal.find("reaches 15500 Hz from the carrier center, too close") !=
                            std::string::npos &&
                  rq.refusal.find("acquisition range") == std::string::npos,
              "rational-stage refusal without a range prints the passband alone");
    }
    const ChannelFilterPlan p = planOf(c, false);
    RxChannelizerConfig r2 = rxCfg(c, p, false);
    r2.squelch.enabled = true;
    r2.squelch.open_dbfs = -55.f; r2.squelch.close_dbfs = -50.f;
    check(throwsWith<std::invalid_argument>([&] { RxChannelizer r(r2); },
          "The squelch opens at -55.0 dBFS and closes at -50.0 dBFS; the opening level must be above the closing level."),
          "squelch open below close");
    r2.squelch.open_dbfs = -50.f; r2.squelch.close_dbfs = -55.f; r2.squelch.attack_s = 0.0;
    bool threw = false;
    try { RxChannelizer r(r2); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "squelch attack of 0 s refused");
    r2.squelch.attack_s = 0.5; r2.squelch.time_constant_s = 0.5;
    threw = false;
    try { RxChannelizer r(r2); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "squelch delay longer than one second refused");
    TxChannelizerConfig t2;
    t2.filters = p;
    t2.ramp_s = 0.005;
    check(throwsWith<std::invalid_argument>([&] { TxChannelizer t(t2); },
          "The transmit channelizer needs the short training period and the FFT size when a ramp is set."),
          "tx ramp without a period");
    // Real and complex misuse.
    {
        RxChannelizer rx(rxCfg(c, p, false));
        ComplexBuf out;
        ComplexSample z(0.f, 0.f);
        bool lg = false;
        try { rx.process(&z, 1, out); } catch (const std::logic_error&) { lg = true; }
        check(lg, "rx: complex input on a real channelizer throws logic_error");
        const ChannelFilterPlan pc = planOf(c, true);
        RxChannelizer ry(rxCfg(c, pc, true));
        float f = 0.f;
        lg = false;
        try { ry.process(&f, 1, out); } catch (const std::logic_error&) { lg = true; }
        check(lg, "rx: real input on a complex channelizer throws logic_error");
        TxChannelizerConfig tr; tr.filters = p; tr.ramp_s = 0.0;
        TxChannelizer tx(tr);
        ComplexBuf cb;
        lg = false;
        try { tx.process(&z, 1, cb); } catch (const std::logic_error&) { lg = true; }
        check(lg, "tx: complex output on a real transmitter throws logic_error");
        TxChannelizerConfig tcx; tcx.filters = pc; tcx.complex_output = true; tcx.ramp_s = 0.0;
        TxChannelizer ty(tcx);
        std::vector<float> fb;
        lg = false;
        try { ty.process(&z, 1, fb); } catch (const std::logic_error&) { lg = true; }
        check(lg, "tx: real output on a complex transmitter throws logic_error");
    }
    // Plan refusals.
    {
        ChannelFilterRequest q = requestOf(c, false, 0.0);
        q.device_rate_hz = 1000; q.ofdm_rate_hz = 64001;
        const ChannelFilterPlan pp = planChannelFilters(q);
        check(!pp.ok && pp.refusal == planRateFactor(1000, 64001).refusal, "plan returns the rate refusal as is");
        const Case b = caseB();
        ChannelFilterRequest q2 = requestOf(b, false, 0.0);
        const double P = q2.pass_edge_hz;
        q2.foreign_edge_hz = P + 300.0;
        q2.foreign_source = StopEdgeSource::Neighbor;
        q2.acquisition_range_hz = 500.0;
        const ChannelFilterPlan p2 = planChannelFilters(q2);
        check(!p2.ok && p2.refusal.find("The acquisition range of 500 Hz reaches the neighbor carrier ") == 0,
              "acquisition range reaching a neighbor: " + p2.refusal);
    }
    // Conversions of the legacy configuration.
    {
        const ChannelSquelchConfig s = squelchFromLegacy(true, -50.f, -55.f, 0.05f, 256, 4800, 48000);
        check(std::fabs(s.attack_s - 256.0 / 48000.0) < 1e-12 && std::fabs(s.hold_s - 0.1) < 1e-12, "squelchFromLegacy times");
        const double a = 1.0 - std::exp(-1.0 / (s.time_constant_s * 48000.0));
        check(std::fabs(a - 0.05) < 1e-9, "squelchFromLegacy EMA constant round trip");
        check(throwsWith<std::invalid_argument>([&] { squelchFromLegacy(true, -50.f, -55.f, 0.f, 1, 1, 48000); },
              "The legacy squelch EMA constant must be between 0 and 1."), "legacy alpha 0 refused");
        AGCConfig ac;
        const ChannelAgcConfig g = agcFromLegacy(ac, 48000, 12000);
        check(std::fabs(g.target_rms - 0.25f * std::sqrt(2.f)) < 1e-6f, "agcFromLegacy target");
        ac.block_size = 288;
        check(agcFromLegacy(ac, 48000, 12000).block_samples == 72, "agcFromLegacy block samples");
    }
}

// ---------------------------------------------------------------------------
// Loopback through CarrierTx -> TxChannelizer -> RxChannelizer -> CarrierRx
// ---------------------------------------------------------------------------

// Mean EVM of the SoundcardModem pair on the same frames.
double evmThroughModem(const Case& c, const CarrierLinkConfig& cfg, const ComplexBuf& frames, size_t sent) {
    ModemConfig m;
    m.sample_rate = c.fd;
    m.center_freq = static_cast<float>(c.fc);
    m.loopback = true;
    if (c.fd != c.fo) { m.enable_resampler = true; m.ofdm_sample_rate = c.fo; }
    SoundcardModem modem(m, cfg.ofdm);
    ComplexBuf bb, part;
    const size_t chunk = 2000;
    for (size_t i = 0; i < frames.size(); i += chunk) {
        const ComplexBuf in(frames.begin() + static_cast<ptrdiff_t>(i),
                            frames.begin() + static_cast<ptrdiff_t>(std::min(frames.size(), i + chunk)));
        modem.transmit(in);
        part = modem.receive(1u << 20);
        bb.insert(bb.end(), part.begin(), part.end());
    }
    modem.endTransmission();
    ComplexBuf zeros(chunk, ComplexSample(0.f, 0.f));
    for (size_t i = 0; i < 5 * carrierPreambleSamples(cfg); i += chunk) {
        modem.transmit(zeros);
        part = modem.receive(1u << 20);
        bb.insert(bb.end(), part.begin(), part.end());
    }
    const LinkResult r = decode(cfg, bb, sent);
    return r.evmDb();
}

void testLoop() {
    std::printf("=== 8: loopback through the channelizers ===\n");
    const uint8_t modes[] = {modeQpsk12(), modeQam64_23()};
    const char* mnames[] = {"QPSK 1/2", "64-QAM 2/3"};
    std::vector<Case> cases = allCases();
    cases.push_back(caseF0());
    for (const Case& c : cases) {
        for (int mi = 0; mi < 2; ++mi) {
            const CarrierLinkConfig lc = linkCfg(c.ofdm, modes[mi]);
            ChannelFilterPlan p;
            const std::vector<float> dev = txDevice(c, lc, kDecodeFrames, 17, true, c.fc, &p);
            const LinkResult r = rxDecode(c, lc, dev, p, c.fc, kDecodeFrames);
            std::printf("  %-22s %-10s frames %llu codewords %llu ok %llu locks %llu lost %llu EVM %.1f dB\n",
                        c.name.c_str(), mnames[mi], static_cast<unsigned long long>(r.frames),
                        static_cast<unsigned long long>(r.codewords), static_cast<unsigned long long>(r.ok),
                        static_cast<unsigned long long>(r.acquisitions), static_cast<unsigned long long>(r.locks_lost),
                        r.evmDb());
            check(r.locked && r.frames == kDecodeFrames, c.name + ": locked and decoded every frame");
            check(r.clean(), c.name + " " + mnames[mi] + ": one lock, none lost, zero failed codewords");
            if (mi == 0) {
                const bool legacy = (c.fd == c.fo && c.name[0] != 'B') || c.name[0] == 'C' || c.name[0] == 'D';
                if (c.name[0] == 'A' || c.name[0] == 'E') {
                    const ComplexBuf frames = makeFrames(lc, kDecodeFrames, 17);
                    const double old = evmThroughModem(c, lc, frames, kDecodeFrames);
                    std::printf("  %-22s EVM through SoundcardModem %.1f dB, through the channelizers %.1f dB\n",
                                c.name.c_str(), old, r.evmDb());
                    check(r.evmDb() <= old + 0.5, c.name + ": EVM no worse than SoundcardModem + 0.5 dB");
                } else {
                    check(r.evmDb() <= -30.0, c.name + num(": EVM %.1f dB is at most -30 dB", r.evmDb()));
                }
                (void)legacy;
            }
            if (c.name[0] == 'F' && c.name[1] != '0') {
                // Measured -59.9 dB (QPSK 1/2) and -59.7 dB (64-QAM 2/3) with the gain held;
                // the same numerology at M = 6 without the exact stage is the reference row
                // above. 64-QAM 2/3 needs about -15 dB.
                const double gate = mi == 0 ? -39.0 : -36.0;
                check(r.evmDb() <= gate, c.name + " " + mnames[mi] + num(": EVM %.1f dB through the exact stage", r.evmDb()) + num(" is at most %.0f dB", gate));
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Neighbor gate
// ---------------------------------------------------------------------------

struct NeighborSetup {
    std::string name;
    uint32_t fd = 0, fo = 0;
    OFDMParams ofdm;
    double fcA = 0.0;
};

NeighborSetup nbA() {
    NeighborSetup s; s.name = "FFT 256 at 48 kHz, M=1";
    s.fd = 48000; s.fo = 48000;
    s.ofdm = symmetricOfdm(256, 48000, 14);          // 29 carriers, 5.4 kHz wide
    s.fcA = 6000.0;
    return s;
}
NeighborSetup nbB() {
    NeighborSetup s; s.name = "FFT 64 at 12 kHz, M=16 (device 192 kHz)";
    s.fd = 192000; s.fo = 12000;
    s.ofdm = symmetricOfdm(64, 12000, 14);
    s.fcA = 60000.0;
    return s;
}

// The receive request of carrier A with carrier B `gap_hz` above it (between the
// occupied band edges). `fits` is false when B would pass the device Nyquist frequency.
// false: the request does not state the carrier's subcarrier spacing, so the receive leftover
// counts at its full level (the rule before rxLeakageReliefDb), for the old-against-new tables.
bool g_state_spacing = true;
// true: the neighbor of neighborLeakDb and unlikeMinGap sits below the victim.
bool g_nb_below = false;
// Added to the seeds of decodeCost's signals and noise (several seeds separate scatter from a real term).
uint32_t g_seed = 0;
// Distance from the carrier's center to its band edge on the side that faces the other carrier.
double nearEdgeHz(const OFDMParams& o, bool toward_high) {
    const BandEdges e = occupiedBandEdgesHz(o);
    return toward_high ? e.high_hz : -e.low_hz;
}

ChannelFilterRequest neighborRequest(const NeighborSetup& s, double gap_hz, bool* fits) {
    Case ca;
    ca.fd = s.fd; ca.fo = s.fo; ca.ofdm = s.ofdm; ca.fc = s.fcA;
    const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
    const double half_band = occupiedBandEdgesHz(s.ofdm).high_hz;
    const double fcB = s.fcA + 2.0 * half_band + gap_hz;
    *fits = fcB + half_band + 1.5 * sp < 0.5 * static_cast<double>(s.fd);
    ChannelFilterRequest q = requestOf(ca, false);
    q.foreign_edge_hz = (fcB - half_band) - s.fcA;
    q.foreign_source = StopEdgeSource::Neighbor;
    q.subcarrier_spacing_hz = g_state_spacing ? sp : 0.0;
    return q;
}

// Smallest gap, in whole subcarrier spacings, for which the plan keeps the neighbor
// out (30 dB inside the cyclic prefix budget); -1 when none fits below Nyquist.
int planGapMinSpacings(const NeighborSetup& s) {
    for (int k = 0; k < 2000; ++k) {
        bool fits = true;
        const ChannelFilterRequest q = neighborRequest(s, k * static_cast<double>(s.fo) / s.ofdm.fft_size, &fits);
        if (!fits) return -1;
        if (planChannelFilters(q).ok) return k;
    }
    return -1;
}

// Smallest gap, in whole spacings, the band plan accepts: the plan keeps the neighbor
// out one spacing nearer, and the neighbor's transmit image is counted (checkNeighborGap,
// the rule neighborNeed in band_plan.cpp applies); -1 when none fits below Nyquist.
int gateGapMinSpacings(const NeighborSetup& s) {
    const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
    for (int k = 0; k < 2000; ++k) {
        bool fits = true;
        const ChannelFilterRequest q = neighborRequest(s, k * sp, &fits);
        if (!fits) return -1;
        if (checkNeighborGap(q, sp).ok) return k;
    }
    return -1;
}

// Smallest gap, in whole spacings, at which the receive plan for a mode's floor accepts the
// neighbor (the band plan's rule for one pair); -1 when none fits below Nyquist.
// The carrier's own transmit filter is built to the image floor the neighbor beside it asks (the neighbor's
// mode, R, plus kTxImageHeadroomDb), but never under the standard 30 dB, the way the joint plan states it.
// `tx_floor_lenient` builds it to the stated figure alone, below 30 dB too (the reference the floor is
// compared with: a lenient neighbor must not lower the radiated image).
int modeGapMinSpacings(const NeighborSetup& s, int idx, bool tx_floor_lenient = false) {
    const double R = requiredRejectionDb(idx, std::nan(""), false);
    const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
    const double floor_db = R + static_cast<double>(channelizer::kTxImageHeadroomDb);
    for (int k = 0; k < 2000; ++k) {
        bool fits = true;
        ChannelFilterRequest q = neighborRequest(s, k * sp, &fits);
        if (!fits) return -1;
        q.tx_image_required_rejection_db = tx_floor_lenient ? floor_db : std::max(floor_db, static_cast<double>(channelizer::kMinImageRejectionDb));
        q.required_rejection_db = R;
        q.wide_required_rejection_db = requiredWideRejectionDb(0.0);
        q.image_required_rejection_db = R;
        if (checkNeighborGap(q, sp).ok) return k;
    }
    return -1;
}

struct NeighborPoint {
    bool planned = false;
    std::string refusal;
    double evm_alone_db = 0.0, evm_with_db = 0.0, i_over_s_db = -200.0;
    uint64_t bad_cw = 0, cw = 0;
    size_t rx_taps = 0;
    double rej_db = 0.0;
    bool beyond_nyquist = false;
};

// Carrier A alone and with carrier B at gap `gap_hz` between the occupied band edges.
NeighborPoint neighborPoint(const NeighborSetup& s, double gap_hz, uint8_t mode, size_t nframes,
                            bool force_when_refused, double required_db = 0.0) {
    NeighborPoint np;
    Case ca;
    ca.fd = s.fd; ca.fo = s.fo; ca.ofdm = s.ofdm; ca.fc = s.fcA;
    const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
    const BandEdges e = occupiedBandEdgesHz(s.ofdm);
    const double half_band = e.high_hz;                         // symmetric run list
    const double fcB = s.fcA + 2.0 * half_band + gap_hz;
    (void)sp;
    Case cb = ca; cb.fc = fcB;
    ChannelFilterRequest q = requestOf(ca, false);
    q.foreign_edge_hz = (fcB - half_band) - s.fcA;
    q.foreign_source = StopEdgeSource::Neighbor;
    q.subcarrier_spacing_hz = g_state_spacing ? static_cast<double>(s.fo) / s.ofdm.fft_size : 0.0;
    if (required_db > 0.0) {
        q.required_rejection_db = required_db;
        q.wide_required_rejection_db = requiredWideRejectionDb(0.0);
        q.image_required_rejection_db = required_db;
    }
    ChannelFilterPlan prx = planChannelFilters(q);
    np.planned = prx.ok;
    if (fcB + half_band + 1.5 * (static_cast<double>(s.fo) / s.ofdm.fft_size) >= 0.5 * static_cast<double>(s.fd)) {
        np.planned = false;
        np.refusal = "the neighbor would sit beyond the device Nyquist frequency";
        np.beyond_nyquist = true;
        return np;
    }
    if (!prx.ok) {
        np.refusal = prx.refusal;
        if (!force_when_refused) return np;
        // The configuration is refused; what follows is what the receiver would
        // do without the neighbor-aware plan: the plan with no foreign edge.
        prx = planOf(ca, false);
        if (!prx.ok) return np;
    }
    np.rx_taps = prx.rx_narrow.taps.size();
    np.rej_db = prx.rx_foreign_rejection_db;
    const CarrierLinkConfig lc = linkCfg(s.ofdm, mode);
    const size_t nf = framesFor(lc, nframes);
    // Both carriers use the plan without a foreign edge on the transmit side.
    std::vector<float> a = txDevice(ca, lc, nf, 21, true, s.fcA);
    const std::vector<float> b = txDevice(cb, lc, nf + 3, 22, true, fcB);
    const LinkResult alone = rxDecode(ca, lc, a, prx, s.fcA, nf);
    // B starts a little before A and at an unrelated sample offset.
    const std::vector<float> sum = withNeighbor(std::move(a), b);
    const LinkResult with = rxDecode(ca, lc, sum, prx, s.fcA, nf);
    np.evm_alone_db = alone.evmDb();
    np.evm_with_db = with.evmDb();
    const double ea = std::pow(10.0, np.evm_alone_db / 10.0), ew = std::pow(10.0, np.evm_with_db / 10.0);
    np.i_over_s_db = (ew > ea) ? db10(ew - ea) : -200.0;
    np.cw = with.codewords;
    np.bad_cw = with.codewords - with.ok;
    return np;
}

NeighborSetup withCp(NeighborSetup s, size_t cp) {
    // The band plan never makes a prefix longer than half the FFT (derivePlan refuses it), and a
    // receiver fed one loses whole frames: a numerology the product cannot plan is not measured.
    if (cp > s.ofdm.fft_size / 2) {
        std::printf("withCp: a prefix of %zu samples on FFT %u is longer than half the FFT; the planner refuses it\n",
                    cp, static_cast<unsigned>(s.ofdm.fft_size));
        std::exit(2);
    }
    s.ofdm.cp_samples = static_cast<uint32_t>(cp);
    s.name += " CP " + std::to_string(cp);
    return s;
}

std::vector<NeighborSetup> neighborConfigs() {
    const NeighborSetup a = nbA(), b = nbB();
    return {withCp(a, 32), withCp(a, 64), withCp(a, 128), withCp(b, 8), withCp(b, 16), withCp(b, 32)};
}

void printNeighbor(const NeighborSetup& s, uint8_t mode, size_t nframes, const std::vector<int>& ks) {
    const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
    std::printf("  %s: spacing %.2f Hz, CP %zu samples\n", s.name.c_str(), sp, s.ofdm.cpLength());
    std::printf("    gap_Hz  gap_spacings  planned  rxtaps  plan_rej_dB  evm_alone  evm_with  I/S_dB  bad/total_cw\n");
    for (int k : ks) {
        const double gap = sp * k;
        const NeighborPoint np = neighborPoint(s, gap, mode, nframes, true);
        if (np.beyond_nyquist) { std::printf("    %7.1f  %6d        beyond the device Nyquist frequency\n", gap, k); continue; }
        std::printf("    %7.1f  %6d        %-7s %6zu  %9.1f  %9.1f %9.1f %8.1f  %llu/%llu\n", gap, k,
                    np.planned ? "yes" : "no", np.rx_taps, np.rej_db, np.evm_alone_db, np.evm_with_db,
                    np.i_over_s_db, static_cast<unsigned long long>(np.bad_cw),
                    static_cast<unsigned long long>(np.cw));
        std::fflush(stdout);
    }
}

std::vector<int> gapGrid(int kmin) {
    std::vector<int> ks = {0, 2, 8, 16, 32};
    if (kmin >= 0) for (int d : {-1, 0, 1, 2, 4, 8}) if (kmin + d >= 0) ks.push_back(kmin + d);
    std::sort(ks.begin(), ks.end());
    ks.erase(std::unique(ks.begin(), ks.end()), ks.end());
    return ks;
}

// Baseband output of a receive channelizer for `dev`, padded the way rxDecode pads.
ComplexBuf rxBasebandPadded(const Case& c, size_t pad_ofdm, const std::vector<float>& dev,
                            const ChannelFilterPlan& rxplan, double center_hz) {
    RxChannelizerConfig rc = rxCfg(c, rxplan, false);
    rc.center_hz = center_hz;
    rc.agc = ChannelAgcConfig();
    RxChannelizer rx(rc);
    return feedPadded(rx, dev, static_cast<size_t>(static_cast<double>(pad_ofdm) *
                                                   static_cast<double>(c.fd) / static_cast<double>(c.fo)));
}

// For a receiver of `cfg`: padded, and the gain held as rxGainHeld does it.
ComplexBuf rxBaseband(const Case& c, const CarrierLinkConfig& cfg, const std::vector<float>& dev,
                      const ChannelFilterPlan& rxplan, double center_hz) {
    Decoder d(cfg, 0);
    return rxGainHeld(c, cfg, dev, rxplan, center_hz, d);
}

// Padded as much, for the sections that only measure filters.
ComplexBuf rxBaseband(const Case& c, const OFDMParams& o, const std::vector<float>& dev,
                      const ChannelFilterPlan& rxplan, double center_hz) {
    return rxBasebandPadded(c, 5 * (10 * static_cast<size_t>(o.fft_size) / 4 + 2 * o.symbolLength()), dev, rxplan,
                            center_hz);
}

// Time-domain noise variance for a data-cell Es/N0, the convention of carrier_link_test_common.hpp.
double noiseSigma2(const CarrierLinkConfig& cfg, double payload_power, double esn0_db) {
    const SubcarrierAllocation a = computeAllocation(cfg.ofdm);
    const double g = std::pow(10.0, cfg.ofdm.pilot_boost_db / 10.0);
    const double carriers = static_cast<double>(a.dataCount()) + g * static_cast<double>(a.pilotCount());
    return payload_power * static_cast<double>(cfg.ofdm.fft_size) / (carriers * std::pow(10.0, esn0_db / 10.0));
}

// Codeword loss with the neighbor at the 64-QAM 2/3 1 % point plus 0.2 dB against
// without it at the 1 % point, the same noise realization scaled (paired).
void ferCheck(const NeighborSetup& s, int k, size_t nframes) {
    const double th = static_cast<double>(linkModeLossPointDb(modeQam64_23()));
    const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
    bool fits = true;
    const ChannelFilterRequest q = neighborRequest(s, k * sp, &fits);
    const ChannelFilterPlan prx = planChannelFilters(q);
    if (!fits || !prx.ok) {
        check(false, s.name + ": FER check plan refused " + prx.refusal);
        return;
    }
    Case ca;
    ca.fd = s.fd; ca.fo = s.fo; ca.ofdm = s.ofdm; ca.fc = s.fcA;
    const double half_band = occupiedBandEdgesHz(s.ofdm).high_hz;
    const double fcB = s.fcA + 2.0 * half_band + k * sp;
    Case cb = ca; cb.fc = fcB;
    const CarrierLinkConfig lc = linkCfg(s.ofdm, modeQam64_23());
    // The frames go in bursts of at most 40: a burst of 200 frames of the narrow numerologies is
    // hundreds of MB, several copies of it at once. Each burst has its own preamble, payload,
    // and noise realization (the same one for the pair, so the comparison stays paired).
    LinkResult alone, with;
    for (size_t done = 0, j = 0; done < nframes; done += 40, ++j) {
        const size_t tenths = std::min<size_t>(40, nframes - done);
        const size_t nb = framesFor(lc, tenths);
        std::vector<float> a = txDevice(ca, lc, nb, 41 + static_cast<uint32_t>(100 * j), true, s.fcA);
        const ComplexBuf bb_alone = rxBaseband(ca, lc, a, prx, s.fcA);
        ComplexBuf bb_with;
        {
            const std::vector<float> b = txDevice(cb, lc, nb + 3, 42 + static_cast<uint32_t>(100 * j), true, fcB);
            const std::vector<float> sum = withNeighbor(std::move(a), b);
            bb_with = rxBaseband(ca, lc, sum, prx, s.fcA);
        }
        double pw = 0.0;
        const size_t npw = bb_alone.size() * 9 / 10;
        for (size_t i = 0; i < npw; ++i) pw += std::norm(bb_alone[i]);
        pw /= static_cast<double>(npw);
        auto noisy = [&](ComplexBuf x, double esn0, uint32_t seed) {
            std::mt19937 rng(seed);
            std::normal_distribution<double> nd(0.0, 1.0);
            const double sg = std::sqrt(noiseSigma2(lc, pw, esn0) / 2.0);
            for (auto& v : x) v += ComplexSample(static_cast<float>(sg * nd(rng)), static_cast<float>(sg * nd(rng)));
            return x;
        };
        const LinkResult ra = decode(lc, noisy(bb_alone, th, 77 + static_cast<uint32_t>(j)), nb);
        const LinkResult rw = decode(lc, noisy(bb_with, th + 0.2, 77 + static_cast<uint32_t>(j)), nb);
        alone.codewords += ra.codewords; alone.ok += ra.ok;
        with.codewords += rw.codewords; with.ok += rw.ok;
    }
    // A codeword the receiver never came to (no lock) is lost as well.
    const uint64_t sent_cw = std::max(alone.codewords, with.codewords);
    const double bad_a = static_cast<double>(sent_cw - alone.ok), bad_w = static_cast<double>(sent_cw - with.ok);
    std::printf("  %s, gap %d spacings (%.1f Hz): 64-QAM 2/3, %zu frames: alone at %.2f dB lost %.0f of %llu codewords; "
                "with the neighbor at %.2f dB lost %.0f of %llu%s",
                s.name.c_str(), k, k * sp, nframes, th, bad_a, static_cast<unsigned long long>(alone.codewords),
                th + 0.2, bad_w, static_cast<unsigned long long>(with.codewords), "\n");
    check(alone.codewords > 1000 && with.codewords > 1000, s.name + ": FER check decoded enough codewords");
    check(bad_w <= bad_a + 2.0 * std::sqrt(bad_a + 1.0),
          s.name + ": the neighbor costs under 0.2 dB at the 64-QAM 2/3 threshold (codeword loss)");
}

// Decode measurement of what a neighbor at gap k spacings costs a mode at its 1 % point:
// codewords lost with the neighbor present at (1 % point + 0.1 dB) against alone at the
// 1 % point, the same noise realization (paired), the receive filter planned for the mode's
// floor. The neighbor costs at most 0.1 dB when it loses no more than alone (plus one).
struct DecodeCost { size_t codewords = 0; double bad_alone = 0.0, bad_alone_up = 0.0, bad_with = 0.0, th = 0.0; bool planned = false; bool measurable = false;
                    bool floor_hit = false;   // still losing 1 % or more 20 dB above the table's figure: an error floor, no noise crossing
};

// idx_b: the neighbor's own mode (-1 = the victim's); tx_floor_db: the rejection its transmit filter
// is built to for its interpolation and mixing images (0 = the plain 30 dB).
DecodeCost decodeCost(const NeighborSetup& s, Modulation m, FECRate r, int k, size_t nframes, double boost_db = 0.0,
                      int idx_b = -1, double tx_floor_db = 0.0) {
    DecodeCost out;
    const uint8_t idx = static_cast<uint8_t>(linkModeFor(m, r));
    const double R = requiredRejectionDb(idx, std::nan(""), false);
    const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
    bool fits = true;
    ChannelFilterRequest q = neighborRequest(s, k * sp, &fits);
    q.required_rejection_db = R;
    q.wide_required_rejection_db = requiredWideRejectionDb(0.0);
    q.image_required_rejection_db = R;
    const ChannelFilterPlan prx = planChannelFilters(q);
    if (!fits || !prx.ok) return out;
    out.planned = true;
    Case ca;
    ca.fd = s.fd; ca.fo = s.fo; ca.ofdm = s.ofdm; ca.fc = s.fcA;
    const double half_band = occupiedBandEdgesHz(s.ofdm).high_hz;
    const double fcB = s.fcA + 2.0 * half_band + k * sp;
    Case cb = ca; cb.fc = fcB;
    const CarrierLinkConfig lc = linkCfg(s.ofdm, idx);
    const size_t nf = framesFor(lc, nframes);
    std::vector<float> a = txDevice(ca, lc, nf, 41 + g_seed, true, s.fcA);
    const ComplexBuf bb_alone = rxBaseband(ca, lc, a, prx, s.fcA);
    ComplexBuf bb_with;
    {
        const CarrierLinkConfig lcb = idx_b >= 0 ? linkCfg(s.ofdm, static_cast<uint8_t>(idx_b)) : lc;
        const std::vector<float> b = txDevice(cb, lcb, nf + 3, 42 + g_seed, true, fcB, nullptr, tx_floor_db);
        const std::vector<float> sum = withNeighbor(std::move(a), b, static_cast<float>(std::pow(10.0, boost_db / 20.0)));
        bb_with = rxBaseband(ca, lc, sum, prx, s.fcA);
    }
    double pw = 0.0;
    const size_t npw = bb_alone.size() * 9 / 10;
    for (size_t i = 0; i < npw; ++i) pw += std::norm(bb_alone[i]);
    pw /= static_cast<double>(npw);
    out.th = static_cast<double>(linkModeLossPointDb(idx));
    auto noisy = [&](ComplexBuf x, double esn0, uint32_t seed) {
        std::mt19937 rng(seed);
        std::normal_distribution<double> nd(0.0, 1.0);
        const double sg = std::sqrt(noiseSigma2(lc, pw, esn0) / 2.0);
        for (auto& v : x) v += ComplexSample(static_cast<float>(sg * nd(rng)), static_cast<float>(sg * nd(rng)));
        return x;
    };
    // The operating point is where the receiver alone loses at least 1 % of its codewords in this
    // noise (the table's figure is the through-receiver convention and loses none here):
    // stepped 0.5 dB from the table's figure to the 1 % crossing.
    double pt = out.th;
    LinkResult alone = decode(lc, noisy(bb_alone, pt, 77 + g_seed), nf);
    auto lossy = [](const LinkResult& x) { return 100 * (x.codewords - x.ok) >= x.codewords; };
    if (lossy(alone)) {
        // Already losing 1 % or more at the table's figure (a narrow carrier has more
        // implementation loss): step up to the last point that still loses 1 %.
        out.floor_hit = true;
        for (int i = 0; i < 40; ++i) {
            const LinkResult up = decode(lc, noisy(bb_alone, pt + 0.5, 77 + g_seed), nf);
            if (up.codewords == 0 || !lossy(up)) { out.floor_hit = false; break; }
            pt += 0.5;
            alone = up;
        }
    } else {
        for (int i = 0; i < 40 && alone.codewords > 0 && !lossy(alone); ++i) {
            pt -= 0.5;
            alone = decode(lc, noisy(bb_alone, pt, 77 + g_seed), nf);
        }
    }
    out.th = pt;
    const LinkResult with = decode(lc, noisy(bb_with, pt + 0.1, 77 + g_seed), nf);
    const LinkResult alone_up = decode(lc, noisy(bb_alone, pt + 0.1, 77 + g_seed), nf);
    out.bad_alone_up = static_cast<double>(std::max(alone_up.codewords, alone.codewords) - alone_up.ok);
    out.codewords = alone.codewords;
    out.bad_alone = static_cast<double>(alone.codewords - alone.ok);
    // A receiver that no longer decodes at all with the neighbor (no lock, so no codewords counted) has
    // lost every codeword of the burst, not none.
    out.bad_with = static_cast<double>(std::max(with.codewords, alone.codewords) - with.ok);
    // A 1 % crossing was found only if the receiver alone loses between 1 and 20 % there.
    out.measurable = alone.codewords > 0 && lossy(alone) && 5 * out.bad_alone <= static_cast<double>(alone.codewords) && !out.floor_hit;
    return out;
}

// The setups `first` to `last` - 1 of neighborConfigs().
void neighborSetups(size_t first, size_t last) {
    std::printf("=== 9: neighbor carrier ===\n");
    const uint8_t mode = modeQpsk12();
    // Threshold figure (Es/N0, dB) of the most demanding mode this test covers:
    // 64-QAM 2/3 at 1 % codeword loss through CarrierTx and CarrierRx, kLoss1 in
    // tests/carrier_link_test_common.hpp. A neighbor that adds interference I to the noise
    // N at the threshold costs 10 log10(1 + I/N) dB; 0.2 dB is I/N = 0.047, so the
    // interference must stay at least threshold + 13.3 dB below the signal.
    const double snr_th = 14.93;
    const double gate_db = -(snr_th + 13.3);
    std::printf("  gate: interference at most %.1f dB below the signal (64-QAM 2/3 threshold %.2f dB + 13.3 dB)\n",
                -gate_db, snr_th);
    const std::vector<NeighborSetup> setups = neighborConfigs();
    for (size_t si = first; si < std::min(last, setups.size()); ++si) {
        const NeighborSetup& s = setups[si];
        const int kmin = planGapMinSpacings(s);
        // The gap the band plan accepts: one spacing past the filter plan's own
        // minimum, and further where the neighbor's transmit image sets it.
        const int kg = gateGapMinSpacings(s);
        const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
        if (kmin < 0) std::printf("  %s: no gap below the device Nyquist frequency makes the plan accept a neighbor\n", s.name.c_str());
        else std::printf("  %s: smallest gap the filter plan accepts: %d spacings = %.1f Hz; the band plan accepts from %d spacings = %.1f Hz\n",
                         s.name.c_str(), kmin, kmin * sp, kg, kg * sp);
        check((kmin < 0) == (kg < 0) && kg >= kmin, s.name + ": the band plan's gap is not below the filter plan's");
        // Default run: a short table (no gap, the filter plan's threshold gap, and the
        // band plan's) with 4 frames a point; --full: the whole grid, 10 frames.
        std::vector<int> table = gapGrid(kmin);
        if (!g_full) {
            std::vector<int> few = {0};
            if (kmin >= 0) for (int k : {kmin, kg}) if (k >= 0) few.push_back(k);
            std::sort(few.begin(), few.end());
            few.erase(std::unique(few.begin(), few.end()), few.end());
            table = few;
        }
        const auto t_tab = std::chrono::steady_clock::now();
        printNeighbor(s, mode, g_full ? 10 : 4, table);
        std::printf("    [table %.1f s]\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t_tab).count());
        // The codeword-loss confirmation at the band plan's own gap, every setup: 200
        // frames with --full, 45 by default (1,080 codewords at FFT 256; the frame
        // count is raised where a frame carries fewer codewords so every run decodes
        // above the 1,000 the check asks for); the allowance scales with the lost count.
        const auto t_fer = std::chrono::steady_clock::now();
        if (kg >= 0) ferCheck(s, kg, g_full ? 800 : 240);
        std::printf("    [codeword-loss check %.1f s]\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t_fer).count());
        if (kmin >= 0) {
            // The interference rule alone, with no one-spacing margin (spacing 0), against
            // the measurement at the filter plan's own minimum gap. It accepts nothing that
            // measures over the gate, and what it refuses, by the neighbor's transmit image,
            // is over the gate or less than 2 dB under it: FFT 64 at 12 kHz with a prefix of
            // 8 or 16 samples, -27.9 and -27.6 dB by the rule. The receiver takes out of the
            // cells what the image does to the channel estimate, and measures -29.4 dB there;
            // the pilots alone leave -26.5 and -26.3.
            bool fits = true;
            const NeighborGapCheck cg = checkNeighborGap(neighborRequest(s, kmin * sp, &fits), sp, nullptr, 0.0);
            const NeighborPoint at_min = neighborPoint(s, kmin * sp, mode, g_full ? 10 : 4, true);
            const bool measured_ok = at_min.i_over_s_db <= gate_db;
            std::printf("    at the filter plan's minimum gap: measured %.1f dB, rule %.1f dB (%s)%c", at_min.i_over_s_db,
                        cg.combined_db, cg.ok ? "accepts" : (cg.image_limited ? "refuses by the image" : "refuses"), 10);
            check(cg.ok ? measured_ok : cg.image_limited && at_min.i_over_s_db > gate_db - 2.0,
                  s.name + ": the interference rule agrees with the measurement at the filter plan's minimum gap");
        }
        if (kg >= 0) {
            // The measured interference at the band plan's gap must be inside the
            // gate, and stay inside it at every wider gap measured (to 6 spacings past
            // with --full, none by default).
            const int k_top = g_full ? kg + 6 : kg;
            int k_gate = -1;
            for (int k = k_top; k >= kg; --k) {
                const NeighborPoint np = neighborPoint(s, k * sp, mode, g_full ? 10 : 4, true);
                if (np.beyond_nyquist) continue;
                if (np.i_over_s_db <= gate_db) k_gate = k; else break;
                if (k == kg) std::printf("    measured interference at the band plan's gap, %d spacings: %.1f dB (gate %.1f dB)\n",
                                         kg, np.i_over_s_db, gate_db);
            }
            std::printf("  %s: the band plan accepts from %d spacings; measured interference stays within the gate from %d spacings%s",
                        s.name.c_str(), kg, k_gate, "\n");
            check(k_gate == kg, s.name + ": measured interference at the band plan's minimum gap is within the gate");
        }
    }
}

// The three setups of the FFT 256 numerology, and the rest.
void testNeighbor() { neighborSetups(0, 3); }
void testNeighborShort() { neighborSetups(3, neighborConfigs().size()); }


// ---------------------------------------------------------------------------
// The rejection floor of a mode: figures, and the cost of a neighbor at its gap
// ---------------------------------------------------------------------------

int modeIndexOf(Modulation m, FECRate r) { return linkModeFor(m, r); }

// Mean power of a baseband record inside +/- half_band Hz (Welch, 1024-point Hann
// segments, half overlap, over samples [lo, hi)).
double occupiedBandPower(const ComplexBuf& v, size_t lo, size_t hi, double fs, double half_band) {
    const size_t nfft = 1024;
    FFTEngine fft(nfft);
    ComplexBuf in(nfft), out;
    double acc = 0.0;
    for (size_t p = lo; p + nfft <= hi; p += nfft / 2) {
        for (size_t i = 0; i < nfft; ++i) {
            const double w = 0.5 - 0.5 * std::cos(2.0 * kPi * (static_cast<double>(i) + 0.5) / static_cast<double>(nfft));
            in[i] = v[p + i] * static_cast<float>(w);
        }
        fft.forward(in, out);
        for (size_t j = 0; j < nfft; ++j) {
            double f = static_cast<double>(j) * fs / static_cast<double>(nfft);
            if (f >= 0.5 * fs) f -= fs;
            if (std::fabs(f) <= half_band) acc += static_cast<double>(std::norm(out[j]));
        }
    }
    return acc;
}

// Interference of carrier B (gap_hz above A's band) in A's receive baseband, as a
// power ratio to A's own signal inside A's occupied band, dB: the receive chain is
// linear (no AGC, no squelch here), so the difference of the baseband with B and
// without it is B's leakage alone, transmit image and skirt included. Only the
// occupied band counts, because that is where A's subcarriers are read. -200 when
// nothing leaks.
// The neighbor's numerology is the victim's unless `nb` names another; its mode the victim's unless
// `mode_b` is set; `delay` is its start in device samples against the victim's and `boost_db` its
// level. gap_hz is between the occupied band edges.
double neighborLeakDb(const NeighborSetup& s, double gap_hz, uint8_t mode, size_t nframes,
                      double required_db, const NeighborSetup* nb = nullptr, int mode_b = -1,
                      size_t delay = 37, double boost_db = 0.0, double tx_floor_db = 0.0) {
    // The bursts are plain OFDM: the leak does not depend on a link mode.
    (void)mode; (void)mode_b;
    Case ca;
    ca.fd = s.fd; ca.fo = s.fo; ca.ofdm = s.ofdm; ca.fc = s.fcA;
    const double half_band = nearEdgeHz(s.ofdm, !g_nb_below);
    const double half_band_b = nearEdgeHz(nb ? nb->ofdm : s.ofdm, g_nb_below);
    const double fcB = s.fcA + (g_nb_below ? -1.0 : 1.0) * (half_band + half_band_b + gap_hz);
    Case cb = ca; cb.fc = fcB;
    if (nb) cb.ofdm = nb->ofdm;
    ChannelFilterRequest q = requestOf(ca, false);
    q.foreign_edge_hz = half_band + gap_hz;
    q.foreign_source = StopEdgeSource::Neighbor;
    q.subcarrier_spacing_hz = g_state_spacing ? static_cast<double>(s.fo) / s.ofdm.fft_size : 0.0;
    q.required_rejection_db = required_db;
    q.wide_required_rejection_db = requiredWideRejectionDb(0.0);
    q.image_required_rejection_db = required_db;
    // The victim's own transmit filter is built to what the neighbor beside it asks, as the joint plan states it.
    if (required_db > 0.0) q.tx_image_required_rejection_db = required_db + static_cast<double>(channelizer::kTxImageHeadroomDb);
    const ChannelFilterPlan prx = planChannelFilters(q);
    if (!prx.ok) return 200.0;
    if (std::getenv("GW_MODEFLOOR_SWEEP"))
        std::printf("      plan: rx taps %zu, foreign rejection %.1f dB, tx image %.1f dB, edge %.1f Hz\n",
                    prx.rx_narrow.taps.size(), prx.rx_foreign_rejection_db, prx.tx_image_rejection_db,
                    q.foreign_edge_hz);
    std::vector<float> a = txDevice(ca, s.ofdm, nframes, 21, !std::getenv("GW_NORAMP"), s.fcA);
    const OFDMParams ob = nb ? nb->ofdm : s.ofdm;
    const std::vector<float> b = txDevice(cb, ob, nframes + 3, 22, !std::getenv("GW_NORAMP"), fcB, nullptr, tx_floor_db);
    const ComplexBuf x = rxBaseband(ca, s.ofdm, a, prx, s.fcA);
    const std::vector<float> sum = withNeighbor(std::move(a), b, static_cast<float>(std::pow(10.0, boost_db / 20.0)), delay);
    const ComplexBuf y = rxBaseband(ca, s.ofdm, sum, prx, s.fcA);
    const size_t n = std::min(x.size(), y.size());
    // Skip the filters' start-up, stop before the tail where A has ended. Only the power
    // inside A's occupied band counts: that is what A's subcarriers see. Whatever the
    // receive filter lets through between the band edge and its stop band falls on bins
    // the receiver discards.
    ComplexBuf d(n);
    for (size_t i = 0; i < n; ++i) d[i] = y[i] - x[i];
    const size_t lo = n / 10, hi = n * 8 / 10;
    const double ps = occupiedBandPower(x, lo, hi, static_cast<double>(s.fo), half_band);
    const double pi = occupiedBandPower(d, lo, hi, static_cast<double>(s.fo), half_band);
    return (pi > 0.0 && ps > 0.0) ? 10.0 * std::log10(pi / ps) : -200.0;
}

// Power spectrum of a transmitted burst at the device rate (Welch, Hann, 4096-point
// segments, half overlap), linear power per bin.
std::vector<double> welchPsd(const std::vector<float>& x, size_t nfft) {
    FFTEngine fft(nfft);
    std::vector<double> w(nfft), psd(nfft / 2 + 1, 0.0);
    double wp = 0.0;
    for (size_t i = 0; i < nfft; ++i) {
        w[i] = 0.5 - 0.5 * std::cos(2.0 * kPi * (static_cast<double>(i) + 0.5) / static_cast<double>(nfft));
        wp += w[i] * w[i];
    }
    ComplexBuf in(nfft), out;
    size_t segs = 0;
    for (size_t o = 0; o + nfft <= x.size(); o += nfft / 2) {
        for (size_t i = 0; i < nfft; ++i) in[i] = ComplexSample(static_cast<float>(w[i] * static_cast<double>(x[o + i])), 0.f);
        fft.forward(in, out);
        for (size_t k = 0; k <= nfft / 2; ++k) psd[k] += static_cast<double>(std::norm(out[k])) / wp;
        ++segs;
    }
    for (double& v : psd) v /= static_cast<double>(std::max<size_t>(segs, 1));
    return psd;
}

// Skirt of a transmitted carrier, dB: mean power density in a band of the carrier's own
// width whose near edge lies `d_hz` outside the carrier's occupied band, over the mean
// density inside the occupied band. Measured on the transmit channelizer's output
// (below the carrier), so the transmit filter and the interpolation are in it.
double measuredSkirtDb(const std::vector<double>& psd, size_t nfft, double fd, double fc,
                       double half_band, double d_hz) {
    auto meanOver = [&](double lo, double hi) {
        double s = 0.0; size_t n = 0;
        for (size_t k = 0; k <= nfft / 2; ++k) {
            const double f = static_cast<double>(k) * fd / static_cast<double>(nfft);
            if (f >= lo && f < hi) { s += psd[k]; ++n; }
        }
        return n ? s / static_cast<double>(n) : 0.0;
    };
    const double inband = meanOver(fc - half_band, fc + half_band);
    const double lo = fc - half_band - d_hz - 2.0 * half_band;
    const double skirt = meanOver(lo, lo + 2.0 * half_band);
    return (inband > 0.0 && skirt > 0.0) ? 10.0 * std::log10(skirt / inband) : -200.0;
}

// Where B alone lands in A's receive baseband: power per 1/8-band slice, dB below A's own.
void leakSpectrum(const NeighborSetup& s, int k, uint8_t mode, size_t nframes, double required_db) {
    // The bursts are plain OFDM: the leak does not depend on a link mode.
    (void)mode;
    Case ca;
    ca.fd = s.fd; ca.fo = s.fo; ca.ofdm = s.ofdm; ca.fc = s.fcA;
    const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
    const double half_band = occupiedBandEdgesHz(s.ofdm).high_hz;
    const double fcB = s.fcA + 2.0 * half_band + k * sp;
    Case cb = ca; cb.fc = fcB;
    ChannelFilterRequest q = requestOf(ca, false);
    q.foreign_edge_hz = (fcB - half_band) - s.fcA;
    q.foreign_source = StopEdgeSource::Neighbor;
    q.subcarrier_spacing_hz = g_state_spacing ? static_cast<double>(s.fo) / s.ofdm.fft_size : 0.0;
    q.required_rejection_db = required_db;
    q.wide_required_rejection_db = requiredWideRejectionDb(0.0);
    q.image_required_rejection_db = required_db;
    const ChannelFilterPlan prx = planChannelFilters(q);
    std::vector<float> a = txDevice(ca, s.ofdm, nframes, 21, !std::getenv("GW_NORAMP"), s.fcA);
    const std::vector<float> b = txDevice(cb, s.ofdm, nframes + 3, 22, !std::getenv("GW_NORAMP"), fcB);
    const ComplexBuf x = rxBaseband(ca, s.ofdm, a, prx, s.fcA);
    const std::vector<float> sum = withNeighbor(std::move(a), b);
    ComplexBuf y = rxBaseband(ca, s.ofdm, sum, prx, s.fcA);
    for (size_t i = 0; i < std::min(x.size(), y.size()); ++i) y[i] -= x[i];
    const size_t nfft = 1024;
    FFTEngine fft(nfft);
    auto psd = [&](const ComplexBuf& v) {
        std::vector<double> o(nfft, 0.0);
        ComplexBuf in(nfft), out;
        size_t segs = 0;
        for (size_t p = v.size() / 10; p + nfft <= v.size() * 8 / 10; p += nfft / 2) {
            for (size_t i = 0; i < nfft; ++i) {
                const double w = 0.5 - 0.5 * std::cos(2.0 * kPi * (static_cast<double>(i) + 0.5) / static_cast<double>(nfft));
                in[i] = v[p + i] * static_cast<float>(w);
            }
            fft.forward(in, out);
            for (size_t j = 0; j < nfft; ++j) o[j] += static_cast<double>(std::norm(out[j]));
            ++segs;
        }
        for (double& d : o) d /= static_cast<double>(std::max<size_t>(segs, 1));
        return o;
    };
    const std::vector<double> pa = psd(x), pb = psd(y);
    double tot_a = 0.0, tot_b = 0.0;
    for (size_t j = 0; j < nfft; ++j) { tot_a += pa[j]; tot_b += pb[j]; }
    std::printf("  leak spectrum, gap %d spacings (rx plan: %zu taps, foreign rejection %.1f dB): total %.1f dB%c",
                k, prx.rx_narrow.taps.size(), prx.rx_foreign_rejection_db, 10.0 * std::log10(tot_b / tot_a), 10);
    const double bin = static_cast<double>(s.fo) / static_cast<double>(nfft);
    for (int sl = -8; sl < 8; ++sl) {
        double e = 0.0;
        for (size_t j = 0; j < nfft; ++j) {
            double f = static_cast<double>(j) * bin; if (f >= 0.5 * s.fo) f -= static_cast<double>(s.fo);
            if (f >= sl * 1500.0 && f < (sl + 1) * 1500.0) e += pb[j];
        }
        std::printf("    %6d..%6d Hz: %.1f dB%c", sl * 1500, (sl + 1) * 1500, 10.0 * std::log10(e / tot_a + 1e-20), 10);
    }
}

void testSkirt() {
    std::printf("=== skirt of a transmitted carrier ===\n");
    // Where a neighbor's leak lands in A's receive baseband: at 26 spacings the energy the
    // receive filter lets through sits between the occupied band and its stop band, which the
    // receiver does not read; inside the occupied band (+/- 2.7 kHz) it is 40 dB lower.
    leakSpectrum(withCp(nbA(), 128), 26, static_cast<uint8_t>(modeIndexOf(Modulation::QAM1024, FECRate::Rate_8_9)), 4, 48.1);
    for (size_t cp : {size_t(32), size_t(64), size_t(128)}) {
        NeighborSetup s = withCp(nbA(), cp);
        const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
        const double hb = occupiedBandEdgesHz(s.ofdm).high_hz;
        std::printf("  %s: spacing %.2f Hz\n    gap_spacings  tx_taps  skirt_dB (B's power in an A-sized band that far below B, over B's in-band)\n", s.name.c_str(), sp);
        for (int k : {8, 20, 26, 30, 36}) {
            Case cb; cb.fd = s.fd; cb.fo = s.fo; cb.ofdm = s.ofdm;
            cb.fc = s.fcA + 2.0 * hb + k * sp;
            ChannelFilterPlan ptx;
            const std::vector<float> b = txDevice(cb, s.ofdm, 16, 22, true, cb.fc, &ptx);
            const std::vector<double> psd = welchPsd(b, 8192);
            bool fits = true;
            const double rule = neighborSkirtDb(neighborRequest(s, k * sp, &fits), sp);
            const double meas = measuredSkirtDb(psd, 8192, s.fd, cb.fc, hb, k * sp);
            std::printf("    %5d  %6zu  measured %8.1f  rule %8.1f\n", k, ptx.tx.taps.size(), meas, rule);
            if (meas > -85.0) check(rule >= meas && rule - meas <= 5.0, s.name + ": the rule's skirt is at or above the measured one, and within 5 dB of it, at " + std::to_string(k) + " spacings");
        }
    }
}

// What a run of modeFloorPicks covers: every point without controls, or the one
// point that has them, with the control at the cost the gate must catch or with
// the far stronger neighbors.
enum class FloorPart { Points, Control, Bounds, Bound24, BoundSteps };
void modeFloorPicks(FloorPart part, int pick = -1);

void testModeFloor() {
    std::printf("=== 9b: rejection floor of a mode ===\n");
    struct M { const char* name; Modulation m; FECRate r; double figure; };
    const M ms[] = {{"QPSK 1/2", Modulation::QPSK, FECRate::Rate_1_2, 19.6},
                    {"64-QAM 2/3", Modulation::QAM64, FECRate::Rate_2_3, 32.2},
                    {"1024-QAM 8/9", Modulation::QAM1024, FECRate::Rate_8_9, 48.1},
                    {"4096-QAM 9/10", Modulation::QAM4096, FECRate::Rate_9_10, 54.5}};
    for (const M& x : ms) {
        const int idx = modeIndexOf(x.m, x.r);
        const double r = requiredRejectionDb(idx, std::nan(""), false);
        std::printf("  %s: required %.3f dB + %.1f dB = %.2f dB\n", x.name,
                    static_cast<double>(linkModeRequiredEsN0Db(x.m, x.r)),
                    static_cast<double>(channelizer::kInterferenceMarginDb), r);
        check(std::fabs(r - x.figure) < 0.05, std::string(x.name) + ": the floor is " + std::to_string(x.figure).substr(0, 4) + " dB");
    }
    // A stated level moves it; an unstated keep-out never goes under 30 dB; no mode gives 0.
    const int q12 = modeIndexOf(Modulation::QPSK, FECRate::Rate_1_2);
    check(std::fabs(requiredRejectionDb(q12, 10.0, false) - 29.6) < 0.05, "a neighbor 10 dB stronger: floor + 10 dB");
    check(requiredRejectionDb(q12, std::nan(""), true) == 30.0, "a keep-out with no stated level is never under 30 dB");
    check(requiredRejectionDb(-1, 0.0, false) == 0.0, "no mode stated: today's floors");
    check(requiredWideRejectionDb(0.0) == 20.0 && std::fabs(requiredWideRejectionDb(20.0) - 30.0) < 1e-9,
          "the wide floor follows the neighbor's level: max(20, 20 + L - 10)");

    // Smallest accepted gap, whole spacings, without and with the receive leftover counted as it
    // reaches the demodulated bins (FFT 256 at 48 kHz, an equal neighbor above).
    {
        std::printf("  smallest accepted gap, spacings: full receive leftover (old) / window leakage counted (new)\n");
        std::printf("    mode             CP 32      CP 64      CP 128\n");
        struct TM { const char* name; Modulation m; FECRate r; };
        const TM tms[] = {{"QPSK 1/2     ", Modulation::QPSK, FECRate::Rate_1_2},
                          {"64-QAM 2/3   ", Modulation::QAM64, FECRate::Rate_2_3},
                          {"1024-QAM 8/9 ", Modulation::QAM1024, FECRate::Rate_8_9},
                          {"4096-QAM 9/10", Modulation::QAM4096, FECRate::Rate_9_10}};
        for (const TM& t : tms) {
            std::printf("    %s", t.name);
            for (size_t cp : {32, 64, 128}) {
                const NeighborSetup ns = withCp(nbA(), cp);
                const int idx = modeIndexOf(t.m, t.r);
                g_state_spacing = false;
                const int ko = modeGapMinSpacings(ns, idx);
                g_state_spacing = true;
                const int kn = modeGapMinSpacings(ns, idx);
                std::printf("   %3d / %3d", ko, kn);
                if (std::getenv("GW_GAPDIAG")) {
                    const double spx = static_cast<double>(ns.fo) / ns.ofdm.fft_size;
                    const double R = requiredRejectionDb(idx, std::nan(""), false);
                    for (int w = 0; w < 4; ++w) {
                        const int k = w == 0 ? ko - 1 : w == 1 ? ko : w == 2 ? kn - 1 : kn;
                        g_state_spacing = w >= 2;
                        if (k < 0) continue;
                        bool fits = true;
                        ChannelFilterRequest q = neighborRequest(ns, k * spx, &fits);
                        q.required_rejection_db = R;
                        q.wide_required_rejection_db = requiredWideRejectionDb(0.0);
                        q.image_required_rejection_db = R;
                        q.tx_image_required_rejection_db = std::max(R + static_cast<double>(channelizer::kTxImageHeadroomDb),
                                                                    static_cast<double>(channelizer::kMinImageRejectionDb));
                        const NeighborGapCheck g = checkNeighborGap(q, spx);
                        std::printf("\n      k=%d ok=%d relief %.1f rx %.1f skirt %.1f image %.1f comb %.1f taps %zu (tx %zu, span %.1f of %.1f) planrej %.1f : %.400s", k,
                                    g.ok ? 1 : 0, g.relief_db, g.rx_db, g.skirt_db, g.image_db, g.combined_db,
                                    g.plan.rx_narrow.taps.size(), g.plan.tx.taps.size(), g.plan.tx_span, g.plan.span_budget,
                                    g.plan.rx_foreign_rejection_db, g.refusal.c_str());
                    }
                    g_state_spacing = true;
                    std::printf("\n");
                }
                check(kn >= 0 && ko >= kn, std::string(t.name) + ": counting the leakage never widens the accepted gap");
            }
            std::printf("\n");
        }
    }

    // The carrier's own transmit filter built to the image floor its neighbor asks (R + headroom) but never
    // under 30 dB, against the stated figure alone (lenient reference): smallest accepted gap, spacings.
    {
        std::printf("  smallest accepted gap, spacings: stated floor alone (lenient reference) / floor held at 30 dB or above (plan)\n");
        std::printf("    mode             CP 32      CP 64      CP 128\n");
        struct TM { const char* name; Modulation m; FECRate r; };
        const TM tms[] = {{"QPSK 1/2     ", Modulation::QPSK, FECRate::Rate_1_2},
                          {"64-QAM 2/3   ", Modulation::QAM64, FECRate::Rate_2_3},
                          {"1024-QAM 8/9 ", Modulation::QAM1024, FECRate::Rate_8_9},
                          {"4096-QAM 9/10", Modulation::QAM4096, FECRate::Rate_9_10}};
        for (const TM& t : tms) {
            std::printf("    %s", t.name);
            for (size_t cp : {32, 64, 128}) {
                const NeighborSetup ns = withCp(nbA(), cp);
                const int idx = modeIndexOf(t.m, t.r);
                const int kl = modeGapMinSpacings(ns, idx, true), kn = modeGapMinSpacings(ns, idx, false);
                std::printf("   %3d / %3d", kl, kn);
                check(kn >= 0 && kl >= 0 && kn >= kl, std::string(t.name) + ": a lenient stated floor is never taken under 30 dB (the gap is not narrower than with it)");
            }
            std::printf("\n");
        }
    }

    modeFloorPicks(FloorPart::Points);   // the points only --full has
}

// The points of the default run without the controls, one section each.
void testModeFloorQpsk() {
    std::printf("=== 9b: the neighbor at the floor's gap, QPSK 1/2, prefix 128 ===\n");
    modeFloorPicks(FloorPart::Points, 0);
}
void testModeFloorCp64() {
    std::printf("=== 9b: the neighbor at the floor's gap, 1024-QAM 8/9, prefix 64 ===\n");
    modeFloorPicks(FloorPart::Points, 2);
}
void testModeFloorCp32() {
    std::printf("=== 9b: the neighbor at the floor's gap, 1024-QAM 8/9, prefix 32 ===\n");
    modeFloorPicks(FloorPart::Points, 3);
}

// The one point that also runs the controls of the decode measurement, in two sections of their
// own: together they take about as long as all the other points and a half.
void testModeFloorControls() {
    std::printf("=== 9b: the neighbor at the floor's gap, with the controls ===\n");
    modeFloorPicks(FloorPart::Control);
}

void testModeFloorBounds() {
    std::printf("=== 9b: the neighbor at the floor's gap, far stronger ===\n");
    modeFloorPicks(FloorPart::Bounds);
}

// The boundary itself: the neighbor 12 and 18 dB stronger, printed only.
void testModeFloorBoundSteps() {
    std::printf("=== 9b: the neighbor at the floor's gap, 12 and 18 dB stronger ===\n");
    modeFloorPicks(FloorPart::BoundSteps);
}

// The boundary itself: the neighbor 24 dB stronger.
void testModeFloorBound24() {
    std::printf("=== 9b: the neighbor at the floor's gap, 24 dB stronger ===\n");
    modeFloorPicks(FloorPart::Bound24);
}

// The neighbor raised `up` dB above its level at the minimum gap, where the measured I/S is `i_over_s_db`.
// The decode is checked from 24 dB up.
void boundaryPoint(const NeighborSetup& s, Modulation m, FECRate r, int kmin, double i_over_s_db, double up) {
    const size_t nf = 900 * (g_full ? 2 : 1);   // as the point's own decode (1024-QAM)
    const DecodeCost cu = decodeCost(s, m, r, kmin, nf, up);
    std::printf("    boundary, neighbor %.0f dB stronger (I/S %.1f dB): lost %.0f of %zu (alone %.0f)%c", up,
                i_over_s_db + up, cu.bad_with, cu.codewords, cu.bad_alone, 10);
    if (up >= 24.0)
        check(cu.bad_with > cu.bad_alone + 3.0, "at the minimum gap, a neighbor 24 dB stronger shows in the decode");
}

// Each point stands alone: `part` picks the one with the controls, or the others.
// Of those, `pick` is one point of the default run, or -1 for all that only --full has.
void modeFloorPicks(FloorPart part, int pick) {
    // Cost of a neighbor at the smallest gap the floor accepts: the interference
    // measured through the whole link (EVM with the neighbor against alone), turned
    // into the loss of the mode's 1 % point, 10 log10(1 + I/N) with I/N = I/S x S/N
    // at that point (linkModeLossPointDb, the through-receiver figure).
    struct Pick { NeighborSetup s; Modulation m; FECRate r; const char* name; };
    std::vector<Pick> picks;
    NeighborSetup a = withCp(nbA(), 128);
    picks.push_back({a, Modulation::QPSK, FECRate::Rate_1_2, "QPSK 1/2"});
    picks.push_back({a, Modulation::QAM1024, FECRate::Rate_8_9, "1024-QAM 8/9"});
    // Short prefixes: the neighbor's transmit filter is short, its skirt reaches the band.
    picks.push_back({withCp(nbA(), 64), Modulation::QAM1024, FECRate::Rate_8_9, "1024-QAM 8/9"});
    picks.push_back({withCp(nbA(), 32), Modulation::QAM1024, FECRate::Rate_8_9, "1024-QAM 8/9"});
    if (g_full) {
        NeighborSetup b = withCp(nbB(), 32);
        picks.push_back({b, Modulation::QPSK, FECRate::Rate_1_2, "QPSK 1/2"});
        picks.push_back({b, Modulation::QAM1024, FECRate::Rate_8_9, "1024-QAM 8/9"});
        picks.push_back({a, Modulation::QAM4096, FECRate::Rate_9_10, "4096-QAM 9/10"});
    }
    // GW_MODEFLOOR_ONLY=<text>: run only the picks whose "<setup name> <mode>" contains the text
    // (for one point alone, e.g. "4096-QAM" or "FFT 64 at 12 kHz").
    const char* only = std::getenv("GW_MODEFLOOR_ONLY");
    for (size_t pi = 0; pi < picks.size(); ++pi) {
        const Pick& pk = picks[pi];
        if (part == FloorPart::Points && (pick >= 0 ? pi != static_cast<size_t>(pick) : pi < 4)) continue;
        if (only && (pk.s.name + " " + pk.name).find(only) == std::string::npos) continue;
        const bool has_controls = pk.m == Modulation::QAM1024 && pk.s.ofdm.cp_samples == 128;
        if (has_controls != (part != FloorPart::Points)) continue;
        const int idx = modeIndexOf(pk.m, pk.r);
        const double R = requiredRejectionDb(idx, std::nan(""), false);
        const double sp = static_cast<double>(pk.s.fo) / pk.s.ofdm.fft_size;
        const int kmin = modeGapMinSpacings(pk.s, idx);
        if (kmin < 0) {
            std::printf("  %s, %s: no gap below the device Nyquist frequency meets %.1f dB\n",
                        pk.s.name.c_str(), pk.name, R);
            continue;
        }
        NeighborPoint np;
        np.planned = true;
        np.i_over_s_db = neighborLeakDb(pk.s, kmin * sp, static_cast<uint8_t>(idx), g_full ? 12 : 4, R);
        const double th = static_cast<double>(linkModeLossPointDb(static_cast<uint8_t>(idx)));
        const double in = std::pow(10.0, (np.i_over_s_db + th) / 10.0);
        const double cost = 10.0 * std::log10(1.0 + in);
        std::printf("  %s, %s: floor %.1f dB met from %d spacings (%.1f Hz); measured I/S %.1f dB; at the "
                    "1 %% point %.2f dB the neighbor costs %.3f dB\n", pk.s.name.c_str(), pk.name, R, kmin,
                    kmin * sp, np.i_over_s_db, th, cost);
        std::fflush(stdout);
        if (g_full || std::getenv("GW_MODEFLOOR_SWEEP")) {
            for (int k = kmin + 4; k <= kmin + 40; k += 6) {
                bool fits = true;
                (void)neighborRequest(pk.s, k * sp, &fits);
                if (!fits) break;
                std::printf("    gap %d spacings: leak %.1f dB\n", k,
                            neighborLeakDb(pk.s, k * sp, static_cast<uint8_t>(idx), 4, R));
            }
        }
        if (part == FloorPart::Bound24 || part == FloorPart::BoundSteps) {
            if (has_controls && part == FloorPart::Bound24) boundaryPoint(pk.s, pk.m, pk.r, kmin, np.i_over_s_db, 24.0);
            if (has_controls && part == FloorPart::BoundSteps)
                for (double up : {12.0, 18.0}) boundaryPoint(pk.s, pk.m, pk.r, kmin, np.i_over_s_db, up);
            continue;
        }
        check(np.planned, std::string(pk.name) + ": the plan accepts the floor's gap");
        // The gate stays 0.1 dB. The interference is what lands inside A's occupied band
        // (the receiver's subcarriers), through A's receive filter, including the neighbor's own
        // transmitted skirt, which the rule counts.
        check(cost <= 0.1, pk.s.name + ", " + pk.name + ": the neighbor at the floor's minimum gap costs at most 0.1 dB");
        {
            // The same claim through the decoder (the figure above is computed from the leak).
            const size_t nf = (pk.m == Modulation::QPSK ? 4000 : 900) * (g_full ? 2 : 1);   // tenths of a second: 1300 codewords or more
            const int nseeds = std::getenv("GW_MODEFLOOR_SEEDS") ? std::atoi(std::getenv("GW_MODEFLOOR_SEEDS")) : 1;
            DecodeCost dc;
            double sum_alone = 0.0, sum_with = 0.0;
            size_t measured_seeds = 0;
            for (int sd = 0; sd < nseeds; ++sd) {
                g_seed = static_cast<uint32_t>(sd);
                const DecodeCost d1 = decodeCost(pk.s, pk.m, pk.r, kmin, nf);
                if (sd == 0) dc = d1;
                if (nseeds > 1)
                    std::printf("    seed %d: %zu codewords; alone at %.2f dB lost %.0f, alone at +0.1 dB lost %.0f; with the neighbor at +0.1 dB lost %.0f%c",
                                sd, d1.codewords, d1.th, d1.bad_alone, d1.bad_alone_up, d1.bad_with, 10);
                if (d1.planned && d1.measurable) { sum_alone += d1.bad_alone; sum_with += d1.bad_with; ++measured_seeds; }
            }
            g_seed = 0;
            std::printf("    decode: %zu codewords; alone at %.2f dB (first 0.5 dB step at which it loses at least 1 %%) lost %.0f; with the neighbor at +0.1 dB lost %.0f%c",
                        dc.codewords, dc.th, dc.bad_alone, dc.bad_with, 10);
            check(dc.planned && dc.codewords >= 400, pk.s.name + ", " + pk.name + ": decode measurement ran enough codewords");
            if (!dc.measurable)
                std::printf("    NOT MEASURED: the receiver alone loses %.0f of %zu codewords at every level tried (no 1 %% crossing%s)%c",
                            dc.bad_alone, dc.codewords, dc.floor_hit ? ": still 1 % or more lost 20 dB above the table's figure, an error floor that no noise level moves" : "", 10);
            // The count of lost codewords is a count: two decodes of nearly the same signal differ by the
            // square root of the count. Measured 2026-12-12 (FFT 256 at 48 kHz, prefix 128, 4096-QAM 9/10,
            // 25 spacings, I/S -79.4 dB, 21 dB under the noise, so a cost of 0.04 dB at most), five seeds of
            // 3040 codewords: alone 48, 66, 57, 47, 51 (sum 269), alone at +0.1 dB 45, 64, 60, 50, 51
            // (sum 270), with the neighbor at +0.1 dB 51, 67, 61, 51, 53 (sum 283): +13 on 270, under one
            // standard deviation of the paired difference. The old gate (with <= alone + 1) failed on seed 0
            // (51 against 48). The gate now allows the count's own spread: 2.5 standard deviations. That
            // pick loses 1.6 % of its codewords at every noise level up to 20 dB above the table's figure, a
            // floor and not a crossing: a neighbor raised until it costs 0.5 dB moved the count from 48 to 52
            // there, so no count could gate it, and decodeCost now reports such a point as not measured.
            auto allowedLoss = [](double alone) { return alone + 1.0 + 2.5 * std::sqrt(alone + 1.0); };
            check(measured_seeds == 0 || sum_with <= allowedLoss(sum_alone),
                  pk.s.name + ", " + pk.name + ": decoded, the neighbor at the floor's minimum gap costs at most 0.1 dB at the 1 % point (within the count's spread)");
            if (has_controls && part == FloorPart::Control && measured_seeds > 0 && np.i_over_s_db > -190.0) {
                // The gate can fail: the same neighbor raised until it alone costs 0.5 dB (I/N = 10^0.05 - 1
                // at the 1 % point) must lose more codewords than the spread allows.
                const double boost = 10.0 * std::log10(std::pow(10.0, 0.05) - 1.0) - (np.i_over_s_db + dc.th);
                double bad_boost = 0.0, bad_ref = 0.0;
                for (int sd = 0; sd < nseeds; ++sd) {
                    g_seed = static_cast<uint32_t>(sd);
                    const DecodeCost cb5 = decodeCost(pk.s, pk.m, pk.r, kmin, nf, boost);
                    if (cb5.planned && cb5.measurable) { bad_boost += cb5.bad_with; bad_ref += cb5.bad_alone; }
                }
                g_seed = 0;
                std::printf("    control, neighbor %.1f dB stronger (a cost of 0.5 dB): lost %.0f (alone %.0f, the gate allows %.0f)%c",
                            boost, bad_boost, bad_ref, allowedLoss(bad_ref), 10);
                check(bad_boost > allowedLoss(bad_ref), "the decode gate fails on a neighbor that costs 0.5 dB (it can fail)");
            }
            if (has_controls && part == FloorPart::Bounds) {
                // Control: the same neighbor 50 dB stronger must show up in the decode.
                const DecodeCost ct = decodeCost(pk.s, pk.m, pk.r, kmin, nf, 50.0);
                std::printf("    control, neighbor 50 dB stronger: lost %.0f of %zu (alone %.0f)%c", ct.bad_with, ct.codewords, ct.bad_alone, 10);
                check(ct.bad_with > ct.bad_alone + 3.0, "the decode measurement sees a neighbor 50 dB stronger (it can fail)");
                // The boundary: the measured I/S at the minimum gap sits np.i_over_s_db under the signal,
                // the rule at -R; the neighbor raised by the slack plus a stated step must show.
                // The boundary itself is in the sections modefloorbound24 (checked) and
                // modefloorboundsteps (12 and 18 dB, printed).
            }
        }
    }
}

// Unlike neighbors. The victim is the carrier of the engine's two-carrier case (FFT 256 at 48 kHz,
// prefix 64, 256-QAM 2/3, floor 37.3 dB); beside it a neighbor of another numerology or mode, its
// grid offset by a fraction of the victim's spacing and its symbol timing offset by half a symbol,
// at the smallest whole-spacing gap the rule accepts for that very neighbor (its own numerology,
// center, and transmit filter built to the floor plus the headroom). The interference measured in
// the victim's occupied band against the rule's limit, -R.
struct UnlikeNb {
    const char* name;
    size_t fft; size_t cp; int half; Modulation m; FECRate r;
    double grid;       // fraction of the victim's spacing added to the gap
    size_t delay;      // device samples
};

// Smallest gap (whole victim spacings, plus `grid`) the rule accepts beside `sb`; -1 when none fits.
int unlikeMinGap(const NeighborSetup& s, const NeighborSetup& sb, double R, double grid, NeighborGapCheck* got = nullptr) {
    const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
    const double spb = static_cast<double>(sb.fo) / sb.ofdm.fft_size;
    const double hb = nearEdgeHz(s.ofdm, !g_nb_below), hbb = nearEdgeHz(sb.ofdm, g_nb_below);
    for (int k = 0; k < 400; ++k) {
        const double gap = (k + grid) * sp;
        const double fcB = s.fcA + (g_nb_below ? -1.0 : 1.0) * (hb + hbb + gap);
        if (fcB + hbb + 1.5 * spb >= 0.5 * static_cast<double>(s.fd)) return -1;
        Case ca; ca.fd = s.fd; ca.fo = s.fo; ca.ofdm = s.ofdm; ca.fc = s.fcA;
        Case cb; cb.fd = sb.fd; cb.fo = sb.fo; cb.ofdm = sb.ofdm; cb.fc = fcB;
        ChannelFilterRequest q = requestOf(ca, false);
        q.foreign_edge_hz = hb + gap;
        q.foreign_source = StopEdgeSource::Neighbor;
        q.subcarrier_spacing_hz = sp;
        q.required_rejection_db = R;
        q.wide_required_rejection_db = requiredWideRejectionDb(0.0);
        q.image_required_rejection_db = R;
        NeighborTx t;
        t.request = requestOf(cb, false);
        t.request.foreign_edge_hz = hbb + gap;   // from the neighbor's center to the victim's near edge
        t.request.foreign_source = StopEdgeSource::Neighbor;
        t.request.required_rejection_db = R;
        t.request.wide_required_rejection_db = requiredWideRejectionDb(0.0);
        t.request.image_required_rejection_db = R;
        t.request.subcarrier_spacing_hz = spb;
        t.request.tx_image_required_rejection_db = R + static_cast<double>(channelizer::kTxImageHeadroomDb);
        t.spacing_hz = spb;
        const NeighborGapCheck g = checkNeighborGap(q, sp, &t);
        if (g.ok) { if (got) *got = g; return k; }
    }
    return -1;
}

// The neighbor's transmitted power inside the victim's occupied band against the victim's own power
// there, dB, both read from the device-rate transmit signals (no receive filter): what the rule's
// skirt and image terms stand for.
double unlikeTxLeakDb(const NeighborSetup& s, const NeighborSetup& sb, double gap_hz, uint8_t mode, int mode_b,
                      double tx_floor_db) {
    // The bursts are plain OFDM: the leak does not depend on a link mode.
    (void)mode; (void)mode_b;
    Case ca;
    ca.fd = s.fd; ca.fo = s.fo; ca.ofdm = s.ofdm; ca.fc = s.fcA;
    const double hb = nearEdgeHz(s.ofdm, !g_nb_below), hbb = nearEdgeHz(sb.ofdm, g_nb_below);
    const double fcB = s.fcA + (g_nb_below ? -1.0 : 1.0) * (hb + hbb + gap_hz);
    Case cb = ca; cb.fc = fcB; cb.ofdm = sb.ofdm;
    const double half_band = occupiedBandEdgesHz(s.ofdm).high_hz;
    const std::vector<float> a = txDevice(ca, s.ofdm, 6, 21, true, s.fcA);
    const std::vector<float> b = txDevice(cb, sb.ofdm, 6, 22, true, fcB, nullptr, tx_floor_db);
    const size_t nfft = 8192;
    const std::vector<double> pa = welchPsd(a, nfft), pb = welchPsd(b, nfft);
    double ea = 0.0, eb = 0.0;
    for (size_t k = 0; k <= nfft / 2; ++k) {
        const double f = static_cast<double>(k) * static_cast<double>(s.fd) / static_cast<double>(nfft);
        if (std::fabs(f - s.fcA) <= half_band) { ea += pa[k]; eb += pb[k]; }
    }
    return (ea > 0.0 && eb > 0.0) ? 10.0 * std::log10(eb / ea) : -200.0;
}

void testUnlike() {
    std::printf("=== 9d: unlike neighbors: leakage against the rule ===\n");
    NeighborSetup s;
    s.name = "FFT 256 at 48 kHz CP 64";
    s.fd = 48000; s.fo = 48000;
    s.ofdm = symmetricOfdm(256, 48000, 13, 64);
    s.fcA = 5500.0;
    const double sp = 48000.0 / 256.0;
    const size_t sym = 320;
    const UnlikeNb nbs[] = {
        {"equal, grid 0, delay 37 (the old measurement)", 256, 64, 13, Modulation::QAM64, FECRate::Rate_3_4, 0.0, 37},
        {"equal, grid 0, half a symbol", 256, 64, 13, Modulation::QAM64, FECRate::Rate_3_4, 0.0, sym / 2},
        {"equal, grid +1/2, delay 37", 256, 64, 13, Modulation::QAM64, FECRate::Rate_3_4, 0.5, 37},
        {"equal, grid +1/2, half a symbol", 256, 64, 13, Modulation::QAM64, FECRate::Rate_3_4, 0.5, sym / 2},
        {"FFT 128 CP 32 (spacing 375), grid +1/2, half a symbol", 128, 32, 6, Modulation::QAM64, FECRate::Rate_3_4, 0.5, sym / 2},
        {"FFT 512 CP 128 (spacing 93.75), grid +1/2, half a symbol", 512, 128, 26, Modulation::QAM64, FECRate::Rate_3_4, 0.5, sym / 2},
        {"FFT 128 CP 32, grid 0, delay 37", 128, 32, 6, Modulation::QAM64, FECRate::Rate_3_4, 0.0, 37},
        {"FFT 128 CP 32, grid +1/4, delay 80", 128, 32, 6, Modulation::QAM64, FECRate::Rate_3_4, 0.25, 80},
        {"FFT 128 CP 16, grid +1/2, delay 80", 128, 16, 6, Modulation::QAM64, FECRate::Rate_3_4, 0.5, 80},
        {"FFT 128 CP 16, grid 0, delay 0", 128, 16, 6, Modulation::QAM64, FECRate::Rate_3_4, 0.0, 0},
        {"FFT 1024 CP 256, grid +1/4, delay 117", 1024, 256, 52, Modulation::QAM64, FECRate::Rate_3_4, 0.25, 117},
    };
    const char* only = std::getenv("GW_UNLIKE_ONLY");
    const int only_geo = std::getenv("GW_UNLIKE_GEO") ? std::atoi(std::getenv("GW_UNLIKE_GEO")) : -1;
    const double boost = std::getenv("GW_UNLIKE_BOOST") ? std::atof(std::getenv("GW_UNLIKE_BOOST")) : 0.0;
    auto mk = [](int geo, size_t fft, size_t cp, int half) {
        if (geo < 2) return symmetricOfdm(fft, 48000, half, static_cast<uint32_t>(cp));
        OFDMParams o;   // the engine's carriers: a 5 kHz target band, DC null as the default has it
        o.fft_size = static_cast<uint16_t>(fft);
        o.sample_rate = 48000;
        o.target_bw_hz = 5000.f;
        o.cp_samples = static_cast<uint32_t>(cp);
        return o;
    };
    struct VM { Modulation m; FECRate r; const char* name; };
    const VM vms[] = {{Modulation::QAM256, FECRate::Rate_2_3, "256-QAM 2/3"},
                      {Modulation::QAM1024, FECRate::Rate_8_9, "1024-QAM 8/9"},
                      {Modulation::QAM4096, FECRate::Rate_9_10, "4096-QAM 9/10"}};
    for (const VM& vm : vms)
    for (int geo = 0; geo < 3; ++geo) {
      const int idx = modeIndexOf(vm.m, vm.r);
      const double R = requiredRejectionDb(idx, std::nan(""), false);
      if (only_geo >= 0 && geo != only_geo) continue;
      // The default run measures the engine's own band layout and the two modes the engine case uses and
      // the next one up; the full run all three placements and the 4096-QAM victim.
      if (!g_full && only_geo < 0 && (geo < 2 || vm.m == Modulation::QAM4096)) continue;
      // geo 0: the neighbor above a victim at 5.5 kHz; geo 1: a symmetric pair at the engine's centers, the
      // victim at 17.32 kHz with the neighbor below it; geo 2: the same with the engine's own band layout.
      s.fcA = geo == 0 ? 5500.0 : 17320.0;
      g_nb_below = geo >= 1;
      s.ofdm = mk(geo, 256, 64, 13);
      std::printf("  victim at %.0f Hz, neighbor %s\n", s.fcA, g_nb_below ? "below" : "above");
      for (const UnlikeNb& u : nbs) {
        if (only && std::string(u.name).find(only) == std::string::npos) continue;
        NeighborSetup sb = s;
        sb.ofdm = mk(geo, u.fft, u.cp, u.half);
        NeighborGapCheck g;
        const int k = unlikeMinGap(s, sb, R, u.grid, &g);
        if (k < 0) { std::printf("  %s: no accepted gap\n", u.name); continue; }
        const double gap = (k + u.grid) * sp;
        const double leak = neighborLeakDb(s, gap, static_cast<uint8_t>(idx), 6, R, &sb,
                                           modeIndexOf(u.m, u.r), u.delay, boost,
                                           R + static_cast<double>(channelizer::kTxImageHeadroomDb));
        std::printf("  %s: accepted from %d spacings (+%.2f), I/S %.1f dB against the limit -%.1f dB: slack %.1f dB\n",
                    u.name, k, u.grid, leak, R, -leak - R);
        std::printf("      rule: combined %.1f dB = rx %.1f (relief %.1f), skirt %.1f, image %.1f\n", g.combined_db, g.rx_db,
                    g.relief_db, g.skirt_db, g.image_db);
        if (std::getenv("GW_UNLIKE_DIAG"))
            std::printf("      transmit only (no receive filter): %.1f dB; rule skirt+image %.1f dB\n",
                        unlikeTxLeakDb(s, sb, gap, static_cast<uint8_t>(idx), modeIndexOf(u.m, u.r),
                                       R + static_cast<double>(channelizer::kTxImageHeadroomDb)),
                        10.0 * std::log10(std::pow(10.0, g.skirt_db / 10.0)));
        std::fflush(stdout);
        // Measured 2026-11-30 over these neighbors at the smallest gap the rule accepts for each: slack
        // 3.4 dB at the least (256-QAM 2/3 victim, a neighbor of FFT 128 with prefix 32: the rule's
        // wide-floor minimum of 20 dB binds there, not the relief), 13 dB at the least for the 1024-QAM
        // 8/9 victim. After the receive leftover was weighed tone by tone the 1024-QAM and 4096-QAM
        // victims beside FFT 128 neighbors measured -2.1 to -5.6 dB: the neighbor's transmit filter in the
        // rule carried the victim's receive image floor (48.1 dB), which lengthened it to 19 taps where the
        // neighbor's own 64-QAM transmit side needs 17, and its skirt was modeled 4 to 6 dB too low.
        // With the receive floors cleared from the neighbor's transmit-only plan the least slack of the 99
        // points is 2.5 dB (4096-QAM victim, FFT 128 prefix 32 neighbor, grid +1/4: gap 37 spacings,
        // before 36) and 2.7 dB for the 1024-QAM victim (FFT 128 prefix 16, grid 0: gap 35, before 34).
        // The gate is 2 dB: the rule's own limit is at 0 dB slack.
        if (leak > -190.0)
            check(-leak - R >= 2.0, std::string(vm.name) + " victim, " + u.name + ": the measured interference is at least 2 dB inside the rule's limit");
      }
    }
    g_nb_below = false;
}

// The carrier's own transmit filter against its mixing image (FFT 256 at 48 kHz, a real route centered at
// 6 kHz): for each prefix, the image rejection the plan reaches and the span it takes at the floor a
// neighbor asks, and the image rejection a forced shorter filter would give (the transmit filter's spectrum
// measured, not modeled). Printed; the gates are in testModeFloor's gap table.
void testMixImage() {
    std::printf("=== 9e: the transmit filter and the mixing image at 6 kHz ===\n");
    const NeighborSetup base = nbA();
    for (size_t cp : {32, 64}) {
        const NeighborSetup ns = withCp(base, cp);
        Case c; c.fd = ns.fd; c.fo = ns.fo; c.ofdm = ns.ofdm; c.fc = ns.fcA;
        for (double floor_db : {22.6, 35.2, 51.1}) {
            ChannelFilterRequest q = requestOf(c, false);
            q.tx_image_required_rejection_db = floor_db;
            const ChannelFilterPlan p = planChannelFilters(q);
            std::printf("  CP %zu, floor %.1f dB: ", cp, floor_db);
            if (!p.ok) { std::printf("refused: %.200s\n", p.refusal.c_str()); continue; }
            std::printf("plan takes %zu transmit taps (span %.1f of budget %.1f), image %.1f dB\n", p.tx.taps.size(), p.tx_span,
                        p.span_budget, p.tx_image_rejection_db);
            // A stated floor under 30 dB is raised to the standard 30 dB (the image of a real-IF carrier
            // lands in spectrum nobody planned); a stated floor the span budget cannot reach is said so.
            bool shortfall_note = false;
            for (const std::string& n : p.notes)
                if (n.find("The transmit filter removes") != std::string::npos) shortfall_note = true;
            check(shortfall_note == !p.tx_floor_met,
                  "CP " + std::to_string(cp) + ", floor " + std::to_string(floor_db) + " dB: the plan names a transmit floor it did not reach, and only then");
            if (floor_db < 30.0)
                check(p.tx_image_rejection_db <= -30.0 + 1e-6 && p.tx_floor_met,
                      "CP " + std::to_string(cp) + ": a stated floor of " + std::to_string(floor_db) +
                          " dB is raised to 30 dB (the image is " + std::to_string(p.tx_image_rejection_db) + " dB)");
            else if (!p.tx_floor_met)
                std::printf("      (the span budget stops it short of %.1f dB)\n", floor_db);
            for (size_t n : {5, 7, 9, 11, 13, 15, 17, 19, 21, 23}) {
                ChannelFilterRequest f = q;
                f.forced_tx_taps = n;
                const ChannelFilterPlan pf = planChannelFilters(f);
                if (pf.ok) std::printf("      forced %2zu taps: image %.1f dB, span %.1f\n", n, pf.tx_image_rejection_db, pf.tx_span);
                // A forced length is judged against the floor like a planned one: it is never
                // lengthened, so a floor above what it measures is not met, and the plan says
                // the length was set by hand. Under the standard 30 dB nothing is asked.
                if (pf.ok && floor_db >= 30.0) {
                    bool hand_note = false;
                    for (const std::string& note : pf.notes)
                        if (note.find("set by hand") != std::string::npos) hand_note = true;
                    const std::string tag = "CP " + std::to_string(cp) + ", floor " + std::to_string(floor_db) +
                                            " dB, forced " + std::to_string(n) + " taps";
                    check(hand_note == !pf.tx_floor_met, tag + ": the plan names a forced length that missed the floor, and only then");
                    if (pf.tx_image_rejection_db > -floor_db + 1e-6)
                        check(!pf.tx_floor_met, tag + ": a forced filter that measures under the floor reports it unmet (" +
                                                    std::to_string(pf.tx_image_rejection_db) + " dB)");
                    if (n == p.tx.taps.size() && p.tx_floor_met)
                        check(pf.tx_floor_met, tag + ": the length the plan chose, forced, meets the floor it met unforced");
                }
            }
        }
    }
}

// The rule's receive leftover, skirt, and image against the measured in-band interference at the smallest gap
// the rule accepts, over numerologies: FFT 64, 128, 256; prefix N/8, N/4, N/2; device rate 48 kHz over an OFDM
// rate of 48, 24, and 12 kHz (M = 1, 2, 4). The victim and the neighbor have the same numerology and the same
// mode; the neighbor's transmit filter is built to the image floor the victim's mode asks (R + kTxImageHeadroomDb).
// Gate: the rule's combined figure is at or above the measured one (the model is an upper bound at the gap it
// accepts); the printed `margin` is the rule minus the measurement, dB.
void testRxCalibration() {
    std::printf("=== 9f: the rule against the measured interference at its smallest accepted gap ===\n");
    struct V { const char* name; Modulation m; FECRate r; };
    const V vs[] = {{"QPSK 1/2", Modulation::QPSK, FECRate::Rate_1_2}, {"1024-QAM 8/9", Modulation::QAM1024, FECRate::Rate_8_9}};
    const double worst_allowed = 0.0;
    double worst = -1000.0, best = 1000.0;
    for (const uint32_t fo : {48000u, 24000u, 12000u}) {
        for (const size_t fft : {size_t(64), size_t(128), size_t(256)}) {
            for (const size_t cpdiv : {size_t(8), size_t(4), size_t(2)}) {
                if (const char* only = std::getenv("GW_CALIB_ONLY")) {
                    unsigned of = 0, oc = 0, om = 0;
                    if (std::sscanf(only, "%u:%u:%u", &of, &oc, &om) == 3 && (of != fft || oc != cpdiv || om != 48000u / fo)) continue;
                } else if (!g_full && !(fft == 128 && cpdiv == 8) && !(fft == 256 && cpdiv == 4 && fo != 24000u)) continue;
                NeighborSetup s;
                s.fd = 48000; s.fo = fo;
                s.ofdm = symmetricOfdm(fft, fo, std::max(10, static_cast<int>(fft * 14 / 256)), static_cast<uint32_t>(fft / cpdiv));
                s.fcA = std::max(fo == 48000u ? 6000.0 : fo == 24000u ? 7500.0 : 9000.0,
                                 1.5 * occupiedBandEdgesHz(s.ofdm).high_hz + 500.0);
                const double sp = static_cast<double>(fo) / static_cast<double>(fft);
                for (const V& v : vs) {
                    const int iv = modeIndexOf(v.m, v.r);
                    const double R = requiredRejectionDb(iv, std::nan(""), false);
                    const double floor_db = R + static_cast<double>(channelizer::kTxImageHeadroomDb);
                    int kmin = -1;
                    NeighborGapCheck gk;
                    for (int k = 0; k < 600 && kmin < 0; ++k) {
                        bool fits = true;
                        ChannelFilterRequest q = neighborRequest(s, k * sp, &fits);
                        if (!fits) break;
                        q.required_rejection_db = R;
                        q.wide_required_rejection_db = requiredWideRejectionDb(0.0);
                        q.image_required_rejection_db = R;
                        Case cb; cb.fd = s.fd; cb.fo = s.fo; cb.ofdm = s.ofdm;
                        cb.fc = s.fcA + 2.0 * occupiedBandEdgesHz(s.ofdm).high_hz + k * sp;
                        NeighborTx nb;
                        nb.request = requestOf(cb, false);
                        nb.request.tx_image_required_rejection_db = floor_db;
                        nb.request.subcarrier_spacing_hz = sp;
                        nb.spacing_hz = sp;
                        gk = checkNeighborGap(q, sp, &nb);
                        if (gk.ok) kmin = k;
                    }
                    char tag[160];
                    std::snprintf(tag, sizeof tag, "FFT %zu, prefix %zu, M=%u, %s", fft, fft / cpdiv, 48000u / fo, v.name);
                    if (kmin < 0) { std::printf("  %s: no gap below the device Nyquist frequency\n", tag); continue; }
                    // The accepted gap and the ones just inside it, where the receive leftover, the skirt, or the image
                    // sets the limit: every gap whose rule figure lies within 6 dB of the limit is held to the measurement.
                    for (int k = std::max(0, kmin - 8); k <= kmin; k += 2) {
                        bool fits = true;
                        ChannelFilterRequest q = neighborRequest(s, k * sp, &fits);
                        q.required_rejection_db = R;
                        q.wide_required_rejection_db = requiredWideRejectionDb(0.0);
                        q.image_required_rejection_db = R;
                        Case cb; cb.fd = s.fd; cb.fo = s.fo; cb.ofdm = s.ofdm;
                        cb.fc = s.fcA + 2.0 * occupiedBandEdgesHz(s.ofdm).high_hz + k * sp;
                        NeighborTx nb;
                        nb.request = requestOf(cb, false);
                        nb.request.tx_image_required_rejection_db = floor_db;
                        nb.request.subcarrier_spacing_hz = sp;
                        nb.spacing_hz = sp;
                        const NeighborGapCheck g = checkNeighborGap(q, sp, &nb);
                        if (!(g.combined_db < 0.0) || std::fabs(g.combined_db + R) > 6.0) continue;
                        double meas = 0.0;
                        try {
                            meas = neighborLeakDb(s, k * sp, static_cast<uint8_t>(iv), 6, R, nullptr, iv, 37, 0.0, floor_db);
                        } catch (const std::exception& e) {
                            std::printf("  %s: not measurable (%.100s)\n", tag, e.what());
                            break;
                        }
                        const double margin = g.combined_db - meas;
                        if (std::getenv("GW_CALIB_ONLY") && k == kmin) {
                            leakSpectrum(s, k, static_cast<uint8_t>(iv), 6, R);
                            ChannelFilterPlan ptx;
                            const std::vector<float> bb = txDevice(cb, s.ofdm, 16, 22, true, cb.fc, &ptx, floor_db);
                            const double hbs = occupiedBandEdgesHz(s.ofdm).high_hz;
                            bool fits2 = true;
                            std::printf("    transmitted skirt at %d spacings (%zu tx taps, built to %.1f dB): measured %.1f dB, rule (own numerology, 30 dB) %.1f dB, "
                                        "rule for this neighbor %.1f dB\n", k,
                                        ptx.tx.taps.size(), floor_db, measuredSkirtDb(welchPsd(bb, 8192), 8192, s.fd, cb.fc, hbs, k * sp),
                                        neighborSkirtDb(neighborRequest(s, k * sp, &fits2), sp), g.skirt_db);
                        }
                        worst = std::max(worst, -margin);
                        best = std::min(best, -margin);
                        std::printf("  %s: gap %d%s; rule rx %.1f skirt %.1f image %.1f combined %.1f (limit -%.1f); measured %.1f; margin %.1f dB\n",
                                    tag, k, k == kmin ? " (accepted)" : "", g.rx_db, g.skirt_db, g.image_db, g.combined_db, R, meas, margin);
                        check(-margin <= worst_allowed, std::string(tag) + " at " + std::to_string(k) + " spacings: the rule's combined figure is at or above the measured interference");
                    }
                }
            }
        }
    }
    std::printf("  rule minus measurement over all points: smallest %.1f dB, largest %.1f dB\n", -worst, -best);
}

// Mixed modes: a victim at one mode beside a neighbor at another (OFDM 12 kHz, FFT 128, CP 16, 48 kHz
// device, equal levels). The neighbor's transmit filter is built to the image floor the victim's mode
// asks of it (the victim's required rejection plus kTxImageHeadroomDb); the control builds it to the
// plain 30 dB. The gap is the smallest the rule accepts with the neighbor stated. Codewords lost
// alone against with the neighbor, the gate of decodeCost.
// One of the two pairs.
void mixedPair(int pair) {
    std::printf("=== 9c: mixed modes beside each other ===\n");
    NeighborSetup s;
    s.name = "FFT 128 at 12 kHz, M=4 CP 16";
    s.fd = 48000; s.fo = 12000;
    s.ofdm = symmetricOfdm(128, 12000, 14, 16);
    s.fcA = 9000.0;
    const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
    struct Pair { const char* name; Modulation mv; FECRate rv; Modulation mn; FECRate rn; };
    const Pair pairs[] = {{"1024-QAM 8/9 beside QPSK 1/2", Modulation::QAM1024, FECRate::Rate_8_9, Modulation::QPSK, FECRate::Rate_1_2},
                          {"QPSK 1/2 beside 1024-QAM 8/9", Modulation::QPSK, FECRate::Rate_1_2, Modulation::QAM1024, FECRate::Rate_8_9}};
    for (const Pair& pr : pairs) {
        if (&pr != pairs + pair) continue;
        const int iv = modeIndexOf(pr.mv, pr.rv), in = modeIndexOf(pr.mn, pr.rn);
        const double R = requiredRejectionDb(iv, std::nan(""), false);
        const double floor_db = R + static_cast<double>(channelizer::kTxImageHeadroomDb);
        int kmin = -1;
        for (int k = 0; k < 400 && kmin < 0; ++k) {
            bool fits = true;
            ChannelFilterRequest q = neighborRequest(s, k * sp, &fits);
            if (!fits) break;
            q.required_rejection_db = R;
            q.wide_required_rejection_db = requiredWideRejectionDb(0.0);
            q.image_required_rejection_db = R;
            Case cb; cb.fd = s.fd; cb.fo = s.fo; cb.ofdm = s.ofdm;
            cb.fc = s.fcA + 2.0 * occupiedBandEdgesHz(s.ofdm).high_hz + k * sp;
            NeighborTx nb;
            nb.request = requestOf(cb, false);
            nb.request.tx_image_required_rejection_db = floor_db;
            nb.request.subcarrier_spacing_hz = sp;
            nb.spacing_hz = sp;
            if (checkNeighborGap(q, sp, &nb).ok) kmin = k;
        }
        if (kmin < 0) { std::printf("  %s: no gap below the device Nyquist frequency\n", pr.name); continue; }
        if (const char* ek = std::getenv("GW_MIXED_K")) kmin = std::atoi(ek);
        const size_t nf = pr.mv == Modulation::QPSK ? 5000 : 1700;   // tenths of a second: 960 codewords or more
        const int nseeds = std::getenv("GW_MIXED_SEEDS") ? std::atoi(std::getenv("GW_MIXED_SEEDS")) : 1;
        DecodeCost with_floor, plain;
        for (int sd = 0; sd < nseeds; ++sd) {
            g_seed = static_cast<uint32_t>(sd);
            with_floor = decodeCost(s, pr.mv, pr.rv, kmin, nf, 0.0, in, floor_db);
            plain = decodeCost(s, pr.mv, pr.rv, kmin, nf, 0.0, in, 0.0);
            if (nseeds > 1)
                std::printf("    seed %d: alone at %.2f dB lost %.0f of %zu; with the neighbor (floor build) %.0f, (30 dB build) %.0f%c",
                            sd, with_floor.th, with_floor.bad_alone, with_floor.codewords, with_floor.bad_with, plain.bad_with, 10);
        }
        g_seed = 0;
        {
            // The interference itself at that gap, against the rule's limit (the rule's own sum for this pair).
            const double leak = neighborLeakDb(s, kmin * sp, static_cast<uint8_t>(iv), 6, R, nullptr, in, 37, 0.0, floor_db);
            std::printf("    measured I/S %.1f dB against the limit -%.1f dB (slack %.1f dB)\n", leak, R, -leak - R);
            check(-leak - R >= 2.0, std::string(pr.name) + ": the measured interference is at least 2 dB inside the rule's limit");
            if (std::getenv("GW_GAPDIAG")) {
                bool fits = true;
                ChannelFilterRequest q = neighborRequest(s, kmin * sp, &fits);
                q.required_rejection_db = R;
                q.wide_required_rejection_db = requiredWideRejectionDb(0.0);
                q.image_required_rejection_db = R;
                Case cb; cb.fd = s.fd; cb.fo = s.fo; cb.ofdm = s.ofdm;
                cb.fc = s.fcA + 2.0 * occupiedBandEdgesHz(s.ofdm).high_hz + kmin * sp;
                NeighborTx nb;
                nb.request = requestOf(cb, false);
                nb.request.tx_image_required_rejection_db = floor_db;
                nb.request.subcarrier_spacing_hz = sp;
                nb.spacing_hz = sp;
                const NeighborGapCheck g = checkNeighborGap(q, sp, &nb);
                std::printf("    rule at k=%d: relief %.1f rx %.1f skirt %.1f image %.1f combined %.1f (rx taps %zu, foreign rejection %.1f)\n",
                            kmin, g.relief_db, g.rx_db, g.skirt_db, g.image_db, g.combined_db, g.plan.rx_narrow.taps.size(),
                            g.plan.rx_foreign_rejection_db);
                {
                    const double hbo = occupiedBandEdgesHz(s.ofdm).high_hz;
                    std::printf("    rx gain: edge %.1f Hz, pass edge %.1f, occupied half band %.1f; mean over [edge, edge + 2 pass] %.1f dB, "
                                "over [edge, edge + 2 occupied] %.1f dB, over the middle half %.1f dB\n",
                                q.foreign_edge_hz, q.pass_edge_hz, hbo,
                                static_cast<double>(iqFilterMeanGainDb(g.plan.rx_narrow, static_cast<float>(q.foreign_edge_hz),
                                                                       static_cast<float>(q.foreign_edge_hz + 2.0 * q.pass_edge_hz))),
                                static_cast<double>(iqFilterMeanGainDb(g.plan.rx_narrow, static_cast<float>(q.foreign_edge_hz),
                                                                       static_cast<float>(q.foreign_edge_hz + 2.0 * hbo))),
                                static_cast<double>(iqFilterMeanGainDb(g.plan.rx_narrow, static_cast<float>(q.foreign_edge_hz + 0.5 * hbo),
                                                                       static_cast<float>(q.foreign_edge_hz + 1.5 * hbo))));
                }
                if (std::getenv("GW_GAPSWEEP"))
                    for (int k = kmin - 30; k <= kmin + 30; k += 6) {
                        ChannelFilterRequest qk = neighborRequest(s, k * sp, &fits);
                        qk.required_rejection_db = R;
                        qk.wide_required_rejection_db = requiredWideRejectionDb(0.0);
                        qk.image_required_rejection_db = R;
                        Case cbk = cb;
                        cbk.fc = s.fcA + 2.0 * occupiedBandEdgesHz(s.ofdm).high_hz + k * sp;
                        NeighborTx nk = nb;
                        nk.request = requestOf(cbk, false);
                        nk.request.tx_image_required_rejection_db = floor_db;
                        nk.request.subcarrier_spacing_hz = sp;
                        const NeighborGapCheck gk = checkNeighborGap(qk, sp, &nk);
                        const double m = neighborLeakDb(s, k * sp, static_cast<uint8_t>(iv), 6, R, nullptr, in, 37, 0.0, floor_db);
                        std::printf("      k=%d: rule combined %.1f (rx %.1f relief %.1f skirt %.1f), measured %.1f, measured - rule %.1f\n", k,
                                    gk.combined_db, gk.rx_db, gk.relief_db, gk.skirt_db, m, m - gk.combined_db);
                    }
                leakSpectrum(s, kmin, static_cast<uint8_t>(iv), 6, R);
            }
        }
        std::printf("  %s, gap %d spacings (%.1f Hz): %zu codewords; alone at %.2f dB lost %.0f; neighbor tx image floor %.1f dB: lost %.0f; "
                    "neighbor tx image floor 30 dB (control): lost %.0f%c",
                    pr.name, kmin, kmin * sp, with_floor.codewords, with_floor.th, with_floor.bad_alone, floor_db,
                    with_floor.bad_with, plain.bad_with, 10);
        check(with_floor.planned && with_floor.codewords >= 400, std::string(pr.name) + ": mixed decode ran enough codewords");
        // The longer transmit filter is not the cause of any loss: both builds lose as many codewords but for
        // chance. About forty of 1449 are lost at this point (1024-QAM beside QPSK), not always the same ones,
        // because the receiver chooses its interpolator at each preamble (39 against 39, 45 against 48, and 46
        // against 35 over two noise draws and two receivers). Two deviations of the difference are 18, which is
        // what 0.1 dB costs here.
        check(with_floor.bad_with <= plain.bad_with + 2.0 * std::sqrt(with_floor.bad_with + plain.bad_with + 1.0),
              std::string(pr.name) + ": a neighbor built to its image floor costs no more than one built to 30 dB, within chance (decode)");
        if (pr.mv == Modulation::QPSK)
            check(!with_floor.measurable || with_floor.bad_with <= with_floor.bad_alone + 1.0,
                  std::string(pr.name) + ": at the smallest accepted gap the neighbor costs at most 0.1 dB (decode)");
    }
}

void testMixedModes() { mixedPair(0); }
void testMixedModesSwapped() { mixedPair(1); }

// ---------------------------------------------------------------------------
// Acquisition next to a neighbor, through the wide filter
// ---------------------------------------------------------------------------

// Baseband of the receive channelizer started wide (the filter used while the
// receiver searches), padded the way rxDecode pads.
ComplexBuf rxBasebandWide(const Case& c, const CarrierLinkConfig& cfg, const std::vector<float>& dev,
                          const ChannelFilterPlan& rxplan, double center_hz, bool agc_on = true) {
    RxChannelizerConfig rc = rxCfg(onCarrier(c, cfg), rxplan, false);
    rc.center_hz = center_hz;
    if (agc_on) rc.agc = ChannelAgcConfig();   // else the gain stays pinned at 0 dB (rxCfg)
    rc.start_wide = true;
    RxChannelizer rx(rc);
    ComplexBuf bb = feedPadded(rx, dev, static_cast<size_t>(5.0 * static_cast<double>(carrierPreambleSamples(cfg)) *
                                                            static_cast<double>(c.fd) / static_cast<double>(c.fo)));
    return bb;
}

// Frames of one burst of the wide-acquisition grid: enough to tune in next to
// the neighbor and then decode.
constexpr size_t kWideFrames = 12;

struct WideTally {
    int trials = 0;
    int locked = 0;          // acquisitions > 0
    int framed = 0;          // at least one frame with every codeword ok
};

struct WideResult {
    bool planned = false;
    std::string refusal;
    double wide_rej_db = 0.0, narrow_rej_db = 0.0;
    double wide_actual_db = 0.0, narrow_actual_db = 0.0;   // at B's real nearest edge
    WideTally alone, with_eq, with_hi, only_eq, only_hi;   // hi = neighbor 10 dB stronger
};

// Carrier A (acquisition range R, offset +0.8 R toward the neighbor) with carrier B
// (range R, offset -0.8 R toward A) `k` spacings above it (nominal gap between the
// occupied band edges). The plan is asked the way validateCarriers() asks: the
// neighbor's edge widened by its range and one spacing nearer. A decodes through the
// wide filter at `esn0_db` (noise added after the filter, the convention of the
// codeword-loss check). Bursts of two frames, `trials` of them.
WideResult widePoint(const NeighborSetup& s, int k, double R, uint8_t mode, double esn0_db, int trials,
                     const ChannelFilterPlan* plan_in = nullptr) {
    WideResult res;
    const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
    bool fits = true;
    ChannelFilterRequest q = neighborRequest(s, k * sp, &fits);
    q.acquisition_range_hz = R;
    q.foreign_edge_hz -= R + sp;
    const ChannelFilterPlan prx = plan_in ? *plan_in : planChannelFilters(q);
    res.planned = fits && prx.ok;
    if (!fits) { res.refusal = "beyond the device Nyquist frequency"; return res; }
    if (!prx.ok) { res.refusal = prx.refusal; return res; }
    res.wide_rej_db = prx.rx_wide_foreign_rejection_db;
    res.narrow_rej_db = prx.rx_foreign_rejection_db;
    {
        // Through the filters actually built, over B's occupied band as it is
        // received (B offset by -0.8 R toward A), 2 x pass edge wide.
        const double e_true = (neighborRequest(s, k * sp, &fits).foreign_edge_hz) - 0.8 * R;
        const double P = prx.pass_edge_hz;
        res.wide_actual_db = iqFilterMeanGainDb(prx.rx_wide, static_cast<float>(e_true), static_cast<float>(e_true + 2.0 * P));
        res.narrow_actual_db = iqFilterMeanGainDb(prx.rx_narrow, static_cast<float>(e_true), static_cast<float>(e_true + 2.0 * P));
    }
    Case ca;
    ca.fd = s.fd; ca.fo = s.fo; ca.ofdm = s.ofdm; ca.fc = s.fcA;
    const double half_band = occupiedBandEdgesHz(s.ofdm).high_hz;
    const double fcB = s.fcA + 2.0 * half_band + k * sp;
    Case cb = ca; cb.fc = fcB;
    CarrierLinkConfig lc = linkCfg(s.ofdm, mode);
    CarrierLinkConfig lr = lc;
    lr.cfo_acquisition_range_hz = R;
    const std::string why = validateCarrierLinkConfig(lr);
    if (!why.empty()) { std::printf("link configuration with the range refused: %s\n", why.c_str()); std::exit(2); }
    auto tally = [&](WideTally& t, const LinkResult& r) {
        ++t.trials;
        if (r.locked) ++t.locked;
        if (r.clean()) ++t.framed;
    };
    for (int t = 0; t < trials; ++t) {
        const uint32_t sa = 500 + 2 * static_cast<uint32_t>(t), sb = 501 + 2 * static_cast<uint32_t>(t);
        const std::vector<float> a = txDevice(ca, lc, kWideFrames, sa, true, s.fcA + 0.8 * R);
        const std::vector<float> b = txDevice(cb, lc, kWideFrames, sb, true, fcB - 0.8 * R);
        std::mt19937 orng(900 + static_cast<uint32_t>(t));
        const size_t off_b = orng() % 4000;
        auto mix = [&](bool with_a, double gb) {
            std::vector<float> sum(a.size() + 4000 + off_b, 0.f);
            for (size_t i = 0; i < sum.size(); ++i) {
                float v = 0.f;
                if (with_a && i < a.size()) v += a[i];
                if (gb > 0.0 && i >= off_b && i - off_b < b.size()) v += static_cast<float>(gb) * b[i - off_b];
                sum[i] = v;
            }
            return sum;
        };
        const ComplexBuf bb_alone = rxBasebandWide(ca, lr, mix(true, 0.0), prx, s.fcA);
        double pw = 0.0;
        const size_t npw = bb_alone.size() * 9 / 10;
        for (size_t i = 0; i < npw; ++i) pw += std::norm(bb_alone[i]);
        pw /= static_cast<double>(npw);
        const double sg = std::sqrt(noiseSigma2(lc, pw, esn0_db) / 2.0);
        auto noisy = [&](ComplexBuf x, uint32_t seed) {
            std::mt19937 rng(seed);
            std::normal_distribution<double> nd(0.0, 1.0);
            for (auto& v : x) v += ComplexSample(static_cast<float>(sg * nd(rng)), static_cast<float>(sg * nd(rng)));
            return x;
        };
        const uint32_t ns = 3000 + static_cast<uint32_t>(t);
        tally(res.alone, decode(lr, noisy(bb_alone, ns), kWideFrames));
        tally(res.with_eq, decode(lr, noisy(rxBasebandWide(ca, lr, mix(true, 1.0), prx, s.fcA), ns), kWideFrames));
        tally(res.with_hi, decode(lr, noisy(rxBasebandWide(ca, lr, mix(true, 3.1623), prx, s.fcA), ns), kWideFrames));
        // A silent: anything the receiver acquires is the neighbor. The gain stays pinned at 0 dB
        // here, with the noise level taken from the wanted carrier at the same gain: the noise is
        // added after the filter, and an AGC working on the filter output alone would lift the
        // neighbor's residual (60 dB of gain is allowed) to the level of a wanted carrier, which
        // the noise ahead of the AGC in a real front end prevents.
        const ComplexBuf bb_alone_pin = rxBasebandWide(ca, lr, mix(true, 0.0), prx, s.fcA, false);
        double pwp = 0.0;
        const size_t npp = bb_alone_pin.size() * 9 / 10;
        for (size_t i = 0; i < npp; ++i) pwp += std::norm(bb_alone_pin[i]);
        pwp /= static_cast<double>(npp);
        const double sgp = std::sqrt(noiseSigma2(lc, pwp, esn0_db) / 2.0);
        auto bonly = [&](double gb, WideTally& tt) {
            ComplexBuf x = rxBasebandWide(ca, lr, mix(false, gb), prx, s.fcA, false);
            std::mt19937 rng(ns);
            std::normal_distribution<double> nd(0.0, 1.0);
            for (auto& v : x) v += ComplexSample(static_cast<float>(sgp * nd(rng)), static_cast<float>(sgp * nd(rng)));
            const LinkResult r = decode(lr, x, kWideFrames);
            ++tt.trials;
            if (r.locked) ++tt.locked;
            if (r.frames >= 1) ++tt.framed;
        };
        bonly(1.0, res.only_eq);
        bonly(3.1623, res.only_hi);
    }
    return res;
}

void printWide(const char* tag, int k, const WideResult& r) {
    if (!r.planned) { std::printf("    %-8s k=%3d  refused: %s\n", tag, k, r.refusal.c_str()); return; }
    auto f = [](const WideTally& t) {
        char buf[48];
        std::snprintf(buf, sizeof(buf), "%d/%d,%d", t.locked, t.trials, t.framed);
        return std::string(buf);
    };
    std::printf("    %-8s k=%3d  planned narrow %.1f wide %.1f, at B narrow %.1f wide %.1f dB | lock,framed: alone %s  B=0dB %s  B=+10dB %s | A silent: B=0dB %s  B=+10dB %s\n",
                tag, k, r.narrow_rej_db, r.wide_rej_db, r.narrow_actual_db, r.wide_actual_db, f(r.alone).c_str(), f(r.with_eq).c_str(),
                f(r.with_hi).c_str(), f(r.only_eq).c_str(), f(r.only_hi).c_str());
    std::fflush(stdout);
}

// Diagnostic (named only): what the receiver locks on when the wanted carrier is silent. One
// point of the wide-acquisition grid (GW_WACQ_K spacings, default 54; GW_WACQ_CP, default 32;
// GW_WACQ_TRIALS, default 20). Per trial: the neighbor 10 dB stronger alone, and the same noise
// with no neighbor at all; the neighbor's power through the wide filter against the noise.
void testWideLockDiag() {
    std::printf("=== wacq: lock with the wanted carrier silent ===\n");
    const int k = std::getenv("GW_WACQ_K") ? std::atoi(std::getenv("GW_WACQ_K")) : 54;
    const size_t cp = std::getenv("GW_WACQ_CP") ? static_cast<size_t>(std::atoi(std::getenv("GW_WACQ_CP"))) : 32;
    const int trials = std::getenv("GW_WACQ_TRIALS") ? std::atoi(std::getenv("GW_WACQ_TRIALS")) : 20;
    const double R = 312.5, esn0 = 2.38 + 3.0;
    NeighborSetup w;
    w.name = "FFT 128 at 24 kHz, M=8";
    w.fd = 192000; w.fo = 24000;
    w.ofdm = symmetricOfdm(128, 24000, 32);
    w.fcA = 60000.0;
    const NeighborSetup s = withCp(w, cp);
    const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
    bool fits = true;
    ChannelFilterRequest q = neighborRequest(s, k * sp, &fits);
    q.acquisition_range_hz = R;
    q.foreign_edge_hz -= R + sp;
    const ChannelFilterPlan prx = planChannelFilters(q);
    if (!fits || !prx.ok) { std::printf("  not planned: %s\n", prx.refusal.c_str()); return; }
    Case ca;
    ca.fd = s.fd; ca.fo = s.fo; ca.ofdm = s.ofdm; ca.fc = s.fcA;
    const double half_band = occupiedBandEdgesHz(s.ofdm).high_hz;
    const double fcB = s.fcA + 2.0 * half_band + k * sp;
    Case cb = ca; cb.fc = fcB;
    CarrierLinkConfig lc = linkCfg(s.ofdm, modeQpsk12());
    lc.cfo_acquisition_range_hz = R;
    int lockB = 0, lockN = 0, lockP = 0, lockNP = 0;
    std::printf("  preamble long symbols %u\n", static_cast<unsigned>(lc.air.preamble_long_syms));
    for (int t = 0; t < trials; ++t) {
        const uint32_t sa = 500 + 2 * static_cast<uint32_t>(t), sb = 501 + 2 * static_cast<uint32_t>(t);
        const std::vector<float> a = txDevice(ca, lc, kWideFrames, sa, true, s.fcA + 0.8 * R);
        const std::vector<float> b = txDevice(cb, lc, kWideFrames, sb, true, fcB - 0.8 * R);
        std::mt19937 orng(900 + static_cast<uint32_t>(t));
        const size_t off_b = orng() % 4000;
        std::vector<float> sumA(a.size() + 4000 + off_b, 0.f), sumB(sumA.size(), 0.f);
        for (size_t i = 0; i < a.size(); ++i) sumA[i] = a[i];
        for (size_t i = 0; i < b.size(); ++i) sumB[i + off_b] = 3.1623f * b[i];
        // pinned: gain 0 dB, noise taken from the wanted carrier at the same gain; agc: the AGC works
        // on the filter output, noise added after it (the neighbor's residual is lifted by up to 60 dB).
        for (int pin = 0; pin < 2; ++pin) {
            const ComplexBuf bbA = rxBasebandWide(ca, lc, sumA, prx, s.fcA, pin == 0);
            const ComplexBuf bbB = rxBasebandWide(ca, lc, sumB, prx, s.fcA, pin == 0);
            double pw = 0.0, pb = 0.0;
            const size_t npw = bbA.size() * 9 / 10;
            for (size_t i = 0; i < npw; ++i) pw += std::norm(bbA[i]);
            pw /= static_cast<double>(npw);
            size_t nb = 0;
            for (size_t i = 0; i < bbB.size(); ++i) if (std::norm(bbB[i]) > 0.0) { pb += std::norm(bbB[i]); ++nb; }
            pb /= static_cast<double>(std::max<size_t>(nb, 1));
            const double sg = std::sqrt(noiseSigma2(lc, pw, esn0) / 2.0);
            const uint32_t ns = 3000 + static_cast<uint32_t>(t);
            auto run = [&](ComplexBuf x, bool with_b) {
                std::mt19937 rng(ns);
                std::normal_distribution<double> nd(0.0, 1.0);
                for (size_t i = 0; i < x.size(); ++i) {
                    const ComplexSample nz(static_cast<float>(sg * nd(rng)), static_cast<float>(sg * nd(rng)));
                    x[i] = (with_b ? x[i] : ComplexSample(0.f, 0.f)) + nz;
                }
                CarrierRx rx(lc);
                for (size_t i = 0; i < x.size(); i += 1000) rx.process(x.data() + i, std::min<size_t>(1000, x.size() - i));
                return rx.stats();
            };
            const CarrierRxStats sB = run(bbB, true), sN = run(bbB, false);
            (pin ? lockP : lockB) += sB.acquisitions > 0 ? 1 : 0;
            (pin ? lockNP : lockN) += sN.acquisitions > 0 ? 1 : 0;
            std::printf("  trial %2d %-6s: neighbor %.1f dB re A, %.1f dB re noise | with neighbor: acq %llu frames %llu | noise only: acq %llu\n",
                        t, pin ? "pinned" : "agc", db10(pb / pw), db10(pb / (2.0 * sg * sg)), (unsigned long long)sB.acquisitions,
                        (unsigned long long)sB.frames, (unsigned long long)sN.acquisitions);
        }
        std::fflush(stdout);
    }
    std::printf("  k=%d CP %zu: AGC on the filter output: locked with the neighbor %d of %d, on noise alone %d of %d; "
                "gain pinned: with the neighbor %d of %d, noise alone %d of %d\n",
                k, cp, lockB, trials, lockN, trials, lockP, trials, lockNP, trials);
}

void testWideAcquire() {
    std::printf("=== 9b: acquisition next to a neighbor, wide filter ===\n");
    const uint8_t mode = modeQpsk12();
    const double esn0 = static_cast<double>(linkModeLossPointDb(mode)) + 3.0;
    // 65 carriers: the offset search needs at least 16 comb tones in the short block.
    NeighborSetup w;
    w.name = "FFT 128 at 24 kHz, M=8 (device 192 kHz)";
    w.fd = 192000; w.fo = 24000;
    w.ofdm = symmetricOfdm(128, 24000, 32);
    w.fcA = 60000.0;
    for (const NeighborSetup& s : {withCp(w, 32), withCp(w, 64)}) {
        const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
        const double R = 312.5;
        std::printf("  %s: spacing %.2f Hz, range %.1f Hz, QPSK 1/2 at Es/N0 %.2f dB\n", s.name.c_str(), sp, R, esn0);
        int kmin = -1;
        for (int k = 0; k < 400; ++k) {
            bool fits = true;
            ChannelFilterRequest q = neighborRequest(s, k * sp, &fits);
            q.acquisition_range_hz = R;
            q.foreign_edge_hz -= R + sp;
            if (!fits) break;
            if (planChannelFilters(q).ok) { kmin = k; break; }
        }
        if (kmin < 0) { std::printf("    no gap fits\n"); continue; }
        for (int d : {0, 4, 12}) {
            const WideResult wr = widePoint(s, kmin + d, R, mode, esn0, g_full ? 20 : 6);
            printWide("plan", kmin + d, wr);
            const std::string tag = s.name + num(" k=%.0f", kmin + d);
            check(wr.planned, tag + ": planned");
            check(wr.wide_actual_db <= -static_cast<double>(channelizer::kMinWideForeignRejectionDb),
                  tag + num(": wide filter removes %.1f dB of the neighbor", -wr.wide_actual_db));
            // At the gaps the plan accepts: every burst locks and decodes completely alone,
            // with the neighbor at equal power, and with it 10 dB stronger; the receiver never
            // acquires the neighbor when the wanted carrier is silent.
            check(wr.alone.framed == wr.alone.trials && wr.with_eq.framed == wr.with_eq.trials &&
                  wr.with_hi.framed == wr.with_hi.trials, tag + ": every burst decodes with the neighbor present");
            check(wr.only_eq.locked == 0 && wr.only_hi.locked == 0 && wr.only_eq.framed == 0 && wr.only_hi.framed == 0,
                  tag + ": no lock on the neighbor");
        }
        // The filter of the smallest accepted gap, the neighbor moved nearer.
        bool fits0 = true;
        ChannelFilterRequest q0 = neighborRequest(s, kmin * sp, &fits0);
        q0.acquisition_range_hz = R;
        q0.foreign_edge_hz -= R + sp;
        const ChannelFilterPlan p0 = planChannelFilters(q0);
        if (g_full)
            for (int k : {kmin - 6, kmin - 12, kmin - 18, kmin - 24, kmin - 30, kmin - 36})
                if (k >= 3) printWide("nearer", k, widePoint(s, k, R, mode, esn0, 20, &p0));
    }
}

// ---------------------------------------------------------------------------
// Composite gate
// ---------------------------------------------------------------------------

void testComposite() {
    std::printf("=== 10: composite 20 dB above the carrier ===\n");
    // Case B at its own cyclic prefix of 8 samples has no room for a filter that
    // keeps anything out (its transmit image filter alone fills the budget), so
    // the plan is refused there; this section uses a cyclic prefix of 32 samples (half the FFT, the longest the planner makes).
    Case c = caseB();
    {
        ChannelFilterRequest q8 = requestOf(c, false);
        q8.foreign_edge_hz = c.fc - 59400.0;
        q8.foreign_source = StopEdgeSource::KeepOut;
        const ChannelFilterPlan p8 = planChannelFilters(q8);
        check(!p8.ok && p8.refusal.find("cyclic prefix of 8 samples allows") != std::string::npos,
              "composite keep-out at cyclic prefix 8 is refused: " + p8.refusal);
    }
    c.ofdm.cp_samples = 32;   // half the FFT, the longest prefix the planner makes
    ChannelFilterRequest q = requestOf(c, false);
    // The nearest composite component is the RDS subcarrier whose upper edge
    // is 59.4 kHz and whose lower edge is 54.6 kHz; the carrier's lower band
    // edge is 63.25 kHz.
    q.foreign_edge_hz = c.fc - 59400.0;
    q.foreign_source = StopEdgeSource::KeepOut;
    ChannelFilterPlan p = planChannelFilters(q);
    std::printf("  plan with the composite as a keep-out %.0f Hz away: %s\n", q.foreign_edge_hz,
                p.ok ? "ok" : p.refusal.c_str());
    if (!p.ok) {
        // The carrier of case B has a CP of 8 samples; the composite needs room.
        check(false, "composite plan refused: " + p.refusal);
        return;
    }
    const std::vector<float> dev = txDevice(c, c.ofdm, g_full ? 80 : 24, 31, true, c.fc);
    // Carrier RMS (over the non-zero part).
    double e = 0.0;
    for (float v : dev) e += static_cast<double>(v) * v;
    const double carrier_rms = std::sqrt(e / static_cast<double>(dev.size()));
    // Composite alone through the loopback channel model, scaled to 20 dB above.
    LoopbackChannelConfig lcfg;
    lcfg.sample_rate_hz = c.fd;
    lcfg.composite.mono_level = 0.1;
    lcfg.composite.pilot_level = 0.02;
    lcfg.composite.stereo_level = 0.1;
    lcfg.composite.rds_level = 0.02;
    std::vector<float> comp;
    {
        const std::vector<float> zeros(dev.size(), 0.f);
        LoopbackChannel ch(lcfg);
        ch.process(zeros.data(), zeros.size(), comp);
    }
    double ce = 0.0;
    for (float v : comp) ce += static_cast<double>(v) * v;
    const double comp_rms = std::sqrt(ce / static_cast<double>(comp.size()));
    const double scale = carrier_rms * 10.0 / comp_rms;          // +20 dB
    std::vector<float> with(dev.size());
    for (size_t k = 0; k < with.size() && k < comp.size(); ++k)
        with[k] = dev[k] + static_cast<float>(scale) * comp[k];
    std::printf("  carrier RMS %.5f, composite RMS %.5f -> scaled to %.5f (%.1f dB above)\n",
                carrier_rms, comp_rms, comp_rms * scale, 20.0 * std::log10(comp_rms * scale / carrier_rms));
    auto runRx = [&](const std::vector<float>& in, bool squelch, double sq_open, double sq_close,
                     std::vector<float>* gains, std::vector<float>* levels, bool* ever_open) {
        RxChannelizerConfig rc = rxCfg(c, p, false);
        rc.agc = ChannelAgcConfig();
        rc.symbol_samples = c.ofdm.symbolLength();
        rc.squelch.enabled = squelch;
        rc.squelch.open_dbfs = static_cast<float>(sq_open);
        rc.squelch.close_dbfs = static_cast<float>(sq_close);
        RxChannelizer rx(rc);
        ComplexBuf out;
        const size_t chunk = 4800;
        for (size_t i = 0; i < in.size(); i += chunk) {
            rx.process(in.data() + i, std::min(chunk, in.size() - i), out);
            if (gains) gains->push_back(rx.agcGainDb());
            if (levels) levels->push_back(rx.inBandLevelDbfs());
            if (ever_open && rx.squelchOpen()) *ever_open = true;
        }
    };
    std::vector<float> g0, g1, l0, l1;
    runRx(dev, false, 0, 0, &g0, &l0, nullptr);
    runRx(with, false, 0, 0, &g1, &l1, nullptr);
    // Compare the mean over the last half (the AGC has settled; the level
    // readings of a noise-like OFDM signal fluctuate, and the means over the
    // same carrier with and without the composite are what differ).
    auto meanTail = [](const std::vector<float>& v, bool power) {
        double a = 0.0; size_t n = 0;
        for (size_t i = v.size() / 2; i < v.size(); ++i) { a += power ? std::pow(10.0, v[i] / 10.0) : v[i]; ++n; }
        return power ? db10(a / static_cast<double>(n)) : a / static_cast<double>(n);
    };
    const double dg = std::fabs(meanTail(g1, false) - meanTail(g0, false));
    const double dl = std::fabs(meanTail(l1, true) - meanTail(l0, true));
    std::printf("  AGC gain: alone %.3f dB, with composite %.3f dB; in-band level: alone %.3f, with %.3f dBFS\n",
                meanTail(g0, false), meanTail(g1, false), meanTail(l0, true), meanTail(l1, true));
    check(dg <= 0.1, num("AGC gain moved by %.3f dB", dg));
    check(dl <= 0.1, num("in-band level moved by %.3f dB", dl));
    // Squelch: carrier off, threshold 10 dB below the carrier's own level.
    const double carrier_level = meanTail(l0, true);
    bool opened = false;
    std::vector<float> comp_only(std::move(comp));   // the composite is not needed unscaled any more
    for (float& v : comp_only) v *= static_cast<float>(scale);
    runRx(comp_only, true, carrier_level - 10.0, carrier_level - 15.0, nullptr, nullptr, &opened);
    check(!opened, "the composite alone never opens a squelch set 10 dB below the carrier");
    bool opened_carrier = false;
    runRx(dev, true, carrier_level - 10.0, carrier_level - 15.0, nullptr, nullptr, &opened_carrier);
    check(opened_carrier, "the carrier does open it");
}

} // anonymous

// ---------------------------------------------------------------------------
// Every ratio accepted before the exact stage: the captured outputs
// ---------------------------------------------------------------------------

// ---- begin captured-output kit (uses only the interface that predates the exact stage)
struct Capture {
    uint64_t hash = 0;          // FNV-1a over the bits of every output sample
    size_t   n = 0;             // output samples
    double   energy = 0.0;      // sum of |z|^2
    float    probe[4] = {};     // output samples at 1/8, 3/8, 5/8, 7/8 of the stream (real part)
    double   delay = 0.0;       // totalDelaySamples (rx) or groupDelaySamples (tx)
    double   rx_span = 0.0, tx_span = 0.0;
    uint64_t retune_k = 0;      // RxChannelizer::retune result at a fixed point
    uint64_t in_count = 0, out_count = 0;   // inputSamples / outputSamples (rx)
};

void capAdd(Capture& c, const float* v, size_t k, std::vector<float>& keep) {
    for (size_t i = 0; i < k; ++i) {
        uint32_t u; std::memcpy(&u, &v[i], 4);
        for (int b = 0; b < 4; ++b) { c.hash ^= (u >> (8 * b)) & 0xFFu; c.hash *= 1099511628211ull; }
        c.energy += static_cast<double>(v[i]) * v[i];
        keep.push_back(v[i]);
    }
}

void capFinish(Capture& c, const std::vector<float>& keep, size_t stride) {
    c.n = keep.size() / stride;
    for (int i = 0; i < 4; ++i)
        c.probe[i] = c.n ? keep[((c.n * static_cast<size_t>(2 * i + 1)) / 8) * stride] : 0.f;
}

Capture captureRx(uint32_t fd, uint32_t fo, double fc, double pass_hz, size_t cp, bool complex_in) {
    ChannelFilterRequest q;
    q.device_rate_hz = fd; q.ofdm_rate_hz = fo;
    q.center_hz = complex_in ? 0.0 : fc;
    q.complex_input = complex_in;
    q.pass_edge_hz = pass_hz;
    q.acquisition_range_hz = 0.0;
    q.cp_samples = cp;
    const ChannelFilterPlan p = planChannelFilters(q);
    Capture c; c.hash = 1469598103934665603ull;
    if (!p.ok) return c;
    RxChannelizerConfig r;
    r.filters = p; r.center_hz = q.center_hz; r.complex_input = complex_in;
    r.symbol_samples = 288; r.start_wide = false;
    r.agc.min_gain_db = 0.f; r.agc.max_gain_db = 0.f; r.agc.initial_gain_db = 0.f;
    RxChannelizer rx(r);
    c.rx_span = p.rx_span; c.tx_span = p.tx_span;
    uint32_t lcg = 12345u;
    auto rnd = [&]() { lcg = lcg * 1664525u + 1013904223u; return static_cast<float>(lcg >> 8) / 16777216.f - 0.5f; };
    const size_t total = 30000;
    const size_t cuts[] = {1000, 777, 1, 4096, 333};
    std::vector<float> keep, xr; ComplexBuf xc, out;
    size_t done = 0, ci = 0;
    while (done < total) {
        const size_t n = std::min(cuts[ci++ % 5], total - done);
        if (complex_in) {
            xc.resize(n);
            for (size_t i = 0; i < n; ++i) { const float a = rnd(), b = rnd(); xc[i] = ComplexSample(a, b); }
            rx.process(xc.data(), n, out);
        } else {
            xr.resize(n);
            for (size_t i = 0; i < n; ++i) xr[i] = rnd();
            rx.process(xr.data(), n, out);
        }
        for (const ComplexSample& z : out) {
            const float v[2] = {z.real(), z.imag()};
            capAdd(c, v, 2, keep);
        }
        done += n;
        if (done >= 6000 && c.retune_k == 0) c.retune_k = rx.retune(fc + 100.0);
    }
    capFinish(c, keep, 2);
    c.delay = rx.totalDelaySamples();
    c.in_count = rx.inputSamples(); c.out_count = rx.outputSamples();
    return c;
}

Capture captureTx(uint32_t fd, uint32_t fo, double fc, double pass_hz, size_t cp, bool complex_out) {
    ChannelFilterRequest q;
    q.device_rate_hz = fd; q.ofdm_rate_hz = fo;
    q.center_hz = complex_out ? 0.0 : fc;
    q.complex_input = complex_out;
    q.pass_edge_hz = pass_hz;
    q.acquisition_range_hz = 0.0;
    q.cp_samples = cp;
    const ChannelFilterPlan p = planChannelFilters(q);
    Capture c; c.hash = 1469598103934665603ull;
    if (!p.ok) return c;
    TxChannelizerConfig t;
    t.filters = p; t.center_hz = q.center_hz; t.complex_output = complex_out;
    t.ramp_s = 0.0;
    TxChannelizer tx(t);
    c.rx_span = p.rx_span; c.tx_span = p.tx_span;
    uint32_t lcg = 777u;
    auto rnd = [&]() { lcg = lcg * 1664525u + 1013904223u; return static_cast<float>(lcg >> 8) / 16777216.f - 0.5f; };
    const size_t total = 9000;
    const size_t cuts[] = {500, 123, 1, 2048, 61};
    std::vector<float> keep, outr; ComplexBuf in, outc;
    size_t done = 0, ci = 0;
    tx.keyUp();
    while (done < total) {
        const size_t n = std::min(cuts[ci++ % 5], total - done);
        in.resize(n);
        for (size_t i = 0; i < n; ++i) { const float a = rnd(), b = rnd(); in[i] = ComplexSample(a, b); }
        if (complex_out) {
            outc.clear(); tx.process(in.data(), n, outc);
            for (const ComplexSample& z : outc) { const float v[2] = {z.real(), z.imag()}; capAdd(c, v, 2, keep); }
        } else {
            outr.clear(); tx.process(in.data(), n, outr);
            capAdd(c, outr.data(), outr.size(), keep);
        }
        done += n;
    }
    if (complex_out) {
        outc.clear(); tx.keyDown(outc);
        for (const ComplexSample& z : outc) { const float v[2] = {z.real(), z.imag()}; capAdd(c, v, 2, keep); }
    } else {
        outr.clear(); tx.keyDown(outr);
        capAdd(c, outr.data(), outr.size(), keep);
    }
    capFinish(c, keep, complex_out ? 2 : 1);
    c.delay = tx.groupDelaySamples();
    return c;
}

void printCapture(const char* tag, const Capture& c) {
    std::printf("CAP %-28s hash %016llx n %zu energy %.9g probe %.9g %.9g %.9g %.9g delay %.12g "
                "rxspan %.12g txspan %.12g retune %llu in %llu out %llu\n",
                tag, static_cast<unsigned long long>(c.hash), c.n, c.energy,
                static_cast<double>(c.probe[0]), static_cast<double>(c.probe[1]),
                static_cast<double>(c.probe[2]), static_cast<double>(c.probe[3]), c.delay,
                c.rx_span, c.tx_span, static_cast<unsigned long long>(c.retune_k),
                static_cast<unsigned long long>(c.in_count), static_cast<unsigned long long>(c.out_count));
}

struct CapCase { const char* name; uint32_t fd, fo; double fc, pass; size_t cp; };
const CapCase kCapCases[] = {
    {"48000>44100 (147/160)", 48000, 44100, 11000.0, 4500.0, 36},
    {"44100>48000 (160/147)", 44100, 48000, 11000.0, 4500.0, 36},
    {"88200>48000 (80/147)",  88200, 48000, 11000.0, 4500.0, 36},
    {"48000>32000 (2/3)",     48000, 32000, 12000.0, 3600.0, 32},
    {"32000>48000 (3/2)",     32000, 48000, 9000.0, 4000.0, 36},
    {"192000>12000 (dec 16)", 192000, 12000, 67000.0, 3600.0, 8},
    {"48000>48000 (dec 1)",   48000, 48000, 12000.0, 4500.0, 32},
};
// ---- end captured-output kit


struct Expected {
    const char* tag;
    uint64_t hash; size_t n; double energy; float probe[4];
    double delay, rx_span, tx_span; uint64_t retune, in_count, out_count;
};
// Captured from the converter before the exact stage existed (same inputs, same cuts).
// The hash is exact on the compiler that captured it (MSVC, Release); the other figures
// are compared closely on every compiler, because a different float contraction moves
// the last bits but not a changed path.
const Expected kExpected[] = {
    {"48000>44100 (147/160) rx real", 0x9926da9c388f5592ull, 27563, 3679.17678, {0.100514673f, 0.123724505f, 0.255472332f, -0.348143816f}, 9.64375, 19.2875, 19.18125, 5722, 30000, 27563},
    {"48000>44100 (147/160) tx real", 0x9176584db0ae3b22ull, 9820, 353.714401, {-0.0294959173f, -0.183931172f, 0.0511849076f, 0.0973827243f}, 9.590625, 19.2875, 19.18125, 0, 0, 0},
    {"48000>44100 (147/160) rx iq", 0xbd31697f63985ec9ull, 27563, 2034.72287, {0.102516115f, 0.35039854f, -0.0146467602f, 0.119028822f}, 7.80625, 15.6125, 17.34375, 5718, 30000, 27563},
    {"48000>44100 (147/160) tx iq", 0xa9b5a3f6ec7ae6d8ull, 9818, 714.859927, {0.0276520252f, 0.0983779728f, -0.165243924f, -0.129211098f}, 8.671875, 15.6125, 17.34375, 0, 0, 0},
    {"44100>48000 (160/147) rx real", 0x3ee8a2fa2d6b8ab5ull, 32654, 4658.14431, {0.036397852f, 0.14520514f, 0.212730706f, 0.0977554396f}, 10.880952381, 21.7619047619, 21.8775510204, 6777, 30000, 32654},
    {"44100>48000 (160/147) tx real", 0x9b91a1dba0deefa0ull, 8291, 269.039211, {-0.144882798f, -0.138685092f, -0.0866428092f, -0.323480427f}, 10.9387755102, 21.7619047619, 21.8775510204, 0, 0, 0},
    {"44100>48000 (160/147) rx iq", 0x9192339927e699b7ull, 32654, 2828.94026, {-0.142517358f, -0.0108472966f, -0.267798871f, -0.259205669f}, 5.4387755102, 10.8775510204, 10.9931972789, 6766, 30000, 32654},
    {"44100>48000 (160/147) tx iq", 0x056fffb968e56bd5ull, 8281, 650.005, {-0.210279629f, -0.104583569f, -0.292922229f, 0.0883281678f}, 5.49659863946, 10.8775510204, 10.9931972789, 0, 0, 0},
    {"88200>48000 (80/147) rx real", 0x8b82e22c6dd86a32ull, 16327, 1176.4144, {-0.351678848f, -0.322270781f, -0.269676983f, 0.071840398f}, 10.3367346939, 20.6734693878, 20.8775510204, 3399, 30000, 16327},
    {"88200>48000 (80/147) tx real", 0x5dc0b75f2d6f41fcull, 16580, 548.989278, {-0.198438004f, 0.0281227008f, -0.044267498f, -0.3698816f}, 10.4387755102, 20.6734693878, 20.8775510204, 0, 0, 0},
    {"88200>48000 (80/147) rx iq", 0x6c022b089732d3afull, 16327, 726.031743, {0.0257994514f, 0.164501861f, -0.000542910071f, 0.0383385234f}, 7.07142857143, 14.1428571429, 15.4353741497, 3392, 30000, 16327},
    {"88200>48000 (80/147) tx iq", 0xa3730d4bfcfb9701ull, 16571, 1297.5517, {-0.267987967f, -0.100667037f, -0.186814323f, -0.291786879f}, 7.71768707483, 14.1428571429, 15.4353741497, 0, 0, 0},
    {"48000>32000 (2/3) rx real", 0xf06e649e349fa82aull, 20000, 2207.7291, {-0.0392625891f, -0.277685463f, -0.368923604f, 0.108592518f}, 7.83333333333, 15.6666666667, 16, 4154, 30000, 20000},
    {"48000>32000 (2/3) tx real", 0x46c020a0198ab74bull, 13527, 557.656754, {-0.0253006723f, 0.0807691142f, 0.208365768f, -0.368761659f}, 8, 15.6666666667, 16, 0, 0, 0},
    {"48000>32000 (2/3) rx iq", 0x66fdd9adefd6eecbull, 20000, 1148.29956, {0.175991252f, -0.0311456602f, -0.0188435651f, 0.251546353f}, 7.16666666667, 14.3333333333, 16, 4152, 30000, 20000},
    {"48000>32000 (2/3) tx iq", 0x3bbfa6a57b190b13ull, 13527, 1115.36358, {0.0253006723f, 0.0807691142f, -0.208365768f, -0.368761659f}, 8, 14.3333333333, 16, 0, 0, 0},
    {"32000>48000 (3/2) rx real", 0x9009c2ce0ca8127eull, 45000, 6158.06342, {0.114736669f, 0.344044507f, 0.487921834f, 0.435076922f}, 18.5, 37, 36.5, 9347, 30000, 45000},
    {"32000>48000 (3/2) tx real", 0xf881af6309fec6b1ull, 6026, 136.094613, {0.113742776f, 0.0274986513f, -0.0594712235f, -0.272151828f}, 18.25, 37, 36.5, 0, 0, 0},
    {"32000>48000 (3/2) rx iq", 0x72f75bcb6bead7e2ull, 45000, 4101.20028, {-0.0971351787f, -0.0224457309f, 0.210322708f, 0.233194485f}, 8, 16, 15.5, 9326, 30000, 45000},
    {"32000>48000 (3/2) tx iq", 0xca95618e163b7134ull, 6012, 358.716807, {-0.0406980366f, 0.11157155f, -0.233688429f, -0.308126211f}, 7.75, 16, 15.5, 0, 0, 0},
    {"192000>12000 (dec 16) rx real", 0x1b2b784b829c5424ull, 1875, 39.1268288, {-0.0567396507f, -0.0896070376f, 0.135825932f, -0.146692753f}, 3.125, 6.25, 6.25, 395, 30000, 1875},
    {"192000>12000 (dec 16) tx real", 0x9d4155097c9c0daaull, 144144, 11937.0933, {0.00552463718f, 0.231198475f, 0.280361831f, 0.156263709f}, 3.125, 6.25, 6.25, 0, 0, 0},
    {"192000>12000 (dec 16) rx iq", 0xb18995e2bc04d9e7ull, 1875, 19.5411181, {0.0671294257f, -0.109650306f, -0.0550378598f, 0.136102483f}, 3.125, 6.25, 6.25, 395, 30000, 1875},
    {"192000>12000 (dec 16) tx iq", 0xa92e073949cdf610ull, 144144, 23874.1866, {-0.0265988335f, -0.257956684f, -0.328139991f, 0.322594374f}, 3.125, 6.25, 6.25, 0, 0, 0},
    {"48000>48000 (dec 1) rx real", 0xf628495a706767ccull, 30000, 4541.35463, {0.467208385f, 0.0171424467f, -0.247527212f, -0.0377780572f}, 5, 10, 10, 6217, 30000, 30000},
    {"48000>48000 (dec 1) tx real", 0xe06849b7d6cc4d88ull, 9012, 337.777258, {0.220912516f, -0.170938656f, -0.290766329f, -0.161324099f}, 5, 10, 10, 0, 0, 0},
    {"48000>48000 (dec 1) rx iq", 0x27e028264c496aa2ull, 30000, 2393.29766, {0.263824433f, -0.030157499f, -0.16238679f, 0.177532002f}, 4, 8, 8, 6215, 30000, 30000},
    {"48000>48000 (dec 1) tx iq", 0x9378af180360a702ull, 9010, 707.929024, {0.0271507241f, -0.09676186f, -0.302347869f, -0.0193064511f}, 4, 8, 8, 0, 0, 0},
};

void testCapture() {
    std::printf("=== 1b: accepted ratios keep their outputs ===\n");
    size_t idx = 0;
    for (const CapCase& k : kCapCases) {
        for (int cx = 0; cx < 2; ++cx) {
            // The table is ordered per case: rx real, tx real, rx iq, tx iq.
            for (int rxd = 1; rxd >= 0; --rxd) {
                const Expected& e = kExpected[idx++];
                const Capture c = rxd ? captureRx(k.fd, k.fo, k.fc, k.pass, k.cp, cx != 0)
                                      : captureTx(k.fd, k.fo, k.fc, k.pass, k.cp, cx != 0);
                const std::string tag = std::string(e.tag);
                check(tag.find(k.name) == 0, tag + ": table order");
                check(c.n == e.n && c.n > 0, tag + num(": %.0f samples out", static_cast<double>(c.n)));
                check(std::fabs(c.delay - e.delay) < 1e-9 &&
                          std::fabs(c.rx_span - e.rx_span) < 1e-9 &&
                          std::fabs(c.tx_span - e.tx_span) < 1e-9, tag + ": delay and spans");
                check(c.in_count == e.in_count && c.out_count == e.out_count, tag + ": input and output counts");
                check(c.retune_k == e.retune, tag + ": retune index");
                check(std::fabs(c.energy - e.energy) <= 1e-4 * e.energy, tag + ": energy");
                bool pr = true;
                for (int i = 0; i < 4; ++i) pr = pr && std::fabs(c.probe[i] - e.probe[i]) < 1e-4f;
                check(pr, tag + ": probe samples");
#if defined(_MSC_VER)
                check(c.hash == e.hash, tag + ": output identical bit for bit");
#endif
            }
        }
    }
    check(idx == sizeof(kExpected) / sizeof(kExpected[0]), "every captured row used");
}

// ---------------------------------------------------------------------------
// The exact-ratio resampler
// ---------------------------------------------------------------------------

struct ExactMeasure { double worst_spur_db = -300, ripple_db = 0, alias_db = -300; };

ComplexBuf toneIn(double f, double fin, size_t n) {
    ComplexBuf x(n);
    for (size_t i = 0; i < n; ++i) {
        const double ph = 2.0 * kPi * std::fmod(f * static_cast<double>(i) / fin, 1.0);
        x[i] = ComplexSample(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }
    return x;
}

// Single tones across the passband with one complex gain fitted, so the figure is
// everything that is not the tone (as the design measurement did, here in float).
ExactMeasure measureExact(uint32_t fin, uint32_t fout, double fp, double fs) {
    using cd = std::complex<double>;
    ExactRatioResampler rs(fin, fout, fp, fs, channelizer::kExactStageAttenDb);
    const double up = rs.up(), down = rs.down(), H = rs.delayInputSamples();
    const size_t n_in = 24000;
    ExactMeasure m;
    double gmin = 1e9, gmax = 0;
    for (int i = 0; i < 17; ++i) {
        const double f = -fp + 2.0 * fp * (i + 0.37) / 17.0;
        const ComplexBuf x = toneIn(f, fin, n_in);
        ComplexBuf y(rs.outputCount(n_in) + 2);
        rs.reset();
        const size_t k = rs.process(x.data(), n_in, y.data());
        std::vector<double> t; std::vector<cd> v;
        for (size_t j = 0; j < k; ++j) {
            const double tj = static_cast<double>(j) * down / up - H;
            if (tj < H + 2 || tj > static_cast<double>(n_in) - H - 2) continue;
            t.push_back(tj); v.emplace_back(y[j].real(), y[j].imag());
        }
        cd acc(0, 0);
        for (size_t j = 0; j < t.size(); ++j)
            acc += v[j] * std::conj(std::polar(1.0, 2.0 * kPi * std::fmod(f * t[j] / fin, 1.0)));
        const cd G = acc / static_cast<double>(t.size());
        double res = 0, sig = 0;
        for (size_t j = 0; j < t.size(); ++j) {
            const cd e = G * std::polar(1.0, 2.0 * kPi * std::fmod(f * t[j] / fin, 1.0));
            res += std::norm(v[j] - e); sig += std::norm(e);
        }
        gmin = std::min(gmin, std::abs(G)); gmax = std::max(gmax, std::abs(G));
        m.worst_spur_db = std::max(m.worst_spur_db, 10.0 * std::log10(std::max(res / sig, 1e-30)));
    }
    m.ripple_db = 20.0 * std::log10(gmax / gmin);
    // Alias: tones from the stop edge up to the input Nyquist frequency (decimation only).
    for (int i = 0; i < 12 && fs < 0.5 * fin; ++i) {
        const double f = fs + (0.5 * fin - fs) * (i + 0.5) / 12.0;
        const ComplexBuf x = toneIn(f, fin, n_in);
        ComplexBuf y(rs.outputCount(n_in) + 2);
        rs.reset();
        const size_t k = rs.process(x.data(), n_in, y.data());
        double pw = 0; size_t c = 0;
        for (size_t j = 400; j + 400 < k; ++j) { pw += std::norm(cd(y[j].real(), y[j].imag())); ++c; }
        m.alias_db = std::max(m.alias_db, 10.0 * std::log10(std::max(pw / static_cast<double>(std::max<size_t>(c, 1)), 1e-30)));
    }
    return m;
}

struct ExactRow { const char* name; uint32_t in, out; double fp, fs; };
const ExactRow kExactRows[] = {{"44100 -> 8000", 44100, 8000, 3300, 4000},
                               {"8000 -> 44100", 8000, 44100, 3300, 4000},
                               {"176400 -> 8000", 176400, 8000, 3300, 4000},
                               {"48000 -> 44101", 48000, 44101, 17640, 22050}};

void testExact() {
    std::printf("=== 1c: exact-ratio resampler ===\n");
    for (const ExactRow& r : kExactRows) {
        const ExactMeasure m = measureExact(r.in, r.out, r.fp, r.fs);
        ExactRatioResampler probe(r.in, r.out, r.fp, r.fs, channelizer::kExactStageAttenDb);
        std::printf("  %-16s taps/out %zu: worst spur %.1f dB, ripple %.5f dB, alias %.1f dB\n", r.name,
                    probe.tapsPerOutput(), m.worst_spur_db, m.ripple_db, m.alias_db);
        check(m.worst_spur_db <= -85.0, std::string(r.name) + num(": spurious floor %.1f dB is at most -85 dB", m.worst_spur_db));
        check(m.ripple_db <= 0.002, std::string(r.name) + num(": passband ripple %.5f dB is at most 0.002 dB", m.ripple_db));
        check(m.alias_db <= -80.0, std::string(r.name) + num(": alias %.1f dB is at most -80 dB", m.alias_db));
    }
    // Impulse: output k is the prototype at (k down / up - H - m) exactly, which fixes the
    // delay at H input samples and the output instants at k down / up with no drift.
    for (const ExactRow& r : kExactRows) {
        ExactRatioResampler s(r.in, r.out, r.fp, r.fs, channelizer::kExactStageAttenDb);
        const size_t m0 = 777, n_in = 4000;
        ComplexBuf x(n_in, ComplexSample(0.f, 0.f)), y(s.outputCount(n_in) + 2);
        x[m0] = ComplexSample(1.f, 0.f);
        const size_t k = s.process(x.data(), n_in, y.data());
        const double H = s.delayInputSamples();
        const double fc = 0.5 * (r.fp + r.fs) / r.in;
        const double beta = 0.1102 * (channelizer::kExactStageAttenDb - 8.7);
        auto i0 = [](double v) {
            double sum = 1, term = 1;
            for (int j = 1; j < 80; ++j) { term *= (v / (2.0 * j)) * (v / (2.0 * j)); sum += term; }
            return sum;
        };
        auto h = [&](double t) {
            const double a = t / H;
            const double w = std::fabs(a) <= 1.0 ? i0(beta * std::sqrt(1.0 - a * a)) / i0(beta) : 0.0;
            const double arg = 2.0 * kPi * fc * t;
            return 2.0 * fc * (arg == 0.0 ? 1.0 : std::sin(arg) / arg) * w;
        };
        double worst = 0, peak = 0; size_t kpk = 0;
        const double up = s.up(), down = s.down();
        for (size_t j = 0; j < k; ++j) {
            const double t = static_cast<double>(j) * down / up - H - static_cast<double>(m0);
            worst = std::max(worst, std::fabs(static_cast<double>(y[j].real()) - h(t)));
            if (std::fabs(y[j].real()) > peak) { peak = std::fabs(y[j].real()); kpk = j; }
        }
        const double t_pk = static_cast<double>(kpk) * down / up - H;
        std::printf("  %-16s impulse at %zu: delay %.0f input samples, peak at input time %.4f, worst error vs the kernel %.2e\n",
                    r.name, m0, H, t_pk, worst);
        // Measured 1.4e-8 to 3.9e-6: the table interpolation, largest where the cutoff is near
        // half the input rate (8000 -> 44100).
        check(worst < 1e-5, std::string(r.name) + num(": impulse response equals the kernel at the exact instants (%.2e)", worst));
        check(std::fabs(t_pk - static_cast<double>(m0)) <= 0.5 * std::max(down / up, 1.0) + 1e-9,
              std::string(r.name) + ": the peak sits at the impulse's input time");
        check(s.tapsPerOutput() == 2 * static_cast<size_t>(H), std::string(r.name) + ": taps are 2H");
        // Output count: ceil(n up / down) for the whole stream.
        const uint64_t want_n = (static_cast<uint64_t>(n_in) * s.up() + s.down() - 1) / s.down();
        check(k == want_n, std::string(r.name) + num(": output count %.0f", static_cast<double>(k)));
    }
    // Block independence, bit for bit, complex and real, over random call sizes.
    for (const ExactRow& r : kExactRows) {
        std::mt19937 rng(99);
        std::uniform_real_distribution<float> u(-1.f, 1.f);
        const size_t n_in = 20000;
        ComplexBuf x(n_in);
        std::vector<float> xr(n_in);
        for (size_t i = 0; i < n_in; ++i) { x[i] = ComplexSample(u(rng), u(rng)); xr[i] = x[i].real(); }
        ExactRatioResampler a(r.in, r.out, r.fp, r.fs, channelizer::kExactStageAttenDb);
        ExactRatioResampler b(r.in, r.out, r.fp, r.fs, channelizer::kExactStageAttenDb);
        ExactRatioResampler cr(r.in, r.out, r.fp, r.fs, channelizer::kExactStageAttenDb);
        ExactRatioResampler dr(r.in, r.out, r.fp, r.fs, channelizer::kExactStageAttenDb);
        ComplexBuf ya(a.outputCount(n_in) + 2), yb;
        std::vector<float> yc(cr.outputCount(n_in) + 2), yd;
        const size_t na = a.process(x.data(), n_in, ya.data());
        const size_t nc = cr.process(xr.data(), n_in, yc.data());
        std::uniform_int_distribution<size_t> cut(1, 3000);
        bool counts = true;
        for (size_t i = 0; i < n_in;) {
            const size_t n = std::min(cut(rng), n_in - i);
            ComplexBuf tmp(b.outputCount(n) + 2);
            const size_t want = b.outputCount(n);
            const size_t got = b.process(x.data() + i, n, tmp.data());
            counts = counts && got == want;
            yb.insert(yb.end(), tmp.begin(), tmp.begin() + static_cast<std::ptrdiff_t>(got));
            std::vector<float> tf(dr.outputCount(n) + 2);
            const size_t gf = dr.process(xr.data() + i, n, tf.data());
            yd.insert(yd.end(), tf.begin(), tf.begin() + static_cast<std::ptrdiff_t>(gf));
            i += n;
        }
        check(counts, std::string(r.name) + ": each call writes exactly outputCount()");
        check(yb.size() == na && std::memcmp(ya.data(), yb.data(), na * sizeof(ComplexSample)) == 0,
              std::string(r.name) + ": complex output independent of the call sizes, bit for bit");
        check(yd.size() == nc && std::memcmp(yc.data(), yd.data(), nc * sizeof(float)) == 0,
              std::string(r.name) + ": real output independent of the call sizes, bit for bit");
        // The real path is the complex path on a real signal, to the rounding of a
        // sum: a compiler may join the multiply and the add of one and not of the other.
        ExactRatioResampler er(r.in, r.out, r.fp, r.fs, channelizer::kExactStageAttenDb);
        ComplexBuf xz(n_in), yz(er.outputCount(n_in) + 2);
        for (size_t i = 0; i < n_in; ++i) xz[i] = ComplexSample(xr[i], 0.f);
        const size_t nz = er.process(xz.data(), n_in, yz.data());
        bool eq = nz == nc;
        for (size_t i = 0; i < nc && i < nz; ++i) eq = eq && std::fabs(yc[i] - yz[i].real()) <= 2e-6f && yz[i].imag() == 0.f;
        check(eq, std::string(r.name) + ": the real path equals the complex path on a real signal");
    }
    check(throwsWith<std::invalid_argument>([] { ExactRatioResampler r(44100, 8000, 3300, 4000, 30.0); },
              "ExactRatioResampler: the rates must be above 0, the stop edge above the pass edge, and the attenuation at least 40 dB."),
          "an attenuation below 40 dB is refused");
}

// Wall time of one carrier's channelizer per second of signal (named only: `channelizer_test cost`).
// An I/Q band that contains 0 Hz, +/- 9 kHz at 93.75 Hz spacing on a 48 kHz device: kept at
// the device rate (M = 1, FFT 512) against decimated by 2 (24 kHz, FFT 256), at three cyclic
// prefixes. Filters from the planner; the FFT cost is the measured time of the transform the
// receiver runs once per symbol, per second of signal.
void testStraddle() {
    std::printf("=== straddling I/Q band: M = 1 against M = 2 ===\n");
    const double sp = 93.75;
    struct V { uint32_t fo; size_t fft; };
    const V vs[] = {{48000, 512}, {24000, 256}};
    for (double cp_ms : {1.0, 2.67, 4.0}) {
        for (const V& v : vs) {
            ChannelFilterRequest q;
            q.device_rate_hz = 48000; q.ofdm_rate_hz = v.fo; q.center_hz = 0.0; q.complex_input = true;
            q.pass_edge_hz = 9000.0 + sp;
            q.cp_samples = static_cast<size_t>(std::lround(cp_ms * 1e-3 * static_cast<double>(v.fo)));
            const ChannelFilterPlan p = planChannelFilters(q);
            FFTEngine fft(v.fft);
            ComplexBuf in(v.fft, ComplexSample(0.3f, -0.1f)), out;
            const size_t reps = 4000;
            const auto t0 = std::chrono::steady_clock::now();
            for (size_t i = 0; i < reps; ++i) fft.forward(in, out);
            const double per_fft = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() / static_cast<double>(reps);
            const double syms = static_cast<double>(v.fo) / static_cast<double>(v.fft + q.cp_samples);
            std::printf("  cp %.2f ms, M=%u (OFDM rate %u, FFT %zu, cp %zu samples): %s; rx taps %zu, tx taps %zu, "
                        "rx span %.1f samples, FFT %.1f us, %.2f ms of FFT per second of signal\n", cp_ms,
                        48000 / v.fo, v.fo, v.fft, q.cp_samples, p.ok ? "plan ok" : p.refusal.c_str(),
                        p.rx_narrow.taps.size(), p.tx.taps.size(), p.rx_span, 1e6 * per_fft, 1e3 * per_fft * syms);
            if (!p.ok) { check(false, "straddle plan"); continue; }
            // Loopback through the complex channelizers, both modes, 12 frames.
            Case c;
            c.name = "straddle"; c.fd = 48000; c.fo = v.fo; c.fc = 0.0; c.complex_route = true;
            c.ofdm = symmetricOfdm(v.fft, v.fo, 96, static_cast<uint32_t>(q.cp_samples));
            const uint8_t sm[] = {modeQpsk12(), modeQam64_23()};
            for (int mi = 0; mi < 2; ++mi) {
                const CarrierLinkConfig lc = linkCfg(c.ofdm, sm[mi]);
                const ComplexBuf frames = makeFrames(lc, kDecodeFrames, 17);
                TxChannelizerConfig tc;
                tc.filters = p; tc.center_hz = 0.0; tc.complex_output = true;
                tc.short_period_samples = c.ofdm.fft_size / 4; tc.fft_size = c.ofdm.fft_size;
                tc.ramp_s = channelizer::kDefaultRampSeconds;
                TxChannelizer tx(tc);
                ComplexBuf dev;
                tx.keyUp();
                for (size_t i = 0; i < frames.size(); i += 3000)
                    tx.process(frames.data() + i, std::min<size_t>(3000, frames.size() - i), dev);
                tx.keyDown(dev);
                dev.resize(dev.size() + static_cast<size_t>(5.0 * static_cast<double>(carrierPreambleSamples(lc)) * 48000.0 / v.fo), ComplexSample(0.f, 0.f));
                RxChannelizerConfig rc = rxCfg(onCarrier(c, lc), p, true);
                rc.center_hz = 0.0; rc.agc = ChannelAgcConfig();
                RxChannelizer rx(rc);
                ComplexBuf bb, rxo;
                for (size_t i = 0; i < dev.size(); i += 4096) {
                    rx.process(dev.data() + i, std::min<size_t>(4096, dev.size() - i), rxo);
                    bb.insert(bb.end(), rxo.begin(), rxo.end());
                }
                const LinkResult r = decode(lc, bb, kDecodeFrames);
                std::printf("    loopback %s: frames %llu codewords %llu ok %llu EVM %.1f dB%c", mi == 0 ? "QPSK 1/2" : "64-QAM 2/3",
                            static_cast<unsigned long long>(r.frames), static_cast<unsigned long long>(r.codewords),
                            static_cast<unsigned long long>(r.ok), r.evmDb(), 10);
                check(r.locked && r.frames == kDecodeFrames && r.clean(),
                      num("straddle loopback, M=%u", 48000u / v.fo) + (mi == 0 ? " QPSK 1/2" : " 64-QAM 2/3") + num(" cp %.2f ms: decodes", cp_ms));
            }
        }
    }
}

void testCost() {
    std::printf("=== cost: channelizer wall time per second of signal ===\n");
    struct K { uint32_t fd, fo; double fc, pass; size_t cp; };
    const K ks[] = {{192000, 12000, 67000.0, 3600.0, 8}, {176400, 8000, 60000.0, 2400.0, 8},
                    {44100, 8000, 6000.0, 1375.0, 8}, {48000, 44101, 11000.0, 4500.0, 36}};
    for (const K& k : ks) {
        ChannelFilterRequest q;
        q.device_rate_hz = k.fd; q.ofdm_rate_hz = k.fo; q.center_hz = k.fc;
        q.pass_edge_hz = k.pass; q.cp_samples = k.cp;
        const ChannelFilterPlan p = planChannelFilters(q);
        if (!p.ok) { std::printf("  %u -> %u: %s\n", k.fd, k.fo, p.refusal.c_str()); continue; }
        RxChannelizerConfig r;
        r.filters = p; r.center_hz = k.fc; r.symbol_samples = 288;
        RxChannelizer rx(r);
        TxChannelizerConfig t;
        t.filters = p; t.center_hz = k.fc; t.ramp_s = 0.0;
        TxChannelizer tx(t);
        const size_t secs = 4;
        std::vector<float> in(static_cast<size_t>(k.fd) * secs), dev;
        for (size_t i = 0; i < in.size(); ++i) in[i] = 0.3f * std::sin(0.01f * static_cast<float>(i)) + 0.1f * std::sin(0.37f * static_cast<float>(i));
        ComplexBuf out;
        auto t0 = std::chrono::steady_clock::now();
        for (size_t i = 0; i < in.size(); i += 4096) rx.process(in.data() + i, std::min<size_t>(4096, in.size() - i), out);
        const double rx_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() / secs;
        ComplexBuf bb(static_cast<size_t>(k.fo) * secs, ComplexSample(0.1f, -0.2f));
        t0 = std::chrono::steady_clock::now();
        for (size_t i = 0; i < bb.size(); i += 1024) { dev.clear(); tx.process(bb.data() + i, std::min<size_t>(1024, bb.size() - i), dev); }
        const double tx_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() / secs;
        std::printf("  %6u -> %5u (%s): rx %.4f s per s of signal, tx %.4f s per s, rx FIR %zu taps, tx FIR %zu taps\n",
                    k.fd, k.fo, p.rate.exact_ratio_stage ? "exact stage" : (p.rate.decimation ? "whole decimation" : "rational"),
                    rx_s, tx_s, p.rx_narrow.taps.size(), p.tx.taps.size());
    }
}

// ---------------------------------------------------------------------------
// The plan cache
// ---------------------------------------------------------------------------

bool sameDesign(const IQFilterDesign& a, const IQFilterDesign& b) {
    return a.taps.size() == b.taps.size() &&
           (a.taps.empty() || std::memcmp(a.taps.data(), b.taps.data(), a.taps.size() * sizeof(float)) == 0) &&
           a.sample_rate == b.sample_rate && a.pass_edge_hz == b.pass_edge_hz && a.stop_edge_hz == b.stop_edge_hz &&
           a.requested_stop_hz == b.requested_stop_hz && a.cutoff_hz == b.cutoff_hz &&
           a.target_atten_db == b.target_atten_db && a.kaiser_beta == b.kaiser_beta &&
           a.required_taps == b.required_taps && a.length_limited == b.length_limited &&
           a.forced_length == b.forced_length;
}

// Every field of the plan, taps byte for byte.
bool samePlan(const ChannelFilterPlan& a, const ChannelFilterPlan& b) {
    return a.ok == b.ok && a.refusal == b.refusal && a.notes == b.notes &&
           a.rate.ok == b.rate.ok && a.rate.up == b.rate.up && a.rate.down == b.rate.down &&
           a.rate.decimation == b.rate.decimation && a.rate.exact_ratio_stage == b.rate.exact_ratio_stage &&
           a.rate.device_rate_hz == b.rate.device_rate_hz && a.rate.ofdm_rate_hz == b.rate.ofdm_rate_hz &&
           sameDesign(a.rx_narrow, b.rx_narrow) && sameDesign(a.rx_wide, b.rx_wide) && sameDesign(a.tx, b.tx) &&
           a.pass_edge_hz == b.pass_edge_hz && a.wide_pass_edge_hz == b.wide_pass_edge_hz &&
           a.rx_stop_edge_hz == b.rx_stop_edge_hz && a.rx_stop_source == b.rx_stop_source &&
           a.tx_stop_edge_hz == b.tx_stop_edge_hz && a.tx_stop_source == b.tx_stop_source &&
           a.rx_image_rejection_db == b.rx_image_rejection_db && a.rx_foreign_rejection_db == b.rx_foreign_rejection_db &&
           a.rx_wide_foreign_rejection_db == b.rx_wide_foreign_rejection_db &&
           a.tx_image_rejection_db == b.tx_image_rejection_db && a.cp_samples == b.cp_samples &&
           a.span_budget == b.span_budget && a.rx_span == b.rx_span && a.tx_span == b.tx_span &&
           a.over_budget == b.over_budget && a.floor_met == b.floor_met && a.tx_floor_met == b.tx_floor_met &&
           a.rx_group_delay == b.rx_group_delay && a.tx_group_delay == b.tx_group_delay;
}

void testPlanCache() {
    std::printf("=== plan cache ===\n");
    using clock = std::chrono::steady_clock;
    // A spread of requests: both neighbor setups at several gaps, with and without a stated floor
    // and an acquisition range, a refused one, and a plain carrier.
    std::vector<ChannelFilterRequest> reqs;
    for (const NeighborSetup& s : {withCp(nbA(), 128), withCp(nbA(), 32), withCp(nbB(), 32), withCp(nbB(), 16)}) {
        const double sp = static_cast<double>(s.fo) / s.ofdm.fft_size;
        for (int k : {0, 17, 33, 60, 100}) {
            bool fits = true;
            ChannelFilterRequest q = neighborRequest(s, k * sp, &fits);
            if (!fits) continue;
            reqs.push_back(q);
            q.required_rejection_db = 48.1; q.wide_required_rejection_db = 20.0; q.image_required_rejection_db = 48.1;
            reqs.push_back(q);
            q.acquisition_range_hz = 300.0;
            reqs.push_back(q);
        }
    }
    reqs.push_back(requestOf(caseA(), false));
    reqs.push_back(requestOf(caseB(), false));
    reqs.push_back(requestOf(caseC(), false));
    ChannelFilterRequest bad = requestOf(caseA(), false);
    bad.center_hz = 0.0;
    reqs.push_back(bad);
    int refused = 0;
    for (const auto& q : reqs) refused += planChannelFiltersUncached(q).ok ? 0 : 1;
    check(refused >= 1, "the request set holds a refused plan");

    clearChannelFilterPlanCache();
    check(channelFilterPlanCacheStats().entries == 0, "a cleared cache is empty");
    double t_design = 0.0, t_hit = 0.0;
    int same = 0;
    for (const auto& q : reqs) {
        auto t0 = clock::now();
        const ChannelFilterPlan u = planChannelFiltersUncached(q);
        t_design += std::chrono::duration<double>(clock::now() - t0).count();
        const ChannelFilterPlan first = planChannelFilters(q);
        t0 = clock::now();
        const ChannelFilterPlan again = planChannelFilters(q);
        t_hit += std::chrono::duration<double>(clock::now() - t0).count();
        if (samePlan(u, first) && samePlan(u, again)) ++same;
    }
    const ChannelFilterPlanCacheStats st = channelFilterPlanCacheStats();
    std::printf("  %zu requests (%d refused): design %.2f ms a request, cache hit %.4f ms a request; hits %llu misses %llu entries %zu\n",
                reqs.size(), refused, 1e3 * t_design / static_cast<double>(reqs.size()), 1e3 * t_hit / static_cast<double>(reqs.size()),
                static_cast<unsigned long long>(st.hits), static_cast<unsigned long long>(st.misses), st.entries);
    check(same == static_cast<int>(reqs.size()), "a cached plan is identical to the design, every field and every tap");
    check(st.misses == reqs.size() && st.hits == reqs.size(), "each request was designed once and answered once from the cache");
    check(st.entries == reqs.size(), "every distinct request is kept");

    // One field changed anywhere is another request.
    ChannelFilterRequest q0 = reqs[1];
    const ChannelFilterPlan p0 = planChannelFilters(q0);
    q0.foreign_edge_hz += 0.001;
    const ChannelFilterPlanCacheStats before = channelFilterPlanCacheStats();
    const ChannelFilterPlan p1 = planChannelFilters(q0);
    check(channelFilterPlanCacheStats().misses == before.misses + 1, "a request one field different is designed, not answered from the cache");
    check(samePlan(p1, planChannelFiltersUncached(q0)) && !samePlan(p0, p1), "and its plan is its own");

    // The cache is bounded and drops the oldest first.
    clearChannelFilterPlanCache();
    ChannelFilterRequest qb = reqs[0];
    const ChannelFilterPlan first_plan = planChannelFilters(qb);
    for (size_t i = 1; i <= kPlanCacheEntries; ++i) {
        ChannelFilterRequest q = qb;
        q.pass_edge_hz += 0.5 * static_cast<double>(i);
        (void)planChannelFilters(q);
    }
    check(channelFilterPlanCacheStats().entries == kPlanCacheEntries, "the cache holds at most kPlanCacheEntries requests");
    const uint64_t m0 = channelFilterPlanCacheStats().misses;
    const ChannelFilterPlan regen = planChannelFilters(qb);
    check(channelFilterPlanCacheStats().misses == m0 + 1 && samePlan(first_plan, regen), "the oldest request was dropped and designs the same plan again");

    // A carrier pair through the band plan: cold (cache cleared), then the same pair again, and the
    // verdicts must be the same sentence either way.
    {
        const int q1024 = modeIndexOf(Modulation::QAM1024, FECRate::Rate_8_9);
        auto spec = [&](double lo, double hi) {
            CarrierSpec c;
            c.segments.push_back({lo, hi});
            c.subcarrier_spacing_hz = 93.75;
            c.cp_duration_s = 0.0025;
            c.modes = {q1024};
            return c;
        };
        auto pairOnce = [&](double gap, std::string* why_out) {
            const auto t0 = clock::now();
            std::vector<CarrierPlan> v = {derivePlan(48000, spec(2000, 6000)), derivePlan(48000, spec(6000 + gap, 10000 + gap))};
            *why_out = validateCarriersCapped(v, {}, {});
            return std::chrono::duration<double>(clock::now() - t0).count();
        };
        for (double gap : {1500.0, 3000.0}) {
            clearChannelFilterPlanCache();
            std::string cold_why, warm_why;
            const double t_cold = pairOnce(gap, &cold_why);
            const ChannelFilterPlanCacheStats sc = channelFilterPlanCacheStats();
            const double t_warm = pairOnce(gap, &warm_why);
            const ChannelFilterPlanCacheStats sw = channelFilterPlanCacheStats();
            std::printf("  pair, gap %.0f Hz: cold %.1f ms (%llu designs, %llu answered from the cache), again %.1f ms (%llu designs); verdict: %s\n",
                        gap, 1e3 * t_cold, static_cast<unsigned long long>(sc.misses), static_cast<unsigned long long>(sc.hits),
                        1e3 * t_warm, static_cast<unsigned long long>(sw.misses - sc.misses), cold_why.empty() ? "accepted" : "refused");
            check(cold_why == warm_why, "the pair's verdict is the same with the plans cached");
            check(sw.misses == sc.misses, "the same pair again designs nothing");
        }
    }
    clearChannelFilterPlanCache();
}

// Diagnostic (named only): the lone carrier of nbB through the whole chain against the same
// frames fed to the receiver directly, at stated levels. GW_NBB_CP sets the prefix (default 32),
// GW_NBB_FRAMES the frame count (default 20).
void testNbBAlone() {
    std::printf("=== nbb: FFT 64 at 12 kHz alone ===\n");
    const size_t cp = std::getenv("GW_NBB_CP") ? static_cast<size_t>(std::atoi(std::getenv("GW_NBB_CP"))) : 32;
    const size_t nfr = std::getenv("GW_NBB_FRAMES") ? static_cast<size_t>(std::atoi(std::getenv("GW_NBB_FRAMES"))) : 20;
    NeighborSetup s = withCp(nbB(), 32);
    s.ofdm.cp_samples = static_cast<uint32_t>(cp);   // may exceed what the planner makes, to show what then happens
    Case ca;
    ca.fd = s.fd; ca.fo = s.fo; ca.ofdm = s.ofdm; ca.fc = s.fcA;
    const ChannelFilterPlan prx = planOf(ca, false);
    std::printf("  %s: plan ok=%d rx taps %zu tx taps %zu cp %u symbol %zu\n", s.name.c_str(), prx.ok ? 1 : 0,
                prx.rx_narrow.taps.size(), prx.tx.taps.size(), static_cast<unsigned>(s.ofdm.cpLength()),
                static_cast<size_t>(s.ofdm.symbolLength()));
    if (!prx.ok) return;
    struct Md { Modulation m; FECRate r; const char* n; };
    const Md mds[] = {{Modulation::QPSK, FECRate::Rate_1_2, "QPSK 1/2"}, {Modulation::QAM1024, FECRate::Rate_8_9, "1024-QAM 8/9"}};
    std::vector<double> levels = {1000.0, 60.0, 40.0, 30.0, 22.0};
    if (std::getenv("GW_NBB_LEVEL")) levels = {std::atof(std::getenv("GW_NBB_LEVEL"))};
    for (const Md& md : mds) {
        const uint8_t idx = static_cast<uint8_t>(linkModeFor(md.m, md.r));
        const CarrierLinkConfig lc = linkCfg(s.ofdm, idx);
        std::printf("  %s: preamble long syms %u, frame symbols %u, preamble %zu samples\n", md.n,
                    static_cast<unsigned>(lc.air.preamble_long_syms), static_cast<unsigned>(lc.air.frame.symbols),
                    static_cast<size_t>(carrierPreambleSamples(lc)));
        const std::vector<float> dev = txDevice(ca, lc, nfr, 41, true, s.fcA);
        const ComplexBuf chain = rxBaseband(ca, lc, dev, prx, s.fcA);
        ComplexBuf direct = makeFrames(lc, nfr, 41);
        direct.resize(direct.size() + 5 * carrierPreambleSamples(lc), ComplexSample(0.f, 0.f));
        for (int which = 0; which < 2; ++which) {
            const ComplexBuf& x = which ? direct : chain;
            double pw = 0.0;
            const size_t npw = x.size() * 9 / 10;
            for (size_t i = 0; i < npw; ++i) pw += std::norm(x[i]);
            pw /= static_cast<double>(npw);
            for (double lv : levels) {
                ComplexBuf y = x;
                if (lv < 900.0) {
                    std::mt19937 rng(77);
                    std::normal_distribution<double> nd(0.0, 1.0);
                    const double sg = std::sqrt(noiseSigma2(lc, pw, lv) / 2.0);
                    for (auto& v : y) v += ComplexSample(static_cast<float>(sg * nd(rng)), static_cast<float>(sg * nd(rng)));
                }
                CarrierRx rx(lc);
                for (size_t i = 0; i < y.size(); i += 1000) rx.process(y.data() + i, std::min<size_t>(1000, y.size() - i));
                const CarrierRxStats st = rx.stats();
                std::printf("    %s %-6s Es/N0 %6.1f: acq %llu lost %llu frames %llu missed %llu cw %llu ok %llu retunes %llu realigned %llu\n",
                            md.n, which ? "direct" : "chain", lv, (unsigned long long)st.acquisitions, (unsigned long long)st.locks_lost,
                            (unsigned long long)st.frames, (unsigned long long)st.preambles_missed, (unsigned long long)st.codewords,
                            (unsigned long long)st.codewords_ok, (unsigned long long)st.drift_retunes, (unsigned long long)st.window_realigned);
                if (std::getenv("GW_NBB_FRAMEDETAIL")) {
                    for (const CarrierRxFrame& f : rx.takeFrames())
                        std::printf("      frame: preamble %d word_ok %d cw %u ok %u evm %.1f snr %.1f samples %zu\n",
                                    f.had_preamble ? 1 : 0, f.word_ok ? 1 : 0, f.stream.completed, f.stream.decoded,
                                    static_cast<double>(f.evm_db), static_cast<double>(f.snr_db), f.samples);
                }
                std::fflush(stdout);
            }
        }
    }
}

// Every section, in the order a run takes them. A section in the default run belongs to one of the
// ctest entries of tests/CMakeLists.txt, which hands the names it registers back to --covers; the
// others run only when named.
struct Section {
    const char* name;
    void (*fn)();
    bool in_default;
};

const Section kSections[] = {
    {"rate", testRate, true},
    {"capture", testCapture, true},
    {"exact", testExact, true},
    {"plan", testPlan, true},
    {"plancache", testPlanCache, true},
    {"foreign", testForeign, true},
    {"pass", testPass, true},
    {"stop", testStop, true},
    {"delay", testDelay, true},
    {"block", testBlock, true},
    {"agc", [] { testSquelch(); testAgc(); }, true},
    {"wide", testWide, true},
    {"widefloor", testWideFloor, true},
    {"retune", testRetune, true},
    {"tx", testTx, true},
    {"refuse", testRefuse, true},
    {"loop", testLoop, true},
    {"composite", testComposite, true},
    {"neighbor", testNeighbor, true},
    {"neighborshort", testNeighborShort, true},
    {"modefloor", testModeFloor, true},
    {"modefloorqpsk", testModeFloorQpsk, true},
    {"modefloorcp64", testModeFloorCp64, true},
    {"modefloorcp32", testModeFloorCp32, true},
    {"modefloorcontrols", testModeFloorControls, true},
    {"modefloorbounds", testModeFloorBounds, true},
    {"modefloorbound24", testModeFloorBound24, true},
    {"modefloorboundsteps", testModeFloorBoundSteps, true},
    {"mixed", testMixedModes, true},
    {"mixedswapped", testMixedModesSwapped, true},
    {"calib", testRxCalibration, true},
    {"unlike", testUnlike, true},
    {"mix", testMixImage, true},
    {"skirt", testSkirt, true},
    {"wideacq", testWideAcquire, true},
    {"cost", testCost, false},
    {"straddle", testStraddle, false},
    {"nbb", testNbBAlone, false},
    {"wacq", testWideLockDiag, false},
    // The ungated neighbor-gap table over the whole grid (14 frames a point): with --full, or
    // when named.
    {"sweep", [] {
         for (const NeighborSetup& s : neighborConfigs()) printNeighbor(s, modeQpsk12(), 14, gapGrid(planGapMinSpacings(s)));
     }, false},
};

// The names given must be the sections of the default run, each of them once.
int checkCovers(const std::vector<std::string>& given) {
    int bad = 0;
    for (const Section& s : kSections) {
        const auto n = std::count(given.begin(), given.end(), std::string(s.name));
        if (s.in_default && n != 1) {
            std::printf("  FAIL: section %s is in %d registered entries, not 1\n", s.name, static_cast<int>(n));
            ++bad;
        }
    }
    for (const std::string& g : given) {
        const bool known = std::any_of(std::begin(kSections), std::end(kSections),
                                       [&](const Section& s) { return s.in_default && g == s.name; });
        if (!known) {
            std::printf("  FAIL: registered name %s is not a section of the default run\n", g.c_str());
            ++bad;
        }
    }
    std::printf("%zu registered names, %d failures\n", given.size(), bad);
    return bad ? 1 : 0;
}

int main(int argc, char** argv) {
    std::vector<std::string> want;
    bool full = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--list") == 0) {
            for (const Section& s : kSections) std::printf("%s%s\n", s.name, s.in_default ? "" : " (named only)");
            return 0;
        }
        if (std::strcmp(argv[i], "--covers") == 0)
            return checkCovers(std::vector<std::string>(argv + i + 1, argv + argc));
        if (std::strcmp(argv[i], "--full") == 0) full = true;
        else want.emplace_back(argv[i]);
    }
    // The whole --full run is about ten minutes on this machine and holds about 1.5 GB at its
    // peak (the composite section). It also runs as four parts, each a named group of sections at
    // the --full sizes, none over about four minutes; a group name implies --full:
    //   full1: rate capture exact plan plancache foreign pass stop delay block agc wide widefloor retune
    //          tx refuse loop composite skirt   (about 1 minute)
    //   full2: neighbor neighborshort            (2 to 4 minutes)
    //   full3: the modefloor sections, mixed mixedswapped calib unlike   (about 4 minutes)
    //   full4: wideacq sweep                     (3 to 4 minutes)
    {
        std::vector<std::string> expanded;
        for (const std::string& w : want) {
            if (w == "full1") {
                for (const char* n : {"rate", "capture", "exact", "plan", "plancache", "foreign", "pass", "stop", "delay", "block",
                                      "agc", "wide", "widefloor", "retune", "tx", "refuse", "loop", "composite", "skirt"})
                    expanded.emplace_back(n);
                full = true;
            } else if (w == "full2") { expanded.emplace_back("neighbor"); expanded.emplace_back("neighborshort"); full = true; }
            else if (w == "full3") {
                for (const char* n : {"modefloor", "modefloorqpsk", "modefloorcp64", "modefloorcp32", "modefloorcontrols", "modefloorbounds",
                                      "modefloorbound24", "modefloorboundsteps", "mixed", "mixedswapped", "calib", "unlike"}) expanded.emplace_back(n);
                full = true;
            } else if (w == "full4") { expanded.emplace_back("wideacq"); expanded.emplace_back("sweep"); full = true; }
            else expanded.push_back(w);
        }
        want = expanded;
    }
    for (const std::string& w : want) {
        if (std::none_of(std::begin(kSections), std::end(kSections), [&](const Section& s) { return w == s.name; })) {
            std::printf("channelizer_test: no section named %s (--list prints them)\n", w.c_str());
            return 2;
        }
    }
    g_full = full;
    auto on = [&](const Section& s) {
        if (!want.empty()) return std::find(want.begin(), want.end(), std::string(s.name)) != want.end();
        // With no name: the default run, and with --full the neighbor-gap table as well.
        return s.in_default || (full && std::strcmp(s.name, "sweep") == 0);
    };
    std::printf("channelizer_test: %s run\n", full ? "full" : "default");
    try {
        for (const Section& s : kSections) {
            if (!on(s)) continue;
            // Each section is timed so the cost of a section is visible in the log.
            const auto t0 = std::chrono::steady_clock::now();
            s.fn();
            std::printf("    [section %s: %.1f s]\n", s.name,
                        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
            std::fflush(stdout);
        }
    } catch (const std::exception& e) {
        std::printf("EXCEPTION: %s\n", e.what());
        return 2;
    }
    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
