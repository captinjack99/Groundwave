/**
 * @file channelizer_test.cpp
 * @brief The per-carrier channelizer: rate factors, the filter plan, passband,
 *        stopband, group delay, block independence, squelch and AGC, the wide
 *        and narrow filters, retune, the transmit lead-in and lead-out, the
 *        neighbor and composite gates, and the loopback through CarrierTx and
 *        CarrierRx at integer and rational rate ratios.
 *
 * Usage: channelizer_test [section ...]   (no argument runs every section)
 * Sections: rate plan foreign pass stop delay block agc wide retune tx
 *           refuse loop neighbor composite
 * `channelizer_test sweep` prints the neighbor loss table without gates.
 */
#include "channelizer.hpp"

#include "band_plan.hpp"
#include "carrier_link.hpp"
#include "soundcard_modem.hpp"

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
    const CarrierPlan p = derivePlan(192000, s);
    if (!p.ok || p.decimation != 16 || p.ofdm.sample_rate != 12000) {
        std::printf("case B: derivePlan did not give M = 16 at 12 kHz: ok=%d M=%u rate=%u (%s)\n",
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

std::vector<Case> allCases() { return {caseA(), caseB(), caseC(), caseD(), caseE()}; }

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
uint8_t modeBpsk12x4() { return static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_2, 4)); }

CarrierLinkConfig linkCfg(const OFDMParams& o, uint8_t mode) {
    CarrierLinkConfig c = makeCarrierLinkConfig(o, modeBpsk12x4(), 0.100, 1.0);
    c.tx_mode = mode;
    const std::string why = validateCarrierLinkConfig(c);
    if (!why.empty()) {
        std::printf("link configuration refused: %s\n", why.c_str());
        std::exit(2);
    }
    return c;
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
    uint64_t frames = 0, codewords = 0, ok = 0, pls_failed = 0;
    double evm_lin = 0.0;   // mean over decoded frames
    size_t evm_n = 0;
    double evmDb() const { return evm_n ? db10(evm_lin / static_cast<double>(evm_n)) : 0.0; }
};

LinkResult decode(const CarrierLinkConfig& cfg, const ComplexBuf& bb) {
    CarrierRx rx(cfg);
    const size_t chunk = 1000;
    for (size_t i = 0; i < bb.size(); i += chunk)
        rx.process(bb.data() + i, std::min(chunk, bb.size() - i));
    LinkResult r;
    const CarrierRxStats st = rx.stats();
    r.locked = st.acquisitions > 0;
    r.frames = st.frames;
    r.codewords = st.codewords;
    r.ok = st.codewords_ok;
    r.pls_failed = st.pls_failed;
    for (const CarrierRxFrame& f : rx.takeFrames()) {
        if (std::isfinite(f.evm_db)) { r.evm_lin += std::pow(10.0, f.evm_db / 10.0); ++r.evm_n; }
    }
    return r;
}

// Real device-rate samples of one burst of `nframes` frames.
std::vector<float> txDevice(const Case& c, const CarrierLinkConfig& cfg, size_t nframes,
                            uint32_t seed, bool ramp, double center_hz,
                            ChannelFilterPlan* plan_out = nullptr) {
    const ChannelFilterPlan p = planOf(c, false);
    if (!p.ok) { std::printf("tx plan refused: %s\n", p.refusal.c_str()); std::exit(2); }
    if (plan_out) *plan_out = p;
    TxChannelizerConfig t;
    t.filters = p;
    t.center_hz = center_hz;
    t.short_period_samples = c.ofdm.fft_size / 4;
    t.fft_size = c.ofdm.fft_size;
    t.ramp_s = ramp ? channelizer::kDefaultRampSeconds : 0.0;
    TxChannelizer tx(t);
    const ComplexBuf frames = makeFrames(cfg, nframes, seed);
    std::vector<float> out;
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

LinkResult rxDecode(const Case& c, const CarrierLinkConfig& cfg, const std::vector<float>& dev,
                    const ChannelFilterPlan& rxplan, double center_hz) {
    RxChannelizerConfig rc = rxCfg(c, rxplan, false);
    rc.center_hz = center_hz;
    rc.agc = ChannelAgcConfig();
    RxChannelizer rx(rc);
    std::vector<float> in = dev;
    in.resize(dev.size() + static_cast<size_t>(5.0 * static_cast<double>(carrierPreambleSamples(cfg)) *
                                               static_cast<double>(c.fd) / static_cast<double>(c.fo)), 0.f);
    ComplexBuf bb, out;
    const size_t chunk = 4096;
    for (size_t i = 0; i < in.size(); i += chunk) {
        rx.process(in.data() + i, std::min(chunk, in.size() - i), out);
        bb.insert(bb.end(), out.begin(), out.end());
    }
    return decode(cfg, bb);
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
    const std::string unsup =
        "The device rate of %u Hz and the OFDM rate of %u Hz have the ratio %u/%u, which the "
        "channelizer does not convert: the device rate must be a whole multiple of the OFDM "
        "rate up to 64, or the reduced ratio must have a numerator above 1 and both terms at "
        "most 160. Choose an OFDM rate that divides the device rate.";
    auto expect = [&](uint32_t fd, uint32_t fo, uint32_t up, uint32_t down) {
        char b[600];
        std::snprintf(b, sizeof(b), unsup.c_str(), fd, fo, up, down);
        return std::string(b);
    };
    const RateFactor a = planRateFactor(48000, 44101);
    check(!a.ok && a.refusal == expect(48000, 44101, 44101, 48000), "48000/44101 refused, sentence");
    const RateFactor b = planRateFactor(65000, 1000);
    check(!b.ok && b.refusal == expect(65000, 1000, 1, 65), "M = 65 refused, sentence");
    // Old sentence for a whole multiple above 64 said "the two terms of the reduced ratio must
    // be at most 160", which 1 and 96 satisfy: it refused a pair the sentence allowed.
    const RateFactor w = planRateFactor(384000, 4000);
    check(!w.ok && w.up == 1 && w.down == 96 && w.refusal == expect(384000, 4000, 1, 96),
          "384000/4000 (1/96) refused, sentence says a numerator above 1 is needed");
    check(w.refusal.find("numerator above 1") != std::string::npos &&
              w.refusal.find("two terms") == std::string::npos,
          "the 1/96 sentence no longer claims the terms rule allows it");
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
        const CarrierLinkConfig lc = linkCfg(c.ofdm, modeQpsk12());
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
        const ComplexBuf frames = makeFrames(lc, 2, 9);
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
        q.device_rate_hz = 48000; q.ofdm_rate_hz = 44101;
        const ChannelFilterPlan pp = planChannelFilters(q);
        check(!pp.ok && pp.refusal == planRateFactor(48000, 44101).refusal, "plan returns the rate refusal as is");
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
double evmThroughModem(const Case& c, const CarrierLinkConfig& cfg, const ComplexBuf& frames) {
    ModemConfig m;
    m.sample_rate = c.fd;
    m.center_freq = static_cast<float>(c.fc);
    m.loopback = true;
    if (c.fd != c.fo) { m.enable_resampler = true; m.ofdm_sample_rate = c.fo; }
    SoundcardModem modem(m, c.ofdm);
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
    const LinkResult r = decode(cfg, bb);
    return r.evmDb();
}

void testLoop() {
    std::printf("=== 8: loopback through the channelizers ===\n");
    const uint8_t modes[] = {modeQpsk12(), modeQam64_23()};
    const char* mnames[] = {"QPSK 1/2", "64-QAM 2/3"};
    for (const Case& c : allCases()) {
        for (int mi = 0; mi < 2; ++mi) {
            const CarrierLinkConfig lc = linkCfg(c.ofdm, modes[mi]);
            ChannelFilterPlan p;
            const std::vector<float> dev = txDevice(c, lc, 12, 17, true, c.fc, &p);
            const LinkResult r = rxDecode(c, lc, dev, p, c.fc);
            std::printf("  %-22s %-10s frames %llu codewords %llu ok %llu pls_failed %llu EVM %.1f dB\n",
                        c.name.c_str(), mnames[mi], static_cast<unsigned long long>(r.frames),
                        static_cast<unsigned long long>(r.codewords), static_cast<unsigned long long>(r.ok),
                        static_cast<unsigned long long>(r.pls_failed), r.evmDb());
            check(r.locked && r.frames >= 8, c.name + ": locked and decoded frames");
            check(r.codewords == r.ok && r.pls_failed == 0, c.name + " " + mnames[mi] + ": zero failed codewords");
            if (mi == 0) {
                const bool legacy = (c.fd == c.fo && c.name[0] != 'B') || c.name[0] == 'C' || c.name[0] == 'D';
                if (c.name[0] == 'A' || c.name[0] == 'E') {
                    const ComplexBuf frames = makeFrames(lc, 12, 17);
                    const double old = evmThroughModem(c, lc, frames);
                    std::printf("  %-22s EVM through SoundcardModem %.1f dB, through the channelizers %.1f dB\n",
                                c.name.c_str(), old, r.evmDb());
                    check(r.evmDb() <= old + 0.5, c.name + ": EVM no worse than SoundcardModem + 0.5 dB");
                } else {
                    check(r.evmDb() <= -30.0, c.name + num(": EVM %.1f dB is at most -30 dB", r.evmDb()));
                }
                (void)legacy;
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
                            bool force_when_refused) {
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
    // Both carriers use the plan without a foreign edge on the transmit side.
    const std::vector<float> a = txDevice(ca, lc, nframes, 21, true, s.fcA);
    std::vector<float> b = txDevice(cb, lc, nframes + 3, 22, true, fcB);
    // B starts a little before A and at an unrelated sample offset.
    std::vector<float> sum(a.size() + 2000, 0.f);
    const size_t off_b = 37;
    for (size_t k = 0; k < sum.size() && k + off_b < b.size() + off_b; ++k) {
        float v = (k < a.size()) ? a[k] : 0.f;
        if (k >= off_b && k - off_b < b.size()) v += b[k - off_b];
        sum[k] = v;
    }
    const LinkResult alone = rxDecode(ca, lc, a, prx, s.fcA);
    const LinkResult with = rxDecode(ca, lc, sum, prx, s.fcA);
    np.evm_alone_db = alone.evmDb();
    np.evm_with_db = with.evmDb();
    const double ea = std::pow(10.0, np.evm_alone_db / 10.0), ew = std::pow(10.0, np.evm_with_db / 10.0);
    np.i_over_s_db = (ew > ea) ? db10(ew - ea) : -200.0;
    np.cw = with.codewords;
    np.bad_cw = with.codewords - with.ok;
    return np;
}

NeighborSetup withCp(NeighborSetup s, size_t cp) {
    s.ofdm.cp_samples = static_cast<uint32_t>(cp);
    s.name += " CP " + std::to_string(cp);
    return s;
}

std::vector<NeighborSetup> neighborConfigs() {
    const NeighborSetup a = nbA(), b = nbB();
    return {withCp(a, 32), withCp(a, 64), withCp(a, 128), withCp(b, 8), withCp(b, 16), withCp(b, 32), withCp(b, 64)};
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
ComplexBuf rxBaseband(const Case& c, const CarrierLinkConfig& cfg, const std::vector<float>& dev,
                      const ChannelFilterPlan& rxplan, double center_hz) {
    RxChannelizerConfig rc = rxCfg(c, rxplan, false);
    rc.center_hz = center_hz;
    rc.agc = ChannelAgcConfig();
    RxChannelizer rx(rc);
    std::vector<float> in = dev;
    in.resize(dev.size() + static_cast<size_t>(5.0 * static_cast<double>(carrierPreambleSamples(cfg)) *
                                               static_cast<double>(c.fd) / static_cast<double>(c.fo)), 0.f);
    ComplexBuf bb, out;
    const size_t chunk = 4096;
    for (size_t i = 0; i < in.size(); i += chunk) {
        rx.process(in.data() + i, std::min(chunk, in.size() - i), out);
        bb.insert(bb.end(), out.begin(), out.end());
    }
    return bb;
}

// Time-domain noise variance for a data-cell Es/N0, the convention of carrier_link_test.
double noiseSigma2(const CarrierLinkConfig& cfg, double payload_power, double esn0_db) {
    const SubcarrierAllocation a = computeAllocation(cfg.ofdm);
    const double g = std::pow(10.0, cfg.ofdm.pilot_boost_db / 10.0);
    const double carriers = static_cast<double>(a.dataCount()) + g * static_cast<double>(a.pilotCount());
    return payload_power * static_cast<double>(cfg.ofdm.fft_size) / (carriers * std::pow(10.0, esn0_db / 10.0));
}

// Codeword loss with the neighbor at the 64-QAM 2/3 1 % point plus 0.2 dB against
// without it at the 1 % point, the same noise realization scaled (paired).
void ferCheck(const NeighborSetup& s, int k, size_t nframes) {
    const double th = 14.93;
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
    const std::vector<float> a = txDevice(ca, lc, nframes, 41, true, s.fcA);
    const std::vector<float> b = txDevice(cb, lc, nframes + 3, 42, true, fcB);
    std::vector<float> sum(a.size() + 2000, 0.f);
    for (size_t i = 0; i < sum.size(); ++i) {
        float v = (i < a.size()) ? a[i] : 0.f;
        if (i >= 37 && i - 37 < b.size()) v += b[i - 37];
        sum[i] = v;
    }
    ComplexBuf bb_alone = rxBaseband(ca, lc, a, prx, s.fcA);
    ComplexBuf bb_with = rxBaseband(ca, lc, sum, prx, s.fcA);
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
    const LinkResult alone = decode(lc, noisy(bb_alone, th, 77));
    const LinkResult with = decode(lc, noisy(bb_with, th + 0.2, 77));
    const double bad_a = static_cast<double>(alone.codewords - alone.ok), bad_w = static_cast<double>(with.codewords - with.ok);
    std::printf("  %s, gap %d spacings (%.1f Hz): 64-QAM 2/3, %zu frames: alone at %.2f dB lost %.0f of %llu codewords; "
                "with the neighbor at %.2f dB lost %.0f of %llu%s",
                s.name.c_str(), k, k * sp, nframes, th, bad_a, static_cast<unsigned long long>(alone.codewords),
                th + 0.2, bad_w, static_cast<unsigned long long>(with.codewords), "\n");
    check(alone.codewords > 1000 && with.codewords > 1000, s.name + ": FER check decoded enough codewords");
    check(bad_w <= bad_a + 2.0 * std::sqrt(bad_a + 1.0),
          s.name + ": the neighbor costs under 0.2 dB at the 64-QAM 2/3 threshold (codeword loss)");
}

void testNeighbor() {
    std::printf("=== 9: neighbor carrier ===\n");
    const uint8_t mode = modeQpsk12();
    // Threshold figure (Es/N0, dB) of the most demanding mode this test covers:
    // 64-QAM 2/3 at 1 % codeword loss through CarrierTx and CarrierRx, kLoss1 in
    // tests/carrier_link_test.cpp. A neighbor that adds interference I to the noise
    // N at the threshold costs 10 log10(1 + I/N) dB; 0.2 dB is I/N = 0.047, so the
    // interference must stay at least threshold + 13.3 dB below the signal.
    const double snr_th = 14.93;
    const double gate_db = -(snr_th + 13.3);
    std::printf("  gate: interference at most %.1f dB below the signal (64-QAM 2/3 threshold %.2f dB + 13.3 dB)\n",
                -gate_db, snr_th);
    for (const NeighborSetup& s : neighborConfigs()) {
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
        if (kg >= 0) ferCheck(s, kg, g_full ? 200 : 45);
        std::printf("    [codeword-loss check %.1f s]\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t_fer).count());
        if (kmin >= 0) {
            // The interference rule alone, with no one-spacing margin (spacing 0), against
            // the measurement at the filter plan's own minimum gap: where the neighbor's
            // transmit image takes the measurement over the gate (FFT 64 at 12 kHz with a
            // prefix of 8 or 16 samples, -25.6 and -25.0 dB), the rule refuses by the
            // image; elsewhere it accepts. The rule's figure is within 1.5 dB of what the
            // two carriers measure at the gap past it (-28.6 against -29.1 dB there).
            bool fits = true;
            const NeighborGapCheck cg = checkNeighborGap(neighborRequest(s, kmin * sp, &fits), 0.0);
            const NeighborPoint at_min = neighborPoint(s, kmin * sp, mode, g_full ? 10 : 4, true);
            const bool measured_ok = at_min.i_over_s_db <= gate_db;
            std::printf("    at the filter plan's minimum gap: measured %.1f dB, rule %.1f dB (%s)%c", at_min.i_over_s_db,
                        cg.combined_db, cg.ok ? "accepts" : (cg.image_limited ? "refuses by the image" : "refuses"), 10);
            check(cg.ok == measured_ok && (cg.ok || cg.image_limited),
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

// ---------------------------------------------------------------------------
// Acquisition next to a neighbor, through the wide filter
// ---------------------------------------------------------------------------

// Baseband of the receive channelizer started wide (the filter used while the
// receiver searches), padded the way rxDecode pads.
ComplexBuf rxBasebandWide(const Case& c, const CarrierLinkConfig& cfg, const std::vector<float>& dev,
                          const ChannelFilterPlan& rxplan, double center_hz) {
    RxChannelizerConfig rc = rxCfg(c, rxplan, false);
    rc.center_hz = center_hz;
    rc.agc = ChannelAgcConfig();
    rc.start_wide = true;
    RxChannelizer rx(rc);
    std::vector<float> in = dev;
    in.resize(dev.size() + static_cast<size_t>(5.0 * static_cast<double>(carrierPreambleSamples(cfg)) *
                                               static_cast<double>(c.fd) / static_cast<double>(c.fo)), 0.f);
    ComplexBuf bb, out;
    const size_t chunk = 4096;
    for (size_t i = 0; i < in.size(); i += chunk) {
        rx.process(in.data() + i, std::min(chunk, in.size() - i), out);
        bb.insert(bb.end(), out.begin(), out.end());
    }
    return bb;
}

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
        if (r.frames >= 1 && r.codewords > 0 && r.ok == r.codewords) ++t.framed;
    };
    for (int t = 0; t < trials; ++t) {
        const uint32_t sa = 500 + 2 * static_cast<uint32_t>(t), sb = 501 + 2 * static_cast<uint32_t>(t);
        const std::vector<float> a = txDevice(ca, lc, 2, sa, true, s.fcA + 0.8 * R);
        const std::vector<float> b = txDevice(cb, lc, 2, sb, true, fcB - 0.8 * R);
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
        tally(res.alone, decode(lr, noisy(bb_alone, ns)));
        tally(res.with_eq, decode(lr, noisy(rxBasebandWide(ca, lr, mix(true, 1.0), prx, s.fcA), ns)));
        tally(res.with_hi, decode(lr, noisy(rxBasebandWide(ca, lr, mix(true, 3.1623), prx, s.fcA), ns)));
        // A silent: anything the receiver acquires is the neighbor.
        auto bonly = [&](double gb, WideTally& tt) {
            const LinkResult r = decode(lr, noisy(rxBasebandWide(ca, lr, mix(false, gb), prx, s.fcA), ns));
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

void testWideAcquire() {
    std::printf("=== 9b: acquisition next to a neighbor, wide filter ===\n");
    const uint8_t mode = modeQpsk12();
    const double esn0 = 2.38 + 3.0;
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
    // the plan is refused there; this section uses a cyclic prefix of 64 samples.
    Case c = caseB();
    {
        ChannelFilterRequest q8 = requestOf(c, false);
        q8.foreign_edge_hz = c.fc - 59400.0;
        q8.foreign_source = StopEdgeSource::KeepOut;
        const ChannelFilterPlan p8 = planChannelFilters(q8);
        check(!p8.ok && p8.refusal.find("cyclic prefix of 8 samples allows") != std::string::npos,
              "composite keep-out at cyclic prefix 8 is refused: " + p8.refusal);
    }
    c.ofdm.cp_samples = 64;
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
    const CarrierLinkConfig lc = linkCfg(c.ofdm, modeQpsk12());
    const std::vector<float> dev = txDevice(c, lc, g_full ? 80 : 24, 31, true, c.fc);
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
    std::vector<float> zeros(dev.size(), 0.f), comp;
    {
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
    std::vector<float> comp_only(comp.size());
    for (size_t k = 0; k < comp.size(); ++k) comp_only[k] = static_cast<float>(scale) * comp[k];
    runRx(comp_only, true, carrier_level - 10.0, carrier_level - 15.0, nullptr, nullptr, &opened);
    check(!opened, "the composite alone never opens a squelch set 10 dB below the carrier");
    bool opened_carrier = false;
    runRx(dev, true, carrier_level - 10.0, carrier_level - 15.0, nullptr, nullptr, &opened_carrier);
    check(opened_carrier, "the carrier does open it");
}

} // anonymous

int main(int argc, char** argv) {
    std::vector<std::string> want;
    bool full = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--full") == 0) full = true;
        else want.emplace_back(argv[i]);
    }
    g_full = full;
    auto on = [&](const char* name) {
        if (want.empty()) return true;
        for (const auto& w : want) if (w == name) return true;
        return false;
    };
    // Each section is timed so the cost of a section is visible in the log.
    auto run = [&](const char* name, void (*fn)()) {
        if (!on(name)) return;
        const auto t0 = std::chrono::steady_clock::now();
        fn();
        std::printf("    [section %s: %.1f s]\n", name,
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    };
    std::printf("channelizer_test: %s run\n", full ? "full" : "default");
    try {
        run("rate", testRate);
        run("plan", testPlan);
        run("foreign", testForeign);
        run("pass", testPass);
        run("stop", testStop);
        run("delay", testDelay);
        run("block", testBlock);
        run("agc", [] { testSquelch(); testAgc(); });
        run("wide", testWide);
        run("widefloor", testWideFloor);
        run("retune", testRetune);
        run("tx", testTx);
        run("refuse", testRefuse);
        run("loop", testLoop);
        run("composite", testComposite);
        run("neighbor", testNeighbor);
        run("wideacq", testWideAcquire);
        // The ungated neighbor-gap table over the whole grid (14 frames a point):
        // with --full, or when named.
        if (full || !want.empty()) run("sweep", [] {
            for (const NeighborSetup& s : neighborConfigs()) printNeighbor(s, modeQpsk12(), 14, gapGrid(planGapMinSpacings(s)));
        });
    } catch (const std::exception& e) {
        std::printf("EXCEPTION: %s\n", e.what());
        return 2;
    }
    std::printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
