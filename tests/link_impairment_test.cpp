/**
 * @file link_impairment_test.cpp
 * @brief Receiver behavior under the two impairments every real sound-card
 *        link has and a sample-exact loopback never shows: a fractional-sample
 *        delay (or a drifting sample clock) and a small carrier offset.
 *
 * The receiver is driven the way the engine drives it: the FFT window half a
 * cyclic prefix early, the Wiener estimator on (and off), sample-rate
 * measurement on, fine timing on with its slips applied to the read pointer,
 * and the phase PLL only where a case asks for it. All streams are complex
 * baseband and noiseless unless a case says otherwise. EVM is measured
 * against the TRANSMITTED constellation points.
 *
 *  1. Fractional delay 0.0 .. 0.9 in steps of 0.1 through an own windowed-sinc
 *     FIR, nine numerologies, Wiener on and off. The tracking window search
 *     used to pick an alias of the pilot grid at some fractions (the
 *     matched-filter peak of a grid repeats every N/S samples and the
 *     run-to-run phase picks the winner), rotating every data carrier.
 *  2. Clock drift of +100 and -100 ppm over 600 symbols, through an own
 *     windowed-sinc resampler: the delay sweeps through every fraction, and
 *     the fine-timing slips have to keep the window inside the prefix.
 *  3. Carrier offsets from 0.05 Hz to 20 Hz, both signs, at FFT 256 and 1024,
 *     Wiener on and off, PLL off and on. Offsets under 0.8 % of the carrier
 *     spacing used to be zeroed; the Wiener estimator's temporal smoothing
 *     then turned them into a fixed rotation and amplitude error.
 *  4. One noisy case (64-QAM, 1 Hz offset, 25 dB per active carrier) so the
 *     offset handling is not only a noiseless result.
 *  5. An offset that appears after acquisition (the preamble is clean), with
 *     the PLL on: the Wiener smoother has to follow the per-symbol rotation.
 *
 * Run with:  ./link_impairment_test
 *             ./link_impairment_test trace <ppm> <fft> <bw_hz> <est 0=Wiener 1=off 2=auto>
 *             (diagnostic: per-symbol EVM and window delay of one drift run)
 * Exits non-zero if any assertion fails.
 */

#include "types.hpp"
#include "ofdm.hpp"
#include "symbol_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <cstdint>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_passed = 0;
int g_failed = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) { ++g_passed; std::printf("  [PASS] %s\n", (msg).c_str()); } \
        else      { ++g_failed; std::printf("  [FAIL] %s\n", (msg).c_str()); } \
    } while (0)

constexpr double kPi = 3.14159265358979323846;

// --------------------------------------------------------------------------
// Signal helpers
// --------------------------------------------------------------------------

double blackmanHarris(double u) {            // u in (0,1), zero outside
    if (u <= 0.0 || u >= 1.0) return 0.0;
    return 0.35875 - 0.48829 * std::cos(2 * kPi * u) +
           0.14128 * std::cos(4 * kPi * u) - 0.01168 * std::cos(6 * kPi * u);
}

// y[i] = x(i - d): a fractional delay of d samples (0 <= d < 1), 193-tap
// Blackman-Harris windowed sinc with unit DC gain. The ripple of this FIR
// near the band edge is the floor of every EVM below.
ComplexBuf fracDelay(const ComplexBuf& x, double d) {
    if (d == 0.0) return x;
    const int K = 96;
    std::vector<double> h(2 * K + 1);
    double sum = 0.0;
    for (int n = -K; n <= K; ++n) {
        const double t = n - d;
        const double s = (std::fabs(t) < 1e-12) ? 1.0 : std::sin(kPi * t) / (kPi * t);
        h[static_cast<size_t>(n + K)] = s * blackmanHarris((t + K + 0.5) / (2.0 * K + 1.0));
        sum += h[static_cast<size_t>(n + K)];
    }
    for (auto& v : h) v /= sum;
    ComplexBuf y(x.size());
    const long len = static_cast<long>(x.size());
    for (long i = 0; i < len; ++i) {
        double re = 0.0, im = 0.0;
        for (int n = -K; n <= K; ++n) {
            const long j = i - n;
            if (j < 0 || j >= len) continue;
            const double w = h[static_cast<size_t>(n + K)];
            re += w * x[static_cast<size_t>(j)].real();
            im += w * x[static_cast<size_t>(j)].imag();
        }
        y[static_cast<size_t>(i)] =
            ComplexSample(static_cast<float>(re), static_cast<float>(im));
    }
    return y;
}

// y[m] = x(m * ratio): a sample clock that runs 1/ratio times as fast as the
// transmitter's. 97-tap Blackman-Harris windowed sinc evaluated per output
// sample, normalised to unit DC gain.
ComplexBuf resampleBy(const ComplexBuf& x, double ratio) {
    const int K = 48;
    const long len = static_cast<long>(x.size());
    const long out_len = static_cast<long>(static_cast<double>(len - K - 2) / ratio);
    ComplexBuf y(static_cast<size_t>(std::max<long>(out_len, 0)));
    for (long m = 0; m < out_len; ++m) {
        const double t  = static_cast<double>(m) * ratio;
        const long   i0 = static_cast<long>(std::floor(t));
        const double d  = t - static_cast<double>(i0);
        const double sd = std::sin(kPi * d);
        double re = 0.0, im = 0.0, wsum = 0.0;
        for (int n = -K + 1; n <= K; ++n) {
            const long j = i0 + n;
            if (j < 0 || j >= len) continue;
            const double u = static_cast<double>(n) - d;          // distance
            const double s = (std::fabs(u) < 1e-12)
                ? 1.0
                : ((n & 1) ? sd : -sd) / (kPi * u);
            const double w = s * blackmanHarris((u + K) / (2.0 * K));
            re += w * x[static_cast<size_t>(j)].real();
            im += w * x[static_cast<size_t>(j)].imag();
            wsum += w;
        }
        y[static_cast<size_t>(m)] = ComplexSample(static_cast<float>(re / wsum),
                                                  static_cast<float>(im / wsum));
    }
    return y;
}

void rotateCarrier(ComplexBuf& x, double hz, double fs) {
    if (hz == 0.0) return;
    for (size_t n = 0; n < x.size(); ++n) {
        const double a = std::fmod(2.0 * kPi * hz * static_cast<double>(n) / fs, 2.0 * kPi);
        x[n] *= ComplexSample(static_cast<float>(std::cos(a)),
                              static_cast<float>(std::sin(a)));
    }
}

struct Tx {
    ComplexBuf stream;       // preamble + payload + two silent symbols
    ComplexBuf points;       // transmitted data-carrier points, in order
    size_t     pre_len = 0;
    size_t     nd      = 0;  // data carriers per symbol
    size_t     nsym    = 0;
    double     payload_power = 0.0;   // mean |x|^2 over the payload
    size_t     n_active = 0;          // data + pilot carriers
};

Tx buildTx(const OFDMParams& p, size_t nsym, uint32_t seed) {
    Tx t;
    OFDMModulator mod(p);
    SymbolMapper  mapper(p.modulation);
    t.nd   = mod.dataSubcarriers();
    t.nsym = nsym;
    const size_t bits = t.nd * mapper.bitsPerSymbol() * nsym;
    std::vector<uint8_t> payload((bits + 7) / 8);
    std::mt19937 rng(seed);
    for (auto& b : payload) b = static_cast<uint8_t>(rng() & 0xFF);
    mapper.mapBytes(payload.data(), bits, t.points);

    const ComplexBuf pre = mod.generatePreamble();
    ComplexBuf body;
    mod.modulateSymbols(t.points.data(), t.points.size(), body);
    t.pre_len = pre.size();
    t.stream  = pre;
    t.stream.insert(t.stream.end(), body.begin(), body.end());
    t.stream.insert(t.stream.end(), 2 * p.symbolLength(), ComplexSample(0.f, 0.f));

    double e = 0.0;
    for (const ComplexSample& s : body) e += static_cast<double>(std::norm(s));
    t.payload_power = body.empty() ? 0.0 : e / static_cast<double>(body.size());
    OFDMDemodulator probe(p);
    t.n_active = probe.allocation().dataCount() + probe.allocation().pilotCount();
    return t;
}

// Channel estimator under test: 0 = Wiener forced on, 1 = local interpolation
// only (no MMSE), 2 = Wiener with the engine's automatic per-preamble choice.
constexpr int kEstimators = 3;
const char* estName(int e) {
    return e == 0 ? "Wiener on" : (e == 1 ? "Wiener off" : "Wiener auto");
}

struct RunOpts {
    int    est    = 0;
    bool   pll    = false;
    size_t nsym   = 48;
    std::vector<double>* per_symbol_db = nullptr;   // optional trace
    std::vector<float>*  window_trace  = nullptr;   // optional trace
};

struct RunResult {
    bool   ok        = false;
    double evm_db    = 999.0;   // over all symbols
    double tail_db   = 999.0;   // over the second half of the symbols
    double worst_db  = 999.0;   // worst single symbol
    double snr_est   = 0.0;
    double rot_deg   = 0.0;     // mean constellation rotation, second half
    float  cfo_hz    = 0.f;
};

RunResult demodRun(const OFDMParams& p, const ComplexBuf& rx, const Tx& tx,
                   const RunOpts& o) {
    RunResult r;
    const size_t sym_len = p.symbolLength(), cp = p.cpLength();
    OFDMDemodulator demod(p);
    if (o.est != 1) {
        demod.enableMMSE();
        demod.setWienerAutoSelect(o.est == 2);
    }
    { SROConfig s; s.ema_alpha = 0.30f; demod.enableSROTracking(s); }
    if (o.pll) demod.enablePhaseTracker();
    { FineTimingConfig c; if (o.pll) c.deadband = 0.25f * static_cast<float>(cp);
      demod.enableFineTiming(c); }

    const size_t short_total = 10 * (static_cast<size_t>(p.fft_size) / 4);
    const size_t shift = cp / 2;                       // window half a CP early
    if (rx.size() < short_total - shift + 2 * sym_len) return r;
    ComplexBuf longp(rx.begin() + static_cast<ptrdiff_t>(short_total - shift),
                     rx.begin() + static_cast<ptrdiff_t>(short_total - shift + 2 * sym_len));
    if (!demod.processPreamble(longp)) return r;
    r.snr_est = demod.snrEstimate();
    r.cfo_hz  = demod.fractionalCFOHz();

    const size_t nd = tx.nd;
    const size_t nsym = std::min(o.nsym, tx.nsym);
    long pos = static_cast<long>(tx.pre_len) - static_cast<long>(shift);
    double err = 0.0, ref = 0.0, worst = -999.0, ang = 0.0;
    double err_tail = 0.0, ref_tail = 0.0;
    size_t nang = 0;
    for (size_t k = 0; k < nsym; ++k) {
        if (pos < 0 || pos + static_cast<long>(sym_len) > static_cast<long>(rx.size()))
            return r;
        ComplexBuf one(rx.begin() + pos, rx.begin() + pos + static_cast<long>(sym_len)), d;
        if (!demod.demodulate(one, d) || d.size() != nd) return r;
        double e = 0.0, s = 0.0;
        std::complex<double> rot(0.0, 0.0);
        for (size_t i = 0; i < nd; ++i) {
            const ComplexSample x = tx.points[k * nd + i];
            e += static_cast<double>(std::norm(d[i] - x));
            s += static_cast<double>(std::norm(x));
            rot += std::complex<double>(d[i]) * std::conj(std::complex<double>(x));
        }
        err += e; ref += s;
        worst = std::max(worst, 10.0 * std::log10(std::max(e / s, 1e-30)));
        if (o.per_symbol_db) o.per_symbol_db->push_back(10.0 * std::log10(std::max(e / s, 1e-30)));
        if (o.window_trace)  o.window_trace->push_back(demod.windowDelaySamples());
        if (k >= nsym / 2) {
            ang += std::arg(rot); ++nang;
            err_tail += e; ref_tail += s;
        }
        pos += static_cast<long>(sym_len) + demod.takeTimingCorrection();
    }
    r.ok       = ref > 0.0;
    r.evm_db   = 10.0 * std::log10(std::max(err / ref, 1e-30));
    r.worst_db = worst;
    r.tail_db  = 10.0 * std::log10(std::max(err_tail / std::max(ref_tail, 1e-30), 1e-30));
    r.rot_deg  = nang ? ang / static_cast<double>(nang) * 180.0 / kPi : 0.0;
    return r;
}

// --------------------------------------------------------------------------
// 1. Fractional delay sweep
// --------------------------------------------------------------------------

struct Geometry {
    const char* name;
    uint16_t    fft;
    float       bw;      // target_bw_hz, 0 = default guards
    CyclicPrefix cp = CyclicPrefix::CP_1_8;
    uint8_t     spacing = 8;   // pilot_spacing
    double      gate_db = -40.0;   // fractional-delay sweep gate
};

OFDMParams makeParams(const Geometry& g, Modulation m) {
    OFDMParams p;
    p.fft_size      = g.fft;
    p.target_bw_hz  = g.bw;
    p.sample_rate   = 48000;
    p.cyclic_prefix = g.cp;
    p.pilot_spacing = g.spacing;
    p.modulation    = m;
    return p;
}

// Gate per geometry (Geometry::gate_db, -40 dB unless noted). Measured worst
// case over the sweep on the fixed receiver, at delay 0.5 in every case (the
// FIR and the interpolation floor): FFT 256 -51.5 dB, FFT 256 CP 1/4 -57.6,
// FFT 512 -65.6, FFT 512 / 40 kHz -67.1, FFT 512 / 16 kHz -80.3, FFT 1024
// -91.0, FFT 1024 / 40 kHz -97.7, FFT 2048 -130, FFT 128 CP 1/4 -70.8. The
// unfixed receiver measured +9.5 to +23 dB at FFT 512 and 1024 and -10 dB at
// FFT 2048 on the same streams.

void testFractionalDelay() {
    std::printf("\n=== 1. Fractional delay sweep (16-QAM, 48 symbols) ===\n");
    const Geometry geoms[] = {
        {"FFT 256 default",              256,  0.f},
        {"FFT 256 CP 1/4",               256,  0.f, CyclicPrefix::CP_1_4},
        {"FFT 512 default",              512,  0.f},
        {"FFT 512 / 40 kHz",             512,  40000.f},
        {"FFT 512 / 16 kHz",             512,  16000.f},
        {"FFT 1024 default",             1024, 0.f},
        {"FFT 1024 / 40 kHz",            1024, 40000.f},
        {"FFT 2048 default",             2048, 0.f},
        {"FFT 128 CP 1/4 / 6 kHz",       128,  6000.f, CyclicPrefix::CP_1_4},
        // Beyond the required set: the extremes of the geometry space the
        // search has to be safe in (small and large FFT, CP 1/32, sparse and
        // dense pilot grids).
        // The next two are limited by the test's own FIR, not by the receiver:
        // its sinc tails reach into the symbol body from the following
        // symbol, and with the window only 4 samples early (CP of 8 samples)
        // that ISI sits at -31.8 dB (FFT 64) and -35.2 dB (FFT 256, CP 1/32).
        // An alias would read above 0 dB, so -28 dB still separates them.
        {"FFT 64 default",               64,   0.f,    CyclicPrefix::CP_1_8, 8, -28.0},
        {"FFT 4096 default",             4096, 0.f},
        {"FFT 256 CP 1/32",              256,  0.f,    CyclicPrefix::CP_1_32, 8, -28.0},
        {"FFT 1024 CP 1/32 / 40 kHz",    1024, 40000.f, CyclicPrefix::CP_1_32},
        {"FFT 512 pilot spacing 2",      512,  0.f,    CyclicPrefix::CP_1_8, 2},
        {"FFT 512 pilot spacing 4",      512,  0.f,    CyclicPrefix::CP_1_8, 4},
        {"FFT 512 pilot spacing 16",     512,  0.f,    CyclicPrefix::CP_1_8, 16},
        {"FFT 1024 pilot spacing 64",    1024, 0.f,    CyclicPrefix::CP_1_8, 64},
        {"FFT 2048 pilot spacing 4 / 40 kHz", 2048, 40000.f, CyclicPrefix::CP_1_4, 4},
    };
    for (const Geometry& g : geoms) {
        const OFDMParams p = makeParams(g, Modulation::QAM16);
        const Tx tx = buildTx(p, 48, 0xC0DE0000u + g.fft);
        double worst[kEstimators] = {-999.0, -999.0, -999.0};
        double worst_at[kEstimators] = {0.0, 0.0, 0.0};
        bool refused = false;
        for (int di = 0; di < 10; ++di) {
            const double d = 0.1 * di;
            const ComplexBuf rx = fracDelay(tx.stream, d);
            for (int w = 0; w < kEstimators; ++w) {
                RunOpts o; o.est = w;
                const RunResult r = demodRun(p, rx, tx, o);
                if (!r.ok) { refused = true; worst[w] = 999.0; worst_at[w] = d; continue; }
                if (r.evm_db > worst[w]) { worst[w] = r.evm_db; worst_at[w] = d; }
            }
        }
        for (int w = 0; w < kEstimators; ++w) {
            std::string msg = std::string(g.name) + (std::string(", ") + estName(w)) +
                ": EVM <= " + std::to_string(static_cast<int>(g.gate_db)) +
                " dB at every delay 0.0..0.9 (worst " + std::to_string(worst[w]).substr(0, 6) +
                " dB at " + std::to_string(worst_at[w]).substr(0, 3) + ")";
            CHECK(!refused && worst[w] <= g.gate_db, msg);
        }
    }
}

// --------------------------------------------------------------------------
// 2. Clock drift
// --------------------------------------------------------------------------

constexpr size_t kDriftSymbols = 600;

// Worst single-symbol EVM measured on the fixed receiver, +-100 ppm over 600
// symbols (the first symbol is the worst: its pilot memory still comes from
// the preamble; the steady state is 5 dB better):
//   FFT 512 default:    Wiener on -26.8 / -26.4 dB (+100 / -100 ppm), off -25.4 dB
//   FFT 1024 / 40 kHz:  Wiener on -21.6 dB, off -20.1 dB
// The error is the lag of the per-symbol pilot smoothing behind a delay that
// moves by 0.058 (FFT 512) or 0.115 (FFT 1024) samples a symbol, so it scales
// with the square of the clock offset: -51.5 dB at 10 ppm. Before the window
// search fix every one of these runs ended between +4 and +37 dB. The gates
// sit about 3 dB above the measured worst case.
struct DriftCase { Geometry g; double gate_db; };

void testClockDrift() {
    std::printf("\n=== 2. Clock drift +-100 ppm, %zu symbols (16-QAM) ===\n", kDriftSymbols);
    const DriftCase cases[] = {
        {{"FFT 512 default",   512,  0.f}, -23.0},
        {{"FFT 1024 / 40 kHz", 1024, 40000.f}, -17.0},
    };
    for (const DriftCase& c : cases) {
        const Geometry& g = c.g;
        const OFDMParams p = makeParams(g, Modulation::QAM16);
        const Tx tx = buildTx(p, kDriftSymbols, 0xD21F0000u + g.fft);
        for (double ppm : {+100.0, -100.0}) {
            const ComplexBuf rx = resampleBy(tx.stream, 1.0 + ppm * 1e-6);
            for (int w = 0; w < kEstimators; ++w) {
                RunOpts o; o.est = w; o.nsym = kDriftSymbols;
                const RunResult r = demodRun(p, rx, tx, o);
                char head[160];
                std::snprintf(head, sizeof(head), "%s, %+.0f ppm, %s: ",
                              g.name, ppm, estName(w));
                std::string msg = std::string(head) + "every symbol EVM <= " +
                    std::to_string(static_cast<int>(c.gate_db)) + " dB (worst " +
                    std::to_string(r.worst_db).substr(0, 6) + " dB, overall " +
                    std::to_string(r.evm_db).substr(0, 6) + " dB)";
                CHECK(r.ok && r.worst_db <= c.gate_db, msg);
            }
        }
    }
}

// --------------------------------------------------------------------------
// 3. Carrier offset sweep
// --------------------------------------------------------------------------

// 3 Hz is 0.016 of a carrier spacing at FFT 256; with no derotation (the
// preamble was clean) the PLL removes the common phase and the rest is
// carrier leakage, (pi * 0.016)^2 / 3 = -30.7 dB. Measured with the PLL on:
// Wiener -29.7 / -29.6 dB (+3 / -3 Hz), local interpolation -29.4 dB. Before
// the Wiener smoother followed the per-symbol rotation it measured -18.0 dB
// (the 0.8 memory lagged the phasor and shrank it by 0.9 dB). The gate sits
// about 3 dB above the measurement.
constexpr double kAfterAcqGateDb      = -26.0;
constexpr double kAfterAcqLocalGateDb = -26.0;
constexpr double kCfoGateDb  = -45.0;
constexpr double kCfoSnrGate = 60.0;

void testCarrierOffset() {
    std::printf("\n=== 3. Carrier offset sweep (64-QAM, noiseless) ===\n");
    const double mags[] = {0.05, 0.1, 0.25, 0.5, 1.0, 1.4, 2.0, 5.0, 20.0};
    const Geometry geoms[] = {
        {"FFT 256",  256,  0.f},
        {"FFT 1024", 1024, 0.f},
    };
    for (const Geometry& g : geoms) {
        const OFDMParams p = makeParams(g, Modulation::QAM64);
        const Tx tx = buildTx(p, 48, 0xCF0F0000u + g.fft);
        for (int w = 0; w < kEstimators; ++w)
            for (int l = 0; l < 2; ++l) {
                double worst = -999.0, worst_hz = 0.0, min_snr = 1e9, snr_hz = 0.0;
                bool refused = false;
                for (double m : mags)
                    for (double sgn : {+1.0, -1.0}) {
                        ComplexBuf rx = tx.stream;
                        rotateCarrier(rx, sgn * m, p.sample_rate);
                        RunOpts o; o.est = w; o.pll = (l == 1);
                        const RunResult r = demodRun(p, rx, tx, o);
                        if (!r.ok) { refused = true; worst = 999.0; worst_hz = sgn * m; continue; }
                        if (r.evm_db > worst) { worst = r.evm_db; worst_hz = sgn * m; }
                        if (r.snr_est < min_snr) { min_snr = r.snr_est; snr_hz = sgn * m; }
                    }
                char head[160];
                std::snprintf(head, sizeof(head), "%s, %s, PLL %s: ", g.name,
                              estName(w), l == 1 ? "on" : "off");
                char tail[200];
                std::snprintf(tail, sizeof(tail),
                              "EVM <= %.0f dB (worst %.1f dB at %+.2f Hz) and SNR estimate >= %.0f dB "
                              "(lowest %.1f dB at %+.2f Hz)",
                              kCfoGateDb, worst, worst_hz, kCfoSnrGate, min_snr, snr_hz);
                const std::string msg = std::string(head) + tail;
                CHECK(!refused && worst <= kCfoGateDb && min_snr >= kCfoSnrGate, msg);
            }
    }
}

// --------------------------------------------------------------------------
// 4. Offset under noise
// --------------------------------------------------------------------------

void addNoise(ComplexBuf& x, double sigma2, uint32_t seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> nd(0.0, std::sqrt(sigma2 / 2.0));
    for (auto& s : x)
        s += ComplexSample(static_cast<float>(nd(rng)), static_cast<float>(nd(rng)));
}

void testNoisyOffset() {
    std::printf("\n=== 4. 1 Hz offset at 25 dB per active carrier (FFT 256, 64-QAM) ===\n");
    const Geometry g{"FFT 256", 256, 0.f};
    const OFDMParams p = makeParams(g, Modulation::QAM64);
    const Tx tx = buildTx(p, 48, 0x4015E000u);
    // Per-carrier SNR: forward FFT gives each bin N*sigma^2 of noise against
    // the carrier energy Es, and the transmit power per sample is
    // n_active*Es/N^2, so sigma^2 = P * N / (n_active * snr).
    const double snr = std::pow(10.0, 25.0 / 10.0);
    const double sigma2 = tx.payload_power * static_cast<double>(p.fft_size) /
                          (static_cast<double>(tx.n_active) * snr);
    ComplexBuf a = tx.stream, b = tx.stream;
    rotateCarrier(b, 1.0, p.sample_rate);
    addNoise(a, sigma2, 77u);
    addNoise(b, sigma2, 77u);
    RunOpts o; o.est = 0; o.pll = false;
    const RunResult r0 = demodRun(p, a, tx, o);
    const RunResult r1 = demodRun(p, b, tx, o);
    std::printf("  EVM at 0 Hz %.2f dB, at 1 Hz %.2f dB (SNR estimate %.1f / %.1f dB)\n",
                r0.evm_db, r1.evm_db, r0.snr_est, r1.snr_est);
    std::string msg = "1 Hz offset EVM within 1.5 dB of the 0 Hz run (" +
                      std::to_string(r1.evm_db - r0.evm_db).substr(0, 5) + " dB apart)";
    CHECK(r0.ok && r1.ok && r1.evm_db <= r0.evm_db + 1.5, msg);
}

// --------------------------------------------------------------------------
// 5. Offset that appears after acquisition (SSB retune, oscillator drift)
// --------------------------------------------------------------------------

void testOffsetAfterAcquisition() {
    std::printf("\n=== 5. 3 Hz appearing after acquisition, PLL on (FFT 256, 64-QAM) ===\n");
    const Geometry g{"FFT 256", 256, 0.f};
    const OFDMParams p = makeParams(g, Modulation::QAM64);
    const Tx tx = buildTx(p, 96, 0xAF7E0000u);
    for (double hz : {+3.0, -3.0})
        for (int w = 0; w < kEstimators; ++w) {
            if (w == 2) continue;      // auto picks one of the other two
            // The preamble is clean, so the receiver measures no offset; from
            // the first payload sample on the carrier is hz off.
            ComplexBuf rx = tx.stream;
            for (size_t n = tx.pre_len; n < rx.size(); ++n) {
                const double a = std::fmod(2.0 * kPi * hz *
                    static_cast<double>(n - tx.pre_len) / p.sample_rate, 2.0 * kPi);
                rx[n] *= ComplexSample(static_cast<float>(std::cos(a)),
                                       static_cast<float>(std::sin(a)));
            }
            RunOpts o; o.est = w; o.pll = true; o.nsym = 96;
            const double gate = (w == 0) ? kAfterAcqGateDb : kAfterAcqLocalGateDb;
            const RunResult r = demodRun(p, rx, tx, o);
            char buf[200];
            std::snprintf(buf, sizeof(buf),
                          "%+.0f Hz after acquisition, %s, PLL on: EVM of the last 48 "
                          "symbols <= %.0f dB (%.1f dB, rotation %.2f deg)",
                          hz, estName(w), gate, r.tail_db, r.rot_deg);
            const std::string msg = buf;
            CHECK(r.ok && r.tail_db <= gate, msg);
        }
}

} // namespace

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "trace") {      // diagnostic only
        const double ppm = argc > 2 ? std::atof(argv[2]) : 100.0;
        const uint16_t fft = argc > 3 ? static_cast<uint16_t>(std::atoi(argv[3])) : 512;
        const float bw = argc > 4 ? static_cast<float>(std::atof(argv[4])) : 0.f;
        const int est = argc > 5 ? std::atoi(argv[5]) : 0;
        const Geometry g{"trace", fft, bw};
        const OFDMParams p = makeParams(g, Modulation::QAM16);
        const Tx tx = buildTx(p, kDriftSymbols, 0xD21F0000u + g.fft);
        const ComplexBuf rx = resampleBy(tx.stream, 1.0 + ppm * 1e-6);
        std::vector<double> ev; std::vector<float> wd;
        RunOpts o; o.est = est; o.nsym = kDriftSymbols;
        o.per_symbol_db = &ev; o.window_trace = &wd;
        const RunResult r = demodRun(p, rx, tx, o);
        std::printf("ok=%d overall %.2f worst %.2f\n", r.ok, r.evm_db, r.worst_db);
        for (size_t k = 0; k < ev.size(); k += 10)
            std::printf("sym %3zu  evm %7.2f dB  window %.3f\n", k, ev[k], wd[k]);
        return 0;
    }
    testFractionalDelay();
    testClockDrift();
    testCarrierOffset();
    testNoisyOffset();
    testOffsetAfterAcquisition();
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
