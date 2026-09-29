/**
 * @file multipath_estimate_test.cpp
 * @brief Channel estimation on multipath: the local pilot interpolators and
 *        the MMSE-enabled receiver that chooses per preamble between them and
 *        the Wiener filter.
 *
 * The demodulator reconstructs the channel between pilots after dividing out
 * the common delay of the FFT window. What remains is the channel's own
 * delay spread: an echo tau samples from the main path rotates by
 * 2*pi*tau*spacing/N per pilot gap, which a straight chord between pilots
 * follows badly — a 4-sample echo 6 dB down capped a NOISELESS link at
 * -26.5 dB EVM at FFT 256, too little for 64- or 256-QAM. The linear path now
 * chooses, at every preamble, between that chord and a 4-point (cubic)
 * Lagrange interpolator by which one reconstructs the preamble's own
 * full-band estimate better: the cubic follows echoes, the chord carries
 * less pilot noise on a flat channel.
 *
 * Complex-baseband loopback, preamble plus 40 (or 400) 16-QAM symbols
 * through h = delta[n] + 0.5 delta[n - tau], the window cp/2 early as the
 * engine places it, EVM against the transmitted points. Gates:
 *   1. noiseless echoes the chord could not follow: FFT 256 / 19.2 kHz at
 *      4 and 8 samples, FFT 1024 / 19.2 kHz at 16 samples;
 *   2. the automatic choice is never worse than the better of the two
 *      forced interpolators by more than 0.5 dB, over echoes up to half the
 *      pilot grid's Nyquist delay N/(2*spacing) (neither interpolator is
 *      usable beyond it) at noiseless, 25 dB and 12 dB per-sample SNR;
 *   3. on a flat channel in noise the automatic choice keeps the chord's
 *      EVM (the cubic alone costs 0.5-0.8 dB there);
 *   4. the MMSE-enabled receiver (the engine and CLI default) meets
 *      measured EVM gates on echoes up to 16 samples at FFT 256 and 64 at
 *      FFT 1024, where the local interpolators alone fail;
 *   5. its per-preamble choice between the Wiener filter and the local
 *      interpolator is never worse than the better of the two by more than
 *      0.5 dB (FFT 256/1024, noiseless to 15 dB SNR, echoes 0-16 samples);
 *   6. the SNR the receiver reports after a payload stays within 1.5 dB of
 *      the SNR the measured EVM implies, with MMSE on and off (FFT 256/1024,
 *      6-30 dB).
 *
 * Run with:  ./multipath_estimate_test
 * Exits non-zero if any assertion fails.
 */

#include "types.hpp"
#include "ofdm.hpp"
#include "symbol_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

using namespace gw;

namespace {

int g_passed = 0;
int g_failed = 0;

void check(bool ok, const char* msg) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", msg);
    if (ok) ++g_passed; else ++g_failed;
}

constexpr double kNoiseless = 1e9;

// Section 4 gates: the measured EVM of the MMSE-enabled receiver (Wiener
// filter chosen per preamble against the local interpolator) plus ~3 dB.
// Measured: -42.7, -35.5, -31.7, -48.4, -33.3, -24.2 dB respectively.
constexpr double WIENER_GATE_256_4      = -39.0;
constexpr double WIENER_GATE_256_8      = -32.0;
constexpr double WIENER_GATE_256_16     = -28.5;
constexpr double WIENER_GATE_1024_16    = -45.0;
constexpr double WIENER_GATE_1024_64    = -30.0;
constexpr double WIENER_GATE_256_8_25DB = -21.0;

// Payload EVM (dB) through a two-ray channel.
double evmDb(uint16_t fft, float bw, int delay, double snr_db,
             PilotInterpolation interp, size_t nsym = 40, unsigned seed = 11,
             bool wiener = false, bool wiener_auto = true,
             double* snr_reported = nullptr) {
    OFDMParams p;
    p.fft_size     = fft;
    p.sample_rate  = 48000;
    p.target_bw_hz = bw;
    p.modulation   = Modulation::QAM16;
    OFDMModulator tx(p);
    OFDMDemodulator rx(p);
    rx.setPilotInterpolation(interp);
    if (wiener) {
        rx.enableMMSE();
        rx.setWienerAutoSelect(wiener_auto);
    }
    const size_t sym = p.symbolLength(), N = p.fft_size, cp = p.cpLength();
    const size_t bits = nsym * tx.bitsPerOFDMSymbol();
    std::vector<uint8_t> payload((bits + 7) / 8);
    std::mt19937 rng(seed);
    for (auto& b : payload) b = static_cast<uint8_t>(rng() & 0xFF);
    ComplexBuf s = tx.generatePreamble(), data;
    tx.modulateBits(payload.data(), bits, data);
    s.insert(s.end(), data.begin(), data.end());

    ComplexBuf y(s);
    if (delay > 0) {
        const size_t d = static_cast<size_t>(delay);
        for (size_t i = 0; i + d < y.size(); ++i) y[i + d] += 0.5f * s[i];
    }
    if (snr_db < kNoiseless) {
        double pw = 0.0;
        for (const auto& v : data) pw += std::norm(v);
        pw /= static_cast<double>(data.size());
        const double sigma = std::sqrt(pw / std::pow(10.0, snr_db / 10.0) / 2.0);
        std::normal_distribution<double> nd(0.0, sigma);
        for (auto& v : y)
            v += ComplexSample(static_cast<float>(nd(rng)), static_cast<float>(nd(rng)));
    }

    const size_t long_start = 10 * (N / 4) - cp / 2;     // window cp/2 early
    rx.processPreamble(ComplexBuf(y.begin() + static_cast<long>(long_start),
                                  y.begin() + static_cast<long>(long_start + 2 * sym)));
    SymbolMapper mapper(p.modulation);
    ComplexBuf ref;
    mapper.mapBytes(payload.data(), bits, ref);
    double e = 0.0, pwr = 0.0;
    size_t k = 0, pos = long_start + 2 * sym;
    for (size_t n = 0; n < nsym; ++n, pos += sym) {
        ComplexBuf d;
        rx.demodulate(ComplexBuf(y.begin() + static_cast<long>(pos),
                                 y.begin() + static_cast<long>(pos + sym)), d);
        for (const auto& v : d) {
            if (k < ref.size()) { e += std::norm(v - ref[k]); pwr += std::norm(ref[k]); }
            ++k;
        }
    }
    if (snr_reported) *snr_reported = static_cast<double>(rx.snrEstimate());
    return 10.0 * std::log10(std::max(e, 1e-30) / std::max(pwr, 1e-30));
}

void testEchoes() {
    std::printf("\n=== 1. Echoes the chord could not follow (noiseless) ===\n");
    struct Case { uint16_t fft; int delay; double gate; double chord; };
    // chord = the linear-only path's EVM, measured before the interpolator
    // choice existed (and still what PilotInterpolation::Linear gives).
    const Case cases[] = { {256, 4, -38.0, -26.5}, {256, 8, -21.0, -17.6},
                           {1024, 16, -44.0, -29.6} };
    for (const Case& c : cases) {
        const double a = evmDb(c.fft, 19200.f, c.delay, kNoiseless, PilotInterpolation::Auto);
        const double l = evmDb(c.fft, 19200.f, c.delay, kNoiseless, PilotInterpolation::Linear);
        char m[200];
        std::snprintf(m, sizeof(m),
                      "FFT %u / 19.2 kHz, echo -6 dB at %d samples: %.1f dB "
                      "(chord %.1f dB) <= %.1f dB",
                      static_cast<unsigned>(c.fft), c.delay, a, l, c.gate);
        check(a <= c.gate, m);
    }
}

void testAutoNeverWorse() {
    std::printf("\n=== 2. Automatic choice vs the better forced interpolator ===\n");
    int worse = 0, cases = 0;
    double worst = -1e9;
    for (uint16_t fft : {uint16_t(256), uint16_t(1024)}) {
        const int nyq_half = static_cast<int>(fft) / (2 * 8) / 2;   // spacing 8
        for (float bw : {19200.f, 9600.f}) {
            for (double snr : {kNoiseless, 25.0, 12.0}) {
                for (int d : {0, 2, 4, 8, 16}) {
                    if (d > nyq_half) continue;
                    const double a = evmDb(fft, bw, d, snr, PilotInterpolation::Auto);
                    const double l = evmDb(fft, bw, d, snr, PilotInterpolation::Linear);
                    const double c = evmDb(fft, bw, d, snr, PilotInterpolation::Cubic);
                    const double excess = a - std::min(l, c);
                    worst = std::max(worst, excess);
                    ++cases;
                    if (excess > 0.5) {
                        ++worse;
                        std::printf("    FFT %u / %.1f kHz, SNR %s, echo %d: auto %.1f, "
                                    "linear %.1f, cubic %.1f dB\n",
                                    static_cast<unsigned>(fft), bw / 1000.0,
                                    snr >= kNoiseless ? "inf" : (snr > 20 ? "25" : "12"),
                                    d, a, l, c);
                    }
                }
            }
        }
    }
    char m[200];
    std::snprintf(m, sizeof(m),
                  "automatic choice within 0.5 dB of the better interpolator in "
                  "%d of %d cases (worst excess %+.2f dB)", cases - worse, cases, worst);
    check(worse == 0, m);
}

void testFlatNoise() {
    std::printf("\n=== 3. Flat channel in noise keeps the chord ===\n");
    for (uint16_t fft : {uint16_t(256), uint16_t(1024)}) {
        const double a = evmDb(fft, 9600.f, 0, 12.0, PilotInterpolation::Auto, 400, 5);
        const double l = evmDb(fft, 9600.f, 0, 12.0, PilotInterpolation::Linear, 400, 5);
        const double c = evmDb(fft, 9600.f, 0, 12.0, PilotInterpolation::Cubic, 400, 5);
        char m[200];
        std::snprintf(m, sizeof(m),
                      "FFT %u / 9.6 kHz, 12 dB per-sample SNR, 400 symbols: auto %.2f dB, "
                      "chord %.2f dB, cubic %.2f dB; auto within 0.1 dB of the chord",
                      static_cast<unsigned>(fft), a, l, c);
        check(a <= l + 0.1, m);
    }
}

void testWiener() {
    std::printf("\n=== 4. MMSE-enabled receiver (engine and CLI default) ===\n");
    // With MMSE enabled each preamble chooses the Wiener filter or the local
    // interpolator (OFDMDemodulator::setWienerAutoSelect). The Wiener filter
    // uses every pilot in the run and a delay-spread prior tied to the CP, so
    // it follows echoes the local polynomials cannot; the local interpolator
    // is kept where the prior over-smooths (short echoes at high SNR).
    struct Case { uint16_t fft; float bw; int delay; double snr; double gate; };
    const Case cases[] = {
        {256, 19200.f, 4,  kNoiseless, WIENER_GATE_256_4},
        {256, 19200.f, 8,  kNoiseless, WIENER_GATE_256_8},
        {256, 19200.f, 16, kNoiseless, WIENER_GATE_256_16},
        {1024, 19200.f, 16, kNoiseless, WIENER_GATE_1024_16},
        {1024, 19200.f, 64, kNoiseless, WIENER_GATE_1024_64},
        {256, 9600.f, 8,  25.0,       WIENER_GATE_256_8_25DB},
    };
    for (const Case& c : cases) {
        const double w = evmDb(c.fft, c.bw, c.delay, c.snr, PilotInterpolation::Auto, 40, 11, true);
        const double a = evmDb(c.fft, c.bw, c.delay, c.snr, PilotInterpolation::Auto);
        char m[220];
        std::snprintf(m, sizeof(m),
                      "FFT %u / %.1f kHz, echo -6 dB at %d samples, SNR %s: MMSE-enabled %.1f dB "
                      "(local only %.1f dB) <= %.1f dB",
                      static_cast<unsigned>(c.fft), c.bw / 1000.0, c.delay,
                      c.snr >= kNoiseless ? "inf" : "25 dB", w, a, c.gate);
        check(w <= c.gate, m);
    }
}

void testWienerChoice() {
    std::printf("\n=== 5. Per-preamble Wiener/local choice vs the better of the two ===\n");
    int worse = 0, cases = 0;
    double worst = -1e9;
    for (uint16_t fft : {uint16_t(256), uint16_t(1024)}) {
        for (double snr : {kNoiseless, 35.0, 25.0, 15.0}) {
            for (int d : {0, 2, 4, 8, 16}) {
                const double a = evmDb(fft, 19200.f, d, snr, PilotInterpolation::Auto, 40, 11, true);
                const double w = evmDb(fft, 19200.f, d, snr, PilotInterpolation::Auto, 40, 11, true, false);
                const double l = evmDb(fft, 19200.f, d, snr, PilotInterpolation::Auto);
                const double excess = a - std::min(w, l);
                worst = std::max(worst, excess);
                ++cases;
                if (excess > 0.5) {
                    ++worse;
                    std::printf("    FFT %u, SNR %.0f, echo %d: chosen %.1f, Wiener %.1f, local %.1f dB\n",
                                static_cast<unsigned>(fft), snr >= kNoiseless ? 999.0 : snr, d, a, w, l);
                }
            }
        }
    }
    char m[200];
    std::snprintf(m, sizeof(m),
                  "per-preamble choice within 0.5 dB of the better estimator in %d of %d "
                  "cases (worst excess %+.2f dB)", cases - worse, cases, worst);
    check(worse == 0, m);
}

void testSnrReport() {
    std::printf("\n=== 6. Reported SNR after a payload vs the measured EVM ===\n");
    // snrEstimate() feeds the displays, AMC and every LLR that uses
    // noiseVariance(). On a flat channel in AWGN the equalised EVM is the
    // noise-to-signal ratio, so -EVM is the SNR the report must match. The
    // Wiener branch used to overwrite the preamble's estimate with its own
    // pilot-residual figure, which read 4-4.5 dB high.
    int bad = 0, cases = 0;
    double worst = 0.0;
    for (uint16_t fft : {uint16_t(256), uint16_t(1024)}) {
        for (bool w : {false, true}) {
            for (double snr : {6.0, 12.0, 20.0, 30.0}) {
                double rep_db = 0.0;
                const double evm = evmDb(fft, 19200.f, 0, snr, PilotInterpolation::Auto,
                                         200, 11, w, true, &rep_db);
                const double err = rep_db - (-evm);
                worst = std::max(worst, std::abs(err));
                ++cases;
                if (std::abs(err) > 1.5) {
                    ++bad;
                    std::printf("    FFT %u, %s, %.0f dB: reported %.1f dB, EVM %.1f dB\n",
                                static_cast<unsigned>(fft), w ? "MMSE on" : "MMSE off",
                                snr, rep_db, evm);
                }
            }
        }
    }
    char m[200];
    std::snprintf(m, sizeof(m),
                  "reported SNR within 1.5 dB of -EVM in %d of %d cases (worst %.2f dB)",
                  cases - bad, cases, worst);
    check(bad == 0, m);
}

} // namespace

int main() {
    std::printf("=== Channel estimation on multipath ===\n");
    testEchoes();
    testAutoNeverWorse();
    testFlatNoise();
    testWiener();
    testWienerChoice();
    testSnrReport();
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
