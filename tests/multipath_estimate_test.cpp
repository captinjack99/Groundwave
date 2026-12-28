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
 *      usable beyond it) at noiseless, 25 dB and 12 dB per-sample SNR (noisy
 *      cases are judged on the error power pooled over many noise
 *      realizations, noiseless cases at the round-off floor on an absolute
 *      level; see testAutoNeverWorse);
 *   3. on a flat channel in noise the automatic choice keeps the chord's
 *      EVM (the cubic alone costs 0.5-0.8 dB there);
 *   4. the MMSE-enabled receiver (the engine and CLI default) meets
 *      measured EVM gates on echoes up to 16 samples at FFT 256 and 64 at
 *      FFT 1024, where the local interpolators alone fail;
 *   5. its per-preamble choice between the Wiener filter and the local
 *      interpolator is seldom worse than the better of the two by more than
 *      0.5 dB (FFT 256/1024, noiseless to 15 dB SNR, echoes 0-16 samples;
 *      noisy cases are judged by the rate over many noise realizations);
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

// Two independent standard normal draws (Box-Muller) from the 32-bit outputs
// of a std::mt19937. The engine is specified exactly by the standard, the
// library's normal_distribution is not, so the noise below is the same
// realization on every compiler and library.
void gaussPair(std::mt19937& rng, double& g0, double& g1) {
    const double u1 = (static_cast<double>(rng()) + 1.0) / 4294967297.0;   // (0, 1)
    const double u2 = static_cast<double>(rng()) / 4294967296.0;           // [0, 1)
    const double r = std::sqrt(-2.0 * std::log(u1));
    g0 = r * std::cos(6.283185307179586 * u2);
    g1 = r * std::sin(6.283185307179586 * u2);
}

// The transmitted payload and the received stream through a two-ray channel
// (and noise, from one seeded realization): everything a receiver run needs,
// so that several receivers can be run on the same samples.
struct Link {
    OFDMParams p;
    size_t nsym = 0, bits = 0;
    std::vector<uint8_t> payload;
    ComplexBuf y;
};

Link makeLink(uint16_t fft, float bw, int delay, double snr_db, size_t nsym, unsigned seed) {
    Link k;
    k.p.fft_size     = fft;
    k.p.sample_rate  = 48000;
    k.p.target_bw_hz = bw;
    k.p.modulation   = Modulation::QAM16;
    OFDMModulator tx(k.p);
    k.nsym = nsym;
    k.bits = nsym * tx.bitsPerOFDMSymbol();
    k.payload.resize((k.bits + 7) / 8);
    std::mt19937 rng(seed);
    for (auto& b : k.payload) b = static_cast<uint8_t>(rng() & 0xFF);
    ComplexBuf s = tx.generatePreamble(), data;
    tx.modulateBits(k.payload.data(), k.bits, data);
    s.insert(s.end(), data.begin(), data.end());

    k.y = s;
    if (delay > 0) {
        const size_t d = static_cast<size_t>(delay);
        for (size_t i = 0; i + d < k.y.size(); ++i) k.y[i + d] += 0.5f * s[i];
    }
    if (snr_db < kNoiseless) {
        double pw = 0.0;
        for (const auto& v : data) pw += std::norm(v);
        pw /= static_cast<double>(data.size());
        const double sigma = std::sqrt(pw / std::pow(10.0, snr_db / 10.0) / 2.0);
        for (auto& v : k.y) {
            double gi, gq;
            gaussPair(rng, gi, gq);
            v += ComplexSample(static_cast<float>(sigma * gi), static_cast<float>(sigma * gq));
        }
    }
    return k;
}

// Payload error power over signal power (linear) of one receiver on a link.
double runRx(const Link& k, PilotInterpolation interp, bool wiener = false,
             bool wiener_auto = true, double* snr_reported = nullptr) {
    const OFDMParams& p = k.p;
    OFDMDemodulator rx(p);
    rx.setPilotInterpolation(interp);
    if (wiener) {
        rx.enableMMSE();
        rx.setWienerAutoSelect(wiener_auto);
    }
    const size_t sym = p.symbolLength(), N = p.fft_size, cp = p.cpLength();
    const ComplexBuf& y = k.y;
    const size_t long_start = 10 * (N / 4) - cp / 2;     // window cp/2 early
    rx.processPreamble(ComplexBuf(y.begin() + static_cast<long>(long_start),
                                  y.begin() + static_cast<long>(long_start + 2 * sym)));
    SymbolMapper mapper(p.modulation);
    ComplexBuf ref;
    mapper.mapBytes(k.payload.data(), k.bits, ref);
    double e = 0.0, pwr = 0.0;
    size_t n_ref = 0, pos = long_start + 2 * sym;
    for (size_t n = 0; n < k.nsym; ++n, pos += sym) {
        ComplexBuf d;
        rx.demodulate(ComplexBuf(y.begin() + static_cast<long>(pos),
                                 y.begin() + static_cast<long>(pos + sym)), d);
        for (const auto& v : d) {
            if (n_ref < ref.size()) { e += std::norm(v - ref[n_ref]); pwr += std::norm(ref[n_ref]); }
            ++n_ref;
        }
    }
    if (snr_reported) *snr_reported = static_cast<double>(rx.snrEstimate());
    return std::max(e, 1e-30) / std::max(pwr, 1e-30);
}

double evmLin(uint16_t fft, float bw, int delay, double snr_db,
              PilotInterpolation interp, size_t nsym = 40, unsigned seed = 11,
              bool wiener = false, bool wiener_auto = true,
              double* snr_reported = nullptr) {
    return runRx(makeLink(fft, bw, delay, snr_db, nsym, seed), interp, wiener, wiener_auto, snr_reported);
}

// Payload EVM (dB), one noise realization.
double evmDb(uint16_t fft, float bw, int delay, double snr_db,
             PilotInterpolation interp, size_t nsym = 40, unsigned seed = 11,
             bool wiener = false, bool wiener_auto = true,
             double* snr_reported = nullptr) {
    return 10.0 * std::log10(evmLin(fft, bw, delay, snr_db, interp, nsym, seed,
                                    wiener, wiener_auto, snr_reported));
}

// Payload EVM (dB) of the automatic choice and of the two forced
// interpolators, each pooled over `seeds` noise realizations (seeds
// first_seed to first_seed + seeds - 1, kPoolSymbols symbols each; all three
// receivers see the same samples). Pooled is the mean of the linear error
// powers, so a realization in which the preamble led the receiver to the
// worse interpolator weighs in proportion to the error it caused. The choice
// is made once per preamble, from that preamble's own noise, so only
// independent realizations (not more symbols of one) average it out. A
// noiseless run has nothing to average and is run once.
constexpr size_t kPoolSymbols = 5;
void evmPooledDb(uint16_t fft, float bw, int delay, double snr_db, unsigned seeds,
                 unsigned first_seed, double& a_db, double& l_db, double& c_db) {
    if (snr_db >= kNoiseless) seeds = 1;
    double a = 0.0, l = 0.0, c = 0.0;
    for (unsigned s = 0; s < seeds; ++s) {
        const Link k = makeLink(fft, bw, delay, snr_db, kPoolSymbols, first_seed + s);
        a += runRx(k, PilotInterpolation::Auto);
        l += runRx(k, PilotInterpolation::Linear);
        c += runRx(k, PilotInterpolation::Cubic);
    }
    const double n = static_cast<double>(seeds);
    a_db = 10.0 * std::log10(a / n);
    l_db = 10.0 * std::log10(l / n);
    c_db = 10.0 * std::log10(c / n);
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

// One case of gate 2: the pooled EVM (dB) of the automatic choice and of the
// two forced interpolators.
struct AutoCase {
    uint16_t fft;
    float bw;
    double snr;
    int delay;
    double a, l, c;
    double best() const { return std::min(l, c); }
    double excess() const { return a - best(); }
};

// Realizations pooled per noisy case. The choice goes wrong in a third of the
// realizations at FFT 256 with a 4 to 8 sample echo (by up to 1 dB each time),
// so those cases need about a hundred. With an 8 sample echo at 12 dB the
// cubic is now and then several dB worse and is still chosen, a tail that
// takes several hundred. With a shorter echo the choice is rarely wrong by
// more than a few tenths, and at FFT 1024 a run costs four times as much and
// the choice is rarely wrong at all.
unsigned seedsFor(uint16_t fft, int delay, double snr_db) {
    if (fft != 256) return 3;
    if (delay >= 8 && snr_db < 20.0) return 600;
    return delay >= 4 ? 160 : 24;
}
// A noiseless EVM below this is float round-off, not an estimate: which
// interpolator lands a fraction of a dB lower there is decided by the last
// bit of the transform's twiddle factors and differs between compilers.
constexpr double kFloorDb = -100.0;
constexpr double kAutoBoundDb = 0.5;

std::vector<AutoCase> autoCases(unsigned first_seed) {
    std::vector<AutoCase> out;
    for (uint16_t fft : {uint16_t(256), uint16_t(1024)}) {
        const int nyq_half = static_cast<int>(fft) / (2 * 8) / 2;   // spacing 8
                for (float bw : {19200.f, 9600.f}) {
            for (double snr : {kNoiseless, 25.0, 12.0}) {
                for (int d : {0, 2, 4, 8, 16}) {
                    if (d > nyq_half) continue;
                    const unsigned seeds = seedsFor(fft, d, snr);
                    AutoCase k{fft, bw, snr, d, 0.0, 0.0, 0.0};
                    evmPooledDb(fft, bw, d, snr, seeds, first_seed, k.a, k.l, k.c);
                    out.push_back(k);
                }
            }
        }
    }
    return out;
}

void testAutoNeverWorse() {
    std::printf("\n=== 2. Automatic choice vs the better forced interpolator ===\n");
    // The choice is made once per preamble from that preamble's noise, so one
    // noise realization (the gate used seed 11 alone) is a coin toss for the
    // few cases where the choice is close: over 30 seeds the worst excess of
    // a single realization had a median of 0.3 to 0.4 dB and a maximum of
    // 1.1 dB, and a third of the seeds failed a 0.5 dB gate. A noisy case is
    // therefore judged on the pooled EVM of many realizations (evmPooledDb,
    // seedsFor). The bound stays 0.5 dB. Measured over 40 disjoint sets of
    // seeds (MSVC and g++ draw the same noise and agree to 0.002 dB): the
    // worst pooled excess of a set has a median of 0.33 dB, a 90th percentile
    // of 0.40 dB and a maximum of 0.56 dB (one set of 40 above 0.5 dB); the
    // set used here (seeds 11 on) gives 0.35 dB, at FFT 256 / 9.6 kHz / 25 dB
    // / echo 4. A case's pooled excess differs between two disjoint sets by
    // less than 0.1 dB in 97 % of the case and set pairs and by at most 0.4 dB.
    // A noiseless case is exact and judged on its difference, except where
    // the better interpolator is at the round-off floor: there the choice is
    // judged on an absolute level (the automatic estimate below kFloorDb, as
    // the better of the two is), not on a difference that is the last bit of
    // the arithmetic.
    const std::vector<AutoCase> cs = autoCases(11);
    int nl_bad = 0, nl_cases = 0, nl_floor = 0, worse = 0, cases = 0;
    double nl_worst = -1e9, worst = -1e9;
    for (const AutoCase& k : cs) {
        const char* snr_name = k.snr >= kNoiseless ? "inf" : (k.snr > 20 ? "25" : "12");
        bool bad;
        if (k.snr >= kNoiseless) {
            ++nl_cases;
            if (k.best() < kFloorDb) {
                ++nl_floor;
                bad = !(k.a < kFloorDb);
            } else {
                nl_worst = std::max(nl_worst, k.excess());
                bad = k.excess() > kAutoBoundDb;
            }
            if (bad) ++nl_bad;
        } else {
            ++cases;
            worst = std::max(worst, k.excess());
            bad = k.excess() > kAutoBoundDb;
            if (bad) ++worse;
        }
        if (bad)
            std::printf("    FFT %u / %.1f kHz, SNR %s, echo %d: auto %.1f, "
                        "linear %.1f, cubic %.1f dB\n",
                        static_cast<unsigned>(k.fft), k.bw / 1000.0, snr_name,
                        k.delay, k.a, k.l, k.c);
    }
    char m[260];
    std::snprintf(m, sizeof(m),
                  "noiseless: %d of %d cases fine (%d at the round-off floor, below %.0f dB; "
                  "worst excess elsewhere %+.2f dB)",
                  nl_cases - nl_bad, nl_cases, nl_floor, kFloorDb, nl_worst);
    check(nl_bad == 0, m);
    std::snprintf(m, sizeof(m),
                  "noisy, pooled over 3 to 600 realizations a case: automatic choice "
                  "within %.1f dB of the better interpolator in %d of %d cases (worst excess %+.2f dB)",
                  kAutoBoundDb, cases - worse, cases, worst);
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
    // With MMSE enabled the Wiener filter is built from the delay profile each
    // preamble shows (OFDMDemodulator::delayProfile), so it follows echoes the
    // local polynomials cannot, and does not over-smooth short ones.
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

// The receiver's estimate against the better of the filter and the local
// interpolator. Errors under kNoMatterDb count as equal: the densest mode is
// used from 52 dB up, where the noise is 8 dB above that. The filter takes a
// path as one sample wide, so without noise it stops at -65 to -88 dB while the
// interpolator goes on to the rounding error.
constexpr double kNoMatterDb = -60.0;

void testWienerChoice() {
    std::printf("\n=== 5. The receiver's estimate vs the better of filter and local interpolator ===\n");
    // The choice is made from one preamble's noise, so a noisy case is judged
    // by how often the estimate is more than 0.5 dB behind, over kSeeds noise
    // realizations. Measured over 100 (seeds 11 to 110): only FFT 256 at 35 dB
    // with the 2 sample echo ever is, in 10 of the 100 (4 to 6 of each 40 to
    // 60) and by 0.75 dB at most; the other noisy cases never. A noiseless
    // case is exact and is run once.
    constexpr unsigned kSeeds = 40;
    constexpr unsigned kMostBehind = 10;      // of kSeeds in any one case
    constexpr double kMostExcessDb = 1.5;     // and never further than this
    int bad_cases = 0, cases = 0;
    unsigned most = 0;
    double worst = -1e9;
    for (uint16_t fft : {uint16_t(256), uint16_t(1024)}) {
        for (double snr : {kNoiseless, 35.0, 25.0, 15.0}) {
            for (int d : {0, 2, 4, 8, 16}) {
                const bool exact = snr >= kNoiseless;
                const unsigned seeds = exact ? 1u : kSeeds;
                unsigned behind = 0;
                double far_out = -1e9;
                for (unsigned s = 0; s < seeds; ++s) {
                    const Link k = makeLink(fft, 19200.f, d, snr, 40, 11 + s);
                    const double a = 10.0 * std::log10(runRx(k, PilotInterpolation::Auto, true));
                    const double w = 10.0 * std::log10(runRx(k, PilotInterpolation::Auto, true, false));
                    const double l = 10.0 * std::log10(runRx(k, PilotInterpolation::Auto));
                    const double excess = a - std::max(std::min(w, l), kNoMatterDb);
                    far_out = std::max(far_out, excess);
                    if (excess > 0.5) ++behind;
                }
                ++cases;
                worst = std::max(worst, far_out);
                if (!exact) most = std::max(most, behind);
                if (behind > (exact ? 0u : kMostBehind) || far_out > kMostExcessDb) ++bad_cases;
                if (behind > 0)
                    std::printf("    FFT %u, SNR %.0f, echo %d: more than 0.5 dB behind in %u of %u, at most %.2f dB\n",
                                static_cast<unsigned>(fft), exact ? 999.0 : snr, d, behind, seeds, far_out);
            }
        }
    }
    char m[260];
    std::snprintf(m, sizeof(m),
                  "the receiver's estimate within 0.5 dB of the better one, or under -60 dB: %d of %d cases fine "
                  "(a noisy one behind in at most %u of %u realizations, %u allowed; worst excess %+.2f dB)",
                  cases - bad_cases, cases, most, kSeeds, kMostBehind, worst);
    check(bad_cases == 0, m);
}

void testSnrReport() {
    std::printf("\n=== 6. Reported SNR after a payload vs the measured EVM ===\n");
    // snrEstimate() feeds the displays and every LLR that uses
    // noiseVariance(). On a flat channel in AWGN the equalized EVM is the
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
