/**
 * @file echo_link_test.cpp
 * @brief Stream receiver on strong and long echoes: a direct path and one echo
 *        of the same strength.
 *
 * The receiver measures from each preamble where the paths of the channel lie
 * and builds the filter between the pilots, the place of the FFT window, and
 * the tracking of the delay from that. Two equal paths are the hard case for
 * all three: the strongest path is now one and now the other, one of them can
 * lie before the path the delay is measured from, and an echo later than half
 * the cyclic prefix leaves the window's usual place no room.
 *
 * Mode 12 (16-QAM) on the plans "FFT 64", "SSB", and "FFT 256" (a prefix of an
 * eighth, pilots every 8 carriers). Sections:
 *   fixed    the echo at a quarter, a half, and three quarters of the prefix,
 *            standing still, 20 dB over the mode's loss point
 *   short    the echo 1 and 2 samples away, turning once in 50 s, 12 dB over
 *            the loss point: closer than the band resolves
 *   fading   both paths fade on their own (Rayleigh, 0.5 Hz Doppler), half a
 *            prefix apart, 24 dB over the loss point
 *   tracker  the tracker that takes the DC out of an I/Q route ahead of the
 *            receiver, its cutoff an eighth of a carrier spacing: one path, and
 *            two equal ones 0.4 of a prefix apart, at higher orders
 *   slow     both paths fade slowly (0.02 Hz), 4096-QAM 9/10 on FFT 64, 10 dB
 *            over the loss point: the carriers beside 0 Hz need the pilots of
 *            both sides
 *   drift    a clock 250 ppm off and an echo one sample away: the paths followed
 *            together show little of their shift
 *   slip     one path, the timing slips by 3 samples every 0.9 or 0.5 s,
 *            without and with a tone on a pilot
 *   tone     one path and a steady tone on a pilot, from 4 s on: FFT 64 does not
 *            tune in under one of 13 dB; two equal paths and a tone on a data
 *            carrier
 *   takeover the demodulator alone, FFT 64, 256, and 1024: the direct path
 *            drops to a fifth between two preambles and an echo 3/8 of a prefix
 *            later comes up in its place. The cells after it keep their error,
 *            and demodulate() asks for no memory, before or after.
 * Each case but the last holds the share of the codewords decoded against a floor.
 *
 * Run with:  ./echo_link_test [fixed|short|fading|tracker|slow|drift|slip|tone|takeover ...]
 * Exits non-zero if any check fails.
 */

#include "alloc_counter.hpp"
#include "carrier_link_test_common.hpp"
#include "air_test_signal.hpp"
#include "routing.hpp"

using namespace cltest;

namespace {

double uniform(std::mt19937& r) { return static_cast<double>(r()) / 4294967296.0; }

/// White noise of `sigma2` a sample, the same with every compiler (the library's
/// normal distribution is not): one draw can move the figures here by points.
void addWhite(ComplexBuf& x, double sigma2, uint32_t seed) {
    std::mt19937 r(seed);
    for (ComplexSample& v : x) {
        const double u = uniform(r), turn = uniform(r);
        v += ComplexSample(std::polar(std::sqrt(-sigma2 * std::log(1.0 - u)), 2.0 * kPi * turn));
    }
}

/// A path of unit mean power that fades: 16 waves over the Doppler spectrum.
struct Fader {
    static constexpr int kWaves = 16;
    double hz[kWaves], turn[kWaves];
    Fader(std::mt19937& r, double doppler_hz) {
        for (int i = 0; i < kWaves; ++i) {
            hz[i]   = doppler_hz * std::cos(2.0 * kPi * (i + uniform(r)) / kWaves);
            turn[i] = uniform(r);
        }
    }
    std::complex<double> at(double t) const {
        std::complex<double> a(0.0, 0.0);
        for (int i = 0; i < kWaves; ++i) a += std::polar(1.0, 2.0 * kPi * std::fmod(hz[i] * t + turn[i], 1.0));
        return a / std::sqrt(static_cast<double>(kWaves));
    }
};

struct Echo {
    size_t samples = 0;
    double turn_hz = 0.0;       ///< turning of the echo against the direct path
    double fade_hz = 0.0;       ///< Doppler of both paths; 0: neither fades
    bool   single  = false;     ///< the direct path alone
    bool   tracker = false;     ///< a one-pole DC tracker at an eighth of a carrier spacing follows
    double slip_s  = 0.0;       ///< every so many seconds 3 samples are left out and put in again by turns
    double ppm     = 0.0;       ///< clock offset
    double tone_at = 0.0;       ///< a tone at this carrier (0: none)
    double tone_db = 0.0;       ///< its power over that of one carrier
    double tone_s  = 4.0;       ///< it starts here
};

/// x read at n (1 + ppm / 10^6): a windowed sinc over 32 samples.
ComplexBuf resampled(const ComplexBuf& x, double ppm) {
    ComplexBuf y(x.size());
    for (size_t n = 0; n < x.size(); ++n) {
        const double t = static_cast<double>(n) * (1.0 + ppm * 1e-6);
        const long c = static_cast<long>(std::floor(t));
        const double f = t - static_cast<double>(c), s0 = std::sin(kPi * f) / kPi;
        if (c < 15 || c + 16 >= static_cast<long>(x.size())) continue;
        std::complex<double> a(0.0, 0.0);
        if (f < 1e-9) a = std::complex<double>(x[static_cast<size_t>(c)]);
        else
            for (long k = -15; k <= 16; ++k) {
                const double u = static_cast<double>(k) - f, w = 0.5 + 0.5 * std::cos(kPi * u / 17.0);
                a += std::complex<double>(x[static_cast<size_t>(c + k)]) * (((k & 1) ? s0 : -s0) / u * w);
            }
        y[n] = ComplexSample(a);
    }
    return y;
}

/// Codewords decoded, of those the receiver finished, in percent.
double decodedPct(const OFDMParams& ofdm, const Echo& e, double over_db, double seconds, uint32_t seed, uint8_t mode = 12) {
    CarrierModes modes;
    modes.declared = {mode};
    CarrierLinkConfig cfg = makeCarrierLinkConfig(ofdm, modes);
    cfg.tx_mode = mode;
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);

    CarrierTx tx(cfg);
    Packets pk(seed);
    ComplexBuf s;
    while (static_cast<double>(s.size()) < seconds * fs) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(s);
    }

    std::mt19937 r(4000 + seed);
    const Fader a(r, e.fade_hz), b(r, e.fade_hz);
    const double turn = uniform(r), half = std::sqrt(0.5);
    auto direct = [&](double t) { return e.fade_hz > 0.0 ? half * a.at(t) : std::complex<double>(half, 0.0); };
    auto echo   = [&](double t) { return e.fade_hz > 0.0 ? half * b.at(t) : std::polar(half, 2.0 * kPi * std::fmod(turn + e.turn_hz * t, 1.0)); };
    ComplexBuf x(s.size());
    constexpr size_t kStep = 32;      // gains on a line between points this far apart
    for (size_t i = 0; i < s.size(); i += kStep) {
        const double t0 = static_cast<double>(i) / fs, t1 = static_cast<double>(i + kStep) / fs;
        const std::complex<double> a0 = direct(t0), a1 = direct(t1), b0 = echo(t0), b1 = echo(t1);
        for (size_t k = i; k < std::min(i + kStep, s.size()); ++k) {
            const double w = static_cast<double>(k - i) / static_cast<double>(kStep);
            std::complex<double> v = (a0 + (a1 - a0) * w) * std::complex<double>(s[k]);
            if (e.single) v = std::complex<double>(s[k]);
            else if (k >= e.samples) v += (b0 + (b1 - b0) * w) * std::complex<double>(s[k - e.samples]);
            x[k] = ComplexSample(v);
        }
    }
    if (e.tracker) {
        const double take = 1.0 - std::exp(-2.0 * kPi * kIqDcCutoffPerNearestHz / static_cast<double>(cfg.ofdm.fft_size));
        std::complex<double> dc(0.0, 0.0);
        for (ComplexSample& v : x) {
            dc += take * (std::complex<double>(v) - dc);
            v = ComplexSample(std::complex<double>(v) - dc);
        }
    }
    if (e.ppm != 0.0) x = resampled(x, e.ppm);
    if (e.slip_s > 0.0) {
        ComplexBuf y;
        y.reserve(x.size() + 64);
        double next = e.slip_s * fs;
        bool out = true;
        for (size_t n = 0; n < x.size(); ++n) {
            if (static_cast<double>(n) >= next) {
                next += e.slip_s * fs;
                if (out) n += 3;
                else     y.insert(y.end(), 3, x[n]);
                out = !out;
                if (n >= x.size()) break;
            }
            y.push_back(x[n]);
        }
        x.swap(y);
    }
    if (e.tone_at != 0.0) {
        const SubcarrierAllocation al = computeAllocation(cfg.ofdm);
        const double carrier = meanPower(s) / static_cast<double>(al.dataCount() + al.pilotCount());
        const double level = std::sqrt(carrier * std::pow(10.0, e.tone_db / 10.0)), phase = uniform(r);
        const double turns = e.tone_at / static_cast<double>(cfg.ofdm.fft_size);
        for (size_t n = static_cast<size_t>(e.tone_s * fs); n < x.size(); ++n)
            x[n] += ComplexSample(std::polar(level, 2.0 * kPi * std::fmod(phase + turns * static_cast<double>(n), 1.0)));
    }
    addWhite(x, sigma2For(cfg, static_cast<double>(linkModeLossPointDb(mode)) + over_db), 1000 + seed);

    CarrierRx rx(cfg);
    for (size_t i = 0; i < x.size(); i += 4096) {
        rx.process(x.data() + i, std::min<size_t>(4096, x.size() - i));
        rx.takeFrames();
    }
    const CarrierRxStats st = rx.stats();
    return st.codewords ? 100.0 * static_cast<double>(st.codewords_ok) / static_cast<double>(st.codewords) : 0.0;
}

struct EchoPlan { airtest::Plan plan; double seconds; };

std::vector<EchoPlan> echoPlans() {
    const std::vector<airtest::Plan> p = airtest::measuredPlans();
    return {{p[0], 20.0}, {p[1], 60.0}, {p[3], 8.0}};
}

void hold(const EchoPlan& p, const std::string& what, const Echo& e, double over_db, double least, int runs, uint8_t mode = 12) {
    double sum = 0.0;
    for (int i = 0; i < runs; ++i) sum += decodedPct(p.plan.p, e, over_db, p.seconds, 31 + static_cast<uint32_t>(i), mode);
    const double pct = sum / runs;
    char m[200];
    std::snprintf(m, sizeof(m), "%s, %s: %.2f %% of the codewords decoded, at least %.1f", p.plan.name, what.c_str(), pct, least);
    std::printf("  %s\n", m);
    check(pct >= least, m);
}

void fixedEchoes() {
    std::printf("=== Two equal paths, standing still ===\n");
    for (const EchoPlan& p : echoPlans())
        for (int quarter = 1; quarter <= 3; ++quarter) {
            Echo e;
            e.samples = p.plan.p.cpLength() * static_cast<size_t>(quarter) / 4;
            hold(p, "echo at " + std::to_string(quarter) + "/4 of the prefix", e, 20.0, 99.0, 2);
        }
}

void shortEchoes() {
    std::printf("=== Two equal paths closer than the band resolves ===\n");
    for (const EchoPlan& p : echoPlans())
        for (size_t n = 1; n <= 2; ++n) {
            Echo e;
            e.samples = n;
            e.turn_hz = 0.02;
            hold(p, "echo " + std::to_string(n) + " samples away", e, 12.0, 90.0, 3);
        }
}

void fadingEchoes() {
    std::printf("=== Two equal paths, each fading ===\n");
    for (const EchoPlan& p : echoPlans()) {
        Echo e;
        e.samples = p.plan.p.cpLength() / 2;
        e.fade_hz = 0.5;
        hold(p, "echo at 2/4 of the prefix, 0.5 Hz", e, 24.0, 98.0, 4);
    }
}

uint8_t densestMode() {
    uint8_t top = 0;
    for (int i = 0; i < 64; ++i)
        if (linkMode(static_cast<uint8_t>(i)) && linkModeLossPointDb(static_cast<uint8_t>(i)) > linkModeLossPointDb(top)) top = static_cast<uint8_t>(i);
    return top;
}

void dcTracker() {
    std::printf("=== Behind the DC tracker of an I/Q route ===\n");
    const std::vector<airtest::Plan> p = airtest::measuredPlans();
    const EchoPlan fft64{p[0], 20.0}, fft128{p[2], 14.0};
    Echo one, two;
    one.single = one.tracker = two.tracker = true;
    two.turn_hz = 0.02;
    hold(fft64, "4096-QAM 2/3, one path", one, 8.0, 97.0, 2, 38);
    // The pilots beside 0 Hz count for less than the others here.
    hold(fft64, "4096-QAM 9/10, one path", one, 6.0, 90.0, 3, densestMode());
    two.samples = 3;
    hold(fft64, "64-QAM 2/3, two paths", two, 16.0, 95.0, 4, 20);
    two.samples = 6;
    hold(fft128, "256-QAM 4/5, two paths", two, 18.0, 90.0, 4, 28);
}

void slowEchoes() {
    std::printf("=== Two equal paths fading slowly, the densest mode ===\n");
    const EchoPlan fft64{airtest::measuredPlans()[0], 40.0};
    Echo e;
    e.samples = fft64.plan.p.cpLength() / 2;
    e.fade_hz = 0.02;
    hold(fft64, "4096-QAM 9/10, 0.02 Hz", e, 10.0, 93.0, 6, densestMode());
}

void drift() {
    std::printf("=== A clock offset on two close paths ===\n");
    const EchoPlan fft256{airtest::measuredPlans()[3], 6.0};
    Echo e;
    e.samples = 1;
    e.turn_hz = 0.05;
    e.ppm     = 250.0;
    // Measured 86.0, and 80.9 with the zero taken off after the scaling. A draw
    // moves by up to 40 points with the phase between the paths, so many of them.
    hold(fft256, "256-QAM 2/3, echo 1 sample away, 250 ppm", e, 8.0, 83.5, 24, 26);
}

void slips() {
    std::printf("=== The timing slips ===\n");
    const EchoPlan fft128{airtest::measuredPlans()[2], 14.0};
    Echo e;
    e.single = true;
    e.slip_s = 0.9;
    hold(fft128, "256-QAM 2/3, 3 samples every 0.9 s", e, 6.0, 98.0, 4, 26);
    // Some of these fall inside a symbol, which is then no path's at all (89.8,
    // and 82.6 when that symbol decides).
    const EchoPlan fft256{airtest::measuredPlans()[3], 8.0};
    e.slip_s = 0.5;
    hold(fft256, "1024-QAM, 3 samples every 0.5 s", e, 3.0, 86.5, 6, 32);
    e.slip_s = 0.9;
    // The pilot under a tone is no sign of a second path.
    e.tone_at = 9.1;
    e.tone_db = 6.0;
    e.tone_s  = 1.5;
    hold(fft256, "256-QAM 2/3, the same with a tone 6 dB over a carrier", e, 4.0, 95.0, 4, 26);
}

void tones() {
    std::printf("=== A tone on a pilot ===\n");
    const EchoPlan fft64{airtest::measuredPlans()[0], 20.0};
    Echo e;
    e.single  = true;
    e.tone_at = 9.1;
    e.tone_db = 13.0;
    hold(fft64, "QPSK, 13 dB over a carrier", e, 6.0, 85.0, 4, 8);
    e.tone_db = -3.0;
    hold(fft64, "1024-QAM, 3 dB under a carrier", e, 6.0, 90.0, 4, 32);
    // On a data carrier it is the same error in both interpolators' scores and
    // must not decide between them (98.7, and 39.0 with the local one taken
    // when it is worse by up to 1 dB).
    const EchoPlan fft256{airtest::measuredPlans()[3], 8.0};
    e.single  = false;
    e.samples = fft256.plan.p.cpLength() * 3 / 8;
    e.tone_at = 8.0;
    e.tone_db = 20.0;
    e.tone_s  = 1.5;
    hold(fft256, "16-QAM, 20 dB over a data carrier, two paths", e, 3.0, 95.0, 5);
}

/// Error of the cells of symbols [from, to) in dB, and the allocations made there.
struct Span { double evm_db = 0.0; long allocs = 0; };

void takeOver() {
    std::printf("=== An echo takes over between two preambles ===\n");
    for (uint16_t fft : {uint16_t(64), uint16_t(256), uint16_t(1024)}) {
        OFDMParams p = airtest::ofdmOf(fft, 48000, CyclicPrefix::CP_1_8, 0);
        p.modulation = Modulation::QAM16;
        OFDMModulator tx(p);
        constexpr size_t kSymbols = 80, kChange = 30;
        const size_t bits = kSymbols * tx.bitsPerOFDMSymbol(), sym = p.symbolLength(), echo = p.cpLength() * 3 / 8;
        std::vector<uint8_t> payload((bits + 7) / 8);
        std::mt19937 r(5);
        for (uint8_t& b : payload) b = static_cast<uint8_t>(r() & 0xFF);
        ComplexBuf s = tx.generatePreamble(), data, ref;
        const size_t first = 10 * (p.fft_size / 4) - p.cpLength() / 2;     // window half a prefix early
        tx.modulateBits(payload.data(), bits, data);
        s.insert(s.end(), data.begin(), data.end());
        SymbolMapper(p.modulation).mapBytes(payload.data(), bits, ref);
        const size_t change = first + (2 + kChange) * sym;
        ComplexBuf y(s.size() + sym);
        for (size_t i = 0; i < s.size(); ++i) {
            const bool late = i >= change;
            y[i] = s[i] * (late ? 0.2f : 1.f);
            if (late) y[i] += s[i - echo];
        }
        addWhite(y, meanPower(data) * 1e-3, 9);

        OFDMDemodulator rx(p);
        rx.enableMMSE();
        rx.processPreamble(ComplexBuf(y.begin() + static_cast<std::ptrdiff_t>(first),
                                      y.begin() + static_cast<std::ptrdiff_t>(first + 2 * sym)));
        ComplexBuf in(sym), out(data.size());
        Span span[2];
        size_t k = 0;
        for (size_t n = 0; n < kSymbols; ++n) {
            const auto at = y.begin() + static_cast<std::ptrdiff_t>(first + (2 + n) * sym);
            std::copy(at, at + static_cast<std::ptrdiff_t>(sym), in.begin());
            g_allocs = 0;
            g_count_allocs = true;
            rx.demodulate(in, out);
            g_count_allocs = false;
            // The first symbols of a stream size the buffers; the ones after a
            // change are the smoothing's.
            const int part = n >= 4 && n < kChange ? 0 : n >= kChange + 20 ? 1 : -1;
            if (n >= 4) span[n >= kChange ? 1 : 0].allocs += g_allocs;
            for (const ComplexSample& v : out) {
                if (part >= 0) span[part].evm_db += std::norm(v - ref[k]) / std::norm(ref[k]);
                ++k;
            }
        }
        const double cells = static_cast<double>(out.size());
        span[0].evm_db = 10.0 * std::log10(span[0].evm_db / (cells * (kChange - 4)));
        span[1].evm_db = 10.0 * std::log10(span[1].evm_db / (cells * (kSymbols - kChange - 20)));
        char m[200];
        std::snprintf(m, sizeof(m), "FFT %u: cells at %.1f dB before the echo takes over and %.1f dB after, at most -20", unsigned(fft), span[0].evm_db, span[1].evm_db);
        std::printf("  %s\n", m);
        check(span[0].evm_db <= -20.0 && span[1].evm_db <= -20.0, m);
        std::snprintf(m, sizeof(m), "FFT %u: demodulate() made %ld and %ld allocations, none expected", unsigned(fft), span[0].allocs, span[1].allocs);
        std::printf("  %s\n", m);
        check(span[0].allocs == 0 && span[1].allocs == 0, m);
    }
}

} // namespace

int main(int argc, char** argv) {
    auto wanted = [&](const char* name) {
        for (int i = 1; i < argc; ++i) if (std::strcmp(argv[i], name) == 0) return true;
        return argc < 2;
    };
    if (wanted("fixed"))  fixedEchoes();
    if (wanted("short"))  shortEchoes();
    if (wanted("fading")) fadingEchoes();
    if (wanted("tracker")) dcTracker();
    if (wanted("slow")) slowEchoes();
    if (wanted("drift")) drift();
    if (wanted("slip")) slips();
    if (wanted("tone")) tones();
    if (wanted("takeover")) takeOver();
    std::printf("echo_link_test: %d checks, %d failed\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
