/**
 * @file dsp_primitives_test.cpp
 * @brief Unit tests for Phase 1-5 additions: DC blocker, IQ balance, NCO,
 *        polyphase, CIC, power ramp, squelch, Zadoff-Chu, integer CFO,
 *        phase tracker, SRO, sync FSM, AMC, MIMO, multi-stream.
 *
 * No external test framework — uses simple assert-and-print pattern to
 * stay consistent with the rest of v2's tests.
 */
#include "dc_blocker.hpp"
#include "iq_balance.hpp"
#include "nco.hpp"
#include "polyphase.hpp"
#include "cic.hpp"
#include "power_ramp.hpp"
#include "squelch.hpp"
#include "zadoff_chu.hpp"
#include "integer_cfo.hpp"
#include "ofdm.hpp"
#include "symbol_mapper.hpp"
#include "simd_helpers.hpp"
#include "phase_tracker.hpp"
#include "sample_rate_offset.hpp"
#include "sync_fsm.hpp"
#include "amc.hpp"
#include "mimo.hpp"
#include "mimo_pipeline.hpp"
#include "multi_stream.hpp"
#include "snr_calculator.hpp"   // modulationName / fecRateName
#ifdef GW_ENABLE_AUDIO
#include "hw_audio.hpp"
#endif

#include <algorithm>
#include <array>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

using namespace gw;

namespace {

int g_passed = 0;
int g_failed = 0;

#define CHECK(cond, msg) \
    do { \
        if (cond) { ++g_passed; std::printf("  PASS %s\n", msg); } \
        else      { ++g_failed; std::printf("  FAIL %s\n", msg); } \
    } while (0)

#define NEAR(a, b, eps) (std::fabs((a) - (b)) <= (eps))

void test_dc_blocker() {
    std::printf("[dc_blocker]\n");
    DCBlocker bl;
    bl.setCutoff(50.f, 48000.f);
    // Apply DC offset of +1.0 to a sine — output should converge near zero mean
    std::vector<float> buf(48000);
    for (size_t i = 0; i < buf.size(); ++i)
        buf[i] = 1.0f + std::sin(2.f * static_cast<float>(M_PI) * 1000.f * static_cast<float>(i) / 48000.f);
    bl.process(buf.data(), buf.size());
    float mean = 0.f;
    for (size_t i = 24000; i < buf.size(); ++i) mean += buf[i];
    mean /= 24000.f;
    CHECK(NEAR(mean, 0.f, 0.05f), "DC blocker removes DC offset");
}

void test_nco() {
    std::printf("[nco]\n");
    TableNCO osc;
    // Use 4 kHz at 48 kHz so a quarter cycle is exactly 3 samples — keeps the
    // expected phase a small power-of-two multiple of inc and avoids the 1000/48 kHz
    // rounding that loses bits in 32-bit phase accumulator math.
    osc.setFrequency(4000.0, 48000.0);
    float c, s;
    // step() returns the value AT current phase, then advances. So the first
    // call returns cos(0)=1, sin(0)=0; the 4th call returns cos(3·inc) = cos(π/2).
    osc.stepRealImag(c, s);
    CHECK(NEAR(c, 1.f, 0.01f), "NCO cos(0) = 1");
    CHECK(NEAR(s, 0.f, 0.01f), "NCO sin(0) = 0");
    osc.stepRealImag(c, s);  // phase = 1·inc (30°)
    osc.stepRealImag(c, s);  // phase = 2·inc (60°)
    osc.stepRealImag(c, s);  // phase = 3·inc (90°) — read here
    CHECK(NEAR(c, 0.f, 0.05f) && NEAR(s, 1.f, 0.05f), "NCO sin(π/2) ≈ 1");
}

void test_iq_balance() {
    std::printf("[iq_balance]\n");
    // Generate skewed I/Q (ε amplitude error, no phase error) and verify
    // balance estimate converges in the right direction.
    IQBalanceConfig cfg;
    cfg.ema_alpha = 1e-3f;  // faster for test
    IQBalance bal(cfg);
    std::vector<ComplexSample> sig(20000);
    for (size_t i = 0; i < sig.size(); ++i) {
        float t = static_cast<float>(i) / 48000.f;
        const float TWO_PI_F = 2.f * static_cast<float>(M_PI);
        sig[i] = ComplexSample(1.5f * std::cos(TWO_PI_F * 1000.f * t),
                                1.0f * std::sin(TWO_PI_F * 1000.f * t));
    }
    bal.process(sig.data(), sig.size());
    CHECK(std::fabs(bal.amplitudeImbalanceDb()) > 0.1f,
          "IQ balance detects amplitude skew");
}

// Amplitude and residual power of a real tone at normalised frequency `f`,
// measured by projection onto exp(-j2*pi*f*n) over `n` samples starting at
// `skip` (which must clear the filter's group delay). Returns the tone
// amplitude; `sdr_db` gets 10*log10(tone power / everything else).
double toneAmplitude(const float* x, size_t skip, size_t n, double f,
                     double* sdr_db) {
    // Analyse a whole number of cycles. A partial cycle leaks into the
    // residual and caps the measurable SDR at a few tens of dB, which would
    // make the gate a property of the buffer length rather than of the
    // filter.
    if (f > 0.0) {
        const double cycles = std::floor(static_cast<double>(n) * f);
        if (cycles >= 4.0) {
            const size_t whole = static_cast<size_t>(cycles / f);
            if (whole >= 8 && whole <= n) n = whole;
        }
    }
    double re = 0.0, im = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double ph = 2.0 * M_PI * f * static_cast<double>(i);
        const double v = x[skip + i];
        re += v * std::cos(ph);
        im -= v * std::sin(ph);
    }
    re *= 2.0 / static_cast<double>(n);
    im *= 2.0 / static_cast<double>(n);
    const double amp = std::sqrt(re * re + im * im);
    // Residual against the fitted sinusoid, not (total - tone power): the
    // difference of two nearly equal sums loses every digit that matters.
    double tone_pow = 0.0, resid_pow = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double ph  = 2.0 * M_PI * f * static_cast<double>(i);
        const double fit = re * std::cos(ph) - im * std::sin(ph);
        const double d   = static_cast<double>(x[skip + i]) - fit;
        tone_pow  += fit * fit;
        resid_pow += d * d;
    }
    if (sdr_db) {
        *sdr_db = 10.0 * std::log10(std::max(tone_pow, 1e-30) /
                                    std::max(resid_pow, 1e-30));
    }
    return amp;
}

void fillTone(std::vector<float>& v, double f_norm, float amp = 1.f) {
    for (size_t i = 0; i < v.size(); ++i)
        v[i] = amp * static_cast<float>(
                   std::sin(2.0 * M_PI * f_norm * static_cast<double>(i)));
}

// The count-only assertion this replaces ("n == 1024") is produced by the
// decimator's ++count_/count_==M_ bookkeeping alone and is true for any tap
// set, including all zeros. These check the values: the passband survives at
// unity gain and everything above the new Nyquist is actually filtered out.
void test_polyphase_decimator() {
    std::printf("[polyphase_decimator]\n");
    const size_t NIN = 8192;
    for (size_t M : {size_t(4), size_t(6)}) {
        PolyphaseDecimator dec(M);
        const double nyq = 0.5 / static_cast<double>(M);   // new Nyquist

        // --- Passband: a tone at half the new Nyquist must come through at
        //     unity gain. It appears at f*M in the decimated stream. ---
        const double f_pass = 0.5 * nyq;
        std::vector<float> in(NIN), out(NIN / M + 32);
        fillTone(in, f_pass);
        size_t n = dec.process(in.data(), in.size(), out.data());
        double sdr = 0.0;
        // Skip a generous slice of the output to clear the prototype's group
        // delay (~protoLength()/2 input samples), then analyse a whole
        // number of cycles.
        const size_t skip = std::min<size_t>(n / 2, 1024);
        const size_t span = (n > skip) ? (n - skip) : 0;
        double amp = (span > 64) ? toneAmplitude(out.data(), skip, span,
                                                 f_pass * static_cast<double>(M),
                                                 &sdr)
                                 : 0.0;
        char label[224];
        std::snprintf(label, sizeof(label),
                      "PolyphaseDecimator(%zu): %zu outs, passband gain "
                      "%.3f (%.2f dB), SDR %.1f dB, design stopband %.1f dB",
                      M, n, amp, 20.0 * std::log10(std::max(amp, 1e-30)),
                      sdr, static_cast<double>(dec.measuredStopbandDb()));
        CHECK(n == NIN / M && std::fabs(amp - 1.0) < 0.06 && sdr > 40.0, label);

        // --- Stopband: a tone just above the new Nyquist must be rejected.
        //     Without it the decimator aliases that energy straight into the
        //     passband; the old count-only test could not see the difference.
        dec.reset();
        const double f_stop = nyq * 1.05;
        fillTone(in, f_stop);
        n = dec.process(in.data(), in.size(), out.data());
        double peak = 0.0;
        for (size_t i = (n > 512 ? 512 : 0); i < n; ++i)
            peak = std::max(peak, static_cast<double>(std::fabs(out[i])));
        const double rej_db = 20.0 * std::log10(std::max(peak, 1e-30));
        std::snprintf(label, sizeof(label),
                      "PolyphaseDecimator(%zu): tone at 1.05x new Nyquist "
                      "rejected by %.1f dB", M, -rej_db);
        // The design asks for 80 dB; gate at 60 to leave room for the finite
        // analysis window and the transition-band shoulder at 1.05x.
        CHECK(rej_db < -60.0, label);
    }
}

// PolyphaseInterpolator and RationalResampler had NO test at all, which is
// why a prototype length that ignored L/M (one tap per phase at L=160, i.e.
// a windowed sample-and-hold) shipped in the GUI's 44.1 kHz file-load path.
void test_polyphase_interpolator() {
    std::printf("[polyphase_interpolator]\n");
    const size_t L = 4, NIN = 4096;
    PolyphaseInterpolator interp(L);
    std::vector<float> in(NIN), out(NIN * L + 32);
    const double f_in = 0.05;                       // well inside the passband
    fillTone(in, f_in);
    size_t n = interp.process(in.data(), in.size(), out.data());
    double sdr = 0.0;
    const size_t skip = 2048;
    const double amp = toneAmplitude(out.data(), skip, n - skip,
                                     f_in / static_cast<double>(L), &sdr);
    char label[224];
    std::snprintf(label, sizeof(label),
                  "PolyphaseInterpolator(%zu): %zu outs, gain %.3f, SDR "
                  "%.1f dB, %zu taps/phase, design stopband %.1f dB",
                  L, n, amp, sdr, interp.tapsPerPhase(),
                  static_cast<double>(interp.measuredStopbandDb()));
    // A degenerate one-tap-per-phase design is a zero-order hold: it holds
    // the gain but drops SDR into the single digits.
    CHECK(n == NIN * L && std::fabs(amp - 1.0) < 0.06 && sdr > 40.0 &&
          interp.tapsPerPhase() > 4, label);
}

void test_rational_resampler() {
    std::printf("[rational_resampler]\n");
    // 44100 -> 48000 (160/147) is the case the GUI hits on every 44.1 kHz
    // file load, and the one a fixed-length prototype degenerates on: at
    // L=160 a ~102-tap prototype leaves ONE tap per phase.
    struct Case { size_t L, M; double f_hz; double rate_in; const char* tag; };
    const Case cases[] = {
        { 160, 147, 1000.0, 44100.0, "44100->48000" },
        { 147, 160,  900.0, 48000.0, "48000->44100" },
        {   2,   1, 2000.0, 48000.0, "48000->96000" },
    };
    for (const auto& c : cases) {
        RationalResampler rs(c.L, c.M);
        const size_t NIN = 32768;
        const double f_in = c.f_hz / c.rate_in;
        const double f_out = f_in * static_cast<double>(c.M) /
                             static_cast<double>(c.L);
        std::vector<float> in(NIN), out(rs.outputCount(NIN) + c.L + 8);
        fillTone(in, f_in);
        size_t n = rs.process(in.data(), in.size(), out.data());
        double sdr = 0.0;
        const size_t skip = std::min<size_t>(n / 2, 8192);
        const double amp = toneAmplitude(out.data(), skip, n - skip, f_out,
                                         &sdr);
        char label[256];
        std::snprintf(label, sizeof(label),
                      "RationalResampler %s (%zu/%zu): %zu outs, gain %.4f "
                      "(%.2f dB), SDR %.1f dB, %zu taps/phase",
                      c.tag, c.L, c.M, n, amp,
                      20.0 * std::log10(std::max(amp, 1e-30)), sdr,
                      rs.tapsPerPhase());
        // Unity passband gain to within 0.5 dB and 40 dB of signal-to-
        // distortion. The one-tap-per-phase degeneration measured 0.174
        // amplitude (-15.2 dB) and about 5 dB of SDR on the first case.
        CHECK(std::fabs(20.0 * std::log10(std::max(amp, 1e-30))) < 0.5 &&
              sdr > 40.0 && rs.tapsPerPhase() > 4, label);
    }
}

void test_cic_decimator() {
    std::printf("[cic_decimator]\n");
    CICDecimator cic(8, 3, 1);
    std::vector<float> in(2048), out(256 + 16);
    for (size_t i = 0; i < in.size(); ++i) in[i] = 1.0f;  // DC
    size_t n = cic.process(in.data(), in.size(), out.data());
    CHECK(n == 256, "CIC decimator produces N/R outputs");
    // DC should pass at unit gain
    CHECK(NEAR(out[100], 1.0f, 0.05f), "CIC unity DC gain");
}

void test_power_ramp() {
    std::printf("[power_ramp]\n");
    PowerRamp r(64);
    r.setKey(true);
    float prev = 0.f;
    bool monotone = true;
    for (int i = 0; i < 100; ++i) {
        float g = r.step();
        if (g < prev - 1e-5f) monotone = false;
        prev = g;
    }
    CHECK(monotone, "Power ramp envelope is monotone non-decreasing");
    CHECK(r.isOn(), "Power ramp reaches ON");

    // Ramp-DOWN: the key-off path was unreachable in production (issue #5).
    // After key-off the envelope must fall monotonically and reach 0.
    r.setKey(false);
    prev = 1.f;
    bool down_monotone = true;
    for (int i = 0; i < 100; ++i) {
        float g = r.step();
        if (g > prev + 1e-5f) down_monotone = false;
        prev = g;
    }
    CHECK(down_monotone, "Power ramp envelope is monotone non-increasing after key-off");
    CHECK(r.isOff(), "Power ramp reaches OFF (carrier fully ramped down)");
}

void test_squelch() {
    std::printf("[squelch]\n");
    SquelchConfig cfg;
    cfg.attack_samples = 32;
    cfg.hold_samples   = 32;
    Squelch sq(cfg);
    // Strong signal opens
    for (int i = 0; i < 200; ++i) sq.processSample(0.5f);
    CHECK(sq.isOpen(), "Squelch opens on strong signal");
    // Silence closes
    for (int i = 0; i < 1000; ++i) sq.processSample(1e-6f);
    CHECK(!sq.isOpen(), "Squelch closes on silence");
}

void test_zadoff_chu() {
    std::printf("[zadoff_chu]\n");
    auto seq = zadoffChu(64, 25);
    // Constant amplitude
    bool flat = true;
    for (auto& s : seq) if (!NEAR(std::abs(s), 1.0f, 1e-4f)) flat = false;
    CHECK(flat, "ZC has constant amplitude");
    CHECK(seq.size() == 64, "ZC has correct length");
}

void test_integer_cfo() {
    std::printf("[integer_cfo]\n");
    const size_t N = 64;
    const size_t DMAX = 8;

    // Zadoff-Chu, not a flat rectangle. A rectangular reference is symmetric
    // about DC, so it cannot distinguish +d from -d: a sign-inverted search
    // scores identically and a `return 0;` stub is indistinguishable from a
    // working estimator. ZC has an impulsive circular autocorrelation, which
    // gives one unambiguous peak and a signed answer.
    ComplexBuf ref(N, ComplexSample(0.f, 0.f));
    {
        auto zc = zadoffChu(N, 25);
        // Leave a guard at the ±Nyquist edges, mirroring a real allocation,
        // so a shift has somewhere to slide into.
        for (size_t i = 0; i < N; ++i) {
            const size_t dist_from_dc = std::min(i, N - i);
            if (i != 0 && dist_from_dc <= N / 2 - DMAX) ref[i] = zc[i];
        }
    }
    IntegerCFOEstimator est(N, ref, DMAX);
    FFTEngine fft(N);

    // A carrier offset of d subcarriers slides the whole received spectrum
    // UP by d bins, wrapping circularly. Build exactly that, take it to the
    // time domain, and require the estimator to return d — including its
    // sign, and including the ends of the ±8-bin search range.
    int wrong = 0;
    char detail[160] = {0};
    for (int d = -static_cast<int>(DMAX); d <= static_cast<int>(DMAX); ++d) {
        ComplexBuf shifted(N, ComplexSample(0.f, 0.f));
        for (size_t k = 0; k < N; ++k) {
            int kd = (static_cast<int>(k) + d) % static_cast<int>(N);
            if (kd < 0) kd += static_cast<int>(N);
            shifted[static_cast<size_t>(kd)] = ref[k];
        }
        ComplexBuf td;
        fft.inverse(shifted, td);
        int got = est.estimate(td);
        if (got != d) {
            ++wrong;
            if (detail[0] == '\0')
                std::snprintf(detail, sizeof(detail),
                              " (first miss: injected %+d, returned %+d)", d, got);
        }
    }
    char label[224];
    std::snprintf(label, sizeof(label),
                  "Integer CFO recovers every offset in [-%zu, +%zu] exactly "
                  "(%d wrong)%s", DMAX, DMAX, wrong, detail);
    CHECK(wrong == 0, label);

    // Range contract. Offsets larger than the configured search range are
    // outside what the estimator can resolve, and the answer it gives there
    // is not meaningful — but it must never report a shift the caller would
    // then apply outside the range it asked for. Sweep every possible
    // circular offset and require the answer to stay inside [-DMAX, +DMAX].
    int out_of_range = 0, worst = 0;
    for (int d = 0; d < static_cast<int>(N); ++d) {
        ComplexBuf shifted(N, ComplexSample(0.f, 0.f));
        for (size_t k = 0; k < N; ++k) {
            const size_t kd = (k + static_cast<size_t>(d)) % N;
            shifted[kd] = ref[k];
        }
        ComplexBuf td;
        fft.inverse(shifted, td);
        const int got = est.estimate(td);
        if (std::abs(got) > static_cast<int>(DMAX)) {
            ++out_of_range;
            worst = got;
        }
    }
    std::snprintf(label, sizeof(label),
                  "Integer CFO never reports a shift outside its own +/-%zu "
                  "search range over all %zu offsets (%d violations, worst "
                  "%+d)", DMAX, N, out_of_range, worst);
    CHECK(out_of_range == 0, label);
}

// OFDMDemodulator::enableIntegerCFO() is a DIAGNOSTIC: the long preamble is
// one Zadoff-Chu sequence, whose bin shift is indistinguishable from a
// timing offset, so the estimate is reported and never applied. Pin that:
// with the window cp/2 early (the engine's acquisition placement) and a
// 0.3-subcarrier offset the Moose derotation corrects, enabling it must not
// change a single demodulated value. Applied as a circular spectrum shift it
// read +12 bins here and took the payload from -135 dB to +11 dB EVM.
void test_integer_cfo_diagnostic() {
    std::printf("[integer_cfo_diagnostic]\n");
    OFDMParams p;
    p.fft_size     = 256;
    p.sample_rate  = 48000;
    p.target_bw_hz = 19200.f;
    p.modulation   = Modulation::QPSK;
    OFDMModulator tx(p);
    const size_t N = p.fft_size, sym = p.symbolLength(), cp = p.cpLength();
    const size_t nsym = 20;
    const size_t bits = nsym * tx.bitsPerOFDMSymbol();
    std::vector<uint8_t> payload((bits + 7) / 8);
    std::mt19937 rng(0xC0FFEEu);
    for (auto& b : payload) b = static_cast<uint8_t>(rng() & 0xFF);
    ComplexBuf s = tx.generatePreamble(), data;
    tx.modulateBits(payload.data(), bits, data);
    s.insert(s.end(), data.begin(), data.end());
    const double eps = 0.3;   // subcarriers
    for (size_t i = 0; i < s.size(); ++i) {
        const double ph = 2.0 * M_PI * eps * static_cast<double>(i) /
                          static_cast<double>(N);
        s[i] *= ComplexSample(static_cast<float>(std::cos(ph)),
                              static_cast<float>(std::sin(ph)));
    }
    SymbolMapper mapper(p.modulation);
    ComplexBuf ref;
    mapper.mapBytes(payload.data(), bits, ref);

    const size_t long_start = 10 * (N / 4) - cp / 2;   // window cp/2 early
    auto demod = [&](bool integer_cfo, int& reported, double& evm_db) {
        OFDMDemodulator rx(p);
        if (integer_cfo) rx.enableIntegerCFO();
        const ComplexBuf longs(s.begin() + static_cast<long>(long_start),
                               s.begin() + static_cast<long>(long_start + 2 * sym));
        rx.processPreamble(longs);
        reported = rx.lastIntegerCFO();
        ComplexBuf all;
        size_t pos = long_start + 2 * sym;
        for (size_t n = 0; n < nsym; ++n, pos += sym) {
            const ComplexBuf one(s.begin() + static_cast<long>(pos),
                                 s.begin() + static_cast<long>(pos + sym));
            ComplexBuf d;
            rx.demodulate(one, d);
            all.insert(all.end(), d.begin(), d.end());
        }
        double e = 0.0, pw = 0.0;
        for (size_t k = 0; k < all.size() && k < ref.size(); ++k) {
            e  += std::norm(all[k] - ref[k]);
            pw += std::norm(ref[k]);
        }
        evm_db = 10.0 * std::log10(std::max(e, 1e-30) / std::max(pw, 1e-30));
        return all;
    };
    int rep_off = 0, rep_on = 0;
    double evm_off = 0.0, evm_on = 0.0;
    const ComplexBuf off = demod(false, rep_off, evm_off);
    const ComplexBuf on  = demod(true,  rep_on,  evm_on);
    size_t differ = (off.size() == on.size()) ? 0 : 1;
    for (size_t k = 0; k < off.size() && k < on.size(); ++k)
        if (off[k] != on[k]) ++differ;
    char label[240];
    std::snprintf(label, sizeof(label),
                  "integer-CFO diagnostic (reported %+d bins) leaves all %zu "
                  "demodulated values unchanged (%zu differ); EVM %.1f dB",
                  rep_on, on.size(), differ, evm_on);
    CHECK(differ == 0 && evm_off < -60.0, label);
}

// simd::distSquared (the soft demapper's inner loop) must give the scalar
// answer whichever path the run-time dispatch takes — the AVX2 kernel on a
// CPU that has AVX2 and FMA, the scalar loop otherwise — for every length,
// including the tail past the last whole 8-lane block.
void test_simd_dispatch() {
    std::printf("[simd_dispatch]\n");
    std::mt19937 rng(0x51D0u);
    std::uniform_real_distribution<float> u(-3.f, 3.f);
    int bad = 0;
    double worst = 0.0;
    for (size_t n = 1; n <= 67; ++n) {
        std::vector<float> si(n), sq(n), d(n, -1.f);
        for (size_t i = 0; i < n; ++i) { si[i] = u(rng); sq[i] = u(rng); }
        const float rr = u(rng), ri = u(rng);
        simd::distSquared(rr, ri, si.data(), sq.data(), d.data(), n);
        for (size_t i = 0; i < n; ++i) {
            const double dr = static_cast<double>(rr) - si[i];
            const double dq = static_cast<double>(ri) - sq[i];
            const double ref = dr * dr + dq * dq;
            const double rel = std::fabs(static_cast<double>(d[i]) - ref) /
                               std::max(ref, 1e-12);
            worst = std::max(worst, rel);
            if (rel > 1e-5) ++bad;
        }
    }
    char label[200];
    std::snprintf(label, sizeof(label),
                  "distSquared matches the scalar formula for n = 1..67 on the "
                  "%s path (worst relative error %.1e)",
                  simd::avx2Available() ? "AVX2" : "scalar", worst);
    CHECK(bad == 0, label);
}

void test_phase_tracker() {
    std::printf("[phase_tracker]\n");
    PhaseTrackerConfig cfg;
    cfg.symbol_rate = 1000.f;
    cfg.loop_bw_hz  = 100.f;
    PhaseTracker pt(cfg);
    // Realistic feedback: a constant target phase, the PLL drives its output
    // toward it. Each iteration the detector sees (target - pt.phaseRad()).
    float target = 30.f * static_cast<float>(M_PI) / 180.f;
    for (int i = 0; i < 500; ++i) {
        float err = target - pt.phaseRad();
        // Wrap err into [-π, π]
        while (err >  static_cast<float>(M_PI)) err -= 2.f * static_cast<float>(M_PI);
        while (err < -static_cast<float>(M_PI)) err += 2.f * static_cast<float>(M_PI);
        pt.update(err);
    }
    CHECK(std::fabs(pt.phaseRad() - target) < 0.05f, "PLL converges toward target phase");

    // Thrown by errors of half a turn, again and again, the loop reads a rate
    // no pilot can tell from one within half a turn a symbol: it reads that one.
    ComplexBuf one(4, ComplexSample(1.f, 0.f));
    PhaseTracker hit(cfg);
    hit.detectResidual(one, one);
    double exact = 0.0;   // the same loop, never wrapped
    float worst = 0.f, before = 0.f;
    for (int i = 0; i < 200; ++i) {
        const float f0 = hit.freqRadPerSym();
        hit.update(3.f);
        const float moved = hit.freqRadPerSym() - f0;
        if (i == 0) before = moved;
        exact += before;
        worst = std::max(worst, std::fabs(hit.freqRadPerSym()));
    }
    const double off = std::remainder(exact - hit.freqRadPerSym(), 2.0 * M_PI);
    CHECK(exact > 8.0 && worst <= static_cast<float>(M_PI) + 1e-5f && std::fabs(off) < 1e-2,
          "the PLL's rate stays within half a turn a symbol, the same rate for the pilots");
}

// The search's ramps and the decoder's row pass, on whichever path the
// dispatch takes, against the plain formulas.
void test_search_and_decoder_kernels() {
    std::printf("[search_and_decoder_kernels]\n");
    std::mt19937 rng(0x7A3Bu);
    std::normal_distribution<float> nd(0.f, 1.f);
    double worst = 0.0;
    for (const size_t K : {size_t{2}, size_t{7}, size_t{16}}) {
        const size_t G = 4 * K, stride = 37, n = 29;
        std::vector<float> cr(stride * K + n), ci(cr.size()), cosT((G / 2 + 1) * K), sinT(cosT.size()), best(n, -1.f);
        for (float& v : cr) v = nd(rng);
        for (float& v : ci) v = nd(rng);
        for (size_t q = 0; q <= G / 2; ++q)
            for (size_t k = 0; k < K; ++k) {
                const double a = 2.0 * M_PI * static_cast<double>(q * k) / static_cast<double>(G);
                cosT[q * K + k] = static_cast<float>(std::cos(a));
                sinT[q * K + k] = static_cast<float>(std::sin(a));
            }
        simd::rampPeak(cr.data(), ci.data(), stride, K, G, cosT.data(), sinT.data(), best.data(), n);
        for (size_t j = 0; j < n; ++j) {
            double most = 0.0;
            for (size_t q = 0; q < G; ++q) {
                std::complex<double> sum(0.0, 0.0);
                for (size_t k = 0; k < K; ++k)
                    sum += std::complex<double>(cr[j + k * stride], ci[j + k * stride]) *
                           std::polar(1.0, -2.0 * M_PI * static_cast<double>(q * k) / static_cast<double>(G));
                most = std::max(most, std::norm(sum));
            }
            worst = std::max(worst, std::fabs(best[j] - most) / most);
        }
    }
    char label[160];
    std::snprintf(label, sizeof label, "rampPeak gives the largest ramp (worst relative error %.1e, the search allows 1e-3)", worst);
    CHECK(worst < 2e-5, label);

    // Rows of 1 to 40 edges, filled up to eights with the place at the end.
    const size_t vars = 200, rows = 60;
    int differ = 0, taken = 0;
    for (int round = 0; round < 20; ++round) {
        std::vector<uint32_t> var, blocks;
        std::vector<size_t> first, degree;
        std::vector<uint32_t> order(vars);
        for (size_t v = 0; v < vars; ++v) order[v] = static_cast<uint32_t>(v);
        for (size_t c = 0; c < rows; ++c) {
            std::shuffle(order.begin(), order.end(), rng);
            const size_t d = 1 + rng() % 40;
            first.push_back(var.size());
            degree.push_back(d);
            var.insert(var.end(), order.begin(), order.begin() + static_cast<std::ptrdiff_t>(d));
            var.resize((var.size() + 7) / 8 * 8, static_cast<uint32_t>(vars));
            blocks.push_back(static_cast<uint32_t>((var.size() - first.back()) / 8));
        }
        std::vector<float> msg(var.size()), post(vars + 1);
        for (float& v : msg) v = nd(rng);
        for (float& v : post) v = round % 4 == 3 ? static_cast<float>(static_cast<int>(rng() % 7) - 3) : 9.f * nd(rng);   // whole values: many ties
        post[vars] = 1e30f;
        std::vector<float> msg2 = msg, post2 = post;
        const float norm = 0.75f;
        if (!simd::minSumLayer(var.data(), msg.data(), blocks.data(), rows, post.data(), norm)) break;
        ++taken;
        for (size_t c = 0; c < rows; ++c) {
            std::vector<float> x(degree[c]);
            for (size_t e = 0; e < degree[c]; ++e) x[e] = post2[var[first[c] + e]] - msg2[first[c] + e];
            for (size_t e = 0; e < degree[c]; ++e) {
                float least = degree[c] == 1 ? 1e30f : std::numeric_limits<float>::max();
                bool minus = false;
                for (size_t o = 0; o < degree[c]; ++o)
                    if (o != e) { least = std::min(least, std::fabs(x[o])); minus ^= x[o] < 0.f; }
                least = std::min(norm * least, 50.f);
                const float next = minus ? -least : least;
                post2[var[first[c] + e]] += next - msg2[first[c] + e];
                msg2[first[c] + e] = next;
            }
        }
        for (size_t v = 0; v < vars; ++v) differ += post[v] != post2[v];
        for (size_t c = 0; c < rows; ++c)
            for (size_t e = 0; e < degree[c]; ++e) differ += msg[first[c] + e] != msg2[first[c] + e];
    }
    std::snprintf(label, sizeof label, "minSumLayer gives the plain formula's values exactly (%d rounds, %d values differ)", taken, differ);
    CHECK(differ == 0 && taken == (simd::avx2Available() ? 20 : 0), label);
}

void test_sro() {
    std::printf("[sro]\n");
    SROConfig cfg;
    cfg.ema_alpha = 1.0f;
    SROEstimator sro(cfg);
    // Simulate a linear phase ramp across 8 pilots: slope = 0.05 rad/bin
    std::vector<size_t> idx{4, 8, 12, 16, 20, 24, 28, 32};
    std::vector<float> phases(idx.size());
    for (size_t i = 0; i < idx.size(); ++i)
        phases[i] = 0.05f * static_cast<float>(idx[i]);
    float slope = sro.estimateSlope(idx, phases);
    CHECK(NEAR(slope, 0.05f, 0.01f), "SRO slope estimate matches input");
}

void test_sync_fsm() {
    std::printf("[sync_fsm]\n");
    SyncFSM fsm;
    CHECK(fsm.state() == SyncState::Searching, "FSM starts in Searching");
    for (int i = 0; i < 10; ++i) fsm.feed(true, 0.9f, 0.001f);
    CHECK(fsm.state() == SyncState::Locked, "FSM reaches Locked with good frames");
    for (int i = 0; i < 20; ++i) fsm.feed(false, 0.0f, 1.0f);
    CHECK(fsm.state() != SyncState::Locked, "FSM leaves Locked on bad frames");
}

void test_amc() {
    std::printf("[amc]\n");
    AMCConfig acfg;
    acfg.ema_alpha_snr = 1.0f;          // no smoothing — react instantly for the test
    acfg.min_dwell_frames = 0;
    AMCSelector amc(acfg);
    CHECK(!amc.table().empty(), "AMC builds threshold table");

    // The recommendation must be the MAX spectral-efficiency feasible mode,
    // not merely the highest-threshold one (threshold and SE are not
    // co-monotonic across the table). Verify against an independent scan at
    // every operating point, high SNR included: "SE > 1.0" is one notch
    // above the lowest mode in a 77-entry table and passes for almost any
    // wrong answer.
    auto maxFeasibleSE = [&](float snr) {
        float max_se = -1.f;
        for (const auto& e : amc.table())
            if (e.threshold_db + acfg.up_margin_db <= snr)
                max_se = std::max(max_se, e.spectral_eff_bps_hz);
        return max_se;   // negative when nothing is feasible
    };

    for (float snr : {25.f, 14.f, 6.f}) {
        AMCEntry r{};
        for (int i = 0; i < 4; ++i)
            r = amc.recommend(snr, Modulation::QPSK, FECRate::Rate_1_2);
        const float want = maxFeasibleSE(snr);
        char msg[176];
        std::snprintf(msg, sizeof(msg),
                      "AMC at %.0f dB picks the max-throughput feasible mode "
                      "(SE %.3f, best available %.3f)",
                      static_cast<double>(snr),
                      static_cast<double>(r.spectral_eff_bps_hz),
                      static_cast<double>(want));
        CHECK(want > 0.f && std::abs(r.spectral_eff_bps_hz - want) < 1e-3f, msg);
    }

    // Sub-threshold: the downgrade branch. This is the only coverage of it,
    // and it used to be `CHECK(true, ...)` with the recommendation thrown
    // away — which passes for a default-constructed entry (BPSK with
    // FECRate::None, an unsignallable mode), for a no-op, and for a
    // selector that leaves the link at 64-QAM 3/4 on a dead channel.
    //
    // The operating point is derived from the table instead of a fixed
    // -3 dB: it sits 0.25 dB above the most robust entry's upgrade point, so
    // exactly that entry is feasible. (The fixed -3 dB was only feasible
    // under the old threshold model, which put BPSK 1/4 at -5.4 dB; the
    // measurement-fitted model puts it at -2.9 dB.)
    {
        // The bottom of the table, found independently of the selector.
        float min_se = 1e30f, min_thr = 1e30f;
        float cur_se = -1.f;
        for (const auto& e : amc.table()) {
            min_se  = std::min(min_se, e.spectral_eff_bps_hz);
            min_thr = std::min(min_thr, e.threshold_db);
            if (e.mod == Modulation::QAM64 && e.fec == FECRate::Rate_3_4)
                cur_se = e.spectral_eff_bps_hz;
        }
        const float snr_low = min_thr + acfg.up_margin_db + 0.25f;

        AMCEntry rec{};
        for (int i = 0; i < 4; ++i)
            rec = amc.recommend(snr_low, Modulation::QAM64, FECRate::Rate_3_4);

        const float want = maxFeasibleSE(snr_low);
        char msg[224];
        std::snprintf(msg, sizeof(msg),
                      "AMC at %.2f dB downgrades to the lowest feasible entry: "
                      "%s %s, SE %.3f (table min %.3f, from SE %.3f), "
                      "threshold %.2f dB",
                      static_cast<double>(snr_low),
                      modulationName(rec.mod), fecRateName(rec.fec),
                      static_cast<double>(rec.spectral_eff_bps_hz),
                      static_cast<double>(min_se),
                      static_cast<double>(cur_se),
                      static_cast<double>(rec.threshold_db));
        CHECK(rec.fec != FECRate::None &&
              want > 0.f &&
              std::abs(rec.spectral_eff_bps_hz - want) < 1e-3f &&
              std::abs(rec.spectral_eff_bps_hz - min_se) < 1e-3f &&
              rec.spectral_eff_bps_hz < cur_se &&
              rec.threshold_db + acfg.up_margin_db <= snr_low, msg);

        // Dead channel: below EVERY threshold. The selector must still drop
        // to the most robust entry — it used to hold the current mode, which
        // is exactly the "leaves the link at 64-QAM 3/4 on a dead channel"
        // failure this block exists to catch.
        AMCSelector dead(acfg);
        AMCEntry d{};
        for (int i = 0; i < 4; ++i)
            d = dead.recommend(min_thr - 10.f, Modulation::QAM64, FECRate::Rate_3_4);
        std::snprintf(msg, sizeof(msg),
                      "AMC 10 dB below the whole table drops to the most "
                      "robust entry: %s %s (threshold %.2f, table min %.2f dB)",
                      modulationName(d.mod), fecRateName(d.fec),
                      static_cast<double>(d.threshold_db),
                      static_cast<double>(min_thr));
        CHECK(d.fec != FECRate::None &&
              std::abs(d.threshold_db - min_thr) < 1e-4f &&
              d.spectral_eff_bps_hz < cur_se, msg);
    }

    // #4 (SOTA): OLLA bias rises on failures, falls on successes.
    {
        AMCConfig oc;
        oc.olla_enabled = true;
        oc.olla_target_bler = 0.05f;
        oc.olla_step_db = 0.2f;
        AMCSelector olla(oc);
        for (int i = 0; i < 10; ++i) olla.reportFrameResult(false);
        float after_fail = olla.ollaBiasDb();
        CHECK(after_fail > 0.5f, "OLLA bias rises after repeated failures");
        for (int i = 0; i < 500; ++i) olla.reportFrameResult(true);
        CHECK(olla.ollaBiasDb() < after_fail,
              "OLLA bias falls back after sustained successes");
    }
}

// Recovery tests for the MIMO detectors that previously had ZERO coverage
// 2×2 Alamouti STBC, MRC, ZF and MMSE spatial-mux detectors.
void test_mimo_detectors() {
    std::printf("[mimo_detectors]\n");
    auto close = [](ComplexSample a, ComplexSample b, float tol) {
        return std::abs(a - b) < tol;
    };

    // --- 2×2 Alamouti STBC: transmit (s0,s1) over a non-trivial 2×2 H,
    //     form the received vectors per the Alamouti scheme, decode. ---
    {
        ComplexSample s0(0.7071f, 0.7071f), s1(-0.7071f, 0.7071f);
        std::array<std::array<ComplexSample, 2>, 2> H = {{
            {{ ComplexSample(0.8f, 0.2f), ComplexSample(0.3f, -0.5f) }},
            {{ ComplexSample(-0.4f, 0.6f), ComplexSample(0.9f, 0.1f) }}
        }};
        // Alamouti over two symbol times, per RX antenna r:
        //   t0: y0_r = h_r0·s0 + h_r1·s1
        //   t1: y1_r = -h_r0·conj(s1) + h_r1·conj(s0)
        std::array<ComplexSample, 2> y0, y1;
        for (size_t r = 0; r < 2; ++r) {
            y0[r] = H[r][0]*s0 + H[r][1]*s1;
            y1[r] = -H[r][0]*std::conj(s1) + H[r][1]*std::conj(s0);
        }
        ComplexSample d0, d1;
        alamoutiDecode2x2(y0, y1, H, d0, d1);
        CHECK(close(d0, s0, 1e-4f) && close(d1, s1, 1e-4f),
              "Alamouti 2x2 recovers both symbols over non-trivial H");
    }

    // --- MRC (1×3 SIMO): y_r = h_r·s; combiner must recover s. ---
    {
        ComplexSample s(0.5f, -0.5f);
        ComplexSample h[3] = { {0.6f,0.1f}, {-0.2f,0.7f}, {0.4f,-0.3f} };
        ComplexSample y[3];
        for (int r = 0; r < 3; ++r) y[r] = h[r]*s;
        CHECK(close(mrcCombine(y, h, 3), s, 1e-4f),
              "MRC 1x3 recovers the transmitted symbol");
    }

    // --- ZF 2×2 spatial mux on a well-conditioned H. ---
    std::array<std::array<ComplexSample, 2>, 2> H = {{
        {{ ComplexSample(1.0f, 0.0f), ComplexSample(0.3f, 0.2f) }},
        {{ ComplexSample(0.1f, -0.4f), ComplexSample(0.9f, 0.1f) }}
    }};
    std::array<ComplexSample, 2> x = {{ ComplexSample(1.f, 0.f),
                                        ComplexSample(-1.f, 0.5f) }};
    std::array<ComplexSample, 2> y;
    y[0] = H[0][0]*x[0] + H[0][1]*x[1];
    y[1] = H[1][0]*x[0] + H[1][1]*x[1];
    {
        auto xh = zfDetect2x2(y, H);
        CHECK(close(xh[0], x[0], 1e-3f) && close(xh[1], x[1], 1e-3f),
              "ZF 2x2 recovers both streams (well-conditioned H)");
    }
    // --- MMSE 2×2: at ~0 noise it should match ZF closely. ---
    {
        auto xh = mmseDetect2x2(y, H, 1e-6f);
        CHECK(close(xh[0], x[0], 1e-2f) && close(xh[1], x[1], 1e-2f),
              "MMSE 2x2 ≈ ZF at near-zero noise");
    }
    // --- Singular H: both detectors must return zeros, not NaN/inf. ---
    {
        std::array<std::array<ComplexSample, 2>, 2> Hs = {{
            {{ ComplexSample(1.f,0.f), ComplexSample(2.f,0.f) }},
            {{ ComplexSample(2.f,0.f), ComplexSample(4.f,0.f) }}  // rows linearly dependent
        }};
        std::array<ComplexSample, 2> ys = {{ ComplexSample(1.f,0.f), ComplexSample(2.f,0.f) }};
        auto zf = zfDetect2x2(ys, Hs);
        bool finite = std::isfinite(zf[0].real()) && std::isfinite(zf[1].real());
        CHECK(finite, "ZF 2x2 singular-H guard returns finite (no NaN/inf)");
    }
}

void test_alamouti() {
    std::printf("[alamouti]\n");
    ComplexSample s0(0.7071f, 0.7071f);
    ComplexSample s1(-0.7071f, 0.7071f);
    auto p = alamoutiEncode(s0, s1);
    // Channel: pure passes
    ComplexSample h0(1.f, 0.f), h1(1.f, 0.f);
    ComplexSample y0 = h0 * p.slot0[0] + h1 * p.slot0[1];
    ComplexSample y1 = h0 * p.slot1[0] + h1 * p.slot1[1];
    ComplexSample s0r, s1r;
    alamoutiDecode2x1(y0, y1, h0, h1, s0r, s1r);
    CHECK(NEAR(s0r.real(), s0.real(), 0.01f) && NEAR(s0r.imag(), s0.imag(), 0.01f),
          "Alamouti recovers s0");
    CHECK(NEAR(s1r.real(), s1.real(), 0.01f) && NEAR(s1r.imag(), s1.imag(), 0.01f),
          "Alamouti recovers s1");
}

// Value-level check of the MIMO transmit/receive pipeline. The old version
// asserted only that `recovered.size() == 2 * dataCount()` and never
// compared a single symbol or bit against what was sent, so a detector that
// emitted the right number of zeros passed.
//
// MIMODemod::demodulatePair consumes an Alamouti pair carried on the SAME
// subcarrier of two CONSECUTIVE OFDM symbols (slot 0 and slot 1), which is
// the layout its interface documents. The transmit side is built here to
// that contract, straight through OFDMModulator, so the test exercises the
// OFDM path, the Alamouti combiner and the demapper end to end.
void test_mimo_pipeline() {
    std::printf("[mimo_pipeline]\n");
    OFDMParams p;
    p.fft_size = 64;
    p.modulation = Modulation::QPSK;
    p.sample_rate = 48000;
    p.cyclic_prefix = CyclicPrefix::CP_1_8;

    const auto alloc = computeAllocation(p);
    const size_t nd  = alloc.dataCount();
    SymbolMapper mapper(p.modulation);
    const size_t bps = mapper.bitsPerSymbol();

    // One Alamouti pair per data subcarrier: 2*nd payload symbols.
    const size_t n_syms = 2 * nd;
    const size_t n_bits = n_syms * bps;
    std::vector<uint8_t> bits((n_bits + 7) / 8, 0);
    std::mt19937 rng(0xA1A11u);
    for (auto& b : bits) b = static_cast<uint8_t>(rng() & 0xFF);

    ComplexBuf syms;
    mapper.mapBytes(bits.data(), n_bits, syms);

    // Slot 0: antenna A carries s0, antenna B carries s1.
    // Slot 1: antenna A carries -conj(s1), antenna B carries conj(s0).
    ComplexBuf a_slot0(nd), b_slot0(nd), a_slot1(nd), b_slot1(nd);
    for (size_t i = 0; i < nd; ++i) {
        const ComplexSample s0 = syms[2 * i];
        const ComplexSample s1 = syms[2 * i + 1];
        a_slot0[i] =  s0;              b_slot0[i] = s1;
        a_slot1[i] = -std::conj(s1);   b_slot1[i] = std::conj(s0);
    }

    OFDMModulator mod_a(p), mod_b(p);
    ComplexBuf xa0, xb0, xa1, xb1;
    mod_a.modulateSymbols(a_slot0.data(), a_slot0.size(), xa0);
    mod_b.modulateSymbols(b_slot0.data(), b_slot0.size(), xb0);
    mod_a.modulateSymbols(a_slot1.data(), a_slot1.size(), xa1);
    mod_b.modulateSymbols(b_slot1.data(), b_slot1.size(), xb1);

    const size_t sym_len = p.symbolLength();
    CHECK(xa0.size() == sym_len && xb0.size() == sym_len &&
          xa1.size() == sym_len && xb1.size() == sym_len,
          "MIMO: each antenna slot is one OFDM symbol long");

    // A non-trivial, frequency-flat 2x2 channel. Flat keeps the channel
    // estimate exact, but the four coefficients differ, so a detector that
    // ignores H (or transposes it) cannot pass.
    const ComplexSample h00(0.80f,  0.20f), h01(0.30f, -0.50f);
    const ComplexSample h10(-0.40f, 0.60f), h11(0.90f,  0.10f);
    std::vector<std::array<ComplexBuf, 2>> H_ant(2);
    H_ant[0][0].assign(p.fft_size, h00);
    H_ant[0][1].assign(p.fft_size, h01);
    H_ant[1][0].assign(p.fft_size, h10);
    H_ant[1][1].assign(p.fft_size, h11);

    // The channel is flat, so it can be applied in the time domain.
    std::vector<ComplexBuf> y0(2), y1(2);
    for (size_t r = 0; r < 2; ++r) {
        const ComplexSample hr0 = (r == 0) ? h00 : h10;
        const ComplexSample hr1 = (r == 0) ? h01 : h11;
        y0[r].resize(sym_len);
        y1[r].resize(sym_len);
        for (size_t i = 0; i < sym_len; ++i) {
            y0[r][i] = hr0 * xa0[i] + hr1 * xb0[i];
            y1[r][i] = hr0 * xa1[i] + hr1 * xb1[i];
        }
    }

    MIMODemod rx(p);
    ComplexBuf recovered;
    bool ok = rx.demodulatePair(y0, y1, H_ant, recovered);
    CHECK(ok && recovered.size() == n_syms,
          "MIMO demodulator produces 2x data symbols");

    // Value check 1: the recovered constellation is the transmitted one
    // scaled by ONE common complex factor (Alamouti's |H|^2 combining gain
    // times the modulator's own data-carrier scale). Fit that factor by
    // least squares and require the residual to vanish — a detector that
    // mixes the pair, drops a term, or transposes H has no single scale
    // that explains its output.
    ComplexSample num(0.f, 0.f);
    float den = 0.f;
    const size_t n_cmp = std::min(recovered.size(), syms.size());
    for (size_t i = 0; i < n_cmp; ++i) {
        num += recovered[i] * std::conj(syms[i]);
        den += std::norm(syms[i]);
    }
    const ComplexSample k = (den > 0.f) ? num / den : ComplexSample(0.f, 0.f);
    double worst = 0.0, ref_mag = 0.0;
    for (size_t i = 0; i < n_cmp; ++i) {
        worst = std::max(worst,
                         static_cast<double>(std::abs(recovered[i] - k * syms[i])));
        ref_mag = std::max(ref_mag, static_cast<double>(std::abs(k * syms[i])));
    }
    // The channel gain sum |h|^2 over the four paths sets the magnitude of
    // k up to the modulator's data scale; the PHASE must be zero, because
    // Alamouti combining is a matched filter.
    const float h_gain = std::norm(h00) + std::norm(h01) +
                         std::norm(h10) + std::norm(h11);
    char label[256];
    std::snprintf(label, sizeof(label),
                  "MIMO: recovered = k x TX for one k (|k|=%.3f, arg=%.2e rad, "
                  "|H|^2=%.3f, worst residual %.2e of %.3f)",
                  static_cast<double>(std::abs(k)),
                  static_cast<double>(std::arg(k)),
                  static_cast<double>(h_gain), worst, ref_mag);
    CHECK(ok && n_cmp == n_syms && ref_mag > 0.0 &&
          worst < 1e-4 * ref_mag && std::fabs(std::arg(k)) < 1e-4f, label);

    // Value check 2: hard-demap the recovered symbols back to bits and
    // require the payload back bit for bit, after removing that same
    // common scale so the demapper's decision regions apply.
    int bit_errors = 0;
    if (ok && recovered.size() == n_syms && std::abs(k) > 1e-6f) {
        std::vector<uint8_t> out((n_bits + 7) / 8, 0);
        size_t bi = 0;
        for (size_t s = 0; s < recovered.size(); ++s) {
            const uint16_t idx = mapper.demapHard(recovered[s] / k);
            for (size_t b = 0; b < bps && bi < n_bits; ++b, ++bi) {
                const bool v = (idx >> (bps - 1 - b)) & 1;
                if (v) out[bi >> 3] |= static_cast<uint8_t>(1u << (7 - (bi & 7)));
            }
        }
        for (size_t i = 0; i < n_bits; ++i) {
            const bool a = (bits[i >> 3] >> (7 - (i & 7))) & 1;
            const bool b = (out[i >> 3]  >> (7 - (i & 7))) & 1;
            if (a != b) ++bit_errors;
        }
    } else {
        bit_errors = -1;
    }
    std::snprintf(label, sizeof(label),
                  "MIMO: %zu payload bits survive TX->2x2 channel->Alamouti->"
                  "demap (%d errors)", n_bits, bit_errors);
    CHECK(bit_errors == 0, label);
}

// MIMOMod is the transmit half of the same pipeline. Its own doc comment
// says it "turns each pair of consecutive OFDM-mapped data symbols into an
// Alamouti pair across two virtual TX antennas", and MIMODemod consumes
// that pair from the same subcarrier of two consecutive OFDM symbols. This
// check holds the two ends to the same layout: run MIMOMod's output through
// the identical receive path used above and require the bits back.
void test_mimo_mod_layout() {
    std::printf("[mimo_mod_layout]\n");
    OFDMParams p;
    p.fft_size = 64;
    p.modulation = Modulation::QPSK;
    p.sample_rate = 48000;
    p.cyclic_prefix = CyclicPrefix::CP_1_8;

    const auto alloc = computeAllocation(p);
    const size_t nd = alloc.dataCount();
    SymbolMapper mapper(p.modulation);
    const size_t bps = mapper.bitsPerSymbol();
    const size_t n_bits = 2 * nd * bps;

    std::vector<uint8_t> bits((n_bits + 7) / 8, 0);
    std::mt19937 rng(0xB2B22u);
    for (auto& b : bits) b = static_cast<uint8_t>(rng() & 0xFF);

    MIMOMod tx(p);
    std::array<ComplexBuf, 2> ant;
    tx.modulate(bits.data(), n_bits, ant);
    const size_t sym_len = p.symbolLength();
    CHECK(ant[0].size() == ant[1].size() && ant[0].size() >= 2 * sym_len,
          "MIMOMod emits two time-aligned antenna streams of >= 2 symbols");

    // Unit channel, one RX antenna: the 2x1 Alamouti path.
    std::vector<std::array<ComplexBuf, 2>> H_ant(1);
    H_ant[0][0].assign(p.fft_size, ComplexSample(1.f, 0.f));
    H_ant[0][1].assign(p.fft_size, ComplexSample(1.f, 0.f));
    std::vector<ComplexBuf> y0(1), y1(1);
    y0[0].resize(sym_len);
    y1[0].resize(sym_len);
    for (size_t i = 0; i < sym_len; ++i) {
        y0[0][i] = ant[0][i] + ant[1][i];
        y1[0][i] = ant[0][i + sym_len] + ant[1][i + sym_len];
    }

    MIMODemod rx(p);
    ComplexBuf recovered;
    const bool ok = rx.demodulatePair(y0, y1, H_ant, recovered);

    ComplexBuf ref;
    mapper.mapBytes(bits.data(), n_bits, ref);
    int sym_errors = -1;
    if (ok) {
        sym_errors = (recovered.size() == ref.size()) ? 0 : 1;
        const size_t n = std::min(recovered.size(), ref.size());
        // alamoutiDecode2x1 divides the combined pair by |h0|^2 + |h1|^2, so
        // over h0 = h1 = 1 the recovered symbols ARE the transmitted ones
        // (the mimo_pipeline check above measures that common scale as
        // |k| = 1.000). The earlier expectation of 2x the reference was the
        // unnormalised combiner's gain and could never have matched.
        for (size_t i = 0; i < n; ++i)
            if (std::abs(recovered[i] - ref[i]) > 1e-2f) ++sym_errors;
    }
    char label[224];
    std::snprintf(label, sizeof(label),
                  "MIMOMod output decodes through MIMODemod: %d of %zu "
                  "symbols wrong", sym_errors, recovered.size());
    CHECK(ok && sym_errors == 0, label);
}

#ifdef GW_ENABLE_AUDIO
void test_hw_audio_query() {
    std::printf("[hw_audio_query]\n");
    HWAudioDevice dev;
    if (!dev.init()) {
        std::printf("  SKIP no audio context (CI/headless)\n");
        return;
    }
    // Exercise the same code path the device dialog uses on Apply, including
    // out-of-range and "default" indices. Reaching the assertion at all is
    // the no-crash half; every rate that comes back must also be a rate an
    // audio device could plausibly report, so a garbage read shows up as a
    // failure rather than as a device list the dialog would then offer.
    auto plausible = [](const std::vector<uint32_t>& rates) {
        for (uint32_t r : rates)
            if (r < 4000u || r > 768000u) return false;
        return true;
    };

    auto rates_default = dev.supportedSampleRates(-1, -1);
    {
        char msg[128];
        std::snprintf(msg, sizeof(msg),
                      "supportedSampleRates(-1,-1): %zu rates, all in "
                      "[4 kHz, 768 kHz]", rates_default.size());
        CHECK(plausible(rates_default), msg);
    }

    auto rates_out_of_range = dev.supportedSampleRates(99, 99);
    CHECK(rates_out_of_range.empty(),
          "supportedSampleRates with bad indices returns empty");

    if (!dev.playbackDevices().empty() && !dev.captureDevices().empty()) {
        auto r = dev.supportedSampleRates(0, 0);
        char msg[128];
        std::snprintf(msg, sizeof(msg),
                      "supportedSampleRates(0,0): %zu rates, all in "
                      "[4 kHz, 768 kHz]", r.size());
        CHECK(plausible(r), msg);
    } else {
        std::printf("  no real devices; skipping (0,0) probe\n");
    }

    // A selection that carries the device's identity is resolved by it in a
    // fresh enumeration; the index (a position in whichever list the user
    // chose from) must not decide. Only the negative case opens anything,
    // and it must fail before a device is opened.
    if (!dev.playbackDevices().empty()) {
        const AudioDeviceInfo& d0 = dev.playbackDevices()[0];
        HWAudioConfig by_id;
        by_id.playback_device = 99;             // a stale, meaningless index
        by_id.playback_raw_id = d0.raw_id;
        by_id.playback_name   = d0.name;
        const auto by_index = dev.supportedSampleRates(0, -1);
        if (!by_index.empty()) {
            CHECK(dev.supportedSampleRates(by_id) == by_index,
                  "a selection by identity finds its device whatever the index says");
        } else {
            std::printf("  device 0 reports no rates; skipping the identity lookup\n");
        }
        HWAudioConfig gone;
        gone.playback_device = 0;               // a real device is at this index
        gone.playback_name   = "no device has this name";
        RingBuffer ring(4096);
        CHECK(!dev.startPlaybackOnly(ring, gone),
              "a selection naming a missing device fails instead of opening "
              "the device at its index");
        dev.stop();
    } else {
        std::printf("  no real devices; skipping the identity checks\n");
    }
}
#endif

void test_multi_stream() {
    std::printf("[multi_stream]\n");
    MultiStreamCoordinator coord;
    StreamConfig cfg;
    cfg.enabled     = true;
    cfg.sample_rate = 48000;
    cfg.channels    = 1;
    cfg.bitrate_bps = 24000;
    cfg.frame_ms    = 20;
    coord.configureStream(0, cfg);
    coord.configureStream(1, cfg);
    CHECK(coord.activeCount() == 2, "Two streams enabled");

    // Push some PCM, encode into a frame, ensure packets are queued
    std::vector<float> pcm(960, 0.1f);
    coord.pushTX(0, pcm.data(), pcm.size());
    coord.pushTX(1, pcm.data(), pcm.size());
    FrameBuilder fb(2048);
    coord.encodeIntoFrame(fb);
    CHECK(fb.usedBytes() > 0, "Multi-stream produces packets");
}

// allocateForFrame() against what encodeIntoFrames() then really gets out,
// frame after frame at the default geometry's period (108.5 ms): a verdict of
// "fits" must mean no audio is dropped, and a configuration that needs more
// packets than a frame's 4-bit count holds must not be called a fit. Short
// Opus frames used to pass (5 ms: 22 packets per frame, 31 % of the audio
// dropped behind a "fits").
void test_multi_stream_allocation() {
    std::printf("[multi_stream_allocation]\n");
    struct Case { int streams; uint32_t frame_ms; size_t cap; };
    const Case cases[] = {
        {1,  5, 162},   // 22 packets per frame: over the packet limit
        {2, 10, 247},   // 22: over the packet limit
        {3, 20, 247},   // 18: over the limit, and short of bytes too
        {2, 20, 247},   // 12: fits
        {1, 10, 247},   // 11: fits
    };
    const double T = 0.1085;
    for (const Case& c : cases) {
        MultiStreamCoordinator ms;
        for (int i = 0; i < c.streams; ++i) {
            StreamConfig sc;
            sc.enabled = true; sc.frame_ms = c.frame_ms;
            sc.sample_rate = 48000; sc.channels = 1;
            ms.configureStream(static_cast<size_t>(i), sc);
        }
        FrameAllocation fa;
        const bool fit = ms.allocateForFrame(c.cap, T * 1.01, &fa);
        std::array<double, MAX_STREAMS> carry{};
        for (int f = 0; f < 100; ++f) {
            for (int i = 0; i < c.streams; ++i) {
                carry[static_cast<size_t>(i)] += T * 48000.0;
                const size_t n = static_cast<size_t>(carry[static_cast<size_t>(i)]);
                carry[static_cast<size_t>(i)] -= static_cast<double>(n);
                std::vector<float> pcm(n);
                for (size_t k = 0; k < n; ++k)
                    pcm[k] = 0.1f * std::sin(0.01f * static_cast<float>(k + static_cast<size_t>(f) * n));
                ms.pushTX(static_cast<size_t>(i), pcm.data(), n);
            }
            FrameBuilder fb(c.cap);
            ms.encodeIntoFrames(fb, nullptr, false);
        }
        uint64_t dropped = 0;
        for (int i = 0; i < c.streams; ++i) dropped += ms.droppedPackets(static_cast<size_t>(i));
        const bool over = fa.packets_per_frame > MAX_PACKETS_PER_FRAME;
        char label[200];
        std::snprintf(label, sizeof(label),
                      "%d x %u ms in %zu B: %zu packets/frame, verdict %s (packet "
                      "limit %d), %llu Opus frames dropped",
                      c.streams, c.frame_ms, c.cap, fa.packets_per_frame,
                      fit ? "fits" : "does not fit", fa.packet_limit ? 1 : 0,
                      static_cast<unsigned long long>(dropped));
        CHECK(fa.packet_limit == over && fit == fa.fits() &&
              (!over || !fit) && (!fit || dropped == 0), label);
    }
}

// Exercises the previously-untested RX half of MultiStreamCoordinator
// (onParsedFrames, Mid/Side recombine rings, Opus FEC recovery) and locks
// in the fix for the Mid/Side ring-desync family: for a stereo stream the
// Mid and Side output rings must stay sample-for-sample frame-locked
// regardless of whether the transmitted Side is present, missing, or the
// Mid frame was FEC-recovered.
void test_multi_stream_rx() {
    std::printf("[multi_stream_rx]\n");
    MultiStreamCoordinator coord;
    StreamConfig cfg;
    cfg.enabled     = true;
    cfg.sample_rate = 48000;
    cfg.channels    = 2;          // stereo → Mid/Side split
    cfg.bitrate_bps = 64000;
    cfg.frame_ms    = 20;
    coord.configureStream(0, cfg);

    const size_t frame_samples = 48000 * 20 / 1000; // 960

    // Distinct, non-trivial L/R so Side ≠ 0 and DTX doesn't suppress the
    // packet (a constant/silent frame would be dropped by Opus DTX).
    auto pushStereoFrame = [&]() {
        std::vector<float> lr(frame_samples * 2);
        for (size_t i = 0; i < frame_samples; ++i) {
            float t = static_cast<float>(i);
            lr[2 * i + 0] = 0.3f * std::sin(0.05f * t);             // L
            lr[2 * i + 1] = 0.2f * std::sin(0.09f * t + 0.5f);      // R
        }
        coord.pushTX(0, lr.data(), lr.size());
    };

    auto parse = [](const ByteVec& bytes, ParsedFrame& pf) {
        FrameParser::parse(bytes, pf);
    };

    // --- Case 1: Mid + Side both present → rings frame-locked ---
    {
        pushStereoFrame();
        FrameBuilder mfb(4096), sfb(4096);
        coord.encodeIntoFrames(mfb, &sfb, /*hier_active=*/true);
        ParsedFrame mpf, spf;
        parse(mfb.build(1, FECRate::Rate_1_2, Modulation::QPSK), mpf);
        parse(sfb.build(1, FECRate::Rate_1_2, Modulation::QPSK), spf);
        coord.onParsedFrames(mpf, &spf);
        CHECK(coord.rxAvailable(0) > 0, "RX: Mid ring received samples");
        CHECK(coord.rxAvailable(0) == coord.sideRxAvailable(0),
              "RX: Mid+Side present → rings frame-locked");
    }

    // --- Case 2: Mid present, Side absent → silence-filled, still locked ---
    {
        pushStereoFrame();
        FrameBuilder mfb(4096);
        coord.encodeIntoFrame(mfb);   // Mid only (no Side frame)
        ParsedFrame mpf;
        parse(mfb.build(2, FECRate::Rate_1_2, Modulation::QPSK), mpf);
        coord.onParsedFrames(mpf, nullptr);   // no Side at all
        CHECK(coord.rxAvailable(0) == coord.sideRxAvailable(0),
              "RX: Side-missing → rings stay frame-locked (silence fill)");
    }

    // --- Case 3: Mid loss then FEC recovery on the next frame ---
    {
        coord.onFrameLost();          // mark stream lost
        pushStereoFrame();
        FrameBuilder mfb(4096), sfb(4096);
        coord.encodeIntoFrames(mfb, &sfb, /*hier_active=*/true);
        ParsedFrame mpf, spf;
        parse(mfb.build(3, FECRate::Rate_1_2, Modulation::QPSK), mpf);
        parse(sfb.build(3, FECRate::Rate_1_2, Modulation::QPSK), spf);
        coord.onParsedFrames(mpf, &spf);
        CHECK(coord.rxAvailable(0) == coord.sideRxAvailable(0),
              "RX: FEC-recovered Mid frame → rings stay frame-locked");
    }
}

} // anonymous

int main() {
    std::printf("\n=== DSP Primitives Test (Phase 1-5) ===\n");

    test_dc_blocker();
    test_nco();
    test_iq_balance();
    test_polyphase_decimator();
    test_polyphase_interpolator();
    test_rational_resampler();
    test_cic_decimator();
    test_power_ramp();
    test_squelch();
    test_zadoff_chu();
    test_integer_cfo();
    test_integer_cfo_diagnostic();
    test_simd_dispatch();
    test_phase_tracker();
    test_search_and_decoder_kernels();
    test_sro();
    test_sync_fsm();
    test_amc();
    test_alamouti();
    test_mimo_detectors();
    test_mimo_pipeline();
    test_mimo_mod_layout();
#ifdef GW_ENABLE_AUDIO
    test_hw_audio_query();
#endif
    test_multi_stream();
    test_multi_stream_allocation();
    test_multi_stream_rx();

    std::printf("\n%d passed, %d failed\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
