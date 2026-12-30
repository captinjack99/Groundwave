/**
 * @file calibration_test.cpp
 * @brief Level calibration (include/calibration.hpp): the pilot detector's
 *        accuracy and refusals, the injection arithmetic, the spectrum check
 *        on a synthetic composite, and the calibration tone.
 *
 * Test input for the composite comes from LoopbackChannel's synthetic FM
 * composite (mono, pilot, stereo, RDS-like), fed zeros. The spectrum-check
 * thresholds (6 dB mean, 20 dB single bin, 25th percentile floor) are
 * settings, not measurements; these tests exercise them as specified.
 *
 * Run with:  ./calibration_test
 * Exits non-zero if any assertion fails.
 */
#include "calibration.hpp"
#include "power_ramp.hpp"
#include "soundcard_modem.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gw;

namespace {

constexpr double kPi = 3.14159265358979323846;
using cd = std::complex<double>;

int g_fail = 0;

void check(bool ok, const char* what, double v = 0.0) {
    if (!ok) {
        std::printf("  [FAIL] %s  (value=%.9g)\n", what, v);
        ++g_fail;
    }
}

void checkStr(const std::string& got, const std::string& want, const char* what) {
    if (got != want) {
        std::printf("  [FAIL] %s\n    got : %s\n    want: %s\n", what, got.c_str(), want.c_str());
        ++g_fail;
    }
}

std::string sfmt(const char* f, double a = 0, double b = 0, double c = 0, double d = 0) {
    char buf[1024];
    std::snprintf(buf, sizeof(buf), f, a, b, c, d);
    return buf;
}

// ---------------------------------------------------------------- signals

std::vector<float> compositeSignal(uint32_t fs, size_t n, double mono, double pilot,
                                   double stereo, double rds, uint32_t seed) {
    LoopbackChannelConfig cc;
    cc.sample_rate_hz = fs;
    cc.composite.mono_level = mono;
    cc.composite.pilot_level = pilot;
    cc.composite.stereo_level = stereo;
    cc.composite.rds_level = rds;
    cc.seed = seed;
    LoopbackChannel ch(cc);
    std::vector<float> zeros(n + 200, 0.0f), out;
    ch.process(zeros.data(), zeros.size(), out);
    check(out.size() >= n, "composite generator returns enough samples", double(out.size()));
    out.resize(n);
    return out;
}

void addSine(std::vector<float>& x, uint32_t fs, double f, double a, double phase = 0.0) {
    for (size_t i = 0; i < x.size(); ++i)
        x[i] += static_cast<float>(a * std::sin(2.0 * kPi * std::fmod(f * double(i) / fs, 1.0) + phase));
}

void addNoise(std::vector<float>& x, double sigma, uint32_t seed) {
    std::mt19937 g(seed);
    std::normal_distribution<double> nd(0.0, sigma);
    for (float& v : x) v += static_cast<float>(nd(g));
}

void feed(PilotDetector& d, const std::vector<float>& x, size_t chunk = 997) {
    for (size_t i = 0; i < x.size(); i += chunk) d.process(x.data() + i, std::min(chunk, x.size() - i));
}

void feed(SpectrumCheck& s, const std::vector<float>& x, size_t chunk = 4096) {
    for (size_t i = 0; i < x.size(); i += chunk) s.process(x.data() + i, std::min(chunk, x.size() - i));
}

/** Simple radix-2 FFT for the test's own analysis and synthesis. */
void fftForward(std::vector<cd>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    std::vector<cd> tw(n / 2);
    for (size_t k = 0; k < n / 2; ++k) tw[k] = std::polar(1.0, -2.0 * kPi * double(k) / double(n));
    for (size_t len = 2; len <= n; len <<= 1)
        for (size_t i = 0; i < n; i += len)
            for (size_t k = 0; k < len / 2; ++k) {
                const cd t = a[i + k + len / 2] * tw[k * (n / len)];
                a[i + k + len / 2] = a[i + k] - t;
                a[i + k] += t;
            }
}

/** Noise with a flat one-sided PSD of `psd` (full-scale^2 per Hz) between
 *  lo and hi Hz, n samples (n a power of two). */
std::vector<float> bandNoise(uint32_t fs, size_t n, double lo, double hi, double psd, uint32_t seed) {
    std::mt19937 g(seed);
    std::normal_distribution<double> nd(0.0, 1.0);
    const double s2 = psd * double(n) * double(fs) / 2.0;   // E|X|^2 per bin
    std::vector<cd> X(n, cd(0, 0));
    for (size_t k = 1; k < n / 2; ++k) {
        const double f = double(k) * fs / double(n);
        if (f < lo || f >= hi) continue;
        const cd v = std::sqrt(s2 / 2.0) * cd(nd(g), nd(g));
        X[k] = v;
        X[n - k] = std::conj(v);
    }
    for (cd& v : X) v = std::conj(v);
    fftForward(X);
    std::vector<float> out(n);
    for (size_t i = 0; i < n; ++i) out[i] = static_cast<float>(X[i].real() / double(n));
    return out;
}

double dB(double ratio_power) { return 10.0 * std::log10(ratio_power); }

// ---------------------------------------------------------------- pilot

void testPilotPure() {
    std::printf("[1] pilot alone: levels, frequency, rates\n");
    const uint32_t rates[] = {48000, 96000, 192000, 384000};
    const double levels[] = {0.02, 0.09, 0.2};
    const double freqs[] = {19000.0, 19002.0};
    for (uint32_t fs : rates)
        for (double lvl : levels)
            for (double f : freqs) {
                std::vector<float> x(static_cast<size_t>(fs * 1.2), 0.0f);
                addSine(x, fs, f, lvl, 0.7);
                PilotDetector d(fs, PilotDetectorConfig{});
                feed(d, x);
                const PilotReading r = d.reading();
                const double err = 20.0 * std::log10(r.amplitude_fs / lvl);
                std::printf("ACC pure rate=%u level=%.3f f=%.0f err_dB=%+.5f ferr_Hz=%+.5f snr_dB=%.1f\n",
                            fs, lvl, f, err, r.frequency_hz - f, r.snr_db);
                check(r.valid && r.present, "pure pilot present", fs);
                check(std::fabs(err) <= 0.1, "pure pilot amplitude within 0.1 dB", err);
                check(std::fabs(r.frequency_hz - f) <= 0.1, "pure pilot frequency within 0.1 Hz",
                      r.frequency_hz - f);
                check(r.problem.empty(), "present reading has no problem");
            }
    PilotDetector d(192000, PilotDetectorConfig{});
    check(std::fabs(d.measurementBandwidthHz() / 100.0 - 1.0) <= 0.01, "ENBW within 1 % of 100 Hz",
          d.measurementBandwidthHz());

    // Pilot offset inside the read range: corrected for the window's loss.
    for (double off : {10.0, 25.0, 40.0}) {
        std::vector<float> x(static_cast<size_t>(192000 * 1.2), 0.0f);
        addSine(x, 192000, 19000.0 + off, 0.09);
        addNoise(x, 1e-4, 3);
        PilotDetector dd(192000, PilotDetectorConfig{});
        feed(dd, x);
        const PilotReading r = dd.reading();
        const double err = 20.0 * std::log10(r.amplitude_fs / 0.09);
        std::printf("ACC offset off_Hz=%.0f present=%d err_dB=%+.4f ferr_Hz=%+.4f\n", off, int(r.present),
                    err, r.frequency_hz - 19000.0 - off);
        check(r.present, "offset pilot within the read range is found", off);
        check(std::fabs(err) <= 0.1, "offset pilot amplitude within 0.1 dB", err);
    }
}

void testPilotAudioAndNoise() {
    std::printf("[2] pilot with program audio and noise\n");
    // Program audio 20 dB above the pilot (RMS 0.3 against a 0.03 peak pilot) at every rate.
    for (uint32_t fs : {48000u, 96000u, 192000u, 384000u}) {
        std::vector<float> x = compositeSignal(fs, static_cast<size_t>(fs * 1.2), 0.3, 0.03, 0.0, 0.0, 5);
        addNoise(x, 1e-4, 9);
        PilotDetector d(fs, PilotDetectorConfig{});
        feed(d, x);
        const PilotReading r = d.reading();
        const double err = 20.0 * std::log10(r.amplitude_fs / 0.03);
        std::printf("ACC audio rate=%u err_dB=%+.5f ferr_Hz=%+.5f snr_dB=%.1f\n", fs, err,
                    r.frequency_hz - 19000.0, r.snr_db);
        check(r.present, "pilot found under program audio", fs);
        check(std::fabs(err) <= 0.1, "amplitude under program audio within 0.1 dB", err);
    }
    // Full composite at 192 kHz and 384 kHz, pilot SNR 30 dB in the measurement bandwidth, 10 seeds.
    for (uint32_t fs : {192000u, 384000u}) {
        PilotDetector probe(fs, PilotDetectorConfig{});
        const double B = probe.measurementBandwidthHz();
        const double A = 0.09;
        const double sigma = std::sqrt((A * A / 2.0) * fs / (2.0 * B) * 1e-3);
        double worst = 0.0, worst_snr = 0.0;
        for (uint32_t seed = 1; seed <= 10; ++seed) {
            std::vector<float> x = compositeSignal(fs, static_cast<size_t>(fs * 1.2), 0.3, A, 0.3, 0.03, seed);
            addNoise(x, sigma, 100 + seed);
            PilotDetector d(fs, PilotDetectorConfig{});
            feed(d, x, 1500);
            const PilotReading r = d.reading();
            const double err = 20.0 * std::log10(r.amplitude_fs / A);
            worst = std::max(worst, std::fabs(err));
            worst_snr = std::max(worst_snr, std::fabs(r.snr_db - 30.0));
            check(r.present, "composite pilot at 30 dB SNR present", seed);
            check(std::fabs(err) <= 0.1, "composite pilot amplitude within 0.1 dB", err);
            check(std::fabs(r.snr_db - 30.0) <= 1.0, "reported SNR within 1 dB of the set value", r.snr_db);
            check(std::fabs(r.frequency_hz - 19000.0) <= 0.5, "composite pilot frequency within 0.5 Hz",
                  r.frequency_hz);
        }
        std::printf("ACC composite rate=%u worst_err_dB=%.4f worst_snr_dev_dB=%.3f\n", fs, worst, worst_snr);
    }
}

void testPilotNotFound() {
    std::printf("[3] pilot absent, short, off frequency\n");
    const uint32_t fs = 192000;
    {
        std::vector<float> x = compositeSignal(fs, static_cast<size_t>(fs * 1.2), 0.3, 0.0, 0.3, 0.03, 7);
        addNoise(x, 1e-3, 11);
        PilotDetector d(fs, PilotDetectorConfig{});
        feed(d, x);
        const PilotReading r = d.reading();
        check(r.valid && !r.present, "no pilot: valid, not present");
        check(r.amplitude_fs == 0.0 && r.amplitude_dbfs_peak <= -200.0, "no pilot: no amplitude number");
        checkStr(r.problem,
                 sfmt("No pilot at %.6g Hz: it is %.1f dB above the noise near it (at least %.1f dB is "
                      "needed). Check that the composite input carries the stereo pilot.",
                      19000.0, r.snr_db, 20.0),
                 "no pilot sentence");
    }
    {
        std::vector<float> x = compositeSignal(fs, static_cast<size_t>(fs * 0.5), 0.3, 0.09, 0.3, 0.03, 7);
        PilotDetector d(fs, PilotDetectorConfig{});
        feed(d, x);
        PilotReading r = d.reading();
        check(!r.valid && !r.present && r.amplitude_fs == 0.0, "half a second: not valid");
        checkStr(r.problem, "The pilot measurement needs 1 s of composite; 0.5 s have been measured.",
                 "short measurement sentence");
        PilotDetector empty(fs, PilotDetectorConfig{});
        checkStr(empty.reading().problem, "The pilot measurement needs 1 s of composite; 0 s have been measured.",
                 "empty detector sentence");
        // reset() returns to that state.
        feed(d, compositeSignal(fs, static_cast<size_t>(fs * 1.2), 0.3, 0.09, 0.3, 0.03, 7));
        check(d.reading().present, "pilot found after more samples");
        d.reset();
        check(!d.reading().valid, "reset clears the measurement");
    }
    for (double f : {19150.0, 19300.0, 19600.0, 20000.0, 18000.0}) {
        std::vector<float> x(static_cast<size_t>(fs * 1.2), 0.0f);
        addSine(x, fs, f, 0.09);
        addNoise(x, 1e-4, 21);
        PilotDetector d(fs, PilotDetectorConfig{});
        feed(d, x);
        const PilotReading r = d.reading();
        std::printf("ACC offfreq f=%.0f present=%d snr_dB=%.1f amp=%.4g\n", f, int(r.present), r.snr_db,
                    r.amplitude_fs);
        check(r.valid && !r.present, "off-frequency pilot is not found", f);
        check(r.amplitude_fs == 0.0, "off-frequency pilot gives no amplitude", f);
        check(!r.problem.empty(), "off-frequency pilot has a problem sentence", f);
    }

    bool threw = false;
    try { PilotDetector d(38000, PilotDetectorConfig{}); }
    catch (const std::invalid_argument& e) {
        threw = true;
        checkStr(e.what(), "The pilot detector needs a device rate above twice the pilot frequency plus "
                           "the noise offset (rate 38000 Hz, pilot 19000 Hz).", "rate refusal");
    }
    check(threw, "low device rate throws");
    threw = false;
    PilotDetectorConfig bad;
    bad.hop_s = 0.03;
    try { PilotDetector d(192000, bad); }
    catch (const std::invalid_argument& e) {
        threw = true;
        checkStr(e.what(), "The pilot detector's window, hop, and average must be above 0 s, with the hop "
                           "at most the window and the average at least the window.", "window refusal");
    }
    check(threw, "hop above window throws");
}

// ---------------------------------------------------------------- injection

void testInjection() {
    std::printf("[4] injection arithmetic\n");
    PilotReading pr;
    pr.valid = pr.present = true;
    pr.amplitude_fs = 0.09;
    InjectionReference ref = injectionFromPilot(pr, 9.0, 0.0);
    check(ref.ok && ref.refusal.empty(), "reference from pilot ok");
    check(std::fabs(ref.fs_per_percent - 0.01) <= 1e-12, "0.09 at 9 % is 0.01 per percent", ref.fs_per_percent);
    check(ref.volts_per_percent == 0.0, "no volts without a converter voltage");
    check(ref.reference_percent == 9.0 && ref.reference_peak_fs == 0.09, "reference echoes its inputs");
    InjectionReference refv = injectionFromPilot(pr, 9.0, 2.5);
    check(std::fabs(refv.volts_per_percent - 0.025) <= 1e-12, "volts per percent", refv.volts_per_percent);

    std::string why;
    const double g = carrierGainForInjection(ref, 10.0, 0.5, 0, why);
    check(std::fabs(g - 0.2) <= 1e-12 && why.empty(), "carrier 10 % with peak 0.5 -> gain 0.2", g);
    check(std::fabs(injectionPercentOf(ref, 0.5 * g) - 10.0) <= 1e-12, "percent -> level -> percent round trip");
    check(std::fabs(injectionPercentOf(ref, 0.1) - 10.0) <= 1e-12, "injectionPercentOf");

    InjectionReference tone = injectionFromTone(0.1, 10.0, 0.0);
    check(tone.ok && std::fabs(tone.fs_per_percent - 0.01) <= 1e-12, "tone 0.1 at monitor 10 % is 0.01",
          tone.fs_per_percent);

    PilotReading none;
    none.problem = "The pilot measurement needs 1 s of composite; 0 s have been measured.";
    InjectionReference r0 = injectionFromPilot(none, 9.0, 0.0);
    check(!r0.ok, "unmeasured pilot gives no reference");
    checkStr(r0.refusal, "The pilot was not measured: " + none.problem, "unmeasured pilot sentence");
    checkStr(injectionFromPilot(pr, 0.0, 0.0).refusal,
             "The pilot injection must be between 0 and 100 % (entered 0 %).", "pilot percent 0");
    checkStr(injectionFromPilot(pr, 101.0, 0.0).refusal,
             "The pilot injection must be between 0 and 100 % (entered 101 %).", "pilot percent 101");
    check(!injectionFromPilot(pr, std::nan(""), 0.0).ok, "pilot percent NaN refused");
    check(injectionFromPilot(pr, 100.0, 0.0).ok, "pilot percent 100 accepted");
    checkStr(injectionFromTone(0.1, 0.0, 0.0).refusal,
             "The modulation monitor reading must be between 0 and 100 % (entered 0 %).", "tone percent 0");
    checkStr(injectionFromTone(0.0, 10.0, 0.0).refusal,
             "The calibration tone peak must be above 0 and at most 1 of full scale (0 given).", "tone peak 0");
    check(!injectionFromTone(1.5, 10.0, 0.0).ok, "tone peak above 1 refused");

    // Carrier refusals.
    check(carrierGainForInjection(ref, 0.0, 0.5, 0, why) == 0.0 && !why.empty(), "carrier percent 0 refused");
    checkStr(why, "Carrier 1 injection must be between 0 and 100 % (entered 0 %).", "carrier percent sentence");
    check(carrierGainForInjection(ref, 10.0, 0.0, 1, why) == 0.0, "carrier with no peak refused");
    checkStr(why, "Carrier 2 has no peak at unit gain to scale from (0).", "carrier no-peak sentence");
    InjectionReference none_ref;
    check(carrierGainForInjection(none_ref, 10.0, 0.5, 0, why) == 0.0 && !why.empty(), "no reference refused");
    PilotReading big;
    big.valid = big.present = true;
    big.amplitude_fs = 0.5;
    InjectionReference bref = injectionFromPilot(big, 10.0, 0.0);
    check(carrierGainForInjection(bref, 30.0, 0.5, 2, why) == 0.0, "over full scale refused");
    checkStr(why, "Carrier 3 at 30 % injection would peak at 1.5 of full scale (3.5 dBFS); the converter "
                  "cannot send it. Lower the injection, or lower the gain ahead of the converter's input.",
             "over full scale sentence");
    check(carrierGainForInjection(bref, 20.0, 0.5, 2, why) > 0.0, "exactly full scale accepted");
    check(injectionPercentOf(none_ref, 0.1) == 0.0, "injectionPercentOf without reference is 0");

    std::printf("[5] peak arithmetic\n");
    check(std::fabs(peakFromClipLevel(0.1, 12.0) - 0.1 * std::pow(10.0, 0.6)) <= 1e-12, "peakFromClipLevel");
    {
        std::mt19937 gen(42);
        std::normal_distribution<float> nd(0.0f, 0.1f);
        std::vector<float> x(1000000);
        for (float& v : x) v = nd(gen);
        const double pk = measuredPeak(x.data(), x.size(), 1e-4, why);
        std::printf("ACC measuredPeak 1e-4 point %.5f sigma (expect 3.8906)\n", pk / 0.1);
        check(why.empty() && std::fabs(pk / 0.1 / 3.8906 - 1.0) <= 0.02, "measuredPeak at 1e-4 within 2 %", pk);
        check(measuredPeak(x.data(), 99999, 1e-4, why) == 0.0, "too few samples refused");
        checkStr(why, "The peak measurement needs 100000 samples; 99999 were given.", "too few samples sentence");
        check(measuredPeak(x.data(), x.size(), 0.0, why) == 0.0 && !why.empty(), "probability 0 refused");
    }
}

// ---------------------------------------------------------------- spectrum

void testBandsFor() {
    std::printf("[6a] spectrumBandsFor\n");
    auto b = spectrumBandsFor({{60000.0, 74000.0}}, 0, 2000.0, 192000);
    check(b.size() == 3, "one segment gives guard, segment, guard", double(b.size()));
    if (b.size() == 3) {
        check(b[0].kind == SpectrumBandKind::Guard && b[0].low_hz == 58000.0 && b[0].high_hz == 60000.0, "low guard");
        check(b[1].kind == SpectrumBandKind::Segment && b[1].low_hz == 60000.0 && b[1].high_hz == 74000.0, "segment");
        check(b[2].kind == SpectrumBandKind::Guard && b[2].low_hz == 74000.0 && b[2].high_hz == 76000.0, "high guard");
    }
    b = spectrumBandsFor({{1000.0, 3000.0}, {95000.0, 96000.0}}, 1, 2000.0, 192000);
    check(b.size() == 5, "clipped guards", double(b.size()));
    check(b.front().low_hz == 0.0 && b.back().high_hz == 96000.0, "guards clip at 0 and half the rate");
    b = spectrumBandsFor({{13000.0, 15000.0}, {10000.0, 12000.0}}, 0, 2000.0, 192000);
    // Sorted: guard 8-10, seg 10-12, guard 12-12.5, guard 12.5-13, seg 13-15, guard 15-17.
    check(b.size() == 6 && b[2].high_hz == 12500.0 && b[3].low_hz == 12500.0,
          "guards between close segments meet in the middle", double(b.size()));
    bool threw = false;
    try { spectrumBandsFor({{90000.0, 97000.0}}, 0, 1000.0, 192000); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "segment past half the rate throws");
}

SpectrumCheckConfig scfg() { return SpectrumCheckConfig{}; }

void testSpectrum() {
    std::printf("[6] spectrum check at 192 kHz\n");
    const uint32_t fs = 192000;
    const std::vector<SpectrumBand> bands = spectrumBandsFor({{80000.0, 92000.0}}, 0, 2000.0, fs);
    const size_t n = 524288;
    std::vector<float> base = compositeSignal(fs, n, 0.3, 0.09, 0.3, 0.03, 3);
    const double sigma = 3e-4;
    addNoise(base, sigma, 77);
    const double noise_psd = 2.0 * sigma * sigma / fs;

    SpectrumCheck probe(fs, bands, scfg());
    const size_t need = probe.samplesNeeded();
    check(need == size_t(2.0 * fs), "samplesNeeded is average_s at the device rate", double(need));
    {
        std::vector<float> head(base.begin(), base.begin() + static_cast<std::ptrdiff_t>(need - 1));
        feed(probe, head);
        check(!probe.complete(), "not complete one sample short");
        check(!probe.result().complete && !probe.result().refusal.empty(), "incomplete result has a sentence");
        probe.process(base.data() + need - 1, 1);
        check(probe.complete(), "complete exactly at samplesNeeded");
        probe.process(base.data(), 1000);   // ignored
        check(probe.result().complete, "samples past the end are ignored");
    }
    SpectrumCheckResult clean = probe.result();
    std::printf("ACC spectrum clean: floor %.1f dBFS/Hz (white noise %.1f), resolution %.2f Hz, notes %zu\n",
                clean.floor_psd_dbfs_hz, dB(noise_psd), clean.resolution_hz, clean.notes.size());
    for (const auto& bp : clean.bands)
        std::printf("ACC   band %.0f-%.0f kind=%d power=%.1f dBFS excess=%.2f peak_excess=%.2f\n", bp.band.low_hz,
                    bp.band.high_hz, int(bp.band.kind), bp.power_dbfs, bp.excess_db, bp.peak_excess_db);
    check(clean.clear && clean.refusal.empty(), "empty segment with composite present is clear");
    check(clean.bands.size() == 3, "one result per band");
    const double floor_lin = std::pow(10.0, clean.floor_psd_dbfs_hz / 10.0);
    const double enbw = 2.0044 * clean.resolution_hz;

    auto run = [&](const std::vector<float>& x) {
        SpectrumCheck s(fs, bands, scfg());
        feed(s, x);
        return s.result();
    };

    // A tone at 86 kHz, 30 dB over the floor, off a bin center.
    {
        std::vector<float> x = base;
        const double ft = 86031.0;
        addSine(x, fs, ft, std::sqrt(2.0 * enbw * floor_lin * 1000.0));
        const SpectrumCheckResult r = run(x);
        std::printf("ACC tone30: %s\n", r.refusal.c_str());
        check(!r.clear && !r.refusal.empty(), "tone 30 dB over the floor refuses");
        check(r.refusal.find("Carrier 1 is not keyed: segment 80000 to 92000 Hz already holds a signal") == 0,
              "refusal names the carrier and segment");
        check(r.bands.size() == 3 && r.bands[1].occupied, "segment flagged occupied");
        if (r.bands.size() == 3) {
            check(std::fabs(r.bands[1].peak_hz - ft) <= r.resolution_hz, "strongest bin within one bin of 86.031 kHz",
                  r.bands[1].peak_hz);
            char want[64];
            std::snprintf(want, sizeof(want), "strongest at %.6g Hz", r.bands[1].peak_hz);
            check(r.refusal.find(want) != std::string::npos, "refusal states the strongest frequency");
            check(r.bands[1].peak_excess_db >= 28.0 && r.bands[1].peak_excess_db <= 33.0,
                  "tone peak excess about 30 dB", r.bands[1].peak_excess_db);
        }
    }
    // A tone 15 dB over the floor is under the single-bin threshold and does not move the mean.
    {
        std::vector<float> x = base;
        addSine(x, fs, 86031.0, std::sqrt(2.0 * enbw * floor_lin * std::pow(10.0, 1.5)));
        check(run(x).clear, "tone 15 dB over the floor is clear");
    }
    // A noise band filling the segment, +10 dB total and +4 dB total.
    for (double add_db : {10.0, 4.0}) {
        std::vector<float> x = base;
        const std::vector<float> bn = bandNoise(fs, n, 80000.0, 92000.0, noise_psd * (std::pow(10.0, add_db / 10.0) - 1.0), 5);
        for (size_t i = 0; i < n; ++i) x[i] += bn[i];
        const SpectrumCheckResult r = run(x);
        std::printf("ACC bandnoise +%.0f dB: excess %.2f clear=%d\n", add_db, r.bands.size() == 3 ? r.bands[1].excess_db : 0.0,
                    int(r.clear));
        if (add_db > 6.0) check(!r.clear, "noise band +10 dB refuses");
        else              check(r.clear, "noise band +4 dB is clear");
    }
    // A tone in the guard only: clear, with one note naming that guard.
    {
        std::vector<float> x = base;
        addSine(x, fs, 93000.0, std::sqrt(2.0 * enbw * floor_lin * 1000.0));
        const SpectrumCheckResult r = run(x);
        check(r.clear && r.refusal.empty(), "signal only in a guard leaves the check clear");
        int named = 0;
        for (const std::string& s : r.notes)
            if (s.find("The guard 92000 to 94000 Hz next to carrier 1 holds ") == 0 &&
                s.find(" dB above the floor; the carrier may hear it.") != std::string::npos) ++named;
        check(named == 1, "one note names the hot guard", named);
    }

    std::printf("[7] spectrum check refusals\n");
    {
        std::vector<float> zeros(need, 0.0f);
        const SpectrumCheckResult r = run(zeros);
        check(r.complete && !r.clear, "digital silence is not clear");
        check(r.refusal.find("The spectrum check cannot judge the composite: ") == 0, "digital silence cannot be judged");
    }
    {
        // Under 32 bins in all: a narrow band at a high rate with the length capped.
        SpectrumCheck s(384000, {{100000.0, 100100.0, SpectrumBandKind::Segment, 0}}, scfg());
        std::vector<float> x(s.samplesNeeded(), 0.0f);
        addNoise(x, 0.01, 1);
        feed(s, x);
        const SpectrumCheckResult r = s.result();
        check(!r.clear && r.refusal.find("The spectrum check cannot judge the composite: ") == 0,
              "fewer than 32 bins cannot be judged");
    }
    auto throws = [&](uint32_t rate, std::vector<SpectrumBand> b, SpectrumCheckConfig c) {
        try { SpectrumCheck s(rate, b, c); } catch (const std::invalid_argument&) { return true; }
        return false;
    };
    const SpectrumBand ok{1000.0, 2000.0, SpectrumBandKind::Segment, 0};
    check(!throws(48000, {ok}, scfg()), "a good band is accepted");
    check(throws(0, {ok}, scfg()), "rate 0 throws");
    check(throws(48000, {}, scfg()), "empty list throws");
    check(throws(48000, {{1000.0, 25000.0, SpectrumBandKind::Segment, 0}}, scfg()), "band past half the rate throws");
    check(throws(48000, {{-5.0, 2000.0, SpectrumBandKind::Segment, 0}}, scfg()), "band below 0 throws");
    check(throws(48000, {{2000.0, 2000.0, SpectrumBandKind::Segment, 0}}, scfg()), "empty band throws");
    SpectrumCheckConfig c1 = scfg(); c1.average_s = 0.0;
    SpectrumCheckConfig c2 = scfg(); c2.segment_excess_db = 0.0;
    SpectrumCheckConfig c3 = scfg(); c3.tone_excess_db = -1.0;
    SpectrumCheckConfig c4 = scfg(); c4.floor_percentile = 0.6;
    SpectrumCheckConfig c5 = scfg(); c5.floor_percentile = 0.0;
    check(throws(48000, {ok}, c1) && throws(48000, {ok}, c2) && throws(48000, {ok}, c3) &&
          throws(48000, {ok}, c4) && throws(48000, {ok}, c5), "config out of range throws");
    // reset() starts over.
    {
        SpectrumCheck s(fs, bands, scfg());
        feed(s, base);
        check(s.complete(), "complete before reset");
        s.reset();
        check(!s.complete(), "reset clears completeness");
        feed(s, base);
        check(s.result().clear, "clear again after reset");
    }
}


/** The floor comes from the guards and reference bands, never from segment
 *  bins: a signal that fills only the carrier's own segment must be refused. */
void testSpectrumFloorOutsideSegments() {
    std::printf("[7b] spectrum floor from the guards only\n");
    const uint32_t fs = 48000;
    const size_t n = 131072;
    const double sigma = 1e-3;
    const double noise_psd = 2.0 * sigma * sigma / fs;
    std::vector<float> base(n, 0.0f);
    addNoise(base, sigma, 11);
    auto withBand = [&](double lo, double hi, double add_db, uint32_t seed) {
        std::vector<float> x = base;
        const std::vector<float> bn = bandNoise(fs, n, lo, hi, noise_psd * (std::pow(10.0, add_db / 10.0) - 1.0), seed);
        for (size_t i = 0; i < n; ++i) x[i] += bn[i];
        return x;
    };
    auto run = [&](const std::vector<SpectrumBand>& bands, const std::vector<float>& x) {
        SpectrumCheck s(fs, bands, scfg());
        feed(s, x);
        return s.result();
    };
    auto segExcess = [](const SpectrumCheckResult& r) {
        for (const SpectrumBandPower& b : r.bands)
            if (b.band.kind == SpectrumBandKind::Segment) return b.excess_db;
        return 0.0;
    };
    struct Seg { const char* name; double lo, hi, guard; };
    const Seg segs[] = {{"SSB segment, guard 125 Hz", 1000.0, 3406.0, 125.0},
                        {"5 kHz segment, guard 78 Hz", 4000.0, 9000.0, 78.125}};
    for (const Seg& sg : segs) {
        const std::vector<SpectrumBand> bands = spectrumBandsFor({{sg.lo, sg.hi}}, 0, sg.guard, fs);
        const SpectrumCheckResult flat = run(bands, base);
        std::printf("ACC floor-outside %s: flat floor excess %.2f dB, clear=%d, resolution %.2f Hz\n",
                    sg.name, segExcess(flat), int(flat.clear), flat.resolution_hz);
        check(flat.clear && flat.refusal.empty(), "a flat floor is clear", segExcess(flat));
        check(segExcess(flat) < 3.0, "flat floor reads under 3 dB over the guard floor", segExcess(flat));
        const SpectrumCheckResult hot = run(bands, withBand(sg.lo, sg.hi, 10.0, 21));
        std::printf("ACC floor-outside %s: +10 dB in the segment only: excess %.2f dB, clear=%d\n",
                    sg.name, segExcess(hot), int(hot.clear));
        check(!hot.clear && hot.refusal.find("Carrier 1 is not keyed: segment ") == 0,
              "a +10 dB band filling exactly the segment is refused", segExcess(hot));
        check(segExcess(hot) > 8.0 && segExcess(hot) < 13.0, "segment reads about 10 dB over the floor", segExcess(hot));
        const SpectrumCheckResult mild = run(bands, withBand(sg.lo, sg.hi, 3.0, 22));
        check(mild.clear, "a +3 dB band in the segment stays under the 6 dB limit", segExcess(mild));
    }
    {
        // Segment and both guards filled: nothing outside is left to compare
        // with, so the plan reads as clear (the stated limitation) ...
        const std::vector<SpectrumBand> bands = spectrumBandsFor({{1000.0, 3406.0}}, 0, 125.0, fs);
        const std::vector<float> all = withBand(875.0, 3531.0, 10.0, 23);
        const SpectrumCheckResult r = run(bands, all);
        std::printf("ACC floor-outside segment and guards filled, no reference band: clear=%d excess %.2f dB\n",
                    int(r.clear), segExcess(r));
        check(r.clear, "segment and guards all occupied reads clear without a reference band", segExcess(r));
        // ... and refused once a reference band away from the segment is given.
        std::vector<SpectrumBand> with_ref = bands;
        with_ref.push_back({8000.0, 10000.0, SpectrumBandKind::Guard, 0});
        const SpectrumCheckResult r2 = run(with_ref, all);
        std::printf("ACC floor-outside same, reference band 8000 to 10000 Hz: clear=%d excess %.2f dB\n",
                    int(r2.clear), segExcess(r2));
        check(!r2.clear && r2.refusal.find("Carrier 1 is not keyed: segment ") == 0,
              "a reference band outside the filled region refuses it", segExcess(r2));
    }
    {
        // Too few floor bins: refuse, never clear.
        const std::vector<float> hot = withBand(1000.0, 3406.0, 10.0, 24);
        const SpectrumCheckResult none = run({{1000.0, 3406.0, SpectrumBandKind::Segment, 0}}, hot);
        std::printf("ACC floor-outside no guard: %s\n", none.refusal.c_str());
        check(!none.clear && none.refusal.find("The spectrum check cannot judge the composite: the guards and "
                                               "reference bands hold only 0 bins") == 0,
              "a segment with no guard cannot be judged");
        const SpectrumCheckResult thin = run(spectrumBandsFor({{1000.0, 3406.0}}, 0, 3.0, fs), hot);
        std::printf("ACC floor-outside guard 3 Hz: %s\n", thin.refusal.c_str());
        check(!thin.clear && thin.refusal.find("cannot judge the composite: the guards and reference bands hold only ") != std::string::npos &&
                  thin.refusal.find("Widen the guards, or add a reference band") != std::string::npos,
              "guards too narrow for 32 bins cannot be judged");
    }
    {
        // A guard bin that another carrier's segment holds is not a floor bin.
        std::vector<SpectrumBand> two = spectrumBandsFor({{1000.0, 3406.0}}, 0, 125.0, fs);
        two.push_back({3406.0, 3500.0, SpectrumBandKind::Segment, 1});
        const std::vector<float> hot = withBand(1000.0, 3500.0, 10.0, 25);
        const SpectrumCheckResult r = run(two, hot);
        check(!r.clear, "overlap of a guard with another segment does not feed the floor");
    }
    {
        // The same, with the overlap holding most of the floor: the quiet lower guard
        // is 43 bins (125 Hz), the upper guard is another carrier's whole segment,
        // 600 Hz and hot, 205 bins. Counting the hot bins would put the 25th percentile
        // inside them (43 of 248 bins, 17 %, are quiet), the floor would read 10 dB high,
        // the carrier's own hot segment would read 0 dB over it, and the check would
        // clear. Excluding them leaves the quiet guard as the floor.
        const std::vector<SpectrumBand> bands = {
            {1000.0, 3406.0, SpectrumBandKind::Segment, 0},
            {875.0, 1000.0, SpectrumBandKind::Guard, 0},
            {3406.0, 4006.0, SpectrumBandKind::Guard, 0},
            {3406.0, 4006.0, SpectrumBandKind::Segment, 1}};
        const std::vector<float> hot = withBand(1000.0, 4006.0, 10.0, 26);
        const SpectrumCheckResult r = run(bands, hot);
        double carrier0 = 0.0;
        for (const SpectrumBandPower& b : r.bands)
            if (b.band.kind == SpectrumBandKind::Segment && b.band.carrier == 0) carrier0 = b.excess_db;
        std::printf("ACC floor-outside overlap holds most of the floor: floor %.2f dBFS/Hz (noise %.2f), carrier 0 excess %.2f dB, clear=%d\n",
                    r.floor_psd_dbfs_hz, 10.0 * std::log10(noise_psd), carrier0, int(r.clear));
        check(!r.clear && carrier0 > 8.0 && carrier0 < 13.0,
              "a hot overlap holding most of the floor bins leaves carrier 0's own segment reading about 10 dB over the quiet guard", carrier0);
        check(std::fabs(r.floor_psd_dbfs_hz - 10.0 * std::log10(noise_psd)) < 2.0,
              "the floor reads the quiet guard's noise density within 2 dB", r.floor_psd_dbfs_hz);
        // Control: the same signal with the upper guard left to count as floor (no
        // other segment there) does read high, so the case above does tell the two apart.
        const SpectrumCheckResult c = run({bands[0], bands[1], bands[2]}, hot);
        std::printf("ACC floor-outside control, hot guard counted: floor %.2f dBFS/Hz, carrier 0 excess %.2f dB, clear=%d\n",
                    c.floor_psd_dbfs_hz, segExcess(c), int(c.clear));
        check(c.floor_psd_dbfs_hz > 10.0 * std::log10(noise_psd) + 5.0,
              "control: with the hot guard counted the floor reads high", c.floor_psd_dbfs_hz);
    }
}

// ---------------------------------------------------------------- tone

/** Peak interpolation on a zero-padded Blackman-Harris spectrum; returns Hz. */
double toneFrequency(const std::vector<cd>& x, uint32_t fs, bool realInput) {
    const size_t n = x.size();
    size_t np = 1;
    while (np < 4 * n) np <<= 1;
    std::vector<cd> a(np, cd(0, 0));
    const double a0 = 0.35875, a1 = 0.48829, a2 = 0.14128, a3 = 0.01168;
    for (size_t i = 0; i < n; ++i) {
        const double t = 2.0 * kPi * double(i) / double(n);
        a[i] = x[i] * (a0 - a1 * std::cos(t) + a2 * std::cos(2 * t) - a3 * std::cos(3 * t));
    }
    fftForward(a);
    size_t k = 0;
    double best = -1.0;
    for (size_t i = 0; i < np; ++i)
        if (std::abs(a[i]) > best) { best = std::abs(a[i]); k = i; }
    const double y0 = std::log(std::abs(a[(k + np - 1) % np])), y1 = std::log(best),
                 y2 = std::log(std::abs(a[(k + 1) % np]));
    const double d = 0.5 * (y0 - y2) / (y0 - 2.0 * y1 + y2);
    double f = (double(k) + d) * double(fs) / double(np);
    if (f > 0.5 * fs) f -= fs;
    return realInput ? std::fabs(f) : f;
}

void testTone() {
    std::printf("[8] calibration tone\n");
    struct Case { uint32_t fs; double f; double level; bool cplx; };
    const Case cases[] = {{48000, 1234.5678, -20.0, false}, {192000, 23456.789, -6.0, false},
                          {48000, 2345.6789, -20.0, true},  {192000, -34567.891, -3.0, true},
                          {192000, 92000.0, -12.0, false}};
    for (const Case& c : cases) {
        CalibrationToneConfig cfg;
        cfg.frequency_hz = c.f;
        cfg.level_dbfs_peak = c.level;
        cfg.complex_output = c.cplx;
        CalibrationTone t(c.fs, cfg);
        check(!t.active(), "tone starts inactive");
        check(std::fabs(t.peakFs() - std::pow(10.0, c.level / 20.0)) <= 1e-15, "peakFs");
        const uint32_t rl = static_cast<uint32_t>(std::llround(cfg.ramp_s * c.fs));
        const size_t n_on = c.fs + rl;      // ramp plus 1 s
        const size_t n_off = rl + 300;
        std::vector<cd> y(n_on + n_off);
        std::vector<float> re(y.size());
        std::vector<ComplexSample> cs(y.size());
        t.start();
        check(t.active(), "tone active after start");
        size_t pos = 0;
        auto gen = [&](size_t count) {
            while (count) {
                const size_t b = std::min<size_t>(count, 1013);
                if (c.cplx) t.generate(cs.data() + pos, b); else t.generate(re.data() + pos, b);
                pos += b; count -= b;
            }
        };
        gen(n_on);
        t.stop();
        check(t.active(), "tone still ramping right after stop");
        gen(n_off);
        check(!t.active(), "tone inactive after the ramp");
        for (size_t i = 0; i < y.size(); ++i) y[i] = c.cplx ? cd(cs[i].real(), cs[i].imag()) : cd(re[i], 0.0);

        const double amp = std::pow(10.0, c.level / 20.0);
        // Reference, built from PowerRamp: the same envelope.
        PowerRamp pr(rl);
        pr.setKey(true);
        double max_dev = 0.0;
        for (size_t i = 0; i < y.size(); ++i) {
            if (i == n_on) pr.setKey(false);
            const double g = pr.step();
            const double ph = 2.0 * kPi * std::fmod(c.f * double(i) / c.fs + 4.0, 1.0);
            const cd want = c.cplx ? amp * g * cd(std::cos(ph), std::sin(ph)) : cd(amp * g * std::sin(ph), 0.0);
            if (i >= n_on + rl) break;
            max_dev = std::max(max_dev, std::abs(y[i] - want));
        }
        std::printf("ACC tone fs=%u f=%.4f level=%.1f cplx=%d envelope+phase dev=%.3g (amp %.4g)\n", c.fs, c.f,
                    c.level, int(c.cplx), max_dev, amp);
        check(max_dev <= 2e-7 * amp + 1e-9, "tone follows the PowerRamp envelope and an exact phase", max_dev);

        // Peak over 1 s after the ramp.
        double peak = 0.0;
        for (size_t i = rl; i < rl + c.fs; ++i) peak = std::max(peak, std::abs(y[i]));
        std::printf("ACC tone peak rel err %.3g\n", peak / amp - 1.0);
        check(std::fabs(peak / amp - 1.0) <= 1e-6, "tone peak within 1e-6 of the level", peak / amp - 1.0);

        // Frequency from the 1 s after the ramp.
        std::vector<cd> seg(y.begin() + static_cast<std::ptrdiff_t>(rl),
                            y.begin() + static_cast<std::ptrdiff_t>(rl + c.fs));
        const double fm = toneFrequency(seg, c.fs, !c.cplx);
        std::printf("ACC tone freq err %.5f Hz\n", fm - c.f);
        check(std::fabs(fm - c.f) <= 0.01, "tone frequency within 0.01 Hz", fm - c.f);

        // Exact zeros once the ramp is done.
        bool zeros = true;
        for (size_t i = n_on + rl; i < y.size(); ++i) if (y[i] != cd(0.0, 0.0)) zeros = false;
        check(zeros, "exact zeros after stop and the ramp");
        check(std::abs(y[n_on + rl - 1]) <= 1e-9, "ramp ends at zero");
    }

    // Restart after a stop keys again.
    {
        CalibrationToneConfig cfg; cfg.frequency_hz = 1000.0;
        CalibrationTone t(48000, cfg);
        std::vector<float> o(1000);
        t.start(); t.generate(o.data(), 1000); t.stop(); t.generate(o.data(), 1000);
        t.start(); t.generate(o.data(), 1000);
        float m = 0.f; for (float v : o) m = std::max(m, std::fabs(v));
        check(m > 0.05f, "tone sounds again after a restart", m);
    }

    // Refusals.
    auto what = [&](uint32_t rate, double f, double lvl, bool cplx) -> std::string {
        CalibrationToneConfig cfg; cfg.frequency_hz = f; cfg.level_dbfs_peak = lvl; cfg.complex_output = cplx;
        try { CalibrationTone t(rate, cfg); } catch (const std::invalid_argument& e) { return e.what(); }
        return "";
    };
    checkStr(what(48000, 25000.0, -20.0, false),
             "The calibration tone must lie between 0 Hz and half the device rate (25000 Hz asked, device 48000 Hz).",
             "real tone above half the rate");
    checkStr(what(48000, 0.0, -20.0, false),
             "The calibration tone must lie between 0 Hz and half the device rate (0 Hz asked, device 48000 Hz).",
             "real tone at 0 Hz");
    checkStr(what(48000, -25000.0, -20.0, true),
             "The calibration tone must lie between minus and plus half the device rate (-25000 Hz asked, device 48000 Hz).",
             "complex tone below minus half the rate");
    checkStr(what(48000, 1000.0, 3.0, false),
             "The calibration tone level must be at most 0 dBFS peak (3 asked).", "level above 0 dBFS");
    check(what(48000, 0.0, -20.0, true).empty(), "complex tone at 0 Hz is accepted");
    check(what(48000, 1000.0, 0.0, false).empty(), "level of exactly 0 dBFS is accepted");
    {
        CalibrationToneConfig cfg; cfg.frequency_hz = 1000.0;
        CalibrationTone t(48000, cfg);
        ComplexSample cbuf[4];
        bool threw = false;
        try { t.generate(cbuf, 4); } catch (const std::logic_error&) { threw = true; }
        check(threw, "complex samples from a real tone throw");
    }
}

} // namespace

int main() {
    testPilotPure();
    testPilotAudioAndNoise();
    testPilotNotFound();
    testInjection();
    testBandsFor();
    testSpectrum();
    testSpectrumFloorOutsideSegments();
    testTone();
    if (g_fail) {
        std::printf("calibration_test: %d check(s) FAILED\n", g_fail);
        return 1;
    }
    std::printf("calibration_test: all checks passed\n");
    return 0;
}
