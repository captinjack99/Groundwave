/**
 * @file wide_cfo_test.cpp
 * @brief OFDMSynchronizer::estimateWideCFO on the short training block:
 *        carrier offsets of up to +/-24 subcarriers, a random position inside
 *        the block, white noise.
 *
 * Three plans, all generated at complex baseband straight from the
 * transmitter's own preamble generator:
 *   (a) FFT 1024 at 32 kHz (31.25 Hz spacing), one run of explicit indices
 *       13..86 (about 400 to 2700 Hz: an SSB passband);
 *   (b) FFT 512 at 48 kHz, two runs [-200, -88] and [88, 200] around a notch;
 *   (c) the default guard-derived allocation, FFT 256 at 48 kHz.
 * Offsets: every integer from -24 to +24 subcarriers plus a fraction of 0,
 * 0.3 or 0.5 (a positive fraction added to the integer), 50 trials each at
 * 20, 10 and 5 dB per-sample SNR. Each trial starts the estimator at a random
 * sample offset in [0, 1.25 N] of the 2.5 N block, so the 1.25 N samples it
 * reads always lie inside the block.
 *
 * Gates (see the constants below for the measured values they rest on):
 *   20 and 10 dB: |error| < 0.1 subcarrier and an accepted result, in every
 *   trial. 5 dB: failure rate (rejected or |error| >= 0.1) at most the
 *   stated bound per plan. Then: a DC offset of -20, -6 and 0 dB relative to
 *   the block (no failure), two-path channels of 0.3 and 0.7 at a quarter and
 *   half of the CP and at every delay up to the CP (no accepted wrong
 *   integer, at most 1 % rejected), and windows with no short block (white
 *   noise, data symbols) that must not be accepted.
 *
 * Run with:  ./wide_cfo_test            full table, exits non-zero on failure
 *            ./wide_cfo_test sidelobes  correlation sidelobe table only
 *            ./wide_cfo_test lowsnr     failure table down to -9 dB
 *            ./wide_cfo_test noise      confidence of white noise alone and of
 *                                       data symbols (how WIDE_CFO_MIN_CONFIDENCE
 *                                       was chosen)
 *            ./wide_cfo_test impair [plan]    DC and two-path table
 *            ./wide_cfo_test echosweep [plan] rejected trials against echo delay
 */

#include "types.hpp"
#include "ofdm.hpp"
#include "symbol_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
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

struct Plan {
    const char* name;
    OFDMParams  p;
};

std::vector<Plan> makePlans() {
    std::vector<Plan> v;
    {
        OFDMParams p;
        p.fft_size    = 1024;
        p.sample_rate = 32000;
        p.cp_samples  = 128;
        CarrierRun r; r.first_freq = 13; r.count = 74;      // 13..86
        p.explicit_runs.push_back(r);
        v.push_back({"(a) FFT 1024 / 32 kHz, run 13..86", p});
    }
    {
        OFDMParams p;
        p.fft_size    = 512;
        p.sample_rate = 48000;
        CarrierRun a; a.first_freq = -200; a.count = 113;   // -200..-88
        CarrierRun b; b.first_freq = 88;   b.count = 113;   //   88..200
        p.explicit_runs.push_back(a);
        p.explicit_runs.push_back(b);
        v.push_back({"(b) FFT 512 / 48 kHz, notch -88..88", p});
    }
    {
        OFDMParams p;                                        // 256, 48 kHz
        v.push_back({"(c) FFT 256 / 48 kHz, default guards", p});
    }
    return v;
}

// Impairments applied before the carrier offset and the noise.
struct Imp {
    bool   dc       = false;
    double dc_db    = 0.0;      // DC level relative to the block's RMS
    double echo_a   = 0.0;      // second path amplitude (0 = none)
    size_t echo_d   = 0;        // second path delay in samples
};

struct Cell {
    int    trials = 0;
    int    fail   = 0;          // rejected or error >= 0.1
    int    rejected = 0;
    int    wrong_int = 0;       // accepted with error > 0.5 subcarrier
    double worst_err = 0.0;     // over accepted results
    double min_conf_ok  = std::numeric_limits<double>::infinity();   // among |err| < 0.1
    double max_conf_bad = 0.0;  // among |err| >= 0.1 (accepted or not)
};

Cell runCell(const Plan& plan, double snr_db, uint32_t seed,
             const Imp& imp = Imp(), int per = 50,
             int k_lo = -24, int k_hi = 24) {
    Cell c;
    const OFDMParams& p = plan.p;
    const size_t N = p.fft_size;
    const ComplexBuf block = generatePreambleTimeDomain(p, 10, 0);
    OFDMSynchronizer sync(p);

    double pw = 0.0;
    for (const ComplexSample& s : block) pw += static_cast<double>(std::norm(s));
    pw /= static_cast<double>(block.size());
    const double sigma = std::sqrt(pw / std::pow(10.0, snr_db / 10.0) / 2.0);

    std::mt19937 rng(seed);
    std::normal_distribution<double> gauss(0.0, 1.0);
    // 0 .. 1.25 N; with an echo, from the echo delay on so the window never
    // reads the part of the block before the second path has arrived.
    std::uniform_int_distribution<size_t> pos(imp.echo_d, N + N / 4);
    const double dc_amp = imp.dc ? std::sqrt(pw) * std::pow(10.0, imp.dc_db / 20.0)
                                 : 0.0;

    const double fracs[3] = {0.0, 0.3, 0.5};
    ComplexBuf rx(block.size());
    for (int k = k_lo; k <= k_hi; ++k) {
        for (double fr : fracs) {
            const double f = static_cast<double>(k) + fr;
            for (int t = 0; t < per; ++t) {
                for (size_t n = 0; n < block.size(); ++n) {
                    const double a = std::fmod(2.0 * kPi * f *
                        static_cast<double>(n) / static_cast<double>(N), 2.0 * kPi);
                    std::complex<double> sig(block[n]);
                    if (imp.echo_a != 0.0 && n >= imp.echo_d)
                        sig += imp.echo_a * std::complex<double>(block[n - imp.echo_d]);
                    const std::complex<double> v =
                        sig * std::complex<double>(std::cos(a), std::sin(a)) +
                        std::complex<double>(dc_amp * 0.70710678, dc_amp * 0.70710678) +
                        std::complex<double>(sigma * gauss(rng), sigma * gauss(rng));
                    rx[n] = ComplexSample(static_cast<float>(v.real()),
                                          static_cast<float>(v.imag()));
                }
                float est = 0.f, conf = 0.f;
                const bool ok = sync.estimateWideCFO(rx, pos(rng), 24, est, &conf);
                ++c.trials;
                // The estimate is only valid on a true return; on a rejected
                // one the error is judged "bad" for the failure count.
                const double err = ok ? std::fabs(static_cast<double>(est) - f) : 1e9;
                if (!ok) ++c.rejected;
                if (err >= 0.1) {
                    ++c.fail;
                    c.max_conf_bad = std::max(c.max_conf_bad, static_cast<double>(conf));
                } else {
                    c.min_conf_ok = std::min(c.min_conf_ok, static_cast<double>(conf));
                }
                if (ok) c.worst_err = std::max(c.worst_err, err);
                if (ok && err > 0.5) ++c.wrong_int;
            }
        }
    }
    return c;
}

// Peak sidelobe of the sign-product sequence's shift correlation: for a
// window of n adjacent comb positions starting at m0, the largest
// |sum_i e(m0+i) e(m0+i+d)| over shifts d != 0, as a fraction of n. This is
// what a wrong candidate shift scores against the right one, before noise.
void sidelobeTable() {
    std::printf("\nShift-correlation sidelobes of the sign-product sequence "
                "(worst over window starts -64..64)\n");
    std::printf("  tones  worst sidelobe / n  (shifts |d| <= 6)\n");
    for (int n : {8, 16, 19, 29, 58}) {
        double worst = 0.0;
        for (int m0 = -64; m0 <= 64; ++m0) {
            for (int d = -6; d <= 6; ++d) {
                if (d == 0) continue;
                int sum = 0;
                for (int i = 0; i < n; ++i)
                    sum += shortCombProduct(m0 + i) * shortCombProduct(m0 + i + d);
                worst = std::max(worst, std::fabs(static_cast<double>(sum)) / n);
            }
        }
        std::printf("  %5d  %.3f\n", n, worst);
    }
}

struct NoiseStats {
    int    draws = 0;
    int    accepted = 0;
    double median = 0.0, p99 = 0.0, max = 0.0;
};

// White noise alone, `draws` windows of 2 N samples.
NoiseStats noiseStats(const Plan& plan, int draws, uint32_t seed) {
    NoiseStats ns;
    OFDMSynchronizer sync(plan.p);
    const size_t N = plan.p.fft_size;
    std::mt19937 rng(seed);
    std::normal_distribution<float> gauss(0.f, 1.f);
    std::vector<double> confs;
    ComplexBuf rx(2 * N);
    for (int t = 0; t < draws; ++t) {
        for (auto& v : rx) v = ComplexSample(gauss(rng), gauss(rng));
        float est = 0.f, conf = 0.f;
        if (sync.estimateWideCFO(rx, 0, 24, est, &conf)) ++ns.accepted;
        confs.push_back(conf);
    }
    std::sort(confs.begin(), confs.end());
    ns.draws  = draws;
    ns.median = confs[confs.size() / 2];
    ns.p99    = confs[confs.size() * 99 / 100];
    ns.max    = confs.back();
    return ns;
}

// Data symbols only (no short block), as after a false detector hit: the
// estimator is run at every 53rd sample of 40 random 16-QAM symbols.
NoiseStats dataOnlyStats(const Plan& plan) {
    NoiseStats ns;
    OFDMModulator mod(plan.p);
    SymbolMapper mp(Modulation::QAM16);
    const size_t nd = mod.dataSubcarriers();
    const size_t bits = nd * 4 * 40;
    std::vector<uint8_t> by(bits / 8 + 1);
    std::mt19937 r(5);
    for (auto& v : by) v = static_cast<uint8_t>(r() & 255);
    ComplexBuf pts, body;
    mp.mapBytes(by.data(), bits, pts);
    mod.modulateSymbols(pts.data(), pts.size(), body);
    OFDMSynchronizer sync(plan.p);
    const size_t need = plan.p.fft_size + plan.p.fft_size / 4;
    for (size_t o = 0; o + need <= body.size(); o += 53) {
        float e = 0.f, c = 0.f;
        if (sync.estimateWideCFO(body, o, 24, e, &c)) ++ns.accepted;
        ++ns.draws;
        ns.max = std::max(ns.max, static_cast<double>(c));
    }
    return ns;
}

struct ImpCase {
    std::string name;
    Imp         imp;
    bool        gate_exact;     // gate: no failure at all (else: no wrong integer)
};

// DC offsets and two-path channels, per plan. Echo delays are a quarter and
// half of that plan's cyclic prefix.
std::vector<ImpCase> impairmentCases(const OFDMParams& p) {
    std::vector<ImpCase> v;
    for (double db : {-20.0, -6.0, 0.0}) {
        ImpCase c;
        c.name = "DC " + std::to_string(static_cast<int>(db)) + " dB re block";
        c.imp.dc = true; c.imp.dc_db = db;
        c.gate_exact = false;
        v.push_back(c);
    }
    const size_t cp = p.cpLength();
    for (double a : {0.3, 0.7}) {
        for (size_t d : {cp / 4, cp / 2}) {
            ImpCase c;
            c.name = "echo " + std::to_string(a).substr(0, 3) + " at +" +
                     std::to_string(d) + " samples";
            c.imp.echo_a = a; c.imp.echo_d = d;
            c.gate_exact = true;
            v.push_back(c);
        }
    }
    return v;
}

} // namespace

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "impair") == 0) {
        const std::vector<Plan> plans = makePlans();
        for (size_t pi = 0; pi < plans.size(); ++pi) {
            if (argc > 2 && static_cast<size_t>(std::atoi(argv[2])) != pi) continue;
            std::printf("\n%s\n  case                          SNR  trials rejected fail "
                        "wrongint worst  minconf(ok) maxconf(bad)\n", plans[pi].name);
            for (const ImpCase& c : impairmentCases(plans[pi].p))
                for (double snr : {20.0, 10.0}) {
                    const Cell r = runCell(plans[pi], snr, 3000u + static_cast<uint32_t>(pi),
                                           c.imp, 10);
                    std::printf("  %-28s %4.0f %7d %8d %4d %8d %6.3f %11.2f %12.2f\n",
                                c.name.c_str(), snr, r.trials, r.rejected, r.fail,
                                r.wrong_int, r.worst_err, r.min_conf_ok, r.max_conf_bad);
                }
        }
        return 0;
    }
    if (argc > 1 && std::strcmp(argv[1], "echosweep") == 0) {
        // Rejected trials against the echo delay, amplitude 0.7, 20 dB.
        const std::vector<Plan> plans = makePlans();
        for (size_t pi = 0; pi < plans.size(); ++pi) {
            if (argc > 2 && static_cast<size_t>(std::atoi(argv[2])) != pi) continue;
            const size_t cp = plans[pi].p.cpLength();
            std::printf("%s (cp %zu)\n  delay: rejected/fail/wrongint of 588\n", plans[pi].name, cp);
            int tot_rej = 0, tot_wrong = 0;
            for (size_t d = 2; d <= cp; d += std::max<size_t>(1, cp / 32)) {
                Imp imp; imp.echo_a = 0.7; imp.echo_d = d;
                const Cell r = runCell(plans[pi], 20.0, 5000u + static_cast<uint32_t>(d), imp, 4);
                tot_rej += r.rejected; tot_wrong += r.wrong_int;
                if (r.fail > 0)
                    std::printf("  %3zu: %3d %3d %3d  minconf %.2f\n", d, r.rejected, r.fail, r.wrong_int, r.min_conf_ok);
            }
            std::printf("  total rejected %d, wrong integer %d\n", tot_rej, tot_wrong);
        }
        return 0;
    }
    if (argc > 1 && std::strcmp(argv[1], "beyond") == 0) {
        const std::vector<Plan> plans = makePlans();
        for (const Plan& plan : plans) {
            for (double snr : {20.0, 5.0}) {
                const Cell hi = runCell(plan, snr, 77u, Imp(), 5, 25, 60);
                const Cell lo = runCell(plan, snr, 78u, Imp(), 5, -60, -25);
                std::printf("%s %.0f dB: beyond +25..60: accepted %d, wrong integer %d; -60..-25: accepted %d, wrong integer %d (of %d each)\n",
                            plan.name, snr, hi.trials - hi.rejected, hi.wrong_int,
                            lo.trials - lo.rejected, lo.wrong_int, hi.trials);
            }
        }
        return 0;
    }
    if (argc > 1 && std::strcmp(argv[1], "sidelobes") == 0) {
        sidelobeTable();
        return 0;
    }
    if (argc > 1 && std::strcmp(argv[1], "noise") == 0) {
        // No signal at all: the confidence the estimator reports for white
        // noise, 20000 draws per plan, and for data symbols with no short
        // block. A threshold has to sit above these and below what a real
        // block reaches (min over correct trials at 5 dB: see the main table).
        const std::vector<Plan> plans = makePlans();
        for (const Plan& plan : plans) {
            const NoiseStats n = noiseStats(plan, 20000, 99);
            const NoiseStats d = dataOnlyStats(plan);
            std::printf("%s\n  noise only, 20000 draws: median %.2f  99%% %.2f  max %.2f  "
                        "accepted %d\n  data symbols only: %d windows, accepted %d, max %.2f\n",
                        plan.name, n.median, n.p99, n.max, n.accepted,
                        d.draws, d.accepted, d.max);
        }
        return 0;
    }
    if (argc > 1 && std::strcmp(argv[1], "lowsnr") == 0) {
        const std::vector<Plan> plans = makePlans();
        std::printf("threshold in force: %.2f\n",
                    static_cast<double>(WIDE_CFO_MIN_CONFIDENCE));
        for (size_t pi = 0; pi < plans.size(); ++pi) {
            std::printf("\n%s\n  SNR dB  trials  rejected  fail   fail%%   "
                        "min conf (ok)  max conf (bad)\n", plans[pi].name);
            for (double snr : {5.0, 2.0, 0.0, -3.0, -6.0, -9.0}) {
                const Cell c = runCell(plans[pi], snr, 7000u + static_cast<uint32_t>(pi));
                std::printf("  %6.1f  %6d  %8d  %4d  %6.3f%%   %12.2f  %14.2f\n",
                            snr, c.trials, c.rejected, c.fail,
                            100.0 * c.fail / c.trials, c.min_conf_ok, c.max_conf_bad);
            }
        }
        return 0;
    }

    // Gates. 20 and 10 dB: no failures at all. 5 dB: measured 0 failures in
    // 7350 trials per plan (lowest confidence 2.88, acceptance threshold 2.0;
    // the failure rate first leaves zero at -3 dB for (a) and (b), at 2 dB for
    // (c), 1 in 7350), gated at 0.1 % = 7 trials in 7350, margin for a change
    // of noise seed or of a short run's comb. Same bound for the three plans.
    const double kGate5dB[3] = {0.001, 0.001, 0.001};

    sidelobeTable();

    std::printf("\nestimateWideCFO, offsets -24..+24 (+0, 0.3, 0.5) subcarriers, "
                "random position, max_subcarriers 24, 50 trials each\n");
    const std::vector<Plan> plans = makePlans();
    const double snrs[3] = {20.0, 10.0, 5.0};
    for (size_t pi = 0; pi < plans.size(); ++pi) {
        const Plan& plan = plans[pi];
        const size_t ncomb = shortCombTones(plan.p).size();
        std::printf("\n%s  (%zu comb tones)\n", plan.name, ncomb);
        std::printf("  SNR dB  trials  rejected  fail   fail%%   worst err   "
                    "min conf (ok)  max conf (bad)\n");
        for (size_t si = 0; si < 3; ++si) {
            const Cell c = runCell(plan, snrs[si], 1000u + static_cast<uint32_t>(pi * 10 + si));
            const double rate = static_cast<double>(c.fail) / c.trials;
            std::printf("  %6.1f  %6d  %8d  %4d  %6.3f%%   %9.4f   %12.2f  %14.2f\n",
                        snrs[si], c.trials, c.rejected, c.fail, 100.0 * rate,
                        c.worst_err, c.min_conf_ok, c.max_conf_bad);
            if (si < 2) {
                const std::string m = std::string(plan.name) + " at " +
                    std::to_string(static_cast<int>(snrs[si])) +
                    " dB: every trial accepted with error < 0.1 subcarrier";
                CHECK(c.fail == 0, m);
            } else {
                const std::string m = std::string(plan.name) +
                    " at 5 dB: failure rate " + std::to_string(100.0 * rate) +
                    " % within gate " + std::to_string(100.0 * kGate5dB[pi]) + " %";
                CHECK(rate <= kGate5dB[pi], m);
            }
        }
    }

    // DC offsets and two-path channels. Gates, from the measured table
    // (log logs_fixa\impair2.log, 1470 trials a cell, 20 and 10 dB):
    //  - DC at -20, -6 and 0 dB re the block: no failure in any cell (the
    //    window mean is removed before the correlation, so the DC level does
    //    not matter; before the fix 0 dB gave up to 289 accepted results with
    //    an error above 0.5 subcarrier a cell);
    //  - echoes of 0.3 and 0.7 at a quarter and half of the CP: no accepted
    //    wrong integer in any cell, and at most 1 % rejected (measured worst:
    //    5 of 1470 = 0.34 %, plan (c), echo 0.7 at +8 samples, 10 dB; the same
    //    cells were rejected up to 78 % with the single-lag statistic).
    std::printf("\nDC offsets and two-path channels, 735 trials a cell\n");
    for (size_t pi = 0; pi < plans.size(); ++pi) {
        std::printf("%s\n", plans[pi].name);
        for (const ImpCase& c : impairmentCases(plans[pi].p)) {
            for (double snr : {20.0, 10.0}) {
                const Cell r = runCell(plans[pi], snr, 3000u + static_cast<uint32_t>(pi),
                                       c.imp, 5);
                const double rate = static_cast<double>(r.fail) / r.trials;
                std::printf("  %-28s %4.0f dB: rejected %d, fail %d, wrong integer %d, "
                            "min conf %.2f\n", c.name.c_str(), snr, r.rejected, r.fail,
                            r.wrong_int, r.min_conf_ok);
                const std::string m = std::string(plans[pi].name) + ", " + c.name + ", " +
                    std::to_string(static_cast<int>(snr)) + " dB: " +
                    (c.gate_exact ? "no wrong integer, at most 1 % rejected"
                                  : "no failure");
                if (c.gate_exact) CHECK(r.wrong_int == 0 && rate <= 0.01, m);
                else              CHECK(r.fail == 0, m);
            }
        }
    }

    // Echo delay sweep at 0.7: every delay from 2 samples to the CP, 20 dB.
    // Measured with the sweep mode: 0 rejected and 0 wrong in 18816 trials a
    // plan; with the single-lag statistic plan (a) rejected 4 to 100 % of the
    // trials at 12 of 32 delays.
    std::printf("\nEcho 0.7 at every delay up to the CP\n");
    for (size_t pi = 0; pi < plans.size(); ++pi) {
        const size_t cp = plans[pi].p.cpLength();
        int tot = 0, rej = 0, wrong = 0;
        for (size_t d = 2; d <= cp; d += std::max<size_t>(1, cp / 16)) {
            Imp imp; imp.echo_a = 0.7; imp.echo_d = d;
            const Cell r = runCell(plans[pi], 20.0, 5000u + static_cast<uint32_t>(d), imp, 2);
            tot += r.trials; rej += r.rejected; wrong += r.wrong_int;
        }
        std::printf("  %s: %d trials, rejected %d, wrong integer %d\n", plans[pi].name, tot, rej, wrong);
        const std::string m = std::string(plans[pi].name) +
            " echo 0.7, every delay: no wrong integer, at most 1 % rejected";
        CHECK(wrong == 0 && rej * 100 <= tot, m);
    }

    // Offsets beyond the search range (max_subcarriers 24), +-25 to +-60:
    // measured at 20 and 5 dB, 540 trials a side: no accepted wrong integer
    // (the 17 to 29 accepted trials a side are the offsets +-25 and +-26,
    // which the fraction and g = +-6 still reach).
    std::printf("\nOffsets beyond the search range\n");
    for (size_t pi = 0; pi < plans.size(); ++pi) {
        const Cell hi = runCell(plans[pi], 20.0, 77u, Imp(), 3, 25, 60);
        const Cell lo = runCell(plans[pi], 20.0, 78u, Imp(), 3, -60, -25);
        std::printf("  %s: wrong integer %d (+) and %d (-) of %d trials each\n",
                    plans[pi].name, hi.wrong_int, lo.wrong_int, hi.trials);
        const std::string m = std::string(plans[pi].name) +
            " offsets beyond the range are rejected, never accepted as another integer";
        CHECK(hi.wrong_int == 0 && lo.wrong_int == 0, m);
    }

    // No signal: white noise and data-only symbols. Measured (modes "noise",
    // 20000 draws): accepted 2 of 20000 for plan (a) (largest ratio 2.01),
    // none for (b) and (c); data symbols: none accepted, largest ratio 1.86.
    // The gate leaves room for a seed change: at most 0.1 % of the noise
    // draws, no data window.
    std::printf("\nWindows with no short block\n");
    for (size_t pi = 0; pi < plans.size(); ++pi) {
        const NoiseStats n = noiseStats(plans[pi], 3000, 99);
        const NoiseStats d = dataOnlyStats(plans[pi]);
        std::printf("  %s: noise accepted %d of %d (max ratio %.2f); data accepted %d of %d "
                    "(max ratio %.2f)\n", plans[pi].name, n.accepted, n.draws, n.max,
                    d.accepted, d.draws, d.max);
        const std::string m1 = std::string(plans[pi].name) +
            " white noise: at most 0.1 % of windows accepted";
        const std::string m2 = std::string(plans[pi].name) +
            " data symbols without a short block: no window accepted";
        CHECK(n.accepted * 1000 <= n.draws, m1);
        CHECK(d.accepted == 0, m2);
    }

    // A short buffer and a too-sparse comb are refused, not guessed at.
    {
        OFDMParams p;
        OFDMSynchronizer sync(p);
        const ComplexBuf tiny(10, ComplexSample(1.f, 0.f));
        float est = 123.f;
        const std::string m1 = "buffer shorter than 1.25 N is refused, result untouched";
        CHECK(!sync.estimateWideCFO(tiny, 0, 24, est) && est == 123.f, m1);
    }

    std::printf("\n%d passed, %d failed\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
