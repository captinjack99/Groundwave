/**
 * @file sfo_test.cpp
 * @brief Sample-rate-offset (SFO) loop validation.
 *
 *   1. SFOResampler unit checks: pass-through at step=1, and output-count
 *      behaviour at step=2 / step=0.5.
 *   2. Closed-loop test: inject a KNOWN ppm clock offset into a long OFDM
 *      stream, run the RX symbol extraction with the SRO loop driving the
 *      resampler, and assert the loop (a) converges to the injected offset
 *      and (b) holds lock (decision-directed EVM stays low) where the
 *      uncorrected path drifts off the symbol grid and the constellation
 *      collapses.
 *   3. The same loop nudged once per codeword instead of once per symbol.
 *   4. The CP-gate timing loop (OFDMSynchronizer::trackTiming) on a stream
 *      with an exactly known symbol grid: bounded corrections, no bias on an
 *      aligned window, pull-in, and the expected lag at +/-150 ppm.
 *   5. A periodic preamble inside a lock (PreambleUse::Refresh) keeps the
 *      PLL frequency and the measured clock rate; a new acquisition resets
 *      them.
 *   6. The AFC receiver as the engine runs it: SFOResampler::trackWindow
 *      together with the fine-timing loop and its deadband, across FFT sizes
 *      and codeword lengths.
 */
#include "types.hpp"
#include "ofdm.hpp"
#include "symbol_mapper.hpp"
#include "sfo_resampler.hpp"

#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <random>
#include <vector>
#include <algorithm>

using namespace gw;

namespace {
int g_fails = 0;
void check(bool ok, const char* msg) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", msg);
    if (!ok) ++g_fails;
}

struct StreamResult {
    std::vector<float> evm_db;     // decision-directed EVM per demod'd symbol
    std::vector<double> corr_traj; // resampler correction (ppm) per symbol
    std::vector<double> y_traj;    // raw clockPpm per symbol
    double final_corr_ppm = 0.0;   // resampler's correction at end
    double final_clock_ppm = 0.0;  // residual SRO estimate at end
};

// Average EVM (dB) over the last `frac` fraction of symbols.
float lateEvm(const std::vector<float>& v, float frac = 0.25f) {
    if (v.empty()) return 0.f;
    size_t start = static_cast<size_t>(v.size() * (1.f - frac));
    double s = 0; size_t n = 0;
    for (size_t i = start; i < v.size(); ++i) { s += v[i]; ++n; }
    return n ? static_cast<float>(s / n) : 0.f;
}

StreamResult runStream(Modulation mod, uint16_t fft, uint32_t sr,
                       int n_syms, double inject_ppm,
                       bool correct, float kp, float ki,
                       int nudge_every = 1) {
    OFDMParams ofdm;
    ofdm.fft_size = fft;
    ofdm.modulation = mod;
    ofdm.sample_rate = sr;
    ofdm.cyclic_prefix = CyclicPrefix::CP_1_8;

    OFDMModulator tx(ofdm);
    OFDMDemodulator rx(ofdm);
    SROConfig sc; sc.ema_alpha = 0.30f;  // light slope smoothing; PI does the rest
    rx.enableSROTracking(sc);

    const size_t sym_len = ofdm.symbolLength();
    const size_t bpo = tx.bitsPerOFDMSymbol();
    const size_t total_bits = static_cast<size_t>(n_syms) * bpo;

    std::vector<uint8_t> bits((total_bits + 7) / 8);
    std::mt19937 rng(0xBEEF1234u);
    for (auto& b : bits) b = static_cast<uint8_t>(rng() & 0xFF);

    ComplexBuf tx_bb;
    tx.modulateBits(bits.data(), total_bits, tx_bb);
    ComplexBuf stream = tx.generatePreamble();
    stream.insert(stream.end(), tx_bb.begin(), tx_bb.end());

    // Inject the clock offset: resample the whole stream by 1/(1+ε). A
    // positive inject_ppm means the RX clock is faster → more samples → the
    // stream is stretched (step < 1 produces more outputs).
    const double eps = inject_ppm * 1e-6;
    SFOResampler inj;
    inj.setStep(1.0 / (1.0 + eps));
    ComplexBuf off;
    inj.process(stream, off);

    SFOResampler corr;
    SymbolMapper mapper(mod);
    const ComplexBuf& cpts = mapper.constellation();

    StreamResult res;
    ComplexBuf accum;
    const size_t short_total = 10 * (fft / 4);
    const size_t preamble_len = short_total + 2 * sym_len;
    bool pre_done = false;
    int n_demod = 0;

    size_t pos = 0;
    const size_t FEED = sym_len;  // ~one symbol of input per iteration
    while (pos < off.size() && n_demod < n_syms) {
        size_t take = std::min(FEED, off.size() - pos);
        if (correct) {
            corr.process(&off[pos], take, accum);
        } else {
            accum.insert(accum.end(), off.begin() + static_cast<ptrdiff_t>(pos),
                         off.begin() + static_cast<ptrdiff_t>(pos + take));
        }
        pos += take;

        if (!pre_done && accum.size() >= preamble_len) {
            ComplexBuf longs(accum.begin() + static_cast<ptrdiff_t>(short_total),
                             accum.begin() + static_cast<ptrdiff_t>(preamble_len));
            rx.processPreamble(longs);
            pre_done = true;
            accum.erase(accum.begin(),
                        accum.begin() + static_cast<ptrdiff_t>(preamble_len));
        }
        while (pre_done && accum.size() >= sym_len && n_demod < n_syms) {
            ComplexBuf one(accum.begin(), accum.begin() + static_cast<ptrdiff_t>(sym_len));
            accum.erase(accum.begin(), accum.begin() + static_cast<ptrdiff_t>(sym_len));
            ComplexBuf dsyms;
            if (!rx.demodulate(one, dsyms)) continue;
            double e = 0, p = 0;
            for (auto& y : dsyms) {
                uint16_t idx = mapper.demapHard(y);
                ComplexSample ideal = (idx < cpts.size()) ? cpts[idx]
                                                          : ComplexSample(0.f, 0.f);
                e += std::norm(y - ideal);
                p += std::norm(ideal);
            }
            res.evm_db.push_back(p > 1e-12 ? static_cast<float>(10.0 * std::log10(e / p))
                                           : 0.f);
            ++n_demod;
            if (correct && (n_demod % nudge_every) == 0)
                corr.nudge(rx.clockPpm(), kp, ki);
            res.corr_traj.push_back(corr.correctionPpm());
            res.y_traj.push_back(rx.clockPpm());
        }
    }
    res.final_corr_ppm = corr.correctionPpm();
    res.final_clock_ppm = rx.clockPpm();
    return res;
}

// Stream length for the closed-loop comparison (section 2 in main()).
//
// Recalibrated by making the test harder. OLD: 600 symbols, gates
// "corrected EVM < -15 dB" and "corrected beats uncorrected by > 8 dB". The
// receiver now tracks the window inside the cyclic prefix, so at +150 ppm
// the ~25 samples of drift that 600 symbols accumulate stay inside the
// 32-sample CP and the UNCORRECTED path is compensated too (measured -28.4 dB
// against -30.0 dB corrected): the comparison had no uncorrected failure to
// beat. The uncorrected path only collapses once the drift leaves the CP.
// NEW: 1500 symbols (about 63 samples of drift at +150 ppm, twice the CP),
// the same > 8 dB separation, and the lock gate tightened from -15 dB to
// -25 dB. MEASURED on this tree: +150 ppm corrected -29.8 dB vs uncorrected
// -8.1 dB; -120 ppm -31.7 vs -4.5 dB; per-codeword cadence -29.8 dB.
constexpr int   kLockSyms   = 1500;
constexpr float kLockEvmDb  = -25.f;

// ---------------------------------------------------------------------------
// CP-gate timing loop (OFDMSynchronizer::trackTiming) on a stream whose
// symbol grid is known exactly. The clock offset is injected as integer
// sample slips — one sample repeated (RX clock fast, ppm > 0) or dropped
// (ppm < 0) every 1e6/|ppm| samples — so the true start of every symbol in
// the received stream is known to the sample. The reader starts
// `start_err` samples early (positive) or late (negative), hands the gate
// one codeword of `spc` symbols per call, and moves on by that codeword plus
// the returned correction, as a caller of trackTiming() would.
struct GateRun {
    int    max_abs_step = 0;     // largest |return value| seen
    int    max_abs_err  = 0;     // largest |window error| after settling
    double mean_err     = 0.0;   // mean window error after settling
    int    settle_calls = -1;    // first call from which |err| <= 1 held for 5 calls
    int    calls_run    = 0;
};

GateRun runGate(double ppm, int start_err, int calls, size_t spc, int settle_skip) {
    OFDMParams p;
    p.fft_size      = 256;
    p.modulation    = Modulation::QPSK;
    p.sample_rate   = 48000;
    p.cyclic_prefix = CyclicPrefix::CP_1_8;
    OFDMModulator tx(p);
    const size_t sym = p.symbolLength();
    const size_t n_syms = static_cast<size_t>(calls + 2) * spc;
    const size_t total_bits = n_syms * tx.bitsPerOFDMSymbol();
    std::vector<uint8_t> bits((total_bits + 7) / 8);
    std::mt19937 rng(0x5EEDC0DEu);
    for (auto& b : bits) b = static_cast<uint8_t>(rng() & 0xFF);
    ComplexBuf tx_bb;
    tx.modulateBits(bits.data(), total_bits, tx_bb);

    // Received stream with slips; rx_index[i] = where tx sample i landed.
    constexpr size_t LEAD = 16;           // room to start the reader early
    ComplexBuf rx(LEAD, ComplexSample(0.f, 0.f));
    std::vector<size_t> rx_index(tx_bb.size());
    const size_t every = (ppm != 0.0)
        ? static_cast<size_t>(std::llround(1.0e6 / std::fabs(ppm))) : 0;
    for (size_t i = 0; i < tx_bb.size(); ++i) {
        const bool slip = every != 0 && i > 0 && (i % every) == 0;
        rx_index[i] = rx.size();
        if (slip && ppm < 0.0) continue;   // dropped: the next sample takes its place
        rx.push_back(tx_bb[i]);
        if (slip && ppm > 0.0) rx.push_back(tx_bb[i]);   // repeated
    }

    OFDMSynchronizer sync(p);
    GateRun g;
    long pos = static_cast<long>(LEAD) - start_err;
    double sum = 0.0;
    int n_sum = 0, ok_run = 0;
    const size_t span = spc * sym;
    for (int c = 0; c < calls; ++c) {
        const size_t s0 = static_cast<size_t>(c) * spc;
        const long truth = static_cast<long>(rx_index[s0 * sym]);
        const int e = static_cast<int>(truth - pos);
        if (std::abs(e) <= 1) {
            if (++ok_run == 5 && g.settle_calls < 0) g.settle_calls = c - 4;
        } else {
            ok_run = 0;
        }
        if (c >= settle_skip) {
            g.max_abs_err = std::max(g.max_abs_err, std::abs(e));
            sum += e;
            ++n_sum;
        }
        if (pos < 0 || static_cast<size_t>(pos) + span > rx.size()) break;
        const ComplexBuf buf(rx.begin() + pos, rx.begin() + pos + static_cast<long>(span));
        const int step = sync.trackTiming(buf);
        g.max_abs_step = std::max(g.max_abs_step, std::abs(step));
        pos += static_cast<long>(span) + step;
        ++g.calls_run;
    }
    g.mean_err = n_sum ? sum / n_sum : 0.0;
    return g;
}

// ---------------------------------------------------------------------------
// A periodic preamble inside a lock. Two preambles 400 data symbols apart in
// one stream with a +100 ppm clock offset and a 1 Hz carrier offset (inside
// the preamble derotation's dead zone, so the phase PLL is what tracks it).
// The second preamble goes through processPreamble() as `use`; the loop
// states are read just before and just after it, and the payload EVM over
// the 40 symbols that follow.
struct RefreshRun {
    float  pll_hz_before = 0.f, pll_hz_after = 0.f;
    float  ppm_before    = 0.f, ppm_after    = 0.f;
    float  ppm_end       = 0.f;              // after the 40 symbols that follow
    double evm_after_db  = 0.0;
};

RefreshRun runRefresh(PreambleUse use) {
    OFDMParams p;
    p.fft_size      = 256;
    p.modulation    = Modulation::QPSK;
    p.sample_rate   = 48000;
    p.cyclic_prefix = CyclicPrefix::CP_1_8;
    OFDMModulator tx(p);
    OFDMDemodulator rx(p);
    rx.enablePhaseTracker();
    SROConfig sc; sc.ema_alpha = 0.30f;
    rx.enableSROTracking(sc);

    const size_t sym = p.symbolLength();
    const size_t n1 = 400, n2 = 40;
    const size_t bpo = tx.bitsPerOFDMSymbol();
    std::vector<uint8_t> b1((n1 * bpo + 7) / 8), b2((n2 * bpo + 7) / 8);
    std::mt19937 rng(0xABCD1234u);
    for (auto& x : b1) x = static_cast<uint8_t>(rng() & 0xFF);
    for (auto& x : b2) x = static_cast<uint8_t>(rng() & 0xFF);
    ComplexBuf stream = tx.generatePreamble(), d1, d2;
    tx.modulateBits(b1.data(), n1 * bpo, d1);
    stream.insert(stream.end(), d1.begin(), d1.end());
    const size_t pre2_at = stream.size();
    const ComplexBuf pre2 = tx.generatePreamble();
    stream.insert(stream.end(), pre2.begin(), pre2.end());
    tx.modulateBits(b2.data(), n2 * bpo, d2);
    stream.insert(stream.end(), d2.begin(), d2.end());
    const size_t pre_len = pre2.size();
    const size_t short_total = pre_len - 2 * sym;

    for (size_t i = 0; i < stream.size(); ++i) {
        const double ph = 2.0 * M_PI * 1.0 * static_cast<double>(i) / 48000.0;
        stream[i] *= ComplexSample(static_cast<float>(std::cos(ph)),
                                   static_cast<float>(std::sin(ph)));
    }
    SFOResampler inj;
    inj.setStep(1.0 / (1.0 + 100e-6));
    ComplexBuf rxs;
    inj.process(stream, rxs);

    SymbolMapper mapper(p.modulation);
    ComplexBuf ref2;
    mapper.mapBytes(b2.data(), n2 * bpo, ref2);

    RefreshRun r;
    size_t pos = short_total;           // reader: nominal positions throughout
    rx.processPreamble(ComplexBuf(rxs.begin() + static_cast<long>(pos),
                                  rxs.begin() + static_cast<long>(pos + 2 * sym)));
    pos += 2 * sym;
    ComplexBuf d;
    for (size_t n = 0; n < n1; ++n, pos += sym)
        rx.demodulate(ComplexBuf(rxs.begin() + static_cast<long>(pos),
                                 rxs.begin() + static_cast<long>(pos + sym)), d);
    r.pll_hz_before = rx.trackedFreqHz();
    r.ppm_before    = rx.clockRatePpm();
    pos = pre2_at + short_total;
    rx.processPreamble(ComplexBuf(rxs.begin() + static_cast<long>(pos),
                                  rxs.begin() + static_cast<long>(pos + 2 * sym)),
                       use);
    r.pll_hz_after = rx.trackedFreqHz();
    r.ppm_after    = rx.clockRatePpm();
    pos += 2 * sym;
    double e = 0.0, pw = 0.0;
    size_t k = 0;
    for (size_t n = 0; n < n2 && pos + sym <= rxs.size(); ++n, pos += sym) {
        rx.demodulate(ComplexBuf(rxs.begin() + static_cast<long>(pos),
                                 rxs.begin() + static_cast<long>(pos + sym)), d);
        for (const auto& y : d) {
            if (k < ref2.size()) { e += std::norm(y - ref2[k]); pw += std::norm(ref2[k]); }
            ++k;
        }
    }
    r.ppm_end = rx.clockRatePpm();
    r.evm_after_db = 10.0 * std::log10(std::max(e, 1e-30) / std::max(pw, 1e-30));
    return r;
}

// ---------------------------------------------------------------------------
// The receiver as the engine runs it with AFC: the SFO resampler's loop
// (SFOResampler::trackWindow, updated once per codeword of `spc` symbols with
// the codeword's length) and the fine-timing loop with its deadband at a
// quarter of the CP, drained once per codeword, both on the window position
// error. MMSE channel estimation and the phase PLL on, window opened half a
// CP early at acquisition, input fed in 10 ms chunks.
struct AfcRun {
    std::vector<double> rate;    // loop's clock-offset estimate after each symbol
    float  max_win_err = 0.f;    // largest |window offset| seen, samples
    int    slips       = 0;      // fine-timing correction, net samples
    int    slip_moves  = 0;      // corrections applied (any size)
    float  late_evm_db = 0.f;    // mean over the last quarter
};

AfcRun runAfc(uint16_t fft, float bw_hz, Modulation mod, double ppm, int spc,
              int n_syms) {
    OFDMParams o;
    o.fft_size = fft; o.modulation = mod; o.sample_rate = 48000;
    o.cyclic_prefix = CyclicPrefix::CP_1_8; o.target_bw_hz = bw_hz;
    OFDMModulator tx(o);
    OFDMDemodulator rx(o);
    SROConfig sc; sc.ema_alpha = 0.30f;
    rx.enableSROTracking(sc);
    rx.enablePhaseTracker();
    rx.enableMMSE();
    FineTimingConfig ft;
    ft.deadband = 0.25f * static_cast<float>(o.cpLength());
    rx.enableFineTiming(ft);

    const size_t sym = o.symbolLength();
    const size_t bpo = tx.bitsPerOFDMSymbol();
    const size_t total_bits = static_cast<size_t>(n_syms) * bpo;
    std::vector<uint8_t> bits((total_bits + 7) / 8);
    std::mt19937 rng(0x0AFC0AFCu);
    for (auto& b : bits) b = static_cast<uint8_t>(rng() & 0xFF);
    ComplexBuf bb;
    tx.modulateBits(bits.data(), total_bits, bb);
    ComplexBuf s = tx.generatePreamble();
    s.insert(s.end(), bb.begin(), bb.end());
    s.resize(s.size() + 3 * SFOResampler::kDelay);   // two resamplers hold that much back
    SFOResampler inj;
    inj.setStep(1.0 / (1.0 + ppm * 1e-6));
    ComplexBuf off;
    inj.process(s, off);

    SFOResampler corr;
    SymbolMapper mp(mod);
    const ComplexBuf& cpts = mp.constellation();
    const size_t cp = o.cpLength();
    const size_t short_total = 10 * (o.fft_size / 4);
    const size_t pre_len = short_total + 2 * sym;
    ComplexBuf acc, hist;
    size_t pend_adv = 0, pos = 0;
    bool pre = false, first = true;
    int nd = 0;
    std::vector<float> ev;
    AfcRun r;
    while (pos < off.size() && nd < n_syms) {
        const size_t take = std::min<size_t>(480, off.size() - pos);
        corr.process(&off[pos], take, acc);
        pos += take;
        if (pend_adv) {
            const size_t d = std::min(pend_adv, acc.size());
            acc.erase(acc.begin(), acc.begin() + static_cast<ptrdiff_t>(d));
            pend_adv -= d;
        }
        if (!pre && acc.size() >= pre_len + cp) {
            if (first) {   // window half a CP early, as acquisition opens it
                acc.insert(acc.begin(), cp / 2, ComplexSample(0.f, 0.f));
                first = false;
            }
            rx.processPreamble(ComplexBuf(
                acc.begin() + static_cast<ptrdiff_t>(short_total),
                acc.begin() + static_cast<ptrdiff_t>(pre_len)));
            pre = true;
            acc.erase(acc.begin(), acc.begin() + static_cast<ptrdiff_t>(pre_len));
        }
        while (pre && acc.size() >= sym && nd < n_syms) {
            const ComplexBuf one(acc.begin(), acc.begin() + static_cast<ptrdiff_t>(sym));
            hist.insert(hist.end(), one.begin(), one.end());
            if (hist.size() > 64) hist.erase(hist.begin(), hist.end() - 64);
            acc.erase(acc.begin(), acc.begin() + static_cast<ptrdiff_t>(sym));
            ComplexBuf d;
            rx.demodulate(one, d);
            double e = 0.0, p = 0.0;
            for (const auto& y : d) {
                const uint16_t i = mp.demapHard(y);
                e += std::norm(y - cpts[i]);
                p += std::norm(cpts[i]);
            }
            ev.push_back(static_cast<float>(10.0 * std::log10(std::max(e, 1e-30) /
                                                              std::max(p, 1e-30))));
            ++nd;
            r.max_win_err = std::max(r.max_win_err, std::fabs(rx.windowOffsetSamples()));
            if (nd % spc == 0) {
                const int k = rx.takeTimingCorrection();
                if (k > 0) {
                    const size_t dd = std::min<size_t>(static_cast<size_t>(k), acc.size());
                    acc.erase(acc.begin(), acc.begin() + static_cast<ptrdiff_t>(dd));
                    pend_adv += static_cast<size_t>(k) - dd;
                } else if (k < 0) {
                    const size_t n = static_cast<size_t>(-k);
                    const size_t h = std::min(n, hist.size());
                    acc.insert(acc.begin(), hist.end() - static_cast<ptrdiff_t>(h), hist.end());
                    hist.resize(hist.size() - h);
                    if (h < n) rx.notifyWindowShift(static_cast<int>(n - h));
                }
                if (k != 0) { r.slips += k; ++r.slip_moves; }
                corr.trackWindow(rx.smoothedWindowOffsetSamples(),
                                 static_cast<double>(static_cast<size_t>(spc) * sym),
                                 static_cast<double>(sym));
            }
            r.rate.push_back(corr.rateEstimatePpm());
        }
    }
    r.late_evm_db = lateEvm(ev);
    return r;
}

} // anonymous

int main() {
    // -------------------------------------------------------------------
    // 1. Resampler unit checks
    // -------------------------------------------------------------------
    std::printf("=== 1. SFOResampler unit checks ===\n");
    {
        // Pass-through (step=1): output[k] is input[k].
        std::vector<ComplexSample> in(64);
        for (size_t i = 0; i < in.size(); ++i)
            in[i] = ComplexSample(std::sin(0.3f * i), std::cos(0.17f * i));
        SFOResampler r;
        ComplexBuf out;
        r.process(in.data(), in.size(), out);
        float maxerr = 0.f;
        for (size_t k = 0; k < out.size(); ++k)
            maxerr = std::max(maxerr, std::abs(out[k] - in[k]));
        char m[80];
        std::snprintf(m, sizeof(m), "step=1 pass-through (max err %.2e)", maxerr);
        check(maxerr == 0.f && out.size() == in.size() - SFOResampler::kDelay, m);
    }
    {
        // Between the samples too a tone at the edge of the used band comes
        // out as it went in, only later: 0.45 of the rate, 100 ppm, through
        // every place between two samples.
        double worst = 0.0;
        const double step = 1.0 + 100e-6;
        for (const double hz : {-0.45, -0.2, 0.3, 0.45}) {
            std::vector<ComplexSample> in(12000);
            for (size_t i = 0; i < in.size(); ++i)
                in[i] = ComplexSample(std::polar(1.0, 2.0 * M_PI * std::fmod(hz * static_cast<double>(i), 1.0)));
            SFOResampler r;
            r.setStep(step);
            ComplexBuf out;
            r.process(in.data(), in.size(), out);
            for (size_t k = SFOResampler::kDelay; k < out.size(); ++k) {
                const std::complex<double> want = std::polar(1.0, 2.0 * M_PI * std::fmod(hz * step * static_cast<double>(k), 1.0));
                worst = std::max(worst, std::abs(std::complex<double>(out[k]) - want));
            }
        }
        char m[120];
        std::snprintf(m, sizeof(m), "tones up to 0.45 of the rate keep level and phase (worst error %.1f dB)", 20.0 * std::log10(worst));
        check(worst < 1e-3, m);
    }
    {
        std::vector<ComplexSample> in(1000, ComplexSample(1.f, 0.f));
        SFOResampler r2; r2.setStep(2.0);
        ComplexBuf o2; r2.process(in.data(), in.size(), o2);
        SFOResampler r3; r3.setStep(0.5);
        ComplexBuf o3; r3.process(in.data(), in.size(), o3);
        char m[96];
        std::snprintf(m, sizeof(m),
                      "step=2 -> ~N/2 (%zu), step=0.5 -> ~2N (%zu)",
                      o2.size(), o3.size());
        check(o2.size() > 480 && o2.size() < 520 &&
              o3.size() > 1940 && o3.size() < 2040, m);
    }

    // -------------------------------------------------------------------
    // 2. Closed-loop: inject a known ppm offset, assert the SFO loop holds
    //    lock where the uncorrected path drifts off the symbol grid.
    //    kp/ki are nudge()'s gains; the engine's loop (trackWindow) is
    //    section 6.
    // -------------------------------------------------------------------
    std::printf("\n=== 2. SFO loop holds lock (QAM16, FFT256, %d syms) ===\n",
                kLockSyms);
    const Modulation mod = Modulation::QAM16;
    const uint16_t fft = 256;
    const uint32_t sr = 48000;
    const int n_syms = kLockSyms;
    const float KP = -6.0f, KI = -0.5f;

    for (double inj : { 150.0, -120.0 }) {
        StreamResult nc = runStream(mod, fft, sr, n_syms, inj, false, 0.f, 0.f);
        StreamResult wc = runStream(mod, fft, sr, n_syms, inj, true, KP, KI);
        float late_nc = lateEvm(nc.evm_db);
        float late_wc = lateEvm(wc.evm_db);
        std::printf("  inject %+.0f ppm: no-corr EVM=%.1f dB (resid %.0f) | "
                    "corrected EVM=%.1f dB  corr=%.0f  resid=%.1f ppm\n",
                    inj, late_nc, nc.final_clock_ppm,
                    late_wc, wc.final_corr_ppm, wc.final_clock_ppm);

        char m1[140];
        std::snprintf(m1, sizeof(m1),
                      "inject %+.0f: corrected EVM %.1f dB holds lock (< %.0f dB)",
                      inj, late_wc, static_cast<double>(kLockEvmDb));
        check(late_wc < kLockEvmDb, m1);

        char m2[140];
        std::snprintf(m2, sizeof(m2),
                      "inject %+.0f: corrected EVM beats uncorrected (%.1f vs %.1f, >8 dB)",
                      inj, late_wc, late_nc);
        check(late_wc < late_nc - 8.f, m2);

        char m3[140];
        std::snprintf(m3, sizeof(m3),
                      "inject %+.0f: loop zeroes residual slope (|%.1f| < 30 ppm)",
                      inj, wc.final_clock_ppm);
        check(std::abs(wc.final_clock_ppm) < 30.0, m3);

        char m4[140];
        std::snprintf(m4, sizeof(m4),
                      "inject %+.0f: correction %.0f ppm tracks the offset",
                      inj, wc.final_corr_ppm);
        check(wc.final_corr_ppm * inj > 0 &&
              std::abs(wc.final_corr_ppm - inj) < 0.4 * std::abs(inj) + 40.0, m4);
    }

    // -------------------------------------------------------------------
    // 3. Per-codeword cadence: production nudges once per codeword (~12
    //    symbols), not per symbol. Confirm the same gains still acquire.
    // -------------------------------------------------------------------
    std::printf("\n=== 3. Per-codeword nudge cadence (every 12 symbols) ===\n");
    {
        StreamResult wc = runStream(mod, fft, sr, 900, 150.0, true, KP, KI, 12);
        float late = lateEvm(wc.evm_db);
        std::printf("  +150 ppm, nudge/12: corrected EVM=%.1f dB  corr=%.0f  resid=%.1f ppm\n",
                    late, wc.final_corr_ppm, wc.final_clock_ppm);
        char m[140];
        std::snprintf(m, sizeof(m),
                      "per-codeword cadence still locks (EVM %.1f dB < %.0f, resid |%.1f| < 30)",
                      late, static_cast<double>(kLockEvmDb), wc.final_clock_ppm);
        check(late < kLockEvmDb && std::abs(wc.final_clock_ppm) < 30.0, m);
    }

    // -------------------------------------------------------------------
    // 4. CP-gate timing loop (OFDMSynchronizer::trackTiming): unbiased on
    //    an aligned window, pulls in from a few samples off, follows
    //    +/-150 ppm, and never asks for more than one sample per call.
    //    One call per 12-symbol codeword, FFT 256 / CP 1/8 / 48 kHz.
    // -------------------------------------------------------------------
    std::printf("\n=== 4. CP-gate timing loop (trackTiming, 12 symbols/call) ===\n");
    {
        struct Case { double ppm; int start; };
        const Case cases[] = { {0.0, 0}, {0.0, 5}, {0.0, -5},
                               {150.0, 0}, {-150.0, 0} };
        constexpr int kCalls = 250;
        for (const Case& cs : cases) {
            const GateRun g = runGate(cs.ppm, cs.start, kCalls, 12, 30);
            std::printf("  %+5.0f ppm, start %+d: %d calls, max |step| %d, settled "
                        "at call %d, after call 30: mean error %+.2f, max |error| %d\n",
                        cs.ppm, cs.start, g.calls_run, g.max_abs_step,
                        g.settle_calls, g.mean_err, g.max_abs_err);
            char m[200];
            std::snprintf(m, sizeof(m),
                          "%+.0f ppm start %+d: ran all %d calls, correction never "
                          "exceeds one sample per call (max %d)",
                          cs.ppm, cs.start, kCalls, g.max_abs_step);
            check(g.calls_run == kCalls && g.max_abs_step <= 1, m);
            std::snprintf(m, sizeof(m),
                          "%+.0f ppm start %+d: settles within 20 calls (call %d)",
                          cs.ppm, cs.start, g.settle_calls);
            check(g.settle_calls >= 0 && g.settle_calls <= 20, m);
            // Drift-free: the gate must hold the aligned position, not walk
            // half a sample to one side. With drift: a first-order loop of
            // gain 0.5 lags a ramp of r samples per call by r / 0.5, about
            // 1.04 samples at 150 ppm.
            const double lag = cs.ppm * 1e-6 * 12.0 * 288.0 / 0.5;
            std::snprintf(m, sizeof(m),
                          "%+.0f ppm start %+d: mean error %+.2f within 0.5 of the "
                          "expected lag %+.2f, max |error| %d <= 2",
                          cs.ppm, cs.start, g.mean_err, lag, g.max_abs_err);
            check(std::fabs(g.mean_err - lag) <= 0.5 && g.max_abs_err <= 2, m);
        }
    }

    // -------------------------------------------------------------------
    // 5. A periodic preamble inside a lock (PreambleUse::Refresh) keeps what
    //    the loops have learned: the PLL frequency and the measured clock
    //    rate carry straight across it, where a new acquisition restarts
    //    both from zero. The displayed clock_ppm (clockRatePpm with AFC off)
    //    used to drop to 0 at every preamble interval.
    // -------------------------------------------------------------------
    std::printf("\n=== 5. Periodic preamble inside a lock (+100 ppm, 1 Hz) ===\n");
    {
        const RefreshRun rf = runRefresh(PreambleUse::Refresh);
        const RefreshRun aq = runRefresh(PreambleUse::Acquire);
        for (const auto* r : { &rf, &aq }) {
            std::printf("  %s: PLL %.3f -> %.3f Hz, clock %.1f -> %.1f ppm "
                        "(%.1f after 40 symbols), EVM after %.1f dB\n",
                        r == &rf ? "refresh" : "acquire",
                        static_cast<double>(r->pll_hz_before),
                        static_cast<double>(r->pll_hz_after),
                        static_cast<double>(r->ppm_before),
                        static_cast<double>(r->ppm_after),
                        static_cast<double>(r->ppm_end), r->evm_after_db);
        }
        char m[220];
        std::snprintf(m, sizeof(m),
                      "refresh keeps the PLL frequency (%.3f -> %.3f Hz) and the "
                      "clock rate (%.1f -> %.1f ppm)",
                      static_cast<double>(rf.pll_hz_before),
                      static_cast<double>(rf.pll_hz_after),
                      static_cast<double>(rf.ppm_before),
                      static_cast<double>(rf.ppm_after));
        // The rate estimate is an EMA of a per-symbol difference of window
        // measurements (measured 135 ppm here before the preamble, 110 ppm
        // 40 symbols after); the bound only says it is measuring the offset.
        check(rf.pll_hz_after == rf.pll_hz_before && rf.ppm_after == rf.ppm_before &&
              std::fabs(rf.ppm_before - 100.f) < 50.f, m);
        std::snprintf(m, sizeof(m),
                      "clock rate still near +100 ppm 40 symbols after the "
                      "refresh (%.1f), payload EVM %.1f dB < -25 dB",
                      static_cast<double>(rf.ppm_end), rf.evm_after_db);
        check(std::fabs(rf.ppm_end - 100.f) < 50.f && rf.evm_after_db < -25.0, m);
        std::snprintf(m, sizeof(m),
                      "a new acquisition restarts both (PLL %.3f Hz, clock %.1f ppm)",
                      static_cast<double>(aq.pll_hz_after),
                      static_cast<double>(aq.ppm_after));
        check(aq.pll_hz_after == 0.f && aq.ppm_after == 0.f, m);
    }

    // -------------------------------------------------------------------
    // 6. The AFC receiver as the engine runs it: the resampler loop
    //    (trackWindow, gains per symbol) together with fine timing, whose
    //    deadband keeps it out of the way. With nudge() and fine timing both
    //    acting on the error, the rate took 1,500-2,700 symbols to settle at
    //    ±150 ppm and never settled with 44-symbol codewords (pinned at the
    //    600 ppm limit); nudge() alone varied from 109 to 731 symbols with
    //    the FFT size. Measured with this loop: 240-440 symbols at every
    //    FFT size and cadence below, the window within 2.4 samples of the CP
    //    centre (5.4 at FFT 1024, whose CP is 128).
    // -------------------------------------------------------------------
    std::printf("\n=== 6. AFC: resampler loop + fine timing (engine configuration) ===\n");
    {
        struct Case { uint16_t fft; float bw; Modulation mod; double ppm; int spc; };
        const Case cases[] = {
            {256,  19200.f, Modulation::QAM16,  150.0,  4},
            {256,  19200.f, Modulation::QAM16, -150.0,  4},
            {256,  19200.f, Modulation::QPSK,   150.0,  7},
            {256,  19200.f, Modulation::QAM16,  150.0, 44},
            {64,    9600.f, Modulation::QPSK,  -150.0, 20},
            {1024, 19200.f, Modulation::QPSK,   150.0,  3},
            {256,  19200.f, Modulation::QAM16,    0.0,  4},
        };
        constexpr int kSyms   = 1500;
        constexpr int kSettle = 600;    // symbols
        for (const Case& cs : cases) {
            const AfcRun r = runAfc(cs.fft, cs.bw, cs.mod, cs.ppm, cs.spc, kSyms);
            const size_t cp = static_cast<size_t>(cs.fft) / 8;
            int settle = 0;
            double overshoot = 0.0;
            for (size_t i = 0; i < r.rate.size(); ++i) {
                const double err = r.rate[i] - cs.ppm;
                if (std::fabs(err) > std::max(0.1 * std::fabs(cs.ppm), 2.0))
                    settle = static_cast<int>(i) + 1;
                if (cs.ppm != 0.0)
                    overshoot = std::max(overshoot, (cs.ppm > 0 ? err : -err));
            }
            const double final_rate = r.rate.empty() ? 0.0 : r.rate.back();
            std::printf("  FFT %4u %+5.0f ppm, %2d symbols/codeword: settled at "
                        "symbol %d, final %+.1f ppm, overshoot %.1f ppm, max |window "
                        "error| %.2f, fine-timing moves %d (%+d samples), late EVM "
                        "%.1f dB\n",
                        static_cast<unsigned>(cs.fft), cs.ppm, cs.spc, settle,
                        final_rate, overshoot, static_cast<double>(r.max_win_err),
                        r.slip_moves, r.slips, static_cast<double>(r.late_evm_db));
            char m[240];
            std::snprintf(m, sizeof(m),
                          "FFT %u %+.0f ppm /%d: within 10 %% of the offset by symbol "
                          "%d (%d), final %+.1f within 2 ppm, overshoot %.1f <= 10 %%",
                          static_cast<unsigned>(cs.fft), cs.ppm, cs.spc, kSettle,
                          settle, final_rate, overshoot);
            check(static_cast<int>(r.rate.size()) == kSyms && settle <= kSettle &&
                  std::fabs(final_rate - cs.ppm) < 2.0 &&
                  overshoot <= 0.1 * std::fabs(cs.ppm), m);
            std::snprintf(m, sizeof(m),
                          "FFT %u %+.0f ppm /%d: window within half a CP of its set "
                          "point (%.2f <= %zu), fine timing a backstop only (%d moves "
                          "<= 4), late EVM %.1f dB < -60 dB",
                          static_cast<unsigned>(cs.fft), cs.ppm, cs.spc,
                          static_cast<double>(r.max_win_err), cp / 2, r.slip_moves,
                          static_cast<double>(r.late_evm_db));
            check(r.max_win_err <= static_cast<float>(cp / 2) && r.slip_moves <= 4 &&
                  r.late_evm_db < -60.f, m);
        }
    }

    std::printf("\n%s (%d failure%s)\n",
                g_fails == 0 ? "ALL PASS" : "FAILURES",
                g_fails, g_fails == 1 ? "" : "s");
    return g_fails == 0 ? 0 : 1;
}
