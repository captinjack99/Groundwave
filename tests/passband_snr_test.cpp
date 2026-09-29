/**
 * @file passband_snr_test.cpp
 * @brief Coded performance on the real-IF path at defined Es/N0 points.
 *
 * Reference-calibrated gates: over the real-IF link
 * (TX filter + upconvert -> real AWGN -> AGC + downconvert + RX filter), with
 * the FFT window held a nonzero number of samples EARLY of the
 * synchronizer's peak,
 *
 *   QPSK 1/2   delivers >= 98 % of at least 200 codewords at Es/N0 = 4.5 dB
 *   64-QAM 2/3 delivers >= 98 % of at least 200 codewords at Es/N0 = 16 dB
 *
 * with fixed seeds. "Delivers" means every payload byte of the codeword
 * comes back exact (decodePayload, byte compare) — the decoder's own
 * convergence flag is not consulted.
 *
 * ---------------------------------------------------------------------------
 * Es/N0 definition and the per-sample conversion
 * ---------------------------------------------------------------------------
 * Es is the mean energy of one DATA-subcarrier constellation symbol at the
 * demodulator input, cyclic prefix excluded; N0 is the noise density in the
 * occupied band at the same point. The channel adds real white noise of
 * variance sigma^2 per sample to a real passband of mean power P sampled at
 * fs. Everything downstream (mixer, filters, AGC) scales signal and noise
 * alike, so the ratio can be worked out at the passband:
 *
 *   one-sided noise density          N0 = sigma^2 / (fs/2)
 *   carrier spacing                  df = fs_ofdm / fft_size
 *   P splits over the active carriers as  P = Pd * (Nd + g * Np)
 *     Nd data carriers at power Pd, Np pilots boosted by the power ratio g
 *     (measured from the allocation's pilot values; 3 dB by default)
 *   per-carrier energy over the useful symbol  Es = Pd / df
 *
 *   Es/N0 = (P / sigma^2) * (fs/2) / ((Nd + g*Np) * df)
 *
 * so the per-sample SNR the loopback adds is
 *
 *   P/sigma^2 [dB] = Es/N0 [dB] - 10 log10((fs/2) / ((Nd + g*Np) * df))
 *
 * i.e. the brief's 10 log10((fs/2)/B) term with B the occupied bandwidth,
 * plus the pilot term (Nd + g*Np)/(Nd + Np) because boosted pilots take a
 * larger share of P than their carrier count. The cyclic prefix adds no
 * term here: its samples carry the same mean power as the body, so P per
 * sample is the same with or without it and P/df is the energy per useful
 * symbol. P is measured on a calibration burst of completely FILLED payload
 * symbols (a codeword's last symbol is partly zero-filled and would
 * understate Es).
 *
 * At FFT 256 / 19.2 kHz / 48 kHz: Nd = 85, Np = 16, g = 2.0 (3 dB),
 * df = 187.5 Hz, so (Nd + g*Np)*df = 21.9 kHz against fs/2 = 24 kHz and the
 * offset is -0.39 dB: Es/N0 = 4.5 dB is a per-sample SNR of 4.11 dB, 16 dB
 * is 15.61 dB. The test prints every term.
 *
 * Measured on this tree (MSVC Release): Es/N0 at the FFT output 4.49 dB and
 * 16.11 dB for the two targets; QPSK 1/2 200/200 and 64-QAM 2/3 200/200
 * codewords delivered.
 *
 * The conversion is not taken on trust. A measurement pass runs the SAME
 * calibration burst and the SAME noise separately through a receiver whose
 * AGC is pinned at 0 dB (a linear chain), takes the FFT at the payload
 * windows, and forms Es/N0 directly from the data bins: sum |S|^2 over sum
 * |W|^2. That measured value must agree with the target within 0.3 dB.
 *
 * Run with:  ./passband_snr_test
 * Exits non-zero if any assertion fails.
 */

#include "rf_harness.hpp"
#include "fft_engine.hpp"
#include "snr_calculator.hpp"   // modulationName / fecRateName

#include <cstdio>

using namespace gw;
using namespace gw_test;

namespace {

int g_passed = 0;
int g_failed = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) { ++g_passed; std::printf("  [PASS] %s\n", msg); }            \
        else      { ++g_failed; std::printf("  [FAIL] %s\n", msg); }            \
    } while (0)

constexpr size_t kBursts           = 10;
constexpr size_t kCodewordsPerBurst = 20;   // 200 codewords per case
constexpr double kDeliverFraction  = 0.98;
constexpr double kConversionTolDb  = 0.3;

struct Link {
    OFDMParams  ofdm;
    ModemConfig mc;
    size_t      early = 0;   // FFT window this many samples ahead of the peak
};

Link referenceLink(Modulation m) {
    Link l;
    l.ofdm.fft_size      = 256;
    l.ofdm.sample_rate   = 48000;
    l.ofdm.cyclic_prefix = CyclicPrefix::CP_1_8;
    l.ofdm.target_bw_hz  = 19200.f;
    l.ofdm.modulation    = m;
    l.mc.sample_rate = 48000;
    l.mc.center_freq = 12000.f;
    l.mc.signal_bw   = 19200.f;
    // A quarter of the CP early: nonzero, as the brief requires, and the
    // side of the peak the fine-timing loop moves the window to.
    l.early = l.ofdm.cpLength() / 4;
    return l;
}

// Per-sample SNR (dB) that corresponds to `esno_db` on this link, and the
// terms it is built from.
struct Conversion {
    size_t nd = 0, np = 0;
    double g = 1.0, df = 0.0, offset_db = 0.0;
};

Conversion conversionFor(const Link& l) {
    Conversion c;
    const SubcarrierAllocation a = computeAllocation(l.ofdm);
    c.nd = a.dataCount();
    c.np = a.pilotCount();
    c.g  = pilotPowerRatio(l.ofdm);
    c.df = l.ofdm.subcarrierSpacing();
    const double b_eff = (static_cast<double>(c.nd) +
                          c.g * static_cast<double>(c.np)) * c.df;
    const double half_fs = 0.5 * static_cast<double>(l.mc.sample_rate);
    // P/sigma^2 = Es/N0 * b_eff / (fs/2)
    c.offset_db = 10.0 * std::log10(b_eff / half_fs);
    return c;
}

// Passband power of a burst whose payload symbols are all completely filled.
struct Calibration {
    std::vector<float> passband;
    size_t pre_len = 0, data_len = 0;
    double p_ref = 0.0;
};

Calibration calibrate(const Link& l) {
    Calibration cal;
    OFDMModulator mod(l.ofdm);
    SymbolMapper mapper(l.ofdm.modulation);
    const size_t nsym = 40;
    const size_t bits = mod.bitsPerOFDMSymbol() * nsym;
    std::vector<uint8_t> payload((bits + 7) / 8, 0);
    std::mt19937 rng(0xCA11B0u);
    for (auto& b : payload) b = static_cast<uint8_t>(rng() & 0xFF);
    ComplexBuf body;
    mod.modulateBits(payload.data(), bits, body);
    const Burst b = makeBurst(mod, body);
    cal.passband = txPassband(l.mc, l.ofdm, b.bb);
    cal.pre_len  = b.pre_len;
    cal.data_len = b.data_len;
    // Measure away from both payload edges (filter transients).
    const size_t sym = l.ofdm.symbolLength();
    cal.p_ref = meanPower(cal.passband, b.pre_len + 2 * sym,
                          b.pre_len + b.data_len - 2 * sym);
    return cal;
}

// Es/N0 measured at the FFT output of a linear (AGC-pinned) receiver from
// the signal and the noise run separately through it.
double measureEsN0(const Link& l, const Calibration& cal, double sigma,
                   uint32_t seed) {
    std::vector<float> noise(cal.passband.size(), 0.f);
    addRealNoise(noise, sigma, seed);
    const ComplexBuf rs = rxBaseband(l.mc, l.ofdm, cal.passband, 0, true);
    const ComplexBuf rn = rxBaseband(l.mc, l.ofdm, noise, 0, true);
    size_t pre_start = 0;
    if (!acquire(l.ofdm, rs, pre_start)) return -999.0;

    const SubcarrierAllocation a = computeAllocation(l.ofdm);
    const size_t N = l.ofdm.fft_size, cp = l.ofdm.cpLength();
    const size_t nsym = cal.data_len / l.ofdm.symbolLength();
    FFTEngine fft(N);
    double es = 0.0, n0 = 0.0;
    for (size_t k = 1; k + 1 < nsym; ++k) {
        ComplexBuf ws = payloadSymbol(l.ofdm, rs, pre_start, cal.pre_len, k, l.early);
        ComplexBuf wn = payloadSymbol(l.ofdm, rn, pre_start, cal.pre_len, k, l.early);
        if (ws.empty() || wn.empty()) return -999.0;
        ComplexBuf bs(ws.begin() + static_cast<ptrdiff_t>(cp), ws.end());
        ComplexBuf bn(wn.begin() + static_cast<ptrdiff_t>(cp), wn.end());
        ComplexBuf fs_out, fn_out;
        fft.forward(bs, fs_out);
        fft.forward(bn, fn_out);
        for (size_t bin : a.data_indices) {
            es += static_cast<double>(std::norm(fs_out[bin]));
            n0 += static_cast<double>(std::norm(fn_out[bin]));
        }
    }
    if (n0 <= 0.0 || es <= 0.0) return -999.0;
    return 10.0 * std::log10(es / n0);
}

struct CaseResult {
    size_t sent = 0, delivered = 0, bursts_acquired = 0;
};

// kBursts independent bursts (each: preamble, AGC locked after it, fresh
// seeds), kCodewordsPerBurst codewords each.
CaseResult runCase(const Link& l, FECRate fec, double sigma, uint32_t seed0) {
    CaseResult r;
    for (size_t burst = 0; burst < kBursts; ++burst) {
        const uint32_t k = static_cast<uint32_t>(burst);
        const Delivery d = deliverCodewords(
            l.ofdm, l.mc, fec, kCodewordsPerBurst, l.early, sigma,
            seed0 + k * 7919u, seed0 ^ (0x9E3779B9u * (k + 1u)));
        r.sent      += d.sent;
        r.delivered += d.delivered;
        if (d.acquired) ++r.bursts_acquired;
    }
    return r;
}

void gate(Modulation m, FECRate fec, double esno_db, uint32_t seed) {
    const Link l = referenceLink(m);
    const Conversion conv = conversionFor(l);
    const Calibration cal = calibrate(l);
    const double snr_sample_db = esno_db + conv.offset_db;
    const double sigma = std::sqrt(cal.p_ref / std::pow(10.0, snr_sample_db / 10.0));

    std::printf("\n--- %s %s at Es/N0 = %.1f dB (FFT %u / %.0f Hz, fc %.0f Hz, "
                "window %zu samples early) ---\n",
                modulationName(m), fecRateName(fec), esno_db, l.ofdm.fft_size,
                static_cast<double>(l.ofdm.target_bw_hz),
                static_cast<double>(l.mc.center_freq), l.early);
    std::printf("    Nd=%zu Np=%zu g=%.3f (%.2f dB) df=%.2f Hz -> per-sample SNR "
                "= Es/N0 %+.2f dB = %.2f dB (P=%.4g, sigma=%.4g)\n",
                conv.nd, conv.np, conv.g, 10.0 * std::log10(conv.g), conv.df,
                conv.offset_db, snr_sample_db, cal.p_ref, sigma);

    const double measured = measureEsN0(l, cal, sigma, seed ^ 0xABCDu);
    char msg[240];
    std::snprintf(msg, sizeof(msg),
                  "%s: Es/N0 measured at the FFT output %.2f dB matches the "
                  "%.2f dB target within %.1f dB",
                  modulationName(m), measured, esno_db, kConversionTolDb);
    CHECK(std::fabs(measured - esno_db) <= kConversionTolDb, msg);

    const CaseResult r = runCase(l, fec, sigma, seed);
    const double frac = r.sent ? static_cast<double>(r.delivered) /
                                 static_cast<double>(r.sent) : 0.0;
    std::snprintf(msg, sizeof(msg),
                  "%s %s @ Es/N0 %.1f dB: %zu/%zu codewords delivered (%.1f %%, "
                  "gate >= %.0f %% of >= 200; %zu/%zu bursts acquired)",
                  modulationName(m), fecRateName(fec), esno_db, r.delivered,
                  r.sent, 100.0 * frac, 100.0 * kDeliverFraction,
                  r.bursts_acquired, kBursts);
    CHECK(r.sent >= 200 && frac >= kDeliverFraction, msg);
}

} // namespace

int main() {
    std::printf("=== Real-IF coded performance at defined Es/N0 ===\n");
    gate(Modulation::QPSK,  FECRate::Rate_1_2,  4.5, 0x45A0001u);
    gate(Modulation::QAM64, FECRate::Rate_2_3, 16.0, 0x16A0002u);
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
