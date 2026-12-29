/**
 * @file ofdm_chain_test.cpp
 * @brief Bisect the OFDM transmit/receive chain to find where bit errors
 *        come from on a clean channel.
 *
 * Stages, each tested independently:
 *
 *   A. Interleaver round-trip (bytes in == bytes out)
 *   B. Symbol mapper hard-demap round-trip (bits → symbols → hard bits)
 *   C. Symbol mapper soft-demap → hard threshold round-trip
 *   D. OFDM modulator → demodulator round-trip on clean channel
 *   E. Full chain (LDPC + interleave + OFDM) over 5 modulations x 6 rates
 *      (every Short codeword length), gated on ZERO hard-decision errors
 *      before the decoder as well as after it — the channel is noiseless
 *
 * Every stage is a GATE, not a printout: each failure (including the setup
 * sentinels, which used to be swallowed into the same OK/FAIL text) is
 * counted and main() returns non-zero. The per-stage layout is what makes
 * this suite useful as a bisection tool — the exit code is what makes it
 * useful as a regression net.
 */
#include "interleaver.hpp"
#include "symbol_mapper.hpp"
#include "ofdm.hpp"
#include "zadoff_chu.hpp"
#include "fft_engine.hpp"
#include "ldpc.hpp"
#include "snr_calculator.hpp"   // modulationName

#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>
#include <algorithm>

using namespace gw;

namespace {
inline bool getBit(const uint8_t* d, size_t i) {
    return (d[i >> 3] >> (7 - (i & 7))) & 1;
}
inline void setBit(uint8_t* d, size_t i, bool v) {
    if (v) d[i >> 3] |=  static_cast<uint8_t>(1u << (7 - (i & 7)));
    else   d[i >> 3] &= ~static_cast<uint8_t>(1u << (7 - (i & 7)));
}

int countBitDiff(const uint8_t* a, const uint8_t* b, size_t bits) {
    int errs = 0;
    for (size_t i = 0; i < bits; ++i) {
        if (getBit(a, i) != getBit(b, i)) ++errs;
    }
    return errs;
}

// =========================================================================
// Stage A: Interleaver
// =========================================================================
int testInterleaver(size_t bits) {
    std::mt19937 rng(0x100 ^ static_cast<uint32_t>(bits));
    std::vector<uint8_t> in((bits + 7) / 8, 0);
    for (auto& b : in) b = static_cast<uint8_t>(rng() & 0xFF);
    BitInterleaver inter(bits);
    std::vector<uint8_t> mid(in.size(), 0);
    inter.interleave(in.data(), mid.data());
    std::vector<uint8_t> out(in.size(), 0);
    inter.deinterleave(mid.data(), out.data());
    return countBitDiff(in.data(), out.data(), bits);
}

// =========================================================================
// Stage B: Symbol mapper hard round-trip
// =========================================================================
int testHardMapper(Modulation mod, size_t bits) {
    std::mt19937 rng(0x200 ^ static_cast<uint32_t>(mod));
    SymbolMapper m(mod);
    size_t bps = m.bitsPerSymbol();
    bits = (bits / bps) * bps;        // align to symbol
    std::vector<uint8_t> in((bits + 7) / 8, 0);
    for (auto& b : in) b = static_cast<uint8_t>(rng() & 0xFF);

    ComplexBuf syms;
    m.mapBytes(in.data(), bits, syms);

    std::vector<uint8_t> out((bits + 7) / 8, 0);
    for (size_t s = 0; s < syms.size(); ++s) {
        uint16_t idx = m.demapHard(syms[s]);
        for (size_t b = 0; b < bps; ++b) {
            bool v = (idx >> (bps - 1 - b)) & 1;
            setBit(out.data(), s * bps + b, v);
        }
    }
    return countBitDiff(in.data(), out.data(), bits);
}

// =========================================================================
// Stage C: Symbol mapper soft round-trip (LLR → hard threshold)
// =========================================================================
int testSoftMapper(Modulation mod, size_t bits) {
    std::mt19937 rng(0x300 ^ static_cast<uint32_t>(mod));
    SymbolMapper m(mod);
    size_t bps = m.bitsPerSymbol();
    bits = (bits / bps) * bps;
    std::vector<uint8_t> in((bits + 7) / 8, 0);
    for (auto& b : in) b = static_cast<uint8_t>(rng() & 0xFF);
    ComplexBuf syms;
    m.mapBytes(in.data(), bits, syms);

    std::vector<float> llrs;
    m.demapSoft(syms, /*noise_var=*/0.01f, llrs);
    // Convention: positive LLR ⇒ bit 0
    std::vector<uint8_t> out((bits + 7) / 8, 0);
    for (size_t i = 0; i < bits && i < llrs.size(); ++i) {
        setBit(out.data(), i, llrs[i] < 0.f);
    }
    return countBitDiff(in.data(), out.data(), bits);
}

// =========================================================================
// Stage D: OFDM mod → demod round-trip (no preamble, no AWGN)
// =========================================================================
int testOFDM(Modulation mod, uint16_t fft, uint32_t sr, size_t info_bytes) {
    OFDMParams p;
    p.fft_size = fft;
    p.modulation = mod;
    p.sample_rate = sr;
    p.cyclic_prefix = CyclicPrefix::CP_1_8;

    OFDMModulator txm(p);
    OFDMDemodulator rxm(p);

    size_t bps = bitsPerSymbol(mod);
    size_t bits_per_ofdm = txm.bitsPerOFDMSymbol();
    if (bits_per_ofdm == 0) return -1;

    std::mt19937 rng(0x400 ^ static_cast<uint32_t>(mod) ^ fft);
    std::vector<uint8_t> in(info_bytes, 0);
    for (auto& b : in) b = static_cast<uint8_t>(rng() & 0xFF);
    // Round bit count down to a multiple of bps so mapBytes doesn't drop the
    // trailing partial-symbol bits (otherwise we'd compare against bits that
    // were never modulated and falsely report errors).
    size_t total_bits = (info_bytes * 8 / bps) * bps;

    // Send through preamble first so the demod has a channel estimate.
    ComplexBuf preamble = txm.generatePreamble();
    ComplexBuf payload;
    txm.modulateBits(in.data(), total_bits, payload);

    // Process preamble: extract two long syms after the short-training block
    size_t short_total = 10 * (fft / 4);
    size_t sym_len = p.symbolLength();
    if (preamble.size() < short_total + 2 * sym_len) return -1;
    ComplexBuf long_syms(preamble.begin() + static_cast<ptrdiff_t>(short_total),
                          preamble.begin() + static_cast<ptrdiff_t>(short_total) + 2 * sym_len);
    if (!rxm.processPreamble(long_syms)) return -1;

    // Demod each OFDM symbol of payload, then hard-threshold to bits.
    std::vector<uint8_t> out((total_bits + 7) / 8, 0);
    size_t bit_idx = 0;
    for (size_t off = 0; off + sym_len <= payload.size() && bit_idx < total_bits;
         off += sym_len) {
        ComplexBuf one(payload.begin() + static_cast<ptrdiff_t>(off),
                        payload.begin() + static_cast<ptrdiff_t>(off + sym_len));
        ComplexBuf eq;
        if (!rxm.demodulate(one, eq)) break;
        SymbolMapper sm(mod);
        for (auto& s : eq) {
            uint16_t idx = sm.demapHard(s);
            for (size_t b = 0; b < bps && bit_idx < total_bits; ++b) {
                bool v = (idx >> (bps - 1 - b)) & 1;
                setBit(out.data(), bit_idx++, v);
            }
        }
    }
    return countBitDiff(in.data(), out.data(), total_bits);
}


// =========================================================================
// Preamble with K long symbols: K = 2 equivalence, channel gain with K
// =========================================================================
uint64_t fnv(uint64_t h, const void* data, size_t bytes) {
    const uint8_t* b = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < bytes; ++i) { h ^= b[i]; h *= 0x100000001b3ull; }
    return h;
}
constexpr uint64_t kFnvBasis = 0xcbf29ce484222325ull;

double gauss01(std::mt19937& rng) {
    const double u1 = (static_cast<double>(rng()) + 1.0) / 4294967297.0;
    const double u2 = static_cast<double>(rng()) / 4294967296.0;
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(6.283185307179586 * u2);
}

/** Complex noise of `sigma` a part. The imaginary part is drawn in a statement of
 *  its own: which of two draws in one call comes first is up to the compiler. */
std::complex<double> noise01(std::mt19937& rng, double sigma) {
    const double im = sigma * gauss01(rng);
    return {sigma * gauss01(rng), im};
}

OFDMParams plainParams(int which) {
    OFDMParams p;
    switch (which) {
    case 0:  // default plan at 48 kHz
        p.fft_size = 256; p.sample_rate = 48000; break;
    case 1:  // small FFT
        p.fft_size = 64; p.sample_rate = 12000; p.cp_samples = 8; break;
    case 2: {  // SSB-style 2.4 kHz plan
        p.fft_size = 256; p.sample_rate = 8000; p.cp_samples = 32;
        CarrierRun a; a.first_freq = -38; a.count = 38;
        CarrierRun b; b.first_freq = 1;  b.count = 38;
        p.explicit_runs = {a, b};
        break; }
    case 4:  // FFT 128 at 24 kHz, plain
        p.fft_size = 128; p.sample_rate = 24000; p.cp_samples = 16; break;
    default:  // taper and level normalization on
        p.fft_size = 128; p.sample_rate = 24000; p.cp_samples = 16;
        p.cp_window_taper_pct = 25.f; p.normalize_level = true; break;
    }
    return p;
}

struct K2Digest {
    uint64_t pre_hash = 0, est_hash = 0, sym_hash = 0;
    size_t pre_len = 0;
    float snr = 0.f, nvar = 0.f, cfo_hz = 0.f;
};

// One transmitted burst (preamble with `long_syms` long symbols, then one
// payload symbol) through a two-tap channel, a carrier offset, and noise.
// The receiver is given the long block at exact timing, then the payload.
struct Burst {
    ComplexBuf pre;      // transmitted preamble
    ComplexBuf rx_long;  // received long block
    ComplexBuf rx_pay;   // received payload symbol
};

Burst makeBurst(const OFDMParams& p, size_t long_syms, double snr_db,
                double cfo_sub, uint32_t seed) {
    Burst b;
    OFDMModulator txm(p);
    b.pre = txm.generatePreamble(long_syms);
    std::mt19937 rng(seed);
    std::vector<uint8_t> bits((txm.bitsPerOFDMSymbol() + 7) / 8);
    for (auto& v : bits) v = static_cast<uint8_t>(rng() & 0xFF);
    ComplexBuf pay;
    txm.modulateBits(bits.data(), txm.bitsPerOFDMSymbol(), pay);
    const size_t N = p.fft_size, sym = p.symbolLength();
    const size_t short_total = 10 * (N / 4);
    std::vector<std::complex<double>> x;
    for (const auto& v : b.pre) x.emplace_back(v);
    for (const auto& v : pay) x.emplace_back(v);
    std::vector<std::complex<double>> y(x.size());
    for (size_t i = 0; i < x.size(); ++i) {
        std::complex<double> v = x[i];
        if (i >= 2) v += std::complex<double>(0.2, -0.15) * x[i - 2];
        y[i] = v * std::polar(1.0, 6.283185307179586 * cfo_sub / static_cast<double>(N) *
                                    static_cast<double>(i));
    }
    double pw = 0.0;
    for (const auto& v : y) pw += std::norm(v);
    pw /= static_cast<double>(y.size());
    const double sg = std::sqrt(pw / std::pow(10.0, snr_db / 10.0) / 2.0);
    for (auto& v : y) v += noise01(rng, sg);
    const size_t l0 = short_total, l1 = short_total + long_syms * sym;
    for (size_t i = l0; i < l1; ++i) b.rx_long.emplace_back(y[i]);
    for (size_t i = l1; i < l1 + sym && i < y.size(); ++i) b.rx_pay.emplace_back(y[i]);
    return b;
}

K2Digest k2Digest(int which, bool mmse) {
    const OFDMParams p = plainParams(which);
    K2Digest d;
    Burst b = makeBurst(p, 2, 14.0, 0.2, 0xC0DE0000u + static_cast<uint32_t>(which));
    d.pre_len = b.pre.size();
    d.pre_hash = fnv(kFnvBasis, b.pre.data(), b.pre.size() * sizeof(ComplexSample));
    OFDMDemodulator rxm(p);
    if (mmse) rxm.enableMMSE();
    if (!rxm.processPreamble(b.rx_long)) return d;
    d.snr = rxm.snrEstimate();
    d.nvar = rxm.noiseVariance();
    d.cfo_hz = rxm.fractionalCFOHz();
    uint64_t h = fnv(kFnvBasis, rxm.channelEstimate().data(),
                     rxm.channelEstimate().size() * sizeof(ComplexSample));
    h = fnv(h, rxm.noiseVariancePerBin().data(),
            rxm.noiseVariancePerBin().size() * sizeof(float));
    d.est_hash = h;
    ComplexBuf eq;
    rxm.demodulate(b.rx_pay, eq);
    d.sym_hash = fnv(kFnvBasis, eq.data(), eq.size() * sizeof(ComplexSample));
    return d;
}

// ---- K = 2 against values captured from the code before the K-symbol
// preamble: the transmitted samples, the receiver's estimates, and the first
// equalized payload symbol of eight (plan, estimator) cases through a fixed
// channel. The hashes cover every sample and estimate bit; they are exact
// only where the float arithmetic is (MSVC with the project's own transform),
// so other builds compare the scalars to a tolerance and the sizes exactly.
struct K2Pin {
    int which, mmse;
    size_t pre_len;
    uint64_t pre, est, sym;
    float snr, nvar, cfo;
};
// Values after the covered preamble (the Zadoff-Chu body times a fixed random
// sign per active carrier, so the transmitted samples differ). Old pins, kept
// for the record: plan 0 hash 0x55fd6841eed29d49, snr 14.2109756, nvar
// 0.0379115455, cfo 38.4549179; plan 1 snr 13.6183052, nvar 0.04449917, cfo
// 37.7547188; plan 2 snr 19.0912437, nvar 0.015584155, cfo 6.27195024; plan 3
// snr 14.3728476, nvar 0.0487605557, cfo 37.5705795. The estimates moved by
// at most 0.1 dB in snr and 1 Hz in cfo on the same channel and noise seed: the
// noise is the same, the waveform it falls on is not.
// Values after the pilot polarity (pilotPolarity): the transmitted preamble is
// bit for bit what it was (the preamble hash), and the first payload symbol's
// pilots are turned by their signs in symbol 0, which the receiver divides out.
// The estimates and the equalized symbol moved because the burst's noise level
// is set from the power of the whole burst, payload symbol included: the
// received long block differs from the one before only through that level.
// snr moved by 0.011 dB at most, cfo by 0.0009 Hz, nvar by 0.00013. The scalars
// before it: plan 0 snr 14.1105537 nvar 0.0380476341 cfo 37.5515862; plan 1
// 13.5604334 0.0448029786 37.2910309; plan 2 19.0553761 0.0159393586
// 6.18142748; plan 3 14.3129702 0.0475783199 38.0272713.
// Values after the steady pilots (the pilots within one subcarrier of index 0 carry
// +1, see pilotPolarities): all four plans have a DC null with a pilot on each side,
// so each has two steady pilots, and the payload symbol's pilots there differ from
// the sequence. The preamble hashes are unchanged; the estimate hashes, the first
// payload symbol, and the scalars moved (the noise level follows the burst's power,
// payload symbol included): snr by 0.03 dB at most (plan 0 14.1062422 to 14.1114016,
// plan 1 13.5569 to 13.5310621, plan 2 19.0641575 to 19.0598392, plan 3 14.3018532
// to 14.3143559), nvar by 0.0003 at most, cfo by 0.001 Hz at most.
// Values with the Wiener filter built from the measured delay profile: only the
// equalized symbol of the four rows with the filter on (mmse 1) moved.
const K2Pin kK2Pins[] = {
    {0, 0, 1216, 0xcbdab5d23ddb0d65ull, 0xb54ab2dc5499a6dfull, 0xd1939f4a656e5614ull, 14.1114016f, 0.0380403474f, 37.5515671f},
    {0, 1, 1216, 0xcbdab5d23ddb0d65ull, 0xb54ab2dc5499a6dfull, 0xb9e76e3552887399ull, 14.1114016f, 0.0380403474f, 37.5515671f},
    {1, 0, 304, 0xa84bb5e79e7fdb39ull, 0x48afc071c6c3baaeull, 0x63b086d83d574a67ull, 13.5310621f, 0.0451094396f, 37.2901688f},
    {1, 1, 304, 0xa84bb5e79e7fdb39ull, 0x48afc071c6c3baaeull, 0x477601bd193169ffull, 13.5310621f, 0.0451094396f, 37.2901688f},
    {2, 0, 1216, 0xf65ac7cf3a47c635ull, 0x7d9722691111c90full, 0x5db7b87678ca7880ull, 19.0598392f, 0.0159228444f, 6.18146133f},
    {2, 1, 1216, 0xf65ac7cf3a47c635ull, 0x7d9722691111c90full, 0xaf00c5e525b5571cull, 19.0598392f, 0.0159228444f, 6.18146133f},
    {3, 0, 608, 0xc200d8799a4c6523ull, 0x0e00d9008480955eull, 0xc184e4e835003fefull, 14.3143559f, 0.0475631133f, 38.0271645f},
    {3, 1, 608, 0xc200d8799a4c6523ull, 0x0e00d9008480955eull, 0x12bd57828d098154ull, 14.3143559f, 0.0475631133f, 38.0271645f},
};

bool near(float a, float b) {
    return std::fabs(a - b) <= 1e-4f * std::max(1.f, std::fabs(b));
}

int testK2Equivalence() {
    int bad = 0;
    for (const K2Pin& pin : kK2Pins) {
        const K2Digest d = k2Digest(pin.which, pin.mmse != 0);
        bool ok = d.pre_len == pin.pre_len && near(d.snr, pin.snr) &&
                  near(d.nvar, pin.nvar) && near(d.cfo_hz, pin.cfo);
#if defined(_MSC_VER)
        ok = ok && d.pre_hash == pin.pre && d.est_hash == pin.est &&
             d.sym_hash == pin.sym &&
             std::memcmp(&d.snr, &pin.snr, sizeof(float)) == 0 &&
             std::memcmp(&d.nvar, &pin.nvar, sizeof(float)) == 0 &&
             std::memcmp(&d.cfo_hz, &pin.cfo, sizeof(float)) == 0;
#endif
        std::printf("  plan %d mmse %d: %zu samples, snr %.7g nvar %.7g cfo %.7g Hz  %s\n",
                    pin.which, pin.mmse, d.pre_len, static_cast<double>(d.snr),
                    static_cast<double>(d.nvar), static_cast<double>(d.cfo_hz),
                    ok ? "OK" : "FAIL");
        if (!ok)
            std::printf("    measured: {%d, %d, %zu, 0x%016llxull, 0x%016llxull, 0x%016llxull, %.9gf, %.9gf, %.9gf}\n",
                        pin.which, pin.mmse, d.pre_len, static_cast<unsigned long long>(d.pre_hash),
                        static_cast<unsigned long long>(d.est_hash), static_cast<unsigned long long>(d.sym_hash),
                        static_cast<double>(d.snr), static_cast<double>(d.nvar), static_cast<double>(d.cfo_hz));
        if (!ok) ++bad;
    }
    return bad;
}

// ---- Channel estimate gain from K long symbols ---------------------------
struct KGain { double mse = 0, snr = 0; std::vector<double> cfo; };

KGain gainFor(const OFDMParams& p, size_t K, int seeds, double snr_db) {
    KGain g;
    double snr_sum = 0.0;
    for (int s = 0; s < seeds; ++s) {
        const uint32_t seed = 0xA000u + static_cast<uint32_t>(s);
        const Burst clean = makeBurst(p, K, 200.0, 0.2, seed);
        OFDMDemodulator ref(p);
        ref.processPreamble(clean.rx_long, PreambleUse::Acquire, K);
        const ComplexBuf href = ref.channelEstimate();
        // The same stream with noise: same seed, same payload and channel.
        const Burst b = makeBurst(p, K, snr_db, 0.2, seed);
        OFDMDemodulator rxm(p);
        if (!rxm.processPreamble(b.rx_long, PreambleUse::Acquire, K)) continue;
        double e = 0.0;
        size_t n = 0;
        for (size_t i = 0; i < href.size(); ++i)
            if (std::abs(href[i]) > 0.f) {
                e += static_cast<double>(std::norm(rxm.channelEstimate()[i] - href[i]));
                ++n;
            }
        g.mse += e / static_cast<double>(n);
        snr_sum += static_cast<double>(rxm.snrEstimate());
        g.cfo.push_back(static_cast<double>(rxm.fractionalCFOHz()));
    }
    g.mse /= static_cast<double>(seeds);
    g.snr = snr_sum / static_cast<double>(seeds);
    return g;
}

double stdev(const std::vector<double>& v) {
    double m = 0.0;
    for (double x : v) m += x;
    m /= static_cast<double>(v.size());
    double q = 0.0;
    for (double x : v) q += (x - m) * (x - m);
    return std::sqrt(q / static_cast<double>(v.size() - 1));
}

int testKGain() {
    int bad = 0;
    const OFDMParams p = plainParams(1);
    const int seeds = 50;
    const KGain g2 = gainFor(p, 2, seeds, 10.0);
    std::printf("  FFT 64, 10 dB, %d seeds: K=2 mse %.3e snr %.2f dB cfo sd %.3f Hz\n",
                seeds, g2.mse, g2.snr, stdev(g2.cfo));
    for (size_t K : {size_t(3), size_t(4), size_t(8)}) {
        const KGain g = gainFor(p, K, seeds, 10.0);
        const double gain_db = 10.0 * std::log10(g2.mse / g.mse);
        const double want_db = 10.0 * std::log10(static_cast<double>(K) / 2.0);
        const double cfo_ratio = stdev(g.cfo) / stdev(g2.cfo);
        // Arithmetic: averaging K bodies lowers the estimate's noise by
        // 10 log10(K / 2) against two; the offset estimate over K - 1 pairs
        // has a standard deviation of sqrt(1 / (K - 1)) times the K = 2 one.
        // Allowed: 1 dB under the arithmetic (finite seeds), cfo ratio 0.65
        // at K = 4 (arithmetic 0.58) and sqrt(1 / (K - 1)) + 0.12 elsewhere.
        const bool ok_gain = gain_db >= want_db - 1.0;
        const bool ok_snr = std::fabs(g.snr - g2.snr) <= 0.5;
        const double cfo_max = (K == 4) ? 0.65
                               : std::sqrt(1.0 / static_cast<double>(K - 1)) + 0.12;
        const bool ok_cfo = cfo_ratio <= cfo_max;
        std::printf("  K=%zu: channel mse gain %.2f dB (arithmetic %.2f)  snr %.2f dB (K=2 %.2f)  "
                    "cfo sd ratio %.2f (max %.2f)  %s\n",
                    K, gain_db, want_db, g.snr, g2.snr, cfo_ratio, cfo_max,
                    (ok_gain && ok_snr && ok_cfo) ? "OK" : "FAIL");
        if (!(ok_gain && ok_snr && ok_cfo)) ++bad;
    }
    // Refusals: fewer than two bodies, and a buffer shorter than K bodies.
    {
        const Burst b = makeBurst(p, 4, 30.0, 0.0, 1);
        OFDMDemodulator rxm(p);
        const bool r1 = rxm.processPreamble(b.rx_long, PreambleUse::Acquire, 1);
        const bool r0 = rxm.processPreamble(b.rx_long, PreambleUse::Acquire, 0);
        ComplexBuf shortbuf(b.rx_long.begin(),
                            b.rx_long.begin() + static_cast<ptrdiff_t>(3 * p.symbolLength()));
        const bool r3 = rxm.processPreamble(shortbuf, PreambleUse::Acquire, 4);
        const bool r4 = rxm.processPreamble(b.rx_long, PreambleUse::Acquire, 4);
        const bool ok = !r1 && !r0 && !r3 && r4;
        std::printf("  refusals (K=1, K=0, short buffer) and the full block accepted  %s\n",
                    ok ? "OK" : "FAIL");
        if (!ok) ++bad;
    }
    // Preamble length and the payload's start for every K.
    for (size_t K : {size_t(2), size_t(3), size_t(5), size_t(16)}) {
        OFDMModulator m(p);
        const size_t want = 10 * (p.fft_size / 4) + K * p.symbolLength();
        const bool ok = m.generatePreamble(K).size() == want;
        std::printf("  preamble length K=%zu: %zu samples  %s\n", K, want, ok ? "OK" : "FAIL");
        if (!ok) ++bad;
    }
    return bad;
}

// ---- The wide carrier-offset estimate reads the short block only, so a
// longer long block must not move it.
int testWideCfoWithK() {
    int bad = 0;
    OFDMParams p = plainParams(0);
    OFDMSynchronizer sync(p);
    const size_t N = p.fft_size;
    for (double f : {-9.3, 0.4, 5.0, 12.5}) {
        std::vector<float> est;
        for (size_t K : {size_t(2), size_t(4), size_t(8)}) {
            OFDMModulator m(p);
            const ComplexBuf pre = m.generatePreamble(K);
            std::mt19937 rng(77);
            double pw = 0.0;
            const size_t short_total = 10 * (N / 4);
            for (size_t i = 0; i < short_total; ++i) pw += std::norm(pre[i]);
            pw /= static_cast<double>(short_total);   // same noise for every K
            const double sg = std::sqrt(pw / std::pow(10.0, 1.0) / 2.0);
            ComplexBuf rx(pre.size());
            for (size_t i = 0; i < pre.size(); ++i) {
                const std::complex<double> v =
                    std::complex<double>(pre[i]) *
                        std::polar(1.0, 6.283185307179586 * f * static_cast<double>(i) /
                                            static_cast<double>(N)) +
                    noise01(rng, sg);
                rx[i] = ComplexSample(static_cast<float>(v.real()), static_cast<float>(v.imag()));
            }
            float e = 0.f;
            const bool ok = sync.estimateWideCFO(rx, N / 8, 24, e);
            const bool good = ok && std::fabs(static_cast<double>(e) - f) < 0.1;
            std::printf("  offset %+.1f subcarriers, K=%zu: estimate %.3f  %s\n", f, K,
                        static_cast<double>(e), good ? "OK" : "FAIL");
            if (!good) ++bad;
            est.push_back(e);
        }
        if (est[0] != est[1] || est[0] != est[2]) {
            std::printf("  offset %+.1f: estimate differs with K  FAIL\n", f);
            ++bad;
        }
    }
    return bad;
}

// ---- The covered preamble body: |X| = 1 on every active carrier and 0 off
// them, the transmitter's body is the one the receiver's reference names (the
// ratio of the transmitted body's spectrum to the generator is one complex
// constant, and a clean pass gives a unit channel estimate), and the cover
// does not cost channel-estimate accuracy against the bare Zadoff-Chu body.
int testCoveredBody() {
    int bad = 0;
    struct Plan { const char* name; int which; };
    for (const Plan pl : {Plan{"FFT 256 at 48 kHz", 0}, Plan{"FFT 64 at 12 kHz", 1}, Plan{"SSB 2 runs", 2}, Plan{"FFT 128 at 24 kHz", 4}}) {
        const OFDMParams p = plainParams(pl.which);
        const size_t N = p.fft_size;
        const ComplexBuf X = generatePreambleFreqDomain(p);
        const std::vector<CarrierRun> runs = activeCarrierRuns(p);
        std::vector<char> active(N, 0);
        size_t n_act = 0;
        for (const CarrierRun& r : runs)
            for (size_t j = 0; j < r.count; ++j) { active[r.first_bin + j] = 1; ++n_act; }
        double worst_unit = 0.0, worst_off = 0.0;
        for (size_t k = 0; k < N; ++k) {
            if (active[k]) worst_unit = std::max(worst_unit, std::fabs(static_cast<double>(std::abs(X[k])) - 1.0));
            else worst_off = std::max(worst_off, static_cast<double>(std::abs(X[k])));
        }
        const bool ok_unit = worst_unit < 1e-5 && worst_off == 0.0 && n_act > 0;
        std::printf("  %s: %zu active carriers, | |X| - 1 | at most %.2e, off the carriers at most %.1e  %s\n",
                    pl.name, n_act, worst_unit, worst_off, ok_unit ? "OK" : "FAIL");
        if (!ok_unit) ++bad;

        // The signs differ from the bare body on about half the carriers (the
        // cover is not the identity) and the bare body is also unit magnitude.
        const ComplexBuf zc = zadoffChu(n_act, zadoffChuOptimalRoot(n_act));
        ComplexBuf bare(N, ComplexSample(0.f, 0.f));
        size_t kk = 0, flipped = 0;
        for (const CarrierRun& r : runs)
            for (size_t j = 0; j < r.count; ++j, ++kk) {
                bare[r.first_bin + j] = zc[kk];
                if (std::real(X[r.first_bin + j] * std::conj(zc[kk])) < 0.f) ++flipped;
            }
        const bool ok_flip = flipped * 4 > n_act && flipped * 4 < 3 * n_act;
        std::printf("    cover flips %zu of %zu carriers  %s\n", flipped, n_act, ok_flip ? "OK" : "FAIL");
        if (!ok_flip) ++bad;

        // Transmitter and receiver generators agree: the time-domain body of
        // the modulator's preamble is the inverse transform of X times one
        // complex constant, and the same call twice is bit for bit equal.
        OFDMModulator txm(p);
        const ComplexBuf pre = txm.generatePreamble(2);
        const ComplexBuf pre_direct = generatePreambleTimeDomain(p, 10, 2);
        const bool same_bits = pre.size() == pre_direct.size() &&
            std::memcmp(pre.data(), pre_direct.data(), pre.size() * sizeof(ComplexSample)) == 0;
        const size_t short_total = 10 * (N / 4);
        ComplexBuf body(pre.begin() + static_cast<ptrdiff_t>(short_total + p.cpLength()),
                        pre.begin() + static_cast<ptrdiff_t>(short_total + p.cpLength() + N));
        ComplexBuf Y;
        FFTEngine fft(N);
        fft.forward(body, Y);
        ComplexSample c(0.f, 0.f);
        for (size_t k = 0; k < N; ++k) if (active[k]) { c = Y[k] / X[k]; break; }
        double worst_ratio = 0.0;
        for (size_t k = 0; k < N; ++k)
            if (active[k]) worst_ratio = std::max(worst_ratio, static_cast<double>(std::abs(Y[k] / X[k] - c)) / std::max(1e-12, static_cast<double>(std::abs(c))));
        const bool ok_gen = same_bits && worst_ratio < 1e-4;
        std::printf("    generators agree: preamble bits equal %d, body spectrum over X constant to %.1e  %s\n",
                    same_bits ? 1 : 0, worst_ratio, ok_gen ? "OK" : "FAIL");
        if (!ok_gen) ++bad;

        // Least-squares channel estimate through a 3-tap channel and noise at
        // 10 dB per carrier, independent noise for the two bodies, 400 draws:
        // the normalized error power of the covered body is within 0.1 dB of
        // the bare body's. (|X| = 1 on both, so the error of Y / X has the
        // noise's variance either way; this guards a cover that were to alter
        // the unit magnitude or the active set.)
        std::mt19937 rng(0x5EED0000u + static_cast<uint32_t>(pl.which));
        std::normal_distribution<double> gauss(0.0, 1.0);
        const double sigma = std::sqrt(0.5 * std::pow(10.0, -1.0));
        auto nmse_of = [&](const ComplexBuf& ref) {
            double err = 0.0, sig = 0.0;
            for (int d = 0; d < 400; ++d) {
                for (size_t k = 0; k < N; ++k) {
                    if (!active[k]) continue;
                    const double w = 2.0 * 3.14159265358979 * static_cast<double>(k) / static_cast<double>(N);
                    const std::complex<double> H = 1.0 + std::polar(0.5, 0.7 - 3.0 * w) + std::polar(0.3, -1.1 - 7.0 * w);
                    const std::complex<double> W(sigma * gauss(rng), sigma * gauss(rng));
                    const std::complex<double> R(static_cast<double>(ref[k].real()), static_cast<double>(ref[k].imag()));
                    const std::complex<double> Yk = H * R + W;
                    err += std::norm(Yk / R - H);
                    sig += std::norm(H);
                }
            }
            return 10.0 * std::log10(err / sig);
        };
        const double n_cov = nmse_of(X), n_bare = nmse_of(bare);
        const bool ok_n = std::fabs(n_cov - n_bare) <= 0.1;
        std::printf("    LS channel error: covered %.2f dB, bare %.2f dB (within 0.1 dB)  %s\n", n_cov, n_bare, ok_n ? "OK" : "FAIL");
        if (!ok_n) ++bad;

        // A clean pass (the transmitted long block, no channel, no noise): the
        // estimate over the active carriers is one constant. The deviation from
        // that constant, largest over the carriers and root-mean-square, is
        // printed and gated.
        {
            const size_t sym = p.symbolLength();
            const ComplexBuf blk(pre.begin() + static_cast<ptrdiff_t>(short_total),
                                 pre.begin() + static_cast<ptrdiff_t>(short_total + 2 * sym));
            OFDMDemodulator rxm(p);
            const bool got = rxm.processPreamble(blk, PreambleUse::Acquire, 2);
            const ComplexBuf& est = rxm.channelEstimate();
            std::complex<double> mean(0.0, 0.0);
            for (size_t k = 0; k < N; ++k)
                if (active[k]) mean += std::complex<double>(est[k].real(), est[k].imag());
            mean /= static_cast<double>(n_act);
            double worst = 0.0, ss = 0.0;
            for (size_t k = 0; k < N; ++k) {
                if (!active[k]) continue;
                const double d = std::abs(std::complex<double>(est[k].real(), est[k].imag()) / mean - 1.0);
                worst = std::max(worst, d);
                ss += d * d;
            }
            const double rms = std::sqrt(ss / static_cast<double>(n_act));
            // Measured: at most 4.7e-7 on the four plans (float rounding).
            const bool ok_flat = got && worst < 1e-5;
            std::printf("    clean-pass estimate: deviation from its mean at most %.2e, rms %.2e  %s\n", worst, rms, ok_flat ? "OK" : "FAIL");
            if (!ok_flat) ++bad;
        }
    }
    return bad;
}

// ---- A receive gain that moves across the long block (the level control
// settling on the first preamble): the estimate must come out as the one of
// the same burst at the last body's constant gain. The gain falls by 6 % from
// one body to the next, linearly in time, through a 60 dB burst and the
// two-tap channel of makeBurst; the error is the root-mean-square difference
// from the estimate of the unramped burst over the active carriers, relative
// to that estimate (gate 1e-3).
int testGainRamp() {
    int bad = 0;
    struct Plan { const char* name; int which; };
    for (const Plan pl : {Plan{"FFT 256 at 48 kHz", 0}, Plan{"FFT 64 at 12 kHz", 1}, Plan{"SSB 2 runs", 2}, Plan{"FFT 128 at 24 kHz", 4}}) {
        const OFDMParams p = plainParams(pl.which);
        const size_t N = p.fft_size, sym = p.symbolLength(), cp = p.cpLength();
        for (size_t K : {size_t(2), size_t(4)}) {
            const Burst b = makeBurst(p, K, 60.0, 0.0, 0x6A100000u + static_cast<uint32_t>(pl.which));
            OFDMDemodulator ref(p);
            if (!ref.processPreamble(b.rx_long, PreambleUse::Acquire, K)) { std::printf("  %s K=%zu: reference refused  FAIL\n", pl.name, K); ++bad; continue; }
            const double c_last = static_cast<double>((K - 1) * sym + cp + N / 2);
            ComplexBuf ramped = b.rx_long;
            for (size_t n = 0; n < ramped.size(); ++n)
                ramped[n] *= static_cast<float>(1.0 - 0.06 * (static_cast<double>(n) - c_last) / static_cast<double>(sym));
            OFDMDemodulator rxm(p);
            if (!rxm.processPreamble(ramped, PreambleUse::Acquire, K)) { std::printf("  %s K=%zu: ramped block refused  FAIL\n", pl.name, K); ++bad; continue; }
            double err = 0.0, sig = 0.0;
            for (size_t k = 0; k < N; ++k) {
                if (std::abs(ref.channelEstimate()[k]) == 0.f) continue;
                err += std::norm(rxm.channelEstimate()[k] - ref.channelEstimate()[k]);
                sig += std::norm(ref.channelEstimate()[k]);
            }
            const double rel = std::sqrt(err / std::max(sig, 1e-30));
            // Measured with the correction: 3.4e-6 to 5.5e-5 on every plan and K; without it
            // (the bodies only aligned to the last one's gain) 1.3e-2 to 1.5e-2.
            const bool ok = rel < 1e-3;
            std::printf("  %s, K = %zu: estimate error with the gain moving 6 %% a body %.2e  %s\n", pl.name, K, rel, ok ? "OK" : "FAIL");
            if (!ok) ++bad;
        }
    }
    return bad;
}

// ---- widenNextRefresh(): after a periodic preamble moved the window back, the
// next refresh searches the acquisition range instead of the tracking span.
// A refresh preamble that arrives `shift` samples off the tracked window (more
// than the tracking span holds, inside the acquisition range) is followed only
// when the refresh is widened.
int testWidenNextRefresh() {
    int bad = 0;
    const OFDMParams p = plainParams(1);   // FFT 64, CP 8: tracking span about 4 samples
    const size_t K = 2;
    const Burst b = makeBurst(p, K, 40.0, 0.0, 77);
    OFDMDemodulator base(p);
    base.processPreamble(b.rx_long, PreambleUse::Acquire, K);
    const float d0 = base.windowDelaySamples();
    for (int shift : {6, 7}) {
        // The same preamble `shift` samples later in the buffer: a block that
        // starts earlier in the window than the lock put it.
        ComplexBuf moved(static_cast<size_t>(shift), ComplexSample(0.f, 0.f));
        moved.insert(moved.end(), b.rx_long.begin(), b.rx_long.end() - shift);
        OFDMDemodulator narrow(p), wide(p);
        narrow.processPreamble(b.rx_long, PreambleUse::Acquire, K);
        wide.processPreamble(b.rx_long, PreambleUse::Acquire, K);
        narrow.processPreamble(moved, PreambleUse::Refresh, K);
        wide.widenNextRefresh();
        wide.processPreamble(moved, PreambleUse::Refresh, K);
        const float dn = narrow.windowDelaySamples(), dw = wide.windowDelaySamples();
        const bool wide_follows = std::fabs(std::fabs(dw - d0) - static_cast<float>(shift)) <= 1.5f;
        const bool narrow_stuck = std::fabs(dn - dw) >= 2.0f;
        std::printf("  shift %d: window delay %.2f after the acquisition, %.2f after a narrow refresh, %.2f after a widened one  %s\n",
                    shift, static_cast<double>(d0), static_cast<double>(dn), static_cast<double>(dw),
                    (wide_follows && narrow_stuck) ? "OK" : "FAIL");
        if (!(wide_follows && narrow_stuck)) ++bad;
    }
    return bad;
}

// ---- PreambleSearch -----------------------------------------------------
size_t ruleK(size_t n_data, double s_db) {
    // K = ceil(80 / (n_data 10^(S/10))), clamped to 2 .. 16.
    const double k = std::ceil(80.0 / (static_cast<double>(n_data) * std::pow(10.0, s_db / 10.0)) - 1e-9);
    return static_cast<size_t>(std::min(16.0, std::max(2.0, k)));
}

// A stream: preamble with K long symbols, then `pay_syms` random QAM16
// payload symbols, a carrier offset of `cfo_sub` subcarriers, and white noise
// at Es/N0 `esn0_db` per data carrier (a very high value leaves it clean).
ComplexBuf makeStream(const OFDMParams& p, size_t K, size_t pay_syms,
                      double esn0_db, double cfo_sub, uint32_t seed) {
    OFDMModulator txm(p);
    const ComplexBuf pre = txm.generatePreamble(K);
    std::mt19937 rng(seed);
    // modulateBits takes PACKED bytes: eight bits a byte.
    const size_t nbits = txm.bitsPerOFDMSymbol() * pay_syms;
    std::vector<uint8_t> bits((nbits + 7) / 8);
    for (auto& v : bits) v = static_cast<uint8_t>(rng() & 0xFF);
    ComplexBuf pay;
    if (pay_syms > 0) txm.modulateBits(bits.data(), nbits, pay);
    const size_t N = p.fft_size;
    const double ds = static_cast<double>(levelScales(p, computeAllocation(p)).data);
    const double sg = std::sqrt(ds * ds / (static_cast<double>(N) *
                                           std::pow(10.0, esn0_db / 10.0)) / 2.0);
    ComplexBuf x;
    x.reserve(pre.size() + pay.size());
    size_t i = 0;
    auto push = [&](const ComplexSample& v) {
        const std::complex<double> u =
            std::complex<double>(v) *
                std::polar(1.0, 6.283185307179586 * cfo_sub * static_cast<double>(i) /
                                    static_cast<double>(N)) +
            noise01(rng, sg);
        x.emplace_back(static_cast<float>(u.real()), static_cast<float>(u.imag()));
        ++i;
    };
    for (const auto& v : pre) push(v);
    for (const auto& v : pay) push(v);
    return x;
}

// The statistic of the preamble search (PreambleSearch), exercised through its
// public calls: check() asked at one start is the exact statistic there.
int testPreambleSearch() {
    int bad = 0;
    const double kS48 = -4.37;   // through-receiver 1 % loss point of mode 48, dB

    // 1. Noiseless block: found at the true start, offset 0, statistic K times
    // the one-body statistic, and the statistic outside the block is small.
    for (size_t K : {size_t(2), size_t(8), size_t(16)}) {
        const OFDMParams p = plainParams(1);
        const PreambleSearch det(p, K, 0.0);
        const ComplexBuf x = makeStream(p, K, 0, 300.0, 0.0, 5);
        const long d0 = static_cast<long>(10 * (p.fft_size / 4) + p.cpLength());
        const PreambleHit h = det.check(x.data(), x.size(), d0, 5, 1e-4);
        const double b_in = det.bodyStat(x.data(), x.size(), d0);
        const double b_out = det.bodyStat(x.data(), x.size(), d0 + static_cast<long>(p.symbolLength() * K));
        const double rel = std::fabs(h.stat_a - static_cast<double>(K) * b_in) / (static_cast<double>(K) * b_in);
        const bool ok = h.found && h.body_start == d0 && rel < 1e-3 && b_out < 0.01 * b_in;
        std::printf("  noiseless FFT 64 K=%zu: start %ld (true %ld) stat %.3f (K x one body %.3f, rel err %.1e) body outside the block %.3f  %s\n",
                    K, h.body_start, d0, h.stat_a, static_cast<double>(K) * b_in, rel, b_out, ok ? "OK" : "FAIL");
        if (!ok) ++bad;
    }

    // 2. A carrier offset of 0.3 subcarrier: the search finds the start and
    // the offset to 0.1 subcarrier (old test: phase step to the 4K grid).
    {
        const OFDMParams p = plainParams(1);
        const size_t K = 4;
        const PreambleSearch det(p, K, 4.0);
        const ComplexBuf x = makeStream(p, K, 0, 300.0, 0.3, 6);
        const long d0 = static_cast<long>(10 * (p.fft_size / 4) + p.cpLength());
        const PreambleHit h = det.search(x.data(), x.size());
        const bool ok = h.found && std::labs(h.body_start - d0) <= 1 && std::fabs(h.offset_sc - 0.3) <= 0.1;
        std::printf("  offset 0.3 subcarrier K=4: found %d start %ld (true %ld) offset %.3f sc  %s\n",
                    h.found ? 1 : 0, h.body_start, d0, h.offset_sc, ok ? "OK" : "FAIL");
        if (!ok) ++bad;
    }

    // 3. White noise: share of single starts over the threshold for 1e-3.
    {
        const OFDMParams p = plainParams(1);
        const size_t K = 8, npos = 20000;
        const PreambleSearch det(p, K, 0.0);
        const size_t len = npos + (K - 1) * p.symbolLength() + p.fft_size;
        std::mt19937 rng(99);
        ComplexBuf x(len);
        for (auto& v : x)
            v = ComplexSample(noise01(rng, 1.0));
        size_t over = 0, seen = 0;
        double sum = 0.0;
        for (size_t d = 0; d < npos; ++d) {
            const PreambleHit h = det.check(x.data(), x.size(), static_cast<long>(d), 0, 1e-3);
            if (h.body_start < 0) continue;
            ++seen; sum += h.stat_a;
            if (h.found) ++over;
        }
        const double share = static_cast<double>(over) / static_cast<double>(seen);
        const bool ok = seen == npos && share <= 1.5e-3;
        std::printf("  white noise FFT 64 K=8: %zu positions, mean %.3f, over the 1e-3 threshold %.2f: %zu (%.2e, limit 1.5e-3)  %s\n",
                    seen, sum / static_cast<double>(seen), det.thresholdCheck(1e-3, 3.0), over, share, ok ? "OK" : "FAIL");
        if (!ok) ++bad;
    }

    struct Plan { const char* name; int which; };
    const Plan plans[] = {{"FFT 64 12 kHz CP 8", 1}, {"FFT 128 24 kHz CP 16", 4}, {"SSB FFT 256 8 kHz", 2}};

    // 4. Payload in a lock's check: windows inside one symbol's cyclic extent,
    // at 30 dB. None of at least 2000 over the 1e-4 threshold.
    for (const Plan& pl : {plans[0], plans[2]}) {
        const OFDMParams p = plainParams(pl.which);
        const size_t cp = p.cpLength(), sym = p.symbolLength();
        for (size_t K : {size_t(2), size_t(4), size_t(8)}) {
            const PreambleSearch det(p, K, 0.0);
            size_t pos = 0, over = 0;
            double mx = 0.0;
            for (uint32_t t = 0; pos < 2000 && t < 400; ++t) {
                const ComplexBuf x = makeStream(p, K, K + 10, 30.0, 0.0, 0xB000u + t);
                const size_t p0 = 10 * (p.fft_size / 4) + K * sym;   // payload start
                for (size_t s = 0; s + K <= K + 10; ++s)
                    for (size_t j = 0; j <= cp; ++j) {
                        const long d = static_cast<long>(p0 + s * sym + j);
                        const PreambleHit h = det.check(x.data(), x.size(), d, 0, 1e-4);
                        if (h.body_start < 0) continue;
                        ++pos; mx = std::max(mx, h.stat_a);
                        if (h.found) ++over;
                    }
            }
            const double thr = det.thresholdCheck(1e-4, 3.0);
            const bool ok = pos >= 2000 && over == 0;
            std::printf("  payload in a lock, %s K=%zu: %zu positions, over the 1e-4 threshold %.2f: %zu, largest %.2f (%.2f of threshold)  %s\n",
                        pl.name, K, pos, thr, over, mx, mx / thr, ok ? "OK" : "FAIL");
            if (!ok) ++bad;
        }
    }

    // 5. Acquisition at the floor mode's 1 % point with the rule's K: misses of
    // the search over a window that holds the preamble from its first sample
    // (offset 0.3 subcarrier, range 6) and of the periodic check (1e-4 over
    // cp + 3 positions). 6. Payload through the search and the check (every
    // position), 30 dB, the same K: nothing found.
    for (const Plan& pl : plans) {
        const OFDMParams p = plainParams(pl.which);
        const size_t cp = p.cpLength(), sym = p.symbolLength(), N = p.fft_size;
        const PreambleSearch probe(p, 2, 0.0);
        const size_t n_data = static_cast<size_t>(std::lround(probe.bodyStat(
            makeStream(p, 2, 0, 300.0, 0.0, 1).data(), makeStream(p, 2, 0, 300.0, 0.0, 1).size(),
            static_cast<long>(10 * (N / 4) + cp))));
        const size_t K = ruleK(n_data, kS48);
        const PreambleSearch det(p, K, 6.0);
        const long d0 = static_cast<long>(10 * (N / 4) + cp);
        const long tol = static_cast<long>(std::max<size_t>(cp / 2, 1));
        const int trials = 2000;
        int miss_acq = 0, miss_chk = 0;
        for (int t = 0; t < trials; ++t) {
            const ComplexBuf x = makeStream(p, K, 0, kS48, 0.3, 0xC000u + static_cast<uint32_t>(t));
            const PreambleHit a = det.search(x.data(), x.size());
            if (!(a.found && a.confirmed && std::labs(a.body_start - d0) <= tol && std::fabs(a.offset_sc - 0.3) <= 0.25)) ++miss_acq;
            const PreambleSearch chk(p, K, 0.0);
            const PreambleHit c = chk.check(x.data(), x.size(), d0, tol, 1e-4);
            if (!c.found) ++miss_chk;
        }
        // 2000 trials: measured misses of the search 3 (FFT 64), 0, 0 and of the
        // check 0, 0, 0 (0.15 % at most). Old gates: at most 1 of 200 (0.5 %),
        // then 2 of 200 (1 %); 200 trials cannot tell 0.15 % from 0.5 %. Gate
        // now 0.4 % for the search and 0.2 % for the check.
        const bool ok = miss_acq <= 8 && miss_chk <= 4;
        std::printf("  %s at %.2f dB, rule K=%zu (n_data %zu): %d trials, misses search %d check %d  %s\n",
                    pl.name, kS48, K, n_data, trials, miss_acq, miss_chk, ok ? "OK" : "FAIL");
        if (!ok) ++bad;

        size_t pos = 0, over = 0, wins = 0, found_win = 0;
        double mx = 0.0;
        const PreambleSearch chk(p, K, 0.0);
        for (uint32_t t = 0; t < 6; ++t) {
            const ComplexBuf x = makeStream(p, K, K + 10, 30.0, 0.3, 0xD000u + t);
            const size_t p0 = 10 * (N / 4) + K * sym;
            for (size_t d = p0; d + (K - 1) * sym + N <= x.size(); ++d) {
                const PreambleHit h = chk.check(x.data(), x.size(), static_cast<long>(d), 0, 1e-6);
                if (h.body_start < 0) continue;
                ++pos; mx = std::max(mx, h.stat_a);
                if (h.found) ++over;
            }
            const PreambleHit w = det.search(x.data() + p0, x.size() - p0);
            ++wins;
            if (w.found && w.confirmed) ++found_win;
        }
        const double thr = chk.thresholdCheck(1e-6, 3.0);
        const bool ok2 = pos > 1000 && over == 0 && found_win == 0;
        std::printf("  %s payload at 30 dB, every position, K=%zu: %zu positions, over the 1e-6 check threshold %.2f: %zu, largest %.2f (%.2f of it); %zu of %zu payload windows searched found a preamble  %s\n",
                    pl.name, K, pos, thr, over, mx, mx / thr, found_win, wins, ok2 ? "OK" : "FAIL");
        if (!ok2) ++bad;
    }
    return bad;
}

// ---- Pilot polarity ---------------------------------------------------------
// A burst of `syms` payload symbols of random QPSK cells behind a K = 2
// preamble, through the two-tap channel and carrier offset of makeBurst() and
// noise at snr_db, received with the phase tracker on and the Wiener estimator
// on or off. Returns the error vector magnitude of the equalized data cells
// against what was sent, in dB, pooled over `trials` bursts. `rx_skew` moves the
// receiver's symbol index off the transmitter's (0 = in step).
double loopbackEvmDb(int which, bool mmse, size_t syms, double snr_db, size_t trials,
                     int rx_skew) {
    const OFDMParams p = plainParams(which);
    const size_t N = p.fft_size, sym = p.symbolLength(), short_total = 10 * (N / 4);
    double err = 0.0, ref = 0.0;
    for (size_t t = 0; t < trials; ++t) {
        OFDMModulator txm(p);
        const size_t Nd = txm.dataSubcarriers();
        std::mt19937 rng(0xE7A10000u + static_cast<uint32_t>(which * 64 + t));
        ComplexBuf cells(syms * Nd);
        for (auto& c : cells)
            c = ComplexSample((rng() & 1u) ? 0.70710678f : -0.70710678f,
                              (rng() & 2u) ? 0.70710678f : -0.70710678f);
        const ComplexBuf pre = txm.generatePreamble(2);
        ComplexBuf pay;
        txm.modulateSymbols(cells.data(), cells.size(), pay);

        std::vector<std::complex<double>> x;
        for (const auto& v : pre) x.emplace_back(v);
        for (const auto& v : pay) x.emplace_back(v);
        std::vector<std::complex<double>> y(x.size());
        for (size_t i = 0; i < x.size(); ++i) {
            std::complex<double> v = x[i];
            if (i >= 2) v += std::complex<double>(0.2, -0.15) * x[i - 2];
            y[i] = v * std::polar(1.0, 6.283185307179586 * 0.2 / static_cast<double>(N) *
                                        static_cast<double>(i));
        }
        double pw = 0.0;
        for (const auto& v : y) pw += std::norm(v);
        pw /= static_cast<double>(y.size());
        const double sg = std::sqrt(pw / std::pow(10.0, snr_db / 10.0) / 2.0);
        std::mt19937 nrng(0xE7B20000u + static_cast<uint32_t>(which * 64 + t));
        for (auto& v : y) v += noise01(nrng, sg);

        OFDMDemodulator rxm(p);
        if (mmse) rxm.enableMMSE();
        rxm.enablePhaseTracker();
        ComplexBuf longs;
        for (size_t i = short_total; i < short_total + 2 * sym; ++i)
            longs.emplace_back(ComplexSample(static_cast<float>(y[i].real()), static_cast<float>(y[i].imag())));
        if (!rxm.processPreamble(longs)) return 1000.0;
        rxm.setSymbolIndex(static_cast<uint32_t>(rx_skew));
        const size_t base = pre.size();
        for (size_t s = 0; s < syms; ++s) {
            ComplexBuf one;
            for (size_t i = 0; i < sym; ++i)
                one.emplace_back(ComplexSample(static_cast<float>(y[base + s * sym + i].real()),
                                               static_cast<float>(y[base + s * sym + i].imag())));
            ComplexBuf eq;
            if (!rxm.demodulate(one, eq) || eq.size() != Nd) return 1000.0;
            for (size_t i = 0; i < Nd; ++i) {
                err += static_cast<double>(std::norm(eq[i] - cells[s * Nd + i]));
                ref += static_cast<double>(std::norm(cells[s * Nd + i]));
            }
        }
    }
    return 10.0 * std::log10(err / ref);
}

// One piece of a transmitted stream: a preamble (K = 2), or a frame of `syms`
// payload symbols. beginTx / beginRx say whether the transmitter / receiver is
// told a frame starts here; skew moves the receiver's index by that many
// symbols before the frame.
struct Segment {
    bool   preamble = false;
    size_t syms     = 0;
    bool   beginTx  = true;
    bool   beginRx  = true;
    int    skew     = 0;
};
Segment preambleSeg() { Segment g; g.preamble = true; return g; }
Segment frameSeg(size_t syms) { Segment g; g.syms = syms; return g; }

// The segments in order through the channel of loopbackEvmDb(): the first
// preamble is processed as a new lock, later ones as refreshes unless
// `reacquire` (a receiver that starts over at each preamble). EVM in dB over the
// data cells of all frames, pooled over `trials` bursts.
double streamEvmDb(int which, bool mmse, const std::vector<Segment>& segs,
                   double snr_db, size_t trials, bool reacquire = false) {
    const OFDMParams p = plainParams(which);
    const size_t N = p.fft_size, sym = p.symbolLength(), short_total = 10 * (N / 4);
    double err = 0.0, ref = 0.0;
    for (size_t t = 0; t < trials; ++t) {
        OFDMModulator txm(p);
        const size_t Nd = txm.dataSubcarriers();
        std::mt19937 rng(0xE7C30000u + static_cast<uint32_t>(which * 64 + t));
        ComplexBuf x;
        std::vector<ComplexBuf> sent(segs.size());
        std::vector<size_t> at(segs.size());
        for (size_t g = 0; g < segs.size(); ++g) {
            at[g] = x.size();
            if (segs[g].preamble) {
                const ComplexBuf pre = txm.generatePreamble(2);
                x.insert(x.end(), pre.begin(), pre.end());
                continue;
            }
            sent[g].resize(segs[g].syms * Nd);
            for (auto& c : sent[g])
                c = ComplexSample((rng() & 1u) ? 0.70710678f : -0.70710678f,
                                  (rng() & 2u) ? 0.70710678f : -0.70710678f);
            if (segs[g].beginTx) txm.beginFrame();
            ComplexBuf pay;
            txm.modulateSymbols(sent[g].data(), sent[g].size(), pay);
            x.insert(x.end(), pay.begin(), pay.end());
        }
        std::vector<std::complex<double>> y(x.size());
        for (size_t i = 0; i < x.size(); ++i) {
            std::complex<double> v(x[i]);
            if (i >= 2) v += std::complex<double>(0.2, -0.15) * std::complex<double>(x[i - 2]);
            y[i] = v * std::polar(1.0, 6.283185307179586 * 0.2 / static_cast<double>(N) *
                                        static_cast<double>(i));
        }
        double pw = 0.0;
        for (const auto& v : y) pw += std::norm(v);
        pw /= static_cast<double>(y.size());
        const double sg = std::sqrt(pw / std::pow(10.0, snr_db / 10.0) / 2.0);
        std::mt19937 nrng(0xE7D40000u + static_cast<uint32_t>(which * 64 + t));
        for (auto& v : y) v += noise01(nrng, sg);
        auto cut = [&](size_t from, size_t n) {
            ComplexBuf b;
            for (size_t i = from; i < from + n; ++i)
                b.emplace_back(ComplexSample(static_cast<float>(y[i].real()), static_cast<float>(y[i].imag())));
            return b;
        };

        auto rxm = std::make_unique<OFDMDemodulator>(p);
        auto arm = [&]() { if (mmse) rxm->enableMMSE(); rxm->enablePhaseTracker(); };
        arm();
        bool first = true;
        for (size_t g = 0; g < segs.size(); ++g) {
            if (segs[g].preamble) {
                if (reacquire && !first) { rxm = std::make_unique<OFDMDemodulator>(p); arm(); }
                const PreambleUse use = first || reacquire ? PreambleUse::Acquire : PreambleUse::Refresh;
                if (!rxm->processPreamble(cut(at[g] + short_total, 2 * sym), use, 2)) return 1000.0;
                first = false;
                continue;
            }
            if (segs[g].beginRx) rxm->beginFrame();
            rxm->setSymbolIndex(rxm->symbolIndex() + static_cast<uint32_t>(segs[g].skew));
            for (size_t s = 0; s < segs[g].syms; ++s) {
                ComplexBuf eq;
                if (!rxm->demodulate(cut(at[g] + s * sym, sym), eq) || eq.size() != Nd) return 1000.0;
                for (size_t i = 0; i < Nd; ++i) {
                    err += static_cast<double>(std::norm(eq[i] - sent[g][s * Nd + i]));
                    ref += static_cast<double>(std::norm(sent[g][s * Nd + i]));
                }
            }
        }
    }
    return 10.0 * std::log10(err / ref);
}

// The pilots of the transmitted symbols, read from the spectrum of each body
// (the modulator's own output, nothing from the receiver): the largest
// deviation, over all pilots of `syms` symbols, from the allocation's value
// times pilotPolarities(first_index + s), relative to the pilot's magnitude.
double pilotSpectrumError(const OFDMParams& p, const ComplexBuf& pay, size_t syms,
                          uint32_t first_index) {
    const SubcarrierAllocation a = computeAllocation(p);
    FFTEngine fft(p.fft_size);
    const size_t sym = p.symbolLength(), cp = p.cpLength();
    double worst = 0.0;
    for (size_t s = 0; s < syms; ++s) {
        ComplexBuf body(pay.begin() + static_cast<ptrdiff_t>(s * sym + cp),
                        pay.begin() + static_cast<ptrdiff_t>(s * sym + cp + p.fft_size));
        ComplexBuf spec;
        fft.forward(body, spec);
        // The inverse transform is scaled 1/N, so the forward one returns the cells.
        std::vector<float> sgn;
        pilotPolarities(a, first_index + static_cast<uint32_t>(s), sgn);
        for (size_t i = 0; i < a.pilotCount(); ++i) {
            const double pol = static_cast<double>(sgn[i]);
            const std::complex<double> want = std::complex<double>(a.pilot_values[i]) * pol;
            const std::complex<double> got(spec[a.pilot_indices[i]]);
            worst = std::max(worst, std::abs(got - want) / std::abs(want));
        }
    }
    return worst;
}

// EVM of the 24-symbol loopback (30 dB, eight bursts) measured on the tree
// before the pilot polarity existed, plans 0 to 3, Wiener off then on. The
// polarity moves the transmitted pilots and nothing else the estimators see
// (they divide it out), so the EVM does not get worse than these by more than
// 0.1 dB. The same noise falls on pilots of other signs, so the EVM of eight
// bursts varies by about that much either way (FFT 64 has four pilots: 0.116 dB
// better at plan 1 with the Wiener estimator, 0.014 dB worse at plan 1 without);
// the gate's lower side only catches a change too large to be that.
// Plan 1 with the filter on is the value with the filter built from the measured
// delay profile (-28.200 before it).
const double kEvmBefore[4][2] = {
    {-28.623, -28.858}, {-26.142, -28.828}, {-33.653, -33.653}, {-28.459, -28.876}};

int testPilotPolarity() {
    int bad = 0;
    auto gate = [&bad](bool ok) -> const char* { if (!ok) ++bad; return ok ? "OK" : "FAIL"; };

    // The sequence itself: of one pilot over 1023 symbols, and of the pilots
    // within one symbol, balanced, no long runs, and nothing at any lag of the
    // first 1023 indices correlating with itself; and two pilots' sequences
    // do not follow each other.
    {
        constexpr int P = 1023;
        auto at = [](int s, int k) { return pilotPolarity(static_cast<uint32_t>(s), static_cast<uint32_t>(k)); };
        int plus_min = P, plus_max = 0, longest = 0;
        double worst = 0.0, cross = 0.0;
        for (int k : {0, 1, 2, 17, 40}) {
            int plus = 0, run = 0;
            for (int s = 0; s < P; ++s) {
                plus += at(s, k) > 0;
                run = (s > 0 && at(s, k) == at(s - 1, k)) ? run + 1 : 1;
                longest = std::max(longest, run);
            }
            plus_min = std::min(plus_min, plus); plus_max = std::max(plus_max, plus);
            for (int lag = 1; lag < P / 2; ++lag) {
                long acc = 0;
                for (int s = 0; s + lag < P; ++s) acc += at(s, k) * at(s + lag, k);
                worst = std::max(worst, std::fabs(static_cast<double>(acc)) / static_cast<double>(P - lag));
            }
            long acc = 0;
            for (int s = 0; s < P; ++s) acc += at(s, k) * at(s, k + 1);
            cross = std::max(cross, std::fabs(static_cast<double>(acc)) / P);
        }
        int across = 0;
        for (int k = 0; k < P; ++k) across += at(5, k) > 0;
        const bool ok = plus_min > 460 && plus_max < 563 && longest <= 16 && worst < 0.15 &&
                        cross < 0.15 && across > 460 && across < 563;
        std::printf("  sequences of 5 pilots over %d symbols: %d to %d of +1, longest run %d, largest autocorrelation %.3f, "
                    "largest correlation of neighboring pilots %.3f; %d of %d pilots +1 in symbol 5  %s\n",
                    P, plus_min, plus_max, longest, worst, cross, across, P, gate(ok));
    }

    // The steady pilots: every pilot with a signed subcarrier index within one of
    // the carrier's own 0 (the signed index from the FFT bin, not from the run
    // table) transmits +1 in all 64 symbols, and every other pilot follows
    // pilotPolarity(s, k). Plans 0 to 2 and 4 have a DC null with a pilot on each
    // side (two steady pilots); a one-sided band that starts at index 1 has one; a
    // layout with its null at index -60 (pilots at -61 and -59) has none.
    {
        struct Lay { const char* name; OFDMParams p; size_t want; };
        std::vector<Lay> lays;
        for (int w : {0, 1, 2, 4}) lays.push_back({"plain plan", plainParams(w), 2});
        {
            OFDMParams p; p.fft_size = 256; p.sample_rate = 8000; p.cp_samples = 32;
            CarrierRun r; r.first_freq = 1; r.count = 38;
            p.explicit_runs = {r};
            lays.push_back({"one-sided from index 1", p, 1});
            CarrierRun a; a.first_freq = -98; a.count = 38;
            CarrierRun b; b.first_freq = -59; b.count = 38;
            p.explicit_runs = {a, b};
            lays.push_back({"null at index -60", p, 0});
        }
        bool ok = true;
        size_t li = 0;
        for (const Lay& l : lays) {
            const SubcarrierAllocation a = computeAllocation(l.p);
            const int N = static_cast<int>(l.p.fft_size);
            size_t steady = 0;
            bool mine = true;
            std::vector<float> sg;
            for (size_t k = 0; k < a.pilotCount(); ++k) {
                const int bin = static_cast<int>(a.pilot_indices[k]);
                const int f = bin >= N / 2 ? bin - N : bin;
                const bool st = f >= -1 && f <= 1;
                steady += st;
                for (uint32_t s = 0; s < 64; ++s) {
                    pilotPolarities(a, s, sg);
                    const float want = st ? 1.0f : static_cast<float>(pilotPolarity(s, static_cast<uint32_t>(k)));
                    mine = mine && sg.size() == a.pilotCount() && sg[k] == want;
                }
            }
            const bool lay_ok = mine && steady == l.want;
            ok = ok && lay_ok;
            std::printf("  %s %zu: %zu steady pilots (want %zu), every pilot's sign as stated in 64 symbols  %s\n",
                        l.name, li++, steady, l.want, lay_ok ? "OK" : "FAIL");
        }
        gate(ok);
    }

    // The modulator writes it: pilots per symbol from the output spectrum, and
    // the index restarts at beginFrame(), at a preamble, and at reset().
    for (int w : {0, 1, 2, 4}) {
        const OFDMParams p = plainParams(w);
        OFDMModulator txm(p);
        const size_t Nd = txm.dataSubcarriers();
        ComplexBuf cells(64 * Nd, ComplexSample(0.70710678f, 0.70710678f));
        ComplexBuf a, b, c, d;
        txm.modulateSymbols(cells.data(), cells.size(), a);                  // symbols 0..63
        txm.beginFrame();
        txm.modulateSymbols(cells.data(), 5 * Nd, b);                        // 0..4 again
        txm.generatePreamble(2);
        txm.modulateSymbols(cells.data(), 5 * Nd, c);                        // 0..4 after a preamble
        txm.modulateSymbols(cells.data(), 5 * Nd, d);                        // 5..9, nothing restarted it
        const double ea = pilotSpectrumError(p, a, 64, 0);
        const double eb = pilotSpectrumError(p, b, 5, 0);
        const double ec = pilotSpectrumError(p, c, 5, 0);
        const double ed = pilotSpectrumError(p, d, 5, 5);
        const bool ok = ea < 1e-4 && eb < 1e-4 && ec < 1e-4 && ed < 1e-4 && txm.symbolIndex() == 10;
        std::printf("  plan %d transmitted pilots against the sequence: 64 symbols %.1e, after beginFrame %.1e, "
                    "after a preamble %.1e, continuing %.1e, next index %u  %s\n",
                    w, ea, eb, ec, ed, txm.symbolIndex(), gate(ok));
    }

    // Loopback at 30 dB against the tree before the sequence.
    for (int w : {0, 1, 2, 3}) {
        for (int m = 0; m < 2; ++m) {
            const double evm = loopbackEvmDb(w, m != 0, 24, 30.0, 8, 0);
            const double before = kEvmBefore[w][m];
            std::printf("  plan %d mmse %d: EVM %.3f dB (before the sequence %.3f, change %+.3f)  %s\n",
                        w, m, evm, before, evm - before, gate(evm <= before + 0.1 && evm >= before - 0.3));
        }
    }

    // A receiver whose index is off by one fails; about half the symbols then
    // have the wrong polarity, which turns the channel estimate over.
    for (int w : {0, 1, 2, 3}) {
        const double evm = loopbackEvmDb(w, true, 24, 30.0, 4, 1);
        std::printf("  plan %d receiver one symbol off: EVM %.2f dB  %s\n", w, evm, gate(evm > -10.0));
    }

    // Both ends agree after a refresh, a re-acquisition, and frames sent
    // without a preamble between them; and a receiver that does not restart at
    // a frame start (while the transmitter does) is out of step.
    {
        const std::vector<Segment> refresh = {preambleSeg(), frameSeg(7), preambleSeg(), frameSeg(9),
                                              preambleSeg(), frameSeg(5)};
        const std::vector<Segment> frames = {preambleSeg(), frameSeg(7), frameSeg(9), frameSeg(5)};
        std::vector<Segment> lost = frames;
        for (size_t g = 2; g < lost.size(); ++g) lost[g].beginRx = false;   // the receiver counts on
        for (int w : {0, 1, 3}) {
            const double er = streamEvmDb(w, true, refresh, 30.0, 4);
            const double ea = streamEvmDb(w, true, refresh, 30.0, 4, true);
            const double ef = streamEvmDb(w, true, frames, 30.0, 4);
            const double el = streamEvmDb(w, true, lost, 30.0, 4);
            const bool ok = er < -22.0 && ea < -22.0 && ef < -22.0 && el > -10.0;
            std::printf("  plan %d: refreshes %.2f dB, re-acquisitions %.2f dB, frames without preamble %.2f dB, "
                        "receiver not restarting at frames %.2f dB  %s\n", w, er, ea, ef, el, gate(ok));
        }
    }
    return bad;
}

// ---- A symbol with a known discontinuity ------------------------------------
// A burst of QPSK symbols behind a K = 2 preamble through a channel that adds
// an echo (0.35 at 2 samples, with a phase) from the middle of symbol J's body
// on: the channel changes at a known instant and the symbol that holds it has
// pilots that belong to neither channel. EVM per symbol, in dB, of the
// equalized cells against what was sent. `mark` calls markDiscontinuity()
// before symbol J.
struct DiscRun {
    std::vector<double> evm;     // per symbol
    float nv_marked = 0.f;       // discontinuityNoiseVariance() after symbol J
    float nv_after = 0.f;        // ... after symbol J + 1
};

DiscRun discontinuityRun(int which, bool mmse, size_t syms, size_t J, bool mark, double snr_db) {
    const OFDMParams p = plainParams(which);
    const size_t N = p.fft_size, sym = p.symbolLength(), short_total = 10 * (N / 4);
    OFDMModulator txm(p);
    const size_t Nd = txm.dataSubcarriers();
    std::mt19937 rng(0xD15C0000u + static_cast<uint32_t>(which));
    ComplexBuf cells(syms * Nd);
    for (auto& c : cells)
        c = ComplexSample((rng() & 1u) ? 0.70710678f : -0.70710678f,
                          (rng() & 2u) ? 0.70710678f : -0.70710678f);
    const ComplexBuf pre = txm.generatePreamble(2);
    ComplexBuf pay;
    txm.modulateSymbols(cells.data(), cells.size(), pay);

    std::vector<std::complex<double>> x;
    for (const auto& v : pre) x.emplace_back(v);
    for (const auto& v : pay) x.emplace_back(v);
    const size_t step_at = pre.size() + J * sym + p.cpLength() + N / 2;
    std::vector<std::complex<double>> y(x.size());
    for (size_t i = 0; i < x.size(); ++i) {
        y[i] = x[i];
        if (i >= step_at && i >= 2) y[i] += std::complex<double>(0.25, 0.25) * x[i - 2];
    }
    double pw = 0.0;
    for (const auto& v : y) pw += std::norm(v);
    pw /= static_cast<double>(y.size());
    const double sg = std::sqrt(pw / std::pow(10.0, snr_db / 10.0) / 2.0);
    std::mt19937 nrng(0xD15D0000u + static_cast<uint32_t>(which));
    for (auto& v : y) v += noise01(nrng, sg);

    DiscRun out;
    OFDMDemodulator rxm(p);
    if (mmse) rxm.enableMMSE();
    rxm.enablePhaseTracker();
    ComplexBuf longs;
    for (size_t i = short_total; i < short_total + 2 * sym; ++i)
        longs.emplace_back(ComplexSample(static_cast<float>(y[i].real()), static_cast<float>(y[i].imag())));
    if (!rxm.processPreamble(longs)) { out.evm.assign(syms, 1000.0); return out; }
    const size_t base = pre.size();
    for (size_t s = 0; s < syms; ++s) {
        ComplexBuf one;
        for (size_t i = 0; i < sym; ++i)
            one.emplace_back(ComplexSample(static_cast<float>(y[base + s * sym + i].real()),
                                           static_cast<float>(y[base + s * sym + i].imag())));
        if (mark && s == J) rxm.markDiscontinuity();
        ComplexBuf eq;
        if (!rxm.demodulate(one, eq) || eq.size() != Nd) { out.evm.assign(syms, 1000.0); return out; }
        if (s == J) out.nv_marked = rxm.discontinuityNoiseVariance();
        if (s == J + 1) out.nv_after = rxm.discontinuityNoiseVariance();
        double err = 0.0, ref = 0.0;
        for (size_t i = 0; i < Nd; ++i) {
            err += static_cast<double>(std::norm(eq[i] - cells[s * Nd + i]));
            ref += static_cast<double>(std::norm(cells[s * Nd + i]));
        }
        out.evm.push_back(10.0 * std::log10(std::max(err / ref, 1e-12)));
    }
    return out;
}

int testDiscontinuity() {
    int bad = 0;
    auto gate = [&bad](bool ok) -> const char* { if (!ok) ++bad; return ok ? "OK" : "FAIL"; };
    constexpr size_t kSyms = 24, kJ = 6;
    for (int w : {0, 2, 4}) {
        for (int m = 0; m < 2; ++m) {
            const DiscRun a = discontinuityRun(w, m != 0, kSyms, kJ, false, 40.0);
            const DiscRun b = discontinuityRun(w, m != 0, kSyms, kJ, true, 40.0);
            // Before the symbol nothing differs; the symbols after it settle at
            // once marked and over many symbols unmarked.
            double before = 0.0;
            for (size_t s = 0; s < kJ; ++s) before = std::max(before, std::fabs(a.evm[s] - b.evm[s]));
            auto mean = [](const DiscRun& r, size_t lo, size_t hi) {
                double acc = 0.0;
                for (size_t s = lo; s < hi; ++s) acc += r.evm[s];
                return acc / static_cast<double>(hi - lo);
            };
            const double clean = mean(b, 1, kJ);                      // the channel before the step
            const double next_a = mean(a, kJ + 1, kJ + 4);
            const double next_b = mean(b, kJ + 1, kJ + 4);
            const double late_b = mean(b, kJ + 8, kSyms);
            // The echo is part of the channel from the step on, and a pilot
            // grid follows it only so well (the floor after the step is above
            // the one before: 1.6 to 8.5 dB on these plans). The check is how fast
            // the estimate gets there: measured, the marked symbols 7 to 9 sit
            // within 1 dB of the settled level and 5.4 to 17.6 dB below the
            // unmarked ones.
            const bool ok = before == 0.0 && b.nv_marked > 0.0f && b.nv_after == 0.0f && a.nv_marked == 0.0f &&
                            next_b < next_a - 4.0 && next_b < late_b + 3.0;
            std::printf("  plan %d mmse %d: EVM before %.1f dB; after the step, symbols %zu to %zu: marked %.1f dB, "
                        "unmarked %.1f dB; from %zu on, marked %.1f dB; discontinuity noise %.3g then %.3g; "
                        "symbols before the mark differ by %.1g dB  %s\n",
                        w, m, clean, kJ + 1, kJ + 3, next_b, next_a, kJ + 8, late_b,
                        static_cast<double>(b.nv_marked), static_cast<double>(b.nv_after), before, gate(ok));
        }
    }
    return bad;
}

// ---- A slow steady rotation of the carrier ----------------------------------
// A burst of QPSK symbols behind a K = 2 preamble whose carrier turns by a
// steady `rad_per_symbol` (a clock or oscillator offset of a few hundredths
// of a hertz), in noise. The offset is inside the preamble's own noise (its
// dead zone), so the receiver does not measure it there, and the phase
// tracker is off, as in the engine without AFC. EVM in dB of the equalized
// cells against what was sent, over the symbols from `from` on, with the
// Wiener estimator forced.
double rotationEvmDb(int which, size_t syms, size_t from, double rad_per_symbol, double snr_db,
                     uint32_t seed) {
    const OFDMParams p = plainParams(which);
    const size_t N = p.fft_size, sym = p.symbolLength(), short_total = 10 * (N / 4);
    OFDMModulator txm(p);
    const size_t Nd = txm.dataSubcarriers();
    std::mt19937 rng(0x2071000u + seed);
    ComplexBuf cells(syms * Nd);
    for (auto& c : cells)
        c = ComplexSample((rng() & 1u) ? 0.70710678f : -0.70710678f,
                          (rng() & 2u) ? 0.70710678f : -0.70710678f);
    const ComplexBuf pre = txm.generatePreamble(2);
    ComplexBuf pay;
    txm.modulateSymbols(cells.data(), cells.size(), pay);

    std::vector<std::complex<double>> y;
    for (const auto& v : pre) y.emplace_back(v);
    for (const auto& v : pay) y.emplace_back(v);
    const double per_sample = rad_per_symbol / static_cast<double>(sym);
    for (size_t i = 0; i < y.size(); ++i) y[i] *= std::polar(1.0, per_sample * static_cast<double>(i));
    double pw = 0.0;
    for (const auto& v : y) pw += std::norm(v);
    pw /= static_cast<double>(y.size());
    const double sg = std::sqrt(pw / std::pow(10.0, snr_db / 10.0) / 2.0);
    std::mt19937 nrng(0x2072000u + seed);
    for (auto& v : y) v += noise01(nrng, sg);

    OFDMDemodulator rxm(p);
    rxm.enableMMSE();
    rxm.setWienerAutoSelect(false);
    ComplexBuf longs;
    for (size_t i = short_total; i < short_total + 2 * sym; ++i)
        longs.emplace_back(ComplexSample(static_cast<float>(y[i].real()), static_cast<float>(y[i].imag())));
    if (!rxm.processPreamble(longs)) return 1000.0;
    double err = 0.0, ref = 0.0;
    const size_t base = pre.size();
    for (size_t s = 0; s < syms; ++s) {
        ComplexBuf one;
        for (size_t i = 0; i < sym; ++i)
            one.emplace_back(ComplexSample(static_cast<float>(y[base + s * sym + i].real()),
                                           static_cast<float>(y[base + s * sym + i].imag())));
        ComplexBuf eq;
        if (!rxm.demodulate(one, eq) || eq.size() != Nd) return 1000.0;
        if (s < from) continue;
        for (size_t i = 0; i < Nd; ++i) {
            err += static_cast<double>(std::norm(eq[i] - cells[s * Nd + i]));
            ref += static_cast<double>(std::norm(cells[s * Nd + i]));
        }
    }
    return 10.0 * std::log10(std::max(err / ref, 1e-12));
}

// Gates. With a steady rotation of 0.003, 0.005, and 0.008 rad per symbol the
// EVM may be at most 0.5 dB above the EVM of the same burst without rotation.
// Measured at 30 dB on plans 0, 2, and 4 (160 symbols, the last 120 scored):
// with the steady reading +0.03 to +0.25 dB; without it (the estimator's
// smoothing alone) +1.09 to +1.13 dB on plan 0, +1.24, +2.68, and +0.06 on
// plan 2, and +0.41, +1.14, and +0.45 on plan 4, so six of nine cells fail.
// Without rotation the steady reading must not engage or cost anything: from
// 0 to 15 dB the EVM stays at most 0.6 dB above the noise level (worst row
// +0.364 dB, plan 4 at 0 dB; plan 2 sits 4.4 to 4.6 dB below it), and every
// row is the same to three decimals as without the reading.
int testSteadyRotation() {
    int bad = 0;
    auto gate = [&bad](bool ok) -> const char* { if (!ok) ++bad; return ok ? "OK" : "FAIL"; };
    for (int w : {0, 2, 4}) {
        for (double rot : {0.003, 0.005, 0.008}) {
            const double e0 = rotationEvmDb(w, 160, 40, 0.0, 30.0, 1);
            const double e1 = rotationEvmDb(w, 160, 40, rot, 30.0, 1);
            std::printf("  plan %d: rotation %.3f rad per symbol: EVM %.2f dB against %.2f dB without  (%+.2f)  %s\n",
                        w, rot, e1, e0, e1 - e0, gate(e1 < 0.0 && e1 - e0 <= 0.5));
        }
    }
    for (int w : {0, 2, 4}) {
        for (double snr : {0.0, 5.0, 10.0, 15.0}) {
            const double e0 = rotationEvmDb(w, 160, 40, 0.0, snr, 1);
            std::printf("  plan %d: %.0f dB, no rotation: EVM %.3f dB (%+.3f from the noise level)  %s\n",
                        w, snr, e0, e0 + snr, gate(e0 + snr <= 0.6));
        }
    }
    return bad;
}

// ---- A steady rotation, a drift retune, and the preamble refresh after it ----
// The stream of the test above, as a receiver with a drift follower sees it:
// 160 symbols behind a preamble, a second preamble, 60 more symbols. The
// carrier turns by a steady `rad_per_symbol` throughout. At the second preamble
// the receiver removes the offset it measures there from every sample that
// follows (a retune of CarrierRx::retuneForDrift, here exact), tells the
// demodulator when `tell` is set, and refreshes the estimate. EVM in dB over the
// first `scored` symbols after the refresh.
double retuneEvmDb(int which, double rad_per_symbol, bool tell, double snr_db, size_t scored,
                   uint32_t seed) {
    const OFDMParams p = plainParams(which);
    const size_t N = p.fft_size, sym = p.symbolLength(), short_total = 10 * (N / 4);
    const size_t F1 = 160, F2 = 60;
    OFDMModulator txm(p);
    const size_t Nd = txm.dataSubcarriers();
    std::mt19937 rng(0x2081000u + seed);
    auto makeCells = [&](size_t syms) {
        ComplexBuf c(syms * Nd);
        for (auto& v : c)
            v = ComplexSample((rng() & 1u) ? 0.70710678f : -0.70710678f,
                              (rng() & 2u) ? 0.70710678f : -0.70710678f);
        return c;
    };
    const ComplexBuf c1 = makeCells(F1), c2 = makeCells(F2);
    const ComplexBuf pre = txm.generatePreamble(2);
    ComplexBuf x = pre, pay;
    txm.beginFrame();
    txm.modulateSymbols(c1.data(), c1.size(), pay);
    x.insert(x.end(), pay.begin(), pay.end());
    const size_t at2 = x.size();
    x.insert(x.end(), pre.begin(), pre.end());
    pay.clear();
    txm.beginFrame();
    txm.modulateSymbols(c2.data(), c2.size(), pay);
    x.insert(x.end(), pay.begin(), pay.end());

    const double per_sample = rad_per_symbol / static_cast<double>(sym);
    std::vector<std::complex<double>> y(x.size());
    double pw = 0.0;
    for (size_t i = 0; i < x.size(); ++i) {
        y[i] = std::complex<double>(x[i]) * std::polar(1.0, per_sample * static_cast<double>(i));
        pw += std::norm(y[i]);
    }
    pw /= static_cast<double>(y.size());
    const double sg = std::sqrt(pw / std::pow(10.0, snr_db / 10.0) / 2.0);
    std::mt19937 nrng(0x2082000u + seed);
    for (auto& v : y) v += noise01(nrng, sg);
    // The retune: from the second preamble on the carrier is turned back.
    for (size_t i = at2; i < y.size(); ++i)
        y[i] *= std::polar(1.0, -per_sample * static_cast<double>(i - at2));
    auto cut = [&](size_t from, size_t n) {
        ComplexBuf b;
        for (size_t i = from; i < from + n; ++i)
            b.emplace_back(ComplexSample(static_cast<float>(y[i].real()), static_cast<float>(y[i].imag())));
        return b;
    };

    OFDMDemodulator rxm(p);
    rxm.enableMMSE();
    rxm.setWienerAutoSelect(false);
    if (!rxm.processPreamble(cut(short_total, 2 * sym), PreambleUse::Acquire, 2)) return 1000.0;
    rxm.beginFrame();
    ComplexBuf eq;
    for (size_t s = 0; s < F1; ++s)
        if (!rxm.demodulate(cut(pre.size() + s * sym, sym), eq) || eq.size() != Nd) return 1000.0;
    if (tell) rxm.notifyRetune(-per_sample * static_cast<double>(p.sample_rate) / 6.283185307179586);
    if (!rxm.processPreamble(cut(at2 + short_total, 2 * sym), PreambleUse::Refresh, 2)) return 1000.0;
    rxm.beginFrame();
    double err = 0.0, ref = 0.0;
    for (size_t s = 0; s < scored; ++s) {
        if (!rxm.demodulate(cut(at2 + pre.size() + s * sym, sym), eq) || eq.size() != Nd) return 1000.0;
        for (size_t i = 0; i < Nd; ++i) {
            err += static_cast<double>(std::norm(eq[i] - c2[s * Nd + i]));
            ref += static_cast<double>(std::norm(c2[s * Nd + i]));
        }
    }
    return 10.0 * std::log10(std::max(err / ref, 1e-12));
}

// Gates: at 30 dB with a steady rotation of 0.003, 0.005, and 0.008 rad per
// symbol removed by a retune at the second preamble, the first 20 symbols after
// the refresh, the mean over eight streams. Told of the retune the demodulator
// must score no worse than when it is not (at most 0.1 dB above it), and at
// 0.008 rad per symbol at least 0.25 dB better over the three plans. One stream
// says little: over 24 of them the gain at 0.008 is -0.1 to 1.3 dB on plan 0,
// -0.4 to 2.8 on plan 2, and -0.3 to 1.4 on plan 4, with means of 0.38, 0.56, and
// 0.79. The sums are cleared, not turned by the step: turning them brought plans
// 2 and 4 to their no-rotation EVM at once but cost plan 0 3 dB against not
// telling it (its sum does not follow the step).
int testRetuneAfterRotation() {
    int bad = 0;
    auto gate = [&bad](bool ok) -> const char* { if (!ok) ++bad; return ok ? "OK" : "FAIL"; };
    constexpr uint32_t kStreams = 8;
    double gain = 0.0;
    for (int w : {0, 2, 4}) {
        double e0 = 0.0;
        for (uint32_t s = 1; s <= kStreams; ++s) e0 += retuneEvmDb(w, 0.0, false, 30.0, 20, s) / kStreams;
        for (double rot : {0.003, 0.005, 0.008}) {
            double e_told = 0.0, e_not = 0.0;
            for (uint32_t s = 1; s <= kStreams; ++s) {
                e_told += retuneEvmDb(w, rot, true, 30.0, 20, s) / kStreams;
                e_not += retuneEvmDb(w, rot, false, 30.0, 20, s) / kStreams;
            }
            if (rot >= 0.008) gain += (e_not - e_told) / 3.0;
            std::printf("  plan %d: rotation %.3f rad per symbol retuned away: EVM %.2f dB told, %.2f dB not told, %.2f dB without rotation  %s\n",
                        w, rot, e_told, e_not, e0, gate(e_told <= e_not + 0.1));
        }
    }
    std::printf("  told of 0.008 rad per symbol, better by %.2f dB over the three plans  %s\n", gain, gate(gain >= 0.25));
    return bad;
}

} // anonymous

// =========================================================================
// Stage E: Full TX→RX with LDPC + OFDM, measure clean-channel BER
// (mirrors integration_test::runCycle but with intermediate diagnostics)
// =========================================================================
struct StageEResult {
    int bit_errors;
    int unsat_pre_decode;   // unsatisfied parity checks BEFORE LDPC decode
    float noise_var_estimate;
    bool decoder_converged;
};

StageEResult testFullChain(Modulation mod, FECRate fec, uint16_t fft, uint32_t sr) {
    StageEResult r{0, 0, 0.f, false};

    OFDMParams p;
    p.fft_size = fft;
    p.modulation = mod;
    p.sample_rate = sr;
    p.cyclic_prefix = CyclicPrefix::CP_1_8;

    LDPCEncoder enc(fec, LDPCBlockSize::Short);
    LDPCDecoder dec(fec, LDPCBlockSize::Short, 50);
    BitInterleaver inter(enc.codewordBits());
    OFDMModulator txm(p);
    OFDMDemodulator rxm(p);

    std::mt19937 rng(0x500 ^ static_cast<uint32_t>(mod) ^ static_cast<uint32_t>(fec));
    std::vector<uint8_t> info((enc.infoBits() + 7) / 8, 0);
    for (auto& b : info) b = static_cast<uint8_t>(rng() & 0xFF);
    std::vector<uint8_t> cw((enc.codewordBits() + 7) / 8, 0);
    enc.encode(info.data(), cw.data());
    std::vector<uint8_t> ileaved(cw.size(), 0);
    inter.interleave(cw.data(), ileaved.data());

    ComplexBuf preamble = txm.generatePreamble();
    ComplexBuf payload;
    txm.modulateBits(ileaved.data(), enc.codewordBits(), payload);

    // Process preamble
    size_t short_total = 10 * (fft / 4);
    size_t sym_len = p.symbolLength();
    ComplexBuf long_syms(preamble.begin() + static_cast<ptrdiff_t>(short_total),
                          preamble.begin() + static_cast<ptrdiff_t>(short_total) + 2 * sym_len);
    rxm.processPreamble(long_syms);
    r.noise_var_estimate = rxm.noiseVariance();

    // Demod payload
    size_t bits_per_ofdm = txm.bitsPerOFDMSymbol();
    size_t syms_per_cw = (enc.codewordBits() + bits_per_ofdm - 1) / bits_per_ofdm;
    std::vector<float> all_llrs;
    for (size_t s = 0; s < syms_per_cw; ++s) {
        size_t off = s * sym_len;
        if (off + sym_len > payload.size()) break;
        ComplexBuf one(payload.begin() + static_cast<ptrdiff_t>(off),
                        payload.begin() + static_cast<ptrdiff_t>(off + sym_len));
        std::vector<float> llrs;
        rxm.demodulateSoft(one, llrs, r.noise_var_estimate);
        all_llrs.insert(all_llrs.end(), llrs.begin(), llrs.end());
    }
    all_llrs.resize(enc.codewordBits(), 0.f);

    std::vector<float> deint(all_llrs.size());
    inter.deinterleave(all_llrs.data(), deint.data());

    // Pre-decode hard decisions: how many bits already mismatch the original codeword?
    std::vector<uint8_t> hard((enc.codewordBits() + 7) / 8, 0);
    for (size_t i = 0; i < enc.codewordBits(); ++i) {
        setBit(hard.data(), i, deint[i] < 0.f);
    }
    int pre_bit_errs = 0;
    for (size_t i = 0; i < enc.codewordBits(); ++i) {
        if (getBit(hard.data(), i) != getBit(cw.data(), i)) ++pre_bit_errs;
    }
    r.unsat_pre_decode = pre_bit_errs;

    // Decode
    std::vector<uint8_t> out((enc.infoBits() + 7) / 8, 0);
    auto dr = dec.decode(deint.data(), out.data());
    r.decoder_converged = dr.converged;
    for (size_t i = 0; i < enc.infoBits(); ++i) {
        if (getBit(info.data(), i) != getBit(out.data(), i)) ++r.bit_errors;
    }
    return r;
}

int main() {
    int failures = 0;
    auto gate = [&failures](bool ok) -> const char* {
        if (!ok) ++failures;
        return ok ? "OK" : "FAIL";
    };

    if (std::getenv("GW_CAPTURE")) {
        for (int w = 0; w < 4; ++w)
            for (int m = 0; m < 2; ++m) {
                const K2Digest d = k2Digest(w, m != 0);
                std::printf("CAP %d %d pre_len %zu pre %016llx est %016llx sym %016llx snr %.9g nvar %.9g cfo %.9g\n",
                            w, m, d.pre_len, (unsigned long long)d.pre_hash,
                            (unsigned long long)d.est_hash, (unsigned long long)d.sym_hash,
                            (double)d.snr, (double)d.nvar, (double)d.cfo_hz);
            }
        return 0;
    }

    std::printf("=== A: interleaver round-trip ===\n");
    for (size_t b : {64u, 270u, 540u, 1080u, 2160u, 2700u}) {
        int e = testInterleaver(b);
        std::printf("  %5zu bits: %d errors  %s\n", b, e, gate(e == 0));
    }

    std::printf("\n=== B: symbol mapper hard round-trip ===\n");
    for (auto m : {Modulation::BPSK, Modulation::QPSK, Modulation::QAM16,
                    Modulation::QAM64, Modulation::QAM256}) {
        int e = testHardMapper(m, 2160);
        std::printf("  %-7s: %d errors  %s\n", modulationName(m), e,
                    gate(e == 0));
    }

    std::printf("\n=== C: symbol mapper soft → hard round-trip ===\n");
    for (auto m : {Modulation::BPSK, Modulation::QPSK, Modulation::QAM16,
                    Modulation::QAM64, Modulation::QAM256}) {
        int e = testSoftMapper(m, 2160);
        std::printf("  %-7s: %d errors  %s\n", modulationName(m), e,
                    gate(e == 0));
    }

    std::printf("\n=== D: OFDM mod → demod round-trip ===\n");
    for (auto m : {Modulation::BPSK, Modulation::QPSK, Modulation::QAM16,
                    Modulation::QAM64, Modulation::QAM256}) {
        int e = testOFDM(m, 256, 48000, 64);
        // e < 0 is a setup sentinel (allocation empty, preamble too short,
        // processPreamble refused). Those used to print "FAIL" and exit 0.
        std::printf("  %-7s FFT=256: %d errors  %s\n", modulationName(m), e,
                    gate(e == 0));
    }

    std::printf("\n=== E: full chain (FEC + interleave + OFDM) ===\n");
    // Rates chosen to cover every Short codeword length — 2160 (1/4, 1/2,
    // 3/4), 2250 (2/5), 2430 (8/9), 2700 (9/10) — because a codeword whose
    // length is not a multiple of the constellation's bits per symbol ends
    // in a PARTIAL symbol, and that is a path of its own.
    Modulation mods[] = { Modulation::BPSK, Modulation::QPSK, Modulation::QAM16,
                           Modulation::QAM64, Modulation::QAM256 };
    FECRate fecs[] = { FECRate::Rate_1_4, FECRate::Rate_2_5, FECRate::Rate_1_2,
                        FECRate::Rate_3_4, FECRate::Rate_8_9, FECRate::Rate_9_10 };
    long pre_decode_total = 0;
    long codeword_bits_total = 0;
    for (auto m : mods) {
        for (auto f : fecs) {
            auto rs = testFullChain(m, f, 256, 48000);
            pre_decode_total    += rs.unsat_pre_decode;
            const size_t n = LDPCEncoder(f, LDPCBlockSize::Short).codewordBits();
            codeword_bits_total += static_cast<long>(n);
            // The channel is noiseless, so the hard decisions BEFORE the
            // decoder must already equal the transmitted codeword, bit for
            // bit. A per-cell count of zero is the only defensible gate: a
            // decoder that repairs a few wrong bits on a perfect channel is
            // spending margin the channel never took, and the cells where
            // that happens are exactly where something in the chain is
            // mishandling bits (this gate used to tolerate 8 such errors
            // over the matrix and so missed that the mapper dropped the
            // last n mod bps bits of every such codeword).
            std::printf("  %-7s / %-5s (n=%zu, n %% bps=%zu): pre-decode err=%d  "
                        "post-decode err=%d  noise_var=%.2e  conv=%d  %s\n",
                        modulationName(m), fecRateName(f), n,
                        n % bitsPerSymbol(m), rs.unsat_pre_decode, rs.bit_errors,
                        static_cast<double>(rs.noise_var_estimate),
                        rs.decoder_converged ? 1 : 0,
                        gate(rs.bit_errors == 0 && rs.unsat_pre_decode == 0));
        }
    }
    std::printf("\n  pre-decode hard errors over the whole matrix: %ld in %ld "
                "codeword bits\n", pre_decode_total, codeword_bits_total);

    std::printf("\n=== F: K = 2 preamble and receiver equal the committed code ===\n");
    failures += testK2Equivalence();
    std::printf("\n=== G: K long symbols: channel estimate, offset, refusals ===\n");
    failures += testKGain();
    std::printf("\n=== H: wide carrier-offset estimate with K long symbols ===\n");
    failures += testWideCfoWithK();
    std::printf("\n=== J: covered preamble body ===\n");
    failures += testCoveredBody();
    std::printf("\n=== K: widened refresh after a window realignment ===\n");
    failures += testWidenNextRefresh();
    std::printf("\n=== L: gain moving across the long block ===\n");
    failures += testGainRamp();
    std::printf("\n=== I: preamble search ===\n");
    failures += testPreambleSearch();
    std::printf("\n=== M: pilot polarity ===\n");
    failures += testPilotPolarity();
    std::printf("\n=== N: a symbol with a known discontinuity ===\n");
    failures += testDiscontinuity();
    std::printf("\n=== O: a slow steady rotation of the carrier ===\n");
    failures += testSteadyRotation();
    std::printf("\n=== P: a drift retune after a steady rotation ===\n");
    failures += testRetuneAfterRotation();

    std::printf("\n=== ofdm_chain_test: %d failing checks ===\n", failures);
    return failures == 0 ? 0 : 1;
}
