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
    for (auto& v : y) v += std::complex<double>(sg * gauss01(rng), sg * gauss01(rng));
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
const K2Pin kK2Pins[] = {
    {0, 0, 1216, 0x55fd6841eed29d49ull, 0xcb0d5441dc522ec5ull, 0xc5f3be2355353765ull, 14.2109756f, 0.0379115455f, 38.4549179f},
    {0, 1, 1216, 0x55fd6841eed29d49ull, 0xcb0d5441dc522ec5ull, 0xc4af0f464e549626ull, 14.2109756f, 0.0379115455f, 38.4549179f},
    {1, 0, 304,  0x4686708670f69d8dull, 0xdeb66b0237e5e6e7ull, 0x6d1301136801fd08ull, 13.6183052f, 0.04449917f,   37.7547188f},
    {1, 1, 304,  0x4686708670f69d8dull, 0xdeb66b0237e5e6e7ull, 0xc936f7ec7ee25580ull, 13.6183052f, 0.04449917f,   37.7547188f},
    {2, 0, 1216, 0x80ff3f4dd602aba1ull, 0x9a80d9ab0d6a098dull, 0x21e186bdb15e1cfdull, 19.0912437f, 0.015584155f,  6.27195024f},
    {2, 1, 1216, 0x80ff3f4dd602aba1ull, 0x9a80d9ab0d6a098dull, 0xb1395e9618c6c915ull, 19.0912437f, 0.015584155f,  6.27195024f},
    {3, 0, 608,  0x691ee8321b347fffull, 0x5fe072e9d01d2852ull, 0x09cb0d3c9e5ec082ull, 14.3728476f, 0.0487605557f, 37.5705795f},
    {3, 1, 608,  0x691ee8321b347fffull, 0x5fe072e9d01d2852ull, 0x44f7181346077930ull, 14.3728476f, 0.0487605557f, 37.5705795f},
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
                    std::complex<double>(sg * gauss01(rng), sg * gauss01(rng));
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

// ---- LongBlockDetector -----------------------------------------------------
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
            std::complex<double>(sg * gauss01(rng), sg * gauss01(rng));
        x.emplace_back(static_cast<float>(u.real()), static_cast<float>(u.imag()));
        ++i;
    };
    for (const auto& v : pre) push(v);
    for (const auto& v : pay) push(v);
    return x;
}

int testLongBlockDetector() {
    int bad = 0;
    const double kS48 = -4.37;   // through-receiver 1 % loss point of mode 48, dB

    // 1. Noiseless block: exact offset, statistic = K x n_data, zero phase.
    for (size_t K : {size_t(2), size_t(8), size_t(16)}) {
        const OFDMParams p = plainParams(1);
        LongBlockDetector det(p);
        const ComplexBuf x = makeStream(p, K, 0, 300.0, 0.0, 5);
        const size_t d0 = 10 * (p.fft_size / 4) + p.cpLength();
        LongBlockStat st;
        const bool found = det.search(x, d0 - 5, d0 + 5, K, st);
        const double want = static_cast<double>(K * det.dataBinCount());
        const double rel = std::fabs(st.stat - want) / want;
        const bool ok = found && st.offset == 5 && rel < 1e-6 &&
                        std::fabs(st.best_phase) < 1e-9;
        std::printf("  noiseless FFT 64 K=%zu: offset %d stat %.6f (K x n_data %.0f, rel err %.1e) phase %.2e  %s\n",
                    K, found ? st.offset : -1, st.stat, want, rel, st.best_phase,
                    ok ? "OK" : "FAIL");
        if (!ok) ++bad;
        // Edge-body comparison input: n_data for a body, little off the block.
        const double b_in = det.bodyStat(x, d0), b_out = det.bodyStat(x, d0 + p.symbolLength() * K);
        const bool ok2 = std::fabs(b_in - static_cast<double>(det.dataBinCount())) < 1e-4 * b_in &&
                         b_out < 0.01 * b_in;
        if (!ok2) { ++bad; std::printf("  bodyStat in %.3f out %.3f  FAIL\n", b_in, b_out); }
    }

    // 2. A carrier offset: the phase step is the offset times the symbol length.
    {
        const OFDMParams p = plainParams(1);
        LongBlockDetector det(p);
        const size_t K = 4;
        const double cfo = 0.3;
        const ComplexBuf x = makeStream(p, K, 0, 300.0, cfo, 6);
        const size_t d0 = 10 * (p.fft_size / 4) + p.cpLength();
        LongBlockStat st;
        const bool found = det.search(x, d0 - 3, d0 + 3, K, st);
        const double truth = 6.283185307179586 * cfo * static_cast<double>(p.symbolLength()) /
                             static_cast<double>(p.fft_size);
        double err = std::fmod(st.best_phase - truth + 3.0 * M_PI, 2.0 * M_PI) - M_PI;
        const bool ok = found && st.offset == 3 &&
                        std::fabs(err) <= M_PI / (4.0 * K) + 1e-6;
        std::printf("  offset 0.3 subcarrier K=4: phase step %.4f rad (truth %.4f, grid half-step %.4f)  %s\n",
                    st.best_phase, truth, M_PI / (4.0 * K), ok ? "OK" : "FAIL");
        if (!ok) ++bad;
    }

    // 3. White noise: share of positions over the threshold for 1e-3.
    {
        const OFDMParams p = plainParams(1);
        LongBlockDetector det(p);
        const size_t K = 8, npos = 20000;
        const size_t len = npos + (K - 1) * p.symbolLength() + p.fft_size;
        std::mt19937 rng(99);
        ComplexBuf x(len);
        for (auto& v : x)
            v = ComplexSample(static_cast<float>(gauss01(rng)), static_cast<float>(gauss01(rng)));
        const double thr = longBlockThreshold(K, 1.0, 1e-3);
        size_t over = 0, seen = 0;
        double sum = 0.0;
        // Search position by position: the statistic of each start.
        for (size_t d = 0; d < npos; ++d) {
            LongBlockStat st;
            if (!det.search(x, d, d, K, st)) continue;
            ++seen; sum += st.stat;
            if (st.stat >= thr) ++over;
        }
        const double share = static_cast<double>(over) / static_cast<double>(seen);
        const bool ok = seen == npos && share <= 1.5e-3;
        std::printf("  white noise FFT 64 K=8: %zu positions, mean %.3f, over ln(4K/1e-3)=%.2f: %zu (%.2e, limit 1.5e-3)  %s\n",
                    seen, sum / static_cast<double>(seen), thr, over, share, ok ? "OK" : "FAIL");
        if (!ok) ++bad;
    }

    struct Plan { const char* name; int which; };
    const Plan plans[] = {{"FFT 64 12 kHz CP 8", 1}, {"FFT 128 24 kHz CP 16", 4}, {"SSB FFT 256 8 kHz", 2}};

    // 4. Payload in a lock's check: windows inside one symbol's cyclic extent,
    // offset removed, at 30 dB. None of at least 2000 over the 1e-4 threshold.
    for (const Plan& pl : {plans[0], plans[2]}) {
        const OFDMParams p = plainParams(pl.which);
        LongBlockDetector det(p);
        const size_t cp = p.cpLength(), sym = p.symbolLength();
        for (size_t K : {size_t(2), size_t(4), size_t(8)}) {
            const double thr = longBlockThreshold(K, 1.0, 1e-4);
            size_t pos = 0, over = 0;
            double mx = 0.0;
            for (uint32_t t = 0; pos < 2000 && t < 400; ++t) {
                const ComplexBuf x = makeStream(p, K, K + 10, 30.0, 0.0, 0xB000u + t);
                const size_t p0 = 10 * (p.fft_size / 4) + K * sym;   // payload start
                for (size_t s = 0; s + K <= K + 10; ++s)
                    for (size_t j = 0; j <= cp; ++j) {
                        LongBlockStat st;
                        const size_t d = p0 + s * sym + j;
                        if (!det.search(x, d, d, K, st)) continue;
                        ++pos; mx = std::max(mx, st.stat);
                        if (st.stat >= thr) ++over;
                    }
            }
            const bool ok = pos >= 2000 && over == 0;
            std::printf("  payload in a lock, %s K=%zu: %zu positions, over ln(4K/1e-4)=%.2f: %zu, largest %.2f (%.2f of threshold)  %s\n",
                        pl.name, K, pos, thr, over, mx, mx / thr, ok ? "OK" : "FAIL");
            if (!ok) ++bad;
        }
    }

    // 5. Acquisition at the floor mode's 1 % point with the rule's K: misses
    // against the acquisition threshold (1e-9 a position) and the check
    // threshold (1e-4 over cp + 3 positions); offset 0.3 subcarrier.
    // 6. Payload through acquisition (every position), 30 dB, the same K.
    for (const Plan& pl : plans) {
        const OFDMParams p = plainParams(pl.which);
        LongBlockDetector det(p);
        const size_t cp = p.cpLength(), sym = p.symbolLength(), N = p.fft_size;
        const size_t K = ruleK(det.dataBinCount(), kS48);
        const double thr_acq = longBlockThreshold(K, 1.0, 1e-9);
        const double thr_chk = longBlockThreshold(K, static_cast<double>(cp + 3), 1e-4);
        const size_t d0 = 10 * (N / 4) + cp;
        const size_t tol = std::max<size_t>(cp / 2, 1);
        const int trials = 200;
        int miss_acq = 0, miss_chk = 0;
        for (int t = 0; t < trials; ++t) {
            const ComplexBuf x = makeStream(p, K, 0, kS48, 0.3, 0xC000u + static_cast<uint32_t>(t));
            LongBlockStat st;
            if (!det.search(x, d0 - tol, d0 + tol, K, st)) { ++miss_acq; ++miss_chk; continue; }
            if (st.stat < thr_acq) ++miss_acq;
            if (st.stat < thr_chk) ++miss_chk;
        }
        const bool ok = miss_acq <= 1 && miss_chk <= 1;   // 0.5 % of 200
        std::printf("  %s at %.2f dB, rule K=%zu (n_data %zu): %d trials, misses acq %d chk %d  %s\n",
                    pl.name, kS48, K, det.dataBinCount(), trials, miss_acq, miss_chk,
                    ok ? "OK" : "FAIL");
        if (!ok) ++bad;

        size_t pos = 0, over = 0;
        double mx = 0.0;
        for (uint32_t t = 0; t < 6; ++t) {
            const ComplexBuf x = makeStream(p, K, K + 10, 30.0, 0.3, 0xD000u + t);
            const size_t p0 = 10 * (N / 4) + K * sym;
            for (size_t d = p0; d + (K - 1) * sym + N <= x.size(); ++d) {
                LongBlockStat st;
                if (!det.search(x, d, d, K, st)) continue;
                ++pos; mx = std::max(mx, st.stat);
                if (st.stat >= thr_acq) ++over;
            }
        }
        const bool ok2 = pos > 1000 && over == 0;
        std::printf("  %s payload at 30 dB, every position, K=%zu: %zu positions, over acquisition threshold %.2f: %zu, largest %.2f (%.2f of it)  %s\n",
                    pl.name, K, pos, thr_acq, over, mx, mx / thr_acq, ok2 ? "OK" : "FAIL");
        if (!ok2) ++bad;
    }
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
    std::printf("\n=== I: long-block detector ===\n");
    failures += testLongBlockDetector();

    std::printf("\n=== ofdm_chain_test: %d failing checks ===\n", failures);
    return failures == 0 ? 0 : 1;
}
