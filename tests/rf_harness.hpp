/**
 * @file rf_harness.hpp
 * @brief Shared real-IF link harness for the passband gate tests.
 *
 * Models one side of an over-the-air link the way the engine drives it:
 *
 *   TX: complex baseband  -> SoundcardModem (TX filter, upconvert)
 *       -> real passband, captured sample by sample;
 *   channel: optional real white Gaussian noise added to the passband;
 *   RX: real passband -> a SEPARATE SoundcardModem (AGC, downconvert, RX
 *       filter) -> complex baseband, with the AGC running free until the
 *       preamble is in and then LOCKED, as the engine does on acquisition;
 *   acquisition: the synchronizer's wide fineSync scan over the received
 *       stream (the stream is not front-aligned: the converter filters
 *       delay it), then processPreamble with the FFT window placed a chosen
 *       number of samples EARLY of the synchronizer's peak.
 *
 * TX and RX are different modem objects, so nothing the receiver does can
 * lean on state the transmitter left behind. Streams are passed through in
 * chunks well inside the modem's two-second loopback ring.
 */
#pragma once

#include "types.hpp"
#include "ofdm.hpp"
#include "soundcard_modem.hpp"
#include "symbol_mapper.hpp"
#include "ldpc.hpp"
#include "interleaver.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <random>
#include <vector>

namespace gw_test {

using namespace gw;

/// Chunk size used to move samples through a modem's loopback ring. The ring
/// holds two seconds; this is a tenth of a second at 48 kHz.
constexpr size_t kChunk = 4800;

/// Everything the receiver side needs to know about one transmitted burst.
struct Burst {
    ComplexBuf bb;             ///< baseband: preamble + payload + flush
    size_t     pre_len  = 0;   ///< preamble samples at the head of bb
    size_t     data_len = 0;   ///< payload samples after the preamble
};

/// Preamble + payload + two symbols of silence (flushes the TX filter tail
/// out of the converter delay line, as a key-off ramp would).
inline Burst makeBurst(OFDMModulator& mod, const ComplexBuf& payload) {
    Burst b;
    b.bb = mod.generatePreamble();
    b.pre_len = b.bb.size();
    b.bb.insert(b.bb.end(), payload.begin(), payload.end());
    b.data_len = payload.size();
    b.bb.insert(b.bb.end(), 2 * mod.params().symbolLength(),
                ComplexSample(0.f, 0.f));
    return b;
}

/// Run a burst through a TX-only modem and return the real passband it emits.
inline std::vector<float> txPassband(const ModemConfig& mc, const OFDMParams& p,
                                     const ComplexBuf& bb) {
    ModemConfig cfg = mc;
    cfg.loopback = true;
    cfg.complex_loopback = false;
    SoundcardModem tx(cfg, p);
    std::vector<float> out;
    out.reserve(bb.size() + 64);
    std::vector<float> scratch(2 * kChunk + 1024);
    for (size_t pos = 0; pos < bb.size(); pos += kChunk) {
        const size_t n = std::min(kChunk, bb.size() - pos);
        ComplexBuf chunk(bb.begin() + static_cast<ptrdiff_t>(pos),
                         bb.begin() + static_cast<ptrdiff_t>(pos + n));
        tx.transmit(chunk);
        for (;;) {
            const size_t got = tx.receiveRaw(scratch.data(), scratch.size());
            if (got == 0) break;
            out.insert(out.end(), scratch.begin(),
                       scratch.begin() + static_cast<ptrdiff_t>(got));
        }
    }
    return out;
}

/// Mean power of a passband over [from, to).
inline double meanPower(const std::vector<float>& x, size_t from, size_t to) {
    to = std::min(to, x.size());
    if (from >= to) return 0.0;
    double acc = 0.0;
    for (size_t i = from; i < to; ++i)
        acc += static_cast<double>(x[i]) * static_cast<double>(x[i]);
    return acc / static_cast<double>(to - from);
}

/// Add real white Gaussian noise of standard deviation `sigma`.
inline void addRealNoise(std::vector<float>& x, double sigma, uint32_t seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<float> nd(0.f, static_cast<float>(sigma));
    for (auto& v : x) v += nd(rng);
}

/// Feed a real passband to a fresh RX modem and return its baseband. The AGC
/// runs free for the first `lock_at` output samples and is locked from then
/// on (lock_at == 0: never locked). `agc_pinned` instead holds the gain at
/// exactly 0 dB throughout, which makes the chain linear — used by the
/// measurement passes that need to separate signal from noise.
inline ComplexBuf rxBaseband(const ModemConfig& mc, const OFDMParams& p,
                             const std::vector<float>& passband,
                             size_t lock_at, bool agc_pinned = false,
                             float* agc_gain_at_lock = nullptr) {
    ModemConfig cfg = mc;
    cfg.loopback = true;
    cfg.complex_loopback = false;
    if (agc_pinned) {
        cfg.agc.initial_gain = 0.f;
        cfg.agc.max_gain     = 0.f;
        cfg.agc.min_gain     = 0.f;
    }
    SoundcardModem rx(cfg, p);
    ComplexBuf out;
    out.reserve(passband.size() + 64);
    for (size_t pos = 0; pos < passband.size(); pos += kChunk) {
        const size_t n = std::min(kChunk, passband.size() - pos);
        rx.transmitRaw(passband.data() + pos, n);
        size_t pending = n;
        while (pending > 0) {
            size_t want = pending;
            if (lock_at > 0 && !rx.agcLocked() && out.size() < lock_at)
                want = std::min(want, lock_at - out.size());
            ComplexBuf got = rx.receive(want);
            if (got.empty()) break;
            pending -= std::min(pending, got.size());
            out.insert(out.end(), got.begin(), got.end());
            if (lock_at > 0 && !rx.agcLocked() && out.size() >= lock_at) {
                rx.agcLock(true);
                if (agc_gain_at_lock) *agc_gain_at_lock = rx.agcGainDB();
            }
        }
    }
    return out;
}

/// Wide-scan acquisition. On success `pre_start` is where the preamble
/// begins in `rx` with the window at the synchronizer's correlation peak.
inline bool acquire(const OFDMParams& p, const ComplexBuf& rx,
                    size_t& pre_start) {
    const size_t cp          = p.cpLength();
    const size_t short_total = 10 * (p.fft_size / 4);
    const size_t pre_len     = short_total + 2 * p.symbolLength();
    if (rx.size() < pre_len + p.symbolLength()) return false;
    OFDMSynchronizer sync(p);
    SyncResult fr;
    if (!sync.fineSync(rx, static_cast<int>(rx.size() / 2), fr, rx.size()) ||
        !fr.valid)
        return false;
    const long ps = static_cast<long>(fr.timing_offset) -
                    static_cast<long>(cp) - static_cast<long>(short_total);
    if (ps < 0) return false;
    pre_start = static_cast<size_t>(ps);
    return pre_start + pre_len <= rx.size();
}

/// processPreamble with the window `early` samples ahead of pre_start.
inline bool takePreamble(OFDMDemodulator& demod, const OFDMParams& p,
                         const ComplexBuf& rx, size_t pre_start, size_t early) {
    const size_t short_total = 10 * (p.fft_size / 4);
    const size_t sym_len     = p.symbolLength();
    if (pre_start + short_total < early) return false;
    const size_t s = pre_start + short_total - early;
    if (s + 2 * sym_len > rx.size()) return false;
    ComplexBuf longp(rx.begin() + static_cast<ptrdiff_t>(s),
                     rx.begin() + static_cast<ptrdiff_t>(s + 2 * sym_len));
    return demod.processPreamble(longp);
}

/// The k-th payload symbol window, `early` samples ahead of its true start.
/// Empty when it does not fit.
inline ComplexBuf payloadSymbol(const OFDMParams& p, const ComplexBuf& rx,
                                size_t pre_start, size_t pre_len, size_t k,
                                size_t early) {
    const size_t sym_len = p.symbolLength();
    const size_t start   = pre_start + pre_len + k * sym_len;
    if (start < early || start - early + sym_len > rx.size()) return {};
    return ComplexBuf(rx.begin() + static_cast<ptrdiff_t>(start - early),
                      rx.begin() + static_cast<ptrdiff_t>(start - early + sym_len));
}

/// Output sample at which to lock the AGC: once the whole preamble has come
/// out of the receiver, i.e. its length plus the converter group delay.
inline size_t agcLockPoint(const ModemConfig& mc, const OFDMParams& p,
                           size_t pre_len) {
    const float gd = planConverterFilters(mc, p).groupDelay();
    return pre_len + static_cast<size_t>(std::ceil(gd)) + 1;
}

/// Outcome of a coded burst.
struct Delivery {
    size_t sent      = 0;
    size_t delivered = 0;      ///< payload bytes exact
    bool   acquired  = false;
};

/// One burst of `n_cw` LDPC codewords (random payload, fixed seed) over the
/// real-IF link: TX modem -> optional real AWGN of std-dev `sigma` -> RX
/// modem with the AGC locked after the preamble -> wide-scan acquisition ->
/// window `early` samples ahead of the peak -> soft demap -> LDPC. A
/// codeword counts as delivered when every payload byte is exact; the
/// decoder's convergence flag is not consulted.
inline Delivery deliverCodewords(const OFDMParams& p, const ModemConfig& mc,
                                 FECRate fec, size_t n_cw, size_t early,
                                 double sigma, uint32_t payload_seed,
                                 uint32_t noise_seed) {
    Delivery r;
    LDPCEncoder enc(fec, LDPCBlockSize::Short);
    LDPCDecoder dec(fec, LDPCBlockSize::Short, 50);
    BitInterleaver inter(enc.codewordBits());
    OFDMModulator mod(p);
    const size_t bpo = mod.bitsPerOFDMSymbol();
    if (bpo == 0) return r;
    const size_t spc = (enc.codewordBits() + bpo - 1) / bpo;
    const size_t pay = enc.payloadBytes();

    std::mt19937 rng(payload_seed);
    std::vector<std::vector<uint8_t>> sent(n_cw);
    ComplexBuf payload;
    for (auto& info : sent) {
        info.assign(enc.infoBytes(), 0);
        for (size_t i = 0; i < pay; ++i)
            info[i] = static_cast<uint8_t>(rng() & 0xFF);
        std::vector<uint8_t> cw(enc.codewordBytes(), 0), il(cw.size(), 0);
        enc.encode(info.data(), cw.data());
        inter.interleave(cw.data(), il.data());
        ComplexBuf bb;
        mod.modulateBits(il.data(), enc.codewordBits(), bb);
        payload.insert(payload.end(), bb.begin(), bb.end());
    }
    r.sent = n_cw;

    const Burst b = makeBurst(mod, payload);
    std::vector<float> pb = txPassband(mc, p, b.bb);
    if (sigma > 0.0) addRealNoise(pb, sigma, noise_seed);
    const ComplexBuf rx = rxBaseband(mc, p, pb, agcLockPoint(mc, p, b.pre_len));

    size_t pre_start = 0;
    if (!acquire(p, rx, pre_start)) return r;
    OFDMDemodulator demod(p);
    if (!takePreamble(demod, p, rx, pre_start, early)) return r;
    r.acquired = true;

    for (size_t c = 0; c < n_cw; ++c) {
        std::vector<float> all;
        for (size_t s = 0; s < spc; ++s) {
            ComplexBuf one = payloadSymbol(p, rx, pre_start, b.pre_len,
                                           c * spc + s, early);
            if (one.empty()) return r;
            std::vector<float> llrs;
            demod.demodulateSoft(one, llrs, demod.noiseVariance());
            all.insert(all.end(), llrs.begin(), llrs.end());
        }
        all.resize(enc.codewordBits(), 0.f);
        std::vector<float> deint(all.size());
        inter.deinterleave(all.data(), deint.data());
        std::vector<uint8_t> got(enc.infoBytes(), 0);
        dec.decodePayload(deint.data(), got.data());
        if (std::memcmp(got.data(), sent[c].data(), pay) == 0) ++r.delivered;
    }
    return r;
}

/// Uncoded EVM (dB) of `nsym` random symbols over the clean real-IF link,
/// against the TRANSMITTED constellation points, window `early` samples
/// ahead of the peak. +999 when the receiver cannot acquire.
inline double linkEvmDb(const OFDMParams& p, const ModemConfig& mc,
                        size_t nsym, size_t early, uint32_t seed,
                        float* agc_db = nullptr, float* snr_db = nullptr) {
    OFDMModulator mod(p);
    SymbolMapper mapper(p.modulation);
    const size_t nd   = mod.dataSubcarriers();
    const size_t bits = nd * mapper.bitsPerSymbol() * nsym;
    std::vector<uint8_t> payload((bits + 7) / 8, 0);
    std::mt19937 rng(seed);
    for (auto& b : payload) b = static_cast<uint8_t>(rng() & 0xFF);
    ComplexBuf pts, body;
    mapper.mapBytes(payload.data(), bits, pts);
    mod.modulateSymbols(pts.data(), pts.size(), body);

    const Burst b = makeBurst(mod, body);
    const std::vector<float> pb = txPassband(mc, p, b.bb);
    const ComplexBuf rx = rxBaseband(mc, p, pb, agcLockPoint(mc, p, b.pre_len),
                                     false, agc_db);
    size_t pre_start = 0;
    if (!acquire(p, rx, pre_start)) return 999.0;
    OFDMDemodulator demod(p);
    if (!takePreamble(demod, p, rx, pre_start, early)) return 999.0;
    if (snr_db) *snr_db = demod.snrEstimate();

    double err = 0.0, ref = 0.0;
    for (size_t k = 0; k < nsym; ++k) {
        ComplexBuf one = payloadSymbol(p, rx, pre_start, b.pre_len, k, early);
        ComplexBuf d;
        if (one.empty() || !demod.demodulate(one, d) || d.size() != nd)
            return 999.0;
        for (size_t i = 0; i < nd; ++i) {
            err += static_cast<double>(std::norm(d[i] - pts[k * nd + i]));
            ref += static_cast<double>(std::norm(pts[k * nd + i]));
        }
    }
    return 10.0 * std::log10(std::max(err / ref, 1e-30));
}

/// Mean pilot-to-data power ratio of an allocation (the pilot boost as the
/// modulator actually applies it, measured rather than assumed).
inline double pilotPowerRatio(const OFDMParams& p) {
    const SubcarrierAllocation a = computeAllocation(p);
    SymbolMapper mapper(p.modulation);
    double pil = 0.0, dat = 0.0;
    for (const auto& v : a.pilot_values) pil += static_cast<double>(std::norm(v));
    for (const auto& c : mapper.constellation()) dat += static_cast<double>(std::norm(c));
    if (a.pilot_values.empty() || mapper.constellation().empty() || dat <= 0.0)
        return 1.0;
    pil /= static_cast<double>(a.pilot_values.size());
    dat /= static_cast<double>(mapper.constellation().size());
    return pil / dat;
}

} // namespace gw_test
