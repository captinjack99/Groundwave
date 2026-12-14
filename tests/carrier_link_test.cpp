/**
 * @file carrier_link_test.cpp
 * @brief CarrierTx -> impairments -> CarrierRx: the gate of the receive side
 *        of carrier_link.hpp.
 *
 *  1. Clean loopback, default allocation (FFT 256 / 48 kHz) and a notched
 *     two-run plan (FFT 512), four modes: every pushed packet comes back, in
 *     order.
 *  2. Impairments, each with noise at the mode's cell-level 1 % codeword-loss
 *     point plus 3 dB (kLoss1, measured by `carrier_link_test --losspoints`
 *     below): fractional delay at every tenth of a sample, +-100 ppm clock
 *     offset with AFC on and off, carrier offsets of 0.5, 5 and 20 Hz. Zero
 *     failed codewords after lock over at least 200 frames, one acquisition,
 *     no lock loss.
 *  3. Noise at that level for each of the four modes.
 *  4. Chunking: random chunk sizes (1 sample to several frames) give results
 *     identical to one call, with AFC off and on.
 *  5. Signal removed for 1 s and returned: SignalGone, re-acquired at the
 *     next preamble, no corrupt packet.
 *  6. 37 samples dropped without notice, and with notifySamplesLost().
 *     Without notice at most one preamble cadence of frames fail.
 *  7. Transmitter restart (counter back to 0) while locked, on the receiver's
 *     preamble cadence and off it (reset() and markDiscontinuity()): at most
 *     one cadence of frames lost.
 *  8. 60 s of pure noise: no packet, false acquisitions counted.
 *  9. setMode changes mid-stream followed with no lost frame.
 *  10. max_frames, dropLock(), reset().
 *  11. At least 40 packets of 4 to 6 bytes in one frame, every mode: each
 *      comes back once, in order per stream, with its own bytes.
 *  12. Unreported slips of 60 to 500 samples (both directions) at the floor
 *      modes, three noise seeds and chunk sizes from 1,000 samples to one
 *      call: one lock loss and at most one cadence of failed frames (the
 *      re-acquisition loop of the 150-sample slip at BPSK 1/2 x4 is the
 *      case this exists for).
 *  13. A 9.7 s frame, a 6.4 s frame, FFT 8192 at 48 kHz and FFT 16384 at 96
 *      kHz acquire and decode; a frame over kCarrierMaxFrameSeconds is
 *      refused with a sentence.
 *  14. Wide carrier-offset acquisition (cfo_acquisition_range_hz): a 2.4 kHz
 *      carrier at 31.25 Hz spacing (19 comb tones) at QPSK 1/2 plus 3 dB over
 *      its 1 % point, offsets from 0 to the range edge in both signs with
 *      fractional delays, offsets past the range (no wrong data), refusals,
 *      an offset ramp after lock, zero offset against range 0, noise only.
 */
#include "carrier_link.hpp"
#include "channelizer.hpp"
#include "soundcard_modem.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <exception>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

using namespace gw;

namespace {

int g_failures = 0;
int g_checks   = 0;
// Stall drops and estimator resets over every healthy link the tests run
// (finish() and the small-FFT bursts add to it): none may happen.
uint64_t g_guard_events = 0;
void check(bool ok, const std::string& what) {
    ++g_checks;
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// Configurations and modes
// ---------------------------------------------------------------------------

int findMode(Modulation m, FECRate r, uint8_t repeat, bool lowrate = false) {
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const LinkMode* lm = linkMode(static_cast<uint8_t>(i));
        if (lm && lm->mod == m && lm->rate == r && lm->repeat == repeat &&
            (i >= kLinkModeLowRateFrom) == lowrate)
            return static_cast<int>(i);
    }
    return -1;
}

struct ModeCase { const char* name; uint8_t mode; double loss1_db; };

// Es/N0 per cell (dB) at 1 % codeword loss. kCell1 is the cell-level figure
// (no OFDM): `--losspoints`, 400 codewords a point, 0.25 dB steps, 8 PLS copies.
// 64-QAM 2/3 and BPSK 1/2 x4 read the
// first grid point with no loss in 400 codewords (14.25 dB: 4.7 %, 14.50 dB: 0;
// -7.50 dB: 2.2 %, -7.25 dB: 0), so those two are upper bounds within 0.25 dB.
// kLoss1 is the same point measured through CarrierTx, noise and CarrierRx
// with the default receiver (Wiener estimator on): `--ofdmloss`, 400 codewords
// or 60 frames a point, 0.5 dB steps.
// The two lowest modes were 3.9 and 3.5 dB above the cell-level figure
// (kLoss1 -3.40 and -1.29) until the Wiener estimator smoothed its pilot
// residuals in the frame of the current delay estimate rather than of the
// earlier symbols' delay estimates, which jitter at low SNR. Measured through
// the receiver, same seeds, 600 codewords a point, 1 % point before -> after:
// BPSK 1/2 x4 -3.35 -> -6.30 dB, LowRate BPSK 1/4 -1.24 -> -4.37 dB, QPSK 1/2
// 2.15 -> 1.72 dB, 64-QAM 2/3 14.88 -> 14.54 dB (the point is good to about
// +-0.25 dB; the receiver also changed its noise-variance weights and the
// mode 0 PLS copy count). The gate of items 2 and 3 stays this figure plus
// 3 dB. kLoss1 for QPSK 1/2 and 64-QAM 2/3 keeps the value of the earlier run
// (2.38 and 14.93, other seeds, 0.7 and 0.4 dB above the new points): the
// wide offset gates are tuned to it.
struct LossPoints { double qpsk_half, qam64_23, bpsk_half_x4, lowrate_bpsk_14; };
constexpr LossPoints kCell1 = { 1.61, 14.50, -7.25, -4.79 };
constexpr LossPoints kLoss1 = { 2.38, 14.93, -6.30, -4.37 };

std::vector<ModeCase> modeCases() {
    return {
        {"QPSK 1/2",        static_cast<uint8_t>(findMode(Modulation::QPSK,  FECRate::Rate_1_2, 1)), kLoss1.qpsk_half},
        {"64-QAM 2/3",      static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_2_3, 1)), kLoss1.qam64_23},
        {"BPSK 1/2 x4",     static_cast<uint8_t>(findMode(Modulation::BPSK,  FECRate::Rate_1_2, 4)), kLoss1.bpsk_half_x4},
        {"LowRate BPSK 1/4", static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_4, 1, true)), kLoss1.lowrate_bpsk_14},
    };
}

CarrierRun run(int first, size_t count) {
    CarrierRun r; r.first_freq = first; r.count = count; return r;
}

OFDMParams defaultOfdm() {
    OFDMParams p;
    p.fft_size    = 256;
    p.sample_rate = 48000;
    return p;
}

// The notched plan of tests/run_alloc_test.cpp: SCA1 + SCA2 around a gap,
// FFT 512 at 48 kHz, runs [-200, -88] and [88, 200].
OFDMParams notchedOfdm() {
    OFDMParams p;
    p.fft_size      = 512;
    p.sample_rate   = 48000;
    p.cp_samples    = 64;
    p.explicit_runs = {run(-200, 113), run(88, 113)};
    return p;
}

CarrierLinkConfig makeCfg(const OFDMParams& o, uint8_t robust_mode, uint8_t tx_mode,
                          double preamble_s = 1.0, int floor_mode = -1) {
    CarrierLinkConfig c = makeCarrierLinkConfig(o, robust_mode, 0.100, preamble_s, floor_mode);
    c.tx_mode = tx_mode;
    const std::string why = validateCarrierLinkConfig(c);
    if (!why.empty()) {
        std::printf("config refused: %s\n", why.c_str());
        std::exit(2);
    }
    return c;
}

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

struct Packets {
    std::vector<LinkPacket> sent;
    std::mt19937 rng;
    explicit Packets(uint32_t seed) : rng(seed) {}

    // Packet id is in the first four data bytes, the rest is random.
    LinkPacket make(size_t max_len) {
        LinkPacket p;
        p.stream = static_cast<uint8_t>(rng() % 7);
        const size_t len = 8 + rng() % (max_len - 7);
        p.data.resize(len);
        for (auto& b : p.data) b = static_cast<uint8_t>(rng());
        const uint32_t id = static_cast<uint32_t>(sent.size());
        std::memcpy(p.data.data(), &id, 4);
        return p;
    }
    // Keep at least `bytes` queued in `tx`.
    void topUp(CarrierTx& tx, size_t bytes) {
        const size_t maxlen = std::max<size_t>(16, std::min<size_t>(200, tx.framePayloadBytes()));
        while (tx.queuedBytes() < bytes) {
            LinkPacket p = make(maxlen);
            if (!tx.push(p.stream, p.data.data(), p.data.size())) { check(false, "push refused"); return; }
            sent.push_back(std::move(p));
        }
    }
};

uint32_t idOf(const LinkPacket& p) {
    uint32_t id = 0xFFFFFFFFu;
    if (p.data.size() >= 4) std::memcpy(&id, p.data.data(), 4);
    return id;
}

struct Delivered {
    std::vector<uint32_t> ids;
    size_t corrupt = 0;       // not equal to what was sent under that id
    bool   in_order = true;   // ids strictly increasing
    size_t first_after(uint32_t id) const {   // count of ids >= id
        size_t n = 0; for (uint32_t i : ids) if (i >= id) ++n; return n;
    }
};

Delivered collect(CarrierRx& rx, const std::vector<LinkPacket>& sent) {
    Delivered d;
    LinkPacket p;
    while (rx.pop(p)) {
        const uint32_t id = idOf(p);
        if (id >= sent.size() || sent[id].stream != p.stream || sent[id].data != p.data) {
            ++d.corrupt;
            continue;
        }
        if (!d.ids.empty() && id <= d.ids.back()) d.in_order = false;
        d.ids.push_back(id);
    }
    return d;
}

// ---------------------------------------------------------------------------
// Signal helpers (the impairment functions are those of
// tests/link_impairment_test.cpp)
// ---------------------------------------------------------------------------

double blackmanHarris(double u) {
    if (u <= 0.0 || u >= 1.0) return 0.0;
    return 0.35875 - 0.48829 * std::cos(2 * kPi * u) +
           0.14128 * std::cos(4 * kPi * u) - 0.01168 * std::cos(6 * kPi * u);
}

// y[i] = x(i - d): fractional delay of d samples, 193-tap windowed sinc.
ComplexBuf fracDelay(const ComplexBuf& x, double d) {
    if (d == 0.0) return x;
    const int K = 96;
    std::vector<double> h(2 * K + 1);
    double sum = 0.0;
    for (int n = -K; n <= K; ++n) {
        const double t = n - d;
        const double s = (std::fabs(t) < 1e-12) ? 1.0 : std::sin(kPi * t) / (kPi * t);
        h[static_cast<size_t>(n + K)] = s * blackmanHarris((t + K + 0.5) / (2.0 * K + 1.0));
        sum += h[static_cast<size_t>(n + K)];
    }
    for (auto& v : h) v /= sum;
    ComplexBuf y(x.size());
    const long len = static_cast<long>(x.size());
    for (long i = 0; i < len; ++i) {
        double re = 0.0, im = 0.0;
        for (int n = -K; n <= K; ++n) {
            const long j = i - n;
            if (j < 0 || j >= len) continue;
            const double w = h[static_cast<size_t>(n + K)];
            re += w * x[static_cast<size_t>(j)].real();
            im += w * x[static_cast<size_t>(j)].imag();
        }
        y[static_cast<size_t>(i)] = ComplexSample(static_cast<float>(re), static_cast<float>(im));
    }
    return y;
}

// y[m] = x(m * ratio): a sample clock that runs 1/ratio times as fast as the
// transmitter's.
ComplexBuf resampleBy(const ComplexBuf& x, double ratio) {
    const int K = 48;
    const long len = static_cast<long>(x.size());
    const long out_len = static_cast<long>(static_cast<double>(len - K - 2) / ratio);
    ComplexBuf y(static_cast<size_t>(std::max<long>(out_len, 0)));
    for (long m = 0; m < out_len; ++m) {
        const double t  = static_cast<double>(m) * ratio;
        const long   i0 = static_cast<long>(std::floor(t));
        const double d  = t - static_cast<double>(i0);
        const double sd = std::sin(kPi * d);
        double re = 0.0, im = 0.0, wsum = 0.0;
        for (int n = -K + 1; n <= K; ++n) {
            const long j = i0 + n;
            if (j < 0 || j >= len) continue;
            const double u = static_cast<double>(n) - d;
            const double s = (std::fabs(u) < 1e-12) ? 1.0 : ((n & 1) ? sd : -sd) / (kPi * u);
            const double w = s * blackmanHarris((u + K) / (2.0 * K));
            re += w * x[static_cast<size_t>(j)].real();
            im += w * x[static_cast<size_t>(j)].imag();
            wsum += w;
        }
        y[static_cast<size_t>(m)] = ComplexSample(static_cast<float>(re / wsum),
                                                  static_cast<float>(im / wsum));
    }
    return y;
}

void rotateCarrier(ComplexBuf& x, double hz, double fs) {
    if (hz == 0.0) return;
    for (size_t n = 0; n < x.size(); ++n) {
        const double a = std::fmod(2.0 * kPi * hz * static_cast<double>(n) / fs, 2.0 * kPi);
        x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
    }
}

void addNoise(ComplexBuf& x, double sigma2, uint32_t seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> nd(0.0, std::sqrt(sigma2 / 2.0));
    for (auto& s : x) s += ComplexSample(static_cast<float>(nd(rng)), static_cast<float>(nd(rng)));
}

double meanPower(const ComplexBuf& x) {
    double e = 0.0;
    for (const auto& s : x) e += std::norm(s);
    return x.empty() ? 0.0 : e / static_cast<double>(x.size());
}

// Time-domain noise variance for a data-cell Es/N0 (dB). The forward FFT
// gives each bin N sigma^2 of noise; the transmit power per sample of a data
// symbol is (Nd + Np g) Es / N^2 with unit data cells (Es = 1 in cell units)
// and the pilots boosted by g (link_impairment_test.cpp derives the same with
// all carriers equal), times the square of levelScales().data when
// normalize_level is on. It is the power of the DATA symbols that defines
// Es/N0, not the mean power of the whole stream: the stream also holds the
// preambles, whose level differs from the data's (the short block sat 3.2 dB
// below it until its comb amplitude followed the plan), so a stream mean made
// the same Es/N0 label mean noise 0.28 dB too low on a plan that sends a
// preamble with every frame. Measured data-symbol power against this value:
// within 0.01 dB (SSB plan, default plan, notched plan).
double sigma2For(const CarrierLinkConfig& cfg, double esn0_db) {
    const SubcarrierAllocation a = computeAllocation(cfg.ofdm);
    const double g = std::pow(10.0, cfg.ofdm.pilot_boost_db / 10.0);
    const double carriers = static_cast<double>(a.dataCount()) + g * static_cast<double>(a.pilotCount());
    const double ds = static_cast<double>(levelScales(cfg.ofdm, a).data);
    const double n = static_cast<double>(cfg.ofdm.fft_size);
    const double data_power = ds * ds * carriers / (n * n);
    return data_power * n / (carriers * std::pow(10.0, esn0_db / 10.0));
}

// ---------------------------------------------------------------------------
// Transmit and receive drivers
// ---------------------------------------------------------------------------

struct Sig {
    ComplexBuf x;
    size_t frames = 0;
    size_t preambles = 0;
};

// Emit `nframes` frames, keeping the queue full.
Sig transmit(CarrierTx& tx, Packets& pk, size_t nframes) {
    Sig s;
    for (size_t f = 0; f < nframes; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        const bool pre = tx.nextFrameHasPreamble();
        tx.emitFrame(s.x);
        ++s.frames;
        if (pre) ++s.preambles;
    }
    return s;
}

struct RxOut {
    Delivered         d;
    CarrierRxStats    st;
    CarrierRxState    state = CarrierRxState::Searching;
    CarrierLockLoss   loss  = CarrierLockLoss::None;
    std::vector<CarrierRxFrame> frames;
    LinkDepacketizerStats ps;
    float clock_ppm = 0.f, cfo_hz = 0.f;
};

void feedChunks(CarrierRx& rx, const ComplexBuf& x, size_t chunk) {
    for (size_t i = 0; i < x.size(); i += chunk)
        rx.process(x.data() + i, std::min(chunk, x.size() - i));
}

RxOut finish(CarrierRx& rx, const std::vector<LinkPacket>& sent) {
    RxOut o;
    g_guard_events += rx.stats().stall_drops + rx.stats().state_resets;
    o.d = collect(rx, sent);
    o.st = rx.stats();
    o.state = rx.state();
    o.loss = rx.lastLockLoss();
    o.frames = rx.takeFrames();
    o.ps = rx.packetStats();
    o.clock_ppm = rx.clockPpm();
    o.cfo_hz = rx.cfoHz();
    return o;
}

// ---------------------------------------------------------------------------
// 1. Clean loopback
// ---------------------------------------------------------------------------

void testClean() {
    std::printf("=== 1: clean loopback ===\n");
    struct Plan { const char* name; OFDMParams o; };
    const Plan plans[] = { {"default FFT 256", defaultOfdm()}, {"notched FFT 512", notchedOfdm()} };
    for (const Plan& pl : plans) {
        for (const ModeCase& mc : modeCases()) {
            const CarrierLinkConfig cfg = makeCfg(pl.o, mc.mode, mc.mode);
            CarrierTx tx(cfg);
            Packets pk(0xC1EA0000u + mc.mode);
            // 12 frames' worth of packets, then frames until the queue is empty and two more.
            pk.topUp(tx, 12 * tx.framePayloadBytes());
            Sig s;
            while (tx.queuedBytes() > 0) { tx.emitFrame(s.x); ++s.frames; }
            for (int i = 0; i < 2; ++i) { tx.emitFrame(s.x); ++s.frames; }
            CarrierRx rx(cfg);
            feedChunks(rx, s.x, 4800);
            const RxOut o = finish(rx, pk.sent);
            char msg[256];
            std::snprintf(msg, sizeof msg, "%s, %s: %zu packets sent, %zu back, %zu corrupt, order %s, 1 acquisition, no loss",
                          pl.name, mc.name, pk.sent.size(), o.d.ids.size(), o.d.corrupt, o.d.in_order ? "kept" : "BROKEN");
            const bool ok = o.d.ids.size() == pk.sent.size() && o.d.corrupt == 0 && o.d.in_order &&
                            o.st.acquisitions == 1 && o.st.locks_lost == 0 &&
                            o.st.codewords_ok == o.st.codewords;
            std::printf("  %s%s\n", ok ? "" : "[FAIL] ", msg);
            check(ok, msg);
        }
    }
}

// ---------------------------------------------------------------------------
// 2. Impairments with noise
// ---------------------------------------------------------------------------

struct Impair {
    double delay = 0.0;     // samples, 0 <= d < 1
    double ppm   = 0.0;
    double cfo   = 0.0;     // Hz
    double esn0_db = 100.0; // data-cell Es/N0, 100 = effectively noiseless
};

ComplexBuf impaired(const CarrierLinkConfig& cfg, const ComplexBuf& tx, const Impair& im, uint32_t seed) {
    ComplexBuf x = fracDelay(tx, im.delay);
    if (im.ppm != 0.0) x = resampleBy(x, 1.0 + im.ppm * 1e-6);
    rotateCarrier(x, im.cfo, cfg.ofdm.sample_rate);
    if (im.esn0_db < 99.0) addNoise(x, sigma2For(cfg, im.esn0_db), seed);
    return x;
}

// One impairment case: >= 200 frames, the gate of item 2.
void impairmentCase(const char* name, const CarrierLinkConfig& cfg_tx, const ModeCase& mc,
                    const Impair& im, bool afc, size_t frames = 205) {
    CarrierTx tx(cfg_tx);
    Packets pk(0xBAD00000u + static_cast<uint32_t>(im.delay * 100) + static_cast<uint32_t>(std::fabs(im.ppm)) + mc.mode);
    const Sig s = transmit(tx, pk, frames);
    CarrierLinkConfig rc = cfg_tx;
    rc.afc = afc;
    const ComplexBuf x = impaired(cfg_tx, s.x, im, 0x5EED0000u + static_cast<uint32_t>(frames));
    CarrierRx rx(rc);
    feedChunks(rx, x, 4800);
    const RxOut o = finish(rx, pk.sent);
    // Gaps in the delivered ids mean lost packets; none are allowed after lock.
    bool contiguous = !o.d.ids.empty();
    for (size_t i = 0; i < o.d.ids.size(); ++i) if (o.d.ids[i] != i) { contiguous = false; break; }
    char msg[320];
    std::snprintf(msg, sizeof msg,
        "%s: %llu frames, %llu/%llu codewords, %llu acq, %llu lost, %zu packets (%s, %zu corrupt), clock %.0f ppm, cfo %.2f Hz",
        name, (unsigned long long)o.st.frames, (unsigned long long)o.st.codewords_ok,
        (unsigned long long)o.st.codewords, (unsigned long long)o.st.acquisitions,
        (unsigned long long)o.st.locks_lost, o.d.ids.size(), contiguous ? "contiguous" : "GAPS",
        o.d.corrupt, (double)o.clock_ppm, (double)o.cfo_hz);
    const bool ok = o.st.frames >= 200 && o.st.codewords > 0 && o.st.codewords_ok == o.st.codewords &&
                    o.st.acquisitions == 1 && o.st.locks_lost == 0 && contiguous && o.d.corrupt == 0;
    std::printf("  %s%s\n", ok ? "" : "[FAIL] ", msg);
    if (!ok) {
        std::string fl;
        for (size_t i = 0; i < o.frames.size(); ++i)
            if (o.frames[i].link.codewords_ok < o.frames[i].link.codewords || o.frames[i].link.codewords == 0)
                fl += " " + std::to_string(i) + (o.frames[i].link.pls_ok ? "" : "(noPLS)");
        std::printf("    last loss %d, snr %.1f dB, frames with a failed codeword:%s\n",
                    (int)o.loss, (double)rx.snrDb(), fl.c_str());
    }
    check(ok, msg);
}

void testImpairments(const std::vector<ModeCase>& modes) {
    std::printf("=== 2: impairments at the 1 %% loss point + 3 dB ===\n");
    const ModeCase& q = modes[0];   // QPSK 1/2
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode, q.mode);
    const double esn0 = q.loss1_db + 3.0;
    std::printf("  %s, Es/N0 %.2f dB\n", q.name, esn0);
    for (int t = 0; t < 10; ++t) {
        Impair im; im.delay = t / 10.0; im.esn0_db = esn0;
        char nm[64]; std::snprintf(nm, sizeof nm, "delay %.1f sample", im.delay);
        impairmentCase(nm, cfg, q, im, false);
    }
    for (double ppm : {+100.0, -100.0}) {
        for (bool afc : {false, true}) {
            Impair im; im.ppm = ppm; im.esn0_db = esn0;
            char nm[64]; std::snprintf(nm, sizeof nm, "clock %+.0f ppm, afc %s", ppm, afc ? "on" : "off");
            impairmentCase(nm, cfg, q, im, afc);
        }
    }
    for (double hz : {0.5, 5.0, 20.0}) {
        Impair im; im.cfo = hz; im.esn0_db = esn0;
        char nm[64]; std::snprintf(nm, sizeof nm, "carrier offset %.1f Hz", hz);
        impairmentCase(nm, cfg, q, im, false);
    }
}

void testNoiseAllModes(const std::vector<ModeCase>& modes) {
    std::printf("=== 3: every mode at its 1 %% point + 3 dB ===\n");
    for (const ModeCase& mc : modes) {
        const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), mc.mode, mc.mode);
        Impair im; im.delay = 0.3; im.esn0_db = mc.loss1_db + 3.0;
        char nm[96]; std::snprintf(nm, sizeof nm, "%s at %.2f dB, delay 0.3", mc.name, im.esn0_db);
        impairmentCase(nm, cfg, mc, im, false, 205);
    }
}

// ---------------------------------------------------------------------------
// 4. Chunking
// ---------------------------------------------------------------------------

bool sameFrames(const std::vector<CarrierRxFrame>& a, const std::vector<CarrierRxFrame>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (a[i].link.codewords_ok != b[i].link.codewords_ok || a[i].link.counter_used != b[i].link.counter_used ||
            a[i].link.mode_used != b[i].link.mode_used || a[i].had_preamble != b[i].had_preamble ||
            a[i].samples != b[i].samples || a[i].power != b[i].power) return false;
    }
    return true;
}

void testChunking(const std::vector<ModeCase>& modes) {
    std::printf("=== 4: chunking ===\n");
    const ModeCase& q = modes[0];
    for (bool afc : {false, true}) {
        CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode, q.mode);
        CarrierTx tx(cfg);
        Packets pk(0xC400C400u);
        const Sig s = transmit(tx, pk, 45);
        Impair im; im.delay = 0.4; im.esn0_db = q.loss1_db + 3.0; im.ppm = afc ? 60.0 : 0.0;
        const ComplexBuf x = impaired(cfg, s.x, im, 0xC4C4u);
        CarrierLinkConfig rc = cfg; rc.afc = afc;

        CarrierRx a(rc);
        a.process(x.data(), x.size());
        const RxOut oa = finish(a, pk.sent);

        CarrierRx b(rc);
        std::mt19937 rng(0xC4C4C4u);
        const size_t fs = carrierFrameSamples(cfg);
        size_t pos = 0;
        // The first 3,000 samples one at a time, then random sizes from 1
        // sample to several frames.
        for (; pos < 3000 && pos < x.size(); ++pos) b.process(x.data() + pos, 1);
        while (pos < x.size()) {
            size_t n = (rng() % 4 == 0) ? 1 + rng() % 7 : 1 + rng() % (4 * fs);
            n = std::min(n, x.size() - pos);
            b.process(x.data() + pos, n);
            pos += n;
        }
        const RxOut ob = finish(b, pk.sent);
        char msg[200];
        const bool same = oa.d.ids == ob.d.ids && oa.st.frames == ob.st.frames &&
                          oa.st.codewords_ok == ob.st.codewords_ok && oa.st.acquisitions == ob.st.acquisitions &&
                          oa.st.locks_lost == ob.st.locks_lost && sameFrames(oa.frames, ob.frames) &&
                          oa.clock_ppm == ob.clock_ppm;
        std::snprintf(msg, sizeof msg, "afc %s: one call and random chunks identical (%llu frames, %zu packets, %llu acquisitions)",
                      afc ? "on" : "off", (unsigned long long)oa.st.frames, oa.d.ids.size(),
                      (unsigned long long)oa.st.acquisitions);
        std::printf("  %s%s\n", same ? "" : "[FAIL] ", msg);
        check(same && oa.d.ids.size() > 10 && oa.st.codewords_ok == oa.st.codewords, msg);
    }
}

// ---------------------------------------------------------------------------
// 5 and 6. Signal removed, samples dropped
// ---------------------------------------------------------------------------

void testSignalRemoved(const std::vector<ModeCase>& modes) {
    std::printf("=== 5: signal removed for 1 s ===\n");
    const ModeCase& q = modes[0];
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode, q.mode);
    CarrierTx tx(cfg);
    Packets pk(0x51600000u);
    const Sig s = transmit(tx, pk, 70);
    const size_t fs = carrierFrameSamples(cfg);
    const size_t gone_from = 25 * fs + fs / 3;                 // mid-frame
    const size_t gone_to   = gone_from + cfg.ofdm.sample_rate; // 1 s
    ComplexBuf x = s.x;
    for (size_t i = gone_from; i < gone_to && i < x.size(); ++i) x[i] = ComplexSample(0.f, 0.f);
    // High SNR: the noise alone must sit more than 20 dB below the signal for the
    // signal-gone rule to apply.
    addNoise(x, sigma2For(cfg, 35.0), 0x5160u);
    CarrierRx rx(cfg);
    feedChunks(rx, x, 4800);
    const RxOut o = finish(rx, pk.sent);
    // The first frame whose preamble starts after the signal came back: the
    // receiver can lock from there. Frame f's preamble is at the start of
    // frame f when f is a multiple of the cadence; walk the stream by samples.
    const size_t P = cfg.preamble_every_frames;
    const size_t ps = carrierPreambleSamples(cfg);
    size_t back_frame = 0;
    {
        size_t pos = 0;
        for (size_t f = 0; f < s.frames; ++f) {
            if (f % P == 0) {
                if (pos >= gone_to) { back_frame = f; break; }
                pos += ps;
            }
            pos += fs;
        }
    }
    size_t ok_frames = 0;
    for (const auto& f : o.frames) if (f.link.codewords_ok > 0) ++ok_frames;
    char msg[300];
    std::snprintf(msg, sizeof msg,
        "lost %llu (signal gone %llu, last loss %d), acquisitions %llu, %zu packets of %zu sent, %zu corrupt, state %s, "
        "first frame back %zu, %zu frames decoded, frames_skipped %llu",
        (unsigned long long)o.st.locks_lost, (unsigned long long)o.st.signal_gone, (int)o.loss,
        (unsigned long long)o.st.acquisitions, o.d.ids.size(), pk.sent.size(), o.d.corrupt,
        o.state == CarrierRxState::Locked ? "locked" : "searching", back_frame, ok_frames,
        (unsigned long long)o.st.frames_skipped);
    std::printf("  %s\n", msg);
    check(o.st.signal_gone == 1 && o.st.locks_lost == 1, "dropped as SignalGone exactly once");
    check(o.st.acquisitions == 2 && o.state == CarrierRxState::Locked, "re-acquired at the next preamble and locked at the end");
    check(o.d.corrupt == 0 && o.d.in_order, "no corrupt packet, order kept");
    // Every frame from the first preamble after the return decodes, and the
    // packets they carry come back: the newest delivered packet is within the
    // last 4 frames' worth of what was sent (the transmit queue is kept two
    // frames ahead, so the last 2 frames' packets are never on air).
    const size_t after_back = s.frames - back_frame;
    size_t tail_ok = 0;
    for (size_t i = o.frames.size() >= after_back ? o.frames.size() - after_back : 0; i < o.frames.size(); ++i)
        if (o.frames[i].link.codewords_ok > 0) ++tail_ok;
    check(back_frame > 0 && tail_ok == std::min(after_back, o.frames.size()),
          "every frame from the first preamble after the return decodes");
    const size_t per_frame_pk = pk.sent.size() / (s.frames + 2) + 1;
    check(!o.d.ids.empty() && o.d.ids.back() + 4 * per_frame_pk >= pk.sent.size(),
          "packets resume: the newest delivered is within 4 frames of the newest sent");
    // The frames that passed with no lock are estimated from the samples consumed:
    // the silence lasts 9.8 frames and the wait for the next preamble the rest.
    check(o.st.frames_skipped >= 5 && o.st.frames_skipped <= back_frame - 25 + 1,
          "frames_skipped is the frames that passed with no lock, not one per loss");
}

void testSamplesDropped(const std::vector<ModeCase>& modes) {
    std::printf("=== 6: 37 samples dropped ===\n");
    const ModeCase& q = modes[0];
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode, q.mode);
    for (bool notify : {false, true}) {
        CarrierTx tx(cfg);
        Packets pk(0x37000000u + (notify ? 1u : 0u));
        const Sig s = transmit(tx, pk, 90);
        const size_t fs = carrierFrameSamples(cfg);
        const size_t hole = 25 * fs + fs / 2;   // 25 frames in; preambles are at 0, 10, 20 and 30 frames
        ComplexBuf x(s.x.begin(), s.x.begin() + static_cast<ptrdiff_t>(hole));
        x.insert(x.end(), s.x.begin() + static_cast<ptrdiff_t>(hole + 37), s.x.end());
        addNoise(x, sigma2For(cfg, q.loss1_db + 3.0), 0x3737u);
        CarrierRx rx(cfg);
        feedChunks(rx, ComplexBuf(x.begin(), x.begin() + static_cast<ptrdiff_t>(hole)), 4800);
        const size_t acq_before = rx.stats().acquisitions;
        if (notify) rx.notifySamplesLost();
        const CarrierRxState st_after_notice = rx.state();
        feedChunks(rx, ComplexBuf(x.begin() + static_cast<ptrdiff_t>(hole), x.end()), 4800);
        const RxOut o = finish(rx, pk.sent);
        char msg[300];
        std::snprintf(msg, sizeof msg,
            "%s: lost %llu (last loss %d), acquisitions %llu, state %s, %zu packets of %zu sent, %zu corrupt",
            notify ? "with notice" : "no notice", (unsigned long long)o.st.locks_lost, (int)o.loss,
            (unsigned long long)o.st.acquisitions, o.state == CarrierRxState::Locked ? "locked" : "searching",
            o.d.ids.size(), pk.sent.size(), o.d.corrupt);
        std::printf("  %s\n", msg);
        {
            std::string fl;
            for (size_t i = 0; i < o.frames.size(); ++i)
                if (o.frames[i].link.codewords_ok == 0) fl += " " + std::to_string(i);
            std::printf("    frames cut %zu, failed frames:%s\n", o.frames.size(), fl.empty() ? " none" : fl.c_str());
        }
        check(acq_before == 1, "locked before the hole");
        if (notify) {
            check(st_after_notice == CarrierRxState::Searching && o.loss == CarrierLockLoss::SamplesLost,
                  "notifySamplesLost() drops the lock as SamplesLost");
            // Recovery at the very next preamble: 30 frames in, i.e. the frames from
            // the hole to there are lost and nothing after it is.
        }
        if (notify) {
            check(o.st.locks_lost == 1, "lock lost with notice");
            check(o.st.acquisitions == 2 && o.state == CarrierRxState::Locked, "re-acquired and locked at the end");
            // The next preamble is at frame 30 of 90: frames cut = 25 before the hole
            // plus the 60 from frame 30 on (the last one may still be short).
            check(o.frames.size() >= 25 + 59, "re-acquired at the very next preamble");
        } else {
            // The frames after the hole are 37 samples early (more than half the cyclic
            // prefix of 32, inside the two cyclic prefixes the periodic check reaches),
            // so the periodic preamble is not where the count says it is: the receiver
            // finds it there, moves the window to it, and keeps the lock. Measured: 5
            // frames fail (25 to 29, the frames up to the preamble at 30), 0 locks
            // lost, 1 window move, 1 acquisition. (Before the check reached two cyclic
            // prefixes: 1 lock lost as SamplesLost, 2 acquisitions, the same 5 frames.)
            // The gate is one preamble cadence; it was 20 frames (the no-frame limit
            // allowed 43) before the receiver checked the periodic preamble.
            size_t failed = 0;
            for (const auto& f : o.frames) if (f.link.codewords_ok == 0) ++failed;
            std::printf("    lock %s; %zu frames failed; window moved back %llu times\n",
                        o.st.locks_lost ? "lost and re-acquired" : "kept", failed, (unsigned long long)o.st.window_realigned);
            check(o.state == CarrierRxState::Locked && failed <= cfg.preamble_every_frames,
                  "recovered at the next preamble: at most one cadence of frames fail");
            check(o.st.locks_lost == 0 && o.st.window_realigned == 1,
                  "the displaced preamble, inside the check's reach, moves the window once and keeps the lock");
        }
        check(o.d.corrupt == 0 && o.d.in_order, "no corrupt packet, order kept");
        // Frames after the recovery all decode: the last 20 frames.
        size_t tail_ok = 0, tail_n = 0;
        for (size_t i = o.frames.size() >= 20 ? o.frames.size() - 20 : 0; i < o.frames.size(); ++i) {
            ++tail_n; if (o.frames[i].link.codewords_ok > 0) ++tail_ok;
        }
        check(tail_ok == tail_n && tail_n > 0, "the last 20 frames decode");
        if (notify) {
            // Count frames lost: those between the hole and the next preamble (frame 30).
            // Frames reported are the locked ones only; the number after the loss
            // that failed must be zero.
            size_t failed = 0;
            for (const auto& f : o.frames) if (f.link.codewords_ok == 0) ++failed;
            check(failed == 0, "with notice no frame fails (the lock is dropped before the bad frames)");
        }
    }
}

// ---------------------------------------------------------------------------
// 7. Transmitter restart
// ---------------------------------------------------------------------------

void testTxRestart(const std::vector<ModeCase>& modes) {
    std::printf("=== 7: transmitter restart while locked ===\n");
    const ModeCase& q = modes[0];
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode, q.mode);
    const size_t P = cfg.preamble_every_frames;
    CarrierTx tx1(cfg);
    Packets pk1(0x7E510001u);
    Sig a = transmit(tx1, pk1, 2 * P);          // the receiver expects a preamble at frame 2P
    CarrierTx tx2(cfg);                         // counter back to 0, first frame carries a preamble
    Packets pk2(0x7E510002u);
    Sig b = transmit(tx2, pk2, 3 * P);
    ComplexBuf x = a.x;
    x.insert(x.end(), b.x.begin(), b.x.end());
    addNoise(x, sigma2For(cfg, q.loss1_db + 3.0), 0x7E51u);
    CarrierRx rx(cfg);
    feedChunks(rx, x, 4800);
    const auto st = rx.stats();
    const auto frames = rx.takeFrames();
    size_t failed_after = 0;
    for (size_t i = 2 * P; i < frames.size(); ++i) if (frames[i].link.codewords_ok == 0) ++failed_after;
    size_t failed_before = 0;
    for (size_t i = 0; i < 2 * P && i < frames.size(); ++i) if (frames[i].link.codewords_ok == 0) ++failed_before;
    char msg[240];
    std::snprintf(msg, sizeof msg, "%zu frames cut (%zu sent), failed before %zu, after the restart %zu, acquisitions %llu, lost %llu",
                  frames.size(), 5 * P, failed_before, failed_after, (unsigned long long)st.acquisitions,
                  (unsigned long long)st.locks_lost);
    std::printf("  %s\n", msg);
    check(frames.size() == 5 * P, "every frame was cut");
    check(failed_before == 0, "no failed frame before the restart");
    check(failed_after <= 1, "at most one frame lost at the restart");
    check(st.acquisitions == 1 && st.locks_lost == 0, "no lock loss");

    // Off the receiver's cadence: reset() and markDiscontinuity() after
    // frames the receiver does not expect a preamble at. The transmitter's new
    // preamble is not where the receiver's count puts one; the receiver finds
    // that out at its next expected preamble and takes the transmitter's next
    // one, so at most one cadence of frames is lost. Measured (QPSK 1/2,
    // cadence 10): restart after frame 11, 15, 25, 27, 38 lost 9, 5, 5, 3, 2
    // frames, 1 lock loss each; the receiver took 4.4 to 5.6 s (43 to 55
    // frames) before it checked the preamble.
    for (int kind = 0; kind < 2; ++kind) {
        for (size_t k : {size_t(11), size_t(15), size_t(25), size_t(27), size_t(38)}) {
            CarrierTx t1(cfg);
            Packets p1(0x7E520001u + static_cast<uint32_t>(k));
            Sig a1 = transmit(t1, p1, k);
            if (kind == 0) t1.reset(); else t1.markDiscontinuity();
            const Sig b1 = transmit(t1, p1, 5 * P);
            ComplexBuf y = a1.x;
            y.insert(y.end(), b1.x.begin(), b1.x.end());
            addNoise(y, sigma2For(cfg, q.loss1_db + 3.0), 0x7E52u + static_cast<uint32_t>(k));
            CarrierRx rx1(cfg);
            feedChunks(rx1, y, 4800);
            const auto fr1 = rx1.takeFrames();
            size_t failed1 = 0;
            for (const auto& f : fr1) if (f.link.codewords_ok == 0) ++failed1;
            size_t tail_ok1 = 0;
            for (size_t i = fr1.size() >= 20 ? fr1.size() - 20 : 0; i < fr1.size(); ++i)
                if (fr1[i].link.codewords_ok > 0) ++tail_ok1;
            char m1[240];
            std::snprintf(m1, sizeof m1, "%s after frame %zu: %zu frames failed (cadence %zu), acquisitions %llu, lost %llu",
                          kind == 0 ? "reset()" : "markDiscontinuity()", k, failed1, P,
                          (unsigned long long)rx1.stats().acquisitions, (unsigned long long)rx1.stats().locks_lost);
            std::printf("  %s\n", m1);
            check(failed1 <= P && tail_ok1 == std::min<size_t>(20, fr1.size()) && rx1.stats().locks_lost <= 1, m1);
        }
    }
}

// ---------------------------------------------------------------------------
// 12. Unreported slips do not trap the receiver
// ---------------------------------------------------------------------------

// One run: 200 frames, an unreported drop of `slip` samples at frame 15.5,
// noise at `esn0_db`, input in chunks of `chunk` samples.
struct SlipRun { size_t failed = 0, acq = 0, lost = 0, cadence = 0, tail_ok = 0, tail_n = 0, corrupt = 0; bool locked = false; };

SlipRun slipRun(const CarrierLinkConfig& cfg, long slip, double esn0_db, uint32_t seed, size_t chunk) {
    CarrierTx tx(cfg);
    Packets pk(0x5110000u + seed);
    const Sig s = transmit(tx, pk, 200);
    const size_t P = cfg.preamble_every_frames;
    const size_t fs = carrierFrameSamples(cfg), ps = carrierPreambleSamples(cfg);
    // The hole is in the middle of frame 15, after the preambles of frames 0,
    // P, 2P, ... up to 15.
    const size_t n_pre = P ? 15 / P + 1 : 1;
    const size_t at = 15 * fs + fs / 2 + n_pre * ps;
    ComplexBuf x(s.x.begin(), s.x.begin() + static_cast<ptrdiff_t>(at));
    if (slip > 0) {
        x.insert(x.end(), s.x.begin() + static_cast<ptrdiff_t>(at) + slip, s.x.end());
    } else {   // a repeat: the last -slip samples again
        x.insert(x.end(), s.x.begin() + static_cast<ptrdiff_t>(at) + slip, s.x.begin() + static_cast<ptrdiff_t>(at));
        x.insert(x.end(), s.x.begin() + static_cast<ptrdiff_t>(at), s.x.end());
    }
    addNoise(x, sigma2For(cfg, esn0_db), seed);
    CarrierRx rx(cfg);
    for (size_t i = 0; i < x.size(); i += chunk)
        rx.process(x.data() + i, std::min(chunk, x.size() - i));
    const RxOut o = finish(rx, pk.sent);
    SlipRun r;
    for (const auto& f : o.frames) if (f.link.codewords_ok == 0) ++r.failed;
    for (size_t i = o.frames.size() >= 20 ? o.frames.size() - 20 : 0; i < o.frames.size(); ++i) {
        ++r.tail_n; if (o.frames[i].link.codewords_ok > 0) ++r.tail_ok;
    }
    r.acq = o.st.acquisitions; r.lost = o.st.locks_lost; r.cadence = P; r.corrupt = o.d.corrupt;
    r.locked = o.state == CarrierRxState::Locked;
    return r;
}

void testSlipRecovery(const std::vector<ModeCase>& modes) {
    std::printf("=== 12: unreported slips do not trap the receiver ===\n");
    // The failure this guards: FFT 256 at 48 kHz, floor mode BPSK 1/2 x4 (300 ms
    // frames, preamble every 3 frames, no-frame limit 15), one unreported drop
    // of 150 samples at frame 15.5, noise 20 dB below the signal. The receiver
    // re-acquired at the same phase of the transmitted stream every time: the
    // window opened inside the preamble's short block, the detector put the
    // preamble's start at the window's first sample, the narrow search found a
    // sidelobe of 0.47 (above the 0.45 floor) and the lock on it lasted the
    // no-frame limit. 184 of 185 frames lost, 12 lock losses, 55 s. Measured
    // after the fix (every run below): 3 frames fail (one cadence), 1 lock
    // loss, 2 acquisitions. The failure was seen with 8 PLS copies (50-symbol,
    // 300 ms frames); mode 0 now has 6 copies (the PLS rule is met with 6) and
    // its frame is 48 symbols (288 ms), the same payload, so the gates below
    // run on that plan.
    const ModeCase& floor_mode = modes[2];                       // BPSK 1/2 x4
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), floor_mode.mode, floor_mode.mode);
    check(cfg.frame.symbols_per_frame == 48 && cfg.preamble_every_frames == 3,
          "the plan of the failure with 6 PLS copies: 48-symbol frames, a preamble every 3 frames");
    size_t worst = 0, runs = 0, bad = 0;
    auto gate = [&](const CarrierLinkConfig& c, const char* what, long slip, double esn0, uint32_t seed, size_t chunk) {
        const SlipRun r = slipRun(c, slip, esn0, seed, chunk);
        ++runs;
        worst = std::max(worst, r.failed);
        const bool ok = r.failed <= r.cadence && r.locked && r.lost <= 1 && r.tail_ok == r.tail_n &&
                        r.tail_n > 0 && r.corrupt == 0;
        if (!ok) {
            ++bad;
            std::printf("  [FAIL] %s: slip %ld, Es/N0 %.1f dB, seed %u, chunk %zu: %zu frames failed (cadence %zu), acq %zu, lost %zu, last 20: %zu/%zu, %zu corrupt, %s\n",
                        what, slip, esn0, seed, chunk, r.failed, r.cadence, r.acq, r.lost, r.tail_ok, r.tail_n, r.corrupt,
                        r.locked ? "locked" : "searching");
        }
        check(ok, std::string(what) + ": recovers within one cadence");
    };
    // The failing case, at a high Es/N0 and at the mode's 1 % loss point + 3 dB:
    // three noise seeds, three chunk sizes.
    for (uint32_t seed : {3u, 4u, 5u})
        for (size_t chunk : {size_t(1000), size_t(4800), size_t(100000000)}) {
            gate(cfg, "floor mode, slip 150, high SNR", 150, 20.0, seed, chunk);
            gate(cfg, "floor mode, slip 150, 1 % point + 3 dB", 150, floor_mode.loss1_db + 3.0, seed, chunk);
        }
    // Other slip sizes, both directions.
    for (long slip : {60L, 100L, 200L, 250L, 300L, 500L, -150L})
        gate(cfg, "floor mode", slip, floor_mode.loss1_db + 3.0, 3u, 4800);
    // The other two floors.
    for (uint8_t fm : {uint8_t(48), uint8_t(8)}) {
        const CarrierLinkConfig c2 = makeCfg(defaultOfdm(), fm, fm);
        for (long slip : {150L, 500L})
            gate(c2, fm == 48 ? "floor mode 48" : "floor mode 8", slip, 12.0, 3u, 4800);
    }
    std::printf("  %zu runs, worst %zu failed frames (cadence %u), %zu outside the gate\n", runs, worst, cfg.preamble_every_frames, bad);
}

// ---------------------------------------------------------------------------
// 13. Configurations with long frames and large FFTs
// ---------------------------------------------------------------------------

void testBigConfigs() {
    std::printf("=== 13: long frames, large FFT ===\n");
    // Every configuration validateCarrierLinkConfig accepts must decode: the
    // receive buffer is sized from the configuration (a fixed 2 s never held a
    // 9.7 s frame, nor the 116,736-sample acquisition window of FFT 8192 at
    // 48 kHz). Before: 0 frames cut, one lock loss per call, forever.
    struct Case { const char* name; OFDMParams o; uint8_t floor_mode; size_t frames; };
    std::vector<Case> cases;
    {   // 8 carriers, floor mode 0: the longest frame a plan can have.
        OFDMParams o; o.fft_size = 256; o.sample_rate = 48000; o.explicit_runs = {run(8, 8)};
        cases.push_back({"FFT 256, one run of 8 carriers, floor mode 0 (9.7 s frames)", o, 0, 4});
    }
    {   // 12 carriers: second long-frame plan, 6.4 s.
        OFDMParams o; o.fft_size = 256; o.sample_rate = 48000; o.explicit_runs = {run(8, 12)};
        cases.push_back({"FFT 256, one run of 12 carriers, floor mode 0 (6.4 s frames)", o, 0, 4});
    }
    {
        OFDMParams o; o.fft_size = 8192; o.sample_rate = 48000;
        cases.push_back({"FFT 8192 at 48 kHz, floor QPSK 1/2", o, static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)), 8});
    }
    {
        OFDMParams o; o.fft_size = 16384; o.sample_rate = 96000;
        cases.push_back({"FFT 16384 at 96 kHz, floor QPSK 1/2", o, static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)), 6});
    }
    for (const Case& c : cases) {
        CarrierLinkConfig cfg;
        try {
            // The preamble's long symbols follow the floor mode (a block of 2
            // on 6 or 10 data carriers cannot reach the acquisition threshold).
            cfg = makeCarrierLinkConfig(c.o, c.floor_mode, 0.100, 1.0, c.floor_mode);
        } catch (const std::exception& e) {
            std::printf("  [FAIL] %s: refused: %s\n", c.name, e.what());
            check(false, std::string(c.name) + " builds");
            continue;
        }
        const std::string why = validateCarrierLinkConfig(cfg);
        check(why.empty(), std::string(c.name) + " validates");
        if (!why.empty()) continue;
        // Three noise seeds: with the first, FFT 16384 at 96 kHz (a window of
        // three preambles holds two, 77,824 samples each, 170k apart) went to
        // the second preamble and decoded 1 of 6 frames; seeds 11 and 3 went
        // to the first. Measured after the earliest-preamble rule in
        // acquire(): 6 of 6 with all three.
        for (const uint32_t seed : {0xB16Cu, 11u, 3u}) {
        CarrierTx tx(cfg);
        Packets pk(0xB16C0000u + static_cast<uint32_t>(c.floor_mode));
        Sig s = transmit(tx, pk, c.frames);
        addNoise(s.x, sigma2For(cfg, 30.0), seed);
        // A burst needs trailing samples: the acquisition window is 3 preambles
        // (carrier_link.hpp, CarrierRx::process).
        s.x.insert(s.x.end(), 3 * carrierPreambleSamples(cfg), ComplexSample(0.f, 0.f));
        CarrierRx rx(cfg);
        feedChunks(rx, s.x, 4800);
        const RxOut o = finish(rx, pk.sent);
        size_t ok_frames = 0;
        for (const auto& f : o.frames) if (f.link.codewords_ok > 0) ++ok_frames;
        char msg[300];
        std::snprintf(msg, sizeof msg, "%s, seed %u: frame %.2f s, %zu frames sent, %zu decoded, %zu packets back, %zu corrupt, %llu acquisitions",
                      c.name, seed, double(carrierFrameSamples(cfg)) / cfg.ofdm.sample_rate, c.frames, ok_frames,
                      o.d.ids.size(), o.d.corrupt, (unsigned long long)o.st.acquisitions);
        std::printf("  %s\n", msg);
        check(ok_frames == c.frames && o.st.acquisitions == 1 && o.d.corrupt == 0 && o.d.in_order && !o.d.ids.empty(), msg);
        }
    }
    // A configuration no receiver should be asked to hold is refused with a
    // sentence that says what to change. One run of n carriers at FFT 256,
    // 48 kHz, floor mode 0 (frame length measured by building each): 4
    // carriers have no frame of up to 4096 symbols that holds a codeword (the
    // search limit), 5 carriers need 3136 symbols (18.8 s), 6 need 2352
    // (14.1 s), both over kCarrierMaxFrameSeconds (12 s), and 7 need 1882
    // (11.3 s), which is accepted. (With 8 PLS copies, the value before the
    // copy count of mode 0 was cut to 6: 3222, 2416 and 1933 symbols.)
    {
        auto build = [](int nc, bool& threw, std::string& what, size_t& S) {
            OFDMParams o; o.fft_size = 256; o.sample_rate = 48000; o.explicit_runs = {run(8, nc)};
            threw = false; what.clear(); S = 0;
            try { S = makeCarrierLinkConfig(o, 0, 0.100, 1.0).frame.symbols_per_frame; }
            catch (const std::invalid_argument& e) { threw = true; what = e.what(); }
        };
        bool threw; std::string what; size_t S;
        build(4, threw, what, S);
        std::printf("  4 carriers, floor mode 0: %s\n", threw ? what.c_str() : "built");
        // The preamble rule refuses first at 4 carriers (2 data carriers): 16
        // long symbols read at most 32 against the 2 x ln(4 K H / 1e-6) = 44.9
        // the search threshold needs. 5 carriers (3 data carriers, 48) pass it
        // at 16 long symbols and are refused for the frame time, like 6 (the
        // threshold followed the search's 1e-6 and 89 hypotheses; it was
        // ln(4 K / 1e-9), which refused 5 carriers as unacquirable).
        check(threw && what.find("too few for a preamble the receiver can acquire") != std::string::npos &&
              what.find("Widen the carrier") != std::string::npos,
              "4 carriers: no preamble the receiver can acquire, refused with an actionable sentence");
        build(5, threw, what, S);
        std::printf("  5 carriers, floor mode 0: %s\n", threw ? what.c_str() : "built");
        check(threw && what.find("longer than the 12 s") != std::string::npos &&
              what.find("Widen the carrier") != std::string::npos,
              "5 carriers: a frame beyond kCarrierMaxFrameSeconds is refused with an actionable sentence");
        build(6, threw, what, S);
        std::printf("  6 carriers, floor mode 0: %s\n", threw ? what.c_str() : "built");
        check(threw && what.find("longer than the 12 s") != std::string::npos &&
              what.find("Widen the carrier") != std::string::npos,
              "6 carriers: a frame beyond kCarrierMaxFrameSeconds is refused with an actionable sentence");
        build(7, threw, what, S);
        check(!threw && S == 1882, "7 carriers: an 11.3 s frame (1882 symbols) is accepted");
        OFDMParams o2; o2.fft_size = 256; o2.sample_rate = 48000;
        CarrierLinkConfig c2 = makeCarrierLinkConfig(o2, 8, 0.100, 1.0);
        c2.frame.symbols_per_frame = 3000;   // 18 s
        const std::string why = validateCarrierLinkConfig(c2);
        check(!why.empty() && why.find("longer than") != std::string::npos,
              "validateCarrierLinkConfig refuses an 18 s frame");
    }
}

// ---------------------------------------------------------------------------
// 10. max_frames, dropLock(), reset()
// ---------------------------------------------------------------------------

void testControls(const std::vector<ModeCase>& modes) {
    std::printf("=== 10: max_frames, dropLock, reset ===\n");
    const ModeCase& q = modes[0];
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode, q.mode);
    CarrierTx tx(cfg);
    Packets pk(0xC0DE0000u);
    const Sig s = transmit(tx, pk, 45);
    const size_t P = cfg.preamble_every_frames;

    // max_frames: pushes of 1.5 s (under the 2 s cap), one frame per call, drained
    // with empty calls.
    CarrierRx a(cfg);
    const size_t push = cfg.ofdm.sample_rate * 3 / 2;
    size_t total = 0;
    bool first_ok = true, rest_buffered = true;
    for (size_t pos = 0; pos < s.x.size(); pos += push) {
        const size_t n = std::min(push, s.x.size() - pos);
        const size_t got = a.process(s.x.data() + pos, n, 1);
        if (pos == 0 && got != 1) first_ok = false;
        if (pos == 0 && a.buffered() <= carrierFrameSamples(cfg)) rest_buffered = false;
        total += got;
        for (int guard = 0; guard < 1000; ++guard) {
            const size_t m = a.process(nullptr, 0, 1);
            if (m == 0) break;
            total += m;
        }
    }
    check(first_ok, "process(max_frames = 1) decodes one frame");
    check(rest_buffered, "the rest stays buffered");
    CarrierRx b(cfg);
    b.process(s.x.data(), s.x.size());
    check(total == b.stats().frames && a.stats().codewords_ok == b.stats().codewords_ok,
          "frame by frame gives what one call gives (" + std::to_string(total) + " frames)");
    const Delivered da = collect(a, pk.sent), db = collect(b, pk.sent);
    check(da.ids == db.ids && !da.ids.empty(), "same packets");

    // dropLock(): searching until the next preamble, then packets resume.
    CarrierRx c(cfg);
    const size_t fs = carrierFrameSamples(cfg);
    const size_t cut = (P + 3) * fs;
    c.process(s.x.data(), cut);
    check(c.state() == CarrierRxState::Locked, "locked before dropLock");
    c.dropLock();
    check(c.state() == CarrierRxState::Searching && c.lastLockLoss() == CarrierLockLoss::Requested, "dropLock() searches, reason Requested");
    c.process(s.x.data() + cut, s.x.size() - cut);
    check(c.state() == CarrierRxState::Locked && c.stats().acquisitions == 2 && c.stats().locks_lost == 1,
          "re-acquired at the next preamble");
    const Delivered dc = collect(c, pk.sent);
    check(dc.corrupt == 0 && dc.in_order && dc.ids.size() > 10, "packets resume, none corrupt");

    // reset(): as new.
    c.reset();
    check(c.state() == CarrierRxState::Searching && c.stats().frames == 0 && c.buffered() == 0 && !c.lastMode().valid,
          "reset() leaves a clean receiver");
    c.process(s.x.data(), s.x.size());
    const Delivered dd = collect(c, pk.sent);
    check(dd.ids == db.ids, "after reset() the same stream gives the same packets");

    // The 2 s cap: pushing 3 s with max_frames = 1 drops the oldest samples, which
    // is a hole in a locked stream.
    CarrierRx e(cfg);
    e.process(s.x.data(), cfg.ofdm.sample_rate * 3, 1);
    check(e.buffered() <= static_cast<size_t>(cfg.ofdm.sample_rate) * 2, "buffer capped at 2 s");
    check(e.lastLockLoss() == CarrierLockLoss::SamplesLost && e.stats().locks_lost == 1, "the cap is reported as SamplesLost");
}

// ---------------------------------------------------------------------------
// 8. Pure noise
// ---------------------------------------------------------------------------

void testNoise() {
    std::printf("=== 8: 60 s of pure noise ===\n");
    for (const char* which : {"default FFT 256"}) {
        const CarrierLinkConfig cfg = makeCfg(defaultOfdm(),
            static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)),
            static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)));
        CarrierRx rx(cfg);
        std::mt19937 rng(0xA015E);
        std::normal_distribution<float> nd(0.f, 0.3f);
        ComplexBuf chunk(4800);
        const size_t total = static_cast<size_t>(cfg.ofdm.sample_rate) * 60;
        for (size_t done = 0; done < total; done += chunk.size()) {
            for (auto& s : chunk) s = ComplexSample(nd(rng), nd(rng));
            rx.process(chunk.data(), chunk.size());
        }
        LinkPacket p;
        size_t packets = 0;
        while (rx.pop(p)) ++packets;
        const auto st = rx.stats();
        std::printf("  %s: false acquisitions %llu in 60 s, frames cut %llu, locks lost %llu, packets %zu\n",
                    which, (unsigned long long)st.acquisitions, (unsigned long long)st.frames,
                    (unsigned long long)st.locks_lost, packets);
        check(packets == 0, "no packet from noise");
    }
}

// ---------------------------------------------------------------------------
// 9. Mode changes
// ---------------------------------------------------------------------------

void testModeChange() {
    std::printf("=== 9: setMode mid-stream ===\n");
    const uint8_t m_bpsk4 = static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_2, 4));
    const uint8_t m_qpsk  = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const uint8_t m_q16   = static_cast<uint8_t>(findMode(Modulation::QAM16, FECRate::Rate_1_2, 1));
    const uint8_t m_q64   = static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_2_3, 1));
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), m_bpsk4, m_qpsk);
    CarrierTx tx(cfg);
    Packets pk(0x30DE0000u);
    const uint8_t seq[] = { m_qpsk, m_q64, m_bpsk4, m_q16, m_qpsk, m_q64 };
    Sig s;
    std::vector<uint8_t> sent_mode;
    for (uint8_t m : seq) {
        if (!tx.setMode(m)) { check(false, "setMode refused a mode of the sequence"); return; }
        for (int f = 0; f < 6; ++f) {
            pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
            tx.emitFrame(s.x);
            sent_mode.push_back(m);
        }
    }
    ComplexBuf x = s.x;
    addNoise(x, sigma2For(cfg, 28.0), 0x30DEu);
    CarrierRx rx(cfg);
    feedChunks(rx, x, 4800);
    const RxOut o = finish(rx, pk.sent);
    size_t failed = 0, wrong_mode = 0;
    for (size_t i = 0; i < o.frames.size(); ++i) {
        if (o.frames[i].link.codewords_ok == 0) ++failed;
        else if (i < sent_mode.size() && o.frames[i].link.mode_used != sent_mode[i]) ++wrong_mode;
    }
    bool contiguous = !o.d.ids.empty();
    for (size_t i = 0; i < o.d.ids.size(); ++i) if (o.d.ids[i] != i) { contiguous = false; break; }
    char msg[260];
    std::snprintf(msg, sizeof msg, "%zu frames, %zu failed, %zu in the wrong mode, %zu packets (%s), %zu corrupt, lastMode %u",
                  o.frames.size(), failed, wrong_mode, o.d.ids.size(), contiguous ? "contiguous" : "GAPS",
                  o.d.corrupt, (unsigned)rx.lastMode().mode);
    std::printf("  %s\n", msg);
    check(o.frames.size() == sent_mode.size(), "every frame was cut");
    check(failed == 0 && wrong_mode == 0, "no lost frame across five mode changes");
    check(contiguous && o.d.corrupt == 0, "every packet comes back in order");
    check(rx.lastMode().valid && rx.lastMode().mode == m_q64, "lastMode() is the last decoded mode");
}

// ---------------------------------------------------------------------------
// Loss points at the cell level (`--losspoints`)
// ---------------------------------------------------------------------------

// Diagnostic switches for --probe and --ofdmloss: GW_PROBE_OFF holds letters, p = phase
// tracker, t = fine timing, m = Wiener estimator off.
void probeFlags(CarrierLinkConfig& rc) {
    if (const char* f = std::getenv("GW_PROBE_OFF")) {
        if (std::strchr(f, 'p')) rc.phase_tracker = false;
        if (std::strchr(f, 't')) rc.fine_timing = false;
        if (std::strchr(f, 'm')) rc.use_mmse = false;
    }
}

// carrier_link_test --probe <mode case 0..3> <Es/N0 dB> [seed]: one noisy run with the
// per-frame outcome printed. For finding where a mode stops decoding through OFDM.
int probe(int which, double esn0, uint32_t seed, double delay) {
    const std::vector<ModeCase> modes = modeCases();
    const ModeCase& mc = modes[static_cast<size_t>(which)];
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), mc.mode, mc.mode);
    CarrierTx tx(cfg);
    Packets pk(0x9B0BE000u + seed);
    const Sig s = transmit(tx, pk, 120);
    ComplexBuf x = fracDelay(s.x, delay);
    addNoise(x, sigma2For(cfg, esn0), seed);
    CarrierLinkConfig rc = cfg;
    probeFlags(rc);
    CarrierRx rx(rc);
    feedChunks(rx, x, 4800);
    const auto st = rx.stats();
    const auto frames = rx.takeFrames();
    std::string fl;
    for (size_t i = 0; i < frames.size(); ++i) {
        const auto& f = frames[i].link;
        if (f.codewords_ok < f.codewords || f.codewords == 0)
            fl += " " + std::to_string(i) + (f.pls_ok ? "" : "n");
    }
    std::printf("%s Es/N0 %.2f: acq %llu lost %llu, frames %llu, codewords %llu/%llu, pls failed %llu, window %.1f, snr est %.1f, first frame snr %.1f\n  bad frames:%s\n",
                mc.name, esn0, (unsigned long long)st.acquisitions, (unsigned long long)st.locks_lost,
                (unsigned long long)st.frames, (unsigned long long)st.codewords_ok, (unsigned long long)st.codewords,
                (unsigned long long)st.pls_failed, (double)rx.windowDelaySamples(), (double)rx.snrDb(),
                frames.empty() ? 0.0 : (double)frames[0].snr_db, fl.c_str());
    return 0;
}

// carrier_link_test --ofdmloss: the same 1 % point measured through CarrierTx, noise,
// and CarrierRx (default plan, no other impairment, 0.5 dB steps from the cell-level
// point up, at least 400 codewords a point). The difference to the cell-level point is
// what the OFDM chain (channel estimate from the preamble, equalization) costs.
int measureOfdmLoss() {
    const std::vector<ModeCase> modes = modeCases();
    const double cell[4] = { kCell1.qpsk_half, kCell1.qam64_23, kCell1.bpsk_half_x4, kCell1.lowrate_bpsk_14 };
    for (size_t mi = 0; mi < modes.size(); ++mi) {
        const ModeCase& mc = modes[mi];
        const double cell1_db = cell[mi];
        const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), mc.mode, mc.mode);
        const LinkFrameGeometry g = linkFrameGeometry(cfg.frame, mc.mode);
        const size_t frames = std::max<size_t>(60, (400 + g.codewords - 1) / g.codewords);
        CarrierTx tx(cfg);
        Packets pk(0x0FD30000u + mc.mode);
        const Sig s = transmit(tx, pk, frames);
        std::printf("%-18s mode %2u (%zu codewords a frame, %zu frames):", mc.name, (unsigned)mc.mode, g.codewords, frames);
        std::vector<std::pair<double, double>> pts;
        int quiet = 0;
        for (int k = 0; k < 24; ++k) {
            const double snr = cell1_db - 0.5 + 0.5 * k;
            ComplexBuf x = s.x;
            addNoise(x, sigma2For(cfg, snr), 0x0FD3u + static_cast<uint32_t>(k));
            CarrierLinkConfig rc = cfg;
            probeFlags(rc);
            CarrierRx rx(rc);
            feedChunks(rx, x, 4800);
            const auto st = rx.stats();
            const double loss = st.codewords ? 1.0 - static_cast<double>(st.codewords_ok) / static_cast<double>(st.codewords) : 1.0;
            std::printf(" %.2f:%.3f(%llu)", snr, loss, (unsigned long long)st.acquisitions);
            pts.emplace_back(snr, loss);
            if (loss <= 0.0) { if (++quiet >= 2) break; } else quiet = 0;
        }
        double at1 = std::nan("");
        for (size_t i = 1; i < pts.size(); ++i) {
            if (pts[i - 1].second > 0.01 && pts[i].second <= 0.01) {
                if (pts[i].second <= 0.0) { at1 = pts[i].first; break; }
                const double l0 = std::log10(pts[i - 1].second), l1 = std::log10(pts[i].second);
                at1 = pts[i - 1].first + (std::log10(0.01) - l0) / (l1 - l0) * (pts[i].first - pts[i - 1].first);
                break;
            }
        }
        std::printf("\n  -> 1 %% through OFDM at %.2f dB (cell level %.2f dB)\n", at1, mc.loss1_db);
    }
    return 0;
}

int measureLossPoints() {
    struct Item { const char* name; uint8_t mode; double start; };
    const Item items[] = {
        {"QPSK 1/2", static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)), -2.0},
        {"64-QAM 2/3", static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_2_3, 1)), 9.0},
        {"BPSK 1/2 x4", static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_2, 4)), -11.0},
        {"LowRate BPSK 1/4", static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_4, 1, true)), -8.0},
    };
    std::printf("Es/N0 per cell at 1 %% codeword loss, 400 codewords a point, 0.25 dB steps, 8 PLS copies\n");
    for (const Item& it : items) {
        const OFDMParams o = defaultOfdm();
        CarrierLinkConfig cc = makeCarrierLinkConfig(o, it.mode, 0.100, 1.0);
        cc.frame.pls_copies = 8;
        const LinkFrameGeometry g = linkFrameGeometry(cc.frame, it.mode);
        if (!g.ok) { std::printf("  %s: geometry: %s\n", it.name, g.reason.c_str()); continue; }
        std::vector<std::pair<double, double>> pts;
        int quiet = 0;
        for (int k = 0; k < 60; ++k) {
            const double snr = it.start + 0.25 * k;
            LinkFrameEncoder enc(cc.frame);
            LinkFrameDecoder dec(cc.frame);
            LinkPacketizer pz;
            LinkDepacketizer dz;
            std::mt19937 rng(0x1055u + static_cast<uint32_t>(k));
            std::normal_distribution<float> nd(0.f, 1.f);
            const float var = static_cast<float>(std::pow(10.0, -snr / 10.0));
            const float sd = std::sqrt(var / 2.f);
            size_t cw = 0, ok = 0;
            uint8_t counter = 0;
            while (cw < 400) {
                // Packets to fill the frame.
                for (int i = 0; i < 4; ++i) {
                    std::vector<uint8_t> d(200); for (auto& b : d) b = static_cast<uint8_t>(rng());
                    pz.push(0, d.data(), d.size());
                }
                ComplexBuf cells;
                if (!enc.encodeFrame(it.mode, counter, pz, cells)) { std::printf("  %s: encode failed\n", it.name); break; }
                std::vector<float> nv(cells.size(), var);
                for (auto& c : cells) c += ComplexSample(sd * nd(rng), sd * nd(rng));
                const LinkFrameResult r = dec.decodeFrame(cells.data(), nv.data(), cells.size(), &it.mode, dz);
                cw += r.codewords; ok += r.codewords_ok;
                counter = static_cast<uint8_t>((counter + 1) & 63);
                LinkPacket sink; while (dz.pop(sink)) {}
                pz.clear();
            }
            const double loss = cw ? 1.0 - static_cast<double>(ok) / static_cast<double>(cw) : 1.0;
            pts.emplace_back(snr, loss);
            if (loss <= 0.0) { if (++quiet >= 2) break; } else quiet = 0;
        }
        double at1 = std::nan("");
        for (size_t i = 1; i < pts.size(); ++i) {
            if (pts[i - 1].second > 0.01 && pts[i].second <= 0.01) {
                if (pts[i].second <= 0.0) { at1 = pts[i].first; break; }
                const double l0 = std::log10(pts[i - 1].second), l1 = std::log10(pts[i].second);
                at1 = pts[i - 1].first + (std::log10(0.01) - l0) / (l1 - l0) * (pts[i].first - pts[i - 1].first);
                break;
            }
        }
        std::printf("  %-18s mode %2u: 1 %% at %.2f dB   (", it.name, (unsigned)it.mode, at1);
        for (auto& p : pts) std::printf(" %.2f:%.3f", p.first, p.second);
        std::printf(" )\n");
    }
    return 0;
}

// ---------------------------------------------------------------------------
// 11. Many short packets in one frame
// ---------------------------------------------------------------------------

void testManyPackets(const std::vector<ModeCase>& modes) {
    std::printf("=== 11: many short packets in one frame ===\n");
    struct Plan { const char* name; OFDMParams o; };
    const Plan plans[] = { {"default FFT 256", defaultOfdm()}, {"notched FFT 512", notchedOfdm()} };
    for (const Plan& pl : plans) {
        for (const ModeCase& mc : modes) {
            const CarrierLinkConfig cfg = makeCfg(pl.o, mc.mode, mc.mode);
            CarrierTx tx(cfg);
            Packets pk(0x5A110000u + mc.mode);
            // 4 to 6 bytes each (the 4-byte id plus up to two more), streams 0..6,
            // until one more would not fit: the whole queue is one frame's payload.
            // Packets cost 4 bytes of header and CRC on top of their data.
            const size_t capacity = tx.framePayloadBytes();
            size_t wire = 0;
            while (wire + 10 <= capacity) {
                LinkPacket p;
                p.stream = static_cast<uint8_t>(pk.rng() % 7);
                p.data.resize(4 + pk.rng() % 3);
                for (auto& b : p.data) b = static_cast<uint8_t>(pk.rng());
                const uint32_t id = static_cast<uint32_t>(pk.sent.size());
                std::memcpy(p.data.data(), &id, 4);
                if (!tx.push(p.stream, p.data.data(), p.data.size())) { check(false, "push refused"); return; }
                wire += p.data.size() + 4;
                pk.sent.push_back(std::move(p));
            }
            // A frame too small for 16 such packets (the old limit was 15) is not a case here.
            const size_t want_min = capacity >= 400 ? 40 : (capacity >= 160 ? 16 : 0);
            const size_t n_sent = pk.sent.size();
            Sig s;
            // One frame carries the whole queue: every packet is in that frame.
            tx.emitFrame(s.x);
            const bool one_frame = (tx.queuedBytes() == 0);
            for (int i = 0; i < 2; ++i) tx.emitFrame(s.x);
            CarrierRx rx(cfg);
            feedChunks(rx, s.x, 4800);
            const RxOut o = finish(rx, pk.sent);
            // Per stream the ids must be strictly increasing, and each id once.
            bool per_stream = true;
            std::vector<uint32_t> last(8, 0xFFFFFFFFu);
            std::vector<bool> seen(n_sent, false);
            bool once = true;
            for (uint32_t id : o.d.ids) {
                if (id >= n_sent || seen[id]) { once = false; continue; }
                seen[id] = true;
                const uint8_t st = pk.sent[id].stream;
                if (last[st] != 0xFFFFFFFFu && id <= last[st]) per_stream = false;
                last[st] = id;
            }
            char msg[256];
            std::snprintf(msg, sizeof msg, "%s, %s: %zu packets (%zu wire bytes) in one frame of %zu payload bytes, %zu back, %zu corrupt",
                          pl.name, mc.name, n_sent, wire, tx.framePayloadBytes(), o.d.ids.size(), o.d.corrupt);
            const bool ok = one_frame && n_sent >= want_min && wire <= capacity &&
                            o.d.ids.size() == n_sent && o.d.corrupt == 0 && once && per_stream && o.d.in_order;
            std::printf("  %s%s\n", ok ? "" : "[FAIL] ", msg);
            check(ok, msg);
        }
    }
}

// ---------------------------------------------------------------------------
// 14. Wide carrier-offset acquisition (SSB plan)
// ---------------------------------------------------------------------------

// A 2.4 kHz carrier at 31.25 Hz spacing (FFT 256 at 8 kHz): 77 carriers, 19
// short-block comb tones. The SSB case.
OFDMParams ssbOfdm() {
    OFDMParams p;
    p.fft_size    = 256;
    p.sample_rate = 8000;
    p.explicit_runs = {run(-38, 77)};
    return p;
}

constexpr double kSsbSpacingHz = 8000.0 / 256.0;
// The most robust mode a carrier here can transmit: LowRate BPSK 1/4. A plan
// built with it as the floor mode gets the preamble length the rule sets.
constexpr int kLowRateFloor = static_cast<int>(kLinkModeLowRateFrom);
constexpr double kSsbRangeHz   = 10.0 * kSsbSpacingHz;   // +/-10 subcarriers

struct WideTrial {
    bool   ok_stream = false;   // ids 0,1,2,... with nothing missing or corrupt
    size_t acq = 0, lost = 0, frames = 0, cw = 0, cw_ok = 0, delivered = 0, corrupt = 0;
    bool   locked_at_end = false;
    double lock_s = -1.0;       // seconds of input fed when the receiver first reported Locked
    double cfo_err_hz = 1e9;    // |cfoHz() - applied offset| at the end
    double wide_hz = 0.0;
    double first_fail_s = -1.0; // time of the first frame with a failed codeword after lock; -1 = none
    size_t cut_after_fail = 0, good_after_fail = 0;  // frames cut after the first failed one, and how many decoded in full
    double frame_s = 0.0;
    int    loss = 0;            // last lock loss
    size_t pls_failed = 0;
    size_t drift_retunes = 0;
    size_t drift_limit = 0;     // locks lost at the drift limit
    size_t realigned = 0;       // times a periodic preamble moved the window back
    size_t offset_refused = 0;  // preambles found with the carrier past driftLimitHz() and not locked on
};

// One trial: `frames` frames of the SSB carrier, fractional delay, carrier
// offset off_hz plus a drift of drift_hz_s Hz per second, noise at Es/N0.
WideTrial wideTrial(const CarrierLinkConfig& cfg, double off_hz, double delay, double esn0_db,
                    uint32_t seed, size_t frames, double drift_hz_s = 0.0, bool fe_reports = false) {
    CarrierTx tx(cfg);
    Packets pk(0x71DE0000u + seed);
    const Sig s = transmit(tx, pk, frames);
    ComplexBuf x = fracDelay(s.x, delay);
    const double fs = cfg.ofdm.sample_rate;
    double end_off = off_hz;
    if (drift_hz_s == 0.0) {
        rotateCarrier(x, off_hz, fs);
    } else {
        for (size_t n = 0; n < x.size(); ++n) {
            const double t = static_cast<double>(n) / fs;
            const double a = std::fmod(2.0 * kPi * (off_hz * t + 0.5 * drift_hz_s * t * t), 2.0 * kPi);
            x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
        end_off = off_hz + drift_hz_s * static_cast<double>(x.size()) / fs;
    }
    if (esn0_db < 99.0) addNoise(x, sigma2For(cfg, esn0_db), 0x5EED0000u + seed);
    CarrierRx rx(cfg);
    WideTrial r;
    const size_t chunk = 800;   // 0.1 s
    double fe_sign = 1.0;
    for (size_t i = 0; i < x.size(); i += chunk) {
        rx.process(x.data() + i, std::min(chunk, x.size() - i));
        if (r.lock_s < 0.0 && rx.state() == CarrierRxState::Locked)
            r.lock_s = static_cast<double>(i + std::min(chunk, x.size() - i)) / fs;
        // A front end that reports a retune at the end of every block: a
        // net-zero pair of 1 mHz steps, so the signal is not changed, only the
        // receiver's record of where its correction changed.
        if (fe_reports && rx.state() == CarrierRxState::Locked) {
            rx.frontEndRetuned(1e-3 * fe_sign, rx.stats().samples_in);
            fe_sign = -fe_sign;
        }
    }
    r.wide_hz = rx.wideCfoHz();
    const RxOut o = finish(rx, pk.sent);
    r.acq = o.st.acquisitions; r.lost = o.st.locks_lost; r.frames = o.st.frames;
    r.cw = o.st.codewords; r.cw_ok = o.st.codewords_ok;
    r.delivered = o.d.ids.size(); r.corrupt = o.d.corrupt;
    r.locked_at_end = (o.state == CarrierRxState::Locked);
    bool contiguous = !o.d.ids.empty();
    for (size_t i = 0; i < o.d.ids.size(); ++i) if (o.d.ids[i] != i) { contiguous = false; break; }
    r.ok_stream = contiguous && o.d.corrupt == 0;
    r.cfo_err_hz = std::fabs(static_cast<double>(o.cfo_hz) - end_off);
    r.frame_s = static_cast<double>(carrierFrameSamples(cfg)) / fs;
    r.loss = static_cast<int>(o.loss);
    r.pls_failed = o.st.pls_failed;
    r.drift_retunes = o.st.drift_retunes;
    r.drift_limit = o.st.drift_limit;
    r.realigned = o.st.window_realigned;
    r.offset_refused = o.st.offset_refused;
    for (size_t i = 0; i < o.frames.size(); ++i)
        if (o.frames[i].link.codewords_ok < o.frames[i].link.codewords || o.frames[i].link.codewords == 0) {
            r.first_fail_s = (static_cast<double>(i) + 1.0) * r.frame_s;
            for (size_t j = i + 1; j < o.frames.size(); ++j) {
                ++r.cut_after_fail;
                if (o.frames[j].link.codewords > 0 && o.frames[j].link.codewords_ok == o.frames[j].link.codewords) ++r.good_after_fail;
            }
            break;
        }
    return r;
}

CarrierLinkConfig ssbConfig(double range_hz) {
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig c = makeCfg(ssbOfdm(), q, q);
    c.cfo_acquisition_range_hz = range_hz;
    const std::string why = validateCarrierLinkConfig(c);
    if (!why.empty()) { std::printf("SSB config refused: %s\n", why.c_str()); std::exit(2); }
    return c;
}

void testWideValidation() {
    std::printf("=== 14a: validation of the acquisition range ===\n");
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    {
        CarrierLinkConfig c = ssbConfig(kSsbRangeHz);
        check(validateCarrierLinkConfig(c).empty(), "SSB plan (19 comb tones) accepts a range");
        {
            // A cyclic prefix over half the FFT is refused: the receiver loses whole frames with it
            // (FFT 64 with CP 64 at 60 dB decoded 48 of 80 codewords).
            CarrierLinkConfig p = c;
            p.ofdm.cp_samples = p.ofdm.fft_size / 2 + 1;
            const std::string why = validateCarrierLinkConfig(p);
            check(why.find("longer than half the FFT size") != std::string::npos, "a cyclic prefix over half the FFT is refused (" + why + ")");
            p.ofdm.cp_samples = p.ofdm.fft_size / 2;
            check(validateCarrierLinkConfig(p).find("longer than half") == std::string::npos, "a cyclic prefix of exactly half the FFT is not refused for its length");
        }
        c.cfo_acquisition_range_hz = 0.0;
        check(validateCarrierLinkConfig(c).empty(), "range 0 is accepted");
    }
    {
        // 49 carriers: 13 comb tones. Old rule: a range needed at least 16 comb
        // tones in the short block (the offset estimate ran on them) and this
        // plan was refused. New: the joint search runs on the long body, whose
        // carriers number 49, so the plan is accepted; measured below: a burst
        // at +4 subcarriers and 10 dB locks and decodes all codewords.
        OFDMParams p = ssbOfdm();
        p.explicit_runs = {run(-24, 49)};
        CarrierLinkConfig c = makeCfg(p, q, q);
        check(validateCarrierLinkConfig(c).empty(), "13-tone plan is fine with range 0");
        c.cfo_acquisition_range_hz = 200.0;
        check(validateCarrierLinkConfig(c).empty(), "13-tone plan accepts a range (the 16 comb tone minimum is gone)");
        const WideTrial t = wideTrial(c, 4.0 * kSsbSpacingHz, 0.0, 10.0, 21, 12);
        std::printf("  13 comb tones, range 200 Hz, +4 subcarriers at 10 dB: %zu acq, %zu of %zu codewords\n", t.acq, t.cw_ok, t.cw);
        check(t.acq == 1 && t.cw > 0 && t.cw_ok == t.cw, "13-tone plan with a range locks and decodes at +4 subcarriers");
    }
    {
        CarrierLinkConfig c = ssbConfig(0.0);
        const double reach_hz = 4000.0 - (kSearchGuardSubcarriers + 1.0) * kSsbSpacingHz;
        c.cfo_acquisition_range_hz = reach_hz + 1.0;
        const std::string why = validateCarrierLinkConfig(c);
        std::printf("  range beyond the search: \"%s\"\n", why.c_str());
        check(why.find("tell apart") != std::string::npos, "a range the search cannot tell apart is refused");
        c.cfo_acquisition_range_hz = reach_hz;
        check(validateCarrierLinkConfig(c).empty(), "the widest range it can tell apart is accepted");
        c.cfo_acquisition_range_hz = -5.0;
        check(!validateCarrierLinkConfig(c).empty(), "negative range refused");
        c.cfo_acquisition_range_hz = std::nan("");
        check(!validateCarrierLinkConfig(c).empty(), "NaN range refused");
        c.cfo_acquisition_range_hz = 1e300;
        check(!validateCarrierLinkConfig(c).empty(), "enormous range refused");
    }
    {
        CarrierRx r0(ssbConfig(0.0));
        check(r0.searchRangeHz() == 0.0 && r0.wideCfoHz() == 0.0, "range 0: no search range, no wide offset");
        CarrierRx r1(ssbConfig(kSsbRangeHz));
        check(r1.searchRangeHz() == kSsbRangeHz && r1.state() == CarrierRxState::Searching,
              "searching with a range reports it");
    }
}

// searchRangeHz() follows state(): the configured range while Searching, 0
// while Locked, the range again after a lock is lost, always 0 with range 0.
void testWideSearchRange() {
    std::printf("=== 14g: searchRangeHz() follows state() ===\n");
    for (double range : {kSsbRangeHz, 0.0}) {
        const CarrierLinkConfig cfg = ssbConfig(range);
        CarrierTx tx(cfg);
        Packets pk(0x5EA4C000u);
        const Sig s = transmit(tx, pk, 12);
        CarrierRx rx(cfg);
        const std::string tag = range > 0.0 ? "range" : "range 0";
        const double want_search = range;
        check(rx.state() == CarrierRxState::Searching && rx.searchRangeHz() == want_search,
              tag + ": before any sample, Searching reports the configured range");
        // Feed the burst in 0.1 s chunks; the state is read after every chunk.
        bool locked_seen = false, bad_while_locked = false, bad_while_searching = false;
        const size_t chunk = 800;
        for (size_t i = 0; i < s.x.size(); i += chunk) {
            rx.process(s.x.data() + i, std::min(chunk, s.x.size() - i));
            if (rx.state() == CarrierRxState::Locked) {
                locked_seen = true;
                if (rx.searchRangeHz() != 0.0) bad_while_locked = true;
            } else if (rx.searchRangeHz() != want_search) bad_while_searching = true;
        }
        check(locked_seen, tag + ": the receiver locked");
        check(!bad_while_locked, tag + ": 0 at every chunk while Locked");
        check(!bad_while_searching, tag + ": the configured range at every chunk while Searching");
        // Lock lost on request, then again by the signal disappearing.
        rx.dropLock();
        check(rx.state() == CarrierRxState::Searching && rx.searchRangeHz() == want_search,
              tag + ": after dropLock() the range is back");
        CarrierTx tx2(cfg);
        Packets pk2(0x5EA4C001u);
        const Sig s2 = transmit(tx2, pk2, 8);
        for (size_t i = 0; i < s2.x.size(); i += chunk)
            rx.process(s2.x.data() + i, std::min(chunk, s2.x.size() - i));
        const bool relocked = rx.state() == CarrierRxState::Locked;
        check(relocked && rx.searchRangeHz() == 0.0, tag + ": locked again, 0");
        std::mt19937 rng(0x2A2A);
        std::normal_distribution<float> nd(0.f, 0.01f);
        ComplexBuf quiet(chunk);
        size_t fed = 0;
        for (; fed < 8000u * 60 && rx.state() == CarrierRxState::Locked; fed += chunk) {
            for (auto& v : quiet) v = ComplexSample(nd(rng), nd(rng));
            rx.process(quiet.data(), quiet.size());
            if (rx.state() == CarrierRxState::Locked && rx.searchRangeHz() != 0.0) bad_while_locked = true;
        }
        check(rx.state() == CarrierRxState::Searching && rx.lastLockLoss() != CarrierLockLoss::None &&
              rx.lastLockLoss() != CarrierLockLoss::Requested && rx.searchRangeHz() == want_search,
              tag + ": after the signal went away (lost after " + std::to_string(fed / 8000.0) +
              " s of silence) the range is back");
        check(!bad_while_locked, tag + ": 0 at every chunk while Locked during the loss");
    }
}

// Offsets of the gate in subcarriers: 0, +/-0.3, 1, 2, 3.5, 7, 9.7 and the range edge.
void testWideLock() {
    std::printf("=== 14b: SSB plan, offsets across +/-%.1f Hz (10 subcarriers) ===\n", kSsbRangeHz);
    const double esn0 = kLoss1.qpsk_half + 3.0;
    const CarrierLinkConfig cfg = ssbConfig(kSsbRangeHz);
    const double offs_sub[] = {0.0, 0.3, 1.0, 2.0, 3.5, 7.0, 9.7, 10.0};
    const double delays[] = {0.0, 0.3, 0.6, 0.9};
    size_t trials = 0, bad = 0;
    double worst_cfo_err = 0.0;
    std::printf("  QPSK 1/2, Es/N0 %.2f dB, 60 frames a trial, delays 0, 0.3, 0.6, 0.9 sample\n", esn0);
    for (double sub : offs_sub) {
        for (int sign : {+1, -1}) {
            if (sub == 0.0 && sign < 0) continue;
            const double off = sign * sub * kSsbSpacingHz;
            size_t okc = 0;
            for (size_t d = 0; d < 4; ++d) {
                const WideTrial t = wideTrial(cfg, off, delays[d], esn0,
                    100 * static_cast<uint32_t>(sub * 10) + 10 * (sign > 0 ? 1u : 0u) + static_cast<uint32_t>(d), 60);
                ++trials;
                // Locks at the right position: ids start at 0 with none missing
                // (the first frame is frame 0), one acquisition, no loss, and
                // no failed codeword after lock.
                const bool ok = t.ok_stream && t.acq == 1 && t.lost == 0 && t.cw > 0 && t.cw_ok == t.cw &&
                                t.cfo_err_hz < 3.0 && t.frames >= 55;
                if (ok) ++okc; else {
                    ++bad;
                    std::printf("    [FAIL] offset %+.1f sub, delay %.1f: acq %zu lost %zu frames %zu cw %zu/%zu delivered %zu corrupt %zu cfo err %.1f Hz wide %.1f Hz\n",
                                sign * sub, delays[d], t.acq, t.lost, t.frames, t.cw_ok, t.cw, t.delivered, t.corrupt, t.cfo_err_hz, t.wide_hz);
                }
                worst_cfo_err = std::max(worst_cfo_err, t.cfo_err_hz);
            }
            char msg[200];
            std::snprintf(msg, sizeof msg, "SSB offset %+.1f subcarriers (%+.1f Hz): %zu of 4 trials locked at the right position, no failed codeword",
                          sign * sub, off, okc);
            std::printf("  %s\n", msg);
            check(okc == 4, msg);
        }
    }
    std::printf("  %zu trials, %zu failed, worst |cfoHz - offset| %.2f Hz\n", trials, bad, worst_cfo_err);
}

// Just outside the range: it may fail to lock, it must not deliver wrong data.
void testWideOutside() {
    std::printf("=== 14c: offsets outside the range ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    const CarrierLinkConfig cfg = ssbConfig(kSsbRangeHz);
    // The search covers shifts of 4 subcarriers up to floor((10 + 2) / 4) = 3, so
    // out to 14 subcarriers; the cases start past that.
    size_t trials = 0, corrupt = 0, wrong_order = 0, delivered = 0;
    for (double sub : {14.5, 15.5, 17.0, 18.3, 22.0, 31.0}) {
        for (int sign : {+1, -1}) {
            const WideTrial t = wideTrial(cfg, sign * sub * kSsbSpacingHz, 0.4, esn0,
                                          700 + static_cast<uint32_t>(sub * 10) + (sign > 0 ? 1u : 0u), 40);
            ++trials; corrupt += t.corrupt; delivered += t.delivered;
            if (!t.ok_stream && t.corrupt == 0 && t.delivered > 0) ++wrong_order;
            std::printf("  %+.1f subcarriers: delivered %zu, corrupt %zu, acquisitions %zu\n",
                        sign * sub, t.delivered, t.corrupt, t.acq);
        }
    }
    check(corrupt == 0 && wrong_order == 0, "no wrong data delivered past the range (" + std::to_string(trials) +
          " trials, " + std::to_string(delivered) + " packets delivered in all)");
}

// Offset drifting after lock, as an SSB radio's oscillator does. The receiver
// measures the residual offset on every periodic preamble and retunes its own
// correction by it. Before that retune existed the fine loop did not follow a
// frequency ramp, frames began to fail when the residual reached 7.5 to 10 Hz
// (0.25 to 0.33 subcarrier here) and a ramp of 1 Hz/s was held for 7.5 s
// (measured: 0.1 Hz/s 41 s or more, 0.25 29 s, 0.5 15 s, 1 7.5 s, 2 4 s, 5 2 s).
void testWideDrift() {
    std::printf("=== 14d: offset ramps after lock ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    const CarrierLinkConfig cfg = ssbConfig(kSsbRangeHz);
    // A frame lasts 0.68 s here, so 10 frames are 6.8 s.
    for (double rate : {0.5, 1.0}) {
        const WideTrial t = wideTrial(cfg, 2.5 * kSsbSpacingHz, 0.3, esn0, 900 + static_cast<uint32_t>(rate * 10), 10, rate);
        char msg[240];
        std::snprintf(msg, sizeof msg, "ramp %.1f Hz/s over %.1f s: %zu/%zu codewords, %zu acq, %zu lost, %zu delivered, cfo error at end %.2f Hz",
                      rate, 10.0 * t.frame_s, t.cw_ok, t.cw, t.acq, t.lost, t.delivered, t.cfo_err_hz);
        std::printf("  %s\n", msg);
        check(t.ok_stream && t.acq == 1 && t.lost == 0 && t.cw_ok == t.cw && t.cfo_err_hz < rate * 10.0 * t.frame_s + 3.0, msg);
    }
    // Long ramps, at the 1 % point plus 3 dB, 90 frames (61.6 s): one lock all the
    // way, no failed codeword. 1 Hz/s from +2.5 subcarriers, 5 Hz/s from -150 Hz
    // (ends at +158 Hz). The same at range 0, where the signal starts inside the
    // ordinary receiver's reach (5 Hz, 0.16 subcarrier). Replaces a gate that
    // expected the lock to be lost and found again (acq >= 2, 41 s of ramp):
    // the receiver no longer loses it.
    struct Ramp { const char* name; double range_hz; double start_hz; double rate; };
    const Ramp ramps[] = {
        {"wide range, 1 Hz/s", kSsbRangeHz, 2.5 * kSsbSpacingHz, 1.0},
        {"wide range, 5 Hz/s", kSsbRangeHz, -150.0, 5.0},
        {"range 0, 1 Hz/s", 0.0, 5.0, 1.0},
        {"range 0, 5 Hz/s", 0.0, 5.0, 5.0},
    };
    uint32_t seed = 950;
    for (const Ramp& r : ramps) {
        const WideTrial t = wideTrial(ssbConfig(r.range_hz), r.start_hz, 0.3, esn0, seed++, 90, r.rate);
        char msg[300];
        std::snprintf(msg, sizeof msg, "%s over %.0f s: %zu/%zu codewords ok, %zu acquisitions, %zu lost, %zu corrupt, %zu drift retunes, correction at end %.1f Hz, cfo error at end %.2f Hz, first failed frame at %.1f s",
                      r.name, 90.0 * t.frame_s, t.cw_ok, t.cw, t.acq, t.lost, t.corrupt, t.drift_retunes, t.wide_hz, t.cfo_err_hz, t.first_fail_s);
        std::printf("  %s\n", msg);
        check(t.ok_stream && t.acq == 1 && t.lost == 0 && t.cw_ok == t.cw && t.cw > 0 &&
              t.cfo_err_hz < r.rate * t.frame_s + 3.0, msg);   // the correction lags by up to one preamble interval
    }
}

// One run of the SSB plan (range 0, start offset 5 Hz) at one mode, with the
// carrier's frequency moving at `rate` Hz/s: shape 0 a ramp, 1 a ramp that
// reverses sign at half the run, 2 no drift.
struct DriftRun { size_t cw = 0, cw_ok = 0, lost = 0, acq = 0, frames = 0; double rate_end = 0.0; };

DriftRun driftRun(Modulation m, FECRate fr, double esn0, double rate, int shape, bool follow,
                  uint32_t seed, size_t nframes) {
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const int mi = findMode(m, fr, 1);
    if (mi < 0) { check(false, "driftRun: mode exists"); return DriftRun(); }
    CarrierLinkConfig cfg = makeCfg(ssbOfdm(), q, static_cast<uint8_t>(mi));
    cfg.follow_drift_rate = follow;
    CarrierTx tx(cfg);
    Packets pk(0x7EC00000u + seed);
    ComplexBuf x;
    for (size_t f = 0; f < nframes; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
    }
    const double fs = cfg.ofdm.sample_rate;
    const double total = static_cast<double>(x.size()) / fs;
    double ph = 0.0;
    for (size_t n = 0; n < x.size(); ++n) {
        const double t = static_cast<double>(n) / fs;
        double f = 5.0;
        if (shape == 0) f += rate * t;
        else if (shape == 1) f += rate * (t < 0.5 * total ? t : total - t);
        x[n] *= ComplexSample(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
        ph = std::fmod(ph + 2.0 * kPi * f / fs, 2.0 * kPi);
    }
    if (esn0 < 99.0) addNoise(x, sigma2For(cfg, esn0), 0x5EED7000u + seed);
    CarrierRx rx(cfg);
    for (size_t i = 0; i < x.size(); i += 800) rx.process(x.data() + i, std::min<size_t>(800, x.size() - i));
    const CarrierRxStats st = rx.stats();
    DriftRun r;
    r.cw = st.codewords; r.cw_ok = st.codewords_ok; r.lost = st.locks_lost; r.acq = st.acquisitions;
    r.frames = st.frames; r.rate_end = rx.driftRateHzPerS();
    return r;
}

struct DriftCase { const char* name; Modulation m; FECRate r; double esn0; };

// Measurement: the table of the drift-rate follower, with and without it.
void measureDriftRate(size_t nframes, uint32_t seeds) {
    const DriftCase cases[] = {
        {"QPSK 1/2 at 20 dB", Modulation::QPSK, FECRate::Rate_1_2, 20.0},
        {"64-QAM 2/3 at 35 dB", Modulation::QAM64, FECRate::Rate_2_3, 35.0},
        {"1024-QAM 8/9 at 45 dB", Modulation::QAM1024, FECRate::Rate_8_9, 45.0},
    };
    for (const DriftCase& c : cases) {
        for (double rate : {0.0, 0.5, 1.0, 2.0, 3.0, 5.0}) {
            for (int shape : {0, 1}) {
                if (rate == 0.0 && shape == 1) continue;
                for (int follow = 0; follow < 2; ++follow) {
                    size_t ok = 0, all = 0, lost = 0;
                    for (uint32_t s = 1; s <= seeds; ++s) {
                        const DriftRun r = driftRun(c.m, c.r, c.esn0, rate, rate == 0.0 ? 2 : shape, follow != 0, s, nframes);
                        ok += r.cw_ok; all += r.cw; lost += r.lost;
                    }
                    std::printf("%-22s %.1f Hz/s %-8s follow %d: codewords %zu/%zu ok, locks lost %zu\n",
                                c.name, rate, rate == 0.0 ? "fixed" : (shape == 0 ? "ramp" : "reversing"),
                                follow, ok, all, lost);
                    std::fflush(stdout);
                }
            }
        }
    }
}

// Measurement: no drift, at each mode's 1 % loss point and 1 dB under it, with
// the follower on and off (same seeds, so the only difference is the follower).
void measureDriftZero(size_t nframes, uint32_t seeds) {
    const DriftCase cases[] = {
        {"QPSK 1/2", Modulation::QPSK, FECRate::Rate_1_2, kLoss1.qpsk_half},
        {"64-QAM 2/3", Modulation::QAM64, FECRate::Rate_2_3, kLoss1.qam64_23},
        {"1024-QAM 8/9", Modulation::QAM1024, FECRate::Rate_8_9, 31.0},
    };
    for (const DriftCase& c : cases) {
        for (double rel : {0.0, -1.0}) {
            size_t ok[2] = {0, 0}, all[2] = {0, 0}, lost[2] = {0, 0};
            for (int follow = 0; follow < 2; ++follow)
                for (uint32_t s = 1; s <= seeds; ++s) {
                    const DriftRun r = driftRun(c.m, c.r, c.esn0 + rel, 0.0, 2, follow != 0, s, nframes);
                    ok[follow] += r.cw_ok; all[follow] += r.cw; lost[follow] += r.lost;
                }
            std::printf("%-13s %.2f dB (1 %% point %+.0f dB), no drift: follower off %zu/%zu ok (%zu lost), on %zu/%zu ok (%zu lost)\n",
                        c.name, c.esn0 + rel, rel, ok[0], all[0], lost[0], ok[1], all[1], lost[1]);
            std::fflush(stdout);
        }
    }
}

// 14p: the drift-rate follower on the SSB plan (preamble interval 0.836 s).
// Between preambles the receiver's correction used to stand still, and the
// offset the drift built inside the interval leaked power between subcarriers:
// before the follower, measured through this harness (3 seeds of 20 frames),
// 1024-QAM 8/9 at 45 dB kept 65 % of its codewords at 1 Hz/s and none at 2 Hz/s
// (the lock lost again and again), 64-QAM 2/3 at 35 dB kept 93 % at 5 Hz/s
// (the figures printed on each line below as "without the follower").
// The loss that remains is the first preamble interval after a lock (no rate
// is known yet) and the interval in which the sign reverses.
void testDriftRate() {
    std::printf("=== 14p: drift-rate follower ===\n");
    struct G { const char* name; Modulation m; FECRate r; double esn0, rate; int shape; double min_share; };
    const G gates[] = {
        {"64-QAM 2/3, 35 dB, 5 Hz/s ramp",          Modulation::QAM64,   FECRate::Rate_2_3, 35.0, 5.0, 0, 0.97},
        {"1024-QAM 8/9, 45 dB, 1 Hz/s ramp",        Modulation::QAM1024, FECRate::Rate_8_9, 45.0, 1.0, 0, 0.95},
        {"1024-QAM 8/9, 45 dB, 2 Hz/s ramp",        Modulation::QAM1024, FECRate::Rate_8_9, 45.0, 2.0, 0, 0.90},
        {"1024-QAM 8/9, 45 dB, 2 Hz/s reversing",   Modulation::QAM1024, FECRate::Rate_8_9, 45.0, 2.0, 1, 0.85},
        {"64-QAM 2/3, 35 dB, 5 Hz/s reversing",     Modulation::QAM64,   FECRate::Rate_2_3, 35.0, 5.0, 1, 0.93},
    };
    for (const G& g : gates) {
        size_t ok = 0, all = 0, lost = 0, ok_off = 0;
        for (uint32_t s = 1; s <= 3; ++s) {
            const DriftRun on = driftRun(g.m, g.r, g.esn0, g.rate, g.shape, true, s, 20);
            ok += on.cw_ok; all += on.cw; lost += on.lost;
            ok_off += driftRun(g.m, g.r, g.esn0, g.rate, g.shape, false, s, 20).cw_ok;
        }
        const double share = all ? static_cast<double>(ok) / static_cast<double>(all) : 0.0;
        char msg[260];
        std::snprintf(msg, sizeof msg, "%s: %zu/%zu codewords good (%.1f %%, gate %.0f %%), %zu locks lost; without the follower %zu good",
                      g.name, ok, all, 100.0 * share, 100.0 * g.min_share, lost, ok_off);
        std::printf("  %s\n", msg);
        check(all > 0 && share >= g.min_share && lost == 0, msg);
    }
    // No drift: the follower costs nothing at a mode's 1 % point (measured: the
    // same codewords with it on and off for QPSK 1/2, 64-QAM 2/3, and
    // 1024-QAM 8/9 at the point and 1 dB under it, 6 seeds of 40 frames).
    {
        size_t on = 0, off = 0, all = 0;
        for (uint32_t s = 1; s <= 3; ++s) {
            const DriftRun a = driftRun(Modulation::QAM64, FECRate::Rate_2_3, kLoss1.qam64_23, 0.0, 2, true, s, 20);
            const DriftRun b = driftRun(Modulation::QAM64, FECRate::Rate_2_3, kLoss1.qam64_23, 0.0, 2, false, s, 20);
            on += a.cw_ok; off += b.cw_ok; all += a.cw;
        }
        char msg[200];
        std::snprintf(msg, sizeof msg, "64-QAM 2/3 at its 1 %% point, no drift: %zu/%zu good with the follower, %zu without", on, all, off);
        std::printf("  %s\n", msg);
        check(on + 1 >= off, msg);
    }
}

// The periodic-preamble check of CarrierRx asked the way the receiver asks it,
// at each position it can be asked: the long-block statistic at the largest of
// the positions around the expected one that the receiver computes it over (two
// cyclic prefixes plus half an FFT either side), for a real preamble (a miss is
// a statistic under the check threshold) and for a stretch of payload starting
// `shift` samples off a preamble (a false alarm is a statistic at or above it).
// The plan's preamble has the K its floor mode (the most robust mode, 48) sets.
struct PcheckResult { std::vector<float> pre, pay; size_t k = 0; };

PcheckResult preambleCheckMetrics(const OFDMParams& o, double esn0_db, size_t frames, uint32_t seed,
                                  int floor_mode = kLowRateFloor) {
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig cfg = makeCfg(o, q, q, 1.0, floor_mode);
    cfg.preamble_every_frames = 1;
    const std::string why = validateCarrierLinkConfig(cfg);
    if (!why.empty()) { std::printf("pcheck config refused: %s\n", why.c_str()); check(false, "pcheck config validates"); return PcheckResult(); }
    CarrierTx tx(cfg);
    Packets pk(0x9C000000u + seed);
    ComplexBuf x;
    std::vector<size_t> pre_at;
    for (size_t f = 0; f < frames; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        pre_at.push_back(x.size());
        tx.emitFrame(x);
    }
    addNoise(x, sigma2For(cfg, esn0_db), 0x9C100000u + seed);
    const size_t sym = cfg.ofdm.symbolLength(), cp = cfg.ofdm.cpLength();
    const size_t K = cfg.frame.preamble_long_syms;
    const PreambleSearch det(cfg.ofdm, K, 0.0);
    const size_t short_total = kCarrierShortReps * (cfg.ofdm.fft_size / 4);
    const size_t pre_len = carrierPreambleSamples(cfg);
    const size_t d0 = short_total + cp + cp / 2;
    const size_t tol = carrierPreambleCheckSearch(cfg.ofdm);
    PcheckResult r;
    r.k = K;
    auto ask = [&](size_t start, float& out) {
        if (start + pre_len + sym > x.size()) return false;
        const PreambleHit h = det.check(x.data() + start, pre_len + sym, static_cast<long>(d0), static_cast<long>(tol));
        if (h.body_start < 0) return false;
        out = static_cast<float>(h.stat_a);
        return true;
    };
    for (size_t a : pre_at) {
        float m = 0.f;
        if (ask(a, m)) r.pre.push_back(m);
        // Payload: starts that put the check's window inside the frame's data,
        // away from either preamble.
        for (size_t k = 1; k <= 3; ++k)
            if (ask(a + pre_len + 2 * sym + k * (sym / 3 + 1), m)) r.pay.push_back(m);
    }
    return r;
}

OFDMParams smallFftParams(uint32_t fft, uint32_t rate, uint32_t cp) {
    OFDMParams o; o.fft_size = static_cast<uint16_t>(fft); o.sample_rate = rate;
    o.cp_samples = static_cast<uint16_t>(cp);
    return o;
}

float checkThresholdOf(const OFDMParams& o) {
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    return CarrierRx(makeCfg(o, q, q, 1.0, kLowRateFloor)).preambleCheckThreshold();
}

// 14q: the receiver's preamble check across FFT sizes, at the floor mode's 1 %
// point (mode 48, -4.37 dB; K from the rule: 5 at FFT 64, 3 at FFT 128, 4 on
// the SSB plan, 2 at FFT 256 and 48 kHz) and at 30 dB. The threshold is the
// receiver's own (ln(4 K (cp + 3) / 1e-4)); it replaces the single-body
// correlation metric whose threshold had to fall with the FFT size (0.30, 0.25
// at 128, 0.20 at 64) and still read 9.8 % of real preambles as absent at FFT 64
// (CP 8) and 2.2 % at FFT 128 at mode 0's point, with 630 of 1800 payload
// positions over its FFT 64 threshold. Gates: at most 0.5 % of real preambles
// under the threshold at -4.37 dB; at most 0.5 % of payload positions over it
// at -4.37 dB and at 30 dB.
void testPreambleCheckSmallFft() {
    std::printf("=== 14q: preamble check threshold by FFT size ===\n");
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 64 at 12 kHz, CP 16", smallFftParams(64, 12000, 16)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()},
                     {"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32)} };
    for (const P& p : ps) {
        for (double esn0 : {kLoss1.lowrate_bpsk_14, 30.0}) {
            const float thr = checkThresholdOf(p.o);
            const PcheckResult r = preambleCheckMetrics(p.o, esn0, 600, 1);
            size_t miss = 0, alarm = 0;
            for (float m : r.pre) if (m < thr) ++miss;
            for (float m : r.pay) if (m >= thr) ++alarm;
            char msg[260];
            std::snprintf(msg, sizeof msg, "%s K=%zu at %.2f dB, threshold %.2f: %zu of %zu real preambles under it, %zu of %zu payload positions over it",
                          p.name, r.k, esn0, static_cast<double>(thr), miss, r.pre.size(), alarm, r.pay.size());
            std::printf("  %s\n", msg);
            check(!r.pre.empty() && !r.pay.empty() && alarm * 200 <= r.pay.size(), msg);
            if (esn0 < 0.0) check(miss * 200 <= r.pre.size(), msg);
        }
    }
}

// One burst through CarrierRx: random leading noise, F frames of mode 48 with
// a periodic preamble every second frame (so the periodic check runs), noise
// at `esn0_db`. Returns the receiver's counts.
struct BurstResult { uint64_t acq = 0, lost = 0, frames = 0, checks_failed = 0, realigned = 0, jumps = 0, jumps_followed = 0, unconfirmed = 0, pls_failed = 0, stall = 0, resets = 0, lookback = 0; size_t sent_frames = 0; bool ok = false; };

// `pad_fixed` >= 0 replaces the seed's random lead-in (samples before the
// burst); the noise stays the seed's, sample for sample.
BurstResult runSmallFftBurst(const OFDMParams& o, int floor_mode, double esn0_db, uint32_t seed, size_t frames, long pad_fixed = -1) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    CarrierLinkConfig cfg = makeCfg(o, m48, m48, 0.0, floor_mode);
    cfg.preamble_every_frames = 2;
    BurstResult r;
    r.sent_frames = frames;
    CarrierTx tx(cfg);
    Packets pk(0x9D000000u + seed);
    ComplexBuf x;
    const size_t pad = pad_fixed >= 0 ? static_cast<size_t>(pad_fixed)
                                      : 37 + (seed * 2654435761u) % (3 * cfg.ofdm.symbolLength());
    x.assign(pad, ComplexSample(0.f, 0.f));
    for (size_t f = 0; f < frames; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
    }
    addNoise(x, sigma2For(cfg, esn0_db), 0x9D100000u + seed);
    CarrierRx rx(cfg);
    const size_t chunk = 2048;
    for (size_t i = 0; i < x.size(); i += chunk) rx.process(x.data() + i, std::min(chunk, x.size() - i));
    r.acq = rx.stats().acquisitions;
    r.lost = rx.stats().locks_lost;
    r.frames = rx.stats().frames;
    r.realigned = rx.stats().window_realigned;
    r.unconfirmed = rx.stats().acq_unconfirmed;
    r.pls_failed = rx.stats().pls_failed;
    r.stall = rx.stats().stall_drops;
    r.resets = rx.stats().state_resets;
    r.lookback = rx.stats().lookback_relocks;
    g_guard_events += r.stall + r.resets;
    r.jumps = rx.demodulator().windowJumpsSeen();
    r.jumps_followed = rx.demodulator().windowJumpsAccepted();
    r.ok = true;
    return r;
}

// A new transmission with new timing after a pause. The first transmission
// is a frame or three, a pause that is not a whole number of frames follows (it
// carries noise like the rest of the stream, 20 dB above the floor mode's
// loss point, so the pause is only some 16 dB under the signal and the
// signal-gone rule never counts it), then a transmitter that restarts
// (markDiscontinuity) sends ten frames behind a new preamble. A locked receiver
// used to cut the frames after the first transmission blind on the old cadence,
// take the new preamble for payload, and drop the lock only at its next
// periodic check, with the new transmission mostly gone: on the default plan all
// of it, on FFT 64 a third. Every packet of the second transmission must come
// back, as on the same stream without noise, and the look-back must have acted.
struct NewTimingRun { size_t expected = 0, missing = 0, corrupt = 0; uint64_t relocks = 0, acq = 0, lost = 0; };

NewTimingRun newTimingRun(const OFDMParams& o, size_t first_frames, long gap_samples, double esn0_db, uint32_t seed) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    const CarrierLinkConfig cfg = makeCfg(o, m48, m48, 1.0, kLowRateFloor);
    CarrierTx tx(cfg);
    Packets pk1(0x4E540000u + seed);
    ComplexBuf x(1000, ComplexSample(0.f, 0.f));
    const Sig a = transmit(tx, pk1, first_frames);
    x.insert(x.end(), a.x.begin(), a.x.end());
    x.insert(x.end(), static_cast<size_t>(gap_samples), ComplexSample(0.f, 0.f));
    CarrierTx tx2(cfg);
    tx2.markDiscontinuity();
    Packets pk2(0x4E550000u + seed);
    const Sig b = transmit(tx2, pk2, 10);
    x.insert(x.end(), b.x.begin(), b.x.end());
    // The packets of the second transmission that a fresh receiver takes from
    // it alone, without noise.
    ComplexBuf alone(1000, ComplexSample(0.f, 0.f));
    alone.insert(alone.end(), b.x.begin(), b.x.end());
    alone.insert(alone.end(), 3 * carrierPreambleSamples(cfg), ComplexSample(0.f, 0.f));
    CarrierRx ref(cfg);
    feedChunks(ref, alone, 480);
    std::vector<bool> want(pk2.sent.size(), false);
    {
        LinkPacket p;
        while (ref.pop(p)) { const uint32_t id = idOf(p); if (id < pk2.sent.size() && pk2.sent[id].data == p.data) want[id] = true; }
    }
    addNoise(x, sigma2For(cfg, esn0_db), 0x4E560000u + seed);
    CarrierRx rx(cfg);
    feedChunks(rx, x, 480);
    NewTimingRun r;
    std::vector<bool> got(pk2.sent.size(), false);
    LinkPacket p;
    while (rx.pop(p)) {
        const uint32_t id = idOf(p);
        if (id < pk2.sent.size() && pk2.sent[id].data == p.data && pk2.sent[id].stream == p.stream) got[id] = true;
        else if (id >= pk1.sent.size() || pk1.sent[id].data != p.data) ++r.corrupt;
    }
    for (size_t i = 0; i < want.size(); ++i) if (want[i]) { ++r.expected; if (!got[i]) ++r.missing; }
    r.relocks = rx.stats().lookback_relocks;
    r.acq = rx.stats().acquisitions;
    r.lost = rx.stats().locks_lost;
    g_guard_events += rx.stats().stall_drops + rx.stats().state_resets;
    return r;
}

void testNewTimingAfterPause() {
    std::printf("=== new transmission with new timing after a pause ===\n");
    struct C { const char* name; OFDMParams o; size_t first; double gap_frames; };
    const C cs[] = { {"default FFT 256, 1 frame, pause 5 frames", defaultOfdm(), 1, 5.0},
                     {"default FFT 256, 3 frames, pause 1.5 frames", defaultOfdm(), 3, 1.5},
                     {"FFT 64 at 12 kHz, 1 frame, pause 1 frame", smallFftParams(64, 12000, 8), 1, 1.0},
                     {"FFT 64 at 12 kHz, 1 frame, no pause", smallFftParams(64, 12000, 8), 1, 0.0} };
    for (const C& c : cs) {
        const CarrierLinkConfig cfg = makeCfg(c.o, kLinkModeLowRateFrom, kLinkModeLowRateFrom, 1.0, kLowRateFloor);
        const long gap = static_cast<long>(c.gap_frames * static_cast<double>(carrierFrameSamples(cfg))) + 37;
        const NewTimingRun r = newTimingRun(c.o, c.first, gap, kLoss1.lowrate_bpsk_14 + 20.0, 7);
        char msg[300];
        std::snprintf(msg, sizeof msg, "%s: %zu packets of the second transmission expected, %zu missing, %zu corrupt, look-back relocks %llu, acquisitions %llu, locks lost %llu",
                      c.name, r.expected, r.missing, r.corrupt, static_cast<unsigned long long>(r.relocks),
                      static_cast<unsigned long long>(r.acq), static_cast<unsigned long long>(r.lost));
        std::printf("  %s\n", msg);
        check(r.expected >= 8 && r.missing == 0 && r.corrupt == 0, msg);
    }
}

// --failcost <plan> [repeats]: wall time per frame that fails while locked.
// Two frames of signal lock the receiver, then noise 5 dB under the signal's
// level fills six frame lengths: every one of those frames fails its header
// with the lock kept, and each is followed by the look-back search.
void measureFailedFrameCost(int plan, int repeats) {
    OFDMParams o;
    int fm = kLowRateFloor;
    bool plain = true;
    switch (plan) {
        case 0: o = defaultOfdm(); break;
        case 1: o = notchedOfdm(); break;
        case 2: o.fft_size = 8192; o.sample_rate = 48000; fm = static_cast<int>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)); plain = false; break;
        default: o.fft_size = 16384; o.sample_rate = 96000; fm = static_cast<int>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)); plain = false; break;
    }
    const CarrierLinkConfig cfg = plain ? makeCfg(o, static_cast<uint8_t>(fm), static_cast<uint8_t>(fm), 1.0, fm)
                                        : makeCarrierLinkConfig(o, static_cast<uint8_t>(fm), 0.100, 1.0, fm);
    CarrierTx tx(cfg);
    Packets pk(0xFC050000u);
    Sig s = transmit(tx, pk, 2);
    addNoise(s.x, sigma2For(cfg, 30.0), 5u);
    ComplexBuf tail(6 * carrierFrameSamples(cfg), ComplexSample(0.f, 0.f));
    addNoise(tail, sigma2For(cfg, 5.0), 6u);
    double total = 0.0;
    uint64_t failed = 0, relocks = 0, frames = 0;
    for (int r = 0; r < repeats; ++r) {
        CarrierRx rx(cfg);
        feedChunks(rx, s.x, 4800);
        const uint64_t f0 = rx.stats().pls_failed;
        const auto t0 = std::chrono::steady_clock::now();
        feedChunks(rx, tail, 4800);
        total += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        failed += rx.stats().pls_failed - f0;
        relocks += rx.stats().lookback_relocks;
        frames += rx.stats().frames;
    }
    std::printf("plan %d: frame %zu samples, %llu frames cut, %llu failed while locked, %llu look-back relocks, %.3f ms per failed frame\n",
                plan, carrierFrameSamples(cfg), static_cast<unsigned long long>(frames), static_cast<unsigned long long>(failed),
                static_cast<unsigned long long>(relocks), failed ? 1e3 * total / static_cast<double>(failed) : 0.0);
}

// 14r: acquisition at a small FFT, through the whole receiver. The plans'
// preamble has the K the rule sets for floor mode 48 (5, 3, and 4 long symbols
// here, against 2 before); mode 48 at its 1 % point, 400 bursts a plan, every
// burst must lock on its first preamble (one acquisition), every frame of the
// burst must be cut, and no lock may be lost; at 30 dB, 40 bursts, one
// acquisition and no lost lock, so nothing but a preamble was taken for one.
void testSmallFftAcquisition() {
    std::printf("=== 14r: acquisition at small FFT, floor mode 48 ===\n");
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    const size_t kBursts = 40, kBurstsLow = 400, kFrames = 5;
    for (const P& p : ps) {
        for (double esn0 : {kLoss1.lowrate_bpsk_14, 30.0}) {
            const bool low = esn0 < 0.0;
            const size_t bursts = low ? kBurstsLow : kBursts;
            size_t first_ok = 0, lost_total = 0, extra = 0, realigned = 0, jumps = 0, followed = 0, failed_frames = 0, guard_drops = 0, relocks = 0;
            for (size_t b = 0; b < bursts; ++b) {
                const BurstResult r = runSmallFftBurst(p.o, kLowRateFloor, esn0, static_cast<uint32_t>(b + 1), kFrames);
                guard_drops += r.stall + r.resets;
                relocks += r.lookback;
                if (r.acq == 1 && r.frames + 1 >= r.sent_frames) ++first_ok;
                if (r.acq > 1) ++extra;
                lost_total += r.lost;
                realigned += r.realigned;
                jumps += r.jumps; followed += r.jumps_followed;
                failed_frames += r.sent_frames > r.frames ? r.sent_frames - r.frames : 0;
            }
            char msg[300];
            std::snprintf(msg, sizeof msg, "%s at %.2f dB: %zu of %zu bursts locked once on the first preamble, %zu with a second acquisition, %zu locks lost, window moved back %zu times, %zu frames not cut, timing readings beyond the jump limit %zu (followed %zu)",
                          p.name, esn0, first_ok, bursts, extra, lost_total, realigned, failed_frames, jumps, followed);
            std::printf("  %s\n", msg);
            check(first_ok == bursts && lost_total == 0 && failed_frames == 0, msg);
            // The stall watchdog and the estimator check never act on a link
            // whose frames arrive, at the floor level included.
            std::snprintf(msg, sizeof msg, "%s at %.2f dB: stall drops and estimator resets over %zu bursts: %zu (none allowed)",
                          p.name, esn0, bursts, guard_drops);
            check(guard_drops == 0, msg);
            // A weak but healthy link fails headers by chance; the look-back
            // for a preamble among them never drops its lock.
            std::snprintf(msg, sizeof msg, "%s at %.2f dB: look-back relocks over %zu bursts: %zu (none allowed)",
                          p.name, esn0, bursts, relocks);
            check(relocks == 0, msg);
            // The pilot grid's timing estimate hops by whole alias periods at a
            // low SNR; the hold on far readings (kWindowJumpConfirm in ofdm.cpp)
            // keeps the window where it is. At -4.37 dB the periodic check still
            // moves the window back once in a while after the hold has let a
            // pilot-grid hop through; no frame is lost to it. Old gate: none in
            // 40 bursts, which passed by chance (about 2 % of the bursts at FFT
            // 64). New gate: at most 5 % of 400 bursts (20), with every burst
            // locked once and no frame lost. Measured over 400 bursts: 5 to 11
            // realignments at FFT 64 (5 with these seeds, 7 to 11 with other
            // pilot signs and seeds), 0 at FFT 128, 0 to 2 on the SSB plan; with
            // no hold 103 at FFT 64 (25.8 %). At 30 dB none occurred, so none
            // is allowed there.
            std::snprintf(msg, sizeof msg, "%s at %.2f dB: window realigned %zu of %zu bursts (at most %zu)",
                          p.name, esn0, realigned, bursts, low ? bursts / 20 : size_t{0});
            check(low ? realigned * 20 <= bursts : realigned == 0, msg);
        }
        // The same bursts with two long symbols (floor mode not given), for
        // comparison; printed, not gated.
        size_t first_ok2 = 0, lost2 = 0;
        for (size_t b = 0; b < kBursts; ++b) {
            const BurstResult r = runSmallFftBurst(p.o, -1, kLoss1.lowrate_bpsk_14, static_cast<uint32_t>(b + 1), kFrames);
            if (r.acq == 1 && r.frames + 1 >= r.sent_frames) ++first_ok2;
            lost2 += r.lost;
        }
        std::printf("  (%s with K = 2 at %.2f dB: %zu of %zu locked once on the first preamble, %zu locks lost)\n",
                    p.name, kLoss1.lowrate_bpsk_14, first_ok2, kBursts, lost2);
    }
}

// 14r2: the first frame after a lock, on bursts whose first preamble the
// first estimate of the carrier offset put far off. A narrow plan's offset
// estimate over every sample of the bodies had a long noise tail (SSB plan, 77
// of 256 bins: 7 of 4000 bursts at -4.37 dB were 0.07 to 0.27 subcarrier off,
// 0.02 is typical), and the fit on the active bins that followed could not
// repair so large a residual. Locked on that offset the bodies carry a phase
// ramp, the channel estimate and the noise estimate collapse (the preamble SNR
// reads its floor), the first frame's PLS fails, and the provisional lock is
// dropped: two frames lost until the next preamble. The search now scans the
// coherent metric on the active bins, and a lock measures the residual again
// before it commits (the receiver's check, which is cheap and independent).
// Each burst below (floor mode 48, three frames, a preamble every second
// frame, as the --burst option runs them) failed that way when the search took
// its offset from the full-band estimate and the receiver did not check it
// (the check off: 4 of this test's checks fail, the three bursts and the SSB
// run of 14r). Burst 997 at -5.37 dB lost its first PLS to a second,
// full-band estimate of the offset that the demodulator made after the search
// had already removed it (+5.9 Hz from noise); the demodulator is now told the
// offset is known and keeps none of its own. The lock must stand on the first preamble, the PLS of the
// first frame must pass, and every frame must be cut.
void testFirstFramePls() {
    std::printf("=== 14r2: first frame after a lock whose search offset was far off ===\n");
    struct B { const char* name; OFDMParams o; double esn0; uint32_t seed; };
    // Seed 2406 (lead-in 171 samples) lost its first preamble at every level: the
    // search found it and continues() refused it by chance (see testStartSweep).
    const B bs[] = { {"SSB FFT 256 at 8 kHz", ssbOfdm(), -4.37, 2406},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), -3.37, 2406},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), -4.37, 296},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), -5.37, 816},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), -5.37, 997},
                     {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8), -5.37, 1865} };
    for (const B& b : bs) {
        const BurstResult r = runSmallFftBurst(b.o, kLowRateFloor, b.esn0, b.seed, 3);
        char msg[260];
        std::snprintf(msg, sizeof msg, "%s at %.2f dB, burst %u: %llu acquisitions, %llu provisional locks dropped, %llu of %zu frames cut",
                      b.name, b.esn0, static_cast<unsigned>(b.seed), static_cast<unsigned long long>(r.acq),
                      static_cast<unsigned long long>(r.unconfirmed), static_cast<unsigned long long>(r.frames), r.sent_frames);
        std::printf("  %s\n", msg);
        check(r.acq == 1 && r.unconfirmed == 0 && r.frames == r.sent_frames, msg);
    }
}

// 14r3: the burst's start against the search windows. The same noise (seed
// 2406) with the burst slid one sample at a time: a first preamble missed for
// one lead-in length and found for its neighbors cannot be a window boundary
// (the window steps 896 samples here, so every boundary case recurs inside a
// 896-sample span) and is not the search's detection (the same lead-in is
// found at 30 dB). It is continues() refusing a true preamble because the
// first symbols behind it happened to correlate with the long body: at the old
// false-refusal probability of 1e-3 each look, and a preamble gets two (the
// window that finds it, and the window the lock re-searches from the preamble's
// start), so lead-ins 171, 914, and 915 of 1500 were lost at -3.37, -4.37, and
// -5.37 dB alike (one noise realization scales with the level) and none at 30
// dB. The probability is now 1e-5; the sweep covers the three lead-ins with
// their neighbors and every seventh length across 1500 samples (more than a
// window step of 896), at the floor and at 30 dB. Every burst must be found on
// its first preamble: one acquisition, no provisional lock dropped, every frame
// cut. 257 bursts a level, about 6 s each.
void testStartSweep() {
    std::printf("=== 14r3: burst start slid against the search windows (SSB, noise seed 2406) ===\n");
    std::vector<long> pads;
    for (long p = 0; p < 1500; p += 7) pads.push_back(p);
    for (long p = 160; p <= 180; ++p) pads.push_back(p);
    for (long p = 905; p <= 925; ++p) pads.push_back(p);
    std::sort(pads.begin(), pads.end());
    pads.erase(std::unique(pads.begin(), pads.end()), pads.end());
    const OFDMParams o = ssbOfdm();
    for (double esn0 : {kLoss1.lowrate_bpsk_14, 30.0}) {
        size_t missed = 0;
        std::string which;
        for (long pad : pads) {
            const BurstResult r = runSmallFftBurst(o, kLowRateFloor, esn0, 2406, 3, pad);
            if (!(r.acq == 1 && r.unconfirmed == 0 && r.frames == r.sent_frames)) {
                ++missed;
                if (which.size() < 60) which += (which.empty() ? "" : ",") + std::to_string(pad);
            }
        }
        char msg[300];
        std::snprintf(msg, sizeof msg, "SSB FFT 256 at 8 kHz, %.2f dB: %zu of %zu lead-in lengths missed the first preamble%s%s (need 0)",
                      esn0, missed, pads.size(), which.empty() ? "" : ": ", which.c_str());
        std::printf("  %s\n", msg);
        check(missed == 0, msg);
    }
}
// ---------------------------------------------------------------------------
// 14x: the window delay through real timing steps and through a two-ray
// channel. One burst: 6 frames, a preamble before the first only, `drop`
// samples removed from the stream half way through the second frame (a real
// timing step: everything after it arrives `drop` samples early), an optional
// second ray (gain 0.7, delay cp/2, a fixed phase), noise at `esn0_db`, 16
// symbols of noise after the signal.
// ---------------------------------------------------------------------------
struct TrackBurst { uint64_t sent = 0, ok = 0, decoded = 0, realigned = 0, jumps = 0, followed = 0; };

TrackBurst runTrackBurst(const OFDMParams& o, double esn0_db, uint32_t seed, int drop, double ray_gain, bool qpsk) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig cfg = makeCfg(o, m48, qpsk ? q : m48, 0.0, kLowRateFloor);
    cfg.preamble_every_frames = 6;
    CarrierTx tx(cfg);
    Packets pk(0x9E000000u + seed);
    const size_t sym = cfg.ofdm.symbolLength(), cp = cfg.ofdm.cpLength();
    const size_t pad = 37 + (seed * 2654435761u) % (3 * sym);
    ComplexBuf x(pad, ComplexSample(0.f, 0.f));
    for (size_t f = 0; f < 6; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
    }
    if (drop > 0) {
        const size_t at = pad + carrierPreambleSamples(cfg) + carrierFrameSamples(cfg) * 3 / 2;
        x.erase(x.begin() + static_cast<std::ptrdiff_t>(at), x.begin() + static_cast<std::ptrdiff_t>(at) + drop);
    }
    if (ray_gain > 0.0) {
        const size_t d2 = cp / 2;
        const ComplexSample g(static_cast<float>(ray_gain * std::cos(1.1)), static_cast<float>(ray_gain * std::sin(1.1)));
        ComplexBuf y = x;
        for (size_t i = d2; i < x.size(); ++i) y[i] += g * x[i - d2];
        x.swap(y);
    }
    x.resize(x.size() + 16 * sym, ComplexSample(0.f, 0.f));
    addNoise(x, sigma2For(cfg, esn0_db), 0x9E100000u + seed);
    CarrierRx rx(cfg);
    for (size_t i = 0; i < x.size(); i += 2048) rx.process(x.data() + i, std::min<size_t>(2048, x.size() - i));
    TrackBurst r;
    r.sent = tx.stats().codewords;
    r.ok = rx.stats().codewords_ok;
    r.decoded = rx.stats().codewords;
    r.realigned = rx.stats().window_realigned;
    r.jumps = rx.demodulator().windowJumpsSeen();
    r.followed = rx.demodulator().windowJumpsAccepted();
    return r;
}

struct TrackCase { const char* name; double esn0; int drop; double ray; bool qpsk; };

TrackBurst trackCell(const OFDMParams& o, const TrackCase& c, size_t bursts, size_t& bursts_realigned) {
    TrackBurst t;
    bursts_realigned = 0;
    for (size_t b = 0; b < bursts; ++b) {
        const TrackBurst r = runTrackBurst(o, c.esn0, static_cast<uint32_t>(b + 1), c.drop, c.ray, c.qpsk);
        t.sent += r.sent; t.ok += r.ok; t.decoded += r.decoded; t.realigned += r.realigned;
        t.jumps += r.jumps; t.followed += r.followed;
        if (r.realigned > 0) ++bursts_realigned;
    }
    return t;
}

// Gates, 200 bursts a cell. "Committed" is the count with the hold alone (the
// evidence readings turned off, every jump waits for kWindowJumpConfirm
// readings), measured on the same seeds; the evidence rule is gated against it.
//   steps of 2 to 4 samples at 15 dB: codewords ok at least 98 %. Measured with
//   the evidence rule / committed: FFT 64 1178, 1198, 1200 / 1031, 1015, 1010 of
//   1200; FFT 128 step 4 2400 / 2224 of 2400 (steps 2 and 3 at FFT 128 and all
//   SSB steps stay within the jump limit, 100 % either way).
//   floor (kLoss1 + 1 dB, mode 48), no step, step 2, step 4: no worse than the
//   committed count minus 1 % of the codewords sent (measured above it in all
//   nine cells).
//   two-ray 0.7 at cp/2: the window is never moved back at 10 dB (0 bursts);
//   at the floor codewords ok are at least 97 % of the committed count
//   (measured 1002 / 1196 / 1179 against 936 / 1199 / 1187).
struct TrackCommitted { size_t v[8]; };

void testWindowTracking(size_t bursts) {
    std::printf("=== 14x: window delay through timing steps and a two-ray channel, %zu bursts a cell ===\n", bursts);
    struct P { const char* name; OFDMParams o; TrackCommitted committed; };
    // Committed-hold counts of codewords ok in 200 bursts, in the order of `cases`.
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8), {{1031, 1015, 1010, 1180, 1090, 1003, 1200, 936}}},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16), {{2400, 2400, 2224, 1199, 1121, 1115, 2400, 1199}}},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), {{1200, 1200, 1200, 1191, 1186, 1181, 1200, 1187}}} };
    const double low = kLoss1.lowrate_bpsk_14 + 1.0;
    const TrackCase cases[] = {
        {"step 2, 15 dB",        15.0, 2, 0.0, true},
        {"step 3, 15 dB",        15.0, 3, 0.0, true},
        {"step 4, 15 dB",        15.0, 4, 0.0, true},
        {"no step, floor",       low,  0, 0.0, false},
        {"step 2, floor",        low,  2, 0.0, false},
        {"step 4, floor",        low,  4, 0.0, false},
        {"two-ray 0.7, 10 dB",   10.0, 0, 0.7, true},
        {"two-ray 0.7, floor",   low,  0, 0.7, false},
    };
    for (const P& p : ps) {
        for (size_t ci = 0; ci < sizeof cases / sizeof cases[0]; ++ci) {
            const TrackCase& c = cases[ci];
            size_t br = 0;
            const TrackBurst t = trackCell(p.o, c, bursts, br);
            const double pct = t.sent ? 100.0 * static_cast<double>(t.ok) / static_cast<double>(t.sent) : 0.0;
            // The pinned committed counts are for 200 bursts; scale for another count.
            const double committed = static_cast<double>(p.committed.v[ci]) * static_cast<double>(bursts) / 200.0;
            char msg[400];
            std::snprintf(msg, sizeof msg, "%s, %s (%.2f dB): codewords ok %llu of %llu (%.1f %%; committed hold %.0f), window moved back in %zu bursts (%llu times), jumps seen %llu followed %llu",
                          p.name, c.name, c.esn0, static_cast<unsigned long long>(t.ok), static_cast<unsigned long long>(t.sent),
                          pct, committed, br, static_cast<unsigned long long>(t.realigned),
                          static_cast<unsigned long long>(t.jumps), static_cast<unsigned long long>(t.followed));
            std::printf("  %s\n", msg);
            const double ok = static_cast<double>(t.ok), sent = static_cast<double>(t.sent);
            if (ci < 3) check(t.sent > 0 && ok >= 0.98 * sent, msg);
            else if (ci < 6) check(ok + 0.01 * sent >= committed, msg);
            else if (ci == 6) check(br == 0 && t.sent > 0, msg);
            else check(ok >= 0.97 * committed, msg);
        }
    }
}

// 14u: lock latency. The level control ahead of the receiver holds its gain
// only once the lock is reported, so a preamble must be found soon after it
// ends: a burst's first frame decodes through a gain that is still moving
// otherwise (engine burst test, 64-QAM 2/3 at 30 dB: 3 of 29 first frames
// undecoded with a search window of three preambles, none with a window of one
// and a half). Bursts after noise of every phase against the search windows,
// the receiver fed 256 samples at a time: the lock must stand within half a
// preamble, a cyclic prefix, and one chunk of the preamble's end, and the
// burst's frames must all be cut.
struct LatencyRun { bool locked = false; long latency = 0; size_t frames = 0, sent = 0; };

LatencyRun runLockLatency(const OFDMParams& o, double esn0_db, uint32_t seed, size_t frames) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    CarrierLinkConfig cfg = makeCfg(o, m48, m48, 0.0, kLowRateFloor);
    cfg.preamble_every_frames = 2;
    const size_t pre = carrierPreambleSamples(cfg);
    LatencyRun r;
    r.sent = frames;
    CarrierTx tx(cfg);
    Packets pk(0x9E000000u + seed);
    ComplexBuf x;
    const size_t pad = 37 + (seed * 2654435761u) % (3 * pre);
    x.assign(pad, ComplexSample(0.f, 0.f));
    for (size_t f = 0; f < frames; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
    }
    x.resize(x.size() + 3 * pre, ComplexSample(0.f, 0.f));
    addNoise(x, sigma2For(cfg, esn0_db), 0x9E100000u + seed);
    CarrierRx rx(cfg);
    const size_t chunk = 256;
    for (size_t i = 0; i < x.size(); i += chunk) {
        const size_t n = std::min(chunk, x.size() - i);
        rx.process(x.data() + i, n);
        if (!r.locked && rx.state() != CarrierRxState::Searching) {
            r.locked = true;
            r.latency = static_cast<long>(i + n) - static_cast<long>(pad + pre);
        }
    }
    r.frames = rx.stats().frames;
    return r;
}

void testLockLatency() {
    std::printf("=== 14u: lock latency after the preamble ===\n");
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()},
                     {"default plan", defaultOfdm()} };
    const size_t kBursts = 24, kFrames = 4;
    for (const P& p : ps) {
        for (double esn0 : {kLoss1.lowrate_bpsk_14 + 3.0, 30.0}) {
            const CarrierLinkConfig cfg = makeCfg(p.o, kLinkModeLowRateFrom, kLinkModeLowRateFrom, 0.0, kLowRateFloor);
            const long pre = static_cast<long>(carrierPreambleSamples(cfg));
            const long limit = pre / 2 + static_cast<long>(p.o.cpLength()) + 256;
            size_t locked = 0, within = 0, cut = 0;
            long worst = -1000000;
            for (size_t b = 0; b < kBursts; ++b) {
                const LatencyRun r = runLockLatency(p.o, esn0, static_cast<uint32_t>(b + 1), kFrames);
                if (r.locked) { ++locked; worst = std::max(worst, r.latency); }
                if (r.locked && r.latency <= limit) ++within;
                if (r.frames + 1 >= r.sent) ++cut;
            }
            char msg[300];
            std::snprintf(msg, sizeof msg, "%s at %.2f dB: %zu of %zu bursts locked, %zu within %ld samples of the preamble's end (worst %ld), %zu with every frame cut",
                          p.name, esn0, locked, kBursts, within, limit, worst, cut);
            std::printf("  %s\n", msg);
            check(locked == kBursts && within == kBursts && cut == kBursts, msg);
        }
    }
}

// 14v: the acquisition grid. A burst of floor mode 48 (preamble with the K the
// plan's rule gives) at a carrier offset of `off_sc` subcarriers (sign by seed
// parity), noise at Es/N0, through the whole receiver with the acquisition
// range `range_sc` (0: none, the receiver's default of 16 subcarriers; the
// search reaches 6 subcarriers past the range, the accept range is the range
// plus half a subcarrier). Offsets by class, with R the range:
//   in range      |off| <= R: must lock on the first preamble, decode, and
//                 report the offset to 0.1 subcarrier;
//   past the limit R + 1 and R + 4: the preamble is found and refused, nothing
//                 locks, no frame is delivered;
//   beyond the search R + 8, R + 12, 40: nothing may lock or deliver (a
//                 provisional lock dropped unconfirmed is allowed).
struct GridBurst { uint64_t acq = 0, frames = 0, refused = 0, unconfirmed = 0; size_t sent = 0, delivered = 0, corrupt = 0; uint64_t cw = 0, cw_ok = 0; double cfo_err_sc = 1e9; };

GridBurst runGridBurst(const OFDMParams& o, double range_sc, double off_sc, double esn0_db, uint32_t seed, size_t frames) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    CarrierLinkConfig cfg = makeCfg(o, m48, m48, 0.0, kLowRateFloor);
    cfg.preamble_every_frames = 2;
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    const double spacing = fs / static_cast<double>(cfg.ofdm.fft_size);
    if (range_sc > 0.0) {
        cfg.cfo_acquisition_range_hz = range_sc * spacing;
        const std::string why = validateCarrierLinkConfig(cfg);
        if (!why.empty()) { std::printf("grid config refused: %s\n", why.c_str()); std::exit(2); }
    }
    GridBurst r;
    r.sent = frames;
    CarrierTx tx(cfg);
    Packets pk(0x9F000000u + seed);
    ComplexBuf x;
    const size_t pad = 37 + (seed * 2654435761u) % (3 * cfg.ofdm.symbolLength());
    x.assign(pad, ComplexSample(0.f, 0.f));
    for (size_t f = 0; f < frames; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
    }
    const double off_hz = ((seed & 1u) ? -1.0 : 1.0) * off_sc * spacing;
    rotateCarrier(x, off_hz, fs);
    addNoise(x, sigma2For(cfg, esn0_db), 0x9F100000u + seed);
    CarrierRx rx(cfg);
    feedChunks(rx, x, 2048);
    const RxOut o2 = finish(rx, pk.sent);
    r.acq = o2.st.acquisitions; r.frames = o2.st.frames; r.refused = o2.st.offset_refused;
    r.unconfirmed = o2.st.acq_unconfirmed;
    r.cw = o2.st.codewords; r.cw_ok = o2.st.codewords_ok;
    r.delivered = o2.d.ids.size(); r.corrupt = o2.d.corrupt;
    r.cfo_err_sc = std::fabs(static_cast<double>(o2.cfo_hz) - off_hz) / spacing;
    return r;
}

struct GridCell { size_t n = 0, locked = 0, decoded = 0, refused = 0, falsel = 0, unconfirmed = 0, freq_ok = 0, delivered = 0; uint64_t cw = 0, cw_ok = 0; };

void testAcquisitionGrid(size_t bursts, bool full, int only_plan = -1, double low_shift_db = 0.0, bool beyond_only = false) {
    std::printf("=== 14v: acquisition grid (%zu bursts a cell%s) ===\n", bursts, full ? ", full grid" : "");
    struct P { const char* name; OFDMParams o; };
    std::vector<P> ps = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                          {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                          {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    if (full) ps.push_back({"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32)});
    enum Kind { In, Past, Beyond };
    struct Off { double sc, range; Kind kind; };
    std::vector<Off> offs;
    if (full) {
        for (double s : {0.45, 1.0, 5.0}) offs.push_back({s, 0.0, In});
        offs.push_back({20.0, 24.0, In});
        for (double s : {17.0, 20.0}) offs.push_back({s, 0.0, Past});
        for (double s : {25.0, 28.0}) offs.push_back({s, 24.0, Past});
        for (double s : {23.0, 24.0, 25.0, 26.0, 27.0, 28.0, 29.0, 30.0, 40.0}) offs.push_back({s, 0.0, Beyond});
        for (double s : {32.0, 36.0, 40.0}) offs.push_back({s, 24.0, Beyond});
    } else {
        for (double s : {0.45, 5.0}) offs.push_back({s, 0.0, In});
        offs.push_back({20.0, 24.0, In});
        offs.push_back({17.0, 0.0, Past});
        offs.push_back({28.0, 24.0, Past});
        offs.push_back({24.0, 0.0, Beyond});
        offs.push_back({36.0, 24.0, Beyond});
    }
    if (beyond_only) offs.erase(std::remove_if(offs.begin(), offs.end(), [](const Off& o) { return o.kind != Beyond; }), offs.end());
    const size_t kFrames = 4;
    int plan_i = -1;
    for (const P& p : ps) {
        if (only_plan >= 0 && ++plan_i != only_plan) continue;
        const double half = static_cast<double>(p.o.fft_size) / 2.0;
        const SubcarrierAllocation al = computeAllocation(p.o);
        const bool narrow = 2 * (al.dataCount() + al.pilotCount()) < p.o.fft_size;   // the active band under half the FFT
        // The most robust mode's 1 % point through CarrierTx, noise and
        // CarrierRx on the small plans is 1 dB above kLoss1 (measured with 30
        // bursts a cell, codewords ok at -4.37 dB / -3.37 dB / -2.37 dB: FFT
        // 64 84 to 89 % / 99 to 100 % / 100 %; FFT 128 92 to 100 % / 100 % /
        // 100 %; SSB 72 to 76 % / 99.2 to 100 % / 100 %), so the low level is
        // kLoss1 + 1 dB; the lock itself is gated at -4.37 dB by 14r.
        const double low = kLoss1.lowrate_bpsk_14 + 1.0 + low_shift_db;
        const double levels[] = {low, 10.0, 30.0};
        std::printf("  %s\n    offset(sc) range  level(dB)  locked decoded refused false unconfirmed delivered  codewords ok\n", p.name);
        for (const Off& of : offs) {
            // An offset at or past half the sample rate wraps onto the other
            // side of the band and means nothing; the range must also fit the
            // plan (validation refuses ranges past rate/2 - 7 spacings).
            if (of.sc >= half - 0.5) continue;
            if (of.range > 0.0 && of.range > half - 7.0) continue;
            for (double esn0 : levels) {
                GridCell c;
                for (size_t b = 0; b < bursts; ++b) {
                    const GridBurst r = runGridBurst(p.o, of.range, of.sc, esn0, static_cast<uint32_t>(b + 1), kFrames);
                    ++c.n;
                    const bool first = r.acq == 1 && r.frames + 1 >= r.sent;
                    const bool dec = first && r.corrupt == 0 && r.cw > 0 && r.cw_ok == r.cw;
                    if (of.kind == In) {
                        if (first) { ++c.locked; c.cw += r.cw; c.cw_ok += r.cw_ok; }
                        if (dec) ++c.decoded;
                        if (first && r.cfo_err_sc < 0.1) ++c.freq_ok;
                    } else {
                        if (r.refused > 0 && r.acq == 0) ++c.refused;
                        if (r.acq > 0 || r.frames > 0 || r.delivered > 0) ++c.falsel;
                    }
                    c.unconfirmed += r.unconfirmed;
                    c.delivered += r.delivered;
                }
                std::printf("    %9.2f %5.0f %9.2f  %6zu %7zu %7zu %5zu %11zu %9zu  %5.1f %%\n", of.sc, of.range, esn0, c.locked, c.decoded, c.refused, c.falsel, c.unconfirmed, c.delivered,
                            c.cw ? 100.0 * static_cast<double>(c.cw_ok) / static_cast<double>(c.cw) : 0.0);
                char msg[260];
                const bool lowlvl = esn0 < 0.0;
                const size_t need_pct = lowlvl ? 95 : 100;
                if (of.kind == In) {
                    std::snprintf(msg, sizeof msg, "%s, offset %.2f sc (range %.0f) at %.2f dB: %zu of %zu locked on the first preamble, %zu with every codeword ok, codewords ok %llu of %llu, %zu with the offset within 0.1 sc (need locked and codewords ok at least %zu %%)",
                                  p.name, of.sc, of.range, esn0, c.locked, c.n, c.decoded, static_cast<unsigned long long>(c.cw_ok), static_cast<unsigned long long>(c.cw), c.freq_ok, need_pct);
                    check(c.locked * 100 >= c.n * need_pct && c.cw_ok * 100 >= c.cw * need_pct && c.cw > 0 && c.freq_ok * 100 >= c.locked * 99, msg);
                } else if (of.kind == Past) {
                    std::snprintf(msg, sizeof msg, "%s, offset %.2f sc past the limit (range %.0f) at %.2f dB: %zu of %zu refused, %zu with a lock or a frame (need refused >= %zu %%, none locked)",
                                  p.name, of.sc, of.range, esn0, c.refused, c.n, c.falsel, need_pct);
                    check(c.falsel == 0 && c.refused * 100 >= c.n * need_pct, msg);
                } else {
                    std::snprintf(msg, sizeof msg, "%s, offset %.2f sc beyond the search (range %.0f) at %.2f dB: %zu of %zu bursts with a lock or a frame that survived (need 0), %zu dropped unconfirmed",
                                  p.name, of.sc, of.range, esn0, c.falsel, c.n, c.unconfirmed);
                    check(c.falsel == 0, msg);
                    // A narrow plan (the SSB plan, 77 of 256 bins) searches 12
                    // subcarriers past its range, so a preamble past the range
                    // is found at its own offset and refused instead of
                    // aliasing into the range and being dropped after a
                    // provisional lock. Measured on the SSB plan with 100 bursts
                    // a cell, 24 cells at 23 to 40 subcarriers at 10 and 30 dB:
                    // unconfirmed 7 to 18 a cell before, 0 in every cell after.
                    // The wider plans stay at 0 to 4 in 300, so no gate there.
                    if (narrow) {
                        std::snprintf(msg, sizeof msg, "%s, offset %.2f sc (range %.0f) at %.2f dB: %zu of %zu bursts dropped unconfirmed (need 0)",
                                      p.name, of.sc, of.range, esn0, c.unconfirmed, c.n);
                        check(c.unconfirmed == 0, msg);
                    }
                }
            }
        }
    }
}

// 14v2: the accept limit at its edge. The limit is the acquisition range plus
// half a subcarrier (16 subcarriers when there is no range): a preamble 0.1
// subcarrier inside must lock on the first preamble and decode, one 0.1 outside
// must be refused, counted, and never locked on, at 30 dB and at the floor.
// Both refusals of CarrierRx::acquire (the search's offset past the limit, and
// the offset the lock's own check moves it to) count in offset_refused; this
// pair holds the decision to the limit within 0.1 subcarrier, which the search
// meets (rms error 0.001 at 10 dB). The second refusal alone cannot be made to
// happen by a signal: it needs the search to read inside the limit and the check
// to move it outside, and the search's error beyond 0.1 subcarrier is 0 of 4000
// hits at -4.37 dB.
void testAcceptEdge() {
    std::printf("=== 14v2: the accept limit at its edge ===\n");
    struct P { const char* name; OFDMParams o; double range_sc; double limit_sc; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8, no range", smallFftParams(64, 12000, 8), 0.0, kCarrierDriftLimitSubcarriers},
                     {"SSB FFT 256 at 8 kHz, no range", ssbOfdm(), 0.0, kCarrierDriftLimitSubcarriers},
                     {"SSB FFT 256 at 8 kHz, range 24", ssbOfdm(), 24.0, 24.5} };
    for (const P& p : ps) {
        for (double esn0 : {30.0, kLoss1.lowrate_bpsk_14 + 3.0}) {
            size_t in_ok = 0, out_ok = 0;
            const size_t n = 4;
            for (uint32_t s = 1; s <= n; ++s) {   // odd seeds turn the carrier down, even seeds up
                const GridBurst a = runGridBurst(p.o, p.range_sc, p.limit_sc - 0.1, esn0, 7000 + s, 3);
                if (a.acq == 1 && a.refused == 0 && a.frames >= a.sent - 1) ++in_ok;
                const GridBurst b = runGridBurst(p.o, p.range_sc, p.limit_sc + 0.1, esn0, 7100 + s, 3);
                if (b.acq == 0 && b.refused > 0 && b.frames == 0) ++out_ok;
            }
            char msg[300];
            std::snprintf(msg, sizeof msg, "%s at %.2f dB: %zu of %zu bursts 0.1 subcarrier inside the limit (%.1f) locked, %zu of %zu 0.1 outside refused and not locked",
                          p.name, esn0, in_ok, n, p.limit_sc, out_ok, n);
            std::printf("  %s\n", msg);
            check(in_ok == n && out_ok == n, msg);
        }
    }
}

// 14z: what a provisional lock that is dropped unconfirmed costs. A burst of
// `a_frames` frames at a carrier offset past the search (the receiver takes it
// for a preamble at an aliased offset, locks provisionally, and drops the lock
// when the first frame's PLS fails), directly followed by an in-range burst of
// 4 frames at 0.45 subcarrier, so the second preamble arrives one preamble
// spacing (a_frames = 2) or one frame (a_frames = 1) after the first. The
// control is the same stream with silence in place of the first burst.
struct ProvTrial {
    uint64_t acq = 0, unconfirmed = 0;
    size_t delivered = 0, sent = 0;
    long lock_at = -1, drop_at = -1;   // sample index (64-sample chunks) of the provisional lock and of its drop
    long b_start = 0;
};

ProvTrial runProvTrial(const OFDMParams& o, double off_a_sc, double esn0_db, uint32_t seed, size_t a_frames, bool with_a) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    CarrierLinkConfig cfg = makeCfg(o, m48, m48, 0.0, kLowRateFloor);
    cfg.preamble_every_frames = 2;
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    const double spacing = fs / static_cast<double>(cfg.ofdm.fft_size);
    const size_t pad = 37 + (seed * 2654435761u) % (3 * cfg.ofdm.symbolLength());
    ComplexBuf xa(pad, ComplexSample(0.f, 0.f));
    {
        CarrierTx tx(cfg);
        Packets pk(0x9E000000u + seed);
        for (size_t f = 0; f < a_frames; ++f) {
            pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
            tx.emitFrame(xa);
        }
    }
    ComplexBuf xb;
    CarrierTx txb(cfg);
    Packets pkb(0x9E100000u + seed);
    for (size_t f = 0; f < 4; ++f) {
        pkb.topUp(txb, 2 * txb.framePayloadBytes() + 64);
        txb.emitFrame(xb);
    }
    rotateCarrier(xb, 0.45 * spacing, fs);
    if (with_a) rotateCarrier(xa, ((seed & 1u) ? -1.0 : 1.0) * off_a_sc * spacing, fs);
    else std::fill(xa.begin(), xa.end(), ComplexSample(0.f, 0.f));
    ProvTrial r;
    r.b_start = static_cast<long>(xa.size());
    ComplexBuf x = xa;
    x.insert(x.end(), xb.begin(), xb.end());
    x.insert(x.end(), 2 * cfg.ofdm.symbolLength(), ComplexSample(0.f, 0.f));
    addNoise(x, sigma2For(cfg, esn0_db), 0x9E200000u + seed);
    CarrierRx rx(cfg);
    const size_t chunk = 64;
    for (size_t i = 0; i < x.size(); i += chunk) {
        rx.process(x.data() + i, std::min(chunk, x.size() - i));
        const long at = static_cast<long>(std::min(x.size(), i + chunk));
        if (r.lock_at < 0 && rx.state() == CarrierRxState::Locked) r.lock_at = at;
        if (r.lock_at >= 0 && r.drop_at < 0 && rx.stats().acq_unconfirmed > 0) r.drop_at = at;
    }
    const RxOut out = finish(rx, pkb.sent);
    r.acq = out.st.acquisitions;
    r.unconfirmed = out.st.acq_unconfirmed;
    r.delivered = out.d.ids.size();
    r.sent = pkb.sent.size();
    return r;
}

void measureProvisionalCost(size_t bursts, int only_plan, double off_sc, double esn0_db) {
    std::printf("=== 14z: cost of a dropped provisional lock (offset %.1f sc, %.2f dB, %zu bursts a cell) ===\n", off_sc, esn0_db, bursts);
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    std::printf("  plan                       first burst  dropped locks  mean s locked  second burst in those: packets delivered, control, bursts with fewer than control, first burst ends (s) after its preamble\n");
    int pi = -1;
    for (const P& p : ps) {
        if (only_plan >= 0 && ++pi != only_plan) continue;
        const CarrierLinkConfig cfg = makeCfg(p.o, kLinkModeLowRateFrom, kLinkModeLowRateFrom, 0.0, kLowRateFloor);
        const double frame_s = static_cast<double>(cfg.frame.symbols_per_frame * cfg.ofdm.symbolLength()) / static_cast<double>(p.o.sample_rate);
        for (size_t a_frames : {static_cast<size_t>(2), static_cast<size_t>(1)}) {
            size_t dropped = 0, deliv = 0, ctrl = 0, worse = 0;
            double sec = 0.0;
            for (size_t b = 0; b < bursts; ++b) {
                const uint32_t seed = static_cast<uint32_t>(b + 1);
                const ProvTrial t = runProvTrial(p.o, off_sc, esn0_db, seed, a_frames, true);
                if (t.unconfirmed == 0 || t.lock_at < 0 || t.drop_at < 0) continue;
                const ProvTrial c = runProvTrial(p.o, off_sc, esn0_db, seed, a_frames, false);
                ++dropped;
                sec += static_cast<double>(t.drop_at - t.lock_at) / static_cast<double>(p.o.sample_rate);
                deliv += t.delivered;
                ctrl += c.delivered;
                if (t.delivered < c.delivered) ++worse;
            }
            std::printf("  %-26s %2zu frames    %9zu       %9.2f      %zu, %zu, %zu   (frame %.2f s)\n", p.name, a_frames, dropped,
                        dropped ? sec / static_cast<double>(dropped) : 0.0, deliv, ctrl, worse, frame_s);
        }
    }
}

// 14y: far-end diagnosis. The transmitter of one plan, the receiver of another.
// `far` differs from `near` in the number of long preamble symbols (K), in the
// frame length (so the plan check), or in the PLS copy count. The burst is 8
// frames with a preamble every 2 frames; the receiver must report what the far
// end sends (CarrierRxStats::far_long_syms, far_plan_check, far_pls_copies)
// within the first 3 preamble periods, and a matching far end, noise alone,
// and payload alone must report nothing.
struct FarCase { const char* name; int dk; int dsym; int copies_far; };

CarrierLinkConfig farConfig(const OFDMParams& o, size_t K, int dsym, int copies) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    CarrierLinkConfig c = makeCfg(o, m48, m48, 0.0, kLowRateFloor);
    c.preamble_every_frames = 2;
    c.frame.preamble_long_syms = static_cast<uint8_t>(K);
    c.frame.symbols_per_frame = static_cast<size_t>(static_cast<int>(c.frame.symbols_per_frame) + dsym);
    if (copies > 0) c.frame.pls_copies = static_cast<uint8_t>(copies);
    const std::string why = validateCarrierLinkConfig(c);
    if (!why.empty()) { std::printf("far config refused: %s\n", why.c_str()); std::exit(2); }
    return c;
}

struct FarRun {
    bool long_seen = false, plan_seen = false;   // reported within the limit
    size_t long_at = 0, plan_at = 0, limit = 0;
    int far_long = 0, far_plan = -1, far_copies = 0;
    uint64_t long_events = 0, plan_events = 0, acq = 0;
};

FarRun runFarEnd(const CarrierLinkConfig& tx_cfg, const CarrierLinkConfig& rx_cfg, double esn0_db, uint32_t seed) {
    FarRun r;
    CarrierTx tx(tx_cfg);
    Packets pk(0xFA700000u + seed);
    ComplexBuf x;
    const size_t pad = 37 + (seed * 2654435761u) % (3 * tx_cfg.ofdm.symbolLength());
    x.assign(pad, ComplexSample(0.f, 0.f));
    for (size_t f = 0; f < 8; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
    }
    addNoise(x, sigma2For(tx_cfg, esn0_db), 0xFA800000u + seed);
    r.limit = pad + 3 * (carrierPreambleSamples(tx_cfg) + 2 * carrierFrameSamples(tx_cfg));
    CarrierRx rx(rx_cfg);
    size_t fed = 0;
    for (size_t i = 0; i < x.size(); i += 2048) {
        const size_t n = std::min<size_t>(2048, x.size() - i);
        rx.process(x.data() + i, n);
        fed = i + n;
        const CarrierRxStats& s = rx.stats();
        if (!r.long_seen && s.far_long_events > 0) { r.long_seen = fed <= r.limit; r.long_at = fed; r.far_long = s.far_long_syms; }
        if (!r.plan_seen && s.far_plan_events > 0) { r.plan_seen = fed <= r.limit; r.plan_at = fed; r.far_plan = s.far_plan_check; r.far_copies = s.far_pls_copies; }
    }
    const CarrierRxStats& s = rx.stats();
    r.long_events = s.far_long_events; r.plan_events = s.far_plan_events; r.acq = s.acquisitions;
    if (!r.long_seen) r.far_long = s.far_long_syms;
    if (!r.plan_seen) { r.far_plan = s.far_plan_check; r.far_copies = s.far_pls_copies; }
    return r;
}

void testFarEnd(size_t seeds) {
    std::printf("=== 14y: far-end diagnosis (%zu seeds a cell) ===\n", seeds);
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    for (const P& p : ps) {
        const CarrierLinkConfig base = farConfig(p.o, makeCfg(p.o, kLinkModeLowRateFrom, kLinkModeLowRateFrom, 0.0, kLowRateFloor).frame.preamble_long_syms, 0, 0);
        const size_t K0 = base.frame.preamble_long_syms;
        // At mode 48's loss point a real body reads about 13 on FFT 64 (mean of
        // 5 bodies, spread 3, lowest 3) against about 1 on noise or payload, so a
        // body count that tests each body alone calls a matching far end another
        // K (216 reports over 200 acquisitions on FFT 64, 68 on SSB before the
        // count was decided jointly over the run). The floor cells below gate
        // the matching pair on every plan; `--farfloor` measures the rest.
        for (double esn0 : {kLoss1.lowrate_bpsk_14, 10.0, 30.0}) {
            if (esn0 < 0.0) {
                // 60 bursts each, one acquisition a burst: none may report.
                uint64_t events = 0, acq = 0;
                size_t locked = 0;
                const size_t floor_seeds = std::max<size_t>(seeds, 60);
                for (size_t s = 0; s < floor_seeds; ++s) {
                    const FarRun r = runFarEnd(base, base, esn0, static_cast<uint32_t>(s + 1));
                    events += r.long_events + r.plan_events; acq += r.acq;
                    if (r.acq >= 1) ++locked;
                }
                char msg[300];
                std::snprintf(msg, sizeof msg, "%s, matching far end (K %zu), %.2f dB: %llu far-end reports over %llu acquisitions in %zu bursts (need none), %zu bursts locked",
                              p.name, K0, esn0, static_cast<unsigned long long>(events), static_cast<unsigned long long>(acq), floor_seeds, locked);
                std::printf("  %s\n", msg);
                check(events == 0 && locked * 10 >= floor_seeds * 9, msg);
                // A K mismatch at the floor: reported within 3 periods in at
                // least 80 % of the bursts (`--farfloor 200` measured FFT 64
                // 196 and 178 of 200, FFT 128 200 and 200, SSB 199 and 198;
                // 3 and 8 of 200 on FFT 64 with the per-body count), and
                // another count in at most 10 % (measured 3 and 7, 0, 1 and 1).
                struct FCell { const char* what; size_t far_k, near_k; };
                const FCell fcells[] = { {"far end K+2, this end K", K0 + 2, K0}, {"far end K, this end K+2", K0, K0 + 2} };
                for (const FCell& c : fcells) {
                    const CarrierLinkConfig tx_cfg = farConfig(p.o, c.far_k, 0, 0), rx_cfg = farConfig(p.o, c.near_k, 0, 0);
                    size_t ok = 0, wrong = 0;
                    for (size_t s = 0; s < floor_seeds; ++s) {
                        const FarRun r = runFarEnd(tx_cfg, rx_cfg, esn0, static_cast<uint32_t>(s + 1));
                        if (r.long_seen && r.far_long == static_cast<int>(c.far_k)) ++ok;
                        if (r.long_events > 0 && r.far_long != static_cast<int>(c.far_k)) ++wrong;
                    }
                    char fmsg[300];
                    std::snprintf(fmsg, sizeof fmsg, "%s, %s (K %zu), %.2f dB: %zu of %zu bursts reported K = %zu within 3 preamble periods, %zu reported another count",
                                  p.name, c.what, c.far_k, esn0, ok, floor_seeds, c.far_k, wrong);
                    std::printf("  %s\n", fmsg);
                    check(ok * 10 >= floor_seeds * 8 && wrong * 10 <= floor_seeds, fmsg);
                }
                continue;
            }
            const size_t n_seeds = seeds;
            struct Cell { const char* what; size_t far_k, near_k; };
            const Cell cells[] = { {"far end K+2, this end K", K0 + 2, K0}, {"far end K, this end K+2", K0, K0 + 2} };
            for (const Cell& c : cells) {
                const CarrierLinkConfig tx_cfg = farConfig(p.o, c.far_k, 0, 0), rx_cfg = farConfig(p.o, c.near_k, 0, 0);
                size_t ok = 0, wrong = 0;
                for (size_t s = 0; s < seeds; ++s) {
                    const FarRun r = runFarEnd(tx_cfg, rx_cfg, esn0, static_cast<uint32_t>(s + 1));
                    if (r.long_seen && r.far_long == static_cast<int>(c.far_k)) ++ok;
                    if (r.long_events > 0 && r.far_long != static_cast<int>(c.far_k)) ++wrong;
                }
                char msg[300];
                std::snprintf(msg, sizeof msg, "%s, %s (K %zu), %.0f dB: %zu of %zu bursts reported K = %zu within 3 preamble periods, %zu reported another count",
                              p.name, c.what, c.far_k, esn0, ok, seeds, c.far_k, wrong);
                std::printf("  %s\n", msg);
                check(ok * 10 >= seeds * 9 && wrong == 0, msg);
            }
            // Another frame length, and another PLS copy count: the plan check.
            struct PCell { const char* what; int dsym; int copies; };
            const PCell pcells[] = { {"far end 3 symbols longer frame", 3, 0}, {"far end 2 PLS copies", 0, 2} };
            for (const PCell& c : pcells) {
                if (c.copies > 0 && c.copies == base.frame.pls_copies) continue;
                const CarrierLinkConfig tx_cfg = farConfig(p.o, K0, c.dsym, c.copies), rx_cfg = farConfig(p.o, K0, 0, 0);
                const int want = static_cast<int>(linkPlanCheck(tx_cfg.frame));
                if (want == static_cast<int>(linkPlanCheck(rx_cfg.frame))) { std::printf("  note: %s has the same plan check\n", c.what); continue; }
                size_t ok = 0, wrong = 0, long_wrong = 0;
                for (size_t s = 0; s < seeds; ++s) {
                    const FarRun r = runFarEnd(tx_cfg, rx_cfg, esn0, static_cast<uint32_t>(s + 1));
                    if (r.plan_seen && r.far_plan == want) ++ok;
                    if (r.plan_events > 0 && r.far_plan != want) ++wrong;
                    long_wrong += r.long_events;
                }
                char msg[300];
                std::snprintf(msg, sizeof msg, "%s, %s, %.0f dB: %zu of %zu bursts reported plan check %d within 3 preamble periods, %zu another one, %zu body counts",
                              p.name, c.what, esn0, ok, seeds, want, wrong, long_wrong);
                std::printf("  %s\n", msg);
                check(ok * 10 >= seeds * 9 && wrong == 0 && long_wrong == 0, msg);
            }
            // A matching far end reports nothing, and decodes.
            {
                size_t quiet = 0, locked = 0;
                for (size_t s = 0; s < n_seeds; ++s) {
                    const FarRun r = runFarEnd(base, base, esn0, static_cast<uint32_t>(s + 1));
                    if (r.long_events == 0 && r.plan_events == 0 && r.far_long == 0 && r.far_plan == -1) ++quiet;
                    if (r.acq == 1) ++locked;
                }
                char msg[300];
                std::snprintf(msg, sizeof msg, "%s, matching far end (K %zu), %.2f dB: %zu of %zu bursts reported nothing, %zu locked once",
                              p.name, K0, esn0, quiet, n_seeds, locked);
                std::printf("  %s\n", msg);
                check(quiet == n_seeds && locked == n_seeds, msg);
            }
        }
        // Noise alone and payload alone (30 dB, turned by up to 12 subcarriers), whole receiver.
        {
            const double fs = static_cast<double>(base.ofdm.sample_rate);
            const double spacing = fs / static_cast<double>(base.ofdm.fft_size);
            const size_t advance = std::max<size_t>(carrierPreambleSamples(base) / 2, 1);
            struct Src { const char* name; bool payload; double esn0; };
            const Src srcs[] = { {"noise alone", false, 0.0}, {"payload alone at 30 dB", true, 30.0} };
            for (const Src& s : srcs) {
                uint64_t events = 0;
                size_t windows = 0;
                for (size_t t = 0; t < 2; ++t) {
                    CarrierTx tx(base);
                    Packets pk(0xFA900000u + static_cast<uint32_t>(t));
                    ComplexBuf x;
                    for (int f = 0; f < 61; ++f) { pk.topUp(tx, 2 * tx.framePayloadBytes() + 64); tx.emitFrame(x); }
                    x.erase(x.begin(), x.begin() + static_cast<ptrdiff_t>(carrierPreambleSamples(base) + carrierFrameSamples(base)));
                    if (!s.payload) std::fill(x.begin(), x.end(), ComplexSample(0.f, 0.f));
                    else rotateCarrier(x, (static_cast<double>(t) - 0.5) * 20.0 * spacing, fs);
                    addNoise(x, sigma2For(base, s.payload ? s.esn0 : 0.0), 0xFAA00000u + static_cast<uint32_t>(t));
                    CarrierRx rx(base);
                    for (size_t i = 0; i < x.size(); i += 2048) rx.process(x.data() + i, std::min<size_t>(2048, x.size() - i));
                    events += rx.stats().far_long_events + rx.stats().far_plan_events;
                    windows += x.size() / advance;
                }
                char msg[300];
                std::snprintf(msg, sizeof msg, "%s, %s: %llu reports over about %zu search windows (need none, at least 200 windows)",
                              p.name, s.name, static_cast<unsigned long long>(events), windows);
                std::printf("  %s\n", msg);
                check(events == 0 && windows >= 200, msg);
            }
        }
    }
    // A look at another body count waits for the next look to agree. After
    // reset() the receiver is as new, so a look before it must not pair with
    // one after it. One burst of a single frame holds one preamble.
    {
        const OFDMParams o = smallFftParams(64, 12000, 8);
        const size_t K0 = farConfig(o, makeCfg(o, kLinkModeLowRateFrom, kLinkModeLowRateFrom, 0.0, kLowRateFloor).frame.preamble_long_syms, 0, 0).frame.preamble_long_syms;
        const CarrierLinkConfig tx_cfg = farConfig(o, K0 + 2, 0, 0), rx_cfg = farConfig(o, K0, 0, 0);
        auto burst = [&](uint32_t seed) {
            CarrierTx tx(tx_cfg);
            Packets pk(0xFB100000u + seed);
            ComplexBuf x(61 + seed * 7, ComplexSample(0.f, 0.f));
            pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
            tx.emitFrame(x);
            addNoise(x, sigma2For(tx_cfg, 30.0), 0xFB200000u + seed);
            x.insert(x.end(), 4 * carrierFrameSamples(tx_cfg), ComplexSample(0.f, 0.f));
            return x;
        };
        auto feed = [](CarrierRx& rx, const ComplexBuf& x) {
            for (size_t i = 0; i < x.size(); i += 2048) rx.process(x.data() + i, std::min<size_t>(2048, x.size() - i));
        };
        CarrierRx rx(rx_cfg);
        feed(rx, burst(1));
        const uint64_t after_one = rx.stats().far_long_events;
        feed(rx, burst(2));
        const uint64_t paired = rx.stats().far_long_events;
        char msg[300];
        std::snprintf(msg, sizeof msg, "far end K+2: one look reports nothing (%llu), a second look at the same length without a reset reports (%llu, need at least 1)",
                      static_cast<unsigned long long>(after_one), static_cast<unsigned long long>(paired));
        std::printf("  %s\n", msg);
        check(after_one == 0 && paired >= 1, msg);

        CarrierRx rr(rx_cfg);
        feed(rr, burst(1));
        rr.reset();
        feed(rr, burst(2));
        const uint64_t across = rr.stats().far_long_events;
        std::snprintf(msg, sizeof msg, "far end K+2: a look, reset(), one more look: %llu reports (need none)", static_cast<unsigned long long>(across));
        std::printf("  %s\n", msg);
        check(across == 0, msg);
    }
}

// `--farfloor [seeds]`: far-end body counts at the floor, a matching pair and the
// two K mismatches at -4.37, 10, and 30 dB, one line a cell.
void measureFarFloor(size_t seeds, int only_plan = -1) {
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    int plan_i = -1;
    for (const P& p : ps) {
        if (only_plan >= 0 && ++plan_i != only_plan) continue;
        const CarrierLinkConfig base = farConfig(p.o, makeCfg(p.o, kLinkModeLowRateFrom, kLinkModeLowRateFrom, 0.0, kLowRateFloor).frame.preamble_long_syms, 0, 0);
        const size_t K0 = base.frame.preamble_long_syms;
        for (double esn0 : {kLoss1.lowrate_bpsk_14, 10.0, 30.0}) {
            uint64_t events = 0, acq = 0;
            size_t quiet = 0;
            for (size_t s = 0; s < seeds; ++s) {
                const FarRun r = runFarEnd(base, base, esn0, static_cast<uint32_t>(s + 1));
                events += r.long_events; acq += r.acq;
                if (r.long_events == 0) ++quiet;
            }
            std::printf("%-26s %6.2f dB matching K %zu: far_long_events %llu over %llu acquisitions, %zu of %zu bursts quiet\n",
                        p.name, esn0, K0, static_cast<unsigned long long>(events), static_cast<unsigned long long>(acq), quiet, seeds);
            const size_t far_ks[2] = { K0 + 2, K0 };
            const size_t near_ks[2] = { K0, K0 + 2 };
            for (int c = 0; c < 2; ++c) {
                size_t ok = 0, wrong = 0;
                for (size_t s = 0; s < seeds; ++s) {
                    const FarRun r = runFarEnd(farConfig(p.o, far_ks[c], 0, 0), farConfig(p.o, near_ks[c], 0, 0), esn0, static_cast<uint32_t>(s + 1));
                    if (r.long_seen && r.far_long == static_cast<int>(far_ks[c])) ++ok;
                    if (r.long_events > 0 && r.far_long != static_cast<int>(far_ks[c])) ++wrong;
                }
                std::printf("%-26s %6.2f dB far K %zu, this end K %zu: reported K within 3 periods %zu of %zu, another count %zu\n",
                            p.name, esn0, far_ks[c], near_ks[c], ok, seeds, wrong);
            }
        }
    }
}

// 14s: the periodic check scans with an FFT cross-correlation and evaluates the
// exact statistic only at the best candidates. Against the exact statistic at
// every start of its range (the same check asked for one start at a time) on
// the check's own range: on a real preamble and on payload, at -4.37 dB, 0 dB,
// and 30 dB, with and without a strong tone beside the band. The statistic
// must agree to 0.1 % and the position exactly.
void testCheckScanExact() {
    std::printf("=== 14s: the check's pruned scan and the exact statistic at every start agree ===\n");
    struct P { const char* name; uint32_t fft, rate, cp; };
    const P ps[] = { {"FFT 256 at 48 kHz, CP 32", 256, 48000, 32}, {"FFT 1024 at 48 kHz, CP 128", 1024, 48000, 128},
                     {"FFT 2048 at 48 kHz, CP 256", 2048, 48000, 256} };
    for (const P& p : ps) {
        size_t n = 0, bad_stat = 0, bad_pos = 0;
        double worst = 0.0;
        for (int tone = 0; tone < 2; ++tone) {
            for (double esn0 : {kLoss1.lowrate_bpsk_14, 0.0, 30.0}) {
                const OFDMParams o = smallFftParams(p.fft, p.rate, p.cp);
                const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
                CarrierLinkConfig cfg = makeCfg(o, q, q, 1.0);
                cfg.preamble_every_frames = 1;
                CarrierTx tx(cfg);
                Packets pk(0x9F000000u + static_cast<uint32_t>(p.fft));
                ComplexBuf x;
                for (int f = 0; f < 2; ++f) { pk.topUp(tx, 2 * tx.framePayloadBytes() + 64); tx.emitFrame(x); }
                addNoise(x, sigma2For(cfg, esn0), 0x9F100000u + static_cast<uint32_t>(p.fft) + static_cast<uint32_t>(esn0 * 100.0 + 500.0));
                if (tone) {
                    double pw = 0.0;
                    for (const ComplexSample& s : x) pw += std::norm(s);
                    const double amp = 3.0 * std::sqrt(pw / static_cast<double>(x.size()));
                    for (size_t i = 0; i < x.size(); ++i) {
                        const double a = std::fmod(2.0 * kPi * 0.43 * static_cast<double>(i), 2.0 * kPi);
                        x[i] += ComplexSample(static_cast<float>(amp * std::cos(a)), static_cast<float>(amp * std::sin(a)));
                    }
                }
                const size_t sym = cfg.ofdm.symbolLength(), cp = cfg.ofdm.cpLength();
                const size_t K = cfg.frame.preamble_long_syms;
                const PreambleSearch det(cfg.ofdm, K, 0.0);
                const size_t pre_len = carrierPreambleSamples(cfg);
                const long d0 = static_cast<long>(kCarrierShortReps * (cfg.ofdm.fft_size / 4) + cp + cp / 2);
                const long tol = static_cast<long>(carrierPreambleCheckSearch(cfg.ofdm));
                const size_t starts[] = { 0, pre_len + 2 * sym + sym / 3 + 1, pre_len + 2 * sym + 2 * (sym / 3 + 1) };
                for (size_t start : starts) {
                    if (start + pre_len + sym > x.size()) continue;
                    const ComplexSample* seg = x.data() + start;
                    const size_t len = pre_len + sym;
                    const PreambleHit fast = det.check(seg, len, d0, tol);
                    double best = -1.0; long best_pos = -1;
                    for (long d = d0 - tol; d <= d0 + tol; ++d) {
                        const PreambleHit one = det.check(seg, len, d, 0);
                        if (one.body_start == d && one.stat_a > best) { best = one.stat_a; best_pos = d; }
                    }
                    ++n;
                    if ((fast.body_start < 0) != (best_pos < 0)) { ++bad_stat; continue; }
                    if (best_pos < 0) continue;
                    const double rel = std::fabs(best - fast.stat_a) / std::max(best, 1e-12);
                    worst = std::max(worst, rel);
                    if (rel > 1e-3) ++bad_stat;
                    if (best_pos != fast.body_start) ++bad_pos;
                }
            }
        }
        char msg[260];
        std::snprintf(msg, sizeof msg, "%s: %zu checks, %zu statistics differ by more than 0.1 %% (worst %.2e), %zu positions differ", p.name, n, bad_stat, worst, bad_pos);
        std::printf("  %s\n", msg);
        check(n > 0 && bad_stat == 0 && bad_pos == 0, msg);
    }
}

// The time one periodic-preamble check takes against the preamble's own
// duration, at large FFT sizes: the check evaluates the statistic at every
// position of a window two cyclic prefixes and half an FFT either side.
void measurePreambleCheckTime() {
    struct P { const char* name; uint32_t fft, rate, cp; };
    const P ps[] = { {"FFT 256 at 48 kHz, CP 32", 256, 48000, 32}, {"FFT 2048 at 48 kHz, CP 256", 2048, 48000, 256},
                     {"FFT 8192 at 192 kHz, CP 1024", 8192, 192000, 1024} };
    for (const P& p : ps) {
        const OFDMParams o = smallFftParams(p.fft, p.rate, p.cp);
        const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
        CarrierLinkConfig cfg = makeCfg(o, q, q, 1.0);
        cfg.preamble_every_frames = 1;
        CarrierTx tx(cfg);
        Packets pk(0x9E000000u);
        ComplexBuf x;
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
        const size_t sym = cfg.ofdm.symbolLength(), cp = cfg.ofdm.cpLength();
        const size_t K = cfg.frame.preamble_long_syms;
        const size_t pre_len = carrierPreambleSamples(cfg);
        const size_t d0 = kCarrierShortReps * (cfg.ofdm.fft_size / 4) + cp + cp / 2;
        const size_t tol = carrierPreambleCheckSearch(cfg.ofdm);
        const PreambleSearch det(cfg.ofdm, K, 0.0);
        const auto t0 = std::chrono::steady_clock::now();
        const PreambleHit bs = det.check(x.data(), pre_len + sym, static_cast<long>(d0), static_cast<long>(tol));
        const bool ok = bs.body_start >= 0;
        const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        const double pre_s = static_cast<double>(pre_len) / p.rate;
        std::printf("%s, K=%zu: check %s, stat %.2f at offset %d of %zu, %.3f s for a preamble of %.3f s (%.1f %% of real time)\n",
                    p.name, K, ok ? "ran" : "did not run", bs.stat_a, static_cast<int>(bs.body_start), 2 * tol + 1, sec, pre_s, 100.0 * sec / pre_s);
        std::fflush(stdout);
    }
}

void measurePreambleCheck(size_t frames) {
    struct P { const char* name; uint32_t fft, rate, cp; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", 64, 12000, 8}, {"FFT 64 at 12 kHz, CP 16", 64, 12000, 16},
                     {"FFT 128 at 24 kHz, CP 16", 128, 24000, 16}, {"FFT 256 at 48 kHz, CP 32", 256, 48000, 32},
                     {"FFT 1024 at 48 kHz, CP 128", 1024, 48000, 128} };
    for (double esn0 : {kLoss1.bpsk_half_x4, kLoss1.lowrate_bpsk_14, kLoss1.qpsk_half}) {
        for (const P& p : ps) {
            const OFDMParams o = smallFftParams(p.fft, p.rate, p.cp);
            const PcheckResult r = preambleCheckMetrics(o, esn0, frames, 1);
            const double thr = checkThresholdOf(o);
            size_t miss = 0, alarm = 0;
            for (float m : r.pre) if (m < thr) ++miss;
            for (float m : r.pay) if (m >= thr) ++alarm;
            std::printf("%-27s K=%zu Es/N0 %6.2f dB (%zu preambles, %zu payload): thr %.2f: miss %zu alarm %zu\n",
                        p.name, r.k, esn0, r.pre.size(), r.pay.size(), thr, miss, alarm);
            std::fflush(stdout);
        }
    }
}

// A-06: the receiver's own correction follows drift without limit unless it is
// bounded. Past the limit (the acquisition range plus a spacing, or 16 spacings without one)
// the lock is dropped as DriftLimit and counted; the ramps of 14d, which reach
// 372.5 Hz of correction at range 0 (11.9 spacings) and 222.9 Hz with the range
// (312.5 Hz), stay under it. 6 Hz/s is about the fastest the retune can follow
// (0.15 subcarrier, 4.7 Hz, per 0.68 s preamble interval is 6.9 Hz/s).
void testDriftLimit() {
    std::printf("=== 14n: drift past the limit drops the lock ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    struct Case { const char* name; double range_hz; double limit_hz; };
    const Case cases[] = {
        {"range 0", 0.0, kCarrierDriftLimitSubcarriers * kSsbSpacingHz},
        {"range 312.5 Hz", kSsbRangeHz, kSsbRangeHz + kSsbSpacingHz},
    };
    uint32_t seed = 1700;
    for (const Case& c : cases) {
        const CarrierLinkConfig cfg = ssbConfig(c.range_hz);
        {
            CarrierRx rx(cfg);
            check(std::fabs(rx.driftLimitHz() - c.limit_hz) < 1e-9, std::string(c.name) + ": driftLimitHz() is " + std::to_string(c.limit_hz) + " Hz");
        }
        const WideTrial t = wideTrial(cfg, 5.0, 0.3, esn0, seed++, 200, 5.0);
        // The time the lock ended: the frames cut while locked, each frame_s.
        char msg[300];
        std::snprintf(msg, sizeof msg,
                      "%s, 5 Hz/s over 200 frames (limit %.1f Hz): %zu acquisitions, %zu lost, %zu at the drift limit, last loss %d, %zu frames locked (%.0f s), %zu corrupt",
                      c.name, c.limit_hz, t.acq, t.lost, t.drift_limit, t.loss, t.frames, static_cast<double>(t.frames) * t.frame_s, t.corrupt);
        std::printf("  %s\n", msg);
        std::printf("    preambles refused for a carrier past the limit: %zu; frames cut after the first failed one: %zu\n",
                    t.offset_refused, t.cut_after_fail);
        if (c.range_hz == 0.0) {
            // The limit is reached once.
            check(t.drift_limit == 1 && t.corrupt == 0, msg);
            // Past the limit nothing is locked on any more: the receiver
            // measures the carrier on the short block and refuses a preamble
            // whose offset is beyond driftLimitHz() (the long symbols are
            // Zadoff-Chu, so a whole-subcarrier offset reads as a shift in
            // time and the block is found at a wrong place, statistic 29 to 48
            // against 92 to 120 for the carrier, with no failure the fractional
            // estimate can see). Measured, old / new: locks after the first
            // 12 / 0, frames cut after the first failed frame 78 / 0, frames
            // cut in all 199 / 120, preambles refused 0 / 80.
            check(t.acq == 1 && t.lost == 1, std::string(c.name) + ": one lock on the carrier and none after the limit (acquisitions " + std::to_string(t.acq) + ", lost " + std::to_string(t.lost) + ")");
            check(t.cut_after_fail == 0, std::string(c.name) + ": no frame is cut after the first failed one (" + std::to_string(t.cut_after_fail) + ")");
            check(t.offset_refused > 0, std::string(c.name) + ": the preambles past the limit were refused (" + std::to_string(t.offset_refused) + ")");
            // The ramp from 5 Hz at 5 Hz/s reaches the limit after (limit - 5) / 5 s,
            // a frame with its share of the periodic preamble being this many
            // samples on air; the lock must have lasted until near then.
            const double per_frame = static_cast<double>(carrierFrameSamples(cfg)) +
                                     static_cast<double>(carrierPreambleSamples(cfg)) / static_cast<double>(cfg.preamble_every_frames);
            const double reach_frames = (c.limit_hz - 5.0) / 5.0 * 8000.0 / per_frame;
            // Frames decoded before the first failed one, and the frames cut
            // after it counted apart: the lock on the carrier lasts until the
            // correction nears the limit (measured 120 decoded before the first
            // failed frame, reach 118), and nothing is cut after that because
            // the preambles past the limit are refused (above). The window
            // is unchanged.
            const double good_frames = t.first_fail_s > 0.0 ? t.first_fail_s / t.frame_s - 1.0 : static_cast<double>(t.frames);
            std::printf("    frames decoded before the first failed one: %.0f (reach %.0f); after it %zu more were cut, %zu of them decoded in full; window moved back %zu times\n",
                        good_frames, reach_frames, t.cut_after_fail, t.good_after_fail, t.realigned);
            check(good_frames > 0.8 * reach_frames && good_frames < 1.2 * reach_frames,
                  std::string(c.name) + ": the lock lasted until the correction neared the limit");
            // Every frame that decodes in full, before the first failed one or
            // after it, is inside the same bounds: past the limit nothing decodes.
            const double good_all = good_frames + static_cast<double>(t.good_after_fail);
            check(good_all > 0.8 * reach_frames && good_all < 1.2 * reach_frames,
                  std::string(c.name) + ": the frames that decoded in full are those of the lock before the limit");
        } else {
            // With a range the receiver may lock again at the edge of it and be
            // dropped again at the next step: each drop is counted.
            check(t.drift_limit >= 1 && t.corrupt == 0, msg);
            // Measured, old / new: acquisitions 39 / 1, locks lost 38 / 1 (22 at
            // the limit / 1), frames cut after the first failed frame 61 / 0,
            // frames cut in all 199 / 83, preambles refused 0 / 117.
            check(t.acq == 1 && t.lost == 1 && t.cut_after_fail == 0,
                  std::string(c.name) + ": one lock, dropped once at the limit, no frame cut after the first failed one (acquisitions " +
                  std::to_string(t.acq) + ", lost " + std::to_string(t.lost) + ", cut after " + std::to_string(t.cut_after_fail) + ")");
            check(t.offset_refused > 0, std::string(c.name) + ": the preambles past the limit were refused (" + std::to_string(t.offset_refused) + ")");
        }
    }
}

// A front end that reports a retune after every block, under a ramp the receiver
// has to follow by itself (range 0, no handover by an engine). Before the
// receiver composed a drift retune with later front-end retunes, every drift
// retune at a periodic preamble that had a front-end retune buffered after it
// was dropped and still counted: measured on this plan, 5 Hz/s, 25 frames, 30 dB:
// 5/25 codewords ok, 11 acquisitions, 10 locks lost, the coarse offset stuck at
// 0.00 Hz while drift_retunes climbed to 12.
void testDriftWithFrontEnd() {
    std::printf("=== 14i: a ramp with a front end that reports retunes ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    for (double range : {0.0, kSsbRangeHz}) {
        const CarrierLinkConfig cfg = ssbConfig(range);
        const WideTrial plain = wideTrial(cfg, 5.0, 0.3, esn0, 1500, 25, 5.0, false);
        const WideTrial fe    = wideTrial(cfg, 5.0, 0.3, esn0, 1500, 25, 5.0, true);
        char msg[300];
        std::snprintf(msg, sizeof msg,
                      "range %.0f Hz, 5 Hz/s, front end reports a retune after every block: %zu/%zu codewords ok, %zu acquisitions, %zu lost, %zu drift retunes (%zu without the reports), coarse offset %.1f Hz",
                      range, fe.cw_ok, fe.cw, fe.acq, fe.lost, fe.drift_retunes, plain.drift_retunes, fe.wide_hz);
        std::printf("  %s\n", msg);
        check(fe.ok_stream && fe.acq == 1 && fe.lost == 0 && fe.cw > 0 && fe.cw_ok == fe.cw, msg);
        // The retunes counted are the ones that took effect: the correction
        // follows the ramp (5 Hz/s over 17 s is 85 Hz) as it does without the reports.
        check(std::fabs(fe.wide_hz - plain.wide_hz) < 3.0 && fe.drift_retunes > 0,
              "the correction follows the ramp as it does without the reports (" + std::to_string(fe.wide_hz) +
              " against " + std::to_string(plain.wide_hz) + " Hz)");
    }
}

// A front end ahead of the receiver takes over the receiver's own offset
// correction: the test retunes the input itself, from a stated sample, by the
// receiver's coarse offset, and tells the receiver. `mode` is when the call is
// made relative to the first changed sample: 0 before it is pushed, 1 exactly
// at it, 2 after 600 more samples have been pushed.
void testFrontEndRetuned() {
    std::printf("=== 14h: the front end takes over the offset (frontEndRetuned) ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    const CarrierLinkConfig cfg = ssbConfig(kSsbRangeHz);
    const double off = 3.5 * kSsbSpacingHz;
    const double fs = 8000.0;
    for (int mode = 0; mode < 3; ++mode) {
        CarrierTx tx(cfg);
        Packets pk(0x71DE0A00u + static_cast<uint32_t>(mode));
        const Sig s = transmit(tx, pk, 40);
        ComplexBuf x = fracDelay(s.x, 0.35);
        rotateCarrier(x, off, fs);
        addNoise(x, sigma2For(cfg, esn0), 0x5EED0A00u + static_cast<uint32_t>(mode));
        CarrierRx rx(cfg);
        const size_t chunk = 800;
        const size_t lock_chunks = 160;           // 16 s: locked long before
        size_t pos = 0;
        for (size_t c = 0; c < lock_chunks; ++c, pos += chunk) rx.process(x.data() + pos, chunk);
        const bool locked = rx.state() == CarrierRxState::Locked;
        const double coarse_before = rx.coarseOffsetHz();
        const double total_before = rx.cfoHz();
        // The first changed sample: 1200 samples ahead of what has been pushed, or the pushed position, or 600 samples back.
        const uint64_t at = pos + (mode == 0 ? 1200 : 0);
        const double delta = coarse_before;
        // The test's own front end: the stream from `at` on is shifted by -delta, phase continuous at `at`.
        for (size_t n = static_cast<size_t>(at); n < x.size(); ++n) {
            const double a = std::fmod(-2.0 * kPi * delta * static_cast<double>(n - at) / fs, 2.0 * kPi);
            x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
        if (mode != 2) rx.frontEndRetuned(delta, at);
        const size_t more = (mode == 2) ? 600 : 0;
        if (more) {
            rx.process(x.data() + pos, more);
            pos += more;
            rx.frontEndRetuned(delta, at);       // 600 samples in the past
        }
        for (; pos < x.size(); pos += chunk) rx.process(x.data() + pos, std::min(chunk, x.size() - pos));
        const RxOut o = finish(rx, pk.sent);
        char msg[300];
        std::snprintf(msg, sizeof msg,
                      "call %s: locked %d, coarse %.2f Hz before, %.2f after; cfoHz %.2f before, %.2f after (signal at %.2f); %zu/%zu codewords ok, %zu acquisitions, %zu lost, %zu corrupt",
                      mode == 0 ? "before the first changed sample" : mode == 1 ? "at the first changed sample" : "600 samples after it",
                      (int)locked, coarse_before, rx.coarseOffsetHz(), total_before, static_cast<double>(o.cfo_hz), off,
                      (size_t)o.st.codewords_ok, (size_t)o.st.codewords, (size_t)o.st.acquisitions, (size_t)o.st.locks_lost, o.d.corrupt);
        std::printf("  %s\n", msg);
        check(locked && std::fabs(coarse_before - off) < 3.0, "front end retune, mode " + std::to_string(mode) + ": locked with the coarse offset at the signal's");
        check(o.st.codewords_ok == o.st.codewords && o.st.acquisitions == 1 && o.st.locks_lost == 0 && o.d.corrupt == 0, msg);
        check(std::fabs(rx.coarseOffsetHz()) < 3.0, "front end retune, mode " + std::to_string(mode) + ": coarse offset reads 0 after the handover");
        check(std::fabs(static_cast<double>(o.cfo_hz) - off) < 3.0, "front end retune, mode " + std::to_string(mode) + ": cfoHz still reports the signal's total offset");
    }
    // Refusals.
    {
        CarrierRx rx(ssbConfig(kSsbRangeHz));
        bool threw = false;
        try { rx.frontEndRetuned(std::nan(""), 0); } catch (const std::invalid_argument&) { threw = true; }
        check(threw, "frontEndRetuned refuses a NaN shift");
        CarrierLinkConfig c = ssbConfig(0.0);
        c.afc = true;
        CarrierRx ra(c);
        threw = false;
        try { ra.frontEndRetuned(10.0, 0); } catch (const std::invalid_argument&) { threw = true; }
        check(threw, "frontEndRetuned refuses afc");
        // Input long gone: noise through a searching receiver until its buffer has been trimmed.
        std::mt19937 rng(0x77AA);
        std::normal_distribution<float> nd(0.f, 0.1f);
        ComplexBuf chunk(800);
        for (size_t done = 0; done < 8000u * 30; done += chunk.size()) {
            for (auto& v : chunk) v = ComplexSample(nd(rng), nd(rng));
            rx.process(chunk.data(), chunk.size());
        }
        threw = false;
        try { rx.frontEndRetuned(10.0, 0); } catch (const std::invalid_argument&) { threw = true; }
        check(threw, "frontEndRetuned refuses a first sample older than the input the receiver still holds");
    }
}

// A front-end report older than the input the receiver still holds is
// refused; one inside the documented window (every unconsumed sample and the
// at least 64 samples or twice the cyclic prefix before them) is accepted.
void testRetuneWindow() {
    std::printf("=== 14k: how far back frontEndRetuned reaches ===\n");
    const CarrierLinkConfig cfg = ssbConfig(0.0);
    CarrierTx tx(cfg);
    Packets pk(0x71DE0C00u);
    const Sig s = transmit(tx, pk, 40);
    ComplexBuf x = fracDelay(s.x, 0.3);
    rotateCarrier(x, 5.0, 8000.0);
    addNoise(x, sigma2For(cfg, kLoss1.qpsk_half + 10.0), 0x5EED0C00u);
    CarrierRx rx(cfg);
    const size_t feed = x.size() * 25 / 40;
    for (size_t i = 0; i < feed; i += 800) rx.process(x.data() + i, std::min<size_t>(800, feed - i));
    check(rx.state() == CarrierRxState::Locked && rx.stats().frames >= 15, "locked after 25 of 40 frames");
    const size_t keep = std::max<size_t>(64, 2 * cfg.ofdm.cpLength());
    // The boundary at many feed points, with a zero shift (an accepted report
    // changes nothing): the read position moves from call to call and the
    // buffer is compacted from time to time, and the receiver holds `keep`
    // samples before its read position whatever the last compaction or timing
    // correction did. samples_in - buffered() is the read position.
    {
        static const size_t chunk[] = {1, 5, 63, 64, 65, 129, 1000, 7777, 9000, 33, 2048, 17};
        size_t bad = 0, points = 0, at = feed;
        for (int round = 0; round < 6 && at < x.size(); ++round) {
            for (const size_t c0 : chunk) {
                const size_t c = std::min(c0, x.size() - at);
                if (c == 0) break;
                rx.process(x.data() + at, c);
                at += c;
                const uint64_t pos = rx.stats().samples_in - rx.buffered();
                bool refused = false, accepted = true;
                try { rx.frontEndRetuned(0.0, pos - keep - 1); } catch (const std::invalid_argument&) { refused = true; }
                try { rx.frontEndRetuned(0.0, pos - keep); } catch (const std::invalid_argument&) { accepted = false; }
                ++points;
                if (!refused || !accepted) ++bad;
            }
        }
        check(points >= 50 && bad == 0, "the oldest sample is accepted and one older refused at every feed point");
    }
    // No afc, no pending drop: the receiver holds samples_in - buffered() - keep and up.
    const uint64_t oldest = rx.stats().samples_in - rx.buffered() - keep;
    const float cfo0 = rx.cfoHz();
    bool threw = false;
    try { rx.frontEndRetuned(1e-3, oldest - 1); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "one sample older than the window: refused");
    check(rx.cfoHz() == cfo0, "the refused call changed nothing");
    threw = false;
    try { rx.frontEndRetuned(1e-3, oldest); } catch (const std::invalid_argument&) { threw = true; }
    check(!threw, "the oldest sample of the window: accepted");
    threw = false;
    try { rx.frontEndRetuned(-1e-3, rx.stats().samples_in - rx.buffered()); } catch (const std::invalid_argument&) { threw = true; }
    check(!threw, "the first unconsumed sample: accepted");
    threw = false;
    try { rx.frontEndRetuned(0.0, rx.stats().samples_in); } catch (const std::invalid_argument&) { threw = true; }
    check(!threw, "the newest sample: accepted");
    const RxOut o = finish(rx, pk.sent);
    check(o.st.codewords_ok == o.st.codewords && o.st.acquisitions == 1 && o.st.locks_lost == 0 && o.d.corrupt == 0,
          "the stream still decodes in full after the accepted reports");
}

// A-08: a front-end retune while locked at range 0 (no ramp yet) rotates the
// input only from the reported sample on. Dropping the lock undoes the ramp:
// the history before that sample, never rotated, must be left alone, and the
// receiver must lock again on the rest of the stream. The history itself
// cannot be read from outside, and the receiver's search starts at the read
// position, so with the first ramp piece started at the retune sample instead
// of the buffer's first sample this test passes as well: it guards the path
// (retune, drop, search, lock), not the phase of those few history samples.
void testUndoLeavesHistory() {
    std::printf("=== 14l: dropping the lock after a front-end retune ===\n");
    const CarrierLinkConfig cfg = ssbConfig(0.0);
    CarrierTx tx(cfg);
    Packets pk(0x71DE0D00u);
    const Sig s = transmit(tx, pk, 40);
    ComplexBuf x = fracDelay(s.x, 0.3);
    const double fs = 8000.0;
    rotateCarrier(x, 5.0, fs);
    addNoise(x, sigma2For(cfg, kLoss1.qpsk_half + 10.0), 0x5EED0D00u);
    CarrierRx rx(cfg);
    const size_t feed = x.size() * 20 / 40;
    for (size_t i = 0; i < feed; i += 800) rx.process(x.data() + i, std::min<size_t>(800, feed - i));
    check(rx.state() == CarrierRxState::Locked, "locked");
    // The front end takes the 5 Hz off from the next sample on.
    const uint64_t at = rx.stats().samples_in;
    for (size_t n = static_cast<size_t>(at); n < x.size(); ++n) {
        const double a = std::fmod(-2.0 * kPi * 5.0 * static_cast<double>(n - at) / fs, 2.0 * kPi);
        x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
    }
    const double coarse_before = rx.coarseOffsetHz();   // a drift retune may already hold part of the 5 Hz
    rx.frontEndRetuned(5.0, at);
    check(std::fabs(rx.coarseOffsetHz() - (coarse_before - 5.0)) < 1e-9, "the receiver's correction dropped by the reported shift");
    rx.dropLock();
    check(rx.state() == CarrierRxState::Searching && rx.coarseOffsetHz() == 0.0 && rx.lastLockLoss() == CarrierLockLoss::Requested,
          "dropLock undoes the ramp: searching, correction 0");
    for (size_t i = feed; i < x.size(); i += 800) rx.process(x.data() + i, std::min<size_t>(800, x.size() - i));
    const RxOut o = finish(rx, pk.sent);
    size_t tail_ok = 0, tail_n = 0;
    for (size_t i = o.frames.size() > 12 ? o.frames.size() - 12 : 0; i < o.frames.size(); ++i) {
        ++tail_n;
        if (o.frames[i].link.codewords > 0 && o.frames[i].link.codewords_ok == o.frames[i].link.codewords) ++tail_ok;
    }
    char msg[200];
    std::snprintf(msg, sizeof msg, "locked again on the rest: %zu acquisitions, %zu lost, last %zu frames %zu ok, %zu corrupt",
                  (size_t)o.st.acquisitions, (size_t)o.st.locks_lost, tail_n, tail_ok, o.d.corrupt);
    std::printf("  %s\n", msg);
    check(o.st.acquisitions == 2 && o.st.locks_lost == 1 && o.state == CarrierRxState::Locked && tail_n > 0 &&
          tail_ok == tail_n && o.d.corrupt == 0, msg);
}

// A-05: two preambles in one acquisition window and a carrier offset inside the
// acquisition range. The earliest-preamble rule moved the narrow path to the
// first preamble; the wide path kept the later plateau and locked on the later
// preamble, so the frames between were never decoded. FFT 16384 at 96 kHz (a
// window of three preambles holds two, 77,824 samples each, 170k apart), range
// 10 subcarriers (58.6 Hz), the carrier 1.5 subcarriers off in each direction,
// three noise seeds, six frames, 30 dB.
void testWideEarliestPreambleAt(double esn0_db, size_t seeds_used) {
    std::printf("=== 14m: the wide path takes the earliest of two preambles, Es/N0 %.2f dB ===\n", esn0_db);
    OFDMParams o; o.fft_size = 16384; o.sample_rate = 96000;
    const uint8_t floor_mode = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig cfg = makeCarrierLinkConfig(o, floor_mode, 0.100, 1.0);
    const double spacing = 96000.0 / 16384.0;
    cfg.cfo_acquisition_range_hz = 10.0 * spacing;
    const std::string why = validateCarrierLinkConfig(cfg);
    if (!why.empty()) { std::printf("14m config refused: %s\n", why.c_str()); check(false, "14m config validates"); return; }
    size_t runs = 0, full = 0;
    // Frames the receiver cuts from this stream when it locks on the first
    // preamble (no noise): a lock on the later preamble cuts fewer.
    size_t ref_cut = 0;
    {
        CarrierTx tx(cfg);
        Packets pk(0xB16D0000u + 0xB16Cu);
        Sig s = transmit(tx, pk, 6);
        rotateCarrier(s.x, 1.5 * spacing, 96000.0);
        s.x.insert(s.x.end(), 3 * carrierPreambleSamples(cfg), ComplexSample(0.f, 0.f));
        CarrierRx rx(cfg);
        feedChunks(rx, s.x, 4800);
        ref_cut = rx.takeFrames().size();
    }
    const uint32_t seed_list[] = {0xB16Cu, 11u, 3u, 5u, 7u, 13u, 17u, 19u};
    for (size_t si = 0; si < seeds_used; ++si) {
        const uint32_t seed = seed_list[si];
        for (const double sign : {1.0, -1.0}) {
            CarrierTx tx(cfg);
            Packets pk(0xB16D0000u + seed);
            Sig s = transmit(tx, pk, 6);
            rotateCarrier(s.x, sign * 1.5 * spacing, 96000.0);
            addNoise(s.x, sigma2For(cfg, esn0_db), seed);
            s.x.insert(s.x.end(), 3 * carrierPreambleSamples(cfg), ComplexSample(0.f, 0.f));
            CarrierRx rx(cfg);
            feedChunks(rx, s.x, 4800);
            const RxOut r = finish(rx, pk.sent);
            size_t ok_frames = 0;
            for (const auto& f : r.frames) if (f.link.codewords_ok > 0) ++ok_frames;
            ++runs;
            // At a level where a frame may fail on its own account, what says the lock
            // was on the first preamble is the number of frames cut.
            const bool good = (esn0_db >= 20.0 ? ok_frames == 6 : ok_frames >= 5) && r.frames.size() == ref_cut &&
                              r.st.acquisitions == 1 && r.d.corrupt == 0 && r.d.in_order;
            if (good) ++full;
            std::printf("  seed %u, offset %+.1f Hz: %zu of 6 frames decoded (%zu cut), %llu acquisitions, %zu corrupt%s\n", seed,
                        sign * 1.5 * spacing, ok_frames, r.frames.size(), (unsigned long long)r.st.acquisitions, r.d.corrupt, good ? "" : "   <--");
        }
    }
    check(full == runs, "every frame decodes from the first preamble in all " + std::to_string(runs) + " runs (" +
                        std::to_string(full) + " did)");
}

// The second run is at the QPSK 1/2 1 % point plus 1 dB, where the short block's
// plateau reads about 0.3 to 0.4 (below the 0.5 that takes the narrow path):
// 8 runs, every one locks on the first preamble.
void testWideEarliestPreamble() { testWideEarliestPreambleAt(30.0, 3); testWideEarliestPreambleAt(kLoss1.qpsk_half + 1.0, 4); }

// The handover as the engine makes it, through a real RxChannelizer: the
// receiver locks on a carrier far off center seen through the wide filter, the
// converter's oscillator then takes the offset over (retune), the receiver is
// told when the oscillator stepped (frontEndRetuned), and the filter narrows
// once the oscillator step has left the converter (setWide(false)).
// The signal is a 77-carrier plan at 31.25 Hz spacing carried at 48 kHz (sample
// hold on route 0, a windowed-sinc interpolator on the real routes, then the
// offset). Routes: 0 complex baseband with white noise added at
// the device rate, 1 a real stream at a 13.2 kHz IF shifted exactly (no noise),
// 2 the same through the loopback channel (analytic shift, wideband noise).
//
// Measured with the step reported on the converter's whole output sample (at
// minus half the filter span, as the engine did): the one symbol that holds
// the step has its EVM at -10 to -28 dB against -31 to -45 dB for the others,
// and the frame it is in fails at 1024-QAM 8/9 (not at 64-QAM 2/3), whatever
// the noise (also with none). The step is at an instant between two samples:
// the carrier's phase after it depends on that instant, and one whole sample is
// 105 degrees at 4668.8 Hz and a 16 kHz rate. Reporting the instant as
// k / (device samples per OFDM sample) + the converter's delay, with its
// fraction, gave -31.0 dB for that symbol and a sharp optimum: a quarter of a
// sample either side costs 5 to 9 dB, a whole sample 20.
struct HandoverRun {
    size_t frames = 0, bad_frames = 0, cw = 0, cw_ok = 0, acq = 0, lost = 0;
    size_t later_bad = 0;   ///< failed frames after the first one reported
    bool   handed = false;
    double coarse_after = 1e9;
};

HandoverRun handoverRun(size_t fft, uint32_t rate, double range_hz, double off_hz, double esn0_db, uint32_t seed,
                        size_t nframes, Modulation mod, FECRate fec, int route, size_t chunk, bool exact_instant) {
    constexpr double kIfHz = 13200.0;
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const uint8_t m = static_cast<uint8_t>(findMode(mod, fec, 1));
    OFDMParams op = ssbOfdm();
    op.fft_size = static_cast<decltype(op.fft_size)>(fft);
    op.sample_rate = rate;
    CarrierLinkConfig cfg = makeCfg(op, q, m);
    cfg.cfo_acquisition_range_hz = range_hz;
    {
        const std::string why = validateCarrierLinkConfig(cfg);
        if (!why.empty()) { std::printf("handover config refused: %s\n", why.c_str()); std::exit(2); }
    }
    ChannelFilterRequest rq;
    rq.device_rate_hz = 48000;
    rq.ofdm_rate_hz = rate;
    rq.center_hz = route ? kIfHz : 0.0;
    rq.complex_input = route == 0;
    rq.pass_edge_hz = channelPassEdgeHz(cfg.ofdm);
    rq.acquisition_range_hz = range_hz;
    rq.cp_samples = cfg.ofdm.cpLength();
    RxChannelizerConfig rc;
    rc.filters = planChannelFilters(rq);
    if (!rc.filters.ok) { std::printf("handover plan refused: %s\n", rc.filters.refusal.c_str()); std::exit(2); }
    rc.center_hz = route ? kIfHz : 0.0;
    rc.complex_input = route == 0;
    rc.symbol_samples = cfg.ofdm.symbolLength();
    rc.start_wide = true;
    RxChannelizer chan(rc);

    CarrierTx tx(cfg);
    Packets pk(0x71DE0B00u + seed);
    const Sig s = transmit(tx, pk, nframes);
    const ComplexBuf x = fracDelay(s.x, 0.35);
    const size_t up = 48000u / rate;
    ComplexBuf dev(x.size() * up);
    std::vector<float> real_dev;
    if (route == 0) {
        for (size_t n = 0; n < dev.size(); ++n) {
            const double a = std::fmod(2.0 * kPi * off_hz * static_cast<double>(n) / 48000.0, 2.0 * kPi);
            dev[n] = x[n / up] * ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
    } else {
        const double shift = route == 1 ? off_hz : 0.0;
        real_dev.resize(dev.size());
        // A sample hold leaves images of the signal 16 kHz (or 8 kHz) either
        // side, 7.7 dB down; mixed to the IF at 8.5 kHz one of them lands inside
        // the receiver's wide filter. A windowed-sinc interpolator removes them.
        {
            constexpr int kHalf = 24;   // input samples each side of the centre tap
            const int taps = 2 * kHalf * static_cast<int>(up) + 1;
            std::vector<double> h(static_cast<size_t>(taps));
            for (int j = 0; j < taps; ++j) {
                const double t = static_cast<double>(j - kHalf * static_cast<int>(up)) / static_cast<double>(up);
                const double sinc = t == 0.0 ? 1.0 : std::sin(kPi * t) / (kPi * t);
                const double w = 0.5 + 0.5 * std::cos(kPi * t / static_cast<double>(kHalf));
                h[static_cast<size_t>(j)] = sinc * w;
            }
            for (size_t n = 0; n < dev.size(); ++n) {
                ComplexSample acc(0.0f, 0.0f);
                // n = k * up + p; tap index = kHalf * up + p - m * up for input k + m
                const size_t k = n / up, p = n % up;
                for (int mm = -kHalf; mm <= kHalf; ++mm) {
                    const long kk = static_cast<long>(k) + mm;
                    if (kk < 0 || kk >= static_cast<long>(x.size())) continue;
                    const long j = static_cast<long>(kHalf) * static_cast<long>(up) + static_cast<long>(p) - static_cast<long>(mm) * static_cast<long>(up);
                    if (j < 0 || j >= taps) continue;
                    acc += x[static_cast<size_t>(kk)] * static_cast<float>(h[static_cast<size_t>(j)]);
                }
                dev[n] = acc;
            }
        }
        const double amp = 0.5 / std::sqrt(std::max(meanPower(x), 1e-12));
        for (size_t n = 0; n < dev.size(); ++n) {
            const double a = std::fmod(2.0 * kPi * (kIfHz + shift) * static_cast<double>(n) / 48000.0, 2.0 * kPi);
            const ComplexSample u = dev[n];
            real_dev[n] = static_cast<float>(amp * (u.real() * std::cos(a) - u.imag() * std::sin(a)));
        }
        if (route == 2) {
            LoopbackChannelConfig lc;
            lc.sample_rate_hz = 48000.0;
            lc.freq_shift_hz = off_hz;
            lc.snr_db = esn0_db;
            LoopbackChannel ch(lc);
            std::vector<float> shifted;
            ch.process(real_dev.data(), real_dev.size(), shifted);
            real_dev = shifted;
        }
    }
    CarrierRx rx(cfg);
    std::mt19937 rng(0x5EED0B00u + seed);
    // Noise at the device rate: the same density in the signal's band as sigma2For gives at the OFDM rate.
    std::normal_distribution<double> nd(0.0, std::sqrt(sigma2For(cfg, esn0_db) * static_cast<double>(up) / 2.0));
    HandoverRun r;
    bool narrow_due = false;
    uint64_t settled_at = 0;
    ComplexBuf out, noisy;
    const size_t total_dev = route == 0 ? dev.size() : real_dev.size();
    for (size_t i = 0; i < total_dev; i += chunk) {
        const size_t cnt = std::min(chunk, total_dev - i);
        if (route == 0) {
            noisy.assign(dev.begin() + static_cast<ptrdiff_t>(i), dev.begin() + static_cast<ptrdiff_t>(i + cnt));
            for (auto& v : noisy) v += ComplexSample(static_cast<float>(nd(rng)), static_cast<float>(nd(rng)));
            chan.process(noisy.data(), noisy.size(), out);
        } else {
            chan.process(real_dev.data() + i, cnt, out);
        }
        rx.process(out.data(), out.size());
        if (rx.state() == CarrierRxState::Locked) chan.lockAgc(true);
        if (!r.handed && rx.state() == CarrierRxState::Locked && rx.stats().samples_in == chan.outputSamples()) {
            const double delta = rx.coarseOffsetHz();
            const uint64_t in = rx.stats().samples_in;
            const uint64_t k_sw = chan.inputSamples();   // the oscillator moves from this device sample on
            const uint64_t at = chan.retune((route ? kIfHz : 0.0) + delta);
            if (exact_instant) {
                const double t0 = static_cast<double>(k_sw) * static_cast<double>(rate) / 48000.0 + chan.totalDelaySamples();
                const double first = std::ceil(t0);
                rx.frontEndRetuned(delta, static_cast<uint64_t>(first), first - t0);
            } else {
                const uint64_t half = static_cast<uint64_t>(std::llround(0.5 * rc.filters.rx_span));
                rx.frontEndRetuned(delta, (at >= in + half) ? at - half : in);
            }
            settled_at = at;
            narrow_due = true;
            r.handed = true;        } else if (narrow_due && chan.outputSamples() >= settled_at) {
            narrow_due = false;
            chan.setWide(false);
        }
    }
    const RxOut o = finish(rx, pk.sent);
    r.frames = o.st.frames; r.cw = o.st.codewords; r.cw_ok = o.st.codewords_ok;
    r.acq = o.st.acquisitions; r.lost = o.st.locks_lost;
    r.coarse_after = rx.coarseOffsetHz();
    size_t fi = 0;
    for (const CarrierRxFrame& f : o.frames) {
        if (f.link.codewords == 0 || f.link.codewords_ok != f.link.codewords) {
            ++r.bad_frames;
            if (fi > 0) ++r.later_bad;
        }
        ++fi;
    }
    return r;
}

// The handover with the step reported at its instant: no failed codeword, one
// acquisition, no lock lost, the oscillator's offset out of the receiver's
// correction. At 64-QAM 2/3 at the 1 % point plus 10 dB on both plans, and at
// 1024-QAM 8/9 at 45 dB (the engine's measurement: that frame was lost), each
// with the receiver's frame boundary at several places against the step (the
// input in chunks of 160 to 1600 OFDM samples), both signs, three routes.
void testHandover() {
    std::printf("=== 14j: the handover through a real converter ===\n");
    struct Plan { const char* name; size_t fft; uint32_t rate; double range; };
    const Plan plans[] = {
        {"FFT 256 at 8 kHz, range 312.5 Hz", 256, 8000, kSsbRangeHz},
        {"FFT 512 at 16 kHz, range 5187.5 Hz", 512, 16000, 5187.5},
    };
    struct Case { const char* name; Modulation mod; FECRate fec; double esn0; };
    const Case cases[] = {
        {"64-QAM 2/3 at the 1 % point + 10 dB", Modulation::QAM64, FECRate::Rate_2_3, kLoss1.qam64_23 + 10.0},
        {"1024-QAM 8/9 at 45 dB", Modulation::QAM1024, FECRate::Rate_8_9, 45.0},
    };
    size_t runs = 0, bad_runs = 0;
    for (const Plan& pl : plans) {
        for (const Case& cs : cases) {
            for (int route : {0, 1, 2}) {
                if (route == 2 && cs.mod != Modulation::QAM1024) continue;   // the analytic shift's noise is wideband
                for (size_t chunk : {480u, 1000u, 2048u, 4800u}) {
                    for (double sign : {1.0, -1.0}) {
                        const double off = sign * 0.9 * pl.range;
                        const HandoverRun r = handoverRun(pl.fft, pl.rate, pl.range, off, cs.esn0, 11 + static_cast<uint32_t>(chunk),
                                                          24, cs.mod, cs.fec, route, chunk, true);
                        ++runs;
                        const bool ok = r.handed && r.acq == 1 && r.lost == 0 && r.bad_frames == 0 &&
                                        std::fabs(r.coarse_after) < 3.0;
                        if (!ok) {
                            ++bad_runs;
                            std::printf("    [FAIL] %s, %s, route %d, chunk %zu, offset %+.1f Hz: handed %d, %zu bad of %zu frames, %zu acq, %zu lost, coarse after %.2f Hz\n",
                                        pl.name, cs.name, route, chunk, off, r.handed ? 1 : 0, r.bad_frames, r.frames, r.acq, r.lost, r.coarse_after);
                        }
                    }
                }
            }
        }
    }
    std::printf("  %zu runs (2 plans, 2 modes, routes, 4 input chunk sizes, both signs), %zu failed\n", runs, bad_runs);
    check(bad_runs == 0, "handover at 0.9 x range with the step reported at its instant: no failed frame in any of " +
                         std::to_string(runs) + " runs");
    // For the record: the same run with the step reported on a whole sample.
    {
        const Plan& pl = plans[1];
        size_t failed = 0, total = 0;
        for (size_t chunk : {1000u, 2048u}) {
            const HandoverRun r = handoverRun(pl.fft, pl.rate, pl.range, 0.9 * pl.range, 45.0, 3, 24, Modulation::QAM1024,
                                              FECRate::Rate_8_9, 0, chunk, false);
            ++total;
            if (r.bad_frames > 0) ++failed;
        }
        std::printf("  for the record, 1024-QAM 8/9 with the step on a whole sample: %zu of %zu runs lose a frame\n", failed, total);
    }
}

// The frame that holds the oscillator's step at 1024-QAM 8/9 at 45 dB. The
// step and the channel filter's switch to its narrow setting land inside the
// first frame, at one symbol index that the input chunk size decides. That
// symbol's pilots are not the channel, and the channel after it differs from
// the one before: the receiver holds its estimate over the symbol and restarts
// the pilot smoothing after it, so the damage stays in the symbol. Measured
// before that: the equalized EVM of the symbols after the step decayed from
// -28 dB to -49 dB over twelve symbols (the Wiener smoothing's memory is 0.8
// per symbol), too high for 1024-QAM 8/9 on the first three of four codewords,
// in 5 of 80 runs with the shipped pilot signs and in 0 to 1 of 80 with other
// sign seeds. The gates hold for any sign seed: no frame after the first fails
// (the damage does not travel), and the first one decodes completely.
void testSteppedFrame() {
    std::printf("=== 14t: the frame that holds the step, 1024-QAM 8/9 at 45 dB ===\n");
    struct Plan { const char* name; size_t fft; uint32_t rate; double range; };
    const Plan plans[] = {
        {"FFT 256 at 8 kHz, range 312.5 Hz", 256, 8000, kSsbRangeHz},
        {"FFT 512 at 16 kHz, range 5187.5 Hz", 512, 16000, 5187.5},
    };
    size_t runs = 0, first_bad = 0, later_bad = 0;
    for (const Plan& pl : plans) {
        for (int route : {0, 1}) {
            for (size_t chunk : {480u, 1000u, 2048u, 4800u}) {
                for (double sign : {1.0, -1.0}) {
                    const HandoverRun r = handoverRun(pl.fft, pl.rate, pl.range, sign * 0.9 * pl.range, 45.0,
                                                      21 + static_cast<uint32_t>(chunk), 12, Modulation::QAM1024,
                                                      FECRate::Rate_8_9, route, chunk, true);
                    ++runs;
                    later_bad += r.later_bad;
                    if (r.bad_frames > r.later_bad) ++first_bad;
                    if (!r.handed || r.later_bad > 0 || r.bad_frames > r.later_bad)
                        std::printf("    [FAIL] %s, route %d, chunk %zu, offset %+.1f Hz: handed %d, %zu bad of %zu frames (%zu after the first)\n",
                                    pl.name, route, chunk, sign * 0.9 * pl.range, r.handed ? 1 : 0, r.bad_frames, r.frames, r.later_bad);
                }
            }
        }
    }
    std::printf("  %zu runs, %zu with the first frame failed, %zu failed frames after it\n", runs, first_bad, later_bad);
    check(later_bad == 0, "no frame after the one holding the step fails, in any of " + std::to_string(runs) + " runs");
    check(first_bad == 0, "the frame holding the step decodes completely, in any of " + std::to_string(runs) + " runs");
}

// Range 0 against range nonzero on a signal with no offset: same frames out.
void testWideZeroOffsetSame() {
    std::printf("=== 14e: zero offset, range 0 against the wide range ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    const CarrierLinkConfig c0 = ssbConfig(0.0), c1 = ssbConfig(kSsbRangeHz);
    size_t same = 0, n = 0;
    for (uint32_t seed = 1; seed <= 6; ++seed) {
        const WideTrial a = wideTrial(c0, 0.0, 0.1 * seed, esn0, 300 + seed, 40);
        const WideTrial b = wideTrial(c1, 0.0, 0.1 * seed, esn0, 300 + seed, 40);
        ++n;
        if (a.ok_stream && b.ok_stream && a.cw == b.cw && a.cw_ok == b.cw_ok && a.acq == b.acq && a.frames == b.frames) ++same;
        else std::printf("    seed %u: range 0 %zu/%zu cw %zu frames, wide %zu/%zu cw %zu frames\n", seed, a.cw_ok, a.cw, a.frames, b.cw_ok, b.cw, b.frames);
    }
    check(same == n, "zero offset: the wide range gives the same frame count and codeword count, all codewords ok (" +
          std::to_string(same) + " of " + std::to_string(n) + ")");
}

void testWideNoise() {
    std::printf("=== 14f: noise only, range 0 against the wide range ===\n");
    for (double range : {0.0, kSsbRangeHz}) {
        CarrierRx rx(ssbConfig(range));
        std::mt19937 rng(0xA015E);
        std::normal_distribution<float> nd(0.f, 0.3f);
        ComplexBuf chunk(800);
        const size_t total = 8000u * 120;
        for (size_t done = 0; done < total; done += chunk.size()) {
            for (auto& s : chunk) s = ComplexSample(nd(rng), nd(rng));
            rx.process(chunk.data(), chunk.size());
        }
        LinkPacket p; size_t packets = 0;
        while (rx.pop(p)) ++packets;
        std::printf("  range %.1f Hz: false acquisitions %llu in 120 s, packets %zu\n", range,
                    (unsigned long long)rx.stats().acquisitions, packets);
        check(packets == 0, "no packet from noise, range " + std::to_string(range));
    }
}


// `--widemeasure`: the numbers quoted with the wide-offset search.
void measureWide(int which) {
    const double esn0_thr = kLoss1.qpsk_half + 3.0;
    if (which == 0) {
        std::printf("ramp: QPSK 1/2 Es/N0 %.2f dB, 60 frames (%.0f s), start offset 2.5 subcarriers, wide range\n", esn0_thr,
                    60 * static_cast<double>(carrierFrameSamples(ssbConfig(0.0))) / 8000.0);
        for (double rate : {0.1, 0.25, 0.5, 1.0, 2.0, 5.0, 6.0, 7.0, 8.0, 12.0, 20.0}) {
            const WideTrial t = wideTrial(ssbConfig(kSsbRangeHz), -150.0, 0.3, esn0_thr, 950, 60, rate);
            std::printf("  ramp %4.2f Hz/s: first failed frame at %5.1f s, acq %zu, lost %zu, cw %zu/%zu, corrupt %zu, delivered %zu, end offset %+.0f Hz\n",
                        rate, t.first_fail_s, t.acq, t.lost, t.cw_ok, t.cw, t.corrupt, t.delivered, -150.0 + rate * 60.0 * t.frame_s);
        }
    }
    if (which == 1) {
        // Lock rate and time, per Es/N0 relative to the 1 % point, 30 trials each,
        // 12 frames each, random delay; "ok" = locked, ids 0.. contiguous, no failed codeword.
        std::printf("lock: QPSK 1/2, SSB plan, 12 frames a trial, 40 trials a cell\n");
        std::printf("  dB over 1%% point | range 0, offset 0 | wide range, offset 0 | wide range, random offset within +/-10 subcarriers\n"
                    "  locked = locked and 4 or more packets back, none corrupt; strict = also every codeword ok; time = mean seconds of input to lock\n");
        std::mt19937 rng(0x10C4);
        for (double rel : {-3.0, -2.0, -1.0, 0.0, 1.0, 3.0}) {
            const double esn0 = kLoss1.qpsk_half + rel;
            int ok[3] = {0, 0, 0}, lk[3] = {0, 0, 0}; double ls[3] = {0, 0, 0}; int nl[3] = {0, 0, 0};
            for (uint32_t k = 0; k < 40; ++k) {
                const double delay = (rng() % 1000) / 1000.0;
                const double off = ((static_cast<int>(rng() % 20001) - 10000) / 10000.0) * kSsbRangeHz;
                for (int c = 0; c < 3; ++c) {
                    const WideTrial t = wideTrial(ssbConfig(c == 0 ? 0.0 : kSsbRangeHz), c == 2 ? off : 0.0, delay, esn0, 5000 + k, 12);
                    if (t.ok_stream && t.cw > 0 && t.cw_ok == t.cw && t.acq >= 1) ++ok[c];
                    if (t.lock_s >= 0.0) { ls[c] += t.lock_s; ++nl[c]; }
                    if (t.lock_s >= 0.0 && t.corrupt == 0 && t.delivered >= 4) ++lk[c];
                }
            }
            std::printf("  %+5.1f | locked %2d strict %2d time %5.2f | locked %2d strict %2d time %5.2f | locked %2d strict %2d time %5.2f\n", rel,
                        lk[0], ok[0], nl[0] ? ls[0] / nl[0] : -1.0, lk[1], ok[1], nl[1] ? ls[1] / nl[1] : -1.0,
                        lk[2], ok[2], nl[2] ? ls[2] / nl[2] : -1.0);
        }
    }
    if (which == 5) {
        // Mean power of the short block, the long symbols and the data symbols as
        // transmitted (first frame, with its preamble), for the SSB plan and the default plan.
        for (int pl = 0; pl < 2; ++pl) {
            const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
            const OFDMParams o = pl == 0 ? ssbOfdm() : defaultOfdm();
            const CarrierLinkConfig c = makeCfg(o, q, q);
            CarrierTx tx(c);
            ComplexBuf x;
            tx.emitFrame(x);
            const size_t L = o.fft_size / 4, sh = kCarrierShortReps * L;
            const size_t pre = carrierPreambleSamples(c);
            auto pw = [&](size_t a, size_t b) {
                double s = 0.0;
                for (size_t i = a; i < b; ++i) s += std::norm(x[i]);
                return s / static_cast<double>(b - a);
            };
            const double ps = pw(0, sh), pl2 = pw(sh, pre), pd = pw(pre, x.size());
            std::printf("  %s: short %.5f long %.5f data %.5f | short/data %+.2f dB, long/data %+.2f dB (preamble %zu samples, frame %zu)\n",
                        pl == 0 ? "SSB plan" : "default plan", ps, pl2, pd, 10 * std::log10(ps / pd), 10 * std::log10(pl2 / pd), pre, x.size() - pre);
        }
    }
    if (which == 9) {
        // The short block against the data symbols on three plans (SSB, default, notched):
        // mean power, peak amplitude against the amplitude the data symbols exceed in 1e-4
        // of their samples, and the delay-and-correlate plateau of detectShortPreamble() on
        // the preamble in noise, 40 noise seeds a level, Es/N0 relative to QPSK 1/2's 1 % point.
        struct Plan { const char* name; OFDMParams o; };
        const Plan plans[] = { {"SSB 256 at 8 kHz", ssbOfdm()}, {"default 256 at 48 kHz", defaultOfdm()}, {"notched 512 at 48 kHz", notchedOfdm()} };
        const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
        for (const Plan& pl : plans) {
            const CarrierLinkConfig c = makeCfg(pl.o, q, q);
            CarrierTx tx(c);
            Packets pk(0x5107);
            const size_t L = pl.o.fft_size / 4, sh = kCarrierShortReps * L;
            const size_t pre = carrierPreambleSamples(c);
            ComplexBuf first, data;
            for (size_t f = 0; f < 80; ++f) {
                pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
                const bool has_pre = tx.nextFrameHasPreamble();
                ComplexBuf x;
                tx.emitFrame(x);
                if (f == 0) first = x;
                data.insert(data.end(), x.begin() + (has_pre ? static_cast<std::ptrdiff_t>(pre) : 0), x.end());
            }
            auto pw = [&](const ComplexBuf& x, size_t a, size_t b) {
                double s = 0.0;
                for (size_t i = a; i < b; ++i) s += std::norm(x[i]);
                return s / static_cast<double>(b - a);
            };
            const double ps = pw(first, 0, sh), pd = pw(data, 0, data.size());
            double peak = 0.0;
            for (size_t i = 0; i < sh; ++i) peak = std::max(peak, static_cast<double>(std::abs(first[i])));
            std::vector<float> amp(data.size());
            for (size_t i = 0; i < data.size(); ++i) amp[i] = std::abs(data[i]);
            std::sort(amp.begin(), amp.end());
            const double a4 = amp[static_cast<size_t>(static_cast<double>(amp.size()) * (1.0 - 1e-4))];
            std::printf("  %s: short %.6f data %.6f | short/data %+.2f dB | short peak %.4f, data 1e-4 exceedance %.4f, data max %.4f | peak/exceedance %+.2f dB (%zu data samples)\n",
                        pl.name, ps, pd, 10 * std::log10(ps / pd), peak, a4, static_cast<double>(amp.back()),
                        20 * std::log10(peak / a4), data.size());
            {
                CarrierTx t12(c);
                Packets p12(0x5108);
                const Sig s12 = transmit(t12, p12, 12);
                std::printf("     12-frame stream: %zu preambles, mean power %.6f = %+.2f dB against the data symbols, cadence %u frames\n",
                            s12.preambles, meanPower(s12.x), 10 * std::log10(meanPower(s12.x) / pd),
                            static_cast<unsigned>(c.preamble_every_frames));
            }
            OFDMSynchronizer sync(pl.o);
            for (double rel : {-3.0, -1.0, 0.0, 1.0, 3.0}) {
                const double s2 = sigma2For(c, kLoss1.qpsk_half + rel);
                double sum = 0.0, lo = 1e9; int hit25 = 0, hit15 = 0;
                for (uint32_t k = 0; k < 40; ++k) {
                    ComplexBuf w(pre + 3 * pl.o.fft_size, ComplexSample(0.f, 0.f));
                    std::copy(first.begin(), first.begin() + static_cast<std::ptrdiff_t>(std::min(first.size(), w.size())), w.begin());
                    addNoise(w, s2, 0xC0FFEEu + k);
                    SyncResult sr;
                    sync.detectShortPreamble(w, sr, kCarrierShortReps, 0.01f);
                    sum += sr.timing_metric; lo = std::min(lo, static_cast<double>(sr.timing_metric));
                    if (sr.timing_metric >= 0.25f) ++hit25;
                    if (sr.timing_metric >= 0.15f) ++hit15;
                }
                std::printf("     %+4.1f dB over 1%% point: plateau mean %.3f min %.3f, at or above 0.25: %d of 40, 0.15: %d of 40\n", rel, sum / 40.0, lo, hit25, hit15);
            }
        }
    }
    if (which == 8) {
        // Frame loss with no drift at each mode's 1 % point: same seeds before and after a
        // change of the receiver. Offsets within +/-0.4 subcarrier.
        struct Plan { const char* name; CarrierLinkConfig c; };
        const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
        const uint8_t b4 = static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_2, 4));
        std::vector<Plan> plans;
        plans.push_back({"SSB range 0, QPSK 1/2", ssbConfig(0.0)});
        plans.push_back({"SSB wide range, QPSK 1/2", ssbConfig(kSsbRangeHz)});
        {
            CarrierLinkConfig c = makeCfg(defaultOfdm(), q, q);
            plans.push_back({"default 48 kHz, QPSK 1/2", c});
            CarrierLinkConfig d = makeCfg(defaultOfdm(), b4, b4);
            plans.push_back({"default 48 kHz, BPSK 1/2 x4", d});
        }
        const double pts[] = {kLoss1.qpsk_half - 1.0, kLoss1.qpsk_half - 1.0, kLoss1.qpsk_half - 1.0, kLoss1.bpsk_half_x4};
        for (size_t pi = 0; pi < plans.size(); ++pi) {
            std::mt19937 rng(0x88);
            size_t cw = 0, bad = 0, frames = 0, acq = 0, retunes = 0;
            for (uint32_t k = 0; k < 40; ++k) {
                const double sp = static_cast<double>(plans[pi].c.ofdm.sample_rate) / plans[pi].c.ofdm.fft_size;
                const double off = ((static_cast<int>(rng() % 20001) - 10000) / 10000.0) * 0.4 * sp;
                const double delay = (rng() % 1000) / 1000.0;
                const WideTrial t = wideTrial(plans[pi].c, off, delay, pts[pi], 9000 + k, pi < 2 ? 20 : 60);
                cw += t.cw; bad += t.cw - t.cw_ok; frames += t.frames; acq += t.acq; retunes += t.drift_retunes;
            }
            std::printf("  %s at %.2f dB: %zu of %zu codewords failed, %zu frames, %zu acquisitions, %zu drift retunes\n",
                        plans[pi].name, pts[pi], bad, cw, frames, acq, retunes);
        }
    }
    if (which == 7) {
        // Fixed offsets, no drift: run with GW_DRIFTDBG set to print every preamble's residual.
        const double rel = std::atof(std::getenv("GW_REL") ? std::getenv("GW_REL") : "3");
        for (uint32_t k = 0; k < 20; ++k)
            wideTrial(ssbConfig(kSsbRangeHz), (static_cast<int>(k % 11) - 5) * 0.9 * kSsbSpacingHz, 0.05 * k,
                      kLoss1.qpsk_half + rel, 8000 + k, 12);
    }
    if (which == 6) {
        // Ramp trace: what the receiver's offset readouts do under a ramp.
        const double rate = 1.0;
        const CarrierLinkConfig cfg = ssbConfig(kSsbRangeHz);
        CarrierTx tx(cfg);
        Packets pk(0x71DE0001u);
        const Sig s = transmit(tx, pk, 40);
        ComplexBuf x = s.x;
        const double fs = 8000.0, off0 = 2.5 * kSsbSpacingHz;
        for (size_t n = 0; n < x.size(); ++n) {
            const double t = static_cast<double>(n) / fs;
            const double a = std::fmod(2.0 * kPi * (off0 * t + 0.5 * rate * t * t), 2.0 * kPi);
            x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
        addNoise(x, sigma2For(cfg, kLoss1.qpsk_half + 3.0), 0x5EED0001u);
        CarrierRx rx(cfg);
        size_t lastf = 0;
        for (size_t i = 0; i < x.size(); i += 800) {
            rx.process(x.data() + i, std::min<size_t>(800, x.size() - i));
            if (rx.stats().frames >= lastf + 4) {
                lastf = rx.stats().frames;
                const double t = static_cast<double>(i) / fs;
                std::printf("  t %5.1f s true %7.2f Hz | wide %7.2f frac %6.2f tracked %6.2f cfoHz %7.2f | residual vs true %6.2f | frames %zu cw %zu/%zu\n",
                            t, off0 + rate * t, rx.wideCfoHz(), rx.demodulator().fractionalCFOHz(), rx.demodulator().trackedFreqHz(), rx.cfoHz(),
                            off0 + rate * t - rx.cfoHz(), (size_t)rx.stats().frames, (size_t)rx.stats().codewords_ok, (size_t)rx.stats().codewords);
            }
        }
    }
    if (which == 3) {
        // Codewords lost 1 dB below the gate's level (0 dB over the 1 % point) with
        // an offset under half a subcarrier, where range 0 can lock too.
        std::printf("codeword loss at +0 dB over the 1 %% point, offset uniform within +/-0.4 subcarrier, 20 trials of 12 frames\n");
        std::mt19937 rng(0x77);
        size_t cw[3] = {0, 0, 0}, bad[3] = {0, 0, 0};
        for (uint32_t k = 0; k < 20; ++k) {
            const double off = ((static_cast<int>(rng() % 20001) - 10000) / 10000.0) * 0.4 * kSsbSpacingHz;
            const double delay = (rng() % 1000) / 1000.0;
            for (int c = 0; c < 3; ++c) {
                const double esn0 = kLoss1.qpsk_half;
                const WideTrial t = wideTrial(ssbConfig(c == 1 ? kSsbRangeHz : 0.0), c == 2 ? 0.0 : off, delay, esn0, 5000 + k, 12);
                cw[c] += t.cw; bad[c] += t.cw - t.cw_ok;
            }
            const double woff = ((static_cast<int>(rng() % 20001) - 10000) / 10000.0) * kSsbRangeHz;
            const WideTrial t = wideTrial(ssbConfig(kSsbRangeHz), woff, delay, kLoss1.qpsk_half, 5000 + k, 12);
            std::printf("    wide, offset %+6.2f subcarriers: %zu of %zu codewords failed, acq %zu, lock at %.2f s, cfo error %.2f Hz, wide %.2f Hz, last loss %d, frames %zu, pls failed %zu\n",
                        woff / kSsbSpacingHz, t.cw - t.cw_ok, t.cw, t.acq, t.lock_s, t.cfo_err_hz, t.wide_hz, t.loss, t.frames, t.pls_failed);
        }
        std::printf("  range 0 with offset: %zu of %zu codewords failed; wide range with offset: %zu of %zu; range 0 without offset: %zu of %zu\n",
                    bad[0], cw[0], bad[1], cw[1], bad[2], cw[2]);
    }
    if (which == 4) {
        const double hz = -8.16 * kSsbSpacingHz;
        int bad = 0;
        for (uint32_t k = 0; k < 16; ++k) {
            const WideTrial t = wideTrial(ssbConfig(kSsbRangeHz), hz, 0.1 * (k % 10), kLoss1.qpsk_half, 6000 + k, 8);
            if (t.pls_failed > 0 || t.acq != 1) ++bad;
            std::printf("  seed %u: acq %zu pls failed %zu cw %zu/%zu wide %.1f%s", k, t.acq, t.pls_failed, t.cw_ok, t.cw, t.wide_hz, (k % 2) ? "\n" : "   |");
        }
        std::printf("trials with a bad lock: %d of 16\n", bad);
    }
    if (which == 2) {
        std::printf("noise only, 1200 s each (SSB plan, 8 kHz)\n");
        for (float sigma : {0.03f, 0.1f, 0.3f, 1.0f}) {
            for (double range : {0.0, kSsbRangeHz}) {
                CarrierRx rx(ssbConfig(range));
                std::mt19937 rng(0xFA15E);
                std::normal_distribution<float> nd(0.f, sigma);
                ComplexBuf chunk(800);
                for (size_t done = 0; done < 8000u * 1200; done += chunk.size()) {
                    for (auto& s : chunk) s = ComplexSample(nd(rng), nd(rng));
                    rx.process(chunk.data(), chunk.size());
                }
                LinkPacket p; size_t packets = 0;
                while (rx.pop(p)) ++packets;
                std::printf("  sigma %.2f range %5.1f Hz: false acquisitions %llu, packets %zu\n", (double)sigma, range,
                            (unsigned long long)rx.stats().acquisitions, packets);
            }
        }
    }
}

void testWide() {
    testWideValidation();
    testWideSearchRange();
    testWideLock();
    testWideOutside();
    testWideDrift();
    testDriftRate();
    testPreambleCheckSmallFft();
    testSmallFftAcquisition();
    testFirstFramePls();
    testStartSweep();
    testLockLatency();
    testWindowTracking(200);
    testAcquisitionGrid(20, false);
    testAcceptEdge();
    testCheckScanExact();
    testFrontEndRetuned();
    testDriftWithFrontEnd();
    testRetuneWindow();
    testUndoLeavesHistory();
    testWideEarliestPreamble();
    testDriftLimit();
    testHandover();
    testSteppedFrame();
    testWideZeroOffsetSame();
    testWideNoise();
    testFarEnd(8);
}

struct FaSource { const char* name; double esn0; double shift_sc; bool payload; };

// `--lockrate [bursts]`: bursts of floor mode 48 locked once on their first
// preamble (the 14r count), at the mode's 1 % point and below it, with the
// preamble the plan's K rule gives; prints K, the acquisition threshold, and
// the rate. The sensitivity cost of a change to the acquisition threshold or
// to the K rule shows here, 40 bursts being too few to see a 2 % loss.
void measureLockRate(size_t bursts) {
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()},
                     {"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32)} };
    for (const P& p : ps) {
        const uint8_t m48 = kLinkModeLowRateFrom;
        const CarrierLinkConfig cfg = makeCfg(p.o, m48, m48, 0.0, kLowRateFloor);
        for (double esn0 : {kLoss1.lowrate_bpsk_14, kLoss1.lowrate_bpsk_14 - 1.0, kLoss1.lowrate_bpsk_14 - 2.0}) {
            size_t first_ok = 0, lost = 0, cut = 0;
            for (size_t b = 0; b < bursts; ++b) {
                const BurstResult r = runSmallFftBurst(p.o, kLowRateFloor, esn0, static_cast<uint32_t>(b + 1), 5);
                if (r.acq == 1 && r.frames + 1 >= r.sent_frames) ++first_ok;
                lost += r.lost;
                cut += r.frames;
            }
            std::printf("  %s K=%u thr %.2f at %.2f dB: %zu of %zu bursts locked once on the first preamble, %zu locks lost, %zu frames cut\n",
                        p.name, static_cast<unsigned>(cfg.frame.preamble_long_syms),
                        PreambleSearch(cfg.ofdm, cfg.frame.preamble_long_syms, 22.0).thresholdA(kAcquirePfaA), esn0, first_ok, bursts, lost, cut);
        }
    }
}

// `--falselock [streams]`: through the whole receiver, streams of 100 frames
// that hold no preamble (noise alone, or payload turned by a random offset to
// 12 subcarriers plus noise) and how many of them make it acquire. The SSB
// plan has its +-10 subcarrier offset range on, the others have none.
struct FalseLockRun { size_t acquisitions = 0, streams_locked = 0, delivered = 0, unconfirmed = 0; double seconds = 0.0; };

FalseLockRun falseLockRun(const OFDMParams& o, double range_hz, const FaSource& s, size_t streams) {
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig cfg = makeCfg(o, q, q, 1.0, kLowRateFloor);
    cfg.preamble_every_frames = 100000;
    cfg.cfo_acquisition_range_hz = range_hz;
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    const double spacing = fs / static_cast<double>(cfg.ofdm.fft_size);
    FalseLockRun r;
    size_t samples = 0;
    for (size_t t = 0; t < streams; ++t) {
        CarrierTx tx(cfg);
        Packets pk(0x9E100000u + static_cast<uint32_t>(t));
        ComplexBuf x;
        for (int f = 0; f < 101; ++f) { pk.topUp(tx, 2 * tx.framePayloadBytes() + 64); tx.emitFrame(x); }
        x.erase(x.begin(), x.begin() + static_cast<ptrdiff_t>(carrierPreambleSamples(cfg) + carrierFrameSamples(cfg)));
        if (!s.payload) std::fill(x.begin(), x.end(), ComplexSample(0.f, 0.f));
        else {
            const double u = (static_cast<double>((t * 2654435761u) % 100001u) / 100000.0 * 2.0 - 1.0) * s.shift_sc;
            rotateCarrier(x, u * spacing, fs);
        }
        addNoise(x, sigma2For(cfg, s.payload ? s.esn0 : 0.0), 0xFA200000u + static_cast<uint32_t>(t));
        CarrierRx rx(cfg);
        for (size_t i = 0; i < x.size(); i += 2048) rx.process(x.data() + i, std::min<size_t>(2048, x.size() - i));
        r.acquisitions += rx.stats().acquisitions;
        r.unconfirmed += rx.stats().acq_unconfirmed;
        { LinkPacket lp; while (rx.pop(lp)) ++r.delivered; }
        if (rx.stats().acquisitions) ++r.streams_locked;
        samples += x.size();
    }
    r.seconds = static_cast<double>(samples) / fs;
    return r;
}

// 14w: false locks. Streams of 100 frames that hold no preamble (noise alone, or
// payload turned by a random offset of up to 12 subcarriers plus noise), through
// the whole receiver: no lock may survive the provisional state and no frame
// may be delivered. A provisional lock that the first frame's PLS does not
// confirm is dropped and counts as refused (acq_unconfirmed), which is allowed.
void testFalseLockGate(size_t streams) {
    std::printf("=== 14w: false locks on input with no preamble (%zu streams a cell) ===\n", streams);
    struct P { const char* name; OFDMParams o; double range_hz; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8), 0.0},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16), 0.0},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), kSsbRangeHz} };
    const FaSource srcs[] = { {"noise", 0.0, 0.0, false},
                              {"payload at -4.37 dB, offset to 12 sc", kLoss1.lowrate_bpsk_14, 12.0, true},
                              {"payload at 30 dB, offset to 12 sc", 30.0, 12.0, true} };
    for (const P& p : ps) {
        for (const FaSource& s : srcs) {
            const FalseLockRun r = falseLockRun(p.o, p.range_hz, s, streams);
            char msg[300];
            std::snprintf(msg, sizeof msg, "%s, %s: %zu of %zu streams (%.0f s) acquired, %zu frames delivered, %zu locks dropped unconfirmed (allowed; need none acquired and none delivered)",
                          p.name, s.name, r.streams_locked, streams, r.seconds, r.delivered, r.unconfirmed);
            std::printf("  %s\n", msg);
            check(r.streams_locked == 0 && r.acquisitions == 0 && r.delivered == 0, msg);
        }
    }
}

void measureFalseLock(size_t streams) {
    struct P { const char* name; OFDMParams o; double range_hz; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8), 0.0},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16), 0.0},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), kSsbRangeHz},
                     {"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32), 0.0} };
    const FaSource srcs[] = { {"noise", 0.0, 0.0, false}, {"payload +3.7 dB, offset to 12 sc", 3.7, 12.0, true},
                              {"payload +20 dB, offset to 12 sc", 20.0, 12.0, true} };
    for (const P& p : ps) {
        for (const FaSource& s : srcs) {
            const FalseLockRun r = falseLockRun(p.o, p.range_hz, s, streams);
            std::printf("  %s, %s: %zu of %zu streams (%.0f s of signal) locked, %zu acquisitions\n", p.name, s.name,
                        r.streams_locked, streams, r.seconds, r.acquisitions);
        }
    }
}

} // namespace

// `--searchcpu`: CPU of one PreambleSearch::search per window against the real
// time the window advances (windowSamples() - windowOverlap()), one thread,
// with a preamble in the window and on noise alone, at 10 dB.
static double threadCpuSeconds() {
#ifdef _WIN32
    FILETIME c, e, k, u;
    if (!GetThreadTimes(GetCurrentThread(), &c, &e, &k, &u)) return 0.0;
    const auto v = [](const FILETIME& f) { return static_cast<double>((static_cast<unsigned long long>(f.dwHighDateTime) << 32) | f.dwLowDateTime) * 1e-7; };
    return v(k) + v(u);
#else
    return static_cast<double>(std::clock()) / CLOCKS_PER_SEC;
#endif
}

void measureSearchCpu() {
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32)},
                     {"FFT 2048 at 48 kHz, CP 256", smallFftParams(2048, 48000, 256)},
                     {"FFT 8192 at 48 kHz, CP 1024", smallFftParams(8192, 48000, 1024)} };
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    for (const P& p : ps) {
        const CarrierLinkConfig cfg = makeCfg(p.o, q, q, 1.0, kLowRateFloor);
        const size_t K = cfg.frame.preamble_long_syms;
        PreambleSearch search(cfg.ofdm, K, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
        CarrierTx tx(cfg);
        Packets pk(0xC0DE0000u);
        ComplexBuf x(300, ComplexSample(0.f, 0.f));
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
        // The receiver's own window: the overlap plus half a preamble, advancing by half a preamble.
        const size_t pre_len = carrierPreambleSamples(cfg);
        const ComplexBuf whole(x.begin() + 300, x.end());   // from the preamble's first sample, for the periodic check
        const size_t W = search.windowOverlap() + std::max<size_t>(pre_len / 2, 1);
        x.resize(W, ComplexSample(0.f, 0.f));
        ComplexBuf noise(W, ComplexSample(0.f, 0.f));
        addNoise(x, sigma2For(cfg, 10.0), 7);
        addNoise(noise, sigma2For(cfg, 10.0), 8);
        const double real_s = static_cast<double>(W - search.windowOverlap()) / cfg.ofdm.sample_rate;
        for (int what = 0; what < 2; ++what) {
            const ComplexBuf& w = what == 0 ? x : noise;
            PreambleHit h = search.search(w.data(), w.size());   // first call builds the tables
            const auto tp = std::chrono::steady_clock::now();
            h = search.search(w.data(), w.size());
            const double one = std::chrono::duration<double>(std::chrono::steady_clock::now() - tp).count();
            const int reps = std::max(3, std::min(200, static_cast<int>(2.0 / std::max(one, 1e-4))));   // about 2 s of CPU: the timer ticks at 15 ms
            const double c0 = threadCpuSeconds();
            const auto t0 = std::chrono::steady_clock::now();
            for (int r = 0; r < reps; ++r) h = search.search(w.data(), w.size());
            const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() / reps;
            const double cpu = (threadCpuSeconds() - c0) / reps;
            const double s = cpu > 0.0 ? cpu : wall;   // CPU time of this thread, so other load on the machine does not count
            (void)wall;
            std::printf("%s K=%zu H=%zu: %s: %.2f ms a window of %zu samples advancing %.1f ms = %.1f %% of real time (found %d confirmed %d at %ld, %.2f subcarriers)\n",
                        p.name, K, search.hypotheses(), what == 0 ? "preamble" : "noise", s * 1e3, W, real_s * 1e3,
                        100.0 * s / real_s, h.found, h.confirmed, h.body_start, h.offset_sc);
        }
        {
            // The periodic check while locked: one check per preamble interval.
            const long span = static_cast<long>(carrierPreambleCheckSearch(cfg.ofdm));
            const long d0 = static_cast<long>(kCarrierShortReps * (cfg.ofdm.fft_size / 4) + cfg.ofdm.cpLength() + cfg.ofdm.cpLength() / 2);
            const size_t seg = std::min(pre_len + cfg.ofdm.symbolLength(), whole.size());
            PreambleHit h = search.check(whole.data(), seg, d0, span);
            const int reps = 5;
            const double c0 = threadCpuSeconds();
            for (int r = 0; r < reps; ++r) h = search.check(whole.data(), seg, d0, span);
            const double cpu = (threadCpuSeconds() - c0) / reps;
            const double interval_s = (static_cast<double>(carrierFrameSamples(cfg)) * static_cast<double>(cfg.preamble_every_frames) + static_cast<double>(pre_len)) / cfg.ofdm.sample_rate;
            std::printf("%s: periodic check while locked: %.2f ms once an interval of %.2f s = %.2f %% of real time\n", p.name, cpu * 1e3, interval_s, 100.0 * cpu / interval_s);
        }
    }
}

// `--searchwin`: one line per recorded window (plan, seed, offset, level): the
// search result. Run before and after a change to the search and diff the two
// outputs: the winner must not change and the statistic only within float
// rounding.
void printSearchWindows() {
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT64", smallFftParams(64, 12000, 8)},
                     {"FFT128", smallFftParams(128, 24000, 16)},
                     {"FFT256", smallFftParams(256, 48000, 32)},
                     {"SSB", ssbOfdm()} };
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const double offs[] = {0.0, 0.45, 1.5, 5.0, -9.5, 15.5};
    const double levels[] = {-4.37, 10.0, 30.0};
    for (const P& p : ps) {
        const CarrierLinkConfig cfg = makeCfg(p.o, q, q, 1.0, kLowRateFloor);
        const size_t K = cfg.frame.preamble_long_syms;
        PreambleSearch search(cfg.ofdm, K, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
        const double spacing = cfg.ofdm.sample_rate / static_cast<double>(cfg.ofdm.fft_size);
        for (uint32_t seed = 0; seed < 8; ++seed) {
            for (double off : offs) {
                for (double lvl : levels) {
                    CarrierTx tx(cfg);
                    Packets pk(0xC0DE0000u + seed);
                    ComplexBuf x(100 + 37 * seed, ComplexSample(0.f, 0.f));
                    pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
                    tx.emitFrame(x);
                    x.resize(search.windowSamples(), ComplexSample(0.f, 0.f));
                    rotateCarrier(x, off * spacing, cfg.ofdm.sample_rate);
                    addNoise(x, sigma2For(cfg, lvl), 0x5EED0000u + seed * 7919u + static_cast<uint32_t>(lvl + 10.0));
                    const PreambleHit h = search.search(x.data(), x.size());
                    std::printf("%s seed %u off %.2f lvl %.2f: found %d conf %d lobe %d start %ld off_sc %.4f a %.4f s %.4f\n",
                                p.name, seed, off, lvl, h.found, h.confirmed, h.side_lobe, h.body_start, h.offset_sc,
                                h.stat_a, h.stat_s);
                }
            }
        }
    }
}

// Per symbol of x (L samples each, starting at 0): keeps the pilot bins (mask 1),
// the data bins (mask 2), or both (3); removes the others. A diagnostic of which
// carriers of a payload the search statistics react to.
void keepBins(ComplexBuf& x, const OFDMParams& o, int mask) {
    if (mask == 3) return;
    const SubcarrierAllocation a = computeAllocation(o);
    const size_t N = o.fft_size, cp = o.cpLength(), L = o.symbolLength();
    std::vector<char> keep(N, 0);
    if (mask & 1) for (size_t b : a.pilot_indices) keep[b] = 1;
    if (mask & 2) for (size_t b : a.data_indices) keep[b] = 1;
    FFTEngine fft(N);
    ComplexBuf in(N), spec, out;
    for (size_t s = 0; s + L <= x.size(); s += L) {
        for (size_t i = 0; i < N; ++i) in[i] = x[s + cp + i];
        fft.forward(in, spec);
        for (size_t b = 0; b < N; ++b) if (!keep[b]) spec[b] = ComplexSample(0.f, 0.f);
        fft.inverse(spec, out);
        for (size_t i = 0; i < L; ++i) x[s + i] = out[(i + N - cp) % N];
    }
}

// The payload-only stream st of the payload false-alarm runs: 40 frames of
// QPSK 1/2 packets with the first frame removed, kept to the bins keepBins() says.
ComplexBuf payloadStream(const CarrierLinkConfig& cfg, uint32_t st, int mask) {
    CarrierTx tx(cfg);
    Packets pk(0xB10C0000u + st);
    ComplexBuf x;
    for (int f = 0; f < 40; ++f) { pk.topUp(tx, 2 * tx.framePayloadBytes() + 64); tx.emitFrame(x); }
    x.erase(x.begin(), x.begin() + static_cast<ptrdiff_t>(carrierPreambleSamples(cfg) + carrierFrameSamples(cfg)));
    keepBins(x, cfg.ofdm, mask);
    return x;
}

CarrierLinkConfig payloadFaConfig(const OFDMParams& o) {
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig cfg = makeCfg(o, q, q, 1.0, kLowRateFloor);
    cfg.preamble_every_frames = 100000;   // payload only: the first preamble is cut off
    return cfg;
}

// Stage-A hits and confirmations over `windows` windows of the plan's search:
// payload-only windows (as in measurePayloadFalseAlarm, the payload as sent) or,
// with `noise_only`, windows of noise alone at the same noise level.
struct FaCounts { size_t n = 0, found = 0, confirmed = 0; };

FaCounts payloadFaCounts(const OFDMParams& o, size_t windows, double level_db, double max_off_sc, bool noise_only,
                         uint32_t first_stream = 0) {
    const CarrierLinkConfig cfg = payloadFaConfig(o);
    const PreambleSearch search(cfg.ofdm, cfg.frame.preamble_long_syms, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    const double spacing = fs / static_cast<double>(cfg.ofdm.fft_size);
    const size_t W = search.windowSamples();
    const size_t per_stream = 100;
    FaCounts c;
    ComplexBuf x;
    for (uint32_t st = first_stream; c.n < windows; ++st) {
        if (!noise_only) x = payloadStream(cfg, st, 3);
        std::mt19937 rng(0xB10C1000u + st);
        for (size_t w = 0; w < per_stream && c.n < windows; ++w, ++c.n) {
            ComplexBuf win;
            if (noise_only) {
                win.assign(W, ComplexSample(0.f, 0.f));
            } else {
                const size_t start = rng() % (x.size() - W);
                const double u = (static_cast<double>(rng() % 100001u) / 100000.0 * 2.0 - 1.0) * max_off_sc;
                win.assign(x.begin() + static_cast<ptrdiff_t>(start), x.begin() + static_cast<ptrdiff_t>(start + W));
                rotateCarrier(win, u * spacing, fs);
            }
            addNoise(win, sigma2For(cfg, level_db), 0xB10C2000u + st * 1000u + static_cast<uint32_t>(w));
            const PreambleHit h = search.search(win.data(), win.size());
            if (h.found) ++c.found;
            if (h.confirmed) ++c.confirmed;
        }
    }
    return c;
}

// Payload windows that an earlier search confirmed when the pilots were the
// same comb in every symbol (30 dB, found by the payload false-alarm run):
// their comb matched the long block and the short block at a wrong offset. The
// pilots now carry a sign per pilot and symbol (pilotPolarity), and the search
// finds nothing on any of them.
void testPayloadKnownFalse() {
    std::printf("\n=== payload windows that once confirmed ===\n");
    struct W { const char* name; OFDMParams o; uint32_t st; size_t start; double u; uint32_t ns; };
    const W ws[] = {
        {"FFT 64", smallFftParams(64, 12000, 8), 109, 31494, 1.3214, 2970470894u},
        {"FFT 64", smallFftParams(64, 12000, 8), 176, 60072, 4.4374, 2970537951u},
        {"SSB", ssbOfdm(), 71, 183558, 6.5340, 2970432870u},
    };
    for (const W& w : ws) {
        const CarrierLinkConfig cfg = payloadFaConfig(w.o);
        const PreambleSearch search(cfg.ofdm, cfg.frame.preamble_long_syms, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
        const double fs = static_cast<double>(cfg.ofdm.sample_rate);
        const ComplexBuf x = payloadStream(cfg, w.st, 3);
        const size_t W3 = search.windowSamples();
        ComplexBuf win(x.begin() + static_cast<ptrdiff_t>(w.start), x.begin() + static_cast<ptrdiff_t>(w.start + W3));
        rotateCarrier(win, w.u * fs / static_cast<double>(cfg.ofdm.fft_size), fs);
        addNoise(win, sigma2For(cfg, 30.0), w.ns);
        const PreambleHit h = search.search(win.data(), win.size());
        check(!h.found && !h.confirmed, std::string(w.name) + " stream " + std::to_string(w.st) + ": nothing is found and nothing confirms (found " +
              std::to_string(h.found) + ", confirmed " + std::to_string(h.confirmed) + ")");
    }

    // Over payload-only streams (30 dB, offsets to +-12 subcarriers) stage A
    // fires about as often as on noise at the same level. Measured at 10000
    // windows, payload against noise: FFT 64 5 and 4, FFT 128 6 and 15, SSB 11
    // and 10, no confirmation. The gate runs 4000 windows (32 s for the three
    // plans; payload against noise there: FFT 64 0 and 2, FFT 128 2 and 4, SSB
    // 0 and 3) and allows twice the noise count plus 8. With the pilots as a
    // constant comb stage A fires on 3320, 190, and 1590 of the 4000 windows
    // and the FFT 64 plan confirms one, so the gate fails there.
    // The two pilots beside a carrier's center now carry a constant sign (see
    // pilotPolarities), and on the FFT 64 plan, whose eight pilots include
    // them, stage A fires more on payload than on noise: 22 of 4000 windows
    // against 2 with the bound above (old bound 2 x 2 + 8 = 12, so it failed).
    // Measured over five sets of window seeds (streams 0, 40, 80, 120, and 160
    // on, 4000 windows each): payload 22, 10, 21, 16, and 19, noise 2, 0, 3, 1,
    // and 3, none confirmed. The FFT 64 bound is the worst count, 22, plus 6:
    // 28 of 4000 (0.7 %); the other plans keep 2 x noise + 8. The count with
    // every pilot sign off was 3320, so the bound still fails on the defect.
    const struct { const char* name; OFDMParams o; } plans[] = {
        {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
        {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
        {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    for (const auto& p : plans) {
        const FaCounts pay = payloadFaCounts(p.o, 4000, 30.0, 12.0, false);
        const FaCounts noi = payloadFaCounts(p.o, 4000, 30.0, 12.0, true);
        const size_t bound = p.o.fft_size == 64 ? 28 : 2 * noi.found + 8;
        char msg[300];
        std::snprintf(msg, sizeof msg, "%s: stage A on %zu of %zu payload windows against %zu on noise (at most %zu), %zu confirmed", p.name,
                      pay.found, pay.n, noi.found, bound, pay.confirmed);
        std::printf("  %s\n", msg);
        check(pay.found <= bound && pay.confirmed == 0, msg);
    }
}

// `--payloadratio [windows] [plan 0..2, -1 for all] [first stream]`: stage-A
// hits on payload windows and on noise windows of the same level, per plan,
// with the time each takes. The first stream picks the window seeds (100
// windows a stream).
void measurePayloadRatio(size_t windows, int only = -1, uint32_t first_stream = 0) {
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    for (int i = 0; i < 3; ++i) {
        if (only >= 0 && i != only) continue;
        const P& p = ps[i];
        const auto t0 = std::chrono::steady_clock::now();
        const FaCounts pay = payloadFaCounts(p.o, windows, 30.0, 12.0, false, first_stream);
        const auto t1 = std::chrono::steady_clock::now();
        const FaCounts noi = payloadFaCounts(p.o, windows, 30.0, 12.0, true, first_stream);
        const auto t2 = std::chrono::steady_clock::now();
        std::printf("%s: streams from %u, %zu windows, payload stage A %zu confirmed %zu (%.1f s), noise stage A %zu confirmed %zu (%.1f s)\n", p.name,
                    static_cast<unsigned>(first_stream), windows,
                    pay.found, pay.confirmed, std::chrono::duration<double>(t1 - t0).count(),
                    noi.found, noi.confirmed, std::chrono::duration<double>(t2 - t1).count());
    }
}

// `--payloadfa [windows] [plan] [level_db] [max_offset_sc] [keep]`: payload-only
// windows (floor-mode plan, QPSK 1/2 frames cut at random starts of random
// streams, turned by a random offset within +-max_offset_sc subcarriers, noise at
// level_db) through PreambleSearch::search with the receiver's guard; keep 3
// (default) is the payload as sent, 1 keeps only its pilot bins, 2 only its
// data bins. Prints
// the windows, stage-A hits, side-lobe flags, confirmations, the largest
// short-block statistic of the stage-A hits against its threshold, and one
// line per confirmation (stream, window start, offset, noise seed) so the window
// can be rebuilt.
void measurePayloadFalseAlarm(size_t windows, int plan, double level_db, double max_off_sc, int mask) {
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()},
                     {"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32)} };
    const P& p = ps[plan];
    const CarrierLinkConfig cfg = payloadFaConfig(p.o);
    const size_t K = cfg.frame.preamble_long_syms;
    const PreambleSearch search(cfg.ofdm, K, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    const double spacing = fs / static_cast<double>(cfg.ofdm.fft_size);
    const size_t W = search.windowSamples();
    const size_t per_stream = 100;
    size_t n = 0, found = 0, lobe = 0, conf = 0;
    double max_s_found = 0.0, max_a_found = 0.0;
    std::vector<double> s_hits;
    for (uint32_t st = 0; n < windows; ++st) {
        const ComplexBuf x = payloadStream(cfg, st, mask);
        std::mt19937 rng(0xB10C1000u + st);
        for (size_t w = 0; w < per_stream && n < windows; ++w, ++n) {
            const size_t start = rng() % (x.size() - W);
            const double u = (static_cast<double>(rng() % 100001u) / 100000.0 * 2.0 - 1.0) * max_off_sc;
            ComplexBuf win(x.begin() + static_cast<ptrdiff_t>(start), x.begin() + static_cast<ptrdiff_t>(start + W));
            rotateCarrier(win, u * spacing, fs);
            const uint32_t ns = 0xB10C2000u + st * 1000u + static_cast<uint32_t>(w);
            addNoise(win, sigma2For(cfg, level_db), ns);
            const PreambleHit h = search.search(win.data(), win.size());
            if (h.found) { ++found; max_a_found = std::max(max_a_found, h.stat_a); if (!h.side_lobe) { max_s_found = std::max(max_s_found, h.stat_s); s_hits.push_back(h.stat_s); } }
            if (h.found && h.side_lobe) ++lobe;
            if (h.confirmed) {
                ++conf;
                std::printf("  CONFIRMED stream %u start %zu offset_applied %.4f sc noise_seed %u: body_start %ld offset_sc %.4f a %.3f s %.3f\n",
                            st, start, u, ns, h.body_start, h.offset_sc, h.stat_a, h.stat_s);
            }
        }
    }
    std::printf("%s K=%zu, payload at %.1f dB, offsets to +-%.1f sc: %zu windows, stage A %zu (thr %.2f, max %.2f), side lobe %zu, confirmed %zu (thr S %.2f, max S of unflagged hits %.2f)\n",
                p.name, K, level_db, max_off_sc, n, found, search.thresholdA(kAcquirePfaA), max_a_found, lobe, conf,
                search.thresholdS(kAcquirePfaS), max_s_found);
    if (!s_hits.empty()) {
        std::sort(s_hits.begin(), s_hits.end());
        auto pct = [&](double q) { return s_hits[std::min(s_hits.size() - 1, static_cast<size_t>(q * static_cast<double>(s_hits.size())))]; };
        std::printf("  short-block statistic of the %zu unflagged stage-A hits: median %.2f, 90 %% %.2f, 99 %% %.2f, 99.9 %% %.2f, max %.2f (a noise-only statistic exceeds x with probability about (2T+1) exp(-x): median %.2f, 99.9 %% %.2f)\n",
                    s_hits.size(), pct(0.5), pct(0.9), pct(0.99), pct(0.999), s_hits.back(),
                    std::log(static_cast<double>(2 * search.tolerance() + 1) / 0.5), std::log(static_cast<double>(2 * search.tolerance() + 1) / 0.001));
    }
}

// ---------------------------------------------------------------------------
// 14k: samples that are not numbers, or are absurdly large. Three bad samples
// in a valid burst (one finite and large, two past the float range once
// squared) used to leave the receiver locked and silent for good: the fine
// timing loop turned a NaN window reading into a queued correction of two
// billion samples, which swallowed every sample that followed. Each of the four
// layers is shown on its own: the input screen, the fine-timing loop, the
// estimator check, and the stall watchdog.
// ---------------------------------------------------------------------------

// The default plan, or (small) FFT 64 at 12 kHz with a 8-sample prefix, which
// has a quarter of the samples a frame and is what the property test runs on.
static CarrierLinkConfig guardCfg(bool small = false) {
    const std::vector<ModeCase> m = modeCases();   // [0] QPSK 1/2, [2] BPSK 1/2 x4
    return makeCfg(small ? smallFftParams(64, 12000, 8) : defaultOfdm(), m[2].mode, m[0].mode);
}

struct GuardBurst { ComplexBuf x; std::vector<LinkPacket> sent; };

static GuardBurst guardBurst(const CarrierLinkConfig& cfg, uint32_t seed, size_t frames) {
    CarrierTx tx(cfg);
    Packets pk(seed);
    GuardBurst b;
    b.x = transmit(tx, pk, frames).x;
    addNoise(b.x, sigma2For(cfg, 30.0), seed + 1u);
    b.sent = std::move(pk.sent);
    return b;
}

// Silence between bursts: 100000 samples is 2.1 s at 48 kHz, 7 frames of the
// default plan, more than the 3 failed frames that end a lock on a signal that
// has gone.
constexpr size_t kGuardGap = 100000;
constexpr size_t kGuardGapShort = 12500;   // the property test's gap (FFT 64 at 12 kHz): about 3.6 frames

static void guardFeedSilence(CarrierRx& rx, size_t n) {
    const ComplexBuf z(n);
    feedChunks(rx, z, 4096);
}

// A clean burst after a gap: how many of its packets come back (the stale
// packets of whatever came before are dropped first), and how many are wrong.
static size_t guardRecover(CarrierRx& rx, const CarrierLinkConfig& cfg, const GuardBurst& b, size_t gap, size_t& corrupt) {
    LinkPacket stale;
    while (rx.pop(stale)) {}
    guardFeedSilence(rx, gap);
    feedChunks(rx, b.x, 4096);
    guardFeedSilence(rx, 2 * carrierPreambleSamples(cfg) + 4000);
    const Delivered d = collect(rx, b.sent);
    corrupt += d.corrupt;
    return d.ids.size();
}

static bool guardReadoutsFinite(CarrierRx& rx) {
    bool ok = std::isfinite(rx.snrDb()) && std::isfinite(rx.cfoHz()) && std::isfinite(rx.wideCfoHz()) &&
              std::isfinite(rx.coarseOffsetHz()) && std::isfinite(rx.driftRateHzPerS()) &&
              std::isfinite(rx.clockPpm()) && std::isfinite(rx.stats().refused_hz_last);
    for (const CarrierRxFrame& f : rx.takeFrames())
        ok = ok && std::isfinite(f.power) && std::isfinite(f.snr_db);
    return ok;
}

// The three samples of the failure, written into a clean 40-frame burst.
static void guardPoison(GuardBurst& b) {
    b.x[394970] = ComplexSample(-1543.05f, 22.01f);
    b.x[395738] = ComplexSample(1.131e38f, 3.148e38f);
    b.x[395741] = ComplexSample(-2.403e37f, -1.378e37f);
}

struct GuardCase { const char* name; bool input, state, timing; };

static void testGuards() {
    std::printf("=== 14k: samples that are not numbers or are absurdly large ===\n");
    const CarrierLinkConfig cfg = guardCfg();
    const GuardBurst clean = guardBurst(cfg, 4242, 40);
    const GuardBurst clean2 = guardBurst(cfg, 777, 40);
    check(clean.x.size() > 395741, "the test burst is long enough to hold the three samples");
    size_t corrupt0 = 0;
    CarrierRx rx0(cfg);
    const size_t base1 = guardRecover(rx0, cfg, clean, 0, corrupt0);
    const size_t base2 = guardRecover(rx0, cfg, clean2, kGuardGap, corrupt0);
    std::printf("  clean bursts: %zu and %zu packets back of %zu and %zu sent\n", base1, base2, clean.sent.size(), clean2.sent.size());
    // The packets still queued in the transmitter when the burst ends are never sent.
    check(base1 + 16 >= clean.sent.size() && base2 + 16 >= clean2.sent.size() && corrupt0 == 0,
          "a clean receiver returns the packets of both clean bursts (all but those of the last frame)");

    GuardBurst poisoned = clean;
    guardPoison(poisoned);

    // Each case switches off the layers that are not its own. After the
    // poisoned burst, two clean bursts must come back in full.
    const GuardCase cases[] = {
        {"all layers on",                            true,  true,  true },
        {"input screen alone (state check, loop guard off)", true,  false, false},
        {"fine-timing loop guard alone",             false, false, true },
        {"estimator check alone",                    false, true,  false},
        {"stall watchdog alone (the other three off)", false, false, false},
    };
    for (const GuardCase& gc : cases) {
        OFDMDemodulator::setTimingGuardForTest(gc.timing);
        CarrierRx rx(cfg);
        rx.setGuardsForTest(gc.input, gc.state);
        // Chunks of 1024: the first sample count at which the stall watchdog
        // fired is read between them.
        uint64_t stall_at = 0;
        for (size_t i = 0; i < poisoned.x.size(); i += 1024) {
            rx.process(poisoned.x.data() + i, std::min<size_t>(1024, poisoned.x.size() - i));
            if (stall_at == 0 && rx.stats().stall_drops > 0) stall_at = rx.stats().samples_in;
        }
        const bool finite_dmg = guardReadoutsFinite(rx);
        size_t corrupt = 0;
        const size_t a = guardRecover(rx, cfg, clean, kGuardGap, corrupt);
        const size_t b = guardRecover(rx, cfg, clean2, kGuardGap, corrupt);
        const CarrierRxStats& s = rx.stats();
        char msg[320];
        std::snprintf(msg, sizeof msg,
                      "%s: after the poisoned burst two clean bursts return %zu and %zu of %zu and %zu (rejected %llu, state resets %llu, stall drops %llu%s)",
                      gc.name, a, b, base1, base2, static_cast<unsigned long long>(s.samples_rejected),
                      static_cast<unsigned long long>(s.state_resets), static_cast<unsigned long long>(s.stall_drops),
                      stall_at ? ", stall seen in the poisoned burst" : "");
        std::printf("  %s\n", msg);
        check(a == base1 && b == base2 && corrupt == 0, msg);
        check(finite_dmg && guardReadoutsFinite(rx), std::string(gc.name) + ": every readout and frame report is finite");
        if (gc.input) check(s.samples_rejected == 2, std::string(gc.name) + ": the two samples past the bound are counted");
        else          check(s.samples_rejected == 0, std::string(gc.name) + ": nothing is rejected with the input screen off");
        if (!gc.input && !gc.state && !gc.timing) {
            // The watchdog alone: it must have fired, and within a few frames
            // of the bad samples (the frame that holds them is cut up to one
            // frame later, then kCarrierRxStallFrames frames are consumed).
            const uint64_t unit_len = 15040;   // a frame and its preamble at this plan (13824 + 1216)
            check(s.stall_drops >= 1 && stall_at != 0, std::string(gc.name) + ": the watchdog fired");
            check(stall_at != 0 && stall_at <= 395741u + (kCarrierRxStallFrames + 3) * unit_len + 1024u,
                  std::string(gc.name) + ": the watchdog fired within " + std::to_string(kCarrierRxStallFrames + 3) +
                  " frame lengths of the bad samples");
        } else {
            check(s.stall_drops == 0, std::string(gc.name) + ": the watchdog did not need to fire");
        }
    }
    OFDMDemodulator::setTimingGuardForTest(true);

    // Zero in place of the bad samples, or a lost stretch: which recovers more
    // of the poisoned burst itself. Lost: the samples are left out and the
    // receiver told, as a capture overrun would.
    {
        GuardBurst zeroed = poisoned;
        zeroed.x[395738] = zeroed.x[395741] = ComplexSample(0.f, 0.f);
        CarrierRx rz(cfg);
        feedChunks(rz, zeroed.x, 4096);
        guardFeedSilence(rz, 2 * carrierPreambleSamples(cfg) + 4000);
        const size_t kept_zero = collect(rz, clean.sent).ids.size();
        CarrierRx rl(cfg);
        rl.setGuardsForTest(false, true);
        size_t from = 0;
        for (const size_t bad : {size_t(395738), size_t(395741)}) {
            feedChunks(rl, ComplexBuf(poisoned.x.begin() + static_cast<ptrdiff_t>(from), poisoned.x.begin() + static_cast<ptrdiff_t>(bad)), 4096);
            rl.notifySamplesLost();
            from = bad + 1;
        }
        feedChunks(rl, ComplexBuf(poisoned.x.begin() + static_cast<ptrdiff_t>(from), poisoned.x.end()), 4096);
        guardFeedSilence(rl, 2 * carrierPreambleSamples(cfg) + 4000);
        const size_t kept_lost = collect(rl, clean.sent).ids.size();
        std::printf("  poisoned burst itself, packets back of %zu: zero in place %zu, lost stretch %zu\n", base1, kept_zero, kept_lost);
        check(kept_zero >= kept_lost, "zero in place of a bad sample returns at least as many packets as treating it as lost samples");
    }
}

// Short bursts damaged at random places with NaN, infinity, 1e30, the largest
// float, and huge finite values, 200 times on one receiver. After every one, a
// clean burst comes back in full and every readout is a number.
static void testGuardsGarbage(size_t iters) {
    std::printf("=== 14k2: garbage property, %zu iterations ===\n", iters);
    const CarrierLinkConfig cfg = guardCfg(true);
    const GuardBurst sb = guardBurst(cfg, 91, 2);
    size_t corrupt0 = 0;
    CarrierRx rx0(cfg);
    const size_t base = guardRecover(rx0, cfg, sb, 0, corrupt0);
    check(base > 0 && corrupt0 == 0, "the short clean burst returns packets on a fresh receiver");
    CarrierRx rx(cfg);
    std::mt19937 rng(0x6A2BA6Eu);
    size_t bad_recover = 0, bad_finite = 0, corrupt = 0;
    const double cpu0 = threadCpuSeconds();
    for (size_t it = 0; it < iters; ++it) {
        ComplexBuf x = sb.x;
        const size_t nstretch = 1 + rng() % 3;
        for (size_t k = 0; k < nstretch; ++k) {
            const size_t pos = rng() % x.size();
            const size_t len = (rng() % 2) ? 1 + rng() % 3 : 1 + rng() % 600;
            const unsigned kind = rng() % 6;
            for (size_t i = pos; i < pos + len && i < x.size(); ++i) {
                float re, im;
                switch (kind) {
                case 0:  re = im = std::numeric_limits<float>::quiet_NaN(); break;
                case 1:  re = im = std::numeric_limits<float>::infinity(); break;
                case 2:  re = im = 1e30f; break;
                case 3:  re = im = std::numeric_limits<float>::max(); break;
                case 4:  re = (rng() % 2 ? 1.f : -1.f) * std::pow(10.f, 5.f + static_cast<float>(rng() % 34));
                         im = (rng() % 2 ? 1.f : -1.f) * std::pow(10.f, 5.f + static_cast<float>(rng() % 34)); break;
                default: re = std::numeric_limits<float>::quiet_NaN(); im = 0.f; break;
                }
                x[i] = ComplexSample(re, im);
            }
        }
        feedChunks(rx, x, 4096);
        if (!guardReadoutsFinite(rx)) ++bad_finite;
        // Let the receiver settle first. After a stretch of values at 1e5 to 1e11
        // (finite, so kept, and 100 to 220 dB over the burst) it can hold the end
        // of the damaged burst for a frame: in 2 of 200 iterations the burst's own
        // last 7 packets came out during the gap, which is not what is measured
        // here. They carry the same ids as the clean burst, so they are drained
        // before the clean burst is sent.
        guardFeedSilence(rx, kGuardGapShort);
        const size_t got = guardRecover(rx, cfg, sb, kGuardGapShort, corrupt);
        if (got != base) ++bad_recover;
        if (!guardReadoutsFinite(rx)) ++bad_finite;
    }
    const double secs = threadCpuSeconds() - cpu0;   // processor time: another job on the machine does not count
    const CarrierRxStats& s = rx.stats();
    char msg[300];
    std::snprintf(msg, sizeof msg,
                  "%zu iterations in %.1f s of processor time: %zu clean bursts not in full (of %zu packets), %zu readouts not finite, %zu corrupt packets; rejected %llu, state resets %llu, stall drops %llu",
                  iters, secs, bad_recover, base, bad_finite, corrupt, static_cast<unsigned long long>(s.samples_rejected),
                  static_cast<unsigned long long>(s.state_resets), static_cast<unsigned long long>(s.stall_drops));
    std::printf("  %s\n", msg);
    check(bad_recover == 0 && corrupt == 0, "every clean burst after damage comes back in full: " + std::string(msg));
    check(bad_finite == 0, "every readout is finite after every iteration");
    check(secs < 20.0, "the property runs in under 20 s of processor time");
}

// ---------------------------------------------------------------------------
// 14k3: the receiver does not depend on the scale of its input, up to the
// limit. kCarrierRxMaxSample is only honest if a burst delivers the same
// packets at every scale below it, with nothing rejected, no estimator reset,
// no stall drop, and every readout a number. The scales are the ones real
// sources use: the burst's own level, a gain of 1000, a peak at 16-bit full
// scale (32767), 24-bit (8388607), 32-bit (2.1e9), and 1e11 (a factor of 10
// below the limit). The noise is scaled with the signal.
// ---------------------------------------------------------------------------

static float guardPeak(const ComplexBuf& x) {
    float m = 0.f;
    for (const ComplexSample& v : x) m = std::max(m, std::max(std::fabs(v.real()), std::fabs(v.imag())));
    return m;
}

struct GuardScaleRun { std::vector<uint32_t> ids; size_t corrupt = 0; bool finite = true; CarrierRxStats st; };

static GuardScaleRun guardScaleRun(const CarrierLinkConfig& cfg, const GuardBurst& b, double scale) {
    GuardBurst s = b;
    for (ComplexSample& v : s.x) v = ComplexSample(static_cast<float>(v.real() * scale), static_cast<float>(v.imag() * scale));
    CarrierRx rx(cfg);
    feedChunks(rx, s.x, 4096);
    guardFeedSilence(rx, 2 * carrierPreambleSamples(cfg) + 4000);
    GuardScaleRun r;
    r.finite = guardReadoutsFinite(rx);
    const Delivered d = collect(rx, b.sent);
    r.ids = d.ids;
    r.corrupt = d.corrupt;
    r.st = rx.stats();
    return r;
}

static void testGuardsScale() {
    std::printf("=== 14k3: input scale up to the limit ===\n");
    for (const bool small : {false, true}) {
        const char* plan = small ? "FFT 64 at 12 kHz" : "default plan";
        const CarrierLinkConfig cfg = guardCfg(small);
        const GuardBurst b = guardBurst(cfg, small ? 91u : 4242u, small ? 2 : 6);
        const float peak = guardPeak(b.x);
        check(peak > 0.f && peak < 100.f, std::string(plan) + ": the burst's own peak is a normal level");
        const GuardScaleRun base = guardScaleRun(cfg, b, 1.0);
        check(base.ids.size() > 0 && base.corrupt == 0 && base.st.samples_rejected == 0,
              std::string(plan) + ": scale 1 delivers packets and rejects nothing");
        struct Sc { const char* name; double peak_target; };   // 0: a plain gain of 1000
        const Sc scs[] = {
            {"gain 1000", 0.0}, {"peak 32767", 32767.0}, {"peak 8388607", 8388607.0},
            {"peak 2.1e9", 2.1e9}, {"peak 1e11", 1.0e11},
        };
        std::printf("  %s, peak %.3f, scale 1: %zu packets\n", plan, static_cast<double>(peak), base.ids.size());
        for (const Sc& sc : scs) {
            const double scale = sc.peak_target > 0.0 ? sc.peak_target / static_cast<double>(peak) : 1000.0;
            const GuardScaleRun r = guardScaleRun(cfg, b, scale);
            char msg[360];
            std::snprintf(msg, sizeof msg,
                          "%s, %s (x%.4g): %zu packets of scale 1's %zu, corrupt %zu, rejected %llu, state resets %llu, stall drops %llu, locks lost %llu, readouts %s",
                          plan, sc.name, scale, r.ids.size(), base.ids.size(), r.corrupt,
                          static_cast<unsigned long long>(r.st.samples_rejected), static_cast<unsigned long long>(r.st.state_resets),
                          static_cast<unsigned long long>(r.st.stall_drops), static_cast<unsigned long long>(r.st.locks_lost),
                          r.finite ? "finite" : "NOT finite");
            std::printf("  %s\n", msg);
            check(r.ids == base.ids && r.corrupt == 0, std::string(msg));
            check(r.st.samples_rejected == 0 && r.st.state_resets == 0 && r.st.stall_drops == 0,
                  std::string(plan) + ", " + sc.name + ": nothing rejected, no state reset, no stall drop");
            check(r.finite, std::string(plan) + ", " + sc.name + ": every readout and frame report is finite");
        }
        // A sample past the limit inside a clean burst is rejected and counted, and the burst recovers.
        GuardBurst hit = b;
        hit.x[hit.x.size() / 2] = ComplexSample(1.0e13f, 0.f);
        CarrierRx rx(cfg);
        feedChunks(rx, hit.x, 4096);
        guardFeedSilence(rx, 2 * carrierPreambleSamples(cfg) + 4000);
        const size_t kept = collect(rx, b.sent).ids.size();
        size_t corrupt = 0;
        const size_t again = guardRecover(rx, cfg, b, small ? kGuardGapShort : kGuardGap, corrupt);
        std::printf("  %s, one sample at 1e13: rejected %llu, the damaged burst returns %zu of %zu, the next clean one %zu\n",
                    plan, static_cast<unsigned long long>(rx.stats().samples_rejected), kept, base.ids.size(), again);
        check(rx.stats().samples_rejected == 1, std::string(plan) + ": a sample at 1e13 is rejected and counted once");
        check(again == base.ids.size() && corrupt == 0 && guardReadoutsFinite(rx),
              std::string(plan) + ": the burst after a sample at 1e13 comes back in full");
    }
}

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--searchwin") { printSearchWindows(); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--payloadratio") { measurePayloadRatio(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 10000u, argc > 3 ? std::atoi(argv[3]) : -1, argc > 4 ? static_cast<uint32_t>(std::atoi(argv[4])) : 0u); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--grid") { testAcquisitionGrid(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 200u, true, argc > 3 ? std::atoi(argv[3]) : -1, argc > 4 ? std::atof(argv[4]) : 0.0, argc > 5 && std::string(argv[5]) == "beyond"); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 2 && std::string(argv[1]) == "--provlock") { measureProvisionalCost(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 40u, argc > 3 ? std::atoi(argv[3]) : -1, argc > 4 ? std::atof(argv[4]) : 24.0, argc > 5 ? std::atof(argv[5]) : 10.0); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--payloadfa") { measurePayloadFalseAlarm(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 10000u, argc > 3 ? std::atoi(argv[3]) : 2, argc > 4 ? std::atof(argv[4]) : 30.0, argc > 5 ? std::atof(argv[5]) : 12.0, argc > 6 ? std::atoi(argv[6]) : 3); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--far") { testFarEnd(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 8u); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 2 && std::string(argv[1]) == "--falsegate") { testFalseLockGate(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 20u); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 2 && std::string(argv[1]) == "--falselock") { measureFalseLock(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 20u); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--lockrate") { measureLockRate(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 200u); return 0; }
        if (argc == 2 && std::string(argv[1]) == "--searchcpu") { measureSearchCpu(); return 0; }
        if (argc == 2 && std::string(argv[1]) == "--losspoints") return measureLossPoints();
        if (argc == 2 && std::string(argv[1]) == "--ofdmloss") return measureOfdmLoss();
        if (argc >= 4 && std::string(argv[1]) == "--probe")
            return probe(std::atoi(argv[2]), std::atof(argv[3]), argc > 4 ? static_cast<uint32_t>(std::atoi(argv[4])) : 1u,
                         argc > 5 ? std::atof(argv[5]) : 0.0);
        if (argc == 2 && std::string(argv[1]) == "--wide") { testWide(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 2 && std::string(argv[1]) == "--retune") { testRetuneWindow(); testUndoLeavesHistory(); testWideEarliestPreamble(); testDriftLimit(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 3 && std::string(argv[1]) == "--earliest") { testWideEarliestPreambleAt(std::atof(argv[2]), argc > 3 ? static_cast<size_t>(std::atoi(argv[3])) : 3u); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 2 && std::string(argv[1]) == "--track") { testWindowTracking(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 200u); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 2 && std::string(argv[1]) == "--acceptedge") { testAcceptEdge(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 2 && std::string(argv[1]) == "--farfloor") { measureFarFloor(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 200u, argc > 3 ? std::atoi(argv[3]) : -1); return 0; }
        if (argc >= 7 && std::string(argv[1]) == "--startsweep") {
            // --startsweep <plan> <seed> <Es/N0 dB> <first pad> <count> [step]: one line a lead-in length.
            const OFDMParams plans[3] = { smallFftParams(64, 12000, 8), smallFftParams(128, 24000, 16), ssbOfdm() };
            const int pi = std::atoi(argv[2]);
            if (pi < 0 || pi > 2) { std::printf("plan must be 0, 1 or 2\n"); return 2; }
            const uint32_t seed = static_cast<uint32_t>(std::atoi(argv[3]));
            const double esn0 = std::atof(argv[4]);
            const long first = std::atol(argv[5]);
            const long count = std::atol(argv[6]);
            const long step = argc > 7 ? std::atol(argv[7]) : 1;
            for (long k = 0; k < count; ++k) {
                const long pad = first + k * step;
                const BurstResult r = runSmallFftBurst(plans[pi], kLowRateFloor, esn0, seed, 3, pad);
                std::printf("pad %ld: %s acq %llu dropped %llu cut %llu\n", pad, (r.acq == 1 && r.unconfirmed == 0 && r.frames == r.sent_frames) ? "found" : "MISSED",
                            static_cast<unsigned long long>(r.acq), static_cast<unsigned long long>(r.unconfirmed), static_cast<unsigned long long>(r.frames));
            }
            return 0;
        }
        if (argc >= 4 && std::string(argv[1]) == "--burst") {
            // --burst <plan 0 FFT 64, 1 FFT 128, 2 SSB> <first burst> [count [Es/N0 dB [frames]]]: the 14r burst, one number a line.
            const OFDMParams plans[3] = { smallFftParams(64, 12000, 8), smallFftParams(128, 24000, 16), ssbOfdm() };
            const int pi = std::atoi(argv[2]);
            if (pi < 0 || pi > 2) { std::printf("plan must be 0, 1 or 2\n"); return 2; }
            const uint32_t first = static_cast<uint32_t>(std::atoi(argv[3]));
            const uint32_t count = argc > 4 ? static_cast<uint32_t>(std::atoi(argv[4])) : 1u;
            const double esn0 = argc > 5 ? std::atof(argv[5]) : kLoss1.lowrate_bpsk_14;
            const size_t frames = argc > 6 ? static_cast<size_t>(std::atoi(argv[6])) : 5u;
            for (uint32_t s = first; s < first + count; ++s) {
                const BurstResult r = runSmallFftBurst(plans[pi], kLowRateFloor, esn0, s, frames);
                std::printf("burst %u at %.2f dB: %llu acquisitions, %llu locks lost, %llu provisional locks dropped, %llu of %zu frames cut, %llu frames without a PLS, %llu stall drops, %llu estimator resets, %llu look-back relocks\n",
                            static_cast<unsigned>(s), esn0, static_cast<unsigned long long>(r.acq), static_cast<unsigned long long>(r.lost),
                            static_cast<unsigned long long>(r.unconfirmed), static_cast<unsigned long long>(r.frames), r.sent_frames,
                            static_cast<unsigned long long>(r.pls_failed), static_cast<unsigned long long>(r.stall),
                            static_cast<unsigned long long>(r.resets), static_cast<unsigned long long>(r.lookback));
            }
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--smallfft") { testPreambleCheckSmallFft(); testSmallFftAcquisition(); testFirstFramePls(); testStartSweep(); testLockLatency(); testCheckScanExact(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 5 && std::string(argv[1]) == "--slip") {
            const std::vector<ModeCase> modes = modeCases();
            const ModeCase& fm = modes[2];
            const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), fm.mode, fm.mode);
            const SlipRun r = slipRun(cfg, std::atol(argv[2]), std::atof(argv[3]), static_cast<uint32_t>(std::atoi(argv[4])), 4800);
            std::printf("slip %s: %zu frames failed (cadence %zu), acq %zu, lost %zu, tail %zu/%zu, %zu corrupt\n", argv[2], r.failed,
                        r.cadence, r.acq, r.lost, r.tail_ok, r.tail_n, r.corrupt);
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--slips") {
            const std::vector<ModeCase> modes = modeCases();
            testSamplesDropped(modes);
            testSlipRecovery(modes);
            std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
            return g_failures == 0 ? 0 : 1;
        }
        if (argc >= 3 && std::string(argv[1]) == "--failcost") { measureFailedFrameCost(std::atoi(argv[2]), argc > 3 ? std::atoi(argv[3]) : 20); return 0; }
        if (argc == 2 && std::string(argv[1]) == "--newtiming") { testNewTimingAfterPause(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 2 && std::string(argv[1]) == "--fastsearch") { testCheckScanExact(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 2 && std::string(argv[1]) == "--pchecktime") { measurePreambleCheckTime(); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--pcheck") { measurePreambleCheck(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 400); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--driftzero") {
            measureDriftZero(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 40,
                             argc > 3 ? static_cast<uint32_t>(std::atoi(argv[3])) : 6u);
            return 0;
        }
        if (argc >= 2 && std::string(argv[1]) == "--driftrate") {
            measureDriftRate(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 30,
                             argc > 3 ? static_cast<uint32_t>(std::atoi(argv[3])) : 3u);
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--handover") { testHandover(); testSteppedFrame(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 3 && std::string(argv[1]) == "--widemeasure") { measureWide(std::atoi(argv[2])); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--guards") { testGuards(); testGuardsGarbage(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 200u); testGuardsScale(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 2 && std::string(argv[1]) == "--payloadknown") { testPayloadKnownFalse(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 2 && std::string(argv[1]) == "--big") { testBigConfigs(); return g_failures == 0 ? 0 : 1; }
        if (argc != 1) { std::fprintf(stderr, "usage: carrier_link_test [--losspoints|--big|--wide]\n"); return 2; }
        const auto t0 = std::chrono::steady_clock::now();
        const std::vector<ModeCase> modes = modeCases();
        for (const ModeCase& m : modes) {
            if (m.mode == 255 || !linkMode(m.mode)) { std::printf("mode table lacks %s\n", m.name); return 2; }
        }
        testClean();
        testImpairments(modes);
        testNoiseAllModes(modes);
        testChunking(modes);
        testSignalRemoved(modes);
        testSamplesDropped(modes);
        testSlipRecovery(modes);
        testBigConfigs();
        testPayloadKnownFalse();
        testTxRestart(modes);
        testNewTimingAfterPause();
        testModeChange();
        testControls(modes);
        testNoise();
        testManyPackets(modes);
        testWide();
        testFalseLockGate(6);
        testGuards();
        testGuardsGarbage(200);
        testGuardsScale();
        std::printf("stall drops and estimator resets over the healthy links above: %llu\n", static_cast<unsigned long long>(g_guard_events));
        check(g_guard_events == 0, "the stall watchdog and the estimator check never acted on a healthy link in this run");
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::printf("\ncarrier_link_test: %d checks, %d failed, %.1f s\n", g_checks, g_failures, secs);
        return g_failures == 0 ? 0 : 1;
    } catch (const std::exception& e) {
        std::printf("EXCEPTION: %s\n", e.what());
        return 2;
    }
}
