/**
 * @file carrier_link_test_common.hpp
 * @brief CarrierTx -> impairments -> CarrierRx: the gate of the receive side
 *        of carrier_link.hpp, on the stream air interface.
 *
 *  Numbered as the sections print them, each with its name for --run. "Floor
 *  mode" is the most robust declared mode; mode 48 is LowRate BPSK 1/4. A
 *  <plan> in a name is fft64, fft128, or ssb: one section for each.
 *
 *  carrier_link_basic_test
 *  1. clean: clean loopback on the default plan (FFT 256 / 48 kHz) and a
 *     notched two-run plan (FFT 512), four modes: every packet comes back, in
 *     order, one acquisition, every codeword good.
 *  2. impairments: QPSK 1/2 with noise at its kLoss1 figure (1 % codeword
 *     loss) plus 3 dB: fractional delay at every tenth of a sample, +-100 ppm
 *     clock offset with AFC off and on, carrier offsets of 0.5, 5, and 20 Hz.
 *     At least 200 frames, no failed codeword, every packet back, one
 *     acquisition, no lock loss.
 *  3. noise_modes: the same gate for each of the four modes, delay 0.3 sample.
 *  4. chunking: one call and random chunk sizes (1 sample to several frames)
 *     give identical results, with AFC off and on.
 *  10. controls: max_frames, dropLock(), reset(), and a push past the
 *      receiver's buffer (reported as samples lost).
 *  11. many_packets: many packets of 4 to 6 bytes in one frame, four modes on
 *      both plans: each comes back once, in order per stream, with its bytes.
 *
 *  carrier_link_recovery_test
 *  5. signal_removed: 1 s of silence: dropped as SignalGone once,
 *     re-acquired, only the packets around the gap lost.
 *  6. samples_dropped: 37 samples dropped. Without notice the next preamble
 *     moves the window and the lock holds; with notifySamplesLost() the lock
 *     is dropped and made again, and no codeword fails.
 *  7. tx_restart: the transmitter restarts while the receiver stays on the
 *     air (by the clock with and without a pause, the clock stepped back,
 *     markDiscontinuity()): at most one lock loss, no packet pushed after the
 *     restart lost.
 *  9. mode_change: two setMode() changes mid-stream: the receiver loses the
 *     lock and tunes in once for each; packets are lost only around a change.
 *  12. slip_recovery: unreported drops of 60 to 500 samples and a repeat of
 *      150, on three floor modes: at most one lock loss, and every packet from
 *      two preamble intervals after the slip on arrives.
 *  13. big_configs: FFT 4096 at 48 kHz and FFT 8192 at 96 kHz decode; plans
 *      that cannot run are refused with a sentence that says what to change.
 *
 *  carrier_link_acquire_test
 *  8. noise: 60 s of pure noise gives no packet.
 *  14a. wide_validation: what cfo_acquisition_range_hz accepts and refuses.
 *  14g. wide_search_range: searchRangeHz() follows state().
 *  14b. wide_lock: SSB plan (77 carriers, FFT 256 at 8 kHz), offsets across
 *       +-10 subcarriers in both signs with fractional delays.
 *  14c. wide_outside: offsets past the range deliver no wrong data.
 *  14d. wide_drift: the offset ramps after the lock.
 *  14p. drift_rate: the drift-rate follower, and no loss by it without drift.
 *  14q. pcheck_small_fft: the threshold of the periodic preamble check across
 *       FFT sizes.
 *  14r. small_fft_acq_<plan>: acquisition at FFT 64 and 128 and on the SSB plan.
 *  14r2. first_frame_pls: the first codeword after a lock comes out.
 *  14r3. start_sweep: the burst's start slid against the search windows.
 *  14u. lock_latency: the lock stands soon after the preamble ends.
 *  14x. window_tracking_<plan>_a, _b: the window delay through timing steps and a two-ray
 *       channel.
 *  14v. acq_grid_<plan>: plans, carrier offsets, and levels: what must lock and what
 *       must not.
 *  14v2. accept_edge: 0.1 subcarrier inside and outside the accept limit.
 *  14s. check_scan_exact: the preamble check's pruned scan against the exact
 *       statistic at every start.
 *  14e. wide_zero_offset: with no offset, the wide range gives what range 0
 *       gives.
 *  14f. wide_noise: 120 s of noise, with and without a range, gives no packet.
 *  14w. false_lock_gate_<plan>: noise and payload with no preamble are never
 *       acquired.
 *  payload_known_false_<plan>: payload windows that the preamble search once
 *       confirmed, and its stage A count on payload against noise.
 *
 *  carrier_link_frontend_test
 *  14h. frontend_retuned: a front end takes over the offset
 *       (frontEndRetuned).
 *  14i. drift_frontend: a ramp with a front end that reports retunes.
 *  14k. retune_window: how far back frontEndRetuned reaches.
 *  14l. undo_history: the lock dropped after a front-end retune.
 *  14n. drift_limit: a ramp past the limit drops the lock.
 *  14j. handover_8k, handover_16k, handover_16k_shift: the handover through a
 *       real RxChannelizer.
 *  14y. far_end_*: a far end whose preamble has another number of long symbols
 *       is reported; a matching one, noise, and payload report nothing.
 *  14o. guards: samples that are not numbers or are absurdly large.
 *  14o2. guards_garbage: short bursts damaged at random, 200 times.
 *  14o3. guards_scale: the result does not depend on the input's scale.
 *
 *  Every run also checks that the stall watchdog and the estimator reset never
 *  acted on a healthy link. Each program lists its sections with --sections and
 *  runs some of them with --run. Its other flags are measurements, not part of
 *  the gate.
 */

#pragma once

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

namespace cltest {

inline int g_failures = 0;
inline int g_checks   = 0;
// Stall drops and estimator resets over every healthy link the tests run
// (finish() and the small-FFT bursts add to it): none may happen.
inline uint64_t g_guard_events = 0;
inline void check(bool ok, const std::string& what) {
    ++g_checks;
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

inline constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// Configurations and modes
// ---------------------------------------------------------------------------

inline int findMode(Modulation m, FECRate r, uint8_t repeat, bool lowrate = false) {
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const LinkMode* lm = linkMode(static_cast<uint8_t>(i));
        if (lm && lm->mod == m && lm->rate == r && lm->repeat == repeat &&
            (i >= kLinkModeLowRateFrom) == lowrate)
            return static_cast<int>(i);
    }
    return -1;
}

struct ModeCase { const char* name; uint8_t mode; double loss1_db; };

// Es/N0 per cell (dB) that the gates take as each mode's 1 % codeword-loss
// point on the default plan: items 2 and 3 run at these plus 3 dB, and the
// wide-offset gates are tuned to them. `carrier_link_basic_test --ofdmloss`
// measures the points of the receiver as it is.
struct LossPoints { double qpsk_half, qam64_23, bpsk_half_x4, lowrate_bpsk_14; };
inline constexpr LossPoints kLoss1 = { 2.38, 14.93, -6.30, -4.37 };

inline std::vector<ModeCase> modeCases() {
    return {
        {"QPSK 1/2",        static_cast<uint8_t>(findMode(Modulation::QPSK,  FECRate::Rate_1_2, 1)), kLoss1.qpsk_half},
        {"64-QAM 2/3",      static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_2_3, 1)), kLoss1.qam64_23},
        {"BPSK 1/2 x4",     static_cast<uint8_t>(findMode(Modulation::BPSK,  FECRate::Rate_1_2, 4)), kLoss1.bpsk_half_x4},
        {"LowRate BPSK 1/4", static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_4, 1, true)), kLoss1.lowrate_bpsk_14},
    };
}

inline CarrierRun run(int first, size_t count) {
    CarrierRun r; r.first_freq = first; r.count = count; return r;
}

inline OFDMParams defaultOfdm() {
    OFDMParams p;
    p.fft_size    = 256;
    p.sample_rate = 48000;
    return p;
}

// The notched plan of tests/run_alloc_test.cpp: SCA1 + SCA2 around a gap,
// FFT 512 at 48 kHz, runs [-200, -88] and [88, 200].
inline OFDMParams notchedOfdm() {
    OFDMParams p;
    p.fft_size      = 512;
    p.sample_rate   = 48000;
    p.cp_samples    = 64;
    p.explicit_runs = {run(-200, 113), run(88, 113)};
    return p;
}

/** The carrier sending `tx_mode`, with the modes of `declared` in the order
 *  given; `declared` empty: `tx_mode` alone. Exits on a refusal. */
inline CarrierLinkConfig makeCfg(const OFDMParams& o, uint8_t tx_mode, std::vector<uint8_t> declared = {}) {
    CarrierModes m;
    m.declared = declared.empty() ? std::vector<uint8_t>{tx_mode} : std::move(declared);
    try {
        CarrierLinkConfig c = makeCarrierLinkConfig(o, m);
        c.tx_mode = tx_mode;
        const std::string why = validateCarrierLinkConfig(c);
        if (why.empty()) return c;
        std::printf("config refused: %s\n", why.c_str());
    } catch (const std::invalid_argument& e) {
        std::printf("config refused: %s\n", e.what());
    }
    std::exit(2);
}

/** Declares the robust mode, the transmit mode, and the floor mode when given,
 *  each once. */
inline CarrierLinkConfig makeCfg(const OFDMParams& o, uint8_t robust_mode, uint8_t tx_mode, int floor_mode = -1) {
    std::vector<uint8_t> declared{robust_mode};
    if (tx_mode != robust_mode) declared.push_back(tx_mode);
    if (floor_mode >= 0 && floor_mode != robust_mode && floor_mode != tx_mode)
        declared.push_back(static_cast<uint8_t>(floor_mode));
    return makeCfg(o, tx_mode, std::move(declared));
}

inline double frameSeconds(const CarrierLinkConfig& cfg) {
    return static_cast<double>(carrierFrameSamples(cfg)) / cfg.ofdm.sample_rate;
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

inline uint32_t idOf(const LinkPacket& p) {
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

inline Delivered collect(CarrierRx& rx, const std::vector<LinkPacket>& sent) {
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

inline double blackmanHarris(double u) {
    if (u <= 0.0 || u >= 1.0) return 0.0;
    return 0.35875 - 0.48829 * std::cos(2 * kPi * u) +
           0.14128 * std::cos(4 * kPi * u) - 0.01168 * std::cos(6 * kPi * u);
}

// y[i] = x(i - d): fractional delay of d samples, 193-tap windowed sinc.
inline ComplexBuf fracDelay(const ComplexBuf& x, double d) {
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

inline void rotateCarrier(ComplexBuf& x, double hz, double fs) {
    if (hz == 0.0) return;
    for (size_t n = 0; n < x.size(); ++n) {
        const double a = std::fmod(2.0 * kPi * hz * static_cast<double>(n) / fs, 2.0 * kPi);
        x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
    }
}

inline void addNoise(ComplexBuf& x, double sigma2, uint32_t seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> nd(0.0, std::sqrt(sigma2 / 2.0));
    for (auto& s : x) s += ComplexSample(static_cast<float>(nd(rng)), static_cast<float>(nd(rng)));
}

inline double meanPower(const ComplexBuf& x) {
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
inline double sigma2For(const CarrierLinkConfig& cfg, double esn0_db) {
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

/** Queue bytes that no frame of the current mode can use up. */
inline size_t fillBytes(const CarrierTx& tx) {
    const double frame = carrierNetBitrate(tx.config(), tx.mode()) * frameSeconds(tx.config()) / 8.0;
    return 2 * std::max(static_cast<size_t>(frame), tx.framePayloadBytes()) + 256;
}

/** One frame with the queue kept filled. */
inline void emitFull(CarrierTx& tx, Packets& pk, Sig& s) {
    pk.topUp(tx, fillBytes(tx));
    if (tx.nextFrameHasPreamble()) ++s.preambles;
    tx.emitFrame(s.x);
    ++s.frames;
}

/** `nframes` frames, keeping the queue full. */
inline Sig transmit(CarrierTx& tx, Packets& pk, size_t nframes) {
    Sig s;
    for (size_t f = 0; f < nframes; ++f) emitFull(tx, pk, s);
    return s;
}

/** Frames with nothing new pushed, until every packet queued is on the air,
 *  and `tail` more. Codewords run across frames, and a robust mode's leave the
 *  interleaver frames after they went in: a test that ends its signal calls
 *  this, so that every packet sent can come back. */
inline void drain(CarrierTx& tx, Sig& s, size_t tail = 3) {
    size_t more = tail;
    for (size_t guard = 0; guard < 100000; ++guard) {
        if (tx.queuedBytes() == 0 && tx.framesUntilSent() == 0) {
            if (more == 0) return;
            --more;
        }
        if (tx.nextFrameHasPreamble()) ++s.preambles;
        tx.emitFrame(s.x);
        ++s.frames;
    }
    check(false, "the transmitter never finished its queue");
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

inline void feedChunks(CarrierRx& rx, const ComplexBuf& x, size_t chunk) {
    for (size_t i = 0; i < x.size(); i += chunk)
        rx.process(x.data() + i, std::min(chunk, x.size() - i));
}

inline RxOut finish(CarrierRx& rx, const std::vector<LinkPacket>& sent) {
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

/** Codewords of a frame that were decoded and rejected, or never came. A
 *  codeword runs across frames, so a frame may complete none. */
inline uint32_t badCodewords(const CarrierRxFrame& f) { return f.stream.failed + f.stream.lost; }

inline size_t badCodewords(const std::vector<CarrierRxFrame>& v) {
    size_t n = 0;
    for (const CarrierRxFrame& f : v) n += badCodewords(f);
    return n;
}

/** True when a frame completed codewords and every one of them decoded. */
inline bool frameGood(const CarrierRxFrame& f) { return f.stream.completed > 0 && f.stream.decoded == f.stream.completed; }

/** True when the ids delivered are 0, 1, 2, ... and there are `sent` of them. */
inline bool allBack(const Delivered& d, size_t sent) {
    if (d.ids.size() != sent || d.corrupt != 0) return false;
    for (size_t i = 0; i < d.ids.size(); ++i)
        if (d.ids[i] != i) return false;
    return true;
}

// ---------------------------------------------------------------------------
// 14. Wide carrier-offset acquisition (SSB plan)
// ---------------------------------------------------------------------------

// A 2.4 kHz carrier at 31.25 Hz spacing (FFT 256 at 8 kHz): 77 carriers, 19
// short-block comb tones. The SSB case.
inline OFDMParams ssbOfdm() {
    OFDMParams p;
    p.fft_size    = 256;
    p.sample_rate = 8000;
    p.explicit_runs = {run(-38, 77)};
    return p;
}

inline constexpr double kSsbSpacingHz = 8000.0 / 256.0;
// The most robust mode a carrier here can transmit: LowRate BPSK 1/4. A plan
// built with it as the floor mode gets the preamble length the rule sets.
inline constexpr int kLowRateFloor = static_cast<int>(kLinkModeLowRateFrom);
inline constexpr double kSsbRangeHz   = 10.0 * kSsbSpacingHz;   // +/-10 subcarriers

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
inline WideTrial wideTrial(const CarrierLinkConfig& cfg, double off_hz, double delay, double esn0_db,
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
        if (badCodewords(o.frames[i]) > 0) {
            r.first_fail_s = (static_cast<double>(i) + 1.0) * r.frame_s;
            for (size_t j = i + 1; j < o.frames.size(); ++j) {
                ++r.cut_after_fail;
                if (frameGood(o.frames[j])) ++r.good_after_fail;
            }
            break;
        }
    return r;
}

/** ssbOfdm() at QPSK 1/2 with the acquisition range `range_hz`. */
inline CarrierLinkConfig ssbConfig(double range_hz) {
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig c = makeCfg(ssbOfdm(), q, q);
    c.cfo_acquisition_range_hz = range_hz;
    const std::string why = validateCarrierLinkConfig(c);
    if (!why.empty()) { std::printf("SSB config refused: %s\n", why.c_str()); std::exit(2); }
    return c;
}

inline OFDMParams smallFftParams(uint32_t fft, uint32_t rate, uint32_t cp) {
    OFDMParams o; o.fft_size = static_cast<uint16_t>(fft); o.sample_rate = rate;
    o.cp_samples = static_cast<uint16_t>(cp);
    return o;
}

// `--searchcpu`: CPU of one PreambleSearch::search per window against the real
// time the window advances (windowSamples() - windowOverlap()), one thread,
// with a preamble in the window and on noise alone, at 10 dB.
inline double threadCpuSeconds() {
#ifdef _WIN32
    FILETIME c, e, k, u;
    if (!GetThreadTimes(GetCurrentThread(), &c, &e, &k, &u)) return 0.0;
    const auto v = [](const FILETIME& f) { return static_cast<double>((static_cast<unsigned long long>(f.dwHighDateTime) << 32) | f.dwLowDateTime) * 1e-7; };
    return v(k) + v(u);
#else
    return static_cast<double>(std::clock()) / CLOCKS_PER_SEC;
#endif
}

// ---------------------------------------------------------------------------
// Sections of a program's default run. Every section takes its own seeds, so
// any of them may run alone or beside the others. A new row must also be named
// in a registered entry (the registration check fails otherwise).
// ---------------------------------------------------------------------------

using Modes = std::vector<ModeCase>;
struct Section { const char* name; bool wide; void (*run)(const Modes&); };

inline void runSection(const Section& s, const Modes& modes) {
    const auto t0 = std::chrono::steady_clock::now();
    const int checks = g_checks;
    s.run(modes);
    std::printf("  [section %s: %d checks, %.1f s]\n", s.name, g_checks - checks,
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    std::fflush(stdout);
}

inline std::vector<std::string> splitNames(const char* list) {
    std::vector<std::string> out(1);
    for (const char* c = list; *c; ++c) {
        if (*c == ',') out.emplace_back();
        else out.back() += *c;
    }
    return out;
}

inline const Section* findSection(const Section* table, size_t count, const std::string& name) {
    for (size_t i = 0; i < count; ++i)
        if (name == table[i].name) return &table[i];
    return nullptr;
}

// The arguments every program takes, then its default run. `extra` lists the
// program's own flags for the usage line.
inline int runProgram(int argc, char** argv, const char* program, const char* extra,
                      const Section* table, size_t count) {
    if (argc == 2 && std::string(argv[1]) == "--sections") {
        for (size_t i = 0; i < count; ++i) std::printf("%s\n", table[i].name);
        return 0;
    }
    if (argc == 2 && std::string(argv[1]) == "--wide") {
        const Modes modes = modeCases();
        bool any = false;
        for (size_t i = 0; i < count; ++i)
            if (table[i].wide) { any = true; runSection(table[i], modes); }
        if (!any) { std::fprintf(stderr, "%s has no wide section\n", program); return 2; }
        std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
        return g_failures == 0 ? 0 : 1;
    }
        const bool picked = argc == 3 && std::string(argv[1]) == "--run";
        if (argc != 1 && !picked) { std::fprintf(stderr, "usage: %s [--sections|--run <name,...>|--wide%s]\n", program, extra); return 2; }
        std::vector<const Section*> run;
        if (picked) {
            for (const std::string& n : splitNames(argv[2])) {
                const Section* s = findSection(table, count, n);
                if (!s) { std::fprintf(stderr, "no section named %s\n", n.c_str()); return 2; }
                run.push_back(s);
            }
        } else {
            for (size_t i = 0; i < count; ++i) run.push_back(&table[i]);
        }
        const auto t0 = std::chrono::steady_clock::now();
        const std::vector<ModeCase> modes = modeCases();
        for (const ModeCase& m : modes) {
            if (m.mode == 255 || !linkMode(m.mode)) { std::printf("mode table lacks %s\n", m.name); return 2; }
        }
        for (const Section* s : run) runSection(*s, modes);
        std::printf("stall drops and estimator resets over the healthy links above: %llu\n", static_cast<unsigned long long>(g_guard_events));
        check(g_guard_events == 0, "the stall watchdog and the estimator check never acted on a healthy link in this run");
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::printf("\n%s: %d checks, %d failed, %.1f s\n", program, g_checks, g_failures, secs);
        return g_failures == 0 ? 0 : 1;
}

} // namespace cltest
