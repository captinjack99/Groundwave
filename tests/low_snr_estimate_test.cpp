// Pooled per-frame channel estimate at low SNR (OFDMDemodulator::poolFrame),
// through CarrierTx and CarrierRx.
//
// Bursts of 12 frames, a preamble every second frame, mode 48 unless stated,
// a carrier offset of 0.45 subcarrier, white noise at a given Es/N0 per data
// cell; the same burst and noise go through the receiver with the pooled
// estimate on and off. "Genie" cells put the frame and preamble positions and
// the carrier offset in exactly (a receiver built from the public demodulator
// and decoder in the configuration CarrierRx builds), which isolates the
// estimator from acquisition.
//
//   low_snr_estimate_test                       the checks
//   low_snr_estimate_test check-off             the same checks with the pooled arm switched off
//                                               (some must fail: it shows the gates can)
//   low_snr_estimate_test sweep <plan> [bursts]  codeword loss against Es/N0, -5.0 to -3.0 dB in 0.25 dB steps, pooling off and
//                                               default, and the Es/N0 at which each reaches 1 % loss
//   low_snr_estimate_test stats <plan> <esn0> <bursts> <threshold_db> [mode] [batch] [frames] [every] [step_samples] [mid]
//                                               why poolFrame() refuses frames, with value/limit quantiles
//   low_snr_estimate_test real  <plan> <esn0> <bursts> <threshold_db> [mode] [batch] [frames] [every]
//   low_snr_estimate_test genie <plan> <esn0> <bursts> <threshold_db> [mode] [batch] [frames] [every]
//
// plans: 0 FFT 64 CP 8 at 12 kHz, 1 FFT 128 CP 16 at 24 kHz, 2 SSB FFT 256 at
// 8 kHz, 3 FFT 256 at 48 kHz (default numerology), 4 FFT 2048 CP 256 at 48 kHz,
// 5 FFT 8192 CP 1024 at 96 kHz. threshold_db -1000 = no
// pooling.
#include "carrier_link.hpp"
#include "link_frame.hpp"
#include "ofdm.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <random>
#include <string>
#include <vector>
#if defined(_MSC_VER)
#include <malloc.h>   // _aligned_malloc, _aligned_free
#endif

using namespace gw;

// Allocation counter for the capture-path check: counts calls to the global
// allocation functions while armed. The whole family is replaced (plain,
// array, nothrow, and over-aligned, with every matching delete), so each block
// is counted and each block is released by the function that matches the one
// that made it. Replacing only the throwing plain forms left the nothrow new
// of std::stable_sort's temporary buffer to the system allocator while the
// replaced delete freed it with free(), a mismatch the address sanitizer
// reports, and left those allocations out of the count.
static std::atomic<bool> g_count_allocs{false};
static std::atomic<long> g_allocs{0};
namespace {
void countAlloc() {
    if (g_count_allocs.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
}
void* rawAlloc(std::size_t n) noexcept {
    countAlloc();
    return std::malloc(n ? n : 1);
}
void* rawAlignedAlloc(std::size_t n, std::size_t align) noexcept {
    countAlloc();
    if (align < sizeof(void*)) align = sizeof(void*);
#if defined(_MSC_VER)
    return _aligned_malloc(n ? n : 1, align);
#else
    // aligned_alloc wants a size that is a multiple of the alignment
    return std::aligned_alloc(align, ((n ? n : 1) + align - 1) / align * align);
#endif
}
void rawFree(void* p) noexcept { std::free(p); }
void rawAlignedFree(void* p) noexcept {
#if defined(_MSC_VER)
    _aligned_free(p);
#else
    std::free(p);
#endif
}
void* orThrow(void* p) {
    if (!p) throw std::bad_alloc();
    return p;
}
} // namespace
void* operator new(std::size_t n) { return orThrow(rawAlloc(n)); }
void* operator new[](std::size_t n) { return orThrow(rawAlloc(n)); }
void* operator new(std::size_t n, const std::nothrow_t&) noexcept { return rawAlloc(n); }
void* operator new[](std::size_t n, const std::nothrow_t&) noexcept { return rawAlloc(n); }
void* operator new(std::size_t n, std::align_val_t a) { return orThrow(rawAlignedAlloc(n, static_cast<std::size_t>(a))); }
void* operator new[](std::size_t n, std::align_val_t a) { return orThrow(rawAlignedAlloc(n, static_cast<std::size_t>(a))); }
void* operator new(std::size_t n, std::align_val_t a, const std::nothrow_t&) noexcept {
    return rawAlignedAlloc(n, static_cast<std::size_t>(a));
}
void* operator new[](std::size_t n, std::align_val_t a, const std::nothrow_t&) noexcept {
    return rawAlignedAlloc(n, static_cast<std::size_t>(a));
}
void operator delete(void* p) noexcept { rawFree(p); }
void operator delete[](void* p) noexcept { rawFree(p); }
void operator delete(void* p, std::size_t) noexcept { rawFree(p); }
void operator delete[](void* p, std::size_t) noexcept { rawFree(p); }
void operator delete(void* p, const std::nothrow_t&) noexcept { rawFree(p); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { rawFree(p); }
void operator delete(void* p, std::align_val_t) noexcept { rawAlignedFree(p); }
void operator delete[](void* p, std::align_val_t) noexcept { rawAlignedFree(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { rawAlignedFree(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { rawAlignedFree(p); }
void operator delete(void* p, std::align_val_t, const std::nothrow_t&) noexcept { rawAlignedFree(p); }
void operator delete[](void* p, std::align_val_t, const std::nothrow_t&) noexcept { rawAlignedFree(p); }

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr float kOff = -1000.f;   // threshold that turns pooling off

CarrierRun run(int first, size_t count) { CarrierRun r; r.first_freq = first; r.count = count; return r; }

OFDMParams smallFft(uint32_t fft, uint32_t rate, uint32_t cp) {
    OFDMParams o;
    o.fft_size = static_cast<uint16_t>(fft);
    o.sample_rate = rate;
    o.cp_samples = static_cast<uint16_t>(cp);
    return o;
}

OFDMParams planParams(int plan) {
    switch (plan) {
    case 0: return smallFft(64, 12000, 8);
    case 1: return smallFft(128, 24000, 16);
    case 2: {
        OFDMParams p; p.fft_size = 256; p.sample_rate = 8000; p.explicit_runs = {run(-38, 77)};
        return p;
    }
    case 4: return smallFft(2048, 48000, 256);
    case 5: return smallFft(8192, 96000, 1024);
    default: return smallFft(256, 48000, 0);
    }
}

const char* planName(int plan) {
    static const char* n[] = {"FFT 64 CP 8 12k", "FFT 128 CP 16 24k", "SSB FFT 256 8k", "FFT 256 48k",
                                  "FFT 2048 CP 256 48k", "FFT 8192 CP 1024 96k"};
    return n[std::clamp(plan, 0, 5)];
}

CarrierLinkConfig makeCfg(const OFDMParams& o, uint8_t mode, uint8_t floor_mode, uint32_t every) {
    CarrierLinkConfig c = makeCarrierLinkConfig(o, floor_mode, 0.100, 0.0, static_cast<int>(floor_mode));
    c.tx_mode = mode;
    c.preamble_every_frames = every;
    const std::string why = validateCarrierLinkConfig(c);
    if (!why.empty()) { std::printf("config refused: %s\n", why.c_str()); std::exit(2); }
    return c;
}

// Two independent standard normal draws (Box-Muller) from the 32-bit outputs
// of a std::mt19937. The engine is specified exactly by the standard; the
// library's normal_distribution is not, and the order in which a call's
// arguments are evaluated is not either, so noise drawn with them differs
// between compilers. Here the order is written out and the noise is the same
// on every platform.
void gaussPair(std::mt19937& rng, double& g0, double& g1) {
    const double u1 = (static_cast<double>(rng()) + 1.0) / 4294967297.0;   // (0, 1)
    const double u2 = static_cast<double>(rng()) / 4294967296.0;           // [0, 1)
    const double r = std::sqrt(-2.0 * std::log(u1));
    g0 = r * std::cos(2.0 * kPi * u2);
    g1 = r * std::sin(2.0 * kPi * u2);
}

struct Packets {
    size_t n = 0;
    std::mt19937 rng;
    explicit Packets(uint32_t seed) : rng(seed) {}
    void topUp(CarrierTx& tx, size_t bytes) {
        const size_t maxlen = std::max<size_t>(16, std::min<size_t>(200, tx.framePayloadBytes()));
        while (tx.queuedBytes() < bytes) {
            const uint8_t stream = static_cast<uint8_t>(rng() % 7);
            const size_t len = 8 + rng() % (maxlen - 7);
            std::vector<uint8_t> d(len);
            for (auto& b : d) b = static_cast<uint8_t>(rng());
            const uint32_t id = static_cast<uint32_t>(n++);
            std::memcpy(d.data(), &id, 4);
            if (!tx.push(stream, d.data(), d.size())) { std::printf("push refused\n"); std::exit(2); }
        }
    }
};

void rotate(ComplexBuf& x, double hz, double fs) {
    if (hz == 0.0) return;
    for (size_t n = 0; n < x.size(); ++n) {
        const double a = std::fmod(2.0 * kPi * hz * static_cast<double>(n) / fs, 2.0 * kPi);
        x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
    }
}

// Noise variance per complex sample for an Es/N0 per data cell: the data
// cells' power after the transmitter's scaling, spread over the FFT.
double sigma2For(const CarrierLinkConfig& cfg, double esn0_db) {
    const SubcarrierAllocation a = computeAllocation(cfg.ofdm);
    const double g = std::pow(10.0, cfg.ofdm.pilot_boost_db / 10.0);
    const double carriers = static_cast<double>(a.dataCount()) + g * static_cast<double>(a.pilotCount());
    const double ds = static_cast<double>(levelScales(cfg.ofdm, a).data);
    const double n = static_cast<double>(cfg.ofdm.fft_size);
    const double data_power = ds * ds * carriers / (n * n);
    return data_power * n / (carriers * std::pow(10.0, esn0_db / 10.0));
}

struct Tally {
    uint64_t sent = 0, ok = 0, frames = 0, pls_fail = 0;
    double snr_sum = 0.0;      // the receiver's preamble SNR reading, dB, over reported frames
    double evm_lin = 0.0;      // equalized-cell error power of accepted codewords, summed linear
    uint64_t snr_n = 0, evm_n = 0;
    double snr_db() const { return snr_n ? snr_sum / static_cast<double>(snr_n) : 0.0; }
    double evm_db() const { return evm_n ? 10.0 * std::log10(evm_lin / static_cast<double>(evm_n)) : 0.0; }
    double loss_pct() const { return sent ? 100.0 * static_cast<double>(sent - ok) / static_cast<double>(sent) : 0.0; }
};

struct Burst {
    ComplexBuf clean;
    std::vector<size_t> fstart;
    std::vector<bool> fpre;
};

struct Setup {
    CarrierLinkConfig cfg;
    size_t pre_len = 0, K = 0, sym = 0, cp = 0, N = 0, short_total = 0, S = 0, frame_len = 0, Nd = 0;
    LinkFrameGeometry g;
    double fs = 0, spacing = 0, sigma2 = 0;
};

Setup makeSetup(int plan, uint8_t mode, double esn0, uint32_t every, float thr) {
    Setup u;
    u.cfg = makeCfg(planParams(plan), mode, 48, every);
    u.cfg.pooled_estimate_threshold_db = thr;
    u.pre_len = carrierPreambleSamples(u.cfg);
    u.K = u.cfg.frame.preamble_long_syms;
    u.sym = u.cfg.ofdm.symbolLength();
    u.cp = u.cfg.ofdm.cpLength();
    u.N = u.cfg.ofdm.fft_size;
    u.short_total = u.pre_len - u.K * u.sym;
    u.S = u.cfg.frame.symbols_per_frame;
    u.frame_len = carrierFrameSamples(u.cfg);
    u.Nd = computeAllocation(u.cfg.ofdm).dataCount();
    u.g = linkFrameGeometry(u.cfg.frame, mode);
    u.fs = static_cast<double>(u.cfg.ofdm.sample_rate);
    u.spacing = u.fs / static_cast<double>(u.N);
    u.sigma2 = sigma2For(u.cfg, esn0);
    return u;
}

// One burst: the clean transmit stream, the noise, and the carrier offset.
void makeBurst(const Setup& u, uint32_t seed, size_t frames, double off_sc, Burst& bu,
               ComplexBuf& noise, double& off_hz) {
    CarrierTx tx(u.cfg);
    Packets pk(0x9F000000u + seed);
    const size_t pad = 37 + (seed * 2654435761u) % (3 * u.sym);
    bu.clean.assign(pad, ComplexSample(0.f, 0.f));
    bu.fstart.clear();
    bu.fpre.clear();
    for (size_t f = 0; f < frames; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        const size_t before = bu.clean.size();
        tx.emitFrame(bu.clean);
        const size_t len = bu.clean.size() - before;
        bu.fstart.push_back(before);
        if (len == u.frame_len + u.pre_len) bu.fpre.push_back(true);
        else if (len == u.frame_len) bu.fpre.push_back(false);
        else { std::printf("frame %zu has %zu samples\n", f, len); std::exit(2); }
    }
    bu.clean.resize(bu.clean.size() + u.frame_len + u.pre_len, ComplexSample(0.f, 0.f));
    noise.assign(bu.clean.size(), ComplexSample(0.f, 0.f));
    std::mt19937 rng(0x9F100000u + seed);
    const double sd = std::sqrt(u.sigma2 / 2.0);
    for (auto& s : noise) {
        double gi, gq;
        gaussPair(rng, gi, gq);
        s = ComplexSample(static_cast<float>(sd * gi), static_cast<float>(sd * gq));
    }
    off_hz = ((seed & 1u) ? -1.0 : 1.0) * off_sc * u.spacing;
}

// A direct path plus one echo whose complex gain walks per OFDM symbol: its
// amplitude is amp + drift sin(0.21 t) and its phase advances `phase` rad a
// symbol (t counts symbols from the start of the stream). All zero = no echo.
struct Chan {
    size_t delay = 0;
    float amp = 0.f, drift = 0.f, phase = 0.f;
    bool on() const { return delay > 0 && (amp != 0.f || drift != 0.f); }
};

void applyChan(ComplexBuf& x, const Chan& c, size_t sym) {
    if (!c.on()) return;
    ComplexBuf y(x.size());
    for (size_t n = 0; n < x.size(); ++n) {
        ComplexSample acc = x[n];
        if (n >= c.delay) {
            const double t = static_cast<double>(n) / static_cast<double>(sym);
            const float a = c.amp + c.drift * std::sin(0.21f * static_cast<float>(t));
            acc += std::polar(a, c.phase * static_cast<float>(t)) * x[n - c.delay];
        }
        y[n] = acc;
    }
    x = std::move(y);
}

// Through the real CarrierRx: channel, offset, noise, chunks of 2048.
Tally realCell(int plan, uint8_t mode, double esn0, size_t bursts, uint32_t batch,
               size_t frames, uint32_t every, float thr, const Chan& ch = Chan()) {
    const Setup u = makeSetup(plan, mode, esn0, every, thr);
    Tally t;
    for (size_t b = 0; b < bursts; ++b) {
        const uint32_t seed = batch * 100000u + static_cast<uint32_t>(b) + 1u;
        Burst bu; ComplexBuf noise; double off_hz = 0.0;
        makeBurst(u, seed, frames, 0.45, bu, noise, off_hz);
        ComplexBuf x = bu.clean;
        applyChan(x, ch, u.sym);
        rotate(x, off_hz, u.fs);
        for (size_t i = 0; i < x.size(); ++i) x[i] += noise[i];
        CarrierRx rx(u.cfg);
        for (size_t i = 0; i < x.size(); i += 2048) rx.process(x.data() + i, std::min<size_t>(2048, x.size() - i));
        const CarrierRxStats st = rx.stats();
        const auto fr = rx.takeFrames();
        const bool from0 = st.acquisitions == 1 && fr.size() + 1 >= frames;
        t.sent += frames * u.g.codewords;
        t.frames += frames;
        size_t got = 0;
        for (const auto& f : fr) {
            got += f.link.codewords_ok;
            t.snr_sum += static_cast<double>(f.snr_db); ++t.snr_n;
            if (std::isfinite(f.evm_db)) { t.evm_lin += std::pow(10.0, static_cast<double>(f.evm_db) / 10.0); ++t.evm_n; }
        }
        t.ok += got;
        if (from0) {
            for (size_t i = 0; i < frames && i < fr.size(); ++i) if (!fr[i].link.pls_ok) ++t.pls_fail;
        }
    }
    return t;
}

// What poolFrame() decided, summed over the frames a genie cell offered it.
// Each ratio is the value over the limit it was held against (a frame is
// refused for a cause when its ratio is above 1).
struct WorseFrame {
    uint32_t seed = 0;                 // the burst's seed (batch * 100000 + burst + 1)
    size_t frame = 0;                  // frame index in the burst
    size_t ok_pooled = 0, ok_plain = 0;
    double misfit = 0.0, step = 0.0, gap = 0.0;   // the poolFrame() figures over their limits
};

struct RefStats {
    std::vector<WorseFrame> worse;                // the first few accepted frames that decoded worse
    uint64_t tried = 0, refused = 0, c_misfit = 0, c_step = 0, c_gap = 0;
    uint64_t accepted = 0;                        // frames the pooled estimate took (the denominator of acc_worse)
    uint64_t acc_worse = 0;                       // accepted frames that decoded fewer codewords than the per-symbol path
    uint64_t cw_acc_pooled = 0, cw_acc_plain = 0;
    std::vector<double> r_misfit, r_step, r_gap;
};

// A timing step in the stream: `samples` removed (positive) or inserted
// (negative) at the start of frame 3 (or half way through it), the frame that
// follows the preamble of frame 2.
struct StepSpec {
    int samples = 0;
    bool mid = false;
};

double quantile(std::vector<double> v, double q) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, static_cast<size_t>(q * static_cast<double>(v.size())))];
}

// A receiver built from the public demodulator and decoder with the frame
// and preamble positions and the carrier offset known.
Tally genieCell(int plan, uint8_t mode, double esn0, size_t bursts, uint32_t batch,
                size_t frames, uint32_t every, float thr, const Chan& ch = Chan(),
                RefStats* rs = nullptr, const StepSpec& step = StepSpec()) {
    const Setup u = makeSetup(plan, mode, esn0, every, thr);
    Tally t;
    for (size_t b = 0; b < bursts; ++b) {
        const uint32_t seed = batch * 100000u + static_cast<uint32_t>(b) + 1u;
        Burst bu; ComplexBuf noise; double off_hz = 0.0;
        makeBurst(u, seed, frames, 0.45, bu, noise, off_hz);
        ComplexBuf nz = noise;
        rotate(nz, -off_hz, u.fs);
        ComplexBuf xg = bu.clean;
        applyChan(xg, ch, u.sym);
        if (step.samples != 0 && frames > 3) {
            const size_t at = bu.fstart[3] + (bu.fpre[3] ? u.pre_len : 0) + (step.mid ? u.frame_len / 2 : 0);
            const size_t n = static_cast<size_t>(std::abs(step.samples));
            if (step.samples > 0) {
                xg.erase(xg.begin() + static_cast<ptrdiff_t>(at), xg.begin() + static_cast<ptrdiff_t>(at + n));
                xg.resize(xg.size() + n, ComplexSample(0.f, 0.f));
            } else {
                xg.insert(xg.begin() + static_cast<ptrdiff_t>(at), n, ComplexSample(0.f, 0.f));
                xg.resize(xg.size() - n);
            }
        }
        for (size_t i = 0; i < xg.size(); ++i) xg[i] += nz[i];

        OFDMDemodulator d(u.cfg.ofdm);
        d.enableMMSE();
        d.setWienerAutoSelect(true);
        SROConfig sro; sro.ema_alpha = 0.30f; d.enableSROTracking(sro);
        d.enablePhaseTracker();
        d.enableFineTiming(FineTimingConfig());
        LinkFrameDecoder dec(u.cfg.frame), dec_ref(u.cfg.frame);
        dec.setUsePWL(u.cfg.use_pwl_demap);
        dec_ref.setUsePWL(u.cfg.use_pwl_demap);
        LinkDepacketizer dz, dz_ref;
        const size_t Nd = u.Nd;
        const auto& alloc = d.allocation();
        ComplexBuf one, eq, cells(u.S * Nd);
        std::vector<float> nv(u.S * Nd);
        long off = 0;
        for (size_t f = 0; f < frames; ++f) {
            const size_t ds = bu.fstart[f] + (bu.fpre[f] ? u.pre_len : 0);
            if (bu.fpre[f]) {
                if (f > 0 && std::labs(off) > static_cast<long>(std::max<size_t>(u.cp / 2, 1))) { off = 0; d.widenNextRefresh(); }
                const size_t p0 = static_cast<size_t>(static_cast<long>(bu.fstart[f] + u.short_total - u.cp / 2) + off);
                ComplexBuf blk(xg.begin() + static_cast<ptrdiff_t>(p0), xg.begin() + static_cast<ptrdiff_t>(p0 + u.K * u.sym));
                d.processPreamble(blk, f == 0 ? PreambleUse::Acquire : PreambleUse::Refresh, u.K);
            }
            const bool pooled = d.pooledFrameWanted(u.cfg.pooled_estimate_threshold_db);
            if (pooled) d.beginFrameCapture(u.S);
            d.beginFrame();   // as CarrierRx does: the frame's first symbol is symbol 0 of the pilot polarity
            for (size_t s = 0; s < u.S; ++s) {
                const size_t s0 = static_cast<size_t>(static_cast<long>(ds + s * u.sym - u.cp / 2) + off);
                one.assign(xg.begin() + static_cast<ptrdiff_t>(s0), xg.begin() + static_cast<ptrdiff_t>(s0 + u.sym));
                eq.clear();
                if (!d.demodulate(one, eq) || eq.size() != Nd) {
                    for (size_t i = 0; i < Nd; ++i) { cells[s * Nd + i] = ComplexSample(0.f, 0.f); nv[s * Nd + i] = 0.f; }
                    continue;
                }
                const ComplexBuf& H = d.channelEstimate();
                const SampleBuf& nb = d.noiseVariancePerBin();
                for (size_t i = 0; i < Nd; ++i) {
                    const size_t bin = alloc.data_indices[i];
                    const float h2 = std::max(std::norm(H[bin]), 1e-12f);
                    cells[s * Nd + i] = eq[i];
                    nv[s * Nd + i] = (nb.empty() ? d.noiseVariance() : nb[bin]) / h2;
                }
            }
            const uint8_t m = mode;
            const bool watch = rs && pooled && (step.samples == 0 || f == 3);
            size_t plain_ok = 0;
            if (rs) {   // the per-symbol path's decode, on a decoder of its own so both stay in step
                plain_ok = dec_ref.decodeFrame(cells.data(), nv.data(), cells.size(), &m, dz_ref).codewords_ok;
                LinkPacket sink2; while (dz_ref.pop(sink2)) {}
            }
            bool took = false;
            if (pooled) {
                ComplexBuf pc; std::vector<float> pn;
                PooledFrameInfo info;
                if (d.poolFrame(pc, pn, &info) && pc.size() == cells.size()) { cells.swap(pc); nv.swap(pn); took = true; }
                if (watch) {
                    ++rs->tried;
                    if (info.refused) ++rs->refused;
                    if (info.refused & 1u) ++rs->c_misfit;
                    if (info.refused & 2u) ++rs->c_step;
                    if (info.refused & 4u) ++rs->c_gap;
                    rs->r_misfit.push_back(static_cast<double>(info.misfit) / static_cast<double>(kPooledMisfitLimit));
                    rs->r_step.push_back(std::abs(static_cast<double>(info.delay_step)) / std::max(1e-9, static_cast<double>(info.step_limit)));
                    rs->r_gap.push_back(static_cast<double>(info.half_gap) / std::max(1e-9, static_cast<double>(info.gap_limit)));
                }
                d.endFrameCapture();
            }
            // The window moves once per frame, after it (as CarrierRx does).
            off += d.takeTimingCorrection();
            const LinkFrameResult r = dec.decodeFrame(cells.data(), nv.data(), cells.size(), &m, dz);
            if (watch && took) {
                ++rs->accepted;
                rs->cw_acc_pooled += r.codewords_ok;
                rs->cw_acc_plain += plain_ok;
                if (r.codewords_ok < plain_ok) {
                    ++rs->acc_worse;
                    if (rs->worse.size() < 16) {
                        WorseFrame w;
                        w.seed = seed; w.frame = f; w.ok_pooled = r.codewords_ok; w.ok_plain = plain_ok;
                        w.misfit = rs->r_misfit.back(); w.step = rs->r_step.back(); w.gap = rs->r_gap.back();
                        rs->worse.push_back(w);
                    }
                }
            }
            LinkPacket sink; while (dz.pop(sink)) {}
            t.sent += u.g.codewords; t.ok += r.codewords_ok; ++t.frames;
            if (!r.pls_ok) ++t.pls_fail;
        }
    }
    return t;
}

// The Es/N0 at which the loss falls to 1 %: the highest sweep point above 1 %,
// interpolated to the next. NaN when the sweep never leaves 1 % (the point is
// above its range) and -inf when it never exceeds it (below its range).
double onePercentPoint(const std::vector<double>& esn0, const std::vector<double>& loss) {
    for (size_t i = esn0.size(); i-- > 0;) {
        if (loss[i] <= 1.0) continue;
        if (i + 1 >= esn0.size()) return std::nan("");
        return esn0[i] + (esn0[i + 1] - esn0[i]) * (loss[i] - 1.0) / (loss[i] - loss[i + 1]);
    }
    return -std::numeric_limits<double>::infinity();
}

int sweep(int argc, char** argv) {
    if (argc < 3) { std::printf("usage: sweep <plan> [bursts]\n"); return 2; }
    const int plan = std::atoi(argv[2]);
    const size_t bursts = argc > 3 ? static_cast<size_t>(std::atoi(argv[3])) : 200;
    std::vector<double> e, lo, ln;
    std::printf("%s, mode 48, %zu bursts x 12 frames a point (%zu codewords)\n", planName(plan), bursts, bursts * 12);
    std::printf("  Es/N0   loss off %%   loss on %%\n");
    for (int k = 0; k <= 8; ++k) {
        const double x = -5.0 + 0.25 * k;
        const Tally a = realCell(plan, 48, x, bursts, 0, 12, 2, kOff);
        const Tally b = realCell(plan, 48, x, bursts, 0, 12, 2, kPooledEstimateDefaultThresholdDb);
        e.push_back(x); lo.push_back(a.loss_pct()); ln.push_back(b.loss_pct());
        std::printf("  %5.2f   %9.3f   %9.3f\n", x, a.loss_pct(), b.loss_pct());
        std::fflush(stdout);
    }
    std::printf("1 %% point: off %.2f dB, on %.2f dB\n", onePercentPoint(e, lo), onePercentPoint(e, ln));
    return 0;
}

int cli(int argc, char** argv) {
    if (argc >= 2 && std::strcmp(argv[1], "sweep") == 0) return sweep(argc, argv);
    if (argc < 6) { std::printf("usage: see the top of the file\n"); return 2; }
    const bool stats = std::strcmp(argv[1], "stats") == 0;
    const bool genie = stats || std::strcmp(argv[1], "genie") == 0;
    const int plan = std::atoi(argv[2]);
    const double esn0 = std::atof(argv[3]);
    const size_t bursts = static_cast<size_t>(std::atoi(argv[4]));
    const float thr = static_cast<float>(std::atof(argv[5]));
    const uint8_t mode = argc > 6 ? static_cast<uint8_t>(std::atoi(argv[6])) : 48;
    const uint32_t batch = argc > 7 ? static_cast<uint32_t>(std::atoi(argv[7])) : 0;
    const size_t frames = argc > 8 ? static_cast<size_t>(std::atoi(argv[8])) : 12;
    const uint32_t every = argc > 9 ? static_cast<uint32_t>(std::atoi(argv[9])) : 2;
    Chan ch;
    if (stats) {
        StepSpec st;
        if (argc > 10) st.samples = std::atoi(argv[10]);
        if (argc > 11) st.mid = std::atoi(argv[11]) != 0;
        RefStats rs;
        const Tally t = genieCell(plan, mode, esn0, bursts, batch, frames, every, thr, ch, &rs, st);
        const double n = static_cast<double>(std::max<uint64_t>(rs.tried, 1));
        std::printf("stats %s mode %u Es/N0 %.2f thr %.1f step %d%s: offered %llu, refused %.2f %% (misfit %.2f %%, delay step %.2f %%, half gap %.2f %%), "
                    "accepted %llu, of them worse than per-symbol %llu, codewords on accepted: pooled %llu plain %llu; total ok %.2f %%\n",
                    planName(plan), (unsigned)mode, esn0, (double)thr, st.samples, st.mid ? " mid-frame" : "",
                    (unsigned long long)rs.tried, 100.0 * static_cast<double>(rs.refused) / n,
                    100.0 * static_cast<double>(rs.c_misfit) / n, 100.0 * static_cast<double>(rs.c_step) / n,
                    100.0 * static_cast<double>(rs.c_gap) / n, (unsigned long long)rs.accepted, (unsigned long long)rs.acc_worse,
                    (unsigned long long)rs.cw_acc_pooled, (unsigned long long)rs.cw_acc_plain, 100.0 - t.loss_pct());
        std::printf("  value/limit  p50 / p99 / max:  misfit %.2f / %.2f / %.2f   delay step %.2f / %.2f / %.2f   half gap %.2f / %.2f / %.2f\n",
                    quantile(rs.r_misfit, 0.5), quantile(rs.r_misfit, 0.99), quantile(rs.r_misfit, 1.0),
                    quantile(rs.r_step, 0.5), quantile(rs.r_step, 0.99), quantile(rs.r_step, 1.0),
                    quantile(rs.r_gap, 0.5), quantile(rs.r_gap, 0.99), quantile(rs.r_gap, 1.0));
        for (const WorseFrame& w : rs.worse)
            std::printf("  worse: burst seed %u frame %zu: pooled %zu codewords, per-symbol %zu; misfit/limit %.3f, step/limit %.3f, gap/limit %.3f\n",
                        w.seed, w.frame, w.ok_pooled, w.ok_plain, w.misfit, w.step, w.gap);
        return 0;
    }
    if (argc > 13) {
        ch.delay = static_cast<size_t>(std::atoi(argv[10]));
        ch.amp = static_cast<float>(std::atof(argv[11]));
        ch.drift = static_cast<float>(std::atof(argv[12]));
        ch.phase = static_cast<float>(std::atof(argv[13]));
    }
    const Tally t = genie ? genieCell(plan, mode, esn0, bursts, batch, frames, every, thr, ch)
                          : realCell(plan, mode, esn0, bursts, batch, frames, every, thr, ch);
    std::printf("%s %s mode %u Es/N0 %.2f thr %.1f: ok %llu/%llu = %.2f %% (loss %.3f %%), PLS fail %llu of %llu",
                genie ? "genie" : "real", planName(plan), (unsigned)mode, esn0, (double)thr,
                (unsigned long long)t.ok, (unsigned long long)t.sent, 100.0 - t.loss_pct(), t.loss_pct(),
                (unsigned long long)t.pls_fail, (unsigned long long)t.frames);
    if (!genie) std::printf(", SNR read %.2f dB, EVM %.2f dB", t.snr_db(), t.evm_db());
    std::printf("\n");
    return 0;
}

// One frame through the demodulator at a plan's profile (BPSK, 2 long
// symbols, 12 payload symbols at 0 dB), then poolFrame() timed. `ms` is the
// best of three calls, `air_ms` the frame's duration. The allocation counts
// are those of a second frame through the same demodulator, after the first
// one has sized the buffers: the 12 symbols with the capture on, the same
// symbols with it off, and poolFrame().
struct PoolTiming { double ms = 0.0, air_ms = 0.0; long sym_cap = -1, sym_plain = -1, pool = -1; bool ok = false; };

PoolTiming timePool(int fft, unsigned sr, bool count_allocs) {
    PoolTiming r;
    OFDMParams p; p.fft_size = static_cast<uint16_t>(fft); p.sample_rate = sr; p.modulation = Modulation::BPSK;
    OFDMModulator mod(p);
    OFDMDemodulator dem(p);
    dem.enableMMSE();
    const size_t K = 2, S = 12;
    ComplexBuf pre = mod.generatePreamble(K);
    const SubcarrierAllocation al = computeAllocation(p);
    std::mt19937 rng(1);
    ComplexBuf cells(al.dataCount() * S);
    for (auto& c : cells) c = ComplexSample((rng() & 1u) ? 1.f : -1.f, 0.f);
    mod.beginFrame();
    ComplexBuf body;
    mod.modulateSymbols(cells.data(), cells.size(), body);
    double ps = 0.0;
    for (auto& v : body) ps += std::norm(v);
    ps /= static_cast<double>(body.size());
    const double nsd = std::sqrt(ps / 2.0);   // 0 dB
    auto addNoise = [&](ComplexBuf& x) {
        for (auto& v : x) {
            double gi, gq;
            gaussPair(rng, gi, gq);
            v += ComplexSample(static_cast<float>(nsd * gi), static_cast<float>(nsd * gq));
        }
    };
    addNoise(pre);
    addNoise(body);
    const size_t sym = p.symbolLength();
    const size_t st = 10 * (p.fft_size / 4);
    ComplexBuf ls(pre.begin() + static_cast<std::ptrdiff_t>(st), pre.begin() + static_cast<std::ptrdiff_t>(st + K * sym));
    if (!dem.processPreamble(ls, PreambleUse::Acquire, static_cast<uint32_t>(K))) return r;
    std::vector<ComplexBuf> syms(S);
    for (size_t s = 0; s < S; ++s)
        syms[s].assign(body.begin() + static_cast<std::ptrdiff_t>(s * sym),
                       body.begin() + static_cast<std::ptrdiff_t>((s + 1) * sym));
    ComplexBuf eq, pc;
    std::vector<float> pn;
    auto arm = [&](bool on) { g_allocs = 0; g_count_allocs = on; };
    for (int pass = 0; pass < (count_allocs ? 2 : 1); ++pass) {
        const bool counted = count_allocs && pass == 1;
        dem.beginFrameCapture(S);
        dem.beginFrame();
        arm(counted);
        for (size_t s = 0; s < S; ++s) dem.demodulate(syms[s], eq);
        arm(false);
        if (counted) r.sym_cap = g_allocs.load();
        arm(counted);
        r.ok = dem.poolFrame(pc, pn);
        arm(false);
        if (counted) r.pool = g_allocs.load();
        if (pass == 0 && count_allocs) dem.endFrameCapture();
    }
    if (count_allocs) {
        dem.endFrameCapture();
        dem.beginFrame();
        arm(true);
        for (size_t s = 0; s < S; ++s) dem.demodulate(syms[s], eq);
        arm(false);
        r.sym_plain = g_allocs.load();
        dem.beginFrameCapture(S);   // leave it as the timing loop below expects
        dem.beginFrame();
        for (size_t s = 0; s < S; ++s) dem.demodulate(syms[s], eq);
    }
    r.ms = 1e30;
    for (int k = 0; k < 3; ++k) {
        const auto t0 = std::chrono::steady_clock::now();
        dem.poolFrame(pc, pn);
        const auto t1 = std::chrono::steady_clock::now();
        r.ms = std::min(r.ms, std::chrono::duration<double, std::milli>(t1 - t0).count());
    }
    r.air_ms = 1000.0 * static_cast<double>(S * sym) / static_cast<double>(sr);
    return r;
}

int g_checks = 0, g_failures = 0;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

std::string fmt(const char* f, double a, double b = 0.0, double c = 0.0) {
    char buf[256];
    std::snprintf(buf, sizeof buf, f, a, b, c);
    return buf;
}

double okPct(const Tally& t) { return 100.0 - t.loss_pct(); }

// Gates. Every figure is the measurement of a 200 burst cell (mode 48,
// Es/N0 -4.37 dB, 12 frames a burst, real receiver, pooling off -> default),
// less a margin for the smaller cells run here (pooled ok: at least 99, the
// lowest table figure 99.92 less about a point; off is 91.0 to 98.5):
//   ok %        FFT 64 92.88 -> 99.96, FFT 128 98.54 -> 100.00,
//               SSB 90.96 -> 99.96, default 98.42 -> 99.92
//   refused %   stationary frames, genie receiver: 0.19, 0.02, 0.02, 0 (limit 2)
//   step        a 4 sample step at the start of frame 3: 100 % refused
//   fading      default plan, walking echo at -2 dB: 71.33 -> 96.21
//   high order  1024-QAM 8/9 at 30 dB: 24014/26400 codewords both ways
// `on_thr` is the threshold the pooled arm runs with; the test is run with
// kOff to show that the gates fail when the pooled estimate does nothing.
//
// Accepted frames that decode worse than the per-symbol path. A frame the
// pooled estimate took can still lose a codeword the per-symbol estimate
// would have decoded (the two see the same noise and are not independent
// draws, but each is a noisy estimate). The old gate demanded none in 480
// frames; that is a coin toss at the real rate. The noise is now identical on
// every platform, and the rate was measured with `stats` on plans 0 to 3 at
// Es/N0 -4.37 dB (genie receiver, 12 frame bursts, batch 0, 700 bursts for
// plans 0 to 2 and 1800 for plan 3): 2 of 8372, 0 of 8396, 0 of 8397 and 6
// of 21600 accepted frames, 8 of 46765 (1.7e-4 a frame, 95 % interval 0.7e-4
// to 3.4e-4), the same counts with MSVC and g++. The check runs kGenieBursts
// bursts on each of the four plans (about 7600 accepted frames, 1.3 expected
// at the measured rate) and allows kWorseMax = 4: a fault-free receiver
// exceeds it with probability 1.1 %, one 5 times as bad with 78 % and one 10
// times as bad with 99.7 %. A receiver twice as bad (13 %) is not separable
// from the measured one at this size; the figure above is the place to look
// for that (`low_snr_estimate_test stats <plan> -4.37 <bursts> 8 48 0 12 2`).
constexpr size_t kGenieBursts = 160;
constexpr uint64_t kWorseMax = 4;

void runChecks(float on_thr) {
    const double esn0 = -4.37;
    uint64_t acc_total = 0, worse_total = 0;
    for (int plan = 0; plan < 4; ++plan) {
        const Tally off = realCell(plan, 48, esn0, 60, 0, 12, 2, kOff);
        const Tally on = realCell(plan, 48, esn0, 60, 0, 12, 2, on_thr);
        const std::string n = planName(plan);
        std::printf("  %s: ok %.2f -> %.2f %%\n", n.c_str(), okPct(off), okPct(on));
        check(okPct(on) >= 99.0, n + fmt(": pooled ok %.2f %% is at least 99", okPct(on)));
        check(okPct(on) >= okPct(off), n + fmt(": pooled %.2f %% is not worse than off %.2f %%", okPct(on), okPct(off)));
        if (plan == 0 || plan == 2)   // measured gain 7.1 and 9.0 points
            check(okPct(on) - okPct(off) >= 3.0, n + fmt(": gain %.2f points is at least 3", okPct(on) - okPct(off)));

        RefStats rs;
        genieCell(plan, 48, esn0, kGenieBursts, 0, 12, 2, on_thr, Chan(), &rs);
        const double pr = rs.tried ? 100.0 * static_cast<double>(rs.refused) / static_cast<double>(rs.tried) : 0.0;
        std::printf("  %s: stationary frames offered %llu, refused %.2f %%\n", n.c_str(), (unsigned long long)rs.tried, pr);
        check(rs.tried >= 1200, n + fmt(": %.0f stationary frames offered to the pooled estimate, at least 1200", static_cast<double>(rs.tried)));
        check(pr <= 2.0, n + fmt(": %.2f %% of stationary frames refused, at most 2", pr));
        std::printf("  %s: accepted %llu, decoded worse than per-symbol %llu\n", n.c_str(), (unsigned long long)rs.accepted, (unsigned long long)rs.acc_worse);
        acc_total += rs.accepted;
        worse_total += rs.acc_worse;

        if (plan < 3) {
            RefStats st;
            StepSpec sp; sp.samples = 4;
            genieCell(plan, 48, esn0, 60, 0, 5, 2, on_thr, Chan(), &st, sp);
            const double sr = st.tried ? 100.0 * static_cast<double>(st.refused) / static_cast<double>(st.tried) : 0.0;
            std::printf("  %s: 4 sample step, frames offered %llu, refused %.2f %%\n", n.c_str(), (unsigned long long)st.tried, sr);
            check(st.tried >= 40, n + fmt(": %.0f step frames offered, at least 40", static_cast<double>(st.tried)));
            check(sr >= 95.0, n + fmt(": %.2f %% of frames after a 4 sample step refused, at least 95", sr));
        }
    }
    std::printf("  stationary frames over the four plans: accepted %llu, decoded worse than per-symbol %llu (at most %llu)\n",
                (unsigned long long)acc_total, (unsigned long long)worse_total, (unsigned long long)kWorseMax);
    check(acc_total >= 7000, fmt("%.0f frames accepted by the pooled estimate over the four plans, at least 7000", static_cast<double>(acc_total)));
    check(worse_total <= kWorseMax, fmt("%.0f accepted frames decode worse than per-symbol, at most ", static_cast<double>(worse_total)) + std::to_string(kWorseMax));
    // Large plans: the pooled estimate has to decode, and has to be quick. A
    // frame's pooled estimate costs a few transforms of the FFT size and a few
    // passes over the active bins; at FFT 8192 and 16384 (96 kHz) the delay
    // grid it replaced took 1.7 and 3.6 times the frame's duration (1966 and
    // 8264 ms on the development machine), so a receiver on the receive
    // thread fell behind. Now 7 and 15 ms (0.6 % of the frame) here; the gate
    // is a quarter of the frame, which the old code missed by 6.8 and 14 times.
    for (int plan = 4; plan <= 5; ++plan) {
        const Tally off = realCell(plan, 48, esn0, 20, 0, 12, 2, kOff);
        const Tally on = realCell(plan, 48, esn0, 20, 0, 12, 2, on_thr);
        const std::string n = planName(plan);
        std::printf("  %s: ok %.2f -> %.2f %%\n", n.c_str(), okPct(off), okPct(on));
        check(okPct(on) >= 99.0, n + fmt(": pooled ok %.2f %% is at least 99", okPct(on)));
        // measured 83.33 -> 100.00 (FFT 2048) and 71.92 -> 99.67 (FFT 8192), 20 bursts
        check(okPct(on) - okPct(off) >= 8.0, n + fmt(": gain %.2f points is at least 8", okPct(on) - okPct(off)));
    }
    {
        const int sizes[2] = {8192, 16384};
        for (int i = 0; i < 2; ++i) {
            const PoolTiming t = timePool(sizes[i], 96000u, false);
            std::printf("  FFT %d at 96 kHz: poolFrame %.1f ms for a %.0f ms frame (%.2f %%)\n", sizes[i], t.ms, t.air_ms, 100.0 * t.ms / t.air_ms);
            check(t.ok, fmt("FFT %.0f: poolFrame accepts a clean frame", sizes[i]));
            check(t.ms < 0.25 * t.air_ms, fmt("FFT %.0f: poolFrame takes %.1f ms, under a quarter of the frame", sizes[i], t.ms) + fmt(" (%.0f ms)", t.air_ms));
        }
        const PoolTiming a = timePool(1024, 48000u, true);
        std::printf("  FFT 1024, second frame: allocations of 12 symbols %ld with the capture, %ld without; poolFrame %ld\n", a.sym_cap, a.sym_plain, a.pool);
        check(a.pool == 0, fmt("poolFrame of a second frame makes %.0f allocations, none expected", static_cast<double>(a.pool)));
        check(a.sym_cap == a.sym_plain, fmt("the capture adds %.0f allocations over 12 symbols, none expected", static_cast<double>(a.sym_cap - a.sym_plain)));
    }
    {
        Chan walk; walk.delay = 3; walk.amp = 0.9f; walk.drift = 0.05f; walk.phase = 0.02f;
        const Tally off = realCell(3, 48, -2.0, 40, 0, 12, 2, kOff, walk);
        const Tally on = realCell(3, 48, -2.0, 40, 0, 12, 2, on_thr, walk);
        std::printf("  walking echo at -2 dB: ok %.2f -> %.2f %%\n", okPct(off), okPct(on));
        check(okPct(on) >= okPct(off) + 10.0, fmt("walking echo: %.2f %% against off %.2f %% (gain at least 10 points)", okPct(on), okPct(off)));
    }
    {
        const Tally off = realCell(3, 36, 30.0, 8, 0, 12, 2, kOff);
        const Tally on = realCell(3, 36, 30.0, 8, 0, 12, 2, on_thr);
        std::printf("  1024-QAM 8/9 at 30 dB: codewords %llu -> %llu of %llu\n", (unsigned long long)off.ok, (unsigned long long)on.ok, (unsigned long long)off.sent);
        check(off.ok * 10 >= off.sent * 8, fmt("1024-QAM 8/9 at 30 dB decodes %.0f of %.0f codewords (at least 80 %%)", static_cast<double>(off.ok), static_cast<double>(off.sent)));
        check(on.ok == off.ok, fmt("1024-QAM 8/9 at 30 dB: %.0f codewords with the default threshold against %.0f off", static_cast<double>(on.ok), static_cast<double>(off.ok)));
        check(std::abs(on.evm_db() - off.evm_db()) < 0.01, fmt("1024-QAM 8/9 at 30 dB: EVM %.2f dB against %.2f dB off", on.evm_db(), off.evm_db()));
    }
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "check-off") == 0) {
        // The gates against a receiver that never pools: some must fail.
        runChecks(kOff);
        std::printf("%d checks, %d failed (pooling off: failures are expected)\n", g_checks, g_failures);
        return g_failures ? 1 : 0;
    }
    if (argc > 1) return cli(argc, argv);
    runChecks(kPooledEstimateDefaultThresholdDb);
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
