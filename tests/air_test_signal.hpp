// air_test_signal.hpp: a transmitted signal of the stream air interface, for
// tests.
//
// Packets go through AirStreamEncoder to data cells, the cells through
// OFDMModulator with the pilot signs of AirPilotSigns, and the padded preamble
// stands before every frame with f mod P_pre = 0. Any first frame, a sample
// clock offset, a delay, a carrier offset, and white noise at a stated Es/N0 a
// data cell can be asked for. The signal is made a few frames at a time, so a
// long run does not hold it all in memory.
#pragma once

#include "air_pilots.hpp"
#include "air_stream.hpp"
#include "fft_engine.hpp"
#include "link_modes.hpp"
#include "ofdm.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace airtest {

// ---------------------------------------------------------------------------
// The four measured plans
// ---------------------------------------------------------------------------

struct Plan { const char* name; gw::OFDMParams p; };

inline gw::OFDMParams ofdmOf(uint16_t fft, uint32_t fs, gw::CyclicPrefix cp, uint32_t cps) {
    gw::OFDMParams p;
    p.fft_size = fft;
    p.sample_rate = fs;
    p.cyclic_prefix = cp;
    p.cp_samples = cps;
    p.target_bw_hz = 0.f;
    p.modulation = gw::Modulation::QPSK;
    return p;
}

/** FFT 64, SSB (two runs of 38), FFT 128, and FFT 256. */
inline std::vector<Plan> measuredPlans() {
    gw::OFDMParams ssb = ofdmOf(256, 8000, gw::CyclicPrefix::CP_1_8, 32);
    gw::CarrierRun a; a.first_freq = -38; a.count = 38;
    gw::CarrierRun b; b.first_freq = 1; b.count = 38;
    ssb.explicit_runs = {a, b};
    return {{"FFT 64", ofdmOf(64, 12000, gw::CyclicPrefix::CP_1_8, 8)},
            {"SSB", ssb},
            {"FFT 128", ofdmOf(128, 24000, gw::CyclicPrefix::CP_1_8, 16)},
            {"FFT 256", ofdmOf(256, 48000, gw::CyclicPrefix::CP_1_8, 0)}};
}

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

/** The packet with number `id`: its stream, length, and bytes follow from the
 *  number, which its first four bytes carry. */
inline gw::LinkPacket testPacket(uint32_t id) {
    auto h = [](uint32_t x) { x ^= x >> 16; x *= 0x7FEB352Du; x ^= x >> 15; x *= 0x846CA68Bu; return x ^ (x >> 16); };
    gw::LinkPacket p;
    p.stream = static_cast<uint8_t>(id % gw::kLinkServiceStream);   // the receiver keeps that one to itself
    p.data.resize(8 + h(id) % 150);
    for (size_t j = 0; j < p.data.size(); ++j)
        p.data[j] = j < 4 ? static_cast<uint8_t>(id >> (8 * j))
                          : static_cast<uint8_t>(h(id * 977u + static_cast<uint32_t>(j)) >> 8);
    return p;
}

/** The number a received packet carries (0xFFFFFFFF when it is too short). */
inline uint32_t testPacketId(const gw::LinkPacket& p) {
    if (p.data.size() < 4) return 0xFFFFFFFFu;
    return uint32_t(p.data[0]) | uint32_t(p.data[1]) << 8 | uint32_t(p.data[2]) << 16 | uint32_t(p.data[3]) << 24;
}

// ---------------------------------------------------------------------------
// Band-limited reading between samples
// ---------------------------------------------------------------------------

constexpr int kSincHalf = 32;   ///< taps on each side

/** x at the fractional index t (Kaiser-windowed sinc); samples outside [0, n)
 *  are zero. */
inline gw::ComplexSample sincAt(const gw::ComplexSample* x, long n, double t) {
    const double base = std::floor(t);
    const double frac = t - base;
    const long i0 = static_cast<long>(base);
    if (frac == 0.0) return (i0 >= 0 && i0 < n) ? x[i0] : gw::ComplexSample(0.f, 0.f);
    auto bessel0 = [](double v) {
        double sum = 1.0, term = 1.0;
        for (int k = 1; k < 40; ++k) {
            term *= (v / (2.0 * k)) * (v / (2.0 * k));
            sum += term;
            if (term < 1e-12 * sum) break;
        }
        return sum;
    };
    constexpr double beta = 8.0, pi = 3.14159265358979323846;
    // The window is tabled once: it is smooth, and linear reading of 512 steps
    // a sample is closer than the taps are.
    constexpr int kSteps = 512;
    static const std::vector<double> win = [&] {
        std::vector<double> w(static_cast<size_t>(kSincHalf * kSteps) + 2, 0.0);
        for (int i = 0; i <= kSincHalf * kSteps; ++i) {
            const double r = static_cast<double>(i) / (kSincHalf * kSteps);
            w[static_cast<size_t>(i)] = bessel0(beta * std::sqrt(std::max(0.0, 1.0 - r * r))) / bessel0(beta);
        }
        return w;
    }();
    const double s0 = std::sin(pi * frac);
    double re = 0.0, im = 0.0;
    for (int m = -kSincHalf + 1; m <= kSincHalf; ++m) {
        const long i = i0 + m;
        if (i < 0 || i >= n) continue;
        const double d = frac - m;                  // t - i
        const double s = (m & 1) ? -s0 : s0;        // sin(pi (frac - m))
        const double a = std::fabs(d) * kSteps;
        const size_t ai = static_cast<size_t>(a);
        const double w = win[ai] + (a - static_cast<double>(ai)) * (win[ai + 1] - win[ai]);
        const double g = s / (pi * d) * w;
        re += g * x[i].real();
        im += g * x[i].imag();
    }
    return gw::ComplexSample(static_cast<float>(re), static_cast<float>(im));
}

// ---------------------------------------------------------------------------
// The signal
// ---------------------------------------------------------------------------

struct SignalConfig {
    gw::OFDMParams ofdm;
    uint8_t  mode = 48;
    uint8_t  preamble_long_syms = 0;   ///< K; 0: the count of the mode 48 floor
    uint64_t first_frame = 0;          ///< Z x 64 + f of the first frame sent
    /** Clock offset: transmit sample t arrives at delay + t (1 + ppm 1e-6). */
    double   clock_ppm = 0.0;
    double   delay_samples = 0.0;      ///< zeros (noise) before the first sample
    double   cfo_hz = 0.0;
    double   esn0_db = std::numeric_limits<double>::infinity();   ///< a data cell
    uint64_t seed = 1;                 ///< of the noise
    /** Keep the packet queue at least this long with testPacket(first_packet),
     *  (first_packet + 1), ...; 0: the caller pushes into packetizer() itself. */
    size_t   fill_bytes = 0;
    uint32_t first_packet = 0;
    bool     preambles = true;   ///< false: a stream that carries none
    gw::AirPreambles which = gw::AirPreambles::Cadence;   ///< of a stream that carries some
    /** Makes the data cells of frame A. For a layered mode, whose two streams
     *  are the caller's; empty: the packets, in a uniform mode. */
    std::function<void(uint64_t A, gw::ComplexBuf& cells)> cells;
};

struct FrameInfo {
    uint64_t A = 0;              ///< Z x 64 + f
    uint64_t tx_start = 0;       ///< transmit sample of the frame's first symbol
    bool     preamble = false;   ///< the padded preamble ends at tx_start
};

class Signal {
public:
    explicit Signal(const SignalConfig& c) : cfg_(c), mod_(c.ofdm), rng_(c.seed) {
        next_id_ = c.first_packet;
        if (c.ofdm.cp_window_taper_pct > 0.f)
            throw std::invalid_argument("airtest::Signal: no tapered signals");
        auto plan = std::make_shared<gw::AirPilotPlan>();
        std::string why;
        if (!gw::makeAirPilotPlan(c.ofdm, *plan, why)) throw std::invalid_argument(why);
        plan_ = plan;
        air_ = gw::airPlanFromOfdm(c.ofdm);
        K_ = c.preamble_long_syms ? c.preamble_long_syms : gw::linkPreambleLongSymsFor(48, c.ofdm);
        const gw::AirPreamble pre = gw::airPreamble(air_, K_);
        if (!pre.ok) throw std::invalid_argument(pre.reason);
        P_pre_ = pre.P_pre;

        gw::AirStreamConfig sc;
        sc.plan = air_;
        const gw::LinkMode* mode = gw::linkMode(c.mode);
        sc.mode = mode && mode->hierarchy ? mode->hp_mode : c.mode;
        sc.P_pre = P_pre_;
        enc_ = std::make_unique<gw::AirStreamEncoder>(sc);
        if (!enc_->ok()) throw std::invalid_argument(enc_->reason());
        A_ = c.first_frame;
        if (!enc_->start(A_ / gw::kAirSuperframeFrames, static_cast<uint32_t>(A_ % gw::kAirSuperframeFrames)))
            throw std::invalid_argument("airtest::Signal: the encoder refused the first frame");

        signs_ = std::make_unique<gw::AirPilotSigns>(plan_, gw::airWordEncode(c.mode, 0), 0);
        mod_.setPilotSignSource(signs_->source());
        cells_.resize(static_cast<size_t>(enc_->frame().cells_per_frame));
        buildPreamble();
        calibrate();
    }

    const std::shared_ptr<const gw::AirPilotPlan>& plan() const { return plan_; }
    const gw::AirPlan& airPlan() const { return air_; }
    uint32_t P_pre() const { return P_pre_; }
    uint8_t  K() const { return K_; }
    /** Symbol durations of the padded preamble, M_sh + K. */
    uint32_t preambleSymbols() const { return gw::kAirPreambleShortSymbols + K_; }
    size_t   symbolSamples() const { return cfg_.ofdm.symbolLength(); }
    size_t   symbols() const { return plan_->symbols; }
    uint8_t  word() const { return signs_->word(); }
    const gw::ComplexBuf& preamble() const { return pre_; }
    gw::LinkPacketizer& packetizer() { return tx_; }
    /** Numbers of the testPacket()s queued so far through fill_bytes. */
    uint32_t packetsQueued() const { return next_id_; }
    /** The data cells of the last frame made, S x D. */
    const gw::ComplexBuf& lastCells() const { return cells_; }
    /** One entry a frame made, in order. */
    const std::vector<FrameInfo>& frames() const { return info_; }
    /** Received position of a transmit sample. */
    double rxPosition(double tx_sample) const { return cfg_.delay_samples + tx_sample * stretch(); }
    /** Variance of the noise on one received sample (0 when noiseless). */
    double noiseVariance() const { return sigma2_; }

    /** Make `n` more frames and append the received samples that are complete.
     *  With a clock offset or a fractional delay the last few samples of a
     *  frame come with the next call. */
    void appendFrames(size_t n, gw::ComplexBuf& out) {
        for (size_t i = 0; i < n; ++i) appendFrame();
        render(out);
    }
    /** Make the 64 frames of one superframe's length. */
    void appendSuperframe(gw::ComplexBuf& out) { appendFrames(gw::kAirSuperframeFrames, out); }

private:
    double stretch() const { return 1.0 + cfg_.clock_ppm * 1e-6; }

    // The preamble of K long symbols with its short block carried backward by
    // its own period to fill M_sh whole symbols.
    void buildPreamble() {
        const size_t N = cfg_.ofdm.fft_size, Ls = cfg_.ofdm.symbolLength();
        const size_t period = N / 4, shortn = 10 * period;
        const gw::ComplexBuf today = mod_.generatePreamble(K_);
        mod_.beginFrame();
        const size_t pad = gw::kAirPreambleShortSymbols * Ls - shortn;
        pre_.resize(pad + today.size());
        for (size_t i = 0; i < pad; ++i) pre_[i] = today[(period - ((pad - i) % period)) % period];
        std::copy(today.begin(), today.end(), pre_.begin() + static_cast<std::ptrdiff_t>(pad));
    }

    // Sample noise variance from the size of one data cell at an FFT bin and
    // the FFT's gain on white noise.
    void calibrate() {
        if (!std::isfinite(cfg_.esn0_db)) return;
        gw::OFDMModulator m(cfg_.ofdm);
        const size_t D = m.dataSubcarriers(), N = cfg_.ofdm.fft_size, cp = cfg_.ofdm.cpLength();
        const float a = static_cast<float>(std::sqrt(0.5));
        const gw::ComplexBuf x(D, gw::ComplexSample(a, a));
        gw::ComplexBuf s;
        m.modulateSymbols(x.data(), x.size(), s);
        gw::FFTEngine fft(N);
        gw::ComplexBuf in(s.begin() + static_cast<std::ptrdiff_t>(cp), s.begin() + static_cast<std::ptrdiff_t>(cp + N)), y(N);
        fft.forward(in, y);
        double es = 0.0;
        for (size_t bin : m.allocation().data_indices) es += std::norm(y[bin]);
        es /= static_cast<double>(D);
        gw::ComplexBuf delta(N, gw::ComplexSample(0.f, 0.f));
        delta[0] = 1.f;
        fft.forward(delta, y);
        const double g = std::norm(y[0]);
        sigma2_ = es / (static_cast<double>(N) * g * std::pow(10.0, cfg_.esn0_db / 10.0));
    }

    void appendFrame() {
        while (cfg_.fill_bytes && tx_.queuedBytes() < cfg_.fill_bytes) {
            const gw::LinkPacket p = testPacket(next_id_++);
            tx_.push(p.stream, p.data.data(), p.data.size());
        }
        const uint64_t Z = A_ / gw::kAirSuperframeFrames;
        const uint32_t f = static_cast<uint32_t>(A_ % gw::kAirSuperframeFrames);
        FrameInfo fi;
        fi.A = A_;
        fi.preamble = cfg_.preambles && gw::airPreambleBefore(cfg_.which, P_pre_, f);
        if (fi.preamble) { raw_.insert(raw_.end(), pre_.begin(), pre_.end()); }
        fi.tx_start = raw_base_ + raw_.size();
        if (cfg_.cells)
            cfg_.cells(A_, cells_);
        else if (!enc_->emitFrame(Z, f, tx_, cells_.data()))
            throw std::runtime_error("airtest::Signal: the encoder refused a frame");
        signs_->setFrame(f);
        mod_.beginFrame();
        const size_t D = mod_.dataSubcarriers();
        gw::ComplexBuf one;
        for (size_t s = 0; s < plan_->symbols; ++s) {
            one.clear();
            mod_.modulateSymbols(cells_.data() + s * D, D, one);
            raw_.insert(raw_.end(), one.begin(), one.end());
        }
        info_.push_back(fi);
        ++A_;
    }

    void render(gw::ComplexBuf& out) {
        const size_t first = out.size();
        const uint64_t raw_end = raw_base_ + raw_.size();
        const bool exact = cfg_.clock_ppm == 0.0 && cfg_.delay_samples == std::floor(cfg_.delay_samples);
        const double inv = 1.0 / stretch();
        for (;;) {
            const double t = (static_cast<double>(n_out_) - cfg_.delay_samples) * inv;
            const double need = std::floor(t) + (exact ? 0 : kSincHalf);
            if (need >= static_cast<double>(raw_end)) break;
            out.push_back(sincAt(raw_.data(), static_cast<long>(raw_.size()), t - static_cast<double>(raw_base_)));
            ++n_out_;
        }
        // Drop what no later sample reads.
        const double t_next = (static_cast<double>(n_out_) - cfg_.delay_samples) * inv;
        const double keep_from = std::floor(t_next) - kSincHalf - 1;
        if (keep_from > static_cast<double>(raw_base_)) {
            const size_t drop = std::min(raw_.size(), static_cast<size_t>(keep_from - static_cast<double>(raw_base_)));
            raw_.erase(raw_.begin(), raw_.begin() + static_cast<std::ptrdiff_t>(drop));
            raw_base_ += drop;
        }
        const uint64_t n0 = n_out_ - (out.size() - first);
        if (cfg_.cfo_hz != 0.0) {
            const double w = 2.0 * 3.14159265358979323846 * cfg_.cfo_hz / cfg_.ofdm.sample_rate;
            for (size_t i = first; i < out.size(); ++i) {
                const double ph = std::fmod(w * static_cast<double>(n0 + (i - first)), 2.0 * 3.14159265358979323846);
                out[i] *= gw::ComplexSample(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
            }
        }
        if (sigma2_ > 0.0) {
            std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(sigma2_ / 2.0)));
            for (size_t i = first; i < out.size(); ++i) {
                const float re = g(rng_), im = g(rng_);
                out[i] += gw::ComplexSample(re, im);
            }
        }
    }

    SignalConfig cfg_;
    gw::OFDMModulator mod_;
    std::mt19937_64 rng_;
    std::shared_ptr<const gw::AirPilotPlan> plan_;
    gw::AirPlan air_;
    std::unique_ptr<gw::AirStreamEncoder> enc_;
    std::unique_ptr<gw::AirPilotSigns> signs_;
    gw::LinkPacketizer tx_;
    gw::ComplexBuf cells_, pre_, raw_;
    std::vector<FrameInfo> info_;
    uint64_t A_ = 0, raw_base_ = 0, n_out_ = 0;
    uint32_t P_pre_ = 1, next_id_ = 0;
    uint8_t  K_ = 2;
    double   sigma2_ = 0.0;
};

} // namespace airtest
