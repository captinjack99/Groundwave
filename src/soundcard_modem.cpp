/**
 * @file soundcard_modem.cpp
 * @brief Soundcard modem implementation
 *
 * Currently implements loopback mode for testing. Hardware mode (miniaudio)
 * will be added when building with GW_ENABLE_AUDIO defined.
 */

#include "soundcard_modem.hpp"
#include "routing.hpp"
#include <cmath>
#include <algorithm>
#include <random>
#include <stdexcept>
#include <string>
#include <cstdio>
#include <utility>
#include <cstdint>
#include <cstdlib>
#include <memory>

namespace gw {

// =========================================================================
// Ring Buffer
// =========================================================================

RingBuffer::RingBuffer(size_t capacity)
    : buf_(capacity + 1), capacity_(capacity + 1) {}

size_t RingBuffer::write(const float* data, size_t count) {
    size_t wp = write_pos_.load(std::memory_order_relaxed);
    size_t rp = read_pos_.load(std::memory_order_acquire);

    size_t avail_space;
    if (wp >= rp) {
        avail_space = capacity_ - 1 - (wp - rp);
    } else {
        avail_space = rp - wp - 1;
    }

    count = std::min(count, avail_space);

    for (size_t i = 0; i < count; ++i) {
        buf_[wp] = data[i];
        wp = (wp + 1) % capacity_;
    }

    write_pos_.store(wp, std::memory_order_release);
    return count;
}

size_t RingBuffer::read(float* data, size_t count) {
    size_t rp = read_pos_.load(std::memory_order_relaxed);
    size_t wp = write_pos_.load(std::memory_order_acquire);

    size_t avail;
    if (wp >= rp) {
        avail = wp - rp;
    } else {
        avail = capacity_ - rp + wp;
    }

    count = std::min(count, avail);

    for (size_t i = 0; i < count; ++i) {
        data[i] = buf_[rp];
        rp = (rp + 1) % capacity_;
    }

    read_pos_.store(rp, std::memory_order_release);
    return count;
}

size_t RingBuffer::available() const {
    size_t rp = read_pos_.load(std::memory_order_acquire);
    size_t wp = write_pos_.load(std::memory_order_acquire);
    if (wp >= rp) return wp - rp;
    return capacity_ - rp + wp;
}

size_t RingBuffer::space() const {
    size_t rp = read_pos_.load(std::memory_order_acquire);
    size_t wp = write_pos_.load(std::memory_order_acquire);
    size_t used;
    if (wp >= rp) used = wp - rp;
    else used = capacity_ - rp + wp;
    return capacity_ - 1 - used;
}

void RingBuffer::clear() {
    read_pos_.store(0, std::memory_order_release);
    write_pos_.store(0, std::memory_order_release);
}

// =========================================================================
// SoundcardModem
// =========================================================================

namespace {

// The three rates the modem juggles. Without `enable_resampler` they are
// all cfg.sample_rate, which is why every existing caller is unaffected.
uint32_t txRateOf(const ModemConfig& c) {
    if (!c.enable_resampler) return c.sample_rate;
    return c.tx_sample_rate ? c.tx_sample_rate : c.sample_rate;
}
uint32_t rxRateOf(const ModemConfig& c) {
    if (!c.enable_resampler) return c.sample_rate;
    return c.rx_sample_rate ? c.rx_sample_rate : c.sample_rate;
}
uint32_t ofdmRateOf(const ModemConfig& c, const OFDMParams& p) {
    if (!c.enable_resampler) return c.sample_rate;
    uint32_t r = c.ofdm_sample_rate ? c.ofdm_sample_rate : p.sample_rate;
    return r ? r : c.sample_rate;
}

// Largest odd tap count whose span (taps - 1) fits in `span` samples.
size_t oddTapsForSpan(double span) {
    if (!(span >= 2.0)) return 1;
    size_t n = static_cast<size_t>(std::floor(span)) + 1;
    if (n % 2 == 0) --n;
    return n;
}

// Inner edge of the mixing image for a mixer at `fc` running at `fs`: the
// image of the band sits at D = min(2 fc, fs - 2 fc) from DC and reaches
// down to D - edge.
float imageEdge(double fs, double fc, double edge) {
    const double D = std::min(2.0 * fc, fs - 2.0 * fc);
    return static_cast<float>(D - edge);
}

} // anonymous

ConverterFilterPlan planConverterFilters(const ModemConfig& cfg,
                                         const OFDMParams& ofdm) {
    using namespace converter_filter;
    ConverterFilterPlan plan;
    plan.declared_bw_hz = cfg.signal_bw;
    // Width from the band edges of the run list, so an explicit list (one
    // sided, notched) reports the band it occupies; ofdm.activeCarrierRuns()
    // empty throws, as everywhere else.
    {
        const BandEdges be = occupiedBandEdgesHz(ofdm);
        plan.occupied_bw_hz = static_cast<float>(be.high_hz - be.low_hz);
    }
    plan.active = !cfg.complex_loopback;

    const double tx_rate   = static_cast<double>(txRateOf(cfg));
    const double rx_rate   = static_cast<double>(rxRateOf(cfg));
    const double ofdm_rate = static_cast<double>(ofdmRateOf(cfg, ofdm));
    if (!plan.active || ofdm.fft_size == 0 || !(ofdm_rate > 0.0) ||
        !(tx_rate > 0.0) || !(rx_rate > 0.0))
        return plan;

    // Passband edge: the outermost active carrier's main lobe. Carrier
    // spacing follows the rate the OFDM modem really runs at.
    const double spacing = ofdm_rate / static_cast<double>(ofdm.fft_size);
    int k_max = 0;
    for (const CarrierRun& r : activeCarrierRuns(ofdm)) {
        if (r.count == 0) continue;
        const int lo = r.first_freq;
        const int hi = r.first_freq + static_cast<int>(r.count) - 1;
        k_max = std::max({k_max, std::abs(lo), std::abs(hi)});
    }
    const double edge = static_cast<double>(k_max + 1) * spacing;
    plan.occupied_edge_hz = static_cast<float>(edge);

    const double fc = static_cast<double>(cfg.center_freq);
    plan.tx_image_edge_hz = imageEdge(tx_rate, fc, edge);
    plan.rx_image_edge_hz = imageEdge(rx_rate, fc, edge);
    const bool rx_overlap = static_cast<double>(plan.rx_image_edge_hz) <= edge;
    plan.image_overlaps_band =
        rx_overlap || static_cast<double>(plan.tx_image_edge_hz) <= edge;

    plan.cp_samples    = static_cast<float>(ofdm.cpLength());
    plan.spread_budget = kCpFraction * plan.cp_samples;
    const double budget = static_cast<double>(plan.spread_budget);
    const float  pass   = static_cast<float>(edge);

    // ---- RX: rejects the image, so it is sized first -------------------
    // Half the budget, but never less than the image floor.
    const double rx_per_ofdm = rx_rate / ofdm_rate;   // rx samples per OFDM sample
    const double D_rx = std::min(2.0 * fc, rx_rate - 2.0 * fc);
    auto imageRejection = [&](const IQFilterDesign& d) {
        return iqFilterMeanGainDb(d, static_cast<float>(D_rx - edge),
                                  static_cast<float>(D_rx + edge));
    };
    // An automatic filter of length n: passband flat to the edge, the
    // narrowest transition n taps give at kAttenDb (so the length a
    // direction is allowed buys rejection of the neighboring spectrum),
    // reported against the image edge it has to clear.
    auto autoDesign = [&](double rate, float image_edge, size_t n) {
        IQFilterDesign d = designIQLowpass(rate, pass, image_edge, kAttenDb,
                                           0, n);
        const size_t need = iqLowpassLength(
            rate, static_cast<double>(image_edge) - edge, kAttenDb);
        d.forced_length  = false;
        d.required_taps  = need;
        d.length_limited = (need == 0 || n < need);
        return d;
    };

    if (cfg.lpf_taps > 0) {
        plan.rx = designIQLowpass(rx_rate, pass, plan.rx_image_edge_hz,
                                  kAttenDb, 0,
                                  std::min(cfg.lpf_taps, kMaxForcedTaps));
    } else {
        const size_t cap = std::min(oddTapsForSpan(0.5 * budget * rx_per_ofdm),
                                    kMaxAutoTaps);
        auto rxDesign = [&](size_t n) {
            return autoDesign(rx_rate, plan.rx_image_edge_hz, n);
        };
        auto rejects = [&](const IQFilterDesign& d) {
            return imageRejection(d) <= -kMinImageRejectionDb;
        };
        plan.rx = rxDesign(cap);
        if (!rx_overlap && !rejects(plan.rx) && cap < kMaxAutoTaps) {
            // Lengthen past the budget only as far as the image demands:
            // the shortest odd length in (cap, hi] that meets the floor
            // (rejection grows with length, so bisect). A length that
            // reaches kAttenDb at the image edge always meets it.
            size_t lo = cap;
            size_t hi = plan.rx.required_taps;
            if (hi == 0 || hi > kMaxAutoTaps) hi = kMaxAutoTaps;
            hi = std::max(hi, cap + 2) | 1u;
            IQFilterDesign best = rxDesign(hi);
            if (rejects(best)) {
                while (hi - lo > 2) {
                    size_t mid = lo + (hi - lo) / 2;
                    if (mid % 2 == 0) ++mid;
                    if (mid >= hi) break;
                    IQFilterDesign d = rxDesign(mid);
                    if (rejects(d)) { hi = mid; best = std::move(d); }
                    else            { lo = mid; }
                }
            }
            plan.rx = std::move(best);
        }
    }
    plan.rx_image_rejection_db = imageRejection(plan.rx);
    const double rx_span = static_cast<double>(plan.rx.spread()) / rx_per_ofdm;

    // ---- TX: its half of the budget, or the RX filter's span if longer --
    const double tx_per_ofdm = tx_rate / ofdm_rate;
    if (cfg.tx_lpf_taps > 0) {
        plan.tx = designIQLowpass(tx_rate, pass, plan.tx_image_edge_hz,
                                  kAttenDb, 0,
                                  std::min(cfg.tx_lpf_taps, kMaxForcedTaps));
    } else {
        const double share = std::max(0.5 * budget, rx_span);
        plan.tx = autoDesign(tx_rate, plan.tx_image_edge_hz,
                             std::min(oddTapsForSpan(share * tx_per_ofdm),
                                      kMaxAutoTaps));
    }
    const double tx_span = static_cast<double>(plan.tx.spread()) / tx_per_ofdm;

    plan.combined_spread = static_cast<float>(rx_span + tx_span);
    plan.over_budget = plan.combined_spread > plan.spread_budget + 1e-3f;
    return plan;
}

SoundcardModem::SoundcardModem(const ModemConfig& cfg,
                                const OFDMParams& ofdm_params)
    : cfg_(cfg), ofdm_p_(ofdm_params),
      tx_rate_(txRateOf(cfg)),
      rx_rate_(rxRateOf(cfg)),
      ofdm_rate_(ofdmRateOf(cfg, ofdm_params)),
      // Filter lengths and edges follow from where the carriers really are
      // and where the mixing image starts, not from signal_bw: a cutoff at
      // 1.1 x signal_bw / 2 put the transition band on the edge carriers,
      // and making that transition sharp took a filter far longer than the
      // cyclic prefix of the small FFT sizes (see planConverterFilters).
      filter_plan_(planConverterFilters(cfg, ofdm_params)),
      // The mixers are constructed at the rate they actually run at — the
      // playback rate on TX, the capture rate on RX — because both the NCO
      // step and the FIR cutoff are normalized to that rate. Resampling
      // happens on the complex baseband on the other side of each mixer.
      upconv_(txRateOf(cfg),
              std::min(cfg.center_freq,
                       static_cast<float>(txRateOf(cfg)) / 2.f - 1.f)),
      // Complex loopback never runs the mixers; the plan is then inactive
      // and its empty RX design makes this a pass-through.
      downconv_(rxRateOf(cfg),
                std::min(cfg.center_freq,
                         static_cast<float>(rxRateOf(cfg)) / 2.f - 1.f),
                filter_plan_.rx),
      agc_(rxRateOf(cfg), cfg.agc),
      dc_blocker_(),
      iq_balance_(cfg.enable_iq_balance ? IQBalanceConfig{}
                                         : IQBalanceConfig{0.f, 1e-6f, false}),
      squelch_(cfg.squelch),
      tx_ramp_(cfg.tx_ramp_samples),
      tx_ring_(static_cast<size_t>(txRateOf(cfg) * cfg.tx_ring_seconds)),
      rx_ring_(rxRateOf(cfg) * 2),       // 2 seconds buffer
      loopback_ring_(static_cast<size_t>(std::max(txRateOf(cfg), rxRateOf(cfg)) * cfg.tx_ring_seconds))
{
    // Configure DC blocker pole based on requested cutoff. It sits on the
    // captured passband, so the cutoff is normalized to the CAPTURE rate.
    if (cfg.enable_dc_blocker) {
        dc_blocker_.setCutoff(cfg.dc_blocker_cutoff_hz,
                              static_cast<float>(rx_rate_));
    }

    // Gain updates land on OFDM symbol boundaries: the AGC block is one
    // symbol long, expressed in capture-rate samples.
    setAgcBlockSize(0);

    // Build polyphase resamplers if the OFDM rate differs from the audio rate.
    // Per-direction sample rates are honored: tx_sample_rate / rx_sample_rate
    // override the unified `sample_rate` for the corresponding direction so a
    // playback device at 192 kHz and a capture device at 96 kHz can coexist.
    if (cfg.enable_resampler) {
        const uint32_t ofdm_rate = ofdm_rate_;
        const uint32_t tx_rate   = tx_rate_;
        const uint32_t rx_rate   = rx_rate_;
        auto gcd = [](uint32_t a, uint32_t b) {
            while (b) { uint32_t t = b; b = a % b; a = t; }
            return a;
        };
        // Bound L/M after GCD reduction. A near-but-coprime rate pair
        // (e.g. 48000/44101, gcd=1) would otherwise build an L≈44101-tap
        // polyphase filter and an n_in·L intermediate per call — an OOM /
        // stall. Approximate the ratio with a continued-fraction rational
        // whose terms are capped, logging the residual rate error. (The
        // GUI file-load path already guards this; the modem ctor did not.)
        constexpr uint32_t LM_CAP = 2048;
        auto boundRatio = [](uint32_t num, uint32_t den,
                             uint32_t cap) -> std::pair<uint32_t,uint32_t> {
            if (num <= cap && den <= cap) return {num, den};
            double x = static_cast<double>(num) / static_cast<double>(den);
            uint32_t p0 = 0, q0 = 1, p1 = 1, q1 = 0;  // CF convergents
            double v = x;
            for (int it = 0; it < 64; ++it) {
                double fl = std::floor(v);
                uint32_t a = static_cast<uint32_t>(fl);
                uint32_t p2 = a * p1 + p0, q2 = a * q1 + q0;
                if (p2 > cap || q2 > cap || p2 == 0) break;
                p0 = p1; q0 = q1; p1 = p2; q1 = q2;
                double frac = v - fl;
                if (frac < 1e-9) break;
                v = 1.0 / frac;
            }
            if (p1 == 0 || q1 == 0) return { std::min(num, cap), std::min(den, cap) };
            return {p1, q1};
        };
        auto makeResampler = [&](uint32_t up, uint32_t down, const char* dir)
                -> std::unique_ptr<RationalResampler> {
            uint32_t g = gcd(up, down);
            uint32_t L = up / g, M = down / g;
            if (L > LM_CAP || M > LM_CAP) {
                auto [L2, M2] = boundRatio(L, M, LM_CAP);
                std::fprintf(stderr,
                    "[modem] %s resampler L/M (%u/%u) exceeds cap %u; using "
                    "bounded approximation %u/%u (residual rate error ~%.3f%%)\n",
                    dir, L, M, LM_CAP, L2, M2,
                    100.0 * std::fabs((double)L2 / M2 - (double)L / M) /
                        ((double)L / M));
                L = L2; M = M2;
            }
            return std::make_unique<RationalResampler>(L, M);
        };
        if (ofdm_rate > 0 && tx_rate != ofdm_rate) {
            tx_resampler_ = makeResampler(tx_rate, ofdm_rate, "TX");
        }
        if (ofdm_rate > 0 && rx_rate != ofdm_rate) {
            rx_resampler_ = makeResampler(ofdm_rate, rx_rate, "RX");
        }
    }
    // Skip IQ path validation in complex baseband loopback mode
    if (!cfg.complex_loopback) {
        // Validate against the mixing rates, not against cfg.sample_rate:
        // the carrier lives in the playback stream on TX and in the capture
        // stream on RX, so it has to fit under BOTH Nyquists.
        float nyquist = std::min(static_cast<float>(tx_rate_),
                                 static_cast<float>(rx_rate_)) / 2.0f;
        if (cfg.center_freq >= nyquist) {
            throw std::invalid_argument("Center freq must be < Nyquist");
        }

        // The carriers occupy [fc + low, fc + high] (band edges of the run
        // list, which need not be symmetric about fc); the declared signal_bw
        // (0 = auto) is a symmetric width about fc. Every edge of the wider
        // of the two must be inside (0, Nyquist): the allocation keeps a
        // minimum carrier count, so at small FFT sizes the carriers can span
        // more than signal_bw asks for, and it is the carriers that must not
        // fold through DC or Nyquist.
        const BandEdges edges = occupiedBandEdgesHz(ofdm_params);
        const float occupied = static_cast<float>(edges.high_hz - edges.low_hz);
        const float half_decl = cfg.signal_bw * 0.5f;
        const float band_lo = std::min(cfg.center_freq - half_decl,
                                       cfg.center_freq + static_cast<float>(edges.low_hz));
        const float band_hi = std::max(cfg.center_freq + half_decl,
                                       cfg.center_freq + static_cast<float>(edges.high_hz));
        if (band_lo < 0.f || band_hi > nyquist) {
            throw std::invalid_argument(
                "Signal bandwidth exceeds available passband around center freq");
        }
        if (cfg.signal_bw > 0.f &&
            occupied > cfg.signal_bw + static_cast<float>(
                           ofdm_rate_ / std::max<uint32_t>(ofdm_params.fft_size, 1))) {
            std::fprintf(stderr,
                "[modem] the OFDM allocation occupies %.0f Hz, more than the "
                "configured signal bandwidth of %.0f Hz (minimum carrier "
                "count at FFT %u); the transmitted band is the wider one\n",
                static_cast<double>(occupied),
                static_cast<double>(cfg.signal_bw),
                static_cast<unsigned>(ofdm_params.fft_size));
        }

        // Baseband lowpass ahead of the upconverter (empty = none). Not
        // installed in complex loopback: no real passband exists there.
        upconv_.setLPF(filter_plan_.tx);
    }

    // Keying geometry. The ramp is cfg.tx_ramp_samples at the OFDM rate, so
    // it lasts the same time at the transmit rate. The lead-in covers the
    // ramp and the span of the transmit filters (taps at the transmit rate,
    // plus the resampler's span), in whole periods of the short training
    // block (N/4 samples), so the filters have settled by the time the first
    // sample of the first buffer arrives.
    if (cfg.enable_tx_ramp && !cfg.complex_loopback) {
        const double ratio = static_cast<double>(tx_rate_) /
                             static_cast<double>(std::max<uint32_t>(ofdm_rate_, 1));
        tx_ramp_len_ = std::max<size_t>(1, static_cast<size_t>(std::llround(
            static_cast<double>(cfg.tx_ramp_samples) * ratio)));
        tx_ramp_.setRampSamples(static_cast<uint32_t>(tx_ramp_len_));
        size_t span = filter_plan_.active ? filter_plan_.tx.length() : 0;
        if (tx_resampler_)
            span += static_cast<size_t>(std::ceil(
                2.0 * tx_resampler_->groupDelayHighRate() /
                static_cast<double>(tx_resampler_->M()))) + 1;
        tx_span_ = span;
        const size_t period = std::max<size_t>(1, ofdm_params.fft_size / 4);
        const double need = std::ceil(static_cast<double>(tx_ramp_len_ + tx_span_) / ratio);
        lead_in_periods_ = std::max<size_t>(
            1, static_cast<size_t>(std::ceil(need / static_cast<double>(period))));
    }

    // Squelch delay line: attack plus five level-estimator time constants, so
    // a sample that was part of the burst when the gate opened is still in
    // the line.
    if (cfg.enable_rx_squelch && cfg.squelch.enabled) {
        if (!(cfg.squelch.ema_alpha > 0.f && cfg.squelch.ema_alpha <= 1.f))
            throw std::invalid_argument(
                "The squelch level smoothing (ema_alpha) must be above 0 and at most 1");
        if (cfg.squelch.attack_samples == 0)
            throw std::invalid_argument("The squelch attack must be at least one sample");
        sq_delay_ = static_cast<size_t>(cfg.squelch.attack_samples) +
                    5 * static_cast<size_t>(std::ceil(1.0 / static_cast<double>(cfg.squelch.ema_alpha)));
        sq_hist_.assign(sq_delay_, 0.f);
    }
}

size_t SoundcardModem::txLeadInSamples() const {
    if (!cfg_.enable_tx_ramp || !cfg_.enable_tx_lead_in || cfg_.complex_loopback) return 0;
    const size_t period = std::max<size_t>(1, ofdm_p_.fft_size / 4);
    return static_cast<size_t>(std::llround(
        static_cast<double>(lead_in_periods_ * period) *
        static_cast<double>(tx_rate_) / static_cast<double>(std::max<uint32_t>(ofdm_rate_, 1))));
}

size_t SoundcardModem::txLeadOutSamples() const {
    if (!cfg_.enable_tx_ramp || cfg_.complex_loopback) return 0;
    return tx_span_ + tx_ramp_len_;
}

SoundcardModem::~SoundcardModem() = default;

// =========================================================================
// Loopback channel model
// =========================================================================

namespace {

// Zeroth-order modified Bessel function (power series; converges for the
// arguments a Kaiser window of beta <= 14 uses).
double besselI0(double x) {
    double sum = 1.0, term = 1.0;
    const double q = 0.25 * x * x;
    for (int k = 1; k < 60; ++k) {
        term *= q / (static_cast<double>(k) * static_cast<double>(k));
        sum += term;
        if (term < 1e-18 * sum) break;
    }
    return sum;
}

constexpr double kChannelKaiserBeta = 9.0;
constexpr double kChannelCutoff     = 0.46;   // cycles per sample

constexpr double kPi = 3.14159265358979323846;

// Streaming FIR: out[i] = sum_k h[k] * x[i - (taps - 1) + k], the causal
// convolution with the newest sample multiplied by h[taps - 1]. The designs
// below index h[k] by n = half - k, the lag of that sample behind the center
// tap, so y[t] = sum_n c[n] x[t - n] with c the ideal response; the output is
// then the ideal filter's output delayed by `half` samples.
class StreamFir {
public:
    StreamFir() = default;
    explicit StreamFir(std::vector<float> h)
        : h_(std::move(h)), carry_(h_.size() - 1, 0.f) {}
    size_t delay() const { return (h_.size() - 1) / 2; }
    // `delayed`, when not null, receives the input delayed by delay() samples
    // (the sample at the center tap), aligned with `out`.
    void run(const float* in, size_t n, float* out, float* delayed = nullptr) {
        const size_t taps = h_.size();
        buf_.assign(carry_.begin(), carry_.end());
        buf_.insert(buf_.end(), in, in + n);
        for (size_t i = 0; i < n; ++i) {
            const float* x = &buf_[i];
            float acc = 0.f;
            for (size_t k = 0; k < taps; ++k) acc += h_[k] * x[k];
            out[i] = acc;
            if (delayed) delayed[i] = x[delay()];
        }
        carry_.assign(buf_.end() - static_cast<ptrdiff_t>(taps - 1), buf_.end());
    }
private:
    std::vector<float> h_;
    std::vector<float> carry_;
    std::vector<float> buf_;
};

double kaiserWin(double u, double beta, double i0beta) {   // |u| < 1
    if (std::fabs(u) >= 1.0) return 0.0;
    return besselI0(beta * std::sqrt(1.0 - u * u)) / i0beta;
}

std::vector<float> designLowpass(size_t half, double cutoff_cycles, double beta) {
    const double i0b = besselI0(beta);
    std::vector<float> h(2 * half + 1);
    for (size_t k = 0; k < h.size(); ++k) {
        const double x = static_cast<double>(k) - static_cast<double>(half);
        const double a = 2.0 * cutoff_cycles * x;
        const double sinc = (std::fabs(a) < 1e-12) ? 1.0 : std::sin(kPi * a) / (kPi * a);
        h[k] = static_cast<float>(2.0 * cutoff_cycles * sinc *
                                  kaiserWin(x / static_cast<double>(half + 1), beta, i0b));
    }
    return h;
}

// Ideal Hilbert transformer c[n] = 2 / (pi n) for odd n, 0 for even n.
std::vector<float> designHilbert(size_t half, double beta) {
    const double i0b = besselI0(beta);
    std::vector<float> h(2 * half + 1, 0.f);
    for (size_t k = 0; k < h.size(); ++k) {
        const long n = static_cast<long>(half) - static_cast<long>(k);
        if (n % 2 == 0) continue;
        h[k] = static_cast<float>(2.0 / (kPi * static_cast<double>(n)) *
            kaiserWin(static_cast<double>(n) / static_cast<double>(half + 1), beta, i0b));
    }
    return h;
}

// Ideal differentiator H(w) = j w (w in rad/sample): c[n] = cos(pi n) / n for
// n != 0, c[0] = 0.
std::vector<float> designDifferentiator(size_t half, double beta) {
    const double i0b = besselI0(beta);
    std::vector<float> h(2 * half + 1, 0.f);
    for (size_t k = 0; k < h.size(); ++k) {
        const long n = static_cast<long>(half) - static_cast<long>(k);
        if (n == 0) continue;
        const double sgn = (n % 2 == 0) ? 1.0 : -1.0;
        h[k] = static_cast<float>(sgn / static_cast<double>(n) *
            kaiserWin(static_cast<double>(n) / static_cast<double>(half + 1), beta, i0b));
    }
    return h;
}

constexpr size_t kAudioHalf = 127;
constexpr size_t kHilbertHalf = 127;
constexpr size_t kDiffHalf = 64;

// Band-limited audio noise: white Gaussian noise through a Kaiser lowpass
// (-6 dB at 15 kHz) and a 2nd-order Butterworth highpass at 50 Hz, scaled so
// the output RMS is `level` (the highpass removes a negligible share of the
// power, so the scaling uses the lowpass noise gain only).
class AudioNoise {
public:
    AudioNoise(double fs, double level, uint32_t seed) : rng_(seed) {
        const std::vector<float> h = designLowpass(kAudioHalf, 15000.0 / fs, 8.0);
        lp_ = StreamFir(h);
        double e = 0.0;
        for (float c : h) e += static_cast<double>(c) * c;
        sigma_ = static_cast<float>(level / std::sqrt(e));
        const double w0 = 2.0 * kPi * 50.0 / fs, q = 0.70710678118654752;
        const double al = std::sin(w0) / (2.0 * q), c = std::cos(w0);
        const double a0 = 1.0 + al;
        b0_ = (1.0 + c) / 2.0 / a0; b1_ = -(1.0 + c) / a0; b2_ = b0_;
        a1_ = -2.0 * c / a0; a2_ = (1.0 - al) / a0;
    }
    void generate(size_t n, std::vector<float>& out) {
        white_.resize(n);
        for (float& w : white_) w = sigma_ * nd_(rng_);
        out.resize(n);
        lp_.run(white_.data(), n, out.data());
        for (size_t i = 0; i < n; ++i) {
            const double x = out[i];
            const double y = b0_ * x + z1_;
            z1_ = b1_ * x - a1_ * y + z2_;
            z2_ = b2_ * x - a2_ * y;
            out[i] = static_cast<float>(y);
        }
    }
private:
    std::mt19937 rng_;
    std::normal_distribution<float> nd_{0.f, 1.f};   // kept across calls: the stream must not depend on block sizes
    StreamFir lp_;
    float sigma_ = 0.f;
    double b0_ = 0, b1_ = 0, b2_ = 0, a1_ = 0, a2_ = 0, z1_ = 0.0, z2_ = 0.0;
    std::vector<float> white_;
};

constexpr double kRdsBitRate = 1187.5;
constexpr double kRdsHalfWidthHz = 2400.0;

} // namespace

struct LoopbackChannel::Impairments {
    double fs = 0.0;
    // frequency shift
    double shift_hz = 0.0;
    double shift_phase = 0.0;
    double ramp_hz_s = 0.0;       // freq_shift_ramp_hz_per_s
    double shift_dth = 0.0;       // phase step per sample now, rad (carried across calls)
    bool   shift_on = false;      // a shift or a ramp is set
    StreamFir hilbert;
    std::vector<float> hil_out, hil_delayed;
    // composite
    FmCompositeConfig comp;
    std::unique_ptr<AudioNoise> mono, lmr;
    std::mt19937 rds_rng;
    double pilot_phase = 0.0;      // radians, wrapped to [0, 2 pi)
    double rds_sym = 0.0;          // position in the current bit, [0, 1)
    float rds_bit = 1.f;
    std::vector<float> mono_buf, lmr_buf;
    // rising noise
    double fm_density = 0.0;
    StreamFir diff;
    float fm_sigma = 0.f;
    std::mt19937 fm_rng;
    std::normal_distribution<float> fm_nd{0.f, 1.f};
    std::vector<float> fm_white, fm_out;

    explicit Impairments(const LoopbackChannelConfig& c)
        : fs(c.sample_rate_hz), shift_hz(c.freq_shift_hz), ramp_hz_s(c.freq_shift_ramp_hz_per_s),
          shift_on(c.freq_shift_hz != 0.0 || c.freq_shift_ramp_hz_per_s != 0.0), comp(c.composite),
          rds_rng(c.seed + 3u), fm_density(c.fm_noise_density), fm_rng(c.seed + 4u) {
        // Phase of output sample n: 2 pi (f0 n / fs + r (n / fs)^2 / 2), so its
        // step from n to n + 1 is 2 pi f0 / fs + 2 pi r (2 n + 1) / (2 fs^2).
        shift_dth = 2.0 * kPi * shift_hz / fs + kPi * ramp_hz_s / (fs * fs);
        if (shift_on) hilbert = StreamFir(designHilbert(kHilbertHalf, 8.0));
        if (comp.mono_level > 0.0)
            mono = std::make_unique<AudioNoise>(fs, comp.mono_level, c.seed + 1u);
        if (comp.stereo_level > 0.0)
            lmr = std::make_unique<AudioNoise>(fs, comp.stereo_level, c.seed + 2u);
        if (fm_density != 0.0) {
            diff = StreamFir(designDifferentiator(kDiffHalf, 8.0));
            // White noise of variance v per sample has a one-sided density
            // 2 v / fs per Hz; the differentiator has |H| = 2 pi f / fs, so
            // the density at f_ref is (2 v / fs) (2 pi f_ref / fs)^2, set equal
            // to fm_density^2.
            const double w = 2.0 * kPi * c.fm_noise_ref_hz / fs;
            const double v = fm_density * fm_density * fs / (2.0 * w * w);
            fm_sigma = static_cast<float>(std::sqrt(v));
        }
    }

    void apply(std::vector<float>& x) {
        const size_t n = x.size();
        if (n == 0) return;
        if (shift_on) {
            hil_out.resize(n); hil_delayed.resize(n);
            hilbert.run(x.data(), n, hil_out.data(), hil_delayed.data());
            const double ddth = 2.0 * kPi * ramp_hz_s / (fs * fs);   // the ramp's change of step per sample
            for (size_t i = 0; i < n; ++i) {
                // Re{(x + j H{x}) e^{j theta}} = x cos(theta) - H{x} sin(theta)
                x[i] = static_cast<float>(hil_delayed[i] * std::cos(shift_phase) -
                                          hil_out[i] * std::sin(shift_phase));
                shift_phase += shift_dth;
                shift_dth += ddth;
                if (shift_phase > kPi) shift_phase -= 2.0 * kPi;
                else if (shift_phase < -kPi) shift_phase += 2.0 * kPi;
            }
            if (!(std::fabs(shift_dth) < kPi))
                throw std::runtime_error(
                    "LoopbackChannel: the frequency ramp has carried the shift to half the sample rate or more");
        }
        if (comp.active()) {
            if (mono) mono->generate(n, mono_buf);
            if (lmr) lmr->generate(n, lmr_buf);
            const double dth = 2.0 * kPi * 19000.0 / fs;
            const double dsym = kRdsBitRate / fs;
            for (size_t i = 0; i < n; ++i) {
                double v = 0.0;
                if (mono) v += mono_buf[i];
                if (comp.pilot_level > 0.0) v += comp.pilot_level * std::sin(pilot_phase);
                if (lmr) v += lmr_buf[i] * std::sin(2.0 * pilot_phase);
                if (comp.rds_level > 0.0) {
                    v += comp.rds_level * rds_bit * std::sin(2.0 * kPi * rds_sym) *
                         std::sin(3.0 * pilot_phase);
                    rds_sym += dsym;
                    if (rds_sym >= 1.0) {
                        rds_sym -= 1.0;
                        rds_bit = (rds_rng() & 1u) ? 1.f : -1.f;
                    }
                }
                pilot_phase += dth;
                if (pilot_phase >= 2.0 * kPi) pilot_phase -= 2.0 * kPi;
                x[i] += static_cast<float>(v);
            }
        }
        if (fm_density != 0.0) {
            fm_white.resize(n); fm_out.resize(n);
            for (float& w : fm_white) w = fm_sigma * fm_nd(fm_rng);
            diff.run(fm_white.data(), n, fm_out.data());
            for (size_t i = 0; i < n; ++i) x[i] += fm_out[i];
        }
    }
};

LoopbackChannel::LoopbackChannel(const LoopbackChannelConfig& cfg)
    : cfg_(cfg), rng_(cfg.seed) {
    if (!(cfg_.delay_samples >= 0.0) || cfg_.delay_samples > 1.0e6)
        throw std::invalid_argument("LoopbackChannel: delay_samples out of range");
    if (!(std::fabs(cfg_.clock_ppm) < 1.0e5))
        throw std::invalid_argument("LoopbackChannel: clock_ppm out of range");

    step_ = 1.0 / (1.0 + cfg_.clock_ppm * 1e-6);

    // Frequency shift, composite and rising noise are defined in Hz and need
    // the rate; refuse what cannot be built rather than alias or guess.
    const FmCompositeConfig& cp = cfg_.composite;
    if (cp.active() || cfg_.freq_shift_hz != 0.0 || cfg_.freq_shift_ramp_hz_per_s != 0.0 ||
        cfg_.fm_noise_density != 0.0) {
        const double fs = cfg_.sample_rate_hz;
        if (!(fs > 0.0) || !std::isfinite(fs))
            throw std::invalid_argument(
                "LoopbackChannel: sample_rate_hz must be above 0 for the "
                "frequency shift, composite and rising-noise impairments");
        const double nyq = 0.5 * fs;
        const double lv[4]  = {cp.mono_level, cp.pilot_level, cp.stereo_level, cp.rds_level};
        const double top[4] = {15000.0, 19000.0, 53000.0, 57000.0 + kRdsHalfWidthHz};
        const char*  nm[4]  = {"mono", "pilot", "stereo", "rds"};
        for (int i = 0; i < 4; ++i) {
            if (!(lv[i] >= 0.0) || !(lv[i] <= 1.0))
                throw std::invalid_argument(std::string("LoopbackChannel: composite ") +
                                            nm[i] + " level must be in [0, 1]");
            if (lv[i] > 0.0 && top[i] >= nyq)
                throw std::invalid_argument(std::string("LoopbackChannel: composite ") +
                    nm[i] + " component reaches " + std::to_string(top[i]) +
                    " Hz, at or above half the sample rate (" +
                    std::to_string(nyq) + " Hz)");
        }
        if (!std::isfinite(cfg_.freq_shift_hz) || std::fabs(cfg_.freq_shift_hz) >= nyq)
            throw std::invalid_argument(
                "LoopbackChannel: freq_shift_hz must be finite and below half the sample rate");
        if (!std::isfinite(cfg_.freq_shift_ramp_hz_per_s))
            throw std::invalid_argument("LoopbackChannel: freq_shift_ramp_hz_per_s must be finite");
        if (cfg_.fm_noise_density != 0.0) {
            if (!(cfg_.fm_noise_density > 0.0) || !std::isfinite(cfg_.fm_noise_density))
                throw std::invalid_argument("LoopbackChannel: fm_noise_density must be above 0");
            if (!(cfg_.fm_noise_ref_hz > 0.0) || !(cfg_.fm_noise_ref_hz < nyq))
                throw std::invalid_argument(
                    "LoopbackChannel: fm_noise_ref_hz must be above 0 and below half the sample rate");
        }
        imp_ = std::make_unique<Impairments>(cfg_);
    }

    // Polyphase kernel: row p holds h(x) for x = (t - HALF + 1) - p / kPhases,
    // t = 0 .. 2 * HALF - 1, h(x) = 2 fc sinc(2 fc x) kaiser(x / HALF).
    const size_t taps = 2 * kHalfTaps;
    table_.assign(kPhases * taps, 0.f);
    const double pi = 3.14159265358979323846;
    const double i0b = besselI0(kChannelKaiserBeta);
    for (size_t p = 0; p < kPhases; ++p) {
        const double frac = static_cast<double>(p) / static_cast<double>(kPhases);
        for (size_t t = 0; t < taps; ++t) {
            const double x = static_cast<double>(t) -
                             static_cast<double>(kHalfTaps) + 1.0 - frac;
            const double u = x / static_cast<double>(kHalfTaps);
            double h = 0.0;
            if (std::fabs(u) < 1.0) {
                const double a = 2.0 * kChannelCutoff * x;
                const double sinc = (std::fabs(a) < 1e-12)
                    ? 1.0 : std::sin(pi * a) / (pi * a);
                const double w = besselI0(kChannelKaiserBeta *
                                          std::sqrt(1.0 - u * u)) / i0b;
                h = 2.0 * kChannelCutoff * sinc * w;
            }
            table_[p * taps + t] = static_cast<float>(h);
        }
    }

    // Start with zeros ahead of the stream so the first outputs, which read
    // before the first input sample (the delay, the window's left half), see
    // silence. out(m) = in(m * step - delay).
    const int64_t zeros = static_cast<int64_t>(kHalfTaps) +
                          static_cast<int64_t>(std::ceil(cfg_.delay_samples)) + 2;
    hist_.assign(static_cast<size_t>(zeros), 0.f);
    hist_base_ = -zeros;
    const double start = -cfg_.delay_samples;
    pos_int_  = static_cast<int64_t>(std::floor(start));
    pos_frac_ = start - static_cast<double>(pos_int_);
}

void LoopbackChannel::process(const float* in, size_t count,
                              std::vector<float>& out) {
    out.clear();
    n_in_ += count;

    for (size_t i = 0; i < count; ++i) {
        if (in[i] != 0.f) {
            sig_energy_ += static_cast<double>(in[i]) * static_cast<double>(in[i]);
            ++sig_count_;
        }
    }
    hist_.insert(hist_.end(), in, in + count);

    const size_t taps = 2 * kHalfTaps;
    const int64_t end_idx = hist_base_ + static_cast<int64_t>(hist_.size());
    out.reserve(count + 4);
    while (pos_int_ + static_cast<int64_t>(kHalfTaps) < end_idx) {
        size_t phase = static_cast<size_t>(pos_frac_ * static_cast<double>(kPhases) + 0.5);
        int64_t i0 = pos_int_;
        if (phase >= kPhases) { phase = 0; ++i0; }
        const int64_t first = i0 - static_cast<int64_t>(kHalfTaps) + 1 - hist_base_;
        if (first < 0 || first + static_cast<int64_t>(taps) >
                         static_cast<int64_t>(hist_.size()))
            break;   // the next instant needs the next block
        const float* h = &table_[phase * taps];
        const float* x = &hist_[static_cast<size_t>(first)];
        float acc = 0.f;
        for (size_t t = 0; t < taps; ++t) acc += h[t] * x[t];
        out.push_back(acc);

        // Advance by one output interval: whole sample first, then the
        // difference of the step from one, so no precision is lost on the
        // large integer part.
        ++pos_int_;
        pos_frac_ += step_ - 1.0;
        const double k = std::floor(pos_frac_);
        pos_int_  += static_cast<int64_t>(k);
        pos_frac_ -= k;
    }
    n_out_ += out.size();
    if (imp_) imp_->apply(out);

    // Drop what no later output can read.
    const int64_t keep_from = pos_int_ - static_cast<int64_t>(kHalfTaps) + 1;
    if (keep_from > hist_base_) {
        const size_t drop = std::min(static_cast<size_t>(keep_from - hist_base_),
                                     hist_.size());
        hist_.erase(hist_.begin(), hist_.begin() + static_cast<ptrdiff_t>(drop));
        hist_base_ += static_cast<int64_t>(drop);
    }

    if (cfg_.snr_db > -100.0 && sig_energy_ > 0.0 && !out.empty()) {
        const double p_sig = sig_energy_ / static_cast<double>(sig_count_);
        const double snr_lin = std::pow(10.0, cfg_.snr_db / 10.0);
        const float sigma = static_cast<float>(std::sqrt(p_sig / snr_lin));
        std::normal_distribution<float> dist(0.f, sigma);
        for (float& s : out) s += dist(rng_);
    }
}

LoopbackChannel::~LoopbackChannel() = default;
LoopbackChannel::LoopbackChannel(LoopbackChannel&&) noexcept = default;
LoopbackChannel& LoopbackChannel::operator=(LoopbackChannel&&) noexcept = default;

void SoundcardModem::setLoopbackChannel(const LoopbackChannelConfig& cfg_in) {
    LoopbackChannelConfig cfg = cfg_in;
    if (cfg.sample_rate_hz == 0.0)
        cfg.sample_rate_hz = static_cast<double>(txRateOf(cfg_));
    if (cfg.active())
        loopback_channel_ = std::make_unique<LoopbackChannel>(cfg);
    else
        loopback_channel_.reset();
}

size_t SoundcardModem::transmit(const ComplexBuf& baseband) {
    // Complex baseband loopback: store complex samples directly
    if (cfg_.complex_loopback) {
        complex_loopback_buf_.insert(complex_loopback_buf_.end(),
                                      baseband.begin(), baseband.end());
        complex_unnoised_ += baseband.size();
        // Cap growth: if RX under-drains (TX outpaces receive()), drop the
        // oldest so this can't grow without bound (the passband loopback uses
        // a fixed RingBuffer; the complex path had no equivalent guard).
        constexpr size_t CPLX_LOOPBACK_CAP = 1u << 20;   // ~1M samples
        if (complex_loopback_buf_.size() > CPLX_LOOPBACK_CAP) {
            complex_loopback_buf_.erase(
                complex_loopback_buf_.begin(),
                complex_loopback_buf_.begin() +
                static_cast<ptrdiff_t>(complex_loopback_buf_.size() - CPLX_LOOPBACK_CAP));
        }
        complex_unnoised_ = std::min(complex_unnoised_, complex_loopback_buf_.size());
        return baseband.size();
    }

    // Key-up: a lead-in of short training periods goes ahead of the burst, and
    // the ramp shapes the lead-in. The ramp then never multiplies a frame
    // sample. The lead-in repeats one period of the burst's own short block
    // (the second period, which a windowed first period cannot disturb), so
    // it is the same signal, at the same level, the preamble goes on with.
    const ComplexBuf* in = &baseband;
    ComplexBuf joined;
    if (cfg_.enable_tx_ramp) {
        if (!tx_keyed_) {
            tx_keyed_ = true;
            const size_t P = std::max<size_t>(1, ofdm_p_.fft_size / 4);
            bool short_block = cfg_.enable_tx_lead_in && baseband.size() >= 3 * P;
            if (short_block) {
                float peak = 0.f;
                for (size_t i = P; i < 3 * P; ++i)
                    peak = std::max(peak, std::abs(baseband[i]));
                const float tol = 1e-4f * peak;
                for (size_t i = P; i < 2 * P && short_block; ++i)
                    if (std::abs(baseband[i] - baseband[i + P]) > tol) short_block = false;
                if (peak <= 0.f) short_block = false;
            }
            if (short_block) {
                joined.reserve(lead_in_periods_ * P + baseband.size());
                for (size_t r = 0; r < lead_in_periods_; ++r)
                    joined.insert(joined.end(), baseband.begin() + static_cast<ptrdiff_t>(P),
                                  baseband.begin() + static_cast<ptrdiff_t>(2 * P));
                joined.insert(joined.end(), baseband.begin(), baseband.end());
                in = &joined;
            } else if (cfg_.enable_tx_lead_in) {
                ++keyups_without_lead_in_;
            }
        }
        // The last symbol body, for the lead-out.
        const size_t N = std::max<size_t>(1, ofdm_p_.fft_size);
        if (baseband.size() >= N) {
            tx_tail_.assign(baseband.end() - static_cast<ptrdiff_t>(N), baseband.end());
        } else {
            tx_tail_.insert(tx_tail_.end(), baseband.begin(), baseband.end());
            if (tx_tail_.size() > N)
                tx_tail_.erase(tx_tail_.begin(),
                               tx_tail_.begin() + static_cast<ptrdiff_t>(tx_tail_.size() - N));
        }
    }

    // Resample the COMPLEX BASEBAND from the OFDM rate to the playback
    // rate, then upconvert at the playback rate (see shapeToPassband).
    std::vector<float> passband;
    shapeToPassband(*in, passband);

    if (cfg_.enable_tx_ramp) {
        tx_ramp_.setKey(true);
        for (size_t i = 0; i < passband.size() && !tx_ramp_.isOn(); ++i)
            passband[i] *= tx_ramp_.step();
    }

    return writePassband(passband);
}

void SoundcardModem::shapeToPassband(const ComplexBuf& baseband,
                                     std::vector<float>& passband) {
    // Doing the rate change on the real passband instead (upconvert, then
    // resample) leaves the NCO stepping at cfg.sample_rate while running on
    // an OFDM-rate stream, so the emitted carrier lands at
    // center_freq * ofdm_rate / audio_rate and the anti-alias filter is
    // applied against the wrong Nyquist.
    const ComplexBuf* src = &baseband;
    if (tx_resampler_) {
        const size_t L = tx_resampler_->L();
        resample_scratch_.assign(tx_resampler_->outputCount(baseband.size())
                                     + L + 16, ComplexSample(0.f, 0.f));
        size_t n = tx_resampler_->process(baseband.data(), baseband.size(),
                                          resample_scratch_.data());
        resample_scratch_.resize(n);
        src = &resample_scratch_;
    }
    upconv_.upconvert(*src, passband);
}

size_t SoundcardModem::writePassband(const std::vector<float>& passband) {
    if (cfg_.loopback) {
        const size_t w = loopback_ring_.write(passband.data(), passband.size());
        passband_unnoised_ += w;
        return w;
    }
    return tx_ring_.write(passband.data(), passband.size());
}

void SoundcardModem::endTransmission() {
    if (!cfg_.enable_tx_ramp || cfg_.complex_loopback || !tx_keyed_) return;

    // Lead-out: the converter span (the last frame samples still inside the
    // filters come out here, unramped), then the ramp down. The signal that
    // carries them is the cyclic continuation of the last symbol body, so
    // the filters see no step at the end of the last frame.
    const size_t need = tx_span_ + tx_ramp_len_;
    std::vector<float> tail;
    if (tx_tail_.empty()) {
        tail.assign(need, 0.f);
    } else {
        const double ratio = static_cast<double>(tx_rate_) /
                             static_cast<double>(std::max<uint32_t>(ofdm_rate_, 1));
        const size_t m = tx_tail_.size();
        size_t k = 0;
        ComplexBuf cont;
        std::vector<float> chunk;
        for (int it = 0; it < 16 && tail.size() < need; ++it) {
            const size_t want = static_cast<size_t>(std::ceil(
                static_cast<double>(need - tail.size()) / ratio)) + 2;
            cont.resize(want);
            for (size_t i = 0; i < want; ++i) cont[i] = tx_tail_[(k + i) % m];
            k += want;
            shapeToPassband(cont, chunk);
            tail.insert(tail.end(), chunk.begin(), chunk.end());
        }
        if (tail.size() < need)
            throw std::logic_error("SoundcardModem::endTransmission: the lead-out came out shorter than planned");
        tail.resize(need);
    }
    tx_ramp_.setKey(false);
    for (size_t i = tx_span_; i < need; ++i) tail[i] *= tx_ramp_.step();
    writePassband(tail);

    // The next key-up starts from silence.
    tx_ramp_.reset(false);
    upconv_.reset();
    if (tx_resampler_) tx_resampler_->reset();
    tx_tail_.clear();
    tx_keyed_ = false;
}

size_t SoundcardModem::transmitRaw(const float* samples, size_t count) {
    if (cfg_.loopback) {
        const size_t w = loopback_ring_.write(samples, count);
        passband_unnoised_ += w;
        return w;
    } else {
        return tx_ring_.write(samples, count);
    }
}

ComplexBuf SoundcardModem::receive(size_t max_samples) {
    input_level_ = InputLevel{};
    // Complex baseband loopback: return complex samples directly
    if (cfg_.complex_loopback) {
        size_t n = std::min(max_samples, complex_loopback_buf_.size());
        ComplexBuf result(complex_loopback_buf_.begin(),
                          complex_loopback_buf_.begin() + static_cast<ptrdiff_t>(n));
        complex_loopback_buf_.erase(complex_loopback_buf_.begin(),
                                     complex_loopback_buf_.begin() + static_cast<ptrdiff_t>(n));
        complex_unnoised_ = std::min(complex_unnoised_, complex_loopback_buf_.size());
        return result;
    }

    // Read real passband from RX ring
    std::vector<float> passband(max_samples);
    size_t got;

    if (cfg_.loopback) {
        got = loopback_ring_.read(passband.data(), max_samples);
        passband_unnoised_ = std::min(passband_unnoised_, loopback_ring_.available());
    } else {
        got = rx_ring_.read(passband.data(), max_samples);
    }

    if (got == 0) return {};
    passband.resize(got);

    // The channel model sits between the ring and the receive chain, on the
    // real samples, as the second sound card's capture would deliver them.
    if (cfg_.loopback && loopback_channel_) {
        loopback_channel_->process(passband.data(), passband.size(), channel_scratch_);
        passband.swap(channel_scratch_);
        if (passband.empty()) return {};
    }

    for (const float s : passband) {
        input_level_.mean_square += static_cast<double>(s) * s;
        if (std::fabs(s) >= routing::kCaptureClipLevel) ++input_level_.clipped;
    }
    input_level_.samples      = passband.size();
    input_level_.mean_square /= static_cast<double>(passband.size());

    // RX chain: rx_gain -> DC block -> [squelch detector, delay line, AGC
    //           seed and hold, gate] -> downconvert -> resample.
    // rx_gain is applied first so the AGC sees a properly-leveled input
    // and adapts; useful when the OS-level mic boost is too low.
    if (cfg_.rx_gain_db != 0.f) {
        float g = std::pow(10.f, cfg_.rx_gain_db / 20.f);
        for (auto& s : passband) s *= g;
    }
    if (cfg_.enable_dc_blocker) {
        dc_blocker_.process(passband.data(), passband.size());
    }

    if (sq_delay_ > 0) {
        gateAndSeed(passband);
    } else {
        // No squelch: the AGC runs free until the engine locks it.
        agc_.lock(agc_locked_);
        agc_.process(passband.data(), passband.size());
    }

    // Downconvert to complex baseband at the CAPTURE rate
    ComplexBuf baseband;
    downconv_.downconvert(passband.data(), passband.size(), baseband);

    // Resample the complex baseband from the capture rate to the OFDM rate.
    // Occupied bandwidth in Hz is unchanged by the rate change, so the
    // resampler's own anti-alias filter (cutoff at the lower of the two
    // Nyquists) never touches the signal.
    if (rx_resampler_) {
        const size_t L = rx_resampler_->L();
        resample_scratch_.assign(rx_resampler_->outputCount(baseband.size())
                                     + L + 16, ComplexSample(0.f, 0.f));
        size_t n = rx_resampler_->process(baseband.data(), baseband.size(),
                                          resample_scratch_.data());
        resample_scratch_.resize(n);
        baseband.swap(resample_scratch_);
    }

    // I/Q imbalance correction (post-downconvert, pre-FFT)
    if (cfg_.enable_iq_balance) {
        iq_balance_.process(baseband.data(), baseband.size());
    }

    return baseband;
}

void SoundcardModem::gateAndSeed(std::vector<float>& x) {
    // The squelch measures the signal BEFORE the AGC, so its thresholds are
    // true input dBFS (measured after it they would read the AGC's target for
    // any input between roughly -72 and +8 dBFS, and the gate could open on
    // idle noise and never close). The detector runs on the arriving
    // samples; the samples the AGC and the gate act on are the same ones
    // sq_delay_ later, a constant delay from the first sample on, so the
    // samples that made the gate open have not left yet when it does.
    const size_t n = x.size();
    const size_t D = sq_delay_;
    sq_gate_.assign(n, 1.f);
    const bool was_open = squelch_.isOpen();
    squelch_.applyFrom(x.data(), sq_gate_.data(), n);

    sq_comb_.resize(D + n);
    std::copy(sq_hist_.begin(), sq_hist_.end(), sq_comb_.begin());
    std::copy(x.begin(), x.end(), sq_comb_.begin() + static_cast<ptrdiff_t>(D));
    std::copy(sq_comb_.begin(), sq_comb_.begin() + static_cast<ptrdiff_t>(n), x.begin());
    std::copy(sq_comb_.begin() + static_cast<ptrdiff_t>(n), sq_comb_.end(), sq_hist_.begin());

    const size_t hold_samples = static_cast<size_t>(
        std::llround(kBurstHoldSeconds * static_cast<double>(rx_rate_)));
    bool prev_open = was_open;
    size_t a = 0;
    while (a < n) {
        const bool open = sq_gate_[a] != 0.f;
        size_t b = a + 1;
        while (b < n && (sq_gate_[b] != 0.f) == open) ++b;

        if (open && !prev_open && !agc_locked_) {
            // Burst start. The gain is set outright from the power of the
            // attack window, the samples that kept the level above the open
            // threshold (all of them inside the burst), and applies from the
            // delayed sample at which the burst started. The seed runs the
            // AGC itself over a copy of the window as one block, then the
            // block boundaries restart here. From then on the gain does not
            // move: no step inside the long training symbols or a frame.
            const size_t W = std::min<size_t>(cfg_.squelch.attack_samples, D);
            const auto first = sq_comb_.begin() + static_cast<ptrdiff_t>(D + a + 1 - W);
            sq_seed_.assign(first, first + static_cast<ptrdiff_t>(W));
            agc_.reset();
            agc_.setBlockSize(W);
            agc_.lock(false);
            agc_.process(sq_seed_.data(), W);
            agc_.setBlockSize(agc_block_);
            burst_hold_left_ = hold_samples;
            ++burst_seeds_;
        }
        if (!open) burst_hold_left_ = 0;

        size_t pos = a;
        while (pos < b) {
            size_t take = b - pos;
            const bool hold = open && burst_hold_left_ > 0;
            if (hold) take = std::min(take, burst_hold_left_);
            agc_.lock(agc_locked_ || !open || hold);
            agc_.process(x.data() + pos, take);
            if (hold) burst_hold_left_ -= take;
            if (!open) std::fill(x.begin() + static_cast<ptrdiff_t>(pos),
                                 x.begin() + static_cast<ptrdiff_t>(pos + take), 0.f);
            pos += take;
        }
        prev_open = open;
        a = b;
    }
}

size_t SoundcardModem::receiveRaw(float* samples, size_t max_samples) {
    if (cfg_.loopback) {
        const size_t got = loopback_ring_.read(samples, max_samples);
        passband_unnoised_ = std::min(passband_unnoised_, loopback_ring_.available());
        return got;
    } else {
        return rx_ring_.read(samples, max_samples);
    }
}

void SoundcardModem::processLoopback() {
    // In loopback mode, data is written directly to loopback_ring_
    // by transmit(), and read from loopback_ring_ by receive().
    // No extra processing needed for perfect loopback.
}

void SoundcardModem::processLoopbackAWGN(float snr_db, uint32_t seed) {
    if (cfg_.complex_loopback) {
        // Add AWGN to the complex baseband samples queued since the last
        // call, and ONLY to those: the buffer keeps whatever receive() has
        // not drained yet, and noising all of it on every call re-noised the
        // retained samples (their SNR fell with every call) and measured the
        // signal power over samples that already carried noise.
        const size_t n_new = std::min(complex_unnoised_, complex_loopback_buf_.size());
        complex_unnoised_ = 0;
        if (n_new == 0) return;
        const size_t first = complex_loopback_buf_.size() - n_new;

        double sig_power = 0.0;
        for (size_t i = first; i < complex_loopback_buf_.size(); ++i)
            sig_power += static_cast<double>(std::norm(complex_loopback_buf_[i]));
        sig_power /= static_cast<double>(n_new);

        // snr_db is a per-sample SNR over the new samples (mean signal power
        // over complex noise power), not the brief's data-carrier Es/N0.
        const double snr_lin = std::pow(10.0, static_cast<double>(snr_db) / 10.0);
        const float sigma = static_cast<float>(std::sqrt(sig_power / (2.0 * snr_lin)));
        if (!(sigma > 0.f)) return;   // silence: a distribution of no width is not allowed

        std::mt19937 rng(seed);
        std::normal_distribution<float> dist(0.f, sigma);
        for (size_t i = first; i < complex_loopback_buf_.size(); ++i)
            complex_loopback_buf_[i] += ComplexSample(dist(rng), dist(rng));
        return;
    }

    if (!cfg_.loopback) return;

    // Read everything queued (FIFO order is kept by writing it all back),
    // but noise only the samples transmitted since the previous call: the
    // older ones were noised then and are merely waiting for receive().
    size_t avail = loopback_ring_.available();
    const size_t n_new_req = std::min(passband_unnoised_, avail);
    passband_unnoised_ = 0;
    if (avail == 0 || n_new_req == 0) return;

    std::vector<float> samples(avail);
    size_t got = loopback_ring_.read(samples.data(), avail);
    samples.resize(got);
    const size_t n_new = std::min(n_new_req, got);
    const size_t first = got - n_new;

    // Signal power of the new (still clean) samples only
    double sig_power = 0.0;
    for (size_t i = first; i < got; ++i)
        sig_power += static_cast<double>(samples[i]) * static_cast<double>(samples[i]);
    sig_power /= static_cast<double>(std::max<size_t>(n_new, 1));

    // Add AWGN (per-sample SNR over the real passband)
    const double snr_lin = std::pow(10.0, static_cast<double>(snr_db) / 10.0);
    const float noise_sigma = static_cast<float>(std::sqrt(sig_power / snr_lin));

    std::mt19937 rng(seed);
    if (noise_sigma > 0.f) {   // not for silence: a distribution of no width is not allowed
        std::normal_distribution<float> dist(0.f, noise_sigma);
        for (size_t i = first; i < got; ++i) samples[i] += dist(rng);
    }

    // Write back to loopback ring for RX to pick up
    loopback_ring_.write(samples.data(), samples.size());
}

float SoundcardModem::agcGainDB() const {
    return agc_.gainDB();
}

float SoundcardModem::agcSignalLevel() const {
    return agc_.signalLevel();
}

void SoundcardModem::setAgcBlockSize(size_t samples) {
    if (samples == 0) {
        // One OFDM symbol, converted from the OFDM rate to the capture rate.
        const size_t sym = ofdm_p_.symbolLength();
        if (sym > 0 && ofdm_rate_ > 0) {
            samples = static_cast<size_t>(
                (static_cast<uint64_t>(sym) * rx_rate_ + ofdm_rate_ / 2) /
                ofdm_rate_);
        }
        if (samples == 0) samples = AGC::kDefaultBlock;
    }
    agc_block_ = samples;
    agc_.setBlockSize(samples);
}

size_t SoundcardModem::agcBlockSize() const {
    return agc_.blockSize();
}

void SoundcardModem::reset() {
    upconv_.reset();
    downconv_.reset();
    agc_.reset();
    agc_locked_ = false;
    dc_blocker_.reset();
    iq_balance_.reset();
    squelch_.reset();
    tx_ramp_.reset(/*key_state=*/false);
    tx_keyed_ = false;
    tx_tail_.clear();
    sq_hist_.assign(sq_delay_, 0.f);
    burst_hold_left_ = 0;
    if (tx_resampler_) tx_resampler_->reset();
    if (rx_resampler_) rx_resampler_->reset();
    tx_ring_.clear();
    rx_ring_.clear();
    loopback_ring_.clear();
    complex_loopback_buf_.clear();
    complex_unnoised_ = 0;
    passband_unnoised_ = 0;
    if (loopback_channel_)   // a fresh stream: no history, delay starts over
        loopback_channel_ = std::make_unique<LoopbackChannel>(loopback_channel_->config());
}

} // namespace gw
