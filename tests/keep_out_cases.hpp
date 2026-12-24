// A keep-out beside a carrier, checked on the filter the engine builds: the request, the gain the
// built taps really have over every keep-out band and its copy at the other sign of frequency, and
// a transmission received with the keep-outs filled at their stated levels.
#pragma once
#include "band_plan.hpp"
#include "carrier_link.hpp"
#include "channelizer.hpp"
#include "link_modes.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <random>
#include <string>
#include <vector>

namespace keepout {

using namespace gw;

constexpr double kPi = 3.14159265358979323846;

struct Case {
    uint32_t rate = 48000;
    CarrierSpec spec;        // real IF, one segment, keep-outs with stated levels
    int mode = 0;
    CarrierPlan plan;
    ChannelFilterPlan filt;
};

inline bool outsideBand(const CarrierPlan& p, const BandSegment& k) {
    return !(k.f_low_hz >= p.occupied_low_hz - 1e-6 && k.f_high_hz <= p.occupied_high_hz + 1e-6);
}

/// The request the engine makes for one real-IF carrier and its keep-outs.
inline ChannelFilterRequest engineRequest(const Case& c) {
    ChannelFilterRequest r;
    r.device_rate_hz = c.rate;
    r.ofdm_rate_hz = c.plan.ofdm.sample_rate;
    r.subcarrier_spacing_hz = double(c.plan.ofdm.sample_rate) / c.plan.ofdm.fft_size;
    const ChannelGeometry g = receiveGeometry(c.plan.ofdm, c.plan.center_hz, false);
    r.center_hz = g.center_hz;
    r.pass_edge_hz = g.pass_edge_hz;
    r.acquisition_range_hz = c.plan.cfo_acquisition_range_hz;
    r.cp_samples = c.plan.ofdm.cpLength();
    const int top = c.plan.max_mode_supported >= 0 ? c.plan.max_mode_supported : c.plan.highest_mode;
    std::vector<ForeignBand> bands;
    std::vector<double> level;
    for (size_t k = 0; k < c.spec.keep_out.size(); ++k)
        if (outsideBand(c.plan, c.spec.keep_out[k])) {
            bands.push_back({c.spec.keep_out[k].f_low_hz, c.spec.keep_out[k].f_high_hz, StopEdgeSource::KeepOut});
            level.push_back(c.spec.keep_out_level_db[k]);
        }
    const NearestForeign nf = nearestForeignEdgeHz(g.center_hz, bands);
    double near_level = std::nan("");
    for (size_t b = 0; b < bands.size(); ++b) {
        if (std::isnan(near_level) && nearestForeignEdgeHz(g.center_hz, {bands[b]}).edge_hz == nf.edge_hz)
            near_level = level[b];
    }
    r.foreign_edge_hz = nf.edge_hz;
    r.foreign_source = nf.source;
    r.required_rejection_db = requiredRejectionDb(top, near_level, true);
    r.wide_required_rejection_db = requiredWideRejectionDb(near_level);
    r.keep_out = keepOutFloors(c.plan, top);
    r.image_required_rejection_db = requiredRejectionDb(top, 0.0, false);
    if (c.plan.tx_image_floor_db > 0.0) r.tx_image_required_rejection_db = c.plan.tx_image_floor_db;
    return r;
}

/// The same with another carrier beside it: the engine states the carrier as the foreign edge, and the
/// keep-outs in the list, whichever lies nearer.
inline ChannelFilterRequest engineRequestBeside(const Case& c, const CarrierPlan& other) {
    ChannelFilterRequest r = engineRequest(c);
    const NearestForeign nf = nearestForeignEdgeHz(
        r.center_hz, {{other.occupied_low_hz - other.cfo_acquisition_range_hz,
                       other.occupied_high_hz + other.cfo_acquisition_range_hz, StopEdgeSource::Neighbor}});
    r.foreign_edge_hz = nf.edge_hz;
    r.foreign_source = nf.source;
    r.foreign_symbol_s = carrierSymbolSeconds(other);
    r.required_rejection_db = requiredRejectionDb(c.mode, 0.0, false);
    r.wide_required_rejection_db = requiredWideRejectionDb(0.0);
    return r;
}

/// "" when the plan and the engine's filter accept the case, else the sentence that refuses it.
inline std::string plan(Case& c) {
    c.spec.modes = {c.mode};
    c.spec.cap_modes = false;
    c.plan = derivePlan(c.rate, c.spec);
    if (!c.plan.ok) return c.plan.refusal;
    c.filt = planChannelFilters(engineRequest(c));
    return c.filt.ok ? std::string() : c.filt.refusal;
}

/// Mean power gain, dB, of the built taps over [lo, hi] Hz from the carrier center (periodic in the
/// device rate, so a frequency that wraps is measured where it lands).
inline double meanGainDb(const std::vector<float>& t, double fs, double lo, double hi) {
    const int n = 64;
    double g = 0.0;
    for (int q = 0; q < n; ++q) {
        const double w = 2.0 * kPi * (lo + (hi - lo) * (q + 0.5) / n) / fs;
        const size_t m = (t.size() - 1) / 2;
        double h = t[m];
        for (size_t i = 1; i <= m; ++i) h += 2.0 * t[m + i] * std::cos(w * double(i));
        g += h * h;
    }
    return 10.0 * std::log10(std::max(g / n, 1e-30));
}

/// How far the built receive filter falls short of the floor keep-out k asks, dB (<= 0: it meets it).
/// Measured over the whole band and over its nearest 2 x pass edge, at both signs of frequency.
inline double shortfallDb(const Case& c, size_t k) {
    if (c.filt.rx_narrow.taps.empty()) return 999.0;
    const BandSegment& s = c.spec.keep_out[k];
    const double fc = c.plan.center_hz;
    const double near2 = 2.0 * c.filt.pass_edge_hz;
    double worst = -999.0;
    for (const double sign : {1.0, -1.0}) {
        double a = sign * s.f_low_hz - fc, b = sign * s.f_high_hz - fc;
        if (a > b) std::swap(a, b);
        worst = std::max(worst, meanGainDb(c.filt.rx_narrow.taps, c.rate, a, b));
        const double w = std::min(b - a, near2);
        worst = std::max(worst, std::fabs(a) < std::fabs(b)
                                    ? meanGainDb(c.filt.rx_narrow.taps, c.rate, a, a + w)
                                    : meanGainDb(c.filt.rx_narrow.taps, c.rate, b - w, b));
    }
    const double asked = requiredRejectionDb(c.mode, c.spec.keep_out_level_db[k], true);
    return asked > 1.0 ? asked + worst : -999.0;   // 1 dB is the floor of the figure: nothing to remove
}

/// The random family of the scan: one band, a keep-out below or above it, mode and rate at random.
inline Case randomCase(std::mt19937_64& rng) {
    static const uint32_t kRates[] = {44100, 48000, 88200, 96000, 176400, 192000, 352800, 384000, 705600,
                                      768000, 1000000, 250000, 8000, 16000, 22050, 32000, 500000};
    auto u = [&](double a, double b) { return a + (b - a) * (double(rng() >> 11) * 0x1.0p-53); };
    Case c;
    c.rate = kRates[rng() % 17];
    const double top = std::min(350000.0, c.rate / 2.0);
    const double bw = std::min(top * 0.95, std::exp(u(std::log(2000.0), std::log(60000.0))));
    double lo = u(0, 1) < 0.2 ? u(50, 1500) : (u(0, 1) < 0.25 ? top - bw - u(20, 1500) : u(300, top - bw));
    lo = std::max(lo, 50.0);
    c.spec.segments = {{lo, std::min(lo + bw, top)}};
    c.spec.subcarrier_spacing_hz = bw / u(70, 250);
    c.spec.cp_duration_s = u(0.04, 0.4) / c.spec.subcarrier_spacing_hz;
    c.mode = int(rng() % 44);
    for (int k = 0; k < 2; ++k) {
        const double w = u(500, 20000);
        const bool up = (rng() & 1) != 0;
        const double gap = bw * u(0.1, 4);
        const BandSegment s = up ? BandSegment{lo + bw + gap, std::min(top, lo + bw + gap + w)}
                                 : BandSegment{std::max(0.0, lo - gap - w), lo - gap};
        if (s.f_high_hz - s.f_low_hz < 100) continue;
        c.spec.keep_out.push_back(s);
        c.spec.keep_out_level_db.push_back(u(-10, 40));
    }
    return c;
}

/// Sends `seconds` of codewords and receives them with each keep-out filled by 400 tones at its
/// stated level. Returns the codewords decoded; `total` receives how many were completed.
inline uint64_t receiveBeside(const Case& c, double seconds, uint64_t& total) {
    CarrierModes m;
    m.declared = {static_cast<uint8_t>(c.mode)};
    CarrierLinkConfig link = makeCarrierLinkConfig(c.plan.ofdm, m);
    link.cfo_acquisition_range_hz = c.plan.cfo_acquisition_range_hz;
    CarrierTx tx(link);
    TxChannelizerConfig t;
    t.filters = c.filt;
    t.center_hz = c.plan.center_hz;
    t.short_period_samples = link.ofdm.fft_size / 4;
    t.fft_size = link.ofdm.fft_size;
    t.ramp_s = channelizer::kDefaultRampSeconds;
    TxChannelizer up(t);
    up.keyUp();
    std::mt19937 rng(3);
    const double frame_s = double(carrierFrameSamples(link)) / link.ofdm.sample_rate;
    const size_t frames = std::max<size_t>(8, size_t(std::ceil(seconds / frame_s)));
    ComplexBuf x;
    std::vector<float> dev;
    for (size_t f = 0; f < frames; ++f) {
        while (tx.queuedBytes() < 2 * tx.framePayloadBytes() + 64) {
            std::vector<uint8_t> d(40);
            for (auto& b : d) b = static_cast<uint8_t>(rng());
            if (!tx.push(static_cast<uint8_t>(rng() % 7), d.data(), d.size())) break;
        }
        x.clear();
        tx.emitFrame(x);
        up.process(x.data(), x.size(), dev);
    }
    up.keyDown(dev);
    double power = 0.0;
    for (float v : dev) power += double(v) * v;
    power /= double(dev.size());
    dev.resize(dev.size() + c.rate, 0.f);
    std::mt19937_64 r(5);
    std::uniform_real_distribution<double> u(0, 1);
    for (size_t k = 0; k < c.spec.keep_out.size(); ++k) {
        const double p = power * std::pow(10.0, c.spec.keep_out_level_db[k] / 10);
        const int tones = 400;
        const double a = std::sqrt(2 * p / tones);
        for (int i = 0; i < tones; ++i) {
            const double f = c.spec.keep_out[k].f_low_hz +
                             u(r) * (c.spec.keep_out[k].f_high_hz - c.spec.keep_out[k].f_low_hz);
            std::complex<double> z = std::polar(a, 2 * kPi * u(r));
            const std::complex<double> s = std::polar(1.0, 2 * kPi * f / c.rate);
            for (float& v : dev) { v += static_cast<float>(z.real()); z *= s; }
        }
    }
    RxChannelizerConfig rc;
    rc.filters = c.filt;
    rc.center_hz = c.plan.center_hz;
    rc.symbol_samples = link.ofdm.symbolLength();
    RxChannelizer down(rc);
    CarrierRx rx(link);
    ComplexBuf out;
    const size_t chunk = c.rate / 100;
    uint64_t ok = 0;
    total = 0;
    for (size_t i = 0; i < dev.size(); i += chunk) {
        out.clear();
        down.process(dev.data() + i, std::min(chunk, dev.size() - i), out);
        rx.process(out.data(), out.size());
        for (const CarrierRxFrame& f : rx.takeFrames()) {
            const uint64_t ix = f.superframe * kAirSuperframeFrames + f.counter;
            // The first frame after a start is left out: the gain control still settles in it.
            if (ix == 0 || ix >= frames) continue;
            total += f.stream.completed;
            ok += f.stream.decoded;
        }
        down.setWide(rx.state() != CarrierRxState::Locked && c.plan.cfo_acquisition_range_hz > 0);
    }
    return ok;
}

}  // namespace keepout
