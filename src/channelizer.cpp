/**
 * @file channelizer.cpp
 * @brief Per-carrier front end: mixer, channel filter, rate conversion,
 *        squelch with a delay line, AGC with a burst seed, and the transmit
 *        lead-in and lead-out. See channelizer.hpp for the contracts.
 */

#include "channelizer.hpp"

#include "polyphase.hpp"
#include "nco.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <limits>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

namespace gw {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string fmtStr(const char* f, double a = 0.0, double b = 0.0, double c = 0.0,
                   double d = 0.0, double e = 0.0) {
    char buf[640];
    std::snprintf(buf, sizeof(buf), f, a, b, c, d, e);
    return std::string(buf);
}

uint32_t gcd32(uint32_t a, uint32_t b) {
    while (b) { const uint32_t t = b; b = a % b; a = t; }
    return a;
}

// Largest odd tap count whose span (taps - 1) fits in `span` samples.
size_t oddTapsForSpan(double span) {
    if (!(span >= 2.0)) return 1;
    size_t n = static_cast<size_t>(std::floor(span)) + 1;
    if (n % 2 == 0) --n;
    return n;
}

const char* edgeName(StopEdgeSource s) {
    switch (s) {
        case StopEdgeSource::KeepOut:  return "the keep-out";
        case StopEdgeSource::Neighbor: return "the neighbor carrier";
        case StopEdgeSource::Image:    return "the mixing image";
        case StopEdgeSource::Alias:    return "the aliasing band";
        default:                       return "the band edge";
    }
}

// Prototype settings of the rational stage: flat to the pass edge (the wide
// one, so the searching filter is flat too), 62 dB by the Nyquist frequency of
// the lower of the two rates. 12 dB above the FIR's design attenuation keeps
// the two stages' passband ripple together inside +/-0.03 dB. The transition is
// a fraction of that lower rate.
PolyphaseConfig rationalConfig(const RateFactor& rf, double pass_edge_hz) {
    const double low = static_cast<double>(std::min(rf.ofdm_rate_hz, rf.device_rate_hz));
    PolyphaseConfig c;
    c.transition_bw = static_cast<float>(0.5 - pass_edge_hz / low);
    c.stopband_db   = channelizer::kAttenDb + 12.f;
    c.gain          = 1.f;
    return c;
}

// Length of the prototype of a rational stage L/M (taps), measured on the
// real design.
size_t rationalLength(size_t L, size_t M, const PolyphaseConfig& cfg) {
    RationalResampler r(L, M, cfg);
    return static_cast<size_t>(std::llround(2.0 * r.groupDelayHighRate())) + 1;
}

// The exact stage's pass and stop edges in Hz: flat to the wide pass edge,
// stopband from the lower rate's Nyquist frequency.
struct ExactEdges { double pass_hz, stop_hz; };
ExactEdges exactEdges(const RateFactor& rf, double pass_edge_hz) {
    const double low = static_cast<double>(std::min(rf.ofdm_rate_hz, rf.device_rate_hz));
    return {pass_edge_hz, 0.5 * low};
}

// Half span, in input samples, of the exact stage that converts from `in_rate`.
size_t exactHalfSpan(const RateFactor& rf, uint32_t in_rate, double pass_edge_hz) {
    const ExactEdges e = exactEdges(rf, pass_edge_hz);
    return ExactRatioResampler::designHalfSpan(in_rate, e.pass_hz, e.stop_hz,
                                               channelizer::kExactStageAttenDb);
}

std::unique_ptr<ExactRatioResampler> makeExactStage(const RateFactor& rf, bool rx,
                                                    double pass_edge_hz) {
    const ExactEdges e = exactEdges(rf, pass_edge_hz);
    const uint32_t in = rx ? rf.device_rate_hz : rf.ofdm_rate_hz;
    const uint32_t out = rx ? rf.ofdm_rate_hz : rf.device_rate_hz;
    return std::make_unique<ExactRatioResampler>(in, out, e.pass_hz, e.stop_hz,
                                                 channelizer::kExactStageAttenDb);
}

} // anonymous

// =========================================================================
// Rate factor
// =========================================================================

RateFactor planRateFactor(uint32_t device_rate_hz, uint32_t ofdm_rate_hz) {
    RateFactor rf;
    rf.device_rate_hz = device_rate_hz;
    rf.ofdm_rate_hz   = ofdm_rate_hz;
    if (device_rate_hz == 0 || ofdm_rate_hz == 0) {
        rf.refusal = fmtStr("The device rate and the OFDM rate must both be above 0 Hz "
                            "(device %.0f Hz, OFDM %.0f Hz).",
                            static_cast<double>(device_rate_hz),
                            static_cast<double>(ofdm_rate_hz));
        return rf;
    }
    const uint32_t g = gcd32(device_rate_hz, ofdm_rate_hz);
    const uint32_t up = ofdm_rate_hz / g;
    const uint32_t down = device_rate_hz / g;
    if (up == 1 && down <= channelizer::kMaxDecimation) {
        rf.ok = true;
        rf.decimation = down;
        rf.up = 1;
        rf.down = down;
        return rf;
    }
    rf.up = up;
    rf.down = down;
    const bool old_rational = up > 1 && up <= channelizer::kMaxRationalTerm &&
                              down <= channelizer::kMaxRationalTerm;
    // The exact stage writes at most kMaxUpsampling outputs per input sample. The rational
    // range (terms to 160, up to 160 times up) is not narrowed.
    if (!old_rational &&
        static_cast<uint64_t>(up) > static_cast<uint64_t>(channelizer::kMaxUpsampling) * down) {
        rf.refusal = fmtStr("The OFDM rate of %.0f Hz is more than %.0f times the device rate "
                            "of %.0f Hz, which the channelizer does not convert. Choose an OFDM "
                            "rate of at most %.0f times the device rate.",
                            static_cast<double>(ofdm_rate_hz),
                            static_cast<double>(channelizer::kMaxUpsampling),
                            static_cast<double>(device_rate_hz),
                            static_cast<double>(channelizer::kMaxUpsampling));
        return rf;
    }
    rf.ok = true;
    rf.decimation = 0;
    rf.exact_ratio_stage = !old_rational;
    return rf;
}

// =========================================================================
// Channel filter plan
// =========================================================================

namespace {

// Gain |H(f)|^2 of an odd symmetric FIR at the rate `fs` (1 for no taps).
double firPowerGain(const std::vector<float>& taps, double fs, double f_hz) {
    if (taps.empty()) return 1.0;
    const size_t m = (taps.size() - 1) / 2;
    double h = static_cast<double>(taps[m]);
    const double w = 2.0 * kPi * f_hz / fs;
    for (size_t i = 1; i <= m; ++i)
        h += 2.0 * static_cast<double>(taps[m + i]) * std::cos(w * static_cast<double>(i));
    return h * h;
}

// A neighbor's transmitter as the check models it: unwindowed OFDM symbols of
// (N + CP) samples, so each subcarrier has the power density
// (N + CP) / fo * sinc^2((f - f_k) (N + CP) / fo), shaped by the neighbor's own
// transmit filter at the device rate. Tones at m x spacing from its center, m = -kmax..kmax.
struct TxModel {
    double sp = 0.0, fo = 0.0, ts = 0.0, c = 0.0, center = 0.0, fd = 0.0;
    long kmax = 0;
    bool real_route = false;
    std::vector<float> taps;
};

// The neighbor's spectral density at baseband offset u (|u| < fo / 2) from its center, as
// a ratio to one occupied subcarrier's flat density (about 1 inside its band).
double txDensity(const TxModel& t, double u) {
    const double sp = t.sp;
    const long m0 = std::lround(u / sp);
    // The 96 tones nearest the point are summed exactly, the rest by their integral.
    long lo = std::max(-t.kmax, m0 - 48), hi = std::min(t.kmax, m0 + 47);
    if (m0 <= -t.kmax) { lo = -t.kmax; hi = std::min(t.kmax, lo + 95); }
    else if (m0 >= t.kmax) { hi = t.kmax; lo = std::max(-t.kmax, hi - 95); }
    else if (hi - lo < 95) { if (lo == -t.kmax) hi = std::min(t.kmax, lo + 95); else lo = std::max(-t.kmax, hi - 95); }
    double s = 0.0;
    for (long m = lo; m <= hi; ++m) {
        const double x = (u - static_cast<double>(m) * sp) * t.ts;
        const double sn = std::fabs(x) < 1e-12 ? 1.0 : std::sin(kPi * x) / (kPi * x);
        s += sn * sn;
    }
    s *= t.c;
    const double k0 = t.c / (2.0 * kPi * kPi * t.ts * t.ts * sp);   // mean of sin^2 is 1/2
    const double a = (-static_cast<double>(t.kmax) - 0.5) * sp, b = (static_cast<double>(t.kmax) + 0.5) * sp;
    if (lo > hi) {
        s += (u <= a) ? k0 * (1.0 / (a - u) - 1.0 / (b - u)) : k0 * (1.0 / (u - b) - 1.0 / (u - a));
    } else {
        if (lo > -t.kmax) {
            const double d1 = u - (static_cast<double>(lo) - 0.5) * sp, d2 = u - a;
            if (d1 > 0.0 && d2 > d1) s += k0 * (1.0 / d1 - 1.0 / d2);
        }
        if (hi < t.kmax) {
            const double d1 = (static_cast<double>(hi) + 0.5) * sp - u, d2 = b - u;
            if (d1 > 0.0 && d2 > d1) s += k0 * (1.0 / d1 - 1.0 / d2);
        }
    }
    return s;
}

struct TxLeak { double direct = 0.0, image = 0.0; };

// What the neighbor's transmitter puts into this carrier's occupied bins, as power
// ratios to this carrier's signal at the same density: `direct` is the neighbor's own
// spectrum (its skirt) where the transmit filter passes it, `image` every copy of its
// spectrum at multiples of its OFDM rate and, for a real IF, its mixing image. Each victim
// bin at device frequency f is reached by baseband frequency y = f - center of the
// neighbor (and, real IF, by y = -(center + f) folded at the device rate); the spectrum
// repeats every fo, so the density is taken at y folded into +/- fo / 2, and the neighbor's
// transmit filter weighs it at y. Nothing is cut off at half the OFDM rate: the sum has no
// seam between the skirt and its copies.
TxLeak txLeakInto(const ChannelFilterRequest& rx, double sp_v, const TxModel& t) {
    TxLeak out;
    if (!(sp_v > 0.0) || !(t.sp > 0.0) || !(rx.pass_edge_hz > sp_v) || t.kmax < 1) return out;
    const long kmax = std::lround(rx.pass_edge_hz / sp_v) - 1;
    if (kmax < 1) return out;
    const long total = 2 * kmax + 1;
    const long stride = std::max<long>(1, total / 64);
    const double sgn = t.center >= rx.center_hz ? 1.0 : -1.0;
    double sd = 0.0, si = 0.0, wsum = 0.0;
    for (long i = 0; i < total; ++i) {
        if (i >= 24 && ((i - 24) % stride) != 0) continue;
        const double w = (i < 24) ? 1.0 : static_cast<double>(stride);
        const double f = rx.center_hz + sgn * static_cast<double>(kmax - i) * sp_v;
        const double y = f - t.center;
        const long k = std::lround(y / t.fo);
        const double u = y - static_cast<double>(k) * t.fo;
        const double g = firPowerGain(t.taps, t.fd, y) * txDensity(t, u);
        if (k == 0) sd += w * g; else si += w * g;
        if (t.real_route) {
            double y2 = -(t.center + f);
            y2 -= t.fd * std::round(y2 / t.fd);
            const long k2 = std::lround(y2 / t.fo);
            const double u2 = y2 - static_cast<double>(k2) * t.fo;
            si += w * firPowerGain(t.taps, t.fd, y2) * txDensity(t, u2);
        }
        wsum += w;
    }
    if (wsum > 0.0) { out.direct = sd / wsum; out.image = si / wsum; }
    return out;
}

// The neighbor's own plan, as its request states it (its foreign edge and floors set the length
// its receive filter gives its transmit filter). When that plan is refused (the neighbor's own
// receive floor does not fit; its own check reports that), the transmit side alone is planned:
// no foreign edge, no receive floors.
ChannelFilterPlan planNeighborTx(const ChannelFilterRequest& nb, bool tx_only = false) {
    if (!tx_only) {
        ChannelFilterPlan p = planChannelFilters(nb);
        if (p.ok) return p;
    }
    ChannelFilterRequest q = nb;
    q.foreign_edge_hz = 0.0;
    q.foreign_source = StopEdgeSource::None;
    q.required_rejection_db = q.wide_required_rejection_db = 0.0;
    // The receive image floor lengthens the receive filter and the transmit filter follows its
    // span, so a figure left here (the victim's, in a request copied from it) would make the
    // modeled transmit filter longer than the neighbor's own transmit side needs.
    q.image_required_rejection_db = 0.0;
    q.forced_rx_taps = q.forced_tx_taps = 0;
    return planChannelFilters(q);
}

bool modelOf(const NeighborTx& nb, const ChannelFilterPlan& np, TxModel* t) {
    const ChannelFilterRequest& q = nb.request;
    const double sp = nb.spacing_hz;
    const double fo = static_cast<double>(q.ofdm_rate_hz);
    if (!(sp > 0.0) || !(fo > 0.0) || !(q.pass_edge_hz > sp)) return false;
    t->sp = sp; t->fo = fo;
    const double n_fft = fo / sp;
    t->ts = (n_fft + static_cast<double>(q.cp_samples)) / fo;
    t->c = t->ts * sp;
    t->center = q.center_hz;
    t->fd = static_cast<double>(q.device_rate_hz);
    t->kmax = std::lround(q.pass_edge_hz / sp) - 1;
    t->real_route = !q.complex_input;
    t->taps = np.tx.taps;
    return t->kmax >= 1;
}

// A neighbor with this carrier's own numerology on each side that could hold it, for a caller
// that does not state the neighbor: its transmit filter is planned the way this carrier's
// would be at the neighbor's center, and its image floor is what this carrier's receive
// floor asks of it, plus the headroom.
std::vector<NeighborTx> ownNumerologyNeighbors(const ChannelFilterRequest& req, double spacing_hz) {
    std::vector<NeighborTx> v;
    if (!(spacing_hz > 0.0) || !(req.pass_edge_hz > spacing_hz)) return v;
    const double hb = (std::lround(req.pass_edge_hz / spacing_hz) - 1 + 0.5) * spacing_hz;
    const double off = req.foreign_edge_hz + hb;
    const double fd = static_cast<double>(req.device_rate_hz);
    for (int side = 0; side < 2; ++side) {
        NeighborTx nb;
        nb.request = req;
        nb.request.center_hz = req.center_hz + (side == 0 ? off : -off);
        if (!req.complex_input && !(nb.request.center_hz - req.pass_edge_hz > 0.0 &&
                                    nb.request.center_hz + req.pass_edge_hz < 0.5 * fd)) continue;
        if (req.complex_input && !(std::fabs(nb.request.center_hz) < 0.5 * fd)) continue;
        if (req.required_rejection_db > 0.0)
            nb.request.tx_image_required_rejection_db =
                req.required_rejection_db + static_cast<double>(channelizer::kTxImageHeadroomDb);
        nb.spacing_hz = spacing_hz;
        v.push_back(nb);
        if (req.complex_input) break;
    }
    return v;
}

} // anonymous

double rxLeakageReliefDb(const ChannelFilterRequest& q) {
    if (!(q.subcarrier_spacing_hz > 0.0) || q.foreign_source != StopEdgeSource::Neighbor ||
        !(q.required_rejection_db > 0.0) || !(q.foreign_edge_hz > 0.0) || !(q.pass_edge_hz > q.subcarrier_spacing_hz) ||
        q.ofdm_rate_hz == 0)
        return 0.0;
    const double sp = q.subcarrier_spacing_hz;
    const double N = static_cast<double>(q.ofdm_rate_hz) / sp;
    if (!(N >= 8.0)) return 0.0;
    const long kmax = std::lround(q.pass_edge_hz / sp) - 1;
    if (kmax < 1 || 2 * kmax + 1 > 4096) return 0.0;
    const long nb_count = 2 * kmax + 1;
    const long bin_stride = std::max<long>(1, (2 * kmax + 1) / 48);
    double acc = 0.0;
    long bins = 0;
    for (long i = -kmax; i <= kmax; i += bin_stride) {
        double s = 0.0;
        for (long j = 0; j < nb_count; ++j) {
            const double d = (q.foreign_edge_hz + static_cast<double>(j) * sp) / sp - static_cast<double>(i);
            const double sn = std::sin(kPi * d / N);
            const double v = (sn * sn * N * N > 1.0) ? 1.0 / (sn * sn * N * N) : 1.0;
            s += v;
        }
        acc += s;
        ++bins;
    }
    const double l = std::min(1.0, (acc / static_cast<double>(bins)) *
                                       std::pow(10.0, static_cast<double>(channelizer::kRxLeakageMarginDb) / 10.0));
    double relief = -10.0 * std::log10(l);
    if (q.foreign_symbol_s > 0.0 && q.cp_samples <= 4 * static_cast<size_t>(N)) {
        const double own_s = (N + static_cast<double>(q.cp_samples)) / static_cast<double>(q.ofdm_rate_hz);
        if (q.foreign_symbol_s < own_s) relief -= 20.0 * std::log10(own_s / q.foreign_symbol_s);
    }
    return std::clamp(relief, 0.0, static_cast<double>(channelizer::kMaxRxLeakageReliefDb));
}

double rxLeftoverLin(const ChannelFilterRequest& q, const IQFilterDesign& rx) {
    const double edge = q.foreign_edge_hz;
    const double mean_lin = std::pow(10.0, std::min(0.0, static_cast<double>(iqFilterMeanGainDb(
                                rx, static_cast<float>(edge), static_cast<float>(edge + 2.0 * q.pass_edge_hz)))) / 10.0);
    if (!(q.subcarrier_spacing_hz > 0.0) || q.foreign_source != StopEdgeSource::Neighbor ||
        !(q.required_rejection_db > 0.0) || !(q.foreign_edge_hz > 0.0) || !(q.pass_edge_hz > q.subcarrier_spacing_hz) ||
        q.ofdm_rate_hz == 0 || rx.taps.empty())
        return mean_lin;
    const double sp = q.subcarrier_spacing_hz;
    const double N = static_cast<double>(q.ofdm_rate_hz) / sp;
    if (!(N >= 8.0)) return mean_lin;
    const long kmax = std::lround(q.pass_edge_hz / sp) - 1;
    if (kmax < 1 || 2 * kmax + 1 > 4096) return mean_lin;
    const long nb_count = 2 * kmax + 1;
    // The filter's gain at the neighbor's tones: cells across the band, linear between their centers.
    const long cells = std::min<long>(nb_count, 64);
    const double cell_w = std::max(sp, static_cast<double>(nb_count) * sp / static_cast<double>(cells));
    std::vector<double> cell_g(static_cast<size_t>(cells));
    double g_near = 0.0;
    for (long c = 0; c < cells; ++c) {
        const double j = cells > 1 ? static_cast<double>(c) * static_cast<double>(nb_count - 1) / static_cast<double>(cells - 1) : 0.0;
        const double f = edge + j * sp;
        cell_g[static_cast<size_t>(c)] = std::pow(10.0, std::min(0.0, static_cast<double>(iqFilterMeanGainDb(
                                             rx, static_cast<float>(std::max(0.0, f - 0.5 * cell_w)),
                                             static_cast<float>(f + 0.5 * cell_w)))) / 10.0);
        g_near = std::max(g_near, cell_g[static_cast<size_t>(c)]);
    }
    std::vector<double> g(static_cast<size_t>(nb_count));
    for (long j = 0; j < nb_count; ++j) {
        const double pos = cells > 1 ? static_cast<double>(j) * static_cast<double>(cells - 1) / static_cast<double>(nb_count - 1) : 0.0;
        const long c0 = std::min<long>(static_cast<long>(pos), cells - 1);
        const long c1 = std::min<long>(c0 + 1, cells - 1);
        const double t = pos - static_cast<double>(c0);
        g[static_cast<size_t>(j)] = cell_g[static_cast<size_t>(c0)] * (1.0 - t) + cell_g[static_cast<size_t>(c1)] * t;
    }
    const long bin_stride = std::max<long>(1, (2 * kmax + 1) / 48);
    double acc = 0.0;
    long bins = 0;
    for (long i = -kmax; i <= kmax; i += bin_stride) {
        double s = 0.0;
        for (long j = 0; j < nb_count; ++j) {
            const double d = (edge + static_cast<double>(j) * sp) / sp - static_cast<double>(i);
            const double sn = std::sin(kPi * d / N);
            const double v = (sn * sn * N * N > 1.0) ? 1.0 / (sn * sn * N * N) : 1.0;
            s += g[static_cast<size_t>(j)] * v;
        }
        acc += s;
        ++bins;
    }
    double l = (acc / static_cast<double>(bins)) *
               std::pow(10.0, static_cast<double>(channelizer::kRxLeakageMarginDb) / 10.0);
    if (q.foreign_symbol_s > 0.0 && q.cp_samples <= 4 * static_cast<size_t>(N)) {
        const double own_s = (N + static_cast<double>(q.cp_samples)) / static_cast<double>(q.ofdm_rate_hz);
        if (q.foreign_symbol_s < own_s) l *= (own_s / q.foreign_symbol_s) * (own_s / q.foreign_symbol_s);
    }
    l = std::min(l, g_near);
    l = std::max(l, mean_lin * std::pow(10.0, -static_cast<double>(channelizer::kMaxRxLeakageReliefDb) / 10.0));
    return l;
}

double symbolSecondsOf(uint32_t ofdm_rate_hz, double subcarrier_spacing_hz, size_t cp_samples) {
    if (ofdm_rate_hz == 0 || !(subcarrier_spacing_hz > 0.0)) return 0.0;
    const double rate = static_cast<double>(ofdm_rate_hz);
    return (rate / subcarrier_spacing_hz + static_cast<double>(cp_samples)) / rate;
}

NeighborLeakage neighborLeakage(const ChannelFilterRequest& req, const ChannelFilterPlan& rx_plan,
                                double edge_hz, double spacing_hz, const NeighborTx& nb) {
    NeighborLeakage r;
    const ChannelFilterPlan np = planNeighborTx(nb.request, nb.tx_only);
    if (!np.ok) { r.refusal = "The neighbor carrier's transmit filter cannot be planned: " + np.refusal; return r; }
    r.ok = true;
    r.rx_lin = std::pow(10.0, std::min(0.0, static_cast<double>(iqFilterMeanGainDb(
                   rx_plan.rx_narrow, static_cast<float>(edge_hz),
                   static_cast<float>(edge_hz + 2.0 * req.pass_edge_hz)))) / 10.0);
    r.nb_plan = np;
    TxModel t;
    if (!modelOf(nb, np, &t)) return r;
    const TxLeak l = txLeakInto(req, spacing_hz, t);
    const double margin = std::pow(10.0, static_cast<double>(channelizer::kSkirtModelMarginDb) / 10.0);
    r.direct_lin = l.direct * margin;
    r.image_lin = l.image;
    return r;
}

double neighborSkirtDb(const ChannelFilterRequest& req, double spacing_hz) {
    double worst = 0.0;
    for (const NeighborTx& nb : ownNumerologyNeighbors(req, spacing_hz)) {
        NeighborTx st = nb;
        st.tx_only = true;
        const ChannelFilterPlan np = planNeighborTx(st.request, true);
        TxModel t;
        if (!np.ok || !modelOf(st, np, &t)) continue;
        worst = std::max(worst, txLeakInto(req, spacing_hz, t).direct);
    }
    return worst > 0.0 ? 10.0 * std::log10(worst) + channelizer::kSkirtModelMarginDb : -200.0;
}

NeighborGapCheck checkNeighborGap(const ChannelFilterRequest& req_in, double spacing_hz, const NeighborTx* nb_in,
                                  double margin_hz) {
    NeighborGapCheck r;
    // The neighbor's symbol length is part of what the receive leftover is worth.
    ChannelFilterRequest req = req_in;
    if (nb_in && !(req.foreign_symbol_s > 0.0))
        req.foreign_symbol_s = symbolSecondsOf(nb_in->request.ofdm_rate_hz, nb_in->spacing_hz, nb_in->request.cp_samples);
    ChannelFilterRequest nearer = req;
    nearer.foreign_edge_hz = std::max(req.foreign_edge_hz - (margin_hz >= 0.0 ? margin_hz : spacing_hz), 0.0);
    r.nearer = planChannelFilters(nearer);
    if (!r.nearer.ok) { r.refusal = r.nearer.refusal; return r; }
    r.plan = planChannelFilters(req);
    if (!r.plan.ok) { r.refusal = r.plan.refusal; return r; }
    r.ok = true;
    const ChannelFilterPlan& p = r.plan;
    // The most interference allowed: the stated rejection, else the 64-QAM 2/3 figure.
    const double limit_db = req.required_rejection_db > 0.0
                                ? req.required_rejection_db
                                : static_cast<double>(channelizer::kMaxNeighborInterferenceDb);
    // What reaches this carrier's band, as power ratios to its signal: the receive
    // filter's leftover of the neighbor, and what the neighbor's own transmitter puts
    // there (its transmit filter's interpolation and mixing images, and its own
    // transmitted spectrum). The neighbor is the one the caller states, else one with this
    // carrier's numerology on whichever side could hold it (the worse side counts).
    std::vector<NeighborTx> cands;
    if (nb_in) cands.push_back(*nb_in); else cands = ownNumerologyNeighbors(req, spacing_hz);
    // The receive leftover counts as it reaches the demodulated bins: through the FFT window's
    // leakage, in full where the OFDM rate folds the band onto them (rxLeakageReliefDb; 0 when
    // the request states no spacing).
    // Each neighbor tone is weighed by the filter's gain at its own frequency (rxLeftoverLin).
    const double rx = rxLeftoverLin(req, p.rx_narrow);
    const double rx_eff_db = rx > 0.0 ? std::min(0.0, 10.0 * std::log10(rx)) : -200.0;
    r.relief_db = p.rx_foreign_rejection_db - rx_eff_db;
    double tx = 0.0, sk = 0.0;
    bool any = false;
    for (const NeighborTx& c : cands) {
        NeighborLeakage l = neighborLeakage(req, p, req.foreign_edge_hz, spacing_hz, c);
        if (!nb_in && l.ok) {
            // An unstated neighbor: its skirt is the upper bound of a transmit filter that has no
            // receive filter lengthening it; its images are those of the plan it would really get.
            NeighborTx st = c;
            st.tx_only = true;
            const NeighborLeakage ls = neighborLeakage(req, p, req.foreign_edge_hz, spacing_hz, st);
            if (ls.ok) l.direct_lin = ls.direct_lin;
        }
        // A neighbor whose own transmit filter cannot be planned there (its center would put its mixing
        // image inside its band, or past the device Nyquist frequency) cannot sit there: nothing to count.
        if (!l.ok) continue;
        if (!any || l.direct_lin + l.image_lin > sk + tx) { tx = l.image_lin; sk = l.direct_lin; }
        any = true;
    }
    r.rx_db = rx > 0.0 ? 10.0 * std::log10(rx) : -200.0;    r.image_db = tx > 0.0 ? 10.0 * std::log10(tx) : -200.0;
    const bool image = tx > 0.0;
    r.skirt_db = (sk + tx) > 0.0 ? 10.0 * std::log10(sk + tx) : -200.0;
    // Without a stated figure the planner's own floor (30 dB) already stood for the
    // receive filter's share, and the image was the only extra.
    const bool counted_rx = req.required_rejection_db > 0.0;
    r.combined_db = 10.0 * std::log10(rx + tx + sk);
    if (r.combined_db > -limit_db && (counted_rx || image || sk > 0.0)) {
        const bool rx_alone_ok = !counted_rx || rx_eff_db <= -limit_db;
        if (!rx_alone_ok) {
            r.ok = false;
            r.refusal = fmtStr("The receive filter removes %.1f dB of the neighbor carrier, and "
                               "at least %.1f dB is needed.", -rx_eff_db, limit_db);
        } else if (image && 10.0 * std::log10(rx + sk) <= -limit_db) {
            r.ok = false;
            r.image_limited = true;
            r.refusal = fmtStr("The receive filter leaves %.1f dB of the neighbor carrier and the "
                               "neighbor's own transmit filter leaves its interpolation image %.1f dB "
                               "down in this carrier's band; together %.1f dB, and at least %.1f dB is "
                               "needed.", -rx_eff_db, -r.image_db,
                               -r.combined_db, limit_db);
        } else {
            r.ok = false;
            r.skirt_limited = true;
            r.refusal = fmtStr("The neighbor carrier's own transmitted spectrum puts %.1f dB of it in "
                               "this carrier's band (the receive filter leaves %.1f dB); together "
                               "%.1f dB, and at least %.1f dB is needed. Move the carriers farther "
                               "apart.", -r.skirt_db, -rx_eff_db, -r.combined_db, limit_db);
        }
    }
    return r;
}

double channelPassEdgeHz(const OFDMParams& ofdm) {
    int k_max = 0;
    bool any = false;
    for (const CarrierRun& r : activeCarrierRuns(ofdm)) {
        if (r.count == 0) continue;
        any = true;
        const int lo = r.first_freq;
        const int hi = r.first_freq + static_cast<int>(r.count) - 1;
        k_max = std::max({k_max, std::abs(lo), std::abs(hi)});
    }
    if (!any)
        throw std::invalid_argument("The allocation has no active carrier.");
    const double spacing = static_cast<double>(ofdm.sample_rate) /
                           static_cast<double>(ofdm.fft_size);
    return static_cast<double>(k_max + 1) * spacing;
}

ChannelGeometry receiveGeometry(const OFDMParams& ofdm, double plan_center_hz, bool iq) {
    ChannelGeometry g;
    (void)iq;
    g.center_hz    = plan_center_hz;
    g.pass_edge_hz = channelPassEdgeHz(ofdm);
    return g;
}

NearestForeign nearestForeignEdgeHz(double center_hz, const std::vector<ForeignBand>& bands) {
    NearestForeign nf;
    bool first = true;
    for (const ForeignBand& b : bands) {
        double d = 0.0;
        if (center_hz < b.low_hz)       d = b.low_hz - center_hz;
        else if (center_hz > b.high_hz) d = center_hz - b.high_hz;
        if (first || d < nf.edge_hz) {
            nf.edge_hz = d;
            nf.source  = b.source;
            first = false;
        }
    }
    return nf;
}

namespace {

// The designed taps of a pure delay of (n - 1) / 2 samples: the wide filter's
// stand-in when its cutoff lies at or past Nyquist.
std::vector<float> deltaTaps(size_t n) {
    std::vector<float> t(n, 0.f);
    t[(n - 1) / 2] = 1.f;
    return t;
}

} // anonymous

namespace {

using PlanKey = std::vector<uint64_t>;

uint64_t bitsOf(double v) {
    uint64_t b;
    std::memcpy(&b, &v, sizeof b);
    return b;
}

PlanKey planKeyOf(const ChannelFilterRequest& q) {
    PlanKey k = {q.device_rate_hz, q.ofdm_rate_hz, bitsOf(q.center_hz), q.complex_input ? 1u : 0u,
            bitsOf(q.pass_edge_hz), bitsOf(q.acquisition_range_hz), bitsOf(q.foreign_edge_hz),
            static_cast<uint64_t>(q.foreign_source), q.cp_samples, q.forced_rx_taps, q.forced_tx_taps,
            bitsOf(q.required_rejection_db), bitsOf(q.wide_required_rejection_db),
            bitsOf(q.image_required_rejection_db), bitsOf(q.tx_image_required_rejection_db),
            bitsOf(q.subcarrier_spacing_hz), bitsOf(q.foreign_symbol_s)};
    for (const KeepOutFloor& f : q.keep_out)
        k.insert(k.end(), {bitsOf(f.low_hz), bitsOf(f.high_hz), bitsOf(f.floor_db), bitsOf(f.wide_floor_db)});
    return k;
}

struct PlanCache {
    std::mutex mtx;
    std::map<PlanKey, ChannelFilterPlan> plans;
    std::deque<PlanKey> order;     // oldest first
    uint64_t hits = 0, misses = 0;
};

PlanCache& planCache() {
    static PlanCache c;
    return c;
}

} // anonymous

ChannelFilterPlan planChannelFilters(const ChannelFilterRequest& q) {
    PlanCache& c = planCache();
    const PlanKey key = planKeyOf(q);
    {
        std::lock_guard<std::mutex> lk(c.mtx);
        const auto it = c.plans.find(key);
        if (it != c.plans.end()) { ++c.hits; return it->second; }
    }
    ChannelFilterPlan p = planChannelFiltersUncached(q);
    std::lock_guard<std::mutex> lk(c.mtx);
    ++c.misses;
    if (c.plans.emplace(key, p).second) {
        c.order.push_back(key);
        while (c.order.size() > kPlanCacheEntries) {
            c.plans.erase(c.order.front());
            c.order.pop_front();
        }
    }
    return p;
}

ChannelFilterPlanCacheStats channelFilterPlanCacheStats() {
    PlanCache& c = planCache();
    std::lock_guard<std::mutex> lk(c.mtx);
    ChannelFilterPlanCacheStats s;
    s.hits = c.hits; s.misses = c.misses; s.entries = c.plans.size();
    return s;
}

void clearChannelFilterPlanCache() {
    PlanCache& c = planCache();
    std::lock_guard<std::mutex> lk(c.mtx);
    c.plans.clear(); c.order.clear(); c.hits = 0; c.misses = 0;
}

namespace {

// What a receive filter removes of a keep-out, dB: the least over all of the band, its nearest part
// of twice the passband, and for a real IF the same of its copy at the other sign of frequency.
double keepOutRemovedDb(const IQFilterDesign& d, double center_hz, bool complex_input, double pass_hz,
                        const KeepOutFloor& k) {
    double got = std::numeric_limits<double>::infinity();
    for (const double sign : {1.0, -1.0}) {
        if (sign < 0.0 && complex_input) break;
        const double a = std::min(sign * k.low_hz, sign * k.high_hz) - center_hz;
        const double b = std::max(sign * k.low_hz, sign * k.high_hz) - center_hz;
        const double w = std::min(b - a, 2.0 * pass_hz);
        const bool above = std::fabs(a) < std::fabs(b);
        const auto removed = [&](double lo, double hi) {
            return -static_cast<double>(iqFilterMeanGainDb(d, static_cast<float>(lo), static_cast<float>(hi)));
        };
        got = std::min({got, removed(a, b), above ? removed(a, a + w) : removed(b - w, b)});
    }
    return got;
}

} // anonymous

ChannelFilterPlan planChannelFiltersUncached(const ChannelFilterRequest& q) {
    using namespace channelizer;
    ChannelFilterPlan p;
    p.rate = planRateFactor(q.device_rate_hz, q.ofdm_rate_hz);
    if (!p.rate.ok) {
        p.refusal = p.rate.refusal;
        return p;
    }
    const double fd = static_cast<double>(q.device_rate_hz);
    const double fo = static_cast<double>(q.ofdm_rate_hz);
    const double P  = q.pass_edge_hz;
    const double R  = q.acquisition_range_hz;
    const double r  = fd / fo;                       // device samples per OFDM sample
    // Floors this request holds the filters to. Stated figures (a caller that
    // knows its carrier's highest mode) replace today's constants; the design
    // attenuation follows the highest of them so the Kaiser design can reach it.
    // A neighbor's leftover reaches the demodulated bins only through the receiver's FFT window
    // (rxLeakageReliefDb), so the filter owes it that much less; never under the wide floor.
    // The leftover keeps half of the interference budget (kTxImageHeadroomDb, 3 dB, under the
    // whole figure); the neighbor's transmitted skirt and images take the other half.
    const double relief_fg = rxLeakageReliefDb(q);
    const double req_fg = q.required_rejection_db > 0.0
        ? (relief_fg > 0.0
               ? std::max(q.required_rejection_db + static_cast<double>(kTxImageHeadroomDb) - relief_fg,
                          std::min(q.required_rejection_db, static_cast<double>(kMinWideForeignRejectionDb)))
               : q.required_rejection_db)
        : static_cast<double>(kMinForeignRejectionDb);
    const double req_wide = q.wide_required_rejection_db > 0.0 ? q.wide_required_rejection_db
                                                               : static_cast<double>(kMinWideForeignRejectionDb);
    const double req_img = q.image_required_rejection_db > 0.0 ? q.image_required_rejection_db
                         : q.required_rejection_db > 0.0       ? q.required_rejection_db
                                                               : static_cast<double>(kMinImageRejectionDb);
    double atten0 = static_cast<double>(kAttenDb);
    if (q.required_rejection_db > 0.0) atten0 = std::max(atten0, q.required_rejection_db + 6.0);
    if (q.wide_required_rejection_db > 0.0) atten0 = std::max(atten0, q.wide_required_rejection_db + 6.0);
    if (q.image_required_rejection_db > 0.0) atten0 = std::max(atten0, q.image_required_rejection_db + 6.0);
    // The nearest keep-out of the list, when the foreign edge is another carrier: one that lies nearer
    // than that carrier is where the filter has to stop, at the keep-out's own floors.
    double keep_edge_hz = 0.0, keep_fg = 0.0, keep_wide = 0.0;
    if (q.foreign_source == StopEdgeSource::Neighbor) {
        for (const KeepOutFloor& k : q.keep_out) {
            const NearestForeign nf = nearestForeignEdgeHz(q.center_hz, {{k.low_hz, k.high_hz, StopEdgeSource::KeepOut}});
            if (keep_fg > 0.0 && nf.edge_hz > keep_edge_hz) continue;
            const bool same = keep_fg > 0.0 && nf.edge_hz == keep_edge_hz;
            keep_edge_hz = nf.edge_hz;
            keep_fg = same ? std::max(keep_fg, k.floor_db) : k.floor_db;
            keep_wide = same ? std::max(keep_wide, k.wide_floor_db) : k.wide_floor_db;
        }
    }
    const bool keep_nearer = keep_fg > 0.0 && keep_edge_hz < q.foreign_edge_hz;
    if (keep_nearer) atten0 = std::max({atten0, keep_fg + 6.0, keep_wide + 6.0});
    const double A  = atten0;

    if (!(P > 0.0) || !std::isfinite(P))
        { p.refusal = "The occupied band must reach above 0 Hz from the carrier center."; return p; }
    if (!(R >= 0.0) || !std::isfinite(R))
        { p.refusal = "The carrier-offset acquisition range must be 0 Hz or more."; return p; }
    if (!(q.foreign_edge_hz >= 0.0) || !std::isfinite(q.foreign_edge_hz))
        { p.refusal = "The distance to the nearest foreign signal must be 0 Hz or more."; return p; }
    const double low_rate = std::min(fd, fo);
    if (P + R >= 0.5 * low_rate - 1e-9) {
        p.refusal = fmtStr("The occupied band reaches %.6g Hz from the carrier center (with the "
                           "acquisition range), which is not below half of the lower of the "
                           "device rate (%.0f Hz) and the OFDM rate (%.0f Hz); narrow the band "
                           "or raise the rates.", P + R, fd, fo);
        return p;
    }
    double D = 0.0;
    if (!q.complex_input) {
        if (!(q.center_hz > 0.0) || !(q.center_hz < 0.5 * fd)) {
            p.refusal = fmtStr("The carrier center of %.6g Hz must be above 0 Hz and below half "
                               "the device rate (%.6g Hz).", q.center_hz, 0.5 * fd);
            return p;
        }
        D = std::min(2.0 * q.center_hz, fd - 2.0 * q.center_hz);
    } else if (!(std::fabs(q.center_hz) < 0.5 * fd)) {
        p.refusal = fmtStr("The carrier offset of %.6g Hz must be inside +/- half the device "
                           "rate (%.6g Hz).", q.center_hz, 0.5 * fd);
        return p;
    }
    if (q.foreign_source != StopEdgeSource::None &&
        q.foreign_source != StopEdgeSource::KeepOut &&
        q.foreign_source != StopEdgeSource::Neighbor)
        { p.refusal = "The foreign signal must be a keep-out or a neighbor carrier."; return p; }
    if (q.foreign_source != StopEdgeSource::None && !(q.foreign_edge_hz > 0.0)) {
        p.refusal = std::string("The carrier center lies inside ") +
                    edgeName(q.foreign_source) + "; move the band away from it.";
        return p;
    }

    p.pass_edge_hz = P;
    p.wide_pass_edge_hz = P + R;
    p.cp_samples = static_cast<double>(q.cp_samples);
    p.span_budget = static_cast<double>(kCpFraction) * p.cp_samples;
    const double budget = p.span_budget;
    const double half = 0.5 * budget;

    // ---- stop edges ------------------------------------------------------
    struct Edge { double hz; StopEdgeSource src; };
    // The image (mixing image of a real route) and the alias (OFDM rate below
    // the device rate): the edges an image floor protects. Zero hz = none.
    Edge img_edge{0.0, StopEdgeSource::None};
    if (!q.complex_input) img_edge = {D - P, StopEdgeSource::Image};
    Edge alias_edge{0.0, StopEdgeSource::None};
    if (fo < fd) alias_edge = {fo - P, StopEdgeSource::Alias};
    const bool have_img = img_edge.src != StopEdgeSource::None;
    const bool have_alias = alias_edge.src != StopEdgeSource::None;
    Edge fgn{q.foreign_edge_hz, q.foreign_source};
    const bool have_fgn = fgn.src != StopEdgeSource::None;

    // Receive: the nearest of the three.
    Edge rx_edge{0.0, StopEdgeSource::None};
    auto consider = [](Edge& best, const Edge& e) {
        if (e.src == StopEdgeSource::None) return;
        if (best.src == StopEdgeSource::None || e.hz < best.hz) best = e;
    };
    consider(rx_edge, img_edge);
    consider(rx_edge, alias_edge);
    consider(rx_edge, fgn);
    if (keep_nearer) consider(rx_edge, Edge{keep_edge_hz, StopEdgeSource::KeepOut});
    // Transmit: the nearer of the interpolation image and the mixing image.
    Edge tx_edge{0.0, StopEdgeSource::None};
    consider(tx_edge, img_edge);
    consider(tx_edge, alias_edge);
    p.rx_stop_edge_hz = rx_edge.hz;
    p.rx_stop_source  = rx_edge.src;
    p.tx_stop_edge_hz = tx_edge.hz;
    p.tx_stop_source  = tx_edge.src;

    if (rx_edge.src != StopEdgeSource::None && R > 0.0 && rx_edge.hz > P &&
        P + R >= rx_edge.hz) {
        p.refusal = fmtStr("The acquisition range of %.6g Hz reaches ", R) +
                    edgeName(rx_edge.src) + fmtStr(" %.6g Hz from the carrier center; reduce "
                    "the range or move the band.", rx_edge.hz);
        return p;
    }

    // The window method's ripple at the passband edge is a little above the
    // design attenuation's figure when the length is short. The length is
    // fixed first; the design attenuation is raised in 1 dB steps (a slightly
    // wider transition for the same length) until the measured passband
    // deviation is at most 0.028 dB, inside the +/-0.03 dB the class promises.
    // The transmit filter's design attenuation follows its own image floor when that is the
    // highest requested of it (the receive designs keep the attenuation the receive floors set).
    // The radiated image's floor is the larger of the standard 30 dB and the caller's figure:
    // the joint plan states what the strictest receiver its image reaches needs, plus the
    // headroom, and a lenient neighbor (a QPSK carrier asks 22.6 dB) must not lower it, because
    // the image of a real-IF carrier lands in spectrum nobody planned and 30 dB is the
    // out-of-band default there.
    const double tx_stated = q.tx_image_required_rejection_db;
    const double tx_alias_floor = std::max(tx_stated, static_cast<double>(kMinImageRejectionDb));
    const double atten_tx = std::max(atten0, tx_stated > 0.0 ? tx_alias_floor + 6.0 : 0.0);
    auto designA = [&](double pass, double stop, size_t n, double a0) {
        IQFilterDesign d;
        for (int step = 0; step <= 30; ++step) {
            d = designIQLowpass(fd, static_cast<float>(pass), static_cast<float>(stop),
                                static_cast<float>(a0) + static_cast<float>(step), 0, n);
            if (d.taps.empty() || d.passband_dev_db <= 0.028f) break;
        }
        return d;
    };
    auto design = [&](double pass, double stop, size_t n) { return designA(pass, stop, n, atten0); };
    auto meanDb = [&](const IQFilterDesign& d, double S) {
        return static_cast<double>(iqFilterMeanGainDb(d, static_cast<float>(S),
                                                      static_cast<float>(S + 2.0 * P)));
    };
    // Smallest odd length above `lo` (which fails the floor) up to `hi` that
    // removes `floor_db` of the band starting at S; `hi` when none does.
    auto smallestMeeting = [&](size_t lo, size_t hi, double S, double floor_db, double pass) {
        if (hi <= lo) return lo;
        auto ok = [&](size_t n) { return meanDb(design(pass, S, n), S) <= -floor_db; };
        if (!ok(hi)) return hi;
        while (hi - lo > 2) {
            size_t mid = lo + (hi - lo) / 2;
            if (mid % 2 == 0) ++mid;
            if (mid >= hi) break;
            if (ok(mid)) hi = mid; else lo = mid;
        }
        return hi;
    };
    auto cappedNeed = [&](double S, size_t lo) {
        size_t hi = iqLowpassLength(fd, S - P, A);
        if (hi == 0 || hi > kMaxTaps) hi = kMaxTaps;
        hi = std::max(hi, lo + 2) | 1u;
        return std::min<size_t>(hi, kMaxTaps);
    };

    // ---- the rational stage (fixed cost, both directions) ---------------
    size_t rx_rat_len = 0, tx_rat_len = 0;
    double rx_rat_span = 0.0, tx_rat_span = 0.0;
    if (p.rate.decimation == 0) {
        const PolyphaseConfig pc = rationalConfig(p.rate, P + R);
        if (pc.transition_bw < 0.02f) {
            p.refusal = fmtStr("The occupied band reaches %.6g Hz from the carrier center",
                               P + R);
            if (R > 0.0)
                p.refusal += fmtStr(" (%.6g Hz and the acquisition range of %.6g Hz)", P, R);
            p.refusal += fmtStr(", too close to half of the lower of the device rate (%.0f Hz) "
                                "and the OFDM rate (%.0f Hz) for the rate converter; narrow the "
                                "band or raise the rates.", fd, fo);
            return p;
        }
        if (p.rate.exact_ratio_stage) {
            // Span 2H input samples, in OFDM samples: the receive stage reads
            // device samples (x up/down), the transmit stage OFDM samples.
            const double rx_h = static_cast<double>(
                exactHalfSpan(p.rate, p.rate.device_rate_hz, P + R));
            const double tx_h = static_cast<double>(
                exactHalfSpan(p.rate, p.rate.ofdm_rate_hz, P + R));
            rx_rat_span = 2.0 * rx_h * static_cast<double>(p.rate.up) /
                          static_cast<double>(p.rate.down);
            tx_rat_span = 2.0 * tx_h;
        } else {
            rx_rat_len = rationalLength(p.rate.up, p.rate.down, pc);
            tx_rat_len = rationalLength(p.rate.down, p.rate.up, pc);
            rx_rat_span = static_cast<double>(rx_rat_len - 1) / static_cast<double>(p.rate.down);
            tx_rat_span = static_cast<double>(tx_rat_len - 1) / static_cast<double>(p.rate.down);
        }
    }

    const size_t forced_rx = q.forced_rx_taps ? std::min<size_t>(q.forced_rx_taps | 1u, kMaxTaps) : 0;
    const size_t forced_tx = q.forced_tx_taps ? std::min<size_t>(q.forced_tx_taps | 1u, kMaxTaps) : 0;
    const double fstop_default = 0.5 * fd;
    const double rx_S_design = (rx_edge.src != StopEdgeSource::None) ? rx_edge.hz : fstop_default;
    const double tx_S_design = (tx_edge.src != StopEdgeSource::None) ? tx_edge.hz : fstop_default;
    bool over_for_image = false;
    std::vector<std::string>& notes = p.notes;

    // ---- RX: first pass (half the budget, then the image floor) ---------
    size_t rx_n;
    if (forced_rx) {
        rx_n = forced_rx;
    } else {
        rx_n = std::min<size_t>(oddTapsForSpan(std::max(half - rx_rat_span, 0.0) * r), kMaxTaps);
    }
    // The band's own copy (the mixing image, or the alias of the OFDM rate) owes its floor also when a
    // keep-out lies nearer: a weak one asks for little and would leave the copy where it is. A neighbor
    // carrier's floor is high enough to take the copy behind it with it.
    Edge own{0.0, StopEdgeSource::None};
    if (rx_edge.src != StopEdgeSource::Neighbor) {
        consider(own, img_edge);
        consider(own, alias_edge);
    }
    const bool own_stop = own.src != StopEdgeSource::None && own.hz > P;
    const double own_floor = own.src == StopEdgeSource::Image
                                      ? req_img : static_cast<double>(kMinImageRejectionDb);
    if (!forced_rx && own_stop) {
        IQFilterDesign d = design(P, own.hz, rx_n);
        if (meanDb(d, own.hz) > -own_floor && rx_n < kMaxTaps) {
            rx_n = smallestMeeting(rx_n, cappedNeed(own.hz, rx_n), own.hz,
                                   own_floor, P);
            if ((static_cast<double>(rx_n - 1) / r + rx_rat_span) > half + 1e-9) over_for_image = true;
        }
    } else if (!forced_rx && own.src != StopEdgeSource::None) {
        notes.push_back(std::string("The ") + (own.src == StopEdgeSource::Image
                           ? "mixing image" : "alias of the OFDM rate") +
                       fmtStr(" starts at %.6g Hz, inside the occupied band (%.6g Hz); the "
                              "receive filter cannot remove it.", own.hz, P));
    }

    // ---- TX: its share of the budget, or the RX filter's span if longer --
    size_t tx_n;
    if (forced_tx) {
        tx_n = forced_tx;
    } else {
        const double rx_filter_span = static_cast<double>(rx_n - 1) / r;
        const double share = std::max(half - tx_rat_span, rx_filter_span);
        tx_n = std::min<size_t>(oddTapsForSpan(std::max(share, 0.0) * r), kMaxTaps);
        if (tx_edge.src != StopEdgeSource::None && tx_edge.hz > P) {
            IQFilterDesign d = design(P, tx_edge.hz, tx_n);
            const double tx_image_floor = tx_stated > 0.0 ? tx_alias_floor
                                          : tx_edge.src == StopEdgeSource::Image
                                              ? req_img : static_cast<double>(kMinImageRejectionDb);
            if (meanDb(d, tx_edge.hz) > -tx_image_floor && tx_n < kMaxTaps) {
                tx_n = smallestMeeting(tx_n, cappedNeed(tx_edge.hz, tx_n), tx_edge.hz,
                                       tx_image_floor, P);
            }
            // The floor the receivers beside this carrier ask of its interpolation image and
            // its mixing image, when it is above the standard one: lengthened to meet it, but
            // only inside the whole span budget (a longer transmit filter delays this
            // carrier's own symbols).
            if (tx_alias_floor > static_cast<double>(kMinImageRejectionDb)) {
                const size_t cap_n = std::min<size_t>(oddTapsForSpan(std::max(budget - tx_rat_span, 0.0) * r), kMaxTaps);
                for (const Edge& e : {alias_edge, img_edge}) {
                    if (e.src == StopEdgeSource::None || !(e.hz > P)) continue;
                    auto okAt = [&](size_t n) {
                        return meanDb(designA(P, e.hz, n, atten_tx), e.hz) <= -tx_alias_floor;
                    };
                    if (okAt(tx_n) || cap_n <= tx_n) continue;
                    size_t lo = tx_n, hi = cap_n;
                    if (!okAt(hi)) { tx_n = hi; continue; }
                    while (hi - lo > 2) {
                        size_t mid = lo + (hi - lo) / 2;
                        if (mid % 2 == 0) ++mid;
                        if (mid >= hi) break;
                        if (okAt(mid)) hi = mid; else lo = mid;
                    }
                    tx_n = hi;
                }
            }
        } else if (tx_edge.src != StopEdgeSource::None) {
            notes.push_back(std::string("The transmit ") +
                (tx_edge.src == StopEdgeSource::Image ? "mixing image" : "interpolation image") +
                fmtStr(" starts at %.6g Hz, inside the occupied band (%.6g Hz); the transmit "
                       "filter cannot remove it.", tx_edge.hz, P));
        }
    }
    const double tx_span_val = static_cast<double>(tx_n - 1) / r + tx_rat_span;
    if (!forced_tx && tx_span_val > half + 1e-9) over_for_image = true;

    // ---- RX: the foreign floor -------------------------------------------
    // The floors of the edge the filter stops at: the foreign one's, or those of a keep-out before it.
    const bool stop_is_keep = keep_nearer && rx_edge.src == StopEdgeSource::KeepOut;
    const double stop_fg   = stop_is_keep ? keep_fg : req_fg;
    const double stop_wide = stop_is_keep ? keep_wide : req_wide;
    const bool rx_foreign_stop = rx_edge.src == StopEdgeSource::KeepOut ||
                                 rx_edge.src == StopEdgeSource::Neighbor;
    if (!forced_rx && rx_foreign_stop) {
        const double S = rx_edge.hz;
        if (!(S > P)) {
            p.refusal = std::string("The receive filter cannot keep ") + edgeName(rx_edge.src) +
                fmtStr(" out of the band: it starts %.6g Hz from the carrier center, inside the "
                       "occupied band (%.6g Hz); move the band away from it.", S, P);
            return p;
        }
        const double allowed = std::max(budget - tx_span_val, 0.0);
        size_t cap = std::min<size_t>(oddTapsForSpan(std::max(allowed - rx_rat_span, 0.0) * r), kMaxTaps);
        size_t need = iqLowpassLength(fd, S - P, A);
        size_t n = need ? std::min(need, cap) : cap;
        n = std::max(n, rx_n);                             // not shorter than the band's own copy needs
        cap = std::max(cap, rx_n);
        n |= 1u;
        rx_n = n;
        const IQFilterDesign d = design(P, S, rx_n);
        const double rej = meanDb(d, S);
        if (rej > -stop_fg) {
            const size_t n30 = smallestMeeting(rx_n, cappedNeed(S, rx_n), S, stop_fg, P);
            const double need_span = static_cast<double>(n30 - 1) / r + rx_rat_span;
            p.refusal = std::string("The receive filter that keeps ") + edgeName(rx_edge.src) +
                fmtStr(" %.6g Hz from the carrier center out of the band needs %.3g OFDM "
                       "samples, more than the %.3g the cyclic prefix of %.3g samples allows "
                       "(it would remove %.1f dB, at least ",
                       S, need_span, allowed, p.cp_samples, -rej) +
                fmtStr("%.3g dB is needed); lengthen the cyclic prefix, or move the band "
                       "away from it.", stop_fg);
            return p;
        }
        // The wide filter (passband to P + R, same length) removes less of the
        // same band: its transition is R narrower. It must still remove
        // kMinWideForeignRejectionDb; a longer filter within the same budget is
        // tried before the plan is refused.
        if (R > 0.0 && rx_n >= 3) {
            const double wide_floor = stop_wide;
            const double wide_rej = meanDb(design(P + R, S, rx_n), S);
            if (wide_rej > -wide_floor) {
                size_t hi = iqLowpassLength(fd, S - P - R, A);
                if (hi == 0 || hi > kMaxTaps) hi = kMaxTaps;
                hi = std::min<size_t>(std::max(hi, rx_n + 2) | 1u, kMaxTaps);
                const size_t nw = smallestMeeting(rx_n, hi, S, wide_floor, P + R);
                if (nw <= cap && meanDb(design(P + R, S, nw), S) <= -wide_floor) {
                    rx_n = nw;
                } else {
                    const double need_span = static_cast<double>(nw - 1) / r + rx_rat_span;
                    p.refusal = std::string("The wide receive filter that keeps ") + edgeName(rx_edge.src) +
                        fmtStr(" %.6g Hz from the carrier center out of the band while the receiver "
                               "searches its acquisition range of %.6g Hz (passband to %.6g Hz) needs",
                               S, R, P + R) +
                        fmtStr(" %.3g OFDM samples, more than the %.3g the cyclic prefix of %.3g samples "
                               "allows (it would remove %.1f dB, at least %.3g dB is needed); lengthen "
                               "the cyclic prefix, reduce the acquisition range, or move the band away "
                               "from it.", need_span, allowed, p.cp_samples, -wide_rej, wide_floor);
                    return p;
                }
            }
        }
    }

    // ---- RX: a foreign signal beyond the stop edge -------------------------
    // A keep-out beyond the image or the alias edge, or a carrier behind a keep-out.
    // The stop edge is then the nearer image or alias, and the filter designed for it owes that
    // edge only the image's floor. A keep-out farther out still needs its own: it is measured on
    // the filter as built, and the filter is lengthened inside the cyclic prefix budget until the
    // floor is reached. Keep-outs still farther out, and every keep-out's copy at the other sign of
    // frequency, lie deeper in the stop band, so the nearest one covers them.
    const bool rx_foreign_beyond = stop_is_keep || (!rx_foreign_stop && fgn.src == StopEdgeSource::KeepOut);
    if (!forced_rx && rx_foreign_beyond) {
        const double S = fgn.hz;
        if (!(S > P)) {
            p.refusal = std::string("The receive filter cannot keep ") + edgeName(fgn.src) +
                fmtStr(" out of the band: it starts %.6g Hz from the carrier center, inside the "
                       "occupied band (%.6g Hz); move the band away from it.", S, P);
            return p;
        }
        const double allowed = std::max(budget - tx_span_val, 0.0);
        const size_t cap = std::min<size_t>(oddTapsForSpan(std::max(allowed - rx_rat_span, 0.0) * r), kMaxTaps);
        // The narrow filter, and while the receiver searches the wide one, at S.
        auto rejects = [&](size_t n, bool wide) {
            return -meanDb(design(wide ? P + R : P, rx_S_design, n), S);
        };
        for (const bool wide : {false, true}) {
            if (wide && !(R > 0.0 && rx_n >= 3)) break;
            const double floor_db = wide ? req_wide : req_fg;
            const double got = rejects(rx_n, wide);
            if (got >= floor_db) continue;
            size_t lo = rx_n, hi = kMaxTaps;
            const bool reachable = rejects(hi, wide) >= floor_db;
            while (reachable && hi > lo + 2) {
                size_t mid = lo + (hi - lo) / 2;
                if (mid % 2 == 0) ++mid;
                if (mid >= hi) break;
                if (rejects(mid, wide) >= floor_db) hi = mid; else lo = mid;
            }
            if (reachable && hi <= cap) { rx_n = hi; continue; }
            const double best = std::max(got, cap > rx_n ? rejects(cap, wide) : got);
            p.refusal = std::string(wide ? "The wide receive filter" : "The receive filter") +
                " that keeps " + edgeName(fgn.src) +
                fmtStr(" %.6g Hz from the carrier center out of the band", S) +
                (wide ? fmtStr(" while the receiver searches its acquisition range of %.6g Hz", R)
                      : std::string()) +
                (reachable ? fmtStr(" needs %.3g OFDM samples, more than the %.3g that the cyclic prefix "
                                    "of %.3g samples leaves beside the transmit filter",
                                    static_cast<double>(hi - 1) / r + rx_rat_span, allowed, p.cp_samples)
                           : std::string(" cannot reach the rejection at any length")) +
                fmtStr(" (it would remove %.1f dB, at least %.3g dB is needed, %.1f dB short); ",
                       best, floor_db, floor_db - best) +
                (wide ? "lengthen the cyclic prefix, reduce the acquisition range, or move the band "
                        "away from it."
                      : "lengthen the cyclic prefix, or move the band away from it.");
            return p;
        }
    }

    // ---- RX: every keep-out on the filter as built ------------------------
    // The edges above are judged by the mean over twice the passband from the nearest foreign edge.
    // A keep-out narrower than that at the stop edge is removed less than the mean says, and one behind
    // another carrier was not judged at all.
    if (!forced_rx && !q.keep_out.empty()) {
        const double allowed = std::max(budget - tx_span_val, 0.0);
        size_t cap = std::max(rx_n, std::min<size_t>(oddTapsForSpan(std::max(allowed - rx_rat_span, 0.0) * r), kMaxTaps));
        double top_floor = 0.0;
        for (const KeepOutFloor& k : q.keep_out)
            top_floor = std::max({top_floor, k.floor_db, R > 0.0 ? k.wide_floor_db : 0.0});
        // The band's own copy may take the filters past the span budget, by more for a higher mode. Where it
        // is what the filter stops at, a keep-out may take the length that a copy with its floor would.
        if (own_stop && own.hz == rx_edge.hz)
            cap = std::max(cap, smallestMeeting(rx_n, cappedNeed(own.hz, rx_n), own.hz,
                                                std::min(top_floor, kMostImageFloorDb), P));
        struct Missed { double db = -1e9, got = 0.0; const KeepOutFloor* k = nullptr; bool wide = false; };
        struct Judged { Missed keep; double edges = -1e9; };   // edges: the nearest edge's own floors
        auto judge = [&](size_t n, double a) {
            Judged j;
            for (const bool wide : {false, true}) {
                if (wide && !(R > 0.0 && n >= 3)) break;
                const IQFilterDesign d = designA(wide ? P + R : P, rx_S_design, n, a);
                if (rx_foreign_stop || rx_foreign_beyond)
                    j.edges = std::max(j.edges, (wide ? req_wide : req_fg) + meanDb(d, fgn.hz));
                if (!wide && own_stop)
                    j.edges = std::max(j.edges, own_floor + meanDb(d, own.hz));
                for (const KeepOutFloor& k : q.keep_out) {
                    const double floor_db = wide ? k.wide_floor_db : k.floor_db;
                    if (!(floor_db > 1.0)) continue;      // 1 dB is the least a floor is stated as: nothing to remove
                    const double got = keepOutRemovedDb(d, q.center_hz, q.complex_input, P, k);
                    if (floor_db - got > j.keep.db) j.keep = {floor_db - got, got, &k, wide};
                }
            }
            return j;
        };
        constexpr double kShort = 0.1;                    // dB
        const Judged first = judge(rx_n, atten0);
        if (first.keep.db > kShort) {
            const double edges = std::max(first.edges, 0.0) + 1e-9;
            Missed least = first.keep;
            bool met = false;
            for (const double a : {atten0, std::max(atten0, top_floor + 6.0)}) {
                auto ok = [&](size_t n) {
                    const Judged j = judge(n, a);
                    if (j.edges <= edges && j.keep.db < least.db) least = j.keep;
                    return j.edges <= edges && j.keep.db <= kShort;
                };
                size_t lo = rx_n, hi = cap;
                if (!ok(hi)) continue;
                while (hi > lo + 2) {
                    size_t mid = lo + (hi - lo) / 2;
                    if (mid % 2 == 0) ++mid;
                    if (mid >= hi) break;
                    if (ok(mid)) hi = mid; else lo = mid;
                }
                rx_n = hi;
                atten0 = a;
                met = true;
                break;
            }
            if (!met) {
                p.refusal = (least.wide ? fmtStr("While the receiver searches, its wide filter removes %.1f dB", least.got)
                                        : fmtStr("The receive filter removes %.1f dB", least.got)) +
                    fmtStr(" of the keep-out %.6g to %.6g Hz, %.1f dB short of the %.1f dB needed; ",
                           least.k->low_hz, least.k->high_hz, least.db, least.db + least.got) +
                    (least.wide ? "lengthen the cyclic prefix, reduce the acquisition range, or move the band away from it."
                                : "lengthen the cyclic prefix, choose a lower mode, or move the band away from it.");
                return p;
            }
        }
    }

    // ---- final designs -----------------------------------------------------
    p.rx_narrow = design(P, rx_S_design, rx_n);
    if (rx_n >= 3) {
        p.rx_wide = design(P + R, rx_S_design, rx_n);
        if (p.rx_wide.taps.empty()) p.rx_wide.taps = deltaTaps(rx_n);
    } else {
        p.rx_wide = p.rx_narrow;
    }
    if (R <= 0.0) p.rx_wide = p.rx_narrow;
    p.rx_wide.pass_edge_hz = static_cast<float>(P + R);
    p.tx = designA(P, tx_S_design, tx_n, atten_tx);
    // A design whose cutoff reaches Nyquist is a pass-through with no taps and
    // no delay: the spans and delays below are those of what is really built.
    if (p.rx_narrow.taps.empty()) { rx_n = 1; p.rx_wide = p.rx_narrow; p.rx_wide.pass_edge_hz = static_cast<float>(P + R); }
    if (p.tx.taps.empty()) tx_n = 1;

    // Measured rejections.
    {
        Edge imgOrAlias{0.0, StopEdgeSource::None};
        consider(imgOrAlias, img_edge);
        consider(imgOrAlias, alias_edge);
        if (imgOrAlias.src != StopEdgeSource::None && imgOrAlias.hz > 0.0)
            p.rx_image_rejection_db = std::min(0.0, meanDb(p.rx_narrow, imgOrAlias.hz));
        if (tx_edge.src != StopEdgeSource::None && tx_edge.hz > 0.0)
            p.tx_image_rejection_db = std::min(0.0, meanDb(p.tx, tx_edge.hz));
        if (have_fgn) {
            p.rx_foreign_rejection_db = std::min(0.0, meanDb(p.rx_narrow, fgn.hz));
            p.rx_wide_foreign_rejection_db = std::min(0.0, meanDb(p.rx_wide, fgn.hz));
            if (R > 0.0 && !forced_rx && p.rx_wide_foreign_rejection_db > -static_cast<double>(kMinForeignRejectionDb))
                notes.push_back(std::string("While the receiver searches, the wide receive filter removes ") +
                                fmtStr("%.1f dB of ", -p.rx_wide_foreign_rejection_db) + edgeName(fgn.src) +
                                fmtStr(" (%.1f dB once it has locked and the filter narrows).",
                                       -p.rx_foreign_rejection_db));
        }
    }
    (void)have_img; (void)have_alias;
    // The floors the request stated, against what the final taps measure.
    p.floor_met = true;
    if ((rx_foreign_stop || rx_foreign_beyond) && !forced_rx) {
        if (-p.rx_foreign_rejection_db < req_fg - 1e-6 ||
            (R > 0.0 && -p.rx_wide_foreign_rejection_db < req_wide - 1e-6))
            p.floor_met = false;
    }
    if (!forced_rx && own_stop && own.src == StopEdgeSource::Image &&
               -p.rx_image_rejection_db < req_img - 1e-6) {
        p.floor_met = false;
    }

    // The transmit floor above the standard one, against what the final taps measure at each of
    // the two images (the lengthening above stops at the span budget).
    p.tx_floor_met = true;
    // A forced length is judged the same way: it is never lengthened, so what it measures is what
    // the neighbors receive.
    if (tx_alias_floor > static_cast<double>(kMinImageRejectionDb)) {
        for (const Edge& e : {alias_edge, img_edge}) {
            if (e.src == StopEdgeSource::None || !(e.hz > P)) continue;
            const double got = -std::min(0.0, meanDb(p.tx, e.hz));
            if (got < tx_alias_floor - 1e-6) {
                p.tx_floor_met = false;
                const std::string what = e.src == StopEdgeSource::Image ? " of the mixing image"
                                                                        : " of the interpolation image";
                if (forced_tx)
                    notes.push_back(std::string("The transmit filter removes ") + fmtStr("%.1f dB", got) + what +
                                    fmtStr(" from %.6g Hz, less than the %.1f dB the receivers beside it ask: its "
                                           "length is set by hand to %.0f taps. What reaches a neighbor's band is "
                                           "judged at the real gap.",
                                           e.hz, tx_alias_floor, static_cast<double>(tx_n)));
                else
                    notes.push_back(std::string("The transmit filter removes ") + fmtStr("%.1f dB", got) + what +
                                    fmtStr(" from %.6g Hz, less than the %.1f dB the receivers beside it ask: the span "
                                           "budget of %.3g OFDM samples stops the filter at %.0f taps. What reaches a "
                                           "neighbor's band is judged at the real gap.",
                                           e.hz, tx_alias_floor, p.span_budget, static_cast<double>(tx_n)));
            }
        }
    }

    // ---- spans and delays --------------------------------------------------
    p.rx_span = static_cast<double>(rx_n - 1) / r + rx_rat_span;
    p.tx_span = static_cast<double>(tx_n - 1) / r + tx_rat_span;
    p.over_budget = p.rx_span + p.tx_span > p.span_budget + 1e-3;
    if (over_for_image && p.over_budget) {
        notes.push_back(fmtStr("The channel filters span %.3g OFDM samples together, more than "
                               "the %.3g that half the cyclic prefix allows: the image of the "
                               "band had to be removed.", p.rx_span + p.tx_span, p.span_budget));
    }
    p.rx_group_delay = 0.5 * static_cast<double>(rx_n - 1) / r + 0.5 * rx_rat_span;
    p.tx_group_delay = 0.5 * static_cast<double>(tx_n - 1) / r + 0.5 * tx_rat_span;
    p.ok = true;
    return p;
}

namespace {

// Zeros on both sides up to `want` taps; returns how many were added on each. No taps is a delta.
size_t fillOut(std::vector<float>& taps, size_t want) {
    const size_t have = std::max<size_t>(taps.size(), 1);
    if (want <= have) return 0;
    const size_t side = (want - have + 1) / 2;
    if (taps.empty()) taps.assign(1, 1.f);
    taps.insert(taps.begin(), side, 0.f);
    taps.insert(taps.end(), side, 0.f);
    return side;
}

// Whether a converter running on `now` can go on with `f`.
bool canExchange(const ChannelFilterPlan& f, const ChannelFilterPlan& now) {
    return f.ok && f.rate.device_rate_hz == now.rate.device_rate_hz && f.rate.ofdm_rate_hz == now.rate.ofdm_rate_hz &&
           f.pass_edge_hz == now.pass_edge_hz && f.wide_pass_edge_hz == now.wide_pass_edge_hz;
}

} // anonymous

ChannelFilterPlan holdFilterDelay(ChannelFilterPlan p, size_t rx_taps, size_t tx_taps) {
    if (!p.ok) return p;
    const double r = static_cast<double>(p.rate.device_rate_hz) / static_cast<double>(p.rate.ofdm_rate_hz);
    const double rx_side = static_cast<double>(fillOut(p.rx_narrow.taps, rx_taps)) / r;
    fillOut(p.rx_wide.taps, rx_taps);
    const double tx_side = static_cast<double>(fillOut(p.tx.taps, tx_taps)) / r;
    p.rx_span += 2.0 * rx_side;
    p.rx_group_delay += rx_side;
    p.tx_span += 2.0 * tx_side;
    p.tx_group_delay += tx_side;
    return p;
}

// =========================================================================
// Squelch and AGC configuration helpers
// =========================================================================

ChannelSquelchConfig squelchFromLegacy(bool enabled, float open_db, float close_db,
                                       float ema_alpha, uint32_t attack_samples,
                                       uint32_t hold_samples, uint32_t legacy_rate_hz) {
    if (legacy_rate_hz == 0)
        throw std::invalid_argument("The legacy squelch rate must be above 0 Hz.");
    if (!(ema_alpha > 0.f) || !(ema_alpha < 1.f))
        throw std::invalid_argument("The legacy squelch EMA constant must be between 0 and 1.");
    const double rate = static_cast<double>(legacy_rate_hz);
    ChannelSquelchConfig c;
    c.enabled = enabled;
    c.open_dbfs = open_db;
    c.close_dbfs = close_db;
    c.time_constant_s = -1.0 / (std::log(1.0 - static_cast<double>(ema_alpha)) * rate);
    c.attack_s = static_cast<double>(attack_samples) / rate;
    c.hold_s = static_cast<double>(hold_samples) / rate;
    return c;
}

ChannelAgcConfig agcFromLegacy(const AGCConfig& agc, uint32_t legacy_rate_hz,
                               uint32_t ofdm_rate_hz) {
    if (legacy_rate_hz == 0 || ofdm_rate_hz == 0)
        throw std::invalid_argument("The AGC rates must be above 0 Hz.");
    ChannelAgcConfig c;
    c.target_rms = agc.target_rms * std::sqrt(2.f);
    c.max_step_db = agc.max_step_db;
    c.min_gain_db = agc.min_gain;
    c.max_gain_db = agc.max_gain;
    c.initial_gain_db = agc.initial_gain;
    c.attack_s = agc.attack_ms / 1000.f;
    c.release_s = agc.release_ms / 1000.f;
    c.block_samples = agc.block_size == 0 ? 0 :
        static_cast<size_t>(std::llround(static_cast<double>(agc.block_size) *
                                         static_cast<double>(ofdm_rate_hz) /
                                         static_cast<double>(legacy_rate_hz)));
    return c;
}

// =========================================================================
// Filters on complex samples
// =========================================================================

namespace {

// Decimating FIR with real taps on complex samples. Output k is the
// full-rate filter output at input index k x decim, so its group delay is
// (taps - 1) / 2 input samples. An empty tap set selects every decim-th input.
class DecimFir {
public:
    void configure(size_t n, size_t decim) {
        n_ = n;
        decim_ = decim ? decim : 1;
        reset();
    }
    void reset() {
        pos_ = 0;
        count_ = 0;
        re_.assign(2 * std::max<size_t>(n_, 1), 0.f);
        im_.assign(2 * std::max<size_t>(n_, 1), 0.f);
    }
    // Push one sample; true with `out` set when an output is due.
    bool push(float xr, float xi, const float* taps, ComplexSample& out) {
        bool have = false;
        if (n_ == 0) {
            if (count_ == 0) { out = ComplexSample(xr, xi); have = true; }
        } else {
            re_[pos_] = xr;       re_[pos_ + n_] = xr;
            im_[pos_] = xi;       im_[pos_ + n_] = xi;
            if (count_ == 0) {
                const float* hr = re_.data() + pos_ + 1;
                const float* hi = im_.data() + pos_ + 1;
                float ar = 0.f, ai = 0.f;
                for (size_t j = 0; j < n_; ++j) {
                    ar += taps[j] * hr[j];
                    ai += taps[j] * hi[j];
                }
                out = ComplexSample(ar, ai);
                have = true;
            }
            if (++pos_ == n_) pos_ = 0;
        }
        if (++count_ == decim_) count_ = 0;
        return have;
    }
    size_t length() const { return n_; }
    // Index (counted in pushes since reset) of the next push.
    size_t phase() const { return count_; }

private:
    size_t n_ = 0, decim_ = 1, pos_ = 0, count_ = 0;
    std::vector<float> re_, im_;
};

// Interpolating FIR: zero stuffing by L, then real taps, as a polyphase
// bank. Gain L so a tone keeps its amplitude. Empty taps = a single tap.
class InterpFir {
public:
    void configure(const std::vector<float>& taps, size_t L) {
        L_ = L ? L : 1;
        const std::vector<float> h = taps.empty() ? std::vector<float>(1, 1.f) : taps;
        P_ = (h.size() + L_ - 1) / L_;
        coef_.assign(L_ * P_, 0.f);
        for (size_t i = 0; i < h.size(); ++i)
            coef_[(i % L_) * P_ + i / L_] = h[i] * static_cast<float>(L_);
        reset();
    }
    // Other taps of the same length, the samples held kept.
    void exchange(const std::vector<float>& h) {
        for (size_t i = 0; i < h.size(); ++i)
            coef_[(i % L_) * P_ + i / L_] = h[i] * static_cast<float>(L_);
    }
    void reset() {
        pos_ = 0;
        re_.assign(2 * P_, 0.f);
        im_.assign(2 * P_, 0.f);
    }
    // One input sample in, L output samples appended to `out`.
    void push(ComplexSample x, ComplexBuf& out) {
        re_[pos_] = x.real();   re_[pos_ + P_] = x.real();
        im_[pos_] = x.imag();   im_[pos_ + P_] = x.imag();
        // newest at pos_ + P_ ... oldest at pos_ + 1; tap k pairs with newest - k
        const float* hr = re_.data() + pos_ + 1;
        const float* hi = im_.data() + pos_ + 1;
        for (size_t ph = 0; ph < L_; ++ph) {
            const float* c = coef_.data() + ph * P_;
            float ar = 0.f, ai = 0.f;
            for (size_t k = 0; k < P_; ++k) {
                const float cc = c[k];
                ar += cc * hr[P_ - 1 - k];
                ai += cc * hi[P_ - 1 - k];
            }
            out.emplace_back(ar, ai);
        }
        if (++pos_ == P_) pos_ = 0;
    }

private:
    size_t L_ = 1, P_ = 1, pos_ = 0;
    std::vector<float> coef_, re_, im_;
};

} // anonymous

// =========================================================================
// RxChannelizer
// =========================================================================

struct RxChannelizer::Impl {
    RxChannelizerConfig cfg;
    double fd = 0.0, fo = 0.0;
    size_t M = 1;                    // decimation of the filter stage
    bool rational = false;
    bool have_range = false;

    TableNCO nco;
    double center_hz = 0.0;
    bool wide = false;

    DecimFir fir;
    const float* taps_narrow = nullptr;
    const float* taps_wide = nullptr;
    std::vector<float> narrow_store, wide_store;
    std::unique_ptr<RationalResampler> rs;
    std::unique_ptr<ExactRatioResampler> xs;

    // Squelch.
    bool sq_enabled = false;
    bool sq_open = false;
    size_t attack_n = 1, hold_n = 1, delay_n = 0;
    size_t above = 0, below = 0;
    float sq_alpha = 0.f;
    float open_db = 0.f, close_db = 0.f;
    float level_pow = 0.f;
    std::vector<ComplexSample> dline;
    size_t dpos = 0;
    std::vector<float> win;          // powers of the last attack_n samples
    size_t wpos = 0;
    double wsum = 0.0;

    // AGC.
    float target = 0.f;
    float alpha_attack = 0.f, alpha_release = 0.f;
    float gain_db = 0.f, gain = 1.f;
    float min_db = 0.f, max_db = 0.f;
    float est_rms = 0.f;
    size_t block_size = 256, block_fill = 0;
    double block_acc = 0.0;
    bool level_primed = false, gain_primed = false;
    bool locked = false;
    bool burst_hold = false;
    size_t hold_left = 0;
    size_t burst_hold_n = 0;
    std::vector<float> gain_ring;

    uint64_t in_count = 0, out_count = 0;
    ComplexBuf filt, rsout;

    explicit Impl(const RxChannelizerConfig& c) : cfg(c) {
        if (!cfg.filters.ok)
            throw std::invalid_argument(cfg.filters.refusal.empty()
                ? std::string("The channel filter plan is not usable.") : cfg.filters.refusal);
        const ChannelFilterPlan& f = cfg.filters;
        fd = static_cast<double>(f.rate.device_rate_hz);
        fo = static_cast<double>(f.rate.ofdm_rate_hz);
        rational = f.rate.decimation == 0;
        M = rational ? 1 : f.rate.decimation;
        have_range = f.wide_pass_edge_hz > f.pass_edge_hz;

        const ChannelSquelchConfig& s = cfg.squelch;
        sq_enabled = s.enabled;
        if (sq_enabled) {
            if (!(s.open_dbfs > s.close_dbfs))
                throw std::invalid_argument(fmtStr("The squelch opens at %.1f dBFS and closes at "
                    "%.1f dBFS; the opening level must be above the closing level.",
                    static_cast<double>(s.open_dbfs), static_cast<double>(s.close_dbfs)));
            if (!(s.time_constant_s > 0.0) || !(s.attack_s > 0.0) || !(s.hold_s > 0.0))
                throw std::invalid_argument("The squelch time constant, attack time, and hold "
                                            "time must each be above 0 s.");
            const double dsec = s.attack_s + 5.0 * s.time_constant_s;
            if (dsec > 1.0)
                throw std::invalid_argument(fmtStr("The squelch delay line of %.3g s is longer "
                    "than 1 s; shorten the attack time or the time constant.", dsec));
            delay_n = static_cast<size_t>(std::ceil(dsec * fo));
            attack_n = std::max<size_t>(1, static_cast<size_t>(std::llround(s.attack_s * fo)));
            hold_n = std::max<size_t>(1, static_cast<size_t>(std::llround(s.hold_s * fo)));
            open_db = s.open_dbfs;
            close_db = s.close_dbfs;
            win.assign(attack_n, 0.f);
            dline.assign(delay_n, ComplexSample(0.f, 0.f));
        }
        {
            const double tau = s.time_constant_s > 0.0 ? s.time_constant_s : 0.000427;
            sq_alpha = static_cast<float>(1.0 - std::exp(-1.0 / (fo * tau)));
        }

        const ChannelAgcConfig& a = cfg.agc;
        target = a.target_rms;
        alpha_attack = 1.f - std::exp(-1.f / (static_cast<float>(fo) * std::max(a.attack_s, 1e-6f)));
        alpha_release = 1.f - std::exp(-1.f / (static_cast<float>(fo) * std::max(a.release_s, 1e-6f)));
        min_db = std::min(a.min_gain_db, a.max_gain_db);
        max_db = std::max(a.min_gain_db, a.max_gain_db);
        block_size = a.block_samples ? a.block_samples
                   : (cfg.symbol_samples ? cfg.symbol_samples : 256);
        burst_hold_n = static_cast<size_t>(std::llround(std::max(a.burst_hold_s, 0.0) * fo));
        gain_ring.assign(static_cast<size_t>(std::llround(fo)), 0.f);

        narrow_store = f.rx_narrow.taps;
        wide_store = f.rx_wide.taps;
        if (narrow_store.size() != wide_store.size() && !narrow_store.empty())
            throw std::invalid_argument("The narrow and the wide receive filter must have the "
                                        "same length.");
        taps_narrow = narrow_store.data();
        taps_wide = wide_store.data();
        fir.configure(narrow_store.size(), M);
        if (rational && f.rate.exact_ratio_stage) {
            xs = makeExactStage(f.rate, true, f.wide_pass_edge_hz);
        } else if (rational) {
            rs = std::make_unique<RationalResampler>(f.rate.up, f.rate.down,
                                                     rationalConfig(f.rate, f.wide_pass_edge_hz));
        }
        // Nothing below allocates while running a block of up to
        // max_block_samples device samples.
        const size_t filt_max = cfg.max_block_samples / std::max<size_t>(M, 1) + 2;
        filt.reserve(filt_max);
        if (xs) {
            xs->reserveBlock(filt_max);
            rsout.reserve(xs->outputCount(filt_max) + 2);
        } else if (rs) {
            rsout.reserve(rs->outputCount(filt_max) + rs->L() + 16);
        }
        resetState();
    }

    void resetState() {
        center_hz = cfg.center_hz;
        nco.reset();
        nco.setFrequency(center_hz, fd);
        wide = cfg.start_wide && have_range;
        fir.reset();
        if (rs) rs->reset();
        if (xs) xs->reset();
        sq_open = false;
        above = below = 0;
        level_pow = 0.f;
        std::fill(dline.begin(), dline.end(), ComplexSample(0.f, 0.f));
        dpos = 0;
        std::fill(win.begin(), win.end(), 0.f);
        wpos = 0;
        wsum = 0.0;
        gain_db = std::clamp(cfg.agc.initial_gain_db, min_db, max_db);
        gain = std::pow(10.f, gain_db / 20.f);
        est_rms = 0.f;
        block_fill = 0;
        block_acc = 0.0;
        level_primed = gain_primed = false;
        locked = false;
        burst_hold = false;
        hold_left = 0;
        std::fill(gain_ring.begin(), gain_ring.end(), 0.f);
        in_count = out_count = 0;
        filt.clear();
        rsout.clear();
    }

    // ---- AGC (as AGC in iq_converter.hpp, plus seed and hold) ----------
    static float compound(float a, size_t n) {
        if (a >= 1.f) return 1.f;
        return static_cast<float>(1.0 - std::pow(1.0 - static_cast<double>(a),
                                                 static_cast<double>(n)));
    }

    void updateGain(float block_power, size_t n) {
        const bool has_level = block_power > 1e-20f;
        const bool frozen = locked || burst_hold;
        const bool seed_gain = !gain_primed && !frozen && has_level;
        if (!level_primed || seed_gain) {
            if (!has_level) return;
            est_rms = std::sqrt(block_power);
            level_primed = true;
        } else {
            const float al = compound((block_power > est_rms * est_rms) ? alpha_attack
                                                                         : alpha_release, n);
            float ep = est_rms * est_rms;
            ep = (1.f - al) * ep + al * block_power;
            est_rms = std::sqrt(std::max(ep, 1e-20f));
        }
        if (frozen) return;
        if (!gain_primed && !seed_gain) return;
        if (est_rms <= 1e-10f) return;
        const float target_db = 20.f * std::log10(std::max(target, 1e-10f));
        const float level_db = 20.f * std::log10(est_rms);
        const float desired = target_db - level_db;
        const float err = desired - gain_db;
        const float la = compound((err < 0.f) ? alpha_attack : alpha_release, n);
        float step;
        if (seed_gain) {
            step = err;
            gain_primed = true;
        } else {
            const float cap = std::max(cfg.agc.max_step_db, 1e-3f);
            step = std::clamp(la * err, -cap, cap);
        }
        gain_db = std::clamp(gain_db + step, min_db, max_db);
        gain = std::pow(10.f, gain_db / 20.f);
    }

    AgcState agcStateNow() const {
        if (sq_enabled && !sq_open) return AgcState::SquelchHold;
        if (locked) return AgcState::Locked;
        if (burst_hold) return AgcState::BurstHold;
        return AgcState::Tracking;
    }

    // One sample at the OFDM rate: detector, gate, delay, AGC.
    void post(ComplexSample z, ComplexBuf& out) {
        const float pw = std::norm(z);
        const float pin = rawReal ? 0.5f * pw : pw;
        level_pow = (1.f - sq_alpha) * level_pow + sq_alpha * pin;

        ComplexSample d = z;
        bool just_opened = false;
        if (sq_enabled) {
            // The seed window: powers of the last attack_n complex samples.
            wsum += static_cast<double>(pw) - static_cast<double>(win[wpos]);
            win[wpos] = pw;
            if (++wpos == attack_n) wpos = 0;

            const float lvl = 10.f * std::log10(std::max(level_pow, 1e-20f));
            if (sq_open) {
                if (lvl < close_db) {
                    if (++below >= hold_n) {
                        sq_open = false;
                        below = 0;
                        burst_hold = false;
                    }
                } else {
                    below = 0;
                }
            } else {
                if (lvl > open_db) {
                    if (++above >= attack_n) {
                        sq_open = true;
                        just_opened = true;
                        above = 0;
                    }
                } else {
                    above = 0;
                }
            }
            if (delay_n > 0) {
                d = dline[dpos];
                dline[dpos] = z;
                if (++dpos == delay_n) dpos = 0;
            }
        }

        if (sq_enabled && !sq_open) {
            out.emplace_back(0.f, 0.f);
            recordGain();
            return;
        }
        if (just_opened && !locked) seedGain();

        // Level and gain on the delayed sample, one constant gain per block.
        const float dp = std::norm(d);
        block_acc += static_cast<double>(dp);
        const ComplexSample o = d * gain;
        out.push_back(o);
        recordGain();
        if (burst_hold && !locked && burst_hold_n > 0) {
            if (hold_left > 0) --hold_left;
            if (hold_left == 0) burst_hold = false;
        }
        if (++block_fill == block_size) {
            updateGain(static_cast<float>(block_acc / static_cast<double>(block_size)),
                       block_size);
            block_fill = 0;
            block_acc = 0.0;
        }
    }

    void seedGain() {
        double mean = wsum / static_cast<double>(attack_n);
        if (mean < 0.0) mean = 0.0;
        const float mp = static_cast<float>(mean);
        if (mp > 1e-20f) {
            const float target_db = 20.f * std::log10(std::max(target, 1e-10f));
            const float level_db = 10.f * std::log10(mp);
            gain_db = std::clamp(target_db - level_db, min_db, max_db);
            gain = std::pow(10.f, gain_db / 20.f);
            est_rms = std::sqrt(mp);
            level_primed = true;
            gain_primed = true;
        }
        block_fill = 0;
        block_acc = 0.0;
        burst_hold = true;
        hold_left = burst_hold_n;
        if (burst_hold_n == 0) burst_hold = false;
    }

    void recordGain() {
        if (!gain_ring.empty())
            gain_ring[static_cast<size_t>(out_count % gain_ring.size())] = gain_db;
        ++out_count;
    }

    bool rawReal = true;   // the in-band level convention (set by process)

    // Filtered samples at the device rate (or the OFDM rate) -> OFDM rate ->
    // post stage.
    void finishChunk(ComplexBuf& out) {
        const ComplexBuf* src = &filt;
        if (rs) {
            const size_t L = rs->L();
            rsout.assign(rs->outputCount(filt.size()) + L + 16, ComplexSample(0.f, 0.f));
            const size_t n = rs->process(filt.data(), filt.size(), rsout.data());
            rsout.resize(n);
            src = &rsout;
        } else if (xs) {
            rsout.assign(xs->outputCount(filt.size()) + 2, ComplexSample(0.f, 0.f));
            const size_t n = xs->process(filt.data(), filt.size(), rsout.data());
            rsout.resize(n);
            src = &rsout;
        }
        for (const ComplexSample& z : *src) post(z, out);
    }

    const float* currentTaps() const { return wide ? taps_wide : taps_narrow; }
};

RxChannelizer::RxChannelizer(const RxChannelizerConfig& cfg) : impl_(new Impl(cfg)) {}
RxChannelizer::~RxChannelizer() = default;
RxChannelizer::RxChannelizer(RxChannelizer&&) noexcept = default;
RxChannelizer& RxChannelizer::operator=(RxChannelizer&&) noexcept = default;

size_t RxChannelizer::process(const float* in, size_t n, ComplexBuf& out) {
    Impl& s = *impl_;
    if (s.cfg.complex_input)
        throw std::logic_error("This receive channelizer was built for complex input; pass "
                               "complex samples.");
    out.clear();
    s.rawReal = true;
    s.filt.clear();
    const float* taps = s.currentTaps();
    for (size_t i = 0; i < n; ++i) {
        float c, sn;
        s.nco.stepRealImag(c, sn);
        const float x = 2.f * in[i];
        ComplexSample o;
        if (s.fir.push(x * c, -x * sn, taps, o)) s.filt.push_back(o);
    }
    s.in_count += n;
    s.finishChunk(out);
    return out.size();
}

size_t RxChannelizer::process(const ComplexSample* in, size_t n, ComplexBuf& out) {
    Impl& s = *impl_;
    if (!s.cfg.complex_input)
        throw std::logic_error("This receive channelizer was built for real input; pass real "
                               "samples.");
    out.clear();
    s.rawReal = false;
    s.filt.clear();
    const float* taps = s.currentTaps();
    for (size_t i = 0; i < n; ++i) {
        float c, sn;
        s.nco.stepRealImag(c, sn);
        const float xr = in[i].real(), xi = in[i].imag();
        // x * (c - j sn)
        ComplexSample o;
        if (s.fir.push(xr * c + xi * sn, xi * c - xr * sn, taps, o)) s.filt.push_back(o);
    }
    s.in_count += n;
    s.finishChunk(out);
    return out.size();
}

uint64_t RxChannelizer::retune(double center_hz) {
    Impl& s = *impl_;
    s.center_hz = center_hz;
    s.nco.setFrequency(center_hz, s.fd);
    // First filter output whose whole window lies after the retune.
    const ChannelFilterPlan& f = s.cfg.filters;
    const uint64_t n_taps = std::max<size_t>(s.fir.length(), 1);
    const uint64_t i0 = s.in_count;
    uint64_t k_f = (i0 + n_taps - 1 + s.M - 1) / s.M;   // filter-rate index
    uint64_t k = k_f;
    if (s.xs) {
        // The stage's output k reads device-rate samples up to floor(k down / up)
        // and back 2H - 1 of them: the first output whose whole window is new.
        const uint64_t w = k_f + 2 * s.xs->halfSpan() - 1;
        k = (w * s.xs->up() + s.xs->down() - 1) / s.xs->down();
    } else if (s.rational) {
        const uint64_t len = static_cast<uint64_t>(std::llround(2.0 * s.rs->groupDelayHighRate())) + 1;
        const uint64_t L = f.rate.up, Mr = f.rate.down;
        k = (k_f * L + len - L + Mr - 1) / Mr;
    }
    return k + s.delay_n;
}

double RxChannelizer::centerHz() const { return impl_->center_hz; }

void RxChannelizer::setWide(bool wide) {
    impl_->wide = wide && impl_->have_range;
}
bool RxChannelizer::setFilters(const ChannelFilterPlan& f) {
    Impl& s = *impl_;
    if (!canExchange(f, s.cfg.filters) || f.rx_narrow.taps.size() != s.narrow_store.size() ||
        f.rx_wide.taps.size() != s.wide_store.size())
        return false;
    s.narrow_store = f.rx_narrow.taps;
    s.wide_store = f.rx_wide.taps;
    s.taps_narrow = s.narrow_store.data();
    s.taps_wide = s.wide_store.data();
    s.cfg.filters = f;
    return true;
}
bool RxChannelizer::isWide() const { return impl_->wide; }

void RxChannelizer::lockAgc(bool on) {
    Impl& s = *impl_;
    s.locked = on;
    if (!on) s.burst_hold = false;
}
AgcState RxChannelizer::agcState() const { return impl_->agcStateNow(); }
float RxChannelizer::agcGainDb() const { return impl_->gain_db; }
float RxChannelizer::agcGainDbAt(uint64_t k) const {
    const Impl& s = *impl_;
    if (s.gain_ring.empty() || k >= s.out_count ||
        s.out_count - k > static_cast<uint64_t>(s.gain_ring.size()))
        return std::numeric_limits<float>::quiet_NaN();
    return s.gain_ring[static_cast<size_t>(k % s.gain_ring.size())];
}

bool RxChannelizer::squelchOpen() const {
    return impl_->sq_enabled ? impl_->sq_open : true;
}
float RxChannelizer::inBandLevelDbfs() const {
    return 10.f * std::log10(std::max(impl_->level_pow, 1e-20f));
}
size_t RxChannelizer::squelchDelaySamples() const { return impl_->delay_n; }
double RxChannelizer::totalDelaySamples() const {
    return impl_->cfg.filters.rx_group_delay + static_cast<double>(impl_->delay_n);
}
uint64_t RxChannelizer::inputSamples() const { return impl_->in_count; }
uint64_t RxChannelizer::outputSamples() const { return impl_->out_count; }
const RxChannelizerConfig& RxChannelizer::config() const { return impl_->cfg; }
void RxChannelizer::reset() { impl_->resetState(); }

// =========================================================================
// TxChannelizer
// =========================================================================

struct TxChannelizer::Impl {
    TxChannelizerConfig cfg;
    double fd = 0.0, fo = 0.0;
    size_t Lint = 1;                 // interpolation factor of the filter stage
    bool rational = false;
    InterpFir ifir;
    std::unique_ptr<RationalResampler> rs;
    std::unique_ptr<ExactRatioResampler> xs;
    TableNCO nco;
    double center_hz = 0.0;
    float gain = 1.f;
    float level_db = 0.f;

    size_t lead_in = 0, lead_out = 0, collect = 0;
    bool key_pending = false;     // keyUp() called, burst not started
    bool in_burst = false;
    bool collecting = false;
    ComplexBuf pend;
    std::vector<ComplexSample> body;   // ring of the last fft_size samples
    size_t bpos = 0;
    uint64_t mismatches = 0;

    ComplexBuf dev;                // device-rate complex samples awaiting the mixer
    ComplexBuf scratch, scratch2;

    explicit Impl(const TxChannelizerConfig& c) : cfg(c) {
        if (!cfg.filters.ok)
            throw std::invalid_argument(cfg.filters.refusal.empty()
                ? std::string("The channel filter plan is not usable.") : cfg.filters.refusal);
        if (cfg.ramp_s > 0.0 && (cfg.short_period_samples == 0 || cfg.fft_size == 0))
            throw std::invalid_argument("The transmit channelizer needs the short training "
                                        "period and the FFT size when a ramp is set.");
        const ChannelFilterPlan& f = cfg.filters;
        fd = static_cast<double>(f.rate.device_rate_hz);
        fo = static_cast<double>(f.rate.ofdm_rate_hz);
        rational = f.rate.decimation == 0;
        Lint = rational ? 1 : f.rate.decimation;
        ifir.configure(f.tx.taps, Lint);
        if (rational && f.rate.exact_ratio_stage) {
            xs = makeExactStage(f.rate, false, f.wide_pass_edge_hz);
            scratch2.assign(xs->outputCount(1) + 66, ComplexSample(0.f, 0.f));
        } else if (rational) {
            rs = std::make_unique<RationalResampler>(f.rate.down, f.rate.up,
                                                     rationalConfig(f.rate, f.wide_pass_edge_hz));
            scratch2.assign(rs->outputCount(1) + rs->L() + 16, ComplexSample(0.f, 0.f));
        }
        if (cfg.ramp_s > 0.0) {
            const double per = static_cast<double>(cfg.short_period_samples);
            lead_in = static_cast<size_t>(std::max(1.0, std::ceil(cfg.ramp_s * fo / per))) *
                      cfg.short_period_samples;
            lead_out = std::max<size_t>(1, static_cast<size_t>(std::llround(cfg.ramp_s * fo)));
            collect = std::max(lead_in, 2 * cfg.short_period_samples);
            body.assign(cfg.fft_size, ComplexSample(0.f, 0.f));
        }
        resetState();
    }

    void resetState() {
        center_hz = cfg.center_hz;
        nco.reset();
        nco.setFrequency(center_hz, fd);
        level_db = cfg.level_db;
        gain = std::pow(10.f, level_db / 20.f);
        ifir.reset();
        if (rs) rs->reset();
        if (xs) xs->reset();
        key_pending = in_burst = collecting = false;
        pend.clear();
        std::fill(body.begin(), body.end(), ComplexSample(0.f, 0.f));
        bpos = 0;
        mismatches = 0;
        dev.clear();
    }

    // One baseband sample through the interpolation into `dev`.
    void feedChain(ComplexSample v) {
        if (!rational) {
            ifir.push(v, dev);
        } else {
            const size_t n = xs ? xs->process(&v, 1, scratch2.data())
                                : rs->process(&v, 1, scratch2.data());
            for (size_t i = 0; i < n; ++i) ifir.push(scratch2[i], dev);
        }
    }

    void feedBody(ComplexSample v) {
        if (!body.empty()) {
            body[bpos] = v;
            if (++bpos == body.size()) bpos = 0;
        }
    }

    void startBurstFromPending() {
        // pend holds the first samples of the burst, level applied.
        if (pend.size() >= lead_in && lead_in > 0 && pend.size() >= 2 * cfg.short_period_samples) {
            const size_t per = cfg.short_period_samples;
            double num = 0.0, den = 0.0;
            for (size_t i = 0; i < per; ++i) {
                num += std::norm(pend[i + per] - pend[i]);
                den += std::norm(pend[i]);
            }
            if (!(den > 0.0) || std::sqrt(num / den) > 1e-3) ++mismatches;
            for (size_t i = 0; i < lead_in; ++i) {
                const float g = std::sin(0.5f * static_cast<float>(kPi) *
                                         static_cast<float>(i + 1) / static_cast<float>(lead_in));
                feedChain(pend[i] * g);
            }
        }
        for (const ComplexSample& v : pend) {
            feedChain(v);
            feedBody(v);
        }
        pend.clear();
        collecting = false;
    }

    void ingest(const ComplexSample* in, size_t n) {
        for (size_t i = 0; i < n; ++i) {
            const ComplexSample v = in[i] * gain;
            if (collecting) {
                pend.push_back(v);
                if (pend.size() >= collect) startBurstFromPending();
                continue;
            }
            feedChain(v);
            feedBody(v);
        }
    }

    void mixReal(std::vector<float>& out) {
        for (const ComplexSample& v : dev) {
            float c, s;
            nco.stepRealImag(c, s);
            out.push_back(c * v.real() - s * v.imag());
        }
        dev.clear();
    }
    void mixComplex(ComplexBuf& out) {
        for (const ComplexSample& v : dev) {
            float c, s;
            nco.stepRealImag(c, s);
            out.emplace_back(v.real() * c - v.imag() * s, v.real() * s + v.imag() * c);
        }
        dev.clear();
    }

    // End of burst: remaining pending samples, lead-out, flush.
    void endBurst() {
        if (collecting) startBurstFromPending();
        if (lead_out > 0) {
            const size_t F = body.size();
            for (size_t k = 0; k < lead_out; ++k) {
                const ComplexSample base = body[(bpos + (k % F)) % F];
                const float g = std::sin(0.5f * static_cast<float>(kPi) *
                                         static_cast<float>(lead_out - 1 - k) /
                                         static_cast<float>(lead_out));
                feedChain(base * g);
            }
        }
        const size_t zeros = static_cast<size_t>(std::ceil(cfg.filters.tx_span)) + 2;
        for (size_t k = 0; k < zeros; ++k) feedChain(ComplexSample(0.f, 0.f));
        in_burst = false;
        key_pending = false;
    }
};

TxChannelizer::TxChannelizer(const TxChannelizerConfig& cfg) : impl_(new Impl(cfg)) {}
TxChannelizer::~TxChannelizer() = default;
TxChannelizer::TxChannelizer(TxChannelizer&&) noexcept = default;
TxChannelizer& TxChannelizer::operator=(TxChannelizer&&) noexcept = default;

void TxChannelizer::keyUp() {
    Impl& s = *impl_;
    s.key_pending = true;
    s.in_burst = true;
    s.collecting = s.lead_in > 0;
    s.pend.clear();
}

size_t TxChannelizer::process(const ComplexSample* in, size_t n, std::vector<float>& out) {
    Impl& s = *impl_;
    if (s.cfg.complex_output)
        throw std::logic_error("This transmit channelizer was built for complex output; pass a "
                               "complex buffer.");
    const size_t before = out.size();
    s.ingest(in, n);
    s.mixReal(out);
    return out.size() - before;
}

size_t TxChannelizer::process(const ComplexSample* in, size_t n, ComplexBuf& out) {
    Impl& s = *impl_;
    if (!s.cfg.complex_output)
        throw std::logic_error("This transmit channelizer was built for real output; pass a "
                               "float buffer.");
    const size_t before = out.size();
    s.ingest(in, n);
    s.mixComplex(out);
    return out.size() - before;
}

size_t TxChannelizer::keyDown(std::vector<float>& out) {
    Impl& s = *impl_;
    if (s.cfg.complex_output)
        throw std::logic_error("This transmit channelizer was built for complex output; pass a "
                               "complex buffer.");
    if (!s.in_burst) return 0;
    const size_t before = out.size();
    s.endBurst();
    s.mixReal(out);
    return out.size() - before;
}

size_t TxChannelizer::keyDown(ComplexBuf& out) {
    Impl& s = *impl_;
    if (!s.cfg.complex_output)
        throw std::logic_error("This transmit channelizer was built for real output; pass a "
                               "float buffer.");
    if (!s.in_burst) return 0;
    const size_t before = out.size();
    s.endBurst();
    s.mixComplex(out);
    return out.size() - before;
}

bool TxChannelizer::inBurst() const { return impl_->in_burst; }

void TxChannelizer::setCenterHz(double center_hz) {
    impl_->center_hz = center_hz;
    impl_->nco.setFrequency(center_hz, impl_->fd);
}
double TxChannelizer::centerHz() const { return impl_->center_hz; }

bool TxChannelizer::setFilters(const ChannelFilterPlan& f) {
    Impl& s = *impl_;
    if (!canExchange(f, s.cfg.filters) || f.tx.taps.size() != s.cfg.filters.tx.taps.size()) return false;
    if (!f.tx.taps.empty()) s.ifir.exchange(f.tx.taps);
    s.cfg.filters = f;
    return true;
}

void TxChannelizer::setLevelDb(float db) {
    impl_->level_db = db;
    impl_->gain = std::pow(10.f, db / 20.f);
}
float TxChannelizer::levelDb() const { return impl_->level_db; }

size_t TxChannelizer::leadInSamples() const { return impl_->lead_in; }
size_t TxChannelizer::leadOutSamples() const { return impl_->lead_out; }
double TxChannelizer::groupDelaySamples() const { return impl_->cfg.filters.tx_group_delay; }
uint64_t TxChannelizer::leadInMismatches() const { return impl_->mismatches; }
const TxChannelizerConfig& TxChannelizer::config() const { return impl_->cfg; }
void TxChannelizer::reset() { impl_->resetState(); }

} // namespace gw
