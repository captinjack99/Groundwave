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

// The neighbor's own transmitted spectrum inside this carrier's occupied band, as a
// power ratio to this carrier's signal (linear; both carriers at the same level per
// subcarrier). The neighbor is taken to have this carrier's numerology: an OFDM
// symbol of (N + CP) samples sent unwindowed, so each of its subcarriers has the power
// density (N + CP) / fo * sinc^2((f - f_k) (N + CP) / fo); its transmit filter then
// multiplies the sum (nb_tx, at the device rate, centered on `nb_center_hz` relative to
// this carrier's center). The receive filter is flat across the occupied band and is not
// in the figure. The near edge of the neighbor's band is `edge_hz` from this carrier's
// center. 0 when the numerology is not usable.
double neighborSkirtRatio(const ChannelFilterRequest& req, double spacing_hz, double edge_hz,
                          const std::vector<float>& nb_tx, double nb_center_hz) {
    const double sp = spacing_hz;
    const double fo = static_cast<double>(req.ofdm_rate_hz);
    const double fd = static_cast<double>(req.device_rate_hz);
    if (!(sp > 0.0) || !(fo > 0.0) || !(req.pass_edge_hz > sp)) return 0.0;
    const double n_fft = fo / sp;
    const double ts = (n_fft + static_cast<double>(req.cp_samples)) / fo;   // symbol length, s
    const double c = ts * sp;                                               // (N + CP) / N
    const long kmax = std::lround(req.pass_edge_hz / sp) - 1;
    if (kmax < 1) return 0.0;
    const long nb = 2 * kmax + 1;                    // the neighbor's subcarriers
    const long k_exact = std::min<long>(nb, 96);
    // Victim bins, nearest the neighbor first: the nearest 24 exactly, the rest in strides.
    double sum = 0.0, wsum = 0.0;
    const long total = 2 * kmax + 1;
    const long stride = std::max<long>(1, total / 64);
    for (long i = 0; i < total; ++i) {
        const long j = kmax - i;                      // bin index, from the near edge
        if (i >= 24 && ((i - 24) % stride) != 0) continue;
        const double w = (i < 24) ? 1.0 : static_cast<double>(stride);
        const double fj = static_cast<double>(j) * sp;
        // Past half the OFDM rate from the neighbor's center is where its spectrum repeats:
        // those are the interpolation images, counted by the transmit image figure.
        if (std::fabs(fj - nb_center_hz) >= 0.5 * fo) { wsum += w; continue; }
        double s = 0.0;
        for (long k = 0; k < k_exact; ++k) {
            const double x = (edge_hz + (static_cast<double>(k) + 0.5) * sp - fj) * ts;
            const double sn = std::fabs(x) < 1e-12 ? 1.0 : std::sin(kPi * x) / (kPi * x);
            s += sn * sn;
        }
        s *= c;
        if (k_exact < nb) {
            const double f_k = edge_hz + (static_cast<double>(k_exact) + 0.5) * sp - fj;
            const double f_end = edge_hz + (static_cast<double>(nb) + 0.5) * sp - fj;
            s += c / (2.0 * kPi * kPi * ts * ts * sp) * (1.0 / f_k - 1.0 / f_end);
        }
        sum += w * s * firPowerGain(nb_tx, fd, fj - nb_center_hz);
        wsum += w;
    }
    return wsum > 0.0 ? sum / wsum : 0.0;
}

// The skirt of the neighbor beside `req`, linear: the neighbor's transmit filter is
// planned the way this carrier's would be at the neighbor's center (a real IF has a
// mixing image whose distance depends on the center), on whichever side could hold it.
double neighborSkirtOf(const ChannelFilterRequest& req, double spacing_hz) {
    const double hb = (std::lround(req.pass_edge_hz / spacing_hz) - 1 + 0.5) * spacing_hz;
    const double e = req.foreign_edge_hz;
    const double fd = static_cast<double>(req.device_rate_hz);
    double worst = 0.0;
    bool any = false;
    for (int side = 0; side < 2; ++side) {
        const double off = e + hb;                       // neighbor center from this one
        ChannelFilterRequest nb = req;
        nb.center_hz = req.center_hz + (side == 0 ? off : -off);
        if (!req.complex_input && !(nb.center_hz > 0.0 && nb.center_hz < 0.5 * fd)) continue;
        nb.foreign_edge_hz = 0.0;
        nb.foreign_source = StopEdgeSource::None;
        nb.required_rejection_db = nb.wide_required_rejection_db = nb.image_required_rejection_db = 0.0;
        const ChannelFilterPlan np = planChannelFilters(nb);
        if (!np.ok) continue;
        any = true;
        worst = std::max(worst, neighborSkirtRatio(req, spacing_hz, e, np.tx.taps, off));
        if (req.complex_input) break;
    }
    if (!any) return neighborSkirtRatio(req, spacing_hz, e, std::vector<float>(), 0.0);
    return worst;
}

} // anonymous

double neighborSkirtDb(const ChannelFilterRequest& req, double spacing_hz) {
    const double sk = neighborSkirtOf(req, spacing_hz);
    return sk > 0.0 ? 10.0 * std::log10(sk) + channelizer::kSkirtModelMarginDb : -200.0;
}

NeighborGapCheck checkNeighborGap(const ChannelFilterRequest& req, double spacing_hz) {
    NeighborGapCheck r;
    ChannelFilterRequest nearer = req;
    nearer.foreign_edge_hz = std::max(req.foreign_edge_hz - spacing_hz, 0.0);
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
    // filter's leftover of the neighbor, the neighbor's transmit interpolation image
    // (when the OFDM rate is below the device rate; 0 means the plan did not measure
    // one), and the neighbor's own transmitted spectrum inside the occupied band.
    const bool image = req.ofdm_rate_hz < req.device_rate_hz && p.tx_image_rejection_db < 0.0;
    const double rx = std::pow(10.0, p.rx_foreign_rejection_db / 10.0);
    const double tx = image ? std::pow(10.0, p.tx_image_rejection_db / 10.0) : 0.0;
    // The skirt without the neighbor's transmit filter is an upper bound and costs no
    // planning; the filtered figure is worked out only when the bound would decide.
    const double margin = std::pow(10.0, static_cast<double>(channelizer::kSkirtModelMarginDb) / 10.0);
    double sk = neighborSkirtRatio(req, spacing_hz, req.foreign_edge_hz, std::vector<float>(), 0.0) * margin;
    if (sk > 0.0 && 10.0 * std::log10(rx + tx + sk) > -limit_db) sk = std::pow(10.0, neighborSkirtDb(req, spacing_hz) / 10.0);
    r.skirt_db = sk > 0.0 ? 10.0 * std::log10(sk) : -200.0;
    // Without a stated figure the planner's own floor (30 dB) already stood for the
    // receive filter's share, and the image was the only extra.
    const bool counted_rx = req.required_rejection_db > 0.0;
    r.combined_db = 10.0 * std::log10(rx + tx + sk);
    if (r.combined_db > -limit_db && (counted_rx || image || sk > 0.0)) {
        const bool rx_alone_ok = !counted_rx || p.rx_foreign_rejection_db <= -limit_db;
        if (!rx_alone_ok) {
            r.ok = false;
            r.refusal = fmtStr("The receive filter removes %.1f dB of the neighbor carrier, and "
                               "at least %.1f dB is needed.", -p.rx_foreign_rejection_db, limit_db);
        } else if (image && 10.0 * std::log10(rx + sk) <= -limit_db) {
            r.ok = false;
            r.image_limited = true;
            r.refusal = fmtStr("The receive filter leaves %.1f dB of the neighbor carrier and the "
                               "neighbor's own transmit filter leaves its interpolation image %.1f dB "
                               "down in this carrier's band; together %.1f dB, and at least %.1f dB is "
                               "needed.", -p.rx_foreign_rejection_db, -p.tx_image_rejection_db,
                               -r.combined_db, limit_db);
        } else {
            r.ok = false;
            r.skirt_limited = true;
            r.refusal = fmtStr("The neighbor carrier's own transmitted spectrum puts %.1f dB of it in "
                               "this carrier's band (the receive filter leaves %.1f dB); together "
                               "%.1f dB, and at least %.1f dB is needed. Move the carriers farther "
                               "apart.", -r.skirt_db, -p.rx_foreign_rejection_db, -r.combined_db, limit_db);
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

using PlanKey = std::array<uint64_t, 14>;

uint64_t bitsOf(double v) {
    uint64_t b;
    std::memcpy(&b, &v, sizeof b);
    return b;
}

PlanKey planKeyOf(const ChannelFilterRequest& q) {
    return {q.device_rate_hz, q.ofdm_rate_hz, bitsOf(q.center_hz), q.complex_input ? 1u : 0u,
            bitsOf(q.pass_edge_hz), bitsOf(q.acquisition_range_hz), bitsOf(q.foreign_edge_hz),
            static_cast<uint64_t>(q.foreign_source), q.cp_samples, q.forced_rx_taps, q.forced_tx_taps,
            bitsOf(q.required_rejection_db), bitsOf(q.wide_required_rejection_db),
            bitsOf(q.image_required_rejection_db)};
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
    const double req_fg = q.required_rejection_db > 0.0 ? q.required_rejection_db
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
    auto design = [&](double pass, double stop, size_t n) {
        IQFilterDesign d;
        for (int step = 0; step <= 30; ++step) {
            d = designIQLowpass(fd, static_cast<float>(pass), static_cast<float>(stop),
                                static_cast<float>(atten0) + static_cast<float>(step), 0, n);
            if (d.taps.empty() || d.passband_dev_db <= 0.028f) break;
        }
        return d;
    };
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
    const size_t rx_half_n = rx_n;
    const bool rx_image_stop = rx_edge.src == StopEdgeSource::Image ||
                               rx_edge.src == StopEdgeSource::Alias;
    const double rx_image_floor = rx_edge.src == StopEdgeSource::Image
                                      ? req_img : static_cast<double>(kMinImageRejectionDb);
    if (!forced_rx && rx_image_stop && rx_edge.hz > P) {
        IQFilterDesign d = design(P, rx_edge.hz, rx_n);
        if (meanDb(d, rx_edge.hz) > -rx_image_floor && rx_n < kMaxTaps) {
            rx_n = smallestMeeting(rx_n, cappedNeed(rx_edge.hz, rx_n), rx_edge.hz,
                                   rx_image_floor, P);
            if ((static_cast<double>(rx_n - 1) / r + rx_rat_span) > half + 1e-9) over_for_image = true;
        }
    } else if (!forced_rx && rx_image_stop && rx_edge.hz <= P) {
        notes.push_back(std::string("The ") + (rx_edge.src == StopEdgeSource::Image
                           ? "mixing image" : "alias of the OFDM rate") +
                       fmtStr(" starts at %.6g Hz, inside the occupied band (%.6g Hz); the "
                              "receive filter cannot remove it.", rx_edge.hz, P));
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
            const double tx_image_floor = tx_edge.src == StopEdgeSource::Image
                                              ? req_img : static_cast<double>(kMinImageRejectionDb);
            if (meanDb(d, tx_edge.hz) > -tx_image_floor && tx_n < kMaxTaps) {
                tx_n = smallestMeeting(tx_n, cappedNeed(tx_edge.hz, tx_n), tx_edge.hz,
                                       tx_image_floor, P);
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
        n = std::max(n, rx_half_n);
        n |= 1u;
        rx_n = n;
        const IQFilterDesign d = design(P, S, rx_n);
        const double rej = meanDb(d, S);
        if (rej > -req_fg) {
            const size_t n30 = smallestMeeting(rx_n, cappedNeed(S, rx_n), S, req_fg, P);
            const double need_span = static_cast<double>(n30 - 1) / r + rx_rat_span;
            p.refusal = std::string("The receive filter that keeps ") + edgeName(rx_edge.src) +
                fmtStr(" %.6g Hz from the carrier center out of the band needs %.3g OFDM "
                       "samples, more than the %.3g the cyclic prefix of %.3g samples allows "
                       "(it would remove %.1f dB, at least ",
                       S, need_span, allowed, p.cp_samples, -rej) +
                fmtStr("%.3g dB is needed); lengthen the cyclic prefix, or move the band "
                       "away from it.", req_fg);
            return p;
        }
        // The wide filter (passband to P + R, same length) removes less of the
        // same band: its transition is R narrower. It must still remove
        // kMinWideForeignRejectionDb; a longer filter within the same budget is
        // tried before the plan is refused.
        if (R > 0.0 && rx_n >= 3) {
            const double wide_floor = req_wide;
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
    p.tx = design(P, tx_S_design, tx_n);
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
    if (rx_foreign_stop && !forced_rx) {
        if (-p.rx_foreign_rejection_db < req_fg - 1e-6 ||
            (R > 0.0 && -p.rx_wide_foreign_rejection_db < req_wide - 1e-6))
            p.floor_met = false;
    } else if (rx_edge.src == StopEdgeSource::Image && !forced_rx && rx_edge.hz > P &&
               -p.rx_image_rejection_db < req_img - 1e-6) {
        p.floor_met = false;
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
                        locked = false;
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
        if (just_opened) seedGain();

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
        locked = false;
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
