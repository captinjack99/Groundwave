#include "band_plan.hpp"

#include "ofdm.hpp"
#include "channelizer.hpp"
#include "routing.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <string>

namespace gw {

namespace {

// Where a carrier's receive filter is centered and how far its passband reaches
// from there: the geometry the engine builds (receiveGeometry()).
void filterGeometry(const CarrierPlan& p, double* at, double* pass_edge) {
    const ChannelGeometry g = receiveGeometry(p.ofdm, p.center_hz,
                                              p.route == CarrierRoute::IQPair);
    *at = g.center_hz;
    *pass_edge = g.pass_edge_hz;
}

} // anonymous


namespace {

constexpr double kEdgeFraction   = 0.4;   // outer carrier edge vs OFDM rate
constexpr int    kMaxDecimation  = 64;
constexpr size_t kMinFft         = 64;
constexpr size_t kMaxFft         = 16384;
constexpr uint32_t kMinCpSamples = 4;
constexpr size_t kMinRunCarriers = 3;
constexpr size_t kMinDataCarriers = 24;
constexpr size_t kMinCombTones   = 16;
constexpr double kHzEps          = 1e-6;  // tolerance for edge comparisons
constexpr double kMaxPilotBoostDb = 12.0;
constexpr int    kMaxPilotSpacing = 32;
// Real IF: space between a band edge and the mirror image of the edge (twice
// the distance to 0 Hz or to half the device rate). Below the refusal limit
// the image falls inside the neighboring carrier's cell; the note limit is a
// heuristic (the decimation filter that clears the image needs a transition
// band of about this many subcarriers), not a measured value.
constexpr double kImageGapRefuse = 2.0;
constexpr double kImageGapNote   = 16.0;
// A realized spacing further than this factor from the request is refused.
constexpr double kMaxSpacingFactor = 2.0;
// Window-search jitter at 10 dB pilot SNR, samples rms (windowSearchJitterSamples).
// Measured, flat channel: ten runs of 6 carriers every 24 bins at FFT 512:
// 1.58 rms (predicted 1.63), half the windows off by more than a sample.
// Runs of 6 + 61 + 6: 0.207 measured (0.31 predicted). The default 256-point
// plan: 0.017 measured. Refuse where the expected error exceeds one sample
// (the preamble timing is then no better than a coin flip); note above a
// quarter sample.
constexpr double kJitterRefuse   = 1.0;
constexpr double kJitterNote     = 0.25;
constexpr double kJitterSnrDb    = 10.0;

std::string fmt(const char* f, double a = 0.0, double b = 0.0, double c = 0.0) {
    char buf[320];
    std::snprintf(buf, sizeof(buf), f, a, b, c);
    return std::string(buf);
}

bool validInterval(const BandSegment& s) {
    return std::isfinite(s.f_low_hz) && std::isfinite(s.f_high_hz) &&
           s.f_low_hz < s.f_high_hz;
}

bool overlaps(const BandSegment& a, const BandSegment& b) {
    return a.f_low_hz < b.f_high_hz && b.f_low_hz < a.f_high_hz;
}

CarrierPlan refused(CarrierPlan p, const std::string& why) {
    p.ok = false;
    p.refusal = why;
    return p;
}

} // namespace

CarrierPlan derivePlan(uint32_t device_rate_hz, const CarrierSpec& spec) {
    CarrierPlan plan;
    plan.route = spec.route;
    plan.device_rate = device_rate_hz;
    plan.requested_spacing_hz = spec.subcarrier_spacing_hz;
    const bool iq = (spec.route == CarrierRoute::IQPair);

    if (device_rate_hz == 0)
        return refused(plan, "The device sample rate is 0 Hz; open the audio device first.");
    const double dev = static_cast<double>(device_rate_hz);

    if (spec.segments.empty())
        return refused(plan, "The carrier has no frequency segment; give at least one.");
    if (!(spec.subcarrier_spacing_hz > 0.0) || !std::isfinite(spec.subcarrier_spacing_hz))
        return refused(plan, "The subcarrier spacing must be a positive number of Hz.");
    if (!(spec.cp_duration_s > 0.0) || !std::isfinite(spec.cp_duration_s))
        return refused(plan, "The cyclic prefix duration must be a positive number of seconds.");
    if (!(spec.cfo_acquisition_range_hz >= 0.0) ||
        !std::isfinite(spec.cfo_acquisition_range_hz))
        return refused(plan, "The carrier-offset acquisition range must be 0 Hz or more.");
    plan.cfo_acquisition_range_hz = spec.cfo_acquisition_range_hz;
    if (!std::isfinite(static_cast<double>(spec.pilot_boost_db)) ||
        spec.pilot_boost_db < 0.f || spec.pilot_boost_db > static_cast<float>(kMaxPilotBoostDb))
        return refused(plan, fmt("The pilot boost must be a finite number between 0 and "
                                 "%.6g dB.", kMaxPilotBoostDb));
    if (spec.pilot_spacing > kMaxPilotSpacing)
        return refused(plan, fmt("The pilot spacing must be at most %.6g carriers.",
                                 static_cast<double>(kMaxPilotSpacing)));

    std::vector<BandSegment> segs = spec.segments;
    for (const BandSegment& s : segs) {
        if (!validInterval(s))
            return refused(plan, fmt("Segment %.6g to %.6g Hz is empty or inverted; "
                                     "the high edge must be above the low edge.",
                                     s.f_low_hz, s.f_high_hz));
    }
    std::sort(segs.begin(), segs.end(),
              [](const BandSegment& a, const BandSegment& b) {
                  return a.f_low_hz < b.f_low_hz;
              });
    for (size_t i = 1; i < segs.size(); ++i) {
        if (segs[i].f_low_hz < segs[i - 1].f_high_hz)
            return refused(plan, fmt("Segments %.6g to %.6g Hz and %.6g Hz upward overlap; "
                                     "separate or merge them.",
                                     segs[i - 1].f_low_hz, segs[i - 1].f_high_hz,
                                     segs[i].f_low_hz));
    }
    for (const BandSegment& k : spec.keep_out) {
        if (!validInterval(k))
            return refused(plan, fmt("Keep-out %.6g to %.6g Hz is empty or inverted.",
                                     k.f_low_hz, k.f_high_hz));
        for (const BandSegment& s : segs) {
            if (overlaps(s, k))
                return refused(plan, fmt("Segment %.6g to %.6g Hz overlaps the keep-out "
                                         "%.6g Hz upward; move the segment clear of it.",
                                         s.f_low_hz, s.f_high_hz, k.f_low_hz) +
                                     fmt(" (keep-out high edge %.6g Hz)", k.f_high_hz));
        }
    }

    const double seg_lo = segs.front().f_low_hz;
    const double seg_hi = segs.back().f_high_hz;
    if (!iq) {
        if (seg_lo < 0.0)
            return refused(plan, fmt("A segment starts at %.6g Hz, below 0; "
                                     "real-IF segments are frequencies at the device.",
                                     seg_lo));
        if (seg_hi > 0.5 * dev)
            return refused(plan, fmt("A segment reaches %.6g Hz, above half the device rate "
                                     "(%.6g Hz); lower the segment or raise the device rate.",
                                     seg_hi, 0.5 * dev));
        // A received carrier offset moves the whole band; a real signal folds
        // at 0 Hz and at half the device rate, and no search undoes a fold.
        const double range = spec.cfo_acquisition_range_hz;
        if (seg_lo - range < 0.0)
            return refused(plan, fmt("A segment starts at %.6g Hz; with the +/-%.6g Hz "
                                     "acquisition range an offset would fold it below 0 Hz. "
                                     "Raise the segment or reduce the range.", seg_lo, range));
        if (seg_hi + range > 0.5 * dev)
            return refused(plan, fmt("A segment reaches %.6g Hz; with the +/-%.6g Hz "
                                     "acquisition range an offset would fold it above half "
                                     "the device rate (%.6g Hz). Lower the segment or reduce "
                                     "the range.", seg_hi, range, 0.5 * dev));
    } else if (seg_lo < -0.5 * dev || seg_hi > 0.5 * dev) {
        return refused(plan, fmt("The segments reach %.6g to %.6g Hz, outside +/- half the "
                                 "device rate (%.6g Hz).", seg_lo, seg_hi, 0.5 * dev));
    }

    // Center.
    if (iq) {
        plan.center_hz = 0.0;
        if (spec.center_hz && *spec.center_hz != 0.0)
            plan.notes.push_back("center_hz ignored: an I/Q carrier is centered on the tuned frequency.");
    } else if (spec.center_hz) {
        if (!std::isfinite(*spec.center_hz))
            return refused(plan, "The center frequency is not a finite number.");
        plan.center_hz = *spec.center_hz;
    } else {
        plan.center_hz = 0.5 * (seg_lo + seg_hi);
    }
    const double center = plan.center_hz;

    // OFDM rate: M in 1..64 dividing the device rate, outer edge within 0.4 of
    // the rate. Among those, take the largest M whose FFT size lands within 1 %
    // of the requested spacing; if none does, the M with the smallest spacing
    // error (largest M on a tie).
    const double edge = std::max(std::fabs(seg_lo - center), std::fabs(seg_hi - center)) +
                        spec.cfo_acquisition_range_hz;
    auto fftFor = [&](double rate) {
        const double x = rate / spec.subcarrier_spacing_hz;
        double e = std::round(std::log2(x > 1.0 ? x : 1.0));
        double n = std::pow(2.0, e);
        n = std::max(static_cast<double>(kMinFft), std::min(static_cast<double>(kMaxFft), n));
        return static_cast<size_t>(n);
    };
    int bestM = 0;
    double bestErr = 0.0;
    int maxM = iq ? 1 : kMaxDecimation;
    for (int M = 1; M <= maxM; ++M) {
        if (device_rate_hz % static_cast<uint32_t>(M) != 0) continue;
        const double rate = dev / M;
        if (edge > kEdgeFraction * rate + kHzEps) continue;
        const double sp = rate / static_cast<double>(fftFor(rate));
        const double err = std::fabs(sp - spec.subcarrier_spacing_hz) / spec.subcarrier_spacing_hz;
        const bool good = err <= 0.01;
        const bool bestGood = (bestM != 0) && bestErr <= 0.01;
        if (bestM == 0 || (good && !bestGood) ||
            (good && bestGood && M > bestM) ||
            (!good && !bestGood && err < bestErr - 1e-12)) {
            bestM = M;
            bestErr = err;
        }
    }
    if (bestM == 0) {
        if (iq)
            return refused(plan, fmt("The segment edge (%.6g Hz from center, with the "
                                     "acquisition range) is beyond %.6g Hz, 0.4 of the "
                                     "device rate; narrow the segments.",
                                     edge, kEdgeFraction * dev));
        return refused(plan, fmt("No whole-number decimation of the %.6g Hz device rate leaves "
                                 "the outer carrier edge (%.6g Hz from center, with the "
                                 "acquisition range) inside 0.4 of the OFDM rate; narrow the "
                                 "segments, reduce the acquisition range, or use a "
                                 "different device rate.", dev, edge));
    }

    plan.decimation = static_cast<uint32_t>(bestM);
    plan.ofdm_rate_hz = dev / bestM;
    const size_t fft = fftFor(plan.ofdm_rate_hz);
    plan.spacing_hz = plan.ofdm_rate_hz / static_cast<double>(fft);
    if (std::fabs(plan.spacing_hz - spec.subcarrier_spacing_hz) >
        0.01 * spec.subcarrier_spacing_hz) {
        plan.notes.push_back(fmt("Subcarrier spacing snapped from %.6g Hz to %.6g Hz "
                                 "(FFT size must be a power of two).",
                                 spec.subcarrier_spacing_hz, plan.spacing_hz));
    }
    if (plan.spacing_hz > kMaxSpacingFactor * spec.subcarrier_spacing_hz ||
        plan.spacing_hz * kMaxSpacingFactor < spec.subcarrier_spacing_hz)
        return refused(plan, fmt("The requested subcarrier spacing of %.6g Hz can only be "
                                 "realized as %.6g Hz at this device rate (FFT sizes are "
                                 "powers of two from 64 to 16384 and the decimation must "
                                 "divide the device rate); choose a spacing within a factor "
                                 "of 2 of what the device rate allows.",
                                 spec.subcarrier_spacing_hz, plan.spacing_hz));

    // Real IF: the mirror image of the band. The image of an edge at f sits at
    // -f, so the clear space to the nearest image is twice the distance from
    // the edge (less the acquisition range) to 0 Hz or to half the device rate.
    if (!iq) {
        const double range = spec.cfo_acquisition_range_hz;
        const double gap_lo = 2.0 * (seg_lo - range) / plan.spacing_hz;
        const double gap_hi = (dev - 2.0 * (seg_hi + range)) / plan.spacing_hz;
        const double gap = std::min(gap_lo, gap_hi);
        if (gap < kImageGapRefuse)
            return refused(plan, fmt("The mirror image of the band falls %.3g subcarrier "
                                     "spacings from its edge (limit %.6g); move the band "
                                     "away from 0 Hz and half the device rate.",
                                     gap, kImageGapRefuse));
        if (gap < kImageGapNote)
            plan.notes.push_back(fmt("The mirror image of the band is only %.3g subcarrier "
                                     "spacings from its edge; the receive filter must "
                                     "reject it within that distance.", gap));
    }

    // Cyclic prefix.
    const double cpd = std::round(spec.cp_duration_s * plan.ofdm_rate_hz);
    if (cpd < static_cast<double>(kMinCpSamples))
        return refused(plan, fmt("A cyclic prefix of %.6g s is %.6g samples at the OFDM rate "
                                 "of %.6g Hz; it needs at least 4. Lengthen it.",
                                 spec.cp_duration_s, cpd, plan.ofdm_rate_hz));
    if (cpd > static_cast<double>(fft / 2))
        return refused(plan, fmt("A cyclic prefix of %.6g s is %.6g samples, more than half the "
                                 "FFT size (%.6g); shorten it or use a finer spacing.",
                                 spec.cp_duration_s, cpd, static_cast<double>(fft)));
    const uint32_t cp = static_cast<uint32_t>(cpd);

    // Runs.
    const int half = static_cast<int>(fft / 2);
    std::vector<CarrierRun> runs;
    CarrierRun cur;
    bool open = false;
    int prev = 0;
    for (int k = -half + 1; k < half; ++k) {
        bool active = false;
        if (!(iq && k == 0)) {
            const double f = center + static_cast<double>(k) * plan.spacing_hz;
            const double lo = f - 0.5 * plan.spacing_hz;
            const double hi = f + 0.5 * plan.spacing_hz;
            for (const BandSegment& s : segs) {
                if (lo >= s.f_low_hz - kHzEps && hi <= s.f_high_hz + kHzEps) {
                    active = true;
                    break;
                }
            }
        }
        if (active) {
            if (open && k == prev + 1) {
                ++cur.count;
            } else {
                if (open) runs.push_back(cur);
                cur = CarrierRun{};
                cur.first_freq = k;
                cur.count = 1;
                open = true;
            }
            prev = k;
        }
    }
    if (open) runs.push_back(cur);

    plan.ofdm.fft_size       = static_cast<uint16_t>(fft);
    plan.ofdm.cp_samples     = cp;
    plan.ofdm.sample_rate    = static_cast<uint32_t>(std::llround(plan.ofdm_rate_hz));
    plan.ofdm.pilot_spacing  = spec.pilot_spacing;
    plan.ofdm.pilot_boost_db = spec.pilot_boost_db;
    plan.ofdm.dc_null        = false;
    plan.ofdm.explicit_runs  = runs;

    if (runs.empty())
        return refused(plan, "No subcarrier fits inside the segments at this spacing; "
                             "widen the segments or use a finer spacing.");
    if (spec.pilot_spacing < 2)
        return refused(plan, "The pilot spacing must be at least 2.");

    // Counts and the minimum-run rule use the same split at index 0 as the
    // allocation does.
    for (const CarrierRun& r : activeCarrierRuns(plan.ofdm)) {
        if (r.count < kMinRunCarriers) {
            std::string why = fmt("A run has only %.6g carrier(s) (starting at index "
                                  "%.6g); at least 3 are needed. Widen that segment or "
                                  "use a finer spacing.",
                                  static_cast<double>(r.count),
                                  static_cast<double>(r.first_freq));
            // An I/Q carrier never uses index 0, so a segment edge within two
            // carriers of it leaves a short run beside the gap.
            if (iq && (r.first_freq == 1 || r.first_freq + static_cast<int>(r.count) == 0))
                why += " That run is next to the unused carrier at 0 Hz offset: a segment "
                       "that starts or ends within two carriers of 0 Hz leaves a stub "
                       "there; move that edge to 0 Hz or at least 3 carriers from it.";
            return refused(plan, why);
        }
    }
    const CarrierCounts cc = carrierCounts(plan.ofdm);
    plan.active_carriers = cc.active;
    plan.pilot_carriers  = cc.pilots;
    plan.data_carriers   = cc.data;
    if (cc.data < kMinDataCarriers)
        return refused(plan, fmt("The plan has %.6g data carriers; at least 24 are needed. "
                                 "Widen the segments or use a finer spacing.",
                                 static_cast<double>(cc.data)));

    for (const CarrierRun& r : runs)
        for (size_t j = 0; j < r.count; ++j)
            if ((r.first_freq + static_cast<int>(j)) % 4 == 0) ++plan.comb_tones;
    if (spec.cfo_acquisition_range_hz > 0.0 && plan.comb_tones < kMinCombTones)
        return refused(plan, fmt("Acquiring a carrier offset of +/-%.6g Hz needs at least 16 "
                                 "comb tones and this plan has %.6g; widen the segments or "
                                 "use a finer spacing, or set the acquisition range to 0.",
                                 spec.cfo_acquisition_range_hz,
                                 static_cast<double>(plan.comb_tones)));

    // Window-offset search accuracy. A refusal here means the allocation has
    // too little pilot spread in frequency for the preamble timing search.
    double jitter = 0.0;
    try {
        jitter = windowSearchJitterSamples(plan.ofdm, kJitterSnrDb);
    } catch (const std::exception& e) {
        return refused(plan, std::string("The carrier layout is not a valid allocation: ") +
                             e.what());
    }
    if (!(jitter <= kJitterRefuse))
        return refused(plan, fmt("The preamble timing search would be off by about %.3g "
                                 "samples rms at 10 dB (limit %.6g): the carriers are too "
                                 "narrow or too sparse. Widen the segments or merge "
                                 "neighboring ones.", jitter, kJitterRefuse));
    if (jitter > kJitterNote)
        plan.notes.push_back(fmt("The preamble timing search is expected to be off by about "
                                 "%.3g samples rms at 10 dB; wider or fewer segments "
                                 "would improve it.", jitter));

    const CarrierRun& first = runs.front();
    const CarrierRun& last  = runs.back();
    plan.occupied_low_hz  = center + (first.first_freq - 0.5) * plan.spacing_hz;
    plan.occupied_high_hz = center +
        (last.first_freq + static_cast<double>(last.count) - 0.5) * plan.spacing_hz;

    // The receive filter must keep the nearest keep-out out of the band inside the
    // cyclic prefix budget; a plan whose filter cannot is refused with the planner's
    // own sentence.
    // A keep-out that lies in the notch between two of the carrier's own segments,
    // on bins the carrier does not use, is not filtered: the receiver relies on those
    // bins being unused, and the plan says so in a note. A keep-out that touches a
    // used bin is refused; one outside the carrier's hull, or crossing its edge, is
    // handled by the filter rule below.
    if (!spec.keep_out.empty()) {
        std::vector<ForeignBand> bands;
        for (const BandSegment& k : spec.keep_out) {
            const bool in_hull = k.f_low_hz >= plan.occupied_low_hz - kHzEps &&
                                 k.f_high_hz <= plan.occupied_high_hz + kHzEps;
            if (in_hull) {
                bool on_used = false;
                for (const CarrierRun& r : runs) {
                    const double lo = center + (r.first_freq - 0.5) * plan.spacing_hz;
                    const double hi = center +
                        (r.first_freq + static_cast<double>(r.count) - 0.5) * plan.spacing_hz;
                    if (k.f_low_hz < hi - kHzEps && lo < k.f_high_hz - kHzEps) {
                        on_used = true;
                        break;
                    }
                }
                if (on_used)
                    return refused(plan, fmt("The keep-out %.6g to %.6g Hz lies on subcarriers "
                                             "the carrier uses; move the keep-out into the gap "
                                             "between two segments or move the segments clear "
                                             "of it.", k.f_low_hz, k.f_high_hz));
                plan.notes.push_back(fmt("The keep-out %.6g to %.6g Hz lies in the gap between "
                                         "this carrier's segments. The channel filter does not "
                                         "remove it; the receiver relies on those subcarriers "
                                         "being unused.", k.f_low_hz, k.f_high_hz));
                continue;
            }
            bands.push_back({k.f_low_hz, k.f_high_hz, StopEdgeSource::KeepOut});
        }
        double at = 0.0, pass_edge = 0.0;
        filterGeometry(plan, &at, &pass_edge);
        const NearestForeign nf = nearestForeignEdgeHz(at, bands);
        if (nf.source != StopEdgeSource::None) {
            ChannelFilterRequest q;
            q.device_rate_hz = device_rate_hz;
            q.ofdm_rate_hz = plan.ofdm.sample_rate;
            q.center_hz = at;
            q.complex_input = plan.route == CarrierRoute::IQPair;
            q.pass_edge_hz = pass_edge;
            q.acquisition_range_hz = plan.cfo_acquisition_range_hz;
            q.foreign_edge_hz = nf.edge_hz;
            q.foreign_source = nf.source;
            q.cp_samples = plan.ofdm.cpLength();
            const ChannelFilterPlan fp = planChannelFilters(q);
            if (!fp.ok) return refused(plan, fp.refusal);
        }
    }

    plan.ok = true;
    return plan;
}

// What a carrier's receive filter needs of a neighbor. checkNeighborGap() decides
// whether a gap is enough: the plan must accept the neighbor one subcarrier spacing
// nearer than it is, and where the OFDM rate is below the device rate the receive
// filter's leftover of the neighbor plus the neighbor's own transmit image in this
// carrier's band must stay under the interference the 64-QAM 2/3 threshold allows.
// When the check refuses, the gap is grown in whole spacings until it accepts.

namespace {

struct NeighborNeed {
    bool ok = true;
    double need_gap_hz = 0.0;     ///< needed gap between the (widened) bands
    std::string reason;           ///< planner refusal when not ok and need_gap_hz == 0
    /// What the receive filter has to stop at the needed gap: the neighbor
    /// itself (the cyclic prefix budget binds), or the mixing image or the
    /// alias of the OFDM rate, which a longer filter past the budget removes
    /// together with a neighbor beyond them.
    StopEdgeSource limit_source = StopEdgeSource::None;
    double limit_edge_hz = 0.0;   ///< distance of that stop edge from the filter center
    /// The wide filter (used while the receiver searches its acquisition range)
    /// is what set the needed gap: one spacing less was refused for its sake.
    bool wide_limited = false;
    /// The receive filter's rejection alone was enough one spacing earlier; the
    /// neighbor's own transmit image in this carrier's band set the gap.
    bool image_limited = false;
    std::string image_sentence;   ///< what the last refused gap said about it
};

// The gap search grows the gap while the pair can still be moved that far apart: the
// gap grows when the neighbor moves away or when the receiving carrier moves away from
// it. The search runs while either still fits between 0 Hz and half the device rate
// (the receiving carrier's own band is taken as symmetric about its filter center).
// The bound used to be the one for moving up, whichever side the neighbor was on, which
// cut the search short for a high carrier with a lower neighbor.
NeighborNeed neighborNeed(const CarrierPlan& rx, double edge_hz_at_gap0, double gap_hz,
                          bool neighbor_above, double neighbor_width_hz) {
    NeighborNeed r;
    double at = 0.0, pass = 0.0;
    filterGeometry(rx, &at, &pass);
    ChannelFilterRequest q;
    q.device_rate_hz = rx.device_rate;
    q.ofdm_rate_hz = rx.ofdm.sample_rate;
    q.center_hz = at;
    q.complex_input = rx.route == CarrierRoute::IQPair;
    q.pass_edge_hz = pass;
    q.acquisition_range_hz = rx.cfo_acquisition_range_hz;
    q.foreign_source = StopEdgeSource::Neighbor;
    q.cp_samples = rx.ofdm.cpLength();
    const double sp = rx.spacing_hz;
    auto planAt = [&](double gap) {
        q.foreign_edge_hz = edge_hz_at_gap0 + gap;
        return checkNeighborGap(q, sp);
    };
    const NeighborGapCheck now = planAt(gap_hz);
    if (now.ok) return r;
    r.ok = false;
    const double nyq = 0.5 * static_cast<double>(rx.device_rate);
    double g = gap_hz;
    const double step = sp > 0.0 ? sp : 1.0;
    const std::string wide_prefix = "The wide receive filter";
    std::string last = now.refusal;
    bool last_image_limited = now.image_limited;
    auto fitsAt = [&](double gap) {
        const double extra = gap - gap_hz;
        const double self_reach = edge_hz_at_gap0;   // from the filter center to its own edge on that side
        if (neighbor_above)   // neighbor moves up (its far edge stays under Nyquist), or this carrier moves down
            return at + self_reach + gap + neighbor_width_hz < nyq || at - self_reach - extra > 0.0;
        // neighbor moves down (its far edge stays above 0), or this carrier moves up
        return at - self_reach - gap - neighbor_width_hz > 0.0 || at + self_reach + gap < nyq;
    };
    for (int n = 0; n < 4000; ++n) {
        if (!fitsAt(g + step)) break;   // the gap to test must be one a placement can realize
        g += step;
        const NeighborGapCheck fp = planAt(g);
        if (fp.ok) {
            r.need_gap_hz = g;
            r.limit_source = fp.nearer.rx_stop_source;
            r.limit_edge_hz = fp.nearer.rx_stop_edge_hz;
            r.wide_limited = last.compare(0, wide_prefix.size(), wide_prefix) == 0;
            r.image_limited = last_image_limited;
            r.image_sentence = last_image_limited ? last : std::string();
            return r;
        }
        last = fp.refusal;
        last_image_limited = fp.image_limited;
    }
    r.reason = now.refusal;
    return r;
}

} // anonymous

namespace {

// Two I/Q carriers that share one pair are received through filters centered on
// 0, each passing everything out to its own outermost subcarrier (the filter the
// engine builds, receiveGeometry()). Ask the planner exactly what the engine
// asks it for carrier `i` against the others on its pair; "" = it accepts.
std::string sharedPairProblem(const std::vector<CarrierPlan>& plans,
                              const std::vector<size_t>& on_pair, size_t i) {
    const CarrierPlan& a = plans[i];
    double at = 0.0, pass = 0.0;
    filterGeometry(a, &at, &pass);
    std::vector<ForeignBand> bands;
    size_t nearest = i;
    double nearest_d = 0.0;
    for (size_t j : on_pair) {
        if (j == i) continue;
        const CarrierPlan& b = plans[j];
        const double lo = b.occupied_low_hz - b.cfo_acquisition_range_hz;
        const double hi = b.occupied_high_hz + b.cfo_acquisition_range_hz;
        bands.push_back({lo, hi, StopEdgeSource::Neighbor});
        const double d = at < lo ? lo - at : (at > hi ? at - hi : 0.0);
        if (nearest == i || d < nearest_d) { nearest = j; nearest_d = d; }
    }
    if (bands.empty()) return std::string();
    const NearestForeign nf = nearestForeignEdgeHz(at, bands);
    ChannelFilterRequest q;
    q.device_rate_hz = a.device_rate;
    q.ofdm_rate_hz = a.ofdm.sample_rate;
    q.center_hz = at;
    q.complex_input = true;
    q.pass_edge_hz = pass;
    q.acquisition_range_hz = a.cfo_acquisition_range_hz;
    q.foreign_edge_hz = nf.edge_hz;
    q.foreign_source = nf.source;
    q.cp_samples = a.ofdm.cpLength();
    const ChannelFilterPlan fp = planChannelFilters(q);
    if (fp.ok) return std::string();
    if (nf.edge_hz > pass + kHzEps) return "Carrier " + std::to_string(i + 1) + ": " + fp.refusal;
    const size_t lo_n = std::min(i, nearest), hi_n = std::max(i, nearest);
    std::string msg = "Carriers " + std::to_string(lo_n + 1) + " and " + std::to_string(hi_n + 1) +
        " share one I/Q pair, and carrier " + std::to_string(i + 1) + "'s receive filter cannot "
        "separate them: it is centered on the tuned frequency and passes everything out to " +
        fmt("%.6g", pass) + " Hz, while carrier " + std::to_string(nearest + 1) + "'s band";
    if (plans[nearest].cfo_acquisition_range_hz > 0.0)
        msg += ", widened by its carrier-offset acquisition range,";
    msg += nf.edge_hz > 0.0 ? " starts only " + fmt("%.6g", nf.edge_hz) + " Hz from that center."
                            : " includes that center.";
    return msg + " Give each carrier an I/Q pair of its own, or use one carrier on this pair.";
}

} // anonymous

std::string validateCarriers(const std::vector<CarrierPlan>& plans,
                             const std::vector<int>& iq_pair) {
    // The receive I/Q pair of carrier i, or -1 when it is not known (a real IF
    // carrier, or the caller gave none).
    auto pairOf = [&](size_t i) {
        return (i < iq_pair.size() && plans[i].route == CarrierRoute::IQPair) ? iq_pair[i] : -1;
    };
    // Carriers on two different known I/Q pairs share no filter and no frequency
    // frame: each pair is a baseband of its own around the tuned frequency.
    auto separatePairs = [&](size_t i, size_t j) {
        return pairOf(i) >= 0 && pairOf(j) >= 0 && pairOf(i) != pairOf(j);
    };
    for (size_t i = 0; i < plans.size(); ++i) {
        if (!plans[i].ok)
            return "Carrier " + std::to_string(i + 1) + " has no valid plan: " +
                   plans[i].refusal;
    }
    for (size_t i = 1; i < plans.size(); ++i) {
        if (plans[i].device_rate != plans[0].device_rate)
            return "Carriers 1 and " + std::to_string(i + 1) + " were planned for different "
                   "device sample rates (" + std::to_string(plans[0].device_rate) + " and " +
                   std::to_string(plans[i].device_rate) + " Hz); plan them all at the "
                   "rate of the open device.";
        if (plans[i].route != plans[0].route)
            return "Carriers 1 and " + std::to_string(i + 1) + " use different routes "
                   "(real IF and I/Q pair); one device carries one kind.";
    }
    // All plans now share a device rate and a route, so their occupied
    // edges are in the same frequency frame (device frequencies for real IF,
    // offsets from the tuned center for an I/Q pair). Each carrier is
    // searched for up to its acquisition range either side of where it is
    // expected, so its band is widened by that range on both sides before
    // the comparison.
    for (size_t i = 0; i < plans.size(); ++i) {
        const double ri = plans[i].cfo_acquisition_range_hz;
        const double lo_i = plans[i].occupied_low_hz - ri;
        const double hi_i = plans[i].occupied_high_hz + ri;
        for (size_t j = i + 1; j < plans.size(); ++j) {
            if (separatePairs(i, j)) continue;
            const double rj = plans[j].cfo_acquisition_range_hz;
            const double lo_j = plans[j].occupied_low_hz - rj;
            const double hi_j = plans[j].occupied_high_hz + rj;
            if (lo_i < hi_j && lo_j < hi_i) {
                std::string msg = "Carriers " + std::to_string(i + 1) + " and " +
                       std::to_string(j + 1) + " overlap in frequency (" +
                       fmt("%.6g", lo_i) + " to " + fmt("%.6g", hi_i) + " Hz against " +
                       fmt("%.6g", lo_j) + " to " + fmt("%.6g", hi_j) + " Hz";
                if (ri > 0.0 || rj > 0.0)
                    msg += ", each band widened by its carrier-offset acquisition range of " +
                           fmt("%.6g", ri) + " and " + fmt("%.6g", rj) + " Hz";
                return msg + "); move one of them or reduce the range.";
            }
        }
    }
    // I/Q carriers: only carriers known to share one pair are received through
    // the same filter, and the planner answers for them directly. Carriers whose
    // pair is not given are not judged here: each pair carries its own carrier,
    // and the filter of a carrier alone on its pair has no neighbor.
    for (size_t i = 0; i < plans.size(); ++i) {
        if (plans[i].route != CarrierRoute::IQPair || pairOf(i) < 0) continue;
        std::vector<size_t> on_pair;
        for (size_t j = 0; j < plans.size(); ++j)
            if (pairOf(j) == pairOf(i)) on_pair.push_back(j);
        const std::string why = sharedPairProblem(plans, on_pair, i);
        if (!why.empty()) return why;
    }
    // The receive filter of each real IF carrier must keep its nearest neighbor
    // out of the band. Both directions are checked: carrier i against j and j
    // against i.
    for (size_t i = 0; i < plans.size(); ++i) {
        if (plans[i].route == CarrierRoute::IQPair) continue;
        for (size_t j = 0; j < plans.size(); ++j) {
            if (i == j) continue;
            const CarrierPlan& a = plans[i];
            const CarrierPlan& b = plans[j];
            double at = 0.0, pass_unused = 0.0;
            filterGeometry(a, &at, &pass_unused);
            const double lo_b = b.occupied_low_hz - b.cfo_acquisition_range_hz;
            const double hi_b = b.occupied_high_hz + b.cfo_acquisition_range_hz;
            const double lo_a = a.occupied_low_hz - a.cfo_acquisition_range_hz;
            const double hi_a = a.occupied_high_hz + a.cfo_acquisition_range_hz;
            // Only the neighbor above carrier i and the one below it that are
            // nearest matter; a farther one is covered by the nearer.
            const bool above = lo_b >= hi_a;
            const double edge = above ? (lo_b - at) : (at - hi_b);
            const double gap = above ? (lo_b - hi_a) : (lo_a - hi_b);
            // The widened bands do not overlap (checked above), so gap >= 0.
            // Skip a neighbor that is not the nearest on its side.
            bool nearest = true;
            for (size_t m = 0; m < plans.size(); ++m) {
                if (m == i || m == j) continue;
                const double lo_m = plans[m].occupied_low_hz - plans[m].cfo_acquisition_range_hz;
                const double hi_m = plans[m].occupied_high_hz + plans[m].cfo_acquisition_range_hz;
                if (above ? (lo_m >= hi_a && lo_m < lo_b) : (hi_m <= lo_a && hi_m > hi_b)) nearest = false;
            }
            if (!nearest) continue;
            NeighborNeed need = neighborNeed(a, edge - gap, gap, above, hi_b - lo_b);
            if (need.ok) continue;
            size_t rx = i;
            // The neighbor's own receive filter has to bridge the same gap, and
            // the gap this sentence names must work for both, or the user moves
            // a carrier to the named gap and is refused again.
            double at_b = 0.0;
            filterGeometry(b, &at_b, &pass_unused);
            const double edge_b = above ? (at_b - hi_a) : (lo_a - at_b);
            const NeighborNeed back = neighborNeed(b, edge_b - gap, gap, !above, hi_a - lo_a);
            if (!back.ok && need.need_gap_hz > 0.0 &&
                (back.need_gap_hz > need.need_gap_hz || back.need_gap_hz == 0.0)) {
                need = back;
                rx = j;
            } else if (!back.ok && need.need_gap_hz == 0.0 && back.need_gap_hz == 0.0) {
                // No gap helps either filter: name the neighbor's, as when only its filter
                // had none.
                need = back;
                rx = j;
            }
            if (need.need_gap_hz > 0.0) {
                std::string msg = "Carriers " + std::to_string(i + 1) + " and " + std::to_string(j + 1) +
                       " are " + fmt("%.6g", gap) + " Hz apart; the receive filters need at least " +
                       fmt("%.6g", need.need_gap_hz) + " Hz between their bands at this numerology; "
                       "move one of them.";
                // Which constraint sets the figure, so the user knows what to change.
                if (need.image_limited)
                    msg += " " + need.image_sentence + " A longer cyclic prefix lowers the figure.";
                else if (need.limit_source == StopEdgeSource::Neighbor && need.wide_limited)
                    msg += " Carrier " + std::to_string(rx + 1) + "'s wide receive filter, the one it "
                           "uses while it searches its carrier-offset acquisition range of " +
                           fmt("%.6g", plans[rx].cfo_acquisition_range_hz) + " Hz, has to fit in half "
                           "the cyclic prefix and a neighbor nearer than that cannot be removed in it; "
                           "a longer cyclic prefix or a smaller range lowers the figure.";
                else if (need.limit_source == StopEdgeSource::Neighbor)
                    msg += " Carrier " + std::to_string(rx + 1) + "'s receive filter has to fit in half "
                           "the cyclic prefix and a neighbor nearer than that cannot be removed in it; "
                           "a longer cyclic prefix lowers the figure.";
                else if (need.limit_source == StopEdgeSource::Image ||
                         need.limit_source == StopEdgeSource::Alias)
                    msg += " Carrier " + std::to_string(rx + 1) + "'s " +
                           (need.limit_source == StopEdgeSource::Image
                                ? "mixing image" : "alias of the OFDM rate") +
                           " lies " + fmt("%.6g", need.limit_edge_hz) + " Hz from its center, and a "
                           "neighbor nearer than that cannot be removed inside the cyclic prefix; "
                           "a longer cyclic prefix lowers the figure.";
                return msg;
            }
            return "Carrier " + std::to_string(rx + 1) + ": " + need.reason;
        }
    }
    return std::string();
}

double iqNearestUsedHz(const CarrierPlan& plan) {
    if (!plan.ok || plan.route != CarrierRoute::IQPair) return -1.0;
    const SubcarrierAllocation a = computeAllocation(plan.ofdm);
    double best = -1.0;
    for (const CarrierRun& r : a.runs) {
        if (r.count == 0) continue;
        const double f_lo = plan.center_hz + static_cast<double>(r.first_freq) * plan.spacing_hz;
        const double f_hi = f_lo + static_cast<double>(r.count - 1) * plan.spacing_hz;
        const double d = (f_lo <= 0.0 && f_hi >= 0.0) ? 0.0 : std::min(std::fabs(f_lo), std::fabs(f_hi));
        if (best < 0.0 || d < best) best = d;
    }
    return best;
}

std::string iqDcBlockerProblem(const CarrierPlan& plan, double cutoff_hz) {
    const double nearest = iqNearestUsedHz(plan);
    if (nearest < 0.0) return std::string();
    return iqDcBlockerProblem(cutoff_hz, nearest);
}

} // namespace gw
