#include "band_plan.hpp"

#include "ofdm.hpp"
#include "channelizer.hpp"
#include "routing.hpp"
#include "link_modes.hpp"
#include "snr_calculator.hpp"
#include "carrier_link.hpp"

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

// What a carrier's receive filter owes one interferer, in the three forms the
// planner takes (narrow floor, wide floor, mixing image floor). All 0 = today's.
struct Floors {
    double fg = 0.0, wide = 0.0, img = 0.0;
    std::vector<KeepOutFloor> keep;      // and every keep-out beside the carrier
};

} // anonymous

namespace {
// The scenario the residual is stated for. THIS IS AN ASSUMPTION, not a measurement of any
// receiver: a DC offset with the carrier's own power, drifting by 30 % at 0.2 Hz (a slow
// thermal or bias wander of the converter and local oscillator). The tracker's residual of
// a drift at f_d is 2 f_d / fc of its amplitude (a second-order section pair:
// 1 - 1/(1 + j f/fc)^2 = 2 j f/fc for f well under fc), which is the peak of the residual;
// routing_test (iq_dc_residual) measures its mean power through the router, 3.01 dB under
// it. The margin kIqDcMarginDb is added on top: 6 dB is a drift twice as fast or twice as
// large as assumed. A real offset's drift is not known better than that, and a plan that
// passes with the margin keeps the leak under the mode's interference limit through it.
constexpr double kIqDcDriftFraction = 0.3;
constexpr double kIqDcDriftHz       = 0.2;
constexpr double kIqDcMarginDb      = 6.0;
} // anonymous

double iqDcResidualAtCutoffRelDb(double cutoff_hz) {
    if (!(cutoff_hz > 0.0)) return std::nan("");
    return 20.0 * std::log10(2.0 * kIqDcDriftFraction * kIqDcDriftHz / cutoff_hz) + kIqDcMarginDb;
}

double iqDcResidualRelDb(double nearest_used_hz) {
    return iqDcResidualAtCutoffRelDb(iqDcTrackerCutoffHz(nearest_used_hz));
}

double linkModeRequiredEsN0DbByIndex(int mode) {
    if (mode < 0 || mode > 255) return std::nan("");
    const LinkMode* m = linkMode(static_cast<uint8_t>(mode));
    if (!m) return std::nan("");
    // A plan that lets a layered mode through promises both layers.
    if (m->hierarchy) return static_cast<double>(linkModeLpLossPointDb(static_cast<uint8_t>(mode)));
    return static_cast<double>(linkModeRequiredEsN0Db(m->mod, m->rate, m->repeat));
}

int highestRequiredMode(const std::vector<int>& modes) {
    int best = -1;
    double best_s = 0.0;
    for (int m : modes) {
        const double s = linkModeRequiredEsN0DbByIndex(m);
        if (!std::isfinite(s)) return -1;
        if (best < 0 || s > best_s) { best = m; best_s = s; }
    }
    return best;
}

double requiredRejectionDb(int mode, double interferer_rel_db, bool keep_out) {
    if (mode < 0) return 0.0;
    const double s = linkModeRequiredEsN0DbByIndex(mode);
    if (!std::isfinite(s)) return 0.0;
    const double base = s + static_cast<double>(channelizer::kInterferenceMarginDb);
    if (std::isnan(interferer_rel_db))
        return keep_out ? std::max(base, static_cast<double>(channelizer::kMinForeignRejectionDb)) : base;
    return std::max(base + interferer_rel_db, 1.0);
}

double requiredWideRejectionDb(double interferer_rel_db) {
    const double l = std::isnan(interferer_rel_db) ? 0.0 : interferer_rel_db;
    return std::max(static_cast<double>(channelizer::kMinWideForeignRejectionDb), 10.0 + l);
}

std::vector<KeepOutFloor> keepOutFloors(const CarrierPlan& plan, int mode, std::optional<double> dc_leak_rel_db) {
    std::vector<KeepOutFloor> out;
    auto add = [&](double lo, double hi, double level) {
        KeepOutFloor f;
        f.low_hz = lo;
        f.high_hz = hi;
        f.floor_db = mode < 0 ? static_cast<double>(channelizer::kMinForeignRejectionDb)
                              : requiredRejectionDb(mode, level, true);
        f.wide_floor_db = mode < 0 ? static_cast<double>(channelizer::kMinWideForeignRejectionDb)
                                   : requiredWideRejectionDb(level);
        out.push_back(f);
    };
    for (size_t i = 0; i < plan.keep_out.size(); ++i)
        add(plan.keep_out[i].f_low_hz, plan.keep_out[i].f_high_hz,
            i < plan.keep_out_level_db.size() ? plan.keep_out_level_db[i] : std::nan(""));
    if (dc_leak_rel_db && plan.route == CarrierRoute::IQPair &&
        !(plan.occupied_low_hz <= 0.0 && plan.occupied_high_hz >= 0.0)) {
        const double borne = mode < 0 ? static_cast<double>(channelizer::kMinForeignRejectionDb)
                                      : linkModeRequiredEsN0DbByIndex(mode) +
                                            static_cast<double>(channelizer::kInterferenceMarginDb);
        if (!(std::isfinite(*dc_leak_rel_db) && borne + *dc_leak_rel_db <= 0.0)) {
            // Judged as dcLeakProblem() judges it: the mean over twice the passband from 0 Hz on.
            double at = 0.0, pass = 0.0;
            filterGeometry(plan, &at, &pass);
            if (at > 0.0) add(-2.0 * pass, 0.0, *dc_leak_rel_db);
            else          add(0.0, 2.0 * pass, *dc_leak_rel_db);
        }
    }
    return out;
}

namespace {

Floors floorsFor(int mode, double rel_db, bool keep_out) {
    Floors f;
    if (mode < 0) return f;
    f.fg = requiredRejectionDb(mode, rel_db, keep_out);
    f.wide = requiredWideRejectionDb(rel_db);
    f.img = requiredRejectionDb(mode, 0.0, false);   // the own image is an equal copy
    return f;
}

void applyFloors(ChannelFilterRequest& q, const Floors& f) {
    q.required_rejection_db = f.fg;
    q.wide_required_rejection_db = f.wide;
    q.image_required_rejection_db = f.img;
    q.keep_out = f.keep;
}

// The distinct required rejections the carrier can be held to, highest first: one
// mode per required Es/N0 (the first listed). Empty when no modes are stated.
std::vector<int> candidateModes(const std::vector<int>& modes) {
    std::vector<int> c;
    for (int m : modes) {
        if (!std::isfinite(linkModeRequiredEsN0DbByIndex(m))) continue;
        bool seen = false;
        for (int e : c)
            if (std::fabs(linkModeRequiredEsN0DbByIndex(e) - linkModeRequiredEsN0DbByIndex(m)) < 1e-9)
                seen = true;
        if (!seen) c.push_back(m);
    }
    std::stable_sort(c.begin(), c.end(), [](int a, int b) {
        return linkModeRequiredEsN0DbByIndex(a) > linkModeRequiredEsN0DbByIndex(b);
    });
    return c;
}

// The lower-required of two modes (-1 = none yet).
int lowerMode(int a, int b) {
    if (a < 0) return b;
    if (b < 0) return a;
    return linkModeRequiredEsN0DbByIndex(b) < linkModeRequiredEsN0DbByIndex(a) ? b : a;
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

// Widths a refused plan is tried at, each a tenth above the last (up to 10 times).
constexpr int kWidthSteps = 24;

CarrierPlan refused(CarrierPlan p, const std::string& why) {
    p.ok = false;
    p.refusal = why;
    return p;
}

// Everything derivePlan() holds a request to except the link's own needs.
CarrierPlan numerologyPlan(uint32_t device_rate_hz, const CarrierSpec& spec) {
    CarrierPlan plan;
    plan.route = spec.route;
    plan.device_rate = device_rate_hz;
    plan.requested_spacing_hz = spec.subcarrier_spacing_hz;
    const bool iq = (spec.route == CarrierRoute::IQPair);
    plan.modes = spec.modes;
    plan.cap_modes = spec.cap_modes;
    for (int m : spec.modes) {
        if (!std::isfinite(linkModeRequiredEsN0DbByIndex(m)))
            return refused(plan, fmt("Link mode %.0f is not defined in the mode table.",
                                     static_cast<double>(m)));
    }
    const std::vector<int> candidates = candidateModes(spec.modes);
    plan.highest_mode = candidates.empty() ? -1 : candidates.front();
    plan.max_mode_supported = plan.highest_mode;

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
    if (iq) {
        if (!(spec.iq_image_rejection_db > 0.0) || !std::isfinite(spec.iq_image_rejection_db))
            return refused(plan, "The I/Q image rejection must be a positive number of dB.");
        plan.iq_image_rejection_db = spec.iq_image_rejection_db;
    }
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
    } else if (!(seg_lo < 0.0 && seg_hi > 0.0) &&
               (seg_lo - spec.cfo_acquisition_range_hz < -0.5 * dev ||
                seg_hi + spec.cfo_acquisition_range_hz > 0.5 * dev)) {
        // A complex signal wraps at +/- half the device rate as a real one folds
        // there; no search undoes the wrap.
        return refused(plan, fmt("The segments reach %.6g to %.6g Hz; with the +/-%.6g Hz "
                                 "acquisition range an offset would wrap the band around "
                                 "half the device rate. Narrow the segments or reduce the "
                                 "range.", seg_lo, seg_hi, spec.cfo_acquisition_range_hz));
    }

    // Center. A real-IF carrier and an I/Q carrier whose band lies wholly on one
    // side of 0 Hz are centered on their own band (the receive chain mixes an I/Q
    // carrier by minus its center, then decimates, as it does for real IF). An
    // I/Q band that contains 0 Hz keeps center 0 and the unused subcarrier at 0 Hz;
    // it is decimated like every other carrier.
    const bool iq_straddles = iq && seg_lo < 0.0 && seg_hi > 0.0;
    if (iq_straddles) {
        plan.center_hz = 0.0;
        if (spec.center_hz && *spec.center_hz != 0.0)
            plan.notes.push_back("center_hz ignored: an I/Q band that contains 0 Hz is centered on the tuned frequency.");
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
    const int maxM = kMaxDecimation;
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
        // The subcarrier at 0 Hz (where the pair's local oscillator leak lands) is
        // never used by an I/Q carrier; with the band centered on itself that
        // can only be a band that contains 0 Hz.
        if (!(iq && std::fabs(center + static_cast<double>(k) * plan.spacing_hz) < 1e-6)) {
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
            if (iq_straddles && (r.first_freq == 1 || r.first_freq + static_cast<int>(r.count) == 0))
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
        std::vector<double> band_level;   // dB relative to the carrier; NaN = not stated
        for (size_t ki = 0; ki < spec.keep_out.size(); ++ki) {
            const BandSegment& k = spec.keep_out[ki];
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
            band_level.push_back(ki < spec.keep_out_level_db.size() ? spec.keep_out_level_db[ki]
                                                                    : std::nan(""));
            plan.keep_out.push_back(k);
            plan.keep_out_level_db.push_back(band_level.back());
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
            q.cp_samples = plan.ofdm.cpLength();
            q.subcarrier_spacing_hz = plan.spacing_hz;
            if (candidates.empty()) {
                // No mode stated: today's floors against the nearest keep-out.
                q.foreign_edge_hz = nf.edge_hz;
                q.foreign_source = nf.source;
                q.keep_out = keepOutFloors(plan, -1);
                const ChannelFilterPlan fp = planChannelFilters(q);
                if (!fp.ok) return refused(plan, fp.refusal);
            } else {
                // The engine builds one filter, for the nearest keep-out edge at that keep-out's own
                // floor; every keep-out is then measured on it at its own stated level. The highest
                // mode first; with cap_modes the next lower mode is tried when a floor is not met.
                double nearest_level = std::nan("");
                for (size_t bi = 0; bi < bands.size(); ++bi) {
                    if (nearestForeignEdgeHz(at, {bands[bi]}).edge_hz != nf.edge_hz) continue;
                    nearest_level = band_level[bi];
                    break;
                }
                bool placed = false;
                for (size_t ci = 0; ci < candidates.size() && !placed; ++ci) {
                    const int mode = candidates[ci];
                    ChannelFilterRequest qb = q;
                    qb.foreign_edge_hz = nf.edge_hz;
                    qb.foreign_source = nf.source;
                    Floors fl = floorsFor(mode, nearest_level, true);
                    fl.keep = keepOutFloors(plan, mode);
                    applyFloors(qb, fl);
                    const ChannelFilterPlan fp = planChannelFilters(qb);
                    const std::string why = fp.ok ? std::string() : fp.refusal;
                    const double worst_db = fp.ok ? -fp.rx_foreign_rejection_db : 0.0;
                    if (why.empty()) {
                        placed = true;
                        plan.max_mode_supported = mode;
                        if (mode != plan.highest_mode) {
                            plan.achieved_rejection_db = worst_db;
                            plan.limit_description = "the keep-out band";
                        }
                    }
                    if (!placed && !spec.cap_modes) return refused(plan, why);
                    if (!placed && ci + 1 == candidates.size()) return refused(plan, why);
                }
            }
        }
    }

    plan.ok = true;
    return plan;
}

// What the link says to a plan the numerology rules accept.
std::string linkProblemOf(const CarrierPlan& p) {
    return carrierLinkProblemOfCounts(p.ofdm, p.data_carriers, p.pilot_carriers);
}

// Whether the whole of derivePlan() accepts a request.
bool planAccepted(uint32_t device_rate_hz, const CarrierSpec& spec) {
    const CarrierPlan p = numerologyPlan(device_rate_hz, spec);
    return p.ok && linkProblemOf(p).empty();
}

// What to do about a plan the link refuses. Every figure it names has been put
// through planAccepted(), which never comes back here.
std::string linkRemedy(uint32_t device_rate_hz, const CarrierSpec& spec) {
    for (const double divisor : {2.0, 4.0}) {
        // The figure as the user would type it is the one that is tried.
        const std::string hz = fmt("%.6g", spec.subcarrier_spacing_hz / divisor);
        CarrierSpec s = spec;
        s.subcarrier_spacing_hz = std::stod(hz);
        if (planAccepted(device_rate_hz, s))
            return "Set the subcarrier spacing to " + hz + " Hz.";
    }
    const std::string neither = "Half and a quarter of this subcarrier spacing do not help";
    if (spec.segments.size() != 1)
        return neither + "; the band has to be wider.";
    // One segment: the first width, in steps of a tenth, about the same middle.
    const BandSegment seg = spec.segments.front();
    const double mid = 0.5 * (seg.f_low_hz + seg.f_high_hz);
    double width = seg.f_high_hz - seg.f_low_hz;
    for (int step = 0; step < kWidthSteps; ++step) {
        width *= 1.1;
        const double w = 100.0 * std::ceil(width / 100.0);
        CarrierSpec s = spec;
        s.segments.front() = {mid - 0.5 * w, mid + 0.5 * w};
        if (planAccepted(device_rate_hz, s))
            return neither + "; the band has to be wider: " +
                   fmt("%.8g to %.8g Hz is accepted.", mid - 0.5 * w, mid + 0.5 * w);
    }
    return neither + ", and no wider band about the same middle was found to; change the "
           "subcarrier spacing or move the band.";
}

} // namespace

CarrierPlan derivePlanOfBand(uint32_t device_rate_hz, const CarrierSpec& spec) {
    return numerologyPlan(device_rate_hz, spec);
}

CarrierPlan derivePlan(uint32_t device_rate_hz, const CarrierSpec& spec) {
    CarrierPlan plan = numerologyPlan(device_rate_hz, spec);
    if (!plan.ok) return plan;
    const std::string why = linkProblemOf(plan);
    if (why.empty()) return plan;
    return refused(std::move(plan), why + " " + linkRemedy(device_rate_hz, spec));
}

// What a carrier's receive filter needs of a neighbor. checkNeighborGap() decides
// whether a gap is enough: the plan must accept the neighbor one subcarrier spacing
// nearer than it is, and where the OFDM rate is below the device rate the receive
// filter's leftover of the neighbor plus the neighbor's own transmit image in this
// carrier's band must stay under the interference the 64-QAM 2/3 threshold allows.
// When the check refuses, the gap is grown in whole spacings until it accepts.

double carrierSymbolSeconds(const CarrierPlan& c) {
    return symbolSecondsOf(c.ofdm.sample_rate, c.spacing_hz, c.ofdm.cpLength());
}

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

// The neighbor beside a receiver, as the engine will build it: its numerology, its filter
// center from the near edge of its (widened) band, the nearest foreign edge it has apart from the
// receiver, the floors its own highest mode sets, and the interpolation-image floor the receivers
// beside it ask of its transmit filter (validateImpl plans the set jointly).
struct NbInfo {
    const CarrierPlan* b = nullptr;
    double center_from_edge = 0.0;
    double other_edge_hz = 0.0;       ///< 0 = no other foreign band near it
    Floors fb;
    double tx_floor = 0.0;
};

NeighborTx makeNeighborTx(const NbInfo& n, double rx_center_hz, bool above, double edge_from_rx_hz, double gap_hz) {
    NeighborTx t;
    const CarrierPlan& b = *n.b;
    double at_b = 0.0, pass_b = 0.0;
    filterGeometry(b, &at_b, &pass_b);
    ChannelFilterRequest& q = t.request;
    q.device_rate_hz = b.device_rate;
    q.ofdm_rate_hz = b.ofdm.sample_rate;
    q.center_hz = rx_center_hz + (above ? 1.0 : -1.0) * (edge_from_rx_hz + n.center_from_edge);
    q.complex_input = b.route == CarrierRoute::IQPair;
    q.pass_edge_hz = pass_b;
    q.acquisition_range_hz = b.cfo_acquisition_range_hz;
    q.cp_samples = b.ofdm.cpLength();
    q.subcarrier_spacing_hz = b.spacing_hz;
    // Its own nearest foreign band: the receiver (at the gap being tried) or another carrier.
    const double to_rx = n.center_from_edge + gap_hz;
    q.foreign_edge_hz = (n.other_edge_hz > 0.0) ? std::min(n.other_edge_hz, to_rx) : to_rx;
    q.foreign_source = StopEdgeSource::Neighbor;
    applyFloors(q, n.fb);
    q.tx_image_required_rejection_db = n.tx_floor;
    q.forced_tx_taps = b.forced_tx_taps;   // the filter the engine builds, not the one the plan would size
    t.spacing_hz = b.spacing_hz;
    return t;
}

// Whether a copy of carrier j's spectrum made by its transmit interpolation (and, for a real IF,
// its mixing image) lands on carrier i's band (widened by its acquisition range). A pad of one
// subcarrier spacing either side stands for the skirt of the copy.
bool txImageReaches(const CarrierPlan& j, const CarrierPlan& i) {
    double at_j = 0.0, pass_j = 0.0;
    filterGeometry(j, &at_j, &pass_j);
    const double fd = static_cast<double>(j.device_rate), fo = static_cast<double>(j.ofdm.sample_rate);
    if (!(fo > 0.0) || !(fd > 0.0)) return false;
    const double lo = i.occupied_low_hz - i.cfo_acquisition_range_hz;
    const double hi = i.occupied_high_hz + i.cfo_acquisition_range_hz;
    const bool real = j.route != CarrierRoute::IQPair;
    const double reach = pass_j + j.spacing_hz;
    const int nk = static_cast<int>(std::ceil(fd / fo)) + 1;
    for (int w = -1; w <= 1; ++w) {
        for (int k = -nk; k <= nk; ++k) {
            if (std::fabs(static_cast<double>(k)) * fo - reach > 0.5 * fd) continue;
            const double shift = static_cast<double>(k) * fo + static_cast<double>(w) * fd;
            if (!(k == 0 && w == 0) && at_j - reach + shift < hi && at_j + reach + shift > lo) return true;
            if (real && -at_j - reach + shift < hi && -at_j + reach + shift > lo) return true;
        }
    }
    return false;
}

// The gap search grows the gap while the pair can still be moved that far apart: the
// gap grows when the neighbor moves away or when the receiving carrier moves away from
// it. The search runs while either still fits between 0 Hz and half the device rate
// (the receiving carrier's own band is taken as symmetric about its filter center);
// for an I/Q carrier the lower bound is minus half the device rate, not 0 Hz.
// The bound used to be the one for moving up, whichever side the neighbor was on, which
// cut the search short for a high carrier with a lower neighbor.
NeighborNeed neighborNeed(const CarrierPlan& rx, double edge_hz_at_gap0, double gap_hz,
                          bool neighbor_above, double neighbor_width_hz,
                          const Floors& fl = Floors(), const NbInfo* nbi = nullptr) {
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
    q.subcarrier_spacing_hz = rx.spacing_hz;
    if (nbi && nbi->b) q.foreign_symbol_s = carrierSymbolSeconds(*nbi->b);
    applyFloors(q, fl);
    const double sp = rx.spacing_hz;
    auto planAt = [&](double gap) {
        q.foreign_edge_hz = edge_hz_at_gap0 + gap;
        if (!nbi) return checkNeighborGap(q, sp);
        const NeighborTx nb = makeNeighborTx(*nbi, at, neighbor_above, q.foreign_edge_hz, gap);
        return checkNeighborGap(q, sp, &nb);
    };
    const NeighborGapCheck now = planAt(gap_hz);
    if (now.ok) return r;
    r.ok = false;
    const double nyq = 0.5 * static_cast<double>(rx.device_rate);
    const double step = sp > 0.0 ? sp : 1.0;
    const std::string wide_prefix = "The wide receive filter";
    std::string last = now.refusal;
    bool last_image_limited = now.image_limited || now.skirt_limited;
    // A real signal lives between 0 Hz and half the device rate; a complex one
    // between minus and plus half the device rate.
    const double floor_hz = rx.route == CarrierRoute::IQPair ? -nyq : 0.0;
    auto fitsAt = [&](double gap) {
        const double extra = gap - gap_hz;
        const double self_reach = edge_hz_at_gap0;   // from the filter center to its own edge on that side
        if (neighbor_above)   // neighbor moves up (its far edge stays under Nyquist), or this carrier moves down
            return at + self_reach + gap + neighbor_width_hz < nyq || at - self_reach - extra > floor_hz;
        // neighbor moves down (its far edge stays above the floor), or this carrier moves up
        return at - self_reach - gap - neighbor_width_hz > floor_hz || at + self_reach + gap < nyq;
    };
    // Acceptance grows with the gap (the filter's transition only gets easier), so the
    // first accepting whole spacing is found by bisection over the spacings a placement
    // can realize: every planAt() designs two filters, and a linear walk of up to 4000
    // spacings made a planner call take seconds.
    int n_max = 0;
    while (n_max < 4000 && fitsAt(gap_hz + static_cast<double>(n_max + 1) * step)) ++n_max;
    if (n_max > 0) {
        NeighborGapCheck top = planAt(gap_hz + static_cast<double>(n_max) * step);
        if (top.ok) {
            int lo = 0, hi = n_max;           // lo refused (n = 0 is the gap asked about), hi accepted
            NeighborGapCheck hi_check = top;
            while (hi - lo > 1) {
                const int mid = lo + (hi - lo) / 2;
                const NeighborGapCheck mc = planAt(gap_hz + static_cast<double>(mid) * step);
                if (mc.ok) { hi = mid; hi_check = mc; }
                else { lo = mid; last = mc.refusal; last_image_limited = mc.image_limited || mc.skirt_limited; }
            }
            r.need_gap_hz = gap_hz + static_cast<double>(hi) * step;
            r.limit_source = hi_check.nearer.rx_stop_source;
            r.limit_edge_hz = hi_check.nearer.rx_stop_edge_hz;
            r.wide_limited = last.compare(0, wide_prefix.size(), wide_prefix) == 0;
            r.image_limited = last_image_limited;
            r.image_sentence = last_image_limited ? last : std::string();
            return r;
        }
    }
    r.reason = now.refusal;
    return r;
}

} // anonymous

namespace {

// An I/Q carrier whose band lies on one side of 0 Hz has the pair's DC leak
// (the local oscillator and the converter offset, at 0 Hz of the pair) outside
// its band, at the distance of its own center from the filter center. The
// receive filter must remove that leak as it removes a keep-out point; ask the
// planner exactly what the engine asks it. "" = it accepts or the question does
// not apply (a band that contains 0 Hz, or a real-IF carrier).
std::string dcLeakProblem(const CarrierPlan& a, size_t i, double leak_rel_db, double pair_cutoff_hz,
                          double level_shift_db, int* supported = nullptr,
                          double* achieved_db = nullptr) {
    if (a.route != CarrierRoute::IQPair) return std::string();
    if (a.occupied_low_hz <= 0.0 && a.occupied_high_hz >= 0.0) return std::string();
    double at = 0.0, pass = 0.0;
    filterGeometry(a, &at, &pass);
    const NearestForeign nf = nearestForeignEdgeHz(
        at, {{0.0, 0.0, StopEdgeSource::KeepOut}});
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
    const std::vector<int> cand = candidateModes(a.modes);
    ChannelFilterPlan fp;
    if (cand.empty()) {
        // No mode stated: the planner's own 30 dB. The tracker's stated residual may already
        // be under that (a band far from 0 Hz), in which case no filter is needed.
        const double lv = leak_rel_db;
        if (std::isfinite(lv) && static_cast<double>(channelizer::kMinForeignRejectionDb) + lv <= 0.0) {
            fp.ok = true;
        } else {
            fp = planChannelFilters(q);
        }
    } else {
        // The leak is a stated level: what the router's tracker (cutoff an eighth of the
        // distance to the nearest used subcarrier) leaves of it. A mode whose interference
        // limit that level already stays under needs no filter at all.
        const double level = leak_rel_db;
        for (size_t ci = 0; ci < cand.size(); ++ci) {
            ChannelFilterRequest qm = q;
            if (std::isfinite(level) &&
                linkModeRequiredEsN0DbByIndex(cand[ci]) + static_cast<double>(channelizer::kInterferenceMarginDb) + level <= 0.0) {
                fp = ChannelFilterPlan();
                fp.ok = true;
                break;
            }
            applyFloors(qm, floorsFor(cand[ci], level, true));
            fp = planChannelFilters(qm);
            if (fp.ok) {
                if (supported && cand[ci] != cand.front()) {
                    *supported = lowerMode(*supported, cand[ci]);
                    if (achieved_db) *achieved_db = -fp.rx_foreign_rejection_db;
                }
                break;
            }
            if (!a.cap_modes) break;
        }
    }
    if (fp.ok) return std::string();
    const double lv_now = leak_rel_db;
    return "Carrier " + std::to_string(i + 1) + "'s band lies on one side of 0 Hz, and its "
           "receive filter has to keep the pair's DC leak at 0 Hz out of it" +
           (std::isfinite(lv_now)
                ? fmt(" (the pair's DC tracker runs at %.3g Hz, set by the carrier on the pair nearest "
                      "0 Hz, and leaves the leak %.1f dB under the carrier, taking a drift of 30 %% at "
                      "0.2 Hz and %.0f dB of margin", pair_cutoff_hz, -lv_now, kIqDcMarginDb) +
                  (level_shift_db > 0.0
                       ? fmt(" and the %.1f dB the strongest carrier on the pair is above this one",
                             level_shift_db)
                       : std::string()) +
                  fmt("; the band's nearest subcarrier is %.0f Hz from 0 Hz)", iqNearestUsedHz(a))
                : std::string()) +
           ". " + fp.refusal;
}

} // anonymous

namespace {

// A receive pair key read as the two physical channels it names: `id` is the same for a key and
// its swap (the two channels in either order), `mirrored` is set for the order with the larger
// channel first. A route read in the swapped order sees every frequency negated (y = Q + jI is
// the conjugate of I + jQ, times j), so two carriers on swapped routes of one physical pair
// share one spectrum, each at the other's mirror. A key that does not name two different
// channels (a small test key, or equal channels) is its own pair, never mirrored.
struct PairView {
    int id = -1;
    bool mirrored = false;
};

PairView pairView(int key) {
    PairView v;
    if (key < 0) return v;
    v.id = key;
    const int ch = key / 65536, chq = key % 65536;
    if (ch > chq) {
        v.id = chq * 65536 + ch;
        v.mirrored = true;
    }
    return v;
}

// The physical I/Q pair of carrier i (-1 when it is not an I/Q carrier or has no key).
int physicalPairOf(const std::vector<CarrierPlan>& plans, const std::vector<int>& iq_pair, size_t i) {
    if (i >= plans.size() || i >= iq_pair.size() || plans[i].route != CarrierRoute::IQPair) return -1;
    return pairView(iq_pair[i]).id;
}

// Carrier j's plan seen in the frequency frame of carrier i: unchanged when the two read the
// pair in the same order, mirrored about 0 Hz (bands and center negated) when in opposite
// order. Only the position fields a neighbor check reads are mapped; the allocation is not.
CarrierPlan mirroredPlan(const CarrierPlan& p) {
    CarrierPlan m = p;
    m.center_hz = -p.center_hz;
    m.occupied_low_hz = -p.occupied_high_hz;
    m.occupied_high_hz = -p.occupied_low_hz;
    for (BandSegment& k : m.keep_out) k = {-k.f_high_hz, -k.f_low_hz};
    return m;
}

bool relativeMirror(const std::vector<CarrierPlan>& plans, const std::vector<int>& iq_pair,
                    size_t i, size_t j) {
    const int pi = physicalPairOf(plans, iq_pair, i);
    if (pi < 0 || pi != physicalPairOf(plans, iq_pair, j)) return false;
    return pairView(iq_pair[i]).mirrored != pairView(iq_pair[j]).mirrored;
}

// How far above carrier i the strongest carrier on its I/Q pair is, dB (0 when the levels
// are not stated or i is the strongest): the DC offset is a fixed amount at the converter,
// and the plan takes it at the level of the strongest carrier on the pair. The converter's
// two channels are one pair whichever order a route reads them in.
double dcLevelShiftDb(const std::vector<CarrierPlan>& plans, const std::vector<int>& iq_pair,
                      const std::vector<double>& level_db, size_t i) {
    if (i >= level_db.size() || !std::isfinite(level_db[i])) return 0.0;
    double top = level_db[i];
    const int pi = physicalPairOf(plans, iq_pair, i);
    for (size_t j = 0; j < plans.size() && j < level_db.size(); ++j) {
        const bool mate = j == i || (pi >= 0 && physicalPairOf(plans, iq_pair, j) == pi);
        if (mate && std::isfinite(level_db[j])) top = std::max(top, level_db[j]);
    }
    return top - level_db[i];
}

// What the neighbor and DC checks found for each carrier (filled when asked).
struct CapOut {
    std::vector<int> supported;           // lowest mode whose floor held; -1 = none limited yet
    std::vector<double> achieved_db;
    std::vector<std::string> limit;
    std::vector<double> tx_floor;          // each carrier's transmit image floor (joint plan)
};

std::string validateImpl(const std::vector<CarrierPlan>& plans, const std::vector<int>& iq_pair,
                         const std::vector<double>& level_db, CapOut* cap) {
    // The receive I/Q pair of carrier i, or -1 when it is not known (a real IF
    // carrier, or the caller gave none).
    // The receive pair is the two physical channels, in whichever order a route reads them.
    auto pairOf = [&](size_t i) { return physicalPairOf(plans, iq_pair, i); };
    // Carriers on two different known I/Q pairs share no filter and no frequency
    // frame: each pair is a baseband of its own around the tuned frequency.
    auto separatePairs = [&](size_t i, size_t j) {
        return pairOf(i) >= 0 && pairOf(j) >= 0 && pairOf(i) != pairOf(j);
    };
    // Two routes on one pair in opposite order see the same spectrum negated. Every comparison
    // between two carriers is made in the frame of the first of them: the other is taken as is
    // when both read the pair in one order, and mirrored about 0 Hz when not.
    std::vector<CarrierPlan> mirrored_plans;
    mirrored_plans.reserve(plans.size());
    for (const CarrierPlan& p : plans) mirrored_plans.push_back(mirroredPlan(p));
    auto seenFrom = [&](size_t frame, size_t x) -> const CarrierPlan& {
        return relativeMirror(plans, iq_pair, frame, x) ? mirrored_plans[x] : plans[x];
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
            const CarrierPlan& pj = seenFrom(i, j);
            const double rj = pj.cfo_acquisition_range_hz;
            const double lo_j = pj.occupied_low_hz - rj;
            const double hi_j = pj.occupied_high_hz + rj;
            if (lo_i < hi_j && lo_j < hi_i) {
                std::string msg = "Carriers " + std::to_string(i + 1) + " and " +
                       std::to_string(j + 1) + " overlap in frequency (" +
                       fmt("%.6g", lo_i) + " to " + fmt("%.6g", hi_i) + " Hz against " +
                       fmt("%.6g", lo_j) + " to " + fmt("%.6g", hi_j) + " Hz";
                if (ri > 0.0 || rj > 0.0)
                    msg += ", each band widened by its carrier-offset acquisition range of " +
                           fmt("%.6g", ri) + " and " + fmt("%.6g", rj) + " Hz";
                if (relativeMirror(plans, iq_pair, i, j))
                    msg += ", carrier " + std::to_string(j + 1) + " read in carrier " +
                           std::to_string(i + 1) + "'s frame: the two receive the same two channels "
                           "in opposite order, so one's frequencies are the other's negated";
                return msg + "); move one of them or reduce the range.";
            }
        }
    }
    // An I/Q carrier whose band lies on one side of 0 Hz must keep the pair's DC
    // leak out of its band.
    for (size_t i = 0; i < plans.size(); ++i) {
        int sup = -1;
        double ach = 0.0;
        const double pair_cut = iqPairTrackerCutoffHz(plans, iq_pair, i);
        const double shift = dcLevelShiftDb(plans, iq_pair, level_db, i);
        const std::string why = dcLeakProblem(plans[i], i, iqDcResidualAtCutoffRelDb(pair_cut) + shift,
                                              pair_cut, shift, &sup, &ach);
        if (!why.empty()) return why;
        if (cap && sup >= 0 && plans[i].cap_modes) {
            const int lower = lowerMode(cap->supported[i], sup);
            if (lower != cap->supported[i]) {
                cap->supported[i] = lower;
                cap->achieved_db[i] = ach;
                cap->limit[i] = "the pair's DC leak at 0 Hz";
            }
        }
    }
    // The receive filter of each carrier must keep its nearest neighbor out of
    // the band. Both directions are checked: carrier i against j and j against
    // i. Real IF carriers are all one channel. I/Q carriers are received
    // through one filter chain per pair, so only carriers known to be on one
    // pair are compared (each is mixed to its own center, as real IF is);
    // carriers on different pairs, or whose pair is not given, are not judged
    // here and the filter of a carrier alone on its pair has no neighbor.
    auto compared = [&](size_t i, size_t j) {
        if (plans[i].route != CarrierRoute::IQPair) return true;
        return pairOf(i) >= 0 && pairOf(i) == pairOf(j);
    };
    // What carrier i's receive filter owes beside a neighbor at a level: the neighbor's floors, and those
    // of every keep-out of its own plan and of its pair's DC leak, which the one filter meets as well.
    auto floorsBeside = [&](size_t i, int mode, double rel_db) {
        Floors f = floorsFor(mode, rel_db, false);
        std::optional<double> dc;
        if (plans[i].route == CarrierRoute::IQPair)
            dc = iqDcLeakRelDb(plans, iq_pair, level_db, i);
        f.keep = keepOutFloors(plans[i], mode, dc);
        return f;
    };
    // The neighbor's level against this carrier's, when both are given.
    auto relDb = [&](size_t from, size_t to) {
        return (from < level_db.size() && to < level_db.size())
                   ? level_db[from] - level_db[to] : 0.0;
    };
    // The I/Q imbalance image. A subcarrier at f has an image at -f at the pair's image
    // rejection below it. A carrier whose band contains 0 Hz puts its own image on itself;
    // two carriers on one pair whose bands mirror each other about 0 Hz put theirs on each
    // other, at the level difference of the two on top. Counted as one interferer per victim
    // (linear power), judged against the victim's highest mode below and added to the sum of
    // its neighbors. The pair's figure is the lowest stated by any carrier on it. The sources
    // and their power come from iqImageSourcePowerRel(), the one definition of the geometry.
    std::vector<double> img_lin(plans.size(), 0.0);
    std::vector<std::string> img_src(plans.size());
    for (size_t i = 0; i < plans.size(); ++i) {
        if (plans[i].route != CarrierRoute::IQPair) continue;
        const double irr = iqPairImageRejectionDb(plans, iq_pair, i);
        if (!(irr > 0.0)) continue;
        const double geom = iqImageSourcePowerRel(plans, iq_pair, level_db, i, &img_src[i]);
        img_lin[i] = geom * std::pow(10.0, -irr / 10.0);
    }
    for (size_t i = 0; i < plans.size(); ++i) {
        if (!(img_lin[i] > 0.0)) continue;
        const std::vector<int> cand = candidateModes(plans[i].modes);
        const size_t ncand = std::max<size_t>(cand.size(), 1);
        const double total_db = 10.0 * std::log10(img_lin[i]);
        for (size_t ci = 0; ci < ncand; ++ci) {
            const int mode = cand.empty() ? -1 : cand[ci];
            const double limit = mode < 0 ? static_cast<double>(channelizer::kMaxNeighborInterferenceDb)
                                          : requiredRejectionDb(mode, 0.0, false);
            if (total_db <= -limit) {
                if (ci > 0 && cap && plans[i].cap_modes) {
                    const int lower = lowerMode(cap->supported[i], mode);
                    if (lower != cap->supported[i]) {
                        cap->supported[i] = lower;
                        cap->limit[i] = "the I/Q image of " + img_src[i];
                        cap->achieved_db[i] = -total_db;
                    }
                }
                break;
            }
            if (ci + 1 == ncand || !plans[i].cap_modes) {
                return "Carrier " + std::to_string(i + 1) + "'s I/Q image from " + img_src[i] +
                       " lands in its band " + fmt("%.1f", -total_db) + " dB under it (the pair's image "
                       "rejection is " + fmt("%.1f", plans[i].iq_image_rejection_db) + " dB or the "
                       "lowest stated on the pair, and its carriers' stated levels count); at least " +
                       fmt("%.1f", limit) + " dB is needed" +
                       (mode >= 0 ? " for its highest mode" : "") + ". State a better image rejection "
                       "for the pair if the hardware reaches it, move the carriers so that their bands "
                       "do not mirror each other about 0 Hz, or give the carrier a lower mode.";
            }
        }
    }
    // The set is planned jointly: each carrier's transmit filter removes its interpolation image
    // by the most any receiver beside it, whose band the image reaches, needs of it (that
    // receiver's highest mode, at this carrier's level), plus the headroom. The engine builds the
    // transmit filter with the same floor (CarrierPlan::tx_image_floor_db).
    std::vector<double> tx_floor(plans.size(), 0.0);
    for (size_t j = 0; j < plans.size(); ++j) {
        for (size_t i = 0; i < plans.size(); ++i) {
            if (i == j || !compared(i, j) || plans[i].highest_mode < 0) continue;
            if (!txImageReaches(seenFrom(i, j), plans[i])) continue;
            tx_floor[j] = std::max(tx_floor[j], requiredRejectionDb(plans[i].highest_mode, relDb(j, i), false) +
                                                    static_cast<double>(channelizer::kTxImageHeadroomDb));
        }
    }
    if (cap) cap->tx_floor = tx_floor;
    // What carrier j is to a receiver i: its numerology and own filter floors, with the nearest
    // foreign band it has apart from i.
    // Everything is taken in the frame of carrier `fr` (a carrier read in the opposite order is
    // mirrored into it); `i` is the receiver and `j` the neighbor, either of them `fr` itself.
    auto nbInfoOf = [&](size_t fr, size_t i, size_t j, bool above) {
        NbInfo n;
        const CarrierPlan& b = seenFrom(fr, j);
        double at_b = 0.0, pass_b = 0.0;
        filterGeometry(b, &at_b, &pass_b);
        const double lo_b = b.occupied_low_hz - b.cfo_acquisition_range_hz;
        const double hi_b = b.occupied_high_hz + b.cfo_acquisition_range_hz;
        n.b = &b;
        n.center_from_edge = above ? (at_b - lo_b) : (hi_b - at_b);
        std::vector<ForeignBand> bands;
        for (size_t m = 0; m < plans.size(); ++m) {
            if (m == i || m == j || !compared(j, m)) continue;
            const CarrierPlan& pm = seenFrom(fr, m);
            bands.push_back({pm.occupied_low_hz - pm.cfo_acquisition_range_hz,
                             pm.occupied_high_hz + pm.cfo_acquisition_range_hz,
                             StopEdgeSource::Neighbor});
        }
        const NearestForeign nf = nearestForeignEdgeHz(at_b, bands);
        n.other_edge_hz = nf.source == StopEdgeSource::None ? 0.0 : nf.edge_hz;
        n.fb = floorsFor(b.highest_mode, std::nan(""), false);
        n.tx_floor = tx_floor[j];
        return n;
    };
    for (size_t i = 0; i < plans.size(); ++i) {
        std::vector<size_t> nbrs;      // the neighbors that were judged, for the sum below
        for (size_t j = 0; j < plans.size(); ++j) {
            if (i == j || !compared(i, j)) continue;
            nbrs.push_back(j);
            const CarrierPlan& a = plans[i];
            const CarrierPlan& b = seenFrom(i, j);
            double at = 0.0, pass_unused = 0.0;
            filterGeometry(a, &at, &pass_unused);
            const double lo_b = b.occupied_low_hz - b.cfo_acquisition_range_hz;
            const double hi_b = b.occupied_high_hz + b.cfo_acquisition_range_hz;
            const double lo_a = a.occupied_low_hz - a.cfo_acquisition_range_hz;
            const double hi_a = a.occupied_high_hz + a.cfo_acquisition_range_hz;
            // Every neighbor is judged, not only the nearest on each side: a farther one can be
            // louder or wider. The pair rule below is per neighbor; the sum over all of them
            // follows the loop.
            const bool above = lo_b >= hi_a;
            const double edge = above ? (lo_b - at) : (at - hi_b);
            const double gap = above ? (lo_b - hi_a) : (lo_a - hi_b);
            // The widened bands do not overlap (checked above), so gap >= 0.
            const NbInfo nbi = nbInfoOf(i, i, j, above);
            // The highest mode first; for a carrier that may be capped, the next lower
            // mode (one per distinct required Es/N0) until the gap is enough.
            const std::vector<int> cand = candidateModes(a.modes);
            NeighborNeed need;
            bool met_top = true;
            if (cand.empty()) {
                need = neighborNeed(a, edge - gap, gap, above, hi_b - lo_b, floorsBeside(i, -1, 0.0), &nbi);
            } else {
                for (size_t ci = 0; ci < cand.size(); ++ci) {
                    need = neighborNeed(a, edge - gap, gap, above, hi_b - lo_b,
                                        floorsBeside(i, cand[ci], relDb(j, i)), &nbi);
                    if (need.ok) {
                        if (ci > 0 && cap && a.cap_modes) {
                            const int lower = lowerMode(cap->supported[i], cand[ci]);
                            if (lower != cap->supported[i]) {
                                cap->supported[i] = lower;
                                cap->limit[i] = "its neighbor";
                                // the rejection the filter reaches at this gap
                                double at2 = 0.0, pass2 = 0.0;
                                filterGeometry(a, &at2, &pass2);
                                ChannelFilterRequest qa;
                                qa.device_rate_hz = a.device_rate;
                                qa.ofdm_rate_hz = a.ofdm.sample_rate;
                                qa.center_hz = at2;
                                qa.complex_input = a.route == CarrierRoute::IQPair;
                                qa.pass_edge_hz = pass2;
                                qa.acquisition_range_hz = a.cfo_acquisition_range_hz;
                                qa.foreign_edge_hz = edge;
                                qa.foreign_source = StopEdgeSource::Neighbor;
                                qa.cp_samples = a.ofdm.cpLength();
                                qa.subcarrier_spacing_hz = a.spacing_hz;
                                qa.foreign_symbol_s = carrierSymbolSeconds(b);
                                applyFloors(qa, floorsBeside(i, cand[ci], relDb(j, i)));
                                const ChannelFilterPlan fa = planChannelFilters(qa);
                                cap->achieved_db[i] = fa.ok ? -fa.rx_foreign_rejection_db : 0.0;
                            }
                        }
                        break;
                    }
                    met_top = false;
                    if (!a.cap_modes) break;
                }
            }
            (void)met_top;
            if (need.ok) continue;
            size_t rx = i;
            // The neighbor's own receive filter has to bridge the same gap, and
            // the gap this sentence names must work for both, or the user moves
            // a carrier to the named gap and is refused again.
            double at_b = 0.0;
            filterGeometry(b, &at_b, &pass_unused);
            const double edge_b = above ? (at_b - hi_a) : (lo_a - at_b);
            const NbInfo nbi_back = nbInfoOf(i, j, i, !above);
            const NeighborNeed back = neighborNeed(b, edge_b - gap, gap, !above, hi_a - lo_a,
                floorsFor(b.highest_mode, relDb(i, j), false), &nbi_back);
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
            // A transmit filter whose length was set by hand is judged as built: when its image
            // is what the neighbor's receiver refuses, the length is the cause to name.
            const size_t tx_owner = rx == i ? j : i;
            const std::string forced_note =
                (plans[tx_owner].forced_tx_taps > 0 &&
                 (need.image_limited || need.reason.find("interpolation image") != std::string::npos))
                    ? " Carrier " + std::to_string(tx_owner + 1) + "'s transmit filter length is set by hand to " +
                          std::to_string(plans[tx_owner].forced_tx_taps) + " taps, which leaves too much of its "
                          "image in the neighbor's band; set the length to automatic, make it longer, or "
                          "move the carriers apart."
                    : std::string();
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
                return msg + forced_note;
            }
            return "Carrier " + std::to_string(rx + 1) + ": " + need.reason + forced_note;
        }
        // Every neighbor passed on its own; what they leave in the band adds up. The budget
        // (0.1 dB of the mode's 1 % point) is for all of them together, at their stated levels.
        if (nbrs.size() >= 2) {
            const CarrierPlan& a = plans[i];
            double at = 0.0, pass = 0.0;
            filterGeometry(a, &at, &pass);
            const double lo_a = a.occupied_low_hz - a.cfo_acquisition_range_hz;
            const double hi_a = a.occupied_high_hz + a.cfo_acquisition_range_hz;
            struct Nb { size_t j; bool above; double edge, rel; };
            std::vector<Nb> v;
            size_t nearest = 0;
            for (size_t j : nbrs) {
                const CarrierPlan& pj = seenFrom(i, j);
                const double lo_b = pj.occupied_low_hz - pj.cfo_acquisition_range_hz;
                const double hi_b = pj.occupied_high_hz + pj.cfo_acquisition_range_hz;
                const bool above = lo_b >= hi_a;
                Nb n{j, above, above ? (lo_b - at) : (at - hi_b), relDb(j, i)};
                if (!v.empty() && n.edge < v[nearest].edge) nearest = v.size();
                v.push_back(n);
            }
            (void)lo_a;
            const std::vector<int> cand = candidateModes(a.modes);
            size_t start = 0;
            if (!cand.empty() && cap && cap->supported[i] >= 0) {
                const double have = linkModeRequiredEsN0DbByIndex(cap->supported[i]);
                while (start + 1 < cand.size() && linkModeRequiredEsN0DbByIndex(cand[start]) > have + 1e-9) ++start;
            }
            const size_t ncand = std::max<size_t>(cand.size(), 1);
            for (size_t ci = start; ci < ncand; ++ci) {
                const int mode = cand.empty() ? -1 : cand[ci];
                ChannelFilterRequest q;
                q.device_rate_hz = a.device_rate;
                q.ofdm_rate_hz = a.ofdm.sample_rate;
                q.center_hz = at;
                q.complex_input = a.route == CarrierRoute::IQPair;
                q.pass_edge_hz = pass;
                q.acquisition_range_hz = a.cfo_acquisition_range_hz;
                q.cp_samples = a.ofdm.cpLength();
                q.subcarrier_spacing_hz = a.spacing_hz;
                q.foreign_symbol_s = carrierSymbolSeconds(seenFrom(i, v[nearest].j));
                q.foreign_edge_hz = v[nearest].edge;
                q.foreign_source = StopEdgeSource::Neighbor;
                applyFloors(q, floorsBeside(i, mode, v[nearest].rel));
                const ChannelFilterPlan fp = planChannelFilters(q);
                if (!fp.ok) break;                       // the pair rule already spoke for this filter
                double sum = 0.0;
                for (const Nb& n : v) {
                    const CarrierPlan& pn = seenFrom(i, n.j);
                    const NeighborTx t = makeNeighborTx(nbInfoOf(i, i, n.j, n.above), at, n.above, n.edge,
                                                        n.above ? (pn.occupied_low_hz - pn.cfo_acquisition_range_hz - hi_a)
                                                                : (lo_a - (pn.occupied_high_hz + pn.cfo_acquisition_range_hz)));
                    const NeighborLeakage l = neighborLeakage(q, fp, n.edge, a.spacing_hz, t);
                    if (!l.ok) continue;
                    ChannelFilterRequest qn = q;
                    qn.foreign_edge_hz = n.edge;
                    qn.foreign_symbol_s = carrierSymbolSeconds(pn);
                    sum += std::pow(10.0, n.rel / 10.0) * (rxLeftoverLin(qn, fp.rx_narrow) + l.image_lin + l.direct_lin);
                }
                sum += img_lin[i];
                const double limit = mode < 0 ? static_cast<double>(channelizer::kMaxNeighborInterferenceDb)
                                              : requiredRejectionDb(mode, 0.0, false);
                const double total_db = sum > 0.0 ? 10.0 * std::log10(sum) : -200.0;
                if (total_db <= -limit) {
                    if (ci > start && cap && a.cap_modes) {
                        const int lower = lowerMode(cap->supported[i], mode);
                        if (lower != cap->supported[i]) {
                            cap->supported[i] = lower;
                            cap->limit[i] = "its neighbors together";
                            cap->achieved_db[i] = -total_db;
                        }
                    }
                    break;
                }
                if (ci + 1 == ncand || !(cap && a.cap_modes)) {
                    return "Carrier " + std::to_string(i + 1) + " has " + std::to_string(v.size()) +
                           " neighbors, and together they put " + fmt("%.1f", -total_db) +
                           " dB under it into its band (each is fine alone); at least " +
                           fmt("%.1f", limit) + " dB is needed. Move one of them farther away, or give "
                           "the carriers a longer cyclic prefix.";
                }
            }
        }
    }
    return std::string();
}

} // anonymous

std::string validateCarriers(const std::vector<CarrierPlan>& plans,
                             const std::vector<int>& iq_pair,
                             const std::vector<double>& level_db) {
    return validateImpl(plans, iq_pair, level_db, nullptr);
}

std::string validateCarriersCapped(std::vector<CarrierPlan>& plans,
                                   const std::vector<int>& iq_pair,
                                   const std::vector<double>& level_db) {
    CapOut cap;
    cap.supported.assign(plans.size(), -1);
    cap.achieved_db.assign(plans.size(), 0.0);
    cap.limit.assign(plans.size(), std::string());
    const std::string why = validateImpl(plans, iq_pair, level_db, &cap);
    if (!why.empty()) return why;
    for (size_t i = 0; i < plans.size() && i < cap.tx_floor.size(); ++i) plans[i].tx_image_floor_db = cap.tx_floor[i];
    for (size_t i = 0; i < plans.size(); ++i) {
        CarrierPlan& p = plans[i];
        if (p.highest_mode < 0) continue;
        // The keep-out limit derivePlan set is kept when it is the lower one.
        const int own = p.max_mode_supported;
        const int low = lowerMode(own, cap.supported[i]);
        if (cap.supported[i] >= 0 && low == cap.supported[i] && low != own) {
            p.max_mode_supported = low;
            p.achieved_rejection_db = cap.achieved_db[i];
            p.limit_description = cap.limit[i];
        }
    }
    return std::string();
}

double iqDcTrackerCutoffHz(const CarrierPlan& plan) {
    if (!plan.ok || plan.route != CarrierRoute::IQPair) return 0.0;
    return iqDcTrackerCutoffHz(iqNearestUsedHz(plan));
}

double iqPairImageRejectionDb(const std::vector<CarrierPlan>& plans, const std::vector<int>& iq_pair,
                               size_t i) {
    if (i >= plans.size() || plans[i].route != CarrierRoute::IQPair) return 0.0;
    double irr = plans[i].iq_image_rejection_db;
    const int pi = physicalPairOf(plans, iq_pair, i);
    for (size_t j = 0; j < plans.size(); ++j)
        if (j != i && pi >= 0 && physicalPairOf(plans, iq_pair, j) == pi)
            irr = std::min(irr, plans[j].iq_image_rejection_db);
    return irr > 0.0 ? irr : 0.0;
}

double iqImageSourcePowerRel(const std::vector<CarrierPlan>& plans, const std::vector<int>& iq_pair,
                             const std::vector<double>& level_db, size_t i, std::string* sources) {
    if (sources) sources->clear();
    if (i >= plans.size() || plans[i].route != CarrierRoute::IQPair) return 0.0;
    const CarrierPlan& p = plans[i];
    const int pi = physicalPairOf(plans, iq_pair, i);
    double lin = 0.0;
    std::string src;
    if (p.occupied_low_hz < 0.0 && p.occupied_high_hz > 0.0) {
        lin += 1.0;
        src = "its own band across 0 Hz";
    }
    const double lo = p.occupied_low_hz - p.cfo_acquisition_range_hz;
    const double hi = p.occupied_high_hz + p.cfo_acquisition_range_hz;
    for (size_t j = 0; j < plans.size(); ++j) {
        if (j == i || pi < 0 || physicalPairOf(plans, iq_pair, j) != pi || !plans[j].ok) continue;
        // Carrier j's band in carrier i's frame, then its mirror: a subcarrier at f has its
        // image at -f in the frame of whichever route reads the pair, so the geometry is the
        // same in every frame once the bands are in one.
        const bool flip = relativeMirror(plans, iq_pair, i, j);
        const double jlo = flip ? -plans[j].occupied_high_hz : plans[j].occupied_low_hz;
        const double jhi = flip ? -plans[j].occupied_low_hz : plans[j].occupied_high_hz;
        if (-jhi < hi && -jlo > lo) {
            const double rel = (i < level_db.size() && j < level_db.size()) ? level_db[j] - level_db[i] : 0.0;
            lin += std::pow(10.0, rel / 10.0);
            src += std::string(src.empty() ? "" : " and ") + "the mirror of carrier " + std::to_string(j + 1);
        }
    }
    if (sources) *sources = src;
    return lin;
}

double iqPairTrackerCutoffHz(const std::vector<CarrierPlan>& plans, const std::vector<int>& iq_pair,
                             size_t i) {
    if (i >= plans.size()) return 0.0;
    std::vector<double> asked;
    for (size_t j = 0; j < plans.size(); ++j) {
        const bool mate = j == i || (i < iq_pair.size() && j < iq_pair.size() && iq_pair[i] >= 0 &&
                                     iq_pair[j] == iq_pair[i]);
        if (mate) asked.push_back(iqDcTrackerCutoffHz(plans[j]));
    }
    return iqPairDcCutoffHz(asked, 0.0);
}

double iqDcLeakRelDb(const std::vector<CarrierPlan>& plans, const std::vector<int>& iq_pair,
                     const std::vector<double>& level_db, size_t i) {
    const double fc = iqPairTrackerCutoffHz(plans, iq_pair, i);
    if (!(fc > 0.0)) return std::nan("");
    return iqDcResidualAtCutoffRelDb(fc) + dcLevelShiftDb(plans, iq_pair, level_db, i);
}

namespace {
// The worst of the measured runs at each second (see iqBalanceReachTable()).
constexpr IqBalancePoint kBalanceMeasuredWorst[] = {
    {2.0, 38.0}, {5.0, 43.8}, {10.0, 49.8}, {20.0, 50.0}, {30.0, 48.8},
    {60.0, 55.2}, {120.0, 58.7}, {240.0, 55.2}};
constexpr size_t kBalanceMeasuredN = sizeof(kBalanceMeasuredWorst) / sizeof(kBalanceMeasuredWorst[0]);
// The range of what a band-varying imbalance left the estimate at, however long it ran.
constexpr double kBalanceVaryingLowDb  = 37.9;
constexpr double kBalanceVaryingHighDb = 49.6;
} // anonymous

std::vector<IqBalancePoint> iqBalanceReachTable() {
    std::vector<IqBalancePoint> t(kBalanceMeasuredN);
    double later = kBalanceMeasuredWorst[kBalanceMeasuredN - 1].db;
    for (size_t k = kBalanceMeasuredN; k-- > 0;) {
        later = std::min(later, kBalanceMeasuredWorst[k].db);
        t[k] = {kBalanceMeasuredWorst[k].seconds, later};
    }
    return t;
}

double iqBalanceReachedDb(double seconds) {
    const std::vector<IqBalancePoint> t = iqBalanceReachTable();
    double db = 0.0;
    for (const IqBalancePoint& p : t)
        if (seconds >= p.seconds) db = p.db;
    return db;
}

double iqBalanceSettleSeconds(double required_db) {
    const std::vector<IqBalancePoint> t = iqBalanceReachTable();
    if (!(required_db > t.front().db)) return 0.0;
    for (const IqBalancePoint& p : t)
        if (p.db >= required_db) return p.seconds;
    return -1.0;
}

std::vector<std::string> iqBalanceStartNotices(const std::vector<CarrierPlan>& plans,
                                               const std::vector<int>& pair,
                                               const std::vector<double>& level_db) {
    std::vector<std::string> out(plans.size());
    for (size_t i = 0; i < plans.size(); ++i) {
        const CarrierPlan& p = plans[i];
        if (!p.ok || p.route != CarrierRoute::IQPair || physicalPairOf(plans, pair, i) < 0) continue;
        if (p.cap_modes || p.highest_mode < 0) continue;   // adaptive: starts low
        std::string src;
        const double geom = iqImageSourcePowerRel(plans, pair, level_db, i, &src);
        if (!(geom > 0.0)) continue;
        const double need = requiredRejectionDb(p.highest_mode, 0.0, false) + 10.0 * std::log10(geom);
        const double secs = iqBalanceSettleSeconds(need);
        if (secs == 0.0) continue;
        std::string t = "Carrier " + std::to_string(i + 1) + "'s I/Q image from " + src + " has to be " +
                        fmt("%.1f", need) + " dB down for its highest mode. If the imbalance is the same "
                        "across the band, the router's balance estimate reaches that ";
        if (secs < 0.0)
            t += "only after more than four minutes of signal, if at all";
        else
            t += fmt("only after about %.0f", secs) + " seconds of signal";
        t += ", and frames sent before then can be lost. If the imbalance changes across the band, the "
             "estimate may never reach it: in the cases measured it stopped at " +
             fmt("%.1f", kBalanceVaryingLowDb) + " to " + fmt("%.1f", kBalanceVaryingHighDb) + " dB.";
        out[i] = t;
    }
    return out;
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

} // namespace gw
