/**
 * @file band_plan_test.cpp
 * @brief derivePlan() / validateCarriers(): Hz-described carriers to OFDM
 *        numerology, the refusals, and that every accepted plan builds a
 *        modulator, a demodulator and an allocation that agree with it.
 */
#include "band_plan.hpp"
#include "routing.hpp"
#include "channelizer.hpp"
#include "ofdm.hpp"
#include "snr_calculator.hpp"
#include "link_modes.hpp"
#include "carrier_link.hpp"
#include "types.hpp"
#include "config_json.hpp"
#include "keep_out_cases.hpp"

#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <exception>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_fail = 0;

std::string fmtOne(double v) {
    char b[32];
    std::snprintf(b, sizeof(b), "%.1f", v);
    return b;
}

void check(bool ok, const char* what, double v = 0.0) {
    if (!ok) {
        std::printf("  [FAIL] %s  (value=%.6g)\n", what, v);
        ++g_fail;
    }
}

CarrierSpec makeSpec(double lo, double hi, double spacing, double cp,
                     CarrierRoute route = CarrierRoute::RealIF) {
    CarrierSpec s;
    s.segments.push_back({lo, hi});
    s.subcarrier_spacing_hz = spacing;
    s.cp_duration_s = cp;
    s.route = route;
    return s;
}

// Checks every accepted plan has to pass: constructible modem parts, an
// allocation that matches the plan's counts, and every active carrier inside
// a segment.
void checkAccepted(const char* name, const CarrierPlan& p, const CarrierSpec& spec) {
    std::printf("  %s: M=%u rate=%.6g fft=%u cp=%u spacing=%.6g active=%zu data=%zu "
                "pilots=%zu comb=%zu\n",
                name, p.decimation, p.ofdm_rate_hz, p.ofdm.fft_size, p.ofdm.cp_samples,
                p.spacing_hz, p.active_carriers, p.data_carriers, p.pilot_carriers,
                p.comb_tones);
    check(p.ok, "plan ok");
    if (!p.ok) {
        std::printf("    refusal: %s\n", p.refusal.c_str());
        return;
    }
    check(p.refusal.empty(), "no refusal text on an accepted plan");
    check(p.active_carriers == p.data_carriers + p.pilot_carriers, "active = data + pilots");
    try {
        OFDMModulator mod(p.ofdm);
        OFDMDemodulator demod(p.ofdm);
        const SubcarrierAllocation a = computeAllocation(p.ofdm);
        check(a.dataCount() == p.data_carriers, "allocation data count", double(a.dataCount()));
        check(a.pilotCount() == p.pilot_carriers, "allocation pilot count",
              double(a.pilotCount()));
    } catch (const std::exception& e) {
        std::printf("    exception: %s\n", e.what());
        check(false, "modulator, demodulator and allocation construct");
    }
    size_t seen = 0;
    for (const CarrierRun& r : activeCarrierRuns(p.ofdm)) {
        for (size_t j = 0; j < r.count; ++j) {
            const int k = r.first_freq + static_cast<int>(j);
            const double f = p.center_hz + k * p.spacing_hz;
            bool inside = false;
            for (const BandSegment& s : spec.segments)
                if (f - 0.5 * p.spacing_hz >= s.f_low_hz - 1e-6 &&
                    f + 0.5 * p.spacing_hz <= s.f_high_hz + 1e-6) inside = true;
            check(inside, "active carrier lies inside a segment", f);
            ++seen;
        }
    }
    check(seen == p.active_carriers, "run walk covers every active carrier", double(seen));
}

// The refusal must be the expected one: a case that starts being refused by
// an earlier rule fails here instead of passing for the wrong reason.
void checkRefused(const char* name, uint32_t dev, const CarrierSpec& spec,
                  const char* keyword) {
    const CarrierPlan p = derivePlan(dev, spec);
    std::printf("  refusal %s: %s\n", name, p.refusal.c_str());
    check(!p.ok, name);
    check(!p.refusal.empty(), "refusal has a reason");
    if (p.refusal.find(keyword) == std::string::npos) {
        std::printf("  [FAIL] %s: refusal does not contain \"%s\"\n", name, keyword);
        ++g_fail;
    }
}

bool hasNote(const CarrierPlan& p, const char* keyword) {
    for (const std::string& n : p.notes)
        if (n.find(keyword) != std::string::npos) return true;
    return false;
}

// Ten runs of 6 carriers every 24 bins at 93.75 Hz (I/Q, 48 kHz, FFT 512),
// none at index 0.
CarrierSpec tenNarrowSegments() {
    CarrierSpec s;
    s.subcarrier_spacing_hz = 93.75;
    s.cp_duration_s = 0.001;
    s.route = CarrierRoute::IQPair;
    for (int i = 0; i < 10; ++i) {
        const int k = -118 + 24 * i;
        s.segments.push_back({(k - 0.5) * 93.75, (k + 5.5) * 93.75});
    }
    return s;
}

// A fixed pseudo-random family of plans of all kinds: real and I/Q, one and two
// segments, narrow to wide, at the common device rates.
struct SweepPlan { uint32_t dev; CarrierSpec spec; };
std::vector<SweepPlan> sweepPlans(size_t n) {
    uint32_t x = 2463534242u;
    auto pick = [&](auto const& a) {
        x ^= x << 13; x ^= x >> 17; x ^= x << 5;
        return a[x % (sizeof(a) / sizeof(a[0]))];
    };
    const uint32_t rates[] = {44100, 48000, 48000, 96000, 192000, 192000};
    const double spacings[] = {11.71875, 23.4375, 46.875, 46.875, 93.75, 93.75, 187.5, 187.5,
                               375.0, 750.0, 1500.0};
    const double widths[] = {400, 700, 1000, 1500, 2000, 2500, 3000, 3500, 4500, 6000, 7500,
                             9000, 12000, 18000, 30000, 60000};
    const double cps[] = {0.0005, 0.001, 0.0025, 0.004, 0.008};
    const size_t pilots[] = {2, 4, 8, 8, 8, 16};
    const double where[] = {0.1, 0.3, 0.5, 0.7};
    const int shape[] = {0, 0, 0, 1, 2, 3};   // real, notched, I/Q around 0 Hz, I/Q one side
    std::vector<SweepPlan> out;
    while (out.size() < n) {
        SweepPlan p;
        p.dev = pick(rates);
        CarrierSpec& s = p.spec;
        s.subcarrier_spacing_hz = pick(spacings);
        s.cp_duration_s = pick(cps);
        s.pilot_spacing = static_cast<uint8_t>(pick(pilots));
        const double w = pick(widths);
        const double at = pick(where);
        const int kind = pick(shape);
        const double half = 0.5 * p.dev;
        if (w > 0.8 * half) continue;
        const double lo = 500.0 + at * (half - w - 1000.0);
        if (kind == 0) s.segments.push_back({lo, lo + w});
        if (kind == 1) { s.segments.push_back({lo, lo + 0.4 * w}); s.segments.push_back({lo + 0.6 * w, lo + w}); }
        if (kind >= 2) s.route = CarrierRoute::IQPair;
        if (kind == 2) s.segments.push_back({-0.5 * w, 0.5 * w});
        if (kind == 3) s.segments.push_back({lo, lo + w});
        out.push_back(p);
    }
    return out;
}

// Empty when makeCarrierLinkConfig builds a link on `o` with some mode of the
// table; otherwise what it says for the first. This builds, it does not ask
// carrierLinkProblem().
std::string builderRefusal(const OFDMParams& o) {
    std::string first;
    for (unsigned m = 0; m < 256; ++m) {
        if (!linkMode(static_cast<uint8_t>(m))) continue;
        try {
            (void)makeCarrierLinkConfig(o, CarrierModes{{static_cast<uint8_t>(m)}});
            return std::string();
        } catch (const std::invalid_argument& e) {
            if (first.empty()) first = e.what();
        }
    }
    return first;
}

} // namespace

int main(int argc, char** argv) {
    // No argument runs every section; one argument runs that section alone
    // (tests/CMakeLists.txt gives each its own entry).
    const std::string only = argc > 1 ? argv[1] : "";
    bool known = only.empty();
    const auto section = [&](const char* name) {
        const bool run = only.empty() || only == name;
        if (run && !only.empty()) known = true;
        return run;
    };

    if (section("plans")) {
    // ---- 1. SCA slot, 192 kHz device ------------------------------------
    // Segment 63250..70750 Hz, spacing 93.75, CP 2.5 ms.
    // Center = 67000. Edge = 3750 Hz, so the OFDM rate must be >= 9375 Hz.
    // M=20 (9.6 kHz) is admissible but gives FFT 128 at 75 Hz, a 20 % spacing
    // error; M=16 gives 12000 / 128 = 93.75 exactly, the largest M that does,
    // so M=16. cp = round(0.0025 * 12000) = 30.
    // Carrier k sits at 67000 + 93.75 k and is active when k*93.75 +- 46.875
    // is inside +-3750: |k| <= 39 (k=39: 3656.25 + 46.875 = 3703.125 <= 3750;
    // k=40 would reach 3796.875). That is 79 carriers, -39..39, one run; the
    // design text says 80, which is the span 7500 / 93.75 and ignores that a
    // carrier must sit on index 0. The split at 0 gives -39..-1 (39) and
    // 0..39 (40). Pilots: run of 39 at offsets 0,8,16,24,32 and 38 = 6; run
    // of 40 at 0,8,16,24,32 and 39 = 6; 12 in all, data 67.
    {
        CarrierSpec s = makeSpec(63250, 70750, 93.75, 0.0025);
        const CarrierPlan p = derivePlan(192000, s);
        checkAccepted("sca", p, s);
        check(p.decimation == 16, "sca M", p.decimation);
        check(p.ofdm_rate_hz == 12000.0, "sca ofdm rate", p.ofdm_rate_hz);
        check(p.ofdm.fft_size == 128, "sca fft", p.ofdm.fft_size);
        check(p.ofdm.cp_samples == 30, "sca cp", p.ofdm.cp_samples);
        check(p.ofdm.sample_rate == 12000, "sca params sample rate", p.ofdm.sample_rate);
        check(p.center_hz == 67000.0, "sca center", p.center_hz);
        check(p.spacing_hz == 93.75, "sca spacing", p.spacing_hz);
        check(p.active_carriers == 79, "sca active", double(p.active_carriers));
        check(p.pilot_carriers == 12, "sca pilots", double(p.pilot_carriers));
        check(p.data_carriers == 67, "sca data", double(p.data_carriers));
        check(p.ofdm.explicit_runs.size() == 1 &&
              p.ofdm.explicit_runs[0].first_freq == -39 &&
              p.ofdm.explicit_runs[0].count == 79, "sca run list (one run, -39, 79)");
        const std::vector<CarrierRun> split = activeCarrierRuns(p.ofdm);
        check(split.size() == 2 && split[0].first_freq == -39 && split[0].count == 39 &&
              split[1].first_freq == 0 && split[1].count == 40, "sca split runs");
        check(std::fabs(p.occupied_low_hz - 63296.875) < 1e-6, "sca occupied low",
              p.occupied_low_hz);
        check(std::fabs(p.occupied_high_hz - 70703.125) < 1e-6, "sca occupied high",
              p.occupied_high_hz);
        // Comb: multiples of 4 in -39..39 are -36..36, 19 of them.
        check(p.comb_tones == 19, "sca comb tones", double(p.comb_tones));
        check(p.notes.empty(), "sca has no notes");
    }

    // ---- 2. Notched: two segments, one frame stream ---------------------
    // Test values only (61.5 to 72.5 and 84.5 to 95.5 kHz; 97.5 kHz as first
    // proposed is above the 96 kHz Nyquist limit of a 192 kHz device).
    // Center = 78500, edge 17000 Hz so rate >= 42.5 kHz: M=4 (48 kHz) gives
    // FFT 512 at exactly 93.75; M=2 does too but M=4 is larger. Segment 1
    // holds k = -180..-65 (116: k=-181 would start at 61484 Hz, k=-64 would
    // end at 72547 Hz), segment 2 k = 65..180 (116); index 0 sits in the gap.
    // Pilots per run: offsets 0,8,..,112 (15) plus 115 = 16, so 32 pilots,
    // 200 data.
    {
        CarrierSpec s = makeSpec(61500, 72500, 93.75, 0.0025);
        s.segments.push_back({84500, 95500});
        const CarrierPlan p = derivePlan(192000, s);
        checkAccepted("notched", p, s);
        check(p.decimation == 4, "notched M", p.decimation);
        check(p.ofdm.fft_size == 512, "notched fft", p.ofdm.fft_size);
        check(p.ofdm.explicit_runs.size() == 2, "notched two runs",
              double(p.ofdm.explicit_runs.size()));
        if (p.ofdm.explicit_runs.size() == 2) {
            const CarrierRun& a = p.ofdm.explicit_runs[0];
            const CarrierRun& b = p.ofdm.explicit_runs[1];
            check(a.first_freq == -180 && a.count == 116, "notched run 1");
            check(b.first_freq == 65 && b.count == 116, "notched run 2");
            check(a.first_freq + int(a.count) < b.first_freq, "notched gap between runs");
        }
        check(activeCarrierRuns(p.ofdm).size() == 2, "notched still two runs after split");
        check(p.active_carriers == 232, "notched active", double(p.active_carriers));
        check(p.pilot_carriers == 32, "notched pilots", double(p.pilot_carriers));
        check(p.data_carriers == 200, "notched data", double(p.data_carriers));
        try {
            const SubcarrierAllocation a = computeAllocation(p.ofdm);
            check(a.dataCount() == 200 && a.pilotCount() == 32, "notched allocation counts");
        } catch (const std::exception& e) {
            std::printf("    exception: %s\n", e.what());
            check(false, "notched computeAllocation");
        }
    }

    // ---- 3. I/Q pair, 48 kHz, -9..+9 kHz ---------------------------------
    // M=2 (OFDM rate 24 kHz, FFT 256; was M=1, FFT 512: a straddling band is decimated now,
    // same spacing, half the FFT cost, same loopback EVM) at 93.75 Hz. Carriers |k| <= 95 (95*93.75 + 46.875 = 8953.1
    // <= 9000), index 0 inactive: runs -95..-1 and 1..95, 190 active.
    // Pilots 13 per run (0,8,..,88 and 94), 26; data 164.
    {
        CarrierSpec s = makeSpec(-9000, 9000, 93.75, 0.001, CarrierRoute::IQPair);
        const CarrierPlan p = derivePlan(48000, s);
        checkAccepted("iq", p, s);
        check(p.decimation == 2, "iq M", p.decimation);
        check(p.center_hz == 0.0, "iq center");
        check(p.ofdm.fft_size == 256, "iq fft", p.ofdm.fft_size);
        check(p.ofdm.explicit_runs.size() == 2, "iq two runs",
              double(p.ofdm.explicit_runs.size()));
        if (p.ofdm.explicit_runs.size() == 2) {
            check(p.ofdm.explicit_runs[0].first_freq == -95 &&
                  p.ofdm.explicit_runs[0].count == 95, "iq run 1");
            check(p.ofdm.explicit_runs[1].first_freq == 1 &&
                  p.ofdm.explicit_runs[1].count == 95, "iq run 2");
        }
        check(p.active_carriers == 190, "iq active", double(p.active_carriers));
        check(p.data_carriers == 164, "iq data", double(p.data_carriers));
    }

    // ---- 4. Low IF, 48 kHz, 500..6500 Hz, 46.875 Hz ----------------------
    // Center 3500, edge 3000 so rate >= 7500. M=6 and 5 are admissible but
    // give 33 % and 20 % spacing error; M=4 gives 12000 / 256 = 46.875. k
    // with |k|*46.875 + 23.4375 <= 3000: |k| <= 63, 127 active (63 + 64
    // after the split at 0).
    {
        CarrierSpec s = makeSpec(500, 6500, 46.875, 0.0025);
        const CarrierPlan p = derivePlan(48000, s);
        checkAccepted("lowif", p, s);
        check(p.decimation == 4, "lowif M", p.decimation);
        check(p.ofdm.fft_size == 256, "lowif fft", p.ofdm.fft_size);
        check(p.ofdm.cp_samples == 30, "lowif cp", p.ofdm.cp_samples);
        check(p.active_carriers == 127, "lowif active", double(p.active_carriers));
    }

    // ---- 5. SSB-like with acquisition range ------------------------------
    // 400..2700 Hz, center 1550, edge 1150. With +-300 Hz the edge is 1450
    // so rate >= 3625; M=12 (4000) gives FFT 128 at exactly 31.25. Without the
    // range the same plan also lands on M=12 (rate >= 2875 admits M=16, but
    // 3000 / 31.25 is not a power of two), so a +-1000 Hz range is used to
    // show the widening: edge 2150, rate >= 5375, M=6 (8000, FFT 256, 31.25).
    // Carriers |k| <= 36 (36*31.25 + 15.625 = 1140.6 <= 1150): 73 active;
    // multiples of 4 in -36..36 are 19 comb tones.
    {
        CarrierSpec s = makeSpec(400, 2700, 31.25, 0.005);
        s.cfo_acquisition_range_hz = 300;
        const CarrierPlan p = derivePlan(48000, s);
        checkAccepted("ssb", p, s);
        check(p.decimation == 12, "ssb M", p.decimation);
        check(p.ofdm.fft_size == 128, "ssb fft", p.ofdm.fft_size);
        check(p.active_carriers == 73, "ssb active", double(p.active_carriers));
        check(p.comb_tones == 19, "ssb comb tones", double(p.comb_tones));
        check(0.4 * p.ofdm_rate_hz >= 1150.0 + 300.0, "ssb rate covers edge + range");

        CarrierSpec s0 = s;
        s0.cfo_acquisition_range_hz = 0;
        const CarrierPlan p0 = derivePlan(48000, s0);
        checkAccepted("ssb no range", p0, s0);
        // Image gap 2 * (400 - 300) Hz = 6.4 spacings: noted.
        check(hasNote(p, "mirror image"), "ssb near 0 Hz carries an image note");

        // A segment with room below it (the range cannot fold the band at 0
        // Hz): 1500..3800 Hz, center 2650, edge 1150. Range 0 gives M=12
        // (4000 / 128 = 31.25); range 1000 gives edge 2150, rate >= 5375,
        // M=6 (8000 / 256 = 31.25).
        CarrierSpec b0 = makeSpec(1500, 3800, 31.25, 0.005);
        const CarrierPlan q0 = derivePlan(48000, b0);
        checkAccepted("ssb room, no range", q0, b0);
        check(q0.decimation == 12, "room, no range M", q0.decimation);
        CarrierSpec sw = b0;
        sw.cfo_acquisition_range_hz = 1000;
        const CarrierPlan pw = derivePlan(48000, sw);
        checkAccepted("ssb wide range", pw, sw);
        check(pw.decimation == 6, "ssb wide range M", pw.decimation);
        check(pw.decimation < q0.decimation, "a wider range lowers M");
        check(0.4 * pw.ofdm_rate_hz >= 1150.0 + 1000.0, "wide rate covers edge + range");
        check(!hasNote(pw, "mirror image"), "wide range plan: image 32 spacings away, no note");
    }

    // ---- 6. Refusals -----------------------------------------------------
    {
        CarrierSpec s = makeSpec(1000, 1000, 46.875, 0.0025);
        checkRefused("empty segment", 48000, s, "empty or inverted");
        s = makeSpec(2000, 1000, 46.875, 0.0025);
        checkRefused("inverted segment", 48000, s, "empty or inverted");
        s = CarrierSpec();
        s.subcarrier_spacing_hz = 46.875;
        s.cp_duration_s = 0.0025;
        checkRefused("no segment", 48000, s, "no frequency segment");
        s = makeSpec(500, 3000, 46.875, 0.0025);
        s.segments.push_back({2500, 6500});
        checkRefused("segments overlap", 48000, s, "overlap");
        s = makeSpec(500, 6500, 46.875, 0.0025);
        s.keep_out.push_back({3000, 3500});
        checkRefused("segment overlaps keep-out", 48000, s, "keep-out");
        s = makeSpec(-100, 3000, 46.875, 0.0025);
        checkRefused("real-IF edge below 0", 48000, s, "below 0");
        s = makeSpec(20000, 25000, 46.875, 0.0025);
        checkRefused("real-IF edge above half the device rate", 48000, s, "above half");
        s = makeSpec(-30000, 0, 46.875, 0.0025, CarrierRoute::IQPair);
        checkRefused("I/Q edge outside half the device rate", 48000, s, "outside +/- half");
        s = makeSpec(500, 6500, 0.0, 0.0025);
        checkRefused("spacing not positive", 48000, s, "spacing");
        s = makeSpec(500, 6500, 46.875, 0.0);
        checkRefused("cyclic prefix not positive", 48000, s, "cyclic prefix");
        s = makeSpec(500, 6500, 46.875, 0.00001);
        checkRefused("cyclic prefix under 4 samples", 48000, s, "at least 4");
        s = makeSpec(500, 6500, 46.875, 1.0);
        checkRefused("cyclic prefix over half the FFT", 48000, s, "more than half");
        // 500..6500 plus a sliver at 7000..7100 that holds one carrier.
        s = makeSpec(500, 6500, 46.875, 0.0025);
        s.segments.push_back({7000, 7100});
        checkRefused("run under 3 carriers", 48000, s, "run has only");
        s = makeSpec(1000, 1500, 46.875, 0.0025);
        checkRefused("under 24 data carriers", 48000, s, "data carriers");
        s = makeSpec(400, 2700, 62.5, 0.004);
        s.cfo_acquisition_range_hz = 100;
        checkRefused("range with under 16 comb tones", 48000, s, "comb tones");
        // The range can no longer be used to force this (a real-IF range that
        // would fold the band is refused first); a center far from the segment
        // pushes the edge past 0.4 of every admissible rate instead.
        s = makeSpec(400, 2700, 31.25, 0.005);
        s.center_hz = 20000.0;
        checkRefused("no admissible decimation", 48000, s, "No whole-number decimation");
        s = makeSpec(-22000, 22000, 93.75, 0.001, CarrierRoute::IQPair);
        checkRefused("I/Q edge beyond 0.4 of the rate", 48000, s, "beyond");
        s = makeSpec(500, 6500, 46.875, 0.0025);
        checkRefused("device rate 0", 0, s, "device sample rate");
        check(derivePlan(48000, makeSpec(500, 6500, 46.875, 0.0025)).refusal.empty(),
              "accepted plan has an empty refusal");

        // RA-04: the acquisition range must not fold the band.
        s = makeSpec(300, 2700, 46.875, 0.0025);
        s.cfo_acquisition_range_hz = 500;
        checkRefused("range folds the band below 0 Hz", 48000, s, "fold it below");
        s = makeSpec(20000, 23000, 46.875, 0.0025);
        s.cfo_acquisition_range_hz = 2000;
        checkRefused("range folds the band above half the rate", 48000, s, "fold it above");

        // RA-05: the mirror image next to the band.
        s = makeSpec(0, 3000, 46.875, 0.0025);
        checkRefused("band from 0 Hz, image on the edge", 48000, s, "mirror image");
        s = makeSpec(40, 3000, 46.875, 0.0025);
        checkRefused("band at 40 Hz, image under 2 spacings", 48000, s, "mirror image");
        s = makeSpec(21000, 23980, 46.875, 0.0025);
        checkRefused("band near half the rate, image under 2 spacings", 48000, s,
                     "mirror image");
        {
            const CarrierSpec n = makeSpec(100, 3100, 46.875, 0.0025);
            const CarrierPlan pn = derivePlan(48000, n);
            checkAccepted("band at 100 Hz (image 4.3 spacings)", pn, n);
            check(hasNote(pn, "mirror image"), "image under 16 spacings carries a note");
        }

        // RA-07: pilot boost and spacing.
        s = makeSpec(500, 6500, 46.875, 0.0025);
        s.pilot_boost_db = std::numeric_limits<float>::quiet_NaN();
        checkRefused("pilot boost NaN", 48000, s, "pilot boost");
        s.pilot_boost_db = 200.f;
        checkRefused("pilot boost 200 dB", 48000, s, "pilot boost");
        s.pilot_boost_db = -1.f;
        checkRefused("pilot boost negative", 48000, s, "pilot boost");
        s.pilot_boost_db = 3.f;
        s.pilot_spacing = 64;
        checkRefused("pilot spacing 64", 48000, s, "pilot spacing");

        // RA-08: window-offset search accuracy.
        {
            const CarrierSpec t = tenNarrowSegments();
            checkRefused("ten narrow segments, window search jitter", 48000, t,
                         "timing search");
            // Same layout as one wide segment: fine.
            const CarrierSpec w = makeSpec(-9000, 9000, 93.75, 0.001, CarrierRoute::IQPair);
            check(derivePlan(48000, w).ok, "the wide segment is accepted");
            // Runs of 6 + 61 + 6 carriers, a long gap between them: noted. The outer runs sit at
            // +/-134..140 (old: -100..-94 and 20..26): with I/Q bands now always decimated, the
            // old layout at M = 2 has half the timing-search jitter in samples and no note; the
            // wider spread (13 kHz, M = 1) keeps the note.
            CarrierSpec u;
            u.subcarrier_spacing_hz = 93.75;
            u.cp_duration_s = 0.001;
            u.route = CarrierRoute::IQPair;
            u.segments.push_back({(-140 - 0.5) * 93.75, (-134 + 0.5) * 93.75});
            u.segments.push_back({(-70 - 0.5) * 93.75, (-9 + 0.5) * 93.75});
            u.segments.push_back({(134 - 0.5) * 93.75, (140 + 0.5) * 93.75});
            const CarrierPlan pu = derivePlan(48000, u);
            checkAccepted("6 + 61 + 6 carriers", pu, u);
            check(hasNote(pu, "timing search"), "uneven runs carry a timing-search note");
        }

        // RA-14: a stub beside the unused index 0 of an I/Q carrier.
        s = makeSpec(-80, 3000, 46.875, 0.001, CarrierRoute::IQPair);
        checkRefused("I/Q segment ending 1 carrier below 0", 48000, s, "at 0 Hz offset");

        // RA-15: extreme spacing.
        s = makeSpec(500, 6500, 0.01, 0.0025);
        checkRefused("spacing 0.01 Hz", 48000, s, "can only be realized");
        {
            const CarrierSpec f = makeSpec(500, 6500, 50.0, 0.002);
            const CarrierPlan pf = derivePlan(44100, f);
            checkAccepted("50 Hz at 44.1 kHz", pf, f);
            check(hasNote(pf, "snapped"), "a 14 % snap is noted, not refused");
            std::printf("    realized spacing %.4f Hz\n", pf.spacing_hz);
        }
    }

    } // plans

    if (section("carriers")) {
    // ---- 7. validateCarriers --------------------------------------------
    {
        const CarrierSpec a = makeSpec(63250, 70750, 93.75, 0.0025);
        const CarrierSpec b = makeSpec(76000, 83000, 93.75, 0.0025);
        const CarrierSpec c = makeSpec(70000, 78000, 93.75, 0.0025);
        const CarrierPlan pa = derivePlan(192000, a);
        const CarrierPlan pb = derivePlan(192000, b);
        const CarrierPlan pc = derivePlan(192000, c);
        check(pa.ok && pb.ok && pc.ok, "validate: plans ok");
        check(validateCarriers({pa, pb}).empty(), "disjoint real-IF carriers pass");
        const std::string ov = validateCarriers({pa, pc});
        std::printf("  validate overlap: %s\n", ov.c_str());
        check(!ov.empty(), "overlapping real-IF carriers refused");
        CarrierPlan bad = derivePlan(192000, makeSpec(500, 500, 93.75, 0.0025));
        check(!validateCarriers({pa, bad}).empty(), "a plan that is not ok is refused");

        // Acquisition range: a and b are disjoint (70703 and 75953 Hz edges)
        // until each is widened by its own range.
        check(pa.cfo_acquisition_range_hz == 0.0, "plan stores range 0 by default");
        {
            CarrierSpec ra = a;
            ra.cfo_acquisition_range_hz = 500.0;
            check(derivePlan(192000, ra).cfo_acquisition_range_hz == 500.0,
                  "derivePlan copies the acquisition range");
            CarrierPlan wa = pa, wb = pb;
            check(validateCarriers({wa, wb}).empty(), "range 0 pair passes");
            wa.cfo_acquisition_range_hz = 1000.0;
            wb.cfo_acquisition_range_hz = 1000.0;
            check(validateCarriers({wa, wb}).empty(), "range 1000 each: still disjoint");
            wa.cfo_acquisition_range_hz = 3000.0;
            wb.cfo_acquisition_range_hz = 3000.0;
            const std::string r = validateCarriers({wa, wb});
            std::printf("  validate range overlap: %s\n", r.c_str());
            check(r.find("overlap") != std::string::npos, "range 3000 each: refused");
            check(r.find("acquisition range of 3000 and 3000 Hz") != std::string::npos,
                  "refusal names the ranges");
            wa.cfo_acquisition_range_hz = 6000.0;
            wb.cfo_acquisition_range_hz = 0.0;
            check(!validateCarriers({wa, wb}).empty(), "range on one carrier only: refused");
            wa.cfo_acquisition_range_hz = 0.0;
            check(validateCarriers({wa, wb}).empty(), "same pair at range 0 passes");
        }
        {
            // C1: an I/Q band wholly on one side of 0 Hz is centered on itself and
            // decimated, so its filter separates it from another carrier on the pair as
            // two real-IF carriers on one channel are separated. Numerology, old (center
            // 0, M = 1, the OFDM rate the device rate, FFT the power of two nearest
            // 48000 / spacing) against new, for the test plans.
            struct Case { double lo, hi, sp, cp; uint32_t m; uint16_t fft; };
            const Case cases[] = {{2000, 8000, 93.75, 0.00267, 4, 128}, {-8000, -2000, 93.75, 0.00267, 4, 128},
                                  {-9000, -3000, 93.75, 0.001, 4, 128}, {7000, 13000, 93.75, 0.001, 4, 128},
                                  {3000, 9000, 93.75, 0.001, 4, 128}, {2000, 4400, 31.25, 0.004, 12, 128}};
            for (const Case& cs : cases) {
                const CarrierPlan p = derivePlan(48000, makeSpec(cs.lo, cs.hi, cs.sp, cs.cp,
                                                                  CarrierRoute::IQPair));
                const double mid = 0.5 * (cs.lo + cs.hi);
                const double old_fft = std::pow(2.0, std::round(std::log2(48000.0 / cs.sp)));
                std::printf("  C1 numerology %.0f..%.0f Hz: old center 0 M=1 rate 48000 fft %.0f; "
                            "new center %.6g M=%u rate %.6g fft %u spacing %.6g cp %u\n",
                            cs.lo, cs.hi, old_fft, p.center_hz, p.decimation, p.ofdm_rate_hz,
                            p.ofdm.fft_size, p.spacing_hz, p.ofdm.cp_samples);
                check(p.ok, "one-sided I/Q plan derives");
                check(p.center_hz == mid, "one-sided I/Q plan is centered on its own band", p.center_hz);
                check(p.decimation == cs.m && p.ofdm.fft_size == cs.fft,
                      "one-sided I/Q plan decimates to the pinned numerology", p.decimation);
                check(p.ofdm_rate_hz < 48000.0, "OFDM rate below the device rate");
            }
            // A band that contains 0 Hz keeps center 0 and decimates (M = 2, FFT 256; was M = 1, FFT 512).
            const CarrierPlan st = derivePlan(48000, makeSpec(-9000, 9000, 93.75, 0.001,
                                                               CarrierRoute::IQPair));
            check(st.ok && st.center_hz == 0.0 && st.decimation == 2 && st.ofdm.fft_size == 256,
                  "a straddling I/Q band keeps center 0 and decimates to M = 2");
            // center_hz is honored for a one-sided band, ignored for a straddling one.
            CarrierSpec sc = makeSpec(2000, 8000, 93.75, 0.00267, CarrierRoute::IQPair);
            sc.center_hz = 5100.0;
            check(derivePlan(48000, sc).center_hz == 5100.0, "center_hz is used by a one-sided I/Q band");
            CarrierSpec ss = makeSpec(-9000, 9000, 93.75, 0.001, CarrierRoute::IQPair);
            ss.center_hz = 700.0;
            check(derivePlan(48000, ss).center_hz == 0.0 && hasNote(derivePlan(48000, ss), "center_hz ignored"),
                  "center_hz is ignored, with a note, by a band that contains 0 Hz");
            // The acquisition range must not wrap a one-sided band around half the rate.
            CarrierSpec wr = makeSpec(18000, 23000, 187.5, 0.00267, CarrierRoute::IQPair);
            wr.cfo_acquisition_range_hz = 2000.0;
            checkRefused("I/Q range wraps the band around half the rate", 48000, wr, "wrap the band");
        }
        {
            // Two carriers on one pair, mirrored about 0 Hz (2000 to 8000 and -8000 to
            // -2000 Hz, spacing 93.75 Hz), judged by the neighbor rule and by the receive
            // filter's removal of the pair's DC leak. At 2.67 ms the tracker's stated
            // residual at d = 2000 Hz is -60.4 dB (with its 6 dB margin), under every mode's
            // interference limit (4096-QAM 9/10 needs 54.5 dB), so no filter is asked for.
            const CarrierPlan short_cp = derivePlan(48000, makeSpec(2000, 8000, 93.75, 0.00267,
                                                                     CarrierRoute::IQPair));
            const std::string dc = validateCarriers({short_cp}, {0});
            std::printf("  C1 DC leak, cp 2.67 ms: [%s]\n", dc.c_str());
            check(dc.empty(), "a one-sided I/Q band at 2000 Hz is accepted at 2.67 ms: the tracker's residual is below the 30 dB floor");
            for (const int m : {linkModeFor(Modulation::QPSK, FECRate::Rate_1_2), linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9),
                                linkModeFor(Modulation::QAM4096, FECRate::Rate_9_10)}) {
                CarrierSpec ms = makeSpec(2000, 8000, 93.75, 0.00267, CarrierRoute::IQPair);
                ms.modes = {m};
                const CarrierPlan mp = derivePlan(48000, ms);
                check(mp.ok && validateCarriers({mp}, {0}).empty(),
                      "the same band with a mode stated (QPSK 1/2, 1024-QAM 8/9, 4096-QAM 9/10) is accepted too", m);
            }
            const CarrierPlan x = derivePlan(48000, makeSpec(2000, 8000, 93.75, 0.005, CarrierRoute::IQPair));
            const CarrierPlan y = derivePlan(48000, makeSpec(-8000, -2000, 93.75, 0.005, CarrierRoute::IQPair));
            check(x.ok && y.ok, "mirrored I/Q plans derive");
            const std::string both = validateCarriers({x, y}, {0, 0});
            std::printf("  C1 mirrored pair on one pair, spacing 93.75 Hz, cp 5 ms (M=%u fft %u cp %u): '%s'\n",
                        x.decimation, x.ofdm.fft_size, x.ofdm.cp_samples, both.c_str());
            check(both.empty(), "two I/Q carriers on one pair are accepted by the neighbor rule");
            check(validateCarriers({x, y}, {0, 1}).empty(), "the same bands on two pairs pass");
            check(validateCarriers({x, y}).empty(),
                  "I/Q carriers with no pair information are not judged for separation");
            // The gap the planner computes: too close is refused with a gap named, at the
            // named gap the pair is accepted, one spacing under it is refused.
            for (double edge0 : {8000.0, -14000.0}) {
                const double lo_a = edge0, hi_a = edge0 + 6000.0;
                auto pairAt = [&](double gap) {
                    CarrierPlan pa = derivePlan(48000, makeSpec(lo_a, hi_a, 93.75, 0.004, CarrierRoute::IQPair));
                    const double lo_b = edge0 < 0 ? lo_a - gap - 6000.0 : hi_a + gap;
                    CarrierPlan pb = derivePlan(48000, makeSpec(lo_b, lo_b + 6000.0, 93.75, 0.004, CarrierRoute::IQPair));
                    check(pa.ok && pb.ok, "same-side I/Q plans derive");
                    return validateCarriers({pa, pb}, {3, 3});
                };
                const std::string r0 = pairAt(0.0);
                std::printf("  C1 same-side pair at gap 0: %s\n", r0.c_str());
                const size_t at = r0.find("need at least ");
                check(at != std::string::npos, "a pair too close names the gap it needs");
                if (at != std::string::npos) {
                    const double need = std::atof(r0.c_str() + at + 14);
                    const double sp = 93.75;
                    // The bands the plans occupy are a little inside their segments, so the
                    // gap between them at a segment gap of 0 is the sentence's "apart".
                    const size_t ap = r0.find(" are ");
                    const double slack = std::atof(r0.c_str() + ap + 5);
                    const std::string ok_at = pairAt(need - slack);
                    const std::string under = pairAt(need - slack - sp);
                    std::printf("  C1 same-side pair, need %.6g Hz: at the gap '%s'; one spacing under: %s\n",
                                need, ok_at.c_str(), under.c_str());
                    check(ok_at.empty(), "accepted at the gap the planner computes", need);
                    check(!under.empty(), "refused one spacing below it", need - sp);
                }
            }
        }
        {
            // A one-sided band 100 to 2000 Hz at 48 kHz, 4 ms prefix, d = 100 Hz: the tracker's
            // stated residual is -35.4 dB at d = 112 Hz, the nearest used subcarrier (with its 6 dB margin).
            // With no mode stated the planner's 30 dB floor is
            // met (accepted); with 4096-QAM 9/10 stated, 54.5 dB is owed and the filter cannot
            // deliver it inside the prefix, so the refusal names 0 Hz and the level.
            const CarrierPlan lo = derivePlan(48000, makeSpec(100, 2000, 23.4375, 0.004, CarrierRoute::IQPair));
            check(lo.ok, "band 100 to 2000 Hz derives");
            const std::string r = validateCarriers({lo}, {0});
            std::printf("  C1 band 100 to 2000 Hz, no mode stated: [%s]\n", r.c_str());
            check(r.empty(), "band 100 to 2000 Hz with no mode stated is accepted: the stated residual is under 30 dB");
            CarrierSpec hs = makeSpec(100, 2000, 23.4375, 0.004, CarrierRoute::IQPair);
            hs.modes = {linkModeFor(Modulation::QAM4096, FECRate::Rate_9_10)};
            const CarrierPlan hi = derivePlan(48000, hs);
            const std::string rh = validateCarriers({hi}, {0});
            std::printf("  C1 band 100 to 2000 Hz, 4096-QAM 9/10: [%s]\n", rh.c_str());
            check(rh.find("0 Hz") != std::string::npos && rh.find("DC leak") != std::string::npos &&
                  rh.find("dB under the carrier") != std::string::npos,
                  "band 100 to 2000 Hz at 4096-QAM 9/10 is refused naming the DC leak at 0 Hz and its level");
            check(validateCarriers({hi}).find("0 Hz") != std::string::npos,
                  "the DC leak is judged with no pair information too");
        }
        {
            // Plannability table: one-sided band lo..lo+6000 Hz at 93.75 Hz spacing, 48 kHz.
            // "ok" = derives and validateCarriers accepts it; "no" = refused.
            const int mds[] = {-1, linkModeFor(Modulation::QPSK, FECRate::Rate_1_2), linkModeFor(Modulation::QAM64, FECRate::Rate_2_3),
                               linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9), linkModeFor(Modulation::QAM4096, FECRate::Rate_9_10)};
            const char* mn[] = {"none", "QPSK1/2", "64Q2/3", "1024Q8/9", "4096Q9/10"};
            std::printf("  C1 plannability (one-sided I/Q band lo..lo+6000, 93.75 Hz); columns: modes ");
            for (const char* n : mn) std::printf("%s ", n);
            std::printf("%c", 10);
            for (double cp : {0.001, 0.00267, 0.004}) {
                for (double lo_hz : {2000.0, 1000.0, 500.0, 250.0, 100.0}) {
                    std::printf("    cp %.2f ms lower edge %4.0f Hz:", cp * 1e3, lo_hz);
                    for (int mi = 0; mi < 5; ++mi) {
                        CarrierSpec ts = makeSpec(lo_hz, lo_hz + 6000.0, 93.75, cp, CarrierRoute::IQPair);
                        if (mds[mi] >= 0) ts.modes = {mds[mi]};
                        const CarrierPlan tp = derivePlan(48000, ts);
                        std::printf(" %s", !tp.ok ? "derive" : validateCarriers({tp}, {0}).empty() ? "ok" : "no");
                    }
                    std::printf("%c", 10);
                }
                // The mirrored pair on one I/Q pair.
                std::printf("    cp %.2f ms mirrored 2000..8000 and -8000..-2000 on one pair:", cp * 1e3);
                for (int mi = 0; mi < 5; ++mi) {
                    CarrierSpec ta = makeSpec(2000, 8000, 93.75, cp, CarrierRoute::IQPair);
                    CarrierSpec tb = makeSpec(-8000, -2000, 93.75, cp, CarrierRoute::IQPair);
                    if (mds[mi] >= 0) ta.modes = tb.modes = {mds[mi]};
                    const CarrierPlan mpa = derivePlan(48000, ta), mpb = derivePlan(48000, tb);
                    std::printf(" %s", !(mpa.ok && mpb.ok) ? "derive" : validateCarriers({mpa, mpb}, {0, 0}).empty() ? "ok" : "no");
                }
                std::printf("%c", 10);
            }
            for (const double cp : {0.001, 0.00267}) {
                CarrierSpec ta = makeSpec(2000, 8000, 93.75, cp, CarrierRoute::IQPair);
                CarrierSpec tb = makeSpec(-8000, -2000, 93.75, cp, CarrierRoute::IQPair);
                if (cp > 0.002) ta.modes = tb.modes = {linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9)};
                std::printf("  C1 mirrored pair refusal, cp %.2f ms: [%s]%c", cp * 1e3,
                            validateCarriers({derivePlan(48000, ta), derivePlan(48000, tb)}, {0, 0}).c_str(), 10);
            }
        }

        // RA-06: I/Q carriers, device rates, routes.
        // The one-sided bands use a 4 ms cyclic prefix (was 1 ms): at 1 ms the receive
        // filter cannot remove the pair's DC leak from a band centered on itself.
        const CarrierSpec i1 = makeSpec(-9000, -3000, 93.75, 0.004, CarrierRoute::IQPair);
        const CarrierSpec i2 = makeSpec(7000, 13000, 93.75, 0.004, CarrierRoute::IQPair);
        const CarrierSpec i3 = makeSpec(-9000, 3000, 93.75, 0.001, CarrierRoute::IQPair);
        const CarrierPlan p1 = derivePlan(48000, i1), p2 = derivePlan(48000, i2),
                          p3 = derivePlan(48000, i3);
        check(p1.ok && p2.ok && p3.ok, "validate: I/Q plans ok");
        // 6093.75 Hz apart. Old: refused, "the receive filters need at least 9656.25 Hz between
        // their bands" (a gap measured with a filter nothing builds), and later refused on one
        // pair at every gap ("share one I/Q pair"). Now: the neighbor rule, with a gap named.
        const CarrierPlan p4 = derivePlan(48000, makeSpec(3000, 9000, 93.75, 0.004, CarrierRoute::IQPair));
        check(p4.ok, "validate: p4 ok");
        const std::string tight = validateCarriers({p1, p4}, {5, 5});
        std::printf("  validate I/Q pair, 6093.75 Hz apart, one pair: '%s'%c", tight.c_str(), 10);
        check(validateCarriers({p1, p4}, {5, 6}).empty(), "the same two on two pairs pass");
        check(validateCarriers({p1, p2}).empty(), "disjoint I/Q carriers pass");
        const std::string iov = validateCarriers({p1, p3});
        std::printf("  validate I/Q overlap: %s\n", iov.c_str());
        check(iov.find("overlap") != std::string::npos, "overlapping I/Q carriers refused");
        check(validateCarriers({p1, p3}, {0, 1}).empty(),
              "overlapping I/Q bands on two pairs pass (each pair is its own baseband)");
        const CarrierSpec r1 = makeSpec(3000, 9000, 46.875, 0.0025);
        const CarrierPlan pr48 = derivePlan(48000, r1), pr96 = derivePlan(96000, r1);
        check(pr48.ok && pr96.ok, "validate: plans at two device rates ok");
        const std::string rate = validateCarriers({pr48, pr96});
        std::printf("  validate device rates: %s\n", rate.c_str());
        check(rate.find("device sample rates") != std::string::npos,
              "mixed device rates refused");
        const CarrierSpec r2 = makeSpec(12000, 18000, 46.875, 0.0025);
        const CarrierPlan pr2 = derivePlan(48000, r2);
        check(pr2.ok, "validate: real-IF plan ok");
        const std::string route = validateCarriers({p1, pr2});
        std::printf("  validate routes: %s\n", route.c_str());
        check(route.find("different routes") != std::string::npos, "mixed routes refused");
    }

    } // carriers

    if (section("filters")) {
    // ---- 7b. receive filter against neighbors and keep-outs ------------------
    {
        // The engine's own carrier plans: FFT 256 at 48 kHz, cyclic prefix 1/8, a 5 kHz
        // band, the receiver's pull-in range fs / (2 symbol) on each.
        auto enginePlan = [](double center, uint32_t device_rate = 48000) {
            CarrierPlan p;
            p.route = CarrierRoute::RealIF;
            p.center_hz = center;
            p.device_rate = device_rate;
            p.decimation = device_rate / 48000;
            p.ofdm.fft_size = 256;
            p.ofdm.sample_rate = 48000;
            p.ofdm.target_bw_hz = 5000.f;
            p.ofdm_rate_hz = 48000.0;
            p.spacing_hz = p.ofdm.subcarrierSpacing();
            const BandEdges e = occupiedBandEdgesHz(p.ofdm);
            p.occupied_low_hz = center + e.low_hz;
            p.occupied_high_hz = center + e.high_hz;
            p.cfo_acquisition_range_hz = 48000.0 / (2.0 * static_cast<double>(p.ofdm.symbolLength()));
            p.ok = true;
            return p;
        };
        const CarrierPlan a = enginePlan(8000.0);
        const std::string close = validateCarriers({a, enginePlan(16000.0)});
        std::printf("  validate engine pair 8 and 16 kHz: %s\n", close.c_str());
        // Carrier 2's receive filter cannot be given room by any gap below the device
        // Nyquist frequency at 48 kHz, so the sentence is the planner's own (a gap
        // that does not exist is not named).
        check(close.find("Carrier 2: The receive filter that keeps the neighbor carrier") == 0 &&
                  close.find("lengthen the cyclic prefix") != std::string::npos,
              "5 kHz carriers at 8 and 16 kHz centers refused: carrier 2's filter needs a longer cyclic prefix");
        // At 48 kHz the second carrier would have to sit above the device Nyquist frequency
        // (the sentence's gap puts it there), so the pass case runs at a 96 kHz device with
        // the same numerology: the second carrier goes to the gap the sentence asks for.
        const CarrierPlan a96 = enginePlan(8000.0, 96000);
        const std::string close96 = validateCarriers({a96, enginePlan(16000.0, 96000)});
        std::printf("  validate engine pair at a 96 kHz device: %s\n", close96.c_str());
        // The gap the sentence names must be enough for both receive filters: one move by
        // what is missing passes. (The sentence once named the lower carrier's need, the
        // smaller of the two at 96 kHz, 11.2 kHz against 17.6 kHz, and a second refusal
        // followed.) It also says which constraint sets the figure.
        {
            const size_t at1 = close96.find("at least ");
            const size_t is1 = close96.find(" are ");
            check(at1 != std::string::npos && is1 != std::string::npos, "the 96 kHz sentence carries its numbers");
            const double c2_once = 16000.0 + std::atof(close96.c_str() + at1 + 9) -
                                   std::atof(close96.c_str() + is1 + 5) + 1.0;
            const std::string once = validateCarriers({a96, enginePlan(c2_once, 96000)});
            std::printf("  after one move to %.1f Hz: [%s]%c", c2_once, once.c_str(), 10);
            check(once.empty(), "one move by the gap the sentence names passes");
            check(close96.find("a longer cyclic prefix lowers the figure") != std::string::npos &&
                      (close96.find("has to fit in half the cyclic prefix") != std::string::npos ||
                       close96.find("lies ") != std::string::npos),
                  "the sentence says which constraint sets the figure");
            // Closer than the figure but past the lower carrier's own need: the sentence
            // still names the larger of the two (carrier 2's, set by the cyclic prefix).
            const std::string mid = validateCarriers({a96, enginePlan(25300.0, 96000)});
            std::printf("  96 kHz pair, carrier 2 at 25300 Hz: %s%c", mid.c_str(), 10);
            check(mid.find("has to fit in half the cyclic prefix") != std::string::npos,
                  "an upper carrier that sets the figure is said to be limited by the cyclic prefix");
        }
        // A user acts on the sentence: move the second carrier up by what is missing, and
        // read the sentence again. Each carrier's own filter sets its need, so this takes
        // more than one move; it must end in a pass within four.
        double c2 = 16000.0;
        std::string msg = close96;
        for (int it = 0; it < 4 && !msg.empty(); ++it) {
            const size_t at = msg.find("at least ");
            const size_t is = msg.find(" are ");
            if (at == std::string::npos || is == std::string::npos) break;
            const double have = std::atof(msg.c_str() + is + 5);
            const double need = std::atof(msg.c_str() + at + 9);
            c2 += need - have + 1.0;
            msg = validateCarriers({a96, enginePlan(c2, 96000)});
        }
        std::printf("  after moving carrier 2 to %.1f Hz: [%s]%c", c2, msg.c_str(), 10);
        check(msg.empty(), "the pair passes after moving by the gaps the sentences ask for");
        // Order and side do not matter.
        check(!validateCarriers({enginePlan(16000.0), a}).empty(), "the same pair listed the other way is refused too");

        // A carrier high in the band with a lower neighbor too close (96 kHz device, 5 kHz bands,
        // upper carrier at 40 kHz). Old: the gap search stopped where the upper carrier's own
        // upward reach met half the device rate (a bound for a neighbor above), so both
        // listings gave the planner's sentence with no gap in it ("Carrier 1: The receive
        // filter that keeps the neighbor carrier 6385.42 Hz ... at least 30 dB is needed").
        // Now both name 17645.8 Hz between the bands (measured).
        {
            const CarrierPlan hi = enginePlan(40000.0, 96000);
            const CarrierPlan lo = enginePlan(31000.0, 96000);
            const std::string below = validateCarriers({hi, lo});
            const std::string above = validateCarriers({lo, hi});
            std::printf("  upper carrier 40 kHz, lower neighbor at 31 kHz: %s%c", below.c_str(), 10);
            std::printf("  the same pair, lower listed first: %s%c", above.c_str(), 10);
            check(below.find("the receive filters need at least ") != std::string::npos,
                  "a lower neighbor of a high carrier is refused with the gap the filters need");
            check(above.find("the receive filters need at least ") != std::string::npos,
                  "the pair listed the other way names the gap too");
            // One move by the gap named passes.
            const size_t at_b = below.find("at least "), is_b = below.find(" are ");
            if (at_b != std::string::npos && is_b != std::string::npos) {
                const double lo2 = 31000.0 - (std::atof(below.c_str() + at_b + 9) -
                                              std::atof(below.c_str() + is_b + 5)) - 1.0;
                const std::string moved = validateCarriers({hi, enginePlan(lo2, 96000)});
                std::printf("  lower carrier moved to %.1f Hz: [%s]%c", lo2, moved.c_str(), 10);
                check(moved.empty(), "one move of the lower carrier by the gap named passes");
            }
        }

        // The gap a sentence names must be one a placement can realize: moving the upper
        // carrier up by what is missing keeps its far edge under the device Nyquist
        // frequency, or moving the lower carrier down by it keeps its far edge above 0 Hz.
        // (The search bound once counted only the upper carrier's near edge, so it kept
        // growing the gap past the point where the band would cross half the rate.)
        // 48 kHz device, 5 kHz bands, six pairs from 5.5 and 13.5 kHz to 8.5 and 19.5 kHz (7.5 and 17.5 kHz, and 8.5 and 19.5 kHz,
        // named a gap that put the neighbor past Nyquist before the search stopped one step short).
        {
            size_t sentences = 0, unplaceable = 0;
            double first_bad_lo = 0.0, first_bad_hi = 0.0;
            const double pairs[][2] = {{5500, 13500}, {6000, 12000}, {7500, 17500}, {8500, 19500}, {9000, 16000}, {10000, 15000}};
            for (const auto& pr : pairs) {
                const double c_lo = pr[0], c_hi = pr[1];
                {
                    const CarrierPlan lo = enginePlan(c_lo), hi = enginePlan(c_hi);
                    const std::string m = validateCarriers({lo, hi});
                    const size_t at_n = m.find("at least "), is_n = m.find(" are ");
                    if (at_n == std::string::npos || is_n == std::string::npos) continue;
                    ++sentences;
                    const double move = std::atof(m.c_str() + at_n + 9) - std::atof(m.c_str() + is_n + 5);
                    const bool placeable = hi.occupied_high_hz + hi.cfo_acquisition_range_hz + move < 0.5 * 48000.0 ||
                                           lo.occupied_low_hz - lo.cfo_acquisition_range_hz - move > 0.0;
                    if (!placeable) { if (!unplaceable) { first_bad_lo = c_lo; first_bad_hi = c_hi; } ++unplaceable; std::printf("    unplaceable %.0f / %.0f: %s%c", c_lo, c_hi, m.c_str(), 10); }
                }
            }
            std::printf("  gap sentences over the pairs: %zu, naming a gap no placement realizes: %zu (first at %.0f and %.0f Hz)%c",
                        sentences, unplaceable, first_bad_lo, first_bad_hi, 10);
            for (const double* pr : {pairs[2], pairs[3]}) {
                const std::string m = validateCarriers({enginePlan(pr[0]), enginePlan(pr[1])});
                std::printf("    %.0f / %.0f: [%s]%c", pr[0], pr[1], m.c_str(), 10);
                check(!m.empty() && m.find("between their bands") == std::string::npos,
                      "a pair whose only named gap would put the neighbor past Nyquist gets the planner's sentence, with no gap");
            }
            check(unplaceable == 0, "every gap a sentence names can be placed", static_cast<double>(unplaceable));
        }

        // The wide filter (the one a receiver uses while it searches its acquisition range)
        // sets the figure when the range is large. Two 6.5 kHz carriers at a 48 kHz device,
        // OFDM rate 12 kHz, spacing 93.75 Hz, cyclic prefix 64 samples. Measured gap between
        // the widened bands that passes: 1,700 Hz at range 0, 1,300 Hz at 400 Hz and at
        // 1000 Hz. The narrow filter's transition grows with the range (the carrier's own
        // widened edge is further out) while the wide filter's does not, so at 1000 Hz it is
        // the wide filter that holds the figure there; the sentence says so, and one move by
        // what it names passes.
        {
            auto pairAt = [&](double g, double R, CarrierPlan* pa_out) {
                CarrierSpec sa = makeSpec(6000, 12500, 93.75, 0.00533);
                sa.cfo_acquisition_range_hz = R;
                CarrierSpec sb = makeSpec(12500 + g + 2 * R, 19000 + g + 2 * R, 93.75, 0.00533);
                sb.cfo_acquisition_range_hz = R;
                const CarrierPlan x = derivePlan(48000, sa), y = derivePlan(48000, sb);
                check(x.ok && y.ok, "the 48k/12k pair derives");
                if (pa_out) *pa_out = x;
                return validateCarriers({x, y});
            };
            for (double R : {0.0, 400.0, 1000.0}) {
                std::string first;
                double first_g = 0.0;
                for (double g = 0.0; g < 12000.0; g += 50.0) {
                    const std::string m = pairAt(g, R, nullptr);
                    if (first.empty() && !m.empty()) first = m;
                    if (m.empty()) { first_g = g; break; }
                }
                std::printf("  48k/12k pair, range %.0f Hz: passes from %.0f Hz between the widened bands; first sentence: %s\n",
                            R, first_g, first.c_str());
                const bool wide_said = first.find("wide receive filter, the one it uses while it searches") != std::string::npos;
                if (R == 1000.0) {
                    check(wide_said && first.find("acquisition range of 1000 Hz") != std::string::npos,
                          "range 1000 Hz: the sentence says the wide filter sets the figure");
                    // One move by the named gap passes (it satisfies both filters).
                    const size_t at = first.find("at least "), is = first.find(" are ");
                    check(at != std::string::npos && is != std::string::npos, "the sentence carries its numbers");
                    if (at != std::string::npos && is != std::string::npos) {
                        const double move = std::atof(first.c_str() + at + 9) - std::atof(first.c_str() + is + 5);
                        const std::string once = pairAt(move + 1.0, R, nullptr);
                        std::printf("  after one move by %.2f Hz: [%s]\n", move, once.c_str());
                        check(once.empty(), "range 1000 Hz: one move by the gap the sentence names passes");
                        check(!pairAt(move - 200.0, R, nullptr).empty(), "range 1000 Hz: 200 Hz short of it is still refused");
                    }
                } else {
                    check(!wide_said && !first.empty(), "a range of 0 or 400 Hz: the narrow filter sets the figure");
                }
            }
        }

        // Keep-out: a segment whose filter cannot keep the keep-out out of the band in the
        // cyclic prefix budget is refused by derivePlan with the planner's sentence.
        CarrierSpec ks = makeSpec(500, 6500, 46.875, 0.0025);
        ks.keep_out.push_back({6700, 7500});
        const CarrierPlan kp = derivePlan(48000, ks);
        std::printf("  keep-out just above the band: %s\n", kp.ok ? "planned" : kp.refusal.c_str());
        check(!kp.ok && kp.refusal.find("cyclic prefix") != std::string::npos,
              "a keep-out too close for the filter is refused");
        CarrierSpec kf = makeSpec(500, 6500, 46.875, 0.0025);
        kf.keep_out.push_back({20000, 22000});
        check(derivePlan(48000, kf).ok, "a distant keep-out plans");

        // A keep-out in the notch between two segments of one carrier, on bins the
        // carrier does not use, is accepted with a note; the filter is not asked to
        // remove it.
        CarrierSpec notched = makeSpec(500, 3000, 46.875, 0.0025);
        notched.segments.push_back({4500, 6500});
        notched.keep_out.push_back({3500, 4000});
        const CarrierPlan np = derivePlan(48000, notched);
        std::printf("  keep-out in the notch: %s\n", np.ok ? "planned" : np.refusal.c_str());
        check(np.ok, "a keep-out in the notch between segments plans");
        check(hasNote(np, "does not remove it") && hasNote(np, "3500 to 4000 Hz"),
              "the notch keep-out plan carries the note about the unused subcarriers");
        // Without the keep-out the same carrier carries no such note.
        notched.keep_out.clear();
        check(!hasNote(derivePlan(48000, notched), "does not remove it"),
              "no keep-out, no notch note");
        // A keep-out that reaches a used bin is refused.
        notched.keep_out.push_back({2900, 4000});
        checkRefused("keep-out overlapping a used bin", 48000, notched, "overlaps the keep-out");
        // A keep-out outside the hull still goes through the filter rule.
        notched.keep_out.clear();
        notched.keep_out.push_back({6700, 7500});
        checkRefused("keep-out just above a notched carrier", 48000, notched, "cyclic prefix");
    }

    } // filters

    if (section("modes")) {
    // ---- 8. occupiedBandEdgesHz -----------------------------------------
    {
        // Guard-derived defaults: edge to edge is occupiedBandwidthHz() plus
        // one spacing when the DC null is on.
        for (int fft : {64, 256, 1024}) {
            for (bool dc : {true, false}) {
                OFDMParams o;
                o.fft_size = static_cast<uint16_t>(fft);
                o.dc_null = dc;
                const BandEdges e = occupiedBandEdgesHz(o);
                const double sp = o.subcarrierSpacing();
                const double want = o.occupiedBandwidthHz() + (dc ? sp : 0.0);
                check(std::fabs((e.high_hz - e.low_hz) - want) < 1e-6,
                      "guard-derived edges span occupiedBandwidthHz (+ one spacing with a DC null)",
                      (e.high_hz - e.low_hz) - want);
                check(e.low_hz < 0.0 && e.high_hz > 0.0, "guard-derived band straddles center");
            }
        }
        {   // explicit guards, asymmetric
            OFDMParams o;
            o.fft_size = 256;
            o.guard_left = 20;
            o.guard_right = 50;
            o.dc_null = true;
            const BandEdges e = occupiedBandEdgesHz(o);
            const double sp = o.subcarrierSpacing();
            check(std::fabs(e.low_hz - (20 - 128 - 0.5) * sp) < 1e-9, "asymmetric guard low edge");
            check(std::fabs(e.high_hz - (128 - 50 - 1 + 0.5) * sp) < 1e-9,
                  "asymmetric guard high edge");
        }
        {   // explicit one-sided run, positive indices only
            OFDMParams o;
            o.fft_size = 256;
            o.sample_rate = 48000;
            o.explicit_runs = {CarrierRun{0, 40, 10, 0, 0}};
            const BandEdges e = occupiedBandEdgesHz(o);
            const double sp = 48000.0 / 256.0;
            check(std::fabs(e.low_hz - 9.5 * sp) < 1e-9, "one-sided run low edge", e.low_hz);
            check(std::fabs(e.high_hz - 49.5 * sp) < 1e-9, "one-sided run high edge", e.high_hz);
            const CarrierIndexSpan s = occupiedIndexSpan(o);
            check(s.low_index == 10 && s.high_index == 49, "one-sided index span");
        }
        {   // notched two-run plan: the gap lies inside the edges
            CarrierSpec s;
            s.segments = {{61500, 72500}, {84500, 95500}};
            s.subcarrier_spacing_hz = 93.75;
            s.cp_duration_s = 0.0025;
            const CarrierPlan p = derivePlan(192000, s);
            check(p.ok, "notched plan ok");
            const BandEdges e = occupiedBandEdgesHz(p.ofdm);
            const double sp = p.spacing_hz;
            check(std::fabs(e.low_hz - (-180 - 0.5) * sp) < 1e-9, "notched low edge", e.low_hz);
            check(std::fabs(e.high_hz - (65 + 116 - 1 + 0.5) * sp) < 1e-9,
                  "notched high edge", e.high_hz);
            check(std::fabs((p.center_hz + e.low_hz) - p.occupied_low_hz) < 1e-6 &&
                  std::fabs((p.center_hz + e.high_hz) - p.occupied_high_hz) < 1e-6,
                  "notched edges agree with the plan's occupied band");
        }
        {   // a run through index 0 (split by activeCarrierRuns)
            OFDMParams o;
            o.fft_size = 128;
            o.sample_rate = 12000;
            o.explicit_runs = {CarrierRun{0, 79, -39, 0, 0}};
            const BandEdges e = occupiedBandEdgesHz(o);
            const double sp = 12000.0 / 128.0;
            check(std::fabs(e.low_hz - (-39.5) * sp) < 1e-9, "through-zero low edge", e.low_hz);
            check(std::fabs(e.high_hz - 39.5 * sp) < 1e-9, "through-zero high edge", e.high_hz);
        }
        {   // no active carrier: loud
            OFDMParams o;
            o.fft_size = 256;
            o.explicit_runs = {CarrierRun{0, 0, 5, 0, 0}};
            bool threw = false;
            try { (void)occupiedBandEdgesHz(o); } catch (const std::invalid_argument&) { threw = true; }
            check(threw, "no active carrier throws");
        }
    }

    // ---- Distance of the nearest used subcarrier from 0 Hz (I/Q plans) ----------
    {
        // The SSB band at complex baseband: 4 ms prefix, a band that
        // straddles 0 Hz with the DC bin unused.
        const CarrierPlan ssb = derivePlan(48000, makeSpec(-1200, 1200, 31.25, 0.004, CarrierRoute::IQPair));
        check(ssb.ok, "the SSB I/Q plan derives");
        const double nearest = iqNearestUsedHz(ssb);
        std::printf("  SSB I/Q plan: nearest used subcarrier %.4g Hz from the tuned frequency, spacing %.6g Hz%c",
                    nearest, ssb.spacing_hz, 10);
        check(std::fabs(nearest - ssb.spacing_hz) < 1e-9, "the DC bin is unused: the nearest subcarrier is one spacing from 0 Hz", nearest);
        const CarrierPlan real = derivePlan(48000, makeSpec(1000, 3400, 31.25, 0.004));
        check(real.ok && iqNearestUsedHz(real) < 0.0, "a real-IF plan has no nearest-subcarrier distance");
        // A band away from 0 Hz.
        const CarrierPlan off = derivePlan(48000, makeSpec(2000, 4400, 31.25, 0.004, CarrierRoute::IQPair));
        check(off.ok && iqNearestUsedHz(off) > 1500.0, "an I/Q band 2 kHz from 0 Hz is 1500 Hz or more from 0 Hz");
    }

    // ---- The band plan counts the neighbor's transmit image ----------------------
    {
        // FFT 64 at 12 kHz (spacing 187.5 Hz), 29 carriers, cyclic prefix 8 samples, 192 kHz
        // device, decimation 16. The receive filter alone is accepted from a gap of 35
        // spacings; two carriers at that gap measure -25.6 dB of interference (the
        // neighbor's own transmit filter leaves its interpolation image in this band),
        // outside the -28.2 dB the design allows. The plan accepts from 36 spacings
        // (-29.1 dB measured), 6750 Hz.
        auto decim = [](double center) {
            CarrierPlan p;
            p.route = CarrierRoute::RealIF;
            p.center_hz = center;
            p.device_rate = 192000;
            p.decimation = 16;
            p.ofdm.fft_size = 64;
            p.ofdm.sample_rate = 12000;
            p.ofdm.cp_samples = 8;
            CarrierRun r; r.first_freq = -14; r.count = 29;
            p.ofdm.explicit_runs = {r};
            p.ofdm_rate_hz = 12000.0;
            p.spacing_hz = 187.5;
            const BandEdges e = occupiedBandEdgesHz(p.ofdm);
            p.occupied_low_hz = center + e.low_hz;
            p.occupied_high_hz = center + e.high_hz;
            p.ok = true;
            return p;
        };
        const CarrierPlan a = decim(60000.0);
        const double width = a.occupied_high_hz - a.occupied_low_hz;
        auto atGap = [&](double gap_hz) { return validateCarriers({a, decim(60000.0 + width + gap_hz)}); };
        const std::string at35 = atGap(35 * 187.5), at36 = atGap(36 * 187.5);
        std::printf("  192 kHz, FFT 64 at 12 kHz, cyclic prefix 8: gap 35 spacings: %s%c", at35.c_str(), 10);
        std::printf("  gap 36 spacings: [%s]%c", at36.c_str(), 10);
        check(!at35.empty() && at35.find("at least 6750 Hz") != std::string::npos, "35 spacings is refused and 6750 Hz (36 spacings) is named");
        check(at36.empty(), "36 spacings is accepted");
    }

    // ---- 8. D1: the required Es/N0 of one link mode --------------------------
    {
        struct Row { Modulation m; FECRate r; double want; };
        const Row rows[] = {{Modulation::QPSK, FECRate::Rate_1_2, 3.29},
                            {Modulation::QAM64, FECRate::Rate_2_3, 15.85},
                            {Modulation::QAM1024, FECRate::Rate_8_9, 31.8},
                            {Modulation::QAM4096, FECRate::Rate_9_10, 38.2}};
        for (const Row& w : rows) {
            const double got = linkModeRequiredEsN0Db(w.m, w.r, 1);
            std::printf("  required Es/N0 %s %s: %.3f dB\n", modulationName(w.m), fecRateName(w.r), got);
            check(std::fabs(got - w.want) < 0.05, "required Es/N0 matches computeThreshold", got);
            check(got == computeThreshold(w.m, w.r).threshold_db, "wrapper equals computeThreshold at repeat 1");
            check(linkModeRequiredEsN0Db(w.m, w.r) == got && linkModeRequiredEsN0Db(w.m, w.r, 0) == got,
                  "repeat defaults to 1 and 0 is read as 1");
        }
        check(std::fabs(linkModeRequiredEsN0Db(Modulation::QPSK, FECRate::Rate_1_2, 2) -
                        (3.29 - 3.0103)) < 0.05, "repeat 2 lowers the requirement by 3.01 dB");
        check(std::fabs(linkModeRequiredEsN0Db(Modulation::QPSK, FECRate::Rate_1_2, 4) -
                        (3.29 - 6.0206)) < 0.05, "repeat 4 lowers the requirement by 6.02 dB");
    }

    // ---- 9. mode-aware floors: keep-outs, neighbors, the cap -------------
    {
        const int q12 = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
        const int q64 = linkModeFor(Modulation::QAM64, FECRate::Rate_2_3);
        const int q1024 = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
        const int q4096 = linkModeFor(Modulation::QAM4096, FECRate::Rate_9_10);
        // The floors from the code's own thresholds.
        struct F { int m; double want; } fl[] = {{q12, 19.6}, {q64, 32.2}, {q1024, 48.1}, {q4096, 54.5}};
        for (const F& f : fl) {
            const double r = requiredRejectionDb(f.m, std::nan(""), false);
            const double s_ = linkModeRequiredEsN0DbByIndex(f.m);
            check(std::fabs(r - f.want) < 0.05 && std::fabs(r - (s_ + channelizer::kInterferenceMarginDb)) < 1e-9,
                  "floor = required Es/N0 + 16.3 dB", r);
        }
        check(highestRequiredMode({q12, q4096, q64}) == q4096 && highestRequiredMode({}) == -1,
              "the highest mode of a set is the one with the highest required Es/N0");

        // A keep-out just above the band (refused today at 30 dB).
        auto ko = [&](const std::vector<int>& modes, double level, bool cap) {
            CarrierSpec k = makeSpec(500, 6500, 46.875, 0.0025);
            k.keep_out.push_back({6700, 7500});
            if (!std::isnan(level)) k.keep_out_level_db.push_back(level);
            k.modes = modes;
            k.cap_modes = cap;
            return derivePlan(48000, k);
        };
        const CarrierPlan t0 = ko({}, std::nan(""), false);
        check(!t0.ok && t0.highest_mode == -1 && t0.max_mode_supported == -1, "no modes: today's 30 dB refuses it");
        check(!ko({q12}, std::nan(""), false).ok, "QPSK 1/2 with an unstated keep-out level keeps the 30 dB floor");
        const CarrierPlan weak = ko({q12}, -20.0, false);
        std::printf("  keep-out 20 dB under the carrier, QPSK 1/2: %s\n", weak.ok ? "planned" : weak.refusal.c_str());
        check(weak.ok && weak.highest_mode == q12 && weak.max_mode_supported == q12,
              "a keep-out stated 20 dB under the carrier needs little of QPSK 1/2");
        const CarrierPlan weak4k = ko({q4096}, -20.0, false);
        std::printf("  keep-out 20 dB under the carrier, 4096-QAM 9/10: %s\n", weak4k.ok ? "planned" : weak4k.refusal.c_str());
        check(!weak4k.ok && weak4k.refusal.find("cyclic prefix") != std::string::npos,
              "the same keep-out is refused for a fixed 4096-QAM 9/10 carrier");
        const CarrierPlan capped = ko({q12, q64, q1024, q4096}, -20.0, true);
        std::printf("  same, adaptive over four modes: %s, cap mode %d (highest %d)\n",
                    capped.ok ? "planned" : capped.refusal.c_str(), capped.max_mode_supported, capped.highest_mode);
        check(capped.ok && capped.highest_mode == q4096 && capped.max_mode_supported != q4096 &&
              capped.max_mode_supported >= 0, "an adaptive carrier is not refused: it reports the highest mode the filter supports");
        check(capped.ok && linkModeRequiredEsN0DbByIndex(capped.max_mode_supported) <
                  linkModeRequiredEsN0DbByIndex(q4096), "the cap is below the highest mode");
        check(!ko({999}, -20.0, false).ok, "an undefined mode index is refused");

        // Two keep-outs, a weak one near and a strong one farther. Each is judged at its own distance and
        // level: the filter that keeps the near one out removes the far one by more. The same level at the
        // near edge is refused from 0 dB on. What the plan accepts, the built filter keeps.
        {
            int accepted = 0, refused_near = 0;
            double worst = -999.0;
            const double levels[] = {-20.0, 0.0, 10.0, 20.0, 30.0, 40.0};
            for (double far_level : levels) {
                keepout::Case c;
                c.rate = 48000;
                c.spec = makeSpec(500, 6500, 46.875, 0.0025);
                c.spec.keep_out = {{6700, 7500}, {9000, 9800}};
                c.spec.keep_out_level_db = {-20.0, far_level};
                c.mode = q12;
                const std::string why = keepout::plan(c);
                CarrierSpec k = makeSpec(500, 6500, 46.875, 0.0025);
                k.keep_out.push_back({6700, 7500});
                k.keep_out_level_db = {far_level};
                k.modes = {q12};
                k.cap_modes = false;
                const bool near_ok = derivePlan(48000, k).ok;
                std::printf("  keep-outs -20 dB near, %+.0f dB far: %s; that level at the near edge: %s\n",
                            far_level, why.empty() ? "planned" : why.c_str(), near_ok ? "planned" : "refused");
                if (!near_ok) ++refused_near;
                if (!why.empty()) continue;
                ++accepted;
                for (size_t i = 0; i < c.spec.keep_out.size(); ++i) worst = std::max(worst, keepout::shortfallDb(c, i));
            }
            check(accepted == 6, "a strong keep-out farther away is judged at its own distance", double(accepted));
            check(refused_near == 5, "the same level at the near edge is refused", double(refused_near));
            check(worst <= 0.25, "the built filter keeps both floors", worst);
        }

        // A keep-out that needs little lies nearer than the band's own image: the image is still removed.
        for (const BandSegment& faint : {BandSegment{6700, 7500}, BandSegment{100, 300}}) {
            keepout::Case c;
            c.rate = 48000;
            c.spec = makeSpec(500, 6500, 46.875, 0.0025);
            c.spec.keep_out = {faint};
            c.spec.keep_out_level_db = {-20.0};
            c.mode = q12;
            const std::string why = keepout::plan(c);
            const double floor_db = requiredRejectionDb(q12, 0.0, false);
            check(why.empty() && -c.filt.rx_image_rejection_db >= floor_db - 1e-6,
                  "a weak keep-out leaves the band's own image its floor", -c.filt.rx_image_rejection_db);
        }

        // Two real-IF carriers: the gap each mode needs.
        auto pair = [&](double gap, const std::vector<int>& modes, bool cap, std::vector<CarrierPlan>* out) {
            CarrierSpec a = makeSpec(2000, 6000, 93.75, 0.0025);
            CarrierSpec b = makeSpec(6000 + gap, 10000 + gap, 93.75, 0.0025);
            a.modes = b.modes = modes;
            a.cap_modes = b.cap_modes = cap;
            std::vector<CarrierPlan> v = {derivePlan(48000, a), derivePlan(48000, b)};
            const std::string why = validateCarriersCapped(v, {}, {});
            if (out) *out = v;
            return why;
        };
        double g_q12 = -1, g_q1024 = -1;
        for (double g = 0; g <= 12000; g += 93.75) {
            if (g_q12 < 0 && pair(g, {q12}, false, nullptr).empty()) g_q12 = g;
            if (g_q1024 < 0 && pair(g, {q1024}, false, nullptr).empty()) g_q1024 = g;
            if (g_q12 >= 0 && g_q1024 >= 0) break;
        }
        std::printf("  two carriers, 2.5 ms prefix: smallest gap QPSK 1/2 %.2f Hz, 1024-QAM 8/9 %.2f Hz\n", g_q12, g_q1024);
        check(g_q12 >= 0 && (g_q1024 < 0 || g_q1024 > g_q12), "a higher mode needs a wider gap");
        if (g_q12 >= 0) {
            std::vector<CarrierPlan> v;
            check(pair(g_q12, {q1024}, false, &v) != "", "fixed 1024-QAM 8/9 at QPSK's gap is refused");
            const std::string capmsg = pair(g_q12, {q12, q64, q1024}, true, &v);
            check(capmsg.empty() && v.size() == 2 && v[0].max_mode_supported >= 0 &&
                  linkModeRequiredEsN0DbByIndex(v[0].max_mode_supported) < linkModeRequiredEsN0DbByIndex(q1024),
                  "the same gap with a cap: accepted, and max_mode_supported is below the top mode");
            if (v.size() == 2) std::printf("  capped at QPSK's gap: carrier 1 supports mode %d, %.1f dB, from %s\n",
                                          v[0].max_mode_supported, v[0].achieved_rejection_db, v[0].limit_description.c_str());
        }
    }

    // ---- 10. iqDcTrackerCutoffHz ------------------------------------------
    {
        CarrierSpec st = makeSpec(-9000, 9000, 93.75, 0.004, CarrierRoute::IQPair);
        const CarrierPlan sp = derivePlan(48000, st);
        check(sp.ok && iqDcTrackerCutoffHz(sp) > 0.0 &&
              std::fabs(iqDcTrackerCutoffHz(sp) - iqDcTrackerCutoffHz(iqNearestUsedHz(sp))) < 1e-12,
              "a band that contains 0 Hz: the tracker cutoff is the router's for its nearest used subcarrier");
        const CarrierPlan one = derivePlan(48000, makeSpec(3000, 9000, 93.75, 0.005, CarrierRoute::IQPair));
        // Old: 0 (a one-sided band asked for no tracker). New: an eighth of the distance to
        // the nearest used subcarrier (3000 Hz -> 375 Hz), so the residual level is stated.
        check(one.ok && std::fabs(iqDcTrackerCutoffHz(one) - iqNearestUsedHz(one) / 8.0) < 1e-9 && iqDcTrackerCutoffHz(one) > 300.0,
              "a one-sided I/Q band asks for the tracker at an eighth of its nearest used subcarrier's distance from 0 Hz");
        check(iqDcTrackerCutoffHz(derivePlan(48000, makeSpec(500, 6500, 46.875, 0.0025))) == 0.0,
              "a real-IF plan asks for none");
    }

    // ---- 11. The I/Q imbalance image, the pair's DC cutoff, and the levels ---------------
    {
        const int m1024 = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
        const int m4096 = linkModeFor(Modulation::QAM4096, FECRate::Rate_9_10);
        auto mirrored = [&](int mode, double irr_db, const std::vector<double>& lv, std::vector<CarrierPlan>* out = nullptr,
                            bool cap = false) {
            CarrierSpec ta = makeSpec(2000, 8000, 93.75, 0.004, CarrierRoute::IQPair);
            CarrierSpec tb = makeSpec(-8000, -2000, 93.75, 0.004, CarrierRoute::IQPair);
            ta.modes = tb.modes = {mode};
            if (cap) { ta.modes = tb.modes = {mode, linkModeFor(Modulation::QAM64, FECRate::Rate_2_3)}; ta.cap_modes = tb.cap_modes = true; }
            if (irr_db > 0.0) ta.iq_image_rejection_db = tb.iq_image_rejection_db = irr_db;
            std::vector<CarrierPlan> v{derivePlan(48000, ta), derivePlan(48000, tb)};
            const std::string r = validateCarriersCapped(v, {0, 0}, lv);
            if (out) *out = v;
            return r;
        };
        // The default (52 dB, kIqImageRejectionDefaultDb) clears 1024-QAM 8/9 (48.1 dB needed)
        // and not 4096-QAM 9/10 (54.5 dB); a stated 58 dB clears both; 45 dB clears neither.
        check(mirrored(m1024, 0.0, {}).empty(), "mirrored pair, 1024-QAM 8/9, default image rejection: accepted");
        const std::string r4096 = mirrored(m4096, 0.0, {});
        std::printf("  mirrored 4096-QAM 9/10 at the default image rejection: [%s]\n", r4096.c_str());
        check(r4096.find("I/Q image") != std::string::npos && r4096.find("mirror of carrier") != std::string::npos,
              "mirrored pair, 4096-QAM 9/10, default image rejection: refused with the image sentence");
        check(mirrored(m4096, 58.0, {}).empty(), "mirrored pair, 4096-QAM 9/10, 58 dB stated: accepted");
        check(!mirrored(m1024, 45.0, {}).empty(), "mirrored pair, 1024-QAM 8/9, 45 dB stated: refused");
        check(kIqImageRejectionDefaultDb == 52.0 && derivePlan(48000, makeSpec(2000, 8000, 93.75, 0.004, CarrierRoute::IQPair)).iq_image_rejection_db == 52.0,
              "the plan carries the stated image rejection (default 52 dB)");
        // Levels: carrier 2 10 dB above carrier 1 lands its image 10 dB higher on carrier 1: 42 dB left.
        check(!mirrored(m1024, 0.0, {0.0, 10.0}).empty(), "mirrored pair, carrier 2 +10 dB: carrier 1's image is 10 dB higher, refused at 1024-QAM 8/9");
        // An adaptive pair is capped, not refused: the plan names the image as the limit.
        {
            std::vector<CarrierPlan> v;
            const std::string r = mirrored(m1024, 45.0, {}, &v, true);
            check(r.empty() && v[0].max_mode_supported != v[0].highest_mode &&
                  v[0].limit_description.find("I/Q image") != std::string::npos,
                  "adaptive mirrored pair at 45 dB: capped below 1024-QAM 8/9, limit named as the I/Q image");
        }
        // A carrier across 0 Hz images onto itself.
        {
            auto straddle = [&](double irr_db) {
                CarrierSpec s = makeSpec(-9000, 9000, 93.75, 0.004, CarrierRoute::IQPair);
                s.modes = {m1024};
                if (irr_db > 0.0) s.iq_image_rejection_db = irr_db;
                return validateCarriers({derivePlan(48000, s)}, {0});
            };
            check(straddle(0.0).empty(), "a carrier across 0 Hz, 1024-QAM 8/9, default image rejection: accepted");
            const std::string r = straddle(40.0);
            check(r.find("its own band across 0 Hz") != std::string::npos, "a carrier across 0 Hz at 40 dB: refused, its own image named");
        }
        // The image geometry the validator uses, as one public function (iqImageSourcePowerRel):
        // mirrored carriers on one pair, levels, a straddling carrier, and a carrier not on the pair.
        {
            CarrierSpec ta = makeSpec(2000, 8000, 93.75, 0.004, CarrierRoute::IQPair);
            CarrierSpec tb = makeSpec(-8000, -2000, 93.75, 0.004, CarrierRoute::IQPair);
            ta.modes = tb.modes = {m1024};
            const std::vector<CarrierPlan> mv{derivePlan(48000, ta), derivePlan(48000, tb)};
            check(mv[0].ok && mv[1].ok, "image geometry: mirrored plans derive");
            std::string src;
            check(std::fabs(iqImageSourcePowerRel(mv, {0, 0}, {}, 0, &src) - 1.0) < 1e-12 &&
                  src == "the mirror of carrier 2", "image geometry: a mirrored mate at no stated level is power 1, named");
            check(std::fabs(iqImageSourcePowerRel(mv, {0, 0}, {0.0, 10.0}, 0, &src) - 10.0) < 1e-9 &&
                  std::fabs(iqImageSourcePowerRel(mv, {0, 0}, {0.0, 10.0}, 1, nullptr) - 0.1) < 1e-9,
                  "image geometry: the mate's level over the victim's sets the power (+10 dB: 10 against carrier 1, 0.1 against carrier 2)");
            check(iqImageSourcePowerRel(mv, {0, 1}, {}, 0, &src) == 0.0 && src.empty(),
                  "image geometry: carriers on different pairs do not mirror onto each other");
            check(iqImageSourcePowerRel(mv, {}, {}, 0, &src) == 0.0 && src.empty(),
                  "image geometry: carriers with no pair key are not counted");
            check(iqImageSourcePowerRel(mv, {0, 0}, {}, 5, &src) == 0.0, "image geometry: an index past the plans is 0");
            // The validator's refusal is this power at the pair's rejection: 1024-QAM 8/9 needs 48.1 dB.
            const double irr = iqPairImageRejectionDb(mv, {0, 0}, 0);
            check(irr == kIqImageRejectionDefaultDb, "image geometry: the pair's rejection is the stated default");
            const double need = requiredRejectionDb(m1024, 0.0, false) + 10.0 * std::log10(iqImageSourcePowerRel(mv, {0, 0}, {0.0, 10.0}, 0, nullptr));
            check(need > irr && !validateCarriers(mv, {0, 0}, {0.0, 10.0}).empty(),
                  "image geometry: the rejection needed (R + 10 log10 of the power) above the pair's matches the validator's refusal");
            check(need - 10.0 < irr && validateCarriers(mv, {0, 0}, {}).empty(),
                  "image geometry: at equal levels the need is under the pair's rejection and the validator accepts");
            // The pair's figure is the lowest any carrier on it states, and 0 when one states none.
            std::vector<CarrierPlan> mw = mv;
            mw[1].iq_image_rejection_db = 45.0;
            check(iqPairImageRejectionDb(mw, {0, 0}, 0) == 45.0 && iqPairImageRejectionDb(mw, {0, 1}, 0) == kIqImageRejectionDefaultDb,
                  "image geometry: the pair's rejection is the lowest on the pair");
            // A straddling carrier images onto itself (power 1) and a mirrored mate adds to it.
            CarrierSpec ts = makeSpec(-9000, 9000, 93.75, 0.004, CarrierRoute::IQPair);
            ts.modes = {m1024};
            const std::vector<CarrierPlan> sv{derivePlan(48000, ts)};
            check(std::fabs(iqImageSourcePowerRel(sv, {0}, {}, 0, &src) - 1.0) < 1e-12 && src == "its own band across 0 Hz",
                  "image geometry: a carrier across 0 Hz images onto itself");
            CarrierSpec tm = makeSpec(3000, 6000, 46.875, 0.004, CarrierRoute::IQPair);
            tm.modes = {m1024};
            const std::vector<CarrierPlan> sm{sv[0], derivePlan(48000, tm)};
            check(std::fabs(iqImageSourcePowerRel(sm, {0, 0}, {}, 0, &src) - 2.0) < 1e-12 &&
                  src == "its own band across 0 Hz and the mirror of carrier 2",
                  "image geometry: its own band and a mirrored mate add, both named");
        }
        // The pair's tracker cutoff is the smallest any of its carriers asks for, and each carrier's
        // DC leak is judged at it, at the strongest carrier's level.
        {
            const CarrierPlan sa = derivePlan(48000, makeSpec(-3000, 3000, 93.75, 0.004, CarrierRoute::IQPair));
            const CarrierPlan sb = derivePlan(48000, makeSpec(5000, 11000, 93.75, 0.004, CarrierRoute::IQPair));
            check(sa.ok && sb.ok, "pair cutoff: both derive");
            const std::vector<CarrierPlan> pr{sa, sb};
            const double ca = iqDcTrackerCutoffHz(sa), cb = iqDcTrackerCutoffHz(sb);
            check(ca > 0.0 && ca < cb / 10.0, "pair cutoff: the straddling carrier asks for far less than the one-sided one");
            check(iqPairTrackerCutoffHz(pr, {0, 0}, 1) == ca && iqPairTrackerCutoffHz(pr, {0, 0}, 0) == ca,
                  "pair cutoff: both carriers on one pair run the smaller cutoff");
            check(iqPairTrackerCutoffHz(pr, {0, 1}, 1) == cb, "pair cutoff: on different pairs each runs its own");
            const double own = iqDcResidualAtCutoffRelDb(cb);
            const double judged = iqDcLeakRelDb(pr, {0, 0}, {}, 1);
            std::printf("  one-sided carrier beside a straddling one: own cutoff %.1f Hz leak %.1f dB, pair cutoff %.2f Hz leak %.1f dB\n",
                        cb, own, ca, judged);
            check(std::fabs((judged - own) - 20.0 * std::log10(cb / ca)) < 1e-9,
                  "pair cutoff: the one-sided carrier's DC leak is judged at the pair's cutoff (20 log10 of the ratio more)");
            check(std::fabs(iqDcLeakRelDb(pr, {0, 0}, {0.0, -20.0}, 1) - judged - 20.0) < 1e-9,
                  "DC leak: a carrier 20 dB under the strongest on its pair sees 20 dB more of the same offset");
            check(std::fabs(iqDcLeakRelDb(pr, {0, 0}, {0.0, 6.0}, 1) - judged) < 1e-9,
                  "DC leak: the strongest carrier on the pair is judged at its own level");
        }
    }

    // A mixed-mode pair: carrier 1 at 1024-QAM 8/9 beside carrier 2 at QPSK 1/2 (OFDM 12 kHz, FFT 128,
    // prefix 16, on a 48 kHz device). Carrier 2's transmit filter is judged with carrier 2's own
    // numerology and floor: the set is planned jointly, so carrier 2 owes carrier 1 the rejection of its
    // interpolation image that 1024-QAM 8/9 needs (48.1 dB plus the headroom), not its own 30 dB.
    {
        auto specOf = [&](double lo, double hi, int mode) {
            CarrierSpec sp = makeSpec(lo, hi, 93.75, 0.0013333);
            sp.modes = {mode};
            return sp;
        };
        const int hi_mode = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
        const int lo_mode = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
        const CarrierPlan pa = derivePlan(48000, specOf(2400.0, 9600.0, hi_mode));
        check(pa.ok, "mixed pair: carrier 1 derives");
        int first_ok = -1;
        double floor_b = 0.0;
        for (int g = 0; g <= 160 && first_ok < 0; ++g) {
            const double lo_b = 9600.0 + g * 93.75;
            std::vector<CarrierPlan> v{pa, derivePlan(48000, specOf(lo_b, lo_b + 7000.0, lo_mode))};
            if (!v[1].ok) break;
            if (validateCarriersCapped(v).empty()) { first_ok = g; floor_b = v[1].tx_image_floor_db; }
        }
        std::printf("  mixed pair, 1024-QAM 8/9 beside QPSK 1/2: smallest gap %d spacings; carrier 2's transmit image floor %.1f dB\n",
                    first_ok, floor_b);
        check(first_ok > 0, "mixed pair: some gap is accepted");
        check(floor_b >= 48.1 + static_cast<double>(channelizer::kTxImageHeadroomDb) - 1e-6,
              "mixed pair: the QPSK neighbor owes the 1024-QAM carrier 48.1 dB plus the headroom of its image", floor_b);
        // Three carriers: a far neighbor 30 dB louder than the receiver counts. Carrier 1 (1024-QAM 8/9)
        // with an equal neighbor just past the accepted gap and a +30 dB carrier behind it.
        {
            // On a 96 kHz device so all three fit: carrier 2 sits 60 spacings above carrier 1, and
            // carrier 3 behind carrier 2, equal in level to carrier 1 or 30 dB louder.
            const CarrierPlan qa = derivePlan(96000, specOf(2400.0, 9600.0, hi_mode));
            const double lo_b = 9600.0 + 60 * 93.75;
            const CarrierPlan qb = derivePlan(96000, specOf(lo_b, lo_b + 7000.0, lo_mode));
            auto trio = [&](int gc, double lvl) {
                const double lo_c = lo_b + 7000.0 + gc * 93.75;
                std::vector<CarrierPlan> v{qa, qb, derivePlan(96000, specOf(lo_c, lo_c + 7000.0, lo_mode))};
                if (!qa.ok || !qb.ok || !v[2].ok) return std::string("underivable");
                return validateCarriers(v, {}, {0.0, 0.0, lvl});
            };
            const std::string quiet = trio(40, 0.0), loud = trio(40, 30.0);
            std::printf("  three carriers, third 40 spacings behind the second: equal level '%s'; +30 dB '%s'\n",
                        quiet.c_str(), loud.c_str());
            check(quiet != "underivable" && loud != "underivable", "three carriers: derive");
            check(loud != quiet || !loud.empty(), "three carriers: a +30 dB carrier behind the nearest neighbor is judged");
        }
    }

    // Two I/Q routes on the same two channels in swapped order: (0,1) and (1,0) are ONE physical
    // pair, and the swapped route sees every frequency negated. The carriers are compared in one
    // frame for overlap, gap, image, and the DC level.
    {
        const int m1024 = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
        const int k01 = iqPairKey(0, 1), k10 = iqPairKey(1, 0);
        auto iq = [&](double lo, double hi) {
            CarrierSpec s = makeSpec(lo, hi, 93.75, 0.004, CarrierRoute::IQPair);
            s.modes = {m1024};
            return derivePlan(48000, s);
        };
        const CarrierPlan a = iq(2000, 8000), b_mirror = iq(-8000, -2000), b_same = iq(2000, 8000);
        check(a.ok && b_mirror.ok && b_same.ok, "swapped routes: the plans derive");
        // The same physical spectrum: carrier 2 at -8 to -2 kHz on (1,0) is at +2 to +8 kHz.
        const std::string phys = validateCarriers({a, b_mirror}, {k01, k10});
        check(phys.find("overlap in frequency") != std::string::npos &&
              phys.find("opposite order") != std::string::npos,
              "swapped routes: the same physical spectrum is refused as an overlap, saying why");
        check(!validateCarriers({a, b_same}, {k01, k01}).empty(),
              "swapped routes: the same band on one ordered route is still an overlap");
        // A partial overlap and a gap of zero, in the physical frame.
        const std::string part = validateCarriers({a, iq(-10000, -4000)}, {k01, k10});
        check(part.find("overlap in frequency") != std::string::npos,
              "swapped routes: a partial overlap in the physical frame is refused");
        const std::string zero = validateCarriers({a, iq(-12000, -8000)}, {k01, k10});
        check(zero.find("apart") != std::string::npos,
              "swapped routes: carriers touching in the physical frame fail the gap rule");
        // The image: the same baseband band on the two routes is the mirror of each other
        // physically (2 to 8 kHz and -8 to -2 kHz), so each carrier's image lands on the other.
        std::string src;
        check(std::fabs(iqImageSourcePowerRel({a, b_same}, {k01, k10}, {}, 0, &src) - 1.0) < 1e-12 &&
              src == "the mirror of carrier 2",
              "swapped routes: the same baseband band on the two routes puts each image on the other");
        check(iqImageSourcePowerRel({a, b_same}, {k01, k01}, {}, 0, &src) == 0.0,
              "swapped routes: the same band on one ordered route is no image source (it overlaps)");
        check(iqImageSourcePowerRel({a, b_mirror}, {k01, k10}, {}, 0, &src) == 0.0,
              "swapped routes: the mirrored baseband bands are not mirrors physically (they coincide)");
        check(iqPairImageRejectionDb({a, b_same}, {k01, k10}, 0) == kIqImageRejectionDefaultDb,
              "swapped routes: the pair's image rejection is one figure");
        check(validateCarriers({a, b_same}, {k01, k10}, {}).empty(),
              "swapped routes: equal levels, the image 52 dB down is under what 1024-QAM 8/9 needs");
        const std::string loud = validateCarriers({a, b_same}, {k01, k10}, {0.0, 10.0});
        check(loud.find("I/Q image") != std::string::npos &&
              validateCarriers({a, b_same}, {k01, k01}, {0.0, 10.0}).find("overlap") != std::string::npos,
              "swapped routes: a mate 10 dB louder pushes the image over the limit, as on one route");
        // A legitimate pair: carrier 2 at 10 to 16 kHz on (1,0) is at -16 to -10 kHz.
        const CarrierPlan far_b = iq(10000, 16000);
        check(far_b.ok && validateCarriers({a, far_b}, {k01, k10}).empty(),
              "swapped routes: carriers that do not collide after negation are accepted");
        const std::string far_why = validateCarriers({a, far_b}, {k01, k10});
        if (!far_why.empty()) std::printf("  legit swapped pair refused: %s\n", far_why.c_str());
        // Mirrored carriers on one ordered route behave as before.
        check(validateCarriers({a, b_mirror}, {k01, k01}, {}).empty() &&
              !validateCarriers({a, b_mirror}, {k01, k01}, {0.0, 10.0}).empty(),
              "swapped routes: mirrored bands on one ordered route: accepted at equal levels, refused at +10 dB");
        // The DC offset is at the converter: the level shift counts the strongest carrier on the
        // physical pair, while each ordered route runs its own tracker.
        const CarrierPlan sa = derivePlan(48000, makeSpec(-3000, 3000, 93.75, 0.004, CarrierRoute::IQPair));
        const CarrierPlan sb = derivePlan(48000, makeSpec(5000, 11000, 93.75, 0.004, CarrierRoute::IQPair));
        check(sa.ok && sb.ok, "swapped routes: the DC plans derive");
        const std::vector<CarrierPlan> dc{sa, sb};
        const double cb = iqDcTrackerCutoffHz(sb);
        check(iqPairTrackerCutoffHz(dc, {k01, k10}, 1) == cb,
              "swapped routes: each ordered route runs its own DC tracker");
        check(std::fabs(iqDcLeakRelDb(dc, {k01, k10}, {0.0, -20.0}, 1) - iqDcResidualAtCutoffRelDb(cb) - 20.0) < 1e-9,
              "swapped routes: a carrier 20 dB under the strongest on the physical pair sees 20 dB more DC");
    }

    // The balance estimate's settle table is a floor over the interval, and the start notice says what
    // is known and what is not.
    {
        // The worst of the measured runs (routing_test balance; flat imbalances, worst of nine, and the
        // 0.5 dB case alone at 120 and 240 s): the worst seed dips between points, 50.0 dB at 20 s and
        // 48.8 dB at 30 s.
        const struct { double s, db; } measured[] = {{2, 38.0}, {5, 43.8}, {10, 49.8}, {20, 50.0},
                                                      {30, 48.8}, {60, 55.2}, {120, 58.7}, {240, 55.2}};
        const std::vector<IqBalancePoint> table = iqBalanceReachTable();
        check(table.size() == 8, "balance table: one floor per measured second");
        bool rising = true, floor_ok = true;
        for (size_t k = 0; k < table.size(); ++k) {
            if (k > 0) rising = rising && table[k].seconds > table[k - 1].seconds && table[k].db >= table[k - 1].db;
            // The floor at a second is at most every measured worst figure from that second on.
            for (const auto& m : measured)
                if (m.s >= table[k].seconds) floor_ok = floor_ok && table[k].db <= m.db + 1e-9;
        }
        check(rising, "balance table: seconds rise and the floor never falls");
        check(floor_ok, "balance table: each figure is at most every measured worst figure from its second on");
        // Between measured seconds the floor holds the earlier figure (a step), so it is a floor over the
        // whole interval too: at every second the figure is at most the measured worst at every later
        // measured second.
        bool whole = true;
        for (double t = 2.0; t <= 240.0; t += 0.25)
            for (const auto& m : measured)
                if (m.s >= t) whole = whole && iqBalanceReachedDb(t) <= m.db + 1e-9;
        check(whole, "balance table: at every second from 2 to 240 the figure is at most every later measured worst figure");
        check(iqBalanceReachedDb(1.9) == 0.0 && iqBalanceReachedDb(2.0) == 38.0,
              "balance table: nothing is claimed under the first measured second");
        check(iqBalanceReachedDb(30.0) <= 48.8 && iqBalanceReachedDb(10.0) <= 48.8 && iqBalanceReachedDb(59.9) <= 48.8,
              "balance table: the 30 s dip (48.8 dB) pulls the 10 s and 20 s figures down and holds to 60 s",
              iqBalanceReachedDb(30.0));
        check(iqBalanceReachedDb(60.0) == 55.2 && iqBalanceReachedDb(1000.0) == 55.2,
              "balance table: 55.2 dB from 60 s, and the 240 s figure is held after");
        check(iqBalanceSettleSeconds(38.0) == 0.0 && iqBalanceSettleSeconds(38.5) == 5.0 &&
                  iqBalanceSettleSeconds(48.1) == 10.0 && iqBalanceSettleSeconds(49.0) == 60.0 &&
                  iqBalanceSettleSeconds(55.2) == 60.0 && iqBalanceSettleSeconds(55.3) < 0.0,
              "balance table: the settling second is the first whose floor reaches the requirement (49 dB: 60 s, not 11 s)");
        bool inverts = true;
        for (double db = 38.5; db <= 55.2; db += 0.1)
            inverts = inverts && iqBalanceReachedDb(iqBalanceSettleSeconds(db)) >= db - 1e-9;
        check(inverts, "balance table: at the settling second the floor has the requirement");

        const int m1024 = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
        const int m4096 = linkModeFor(Modulation::QAM4096, FECRate::Rate_9_10);
        const int qpsk = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
        auto iq = [&](double lo, double hi, int mode, bool adaptive) {
            CarrierSpec sp = makeSpec(lo, hi, 93.75, 0.004, CarrierRoute::IQPair);
            sp.modes = {mode};
            sp.cap_modes = adaptive;
            return derivePlan(48000, sp);
        };
        const CarrierPlan a = iq(-8000, -2000, m1024, false), b = iq(2000, 8000, m1024, false);
        check(a.ok && b.ok, "balance notice: the plans derive");
        const std::vector<std::string> n = iqBalanceStartNotices({a, b}, {0, 0}, {0.0, 0.0});
        std::printf("  notice, mirrored 1024-QAM 8/9 pair: %s\n", n.empty() ? "" : n[0].c_str());
        const double need = requiredRejectionDb(m1024, 0.0, false);
        check(n.size() == 2 && n[0].find("Carrier 1's I/Q image from the mirror of carrier 2 has to be " + fmtOne(need) + " dB down") == 0 &&
                  n[0].find("only after about 10 seconds of signal") != std::string::npos &&
                  n[0].find("If the imbalance is the same across the band") != std::string::npos &&
                  n[0].find("may never reach it") != std::string::npos && n[0].find("37.9 to 49.6 dB") != std::string::npos,
              "balance notice: the requirement, the time for a flat imbalance (10 s for 48.1 dB), and what is not known for a varying one");
        // A requirement past the measured four minutes does not get a time. 4096-QAM 9/10 needs 54.5 dB of
        // a mirror at its own level (60 s), and 57.5 dB of one 3 dB louder.
        const CarrierPlan c = iq(-8000, -2000, m4096, false), d = iq(2000, 8000, m4096, false);
        const double need4096 = requiredRejectionDb(m4096, 0.0, false);
        std::printf("  4096-QAM 9/10 needs %.1f dB of image rejection\n", need4096);
        check(c.ok && d.ok && need4096 < 55.2 && need4096 + 3.0 > 55.2, "balance notice: 4096-QAM 9/10 sits just under the table's end", need4096);
        const std::vector<std::string> n1 = iqBalanceStartNotices({c, d}, {0, 0}, {0.0, 0.0});
        check(n1.size() == 2 && n1[0].find("only after about 60 seconds of signal") != std::string::npos,
              "balance notice: 4096-QAM 9/10 at equal levels is told about a minute");
        const std::vector<std::string> n2 = iqBalanceStartNotices({c, d}, {0, 0}, {0.0, 3.0});
        check(n2.size() == 2 && n2[0].find("only after more than four minutes of signal, if at all") != std::string::npos,
              "balance notice: a requirement above 55.2 dB says more than four minutes, if at all");
        // The mirror 10 dB louder needs 10 dB more of the victim.
        const std::vector<std::string> n3 = iqBalanceStartNotices({a, b}, {0, 0}, {0.0, 10.0});
        check(n3[0].find("has to be " + fmtOne(need + 10.0) + " dB down") != std::string::npos,
              "balance notice: a mirror 10 dB louder adds 10 dB to the requirement");
        const std::vector<std::string> sep = iqBalanceStartNotices({a, b}, {0, 1}, {0.0, 0.0});
        check(sep[0].empty() && sep[1].empty(), "balance notice: carriers on different pairs mirror nothing");
        const std::vector<std::string> lo = iqBalanceStartNotices({iq(-8000, -2000, qpsk, false), iq(2000, 8000, qpsk, false)}, {0, 0}, {});
        check(lo[0].empty() && lo[1].empty(), "balance notice: QPSK 1/2 needs less than the estimate has at once");
        const std::vector<std::string> ad = iqBalanceStartNotices({iq(-8000, -2000, m1024, true), b}, {0, 0}, {});
        check(ad[0].empty() && !ad[1].empty(), "balance notice: an adaptive carrier needs none, its fixed mirror does");
        // Swapped routes of one pair: the same baseband band on (0,1) and (1,0) are mirrors physically.
        const std::vector<std::string> sw = iqBalanceStartNotices({b, b}, {iqPairKey(0, 1), iqPairKey(1, 0)}, {});
        check(sw[0].find("the mirror of carrier 2") != std::string::npos, "balance notice: swapped routes of one pair mirror each other");
    }

    // A transmit filter whose length is forced is judged as built. Carrier 1 at 1024-QAM 8/9 beside
    // carrier 2 at 1024-QAM 8/9, at the smallest gap the plan accepts: a short forced filter on
    // carrier 1 leaves more of its image in carrier 2's band than the one the plan would size, and
    // the pair is refused with the forced length named; a long one is accepted as the plan's is.
    {
        const int hi_mode = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
        auto specOf = [&](double lo, double hi) {
            CarrierSpec sp = makeSpec(lo, hi, 93.75, 0.0013333);
            sp.modes = {hi_mode};
            return sp;
        };
        const CarrierPlan pa = derivePlan(48000, specOf(2400.0, 9600.0));
        check(pa.ok, "forced taps: carrier 1 derives");
        int first_ok = -1;
        for (int g = 0; g <= 200 && first_ok < 0; ++g) {
            const double lo_b = 9600.0 + g * 93.75;
            std::vector<CarrierPlan> v{pa, derivePlan(48000, specOf(lo_b, lo_b + 7000.0))};
            if (!v[1].ok) break;
            if (validateCarriersCapped(v).empty()) first_ok = g;
        }
        check(first_ok > 0, "forced taps: some gap is accepted");
        if (first_ok > 0) {
            const double lo_b = 9600.0 + first_ok * 93.75;
            const CarrierPlan pb = derivePlan(48000, specOf(lo_b, lo_b + 7000.0));
            std::vector<CarrierPlan> base{pa, pb};
            check(validateCarriersCapped(base).empty(), "forced taps: the unforced pair is accepted at its smallest gap");
            const size_t planned = base[0].forced_tx_taps;   // 0: nothing forced
            check(planned == 0, "forced taps: nothing is forced unless the caller says so");
            size_t refused_at = 0;
            std::string sentence;
            for (size_t taps : {5u, 9u, 17u, 33u, 65u, 129u}) {
                std::vector<CarrierPlan> v{pa, pb};
                v[0].forced_tx_taps = taps;
                const std::string why = validateCarriersCapped(v);
                std::printf("  forced %3zu taps on carrier 1 at gap %d spacings: %s\n", taps, first_ok,
                            why.empty() ? "accepted" : why.substr(0, 150).c_str());
                if (!why.empty() && refused_at == 0) { refused_at = taps; sentence = why; }
                if (refused_at) check(!why.empty() || taps > refused_at, "forced taps: sorted by length (info)");
            }
            check(refused_at > 0, "forced taps: a short forced transmit filter on carrier 1 is refused at the gap the plan accepted");
            check(sentence.find("set by hand to " + std::to_string(refused_at) + " taps") != std::string::npos &&
                  sentence.find("Carrier 1's transmit filter length") != std::string::npos,
                  "forced taps: the refusal names carrier 1's forced length as the cause");
            // The forced length is only a cause when it is carrier 1's: forced on the same carrier at a
            // length that is long enough is accepted like the unforced pair.
            std::vector<CarrierPlan> longer{pa, pb};
            longer[0].forced_tx_taps = 255;
            check(validateCarriersCapped(longer).empty(), "forced taps: a long forced filter is accepted at that gap");
        }
    }

    } // modes

    if (section("link")) {
    // ---- 12. A plan the link cannot be built on is refused here ---------
    // 63250..70750 Hz at 187.5 Hz: 39 carriers, 8 pilots, and a frame of 85
    // symbols against the 81 the pilot word covers. Half the spacing works.
    {
        CarrierSpec s = makeSpec(63250, 70750, 187.5, 0.0025);
        checkRefused("narrow plan, link", 192000, s, "85 symbols");
        const CarrierPlan p = derivePlan(192000, s);
        check(p.refusal.find("Set the subcarrier spacing to 93.75 Hz.") != std::string::npos,
              "the refusal names the spacing that works");
        const CarrierPlan h = derivePlanOfBand(192000, s);
        check(h.ok, "the band and numerology rules alone accept the same plan");
        check(!builderRefusal(h.ofdm).empty(), "and the link does not build on it");

        s.subcarrier_spacing_hz = 93.75;
        const CarrierPlan q = derivePlan(192000, s);
        checkAccepted("narrow plan at the named spacing", q, s);
        try {
            (void)makeCarrierLinkConfig(q.ofdm, CarrierModes{{27, 48}});
        } catch (const std::exception& e) {
            std::printf("    exception: %s\n", e.what());
            check(false, "the link builds at the named spacing");
        }
    }
    // Neither half nor a quarter helps here: at one pilot in 32 carriers (the
    // widest allowed), 31 carriers hold 4 pilots and four times as many hold 6.
    // The refusal names a band that works.
    {
        CarrierSpec s = makeSpec(65500, 68500, 93.75, 0.0025);
        s.pilot_spacing = 32;
        checkRefused("no spacing remedy", 192000, s, "the band has to be wider: ");
        const CarrierPlan p = derivePlan(192000, s);
        check(p.refusal.find("Set the subcarrier spacing") == std::string::npos,
              "no spacing is named where none works");
        for (const double divisor : {2.0, 4.0}) {
            CarrierSpec f = s;
            f.subcarrier_spacing_hz /= divisor;
            check(!derivePlan(192000, f).ok, "a finer spacing is refused too", divisor);
        }
        double lo = 0.0, hi = 0.0;
        const size_t at = p.refusal.find("wider: ");
        check(at != std::string::npos &&
                  std::sscanf(p.refusal.c_str() + at, "wider: %lf to %lf Hz is accepted.", &lo, &hi) == 2 &&
                  lo < 65500.0 && hi > 68500.0,
              "the wider band is named", hi - lo);
        s.segments.front() = {lo, hi};
        const CarrierPlan w = derivePlan(192000, s);
        check(w.ok && builderRefusal(w.ofdm).empty(), "the named band is accepted and builds");

        // Two segments: no band is worked out, the refusal only says wider.
        CarrierSpec two = makeSpec(65450, 66950, 93.75, 0.0025);
        two.segments.push_back({67050, 68550});
        two.pilot_spacing = 32;
        checkRefused("no spacing remedy, two segments", 192000, two,
                     "do not help; the band has to be wider.");

        // 1 to 4 kHz: about this middle nothing wider than 0 to 5 kHz exists,
        // and that holds 6 pilots too, so the refusal claims no band.
        s = makeSpec(1000, 4000, 93.75, 0.0025);
        s.pilot_spacing = 32;
        checkRefused("no remedy at all", 48000, s, "no wider band about the same middle was found");
    }
    // derivePlan() accepts exactly the plans a link can be built on.
    {
        size_t accepted = 0, refused_by_link = 0, disagree = 0, other_words = 0;
        size_t named = 0, named_refused = 0;
        const std::string lead = "Set the subcarrier spacing to ";
        for (const SweepPlan& p : sweepPlans(500)) {
            const CarrierPlan h = derivePlanOfBand(p.dev, p.spec);
            const CarrierPlan c = derivePlan(p.dev, p.spec);
            // A plan the band and numerology rules refuse, derivePlan()
            // refuses too.
            if (!h.ok) {
                if (c.ok) ++disagree;
                continue;
            }
            const std::string why = builderRefusal(h.ofdm);
            if (c.ok != why.empty()) ++disagree;
            if (c.ok) {
                ++accepted;
            } else {
                ++refused_by_link;
                if (c.refusal.compare(0, why.size(), why) != 0) ++other_words;
                const size_t at = c.refusal.find(lead);
                if (at != std::string::npos) {
                    ++named;
                    CarrierSpec s = p.spec;
                    s.subcarrier_spacing_hz = std::strtod(c.refusal.c_str() + at + lead.size(), nullptr);
                    if (!derivePlan(p.dev, s).ok) ++named_refused;
                }
            }
        }
        std::printf("  sweep: %zu accepted, %zu refused by the link, %zu of them named a spacing\n",
                    accepted, refused_by_link, named);
        check(named > 0 && named_refused == 0, "every spacing a refusal names is accepted",
              double(named_refused));
        check(disagree == 0, "derivePlan accepts exactly what the link builds on", double(disagree));
        check(other_words == 0, "a link refusal is in the builder's words", double(other_words));
        check(accepted >= 100 && refused_by_link >= 20, "the sweep holds both kinds",
              double(refused_by_link));
    }
    } // link

    if (section("keepout")) {
    // ---- a keep-out beyond the image or the alias edge ------------------
    {
        struct Fixed { uint32_t rate; double spacing, cp; int mode; BandSegment band, ko; double level; };
        const Fixed fixed[] = {
            {48000, 229.69, 0.001365, 22, {1154, 20296}, {22953, 24000}, 30.5},
            {384000, 51.72, 0.001582, 9, {1268, 13678}, {16354, 29497}, 37.9},
            {176400, 347.53, 0.000475, 0, {14300, 44511}, {58555, 65734}, 32.6},
        };
        for (const Fixed& f : fixed) {
            keepout::Case c;
            c.rate = f.rate;
            c.spec = makeSpec(f.band.f_low_hz, f.band.f_high_hz, f.spacing, f.cp);
            c.spec.keep_out = {f.ko};
            c.spec.keep_out_level_db = {f.level};
            c.mode = f.mode;
            const std::string why = keepout::plan(c);
            if (!why.empty()) {
                std::printf("  %u Hz keep-out %.0f Hz: refused: %s\n", f.rate, f.ko.f_low_hz, why.c_str());
                check(why.find("keeps the keep-out") != std::string::npos &&
                      why.find("dB short") != std::string::npos, "the refusal names the keep-out and the shortfall");
                continue;
            }
            const double s = keepout::shortfallDb(c, 0);
            uint64_t total = 0;
            const uint64_t ok = keepout::receiveBeside(c, 2.0, total);
            std::printf("  %u Hz keep-out %.0f Hz: accepted, %.1f dB short, codewords %llu/%llu\n", f.rate,
                        f.ko.f_low_hz, s, (unsigned long long)ok, (unsigned long long)total);
            check(s <= 0.25, "an accepted plan meets the keep-out's floor", s);
            check(total > 0 && ok >= total * 97 / 100, "and decodes beside the keep-out", double(total - ok));
        }
    }
    // 61 to 95.5 kHz above a station's own multiplex (mono, pilot, stereo, and RDS as keep-outs at their
    // levels): the image of the band sets the filters' length. Every mode is planned, the low ones too.
    {
        size_t planned = 0;
        double worst = -999.0;
        for (int mode = 0; mode < 44; ++mode) {
            keepout::Case c;
            c.rate = 192000;
            c.spec = makeSpec(61000, 95500, 93.75, 0.00133333);
            c.spec.keep_out = {{30, 15000}, {18900, 19100}, {23000, 53000}, {54600, 59400}};
            c.spec.keep_out_level_db = {13, -1, 7, -6};
            c.mode = mode;
            const std::string why = keepout::plan(c);
            if (!why.empty()) { std::printf("  above the multiplex, mode %d refused: %s\n", mode, why.c_str()); continue; }
            ++planned;
            for (size_t k = 0; k < c.spec.keep_out.size(); ++k) worst = std::max(worst, keepout::shortfallDb(c, k));
            if (mode == 0 || mode == 4 || mode == 11) {
                uint64_t total = 0;
                const uint64_t ok = keepout::receiveBeside(c, 2.0, total);
                std::printf("  above the multiplex, mode %d: %zu taps, codewords %llu/%llu\n", mode, c.filt.rx_narrow.taps.size(),
                            (unsigned long long)ok, (unsigned long long)total);
                check(total > 0 && ok == total, "a low mode decodes above the multiplex", double(total - ok));
            }
        }
        std::printf("  above the multiplex: %zu of 44 modes planned, worst %.2f dB\n", planned, worst);
        check(planned == 44, "every mode is planned above the multiplex", double(planned));
        const double most = requiredRejectionDb(43, 0.0, false);
        check(channelizer::kMostImageFloorDb >= most && channelizer::kMostImageFloorDb < most + 0.1, "the planner's highest image floor is the table's", most);
        check(worst <= 0.25, "and keeps each keep-out's own floor", worst);
    }
    // Two carriers with a loud keep-out behind the other one, or before it. The engine used to ask its
    // filter for the nearer signal's floor only (3 to 13 dB short of the keep-out's here).
    {
        struct Pair { uint32_t rate; double spacing, cp; int mode[2]; BandSegment band[2], ko[2]; double level[2]; };
        const Pair pairs[] = {
            {768000, 129.118, 0.00230282, {35, 7}, {{116482.4, 128617.9}, {90432.5, 108326.7}},
             {{153540.9, 172385.7}, {176187.5, 188732.1}}, {39.47, 10.31}},
            {1000000, 109.616, 0.0007473, {36, 34}, {{325893.1, 349248.7}, {364127.9, 386623.8}},
             {{254512.5, 266141.1}, {273669.0, 282069.2}}, {38.86, 20.69}},
        };
        for (const Pair& p : pairs) {
            keepout::Case c[2];
            std::vector<CarrierPlan> plans;
            for (int i = 0; i < 2; ++i) {
                c[i].rate = p.rate;
                c[i].spec = makeSpec(p.band[i].f_low_hz, p.band[i].f_high_hz, p.spacing, p.cp);
                c[i].spec.keep_out = {p.ko[0], p.ko[1]};
                c[i].spec.keep_out_level_db = {p.level[0], p.level[1]};
                c[i].spec.modes = {c[i].mode = p.mode[i]};
                plans.push_back(withReceiverPullIn(derivePlan(p.rate, c[i].spec)));
                check(plans.back().ok, "each carrier alone is planned");
            }
            const std::string why = validateCarriersCapped(plans, {}, {});
            if (!why.empty()) {
                std::printf("  %u Hz, two carriers: refused: %s\n", p.rate, why.c_str());
                // The two bands themselves may stand too close for this numerology; anything else names the keep-out.
                check((why.find("of the keep-out") != std::string::npos && why.find("dB short") != std::string::npos) ||
                          why.find("Hz between their bands") != std::string::npos,
                      "a refused pair names the keep-out and the shortfall");
                continue;
            }
            for (int i = 0; i < 2; ++i) {
                c[i].plan = plans[i];
                c[i].filt = planChannelFilters(keepout::engineRequestBeside(c[i], plans[1 - i]));
                check(c[i].filt.ok, "the engine's filter of an accepted pair is planned");
                double s = -999.0;
                for (size_t k = 0; k < 2; ++k) s = std::max(s, keepout::shortfallDb(c[i], k));
                std::printf("  %u Hz, two carriers, carrier %d: accepted, %.1f dB short, %zu taps\n", p.rate, i + 1, s,
                            c[i].filt.rx_narrow.taps.size());
                check(s <= 0.25, "beside another carrier the filter meets every keep-out's floor", s);
            }
        }
    }
    // Random plans: no accepted one whose built filter falls short of any keep-out's floor. The
    // second argument of the program sets the number of accepted plans.
    {
        const size_t want = argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 250;
        std::mt19937_64 rng(1);
        size_t accepted = 0, refused = 0, short_plans = 0, tried = 0;
        double worst = -999.0;
        while (accepted < want) {
            keepout::Case c = keepout::randomCase(rng);
            ++tried;
            if (!keepout::plan(c).empty()) { ++refused; continue; }
            ++accepted;
            double s = -999.0;
            for (size_t k = 0; k < c.spec.keep_out.size(); ++k)
                if (keepout::outsideBand(c.plan, c.spec.keep_out[k])) s = std::max(s, keepout::shortfallDb(c, k));
            worst = std::max(worst, s);
            if (s > 0.25) {
                ++short_plans;
                if (short_plans <= 8)
                    std::printf("  short by %.1f dB: try %zu, %u Hz, band %.0f to %.0f, mode %d, stop %.0f (%d), taps %zu\n",
                                s, tried, c.rate, c.spec.segments[0].f_low_hz, c.spec.segments[0].f_high_hz, c.mode,
                                c.filt.rx_stop_edge_hz, int(c.filt.rx_stop_source), c.filt.rx_narrow.taps.size());
            }
        }
        std::printf("  scan: %zu accepted, %zu refused, %zu short, worst %.2f dB\n", accepted, refused, short_plans, worst);
        check(short_plans == 0, "no accepted plan falls short of a keep-out's floor", double(short_plans));
    }
    } // keepout

    if (!known) {
        std::printf("band_plan_test: no section named %s\n", only.c_str());
        return 1;
    }
    if (g_fail) {
        std::printf("band_plan_test: %d check(s) FAILED\n", g_fail);
        return 1;
    }
    std::printf("band_plan_test: all checks passed\n");
    return 0;
}
