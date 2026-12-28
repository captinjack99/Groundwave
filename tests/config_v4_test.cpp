/**
 * @file config_v4_test.cpp
 * @brief Configuration file version 4: carriers and plans, the strict parser,
 *        and session persistence (loadSessionState / saveSessionState).
 *
 * Qt-free: it includes only app_state.hpp and config_json.hpp.
 */
#include "config_json.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool ok, const std::string& what) {
    if (ok) { ++g_pass; return; }
    ++g_fail;
    std::printf("  [FAIL] %s\n", what.c_str());
}

bool contains(const std::string& s, const std::string& part) {
    return s.find(part) != std::string::npos;
}

bool anyNote(const std::vector<std::string>& notes, const std::string& part) {
    for (const auto& n : notes) if (contains(n, part)) return true;
    return false;
}

void checkContains(const std::string& s, const std::string& part, const std::string& what) {
    if (contains(s, part)) { ++g_pass; return; }
    ++g_fail;
    std::printf("  [FAIL] %s\n         message was: %s\n         expected to contain: %s\n",
                what.c_str(), s.c_str(), part.c_str());
}

/** The two figures of the planner's gap sentence "... are A Hz apart; the
 *  receive filters need at least N Hz ...": the distance between the occupied
 *  bands and the least the receive filters need. False when the sentence is
 *  not of that form. The figures are the planner's own, so a test gates the
 *  relation between them and what the check then accepts, never the digits. */
bool gapFigures(const std::string& msg, double& apart, double& needed) {
    const std::string mid = " Hz apart; the receive filters need at least ";
    const size_t at = msg.find(mid);
    if (at == std::string::npos) return false;
    const size_t start = msg.rfind(' ', at - 1);
    if (start == std::string::npos) return false;
    apart = std::atof(msg.substr(start + 1, at - start - 1).c_str());
    needed = std::atof(msg.c_str() + at + mid.size());
    return apart > 0.0 && needed > 0.0;
}

// ---- comparison of every persisted field --------------------------------

bool eqOFDM(const OFDMParams& a, const OFDMParams& b) {
    if (a.fft_size != b.fft_size || a.cyclic_prefix != b.cyclic_prefix ||
        a.modulation != b.modulation || a.pilot_spacing != b.pilot_spacing ||
        a.pilot_boost_db != b.pilot_boost_db || a.dc_null != b.dc_null ||
        a.sample_rate != b.sample_rate || a.guard_left != b.guard_left ||
        a.guard_right != b.guard_right || a.target_bw_hz != b.target_bw_hz ||
        a.cp_window_taper_pct != b.cp_window_taper_pct ||
        a.papr_reserve_fraction != b.papr_reserve_fraction ||
        a.cp_samples != b.cp_samples || a.normalize_level != b.normalize_level ||
        a.explicit_runs.size() != b.explicit_runs.size())
        return false;
    for (size_t i = 0; i < a.explicit_runs.size(); ++i)
        if (a.explicit_runs[i].first_freq != b.explicit_runs[i].first_freq ||
            a.explicit_runs[i].count != b.explicit_runs[i].count)
            return false;
    return true;
}

bool eqSegs(const std::vector<BandSegment>& a, const std::vector<BandSegment>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i].f_low_hz != b[i].f_low_hz || a[i].f_high_hz != b[i].f_high_hz) return false;
    return true;
}

// The stated keep-out levels, one per keep-out entry; a missing entry and NaN are the same.
bool eqLevels(const CarrierSpec& a, const CarrierSpec& b) {
    const auto at = [](const CarrierSpec& s, size_t i) {
        return i < s.keep_out_level_db.size() ? s.keep_out_level_db[i] : std::nan("");
    };
    for (size_t i = 0; i < a.keep_out.size(); ++i) {
        const double x = at(a, i), y = at(b, i);
        if (std::isnan(x) != std::isnan(y) || (!std::isnan(x) && x != y)) return false;
    }
    return true;
}

bool eqSpec(const std::optional<CarrierSpec>& a, const std::optional<CarrierSpec>& b) {
    if (a.has_value() != b.has_value()) return false;
    if (!a.has_value()) return true;
    return eqSegs(a->segments, b->segments) && eqSegs(a->keep_out, b->keep_out) &&
           a->subcarrier_spacing_hz == b->subcarrier_spacing_hz &&
           a->cp_duration_s == b->cp_duration_s && a->route == b->route &&
           a->center_hz == b->center_hz &&
           a->cfo_acquisition_range_hz == b->cfo_acquisition_range_hz &&
           a->pilot_spacing == b->pilot_spacing && a->pilot_boost_db == b->pilot_boost_db &&
           a->iq_image_rejection_db == b->iq_image_rejection_db && eqLevels(*a, *b);
}

bool eqFrame(const FrameParams& a, const FrameParams& b) {
    return a.fec_rate == b.fec_rate && a.preamble_interval == b.preamble_interval;
}

bool eqCarriers(const AppState& a, const AppState& b, std::string& why) {
    auto bad = [&](const char* w) { why = w; return false; };
    if (!eqOFDM(a.ofdm, b.ofdm)) return bad("carrier 1 ofdm");
    if (!eqFrame(a.frame, b.frame)) return bad("carrier 1 frame");
    if (a.modem.center_freq != b.modem.center_freq) return bad("carrier 1 center");
    if (!eqSpec(a.plan1, b.plan1)) return bad("carrier 1 plan");
    if (a.carrier2.enabled != b.carrier2.enabled) return bad("carrier 2 enabled");
    if (a.carrier2.enabled) {
        if (!eqOFDM(a.carrier2.ofdm, b.carrier2.ofdm)) return bad("carrier 2 ofdm");
        if (!eqFrame(a.carrier2.frame, b.carrier2.frame)) return bad("carrier 2 frame");
        if (a.carrier2.center_hz != b.carrier2.center_hz) return bad("carrier 2 center");
        if (a.carrier2.stream_mask != b.carrier2.stream_mask) return bad("carrier 2 streams");
        if (!eqSpec(a.carrier2.plan, b.carrier2.plan)) return bad("carrier 2 plan");
    }
    return true;
}

bool eqModem(const ModemConfig& a, const ModemConfig& b) {
    return a.sample_rate == b.sample_rate && a.center_freq == b.center_freq &&
           a.signal_bw == b.signal_bw && a.lpf_taps == b.lpf_taps &&
           a.tx_lpf_taps == b.tx_lpf_taps &&
           a.enable_afc == b.enable_afc && a.enable_rx_squelch == b.enable_rx_squelch &&
           a.enable_dc_blocker == b.enable_dc_blocker &&
           a.enable_iq_balance == b.enable_iq_balance &&
           a.dc_blocker_cutoff_hz == b.dc_blocker_cutoff_hz && a.rx_gain_db == b.rx_gain_db &&
           a.agc.target_rms == b.agc.target_rms && a.agc.attack_ms == b.agc.attack_ms &&
           a.agc.release_ms == b.agc.release_ms && a.agc.max_gain == b.agc.max_gain &&
           a.agc.max_step_db == b.agc.max_step_db && a.agc.block_size == b.agc.block_size &&
           a.squelch.open_threshold_db == b.squelch.open_threshold_db &&
           a.squelch.close_threshold_db == b.squelch.close_threshold_db &&
           a.enable_resampler == b.enable_resampler &&
           a.ofdm_sample_rate == b.ofdm_sample_rate && a.tx_sample_rate == b.tx_sample_rate &&
           a.rx_sample_rate == b.rx_sample_rate;
}

// ---- state builders -----------------------------------------------------

CarrierSpec makeSpec(double lo, double hi, double spacing, double cp,
                     CarrierRoute route = CarrierRoute::RealIF) {
    CarrierSpec s;
    s.segments.push_back({lo, hi});
    s.subcarrier_spacing_hz = spacing;
    s.cp_duration_s = cp;
    s.route = route;
    return s;
}

/** Give carrier 1 a plan: numerology and center from derivePlan(). */
void setPlan1(AppState& a, const CarrierSpec& spec) {
    const CarrierPlan p = derivePlan(a.modem.sample_rate, spec);
    if (!p.ok) { std::printf("  test setup: plan refused: %s\n", p.refusal.c_str()); ++g_fail; }
    detail::applyPlanNumerology(a.ofdm, p.ofdm);
    a.modem.center_freq = static_cast<float>(p.center_hz);
    a.ofdm.target_bw_hz = a.modem.signal_bw;
    a.plan1 = spec;
}

void setPlan2(AppState& a, const CarrierSpec& spec) {
    const CarrierPlan p = derivePlan(a.modem.sample_rate, spec);
    if (!p.ok) { std::printf("  test setup: plan refused: %s\n", p.refusal.c_str()); ++g_fail; }
    detail::applyPlanNumerology(a.carrier2.ofdm, p.ofdm);
    a.carrier2.center_hz = p.center_hz;
    a.carrier2.plan = spec;
}

/** A guard-based two-carrier state with non-default values everywhere. */
std::unique_ptr<AppState> twoCarriersNoPlans() {
    auto a = std::make_unique<AppState>();
    // Carrier 1 at 5 kHz and carrier 2 at 18 kHz: the receive filters need 5,315.6 Hz
    // between the bands at this numerology (measured by stepping carrier 2 up in 100 Hz
    // steps), and the bands are 6,903 Hz apart.
    a->modem.center_freq = 5000.f;
    a->modem.signal_bw = 6000.f;
    a->ofdm.target_bw_hz = 6000.f;
    // 93.75 Hz spacing: the stream air interface needs 8 pilots or more and a
    // frame of at most 81 symbols, which 6 kHz at 187.5 Hz does not give.
    a->ofdm.fft_size = 512;
    a->ofdm.modulation = Modulation::QAM16;
    a->ofdm.cyclic_prefix = CyclicPrefix::CP_1_16;
    a->ofdm.pilot_spacing = 7;
    a->ofdm.pilot_boost_db = 4.5f;
    a->ofdm.cp_window_taper_pct = 10.f;
    a->ofdm.papr_reserve_fraction = 0.125f;
    a->ofdm.normalize_level = true;
    a->frame.fec_rate = FECRate::Rate_3_4;
    a->frame.preamble_interval = 40;
    a->plan1.reset();

    CarrierState& c = a->carrier2;
    c.enabled = true;
    c.ofdm.fft_size = 512;
    c.ofdm.modulation = Modulation::QAM64;
    c.ofdm.cyclic_prefix = CyclicPrefix::CP_1_32;
    c.ofdm.pilot_spacing = 6;
    c.ofdm.pilot_boost_db = 2.5f;
    c.ofdm.dc_null = false;
    c.ofdm.sample_rate = 48000;
    c.ofdm.target_bw_hz = 8000.f;
    c.ofdm.cp_window_taper_pct = 5.f;
    c.ofdm.papr_reserve_fraction = 0.25f;
    c.ofdm.normalize_level = false;
    c.frame.fec_rate = FECRate::Rate_2_3;
    c.frame.preamble_interval = 25;
    c.center_hz = 18000.0;
    c.stream_mask = 0x6;   // streams 1 and 2
    a->stream_configs[0].enabled = true;
    a->stream_configs[1].enabled = true;
    a->stream_configs[2].enabled = true;
    return a;
}

std::unique_ptr<AppState> twoCarriersWithPlans() {
    auto a = twoCarriersNoPlans();
    a->modem.signal_bw = 7000.f;
    a->ofdm.modulation = Modulation::QAM64;
    CarrierSpec s1 = makeSpec(500, 6500, 46.875, 0.0025);
    setPlan1(*a, s1);
    a->ofdm.target_bw_hz = a->modem.signal_bw;

    // Carrier 1 ends at 6500 Hz. With carrier 2 at 10000 to 16000 Hz and its range of
    // 150 Hz the bands were 3,396.88 Hz apart and the receive filters asked for
    // 3,771.88 Hz between them at this numerology (the sentence, measured), so
    // carrier 2 starts at 11000 Hz: 4,396.88 Hz apart.
    CarrierSpec s2 = makeSpec(11000, 17000, 46.875, 0.0025);
    s2.center_hz = 14000.0;
    s2.cfo_acquisition_range_hz = 150.0;
    s2.pilot_spacing = 6;
    s2.pilot_boost_db = 2.5f;
    a->carrier2.ofdm = OFDMParams{};
    a->carrier2.ofdm.modulation = Modulation::QAM64;
    a->carrier2.ofdm.cyclic_prefix = CyclicPrefix::CP_1_32;
    a->carrier2.ofdm.cp_window_taper_pct = 5.f;
    a->carrier2.ofdm.papr_reserve_fraction = 0.25f;
    a->carrier2.ofdm.normalize_level = true;
    setPlan2(*a, s2);
    return a;
}

bool sameDocument(const AppState& a, const AppState& b) {
    return serializeConfig(a) == serializeConfig(b);
}

// ---- file helpers ---------------------------------------------------------

const char* kTmp = "config_v4_test_tmp.json";

void writeFile(const std::string& path, const std::string& text) {
    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    f.write(text.data(), static_cast<std::streamsize>(text.size()));
}

std::string readFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

std::string v4(const std::string& carriers, const std::string& extra = "") {
    return "{\"version\":4,\"device\":{\"sample_rate\":48000},\"carriers\":[" + carriers +
           "]" + (extra.empty() ? "" : "," + extra) + "}";
}

/** Load `json` into a fresh non-default state; return the result and check
 *  that a refusal left the state exactly as it was. */
bool refused(const std::string& json, const std::string& must_contain, const std::string& what) {
    AppState s;
    s.tx_gain_db = -4.f;
    s.modem.center_freq = 9000.f;
    s.tx_enabled = true;                 // a refusal must not even clear this
    const std::string before = serializeConfig(s);
    std::vector<std::string> notes;
    std::string refusal;
    const bool ok = loadConfigDocument(json, s, notes, refusal);
    check(!ok, what + ": refused");
    if (ok) return false;
    checkContains(refusal, must_contain, what + ": message");
    check(serializeConfig(s) == before && s.tx_enabled, what + ": nothing applied");
    return true;
}

// =========================================================================
// Tests
// =========================================================================

void testRoundTripNoPlans() {
    std::printf("\n=== round trip, two carriers, no plans ===\n");
    auto a = twoCarriersNoPlans();
    const std::string json = serializeConfig(*a);
    check(contains(json, "\"version\":5"), "writes version 5");

    AppState b;
    std::vector<std::string> notes;
    std::string refusal;
    check(loadConfigDocument(json, b, notes, refusal), "loads: " + refusal);
    std::string why;
    check(eqCarriers(*a, b, why), "every carrier field equal (" + why + ")");
    check(eqModem(a->modem, b.modem), "modem fields equal");
    check(!b.plan1.has_value() && !b.carrier2.plan.has_value(), "no plans appear");
    check(b.carrier1StreamMask() == 0x1u, "carrier 1 carries the enabled stream carrier 2 does not claim");
    check(sameDocument(*a, b), "re-serialized document is identical");
    // The test state carries preamble_interval 40 and 25: the one note a file
    // this build wrote may produce (the field is read but no longer used).
    check(notes.size() == 1 && contains(notes[0], "preamble_interval is not used") &&
          contains(notes[0], "1 s"),
          "a non-default preamble_interval is the only note, and names the fixed 1 s cadence");
    for (const auto& n : notes) std::printf("    note: %s\n", n.c_str());
    {
        AppState d;
        std::vector<std::string> dn;
        std::string dr;
        check(loadConfigDocument(serializeConfig(d), d, dn, dr) && dn.empty(),
              "a default preamble_interval gives no note");
    }
}

void testRoundTripPlans() {
    std::printf("\n=== round trip, two carriers, with plans ===\n");
    auto a = twoCarriersWithPlans();
    check(a->plan1.has_value() && a->carrier2.plan.has_value(), "test state has two plans");
    const std::string json = serializeConfig(*a);
    check(contains(json, "\"plan\""), "the plan is written");
    {
        const JsonValue root = JsonReader::parse(json);
        const JsonValue& c0 = root.at("carriers").arr.at(0);
        check(c0.has("plan") && !c0.has("fft_size") && !c0.has("center_hz") && !c0.has("sample_rate"),
              "a planned carrier writes the plan, not the numerology it derives");
    }

    AppState b;
    std::vector<std::string> notes;
    std::string refusal;
    const bool loaded_plans = loadConfigDocument(json, b, notes, refusal);
    check(loaded_plans, "loads: " + refusal);
    std::string why;
    check(eqCarriers(*a, b, why), "every carrier field equal (" + why + ")");
    check(b.carrier2.ofdm.explicit_runs.size() == a->carrier2.ofdm.explicit_runs.size() &&
          !b.ofdm.explicit_runs.empty(), "run lists were derived at load");
    check(b.plan1->segments.size() == 1 && b.carrier2.plan->center_hz.value_or(0) == 14000.0,
          "optional center kept for carrier 2, unset for carrier 1");
    check(!b.plan1->center_hz.has_value(), "carrier 1 center stays unset");
    check(sameDocument(*a, b), "re-serialized document is identical");
    for (const auto& n : notes)
        if (!contains(n, "preamble_interval is not used")) check(false, "unexpected note: " + n);

    // One carrier with a plan, a keep-out, two segments, and an I/Q route.
    AppState c;
    // The keep-out 4000 to 4500 Hz lies in the notch between the second and third
    // segments, on subcarriers the carrier does not use; the plan keeps it and notes
    // that the channel filter does not remove it.
    CarrierSpec s = makeSpec(-9000, -1000, 93.75, 0.001, CarrierRoute::IQPair);
    s.segments.push_back({2000, 3900});
    s.segments.push_back({4600, 9000});
    s.keep_out.push_back({4000, 4500});
    s.cfo_acquisition_range_hz = 300.0;
    setPlan1(c, s);
    const std::string j2 = serializeConfig(c);
    AppState d;
    notes.clear();
    const bool loaded_iq = loadConfigDocument(j2, d, notes, refusal);
    check(loaded_iq, "I/Q plan with keep-out loads: " + refusal);
    // Plan notes are not load corrections; they come with the plan itself.
    const CarrierPlan notch_plan = derivePlan(c.modem.sample_rate, s);
    bool notch_noted = false;
    for (const auto& n : notch_plan.notes) notch_noted = notch_noted || contains(n, "does not remove it");
    check(notch_plan.ok && notch_noted, "the plan of the notched I/Q carrier carries the notch note");
    check(eqCarriers(c, d, why), "I/Q plan round trip (" + why + ")");
    check(d.plan1.has_value() && d.plan1->route == CarrierRoute::IQPair &&
          d.plan1->keep_out.size() == 1 && d.plan1->segments.size() == 3,
          "route, keep-out and segments kept");
    check(!d.carrier2.enabled, "one carrier in the file leaves carrier 2 off");
}

void testKeyWalk() {
    std::printf("\n=== a saved file holds no key that is not read back ===\n");
    for (int variant = 0; variant < 2; ++variant) {
        auto a = variant == 0 ? twoCarriersNoPlans() : twoCarriersWithPlans();
        a->presets[7].setName("MyCustom");
        a->presets[7].valid = true;
        a->presets[7].ofdm.fft_size = 512;
        a->stream_configs[3].enabled = true;
        const std::string json = serializeConfig(*a);
        bool parsed = false;
        std::string err;
        const JsonValue root = JsonReader::parse(json, &parsed, &err);
        check(parsed, "own output parses: " + err);
        AppState b;
        std::vector<std::string> notes;
        std::string refusal;
        check(loadConfigDocument(json, b, notes, refusal), "loads: " + refusal);
        size_t unread = 0;
        for (const auto& n : notes)
            if (contains(n, "ignored a key")) { ++unread; std::printf("    %s\n", n.c_str()); }
        check(unread == 0, variant == 0 ? "no unread key (guard-based)" : "no unread key (planned)");
        check(root.obj.size() > 8, "the document has its sections");
    }
    // The walk does catch an unread key.
    AppState s;
    std::vector<std::string> notes;
    std::string refusal;
    check(loadConfigDocument(v4("{\"florp\":1}"), s, notes, refusal), "unknown key loads");
    bool found = false;
    for (const auto& n : notes) found = found || contains(n, "carriers[0].florp");
    check(found, "an unknown key is listed with its path");
}

void testOldVersions() {
    std::printf("\n=== version 3 and version 2 fixtures ===\n");
    // A version-3 file as the previous build wrote it, values chosen away from
    // the defaults. The previous loader assigned exactly these values.
    const std::string v3 = R"({"version":3,"active_preset":3,"tx_enabled":true,"tx_gain_db":-6.5,
"ofdm":{"fft_size":512,"modulation":"QAM64","cyclic_prefix":"1/16","pilot_spacing":6,
 "pilot_boost":4.5,"dc_null":false,"sample_rate":48000,"guard_left":176,"guard_right":176,
 "cp_window_pct":10,"papr_reserve":0.125},
"frame":{"fec_rate":"3/4","preamble_interval":40},
"modem":{"sample_rate":48000,"center_freq":12500,"signal_bw":15000,"lpf_taps":129,"tx_lpf_taps":129,
 "enable_rs_outer":false,"enable_afc":true,"enable_rx_squelch":true,"enable_dc_blocker":false,
 "enable_iq_balance":true,"dc_blocker_cutoff_hz":7.5,"rx_gain_db":3.5,"agc_target_rms":0.3,
 "agc_attack_ms":4,"agc_release_ms":60,"agc_max_gain":50,"agc_max_step_db":0.75,
 "agc_block_size":128,"squelch_open_db":-45,"squelch_close_db":-50,"enable_resampler":false,
 "ofdm_sample_rate":0,"tx_sample_rate":0,"rx_sample_rate":0},
"hier":{"enabled":false,"mode":0,"alpha":2.5,"hp_bits":2,"lp_bits":2},
"link_budget":{"tx_power_w":5,"tx_gain_db":3,"rx_gain_db":2,"cable_loss_db":1.5,"freq_mhz":146,
 "tx_height_m":20,"rx_height_m":3,"terrain_idx":1,"nf_db":6,"margin_db":4},
"alarms":{"snr_low_db":9,"ber_high":0.0001,"evm_high_pct":25,"level_low_db":-50,"level_high_db":-6,
 "agc_ripple_db":5,"alarm_sync_loss":false,"alarm_audio_clip":true,"alarm_agc_pump":false},
"streams":[{"enabled":true,"name":"Voice","bitrate_bps":24000,"weight":2,"channels":1,"frame_ms":20,
 "sample_rate":48000,"source":"file","tone_freq_hz":800,"tone_amplitude":0.25,"file_path":"a.wav",
 "input_device":2,"input_device_name":"Mic","opus_dred_frames":4,"app":1,"mid_side_split":0.5}],
"presets":[{"name":"Mine","valid":true,"fft_size":1024,"modulation":"QAM16","cyclic_prefix":"1/8",
 "pilot_spacing":8,"pilot_boost":3,"dc_null":true,"sample_rate":48000,"guard_left":0,
 "guard_right":0,"cp_window_pct":0,"papr_reserve":0,"fec_rate":"1/2","preamble_interval":50,
 "center_freq":12000,"signal_bw":16000}]})";

    AppState s;
    // Start from a two-carrier, planned state: a version-3 file replaces it
    // with one guard-based carrier.
    auto pre = twoCarriersWithPlans();
    detail::copyConfigFields(s, *pre);
    std::vector<std::string> notes;
    std::string refusal;
    check(loadConfigDocument(v3, s, notes, refusal), "v3 loads: " + refusal);
    check(s.ofdm.fft_size == 512 && s.ofdm.modulation == Modulation::QAM64 &&
          s.ofdm.cyclic_prefix == CyclicPrefix::CP_1_16 && s.ofdm.pilot_spacing == 6 &&
          s.ofdm.pilot_boost_db == 4.5f && !s.ofdm.dc_null && s.ofdm.sample_rate == 48000 &&
          s.ofdm.guard_left == 176 && s.ofdm.guard_right == 176 &&
          s.ofdm.cp_window_taper_pct == 10.f && s.ofdm.papr_reserve_fraction == 0.125f,
          "v3 ofdm fields");
    check(s.ofdm.explicit_runs.empty() && s.ofdm.cp_samples == 0, "v3 carrier has no run list or CP length");
    check(s.frame.fec_rate == FECRate::Rate_3_4 && s.frame.preamble_interval == 40, "v3 frame fields");
    check(s.modem.center_freq == 12500.f && s.modem.signal_bw == 15000.f &&
          s.modem.lpf_taps == 129 && s.modem.tx_lpf_taps == 129 &&
          s.modem.enable_afc && s.modem.enable_rx_squelch && !s.modem.enable_dc_blocker &&
          s.modem.enable_iq_balance && s.modem.dc_blocker_cutoff_hz == 7.5f &&
          s.modem.rx_gain_db == 3.5f && s.modem.agc.target_rms == 0.3f &&
          s.modem.agc.attack_ms == 4.f && s.modem.agc.release_ms == 60.f &&
          s.modem.agc.max_gain == 50.f && s.modem.agc.max_step_db == 0.75f &&
          s.modem.agc.block_size == 128 && s.modem.squelch.open_threshold_db == -45.f &&
          s.modem.squelch.close_threshold_db == -50.f, "v3 modem fields");
    // The outer code is the mode's, not a setting: the old field is reported
    // like any key the loader does not read, and nothing else changes.
    check(anyNote(notes, "ignored a key this build does not read: modem.enable_rs_outer"),
          "v3 file: the removed outer-code switch is reported");
    check(s.active_preset_slot == 3 && s.tx_gain_db == -6.5f, "v3 active preset and gain");
    check(!s.tx_enabled, "v3 file asking for transmit on does not key the transmitter");
    check(s.link_budget.freq_mhz == 146.f && s.link_budget.terrain_idx == 1 &&
          s.alarm_thresh.snr_low_db == 9.f && !s.alarm_thresh.alarm_sync_loss, "v3 link budget, alarms");
    check(s.stream_configs[0].enabled && std::string(s.stream_configs[0].name) == "Voice" &&
          s.stream_configs[0].source == StreamAudioSource::File &&
          s.stream_configs[0].weight == 2.f && s.stream_configs[0].input_device == 2 &&
          std::string(s.stream_configs[0].file_path) == "a.wav" &&
          s.stream_configs[0].opus_dred_frames == 4 &&
          s.stream_configs[0].app == static_cast<OpusApplication>(1), "v3 stream 0");
    check(!anyNote(notes, "mid_side_split"), "v3 file: the old division of Mid and Side loads without a notice");
    check(serializeConfig(s).find("mid_side_split") == std::string::npos, "and is not written again");
    check(s.presets[0].valid && std::string(s.presets[0].name) == "Mine" &&
          s.presets[0].ofdm.fft_size == 1024 && s.presets[0].ofdm.modulation == Modulation::QAM16 &&
          s.presets[0].modem.center_freq == 12000.f && s.presets[0].modem.signal_bw == 16000.f,
          "v3 preset slot 0");
    check(!s.plan1.has_value() && !s.carrier2.enabled, "v3 lands in carrier 1 with no plan, carrier 2 off");
    bool tx_note = false;
    for (const auto& n : notes) tx_note = tx_note || contains(n, "transmit");
    check(tx_note, "the transmit request is reported in the notes");

    // Version 2: filter tap translation, no version key.
    AppState t;
    check(loadConfigDocument(R"({"version":2,"modem":{"lpf_taps":129,"tx_lpf_taps":0}})", t, notes, refusal),
          "v2 loads");
    check(t.modem.lpf_taps == 0 && t.modem.tx_lpf_taps == 1, "v2 129/0 -> auto/1");
    AppState u;
    check(loadConfigDocument(R"({"modem":{"lpf_taps":65}})", u, notes, refusal) && u.modem.lpf_taps == 65,
          "no version key reads as version 2");

    // The writer's version-3-era output (a v3 document with its own
    // tx_enabled key) loads; the repaired-range path still repairs.
    AppState r;
    check(loadConfigDocument(R"({"version":3,"ofdm":{"fft_size":300}})", r, notes, refusal) &&
          r.ofdm.fft_size == 256, "an out-of-range value is repaired, not refused");
    bool range_note = false;
    for (const auto& n : notes) range_note = range_note || contains(n, "fft_size");
    check(range_note, "the repair is listed");
}

void testPlanRefusal() {
    std::printf("\n=== plans that derivePlan refuses, and carrier checks ===\n");
    // Above Nyquist at 48 kHz.
    const CarrierSpec bad = makeSpec(30000, 40000, 46.875, 0.0025);
    const CarrierPlan p = derivePlan(48000, bad);
    check(!p.ok && !p.refusal.empty(), "setup: derivePlan refuses the plan");
    const std::string plan_json =
        "\"plan\":{\"segments\":[{\"low_hz\":30000,\"high_hz\":40000}],\"subcarrier_spacing_hz\":46.875,"
        "\"cp_duration_s\":0.0025}";
    // The carrier also carries numerology that would build: it must not be
    // used as a substitute.
    const std::string doc = v4("{" + plan_json + "}");
    refused(doc, p.refusal, "refused plan carries derivePlan's sentence");
    refused(doc, "Carrier 1", "refused plan names the carrier");
    AppState s;
    std::vector<std::string> notes;
    std::string refusal;
    const std::string two = v4(
        "{\"fft_size\":256,\"center_hz\":6000,\"signal_bw\":4000},"
        "{" + plan_json + ",\"streams\":[1]}");
    check(!loadConfigDocument(two, s, notes, refusal), "second carrier with a refused plan fails the load");
    checkContains(refusal, "Carrier 2", "names carrier 2");
    checkContains(refusal, p.refusal, "carries the sentence");
    check(!s.carrier2.enabled, "state untouched");

    // A plan beside its own derived numerology: refused, not merged.
    refused(v4("{\"fft_size\":256,\"plan\":{\"segments\":[{\"low_hz\":500,\"high_hz\":6500}],"
               "\"subcarrier_spacing_hz\":46.875,\"cp_duration_s\":0.0025}}"),
            "fft_size", "plan beside fft_size");
    // A plan with a missing required key.
    refused(v4("{\"plan\":{\"segments\":[{\"low_hz\":500,\"high_hz\":6500}],\"cp_duration_s\":0.0025}}"),
            "subcarrier_spacing_hz: missing", "plan missing spacing");

    // Overlapping carriers: validateCarriers' sentence.
    auto a = twoCarriersWithPlans();
    CarrierSpec s2 = makeSpec(3000, 9000, 46.875, 0.0025);
    setPlan2(*a, s2);
    const std::string overlap_msg = carriersProblem(*a);
    check(!overlap_msg.empty() && contains(overlap_msg, "overlap"), "setup: validateCarriers reports an overlap");
    // The writer refuses to write it...
    std::string err;
    check(!saveSessionState(*a, kTmp, err), "saving overlapping carriers is refused");
    checkContains(err, "overlap", "save message");
    std::remove(kTmp);
    // ...and a hand-made file with it is refused on load. Build the document
    // from a valid pair and move carrier 2.
    auto ok2 = twoCarriersWithPlans();
    std::string doc2 = serializeConfig(*ok2);
    const std::string from = "\"low_hz\":11000,\"high_hz\":17000";
    const size_t at = doc2.find(from);
    check(at != std::string::npos, "setup: carrier 2 segment in the document");
    if (at != std::string::npos) {
        doc2.replace(at, from.size(), "\"low_hz\":3000,\"high_hz\":9000");
        refused(doc2, "overlap", "overlapping carriers in a file");
    }
    // Carriers that do not overlap but sit too close for their receive filters:
    // the sentence names the gap the filters need, on save and on load.
    {
        auto close = twoCarriersWithPlans();
        // 3,546.88 Hz between the occupied edges; the receiver's pull-in
        // range (fs / (2 x symbol length) for each carrier) narrows the gap
        // the check sees to 3,504.92 Hz.
        setPlan2(*close, makeSpec(10000, 16000, 46.875, 0.0025));
        const std::string gap_msg = carriersProblem(*close);
        std::printf("  too close, real IF: %s\n", gap_msg.c_str());
        double apart = 0.0, needed = 0.0;
        check(gapFigures(gap_msg, apart, needed),
              "real-IF pair too close: the sentence names the gap and what the filters need");
        check(apart > 0.0 && needed > apart,
              "real-IF pair too close: the gap named is below what the filters need");
        if (needed > apart) {
            // Carrier 2 moved up by the shortfall plus 1 Hz is accepted; a
            // move by half the shortfall is still refused.
            const double move = needed - apart;
            auto shifted = twoCarriersWithPlans();
            setPlan2(*shifted, makeSpec(10000 + move + 1.0, 16000 + move + 1.0, 46.875, 0.0025));
            check(carriersProblem(*shifted).empty(),
                  "real-IF pair moved by the named shortfall is accepted: " +
                  carriersProblem(*shifted));
            setPlan2(*shifted, makeSpec(10000 + move * 0.5, 16000 + move * 0.5, 46.875, 0.0025));
            check(contains(carriersProblem(*shifted), "the receive filters need at least"),
                  "real-IF pair moved by half the shortfall is still refused");
        }
        std::string close_err;
        check(!saveSessionState(*close, kTmp, close_err), "saving carriers that are too close is refused");
        checkContains(close_err, "the receive filters need at least", "save message, too close");
        std::remove(kTmp);
        std::string doc3 = serializeConfig(*twoCarriersWithPlans());
        const std::string from3 = "\"low_hz\":11000,\"high_hz\":17000";
        const size_t at3 = doc3.find(from3);
        check(at3 != std::string::npos, "setup: carrier 2 segment in the document, too close");
        if (at3 != std::string::npos) {
            doc3.replace(at3, from3.size(), "\"low_hz\":10000,\"high_hz\":16000");
            refused(doc3, "the receive filters need at least", "carriers too close in a file");
        }
        // An I/Q pair, 6,093.75 Hz between the edges. Old rule: refused with "are 6008.04 Hz
        // apart; the receive filters need at least 9570.54 Hz between their bands", a gap
        // measured with a filter centered on the middle of the occupied band, which nothing
        // builds. carriersProblem() does not know which receive pair each carrier is on
        // (the plans carry no route), and carriers on two pairs do not interact, so it does
        // not judge the filters of I/Q carriers: it accepts the pair. With the pair given
        // (validateCarriers' second argument, covered in band_plan_test) the same bands on
        // one pair are refused.
        AppState iq;
        iq.modem.sample_rate = 48000;
        iq.carrier2.enabled = true;
        setPlan1(iq, makeSpec(-9000, -3000, 93.75, 0.001, CarrierRoute::IQPair));
        setPlan2(iq, makeSpec(3000, 9000, 93.75, 0.001, CarrierRoute::IQPair));
        const std::string iq_msg = carriersProblem(iq);
        std::printf("  too close, I/Q: [%s]\n", iq_msg.c_str());
        check(iq_msg.empty(), "I/Q pair 6093.75 Hz between edges: not judged without pair information: " + iq_msg);
        // The same pair moved to a gap that passes.
        setPlan2(iq, makeSpec(7000, 13000, 93.75, 0.001, CarrierRoute::IQPair));
        check(carriersProblem(iq).empty(), "the I/Q pair 10000 Hz apart is accepted: " + carriersProblem(iq));
        // Overlapping I/Q bands are still refused by the overlap rule.
        setPlan2(iq, makeSpec(-8000, -2000, 93.75, 0.001, CarrierRoute::IQPair));
        check(contains(carriersProblem(iq), "overlap"), "overlapping I/Q bands are refused: " + carriersProblem(iq));

        // With the receive routes in the state, two I/Q carriers on one pair of
        // channels are judged by the neighbor rule the real-IF carriers meet
        // (each receive filter is centered on its own band), so the pair may
        // share channels when the bands are far enough apart. The expected
        // sentence is the planner's own, asked here with the same pair key.
        const auto iqRoute = [](uint16_t i, uint16_t q) {
            ChannelRoute r;
            r.kind = RouteKind::IQ;
            r.ch = i;
            r.ch_q = q;
            return r;
        };
        const auto plannerSays = [](const AppState& st, int key1, int key2) {
            std::vector<CarrierPlan> plans;
            for (size_t i = 0; i < 2; ++i) {
                const CarrierModeSet ms = fixedModeSetOf(st, i);
                CarrierSpec sp = *((i == 0) ? st.plan1 : st.carrier2.plan);
                sp.modes = ms.modes;
                plans.push_back(withReceiverPullIn(derivePlan(st.modem.sample_rate, sp)));
            }
            return validateCarriersCapped(plans, {key1, key2});
        };
        setPlan1(iq, makeSpec(-9000, -3000, 93.75, 0.001, CarrierRoute::IQPair));
        setPlan2(iq, makeSpec(3000, 9000, 93.75, 0.001, CarrierRoute::IQPair));
        iq.carrier1_rx_route = iqRoute(0, 1);
        iq.carrier2.rx_route = iqRoute(0, 1);
        const std::string shared = carriersProblem(iq);
        std::printf("  I/Q carriers on one pair, 6093.75 Hz between the edges: [%s]\n", shared.c_str());
        check(shared == plannerSays(iq, 1, 1),
              "two I/Q carriers on one pair: the load check says what the planner says: " + shared);
        check(!contains(shared, "share one I/Q pair"), "no shared-pair refusal remains");
        double apart_iq = 0.0, needed_iq = 0.0;
        if (!shared.empty()) {
            check(gapFigures(shared, apart_iq, needed_iq) && needed_iq > apart_iq,
                  "I/Q carriers on one pair too close: the sentence names the gap the filters need: " + shared);
            std::string shared_err;
            iq.routing.capture_channels = 4;   // the routes need a multichannel device to be valid
            iq.routing.playback_channels = 4;
            iq.carrier1_tx_route = iqRoute(0, 1);
            iq.carrier2.tx_route = iqRoute(2, 3);
            check(!saveSessionState(iq, kTmp, shared_err), "saving two close I/Q carriers on one pair is refused");
            checkContains(shared_err, "the receive filters need at least", "save message, close I/Q pair");
            std::remove(kTmp);
            iq.routing.capture_channels = 0;
            iq.routing.playback_channels = 0;
            iq.carrier1_tx_route = ChannelRoute{};
            iq.carrier2.tx_route = ChannelRoute{};
            // Moving carrier 2 out by the shortfall plus 1 Hz is accepted.
            const double move_iq = needed_iq - apart_iq + 1.0;
            setPlan2(iq, makeSpec(3000 + move_iq, 9000 + move_iq, 93.75, 0.001, CarrierRoute::IQPair));
            check(carriersProblem(iq) == plannerSays(iq, 1, 1) && carriersProblem(iq).empty(),
                  "I/Q carriers on one pair moved by the named shortfall are accepted: " + carriersProblem(iq));
        }
        // The same two channels in the opposite order are refused by the routing rule
        // (two I/Q carriers share a pair or use disjoint pairs), with the router's
        // sentence, whether the bands overlap or sit far apart.
        const char* kSwapped = "Carriers 1 and 2 share channel 0 but not the same I/Q pair.";
        setPlan1(iq, makeSpec(-8000, -2000, 93.75, 0.001, CarrierRoute::IQPair));
        setPlan2(iq, makeSpec(2000, 8000, 93.75, 0.001, CarrierRoute::IQPair));
        iq.carrier2.rx_route = iqRoute(1, 0);
        check(carriersProblem(iq) == kSwapped,
              "the same two channels in the opposite order are refused, bands overlapping: " + carriersProblem(iq));
        setPlan2(iq, makeSpec(14500, 20500, 93.75, 0.001, CarrierRoute::IQPair));
        check(carriersProblem(iq) == kSwapped,
              "the same two channels in the opposite order are refused, bands far apart: " + carriersProblem(iq));
        {
            // The loader refuses it too: a file with such a pair does not load.
            AppState& sw = iq;
            sw.routing.capture_channels = 4;
            sw.routing.playback_channels = 4;
            sw.carrier1_tx_route = iqRoute(0, 1);
            sw.carrier2.tx_route = iqRoute(2, 3);
            std::string save_err;
            check(!saveSessionState(sw, kTmp, save_err) && contains(save_err, kSwapped),
                  "saving the swapped pair is refused with the router's sentence: " + save_err);
            std::remove(kTmp);
            writeFile(kTmp, serializeConfig(sw));
            AppState loaded;
            const LoadResult lr = loadSessionState(loaded, kTmp);
            check(lr.status != LoadResult::Status::Loaded && contains(lr.message, kSwapped),
                  "loading a file with the swapped pair is refused with the router's sentence: " + lr.message);
            std::remove(kTmp);
            sw.routing.capture_channels = 0;
            sw.routing.playback_channels = 0;
            sw.carrier1_tx_route = ChannelRoute{};
            sw.carrier2.tx_route = ChannelRoute{};
        }
        setPlan1(iq, makeSpec(-9000, -3000, 93.75, 0.001, CarrierRoute::IQPair));
        setPlan2(iq, makeSpec(3000, 9000, 93.75, 0.001, CarrierRoute::IQPair));
        iq.carrier2.rx_route = iqRoute(0, 1);
        check(carriersProblem(iq) == shared,
              "the same two channels in the same order are one pair: " + carriersProblem(iq));
        // On different pairs the same two carriers do not interact, and bands
        // that overlap in frequency do not either.
        iq.carrier2.rx_route = iqRoute(2, 3);
        check(carriersProblem(iq).empty(), "the same two I/Q carriers on different pairs pass: " + carriersProblem(iq));
        iq.carrier2.rx_route = iqRoute(1, 2);
        check(contains(carriersProblem(iq), "share channel 1 but not the same I/Q pair"),
              "one channel in common is refused by the routing rule: " + carriersProblem(iq));
        iq.carrier2.rx_route = iqRoute(2, 3);
        setPlan2(iq, makeSpec(-8000, -2000, 93.75, 0.001, CarrierRoute::IQPair));
        check(carriersProblem(iq).empty(),
              "overlapping I/Q bands on different pairs pass: " + carriersProblem(iq));
        // Real routes: nothing changes. Equal channel numbers on a real route are not a pair.
        iq.carrier1_rx_route = ChannelRoute{};
        iq.carrier2.rx_route = ChannelRoute{};
        check(contains(carriersProblem(iq), "overlap"),
              "real routes: overlapping I/Q bands are refused as before: " + carriersProblem(iq));
        setPlan2(iq, makeSpec(7000, 13000, 93.75, 0.001, CarrierRoute::IQPair));
        check(carriersProblem(iq).empty(), "real routes: the I/Q pair 10000 Hz apart is accepted: " + carriersProblem(iq));
    }
    // Transmit levels: the injections' ratio is the carriers' level difference, read the same way
    // here as in the engine's start check. Carrier 1 at 1024-QAM 8/9 and carrier 2 at QPSK 1/2
    // (OFDM 12 kHz, FFT 128, prefix 16, 48 kHz device) at the planner's smallest equal-level gap are
    // accepted; with carrier 2 12 dB louder the same pair is refused with the planner's sentence.
    {
        const int hi_mode = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
        const int lo_mode = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
        const auto specOf = [](double lo, double hi) { return makeSpec(lo, hi, 93.75, 0.0013333); };
        const auto plannerLevels = [&](const AppState& st, const std::vector<double>& lv) {
            std::vector<CarrierPlan> plans;
            for (size_t i = 0; i < 2; ++i) {
                const CarrierModeSet ms = fixedModeSetOf(st, i);
                CarrierSpec sp = *((i == 0) ? st.plan1 : st.carrier2.plan);
                sp.modes = ms.modes;
                plans.push_back(withReceiverPullIn(derivePlan(st.modem.sample_rate, sp)));
            }
            return validateCarriersCapped(plans, {-1, -1}, lv);
        };
        int first_ok = -1;
        std::unique_ptr<AppState> mixed;
        for (int g = 0; g <= 160 && first_ok < 0; ++g) {
            auto st = std::make_unique<AppState>();
            st->modem.sample_rate = 48000;
            st->carrier2.enabled = true;
            setPlan1(*st, specOf(2400.0, 9600.0));
            const double lo_b = 9600.0 + g * 93.75;
            setPlan2(*st, specOf(lo_b, lo_b + 7000.0));
            st->ofdm.modulation = Modulation::QAM1024;
            st->frame.fec_rate = FECRate::Rate_8_9;
            st->carrier2.ofdm.modulation = Modulation::QPSK;
            st->carrier2.frame.fec_rate = FECRate::Rate_1_2;
            if (plannerLevels(*st, {}).empty()) { first_ok = g; mixed = std::move(st); }
        }
        check(first_ok > 0 && mixed, "mixed pair: the planner accepts some gap");
        if (mixed) {
            (void)lo_mode; (void)hi_mode;
            std::printf("  mixed pair 1024-QAM 8/9 beside QPSK 1/2: smallest gap %d spacings\n", first_ok);
            check(carriersProblem(*mixed).empty(), "mixed pair at that gap, equal levels: accepted: " + carriersProblem(*mixed));
            mixed->carrier1_injection_percent = 10.0;
            mixed->carrier2.injection_percent = 10.0;
            check(carriersProblem(*mixed).empty(), "equal injections are equal levels: accepted");
            mixed->carrier2.injection_percent = 40.0;
            const std::vector<double> lv = carrierTxLevelsDb({10.0, 40.0});
            const std::string planner = plannerLevels(*mixed, lv);
            std::printf("  carrier 2 at +12 dB: %s\n", planner.c_str());
            check(!planner.empty(), "the louder neighbor is refused by the planner at that gap");
            check(carriersProblem(*mixed) == planner,
                  "the configuration check reads the injections as levels and says what the planner says: " +
                      carriersProblem(*mixed));
            mixed->carrier2.injection_percent = 0.0;
            check(carriersProblem(*mixed).empty(), "without an injection on one carrier the levels are not stated: accepted");
        }
    }
    // Guard-based carriers: the receiver's carrier-offset pull-in (the OFDM
    // rate over twice the symbol length) widens each band in the check, as it
    // does in the engine. Carrier 1 at 5500 Hz, FFT 512, CP 1/4, pilot spacing 4, 5 kHz wide;
    // carrier 2 the same numerology at a 32 kHz OFDM rate.
    {
        AppState g;
        g.modem.sample_rate = 48000;
        g.modem.center_freq = 5500.f;
        g.modem.signal_bw   = 5000.f;
        g.ofdm.target_bw_hz = 5000.f;
        g.ofdm.fft_size     = 256;
        g.ofdm.cyclic_prefix = CyclicPrefix::CP_1_4;
        g.ofdm.fft_size     = 512;
        g.ofdm.pilot_spacing = 4;
        g.carrier2.enabled  = true;
        g.carrier2.ofdm     = g.ofdm;
        g.carrier2.ofdm.sample_rate = 32000;
        // Measured: with the pull-in the first accepted center of carrier 2
        // (10 Hz steps from 11 kHz) is 13,680 Hz. The two pull-ins together are
        // 62.5 Hz, so a check without them would accept 13,660 Hz, which the
        // engine refuses at Start.
        g.carrier2.center_hz = 13660.0;
        const std::string near_msg = carriersProblem(g);
        std::printf("  carrier 2 at 13660 Hz: %s\n", near_msg.c_str());
        // The sentence names the gap and the gap the filters need (set by
        // carrier 2's mixing image) and advises a longer cyclic prefix.
        double apart2 = 0.0, needed2 = 0.0;
        check(gapFigures(near_msg, apart2, needed2) && needed2 > apart2 &&
              contains(near_msg, "cyclic prefix"),
              "carrier 2 at 13660 Hz (32 kHz OFDM rate) is refused with the gap the filters need");
        std::string near_err;
        check(!saveSessionState(g, kTmp, near_err), "saving the 13660 Hz pair is refused");
        checkContains(near_err, "the receive filters need at least", "save message, 13660 Hz");
        std::remove(kTmp);
        const std::string near_doc = serializeConfig(g);
        refused(near_doc, "the receive filters need at least", "the 13660 Hz pair in a file");
        // One move by the shortfall the sentence names (plus 1 Hz) is
        // accepted; half of it is not.
        if (needed2 > apart2) {
            const double short_hz = needed2 - apart2;
            g.carrier2.center_hz = 13660.0 + short_hz + 1.0;
            check(carriersProblem(g).empty(),
                  "carrier 2 moved by the named shortfall is accepted: " + carriersProblem(g));
        }
        // A little farther apart is accepted, on check, save, and load.
        g.carrier2.center_hz = 14000.0;
        check(carriersProblem(g).empty(), "carrier 2 at 14000 Hz is accepted: " + carriersProblem(g));
        std::string far_err;
        check(saveSessionState(g, kTmp, far_err), "saving the 14000 Hz pair works: " + far_err);
        std::remove(kTmp);
    }
    // Overlap of two guard-based carriers.
    refused(v4("{\"center_hz\":12000,\"signal_bw\":6000,\"fft_size\":512,\"pilot_spacing\":4},"
               "{\"center_hz\":13000,\"signal_bw\":6000,\"fft_size\":512,\"pilot_spacing\":4}"),
            "overlap", "two guard-based carriers at one place");
    // Carrier count.
    refused(v4(""), "0 entries", "no carriers");
    refused(v4("{},{},{}"), "3 entries", "three carriers");
    refused(v4("5"), "carrier 1", "a carrier that is not an object");
    refused(v4("{},{\"streams\":[9]}"), "streams[0]", "a stream that does not exist");
    // Device rate.
    refused("{\"version\":4,\"device\":{\"sample_rate\":0},\"carriers\":[{}]}", "device sample_rate", "device rate 0");
    refused("{\"version\":4,\"device\":{\"sample_rate\":48000}}", "carriers: missing", "no carriers key");
}

void testPersistence() {
    std::printf("\n=== session persistence ===\n");
    std::remove(kTmp);
    std::string err;
    // tx_enabled is never written.
    {
        AppState a;
        a.tx_enabled = true;
        a.tx_gain_db = -3.f;
        check(saveSessionState(a, kTmp, err), "saves: " + err);
        const std::string text = readFile(kTmp);
        check(!contains(text, "tx_enabled"), "the file has no tx_enabled key, so 'on' is never written");
        AppState b;
        b.tx_enabled = true;                  // on before the load
        const LoadResult r = loadSessionState(b, kTmp);
        check(r.status == LoadResult::Status::Loaded && r.ok(), "loads: " + r.message);
        check(!b.tx_enabled, "transmit is off after a load");
        check(b.tx_gain_db == -3.f, "the rest is restored");
        std::remove(kTmp);
    }
    // A hand-edited file that asks for transmit on.
    {
        std::string doc = serializeConfig(AppState{});
        doc.insert(doc.size() - 1, ",\"tx_enabled\":true");
        writeFile(kTmp, doc);
        AppState b;
        b.tx_enabled = true;
        const LoadResult r = loadSessionState(b, kTmp);
        check(r.ok() && r.status == LoadResult::Status::Loaded, "hand-edited file loads: " + r.message);
        check(!b.tx_enabled, "a file that says tx_enabled true does not key the transmitter");
        bool noted = false;
        for (const auto& n : r.notes) noted = noted || contains(n, "transmit");
        check(noted, "and the note says so");
        // Same through the older entry points.
        AppState c;
        c.tx_enabled = true;
        check(loadConfigFromFile(kTmp, c) && !c.tx_enabled, "loadConfigFromFile never keys either");
        AppState d;
        check(deserializeConfig(doc, d) && !d.tx_enabled, "deserializeConfig never keys either");
        std::remove(kTmp);
    }
    // Missing file: not an error, nothing changed.
    {
        AppState b;
        b.tx_gain_db = -9.f;
        const LoadResult r = loadSessionState(b, "config_v4_test_no_such_file.json");
        check(r.status == LoadResult::Status::NoFile && r.ok() && r.message.empty(), "a missing file is NoFile, no message");
        check(b.tx_gain_db == -9.f, "and nothing is changed");
    }
    // Unreadable: a directory.
    {
        AppState b;
        b.tx_gain_db = -9.f;
        const LoadResult r = loadSessionState(b, ".");
        check(r.status == LoadResult::Status::Refused && !r.message.empty(), "a directory is refused with a message");
        check(b.tx_gain_db == -9.f, "and nothing is changed");
    }
    // Invalid file: refused, state untouched, message names the problem.
    {
        writeFile(kTmp, "{\"version\":4,\"tx_gain_db\":\"loud\",\"device\":{\"sample_rate\":48000},\"carriers\":[{}]}");
        AppState b;
        b.tx_gain_db = -9.f;
        b.tx_enabled = true;
        const LoadResult r = loadSessionState(b, kTmp);
        check(r.status == LoadResult::Status::Refused && !r.ok(), "a wrong-typed field is refused");
        checkContains(r.message, "tx_gain_db", "the message names the field");
        check(b.tx_gain_db == -9.f && b.tx_enabled, "state is untouched, including the flag");
        std::remove(kTmp);
    }
    // Save then load a full state through the file.
    {
        auto a = twoCarriersWithPlans();
        check(saveSessionState(*a, kTmp, err), "two-carrier state saves: " + err);
        AppState b;
        const LoadResult r = loadSessionState(b, kTmp);
        std::string why;
        check(r.ok() && eqCarriers(*a, b, why), "and loads back through the file (" + why + r.message + ")");
        // The earlier file is kept until the new one is in place: save again.
        check(saveSessionState(*a, kTmp, err), "saving over an existing file works");
        std::remove(kTmp);
        std::remove((std::string(kTmp) + ".bak").c_str());
    }
    // States a file cannot hold.
    {
        auto a = twoCarriersNoPlans();
        a->ofdm.explicit_runs.push_back(CarrierRun{0, 10, 5, 0, 0});
        check(!saveSessionState(*a, kTmp, err), "explicit runs without a plan are not saved");
        checkContains(err, "no plan", "message");
        auto b = twoCarriersWithPlans();
        b->ofdm.fft_size = 128;
        check(!saveSessionState(*b, kTmp, err), "numerology that no longer matches its plan is not saved");
        checkContains(err, "matches its plan", "message");
        auto c = twoCarriersNoPlans();
        c->carrier2.stream_mask = 0x100;
        check(!saveSessionState(*c, kTmp, err), "a stream that does not exist is not saved");
        std::ifstream probe(kTmp);
        check(!probe.good(), "and nothing was written");
    }
    // applyPreset clears the plan.
    {
        auto a = twoCarriersWithPlans();
        a->applyPreset(2);
        check(!a->plan1.has_value(), "applyPreset clears carrier 1's plan");
    }
    // A pinned preamble belongs to the carrier: applying a preset keeps it, and
    // saving a preset stores none.
    {
        AppState s;
        s.frame.profile_long_syms = 9;
        s.applyPreset(2);
        check(s.frame.profile_long_syms == 9, "applyPreset keeps the carrier's pinned preamble");
        check(s.frame.fec_rate == s.presets[2].frame.fec_rate,
              "applyPreset still takes the preset's FEC rate");
        s.saveToPreset(6);
        check(s.presets[6].valid && s.presets[6].frame.profile_long_syms == 0,
              "saveToPreset stores the preset with no pinned preamble");
        check(s.frame.profile_long_syms == 9, "and leaves the carrier's pin as it was");
    }
}

void testStrictParser() {
    std::printf("\n=== strict parser: cut-off, trailing text, duplicates, types ===\n");
    // Truncation at every 53rd byte of a full document: every prefix is refused.
    {
        auto a = twoCarriersWithPlans();
        const std::string full = serializeConfig(*a);
        int refused_n = 0, total = 0;
        for (size_t cut = 1; cut < full.size(); cut += 53) {
            ++total;
            AppState s;
            std::vector<std::string> notes;
            std::string refusal;
            const bool ok = loadConfigDocument(full.substr(0, cut), s, notes, refusal);
            if (!ok && (contains(refusal, "line") || contains(refusal, "empty"))) ++refused_n;
            else std::printf("    cut at %zu: ok=%d message=%s\n", cut, ok ? 1 : 0, refusal.c_str());
        }
        check(refused_n == total, "every truncated prefix is refused with a position (" +
              std::to_string(refused_n) + "/" + std::to_string(total) + ")");
        // Cut just after a comma near the middle: a cut inside a literal such
        // as "false" is reported as a bad value with its position (the
        // literal case below), so the layout of the document must not decide
        // which of the two messages this case sees.
        const std::string half = full.substr(0, full.rfind(',', full.size() / 2) + 1);
        refused(half, "cut off", "a file cut off half way says so");
        refused(full.substr(0, full.size() - 1), "cut off", "a file missing its last brace");
        refused("{\"version\":4,\"carriers\":[{\"fft_size\":2", "cut off", "cut inside a number");
        refused("{\"version\":4,\"x\":\"abc", "not closed", "cut inside a string");
        refused("{\"version\":4,\"x\":tru", "line 1", "cut inside a literal");
    }
    // Trailing text.
    {
        const std::string full = serializeConfig(AppState{});
        refused(full + "xx", "after the end", "trailing garbage");
        refused(full + "}", "after the end", "an extra closing brace");
        refused(full + "\n{}", "after the end", "a second document");
        AppState s;
        std::vector<std::string> n;
        std::string r;
        check(loadConfigDocument(full + "\r\n  \n", s, n, r), "trailing whitespace is fine");
        check(loadConfigDocument("\xEF\xBB\xBF" + full, s, n, r), "a UTF-8 byte-order mark is fine");
    }
    // Duplicate keys.
    {
        refused("{\"version\":4,\"version\":4}", "duplicate key \"version\"", "duplicate top-level key");
        refused(v4("{\"fft_size\":256,\"fft_size\":512}"), "duplicate key \"fft_size\"", "duplicate key in a carrier");
        refused("{\"version\":4,\n \"device\":{\"sample_rate\":48000,\n \"sample_rate\":96000},\"carriers\":[{}]}",
                "line 3", "the duplicate's line is named");
    }
    // Wrong types.
    {
        refused(v4("{\"fft_size\":\"256\"}"), "carrier 1 fft_size", "a string where a number goes");
        refused(v4("{\"modulation\":5}"), "carrier 1 modulation: not a string", "a number where a string goes");
        refused(v4("{\"modulation\":\"QAM3\"}"), "carrier 1 modulation: unknown value 'QAM3'", "an unknown enum word");
        refused(v4("{\"dc_null\":1}"), "carrier 1 dc_null: not a boolean", "a number where a boolean goes");
        refused(v4("{\"fec_rate\":null}"), "carrier 1 fec_rate: not a string", "null where a string goes");
        refused(v4("{}", "\"streams\":[{\"enabled\":\"yes\"}]"), "stream 0 enabled: not a boolean", "stream field type");
        refused(v4("{}", "\"streams\":5"), "streams: not an array", "streams not an array");
        refused(v4("{}", "\"streams\":[1]"), "stream 0: not an object", "a stream that is not an object");
        refused(v4("{}", "\"presets\":[{\"valid\":true,\"fft_size\":[]}]"), "preset 0 fft_size", "preset field type");
        refused(v4("{}", "\"alarms\":5"), "alarms: not an object", "a section that is not an object");
        refused(v4("{}", "\"alarms\":{\"ber_high\":false}"), "alarms.ber_high", "alarm field type");
        refused(v4("{}", "\"link_budget\":[1]"), "link_budget: not an object", "link budget shape");
        refused("{\"version\":\"4\"}", "version", "version as a string");
        refused("{\"version\":4.5}", "version", "version not whole");
        refused("{\"version\":99}", "not supported", "version 99");
        refused("{\"version\":6}", "this build reads versions 2, 3, 4, and 5", "the next version");
        refused("{\"version\":1}", "not supported", "version 1");
        refused("[1,2]", "top level", "a top level that is not an object");
        refused("{\"version\":3,\"ofdm\":7}", "ofdm: not an object", "v3 section type");
        refused("{\"version\":3,\"modem\":{\"center_freq\":\"low\"}}", "center_freq", "v3 field type");
        refused("{\"version\":3,\"tx_enabled\":\"yes\"}", "tx_enabled", "tx_enabled of the wrong type");
        refused(v4("{\"plan\":5}"), "plan: not an object", "plan of the wrong type");
        refused(v4("{\"plan\":{\"segments\":3,\"subcarrier_spacing_hz\":46.875,\"cp_duration_s\":0.0025}}"),
                "segments: not an array", "segments of the wrong type");
        refused(v4("{\"plan\":{\"segments\":[{\"low_hz\":500}],\"subcarrier_spacing_hz\":46.875,"
                   "\"cp_duration_s\":0.0025}}"), "high_hz: missing", "a segment without an end");
        refused(v4("{\"plan\":{\"segments\":[{\"low_hz\":500,\"high_hz\":6500}],\"subcarrier_spacing_hz\":46.875,"
                   "\"cp_duration_s\":0.0025,\"route\":\"radio\"}}"), "route: unknown value 'radio'", "unknown route");
    }
    // Malformed tokens.
    {
        refused("{\"version\":01}", "leading zero", "a leading zero");
        refused("{\"version\":4,\"x\":1.}", "decimal point", "a number ending in a point");
        refused("{\"version\":4,\"x\":+1}", "expected a value", "a plus sign");
        refused("{\"version\":4,\"x\":NaN}", "expected a value", "NaN");
        refused("{\"version\":4,\"x\":1e999}", "out of range", "a number too large");
        refused("{\"version\":4,\"x\":1e}", "exponent", "an empty exponent");
        refused("{\"version\":4,}", "quoted key", "a trailing comma in an object");
        refused("{\"version\":4,\"x\":[1,]}", "expected a value", "a trailing comma in an array");
        refused("{\"version\":4 \"x\":1}", "',' or '}'", "a missing comma");
        refused("{\"version\":4,\"x\" 1}", "':'", "a missing colon");
        refused("{version:4}", "quoted key", "an unquoted key");
        refused("{\"version\":4,\"x\":\"a\\qb\"}", "unknown escape", "a bad escape");
        refused("{\"version\":4,\"x\":\"\\u12g4\"}", "four hex digits", "a bad unicode escape");
        refused("", "empty", "an empty file");
        refused("  \n ", "empty", "a blank file");
        refused("this is not json", "line 1, column 1", "text");
        refused(std::string(100, '[') + std::string(100, ']'), "nests deeper", "deep nesting");
    }
    // Strings with escapes survive a round trip.
    {
        AppState a;
        std::strncpy(a.stream_configs[1].file_path, "C:\\a b\\\"q\"\t\x01.wav",
                     sizeof(a.stream_configs[1].file_path) - 1);
        const std::string json = serializeConfig(a);
        AppState b;
        std::vector<std::string> notes;
        std::string refusal;
        check(loadConfigDocument(json, b, notes, refusal), "escapes load: " + refusal);
        check(std::strcmp(a.stream_configs[1].file_path, b.stream_configs[1].file_path) == 0,
              "a path with quotes, backslashes, a tab and a control byte round-trips");
        bool parsed = true;
        std::string err;
        const JsonValue v = JsonReader::parse("{\"a\":\"\\u00e9\\ud83d\\ude00\\/\"}", &parsed, &err);
        check(parsed && v.at("a").s == "\xC3\xA9\xF0\x9F\x98\x80/", "\\u escapes and surrogate pairs decode to UTF-8");
    }
}

void testGuardReaders() {
    std::printf("\n=== passband repair uses the occupied edges ===\n");
    // A one-sided run list, 256-point FFT at 48 kHz (187.5 Hz spacing), carriers
    // 10..49: edges 1781.25 to 9281.25 Hz around the center. With the center at
    // 20000 Hz the top edge is past Nyquist; the band is recentered so its
    // midpoint (5531.25 Hz) is at the middle of the passband (12000 Hz).
    OFDMParams o;
    o.fft_size = 256;
    o.sample_rate = 48000;
    o.explicit_runs.push_back(CarrierRun{0, 40, 10, 0, 0});
    FrameParams f;
    ModemConfig m;
    m.sample_rate = 48000;
    m.center_freq = 20000.f;
    m.signal_bw = 0.f;
    std::vector<std::string> errs;
    validateParams(o, f, m, "", errs);
    check(std::fabs(m.center_freq - (12000.f - 5531.25f)) < 1.f,
          "recentered on the band midpoint, not on center_freq (" + std::to_string(m.center_freq) + ")");
    check(!errs.empty(), "and the repair is reported");
    // Fits as given: untouched.
    ModemConfig m2;
    m2.sample_rate = 48000;
    m2.center_freq = 6000.f;
    std::vector<std::string> errs2;
    validateParams(o, f, m2, "", errs2);
    check(m2.center_freq == 6000.f, "a band that fits keeps its center");
    // Guard-derived, symmetric: the old rule (a band wider than the passband
    // around the center is recentered) still holds.
    OFDMParams g;
    g.fft_size = 256;
    g.sample_rate = 48000;
    ModemConfig m3;
    m3.sample_rate = 48000;
    m3.center_freq = 6000.f;
    m3.signal_bw = 6000.f;
    g.target_bw_hz = 6000.f;
    std::vector<std::string> errs3;
    validateParams(g, f, m3, "", errs3);
    check(m3.center_freq == 6000.f, "a symmetric band that fits is left alone");
    check(m3.signal_bw == 6000.f && g.target_bw_hz == 6000.f,
          "an explicit bandwidth loads unchanged");
}

void testAutomaticBandwidth() {
    std::printf("\n=== signal_bw 0 resolves to autoSignalBandwidthHz ===\n");
    for (const float fc : {6000.f, 12000.f, 18000.f}) {
        OFDMParams o;
        o.fft_size = 256;
        o.sample_rate = 48000;
        FrameParams f;
        ModemConfig m;
        m.sample_rate = 48000;
        m.center_freq = fc;
        m.signal_bw = 0.f;
        std::vector<std::string> errs;
        validateParams(o, f, m, "", errs);
        const float want = autoSignalBandwidthHz(48000.0, fc);
        check(want > 0.f && m.signal_bw == want && o.target_bw_hz == want,
              "center " + std::to_string(static_cast<int>(fc)) + " Hz: " +
              std::to_string(m.signal_bw) + " Hz, target " + std::to_string(o.target_bw_hz) +
              ", expected " + std::to_string(want));
    }
    check(std::fabs(autoSignalBandwidthHz(48000.0, 6000.0) - 9600.f) < 1.f &&
          std::fabs(autoSignalBandwidthHz(48000.0, 12000.0) - 19200.f) < 1.f &&
          std::fabs(autoSignalBandwidthHz(48000.0, 18000.0) - 9600.f) < 1.f,
          "the rule is 2 x 0.8 x min(center, Nyquist - center)");
    check(autoSignalBandwidthHz(48000.0, 0.0) == 0.f &&
          autoSignalBandwidthHz(48000.0, 24000.0) == 0.f,
          "a center outside (0, Nyquist) has no automatic bandwidth");
}

// ---- routes, pass-through, calibration -------------------------------------

/** Load with fresh notes; print the refusal when it is refused. */
bool loadC(const std::string& json, AppState& s, std::vector<std::string>& notes,
           std::string& refusal) {
    notes.clear();
    const bool ok = loadConfigDocument(json, s, notes, refusal);
    if (!ok) std::printf("    refused: %s\n", refusal.c_str());
    return ok;
}

bool defaultWiring(const AppState& s) {
    const ChannelRoute d;
    auto same = [&](const ChannelRoute& r) {
        return r.kind == d.kind && r.ch == d.ch;   // ch_q is unused by a real route
    };
    const CalibrationSettings c;
    return same(s.carrier1_tx_route) && same(s.carrier1_rx_route) &&
           same(s.carrier2.tx_route) && same(s.carrier2.rx_route) &&
           s.carrier1_injection_percent == 0.0 && s.carrier2.injection_percent == 0.0 &&
           s.routing.capture_channels == 0 && s.routing.playback_channels == 0 &&
           s.routing.pass_through.empty() &&
           s.calibration.pilot_injection_percent == c.pilot_injection_percent &&
           s.calibration.pilot_hz == c.pilot_hz &&
           s.calibration.spectrum_check == c.spectrum_check &&
           s.calibration.spectrum_check_s == c.spectrum_check_s &&
           s.calibration.tone_level_dbfs_peak == c.tone_level_dbfs_peak &&
           s.calibration.full_scale_volts_peak == c.full_scale_volts_peak;
}

std::string routing4(const std::string& body, const std::string& carrier = "{}") {
    return v4(carrier, "\"routing\":{" + body + "}");
}

void testRoutingDefaults() {
    std::printf("\n=== routing and calibration: defaults and old files ===\n");
    AppState d;
    check(defaultWiring(d), "a fresh state has the default wiring");
    check(d.routing.capture_channels == 0 && d.calibration.spectrum_check &&
          d.calibration.pilot_hz == 19000.0 && d.calibration.tone_level_dbfs_peak == -20.0,
          "documented defaults");

    // A file written from defaults carries the keys and reads back to a state
    // that writes the same document.
    const std::string j = serializeConfig(d);
    checkContains(j, "\"tx_route\":\"real(0)\"", "default tx_route written");
    checkContains(j, "\"rx_route\":\"real(0)\"", "default rx_route written");
    checkContains(j, "\"routing\":{\"capture_channels\":0,\"playback_channels\":0,\"pass_through\":[]}",
                  "default routing section written");
    AppState b;
    std::vector<std::string> notes;
    std::string refusal;
    check(loadConfigDocument(j, b, notes, refusal), "default file loads: " + refusal);
    {
        const std::string j2 = serializeConfig(b);
        size_t k = 0;
        while (k < j.size() && k < j2.size() && j[k] == j2[k]) ++k;
        if (j2 != j)
            std::printf("    first difference at %zu: [%s] vs [%s]\n", k,
                        j.substr(k > 20 ? k - 20 : 0, 60).c_str(),
                        j2.substr(k > 20 ? k - 20 : 0, 60).c_str());
        check(defaultWiring(b) && j2 == j, "default round trip is stable");
    }
    check(!anyNote(notes, "route") && !anyNote(notes, "routing") && !anyNote(notes, "calibration"),
          "no note about the new keys in a file that has them");

    // A version 4 file without the keys (what the previous build wrote) loads
    // to the defaults with no note, even into a state that held other wiring.
    AppState c;
    c.carrier1_tx_route = ChannelRoute{RouteKind::Real, 3, 1};
    c.carrier1_injection_percent = 7.0;
    c.routing.capture_channels = 4;
    c.routing.playback_channels = 4;
    c.routing.pass_through.push_back({0, 1, 5});
    c.calibration.pilot_hz = 38000.0;
    check(loadC(v4("{}"), c, notes, refusal), "v4 file without the keys loads: " + refusal);
    check(defaultWiring(c), "absent keys load as defaults, not as the previous wiring");
    check(!anyNote(notes, "route") && !anyNote(notes, "routing") && !anyNote(notes, "calibration"),
          "no note for the absent keys");
    check(!c.tx_enabled && c.plan1 == std::nullopt, "rest of the v4 load unchanged");

    // Versions 2 and 3.
    for (int ver : {2, 3}) {
        AppState e;
        e.routing.capture_channels = 2;
        e.routing.playback_channels = 2;
        e.carrier1_tx_route = ChannelRoute{RouteKind::Real, 1, 1};
        const std::string v = "{\"version\":" + std::to_string(ver) + ",\"tx_gain_db\":-3}";
        check(loadC(v, e, notes, refusal), "version " + std::to_string(ver) + " loads: " + refusal);
        check(defaultWiring(e) && e.tx_gain_db == -3.f, "version " + std::to_string(ver) + " file loads to the default wiring");
        // The rewritten file is version 5 and carries the defaults.
        AppState f;
        check(loadC(serializeConfig(e), f, notes, refusal) && defaultWiring(f),
              "version " + std::to_string(ver) + " file rewrites and reloads");
    }

    // applyPreset leaves wiring alone.
    AppState p;
    p.carrier1_tx_route = ChannelRoute{RouteKind::Real, 2, 1};
    p.routing.capture_channels = 4;
    p.routing.playback_channels = 4;
    p.calibration.pilot_hz = 38000.0;
    p.applyPreset(1);
    check(p.carrier1_tx_route.ch == 2 && p.routing.capture_channels == 4 &&
          p.calibration.pilot_hz == 38000.0, "applyPreset keeps routes, routing, and calibration");
}

void testRoutingRoundTrip() {
    std::printf("\n=== routing and calibration: round trip ===\n");
    auto a = twoCarriersNoPlans();
    a->routing.capture_channels = 4;
    a->routing.playback_channels = 6;
    a->routing.pass_through = {{0, 2, 480}, {1, 3, 0}, {1, 5, 1920000}};
    a->carrier1_tx_route = ChannelRoute{RouteKind::Real, 4, 1};
    a->carrier1_rx_route = ChannelRoute{RouteKind::Real, 3, 1};
    a->carrier1_injection_percent = 12.5;
    a->carrier2.tx_route = ChannelRoute{RouteKind::Real, 0, 1};
    a->carrier2.rx_route = ChannelRoute{RouteKind::Real, 2, 1};
    a->carrier2.injection_percent = 3.25;
    a->calibration.pilot_injection_percent = 9.0;
    a->calibration.pilot_hz = 19000.5;
    a->calibration.spectrum_check = false;
    a->calibration.spectrum_check_s = 4.5;
    a->calibration.tone_level_dbfs_peak = -12.25;
    a->calibration.full_scale_volts_peak = 1.75;
    check(configSaveProblem(*a).empty(), "that state can be saved: " + configSaveProblem(*a));
    const std::string j = serializeConfig(*a);
    AppState b;
    std::vector<std::string> notes;
    std::string refusal;
    check(loadC(j, b, notes, refusal), "loads: " + refusal);
    check(b.routing.capture_channels == 4 && b.routing.playback_channels == 6 &&
          b.routing.pass_through.size() == 3 && b.routing.pass_through[0].capture_ch == 0 &&
          b.routing.pass_through[0].playback_ch == 2 && b.routing.pass_through[0].delay_samples == 480 &&
          b.routing.pass_through[2].delay_samples == 1920000 &&
          b.routing.pass_through[1].playback_ch == 3, "routing section kept");
    check(b.carrier1_tx_route.ch == 4 && b.carrier1_rx_route.ch == 3 &&
          b.carrier1_injection_percent == 12.5 && b.carrier2.tx_route.ch == 0 &&
          b.carrier2.rx_route.ch == 2 && b.carrier2.injection_percent == 3.25 &&
          b.carrier1_tx_route.kind == RouteKind::Real, "routes and injection kept");
    check(b.calibration.pilot_injection_percent == 9.0 && b.calibration.pilot_hz == 19000.5 &&
          !b.calibration.spectrum_check && b.calibration.spectrum_check_s == 4.5 &&
          b.calibration.tone_level_dbfs_peak == -12.25 &&
          b.calibration.full_scale_volts_peak == 1.75, "calibration kept");
    check(serializeConfig(b) == j, "second write is the same document");
    size_t unread = 0;
    for (const auto& n : notes) if (contains(n, "ignored a key")) ++unread;
    check(unread == 0, "no key of the new sections goes unread");

    // An I/Q carrier on an I/Q pair, beside the second carrier's real route.
    AppState c;
    c.modem.sample_rate = 48000;
    setPlan1(c, makeSpec(-9000, -1000, 93.75, 0.001, CarrierRoute::IQPair));
    c.routing.capture_channels = 3;
    c.routing.playback_channels = 3;
    c.carrier1_tx_route = ChannelRoute{RouteKind::IQ, 0, 1};
    c.carrier1_rx_route = ChannelRoute{RouteKind::IQ, 1, 2};
    check(configSaveProblem(c).empty(), "I/Q state can be saved: " + configSaveProblem(c));
    const std::string jc = serializeConfig(c);
    checkContains(jc, "\"tx_route\":\"iq(0,1)\"", "I/Q route text written");
    AppState d;
    check(loadC(jc, d, notes, refusal), "I/Q routes load: " + refusal);
    check(d.carrier1_tx_route.kind == RouteKind::IQ && d.carrier1_rx_route.ch == 1 &&
          d.carrier1_rx_route.ch_q == 2 && serializeConfig(d) == jc, "I/Q routes round trip");
}

void testRoutingRefusals() {
    std::printf("\n=== routing and calibration: refusals ===\n");
    const std::string both = "\"capture_channels\":2,\"playback_channels\":2";

    refused(routing4("\"capture_channels\":2"), "give both channel counts, or neither",
            "one count only");
    refused(routing4("\"playback_channels\":3"), "give both channel counts, or neither",
            "other count only");
    refused(v4("{\"tx_route\":\"real(1)\"}"), "set the channel counts",
            "a route off real(0) with counts 0");
    refused(v4("{\"rx_route\":\"iq(0,1)\"}"), "set the channel counts",
            "an I/Q route with counts 0");
    refused(routing4("\"pass_through\":[{\"capture\":0,\"playback\":0,\"delay_samples\":0}]"),
            "no pass-through", "pass-through with counts 0");
    refused(v4("{\"tx_route\":\"real(2)\"}", "\"routing\":{" + both + "}"),
            "names channel 2", "a route past the device's channels");
    refused(v4("{\"rx_route\":\"iq(0,0)\"}", "\"routing\":{" + both + "}"),
            "uses one channel for both I and Q", "I/Q on one channel");
    refused(routing4(both + ",\"pass_through\":[{\"capture\":0,\"playback\":1,\"delay_samples\":0},"
                            "{\"capture\":1,\"playback\":1,\"delay_samples\":9}]"),
            "target of two pass-through entries", "duplicate pass-through target");
    refused(routing4(both + ",\"pass_through\":[{\"capture\":2,\"playback\":0,\"delay_samples\":0}]"),
            "outside the device's channels", "pass-through capture channel past the device");
    refused(routing4(both + ",\"pass_through\":[{\"capture\":0,\"playback\":9,\"delay_samples\":0}]"),
            "outside the device's channels", "pass-through playback channel past the device");

    // Route text.
    refused(v4("{\"tx_route\":\"channel 1\"}"), "carrier 1 tx_route", "route text not a route");
    refused(v4("{\"rx_route\":\"real(32)\"}"), "carrier 1 rx_route", "route channel at the limit");
    refused(v4("{\"tx_route\":\"real(-1)\"}"), "not a route", "negative route channel");
    refused(v4("{\"tx_route\":\"Real(0)\"}"), "not a route", "upper case route");
    refused(v4("{\"tx_route\":5}"), "tx_route: not a string", "route as a number");
    refused(v4("{\"rx_route\":null}"), "rx_route: not a string", "route as null");
    refused(v4("{\"rx_route\":[\"real(0)\"]}"), "rx_route: not a string", "route as an array");
    refused(v4("{},{\"tx_route\":\"x\"}"), "carrier 2 tx_route", "carrier 2 route text");

    // Route kind against the plan.
    {
        const std::string iqplan = "{\"plan\":{\"segments\":[{\"low_hz\":-9000,\"high_hz\":-1000}],"
                                   "\"subcarrier_spacing_hz\":93.75,\"cp_duration_s\":0.001,"
                                   "\"route\":\"iq_pair\"}}";
        // (center_hz is absent: an I/Q plan's center is 0.)
        AppState probe;
        std::vector<std::string> n; std::string r;
        const bool loads_without = loadConfigDocument(v4(iqplan), probe, n, r);
        check(loads_without, "an I/Q plan with no routing keys still loads: " + r);
        refused(v4(iqplan, "\"routing\":{" + both + "}"),
                "carrier 1's band plan is an I/Q pair but its tx_route is real(0)",
                "I/Q plan with real routes");
        refused(v4("{\"tx_route\":\"iq(0,1)\",\"rx_route\":\"iq(0,1)\"}", "\"routing\":{" + both + "}"),
                "band plan is a real-IF carrier but its tx_route is iq(0,1)",
                "real plan with I/Q routes");
    }

    // Counts and pass-through fields.
    refused(routing4("\"capture_channels\":\"2\",\"playback_channels\":2"),
            "capture_channels: must be a whole number from 0 to 32", "count as text");
    refused(routing4("\"capture_channels\":1.5,\"playback_channels\":2"),
            "capture_channels: must be a whole number from 0 to 32", "fractional count");
    refused(routing4("\"capture_channels\":null,\"playback_channels\":2"),
            "capture_channels: must be a whole number from 0 to 32", "count as null");
    refused(routing4(both + ",\"pass_through\":{}"), "pass_through: not an array", "pass_through as object");
    refused(routing4(both + ",\"pass_through\":[7]"), "pass_through[0]: not an object", "entry as number");
    refused(routing4(both + ",\"pass_through\":[{\"capture\":0,\"playback\":1}]"),
            "delay_samples: missing", "entry without a delay");
    refused(routing4(both + ",\"pass_through\":[{\"capture\":0.5,\"playback\":1,\"delay_samples\":0}]"),
            "capture: not a whole number", "fractional capture");
    refused(routing4(both + ",\"pass_through\":[{\"capture\":0,\"playback\":\"1\",\"delay_samples\":0}]"),
            "playback: not a whole number", "text playback");
    refused(routing4(both + ",\"pass_through\":[{\"capture\":0,\"playback\":1,\"delay_samples\":true}]"),
            "delay_samples: not a whole number", "boolean delay");
    refused(routing4(both + ",\"pass_through\":[{\"capture\":0,\"playback\":1,\"delay_samples\":0.25}]"),
            "delay_samples: not a whole number", "fractional delay");
    refused(routing4(both + ",\"pass_through\":[{\"capture\":-1,\"playback\":1,\"delay_samples\":0}]"),
            "is not a channel number", "negative capture channel");
    refused(routing4(both + ",\"pass_through\":[{\"capture\":0,\"playback\":4294967296,\"delay_samples\":0}]"),
            "is not a channel number", "channel beyond 16 bits");
    refused(routing4(both + ",\"pass_through\":[{\"capture\":65536,\"playback\":0,\"delay_samples\":0}]"),
            "is not a channel number", "channel just beyond 16 bits");
    refused("{\"version\":4,\"device\":{\"sample_rate\":48000},\"carriers\":[{}],\"routing\":[]}",
            "routing: not an object", "routing as an array");
    refused("{\"version\":4,\"device\":{\"sample_rate\":48000},\"carriers\":[{}],\"calibration\":5}",
            "calibration: not an object", "calibration as a number");
    {
        std::string many;
        for (int i = 0; i < 33; ++i)
            many += std::string(i ? "," : "") + "{\"capture\":0,\"playback\":0,\"delay_samples\":0}";
        refused(routing4(both + ",\"pass_through\":[" + many + "]"), "lists 33 entries",
                "more entries than playback channels");
    }

    // Wrong types in the clamped keys are refused, not clamped.
    refused(v4("{\"injection_percent\":\"10\"}"), "injection_percent: not a finite number",
            "injection as text");
    refused(v4("{}", "\"calibration\":{\"pilot_hz\":\"19000\"}"), "pilot_hz: not a finite number",
            "pilot_hz as text");
    refused(v4("{}", "\"calibration\":{\"spectrum_check\":1}"), "spectrum_check: not a boolean",
            "spectrum_check as number");
    refused(v4("{}", "\"calibration\":{\"tone_level_dbfs_peak\":[]}"),
            "tone_level_dbfs_peak: not a finite number", "tone level as array");
    refused(v4("{}", "\"calibration\":{\"full_scale_volts_peak\":null}"),
            "full_scale_volts_peak: not a finite number", "volts as null");

    // The saver refuses what the loader would not take.
    {
        AppState s;
        s.carrier1_tx_route = ChannelRoute{RouteKind::Real, 1, 1};
        check(contains(configSaveProblem(s), "set the channel counts"), "save refuses a route with counts 0");
    }
    {
        AppState s;
        s.routing.capture_channels = 2;
        check(contains(configSaveProblem(s), "both channel counts"), "save refuses one count");
    }
    {
        AppState s;
        s.carrier1_injection_percent = 150.0;
        check(contains(configSaveProblem(s), "injection_percent"), "save refuses injection over 100");
    }
    {
        AppState s;
        s.calibration.pilot_hz = 5.0;
        check(contains(configSaveProblem(s), "pilot_hz"), "save refuses a pilot below 1 kHz");
    }
    {
        AppState s;
        s.calibration.tone_level_dbfs_peak = std::nan("");
        check(contains(configSaveProblem(s), "tone_level_dbfs_peak"),
              "save refuses a tone level that is not a number");
    }
    {
        AppState s;
        s.routing.capture_channels = 2;
        s.routing.playback_channels = 2;
        s.routing.pass_through.push_back({0, 1, 4000000u});
        check(contains(configSaveProblem(s), "pass-through delay"), "save refuses a delay over the limit");
    }
}

void testRoutingClamps() {
    std::printf("\n=== routing and calibration: clamps and hostile numbers ===\n");
    AppState s;
    std::vector<std::string> notes;
    std::string refusal;

    check(loadC(v4("{\"injection_percent\":150}"), s, notes, refusal), "loads: " + refusal);
    check(s.carrier1_injection_percent == 100.0 && anyNote(notes, "carrier 1 injection_percent: 150"),
          "injection over 100 is clamped with a note");
    {
        auto two = twoCarriersNoPlans();
        two->carrier2.injection_percent = -5.0;
        check(loadC(serializeConfig(*two), s, notes, refusal), "two carriers load");
    }
    check(s.carrier2.injection_percent == 0.0 && anyNote(notes, "carrier 2 injection_percent: -5"),
          "negative injection is clamped with a note");
    // The files below leave the numerology to the defaults and state no bandwidth,
    // and a load keeps the session's: back to automatic, since the 6 kHz of the
    // pair above is too narrow for the default FFT size on the stream air interface.
    s.modem.signal_bw = 0.f;
    s.ofdm.target_bw_hz = 0.f;
    check(loadC(v4("{\"injection_percent\":1e308}"), s, notes, refusal) &&
              s.carrier1_injection_percent == 100.0, "an enormous injection clamps");

    // A count or a delay outside its range is refused, naming the key and the range.
    refused(routing4("\"capture_channels\":99,\"playback_channels\":99"),
            "capture_channels: must be a whole number from 0 to 32 (the file has 99)",
            "counts above 32");
    refused(routing4("\"capture_channels\":-4,\"playback_channels\":-4"),
            "capture_channels: must be a whole number from 0 to 32 (the file has -4)",
            "negative counts");
    refused(routing4("\"capture_channels\":2,\"playback_channels\":2,\"pass_through\":["
                     "{\"capture\":0,\"playback\":0,\"delay_samples\":1e30}]"),
            "delay_samples: must be a whole number from 0 to 1920000", "a huge delay");
    refused(routing4("\"capture_channels\":2,\"playback_channels\":2,\"pass_through\":["
                     "{\"capture\":1,\"playback\":1,\"delay_samples\":-12}]"),
            "delay_samples: must be a whole number from 0 to 1920000", "a negative delay");
    check(loadC(routing4("\"capture_channels\":2,\"playback_channels\":2,\"pass_through\":["
                         "{\"capture\":0,\"playback\":0,\"delay_samples\":1920000}]"),
                s, notes, refusal) &&
              s.routing.pass_through.size() == 1 &&
              s.routing.pass_through[0].delay_samples == routing::kMaxPassThroughDelay,
          "the largest delay loads as written: " + refusal);

    const std::string cal = "\"calibration\":{\"pilot_injection_percent\":500,\"pilot_hz\":5,"
                            "\"spectrum_check_s\":0.01,\"tone_level_dbfs_peak\":20,"
                            "\"full_scale_volts_peak\":1000}";
    check(loadC(v4("{}", cal), s, notes, refusal), "calibration out of range loads: " + refusal);
    check(s.calibration.pilot_injection_percent == 100.0 && s.calibration.pilot_hz == 1000.0 &&
          s.calibration.spectrum_check_s == 0.5 && s.calibration.tone_level_dbfs_peak == 0.0 &&
          s.calibration.full_scale_volts_peak == 100.0, "each calibration field clamps");
    for (const char* k : {"pilot_injection_percent: 500", "pilot_hz: 5", "spectrum_check_s: 0.01",
                          "tone_level_dbfs_peak: 20", "full_scale_volts_peak: 1000"})
        check(anyNote(notes, std::string("calibration ") + k), std::string("note for ") + k);
    const std::string cal2 = "\"calibration\":{\"pilot_hz\":1e300,\"spectrum_check_s\":1e300,"
                             "\"tone_level_dbfs_peak\":-1e300}";
    check(loadC(v4("{}", cal2), s, notes, refusal) && s.calibration.pilot_hz == 100000.0 &&
              s.calibration.spectrum_check_s == 30.0 && s.calibration.tone_level_dbfs_peak == -60.0,
          "enormous calibration values clamp");

    // An unknown key keeps the loader's policy: loaded, then listed.
    check(loadC(routing4("\"florp\":1,\"pass_through\":[{\"capture\":0,\"playback\":0,"
                                      "\"delay_samples\":0,\"extra\":2}],\"capture_channels\":1,"
                                      "\"playback_channels\":1"), s, notes, refusal),
          "unknown routing keys load: " + refusal);
    check(anyNote(notes, "routing.florp") && anyNote(notes, "routing.pass_through[0].extra"),
          "unknown keys in the new sections are listed with their paths");

    // Duplicate identical entries: same playback twice is refused; same capture
    // to two playbacks is allowed.
    check(loadC(routing4("\"capture_channels\":1,\"playback_channels\":2,\"pass_through\":["
                                      "{\"capture\":0,\"playback\":0,\"delay_samples\":0},"
                                      "{\"capture\":0,\"playback\":1,\"delay_samples\":0}]"),
                             s, notes, refusal), "one capture feeding two playbacks loads: " + refusal);
    refused(routing4("\"capture_channels\":1,\"playback_channels\":2,\"pass_through\":["
                     "{\"capture\":0,\"playback\":0,\"delay_samples\":0},"
                     "{\"capture\":0,\"playback\":0,\"delay_samples\":0}]"),
            "target of two pass-through entries", "identical duplicate entries");
}

// ---- automatic device rate -------------------------------------------------

void testDeviceRateAutomatic() {
    std::printf("\n=== device rate: automatic or explicit ===\n");
    std::vector<std::string> notes;
    std::string refusal;

    AppState d;
    check(d.device_rate_automatic, "a new state is automatic");
    check(d.modem.sample_rate == 48000u, "a new state keeps modem.sample_rate = 48000");

    // The writer says which form it holds, and the stored rate stays.
    const std::string ja = serializeConfig(d);
    checkContains(ja, "\"device\":{\"sample_rate\":48000,\"automatic\":true", "automatic written");
    AppState b;
    b.device_rate_automatic = false;
    b.modem.sample_rate = 192000;
    check(loadC(ja, b, notes, refusal), "automatic file loads: " + refusal);
    check(b.device_rate_automatic && b.modem.sample_rate == 48000u, "automatic file loads as automatic");
    check(notes.empty(), "automatic file loads with no note");
    check(serializeConfig(b) == ja, "automatic round trip is stable");

    // Explicit, at a rate other than the default.
    AppState e;
    e.device_rate_automatic = false;
    e.modem.sample_rate = 96000;
    e.ofdm.sample_rate = 96000;
    const std::string je = serializeConfig(e);
    checkContains(je, "\"sample_rate\":96000,\"automatic\":false", "explicit written");
    AppState f;
    check(loadC(je, f, notes, refusal), "explicit file loads: " + refusal);
    check(!f.device_rate_automatic && f.modem.sample_rate == 96000u, "explicit file loads as explicit");
    check(notes.empty(), "explicit file loads with no note");
    check(serializeConfig(f) == je, "explicit round trip is stable");

    // A file from before the marker existed carries a rate and no marker:
    // explicit at that rate, whatever the state held, and no note.
    AppState g;
    check(g.device_rate_automatic, "target starts automatic");
    check(loadC("{\"version\":4,\"device\":{\"sample_rate\":96000},\"carriers\":[{}]}",
                g, notes, refusal), "old version 4 file loads: " + refusal);
    check(!g.device_rate_automatic && g.modem.sample_rate == 96000u,
          "a rate with no marker loads as explicit at that rate");
    check(notes.size() == 1 && anyNote(notes, "no modem section"),
          "old version 4 file: the only note is the absent modem section");

    // Version 2 and 3 files carry the rate they were made with.
    AppState h;
    check(loadC("{\"version\":3,\"modem\":{\"sample_rate\":48000}}", h, notes, refusal),
          "version 3 file loads: " + refusal);
    check(!h.device_rate_automatic, "a version 3 file loads as explicit");
    AppState h2;
    check(loadC("{\"version\":2,\"ofdm\":{\"fft_size\":256}}", h2, notes, refusal),
          "version 2 file loads: " + refusal);
    check(!h2.device_rate_automatic, "a version 2 file loads as explicit");

    // A device section is absent: the section takes its defaults (Automatic,
    // 48000 Hz as the last rate, no rate adaptation) with a note, whatever
    // the session held. The same file loads the same into two sessions.
    {
        const std::string trimmed = "{\"version\":4,\"carriers\":[{}]}";
        AppState fresh;
        AppState manual;
        manual.device_rate_automatic = false;
        manual.modem.sample_rate = 192000;
        manual.ofdm.sample_rate = 192000;
        manual.modem.enable_resampler = true;
        manual.modem.tx_sample_rate = 96000;
        std::vector<std::string> notes_fresh, notes_manual;
        check(loadC(trimmed, fresh, notes_fresh, refusal),
              "file without a device section loads into a new session: " + refusal);
        check(loadC(trimmed, manual, notes_manual, refusal),
              "file without a device section loads into a manual session: " + refusal);
        check(fresh.device_rate_automatic && fresh.modem.sample_rate == 48000u,
              "no device section: automatic, 48000 Hz (new session)");
        check(manual.device_rate_automatic && manual.modem.sample_rate == 48000u &&
              !manual.modem.enable_resampler && manual.modem.tx_sample_rate == 0u,
              "no device section: the same defaults in a session set by hand");
        check(anyNote(notes_fresh, "no device section") && anyNote(notes_manual, "no device section"),
              "no device section is noted in both sessions");
        check(fresh.modem.ofdm_sample_rate == manual.modem.ofdm_sample_rate &&
              fresh.modem.rx_sample_rate == manual.modem.rx_sample_rate &&
              fresh.modem.tx_sample_rate == manual.modem.tx_sample_rate &&
              fresh.modem.enable_resampler == manual.modem.enable_resampler,
              "the same trimmed file gives the same rate adaptation in both sessions");
        // A device section without a rate follows the same rule.
        AppState norate;
        norate.modem.sample_rate = 192000;
        norate.ofdm.sample_rate = 192000;
        check(loadC("{\"version\":4,\"device\":{\"automatic\":false},\"carriers\":[{}]}",
                    norate, notes, refusal), "device section without a rate loads: " + refusal);
        check(norate.modem.sample_rate == 48000u && !norate.device_rate_automatic &&
              anyNote(notes, "sample_rate is absent"),
              "device section without a rate: 48000 Hz with a note, not the session's rate");
    }

    // A file that leaves blocks out loads their defaults, not what the session held.
    {
        const auto used = std::make_unique<AppState>();
        used->tx_gain_db = -7.f;
        used->link_budget.tx_power_w = 123.f;
        used->alarm_thresh.level_low_db = -33.f;
        used->stream_configs[0].bitrate_bps = 9000;
        used->stream_configs[3].enabled = true;
        std::snprintf(used->presets[2].name, sizeof(used->presets[2].name), "Mine");
        used->active_preset_slot = 3;
        std::vector<std::string> said;
        check(loadC("{\"version\":4,\"carriers\":[{}],\"streams\":[{\"name\":\"One\"}]}", *used, said, refusal),
              "a file with few blocks loads: " + refusal);
        const auto fresh = std::make_unique<AppState>();
        check(used->tx_gain_db == fresh->tx_gain_db &&
                  used->link_budget.tx_power_w == fresh->link_budget.tx_power_w &&
                  used->alarm_thresh.level_low_db == fresh->alarm_thresh.level_low_db &&
                  used->active_preset_slot == fresh->active_preset_slot,
              "gain, link budget, alarms, and active preset left out: the defaults");
        check(used->stream_configs[0].bitrate_bps == fresh->stream_configs[0].bitrate_bps &&
                  !used->stream_configs[3].enabled,
              "what a short stream list leaves out: the defaults");
        check(used->presets[2].getName() == fresh->presets[2].getName(), "presets left out: the factory's");
    }

    // Hostile markers: a value that is not a boolean is refused, like every
    // other wrong-type key of a version 4 file, and the state stays as it was.
    // The sentence says what to write and does not claim anything is kept.
    const char* bad[] = {"1", "\"true\"", "null", "[true]", "{}"};
    for (const char* v : bad) {
        const std::string doc = std::string("{\"version\":4,\"device\":{\"sample_rate\":48000,"
                                            "\"automatic\":") + v + "},\"carriers\":[{}]}";
        refused(doc, "Not loaded: device automatic must be true or false; write true to follow "
                     "the devices' own rate or false to hold the sample_rate given.",
                std::string("marker ") + v);
    }

    // Automatic does not excuse a missing or unsupported rate.
    {
        AppState s;
        s.tx_gain_db = -4.f;
        check(!loadC("{\"version\":4,\"device\":{\"sample_rate\":0,\"automatic\":true},\"carriers\":[{}]}",
                     s, notes, refusal) && contains(refusal, "0 is not a rate"),
              "automatic with rate 0 is refused");
        check(s.device_rate_automatic && s.tx_gain_db == -4.f, "a refusal leaves the flag alone");

        // Automatic with a rate this build would snap: refused, so nothing is
        // derived from a snapped figure; the sentence names the rates to write.
        AppState t;
        const std::string before_t = serializeConfig(t);
        check(!loadC("{\"version\":4,\"device\":{\"sample_rate\":50000,\"automatic\":true},\"carriers\":[{}]}",
                     t, notes, refusal), "automatic with an unsupported rate is refused");
        checkContains(refusal, "device sample_rate 50000 Hz is not a rate this build runs at",
                      "automatic unsupported rate: the sentence names the rate");
        checkContains(refusal, "48000, 96000, 192000, 384000, or 768000 Hz",
                      "automatic unsupported rate: the sentence names the rates");
        check(serializeConfig(t) == before_t, "automatic unsupported rate: nothing applied");

        // Explicit with such a rate keeps the snap, with the note.
        AppState u;
        check(loadC("{\"version\":4,\"device\":{\"sample_rate\":50000,\"automatic\":false},\"carriers\":[{}]}",
                    u, notes, refusal), "explicit with an unsupported rate loads: " + refusal);
        check(!u.device_rate_automatic && u.modem.sample_rate == 48000u &&
              anyNote(notes, "not a supported rate"),
              "an explicit unsupported rate is snapped and noted");
    }

    // Save and load agree on the device rate: every rate the save check
    // accepts loads back unchanged (no note, same flag), and every rate the
    // loader would snap is refused at save.
    for (const bool automatic : {true, false}) {
        for (const uint32_t rate : {44100u, 88200u, 176400u, 50000u, 32000u, 8000u,
                                    48000u, 96000u, 192000u, 384000u, 768000u}) {
            AppState src;
            src.device_rate_automatic = automatic;
            src.modem.sample_rate = rate;   // the carrier stays at its 48000 Hz OFDM rate
            const std::string what = std::string(automatic ? "automatic " : "explicit ") +
                                     std::to_string(rate) + " Hz";
            const std::string problem = configSaveProblem(src);
            if (isSupportedSampleRate(rate)) {
                check(problem.empty(), what + ": the save check accepts it: " + problem);
                AppState back;
                std::vector<std::string> n;
                std::string r;
                const bool ok = loadC(serializeConfig(src), back, n, r);
                check(ok, what + ": the written file loads: " + r);
                std::string joined;
                for (const auto& x : n) joined += " [" + x + "]";
                check(ok && back.modem.sample_rate == rate &&
                      back.device_rate_automatic == automatic && n.empty(),
                      what + ": loads back as the same rate and flag with no note:" + joined);
            } else {
                checkContains(problem, "cannot be saved", what + ": the save check refuses it");
                checkContains(problem, "Rate list", what + ": the sentence says where to choose");
                std::string err;
                check(!saveSessionState(src, kTmp, err), what + ": saving is refused");
                std::remove(kTmp);
            }
        }
    }
    // A planned carrier survives an automatic rate the check accepts, and an
    // unsupported device rate is refused at save.
    {
        AppState pl;
        pl.device_rate_automatic = true;
        pl.modem.sample_rate = 96000;
        pl.ofdm.sample_rate = 96000;
        setPlan1(pl, makeSpec(500, 6500, 46.875, 0.0025));
        check(configSaveProblem(pl).empty(), "planned carrier at an automatic 96000 Hz saves: " +
                                             configSaveProblem(pl));
        AppState back;
        std::vector<std::string> n;
        std::string r;
        check(loadC(serializeConfig(pl), back, n, r), "planned carrier at 96000 Hz loads: " + r);
        check(back.modem.sample_rate == 96000u && back.device_rate_automatic && n.empty() &&
              back.plan1.has_value() && back.ofdm.sample_rate == pl.ofdm.sample_rate &&
              back.ofdm.fft_size == pl.ofdm.fft_size,
              "planned carrier at an automatic 96000 Hz reads back as the same numerology");
        pl.modem.sample_rate = 88200;
        checkContains(configSaveProblem(pl), "88200 Hz cannot be saved",
                      "a planned carrier at an automatic 88200 Hz is refused at save");
    }

    // Neither form is a reason to refuse a save.
    check(configSaveProblem(d).empty() && configSaveProblem(e).empty(),
          "both forms can be saved");
}

// ---------------------------------------------------------------------------
// What a file does not give about the modem is the default, whatever the
// session held: the same file loads the same every time.
// ---------------------------------------------------------------------------

void testModemDefaultsNotSession() {
    std::printf("\n=== modem settings the file does not give are the defaults ===\n");
    const auto otherModem = [](AppState& s) {
        ModemConfig& m = s.modem;
        m.center_freq = 9000.f;
        m.signal_bw = 6000.f;
        s.ofdm.target_bw_hz = 6000.f;
        m.lpf_taps = 101;
        m.tx_lpf_taps = 103;
        m.enable_afc = true;
        m.enable_rx_squelch = true;
        m.enable_dc_blocker = true;
        m.enable_iq_balance = true;
        m.dc_blocker_cutoff_hz = 11.f;
        m.rx_gain_db = 7.f;
        m.agc.target_rms = 0.11f;
        m.agc.attack_ms = 3.f;
        m.agc.release_ms = 333.f;
        m.agc.max_gain = 17.f;
        m.agc.max_step_db = 2.5f;
        m.agc.block_size = 77;
        m.squelch.open_threshold_db = -33.f;
        m.squelch.close_threshold_db = -44.f;
    };
    struct Case { const char* what; std::string json; bool noted; };
    const std::string some = "\"modem\":{\"enable_afc\":true,\"rx_gain_db\":3}";
    const Case cases[] = {
        {"version 5, no modem section",
         "{\"version\":5,\"device\":{\"sample_rate\":48000},\"carriers\":[{}]}", true},
        {"version 4, no modem section", v4("{}"), true},
        {"version 4, part of a modem section", v4("{}", some), false},
        {"version 3, no modem section", "{\"version\":3}", true},
        {"version 3, part of a modem section", "{\"version\":3," + some + "}", false},
        {"version 2, no modem section", "{\"version\":2}", true},
    };
    for (const Case& c : cases) {
        AppState fresh, other;
        otherModem(other);
        std::vector<std::string> n1, n2;
        std::string refusal;
        const std::string what = c.what;
        check(loadC(c.json, fresh, n1, refusal), what + ": loads into a new session: " + refusal);
        check(loadC(c.json, other, n2, refusal), what + ": loads into another session: " + refusal);
        check(eqModem(fresh.modem, other.modem) && eqOFDM(fresh.ofdm, other.ofdm) &&
                  sameDocument(fresh, other),
              what + ": the same result in both sessions");
        check(other.modem.center_freq == ModemConfig{}.center_freq &&
                  other.modem.lpf_taps == 0u,
              what + ": the defaults");
        check(anyNote(n2, "no modem section") == c.noted, what + ": the note");
    }
    // A carrier's plan places the carrier, not the default center.
    AppState src;
    setPlan1(src, makeSpec(500, 6500, 46.875, 0.0025));
    std::string json = serializeConfig(src);
    const size_t at = json.find("\"modem\":{");
    check(at != std::string::npos, "the written file has a modem section");
    if (at == std::string::npos) return;
    json.replace(at, 8, "\"other\":");
    AppState other;
    otherModem(other);
    std::vector<std::string> notes;
    std::string refusal;
    check(loadC(json, other, notes, refusal), "planned file without a modem section: " + refusal);
    check(other.modem.center_freq == src.modem.center_freq &&
              other.modem.center_freq != ModemConfig{}.center_freq,
          "the plan sets the center frequency");
}

// ---------------------------------------------------------------------------
// The load and save check against the engine's start check. The engine's rule
// is written here from the engine's own steps (the plan of each carrier made
// with its mode stated, receiver pull-in, validateCarriersCapped), not by
// calling carriersProblem(), so a difference between the two shows up.
// ---------------------------------------------------------------------------

std::string engineRuleSays(const AppState& st) {
    std::vector<CarrierPlan> plans;
    std::vector<int> pair;
    const auto pairKey = [](const ChannelRoute& r) {
        if (r.kind != RouteKind::IQ) return -1;
        return static_cast<int>(r.ch) * 65536 + static_cast<int>(r.ch_q);   // ordered, as the engine's key
    };
    for (size_t i = 0; i < (st.carrier2.enabled ? 2u : 1u); ++i) {
        const OFDMParams& o = (i == 0) ? st.ofdm : st.carrier2.ofdm;
        const FrameParams& f = (i == 0) ? st.frame : st.carrier2.frame;
        const int mode = linkModeFor(o.modulation, f.fec_rate);
        const std::vector<int> modes = mode >= 0 ? std::vector<int>{mode} : std::vector<int>{};
        const std::optional<CarrierSpec>& spec = (i == 0) ? st.plan1 : st.carrier2.plan;
        CarrierPlan p;
        if (spec.has_value()) {
            CarrierSpec sp = *spec;
            sp.modes = modes;
            p = withReceiverPullIn(derivePlan(st.modem.sample_rate, sp));
        } else {
            p.route = CarrierRoute::RealIF;
            p.center_hz = (i == 0) ? static_cast<double>(st.modem.center_freq) : st.carrier2.center_hz;
            p.device_rate = st.modem.sample_rate;
            p.ofdm = o;
            p.ofdm_rate_hz = static_cast<double>(o.sample_rate);
            p.modes = modes;
            p.highest_mode = mode;
            p.spacing_hz = o.subcarrierSpacing();
            const BandEdges e = occupiedBandEdgesHz(o);
            p.occupied_low_hz  = p.center_hz + e.low_hz;
            p.occupied_high_hz = p.center_hz + e.high_hz;
            p.ok = true;
            p = withReceiverPullIn(std::move(p));
        }
        if (i == 0) p.forced_tx_taps = st.modem.tx_lpf_taps;   // the length the engine's filter request carries
        plans.push_back(p);
        pair.push_back(pairKey(i == 0 ? st.carrier1_rx_route : st.carrier2.rx_route));
    }
    // The engine's levels: each carrier's injection, as carrierTxLevelsDb() reads them.
    std::vector<double> inj;
    inj.push_back(st.carrier1_injection_percent);
    if (st.carrier2.enabled) inj.push_back(st.carrier2.injection_percent);
    return validateCarriersCapped(plans, pair, carrierTxLevelsDb(inj));
}

void testEngineAgreement() {
    std::printf("\n=== load and save check against the engine's start check ===\n");
    struct Combo { Modulation m1; FECRate r1; Modulation m2; FECRate r2; };
    const Combo combos[] = {
        {Modulation::QPSK,    FECRate::Rate_1_2,  Modulation::QPSK,    FECRate::Rate_1_2},
        {Modulation::QAM64,   FECRate::Rate_3_4,  Modulation::QAM64,   FECRate::Rate_3_4},
        {Modulation::QAM1024, FECRate::Rate_8_9,  Modulation::QPSK,    FECRate::Rate_1_2},
        {Modulation::QPSK,    FECRate::Rate_1_2,  Modulation::QAM1024, FECRate::Rate_8_9},
        {Modulation::QAM256,  FECRate::Rate_2_3,  Modulation::QAM64,   FECRate::Rate_3_4}};
    std::vector<double> first_ok;
    size_t cases = 0, accepted = 0, refused_n = 0, agree = 0, load_agree = 0;
    for (const Combo& cb : combos) {
        double first = -1.0;
        for (double start = 7000.0; start <= 17500.0; start += 750.0) {
            AppState st;
            st.modem.sample_rate = 48000;
            st.carrier2.enabled = true;
            setPlan1(st, makeSpec(500, 6500, 46.875, 0.0025));
            setPlan2(st, makeSpec(start, start + 6000.0, 46.875, 0.0025));
            st.ofdm.modulation = cb.m1;
            st.frame.fec_rate = cb.r1;
            st.carrier2.ofdm.modulation = cb.m2;
            st.carrier2.frame.fec_rate = cb.r2;
            const std::string engine = engineRuleSays(st);
            const std::string loader = carriersProblem(st);
            ++cases;
            if (engine == loader) ++agree;
            else std::printf("  DISAGREE at %.0f Hz: engine [%s] config [%s]\n", start,
                             engine.c_str(), loader.c_str());
            // Save and load agree with it.
            std::string err;
            const bool saved = saveSessionState(st, kTmp, err);
            std::remove(kTmp);
            AppState back;
            std::vector<std::string> notes;
            std::string refusal;
            const bool loaded = loadConfigDocument(serializeConfig(st), back, notes, refusal);
            if (engine.empty()) {
                ++accepted;
                if (first < 0.0) first = start;
                if (saved && loaded) ++load_agree;
                else std::printf("  accepted by the engine rule at %.0f Hz but saved=%d loaded=%d: %s %s\n",
                                 start, saved ? 1 : 0, loaded ? 1 : 0, err.c_str(), refusal.c_str());
            } else {
                ++refused_n;
                if (!saved && !loaded && contains(err, engine) && contains(refusal, engine)) ++load_agree;
                else std::printf("  refused by the engine rule at %.0f Hz but saved=%d loaded=%d: [%s] [%s]\n",
                                 start, saved ? 1 : 0, loaded ? 1 : 0, err.c_str(), refusal.c_str());
            }
        }
        first_ok.push_back(first);
        std::printf("  modes %d/%d and %d/%d: first accepted start of carrier 2 %.0f Hz\n",
                    static_cast<int>(cb.m1), static_cast<int>(cb.r1),
                    static_cast<int>(cb.m2), static_cast<int>(cb.r2), first);
    }
    check(agree == cases, "the configuration check says what the engine rule says in every case (" +
          std::to_string(agree) + "/" + std::to_string(cases) + ")");
    check(load_agree == cases, "save and load follow the same verdict and sentence in every case (" +
          std::to_string(load_agree) + "/" + std::to_string(cases) + ")");
    check(accepted > 0 && refused_n > 0,
          "the set has both accepted and refused plans (" + std::to_string(accepted) + " and " +
          std::to_string(refused_n) + ")");
    bool differ = false;
    for (double f : first_ok) differ = differ || f != first_ok.front();
    check(differ, "the nearest accepted position follows the modes (not one figure for all)");

    // A position where a fixed top mode is refused for its neighbor carries
    // the planner's own sentence.
    {
        std::string fixed_says;
        for (double start = 17000.0; start >= 7500.0 && fixed_says.empty(); start -= 250.0) {
            AppState st;
            st.modem.sample_rate = 48000;
            st.carrier2.enabled = true;
            setPlan1(st, makeSpec(start, start + 5500.0, 46.875, 0.0025));
            setPlan2(st, makeSpec(500, 6500, 46.875, 0.0025));
            st.ofdm.modulation = Modulation::QAM1024;
            st.frame.fec_rate = FECRate::Rate_8_9;
            st.carrier2.ofdm.modulation = Modulation::QPSK;
            st.carrier2.frame.fec_rate = FECRate::Rate_1_2;
            fixed_says = carriersProblem(st);
        }
        checkContains(fixed_says, "the receive filters need at least", "the fixed top mode is refused with the planner's sentence");
    }
}

// ---------------------------------------------------------------------------
// I/Q carriers: the center is the derived plan's, a stored center that the
// plan does not use is said, and a plan that derives other numerology than the
// file was saved with is said.
// ---------------------------------------------------------------------------
void testPlanChangeNotices() {
    std::printf("\n=== derived numerology and I/Q centers ===\n");
    auto roundTrips = [](const AppState& st, AppState& back, std::vector<std::string>& notes) {
        std::string refusal;
        const bool ok = loadConfigDocument(serializeConfig(st), back, notes, refusal);
        if (!ok) std::printf("  load refused: %s\n", refusal.c_str());
        return ok;
    };
    // A one-sided I/Q band is centered on its own band.
    {
        AppState st;
        st.modem.sample_rate = 48000;
        const CarrierSpec spec = makeSpec(3000, 9000, 93.75, 0.005, CarrierRoute::IQPair);
        setPlan1(st, spec);
        const CarrierPlan p = derivePlan(48000, spec);
        check(p.ok && std::fabs(p.center_hz) > 1.0, "setup: a one-sided I/Q band has its own center");
        std::string err;
        check(saveSessionState(st, kTmp, err), "the one-sided I/Q plan is saved: " + err);
        std::remove(kTmp);
        AppState back;
        std::vector<std::string> notes;
        check(roundTrips(st, back, notes), "the one-sided I/Q plan loads");
        check(std::fabs(back.modem.center_freq - static_cast<float>(p.center_hz)) < 1e-3f,
              "the loaded center is the derived plan's");
        check(!anyNote(notes, "derives different numerology"), "an unchanged plan loads with no change notice");
        check(sameDocument(st, back), "the one-sided I/Q plan reads back unchanged");
    }
    // A band that holds 0 Hz ignores a stored center, and the loader says so.
    {
        AppState st;
        st.modem.sample_rate = 48000;
        CarrierSpec spec = makeSpec(-6000, 6000, 93.75, 0.005, CarrierRoute::IQPair);
        spec.center_hz = 5000.0;
        setPlan1(st, spec);
        AppState back;
        std::vector<std::string> notes;
        check(roundTrips(st, back, notes), "an I/Q band holding 0 Hz with a stored center loads");
        check(anyNote(notes, "the stored value is not used"),
              "the stored center that is not used is said");
        check(back.modem.center_freq == 0.f, "the loaded center is 0 Hz");
    }
    // A plan that now derives other numerology: edit the stamp the way an
    // earlier build would have written it.
    {
        AppState st;
        st.modem.sample_rate = 48000;
        setPlan1(st, makeSpec(500, 6500, 46.875, 0.0025));
        std::string doc = serializeConfig(st);
        const std::string key = "\"derived\":{\"fft_size\":";
        const size_t at = doc.find(key);
        check(at != std::string::npos, "setup: the document carries the derived stamp");
        if (at != std::string::npos) {
            const size_t num = at + key.size();
            const size_t end = doc.find_first_not_of("0123456789", num);
            const long was = std::strtol(doc.substr(num, end - num).c_str(), nullptr, 10);
            doc.replace(num, end - num, std::to_string(was * 2));
            AppState back;
            std::vector<std::string> notes;
            std::string refusal;
            check(loadConfigDocument(doc, back, notes, refusal), "a stamp that differs still loads: " + refusal);
            check(anyNote(notes, "derives different numerology") && anyNote(notes, "FFT size " + std::to_string(was * 2)),
                  "the change is said, with the old and new FFT size");
            check(back.ofdm.fft_size == static_cast<size_t>(was), "the plan's own numerology is the one applied");
        }
    }
    // The stamp also holds the pilots and the run list, so a build that derives
    // either differently is noticed: edit each the way an earlier build would
    // have written it.
    {
        AppState st;
        st.modem.sample_rate = 48000;
        setPlan1(st, makeSpec(500, 6500, 46.875, 0.0025));
        const std::string doc = serializeConfig(st);
        check(doc.find("\"derived\":{") != std::string::npos &&
                  doc.find("\"runs\":[{\"first_freq\":") != std::string::npos &&
                  doc.find("\"pilot_spacing\":", doc.find("\"derived\":{")) != std::string::npos,
              "the derived stamp carries the pilot spacing and the run list");
        auto edited = [&](const std::string& key, const std::string& value,
                          std::vector<std::string>& notes) {
            std::string d = doc;
            const size_t at = d.find(key, d.find("\"derived\":{"));
            if (at == std::string::npos) return false;
            const size_t num = at + key.size();
            const size_t end = d.find_first_not_of("0123456789", num);
            d.replace(num, end - num, value);
            AppState back;
            std::string refusal;
            return loadConfigDocument(d, back, notes, refusal);
        };
        std::vector<std::string> notes;
        check(edited("\"pilot_spacing\":", "99", notes) && anyNote(notes, "pilot spacing 99 is now"),
              "a changed pilot spacing in the stamp is said");
        notes.clear();
        check(edited("\"count\":", "1", notes) && anyNote(notes, "run list of active subcarriers"),
              "a changed run list in the stamp is said");
        notes.clear();
        AppState back;
        std::string refusal;
        check(loadConfigDocument(doc, back, notes, refusal) && !anyNote(notes, "derives different numerology"),
              "an unedited stamp loads with no numerology notice");
    }
}

// ---------------------------------------------------------------------------
// A carrier without a plan: its OFDM rate is held to the converter's rule at
// load and at save, as at start; a rate the converter reaches is kept, not
// moved to a rate of the Rate list.
// ---------------------------------------------------------------------------
void testUnplannedRate() {
    std::printf("\n=== OFDM rate of a carrier without a plan ===\n");
    const uint32_t bad = channelizer::kMaxUpsampling * 48000u + 1000u;
    AppState st;
    st.modem.sample_rate = 48000;
    st.ofdm.fft_size = 32768;
    st.ofdm.sample_rate = bad;
    const std::string why = carriersProblem(st);
    checkContains(why, "more than 64 times the device rate", "a single unplanned carrier past the converter's range is refused");
    checkContains(why, "carrier 1", "the sentence names the carrier");
    std::string err;
    check(!saveSessionState(st, kTmp, err), "saving it is refused");
    checkContains(err, "more than 64 times the device rate", "save message, rate");
    std::remove(kTmp);
    AppState back;
    std::vector<std::string> notes;
    std::string refusal;
    check(!loadConfigDocument(serializeConfig(st), back, notes, refusal), "loading it is refused");
    checkContains(refusal, "more than 64 times the device rate", "load message, rate");

    // The converter reaches 64 times the device rate, but it runs at about 0.06
    // times real time at 49 MHz: an OFDM rate above 1 MHz is refused at start
    // check, save, and load with a sentence that names the limit.
    {
        AppState fast;
        fast.modem.sample_rate = 768000;
        fast.ofdm.sample_rate = 1536000;
        const std::string lim = carriersProblem(fast);
        checkContains(lim, "1000000 Hz", "an OFDM rate of 1.536 MHz is refused with the limit named");
        checkContains(lim, "Carrier 1", "the limit sentence names the carrier");
        check(!saveSessionState(fast, kTmp, err), "saving an OFDM rate above the limit is refused");
        checkContains(err, "1000000 Hz", "save message, limit");
        std::remove(kTmp);
        AppState fast_back;
        notes.clear();
        check(!loadConfigDocument(serializeConfig(fast), fast_back, notes, refusal),
              "loading an OFDM rate above the limit is refused");
        checkContains(refusal, "1000000 Hz", "load message, limit");
        AppState edge;
        edge.modem.sample_rate = 768000;
        edge.ofdm.sample_rate = 1000000;
        // 122 Hz spacing: enough subcarriers for the pilots and the frame.
        edge.ofdm.fft_size = 8192;
        check(carriersProblem(edge).empty(), "an OFDM rate of exactly 1 MHz is accepted: " + carriersProblem(edge));
    }

    // An odd rate the converter reaches is kept through a round trip.
    AppState odd;
    odd.modem.sample_rate = 48000;
    odd.ofdm.sample_rate = 44100;
    check(carriersProblem(odd).empty(), "44100 Hz at a 48000 Hz device is accepted: " + carriersProblem(odd));
    check(saveSessionState(odd, kTmp, err), "44100 Hz is saved: " + err);
    std::remove(kTmp);
    AppState odd_back;
    notes.clear();
    check(loadConfigDocument(serializeConfig(odd), odd_back, notes, refusal), "44100 Hz loads: " + refusal);
    check(odd_back.ofdm.sample_rate == 44100u, "44100 Hz reads back as 44100 Hz");
    check(!anyNote(notes, "not a supported rate"), "no rate is moved to the Rate list");
}

// ---------------------------------------------------------------------------
// A carrier the link layer cannot be built on is refused at load and at save,
// as at start: too few data carriers for a preamble the receiver can acquire
// (even with 16 long symbols), and a cyclic prefix over half the FFT.
// ---------------------------------------------------------------------------
void testLinkRefusals() {
    std::printf("\n=== A carrier the link layer cannot be built on ===\n");
    const char* const acquire = "too few for a preamble the receiver can acquire";

    // Unplanned carrier 1 on four subcarriers; the builder's own sentence.
    AppState st;
    st.modem.sample_rate = 48000;
    st.ofdm.fft_size = 256;
    st.ofdm.sample_rate = 48000;
    st.ofdm.explicit_runs = {CarrierRun{0, 4, 8, 0, 0}};
    const std::string why = carriersProblem(st);
    checkContains(why, acquire, "four subcarriers: refused as not acquirable");
    checkContains(why, "Widen the carrier", "the sentence says what to do");
    std::string built;
    try {
        (void)makeCarrierLinkConfig(st.ofdm, CarrierModes{{0}});
    } catch (const std::invalid_argument& e) { built = e.what(); }
    check(!built.empty() && why == built, "the sentence is the link builder's: " + why);
    // 64 subcarriers with a pilot on every 4th: the stream air interface needs 8
    // pilots or more and a frame of at most 81 symbols.
    st.ofdm.pilot_spacing = 4;
    st.ofdm.explicit_runs = {CarrierRun{0, 64, 8, 0, 0}};
    st.modem.center_freq = 6000.f;   // 12 kHz upward of the center, clear of the fold
    check(carriersProblem(st).empty(), "sixty-four subcarriers are accepted: " + carriersProblem(st));

    // The same on carrier 2.
    AppState two;
    two.modem.sample_rate = 48000;
    two.carrier2.enabled = true;
    two.carrier2.center_hz = 18000.0;
    two.carrier2.ofdm.fft_size = 256;
    two.carrier2.ofdm.sample_rate = 48000;
    two.carrier2.ofdm.explicit_runs = {CarrierRun{0, 4, 8, 0, 0}};
    checkContains(carriersProblem(two), acquire, "carrier 2 on four subcarriers: refused as not acquirable");

    // A cyclic prefix over half the FFT.
    AppState cp;
    cp.modem.sample_rate = 48000;
    cp.ofdm.fft_size = 256;
    cp.ofdm.sample_rate = 48000;
    cp.ofdm.cp_samples = 129;
    checkContains(carriersProblem(cp), "longer than half the FFT size", "a prefix of 129 on FFT 256 is refused");
    cp.ofdm.cp_samples = 128;
    check(!contains(carriersProblem(cp), "longer than half"), "a prefix of exactly half is not refused for its length");

    // A planned carrier never gets this far: derivePlan holds a plan to at least
    // 24 data carriers, so a narrow plan is refused at load and save by the
    // planner's own sentence.
    const CarrierPlan dp = derivePlan(48000, makeSpec(1000, 1330, 46.875, 0.0025));
    check(!dp.ok && contains(dp.refusal, "data carriers"), "a narrow plan is refused by the planner: " + dp.refusal);
}

// ---------------------------------------------------------------------------
// A carrier's pinned preamble ("frame_profile"): written only when pinned,
// read back, refused when malformed, and held against what the plan needs.
// ---------------------------------------------------------------------------

// The layered (stereo) mode of each carrier and preset: written by its two code
// rates and ratio, absent when there is none.
void testLayers() {
    std::printf("\n=== layers: the stereo mode of a carrier or preset ===\n");
    std::vector<std::string> notes;
    std::string refusal;
    {
        // The factory's stereo presets come back as they went out.
        AppState d, back;
        check(loadC(serializeConfig(d), back, notes, refusal) && back.presets[8].frame.layered_mode == 60 &&
                  back.presets[9].frame.layered_mode == 60 && back.presets[10].frame.layered_mode == 60,
              "the stereo presets round trip: " + refusal);
        check(!contains(serializeConfig(d), "\"hier\""), "no hier block is written");
        for (auto& p : d.presets)
            if (p.frame.layered_mode != 0) p.valid = false;
        check(!contains(serializeConfig(d), "\"layers\""), "no stereo mode: no layers key is written");
    }

    // Every mode of the table goes out and comes back.
    for (int m = kLinkModeLayeredFrom; m < kLinkModeLayeredFrom + static_cast<int>(kLinkModeLayeredCount); ++m) {
        AppState a;
        a.presets[2].frame.layered_mode = static_cast<uint8_t>(m);
        a.presets[2].valid = true;
        AppState b;
        check(loadC(serializeConfig(a), b, notes, refusal) && b.presets[2].frame.layered_mode == m &&
                  b.frame.layered_mode == 0,
              "preset mode " + std::to_string(m) + " round trips");
    }

    const uint8_t mid1 = static_cast<uint8_t>(linkModeForLayers(FECRate::Rate_2_3, FECRate::Rate_1_2, 2));
    const uint8_t mid2 = static_cast<uint8_t>(linkModeForLayers(FECRate::Rate_1_2, FECRate::Rate_1_3, 2));
    check(mid1 != 255 && mid2 != 255, "the two test modes are in the table");
    {
        auto a = twoCarriersNoPlans();
        a->frame.layered_mode = mid1;
        a->carrier2.frame.layered_mode = mid2;
        const std::string json = serializeConfig(*a);
        checkContains(json, "\"layers\":{\"mid_rate\":\"2/3\",\"side_rate\":\"1/2\",\"ratio\":2}",
                      "carrier 1's stereo mode is written by its rates and ratio");
        AppState b;
        check(loadC(json, b, notes, refusal), "two carriers with stereo modes load: " + refusal);
        check(b.frame.layered_mode == mid1 && b.carrier2.frame.layered_mode == mid2,
              "both carriers keep their stereo mode");
        check(!anyNote(notes, "layers"), "no note about layers");
    }
    {
        AppState s;
        s.frame.layered_mode = s.carrier2.frame.layered_mode = mid1;
        check(loadC(v4("{\"fft_size\":512}"), s, notes, refusal) && s.frame.layered_mode == 0 &&
                  s.carrier2.frame.layered_mode == 0,
              "a file without the key loads both carriers with none");
    }
    const auto layers = [](const std::string& body) { return v4("{\"layers\":{" + body + "}}"); };
    refused(layers("\"mid_rate\":\"1/2\",\"side_rate\":\"9/10\",\"ratio\":2"),
            "carrier 1 layers: not allowed (there is no stereo mode with Mid 1/2, Side 9/10, and ratio 2)",
            "a combination the table does not have");
    refused(layers("\"mid_rate\":\"1/2\",\"side_rate\":\"1/2\",\"ratio\":4"), "carrier 1 layers ratio",
            "a ratio the table does not have");
    refused(layers("\"mid_rate\":\"1/7\",\"side_rate\":\"1/2\",\"ratio\":2"),
            "carrier 1 layers mid_rate: unknown value '1/7'", "an unknown code rate");
    refused(layers("\"mid_rate\":\"1/2\",\"ratio\":2"), "carrier 1 layers side_rate: missing", "a missing rate");
    refused(v4("{\"layers\":52}"), "carrier 1 layers: not an object", "layers as a number");

    // The block of earlier files is read and dropped; only a switched-on one is told.
    {
        AppState s;
        check(loadC(v4("{}", "\"hier\":{\"enabled\":false,\"mode\":3,\"alpha\":2}"), s, notes, refusal) &&
                  !anyNote(notes, "hier"),
              "an old hier block that was off is dropped in silence");
        check(loadC(v4("{}", "\"hier\":{\"enabled\":true,\"mode\":3,\"alpha\":2}"), s, notes, refusal) &&
                  anyNote(notes, "hier: this setting no longer exists"),
              "an old hier block that was on is dropped with a note");
    }
}

void testFrameProfile() {
    std::printf("\n=== frame_profile: pinned preamble ===\n");
    std::vector<std::string> notes;
    std::string refusal;

    // Nothing pinned: nothing written, and a file without the key loads at 0.
    {
        AppState d;
        check(!contains(serializeConfig(d), "frame_profile"), "both at 0: no frame_profile key is written");
        check(!contains(serializeConfig(*twoCarriersNoPlans()), "frame_profile"),
              "a state with two carriers and no pins writes no frame_profile");
        AppState b;
        check(loadC(serializeConfig(d), b, notes, refusal), "the plain document loads: " + refusal);
        check(b.frame.profile_long_syms == 0 && b.carrier2.frame.profile_long_syms == 0,
              "a file without the key loads both carriers at 0");
    }

    // The count the plan gives for a default carrier, to pin values around it.
    AppState base;
    check(loadC(serializeConfig(base), base, notes, refusal), "default state loads: " + refusal);
    const auto derivedOf = [](const OFDMParams& o, const FrameParams& f) {
        const int m = linkModeFor(o.modulation, f.fec_rate);
        check(m >= 0, "the carrier's modulation and code rate are a link mode");
        return preambleLongSymsOfPlan(o, {static_cast<uint8_t>(m)}, FrameParams{});
    };

    // A version 5 round trip: pinned on carrier 1, automatic on carrier 2.
    {
        auto a = twoCarriersNoPlans();
        const unsigned d1 = derivedOf(a->ofdm, a->frame);
        check(d1 < 16, "the test carrier leaves room to pin above the derived count");
        a->frame.profile_long_syms = static_cast<uint8_t>(d1 + 1);
        const std::string json = serializeConfig(*a);
        checkContains(json, "\"version\":5", "a pinned state writes version 5");
        checkContains(json, "\"frame_profile\":{\"long_syms\":" + std::to_string(d1 + 1) + "}",
                      "carrier 1 writes the pinned count and nothing else");
        check(!contains(json, "\"symbols\":"), "no frame length is written");
        const JsonValue root = JsonReader::parse(json);
        check(root.at("carriers").arr.at(0).has("frame_profile") &&
              !root.at("carriers").arr.at(1).has("frame_profile") &&
              !root.at("presets").arr.at(0).has("frame_profile"),
              "the pin is in its carrier's entry, not in a preset");
        AppState c;
        check(loadC(json, c, notes, refusal), "the pinned pair loads: " + refusal);
        check(c.frame.profile_long_syms == d1 + 1 && c.carrier2.frame.profile_long_syms == 0,
              "the pin and the zero come back");
        check(!anyNote(notes, "frame_profile"), "no note about frame_profile");
        check(serializeConfig(c) == json, "re-saved document equals the first");
    }

    // A version 4 file with a frame length: loaded, the length dropped with one
    // note, every other setting kept, and saved as version 5.
    {
        const auto held = twoCarriersNoPlans();
        AppState& s = *held;
        const std::string v = "{\"version\":4,\"tx_gain_db\":-3,\"device\":{\"sample_rate\":48000},"
                              "\"modem\":{\"signal_bw\":6000},"
                              "\"carriers\":[{\"modulation\":\"QPSK\",\"fft_size\":512,\"center_hz\":4000,\"frame_profile\":"
                              "{\"long_syms\":0,\"symbols\":150}},{\"center_hz\":18000,\"fft_size\":512,\"pilot_spacing\":8,"
                              "\"sample_rate\":48000,\"signal_bw\":8000,"
                              "\"frame_profile\":{\"long_syms\":9,\"symbols\":0}}]}";
        check(loadC(v, s, notes, refusal), "a version 4 file with a frame length loads: " + refusal);
        size_t said = 0;
        for (const auto& n : notes) if (contains(n, "frame_profile")) ++said;
        check(said == 1 && anyNote(notes, "carrier 1 frame_profile symbols: the frame length is no longer a "
                                          "setting (the air format fixes it), so your pinned length was dropped "
                                          "and your other settings were kept"),
              "one note, for the carrier that pinned a length (" + std::to_string(said) + " seen)");
        check(!anyNote(notes, "ignored a key"), "the old key is not reported as unknown");
        check(s.ofdm.modulation == Modulation::QPSK && s.tx_gain_db == -3.f &&
              s.frame.profile_long_syms == 0 && s.carrier2.frame.profile_long_syms == 9,
              "the other settings are kept");
        const std::string saved = serializeConfig(s);
        checkContains(saved, "\"version\":5", "it saves as version 5");
        check(!contains(saved, "\"symbols\":"), "without the frame length");
        AppState t;
        check(loadC(saved, t, notes, refusal) && !anyNote(notes, "frame_profile"),
              "and reloads with no note: " + refusal);
    }

    // A load never keeps a pin the session held: an absent key is 0, for both
    // fields and for both carriers, in a version 4 file and in an older one.
    {
        const auto pinned = [&]() {
            auto a = twoCarriersNoPlans();
            a->frame.profile_long_syms = 6;
            a->carrier2.frame.profile_long_syms = 5;
            std::string why;
            check(carriersProblem(*a).empty(), "the pinned test pair is valid: " + carriersProblem(*a));
            return a;
        };
        const auto c2entry = [](const std::string& extra) {
            return std::string("{\"center_hz\":18000,\"fft_size\":512,\"pilot_spacing\":8,\"sample_rate\":48000,"
                               "\"signal_bw\":8000") + (extra.empty() ? "" : "," + extra) + "}";
        };
        // Carrier 1 at FFT 512 in a 6 kHz band, stated by the file, clears
        // carrier 2 at 18 kHz.
        const std::string narrow = "\"modem\":{\"signal_bw\":6000}";
        const std::string c1entry = "{\"fft_size\":512,\"center_hz\":4000}";
        const auto zero = [](const AppState& s) {
            return s.frame.profile_long_syms == 0 && s.carrier2.frame.profile_long_syms == 0;
        };
        {
            auto s = pinned();
            check(!zero(*s), "setup: the session holds pins");
            check(loadC(serializeConfig(AppState{}), *s, notes, refusal), "plain file over pins: " + refusal);
            check(zero(*s), "a file without frame_profile loads the pins of both carriers at 0");
        }
        {
            auto s = pinned();
            check(loadC(v4("{\"fft_size\":512,\"frame_profile\":{\"symbols\":120}}"), *s, notes, refusal),
                  "symbols-only file over pins: " + refusal);
            check(zero(*s), "a file with only the old length leaves long_syms at 0, not the session's 6");
        }
        {
            auto s = pinned();
            check(loadC(v4("{\"fft_size\":512,\"frame_profile\":{\"long_syms\":4}}"), *s, notes, refusal),
                  "long_syms-only file over pins: " + refusal);
            check(s->frame.profile_long_syms == 4 && s->carrier2.frame.profile_long_syms == 0,
                  "a file with long_syms takes it, and carrier 2 has no pin");
        }
        {
            auto s = pinned();
            check(loadC(v4(c1entry + "," + c2entry("\"frame_profile\":{\"long_syms\":4}"), narrow), *s, notes, refusal),
                  "two-carrier file over pins: " + refusal);
            check(s->frame.profile_long_syms == 0 && s->carrier2.frame.profile_long_syms == 4,
                  "each carrier takes only its own entry's keys");
        }
        for (int ver = 2; ver <= 3; ++ver) {
            auto s = pinned();
            const std::string old = "{\"version\":" + std::to_string(ver) +
                                    ",\"device\":{\"sample_rate\":48000}}";
            check(loadC(old, *s, notes, refusal), "version " + std::to_string(ver) + " file over pins: " + refusal);
            check(zero(*s), "a version " + std::to_string(ver) + " file loads every pin at 0");
        }
        // The wiring a carrier entry does not state is the default too.
        {
            auto s = pinned();
            s->carrier2.injection_percent = 40.0;
            s->carrier2.stream_mask = 6;
            s->carrier1_injection_percent = 25.0;
            check(loadC(v4(c1entry + "," + c2entry(""), narrow), *s, notes, refusal), "bare two-carrier file: " + refusal);
            check(s->carrier2.injection_percent == 0.0 && s->carrier2.stream_mask == 0 &&
                  s->carrier1_injection_percent == 0.0,
                  "injection and streams a file does not state are the defaults");
        }
    }

    // Every key of a carrier entry is optional and takes its field's default when absent, never the
    // session's value: carrier 1 as carrier 2.
    {
        const auto held = []() {
            auto a = std::make_unique<AppState>();
            a->ofdm.modulation = Modulation::QAM64;
            a->ofdm.cyclic_prefix = CyclicPrefix::CP_1_32;
            a->ofdm.cp_window_taper_pct = 10.f;
            a->ofdm.papr_reserve_fraction = 0.1f;
            a->ofdm.normalize_level = true;
            a->ofdm.fft_size = 512;
            a->ofdm.pilot_spacing = 6;
            a->ofdm.pilot_boost_db = 5.f;
            a->ofdm.dc_null = false;
            a->ofdm.guard_left = 7;
            a->ofdm.guard_right = 9;
            a->frame.fec_rate = FECRate::Rate_4_5;
            a->frame.preamble_interval = 7;
            return a;
        };
        const OFDMParams d;
        const FrameParams fd;
        const auto isDefault = [&](const AppState& s) {
            return s.ofdm.modulation == d.modulation && s.ofdm.cyclic_prefix == d.cyclic_prefix &&
                   s.ofdm.cp_window_taper_pct == d.cp_window_taper_pct &&
                   s.ofdm.papr_reserve_fraction == d.papr_reserve_fraction &&
                   s.ofdm.normalize_level == d.normalize_level && s.ofdm.fft_size == d.fft_size &&
                   s.ofdm.pilot_spacing == d.pilot_spacing && s.ofdm.pilot_boost_db == d.pilot_boost_db &&
                   s.ofdm.dc_null == d.dc_null && s.ofdm.guard_left == d.guard_left &&
                   s.ofdm.guard_right == d.guard_right && s.frame.fec_rate == fd.fec_rate &&
                   s.frame.preamble_interval == fd.preamble_interval;
        };
        {
            auto s = held();
            check(!isDefault(*s), "setup: the session holds non-default carrier 1 settings");
            check(loadC(v4("{}"), *s, notes, refusal), "a bare carrier 1 entry over held settings: " + refusal);
            check(isDefault(*s), "carrier 1's modulation, cyclic prefix, window, PAPR reserve, FEC rate, preamble "
                                 "interval, and guard-based numerology take their defaults, not the session's");
        }
        {
            auto s = held();
            check(loadC(v4("{\"modulation\":\"QPSK\"}"), *s, notes, refusal), "one key over held settings: " + refusal);
            check(s->ofdm.modulation == Modulation::QPSK && s->ofdm.cyclic_prefix == d.cyclic_prefix &&
                      s->frame.fec_rate == fd.fec_rate && s->ofdm.fft_size == d.fft_size,
                  "a key the entry states is read; the others are the defaults");
        }
    }

    // Each rejection names the carrier, the key, and what is allowed.
    {
        const auto fp = [](const std::string& body) { return v4("{\"frame_profile\":{" + body + "}}"); };
        const std::string lo = "carrier 1 frame_profile long_syms: not allowed (it is ";
        refused(fp("\"long_syms\":40"), lo + "40); use 0 for 'from the plan' or a whole number from 2 to 16",
                "long_syms past 16");
        refused(fp("\"long_syms\":17"), lo + "17)", "long_syms 17");
        refused(fp("\"long_syms\":1"), lo + "1)", "long_syms 1");
        refused(fp("\"long_syms\":-3"), lo + "-3)", "long_syms negative");
        refused(fp("\"long_syms\":2.5"), lo + "2.5)", "long_syms not whole");
        refused(fp("\"long_syms\":\"6\""), "carrier 1 frame_profile long_syms: not a finite number", "long_syms as text");
        refused(fp("\"long_syms\":null"), "carrier 1 frame_profile long_syms: not a finite number", "long_syms null");
        refused(v4("{\"frame_profile\":[2,3]}"), "carrier 1 frame_profile: not an object", "frame_profile as array");
        refused("{\"version\":4,\"device\":{\"sample_rate\":48000},\"carriers\":[{},{\"frame_profile\":{\"long_syms\":99}}]}",
                "carrier 2 frame_profile long_syms: not allowed (it is 99)", "the path names carrier 2");
        // 0 is accepted, and whatever a version 4 file holds under "symbols" is dropped.
        AppState s;
        check(loadC(fp("\"long_syms\":0,\"symbols\":0"), s, notes, refusal) &&
              s.frame.profile_long_syms == 0 && !anyNote(notes, "frame_profile"),
              "zeros load as automatic with no note: " + refusal);
        for (const char* odd : {"1", "4097", "-1", "10.5", "1e30", "true"}) {
            check(loadC(fp(std::string("\"symbols\":") + odd), s, notes, refusal) &&
                  anyNote(notes, "your pinned length was dropped"),
                  std::string("a dropped length of ") + odd + " refuses nothing: " + refusal);
        }
    }

    // A pin between the acquisition minimum and the derived K costs the robust
    // modes preamble energy, so it is refused: default numerology with BPSK 1/4
    // declared derives K 4 against a minimum of 2, and FFT 64 at 12 kHz derives 5.
    {
        const std::vector<uint8_t> robust{static_cast<uint8_t>(linkModeFor(Modulation::BPSK, FECRate::Rate_1_4))};
        const auto refusedK = [&](const OFDMParams& o, unsigned k) {
            FrameParams f;
            f.profile_long_syms = static_cast<uint8_t>(k);
            try { (void)preambleLongSymsOfPlan(o, robust, f); } catch (const std::invalid_argument& e) { return std::string(e.what()); }
            return std::string();
        };
        OFDMParams d = base.ofdm;
        const unsigned dk = preambleLongSymsOfPlan(d, robust, FrameParams{});
        const unsigned dmin = std::max<unsigned>(2u, linkPreambleMinLongSyms(d));
        check(dk > dmin, "default numerology: the derived K (" + std::to_string(dk) +
                         ") is above the acquisition minimum (" + std::to_string(dmin) + ")");
        checkContains(refusedK(d, dmin), "below the " + std::to_string(dk) + " this plan's most robust mode needs",
                      "default numerology: a pin at the acquisition minimum is refused");
        check(refusedK(d, dk).empty(), "default numerology: a pin at the derived K is accepted");
        CarrierModes forced{robust};
        check(makeCarrierLinkConfig(d, forced).air.preamble_long_syms == dk,
              "the plan check and the link builder derive the same K");
        forced.preamble_long_syms = static_cast<uint8_t>(dk + 1);
        check(makeCarrierLinkConfig(d, forced).air.preamble_long_syms == dk + 1,
              "the link configuration carries the pinned count");
        OFDMParams n;
        n.fft_size = 64;
        n.sample_rate = 12000;
        const unsigned nk = preambleLongSymsOfPlan(n, robust, FrameParams{});
        const unsigned nmin = std::max<unsigned>(2u, linkPreambleMinLongSyms(n));
        check(nk > nmin, "FFT 64 at 12 kHz: the derived K (" + std::to_string(nk) +
                         ") is above the acquisition minimum (" + std::to_string(nmin) + ")");
        checkContains(refusedK(n, nmin), "below the " + std::to_string(nk) + " this plan's most robust mode needs",
                      "FFT 64 at 12 kHz: a pin at the acquisition minimum is refused");
        check(refusedK(n, nk).empty(), "FFT 64 at 12 kHz: a pin at the derived K is accepted");
    }

    // The helper itself, on the narrowest carrier the link takes, whose most
    // robust mode needs a preamble of more than 2.
    {
        OFDMParams o;
        o.fft_size = 256;
        o.sample_rate = 48000;
        size_t n_pick = 0;
        const std::vector<uint8_t> modes{kLinkModeLowRateFrom};   // BPSK 1/4
        for (size_t n = 8; n <= 120 && n_pick == 0; ++n) {
            o.explicit_runs = {CarrierRun{0, static_cast<uint32_t>(n), 4, 0, 0}};
            if (carrierLinkProblem(o).empty()) n_pick = n;
        }
        check(n_pick != 0, "the link takes a carrier of up to 120 subcarriers");
        if (n_pick == 0) return;
        const auto sentence = [&](uint8_t k) {
            FrameParams f;
            f.profile_long_syms = k;
            try { (void)preambleLongSymsOfPlan(o, modes, f); } catch (const std::invalid_argument& e) { return std::string(e.what()); }
            return std::string();
        };
        // The floor is the K automatic derives for the declared modes, which is
        // at least what the receiver needs to acquire at all.
        const unsigned acq_min = linkPreambleMinLongSyms(o);
        const unsigned min_k = preambleLongSymsOfPlan(o, modes, FrameParams{});
        check(min_k >= 3, "its most robust mode needs at least 3 long symbols");
        const CarrierAir derived = makeCarrierLinkConfig(o, CarrierModes{modes}).air;
        check(min_k == derived.preamble_long_syms, "the plan check and the link builder derive the same K");
        check(min_k >= acq_min, "the derived K is not below the acquisition minimum");
        const std::string low_k = sentence(static_cast<uint8_t>(min_k - 1));
        checkContains(low_k, "Frame profile long_syms is " + std::to_string(min_k - 1) + ", below the " +
                             std::to_string(min_k) + " this plan's most robust mode needs to acquire its preamble",
                      "K below the derived K is refused, naming value and the derived K");
        checkContains(low_k, "Set it to 0 for automatic.", "the K sentence names the way out");
        check(sentence(static_cast<uint8_t>(min_k)).empty(), "K at the minimum is accepted");
        checkContains(sentence(17), "above the 16", "K 17 is refused");
        FrameParams f;
        f.profile_long_syms = static_cast<uint8_t>(min_k + 1);
        CarrierModes forced{modes};
        forced.preamble_long_syms = static_cast<uint8_t>(preambleLongSymsOfPlan(o, modes, f));
        const CarrierAir p = makeCarrierLinkConfig(o, forced).air;
        check(p.preamble_long_syms == min_k + 1 && p.frame.symbols == derived.frame.symbols,
              "a pinned K is used as given, the frame length stays derived");
    }
}

// ---------------------------------------------------------------------------
// The I/Q image rejection, the pair's DC cutoff, and the keep-out levels: saved,
// loaded, refused when malformed, and judged by the check the way the engine's
// start check judges them.
// ---------------------------------------------------------------------------

void testImageDcAndKeepOutLevels() {
    std::printf("\n=== I/Q image rejection, pair DC cutoff, keep-out levels ===\n");
    const auto iqRoute = [](uint16_t i, uint16_t q) {
        ChannelRoute r;
        r.kind = RouteKind::IQ;
        r.ch = i;
        r.ch_q = q;
        return r;
    };
    const auto mirrored = [&](double irr1, double irr2, Modulation m, FECRate f) {
        auto st = std::make_unique<AppState>();
        st->modem.sample_rate = 48000;
        st->carrier2.enabled = true;
        CarrierSpec a = makeSpec(-8000, -2000, 93.75, 0.004, CarrierRoute::IQPair);
        CarrierSpec b = makeSpec(2000, 8000, 93.75, 0.004, CarrierRoute::IQPair);
        if (irr1 > 0.0) a.iq_image_rejection_db = irr1;
        if (irr2 > 0.0) b.iq_image_rejection_db = irr2;
        setPlan1(*st, a);
        setPlan2(*st, b);
        st->ofdm.modulation = m;
        st->frame.fec_rate = f;
        st->carrier2.ofdm.modulation = m;
        st->carrier2.frame.fec_rate = f;
        st->routing.capture_channels = 2;
        st->routing.playback_channels = 4;
        st->carrier1_tx_route = iqRoute(0, 1);
        st->carrier2.tx_route = iqRoute(2, 3);
        st->carrier1_rx_route = iqRoute(0, 1);
        st->carrier2.rx_route = iqRoute(0, 1);
        return st;
    };

    // ---- the image: refused at the default, accepted when 58 dB is stated; check = engine ----
    {
        auto st = mirrored(0.0, 0.0, Modulation::QAM4096, FECRate::Rate_9_10);
        const std::string at_default = carriersProblem(*st);
        std::printf("  mirrored 4096-QAM 9/10, default image rejection: [%s]\n", at_default.c_str());
        checkContains(at_default, "I/Q image", "mirrored 4096-QAM 9/10 at the default image rejection is refused with the image sentence");
        check(at_default == engineRuleSays(*st), "the check says what the engine's steps say (default image rejection)");
        // The same state in a file: the load refuses with that sentence.
        AppState back;
        std::vector<std::string> notes;
        std::string refusal;
        const std::string json = serializeConfig(*st);
        const bool pair_loaded = loadConfigDocument(json, back, notes, refusal);
        check(!pair_loaded && contains(refusal, "I/Q image"),
              "the saved file of that pair is refused at load with the image sentence: " + refusal);

        auto good = mirrored(58.0, 58.0, Modulation::QAM4096, FECRate::Rate_9_10);
        check(carriersProblem(*good).empty() && engineRuleSays(*good).empty(),
              "58 dB stated on both: accepted by the check and the engine's steps: " + carriersProblem(*good));
        // The pair is judged by the lowest figure stated on it.
        auto mixed = mirrored(58.0, 45.0, Modulation::QAM4096, FECRate::Rate_9_10);
        check(!carriersProblem(*mixed).empty() && carriersProblem(*mixed) == engineRuleSays(*mixed),
              "58 dB on one carrier and 45 dB on the other: judged at the lower, same sentence in both");
        // 1024-QAM 8/9 is accepted at the default.
        auto m1024 = mirrored(0.0, 0.0, Modulation::QAM1024, FECRate::Rate_8_9);
        check(carriersProblem(*m1024).empty() && engineRuleSays(*m1024).empty(),
              "mirrored 1024-QAM 8/9 at the default image rejection: accepted: " + carriersProblem(*m1024));

        // Round trip of the stated figure; the key is written for I/Q plans only.
        AppState good_back;
        const std::string gj = serializeConfig(*good);
        checkContains(gj, "\"iq_image_rejection_db\":58", "the stated image rejection is written");
        const bool good_loaded = loadC(gj, good_back, notes, refusal);
        check(good_loaded, "the pair with 58 dB loads: " + refusal);
        check(good_back.plan1.has_value() && good_back.plan1->iq_image_rejection_db == 58.0 &&
              good_back.carrier2.plan.has_value() && good_back.carrier2.plan->iq_image_rejection_db == 58.0,
              "the stated image rejection round trips on both carriers");
        check(serializeConfig(good_back) == gj, "re-saved document equals the first");
        AppState def;
        setPlan1(def, makeSpec(-8000, -2000, 93.75, 0.004, CarrierRoute::IQPair));
        const std::string dj = serializeConfig(def);
        AppState def_back;
        const bool def_loaded = loadConfigDocument(dj, def_back, notes, refusal);
        check(def_loaded && def_back.plan1.has_value() &&
              def_back.plan1->iq_image_rejection_db == kIqImageRejectionDefaultDb,
              "an unstated figure comes back as the default: " + refusal);
        AppState real;
        setPlan1(real, makeSpec(500, 6500, 46.875, 0.0025));
        check(!contains(serializeConfig(real), "iq_image_rejection_db"), "a real-IF plan writes no image rejection");

    }

    // ---- hostile values: refused with a sentence, nothing applied ----
    {
        const std::string seg = "\"segments\":[{\"low_hz\":-9000,\"high_hz\":-1000}],"
                                "\"subcarrier_spacing_hz\":46.875,\"cp_duration_s\":0.0105,";
        const auto iqp = [&](const std::string& extra) {
            return "{\"plan\":{" + seg + "\"route\":\"iq_pair\"" + (extra.empty() ? "" : "," + extra) + "}}";
        };
        const auto realp = [&](const std::string& extra) {
            return "{\"plan\":{\"segments\":[{\"low_hz\":500,\"high_hz\":6500}],"
                   "\"subcarrier_spacing_hz\":46.875,\"cp_duration_s\":0.0025,\"route\":\"real_if\"" +
                   (extra.empty() ? "" : "," + extra) + "}}";
        };
        AppState probe;
        std::vector<std::string> n;
        std::string r;
        const bool l55 = loadC(v4(iqp("\"iq_image_rejection_db\":55")), probe, n, r);
        check(l55 && probe.plan1.has_value() && probe.plan1->iq_image_rejection_db == 55.0,
              "a stated 55 dB loads: " + r);
        refused(v4(iqp("\"iq_image_rejection_db\":0")), "iq_image_rejection_db: not a positive number", "image rejection 0");
        refused(v4(iqp("\"iq_image_rejection_db\":-20")), "iq_image_rejection_db: not a positive number", "image rejection negative");
        refused(v4(iqp("\"iq_image_rejection_db\":1e300")), "iq_image_rejection_db: not a positive number", "image rejection huge");
        refused(v4(iqp("\"iq_image_rejection_db\":200.5")), "iq_image_rejection_db: not a positive number", "image rejection past the limit");
        refused(v4(iqp("\"iq_image_rejection_db\":\"58\"")), "iq_image_rejection_db: not a finite number", "image rejection as text");
        refused(v4(iqp("\"iq_image_rejection_db\":null")), "iq_image_rejection_db: not a finite number", "image rejection null");
        refused(v4(iqp("\"iq_image_rejection_db\":[58]")), "iq_image_rejection_db: not a finite number", "image rejection as array");
        refused(v4(iqp("\"iq_image_rejection_db\":true")), "iq_image_rejection_db: not a finite number", "image rejection boolean");
        refused(v4(iqp("\"iq_image_rejection_db\":NaN")), "", "image rejection NaN literal");
        refused(v4(realp("\"iq_image_rejection_db\":52")), "iq_image_rejection_db: not allowed on a real-IF plan", "image rejection on a real-IF plan");

        // keep_out_level_db: one level or null per keep-out.
        const std::string ko = "\"keep_out\":[{\"low_hz\":2000,\"high_hz\":2500},{\"low_hz\":3000,\"high_hz\":3500}]";
        const bool l20 = loadC(v4(iqp(ko + ",\"keep_out_level_db\":[20,null]")), probe, n, r);
        check(l20 && probe.plan1.has_value() && probe.plan1->keep_out_level_db.size() == 2 &&
              probe.plan1->keep_out_level_db[0] == 20.0 && std::isnan(probe.plan1->keep_out_level_db[1]),
              "keep_out_level_db [20, null] loads: " + r);
        const bool lnone = loadC(v4(iqp(ko)), probe, n, r);
        check(lnone && probe.plan1.has_value() && probe.plan1->keep_out_level_db.empty(),
              "a missing keep_out_level_db leaves every level unstated: " + r);
        refused(v4(iqp(ko + ",\"keep_out_level_db\":5")), "keep_out_level_db: not an array", "levels as a number");
        refused(v4(iqp(ko + ",\"keep_out_level_db\":\"20\"")), "keep_out_level_db: not an array", "levels as text");
        refused(v4(iqp(ko + ",\"keep_out_level_db\":{}")), "keep_out_level_db: not an array", "levels as an object");
        refused(v4(iqp(ko + ",\"keep_out_level_db\":null")), "keep_out_level_db: not an array", "levels as null");
        refused(v4(iqp(ko + ",\"keep_out_level_db\":[20]")), "keep_out_level_db: not an array of one level per keep_out entry", "one level for two keep-outs");
        refused(v4(iqp(ko + ",\"keep_out_level_db\":[1,2,3]")), "keep_out_level_db: not an array of one level per keep_out entry", "three levels for two keep-outs");
        refused(v4(iqp(ko + ",\"keep_out_level_db\":[]")), "keep_out_level_db: not an array of one level per keep_out entry", "no levels for two keep-outs");
        refused(v4(iqp(ko + ",\"keep_out_level_db\":[\"x\",null]")), "keep_out_level_db[0]: not a finite number", "a text level");
        refused(v4(iqp(ko + ",\"keep_out_level_db\":[true,null]")), "keep_out_level_db[0]: not a finite number", "a boolean level");
        refused(v4(iqp(ko + ",\"keep_out_level_db\":[[1],null]")), "keep_out_level_db[0]: not a finite number", "an array level");
        refused(v4(iqp(ko + ",\"keep_out_level_db\":[null,1e300]")), "keep_out_level_db[1]: not a finite number within", "a huge level");
        refused(v4(iqp(ko + ",\"keep_out_level_db\":[-1e300,null]")), "keep_out_level_db[0]: not a finite number within", "a hugely negative level");
        refused(v4(iqp(ko + ",\"keep_out_level_db\":[NaN,null]")), "", "a NaN level literal");
        refused(v4(iqp("\"keep_out_level_db\":[1]")), "keep_out_level_db: not an array of one level per keep_out entry", "a level with no keep-out at all");
    }

    // ---- the keep-out levels round trip, and the check judges a stated level ----
    {
        CarrierSpec sp = makeSpec(5000, 11000, 46.875, 0.0105);
        sp.keep_out.push_back({500, 1000});
        sp.keep_out.push_back({16000, 16500});
        sp.keep_out_level_db = {std::nan(""), 25.0};
        AppState st;
        st.modem.sample_rate = 48000;
        setPlan1(st, sp);
        const std::string js = serializeConfig(st);
        checkContains(js, "\"keep_out_level_db\":[null,25]", "the levels are written next to the keep-outs, null for unstated");
        AppState back;
        std::vector<std::string> notes;
        std::string refusal;
        const bool lvl_loaded = loadConfigDocument(js, back, notes, refusal);
        check(lvl_loaded, "levels load: " + refusal);
        std::string why;
        check(eqCarriers(st, back, why) && serializeConfig(back) == js, "keep-out levels round trip (" + why + ")");
        AppState none;
        CarrierSpec s2 = sp;
        s2.keep_out_level_db.clear();
        setPlan1(none, s2);
        check(!contains(serializeConfig(none), "keep_out_level_db"), "no stated level writes no key");

        // Scan the keep-out distance at 1024-QAM 8/9: where the unstated keep-out is accepted and a
        // stated +40 dB keep-out is refused, the load check says what the engine's steps say.
        size_t found = 0, agree = 0, total = 0;
        for (double gap = 300.0; gap <= 9000.0; gap += 300.0) {
            AppState s;
            s.modem.sample_rate = 48000;
            CarrierSpec c = makeSpec(3000, 9000, 46.875, 0.0105);
            c.keep_out.push_back({9000 + gap, 9000 + gap + 600});
            if (!derivePlan(48000, c).ok) continue;   // the filter cannot be built that close
            setPlan1(s, c);
            s.ofdm.modulation = Modulation::QAM1024;
            s.frame.fec_rate = FECRate::Rate_8_9;
            const std::string unstated = carriersProblem(s);
            c.keep_out_level_db = {40.0};
            setPlan1(s, c);
            s.ofdm.modulation = Modulation::QAM1024;
            s.frame.fec_rate = FECRate::Rate_8_9;
            const std::string stated = carriersProblem(s);
            ++total;
            if (stated != engineRuleSays(s))
                std::printf("  DISAGREE at gap %.0f: check [%s] engine [%s]\n", gap, stated.c_str(), engineRuleSays(s).c_str());
            else
                ++agree;
            std::string err;
            const bool saved = saveSessionState(s, kTmp, err);
            std::remove(kTmp);
            AppState b2;
            const bool loaded = loadConfigDocument(serializeConfig(s), b2, notes, refusal);
            if (!stated.empty()) {
                check(!saved && !loaded && contains(refusal, stated),
                      "a refused stated level is refused on save and load with the planner's sentence (gap " +
                          std::to_string(static_cast<int>(gap)) + ")");
                if (unstated.empty()) ++found;
            } else {
                check(saved && loaded, "an accepted stated level saves and loads (gap " + std::to_string(static_cast<int>(gap)) + ")");
            }
        }
        std::printf("  keep-out scan: %zu of %zu gaps agree, %zu gaps where only the stated level refuses\n", agree, total, found);
        check(agree == total, "the check and the engine's steps agree at every keep-out distance");
        check(found > 0, "a distance exists where an unstated keep-out passes and a stated +40 dB one is refused");
    }

    // ---- the pair's DC cutoff: a one-sided carrier far from 0 Hz on a pair with a carrier that sits
    // just under 0 Hz. The router runs the smaller cutoff on the pair, so the far carrier's DC leak is judged
    // at that cutoff (and, with a stated level, at the strongest carrier's level), not at its own. ----
    {
        size_t cases = 0, agree = 0, only_shared = 0;
        for (double hi1 = -100.0; hi1 >= -700.0; hi1 -= 100.0)
        for (double lo = 3000.0; lo <= 7000.0; lo += 1000.0) {
            AppState st;
            st.modem.sample_rate = 48000;
            st.carrier2.enabled = true;
            setPlan1(st, makeSpec(hi1 - 6000.0, hi1, 93.75, 0.004, CarrierRoute::IQPair));
            setPlan2(st, makeSpec(lo, lo + 6000.0, 93.75, 0.004, CarrierRoute::IQPair));
            // Carrier 2 is 26 dB under carrier 1, so on a shared pair it sees the same offset 26 dB higher.
            st.carrier1_injection_percent = 100.0;
            st.carrier2.injection_percent = 5.0;
            for (const Modulation m : {Modulation::QAM256, Modulation::QAM1024, Modulation::QAM4096}) {
                st.ofdm.modulation = st.carrier2.ofdm.modulation = m;
                st.frame.fec_rate = st.carrier2.frame.fec_rate =
                    m == Modulation::QAM4096 ? FECRate::Rate_9_10 : FECRate::Rate_8_9;
                st.carrier1_rx_route = iqRoute(0, 1);
                st.carrier2.rx_route = iqRoute(0, 1);
                const std::string shared = carriersProblem(st);
                st.carrier2.rx_route = iqRoute(2, 3);
                const std::string apart = carriersProblem(st);
                st.carrier2.rx_route = iqRoute(0, 1);
                ++cases;
                if (shared == engineRuleSays(st))
                    ++agree;
                else
                    std::printf("  DISAGREE at %.0f: check [%s] engine [%s]\n", lo, shared.c_str(), engineRuleSays(st).c_str());
                if (contains(shared, "DC leak") && !contains(apart, "DC leak")) {
                    if (only_shared == 0)
                        std::printf("  first case refused only on the shared pair, carrier 2 at %.0f Hz, carrier 1 ends at %.0f Hz: [%s]\n", lo, hi1, shared.c_str());
                    ++only_shared;
                    checkContains(shared, "cutoff", "the DC leak sentence names the pair cutoff");
                }
            }
        }
        std::printf("  pair DC cutoff scan: %zu of %zu cases agree, %zu refused only on the shared pair\n", agree, cases, only_shared);
        check(agree == cases, "the check says what the engine's steps say for a one-sided carrier beside a straddling one");
        // Sharing the pair changes the verdict somewhere (the mirrored image of the louder carrier), so the pair
        // key reaches the judgment; no geometry tried makes the DC leak itself decide (the filter removes a point
        // 0 Hz away from a band thousands of Hz off at the figures the pair cutoff gives).
        check(only_shared == 0, "the DC leak never decides where the filter can remove a point this far from the band");
    }
}


// ---- numbers from outside: strict integers, one-pass repairs ------------------

/** `json` with the number after the first `"key":` found at or after `anchor`
 *  replaced by `text`. An empty `anchor` starts at the top; a `"streams":`
 *  anchor means the last one, which is the top-level stream table. */
std::string withNumber(const std::string& json, const std::string& anchor,
                       const std::string& key, const std::string& text) {
    size_t from = 0;
    if (!anchor.empty()) {
        from = anchor == "\"streams\":" ? json.rfind(anchor) : json.find(anchor);
        if (from == std::string::npos) return json;
    }
    const std::string k = "\"" + key + "\":";
    const size_t at = json.find(k, from);
    if (at == std::string::npos) return json;
    const size_t b = at + k.size();
    size_t e = b;
    while (e < json.size() && (json[e] == '-' || json[e] == '+' || json[e] == '.' ||
                               json[e] == 'e' || json[e] == 'E' ||
                               (json[e] >= '0' && json[e] <= '9')))
        ++e;
    return json.substr(0, b) + text + json.substr(e);
}

/** What the loader and the saver do with a file. `Stable`: accepted, and
 *  load, save, load gives the same state and the second save is the same
 *  text as the first. */
enum class Fate { Refused, Stable, Unstable };

Fate loadSaveLoad(const std::string& json, std::string& why) {
    AppState a;
    std::vector<std::string> notes;
    std::string refusal;
    if (!loadConfigDocument(json, a, notes, refusal)) { why = refusal; return Fate::Refused; }
    for (const std::string& n : notes)
        if (contains(n, "will refuse")) { why = "load note: " + n; return Fate::Unstable; }
    const std::string engine = carriersProblem(a);
    if (!engine.empty()) { why = "accepted, but the engine refuses: " + engine; return Fate::Unstable; }
    const std::string saver = configSaveProblem(a);
    if (!saver.empty()) { why = "accepted, but it cannot be saved: " + saver; return Fate::Unstable; }
    const std::string s1 = serializeConfig(a);
    AppState b;
    std::vector<std::string> notes2;
    std::string refusal2;
    if (!loadConfigDocument(s1, b, notes2, refusal2)) {
        why = "the saved file is refused: " + refusal2;
        return Fate::Unstable;
    }
    for (const std::string& n : notes2)
        if (!contains(n, "preamble_interval is not used")) {
            why = "the second load repairs again: " + n;
            return Fate::Unstable;
        }
    const std::string s2 = serializeConfig(b);
    if (s1 != s2) {
        size_t i = 0;
        while (i < s1.size() && i < s2.size() && s1[i] == s2[i]) ++i;
        why = "second save differs at byte " + std::to_string(i) + ": " +
              s1.substr(i > 30 ? i - 30 : 0, 80) + " | " + s2.substr(i > 30 ? i - 30 : 0, 80);
        return Fate::Unstable;
    }
    std::string w;
    if (!eqModem(a.modem, b.modem) || !eqCarriers(a, b, w)) {
        why = "the second load holds a different state" + (w.empty() ? std::string() : ": " + w);
        return Fate::Unstable;
    }
    return Fate::Stable;
}

void checkStable(const std::string& json, const std::string& what) {
    std::string why;
    const Fate f = loadSaveLoad(json, why);
    check(f == Fate::Stable, what + (f == Fate::Refused ? ": refused: " : ": ") + why);
}

void checkWholeRefused(const std::string& json, const std::string& key, const std::string& what) {
    AppState s;
    s.tx_gain_db = -4.f;
    const std::string before = serializeConfig(s);
    std::vector<std::string> notes;
    std::string refusal;
    const bool ok = loadConfigDocument(json, s, notes, refusal);
    check(!ok, what + ": refused");
    if (ok) return;
    check(contains(refusal, key + ": must be a whole number from "),
          what + ": the sentence names the key and the range (" + refusal + ")");
    check(serializeConfig(s) == before, what + ": nothing applied");
}

void testStableLoad() {
    std::printf("\n=== a loaded file is a fixed point of load, save, load ===\n");
    // The band edges of a preset with guard_right 1 are not symmetric about the
    // center, so the center moves to put the band in the middle of the passband;
    // a width limited against the old center used to be limited again after the
    // move, and the saved file loaded to something else.
    const std::string preset =
        "{\"valid\":true,\"name\":\"Standard\",\"fft_size\":256,\"pilot_spacing\":8,"
        "\"sample_rate\":48000,\"guard_left\":0,\"guard_right\":1,\"modulation\":\"QPSK\","
        "\"cyclic_prefix\":\"1/8\",\"fec_rate\":\"1/2\",\"center_freq\":12000,"
        "\"signal_bw\":16000}";
    const std::string carrier =
        "{\"modulation\":\"QAM16\",\"cyclic_prefix\":\"1/8\",\"fec_rate\":\"3/4\","
        "\"center_hz\":12000,\"fft_size\":512,\"pilot_spacing\":8,\"sample_rate\":48000,"
        "\"guard_left\":0,\"guard_right\":0}";
    checkStable(v4(carrier, "\"presets\":[" + preset + "]"),
                "a preset with guard_right 1 at center 12000 and signal_bw 16000");
    // Other numbers on the same preset: each used to load to a pair that the next
    // load changed again.
    for (const char* sr : {"0", "-0", "8000", "44100", "96000"})
        checkStable(v4(carrier, "\"presets\":[" + withNumber(preset, "", "sample_rate", sr) + "]"),
                    std::string("the same preset with sample_rate ") + sr);
    for (const char* fc : {"500", "4000", "20000", "23900", "24000", "30000"})
        for (const char* bw : {"0", "100", "16000", "23520", "47000", "1e9"})
            checkStable(v4(carrier, "\"presets\":[" +
                          withNumber(withNumber(preset, "", "center_freq", fc), "", "signal_bw", bw) + "]"),
                        std::string("the same preset with center_freq ") + fc + " and signal_bw " + bw);
    for (const char* gr : {"0", "1", "5", "30", "90", "127"})
        checkStable(v4(carrier, "\"presets\":[" + withNumber(preset, "", "guard_right", gr) + "]"),
                    std::string("the same preset with guard_right ") + gr);

    // The same on the live parameters: validateParams called on its own result
    // finds nothing to repair.
    int cases = 0, bad = 0, refused_pairs = 0;
    for (const int fft : {64, 256, 1024})
        for (const uint32_t sr : {44100u, 48000u, 96000u})
            for (const int gr : {0, 1, 5, 30})
                for (const int gl : {0, 7})
                    for (const float fc : {500.f, 4000.f, 12000.f, 20000.f, 23000.f, -5.f, 0.f, 1e9f})
                        for (const float bw : {0.f, 100.f, 8000.f, 16000.f, 23520.f, 40000.f, 1e9f}) {
                            OFDMParams o;
                            o.fft_size = static_cast<uint16_t>(fft);
                            o.sample_rate = sr;
                            o.guard_right = static_cast<uint16_t>(gr);
                            o.guard_left = static_cast<uint16_t>(gl);
                            FrameParams f;
                            ModemConfig m;
                            m.sample_rate = sr;
                            m.center_freq = fc;
                            m.signal_bw = bw;
                            std::vector<std::string> e1, e2;
                            validateParams(o, f, m, "", e1);
                            const float c1 = m.center_freq, b1 = m.signal_bw, t1 = o.target_bw_hz;
                            validateParams(o, f, m, "", e2);
                            ++cases;
                            bool unplaced = false;
                            for (const std::string& n : e1) unplaced = unplaced || contains(n, "cannot be placed");
                            if (unplaced) { ++refused_pairs; continue; }
                            if (!e2.empty() || m.center_freq != c1 || m.signal_bw != b1 ||
                                o.target_bw_hz != t1) {
                                if (++bad <= 5)
                                    std::printf("  [FAIL] fft %u sr %u guards %u/%u center %g bw %g: "
                                                "(%g, %g) became (%g, %g)%s\n",
                                                fft, sr, gl, gr, double(fc), double(bw),
                                                double(c1), double(b1), double(m.center_freq),
                                                double(m.signal_bw),
                                                e2.empty() ? "" : (" and said: " + e2[0]).c_str());
                            }
                        }
    check(bad == 0, "validateParams on its own result changes nothing and says nothing (" +
                    std::to_string(bad) + " of " + std::to_string(cases) + " differ, " +
                    std::to_string(refused_pairs) + " are marked as not placeable)");
}

void testLoaderAgreesWithEngine() {
    std::printf("\n=== what the loader accepts the engine starts ===\n");
    const std::string carrier =
        "{\"modulation\":\"QPSK\",\"cyclic_prefix\":\"1/8\",\"fec_rate\":\"1/2\","
        "\"center_hz\":12000,\"fft_size\":64,\"pilot_spacing\":8,\"sample_rate\":48000,"
        "\"guard_left\":0,\"guard_right\":0}";
    // A narrow passband and a wide minimum allocation: the loader used to say
    // "the modem will refuse this configuration" and load the file anyway while
    // the engine's own start rule found nothing wrong. It says nothing of the
    // kind now, and what it loads passes carriersProblem and configSaveProblem.
    for (const char* sr : {"8000", "12000", "16000"}) {
        const std::string doc =
            "{\"version\":4,\"device\":{\"sample_rate\":" + std::string(sr) + "},\"carriers\":[" +
            withNumber(carrier, "", "sample_rate", sr) + "]}";
        AppState a;
        std::vector<std::string> notes;
        std::string refusal;
        const bool ok = loadConfigDocument(doc, a, notes, refusal);
        if (ok) {
            check(carriersProblem(a).empty() && configSaveProblem(a).empty(),
                  std::string("a file accepted at ") + sr + " Hz passes the engine's start rule");
            bool said = false;
            for (const std::string& n : notes) said = said || contains(n, "will refuse");
            check(!said, std::string("no note at ") + sr + " Hz claims the modem will refuse it");
        } else {
            check(!refusal.empty(), std::string("a file refused at ") + sr + " Hz gives a sentence");
        }
    }
    // A file the engine's rule refuses is refused by the loader with that sentence.
    {
        const std::string c2 =
            "{\"modulation\":\"QPSK\",\"cyclic_prefix\":\"1/8\",\"fec_rate\":\"1/2\","
            "\"center_hz\":12100,\"fft_size\":256,\"pilot_spacing\":8,\"sample_rate\":48000}";
        const std::string c1 = withNumber(c2, "", "center_hz", "12000");
        const std::string doc = v4(c1 + "," + c2);
        AppState a;
        std::vector<std::string> notes;
        std::string refusal;
        const bool ok = loadConfigDocument(doc, a, notes, refusal);
        check(!ok && contains(refusal, "Not loaded: "), "two overlapping carriers are refused (" + refusal + ")");
    }
}

void testWholeNumbers() {
    std::printf("\n=== whole-number keys refuse fractions, wrong ranges, and non-numbers ===\n");
    const AppState def;
    const std::string base = serializeConfig(def);
    std::string why_default;
    check(loadSaveLoad(base, why_default) == Fate::Stable,
          "the default file is a fixed point: " + why_default);

    for (const char* a : {"-1", "3", "256", "0.5", "1e30"})
        checkWholeRefused(withNumber(base, "\"streams\":", "app", a), "app",
                          std::string("stream app ") + a);
    {
        AppState s;
        std::vector<std::string> notes;
        std::string refusal;
        check(loadConfigDocument(withNumber(base, "\"streams\":", "app", "2"), s, notes, refusal) &&
                  s.stream_configs[0].app == OpusApplication::LowDelay,
              "stream app 2 is stored as 2");
    }

    struct Key { const char* anchor; const char* key; const char* bad; };
    const Key keys[] = {
        {"\"modem\":", "agc_block_size", "0.5"}, {"\"modem\":", "lpf_taps", "0.5"},
        {"\"modem\":", "tx_lpf_taps", "2.5"},    {"\"modem\":", "agc_block_size", "-1"},
        {"\"streams\":", "channels", "1.5"},     {"\"streams\":", "channels", "256"},
        {"\"streams\":", "opus_dred_frames", "0.5"}, {"\"streams\":", "opus_dred_frames", "105"},
        {"\"streams\":", "opus_dred_frames", "-1"},  {"\"streams\":", "input_device", "0.5"},
        {"\"streams\":", "input_device", "-2"},  {"\"streams\":", "bitrate_bps", "24000.5"},
        {"\"streams\":", "frame_ms", "19.9"},    {"\"streams\":", "sample_rate", "48000.5"},
        {"", "active_preset", "0.5"},            {"", "active_preset", "99"},
        {"", "active_preset", "-2"},             {"\"carriers\":", "sample_rate", "48000.5"},
        {"\"carriers\":", "fft_size", "256.5"},  {"\"carriers\":", "guard_left", "-1"},
        {"\"carriers\":", "pilot_spacing", "8.25"}, {"\"carriers\":", "preamble_interval", "70000"},
        {"\"device\":", "sample_rate", "-1"},    {"\"device\":", "sample_rate", "48000.5"},
        {"\"link_budget\":", "terrain_idx", "1.5"}, {"\"link_budget\":", "terrain_idx", "5"},
        {"\"presets\":", "fft_size", "255.5"},   {"\"presets\":", "guard_right", "0.5"},
        {"\"presets\":", "sample_rate", "-0.5"}, {"\"presets\":", "preamble_interval", "0.5"},
    };
    for (const Key& k : keys) {
        const std::string doc = withNumber(base, k.anchor, k.key, k.bad);
        check(doc != base, std::string("test document differs for ") + k.key);
        checkWholeRefused(doc, k.key, std::string(k.key) + " " + k.bad);
    }
    // A whole number written with a decimal point is a whole number; a value
    // that is not a number is refused with the same sentence.
    {
        AppState s;
        std::vector<std::string> notes;
        std::string refusal;
        const std::string doc = withNumber(withNumber(base, "\"device\":", "sample_rate", "48000.0"),
                                           "\"modem\":", "agc_block_size", "0.0");
        check(loadConfigDocument(doc, s, notes, refusal) && s.modem.sample_rate == 48000,
              "48000.0 is accepted as 48000 (" + refusal + ")");
        std::string bad = base;
        const size_t at = bad.find("\"agc_block_size\":");
        if (at != std::string::npos) {
            const size_t b = at + std::strlen("\"agc_block_size\":");
            size_t e = b;
            while (e < bad.size() && bad[e] != ',' && bad[e] != '}') ++e;
            bad = bad.substr(0, b) + "\"7\"" + bad.substr(e);
        }
        checkWholeRefused(bad, "agc_block_size", "agc_block_size \"7\"");
    }
    // The routing counts and the pass-through delay were clamped with a note; a
    // value outside the range is refused now.
    {
        const std::string doc = withNumber(base, "\"routing\":", "capture_channels", "99");
        refused(doc, "capture_channels: must be a whole number from 0 to", "routing capture_channels 99");
        const std::string doc2 = withNumber(base, "\"routing\":", "capture_channels", "-1");
        refused(doc2, "capture_channels: must be a whole number from 0 to", "routing capture_channels -1");
    }
}

/** A small deterministic generator, so a failing case can be repeated. */
struct Lcg {
    uint64_t s;
    explicit Lcg(uint64_t seed) : s(seed) {}
    uint32_t next() {
        s = s * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<uint32_t>(s >> 33);
    }
    size_t below(size_t n) { return static_cast<size_t>(next()) % n; }
};

struct NumTok { size_t b, e; std::string key; };

std::vector<NumTok> numberTokens(const std::string& j) {
    std::vector<NumTok> out;
    size_t i = 0;
    while (i + 2 < j.size()) {
        if (j[i] == '"') {
            const size_t q = j.find('"', i + 1);
            if (q == std::string::npos) break;
            if (q + 1 < j.size() && j[q + 1] == ':' && q + 2 < j.size() &&
                (j[q + 2] == '-' || (j[q + 2] >= '0' && j[q + 2] <= '9'))) {
                size_t e = q + 2;
                while (e < j.size() && (j[e] == '-' || j[e] == '+' || j[e] == '.' || j[e] == 'e' ||
                                        j[e] == 'E' || (j[e] >= '0' && j[e] <= '9')))
                    ++e;
                out.push_back({q + 2, e, j.substr(i + 1, q - i - 1)});
                i = e;
                continue;
            }
            i = q + 1;
            continue;
        }
        ++i;
    }
    return out;
}

void testMutatedFilesAreStable() {
    std::printf("\n=== mutated numbers: accepted files are fixed points, refused files change nothing ===\n");
    static const char* const kEdge[] = {
        "0", "-0", "1", "2", "-1", "0.5", "1.5", "-0.5", "255", "256", "65535", "65536",
        "100000", "2147483647", "2147483648", "4294967296", "48000.0", "48000.5", "7999.5",
        "8000", "44100", "96000", "192000", "1e30", "-1e30", "1e-9", "23520", "16000", "12000",
        "4218.75", "24000", "23999", "30000", "99", "3.5"};
    const size_t n_edge = sizeof(kEdge) / sizeof(kEdge[0]);
    constexpr int kTrialsPerPreset = 250;
    const std::clock_t t_start = std::clock();
    int tried = 0, accepted = 0, refused_n = 0, unchanged_ok = 0, failures = 0;
    for (size_t slot = 0; slot < NUM_PRESETS; ++slot) {
        AppState src;
        if (!src.presets[slot].valid) continue;
        src.applyPreset(static_cast<int>(slot));
        const std::string base = serializeConfig(src);
        const std::vector<NumTok> toks = numberTokens(base);
        if (toks.empty()) continue;
        Lcg rng(0x6777ull + slot);
        for (int t = 0; t < kTrialsPerPreset; ++t) {
            std::string doc = base;
            const int edits = 1 + static_cast<int>(rng.below(2));
            // Apply from the back so earlier positions stay valid.
            std::vector<std::pair<size_t, std::string>> change;
            for (int k = 0; k < edits; ++k) {
                const size_t a = rng.below(toks.size());
                if (rng.below(4) == 0) {   // swap two values
                    const size_t b = rng.below(toks.size());
                    change.push_back({a, base.substr(toks[b].b, toks[b].e - toks[b].b)});
                    change.push_back({b, base.substr(toks[a].b, toks[a].e - toks[a].b)});
                } else {
                    change.push_back({a, kEdge[rng.below(n_edge)]});
                }
            }
            std::vector<size_t> order;
            for (size_t i = 0; i < change.size(); ++i) order.push_back(i);
            std::sort(order.begin(), order.end(), [&](size_t x, size_t y) {
                return toks[change[x].first].b > toks[change[y].first].b;
            });
            size_t last_b = std::string::npos;
            for (const size_t i : order) {
                const NumTok& tk = toks[change[i].first];
                if (tk.b == last_b) continue;   // the same token twice: keep the first
                last_b = tk.b;
                doc = doc.substr(0, tk.b) + change[i].second + doc.substr(tk.e);
            }
            ++tried;
            // A refused file leaves the session as it was.
            AppState probe;
            probe.tx_gain_db = -3.f;
            const std::string before = serializeConfig(probe);
            std::vector<std::string> notes;
            std::string refusal;
            if (!loadConfigDocument(doc, probe, notes, refusal)) {
                ++refused_n;
                if (serializeConfig(probe) == before) ++unchanged_ok;
                else if (++failures <= 5)
                    std::printf("  [FAIL] preset %zu trial %d: a refused file changed the session\n", slot, t);
                continue;
            }
            ++accepted;
            std::string why;
            if (loadSaveLoad(doc, why) != Fate::Stable && ++failures <= 5)
                std::printf("  [FAIL] preset %zu trial %d: %s\n", slot, t, why.c_str());
        }
    }
    check(failures == 0, "no accepted file is unstable and no refusal changes the session (" +
                         std::to_string(failures) + " failures)");
    check(accepted >= 300 && refused_n >= 300 && unchanged_ok == refused_n,
          "the mutations reach both outcomes: " + std::to_string(tried) + " tried, " +
          std::to_string(accepted) + " accepted, " + std::to_string(refused_n) + " refused");
    std::printf("    mutated files: %d tried, %d accepted, %d refused, %.1f s\n", tried, accepted,
                refused_n, static_cast<double>(std::clock() - t_start) / CLOCKS_PER_SEC);
}

} // namespace

/** No argument runs everything. "agreement" runs the engine agreement case
 *  alone and "rest" everything else, so that each stays under a minute; the two
 *  write different scratch files and may run side by side. */
// A carrier without a band plan is accepted exactly while its band, moved by up
// to the pull-in range either way, stays between 0 Hz and half the device rate.
void testFoldRule() {
    std::printf("\n=== carriers without a plan at 0 Hz and at half the device rate ===\n");
    const auto setup = [](AppState& st) {
        st.modem.sample_rate = 48000;
        st.modem.signal_bw   = 9000.f;
        st.ofdm.target_bw_hz = 9000.f;
        st.ofdm.fft_size     = 256;
        st.ofdm.pilot_spacing = 4;
        st.ofdm.cyclic_prefix = CyclicPrefix::CP_1_4;
        st.ofdm.modulation    = Modulation::QPSK;
        st.frame.fec_rate     = FECRate::Rate_1_2;
    };
    AppState base;
    setup(base);
    const BandEdges e = occupiedBandEdgesHz(base.ofdm);
    const double range = 48000.0 / (2.0 * static_cast<double>(base.ofdm.symbolLength()));

    for (int n = 1; n <= 2; ++n)
        for (const bool high : {false, true}) {
            AppState st;
            setup(st);
            if (n == 2) {
                st.carrier2.enabled = true;
                st.carrier2.ofdm    = st.ofdm;
                st.carrier2.frame   = st.frame;
                st.carrier2.stream_mask = 2;
                st.stream_configs[1].enabled = true;
            }
            // Carrier 1 stands clear of the edge carrier 2 is swept across.
            if (n == 2) st.modem.center_freq = high ? 6000.f : 18000.f;
            const double limit = high ? 24000.0 - range - e.high_hz : range - e.low_hz;
            int wrong = 0;
            std::string first;
            for (int k = -40; k <= 40; ++k) {
                const double center = std::floor(limit) + 0.25 + 5.0 * k;
                if (n == 1) st.modem.center_freq = static_cast<float>(center);
                else        st.carrier2.center_hz = center;
                const bool fits = center + e.low_hz - range >= 0.0 &&
                                  center + e.high_hz + range <= 24000.0;
                const std::string why = carriersProblem(st);
                // Beside another carrier the converter's plan is asked too, and it has a
                // refusal of its own for a narrow range of centers just above this edge.
                const bool right = fits
                    ? why.empty() || (n == 2 && !high && center - std::floor(limit) < range &&
                                      contains(why, "reaches the mixing image"))
                    : contains(why, "Carrier " + std::to_string(n) + "'s band") &&
                      contains(why, high ? "above half the device rate (24000 Hz)" : "below 0 Hz");
                if (!right && ++wrong == 1) first = std::to_string(center) + " Hz: " + why;
            }
            check(wrong == 0, "carrier " + std::to_string(n) + (high ? " at the top" : " at the bottom") +
                              ": accepted exactly while it fits (" + std::to_string(wrong) +
                              " wrong, first at " + first + ")");
        }

    // A dense mode (64-QAM 2/3 and up) stays 0.15 spacings clear of the fold
    // at 0 Hz and 1.15 at half the device rate; 64-QAM 1/2 needs no more than
    // the pull-in.
    for (const bool high : {false, true})
        for (const bool dense : {false, true}) {
            AppState st;
            setup(st);
            st.ofdm.modulation = Modulation::QAM64;
            st.frame.fec_rate  = dense ? FECRate::Rate_2_3 : FECRate::Rate_1_2;
            const double spacing = st.ofdm.subcarrierSpacing();
            const double need = dense ? (high ? 1.15 : 0.15) * spacing : 0.0;
            for (const double clear : {need + 1.0, need - 1.0}) {
                st.modem.center_freq = static_cast<float>(
                    high ? 24000.0 - range - e.high_hz - clear : range - e.low_hz + clear);
                const std::string why = carriersProblem(st);
                const bool fits = clear >= need;
                check(fits ? why.empty()
                           : contains(why, dense ? "its mirror image breaks" : "fold onto itself"),
                      std::string(dense ? "64-QAM 2/3" : "64-QAM 1/2") + (high ? " at the top, " : " at the bottom, ") +
                          std::to_string(clear) + " Hz clear of the pull-in: " + why);
            }
        }

    // What the loader makes of a band near an edge is accepted, too: its own
    // margin of 2 % of the room around the center can be less than the pull-in.
    for (const int fft : {64, 256, 1024})
        for (const int center : {1500, 4000, 9000, 12000, 20000, 22500})
            for (const int bw : {0, 5000, 23000}) {
                const std::string doc = v4("{\"center_hz\":" + std::to_string(center) +
                                           ",\"signal_bw\":" + std::to_string(bw) +
                                           ",\"fft_size\":" + std::to_string(fft) + "}");
                AppState a;
                std::vector<std::string> notes;
                std::string refusal;
                if (!loadConfigDocument(doc, a, notes, refusal)) {
                    check(!contains(refusal, "fold"), "loads " + doc + ": " + refusal);
                    continue;
                }
                const std::string why = carriersProblem(a);
                check(!contains(why, "fold") && !contains(why, "mirror image breaks"),
                      "loaded " + doc + ": " + why);
            }
}

/** "station_name", each stream's "name", and "listen_off": optional keys, kept
 *  through a save and a load, and never able to hold what cannot go on the air. */
void testServiceKeys() {
    std::printf("\n=== station name, stream names, streams turned off ===\n");
    const auto load = [](const std::string& json, AppState& s, std::vector<std::string>& notes) {
        std::string refusal;
        const bool ok = loadConfigDocument(json, s, notes, refusal);
        check(ok, "loads: " + refusal);
    };
    const auto noted = [](const std::vector<std::string>& notes, const std::string& part) {
        return std::any_of(notes.begin(), notes.end(),
                           [&](const std::string& n) { return contains(n, part); });
    };
    AppState a;
    check(a.station_name[0] == '\0' && a.rx_streams_off == 0 && a.stream_configs[0].name[0] == '\0',
          "by default no name, and every stream is heard");
    std::snprintf(a.station_name, sizeof a.station_name, "%s", "Radio \xC3\x9Cn \"q\" \\ x");
    std::snprintf(a.stream_configs[2].name, sizeof a.stream_configs[2].name, "%s", "Weather");
    a.rx_streams_off = (1u << 0) | (1u << 6);
    const std::string json = serializeConfig(a);
    check(contains(json, "\"version\":5"), "the version stays 5");
    AppState b;
    std::vector<std::string> notes;
    load(json, b, notes);
    check(std::strcmp(b.station_name, a.station_name) == 0 &&
          std::strcmp(b.stream_configs[2].name, "Weather") == 0 && b.rx_streams_off == a.rx_streams_off,
          "all three come back");
    check(notes.empty() && sameDocument(a, b), "nothing to note, and the same document again");

    AppState c;
    notes.clear();
    load(v4("{}"), c, notes);
    check(c.station_name[0] == '\0' && c.rx_streams_off == 0, "a file without the keys keeps the defaults");

    refused(v4("{}", "\"station_name\":17"), "station_name: not a string", "a station name that is a number");
    refused(v4("{}", "\"listen_off\":\"1\""), "listen_off: not an array", "listen_off that is a string");
    refused(v4("{}", "\"streams\":[{\"name\":[]}]"), "name: not a string", "a stream name that is a list");

    AppState d;
    notes.clear();
    load(v4("{}", "\"listen_off\":[-1,7,2.5,\"3\",1e300,null,{},4,4]"), d, notes);
    check(d.rx_streams_off == (1u << 4), "only whole stream numbers from 0 to 6 count");
    check(noted(notes, "listen_off: an entry"), "and the others are noted");

    notes.clear();
    load(v4("{}", "\"station_name\":\"  A\\u0007B\\u202EC\\n" + std::string(100, 'x') + "  \""), d, notes);
    check(std::strlen(d.station_name) <= kServiceNameBytes && cleanServiceName(d.station_name) == d.station_name &&
          std::strncmp(d.station_name, "ABCx", 4) == 0, "control and direction characters and the excess are gone");
    check(noted(notes, "station_name: cannot go on the air"), "and it is noted");
    std::string umlauts;
    for (int i = 0; i < 40; ++i) umlauts += "\xC3\xBC";
    notes.clear();
    load(v4("{}", "\"station_name\":\"" + umlauts + "\""), d, notes);
    check(std::strlen(d.station_name) == 30, "a long name is cut between characters");
}

int main(int argc, char** argv) {
    const std::string part = argc > 1 ? argv[1] : "";
    if (argc > 2 || (!part.empty() && part != "agreement" && part != "rest")) {
        std::printf("usage: config_v4_test [agreement|rest]\n");
        return 2;
    }
    std::printf("=== Configuration version 4, strict parser, session persistence ===\n");
    if (part == "agreement") {
        kTmp = "config_v4_agreement_tmp.json";
        testEngineAgreement();
        std::printf("\n--- config_v4_test: %d passed, %d failed ---\n", g_pass, g_fail);
        return g_fail == 0 ? 0 : 1;
    }
    testRoundTripNoPlans();
    testRoundTripPlans();
    testKeyWalk();
    testOldVersions();
    testPlanRefusal();
    testPersistence();
    testStrictParser();
    testGuardReaders();
    testAutomaticBandwidth();
    testRoutingDefaults();
    testRoutingRoundTrip();
    testRoutingRefusals();
    testRoutingClamps();
    testDeviceRateAutomatic();
    if (part.empty()) testEngineAgreement();
    testPlanChangeNotices();
    testUnplannedRate();
    testFoldRule();
    testLinkRefusals();
    testFrameProfile();
    testLayers();
    testImageDcAndKeepOutLevels();
    testModemDefaultsNotSession();
    testStableLoad();
    testLoaderAgreesWithEngine();
    testWholeNumbers();
    testMutatedFilesAreStable();
    testServiceKeys();
    std::printf("\n--- config_v4_test: %d passed, %d failed ---\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
