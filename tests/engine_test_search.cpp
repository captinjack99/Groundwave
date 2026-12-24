// The engine with the search without a preamble on (engine_test_common.hpp).
//
// The station is an engine of its own that sends no preambles; its passband goes
// to a file, is changed there where a case asks for it, and comes back as the
// listener's capture.
//
//   hold          the gain and the I/Q balance stand still from the alignment
//                 on, through the lock, or until the word is overdue; what the
//                 status line says meanwhile
//   gap           samples lost while the receiver searches or tunes in
//   oscillator    handed over after a lock from the pilots, back after a lost
//                 lock, and again; a step of it inside the search
//   two-carriers  both search at once
#include "engine_test_common.hpp"

#include "../include/air_acquire.hpp"
#include "../include/rx_status.hpp"

namespace {

using ull = unsigned long long;
using Setup = std::function<void(AppState&)>;

const char* const kSearching = "Searching...";
const char* const kAcquiring = "Signal found, acquiring...";
constexpr double kRate = 48000.0;
constexpr double kTick = 0.01;

/// The section running, in the names of its files: the sections run at once.
std::string g_section;

/// What a station sends, `ch` floats a frame at the device rate.
struct Air {
    std::vector<float> x;
    size_t ch = 1;
    double rms = 0.0;
    CarrierLinkConfig cfg;
    size_t frames() const { return x.size() / ch; }
    size_t symbol() const {   // of its OFDM symbols, in frames
        return static_cast<size_t>(std::lround(kRate / static_cast<double>(cfg.ofdm.sample_rate) *
                                               static_cast<double>(cfg.ofdm.symbolLength())));
    }
};

Air sendAir(QCoreApplication& app, const Setup& setup, double seconds) {
    const std::string path = outDir() + "/engine_search_" + g_section + "_tap.f32";
    std::remove(path.c_str());
    Air a;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                setup(st);
                                a.ch = std::max<size_t>(st.routing.playback_channels, 1);
                                ec.loopback_real_if = true;
                                ec.tx_passband_tap_path = path;
                                ec.test_no_preambles = true;
                            },
                            seconds, {}, [&](AudioEngine& e) { a.cfg = e.linkConfigSnapshot(0); });
    for (const std::string& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    if (std::FILE* f = std::fopen(path.c_str(), "rb")) {
        a.x.resize(static_cast<size_t>(std::max(fileSize(path), 0LL)) / sizeof(float));
        a.x.resize(std::fread(a.x.data(), sizeof(float), a.x.size(), f));
        std::fclose(f);
    }
    std::remove(path.c_str());
    // From its first sample on.
    size_t first = 0;
    while (first < a.x.size() && std::fabs(a.x[first]) < 1e-4f) ++first;
    a.x.erase(a.x.begin(), a.x.begin() + static_cast<std::ptrdiff_t>(first - first % a.ch));
    double p = 0.0;
    for (const float v : a.x) p += static_cast<double>(v) * v;
    a.rms = std::sqrt(p / static_cast<double>(std::max<size_t>(a.x.size(), 1)));
    check(a.frames() > static_cast<size_t>(0.8 * seconds * kRate) && a.rms > 1e-3, "the station sends");
    return a;
}

void silence(std::vector<float>& y, const Air& a, double seconds) {
    y.resize(y.size() + a.ch * static_cast<size_t>(seconds * kRate), 0.f);
}
void signal(std::vector<float>& y, const Air& a, double seconds) {
    const size_t n = std::min(a.x.size(), a.ch * static_cast<size_t>(seconds * kRate));
    y.insert(y.end(), a.x.begin(), a.x.begin() + static_cast<std::ptrdiff_t>(n));
}

struct Tick {
    double t;
    std::string text;
    CarrierRxStats rx, rx2;
    float agc_db;
    bool held;
    AudioEngine::RxHandoverInfo h;
    uint64_t resyncs;
};

/// A listener on `y`, with noise 28 dB below the station's level added. Every
/// tick is kept: v[i] is the state after (i + 1) ticks.
std::vector<Tick> hear(QCoreApplication& app, const Setup& setup, const Air& a, std::vector<float> y,
                       AudioEngineConfig::SourceHole hole = {}) {
    const std::string path = outDir() + "/engine_search_" + g_section + "_air.f32";
    std::mt19937_64 rng(7);
    std::normal_distribution<float> n(0.f, static_cast<float>(a.rms * std::pow(10.0, -28.0 / 20.0)));
    for (float& v : y) v += n(rng);
    std::vector<Tick> v;
    std::FILE* f = std::fopen(path.c_str(), "wb");
    const bool wrote = f && std::fwrite(y.data(), sizeof(float), y.size(), f) == y.size();
    if (f) std::fclose(f);
    if (!wrote) { check(false, "the samples were written"); return v; }
    const double seconds = static_cast<double>(y.size() / a.ch - hole.lost) / kRate - 0.05;
    std::vector<Step> steps;
    for (int i = 1; i * kTick < seconds; ++i) {
        const double t = i * kTick;
        steps.push_back({t, [&v, t](AudioEngine& e, AppState& st) {
                             const Snapshot s = snapshot(st);
                             float agc = 0.f;
                             { std::lock_guard<std::mutex> lk(st.mtx); agc = st.agc_gain_db; }
                             v.push_back({t, rxStatusText(s.stats), e.carrierRxStatsSnapshot(0), e.carrierRxStatsSnapshot(1), agc,
                                          e.iqBalanceFrozenSnapshot(0), e.rxHandover(0), s.status.resyncs_forced});
                         }});
    }
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                setup(st);
                                ec.loopback_real_if = true;
                                ec.rx_passband_source_path = path;
                                ec.rx_source_hole = hole;
                                ec.test_no_preambles = true;
                                ec.test_search_without_preamble = true;
                            },
                            seconds, steps, {}, false);
    std::remove(path.c_str());
    for (const std::string& m : r.notices) std::printf("    notice: %s\n", m.c_str());
    check(!v.empty(), "the listener ran");
    return v;
}

uint64_t failedOf(const CarrierRxStats& s) {
    uint64_t n = 0;
    for (const uint64_t k : s.air_failed) n += k;
    return n;
}

/// The first tick from `from` on for which `is` holds; v.size(): none.
size_t firstTick(const std::vector<Tick>& v, const std::function<bool(const Tick&)>& is, size_t from = 0) {
    while (from < v.size() && !is(v[from])) ++from;
    return from;
}

/// The texts the status line has shown, each change once.
std::vector<std::string> textsOf(const std::vector<Tick>& v) {
    std::vector<std::string> out;
    for (const Tick& k : v) {
        if (!out.empty() && out.back() == k.text) continue;
        out.push_back(k.text);
        std::printf("    %6.2f s: %s\n", k.t, k.text.c_str());
    }
    return out;
}

void printStats(const char* who, const CarrierRxStats& s) {
    std::printf("    %s: attempts %llu, failed %llu, dropped %llu, locks %llu (all locks %llu), lost %llu, codewords %llu of %llu\n", who,
                (ull)s.air_attempts, (ull)failedOf(s), (ull)s.air_dropped, (ull)s.air_locks, (ull)s.acquisitions, (ull)s.locks_lost,
                (ull)s.codewords_ok, (ull)s.codewords);
}

/// Carrier 1 on an I/Q pair, 3 kHz either side of the tuned 0, with an AGC quick
/// enough to follow the signal's own level.
void iqCarrier(AppState& st) {
    defaultSeamSetup(st);
    st.device_rate_automatic = false;
    st.modem.sample_rate = 48000;
    CarrierSpec s;
    s.segments.push_back({-3000.0, 3000.0});
    s.subcarrier_spacing_hz = 93.75;
    s.cp_duration_s = 0.0025;
    s.route = CarrierRoute::IQPair;
    const CarrierPlan p = derivePlan(st.modem.sample_rate, s);
    if (!p.ok) check(false, "the I/Q plan derives (" + p.refusal + ")");
    gw::detail::applyPlanNumerology(st.ofdm, p.ofdm);
    st.modem.center_freq = static_cast<float>(p.center_hz);
    st.modem.signal_bw   = 0.f;
    st.plan1 = s;
    st.carrier1_tx_route = iqRoute(0, 1);
    st.carrier1_rx_route = iqRoute(0, 1);
    routingCounts(st, 2, 2);
    setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
    st.modem.agc.attack_ms  = 1.f;
    st.modem.agc.release_ms = 5.f;
}

void testHold(QCoreApplication& app) {
    g_section = "hold";
    std::printf("\n--- hold: the gain and the balance from the alignment on ---\n");
    char m[320];
    const Air a = sendAir(app, iqCarrier, 9.0);
    const double frame_s = static_cast<double>(carrierFrameSamples(a.cfg)) / static_cast<double>(a.cfg.ofdm.sample_rate);
    {
        std::vector<float> y;
        silence(y, a, 1.0);
        signal(y, a, 8.0);
        const std::vector<Tick> v = hear(app, iqCarrier, a, y);
        if (v.empty()) return;
        printStats("carrier 1", v.back().rx);
        const std::vector<std::string> texts = textsOf(v);
        const size_t open = firstTick(v, [](const Tick& k) { return k.rx.air_attempts > 0; });
        const size_t held = firstTick(v, [](const Tick& k) { return k.held; });
        const size_t word = firstTick(v, [](const Tick& k) { return k.text == kAcquiring; });
        const size_t lock = firstTick(v, [](const Tick& k) { return k.rx.acquisitions > 0; });
        if (lock == v.size()) { check(false, "a lock"); return; }
        std::snprintf(m, sizeof(m), "aligned at %.2f s, held from %.2f s, a word shown at %.2f s, locked at %.2f s", v[open].t, v[held].t,
                      word < v.size() ? v[word].t : 0.0, v[lock].t);
        check(open == held && held < word && word < lock && v[open].t > 1.0, m);
        size_t loose = 0;
        float lo = 1e9f, hi = -1e9f;
        for (size_t i = held; i < v.size(); ++i) {
            loose += !v[i].held;
            // The tick of the alignment had its samples before it.
            if (i > held) { lo = std::min(lo, v[i].agc_db); hi = std::max(hi, v[i].agc_db); }
        }
        std::snprintf(m, sizeof(m), "from there on held in all but %zu of %zu ticks, the gain between %.4f and %.4f dB", loose, v.size() - held,
                      static_cast<double>(lo), static_cast<double>(hi));
        check(loose == 0 && hi - lo < 0.001f, m);
        check(texts == std::vector<std::string>{kSearching, kAcquiring, "QPSK 1/2"}, "the status line: searching, acquiring, the mode");
        const CarrierRxStats& e = v.back().rx;
        // The station comes on, so the gain is still settling in its first frame.
        const double per_frame = static_cast<double>(a.cfg.air.frame.cells_per_frame) / static_cast<double>(airModeInfo(a.cfg.tx_mode).C);
        std::snprintf(m, sizeof(m), "one lock, and %llu of %llu codewords did not decode (at most the first frame's %.0f)",
                      (ull)(e.codewords - e.codewords_ok), (ull)e.codewords, std::ceil(per_frame));
        check(e.air_locks == 1 && e.acquisitions == 1 && e.locks_lost == 0 && e.codewords > 10 &&
                  static_cast<double>(e.codewords - e.codewords_ok) <= std::ceil(per_frame), m);
    }
    {
        // The pilots of this plan with another word every three symbols.
        std::vector<Air> of;
        for (const auto& [mod, rate] : {std::pair{Modulation::QPSK, FECRate::Rate_1_2}, std::pair{Modulation::QPSK, FECRate::Rate_3_4},
                                        std::pair{Modulation::QAM16, FECRate::Rate_1_2}, std::pair{Modulation::QAM16, FECRate::Rate_3_4}})
            of.push_back(sendAir(app, [mo = mod, ra = rate](AppState& st) { iqCarrier(st); setModcod(st, mo, ra); }, 10.0));
        size_t n = of[0].x.size();
        for (const Air& o : of) n = std::min(n, o.x.size());
        std::vector<float> y;
        silence(y, a, 1.0);
        std::mt19937_64 rng(3);
        const size_t part = 3 * a.symbol() * a.ch;
        for (size_t at = 0; at + part <= n; at += part) {
            const std::vector<float>& x = of[std::uniform_int_distribution<size_t>(0, of.size() - 1)(rng)].x;
            y.insert(y.end(), x.begin() + static_cast<std::ptrdiff_t>(at), x.begin() + static_cast<std::ptrdiff_t>(at + part));
        }
        const std::vector<Tick> v = hear(app, iqCarrier, a, y);
        if (v.empty()) return;
        printStats("no word", v.back().rx);
        const size_t held = firstTick(v, [](const Tick& k) { return k.held; });
        const size_t freed = firstTick(v, [](const Tick& k) { return !k.held; }, held);
        const size_t failed = firstTick(v, [](const Tick& k) { return failedOf(k.rx) > 0; });
        if (freed == v.size()) { check(false, "the hold ends"); return; }
        const double lasted = v[freed].t - v[held].t;
        std::printf("    failed for:");
        for (const uint64_t k : v[failed].rx.air_failed) std::printf(" %llu", (ull)k);
        std::printf("\n");
        // The word deadline is 8 frames from the first frame the attempt reads,
        // and it reads from the start of the look that found the signal: here
        // one of at most 96 symbols, so that much of the deadline is already
        // behind at the alignment.
        const double symbol_s = static_cast<double>(a.symbol()) / kRate;
        const double least = gw::kAirWordDeadlineFrames * frame_s - 96.0 * symbol_s;
        std::snprintf(m, sizeof(m), "without a word: held from %.2f to %.2f s, %.1f frames, and free when the attempt has failed (%.2f s)", v[held].t,
                      v[freed].t, lasted / frame_s, v[failed].t);
        check(failed == freed && v[failed].rx.air_failed[static_cast<size_t>(CarrierAcquireFail::WordDeadline)] == 1 && lasted > least &&
                  lasted <= 9.0 * frame_s + 2 * kTick, m);
        size_t early = 0;
        for (size_t i = freed; i < v.size() && v[i].t < v[freed].t + lasted - 2 * kTick; ++i) early += v[i].held;
        std::snprintf(m, sizeof(m), "and then as long not again (%zu ticks)", early);
        check(early == 0, m);
        check(textsOf(v) == std::vector<std::string>{kSearching}, "the status line says nothing but " + std::string(kSearching));
    }
}

void testGap(QCoreApplication& app) {
    g_section = "gap";
    std::printf("\n--- gap: samples lost while the receiver searches or tunes in ---\n");
    const Air a = sendAir(app, iqCarrier, 9.0);
    std::vector<float> y;
    silence(y, a, 1.0);
    signal(y, a, 8.0);
    const std::vector<Tick> whole = hear(app, iqCarrier, a, y);
    if (whole.empty()) return;
    const size_t open = firstTick(whole, [](const Tick& k) { return k.rx.air_attempts > 0; });
    const size_t word = firstTick(whole, [](const Tick& k) { return k.text == kAcquiring; });
    const size_t lock = firstTick(whole, [](const Tick& k) { return k.rx.acquisitions > 0; });
    if (lock == whole.size()) { check(false, "a lock without a gap"); return; }
    const double T = static_cast<double>(a.symbol()) / kRate;
    struct Case { const char* what; double at; uint64_t dropped, resyncs; };
    for (const Case& c : {Case{"before the alignment", whole[open].t - 3.0 * T, 0, 0},
                          Case{"aligned, no word yet", 0.5 * (whole[open].t + whole[word].t), 1, 0},
                          Case{"with a word", 0.5 * (whole[word].t + whole[lock].t), 1, 1}}) {
        const auto at = static_cast<uint64_t>(c.at * kRate), lost = static_cast<uint64_t>(5.5 * static_cast<double>(a.symbol()));
        const std::vector<Tick> v = hear(app, iqCarrier, a, y, {at, lost, 0});
        if (v.empty()) return;
        std::printf("  a gap at %.2f s, %s:\n", c.at, c.what);
        const CarrierRxStats& e = v.back().rx;
        printStats("carrier 1", e);
        const size_t again = firstTick(v, [](const Tick& k) { return k.rx.acquisitions > 0; });
        const double took = again < v.size() ? v[again].t - c.at : 0.0, alone = whole[lock].t - 1.0;
        char m[320];
        std::snprintf(m, sizeof(m), "%llu attempts, %llu dropped, none failed (%llu); reported as a restart %llu time(s)", (ull)e.air_attempts,
                      (ull)e.air_dropped, (ull)failedOf(e), (ull)v.back().resyncs);
        check(e.air_attempts == c.dropped + 1 && e.air_dropped == c.dropped && failedOf(e) == 0 && v.back().resyncs == c.resyncs, m);
        std::snprintf(m, sizeof(m), "locked %.2f s after the gap (%.2f s after the start of a whole stream), %llu of %llu codewords", took, alone,
                      (ull)e.codewords_ok, (ull)e.codewords);
        // How long the counter takes depends on which frames are heard.
        const double frame_s = static_cast<double>(carrierFrameSamples(a.cfg)) / static_cast<double>(a.cfg.ofdm.sample_rate);
        check(took > 0.0 && took < alone + 2.0 * frame_s && e.acquisitions == 1 && e.codewords > 10 && e.codewords_ok == e.codewords, m);
        // The hold ends with the attempt.
        const size_t gap = static_cast<size_t>(std::lround(c.at / kTick));
        const size_t freed = firstTick(v, [](const Tick& k) { return !k.held; }, gap);
        std::snprintf(m, sizeof(m), "the gain is free %.0f ms after the gap", 10.0 * static_cast<double>(freed - gap));
        check(freed <= gap + 2, m);
    }
}

/// The SSB plan with a search 1 kHz either side, `down` Hz below 12 to 14.4 kHz.
void rangedCarrier(AppState& st, double down) {
    CarrierSpec spec;
    spec.segments.push_back({12000.0 - down, 14400.0 - down});
    spec.subcarrier_spacing_hz = 31.25;
    spec.cp_duration_s = 0.004;
    spec.cfo_acquisition_range_hz = 1000.0;
    const CarrierPlan p = derivePlan(48000, spec);
    if (!p.ok) { check(false, "the SSB plan with a 1 kHz range derives: " + p.refusal); return; }
    defaultSeamSetup(st);
    st.device_rate_automatic = false;
    st.modem.sample_rate = 48000;
    gw::detail::applyPlanNumerology(st.ofdm, p.ofdm);
    st.modem.center_freq = static_cast<float>(p.center_hz);
    st.ofdm.target_bw_hz = st.modem.signal_bw;
    st.plan1 = spec;
    setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
}

void testOscillator(QCoreApplication& app) {
    g_section = "oscillator";
    std::printf("\n--- oscillator: over after a lock from the pilots, back after a lost lock ---\n");
    constexpr double kShift = 900.0;
    const Air a = sendAir(app, [](AppState& st) { rangedCarrier(st, 0.0); }, 45.0);
    const double frame_s = static_cast<double>(carrierFrameSamples(a.cfg)) / static_cast<double>(a.cfg.ofdm.sample_rate);
    std::printf("    a frame of %.2f s\n", frame_s);
    const Setup listener = [](AppState& st) { rangedCarrier(st, kShift); };
    char m[320];
    // `gap`: the lock ends by samples lost, with the signal still there, so that
    // the step back falls into a search that has begun. Otherwise the signal goes.
    for (const bool gap : {false, true}) {
        std::printf("  %s\n", gap ? "samples lost under the lock:" : "the signal goes and comes back:");
        std::vector<float> y;
        silence(y, a, 0.5);
        AudioEngineConfig::SourceHole hole;
        if (gap) {
            signal(y, a, 20.0 * frame_s);
            hole = {static_cast<uint64_t>(10.0 * frame_s * kRate), a.symbol() * 7 / 2, 0};
        } else {
            signal(y, a, 10.0 * frame_s);
            silence(y, a, 5.0 * frame_s);   // the lock ends after 3 silent frames
            signal(y, a, 11.0 * frame_s);
        }
        const std::vector<Tick> v = hear(app, listener, a, y, hole);
        if (v.empty()) return;
        printStats("carrier 1", v.back().rx);
        textsOf(v);
        const size_t lock = firstTick(v, [](const Tick& k) { return k.rx.acquisitions > 0; });
        const size_t lost = firstTick(v, [](const Tick& k) { return k.rx.locks_lost > 0; });
        const size_t again = firstTick(v, [](const Tick& k) { return k.rx.acquisitions > 1; });
        if (again == v.size()) { check(false, "two locks"); continue; }
        size_t early = 0, tuned = 0, free_moves = 0;
        for (size_t i = 0; i < lock; ++i) early += !(v[i].h.wide && v[i].h.nco_offset_hz == 0.0 && v[i].h.handovers == 0);
        for (size_t i = lock + 20; i < lost; ++i) tuned += !v[i].h.wide && std::fabs(v[i].h.nco_offset_hz - kShift) < 50.0;
        for (size_t i = lost + 1; i < again; ++i) free_moves += !(v[i].h.wide && v[i].h.nco_offset_hz == 0.0);
        std::snprintf(m, sizeof(m), "locked at %.2f s; the oscillator had moved before in %zu ticks, and stands at the signal, filter narrow, in %zu of %zu after",
                      v[lock].t, early, tuned, lost - lock - 20);
        check(early == 0 && lost > lock + 100 && tuned == lost - lock - 20, m);
        const AudioEngine::RxHandoverInfo& h = v.back().h;
        std::snprintf(m, sizeof(m), "lost at %.2f s, back at the center with the wide filter in all but %zu ticks until the next lock at %.2f s", v[lost].t,
                      free_moves, v[again].t);
        check(h.handbacks == 1 && free_moves == 0, m);
        std::snprintf(m, sizeof(m), "%llu hand-overs, %llu back; at the end %+.1f Hz of %+.1f, filter %s", (ull)h.handovers, (ull)h.handbacks,
                      h.nco_offset_hz, kShift, h.wide ? "wide" : "narrow");
        check(h.handovers == 2 && !h.wide && std::fabs(h.nco_offset_hz - kShift) < 50.0, m);
        const CarrierRxStats &e = v.back().rx, &k = v[again].rx;
        std::snprintf(m, sizeof(m), "%llu locks without a preamble, %llu attempts failed, %llu of %llu codewords after the second", (ull)e.air_locks,
                      (ull)failedOf(e), (ull)(e.codewords_ok - k.codewords_ok), (ull)(e.codewords - k.codewords));
        check(e.air_locks == 2 && e.acquisitions == 2 && failedOf(e) == 0 && e.codewords > k.codewords + 5 &&
                  e.codewords_ok - k.codewords_ok == e.codewords - k.codewords, m);
    }
}

void testTwoCarriers(QCoreApplication& app) {
    g_section = "two_carriers";
    std::printf("\n--- two-carriers: both search at once ---\n");
    const Air a = sendAir(app, twoCarrierSetup, 20.0);
    std::vector<float> y;
    silence(y, a, 1.0);
    signal(y, a, 19.0);
    const std::vector<Tick> v = hear(app, twoCarrierSetup, a, y);
    if (v.empty()) return;
    printStats("carrier 1", v.back().rx);
    printStats("carrier 2", v.back().rx2);
    const size_t lock = firstTick(v, [](const Tick& k) { return k.rx.acquisitions + k.rx2.acquisitions > 0; });
    const size_t both = firstTick(v, [](const Tick& k) { return k.rx.air_attempts > 0 && k.rx2.air_attempts > 0; });
    const size_t all = firstTick(v, [](const Tick& k) { return k.rx.acquisitions > 0 && k.rx2.acquisitions > 0; });
    if (all == v.size()) { check(false, "both lock"); return; }
    char m[320];
    std::snprintf(m, sizeof(m), "both read at %.2f s, before the first lock at %.2f s; both locked at %.2f s", v[both].t, v[lock].t, v[all].t);
    check(both < lock, m);
    for (const CarrierRxStats* s : {&v.back().rx, &v.back().rx2}) {
        std::snprintf(m, sizeof(m), "carrier %d: one lock without a preamble, %llu of %llu codewords", s == &v.back().rx ? 1 : 2, (ull)s->codewords_ok,
                      (ull)s->codewords);
        check(s->air_locks == 1 && s->acquisitions == 1 && s->locks_lost == 0 && s->codewords > 10 && s->codewords_ok == s->codewords, m);
    }
}

} // namespace

int main(int argc, char** argv) {
    const Program program = {
        {
            {"hold", testHold},
            {"gap", testGap},
            {"oscillator", testOscillator},
            {"two-carriers", testTwoCarriers},
        },
        {}};
    return runProgram(program, argc, argv);
}
