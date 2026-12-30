// Scenes for a listener's engine with the search without preambles.
//
// Stations are engines whose passband goes to a file; a scene puts them, noise,
// and tones on one time axis, and a listener's engine takes that as its capture.
// Each scene goes to three receivers:
//   old    the search off, signals with preambles
//   new    the search on, the same signals
//   bare   the search on, signals without preambles
//
//   scenes_engine_test <scene> [runs] [first seed] [old|new|bare|all] [show]
// With "show" each change of the status line is printed with its time.
#include "engine_test_common.hpp"

#include "../include/air_pilots.hpp"
#include "../include/rx_status.hpp"

#include <array>
#include <optional>

namespace {

using Setup = std::function<void(AppState&)>;
constexpr double kRate = 48000.0;
constexpr double kTick = 0.01;

enum Who { Old = 0, New = 1, Bare = 2 };
const char* const kWho[3] = {"old", "new", "bare"};

struct Options {
    int      runs = 4;
    unsigned seed = 1;
    int      only = -1;
    bool     show = false;
};
Options     g_opt;
std::string g_tag;   // in the names of this process's files

/// Each sentence of an engine once a program; the listeners say the same ones over and over.
void say(const char* who, const std::string& text) {
    static std::vector<std::string> said;
    const std::string head = text.substr(0, 40);
    if (std::find(said.begin(), said.end(), head) != said.end()) return;
    said.push_back(head);
    std::printf("    %s: %s\n", who, text.c_str());
}

bool wanted(int who) { return g_opt.only < 0 || g_opt.only == who; }

// ---- Stations --------------------------------------------------------------

struct Air {
    std::vector<float> x;
    size_t ch = 1;
    double rms = 0.0;
    CarrierLinkConfig cfg;
    double center_hz = 0.0;
};

Air sendAir(QCoreApplication& app, const Setup& setup, double seconds, bool bare) {
    const std::string path = outDir() + "/scene_" + g_tag + "_tap.f32";
    std::remove(path.c_str());
    Air a;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                setup(st);
                                if (st.routing.capture_channels == 0) st.carrier1_rx_route = ChannelRoute{};   // the listener's input
                                a.ch = std::max<size_t>(st.routing.playback_channels, 1);
                                a.center_hz = static_cast<double>(st.modem.center_freq);
                                ec.loopback_real_if = true;
                                ec.tx_passband_tap_path = path;
                                ec.test_no_preambles = bare;
                                // "Signals with preambles" are those of the full cadence.
                                if (!bare) useFullCadence(st);
                            },
                            seconds, {}, [&](AudioEngine& e) { a.cfg = e.linkConfigSnapshot(0); });
    for (const std::string& n : r.notices) say("station", n);
    if (std::FILE* f = std::fopen(path.c_str(), "rb")) {
        a.x.resize(static_cast<size_t>(std::max(fileSize(path), 0LL)) / sizeof(float));
        a.x.resize(std::fread(a.x.data(), sizeof(float), a.x.size(), f));
        std::fclose(f);
    }
    std::remove(path.c_str());
    size_t first = 0;
    while (first < a.x.size() && std::fabs(a.x[first]) < 1e-4f) ++first;
    a.x.erase(a.x.begin(), a.x.begin() + static_cast<std::ptrdiff_t>(first - first % a.ch));
    double p = 0.0;
    for (float& v : a.x) { v *= 0.4f; p += static_cast<double>(v) * v; }
    a.rms = std::sqrt(p / static_cast<double>(std::max<size_t>(a.x.size(), 1)));
    if (a.x.size() / a.ch < static_cast<size_t>(0.8 * seconds * kRate) || a.rms < 1e-4) check(false, "the station sends");
    return a;
}

// ---- What is on the air ----------------------------------------------------

struct Sky {
    std::vector<float> y;
    size_t ch = 1;
    Sky(double seconds, size_t channels) : y(static_cast<size_t>(seconds * kRate) * channels, 0.f), ch(channels) {}
    double seconds() const { return static_cast<double>(y.size() / ch) / kRate; }
    /// `a` from its second `from` on, on the air from `on` to `off`, its first channel on channel k.
    void add(const Air& a, double from, double on, double off, size_t k = 0, double gain = 1.0) {
        size_t i = static_cast<size_t>(from * kRate), o = static_cast<size_t>(on * kRate);
        const size_t end = std::min(static_cast<size_t>(off * kRate), y.size() / ch), have = a.x.size() / a.ch;
        if (i + (end > o ? end - o : 0) > have + static_cast<size_t>(kRate / 100)) check(false, "the station's signal is long enough");
        for (; o < end && i < have; ++o, ++i)
            for (size_t c = 0; c < a.ch; ++c) y[o * ch + k + c] += static_cast<float>(gain) * a.x[i * a.ch + c];
    }
    void noise(double sigma, unsigned seed) {
        std::mt19937_64 rng(seed * 7919ull + 13);
        std::normal_distribution<float> n(0.f, static_cast<float>(sigma));
        for (float& v : y) v += n(rng);
    }
    void tone(double hz, double amplitude, double on, double off) {
        const size_t end = std::min(static_cast<size_t>(off * kRate), y.size() / ch);
        for (size_t o = static_cast<size_t>(on * kRate); o < end; ++o)
            y[o * ch] += static_cast<float>(amplitude * std::sin(6.283185307179586 * hz * static_cast<double>(o) / kRate));
    }
};
double below(double rms, double db) { return rms * std::pow(10.0, -db / 20.0); }

// ---- The listener ----------------------------------------------------------

struct Side {   // one carrier at one tick; counters go on over a rebuild
    std::string text;
    float    snr = 0.f;
    bool     locked = false;
    uint64_t acq = 0, lost = 0, moves = 0, cw = 0, ok = 0, tries = 0, failed = 0;
};
struct Tick {
    double t = 0.0;
    Side   c[2];
    float  agc_db = 0.f, tick_ms = 0.f;
    bool   held = false;
};
using Ticks = std::vector<Tick>;

struct Listen {
    Setup setup;
    Who   who = Old;
    double seconds = 0.0;   // 0: to the end of the file
    std::vector<AudioEngineConfig::SourceHole> holes{};
    size_t block = 0;
    AudioEngineConfig::SourceStall stall{};
    std::vector<std::pair<double, std::function<void(AudioEngine&, AppState&)>>> acts{};
};

Ticks hear(QCoreApplication& app, const Sky& sky, const Listen& l) {
    const std::string path = outDir() + "/scene_" + g_tag + "_air.f32";
    Ticks v;
    std::FILE* f = std::fopen(path.c_str(), "wb");
    const bool wrote = f && std::fwrite(sky.y.data(), sizeof(float), sky.y.size(), f) == sky.y.size();
    if (f) std::fclose(f);
    if (!wrote) { check(false, "the samples were written"); return v; }
    uint64_t gone = l.stall.frames;
    for (const auto& h : l.holes) gone += h.lost;
    const double seconds = l.seconds > 0.0 ? l.seconds : sky.seconds() - (l.stall.frames ? 0.0 : static_cast<double>(gone) / kRate) - 0.15;
    std::array<std::array<uint64_t, 7>, 2> base{}, last{};
    std::array<uint64_t, 5> seen{};
    std::vector<Step> steps;
    size_t act = 0;
    for (int i = 1; i * kTick < seconds; ++i) {
        const double t = i * kTick;
        steps.push_back({t, [&, t](AudioEngine& e, AppState& st) {
            Tick k;
            k.t = t;
            {
                std::lock_guard<std::mutex> lk(st.mtx);
                const ModemStats* s[2] = {&st.stats, &st.engine_status.carrier2.stats};
                for (int c = 0; c < 2; ++c) { k.c[c].text = rxStatusText(*s[c]); k.c[c].snr = s[c]->snr_db; }
                k.agc_db  = st.agc_gain_db;
                k.tick_ms = st.stats.tick_max_ms;
            }
            k.held = e.iqBalanceFrozenSnapshot(0);
            for (size_t c = 0; c < 2; ++c) {
                const CarrierRxStats r = e.carrierRxStatsSnapshot(c);
                uint64_t failed = 0;
                for (const uint64_t n : r.air_failed) failed += n;
                if (g_opt.show && c == 0 && (r.air_attempts != seen[0] || failed != seen[1] || r.air_dropped != seen[2] ||
                                             r.acquisitions != seen[3] || r.locks_lost != seen[4])) {
                    seen = {r.air_attempts, failed, r.air_dropped, r.acquisitions, r.locks_lost};
                    std::printf("      %6.2f s: attempts %llu, dropped %llu, locks %llu, lost %llu, places refused %llu, failed", t,
                                (unsigned long long)r.air_attempts, (unsigned long long)r.air_dropped, (unsigned long long)r.acquisitions,
                                (unsigned long long)r.locks_lost, (unsigned long long)r.air_refused_places);
                    for (const uint64_t n : r.air_failed) std::printf(" %llu", (unsigned long long)n);
                    std::printf("\n");
                }
                const std::array<uint64_t, 7> now = {r.acquisitions, r.locks_lost, r.lock_moves, r.codewords, r.codewords_ok,
                                                     r.air_attempts + r.acq_attempts, failed};
                bool fresh = false;   // a new receiver counts from 0
                for (size_t j = 0; j < now.size(); ++j) fresh = fresh || now[j] < last[c][j];
                if (fresh) for (size_t j = 0; j < now.size(); ++j) base[c][j] += last[c][j];
                last[c] = now;
                Side& o = k.c[c];
                o.locked = r.acquisitions > r.locks_lost;
                o.acq = base[c][0] + now[0]; o.lost = base[c][1] + now[1]; o.moves = base[c][2] + now[2]; o.cw = base[c][3] + now[3];
                o.ok = base[c][4] + now[4]; o.tries = base[c][5] + now[5]; o.failed = base[c][6] + now[6];
            }
            v.push_back(std::move(k));
            while (act < l.acts.size() && l.acts[act].first <= t + 1e-9) l.acts[act++].second(e, st);
        }});
    }
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                l.setup(st);
                                ec.loopback_real_if = true;
                                ec.rx_passband_source_path = path;
                                ec.rx_source_more_holes = l.holes;
                                ec.rx_source_block = l.block;
                                ec.rx_source_stall = l.stall;
                                ec.test_no_preambles = l.who == Bare;
                                ec.test_preambles_only = l.who == Old;
                            },
                            seconds, steps, {}, false);
    std::remove(path.c_str());
    for (const std::string& m : r.notices) say("listener", m);
    if (v.empty()) check(false, "the listener ran");
    if (g_opt.show)
        for (int c = 0; c < 2; ++c) {
            std::string was;
            for (const Tick& k : v) {
                if (k.c[c].text == was || (was.empty() && c == 1 && k.c[1].text == "Searching...")) continue;
                was = k.c[c].text;
                std::printf("      c%d %6.2f s: %s\n", c + 1, k.t, was.c_str());
            }
        }
    return v;
}

// ---- Counting --------------------------------------------------------------

bool isMode(const std::string& s) { return s != "Searching..." && s.rfind("Signal found", 0) != 0; }

size_t at(const Ticks& v, double t) {
    size_t i = 0;
    while (i < v.size() && v[i].t < t - 1e-9) ++i;
    return i;
}
/// Seconds after `a` of the first codeword that decoded; -1 none before `b`.
double firstOk(const Ticks& v, int c, double a, double b) {
    const size_t i0 = at(v, a), i1 = at(v, b);
    if (i0 >= v.size()) return -1.0;
    for (size_t i = i0; i < i1; ++i) if (v[i].c[c].ok > v[i0].c[c].ok) return v[i].t - a;
    return -1.0;
}

struct Row {
    std::string what;
    int n = 0, never = 0, dead = 0, odd = 0, flick = 0;
    std::vector<double> first;
    uint64_t lost = 0, moves = 0, bad = 0, cw = 0, ok = 0, tries = 0;
    double acquiring = 0.0, weak = 0.0, claim = 0.0, tick = 0.0;
    std::vector<double> snr;   // at the end, of those locked
    std::string note;
    std::vector<int> bad_seeds;

    /// Carrier c from `a` to `b`, a station on the air from `a` on.
    void take(const Ticks& v, int c, double a, double b, int seed, bool heard = true) {
        if (v.empty()) return;
        ++n;
        b = std::min(b, v.back().t);
        const size_t i0 = std::min(at(v, a), v.size() - 1), i1 = std::min(at(v, b), v.size() - 1);
        const Side &s = v[i0].c[c], &e = v[i1].c[c];
        lost += e.lost - s.lost; moves += e.moves - s.moves; tries += e.tries - s.tries; ok += e.ok - s.ok;
        if (heard) {
            const double f = firstOk(v, c, a, b);
            if (f < 0.0) { ++never; bad_seeds.push_back(seed); }
            else {
                first.push_back(f);
                const Side& g = v[std::min(at(v, a + f), v.size() - 1)].c[c];
                bad += (e.cw - e.ok) - (g.cw - g.ok); cw += e.cw - g.cw;
            }
            const Side& m = v[std::min(at(v, b - (b - a) / 3.0), v.size() - 1)].c[c];
            if (e.locked && e.ok == m.ok) ++dead;
        }
        // The line on the screen.
        double since = v[i0].t, ok_at = v[i0].t;
        uint64_t oks = v[i0].c[c].ok;
        if (e.locked && !std::isnan(e.snr)) snr.push_back(static_cast<double>(e.snr));
        bool found = false;
        for (size_t i = i0; i <= i1; ++i) {
            const Side& k = v[i].c[c];
            tick = std::max(tick, static_cast<double>(v[i].tick_ms));
            const bool turned = i > i0 && k.text != v[i - 1].c[c].text;
            if (turned) {
                if (k.text == "Searching..." && found) ++flick;
                since = v[i].t;
            }
            found = k.text == "Signal found, acquiring...";
            if (k.ok != oks) { oks = k.ok; ok_at = v[i].t; }
            if (found) acquiring = std::max(acquiring, v[i].t - since);
            else if (k.text == "Signal found, too weak") weak += kTick;
            if (isMode(k.text)) claim = std::max(claim, v[i].t - std::max(since, ok_at));
        }
    }
    void print() {
        std::sort(first.begin(), first.end());
        std::sort(snr.begin(), snr.end());
        std::printf("%-34s n %d never %d dead %d first %.2f/%.2f lost %llu moves %llu bad %llu/%llu ok %llu tries %llu | flick %d acq %.1f claim %.1f weak %.0f snr %.1f | tick %.0f ms%s%s",
                    what.c_str(), n, never, dead, first.empty() ? -1.0 : first[first.size() / 2], first.empty() ? -1.0 : first.back(),
                    (unsigned long long)lost, (unsigned long long)moves, (unsigned long long)bad, (unsigned long long)cw, (unsigned long long)ok,
                    (unsigned long long)tries, flick, acquiring, claim, weak,
                    snr.empty() ? -99.0 : snr[snr.size() / 2], tick, note.empty() ? "" : " | ", note.c_str());
        if (!bad_seeds.empty()) { std::printf(" | seeds"); for (const int s : bad_seeds) std::printf(" %d", s); }
        std::printf("\n");
        std::fflush(stdout);
    }
};

// ---- Plans -----------------------------------------------------------------

void plain(AppState& st) {
    defaultSeamSetup(st);
    st.device_rate_automatic = false;
    st.modem.sample_rate = 48000;
}
/// 5 kHz at `center`; `wide`: twice the transform, a prefix as long.
void fiveK(AppState& st, double center, bool wide, Modulation m, FECRate r) {
    plain(st);
    st.modem.center_freq = static_cast<float>(center);
    st.modem.signal_bw   = 5000.f;
    st.ofdm.target_bw_hz = 5000.f;
    st.ofdm.fft_size      = wide ? 1024 : 512;
    st.ofdm.cyclic_prefix = wide ? CyclicPrefix::CP_1_8 : CyclicPrefix::CP_1_4;
    st.ofdm.pilot_spacing = 4;
    setModcod(st, m, r);
    toneStreams(st);
}
double g_center2 = 19000.0;   // carrier 2's place
void place1(AppState& st) { fiveK(st, 5500.0, false, Modulation::QAM64, FECRate::Rate_3_4); }
void place2(AppState& st, bool wide) { fiveK(st, g_center2, wide, Modulation::QAM256, FECRate::Rate_2_3); }
void pair(AppState& st, bool wide) {
    place2(st, wide);
    st.carrier2.enabled   = true;
    st.carrier2.ofdm      = st.ofdm;
    st.carrier2.frame     = st.frame;
    st.carrier2.center_hz = g_center2;
    place1(st);
    st.stream_configs[1] = st.stream_configs[0];
    st.carrier2.stream_mask = 1u << 1;
    const std::string problem = carriersProblem(st);
    if (!problem.empty()) check(false, "the pair is valid: " + problem);
}
void ssb(AppState& st, double low) {
    CarrierSpec spec;
    spec.segments.push_back({low, low + 2400.0});
    spec.subcarrier_spacing_hz = 31.25;
    spec.cp_duration_s = 0.004;
    const CarrierPlan p = derivePlan(48000, spec);
    if (!p.ok) { check(false, "the SSB plan derives: " + p.refusal); return; }
    plain(st);
    gw::detail::applyPlanNumerology(st.ofdm, p.ofdm);
    st.modem.center_freq = static_cast<float>(p.center_hz);
    st.ofdm.target_bw_hz = st.modem.signal_bw;
    st.plan1 = spec;
    setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
    toneStreams(st);
}
void preset(AppState& st, int slot) {
    st.applyPreset(slot);
    plain(st);
    toneStreams(st);
}
void iq(AppState& st, uint16_t first, uint16_t capture) {
    plain(st);
    CarrierSpec s;
    s.segments.push_back({-3000.0, 3000.0});
    s.subcarrier_spacing_hz = 93.75;
    s.cp_duration_s = 0.0025;
    s.route = CarrierRoute::IQPair;
    const CarrierPlan p = derivePlan(48000, s);
    if (!p.ok) { check(false, "the I/Q plan derives: " + p.refusal); return; }
    gw::detail::applyPlanNumerology(st.ofdm, p.ofdm);
    st.modem.center_freq = static_cast<float>(p.center_hz);
    st.modem.signal_bw   = 0.f;
    st.plan1 = s;
    st.carrier1_tx_route = iqRoute(0, 1);
    st.carrier1_rx_route = iqRoute(first, static_cast<uint16_t>(first + 1));
    routingCounts(st, capture, 2);
    setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
    toneStreams(st);
}
struct Plan { const char* name; Setup setup; double bw; };
std::vector<Plan> plansOf(const std::string& which) {
    std::vector<Plan> all = {{"ssb", [](AppState& s) { ssb(s, 12000.0); }, 2400.0},
                             {"std", [](AppState& s) { preset(s, 1); }, 16000.0},
                             {"rob", [](AppState& s) { preset(s, 0); }, 8000.0},
                             {"5k", [](AppState& s) { place1(s); }, 5000.0}};
    std::vector<Plan> out;
    for (const Plan& p : all) if (which.empty() || which.find(p.name) != std::string::npos) out.push_back(p);
    return out;
}
double uni(std::mt19937_64& rng, double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
int seedOf(int r) { return static_cast<int>(g_opt.seed) + r; }

// ---- 1. Two carriers, one station ------------------------------------------

/// `first`: the carrier whose station is on the air first (0 or 1).
void sceneTwo(QCoreApplication& app, const char* name, bool wide, int first, double noise_db = 28.0) {
    const Setup s[2] = {place1, [wide](AppState& st) { place2(st, wide); }};
    const Setup both = [wide](AppState& st) { pair(st, wide); };
    const int other = 1 - first;
    for (int who = 0; who < 3; ++who) {
        if (!wanted(who)) continue;
        const Air a = sendAir(app, s[first], 88.0, who == Bare), b = sendAir(app, s[other], 58.0, who == Bare);
        const std::string w = std::string(name) + " " + kWho[who];
        Row on, empty, second, back, alone;
        on.what = w + " on the air"; empty.what = w + " empty one"; second.what = w + " second"; back.what = w + " back"; alone.what = w + " alone";
        std::vector<double> ends;
        for (int r = 0; r < g_opt.runs; ++r) {
            std::mt19937_64 rng(static_cast<uint64_t>(seedOf(r)));
            const double ca = uni(rng, 0.0, 5.0), cb = uni(rng, 0.0, 5.0);
            Sky sky(82.0, 1);
            sky.add(a, ca, 1.0, 50.0);
            sky.add(a, ca + 59.0, 60.0, 82.0);
            Sky lone = sky;
            sky.add(b, cb, 30.0, 82.0);
            const double sigma = below(a.rms, noise_db);
            sky.noise(sigma, static_cast<unsigned>(seedOf(r)));
            lone.noise(sigma, static_cast<unsigned>(seedOf(r)));
            const Ticks v = hear(app, sky, {both, static_cast<Who>(who)});
            if (v.empty()) return;
            on.take(v, first, 1.0, 50.0, seedOf(r));
            empty.take(v, other, 0.0, 30.0, seedOf(r), false);
            for (size_t i = 0; i < at(v, 30.0); ++i) empty.odd += v[i].c[other].text != "Searching...";
            second.take(v, other, 30.0, 82.0, seedOf(r));
            back.take(v, first, 60.0, 82.0, seedOf(r));
            for (size_t i = at(v, 50.0); i < v.size(); ++i) if (!isMode(v[i].c[first].text)) { ends.push_back(v[i].t - 50.0); break; }
            const Ticks u = hear(app, lone, {s[first], static_cast<Who>(who), 50.0});
            alone.take(u, 0, 1.0, 50.0, seedOf(r));
        }
        char m[80];
        std::snprintf(m, sizeof(m), "ticks not \"Searching...\" %d", empty.odd);
        empty.note = m;
        std::sort(ends.begin(), ends.end());
        std::snprintf(m, sizeof(m), "the line left the mode after %.2f s at most", ends.empty() ? -1.0 : ends.back());
        back.note = m;
        for (Row* x : {&alone, &on, &empty, &second, &back}) x->print();
    }
}

// ---- 2. Changes of the configuration ---------------------------------------

struct Change {
    const char* name;
    Setup before, after;
    size_t ch;         // capture channels
    size_t k_after;    // the channel of the station on the new setting
    bool   again;      // the file begins again: the device layer is rebuilt
    bool   restart;    // the engine is stopped and started
    bool   same;       // the same station before and after
};

void sceneChange(QCoreApplication& app, const Change& x) {
    static const char* const kWhen[3] = {"searching", "attempt", "locked"};
    const auto routed = [&x](const Setup& s) {
        return [&x, s](AppState& st) {
            s(st);
            if (st.routing.capture_channels == 0) routingCounts(st, static_cast<uint16_t>(x.ch), 1);
        };
    };
    for (int who = 0; who < 3; ++who) {
        if (!wanted(who)) continue;
        const Air a = sendAir(app, x.before, 34.0, who == Bare);
        const Air b = x.same ? a : sendAir(app, x.after, 34.0, who == Bare);
        Row rows[3], fresh;
        double late[3] = {-99, -99, -99}, agc[3] = {0, 0, 0};
        int stale[3] = {0, 0, 0}, held[3] = {0, 0, 0};
        const std::string w = std::string(x.name) + " " + kWho[who];
        fresh.what = w + " fresh";
        for (int i = 0; i < 3; ++i) rows[i].what = w + " " + kWhen[i];
        for (int r = 0; r < g_opt.runs; ++r) {
            const int seed = seedOf(r);
            std::mt19937_64 rng(static_cast<uint64_t>(seed));
            const double ca = uni(rng, 0.0, 5.0), cb = x.same ? ca : uni(rng, 0.0, 5.0), gain = x.same ? 1.0 : 0.32;
            constexpr double kOn = 3.0, kHear = 24.0;
            const double sigma = below(b.rms * gain, 25.0), on_b = x.same ? kOn : 0.0;
            // Where the receiver opens an attempt and where it locks.
            Sky one(kOn + 20.0, x.ch);
            one.add(a, ca, kOn, kOn + 20.0);
            one.noise(sigma, static_cast<unsigned>(seed));
            const Ticks u = hear(app, one, {routed(x.before), static_cast<Who>(who)});
            size_t open = 0, lock = 0;
            while (open < u.size() && !(u[open].t > kOn && (u[open].c[0].tries > 0 || u[open].c[0].acq > 0))) ++open;
            while (lock < u.size() && u[lock].c[0].acq == 0) ++lock;
            if (lock >= u.size()) { std::printf("    no lock before the change, seed %d\n", seed); continue; }
            // The new setting from a fresh start.
            Sky two(on_b + kHear, x.ch);
            two.add(b, cb, on_b, on_b + kHear, x.k_after, gain);
            two.noise(sigma, static_cast<unsigned>(seed) + 500);
            const Ticks f = hear(app, two, {routed(x.after), static_cast<Who>(who)});
            fresh.take(f, 0, on_b, on_b + kHear, seed);
            const double f_ok = firstOk(f, 0, on_b, on_b + kHear);
            for (int i = 0; i < 3; ++i) {
                double tc = i == 0 ? kOn - 1.0 : i == 1 ? 0.5 * (u[open].t + u[lock].t) : u[lock].t + 0.3;
                tc = std::round(tc / kTick) * kTick;
                // On the axis of the file: from the change on, or from the file's start again.
                Sky sky(x.again ? std::max(on_b + kHear, tc + 1.0) : tc + on_b + kHear, x.ch);
                if (x.again) {
                    if (x.same) sky.add(a, ca, kOn, sky.seconds());
                    else { sky.add(a, ca, kOn, std::min(sky.seconds(), 25.0)); sky.add(b, cb, 0.0, sky.seconds(), x.k_after, gain); }
                } else {
                    sky.add(a, ca, kOn, std::max(tc, kOn));
                    sky.add(b, cb, tc + on_b, tc + on_b + kHear, x.k_after, gain);
                }
                sky.noise(sigma, static_cast<unsigned>(seed));
                Listen l{routed(x.before), static_cast<Who>(who)};
                l.seconds = tc + on_b + kHear - 0.15;
                const Setup after = routed(x.after);
                l.acts.push_back({tc, [&x, after](AudioEngine& e, AppState& st) {
                    if (x.restart) { e.shutdown(); startSimulated(e); return; }
                    { std::lock_guard<std::mutex> lk(st.mtx); after(st); }
                    e.onConfigChanged();
                }});
                const Ticks v = hear(app, sky, l);
                if (v.empty()) return;
                rows[i].take(v, 0, tc + 0.02 + on_b, tc + on_b + kHear, seed);
                const double ok = firstOk(v, 0, tc + 0.02 + on_b, tc + on_b + kHear);
                if (ok >= 0.0 && f_ok >= 0.0) late[i] = std::max(late[i], ok - f_ok);
                // Until the new receiver opens an attempt or locks nothing of the old one may show.
                const size_t c0 = at(v, tc) + 3;
                if (c0 >= v.size()) continue;
                for (size_t j = c0; j < v.size() && v[j].c[0].acq == v[c0].c[0].acq && !v[j].c[0].locked; ++j) {
                    stale[i] += isMode(v[j].c[0].text) || !std::isnan(v[j].c[0].snr);
                    if (v[j].c[0].tries == v[c0].c[0].tries) held[i] += v[j].held;
                }
                if (!f.empty()) agc[i] = std::max(agc[i], std::fabs(static_cast<double>(v.back().agc_db - f.back().agc_db)));
            }
        }
        fresh.print();
        for (int i = 0; i < 3; ++i) {
            char m[160];
            std::snprintf(m, sizeof(m), "later than fresh by %.2f s at most, old readouts %d ticks, held %d, gain off %.1f dB", late[i], stale[i], held[i], agc[i]);
            rows[i].note = m;
            rows[i].print();
        }
    }
}

// ---- 3. Told holes ---------------------------------------------------------

void sceneHoles(QCoreApplication& app, const std::string& plans) {
    constexpr double kClean = 61.0, kEnd = 91.0;
    for (const Plan& p : plansOf(plans))
        for (int who = 0; who < 3; ++who) {
            if (!wanted(who)) continue;
            const Air a = sendAir(app, p.setup, 125.0, who == Bare);
            // 0 noise, 1 the station on all the time, 2 its counter jumps at 10 s
            for (int what = 0; what < 3; ++what)
                for (const double every : {0.0, 0.5, 2.0, 10.0}) {
                    static const char* const kWhat[3] = {"noise", "station", "jump"};
                    char m[100];
                    std::snprintf(m, sizeof(m), "3 %s %s %s every %.1f s", p.name, kWho[who], kWhat[what], every);
                    Row row, during;
                    row.what = m; during.what = std::string(m) + " during";
                    for (int r = 0; r < g_opt.runs; ++r) {
                        std::mt19937_64 rng(static_cast<uint64_t>(seedOf(r)));
                        const double cut = uni(rng, 0.0, 5.0);
                        Sky sky(kEnd, 1);
                        if (what == 1) sky.add(a, cut, 1.0, kEnd);
                        if (what == 2) { sky.add(a, cut, 1.0, 10.0); sky.add(a, cut + 9.0 + uni(rng, 3.0, 25.0), 10.0, kEnd); }
                        if (what == 0) sky.add(a, cut, kClean, kEnd);
                        sky.noise(below(a.rms, 25.0), static_cast<unsigned>(seedOf(r)));
                        Listen l{p.setup, static_cast<Who>(who)};
                        if (every > 0.0) {
                            uint64_t read = 0;
                            for (double t = every; t < kClean - 1.0; t += every) {
                                const auto here = static_cast<uint64_t>(t * kRate);   // of the air
                                read = here - 480 * l.holes.size();
                                l.holes.push_back({read, 480, 0});
                            }
                        }
                        const Ticks v = hear(app, sky, l);
                        // The listener's clock runs behind by what was lost.
                        const double gone = 0.01 * static_cast<double>(l.holes.size());
                        row.take(v, 0, kClean - gone, kEnd - gone, seedOf(r));
                        during.take(v, 0, what == 2 ? 10.0 : 1.0, kClean - gone, seedOf(r), what != 0);
                    }
                    during.print();
                    row.print();
                }
        }
}

/// How close together the holes may come before nobody tunes in.
void sceneDense(QCoreApplication& app, const std::string& plans) {
    for (const Plan& p : plansOf(plans))
        for (int who = 0; who < 3; ++who) {
            if (!wanted(who)) continue;
            const Air a = sendAir(app, p.setup, 47.0, who == Bare);
            for (const double every : {0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 4.0, 6.0}) {
                if (every > 3.0 && p.bw > 2400.0) continue;
                char m[80];
                std::snprintf(m, sizeof(m), "3c %s %s hole every %.2f s", p.name, kWho[who], every);
                Row row;
                row.what = m;
                for (int r = 0; r < g_opt.runs; ++r) {
                    std::mt19937_64 rng(static_cast<uint64_t>(seedOf(r)));
                    Sky sky(41.0, 1);
                    const double cut = uni(rng, 0.0, 5.0), phase = uni(rng, 0.0, every);
                    sky.add(a, cut, 1.0, 41.0);
                    sky.noise(below(a.rms, 25.0), static_cast<unsigned>(seedOf(r)));
                    Listen l{p.setup, static_cast<Who>(who)};
                    for (double t = 0.2 + phase; t < 40.0; t += every)
                        l.holes.push_back({static_cast<uint64_t>(t * kRate) - 480 * l.holes.size(), 480, 0});
                    row.take(hear(app, sky, l), 0, 1.0, 41.0, seedOf(r));
                }
                row.print();
            }
        }
}

void sceneBlocks(QCoreApplication& app, const std::string& plans) {
    for (const Plan& p : plansOf(plans))
        for (int who = 0; who < 3; ++who) {
            if (!wanted(who)) continue;
            const Air a = sendAir(app, p.setup, 45.0, who == Bare);
            // 0 as it comes, 1 in blocks of 100 ms, 2 to 4 still for 3 s from 2 s before the station on, after it came on, and on a lock
            for (int what = 0; what < 5; ++what) {
                static const char* const kWhat[5] = {"plain", "blocks", "still in noise", "still in attempt", "still on lock"};
                constexpr double kOn = 5.0;
                const double still = what == 2 ? kOn - 4.0 : what == 3 ? kOn + 1.0 : kOn + 15.0;
                Row row;
                row.what = std::string("3b ") + p.name + " " + kWho[who] + " " + kWhat[what];
                for (int r = 0; r < g_opt.runs; ++r) {
                    std::mt19937_64 rng(static_cast<uint64_t>(seedOf(r)));
                    Sky sky(40.0, 1);
                    sky.add(a, uni(rng, 0.0, 5.0), kOn, 40.0);
                    sky.noise(below(a.rms, 25.0), static_cast<unsigned>(seedOf(r)));
                    Listen l{p.setup, static_cast<Who>(who)};
                    if (what == 1) l.block = 4800;
                    if (what >= 2) l.stall = {static_cast<uint64_t>(still * kRate), static_cast<uint64_t>(3.0 * kRate)};
                    row.take(hear(app, sky, l), 0, what == 3 || what == 4 ? still + 3.0 : kOn, 40.0, seedOf(r));
                }
                row.print();
            }
        }
}

/// The input stands still on a lock, for longer and longer; then 45 s to come back.
void sceneStill(QCoreApplication& app, const std::string& plans) {
    for (const Plan& p : plansOf(plans))
        for (int who = 0; who < 3; ++who) {
            if (!wanted(who)) continue;
            const Air a = sendAir(app, p.setup, 77.0, who == Bare);
            for (const double still : {3.0, 0.5, 1.5, 5.0}) {
                char m[80];
                std::snprintf(m, sizeof(m), "3d %s %s still on lock %.1f s", p.name, kWho[who], still);
                Row row;
                row.what = m;
                for (int r = 0; r < g_opt.runs; ++r) {
                    std::mt19937_64 rng(static_cast<uint64_t>(seedOf(r)));
                    Sky sky(20.0 + still + 45.0, 1);
                    sky.add(a, uni(rng, 0.0, 5.0), 5.0, sky.seconds());
                    sky.noise(below(a.rms, 25.0), static_cast<unsigned>(seedOf(r)));
                    Listen l{p.setup, static_cast<Who>(who)};
                    l.stall = {static_cast<uint64_t>(20.0 * kRate), static_cast<uint64_t>(still * kRate)};
                    row.take(hear(app, sky, l), 0, 20.0 + still, sky.seconds(), seedOf(r));
                }
                row.print();
            }
        }
}

// ---- 4. What the listener is shown -----------------------------------------

void sceneShown(QCoreApplication& app, const std::string& plans) {
    for (const Plan& p : plansOf(plans))
        for (int who = 0; who < 3; ++who) {
            if (!wanted(who)) continue;
            const Air a = sendAir(app, p.setup, 66.0, who == Bare);
            for (const double snr : {99.0, 25.0, 6.0, 3.0, 1.5, 0.0, -1.5, -3.0, -5.0}) {   // 99: noise alone; dB in the band
                char m[80];
                std::snprintf(m, sizeof(m), snr > 90.0 ? "4 %s %s noise" : "4 %s %s %+.1f dB", p.name, kWho[who], snr);
                Row row;
                row.what = m;
                for (int r = 0; r < g_opt.runs; ++r) {
                    std::mt19937_64 rng(static_cast<uint64_t>(seedOf(r)));
                    Sky sky(62.0, 1);
                    const double cut = uni(rng, 0.0, 4.0);
                    if (snr < 90.0) sky.add(a, cut, 2.0, 62.0);
                    sky.noise(below(a.rms, snr > 90.0 ? 0.0 : snr) * std::sqrt(24000.0 / p.bw), static_cast<unsigned>(seedOf(r)));
                    const Ticks v = hear(app, sky, {p.setup, static_cast<Who>(who)});
                    row.take(v, 0, snr > 90.0 ? 0.0 : 2.0, 62.0, seedOf(r), snr < 90.0);
                }
                row.print();
            }
        }
}

// ---- 5. A tone that stays --------------------------------------------------

void sceneTone(QCoreApplication& app, const std::string& plans) {
    constexpr double kOff = 21.0, kNext = 36.0, kEnd = 76.0;
    for (const Plan& p : plansOf(plans))
        for (int who = 0; who < 3; ++who) {
            if (!wanted(who)) continue;
            const Air a = sendAir(app, p.setup, 110.0, who == Bare);
            const AirPilotPlan& plan = *a.cfg.air.pilots;
            const double step = static_cast<double>(a.cfg.ofdm.sample_rate) / static_cast<double>(plan.fft_size);
            size_t k = plan.pilots / 2;
            while (k + 2 < plan.pilots && (plan.group[k] < 0 || plan.stream_bin[k + 1] - plan.stream_bin[k] < 2)) ++k;
            const double pilot = a.center_hz + step * plan.stream_bin[k];
            const double between = a.center_hz + step * 0.5 * (plan.stream_bin[k] + plan.stream_bin[k + 1]);
            for (int where = 0; where < 2; ++where)
                for (const double db : {-99.0, 0.0, 10.0, 20.0}) {
                    if (db < -90.0 && where == 1) continue;
                    char m[100];
                    std::snprintf(m, sizeof(m), "5 %s %s %s %+.0f dB", p.name, kWho[who], db < -90.0 ? "no tone" : where ? "between" : "on a pilot", db);
                    Row one, next;
                    one.what = std::string(m) + " first"; next.what = std::string(m) + " next";
                    std::vector<double> ends;
                    for (int r = 0; r < g_opt.runs; ++r) {
                        std::mt19937_64 rng(static_cast<uint64_t>(seedOf(r)));
                        const double cut = uni(rng, 0.0, 5.0), other = cut + kOff + uni(rng, 2.0, 40.0);
                        const double sigma = below(a.rms, 25.0);
                        Sky sky(kEnd, 1);
                        sky.add(a, cut, 1.0, kOff);
                        sky.add(a, other, kNext, kEnd);
                        if (db > -90.0) sky.tone(where ? between : pilot, std::sqrt(2.0 * sigma * sigma * p.bw / 24000.0 * std::pow(10.0, db / 10.0)), 0.0, kEnd);
                        sky.noise(sigma, static_cast<unsigned>(seedOf(r)));
                        const Ticks v = hear(app, sky, {p.setup, static_cast<Who>(who)});
                        one.take(v, 0, 1.0, kOff, seedOf(r));
                        next.take(v, 0, kNext, kEnd, seedOf(r));
                        double end = 99.0;
                        for (size_t i = at(v, kOff); i < v.size(); ++i) if (!isMode(v[i].c[0].text)) { end = v[i].t - kOff; break; }
                        ends.push_back(end);
                    }
                    std::sort(ends.begin(), ends.end());
                    std::snprintf(m, sizeof(m), "the mode left the line %.2f/%.2f s after the station", ends[ends.size() / 2], ends.back());
                    next.note = m;
                    one.print();
                    next.print();
                }
        }
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    g_argv0 = argv[0];
    const std::string scene = argc > 1 ? argv[1] : "";
    if (argc > 2) g_opt.runs = std::max(1, std::atoi(argv[2]));
    if (argc > 3) g_opt.seed = static_cast<unsigned>(std::atoi(argv[3]));
    for (int i = 4; i < argc; ++i) {
        for (int w = 0; w < 3; ++w) if (std::string(argv[i]) == kWho[w]) g_opt.only = w;
        if (std::string(argv[i]) == "show") g_opt.show = true;
    }
    g_tag = scene + "_" + std::to_string(g_opt.seed) + "_" + std::to_string(g_opt.only + 1);
    const size_t dash = scene.find('-');
    const std::string plans = dash == std::string::npos ? "" : scene.substr(dash + 1);
    const std::string kind = scene.substr(0, dash);
    const Change changes[] = {
        {"center", [](AppState& s) { ssb(s, 12000.0); }, [](AppState& s) { ssb(s, 7000.0); }, 1, 0, false, false, false},
        {"preset", [](AppState& s) { preset(s, 0); }, [](AppState& s) { preset(s, 1); }, 1, 0, false, false, false},
        {"preset2", [](AppState& s) { preset(s, 1); }, [](AppState& s) { ssb(s, 12000.0); }, 1, 0, false, false, false},
        {"input", [](AppState& s) { preset(s, 0); }, [](AppState& s) { preset(s, 0); s.carrier1_rx_route.ch = 1; }, 2, 1, true, false, false},
        {"iq", [](AppState& s) { iq(s, 0, 4); }, [](AppState& s) { iq(s, 2, 4); }, 4, 2, true, false, false},
        {"offon", [](AppState& s) { preset(s, 0); }, [](AppState& s) { preset(s, 0); }, 1, 0, true, true, true},
        {"playback", [](AppState& s) { preset(s, 0); }, [](AppState& s) { preset(s, 0); routingCounts(s, 1, 2); }, 1, 0, true, false, true},
    };
    bool known = true;
    if (kind == "two") sceneTwo(app, "1 same plan", false, 0);
    else if (kind == "two2") sceneTwo(app, "1 same plan, c1 empty", false, 1);
    else if (kind == "twowide") sceneTwo(app, "1 other plan", true, 0);
    else if (kind == "twowide2") sceneTwo(app, "1 other plan, c1 empty", true, 1);
    else if (kind == "quiet") sceneTwo(app, "1 same plan, 80 dB quiet", false, 0, 80.0);
    else if (kind == "quiet2") sceneTwo(app, "1 same plan, 80 dB quiet, c1 empty", false, 1, 80.0);
    else if (kind == "close") { g_center2 = 14150.0; sceneTwo(app, "1 same plan, close, quiet", false, 0, 80.0); }
    else if (kind == "close2") { g_center2 = 14150.0; sceneTwo(app, "1 same plan, close, quiet, c1 empty", false, 1, 80.0); }
    else if (kind == "holes") sceneHoles(app, plans);
    else if (kind == "dense") sceneDense(app, plans);
    else if (kind == "still") sceneStill(app, plans);
    else if (kind == "blocks") sceneBlocks(app, plans);
    else if (kind == "shown") sceneShown(app, plans);
    else if (kind == "tone") sceneTone(app, plans);
    else {
        known = false;
        for (const Change& x : changes) if (kind == x.name) { sceneChange(app, x); known = true; }
    }
    if (!known) { std::printf("scenes: two two2 twowide twowide2 quiet quiet2 close close2 center preset preset2 input iq offon playback holes[-plan] dense[-plan] blocks[-plan] still[-plan] shown[-plan] tone[-plan]\n"); return 2; }
    std::printf("=== %d checks failed ===\n", g_failed);
    return g_failed == 0 ? 0 : 1;
}
