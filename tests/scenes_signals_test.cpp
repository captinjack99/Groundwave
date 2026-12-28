// What a listener gets where the search without preambles
// (CarrierLinkConfig::search_without_preamble) could take the wrong signal or
// the wrong timing. The same samples go in calls of 10 ms to three receivers:
//   old    the switch off, a signal with preambles
//   new    the switch on, the same signal
//   bare   the switch on, the signal without preambles
//
//   scenes_signals_test paths P OVER_DB RUNS       six still paths inside the prefix, the first the strongest
//   scenes_signals_test paths_last P OVER_DB RUNS  and the last the strongest
//   scenes_signals_test two P APART_DB APART_HZ RUNS
//                                                  two transmissions of one plan on one frequency
//   scenes_signals_test two_off P APART_DB APART_HZ RUNS
//                                                  and the stronger goes off after 6 s
//   scenes_signals_test neighbor P STRONGER_DB RUNS
//                                                  a stronger carrier of the same plan at the smallest gap
//                                                  the band plan takes, through the channel filters
//   scenes_signals_test neighbor_alone P STRONGER_DB RUNS
//                                                  and nothing on the channel itself
//   scenes_signals_test check_paths P DEAF         24 runs of `paths` and `paths_last` at 15 dB, bare: every run
//                                                  hears the station and goes on hearing it, but for DEAF of them
// One more argument, a run's number: that run alone, second by second.
// ALL_RUNS in the environment: a line for every run. PATHS: how many paths.
// BARE_ONLY: the third receiver alone.
#include "band_plan.hpp"
#include "carrier_link_test_common.hpp"
#include "channelizer.hpp"
#include "pilot_start_common.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <vector>
#ifdef _WIN32
#include <windows.h>
#else
#include <time.h>
#endif

using namespace cltest;
using namespace pilotstart;

namespace {

using ull = unsigned long long;
constexpr uint8_t kMode = 48;
constexpr uint32_t kOther = 1000000;   ///< first packet of the second station
constexpr double kTurn = 6.283185307179586;

/// Processor time of this thread, in ms.
double processorMs() {
#ifdef _WIN32
    // The thread's cycles, against the clock once: GetThreadTimes steps by 15 ms.
    const auto cycles = [] { ULONG64 c = 0; QueryThreadCycleTime(GetCurrentThread(), &c); return static_cast<double>(c); };
    static const double per_ms = [&] {
        double most = 0.0;
        for (int i = 0; i < 5; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            const double c0 = cycles();
            double ms = 0.0;
            while (ms < 10.0) ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            most = std::max(most, (cycles() - c0) / ms);
        }
        return most;
    }();
    return cycles() / per_ms;
#else
    timespec t{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return 1e3 * static_cast<double>(t.tv_sec) + 1e-6 * static_cast<double>(t.tv_nsec);
#endif
}

CarrierLinkConfig configOf(const OFDMParams& p, bool search) {
    CarrierModes m;
    m.declared = {kMode};
    CarrierLinkConfig cfg = makeCarrierLinkConfig(p, m);
    cfg.tx_mode = kMode;
    cfg.search_without_preamble = search;
    return cfg;
}

struct Stream {
    airtest::SignalConfig sc;
    std::unique_ptr<airtest::Signal> sig;
    ComplexBuf x;
    Stream(const OFDMParams& p, double seconds, bool preambles, uint64_t first, uint32_t packet) {
        sc.ofdm = p; sc.mode = kMode; sc.fill_bytes = 16384; sc.preambles = preambles; sc.first_frame = first; sc.first_packet = packet;
        sc.preamble_long_syms = configOf(p, false).air.preamble_long_syms;
        sig = std::make_unique<airtest::Signal>(sc);
        const size_t n = static_cast<size_t>(seconds * p.sample_rate);
        while (x.size() < n) sig->appendFrames(4, x);
    }
    size_t frame() const { return sig->symbols() * sig->symbolSamples(); }
    /// `at` in this stream, against the nearest first sample of a symbol.
    double fromGrid(double at) const {
        const double sym = static_cast<double>(sig->symbolSamples());
        const double e = std::fmod(at - static_cast<double>(sig->frames().front().tx_start), sym);
        return e < -0.5 * sym ? e + sym : e >= 0.5 * sym ? e - sym : e;
    }
    bool sent(uint32_t id) const { return id >= sc.first_packet && id < sig->packetsQueued(); }
};

/// Samples a station may be into its stream when the receiver is turned on.
double mostCutSeconds(const Stream& s) { return static_cast<double>(s.sig->P_pre() * s.frame()) / s.sc.ofdm.sample_rate; }

/// What one receiver made of one run.
struct Result {
    double first_s[2] = {-1.0, -1.0};   ///< first packet of either station
    double last_s[2] = {-1.0, -1.0};
    size_t packets[2] = {0, 0}, late[2] = {0, 0};   ///< late: in the last third
    size_t bad = 0, twice = 0;
    double ms = 0.0;
    bool   locked = false;
    CarrierRxStats st;
    double locked_s = 0.0;   ///< time spent Locked
    double lock_at = -1.0;   ///< where the last lock began, samples of the input
    size_t all() const { return packets[0] + packets[1]; }
    double share() const { return st.codewords ? 100.0 * static_cast<double>(st.codewords_ok) / static_cast<double>(st.codewords) : 0.0; }
};

/// `told`: a line a second on standard output.
Result listen(CarrierRx& rx, const ComplexBuf& y, double fs, const std::vector<const Stream*>& of, bool told) {
    Result r;
    const size_t part = static_cast<size_t>(fs / 100.0);
    std::set<uint32_t> seen;
    size_t before = 0;
    uint64_t cw = 0, ok = 0;
    for (size_t at = 0; at < y.size(); at += part) {
        size_t n = std::min(part, y.size() - at);
        const double now = static_cast<double>(at + n) / fs;
        for (;;) {
            const double t0 = processorMs();
            const size_t got = rx.process(y.data() + at, n, 1);
            r.ms = std::max(r.ms, processorMs() - t0);
            n = 0;
            rx.takeFrames();
            LinkPacket p;
            while (rx.pop(p)) {
                const uint32_t id = airtest::testPacketId(p);
                const size_t w = id >= kOther ? 1 : 0;
                if (w >= of.size() || !of[w]->sent(id) || airtest::testPacket(id).data != p.data) { ++r.bad; continue; }
                if (!seen.insert(id).second) { ++r.twice; continue; }
                if (r.first_s[w] < 0.0) r.first_s[w] = now;
                r.last_s[w] = now;
                ++r.packets[w];
                if (3 * at >= 2 * y.size()) ++r.late[w];
            }
            if (got == 0) break;
        }
        if (rx.state() == CarrierRxState::Locked) r.locked_s += static_cast<double>(part) / fs;
        if (told && static_cast<size_t>(now) != before) {
            before = static_cast<size_t>(now);
            const CarrierRxStats& s = rx.stats();
            std::printf("      %5.1f s: %s, locks %llu (air %llu) lost %llu moves %llu, attempts %llu, codewords %llu of %llu, packets %zu %zu, offset %.2f Hz, gone %llu\n", now,
                        rx.state() == CarrierRxState::Locked ? "locked" : rx.state() == CarrierRxState::Acquiring ? "acquiring" : "searching", static_cast<ull>(s.acquisitions), static_cast<ull>(s.air_locks),
                        static_cast<ull>(s.locks_lost), static_cast<ull>(s.lock_moves), static_cast<ull>(s.air_attempts + s.acq_attempts), static_cast<ull>(s.codewords_ok - ok),
                        static_cast<ull>(s.codewords - cw), r.packets[0], r.packets[1], rx.coarseOffsetHz(), static_cast<ull>(s.signal_gone));
            const OFDMDemodulator& dm = rx.demodulator();
            std::printf("            window %.1f for %.1f, slips %llu (last %ld), clock %.1f ppm, drift %.2f, paths", static_cast<double>(dm.windowDelaySamples()), static_cast<double>(dm.windowTargetSamples()),
                        static_cast<ull>(rx.slipStatsForTest().slips), rx.slipStatsForTest().last, static_cast<double>(rx.clockPpm()), rx.driftRateHzPerS());
            for (const auto& q : dm.delayProfile().paths) std::printf(" %.1f:%.0f", static_cast<double>(q.delay), 10.0 * std::log10(std::max(1e-9, static_cast<double>(q.power))));
            std::printf("\n");
            cw = s.codewords; ok = s.codewords_ok;
        }
    }
    r.locked = rx.state() == CarrierRxState::Locked;
    if (told) {
        const CarrierRxStats& s = rx.stats();
        std::printf("      attempts without a preamble %llu: locks %llu, dropped %llu, same %llu, moves %llu, passed over %llu, failed by reason", static_cast<ull>(s.air_attempts), static_cast<ull>(s.air_locks),
                    static_cast<ull>(s.air_dropped), static_cast<ull>(s.air_same), static_cast<ull>(s.air_moves), static_cast<ull>(s.air_refused_places));
        for (const uint64_t n : s.air_failed) std::printf(" %llu", static_cast<ull>(n));
        std::printf("\n");
    }
    r.st = rx.stats();
    if (r.locked) r.lock_at = static_cast<double>(rx.acquisition().at_preamble);
    return r;
}

struct Sums {
    size_t runs = 0, never = 0, deaf = 0, bad = 0, twice = 0, packets[2] = {0, 0}, late[2] = {0, 0}, heard_other = 0;
    std::vector<double> first, other;
    uint64_t lost = 0, moves = 0, cw = 0, ok = 0;
    double ms = 0.0, locked_s = 0.0, locked_most = 0.0;
    uint64_t locks = 0;
    void add(const Result& r) {
        ++runs;
        const double f = r.first_s[0] < 0.0 ? r.first_s[1] : r.first_s[1] < 0.0 ? r.first_s[0] : std::min(r.first_s[0], r.first_s[1]);
        if (f < 0.0) ++never; else first.push_back(f);
        if (r.first_s[1] >= 0.0) { ++heard_other; other.push_back(r.first_s[1]); }
        deaf += r.locked && r.late[0] + r.late[1] == 0;
        for (int i = 0; i < 2; ++i) { packets[i] += r.packets[i]; late[i] += r.late[i]; }
        bad += r.bad; twice += r.twice; lost += r.st.locks_lost; moves += r.st.lock_moves;
        cw += r.st.codewords; ok += r.st.codewords_ok;
        ms = std::max(ms, r.ms); locked_s += r.locked_s; locked_most = std::max(locked_most, r.locked_s); locks += r.st.acquisitions;
    }
};

double middle(std::vector<double> t) {
    if (t.empty()) return -1.0;
    std::sort(t.begin(), t.end());
    return t[t.size() / 2];
}
double most(const std::vector<double>& t) { return t.empty() ? -1.0 : *std::max_element(t.begin(), t.end()); }

const char* const kWho[3] = {"old ", "new ", "bare"};

void print(const char* who, const Sums& s, bool two) {
    std::printf("    %s never %zu, deaf at end %zu of %zu, first %.2f / %.2f s, lost %llu, moves %llu, bad %zu, twice %zu, packets %zu", who, s.never, s.deaf, s.runs, middle(s.first), most(s.first),
                static_cast<ull>(s.lost), static_cast<ull>(s.moves), s.bad, s.twice, s.packets[0]);
    if (two) std::printf(" + %zu (last third %zu + %zu), second heard in %zu runs, at %.2f / %.2f s", s.packets[1], s.late[0], s.late[1], s.heard_other, middle(s.other), most(s.other));
    std::printf(", locks %llu, locked %.2f s a run (most %.2f)", static_cast<ull>(s.locks), s.locked_s / static_cast<double>(std::max<size_t>(s.runs, 1)), s.locked_most);
    std::printf(", cw %.1f%%, call %.1f ms\n", s.cw ? 100.0 * static_cast<double>(s.ok) / static_cast<double>(s.cw) : 0.0, s.ms);
}

/// y += gain x turned by `offset_hz`, x from `cut` on.
void add(ComplexBuf& y, const ComplexBuf& x, size_t cut, double offset_hz, std::complex<double> gain, double fs, size_t from = 0, size_t to = SIZE_MAX) {
    for (size_t i = from; i < std::min({y.size(), to, x.size() - cut}); ++i)
        y[i] += ComplexSample(gain * std::polar(1.0, kTurn * std::fmod(offset_hz * static_cast<double>(i) / fs, 1.0)) * std::complex<double>(x[cut + i]));
}

void noiseOn(ComplexBuf& y, double variance, std::mt19937_64& rng) {
    std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(0.5 * variance)));
    for (ComplexSample& v : y) { const float re = g(rng), im = g(rng); v += ComplexSample(re, im); }
}

double noiseFor(const Stream& s, double over_db) {
    return noiseAt0dB(s.sc) * std::pow(10.0, -0.1 * (static_cast<double>(linkModeLossPointDb(s.sc.mode)) + over_db));
}

size_t cut_of_first = 0;   ///< sample of the first station's stream that is heard first
double late = 0.0;         ///< samples the channel holds its first path back
bool all_runs = false;     ///< a line for every run
size_t path_count = 6;
bool bare_only = false;    ///< the other two receivers are left out
std::string about;         ///< the channel of the run, for its line
Sums bare_sums;            ///< of the scene before

/// The three receivers on what `make` gives for a signal with preambles and
/// for one without.
void three(const std::string& what, size_t runs, long only, double fs, const OFDMParams& p, bool two,
           const std::function<ComplexBuf(size_t run, bool preambles, std::vector<const Stream*>& of)>& make) {
    about.clear();
    std::printf("  %s\n", what.c_str());
    Sums s[3];
    Result got[3];
    double off_grid[3] = {};
    for (size_t i = 0; i < runs; ++i) {
        if (only >= 0 && static_cast<size_t>(only) != i) continue;
        std::vector<const Stream*> of;
        ComplexBuf y;
        if (!bare_only) y = make(i, true, of);
        for (int k = bare_only ? 2 : 0; k < 3; ++k) {
            if (k == 2) { of.clear(); y = make(i, false, of); }
            CarrierRx rx(configOf(p, k > 0));
            if (k == 2) { CarrierRx::TrackingForTest t; t.no_preambles = true; rx.setTrackingForTest(t); }
            if (only >= 0) std::printf("    %s\n", kWho[k]);
            const Result r = listen(rx, y, fs, of, only >= 0);
            s[k].add(r);
            off_grid[k] = r.lock_at < 0.0 ? 1e9 : of[0]->fromGrid(r.lock_at + static_cast<double>(cut_of_first) - late);
            got[k] = r;
        }
        // The runs in which the switch made something worse.
        const auto worse = [&](const Result& r) { return r.bad || r.twice || 2 * r.all() < got[0].all() || r.st.locks_lost > got[0].st.locks_lost; };
        if (!all_runs && !worse(got[1]) && !worse(got[2])) continue;
        std::printf("      run %zu:", i);
        for (int k = bare_only ? 2 : 0; k < 3; ++k)
            std::printf(" %s %zu + %zu packets (from %.1f, %.1f s), %.0f%%, lost %llu, moves %llu, bad %zu, lock %+.0f%s", kWho[k], got[k].packets[0], got[k].packets[1], got[k].first_s[0], got[k].first_s[1], got[k].share(), static_cast<ull>(got[k].st.locks_lost),
                        static_cast<ull>(got[k].st.lock_moves), got[k].bad + got[k].twice, off_grid[k], k < 2 ? ";" : "");
        std::printf("%s\n", about.c_str());
    }
    for (int k = bare_only ? 2 : 0; k < 3; ++k) print(kWho[k], s[k], two);
    bare_sums = s[2];
}

// ---------------------------------------------------------------------------
// Six still paths inside the prefix
// ---------------------------------------------------------------------------

/// The channel as one filter; h[0] stands `kSincHalf` samples early.
std::vector<std::complex<double>> sixPaths(size_t prefix, bool last_strongest, std::mt19937_64& rng) {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    const double span = 0.8 * static_cast<double>(prefix);
    std::vector<double> d(path_count);
    for (double& v : d) v = span * u(rng);
    std::sort(d.begin(), d.end());
    about.clear();
    const double first = d[0], reach = std::max(d.back() - first, 1e-9);
    std::vector<std::complex<double>> h(static_cast<size_t>(std::ceil(reach)) + 2 * airtest::kSincHalf + 1);
    ComplexBuf one(2 * airtest::kSincHalf + h.size() + 1);
    one[airtest::kSincHalf] = 1.f;
    double sum = 0.0;
    for (const double& v : d) {
        char one_path[40];
        std::snprintf(one_path, sizeof one_path, "%s%.1f", &v == &d[0] ? "; paths at " : " ", v - first);
        about += one_path;
        const double at = (v - first) / reach, power = std::pow(10.0, -(last_strongest ? 1.0 - at : at));
        const std::complex<double> a = std::polar(std::sqrt(power), kTurn * u(rng));
        sum += power;
        for (size_t i = 0; i < h.size(); ++i)
            h[i] += a * std::complex<double>(airtest::sincAt(one.data(), static_cast<long>(one.size()), static_cast<double>(i) - (v - first)));
    }
    for (std::complex<double>& v : h) v /= std::sqrt(sum);
    return h;
}

void pathsScene(size_t plan, double over_db, size_t runs, bool last_strongest, long only) {
    const OFDMParams p = ofdmOf(plan);
    const double fs = p.sample_rate;
    const Stream with(p, 1.0, true, 0, 0);
    const double cut_s = mostCutSeconds(with), seconds = std::max(12.0, 4.0 * cut_s);
    std::unique_ptr<Stream> st[2];
    size_t made[2] = {SIZE_MAX, SIZE_MAX};   // a stream serves four runs
    const std::string what = std::string(kNames[plan]) + (last_strongest ? ", six paths, the last strongest, " : ", six paths, the first strongest, ") + std::to_string(static_cast<int>(over_db)) + " dB over, " +
                             std::to_string(seconds).substr(0, 4) + " s, preambles every " + std::to_string(cut_s).substr(0, 4) + " s";
    three(what, runs, only, fs, p, false, [&](size_t run, bool pre, std::vector<const Stream*>& of) {
        std::mt19937_64 rng(7000 + 100 * plan + run);
        if (made[pre] != run / 4) {
            made[pre] = run / 4;
            st[pre] = std::make_unique<Stream>(p, seconds + cut_s, pre, std::mt19937_64(70 + plan + 100 * made[pre])() % 4096, 0);
        }
        const Stream& s = *st[pre];
        of = {&s};
        const size_t cut = static_cast<size_t>(std::uniform_real_distribution<double>(0.0, cut_s)(rng) * fs);
        cut_of_first = cut;
        late = airtest::kSincHalf;
        const double off = std::uniform_real_distribution<double>(-2.0, 2.0)(rng) * fs / static_cast<double>(p.fft_size);
        const std::vector<std::complex<double>> h = sixPaths(p.cpLength(), last_strongest, rng);
        ComplexBuf x(static_cast<size_t>(seconds * fs)), y(x.size());
        add(x, s.x, cut, off, 1.0, fs);
        for (size_t i = h.size(); i < x.size(); ++i) {
            std::complex<double> v(0.0, 0.0);
            for (size_t k = 0; k < h.size(); ++k) v += h[k] * std::complex<double>(x[i - k]);
            y[i] = ComplexSample(v);
        }
        noiseOn(y, noiseFor(s, over_db), rng);
        return y;
    });
}

// ---------------------------------------------------------------------------
// Two transmissions of one plan on one frequency
// ---------------------------------------------------------------------------

/// The weaker stands 6 dB over its loss point against the noise alone.
void twoScene(size_t plan, double apart_db, double apart_hz, size_t runs, bool goes_off, long only) {
    const OFDMParams p = ofdmOf(plan);
    const double fs = p.sample_rate;
    const Stream probe(p, 1.0, true, 0, 0);
    const double cut_s = mostCutSeconds(probe), seconds = goes_off ? 6.0 + std::max(12.0, 4.0 * cut_s) : std::max(12.0, 4.0 * cut_s);
    std::unique_ptr<Stream> a[2], b[2];
    size_t made[2] = {SIZE_MAX, SIZE_MAX};
    char what[200];
    std::snprintf(what, sizeof what, "%s, two of one plan, %g dB and %g Hz apart%s, %.1f s, preambles every %.2f s", kNames[plan], apart_db, apart_hz, goes_off ? ", the stronger off after 6 s" : "", seconds, cut_s);
    three(what, runs, only, fs, p, true, [&](size_t run, bool pre, std::vector<const Stream*>& of) {
        std::mt19937_64 rng(9000 + 100 * plan + run);
        if (made[pre] != run / 4) {
            made[pre] = run / 4;
            std::mt19937_64 of_streams(90 + plan + 100 * made[pre]);
            const uint64_t fa = of_streams() % 4096, fb = of_streams() % 4096;
            a[pre] = std::make_unique<Stream>(p, (goes_off ? 6.0 : seconds) + cut_s, pre, fa, 0);
            b[pre] = std::make_unique<Stream>(p, seconds + cut_s, pre, fb, kOther);
        }
        of = {a[pre].get(), b[pre].get()};
        std::uniform_real_distribution<double> u(0.0, 1.0);
        const size_t cut_a = static_cast<size_t>(u(rng) * cut_s * fs), cut_b = static_cast<size_t>(u(rng) * cut_s * fs);
        const double off = (4.0 * u(rng) - 2.0) * fs / static_cast<double>(p.fft_size);
        cut_of_first = cut_a;
        ComplexBuf y(static_cast<size_t>(seconds * fs));
        add(y, a[pre]->x, cut_a, off, std::polar(1.0, kTurn * u(rng)), fs, 0, goes_off ? static_cast<size_t>(6.0 * fs) : SIZE_MAX);
        add(y, b[pre]->x, cut_b, off + apart_hz, std::polar(std::pow(10.0, -0.05 * apart_db), kTurn * u(rng)), fs);
        noiseOn(y, noiseFor(*a[pre], 6.0 + apart_db), rng);
        return y;
    });
}

// ---------------------------------------------------------------------------
// A strong neighbor on the next channel
// ---------------------------------------------------------------------------

/// Two carriers of one plan as an I/Q route brings them: the wanted one at
/// 0 Hz, 10 dB over its loss point.
void neighborScene(size_t plan, double stronger_db, size_t runs, bool alone, long only) {
    const OFDMParams p = ofdmOf(plan);
    const double fs = p.sample_rate, spacing = fs / static_cast<double>(p.fft_size);
    const uint32_t device = p.sample_rate <= 12000 ? 48000 : 4 * p.sample_rate;
    const double times = static_cast<double>(device) / fs;
    const BandEdges band = occupiedBandEdgesHz(p);
    ChannelFilterRequest q;
    q.device_rate_hz = device; q.ofdm_rate_hz = p.sample_rate; q.complex_input = true;
    q.pass_edge_hz = channelPassEdgeHz(p); q.cp_samples = p.cpLength(); q.subcarrier_spacing_hz = spacing;
    q.foreign_source = StopEdgeSource::Neighbor;
    const double need = requiredRejectionDb(kMode, std::nan(""), false);
    q.required_rejection_db = q.image_required_rejection_db = need;
    q.wide_required_rejection_db = requiredWideRejectionDb(0.0);
    q.tx_image_required_rejection_db = std::max(need + static_cast<double>(channelizer::kTxImageHeadroomDb), static_cast<double>(channelizer::kMinImageRejectionDb));
    NeighborGapCheck check;
    int gap = 0;
    for (; gap < 200; ++gap) {
        q.foreign_edge_hz = band.high_hz + gap * spacing;
        check = checkNeighborGap(q, spacing);
        if (check.ok) break;
    }
    if (!check.ok) { std::printf("  %s: no gap is taken: %s\n", kNames[plan], check.refusal.c_str()); return; }
    const double center = band.high_hz + gap * spacing - band.low_hz;
    const Stream probe(p, 1.0, true, 0, 0);
    const double cut_s = mostCutSeconds(probe), seconds = std::max(12.0, 4.0 * cut_s);
    std::unique_ptr<Stream> a[2], b[2];
    size_t made[2] = {SIZE_MAX, SIZE_MAX};
    char what[240];
    std::snprintf(what, sizeof what, "%s, neighbor %g dB stronger, %d carriers of gap (rule %.1f dB, filter %.1f dB)%s, %.1f s", kNames[plan], stronger_db, gap, check.combined_db, check.rx_db,
                  alone ? ", nothing on the channel" : "", seconds);
    three(what, runs, only, fs, p, true, [&](size_t run, bool pre, std::vector<const Stream*>& of) {
        std::mt19937_64 rng(11000 + 100 * plan + run);
        if (made[pre] != run / 4) {
            made[pre] = run / 4;
            std::mt19937_64 of_streams(110 + plan + 100 * made[pre]);
            const uint64_t fa = of_streams() % 4096, fb = of_streams() % 4096;
            a[pre] = std::make_unique<Stream>(p, seconds + cut_s, pre, fa, 0);
            b[pre] = std::make_unique<Stream>(p, seconds + cut_s, pre, fb, kOther);
        }
        of = {a[pre].get(), b[pre].get()};
        std::uniform_real_distribution<double> u(0.0, 1.0);
        const size_t cut_a = static_cast<size_t>(u(rng) * cut_s * fs), cut_b = static_cast<size_t>(u(rng) * cut_s * fs);
        cut_of_first = cut_a;
        const double off_a = (0.6 * u(rng) - 0.3) * spacing, off_b = (0.6 * u(rng) - 0.3) * spacing;
        ComplexBuf air;
        const auto send = [&](const Stream& s, size_t cut, double off, double level_db, double at_hz) {
            ComplexBuf x(static_cast<size_t>(seconds * fs)), out;
            add(x, s.x, cut, off, std::polar(std::pow(10.0, 0.05 * level_db), kTurn * u(rng)), fs);
            TxChannelizerConfig tc;
            tc.filters = check.plan; tc.center_hz = at_hz; tc.complex_output = true;
            tc.short_period_samples = p.fft_size / 4; tc.fft_size = p.fft_size; tc.ramp_s = 0.0;
            TxChannelizer tx(tc);
            tx.process(x.data(), x.size(), out);
            if (air.size() < out.size()) air.resize(out.size());
            for (size_t i = 0; i < out.size(); ++i) air[i] += out[i];
        };
        if (!alone) send(*a[pre], cut_a, off_a, 0.0, 0.0);
        send(*b[pre], cut_b, off_b, stronger_db, run % 2 ? -center : center);
        noiseOn(air, times * noiseFor(*a[pre], 10.0), rng);
        RxChannelizerConfig rc;
        rc.filters = check.plan; rc.complex_input = true; rc.symbol_samples = p.symbolLength(); rc.start_wide = false;
        rc.agc.min_gain_db = rc.agc.max_gain_db = 0.f;   // the engine holds the gain through a lock
        RxChannelizer chan(rc);
        ComplexBuf y, part;
        const size_t block = device / 100;
        for (size_t at = 0; at < air.size(); at += block) {
            chan.process(air.data() + at, std::min(block, air.size() - at), part);
            y.insert(y.end(), part.begin(), part.end());
        }
        return y;
    });
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    const auto number = [&](int i, double other) { return argc > i ? std::atof(argv[i]) : other; };
    const size_t plan = static_cast<size_t>(number(2, 0.0));
    if (plan >= kPlans) return 2;
    all_runs = std::getenv("ALL_RUNS") != nullptr;
    bare_only = std::getenv("BARE_ONLY") != nullptr;
    if (const char* n = std::getenv("PATHS")) path_count = std::max<size_t>(1, static_cast<size_t>(std::atoi(n)));
    if (what == "paths" || what == "paths_last") pathsScene(plan, number(3, 15.0), static_cast<size_t>(number(4, 8.0)), what == "paths_last", static_cast<long>(number(5, -1.0)));
    else if (what == "two" || what == "two_off") twoScene(plan, number(3, 6.0), number(4, 0.0), static_cast<size_t>(number(5, 8.0)), what == "two_off", static_cast<long>(number(6, -1.0)));
    else if (what == "neighbor" || what == "neighbor_alone") neighborScene(plan, number(3, 30.0), static_cast<size_t>(number(4, 8.0)), what == "neighbor_alone", static_cast<long>(number(5, -1.0)));
    else if (what == "check_paths") {
        bare_only = all_runs = true;
        size_t deaf = 0, wrong = 0;
        for (const bool last : {false, true}) {
            pathsScene(plan, 15.0, 24, last, -1);
            deaf += std::max(bare_sums.never, bare_sums.deaf);
            wrong += bare_sums.bad + bare_sums.twice;
        }
        const size_t may = static_cast<size_t>(number(3, 0.0));
        std::printf("  %zu of 48 runs hear nothing in the end, %zu may; %zu wrong packets\n", deaf, may, wrong);
        return deaf > may || wrong > 0;
    } else return 2;
    return 0;
}
