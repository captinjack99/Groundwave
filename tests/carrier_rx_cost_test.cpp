// What the receiver costs in cases that can last, and its longest tick, with the
// search without preambles off and on (CarrierLinkConfig::search_without_preamble).
//
//   carrier_rx_cost_test cost P SECONDS RUNS [CASE [off | on [whole]]]
//       CASE: noise   nothing but noise
//             joined  noise, then a station from the middle of a frame on, no preambles
//             pre     the same with preambles
//             foreign a station of a plan with another symbol length
//             like    one with the same symbol length and other pilots: it never aligns
//             word    pilots of this plan that never say a word
//             sunk    a lock whose station sinks to 12 dB under the loss point, no preambles
//             sunkpre the same with preambles
//             other   a lock whose station gives way after 2 s to another one, on
//                     another timing and carrier, no preambles
//       All of them without one. The receiver is called as the engine calls it
//       (AudioEngine::processCarrierRx): a tick brings 10 ms of samples and makes
//       up to four calls of one frame each, the first that decodes none being the
//       last. "whole": one call a tick, without a limit. Of each tick the least of
//       RUNS runs counts, in processor time of the thread. The first packet comes
//       in the tick of the input time given; "out" is when a receiver that is
//       still at work on the ticks before would have handed it on.
//   carrier_rx_cost_test digest P SECONDS
//       The digests alone, one run each, one call a tick without a limit. They
//       cover state, statistics, and packets after every tick: two builds with the
//       same digest have done the same at the same tick.
//   carrier_rx_cost_test check P SECONDS
//       Both ways of calling must lead to the same locks, attempts, and packets,
//       and the first packet may come 0.1 s later as the engine calls.

#include "carrier_link_test_common.hpp"
#include "pilot_start_common.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <ctime>
#endif

using namespace cltest;
using namespace pilotstart;

namespace {

using ull = unsigned long long;
constexpr uint8_t kMode = 48;

/// Processor time this thread has used, in milliseconds. The cycles of a thread
/// are counted at the rate of the time stamp counter, and the usual thread times
/// of Windows are too coarse for one call.
double threadMs() {
#ifdef _WIN32
    static const double per_ms = [] {
        const auto t0 = std::chrono::steady_clock::now();
        const unsigned long long c0 = __rdtsc();
        while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(200)) {}
        const unsigned long long c1 = __rdtsc();
        return static_cast<double>(c1 - c0) / std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    }();
    ULONG64 cycles = 0;
    QueryThreadCycleTime(GetCurrentThread(), &cycles);
    return static_cast<double>(cycles) / per_ms;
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

double spacing(const OFDMParams& p) { return static_cast<double>(p.sample_rate) / static_cast<double>(p.fft_size); }

airtest::SignalConfig signalOf(const OFDMParams& p, bool preambles) {
    airtest::SignalConfig sc;
    sc.ofdm = p; sc.mode = kMode; sc.fill_bytes = 16384; sc.preambles = preambles; sc.first_frame = 9;
    sc.preamble_long_syms = configOf(p, false).air.preamble_long_syms;
    return sc;
}

/// At least `n` samples of a station, noiseless.
ComplexBuf station(const airtest::SignalConfig& sc, size_t n) {
    airtest::Signal s(sc);
    ComplexBuf x;
    while (x.size() < n) s.appendFrames(8, x);
    return x;
}

/// A plan whose symbols are as long and whose pilots stand elsewhere.
OFDMParams likeOf(size_t plan) {
    if (plan == 3) return ofdmOf(5);
    if (plan == 5) return ofdmOf(3);
    OFDMParams q = ofdmOf(plan);
    q.explicit_runs.clear();
    q.target_bw_hz = 0.7f * (q.target_bw_hz > 0.f ? q.target_bw_hz : 0.8f * static_cast<float>(q.sample_rate));
    return q;
}

/// A signal with this plan's pilots and the word another one in every symbol.
ComplexBuf wordless(const CarrierLinkConfig& cfg, size_t samples, std::mt19937_64& rng) {
    std::vector<std::unique_ptr<airtest::Signal>> sigs;
    for (uint8_t mode = 0; mode < 64 && sigs.size() < 8; ++mode) {
        if (!carrierModeProblem(cfg, mode).empty()) continue;
        airtest::SignalConfig sc;
        sc.ofdm = cfg.ofdm; sc.mode = mode; sc.preambles = false;
        sigs.push_back(std::make_unique<airtest::Signal>(sc));
    }
    const size_t Ls = sigs[0]->symbolSamples();
    ComplexBuf x;
    std::vector<ComplexBuf> all(sigs.size());
    while (x.size() < samples) {
        for (size_t i = 0; i < sigs.size(); ++i) { all[i].clear(); sigs[i]->appendFrames(8, all[i]); }
        for (size_t at = 0; at < all[0].size(); at += Ls) {
            const ComplexBuf& one = all[std::uniform_int_distribution<size_t>(0, sigs.size() - 1)(rng)];
            x.insert(x.end(), one.begin() + static_cast<std::ptrdiff_t>(at), one.begin() + static_cast<std::ptrdiff_t>(at + Ls));
        }
    }
    x.resize(samples);
    return x;
}

struct Scene {
    ComplexBuf y;
    bool bare = false;      ///< the receiver expects no preambles
    bool locked = false;    ///< it begins with a lock, given by the test
    size_t from = 0;        ///< first call that counts for the share
};

const char* const kCases[] = {"noise", "joined", "pre", "foreign", "like", "word", "sunk", "sunkpre", "other"};

Scene sceneOf(const std::string& what, size_t plan, double seconds) {
    const OFDMParams p = ofdmOf(plan);
    const size_t n = static_cast<size_t>(seconds * p.sample_rate);
    const double hz = 0.7 * spacing(p), loss = static_cast<double>(linkModeLossPointDb(kMode));
    std::mt19937_64 rng(77 + plan);
    Scene s;
    const airtest::SignalConfig own = signalOf(p, what == "pre" || what == "sunkpre");
    const double noise0 = noiseAt0dB(own), noise = noise0 * std::pow(10.0, -0.1 * (loss + 6.0));
    if (what == "noise") {
        s.y = heard(ComplexBuf(n), p, Channel::Still, 0.0, noise0, rng);
    } else if (what == "joined" || what == "pre") {
        // It comes on in the middle of a frame, 2.3 s in.
        const size_t quiet = static_cast<size_t>(2.3 * p.sample_rate), cut = carrierFrameSamples(configOf(p, false)) * 5 / 2;
        ComplexBuf x = station(own, n - quiet + cut);
        ComplexBuf z(quiet);
        z.insert(z.end(), x.begin() + static_cast<std::ptrdiff_t>(cut), x.begin() + static_cast<std::ptrdiff_t>(cut + n - quiet));
        s.y = heard(z, p, Channel::Still, hz, noise, rng);
        s.bare = what == "joined";
    } else if (what == "foreign" || what == "like") {
        static const size_t other[kPlans] = {2, 0, 3, 2, 5, 6, 5, 8, 7, 10, 9};
        const airtest::SignalConfig sc = signalOf(what == "like" ? likeOf(plan) : ofdmOf(other[plan]), true);
        ComplexBuf x = station(sc, n);
        x.resize(n);
        s.y = heard(x, p, Channel::Still, 0.0, 0.05 * noiseAt0dB(sc), rng);
    } else if (what == "word") {
        s.y = heard(wordless(configOf(p, false), n, rng), p, Channel::Still, 1.3 * spacing(p), 0.05 * noise0, rng);
        s.bare = true;
    } else if (what == "other") {
        const size_t change = 2 * static_cast<size_t>(p.sample_rate), cut = carrierFrameSamples(configOf(p, false)) * 7 / 3;
        ComplexBuf x = station(own, n + cut);
        const double turn = 6.283185307179586 * 1.6 * spacing(p) / static_cast<double>(p.sample_rate);
        for (size_t i = change; i < n; ++i)
            x[i] = ComplexSample(std::complex<double>(x[i + cut]) * std::polar(1.0, std::fmod(turn * static_cast<double>(i), 6.283185307179586)));
        x.resize(n);
        s.y = heard(x, p, Channel::Still, hz, noise, rng);
        s.bare = s.locked = true;
    } else {
        ComplexBuf x = station(own, n);
        x.resize(n);
        const float g = static_cast<float>(std::pow(10.0, -18.0 / 20.0));
        for (size_t i = 2 * static_cast<size_t>(p.sample_rate); i < n; ++i) x[i] *= g;
        s.y = heard(x, p, Channel::Still, hz, noise, rng);
        s.bare = what == "sunk";
        s.locked = true;
        s.from = std::min<size_t>(1200, static_cast<size_t>(50.0 * seconds));   // 10 s after it has sunk
    }
    return s;
}

struct Digest {
    uint64_t h = 1469598103934665603ull;
    void add(uint64_t v) { for (int i = 0; i < 8; ++i) { h ^= (v >> (8 * i)) & 0xff; h *= 1099511628211ull; } }
};

struct Counts { uint64_t locks = 0, lost = 0, attempts = 0, failed = 0, moves = 0, looks = 0, pre = 0; };

Counts countsOf(const CarrierRx& rx) {
    const CarrierRxStats& s = rx.stats();
    Counts c;
    c.locks = s.acquisitions; c.lost = s.locks_lost; c.attempts = s.air_attempts; c.moves = s.lock_moves; c.looks = s.looks; c.pre = s.acq_attempts;
    for (const uint64_t f : s.air_failed) c.failed += f;
    return c;
}

/// The largest entries of `ms`, one for each tick, and when they were.
void printLongest(const char* name, const std::vector<double>& ms, size_t show) {
    std::vector<size_t> order(ms.size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = i;
    show = std::min(show, order.size());
    std::partial_sort(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(show), order.end(), [&](size_t a, size_t b) { return ms[a] > ms[b]; });
    std::printf(", %s", name);
    for (size_t j = 0; j < show; ++j) std::printf(" %.1f ms (%.2f s)", ms[order[j]], 0.01 * static_cast<double>(order[j]));
}

constexpr size_t kCallsPerTick = 4;   // AudioEngine::MAX_FRAMES_PER_TICK

struct Outcome { Counts c; uint64_t confirmed = 0, content = 0; size_t packets = 0, first = 0; };

Outcome run(const std::string& what, size_t plan, const Scene& s, bool search, int runs, bool digest_only, bool whole) {
    const OFDMParams p = ofdmOf(plan);
    const size_t part = p.sample_rate / 100, none = std::numeric_limits<size_t>::max();
    std::vector<double> best, best_call;
    size_t first = none;   // tick of the first packet
    Digest content;        // of the packets alone
    std::vector<Counts> after;
    Digest d;
    Counts c;
    size_t packets = 0;
    uint64_t confirmed = 0;
    for (int r = 0; r < runs; ++r) {
        CarrierRx rx(configOf(p, search));
        if (s.bare) {
            CarrierRx::TrackingForTest t;
            t.no_preambles = true;
            rx.setTrackingForTest(t);
        }
        if (s.locked) {
            const CarrierLinkConfig& cfg = rx.config();
            uint64_t at = carrierFrameSamples(cfg);
            for (uint32_t i = 0; !s.bare && i <= 1; ++i)
                if ((9 + i) % 64 % cfg.air.preamble_every_frames == 0) at += carrierPreambleSamples(cfg);
            rx.setPlaceForTest(at, 0.7 * spacing(p), airWordEncode(kMode, 0), 10);
        }
        size_t i = 0;
        for (size_t at = 0; at < s.y.size(); at += part, ++i) {
            double ms = 0.0, call_ms = 0.0;
            size_t n = std::min(part, s.y.size() - at);
            for (size_t k = 0; k < (whole ? 1 : kCallsPerTick); ++k) {
                const double t0 = threadMs();
                const size_t decoded = whole ? rx.process(s.y.data() + at, n) : rx.process(s.y.data() + at, n, 1);
                const double one = threadMs() - t0;
                n = 0;
                ms += one;
                call_ms = std::max(call_ms, one);
                const std::vector<CarrierRxFrame> frames = rx.takeFrames();
                LinkPacket q;
                while (rx.pop(q)) {
                    if (r > 0) continue;
                    ++packets;
                    if (first == none) first = i;
                    for (const uint8_t b : q.data) { d.add(b); content.add(b); }
                }
                if (r == 0)
                    for (const CarrierRxFrame& f : frames) {
                        d.add(f.counter); d.add(f.stream.decoded); d.add(f.stream.failed);
                        d.add(static_cast<uint64_t>(std::llround(1e3 * static_cast<double>(f.snr_db))));
                    }
                if (decoded == 0) break;
            }
            if (i == best.size()) { best.push_back(ms); best_call.push_back(call_ms); }
            else { best[i] = std::min(best[i], ms); best_call[i] = std::min(best_call[i], call_ms); }
            if (r > 0) continue;
            const CarrierRxStats& st = rx.stats();
            const CarrierAcquireInfo info = rx.acquisition();
            for (const uint64_t v : {static_cast<uint64_t>(rx.state()), st.acquisitions, st.locks_lost, st.acq_attempts, st.air_attempts, st.air_locks, st.air_dropped,
                                     st.air_refused_places, st.air_moves, st.air_same, st.lock_moves, st.looks, st.looks_same, st.looks_failed, st.offset_refused,
                                     st.trial_restarts, st.codewords, st.codewords_ok, st.frames, info.at_word, info.at_counter, info.at_confirmed})
                d.add(v);
            for (const uint64_t f : st.air_failed) d.add(f);
            for (const uint64_t f : st.acq_failed) d.add(f);
            after.push_back(countsOf(rx));
        }
        rx.process(nullptr, 0);   // what the last ticks have left
        LinkPacket q;
        while (rx.pop(q)) {
            if (r > 0) continue;
            ++packets;
            for (const uint8_t b : q.data) content.add(b);
        }
        c = countsOf(rx);
        confirmed = rx.acquisition().at_confirmed;
    }
    std::printf("%-15s %-8s %-3s ", kNames[plan], what.c_str(), search ? "on" : "off");
    if (!digest_only) {
        double sum = 0.0;
        for (size_t i = s.from; i < best.size(); ++i) sum += best[i];
        const size_t over = static_cast<size_t>(std::count_if(best.begin(), best.end(), [](double v) { return v > 10.0; }));
        std::printf("%6.2f %%, over 10 ms %zu", 10.0 * sum / static_cast<double>(best.size() - s.from), over);
        printLongest("tick", best, 2);
        printLongest("call", best_call, 1);
        if (first != none) {
            double out = 0.0;   // ms; the tick of the samples up to 10 (i + 1) ms cannot begin before that
            for (size_t i = 0; i <= first; ++i) out = std::max(out, 10.0 * static_cast<double>(i + 1)) + best[i];
            std::printf(", first packet %.2f s out %.3f s", 0.01 * static_cast<double>(first + 1), 1e-3 * out);
        }
        std::printf(" | ");
    }
    std::printf("locks %llu lost %llu, by preamble %llu, attempts %llu failed %llu, looks %llu, moves %llu, packets %zu %08llx, digest %016llx\n", static_cast<ull>(c.locks), static_cast<ull>(c.lost),
                static_cast<ull>(c.pre), static_cast<ull>(c.attempts), static_cast<ull>(c.failed), static_cast<ull>(c.looks), static_cast<ull>(c.moves), packets,
                static_cast<ull>(content.h & 0xffffffffull), static_cast<ull>(d.h));
    std::fflush(stdout);
    return {c, confirmed, content.h, packets, first};
}

/// The two ways of calling against each other. False: they differ.
bool sameBothWays(const std::string& what, size_t plan, const Scene& s) {
    const Outcome a = run(what, plan, s, true, 1, true, true), b = run(what, plan, s, true, 1, true, false);
    const bool same = a.c.locks == b.c.locks && a.c.lost == b.c.lost && a.c.pre == b.c.pre && a.c.attempts == b.c.attempts && a.c.failed == b.c.failed &&
                      a.c.looks == b.c.looks && a.c.moves == b.c.moves && a.confirmed == b.confirmed && a.packets == b.packets && a.content == b.content;
    const bool soon = a.packets == 0 || b.first <= a.first + 10;
    if (!same) std::printf("FAIL %s: the two ways of calling lead to different outcomes\n", what.c_str());
    if (!soon) std::printf("FAIL %s: the first packet comes in tick %zu, and in tick %zu without a limit\n", what.c_str(), b.first, a.first);
    return same && soon;
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    const size_t plan = argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 0;
    const double seconds = argc > 3 ? std::atof(argv[3]) : 0.0;
    const bool check = what == "check", digest = check || what == "digest";
    const int runs = digest ? 1 : argc > 4 ? std::atoi(argv[4]) : 0;
    const std::string only = !digest && argc > 5 ? argv[5] : "", which = !digest && argc > 6 ? argv[6] : "";
    const bool whole = digest || (argc > 7 && std::string(argv[7]) == "whole");
    if ((!digest && what != "cost") || plan >= kPlans || seconds < 4.0 || runs < 1) return 2;
    size_t checked = 0, good = 0;
    for (const char* c : kCases) {
        if (!only.empty() && only != c) continue;
        Scene s;
        try {
            s = sceneOf(c, plan, seconds);
        } catch (const std::exception& e) {
            std::printf("%-15s %-8s no such signal: %s\n", kNames[plan], c, e.what());
            continue;
        }
        if (check) {
            ++checked;
            good += sameBothWays(c, plan, s);
            continue;
        }
        for (const bool search : {false, true})
            if (which.empty() || which == (search ? "on" : "off")) run(c, plan, s, search, runs, digest, whole);
    }
    if (check) std::printf("%s: %zu of %zu scenes the same\n", kNames[plan], good, checked);
    return check && (checked == 0 || good != checked) ? 1 : 0;
}
