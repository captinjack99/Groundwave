// What a receiver is given besides its station: a signal that stops, tones and
// clicks, damaged samples, and holes that are told, with the search without
// preambles and without it.
//
//   scenes_input_test stop  P [RUNS [ONLY]]   the signal stops for 10 s, then it goes on, or another station begins
//   scenes_input_test cold  P [RUNS [ONLY]]   quiet of three levels, then a station
//   scenes_input_test other P [RUNS [ONLY]]   60 s of a tone, clicks, or hum, then a station beside it
//   scenes_input_test bad   P [RUNS [ONLY]]   gain steps, clipping, clicks, samples that are no numbers
//   scenes_input_test holes P [RUNS [ONLY]]   samples missing, told with their number and without
//   scenes_input_test modes P [RUNS [ONLY]]   the modes of the lowest rates at 1 dB over their loss point
//   scenes_input_test weak  P [RUNS [ONLY]]   a layered mode of which only the strong layer decodes
//   scenes_input_test notch P [RUNS [ONLY]]   a plan with a notch in its band
// P: 0 to 10 (pilot_start_common.hpp). ONLY: the scenes whose name holds it.
//
// Every scene goes to three receivers in calls of 10 ms: "old", without the
// search and with preambles in the signal, "new", with the search and the same
// samples, and "bare", with the search and a signal without preambles.
#include "carrier_link_test_common.hpp"
#include "pilot_start_common.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <unordered_set>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <time.h>
#endif

using namespace cltest;
using namespace pilotstart;

namespace {

using ull = unsigned long long;
constexpr uint32_t kOther = 1000000;   ///< first packet of the second station
constexpr double   kTurn = 6.283185307179586;

/// Processor time of this thread, in ms.
double cpuMs() {
#ifdef _WIN32
    static const double per_ms = [] {
        // The most of several stretches: in some of them the thread has to wait.
        double most = 0.0;
        for (int i = 0; i < 40; ++i) {
            ULONG64 a = 0, b = 0;
            const auto t = std::chrono::steady_clock::now();
            QueryThreadCycleTime(GetCurrentThread(), &a);
            while (std::chrono::steady_clock::now() - t < std::chrono::milliseconds(3)) {}
            QueryThreadCycleTime(GetCurrentThread(), &b);
            most = std::max(most, static_cast<double>(b - a) / std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count());
        }
        return most;
    }();
    ULONG64 c = 0;
    QueryThreadCycleTime(GetCurrentThread(), &c);
    return static_cast<double>(c) / per_ms;
#else
    timespec t{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return 1e3 * static_cast<double>(t.tv_sec) + 1e-6 * static_cast<double>(t.tv_nsec);
#endif
}

/// One station's samples without noise, made as far as they are asked for.
class Station {
public:
    Station(const OFDMParams& ofdm, uint8_t mode, bool preambles, uint64_t first_frame, uint32_t first_packet)
        : ofdm_(ofdm), mode_(mode), pre_(preambles), next_(first_packet) {
        airtest::SignalConfig sc;
        sc.ofdm = ofdm; sc.mode = mode; sc.preambles = preambles; sc.first_frame = first_frame;
        sc.first_packet = first_packet; sc.fill_bytes = 65536;
        CarrierModes m;
        m.declared = {mode};
        cfg_ = makeCarrierLinkConfig(ofdm, m);
        cfg_.tx_mode = mode;
        sc.preamble_long_syms = cfg_.air.preamble_long_syms;
        if (mode < kLinkModeLayeredFrom) {
            sig_ = std::make_unique<airtest::Signal>(sc);
            noise0_ = noiseAt0dB(sc);
        } else {
            tx_ = std::make_unique<CarrierTx>(cfg_);
            if (!preambles) tx_->setPreamblesForTest(false);
            noise0_ = sigma2For(cfg_, 0.0);
        }
    }
    const CarrierLinkConfig& config() const { return cfg_; }
    const ComplexBuf& upTo(size_t n) {
        while (x_.size() < n) {
            if (sig_) { sig_->appendFrames(8, x_); continue; }
            for (int layer = 0; layer < 2; ++layer)
                while (tx_->queuedBytes(layer) < 2 * tx_->framePayloadBytes() + 400) {
                    const LinkPacket k = airtest::testPacket(next_++);
                    if (!tx_->push(k.stream, k.data.data(), k.data.size(), 0, layer)) break;
                }
            tx_->emitFrame(x_);
        }
        return x_;
    }
    double frameSamples() const { return static_cast<double>(carrierFrameSamples(cfg_)); }
    double noise(double over_db) const { return noise0_ * std::pow(10.0, -0.1 * (static_cast<double>(linkModeLossPointDb(mode_)) + over_db)); }
    double power() {
        if (!(power_ > 0.0)) power_ = meanPower(upTo(static_cast<size_t>(4.0 * frameSamples())));
        return power_;
    }
private:
    OFDMParams ofdm_;
    uint8_t mode_;
    bool pre_;
    uint32_t next_;
    CarrierLinkConfig cfg_;
    std::unique_ptr<airtest::Signal> sig_;
    std::unique_ptr<CarrierTx> tx_;
    ComplexBuf x_;
    double noise0_ = 1.0, power_ = 0.0;
};

struct Hole { size_t at; uint64_t told; };

/// What a receiver is given.
struct Input {
    ComplexBuf y;
    std::vector<Hole> holes;   ///< samples missing before y[at]
    size_t mark = 0;           ///< from here on the station is there and whole
    bool   other = false;      ///< and is the second one
};

/// The three receivers' stations and the choices of one run.
struct Bench {
    OFDMParams ofdm;
    uint8_t mode = 48;
    double over_db = 3.0;
    double fs = 1.0;
    std::unique_ptr<Station> st[2][2];   ///< [preambles][second station]
    std::mt19937_64 rng;                 ///< of the run, begun alike for the three receivers
    size_t join[2] = {0, 0};
    double hz[2] = {0.0, 0.0};

    Bench(const OFDMParams& o, uint8_t m, double over) : ofdm(o), mode(m), over_db(over), fs(o.sample_rate) {
        for (const bool pre : {false, true})
            for (const bool second : {false, true})
                st[pre][second] = std::make_unique<Station>(o, m, pre, second ? 41 : 5, second ? kOther : 0);
    }
    size_t n(double s) const { return static_cast<size_t>(std::max(0.0, s) * fs); }
    double frameS() const { return st[0][0]->frameSamples() / fs; }
    double uni(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
    double bandHz() const {   // half the band
        int top = 0;
        for (const CarrierRun& q : computeAllocation(ofdm).runs)
            top = std::max({top, std::abs(q.first_freq), std::abs(q.first_freq + static_cast<int>(q.count) - 1)});
        return static_cast<double>(top) * fs / static_cast<double>(ofdm.fft_size);
    }
    void begin(uint64_t seed) {
        rng.seed(seed);
        for (int k = 0; k < 2; ++k) {
            join[k] = static_cast<size_t>(uni(0.0, 40.0) * st[0][0]->frameSamples());
            hz[k] = uni(-3.0, 3.0) * fs / static_cast<double>(ofdm.fft_size);
        }
    }
    /// The station's samples whose own clock reads i for y[i], onto y[from, to).
    void station(Input& in, bool pre, size_t from, size_t to, bool second = false, double gain_db = 0.0) {
        if (in.y.size() < to) in.y.resize(to);
        const ComplexBuf& x = st[pre][second]->upTo(join[second] + to);
        const double g = std::pow(10.0, 0.05 * gain_db);
        for (size_t i = from; i < to; ++i)
            in.y[i] += ComplexSample(std::polar(g, kTurn * std::fmod(hz[second] * static_cast<double>(i) / fs, 1.0)) * std::complex<double>(x[join[second] + i]));
    }
    double noisePower() const { return st[0][0]->noise(over_db); }
    void noise(Input& in, size_t from, size_t to, double gain_db = 0.0) {
        if (in.y.size() < to) in.y.resize(to);
        std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(0.5 * noisePower() * std::pow(10.0, 0.1 * gain_db))));
        for (size_t i = from; i < to; ++i) { const float re = g(rng), im = g(rng); in.y[i] += ComplexSample(re, im); }
    }
};

/// What came out of one receiver.
struct Out {
    double first = -1.0;      ///< seconds from the mark to the first packet; below 0: none
    double gap = 0.0;         ///< longest time without a packet from the mark on
    double idle = 0.0;        ///< longest time Locked without a packet
    bool   stuck = false;     ///< Locked at the end, nothing in the last third
    bool   held = false;      ///< Locked at the mark with nothing for a second and a frame
    bool   deaf = false;      ///< not Locked at the end
    size_t packets = 0, wrong = 0, twice = 0;
    double call_ms = 0.0;
    double early_idle = 0.0;  ///< longest time Locked without a packet before the mark
    uint64_t early_locks = 0, early_tries = 0;
    CarrierRxStats s;
};

enum Kind { Old = 0, New = 1, Bare = 2 };
const char* const kKind[3] = {"old", "new", "bare"};

bool verbose = false, frames_too = false;
long one_run = -1;

uint64_t tries(const CarrierRxStats& s) { return s.air_attempts + s.acq_attempts; }

Out hear(Bench& b, const Input& in, Kind kind) {
    CarrierLinkConfig cfg = b.st[kind != Bare][0]->config();
    cfg.search_without_preamble = kind != Old;
    CarrierRx rx(cfg);
    if (kind == Bare) { CarrierRx::TrackingForTest t; t.no_preambles = true; rx.setTrackingForTest(t); }
    Out o;
    std::unordered_set<uint32_t> seen;
    const size_t part = b.n(0.010), last_third = in.mark + (in.y.size() - in.mark) * 2 / 3;
    size_t hole = 0, late = 0, last = 0, since = 0, last_any = 0;
    CarrierRxState was = CarrierRxState::Searching;
    bool marked = false;
    std::string told;
    for (size_t k = 0; k < in.y.size();) {
        while (hole < in.holes.size() && in.holes[hole].at == k) { rx.notifySamplesLost(in.holes[hole].told); ++hole; }
        size_t m = std::min(part, in.y.size() - k);
        if (hole < in.holes.size()) m = std::min(m, in.holes[hole].at - k);
        if (!marked && k >= in.mark) {
            marked = true;
            o.held = rx.state() == CarrierRxState::Locked && static_cast<double>(k - std::max(last_any, since)) > (1.0 + 2.0 * b.frameS()) * b.fs;
            o.early_locks = rx.stats().acquisitions + rx.stats().lock_moves;
            o.early_tries = tries(rx.stats());
            o.early_idle = o.idle;
            last = k;
        }
        for (size_t give = m;;) {
            const double t0 = cpuMs();
            const size_t cut = rx.process(in.y.data() + k, give, 1);
            o.call_ms = std::max(o.call_ms, cpuMs() - t0);
            give = 0;
            LinkPacket p;
            while (rx.pop(p)) {
                const uint32_t id = airtest::testPacketId(p);
                const LinkPacket sent = airtest::testPacket(id);
                last_any = k + m;
                if (sent.data != p.data || sent.stream != p.stream) { ++o.wrong; continue; }
                if (!seen.insert(id).second) ++o.twice;
                ++o.packets;
                if (k + m > last_third) ++late;
                if (k + m <= in.mark || (in.other && id < kOther)) continue;
                if (o.first < 0.0) o.first = static_cast<double>(k + m - in.mark) / b.fs;
                o.gap = std::max(o.gap, static_cast<double>(k + m - last) / b.fs);
                last = k + m;
            }
            if (cut == 0) break;
        }
        k += m;
        for (const CarrierRxFrame& f : rx.takeFrames())
            if (frames_too) std::printf("        %s %7.2f s: frame %u, word %d, power %.3g, snr %.1f dB, cfo %.1f Hz, decoded %u, failed %u\n", kKind[kind], (static_cast<double>(k) - static_cast<double>(in.mark)) / b.fs,
                                        static_cast<unsigned>(f.counter), f.word_ok ? 1 : 0, static_cast<double>(f.power), static_cast<double>(f.snr_db), static_cast<double>(rx.cfoHz()), static_cast<unsigned>(f.stream.decoded), static_cast<unsigned>(f.stream.failed));
        const CarrierRxState now = rx.state();
        if (now == CarrierRxState::Locked && was != now) since = k;
        if (now == CarrierRxState::Locked) o.idle = std::max(o.idle, static_cast<double>(k - std::max(since, last_any)) / b.fs);
        if (verbose && now != was) std::printf("      %s %7.2f s: %s, loss %d\n", kKind[kind], (static_cast<double>(k) - static_cast<double>(in.mark)) / b.fs,
                                               now == CarrierRxState::Locked ? "locked" : now == CarrierRxState::Acquiring ? "acquiring" : "searching", static_cast<int>(rx.lastLockLoss()));
        if (verbose) {
            const CarrierRxStats& s = rx.stats();
            const CarrierRx::SearchStatsForTest q = rx.searchStatsForTest();
            char line[300];
            int n = std::snprintf(line, sizeof line, "tries %llu, returns %llu, dropped %llu, same %llu, refused %llu, starts %llu, gates %llu, reads %llu, aligned %llu, failed", static_cast<ull>(s.air_attempts), static_cast<ull>(s.air_returns),
                                  static_cast<ull>(s.air_dropped), static_cast<ull>(s.air_same), static_cast<ull>(s.air_refused_places), static_cast<ull>(q.starts), static_cast<ull>(q.gates), static_cast<ull>(q.reads), static_cast<ull>(q.alignments));
            for (size_t f = 0; f < std::size(s.air_failed); ++f) if (s.air_failed[f]) n += std::snprintf(line + n, sizeof line - static_cast<size_t>(n), " %zu:%llu", f, static_cast<ull>(s.air_failed[f]));
            if (told != line) { told = line; std::printf("      %s %7.2f s:   %s\n", kKind[kind], (static_cast<double>(k) - static_cast<double>(in.mark)) / b.fs, line); }
        }
        was = now;
    }
    o.gap = std::max(o.gap, static_cast<double>(in.y.size() - last) / b.fs);
    o.stuck = was == CarrierRxState::Locked && late == 0;
    o.deaf = was != CarrierRxState::Locked;
    o.s = rx.stats();
    return o;
}

double at(std::vector<double> v, double q) {
    if (v.empty()) return -1.0;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, static_cast<size_t>(q * static_cast<double>(v.size())))];
}

struct Sum {
    size_t never = 0, stuck = 0, held = 0, deaf = 0, packets = 0, wrong = 0, twice = 0;
    std::vector<double> first, gap;
    double idle = 0.0, early_idle = 0.0, call_ms = 0.0;
    uint64_t lost = 0, moves = 0, tries = 0, early_locks = 0, early_tries = 0, rejected = 0;
    void add(const Out& o) {
        never += o.first < 0.0; stuck += o.stuck; held += o.held; deaf += o.deaf; packets += o.packets; wrong += o.wrong; twice += o.twice;
        if (o.first >= 0.0) first.push_back(o.first);
        gap.push_back(o.gap);
        idle = std::max(idle, o.idle); early_idle = std::max(early_idle, o.early_idle); call_ms = std::max(call_ms, o.call_ms);
        lost += o.s.locks_lost; moves += o.s.lock_moves; tries += ::tries(o.s); early_locks += o.early_locks; early_tries += o.early_tries;
        rejected += o.s.samples_rejected;
    }
};

using Make = std::function<Input(Bench&, bool pre, size_t run)>;

std::string only;
size_t flagged = 0, scenes = 0;

void scene(Bench& b, const std::string& plan, const std::string& name, size_t runs, uint64_t seed, const Make& make) {
    if (!only.empty() && name.find(only) == std::string::npos) return;
    Sum s[3];
    for (size_t i = one_run < 0 ? 0 : static_cast<size_t>(one_run); i < runs && (one_run < 0 || i == static_cast<size_t>(one_run)); ++i) {
        for (const Kind kind : {Old, New, Bare}) {
            b.begin(seed * 1000 + i);
            const Input in = make(b, kind != Bare, i);
            const Out o = hear(b, in, kind);
            if (verbose) std::printf("    %s run %zu (mark %.2f s): first %.2f, gap %.2f, idle %.2f, %s%s%zu packets, locks %llu, lost %llu, moves %llu\n", kKind[kind], i, static_cast<double>(in.mark) / b.fs, o.first, o.gap, o.idle, o.stuck ? "STUCK, " : "",
                                     o.deaf ? "not locked, " : "", o.packets, static_cast<ull>(o.s.acquisitions), static_cast<ull>(o.s.locks_lost), static_cast<ull>(o.s.lock_moves));
            if (verbose) std::printf("      codewords decoded: strong layer %llu of %llu, weak %llu of %llu\n", static_cast<ull>(o.s.layer[0].decoded), static_cast<ull>(o.s.layer[0].codewords),
                                     static_cast<ull>(o.s.layer[1].decoded), static_cast<ull>(o.s.layer[1].codewords));
            s[kind].add(o);
        }
    }
    std::string why;
    for (const Kind kind : {New, Bare}) {
        const Sum& a = s[Old]; const Sum& c = s[kind];
        const auto say = [&](const char* w) { why += std::string(" ") + kKind[kind] + ":" + w; };
        if (c.never > a.never) say("never");
        if (c.stuck > a.stuck) say("stuck");
        if (c.held > a.held && name.find("dead lock") == std::string::npos) say("held");
        if (c.wrong > a.wrong) say("wrong");
        if (c.twice > a.twice) say("twice");
        if (at(c.first, 0.5) > at(a.first, 0.5) + 1.0 + b.frameS() && !a.first.empty()) say("slow");
        if (at(c.gap, 1.0) > at(a.gap, 1.0) + 2.0 + b.frameS()) say("gap");
        if (c.packets * 10 < a.packets * 9) say("fewer");
        if (c.early_idle > a.early_idle + 5.0) say("idle");
        if (c.lost > a.lost + runs) say("losses");
    }
    ++scenes;
    flagged += !why.empty();
    std::printf("%s %s | %s |", why.empty() ? " " : "*", plan.c_str(), name.c_str());
    for (const Kind kind : {Old, New, Bare}) {
        const Sum& c = s[kind];
        std::printf(" %s nv%zu st%zu hd%zu %.1f/%.1f g%.1f id%.0f L%llu M%llu e%llu/%llu bad%zu+%zu p%zu %.0fms |", kKind[kind], c.never, c.stuck, c.held, at(c.first, 0.5), at(c.first, 1.0), at(c.gap, 1.0), c.early_idle,
                    static_cast<ull>(c.lost), static_cast<ull>(c.moves), static_cast<ull>(c.early_locks), static_cast<ull>(c.early_tries), c.wrong, c.twice, c.packets, c.call_ms);
    }
    std::printf("%s\n", why.c_str());
    std::fflush(stdout);
}

double tailS(const Bench& b) { return std::max(12.0, 14.0 * b.frameS()); }

// ---------------------------------------------------------------------------
// The signal stops
// ---------------------------------------------------------------------------
void stop(Bench& b, const std::string& plan, size_t runs, uint64_t seed) {
    for (const bool second : {false, true})
        for (const bool faint : {false, true})
            for (const int frames : {0, 2, 3, 4, 6}) {
                const std::string name = std::string("stop ") + (faint ? "faint " : "silent ") + std::to_string(frames) + "fr " + (second ? "other" : "same");
                scene(b, plan, name, runs, seed + static_cast<uint64_t>(frames), [=](Bench& q, bool pre, size_t) {
                    Input in;
                    const size_t a = q.n(frames * q.frameS()), back = a + q.n(10.0), end = back + q.n(tailS(q));
                    q.station(in, pre, 0, a);
                    q.noise(in, 0, a);
                    if (faint) { in.y.resize(back); q.noise(in, a, back, -60.0 + 10.0 * std::log10(q.st[1][0]->power() / q.noisePower())); }
                    in.y.resize(end);
                    q.station(in, pre, back, end, second);
                    q.noise(in, back, end);
                    in.mark = back; in.other = second;
                    return in;
                });
            }
}

/// Quiet for 3 to 20 s from the start on, then a station: the noise of the
/// station, 60 dB less than the station, and nothing at all.
void cold(Bench& b, const std::string& plan, size_t runs, uint64_t seed) {
    for (const int level : {0, 1, 2})
        scene(b, plan, std::string("cold after ") + (level == 0 ? "noise" : level == 1 ? "faint noise" : "silence"), runs, seed, [=](Bench& q, bool pre, size_t) {
            Input in;
            const size_t on = q.n(q.uni(3.0, 20.0)), end = on + q.n(1.3 * tailS(q));
            in.y.resize(end);
            if (level == 0) q.noise(in, 0, on);
            if (level == 1) q.noise(in, 0, on, -60.0 + 10.0 * std::log10(q.st[1][0]->power() / q.noisePower()));
            q.rng.seed(seed + on);   // the same noise on the station for all three
            q.station(in, pre, on, end);
            q.noise(in, on, end);
            in.mark = on;
            return in;
        });
}

// ---------------------------------------------------------------------------
// Something that is no station
// ---------------------------------------------------------------------------
enum class Else { Tone, Steps, SymbolClicks, Clicks50, Hum };
const char* const kElse[5] = {"tone", "stepping tone", "clicks at the symbol", "clicks at 50 Hz", "hum"};

/// `power`: its mean power.
void other(Bench& b, Input& in, Else what, double power, size_t to) {
    if (in.y.size() < to) in.y.resize(to);
    const double band = 0.85 * b.bandHz();
    if (what == Else::Tone || what == Else::Steps) {
        double f = b.uni(-band, band), ph = b.uni(0.0, 1.0);
        for (size_t i = 0; i < to; ++i) {
            if (what == Else::Steps && i > 0 && i % b.n(1.0) == 0) f = b.uni(-band, band);
            ph = std::fmod(ph + f / b.fs + 1.0, 1.0);
            in.y[i] += ComplexSample(std::polar(std::sqrt(power), kTurn * ph));
        }
    } else if (what == Else::Hum) {
        double sum = 0.0;
        std::vector<std::array<double, 3>> h;
        for (int k = 1; k <= 40; ++k) {
            const double f = -b.bandHz() + 50.0 * k;
            if (f > b.bandHz()) break;
            h.push_back({f, 1.0 / k, b.uni(0.0, 1.0)});
            sum += 1.0 / (static_cast<double>(k) * k);
        }
        const double g = std::sqrt(power / sum);
        for (size_t i = 0; i < to; ++i) {
            std::complex<double> v(0.0, 0.0);
            for (const auto& q : h) v += std::polar(g * q[1], kTurn * std::fmod(q[0] * static_cast<double>(i) / b.fs + q[2], 1.0));
            in.y[i] += ComplexSample(v);
        }
    } else {
        const double period = what == Else::Clicks50 ? b.fs / 50.0 : static_cast<double>(b.ofdm.symbolLength()) * b.uni(0.998, 1.002);
        const std::complex<double> amp = std::polar(std::sqrt(power * period), kTurn * b.uni(0.0, 1.0));
        for (double t = b.uni(0.0, period); t < static_cast<double>(to); t += period) in.y[static_cast<size_t>(t)] += ComplexSample(amp);
    }
}

void beside(Bench& b, const std::string& plan, size_t runs, uint64_t seed) {
    for (const Else what : {Else::Tone, Else::Steps, Else::SymbolClicks, Else::Clicks50, Else::Hum})
        for (const bool noisy : {true, false})
            for (const double level : {-10.0, 0.0, 10.0}) {
                char name[80];
                std::snprintf(name, sizeof name, "%s %+g dB%s", kElse[static_cast<int>(what)], level, noisy ? ", noise" : "");
                scene(b, plan, name, runs, seed + static_cast<uint64_t>(what), [=](Bench& q, bool pre, size_t) {
                    Input in;
                    const size_t on = q.n(60.0), end = on + q.n(tailS(q));
                    in.y.resize(end);
                    other(q, in, what, q.st[1][0]->power() * std::pow(10.0, 0.1 * level), end);
                    q.station(in, pre, on, end);
                    q.noise(in, noisy ? 0 : on, end);
                    in.mark = on;
                    return in;
                });
            }
}

// ---------------------------------------------------------------------------
// Damaged samples
// ---------------------------------------------------------------------------
double rms(const ComplexBuf& y, size_t from, size_t to) {
    double e = 0.0;
    for (size_t i = from; i < to; ++i) e += std::norm(y[i]);
    return std::sqrt(e / static_cast<double>(std::max<size_t>(1, to - from)));
}

/// Noise, then the station; `on` is where it begins and `at` where the damage does:
/// before it, over its first frames, or in a lock.
enum class Where { Before, Attempt, Lock };
const char* const kWhere[3] = {"before", "attempt", "lock"};
struct Places { size_t on, at, end; };
Places places(Bench& q, Where w) {
    const double F = q.frameS();
    Places p{};
    p.on = q.n(3.0 * F + q.uni(0.0, F));
    p.at = w == Where::Before ? p.on - q.n(q.uni(0.02, 1.0) * F) : p.on + q.n((w == Where::Attempt ? q.uni(0.1, 3.0) : q.uni(8.0, 12.0)) * F);
    p.end = p.at + q.n(tailS(q));
    return p;
}
Input plain(Bench& q, bool pre, const Places& p) {
    Input in;
    in.y.resize(p.end);
    q.station(in, pre, p.on, p.end);
    q.noise(in, 0, p.end);
    in.mark = std::max(p.on, p.at);
    return in;
}

void bad(Bench& b, const std::string& plan, size_t runs, uint64_t seed) {
    for (const Where w : {Where::Attempt, Where::Lock})
        for (const double step : {6.0, 20.0, 40.0, -6.0, -20.0, -40.0}) {
            char name[80];
            std::snprintf(name, sizeof name, "gain %+g dB, %s", step, kWhere[static_cast<int>(w)]);
            scene(b, plan, name, runs, seed, [=](Bench& q, bool pre, size_t) {
                const Places p = places(q, w);
                Input in = plain(q, pre, p);
                const float g = static_cast<float>(std::pow(10.0, 0.05 * step));
                for (size_t i = p.at; i < p.end; ++i) in.y[i] *= g;
                return in;
            });
        }
    scene(b, plan, "gain steps every 0.7 s", runs, seed, [=](Bench& q, bool pre, size_t) {
        const Places p = places(q, Where::Attempt);
        Input in = plain(q, pre, p);
        static const double steps[6] = {0.0, 6.0, -6.0, 20.0, -20.0, 40.0};
        float g = 1.f;
        for (size_t i = p.on; i < p.end; ++i) {
            if ((i - p.on) % q.n(0.7) == 0 && i > p.on) g = static_cast<float>(std::pow(10.0, 0.05 * steps[static_cast<size_t>(q.uni(0.0, 5.999))]));
            in.y[i] *= g;
        }
        return in;
    });
    scene(b, plan, "clipped at 1 sigma", runs, seed, [=](Bench& q, bool pre, size_t) {
        const Places p = places(q, Where::Attempt);
        Input in = plain(q, pre, p);
        const float c = static_cast<float>(rms(in.y, p.on, p.end) / std::sqrt(2.0));
        for (ComplexSample& v : in.y) v = ComplexSample(std::clamp(v.real(), -c, c), std::clamp(v.imag(), -c, c));
        return in;
    });
    for (const double every : {0.05, 0.3, 1.0}) {
        char name[80];
        std::snprintf(name, sizeof name, "click 40 dB up every %g s", every);
        scene(b, plan, name, runs, seed, [=](Bench& q, bool pre, size_t) {
            const Places p = places(q, Where::Attempt);
            Input in = plain(q, pre, p);
            const double a = 100.0 * rms(in.y, p.on, p.end);
            for (double t = q.uni(0.0, every); t < static_cast<double>(p.end) / q.fs; t += every * q.uni(0.5, 1.5)) in.y[q.n(t)] += ComplexSample(std::polar(a, q.uni(0.0, kTurn)));
            return in;
        });
    }
    for (const double up : {40.0, 60.0, 100.0})
        for (const Where w : {Where::Attempt, Where::Lock}) {
            char name[80];
            std::snprintf(name, sizeof name, "burst x200 %g dB up, %s", up, kWhere[static_cast<int>(w)]);
            scene(b, plan, name, runs, seed, [=](Bench& q, bool pre, size_t) {
                const Places p = places(q, w);
                Input in = plain(q, pre, p);
                const double a = std::pow(10.0, 0.05 * up) * rms(in.y, p.on, p.end);
                for (size_t i = p.at; i < p.at + 200; ++i) in.y[i] = ComplexSample(std::polar(a, q.uni(0.0, kTurn)));
                return in;
            });
        }
    struct Value { const char* name; float v; };
    for (const Value v : {Value{"NaN", std::numeric_limits<float>::quiet_NaN()}, Value{"inf", std::numeric_limits<float>::infinity()}, Value{"1e30", 1e30f}, Value{"max", kCarrierRxMaxSample}})
        for (const size_t count : {size_t{1}, size_t{200}})
            for (const Where w : {Where::Before, Where::Attempt, Where::Lock}) {
                const std::string name = std::string(v.name) + " x" + std::to_string(count) + ", " + kWhere[static_cast<int>(w)];
                scene(b, plan, name, runs, seed, [=](Bench& q, bool pre, size_t run) {
                    const Places p = places(q, w);
                    Input in = plain(q, pre, p);
                    for (size_t i = p.at; i < p.at + count; ++i) in.y[i] = run % 2 ? ComplexSample(v.v, v.v) : ComplexSample(in.y[i].real(), v.v);
                    return in;
                });
            }
}

// ---------------------------------------------------------------------------
// Holes that are told
// ---------------------------------------------------------------------------
void holes(Bench& b, const std::string& plan, size_t runs, uint64_t seed) {
    enum What { Decodes, Weak, WeakOther, Attempt };
    static const char* const names[4] = {"lock that decodes", "dead lock, the level returns", "dead lock, another station", "attempt"};
    for (const What what : {Decodes, Weak, WeakOther, Attempt})
        for (const double ms : {5.0, 20.0, 100.0, 500.0})
            for (const bool told : {true, false}) {
                char name[100];
                std::snprintf(name, sizeof name, "hole %g ms %s, %s", ms, told ? "told" : "told as 0", names[what]);
                scene(b, plan, name, runs, seed, [=](Bench& q, bool pre, size_t) {
                    const Places p = places(q, what == Attempt ? Where::Attempt : Where::Lock);
                    Input in;
                    const size_t gone = q.n(0.001 * ms);
                    size_t hole = p.at, back = p.at;
                    if (what == Weak || what == WeakOther) { hole = p.at + q.n(3.0); back = hole + gone + (what == Weak ? q.n(1.0) : 0); }
                    const size_t end = back + gone + q.n(tailS(q));
                    in.y.resize(end);
                    if (what == Weak || what == WeakOther) {
                        // 4 dB under the loss point.
                        q.station(in, pre, p.on, p.at);
                        q.station(in, pre, p.at, back, false, -4.0 - q.over_db);
                        q.station(in, pre, back, end, what == WeakOther);
                    } else {
                        q.station(in, pre, p.on, end);
                    }
                    q.noise(in, 0, end);
                    in.y.erase(in.y.begin() + static_cast<std::ptrdiff_t>(hole), in.y.begin() + static_cast<std::ptrdiff_t>(hole + gone));
                    in.holes.push_back({hole, told ? gone : 0});
                    in.mark = back > hole ? back - gone : hole;
                    in.other = what == WeakOther;
                    return in;
                });
            }
}

// ---------------------------------------------------------------------------
// A station that comes on, and one that is away for five seconds
// ---------------------------------------------------------------------------
void comesAndGoes(Bench& b, const std::string& plan, const std::string& what, size_t runs, uint64_t seed) {
    scene(b, plan, what + " comes on", runs, seed, [=](Bench& q, bool pre, size_t) {
        Places p = places(q, Where::Attempt);
        p.at = p.on; p.end = p.on + q.n(1.5 * tailS(q));
        return plain(q, pre, p);
    });
    scene(b, plan, what + " away 5 s", runs, seed, [=](Bench& q, bool pre, size_t) {
        Input in;
        const size_t a = q.n(q.uni(8.0, 10.0) * q.frameS()), back = a + q.n(5.0), end = back + q.n(1.5 * tailS(q));
        in.y.resize(end);
        q.station(in, pre, 0, a);
        q.station(in, pre, back, end);
        q.noise(in, 0, end);
        in.mark = back;
        return in;
    });
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) return 2;
    const std::string what = argv[1];
    const size_t plan = static_cast<size_t>(std::atoi(argv[2]));
    if (plan >= kPlans) return 2;
    const size_t runs = argc > 3 && std::atoi(argv[3]) > 0 ? static_cast<size_t>(std::atoi(argv[3])) : plan == 1 ? 4 : 8;
    if (argc > 4) only = argv[4];
    verbose = argc > 5 && argv[5][0] == 'v';
    frames_too = verbose && std::strlen(argv[5]) > 1;   // "vv", and the number of the one run to show
    if (argc > 6) one_run = std::atol(argv[6]);
    const std::string name = kNames[plan];
    if (what == "modes") {
        for (int mode = 48; mode < 52; ++mode) {
            Bench b(ofdmOf(plan), static_cast<uint8_t>(mode), 1.0);
            comesAndGoes(b, name, "mode " + std::to_string(mode), runs, 7000 + plan);
        }
    } else if (what == "weak") {
        for (int mode = kLinkModeLayeredFrom; mode < static_cast<int>(kLinkModeLayeredFrom + kLinkModeLayeredCount); mode += 3) {
            Bench b(ofdmOf(plan), static_cast<uint8_t>(mode), 1.5);
            comesAndGoes(b, name, "mode " + std::to_string(mode), runs, 8000 + plan);
        }
    } else if (what == "notch") {
        Bench b(notchedOfdm(), 48, 1.0);
        comesAndGoes(b, "notched", "notch", runs, 9000);
    } else {
        Bench b(ofdmOf(plan), 48, 3.0);
        if (what == "stop") stop(b, name, runs, 100 * plan);
        else if (what == "cold") cold(b, name, runs, 300 + 100 * plan);
        else if (what == "other") beside(b, name, runs, 2000 + 100 * plan);
        else if (what == "bad") bad(b, name, runs, 4000 + 100 * plan);
        else if (what == "holes") holes(b, name, runs, 5000 + 100 * plan);
        else return 2;
    }
    std::printf("%s, %s: %zu scenes, %zu to look at\n", name.c_str(), what.c_str(), scenes, flagged);
    return 0;
}
