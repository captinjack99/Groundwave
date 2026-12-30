// The search without preambles inside the receiver
// (CarrierLinkConfig::search_without_preamble).
//
//   carrier_rx_search_test align P    0 to 10 (pilot_start_common.hpp): what it finds
//                                     against AirPrefixSearch and AirAligner run by the
//                                     test on the same samples, for calls of several
//                                     lengths; attempts that turn the buffer meanwhile,
//                                     steps of the front end, a gap, a lock and its end
//   carrier_rx_search_test single     the same with calls of one sample
//   carrier_rx_search_test afc        the same behind the resampler
//   carrier_rx_search_test same P     everything the receiver puts out is the same with
//                                     the switch on as with it off, as long as what is
//                                     found opens no attempt
//                                     (its attempts and locks: carrier_rx_air_lock_test)
//   carrier_rx_search_test config     every plan and preset can be given the switch
//   carrier_rx_search_test cost PLAN SECONDS
//                                     longest call and share of real time, switch off and on

#include "carrier_link_test_common.hpp"
#include "pilot_start_common.hpp"

#include "air_search.hpp"
#include "sfo_resampler.hpp"

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <type_traits>

using namespace cltest;
using namespace pilotstart;

namespace {

int failures = 0;

template <typename... Args>
void expect(bool ok, const char* format, Args... args) {
    if (ok) return;
    ++failures;
    std::printf("  FAIL: ");
    if constexpr (sizeof...(args) == 0) std::printf("%s", format);
    else std::printf(format, args...);
    std::printf("\n");
}

using Found = CarrierRx::SearchFoundForTest;
using ull = unsigned long long;
constexpr uint8_t kMode = 48;

CarrierLinkConfig configOf(const OFDMParams& p, bool search) {
    CarrierModes m;
    m.declared = {kMode};
    CarrierLinkConfig cfg = makeCarrierLinkConfig(p, m);
    cfg.tx_mode = kMode;
    cfg.search_without_preamble = search;
    return cfg;
}

/// Frames of a stream, noiseless.
struct Stream {
    airtest::SignalConfig sc;
    std::unique_ptr<airtest::Signal> sig;
    ComplexBuf x;
    double noise0 = 0.0;   ///< variance of the noise on a sample at Es/N0 0 dB
    Stream(size_t plan, size_t frames, bool preambles, uint64_t first = 0, uint8_t more_long = 0) {
        sc.ofdm = ofdmOf(plan); sc.mode = kMode; sc.fill_bytes = 16384; sc.preambles = preambles; sc.first_frame = first;
        sc.preamble_long_syms = static_cast<uint8_t>(configOf(sc.ofdm, false).air.preamble_long_syms + more_long);
        sig = std::make_unique<airtest::Signal>(sc);
        sig->appendFrames(frames, x);
        noise0 = noiseAt0dB(sc);
    }
    size_t sym() const { return sig->symbolSamples(); }
    size_t framesFor(size_t symbols) const { return symbols / sig->symbols() + 1; }
    double noise(double over_db) const { return noise0 * std::pow(10.0, -0.1 * (static_cast<double>(linkModeLossPointDb(kMode)) + over_db)); }
};

double spacing(const OFDMParams& p) { return static_cast<double>(p.sample_rate) / static_cast<double>(p.fft_size); }

// ---------------------------------------------------------------------------
// What the search finds
// ---------------------------------------------------------------------------

/// A stretch the search listens to from nothing: looks that end by `to`.
struct Stretch { size_t from, to; };

struct Search {
    std::vector<Found> found;
    uint64_t looks = 0, gates = 0;
};

/// The two stages by themselves on x. What preambles a station sends is not
/// known to the search: every look is aligned on the full cadence and on a stream
/// without preambles, and the two are merged.
Search outside(const ComplexBuf& x, const CarrierLinkConfig& cfg, const std::vector<Stretch>& parts) {
    const uint32_t every = cfg.air.preamble_every_frames;
    AirPreamblePattern pre;
    pre.interval_frames = every;
    pre.long_symbols = cfg.air.preamble_long_syms;
    pre.short_samples = static_cast<uint32_t>(kAirPreambleShortSymbols * cfg.ofdm.symbolLength());
    const AirSearchThresholds thr = airSearchThresholds(*cfg.air.pilots, pre);
    AirPrefixSearch one(*cfg.air.pilots, thr.gate);
    AirAligner two(cfg.air.pilots, pre);
    const AirSearchThresholds thr_bare = airSearchThresholds(*cfg.air.pilots, AirPreamblePattern());
    AirAligner two_bare(cfg.air.pilots, AirPreamblePattern());
    const uint32_t rows = (two.period() - two.preambleSlots()) / every;
    Search s;
    for (const Stretch& p : parts) {
        one.reset();
        bool gate = false;
        for (size_t at = p.from; at < std::min(p.to, x.size());) {
            bool ready = false;
            AirPrefixLook look;
            at += one.push(x.data() + at, std::min(p.to, x.size()) - at, ready, look);
            if (!ready) continue;
            ++s.looks;
            if (look.gate && !gate) ++s.gates;
            gate = look.gate && look.look + 1 < kAirSearchLookCount;
            if (!look.gate) continue;
            if (look.symbols > kAirAlignMaxSymbols) {   // the newest of a longer look
                look.window_start += (look.symbols - kAirAlignMaxSymbols) * cfg.ofdm.symbolLength();
                look.symbols = kAirAlignMaxSymbols;
            }
            const size_t w = p.from + static_cast<size_t>(look.window_start);
            const AirAlignment a = airEitherPattern(
                two.align(x.data() + w, x.size() - w, look.fraction, look.symbols, thr.align[look.look], thr.own[look.look], one.taps()),
                two_bare.align(x.data() + w, x.size() - w, look.fraction, look.symbols, thr_bare.align[look.look], thr_bare.own[look.look], one.taps()),
                look.symbols, two, rows, every);
            // A position without preambles is given as the symbol's in its frame.
            if (a.aligned) s.found.push_back({w, look.symbols, a.offset, look.fraction, a.phase < two.period() ? a.phase : a.phase - two.period(), static_cast<uint32_t>(a.phase_count)});
        }
    }
    return s;
}

void compare(const std::string& what, const Search& want, CarrierRx& rx, size_t capacity) {
    const std::vector<Found> got = rx.searchFoundForTest();
    const CarrierRx::SearchStatsForTest st = rx.searchStatsForTest();
    expect(rx.bufferCapacity() == capacity, "%s: the buffer grew", what.c_str());
    expect(st.looks == want.looks && st.gates == want.gates, "%s: looks %llu for %llu, gates %llu for %llu", what.c_str(),
           static_cast<ull>(st.looks), static_cast<ull>(want.looks), static_cast<ull>(st.gates), static_cast<ull>(want.gates));
    expect(st.alignments == got.size(), "%s: %llu alignments counted, %zu kept", what.c_str(), static_cast<ull>(st.alignments), got.size());
    expect(got.size() == want.found.size(), "%s: %zu alignments for %zu", what.c_str(), got.size(), want.found.size());
    for (size_t i = 0; i < std::min(got.size(), want.found.size()); ++i) {
        const Found &a = got[i], &b = want.found[i];
        if (a.window_start == b.window_start && a.symbols == b.symbols && a.offset == b.offset && a.phase == b.phase &&
            a.phases == b.phases && std::fabs(a.fraction - b.fraction) < 1e-5) continue;
        expect(false, "%s: alignment %zu at %llu, look %u, offset %d %+.6f, phase %u of %u; for %llu, %u, %d %+.6f, %u of %u", what.c_str(), i,
               static_cast<ull>(a.window_start), a.symbols, a.offset, a.fraction, a.phase, a.phases,
               static_cast<ull>(b.window_start), b.symbols, b.offset, b.fraction, b.phase, b.phases);
        return;
    }
}

/// x[from, to) in calls of `part` samples.
void feed(CarrierRx& rx, const ComplexBuf& x, size_t from, size_t to, size_t part, size_t max_frames = 0) {
    for (size_t at = from; at < to; at += part) rx.process(x.data() + at, std::min(part, to - at), max_frames);
    if (max_frames != 0) for (int i = 0; i < 200; ++i) rx.process(nullptr, 0, max_frames);
}

/// A stream without preambles, weak, after some noise; at three places a
/// preamble of the same plan on another carrier takes its place. Each opens an
/// attempt that turns the buffer, reads no word, and gives up.
struct Scene {
    Stream st;
    ComplexBuf y;
    size_t noise_only = 0;
    std::vector<size_t> opened;   ///< ends of those preambles
    Scene(size_t plan, size_t symbols, double over_db) : st(plan, 1, false) {
        st = Stream(plan, st.framesFor(symbols), false);
        const double sc = spacing(st.sc.ofdm);
        std::mt19937_64 rng(7 + plan);
        noise_only = 37 * st.sym() + 11;
        ComplexBuf x(noise_only);
        x.insert(x.end(), st.x.begin(), st.x.end());
        y = heard(x, st.sc.ofdm, Channel::Still, 2.3 * sc, st.noise(over_db), rng);
        ComplexBuf p = st.sig->preamble();
        rotateCarrier(p, -5.4 * sc, st.sc.ofdm.sample_rate);
        for (const double share : {0.12, 0.45, 0.8}) {
            const size_t at = static_cast<size_t>(share * static_cast<double>(y.size()));
            if (at + p.size() > y.size()) continue;
            for (size_t i = 0; i < p.size(); ++i) y[at + i] = 2.f * p[i];
            opened.push_back(at + p.size());
        }
    }
};

CarrierRx::TrackingForTest bare(bool search_only = true) {
    CarrierRx::TrackingForTest t;

    t.search_only = search_only;
    return t;
}
CarrierRx::TrackingForTest watching() {
    CarrierRx::TrackingForTest t;
    t.search_only = true;
    return t;
}

void alignCase(size_t plan, size_t symbols, double over_db, const std::vector<size_t>& cuts) {
    const Scene sn(plan, symbols, over_db);
    const CarrierLinkConfig cfg = configOf(sn.st.sc.ofdm, true);
    const double fs = cfg.ofdm.sample_rate, sc = spacing(cfg.ofdm);
    const size_t end = sn.y.size(), Ls = sn.st.sym();
    CarrierRx rx(cfg);
    const size_t capacity = rx.bufferCapacity();
    const auto begin = [&] {
        rx.reset();
        rx.setTrackingForTest(bare());
        rx.searchFoundForTest();
    };

    // By itself, with attempts beside it.
    const Search plain = outside(sn.y, cfg, {{0, end}});
    std::printf("  plan %zu (%s): %llu looks, gate %llu times, %zu alignments", plan, kNames[plan], static_cast<ull>(plain.looks), static_cast<ull>(plain.gates), plain.found.size());
    expect(plain.found.size() >= 3, "too few alignments to compare");
    for (const size_t part : cuts) {
        begin();
        feed(rx, sn.y, 0, end, part ? part : end);
        compare("calls of " + std::to_string(part ? part : end), plain, rx, capacity);
        if (part == cuts.front()) std::printf(", %llu attempts beside them\n", static_cast<ull>(rx.stats().acq_attempts));
        expect(rx.stats().acq_attempts >= 2 && rx.stats().acquisitions == 0, "%llu attempts, %llu locks", static_cast<ull>(rx.stats().acq_attempts), static_cast<ull>(rx.stats().acquisitions));
    }
    begin();
    feed(rx, sn.y, 0, end, 5000, 1);
    compare("a limit on the frames", plain, rx, capacity);

    // The front end moves by 3.25 subcarriers, once on samples to come and once
    // on samples given, both inside an attempt.
    {
        const size_t s1 = sn.opened[0] + 5 * Ls + 3, s2 = sn.opened[1] + 6 * Ls + 5, told = s2 + cfg.ofdm.cpLength();
        const double hz[2] = {3.25 * sc, -4.0 * sc};
        ComplexBuf z = sn.y;
        for (size_t i = s1; i < end; ++i) {
            const double turns = hz[0] * static_cast<double>(i - s1) / fs + (i >= s2 ? hz[1] * static_cast<double>(i - s2) / fs : 0.0);
            z[i] *= ComplexSample(std::polar(1.0, -2.0 * kPi * std::fmod(turns, 1.0)));
        }
        const Search want = outside(z, cfg, {{0, s1}, {s1, told}, {s2, end}});
        // An attempt from a preamble that finds none at the next place for one
        // waits for that whole frame, and the search waits behind it. A frame of
        // the noise follows the stream, so that the last look is taken. Where one
        // more ends in it, that one may be taken as well.
        const size_t stream_end = z.size(), tail = (sn.st.sig->symbols() + 2) * Ls;
        z.insert(z.end(), sn.y.begin(), sn.y.begin() + static_cast<std::ptrdiff_t>(tail));
        const Search more = outside(z, cfg, {{0, s1}, {s1, told}, {s2, stream_end + tail}});
        for (const size_t part : cuts) {
            begin();
            rx.frontEndRetuned(hz[0], s1);
            feed(rx, z, 0, told, part ? part : end);
            rx.frontEndRetuned(hz[1], s2);
            feed(rx, z, told, stream_end + tail, part ? part : end);
            compare("front-end steps, calls of " + std::to_string(part ? part : end), rx.searchStatsForTest().looks == more.looks ? more : want, rx, capacity);
            expect(rx.searchStatsForTest().starts == 3, "%llu starts for two steps", static_cast<ull>(rx.searchStatsForTest().starts));
        }
    }
    // Samples lost, one time in an attempt.
    {
        const size_t g1 = sn.opened[0] + 7 * Ls + 1, g2 = sn.opened[1] + 40 * Ls + 9, lost = 3 * Ls + 17;
        ComplexBuf z(sn.y.begin(), sn.y.begin() + static_cast<std::ptrdiff_t>(g1));
        z.insert(z.end(), sn.y.begin() + static_cast<std::ptrdiff_t>(g1 + lost), sn.y.end());
        const Search want = outside(z, cfg, {{0, g1}, {g1, g2}, {g2, z.size()}});
        for (const size_t part : cuts) {
            begin();
            feed(rx, z, 0, g1, part ? part : end);
            rx.notifySamplesLost();
            feed(rx, z, g1, g2, part ? part : end);
            rx.notifySamplesLost();
            feed(rx, z, g2, z.size(), part ? part : end);
            compare("gaps, calls of " + std::to_string(part ? part : end), want, rx, capacity);
        }
    }
}

/// With preambles: the search ends with the lock and starts again where the
/// lock ends.
void lockCase(size_t plan, const std::vector<size_t>& cuts) {
    const Stream st(plan, 40, true);
    const CarrierLinkConfig cfg = configOf(st.sc.ofdm, true);
    std::mt19937_64 rng(3);
    // It begins behind its first preamble, so that the search has some looks before the next.
    const ComplexBuf part(st.x.begin() + static_cast<std::ptrdiff_t>(st.sig->frames()[0].tx_start), st.x.end());
    const ComplexBuf y = heard(part, st.sc.ofdm, Channel::Still, -1.4 * spacing(cfg.ofdm), st.noise(6.0), rng);
    CarrierRx rx(cfg);
    rx.setTrackingForTest(watching());
    const size_t capacity = rx.bufferCapacity(), drop = y.size() / 2;
    for (const size_t cut : cuts) {
        rx.reset();
        rx.searchFoundForTest();
        feed(rx, y, 0, drop, cut ? cut : drop);
        expect(rx.state() == CarrierRxState::Locked, "plan %zu: no lock", plan);
        std::vector<Stretch> parts = {{0, static_cast<size_t>(rx.acquisition().at_confirmed) - 1}};
        rx.dropLock();
        parts.push_back({static_cast<size_t>(rx.stats().samples_in) - rx.buffered(), 0});
        feed(rx, y, drop, y.size(), cut ? cut : y.size());
        expect(rx.state() == CarrierRxState::Locked && rx.stats().acquisitions == 2, "plan %zu: no second lock", plan);
        parts[1].to = static_cast<size_t>(rx.acquisition().at_confirmed) - 1;
        const Search want = outside(y, cfg, parts);
        expect(want.found.size() >= 4, "plan %zu: %zu alignments before two locks", plan, want.found.size());
        compare("a lock and its end, calls of " + std::to_string(cut ? cut : y.size()), want, rx, capacity);
    }
}

void afcCase(size_t plan) {
    const Scene sn(plan, 700, -4.0);
    CarrierLinkConfig cfg = configOf(sn.st.sc.ofdm, true);
    cfg.afc = true;
    ComplexBuf z;
    SFOResampler nominal;
    for (size_t at = 0; at + 256 <= sn.y.size(); at += 256) nominal.process(sn.y.data() + at, 256, z);
    const Search want = outside(z, cfg, {{0, z.size()}});
    expect(want.found.size() >= 3, "too few alignments to compare");
    CarrierRx rx(cfg);
    const size_t capacity = rx.bufferCapacity();
    for (const size_t part : {size_t{97}, size_t{4096}, sn.y.size()}) {
        rx.reset();
        rx.setTrackingForTest(bare());
        rx.searchFoundForTest();
        feed(rx, sn.y, 0, sn.y.size(), part);
        compare("afc, calls of " + std::to_string(part), want, rx, capacity);
        expect(rx.stats().acq_attempts >= 2, "afc: %llu attempts", static_cast<ull>(rx.stats().acq_attempts));
    }
}

// ---------------------------------------------------------------------------
// What the receiver puts out
// ---------------------------------------------------------------------------

/// Everything of the statistics; far_long_syms by itself, for the padding behind it.
std::vector<uint64_t> words(const CarrierRxStats& s) {
    static_assert(std::is_trivially_copyable_v<CarrierRxStats> && sizeof(CarrierRxStats) % 8 == 0);
    std::vector<uint64_t> v(sizeof s / 8);
    std::memcpy(v.data(), &s, sizeof s);
    v[offsetof(CarrierRxStats, far_long_syms) / 8] = static_cast<uint64_t>(s.far_long_syms);
    return v;
}

std::string text(const CarrierRxFrame& f) {
    char b[400];
    std::snprintf(b, sizeof b, "%d %a %a %a %zu %llu %u %u | %u %u %u %u | %d %a %d %u %a", f.had_preamble, static_cast<double>(f.power),
                  static_cast<double>(f.snr_db), static_cast<double>(f.evm_db), f.samples, static_cast<ull>(f.superframe), static_cast<unsigned>(f.counter),
                  static_cast<unsigned>(f.mode), static_cast<unsigned>(f.stream.completed), static_cast<unsigned>(f.stream.decoded),
                  static_cast<unsigned>(f.stream.failed), static_cast<unsigned>(f.stream.lost), f.word_ok, static_cast<double>(f.word_power), f.from_hold,
                  static_cast<unsigned>(f.symbols_held), static_cast<double>(f.margin_db[0]));
    return b;
}

/// Feed both the same calls; after each, all that can be read must be equal.
void sameCase(const std::string& what, const OFDMParams& p, const ComplexBuf& y, const std::vector<size_t>& holes, bool afc, bool finds,
              size_t call = 4096, size_t max_frames = 0) {
    CarrierLinkConfig cfg = configOf(p, false);
    cfg.afc = afc;
    CarrierRx off(cfg);
    cfg.search_without_preamble = true;
    CarrierRx on(cfg);
    on.setTrackingForTest(watching());
    const size_t capacity = on.bufferCapacity();
    size_t calls = 0, packets = 0, frames = 0, hole = 0;
    for (size_t at = 0; at < y.size(); ++calls) {
        size_t n = std::min<size_t>(calls % 5 == 4 ? 611 : call, y.size() - at);
        const bool stop = hole < holes.size() && at + n >= holes[hole];
        if (stop) n = holes[hole] - at;
        off.process(y.data() + at, n, max_frames);
        on.process(y.data() + at, n, max_frames);
        at += n;
        if (stop) { off.notifySamplesLost(); on.notifySamplesLost(); ++hole; }
        bool same = off.state() == on.state() && words(off.stats()) == words(on.stats()) && off.cfoHz() == on.cfoHz() &&
                    off.buffered() == on.buffered() && off.lastLockLoss() == on.lastLockLoss();
        const std::vector<CarrierRxFrame> a = off.takeFrames(), b = on.takeFrames();
        same = same && a.size() == b.size();
        for (size_t i = 0; same && i < a.size(); ++i) same = text(a[i]) == text(b[i]);
        frames += a.size();
        LinkPacket pa, pb;
        for (;;) {
            const bool ga = off.pop(pa), gb = on.pop(pb);
            same = same && ga == gb && (!ga || (pa.stream == pb.stream && pa.data == pb.data));
            if (!ga || !gb) break;
            ++packets;
        }
        if (!same) {
            expect(false, "%s: they differ after sample %zu", what.c_str(), at);
            std::printf("    off: state %d, held %zu, frames %zu, packets %llu\n    on:  state %d, held %zu, frames %zu, packets %llu\n", static_cast<int>(off.state()),
                        off.buffered(), a.size(), static_cast<ull>(off.packetStats().packets), static_cast<int>(on.state()), on.buffered(), b.size(), static_cast<ull>(on.packetStats().packets));
            const std::vector<uint64_t> u = words(off.stats()), v = words(on.stats());
            for (size_t i = 0; i < u.size(); ++i) if (u[i] != v[i]) std::printf("    statistic %zu: %llu, %llu\n", i, static_cast<ull>(u[i]), static_cast<ull>(v[i]));
            for (size_t i = 0; i < std::min(a.size(), b.size()); ++i) if (text(a[i]) != text(b[i])) std::printf("    %s\n    %s\n", text(a[i]).c_str(), text(b[i]).c_str());
            return;
        }
    }
    expect(on.bufferCapacity() == capacity, "%s: the buffer grew", what.c_str());
    const CarrierRx::SearchStatsForTest s = on.searchStatsForTest();
    std::printf("  %-22s far %d, locks %llu, lost %llu, attempts %llu, frames %zu, packets %zu | starts %llu, looks %llu, gates %llu, alignments %llu\n", what.c_str(), on.stats().far_long_syms,
                static_cast<ull>(on.stats().acquisitions), static_cast<ull>(on.stats().locks_lost), static_cast<ull>(on.stats().acq_attempts), frames, packets,
                static_cast<ull>(s.starts), static_cast<ull>(s.looks), static_cast<ull>(s.gates), static_cast<ull>(s.alignments));
    expect(off.searchStatsForTest().looks == 0 && s.looks > 0 && (!finds || s.alignments > 0), "%s: the search did not run", what.c_str());
    expect(!finds || (on.stats().acquisitions > 0 && packets > 0), "%s: nothing received", what.c_str());
}

void sameSignals(size_t plan) {
    const OFDMParams p = ofdmOf(plan);
    // Two transmissions with a pause and noise about them, on carriers 5 apart.
    const size_t frames = plan < 7 ? 40 : 20;
    const Stream a(plan, frames, true, 3), b(plan, frames, true, 21);
    const size_t Ls = a.sym();
    ComplexBuf x(130 * Ls + 77);
    const auto add = [&](const ComplexBuf& s, double hz) {
        ComplexBuf t = s;
        rotateCarrier(t, hz, p.sample_rate);
        x.insert(x.end(), t.begin(), t.end());
    };
    add(a.x, 1.3 * spacing(p));
    x.resize(x.size() + 90 * Ls + 5);
    add(b.x, -3.7 * spacing(p));
    x.resize(x.size() + 60 * Ls);
    const size_t hole = 130 * Ls + a.x.size() / 2;
    std::mt19937_64 rng(11 + plan);
    sameCase("good", p, heard(x, p, Channel::Still, 0.0, a.noise(8.0), rng), {}, false, true);
    sameCase("good, samples lost", p, heard(x, p, Channel::Still, 0.0, a.noise(8.0), rng), {hole}, false, true);
    // More than the frames asked for: the buffer reaches its cap and samples go.
    sameCase("one frame a call", p, heard(x, p, Channel::Still, 0.0, a.noise(8.0), rng), {}, false, false, 12 * a.sig->symbols() * Ls, 1);
    sameCase("weak", p, heard(x, p, Channel::Still, 0.0, a.noise(0.5), rng), {}, false, true);
    sameCase("two paths at 5 Hz", p, heard(x, p, Channel::Fast, 0.0, a.noise(9.0), rng), {}, false, true);
    if (plan < 4) sameCase("good, afc", p, heard(x, p, Channel::Still, 0.0, a.noise(8.0), rng), {hole}, true, true);
    {   // A preamble with nothing behind it: the attempt fails, and the lock comes from samples it held.
        ComplexBuf z(50 * Ls + 13), alone = a.sig->preamble();
        rotateCarrier(alone, 6.1 * spacing(p), p.sample_rate);
        z.insert(z.end(), alone.begin(), alone.end());
        z.resize(z.size() + 3 * a.sig->symbols() * Ls + 29);
        z.insert(z.end(), a.x.begin(), a.x.end());
        sameCase("an attempt that fails", p, heard(z, p, Channel::Still, 0.0, a.noise(8.0), rng), {}, false, true);
        if (plan < 4) sameCase("the same, afc", p, heard(z, p, Channel::Still, 0.0, a.noise(8.0), rng), {}, true, true);
    }
    // Preambles two long symbols longer: attempts that fail, and the count of the far end.
    const Stream longer(plan, 3 * frames, true, 3, 2);
    sameCase("other preambles", p, heard(longer.x, p, Channel::Still, 0.8 * spacing(p), a.noise(8.0), rng), {}, false, false);
    sameCase("noise", p, heard(ComplexBuf(x.size()), p, Channel::Still, 0.0, a.noise0, rng), {}, false, false);
}

// ---------------------------------------------------------------------------
// Cost
// ---------------------------------------------------------------------------

void costOf(const char* what, const CarrierLinkConfig& base, const ComplexBuf& y, bool no_preambles) {
    const double seconds = static_cast<double>(y.size()) / base.ofdm.sample_rate;
    // Calls as the engine makes them: 10 ms of samples.
    const size_t part = base.ofdm.sample_rate / 100;
    for (const bool search : {false, true}) {
        CarrierLinkConfig cfg = base;
        cfg.search_without_preamble = search;
        // Of each call the least of three runs, which leaves out what else the
        // machine did; the processor's own clock is too coarse for a short run.
        std::vector<double> best;
        CarrierRx rx(cfg);
        for (int run = 0; run < 3; ++run) {
            rx.reset();
            if (no_preambles) rx.setTrackingForTest(bare(false));
            size_t i = 0;
            for (size_t at = 0; at < y.size(); at += part, ++i) {
                const auto t0 = std::chrono::steady_clock::now();
                rx.process(y.data() + at, std::min(part, y.size() - at));
                const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                if (i == best.size()) best.push_back(ms);
                else best[i] = std::min(best[i], ms);
                rx.takeFrames();
                LinkPacket p;
                while (rx.pop(p)) {}
            }
        }
        const size_t at = static_cast<size_t>(std::max_element(best.begin(), best.end()) - best.begin());
        std::vector<double> order = best;
        std::sort(order.begin(), order.end());
        const CarrierRx::SearchStatsForTest s = rx.searchStatsForTest();
        std::printf("  %-22s search %-3s %5.1f s, %6.3f %% of real time, call: median %.3f, 99 %% %.3f, longest %.2f ms at %.2f s | looks %llu, reads %llu, alignments %llu, attempts %llu, locks %llu, buffer %.1f MB\n",
                    what, search ? "on" : "off", seconds, 0.1 * std::accumulate(best.begin(), best.end(), 0.0) / seconds, order[order.size() / 2], order[order.size() * 99 / 100], best[at],
                    static_cast<double>(at) * 0.01, static_cast<ull>(s.looks), static_cast<ull>(s.reads), static_cast<ull>(s.alignments),
                    static_cast<ull>(rx.stats().acq_attempts), static_cast<ull>(rx.stats().acquisitions),
                    static_cast<double>(rx.bufferCapacity() * sizeof(ComplexSample)) / 1048576.0);
    }
}

void cost(size_t plan, double seconds) {
    const CarrierLinkConfig cfg = configOf(ofdmOf(plan), false);
    const size_t n = static_cast<size_t>(seconds * cfg.ofdm.sample_rate);
    const auto frames = [&](bool pre) {
        const Stream one(plan, 1, false);
        return Stream(plan, n / (one.sym() * one.sig->symbols()) + 1, pre);
    };
    std::mt19937_64 rng(1);
    const Stream with = frames(true), bare_one = frames(false);
    std::printf("%s, calls of 10 ms\n", kNames[plan]);
    costOf("noise", cfg, heard(ComplexBuf(n), cfg.ofdm, Channel::Still, 0.0, with.noise0, rng), false);
    costOf("signal", cfg, heard(with.x, cfg.ofdm, Channel::Still, 0.7 * spacing(cfg.ofdm), with.noise(6.0), rng), false);
    // Nothing the preambles' search can take: the gate stays open and every look reads the pilots.
    costOf("without preambles", cfg, heard(bare_one.x, cfg.ofdm, Channel::Still, 0.7 * spacing(cfg.ofdm), bare_one.noise(6.0), rng), true);
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    const size_t plan = argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 0;
    if (plan >= kPlans) return 2;
    if (what == "align" && argc == 3) {
        // The longest cycle and a part of the next on the small plans.
        alignCase(plan, plan < 7 ? 700 : 260, plan < 7 ? -4.0 : 0.0, {4096, 97, 0});
        lockCase(plan, {4096, 0});
    } else if (what == "single") {
        alignCase(0, 420, -4.0, {1});
        lockCase(0, {1});
    } else if (what == "afc") {
        afcCase(0);
        afcCase(3);
    } else if (what == "same" && argc == 3) {
        sameSignals(plan);
    } else if (what == "config") {
        for (size_t i = 0; i < kPlans; ++i)
            for (const double range : {0.0, 24.0, 60.0}) {
                CarrierLinkConfig cfg = configOf(ofdmOf(i), false);
                cfg.cfo_acquisition_range_hz = range * spacing(cfg.ofdm);
                if (!validateCarrierLinkConfig(cfg).empty()) continue;
                cfg.search_without_preamble = false;
                const size_t without = CarrierRx(cfg).bufferCapacity();
                cfg.search_without_preamble = true;
                CarrierRx rx(cfg);
                const size_t more = rx.bufferCapacity() - without, want = 513 * cfg.ofdm.symbolLength();
                expect(more >= want, "%s: %zu samples more for %zu", kNames[i], more, want);
            }
        // The search reaches as far as a lock may start.
        const Stream st(3, 6, false);
        CarrierLinkConfig cfg = configOf(st.sc.ofdm, true);
        cfg.cfo_acquisition_range_hz = 24.0 * spacing(cfg.ofdm);
        std::mt19937_64 rng(2);
        for (const double at : {-24.3, 23.8}) {
            CarrierRx rx(cfg);
            rx.setTrackingForTest(bare());
            rx.searchFoundForTest();
            const ComplexBuf y = heard(st.x, cfg.ofdm, Channel::Still, at * spacing(cfg.ofdm), st.noise(3.0), rng);
            rx.process(y.data(), y.size());
            const std::vector<Found> f = rx.searchFoundForTest();
            expect(!f.empty() && f.back().offset == static_cast<int>(std::lround(at)) && std::fabs(f.back().offset + f.back().fraction - at) < 0.1,
                   "a signal %.1f subcarriers off: %zu alignments, the last at %.2f", at, f.size(), f.empty() ? 0.0 : f.back().offset + f.back().fraction);
        }
    } else if (what == "cost" && argc == 4) {
        cost(plan, std::atof(argv[3]));
        return 0;
    } else {
        return 2;
    }
    if (failures == 0) std::printf("ok\n");
    return failures ? 1 : 0;
}
