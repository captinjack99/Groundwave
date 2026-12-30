// The stream receiver's ways out of an attempt and out of a lock, and back in:
// attempts that fail, locks that are lost, and what the next lock decodes.
//
//   carrier_rx_loss_test SECTION [ARGS]
//
// Sections: noise, otherplan, timing, missed, slip, holes, notnumber, lowest,
// limits, early, wrong, noisy, interferer, lowestbeside, onset, echo, waiting, and fade P HZ RUNS (prints figures).
// Plans: 0 FFT 64, 1 SSB, 2 FFT 128, 3 FFT 256.

#include "air_test_signal.hpp"
#include "carrier_link.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <functional>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gw;

namespace {

constexpr double kTwoPi = 6.283185307179586476925;

int g_checks = 0, g_failed = 0;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    std::printf("  FAIL: %s\n", what.c_str());
}

using Ids = std::vector<uint32_t>;

size_t idx(CarrierAcquireFail f) { return static_cast<size_t>(f); }

/// A stretch of a transmission without noise, and what each frame carried.
struct Stream {
    CarrierLinkConfig cfg;
    uint8_t mode = 48;
    ComplexBuf x;
    std::vector<ComplexBuf> cells;
    std::vector<airtest::FrameInfo> frames;
    double sigma2 = 0.0;                  ///< noise for the stated level, a sample
    double power = 0.0;                   ///< mean power of a sample

    size_t sym() const { return cfg.ofdm.symbolLength(); }
    size_t preLen() const { return carrierPreambleSamples(cfg); }
    size_t frameLen() const { return static_cast<size_t>(cfg.air.frame.symbols) * sym(); }
    size_t every() const { return cfg.air.preamble_every_frames; }
    size_t at(size_t frame) const { return static_cast<size_t>(frames[frame].tx_start); }
    double fs() const { return cfg.ofdm.sample_rate; }
    double seconds(size_t samples) const { return static_cast<double>(samples) / fs(); }
};

/// Sections that say at which preamble a lock is made: the receiver has no
/// other way to one there.
bool g_preambles_alone = false;

CarrierLinkConfig configOf(const OFDMParams& ofdm, uint8_t mode, uint64_t seed_step = 0) {
    CarrierModes modes;
    modes.declared = {mode};
    modes.interleaver_seed += static_cast<decltype(modes.interleaver_seed)>(seed_step);
    CarrierLinkConfig cfg = makeCarrierLinkConfig(ofdm, modes);
    cfg.search_without_preamble = !g_preambles_alone;
    return cfg;
}

Stream makeStream(const OFDMParams& ofdm, uint8_t mode, size_t n_frames, double over_loss_db,
                  uint64_t first_frame = 0, double ppm = 0.0, uint32_t first_packet = 0) {
    Stream s;
    s.cfg = configOf(ofdm, mode);
    s.mode = mode;
    airtest::SignalConfig sc;
    sc.ofdm = ofdm;
    sc.mode = mode;
    sc.preamble_long_syms = s.cfg.air.preamble_long_syms;
    sc.first_frame = first_frame;
    sc.clock_ppm = ppm;
    sc.fill_bytes = 20000;
    sc.first_packet = first_packet;
    airtest::Signal sig(sc);
    for (size_t i = 0; i < n_frames; ++i) {
        sig.appendFrames(1, s.x);
        s.cells.push_back(sig.lastCells());
    }
    s.frames = sig.frames();
    sc.esn0_db = static_cast<double>(linkModeLossPointDb(mode)) + over_loss_db;
    s.sigma2 = airtest::Signal(sc).noiseVariance();
    for (const ComplexSample& v : s.x) s.power += std::norm(v);
    s.power /= static_cast<double>(s.x.size());
    return s;
}

void addNoise(ComplexBuf& x, size_t from, size_t n, double variance, uint64_t seed) {
    std::mt19937_64 rng(seed);
    std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(variance / 2.0)));
    for (size_t i = from; i < from + n && i < x.size(); ++i) {
        const float re = g(rng), im = g(rng);
        x[i] += ComplexSample(re, im);
    }
}

/// Noise of the signal's own power in the place of x[from, from + n).
void overwrite(ComplexBuf& x, size_t from, size_t n, double power, uint64_t seed) {
    for (size_t i = from; i < from + n && i < x.size(); ++i) x[i] = ComplexSample(0.f, 0.f);
    addNoise(x, from, n, power, seed);
}

/// Packets a receiver delivers that starts with frame `first` and takes `n`.
Ids packetsFrom(const Stream& s, size_t first, size_t n) {
    AirStreamConfig rc;
    rc.plan = s.cfg.air.plan;
    rc.mode = s.mode;
    rc.P_pre = s.cfg.air.preamble_every_frames;
    AirStreamDecoder ref(rc);
    LinkDepacketizer dep;
    const std::vector<float> nv(static_cast<size_t>(s.cfg.air.frame.cells_per_frame), 1e-4f);
    Ids ids;
    LinkPacket p;
    const uint64_t Z0 = s.frames[first].A / kAirSuperframeFrames;
    for (size_t i = first; i < first + n && i < s.frames.size(); ++i) {
        const uint64_t A = s.frames[i].A;
        ref.feedFrame(A / kAirSuperframeFrames - Z0, static_cast<uint32_t>(A % kAirSuperframeFrames),
                      s.cells[i].data(), nv.data(), dep);
        while (dep.pop(p)) ids.push_back(airtest::testPacketId(p));
    }
    return ids;
}

/// A receiver and what came out of it so far.
struct Run {
    CarrierRx rx;
    Ids ids;
    std::vector<CarrierRxFrame> frames;
    size_t capacity;
    bool capacity_kept = true;

    explicit Run(const CarrierLinkConfig& cfg) : rx(cfg), capacity(rx.bufferCapacity()) {}

    void take() {
        LinkPacket p;
        while (rx.pop(p)) ids.push_back(airtest::testPacketId(p));
        const std::vector<CarrierRxFrame> f = rx.takeFrames();
        frames.insert(frames.end(), f.begin(), f.end());
        if (rx.bufferCapacity() != capacity) capacity_kept = false;
    }
    /// y[from, to) in small calls; ends early, with the place, when `stop` says so.
    size_t feed(const ComplexBuf& y, size_t from, size_t to, const std::function<bool()>& stop = nullptr) {
        to = std::min(to, y.size());
        while (from < to) {
            const size_t n = std::min<size_t>(240, to - from);
            rx.process(y.data() + from, n);
            from += n;
            take();
            if (stop && stop()) break;
        }
        return from;
    }
    size_t feed(const ComplexBuf& y) { return feed(y, 0, y.size()); }
    uint64_t failed(CarrierAcquireFail f) const { return rx.stats().acq_failed[idx(f)]; }
    bool locked() const { return rx.state() == CarrierRxState::Locked; }
    std::string figures() const {
        const CarrierRxStats& st = rx.stats();
        char m[320];
        std::snprintf(m, sizeof m, "attempts %llu, locks %llu, lost %llu, look-back %llu, missed %llu, codewords %llu of %llu, by the pilots: attempts %llu, locks %llu, moves %llu",
                      (unsigned long long)st.acq_attempts, (unsigned long long)st.acquisitions,
                      (unsigned long long)st.locks_lost, (unsigned long long)st.lookback_relocks,
                      (unsigned long long)st.preambles_missed, (unsigned long long)st.codewords_ok,
                      (unsigned long long)st.codewords, (unsigned long long)st.air_attempts,
                      (unsigned long long)st.air_locks, (unsigned long long)st.air_moves);
        std::string t = m;
        for (size_t i = 0; i < 11; ++i)
            if (st.acq_failed[i]) t += ", failed [" + std::to_string(i) + "] " + std::to_string(st.acq_failed[i]);
        return t;
    }
};

/// `ids` holds every number of `want`.
size_t missing(const Ids& want, const Ids& ids) {
    size_t n = 0;
    for (const uint32_t w : want) n += std::find(ids.begin(), ids.end(), w) == ids.end() ? 1 : 0;
    return n;
}
bool hasAll(const Ids& want, const Ids& ids) { return !want.empty() && missing(want, ids) == 0; }

const std::vector<airtest::Plan>& plans() {
    static const std::vector<airtest::Plan> p = airtest::measuredPlans();
    return p;
}

// ---------------------------------------------------------------------------
// A preamble followed by noise, then a transmission inside the held stretch
// ---------------------------------------------------------------------------

void noiseAfterPreamble() {
    for (size_t pi = 0; pi < plans().size(); ++pi) {
        const Stream s = makeStream(plans()[pi].p, 48, 26, 3.0);
        const size_t gap = s.every() == 1 ? s.frameLen() / 3 : s.frameLen() * 3 / 2;
        // A long stretch of something else first: the search has gone through
        // it, and the attempt drops it from the buffer when it begins.
        const size_t before = 30000;
        ComplexBuf x(before, ComplexSample(0.f, 0.f));
        x.insert(x.end(), s.x.begin(), s.x.begin() + static_cast<ptrdiff_t>(s.preLen()));
        const size_t noise_from = x.size();
        x.resize(x.size() + gap, ComplexSample(0.f, 0.f));
        const size_t begins = x.size();
        x.insert(x.end(), s.x.begin(), s.x.end());
        addNoise(x, 0, x.size(), s.sigma2, 31 + pi);
        overwrite(x, 0, before, s.power + s.sigma2, 51 + pi);
        overwrite(x, noise_from, gap, s.power + s.sigma2, 41 + pi);
        Run r(s.cfg);
        const size_t ended = r.feed(x, 0, x.size(), [&] { return r.rx.stats().acq_failed[idx(CarrierAcquireFail::PreambleAbsent)] > 0; });
        const std::string tag = std::string(plans()[pi].name) + ", noise after a preamble";
        check(ended > begins + s.preLen(), tag + ": the attempt still ran when the transmission began");
        r.feed(x, ended, x.size());
        std::printf("  %s: %s\n", tag.c_str(), r.figures().c_str());
        // Where the pilots make the lock, it can stand before a second preamble is tried.
        const bool pilots = r.rx.stats().air_locks == 1 && r.rx.stats().acq_attempts == 1;
        check(pilots || (r.rx.stats().acq_attempts == 2 && r.failed(CarrierAcquireFail::PreambleAbsent) == 1), tag + ": the first attempt fails");
        check(r.locked() && r.rx.stats().acquisitions == 1 && r.rx.stats().locks_lost == 0, tag + ": the second one locks");
        const Ids want = packetsFrom(s, 0, r.frames.size());
        check(!want.empty() && r.ids == want, tag + ": no packet of the transmission is lost");
        check(r.capacity_kept, tag + ": the sample buffer keeps its size");
    }
}

// ---------------------------------------------------------------------------
// The signal of another plan
// ---------------------------------------------------------------------------

void otherPlan() {
    OFDMParams wide = plans()[1].p;
    wide.explicit_runs.clear();
    CarrierRun run; run.first_freq = -38; run.count = 77;
    wide.explicit_runs = {run};
    OFDMParams longer = plans()[0].p;
    longer.cp_samples = 16;
    struct C { const char* name; OFDMParams sent, own; uint64_t seed_step; };
    const C cs[] = {{"SSB of two runs, one run sent", wide, plans()[1].p, 0},
                    {"FFT 64, a longer prefix sent", longer, plans()[0].p, 0},
                    {"FFT 64, another seed", plans()[0].p, plans()[0].p, 1},
                    {"SSB, another seed", plans()[1].p, plans()[1].p, 1}};
    uint64_t attempts = 0;
    for (const C& c : cs) {
        Stream s = makeStream(c.sent, 48, 8, 10.0);
        const size_t n = static_cast<size_t>(60.0 * s.fs() / static_cast<double>(s.x.size() / 8)) + 1;
        s = makeStream(c.sent, 48, n, 10.0);
        addNoise(s.x, 0, s.x.size(), s.sigma2, 5);
        Run r(configOf(c.own, 48, c.seed_step));
        r.feed(s.x);
        std::printf("  %s: %.0f s, %s\n", c.name, s.seconds(s.x.size()), r.figures().c_str());
        attempts += r.rx.stats().acq_attempts;
        check(s.seconds(s.x.size()) >= 59.0, std::string(c.name) + ": a minute of signal");
        check(r.rx.stats().acquisitions == 0 && r.frames.empty() && r.ids.empty(), std::string(c.name) + ": no lock");
        check(r.capacity_kept, std::string(c.name) + ": the sample buffer keeps its size");
    }
    check(attempts >= 20, "other plans: their preambles were tried");
}

// ---------------------------------------------------------------------------
// A new transmission with new timing after a pause
// ---------------------------------------------------------------------------

void newTiming() {
    // The first transmission is too short to lock on, or long enough. `late`:
    // frames after which the receiver must have taken the new preamble. Where
    // the pilots of the frames cut on the dead timing do not read, the frame
    // that fails is looked at when it ends; where they do read, the preamble
    // that is not at its place is what gives it away. A frame of noise can read
    // as the word (2 of 1100 draws of the fifth case), and the new preamble is
    // then taken when the old lock gives up: one draw of ten may be late.
    struct C { size_t plan, first; double pause; double late; };
    const C cs[] = {{3, 1, 5.0, 0.0}, {3, 3, 1.5, 0.0}, {0, 1, 1.0, 0.0}, {0, 1, 0.0, 0.0},
                    {3, 13, 5.0, 2.3}, {3, 13, 1.5, 2.3}, {0, 13, 1.0, 5.3}, {0, 12, 0.0, 5.3}, {0, 14, 2.3, 2.3},
                    {1, 9, 1.4, 2.3}};
    constexpr uint64_t kDraws = 10;
    for (const C& c : cs) { size_t late_draws = 0; for (uint64_t noise = 1; noise <= kDraws; ++noise) {
        const Stream a = makeStream(plans()[c.plan].p, 48, c.first, 20.0, 7);
        const Stream b = makeStream(plans()[c.plan].p, 48, 24, 20.0, 0, 0.0, 100000);   // packets the first one never sent
        ComplexBuf x(1000, ComplexSample(0.f, 0.f));
        x.insert(x.end(), a.x.begin(), a.x.end());
        x.insert(x.end(), static_cast<size_t>(c.pause * static_cast<double>(a.frameLen())) + 37, ComplexSample(0.f, 0.f));
        const size_t begins = x.size();
        x.insert(x.end(), b.x.begin(), b.x.end());
        addNoise(x, 0, x.size(), a.sigma2, noise);
        Run r(a.cfg);
        // The input that was there when the receiver took the new preamble.
        size_t at = 0, taken = 0;
        while (at < x.size()) {
            at = r.feed(x, at, at + 240);
            if (taken == 0 && r.rx.state() != CarrierRxState::Searching &&
                r.rx.acquisition().at_preamble > begins) taken = at;
        }
        const Ids want = packetsFrom(b, 0, b.frames.size() - 1);
        char tag[160];
        std::snprintf(tag, sizeof tag, "%s, %zu frames, pause %.1f, noise %llu", plans()[c.plan].name, c.first, c.pause,
                      static_cast<unsigned long long>(noise));
        const double late = taken > begins ? static_cast<double>(taken - begins - b.preLen()) / static_cast<double>(b.frameLen()) : 1e9;
        std::printf("  %s: %zu packets, %zu missing, taken %.2f frames after its preamble, %s\n", tag, want.size(),
                    missing(want, r.ids), late, r.figures().c_str());
        check(hasAll(want, r.ids), std::string(tag) + ": every packet of the second transmission");
        check(r.locked() && r.capacity_kept, std::string(tag) + ": locked at the end, the buffer's size kept");
        check(c.late == 0.0 || (r.rx.stats().acquisitions == 2 && r.rx.stats().locks_lost == 1),
              std::string(tag) + ": the lock on the first one is dropped");
        late_draws += c.late > 0.0 && !(late < c.late) ? 1 : 0;
        if (noise == kDraws)
            check(late_draws <= 1, std::string(tag) + ": in time in all draws but one, late in " + std::to_string(late_draws));
    } }
}

/// With afc on the clock loop runs on the dead timing until the new preamble is
/// found, and the samples the receiver then goes back to went through the
/// resampler at its ratios. An attempt that reads them as they are sees a clock
/// that changes inside it: 8 to 12 of 25 failed as Timing.
void newTimingWithClockLoop() {
    for (const size_t pi : {size_t{0}, size_t{2}, size_t{3}}) {
        size_t lost = 0, want_all = 0;
        for (uint64_t draw = 1; draw <= 10; ++draw) {
            // Two preamble spacings ahead of the ten frames: the lock has seen
            // preambles within the superframe before the first one breaks off.
            const size_t heard = 2 * makeStream(plans()[pi].p, 48, 1, 6.0).every();
            const Stream a = makeStream(plans()[pi].p, 48, 20 + heard, 6.0, 7);
            const Stream b = makeStream(plans()[pi].p, 48, 24, 6.0, 0, 0.0, 100000);
            CarrierLinkConfig cfg = a.cfg;
            cfg.afc = true;
            // The first one breaks off inside a frame, another place each time.
            // (Not on its preambles' own cadence: a new one there is taken only
            // when the old lock gives up.)
            const size_t end = a.at(10 + heard) + static_cast<size_t>(draw) * a.frameLen() * 7 / 10 + a.frameLen() / 20;
            ComplexBuf x(1000, ComplexSample(0.f, 0.f));
            x.insert(x.end(), a.x.begin(), a.x.begin() + static_cast<ptrdiff_t>(end));
            x.insert(x.end(), b.x.begin(), b.x.end());
            x.resize(x.size() + 1024);   // the resampler works in blocks of 256
            addNoise(x, 0, x.size(), a.sigma2, 200 + draw);
            Run r(cfg);
            r.feed(x);
            const Ids want = packetsFrom(b, 0, b.frames.size() - 1);
            const size_t m = missing(want, r.ids);
            lost += m; want_all += want.size();
            const std::string tag = std::string(plans()[pi].name) + ", afc on, draw " + std::to_string(draw);
            if (m > 0 || r.rx.stats().acq_attempts != 2)
                std::printf("  %s: %zu missing, %s\n", tag.c_str(), m, r.figures().c_str());
            check(r.rx.stats().acq_attempts == 2 && r.rx.stats().acquisitions == 2, tag + ": the first attempt on it locks");
            check(m == 0, tag + ": every packet of the second transmission");
        }
        std::printf("  %s, afc on: %zu of %zu packets missing\n", plans()[pi].name, lost, want_all);
    }
}

// ---------------------------------------------------------------------------
// Missed preambles, and samples dropped without notice
// ---------------------------------------------------------------------------

void missedPreambles() {
    for (const size_t pi : {size_t{0}, size_t{1}, size_t{3}}) {
        const Stream s = makeStream(plans()[pi].p, 48, pi == 1 ? 40 : 60, 6.0);
        // Preambles by number; the first ones make the lock.
        std::vector<size_t> pre;
        for (size_t i = 0; i < s.frames.size(); ++i) if (s.frames[i].preamble) pre.push_back(i);
        const size_t from = pi == 1 ? 12 : 4;
        // The same place silent, on a signal so strong that silence is far
        // below it: a dropout there costs what one on a frame does.
        {
            ComplexBuf x = s.x;
            const size_t a = s.at(pre[from]) - s.preLen();
            std::fill(x.begin() + static_cast<ptrdiff_t>(a), x.begin() + static_cast<ptrdiff_t>(a + s.preLen()), ComplexSample());
            addNoise(x, 0, x.size(), s.power * std::pow(10.0, -2.8), 62);
            Run r(s.cfg);
            r.feed(x);
            const std::string tag = std::string(plans()[pi].name) + ", a preamble silent at 28 dB";
            const Ids want = packetsFrom(s, 0, s.frames.size() - 1);
            std::printf("  %s: %zu of %zu packets missing, %s\n", tag.c_str(), missing(want, r.ids), want.size(), r.figures().c_str());
            check(r.rx.stats().locks_lost == 0 && r.rx.stats().preambles_missed == 1, tag + ": the lock is kept");
            check(hasAll(want, r.ids), tag + ": it costs nothing");
        }
        // Preambles in a row that cannot be read, the frames between them whole.
        for (const size_t n : {size_t{1}, size_t{2}, size_t{4}}) {
            ComplexBuf x = s.x;
            for (size_t k = 0; k < n; ++k) overwrite(x, s.at(pre[from + k]) - s.preLen(), s.preLen(), s.power, 60 + k);
            addNoise(x, 0, x.size(), s.sigma2, 61);
            Run r(s.cfg);
            r.feed(x);
            const std::string tag = std::string(plans()[pi].name) + ", " + std::to_string(n) + " preambles overwritten";
            const Ids want = packetsFrom(s, 0, s.frames.size() - 1);
            std::printf("  %s: %zu of %zu packets missing, %s\n", tag.c_str(), missing(want, r.ids), want.size(), r.figures().c_str());
            check(r.rx.stats().preambles_missed == n, tag + ": counted");
            check(r.locked() && r.capacity_kept, tag + ": locked at the end, the buffer's size kept");
            check(r.rx.stats().locks_lost == 0 && r.rx.stats().acquisitions == 1, tag + ": the lock is kept");
            check(hasAll(want, r.ids) && r.rx.stats().codewords == r.rx.stats().codewords_ok, tag + ": it costs nothing");
        }
        // On SSB every frame has a preamble. Two of them and the frame between
        // are over too soon to tell a lock that is dead from an interferer that
        // comes on; it costs what stood in them, and no more.
        if (pi == 1) {
            ComplexBuf x = s.x;
            const size_t a = s.at(pre[from]) - s.preLen();
            overwrite(x, a, s.at(pre[from + 1]) - a, s.power, 63);
            addNoise(x, 0, x.size(), s.sigma2, 61);
            Run r(s.cfg);
            r.feed(x);
            const std::string tag = std::string(plans()[pi].name) + ", two preambles and the frame between overwritten";
            std::printf("  %s: %s\n", tag.c_str(), r.figures().c_str());
            check(r.rx.stats().locks_lost == 0 && r.rx.stats().acquisitions == 1 && r.locked(), tag + ": the lock is kept");
            check(r.rx.stats().codewords_ok + 3 >= r.rx.stats().codewords, tag + ": it costs the codewords of one frame");
        }
        // Two of them and all between them, on SSB five: nothing says that the
        // lock still stands. Except where the frame behind the second is whole:
        // its pilots put it behind a preamble, which is then none missed. On
        // SSB the signal has been away for longer than a lock waits.
        {
            ComplexBuf x = s.x;
            const size_t a = s.at(pre[from]) - s.preLen(), last = from + (pi == 1 ? 5 : 1);
            overwrite(x, a, s.at(pre[last]) - a, s.power, 63);
            addNoise(x, 0, x.size(), s.sigma2, 61);
            Run r(s.cfg);
            r.feed(x);
            const std::string tag = std::string(plans()[pi].name) + ", two preambles and all between them overwritten";
            std::printf("  %s: %s\n", tag.c_str(), r.figures().c_str());
            if (pi == 1) {
                check(r.rx.stats().locks_lost == 1 && r.rx.lastLockLoss() == CarrierLockLoss::PreamblesMissed, tag + ": the lock is lost");
                check(r.locked() && r.rx.stats().acquisitions == 2, tag + ": and made again");
            } else {
                check(r.rx.stats().locks_lost == 0 && r.rx.stats().acquisitions == 1 && r.locked(), tag + ": the lock is kept");
                check(hasAll(packetsFrom(s, pre[last], s.frames.size() - pre[last] - 1), r.ids), tag + ": every packet behind them");
            }
        }
    }
}

void slips() {
    struct C { size_t plan; long samples; };   // dropped, or (negative) repeated
    for (const C& c : {C{0, 40}, C{0, 100}, C{0, -40}, C{0, 700}, C{3, 200}, C{3, 1000}, C{3, -300}, C{1, 200}, C{1, 900}}) {
        const Stream s = makeStream(plans()[c.plan].p, 48, 60, 3.0);
        size_t hit = 20;
        while (hit % s.every() != s.every() / 2) ++hit;
        const size_t at = s.at(hit) + s.frameLen() / 3;
        ComplexBuf x(s.x.begin(), s.x.begin() + static_cast<ptrdiff_t>(at));
        x.insert(x.end(), s.x.begin() + static_cast<ptrdiff_t>(static_cast<long>(at) + c.samples), s.x.end());
        addNoise(x, 0, x.size(), s.sigma2, 71);
        Run r(s.cfg);
        r.feed(x);
        char tag[120];
        std::snprintf(tag, sizeof tag, "%s, %ld samples %s without notice", plans()[c.plan].name, std::labs(c.samples),
                      c.samples > 0 ? "dropped" : "repeated");
        // The pilots show the step: the stream is put right where it stands,
        // under the same lock, and the code covers the frame it lay in.
        const Ids want = packetsFrom(s, 0, s.frames.size() - 1);
        const CarrierRx::SlipStatsForTest slip = r.rx.slipStatsForTest();
        size_t word = 0, none = 0;
        for (const CarrierRxFrame& f : r.frames) { word += f.word_ok ? 1 : 0; none += f.stream.failed; }
        std::printf("  %s: repairs %llu, step %lld, %zu of %zu packets missing, %zu codewords failed, word read in %zu of %zu, %s\n",
                    tag, static_cast<unsigned long long>(slip.slips), static_cast<long long>(slip.last), missing(want, r.ids),
                    want.size(), none, word, r.frames.size(), r.figures().c_str());
        check(r.locked() && r.rx.stats().acquisitions == 1 && r.rx.stats().locks_lost == 0, std::string(tag) + ": the lock is kept");
        check(slip.slips == 1 && static_cast<long>(slip.last) == c.samples, std::string(tag) + ": the step is put right, to the sample");
        check(hasAll(want, r.ids) && none == 0, std::string(tag) + ": no packet lost, the frame cut included");
        check(r.capacity_kept, std::string(tag) + ": the sample buffer keeps its size");
    }
}

// ---------------------------------------------------------------------------
// Holes the caller reports, and locks and attempts it ends
// ---------------------------------------------------------------------------

void holes() {
    for (const size_t pi : {size_t{0}, size_t{1}, size_t{3}}) {
        const Stream s = makeStream(plans()[pi].p, 48, 44, 3.0);
        ComplexBuf y = s.x;
        addNoise(y, 0, y.size(), s.sigma2, 81);
        const std::string name = plans()[pi].name;
        const size_t gone = 5 * s.sym() + 13;
        const size_t every = s.every();
        {   // While Locked, in the middle of a frame.
            const size_t hit = 18 - 18 % every + (every > 1 ? 1 : 0);
            const size_t at = s.at(hit) + s.frameLen() / 2;
            Run r(s.cfg);
            // The last frames before it come in one call that may cut one.
            const size_t last = r.feed(y, 0, at - 3 * s.frameLen());
            r.rx.process(y.data() + last, at - last, 1);
            r.take();
            check(r.locked() && r.rx.buffered() > s.frameLen(), name + ", a hole while locked: locked before it, with frames waiting");
            r.rx.notifySamplesLost();
            r.take();
            check(r.rx.state() == CarrierRxState::Searching && r.rx.lastLockLoss() == CarrierLockLoss::SamplesLost &&
                      r.rx.stats().locks_lost == 1, name + ", a hole while locked: the lock ends as SamplesLost");
            check(r.rx.buffered() == 0, name + ", a hole while locked: nothing before it is kept");
            const Ids before = packetsFrom(s, 0, hit);
            check(!before.empty() && r.ids == before, name + ", a hole while locked: every frame before it is decoded");
            r.feed(y, at + gone, y.size());
            const size_t next = every == 1 ? hit + 1 : (hit / every + 1) * every;
            const Ids after = packetsFrom(s, next, s.frames.size() - next - 1);
            std::printf("  %s, a hole while locked: %s\n", name.c_str(), r.figures().c_str());
            check(r.locked() && r.rx.stats().acquisitions == 2 && r.rx.stats().acq_attempts == 2, name + ", a hole while locked: one new lock");
            check(hasAll(after, r.ids) && r.capacity_kept, name + ", a hole while locked: every packet from the next preamble on");
        }
        for (const bool told : {true, false}) {   // while Acquiring: a hole, or dropLock()
            const std::string tag = name + (told ? ", a hole while acquiring" : ", dropLock() while acquiring");
            // The middle of the attempt's third frame.
            const size_t at = s.at(2) + s.frameLen() / 2;
            Run r(s.cfg);
            r.feed(y, 0, at);
            check(r.rx.state() == CarrierRxState::Acquiring, tag + ": acquiring before it");
            if (told) r.rx.notifySamplesLost(); else r.rx.dropLock();
            check(r.rx.state() == CarrierRxState::Searching && r.rx.stats().locks_lost == 0, tag + ": the attempt ends, and no lock was lost");
            check(r.failed(told ? CarrierAcquireFail::SamplesLost : CarrierAcquireFail::Requested) == 1, tag + ": counted with its reason");
            check(!told || r.rx.buffered() == 0, tag + ": nothing before the hole is kept");
            r.feed(y, at + (told ? gone : 0), y.size());
            const size_t next = told ? (2 / every + 1) * every : every;
            const Ids want = packetsFrom(s, next, s.frames.size() - next - 1);
            std::printf("  %s: %s\n", tag.c_str(), r.figures().c_str());
            check(r.locked() && r.rx.stats().acquisitions == 1 && r.rx.stats().acq_attempts == 2, tag + ": the next attempt locks");
            check(hasAll(want, r.ids) && r.capacity_kept, tag + ": every packet from the next preamble on");
        }
    }
}

// ---------------------------------------------------------------------------
// Samples that are not a number
// ---------------------------------------------------------------------------

void notNumber() {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (const size_t pi : {size_t{0}, size_t{1}, size_t{3}}) {
        const Stream s = makeStream(plans()[pi].p, 48, 44, 6.0);
        const size_t every = s.every();
        for (const bool locked : {false, true})
            for (const bool screen : {true, false}) {
                const size_t hit = locked ? 18 - 18 % every + (every > 1 ? 1 : 0) : 1;
                ComplexBuf y = s.x;
                addNoise(y, 0, y.size(), s.sigma2, 91);
                for (size_t k = 0; k < 5; ++k) y[s.at(hit) + s.frameLen() / 2 + k] = ComplexSample(nan, nan);
                Run r(s.cfg);
                r.rx.setGuardsForTest(screen, true);
                r.feed(y);
                const std::string tag = std::string(plans()[pi].name) + ", not a number while " + (locked ? "locked" : "acquiring") +
                                        (screen ? ", screened" : ", not screened");
                std::printf("  %s: rejected %llu, resets %llu, %s\n", tag.c_str(), (unsigned long long)r.rx.stats().samples_rejected,
                            (unsigned long long)r.rx.stats().state_resets, r.figures().c_str());
                const size_t next = screen ? 0 : (hit / every + 1) * every;
                const Ids want = packetsFrom(s, next, s.frames.size() - next - 1);
                check(r.rx.stats().samples_rejected == (screen ? 5u : 0u), tag + ": the screen's count");
                // Every attempt that starts before them ends at them.
                const uint64_t ended = screen ? 0 : locked ? 1 : hit / every + 1;
                check(r.rx.stats().state_resets == ended, tag + ": the state's count");
                if (!screen && locked) check(r.rx.lastLockLoss() == CarrierLockLoss::StateInvalid && r.rx.stats().locks_lost == 1, tag + ": the lock ends as StateInvalid");
                if (!screen && !locked) check(r.failed(CarrierAcquireFail::SamplesLost) == ended && r.rx.stats().locks_lost == 0, tag + ": the attempt fails");
                if (screen) check(r.rx.stats().locks_lost == 0 && r.rx.stats().acq_attempts == 1, tag + ": nothing else happens");
                check(r.locked() && hasAll(want, r.ids) && r.capacity_kept, tag + ": every packet from the next lock on");
            }
    }
}

// ---------------------------------------------------------------------------
// The lowest mode
// ---------------------------------------------------------------------------

void lowestMode() {
    for (const size_t pi : {size_t{0}, size_t{1}, size_t{3}}) {
        // The mode with the lowest loss point this plan carries.
        int mode = -1;
        for (int m = 0; m < 256; ++m) {
            if (linkMode(static_cast<uint8_t>(m)) == nullptr) continue;
            try { configOf(plans()[pi].p, static_cast<uint8_t>(m)); } catch (const std::exception&) { continue; }
            if (mode < 0 || linkModeLossPointDb(static_cast<uint8_t>(m)) < linkModeLossPointDb(static_cast<uint8_t>(mode))) mode = m;
        }
        const Stream s = makeStream(plans()[pi].p, static_cast<uint8_t>(mode), 60, 1.0);
        ComplexBuf y = s.x;
        addNoise(y, 0, y.size(), s.sigma2, 101);
        Run r(s.cfg);
        r.feed(y);
        size_t gap = 0, longest = 0;
        for (const CarrierRxFrame& f : r.frames) { gap = f.stream.decoded > 0 ? 0 : gap + 1; longest = std::max(longest, gap); }
        const std::string tag = std::string(plans()[pi].name) + ", mode " + std::to_string(mode);
        std::printf("  %s at %.2f dB: %zu frames of %.2f s, at most %zu in a row without a codeword, %s\n", tag.c_str(),
                    static_cast<double>(linkModeLossPointDb(static_cast<uint8_t>(mode))) + 1.0, r.frames.size(),
                    s.seconds(s.frameLen()), longest, r.figures().c_str());
        check(r.frames.size() >= 55 && r.rx.stats().acquisitions == 1 && r.rx.stats().locks_lost == 0 && r.locked(),
              tag + ": one lock from the start to the end");
        check(r.rx.stats().codewords_ok > 0 && r.capacity_kept, tag + ": it decodes, and the buffer's size is kept");
        if (pi != 1) continue;

        // A codeword of this mode takes more than three frames, so few of them
        // fail in a stretch longer than the limit of 8 frames: that alone does
        // not end the lock. The preambles stay whole.
        y = s.x;
        for (size_t i = 0; i < 6; ++i) overwrite(y, s.at(25 + i), s.frameLen(), s.power, 105 + i);
        addNoise(y, 0, y.size(), s.sigma2 / 4.0, 102);
        Run q(s.cfg);
        q.feed(y);
        size_t failed = 0, most_failed = 0;
        gap = longest = 0;
        for (const CarrierRxFrame& f : q.frames) {
            gap = f.stream.decoded > 0 ? 0 : gap + 1;
            failed = f.stream.decoded > 0 ? 0 : failed + f.stream.failed;
            longest = std::max(longest, gap);
            most_failed = std::max(most_failed, failed);
        }
        std::printf("  %s, six frames overwritten: at most %zu in a row without a codeword, %zu codewords failed in a row, %s\n",
                    tag.c_str(), longest, most_failed, q.figures().c_str());
        check(longest >= 8 && most_failed > 0 && most_failed < 4, tag + ", six frames overwritten: past the limit of frames, not of codewords");
        check(q.rx.stats().locks_lost == 0 && q.rx.stats().acquisitions == 1 && q.locked(), tag + ", six frames overwritten: the lock is kept");
    }
}

// ---------------------------------------------------------------------------
// The limits on what an attempt holds
// ---------------------------------------------------------------------------

// Input that is all but silent, as a filter leaves it on its way to zero: a
// processor takes a hundred times as long over numbers that small unless it is
// told to take them as zero.
void tiny() {
    const Stream s = makeStream(plans()[3].p, 48, 4, 20.0);
    std::mt19937 rng(7);
    std::normal_distribution<float> nd(0.f, 1.f);
    const auto spent = [&](float level) {
        ComplexBuf x(static_cast<size_t>(s.cfg.ofdm.sample_rate));
        for (ComplexSample& v : x) v = ComplexSample(level * nd(rng), level * nd(rng));
        double least = 1e9;
        for (int k = 0; k < 3; ++k) {
            CarrierRx rx(s.cfg);
            const std::clock_t t0 = std::clock();
            for (size_t at = 0; at < x.size(); at += 4800) rx.process(x.data() + at, std::min<size_t>(4800, x.size() - at));
            least = std::min(least, static_cast<double>(std::clock() - t0) / CLOCKS_PER_SEC);
        }
        return least;
    };
    const double noise = spent(0.1f), small = spent(1e-39f);
    std::printf("  a second of noise takes %.3f s, one of numbers near 1e-39 %.3f s\n", noise, small);
    check(small < 4.0 * noise + 0.05, "very small numbers take no longer");
    // The caller's own arithmetic keeps them.
    volatile float half = 1e-39f;
    half = half * 0.5f;
    check(half > 0.f, "the caller's setting is put back");
}

void limits() {
    {   // Preambles where they belong and nothing between them, on frames so
        // long that an attempt may hold six of them and not eight.
        OFDMParams o = airtest::ofdmOf(32768, 192000, CyclicPrefix::CP_1_8, 0);
        CarrierRun low; low.first_freq = -64; low.count = 64;
        CarrierRun high; high.first_freq = 1; high.count = 64;
        o.explicit_runs = {low, high};
        constexpr size_t kQuiet = 8;
        Stream s = makeStream(o, 48, 11, 20.0);
        ComplexBuf quiet(s.x.begin(), s.x.begin() + static_cast<ptrdiff_t>(s.at(kQuiet - 1) + s.frameLen()));
        for (size_t i = 0; i < kQuiet; ++i) overwrite(quiet, s.at(i), s.frameLen(), s.power / 10.0, 110 + i);
        const size_t limit = 64u * 1024u * 1024u / sizeof(ComplexSample);
        Run r(s.cfg);
        const size_t pitch = s.frameLen() + s.preLen() / s.every();
        check(8 * pitch > limit && 6 * pitch < limit, "the memory limit: between six frames and the word's deadline");
        const auto feed = [&](const ComplexBuf& x) {
            for (size_t at = 0; at < x.size(); at += 48000) { r.rx.process(x.data() + at, std::min<size_t>(48000, x.size() - at)); r.take(); }
        };
        feed(quiet);
        std::printf("  the memory limit: %zu samples given, limit %zu, most held %llu, %s\n", quiet.size(), limit,
                    (unsigned long long)r.rx.stats().hold_samples_max, r.figures().c_str());
        check(r.failed(CarrierAcquireFail::SamplesLost) >= 1, "the memory limit: the attempt fails as SamplesLost");
        check(r.rx.stats().hold_samples_max <= limit, "the memory limit: no more is held");
        check(r.capacity_kept, "the memory limit: the sample buffer keeps its size");
        // It goes on: the transmission that follows is taken.
        addNoise(s.x, 0, s.x.size(), s.sigma2, 120);
        feed(s.x);
        std::printf("  the memory limit, a transmission after it: %s\n", r.figures().c_str());
        check(r.locked() && r.rx.stats().acquisitions == 1, "the memory limit: the next transmission is locked on");
        check(r.capacity_kept, "the memory limit: the sample buffer keeps its size to the end");
    }
    {   // One frame a call while three come in: the backlog grows to the cap.
        const Stream s = makeStream(plans()[0].p, 48, 160, 6.0);
        ComplexBuf y = s.x;
        addNoise(y, 0, y.size(), s.sigma2, 130);
        Run r(s.cfg);
        const size_t part = 3 * s.frameLen();
        size_t at = 0;
        const auto step = [&] {
            const size_t n = std::min(part, y.size() - at);
            r.rx.process(y.data() + at, n, 1);
            at += n;
            r.take();
        };
        // The cap: 20 frames and the preambles among them, and two frames more.
        const size_t cap = kAirAcquireEndFrames * s.frameLen() + (1 + (kAirAcquireEndFrames - 1) / s.every()) * s.preLen() +
                           2 * (s.preLen() + s.frameLen());
        while (at < y.size() && !(r.locked() && r.rx.buffered() + part > cap)) step();
        check(r.locked(), "the cap: a backlog behind a lock");
        const size_t backlog = r.rx.buffered();
        r.rx.dropLock();
        const uint64_t cut0 = r.failed(CarrierAcquireFail::SamplesLost);
        int calls = 0;
        while (at < y.size() && r.failed(CarrierAcquireFail::SamplesLost) == cut0 && calls < 40) { step(); ++calls; }
        std::printf("  the cap: backlog %zu samples, attempt cut after %d calls, %s\n", backlog, calls, r.figures().c_str());
        check(r.failed(CarrierAcquireFail::SamplesLost) > cut0, "the cap: the attempt fails as SamplesLost");
        check(r.capacity_kept, "the cap: the sample buffer keeps its size");
        const size_t cut_at = at;
        const uint64_t locks = r.rx.stats().acquisitions;
        const uint64_t cuts = r.failed(CarrierAcquireFail::SamplesLost);
        while (at < y.size() && r.rx.stats().acquisitions == locks) step();
        std::printf("  the cap, afterward: %llu more cut, the next lock %.1f s of signal later, %s\n",
                    (unsigned long long)(r.failed(CarrierAcquireFail::SamplesLost) - cuts), s.seconds(at - cut_at), r.figures().c_str());
        check(r.rx.stats().acquisitions > locks && r.capacity_kept, "the cap: the receiver locks again, the buffer's size kept");
    }
}

// ---------------------------------------------------------------------------
// A lock two symbols early
// ---------------------------------------------------------------------------

void earlyPreamble() {
    for (size_t pi = 0; pi < plans().size(); ++pi) {
        const Stream s = makeStream(plans()[pi].p, 48, 30, 6.0);
        // The first preamble two symbols early, noise up to the first frame.
        const size_t early = 2 * s.sym();
        ComplexBuf x(1000 + early, ComplexSample(0.f, 0.f));
        const size_t base = x.size();
        x.insert(x.end(), s.x.begin(), s.x.end());
        std::copy(s.x.begin(), s.x.begin() + static_cast<ptrdiff_t>(s.preLen()), x.begin() + static_cast<ptrdiff_t>(base - early));
        overwrite(x, base + s.preLen() - early, early, s.power, 140 + pi);
        addNoise(x, 0, x.size(), s.sigma2, 150 + pi);
        Run r(s.cfg);
        const size_t ended = r.feed(x, 0, x.size(), [&] {
            uint64_t n = 0;
            for (const uint64_t f : r.rx.stats().acq_failed) n += f;
            return n > 0;
        });
        const std::string tag = std::string(plans()[pi].name) + ", a preamble two symbols early";
        const double frames = static_cast<double>(ended - base) / static_cast<double>(s.frameLen());
        check(r.rx.stats().acquisitions == 0, tag + ": no lock is confirmed on it");
        r.feed(x, ended, x.size());
        std::printf("  %s: ended %.2f frames after it (reason %d), %s\n", tag.c_str(), frames,
                    r.failed(CarrierAcquireFail::PreambleAbsent) ? static_cast<int>(idx(CarrierAcquireFail::PreambleAbsent)) : 0,
                    r.figures().c_str());
        check(r.failed(CarrierAcquireFail::PreambleAbsent) == 1 && r.rx.stats().acq_attempts == 2, tag + ": the attempt fails at the next preamble");
        const Ids want = packetsFrom(s, s.every(), s.frames.size() - s.every() - 1);
        const double off = static_cast<double>(r.rx.acquisition().at_preamble) - static_cast<double>(base + s.at(s.every()));
        check(std::fabs(off) <= static_cast<double>(s.cfg.ofdm.cpLength()), tag + ": the next lock stands on the next preamble");
        check(r.locked() && hasAll(want, r.ids) && r.capacity_kept, tag + ": every packet from that preamble on");
    }
}

// ---------------------------------------------------------------------------
// A lock with the wrong counter
// ---------------------------------------------------------------------------

void wrongCounter() {
    for (const size_t pi : {size_t{0}, size_t{1}, size_t{3}}) {
        const Stream s = makeStream(plans()[pi].p, 48, pi == 3 ? 130 : 60, 6.0);
        ComplexBuf y = s.x;
        addNoise(y, 0, y.size(), s.sigma2, 161);
        for (const uint32_t wrong : {1u, 13u}) {
            Run r(s.cfg);
            r.rx.setAcquisitionForTest(airWordEncode(s.mode, 0), wrong * static_cast<uint32_t>(s.every()) % kAirSuperframeFrames);
            // It ends by a look, which moves the lock, or by a preamble that is not
            // where the wrong count puts it.
            const size_t ended = r.feed(y, 0, y.size(), [&] { return r.rx.stats().locks_lost + r.rx.stats().lock_moves > 0; });
            const std::string tag = std::string(plans()[pi].name) + ", counter off by " + std::to_string(wrong * s.every());
            const double sec = s.seconds(ended - s.preLen());
            // The frames of the wrong lock: where the count breaks off, the receiver
            // has put itself right in the same call.
            size_t failed = 0, word = 0, decoded = 0;
            for (size_t i = 0; i < r.frames.size(); ++i) {
                const CarrierRxFrame& f = r.frames[i];
                if (i > 0 && f.counter != (r.frames[i - 1].counter + 1) % kAirSuperframeFrames) break;
                failed += f.stream.failed; decoded += f.stream.decoded; word += f.word_ok ? 1 : 0;
            }
            std::printf("  %s: held %.2f s (%zu frames, %zu codewords failed, word read in %zu), ended by %d, packets %zu, %s\n", tag.c_str(), sec,
                        r.frames.size(), failed, word, static_cast<int>(r.rx.lastLockLoss()), r.ids.size(), r.figures().c_str());
            // Ten seconds without a codeword, then a look of at most 20 frames.
            const double limit = 10.0 + 20.0 * s.seconds(s.frameLen());
            check(decoded == 0 && r.rx.stats().locks_lost + r.rx.stats().lock_moves == 1, tag + ": decodes nothing and ends");
            check(r.rx.stats().lock_moves == 1 || r.rx.lastLockLoss() == CarrierLockLoss::SamplesLost ||
                      r.rx.lastLockLoss() == CarrierLockLoss::PreamblesMissed,
                  tag + ": by a look, or by a preamble");
            check(sec < limit, tag + ": within the limit of " + std::to_string(limit) + " s");
            r.feed(y, ended, y.size());
            check(r.locked() && r.rx.stats().acquisitions + r.rx.stats().lock_moves == 2 && !r.ids.empty(),
                  tag + ": the next lock is right");
        }
    }
}

/// A right lock through a stretch so noisy that no codeword of a dense mode
/// decodes while the pilots go on reading: longer than the limit for a lock that
/// does not look alive.
void noisyStretch() {
    for (const size_t pi : {size_t{0}, size_t{1}}) {
        const size_t limit = pi == 0 ? 13 : 8, noisy = limit + 3, from = 20;
        const uint8_t mode = pi == 0 ? 32 : 12;
        const Stream s = makeStream(plans()[pi].p, mode, 60, 6.0);
        ComplexBuf y = s.x;
        addNoise(y, 0, y.size(), s.sigma2, 171);
        const size_t at = s.at(from) - s.preLen();
        addNoise(y, at, s.at(from + noisy) - s.preLen() - at, s.power, 172);
        Run r(s.cfg);
        r.feed(y);
        size_t gap = 0, longest = 0, word = 0;
        for (const CarrierRxFrame& f : r.frames) { gap = f.stream.decoded > 0 ? 0 : gap + 1; longest = std::max(longest, gap); word += f.word_ok ? 1 : 0; }
        const std::string tag = std::string(plans()[pi].name) + ", mode " + std::to_string(mode) + ", a noisy stretch";
        std::printf("  %s: at most %zu frames in a row without a codeword, word read in %zu of %zu, %s\n", tag.c_str(), longest, word,
                    r.frames.size(), r.figures().c_str());
        check(longest > limit, tag + ": longer than the shorter limit");
        check(r.rx.stats().locks_lost == 0 && r.rx.stats().acquisitions == 1 && r.locked(), tag + ": the lock is kept");
    }
}

// ---------------------------------------------------------------------------
// A narrow interferer that hides the preambles
// ---------------------------------------------------------------------------

/// A band of noise about 1 % of the sample rate wide, 6 dB over the noise, comes
/// on during a lock. It covers preambles and buries a few pilots of every
/// symbol, while the codewords decode. The lock must outlive it: lost, it does
/// not come back beside the interferer.
void interferer() {
    const Stream s = makeStream(plans()[1].p, 48, 60, 4.5);
    for (uint64_t draw = 0; draw < 6; ++draw) {
        ComplexBuf y = s.x;
        addNoise(y, 0, y.size(), s.sigma2, 300 + draw);
        std::mt19937_64 rng(400 + draw);
        std::normal_distribution<double> g(0.0, std::sqrt(0.5 * s.sigma2 * std::pow(10.0, 0.6) * (1.0 - 0.97 * 0.97)));
        const std::complex<double> pole = std::polar(0.97, kTwoPi * 0.1);
        std::complex<double> v(0.0, 0.0);
        for (size_t i = s.at(3) + 1000 * draw; i < y.size(); ++i) {
            const double re = g(rng), im = g(rng);
            v = pole * v + std::complex<double>(re, im);
            y[i] += ComplexSample(v);
        }
        Run r(s.cfg);
        r.feed(y);
        const CarrierRxStats& st = r.rx.stats();
        size_t word = 0, late = 0, done = 0, ok = 0;
        for (size_t i = 6; i < r.frames.size(); ++i) {   // the noise on each carrier is known again
            ++late; word += r.frames[i].word_ok ? 1 : 0;
            done += r.frames[i].stream.completed; ok += r.frames[i].stream.decoded;
        }
        const std::string tag = std::string(plans()[1].name) + ", an interferer, draw " + std::to_string(draw);
        std::printf("  %s: word read in %zu of %zu frames, codewords %zu of %zu after it settled, %s\n", tag.c_str(), word, late, ok, done,
                    r.figures().c_str());
        check(st.preambles_missed >= 4, tag + ": it hides preambles");
        check(st.acquisitions == 1 && st.locks_lost == 0 && r.locked(), tag + ": the lock is kept");
        check(late >= 50 && done >= 50 && ok + 1 >= done, tag + ": the codewords decode");
        check(4 * word >= 3 * late, tag + ": the word reads in three frames of four");
    }
}

// ---------------------------------------------------------------------------
// The edge of a steep filter, and symbols with samples missing, at dense modes
// ---------------------------------------------------------------------------

/// A receive filter 5 dB down at the outermost carriers, half a prefix long.
/// The pilots there say what the channel is, though no path explains them: set
/// aside as noisy they would leave the carriers beside them to a guess, and
/// 4096-QAM would lose whole codewords with 3 dB to spare.
void filterEdge() {
    const Stream s = makeStream(plans()[3].p, 43, 60, 3.5);
    int top = 0;
    for (const CarrierRun& r : computeAllocation(s.cfg.ofdm).runs)
        top = std::max({top, std::abs(r.first_freq), std::abs(r.first_freq + static_cast<int>(r.count) - 1)});
    const double edge = static_cast<double>(top) / static_cast<double>(s.cfg.ofdm.fft_size);
    const int half = static_cast<int>(s.cfg.ofdm.cpLength()) / 4;
    std::vector<double> h(static_cast<size_t>(2 * half + 1));
    const auto levelAtEdge = [&](double fc) {   // a windowed sinc cut off at fc, its gain at 0 Hz one
        double sum = 0.0, at = 0.0;
        for (int i = -half; i <= half; ++i) {
            const double u = static_cast<double>(i) / (half + 1);
            const double w = 0.42 + 0.5 * std::cos(0.5 * kTwoPi * u) + 0.08 * std::cos(kTwoPi * u);
            double& q = h[static_cast<size_t>(i + half)];
            q = w * (i != 0 ? std::sin(kTwoPi * fc * i) / (0.5 * kTwoPi * i) : 2.0 * fc);
            sum += q; at += q * std::cos(kTwoPi * edge * i);
        }
        for (double& q : h) q /= sum;
        return at / sum;
    };
    double lo = 0.2 * edge, hi = 0.5;
    for (int i = 0; i < 40; ++i) { const double m = 0.5 * (lo + hi); (levelAtEdge(m) < std::pow(10.0, -5.0 / 20.0) ? lo : hi) = m; }
    levelAtEdge(hi);
    ComplexBuf x(s.x.size());
    for (size_t i = 0; i < x.size(); ++i) {
        std::complex<double> v(0.0, 0.0);
        for (size_t k = 0; k < h.size() && k <= i; ++k) v += h[k] * std::complex<double>(s.x[i - k]);
        x[i] = ComplexSample(v);
    }
    for (uint64_t draw = 0; draw < 6; ++draw) {
        ComplexBuf y = x;
        addNoise(y, 0, y.size(), s.sigma2, 500 + draw);
        Run r(s.cfg);
        r.feed(y);
        size_t done = 0, ok = 0;
        for (size_t i = 3; i < r.frames.size(); ++i) { done += r.frames[i].stream.completed; ok += r.frames[i].stream.decoded; }
        const std::string tag = std::string(plans()[3].name) + ", 4096-QAM behind a steep filter, draw " + std::to_string(draw);
        std::printf("  %s: codewords %zu of %zu, %s\n", tag.c_str(), ok, done, r.figures().c_str());
        check(done > 500 && ok + 2 >= done, tag + ": the codewords decode");
    }
}

/// Samples lost again and again at 64-QAM and up. The cells of a symbol with
/// samples missing are erased; told to the decoder as sure they would take the
/// codewords with them that the code covers otherwise.
void manySlips() {
    const Stream s = makeStream(plans()[3].p, 32, 140, 6.0);
    ComplexBuf x;
    size_t from = 0, losses = 0;
    for (size_t frame = 15; frame + 10 < s.frames.size(); frame += 15, ++losses) {
        const size_t at = s.at(frame) + (losses % 4 + 1) * s.frameLen() / 6;
        x.insert(x.end(), s.x.begin() + static_cast<ptrdiff_t>(from), s.x.begin() + static_cast<ptrdiff_t>(at));
        from = at + 400;
    }
    x.insert(x.end(), s.x.begin() + static_cast<ptrdiff_t>(from), s.x.end());
    addNoise(x, 0, x.size(), s.sigma2, 72);
    Run r(s.cfg);
    r.feed(x);
    size_t none = 0, done = 0;
    for (const CarrierRxFrame& f : r.frames) { none += f.stream.failed; done += f.stream.completed; }
    const uint64_t repairs = r.rx.slipStatsForTest().slips;
    std::printf("  %s, mode 32, %zu losses of 400 samples: repairs %llu, codewords failed %zu of %zu, %s\n", plans()[3].name, losses,
                static_cast<unsigned long long>(repairs), none, done, r.figures().c_str());
    check(losses == 8 && repairs == losses, "each loss is put right");
    check(r.rx.stats().acquisitions == 1 && r.locked(), "under one lock");
    check(done > 1000 && none <= losses, "the code covers the symbols they lie in");
}

// ---------------------------------------------------------------------------
// Two equal paths that fade: figures
// ---------------------------------------------------------------------------

/// One path's gain: a Gaussian Doppler spectrum of spread fd Hz (2 sigma).
struct Fader {
    std::vector<double> f, ph;
    double a = 0.0;
    Fader(std::mt19937_64& r, double fd, double power) {
        std::normal_distribution<double> n;
        constexpr int M = 24;
        for (int i = 0; i < M; ++i) {
            f.push_back(n(r) * fd * 0.5);
            ph.push_back(kTwoPi * static_cast<double>(r() >> 32) / 4294967296.0);
        }
        a = std::sqrt(power / M);
    }
    std::complex<double> at(double t) const {
        std::complex<double> s(0.0, 0.0);
        for (size_t i = 0; i < f.size(); ++i) s += std::polar(a, kTwoPi * f[i] * t + ph[i]);
        return s;
    }
};

void fade(size_t pi, double fd, size_t runs, double over_db, size_t n_frames) {
    const Stream s = makeStream(plans()[pi].p, 48, n_frames, over_db, 40);
    const size_t echo = pi == 1 ? 16 : 20u * plans()[pi].p.fft_size / 256u;
    uint64_t cw = 0, ok = 0, lost = 0, locks = 0, missed = 0, look = 0, attempts = 0, by[11] = {};
    size_t got = 0, sent = 0;
    for (size_t t = 0; t < runs; ++t) {
        std::mt19937_64 rng(9000 + t);
        const Fader a(rng, fd, 0.5), b(rng, fd, 0.5);
        ComplexBuf x(s.x.size());
        constexpr size_t kStep = 32;
        for (size_t i = 0; i < x.size(); i += kStep) {
            const std::complex<double> a0 = a.at(static_cast<double>(i) / s.fs()), a1 = a.at(static_cast<double>(i + kStep) / s.fs());
            const std::complex<double> b0 = b.at(static_cast<double>(i) / s.fs()), b1 = b.at(static_cast<double>(i + kStep) / s.fs());
            for (size_t k = 0; k < kStep && i + k < x.size(); ++k) {
                const double u = static_cast<double>(k) / kStep;
                std::complex<double> v = (a0 + (a1 - a0) * u) * std::complex<double>(s.x[i + k]);
                if (i + k >= echo) v += (b0 + (b1 - b0) * u) * std::complex<double>(s.x[i + k - echo]);
                x[i + k] = ComplexSample(static_cast<float>(v.real()), static_cast<float>(v.imag()));
            }
        }
        addNoise(x, 0, x.size(), s.sigma2, 10000 + t);
        Run r(s.cfg);
        r.feed(x);
        const CarrierRxStats& st = r.rx.stats();
        cw += st.codewords; ok += st.codewords_ok; lost += st.locks_lost; locks += st.acquisitions;
        missed += st.preambles_missed; look += st.lookback_relocks; attempts += st.acq_attempts;
        for (size_t i = 0; i < 11; ++i) by[i] += st.acq_failed[i];
        got += r.ids.size();
        sent += packetsFrom(s, 0, n_frames).size();
    }
    std::printf("  %s, %.1f Hz, %+.1f dB: packets %zu of %zu, codewords %llu of %llu, attempts %llu, locks %llu, lost %llu, "
                "look-back %llu, missed %llu; failed by reason", plans()[pi].name, fd, over_db, got, sent, (unsigned long long)ok,
                (unsigned long long)cw, (unsigned long long)attempts, (unsigned long long)locks, (unsigned long long)lost,
                (unsigned long long)look, (unsigned long long)missed);
    for (size_t i = 1; i < 11; ++i) std::printf(" %llu", (unsigned long long)by[i]);
    std::printf("\n");
}

/// Crashes of white noise 6 dB over the signal, each a tenth of a frame long, one
/// every three frames on average, in QPSK 2/3. The cells under them say nothing, and
/// the code makes up for them if the decoder is told which they are.
void bursts() {
    constexpr size_t kFrames = 60, kRuns = 4;
    for (size_t pi = 0; pi < 4; ++pi) {
        const Stream s = makeStream(plans()[pi].p, 10, kFrames, 6.0);
        const double frame = static_cast<double>(s.x.size()) / static_cast<double>(kFrames);
        double power = 0.0;
        for (const ComplexSample& c : s.x) power += static_cast<double>(std::norm(c));
        power /= static_cast<double>(s.x.size());
        uint64_t cw = 0, ok = 0, lost = 0;
        size_t hit = 0;
        for (size_t t = 0; t < kRuns; ++t) {
            ComplexBuf x = s.x;
            addNoise(x, 0, x.size(), s.sigma2, 5000 + t);
            std::mt19937_64 rng(4242 + t);
            const size_t len = static_cast<size_t>(0.1 * frame);
            for (size_t at = static_cast<size_t>(6.0 * frame);; at += len) {
                at += static_cast<size_t>(-std::log(1.0 - static_cast<double>(rng() >> 32) / 4294967296.0) * 3.0 * frame);
                if (at + len >= x.size()) break;
                addNoise(x, at, len, 4.0 * power, 700000 + 1000 * t + hit++);
            }
            Run r(s.cfg);
            r.feed(x);
            cw += r.rx.stats().codewords; ok += r.rx.stats().codewords_ok; lost += r.rx.stats().locks_lost;
        }
        char m[200];
        std::snprintf(m, sizeof m, "%s: %zu crashes, %llu of %llu codewords lost, locks lost %llu", plans()[pi].name, hit,
                      (unsigned long long)(cw - ok), (unsigned long long)cw, (unsigned long long)lost);
        std::printf("  %s\n", m);
        check(hit > 40 && cw > 500 && 50 * (cw - ok) < cw && lost == 0, m);
    }
}

/// `y` with the band of noise of interferer() on it from sample `from` to `to`,
/// `db` over the noise.
void addBand(ComplexBuf& y, size_t from, size_t to, double sigma2, double db, uint64_t seed) {
    std::mt19937_64 rng(seed);
    std::normal_distribution<double> g(0.0, std::sqrt(0.5 * sigma2 * std::pow(10.0, 0.1 * db) * (1.0 - 0.97 * 0.97)));
    const std::complex<double> pole = std::polar(0.97, kTwoPi * 0.1);
    std::complex<double> v(0.0, 0.0);
    for (size_t i = from; i < std::min(to, y.size()); ++i) {
        const double re = g(rng), im = g(rng);
        v = pole * v + std::complex<double>(re, im);
        y[i] += ComplexSample(v);
    }
}

/// The same in the lowest mode, whose codewords take three frames and a half:
/// frames in which none ends are not frames that failed.
void interfererLowest() {
    const Stream s = makeStream(plans()[1].p, 0, 70, 4.5);
    for (uint64_t draw = 0; draw < 6; ++draw) {
        ComplexBuf y = s.x;
        addNoise(y, 0, y.size(), s.sigma2, 300 + draw);
        addBand(y, s.at(15) + 1000 * draw, y.size(), s.sigma2, 6.0, 400 + draw);
        Run r(s.cfg);
        r.feed(y);
        const CarrierRxStats& st = r.rx.stats();
        const std::string tag = "SSB, mode 0, an interferer, draw " + std::to_string(draw);
        std::printf("  %s: %s\n", tag.c_str(), r.figures().c_str());
        check(st.acquisitions == 1 && st.locks_lost == 0 && r.locked(), tag + ": the lock is kept");
        check(st.codewords >= 17 && st.codewords_ok + 1 >= st.codewords, tag + ": the codewords decode");
    }
}

/// A strong band of noise comes on once and goes. Its noise is to be known a
/// frame later, not at the next preamble.
void interfererOnset() {
    const Stream s = makeStream(plans()[3].p, 48, 80, 10.0);
    uint64_t lost = 0;
    for (uint64_t draw = 0; draw < 8; ++draw) {
        ComplexBuf y = s.x;
        addNoise(y, 0, y.size(), s.sigma2, 500 + draw);
        addBand(y, s.at(20) + 700 * draw, s.at(50), s.sigma2, 20.0, 600 + draw);
        Run r(s.cfg);
        r.feed(y);
        const CarrierRxStats& st = r.rx.stats();
        const std::string tag = "FFT 256, an interferer comes on, draw " + std::to_string(draw);
        std::printf("  %s: %s\n", tag.c_str(), r.figures().c_str());
        check(st.acquisitions == 1 && st.locks_lost == 0 && r.locked(), tag + ": the lock is kept");
        // Those of the frames it comes on and goes in, whose noise is not yet known.
        check(st.codewords >= 110 && st.codewords_ok + 4 >= st.codewords, tag + ": at most four codewords are lost");
        lost += st.codewords - st.codewords_ok;
    }
    check(lost <= 16, "an interferer comes on: at most two codewords a time are lost on average");
}

/// Samples lost beside an interferer, one that has long been there and one that
/// comes on in the very frame. The pilots put it right under the same lock:
/// lost, a lock does not come back beside an interferer.
void lossBeside() {
    struct C { size_t plan; double db; size_t lost, on; };   // the interferer over the noise, samples lost, its first frame
    for (const C& c : {C{1, 6.0, 480, 5}, C{1, 6.0, 480, 20}, C{0, 12.0, 100, 20}, C{3, 15.0, 100, 20}, C{3, 15.0, 2000, 20}}) {
        const Stream s = makeStream(plans()[c.plan].p, 48, 60, 6.0);
        size_t kept = 0, right = 0;
        uint64_t ok = 0, cw = 0;
        for (uint64_t draw = 0; draw < 8; ++draw) {
            ComplexBuf y = s.x;
            addNoise(y, 0, y.size(), s.sigma2, 700 + draw);
            addBand(y, s.at(c.on), y.size(), s.sigma2, c.db, 800 + draw);
            const ptrdiff_t at = static_cast<ptrdiff_t>(s.at(20) + 50 + draw * s.frameLen() / 8);
            y.erase(y.begin() + at, y.begin() + at + static_cast<ptrdiff_t>(c.lost));
            Run r(s.cfg);
            r.feed(y);
            const CarrierRxStats& st = r.rx.stats();
            kept += st.acquisitions == 1 && st.locks_lost == 0 && r.locked() ? 1 : 0;
            right += r.rx.slipStatsForTest().slips == 1 && r.rx.slipStatsForTest().last == static_cast<long>(c.lost) ? 1 : 0;
            ok += st.codewords_ok; cw += st.codewords;
        }
        const std::string tag = std::string(plans()[c.plan].name) + ", " + std::to_string(c.lost) + " samples lost beside an interferer " +
                                (c.on < 20 ? "long there" : "that comes on in that frame");
        std::printf("  %s: %zu of 8 locks kept, %zu of 8 steps right, codewords %llu of %llu\n", tag.c_str(), kept, right,
                    (unsigned long long)ok, (unsigned long long)cw);
        check(kept + (c.on < 20 ? 0 : 1) >= 8, tag + ": the lock is kept");
        check(right + 1 >= 8, tag + ": the step is put right, to the sample");
    }
}

/// Two equal paths that fade, seven eighths of the prefix apart: no sample is
/// lost, and none is to be put in or taken out.
void echoNoSlips() {
    for (const size_t pi : {size_t{0}, size_t{2}}) {
        const Stream s = makeStream(plans()[pi].p, 48, 80, 8.0);
        const size_t echo = plans()[pi].p.cp_samples * 7u / 8u;
        uint64_t slips = 0, ok = 0, cw = 0;
        for (size_t t = 0; t < 6; ++t) {
            std::mt19937_64 rng(777 + t * 13);
            const Fader a(rng, 2.0, 0.5), b(rng, 2.0, 0.5);
            ComplexBuf x(s.x.size());
            for (size_t i = 0; i < x.size(); ++i) {
                const double at = static_cast<double>(i) / s.fs();
                std::complex<double> v = a.at(at) * std::complex<double>(s.x[i]);
                if (i >= echo) v += b.at(at) * std::complex<double>(s.x[i - echo]);
                x[i] = ComplexSample(v);
            }
            addNoise(x, 0, x.size(), s.sigma2, 5000 + t);
            Run r(s.cfg);
            r.feed(x);
            slips += r.rx.slipStatsForTest().slips; ok += r.rx.stats().codewords_ok; cw += r.rx.stats().codewords;
        }
        std::printf("  %s, two paths that fade: %llu steps mended, codewords %llu of %llu\n", plans()[pi].name, (unsigned long long)slips,
                    (unsigned long long)ok, (unsigned long long)cw);
        check(slips == 0, std::string(plans()[pi].name) + ", two paths that fade: no step is mended");
    }
}

/// The input stops while a check of a frame waits for more samples; then a
/// hole is told, or the lock is dropped, or the receiver is reset. What comes
/// after decodes as with a new receiver.
void waiting() {
    const Stream s = makeStream(plans()[3].p, 48, 60, 6.0);
    const char* names[] = {"a hole", "dropLock", "reset"};
    for (int how = 0; how < 3; ++how) {
        size_t waited = 0;
        for (size_t t = 0; t < 6; ++t) {
            ComplexBuf x = s.x;
            addNoise(x, 0, x.size(), s.sigma2, 60 + t);
            const size_t on = s.at(20) + s.frameLen() * 7 / 20;
            x.erase(x.begin() + static_cast<ptrdiff_t>(on), x.begin() + static_cast<ptrdiff_t>(on + 333));
            const size_t stop = s.at(21) + 67 + t * s.sym();
            Run r(s.cfg);
            r.feed(x, 0, stop);
            waited += r.frames.size() == 20 ? 1 : 0;
            for (int k = 0; k < 200; ++k) r.rx.process(x.data(), 0);   // called with nothing new
            check(r.locked() && r.rx.stats().stall_drops == 0, std::string("a wait before ") + names[how] + ": no call without samples ends the lock");
            if (how == 0) r.rx.notifySamplesLost(); else if (how == 1) r.rx.dropLock(); else r.rx.reset();
            r.take();
            if (how == 0) check(r.frames.size() == 21, "a hole in a wait: the frame that waited is read with what there is");
            const size_t had = r.ids.size(), from = how == 0 ? stop + 2000 : stop;
            r.feed(x, from, x.size());
            Run fresh(s.cfg);
            fresh.feed(x, from, x.size());
            const Ids after(r.ids.begin() + static_cast<ptrdiff_t>(had), r.ids.end());
            check(hasAll(fresh.ids, after), std::string("a wait, then ") + names[how] + ": all that a new receiver delivers");
            check(r.locked() && r.capacity_kept, std::string("a wait, then ") + names[how] + ": locked at the end, the buffer's size kept");
        }
        std::printf("  %s in a wait: %zu of 6 were waiting\n", names[how], waited);
        check(waited == 6, std::string(names[how]) + ": the check was waiting");
    }
}

/// The signal gives way to one whose pilots fit nowhere, and the search for a step asks for more
/// and more samples. The receiver's limit on what it holds is set close, so
/// that the search reaches it: it is to ask no further, and no sample is to be
/// dropped under it.
void waitLimit() {
    const Stream s = makeStream(plans()[3].p, 48, 60, 6.0);
    const size_t F = s.frameLen(), P = s.preLen(), room = F + P + 5 * s.sym();   // the longest of the shortest searches just fits
    for (size_t t = 0; t < 4; ++t) {
        ComplexBuf x = s.x;
        for (size_t i = s.at(20) + F * (13 + 2 * t) / 20; i < x.size(); ++i) x[i] = std::conj(x[i]);   // as strong, and no pilot fits
        addNoise(x, 0, x.size(), s.sigma2, 90 + t);
        Run r(s.cfg);
        r.feed(x, 0, s.at(10));
        check(r.locked(), "wait at the limit: locked before the signal goes");
        r.rx.setBufferLimitForTest(P + F + room);
        CarrierLockLoss first = CarrierLockLoss::None;
        r.feed(x, s.at(10), x.size(), [&] { if (!r.locked()) first = r.rx.lastLockLoss(); return !r.locked(); });
        const uint64_t wait = r.rx.slipStatsForTest().longest_wait;
        std::printf("  draw %zu: longest wait %llu samples from the frame's start, %zu allowed, lock lost as %d, %s\n", t,
                    static_cast<unsigned long long>(wait), room, static_cast<int>(first), r.figures().c_str());
        check(wait + 2 * s.sym() + P > room, "wait at the limit: the search asks up to the limit");
        check(wait <= room, "wait at the limit: and no further");
        check(first != CarrierLockLoss::None && first != CarrierLockLoss::SamplesLost && first != CarrierLockLoss::Stalled && r.capacity_kept,
              "wait at the limit: the lock ends for the signal's sake, with no sample dropped and no stall");
    }
}

/// The watchdog on the receiver as the product runs it: frames are no longer
/// cut under a lock, in either of the two ways it counts. It ends the lock,
/// and the receiver locks again once frames can be cut.
void stallWatchdog() {
    const Stream s = makeStream(plans()[3].p, 48, 60, 10.0);
    ComplexBuf x = s.x;
    addNoise(x, 0, x.size(), s.sigma2, 95);
    for (const bool pass : {false, true}) {
        const std::string tag = pass ? "watchdog, samples going by" : "watchdog, attempts that cut nothing";
        Run r(s.cfg);
        r.feed(x, 0, s.at(15));
        check(r.locked() && r.rx.stats().stall_drops == 0, tag + ": locked, and quiet while frames are cut");
        CarrierRx::TrackingForTest fault;
        fault.cut_frames = pass;
        fault.pass_frames = pass;
        r.rx.setTrackingForTest(fault);
        const uint64_t frames = r.rx.stats().frames;
        const size_t at = r.feed(x, s.at(15), x.size(), [&] { return r.rx.stats().stall_drops > 0; });
        std::printf("  %s: dropped after %zu samples of %zu a frame, %s\n", tag.c_str(), at - s.at(15), s.frameLen(), r.figures().c_str());
        check(r.rx.stats().stall_drops == 1 && r.rx.stats().locks_lost == 1 && r.rx.lastLockLoss() == CarrierLockLoss::Stalled &&
                  !r.locked() && r.rx.stats().frames == frames, tag + ": the lock is dropped as stalled");
        check(at - s.at(15) <= (kCarrierRxStallFrames + 2) * (s.frameLen() + s.preLen()) + 70 * 240, tag + ": and soon");
        r.rx.setTrackingForTest(CarrierRx::TrackingForTest{});
        const size_t had = r.ids.size();
        r.feed(x, at, x.size());
        check(r.locked() && r.ids.size() > had && r.rx.stats().stall_drops == 1, tag + ": locks again and delivers");
    }
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    std::printf("=== %s ===\n", what.c_str());
    g_preambles_alone = what == "holes" || what == "early" || what == "waiting" || what == "clockloop";
    try {
    if (what == "noise") noiseAfterPreamble();
    else if (what == "otherplan") otherPlan();
    else if (what == "timing") newTiming();
    else if (what == "clockloop") newTimingWithClockLoop();
    else if (what == "missed") missedPreambles();
    else if (what == "slip") slips();
    else if (what == "holes") holes();
    else if (what == "notnumber") notNumber();
    else if (what == "lowest") lowestMode();
    else if (what == "limits") limits();
    else if (what == "waitlimit") waitLimit();
    else if (what == "stall") stallWatchdog();
    else if (what == "tiny") tiny();
    else if (what == "early") earlyPreamble();
    else if (what == "wrong") wrongCounter();
    else if (what == "noisy") noisyStretch();
    else if (what == "interferer") interferer();
    else if (what == "edge") filterEdge();
    else if (what == "gaps") manySlips();
    else if (what == "lowestbeside") interfererLowest();
    else if (what == "onset") interfererOnset();
    else if (what == "beside") lossBeside();
    else if (what == "echo") echoNoSlips();
    else if (what == "waiting") waiting();
    else if (what == "bursts") bursts();
    else if (what == "fade" && argc > 4) {
        fade(static_cast<size_t>(std::atoi(argv[2])), std::atof(argv[3]), static_cast<size_t>(std::atoi(argv[4])),
             argc > 5 ? std::atof(argv[5]) : 6.0, argc > 6 ? static_cast<size_t>(std::atoi(argv[6])) : 60);
        return 0;
    } else {
        std::printf("no such section\n");
        return 2;
    }
    } catch (const std::exception& e) {
        check(false, std::string("no exception: ") + e.what());
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
