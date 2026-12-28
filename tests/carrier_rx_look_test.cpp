// The stream receiver's look beside the lock: the word and the counter read a
// second time from the samples held, while the lock goes on.
//
//   carrier_rx_look_test SECTION PLAN
//
// Sections: change (a mode change nobody announced), counter (a lock with a
// wrong counter), jump (the counter jumps under a lock, clock loop on), clock (a
// clock too far off for the codewords, clock loop on), quiet (a minute in which
// nothing decodes and the signal is still there), unread (preambles with noise
// between them), noise (noise as strong as the signal takes its place), follow
// (changes the transmitter announces), and forced (looks at every preamble
// against none). Two more only print figures: cost (time and memory) and survive
// (quiet over many draws of the noise).
// Plans: 0 FFT 64, 1 SSB, 2 FFT 128, 3 FFT 256. The section clock has its own
// four cases.

#include "air_test_signal.hpp"
#include "carrier_link.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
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

const std::vector<airtest::Plan>& plans() {
    static const std::vector<airtest::Plan> p = airtest::measuredPlans();
    return p;
}

/// Packet `id`, on one of the streams that carry data.
LinkPacket packetOf(uint32_t id) {
    LinkPacket p = airtest::testPacket(id);
    p.stream = static_cast<uint8_t>(id % 7);
    return p;
}

/// A transmission from CarrierTx and what each frame of it was.
struct Sent {
    struct Frame { size_t start; uint32_t counter; uint8_t mode; size_t first_packet; };
    CarrierLinkConfig cfg;
    CarrierTx tx;
    ComplexBuf x;
    std::vector<Frame> frames;
    uint32_t packets = 0;

    static CarrierLinkConfig configOf(const OFDMParams& p, const std::vector<uint8_t>& modes, AirPreambles which) {
        CarrierModes m;
        m.declared = modes;
        CarrierLinkConfig c = makeCarrierLinkConfig(p, m);
        c.tx_mode = modes[0];
        c.air.preambles = which;
        return c;
    }
    Sent(const OFDMParams& p, const std::vector<uint8_t>& modes, AirPreambles which = kCarrierPreamblesDefault)
        : cfg(configOf(p, modes, which)), tx(cfg) {}

    void emit(size_t n) {
        for (size_t i = 0; i < n; ++i) {
            const size_t first = packets;
            while (tx.queuedBytes() < 2 * tx.framePayloadBytes() + 400) {
                const LinkPacket k = packetOf(packets++);
                tx.push(k.stream, k.data.data(), k.data.size());
            }
            Frame f;
            f.first_packet = first;
            f.counter = tx.frameCounter();
            f.mode = tx.mode();
            const bool pre = tx.nextFrameHasPreamble();
            f.start = x.size() + (pre ? carrierPreambleSamples(cfg) : 0);
            tx.emitFrame(x);
            frames.push_back(f);
        }
    }
    size_t frameLen() const { return carrierFrameSamples(cfg); }
    double frameSeconds() const { return static_cast<double>(frameLen()) / cfg.ofdm.sample_rate; }
    size_t every() const { return cfg.air.preamble_every_frames; }
    /// Noise variance a sample at `esn0_db` on a data cell.
    double sigma2(double esn0_db) const {
        airtest::SignalConfig sc;
        sc.ofdm = cfg.ofdm;
        sc.mode = cfg.tx_mode;
        sc.preamble_long_syms = cfg.air.preamble_long_syms;
        sc.esn0_db = esn0_db;
        return airtest::Signal(sc).noiseVariance();
    }
    /// The sent frame that starts nearest to `at`.
    size_t nearest(double at) const {
        size_t best = 0;
        for (size_t i = 1; i < frames.size(); ++i)
            if (std::fabs(static_cast<double>(frames[i].start) - at) < std::fabs(static_cast<double>(frames[best].start) - at)) best = i;
        return best;
    }
};

void addNoise(ComplexBuf& x, size_t from, size_t to, double variance, uint64_t seed) {
    std::mt19937_64 rng(seed);
    std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(variance / 2.0)));
    for (size_t i = from; i < std::min(to, x.size()); ++i) {
        const float re = g(rng), im = g(rng);
        x[i] += ComplexSample(re, im);
    }
}

/// x[from, to) replaced by noise of the power the signal has there.
void replaceByNoise(ComplexBuf& x, size_t from, size_t to, uint64_t seed) {
    double power = 0.0;
    for (size_t i = from; i < to; ++i) power += std::norm(std::complex<double>(x[i]));
    std::fill(x.begin() + static_cast<ptrdiff_t>(from), x.begin() + static_cast<ptrdiff_t>(to), ComplexSample(0.f, 0.f));
    addNoise(x, from, to, power / static_cast<double>(to - from), seed);
}

/// A frame as reported, and the place in the input its first sample had.
struct Heard { CarrierRxFrame rep; double start; size_t fed; };

struct Run {
    CarrierRx rx;
    std::vector<uint32_t> ids;
    size_t corrupt = 0;
    std::vector<Heard> frames;
    size_t frame_len;
    size_t capacity;
    bool capacity_kept = true;

    explicit Run(const CarrierLinkConfig& cfg) : rx(cfg), frame_len(carrierFrameSamples(cfg)), capacity(rx.bufferCapacity()) {}

    void feed(const ComplexBuf& y, size_t from, size_t to, size_t chunk = 320) {
        to = std::min(to, y.size());
        while (from < to) {
            size_t n = std::min(chunk, to - from);
            const ComplexSample* p = y.data() + from;
            from += n;
            // One frame a call, so that the read position says where it was.
            for (;;) {
                const size_t got = rx.process(p, n, 1);
                n = 0;
                for (const CarrierRxFrame& f : rx.takeFrames())
                    frames.push_back({f, static_cast<double>(rx.stats().samples_in) - static_cast<double>(rx.buffered()) -
                                             static_cast<double>(frame_len), from});
                LinkPacket k;
                while (rx.pop(k)) {
                    const uint32_t id = airtest::testPacketId(k);
                    const LinkPacket want = packetOf(id);
                    if (k.stream != want.stream || k.data != want.data) ++corrupt;
                    ids.push_back(id);
                }
                if (got == 0) break;
            }
            if (rx.bufferCapacity() != capacity) capacity_kept = false;
        }
    }
    std::string figures() const {
        const CarrierRxStats& s = rx.stats();
        char m[320];
        std::snprintf(m, sizeof m, "locks %llu, lost %llu, looks %llu (same %llu, failed %llu, moved %llu), most read %llu, missed %llu, codewords %llu of %llu",
                      (unsigned long long)s.acquisitions, (unsigned long long)s.locks_lost, (unsigned long long)s.looks,
                      (unsigned long long)s.looks_same, (unsigned long long)s.looks_failed, (unsigned long long)s.lock_moves,
                      (unsigned long long)s.look_samples_max, (unsigned long long)s.preambles_missed,
                      (unsigned long long)s.codewords_ok, (unsigned long long)s.codewords);
        return m;
    }
};

// ---------------------------------------------------------------------------
// A change of mode the receiver is not told of
// ---------------------------------------------------------------------------

void change(size_t pi) {
    // Frames that may be lost: three, and those the word takes to read.
    static const size_t kMost[] = {5, 7, 6, 9};
    struct Case { uint8_t from, to; double esn0; };
    for (const Case c : {Case{48, 12, 10.0}, Case{12, 48, 10.0}, Case{48, 1, linkModeLossPointDb(48)}, Case{1, 48, linkModeLossPointDb(48)}}) {
        Sent s(plans()[pi].p, {c.from, c.to});
        s.emit(1);
        check(s.tx.setMode(c.to), "the change is taken");
        while (s.frames.back().mode != c.to) s.emit(1);
        const size_t at = s.frames.size() - 1;
        s.emit(60);
        const size_t first = at - 34;
        const size_t s0 = s.frames[first].start - s.frameLen() / 3;
        size_t most = 0, lost = 0, moves = 0, corrupt = 0, never = 0, wrong = 0, failed = 0, again = 0;
        double delay = 0.0;
        constexpr int kRuns = 6;
        for (int k = 0; k < kRuns; ++k) {
            ComplexBuf y(s.x.begin() + static_cast<ptrdiff_t>(s0), s.x.end());
            addNoise(y, 0, y.size(), s.sigma2(c.esn0), 700 + static_cast<uint64_t>(k));
            Run r(s.cfg);
            r.feed(y, 0, y.size());
            size_t back = s.frames.size(), fed = 0;
            for (const Heard& h : r.frames) {
                const size_t n = s.nearest(h.start + static_cast<double>(s0));
                if (n < at || h.rep.mode != c.to || h.rep.counter != s.frames[n].counter) continue;
                if (fed == 0) fed = h.fed;
                back = std::min(back, n);
            }
            if (back == s.frames.size()) { ++never; continue; }
            for (size_t i = r.frames.size() >= 10 ? r.frames.size() - 10 : 0; i < r.frames.size(); ++i)
                wrong += r.frames[i].rep.mode != c.to;
            most = std::max(most, back - at);
            delay = std::max(delay, (static_cast<double>(fed + s0) - static_cast<double>(s.frames[at].start)) / s.cfg.ofdm.sample_rate);
            lost += static_cast<size_t>(r.rx.stats().locks_lost);
            moves += static_cast<size_t>(r.rx.stats().lock_moves);
            corrupt += r.corrupt;
            const CarrierRxStats& st = r.rx.stats();
            failed += static_cast<size_t>(st.codewords - st.codewords_again - st.codewords_ok);
            again += static_cast<size_t>(st.frames_again);
        }
        char tag[120];
        std::snprintf(tag, sizeof tag, "%s, mode %u to %u at %.2f dB", plans()[pi].name, c.from, c.to, c.esn0);
        std::printf("  %s: %d runs, never back %zu, frames lost at most %zu (limit %zu), back after at most %.2f s, locks lost %zu, moves %zu, frames cut again %zu, codewords failed %zu\n",
                    tag, kRuns, never, most, kMost[pi], delay, lost, moves, again, failed);
        check(never == 0 && most <= kMost[pi], std::string(tag) + ": the new mode is taken with few frames lost");
        check(lost == 0 && moves == kRuns, std::string(tag) + ": by moving the lock once, not by losing it");
        check(corrupt == 0 && wrong == 0, std::string(tag) + ": nothing wrong delivered, and the new mode stays");
        if (c.esn0 == 10.0 && most == 0)
            check(again > 0 && failed == 0, std::string(tag) + ": what failed before the move is counted as cut again");
    }
}

/// The same for a listener that tuned in on the last preamble before the change,
/// which is not held then, and misses the preamble at the change.
void changeMissed(size_t pi) {
    Sent s(plans()[pi].p, {48, 12});
    s.emit(1);
    check(s.tx.setMode(12), "the change is taken");
    while (s.frames.back().mode != 12) s.emit(1);
    const size_t at = s.frames.size() - 1;
    s.emit(60);
    const size_t pre = carrierPreambleSamples(s.cfg);
    // A tune-in takes up to 5 frames, and on SSB a preamble precedes each frame.
    const size_t first = at - (s.every() > 1 ? s.every() : 4);
    const size_t s0 = s.frames[first].start - pre - s.frameLen() / 3;
    std::vector<double> delays;
    for (uint64_t k = 0; k < 3; ++k) {
        ComplexBuf y(s.x.begin() + static_cast<ptrdiff_t>(s0), s.x.end());
        replaceByNoise(y, s.frames[at].start - pre - s0, s.frames[at].start - s0, 760 + k);
        addNoise(y, 0, y.size(), s.sigma2(10.0), 770 + k);
        Run r(s.cfg);
        r.feed(y, 0, y.size());
        double back = -1.0;
        for (const Heard& h : r.frames) {
            const size_t n = s.nearest(h.start + static_cast<double>(s0));
            if (n < at || h.rep.mode != 12 || h.rep.stream.decoded == 0) continue;
            back = (static_cast<double>(h.fed + s0) - static_cast<double>(s.frames[at].start)) / s.cfg.ofdm.sample_rate;
            break;
        }
        const std::string tag = std::string(plans()[pi].name) + ", the preamble at the change missed, run " + std::to_string(k);
        std::printf("  %s: decodes again after %.2f s, %s\n", tag.c_str(), back, r.figures().c_str());
        check(back >= 0.0 && back <= 24.0 * s.frameSeconds() + 1.0 && r.corrupt == 0, tag + ": the new mode is taken");
    }
}

// ---------------------------------------------------------------------------
// Changes the transmitter announces
// ---------------------------------------------------------------------------

/// Packets that did not come, between the first one heard and the last.
size_t missing(const std::vector<uint32_t>& ids) {
    size_t n = 0;
    for (size_t i = 1; i < ids.size(); ++i) n += ids[i] > ids[i - 1] + 1 ? ids[i] - ids[i - 1] - 1 : 0;
    return n;
}
/// A lock that ended over its preambles: one found elsewhere, or two not heard.
bool preambleLoss(CarrierLockLoss l) {
    return l == CarrierLockLoss::SamplesLost || l == CarrierLockLoss::PreamblesMissed;
}

bool rising(const std::vector<uint32_t>& ids) {
    for (size_t i = 1; i < ids.size(); ++i)
        if (ids[i] <= ids[i - 1]) return false;
    return true;
}

/// `modes[0]` on the air, then the others in turn, each asked for as soon as listeners
/// have been told of the one before.
void followCase(size_t pi, const std::vector<uint8_t>& modes, double esn0, uint32_t announce_from, bool looks = false) {
    Sent s(plans()[pi].p, modes);
    double worst = -100.0;
    for (const uint8_t m : modes) worst = std::max(worst, static_cast<double>(linkModeLossPointDb(m)));
    s.emit(1);
    if (announce_from == 0) s.tx.setAnnounce(true);
    check(s.tx.setMode(modes[1]), "the change is taken");
    size_t asked = 2, left = modes.size() - 1;
    for (size_t n = 0; left > 0 && n < 4 * modes.size() * kAirSuperframeFrames; ++n) {
        if (asked < modes.size() && !s.tx.canWithdraw()) check(s.tx.setMode(modes[asked++]), "the change is taken");
        const uint8_t was = s.tx.mode();
        if (!s.tx.announce() && s.tx.framesUntilModeChange() <= kAirSuperframeFrames - announce_from) s.tx.setAnnounce(true);
        s.emit(1);
        left -= s.tx.mode() != was;
    }
    check(left == 0, "every mode asked for went on the air");
    s.emit(30);
    ComplexBuf y = s.x;
    addNoise(y, 0, y.size(), s.sigma2(esn0 + worst), 900 + pi);
    Run r(s.cfg);
    if (looks) r.rx.setLookForTest(CarrierRx::LookForTest::EveryPreamble);
    r.feed(y, 0, y.size());
    size_t wrong = 0, last = 0;
    for (const Heard& h : r.frames) {
        const size_t n = s.nearest(h.start);
        wrong += h.rep.mode != s.frames[n].mode || h.rep.counter != s.frames[n].counter;
        last = std::max(last, n);
    }
    const CarrierRxStats& st = r.rx.stats();
    char tag[160];
    size_t at = static_cast<size_t>(std::snprintf(tag, sizeof tag, "%s, modes", plans()[pi].name));
    for (const uint8_t m : modes) at += static_cast<size_t>(std::snprintf(tag + at, sizeof tag - at, " %u", m));
    std::snprintf(tag + at, sizeof tag - at, ", %.0f dB over, copies from frame %u%s", esn0, announce_from,
                  looks ? ", a look at every preamble" : "");
    std::printf("  %s: %zu packets, %zu missing, told %llu, followed %llu, ignored %llu, %s\n", tag, r.ids.size(), missing(r.ids),
                (unsigned long long)st.changes_told, (unsigned long long)st.changes_followed, (unsigned long long)st.changes_ignored,
                r.figures().c_str());
    check(st.changes_told == modes.size() - 1 && st.changes_followed == modes.size() - 1 && st.changes_ignored == 0,
          std::string(tag) + ": every change is heard of and followed");
    check(missing(r.ids) == 0 && rising(r.ids) && r.corrupt == 0 && !r.ids.empty(), std::string(tag) + ": no packet lost");
    check(st.codewords_ok == st.codewords, std::string(tag) + ": no codeword failed");
    check(wrong == 0 && last + 2 >= s.frames.size(), std::string(tag) + ": every frame in its own mode");
    check(st.acquisitions == 1 && st.locks_lost == 0 && st.lock_moves == 0 && (st.looks > 0) == looks,
          std::string(tag) + ": one lock, moved by no look");
    check(r.rx.lastMode().mode == modes.back(), std::string(tag) + ": lastMode()");
}

void follow(size_t pi) {
    using M = std::vector<uint8_t>;
    for (const double esn0 : {60.0, 3.0})
        for (const M& m : {M{48, 12}, M{12, 48}, M{48, 1}, M{1, 48}, M{12, 14}}) followCase(pi, m, esn0, 0);
    followCase(pi, M{48, 12, 48}, 3.0, 0);   // the second request waits for the first
    followCase(pi, M{12, 48}, 3.0, 30);      // the copies of the superframe's second half only
    // A look that runs when the change comes has read the old word.
    followCase(pi, M{48, 12, 48}, 3.0, 0, true);
}

// ---------------------------------------------------------------------------
// A lock with the wrong counter
// ---------------------------------------------------------------------------

void counter(size_t pi) {
    for (const double esn0 : {10.0, static_cast<double>(linkModeLossPointDb(48)) + 1.0}) {
        Sent s(plans()[pi].p, {48});
        const double limit = 10.0 + 20.0 * s.frameSeconds();
        s.emit(static_cast<size_t>(std::ceil((limit + 4.0) / s.frameSeconds())) + 12);
        ComplexBuf y = s.x;
        addNoise(y, 0, y.size(), s.sigma2(esn0), 41);
        Run r(s.cfg);
        const uint32_t off = static_cast<uint32_t>(3 * s.every());
        r.rx.setAcquisitionForTest(airWordEncode(48, 0), off % kAirSuperframeFrames);
        r.feed(y, 0, y.size());
        double right = -1.0;
        size_t wrong_after = 0;
        for (const Heard& h : r.frames) {
            const Sent::Frame& f = s.frames[s.nearest(h.start)];
            const bool ok = h.rep.counter == f.counter;
            if (ok && right < 0.0) right = static_cast<double>(h.fed) / s.cfg.ofdm.sample_rate;
            if (!ok && right >= 0.0) ++wrong_after;
        }
        char tag[120];
        std::snprintf(tag, sizeof tag, "%s, counter off by %u at %.2f dB", plans()[pi].name, off, esn0);
        std::printf("  %s: right after %.2f s (limit %.2f), %zu packets, %s\n", tag, right, limit, r.ids.size(), r.figures().c_str());
        check(right >= 0.0 && right <= limit && wrong_after == 0, std::string(tag) + ": put right in time, for good");
        // Pilot signs of the wrong frames can carry the window off its place in
        // the noise. The preambles are then missed and the lock ends before a look.
        const CarrierRxStats& st = r.rx.stats();
        const bool ended = esn0 < 10.0 && st.locks_lost == 1 && st.lock_moves == 0 && preambleLoss(r.rx.lastLockLoss());
        check((st.locks_lost == 0 && st.lock_moves == 1) || ended, std::string(tag) + ": by moving the lock");
        check(!r.ids.empty() && r.corrupt == 0, std::string(tag) + ": it decodes, and nothing wrong");
    }
}

/// The counter jumps on the preamble grid under a lock that decodes, with the
/// clock loop on. The loop must not follow the frames read with wrong signs.
void jump(size_t pi) {
    for (const double esn0 : {10.0, 0.0}) {
        Sent s(plans()[pi].p, {48});
        const double limit = 10.0 + 20.0 * s.frameSeconds();
        size_t before = static_cast<size_t>(std::ceil(std::max(8.0, 24.0 * s.frameSeconds()) / s.frameSeconds()));
        before += (s.every() - before % s.every()) % s.every();
        s.emit(before);
        const AirTxPosition at{s.tx.superframe() + (s.tx.frameCounter() + 3 * s.every()) / kAirSuperframeFrames,
                               static_cast<uint32_t>((s.tx.frameCounter() + 3 * s.every()) % kAirSuperframeFrames)};
        check(s.tx.restart(at), "the transmitter jumps");
        s.emit(static_cast<size_t>(std::ceil((limit + 4.0) / s.frameSeconds())) + 12);
        ComplexBuf y = s.x;
        addNoise(y, 0, y.size(), s.sigma2(esn0), 43);
        CarrierLinkConfig cfg = s.cfg;
        cfg.afc = true;
        Run r(cfg);
        double right = -1.0, rest_ppm = 0.0;
        const double t0 = static_cast<double>(s.frames[before].start) / cfg.ofdm.sample_rate;
        for (size_t i = 0, seen = 0; i < y.size(); i += 320) {
            r.feed(y, i, i + 320);
            const double t = static_cast<double>(i) / cfg.ofdm.sample_rate;
            for (; seen < r.frames.size(); ++seen) {
                const Heard& h = r.frames[seen];
                const size_t n = s.nearest(h.start);
                if (right < 0.0 && n >= before && h.rep.counter == s.frames[n].counter && h.rep.stream.decoded > 0) right = t - t0;
            }
            // From the tenth frame after the jump on the loop is at rest.
            if (t > t0 + 10.0 * s.frameSeconds() && right < 0.0 && r.rx.stats().acquisitions == 1)
                rest_ppm = std::max(rest_ppm, std::fabs(static_cast<double>(r.rx.clockPpm())));
        }
        char tag[120];
        std::snprintf(tag, sizeof tag, "%s, the counter jumps by %zu at %.0f dB, clock loop on", plans()[pi].name, 3 * s.every(), esn0);
        std::printf("  %s: decodes again after %.2f s (limit %.2f), clock at rest at most %.0f ppm off, %s\n", tag, right, limit,
                    rest_ppm, r.figures().c_str());
        check(right >= 0.0 && right <= limit, std::string(tag) + ": decodes again in time");
        check(rest_ppm <= 20.0, std::string(tag) + ": the clock stays where it was");
        check(r.rx.stats().looks_failed <= 1 && r.corrupt == 0, std::string(tag) + ": the looks read it");
    }
}

/// `x` from sample `from` on as a receiver whose clock is `ppm` off takes it.
void appendResampled(const ComplexBuf& x, size_t from, size_t to, double ppm, ComplexBuf& out) {
    const double step = 1.0 / (1.0 + ppm * 1e-6);
    for (double t = static_cast<double>(from); t < static_cast<double>(to); t += step)
        out.push_back(airtest::sincAt(x.data(), static_cast<long>(x.size()), t));
}

/// A clock so far off that no codeword decodes until the loop has corrected
/// it, from the start or from some time into a lock on. Failing frames must not
/// keep the loop from running.
void clock(size_t which) {
    // The loop settles in a number of symbols, so at FFT 4096 it comes less close
    // than at 2048 and is given longer: at 150 ppm it reads about 114 after 21 s
    // and 138 after 33 s. With few preambles it settles a little later than with
    // one at every place: of 300 ppm at FFT 2048 it reads 224, 290, 299.8, and
    // 300.0 after 10, 20, 40, and 60 s, against 245, 295, 300.0, and 300.0.
    struct Case { uint16_t fft; double before, after, limit, ppm, seconds; };
    static const Case cases[4] = {{2048, 300.0, 300.0, 4.0, 10.0, 24.0}, {4096, 150.0, 150.0, 6.0, 20.0, 33.0},
                                  {2048, 0.0, 300.0, 5.0, 10.0, 20.0}, {2048, 100.0, -200.0, 5.0, 10.0, 20.0}};
    const Case& c = cases[which];
    Sent s(airtest::ofdmOf(c.fft, 48000, CyclicPrefix::CP_1_8, 0), {20});
    const bool steps = c.before != c.after;
    if (steps) s.emit(static_cast<size_t>(10.0 / s.frameSeconds()));
    const size_t at = s.x.size();
    s.emit(static_cast<size_t>(c.seconds / s.frameSeconds()));
    ComplexBuf y;
    appendResampled(s.x, 0, at, c.before, y);
    const size_t from = y.size();
    appendResampled(s.x, at, s.x.size(), c.after, y);
    addNoise(y, 0, y.size(), s.sigma2(30.0), 11);
    CarrierLinkConfig cfg = s.cfg;
    cfg.afc = true;
    Run r(cfg);
    r.feed(y, 0, y.size());
    const double fs = cfg.ofdm.sample_rate;
    double first = -1.0;
    size_t ok = 0, all = 0;
    for (const Heard& h : r.frames) {
        if (h.start < static_cast<double>(from)) continue;
        if (first < 0.0 && h.rep.stream.decoded > 0 && (!steps || h.start > static_cast<double>(from) + 0.5 * fs))
            first = (static_cast<double>(h.fed) - static_cast<double>(from)) / fs;
        if (h.start < static_cast<double>(y.size()) - 5.0 * fs) continue;
        ok += h.rep.stream.decoded;
        all += h.rep.stream.completed;
    }
    char tag[120];
    std::snprintf(tag, sizeof tag, "FFT %u, clock %+.0f, then %+.0f ppm", static_cast<unsigned>(c.fft), c.before, c.after);
    std::printf("  %s: decodes after %.2f s (limit %.2f), last 5 s %zu of %zu, clock read %+.1f, %s\n", tag, first, c.limit, ok, all,
                static_cast<double>(r.rx.clockPpm()), r.figures().c_str());
    check(first >= 0.0 && first <= c.limit, std::string(tag) + ": it decodes in time");
    check(10 * ok >= 7 * all && all > 100, std::string(tag) + ": and goes on");
    check(std::fabs(static_cast<double>(r.rx.clockPpm()) - c.after) <= c.ppm, std::string(tag) + ": the loop reads the clock");
}

// ---------------------------------------------------------------------------
// A minute with nothing that decodes
// ---------------------------------------------------------------------------

void quiet(size_t pi) {
    Sent s(plans()[pi].p, {48});
    const double good = linkModeLossPointDb(48) + 3.0, bad = linkModeLossPointDb(48) - 3.0;
    const size_t lead = 24, dead = static_cast<size_t>(std::ceil(60.0 / s.frameSeconds())), tail = 24;
    s.emit(lead + dead + tail);
    const size_t a = s.frames[lead].start, b = s.frames[lead + dead].start;
    ComplexBuf y = s.x;
    addNoise(y, 0, a, s.sigma2(good), 51);
    addNoise(y, a, b, s.sigma2(bad), 52);
    addNoise(y, b, y.size(), s.sigma2(good), 53);
    Run r(s.cfg);
    r.feed(y, 0, y.size());
    size_t decoded = 0, wrong = 0, first = s.frames.size();
    for (const Heard& h : r.frames) {
        const size_t n = s.nearest(h.start);
        wrong += h.rep.counter != s.frames[n].counter;
        if (n >= lead + 8 && n < lead + dead) decoded += h.rep.stream.decoded;
        if (n >= lead + dead && h.rep.stream.decoded > 0) first = std::min(first, n);
    }
    const std::string tag = std::string(plans()[pi].name) + ", a minute at 3 dB under the loss point";
    std::printf("  %s: %zu codewords decoded in it, the first after it %zu frames on, %s\n", tag.c_str(), decoded,
                first - (lead + dead), r.figures().c_str());
    // Kept in 209 of 216 such minutes on FFT 64, SSB, and FFT 128, 2 to 4 dB
    // under the loss point (section survive). Else a missed preamble is found
    // elsewhere.
    check(r.rx.stats().locks_lost == 0 || (r.rx.stats().locks_lost == 1 && preambleLoss(r.rx.lastLockLoss())),
          tag + ": the lock is kept, or lost once over a preamble");
    check(r.rx.stats().lock_moves == 0 && wrong == 0, tag + ": with its word and its counter");
    check(r.rx.stats().looks >= 1, tag + ": looks were made");
    check(first <= lead + dead + 8 && r.corrupt == 0, tag + ": it decodes again as soon as the level is back");
}

/// How often a lock lives through such a minute, over many draws of the noise.
void survive(size_t pi) {
    Sent s(plans()[pi].p, {48});
    const double good = linkModeLossPointDb(48) + 3.0;
    const size_t lead = 24, dead = static_cast<size_t>(std::ceil(60.0 / s.frameSeconds())), tail = 24;
    s.emit(lead + dead + tail);
    const size_t a = s.frames[lead].start, b = s.frames[lead + dead].start;
    for (const double under : {2.0, 3.0, 4.0}) {
        size_t kept = 0, moved = 0, late = 0, corrupt = 0;
        std::vector<int> why(16, 0);
        const size_t draws = 24;
        for (uint64_t k = 0; k < draws; ++k) {
            ComplexBuf y = s.x;
            addNoise(y, 0, a, s.sigma2(good), 5000 + 3 * k);
            addNoise(y, a, b, s.sigma2(linkModeLossPointDb(48) - under), 5001 + 3 * k);
            addNoise(y, b, y.size(), s.sigma2(good), 5002 + 3 * k);
            Run r(s.cfg);
            r.feed(y, 0, y.size());
            size_t first = s.frames.size();
            for (const Heard& h : r.frames)
                if (s.nearest(h.start) >= lead + dead && h.rep.stream.decoded > 0) { first = s.nearest(h.start); break; }
            kept += r.rx.stats().locks_lost == 0;
            moved += r.rx.stats().lock_moves > 0;
            late += first > lead + dead + 8;
            corrupt += r.corrupt;
            if (r.rx.stats().locks_lost > 0) ++why[static_cast<size_t>(r.rx.lastLockLoss()) & 15];
        }
        std::printf("  %s, a minute at %.0f dB under the loss point: kept in %zu of %zu, moved in %zu, back late in %zu, corrupt %zu, last loss by reason:",
                    plans()[pi].name, under, kept, draws, moved, late, corrupt);
        for (size_t i = 0; i < why.size(); ++i) if (why[i]) std::printf(" %zu:%d", i, why[i]);
        std::printf("\n");
    }
}

// ---------------------------------------------------------------------------
// Preambles whose pilots never give a word, and no signal at all
// ---------------------------------------------------------------------------

void unread(size_t pi) {
    // A preamble at every place for one: the section is about looks begun at
    // preambles with nothing to read behind them. A station that sends one a
    // superframe leaves the lock almost nothing in the noise, which then ends as
    // one whose signal is gone and is made again when the frames are back.
    Sent s(plans()[pi].p, {48}, AirPreambles::Cadence);
    // A look on SSB takes 14 s, so a minute holds too few of them.
    const double seconds = pi == 1 ? 180.0 : 60.0;
    const size_t lead = 24, dead = static_cast<size_t>(std::ceil(seconds / s.frameSeconds())), tail = 24;
    s.emit(lead + dead + tail);
    ComplexBuf y = s.x;
    for (size_t i = lead; i < lead + dead; ++i)
        replaceByNoise(y, s.frames[i].start, s.frames[i].start + s.frameLen(), 600 + i);
    addNoise(y, 0, y.size(), s.sigma2(10.0), 61);
    Run r(s.cfg);
    r.feed(y, 0, y.size());
    size_t first = s.frames.size();
    for (const Heard& h : r.frames) {
        const size_t n = s.nearest(h.start);
        if (n >= lead + dead && h.rep.stream.decoded > 0 && h.rep.counter == s.frames[n].counter) first = std::min(first, n);
    }
    const CarrierRxStats& st = r.rx.stats();
    const double span = static_cast<double>(s.frames[lead + dead].start - s.frames[lead].start);
    const double share = static_cast<double>(st.looks_failed) * static_cast<double>(st.look_samples_max) / span;
    const std::string tag = std::string(plans()[pi].name) + ", preambles with noise between them";
    std::printf("  %s: looks read at most %.2f of %.0f s, the first codeword after it %zu frames on, %s\n", tag.c_str(), share,
                seconds, first - (lead + dead), r.figures().c_str());
    // The noise in place of the pilots can carry the window off its place. The
    // preamble is then missed, and that ends the lock.
    check(st.lock_moves == 0 && (st.locks_lost == 0 || preambleLoss(r.rx.lastLockLoss())),
          tag + ": no look moves the lock");
    check(st.looks_failed >= 3, tag + ": looks were made and gave nothing");
    // Without the longer waits a look runs all the time (1.0 to 1.2, SSB 2.1). A
    // wait is at most 10 s, less than one look on SSB takes to read.
    check(share <= (pi == 1 ? 1.2 : 0.5), tag + ": looks do not follow each other without a pause");
    check(first <= lead + dead + 8 && r.corrupt == 0, tag + ": it decodes again as soon as the signal is back");
}

void noise(size_t pi) {
    Sent s(plans()[pi].p, {48});
    const size_t lead = 24, dead = static_cast<size_t>(std::ceil(30.0 / s.frameSeconds()));
    s.emit(lead + dead);
    const size_t interval = s.every() * s.frameLen() + carrierPreambleSamples(s.cfg);
    double most = 0.0;
    size_t corrupt = 0, kept = 0, again = 0, moves = 0;
    constexpr int kRuns = 4;
    for (int k = 0; k < kRuns; ++k) {
        ComplexBuf y = s.x;
        const size_t a = s.frames[lead + static_cast<size_t>(k)].start + s.frameLen() / 2;
        replaceByNoise(y, a, y.size(), 800 + static_cast<uint64_t>(k));
        addNoise(y, 0, a, s.sigma2(10.0), 71 + static_cast<uint64_t>(k));
        Run r(s.cfg);
        r.feed(y, 0, a);
        check(r.rx.state() == CarrierRxState::Locked, std::string(plans()[pi].name) + ": locked before the noise");
        size_t at = a;
        while (at < y.size() && r.rx.state() == CarrierRxState::Locked) { r.feed(y, at, at + 320); at += 320; }
        if (r.rx.state() == CarrierRxState::Locked) ++kept;
        else most = std::max(most, static_cast<double>(at - a));
        const uint64_t locks = r.rx.stats().acquisitions;
        r.feed(y, at, y.size());
        again += static_cast<size_t>(r.rx.stats().acquisitions - locks);
        moves += static_cast<size_t>(r.rx.stats().lock_moves);
        corrupt += r.corrupt;
    }
    const std::string tag = std::string(plans()[pi].name) + ", noise as strong as the signal in its place";
    std::printf("  %s: %d runs, the lock ends after at most %.2f s (%.2f preamble intervals), kept in %zu, made again in the noise %zu\n",
                tag.c_str(), kRuns, most / s.cfg.ofdm.sample_rate, most / static_cast<double>(interval), kept, again);
    // Two preambles missed in a row end it, and the check reads a little past the
    // second. On SSB, with a preamble before every frame, three frames that decode
    // nothing do: they follow the frame the noise began in and one that may end a
    // codeword begun before it, and the check reads a little past the preamble after.
    const double bound = pi == 1 ? 6.0 * static_cast<double>(interval) : 2.0 * static_cast<double>(interval + s.frameLen());
    check(kept == 0 && most <= bound, tag + ": the missed preambles end the lock");
    check(again == 0 && moves == 0 && corrupt == 0, tag + ": nothing is found in the noise");
}

// ---------------------------------------------------------------------------
// Looks at every preamble against none
// ---------------------------------------------------------------------------

template <class T> bool sameBits(const T& a, const T& b) { return std::memcmp(&a, &b, sizeof(T)) == 0; }

bool sameFrame(const Heard& a, const Heard& b) {
    const CarrierRxFrame &p = a.rep, &q = b.rep;
    return a.start == b.start && a.fed == b.fed && p.had_preamble == q.had_preamble && sameBits(p.power, q.power) &&
           sameBits(p.snr_db, q.snr_db) && sameBits(p.evm_db, q.evm_db) && p.samples == q.samples && p.superframe == q.superframe &&
           p.counter == q.counter && p.mode == q.mode && p.stream.completed == q.stream.completed && p.stream.decoded == q.stream.decoded &&
           p.stream.failed == q.stream.failed && p.word_ok == q.word_ok && sameBits(p.word_power, q.word_power) && p.from_hold == q.from_hold;
}

void forced(size_t pi) {
    struct Case { const char* name; double over_db; bool echo, fading, tone, afc; double offset_hz, drift_hz_s; };
    for (const Case& c : {Case{"stationary", 0.5, false, false, false, false, 0.0, 0.0},
                          Case{"an echo", 3.0, true, false, false, false, 0.0, 0.0},
                          Case{"two paths that fade", 6.0, true, true, false, false, 0.0, 0.0},
                          Case{"a tone", 6.0, false, false, true, false, 0.0, 0.0},
                          Case{"a drifting carrier", 3.0, false, false, false, false, 2.0, 0.5},
                          Case{"the clock loop", 3.0, false, false, false, true, 0.0, 0.0}}) {
        // A preamble at every place for one, so that there are many to look at.
        Sent s(plans()[pi].p, {48}, AirPreambles::Cadence);
        s.emit(150);
        const double fs = s.cfg.ofdm.sample_rate;
        ComplexBuf y = s.x;
        if (c.echo) {
            const size_t d = std::max<size_t>(s.cfg.ofdm.cpLength() / 3, 1);
            std::mt19937_64 rng(77);
            std::uniform_real_distribution<double> u(0.0, 1.0);
            double f1[6], p1[6], f2[6], p2[6];
            for (int i = 0; i < 6; ++i) { f1[i] = (u(rng) - 0.5) * 2.0; p1[i] = u(rng) * kTwoPi; f2[i] = (u(rng) - 0.5) * 2.0; p2[i] = u(rng) * kTwoPi; }
            for (size_t n = 0; n < y.size(); ++n) {
                std::complex<double> g1(0.8, 0.0), g2(0.0, 0.6);
                if (c.fading) {
                    const double t = static_cast<double>(n) / fs;
                    g1 = g2 = {0.0, 0.0};
                    for (int i = 0; i < 6; ++i) {
                        g1 += std::polar(0.288, kTwoPi * f1[i] * t + p1[i]);
                        g2 += std::polar(0.288, kTwoPi * f2[i] * t + p2[i]);
                    }
                }
                const std::complex<double> v = g1 * std::complex<double>(s.x[n]) + (n >= d ? g2 * std::complex<double>(s.x[n - d]) : 0.0);
                y[n] = ComplexSample(static_cast<float>(v.real()), static_cast<float>(v.imag()));
            }
        }
        if (c.tone || c.offset_hz != 0.0) {
            double power = 0.0;
            for (const ComplexSample& v : s.x) power += std::norm(v);
            const double amp = c.tone ? std::sqrt(0.1 * power / static_cast<double>(s.x.size())) : 0.0;
            for (size_t n = 0; n < y.size(); ++n) {
                const double t = static_cast<double>(n) / fs;
                const std::complex<double> turn = std::polar(1.0, kTwoPi * (c.offset_hz * t + 0.5 * c.drift_hz_s * t * t));
                const std::complex<double> v = std::complex<double>(y[n]) * turn + std::polar(amp, kTwoPi * 0.0371 * fs * t);
                y[n] = ComplexSample(static_cast<float>(v.real()), static_cast<float>(v.imag()));
            }
        }
        addNoise(y, 0, y.size(), s.sigma2(linkModeLossPointDb(48) + c.over_db), 61);
        CarrierLinkConfig cfg = s.cfg;
        cfg.afc = c.afc;
        Run off(cfg), on(cfg);
        off.rx.setLookForTest(CarrierRx::LookForTest::Never);
        on.rx.setLookForTest(CarrierRx::LookForTest::EveryPreamble);
        off.feed(y, 0, y.size());
        on.feed(y, 0, y.size());
        size_t differ = off.frames.size() == on.frames.size() ? 0 : 1;
        for (size_t i = 0; i < std::min(off.frames.size(), on.frames.size()); ++i) differ += !sameFrame(off.frames[i], on.frames[i]);
        const std::string tag = std::string(plans()[pi].name) + ", " + c.name;
        std::printf("  %s: %zu frames, %zu packets, %zu frames differ, %s\n", tag.c_str(), off.frames.size(), off.ids.size(), differ, on.figures().c_str());
        check(off.rx.stats().looks == 0 && on.rx.stats().looks >= 10, tag + ": no looks, and many");
        check(on.rx.stats().lock_moves == 0, tag + ": no look moves the lock");
        check(differ == 0, tag + ": every frame reads the same to the last bit");
        check(off.ids == on.ids && !off.ids.empty() && off.corrupt == 0, tag + ": the packets are the same");
        check(on.capacity_kept, tag + ": the sample buffer keeps its size");
    }
}

// ---------------------------------------------------------------------------
// Cost: figures
// ---------------------------------------------------------------------------

void cost(size_t pi) {
    Sent s(plans()[pi].p, {48});
    s.emit(static_cast<size_t>(std::ceil(60.0 / s.frameSeconds())));
    addNoise(s.x, 0, s.x.size(), s.sigma2(linkModeLossPointDb(48) + 1.0), 91);
    const double sec = static_cast<double>(s.x.size()) / s.cfg.ofdm.sample_rate;
    double t[2] = {1e9, 1e9};
    std::string figures;
    for (int rep = 0; rep < 3; ++rep)
        for (int on = 0; on < 2; ++on) {
            CarrierRx rx(s.cfg);
            rx.setLookForTest(on ? CarrierRx::LookForTest::EveryPreamble : CarrierRx::LookForTest::Never);
            const auto t0 = std::chrono::steady_clock::now();
            for (size_t i = 0; i < s.x.size(); i += 480) rx.process(s.x.data() + i, std::min<size_t>(480, s.x.size() - i));
            t[on] = std::min(t[on], std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
            if (on) {
                char m[160];
                std::snprintf(m, sizeof m, "%llu looks, most samples read %llu (%.2f s), buffer %.2f MB",
                              (unsigned long long)rx.stats().looks, (unsigned long long)rx.stats().look_samples_max,
                              static_cast<double>(rx.stats().look_samples_max) / s.cfg.ofdm.sample_rate,
                              static_cast<double>(rx.bufferCapacity() * sizeof(ComplexSample)) / 1048576.0);
                figures = m;
            }
        }
    std::printf("  %s: %.1f s of signal, receiver %.1f ms without looks, %.1f ms with one always running (%+.1f %%), %s\n",
                plans()[pi].name, sec, 1e3 * t[0], 1e3 * t[1], 100.0 * (t[1] / t[0] - 1.0), figures.c_str());
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    const size_t pi = argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 0;
    if (pi >= plans().size()) { std::printf("no such plan\n"); return 2; }
    std::printf("=== %s, %s ===\n", what.c_str(), what == "clock" ? "its own plans" : plans()[pi].name);
    try {
        if (what == "change") { change(pi); changeMissed(pi); }
        else if (what == "counter") counter(pi);
        else if (what == "jump") jump(pi);
        else if (what == "clock") clock(pi);
        else if (what == "quiet") quiet(pi);
        else if (what == "survive") survive(pi);
        else if (what == "unread") unread(pi);
        else if (what == "noise") noise(pi);
        else if (what == "follow") follow(pi);
        else if (what == "forced") forced(pi);
        else if (what == "cost") { cost(pi); return 0; }
        else { std::printf("no such section\n"); return 2; }
    } catch (const std::exception& e) {
        check(false, std::string("no exception: ") + e.what());
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
