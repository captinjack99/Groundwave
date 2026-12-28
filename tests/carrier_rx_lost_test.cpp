// A lock whose signal goes away, and the way back into the program.
//   carrier_rx_lost_test end P                  the signal ends: time to the end of the lock
//   carrier_rx_lost_test fade P                 it is away for a second: the lock stays
//   carrier_rx_lost_test alone P [RUNS]         the return with nothing beside it, over the sender's clock
//   carrier_rx_lost_test back P [RUNS [DB [MODE [EVENT]]]]
//                                               away for 0.5, 2, 5, and 12 s, samples lost, a tone beside
//                                               it, another place: share back within 10 s and time to the
//                                               first packet, with the return to the lost place and without
//   carrier_rx_lost_test same P                 a stream that is never lost: with and without the return the
//                                               packets and the frame reports are the same
// P: 0 to 10 (pilot_start_common.hpp).
#include "carrier_link_test_common.hpp"
#include "pilot_start_common.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace cltest;
using namespace pilotstart;

namespace {

int failures = 0;

void expect(bool ok, const std::string& what) {
    if (ok) return;
    ++failures;
    std::printf("  FAIL: %s\n", what.c_str());
}

/// What happens to the stream at `at` seconds.
struct Event {
    const char* name;
    double away = 0.0;       ///< seconds without the signal
    double fall_db = 200.0;  ///< how far it falls meanwhile
    double lost = 0.0;       ///< seconds of samples that never arrive, told
    double skip = 0.0;       ///< frames the transmitter has moved on when it comes back
    double tone_db = -200.0; ///< a tone beside it from 0.5 s before the event on, over the noise of the band
    bool   counted = false;  ///< the receiver is told how many samples were lost
    bool   untold = false;   ///< or not that any were
};

struct Setup {
    OFDMParams ofdm;
    uint8_t mode = 48;
    double over_db = 3.0;
    bool preambles = false;
    bool back = true;        ///< the return to the lost place
    Channel channel = Channel::Still;
    double ppm = 0.0;        ///< the sender's clock
    bool afc = false;
    bool alone = false;      ///< from the event on nothing but the return opens an attempt
};

struct Outcome {
    double ended = -1.0;     ///< seconds from the event to the end of the lock; below 0: it stayed
    double packet = -1.0;    ///< seconds from the signal's return to the first packet; below 0: none
    uint64_t locks = 0, lost = 0, deaf = 0;
    CarrierLockLoss why = CarrierLockLoss::None;
    CarrierRxStats st;
    uint64_t packets = 0, digest = 7;   ///< of the packets and the frame reports
};

class Bench {
public:
    explicit Bench(const Setup& s) : set_(s) {
        sc_.ofdm = s.ofdm; sc_.mode = s.mode; sc_.fill_bytes = 1u << 20; sc_.preambles = s.preambles;
        CarrierModes m;
        m.declared = {s.mode};
        cfg_ = makeCarrierLinkConfig(s.ofdm, m);
        cfg_.tx_mode = s.mode;
        cfg_.search_without_preamble = true;
        cfg_.afc = s.afc;
        sc_.clock_ppm = s.ppm;
        sc_.preamble_long_syms = cfg_.air.preamble_long_syms;
        noise_ = noiseAt0dB(sc_) * std::pow(10.0, -0.1 * (static_cast<double>(linkModeLossPointDb(s.mode)) + s.over_db));
        fs_ = s.ofdm.sample_rate;
    }
    double frameSeconds() const { return static_cast<double>(cfg_.air.frame.symbols * cfg_.ofdm.symbolLength()) / fs_; }
    /// A station without preambles is one only a frame 0 shows to be one: how
    /// long the receiver is to have heard it before anything happens to it.
    double learnSeconds() const { return set_.preambles ? 0.0 : static_cast<double>(kAirSuperframeFrames) * frameSeconds(); }

    /// `before` seconds of signal, the event, and `after` seconds of signal.
    Outcome run(const Event& e, double before, double after, uint64_t seed) {
        const auto samples = [&](double s) { return static_cast<size_t>(std::max(0.0, s) * fs_); };
        const size_t frame = samples(frameSeconds()), a = samples(before), away = samples(e.away), skip = static_cast<size_t>(e.skip * static_cast<double>(frame));
        const size_t need = a + away + skip + samples(after);
        if (x_.empty()) sig_ = std::make_unique<airtest::Signal>(sc_);
        while (x_.size() < need + 40 * frame) sig_->appendFrames(1, x_);
        std::mt19937_64 rng(seed);
        const size_t join = static_cast<size_t>(std::uniform_real_distribution<double>(0.0, 32.0)(rng) * static_cast<double>(frame));
        ComplexBuf in(x_.begin() + static_cast<std::ptrdiff_t>(join), x_.begin() + static_cast<std::ptrdiff_t>(join + a + away));
        const float fall = static_cast<float>(std::pow(10.0, -0.05 * e.fall_db));
        for (size_t i = a; i < in.size(); ++i) in[i] *= e.fall_db >= 200.0 ? 0.f : fall;
        const auto rest = x_.begin() + static_cast<std::ptrdiff_t>(join + a + away + skip);
        in.insert(in.end(), rest, rest + static_cast<std::ptrdiff_t>(samples(after)));
        const double spacing = fs_ / static_cast<double>(set_.ofdm.fft_size);
        ComplexBuf y = heard(in, set_.ofdm, set_.channel, std::uniform_real_distribution<double>(-4.0, 4.0)(rng) * spacing, noise_, rng);
        if (e.tone_db > -200.0) {
            const double share = static_cast<double>(OFDMModulator(sc_.ofdm).dataSubcarriers()) / static_cast<double>(set_.ofdm.fft_size);
            const float amp = static_cast<float>(std::sqrt(noise_ * share * std::pow(10.0, 0.1 * e.tone_db)));
            const double f = std::uniform_real_distribution<double>(0.15, 0.35)(rng) * share;
            for (size_t i = a - std::min(a, samples(0.5)); i < y.size(); ++i) {
                const double p = 6.283185307179586 * std::fmod(f * static_cast<double>(i), 1.0);
                y[i] += amp * ComplexSample(static_cast<float>(std::cos(p)), static_cast<float>(std::sin(p)));
            }
        }
        const size_t gone = samples(e.lost), returns = a + away + gone;
        CarrierRx rx(cfg_);
        CarrierRx::TrackingForTest t;

        t.return_to_place = set_.back;
        rx.setTrackingForTest(t);
        Outcome o;
        const size_t part = samples(0.005);
        size_t got_since_lock = 0;
        bool was = false;
        for (size_t k = 0; k < y.size();) {
            size_t n = std::min(part, y.size() - k);
            if (k < a && k + n > a) n = a - k;
            if (gone > 0 && k == a) { if (!e.untold) rx.notifySamplesLost(e.counted ? gone : 0); k += gone; continue; }
            if (set_.alone && k >= a && !t.return_only) { t.return_only = true; rx.setTrackingForTest(t); }
            rx.process(y.data() + k, n);
            for (const CarrierRxFrame& f : rx.takeFrames()) {
                o.digest = 31 * o.digest + (uint64_t{f.superframe} << 32) + (uint64_t{f.counter} << 24) + (uint64_t{f.stream.decoded} << 12) + f.stream.failed;
                uint32_t bits = 0;
                std::memcpy(&bits, &f.snr_db, sizeof bits);
                o.digest = 31 * o.digest + bits;
            }
            k += n;
            LinkPacket p;
            while (rx.pop(p)) {
                ++got_since_lock;
                ++o.packets;
                o.digest = 31 * o.digest + airtest::testPacketId(p);
                if (k > returns && o.packet < 0.0) o.packet = static_cast<double>(k - returns) / fs_;
            }
            const bool locked = rx.state() == CarrierRxState::Locked;
            if (rx.stats().locks_lost > 0 && o.ended < 0.0) {
                o.ended = static_cast<double>(k - std::min(k, a)) / fs_;
                o.why = rx.lastLockLoss();
            }
            if (was && !locked && got_since_lock == 0) ++o.deaf;
            if (!locked) got_since_lock = 0;
            was = locked;
        }
        o.st = rx.stats();
        o.locks = o.st.acquisitions; o.lost = o.st.locks_lost;
        return o;
    }

private:
    Setup set_;
    airtest::SignalConfig sc_;
    CarrierLinkConfig cfg_;
    std::unique_ptr<airtest::Signal> sig_;
    ComplexBuf x_;
    double noise_ = 0.0, fs_ = 1.0;
};

double at(std::vector<double> v, double q) {
    if (v.empty()) return -1.0;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, static_cast<size_t>(q * static_cast<double>(v.size())))];
}

double before(size_t plan) { return plan == 1 ? 14.0 : 4.0; }

/// Away for a second: frames at whose end the lock is gone, and packets lost beyond that second.
void fade(size_t plan, size_t runs) {
    const uint8_t dense = static_cast<uint8_t>(linkModeFor(Modulation::QAM64, FECRate::Rate_2_3));
    for (const bool strong : {false, true})
        for (const double away : {0.5, 1.0}) {
            Setup s;
            s.ofdm = ofdmOf(plan); s.mode = strong ? dense : uint8_t{48}; s.over_db = strong ? 8.0 : 3.0;
            Bench b(s);
            std::vector<double> t;
            size_t kept = 0;
            for (size_t i = 0; i < runs; ++i) {
                const Outcome o = b.run({"fade", away}, before(plan) + b.learnSeconds() + 0.13 * static_cast<double>(i), std::max(6.0, 10.0 * b.frameSeconds()), 200 * plan + i);
                kept += o.lost == 0 && o.locks == 1;
                if (o.packet >= 0.0) t.push_back(o.packet);
            }
            std::printf("  %s, mode %u, away for %g s: %zu of %zu kept the lock; first packet %.2f s after it came back in the median, %.2f at most\n",
                        kNames[plan], s.mode, away, kept, runs, at(t, 0.5), at(t, 1.0));
            std::fflush(stdout);
            // On frames of 1.5 s it depends on where in the frame it falls.
            expect(b.frameSeconds() > 1.0 || (kept == runs && t.size() == runs), "a second without the signal does not end the lock");
        }
}

void end(size_t plan, size_t runs) {
    struct Level { uint8_t mode; double over; };
    const uint8_t dense = static_cast<uint8_t>(linkModeFor(Modulation::QAM64, FECRate::Rate_2_3));
    for (const Level l : {Level{48, 1.0}, Level{48, 3.0}, Level{48, 8.0}, Level{dense, 8.0}}) {
        Setup s;
        s.ofdm = ofdmOf(plan); s.mode = l.mode; s.over_db = l.over;
        Bench b(s);
        std::vector<double> t;
        size_t stayed = 0, why[16] = {};
        for (size_t i = 0; i < runs; ++i) {
            const Outcome o = b.run({"end", 6.0}, before(plan) + 0.13 * static_cast<double>(i), 0.0, 100 * plan + i);
            if (o.ended < 0.0) { ++stayed; continue; }
            t.push_back(o.ended);
            ++why[static_cast<size_t>(o.why)];
        }
        std::printf("  %s (frame %.3f s), mode %u, %g dB over: the lock ended after %.2f s in the median, %.2f to %.2f s; %zu of %zu stayed; signal gone %zu, samples lost %zu\n",
                    kNames[plan], b.frameSeconds(), l.mode, l.over, at(t, 0.5), at(t, 0.0), at(t, 1.0), stayed, runs, why[1], why[2]);
        std::fflush(stdout);
        // Two whole frames of silence are needed to tell, the one before them
        // may be cut short, and in the one after it a codeword begun before may
        // still decode: more than 2 s where a frame is longer than half a second.
        expect(stayed == 0 && at(t, 0.0) > 1.0 && at(t, 1.0) <= (b.frameSeconds() < 0.5 ? 2.0 : 4.1 * b.frameSeconds()), "the lock ends within 2 s, or four frames");
    }
}

/// The return with nothing beside it, over the sender's clock and the
/// resampler: the place it begins at is right after ten seconds as well.
void alone(size_t plan, size_t runs) {
    struct Case { double away, ppm; bool afc, preambles; };
    for (const Case c : {Case{4.0, 0.0, false, false}, Case{10.0, 200.0, false, false}, Case{10.0, -200.0, false, true},
                         Case{10.0, 200.0, true, false}, Case{10.0, -200.0, true, false}}) {
        Setup s;
        s.ofdm = ofdmOf(plan); s.ppm = c.ppm; s.afc = c.afc; s.alone = !c.preambles; s.preambles = c.preambles;
        Bench b(s);
        size_t there = 0, deaf = 0, returned = 0;
        std::vector<double> t;
        for (size_t i = 0; i < runs; ++i) {
            const Outcome o = b.run({"away", c.away}, before(plan) + b.learnSeconds() + 0.13 * static_cast<double>(i), plan == 1 ? 14.0 : 8.0, 400 * plan + i);
            there += o.packet >= 0.0;
            returned += o.st.air_return_locks > 0 || o.st.locks_lost == 0;   // a lock that outlives the gap has no need of it
            deaf += o.deaf;
            if (o.packet >= 0.0) t.push_back(o.packet);
        }
        std::printf("  %s, away %g s, clock %+g ppm%s%s: %zu of %zu back, %zu by the return or never lost, first packet %.2f, %.2f s; %zu deaf\n", kNames[plan], c.away, c.ppm,
                    c.afc ? ", resampler" : "", c.preambles ? ", preambles, the search beside it" : "", there, runs, returned, at(t, 0.5), at(t, 1.0), deaf);
        std::fflush(stdout);
        expect(there == runs && deaf == 0 && (c.preambles || returned == runs), "the return finds the place by itself");
    }
}

/// A stream that is heard all the time.
void same(size_t plan) {
    for (const bool preambles : {false, true}) {
        Outcome o[2];
        for (const bool to_place : {false, true}) {
            Setup s;
            s.ofdm = ofdmOf(plan); s.over_db = 1.0; s.preambles = preambles; s.back = to_place; s.channel = Channel::Slow;
            Bench b(s);
            o[to_place] = b.run({"none"}, plan == 1 ? 60.0 : 20.0, 0.0, 500 + plan);
        }
        std::printf("  %s, %s: %llu packets, %llu locks\n", kNames[plan], preambles ? "preambles" : "none", static_cast<unsigned long long>(o[1].packets), static_cast<unsigned long long>(o[1].locks));
        expect(o[1].packets > 0 && o[0].packets == o[1].packets && o[0].digest == o[1].digest, "packets and frame reports are the same");
    }
}

struct Tally { size_t runs = 0, payload = 0, back = 0, deaf = 0, returns = 0, tries = 0, locks = 0; std::vector<double> t; };

Tally tally(Bench& b, const Event& e, double lead, double after, size_t runs, uint64_t seed) {
    Tally y;
    for (size_t i = 0; i < runs; ++i) {
        const Outcome o = b.run(e, lead + 0.13 * static_cast<double>(i), after, seed + i);
        ++y.runs;
        y.back += o.packet >= 0.0 && o.packet <= 10.0;
        y.deaf += o.deaf;
        y.returns += o.st.air_return_locks;
        y.payload += o.st.air_by_payload; y.locks += o.st.air_locks;
        y.tries += o.st.air_returns;
        if (o.packet >= 0.0) y.t.push_back(o.packet);
    }
    return y;
}

/// `only`: the events whose name holds it; null: all.
void back(size_t plan, size_t runs, double over, uint8_t mode, const char* only) {
    const Event events[] = {{"away 0.5 s", 0.5}, {"away 2 s", 2.0}, {"away 5 s", 5.0}, {"away 12 s", 12.0},
                            {"10 dB down for 5 s", 5.0, 10.0},
                            {"0.05 s lost", 0.0, 200.0, 0.05}, {"0.05 s lost, counted", 0.0, 200.0, 0.05, 0.0, -200.0, true},
                            {"0.05 s lost, untold", 0.0, 200.0, 0.05, 0.0, -200.0, false, true},
                            {"1 s lost", 0.0, 200.0, 1.0}, {"1 s lost, counted", 0.0, 200.0, 1.0, 0.0, -200.0, true},
                            {"away 5 s, a tone 15 dB over the noise", 5.0, 200.0, 0.0, 0.0, 15.0},
                            {"away 5 s, on again 7.4 frames on", 5.0, 200.0, 0.0, 7.4}};
    for (const bool preambles : {false, true})
        for (const Event& e : events) {
            if (only && !std::strstr(e.name, only)) continue;
            Tally y[2];
            for (const bool to_place : {false, true}) {
                Setup s;
                s.ofdm = ofdmOf(plan); s.mode = mode; s.over_db = over; s.preambles = preambles; s.back = to_place;
                Bench b(s);
                y[to_place] = tally(b, e, before(plan), std::max(10.5, plan == 1 ? 14.0 : 0.0), runs, 300 * plan);
            }
            std::printf("  %s, mode %u, %g dB, %s, %s: back %zu -> %zu of %zu; first packet %.2f, %.2f -> %.2f, %.2f s; %zu locks of %zu returns; %zu of %zu locks by a codeword; deaf %zu -> %zu\n",
                        kNames[plan], mode, over, preambles ? "preambles" : "none", e.name, y[0].back, y[1].back, runs, at(y[0].t, 0.5), at(y[0].t, 0.9),
                        at(y[1].t, 0.5), at(y[1].t, 0.9), y[1].returns, y[1].tries, y[1].payload, y[1].locks, y[0].deaf, y[1].deaf);
            std::fflush(stdout);
            expect(y[1].back >= y[0].back && y[1].deaf <= y[0].deaf, "the return loses nothing");
        }
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) return 2;
    const std::string what = argv[1];
    const size_t plan = static_cast<size_t>(std::atoi(argv[2]));
    if (plan >= kPlans) return 2;
    const size_t runs = argc > 3 ? static_cast<size_t>(std::atoi(argv[3])) : plan == 1 ? 3 : 6;
    if (what == "end") end(plan, runs);
    else if (what == "fade") fade(plan, runs);
    else if (what == "back") back(plan, runs, argc > 4 ? std::atof(argv[4]) : 1.0, static_cast<uint8_t>(argc > 5 ? std::atoi(argv[5]) : 48), argc > 6 ? argv[6] : nullptr);
    else if (what == "alone") alone(plan, runs);
    else if (what == "same") same(plan);
    else return 2;
    if (failures == 0) std::printf("ok\n");
    return failures ? 1 : 0;
}
