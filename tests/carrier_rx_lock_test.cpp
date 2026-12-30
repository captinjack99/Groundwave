// The lock that a decoded container confirms: how long a tune-in takes, and what
// must not come of it.
//
//   carrier_rx_lock_test time P MODE OVER_DB RUNS [SEED [PPM [CFO_SC [FADE_HZ]]]]
//                                   times to the lock and to the first packet from
//                                   random places of a transmission, by the second
//                                   reads alone and with the decode of the held
//                                   frames; no gate but locks that are right
//   carrier_rx_lock_test load P MODE [LIMIT] processor time of a tune-in, both ways
//   carrier_rx_lock_test sooner P MODE      a mode that decodes locks sooner
//   carrier_rx_lock_test silent P           nothing decodes: the second reads lock
//   carrier_rx_lock_test counter P [STEP]   a wrong counter confirms nothing
//   carrier_rx_lock_test mode P             nor does a wrong mode
//   carrier_rx_lock_test noise P FRAMES     nor do cells of noise
//   carrier_rx_lock_test once P MODE        every packet once and in order
//   carrier_rx_lock_test hole P MODE        samples lost during the attempt
//   carrier_rx_lock_test change P FROM TO   the mode changes during the attempt
//   carrier_rx_lock_test seeds              no two codewords of a grid that two
//                                           counters share have one scrambler seed
//                                           often enough to matter
//
// Plans: 0 FFT 64, 1 SSB, 2 FFT 128, 3 FFT 256, 4 FFT 1024.

#include "air_stream.hpp"
#include "air_test_signal.hpp"
#include "carrier_link.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_checks = 0, g_failed = 0;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    std::printf("  FAIL: %s\n", what.c_str());
}

std::vector<airtest::Plan> plans() {
    std::vector<airtest::Plan> p = airtest::measuredPlans();
    p.push_back({"FFT 1024", airtest::ofdmOf(1024, 48000, CyclicPrefix::CP_1_8, 0)});
    return p;
}

/// A transmission of one superframe and what a slow tune-in needs after it.
struct Sent {
    std::string name;
    uint8_t mode = 0;
    CarrierLinkConfig cfg;
    ComplexBuf x;
    double loss_db = 0.0;
    size_t frame = 0, pre = 0, P = 1;

    double fs() const { return cfg.ofdm.sample_rate; }
    size_t pitch() const { return P * frame + pre; }
    double sigma2(double esn0_db) const {
        airtest::SignalConfig sc;
        sc.ofdm = cfg.ofdm;
        sc.mode = mode;
        sc.preamble_long_syms = cfg.air.preamble_long_syms;
        sc.esn0_db = esn0_db;
        return airtest::Signal(sc).noiseVariance();
    }
};

Sent makeSent(size_t pi, uint8_t mode, size_t n_frames, double ppm = 0.0) {
    const airtest::Plan plan = plans()[pi];
    Sent s;
    s.name = plan.name;
    s.mode = mode;
    CarrierModes modes;
    modes.declared = {mode};
    s.cfg = makeCarrierLinkConfig(plan.p, modes);
    s.cfg.search_without_preamble = false;   // the way through a preamble is what is tried here
    airtest::SignalConfig sc;
    sc.ofdm = plan.p;
    sc.mode = mode;
    sc.preamble_long_syms = s.cfg.air.preamble_long_syms;
    sc.clock_ppm = ppm;
    sc.fill_bytes = 20000;
    airtest::Signal sig(sc);
    for (size_t i = 0; i < n_frames; ++i) sig.appendFrames(1, s.x);
    s.loss_db = static_cast<double>(linkModeLossPointDb(mode));
    s.frame = static_cast<size_t>(s.cfg.air.frame.symbols) * s.cfg.ofdm.symbolLength();
    s.pre = carrierPreambleSamples(s.cfg);
    s.P = s.cfg.air.preamble_every_frames;
    return s;
}

/// Two paths of equal power, half a cyclic prefix apart, that fade
/// independently at `hz` (Rayleigh); the mean power is kept.
void fade(ComplexBuf& x, size_t apart, double fs, double hz, uint64_t seed) {
    constexpr int kWaves = 12;
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> turn(0.0, 6.283185307179586476925);
    double f[2][kWaves], a[2][kWaves];
    for (int p = 0; p < 2; ++p)
        for (int w = 0; w < kWaves; ++w) { f[p][w] = 6.283185307179586476925 * hz / fs * std::cos(turn(rng)); a[p][w] = turn(rng); }
    std::complex<double> h[2];
    for (size_t i = x.size(); i-- > 0;) {   // backward: the second path reads what is not yet changed
        if (i % 16 == 15 || i + 1 == x.size())
            for (int p = 0; p < 2; ++p) {
                h[p] = 0.0;
                for (int w = 0; w < kWaves; ++w) h[p] += std::polar(std::sqrt(0.5 / kWaves), a[p][w] + f[p][w] * static_cast<double>(i));
            }
        const std::complex<double> v = h[0] * std::complex<double>(x[i]) + (i >= apart ? h[1] * std::complex<double>(x[i - apart]) : 0.0);
        x[i] = ComplexSample(static_cast<float>(v.real()), static_cast<float>(v.imag()));
    }
}

struct Way { bool payload = true; uint32_t counter_off = 0; int mode = -1; };

struct Run {
    bool   locked = false, wrong = false, dropped = false, packet = false;
    double lock_s = 0.0, packet_s = 0.0;
    uint64_t failed = 0;
    CarrierRxStats st;
    CarrierAcquireInfo info;
    std::vector<uint32_t> ids;
};

/// Listen from sample `start` on until the first packet, or for `most_s`; with
/// `past_s` that much longer.
Run listen(const Sent& s, size_t start, double sigma2, double cfo_hz, uint64_t seed, const Way& way,
           double most_s, double past_s = 0.0) {
    CarrierRx rx(s.cfg);
    rx.setPayloadConfirmForTest(way.payload, way.counter_off, way.mode);
    std::mt19937_64 rng(seed);
    std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(sigma2 / 2.0)));
    const size_t chunk = static_cast<size_t>(s.fs() / 100.0);
    const size_t n = std::min(s.x.size() - start, static_cast<size_t>(most_s * s.fs()));
    Run r;
    ComplexBuf y(chunk);
    LinkPacket p;
    size_t until = n;
    const double turn = 6.283185307179586476925 * cfo_hz / s.fs();
    for (size_t at = 0; at + chunk <= until; at += chunk) {
        for (size_t i = 0; i < chunk; ++i) {
            const float re = g(rng), im = g(rng);
            const std::complex<double> w = std::polar(1.0, std::fmod(turn * static_cast<double>(at + i), 6.283185307179586476925));
            y[i] = s.x[start + at + i] * ComplexSample(static_cast<float>(w.real()), static_cast<float>(w.imag())) +
                   ComplexSample(re, im);
        }
        rx.process(y.data(), chunk);
        while (rx.pop(p)) r.ids.push_back(airtest::testPacketId(p));
        if (!r.locked && rx.stats().acquisitions > 0) {
            r.locked = true;
            r.lock_s = static_cast<double>(at + chunk) / s.fs();
            r.info = rx.acquisition();
            // The preamble that ended there, by the sender's count.
            const double end = static_cast<double>(start + r.info.at_preamble) - static_cast<double>(s.pre);
            const double k = std::round(end / static_cast<double>(s.pitch()));
            // A lock dropped within the call that made it leaves the record of
            // the attempt after it, which says nothing about the lock.
            r.dropped = r.info.at_confirmed == 0;
            r.wrong = !r.dropped && (r.info.mode != s.mode ||
                      r.info.counter != static_cast<uint64_t>(k) * s.P % kAirSuperframeFrames ||
                      std::fabs(end - k * static_cast<double>(s.pitch())) > static_cast<double>(s.cfg.ofdm.symbolLength()));
        }
        if (!r.packet && !r.ids.empty()) {
            r.packet = true;
            r.packet_s = static_cast<double>(at + chunk) / s.fs();
            until = std::min(until, at + chunk + static_cast<size_t>(past_s * s.fs()));
        }
    }
    r.st = rx.stats();
    for (const uint64_t v : r.st.acq_failed) r.failed += v;
    return r;
}

struct Times { double median, p90, worst; };
Times timesOf(std::vector<double> v) {
    if (v.empty()) return {-1.0, -1.0, -1.0};
    std::sort(v.begin(), v.end());
    return {v[v.size() / 2], v[std::min(v.size() - 1, v.size() * 9 / 10)], v.back()};
}

/// Frames a listener may need: a superframe to start in, and 40 s or 60 frames.
size_t framesFor(size_t pi) { return pi == 1 ? 64 + 60 : 64 + 64; }

double mostSeconds(const Sent& s) { return static_cast<double>(s.x.size()) / s.fs() - 64.0 * static_cast<double>(s.pitch()) / static_cast<double>(s.P) / s.fs(); }

void times(size_t pi, uint8_t mode, double over_db, size_t runs, uint64_t seed0, double ppm, double cfo_sc, double fade_hz) {
    Sent s = makeSent(pi, mode, framesFor(pi), ppm);
    if (fade_hz > 0.0) fade(s.x, s.cfg.ofdm.cpLength() / 2, s.fs(), fade_hz, seed0);
    const double sigma2 = s.sigma2(s.loss_db + over_db);
    const size_t span = 64 / s.P * s.pitch();
    for (const bool payload : {false, true}) {
        std::vector<double> lock, packet, pre, counter;
        uint64_t failed = 0, by_payload = 0, wrong = 0, restarts = 0, dropped = 0;
        for (size_t i = 0; i < runs; ++i) {
            std::mt19937_64 rng(seed0 * 1000 + i);
            const size_t start = rng() % span;
            const Run r = listen(s, start, sigma2, (i % 2 ? -1.0 : 1.0) * cfo_sc * s.fs() / s.cfg.ofdm.fft_size, rng(), Way{payload, 0, -1}, mostSeconds(s), fade_hz > 0.0 ? 3.0 : 0.0);
            if (r.locked) lock.push_back(r.lock_s);
            dropped += r.dropped;
            if (r.locked && !r.dropped) pre.push_back(static_cast<double>(r.info.at_preamble) / s.fs());
            if (r.locked && !r.dropped) counter.push_back(static_cast<double>(r.info.at_counter - r.info.at_preamble) / s.fs());
            if (r.packet) packet.push_back(r.packet_s);
            if (r.wrong)
                std::printf("  wrong: run %zu, start %zu, preamble end at %.1f preamble intervals, counter %u, replaced %u, slip %.2f then %.2f, %s\n",
                            i, start, (static_cast<double>(start + r.info.at_preamble) - static_cast<double>(s.pre)) / static_cast<double>(s.pitch()),
                            static_cast<unsigned>(r.info.counter), r.info.counter_replaced, r.info.slip_samples, r.info.slip_again_samples,
                            r.info.by_payload ? "by a container" : "by the second reads");
            bool in_order = true;
            for (size_t k = 1; k < r.ids.size(); ++k) in_order = in_order && r.ids[k] > r.ids[k - 1];
            check(in_order, s.name + ": no packet twice or out of order");
            failed += r.failed; by_payload += r.st.acq_by_payload; wrong += r.wrong; restarts += r.st.trial_restarts;
        }
        const Times l = timesOf(lock), p = timesOf(packet);
        std::printf("%-8s mode %2u %+5.1f dB %s lock %6.2f %6.2f %6.2f  packet %6.2f %6.2f %6.2f s  locked %zu packets %zu of %zu, "
                    "failed %llu, wrong %llu, by payload %llu, restarts %llu, dropped at once %llu; "
                    "preamble %.2f, counter %.2f after it, frame %.3f s\n",
                    s.name.c_str(), static_cast<unsigned>(mode), over_db, payload ? "after " : "before", l.median, l.p90, l.worst,
                    p.median, p.p90, p.worst, lock.size(), packet.size(), runs, static_cast<unsigned long long>(failed),
                    static_cast<unsigned long long>(wrong), static_cast<unsigned long long>(by_payload),
                    static_cast<unsigned long long>(restarts), static_cast<unsigned long long>(dropped), timesOf(pre).median, timesOf(counter).median,
                    static_cast<double>(s.frame) / s.fs());
        if (fade_hz > 0.0 && payload && pi == 1) check(restarts > 0 && by_payload > 0, s.name + ": a counter was replaced during the decode");
        check(wrong == 0, s.name + ": every lock has the sender's word, counter, and frame grid");
    }
}

void load(size_t pi, uint8_t mode, size_t max_frames) {
    using Clock = std::chrono::steady_clock;
    const Sent s = makeSent(pi, mode, 40);
    const double sigma2 = s.sigma2(s.loss_db + 1.0);
    const size_t chunk = static_cast<size_t>(s.fs() / 100.0);
    for (const bool payload : {false, true}) {
        double worst = 0.0, worst_tune = 0.0, spent = 0.0, air = 0.0;
        for (uint64_t run = 0; run < 8; ++run) {
            // The same work every time: the least of several times is its own,
            // the rest is what else the machine did.
            std::vector<double> least;
            std::vector<bool> locked;
            for (int again = 0; again < 6; ++again) {
                CarrierRx rx(s.cfg);
                rx.setPayloadConfirmForTest(payload);
                std::mt19937_64 rng(50 + run);
                std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(sigma2 / 2.0)));
                size_t at = rng() % (s.x.size() / 3), call = 0;
                ComplexBuf y(chunk);
                // To the end of the call that gives the first packet.
                for (LinkPacket p; at + chunk <= s.x.size() && !rx.pop(p); at += chunk, ++call) {
                    for (size_t i = 0; i < chunk; ++i) {
                        const float re = g(rng), im = g(rng);
                        y[i] = s.x[at + i] + ComplexSample(re, im);
                    }
                    const auto t0 = Clock::now();
                    rx.process(y.data(), chunk, max_frames);
                    const double t = std::chrono::duration<double>(Clock::now() - t0).count();
                    if (call == least.size()) { least.push_back(t); locked.push_back(rx.stats().acquisitions > 0); }
                    else least[call] = std::min(least[call], t);
                }
            }
            for (size_t i = 0; i < least.size(); ++i) {
                double& w = locked[i] ? worst : worst_tune;
                w = std::max(w, least[i]);
                spent += least[i];
                air += static_cast<double>(chunk) / s.fs();
            }
        }
        std::printf("%-8s mode %2u %s: %.2f %% of real time to the first packet; longest call before the lock %.2f ms, "
                    "at the lock or after %.2f ms (a call is 10 ms of signal)\n",
                    s.name.c_str(), static_cast<unsigned>(mode), payload ? "after " : "before", 100.0 * spent / air,
                    1e3 * worst_tune, 1e3 * worst);
        check(air > 0.0, s.name + ": something was measured");
    }
}

/// In a clear signal the decode confirms, sooner than the second reads and
/// never later.
void sooner(size_t pi, uint8_t mode) {
    const Sent s = makeSent(pi, mode, 64);
    const double sigma2 = s.sigma2(s.loss_db + 10.0);
    double sum[2] = {0.0, 0.0};
    for (uint64_t i = 0; i < 6; ++i) {
        const size_t start = static_cast<size_t>(i) * s.x.size() / 16 + 1234;
        const Run a = listen(s, start, sigma2, 0.0, 10 + i, Way{false, 0, -1}, 1e9);
        const Run b = listen(s, start, sigma2, 0.0, 10 + i, Way{}, 1e9);
        check(a.locked && b.locked && !a.wrong && !b.wrong, s.name + ": both ways lock, and rightly");
        check(b.info.by_payload && b.st.acq_by_payload == 1, s.name + ": the decode confirmed the lock");
        check(b.lock_s <= a.lock_s && b.packet_s <= a.packet_s, s.name + ": no later than the second reads");
        sum[0] += a.lock_s; sum[1] += b.lock_s;
    }
    std::printf("  %s, mode %u: %.2f s to the lock by the second reads, %.2f s with the decode (mean of 6)\n",
                s.name.c_str(), static_cast<unsigned>(mode), sum[0] / 6.0, sum[1] / 6.0);
    check(sum[1] < 0.9 * sum[0], s.name + ": the decode shortens the tune-in by a tenth at least");
}

/// 64-QAM far below its loss point: the pilots read, no codeword does.
void silent(size_t pi) {
    const Sent s = makeSent(pi, 20, 64);
    const double sigma2 = s.sigma2(s.loss_db - 8.0);
    for (uint64_t i = 0; i < 4; ++i) {
        const size_t start = static_cast<size_t>(i) * s.x.size() / 16 + 777;
        const Run a = listen(s, start, sigma2, 0.0, 30 + i, Way{false, 0, -1}, 1e9);
        const Run b = listen(s, start, sigma2, 0.0, 30 + i, Way{}, 1e9);
        check(b.locked && !b.wrong, s.name + ": the second reads confirm the lock when nothing decodes");
        check(!b.info.by_payload && b.st.acq_by_payload == 0 && b.st.codewords_ok == 0, s.name + ": nothing decoded");
        check(b.st.trial_frames > 0, s.name + ": the held frames were tried");
        check(a.lock_s == b.lock_s, s.name + ": at the time it takes without the decode");
    }
}

/// The decode is given every counter but the right one: it confirms nothing, and
/// the second reads make the lock.
void wrongCounter(size_t pi, uint32_t step) {
    size_t tried = 0;
    for (const uint8_t mode : {uint8_t{48}, uint8_t{9}}) {
        const Sent s = makeSent(pi, mode, 40);
        const double sigma2 = s.sigma2(s.loss_db + 10.0);
        const Run right = listen(s, 4321, sigma2, 0.0, 7, Way{}, 1e9);
        check(right.info.by_payload, s.name + ": the right counter confirms");
        for (uint32_t off = 1; off < 64; off += step) {
            const Run r = listen(s, 4321 + off * s.x.size() / 200, sigma2, 0.0, 7 + off, Way{true, off, -1}, 1e9);
            check(r.st.trial_frames > 0, s.name + ": frames were tried under the wrong counter");
            check(r.st.acq_by_payload == 0, s.name + ": counter " + std::to_string(off) + " off confirms nothing");
            check(r.locked && !r.wrong, s.name + ": the second reads make the lock");
            tried += r.st.trial_frames;
        }
    }
    std::printf("  plan %zu: %zu frames tried under a wrong counter\n", pi, tried);
}

void wrongMode(size_t pi) {
    size_t modes = 0;
    for (const uint8_t sent : {uint8_t{48}, uint8_t{3}, uint8_t{9}, uint8_t{20}}) {
        const Sent s = makeSent(pi, sent, 36);
        const double sigma2 = s.sigma2(s.loss_db + 10.0);
        for (int mode = 0; mode < 64; ++mode) {
            if (mode == sent || !linkMode(static_cast<uint8_t>(mode))) continue;
            Run r;
            try { r = listen(s, 999, sigma2, 0.0, 3, Way{true, 0, mode}, 1e9); }
            catch (const std::invalid_argument&) { continue; }   // not a mode of this plan
            ++modes;
            check(r.st.trial_frames > 0 && r.st.acq_by_payload == 0,
                  s.name + ": mode " + std::to_string(sent) + " tried as " + std::to_string(mode) + " confirms nothing");
        }
    }
    std::printf("  plan %zu: %zu pairs of a sent and a wrong mode\n", pi, modes);
    check(modes > 20, "pairs were tried");
}

/// Cells of noise to the decoder of every mode, as after a word and a counter
/// read from noise; and noise to the whole receiver.
void noise(size_t pi, size_t n_frames) {
    const Sent s = makeSent(pi, 48, 1);
    std::mt19937_64 rng(99);
    std::normal_distribution<float> g(0.f, 0.7071f);
    uint64_t completed = 0, passed = 0;
    for (int mode = 0; mode < 64; ++mode) {
        if (!linkMode(static_cast<uint8_t>(mode))) continue;
        AirStreamConfig sc;
        sc.plan = airPlanFromOfdm(s.cfg.ofdm);
        sc.mode = static_cast<uint8_t>(mode);
        sc.P_pre = s.cfg.air.preamble_every_frames;
        AirStreamDecoder dec(sc);
        if (!dec.ok()) continue;
        LinkDepacketizer sink;
        const size_t cells = static_cast<size_t>(dec.frame().cells_per_frame);
        ComplexBuf y(cells);
        const std::vector<float> nv(cells, 0.5f);
        for (size_t f = 0; f < n_frames; ++f) {
            for (ComplexSample& v : y) { const float re = g(rng), im = g(rng); v = ComplexSample(re, im); }
            const AirStreamFrameReport rep = dec.feedFrame(f / 64, static_cast<uint32_t>(f % 64), y.data(), nv.data(), sink);
            completed += rep.completed;
            passed += rep.decoded;
        }
    }
    CarrierRx rx(s.cfg);
    ComplexBuf x(static_cast<size_t>(s.fs()));
    for (int sec = 0; sec < 120; ++sec) {
        for (ComplexSample& v : x) { const float re = g(rng), im = g(rng); v = ComplexSample(re, im); }
        rx.process(x.data(), x.size());
    }
    std::printf("  %s: %llu codewords of noise, %llu passed; 120 s of noise, %llu attempts, %llu locks\n", s.name.c_str(),
                static_cast<unsigned long long>(completed), static_cast<unsigned long long>(passed),
                static_cast<unsigned long long>(rx.stats().acq_attempts), static_cast<unsigned long long>(rx.stats().acquisitions));
    check(completed > 0 && passed == 0, s.name + ": noise passes for no container");
    check(rx.stats().acquisitions == 0, s.name + ": noise makes no lock");
}

/// The packets are the sender's, each once and in order, and the same as by the
/// second reads: what was decoded before the confirmation is not handed on
/// again, and nothing of it is missing.
void once(size_t pi, uint8_t mode) {
    const Sent s = makeSent(pi, mode, 60);
    const double sigma2 = s.sigma2(s.loss_db + 6.0);
    size_t packets = 0;
    for (uint64_t i = 0; i < 5; ++i) {
        const size_t start = static_cast<size_t>(i) * s.x.size() / 12 + 2000;
        const double most = (static_cast<double>(s.x.size() - start) - 1.0) / s.fs();
        const Run a = listen(s, start, sigma2, 0.0, 70 + i, Way{false, 0, -1}, most, 1e6);
        const Run b = listen(s, start, sigma2, 0.0, 70 + i, Way{}, most, 1e6);
        check(b.info.by_payload && !b.ids.empty(), s.name + ": locked by the decode, with packets");
        bool in_order = true;
        for (size_t k = 1; k < b.ids.size(); ++k) in_order = in_order && b.ids[k] == b.ids[k - 1] + 1;
        check(in_order, s.name + ": every packet once and in order");
        check(a.ids == b.ids, s.name + ": the packets are those of a lock by the second reads (" +
                                  std::to_string(a.ids.size()) + " and " + std::to_string(b.ids.size()) + ")");
        packets += b.ids.size();
    }
    std::printf("  %s, mode %u: %zu packets\n", s.name.c_str(), static_cast<unsigned>(mode), packets);
}

/// Samples go missing while the attempt decodes: it fails, nothing of it is
/// handed on, and the next attempt gives the packets that follow, in order.
void hole(size_t pi, uint8_t mode) {
    const Sent s = makeSent(pi, mode, 64);
    const double sigma2 = s.sigma2(s.loss_db + 6.0);
    const Run whole = listen(s, 2000, sigma2, 0.0, 5, Way{}, 1e9);
    check(whole.info.by_payload, s.name + ": the decode confirms without the hole");
    // Between the counter and the confirmation.
    const size_t cut = static_cast<size_t>((whole.info.at_counter + whole.info.at_confirmed) / 2);
    CarrierRx rx(s.cfg);
    std::mt19937_64 rng(5);
    std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(sigma2 / 2.0)));
    ComplexBuf y(s.x.begin() + 2000, s.x.end());
    for (ComplexSample& v : y) { const float re = g(rng), im = g(rng); v += ComplexSample(re, im); }
    std::vector<uint32_t> ids;
    LinkPacket p;
    const auto feed = [&](size_t from, size_t to) {
        for (size_t at = from; at < to; at += 480) {
            rx.process(y.data() + at, std::min<size_t>(480, to - at));
            while (rx.pop(p)) ids.push_back(airtest::testPacketId(p));
        }
    };
    feed(0, cut);
    check(rx.state() == CarrierRxState::Acquiring && ids.empty(), s.name + ": the hole falls inside the attempt");
    rx.notifySamplesLost();
    check(rx.stats().acq_failed[static_cast<size_t>(CarrierAcquireFail::SamplesLost)] == 1, s.name + ": which it ends");
    feed(cut + s.frame / 3, y.size());
    bool in_order = !ids.empty();
    for (size_t k = 1; k < ids.size(); ++k) in_order = in_order && ids[k] == ids[k - 1] + 1;
    check(in_order && rx.stats().acquisitions == 1 && rx.stats().acq_by_payload == 1,
          s.name + ": the next attempt locks by the decode, every packet once and in order");
    std::printf("  %s: %zu packets after the hole\n", s.name.c_str(), ids.size());
}

/// The mode changes while a listener tunes in, from places before the change:
/// it ends in a lock that decodes the new mode, no later than without the decode.
void change(size_t pi, uint8_t from_mode, uint8_t to_mode) {
    Sent a = makeSent(pi, from_mode, 64);
    CarrierModes modes;
    modes.declared = {from_mode, to_mode};
    airtest::SignalConfig sc;
    sc.ofdm = plans()[pi].p;
    sc.mode = to_mode;
    sc.preamble_long_syms = a.cfg.air.preamble_long_syms;
    sc.fill_bytes = 20000;
    sc.first_packet = 100000;
    airtest::Signal sig(sc);
    for (size_t i = 0; i < 40; ++i) sig.appendFrames(1, a.x);
    const double sigma2 = a.sigma2(a.loss_db + 12.0);
    const double change_at = static_cast<double>(64 / a.P * a.pitch());
    double sum[2] = {0.0, 0.0};
    size_t runs = 0;
    for (double before = 1.0; before <= 12.0; before += 1.0, ++runs) {
        const size_t start = static_cast<size_t>(change_at - before * static_cast<double>(a.pitch()) / static_cast<double>(a.P));
        for (const bool payload : {false, true}) {
            CarrierRx rx(a.cfg);
            rx.setPayloadConfirmForTest(payload);
            std::mt19937_64 rng(17);
            std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(sigma2 / 2.0)));
            LinkPacket p;
            ComplexBuf y(480);
            size_t at = start;
            bool got = false;
            for (; at + 480 <= a.x.size() && !got; at += 480) {
                for (size_t i = 0; i < 480; ++i) { const float re = g(rng), im = g(rng); y[i] = a.x[at + i] + ComplexSample(re, im); }
                rx.process(y.data(), 480);
                while (rx.pop(p)) got = got || airtest::testPacketId(p) >= 100000;
            }
            check(got, a.name + ": the new mode is received, " + std::to_string(before) + " frames before the change on");
            sum[payload] += static_cast<double>(at - start) / a.fs();
        }
    }
    std::printf("  %s, mode %u to %u: first packet of the new mode after %.2f s, %.2f s with the decode (mean of %zu)\n", a.name.c_str(),
                static_cast<unsigned>(from_mode), static_cast<unsigned>(to_mode), sum[0] / static_cast<double>(runs),
                sum[1] / static_cast<double>(runs), runs);
    check(sum[1] <= 1.02 * sum[0], a.name + ": no later than by the second reads");
}

/// A counter off by a whole number of codewords leaves the grid as it is; only
/// the scrambler seed then tells the codewords apart, and it has 15 bits.
void seeds() {
    uint64_t pairs = 0, same = 0, grids = 0, all = 0, most = 0;
    for (size_t pi = 0; pi < plans().size(); ++pi) {
        const AirPlan plan = airPlanFromOfdm(plans()[pi].p);
        for (int mode = 0; mode < 64; ++mode) {
            const AirModeInfo info = airModeInfo(static_cast<uint8_t>(mode));
            AirStreamConfig sc;
            sc.plan = plan;
            sc.mode = static_cast<uint8_t>(mode);
            if (!info.defined) continue;
            const AirStreamDecoder dec(sc);
            if (!dec.ok()) continue;
            const uint64_t cells = dec.frame().cells_per_frame, words = 64 * cells / info.C;
            most = std::max(most, kAirAcquireEndFrames * cells / info.C);
            for (uint64_t off = 1; off < 64; ++off) {
                ++all;
                if (off * cells % info.C != 0) continue;
                ++grids;
                const uint64_t d = off * cells / info.C;
                for (uint64_t w = 0; w + d < words; ++w) {
                    ++pairs;
                    same += linkScramblerSeed(0, static_cast<uint16_t>(w)) == linkScramblerSeed(0, static_cast<uint16_t>(w + d));
                }
            }
        }
    }
    std::printf("  %llu of %llu counter errors leave a codeword grid; on them %llu of %llu codewords have the seed of the other\n",
                static_cast<unsigned long long>(grids), static_cast<unsigned long long>(all),
                static_cast<unsigned long long>(same), static_cast<unsigned long long>(pairs));
    std::printf("  at most %llu containers in the frames of one attempt\n", static_cast<unsigned long long>(most));
    check(static_cast<double>(same) <= 1e-4 * static_cast<double>(pairs), "the seeds of such a pair differ, one in 10,000 apart");
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    auto arg = [&](int i, double dflt) { return argc > i ? std::atof(argv[i]) : dflt; };
    const size_t pi = static_cast<size_t>(arg(2, 0));
    const uint8_t mode = static_cast<uint8_t>(arg(3, 48));
    if (what == "time") times(pi, mode, arg(4, 1), static_cast<size_t>(arg(5, 20)), static_cast<uint64_t>(arg(6, 1)), arg(7, 0), arg(8, 0), arg(9, 0));
    else if (what == "load") load(pi, mode, static_cast<size_t>(arg(4, 0)));
    else if (what == "sooner") sooner(pi, mode);
    else if (what == "silent") silent(pi);
    else if (what == "counter") wrongCounter(pi, static_cast<uint32_t>(arg(3, 1)));
    else if (what == "mode") wrongMode(pi);
    else if (what == "noise") noise(pi, static_cast<size_t>(arg(3, 100)));
    else if (what == "once") once(pi, mode);
    else if (what == "hole") hole(pi, mode);
    else if (what == "change") change(pi, mode, static_cast<uint8_t>(arg(4, 9)));
    else if (what == "seeds") seeds();
    else { std::printf("unknown section\n"); return 2; }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 && g_checks > 0 ? 0 : 1;
}
