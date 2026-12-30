// Attempts and locks of the search without preambles
// (CarrierLinkConfig::search_without_preamble).
//
//   carrier_rx_air_lock_test bare P     0 to 10 (pilot_start_common.hpp): a stream without
//                                       preambles, joined at places by chance, is found,
//                                       locked, and decoded
//   carrier_rx_air_lock_test late P     a station that comes on late in a cycle of the search,
//                                       after noise and after digital silence, is found in it
//   carrier_rx_air_lock_test outside P  an attempt decides what AirTuneIn run by the test
//                                       decides at the same alignment, at the same samples
//   carrier_rx_air_lock_test offsets    carrier offsets up to the end of the range and past
//                                       it, steps of the front end, a gap, a clock, afc
//   carrier_rx_air_lock_test foreign P [SECONDS]   another plan's signal: no lock
//   carrier_rx_air_lock_test noise P [SECONDS]     noise: no lock
//   carrier_rx_air_lock_test gain P                when a gain ahead of the receiver stands still
//   carrier_rx_air_lock_test rest P                pilots of this plan without a word: tried
//                                                  after 4, 8, 16 s
//   carrier_rx_air_lock_test race P                attempts with and without a preamble at
//                                                  once, at one signal and at two
//   carrier_rx_air_lock_test payload P             a decoded codeword confirms: sooner, the same
//                                                  for calls of any length, never with a wrong
//                                                  counter
//   carrier_rx_air_lock_test layers P              the same in layered modes, whichever of the
//                                                  two layers decodes, for either kind of attempt
//   carrier_rx_air_lock_test dies P                a signal that ends while the frames of its
//                                                  attempt are decoded, and another after it
//   carrier_rx_air_lock_test onpilot P             the same tone right on a pilot, from the start and
//                                                  coming on in a lock
//   carrier_rx_air_lock_test beside P              a steady tone 15 dB over the noise of the
//                                                  whole band, with and without preambles
//   carrier_rx_air_lock_test image P               a strong path a quarter of a symbol off, where
//                                                  the pilots read the same, that goes away
//                                                  after the first looks
//   carrier_rx_air_lock_test times P RUNS [MODE [OVER [TONE]]]   tune-in times, with and without
//                                                  preambles, OVER dB over the loss point; MODE
//                                                  -1: the plan's own; beside a tone TONE dB over
//                                                  the noise of the whole band

#include "carrier_link_test_common.hpp"
#include "pilot_start_common.hpp"

#include "air_search.hpp"
#include "air_tune_in.hpp"
#include "layer_cells.hpp"

#include <chrono>
#include <cstdlib>
#include <cstring>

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

using ull = unsigned long long;
constexpr uint8_t kMode = 48;

uint8_t ownMode(size_t plan) {
    static const std::pair<Modulation, FECRate> own[7] = {
        {Modulation::BPSK, FECRate::Rate_1_4},   {Modulation::QPSK, FECRate::Rate_1_2},   {Modulation::QAM16, FECRate::Rate_3_4},
        {Modulation::QAM64, FECRate::Rate_4_5},  {Modulation::QAM256, FECRate::Rate_8_9}, {Modulation::QAM1024, FECRate::Rate_9_10},
        {Modulation::BPSK, FECRate::Rate_1_4}};
    return static_cast<uint8_t>(plan < 4 ? linkModeFor(Modulation::QAM16, FECRate::Rate_3_4) : linkModeFor(own[plan - 4].first, own[plan - 4].second));
}

CarrierLinkConfig configOf(const OFDMParams& p, bool search, uint8_t mode = kMode) {
    CarrierModes m;
    m.declared = {mode};
    CarrierLinkConfig cfg = makeCarrierLinkConfig(p, m);
    cfg.tx_mode = mode;
    cfg.search_without_preamble = search;
    return cfg;
}

double spacing(const OFDMParams& p) { return static_cast<double>(p.sample_rate) / static_cast<double>(p.fft_size); }

/// Frames of a stream, noiseless.
struct Stream {
    airtest::SignalConfig sc;
    std::unique_ptr<airtest::Signal> sig;
    ComplexBuf x;
    double noise0 = 0.0;   ///< variance of the noise on a sample at Es/N0 0 dB
    Stream(size_t plan, size_t frames, bool preambles, uint64_t first = 0, double ppm = 0.0, uint8_t mode = kMode) {
        sc.ofdm = ofdmOf(plan); sc.mode = mode; sc.fill_bytes = 16384; sc.preambles = preambles; sc.first_frame = first;
        sc.clock_ppm = ppm;
        sc.preamble_long_syms = configOf(sc.ofdm, false, mode).air.preamble_long_syms;
        sig = std::make_unique<airtest::Signal>(sc);
        sig->appendFrames(frames, x);
        noise0 = noiseAt0dB(sc);
    }
    size_t sym() const { return sig->symbolSamples(); }
    size_t frame() const { return sig->symbols() * sym(); }
    double noise(double over_db) const { return noise0 * std::pow(10.0, -0.1 * (static_cast<double>(linkModeLossPointDb(sc.mode)) + over_db)); }
    ComplexBuf from(size_t at) const { return ComplexBuf(x.begin() + static_cast<std::ptrdiff_t>(at), x.end()); }
};

CarrierRx::TrackingForTest bare() {
    CarrierRx::TrackingForTest t;

    return t;
}

/// What came out of a receiver.
struct Heard {
    size_t packets = 0, wrong = 0, twice = 0, missing = 0;   ///< bytes that are not the packet's; ids that go back; ids left out
    uint64_t first_at = 0;       ///< samples given when the first packet was there
    uint32_t last = 0;
    size_t frames = 0, bad_counters = 0;   ///< frames whose counter does not follow the one before, a lock's move apart: it cuts frames again
    uint64_t moves = 0;
    size_t failed = 0, decoded = 0;        ///< codewords
    int counter = -1;
    void take(CarrierRx& rx) {
        for (const CarrierRxFrame& f : rx.takeFrames()) {
            if (counter >= 0 && f.counter != static_cast<unsigned>(counter + 1) % 64 && rx.stats().lock_moves == moves) ++bad_counters;
            moves = rx.stats().lock_moves;
            counter = static_cast<int>(f.counter);
            ++frames;
            failed += f.stream.failed;
            decoded += f.stream.decoded;
        }
        LinkPacket p;
        while (rx.pop(p)) {
            const uint32_t id = airtest::testPacketId(p);
            if (airtest::testPacket(id).data != p.data) ++wrong;
            if (packets > 0 && id <= last) ++twice;
            if (packets > 0 && id > last + 1) missing += id - last - 1;
            if (packets == 0) first_at = rx.stats().samples_in;
            last = id;
            ++packets;
        }
    }
};

void feed(CarrierRx& rx, Heard& h, const ComplexBuf& y, size_t from, size_t to, size_t part = 2048) {
    for (size_t at = from; at < to; at += part) {
        rx.process(y.data() + at, std::min(part, to - at));
        h.take(rx);
    }
}

std::string line(const CarrierRx& rx, const Heard& h) {
    const CarrierRxStats& s = rx.stats();
    char b[400];
    int n = std::snprintf(b, sizeof b, "attempts %llu, locks %llu, dropped %llu, passed over %llu, by preamble %llu, all locks %llu, lost %llu | frames %zu, codewords %zu, failed %zu, packets %zu | failed:",
                          static_cast<ull>(s.air_attempts), static_cast<ull>(s.air_locks), static_cast<ull>(s.air_dropped), static_cast<ull>(s.air_refused_places),
                          static_cast<ull>(s.acq_attempts), static_cast<ull>(s.acquisitions), static_cast<ull>(s.locks_lost), h.frames, h.decoded, h.failed, h.packets);
    for (size_t i = 0; i < 11; ++i)
        if (s.air_failed[i] && n < 380) n += std::snprintf(b + n, sizeof b - static_cast<size_t>(n), " %zu:%llu", i, static_cast<ull>(s.air_failed[i]));
    return b;
}

/// Every attempt has ended one way, or still runs.
void sums(const char* what, const CarrierRx& rx) {
    const CarrierRxStats& s = rx.stats();
    uint64_t ended = s.air_locks + s.air_dropped + s.air_moves + s.air_same;
    for (const uint64_t f : s.air_failed) ended += f;
    expect(s.air_attempts == ended || s.air_attempts == ended + 1, "%s: %llu attempts, %llu ended", what, static_cast<ull>(s.air_attempts), static_cast<ull>(ended));
}

void clean(const char* what, const Heard& h, const CarrierRx& rx) {
    expect(h.wrong == 0 && h.twice == 0 && h.bad_counters == 0, "%s: %zu packets wrong, %zu twice or out of order, %zu counters out of step", what, h.wrong, h.twice, h.bad_counters);
    sums(what, rx);
}

// ---------------------------------------------------------------------------

void bareCase(size_t plan) {
    const size_t frames = plan < 7 ? 46 : 34;
    const Stream st(plan, frames, false, 37);
    const CarrierLinkConfig cfg = configOf(st.sc.ofdm, true);
    CarrierRx rx(cfg);
    rx.setTrackingForTest(bare());
    const size_t capacity = rx.bufferCapacity();
    std::mt19937_64 rng(100 + plan);
    double sum = 0.0;
    size_t runs = 0;
    const size_t most = plan < 7 ? 4 : 2;
    for (const Channel ch : {Channel::Still, Channel::Two})
        for (size_t i = 0; i < most; ++i, ++runs) {
            const size_t at = std::uniform_int_distribution<size_t>(0, 3 * st.frame())(rng);
            const double off = std::uniform_real_distribution<double>(-12.0, 12.0)(rng) * spacing(cfg.ofdm);
            const ComplexBuf y = heard(st.from(at), cfg.ofdm, ch, off, st.noise(ch == Channel::Still ? 3.0 : 8.0), rng);
            rx.reset();
            Heard h;
            feed(rx, h, y, 0, y.size());
            expect(rx.state() == CarrierRxState::Locked && rx.stats().air_locks == 1 && rx.stats().acquisitions == 1 && rx.stats().locks_lost == 0 && h.packets > 5 && h.missing == 0,
                   "run %zu: %s", runs, line(rx, h).c_str());
            // Two paths can leave a codeword under a dip.
            expect(ch == Channel::Two || h.failed == 0, "run %zu: %zu codewords failed", runs, h.failed);
            clean("bare", h, rx);
            const CarrierAcquireInfo info = rx.acquisition();
            expect(info.word_known && info.mode == kMode && info.at_confirmed > info.at_preamble && info.at_confirmed <= y.size(), "run %zu: the attempt is not told", runs);
            sum += static_cast<double>(h.first_at) / cfg.ofdm.sample_rate;
        }
    expect(rx.bufferCapacity() == capacity, "the buffer grew");
    std::printf("  plan %zu (%s): %zu runs, first packet after %.3f s on average\n", plan, kNames[plan], runs, sum / static_cast<double>(runs));
}

void lateCase(size_t plan) {
    const Stream st(plan, plan < 7 ? 30 : 22, false, 37);
    const CarrierLinkConfig cfg = configOf(st.sc.ofdm, true);
    CarrierRx rx(cfg);
    rx.setTrackingForTest(bare());
    std::mt19937_64 rng(300 + plan);
    for (const bool silent : {false, true})
        for (const size_t before : {200u, 270u, 340u, 410u}) {   // symbols of the cycle before the station
            const size_t at = std::uniform_int_distribution<size_t>(0, 3 * st.frame())(rng);
            const double off = std::uniform_real_distribution<double>(-12.0, 12.0)(rng) * spacing(cfg.ofdm);
            const ComplexBuf quiet(before * st.sym() + st.sym() / 3, ComplexSample(0.f, 0.f));
            ComplexBuf y = st.from(at);
            if (!silent) y.insert(y.begin(), quiet.begin(), quiet.end());
            y = heard(y, cfg.ofdm, Channel::Still, off, st.noise(3.0), rng);
            if (silent) y.insert(y.begin(), quiet.begin(), quiet.end());
            rx.reset();
            Heard h;
            feed(rx, h, y, 0, y.size(), st.sym());
            const double heard_after = (static_cast<double>(h.first_at) - static_cast<double>(quiet.size())) / static_cast<double>(st.sym());
            std::printf("  plan %zu (%s), on after %zu symbols of %s: first packet %.0f symbols later; %s\n", plan, kNames[plan], before,
                        silent ? "digital silence" : "noise", h.packets ? heard_after : -1.0, line(rx, h).c_str());
            expect(h.packets > 5 && h.wrong == 0 && h.twice == 0 && rx.stats().locks_lost == 0, "the station is not heard, or not cleanly");
            // Found in the next cycle only, it took 340 to 610 (270 and 340 symbols of noise).
            expect(heard_after < (plan == 4 ? 400.0 : 300.0), "it is heard late");
            expect(rx.stats().air_failed[static_cast<size_t>(CarrierAcquireFail::Timing)] == 0, "a lock was begun before the station");
            clean("late", h, rx);
        }
}

/// The search and AirTuneIn by themselves, to the first confirmation.
struct Outside { bool confirmed = false; AirTuneInResult r; uint64_t at = 0; uint32_t attempts = 0; };
Outside outside(const ComplexBuf& x, const CarrierLinkConfig& cfg) {
    AirPreamblePattern pre;
    pre.interval_frames = 0;
    pre.long_symbols = cfg.air.preamble_long_syms;
    pre.short_samples = static_cast<uint32_t>(kAirPreambleShortSymbols * cfg.ofdm.symbolLength());
    const AirSearchThresholds thr = airSearchThresholds(*cfg.air.pilots, pre);
    AirPrefixSearch one(*cfg.air.pilots, thr.gate);
    AirAligner two(cfg.air.pilots, pre);
    AirTuneIn tune(cfg.ofdm, cfg.air.pilots, pre);
    const int64_t Ls = static_cast<int64_t>(cfg.ofdm.symbolLength());
    Outside o;
    bool on = false, timing = false;
    for (;;) {
        if (on && tune.needEnd() < static_cast<int64_t>(one.nextLookAt())) {
            if (tune.needEnd() > static_cast<int64_t>(x.size())) return o;
            tune.step(x.data(), 0, x.size());
            if (tune.status() == AirTuneIn::Status::Confirmed) { o.confirmed = true; o.r = tune.result(); return o; }
            on = tune.status() == AirTuneIn::Status::Running;
            continue;
        }
        const uint64_t fed = one.samplesTaken();
        if (fed >= x.size()) return o;
        bool ready = false;
        AirPrefixLook look;
        one.push(x.data() + fed, x.size() - fed, ready, look);
        if (!ready) return o;
        if (on && timing && look.symbols <= 64) {
            int64_t d = (static_cast<int64_t>(look.window_start) - static_cast<int64_t>(o.at)) % Ls;
            if (d < 0) d += Ls;
            if (d >= Ls / 2) d -= Ls;
            tune.retime(d, 0.5 * look.symbols);
        }
        timing = timing && look.symbols < 64;
        if (on || !look.gate) continue;
        if (look.symbols > kAirAlignMaxSymbols) {   // the newest of a longer look
            look.window_start += (look.symbols - kAirAlignMaxSymbols) * cfg.ofdm.symbolLength();
            look.symbols = kAirAlignMaxSymbols;
        }
        const AirAlignment a = two.align(x.data() + look.window_start, x.size() - look.window_start, look.fraction, look.symbols, thr.align[look.look], thr.own[look.look], one.taps());
        if (!a.aligned) continue;
        tune.start(static_cast<int64_t>(look.window_start), (a.offset + look.fraction) * spacing(cfg.ofdm), look.symbols, a.phases.data(), a.phase_count, one.taps());
        o.at = look.window_start;
        ++o.attempts;
        on = true;
        timing = look.symbols < 64;
    }
}

void outsideCase(size_t plan) {
    const Stream st(plan, plan < 7 ? 40 : 30, false, 5);
    const CarrierLinkConfig cfg = configOf(st.sc.ofdm, true);
    CarrierRx rx(cfg);
    rx.setTrackingForTest(bare());
    rx.setPayloadConfirmForTest(false);   // AirTuneIn by itself decodes nothing
    size_t compared = 0;
    for (uint32_t seed = 0; seed < (plan < 7 ? 5u : 2u); ++seed) {
        std::mt19937_64 rng(seed + 50 * plan);
        const size_t at = std::uniform_int_distribution<size_t>(0, 2 * st.frame())(rng);
        const ComplexBuf y = heard(st.from(at), cfg.ofdm, seed % 2 ? Channel::Two : Channel::Still, (3.3 * seed - 6.0) * spacing(cfg.ofdm), st.noise(seed % 2 ? 6.0 : 1.0), rng);
        const Outside want = outside(y, cfg);
        if (!want.confirmed || want.attempts > 1) continue;
        ++compared;
        for (const size_t part : {size_t{4096}, size_t{97}, y.size()}) {
            rx.reset();
            Heard h;
            feed(rx, h, y, 0, y.size(), part);
            const CarrierAcquireInfo got = rx.acquisition(), &w = want.r.info;
            expect(rx.stats().air_locks == 1, "seed %u, calls of %zu: no lock: %s", seed, part, line(rx, h).c_str());
            expect(got.mode == w.mode && got.counter == w.counter && got.frames_read == w.frames_read && got.at_preamble == want.at && got.at_word == w.at_word &&
                   got.at_counter == w.at_counter && got.at_confirmed == w.at_confirmed && std::fabs(got.slip_samples - w.slip_samples) < 1e-9,
                   "seed %u, calls of %zu: counter %u at %llu, word at %llu, confirmed at %llu; for %u at %llu, %llu, %llu", seed, part, static_cast<unsigned>(got.counter),
                   static_cast<ull>(got.at_counter), static_cast<ull>(got.at_word), static_cast<ull>(got.at_confirmed), static_cast<unsigned>(w.counter),
                   static_cast<ull>(w.at_counter), static_cast<ull>(w.at_word), static_cast<ull>(w.at_confirmed));
            clean("outside", h, rx);
        }
    }
    expect(compared >= (plan < 7 ? 3u : 1u), "only %zu compared", compared);
    std::printf("  plan %zu (%s): %zu compared\n", plan, kNames[plan], compared);
}

void offsetsCase() {
    for (const size_t plan : {size_t{0}, size_t{3}}) {
        const Stream st(plan, 60, false, 11);
        const double sc = spacing(st.sc.ofdm), fs = st.sc.ofdm.sample_rate;
        std::mt19937_64 rng(5);
        const CarrierLinkConfig cfg = configOf(st.sc.ofdm, true);
        const auto run = [&](const char* what, const CarrierLinkConfig& c, const ComplexBuf& y, bool locks, double at) {
            CarrierRx rx(c);
            rx.setTrackingForTest(bare());
            Heard h;
            feed(rx, h, y, 0, y.size());
            expect(locks ? rx.stats().air_locks == 1 && h.packets > 5 && h.missing == 0 && h.failed == 0 : rx.stats().acquisitions == 0 && rx.stats().offset_refused > 0,
                   "plan %zu, %s: %s, refused %llu", plan, what, line(rx, h).c_str(), static_cast<ull>(rx.stats().offset_refused));
            if (locks) expect(std::fabs(static_cast<double>(rx.cfoHz()) - at) < 0.02 * sc, "plan %zu, %s: offset %.3f for %.3f subcarriers", plan, what, static_cast<double>(rx.cfoHz()) / sc, at / sc);
            clean(what, h, rx);
        };
        for (const double off : {-15.8, -9.5, -0.5, 0.0, 4.49, 15.8})
            run("offset", cfg, heard(st.x, cfg.ofdm, Channel::Still, off * sc, st.noise(4.0), rng), true, off * sc);
        run("past the range", cfg, heard(st.x, cfg.ofdm, Channel::Still, 16.9 * sc, st.noise(4.0), rng), false, 0.0);
        CarrierLinkConfig wide = cfg;
        wide.cfo_acquisition_range_hz = 24.0 * sc;
        run("a wide range", wide, heard(st.x, cfg.ofdm, Channel::Still, 23.7 * sc, st.noise(4.0), rng), true, 23.7 * sc);
        const Stream slow(plan, 60, false, 11, -150.0), fast(plan, 60, false, 11, 150.0);
        for (const Stream* s : {&slow, &fast})
            run("a clock 150 ppm off", cfg, heard(s->x, cfg.ofdm, Channel::Still, 2.0 * sc, st.noise(5.0), rng), true, 2.0 * sc);
        CarrierLinkConfig afc = cfg;
        afc.afc = true;
        run("afc", afc, heard(st.x, cfg.ofdm, Channel::Still, 3.2 * sc, st.noise(4.0), rng), true, 3.2 * sc);

        // The front end moves while an attempt reads: told ahead, and told late.
        for (const bool late : {false, true})
            for (const size_t symbol : {30, 47, 61}) {
                const size_t step = symbol * st.sym() + 7;
                ComplexBuf y = heard(st.x, cfg.ofdm, Channel::Still, 1.2 * sc, st.noise(4.0), rng);
                const double hz = -3.4 * sc;
                for (size_t i = step; i < y.size(); ++i)
                    y[i] *= ComplexSample(std::polar(1.0, -2.0 * kPi * std::fmod(hz * static_cast<double>(i - step) / fs, 1.0)));
                CarrierRx rx(cfg);
                rx.setTrackingForTest(bare());
                Heard h;
                const size_t told = late ? step + cfg.ofdm.cpLength() : 0;
                feed(rx, h, y, 0, told);
                rx.frontEndRetuned(hz, step);
                feed(rx, h, y, told, y.size());
                expect(rx.stats().air_locks == 1 && rx.stats().locks_lost == 0 && h.packets > 5 && h.missing == 0 && h.failed == 0, "plan %zu, step at symbol %zu, late %d: %s", plan, symbol, late, line(rx, h).c_str());
                expect(std::fabs(static_cast<double>(rx.cfoHz()) - 1.2 * sc) < 0.03 * sc, "plan %zu, step at symbol %zu: offset %.3f", plan, symbol, static_cast<double>(rx.cfoHz()) / sc);
                clean("step", h, rx);
            }
        {   // Samples lost while an attempt runs, then a lock that ends: the next one takes up behind it.
            const ComplexBuf y = heard(st.x, cfg.ofdm, Channel::Still, 1.2 * sc, st.noise(4.0), rng);
            CarrierRx rx(cfg);
            rx.setTrackingForTest(bare());
            Heard h;
            size_t at = 0;
            while (rx.stats().air_attempts == 0 && at < y.size() / 2) { feed(rx, h, y, at, at + 64); at += 64; }
            rx.notifySamplesLost();
            expect(rx.stats().air_attempts == 1 && rx.stats().air_dropped == 1, "plan %zu, a gap: %s", plan, line(rx, h).c_str());
            at += 5 * st.sym() + 3;
            while (rx.state() != CarrierRxState::Locked && at < y.size() / 2) { feed(rx, h, y, at, at + 64); at += 64; }
            const size_t locked = h.packets;
            rx.dropLock();
            h.counter = -1;
            feed(rx, h, y, at, y.size());
            expect(rx.stats().air_locks == 2 && h.packets > locked + 3, "plan %zu, two locks: %s", plan, line(rx, h).c_str());
            clean("two locks", h, rx);
        }
        {   // A place that is wrong: half a frame off no lock is made, or it does not last.
            const ComplexBuf y = heard(st.x, cfg.ofdm, Channel::Still, 0.0, st.noise(4.0), rng);
            CarrierRx rx(cfg);
            rx.setTrackingForTest(bare());
            rx.setPlaceForTest(2 * st.sym() + st.frame(), 0.0, st.sig->word(), 12);
            Heard h;
            for (size_t at = 0; at < y.size(); at += 2048) { rx.process(y.data() + at, std::min<size_t>(2048, y.size() - at)); h.counter = -1; h.take(rx); }
            expect(rx.state() == CarrierRxState::Locked && rx.stats().air_locks == 1 && h.packets > 5, "plan %zu, a wrong place: %s", plan, line(rx, h).c_str());
            clean("wrong place", h, rx);
        }
    }
}

void nothingCase(size_t plan, bool foreign, double seconds) {
    // For each plan one of another whose symbols are like its own.
    static const size_t other[kPlans] = {2, 0, 3, 2, 5, 6, 5, 8, 7, 10, 9};
    const CarrierLinkConfig cfg = configOf(ofdmOf(plan), true);
    CarrierRx rx(cfg);
    const size_t part = 1u << 19, total = static_cast<size_t>(seconds * cfg.ofdm.sample_rate);
    std::mt19937_64 rng(900 + plan);
    std::unique_ptr<airtest::Signal> sig;
    double noise = 1.0;
    airtest::SignalConfig sc;
    if (foreign) {
        sc.ofdm = ofdmOf(other[plan]); sc.mode = kMode; sc.fill_bytes = 16384;
        sig = std::make_unique<airtest::Signal>(sc);
        noise = 0.05 * noiseAt0dB(sc);
    }
    Heard h;
    ComplexBuf x;
    for (size_t done = 0; done < total;) {
        x.clear();
        if (foreign) while (x.size() < part) sig->appendFrames(4, x);
        else x.resize(part);
        const ComplexBuf y = heard(x, cfg.ofdm, Channel::Still, 0.0, noise, rng);
        feed(rx, h, y, 0, y.size(), 8192);
        done += y.size();
    }
    std::printf("  plan %zu (%s), %s, %.0f s: %s\n", plan, kNames[plan], foreign ? kNames[other[plan]] : "noise", seconds, line(rx, h).c_str());
    expect(rx.stats().acquisitions == 0 && h.packets == 0, "a lock on nothing");
    sums("nothing", rx);
}

/// A signal that aligns and has no word: this plan's pilots, the word another
/// one in every symbol.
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

/// Each failure at the place of such a signal is followed by a longer rest.
void restCase(size_t plan) {
    const CarrierLinkConfig cfg = configOf(ofdmOf(plan), true);
    const double fs = cfg.ofdm.sample_rate, seconds = 40.0;
    std::mt19937_64 rng(4);
    const ComplexBuf x = wordless(cfg, static_cast<size_t>(seconds * fs), rng);
    const ComplexBuf y = heard(x, cfg.ofdm, Channel::Still, 1.3 * spacing(cfg.ofdm), 1e-3, rng);
    CarrierRx rx(cfg);
    rx.setTrackingForTest(bare());
    Heard h;
    std::vector<double> began;
    for (size_t at = 0; at < y.size(); at += 960) {
        feed(rx, h, y, at, std::min(at + 960, y.size()));
        if (rx.stats().air_attempts > began.size()) began.push_back(static_cast<double>(at) / fs);
    }
    std::printf("  plan %zu (%s): %s\n    attempts at", plan, kNames[plan], line(rx, h).c_str());
    for (const double t : began) std::printf(" %.2f", t);
    std::printf(" s\n");
    expect(rx.stats().acquisitions == 0 && rx.stats().air_failed[1] == began.size() && rx.stats().air_refused_places > 0, "it was not refused for its word");
    expect(began.size() == 4, "%zu attempts", began.size());
    for (size_t i = 1; i < began.size(); ++i)
        expect(began[i] - began[i - 1] >= 4.0 * std::pow(2.0, static_cast<double>(i - 1)), "attempt %zu came %.2f s after the one before", i, began[i] - began[i - 1]);
    sums("rest", rx);
    // A gap forgets it.
    rx.notifySamplesLost();
    feed(rx, h, y, 0, static_cast<size_t>(1.5 * fs));
    expect(rx.stats().air_attempts == began.size() + 1, "the place is still known after a gap");
}

/// How the locks of some runs came about.
/// When a gain ahead of the receiver stands still: from the alignment on, for an
/// attempt without a word no longer than the frames it has for one, and then for
/// as long not again; for an attempt that locks without a break into the lock.
void gainCase(size_t plan) {
    const CarrierLinkConfig cfg = configOf(ofdmOf(plan), true);
    const double fs = cfg.ofdm.sample_rate;
    const size_t frame = carrierFrameSamples(cfg), part = 64;
    std::mt19937_64 rng(5);
    // Without a word, at one carrier offset, and on another as soon as the
    // attempt there has failed.
    ComplexBuf x = wordless(cfg, static_cast<size_t>(6.0 * fs) + 40 * frame, rng);
    const ComplexBuf y1 = heard(x, cfg.ofdm, Channel::Still, 1.3 * spacing(cfg.ofdm), 1e-3, rng);
    const ComplexBuf y2 = heard(x, cfg.ofdm, Channel::Still, 7.3 * spacing(cfg.ofdm), 1e-3, rng);
    CarrierRx rx(cfg);
    rx.setTrackingForTest(bare());
    Heard h;
    struct Turn { size_t opened = 0, held = 0, freed = 0, ended = 0; };
    std::vector<Turn> turns;
    bool before = false, word = false, stray = false;
    for (size_t at = 0; at + part <= y1.size(); at += part) {
        const bool second = !turns.empty() && turns[0].ended > 0;
        const ComplexBuf& y = second ? y2 : y1;
        const uint64_t attempts = rx.stats().air_attempts, failed = rx.stats().air_failed[1];
        feed(rx, h, y, at, at + part, part);
        const size_t now = at + part;
        const bool hold = rx.gainShouldHold();
        word = word || rx.state() != CarrierRxState::Searching;
        if (rx.stats().air_attempts > attempts) turns.push_back({now, 0, 0, 0});
        if (turns.empty()) { stray = stray || hold; continue; }
        Turn& t = turns.back();
        if (hold && !before) { if (t.held == 0) t.held = now; else stray = true; }
        if (!hold && before) t.freed = now;
        if (rx.stats().air_failed[1] > failed) t.ended = now;
        before = hold;
        if (turns.size() == 2 && t.ended > 0) break;
    }
    const auto ms = [&](size_t n) { return 1000.0 * static_cast<double>(n) / fs; };
    for (const Turn& t : turns)
        std::printf("  plan %zu (%s): opened at %.0f ms, held from %.0f to %.0f ms, ended at %.0f ms (a frame is %.0f ms)\n", plan, kNames[plan],
                    ms(t.opened), ms(t.held), ms(t.freed), ms(t.ended), ms(frame));
    expect(turns.size() == 2 && !word && !stray, "%zu attempts, a word %d, held without one %d", turns.size(), word, stray);
    if (turns.size() != 2) return;
    const Turn &a = turns[0], &b = turns[1];
    expect(a.held == a.opened, "the gain is held from the alignment on");
    // The attempt reads the stream both as with every preamble and as without
    // any, and a phase of the first kind leaves out the places for one, so its 8
    // frames for a word last that much longer.
    const size_t places = (kAirWordDeadlineFrames + cfg.air.preamble_every_frames - 1) / cfg.air.preamble_every_frames;
    const size_t left_out = places * (cfg.air.preamble_long_syms + kAirPreambleShortSymbols) * cfg.ofdm.symbolLength();
    expect(a.freed == a.ended && a.freed > a.held + 7 * frame && a.freed <= a.held + 9 * frame + left_out, "and free after %.1f frames",
           static_cast<double>(a.freed - a.held) / static_cast<double>(frame));
    // The second one is found within the rest or in the next cycle of looks,
    // after it. It may also end before the rest does.
    const size_t rest = a.freed + (a.freed - a.held), due = std::max(b.opened, rest);
    std::printf("    the rest lasts until %.0f ms\n", ms(rest));
    expect(b.held == 0 ? b.ended <= rest + part : b.held + part >= due && b.held <= due + part && b.freed == b.ended,
           "the second one held from %.0f ms on, due at %.0f ms", ms(b.held), ms(due));

    // A stream that is found: one hold, from the alignment through the lock.
    for (const bool preambles : {false, true}) {
        const Stream s(plan, 60, preambles, 5);
        const ComplexBuf y = heard(s.x, cfg.ofdm, Channel::Still, 2.4 * spacing(cfg.ofdm), s.noise(6.0), rng);
        CarrierRx r(cfg);
        if (!preambles) r.setTrackingForTest(bare());
        Heard g;
        size_t opened = 0, held = 0, locked = 0, frees = 0;
        before = false;
        for (size_t at = s.frame() / 3; at + part <= y.size() && r.stats().frames < 12; at += part) {
            feed(r, g, y, at, at + part, part);
            const bool hold = r.gainShouldHold();
            const CarrierRxState state = r.state();
            if (opened == 0 && (r.stats().air_attempts > 0 || state != CarrierRxState::Searching)) opened = at;
            if (hold && held == 0) held = at;
            if (locked == 0 && state == CarrierRxState::Locked) locked = at;
            frees += before && !hold;
            before = hold;
        }
        std::printf("    %s preambles: opened at %.0f ms, held from %.0f ms, locked at %.0f ms\n", preambles ? "with" : "without", ms(opened), ms(held), ms(locked));
        expect(locked > 0 && opened > 0 && held == opened && frees == 0, "%zu breaks in the hold", frees);
    }
}

struct Routes {
    size_t runs = 0, preamble = 0, at_preamble = 0, pilots = 0, undone = 0, failed_beside = 0, dropped = 0;
    void add(const CarrierRx& rx) {
        const CarrierRxStats& s = rx.stats();
        const CarrierRx::SearchStatsForTest w = rx.searchStatsForTest();
        ++runs;
        preamble += s.acquisitions - s.air_locks;
        at_preamble += w.at_preamble;
        pilots += s.air_locks - w.at_preamble;
        undone += w.undone;
        for (const uint64_t f : s.acq_failed) failed_beside += f;
        dropped += s.air_dropped;
        expect(w.disagreed == 0, "two attempts at one signal named different counters");
        // Of the attempts by a preamble each has failed, locked, or been given up.
        uint64_t ended = s.acquisitions - s.air_locks + w.at_preamble + w.undone;
        for (const uint64_t f : s.acq_failed) ended += f;
        expect(s.acq_attempts == ended, "%llu attempts by a preamble, %llu ended", static_cast<ull>(s.acq_attempts), static_cast<ull>(ended));
    }
    void print(const char* what) const {
        std::printf("  %-34s %3zu runs: locks by the preamble %zu, at it with what the pilots gave %zu, from the pilots %zu | by a preamble: failed %zu, given up %zu | dropped %zu\n",
                    what, runs, preamble, at_preamble, pilots, failed_beside, undone, dropped);
    }
};

/// The same samples in calls of other lengths give the same locks and packets.
void sameInOtherCalls(const char* what, const CarrierLinkConfig& cfg, bool no_preambles, bool payload, const ComplexBuf& y, const CarrierRx& rx, const Heard& h) {
    for (const size_t part : {size_t{97}, y.size()}) {
        CarrierRx other(cfg);
        if (no_preambles) other.setTrackingForTest(bare());
        other.setPayloadConfirmForTest(payload);
        Heard g;
        feed(other, g, y, 0, y.size(), part);
        expect(g.packets == h.packets && g.last == h.last && g.frames == h.frames && line(other, g) == line(rx, h) && other.acquisition().at_confirmed == rx.acquisition().at_confirmed,
               "%s, calls of %zu:\n    %s\n    %s", what, part, line(rx, h).c_str(), line(other, g).c_str());
    }
}

void raceCase(size_t plan) {
    const OFDMParams p = ofdmOf(plan);
    const CarrierLinkConfig cfg = configOf(p, true);
    const double sc = spacing(p);
    const Stream with(plan, 74, true), without(plan, 74, false);
    const size_t Ls = with.sym(), F = with.frame();
    std::mt19937_64 rng(300 + plan);
    const auto listen = [&](const char* what, const ComplexBuf& y, bool no_preambles, bool payload, double at, size_t least, Routes& r, bool again) {
        CarrierRx rx(cfg);
        if (no_preambles) rx.setTrackingForTest(bare());
        rx.setPayloadConfirmForTest(payload);
        const size_t capacity = rx.bufferCapacity();
        Heard h;
        feed(rx, h, y, 0, y.size());
        expect(rx.state() == CarrierRxState::Locked && rx.stats().acquisitions == 1 && rx.stats().locks_lost == 0 && h.packets >= least, "%s: %s", what, line(rx, h).c_str());
        expect(std::fabs(static_cast<double>(rx.cfoHz()) - at * sc) < 0.05 * sc, "%s: the lock is at %.2f subcarriers, not %.2f", what, static_cast<double>(rx.cfoHz()) / sc, at);
        expect(rx.bufferCapacity() == capacity, "%s: the buffer grew", what);
        clean(what, h, rx);
        r.add(rx);
        if (again) sameInOtherCalls(what, cfg, no_preambles, payload, y, rx, h);
        return h;
    };

    // One signal, joined by chance.
    for (const bool payload : {true, false}) {
        Routes r;
        for (size_t i = 0; i < 24; ++i) {
            const size_t at = std::uniform_int_distribution<size_t>(0, 34 * F)(rng);
            const double off = std::uniform_real_distribution<double>(-10.0, 10.0)(rng);
            ComplexBuf x = with.from(at);
            x.resize(std::min(x.size(), 36 * F));
            const ComplexBuf y = heard(x, p, Channel::Still, off * sc, with.noise(3.0), rng);
            const Heard h = listen("one signal", y, false, payload, off, 4, r, i % 6 == 0);
            expect(h.missing == 0 && h.failed == 0, "one signal, run %zu: %zu packets missing, %zu codewords failed", i, h.missing, h.failed);
        }
        r.print(payload ? "one signal" : "one signal, pilots alone confirm");
        expect(r.preamble > 0 || !payload, "none was locked by the preamble");
        expect(payload || r.at_preamble > 0, "none was locked at the preamble with the word of the pilots");
    }
    // A stream without preambles, and a preamble 6 subcarriers from it.
    {
        Routes r;
        for (size_t i = 0; i < 12; ++i) {
            ComplexBuf y = heard(without.from(i * 5 * Ls + 31 * i), p, Channel::Still, 2.3 * sc, without.noise(4.0), rng);
            y.resize(40 * F);
            ComplexBuf pre = with.sig->preamble();
            rotateCarrier(pre, -3.7 * sc, p.sample_rate);
            const size_t at = Ls + i * std::max(6 * Ls, F / 4) + 17 * i;
            for (size_t k = 0; k < pre.size(); ++k) y[at + k] = 2.f * pre[k];
            listen("a preamble beside", y, true, true, 2.3, 4, r, i % 4 == 0);
        }
        r.print("a preamble of another signal");
        expect(r.pilots == r.runs, "the preamble of another signal was in the way");
        // On SSB such an attempt ends soon, at the next preamble that is not there.
        expect(plan == 1 || r.undone > 0, "no attempt by a preamble was given up");
    }
    // One without preambles ends, and one with preambles begins 6 subcarriers from it.
    {
        Routes r;
        for (size_t i = 0; i < 12; ++i) {
            // Never so long that a codeword of the first one decodes.
            const size_t end = (4 + (plan < 7 ? 2 : 1) * i) * Ls + 13 * i;
            ComplexBuf a(without.x.begin(), without.x.begin() + static_cast<std::ptrdiff_t>(end)), b(with.x.begin(), with.x.begin() + static_cast<std::ptrdiff_t>(34 * F));
            rotateCarrier(a, 4.1 * sc, p.sample_rate);
            rotateCarrier(b, -1.9 * sc, p.sample_rate);
            a.insert(a.end(), b.begin(), b.end());
            listen("another signal follows", heard(a, p, Channel::Still, 0.0, with.noise(6.0), rng), false, true, -1.9, 4, r, i % 4 == 0);
        }
        r.print("another signal follows");
        expect(r.dropped > 0, "no attempt was dropped for the preamble's lock");
    }
    // The same behind one without a word: its attempt fails while the preamble's goes on.
    {
        Routes r;
        size_t beside = 0;
        for (size_t i = 0; i < 4; ++i) {
            ComplexBuf a = wordless(cfg, 7 * F + i * Ls + 5, rng), b(with.x.begin(), with.x.begin() + static_cast<std::ptrdiff_t>(34 * F));
            rotateCarrier(a, 4.1 * sc, p.sample_rate);
            rotateCarrier(b, -1.9 * sc, p.sample_rate);
            a.insert(a.end(), b.begin(), b.end());
            const ComplexBuf y = heard(a, p, Channel::Still, 0.0, with.noise(9.0), rng);
            listen("behind one without a word", y, false, true, -1.9, 4, r, i == 0);
            CarrierRx rx(cfg);
            for (size_t at = 0; at < y.size() && rx.stats().acquisitions == 0; at += 64) {
                const uint64_t failed = rx.stats().air_failed[1];
                rx.process(y.data() + at, std::min<size_t>(64, y.size() - at));
                beside += rx.stats().air_failed[1] > failed && rx.stats().acq_attempts == 1;
            }
        }
        r.print("behind one without a word");
        expect(beside > 0, "no attempt failed beside the preamble's");
    }
}

/// Joins of a stream without preambles in the plan's own mode and in the lowest:
/// what a decoded codeword changes.
void payloadCase(size_t plan) {
    std::mt19937_64 rng(700 + plan);
    for (const uint8_t mode : {kMode, ownMode(plan)}) {
        const Stream st(plan, plan < 7 ? 60 : 40, false, 21, 0.0, mode);
        const CarrierLinkConfig cfg = configOf(st.sc.ofdm, true, mode);
        double first[2] = {0.0, 0.0}, confirmed[2] = {0.0, 0.0};
        size_t by_payload = 0, tried = 0;
        const size_t runs = plan < 7 ? 6 : 3;
        for (size_t i = 0; i < runs; ++i) {
            const size_t at = std::uniform_int_distribution<size_t>(0, 3 * st.frame())(rng);
            const double off = std::uniform_real_distribution<double>(-10.0, 10.0)(rng) * spacing(cfg.ofdm);
            const ComplexBuf y = heard(st.from(at), cfg.ofdm, Channel::Still, off, st.noise(4.0), rng);
            for (const bool payload : {false, true}) {
                CarrierRx rx(cfg);
                rx.setTrackingForTest(bare());
                rx.setPayloadConfirmForTest(payload);
                Heard h;
                feed(rx, h, y, 0, y.size(), 480);
                const CarrierRxStats& s = rx.stats();
                expect(s.air_locks == 1 && s.locks_lost == 0 && h.missing == 0 && h.failed == 0 && h.packets > 3, "mode %u, run %zu, payload %d: %s", mode, i, payload, line(rx, h).c_str());
                expect(rx.acquisition().by_payload == (s.air_by_payload == 1) && (payload || s.air_by_payload == 0), "mode %u, run %zu: who confirmed is not told", mode, i);
                clean("payload", h, rx);
                first[payload] += static_cast<double>(h.first_at) / cfg.ofdm.sample_rate / static_cast<double>(runs);
                confirmed[payload] += static_cast<double>(rx.acquisition().at_confirmed) / cfg.ofdm.sample_rate / static_cast<double>(runs);
                by_payload += s.air_by_payload;
                if (payload && i < 2) sameInOtherCalls("payload", cfg, true, true, y, rx, h);
            }
            // Under a wrong counter nothing decodes, and the second reads make the lock.
            for (const uint32_t wrong : {1u, 8u, 32u, 63u}) {
                CarrierRx rx(cfg);
                rx.setTrackingForTest(bare());
                rx.setPayloadConfirmForTest(true, wrong);
                Heard h;
                feed(rx, h, y, 0, y.size(), 4096);
                expect(rx.stats().air_locks == 1 && rx.stats().air_by_payload == 0 && h.missing == 0 && h.packets > 3, "mode %u, counter %u off: %s", mode, wrong, line(rx, h).c_str());
                clean("a wrong counter", h, rx);
                tried += rx.stats().trial_frames;
            }
        }
        std::printf("  plan %zu (%s), mode %u: confirmed after %.3f s by the second reads, %.3f s with the decode (%zu of %zu by it); first packet %.3f, %.3f s; %zu frames tried under a wrong counter\n",
                    plan, kNames[plan], mode, confirmed[0], confirmed[1], by_payload, runs, first[0], first[1], tried);
        expect(confirmed[1] <= confirmed[0] && first[1] <= first[0], "the decode makes it later");
        expect(by_payload > 0, "no codeword confirmed");
    }
}

/// Frames of a layered mode, noiseless, both layers full of packets: ids from 0
/// in the strong one, from kWeakIds in the weak one. A bit of the strong layer is
/// the sign of a cell's part and one of the weak layer its size, so either can be
/// made random with the other left as it was.
constexpr uint32_t kWeakIds = 1u << 24;
struct LayeredStream {
    enum Spoil : unsigned { None = 0, Strong = 1, Weak = 2, Both = 3 };
    airtest::SignalConfig sc;
    ComplexBuf x;
    double noise0 = 0.0;
    size_t frame = 0;   ///< samples
    LayeredStream(size_t plan, size_t frames, bool preambles, uint64_t first, uint8_t mode, unsigned spoil) {
        sc.ofdm = ofdmOf(plan); sc.mode = mode; sc.preambles = preambles; sc.first_frame = first;
        const CarrierLinkConfig cfg = configOf(sc.ofdm, false, mode);
        sc.preamble_long_syms = cfg.air.preamble_long_syms;
        noise0 = noiseAt0dB(sc);
        AirStreamConfig ec;
        ec.plan = airPlanFromOfdm(sc.ofdm);
        ec.mode = mode;
        ec.P_pre = airtest::Signal(sc).P_pre();
        AirLayeredEncoder enc(ec);
        if (!enc.ok() || !enc.start(first / kAirSuperframeFrames, static_cast<uint32_t>(first % kAirSuperframeFrames)))
            throw std::runtime_error("the layered encoder refused: " + enc.reason());
        LinkPacketizer tx[2];
        uint32_t next[2] = {0, kWeakIds};
        std::mt19937_64 rng(3 + spoil);
        const LayerLevels level = layerLevels(linkMode(mode)->hierarchy);
        sc.cells = [&](uint64_t A, ComplexBuf& cells) {
            for (size_t l = 0; l < 2; ++l)
                while (tx[l].queuedBytes() < 16384) {
                    const LinkPacket p = airtest::testPacket(next[l]++);
                    tx[l].push(p.stream, p.data.data(), p.data.size());
                }
            if (!enc.emitFrame(A / kAirSuperframeFrames, static_cast<uint32_t>(A % kAirSuperframeFrames), tx[0], tx[1], cells.data()))
                throw std::runtime_error("the layered encoder refused a frame");
            const auto part = [&](float v) {
                const uint64_t r = rng();
                if ((spoil & Weak) && (r & 1)) v = std::copysign(level.outer + level.inner - std::fabs(v), v);
                return (spoil & Strong) && (r & 2) ? -v : v;
            };
            for (ComplexSample& c : cells) {
                const float re = part(c.real()), im = part(c.imag());
                c = ComplexSample(re, im);
            }
        };
        airtest::Signal sig(sc);
        sig.appendFrames(frames, x);
        frame = sig.symbols() * sig.symbolSamples();
        sc.cells = nullptr;   // it reads what ends here
    }
};

/// Packets and codewords of each layer.
struct HeardLayers {
    size_t packets[2] = {0, 0}, decoded[2] = {0, 0}, failed[2] = {0, 0}, wrong = 0, order = 0;
    uint32_t next[2] = {0, 0};
    void take(CarrierRx& rx) {
        for (const CarrierRxFrame& f : rx.takeFrames()) {
            decoded[0] += f.stream.decoded; failed[0] += f.stream.failed;
            decoded[1] += f.weak.decoded; failed[1] += f.weak.failed;
        }
        LinkPacket p;
        while (rx.pop(p)) {
            const uint32_t id = airtest::testPacketId(p);
            const size_t l = p.layer;
            if (l > 1 || (id >= kWeakIds) != (l == 1) || airtest::testPacket(id).data != p.data) { ++wrong; continue; }
            if (packets[l] > 0 && id != next[l]) ++order;
            next[l] = id + 1;
            ++packets[l];
        }
    }
};

/// In a layered mode a container of either layer confirms, for the attempt a
/// preamble has opened and for that of the search. With both spoiled, under a
/// wrong counter, or under the word of another mode with the same weak code none
/// does, and the second reads make the lock as before.
void layersCase(size_t plan) {
    std::mt19937_64 rng(900 + plan);
    // Two codes, and the same code in both layers; each with the modes of the
    // same weak code that it is decoded as.
    struct Case { uint8_t mode, as[3]; };
    const Case cases[2] = {{56, {57, 54, 55}}, {61, {60, 62, 63}}};
    const char* const spoiled[4] = {"none", "the strong one", "the weak one", "both"};
    const size_t runs = 2, frames = 40;
    for (const auto& [mode, as_modes] : cases) {
        for (const bool by_preamble : {true, false}) {
            for (unsigned spoil = 0; spoil < 4; ++spoil) {
                const LayeredStream st(plan, frames, by_preamble, 21, mode, spoil);
                const CarrierLinkConfig cfg = configOf(st.sc.ofdm, !by_preamble, mode);
                const double noise = st.noise0 * std::pow(10.0, -0.1 * (static_cast<double>(linkModeLpLossPointDb(mode)) + 3.0));
                double confirmed[2] = {0.0, 0.0};
                size_t tried = 0;
                for (size_t i = 0; i < runs; ++i) {
                    const size_t at = std::uniform_int_distribution<size_t>(0, 3 * st.frame)(rng);
                    const double off = std::uniform_real_distribution<double>(-1.0, 1.0)(rng) * spacing(cfg.ofdm);
                    const ComplexBuf y = heard(ComplexBuf(st.x.begin() + static_cast<std::ptrdiff_t>(at), st.x.end()), cfg.ofdm, Channel::Still, off, noise, rng);
                    const auto run = [&, m = mode](bool payload, uint32_t counter_off, int as = -1) {
                        CarrierRx rx(cfg);
                        if (!by_preamble) rx.setTrackingForTest(bare());
                        rx.setPayloadConfirmForTest(payload, counter_off, as);
                        HeardLayers h;
                        for (size_t k = 0; k < y.size(); k += 480) {
                            rx.process(y.data() + k, std::min<size_t>(480, y.size() - k));
                            h.take(rx);
                        }
                        const CarrierRxStats& s = rx.stats();
                        const bool by = rx.acquisition().by_payload;
                        const bool may = payload && counter_off == 0 && as < 0 && spoil != LayeredStream::Both;
                        expect(s.acquisitions == 1 && s.locks_lost == 0 && s.air_locks == (by_preamble ? 0u : 1u), "mode %u, spoiled: %s, run %zu, counter %u off, as %d: %llu locks, %llu lost, %llu of the search",
                               m, spoiled[spoil], i, counter_off, as, static_cast<ull>(s.acquisitions), static_cast<ull>(s.locks_lost), static_cast<ull>(s.air_locks));
                        expect(by == may, "mode %u, spoiled: %s, run %zu, counter %u off, as %d, payload %d: confirmed by a container %d", m, spoiled[spoil], i, counter_off, as, payload, by);
                        expect(h.wrong == 0 && h.order == 0, "mode %u, spoiled: %s: %zu packets wrong, %zu out of order", m, spoiled[spoil], h.wrong, h.order);
                        for (unsigned l = 0; l < 2; ++l) {
                            const bool bad = (spoil >> l) & 1u;
                            expect(bad ? h.decoded[l] == 0 && h.packets[l] == 0 && h.failed[l] > 0 : h.failed[l] == 0 && h.packets[l] > 3,
                                   "mode %u, spoiled: %s, layer %u: %zu codewords, %zu failed, %zu packets", m, spoiled[spoil], l, h.decoded[l], h.failed[l], h.packets[l]);
                        }
                        if (counter_off || as >= 0) tried += s.trial_frames;
                        return static_cast<double>(rx.acquisition().at_confirmed) / cfg.ofdm.sample_rate;
                    };
                    for (const bool payload : {false, true}) confirmed[payload] += run(payload, 0) / static_cast<double>(runs);
                    if (spoil == LayeredStream::Weak || spoil == LayeredStream::Both) continue;
                    for (const uint32_t wrong : {1u, 8u, 32u, 63u}) run(true, wrong);
                    for (const uint8_t as : as_modes)
                        if (carrierModeProblem(cfg, as).empty()) run(true, 0, as);
                }
                std::printf("  %s, mode %u, %s, spoiled: %-14s  confirmed after %.3f s by the second reads, %.3f s with the decode; %zu frames tried under a wrong counter or word\n",
                            kNames[plan], mode, by_preamble ? "by a preamble" : "by the search", spoiled[spoil], confirmed[0], confirmed[1], tried);
                std::fflush(stdout);
                expect(confirmed[1] <= confirmed[0], "the decode makes it later");
            }
        }
    }
}

/// A phase that dies while its frames are decoded: a signal of another mode
/// whose cells are random, so that word and counter are read and no codeword
/// decodes, ends before the counter is read again. Its attempt fails, and the
/// one at the signal that follows decodes from its own first frame.
void diesCase(size_t plan) {
    std::mt19937_64 rng(1100 + plan);
    for (const size_t frames : {3u, 4u}) {
        airtest::SignalConfig a;
        a.ofdm = ofdmOf(plan); a.mode = 49; a.preambles = false; a.first_frame = 21;
        a.preamble_long_syms = configOf(a.ofdm, false).air.preamble_long_syms;
        a.cells = [&](uint64_t, ComplexBuf& cells) {
            const float v = std::sqrt(0.5f);
            for (ComplexSample& c : cells) {
                const uint64_t r = rng();
                c = ComplexSample((r & 1) ? v : -v, (r & 2) ? v : -v);
            }
        };
        ComplexBuf x;
        airtest::Signal(a).appendFrames(frames, x);
        const Stream then(plan, 40, false, 7);
        x.resize(x.size() + 22 * then.frame());   // the attempt runs 20 frames at most
        const size_t second = x.size();
        x.insert(x.end(), then.x.begin(), then.x.end());
        const CarrierLinkConfig cfg = configOf(a.ofdm, true);
        const size_t at = std::uniform_int_distribution<size_t>(0, then.sym())(rng);
        const ComplexBuf y = heard(ComplexBuf(x.begin() + static_cast<std::ptrdiff_t>(at), x.end()), cfg.ofdm, Channel::Still, 0.3 * spacing(cfg.ofdm), then.noise(4.0), rng);
        CarrierRx rx(cfg);
        rx.setTrackingForTest(bare());
        Heard h;
        uint64_t tried = 0, failed = 0;   // before the second signal
        for (size_t k = 0; k < y.size(); k += 480) {
            rx.process(y.data() + k, std::min<size_t>(480, y.size() - k));
            if (k + 480 <= second - at) {
                tried = rx.stats().trial_frames;
                failed = 0;
                for (const uint64_t f : rx.stats().air_failed) failed += f;
            }
            h.take(rx);
        }
        std::printf("  %s, %zu frames and then none: %llu frames tried, %llu attempts failed | %s\n", kNames[plan], frames, static_cast<ull>(tried), static_cast<ull>(failed), line(rx, h).c_str());
        const CarrierRxStats& s = rx.stats();
        expect(tried > 0 && failed > 0, "no attempt failed while its frames were decoded");
        expect(s.air_locks == 1 && s.air_by_payload == 1 && s.locks_lost == 0 && rx.lastMode().mode == kMode && h.missing == 0 && h.failed == 0 && h.packets > 3,
               "after %zu frames: mode %u, %s", frames, rx.lastMode().mode, line(rx, h).c_str());
        expect(rx.acquisition().at_confirmed > second - at, "confirmed before the second signal");
        clean("dies", h, rx);
        sameInOtherCalls("dies", cfg, true, true, y, rx, h);
    }
}

/// Time to the first packet, joined at a place by chance.
/// A steady tone somewhere in the band, `db` over the noise in the whole band,
/// added to `y`; `noise` is the variance on a sample.
void addTone(ComplexBuf& y, const OFDMParams& p, double db, double noise, std::mt19937_64& rng) {
    const SubcarrierAllocation alloc = computeAllocation(p);
    int edge = 1;
    for (const size_t bin : alloc.pilot_indices) {
        const int k = static_cast<int>(bin) < static_cast<int>(p.fft_size / 2) ? static_cast<int>(bin) : static_cast<int>(bin) - static_cast<int>(p.fft_size);
        edge = std::max(edge, std::abs(k));
    }
    const double band = 2.0 * edge / static_cast<double>(p.fft_size);
    const double a = std::sqrt(noise * band * std::pow(10.0, 0.1 * db));
    const double turn = std::uniform_real_distribution<double>(-0.45, 0.45)(rng) * band, start = std::uniform_real_distribution<double>(0.0, 1.0)(rng);
    for (size_t i = 0; i < y.size(); ++i)
        y[i] += ComplexSample(std::polar(a, 6.283185307179586 * std::fmod(start + turn * static_cast<double>(i), 1.0)));
}

/// Beside a tone that hides both the prefix and the pilots without a filter.
void besideCase(size_t plan) {
    const size_t frames = 60, runs = 6;
    for (const bool preambles : {false, true}) {
        const Stream st(plan, frames, preambles, 11);
        CarrierRx rx(configOf(st.sc.ofdm, true));
        if (!preambles) rx.setTrackingForTest(bare());
        std::mt19937_64 rng(900 + plan);
        size_t locked = 0;
        for (size_t i = 0; i < runs; ++i) {
            const size_t at = std::uniform_int_distribution<size_t>(0, 3 * st.frame())(rng);
            const double off = std::uniform_real_distribution<double>(-10.0, 10.0)(rng) * spacing(st.sc.ofdm), noise = st.noise(6.0);
            ComplexBuf y = heard(st.from(at), st.sc.ofdm, Channel::Still, off, noise, rng);
            addTone(y, st.sc.ofdm, 15.0, noise, rng);
            rx.reset();
            Heard h;
            feed(rx, h, y, 0, y.size());
            const bool good = rx.state() == CarrierRxState::Locked && rx.stats().locks_lost == 0 && h.packets > 0;
            locked += good;
            if (!good) std::printf("  run %zu: %s\n", i, line(rx, h).c_str());
            clean("beside", h, rx);
        }
        std::printf("  plan %zu (%s), %s: %zu of %zu locked and heard beside the tone\n", plan, kNames[plan], preambles ? "preambles" : "no preambles", locked, runs);
        expect(locked == runs, "a listener beside a tone finds nothing");
    }
}

/// The tone stands right on a pilot, where it leaves nothing on the cells beside
/// it that would tell of it: there from the start, and coming on in a lock. One
/// that comes on costs three to seven frames in one case of ten, and in 1 or 2 of
/// a thousand reception is gone for some eleven seconds (6 of 5,900 on plan 8):
/// one such run is let pass.
void onPilotCase(size_t plan) {
    const size_t frames = 60, runs = 6;
    for (const bool preambles : {false, true}) for (const bool late : {false, true}) {
        const Stream st(plan, frames, preambles, 11);
        const SubcarrierAllocation alloc = computeAllocation(st.sc.ofdm);
        const double N = static_cast<double>(st.sc.ofdm.fft_size);
        CarrierRx rx(configOf(st.sc.ofdm, true));
        if (!preambles) rx.setTrackingForTest(bare());
        std::mt19937_64 rng(1700 + plan);
        size_t good = 0;
        for (size_t i = 0; i < runs; ++i) {
            const size_t at = std::uniform_int_distribution<size_t>(0, 3 * st.frame())(rng);
            const double off = std::uniform_real_distribution<double>(-10.0, 10.0)(rng) * spacing(st.sc.ofdm), noise = st.noise(6.0);
            ComplexBuf y = heard(st.from(at), st.sc.ofdm, Channel::Still, off, noise, rng);
            const size_t bin = alloc.pilot_indices[std::uniform_int_distribution<size_t>(0, alloc.pilot_indices.size() - 1)(rng)];
            const double place = (static_cast<double>(bin) - (bin < st.sc.ofdm.fft_size / 2 ? 0.0 : N)) + std::uniform_real_distribution<double>(-0.05, 0.05)(rng);
            const double turn = (place * spacing(st.sc.ofdm) + off) / st.sc.ofdm.sample_rate, a = std::sqrt(noise * std::pow(10.0, 1.5) * 0.4);
            const size_t from = late ? y.size() / 2 : 0;
            for (size_t k = from; k < y.size(); ++k) y[k] += ComplexSample(std::polar(a, 6.283185307179586 * std::fmod(turn * static_cast<double>(k), 1.0)));
            rx.reset();
            Heard h;
            feed(rx, h, y, 0, from);
            const size_t before = h.decoded, lost = h.failed;
            feed(rx, h, y, from, y.size());
            // The step itself costs the codewords it falls into, and now and then a new start.
            const bool ok = rx.state() == CarrierRxState::Locked && rx.stats().locks_lost == 0 && h.decoded - before >= 10 && h.decoded - before >= 3 * (h.failed - lost);
            good += ok;
            if (!ok) std::printf("  run %zu, tone at carrier %.3f: %zu decoded and %zu failed beside it, %s\n", i, place, h.decoded - before, h.failed - lost, line(rx, h).c_str());
            clean("on a pilot", h, rx);
        }
        std::printf("  plan %zu (%s), %s, the tone %s: %zu of %zu heard\n", plan, kNames[plan], preambles ? "preambles" : "no preambles", late ? "comes on" : "is there", good, runs);
        expect(good + (late ? 1 : 0) >= runs, "a tone right on a pilot silences the listener");
    }
}

/// The first timing an attempt gets is that of a path 6 dB stronger, N / 4
/// samples off, which is gone soon after. Pilots on every eighth carrier cannot
/// tell the two places apart; at the wrong one nothing decodes. A later look
/// moves the attempt. Where the path stays so long that the lock is made first,
/// the look at the lock's own place does, 10 s after: it reads the same word and
/// counter there, and on a weak signal it has them before the search beside it
/// has found the true place.
void imageCase(size_t plan) {
    const OFDMParams p = ofdmOf(plan);
    const CarrierLinkConfig cfg = configOf(p, true);
    const double fs = p.sample_rate, symbol = static_cast<double>(p.symbolLength()) / fs;
    const size_t D = p.fft_size / 4;
    const Stream st(plan, 4 + static_cast<size_t>(14.5 / (symbol * static_cast<double>(cfg.air.pilots->symbols))), false, 11);
    CarrierRx rx(cfg);
    // The first packet after so many seconds, -1: none in `seconds`.
    const auto first = [&](const char* what, double symbols, bool later, double over_db, uint64_t seed, double seconds) {
        const size_t gone = static_cast<size_t>(symbols * static_cast<double>(st.sym())), start = 3 * st.sym() + 100;
        std::mt19937_64 rng(seed);
        ComplexBuf x(static_cast<size_t>(seconds * fs));
        for (size_t i = 0; i < x.size(); ++i) {
            x[i] = st.x[start + i];
            if (i < gone) x[i] += 2.f * st.x[later ? start + i - D : start + i + D];
        }
        const ComplexBuf y = heard(x, p, Channel::Still, 0.3 * spacing(p), st.noise(over_db), rng);
        rx.reset();
        Heard h;
        for (size_t at = 0; at < y.size() && h.packets < 3; at += 2048) feed(rx, h, y, at, std::min(at + 2048, y.size()));
        const double t = h.packets > 0 ? static_cast<double>(h.first_at) / fs : -1.0;
        std::printf("  plan %zu, %s, %s path, gone after %.1f symbols: first packet after %.3f s, looks %llu, the same %llu, moves %llu\n", plan, what,
                    later ? "later" : "earlier", symbols, t, static_cast<ull>(rx.stats().looks), static_cast<ull>(rx.stats().looks_same), static_cast<ull>(rx.stats().lock_moves));
        expect(h.wrong == 0 && h.twice == 0, "%s: %zu packets wrong, %zu twice or out of order", what, h.wrong, h.twice);
        sums(what, rx);
        return t;
    };
    for (const bool later : {false, true}) {
        const double t = first("in the attempt", 5.5, later, 6.0, plan, 3.0);
        expect(t >= 0.0 && t < 2.0, "in the attempt: nothing decodes for %.3f s", t);
    }
    const double held = plan == 7 ? 9.5 : 7.5;
    size_t late = 0;
    for (uint64_t seed = 0; seed < 10; ++seed) {
        const double t = first("in a lock", held, seed % 2 != 0, 1.0, 100 + seed, 14.0);
        late += t < 0.0;
    }
    expect(late == 0, "in a lock: nothing decodes for 14 s in %zu of 10 runs", late);
}

void times(size_t plan, size_t runs, int mode_arg, double over, double tone_db) {
    const uint8_t mode = mode_arg < 0 ? ownMode(plan) : static_cast<uint8_t>(mode_arg);
    const size_t frames = plan < 7 ? 90 : 60;
    const Stream with(plan, frames, true, 0, 0.0, mode), without(plan, frames, false, 0, 0.0, mode);
    const double fs = with.sc.ofdm.sample_rate;
    struct Cell { const char* name; const Stream* st; bool search, payload; std::vector<double> t; size_t none = 0, by_air = 0, by_payload = 0, failed = 0; double before = 0.0, with_lock = 0.0; };
    std::vector<Cell> cells = {{"preambles, switch off", &with, false, true, {}}, {"preambles, switch on", &with, true, true, {}},
                               {"none, second reads", &without, true, false, {}}, {"none, switch on", &without, true, true, {}}};
    for (Cell& c : cells) {
        CarrierRx rx(configOf(with.sc.ofdm, c.search, mode));
        if (c.st == &without) rx.setTrackingForTest(bare());
        rx.setPayloadConfirmForTest(c.payload);
        std::mt19937_64 rng(77 + plan);
        for (size_t i = 0; i < runs; ++i) {
            const size_t at = std::uniform_int_distribution<size_t>(0, 16 * with.frame())(rng);
            const double off = std::uniform_real_distribution<double>(-10.0, 10.0)(rng) * spacing(with.sc.ofdm);
            ComplexBuf y = heard(c.st->from(at), with.sc.ofdm, Channel::Still, off, c.st->noise(over), rng);
            if (tone_db > -99.0) addTone(y, with.sc.ofdm, tone_db, c.st->noise(over), rng);
            rx.reset();
            Heard h;
            const size_t part = with.sc.ofdm.sample_rate / 100;   // as a program with sound to play calls it
            for (size_t k = 0; k < y.size() && h.packets == 0; k += part) {
                size_t give = std::min(part, y.size() - k);
                bool more = true;
                while (more && h.packets == 0) {
                    const bool locked = rx.state() == CarrierRxState::Locked;
                    const auto t0 = std::chrono::steady_clock::now();
                    more = rx.process(y.data() + k, give, 1) > 0;
                    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
                    if (locked) c.with_lock = std::max(c.with_lock, took);
                    else c.before = std::max(c.before, took);
                    h.take(rx);
                    give = 0;
                }
            }
            if (h.packets == 0) ++c.none;
            else c.t.push_back(static_cast<double>(h.first_at) / fs);
            c.by_air += rx.stats().air_locks;
            c.by_payload += rx.stats().acquisitions == 1 && rx.acquisition().by_payload;
            c.failed += h.failed;
            clean(c.name, h, rx);
        }
        std::sort(c.t.begin(), c.t.end());
        const auto q = [&](double p) { return c.t.empty() ? 0.0 : c.t[std::min(c.t.size() - 1, static_cast<size_t>(p * static_cast<double>(c.t.size())))]; };
        std::printf("  %-12s mode %2u %-22s first packet: median %.3f, 90 %% %.3f s | none %zu of %zu, locks of the search %zu, by a codeword %zu, codewords failed %zu, longest call %.1f ms before the lock and with it, %.1f ms after\n",
                    kNames[plan], mode, c.name, q(0.5), q(0.9), c.none, runs, c.by_air, c.by_payload, c.failed, 1e3 * c.before, 1e3 * c.with_lock);
        std::fflush(stdout);
    }
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    const size_t plan = argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 0;
    const double seconds = argc > 3 ? std::atof(argv[3]) : 60.0;
    if (plan >= kPlans) return 2;
    if (what == "bare") bareCase(plan);
    else if (what == "late") lateCase(plan);
    else if (what == "outside") outsideCase(plan);
    else if (what == "offsets") offsetsCase();
    else if (what == "foreign") nothingCase(plan, true, seconds);
    else if (what == "noise") nothingCase(plan, false, seconds);
    else if (what == "rest") restCase(plan);
    else if (what == "gain") gainCase(plan);
    else if (what == "race") raceCase(plan);
    else if (what == "payload") payloadCase(plan);
    else if (what == "layers") layersCase(plan);
    else if (what == "dies") diesCase(plan);
    else if (what == "times" && argc >= 4)
        times(plan, static_cast<size_t>(std::atoi(argv[3])), argc > 4 ? std::atoi(argv[4]) : kMode, argc > 5 ? std::atof(argv[5]) : 1.0, argc > 6 ? std::atof(argv[6]) : -100.0);
    else if (what == "beside") besideCase(plan);
    else if (what == "onpilot") onPilotCase(plan);
    else if (what == "image") imageCase(plan);
    else return 2;
    if (failures == 0) std::printf("ok\n");
    return failures ? 1 : 0;
}
