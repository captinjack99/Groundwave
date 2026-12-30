// The search without preambles beside a lock on which nothing decodes
// (CarrierLinkConfig::search_without_preamble): what it finds elsewhere moves
// the lock, and a lock that is only out of range stays.
//
//   carrier_rx_beside_test station P   0 to 10 (pilot_start_common.hpp): another station of the
//                                      same plan takes over, on other timing and another carrier
//   carrier_rx_beside_test anew P      the stream begins anew with another counter or mode on
//                                      the same frame grid
//   carrier_rx_beside_test word P      the mode changes a few frames after a listener has joined
//   carrier_rx_beside_test weak P      a signal too weak to decode for a minute
//   carrier_rx_beside_test noise P     noise in place of the signal
//   carrier_rx_beside_test calls P     the same lock, moves, and packets for calls of any length
//   carrier_rx_beside_test afc P       a station with another clock takes over, clock loop on
//   carrier_rx_beside_test same P      a lock that decodes: packets and reports with the switch
//                                      on as with it off
//   carrier_rx_beside_test wrong P MINUTES
//                                      weak signals and noise: how often a lock moves to a place
//                                      that is none
//   carrier_rx_beside_test cost P SECONDS
//                                      share of real time beside a lock, switch off and on
//
// Each with preambles in the stream and without.

#include "carrier_link_test_common.hpp"
#include "pilot_start_common.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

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
constexpr uint8_t kMode2 = 12;
constexpr uint32_t kOther = 1000000;   ///< first packet of the second station

CarrierLinkConfig configOf(const OFDMParams& p, bool search) {
    CarrierModes m;
    m.declared = {kMode, kMode2};
    CarrierLinkConfig cfg = makeCarrierLinkConfig(p, m);
    cfg.tx_mode = kMode;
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
    Stream(size_t plan, size_t frames, bool preambles, uint64_t first, uint32_t packet = 0, uint8_t mode = kMode, double ppm = 0.0) {
        sc.ofdm = ofdmOf(plan); sc.mode = mode; sc.fill_bytes = 16384; sc.preambles = preambles; sc.first_frame = first;
        sc.first_packet = packet; sc.clock_ppm = ppm;
        sc.preamble_long_syms = configOf(sc.ofdm, false).air.preamble_long_syms;
        sig = std::make_unique<airtest::Signal>(sc);
        sig->appendFrames(frames, x);
        noise0 = noiseAt0dB(sc);
    }
    size_t frame() const { return sig->symbols() * sig->symbolSamples(); }
    double noise(double over_db) const { return noise0 * std::pow(10.0, -0.1 * (static_cast<double>(linkModeLossPointDb(sc.mode)) + over_db)); }
};

/// Frames that last `seconds`, and no fewer than `least`.
size_t framesFor(size_t plan, double seconds, size_t least) {
    const OFDMParams p = ofdmOf(plan);
    return std::max(least, static_cast<size_t>(std::ceil(seconds * p.sample_rate / static_cast<double>(carrierFrameSamples(configOf(p, false))))));
}

CarrierRx::TrackingForTest bare() {
    CarrierRx::TrackingForTest t;

    return t;
}

/// y += x turned by `offset_hz`, from the sample `at` on.
void place(ComplexBuf& y, const ComplexBuf& x, size_t at, double offset_hz, double fs) {
    if (y.size() < at + x.size()) y.resize(at + x.size());
    for (size_t i = 0; i < x.size(); ++i)
        y[at + i] += ComplexSample(std::polar(1.0, 6.283185307179586 * std::fmod(offset_hz * static_cast<double>(i) / fs, 1.0)) * std::complex<double>(x[i]));
}

void addNoise(ComplexBuf& y, size_t from, size_t to, double variance, std::mt19937_64& rng) {
    std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(0.5 * variance)));
    for (size_t i = from; i < std::min(to, y.size()); ++i) {
        const float re = g(rng), im = g(rng);
        y[i] += ComplexSample(re, im);
    }
}

/// What came out of a receiver.
struct Heard {
    std::vector<uint32_t> ids;
    size_t wrong = 0, frames = 0, decoded = 0;
    uint64_t other_at = 0;     ///< samples given when the first packet of the second station was there
    size_t other_missing = 0;  ///< of its packets, between the first and the last
    size_t backwards = 0;
    bool   second_mode = false;       ///< a frame of kMode2 has decoded
    uint64_t second_mode_at = 0;      ///< samples given at the first packet after it
    std::string reports;
    uint32_t last_counter = 0;   ///< of the last frame cut
    uint64_t last_at = 0;        ///< samples given when it was there
    /// `keep`: the reports as text, with every bit of their figures (2) or the counts alone (1).
    void take(CarrierRx& rx, int keep = 0) {
        for (const CarrierRxFrame& f : rx.takeFrames()) {
            ++frames;
            last_counter = f.counter;
            last_at = rx.stats().samples_in;
            decoded += f.stream.decoded;
            second_mode = second_mode || (f.mode == kMode2 && f.stream.decoded > 0);
            char b[200];
            std::snprintf(b, sizeof b, "%u %u %u %u %u %d", static_cast<unsigned>(f.counter), static_cast<unsigned>(f.mode), static_cast<unsigned>(f.stream.completed),
                          static_cast<unsigned>(f.stream.decoded), static_cast<unsigned>(f.stream.failed), f.word_ok);
            if (keep > 0) reports += b;
            std::snprintf(b, sizeof b, " %a %a %a", static_cast<double>(f.power), static_cast<double>(f.snr_db), static_cast<double>(f.word_power));
            if (keep > 1) reports += b;
            if (keep > 0) reports += "\n";
        }
        LinkPacket p;
        while (rx.pop(p)) {
            const uint32_t id = airtest::testPacketId(p);
            if (airtest::testPacket(id).data != p.data) { ++wrong; continue; }
            if (!ids.empty() && id <= ids.back()) ++backwards;
            if (id >= kOther && other_at == 0) other_at = rx.stats().samples_in;
            if (id >= kOther && !ids.empty() && ids.back() >= kOther && id > ids.back() + 1) other_missing += id - ids.back() - 1;
            if (second_mode && second_mode_at == 0) second_mode_at = rx.stats().samples_in;
            ids.push_back(id);
        }
    }
};

void feed(CarrierRx& rx, Heard& h, const ComplexBuf& y, size_t part = 2048, int keep = 0, size_t max_frames = 0) {
    for (size_t at = 0; at < y.size(); at += part) {
        size_t n = std::min(part, y.size() - at);
        for (;;) {
            const size_t got = rx.process(y.data() + at, n, max_frames);
            h.take(rx, keep);
            n = 0;
            if (max_frames == 0 || got == 0) break;
        }
    }
}

uint64_t airFailed(const CarrierRxStats& s) {
    uint64_t n = 0;
    for (const uint64_t f : s.air_failed) n += f;
    return n;
}

std::string line(const CarrierRx& rx) {
    const CarrierRxStats& s = rx.stats();
    char b[420];
    std::snprintf(b, sizeof b, "locks %llu, lost %llu, moves %llu (by the search %llu), looks %llu (same %llu, failed %llu), attempts %llu (same %llu, failed %llu, dropped %llu, passed over %llu), codewords %llu of %llu",
                  static_cast<ull>(s.acquisitions), static_cast<ull>(s.locks_lost), static_cast<ull>(s.lock_moves), static_cast<ull>(s.air_moves), static_cast<ull>(s.looks),
                  static_cast<ull>(s.looks_same), static_cast<ull>(s.looks_failed), static_cast<ull>(s.air_attempts), static_cast<ull>(s.air_same), static_cast<ull>(airFailed(s)),
                  static_cast<ull>(s.air_dropped), static_cast<ull>(s.air_refused_places), static_cast<ull>(s.codewords_ok), static_cast<ull>(s.codewords));
    return b;
}

/// Every attempt has ended one way, or still runs.
void sums(const std::string& what, const CarrierRx& rx) {
    const CarrierRxStats& s = rx.stats();
    const uint64_t ended = s.air_locks + s.air_dropped + s.air_moves + s.air_same + airFailed(s);
    expect(s.air_attempts == ended || s.air_attempts == ended + 1, "%s: %llu attempts, %llu ended", what.c_str(), static_cast<ull>(s.air_attempts), static_cast<ull>(ended));
}

std::string nameOf(size_t plan, bool pre) { return std::string(kNames[plan]) + (pre ? ", preambles" : ", no preambles"); }

/// Times in seconds, and how often there was none.
struct Times {
    std::vector<double> s;
    size_t never = 0;
    void add(uint64_t at, size_t from, double fs) {
        if (at == 0) ++never;
        else s.push_back((static_cast<double>(at) - static_cast<double>(from)) / fs);
    }
    double most() const { return s.empty() ? -1.0 : *std::max_element(s.begin(), s.end()); }
    double middle() const {
        if (s.empty()) return -1.0;
        std::vector<double> t = s;
        std::sort(t.begin(), t.end());
        return t[t.size() / 2];
    }
};

// ---------------------------------------------------------------------------
// Another station, or the same one begun anew
// ---------------------------------------------------------------------------

struct Change {
    ComplexBuf y;
    size_t at = 0;   ///< first sample of the second
};
/// The first `a_samples` of one station, then the other from its sample `cut` on.
Change changeTo(const Stream& a, size_t a_samples, double a_hz, const Stream& b, size_t cut, double b_hz, double noise, std::mt19937_64& rng) {
    Change c;
    const double fs = a.sc.ofdm.sample_rate;
    const size_t lead = 311;
    c.at = lead + a_samples;
    place(c.y, ComplexBuf(a.x.begin(), a.x.begin() + static_cast<std::ptrdiff_t>(a_samples)), lead, a_hz, fs);
    place(c.y, ComplexBuf(b.x.begin() + static_cast<std::ptrdiff_t>(cut), b.x.end()), c.at, b_hz, fs);
    addNoise(c.y, 0, c.y.size(), noise, rng);
    return c;
}

void whole(const std::string& what, const Heard& h, const CarrierRx& rx, size_t capacity) {
    expect(h.other_at != 0, "%s: the second station is not heard; %s", what.c_str(), line(rx).c_str());
    expect(h.wrong == 0 && h.other_missing == 0 && h.backwards == 0, "%s: %zu packets wrong, %zu missing, %zu twice", what.c_str(), h.wrong, h.other_missing, h.backwards);
    expect(rx.bufferCapacity() == capacity, "%s: the buffer grew", what.c_str());
    sums(what, rx);
}

void stationCase(size_t plan, size_t runs) {
    const OFDMParams p = ofdmOf(plan);
    for (const bool pre : {false, true}) {
        // Longer than the buffer of any plan here, in the last run.
        const Stream a(plan, framesFor(plan, 2.0, 24), pre, 5), longest(plan, framesFor(plan, 24.0, 40), pre, 5);
        const Stream b(plan, framesFor(plan, 14.0, 60), pre, 41, kOther);
        const size_t F = a.frame();
        for (const bool search : {false, true}) {
            if (!search && !pre) continue;   // nothing would look for it
            Times t;
            uint64_t moved = 0, lost = 0;
            std::string last;
            for (size_t i = 0; i < runs; ++i) {
                std::mt19937_64 rng(1000 * plan + i);
                const size_t cut = std::uniform_int_distribution<size_t>(0, 3 * F)(rng);
                const Stream& one = i + 1 < runs ? a : longest;
                const size_t len = one.x.size() - std::uniform_int_distribution<size_t>(0, 3 * F)(rng);
                const Change c = changeTo(one, len, 1.3 * spacing(p), b, cut, -2.2 * spacing(p), a.noise(6.0), rng);
                CarrierRx rx(configOf(p, search));
                if (!pre) rx.setTrackingForTest(bare());
                const size_t capacity = rx.bufferCapacity();
                Heard h;
                feed(rx, h, c.y);
                t.add(h.other_at, c.at, p.sample_rate);
                moved += rx.stats().lock_moves;
                lost += rx.stats().locks_lost;
                if (search) {
                    const std::string what = nameOf(plan, pre) + ", run " + std::to_string(i);
                    whole(what, h, rx, capacity);
                    expect(rx.stats().lock_moves + rx.stats().locks_lost == 1, "%s: %s", what.c_str(), line(rx).c_str());
                }
                last = line(rx);
            }
            std::printf("  %s, search %s: %zu runs, never %zu, first packet after %.2f s (middle), %.2f s (most), moves %llu, locks lost %llu\n    last: %s\n", nameOf(plan, pre).c_str(),
                        search ? "on" : "off", runs, t.never, t.middle(), t.most(), static_cast<ull>(moved), static_cast<ull>(lost), last.c_str());
        }
    }
}

/// On the frame grid of the first, with another counter, and in another mode as
/// well; and on a grid that is off by whole symbols.
void anewCase(size_t plan) {
    const OFDMParams p = ofdmOf(plan);
    for (const bool pre : {false, true})
        for (const auto& [mode, short_of] : {std::pair{kMode, size_t{0}}, std::pair{kMode2, size_t{0}}, std::pair{kMode, size_t{5}}, std::pair{kMode, size_t{17}}}) {
            // The frames of the first end at a counter whose multiples carry
            // preambles, so that with them the grid of both is the same.
            const size_t before = (framesFor(plan, 2.0, 24) + 31) / 32 * 32;
            const Stream a(plan, before, pre, 0);
            const Stream b(plan, framesFor(plan, 26.0, 60), pre, before % 64 == 32 ? 0 : 32, kOther, mode);
            const double noise = std::min(a.noise(6.0), b.noise(6.0));
            Times t;
            uint64_t moved = 0, lost = 0;
            std::string last;
            for (size_t i = 0; i < 2; ++i) {
                std::mt19937_64 rng(2000 * plan + i);
                const Change c = changeTo(a, a.x.size() - short_of * a.sig->symbolSamples(), 0.4 * spacing(p), b, 0, (0.4 + 0.01 * static_cast<double>(i)) * spacing(p), noise, rng);
                CarrierRx rx(configOf(p, true));
                if (!pre) rx.setTrackingForTest(bare());
                const size_t capacity = rx.bufferCapacity();
                Heard h;
                feed(rx, h, c.y);
                t.add(h.other_at, c.at, p.sample_rate);
                whole(nameOf(plan, pre) + ", mode " + std::to_string(mode) + ", " + std::to_string(short_of) + " symbols early, run " + std::to_string(i), h, rx, capacity);
                moved += rx.stats().lock_moves;
                lost += rx.stats().locks_lost;
                last = line(rx);
            }
            std::printf("  %s, begun anew in mode %u, %zu symbols early: never %zu, first packet after %.2f s, %.2f s (most), moves %llu, locks lost %llu\n    last: %s\n", nameOf(plan, pre).c_str(),
                        static_cast<unsigned>(mode), short_of, t.never, t.middle(), t.most(), static_cast<ull>(moved), static_cast<ull>(lost), last.c_str());
        }
}

/// The mode changes `n` frames after a listener joins: its attempt may confirm
/// the word it has read, which is the old one by then.
void wordCase(size_t plan, size_t runs) {
    const OFDMParams p = ofdmOf(plan);
    const CarrierLinkConfig cfg = configOf(p, false);
    const size_t F = carrierFrameSamples(cfg), Pre = carrierPreambleSamples(cfg);
    for (const bool pre : {false, true}) {
        CarrierTx tx(cfg);
        ComplexBuf x;
        std::vector<size_t> start;
        size_t change = 0;
        uint32_t id = 0;
        // A station without preambles is one only a frame 0 shows to be one:
        // the change comes a superframe later, and the receiver joins that much
        // earlier.
        const size_t learn = pre ? 0 : kAirSuperframeFrames;
        for (size_t i = 0, left = 1000; left > 0; ++i, --left) {
            while (tx.queuedBytes() < 2 * tx.framePayloadBytes() + 400) {
                const LinkPacket k = airtest::testPacket(id++);
                tx.push(k.stream, k.data.data(), k.data.size());
            }
            if (i == 1 + learn) expect(tx.setMode(kMode2), "the change is taken");
            if (change == 0 && tx.mode() == kMode2) { change = i; left = framesFor(plan, 14.0, 60); }
            const bool has = tx.nextFrameHasPreamble();
            ComplexBuf one;
            tx.emitFrame(one);
            if (has && !pre) one.erase(one.begin(), one.begin() + static_cast<std::ptrdiff_t>(Pre));
            start.push_back(x.size() + (has && pre ? Pre : 0));
            x.insert(x.end(), one.begin(), one.end());
        }
        expect(change > 12, "%s: no change on the air", kNames[plan]);
        if (change <= 12) return;
        airtest::SignalConfig sc;
        sc.ofdm = p; sc.mode = kMode; sc.preamble_long_syms = cfg.air.preamble_long_syms;
        const double noise = noiseAt0dB(sc) * std::pow(10.0, -0.1 * (static_cast<double>(std::max(linkModeLossPointDb(kMode), linkModeLossPointDb(kMode2))) + 3.0));
        for (const size_t n : {size_t{3}, size_t{6}, size_t{10}})
            for (const bool payload : {true, false}) {
                Times t;
                uint64_t old = 0, moved = 0, lost = 0, looks = 0;
                size_t gone = 0;   // most packets missing between the first and the last that came out
                for (size_t i = 0; i < runs; ++i) {
                    std::mt19937_64 rng(9000 + 100 * plan + 10 * n + i);
                    const size_t join = start[change - n - learn] - std::uniform_int_distribution<size_t>(0, F - 1)(rng);
                    ComplexBuf y;
                    place(y, ComplexBuf(x.begin() + static_cast<std::ptrdiff_t>(join), x.end()), 0, 0.7 * spacing(p), p.sample_rate);
                    addNoise(y, 0, y.size(), noise, rng);
                    CarrierRx rx(configOf(p, true));
                    if (!pre) rx.setTrackingForTest(bare());
                    rx.setPayloadConfirmForTest(payload);
                    Heard h;
                    feed(rx, h, y, F / 4);
                    const std::string what = nameOf(plan, pre) + ", " + std::to_string(n) + " frames" + (payload ? "" : ", second reads alone") + ", run " + std::to_string(i);
                    t.add(h.second_mode_at, start[change] - join, p.sample_rate);
                    expect(h.second_mode_at != 0, "%s: the new mode is not heard; %s", what.c_str(), line(rx).c_str());
                    expect(h.wrong == 0 && h.backwards == 0, "%s: %zu packets wrong, %zu twice", what.c_str(), h.wrong, h.backwards);
                    sums(what, rx);
                    if (!h.ids.empty()) gone = std::max(gone, h.ids.back() - h.ids.front() + 1 - h.ids.size());
                    old += rx.stats().lock_moves > 0;
                    moved += rx.stats().lock_moves; lost += rx.stats().locks_lost; looks += rx.stats().looks;
                }
                std::printf("  %s, mode %u to %u %zu frames after the join%s: %zu runs, never %zu, first packet of the new mode %.2f s after the change (middle), %.2f s (most), that is %.1f and %.1f frames; locked on the old word %llu, moves %llu, looks %llu, lost %llu, packets missing %zu\n",
                            nameOf(plan, pre).c_str(), static_cast<unsigned>(kMode), static_cast<unsigned>(kMode2), n, payload ? "" : ", second reads alone", runs, t.never, t.middle(), t.most(),
                            t.middle() * p.sample_rate / static_cast<double>(F), t.most() * p.sample_rate / static_cast<double>(F),
                            static_cast<ull>(old), static_cast<ull>(moved), static_cast<ull>(looks), static_cast<ull>(lost), gone);
                // The packet that the change cuts, and no more.
                expect(gone <= 1, "%s: %zu packets missing", nameOf(plan, pre).c_str(), gone);
                // The look begins at the first frame of the new mode, which is
                // held, and a codeword confirms from the fourth on. The plans
                // with few pilots in a frame need one more for the word.
                const double frames = t.most() * p.sample_rate / static_cast<double>(F);
                expect(pre || !payload || frames <= (plan >= 7 && plan <= 9 ? 6.0 : 5.0), "%s: %.1f frames", nameOf(plan, pre).c_str(), frames);
            }
    }
}

// ---------------------------------------------------------------------------
// Locks that must stay
// ---------------------------------------------------------------------------

/// The signal `over` dB above its loss point for the first `good` samples and
/// `under` dB below it from there on; the noise is the same throughout.
ComplexBuf fading(const Stream& s, size_t good, double over, double under, double hz, std::mt19937_64& rng) {
    ComplexBuf y;
    place(y, s.x, 0, hz, s.sc.ofdm.sample_rate);
    const float g = static_cast<float>(std::pow(10.0, -(over + under) / 20.0));
    for (size_t i = good; i < y.size(); ++i) y[i] *= g;
    addNoise(y, 0, y.size(), s.noise(over), rng);
    return y;
}

/// A receiver that locks at frame `n` of a stream that starts at counter `first`,
/// whatever it searches with.
void lockAt(CarrierRx& rx, bool pre, size_t n, uint32_t first, double hz) {
    if (!pre) rx.setTrackingForTest(bare());
    const CarrierLinkConfig& cfg = rx.config();
    uint64_t at = n * carrierFrameSamples(cfg);
    for (size_t i = 0; pre && i <= n; ++i)
        if ((first + i) % 64 % cfg.air.preamble_every_frames == 0) at += carrierPreambleSamples(cfg);
    rx.setPlaceForTest(at, hz, airWordEncode(kMode, 0), static_cast<uint32_t>((first + n) % 64));
}

void weakCase(size_t plan, double seconds) {
    const OFDMParams p = ofdmOf(plan);
    for (const bool pre : {false, true}) {
        const Stream s(plan, framesFor(plan, 2.0 + seconds, 40), pre, 9);
        const size_t good = 2 * static_cast<size_t>(p.sample_rate);
        const double hz = 0.7 * spacing(p);
        for (const double under : {2.0, 5.0, 12.0}) {
            std::mt19937_64 rng(3000 + plan);
            const ComplexBuf y = fading(s, good, 6.0, under, hz, rng);
            uint64_t lost[2] = {}, locks[2] = {};
            for (const bool search : {false, true}) {
                CarrierRx rx(configOf(p, search));
                lockAt(rx, pre, 1, 9, hz);
                Heard h;
                feed(rx, h, y);
                lost[search] = rx.stats().locks_lost;
                locks[search] = rx.stats().acquisitions;
                const std::string what = nameOf(plan, pre) + ", " + std::to_string(static_cast<int>(under)) + " dB under";
                std::printf("  %s, search %s: %s%s\n", what.c_str(), search ? "on" : "off", rx.state() == CarrierRxState::Locked ? "" : "NOT LOCKED, ", line(rx).c_str());
                if (!search) continue;
                sums(what, rx);
                expect(h.wrong == 0 && rx.stats().lock_moves == rx.searchStatsForTest().afresh, "%s: the lock is moved to another place", what.c_str());
                expect(lost[1] <= lost[0] && locks[1] <= locks[0], "%s: %llu locks lost, %llu without the search", what.c_str(), static_cast<ull>(lost[1]), static_cast<ull>(lost[0]));
            }
        }
    }
}

void noiseCase(size_t plan, double seconds) {
    const OFDMParams p = ofdmOf(plan);
    for (const bool pre : {false, true}) {
        const Stream s(plan, framesFor(plan, 2.0, 24), pre, 9);
        std::mt19937_64 rng(4000 + plan);
        ComplexBuf y;
        place(y, s.x, 0, 0.7 * spacing(p), p.sample_rate);
        double power = 0.0;
        for (const ComplexSample& v : y) power += std::norm(std::complex<double>(v));
        power /= static_cast<double>(y.size());
        addNoise(y, 0, y.size(), s.noise(6.0), rng);
        const size_t end = y.size();
        y.resize(end + static_cast<size_t>(seconds * p.sample_rate));
        addNoise(y, end, y.size(), power + s.noise(6.0), rng);
        CarrierRx rx(configOf(p, true));
        lockAt(rx, pre, 1, 9, 0.7 * spacing(p));
        Heard h;
        feed(rx, h, y);
        const std::string what = nameOf(plan, pre) + ", noise";
        std::printf("  %s: %s\n", what.c_str(), line(rx).c_str());
        sums(what, rx);
        expect(h.wrong == 0 && rx.stats().lock_moves == 0 && rx.stats().acquisitions == 1, "%s: a lock on noise", what.c_str());
    }
}

// ---------------------------------------------------------------------------

void callsCase(size_t plan, int keep) {
    const OFDMParams p = ofdmOf(plan);
    for (const bool pre : {false, true}) {
        const Stream a(plan, framesFor(plan, 2.0, 24), pre, 5), b(plan, framesFor(plan, 14.0, 60), pre, 32, kOther);
        std::mt19937_64 rng(5000 + plan);
        const Change c = changeTo(a, a.x.size() - 777, 1.3 * spacing(p), b, 1234, -2.2 * spacing(p), a.noise(6.0), rng);
        std::string want;
        for (const size_t part : {size_t{2048}, size_t{97}, size_t{30011}, c.y.size()})
            for (const size_t frames : {size_t{0}, size_t{1}}) {
                if (frames == 1 && part > 2048) continue;   // more than the buffer may hold back
                CarrierRx rx(configOf(p, true));
                if (!pre) rx.setTrackingForTest(bare());
                Heard h;
                feed(rx, h, c.y, part, keep, frames);
                std::string got = line(rx) + "\n" + h.reports;
                for (const uint32_t id : h.ids) got += std::to_string(id) + " ";
                if (want.empty()) {
                    want = got;
                    std::printf("  %s: %s\n", nameOf(plan, pre).c_str(), line(rx).c_str());
                    expect(h.other_at != 0, "%s: the second station is not heard", nameOf(plan, pre).c_str());
                }
                if (keep > 1 && got != want) {
                    const size_t at = static_cast<size_t>(std::mismatch(got.begin(), got.begin() + static_cast<std::ptrdiff_t>(std::min(got.size(), want.size())), want.begin()).first - got.begin());
                    const size_t from = got.rfind('\n', at) + 1;
                    std::printf("    line %zd: %s\n    was     %s\n", std::count(got.begin(), got.begin() + static_cast<std::ptrdiff_t>(at), '\n'), got.substr(from, 120).c_str(), want.substr(from, 120).c_str());
                }
                expect(got == want, "%s, calls of %zu, %zu frames: another outcome: %s", nameOf(plan, pre).c_str(), part, frames, line(rx).c_str());
            }
    }
}

void afcCase(size_t plan) {
    const OFDMParams p = ofdmOf(plan);
    for (const bool pre : {false, true})
        for (const double ppm : {-90.0, 90.0}) {
            const Stream a(plan, framesFor(plan, 6.0, 24), pre, 5, 0, kMode, ppm), b(plan, framesFor(plan, 14.0, 60), pre, 41, kOther, kMode, -ppm);
            std::mt19937_64 rng(6000 + plan);
            const Change c = changeTo(a, a.x.size() - 777, 1.3 * spacing(p), b, 4321, -2.2 * spacing(p), a.noise(6.0), rng);
            CarrierLinkConfig cfg = configOf(p, true);
            cfg.afc = true;
            CarrierRx rx(cfg);
            if (!pre) rx.setTrackingForTest(bare());
            const size_t capacity = rx.bufferCapacity();
            Heard h;
            feed(rx, h, c.y);
            const std::string what = nameOf(plan, pre) + ", clock " + std::to_string(static_cast<int>(ppm)) + " ppm, then the reverse";
            std::printf("  %s: first packet after %.2f s, clock read %.1f ppm, %s\n", what.c_str(), (static_cast<double>(h.other_at) - static_cast<double>(c.at)) / p.sample_rate,
                        static_cast<double>(rx.clockPpm()), line(rx).c_str());
            whole(what, h, rx, capacity);
        }
}

/// One lock on `y` with the switch off and on: packets, reports, and what
/// became of the lock are the same to the last bit. A lock that is lost is lost
/// at the same sample. Beyond that the two differ, as they should: the search
/// without preambles finds the signal again before the next preamble comes.
void sameWith(const std::string& what, size_t plan, bool pre, uint32_t first, const ComplexBuf& y, double hz, uint64_t& opened) {
    const OFDMParams p = ofdmOf(plan);
    std::string got[2], last[2];
    size_t frames = 0, decoded = 0, packets = 0;
    uint64_t lost = 0;
    for (const bool search : {false, true}) {
        CarrierRx rx(configOf(p, search));
        lockAt(rx, pre, 1, first, hz);
        Heard h;
        const auto held = [&](uint64_t given) {
            got[search] = h.reports;
            for (const uint32_t id : h.ids) got[search] += std::to_string(id) + " ";
            got[search] += std::to_string(rx.stats().acquisitions) + " " + std::to_string(rx.stats().lock_moves) + " " + std::to_string(given);
        };
        constexpr size_t kPart = 2048;
        for (size_t at = 0; at < y.size(); at += kPart) {
            const bool kept = rx.stats().locks_lost == 0;
            rx.process(y.data() + at, std::min(kPart, y.size() - at));
            h.take(rx, 2);
            if (kept && rx.stats().locks_lost > 0) held(rx.stats().samples_in);
        }
        if (rx.stats().locks_lost == 0) held(rx.stats().samples_in);
        lost += rx.stats().locks_lost;
        frames = h.frames; decoded = h.decoded; packets = h.ids.size();
        last[search] = line(rx);
        if (search) opened += rx.stats().air_attempts + rx.stats().looks;
        sums(what, rx);
    }
    std::printf("  %s: %zu frames, %zu codewords, %zu packets, %s\n", what.c_str(), frames, decoded, packets, last[1].c_str());
    if (lost > 0) std::printf("    without the search: %s\n", last[0].c_str());
    expect(frames > 20, "%s: nothing received", what.c_str());
    expect(got[0] == got[1], "%s: the switch changes what comes out; without it %s", what.c_str(), last[0].c_str());
}

/// Locks that go on decoding, with none to nearly all of their codewords lost
/// to noise and fades, and through stretches in which nothing decodes: nothing
/// may differ.
void sameCase(size_t plan, double seconds) {
    const OFDMParams p = ofdmOf(plan);
    uint64_t opened = 0;
    // A station without preambles is one only a frame 0 shows to be one, and
    // until then a lock cuts that frame as a beacon's: where it falls in the weak
    // signal, the cut is a preamble's length late and the lock ends. So such a
    // lock begins a few frames before a frame 0, which it hears in the good
    // signal at the start.
    const auto firstOf = [](bool pre) -> uint32_t { return pre ? 9 : static_cast<uint32_t>(kAirSuperframeFrames) - 8; };
    for (const bool pre : {false, true})
        for (const double under : {1.5, 5.0, 8.0, 12.0})
            for (const double low : {3.0, 9.0}) {
                // 3 s of a good signal and `low` seconds of a weak one, twice over.
                const Stream s(plan, framesFor(plan, 2.0 * (3.0 + low) + 3.0, 40), pre, firstOf(pre));
                const double hz = 0.7 * spacing(p), fs = p.sample_rate;
                std::mt19937_64 rng(7500 + plan);
                ComplexBuf y;
                place(y, s.x, 0, hz, fs);
                const float g = static_cast<float>(std::pow(10.0, -(4.0 + under) / 20.0));
                for (size_t i = 0; i < y.size(); ++i)
                    if (std::fmod(static_cast<double>(i) / fs, 3.0 + low) >= 3.0) y[i] *= g;
                addNoise(y, 0, y.size(), s.noise(4.0), rng);
                char what[120];
                std::snprintf(what, sizeof what, "%s, %.0f s at %.1f dB under", nameOf(plan, pre).c_str(), low, under);
                sameWith(what, plan, pre, firstOf(pre), y, hz, opened);
            }
    expect(opened > 0, "%s: no look and no attempt was opened", kNames[plan]);
    for (const bool pre : {false, true})
        for (const auto& [ch, over] : {std::pair{Channel::Still, 6.0}, std::pair{Channel::Still, 0.0}, std::pair{Channel::Still, -0.5}, std::pair{Channel::Still, -1.0},
                                       std::pair{Channel::Slow, 8.0}, std::pair{Channel::Slow, 3.0}, std::pair{Channel::Slow, 0.0},
                                       std::pair{Channel::Fast, 8.0}, std::pair{Channel::Fast, 3.0}, std::pair{Channel::Fast, 0.0}}) {
            const Stream s(plan, framesFor(plan, seconds, 40), pre, firstOf(pre));
            std::mt19937_64 rng(7000 + plan);
            const ComplexBuf y = heard(s.x, p, ch, 0.7 * spacing(p), s.noise(over), rng);
            char what[120];
            std::snprintf(what, sizeof what, "%s, channel %d, %.1f dB over", nameOf(plan, pre).c_str(), static_cast<int>(ch), over);
            sameWith(what, plan, pre, firstOf(pre), y, 0.7 * spacing(p), opened);
        }
}

// ---------------------------------------------------------------------------
// Figures
// ---------------------------------------------------------------------------

/// The last frame cut is the one that was on the air: its counter is that of
/// the last whole frame among the samples given, or of one of the two before it.
bool atStation(const Heard& h, const CarrierLinkConfig& cfg, bool pre, uint32_t first) {
    uint64_t end = 0;
    uint32_t n = 0;
    for (;; ++n) {
        end += carrierFrameSamples(cfg);
        if (pre && (first + n) % 64 % cfg.air.preamble_every_frames == 0) end += carrierPreambleSamples(cfg);
        if (end > h.last_at) break;
    }
    return (first + n + 128 - 1 - h.last_counter) % 64 <= 2;
}

/// Minutes beside a lock on which nothing can decode, and no place it could move to.
void wrongCase(size_t plan, double minutes) {
    const OFDMParams p = ofdmOf(plan);
    const double block = 60.0;
    uint64_t moves = 0, attempts = 0, looks = 0, same = 0, afresh = 0, locks = 0, elsewhere = 0;
    double seconds = 0.0;
    for (size_t k = 0; seconds < 60.0 * minutes; ++k) {
        const bool pre = k % 2 == 1;
        const size_t kind = (k / 2) % 4;   // 2, 5, and 12 dB under the loss point, and noise alone
        const uint32_t first = static_cast<uint32_t>((7 * k + 9) % 64);
        std::mt19937_64 rng(8000 + 1000 * plan + k);
        const Stream s(plan, framesFor(plan, kind == 3 ? 2.0 : 2.0 + block, 24), pre, first);
        const double hz = 0.7 * spacing(p);
        ComplexBuf y;
        if (kind < 3) {
            y = fading(s, 2 * static_cast<size_t>(p.sample_rate), 6.0, kind == 0 ? 2.0 : kind == 1 ? 5.0 : 12.0, hz, rng);
        } else {
            place(y, s.x, 0, hz, p.sample_rate);
            addNoise(y, 0, y.size(), s.noise(6.0), rng);
            const size_t end = y.size();
            y.resize(end + static_cast<size_t>(block * p.sample_rate));
            addNoise(y, end, y.size(), s.noise(6.0) + s.noise(0.0), rng);
        }
        CarrierRx rx(configOf(p, true));
        lockAt(rx, pre, 1, first, hz);
        Heard h;
        feed(rx, h, y);
        seconds += block;
        const CarrierRxStats& st = rx.stats();
        if (st.lock_moves > 0 || st.acquisitions > 1) std::printf("  block %zu, kind %zu, %s: %s\n", k, kind, pre ? "preambles" : "none", line(rx).c_str());
        moves += st.lock_moves; attempts += st.air_attempts; looks += st.looks; same += st.looks_same + st.air_same; locks += st.acquisitions - 1;
        const uint64_t there = rx.searchStatsForTest().afresh;   // where it stood already
        afresh += there;
        sums("wrong", rx);
        expect(st.lock_moves == there && h.wrong == 0, "block %zu: the lock is moved", k);
        // A lock lost in the weak signal may be made anew, on that signal.
        const bool right = st.acquisitions == 1 || (kind < 3 && atStation(h, rx.config(), pre, first));
        elsewhere += !right;
        expect(right, "block %zu: a new lock is not the station's; counter %u", k, static_cast<unsigned>(h.last_counter));
        if (kind < 3) expect(st.acquisitions > 1 || atStation(h, rx.config(), pre, first), "block %zu: the lock's own counter is off", k);
    }
    std::printf("%s: %.0f min beside a lock: moves %llu, locks made anew %llu, of those not at the station %llu, attempts %llu, looks %llu, confirmed what the lock holds %llu, started afresh there %llu\n", kNames[plan], seconds / 60.0,
                static_cast<ull>(moves), static_cast<ull>(locks), static_cast<ull>(elsewhere), static_cast<ull>(attempts), static_cast<ull>(looks), static_cast<ull>(same), static_cast<ull>(afresh));
}

void costCase(size_t plan, double seconds) {
    const OFDMParams p = ofdmOf(plan);
    const size_t part = p.sample_rate / 100;   // calls of 10 ms, as the engine makes them
    const double hz = 0.7 * spacing(p);
    for (const bool pre : {false, true})
        for (const double under : {2.0, 12.0}) {
            const Stream s(plan, framesFor(plan, 2.0 + seconds, 24), pre, 9);
            std::mt19937_64 rng(9);
            const ComplexBuf y = fading(s, 2 * static_cast<size_t>(p.sample_rate), 6.0, under, hz, rng);
            for (const bool search : {false, true}) {
                std::vector<double> best;   // of each call the least of two runs
                std::string last;
                for (int run = 0; run < 2; ++run) {
                    CarrierRx rx(configOf(p, search));
                    lockAt(rx, pre, 1, 9, hz);
                    size_t i = 0;
                    for (size_t at = 0; at < y.size(); at += part, ++i) {
                        const auto t0 = std::chrono::steady_clock::now();
                        rx.process(y.data() + at, std::min(part, y.size() - at));
                        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                        if (i == best.size()) best.push_back(ms);
                        else best[i] = std::min(best[i], ms);
                        rx.takeFrames();
                        LinkPacket q;
                        while (rx.pop(q)) {}
                    }
                    last = line(rx);
                }
                // From 10 s after the signal has sunk, when the search begins.
                const size_t from = std::min<size_t>(best.size() - 1, 1200);
                double sum = 0.0, most = 0.0;
                for (size_t i = from; i < best.size(); ++i) { sum += best[i]; most = std::max(most, best[i]); }
                std::printf("  %s, %2.0f dB under, search %-3s: %6.3f %% of real time, longest call %.2f ms | %s\n", nameOf(plan, pre).c_str(), under,
                            search ? "on" : "off", 10.0 * sum / static_cast<double>(best.size() - from), most, last.c_str());
            }
        }
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    const size_t plan = argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 0;
    const double more = argc > 3 ? std::atof(argv[3]) : 0.0;
    if (plan >= kPlans) return 2;
    const size_t runs = more > 0.0 ? static_cast<size_t>(more) : plan == 1 || plan >= 7 ? 3 : 5;
    if (what == "station") stationCase(plan, runs);
    else if (what == "anew") anewCase(plan);
    else if (what == "word") wordCase(plan, runs);
    else if (what == "weak") weakCase(plan, more > 0.0 ? more : 60.0);
    else if (what == "noise") noiseCase(plan, more > 0.0 ? more : 30.0);
    else if (what == "calls") callsCase(plan, more > 1.0 ? 2 : 1);
    else if (what == "afc") afcCase(plan);
    else if (what == "same") sameCase(plan, more > 0.0 ? more : 12.0);
    else if (what == "wrong" && more > 0.0) wrongCase(plan, more);
    else if (what == "cost" && more > 0.0) costCase(plan, more);
    else return 2;
    if (failures == 0) std::printf("ok\n");
    return failures ? 1 : 0;
}
