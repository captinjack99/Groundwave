// carrier_preambles_test.cpp: the preambles a station sends, and a receiver that
// is told nothing about them.
//
// Usage: carrier_preambles_test capacity
//        carrier_preambles_test <start | middle | change | beacon | loss> <plan 0 .. 10>
//        carrier_preambles_test <stereo | clean>
#include "carrier_link.hpp"
#include "iq_converter.hpp"
#include "pilot_start_common.hpp"

#include <cstdio>
#include <functional>
#include <string>

using namespace gw;
using pilotstart::kNames;
using pilotstart::ofdmOf;

namespace {

int g_failures = 0;
void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

constexpr AirPreambles kAll[3] = {AirPreambles::Cadence, AirPreambles::Beacon, AirPreambles::None};
const char* nameOf(AirPreambles p) { return p == AirPreambles::Cadence ? "cadence" : p == AirPreambles::Beacon ? "beacon" : "none"; }

CarrierLinkConfig configOf(size_t plan, AirPreambles how, uint8_t mode = 48) {
    CarrierModes m;
    m.declared = {mode};
    m.preambles = how;
    CarrierLinkConfig cfg = makeCarrierLinkConfig(ofdmOf(plan), m);
    cfg.tx_mode = mode;
    return cfg;
}

/// `frames` frames from superframe 5, frame `first` on; `each` is asked before each.
struct Air {
    ComplexBuf x;
    std::vector<size_t> at;        ///< first sample of each frame, behind its preamble
    std::vector<uint32_t> counter;
};
Air send(const CarrierLinkConfig& cfg, uint32_t first, size_t frames, const std::function<void(size_t, CarrierTx&)>& each = {}) {
    Air a;
    CarrierTx tx(cfg);
    tx.restart({5, first});
    uint32_t id = 0;
    for (size_t i = 0; i < frames; ++i) {
        if (each) each(i, tx);
        while (tx.queuedBytes() < 2 * tx.framePayloadBytes() + 400) {
            const LinkPacket p = airtest::testPacket(id++);
            tx.push(p.stream, p.data.data(), p.data.size());
        }
        const size_t pre = tx.nextFrameHasPreamble() ? carrierPreambleSamples(cfg) : 0;
        a.at.push_back(a.x.size() + pre);
        a.counter.push_back(static_cast<uint32_t>((first + i) % kAirSuperframeFrames));
        tx.emitFrame(a.x);
    }
    return a;
}

void addNoise(ComplexBuf& x, double over_db, uint8_t mode, uint64_t seed) {
    double e = 0.0;
    for (const ComplexSample& v : x) e += std::norm(v);
    const double var = e / static_cast<double>(x.size()) * std::pow(10.0, -0.1 * (linkModeLossPointDb(mode) + over_db));
    std::mt19937_64 rng(seed);
    std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(0.5 * var)));
    for (ComplexSample& v : x) v += ComplexSample(g(rng), g(rng));
}

struct Heard {
    CarrierRxStats st;
    CarrierRx::SlipStatsForTest slip;
    CarrierRxState state = CarrierRxState::Searching;
    size_t packets = 0, damaged = 0, missing = 0, failed = 0, frames = 0;
    double first_s = -1.0;
};
Heard listen(const CarrierLinkConfig& cfg, const ComplexBuf& y, size_t from) {
    CarrierRx rx(cfg);
    Heard h;
    uint32_t last = 0;
    const size_t part = std::max<size_t>(cfg.ofdm.sample_rate / 100, 1);
    for (size_t k = from; k < y.size(); k += part) {
        rx.process(y.data() + k, std::min(part, y.size() - k));
        for (const CarrierRxFrame& f : rx.takeFrames()) { h.failed += f.stream.failed; ++h.frames; }
        LinkPacket p;
        while (rx.pop(p)) {
            const uint32_t id = airtest::testPacketId(p);
            if (p.data != airtest::testPacket(id).data) ++h.damaged;
            if (h.packets > 0 && id > last + 1) h.missing += id - last - 1;
            if (h.packets++ == 0) h.first_s = static_cast<double>(k - from) / cfg.ofdm.sample_rate;
            last = id;
        }
    }
    h.st = rx.stats(); h.slip = rx.slipStatsForTest(); h.state = rx.state();
    return h;
}
std::string say(const std::string& tag, const Heard& h) {
    char b[240];
    std::snprintf(b, sizeof b, "%s: locks %llu lost %llu, frames %zu, failed %zu, packets %zu missing %zu damaged %zu, first %.2f s, places none %llu pre %llu open %llu, slips %llu last %ld",
                  tag.c_str(), static_cast<unsigned long long>(h.st.acquisitions), static_cast<unsigned long long>(h.st.locks_lost), h.frames, h.failed, h.packets, h.missing,
                  h.damaged, h.first_s, static_cast<unsigned long long>(h.slip.places_none), static_cast<unsigned long long>(h.slip.places_preamble),
                  static_cast<unsigned long long>(h.slip.places_open), static_cast<unsigned long long>(h.slip.slips), h.slip.last);
    std::printf("  %s\n", b);
    return b;
}
void whole(const std::string& tag, const Heard& h) {
    const std::string s = say(tag, h);
    check(h.st.acquisitions == 1 && h.st.locks_lost == 0 && h.state == CarrierRxState::Locked, "one lock, and it stays: " + s);
    check(h.packets > 0 && h.missing == 0 && h.damaged == 0 && h.failed == 0, "every packet after the first: " + s);
}

/// Air time the preambles take, against the build plan's table for the presets,
/// each in the modes it had there, and what a superframe of samples holds.
void capacity() {
    std::printf("  %-18s %8s %8s %8s\n", "share of air time", "cadence", "beacon", "gain");
    // FFT 64, SSB, FFT 128, FFT 256 at the mode 48 floor: part B 2.7.
    const double floor48[4] = {3.28, 14.58, 2.61, 3.55};
    for (size_t p = 0; p < pilotstart::kPlans; ++p) {
        double share[3];
        for (int i = 0; i < 3; ++i) {
            const CarrierLinkConfig cfg = configOf(p, kAll[i]);
            const size_t n = send(cfg, 0, 128).x.size();
            const AirRate r = airNetRate(cfg.air.plan, 48, kAll[i], false, cfg.air.preamble_long_syms);
            check(r.ok && 2 * r.air_samples + (i == 2 ? carrierPreambleSamples(cfg) : 0) == n, std::string(kNames[p]) + ": two superframes, " + nameOf(kAll[i]));
            check(std::fabs(carrierNetBitrate(cfg, 48) - r.bitsPerSecond()) < 1e-6 * r.bitsPerSecond(), std::string(kNames[p]) + ": the rate shown");
            share[i] = 100.0 * static_cast<double>(r.n_pre * r.preamble_samples) / static_cast<double>(r.air_samples);
        }
        std::printf("  %-18s %7.2f%% %7.2f%% %7.2f%%\n", kNames[p], share[0], share[1], 100.0 * ((100.0 - share[1]) / (100.0 - share[0]) - 1.0));
        // The presets as the build plan has them, to a tenth (High Capacity is
        // 7.246 %). Standard is there in
        // its own mode, whose preamble is two symbols shorter.
        const double preset[7] = {5.9, 3.3, 6.2, 7.2, 11.1, 11.1, 7.4}, beacons[7] = {0.2, 0.2, 0.4, 1.0, 1.5, 1.5, 0.25};
        if (p >= 4) {
            double got[2] = {share[0], share[1]};
            if (p == 5) for (int i = 0; i < 2; ++i) {
                const CarrierLinkConfig cfg = configOf(p, kAll[i], 12);
                const AirRate r = airNetRate(cfg.air.plan, 12, kAll[i], false, cfg.air.preamble_long_syms);
                got[i] = 100.0 * static_cast<double>(r.n_pre * r.preamble_samples) / static_cast<double>(r.air_samples);
            }
            check(std::fabs(got[0] - preset[p - 4]) <= 0.051 && std::fabs(got[1] - beacons[p - 4]) <= 0.051, std::string(kNames[p]) + ": the build plan's table");
        }
        if (p < 4) check(std::fabs(share[0] - floor48[p]) < 0.006, std::string(kNames[p]) + ": the plan's share at the full cadence");
        check(share[1] < 1.6 && share[2] == 0.0, std::string(kNames[p]) + ": a beacon takes under 1.6 %");
    }
}

size_t framesFor(const CarrierLinkConfig& cfg, double s) {
    return static_cast<size_t>(std::ceil(s * cfg.ofdm.sample_rate / static_cast<double>(carrierFrameSamples(cfg))));
}

/// From the first sample of a transmission, or from the middle of one, on to
/// well behind the next frame 0.
void tune(size_t plan, bool middle) {
    for (const AirPreambles how : kAll) {
        const CarrierLinkConfig cfg = configOf(plan, how);
        const uint32_t P = cfg.air.preamble_every_frames;
        const uint32_t first = middle ? 16 / P * P : 40 / P * P;
        Air a = send(cfg, first, 64 - first + std::max<size_t>(20, framesFor(cfg, 3.0)));
        addNoise(a.x, 4.0, 48, 100 + plan);
        const size_t from = middle ? a.at[1] + static_cast<size_t>(0.37 * static_cast<double>(carrierFrameSamples(cfg))) : 0;
        whole(std::string(kNames[plan]) + (middle ? ", middle, " : ", start, ") + nameOf(how), listen(configOf(plan, AirPreambles::Beacon), a.x, from));
    }
}

/// From each to each other in mid-stream.
void change(size_t plan) {
    for (const AirPreambles was : kAll)
        for (const AirPreambles then : kAll) {
            if (was == then) continue;
            const CarrierLinkConfig cfg = configOf(plan, was);
            const size_t lock = std::max<size_t>(20, framesFor(cfg, 3.0));
            const uint32_t P = cfg.air.preamble_every_frames, first = static_cast<uint32_t>((128 - lock) % 64 / P * P);
            Air a = send(cfg, first, lock + 40, [&](size_t i, CarrierTx& tx) { if (i == lock) tx.setPreambles(then); });
            addNoise(a.x, 4.0, 48, 200 + plan);
            whole(std::string(kNames[plan]) + ", " + nameOf(was) + " to " + nameOf(then), listen(cfg, a.x, 0));
        }
}

/// The beacon, or the place where none is, under a fade and under a burst.
void beacon(size_t plan) {
    for (const AirPreambles how : kAll)
        for (const bool burst : {false, true}) {
            const CarrierLinkConfig cfg = configOf(plan, how);
            const size_t lock = std::max<size_t>(20, framesFor(cfg, 3.0));
            const uint32_t P = cfg.air.preamble_every_frames, first = static_cast<uint32_t>((128 - lock) % 64 / P * P);
            Air a = send(cfg, first, lock + 48);
            size_t zero = 0;
            while (a.counter[zero] != 0 || zero < lock / 2) ++zero;
            const size_t pre = carrierPreambleSamples(cfg), sym = cfg.ofdm.symbolLength();
            const size_t b = a.at[zero] - pre - sym, e = a.at[zero] + 2 * sym;
            double p = 0.0;
            for (const ComplexSample& v : a.x) p += std::norm(v) / static_cast<double>(a.x.size());
            if (!burst) for (size_t i = b; i < e; ++i) a.x[i] *= 0.03f;
            addNoise(a.x, 4.0, 48, 300 + plan);
            if (burst) {
                std::mt19937_64 rng(plan);
                std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(50.0 * p)));
                for (size_t i = b; i < e; ++i) a.x[i] += ComplexSample(g(rng), g(rng));
            }
            const Heard h = listen(cfg, a.x, 0);
            const std::string s = say(std::string(kNames[plan]) + ", " + nameOf(how) + (burst ? ", burst" : ", fade"), h);
            check(h.st.acquisitions == 1 && h.st.locks_lost == 0 && h.state == CarrierRxState::Locked, "the lock stays: " + s);
            check(h.slip.slips == 0, "no frame is cut in the wrong place: " + s);
            // The cells the damage takes, of those a codeword is spread over: a
            // block, or the depth of the convolutional interleaver. Up to a tenth
            // of them the code makes good; more can take the codewords that lie
            // there, and no other.
            const AirModeInfo info = airModeInfo(48);
            const AirInterleaver il = airInterleaver(cfg.air.plan, info, AirFraming::Broadcast);
            const bool blocks = il.kind == AirInterleaverKind::Block;
            const uint64_t span = blocks ? il.K_b * info.C : il.conv.D_il + info.C;
            const uint64_t hit = (3 + (how == AirPreambles::None ? (pre + sym - 1) / sym : 0)) * cfg.air.plan.data_cells;
            check(il.ok && span > 0, "the mode has an interleaver: " + s);
            if (!il.ok || span == 0) continue;
            const double share = static_cast<double>(hit) / static_cast<double>(span);
            const size_t there = static_cast<size_t>(blocks ? ((hit + span - 1) / span + 1) * il.K_b : (hit + span) / info.C + 2);
            const size_t may = share <= 0.1 ? 0 : there;
            std::printf("    damage %.2f of what a codeword is spread over, %zu codewords lie there\n", share, there);
            check(h.damaged == 0 && h.packets > 0 && h.failed <= may && (may > 0 || h.missing == 0), "no codeword is lost that the code can save: " + s);
        }
}

/// Samples lost across frame 0.
void loss(size_t plan) {
    for (const AirPreambles how : kAll)
        for (const double part : {0.3, 1.4}) {   // of a symbol
            const CarrierLinkConfig cfg = configOf(plan, how);
            const size_t lock = std::max<size_t>(20, framesFor(cfg, 3.0));
            const uint32_t P = cfg.air.preamble_every_frames, first = static_cast<uint32_t>((128 - lock) % 64 / P * P);
            Air a = send(cfg, first, lock + 48);
            size_t zero = 0;
            while (a.counter[zero] != 0 || zero < lock / 2) ++zero;
            const size_t n = static_cast<size_t>(part * static_cast<double>(cfg.ofdm.symbolLength()));
            addNoise(a.x, 4.0, 48, 400 + plan);
            const auto at = a.x.begin() + static_cast<std::ptrdiff_t>(a.at[zero] - n / 2);
            a.x.erase(at, at + static_cast<std::ptrdiff_t>(n));
            const Heard h = listen(cfg, a.x, 0);
            const std::string s = say(std::string(kNames[plan]) + ", " + nameOf(how) + ", " + std::to_string(n) + " samples lost", h);
            check(h.st.acquisitions == 1 && h.st.locks_lost == 0 && h.state == CarrierRxState::Locked, "the lock stays: " + s);
            check(h.damaged == 0 && h.packets > 0, "nothing damaged: " + s);
        }
}

/// A two-layer mode, Mid and Side, across frame 0.
void stereo() {
    uint8_t mode = 0;
    for (int m = 1; m < 256 && mode == 0; ++m)
        if (const LinkMode* l = linkMode(static_cast<uint8_t>(m)))
            if (l->hierarchy != 0 && carrierModeProblem(configOf(6, AirPreambles::Beacon), static_cast<uint8_t>(m)).empty()) mode = static_cast<uint8_t>(m);
    check(mode != 0, "a two-layer mode");
    for (const AirPreambles how : kAll) {
        const CarrierLinkConfig cfg = configOf(6, how, mode);
        ComplexBuf x;
        CarrierTx tx(cfg);
        tx.restart({5, 40 / cfg.air.preamble_every_frames * cfg.air.preamble_every_frames});
        for (size_t i = 0; i < 80; ++i) tx.emitFrame(x);
        addNoise(x, 16.0, mode, 7);
        const Heard h = listen(cfg, x, 0);
        const std::string s = say("two layers, " + std::string(nameOf(how)), h);
        check(h.st.acquisitions == 1 && h.st.locks_lost == 0, "one lock: " + s);
        for (int l = 0; l < 2; ++l)
            check(h.st.layer[l].decoded > 0 && h.st.layer[l].failed == 0 && h.st.layer[l].lost == 0, "layer " + std::to_string(l) + " whole: " + s);
    }
}

/// A signal with next to no noise in it, on carriers with few pilots, up to a
/// passband and down again as the tools do it, and one symbol of silence after
/// its last frame. The pilots tell at once at every frame whether a preamble
/// stands before it. Weighed by a noise that small, one or two of them spoke
/// for all and told nothing: most frames waited for a preamble's length of the
/// samples behind them, and the last one never came out.
void clean() {
    struct Carrier { uint32_t rate; float center, bw; };
    for (const Carrier& c : {Carrier{8000, 1500.f, 2400.f}, Carrier{8000, 1500.f, 2700.f}, Carrier{12000, 1500.f, 2400.f}})
        for (const uint8_t mode : {uint8_t{8}, uint8_t{21}, uint8_t{33}}) {
            OFDMParams o;
            o.sample_rate = c.rate;
            o.fft_size = 256;
            o.pilot_spacing = 8;
            o.target_bw_hz = c.bw;
            CarrierModes m;
            m.declared = {mode};
            CarrierLinkConfig cfg = makeCarrierLinkConfig(o, m);
            cfg.tx_mode = mode;
            const size_t frames = 25;
            Air a = send(cfg, 0, frames);
            a.x.insert(a.x.end(), cfg.ofdm.symbolLength(), ComplexSample(0.f, 0.f));
            constexpr size_t kTaps = 129;
            IQUpconverter up(c.rate, c.center);
            IQDownconverter down(c.rate, c.center, 0.6f * c.bw, kTaps);
            std::vector<float> pass;
            up.upconvert(a.x, pass);
            pass.insert(pass.end(), (kTaps - 1) / 2, 0.f);
            ComplexBuf y;
            down.downconvert(pass.data(), pass.size(), y);
            const Heard h = listen(cfg, y, 0);
            const std::string s = std::to_string(static_cast<int>(c.bw)) + " Hz at " + std::to_string(c.rate) + ", mode " + std::to_string(mode);
            whole(s, h);
            check(h.slip.places_none == frames - 1, "the pilots tell at every frame after the first: " + s);
            check(h.frames == frames, "the last frame comes out: " + s);
        }
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    const size_t plan = argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 0;
    if (plan >= pilotstart::kPlans) return 2;
    if (what == "capacity") capacity();
    else if (what == "start") tune(plan, false);
    else if (what == "middle") tune(plan, true);
    else if (what == "change") change(plan);
    else if (what == "beacon") beacon(plan);
    else if (what == "loss") loss(plan);
    else if (what == "clean") clean();
    else if (what == "stereo") stereo();
    else return 2;
    std::printf("%s %zu: %s\n", what.c_str(), plan, g_failures == 0 ? "PASS" : "FAILED");
    return g_failures == 0 ? 0 : 1;
}
