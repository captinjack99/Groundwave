/**
 * @file service_descriptor_test.cpp
 * @brief The service descriptor (service_descriptor.hpp): its bytes, what the
 *        reader makes of broken ones, and its way from a CarrierTx to a
 *        CarrierRx on every factory preset, with what it takes of the payload.
 */
#include "air_test_signal.hpp"
#include "app_state.hpp"
#include "carrier_link.hpp"
#include "link_rate.hpp"
#include "service_descriptor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;

void check(bool ok, const std::string& what) {
    if (ok) return;
    ++g_failures;
    std::printf("  FAIL: %s\n", what.c_str());
}

ServiceStream stream(uint8_t id, ServiceForm form, bool voice, float ms, const char* name) {
    ServiceStream s;
    s.id = id;
    s.form = form;
    s.voice = voice;
    s.frame_ms = ms;
    s.name = name;
    return s;
}

ServiceDescriptor twoStreams() {
    ServiceDescriptor d;
    d.station = "Hilltop Radio 88.7";
    d.streams = {stream(0, ServiceForm::MidSide, false, 20.f, "Main"),
                 stream(3, ServiceForm::Mono, true, 60.f, "News")};
    return d;
}

ServiceDescriptor fullHouse() {
    ServiceDescriptor d;
    d.station = std::string(kServiceNameBytes, 's');
    for (uint8_t i = 0; i < kServiceMaxStreams; ++i)
        d.streams.push_back(stream(i, static_cast<ServiceForm>(i % 3), i % 2 == 1, 20.f, ""));
    for (ServiceStream& s : d.streams) s.name = std::string(kServiceNameBytes, static_cast<char>('a' + s.id));
    return d;
}

void testBytes() {
    std::printf("[the bytes, and back]\n");
    ServiceDescriptorWriter w;
    check(w.next().empty() && w.longest() == 0, "nothing to say, no message");
    ServiceDescriptor small;
    small.station = "Ab";
    small.streams = {stream(5, ServiceForm::MidSide, true, 40.f, "C")};
    check(w.set(small), "taken");
    std::vector<uint8_t> m = w.next();
    const std::vector<uint8_t> want = {0x02, 0x12, w.tag(), 0xB4, 0x80, 0xE2, 'A', 'b', 0xA1, 'C'};
    check(m == want, "the documented bytes");
    check(w.longest() == want.size(), "their number is known ahead");

    for (const ServiceDescriptor& d : {small, twoStreams(), fullHouse()}) {
        ServiceDescriptorReader r;
        check(w.set(d) && w.descriptor() == d, "taken as given");
        m = w.next();
        check(m.size() <= kServiceMaxBytes, "no longer than the longest");
        check(r.take(m.data(), m.size()) == ServiceStatus::Ok && r.heard() && r.descriptor() == d, "read back whole");
        const uint64_t rev = r.revision();
        check(r.take(m.data(), m.size()) == ServiceStatus::Ok && r.revision() == rev, "again: nothing is new");
        r.clear();
        check(!r.heard() && r.descriptor().empty() && r.revision() > rev, "forgotten");
    }
    check(w.set(fullHouse()) && w.next().size() == kServiceMaxBytes, "the longest is reached");

    ServiceDescriptor bad = twoStreams();
    bad.streams[1].id = 0;
    check(!w.set(bad), "a stream twice is refused");
    bad.streams[1].id = 7;
    check(!w.set(bad), "stream 7 is refused");
    bad = twoStreams();
    bad.streams[0].frame_ms = 30.f;
    check(!w.set(bad), "30 ms is refused");
    check(w.descriptor() == fullHouse(), "a refusal changes nothing");
}

void testTurns() {
    std::printf("[names in turn where a message has to be short]\n");
    ServiceDescriptorWriter w;
    check(w.set(fullHouse()), "taken");
    ServiceDescriptorReader r;
    size_t n = 0, longest = 0;
    while (!(r.heard() && r.descriptor() == fullHouse()) && n < 20) {
        const std::vector<uint8_t> m = w.next(40);
        longest = std::max(longest, m.size());
        check(r.take(m.data(), m.size()) == ServiceStatus::Ok, "a short message is read");
        check(r.descriptor().streams.size() == kServiceMaxStreams, "every message has every stream");
        ++n;
    }
    check(n == 8, "eight names in eight messages (" + std::to_string(n) + ")");
    check(longest == w.longest(40) && longest == 49, "one name each (" + std::to_string(longest) + ")");

    ServiceDescriptor other = fullHouse();
    other.streams[2].name.clear();
    const uint8_t was = w.tag();
    check(w.set(other) && w.tag() != was, "another content, another tag");
    const std::vector<uint8_t> m = w.next(40);
    check(r.take(m.data(), m.size()) == ServiceStatus::Ok && r.descriptor().streams[2].name.empty() &&
              r.descriptor().streams[4].name.empty(), "names of before go with the old tag");
}

void testNames() {
    std::printf("[names]\n");
    check(cleanServiceName("  Radio \xC3\x89ole ") == "Radio \xC3\x89ole", "blanks at the ends go, letters stay");
    check(cleanServiceName("a\x1b[31m\n\tb\x7f\xC2\x85") == "a[31mb", "control characters go");
    check(cleanServiceName("a\xE2\x80\xAE" "b\xE2\x81\xA6") == "ab", "marks that turn the text go");
    check(cleanServiceName("a\xC0\xAF\xED\xA0\x80\xF5\x80\xFF" "b") == "ab", "what is not UTF-8 goes");
    std::string e;
    for (int i = 0; i < 20; ++i) e += "\xC3\xA9";
    check(cleanServiceName(e).size() == 30, "cut between characters");
    check(cleanServiceName(std::string("a\0b", 3)) == "ab", "a zero byte goes");
}

void testBroken() {
    std::printf("[broken messages]\n");
    ServiceDescriptorWriter w;
    check(w.set(twoStreams()), "taken");
    const std::vector<uint8_t> good = w.next();
    ServiceDescriptorReader r;
    check(r.take(nullptr, 5) == ServiceStatus::BadLength && r.take(good.data(), 0) == ServiceStatus::BadLength, "nothing");
    // Every length: whole at the ends of names, else refused.
    size_t whole = 0;
    for (size_t n = 1; n < good.size(); ++n) {
        ServiceDescriptorReader one;
        const std::vector<uint8_t> cut(good.begin(), good.begin() + static_cast<std::ptrdiff_t>(n));
        const ServiceStatus s = one.take(cut.data(), cut.size());
        check(s == ServiceStatus::Ok || s == ServiceStatus::BadLength, "a cut message is short");
        check(one.heard() == (s == ServiceStatus::Ok), "and is taken whole or not at all");
        if (s == ServiceStatus::Ok) ++whole;
    }
    check(whole == 3, "three cuts fall between names (" + std::to_string(whole) + ")");

    check(r.take(good.data(), good.size()) == ServiceStatus::Ok, "the good one");
    const uint64_t rev = r.revision();
    std::vector<uint8_t> m = good;
    m[1] = static_cast<uint8_t>((m[1] & 0x0F) | 0x20);
    check(r.take(m.data(), m.size()) == ServiceStatus::UnknownVersion, "a later version");
    m = good; m[0] = 0x01;
    check(r.take(m.data(), m.size()) == ServiceStatus::UnknownType, "another type");
    m = good; m[3] = 0xE0;
    check(r.take(m.data(), m.size()) == ServiceStatus::BadField, "stream 7");
    m = good; m[3] |= 0x18;
    check(r.take(m.data(), m.size()) == ServiceStatus::BadField, "a form that is not known");
    m = good; m[4] = 0xC0;
    check(r.take(m.data(), m.size()) == ServiceStatus::BadField, "a packet length that is not known");
    m = good; m[5] = m[3];
    check(r.take(m.data(), m.size()) == ServiceStatus::BadField, "a stream twice");
    m = good; m.push_back(0x21); m.push_back('x');
    check(r.take(m.data(), m.size()) == ServiceStatus::BadField, "a name for a stream that is not there");
    check(r.revision() == rev && r.descriptor() == twoStreams(), "none of them changed anything");
    m = good; m[1] |= 1; m[3] |= 3; m[4] |= 0x1F; m.push_back(0x00);
    for (int i = 0; i < 1800; ++i) m.push_back(static_cast<uint8_t>(i));
    check(r.take(m.data(), m.size()) == ServiceStatus::Ok && r.descriptor() == twoStreams() && r.revision() == rev,
          "bits and bytes of later use are ignored");

    std::mt19937 rng(20261227);
    size_t taken = 0;
    for (int k = 0; k < 300000; ++k) {
        std::vector<uint8_t> x;
        if (k % 2 == 0) {   // noise behind a good start
            x.resize(3 + rng() % (k % 100 == 0 ? 2044u : 60u));
            for (uint8_t& b : x) b = static_cast<uint8_t>(rng());
            x[0] = kServiceDescriptorType;
            x[1] = static_cast<uint8_t>(0x10 | (rng() % 16));
        } else {            // a good one with a few bits turned
            x = good;
            for (unsigned i = 1 + rng() % 4; i > 0; --i) x[rng() % x.size()] ^= static_cast<uint8_t>(1u << (rng() % 8));
        }
        if (r.take(x.data(), x.size()) != ServiceStatus::Ok) continue;
        ++taken;
        const ServiceDescriptor& d = r.descriptor();
        bool sane = d.streams.size() <= kServiceMaxStreams && d.station == cleanServiceName(d.station);
        for (const ServiceStream& s : d.streams)
            sane = sane && s.id <= 6 && static_cast<unsigned>(s.form) <= 2 && s.name == cleanServiceName(s.name) &&
                   s.frame_ms >= 2.5f && s.frame_ms <= 60.f;
        if (!sane) { check(false, "a random message left something out of range"); break; }
    }
    std::printf("  300000 random messages, %zu readable\n", taken);
}

// Two streams of packets as full as the link takes them, and the descriptor.
void testLink() {
    std::printf("[on the air, on every preset]\n");
    std::printf("  %-26s %8s %7s %8s %8s %8s | %7s %8s %7s\n", "preset", "bytes/s", "message", "every s",
                "share %", "holds ms", "7 full", "every s", "share %");
    AppState state;
    for (size_t p = 0; p < state.presets.size(); ++p) {
        const PresetConfig& preset = state.presets[p];
        if (!preset.valid) continue;
        CarrierLinkConfig cfg;
        const LinkRate lr = carrierLinkRate(presetRateInputs(state, preset), 0, &cfg);
        check(lr.refusal.empty(), std::string(preset.name) + ": " + lr.refusal);
        if (!lr.refusal.empty()) continue;
        const double rate = layerNetBitrate(cfg, cfg.tx_mode, 0) / 8.0;
        CarrierTx tx(cfg);
        CarrierRx rx(cfg);
        check(tx.setDescriptor(fullHouse()), "taken");
        const CarrierDescriptorPlan full = tx.descriptorPlan();
        const ServiceDescriptor want = twoStreams();
        check(tx.setDescriptor(want), "taken");
        const CarrierDescriptorPlan plan = tx.descriptorPlan();
        std::printf("  %-26s %8.0f %7zu %8.2f %8.2f %8.0f | %7zu %8.2f %7.2f\n", preset.name, rate, plan.air_bytes,
                    plan.seconds, 100.0 * plan.share, 1000.0 * static_cast<double>(plan.air_bytes) / rate,
                    full.air_bytes, full.seconds, 100.0 * full.share);
        for (const CarrierDescriptorPlan& q : {plan, full})
            check(q.share <= kDescriptorMostShare + 1e-9 && q.seconds >= kDescriptorEverySeconds,
                  "at most 1 % of the payload, at most one a second");

        const double fs = static_cast<double>(cfg.ofdm.sample_rate);
        const double most = std::max(8.0, 3.0 * plan.seconds);
        double t = 0.0, first = -1.0, whole = -1.0;
        size_t sent = 0, came = 0, wrong = 0;
        while (t < most) {
            while (tx.queuedBytes() < 2 * tx.framePayloadBytes() + 200) {
                const uint8_t id = sent % 2 ? 3 : 0;
                std::vector<uint8_t> data(50, static_cast<uint8_t>(sent));
                if (!tx.push(id, data.data(), data.size())) { check(false, "a packet is refused"); break; }
                ++sent;
            }
            ComplexBuf x;
            tx.emitFrame(x);
            rx.process(x.data(), x.size());
            t += static_cast<double>(x.size()) / fs;
            LinkPacket got;
            while (rx.pop(got)) {
                if ((got.stream != 0 && got.stream != 3) || got.data.size() != 50) ++wrong;
                ++came;
            }
            if (first < 0.0 && rx.service().heard()) first = t;
            if (whole < 0.0 && rx.service().descriptor() == want) whole = t;
        }
        const CarrierTxStats& st = tx.stats();
        const double share = static_cast<double>(st.descriptor_bytes) / static_cast<double>(st.payload_bytes);
        check(first >= 0.0 && whole >= 0.0, std::string(preset.name) + ": the listener reads it");
        check(wrong == 0 && came > 0, std::string(preset.name) + ": no service message among the packets");
        check(rx.stats().descriptors_ignored == 0, "none is broken");
        check(st.descriptors >= 2, "it comes again");
        std::printf("  %-26s read after %.2f s, whole after %.2f s; %llu messages in %.0f s, %.2f %%\n", "", first,
                    whole, static_cast<unsigned long long>(st.descriptors), t, 100.0 * share);
        rx.reset();
        check(!rx.service().heard(), "a receiver that starts again has heard nothing");
    }
}

// The SSB and FM channel plans are not presets; the same figures for them.
void testPlans() {
    std::printf("[what it takes on the measured plans]\n");
    for (const airtest::Plan& pl : airtest::measuredPlans())
        for (const uint8_t mode : {uint8_t{8}, uint8_t{12}, uint8_t{48}}) {
            CarrierModes m;
            m.declared = {mode};
            const CarrierLinkConfig cfg = makeCarrierLinkConfig(pl.p, m);
            if (!carrierModeProblem(cfg, mode).empty()) continue;
            ServiceDescriptorWriter one, all;
            check(one.set(twoStreams()) && all.set(fullHouse()), "taken");
            const CarrierDescriptorPlan a = carrierDescriptorPlan(cfg, mode, one), b = carrierDescriptorPlan(cfg, mode, all);
            std::printf("  %-10s %-14s %6.0f bytes/s: %3zu bytes every %5.2f s, %.2f %%; full %3zu every %5.2f s, %.2f %%\n",
                        pl.name, linkModeName(mode).c_str(), layerNetBitrate(cfg, mode, 0) / 8.0, a.air_bytes, a.seconds,
                        100.0 * a.share, b.air_bytes, b.seconds, 100.0 * b.share);
            check(a.share <= kDescriptorMostShare + 1e-9 && b.share <= kDescriptorMostShare + 1e-9, "at most 1 %");
        }
}

// The plan's time between two messages is the time they take on the air,
// whatever preambles the station sends.
void testPlannedTime() {
    std::printf("[planned and sent]\n");
    const auto state = std::make_unique<AppState>();
    for (const int slot : {0, 1, 3})
        for (const AirPreambles how : {AirPreambles::Cadence, AirPreambles::Beacon, AirPreambles::None}) {
            CarrierLinkConfig cfg;
            LinkRateInputs in = presetRateInputs(*state, state->presets[static_cast<size_t>(slot)]);
            in.frame.preambles = how;
            check(carrierLinkRate(in, 0, &cfg).refusal.empty(), "the preset runs");
            CarrierTx tx(cfg);
            check(tx.setDescriptor(fullHouse()), "taken");
            const CarrierDescriptorPlan plan = tx.descriptorPlan();
            const uint64_t frames = 64ull * plan.every_frames;
            ComplexBuf x;
            uint64_t samples = 0;
            const uint64_t before = tx.stats().descriptors;
            for (uint64_t i = 0; i < frames; ++i) { x.clear(); tx.emitFrame(x); samples += x.size(); }
            const uint64_t sent = tx.stats().descriptors - before;
            const double every = static_cast<double>(samples) / cfg.ofdm.sample_rate / 64.0;
            std::printf("  preset %d, preambles %d: %llu messages, planned every %.3f s, sent every %.3f s\n", slot,
                        static_cast<int>(how), static_cast<unsigned long long>(sent), plan.seconds, every);
            check(sent >= 63 && sent <= 65 && std::abs(every / plan.seconds - 1.0) < 0.002, "as planned");
        }
}

// The announcement of a mode change goes ahead of the descriptor, and both come.
void testBesideChange() {
    std::printf("[beside a mode change]\n");
    AppState state;
    CarrierLinkConfig cfg;
    LinkRateInputs in = presetRateInputs(state, state.presets[1]);
    check(carrierLinkRate(in, 0, &cfg).refusal.empty(), "the preset runs");
    const uint8_t from = cfg.tx_mode, to = from == 12 ? uint8_t{8} : uint8_t{12};
    CarrierModes modes;
    modes.declared = {from, to};
    cfg = makeCarrierLinkConfig(cfg.ofdm, modes);
    cfg.tx_mode = from;
    uint64_t copies[2] = {};
    for (int with = 0; with < 2; ++with) {
        CarrierTx tx(cfg);
        CarrierRx rx(cfg);
        tx.setAnnounce(true);
        if (with) check(tx.setDescriptor(twoStreams()), "taken");
        std::vector<uint8_t> data(60, 1);
        size_t frames = 0;
        for (; frames < 4 * kAirSuperframeFrames; ++frames) {
            if (frames == 20) check(tx.setMode(to), "the change is taken");
            if (with && frames == 70) {   // in the middle of the announcement
                ServiceDescriptor d = twoStreams();
                d.streams[1].name = "Weather";
                check(tx.setDescriptor(d), "a new name");
            }
            while (tx.queuedBytes() < 2 * tx.framePayloadBytes() + 200) tx.push(1, data.data(), data.size());
            ComplexBuf x;
            tx.emitFrame(x);
            rx.process(x.data(), x.size());
            LinkPacket got;
            while (rx.pop(got)) {}
        }
        copies[with] = tx.stats().change_copies;
        check(tx.mode() == to && rx.stats().changes_told == 1 && rx.stats().changes_followed == 1,
              "the listener is told and follows");
        if (with) check(rx.service().heard() && rx.service().descriptor().streams[1].name == "Weather", "and has the new name");
    }
    check(copies[0] == copies[1] && copies[0] > 0, "as many copies of the announcement with a descriptor as without (" +
                                                       std::to_string(copies[0]) + ", " + std::to_string(copies[1]) + ")");
}

} // namespace

int main() {
    testBytes();
    testPlannedTime();
    testTurns();
    testNames();
    testBroken();
    testLink();
    testPlans();
    testBesideChange();
    std::printf(g_failures ? "%d FAILED\n" : "all passed\n", g_failures);
    return g_failures ? 1 : 0;
}
