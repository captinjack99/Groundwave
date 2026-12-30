/**
 * @file stereo_send_test.cpp
 * @brief A stereo source stays left and right up to the encoder and goes on
 *        the air in stereo when the stream's rate allows: music as an Opus
 *        stereo packet, voice as a Side and a Mid packet.
 *
 * No sound device is opened: capture runs on the null backend, and the
 * engine's capture is fed through its ring.
 */
#include "audio_engine.hpp"
#include "data_bridge.hpp"
#include "app_state.hpp"
#include "stereo_form.hpp"

#include <QCoreApplication>
#include <QObject>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace gw {

/** The engine's sources and packetizing, without its processing thread. */
struct EngineLinkPeer {
    static MultiStreamCoordinator& streams(AudioEngine& e) { return e.streams_; }
    static void setStream(AudioEngine& e, size_t id, const StreamConfig& sc) {
        e.tx_streams_[id] = sc;
        e.streams_.configureStream(id, sc);
    }
    static void pump(AudioEngine& e, double seconds) { e.pumpAudioSources(seconds, 0xFFFFFFFFu); }
    /** A capture of `channels` per frame on the device of `sc`, holding `x`. */
    static void capture(AudioEngine& e, const StreamConfig& sc, uint32_t channels,
                        const std::vector<float>& x) {
        AudioEngine::MicCapture mc;
        mc.ring = std::make_unique<RingBuffer>(x.size() + 16);
        mc.ring->write(x.data(), x.size());
        mc.channels = channels;
        e.mic_captures_.erase(AudioEngine::micKey(sc));
        e.mic_captures_.emplace(AudioEngine::micKey(sc), std::move(mc));
    }
};

} // namespace gw

using namespace gw;

namespace {

int failures = 0;

void check(bool ok, const std::string& what) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what.c_str());
    if (!ok) ++failures;
}

constexpr double kPi = 3.14159265358979323846;

/** Amplitude of `hz` in one channel of an interleaved 48 kHz signal. */
double tone(const std::vector<float>& x, unsigned channels, unsigned channel,
            double hz, size_t first, size_t frames) {
    double re = 0.0, im = 0.0;
    for (size_t i = 0; i < frames; ++i) {
        const double v = x[(first + i) * channels + channel];
        const double a = 2.0 * kPi * hz * static_cast<double>(i) / 48000.0;
        re += v * std::cos(a);
        im += v * std::sin(a);
    }
    return 2.0 * std::sqrt(re * re + im * im) / static_cast<double>(frames);
}

double db(double a, double b) { return 20.0 * std::log10((a + 1e-20) / (b + 1e-20)); }

bool stereoBit(const std::vector<uint8_t>& p) { return !p.empty() && (p[0] & 0x04) != 0; }

struct Tapped {
    std::vector<std::vector<uint8_t>> packets;
    std::vector<PacketRole> roles;     // of each packet
    std::vector<float> pcm;            // of each Opus frame, once
    unsigned channels = 0;
};
using Taps = std::array<Tapped, MAX_STREAMS>;

void tapInto(MultiStreamCoordinator& c, Taps& taps) {
    c.setEncoderTapForTest([&taps](uint8_t id, const float* pcm, size_t frames, unsigned ch,
                                   const uint8_t* p, size_t n, PacketRole role) {
        Tapped& t = taps[id];
        t.channels = ch;
        if (role != PacketRole::Side) t.pcm.insert(t.pcm.end(), pcm, pcm + frames * ch);
        t.packets.emplace_back(p, p + n);
        t.roles.push_back(role);
    });
}

void drain(MultiStreamCoordinator& c) {
    c.encodeIntoPackets([](size_t, size_t) { return true; },
                        [](uint8_t, const uint8_t*, size_t) { return true; },
                        [](uint8_t, const StereoFrame&, double) { return true; });
}

/** Every Opus frame of the last `frames` went out as a Side and then its Mid. */
bool lastArePairs(const Tapped& t, size_t frames) {
    if (t.roles.size() < 2 * frames) return false;
    for (size_t i = t.roles.size() - 2 * frames; i < t.roles.size(); i += 2)
        if (t.roles[i] != PacketRole::Side || t.roles[i + 1] != PacketRole::Mid) return false;
    return true;
}

StreamConfig stream(uint8_t channels, uint32_t bps, OpusApplication app = OpusApplication::Audio) {
    StreamConfig sc;
    sc.enabled = true;
    sc.channels = channels;
    sc.bitrate_bps = bps;
    sc.app = app;
    return sc;
}

/** Left 1000 Hz, right 1500 Hz (or right = left), 20 ms at a time. */
void feed(MultiStreamCoordinator& c, size_t id, double seconds, size_t& n, bool same = false) {
    std::vector<float> x(2 * 960);
    for (int f = 0; f < static_cast<int>(std::lround(seconds * 50.0)); ++f) {
        for (size_t i = 0; i < 960; ++i, ++n) {
            const double t = static_cast<double>(n) / 48000.0;
            x[2 * i] = static_cast<float>(0.4 * std::sin(2 * kPi * 1000.0 * t));
            x[2 * i + 1] = same ? x[2 * i]
                                : static_cast<float>(0.4 * std::sin(2 * kPi * 1500.0 * t));
        }
        c.pushTX(id, x.data(), x.size());
        drain(c);
    }
}

void testRules() {
    std::printf("\n=== the rule ===\n");
    using F = StereoForm;
    check(chooseStereoForm(false, 20, 24000) == F::OpusStereo && chooseStereoForm(false, 20, 23999) == F::Mono &&
          chooseStereoForm(false, 10, 27999) == F::Mono && chooseStereoForm(false, 10, 28000) == F::OpusStereo,
          "music: stereo from 24 kb/s, 28 with 10 ms packets");
    check(chooseStereoForm(true, 20, 16000) == F::MidSide && chooseStereoForm(true, 20, 15999) == F::Mono &&
          chooseStereoForm(true, 10, 18000) == F::MidSide && chooseStereoForm(true, 10, 17999) == F::Mono,
          "voice: Mid and Side from 16 kb/s, 18 with 10 ms packets");
    check(chooseStereoForm(true, 20, 128000) == F::MidSide && chooseStereoForm(true, 20, 510000) == F::MidSide,
          "voice is Mid and Side at every higher rate");
    check(chooseStereoForm(true, 20, 14000, F::MidSide) == F::MidSide &&
          chooseStereoForm(true, 20, 13999, F::MidSide) == F::Mono,
          "a pair stays a pair down to 2 kb/s below the limit");
    check(chooseStereoForm(true, 20, 6000, F::Mono, true) == F::MidSide &&
          chooseStereoForm(false, 20, 6000, F::Mono, true) == F::MidSide &&
          chooseStereoForm(false, 20, 5999, F::MidSide, true) == F::Mono,
          "with a layer for the Side: voice and music are pairs whenever 6 kb/s are left for it");
    check(chooseStereoForm(false, 20, 22000, F::OpusStereo) == F::OpusStereo &&
          chooseStereoForm(false, 20, 21999, F::OpusStereo) == F::Mono,
          "a stereo stream stays in stereo down to 2 kb/s below the limit");
}

void testCaptureRing() {
    std::printf("\n=== capture ===\n");
    const float four[8] = {0.1f, 0.2f, 0.9f, 0.9f, 0.3f, 0.4f, 0.9f, 0.9f};
    RingBuffer r(64);
    float out[16] = {};
    check(ringWriteCapture(r, four, 2, 4, 2) == 2 && r.read(out, 16) == 4 && out[0] == 0.1f &&
              out[1] == 0.2f && out[2] == 0.3f && out[3] == 0.4f,
          "two channels of a four-channel device are its channels 1 and 2");
    check(ringWriteCapture(r, four, 2, 2, 1) == 2 && r.read(out, 16) == 2 &&
              out[0] == 0.5f * (0.1f + 0.2f),
          "a one-channel ring takes the mean");
    RingBuffer small(8);
    std::vector<float> many(64, 0.25f);
    const size_t wrote = ringWriteCapture(small, many.data(), 32, 2, 2);
    check(wrote < 32 && small.available() == 2 * wrote, "a full ring never splits a frame");

    HWAudioDevice dev;
    RingBuffer ring(1 << 18);
    if (!dev.initNullBackend()) {
        check(false, "the null audio backend opens");
        return;
    }
    HWAudioConfig cfg;
    check(dev.startCaptureOnly(ring, cfg, 2) && dev.captureRingChannels() == 2,
          "a capture asked for two channels runs with two");
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    dev.stop();
    check(ring.available() > 0 && ring.available() % 2 == 0, "it delivers whole frames");
    check(dev.startCaptureOnly(ring, cfg) && dev.captureRingChannels() == 1,
          "a capture asked for one channel runs with one");
    dev.stop();
}

void testEncoding() {
    std::printf("\n=== the form on the air ===\n");
    for (OpusApplication app : {OpusApplication::Audio, OpusApplication::VoIP}) {
        const bool voice = app == OpusApplication::VoIP;
        const std::string name = voice ? "voice" : "music";
        MultiStreamCoordinator c;
        Taps taps;
        tapInto(c, taps);
        c.configureStream(0, stream(2, 64000, app));
        size_t n = 0;
        feed(c, 0, 2.0, n);
        const Tapped& t = taps[0];
        size_t stereo = 0;
        for (const auto& p : t.packets) stereo += stereoBit(p);
        if (voice) {
            check(t.packets.size() == 200 && lastArePairs(t, 100) && stereo == 0,
                  name + " at 64 kb/s: every frame is a Side and then its Mid, each coded in one channel");
            size_t most = 0;
            for (size_t i = 0; i + 1 < t.packets.size(); i += 2)
                most = std::max(most, t.packets[i].size() + t.packets[i + 1].size());
            check(most + kPacketOverheadBytes == 160,
                  "the two packets and the second header take what one packet of 64 kb/s takes (" +
                      std::to_string(most) + " bytes)");
        } else {
            check(stereo == 100 && t.packets.size() == 100,
                  name + " at 64 kb/s: every packet is coded in stereo");
        }

        OpusConfig dc;
        dc.channels = voice ? 1 : 2;
        dc.bitrate = 64000;
        dc.sample_rate = 48000;
        OpusAudioDecoder dec(dc), side_dec(dc);
        std::vector<float> all, pcm, side;
        for (size_t i = 0; i < t.packets.size(); ++i) {
            if (t.roles[i] == PacketRole::Side) {
                side_dec.decode(t.packets[i].data(), t.packets[i].size(), side);
                continue;
            }
            const size_t got = dec.decode(t.packets[i].data(), t.packets[i].size(), pcm);
            for (size_t k = 0; k < got; ++k) {
                const bool pair = voice && k < side.size();
                all.push_back(pair ? pcm[k] + side[k] : pcm[2 * k]);
                all.push_back(pair ? pcm[k] - side[k] : pcm[2 * k + 1]);
            }
        }
        const std::vector<float>& in = t.pcm;
        check(t.channels == 2 && in.size() == 2 * 96000 &&
                  tone(in, 2, 0, 1000, 0, 48000) > 0.39 && tone(in, 2, 1, 1500, 0, 48000) > 0.39 &&
                  tone(in, 2, 0, 1500, 0, 48000) < 1e-4 && tone(in, 2, 1, 1000, 0, 48000) < 1e-4,
              name + ": the encoder is fed left as left and right as right");
        // The second second: a voice encoder with loss protection needs most of the first one to
        // settle on steady tones.
        const bool whole = all.size() == 2 * 96000;
        const double into_l = whole
            ? db(tone(all, 2, 0, 1500, 48000, 38400), tone(all, 2, 0, 1000, 48000, 38400)) : 0.0;
        const double into_r = whole
            ? db(tone(all, 2, 1, 1000, 48000, 38400), tone(all, 2, 1, 1500, 48000, 38400)) : 0.0;
        char m[120];
        std::snprintf(m, sizeof(m), ": decoded left is left and right is right (%.1f and %.1f dB)", into_l, into_r);
        check(into_l < -20 && into_r < -20, name + m);
        const std::string says = streamSentText(c.sendState(0));
        check(says == (voice ? "Mid 31.2 + Side 31.2 kb/s" : "Stereo 64.0 kb/s"), "the panel says " + says);
    }

    MultiStreamCoordinator c;
    Taps taps;
    tapInto(c, taps);
    size_t n = 0;
    auto at = [&](uint32_t bps, bool want, const char* what) {
        c.configureStream(0, stream(2, bps));
        feed(c, 0, 0.2, n);
        check(stereoBit(taps[0].packets.back()) == want &&
                  (c.sendState(0).form == StereoForm::OpusStereo) == want, what);
    };
    at(16000, false, "16 kb/s: sent as mono");
    check(streamSentText(c.sendState(0)) == "Sent as mono: needs 24 kb/s", "the panel says what it needs");
    at(23000, false, "23 kb/s from mono: still mono");
    at(30000, true, "30 kb/s: stereo");
    at(23000, true, "23 kb/s from stereo: stays stereo");
    at(21000, false, "21 kb/s: mono");
    at(23000, false, "23 kb/s again from mono: mono");
    at(24000, true, "24 kb/s: stereo");

    // A change of rate without a new codec takes effect with the next packet.
    c.configureStream(0, stream(2, 64000));
    feed(c, 0, 0.1, n);
    const size_t before = taps[0].packets.size();
    c.allocateBudget(16000);
    feed(c, 0, 0.1, n);
    check(stereoBit(taps[0].packets[before - 1]) && !stereoBit(taps[0].packets.back()),
          "a lower rate on a running stream turns it to mono at a packet boundary");

    // The same for voice.
    auto voiceAt = [&](uint32_t bps, bool want, const char* what) {
        c.configureStream(0, stream(2, bps, OpusApplication::VoIP));
        feed(c, 0, 0.2, n);
        const bool pairs = lastArePairs(taps[0], 10);
        check(want ? pairs && c.sendState(0).form == StereoForm::MidSide
                   : taps[0].roles.back() == PacketRole::Ordinary && !stereoBit(taps[0].packets.back()) &&
                         c.sendState(0).form == StereoForm::Mono, what);
    };
    voiceAt(12000, false, "voice at 12 kb/s: sent as mono");
    check(streamSentText(c.sendState(0)) == "Sent as mono: needs 16 kb/s", "the panel says what voice needs");
    voiceAt(15000, false, "15 kb/s from mono: still mono");
    voiceAt(16000, true, "16 kb/s: Mid and Side");
    voiceAt(15000, true, "15 kb/s from a pair: stays a pair");
    voiceAt(13000, false, "13 kb/s: mono");
    c.configureStream(0, stream(2, 32000, OpusApplication::VoIP));
    feed(c, 0, 0.1, n);
    const bool pair_first = lastArePairs(taps[0], 5);
    const size_t pairs_to = taps[0].roles.size();
    c.allocateBudget(12000);
    feed(c, 0, 0.1, n);
    bool whole = pair_first && taps[0].roles.size() == pairs_to + 5;
    for (size_t i = pairs_to; whole && i < taps[0].roles.size(); ++i)
        whole = taps[0].roles[i] == PacketRole::Ordinary;
    check(whole, "a lower rate on a running pair turns it to mono, with no half of a pair");

    // A one-channel source on a stereo stream.
    c.configureStream(0, stream(2, 48000));
    feed(c, 0, 4.0, n, true);
    check(!c.sendState(0).source_mono, "4 s of equal channels: not yet called mono");
    feed(c, 0, 1.2, n, true);
    check(c.sendState(0).source_mono && stereoBit(taps[0].packets.back()) &&
              streamSentText(c.sendState(0)) == "Source is mono",
          "5 s of equal channels: the source is mono, the stream stays in stereo");
    feed(c, 0, 0.1, n);
    check(!c.sendState(0).source_mono, "different channels end that");
}

// The sender leaves out a Side that would come too late, and counts for that what still waits behind a frame.
void testWaitingAudio() {
    MultiStreamCoordinator c;
    c.configureStream(0, stream(2, 64000, OpusApplication::VoIP));
    std::vector<float> x(2 * 960 * 5);
    for (size_t i = 0; i < x.size() / 2; ++i) {
        const double t = static_cast<double>(i) / 48000.0;
        x[2 * i]     = static_cast<float>(0.4 * std::sin(2 * kPi * 1000.0 * t));
        x[2 * i + 1] = static_cast<float>(0.4 * std::sin(2 * kPi * 1500.0 * t));
    }
    c.pushTX(0, x.data(), x.size());
    std::vector<double> behind;
    c.encodeIntoPackets([](size_t, size_t) { return true; },
                        [](uint8_t, const uint8_t*, size_t) { return true; },
                        [&](uint8_t, const StereoFrame& f, double) { behind.push_back(f.waiting_s); return true; });
    bool right = behind.size() == 5;
    for (size_t k = 0; right && k < 5; ++k) right = std::fabs(behind[k] - 0.02 * static_cast<double>(4 - k)) < 1e-9;
    check(right, "each of five frames says how much audio waits behind it: 80, 60, 40, 20, and 0 ms");
}

// A receiver takes the numbers of a stream's pairs to run on. A stream that gets another setting does so
// between two frames of one signal.
void testCountRunsOn() {
    MultiStreamCoordinator c;
    std::vector<uint32_t> n;
    std::vector<float> x(2 * 960, 0.f);
    const auto run = [&](int frames) {
        for (int f = 0; f < frames; ++f) {
            for (size_t i = 0; i < 960; ++i) x[2 * i] = 0.3f * static_cast<float>(std::sin(2 * kPi * 0.02 * static_cast<double>(i)));
            c.pushTX(0, x.data(), x.size());
            c.encodeIntoPackets([](size_t, size_t) { return true; },
                                [](uint8_t, const uint8_t*, size_t) { return true; },
                                [&](uint8_t, const StereoFrame& f, double) { n.push_back(f.pair); return true; });
        }
    };
    StreamConfig sc = stream(2, 64000, OpusApplication::VoIP);
    c.configureStream(0, sc);
    run(30);
    sc.bitrate_bps = 56000;
    c.configureStream(0, sc);
    run(10);
    sc.enabled = false;
    c.configureStream(0, sc);
    sc.enabled = true;
    c.configureStream(0, sc);
    run(10);
    bool on = n.size() == 50;
    for (uint32_t i = 0; on && i < 50; ++i) on = n[i] == i;
    check(on, "the numbers of the pairs run on over another rate, and over off and on again");

    // Ten frames wait and none may leave: six are thrown away, and the number of the next pair says so.
    for (int f = 0; f < 10; ++f) c.pushTX(0, x.data(), x.size());
    c.encodeIntoPackets([](size_t, size_t) { return false; },
                        [](uint8_t, const uint8_t*, size_t) { return true; },
                        [](uint8_t, const StereoFrame&, double) { return true; });
    n.clear();
    run(1);
    check(c.droppedPackets(0) == 6 && n.size() == 5 && n[0] == 56, "frames thrown away unsent are counted: the next pair is 56, not 50");

    // Behind ordinary packets a receiver takes the first pair for number 0.
    sc.channels = 1;
    c.configureStream(0, sc);
    run(5);
    sc.channels = 2;
    c.configureStream(0, sc);
    n.clear();
    run(3);
    check(n.size() == 3 && n[0] == 0 && n[2] == 2, "after mono the pairs begin at 0 again");
    {
        OpusConfig oc;
        oc.sample_rate = 48000;
        oc.channels = 1;
        oc.vbr = false;
        oc.inband_fec = false;
        StereoEncoder e(oc, 32000, 16000);
        StereoFrame f;
        std::vector<uint8_t> mono;
        e.startAt(40);
        e.discard();
        e.encode(x.data(), f);
        const uint32_t on_again = f.pair;
        e.encodeMono(x.data(), mono);
        e.discard();
        e.encode(x.data(), f);
        check(on_again == 41 && f.pair == 0, "a frame thrown away counts between pairs, and not behind mono: " +
                                                 std::to_string(on_again) + ", " + std::to_string(f.pair));
    }
}

void testMonoUnchanged() {
    std::printf("\n=== a mono stream ===\n");
    for (OpusApplication app : {OpusApplication::Audio, OpusApplication::VoIP}) {
        MultiStreamCoordinator c;
        Taps taps;
        tapInto(c, taps);
        c.configureStream(0, stream(1, 32000, app));
        OpusConfig oc;
        oc.sample_rate = 48000;
        oc.channels = 1;
        oc.bitrate = 32000;
        oc.frame_ms = 20.f;
        oc.content = streamContentType(app);
        oc.application = app;
        oc.vbr = false;
        OpusAudioEncoder ref(oc);
        bool same = true;
        std::vector<float> x(960);
        std::vector<uint8_t> want;
        for (size_t f = 0, n = 0; f < 100; ++f) {
            for (float& v : x) v = static_cast<float>(0.4 * std::sin(0.13 * static_cast<double>(n++)));
            c.pushTX(0, x.data(), x.size());
            drain(c);
            ref.encode(x.data(), want);
            same = same && taps[0].packets.size() == f + 1 && taps[0].packets.back() == want;
        }
        check(same, "its packets are those of a one-channel encoder, byte for byte");
        check(streamSentText(c.sendState(0)).empty(), "and the panel adds no line for it");
    }
}

void testSources() {
    std::printf("\n=== test tone and capture into two streams ===\n");
    AppState st;
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    MultiStreamCoordinator& c = EngineLinkPeer::streams(eng);
    Taps taps;
    tapInto(c, taps);

    StreamConfig sc = stream(2, 64000);
    sc.source = StreamAudioSource::TestTone;
    sc.tone_freq_hz = 1000.f;
    sc.tone_amplitude = 0.5f;
    EngineLinkPeer::setStream(eng, 0, sc);
    for (int i = 0; i < 50; ++i) { EngineLinkPeer::pump(eng, 0.02); drain(c); }
    const std::vector<float>& t = taps[0].pcm;
    check(t.size() >= 2 * 24000 && std::fabs(tone(t, 2, 0, 1000, 0, 24000) - 0.5) < 0.01 &&
              std::fabs(tone(t, 2, 1, 1500, 0, 24000) - 0.5) < 0.01 &&
              tone(t, 2, 0, 1500, 0, 24000) < 0.001 && tone(t, 2, 1, 1000, 0, 24000) < 0.001,
          "a stereo test tone: the set tone left, 1.5 times its frequency right");

    // Two streams on one device, one stereo and one mono.
    StreamConfig a = stream(2, 64000), b = stream(1, 32000);
    a.source = b.source = StreamAudioSource::Microphone;
    for (uint32_t ring_ch : {2u, 1u}) {
        taps = Taps{};
        EngineLinkPeer::setStream(eng, 0, a);
        EngineLinkPeer::setStream(eng, 1, b);
        std::vector<float> x;
        for (size_t i = 0; i < 960; ++i) {
            x.push_back(0.001f * static_cast<float>(i % 300));
            if (ring_ch == 2) x.push_back(-0.0005f * static_cast<float>(i % 200));
        }
        EngineLinkPeer::capture(eng, a, ring_ch, x);
        EngineLinkPeer::pump(eng, 0.02);
        drain(c);
        bool ok = taps[0].pcm.size() == 1920 && taps[1].pcm.size() == 960;
        for (size_t i = 0; ok && i < 960; ++i) {
            const float l = x[i * ring_ch], r = x[i * ring_ch + ring_ch - 1];
            ok = taps[0].pcm[2 * i] == l && taps[0].pcm[2 * i + 1] == r &&
                 taps[1].pcm[i] == (ring_ch == 2 ? 0.5f * (l + r) : l);
        }
        check(ok, ring_ch == 2
                      ? "a two-channel device: left and right to the stereo stream, the mean to the mono one"
                      : "a one-channel device: both sides of the stereo stream and the mono stream take it");
    }
}

// ---- WAV sources through the running engine --------------------------------

void put(std::vector<uint8_t>& b, uint32_t v, int bytes) {
    for (int i = 0; i < bytes; ++i) b.push_back(static_cast<uint8_t>(v >> (8 * i)));
}

/** One second: 1000 Hz on channel 1, 1500 Hz on channel 2, 700 Hz on the rest. */
void writeWav(const std::string& path, uint32_t rate, uint16_t channels, uint16_t bits, bool is_float,
              bool opposite = false) {
    std::vector<uint8_t> d;
    for (uint32_t i = 0; i < rate; ++i) {
        for (uint16_t c = 0; c < channels; ++c) {
            const double hz = c == 0 ? 1000.0 : c == 1 ? 1500.0 : 700.0;
            const double v = opposite ? (c == 0 ? 0.4 : -0.4) * std::sin(2.0 * kPi * 1000.0 * i / rate)
                                      : 0.4 * std::sin(2.0 * kPi * hz * i / rate);
            if (is_float) {
                const float f = static_cast<float>(v);
                uint32_t u;
                std::memcpy(&u, &f, 4);
                put(d, u, 4);
            } else {
                const double full = std::ldexp(1.0, bits - 1) - 1.0;
                put(d, static_cast<uint32_t>(static_cast<int32_t>(std::llround(v * full))), bits / 8);
            }
        }
    }
    std::vector<uint8_t> h{'R', 'I', 'F', 'F'};
    put(h, static_cast<uint32_t>(36 + d.size()), 4);
    for (char c : {'W', 'A', 'V', 'E', 'f', 'm', 't', ' '}) h.push_back(static_cast<uint8_t>(c));
    put(h, 16, 4);
    put(h, is_float ? 3 : 1, 2);
    put(h, channels, 2);
    put(h, rate, 4);
    put(h, rate * channels * bits / 8, 4);
    put(h, static_cast<uint32_t>(channels * bits / 8), 2);
    put(h, bits, 2);
    for (char c : {'d', 'a', 't', 'a'}) h.push_back(static_cast<uint8_t>(c));
    put(h, static_cast<uint32_t>(d.size()), 4);
    if (std::FILE* f = std::fopen(path.c_str(), "wb")) {
        std::fwrite(h.data(), 1, h.size(), f);
        std::fwrite(d.data(), 1, d.size(), f);
        std::fclose(f);
    }
}

struct Played {
    Taps taps;
    std::vector<std::string> notices;
    std::string sent;
};

Played play(QCoreApplication& app, const std::string& path, uint8_t channels,
            Modulation mod = Modulation::QAM256, FECRate fec = FECRate::Rate_3_4,
            float mic_right = 0.f) {
    Played r;
    AppState st;
    for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
    StreamConfig& sc = st.stream_configs[0];
    sc.enabled = true;
    sc.channels = channels;
    sc.bitrate_bps = 64000;
    // No path: a microphone with 1000 Hz on the left and mic_right times that
    // on the right.
    sc.source = path.empty() ? StreamAudioSource::Microphone : StreamAudioSource::File;
    std::snprintf(sc.file_path, sizeof(sc.file_path), "%s", path.c_str());
    st.tx_enabled = true;
    // A mode with room for the stream's 64 kb/s.
    st.ofdm.modulation = mod;
    st.frame.fec_rate  = fec;
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    QObject::connect(&eng, &AudioEngine::engineError, &app,
                     [&r](const QString& m) { r.notices.push_back(m.toStdString()); });
    tapInto(EngineLinkPeer::streams(eng), r.taps);
    AudioEngineConfig ec;
    ec.tone_amplitude = 0.f;
    if (path.empty()) {
        ec.test_mic = [mic_right, at = uint64_t{0}](float* lr, size_t frames) mutable {
            for (size_t i = 0; i < frames; ++i, ++at) {
                lr[2 * i] = static_cast<float>(0.3 * std::sin(2.0 * kPi * 1000.0 * static_cast<double>(at) / 48000.0));
                lr[2 * i + 1] = mic_right * lr[2 * i];
            }
        };
    }
    eng.setEngineConfig(ec);
    eng.enableSimulatedTicks();
    eng.startup();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (!eng.isRunning() && std::chrono::steady_clock::now() < deadline) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    // A source watched as it is sent needs time to be told of.
    const int ms = 8000;
    check(eng.isRunning() && eng.runSimulatedTicks(static_cast<int>(ms / ec.process_interval_ms)),
          "the engine ran");
    {
        std::lock_guard<std::mutex> lk(st.mtx);
        r.sent = st.engine_status.stream_sent[0];
    }
    eng.shutdown();
    QCoreApplication::processEvents();
    return r;
}

void testWav(QCoreApplication& app) {
    std::printf("\n=== WAV sources ===\n");
    struct Kind { uint16_t bits; bool is_float; };
    int k = 0;
    for (uint32_t rate : {44100u, 48000u}) {
        for (Kind kind : {Kind{16, false}, Kind{24, false}, Kind{32, false}, Kind{32, true}}) {
            const std::string path = "stereo_send_" + std::to_string(k++) + ".wav";
            writeWav(path, rate, 2, kind.bits, kind.is_float);
            const Played r = play(app, path, 2);
            const Tapped& t = r.taps[0];
            double left = 0, right = 0, a = 0, b = 0;
            const bool long_enough = t.channels == 2 && t.pcm.size() >= 2 * 72000;
            if (long_enough) {
                a     = tone(t.pcm, 2, 0, 1000, 12000, 24000);
                b     = tone(t.pcm, 2, 1, 1500, 12000, 24000);
                left  = db(tone(t.pcm, 2, 0, 1500, 12000, 24000), a);
                right = db(tone(t.pcm, 2, 1, 1000, 12000, 24000), b);
            }
            char m[160];
            std::snprintf(m, sizeof(m), "%u Hz, %u bit%s: 1000 Hz left, 1500 Hz right, crosstalk %.0f and %.0f dB",
                          rate, kind.bits, kind.is_float ? " float" : "", left, right);
            check(long_enough && std::fabs(a - 0.4) < 0.01 && std::fabs(b - 0.4) < 0.01 &&
                      left < -80 && right < -80, m);
            check(!t.packets.empty() && stereoBit(t.packets.back()) && r.sent.rfind("Stereo ", 0) == 0,
                  "it goes out in stereo, and the engine says so");
            bool mono_mix_notice = false;
            for (const auto& s : r.notices) mono_mix_notice |= s.find("mono mix") != std::string::npos;
            check(!mono_mix_notice, "no notice of a mono mix");
            std::remove(path.c_str());
        }
    }

    writeWav("stereo_send_3ch.wav", 48000, 3, 16, false);
    Played r = play(app, "stereo_send_3ch.wav", 2);
    const Tapped& t = r.taps[0];
    check(t.channels == 2 && t.pcm.size() >= 2 * 72000 && tone(t.pcm, 2, 0, 700, 12000, 24000) < 1e-3 &&
              std::fabs(tone(t.pcm, 2, 1, 1500, 12000, 24000) - 0.4) < 0.01,
          "three channels: 1 and 2 are used");
    size_t said = 0;
    for (const auto& s : r.notices) said += s.find("channels 1 and 2 are used") != std::string::npos;
    check(said == 1, "and that is said once");
    std::remove("stereo_send_3ch.wav");

    writeWav("stereo_send_slow.wav", 48000, 2, 16, false);
    r = play(app, "stereo_send_slow.wav", 2, Modulation::QPSK, FECRate::Rate_1_2);
    check(!r.taps[0].packets.empty() && !stereoBit(r.taps[0].packets.back()) &&
              r.sent == "Sent as mono: needs 24 kb/s",
          "a mode too slow for stereo sends mono, and the engine says what it needs");
    std::remove("stereo_send_slow.wav");

    // A mono stream takes the mean of the file's channels, sample for sample.
    writeWav("stereo_send_mean.wav", 48000, 2, 32, true);
    r = play(app, "stereo_send_mean.wav", 1);
    const Tapped& u = r.taps[0];
    bool same = u.channels == 1 && u.pcm.size() >= 48000;
    for (size_t i = 0; same && i < 48000; ++i) {
        const float l = static_cast<float>(0.4 * std::sin(2.0 * kPi * 1000.0 * static_cast<double>(i) / 48000));
        const float rr = static_cast<float>(0.4 * std::sin(2.0 * kPi * 1500.0 * static_cast<double>(i) / 48000));
        same = u.pcm[i] == static_cast<float>((static_cast<double>(l) + static_cast<double>(rr)) / 2.0);
    }
    check(same, "a mono stream takes the mean of a stereo file");
    std::remove("stereo_send_mean.wav");
}

} // namespace

// Channels in opposite phase are lost in a mono stream; the screen says so.
void testOppositePhase(QCoreApplication& app) {
    std::printf("\n=== channels in opposite phase ===\n");
    // The detector: not on a passing moment, and not on silence.
    std::vector<float> good(96000), bad(96000), silent(96000, 0.f);   // 1 s of two channels
    for (size_t i = 0; i < 48000; ++i) {
        const float v = static_cast<float>(0.3 * std::sin(2.0 * kPi * 440.0 * i / 48000.0));
        good[2 * i] = good[2 * i + 1] = bad[2 * i] = v;
        bad[2 * i + 1] = -v;
    }
    PhaseWatch w;
    const auto seconds = [&w](const std::vector<float>& x, int n) {
        for (int i = 0; i < n; ++i) w.push(x.data(), 48000, 48000);
    };
    seconds(bad, 2);
    seconds(good, 1);
    seconds(bad, 1);
    check(!w.cancels(), "2 s of opposite phase, then good sound, say nothing");
    seconds(silent, 1);
    seconds(bad, 2);
    check(w.cancels(), "3 s of it, silence between or not, are told");
    seconds(good, 3);
    check(!w.cancels(), "and 3 s of good sound take it back");

    const auto told = [](const Played& r) {
        int n = 0;
        for (const auto& s : r.notices) n += s.find("opposite phase") != std::string::npos;
        return n;
    };
    writeWav("stereo_send_opposite.wav", 48000, 2, 16, false, true);
    writeWav("stereo_send_apart.wav", 48000, 2, 16, false);
    check(told(play(app, "stereo_send_opposite.wav", 1)) == 1, "a mono stream of such a file is told of, once");
    check(told(play(app, "stereo_send_apart.wav", 1)) == 0, "a mono stream of another file is not");
    check(told(play(app, "stereo_send_opposite.wav", 2)) == 0, "a stream sent in stereo keeps both");
    // QPSK 1/2 leaves a stream less than stereo needs.
    const Played low = play(app, "stereo_send_opposite.wav", 2, Modulation::QPSK, FECRate::Rate_1_2);
    check(low.sent.rfind("Stereo ", 0) != 0 && told(low) == 1,
          "a stereo stream sent as mono for its rate is told of (" + low.sent + ")");

    // The same from a microphone, also one that only mono streams use.
    const auto mic = [&app](uint8_t channels, float right) {
        return play(app, "", channels, Modulation::QAM256, FECRate::Rate_3_4, right);
    };
    check(told(mic(1, -1.f)) == 1, "a mono stream of a microphone in opposite phase is told of, once");
    check(told(mic(1, 1.f)) == 0, "a mono stream of another microphone is not");
    check(told(mic(2, -1.f)) == 0, "a stereo stream of such a microphone keeps both");
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    testRules();
    testCaptureRing();
    testEncoding();
    testWaitingAudio();
    testCountRunsOn();
    testMonoUnchanged();
    testSources();
    testWav(app);
    testOppositePhase(app);
    std::printf("\n%s (%d failure%s)\n", failures ? "FAIL" : "PASS", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
