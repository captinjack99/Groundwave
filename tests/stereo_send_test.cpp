/**
 * @file stereo_send_test.cpp
 * @brief A stereo source stays left and right up to the encoder and goes on
 *        the air as an Opus stereo packet when the stream's rate allows.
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
        mc.wanted = mc.channels = channels;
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
    std::vector<float> pcm;
    unsigned channels = 0;
};
using Taps = std::array<Tapped, MAX_STREAMS>;

void tapInto(MultiStreamCoordinator& c, Taps& taps) {
    c.setEncoderTapForTest([&taps](uint8_t id, const float* pcm, size_t frames, unsigned ch,
                                   const uint8_t* p, size_t n) {
        Tapped& t = taps[id];
        t.channels = ch;
        t.pcm.insert(t.pcm.end(), pcm, pcm + frames * ch);
        t.packets.emplace_back(p, p + n);
    });
}

void drain(MultiStreamCoordinator& c) {
    c.encodeIntoPackets([](size_t) { return true; },
                        [](uint8_t, const uint8_t*, size_t) { return true; });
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
    check(chooseStereoForm(true, 20, 21500) == F::OpusStereo && chooseStereoForm(true, 20, 21499) == F::Mono &&
          chooseStereoForm(true, 10, 26000) == F::OpusStereo && chooseStereoForm(true, 10, 25999) == F::Mono,
          "voice: stereo from 21.5 kb/s, 26 with 10 ms packets");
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
        const char* name = app == OpusApplication::VoIP ? "voice" : "music";
        MultiStreamCoordinator c;
        Taps taps;
        tapInto(c, taps);
        c.configureStream(0, stream(2, 64000, app));
        size_t n = 0;
        feed(c, 0, 1.0, n);
        size_t stereo = 0;
        for (const auto& p : taps[0].packets) stereo += stereoBit(p);
        check(stereo == 50 && taps[0].packets.size() == 50,
              std::string(name) + " at 64 kb/s: every packet is coded in stereo");

        OpusConfig dc;
        dc.channels = 2;
        dc.bitrate = 64000;
        dc.sample_rate = 48000;
        OpusAudioDecoder dec(dc);
        std::vector<float> all, pcm;
        for (const auto& p : taps[0].packets) {
            const size_t got = dec.decode(p.data(), p.size(), pcm);
            all.insert(all.end(), pcm.begin(), pcm.begin() + static_cast<ptrdiff_t>(2 * got));
        }
        const std::vector<float>& in = taps[0].pcm;
        check(taps[0].channels == 2 && in.size() == 2 * 48000 &&
                  tone(in, 2, 0, 1000, 0, 48000) > 0.39 && tone(in, 2, 1, 1500, 0, 48000) > 0.39 &&
                  tone(in, 2, 0, 1500, 0, 48000) < 1e-4 && tone(in, 2, 1, 1000, 0, 48000) < 1e-4,
              std::string(name) + ": the encoder is fed left as left and right as right");
        // The decoded image is checked on music only: the voice settings,
        // with inband FEC, keep little of it on two plain tones.
        if (app == OpusApplication::Audio)
        check(all.size() == 2 * 48000 &&
                  db(tone(all, 2, 0, 1500, 4800, 38400), tone(all, 2, 0, 1000, 4800, 38400)) < -20 &&
                  db(tone(all, 2, 1, 1000, 4800, 38400), tone(all, 2, 1, 1500, 4800, 38400)) < -20,
              std::string(name) + ": decoded left is left and right is right");
        check(streamSentText(c.sendState(0)) == "Stereo 64.0 kb/s", "the panel says Stereo 64.0 kb/s");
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
void writeWav(const std::string& path, uint32_t rate, uint16_t channels, uint16_t bits, bool is_float) {
    std::vector<uint8_t> d;
    for (uint32_t i = 0; i < rate; ++i) {
        for (uint16_t c = 0; c < channels; ++c) {
            const double hz = c == 0 ? 1000.0 : c == 1 ? 1500.0 : 700.0;
            const double v = 0.4 * std::sin(2.0 * kPi * hz * i / rate);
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
            Modulation mod = Modulation::QAM256, FECRate fec = FECRate::Rate_3_4) {
    Played r;
    AppState st;
    for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
    StreamConfig& sc = st.stream_configs[0];
    sc.enabled = true;
    sc.channels = channels;
    sc.bitrate_bps = 64000;
    sc.source = StreamAudioSource::File;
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
    eng.setEngineConfig(ec);
    eng.enableSimulatedTicks();
    eng.startup();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (!eng.isRunning() && std::chrono::steady_clock::now() < deadline) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    check(eng.isRunning() && eng.runSimulatedTicks(static_cast<int>(3000 / ec.process_interval_ms)),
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

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    testRules();
    testCaptureRing();
    testEncoding();
    testMonoUnchanged();
    testSources();
    testWav(app);
    std::printf("\n%s (%d failure%s)\n", failures ? "FAIL" : "PASS", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
