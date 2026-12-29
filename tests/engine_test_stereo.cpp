// A listener's engine and a two-channel program: reception from an I/Q recording to the monitor,
// the recording, and the readout; and the monitor lane under pace control and quiet cuts.
#include "engine_test_common.hpp"

#include "../include/carrier_link.hpp"
#include "../include/link_modes.hpp"
#include "speech_like.hpp"

using namespace gw_test;

namespace {

// Mean amplitude of a tone over blocks of 100 ms: the monitor plays a little faster or slower to
// follow its device, and over whole seconds a tone that does so averages away.
double tone(const std::vector<float>& lr, size_t channel, double hz, size_t from, size_t n) {
    constexpr size_t kBlock = 4800;
    double sum = 0.0;
    size_t blocks = 0;
    for (size_t at = 0; at + kBlock <= n; at += kBlock, ++blocks) {
        double s = 0.0, c = 0.0;
        for (size_t i = 0; i < kBlock; ++i) {
            const double w = 6.283185307179586 * hz * static_cast<double>(i) / 48000.0;
            s += lr[2 * (from + at + i) + channel] * std::sin(w);
            c += lr[2 * (from + at + i) + channel] * std::cos(w);
        }
        sum += 2.0 * std::sqrt(s * s + c * c) / static_cast<double>(kBlock);
    }
    return blocks ? sum / static_cast<double>(blocks) : 0.0;
}

// An I/Q recording of one stream as the engine receives it: `mono_s` seconds of a 700 Hz mono
// program, then `stereo_s` seconds of 1000 Hz left and 1500 Hz right. Frames go out in step with
// the program, padded where it does not fill them, so that a listener is never short of sound.
bool makeRecording(const std::string& path, const CarrierLinkConfig& cfg, uint8_t stream,
                   double mono_s, double stereo_s) {
    CarrierTx tx(cfg);
    IQRecorder out;
    if (!out.open(path, 48000)) return false;
    size_t sent = 0;
    const auto send = [&]() {
        ComplexBuf bb;
        tx.emitFrame(bb);
        out.write(bb.data(), bb.size());
        sent += bb.size();
    };
    size_t sample = 0;
    bool wide_seen = false;
    for (const uint8_t ch : {uint8_t{1}, uint8_t{2}}) {
        OpusConfig oc;
        oc.sample_rate = 48000;
        oc.channels = ch;
        oc.bitrate = 32000;
        oc.frame_ms = 20.f;
        oc.vbr = false;
        OpusAudioEncoder enc(oc);
        std::vector<float> pcm(960u * ch);
        const int count = static_cast<int>((ch == 1 ? mono_s : stereo_s) * 50.0);
        for (int p = 0; p < count; ++p, sample += 960) {
            for (size_t i = 0; i < 960; ++i)
                for (size_t c = 0; c < ch; ++c)
                    pcm[i * ch + c] = static_cast<float>(
                        0.4 * std::sin(6.283185307179586 * (ch == 1 ? 700.0 : c ? 1500.0 : 1000.0) *
                                       static_cast<double>(sample + i) / 48000.0));
            std::vector<uint8_t> pkt;
            if (!enc.encode(pcm.data(), pkt) || !tx.push(stream, pkt.data(), pkt.size())) return false;
            wide_seen = wide_seen || (pkt[0] & 0x04) != 0;
            while (sent + tx.nextFrameSamples() <= sample + 960) send();
        }
    }
    for (int i = 0; i < 40 && (tx.queuedBytes() > 0 || tx.framesUntilSent() > 0); ++i) send();
    for (int i = 0; i < 4; ++i) send();
    const bool ok = !out.writeFailed();
    out.close();
    return ok && (stereo_s == 0.0 || wide_seen);
}

struct Wav {
    uint16_t channels = 0;
    uint32_t data = 0;
    std::vector<float> lr;
};

Wav readRecording(const std::string& path) {
    Wav w;
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return w;
    uint8_t h[44];
    if (std::fread(h, 1, 44, f) == 44) {
        w.channels = static_cast<uint16_t>(h[22] | (h[23] << 8));
        w.data = static_cast<uint32_t>(h[40] | (h[41] << 8) | (h[42] << 16)) |
                 (static_cast<uint32_t>(h[43]) << 24);
        int16_t x[2];
        const size_t n = w.channels == 2 ? 2 : 1;
        while (std::fread(x, 2, n, f) == n) {
            w.lr.push_back(static_cast<float>(x[0]) / 32767.f);
            w.lr.push_back(static_cast<float>(x[n - 1]) / 32767.f);
        }
    }
    std::fclose(f);
    return w;
}

void reception(QCoreApplication&, uint8_t stream, uint8_t panel_channels) {
    std::printf("\n--- reception: stream %u, panel %s ---\n", stream,
                panel_channels == 2 ? "Stereo" : "Mono");
    AppState st;
    for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
    st.stream_configs[0].enabled = true;
    st.stream_configs[0].channels = panel_channels;
    st.stream_configs[stream].channels = panel_channels;
    setModcod(st, Modulation::QAM64, FECRate::Rate_3_4);
    st.tx_enabled = false;
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    AudioEngineConfig ec;
    ec.tone_amplitude = 0.f;
    eng.setEngineConfig(ec);
    if (!startSimulated(eng)) return;
    driveSim(eng, 0.5, {});
    const std::string iq = "stereo_iq.wav", rec = "stereo_rec.wav";
    check(makeRecording(iq, eng.linkConfigSnapshot(0), stream, 3.0, 5.0), "an I/Q recording of the program");
    check(eng.startStreamRecording(stream, rec), "the stream is recorded");
    check(eng.startIQPlayback(iq), "the I/Q recording is replayed");

    std::vector<float> heard;
    bool mono_shown = false, stereo_shown = false;
    float left_db = -60.f, right_db = -60.f;
    for (int i = 0; i < 1100; ++i) {
        eng.runSimulatedTicks(1);
        QCoreApplication::processEvents();
        std::vector<float> block(960);
        const size_t ms = static_cast<size_t>(eng.engineConfig().process_interval_ms);
        const size_t frames = 48 * ms;
        block.assign(2 * frames, 0.f);
        (void)eng.readMonitorFrames(block.data(), frames);
        heard.insert(heard.end(), block.begin(), block.end());
        std::lock_guard<std::mutex> lk(st.mtx);
        if (st.stream_audio[stream].kind == StreamAudio::Mono) mono_shown = mono_shown || !stereo_shown;
        if (st.stream_audio[stream].kind == StreamAudio::Stereo) {
            stereo_shown = true;
            left_db = st.stream_rms_db[stream];
            right_db = st.stream_rms_right_db[stream];
        }
    }
    eng.stopStreamRecording(stream);
    const Wav w = readRecording(rec);
    eng.shutdown();

    // The second that ends two seconds after the last sound began to be stereo.
    size_t first = 0;
    const size_t total = heard.size() / 2;
    while (first + 4800 < total && tone(heard, 0, 1000.0, first, 4800) < 0.2) first += 480;
    check(first + 4800 + 96000 < total, "the stereo program reaches the monitor");
    if (first + 4800 + 96000 >= total) return;
    const size_t at = first + 48000;
    check(tone(heard, 0, 1000.0, at, 48000) > 0.3 && tone(heard, 1, 1500.0, at, 48000) > 0.3,
          "left and right arrive, not swapped");
    check(tone(heard, 0, 1500.0, at, 48000) < 0.02 && tone(heard, 1, 1000.0, at, 48000) < 0.02,
          "crosstalk under -25 dB");
    check(mono_shown && stereo_shown, "the readout says Mono, then Stereo");
    check(left_db > -20.f && right_db > -20.f, "two level bars");

    const size_t n = w.lr.size() / 2;
    check(w.channels == (panel_channels == 2 ? 2 : 1), "the file has the channels of the panel");
    check(n > 6 * 48000 && w.data == n * 2u * w.channels, "the header states the length");
    if (n < 6 * 48000) return;
    // The last full second of tone in the file.
    size_t to = n;
    while (to > 96000 && tone(w.lr, 0, panel_channels == 2 ? 1000.0 : 1500.0, to - 4800, 4800) < 0.1) to -= 480;
    const size_t from = to - 48000 - 4800;
    if (w.channels == 2)
        check(tone(w.lr, 0, 1000.0, from, 48000) > 0.3 && tone(w.lr, 1, 1500.0, from, 48000) > 0.3 &&
                  tone(w.lr, 0, 1500.0, from, 48000) < 0.02 && tone(w.lr, 1, 1000.0, from, 48000) < 0.02,
              "the file holds left and right");
    else
        check(std::abs(tone(w.lr, 0, 1000.0, from, 48000) - 0.2) < 0.04 &&
                  std::abs(tone(w.lr, 0, 1500.0, from, 48000) - 0.2) < 0.04,
              "a one-channel file holds (L+R)/2");
}

// L, R frames as a file of 16 bits at 48 kHz.
bool writeFrames(const std::string& path, const std::vector<float>& lr) {
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    std::vector<uint8_t> b;
    const auto put = [&b](uint32_t v, int bytes) {
        for (int i = 0; i < bytes; ++i) b.push_back(static_cast<uint8_t>(v >> (8 * i)));
    };
    const auto name = [&b](const char* s) { b.insert(b.end(), s, s + 4); };
    const uint32_t bytes = static_cast<uint32_t>(2 * lr.size());
    name("RIFF"); put(36 + bytes, 4); name("WAVE");
    name("fmt "); put(16, 4); put(1, 2); put(2, 2); put(48000, 4); put(192000, 4); put(4, 2); put(16, 2);
    name("data"); put(bytes, 4);
    for (const float v : lr)
        put(static_cast<uint32_t>(static_cast<int32_t>(std::lround(32767.0 * static_cast<double>(v)))), 2);
    const bool ok = std::fwrite(b.data(), 1, b.size(), f) == b.size();
    return std::fclose(f) == 0 && ok;
}

// Two seconds of a program: 1000 Hz on the left, 1500 Hz on the right. It joins up with itself, so a
// source that repeats the file plays two steady tones.
bool writeProgram(const std::string& path) {
    std::vector<float> lr;
    for (uint32_t i = 0; i < 96000; ++i)
        for (const double hz : {1000.0, 1500.0})
            lr.push_back(static_cast<float>(0.4 * std::sin(6.283185307179586 * hz * i / 48000.0)));
    return writeFrames(path, lr);
}

// A channel 40 kHz wide, for two layers with room for music in both.
void wideChannel(AppState& st) {
    st.modem.sample_rate = 96000;
    st.modem.center_freq = 24000.f;
    st.modem.signal_bw   = 40000.f;
    st.ofdm.target_bw_hz = 40000.f;
}

using Channel = void (*)(AppState&);

// The same with a device at twice the rate the carrier needs.
void fastDevice(AppState& st) {
    wideChannel(st);
    st.modem.sample_rate = 192000;
    st.device_rate_automatic = false;
}

// The transmit panel's setting for a link mode of either kind.
void setMode(AppState& st, uint8_t mode) {
    const LinkMode& lm = *linkMode(mode);
    st.frame.layered_mode = lm.hierarchy != 0 ? mode : uint8_t{0};
    if (lm.hierarchy == 0) setModcod(st, lm.mod, lm.rate);
}

// `first`, when it is not 0, is picked and left again before the engine comes to it.
struct ModeAt { double t; uint8_t mode; uint8_t first = 0; };

// The listener also searches without a preamble, and the station sends none.
bool g_search = false, g_no_preambles = false;

// The file `wav`, repeated for `seconds`, as the samples `air` of a transmitter's passband, in link
// mode `mode`. A weight
// `beside` above 0 gives that part of the link to a second, silent stream. Returns what the sender's
// panel says of the stream.
std::string sendFile(const std::string& wav, const std::string& air, OpusApplication content,
                     uint8_t mode, double seconds, float beside = 0.f, Channel channel = nullptr,
                     const std::vector<ModeAt>& changes = {}, uint64_t* dropped = nullptr) {
    std::remove(air.c_str());
    AppState st;
    if (channel) channel(st);
    for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
    StreamConfig& sc = st.stream_configs[0];
    sc.enabled = true;
    sc.channels = 2;
    sc.bitrate_bps = 64000;
    sc.app = content;
    sc.weight = 1.f;
    sc.source = StreamAudioSource::File;
    std::snprintf(sc.file_path, sizeof(sc.file_path), "%s", wav.c_str());
    if (beside > 0.f) {
        st.stream_configs[1].enabled = true;
        st.stream_configs[1].weight = beside;
    }
    setMode(st, mode);
    st.tx_enabled = true;
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    AudioEngineConfig ec;
    ec.tone_amplitude = 0.f;
    ec.loopback_real_if = true;
    ec.tx_passband_tap_path = air;
    ec.test_no_preambles = g_no_preambles;
    // A listener tuning in at preambles alone needs them about once a second.
    if (!g_search) useFullCadence(st);
    eng.setEngineConfig(ec);
    if (!startSimulated(eng)) return std::string();
    std::vector<SimEvent> events;
    for (const ModeAt& c : changes)
        events.push_back({c.t, [&st, &eng, c](double) {
            const auto pick = [&](uint8_t m) {
                {
                    std::lock_guard<std::mutex> lk(st.mtx);
                    setMode(st, m);
                    st.preset_modified = true;
                }
                eng.onConfigChanged();
            };
            if (c.first != 0) {
                QMetaObject::invokeMethod(&eng, [] { std::this_thread::sleep_for(std::chrono::milliseconds(100)); },
                                          Qt::QueuedConnection);
                pick(c.first);
            }
            pick(c.mode);
        }});
    driveSim(eng, seconds, events);
    std::string sent;
    {
        std::lock_guard<std::mutex> lk(st.mtx);
        sent = st.engine_status.stream_sent[0];
        if (dropped) *dropped = st.engine_status.stream_dropped_packets[0];
    }
    const CarrierLinkConfig cfg = eng.linkConfigSnapshot(0);
    eng.shutdown();
    if (g_no_preambles) {
        std::vector<float> x(static_cast<size_t>(std::max(fileSize(air), 0LL)) / sizeof(float));
        if (std::FILE* f = std::fopen(air.c_str(), "rb")) {
            x.resize(std::fread(x.data(), sizeof(float), x.size(), f));
            std::fclose(f);
        }
        cutStartPreamble(x, std::max<size_t>(st.routing.playback_channels, 1),
                         static_cast<double>(st.modem.sample_rate), cfg);
        std::FILE* f = std::fopen(air.c_str(), "wb");
        check(f && std::fwrite(x.data(), sizeof(float), x.size(), f) == x.size(), "the starting preamble is cut off");
        if (f) std::fclose(f);
    }
    return sent;
}

struct Heard {
    std::vector<float> lr;            // the monitor, from the moment the listener switched on
    double stereo_s = -1.0;           // when the panel first said Stereo
    std::vector<std::string> said;    // the readouts of the stream, each new one once
    double part = 0.0;                // share of the true Side since then, over time
    double containers = 0.0, lost = 0.0;
    double longest_wait_s = 0.0;      // between two good containers, once Stereo was shown
    double made_up_s = 0.0;           // audio concealed because the packets came late
    std::string made_up_at;           // and when, s
    bool recorded = false;
    Wav file;
    struct Look { double t; StreamImage image; ModemStats s; };
    std::vector<Look> looks;          // every tick
    CarrierRxStats rx;
};

// Another engine with its default settings: its stream panel says Mono, and its own mode is another
// one. It hears `air` for `seconds` and records the stream to `rec` once the panel says Stereo.
Heard hearFile(const std::string& air, const std::string& rec, double seconds, Channel channel = nullptr) {
    Heard h;
    AppState st;
    if (channel) channel(st);
    for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
    st.tx_enabled = false;
    check(st.stream_configs[0].channels == 1, "the listener's stream panel says Mono");
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    AudioEngineConfig ec;
    ec.tone_amplitude = 0.f;
    ec.loopback_real_if = true;
    ec.rx_passband_source_path = air;
    ec.test_no_preambles = g_no_preambles;
    ec.test_preambles_only = !g_search;
    eng.setEngineConfig(ec);
    if (!startSimulated(eng)) return h;
    size_t ticks = 0;
    uint64_t good = 0;
    double good_at = 0.0;
    const size_t frames = 48 * static_cast<size_t>(eng.engineConfig().process_interval_ms);
    while (static_cast<double>(h.lr.size()) < 2 * 48000 * seconds) {
        eng.runSimulatedTicks(1);
        QCoreApplication::processEvents();
        std::vector<float> block(2 * frames, 0.f);
        (void)eng.readMonitorFrames(block.data(), frames);
        h.lr.insert(h.lr.end(), block.begin(), block.end());
        StreamImage image;
        {
            std::lock_guard<std::mutex> lk(st.mtx);
            image = st.stream_audio[0];
            h.looks.push_back({static_cast<double>(h.lr.size() / 2) / 48000.0, image, st.stats});
        }
        if (h.stereo_s < 0.0 && image.kind == StreamAudio::Stereo)
            h.stereo_s = static_cast<double>(h.lr.size() / 2) / 48000.0;
        const double now = static_cast<double>(h.lr.size() / 2) / 48000.0;
        if (const double s = static_cast<double>(eng.monitorMadeUp()) / 48000.0; s > h.made_up_s) {
            char at[32];
            std::snprintf(at, sizeof(at), " %.2f", now);
            h.made_up_at += at;
            h.made_up_s = s;
        }
        if (eng.codewordsOkCount() != good || h.stereo_s < 0.0) {
            good = eng.codewordsOkCount();
            good_at = now;
        }
        h.longest_wait_s = std::max(h.longest_wait_s, now - good_at);
        if (h.stereo_s >= 0.0) {
            h.part += image.part;
            ++ticks;
        }
        const std::string text = streamHeardText(image);
        if (!text.empty() && (h.said.empty() || h.said.back() != text)) h.said.push_back(text);
        if (h.stereo_s >= 0.0 && !h.recorded) h.recorded = eng.startStreamRecording(0, rec);
    }
    eng.stopStreamRecording(0);
    h.part /= static_cast<double>(std::max<size_t>(1, ticks));
    h.containers = static_cast<double>(eng.codewordCount());
    h.lost = h.containers - static_cast<double>(eng.codewordsOkCount());
    h.rx = eng.carrierRxStatsSnapshot(0);
    h.file = readRecording(rec);
    eng.shutdown();
    return h;
}

// The whole way: a two-channel file, the transmitter, its real passband, and the receiver of another
// engine that keeps its defaults (its stream panel says Mono, and its own mode is another one).
void onTheAir(QCoreApplication&) {
    std::printf("\n--- a stereo file, sent by one engine and heard by another ---\n");
    const std::string wav = "stereo_air_in.wav", air = "stereo_air.f32", rec = "stereo_air_out.wav";
    check(writeProgram(wav), "a two-channel program");
    const std::string sent = sendFile(wav, air, OpusApplication::Audio,
                                      static_cast<uint8_t>(linkModeFor(Modulation::QAM256, FECRate::Rate_3_4)), 9.0);
    check(sent.rfind("Stereo ", 0) == 0, "the sender says it sends stereo (" + sent + ")");
    check(fileSize(air) > 8LL * 48000 * 4, "eight seconds on the air");
    const Heard h = hearFile(air, rec, 9.0);
    const std::vector<float>& heard = h.lr;

    size_t first = 0;
    const size_t total = heard.size() / 2;
    while (first + 4800 < total && tone(heard, 0, 1000.0, first, 4800) < 0.2) first += 480;
    std::printf("  heard %.2f s after the listener switched on\n", static_cast<double>(first) / 48000.0);
    check(first + 4 * 48000 < total, "the program reaches the monitor");
    if (first + 4 * 48000 >= total) return;
    const size_t at = first + 48000;
    const double l = tone(heard, 0, 1000.0, at, 96000), r = tone(heard, 1, 1500.0, at, 96000);
    const double into_l = 20.0 * std::log10(tone(heard, 0, 1500.0, at, 96000) / r + 1e-9);
    const double into_r = 20.0 * std::log10(tone(heard, 1, 1000.0, at, 96000) / l + 1e-9);
    char m[160];
    std::snprintf(m, sizeof(m), "left %.3f, right %.3f of 0.400 sent, crosstalk %.1f and %.1f dB", l, r, into_l, into_r);
    check(std::abs(l - 0.4) < 0.04 && std::abs(r - 0.4) < 0.04 && into_l < -25.0 && into_r < -25.0, m);
    check(h.stereo_s >= 0.0, "the listener's panel shows Stereo");
    check(h.recorded && h.file.channels == 2 && h.file.lr.size() > 2 * 2 * 48000, "its recording has two channels");
    std::remove(air.c_str());
}

// Speech-like voice in stereo the whole way, as Mid and Side at `kbps`: two talkers by turns, the left
// one first, the right one at half the level. The recording of the listener stays beside the test.
void voiceOnTheAir(QCoreApplication&, const CarrierLinkConfig& link, uint32_t kbps) {
    std::printf("\n--- stereo voice at %u kb/s, sent by one engine and heard by another ---\n", kbps);
    const std::string wav = "stereo_voice_in.wav", air = "stereo_voice.f32",
                      rec = "stereo_voice_" + std::to_string(kbps) + "k_heard.wav";
    std::vector<float> lr = talkersByTurns(12.0, 1.5);
    for (size_t i = 1; i < lr.size(); i += 2) lr[i] *= 0.5f;
    check(writeFrames(wav, lr), "a two-channel program of 12 s");
    // The slowest mode with room for the stream and for a silent one that takes the rest.
    const double want = 1000.0 * kbps;
    int best = -1;
    double best_rate = 0.0;
    for (uint8_t m = 4; m < 44; ++m) {
        const double usable = layerNetBitrate(link, m, 0) / 1.01 - 2 * 1600.0;
        if (linkMode(m) && usable > want + 6500.0 && (best < 0 || usable < best_rate)) {
            best = m;
            best_rate = usable;
        }
    }
    check(best >= 0, "a mode with room for it");
    if (best < 0) return;
    const LinkMode& mode = *linkMode(static_cast<uint8_t>(best));
    const std::string sent = sendFile(wav, air, OpusApplication::VoIP, static_cast<uint8_t>(best), 14.0,
                                      static_cast<float>(best_rate / (1.002 * want) - 1.0));
    check(sent.rfind("Mid ", 0) == 0, std::string(modulationName(mode.mod)) + " " + fecRateName(mode.rate) +
                                          ": the sender says " + sent);
    const Heard h = hearFile(air, rec, 14.0);
    std::remove(air.c_str());

    size_t first = 0;
    const size_t total = h.lr.size() / 2;
    while (first < total && std::max(std::abs(h.lr[2 * first]), std::abs(h.lr[2 * first + 1])) < 0.01f) ++first;
    check(first + 9 * 48000 < total, "the program reaches the monitor");
    if (first + 9 * 48000 >= total) return;
    const Separation was = separation(lr, 0, lr.size() / 2), s = separation(h.lr, first + 48000, total);
    char m[240];
    std::snprintf(m, sizeof(m), "%u kb/s: left %.1f dB and right %.1f dB against the file, the silent side %.1f and %.1f dB "
                  "down, first sound after %.2f s, Stereo shown after %.2f s", kbps,
                  s.left_level_db - was.left_level_db, s.right_level_db - was.right_level_db,
                  s.left_db, s.right_db, static_cast<double>(first) / 48000.0, h.stereo_s);
    check(std::abs(s.left_level_db - was.left_level_db) < 1.0 && std::abs(s.right_level_db - was.right_level_db) < 1.0 &&
              s.left_db > 20.0 && s.right_db > 20.0 && s.left_blocks > 20 && s.right_blocks > 20, m);
    std::string said;
    for (const std::string& t : h.said) said += (said.empty() ? "" : ", ") + t;
    check(!h.said.empty() && h.said.back() == "Stereo", "the listener's panel: " + said);
    check(h.recorded && h.file.channels == 2 && h.file.lr.size() > 2 * 9 * 48000,
          "its recording " + rec + " has two channels");
}

// Bursts of noise over a passband recording, each long enough for one container of `container_s`, so
// many that about `share` of the containers are lost.
void damage(const std::string& air, double container_s, double share, uint32_t seed) {
    std::vector<float> x(static_cast<size_t>(fileSize(air) / 4));
    std::FILE* f = std::fopen(air.c_str(), "rb+");
    if (!f) return;
    const size_t n = std::fread(x.data(), 4, x.size(), f);
    double power = 0.0;
    for (size_t i = 0; i < n; ++i) power += static_cast<double>(x[i]) * x[i];
    std::mt19937 rng(seed);
    std::normal_distribution<float> noise(0.f, static_cast<float>(2.0 * std::sqrt(power / static_cast<double>(n))));
    std::uniform_real_distribution<double> u(0.0, 1.0);
    const size_t burst = static_cast<size_t>(0.5 * container_s * 48000.0);
    // From two seconds on, so that the listener has the program first.
    for (size_t at = 96000; at + burst < n;) {
        // A burst of half a container spoils one or two, 1.5 on average.
        at += static_cast<size_t>(-std::log(1.0 - u(rng)) * 1.5 * container_s / share * 48000.0);
        for (size_t i = at; i < std::min(n, at + burst); ++i) x[i] += noise(rng);
        at += burst;
    }
    std::rewind(f);
    (void)std::fwrite(x.data(), 4, n, f);
    std::fclose(f);
}

// Stereo voice at 32 kb/s over a channel that loses containers.
void lossesOnTheAir(QCoreApplication&, const CarrierLinkConfig& link) {
    std::printf("\n--- stereo voice at 32 kb/s with containers lost ---\n");
    const std::string wav = "stereo_loss_in.wav", air = "stereo_loss.f32";
    check(writeFrames(wav, talkersByTurns(12.0, 1.5)), "a two-channel program");
    const uint8_t mode = static_cast<uint8_t>(linkModeFor(Modulation::QAM64, FECRate::Rate_3_4));
    const double usable = layerNetBitrate(link, mode, 0) / 1.01 - 2 * 1600.0;
    const double frame_share = static_cast<double>(airModeInfo(mode).C) /
                               static_cast<double>(link.air.frame.cells_per_frame);
    double clean_step = 0.0;
    for (const double share : {0.0, 0.05, 0.20}) {
        const std::string sent = sendFile(wav, air, OpusApplication::VoIP, mode, 40.0, static_cast<float>(usable / 32064.0 - 1.0));
        const double seconds = static_cast<double>(fileSize(air)) / 4.0 / 48000.0;
        const std::string rec = "stereo_loss_" + std::to_string(static_cast<int>(100 * share)) + "_heard.wav";
        const double container_s = static_cast<double>(airModeInfo(mode).B_full) * 8.0 / layerNetBitrate(link, mode, 0);
        if (share > 0.0) damage(air, container_s, share, 5);
        const Heard h = hearFile(air, rec, seconds - 1.0);
        size_t first = 0;
        const size_t total = h.lr.size() / 2;
        while (first < total && std::max(std::abs(h.lr[2 * first]), std::abs(h.lr[2 * first + 1])) < 0.01f) ++first;
        size_t dry = 0, run = 0, runs = 0, longest = 0;
        double step = 0.0;
        for (size_t i = first + 1; i < total; ++i) {
            if (h.lr[2 * i] == 0.f && h.lr[2 * i + 1] == 0.f) { ++run; ++dry; longest = std::max(longest, run); runs += run == 1; }
            else run = 0;
            for (size_t c = 0; c < 2; ++c)
                step = std::max(step, std::abs(static_cast<double>(h.lr[2 * i + c]) - h.lr[2 * i - 2 + c]));
        }
        if (share == 0.0) clean_step = step;
        const Separation s = separation(h.lr, first + 48000, total);
        char m[320];
        if (share == 0.0)
            std::printf("  %s; %.1f containers a frame, %.0f ms each\n", sent.c_str(), 1.0 / frame_share, 1000.0 * container_s);
        std::snprintf(m, sizeof(m), "%.1f %% of %.0f containers lost, at most %.0f ms without one: the true Side is heard %.1f %% of the time, "
                      "the silent side is %.1f and %.1f dB down",
                      100.0 * h.lost / std::max(1.0, h.containers), h.containers, 1000.0 * h.longest_wait_s, 100.0 * h.part,
                      s.left_db, s.right_db);
        // A lost container takes the Side of the one or two Opus frames it held, and of no other.
        const double lost = h.lost / std::max(1.0, h.containers);
        check(h.containers > 1000.0 && (share > 0.0) == (h.lost > 0.0) && h.part > 0.99 - 1.5 * lost, m);
        std::snprintf(m, sizeof(m), "largest step %.3f, without loss %.3f: no click", step, clean_step);
        check(step < 2.0 * clean_step, m);
        std::printf("  %.0f ms made up where the packets came late\n", 1000.0 * h.made_up_s);
        std::snprintf(m, sizeof(m), "no sound for %.0f ms of %.0f s in %zu places, %.0f ms at most", static_cast<double>(dry) / 48.0,
                      seconds, runs, static_cast<double>(longest) / 48.0);
        // Where a loss leaves nothing to play, the sound is made up until the next packet, for half a
        // second at most (AudioEngine::bridgeLane). A longer wait is silent for the rest of it. Up to
        // 0.4 s more are ready in the lane, but not when another loss came just before. Of 64 draws of
        // the losses 12 had a silence. It was at least 0.39 s shorter than the longest wait, and all the
        // silence of a run was under a quarter of the sound made up.
        const double silent = 0.04 + std::max(0.0, h.longest_wait_s - 0.35);
        check(share == 0.0 ? dry == 0 : static_cast<double>(longest) / 48000.0 < silent && h.made_up_s > 0.1 &&
                                            static_cast<double>(dry) / 48000.0 < 0.5 * h.made_up_s, m);
    }
    std::remove(air.c_str());
}

// Two carriers, the program on the second one. Bursts on the first take its containers: the program goes on
// from its own carrier as if they were not there, sample for sample.
void lossesOfTheOther(QCoreApplication&) {
    std::printf("\n--- two carriers: losses on the first, the program on the second ---\n");
    const std::string wav = "stereo_two_in.wav", air = "stereo_two.f32";
    check(writeFrames(wav, talkersByTurns(12.0, 1.5)), "a program of 12 s");
    std::remove(air.c_str());
    const double seconds = 20.0;
    double low = 0.0, high = 0.0;
    {
        AppState st;
        for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
        twoCarrierSetup(st);
        StreamConfig& sc = st.stream_configs[1];
        sc.enabled = true;
        sc.source = StreamAudioSource::File;
        std::snprintf(sc.file_path, sizeof(sc.file_path), "%s", wav.c_str());
        st.tx_enabled = true;
        const BandEdges e = occupiedBandEdgesHz(st.ofdm);
        low  = static_cast<double>(st.modem.center_freq) + e.low_hz;
        high = static_cast<double>(st.modem.center_freq) + e.high_hz;
        DataBridge bridge(st);
        AudioEngine eng(st, bridge);
        AudioEngineConfig ec;
        ec.tone_amplitude = 0.f;
        ec.loopback_real_if = true;
        ec.tx_passband_tap_path = air;
        eng.setEngineConfig(ec);
        if (!startSimulated(eng)) return;
        driveSim(eng, seconds, {});
        eng.shutdown();
    }
    const auto listen = [&](const std::string& rec, double& lost0, double& lost1) {
        AppState st;
        for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
        twoCarrierSetup(st);
        st.tx_enabled = false;
        DataBridge bridge(st);
        AudioEngine eng(st, bridge);
        AudioEngineConfig ec;
        ec.tone_amplitude = 0.f;
        ec.loopback_real_if = true;
        ec.rx_passband_source_path = air;
        eng.setEngineConfig(ec);
        if (!startSimulated(eng)) return Wav{};
        driveSim(eng, seconds - 1.0, {{4.0, [&](double) { (void)eng.startStreamRecording(1, rec); }}});
        eng.stopStreamRecording(1);
        const CarrierRxStats a = eng.carrierRxStatsSnapshot(0), b = eng.carrierRxStatsSnapshot(1);
        lost0 = static_cast<double>(a.codewords - a.codewords_ok);
        lost1 = static_cast<double>(b.codewords - b.codewords_ok);
        eng.shutdown();
        return readRecording(rec);
    };
    double clean0 = 0.0, clean1 = 0.0, lost0 = 0.0, lost1 = 0.0;
    const Wav clean = listen("stereo_two_clean.wav", clean0, clean1);
    // Every 1.5 s from 6 s on, 0.3 s of tones all over the first carrier, 12 dB over the signal.
    std::vector<float> x(static_cast<size_t>(fileSize(air) / 4));
    if (std::FILE* f = std::fopen(air.c_str(), "rb+")) {
        const size_t n = std::fread(x.data(), 4, x.size(), f), burst = 14400;
        double power = 0.0;
        for (size_t i = 48000; i < n; ++i) power += static_cast<double>(x[i]) * x[i];
        const double each = 4.0 * std::sqrt(2.0 * power / static_cast<double>(std::max<size_t>(1, n - 48000)) / 40.0);
        for (size_t at = 6 * 48000; at + burst < n; at += 72000)
            for (size_t i = 0; i < burst; ++i) {
                double v = 0.0;
                for (int k = 0; k < 40; ++k)
                    v += std::sin(6.283185307179586 * (low + (high - low) * (k + 0.5) / 40.0) * static_cast<double>(i) / 48000.0 + 2.4 * k * k);
                x[at + i] += static_cast<float>(each * v * std::pow(std::sin(3.14159265358979 * static_cast<double>(i) / burst), 2.0));
            }
        std::rewind(f);
        (void)std::fwrite(x.data(), 4, n, f);
        std::fclose(f);
    }
    const Wav heard = listen("stereo_two_heard.wav", lost0, lost1);
    std::remove(air.c_str());
    char m[220];
    std::snprintf(m, sizeof m, "%.0f containers of the first carrier lost, %.0f of the second (%.0f and %.0f without the bursts)", lost0, lost1, clean0, clean1);
    check(clean0 == 0.0 && clean1 == 0.0 && lost0 > 10.0 && lost1 == 0.0, m);
    std::snprintf(m, sizeof m, "the program of the second is the same as without them: %zu and %zu frames", heard.lr.size() / 2, clean.lr.size() / 2);
    check(clean.lr.size() > 2 * 12 * 48000 && heard.lr == clean.lr, m);
}

// White noise over the passband recording `air` of `rate` samples a second from `from_s` to `to_s`, at
// `es_n0_db` in the band of `link`.
void addNoise(const std::string& air, const CarrierLinkConfig& link, double rate, double from_s, double to_s,
              double es_n0_db) {
    std::vector<float> x(static_cast<size_t>(fileSize(air) / 4));
    std::FILE* f = std::fopen(air.c_str(), "rb+");
    if (!f) return;
    const size_t n = std::fread(x.data(), 4, x.size(), f);
    double power = 0.0;
    const size_t skip = static_cast<size_t>(rate);
    for (size_t i = skip; i < n; ++i) power += static_cast<double>(x[i]) * x[i];
    power /= static_cast<double>(n - skip);
    const double band = static_cast<double>(carrierCounts(link.ofdm).active) * link.ofdm.subcarrierSpacing();
    std::mt19937 rng(11);
    std::normal_distribution<float> noise(
        0.f, static_cast<float>(std::sqrt(power * std::pow(10.0, -es_n0_db / 10.0) * 0.5 * rate / band)));
    for (size_t i = static_cast<size_t>(from_s * rate); i < std::min(n, static_cast<size_t>(to_s * rate)); ++i)
        x[i] += noise(rng);
    std::rewind(f);
    (void)std::fwrite(x.data(), 4, n, f);
    std::fclose(f);
}

// Mid on the strong layer and Side on the weak one, the whole way to a listener who has set nothing.
// From 12 to 24 s the signal is too weak for the Side: the program goes on from the Mid alone, and
// the Side is back afterward.
void layersOnTheAir(QCoreApplication&, const CarrierLinkConfig& link, uint8_t mode, OpusApplication content,
                    Channel channel = nullptr) {
    const bool voice = content == OpusApplication::VoIP;
    std::printf("\n--- %s in layered mode %u (%s) ---\n", voice ? "voice" : "music", mode, linkModeName(mode).c_str());
    // The search case runs beside the others, with files of its own.
    const std::string name = std::string(g_search ? "stereo_search_" : "stereo_layers_") + (voice ? "voice_" : "music_") +
                             std::to_string(mode);
    const std::string wav = name + "_in.wav", air = name + ".f32", rec = name + "_heard.wav";
    std::vector<float> lr = talkersByTurns(12.0, 1.5);
    if (voice) check(writeFrames(wav, lr), "a two-channel program of 12 s");
    else       check(writeProgram(wav), "a two-channel program");
    const std::string sent = sendFile(wav, air, content, mode, 40.0, 0.f, channel);
    check(sent.rfind("Mid ", 0) == 0, "the sender says " + sent);
    const double strong = linkModeLossPointDb(mode), weak = linkModeLpLossPointDb(mode);
    addNoise(air, link, channel ? 96000.0 : 48000.0, 12.0, 24.0, 0.5 * (strong + weak));
    const Heard h = hearFile(air, rec, 39.0, channel);
    std::remove(air.c_str());

    size_t first = 0;
    const size_t total = h.lr.size() / 2;
    while (first < total && std::max(std::abs(h.lr[2 * first]), std::abs(h.lr[2 * first + 1])) < 0.01f) ++first;
    std::string seen;
    for (const Heard::Look& l : h.looks) {
        const std::string text = streamHeardText(l.image);
        if (l.t > 6.0 || text.empty() || text == seen) continue;
        std::printf("  at %.2f s: %s\n", l.t, text.c_str());
        seen = text;
    }
    check(first + 30 * 48000 < total, "the program reaches the monitor");
    if (first + 30 * 48000 >= total) return;
    char m[300];
    std::snprintf(m, sizeof(m), "first sound after %.2f s, Stereo shown after %.2f s", static_cast<double>(first) / 48000.0,
                  h.stereo_s);
    check(h.stereo_s > 0.0 && h.stereo_s < 4.0, m);
    if (g_search) {
        std::snprintf(m, sizeof(m), "%llu lock(s), %llu of them without a preamble, %llu lost",
                      static_cast<unsigned long long>(h.rx.acquisitions), static_cast<unsigned long long>(h.rx.air_locks),
                      static_cast<unsigned long long>(h.rx.locks_lost));
        check(h.rx.acquisitions == 1 && h.rx.locks_lost == 0 && (!g_no_preambles || h.rx.air_locks == 1), m);
    }

    // The listener's own figures in the three parts.
    struct Part { const char* what; double from, to; bool stereo; };
    for (const Part& p : {Part{"clean", 4.0, 12.0, true}, Part{"too weak for the Side", 15.0, 24.0, false},
                          Part{"clean again", 34.0, 38.5, true}}) {
        size_t n = 0, stereo = 0, synthesized = 0, unlocked = 0, weak_said = 0;
        double margin = 0.0;
        const ModemStats* a = nullptr;
        const ModemStats* b = nullptr;
        for (const Heard::Look& l : h.looks) {
            if (l.t < p.from || l.t > p.to) continue;
            if (!a) a = &l.s;
            b = &l.s;
            ++n;
            stereo      += l.image.kind == StreamAudio::Stereo;
            synthesized += l.image.kind == StreamAudio::MonoSynthesized;
            unlocked    += l.s.rx_status != RxStatus::Receiving || l.s.rx_mode != mode || !l.s.layered;
            weak_said   += l.s.stereo_too_weak;
            margin      += l.s.layer_margin_db[0];
        }
        if (n == 0) { check(false, "looks"); continue; }
        const unsigned long long mids = b->layer_codewords[0] - a->layer_codewords[0],
                                 mids_bad = b->layer_codewords_bad[0] - a->layer_codewords_bad[0],
                                 sides = b->layer_codewords[1] - a->layer_codewords[1],
                                 sides_bad = b->layer_codewords_bad[1] - a->layer_codewords_bad[1];
        const double share = 1.0 / static_cast<double>(n);
        std::snprintf(m, sizeof(m), "%s: %llu of %llu Mid and %llu of %llu Side codewords lost, Stereo shown %.0f %%, "
                      "width synthesized %.0f %%, too weak for stereo %.0f %%, Mid %.1f dB over its limit", p.what, mids_bad, mids,
                      sides_bad, sides, 100.0 * share * static_cast<double>(stereo), 100.0 * share * static_cast<double>(synthesized),
                      100.0 * share * static_cast<double>(weak_said), share * margin);
        check(unlocked == 0 && mids > 20 && mids_bad == 0 && sides > 20 &&
                  (p.stereo ? sides_bad == 0 && stereo == n && weak_said == 0
                            : sides_bad > sides / 2 && stereo == 0 && weak_said == n), m);
    }
    // The sound never stops, least of all where the Side goes and comes.
    size_t run = 0, longest = 0;
    std::string where;
    for (size_t i = first; i < std::min(total, static_cast<size_t>(38.5 * 48000)); ++i) {
        const bool none = h.lr[2 * i] == 0.f && h.lr[2 * i + 1] == 0.f;
        if (!none && run > 48) {
            std::snprintf(m, sizeof(m), " %.0f ms at %.2f s,", static_cast<double>(run) / 48.0, static_cast<double>(i - run) / 48000.0);
            where += m;
        }
        run = none ? run + 1 : 0;
        longest = std::max(longest, run);
    }
    std::snprintf(m, sizeof(m), "no sound for %.1f ms at most (%s )", static_cast<double>(longest) / 48.0, where.c_str());
    check(longest < 480, m);
    if (voice) {
        const Separation s = separation(h.lr, first + 48000, 12 * 48000);
        std::snprintf(m, sizeof(m), "the silent side is %.1f and %.1f dB down", s.left_db, s.right_db);
        check(s.left_db > 20.0 && s.right_db > 20.0, m);
        const Separation again = separation(h.lr, 34 * 48000, 38 * 48000);
        std::snprintf(m, sizeof(m), "and again after the weak part: %.1f and %.1f dB", again.left_db, again.right_db);
        check(again.left_db > 20.0 && again.right_db > 20.0, m);
    } else {
        for (const size_t at : {size_t{5}, size_t{35}}) {
            const double l = tone(h.lr, 0, 1000.0, at * 48000, 96000), r = tone(h.lr, 1, 1500.0, at * 48000, 96000);
            const double into_l = 20.0 * std::log10(tone(h.lr, 0, 1500.0, at * 48000, 96000) / r + 1e-9);
            const double into_r = 20.0 * std::log10(tone(h.lr, 1, 1000.0, at * 48000, 96000) / l + 1e-9);
            std::snprintf(m, sizeof(m), "at %zu s: left %.3f, right %.3f of 0.400 sent, crosstalk %.1f and %.1f dB", at, l, r,
                          into_l, into_r);
            check(std::abs(l - 0.4) < 0.04 && std::abs(r - 0.4) < 0.04 && into_l < -25.0 && into_r < -25.0, m);
        }
    }
}

// A factory preset of stereo on two layers, as sender or listener loads it. The stream panel goes
// back to Mono, as a listener keeps it; sendFile() sets the sender's program.
template <int Slot>
void stereoPreset(AppState& st) {
    st.applyPreset(Slot);
    check(st.stream_configs[0].channels == 2, "the preset sets the stream to two channels");
    st.stream_configs[0].channels = 1;
}

// Each stereo preset, the whole way: what is sent and heard is a Mid and a Side on two layers.
void presetOnTheAir(int slot, Channel channel) {
    const AppState base;
    const PresetConfig& p = base.presets[static_cast<size_t>(slot)];
    const uint8_t mode = p.frame.layered_mode;
    std::printf("\n--- preset %s ---\n", p.name);
    const std::string name = "stereo_preset_" + std::to_string(slot);
    const std::string wav = name + "_in.wav", air = name + ".f32", rec = name + "_heard.wav";
    check(writeProgram(wav), "a two-channel program");
    const std::string sent = sendFile(wav, air, OpusApplication::Audio, mode, 10.0, 0.f, channel);
    check(sent.rfind("Mid ", 0) == 0, "the sender says " + sent);
    const Heard h = hearFile(air, rec, 9.0, channel);
    std::remove(air.c_str());
    check(h.stereo_s > 0.0, "the listener is shown Stereo");
    const bool looked = !h.looks.empty();
    check(looked && h.looks.back().s.layered && h.looks.back().s.rx_mode == mode &&
              h.looks.back().s.layer_codewords[0] > 0 && h.looks.back().s.layer_codewords[1] > 0 &&
              h.looks.back().s.layer_codewords_bad[1] == 0,
          "both layers are received");
}

// The station goes from an ordinary mode to one of two layers and back while a listener hears stereo
// voice. The listener reads of each change before it comes and hears nothing of it.
void changesOnTheAir(QCoreApplication&) {
    const uint8_t one = static_cast<uint8_t>(linkModeFor(Modulation::QAM16, FECRate::Rate_2_3)), two = 60;
    std::printf("\n--- stereo voice from %s to %s and back ---\n", linkModeName(one).c_str(), linkModeName(two).c_str());
    const std::string wav = "stereo_change_in.wav", air = "stereo_change.f32", rec = "stereo_change_heard.wav";
    const std::vector<float> lr = talkersByTurns(12.0, 1.5);
    check(writeFrames(wav, lr), "a two-channel program of 12 s");
    const double seconds = 80.0;
    uint64_t dropped = 1;
    (void)sendFile(wav, air, OpusApplication::VoIP, one, seconds, 0.f, nullptr, {{8.0, two}, {42.0, one}}, &dropped);
    check(dropped == 0, "the sender drops no audio");
    const Heard h = hearFile(air, rec, seconds - 1.0);
    std::remove(air.c_str());

    char m[300];
    struct Turn { double t; int from, to; double told_s; std::string text; };
    std::vector<Turn> turns;
    int mode = -1;
    double told_from = -1.0;
    std::string text;
    for (const Heard::Look& l : h.looks) {
        const std::string said = l.s.change_now ? std::string() : modeChangeText(l.s);
        if (l.s.rx_status == RxStatus::Receiving && l.s.rx_mode != mode) {
            if (mode >= 0) turns.push_back({l.t, mode, l.s.rx_mode, told_from < 0.0 ? 0.0 : l.t - told_from, text});
            mode = l.s.rx_mode;
            told_from = -1.0;
        }
        if (!said.empty() && told_from < 0.0) told_from = l.t;
        if (!said.empty()) text = said;
    }
    for (const Turn& t : turns)
        std::printf("  at %.2f s from mode %d to %d, told for %.1f s, last \"%s\"\n", t.t, t.from, t.to, t.told_s, t.text.c_str());
    check(turns.size() == 2 && turns[0].to == two && turns[1].to == one, "the listener follows both changes");
    if (turns.size() != 2) return;
    check(turns[0].told_s > 5.0 && turns[1].told_s > 5.0, "each is on the listener's screen more than 5 s before");
    size_t first = 0;
    const size_t total = std::min(h.lr.size() / 2, static_cast<size_t>((seconds - 2.0) * 48000.0));
    while (first < total && std::max(std::abs(h.lr[2 * first]), std::abs(h.lr[2 * first + 1])) < 0.01f) ++first;
    size_t run = 0, longest = 0;
    std::string where;
    for (size_t i = first; i < total; ++i) {
        const bool none = h.lr[2 * i] == 0.f && h.lr[2 * i + 1] == 0.f;
        if (!none && run > 48) {
            std::snprintf(m, sizeof(m), " %.0f ms at %.2f s,", static_cast<double>(run) / 48.0, static_cast<double>(i - run) / 48000.0);
            where += m;
        }
        run = none ? run + 1 : 0;
        longest = std::max(longest, run);
    }
    std::snprintf(m, sizeof(m), "no sound for %.1f ms at most (%s )", static_cast<double>(longest) / 48.0, where.c_str());
    check(longest < 480, m);
    std::printf("  made up at%s s\n", h.made_up_at.c_str());
    std::snprintf(m, sizeof(m), "%.0f ms made up where the packets came late", 1000.0 * h.made_up_s);
    check(h.made_up_s < 0.1, m);
    const double from[] = {first / 48000.0 + 1.0, turns[0].t + 1.5, turns[1].t + 1.5};
    const double to[]   = {turns[0].t, turns[1].t, static_cast<double>(total) / 48000.0};
    for (int i = 0; i < 3; ++i) {
        const Separation s = separation(h.lr, static_cast<size_t>(from[i] * 48000.0), static_cast<size_t>(to[i] * 48000.0));
        std::snprintf(m, sizeof(m), "from %.1f to %.1f s the silent side is %.1f and %.1f dB down", from[i], to[i], s.left_db, s.right_db);
        check(s.left_db > 20.0 && s.right_db > 20.0, m);
    }
    double narrow = 0.0, since = -1.0;
    for (const Heard::Look& l : h.looks) {
        if (h.stereo_s < 0.0 || l.t < h.stereo_s + 1.0 || l.t > seconds - 2.0) continue;
        if (l.image.kind == StreamAudio::Stereo) since = -1.0;
        else if (since < 0.0) since = l.t;
        else narrow = std::max(narrow, l.t - since);
    }
    std::snprintf(m, sizeof(m), "without the Side for %.2f s at most", narrow);
    check(h.stereo_s >= 0.0 && narrow < 1.5, m);
}

// From two layers to an ordinary mode that carries more than the strong layer and less than both: until
// the change is on the air the audio has to fit the two of them.
void changeOfRate(QCoreApplication&) {
    const uint8_t from = 60, to = 12;
    std::printf("\n--- stereo music from %s to %s ---\n", linkModeName(from).c_str(), linkModeName(to).c_str());
    const std::string wav = "stereo_rate_in.wav", air = "stereo_rate.f32", rec = "stereo_rate_heard.wav";
    check(writeProgram(wav), "a two-channel program");
    const double seconds = 45.0;
    uint64_t dropped = 1;
    const std::string sent = sendFile(wav, air, OpusApplication::Audio, from, seconds, 0.f, wideChannel, {{8.0, to}}, &dropped);
    const Heard h = hearFile(air, rec, seconds - 1.0, wideChannel);
    std::remove(air.c_str());
    char m[200];
    std::snprintf(m, sizeof(m), "the sender drops no audio (%llu frames)", static_cast<unsigned long long>(dropped));
    check(dropped == 0, m);
    std::printf("  sent at the end: %s\n", sent.c_str());
    int mode = -1;
    double at = -1.0;
    for (const Heard::Look& l : h.looks) {
        if (l.s.rx_status != RxStatus::Receiving || l.s.rx_mode == mode) continue;
        if (mode == from && l.s.rx_mode == to) at = l.t;
        mode = l.s.rx_mode;
    }
    std::snprintf(m, sizeof(m), "the listener follows the change (at %.2f s)", at);
    check(at > 9.0 && mode == to, m);
    size_t first = 0, run = 0, longest = 0;
    const size_t total = std::min(h.lr.size() / 2, static_cast<size_t>((seconds - 2.0) * 48000.0));
    while (first < total && std::abs(h.lr[2 * first]) < 0.01f) ++first;
    for (size_t i = first; i < total; ++i) {
        run = h.lr[2 * i] == 0.f && h.lr[2 * i + 1] == 0.f ? run + 1 : 0;
        longest = std::max(longest, run);
    }
    std::snprintf(m, sizeof(m), "no sound for %.1f ms at most, %.0f ms made up", static_cast<double>(longest) / 48.0, 1000.0 * h.made_up_s);
    check(longest < 480, m);
}

// The longest silence of a recording between its first sound and `to_s`, in samples.
size_t longestSilence(const std::vector<float>& lr, double to_s) {
    const size_t total = std::min(lr.size() / 2, static_cast<size_t>(to_s * 48000.0));
    size_t i = 0, run = 0, longest = 0;
    while (i < total && std::max(std::abs(lr[2 * i]), std::abs(lr[2 * i + 1])) < 0.01f) ++i;
    if (i == total) return total;
    for (; i < total; ++i) {
        run = lr[2 * i] == 0.f && lr[2 * i + 1] == 0.f ? run + 1 : 0;
        longest = std::max(longest, run);
    }
    return longest;
}

// Left and right in opposite phase: the Mid is silent and takes next to nothing of the strong layer, and
// the weak one is full of Sides. Every one of them is sent.
void oppositePhase(QCoreApplication&) {
    std::printf("\n--- a program in opposite phase, in layered mode 60 ---\n");
    const std::string wav = "stereo_opposite_in.wav", air = "stereo_opposite.f32", rec = "stereo_opposite_heard.wav";
    std::vector<float> lr = talkersByTurns(12.0, 1.5);
    for (size_t i = 0; i < lr.size(); i += 2) {
        lr[i] += lr[i + 1];
        lr[i + 1] = -lr[i];
    }
    check(writeFrames(wav, lr), "a program of 12 s");
    for (const OpusApplication content : {OpusApplication::Audio, OpusApplication::VoIP}) {
        uint64_t dropped = 1;
        const std::string sent = sendFile(wav, air, content, 60, 24.0, 0.f, wideChannel, {}, &dropped);
        const Heard h = hearFile(air, rec, 23.0, wideChannel);
        std::remove(air.c_str());
        char m[200];
        std::snprintf(m, sizeof(m), "%s, %s: the true Side is heard %.1f %% of the time",
                      content == OpusApplication::Audio ? "music" : "voice", sent.c_str(), 100.0 * h.part);
        check(h.part > 0.995, m);
        std::snprintf(m, sizeof(m), "the sender drops no audio (%llu frames)", static_cast<unsigned long long>(dropped));
        check(dropped == 0, m);
    }
}

// Two modes picked before the engine comes to the first: one change to the last of them is announced.
// Its rate has no room for the layered mode's Mid and a Side beside it, and the program stays stereo.
void twoPicks(QCoreApplication&) {
    std::printf("\n--- stereo voice from %s to %s, past %s ---\n", linkModeName(62).c_str(), linkModeName(12).c_str(),
                linkModeName(14).c_str());
    const std::string wav = "stereo_picks_in.wav", air = "stereo_picks.f32", rec = "stereo_picks_heard.wav";
    check(writeFrames(wav, talkersByTurns(12.0, 1.5)), "a two-channel program of 12 s");
    const double seconds = 50.0;
    uint64_t dropped = 1;
    const std::string sent = sendFile(wav, air, OpusApplication::VoIP, 62, seconds, 0.f, nullptr, {{8.0, 12, 14}}, &dropped);
    const Heard h = hearFile(air, rec, seconds - 1.0);
    std::remove(air.c_str());
    std::string modes;
    int mode = -1;
    double told_from = -1.0, told_s = 0.0;
    for (const Heard::Look& l : h.looks) {
        if (l.s.rx_status == RxStatus::Receiving && l.s.rx_mode != mode) {
            if (mode >= 0 && told_from >= 0.0) told_s = l.t - told_from;
            mode = l.s.rx_mode;
            modes += " " + std::to_string(mode);
        }
        if (mode == 62 && told_from < 0.0 && !modeChangeText(l.s).empty()) told_from = l.t;
    }
    char m[200];
    std::snprintf(m, sizeof(m), "the listener receives modes%s, told for %.1f s before", modes.c_str(), told_s);
    check(modes == " 62 12" && told_s > 5.0, m);
    std::snprintf(m, sizeof(m), "stereo all the time: the true Side is heard %.1f %% of it, at the end %s", 100.0 * h.part, sent.c_str());
    check(h.part > 0.98 && sent.rfind("Mid ", 0) == 0, m);
    std::snprintf(m, sizeof(m), "no sound for %.1f ms at most, %.0f ms made up; the sender drops %llu frames",
                  static_cast<double>(longestSilence(h.lr, seconds - 2.0)) / 48.0, 1000.0 * h.made_up_s,
                  static_cast<unsigned long long>(dropped));
    check(longestSilence(h.lr, seconds - 2.0) < 480 && dropped == 0, m);
}

// A change from the least mode to a high one: the listener's filter is that of the mode it hears, and has
// to serve the new one from its first frame.
void changeUp(QCoreApplication&, const char* what, Channel channel) {
    const uint8_t from = static_cast<uint8_t>(linkModeFor(Modulation::QPSK, FECRate::Rate_1_2));
    const uint8_t to = static_cast<uint8_t>(linkModeFor(Modulation::QAM64, FECRate::Rate_2_3));
    std::printf("\n--- %s, from %s to %s ---\n", what, linkModeName(from).c_str(), linkModeName(to).c_str());
    const std::string wav = "stereo_up_in.wav", air = "stereo_up.f32", rec = "stereo_up_heard.wav";
    check(writeFrames(wav, talkersByTurns(12.0, 1.5)), "a two-channel program of 12 s");
    const double seconds = 60.0;
    uint64_t dropped = 1;
    (void)sendFile(wav, air, OpusApplication::VoIP, from, seconds, 0.f, channel, {{6.0, to}}, &dropped);
    const Heard h = hearFile(air, rec, seconds - 1.0, channel);
    std::remove(air.c_str());
    std::string modes;
    int mode = -1;
    double at = -1.0, away = 0.0, last = 0.0;
    bool locked = false;
    for (const Heard::Look& l : h.looks) {
        const bool now = l.s.rx_status == RxStatus::Receiving;
        if (locked && !now) away += l.t - last;
        locked = locked || now;
        last = l.t;
        if (!now || l.s.rx_mode == mode) continue;
        if (mode >= 0) at = l.t;
        mode = l.s.rx_mode;
        modes += " " + std::to_string(mode);
    }
    char m[200];
    std::snprintf(m, sizeof(m), "the listener receives modes%s, the second from %.2f s on", modes.c_str(), at);
    check(modes == " " + std::to_string(from) + " " + std::to_string(to) && at > 7.0, m);
    std::snprintf(m, sizeof(m), "%.0f of %.0f containers lost, %.2f s without the station after the first lock; the sender drops %llu frames",
                  h.lost, h.containers, away, static_cast<unsigned long long>(dropped));
    check(h.lost == 0.0 && h.containers > 50.0 && away == 0.0 && dropped == 0, m);
    std::snprintf(m, sizeof(m), "no sound for %.1f ms at most, %.0f ms made up", static_cast<double>(longestSilence(h.lr, seconds - 2.0)) / 48.0,
                  1000.0 * h.made_up_s);
    // At the least mode's rate the codec gives zeros between two syllables. A gap in the playing takes 250 ms.
    check(longestSilence(h.lr, seconds - 2.0) < 1920, m);
}

// The link of a station with the default settings, or on another channel.
CarrierLinkConfig defaultLink(Channel channel = nullptr) {
    AppState st;
    if (channel) channel(st);
    for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    if (!startSimulated(eng)) return {};
    const CarrierLinkConfig cfg = eng.linkConfigSnapshot(0);
    eng.shutdown();
    return cfg;
}

// 300 ppm of pace and forced quiet cuts: R stays half of L, sample for sample.
void lane(QCoreApplication&) {
    std::printf("\n--- lane: pace and quiet cuts act on both channels ---\n");
    AppState st;
    st.tx_enabled = false;
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    if (!startSimulated(eng)) return;
    eng.paceMonitorForTest(0, 300.0, 48000);
    std::vector<float> in(2 * 4800), out;
    size_t fed = 0;
    const auto run = [&](int blocks, bool right_only) {
        for (int block = 0; block < blocks; ++block) {
            const bool quiet = !right_only && block % 10 >= 3 && block % 10 < 7;
            for (size_t i = 0; i < 4800; ++i) {
                const float x = quiet ? 0.f
                    : static_cast<float>(0.4 * std::sin(0.13 * static_cast<double>(fed + i)));
                in[2 * i] = right_only ? 0.f : x;
                in[2 * i + 1] = right_only ? x : 0.5f * x;
            }
            fed += 4800;
            eng.queueMonitorForTest(0, in.data(), 4800);
            std::vector<float> got(2 * 4800);
            const size_t n = eng.readMonitorFrames(got.data(), 4800);
            out.insert(out.end(), got.begin(), got.begin() + static_cast<std::ptrdiff_t>(2 * n));
        }
    };
    run(80, false);
    const size_t both = out.size() / 2;
    double worst = 0.0;
    for (size_t i = 0; i < both; ++i)
        worst = std::max(worst, static_cast<double>(std::abs(out[2 * i + 1] - 0.5f * out[2 * i])));
    check(both + 4800 < fed, "quiet blocks were cut");
    check(worst < 1e-5, "left and right stay in step to the sample");
    // Sound on the right only: nothing is quiet, so nothing may be cut.
    run(20, true);
    check(out.size() / 2 - both + 200 > 20 * 4800, "a block with sound on one side only is not cut");
    eng.shutdown();
}

} // namespace

// One of the parts below by name, or all of them.
int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    const std::string part = argc > 1 ? argv[1] : "";
    const auto runs = [&](const char* name) { return part.empty() || part == name; };
    bool ran = false;
    if (runs("reception")) {
        ran = true;
        lane(app);
        reception(app, 0, 2);
        reception(app, 0, 1);
        reception(app, 3, 2);
        onTheAir(app);
    }
    const CarrierLinkConfig link = defaultLink();
    if (runs("voice")) {
        ran = true;
        for (const uint32_t kbps : {24u, 32u, 64u}) voiceOnTheAir(app, link, kbps);
    }
    if (runs("losses")) {
        ran = true;
        lossesOnTheAir(app, link);
        lossesOfTheOther(app);
    }
    if (runs("layers-music")) {
        ran = true;
        layersOnTheAir(app, defaultLink(wideChannel), 60, OpusApplication::Audio, wideChannel);
    }
    if (runs("layers-voice")) {
        ran = true;
        layersOnTheAir(app, link, 60, OpusApplication::VoIP);
    }
    if (runs("layers-search")) {
        ran = true;
        g_search = true;
        std::printf("\n(the listener also searches without a preamble)\n");
        layersOnTheAir(app, link, 60, OpusApplication::VoIP);
        g_no_preambles = true;
        std::printf("\n(and the station sends none)\n");
        layersOnTheAir(app, defaultLink(wideChannel), 60, OpusApplication::Audio, wideChannel);
        g_search = g_no_preambles = false;
    }
    if (runs("layers-presets")) {
        ran = true;
        presetOnTheAir(8, stereoPreset<8>);
        presetOnTheAir(9, stereoPreset<9>);
        presetOnTheAir(10, stereoPreset<10>);
    }
    if (runs("changes")) {
        ran = true;
        changesOnTheAir(app);
        changeOfRate(app);
    }
    if (runs("upward")) {
        ran = true;
        changeUp(app, "default plan", nullptr);
        changeUp(app, "40 kHz wide, device at 192 kHz", fastDevice);
    }
    if (runs("sending")) {
        ran = true;
        oppositePhase(app);
        twoPicks(app);
    }
    check(ran, "a part of that name");
    std::printf("\n%d passed, %d failed\n", g_passed, g_failed);
    return g_failed ? 1 : 0;
}
