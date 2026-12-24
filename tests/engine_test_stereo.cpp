// A listener's engine and a two-channel program: reception from an I/Q recording to the monitor,
// the recording, and the readout; and the monitor lane under pace control and quiet cuts.
#include "engine_test_common.hpp"

#include "../include/carrier_link.hpp"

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
        if (st.stream_audio[stream] == StreamAudio::Mono) mono_shown = mono_shown || !stereo_shown;
        if (st.stream_audio[stream] == StreamAudio::Stereo) {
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

// Two seconds of a program, 16 bits at 48 kHz: 1000 Hz on the left, 1500 Hz on the right. It joins
// up with itself, so a source that repeats the file plays two steady tones.
bool writeProgram(const std::string& path) {
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    std::vector<uint8_t> b;
    const auto put = [&b](uint32_t v, int bytes) {
        for (int i = 0; i < bytes; ++i) b.push_back(static_cast<uint8_t>(v >> (8 * i)));
    };
    const auto name = [&b](const char* s) { b.insert(b.end(), s, s + 4); };
    constexpr uint32_t kFrames = 96000;
    name("RIFF"); put(36 + 4 * kFrames, 4); name("WAVE");
    name("fmt "); put(16, 4); put(1, 2); put(2, 2); put(48000, 4); put(192000, 4); put(4, 2); put(16, 2);
    name("data"); put(4 * kFrames, 4);
    for (uint32_t i = 0; i < kFrames; ++i)
        for (const double hz : {1000.0, 1500.0}) {
            const double v = 0.4 * 32767.0 * std::sin(6.283185307179586 * hz * i / 48000.0);
            put(static_cast<uint32_t>(static_cast<int32_t>(std::lround(v))), 2);
        }
    const bool ok = std::fwrite(b.data(), 1, b.size(), f) == b.size();
    return std::fclose(f) == 0 && ok;
}

// The whole way: a two-channel file, the transmitter, its real passband, and the receiver of another
// engine that keeps its defaults (its stream panel says Mono, and its own mode is another one).
void onTheAir(QCoreApplication&) {
    std::printf("\n--- a stereo file, sent by one engine and heard by another ---\n");
    const std::string wav = "stereo_air_in.wav", air = "stereo_air.f32", rec = "stereo_air_out.wav";
    check(writeProgram(wav), "a two-channel program");
    std::remove(air.c_str());
    {
        AppState st;
        for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
        StreamConfig& sc = st.stream_configs[0];
        sc.enabled = true;
        sc.channels = 2;
        sc.bitrate_bps = 64000;
        sc.source = StreamAudioSource::File;
        std::snprintf(sc.file_path, sizeof(sc.file_path), "%s", wav.c_str());
        setModcod(st, Modulation::QAM256, FECRate::Rate_3_4);
        st.tx_enabled = true;
        DataBridge bridge(st);
        AudioEngine eng(st, bridge);
        AudioEngineConfig ec;
        ec.tone_amplitude = 0.f;
        ec.loopback_real_if = true;
        ec.tx_passband_tap_path = air;
        eng.setEngineConfig(ec);
        if (!startSimulated(eng)) return;
        driveSim(eng, 9.0, {});
        std::string sent;
        {
            std::lock_guard<std::mutex> lk(st.mtx);
            sent = st.engine_status.stream_sent[0];
        }
        eng.shutdown();
        check(sent.rfind("Stereo ", 0) == 0, "the sender says it sends stereo (" + sent + ")");
    }
    check(fileSize(air) > 8LL * 48000 * 4, "eight seconds on the air");

    AppState st;
    for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
    st.tx_enabled = false;
    check(st.stream_configs[0].channels == 1, "the listener's stream panel says Mono");
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    AudioEngineConfig ec;
    ec.tone_amplitude = 0.f;
    ec.loopback_real_if = true;
    ec.rx_passband_source_path = air;
    eng.setEngineConfig(ec);
    if (!startSimulated(eng)) return;
    std::vector<float> heard;
    bool shown = false, recording = false;
    const size_t frames = 48 * static_cast<size_t>(eng.engineConfig().process_interval_ms);
    while (heard.size() < 2 * 9 * 48000) {
        eng.runSimulatedTicks(1);
        QCoreApplication::processEvents();
        std::vector<float> block(2 * frames, 0.f);
        (void)eng.readMonitorFrames(block.data(), frames);
        heard.insert(heard.end(), block.begin(), block.end());
        {
            std::lock_guard<std::mutex> lk(st.mtx);
            shown = shown || st.stream_audio[0] == StreamAudio::Stereo;
        }
        if (shown && !recording) recording = eng.startStreamRecording(0, rec);
    }
    eng.stopStreamRecording(0);
    const Wav w = readRecording(rec);
    eng.shutdown();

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
    check(shown, "the listener's panel shows Stereo");
    check(recording && w.channels == 2 && w.lr.size() > 2 * 2 * 48000, "its recording has two channels");
    std::remove(air.c_str());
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

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    lane(app);
    reception(app, 0, 2);
    reception(app, 0, 1);
    reception(app, 3, 2);
    onTheAir(app);
    std::printf("\n%d passed, %d failed\n", g_passed, g_failed);
    return g_failed ? 1 : 0;
}
