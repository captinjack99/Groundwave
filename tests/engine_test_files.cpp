/**
 * @file engine_test_files.cpp
 * The engine's files and devices: stream and IQ recordings, IQ replay, a
 * setting changed while the engine starts, and an input that delivers nothing.
 */
#include "engine_test_common.hpp"

#include <memory>

namespace {

struct Rig {
    AppState st;
    DataBridge bridge{st};
    std::unique_ptr<AudioEngine> eng;
    std::vector<std::string> notices;

    explicit Rig(QCoreApplication& app) {
        st.stream_configs[0].enabled = true;
        toneStreams(st);
        st.tx_enabled = true;
        eng = std::make_unique<AudioEngine>(st, bridge);
        QObject::connect(eng.get(), &AudioEngine::engineError, &app, [this](const QString& m) {
            notices.push_back(m.toStdString());
        });
    }
    ~Rig() { if (eng) eng->shutdown(); }
    void run(double seconds) {
        for (int i = 0, n = static_cast<int>(seconds * 100 + 0.5); i < n; ++i) {
            eng->runSimulatedTicks(1);
            if (i % 10 == 0) QCoreApplication::processEvents();
        }
        QCoreApplication::processEvents();
    }
    size_t said(const std::string& part) const {
        size_t n = 0;
        for (const std::string& s : notices) n += s.find(part) != std::string::npos ? 1 : 0;
        return n;
    }
    void sampleRate(uint32_t rate) {
        std::lock_guard<std::mutex> lk(st.mtx);
        st.device_rate_automatic = false;
        st.modem.sample_rate = rate;
        st.ofdm.sample_rate = rate;
    }
};

uint32_t wavField(const std::string& path, long at) {
    uint32_t v = 0;
    if (std::FILE* f = std::fopen(path.c_str(), "rb")) {
        if (std::fseek(f, at, SEEK_SET) != 0 || std::fread(&v, 4, 1, f) != 1) v = 0;
        std::fclose(f);
    }
    return v;
}
uint32_t wavDataBytes(const std::string& path) { return wavField(path, 40); }
uint32_t wavRate(const std::string& path) { return wavField(path, 24); }

// An IQ file of `frames` zero samples.
bool writeIQ(const std::string& path, uint32_t rate, size_t frames) {
    IQRecorder r;
    if (!r.open(path, rate)) return false;
    const ComplexBuf block(1u << 16, ComplexSample(0.f, 0.f));
    for (size_t done = 0; done < frames; done += block.size())
        r.write(block.data(), std::min(block.size(), frames - done));
    const bool ok = !r.writeFailed();
    r.close();
    return ok;
}

void testReplayPace(QCoreApplication& app) {
    std::printf("\n--- replay-pace: an IQ file is replayed at its own speed ---\n");
    const std::string iq = outDir() + "/engine_files_pace.wav";
    Rig r(app);
    if (!startSimulated(*r.eng)) return;
    r.run(2.0);
    check(r.eng->startIQRecording(iq), "the input is recorded");
    r.run(4.0);
    r.eng->stopIQRecording();
    { std::lock_guard<std::mutex> lk(r.st.mtx); r.st.tx_enabled = false; }
    r.run(1.0);
    check(r.eng->startIQPlayback(iq), "the recording is replayed");
    r.run(3.0);
    check(r.said("reached the end") == 0, "3 s into a 4 s file, it is still playing");
    r.run(2.0);
    check(r.said("reached the end") == 1, "5 s after its start it has ended");
    std::remove(iq.c_str());
}

void testRecordClose(QCoreApplication& app) {
    std::printf("\n--- record-close: a stream recording states its length ---\n");
    const std::string wav = outDir() + "/engine_files_close.wav";
    Rig r(app);
    if (!startSimulated(*r.eng)) return;
    r.run(1.0);
    check(r.eng->startStreamRecording(0, wav), "the decoded audio is recorded");
    r.run(8.0);
    const uint32_t running = wavDataBytes(wav);
    check(running >= 2 * 2 * 48000,
          "while it records, the header on disk states " + std::to_string(running) + " bytes");
    r.eng->shutdown();
    r.eng.reset();   // as when the window closes
    const long long size = fileSize(wav);
    check(size > 44 + 4 * 48000 && wavDataBytes(wav) == static_cast<uint32_t>(size - 44),
          "after the engine is gone, the header states " + std::to_string(wavDataBytes(wav)) +
              " of " + std::to_string(size - 44) + " bytes");
    std::remove(wav.c_str());
}

void testRecordLimits(QCoreApplication& app) {
    std::printf("\n--- record-limits: a full disk and a full WAV file ---\n");
    const std::string wav = outDir() + "/engine_files_limit.wav";
    Rig r(app);
    if (!startSimulated(*r.eng)) return;
    r.run(1.0);
    r.eng->setRecordingLimitsForTest(100000, 0);
    check(r.eng->startStreamRecording(0, wav), "a recording starts");
    r.run(4.0);
    check(!r.eng->isStreamRecording(0) && r.said("could not be written") == 1,
          "a disk that is full ends it with one sentence");
    check(wavDataBytes(wav) <= 100000 && wavDataBytes(wav) == static_cast<uint32_t>(fileSize(wav) - 44),
          "and the header states what the file holds");
    r.eng->setRecordingLimitsForTest(0, 100000);
    check(r.eng->startStreamRecording(0, wav), "another starts");
    r.run(4.0);
    check(!r.eng->isStreamRecording(0) && r.said("4 GB") == 1, "the WAV limit ends it with one sentence");
    check(wavDataBytes(wav) == 100000 && fileSize(wav) == 100044,
          "the file holds exactly the most it can state");
    check(r.eng->startIQRecording(wav), "an IQ recording starts");
    r.run(1.0);
    check(!r.eng->isIQRecording() && r.said("IQ recording stopped at 4 GB") == 1, "the WAV limit ends it with one sentence");
    check(wavDataBytes(wav) == 100000 && fileSize(wav) == 100044, "and its file holds exactly the most it can state");
    r.eng->setRecordingLimitsForTest(0, 0);
    check(r.eng->startStreamRecording(0, wav), "stream 0 is recorded");
    r.run(0.1);
    check(!r.eng->startStreamRecording(1, wav) && r.eng->isStreamRecording(0),
          "stream 1 is not recorded into the same file, and stream 0 goes on");
    r.run(0.1);
    check(r.said("stream 0 is being recorded into") == 1, "with a sentence that names stream 0");
    r.eng->stopStreamRecording(0);
    std::remove(wav.c_str());
}

void testStartChange(QCoreApplication& app) {
    std::printf("\n--- start-change: a setting changed while the engine starts ---\n");
    Rig r(app);
    AudioEngineConfig ec;
    std::atomic<bool> opening{false};
    ec.test_rate_lists = true;
    ec.test_playback_rates = {48000};
    ec.test_capture_rates = {48000};
    ec.test_open = [&](uint32_t, DeviceStreamPolicy) {   // a device that takes 0.8 s to open
        opening = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(800));
        return std::string();
    };
    r.eng->setEngineConfig(ec);
    r.eng->enableSimulatedTicks();
    r.eng->startup();
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    { std::lock_guard<std::mutex> lk(r.st.mtx); r.st.ofdm.modulation = Modulation::QAM16; }
    const bool early = !r.eng->isRunning();
    r.eng->onConfigChanged();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (!r.eng->isRunning() && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    check(early && r.eng->isRunning(), "the change came before the engine was up");
    r.run(1.0);
    check(linkMode(r.eng->linkConfigSnapshot(0).tx_mode)->mod == Modulation::QAM16,
          "the engine sends the mode the settings say");
}

void testIqRate(QCoreApplication& app) {
    std::printf("\n--- iq-rate: IQ files and the sample rate ---\n");
    const std::string a = outDir() + "/engine_files_rate_a.wav";
    const std::string b = outDir() + "/engine_files_rate_b.wav";
    {
        Rig r(app);
        r.sampleRate(96000);
        check(r.eng->startIQRecording(a), "a recording starts before the engine");
        r.eng->stopIQRecording();
        check(wavRate(a) == 96000, "its header has the rate the engine will run at: " +
                                       std::to_string(wavRate(a)));
    }
    Rig r(app);
    r.sampleRate(48000);
    if (!startSimulated(*r.eng)) return;
    r.run(1.0);
    check(r.eng->startIQRecording(a), "a recording starts at 48 kHz");
    r.run(1.0);
    r.sampleRate(96000);
    r.eng->onConfigChanged();
    r.run(2.0);
    check(!r.eng->isIQRecording() && r.said("IQ recording stopped") == 1,
          "a change of rate ends it with one sentence");
    check(wavRate(a) == 48000 && wavDataBytes(a) <= 48000u * 8u * 11u / 10u,
          "the file holds the 48 kHz part only");
    check(writeIQ(b, 48000, 48000), "a 48 kHz file");
    check(!r.eng->startIQPlayback(b), "it is not replayed at 96 kHz");
    r.run(0.1);
    check(r.said("48000") >= 1 && r.said("IQ replay refused") == 1, "and both rates are named");
    std::remove(a.c_str());
    std::remove(b.c_str());
}

void testReplayLoad(QCoreApplication& app) {
    std::printf("\n--- replay-load: the engine runs while an IQ file loads ---\n");
    const std::string small = outDir() + "/engine_files_small.wav";
    const std::string big = outDir() + "/engine_files_big.wav";
    check(writeIQ(small, 48000, 48000 * 600) && writeIQ(big, 48000, 48000 * 1500), "two files");
    Rig r(app);
    if (!startSimulated(*r.eng)) return;
    r.run(1.0);
    check(r.eng->startIQPlayback(small), "one replays");
    r.run(0.5);
    std::atomic<bool> done{false};
    double load = 0.0, worst = 0.0;
    std::thread loader([&] {
        const auto t = std::chrono::steady_clock::now();
        (void)r.eng->startIQPlayback(big);
        load = std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
        done = true;
    });
    while (!done) {
        const auto t = std::chrono::steady_clock::now();
        r.eng->runSimulatedTicks(1);
        worst = std::max(worst, std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count());
    }
    loader.join();
    char m[160];
    std::snprintf(m, sizeof(m), "the file loads in %.2f s; the longest tick in that time takes %.3f s", load, worst);
    check(worst < 0.5 * load, m);
    std::remove(small.c_str());
    std::remove(big.c_str());
}

void testInputSilent(QCoreApplication& app) {
    std::printf("\n--- input-silent: a radio input that delivers nothing ---\n");
    Rig r(app);
    r.sampleRate(48000);
    AudioEngineConfig ec;
    ec.use_hw_audio = true;
    ec.test_null_device = true;
    r.eng->setEngineConfig(ec);
    if (!startSimulated(*r.eng)) return;
    auto wall = [&](double s) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(s);
        while (std::chrono::steady_clock::now() < end) {
            r.run(0.01);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    };
    wall(2.0);
    check(r.said("delivered nothing") == 0, "a device that delivers silence is not reported");
    r.eng->setInputSilentForTest(true);
    wall(2.5);
    check(r.said("delivered nothing") == 1, "one that delivers nothing is, once");
    r.eng->setInputSilentForTest(false);
    wall(0.5);
    check(r.said("delivering sound again") == 1, "and its return is");
}

}  // namespace

int main(int argc, char** argv) {
    const Program program = {
        {
            {"replay-pace", testReplayPace},
            {"record-close", testRecordClose},
            {"record-limits", testRecordLimits},
            {"start-change", testStartChange},
            {"iq-rate", testIqRate},
            {"replay-load", testReplayLoad},
            {"input-silent", testInputSilent},
        },
        {}};
    return runProgram(program, argc, argv);
}
