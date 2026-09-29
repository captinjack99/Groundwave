/**
 * @file engine_test.cpp
 * @brief The real AudioEngine, headless, across mid-flight modcod changes.
 *
 * Every other suite drives the DSP objects directly; this one runs the
 * engine the GUI runs — its own thread, the loopback modem on a virtual
 * transmit clock, the per-frame TX/RX coding chains, the PLS-driven receive
 * switch and the full rebuild a configuration change triggers — and holds it
 * across the changes that used to be able to swap a decoder while a
 * stale-sized LLR buffer was in flight:
 *
 *   1. a steady link (QPSK 1/2): every received frame passes CRC;
 *   2. VCM schedules switched ON THE FLY (setEngineConfig, no rebuild): the
 *      transmitter changes rate AND constellation from one frame to the next
 *      (QPSK 1/2 <-> 16-QAM 3/4 in pairs, then 64-QAM 5/6 <-> QPSK 1/4 on
 *      every frame) and the receiver must follow each change through the PLS
 *      without losing a frame or the lock;
 *   3. configuration changes the way the GUI makes them (AppState edit +
 *      onConfigChanged, i.e. teardown and rebuild), twice in quick
 *      succession and then once more: the link must come back and decode at
 *      each new modcod.
 *
 * Needs Qt Core (the engine is a QObject on a QThread) but no display: it
 * runs under QCoreApplication. Stream audio is silent so the always-on
 * monitor output plays nothing on a developer's speakers.
 *
 * Run with:  ./engine_test
 * Exits non-zero if any assertion fails.
 */

#include "audio_engine.hpp"
#include "data_bridge.hpp"
#include "sync_fsm.hpp"

#include <QCoreApplication>
#include <QObject>
#include <QString>
#include <QTimer>

#include <cstdio>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_passed = 0;
int g_failed = 0;

void check(bool ok, const std::string& msg) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", msg.c_str());
    if (ok) ++g_passed; else ++g_failed;
}

struct Snapshot {
    ModemStats   stats;
    EngineStatus status;
    Modulation   modulation = Modulation::QPSK;
    FECRate      fec        = FECRate::Rate_1_2;
};

Snapshot snapshot(AppState& st) {
    std::lock_guard<std::mutex> lk(st.mtx);
    Snapshot s;
    s.stats      = st.stats;
    s.status     = st.engine_status;
    s.modulation = st.ofdm.modulation;
    s.fec        = st.frame.fec_rate;
    return s;
}

struct Step {
    double seconds;                                    // when to act
    std::function<void(AudioEngine&, AppState&)> act;  // what to do
};

struct Run {
    std::vector<Snapshot> before_step;   // snapshot taken just before each step
    Snapshot end;
    std::vector<std::string> notices;
};

Run runEngine(QCoreApplication& app,
              const std::function<void(AppState&, AudioEngineConfig&)>& setup,
              double seconds, const std::vector<Step>& steps) {
    AppState st;
    for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
    AudioEngineConfig ec;
    ec.tone_amplitude = 0.f;
    setup(st, ec);
    st.tx_enabled = true;

    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    Run r;
    QObject::connect(&eng, &AudioEngine::engineError, &app,
                     [&r](const QString& m) { r.notices.push_back(m.toStdString()); });
    eng.setEngineConfig(ec);
    eng.startup();
    for (const Step& step : steps) {
        QTimer::singleShot(static_cast<int>(step.seconds * 1000.0), &app,
                           [&r, &eng, &st, &step]() {
                               r.before_step.push_back(snapshot(st));
                               step.act(eng, st);
                           });
    }
    QTimer::singleShot(static_cast<int>(seconds * 1000.0), &app,
                       &QCoreApplication::quit);
    app.exec();
    r.end = snapshot(st);
    eng.shutdown();
    QCoreApplication::processEvents();
    return r;
}

std::string counts(const ModemStats& s) {
    char b[160];
    std::snprintf(b, sizeof(b), "tx %llu, rx %llu, ok %llu, bad %llu, sync %s",
                  static_cast<unsigned long long>(s.frames_tx),
                  static_cast<unsigned long long>(s.frames_rx),
                  static_cast<unsigned long long>(s.frames_ok),
                  static_cast<unsigned long long>(s.frames_bad),
                  syncStateName(s.sync_state));
    return b;
}

// Frames each window must deliver. The loopback runs in real time: at the
// default configuration a QPSK 1/2 frame is 108.5 ms on air, about 9 frames
// a second, and every window below is at least 2.5 s long (the first one
// includes start-up and acquisition). The floor is a fraction of that so a
// loaded CI machine or an unoptimised build that falls behind real time
// still passes, while a link that stopped decoding cannot.
constexpr unsigned long long kMinFramesPerWindow = 5;

void testSteady(QCoreApplication& app) {
    std::printf("\n=== 1. Steady link, QPSK 1/2 ===\n");
    const Run r = runEngine(app, [](AppState&, AudioEngineConfig&) {}, 3.0, {});
    const ModemStats& s = r.end.stats;
    check(s.frames_ok >= 2 * kMinFramesPerWindow && s.frames_bad == 0 &&
              s.sync_state >= SyncState::Locked,
          "every received frame passes CRC and the link is locked (" +
              counts(s) + ")");
}

void testVcmOnTheFly(QCoreApplication& app) {
    std::printf("\n=== 2. VCM switched on the fly (no rebuild) ===\n");
    const std::vector<Step> steps = {
        {2.5, [](AudioEngine& e, AppState&) {
             AudioEngineConfig c = e.engineConfig();
             c.vcm = createStereoVCM(Modulation::QPSK, FECRate::Rate_1_2,
                                     Modulation::QAM16, FECRate::Rate_3_4, 2, 2);
             e.setEngineConfig(c);
         }},
        {5.0, [](AudioEngine& e, AppState&) {
             AudioEngineConfig c = e.engineConfig();
             c.vcm = createStereoVCM(Modulation::QAM64, FECRate::Rate_5_6,
                                     Modulation::QPSK, FECRate::Rate_1_4, 1, 1);
             e.setEngineConfig(c);
         }},
    };
    const Run r = runEngine(app, [](AppState&, AudioEngineConfig&) {}, 7.5, steps);
    if (r.before_step.size() != steps.size()) {
        check(false, "the scheduled changes ran");
        return;
    }
    const ModemStats& a = r.before_step[0].stats;
    const ModemStats& b = r.before_step[1].stats;
    const ModemStats& c = r.end.stats;
    check(a.frames_ok >= kMinFramesPerWindow && a.frames_bad == 0,
          "uniform QPSK 1/2 before the first schedule (" + counts(a) + ")");
    check(b.frames_ok >= a.frames_ok + kMinFramesPerWindow && b.frames_bad == 0,
          "QPSK 1/2 <-> 16-QAM 3/4 in pairs: every frame decoded (" + counts(b) + ")");
    check(c.frames_ok >= b.frames_ok + kMinFramesPerWindow && c.frames_bad == 0 &&
              c.sync_state >= SyncState::Locked,
          "64-QAM 5/6 <-> QPSK 1/4 on every frame: every frame decoded, still "
          "locked (" + counts(c) + ")");
}

void testGuiRebuilds(QCoreApplication& app) {
    std::printf("\n=== 3. GUI-style configuration changes (rebuild) ===\n");
    auto setModcod = [](Modulation m, FECRate f) {
        return [m, f](AudioEngine& e, AppState& st) {
            {
                std::lock_guard<std::mutex> lk(st.mtx);
                st.ofdm.modulation = m;
                st.frame.fec_rate  = f;
                st.preset_modified = true;
            }
            e.onConfigChanged();
        };
    };
    const std::vector<Step> steps = {
        {2.5, setModcod(Modulation::QAM16, FECRate::Rate_2_3)},
        {2.6, setModcod(Modulation::QAM64, FECRate::Rate_3_4)},   // supersedes
        {5.5, setModcod(Modulation::QPSK,  FECRate::Rate_1_4)},
    };
    const Run r = runEngine(app, [](AppState&, AudioEngineConfig&) {}, 8.5, steps);
    if (r.before_step.size() != steps.size()) {
        check(false, "the scheduled changes ran");
        return;
    }
    // A rebuild restarts the counters, so each window is read on its own.
    const ModemStats& a = r.before_step[0].stats;
    const ModemStats& b = r.before_step[2].stats;
    const ModemStats& c = r.end.stats;
    check(a.frames_ok >= kMinFramesPerWindow && a.frames_bad == 0,
          "QPSK 1/2 before the changes (" + counts(a) + ")");
    check(r.before_step[2].modulation == Modulation::QAM64 &&
              r.before_step[2].fec == FECRate::Rate_3_4 &&
              b.frames_ok >= kMinFramesPerWindow && b.frames_bad == 0,
          "two changes 100 ms apart: rebuilt at 64-QAM 3/4 and decoding (" +
              counts(b) + ")");
    check(r.end.modulation == Modulation::QPSK && r.end.fec == FECRate::Rate_1_4 &&
              c.frames_ok >= kMinFramesPerWindow && c.frames_bad == 0 &&
              c.sync_state >= SyncState::Locked,
          "back to QPSK 1/4: rebuilt, re-acquired and decoding (" + counts(c) + ")");
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    std::printf("=== AudioEngine, headless loopback ===\n");
    testSteady(app);
    testVcmOnTheFly(app);
    testGuiRebuilds(app);
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
