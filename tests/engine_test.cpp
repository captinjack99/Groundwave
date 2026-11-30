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
 *   4. a modcod change made by the TRANSMITTER ALONE (setTxModcodOverride),
 *      so the receiver learns it from the PLS and nothing else: QPSK 1/2 ->
 *      16-QAM 1/2 -> QPSK 1/2, and QPSK 1/2 -> QPSK 1/3 (was 2/5 before
 *      the link layer: 2/5 is not in its mode table, see 3b). The receiver must
 *      follow without re-acquiring: a frame is cut with the modcod its own
 *      PLS announces;
 *   3b/3c. a modulation and rate the mode table does not have (QPSK 2/5), and
 *      a hierarchical setting, are refused with one notice and nothing is
 *      transmitted; correcting the setting makes the engine transmit and
 *      decode again without a restart.
 *   5. the transmitter keyed off for a second and on again: the first frame
 *      after key-on carries a preamble, and the receiver delivers frames again
 *      within a bound after it;
 *   8. packet planning at the default configuration: the Opus rate is planned
 *      on the average byte rate, so over 30 s nothing is discarded, the
 *      packet count is that of the Opus frame period, and the transmit queue
 *      never holds more than one frame;
 *   9. two carriers on one real passband (the engine's summed route): 9a,
 *      carrier 1 64-QAM 3/4 at 5.5 kHz and carrier 2 256-QAM 2/3 at 19 kHz
 *      (FFT 256, cyclic prefix 1/4, both), each with its own stream, through
 *      the passband channel model; 9b, carriers that overlap and carriers too
 *      close for their receive filters each refused with one notice and
 *      nothing sent until corrected; 9c, carrier 2 disabled is the
 *      single-carrier engine;
 *      9d, the passband file seam (tx_passband_tap_path, rx_passband_source_path):
 *      engine to file to engine; 9e, the engine against gw_decode and gw_encode
 *      through files at the tools' own settings; 9f, a shared input device, AMC
 *      and peak reduction with two carriers;
 *   6. checkDeviceRates(): the rule that refuses a device whose actual rate
 *      cannot carry the band (the read-back from a real device is not tested
 *      here; it needs hardware).
 *   7. the engine through its own real-IF front end (AudioEngineConfig::
 *      loopback_real_if): transmit baseband -> up-converter -> a channel
 *      model on the REAL passband stream (clock offset in ppm, fractional
 *      delay, noise: LoopbackChannel) -> squelch / AGC / down-converter ->
 *      acquisition, PLS, Reed-Solomon, tracking. Cases 7a-7g. A case that
 *      fails because of a receiver defect is listed under "KNOWN FAILING (not
 *      gated)" with its numbers and does not decide the exit code.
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
#include "../include/config_json.hpp"
#include "../cli/cli_link.hpp"
#include "../cli/wav_io.hpp"

#include <QCoreApplication>
#include <QEventLoop>
#include <QObject>
#include <QString>
#include <QTimer>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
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

// ---- Simulated time ------------------------------------------------------
// Every run below advances the engine with AudioEngine::runSimulatedTicks (a
// test seam): the timer is off, each tick is one call of processTick(), and
// the loopback's virtual transmit clock advances by exactly the tick
// interval. "3.0 s" in this file therefore means 3.0 s of simulated time on
// any machine, however busy; the frame counts of a window do not depend on
// the CPU. Only the wait for the engine thread to come up uses the wall
// clock, and that waits for a condition with a generous timeout.

struct SimEvent {
    double t;                           // simulated seconds from the start
    std::function<void(double)> fn;     // called with t
};

// Starts `eng` in simulated-time mode and waits (up to 60 s of wall time,
// for the condition "running") until its thread is up.
bool startSimulated(AudioEngine& eng) {
    eng.enableSimulatedTicks();
    eng.startup();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (!eng.isRunning() && std::chrono::steady_clock::now() < deadline) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    check(eng.isRunning(), "the engine thread started");
    return eng.isRunning();
}

// Runs `seconds` of simulated time, calling each event at its time, in time
// order (equal times in the order given). False if the engine would not run.
bool driveSim(AudioEngine& eng, double seconds, std::vector<SimEvent> events) {
    const double interval_ms = static_cast<double>(eng.engineConfig().process_interval_ms);
    auto ticksAt = [&](double s) {
        return static_cast<long long>(std::llround(s * 1000.0 / interval_ms));
    };
    std::stable_sort(events.begin(), events.end(),
                     [](const SimEvent& a, const SimEvent& b) { return a.t < b.t; });
    long long now = 0;
    auto advanceTo = [&](long long target) {
        if (target <= now) return true;
        if (!eng.runSimulatedTicks(static_cast<int>(target - now))) {
            check(false, "the engine ran its simulated ticks");
            return false;
        }
        now = target;
        return true;
    };
    for (const SimEvent& ev : events) {
        if (!advanceTo(ticksAt(ev.t))) return false;
        ev.fn(ev.t);
    }
    return advanceTo(ticksAt(seconds));
}

Run runEngine(QCoreApplication& app,
              const std::function<void(AppState&, AudioEngineConfig&)>& setup,
              double seconds, const std::vector<Step>& steps,
              const std::function<void(AudioEngine&)>& at_end = nullptr,
              bool tx_on = true) {
    AppState st;
    for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
    AudioEngineConfig ec;
    ec.tone_amplitude = 0.f;
    setup(st, ec);
    st.tx_enabled = tx_on;

    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    Run r;
    QObject::connect(&eng, &AudioEngine::engineError, &app,
                     [&r](const QString& m) {
                         // The monitor notice depends on GW_MONITOR_DEVICE (ctest sets "none"), not on
                         // what a case tests.
                         if (m.startsWith("The audio monitor is off")) return;
                         r.notices.push_back(m.toStdString());
                     });
    eng.setEngineConfig(ec);
    if (startSimulated(eng)) {
        std::vector<SimEvent> events;
        for (const Step& step : steps)
            events.push_back({step.seconds, [&r, &eng, &st, &step](double) {
                                  r.before_step.push_back(snapshot(st));
                                  step.act(eng, st);
                              }});
        driveSim(eng, seconds, events);
    }
    r.end = snapshot(st);
    if (at_end) at_end(eng);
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

// Frames each window must deliver. Windows are simulated time (see driveSim):
// at the default configuration a QPSK 1/2 frame is about 103 ms on air (one
// link frame on one carrier; section 7 counts 105 to 179 frames after lock), about 9.7 frames a second, and every window below is at least 2.5 s long (the first
// one includes start-up and acquisition). The floor is a fraction of that, so
// a link that stopped decoding cannot pass. It no longer has to leave room
// for a machine that falls behind real time: the counts do not depend on load.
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
        {5.5, setModcod(Modulation::QPSK,  FECRate::Rate_1_4)},   // low-rate mode via linkModeFor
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

size_t countNotices(const Run& r, const char* needle) {
    size_t n = 0;
    for (const auto& m : r.notices) if (m.find(needle) != std::string::npos) ++n;
    return n;
}

// A pair the mode table does not have (QPSK 2/5), set at the start and then
// corrected: one notice, nothing on the air, then a working link.
void testRefusedPair(QCoreApplication& app) {
    std::printf("\n=== 3b. Modulation and rate not in the mode table ===\n");
    const std::vector<Step> steps = {
        {2.0, [](AudioEngine& e, AppState& st) {
             {
                 std::lock_guard<std::mutex> lk(st.mtx);
                 st.frame.fec_rate = FECRate::Rate_1_2;
                 st.preset_modified = true;
             }
             e.onConfigChanged();
         }},
    };
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
        st.ofdm.modulation = Modulation::QPSK;
        st.frame.fec_rate  = FECRate::Rate_2_5;
    }, 5.0, steps);
    if (r.before_step.size() != steps.size()) {
        check(false, "the scheduled change ran");
        return;
    }
    const ModemStats& a = r.before_step[0].stats;
    const ModemStats& c = r.end.stats;
    // The other notice in the log is the capacity notice of the link that is
    // built once the setting is corrected (the default 20 ms stream does not
    // fit a 113-byte frame; the same notice is in every case of this file).
    check(!r.notices.empty() &&
              r.notices[0].find("is not a mode of this air interface") != std::string::npos &&
              countNotices(r, "is not a mode of this air interface") == 1 &&
              r.notices.size() == 1 + countNotices(r, "do not fit"),
          "QPSK 2/5 is refused with one notice, first and only of its kind (" +
              std::to_string(r.notices.size()) + " notices in all)");
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    check(a.frames_tx == 0 && a.frames_rx == 0,
          "nothing is transmitted or received while the setting is refused (" +
              counts(a) + ")");
    check(r.end.modulation == Modulation::QPSK && r.end.fec == FECRate::Rate_1_2 &&
              c.frames_ok >= kMinFramesPerWindow && c.frames_bad == 0,
          "after the setting is corrected the engine transmits and decodes, no "
          "restart (" + counts(c) + ")");
}

// Hierarchical modulation is refused the same way and recovers the same way.
void testHierarchicalRefused(QCoreApplication& app) {
    std::printf("\n=== 3c. Hierarchical setting refused ===\n");
    const std::vector<Step> steps = {
        {2.0, [](AudioEngine& e, AppState& st) {
             {
                 std::lock_guard<std::mutex> lk(st.mtx);
                 st.hier.enabled = false;
                 st.preset_modified = true;
             }
             e.onConfigChanged();
         }},
    };
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
        st.hier.enabled = true;
    }, 5.0, steps);
    if (r.before_step.size() != steps.size()) {
        check(false, "the scheduled change ran");
        return;
    }
    const ModemStats& a = r.before_step[0].stats;
    const ModemStats& c = r.end.stats;
    check(!r.notices.empty() && r.notices[0].find("turn it off") != std::string::npos &&
              countNotices(r, "turn it off") == 1 &&
              r.notices.size() == 1 + countNotices(r, "do not fit"),
          "hierarchical modulation is refused with one notice that says what to "
          "turn off (" + std::to_string(r.notices.size()) + " notices in all)");
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    check(a.frames_tx == 0 && a.frames_rx == 0,
          "nothing is transmitted or received while it is on (" + counts(a) + ")");
    check(c.frames_ok >= kMinFramesPerWindow && c.frames_bad == 0,
          "after it is turned off the engine transmits and decodes, no restart (" +
              counts(c) + ")");
}

std::string logSummary(const std::vector<AudioEngine::TxFrameRecord>& log) {
    // "QPSK 1/2 x N, 16-QAM 1/2 x M, ..." in order of appearance.
    std::string out;
    size_t i = 0;
    while (i < log.size()) {
        size_t j = i;
        while (j < log.size() && log[j].modulation == log[i].modulation &&
               log[j].fec == log[i].fec) ++j;
        if (!out.empty()) out += ", ";
        out += std::string(modulationName(log[i].modulation)) + " " +
               fecRateName(log[i].fec) + " x" + std::to_string(j - i);
        i = j;
    }
    return out;
}

size_t countModcod(const std::vector<AudioEngine::TxFrameRecord>& log,
                   Modulation m, FECRate f) {
    size_t n = 0;
    for (const auto& r : log) if (r.modulation == m && r.fec == f) ++n;
    return n;
}

void testTransmitterOnlyModcodChange(QCoreApplication& app) {
    std::printf("\n=== 4. Modcod changed by the transmitter alone ===\n");
    struct Case {
        const char* name;
        Modulation  mod;
        FECRate     fec;
        bool        back;   // return to the configured modcod at 5.0 s
    };
    const Case cases[] = {
        {"QPSK 1/2 -> 16-QAM 1/2 -> QPSK 1/2", Modulation::QAM16, FECRate::Rate_1_2, true},
        // Was QPSK 2/5. The link mode table has no 2/5 (decision), so the
        // low-rate case is now QPSK 1/3, which exists only on the LowRate codes.
        {"QPSK 1/2 -> QPSK 1/3",               Modulation::QPSK,  FECRate::Rate_1_3, false},
    };
    for (const Case& c : cases) {
        uint64_t acq_at_change = 0, acq_end = 0;
        std::vector<AudioEngine::TxFrameRecord> log;
        std::vector<Step> steps;
        steps.push_back({2.5, [&c, &acq_at_change](AudioEngine& e, AppState&) {
                             acq_at_change = e.acquisitionCount();
                             e.setTxModcodOverride(c.mod, c.fec);
                         }});
        if (c.back)
            steps.push_back({5.0, [](AudioEngine& e, AppState&) { e.clearTxModcodOverride(); }});
        const Run r = runEngine(app, [](AppState&, AudioEngineConfig&) {},
                                c.back ? 7.5 : 5.0, steps,
                                [&](AudioEngine& e) {
                                    acq_end = e.acquisitionCount();
                                    log = e.txFrameLog();
                                });
        const ModemStats& s = r.end.stats;
        std::printf("  transmitted: %s\n", logSummary(log).c_str());
        const size_t other = countModcod(log, c.mod, c.fec);
        const size_t base  = countModcod(log, Modulation::QPSK, FECRate::Rate_1_2);
        check(other >= kMinFramesPerWindow && base >= kMinFramesPerWindow,
              std::string(c.name) + ": the transmitter really changed modcod (" +
                  std::to_string(base) + " frames at QPSK 1/2, " +
                  std::to_string(other) + " at the other)");
        check(acq_end == acq_at_change,
              std::string(c.name) + ": the receiver did not re-acquire (" +
                  std::to_string(acq_at_change) + " acquisitions at the change, " +
                  std::to_string(acq_end) + " at the end)");
        check(s.sync_state >= SyncState::Locked && s.frames_bad == 0 &&
                  s.frames_ok >= 3 * kMinFramesPerWindow,
              std::string(c.name) + ": still locked, every frame decoded (" +
                  counts(s) + ")");
    }
}

void testKeyOffKeyOn(QCoreApplication& app) {
    std::printf("\n=== 5. Transmitter keyed off for 1 s, then on ===\n");
    constexpr double kOff = 3.0, kOn = 4.0, kEnd = 10.0, kProbe = 0.1;
    auto setKey = [](bool on, AppState& st) {
        std::lock_guard<std::mutex> lk(st.mtx);
        st.tx_enabled = on;
    };
    size_t log_at_on = 0;
    unsigned long long ok_at_on = 0;
    std::vector<unsigned long long> ok_probe;
    std::vector<Step> steps;
    steps.push_back({kOff, [&](AudioEngine&, AppState& st) { setKey(false, st); }});
    steps.push_back({kOn, [&](AudioEngine& e, AppState& st) {
                         setKey(true, st);
                         log_at_on = e.txFrameLog().size();
                         ok_at_on  = snapshot(st).stats.frames_ok;
                     }});
    for (double t = kOn + kProbe; t < kEnd - 0.2; t += kProbe)
        steps.push_back({t, [&ok_probe](AudioEngine&, AppState& st) {
                             ok_probe.push_back(snapshot(st).stats.frames_ok);
                         }});
    std::vector<AudioEngine::TxFrameRecord> log;
    uint64_t signal_lost = 0;
    const Run r = runEngine(app, [](AppState&, AudioEngineConfig&) {}, kEnd, steps,
                            [&](AudioEngine& e) {
                                log = e.txFrameLog();
                                signal_lost = e.signalLostCount();
                            });
    const bool have = log.size() > log_at_on;
    check(have && log[log_at_on].preamble,
          "the first frame after key-on carries a preamble");
    double recovery = -1.0;
    for (size_t i = 0; i < ok_probe.size(); ++i)
        if (ok_probe[i] > ok_at_on) { recovery = (static_cast<double>(i) + 1.0) * kProbe; break; }
    char b[240];
    std::snprintf(b, sizeof(b), "the receiver delivers a good frame within 1.5 s of "
                  "key-on (measured %.1f s; signal-gone drops %llu; %s)", recovery,
                  static_cast<unsigned long long>(signal_lost),
                  counts(r.end.stats).c_str());
    check(recovery > 0.0 && recovery <= 1.5, b);
    check(r.end.stats.sync_state >= SyncState::Locked,
          "locked at the end of the run");
}

void testRateCheck() {
    std::printf("\n=== 6. checkDeviceRates (device read-back itself needs hardware) ===\n");
    auto rates = [](uint32_t req, uint32_t pb, uint32_t cap) {
        HWAudioRates r; r.requested = req; r.playback = pb; r.capture = cap; return r;
    };
    RateCheck c = checkDeviceRates(rates(48000, 48000, 48000), 12000.0, 6000.0);
    check(c.verdict == RateVerdict::Ok && c.message.empty(),
          "device at the requested rate: Ok, no message");
    c = checkDeviceRates(rates(48000, 44100, 44100), 12000.0, 6000.0);
    check(c.verdict == RateVerdict::Resampled && !c.message.empty(),
          "device at 44.1 kHz, band fits: Resampled, with a message");
    c = checkDeviceRates(rates(192000, 48000, 48000), 90000.0, 20000.0);
    check(c.verdict == RateVerdict::Refuse && !c.message.empty(),
          "192 kHz requested on a 48 kHz device, 90 kHz carrier: Refuse");
    c = checkDeviceRates(rates(48000, 48000, 48000), 21000.0, 6000.0);
    check(c.verdict == RateVerdict::Refuse,
          "band edge exactly at half the rate (21 kHz + 3 kHz = 24 kHz): Refuse");
    c = checkDeviceRates(rates(48000, 48000, 48000), 20999.0, 6000.0);
    check(c.verdict != RateVerdict::Refuse,
          "band edge 1 Hz below half the rate: not refused");
    c = checkDeviceRates(rates(192000, 192000, 48000), 90000.0, 20000.0);
    check(c.verdict == RateVerdict::Refuse,
          "playback fits (192 kHz), capture does not (48 kHz): Refuse");
    c = checkDeviceRates(rates(192000, 48000, 192000), 90000.0, 20000.0);
    check(c.verdict == RateVerdict::Refuse,
          "capture fits (192 kHz), playback does not (48 kHz): Refuse");
    c = checkDeviceRates(rates(192000, 0, 48000), 90000.0, 20000.0);
    check(c.verdict == RateVerdict::Refuse,
          "capture-only device that cannot carry the band: Refuse");
    c = checkDeviceRates(rates(192000, 48000, 0), 90000.0, 20000.0);
    check(c.verdict == RateVerdict::Refuse,
          "playback-only device that cannot carry the band: Refuse");
}

// ---------------------------------------------------------------------------
// 7. The engine through its real-IF front end
// ---------------------------------------------------------------------------

// The channel model itself, on a tone: the fractional delay, the clock offset
// over a long stream with irregular block sizes (no seam), the output count,
// the passband gain and the noise level.
void testChannelModel() {
    std::printf("\n=== 7-pre. LoopbackChannel on a tone ===\n");
    const double pi = 3.14159265358979323846, fs = 48000.0;
    // Runs the channel over `seconds` of a tone at `f_hz` and returns the
    // largest deviation from the ideal output, sin(2 pi f (m * step - d) / fs),
    // over all outputs after the first 100.
    struct ToneRun { double max_err; double gain; uint64_t out; uint64_t in; };
    auto run = [&](double f_hz, double ppm, double delay, double seconds) {
        LoopbackChannelConfig c; c.clock_ppm = ppm; c.delay_samples = delay;
        LoopbackChannel ch(c);
        const double step = 1.0 / (1.0 + ppm * 1e-6);
        const size_t total = static_cast<size_t>(seconds * fs);
        const size_t blocks[] = {4800, 997, 1, 480, 3333};
        std::vector<float> in, out;
        size_t done = 0, bi = 0;
        uint64_t m = 0;
        ToneRun r{0.0, 0.0, 0, 0};
        double sum_o = 0.0, sum_i = 0.0;
        while (done < total) {
            const size_t n = std::min(blocks[bi++ % 5], total - done);
            in.resize(n);
            for (size_t i = 0; i < n; ++i)
                in[i] = static_cast<float>(0.5 * std::sin(2.0 * pi * f_hz *
                                           static_cast<double>(done + i) / fs));
            done += n;
            ch.process(in.data(), n, out);
            for (float o : out) {
                const double ideal = 0.5 * std::sin(2.0 * pi * f_hz *
                    (static_cast<double>(m) * step - delay) / fs);
                if (m > 100) {
                    r.max_err = std::max(r.max_err, std::fabs(static_cast<double>(o) - ideal));
                    sum_o += static_cast<double>(o) * o;
                    sum_i += ideal * ideal;
                }
                ++m;
            }
        }
        r.gain = std::sqrt(sum_o / std::max(sum_i, 1e-30));
        r.out = ch.samplesOut(); r.in = ch.samplesIn();
        return r;
    };
    ToneRun a = run(12000.0, 0.0, 0.5, 5.0);
    std::printf("  12 kHz, delay 0.5, 0 ppm, 5 s: max error %.2e of 0.5, gain %.5f\n",
                a.max_err, a.gain);
    check(a.max_err < 1e-3, "fractional delay 0.5 at 12 kHz reproduces the delayed tone (< 1e-3)");
    ToneRun b = run(12000.0, 100.0, 0.25, 120.0);
    const double expect_out = static_cast<double>(b.in) * (1.0 + 100e-6);
    std::printf("  12 kHz, delay 0.25, +100 ppm, 120 s: max error %.2e, outputs %llu for %llu inputs (expected %.1f)\n",
                b.max_err, static_cast<unsigned long long>(b.out),
                static_cast<unsigned long long>(b.in), expect_out);
    check(b.max_err < 1e-3, "+100 ppm over 120 s in irregular blocks follows the ideal clock, no seam (< 1e-3)");
    check(std::fabs(static_cast<double>(b.out) - expect_out) <= 70.0,
          "output count tracks input * (1 + ppm * 1e-6) (within the 64-sample filter span)");
    ToneRun c = run(12000.0, -60.0, 0.0, 30.0);
    std::printf("  12 kHz, -60 ppm, 30 s: max error %.2e\n", c.max_err);
    check(c.max_err < 1e-3, "-60 ppm follows the ideal clock (< 1e-3)");
    for (double f : {5000.0, 12000.0, 19000.0, 22000.0}) {
        ToneRun g = run(f, 0.0, 0.5, 1.0);
        std::printf("  gain at %.0f Hz (%.3f fs): %.4f (%.2f dB), max error %.2e\n",
                    f, f / fs, g.gain, 20.0 * std::log10(g.gain), g.max_err);
    }

    // Noise: SNR of the output against the clean tone, 30 dB per sample.
    LoopbackChannelConfig nc; nc.snr_db = 30.0;
    LoopbackChannel nch(nc);
    std::vector<float> in(4800), out;
    double ps = 0.0, pn = 0.0; uint64_t cnt = 0;
    for (int blk = 0; blk < 100; ++blk) {
        for (size_t i = 0; i < in.size(); ++i)
            in[i] = static_cast<float>(0.5 * std::sin(2.0 * pi * 12000.0 *
                    static_cast<double>(static_cast<size_t>(blk) * 4800 + i) / fs));
        nch.process(in.data(), in.size(), out);
        // With no delay and no clock offset the output lags the input by the
        // kernel's whole-sample latency only in position, not in value: out(m)
        // is in(m), so compare sample by sample.
        for (size_t i = 0; i < out.size(); ++i) {
            const double clean = 0.5 * std::sin(2.0 * pi * 12000.0 *
                static_cast<double>(cnt + i) / fs);
            const double d = static_cast<double>(out[i]) - clean;
            ps += clean * clean; pn += d * d;
        }
        cnt += out.size();
    }
    const double snr = 10.0 * std::log10(ps / pn);
    std::printf("  noise: requested 30.0 dB, measured %.2f dB\n", snr);
    check(std::fabs(snr - 30.0) < 0.3, "noise level matches the requested per-sample SNR (+-0.3 dB)");
}

struct LinkResult {
    double   t_lock      = -1.0;    // seconds from the start of the run, -1 = never
    unsigned long long ok_after  = 0;
    unsigned long long bad_after = 0;
    uint64_t acq_total   = 0;       // acquisitions over the whole run
    uint64_t reacq       = 0;       // acquisitions after the first lock
    uint64_t signal_lost = 0;
    uint64_t pls_fail    = 0;
    SyncState sync_end   = SyncState::Searching;
    double   snr_db      = 0.0;     // means over the last window of the run
    double   clock_ppm   = 0.0;
    double   cfo_hz      = 0.0;
    double   clock_min   = 0.0, clock_max = 0.0;
    std::vector<AudioEngine::TxFrameRecord> log;
    std::vector<std::string> notices;
    double   fer() const {
        const unsigned long long n = ok_after + bad_after;
        return n ? static_cast<double>(bad_after) / static_cast<double>(n) : 1.0;
    }
};

LinkResult runLink(QCoreApplication& app,
                   const std::function<void(AppState&, AudioEngineConfig&)>& setup,
                   const LoopbackChannelConfig& ch, double seconds,
                   const std::vector<Step>& steps = {},
                   double readout_window = 4.0) {
    AppState st;
    for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
    AudioEngineConfig ec;
    ec.tone_amplitude   = 0.f;
    ec.loopback_real_if = true;
    ec.loopback_channel = ch;
    setup(st, ec);
    st.tx_enabled = true;

    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    LinkResult r;
    QObject::connect(&eng, &AudioEngine::engineError, &app,
                     [&r](const QString& m) {
                         // The monitor notice depends on GW_MONITOR_DEVICE (ctest sets "none"), not on
                         // what a case tests.
                         if (m.startsWith("The audio monitor is off")) return;
                         r.notices.push_back(m.toStdString());
                     });
    eng.setEngineConfig(ec);

    unsigned long long ok_lock = 0, bad_lock = 0;
    uint64_t acq_lock = 0;
    bool locked = false;
    struct Sample { double t, snr, clk, cfo; };
    std::vector<Sample> samples;
    // Sampled every 50 ms of simulated time; r.t_lock is simulated seconds.
    auto poll = [&](double t) {
        const Snapshot s = snapshot(st);
        if (!locked && s.stats.sync_state >= SyncState::Locked) {
            locked   = true;
            r.t_lock = t;
            ok_lock  = s.stats.frames_ok;
            bad_lock = s.stats.frames_bad;
            acq_lock = eng.acquisitionCount();
        }
        samples.push_back({t, static_cast<double>(s.stats.snr_db),
                           static_cast<double>(s.stats.clock_ppm),
                           static_cast<double>(s.stats.cfo_total_hz)});
    };
    if (startSimulated(eng)) {
        std::vector<SimEvent> events;
        for (double t = 0.05; t <= seconds + 1e-9; t += 0.05) events.push_back({t, poll});
        for (const Step& step : steps)
            events.push_back({step.seconds, [&eng, &st, &step](double) { step.act(eng, st); }});
        driveSim(eng, seconds, events);
    }
    const Snapshot end = snapshot(st);
    r.acq_total   = eng.acquisitionCount();
    r.reacq       = locked ? r.acq_total - acq_lock : 0;
    r.signal_lost = eng.signalLostCount();
    r.pls_fail    = eng.plsFailureCount();
    r.sync_end    = end.stats.sync_state;
    r.log         = eng.txFrameLog();
    if (locked) {
        r.ok_after  = end.stats.frames_ok  - ok_lock;
        r.bad_after = end.stats.frames_bad - bad_lock;
    }
    double n = 0.0;
    r.clock_min = 1e9; r.clock_max = -1e9;
    for (const Sample& s : samples) {
        if (s.t < seconds - readout_window) continue;
        r.snr_db += s.snr; r.clock_ppm += s.clk; r.cfo_hz += s.cfo;
        r.clock_min = std::min(r.clock_min, s.clk);
        r.clock_max = std::max(r.clock_max, s.clk);
        n += 1.0;
    }
    if (n > 0.0) { r.snr_db /= n; r.clock_ppm /= n; r.cfo_hz /= n; }
    eng.shutdown();
    QCoreApplication::processEvents();
    return r;
}

struct LinkCase {
    const char* id;
    const char* what;
    std::function<void(AppState&, AudioEngineConfig&)> setup;
    LoopbackChannelConfig ch;
    double seconds;
    std::vector<Step> steps;
    double fer_bound;        // frame error rate after lock must not exceed this
    double min_frames;       // frames after lock the run must deliver
    double clock_tol_ppm;    // |clock_ppm readout - expected|; < 0 = report only
    double expected_snr_db;  // report only: the in-band SNR the injected noise implies
    const char* known_failing;   // nullptr = gated; else the defect, in words
};

std::vector<std::string> g_known_failing;

LinkResult runLinkCase(QCoreApplication& app, const LinkCase& c) {
    std::printf("\n--- %s: %s (%.0f s) ---\n", c.id, c.what, c.seconds);
    std::fflush(stdout);
    const LinkResult r = runLink(app, c.setup, c.ch, c.seconds, c.steps);
    const double exp_clock = c.ch.clock_ppm;   // sign: see the readout comparison below
    const double exp_cfo   = -12000.0 * c.ch.clock_ppm * 1e-6;
    std::printf("  first lock %.2f s | after lock: ok %llu, bad %llu (FER %.4f) | "
                "acquisitions %llu (re-acquisitions %llu) | signal lost %llu | "
                "PLS failures %llu | end sync %s\n",
                r.t_lock, r.ok_after, r.bad_after, r.fer(),
                static_cast<unsigned long long>(r.acq_total),
                static_cast<unsigned long long>(r.reacq),
                static_cast<unsigned long long>(r.signal_lost),
                static_cast<unsigned long long>(r.pls_fail), syncStateName(r.sync_end));
    std::printf("  readouts (last 4 s): SNR %.1f dB (injected %.1f per sample, about "
                "%.1f in band) | clock %.2f ppm (range %.2f..%.2f; injected %+.1f) | "
                "CFO %.3f Hz (injected %+.3f)\n",
                r.snr_db, c.ch.snr_db, c.expected_snr_db, r.clock_ppm, r.clock_min,
                r.clock_max, exp_clock, r.cfo_hz, exp_cfo);
    for (const std::string& n : r.notices) std::printf("  notice: %s\n", n.c_str());
    if (!c.steps.empty()) std::printf("  transmitted: %s\n", logSummary(r.log).c_str());

    struct Cond { bool ok; std::string msg; };
    std::vector<Cond> conds;
    char b[200];
    conds.push_back({r.t_lock >= 0.0, "the receiver locks"});
    std::snprintf(b, sizeof(b), "at least %.0f frames delivered after lock (%llu)",
                  c.min_frames, r.ok_after);
    conds.push_back({static_cast<double>(r.ok_after) >= c.min_frames, b});
    std::snprintf(b, sizeof(b), "frame error rate after lock %.4f <= %.4f",
                  r.fer(), c.fer_bound);
    conds.push_back({r.t_lock >= 0.0 && r.fer() <= c.fer_bound, b});
    std::snprintf(b, sizeof(b), "no re-acquisition after the first lock (%llu)",
                  static_cast<unsigned long long>(r.reacq));
    conds.push_back({r.reacq == 0, b});
    std::snprintf(b, sizeof(b), "no signal-gone drop (%llu)",
                  static_cast<unsigned long long>(r.signal_lost));
    conds.push_back({r.signal_lost == 0, b});
    conds.push_back({r.sync_end >= SyncState::Locked, "locked at the end of the run"});
    if (c.clock_tol_ppm >= 0.0) {
        std::snprintf(b, sizeof(b), "clock readout %.2f ppm within %.1f of %+.1f",
                      r.clock_ppm, c.clock_tol_ppm, exp_clock);
        conds.push_back({std::fabs(r.clock_ppm - exp_clock) <= c.clock_tol_ppm, b});
        // The carrier offset of a clock error on a real-IF signal is
        // -fc * ppm * 1e-6 Hz (LoopbackChannelConfig::clock_ppm). Measured
        // within 0.11 Hz of it in every case; the tolerance, 0.15 Hz, leaves room for
        // the readout's own jitter.
        std::snprintf(b, sizeof(b), "carrier offset readout %.3f Hz within 0.15 of %+.3f",
                      r.cfo_hz, exp_cfo);
        conds.push_back({std::fabs(r.cfo_hz - exp_cfo) <= 0.15, b});
    }
    if (c.expected_snr_db > 0.0) {
        std::snprintf(b, sizeof(b), "SNR readout %.1f dB within 3 of the in-band %.1f",
                      r.snr_db, c.expected_snr_db);
        conds.push_back({std::fabs(r.snr_db - c.expected_snr_db) <= 3.0, b});
    }

    bool all = true;
    for (const Cond& k : conds) all = all && k.ok;
    if (c.known_failing == nullptr) {
        for (const Cond& k : conds)
            check(k.ok, std::string(c.id) + ": " + k.msg);
    } else if (all) {
        // A stale exclusion must be removed, not left to hide a regression.
        check(false, std::string(c.id) + " passes now; remove its KNOWN FAILING note: " +
                         c.known_failing);
    } else {
        std::string line = std::string(c.id) + " (" + c.what + "): ";
        for (const Cond& k : conds)
            if (!k.ok) line += "[" + k.msg + "] ";
        line += "| " + std::string(c.known_failing);
        g_known_failing.push_back(line);
        std::printf("  [KNOWN FAILING, not gated] %s\n", line.c_str());
    }
    return r;
}

void setModcod(AppState& st, Modulation m, FECRate f) {
    st.ofdm.modulation = m;
    st.frame.fec_rate  = f;
}

// Frame error rate bound, 0.02 (and none at all in the clean case 7a): every
// case below measured 0 bad frames in 96 to 311 frames after lock; with no
// failure seen in n frames the 95 % upper limit on the rate is about 3 / n,
// 0.02 at the smallest n, so the bound sits at what the data supports and a
// third bad frame in the shortest run fails it. Each run is at least 12 s
// (105 to 179 frames at QPSK 1/2 after lock: about 103 ms a frame; 7e and 7f carry more
// frames per second); the whole of section 7 takes about 2 minutes.
void testRealIfLoopback(QCoreApplication& app) {
    testChannelModel();
    std::printf("\n=== 7. The engine through its real-IF front end ===\n");
    LoopbackChannelConfig clean;
    LoopbackChannelConfig ch;                 // case b
    ch.delay_samples = 0.5; ch.clock_ppm = 30.0; ch.snr_db = 30.0;
    auto standard = [](AppState&, AudioEngineConfig&) {};

    {   // a
        LinkCase c{"7a", "clean, Standard preset", standard, clean, 12.0, {},
                   0.0, 40.0, 3.0, 0.0, nullptr};
        runLinkCase(app, c);
    }
    {   // b
        LinkCase c{"7b", "0.5 sample, +30 ppm, 30 dB, AFC off", standard, ch, 18.0, {},
                   0.02, 80.0, 3.0, 31.8, nullptr};
        runLinkCase(app, c);
    }
    {   // c
        LoopbackChannelConfig cc = ch; cc.clock_ppm = -60.0;
        LinkCase c{"7c", "0.5 sample, -60 ppm, 30 dB, AFC off", standard, cc, 18.0, {},
                   0.02, 80.0, 3.0, 31.8, nullptr};
        runLinkCase(app, c);
    }
    {   // d
        LinkCase c{"7d", "0.5 sample, +30 ppm, 30 dB, AFC on",
                   [](AppState& st, AudioEngineConfig&) { st.modem.enable_afc = true; },
                   ch, 18.0, {}, 0.02, 80.0, 3.0, 31.8, nullptr};
        runLinkCase(app, c);
    }
    {   // e
        LinkCase c{"7e", "FFT 512, 16-QAM 1/2, 0.5 sample, +30 ppm, 30 dB",
                   [](AppState& st, AudioEngineConfig&) {
                       st.applyPreset(2);   // HD Audio: FFT 512, CP 1/8, 16 kHz
                       setModcod(st, Modulation::QAM16, FECRate::Rate_1_2);
                   },
                   ch, 16.0, {}, 0.02, 40.0, 3.0, 31.8, nullptr};
        runLinkCase(app, c);
    }
    {   // f
        LoopbackChannelConfig cf = ch; cf.clock_ppm = 20.0; cf.snr_db = 35.0;
        LinkCase c{"7f", "FFT 256, 64-QAM 2/3, 0.5 sample, +20 ppm, 35 dB",
                   [](AppState& st, AudioEngineConfig&) {
                       setModcod(st, Modulation::QAM64, FECRate::Rate_2_3);
                   },
                   cf, 16.0, {}, 0.02, 40.0, 3.0, 36.8, nullptr};
        runLinkCase(app, c);
    }
    {   // g
        std::vector<Step> steps;
        steps.push_back({8.0, [](AudioEngine& e, AppState&) {
                             e.setTxModcodOverride(Modulation::QAM16, FECRate::Rate_1_2);
                         }});
        LinkCase c{"7g", "case b's channel, transmitter alone goes QPSK 1/2 -> 16-QAM 1/2 at 8 s",
                   standard, ch, 20.0, steps, 0.02, 80.0, 3.0, 31.8, nullptr};
        const LinkResult r = runLinkCase(app, c);
        check(countModcod(r.log, Modulation::QAM16, FECRate::Rate_1_2) >= 40 &&
                  countModcod(r.log, Modulation::QPSK, FECRate::Rate_1_2) >= 40,
              "7g: the transmitter really changed modcod (at least 40 frames of each)");
    }

    if (!g_known_failing.empty()) {
        std::printf("\n=== KNOWN FAILING (not gated) ===\n");
        for (const std::string& l : g_known_failing) std::printf("  %s\n", l.c_str());
    }
}

// ---------------------------------------------------------------------------
// 8. Packet planning at the default configuration. The Opus bitrate is sized
// from the average byte rate the link carries (a packet may continue in the
// next frame), so the muxer must never have to discard audio and the
// transmitter's queue must stay within one frame.
// ---------------------------------------------------------------------------
// Every enabled stream carries a 440 Hz tone at 0.3: the encoder has audio to
// code, so DTX does not shrink the packets.
void toneStreams(AppState& st) {
    for (auto& sc : st.stream_configs) {
        if (!sc.enabled) continue;
        sc.tone_amplitude = 0.3f;
        sc.tone_freq_hz   = 440.f;
    }
}

// Enables stream `i` as a copy of stream 0 with its own frame duration, weight,
// and channel count.
void setStreamShape(AppState& st, size_t i, uint32_t frame_ms, float weight, uint8_t channels) {
    auto& sc = st.stream_configs[i];
    sc = st.stream_configs[0];
    sc.enabled   = true;
    sc.frame_ms  = frame_ms;
    sc.weight    = weight;
    sc.channels  = channels;
}

void testPacketPlanning(QCoreApplication& app) {
    std::printf("\n=== 8. Packet planning at the default configuration ===\n");
    AudioEngine::StreamPacketCounts a, b;
    size_t peak = 0;
    std::vector<Step> steps;
    steps.push_back({6.0, [&a](AudioEngine& e, AppState&) {
                         a = e.streamPacketCounts(0, 0);
                     }});
    // A tone, not silence: with DTX a silent stream makes packets of a few
    // bytes, so nothing here could fail (review B-03).
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) { toneStreams(st); },
                            36.0, steps,
                            [&](AudioEngine& e) {
                                b    = e.streamPacketCounts(0, 0);
                                peak = e.txQueuePeakBytes(0);
                            });
    const long long sent = static_cast<long long>(b.sent) - static_cast<long long>(a.sent);
    const long long recv = static_cast<long long>(b.received) - static_cast<long long>(a.received);
    char m[320];
    std::snprintf(m, sizeof(m),
                  "at 6 s: sent %llu, received %llu, dropped %llu; at 36 s: sent %llu, "
                  "received %llu, dropped %llu; queue peak %zu of %zu bytes; %s",
                  static_cast<unsigned long long>(a.sent), static_cast<unsigned long long>(a.received),
                  static_cast<unsigned long long>(a.dropped), static_cast<unsigned long long>(b.sent),
                  static_cast<unsigned long long>(b.received), static_cast<unsigned long long>(b.dropped),
                  peak, r.end.status.frame_payload_bytes, counts(r.end.stats).c_str());
    std::printf("  %s\n", m);
    check(countNotices(r, "do not fit") == 0,
          "the average-rate plan fits: no 'do not fit' notice");
    check(b.dropped == 0, "no audio was discarded by the muxer");
    std::snprintf(m, sizeof(m), "30 s of 20 ms packets: sent %lld, expected 1500 +/- 6", sent);
    check(sent >= 1494 && sent <= 1506, m);
    std::snprintf(m, sizeof(m), "packets sent minus received over the window: %lld, within 12",
                  sent - recv);
    check(std::llabs(sent - recv) <= 12, m);
    check(peak <= r.end.status.frame_payload_bytes &&
              r.end.stats.frames_bad == 0 &&
              r.end.stats.sync_state >= SyncState::Locked,
          "queue peak within one frame, no bad frames, locked at the end");
}

// Case 8b: what the plan accepts is never dropped, what it cannot fit is
// reported by the plan. All with a tone, 30 s of simulated time after a 6 s
// start. Measured before the fix (review B-03, QPSK 1/2: 113 bytes per 108.5
// ms frame, net 8.3 kb/s): three streams of 20, 40, and 60 ms at weights 1,
// 2, and 3 dropped 1,141, 461, and 193 packets with one "do not fit" notice,
// because three Opus minimums of 6 kb/s are more than 8.3 kb/s: the plan was
// right and said so; the muxer dropped what it was told it would.
void testPacketPlanningMulti(QCoreApplication& app) {
    std::printf("\n=== 8b. Packet planning with several streams and a tone ===\n");
    auto drops = [](AudioEngine& e, AudioEngine::StreamPacketCounts* out) {
        for (size_t s = 0; s < 3; ++s) out[s] = e.streamPacketCounts(0, s);
    };
    {   // cannot fit: reported by the plan
        AudioEngine::StreamPacketCounts d[3];
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
            setStreamShape(st, 0, 20, 1.f, 1);
            setStreamShape(st, 1, 40, 2.f, 1);
            setStreamShape(st, 2, 60, 3.f, 1);
            toneStreams(st);
        }, 30.0, {}, [&](AudioEngine& e) { drops(e, d); });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        std::printf("  QPSK 1/2, 20/40/60 ms, weights 1/2/3: dropped %llu, %llu, %llu\n",
                    static_cast<unsigned long long>(d[0].dropped),
                    static_cast<unsigned long long>(d[1].dropped),
                    static_cast<unsigned long long>(d[2].dropped));
        check(countNotices(r, "do not fit") == 1,
              "three streams that cannot fit QPSK 1/2: the plan says so, once (" +
                  std::to_string(countNotices(r, "do not fit")) + ")");
        check(d[0].dropped + d[1].dropped + d[2].dropped > 0,
              "the audio the plan said would be dropped is dropped (the notice is the "
              "only warning, so it must not be a false one)");
    }
    {   // fits: nothing dropped, no notice
        AudioEngine::StreamPacketCounts d[3];
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
            setModcod(st, Modulation::QAM64, FECRate::Rate_2_3);
            setStreamShape(st, 0, 20, 1.f, 1);
            setStreamShape(st, 1, 20, 3.f, 1);
            toneStreams(st);
        }, 30.0, {}, [&](AudioEngine& e) { drops(e, d); });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        std::printf("  64-QAM 2/3, two 20 ms streams, weights 1/3: dropped %llu, %llu\n",
                    static_cast<unsigned long long>(d[0].dropped),
                    static_cast<unsigned long long>(d[1].dropped));
        check(countNotices(r, "do not fit") == 0,
              "two streams that fit 64-QAM 2/3: no 'do not fit' notice (a small weighted "
              "share is not a failure; review B-04)");
        check(d[0].dropped == 0 && d[1].dropped == 0,
              "what the plan accepts drops nothing with a tone (30 s)");
    }
}

// ---------------------------------------------------------------------------
// 9. Two carriers. Carrier 1 at 5.5 kHz (64-QAM 3/4) and carrier 2 at 19 kHz
// (256-QAM 2/3), 5 kHz wide each, on one 48 kHz real passband: the engine's
// summed route. Each carries its own stream.
//
// The numerology is FFT 256 with a cyclic prefix of 1/4 (64 samples) on both
// carriers. It replaces a cyclic prefix of 1/8 (32 samples) with carriers at 8
// and 16 kHz, a 3,125 Hz gap: validateCarriers asks the two receive filters to
// fit in half the cyclic prefix and to remove the neighbor, and at 32 samples
// that pair needs 11,100 Hz or more between the bands, which no second center
// below the 24 kHz Nyquist frequency gives (measured: the sentence still asked
// 11,287.5 Hz at a gap of 11,100 Hz, stepping carrier 2 up in 25 Hz steps). At
// 64 samples and carrier 1 at 5.5 kHz the first second center the rule
// accepts is 18 kHz (measured the same way, a gap of 7,625 Hz between the
// occupied bands); carrier 2 sits at 19 kHz, a gap of 8,625 Hz, 1,000 Hz more
// than the rule asks. Carrier 1 moved from 8 to 5.5 kHz because the rule asks
// 8,350 Hz at 8 kHz and the second carrier then ends too near 24 kHz for its
// own filter (measured: at 21.5 kHz carrier 2 failed every frame). FFT 512
// with a cyclic prefix of 1/4 (128 samples) needs only 3,875 to 3,937.5 Hz, but
// each carrier then lost its first frame after a start (measured: one bad
// frame on each carrier in the first 0.4 s), so it was not used.
//
// The modes are not the QPSK 1/2 and 16-QAM 1/2 first planned. Measured at
// 5 kHz (carrier 1 QPSK 1/2: net 2.4 kb/s, 384.5 ms frames; carrier 2 16-QAM
// 1/2: net 4.2 kb/s, 216.5 ms frames), neither carrier can carry Opus's 6 kb/s
// minimum: the 'do not fit' notice came twice, the muxer dropped 18 and 3
// packets, and a carrier made 51 and 92 frames in 20 s, below the 100 the
// gate asked for. The longer cyclic prefix costs 10 percent of the symbol
// rate (0.8 against 0.889 of the samples carry data), and 64-QAM 2/3 no
// longer fits (measured at FFT 512 with the same cyclic prefix share: 158
// bytes per frame every 168.9 ms is net 7.5 kb/s, 14 packets dropped); 64-QAM
// 3/4 does (net 8.5 kb/s there) and so does 256-QAM 2/3.
//
// Frame floors of 9a. Old: at least 100 ok frames in 20 s per carrier, with
// 127 measured (the share 100 / 127 = 0.79). New: 111 ok frames measured on
// carrier 1 (64-QAM 3/4) and 137 on carrier 2 (256-QAM 2/3), over the same 20
// s, so the floors are 0.79 x 111 = 88 and 0.79 x 137 = 108 (frame times of
// about 0.18 s and 0.145 s).
// ---------------------------------------------------------------------------

// Fails loudly (a check with the numbers) when the defaults no longer give two
// carriers that validate and sit at least 8 kHz apart (the rule asks 7,625 Hz of
// this pair), so a changed default cannot turn the cases below into a silent
// no-op.
void twoCarrierSetup(AppState& st) {
    st.modem.sample_rate = 48000;
    st.modem.center_freq = 5500.f;
    st.modem.signal_bw   = 5000.f;
    st.ofdm.target_bw_hz = 5000.f;
    st.ofdm.fft_size     = 256;
    st.ofdm.cyclic_prefix = CyclicPrefix::CP_1_4;
    setModcod(st, Modulation::QAM64, FECRate::Rate_3_4);
    st.stream_configs[0].enabled = true;

    st.carrier2.enabled   = true;
    st.carrier2.ofdm      = st.ofdm;
    st.carrier2.ofdm.target_bw_hz = 5000.f;
    st.carrier2.ofdm.modulation   = Modulation::QAM256;
    st.carrier2.frame     = st.frame;
    st.carrier2.frame.fec_rate    = FECRate::Rate_2_3;
    st.carrier2.center_hz = 19000.0;

    st.stream_configs[1]         = st.stream_configs[0];
    st.stream_configs[1].enabled = true;
    toneStreams(st);   // a tone on both: with silence, DTX makes the packets tiny (review B-03)
    std::snprintf(st.stream_configs[1].name, sizeof(st.stream_configs[1].name),
                  "Stream 1");
    st.carrier2.stream_mask = 1u << 1;

    const std::string problem = carriersProblem(st);
    const BandEdges e1 = occupiedBandEdgesHz(st.ofdm);
    const BandEdges e2 = occupiedBandEdgesHz(st.carrier2.ofdm);
    const double gap = (st.carrier2.center_hz + e2.low_hz) -
                       (static_cast<double>(st.modem.center_freq) + e1.high_hz);
    char m[240];
    std::snprintf(m, sizeof(m),
                  "two-carrier setup is valid (problem '%s') with a gap of %.0f Hz "
                  "(carrier 1 up to %.0f Hz, carrier 2 from %.0f Hz), at least 8000",
                  problem.c_str(),
                  gap, static_cast<double>(st.modem.center_freq) + e1.high_hz,
                  st.carrier2.center_hz + e2.low_hz);
    check(problem.empty() && gap >= 8000.0, m);
}

void testTwoCarriers(QCoreApplication& app) {
    std::printf("\n=== 9a. Two carriers in loopback, different modes ===\n");
    AudioEngine::StreamPacketCounts a[2][2], b[2][2];
    double peak_max = -200.0;
    std::vector<Step> steps;
    for (int i = 200; i <= 2000; ++i)   // every 10 ms tick from 2 s on: the peak of the sum
        steps.push_back({0.01 * i, [&peak_max](AudioEngine&, AppState& st) {
                             const Snapshot s = snapshot(st);
                             peak_max = std::max(peak_max, static_cast<double>(s.stats.tx_peak_dbfs));
                         }});
    steps.push_back({5.0, [&a](AudioEngine& e, AppState&) {
                         for (size_t c = 0; c < 2; ++c)
                             for (size_t s = 0; s < 2; ++s) a[c][s] = e.streamPacketCounts(c, s);
                     }});
    AudioEngine::TxFrameRecord last1;
    const Run r = runEngine(app,
        [](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            ec.loopback_channel.snr_db = 30.0;
        }, 20.0, steps,
        [&](AudioEngine& e) {
            for (size_t c = 0; c < 2; ++c)
                for (size_t s = 0; s < 2; ++s) b[c][s] = e.streamPacketCounts(c, s);
            const auto log = e.txFrameLog();
            if (!log.empty()) last1 = log.back();
        });
    const ModemStats& s1 = r.end.stats;
    const CarrierReadout& c2 = r.end.status.carrier2;
    char m[400];
    std::printf("  carrier 1: %s, SNR %.1f dB, EVM %.1f %%\n", counts(s1).c_str(),
                static_cast<double>(s1.snr_db), static_cast<double>(s1.evm_percent));
    std::printf("  carrier 2: %s, SNR %.1f dB, EVM %.1f %%, mode %u, level %.2f dB\n",
                counts(c2.stats).c_str(), static_cast<double>(c2.stats.snr_db),
                static_cast<double>(c2.stats.evm_percent), static_cast<unsigned>(c2.tx_mode),
                static_cast<double>(c2.level_db));
    std::printf("  peak of the sum: %.2f dBFS\n", peak_max);
    for (size_t c = 0; c < 2; ++c)
        for (size_t s = 0; s < 2; ++s)
            std::printf("  carrier %zu stream %zu: sent %llu -> %llu, received %llu -> %llu, dropped %llu\n",
                        c + 1, s, static_cast<unsigned long long>(a[c][s].sent),
                        static_cast<unsigned long long>(b[c][s].sent),
                        static_cast<unsigned long long>(a[c][s].received),
                        static_cast<unsigned long long>(b[c][s].received),
                        static_cast<unsigned long long>(b[c][s].dropped));
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());

    check(s1.sync_state >= SyncState::Locked && s1.frames_bad == 0 && s1.frames_ok >= 88,
          "carrier 1 locked, no bad frame, at least 88 ok (" + counts(s1) + ")");
    check(c2.running && c2.stats.sync_state >= SyncState::Locked &&
              c2.stats.frames_bad == 0 && c2.stats.frames_ok >= 108,
          "carrier 2 running, locked, no bad frame, at least 108 ok (" +
              counts(c2.stats) + ")");
    auto rise = [&](size_t c, size_t s) {
        return static_cast<long long>(b[c][s].received) - static_cast<long long>(a[c][s].received);
    };
    std::snprintf(m, sizeof(m), "stream 0 on carrier 1 rises by %lld (at least 650) and is %llu on carrier 2",
                  rise(0, 0), static_cast<unsigned long long>(b[1][0].received));
    check(rise(0, 0) >= 650 && b[1][0].received == 0, m);
    std::snprintf(m, sizeof(m), "stream 1 on carrier 2 rises by %lld (at least 650) and is %llu on carrier 1",
                  rise(1, 1), static_cast<unsigned long long>(b[0][1].received));
    check(rise(1, 1) >= 650 && b[0][1].received == 0, m);
    check(b[0][0].dropped == 0 && b[0][1].dropped == 0 &&
              b[1][0].dropped == 0 && b[1][1].dropped == 0,
          "no packet dropped by the muxer, either stream");
    check(c2.tx_mode == static_cast<uint8_t>(linkModeFor(Modulation::QAM256, FECRate::Rate_2_3)) &&
              last1.modulation == Modulation::QAM64 && last1.fec == FECRate::Rate_3_4,
          "different modes ran: carrier 2 64-QAM 4/5, carrier 1 64-QAM 3/4");
    check(peak_max < 0.0, "the sum stays below full scale");
    check(r.notices.empty(), "no notice (the loopback note is in the status)");
}

void testOverlapRefused(QCoreApplication& app) {
    std::printf("\n=== 9b. Carriers that overlap, or sit too close, are refused, then corrected ===\n");
    // Three states in turn: carrier 2 at 9 kHz (the bands overlap: the overlap
    // sentence), at 13.5 kHz (the bands do not overlap but carrier 2's receive
    // filter cannot keep carrier 1 out: the filter sentence), at 19 kHz (accepted).
    auto moveCarrier2 = [](double hz) {
        return [hz](AudioEngine& e, AppState& st) {
            {
                std::lock_guard<std::mutex> lk(st.mtx);
                st.carrier2.center_hz = hz;
            }
            e.onConfigChanged();
        };
    };
    const std::vector<Step> steps = {
        {3.0, moveCarrier2(13500.0)},
        {6.0, moveCarrier2(19000.0)},
        {8.0, [](AudioEngine&, AppState&) {}},   // a snapshot 2 s into the corrected run
    };
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        st.carrier2.center_hz = 9000.0;
        ec.loopback_channel.snr_db = 30.0;
    }, 13.0, steps);
    if (r.before_step.size() != steps.size()) {
        check(false, "the scheduled change ran");
        return;
    }
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    check(countNotices(r, "overlap") == 1,
          "exactly one notice contains 'overlap' (" + std::to_string(countNotices(r, "overlap")) + ")");
    // At 13.5 kHz no gap would help carrier 2 (its own filter, moved up, meets the
    // Nyquist frequency first), so the sentence is the planner's own, naming the
    // cyclic prefix (measured: 42 samples needed against the 16 it allows).
    const char* gap_text = "Carrier 2: The receive filter that keeps the neighbor carrier";
    check(countNotices(r, gap_text) == 1 && countNotices(r, "lengthen the cyclic prefix") == 1,
          "exactly one notice is the filter sentence for carrier 2, and it names the cyclic prefix (" +
              std::to_string(countNotices(r, gap_text)) + ")");
    for (size_t k = 0; k < 2; ++k) {
        const Snapshot& before = r.before_step[k];
        check(before.stats.frames_tx == 0 && before.status.carrier2.stats.frames_tx == 0 &&
                  !before.status.carrier2.running,
              std::string("nothing was transmitted while refused, ") + (k == 0 ? "overlap" : "too close") +
                  " (" + counts(before.stats) + "; carrier 2: " +
                  counts(before.status.carrier2.stats) + ")");
    }
    // The first frame after a start can be lost on a carrier (measured: one bad
    // frame on carrier 2 within the first 2 s of this run, none in 9a, which
    // starts both carriers the same way); no frame may be bad after the first
    // 2 s of the corrected run, and both carriers must decode in that time.
    const Snapshot& mid = r.before_step[2];
    const CarrierReadout& c2 = r.end.status.carrier2;
    const CarrierReadout& m2 = mid.status.carrier2;
    check(r.end.stats.frames_ok >= mid.stats.frames_ok + kMinFramesPerWindow &&
              r.end.stats.frames_bad == mid.stats.frames_bad &&
              c2.running && c2.stats.frames_ok >= m2.stats.frames_ok + kMinFramesPerWindow &&
              c2.stats.frames_bad == m2.stats.frames_bad,
          "after the correction both carriers decode and no frame is bad after the first 2 s (" +
              counts(mid.stats) + " -> " + counts(r.end.stats) + "; carrier 2: " +
              counts(m2.stats) + " -> " + counts(c2.stats) + ")");
}

void testCarrier2Disabled(QCoreApplication& app) {
    std::printf("\n=== 9c. Carrier 2 disabled is the single-carrier engine ===\n");
    AudioEngine::StreamPacketCounts b;
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
        st.carrier2.enabled     = false;
        st.carrier2.center_hz   = 12000.0;               // would overlap
        st.carrier2.stream_mask = 1u;                    // claims stream 0
        st.carrier2.frame.fec_rate = FECRate::Rate_2_5;  // refused if it were read
    }, 3.0, {}, [&](AudioEngine& e) { b = e.streamPacketCounts(0, 0); });
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    check(r.notices.empty(), "no notice");
    check(r.end.stats.frames_ok >= 10 && r.end.stats.frames_bad == 0,
          "carrier 1 decodes (" + counts(r.end.stats) + ")");
    check(b.received > 0, "stream 0 is received on carrier 1 (" + std::to_string(b.received) + ")");
    check(!r.end.status.carrier2.running && !r.end.status.carrier2.enabled,
          "carrier 2 is not running");
}

// ---------------------------------------------------------------------------
// Case 9d and 9e: the passband file seam. The tap writes the real passband the
// engine sends to the device (headerless float32 at the device rate); the
// source reads one. 9d runs the engine against itself through a file; 9e runs
// it against the command-line tools, which build their carrier with
// cli::makeCliLinkConfig, in both directions.
// ---------------------------------------------------------------------------

std::string g_argv0;

// Where the test's files go: GW_TEST_OUT_DIR when CMake gave one, else the
// directory of this executable. Never %TEMP%, never the repository.
std::string outDir() {
#ifdef GW_TEST_OUT_DIR
    return GW_TEST_OUT_DIR;
#else
    const size_t k = g_argv0.find_last_of("/\\");
    return k == std::string::npos ? std::string(".") : g_argv0.substr(0, k);
#endif
}

long long fileSize(const std::string& path) {
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return -1;
    std::fseek(f, 0, SEEK_END);
    const long long n = static_cast<long long>(std::ftell(f));
    std::fclose(f);
    return n;
}

std::string quoteArg(const std::string& s) { return "\"" + s + "\""; }

// Runs a command line (stderr and stdout redirected by the caller); the exit
// status, -1 when it did not start.
int runCommand(const std::string& cmd) {
#ifdef _WIN32
    const std::string line = "\"" + cmd + "\"";   // cmd.exe strips one outer pair of quotes
    return std::system(line.c_str());
#else
    return std::system(cmd.c_str());
#endif
}

std::string readText(const std::string& path) {
    std::string out;
    if (std::FILE* f = std::fopen(path.c_str(), "rb")) {
        char b[4096];
        size_t n;
        while ((n = std::fread(b, 1, sizeof(b), f)) > 0) out.append(b, n);
        std::fclose(f);
    }
    return out;
}

// The setup 9d uses: the default AppState with stream 0 on.
void defaultSeamSetup(AppState& st) {
    st.stream_configs[0].enabled = true;
}

// The engine configured as a user sets it for the tools' -m <mod> -f <rate>
// -F <fft> -s 48000 -c <center>: those five values. The bandwidth is left at
// 0, "automatic", which the engine resolves from the sample rate and the
// center with the rule the tools use (autoSignalBandwidthHz); nothing is
// copied from the tools by hand. The frame target, the preamble cadence (a
// time, 1 s, in both), and the receiver options are the engine's own. The
// tools' link configuration is returned only for the printout, and carries
// the same resolved bandwidth.
CarrierLinkConfig toolMatchedSetup(AppState& st, float center, Modulation mod,
                                   FECRate rate, uint16_t fft) {
    st.modem.sample_rate = 48000;
    st.modem.center_freq = center;
    st.modem.signal_bw   = 0.f;
    st.ofdm.fft_size     = fft;
    st.ofdm.sample_rate  = 48000;
    st.ofdm.target_bw_hz = 0.f;
    st.ofdm.modulation   = mod;
    st.frame.fec_rate    = rate;
    st.stream_configs[0].enabled = true;
    OFDMParams o = st.ofdm;
    o.target_bw_hz = autoSignalBandwidthHz(48000.0, center);
    return cli::makeCliLinkConfig(o, cli::cliLinkMode(mod, rate), true);
}

void printLinkConfig(const char* who, const CarrierLinkConfig& c) {
    std::printf("  %s: fft %u, sr %u, cp %zu, target_bw %.1f, guards %u/%u, runs %zu, "
                "symbols/frame %zu, data cells/symbol %zu, pls copies %u, "
                "preamble every %u frames, tx_mode %u, mmse %d, phase_tracker %d, "
                "fine_timing %d, afc %d, pwl %d\n",
                who, static_cast<unsigned>(c.ofdm.fft_size),
                static_cast<unsigned>(c.ofdm.sample_rate),
                static_cast<size_t>(c.ofdm.symbolLength() - c.ofdm.fft_size),
                static_cast<double>(c.ofdm.target_bw_hz),
                static_cast<unsigned>(c.ofdm.guard_left),
                static_cast<unsigned>(c.ofdm.guard_right), c.ofdm.explicit_runs.size(),
                static_cast<size_t>(c.frame.symbols_per_frame),
                static_cast<size_t>(c.frame.data_cells_per_symbol),
                static_cast<unsigned>(c.frame.pls_copies),
                static_cast<unsigned>(c.preamble_every_frames),
                static_cast<unsigned>(c.tx_mode), c.use_mmse, c.phase_tracker,
                c.fine_timing, c.afc, c.use_pwl_demap);
}

void testPassbandFileSeam(QCoreApplication& app) {
    std::printf("\n=== 9d. File seam, engine to file to engine ===\n");
    const std::string tap = outDir() + "/engine_tap_9d.f32";
    std::remove(tap.c_str());
    AudioEngine::StreamPacketCounts p1;
    const Run r1 = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        defaultSeamSetup(st);
        ec.loopback_real_if = true;
        ec.tx_passband_tap_path = tap;
    }, 6.0, {}, [&](AudioEngine& e) { p1 = e.streamPacketCounts(0, 0); });
    for (const auto& n : r1.notices) std::printf("    run 1 notice: %s\n", n.c_str());
    const long long bytes = fileSize(tap);
    std::printf("  run 1: %s, stream 0 sent %llu; tap file %lld bytes = %lld samples "
                "(%.3f s at 48 kHz)\n", counts(r1.end.stats).c_str(),
                static_cast<unsigned long long>(p1.sent), bytes, bytes / 4,
                static_cast<double>(bytes) / 4.0 / 48000.0);
    check(bytes > 0 && bytes % 4 == 0,
          "the tap file holds a positive whole number of float32 samples (" +
              std::to_string(bytes) + " bytes)");

    AudioEngine::StreamPacketCounts p2;
    const Run r2 = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        defaultSeamSetup(st);
        ec.loopback_real_if = true;
        ec.rx_passband_source_path = tap;
    }, 7.0, {}, [&](AudioEngine& e) { p2 = e.streamPacketCounts(0, 0); }, false);
    for (const auto& n : r2.notices) std::printf("    run 2 notice: %s\n", n.c_str());
    std::printf("  run 2: %s, stream 0 received %llu\n", counts(r2.end.stats).c_str(),
                static_cast<unsigned long long>(p2.received));
    check(r2.end.stats.sync_state >= SyncState::Locked || r2.end.stats.frames_ok > 0,
          "run 2 locked (" + counts(r2.end.stats) + ")");
    check(r2.end.stats.frames_bad == 0 && r2.end.stats.frames_ok >= 40,
          "run 2: no bad frame, at least 40 ok (" + counts(r2.end.stats) + ")");
    check(p2.received >= 200,
          "stream 0 received at least 200 packets (" + std::to_string(p2.received) + ")");
    check(countNotices(r2, "source file ended") == 1,
          "exactly one notice contains 'source file ended' (" +
              std::to_string(countNotices(r2, "source file ended")) + ")");

    // A file that cannot be opened is a loud refusal: one notice, nothing sent.
    const Run r3 = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        defaultSeamSetup(st);
        ec.rx_passband_source_path = outDir() + "/no_such_directory/none.f32";
    }, 1.0, {}, nullptr, false);
    check(countNotices(r3, "could not be opened") == 1 && r3.end.stats.frames_ok == 0,
          "an unopenable source file is refused with one notice");
    const Run r4 = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        defaultSeamSetup(st);
        ec.tx_passband_tap_path = outDir() + "/no_such_directory/none.f32";
    }, 1.0, {});
    check(countNotices(r4, "could not be opened") == 1 && r4.end.stats.frames_tx == 0,
          "an unopenable tap file is refused with one notice and nothing is transmitted (" +
              counts(r4.end.stats) + ")");
}

// "Decoded N samples" and "codewords accepted X of Y" from gw_decode's stderr.
bool parseDecodeLog(const std::string& log, long long& samples, long long& cw_ok,
                    long long& cw_all) {
    samples = cw_ok = cw_all = -1;
    size_t k = log.find("Decoded ");
    if (k != std::string::npos) samples = std::atoll(log.c_str() + k + 8);
    k = log.find("codewords accepted ");
    if (k != std::string::npos) {
        cw_ok = std::atoll(log.c_str() + k + 19);
        const size_t o = log.find(" of ", k);
        if (o != std::string::npos) cw_all = std::atoll(log.c_str() + o + 4);
    }
    return samples >= 0 && cw_ok >= 0 && cw_all >= 0;
}

void testAgainstToolsAt(QCoreApplication& app, Modulation mod, FECRate rate,
                        uint16_t fft, const char* modTok, const char* fecTok,
                        const char* tag) {
    std::printf("\n=== 9e. Engine against gw_decode and gw_encode (%s %s, FFT %u, 48 kHz) ===\n",
                modTok, fecTok, static_cast<unsigned>(fft));
    const std::string toolArgs = std::string(" -m ") + modTok + " -f " + fecTok +
                                 " -F " + std::to_string(fft) + " -s 48000 -c 12000";
#if defined(GW_ENCODE_EXE) && defined(GW_DECODE_EXE)
    const std::string enc = GW_ENCODE_EXE, dec = GW_DECODE_EXE;
    const std::string dir = outDir();
    const float center = 12000.f;
    {
        AppState probe;
        const CarrierLinkConfig cfg = toolMatchedSetup(probe, center, mod, rate, fft);
        printLinkConfig("tools' configuration (cli::makeCliLinkConfig)", cfg);
        std::printf("  frame %zu samples, preamble %zu samples\n",
                    carrierFrameSamples(cfg), carrierPreambleSamples(cfg));
    }

    // ---- a. engine -> tap file -> gw_decode
    const std::string tap = dir + "/engine_tap_9e_" + std::string(tag) + ".f32";
    const std::string wavout = dir + "/engine_tap_9e_" + std::string(tag) + "_decoded.wav";
    const std::string dlog = dir + "/engine_tap_9e_" + std::string(tag) + "_decode.log";
    std::remove(tap.c_str());
    std::remove(wavout.c_str());
    AudioEngine::StreamPacketCounts sent;
    const double tx_seconds = 8.0;
    const Run ra = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        toolMatchedSetup(st, center, mod, rate, fft);
        ec.tx_passband_tap_path = tap;
    }, tx_seconds, {}, [&](AudioEngine& e) { sent = e.streamPacketCounts(0, 0); });
    for (const auto& n : ra.notices) std::printf("    notice: %s\n", n.c_str());
    const long long bytes = fileSize(tap);
    const std::string cmd_a = quoteArg(dec) + " -i " + quoteArg(tap) + " -o " + quoteArg(wavout) +
                              toolArgs;
    std::printf("  a. engine: %s, stream 0 sent %llu packets, tap %lld bytes (%.3f s)\n",
                counts(ra.end.stats).c_str(), static_cast<unsigned long long>(sent.sent),
                bytes, static_cast<double>(bytes) / 4.0 / 48000.0);
    std::printf("  a. command: %s 2> %s\n", cmd_a.c_str(), dlog.c_str());
    const int rc_a = (bytes > 0) ? runCommand(cmd_a + " 2> " + quoteArg(dlog)) : -1;
    const std::string log_a = readText(dlog);
    std::printf("  a. gw_decode exit %d, said:\n%s", rc_a, log_a.c_str());
    long long dsamples = -1, cw_ok = -1, cw_all = -1;
    const bool parsed = parseDecodeLog(log_a, dsamples, cw_ok, cw_all);
    const double expect_s = static_cast<double>(sent.sent) * 0.020;
    const double got_s = static_cast<double>(dsamples) / 48000.0;
    char m[400];
    std::snprintf(m, sizeof(m), "gw_decode exits 0 on the engine's file (exit %d)", rc_a);
    check(rc_a == 0, m);
    std::snprintf(m, sizeof(m),
                  "decoded audio is %.3f s; the engine sent %llu packets of 20 ms = %.3f s "
                  "(within 10 %%)", got_s, static_cast<unsigned long long>(sent.sent), expect_s);
    check(parsed && expect_s > 0.0 && std::fabs(got_s - expect_s) <= 0.10 * expect_s, m);
    std::snprintf(m, sizeof(m), "no codeword failed (accepted %lld of %lld)", cw_ok, cw_all);
    check(parsed && cw_all > 0 && cw_ok == cw_all, m);

    // ---- b. gw_encode -> file -> engine
    const std::string wavin  = dir + "/engine_tools_9e_" + std::string(tag) + "_in.wav";
    const std::string rawin  = dir + "/engine_tools_9e_" + std::string(tag) + "_enc.f32";
    const std::string elog   = dir + "/engine_tools_9e_" + std::string(tag) + "_encode.log";
    const double tone_s = 6.0;
    {
        std::vector<float> pcm(static_cast<size_t>(tone_s * 48000.0));
        for (size_t i = 0; i < pcm.size(); ++i)
            pcm[i] = 0.3f * static_cast<float>(
                std::sin(2.0 * 3.14159265358979323846 * 440.0 * static_cast<double>(i) / 48000.0));
        std::string err;
        const bool ok = wav::writeFloat16(wavin, pcm.data(), pcm.size(), 48000, 1, &err);
        check(ok, "wrote the 6 s tone WAV for gw_encode " + err);
        if (!ok) return;
    }
    std::remove(rawin.c_str());
    const std::string cmd_b = quoteArg(enc) + " -i " + quoteArg(wavin) + " -o " + quoteArg(rawin) +
                              toolArgs + " --headless";
    std::printf("  b. command: %s 2> %s\n", cmd_b.c_str(), elog.c_str());
    const int rc_b = runCommand(cmd_b + " 2> " + quoteArg(elog));
    const long long rawbytes = fileSize(rawin);
    std::printf("  b. gw_encode exit %d, file %lld bytes (%.3f s)\n%s", rc_b, rawbytes,
                static_cast<double>(rawbytes) / 4.0 / 48000.0, readText(elog).c_str());
    check(rc_b == 0 && rawbytes > 0, "gw_encode wrote a passband file");
    if (rc_b != 0 || rawbytes <= 0) return;
    const double file_s = static_cast<double>(rawbytes) / 4.0 / 48000.0;
    AudioEngine::StreamPacketCounts got;
    uint64_t acq = 0;
    const Run rb = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        toolMatchedSetup(st, center, mod, rate, fft);
        ec.rx_passband_source_path = rawin;
    }, file_s + 1.0, {}, [&](AudioEngine& e) { got = e.streamPacketCounts(0, 0); acq = e.acquisitionCount(); }, false);
    for (const auto& n : rb.notices) std::printf("    notice: %s\n", n.c_str());
    std::printf("  b. engine: %s, stream 0 received %llu packets, acquisitions %llu\n",
                counts(rb.end.stats).c_str(), static_cast<unsigned long long>(got.received),
                static_cast<unsigned long long>(acq));
    const double want_pk = tone_s / 0.020;
    const double tol_pk = std::max(0.10 * want_pk, 1.0);
    std::snprintf(m, sizeof(m), "the engine locked on the tool's file with no bad frame "
                  "after lock (%s)", counts(rb.end.stats).c_str());
    check(acq >= 1 && rb.end.stats.frames_ok > 0 &&
              rb.end.stats.frames_bad == 0, m);
    std::snprintf(m, sizeof(m), "stream 0 received %llu packets; %.0f s of tone is %.0f "
                  "(within 10 %%, 20 ms)", static_cast<unsigned long long>(got.received),
                  tone_s, want_pk);
    check(std::fabs(static_cast<double>(got.received) - want_pk) <= tol_pk, m);
#else
    (void)app;
    std::printf("  NOT RUN: gw_encode and gw_decode were not built (GW_ENCODE_EXE and "
                "GW_DECODE_EXE are not defined)\n");
#endif
}

void testAgainstTools(QCoreApplication& app) {
    testAgainstToolsAt(app, Modulation::QPSK,  FECRate::Rate_1_2, 256,  "qpsk",  "1/2", "qpsk12_256");
    testAgainstToolsAt(app, Modulation::QAM16, FECRate::Rate_3_4, 512,  "qam16", "3/4", "qam16_34_512");
    testAgainstToolsAt(app, Modulation::QAM64, FECRate::Rate_2_3, 1024, "qam64", "2/3", "qam64_23_1024");
}

// ---------------------------------------------------------------------------
// Case 9f: refusals and notices of the two-carrier engine that 9a to 9c do not
// exercise.
// ---------------------------------------------------------------------------

void testTwoCarrierNotices(QCoreApplication& app) {
    std::printf("\n=== 9f. Shared input device, AMC and peak reduction with two carriers ===\n");
    // A microphone stream on each carrier from the same input device: refused
    // before any converter or device is opened, so it needs no input device.
    {
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            ec.loopback_channel.snr_db = 30.0;
            st.stream_configs[0].source = StreamAudioSource::Microphone;
            st.stream_configs[1].source = StreamAudioSource::Microphone;
            st.stream_configs[0].input_device = -1;
            st.stream_configs[1].input_device = -1;
        }, 3.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "same input device") == 1,
              "one notice says two streams use the same input device (" +
                  std::to_string(countNotices(r, "same input device")) + ")");
        check(r.end.stats.frames_tx == 0 && r.end.status.carrier2.stats.frames_tx == 0 &&
                  !r.end.status.carrier2.running,
              "neither carrier transmitted (" + counts(r.end.stats) + "; carrier 2: " +
                  counts(r.end.status.carrier2.stats) + ")");
    }
    // AMC with carrier 2.
    {
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            ec.loopback_channel.snr_db = 30.0;
            ec.use_amc = true;
        }, 6.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const CarrierReadout& c2 = r.end.status.carrier2;
        check(countNotices(r, "Adaptive modulation and VCM change carrier 1 only") == 1,
              "AMC with carrier 2: one 'carrier 1 only' notice (" +
                  std::to_string(countNotices(r, "Adaptive modulation and VCM")) + ")");
        check(c2.running && c2.stats.frames_ok >= kMinFramesPerWindow &&
                  r.end.stats.frames_ok >= kMinFramesPerWindow,
              "both carriers still run (" + counts(r.end.stats) + "; carrier 2: " +
                  counts(c2.stats) + ")");
        check(c2.tx_mode == static_cast<uint8_t>(linkModeFor(Modulation::QAM256, FECRate::Rate_2_3)),
              "carrier 2 keeps its configured mode");
    }
    // Peak reduction with carrier 2.
    {
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            ec.loopback_channel.snr_db = 30.0;
            ec.papr.enabled = true;
        }, 6.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const CarrierReadout& c2 = r.end.status.carrier2;
        check(countNotices(r, "Peak reduction runs on carrier 1 only") == 1,
              "peak reduction with carrier 2: one notice (" +
                  std::to_string(countNotices(r, "Peak reduction")) + ")");
        check(c2.running && c2.stats.frames_ok >= kMinFramesPerWindow &&
                  r.end.stats.frames_ok >= kMinFramesPerWindow,
              "both carriers still run (" + counts(r.end.stats) + "; carrier 2: " +
                  counts(c2.stats) + ")");
    }
}

} // namespace

// ---------------------------------------------------------------------------
// Case 10: engine fixes of the Phase 2 review (B-05 and B-07 to B-17).
// ---------------------------------------------------------------------------

// B-08: with the table restricted to the link's modes, every recommendation is
// a link mode, the table rises in net rate and required SNR together, and a
// mode the SNR no longer supports is left at once.
void testAmcLinkModes() {
    std::printf("\n=== 10a. AMC recommends link modes only, by net rate ===\n");
    OFDMParams ofdm;
    ofdm.fft_size = 256;
    ofdm.sample_rate = 48000;
    ofdm.target_bw_hz = 19200.f;
    std::vector<AMCLinkMode> modes;
    size_t pairs = 0;
    const Modulation mods[] = {Modulation::BPSK, Modulation::QPSK, Modulation::QAM16,
                               Modulation::QAM64, Modulation::QAM256, Modulation::QAM1024,
                               Modulation::QAM4096};
    const FECRate fecs[] = {FECRate::Rate_1_4, FECRate::Rate_1_3, FECRate::Rate_2_5,
                            FECRate::Rate_1_2, FECRate::Rate_3_5, FECRate::Rate_2_3,
                            FECRate::Rate_3_4, FECRate::Rate_4_5, FECRate::Rate_5_6,
                            FECRate::Rate_8_9, FECRate::Rate_9_10};
    for (Modulation mod : mods) {
        for (FECRate fec : fecs) {
            ++pairs;
            const int idx = linkModeFor(mod, fec);
            if (idx < 0) continue;
            const CarrierLinkConfig lc = makeCarrierLinkConfig(
                ofdm, static_cast<uint8_t>(idx), 0.100, 1.0);
            modes.push_back({mod, fec, carrierNetBitrate(lc, static_cast<uint8_t>(idx))});
        }
    }
    AMCSelector amc;
    amc.restrictTo(modes);
    const auto& t = amc.table();
    std::printf("  %zu pairs in the AMC space, %zu are link modes, %zu left after removing "
                "modes another beats\n", pairs, modes.size(), t.size());
    bool rising = !t.empty();
    for (size_t i = 1; i < t.size(); ++i)
        if (!(t[i].spectral_eff_bps_hz > t[i - 1].spectral_eff_bps_hz &&
              t[i].threshold_db > t[i - 1].threshold_db)) rising = false;
    check(rising, "net rate and required SNR both rise along the table");
    bool all_modes = true, held_downgrade = false;
    for (float snr = -6.f; snr <= 42.f; snr += 0.5f) {
        AMCSelector a;
        a.restrictTo(modes);
        AMCEntry rec{};
        for (int k = 0; k < 8; ++k)
            rec = a.recommend(snr, Modulation::QAM64, FECRate::Rate_3_4);
        if (linkModeFor(rec.mod, rec.fec) < 0) all_modes = false;
        // A current mode whose threshold is more than the down margin above
        // the SNR must be left.
        float cur_thr = -1000.f;
        for (const auto& e : a.table())
            if (e.mod == Modulation::QAM64 && e.fec == FECRate::Rate_3_4) cur_thr = e.threshold_db;
        if (cur_thr > -999.f && cur_thr - a.config().down_margin_db > snr + 0.5f &&
            rec.mod == Modulation::QAM64 && rec.fec == FECRate::Rate_3_4)
            held_downgrade = true;
    }
    check(all_modes, "every recommendation from -6 to 42 dB is a link mode");
    check(!held_downgrade, "a mode the SNR no longer supports is never held");
}

// B-07: an AMC step on carrier 1 leaves carrier 2 running: its frame count
// never drops and it is never without a link.
void testAmcKeepsCarrier2(QCoreApplication& app) {
    std::printf("\n=== 10b. AMC step on carrier 1 leaves carrier 2 running ===\n");
    std::vector<unsigned long long> c2ok;
    bool c2_always_running = true;
    std::vector<Step> steps;
    for (int i = 4; i <= 38; ++i)
        steps.push_back({0.5 * i, [&](AudioEngine&, AppState& st) {
                             const Snapshot s = snapshot(st);
                             c2ok.push_back(s.status.carrier2.stats.frames_ok);
                             if (!s.status.carrier2.running) c2_always_running = false;
                         }});
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        ec.loopback_channel.snr_db = 40.0;
        ec.use_amc = true;   // at 40 dB the selector steps carrier 1 up from 64-QAM 3/4
    }, 20.0, steps);
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    bool monotone = true;
    for (size_t i = 1; i < c2ok.size(); ++i) if (c2ok[i] < c2ok[i - 1]) monotone = false;
    const bool stepped = r.end.modulation != Modulation::QAM64 || r.end.fec != FECRate::Rate_3_4;
    std::printf("  carrier 1 ended at %s %s; carrier 2 frames ok %llu -> %llu over %zu samples\n",
                modulationName(r.end.modulation), fecRateName(r.end.fec),
                c2ok.empty() ? 0ULL : c2ok.front(), c2ok.empty() ? 0ULL : c2ok.back(), c2ok.size());
    check(stepped, "AMC changed carrier 1's mode during the run");
    check(monotone && c2_always_running,
          "carrier 2's frame count never fell and it was always running");
    // Floor of 100 frames by 19 s: old 100 (the share 100 / 127 = 0.79 of the frames
    // a carrier made in 20 s), new measured 129 by 19 s on carrier 2 (256-QAM 2/3,
    // frame time about 0.145 s), 0.79 x 129 = 102, so 100 stands.
    check(!c2ok.empty() && c2ok.back() >= 100 && r.end.status.carrier2.stats.frames_bad == 0,
          "carrier 2 decodes throughout with no bad frame (" +
              counts(r.end.status.carrier2.stats) + ")");
}

// B-09, B-14: a stereo stream and the reserved eighth stream are each said
// once, however many rebuilds follow; the stereo stream is planned as mono at
// its whole share and nothing is dropped.
void testNoticesOnce(QCoreApplication& app) {
    std::printf("\n=== 10c. Stereo notice, and notices once across rebuilds ===\n");
    AudioEngine::StreamPacketCounts d;
    const std::vector<Step> steps = {
        {3.0, [](AudioEngine& e, AppState&) { e.onConfigChanged(); }},
        {5.0, [](AudioEngine& e, AppState&) { e.onConfigChanged(); }},
    };
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
        setModcod(st, Modulation::QAM64, FECRate::Rate_2_3);
        st.stream_configs[0].enabled = true;
        st.stream_configs[0].channels = 2;
        st.stream_configs[MAX_STREAMS - 1] = st.stream_configs[0];
        st.stream_configs[MAX_STREAMS - 1].enabled = true;
        toneStreams(st);
    }, 12.0, steps, [&](AudioEngine& e) { d = e.streamPacketCounts(0, 0); });
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    check(countNotices(r, "is stereo") == 1,
          "the stereo notice comes once across two rebuilds (" +
              std::to_string(countNotices(r, "is stereo")) + ")");
    check(countNotices(r, "the eighth") == 1,
          "the reserved-stream notice comes once across two rebuilds (" +
              std::to_string(countNotices(r, "the eighth")) + ")");
    check(d.dropped == 0 && countNotices(r, "do not fit") == 0,
          "the stereo stream, planned as mono, drops nothing (" +
              std::to_string(d.dropped) + ")");
}

// B-16, B-13: refusals with one notice each, nothing transmitted.
void testStartRefusals(QCoreApplication& app) {
    std::printf("\n=== 10d. Carrier 1 without a stream, and equal tap and source paths ===\n");
    {
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            ec.loopback_channel.snr_db = 30.0;
            st.carrier2.stream_mask = (1u << 0) | (1u << 1);   // carrier 2 claims both
        }, 3.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "Carrier 1 carries no enabled stream") == 1 &&
                  r.end.stats.frames_tx == 0 && r.end.status.carrier2.stats.frames_tx == 0,
              "carrier 1 with no stream is refused once, nothing is transmitted");
    }
    {
        const std::string same = outDir() + "/engine_same_path.f32";
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            defaultSeamSetup(st);
            ec.tx_passband_tap_path = same;
            ec.rx_passband_source_path = same;
        }, 2.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "are the same file") == 1 && r.end.stats.frames_tx == 0,
              "equal tap and source paths are refused once, nothing is transmitted");
        std::remove(same.c_str());
    }
}

// B-05: carrier 2 at another OFDM rate decodes (its frame length is its own).
void testCarrier2Rate(QCoreApplication& app) {
    std::printf("\n=== 10e. Carrier 2 at a 24 kHz OFDM rate ===\n");
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        st.carrier2.ofdm.sample_rate = 24000;
        st.carrier2.ofdm.fft_size = 128;
        st.carrier2.ofdm.target_bw_hz = 5000.f;
        st.carrier2.center_hz = 19500.0;   // 18,500 Hz is refused (13.4 dB), 18,750 the first accepted
        ec.loopback_channel.snr_db = 30.0;
    }, 12.0, {});
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const CarrierReadout& c2 = r.end.status.carrier2;
    check(r.end.stats.frames_ok >= 20 && c2.running && c2.stats.frames_ok >= 20 &&
              c2.stats.frames_bad == 0 && r.end.stats.frames_bad == 0,
          "both carriers decode with no bad frame (" + counts(r.end.stats) + "; carrier 2: " +
              counts(c2.stats) + ")");
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    g_argv0 = argv[0];
    std::printf("=== AudioEngine, headless loopback ===\n");
    // "engine_test channel" runs the channel model check alone, "engine_test
    // real-if" runs section 7 alone.
    if (argc > 1 && std::string(argv[1]) == "channel") {
        testChannelModel();
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "real-if") {
        testRealIfLoopback(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "two-carriers") {
        testTwoCarriers(app);
        testOverlapRefused(app);
        testCarrier2Disabled(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "seam") {
        testPassbandFileSeam(app);
        testAgainstTools(app);
        testTwoCarrierNotices(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "phase2") {
        testAmcLinkModes();
        testAmcKeepsCarrier2(app);
        testNoticesOnce(app);
        testStartRefusals(app);
        testCarrier2Rate(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "packets") {
        testPacketPlanning(app);
        testPacketPlanningMulti(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    testSteady(app);
    testVcmOnTheFly(app);
    testGuiRebuilds(app);
    testRefusedPair(app);
    testHierarchicalRefused(app);
    testTransmitterOnlyModcodChange(app);
    testKeyOffKeyOn(app);
    testPacketPlanning(app);
    testPacketPlanningMulti(app);
    testTwoCarriers(app);
    testOverlapRefused(app);
    testCarrier2Disabled(app);
    testPassbandFileSeam(app);
    testAgainstTools(app);
    testTwoCarrierNotices(app);
    testAmcLinkModes();
    testAmcKeepsCarrier2(app);
    testNoticesOnce(app);
    testStartRefusals(app);
    testCarrier2Rate(app);
    testRateCheck();
    testRealIfLoopback(app);
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
