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
 *      fails because of a receiver defect is listed under "KNOWN FAILING (not\n *      gated)" with its numbers and does not decide the exit code.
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
#include "../include/calibration.hpp"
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
#include <cstring>
#include <functional>
#include <limits>
#include <mutex>
#include <random>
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
// The engine's start rule for the carriers of `st`: carriersProblem() with
// each carrier's own mode stated, as the engine states it (the receive filter
// then owes a neighbor the rejection that mode needs).
std::string engineCarriersProblem(const AppState& st) {
    std::vector<CarrierPlan> plans;
    std::vector<int> pair;
    const auto pairKey = [](const ChannelRoute& r) {
        if (r.kind != RouteKind::IQ) return -1;
        return std::min<int>(r.ch, r.ch_q) * 65536 + std::max<int>(r.ch, r.ch_q);
    };
    for (size_t i = 0; i < 2; ++i) {
        if (i == 1 && !st.carrier2.enabled) break;
        const OFDMParams& o = (i == 0) ? st.ofdm : st.carrier2.ofdm;
        const FrameParams& f = (i == 0) ? st.frame : st.carrier2.frame;
        const int mode = linkModeFor(o.modulation, f.fec_rate);
        const std::vector<int> modes = mode >= 0 ? std::vector<int>{mode} : std::vector<int>{};
        const std::optional<CarrierSpec>& spec = (i == 0) ? st.plan1 : st.carrier2.plan;
        CarrierPlan p;
        if (spec.has_value()) {
            CarrierSpec sp = *spec;
            sp.modes = modes;
            p = withReceiverPullIn(derivePlan(st.modem.sample_rate, sp));
        } else {
            p = carrierPlanOf(st, i);
            p.modes = modes;
            p.highest_mode = mode;
            p.max_mode_supported = mode;
        }
        plans.push_back(p);
        pair.push_back(pairKey(i == 0 ? st.carrier1_rx_route : st.carrier2.rx_route));
    }
    return validateCarriersCapped(plans, pair);
}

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

    const std::string problem = engineCarriersProblem(st);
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
    // No frame may be bad after the correction, from the first one on (with
    // the channelizers on the summed route: 5 of 5 runs, see the handoff).
    const Snapshot& mid = r.before_step[2];
    const CarrierReadout& c2 = r.end.status.carrier2;
    const CarrierReadout& m2 = mid.status.carrier2;
    check(r.end.stats.frames_ok >= mid.stats.frames_ok + kMinFramesPerWindow &&
              r.end.stats.frames_bad == 0 &&
              c2.running && c2.stats.frames_ok >= m2.stats.frames_ok + kMinFramesPerWindow &&
              c2.stats.frames_bad == 0,
          "after the correction both carriers decode and no frame is bad (" +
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

// ---------------------------------------------------------------------------
// Case 11: the summed route's channelizers. 11a a planned carrier whose OFDM
// rate is the device rate divided by a whole number (no second carrier); 11b a
// rational rate and a ratio the channelizer refuses; 11c two carriers at the
// smallest gap validateCarriers accepts; 11d key-off and key-on cycles with
// two carriers and the squelch; 11e two carriers at FFT 512.
// ---------------------------------------------------------------------------

double evmDb(float percent) {
    return 20.0 * std::log10(std::max(1e-6, static_cast<double>(percent) / 100.0));
}

// The first center of carrier 2, scanning up from `from_hz` in `step_hz` steps,
// that the engine's rule (engineCarriersProblem) accepts with carrier 1 as it stands in `st`; 0 when
// none is accepted below 24 kHz.
double firstAcceptedCenter2(AppState& st, double from_hz, double step_hz) {
    for (double c = from_hz; c <= 24000.0; c += step_hz) {
        st.carrier2.center_hz = c;
        if (engineCarriersProblem(st).empty()) return c;
    }
    return 0.0;
}

void testChannelizerPlanned(QCoreApplication& app) {
    std::printf("\n=== 11a. Planned carrier 1 on a 48 kHz device, whole-number decimation ===\n");
    CarrierSpec spec;
    spec.segments.push_back({8000.0, 11000.0});
    spec.subcarrier_spacing_hz = 46.875;
    spec.cp_duration_s = 0.002;
    const CarrierPlan p = derivePlan(48000, spec);
    char m[300];
    std::snprintf(m, sizeof(m), "the plan is accepted ('%s') with a decimation of %u (at least 2), "
                  "OFDM rate %.0f Hz", p.refusal.c_str(), static_cast<unsigned>(p.decimation),
                  p.ofdm_rate_hz);
    check(p.ok && p.decimation >= 2, m);
    if (!p.ok || p.decimation < 2) return;
    AudioEngine::StreamPacketCounts a, b;
    const std::vector<Step> steps = {
        {4.0, [&a](AudioEngine& e, AppState&) { a = e.streamPacketCounts(0, 0); }},
    };
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        st.modem.sample_rate = 48000;
        detail::applyPlanNumerology(st.ofdm, p.ofdm);
        st.modem.center_freq = static_cast<float>(p.center_hz);
        st.ofdm.target_bw_hz = st.modem.signal_bw;
        st.plan1 = spec;
        // 1024-QAM 3/4: the 3 kHz band at QPSK 1/2 carries 1.5 kb/s (a frame
        // lasts 587 ms; measured), at 256-QAM 3/4 still not the 6 kb/s Opus
        // needs at its minimum plus the packet overhead (notice, 316 to 360
        // packets rise instead of 400).
        setModcod(st, Modulation::QAM1024, FECRate::Rate_3_4);
        st.stream_configs[0].enabled = true;
        toneStreams(st);
        ec.loopback_channel.snr_db = 35.0;
    }, 14.0, steps, [&b](AudioEngine& e) { b = e.streamPacketCounts(0, 0); });
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const ModemStats& s = r.end.stats;
    std::printf("  %s, SNR %.1f dB, EVM %.1f dB, stream 0 received %llu -> %llu\n",
                counts(s).c_str(), static_cast<double>(s.snr_db),
                evmDb(s.evm_percent), static_cast<unsigned long long>(a.received),
                static_cast<unsigned long long>(b.received));
    check(r.notices.empty(), "no notice");
    check(s.sync_state >= SyncState::Locked && s.frames_bad == 0 && s.frames_ok >= 40,
          "locked, no bad frame, at least 40 ok (" + counts(s) + ")");
    const long long rise = static_cast<long long>(b.received) - static_cast<long long>(a.received);
    // 10 s from 4 s to the end at 20 ms a packet is 500 packets: at least 400
    // (0.8 of them). The plan's 400 over 8 s is the whole 400 sent in 8 s; the
    // first 12 s run measured 398.
    check(rise >= 400, "stream 0 received rises by " + std::to_string(rise) +
                           " from 4 s to 14 s (at least 400 of the 500 sent)");
}

void testChannelizerRates(QCoreApplication& app) {
    std::printf("\n=== 11b. Carrier 2 at a rational OFDM rate, then at 44101 Hz (any ratio converts) ===\n");
    {
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            st.carrier2.ofdm.sample_rate = 32000;   // 2/3 of the device rate
            const double c = firstAcceptedCenter2(st, 12000.0, 50.0);
            std::printf("  carrier 2 center %.0f Hz (the first that the engine's rule accepts)\n", c);
            if (c > 0.0) st.carrier2.center_hz = c;
            ec.loopback_channel.snr_db = 30.0;
        }, 15.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const CarrierReadout& c2 = r.end.status.carrier2;
        std::printf("  carrier 1: %s, EVM %.1f dB; carrier 2: %s, EVM %.1f dB\n",
                    counts(r.end.stats).c_str(), evmDb(r.end.stats.evm_percent),
                    counts(c2.stats).c_str(), evmDb(c2.stats.evm_percent));
        check(r.notices.empty(), "no notice");
        check(r.end.stats.sync_state >= SyncState::Locked && r.end.stats.frames_bad == 0 &&
                  r.end.stats.frames_ok >= 20 && c2.running &&
                  c2.stats.sync_state >= SyncState::Locked && c2.stats.frames_bad == 0 &&
                  c2.stats.frames_ok >= 20,
              "both carriers lock with no bad frame (" + counts(r.end.stats) + "; carrier 2: " +
                  counts(c2.stats) + ")");
    }
    {
        // 48000 / 44101 reduces to a ratio past 160, which the channelizer
        // refused before the converter took any ratio. It runs now: both
        // carriers lock and decode, with no notice.
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            st.carrier2.ofdm.sample_rate = 44101;
            const double c = firstAcceptedCenter2(st, 12000.0, 50.0);
            std::printf("  carrier 2 center %.0f Hz (the first that the engine's rule accepts)\n", c);
            if (c > 0.0) st.carrier2.center_hz = c;
            ec.loopback_channel.snr_db = 30.0;
        }, 15.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const CarrierReadout& c2 = r.end.status.carrier2;
        std::printf("  carrier 1: %s; carrier 2: %s, EVM %.1f dB\n", counts(r.end.stats).c_str(),
                    counts(c2.stats).c_str(), evmDb(c2.stats.evm_percent));
        check(countNotices(r, "does not convert") == 0 && r.notices.empty(),
              "44101 Hz: no notice (" + std::to_string(r.notices.size()) + " notices)");
        check(r.end.stats.sync_state >= SyncState::Locked && r.end.stats.frames_bad == 0 &&
                  r.end.stats.frames_ok >= 20 && c2.running &&
                  c2.stats.sync_state >= SyncState::Locked && c2.stats.frames_bad == 0 &&
                  c2.stats.frames_ok >= 20,
              "44101 Hz: both carriers transmit, lock, and decode with no bad frame (" +
                  counts(r.end.stats) + "; carrier 2: " + counts(c2.stats) + ")");
    }
}

// One run of the 9a pair with the center of carrier 2 at `c2_center`. `other`:
// 0 both carriers, 1 carrier 1 alone, 2 carrier 2's settings alone on carrier 1.
Run neighborRun(QCoreApplication& app, double c2_center, int other, double snr_db) {
    return runEngine(app, [=](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        st.carrier2.center_hz = c2_center;
        ec.loopback_channel.snr_db = snr_db;
        if (other != 0) {
            // A single carrier takes the summed route (the channelizers, the
            // same front end as the pair) only when a passband seam is set;
            // otherwise it is the modem route's complex loopback, which has
            // no filters at all.
            ec.tx_passband_tap_path = outDir() + "/engine_11c_tap.f32";
            // Carrier 2's stream goes with it; both on one carrier would not
            // fit (the packet planner says so).
            st.stream_configs[1].enabled = false;
        }
        if (other == 1) {
            st.carrier2.enabled = false;
        } else if (other == 2) {
            st.carrier2.enabled = false;
            st.modem.center_freq = static_cast<float>(c2_center);
            setModcod(st, Modulation::QAM256, FECRate::Rate_2_3);
        }
    }, 12.0, {});
}

void testChannelizerNeighbor(QCoreApplication& app) {
    std::printf("\n=== 11c. Two carriers at the smallest gap validateCarriers accepts ===\n");
    AppState probe;
    twoCarrierSetup(probe);
    const double c2 = firstAcceptedCenter2(probe, 12000.0, 10.0);
    const BandEdges e1 = occupiedBandEdgesHz(probe.ofdm);
    const BandEdges e2 = occupiedBandEdgesHz(probe.carrier2.ofdm);
    const double gap = (c2 + e2.low_hz) - (static_cast<double>(probe.modem.center_freq) + e1.high_hz);
    char m[300];
    std::snprintf(m, sizeof(m), "carrier 2 at %.0f Hz is the first center (10 Hz steps) that "
                  "validateCarriers accepts: gap %.0f Hz", c2, gap);
    check(c2 > 0.0, m);
    if (c2 <= 0.0) return;
    probe.carrier2.center_hz = c2 - 10.0;
    check(!engineCarriersProblem(probe).empty(), "10 Hz closer is refused");
    // Two conditions. Without channel noise the EVM is the filters and the
    // neighbor's leakage alone (about -55 dB, so a leakage at -62 dB already
    // reads as 1 dB; measured), and the gate is the leakage itself: the
    // difference of the two EVM powers, at least 50 dB below the signal. With
    // channel noise at 30 dB (wideband, as in 9a) the EVM is -28 to -34 dB and
    // the 0.5 dB gate of the plan applies. A carrier alone sees the same
    // noise per carrier only 3.01 dB lower in noise power relative to the
    // pair: the pair's two carriers are each 6.02 dB below the sum the noise
    // is set against, a lone carrier is not. So the lone runs take
    // 3.01 dB less SNR.
    for (int pass = 0; pass < 2; ++pass) {
        const double snr = (pass == 0) ? -200.0 : 30.0;
        const double snr_solo = (pass == 0) ? -200.0 : 30.0 - 3.01;
        std::printf("  -- %s\n", pass == 0 ? "no channel noise" : "channel SNR 30 dB (26.99 dB alone)");
        const Run both  = neighborRun(app, c2, 0, snr);
        const Run solo1 = neighborRun(app, c2, 1, snr_solo);
        const Run solo2 = neighborRun(app, c2, 2, snr_solo);
        for (const auto& n : both.notices) std::printf("    notice (both): %s\n", n.c_str());
        for (const auto& n : solo1.notices) std::printf("    notice (carrier 1 alone): %s\n", n.c_str());
        for (const auto& n : solo2.notices) std::printf("    notice (carrier 2 alone): %s\n", n.c_str());
        const CarrierReadout& b2 = both.end.status.carrier2;
        check(both.notices.empty() && both.end.stats.frames_bad == 0 && b2.stats.frames_bad == 0 &&
                  both.end.stats.frames_ok >= 20 && b2.stats.frames_ok >= 20,
              "both carriers: no notice, no bad frame (" + counts(both.end.stats) + "; carrier 2: " +
                  counts(b2.stats) + ")");
        const double e_both[2] = {evmDb(both.end.stats.evm_percent), evmDb(b2.stats.evm_percent)};
        const double e_solo[2] = {evmDb(solo1.end.stats.evm_percent), evmDb(solo2.end.stats.evm_percent)};
        std::printf("  EVM carrier 1: %.2f dB with the neighbor, %.2f dB alone; carrier 2: %.2f dB with the "
                    "neighbor, %.2f dB alone\n", e_both[0], e_solo[0], e_both[1], e_solo[1]);
        check(solo1.end.stats.frames_bad == 0 && solo2.end.stats.frames_bad == 0 &&
                  solo1.end.stats.frames_ok >= 20 && solo2.end.stats.frames_ok >= 20 &&
                  solo1.notices.empty() && solo2.notices.empty(),
              "each carrier alone: no notice, no bad frame (" + counts(solo1.end.stats) + "; " +
                  counts(solo2.end.stats) + ")");
        for (size_t c = 0; c < 2; ++c) {
            if (pass == 0) {
                const double leak = std::pow(10.0, e_both[c] / 10.0) - std::pow(10.0, e_solo[c] / 10.0);
                const double leak_db = 10.0 * std::log10(std::max(leak, 1e-12));
                std::snprintf(m, sizeof(m), "carrier %zu: the neighbor's leakage is at least 50 dB below "
                              "the signal (%.1f dB; 1e-12 = no measurable leakage)", c + 1, leak_db);
                check(leak_db <= -50.0, m);
            } else {
                std::snprintf(m, sizeof(m), "carrier %zu EVM with the neighbor is within 0.5 dB of alone "
                              "(%+.2f dB)", c + 1, e_both[c] - e_solo[c]);
                check(std::fabs(e_both[c] - e_solo[c]) <= 0.5, m);
            }
        }
    }
    std::remove((outDir() + "/engine_11c_tap.f32").c_str());
}

void testChannelizerBursts(QCoreApplication& app) {
    std::printf("\n=== 11d. Five key-off and key-on cycles, two carriers, squelch on ===\n");
    constexpr double kStart = 3.0, kPeriod = 3.0, kOffFor = 1.0, kEnd = 20.0, kProbe = 0.05, kWatch = 1.5;
    constexpr int kCycles = 5;
    auto setKey = [](bool on, AppState& st) {
        std::lock_guard<std::mutex> lk(st.mtx);
        st.tx_enabled = on;
    };
    unsigned long long ok_at_on[kCycles][2] = {};
    unsigned long long bad_at[kCycles][2][2] = {};   // [cycle][carrier][0 = at key-off, 1 = at key-on]
    std::vector<std::vector<std::array<unsigned long long, 2>>> probes(kCycles);
    std::vector<Step> steps;
    for (int k = 0; k < kCycles; ++k) {
        const double off = kStart + k * kPeriod, on = off + kOffFor;
        steps.push_back({off, [=, &bad_at](AudioEngine&, AppState& st) {
                             const Snapshot s = snapshot(st);
                             bad_at[k][0][0] = s.stats.frames_bad;
                             bad_at[k][1][0] = s.status.carrier2.stats.frames_bad;
                             setKey(false, st);
                         }});
        steps.push_back({on, [=, &ok_at_on, &bad_at](AudioEngine&, AppState& st) {
                             setKey(true, st);
                             const Snapshot s = snapshot(st);
                             ok_at_on[k][0] = s.stats.frames_ok;
                             ok_at_on[k][1] = s.status.carrier2.stats.frames_ok;
                             bad_at[k][0][1] = s.stats.frames_bad;
                             bad_at[k][1][1] = s.status.carrier2.stats.frames_bad;
                         }});
        for (double t = on + kProbe; t <= on + kWatch; t += kProbe)
            steps.push_back({t, [k, &probes](AudioEngine&, AppState& st) {
                                 const Snapshot s = snapshot(st);
                                 probes[static_cast<size_t>(k)].push_back(
                                     {s.stats.frames_ok, s.status.carrier2.stats.frames_ok});
                             }});
    }
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        st.modem.enable_rx_squelch = true;
        ec.loopback_channel.snr_db = 30.0;
    }, kEnd, steps);
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const CarrierReadout& c2 = r.end.status.carrier2;
    std::printf("  carrier 1: %s; carrier 2: %s\n", counts(r.end.stats).c_str(),
                counts(c2.stats).c_str());
    // A receiver that is locked when the signal stops counts the frame that
    // never arrives as one bad frame (case 5 on the modem route measures the
    // same: one bad frame in its one gap, signal-gone drops 1). Measured here:
    // 1 to 2 such frames per gap and none while keyed on. So the gates are no
    // bad frame between a key-on and the next key-off (the burst start loses
    // nothing), and at most 2 in each gap.
    bool keyed_clean = true, gaps_short = true;
    for (int k = 0; k < kCycles; ++k) {
        std::printf("  cycle %d bad frames (carrier 1, carrier 2): at key-off %llu, %llu; at key-on %llu, %llu\n",
                    k + 1, bad_at[k][0][0], bad_at[k][1][0], bad_at[k][0][1], bad_at[k][1][1]);
        for (size_t c = 0; c < 2; ++c) {
            const unsigned long long prev_on = (k == 0) ? 0ULL : bad_at[k - 1][c][1];
            if (bad_at[k][c][0] != prev_on) keyed_clean = false;
            if (bad_at[k][c][1] - bad_at[k][c][0] > 2) gaps_short = false;
        }
    }
    const unsigned long long end_bad[2] = {r.end.stats.frames_bad, c2.stats.frames_bad};
    for (size_t c = 0; c < 2; ++c)
        if (end_bad[c] != bad_at[kCycles - 1][c][1]) keyed_clean = false;
    check(keyed_clean, "no bad frame while keyed on, either carrier");
    check(gaps_short, "at most 2 bad frames in each key-off gap, either carrier");
    // A frame lasts the keyed time over the frames made (the preambles are in
    // the mean).
    const double keyed = kEnd - kCycles * kOffFor;
    const double frame_s[2] = {keyed / static_cast<double>(std::max<unsigned long long>(1, r.end.stats.frames_tx)),
                               keyed / static_cast<double>(std::max<unsigned long long>(1, c2.stats.frames_tx))};
    for (int k = 0; k < kCycles; ++k) {
        for (int c = 0; c < 2; ++c) {
            double rec = -1.0;
            const auto& pr = probes[static_cast<size_t>(k)];
            for (size_t i = 0; i < pr.size(); ++i)
                if (pr[i][static_cast<size_t>(c)] > ok_at_on[k][c]) {
                    rec = (static_cast<double>(i) + 1.0) * kProbe;
                    break;
                }
            char b[240];
            // Two frame durations (the first frame after a start is not
            // decoded: the receiver acquires on its preamble) plus 0.1 s for
            // the preamble itself, the lead-in, the squelch delay, and the
            // probe step. Measured 0.40 s and 0.35 s in every cycle.
            std::snprintf(b, sizeof(b), "cycle %d, carrier %d: a frame decodes %.2f s after key-on "
                          "(at most 2 frame durations = %.2f s, plus 0.1 s)",
                          k + 1, c + 1, rec, 2.0 * frame_s[c]);
            check(rec > 0.0 && rec <= 2.0 * frame_s[c] + 0.1, b);
        }
    }
}

void testChannelizerFft512(QCoreApplication& app) {
    std::printf("\n=== 11e. Two carriers at FFT 512, cyclic prefix 1/4 ===\n");
    // Carrier 2 at the first center the engine's rule accepts, and at 18 kHz
    // (where an earlier measurement through the old converter chains lost the
    // first frame of each carrier after a start).
    for (int pass = 0; pass < 2; ++pass) {
        const Run r = runEngine(app, [pass](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            st.ofdm.fft_size = 512;
            st.carrier2.ofdm.fft_size = 512;
            const double c = (pass == 0) ? firstAcceptedCenter2(st, 12000.0, 250.0) : 18000.0;
            std::printf("  carrier 2 center %.0f Hz (%s)\n", c,
                        pass == 0 ? "the first in 250 Hz steps that the engine's rule accepts" : "fixed");
            if (c > 0.0) st.carrier2.center_hz = c;
            ec.loopback_channel.snr_db = 30.0;
        }, 15.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const CarrierReadout& c2 = r.end.status.carrier2;
        std::printf("  carrier 1: %s, EVM %.1f dB; carrier 2: %s, EVM %.1f dB\n",
                    counts(r.end.stats).c_str(), evmDb(r.end.stats.evm_percent),
                    counts(c2.stats).c_str(), evmDb(c2.stats.evm_percent));
        check(r.notices.empty(), "no notice");
        check(r.end.stats.sync_state >= SyncState::Locked && r.end.stats.frames_bad == 0 &&
                  r.end.stats.frames_ok >= 20 && c2.running &&
                  c2.stats.sync_state >= SyncState::Locked && c2.stats.frames_bad == 0 &&
                  c2.stats.frames_ok >= 20,
              "both carriers lock with no bad frame, the first frame after the start included (" +
                  counts(r.end.stats) + "; carrier 2: " + counts(c2.stats) + ")");
    }
}

void testChannelizerCases(QCoreApplication& app) {
    testChannelizerPlanned(app);
    testChannelizerRates(app);
    testChannelizerNeighbor(app);
    testChannelizerBursts(app);
    testChannelizerFft512(app);
}

// ---------------------------------------------------------------------------
// Case 12: the automatic device rate. 12a to 12d resolve it from two lists of
// native rates through the engine's test seam (no device is opened; the engine
// stays in software loopback), 12e runs a carrier at its own 48 kHz OFDM rate
// on a device rate of 192 and 384 kHz in software loopback.
// ---------------------------------------------------------------------------

void testAutomaticRate(QCoreApplication& app) {
    std::printf("\n=== 12a to 12d. The automatic device rate from two lists of native rates ===\n");
    auto lists = [](AudioEngineConfig& ec, std::vector<uint32_t> pb, std::vector<uint32_t> cap) {
        ec.test_rate_lists     = true;
        ec.test_playback_rates = std::move(pb);
        ec.test_capture_rates  = std::move(cap);
        ec.loopback_channel.snr_db = 30.0;
    };
    {
        uint32_t stored = 0;
        uint64_t builds = 0;
        AppState* sp = nullptr;
        const std::vector<Step> steps = {
            {3.0, [](AudioEngine& e, AppState&) { e.onConfigChanged(); }},
        };
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            sp = &st;
            st.device_rate_automatic = true;
            st.modem.sample_rate = 48000;
            lists(ec, {48000}, {192000});
        }, 7.0, steps, [&](AudioEngine& e) {
            builds = e.dspBuildCount();
            std::lock_guard<std::mutex> lk(sp->mtx);
            stored = sp->modem.sample_rate;
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        std::printf("  %s, %llu DSP builds\n", counts(r.end.stats).c_str(),
                    static_cast<unsigned long long>(builds));
        check(stored == 192000, "12a: 48000 against 192000 resolves to 192000 and is written back (" +
                                    std::to_string(stored) + ")");
        check(countNotices(r, "The device rate is now 192000 Hz (automatic); it was 48000 Hz") == 1,
              "12a: the rate-change notice comes once across a rebuild");
        check(countNotices(r, "the playback device runs at 48000 Hz at most, so the audio system "
                              "resamples it between 48000 Hz and 192000 Hz") == 1,
              "12a: the resampling notice names the playback device and both rates, once");
        check(builds == 2, "12a: one DSP build at the start and one for the rebuild, no loop (" +
                               std::to_string(builds) + ")");
        check(r.end.stats.sync_state >= SyncState::Locked && r.end.stats.frames_ok >= 20,
              "12a: the carrier runs at the resolved rate (" + counts(r.end.stats) + ")");
    }
    {
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            st.device_rate_automatic = true;
            st.modem.sample_rate = 48000;
            lists(ec, {44100, 48000, 96000}, {48000, 96000});
        }, 4.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "The device rate is now 96000 Hz (automatic)") == 1 &&
                  countNotices(r, "resamples") == 0 && r.notices.size() == 1,
              "12b: lists sharing 96000 and 48000 resolve to 96000, with no resampling notice");
    }
    {
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            st.device_rate_automatic = false;
            st.modem.sample_rate = 48000;
            lists(ec, {44100, 48000, 96000}, {48000, 96000});
        }, 4.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(r.notices.empty() && r.end.stats.sync_state >= SyncState::Locked,
              "12c: an explicit 48000 stays 48000 with no notice (" + counts(r.end.stats) + ")");
    }
    {
        uint32_t stored = 0;
        AppState* sp = nullptr;
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            sp = &st;
            st.device_rate_automatic = true;
            st.modem.sample_rate = 48000;
            lists(ec, {}, {});
        }, 3.0, {}, [&](AudioEngine&) {
            std::lock_guard<std::mutex> lk(sp->mtx);
            stored = sp->modem.sample_rate;
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "Neither the playback nor the capture device reports a sample rate") == 1 &&
                  r.notices.size() == 1 && r.end.stats.frames_tx == 0 && stored == 48000,
              "12d: two empty lists are refused once with the sentence, nothing is transmitted, "
              "the stored rate is untouched");
    }
}

// 12f. The automatic rule with the exclusive-mode lists. The lists stand for
// what the devices accept in exclusive mode (the engine's test seam carries
// them as caps, 12a to 12d use the same seam): a program rate both accept is
// chosen exclusive with nothing said about shared mode, and a pair that
// shares no program rate falls to the shared branch with its notice, given
// once across a rebuild.
void testAutomaticRateExclusive(QCoreApplication& app) {
    std::printf("\n=== 12f. The automatic rate: exclusive lists and the shared fallback ===\n");
    auto lists = [](AudioEngineConfig& ec, std::vector<uint32_t> pb, std::vector<uint32_t> cap) {
        ec.test_rate_lists     = true;
        ec.test_playback_rates = std::move(pb);
        ec.test_capture_rates  = std::move(cap);
        ec.loopback_channel.snr_db = 30.0;
    };
    const char* shared_text = "No sample rate the program runs at (48000 Hz and up) is accepted in "
                              "exclusive mode by both the playback device and the capture device";
    {
        // This machine's Realtek pair: the output takes 44100, 48000, 96000, and 192000, the
        // microphone 44100 and 48000. 44100 is not a program rate, so 48000 exclusive.
        uint32_t stored = 0;
        AppState* sp = nullptr;
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            sp = &st;
            st.device_rate_automatic = true;
            st.modem.sample_rate = 96000;
            lists(ec, {44100, 48000, 96000, 192000}, {44100, 48000});
        }, 3.0, {}, [&](AudioEngine&) {
            std::lock_guard<std::mutex> lk(sp->mtx);
            stored = sp->modem.sample_rate;
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(stored == 48000 && countNotices(r, "The device rate is now 48000 Hz (automatic)") == 1 &&
                  countNotices(r, "resamples") == 0 && countNotices(r, "shared mode") == 0 &&
                  r.notices.size() == 1,
              "12f: the Realtek lists resolve to 48000 exclusive, no resampling or shared notice (" +
                  std::to_string(stored) + ", " + std::to_string(r.notices.size()) + " notices)");
    }
    {
        // The cable pair: every program rate up to 192000 on both sides.
        uint32_t stored = 0;
        AppState* sp = nullptr;
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            sp = &st;
            st.device_rate_automatic = true;
            st.modem.sample_rate = 48000;
            lists(ec, {11025, 22050, 44100, 48000, 96000, 192000},
                  {11025, 22050, 44100, 48000, 96000, 192000});
        }, 3.0, {}, [&](AudioEngine&) {
            std::lock_guard<std::mutex> lk(sp->mtx);
            stored = sp->modem.sample_rate;
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(stored == 192000 && countNotices(r, "resamples") == 0 &&
                  countNotices(r, "shared mode") == 0 && r.notices.size() == 1,
              "12f: the cable lists resolve to 192000 exclusive, nothing resampled (" +
                  std::to_string(stored) + ")");
    }
    {
        // A pair that takes only 44100: no program rate at all, so shared mode at 48000 (the
        // audio system resamples both directions) with the shared notice, once across a rebuild.
        uint32_t stored = 0;
        uint64_t builds = 0;
        AppState* sp = nullptr;
        const std::vector<Step> steps = {
            {3.0, [](AudioEngine& e, AppState&) { e.onConfigChanged(); }},
        };
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            sp = &st;
            st.device_rate_automatic = true;
            st.modem.sample_rate = 96000;
            lists(ec, {44100}, {44100});
        }, 7.0, steps, [&](AudioEngine& e) {
            builds = e.dspBuildCount();
            std::lock_guard<std::mutex> lk(sp->mtx);
            stored = sp->modem.sample_rate;
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(stored == 48000 && builds == 2,
              "12f: the 44.1 kHz-only lists fall to 48000 shared (" + std::to_string(stored) + ", " +
                  std::to_string(builds) + " builds)");
        check(countNotices(r, shared_text) == 1,
              "12f: the shared-mode notice comes once across a rebuild (" +
                  std::to_string(countNotices(r, shared_text)) + ")");
        check(countNotices(r, "between 44100 Hz and 48000 Hz") == 1,
              "12f: the resampling sentence is inside that notice and not said again on its own (" +
                  std::to_string(countNotices(r, "between 44100 Hz and 48000 Hz")) + ")");
    }
}

// One run of the default carrier (a 48 kHz OFDM rate, QPSK 1/2, the default
// guard-based numerology) through the real passband loopback with the device
// rate `device_hz`; `wall_s` receives the wall-clock time of the whole run.
Run deviceRateRun(QCoreApplication& app, uint32_t device_hz, double seconds, double& wall_s) {
    const auto t0 = std::chrono::steady_clock::now();
    const Run r = runEngine(app, [device_hz](AppState& st, AudioEngineConfig& ec) {
        st.device_rate_automatic = false;
        st.modem.sample_rate = device_hz;
        st.ofdm.sample_rate  = 48000;
        // The same occupied band at every device rate: the automatic rule
        // depends on the device rate and would change the carrier otherwise.
        st.modem.signal_bw = autoSignalBandwidthHz(48000.0, st.modem.center_freq);
        ec.loopback_real_if = true;
        ec.loopback_channel.snr_db = 30.0;
    }, seconds, {});
    wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return r;
}

void testHighDeviceRate(QCoreApplication& app) {
    std::printf("\n=== 12e. A 48 kHz OFDM rate on a 192 and a 384 kHz device rate (software loopback) ===\n");
    const double seconds = 12.0;
    double w48 = 0.0, w192 = 0.0, w384 = 0.0;
    const Run r48  = deviceRateRun(app, 48000, seconds, w48);
    const Run r192 = deviceRateRun(app, 192000, seconds, w192);
    const Run r384 = deviceRateRun(app, 384000, seconds, w384);
    for (const auto& n : r192.notices) std::printf("    192 kHz notice: %s\n", n.c_str());
    for (const auto& n : r384.notices) std::printf("    384 kHz notice: %s\n", n.c_str());
    std::printf("  48 kHz: %s, EVM %.1f dB, wall %.2f s for %.0f s simulated (%.2f x)\n",
                counts(r48.end.stats).c_str(), evmDb(r48.end.stats.evm_percent), w48, seconds, w48 / seconds);
    std::printf("  192 kHz: %s, EVM %.1f dB, wall %.2f s (%.2f x)\n",
                counts(r192.end.stats).c_str(), evmDb(r192.end.stats.evm_percent), w192, w192 / seconds);
    std::printf("  384 kHz: %s, EVM %.1f dB, wall %.2f s (%.2f x)\n",
                counts(r384.end.stats).c_str(), evmDb(r384.end.stats.evm_percent), w384, w384 / seconds);
    const double ok48 = static_cast<double>(r48.end.stats.frames_ok);
    check(r48.end.stats.sync_state >= SyncState::Locked && r48.end.stats.frames_ok >= 20,
          "the 48 kHz reference run locks (" + counts(r48.end.stats) + ")");
    auto gate = [&](const char* what, const Run& r) {
        const ModemStats& s = r.end.stats;
        const double share = ok48 > 0.0 ? static_cast<double>(s.frames_ok) / ok48 : 0.0;
        char m[260];
        std::snprintf(m, sizeof(m), "%s: locked, no bad frame, frames_ok %llu is %.2f of the 48 kHz run's %.0f (at least 0.9)",
                      what, static_cast<unsigned long long>(s.frames_ok), share, ok48);
        check(r.notices.empty() && s.sync_state >= SyncState::Locked && s.frames_bad == 0 &&
                  share >= 0.9, m);
    };
    gate("192 kHz device, decimation 4", r192);
    // GATE MOVE (the one existing gate that moves): old, a 384 kHz device that
    // came with one notice and no transmission also passed (refused once,
    // nothing transmitted); new, 384 kHz is gated exactly like 192 kHz (no
    // notice, locked, no bad frame, at least 0.9 of the 48 kHz run). Reason:
    // 384 kHz ran with no notice before this pass, so a refusal is a
    // regression and the tolerated-refusal branch hid it.
    gate("384 kHz device, decimation 8", r384);
}

// ---- Routing layer: cases 14a to 14f ---------------------------------------

std::vector<float> readFloats(const std::string& path) {
    std::vector<float> v;
    if (std::FILE* f = std::fopen(path.c_str(), "rb")) {
        std::vector<float> b(4096);
        size_t n;
        while ((n = std::fread(b.data(), sizeof(float), b.size(), f)) > 0)
            v.insert(v.end(), b.begin(), b.begin() + static_cast<std::ptrdiff_t>(n));
        std::fclose(f);
    }
    return v;
}

bool writeFloats(const std::string& path, const std::vector<float>& v) {
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    const bool ok = std::fwrite(v.data(), sizeof(float), v.size(), f) == v.size();
    std::fclose(f);
    return ok;
}

// Root mean square over the samples that are not exactly zero (the idle time
// of a tap file is exact silence).
double rmsNonZero(const std::vector<float>& x) {
    double s = 0.0;
    size_t n = 0;
    for (float v : x)
        if (v != 0.f) { s += static_cast<double>(v) * v; ++n; }
    return n ? std::sqrt(s / static_cast<double>(n)) : 0.0;
}

// Power of the Hann-windowed DFT bin at `f_hz` over x[from, from + n).
double binPower(const std::vector<float>& x, size_t from, size_t n, double f_hz, double fs) {
    const double pi = 3.14159265358979323846;
    double re = 0.0, im = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double w = 0.5 - 0.5 * std::cos(2.0 * pi * static_cast<double>(i) /
                                              static_cast<double>(n - 1));
        const double a = 2.0 * pi * f_hz * static_cast<double>(i) / fs;
        re += w * x[from + i] * std::cos(a);
        im -= w * x[from + i] * std::sin(a);
    }
    return (re * re + im * im) / (static_cast<double>(n) * static_cast<double>(n));
}

ChannelRoute realRoute(uint16_t ch) {
    ChannelRoute r;
    r.kind = RouteKind::Real;
    r.ch   = ch;
    return r;
}

ChannelRoute iqRoute(uint16_t i, uint16_t q) {
    ChannelRoute r;
    r.kind = RouteKind::IQ;
    r.ch   = i;
    r.ch_q = q;
    return r;
}

void routingCounts(AppState& st, uint16_t cap, uint16_t pb) {
    st.routing.capture_channels  = cap;
    st.routing.playback_channels = pb;
}

// 14a. The PHASE3_PLAN gate: a pass-through copies a capture channel to a
// playback channel bit for bit, carriers off.
void testPassThroughExact(QCoreApplication& app) {
    std::printf("\n=== 14a. Pass-through bit exact, carriers off ===\n");
    const std::string src = outDir() + "/engine_pass_src_14a.f32";
    const std::string tap = outDir() + "/engine_pass_tap_14a.f32";
    std::remove(tap.c_str());
    const size_t frames = 5 * 48000;
    const size_t delay  = 480;
    std::vector<float> in(frames * 2, 0.f);
    {
        std::mt19937 rng(14);
        std::uniform_real_distribution<float> u(-1.f, 1.f);
        for (size_t i = 0; i < frames; ++i) {
            float v;
            switch (i % 7) {
            case 0:  v = -0.0f; break;
            case 1:  v = std::numeric_limits<float>::denorm_min() *
                         static_cast<float>(1 + rng() % 1000); break;
            case 2:  v = 3.5f * u(rng); break;   // beyond full scale
            default: v = u(rng); break;
            }
            in[2 * i] = v;
        }
    }
    check(writeFloats(src, in), "the interleaved source file was written");
    PassThroughStats ps;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        defaultSeamSetup(st);
        routingCounts(st, 2, 2);
        PassThroughEntry e;
        e.capture_ch = 0; e.playback_ch = 0; e.delay_samples = static_cast<uint32_t>(delay);
        st.routing.pass_through.push_back(e);
        st.carrier1_tx_route = realRoute(1);
        st.carrier1_rx_route = realRoute(1);
        ec.rx_passband_source_path = src;
        ec.tx_passband_tap_path = tap;
    }, 6.0, {}, [&](AudioEngine& e) {
        if (e.router()) ps = e.router()->passThroughStats(0);
    }, false);
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const std::vector<float> out = readFloats(tap);
    const size_t out_frames = out.size() / 2;
    std::printf("  source %zu frames, tap %zu frames, pass-through underrun %llu, dropped %llu, fill %zu\n",
                frames, out_frames, static_cast<unsigned long long>(ps.underrun_samples),
                static_cast<unsigned long long>(ps.dropped_samples), ps.fill);
    check(out.size() % 2 == 0 && out_frames == frames,
          "the tap holds every captured frame, two channels each (" +
              std::to_string(out_frames) + " of " + std::to_string(frames) + ")");
    bool exact = out_frames > delay;
    bool lead_zero = true;
    bool ch1_zero = true;
    for (size_t i = 0; i < out_frames && exact; ++i) {
        uint32_t a, b;
        const float o = out[2 * i];
        if (i < delay) {
            std::memcpy(&a, &o, 4);
            lead_zero = lead_zero && (a == 0u);
        } else {
            std::memcpy(&a, &o, 4);
            std::memcpy(&b, &in[2 * (i - delay)], 4);
            if (a != b) { exact = false; break; }
        }
    }
    for (size_t i = 0; i < out_frames; ++i) {
        uint32_t b;
        std::memcpy(&b, &out[2 * i + 1], 4);
        ch1_zero = ch1_zero && (b == 0u);
    }
    check(exact, "channel 0 of the tap equals the source delayed by 480, bit for bit, "
                 "after the first 480");
    check(lead_zero, "the first 480 frames of channel 0 are +0.0");
    check(ch1_zero, "channel 1 of the tap is +0.0 throughout");
    check(ps.underrun_samples == 0 && ps.dropped_samples == 0,
          "no pass-through underrun and no drop");
    check(r.end.stats.frames_tx == 0, "no frame was transmitted (carriers off)");
    check(countNotices(r, "together reach") == 0,
          "values beyond full scale on a pass-through are not reported as carrier clipping");
}

// 14b. A pass-through with a carrier on the same channel: the carrier is added
// to the composite, the composite is not touched.
void testPassThroughWithCarrier(QCoreApplication& app) {
    std::printf("\n=== 14b. Pass-through with a carrier on the same channel ===\n");
    const double fs = 192000.0;
    const size_t delay = 480;
    const size_t secs = 8;
    const std::string lone = outDir() + "/engine_pass_lone_14b.f32";
    const std::string comp = outDir() + "/engine_pass_comp_14b.f32";
    const std::string tap1 = outDir() + "/engine_pass_tap_14b.f32";
    std::remove(lone.c_str());
    std::remove(tap1.c_str());
    auto carrier = [](AppState& st) {
        defaultSeamSetup(st);
        st.device_rate_automatic = false;
        st.modem.sample_rate = 192000;
        st.modem.center_freq = 67000.f;
        st.modem.signal_bw   = 5000.f;
        st.ofdm.sample_rate  = 48000;
        st.ofdm.target_bw_hz = 5000.f;
        st.ofdm.fft_size     = 256;
        st.ofdm.cyclic_prefix = CyclicPrefix::CP_1_4;
        setModcod(st, Modulation::QAM64, FECRate::Rate_3_4);
        st.tx_gain_db = -26.f;
    };
    // The carrier alone, to know its level.
    (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        carrier(st);
        ec.tx_passband_tap_path = lone;
    }, 4.0, {});
    const double carrier_rms = rmsNonZero(readFloats(lone));
    check(carrier_rms > 0.0, "the lone carrier made a passband (rms " +
                                 std::to_string(carrier_rms) + ")");
    // The composite (mono, pilot, and stereo), scaled to 20 dB above the carrier.
    LoopbackChannelConfig lc;
    lc.sample_rate_hz = fs;
    lc.composite.mono_level   = 0.05;
    lc.composite.pilot_level  = 0.05;
    lc.composite.stereo_level = 0.05;
    LoopbackChannel gen(lc);
    std::vector<float> composite, block;
    const std::vector<float> zeros(static_cast<size_t>(fs), 0.f);
    for (size_t s = 0; s < secs; ++s) {
        gen.process(zeros.data(), zeros.size(), block);
        composite.insert(composite.end(), block.begin(), block.end());
    }
    const double comp_rms = rmsNonZero(composite);
    const float scale = static_cast<float>(carrier_rms * 10.0 / std::max(comp_rms, 1e-12));
    for (float& v : composite) v *= scale;
    check(writeFloats(comp, composite), "the composite source file was written");
    std::printf("  carrier rms %.5f, composite rms %.5f (20 dB above)\n", carrier_rms,
                rmsNonZero(composite));

    // Run 1: composite on capture 0, pass-through 0 -> 0, the carrier on 0 too.
    const Run r1 = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        carrier(st);
        routingCounts(st, 1, 1);
        // This case measures the pass-through; the check before key-up holds the
        // carrier back for its 2 s average, which 13b covers.
        st.calibration.spectrum_check = false;
        PassThroughEntry e;
        e.capture_ch = 0; e.playback_ch = 0; e.delay_samples = static_cast<uint32_t>(delay);
        st.routing.pass_through.push_back(e);
        ec.rx_passband_source_path = comp;
        ec.tx_passband_tap_path = tap1;
    }, static_cast<double>(secs), {});
    for (const auto& n : r1.notices) std::printf("    run 1 notice: %s\n", n.c_str());
    const std::vector<float> tap = readFloats(tap1);
    std::printf("  run 1: tap %zu samples, composite %zu, %s\n", tap.size(), composite.size(),
                counts(r1.end.stats).c_str());
    check(tap.size() >= composite.size() - 4 * 19200 && tap.size() <= composite.size(),
          "the tap is as long as the source (to within the last ticks)");

    // The tap minus the delayed source is the carrier alone.
    const size_t n = std::min(tap.size(), composite.size() + delay) - delay;
    std::vector<float> diff(n);
    for (size_t i = 0; i < n; ++i) diff[i] = tap[i + delay] - composite[i];
    const size_t from = static_cast<size_t>(fs);   // one second in
    const size_t len  = std::min<size_t>(n - from, static_cast<size_t>(fs) * 4);
    const double s_pilot = binPower(composite, from, len, 19000.0, fs);
    const double d_pilot = binPower(diff, from, len, 19000.0, fs);
    double d_car = 0.0;
    for (double f : {65000.0, 66000.0, 67000.0, 68000.0, 69000.0})
        d_car += binPower(diff, from, len, f, fs) / 5.0;
    char m[300];
    std::snprintf(m, sizeof(m),
                  "pilot bin of (tap - source) is %.1f dB below the source's (at least 60); "
                  "carrier band is %.1f dB above that pilot bin (at least 40)",
                  10.0 * std::log10(s_pilot / std::max(d_pilot, 1e-30)),
                  10.0 * std::log10(d_car / std::max(d_pilot, 1e-30)));
    check(d_pilot <= s_pilot * 1e-6 && d_car >= d_pilot * 1e4, m);
    check(countNotices(r1, "together reach") == 0, "run 1 stays below full scale");

    // Run 2: the tap as the only source, rx real(0), carriers off.
    const Run r2 = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        carrier(st);
        routingCounts(st, 1, 1);
        ec.rx_passband_source_path = tap1;
    }, static_cast<double>(secs) + 1.0, {}, nullptr, false);
    for (const auto& nn : r2.notices) std::printf("    run 2 notice: %s\n", nn.c_str());
    std::printf("  run 2: %s, EVM %.1f dB\n", counts(r2.end.stats).c_str(),
                evmDb(r2.end.stats.evm_percent));
    check(r2.end.stats.sync_state >= SyncState::Locked && r2.end.stats.frames_bad == 0 &&
              r2.end.stats.frames_ok >= 40,
          "run 2 locks on the carrier under a composite 20 dB above it: no bad frame, "
          "at least 40 ok (" + counts(r2.end.stats) + ")");
}

// 14c. FE-04: a second capture channel with noise does not reach a carrier
// that listens to the first.
void testCaptureChannelsIndependent(QCoreApplication& app) {
    std::printf("\n=== 14c. Capture channels are not averaged (FE-04) ===\n");
    const std::string lone = outDir() + "/engine_cap_lone_14c.f32";
    const std::string quiet = outDir() + "/engine_cap_quiet_14c.f32";
    const std::string noisy = outDir() + "/engine_cap_noisy_14c.f32";
    std::remove(lone.c_str());
    (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        defaultSeamSetup(st);
        ec.tx_passband_tap_path = lone;
    }, 7.0, {});
    const std::vector<float> car = readFloats(lone);
    const double rms = rmsNonZero(car);
    check(!car.empty() && rms > 0.0, "the carrier source was made");
    std::vector<float> a(car.size() * 2, 0.f), b(car.size() * 2, 0.f);
    std::mt19937 rng(144);
    std::normal_distribution<float> g(0.f, static_cast<float>(rms));
    for (size_t i = 0; i < car.size(); ++i) {
        a[2 * i] = car[i];
        b[2 * i] = car[i];
        b[2 * i + 1] = g(rng);   // independent noise of the carrier's power
    }
    check(writeFloats(quiet, a) && writeFloats(noisy, b), "the two-channel sources were written");
    auto run = [&](const std::string& path) {
        return runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            defaultSeamSetup(st);
            routingCounts(st, 2, 2);
            ec.rx_passband_source_path = path;
        }, 8.0, {}, nullptr, false);
    };
    const Run rq = run(quiet);
    const Run rn = run(noisy);
    const double eq = evmDb(rq.end.stats.evm_percent), en = evmDb(rn.end.stats.evm_percent);
    std::printf("  channel 1 silent: %s, EVM %.2f dB\n", counts(rq.end.stats).c_str(), eq);
    std::printf("  channel 1 noise : %s, EVM %.2f dB\n", counts(rn.end.stats).c_str(), en);
    check(rq.end.stats.frames_ok >= 40 && rq.end.stats.frames_bad == 0,
          "the reference run decodes (" + counts(rq.end.stats) + ")");
    char m[200];
    std::snprintf(m, sizeof(m), "EVM with noise on channel 1 is %.2f dB, within 0.3 dB of %.2f dB",
                  en, eq);
    check(std::fabs(en - eq) <= 0.3 && rn.end.stats.frames_bad == 0, m);
}

// A carrier plan on an I/Q pair: one segment, -3 to 3 kHz around the tuned 0.
void iqPlanSetup(AppState& st) {
    defaultSeamSetup(st);
    st.device_rate_automatic = false;
    st.modem.sample_rate = 48000;
    CarrierSpec s;
    s.segments.push_back({-3000.0, 3000.0});
    s.subcarrier_spacing_hz = 93.75;
    s.cp_duration_s = 0.0025;
    s.route = CarrierRoute::IQPair;
    const CarrierPlan p = derivePlan(st.modem.sample_rate, s);
    check(p.ok, "the I/Q plan derives (" + p.refusal + ")");
    gw::detail::applyPlanNumerology(st.ofdm, p.ofdm);
    st.modem.center_freq = static_cast<float>(p.center_hz);
    st.modem.signal_bw   = 0.f;
    st.plan1 = s;
    st.carrier1_tx_route = iqRoute(0, 1);
    st.carrier1_rx_route = iqRoute(0, 1);
    routingCounts(st, 2, 2);
    setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
}

// 14d. The I/Q route: the pair carries I and Q, and only as a pair.
void testIqRoute(QCoreApplication& app) {
    std::printf("\n=== 14d. I/Q route through a software loopback ===\n");
    auto run = [&](const std::vector<int>& patch) {
        return runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            iqPlanSetup(st);
            ec.loopback_channel.snr_db = 30.0;
            ec.loopback_patch = patch;
        }, 10.0, {});
    };
    const Run r = run({});
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    std::printf("  identity: %s, SNR %.1f dB, EVM %.1f dB\n", counts(r.end.stats).c_str(),
                static_cast<double>(r.end.stats.snr_db), evmDb(r.end.stats.evm_percent));
    check(r.end.stats.sync_state >= SyncState::Locked && r.end.stats.frames_bad == 0 &&
              r.end.stats.frames_ok >= 20,
          "the I/Q carrier locks through I and Q: no bad frame, at least 20 ok (" +
              counts(r.end.stats) + ")");
    const Run sw = run({1, 0});
    for (const auto& n : sw.notices) std::printf("    swapped notice: %s\n", n.c_str());
    std::printf("  I and Q exchanged: %s\n", counts(sw.end.stats).c_str());
    check(sw.end.stats.frames_tx > 0 && sw.end.stats.frames_ok == 0,
          "with I and Q exchanged (the conjugate spectrum) nothing decodes (" +
              counts(sw.end.stats) + ")");
}

// 14e. Two carriers on one playback channel at +12 dB: reported, not limited.
void testFullScale(QCoreApplication& app) {
    std::printf("\n=== 14e. Full scale: reported once, never limited (+30 dB) ===\n");
    const std::string tap = outDir() + "/engine_full_tap_14e.f32";
    std::remove(tap.c_str());
    float peak_status = -200.f;
    std::vector<Step> steps;
    for (int i = 300; i <= 800; i += 10)
        steps.push_back({0.01 * i, [&peak_status](AudioEngine&, AppState& st) {
                             const Snapshot s = snapshot(st);
                             if (!s.status.playback_peak_dbfs.empty())
                                 peak_status = std::max(peak_status, s.status.playback_peak_dbfs[0]);
                         }});
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        routingCounts(st, 2, 2);
        st.carrier1_tx_route = realRoute(0);
        st.carrier2.tx_route = realRoute(0);
        st.carrier1_rx_route = realRoute(0);
        st.carrier2.rx_route = realRoute(0);
        // 0 dBFS is reached at about +25 dB with this pair (measured: a peak
        // of -13.4 dBFS at +12 dB), so +30 dB runs well above it.
        st.tx_gain_db = 30.f;
        ec.tx_passband_tap_path = tap;
    }, 8.0, steps);
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const std::vector<float> out = readFloats(tap);
    float top = 0.f, other = 0.f;
    for (size_t i = 0; i + 1 < out.size(); i += 2) {
        top   = std::max(top, std::fabs(out[i]));
        other = std::max(other, std::fabs(out[i + 1]));
    }
    std::printf("  tap channel 0 peak %.3f, channel 1 peak %.3f, status peak %.2f dBFS\n",
                static_cast<double>(top), static_cast<double>(other),
                static_cast<double>(peak_status));
    check(countNotices(r, "together reach") == 1,
          "exactly one 'together reach' notice (" +
              std::to_string(countNotices(r, "together reach")) + ")");
    check(top > 1.0f, "the tap holds values above 1.0: the engine does not limit");
    check(other == 0.f, "playback channel 1, which nothing is routed to, is silent");
    check(peak_status > 0.f, "the status reports a playback peak above 0 dBFS on channel 0");
}

// 14f. The device as before: channel counts 0 and 0.
void testLegacyDevice(QCoreApplication& app) {
    std::printf("\n=== 14f. Channel counts 0 and 0: the 9a run, through a 1 by 1 router ===\n");
    uint16_t cap = 0, pb = 0;
    size_t carriers = 0, passes = 99;
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        ec.loopback_channel.snr_db = 30.0;
    }, 12.0, {}, [&](AudioEngine& e) {
        if (!e.router()) return;
        cap = e.router()->config().capture_channels;
        pb  = e.router()->config().playback_channels;
        carriers = e.router()->config().carriers.size();
        passes = e.router()->config().pass_through.size();
    });
    const ModemStats& s1 = r.end.stats;
    const CarrierReadout& c2 = r.end.status.carrier2;
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    std::printf("  carrier 1: %s; carrier 2: %s; router %u by %u, %zu carriers, %zu pass-through\n",
                counts(s1).c_str(), counts(c2.stats).c_str(), static_cast<unsigned>(cap),
                static_cast<unsigned>(pb), carriers, passes);
    check(cap == 1 && pb == 1 && passes == 0, "the router was built 1 by 1 with no pass-through");
    check(s1.sync_state >= SyncState::Locked && s1.frames_bad == 0 && s1.frames_ok >= 40,
          "carrier 1 locked, no bad frame, at least 40 ok (" + counts(s1) + ")");
    check(c2.running && c2.stats.sync_state >= SyncState::Locked &&
              c2.stats.frames_bad == 0 && c2.stats.frames_ok >= 50,
          "carrier 2 running, locked, no bad frame, at least 50 ok (" + counts(c2.stats) + ")");
    check(r.notices.empty(), "no notice");
}

// ---- 13. Calibration, burst start, and wide offset through the engine ----

// A composite at 192 kHz: mono, pilot, and stereo from the stage A generator,
// scaled so the pilot's peak amplitude is `pilot_amp` (read back with a
// Hann-window bin, an estimate independent of the engine's detector), plus white
// noise of standard deviation `sigma` (the floor the spectrum check needs) and
// optionally a sine at `tone_hz` of amplitude `tone_amp` for the first
// `tone_until` samples.
std::vector<float> calComposite(size_t secs, double pilot_amp, double sigma, double tone_amp,
                                double tone_hz, size_t tone_until, unsigned seed) {
    const double fs = 192000.0;
    const double pi = 3.14159265358979323846;
    LoopbackChannelConfig lc;
    lc.sample_rate_hz = fs;
    lc.composite.mono_level   = 0.04;
    lc.composite.pilot_level  = 0.09;
    lc.composite.stereo_level = 0.04;
    LoopbackChannel gen(lc);
    std::vector<float> composite, block;
    const std::vector<float> zeros(static_cast<size_t>(fs), 0.f);
    for (size_t s = 0; s < secs; ++s) {
        gen.process(zeros.data(), zeros.size(), block);
        composite.insert(composite.end(), block.begin(), block.end());
    }
    const size_t from = static_cast<size_t>(fs);
    const size_t len  = std::min<size_t>(composite.size() - from, static_cast<size_t>(fs) * 4);
    const double est  = 4.0 * std::sqrt(binPower(composite, from, len, 19000.0, fs));
    const float scale = static_cast<float>(pilot_amp / std::max(est, 1e-12));
    std::mt19937 rng(seed);
    std::normal_distribution<float> nd(0.f, static_cast<float>(sigma));
    for (size_t i = 0; i < composite.size(); ++i) {
        composite[i] = composite[i] * scale + nd(rng);
        if (i < tone_until)
            composite[i] += static_cast<float>(
                tone_amp * std::sin(2.0 * pi * tone_hz * static_cast<double>(i) / fs));
    }
    return composite;
}

double peakDb(double peak, double ref) { return 20.0 * std::log10(std::max(peak, 1e-30) / ref); }

// The carrier of 14b (67 kHz, 5 kHz wide, 64-QAM 3/4 on a 48 kHz OFDM clock) on
// a 192 kHz device with one channel each way, set from its injection.
void calCarrier(AppState& st, double injection_percent) {
    defaultSeamSetup(st);
    st.device_rate_automatic = false;
    st.modem.sample_rate = 192000;
    st.modem.center_freq = 67000.f;
    st.modem.signal_bw   = 5000.f;
    st.ofdm.sample_rate  = 48000;
    st.ofdm.target_bw_hz = 5000.f;
    st.ofdm.fft_size     = 256;
    st.ofdm.cyclic_prefix = CyclicPrefix::CP_1_4;
    setModcod(st, Modulation::QAM64, FECRate::Rate_3_4);
    routingCounts(st, 1, 1);
    st.carrier1_injection_percent = injection_percent;
}

// The tap minus the delayed source is what the carrier added. Peak (the 1e-4
// exceedance level) of it from sample `from` on.
std::vector<float> tapMinusSource(const std::vector<float>& tap, const std::vector<float>& src,
                                  size_t delay) {
    const size_t n = std::min(tap.size(), src.size() + delay) - delay;
    std::vector<float> d(n);
    for (size_t i = 0; i < n; ++i) d[i] = tap[i + delay] - src[i];
    return d;
}

double peakFrom(const std::vector<float>& x, size_t from) {
    std::string why;
    const double p = measuredPeak(x.data() + from, x.size() - from, 1e-4, why);
    if (p <= 0.0) std::printf("    peak measurement: %s\n", why.c_str());
    return p;
}

// 13a. A pilot of amplitude 0.09 at 9 % fixes 0.01 per percent; a carrier set to
// 10 % peaks at 0.1 in the tap. Peak reduction runs (7 dB).
void testCalibrationPilot(QCoreApplication& app) {
    std::printf("\n=== 13a. Pilot reference and injection ===\n");
    const double fs = 192000.0;
    const size_t delay = 480, secs = 12;
    const std::string src = outDir() + "/engine_cal_src_13a.f32";
    const std::string tap = outDir() + "/engine_cal_tap_13a.f32";
    std::remove(tap.c_str());
    const std::vector<float> comp = calComposite(secs, 0.09, 3e-4, 0.0, 0.0, 0, 13);
    check(writeFloats(src, comp), "the composite source file was written");
    auto setup = [&](AppState& st, AudioEngineConfig& ec, const std::string& source,
                     const std::string& tap_path) {
        calCarrier(st, 10.0);
        st.tx_gain_db = -26.f;   // the injection replaces it
        st.calibration.pilot_injection_percent = 9.0;
        PassThroughEntry e;
        e.capture_ch = 0; e.playback_ch = 0; e.delay_samples = static_cast<uint32_t>(delay);
        st.routing.pass_through.push_back(e);
        ec.papr.enabled = true;
        ec.papr.target_papr_db = 7.0f;
        ec.rx_passband_source_path = source;
        ec.tx_passband_tap_path = tap_path;
    };
    const Run r1 = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        setup(st, ec, src, tap);
    }, static_cast<double>(secs), {});
    for (const auto& n : r1.notices) std::printf("    notice: %s\n", n.c_str());
    const CalibrationReadout& cal = r1.end.status.calibration;
    std::printf("  pilot present %d, %.3f dBFS peak, %.4f Hz, SNR %.1f dB, fs/percent %.6f, %s\n",
                cal.pilot_present ? 1 : 0, cal.pilot_amplitude_dbfs_peak, cal.pilot_hz,
                cal.pilot_snr_db, cal.fs_per_percent, counts(r1.end.stats).c_str());
    check(cal.pilot_present && std::fabs(cal.fs_per_percent / 0.01 - 1.0) <= 0.012,
          "fs per percent is within 1.2 % of 0.01 (" + std::to_string(cal.fs_per_percent) + ")");
    const std::vector<float> t = readFloats(tap);
    const std::vector<float> d = tapMinusSource(t, comp, delay);
    const double peak = d.size() > static_cast<size_t>(6 * fs) ? peakFrom(d, static_cast<size_t>(5 * fs)) : 0.0;
    char m[200];
    std::snprintf(m, sizeof(m), "the carrier's peak in the tap is %.5f, %.2f dB from 0.1 (gate 0.5 dB)",
                  peak, peakDb(peak, 0.1));
    check(peak > 0.0 && std::fabs(peakDb(peak, 0.1)) <= 0.5, m);
    check(r1.end.stats.frames_tx >= 40, "the carrier transmitted (" + counts(r1.end.stats) + ")");
    check(countNotices(r1, "no reference yet") == 0, "no 'no reference' notice");
    const Run r2 = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        calCarrier(st, 0.0);
        st.tx_gain_db = -26.f;
        // The reserved tones of the peak reducer are part of the allocation the
        // receiver reads.
        ec.papr.enabled = true;
        ec.papr.target_papr_db = 7.0f;
        ec.rx_passband_source_path = tap;
    }, static_cast<double>(secs) + 1.0, {}, nullptr, false);
    std::printf("  run 2: %s, EVM %.1f dB\n", counts(r2.end.stats).c_str(),
                evmDb(r2.end.stats.evm_percent));
    check(r2.end.stats.sync_state >= SyncState::Locked && r2.end.stats.frames_bad == 0 &&
              r2.end.stats.frames_ok >= 30,
          "run 2 decodes the tap: no bad frame, at least 30 ok (" + counts(r2.end.stats) + ")");
}

// 13b. A signal on the carrier's segment refuses the key-up; the pass-through
// stays exact; after the signal is gone the next key-up is checked again and
// goes out.
void testCalibrationSpectrum(QCoreApplication& app) {
    std::printf("\n=== 13b. Spectrum check before key-up ===\n");
    const double fs = 192000.0;
    const size_t delay = 480, secs = 16, tone_secs = 6;
    const std::string src = outDir() + "/engine_cal_src_13b.f32";
    const std::string tap = outDir() + "/engine_cal_tap_13b.f32";
    std::remove(tap.c_str());
    const std::vector<float> comp = calComposite(
        secs, 0.09, 3e-4, 0.001, 67000.0, static_cast<size_t>(tone_secs * fs), 14);
    check(writeFloats(src, comp), "the composite source file was written");
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        calCarrier(st, 10.0);
        st.calibration.pilot_injection_percent = 9.0;
        PassThroughEntry e;
        e.capture_ch = 0; e.playback_ch = 0; e.delay_samples = static_cast<uint32_t>(delay);
        st.routing.pass_through.push_back(e);
        ec.rx_passband_source_path = src;
        ec.tx_passband_tap_path = tap;
    }, static_cast<double>(secs),
    {   // key off while the tone is still in the source, key on after it ended
        {5.5, [](AudioEngine&, AppState& st) { st.tx_enabled = false; }},
        {8.0, [](AudioEngine&, AppState& st) { st.tx_enabled = true; }},
    });
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    check(countNotices(r, "is not keyed: segment") == 1,
          "exactly one 'is not keyed: segment' notice (" +
              std::to_string(countNotices(r, "is not keyed: segment")) + ")");
    check(r.before_step.size() == 2 && r.before_step[0].stats.frames_tx == 0,
          "no frame was transmitted while the segment was occupied");
    const std::vector<float> t = readFloats(tap);
    // Until the second key-up (8 s) the tap is the delayed source and nothing else.
    const size_t upto = static_cast<size_t>(8.0 * fs);
    bool exact = t.size() > upto;
    for (size_t i = delay; i < upto && exact; ++i) {
        uint32_t a, b;
        std::memcpy(&a, &t[i], 4);
        std::memcpy(&b, &comp[i - delay], 4);
        if (a != b) { exact = false; std::printf("    first difference at %zu\n", i); }
    }
    check(exact, "the pass-through is bit exact up to the second key-up, whatever the carrier did");
    check(r.end.stats.frames_tx >= 20,
          "after the signal ended the next key-up was checked and went out (" +
              counts(r.end.stats) + ")");
    const Run r2 = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        calCarrier(st, 0.0);
        ec.rx_passband_source_path = tap;
    }, static_cast<double>(secs) + 1.0, {}, nullptr, false);
    std::printf("  decode of the tap: %s\n", counts(r2.end.stats).c_str());
    check(r2.end.stats.sync_state >= SyncState::Locked && r2.end.stats.frames_bad == 0 &&
              r2.end.stats.frames_ok >= 15,
          "the tap decodes: no bad frame, at least 15 ok (" + counts(r2.end.stats) + ")");
}

// 13c. Direct mode: the calibration tone sounds at the carrier's center at its
// stated peak; it is refused while keyed; the monitor reading makes the
// carrier at the same percent peak where the tone did.
void testCalibrationTone(QCoreApplication& app) {
    std::printf("\n=== 13c. Calibration tone ===\n");
    const double fs = 192000.0;
    const std::string tap = outDir() + "/engine_cal_tap_13c.f32";
    std::remove(tap.c_str());
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        calCarrier(st, 10.0);
        st.tx_gain_db = -26.f;
        ec.tx_passband_tap_path = tap;
    }, 12.0,
    {
        {0.5, [](AudioEngine& e, AppState&) { e.startCalibrationTone(0); }},
        {2.0, [](AudioEngine& e, AppState&) { e.setMonitorInjection(10.0); }},
        {3.0, [](AudioEngine& e, AppState&) { e.stopCalibrationTone(); }},
        {4.0, [](AudioEngine&, AppState& st) { st.tx_enabled = true; }},
        {4.2, [](AudioEngine& e, AppState&) { e.startCalibrationTone(0); }},
    }, nullptr, false);
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const std::vector<float> t = readFloats(tap);
    check(t.size() > static_cast<size_t>(10 * fs) - 20000, "the tap holds the tone and the carrier");
    double tone_peak = 0.0;
    for (size_t i = static_cast<size_t>(0.1 * fs); i < static_cast<size_t>(2.4 * fs) && i < t.size(); ++i)
        tone_peak = std::max(tone_peak, static_cast<double>(std::fabs(t[i])));
    char m[200];
    std::snprintf(m, sizeof(m), "the tone's peak is %.8f, relative error %.2e from 0.1 (gate 1e-5)",
                  tone_peak, std::fabs(tone_peak / 0.1 - 1.0));
    check(std::fabs(tone_peak / 0.1 - 1.0) <= 1e-5, m);
    const size_t from = static_cast<size_t>(0.5 * fs), len = static_cast<size_t>(1.0 * fs);
    const double p_c = binPower(t, from, len, 67000.0, fs);
    const double p_lo = binPower(t, from, len, 66000.0, fs);
    const double p_hi = binPower(t, from, len, 68000.0, fs);
    std::snprintf(m, sizeof(m), "the tone is at 67000 Hz: %.1f dB over 66000 and %.1f dB over 68000 (gate 60)",
                  10.0 * std::log10(p_c / std::max(p_lo, 1e-30)),
                  10.0 * std::log10(p_c / std::max(p_hi, 1e-30)));
    check(p_c >= p_lo * 1e6 && p_c >= p_hi * 1e6, m);
    check(countNotices(r, "refused while the transmitter is keyed") == 1,
          "a tone requested while keyed is refused with one notice");
    // The carrier at 10 %: its peak after the tone, from the first nonzero sample on.
    size_t first = static_cast<size_t>(3.2 * fs);
    while (first < t.size() && t[first] == 0.f) ++first;
    double car = 0.0;
    if (first + static_cast<size_t>(1.0 * fs) < t.size())
        car = peakFrom(t, first + static_cast<size_t>(0.5 * fs));
    std::snprintf(m, sizeof(m), "the carrier at 10 %% peaks at %.5f, %.2f dB from the tone's %.5f (gate 0.5 dB)",
                  car, peakDb(car, tone_peak), tone_peak);
    check(car > 0.0 && std::fabs(peakDb(car, tone_peak)) <= 0.5, m);
    check(r.end.stats.frames_tx >= 20, "the carrier transmitted (" + counts(r.end.stats) + ")");
}

void testCalibration(QCoreApplication& app) {
    testCalibrationPilot(app);
    testCalibrationSpectrum(app);
    testCalibrationTone(app);
}

// ---------------------------------------------------------------------------
// Case 13d and 13e (burst start and the wide offset), and the squelch-off
// measurement. A key cycle is key-off for `off` seconds then key-on for `on`.
// ---------------------------------------------------------------------------

struct BurstPt {
    double t = 0.0;
    unsigned long long ok[2] = {0, 0}, bad[2] = {0, 0}, tx[2] = {0, 0};
    float agc = 0.f;
};

BurstPt grabPt(AppState& st, double t) {
    const Snapshot s = snapshot(st);
    BurstPt p;
    p.t = t;
    p.ok[0]  = s.stats.frames_ok;  p.bad[0] = s.stats.frames_bad;  p.tx[0] = s.stats.frames_tx;
    p.ok[1]  = s.status.carrier2.stats.frames_ok;
    p.bad[1] = s.status.carrier2.stats.frames_bad;
    p.tx[1]  = s.status.carrier2.stats.frames_tx;
    std::lock_guard<std::mutex> lk(st.mtx);
    p.agc = st.agc_gain_db;
    return p;
}

struct BurstRun {
    Run run;
    int cycles = 0;
    double on_s = 0.0, off_s = 0.0, end_s = 0.0;
    std::vector<BurstPt> at_off, at_on;           // per cycle, at the key-off and the key-on
    std::vector<std::vector<BurstPt>> probes;     // per cycle, after the key-on, every 50 ms
};

BurstRun runBursts(QCoreApplication& app,
                   const std::function<void(AppState&, AudioEngineConfig&)>& setup,
                   double start_s, int cycles, double on_s, double off_s) {
    BurstRun b;
    b.cycles = cycles; b.on_s = on_s; b.off_s = off_s;
    b.end_s = start_s + cycles * (on_s + off_s);
    b.at_off.resize(static_cast<size_t>(cycles));
    b.at_on.resize(static_cast<size_t>(cycles));
    b.probes.resize(static_cast<size_t>(cycles));
    auto setKey = [](bool on, AppState& st) {
        std::lock_guard<std::mutex> lk(st.mtx);
        st.tx_enabled = on;
    };
    std::vector<Step> steps;
    for (int k = 0; k < cycles; ++k) {
        const double off = start_s + k * (on_s + off_s), on = off + off_s;
        const size_t kk = static_cast<size_t>(k);
        steps.push_back({off, [=, &b](AudioEngine&, AppState& st) {
                             b.at_off[kk] = grabPt(st, off);
                             setKey(false, st);
                         }});
        steps.push_back({on, [=, &b](AudioEngine&, AppState& st) {
                             setKey(true, st);
                             b.at_on[kk] = grabPt(st, on);
                         }});
        for (double t = on + 0.05; t < on + on_s - 1e-6; t += 0.05)
            steps.push_back({t, [=, &b](AudioEngine&, AppState& st) {
                                 b.probes[kk].push_back(grabPt(st, t));
                             }});
    }
    b.run = runEngine(app, setup, b.end_s, steps);
    return b;
}

// Per carrier and burst: seconds from the key-on to the first probe at which
// a frame has decoded (-1 = none in the window), the frames made and the ones
// that decoded in the burst, and the AGC gain at that probe and at the last.
// ok_through and tx_through run to the next key-on (the end of the gap that
// follows the burst): the frame in flight at the key-off decodes one frame
// time later, inside that gap. They are -1 for the last burst, which the run
// ends in mid-air.
struct BurstStats {
    double first_s = -1.0;
    unsigned long long tx = 0, ok = 0, bad = 0;
    long long tx_through = -1, ok_through = -1;
    float agc_first = 0.f, agc_steady = 0.f;
};

BurstStats burstStats(const BurstRun& b, int k, size_t c) {
    BurstStats s;
    const size_t kk = static_cast<size_t>(k);
    const BurstPt& on = b.at_on[kk];
    const bool last = (k + 1 == b.cycles);
    const unsigned long long end_ok  = last ? (c == 0 ? b.run.end.stats.frames_ok
                                                     : b.run.end.status.carrier2.stats.frames_ok)
                                            : b.at_off[kk + 1].ok[c];
    const unsigned long long end_tx  = last ? (c == 0 ? b.run.end.stats.frames_tx
                                                     : b.run.end.status.carrier2.stats.frames_tx)
                                            : b.at_off[kk + 1].tx[c];
    const unsigned long long end_bad = last ? (c == 0 ? b.run.end.stats.frames_bad
                                                     : b.run.end.status.carrier2.stats.frames_bad)
                                            : b.at_off[kk + 1].bad[c];
    s.tx  = end_tx - on.tx[c];
    s.ok  = end_ok - on.ok[c];
    s.bad = end_bad - on.bad[c];
    if (!last) {
        const BurstPt& next_on = b.at_on[kk + 1];
        s.tx_through = static_cast<long long>(next_on.tx[c] - on.tx[c]);
        s.ok_through = static_cast<long long>(next_on.ok[c] - on.ok[c]);
    }
    for (const BurstPt& p : b.probes[kk])
        if (p.ok[c] > on.ok[c]) {
            s.first_s = p.t - on.t;
            s.agc_first = p.agc;
            break;
        }
    if (!b.probes[kk].empty()) s.agc_steady = b.probes[kk].back().agc;
    return s;
}

// 13d. Burst start: no bad frame while keyed on, at most 2 in each gap (the
// frame that never arrives; case 11d measured 1 to 2), every burst's first
// frame decoded, and the AGC gain at that frame within 0.5 dB of the gain at
// the end of the burst.
void testBurstStart(QCoreApplication& app) {
    std::printf("\n=== 13d. Burst start: two carriers, squelch on, 64-QAM 3/4, 6 key cycles of 1 s off and 1 s on ===\n");
    const BurstRun b = runBursts(app, [](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        st.carrier2.ofdm.modulation = Modulation::QAM64;
        st.carrier2.frame.fec_rate  = FECRate::Rate_3_4;
        st.modem.enable_rx_squelch = true;
        ec.loopback_channel.snr_db = 30.0;
    }, 4.0, 6, 1.0, 1.0);
    for (const auto& n : b.run.notices) std::printf("    notice: %s\n", n.c_str());
    bool keyed_clean = true, gaps_short = true, first_ok = true, agc_ok = true, all_decoded = true;
    for (size_t c = 0; c < 2; ++c) {
        for (int k = 0; k < b.cycles; ++k) {
            const size_t kk = static_cast<size_t>(k);
            const BurstStats s = burstStats(b, k, c);
            const unsigned long long gap = b.at_on[kk].bad[c] - b.at_off[kk].bad[c];
            std::printf("  carrier %zu burst %d: first frame decoded %.2f s after key-on, %llu made, %llu ok, "
                        "%llu bad keyed, %llu bad in the gap before it, AGC %.2f dB at it and %.2f dB at the end\n",
                        c + 1, k + 1, s.first_s, s.tx, s.ok, s.bad, gap,
                        static_cast<double>(s.agc_first), static_cast<double>(s.agc_steady));
            if (s.tx_through >= 0)
                std::printf("    made %lld, decoded by the end of the next gap %lld\n", s.tx_through, s.ok_through);
            if (s.tx_through >= 0 && s.ok_through != s.tx_through) all_decoded = false;
            if (s.bad != 0) keyed_clean = false;
            if (gap > 2) gaps_short = false;
            if (s.first_s < 0.0) first_ok = false;
            if (c == 0 && std::fabs(static_cast<double>(s.agc_first - s.agc_steady)) > 0.5) agc_ok = false;
        }
    }
    check(keyed_clean, "no bad frame while keyed on, either carrier");
    check(gaps_short, "at most 2 bad frames in each key-off gap, either carrier");
    check(first_ok, "every burst of both carriers decodes a frame within its 1 s");
    // Measured with the frame counters (every frame sent in all 12 bursts of
    // two carriers was received, the last of each burst one frame time after
    // the key-off): a burst loses neither its first nor its last frame.
    check(all_decoded, "every frame the transmitter made in a burst decodes by the end of the gap after it, either carrier");
    check(agc_ok, "carrier 1's AGC gain at each burst's first decoded frame is within 0.5 dB of its gain at the end of the burst");
}

// The largest acquisition range (a multiple of the spacing) that derivePlan
// and the link's own check accept for the 2.4 kHz SSB band at 48 kHz.
CarrierSpec ssbSpec(double range_hz) {
    CarrierSpec s;
    s.segments.push_back({12000.0, 14400.0});
    s.subcarrier_spacing_hz = 31.25;
    s.cp_duration_s = 0.004;
    s.cfo_acquisition_range_hz = range_hz;
    return s;
}

double largestSsbRange(CarrierPlan& plan_out) {
    double best = 0.0;
    for (int n = 1; n <= 400; ++n) {
        const double r = 31.25 * n;
        const CarrierPlan p = derivePlan(48000, ssbSpec(r));
        if (!p.ok) break;
        // Past 5187.5 Hz the plan can no longer keep 31.25 Hz (the converter
        // runs at the device rate, FFT 2048, 23.4 Hz); the case stops there.
        if (std::fabs(p.spacing_hz - 31.25) > 0.0125 * 31.25) {
            std::printf("    range %.2f Hz: the plan accepts it but at %.3f Hz spacing (decimation %u); not used\n",
                        r, p.spacing_hz, static_cast<unsigned>(p.decimation));
            break;
        }
        CarrierLinkConfig lc;
        try {
            lc = makeCarrierLinkConfig(p.ofdm, 0, 0.100, 1.0);
        } catch (const std::exception&) {
            break;
        }
        lc.cfo_acquisition_range_hz = r;
        if (!validateCarrierLinkConfig(lc).empty()) break;
        if (n == 1 || p.decimation != plan_out.decimation)
            std::printf("    range %.2f Hz: decimation %u, OFDM rate %.0f Hz, FFT %llu, spacing %.3f Hz\n",
                        r, static_cast<unsigned>(p.decimation), p.ofdm_rate_hz,
                        static_cast<unsigned long long>(p.ofdm.fft_size), p.spacing_hz);
        best = r;
        plan_out = p;
    }
    return best;
}

bool onlyCapacityNotices(const std::vector<std::string>& n) {
    for (const auto& m : n)
        if (m.find("cannot carry") == std::string::npos) return false;
    return true;
}

struct WideRun {
    Run run;
    AudioEngine::RxHandoverInfo h;
    uint64_t acq = 0, lost = 0;
    std::vector<std::string> timeline;   // every 0.5 s: frames ok and bad, handovers so far
    unsigned long long bad_at_3s = 0;    // bad frames up to 3 s (lock and handover are done by then)
};

WideRun runWide(QCoreApplication& app, double range_hz, double shift_hz, double seconds,
                Modulation mod = Modulation::QAM1024, FECRate fec = FECRate::Rate_8_9,
                double snr_db = 45.0, double ramp_hz_per_s = 0.0) {
    WideRun w;
    const CarrierSpec spec = ssbSpec(range_hz);
    const CarrierPlan p = derivePlan(48000, spec);
    std::vector<Step> steps;
    for (double t = 0.5; t < seconds; t += 0.5)
        steps.push_back({t, [&w, t](AudioEngine& e, AppState& st) {
                             const Snapshot s = snapshot(st);
                             char b[96];
                             std::snprintf(b, sizeof b, "%.1f s: ok %llu bad %llu handovers %llu",
                                           t, static_cast<unsigned long long>(s.stats.frames_ok),
                                           static_cast<unsigned long long>(s.stats.frames_bad),
                                           static_cast<unsigned long long>(e.rxHandover(0).handovers));
                             w.timeline.push_back(b);
                             if (t == 3.0) w.bad_at_3s = static_cast<unsigned long long>(s.stats.frames_bad);
                         }});
    w.run = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        st.modem.sample_rate = 48000;
        st.device_rate_automatic = false;
        detail::applyPlanNumerology(st.ofdm, p.ofdm);
        st.modem.center_freq = static_cast<float>(p.center_hz);
        st.ofdm.target_bw_hz = st.modem.signal_bw;
        st.plan1 = spec;
        setModcod(st, mod, fec);
        // No stream: the engine's own codec carries the audio. At 1024-QAM
        // 3/4 this 2.4 kHz band holds 180 bytes a frame (5.8 kb/s net), less
        // than Opus at 6 kb/s plus packet headers, and the engine says so;
        // the default mode here is 8/9, which holds enough, so a notice
        // in the 1024-QAM runs means something else is wrong. The lower orders
        // carry less and the engine says so; that notice is expected there.
        st.stream_configs[0].enabled = false;
        ec.loopback_channel.snr_db = snr_db;
        ec.loopback_channel.freq_shift_hz = shift_hz;
        ec.loopback_channel.freq_shift_ramp_hz_per_s = ramp_hz_per_s;
    }, seconds, steps, [&w](AudioEngine& e) {
        w.h = e.rxHandover(0);
        w.acq = e.acquisitionCount();
        w.lost = e.signalLostCount();
    });
    return w;
}

// 13e. The wide offset through the engine: the largest range the plan accepts,
// the channel shifted by +0.9 and -0.9 of it, the receive filter narrow after
// lock and no bad frame after the first lock; range 0 and no shift is what it
// was before the handover existed.
void testWideOffset(QCoreApplication& app) {
    std::printf("\n=== 13e. Wide offset: 2.4 kHz SSB plan (spacing 31.25 Hz), shifts of +-0.9 of the largest range ===\n");
    CarrierPlan plan;
    const double range = largestSsbRange(plan);
    std::printf("  largest accepted range %.2f Hz (OFDM rate %.0f Hz, FFT %llu)\n", range,
                plan.ofdm_rate_hz, static_cast<unsigned long long>(plan.ofdm.fft_size));
    check(range > 0.0, "the band plan accepts an acquisition range");
    if (range <= 0.0) return;
    for (double sign : {1.0, -1.0}) {
        const WideRun w = runWide(app, range, sign * 0.9 * range, 20.0);
        for (const auto& n : w.run.notices) std::printf("    notice: %s\n", n.c_str());
        const ModemStats& s = w.run.end.stats;
        std::printf("  shift %+.1f Hz: %s, SNR %.1f dB, acquisitions %llu, locks lost %llu, wide %d, NCO %+.2f Hz, "
                    "handovers %llu, drift handovers %llu, handbacks %llu\n",
                    sign * 0.9 * range, counts(s).c_str(), static_cast<double>(s.snr_db),
                    static_cast<unsigned long long>(w.acq), static_cast<unsigned long long>(w.lost),
                    w.h.wide ? 1 : 0, w.h.nco_offset_hz,
                    static_cast<unsigned long long>(w.h.handovers),
                    static_cast<unsigned long long>(w.h.drift_handovers),
                    static_cast<unsigned long long>(w.h.handbacks));
        for (size_t i = 0; i < w.timeline.size() && i < 12; ++i)
            std::printf("    %s\n", w.timeline[i].c_str());
        check(w.run.notices.empty(), "no notice");
        check(s.sync_state >= SyncState::Locked && w.acq >= 1 && s.frames_ok >= 20,
              "the receiver locks at the shifted carrier (" + counts(s) + ")");
        check(!w.h.wide && w.h.handovers >= 1, "the receive filter is the narrow one after lock, the offset handed over");
        // Gate changed because the receiver changed (the engine now gives the
        // receiver the exact instant of the oscillator step, as the receiver's
        // frontEndRetuned takes it). Old: at most one bad frame per handover
        // and none after 3 s (the frame after the handover was lost at 1024-QAM
        // 8/9 with the step on a whole sample). New: no bad frame after the
        // first lock. Measured with the instant: 0 bad frames at both shifts
        // (79 ok of 80 transmitted, 20 s).
        check(s.frames_bad == 0,
              "no bad frame after the first lock (" + counts(s) + ")");
        check(std::fabs(w.h.nco_offset_hz - sign * 0.9 * range) < 0.5 * range,
              "the oscillator took over most of the shift");
    }
    // Lower orders at the same shift: QPSK 1/2 at 20 dB and 64-QAM 2/3 at
    // 35 dB (each well over its 1 % point). Printed with the bad frame count
    // so the cost of the handover can be read against the mode.
    for (int m = 0; m < 2; ++m) {
        const Modulation mod = m == 0 ? Modulation::QPSK : Modulation::QAM64;
        const FECRate fec = m == 0 ? FECRate::Rate_1_2 : FECRate::Rate_2_3;
        const double snr = m == 0 ? 20.0 : 35.0;
        const WideRun w = runWide(app, range, 0.9 * range, 20.0, mod, fec, snr);
        const ModemStats& ms = w.run.end.stats;
        std::printf("  %s at %+.1f Hz: %s, handovers %llu, bad frames after 3 s: %llu\n",
                    m == 0 ? "QPSK 1/2" : "64-QAM 2/3", 0.9 * range, counts(ms).c_str(),
                    static_cast<unsigned long long>(w.h.handovers),
                    static_cast<unsigned long long>(ms.frames_bad - w.bad_at_3s));
        check(onlyCapacityNotices(w.run.notices), "no notice but the stream capacity one (lower order)");
        check(w.h.handovers >= 1 && !w.h.wide && ms.frames_ok >= 10, "locked and handed over (lower order)");
        // Old: at most one bad frame per handover, none after 3 s. New: none
        // (measured 0 bad of 21 at QPSK 1/2 and 0 of 57 at 64-QAM 2/3), for the
        // reason given at the first gate above.
        check(ms.frames_bad == 0,
              "no bad frame after the first lock (lower order, " + counts(ms) + ")");
    }
    // Soak: a fixed offset of 0.9 of the range for 60 s at 64-QAM 2/3. The
    // loopback channel has no frequency ramp, so drift cannot be tested here;
    // this checks that a handed-over carrier stays locked and decodes.
    {
        const WideRun w = runWide(app, range, 0.9 * range, 60.0, Modulation::QAM64, FECRate::Rate_2_3, 35.0);
        const ModemStats& ms = w.run.end.stats;
        std::printf("  soak 60 s at %+.1f Hz, 64-QAM 2/3: %s, acquisitions %llu, locks lost %llu, handovers %llu, "
                    "drift handovers %llu, receiver drift retunes %llu, bad after 3 s %llu\n",
                    0.9 * range, counts(ms).c_str(), static_cast<unsigned long long>(w.acq),
                    static_cast<unsigned long long>(w.lost), static_cast<unsigned long long>(w.h.handovers),
                    static_cast<unsigned long long>(w.h.drift_handovers),
                    static_cast<unsigned long long>(w.h.drift_retunes),
                    static_cast<unsigned long long>(ms.frames_bad - w.bad_at_3s));
        check(onlyCapacityNotices(w.run.notices), "no notice but the stream capacity one (soak)");
        check(w.lost == 0 && w.acq == 1 && w.h.handovers == 1 && !w.h.wide,
              "the soak locks once, loses no lock, hands over once and stays narrow");
        check(ms.frames_bad == w.bad_at_3s && ms.frames_ok >= 100,
              "the soak decodes with no bad frame after 3 s (" + counts(ms) + ")");
    }
    // Range 0, no shift: the handover does not run, so the run is the same as
    // before it existed (the same two figures printed by the run at the
    // commit before; see the handoff).
    const WideRun z = runWide(app, 0.0, 0.0, 20.0);
    const ModemStats& s = z.run.end.stats;
    std::printf("  range 0, no shift: %s, SNR %.2f dB, wide %d, handovers %llu\n", counts(s).c_str(),
                static_cast<double>(s.snr_db), z.h.wide ? 1 : 0,
                static_cast<unsigned long long>(z.h.handovers));
    check(s.sync_state >= SyncState::Locked && s.frames_bad == 0 && z.h.handovers == 0,
          "range 0: locked, no bad frame, no handover");
}

// Squelch off: the share of bursts whose first frame decodes, 64-QAM 2/3,
// channel noise 30 dB under the carrier. A measurement, printed; the only
// gate is that the runs transmitted.
void testSquelchOffFirstFrame(QCoreApplication& app) {
    std::printf("\n=== 13f. Squelch off: first frame of each burst, 64-QAM 2/3, noise 30 dB under, 30 bursts ===\n");
    for (int route = 0; route < 2; ++route) {
        const BurstRun b = runBursts(app, [route](AppState& st, AudioEngineConfig& ec) {
            if (route == 0) {
                st.modem.sample_rate = 48000;
                st.device_rate_automatic = false;
                st.stream_configs[0].enabled = true;
                toneStreams(st);
                setModcod(st, Modulation::QAM64, FECRate::Rate_2_3);
            } else {
                twoCarrierSetup(st);
                setModcod(st, Modulation::QAM64, FECRate::Rate_2_3);
                st.carrier2.ofdm.modulation = Modulation::QAM64;
                st.carrier2.frame.fec_rate  = FECRate::Rate_2_3;
            }
            st.modem.enable_rx_squelch = false;
            ec.loopback_channel.snr_db = 30.0;
        }, 4.0, 30, 1.0, 0.5);
        for (const auto& n : b.run.notices) std::printf("    notice: %s\n", n.c_str());
        for (size_t c = 0; c < (route == 0 ? 1u : 2u); ++c) {
            int whole = 0, any = 0, judged = 0;
            for (int k = 0; k < b.cycles; ++k) {
                const BurstStats s = burstStats(b, k, c);
                if (s.first_s >= 0.0) ++any;
                if (s.tx_through >= 0) {
                    ++judged;
                    if (s.ok_through == s.tx_through) ++whole;
                }
            }
            std::printf("  %s, carrier %zu: %d of %d bursts decode a frame; %d of %d (all but the last burst) have every frame made decoded by the end of the gap after it\n",
                        route == 0 ? "modem route" : "summed route", c + 1, any, b.cycles, whole, judged);
            check(any == b.cycles && whole == judged,
                  "squelch off: every burst decodes, and every frame made decodes (" + counts(b.run.end.stats) + ")");
        }
    }
}

// ---- 15. The pass-through does not depend on the carriers (fix round B, shift 1) ----

// 14a's setup: 2 by 2, entry 0 to 0 with a delay of 480, carrier 1 on real(1),
// a source file and a tap.
void fb1Setup(AppState& st, AudioEngineConfig& ec, const std::string& src, const std::string& tap) {
    defaultSeamSetup(st);
    routingCounts(st, 2, 2);
    PassThroughEntry e;
    e.capture_ch = 0; e.playback_ch = 0; e.delay_samples = 480;
    st.routing.pass_through.push_back(e);
    st.carrier1_tx_route = realRoute(1);
    st.carrier1_rx_route = realRoute(1);
    ec.rx_passband_source_path = src;
    ec.tx_passband_tap_path = tap;
}

// Source of `frames` frames, channel 0 random in (-0.5, 0.5), channel 1 zero.
std::vector<float> fb1Source(const std::string& path, size_t frames) {
    std::vector<float> in(frames * 2, 0.f);
    std::mt19937 rng(77);
    std::uniform_real_distribution<float> u(-0.5f, 0.5f);
    for (size_t i = 0; i < frames; ++i) in[2 * i] = u(rng);
    writeFloats(path, in);
    return in;
}

// Channel `tap_ch_of` of the tap, frames [from, to), equals the source's channel 0
// delayed by `delay`, bit for bit. `src_ch` and `tap_ch` are the interleave widths.
bool fb1Exact(const std::vector<float>& tap, size_t tap_ch, const std::vector<float>& src,
              size_t src_ch, size_t delay, size_t from, size_t to) {
    if (to * tap_ch > tap.size() || from < delay || to <= from) return false;
    for (size_t i = from; i < to; ++i) {
        if ((i - delay) * src_ch >= src.size()) return false;
        uint32_t a, b;
        std::memcpy(&a, &tap[tap_ch * i], 4);
        std::memcpy(&b, &src[src_ch * (i - delay)], 4);
        if (a != b) return false;
    }
    return true;
}

// An OFDM rate the channelizer refuses at the 48 kHz device rate: more than
// kMaxUpsampling times it (a ratio of up to 160 converts, so 44101 Hz does not
// refuse any more). The FFT is raised so that the carriers keep their
// spacing in Hz and the band stays where the modem can place it.
void fb1RefusedRate(AppState& st) {
    st.ofdm.sample_rate = channelizer::kMaxUpsampling * 48000u + 1000u;
    st.ofdm.fft_size    = 32768;
}

// 15a. A carrier refused by every kind of cause leaves the pass-through
// running, keyed or not.
void testFixB1Refused(QCoreApplication& app) {
    std::printf("\n=== 15a. The pass-through without a carrier ===\n");
    const std::string src = outDir() + "/engine_fixb_src_15a.f32";
    const std::string tap = outDir() + "/engine_fixb_tap_15a.f32";
    const size_t frames = 5 * 48000;
    const std::vector<float> in = fb1Source(src, frames);
    struct Out { Run r; bool router = false; std::vector<float> tap; };
    auto run = [&](bool keyed, const std::function<void(AppState&)>& tweak) {
        std::remove(tap.c_str());
        Out o;
        o.r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            fb1Setup(st, ec, src, tap);
            tweak(st);
        }, 6.0, {}, [&](AudioEngine& e) { o.router = (e.router() != nullptr); }, keyed);
        for (const auto& n : o.r.notices) std::printf("    notice: %s\n", n.c_str());
        o.tap = readFloats(tap);
        return o;
    };
    const Out a = run(false, [](AppState& st) { fb1RefusedRate(st); });
    check(a.router, "run 1 (a rate the converter refuses, keyed off): the router stands");
    check(a.tap.size() == 2 * frames, "run 1: the tap holds 240000 frames (" +
                                          std::to_string(a.tap.size() / 2) + ")");
    check(fb1Exact(a.tap, 2, in, 2, 480, 480, frames), "run 1: channel 0 is the source delayed by 480, bit for bit");
    check(countNotices(a.r, "The pass-through keeps running.") == 1,
          "run 1: one notice says the pass-through keeps running (" +
              std::to_string(countNotices(a.r, "The pass-through keeps running.")) + ")");
    const Out b = run(true, [](AppState& st) { fb1RefusedRate(st); });
    check(b.router && b.tap.size() == 2 * frames && fb1Exact(b.tap, 2, in, 2, 480, 480, frames),
          "run 2 (keyed on): the router stands and the tap is exact");
    check(b.r.end.stats.frames_tx == 0, "run 2: no carrier frame was sent (" +
                                            std::to_string(b.r.end.stats.frames_tx) + ")");
    const Out c = run(false, [](AppState& st) {
        st.carrier1_tx_route = realRoute(5);
        st.carrier1_rx_route = realRoute(5);
    });
    check(c.router && c.tap.size() == 2 * frames && fb1Exact(c.tap, 2, in, 2, 480, 480, frames),
          "run 3 (carrier 1 on a channel the device does not have): the router stands and the tap is exact");
    size_t both = 0;
    for (const auto& n : c.r.notices)
        if (n.find("the pass-through keeps running") != std::string::npos &&
            n.find("channel 5") != std::string::npos) ++both;
    check(both == 1, "run 3: exactly one notice names channel 5 and says the pass-through keeps running (" +
                         std::to_string(both) + ")");
}

// 15b and 15c. A carrier edit rebuilds only the carriers; a change the device
// layer was built from says so and restarts it.
void testFixB1Rebuild(QCoreApplication& app) {
    std::printf("\n=== 15b. A soft rebuild keeps the composite; 15c. a full one says it stops it ===\n");
    const std::string src = outDir() + "/engine_fixb_src_15b.f32";
    const std::string tap = outDir() + "/engine_fixb_tap_15b.f32";
    const size_t frames = 5 * 48000;
    const std::vector<float> in = fb1Source(src, frames);
    auto wall = [] { return std::chrono::steady_clock::now(); };
    using Tp = std::chrono::steady_clock::time_point;
    for (int keyed = 0; keyed < 2; ++keyed) {
        std::remove(tap.c_str());
        uint64_t builds = 0;
        Tp t_a{}, t_b{}, t_c{}, t_d{};
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            fb1Setup(st, ec, src, tap);
        }, 6.0, {
            {1.5, [&](AudioEngine&, AppState&) { t_a = wall(); }},
            {1.51, [&](AudioEngine&, AppState&) { t_b = wall(); }},
            {2.5, [&](AudioEngine& e, AppState& st) {
                 t_c = wall();
                 {
                     std::lock_guard<std::mutex> lk(st.mtx);
                     setModcod(st, Modulation::QAM16, FECRate::Rate_1_2);
                 }
                 e.onConfigChanged();
             }},
            {2.51, [&](AudioEngine&, AppState&) { t_d = wall(); }},
        }, [&](AudioEngine& e) { builds = e.dspBuildCount(); }, keyed != 0);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const double base_ms = std::chrono::duration<double, std::milli>(t_b - t_a).count();
        const double reb_ms  = std::chrono::duration<double, std::milli>(t_d - t_c).count();
        std::printf("  run %d: wall time of one tick %.1f ms; of the tick that carries the soft rebuild %.1f ms "
                    "(about %.1f ms for the rebuild; informational)\n",
                    keyed + 1, base_ms, reb_ms, reb_ms - base_ms);
        const std::vector<float> out = readFloats(tap);
        const std::string tag = keyed ? "run 2 (keyed on)" : "run 1 (keyed off)";
        check(builds == 2, tag + ": two DSP builds (" + std::to_string(builds) + ")");
        check(out.size() == 2 * frames, tag + ": the tap holds 240000+ frames, not truncated (" +
                                            std::to_string(out.size() / 2) + " of " +
                                            std::to_string(frames) + ")");
        check(fb1Exact(out, 2, in, 2, 480, 480, std::min(out.size() / 2, frames)),
              tag + ": channel 0 is the source delayed by 480, bit for bit, across the rebuild");
        check(countNotices(r, "restart") == 0, tag + ": no notice says the device restarts");
        if (keyed) {
            check(r.end.stats.frames_tx >= 20, "run 2: carrier 1 transmits after the rebuild (" +
                                                   std::to_string(r.end.stats.frames_tx) + " frames)");
            size_t first = 0;
            const size_t from = static_cast<size_t>(2.5 * 48000);
            for (size_t i = from; i < out.size() / 2; ++i)
                if (out[2 * i + 1] != 0.f) { first = i; break; }
            const double after = first ? (static_cast<double>(first) - static_cast<double>(from)) / 48000.0 : -1.0;
            char m[160];
            std::snprintf(m, sizeof(m), "run 2: channel 1 is nonzero within 0.2 s of the rebuild (first at +%.3f s)", after);
            check(first != 0 && after >= 0.0 && after <= 0.2, m);
            double late = 0.0;
            for (size_t i = 4 * 48000; i < out.size() / 2; ++i) late += std::fabs(out[2 * i + 1]);
            check(late > 0.0, "run 2: channel 1 carries the carrier from 4 s on");
        }
    }

    // 15c. A pass-through setting is device-layer state.
    std::remove(tap.c_str());
    uint64_t builds = 0;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        fb1Setup(st, ec, src, tap);
    }, 6.0, {
        {2.5, [&](AudioEngine& e, AppState& st) {
             {
                 std::lock_guard<std::mutex> lk(st.mtx);
                 st.routing.pass_through[0].delay_samples = 960;
             }
             e.onConfigChanged();
         }},
    }, [&](AudioEngine& e) { builds = e.dspBuildCount(); }, false);
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const std::vector<float> out = readFloats(tap);
    check(builds == 2, "15c: two DSP builds (" + std::to_string(builds) + ")");
    size_t both = 0;
    for (const auto& n : r.notices)
        if (n.find("pass-through settings changed") != std::string::npos &&
            n.find("composite stops") != std::string::npos) ++both;
    check(both == 1, "15c: exactly one notice says the pass-through settings changed and the composite stops (" +
                         std::to_string(both) + ")");
    bool lead = out.size() / 2 > 960;
    for (size_t i = 0; lead && i < 960; ++i) lead = (out[2 * i] == 0.f);
    check(lead && fb1Exact(out, 2, in, 2, 960, 960, out.size() / 2),
          "15c: the reopened tap holds the source from its start, delayed by 960, bit for bit (" +
              std::to_string(out.size() / 2) + " frames)");
}

// 15d. The spectrum check and the pilot reference across a soft rebuild.
void testFixB1Calibration(QCoreApplication& app) {
    std::printf("\n=== 15d. Spectrum check and pilot across a soft rebuild ===\n");
    const double fs = 192000.0;
    const size_t delay = 480, secs = 12;
    const std::string src = outDir() + "/engine_fixb_src_15d.f32";
    const std::vector<float> comp = calComposite(secs, 0.09, 3e-4, 0.0, 0.0, 0, 13);
    check(writeFloats(src, comp), "the composite source file was written");
    auto setup = [&](AppState& st, AudioEngineConfig& ec, const std::string& tap) {
        calCarrier(st, 10.0);
        st.tx_gain_db = -26.f;
        st.calibration.pilot_injection_percent = 9.0;
        PassThroughEntry e;
        e.capture_ch = 0; e.playback_ch = 0; e.delay_samples = static_cast<uint32_t>(delay);
        st.routing.pass_through.push_back(e);
        ec.papr.enabled = true;
        ec.papr.target_papr_db = 7.0f;
        ec.rx_passband_source_path = src;
        ec.tx_passband_tap_path = tap;
    };
    auto quiet = [](AudioEngine&, AppState&) {};
    // Run 1: a modulation change at 6.0 s.
    {
        const std::string tap = outDir() + "/engine_fixb_tap_15d1.f32";
        std::remove(tap.c_str());
        uint64_t builds = 0;
        std::chrono::steady_clock::time_point w[4];
        auto stamp = [&](int i) {
            return [&w, i](AudioEngine&, AppState&) { w[i] = std::chrono::steady_clock::now(); };
        };
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) { setup(st, ec, tap); },
                                static_cast<double>(secs), {
            {5.9, stamp(0)},
            {5.91, stamp(1)},
            {6.0, [&w](AudioEngine& e, AppState& st) {
                 w[2] = std::chrono::steady_clock::now();
                 {
                     std::lock_guard<std::mutex> lk(st.mtx);
                     setModcod(st, Modulation::QAM64, FECRate::Rate_2_3);
                 }
                 e.onConfigChanged();
             }},
            {6.01, stamp(3)},
            {6.3, quiet},
            {6.6, quiet},
        }, [&](AudioEngine& e) { builds = e.dspBuildCount(); });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        if (r.before_step.size() != 6) { check(false, "15d run 1: the steps ran"); return; }
        std::printf("  run 1: wall time of one tick %.1f ms; of the tick that carries the soft rebuild "
                    "(pilot reference kept, unit peak measured again) %.1f ms (informational)\n",
                    std::chrono::duration<double, std::milli>(w[1] - w[0]).count(),
                    std::chrono::duration<double, std::milli>(w[3] - w[2]).count());
        const double f59 = r.before_step[0].status.calibration.fs_per_percent;
        const double f63 = r.before_step[4].status.calibration.fs_per_percent;
        const unsigned long long t63 = r.before_step[4].stats.frames_tx;
        const unsigned long long t66 = r.before_step[5].stats.frames_tx;
        std::printf("  run 1: fs/percent %.6f at 5.9 s, %.6f at 6.3 s; frames_tx %llu at 6.3 s, %llu at 6.6 s, %llu at the end\n",
                    f59, f63, t63, t66, static_cast<unsigned long long>(r.end.stats.frames_tx));
        check(f59 > 0.0 && f63 == f59, "run 1: the pilot reference is the same after the rebuild, no new pilot wait");
        check(t66 > t63, "run 1: the carrier was not held after the rebuild (frames_tx " +
                             std::to_string(t63) + " at 6.3 s, " + std::to_string(t66) + " at 6.6 s)");
        check(countNotices(r, "no reference yet") == 0, "run 1: no 'no reference yet' notice");
        check(builds == 2, "run 1: two DSP builds (" + std::to_string(builds) + ")");
    }
    // Run 2: the carrier moves by 1000 Hz at 6.0 s: its bands change, a new check runs.
    {
        const std::string tap = outDir() + "/engine_fixb_tap_15d2.f32";
        std::remove(tap.c_str());
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) { setup(st, ec, tap); },
                                static_cast<double>(secs), {
            {6.0, [](AudioEngine& e, AppState& st) {
                 {
                     std::lock_guard<std::mutex> lk(st.mtx);
                     st.modem.center_freq = 68000.f;
                 }
                 e.onConfigChanged();
             }},
            {6.3, quiet},
            {7.5, quiet},
            {8.5, quiet},
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        if (r.before_step.size() != 4) { check(false, "15d run 2: the steps ran"); return; }
        const unsigned long long t63 = r.before_step[1].stats.frames_tx;
        const unsigned long long t75 = r.before_step[2].stats.frames_tx;
        const unsigned long long t85 = r.before_step[3].stats.frames_tx;
        const unsigned long long te  = r.end.stats.frames_tx;
        std::printf("  run 2: frames_tx %llu at 6.3 s, %llu at 7.5 s, %llu at 8.5 s, %llu at the end\n",
                    t63, t75, t85, te);
        check(t75 == t63, "run 2: the carrier is silent while the new check runs (frames_tx " +
                              std::to_string(t63) + " at 6.3 s, " + std::to_string(t75) + " at 7.5 s)");
        check(te > t85, "run 2: the carrier went out after the check (" + std::to_string(t85) +
                            " at 8.5 s, " + std::to_string(te) + " at the end)");
        const std::vector<float> t = readFloats(tap);
        const size_t from = static_cast<size_t>(6.3 * fs), to = static_cast<size_t>(7.9 * fs);
        check(fb1Exact(t, 1, comp, 1, delay, from, to),
              "run 2: the composite is bit exact, delayed by 480, from 6.3 s to 7.9 s (carrier silent)");
    }
    // Run 3: the converter's full-scale volts (display only) change at 6.0 s.
    // The pilot reference is not a reason to rebuild it, so the carrier goes on.
    {
        const std::string tap = outDir() + "/engine_fixb_tap_15d3.f32";
        std::remove(tap.c_str());
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                    setup(st, ec, tap);
                                    st.calibration.full_scale_volts_peak = 2.0;
                                },
                                static_cast<double>(secs), {
            {5.9, quiet},
            {6.0, [](AudioEngine& e, AppState& st) {
                 {
                     std::lock_guard<std::mutex> lk(st.mtx);
                     st.calibration.full_scale_volts_peak = 3.5;
                 }
                 e.onConfigChanged();
             }},
            {6.3, quiet},
            {6.6, quiet},
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        if (r.before_step.size() != 4) { check(false, "15d run 3: the steps ran"); return; }
        const double f59 = r.before_step[0].status.calibration.fs_per_percent;
        const double f63 = r.before_step[2].status.calibration.fs_per_percent;
        const unsigned long long t63 = r.before_step[2].stats.frames_tx;
        const unsigned long long t66 = r.before_step[3].stats.frames_tx;
        std::printf("  run 3: fs/percent %.6f at 5.9 s, %.6f at 6.3 s; frames_tx %llu at 6.3 s, %llu at 6.6 s\n",
                    f59, f63, t63, t66);
        check(f59 > 0.0 && f63 == f59, "run 3: the pilot reference is kept when only the volts change");
        check(t66 > t63, "run 3: the carrier was not held (frames_tx " + std::to_string(t63) +
                             " at 6.3 s, " + std::to_string(t66) + " at 6.6 s)");
        check(countNotices(r, "no reference yet") == 0, "run 3: no 'no reference yet' notice");
    }
}

// 15e. The margin bookkeeping of the playback block (passMarginStep). The device
// path itself needs a device; engine_test opens none.
void testFixB1Margin() {
    std::printf("\n=== 15e. Pass-through margin arithmetic ===\n");
    {
        uint64_t ins = 0, drop = 300;
        const PassMarginStep s = passMarginStep(ins, drop, 480, 10000);
        check(s.drop == 300 && s.insert == 0 && ins == 0 && drop == 0, "(a) owed drop 300 is taken from the block");
    }
    {
        uint64_t ins = 0, drop = 700;
        const PassMarginStep s = passMarginStep(ins, drop, 480, 10000);
        check(s.drop == 480 && s.insert == 0 && drop == 220, "(b) owed drop 700: 480 taken, 220 left");
    }
    {
        uint64_t ins = 200, drop = 0;
        const PassMarginStep s = passMarginStep(ins, drop, 480, 1000);
        check(s.insert == 200 && s.drop == 0 && ins == 0, "(c) owed insert 200 fits the ring");
    }
    {
        uint64_t ins = 200, drop = 0;
        const PassMarginStep s = passMarginStep(ins, drop, 480, 500);
        check(s.insert == 20 && ins == 180, "(d) owed insert 200 with room for 20: 20 inserted, 180 left");
    }
    {
        uint64_t ins = 100, drop = 250;
        const PassMarginStep s = passMarginStep(ins, drop, 480, 10000);
        check(s.drop == 150 && s.insert == 0 && ins == 0 && drop == 0, "(e) insert 100 and drop 250 cancel to a drop of 150");
    }
}

void testFixB1(QCoreApplication& app) {
    testFixB1Refused(app);
    testFixB1Rebuild(app);
    testFixB1Calibration(app);
    testFixB1Margin();
}

// ---- 15f to 15n. Fix round B, shift 2: the engine's carriers and the unit peak ----

// 15f. A carrier held by an injection that has no reference does not stop the
// other: carrier 2 asks for 5 % with no pilot and no tone, so it is never
// keyed, and carrier 1 transmits and decodes as if it were alone.
void testFixB2Blocked(QCoreApplication& app) {
    std::printf("\n=== 15f. A blocked carrier does not stop the other ===\n");
    const std::string tap = outDir() + "/engine_fixb2_tap_15f.f32";
    double share_held = 0.0;
    for (int run = 0; run < 2; ++run) {
        std::remove(tap.c_str());
        std::vector<long long> sizes;
        std::vector<Step> steps;
        for (double t : {2.0, 4.0, 6.0, 8.0, 10.0})
            steps.push_back({t, [&sizes, &tap](AudioEngine&, AppState&) { sizes.push_back(fileSize(tap)); }});
        size_t pending = 0;
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            st.carrier2.injection_percent = run == 0 ? 5.0 : 0.0;
            ec.loopback_channel.snr_db = 30.0;
            ec.tx_passband_tap_path = tap;
        }, 10.0, steps, [&](AudioEngine& e) { pending = e.txPendingSamples(0); });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const ModemStats& s1 = r.end.stats;
        const ModemStats& s2 = r.end.status.carrier2.stats;
        std::printf("  run %d (%s): carrier 1 %s; carrier 2 %s; tap bytes at 4 s and 10 s: %lld and %lld; "
                    "carrier 1 pending %zu samples\n",
                    run + 1, run == 0 ? "carrier 2 held by a 5 % injection" : "carrier 2 without an injection",
                    counts(s1).c_str(), counts(s2).c_str(),
                    sizes.size() > 1 ? sizes[1] : -1LL, sizes.size() > 4 ? sizes[4] : -1LL, pending);
        if (run == 1) {
            std::printf("  reference share of good frames, carrier 1 alone with carrier 2 on the air: %.3f\n",
                        s1.frames_tx > 0 ? static_cast<double>(s1.frames_ok) / static_cast<double>(s1.frames_tx) : 0.0);
            const double share_ref = s1.frames_tx > 0 ? static_cast<double>(s1.frames_ok) / static_cast<double>(s1.frames_tx) : 0.0;
            check(share_held >= share_ref - 0.02,
                  "carrier 1's share of good frames with carrier 2 held is within 0.02 of the share with carrier 2 on the air (" +
                      std::to_string(share_held) + " against " + std::to_string(share_ref) + ")");
            continue;
        }
        // Gate: no bad frame and every frame but the one in flight decoded.
        // Was "at least 0.8 of what it sent"; the run measures 55 of 56 ok, 0 bad.
        share_held = s1.frames_tx > 0 ? static_cast<double>(s1.frames_ok) / static_cast<double>(s1.frames_tx) : 0.0;
        check(s1.frames_ok > 20 && s1.frames_bad == 0 && s1.frames_ok + 1 >= s1.frames_tx,
              "carrier 1 decodes every frame but the one in flight, no bad frame (" + counts(s1) + ")");
        check(s2.frames_tx == 0, "carrier 2 sent nothing (" + counts(s2) + ")");
        check(countNotices(r, "Carrier 2 has an injection") == 1,
              "exactly one notice says carrier 2 has an injection (" +
                  std::to_string(countNotices(r, "Carrier 2 has an injection")) + ")");
        check(sizes.size() == 5 && sizes[1] > 0 && sizes[4] > sizes[1],
              "the tap is not empty and grows between 4 s and 10 s");
        check(pending < 24000, "carrier 1's pending passband at the end is below 0.5 s of device samples (" +
                                   std::to_string(pending) + ")");
    }
}

// Carrier 1 on the SSB plan 4000 to 6400 Hz (spacing 31.25 Hz, CP 4 ms, range
// 1000 Hz), carrier 2 as twoCarrierSetup has it, QPSK 1/2, AMC on, loopback
// 40 dB, the channel shifted by `shift_hz`.
void rb3Setup(AppState& st, AudioEngineConfig& ec, double shift_hz) {
    twoCarrierSetup(st);
    CarrierSpec spec;
    spec.segments.push_back({4000.0, 6400.0});
    spec.subcarrier_spacing_hz = 31.25;
    spec.cp_duration_s = 0.004;
    spec.cfo_acquisition_range_hz = 1000.0;
    const CarrierPlan p = derivePlan(48000, spec);
    check(p.ok, "the SSB plan 4000 to 6400 Hz is accepted");
    detail::applyPlanNumerology(st.ofdm, p.ofdm);
    st.modem.center_freq = static_cast<float>(p.center_hz);
    st.ofdm.target_bw_hz = st.modem.signal_bw;
    st.plan1 = spec;
    setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
    ec.loopback_channel.snr_db = 40.0;
    ec.loopback_channel.freq_shift_hz = shift_hz;
    ec.use_amc = true;
}

struct Rb3Sample {
    double t = 0.0;
    AudioEngine::RxHandoverInfo h;
    Modulation mod = Modulation::QPSK;
    FECRate fec = FECRate::Rate_1_2;
    uint64_t bursts = 0;
};

// 15g. AMC rebuilds carrier 1's link under the running converters: the offset
// is handed over again, the filter ends narrow, no refusal sentence, and the
// converter's burst goes on (one key-up in all).
void testFixB2Amc(QCoreApplication& app) {
    std::printf("\n=== 15g. AMC rebuild of carrier 1 keeps the handover and the burst ===\n");
    for (int run = 0; run < 2; ++run) {
        const double shift = run == 0 ? 900.0 : 0.0;
        std::vector<Rb3Sample> smp;
        std::vector<Step> steps;
        for (int i = 1; i < 120; ++i) {
            const double t = 0.25 * i;
            steps.push_back({t, [&smp, t](AudioEngine& e, AppState& st) {
                                 Rb3Sample s;
                                 s.t = t;
                                 s.h = e.rxHandover(0);
                                 const Snapshot sn = snapshot(st);
                                 s.mod = sn.modulation;
                                 s.fec = sn.fec;
                                 s.bursts = e.txBurstStarts(0);
                                 smp.push_back(s);
                             }});
        }
        uint64_t bursts_end = 0, handovers_end = 0;
        double peak0 = -1.0;
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            rb3Setup(st, ec, shift);
        }, 30.0, steps, [&](AudioEngine& e) {
            bursts_end = e.txBurstStarts(0);
            handovers_end = e.rxHandover(0).handovers;
            peak0 = e.carrierUnitPeak(0);
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        size_t changes = 0, last_change = 0;
        for (size_t i = 1; i < smp.size(); ++i)
            if (smp[i].mod != smp[i - 1].mod || smp[i].fec != smp[i - 1].fec) { ++changes; last_change = i; }
        std::printf("  shift %+.0f Hz: carrier 1 %s, %zu mode changes, last at %.2f s, final handovers %llu, "
                    "burst starts %llu, unit peak %.1f\n",
                    shift, counts(r.end.stats).c_str(), changes, changes ? smp[last_change].t : 0.0,
                    static_cast<unsigned long long>(handovers_end),
                    static_cast<unsigned long long>(bursts_end), peak0);
        for (size_t i = 0; i < smp.size(); i += 8)
            std::printf("    %.2f s: %s %s wide %d nco %+.1f hand %llu bursts %llu\n", smp[i].t,
                        modulationName(smp[i].mod), fecRateName(smp[i].fec), smp[i].h.wide ? 1 : 0,
                        smp[i].h.nco_offset_hz, static_cast<unsigned long long>(smp[i].h.handovers),
                        static_cast<unsigned long long>(smp[i].bursts));
        check(countNotices(r, "cannot be named") == 0, "no notice says a retune sample cannot be named");
        if (run == 0) {
            check(changes >= 1, "AMC changed carrier 1's mode at least once (" + std::to_string(changes) + ")");
            // The sample 3 s after the last change.
            const Rb3Sample* after = nullptr;
            for (size_t i = last_change; changes >= 1 && i < smp.size(); ++i)
                if (smp[i].t >= smp[last_change].t + 3.0) { after = &smp[i]; break; }
            check(after && after->h.handovers >= 1 && !after->h.wide &&
                      std::fabs(after->h.nco_offset_hz - 900.0) <= 50.0,
                  "3 s after the last mode change the offset is handed over again: filter narrow, oscillator at +900 Hz" +
                      (after ? " (handovers " + std::to_string(after->h.handovers) + ", NCO " +
                                   std::to_string(after->h.nco_offset_hz) + " Hz)" : std::string(" (no sample)")));
            check(bursts_end == 1, "the converter was keyed once for the whole run (" +
                                       std::to_string(bursts_end) + ")");
            // Gate: no bad frame at all. Was "at most the handovers plus one";
            // the run measures 0 bad (97 of 98 ok), and 13e gates the same
            // handover at 0.
            check(r.end.stats.frames_bad == 0,
                  "carrier 1 has no bad frame across the AMC steps and the handover (" +
                      counts(r.end.stats) + ")");
            check(peak0 == 0.0, "no injection: the unit peak is 0");
        } else {
            check(!smp.empty() && std::fabs(smp.back().h.nco_offset_hz) <= 50.0,
                  "no shift: the oscillator stays within 50 Hz of the center");
        }
    }
}

// 15h. One carrier on the summed route: AMC rebuilds the link only, so the
// DSP is built once and the converter keeps its burst.
void testFixB2OneCarrierAmc(QCoreApplication& app) {
    std::printf("\n=== 15h. One carrier on the summed route: AMC without a DSP rebuild ===\n");
    const AppState def;
    {
        uint64_t builds = 0, bursts = 0;
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            defaultSeamSetup(st);
            routingCounts(st, 1, 1);
            ec.loopback_channel.snr_db = 40.0;
            ec.use_amc = true;
        }, 20.0, {}, [&](AudioEngine& e) { builds = e.dspBuildCount(); bursts = e.txBurstStarts(0); });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        std::printf("  carrier 1 ended at %s %s, %s; DSP builds %llu, burst starts %llu\n",
                    modulationName(r.end.modulation), fecRateName(r.end.fec), counts(r.end.stats).c_str(),
                    static_cast<unsigned long long>(builds), static_cast<unsigned long long>(bursts));
        check(r.end.modulation != def.ofdm.modulation || r.end.fec != def.frame.fec_rate,
              "AMC changed the mode");
        check(builds == 1, "the DSP was built once (" + std::to_string(builds) + ")");
        check(bursts == 1, "the converter was keyed once (" + std::to_string(bursts) + ")");
        check(r.end.stats.frames_ok >= 20 && r.end.stats.sync_state >= SyncState::Locked,
              "the carrier decodes after the last step (" + counts(r.end.stats) + ")");
    }
    // The unit peak across the AMC steps, with the tone's reference (13c's
    // steps). From 4.2 s the new measurements are held on their worker, so the
    // level of every new link is the old unit peak until a measurement replaces
    // it, and none does: the figure must stay what it was, and the carrier must
    // go on transmitting.
    {
        struct PeakAt { double t; double peak; Modulation mod; FECRate fec; };
        std::vector<PeakAt> pk;
        std::vector<Step> steps = {
            {0.5, [](AudioEngine& e, AppState&) { e.startCalibrationTone(0); }},
            {2.0, [](AudioEngine& e, AppState&) { e.setMonitorInjection(10.0); }},
            {3.0, [](AudioEngine& e, AppState&) { e.stopCalibrationTone(); }},
            {4.0, [](AudioEngine&, AppState& st) { st.tx_enabled = true; }},
            {4.2, [](AudioEngine& e, AppState&) { e.holdUnitPeaksForTest(true); }},
        };
        for (int i = 9; i <= 36; ++i)
            steps.push_back({0.5 * i, [&pk, i](AudioEngine& e, AppState& st) {
                                 const Snapshot s = snapshot(st);
                                 pk.push_back({0.5 * i, e.carrierUnitPeak(0), s.modulation, s.fec});
                             }});
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            calCarrier(st, 10.0);
            st.tx_gain_db = -26.f;
            ec.loopback_channel.snr_db = 40.0;
            ec.use_amc = true;
        }, 18.0, steps, nullptr, false);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        size_t changes = 0;
        for (size_t i = 1; i < pk.size(); ++i)
            if (pk[i].mod != pk[i - 1].mod || pk[i].fec != pk[i - 1].fec) {
                ++changes;
                std::printf("    mode change before %.1f s: %s %s -> %s %s, unit peak %.5f -> %.5f\n", pk[i].t,
                            modulationName(pk[i - 1].mod), fecRateName(pk[i - 1].fec),
                            modulationName(pk[i].mod), fecRateName(pk[i].fec), pk[i - 1].peak, pk[i].peak);
            }
        std::printf("  with the tone's reference at 10 %%: %zu mode changes, unit peak %.5f first, %.5f last, %s\n",
                    changes, pk.empty() ? 0.0 : pk.front().peak, pk.empty() ? 0.0 : pk.back().peak,
                    counts(r.end.stats).c_str());
        bool kept = !pk.empty() && pk.front().peak > 0.0;
        for (const PeakAt& q : pk) kept = kept && q.peak == pk.front().peak;
        check(changes >= 1, "AMC changed the mode at least once (" + std::to_string(changes) + ")");
        check(kept, "every AMC step kept the old unit peak while the new measurement was held");
        check(r.end.stats.frames_tx >= 20,
              "the carrier went on transmitting across the steps (" + counts(r.end.stats) + ")");
    }
}

// 15i. The unit peak is measured at the build, never in a tick.
void testFixB2UnitPeak(QCoreApplication& app) {
    std::printf("\n=== 15i. The unit peak is measured at the build ===\n");
    const double fs = 192000.0;
    const size_t delay = 480, secs = 12;
    const std::string src = outDir() + "/engine_fixb2_src_15i.f32";
    const std::string tap = outDir() + "/engine_fixb2_tap_15i.f32";
    const std::vector<float> comp = calComposite(secs, 0.09, 3e-4, 0.0, 0.0, 0, 13);
    check(writeFloats(src, comp), "the composite source file was written");
    double peak_ref = 0.0;
    for (int run = 0; run < 3; ++run) {
        std::remove(tap.c_str());
        AppState st;
        for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
        AudioEngineConfig ec;
        ec.tone_amplitude = 0.f;
        calCarrier(st, run == 1 ? 0.0 : 10.0);
        st.tx_gain_db = -26.f;
        st.calibration.pilot_injection_percent = 9.0;
        PassThroughEntry e;
        e.capture_ch = 0; e.playback_ch = 0; e.delay_samples = static_cast<uint32_t>(delay);
        st.routing.pass_through.push_back(e);
        ec.papr.enabled = true;
        ec.papr.target_papr_db = 7.0f;
        ec.rx_passband_source_path = src;
        ec.tx_passband_tap_path = tap;
        st.tx_enabled = true;
        DataBridge bridge(st);
        AudioEngine eng(st, bridge);
        std::vector<std::string> notices;
        QObject::connect(&eng, &AudioEngine::engineError, &app, [&notices](const QString& m) {
            if (!m.startsWith("The audio monitor is off")) notices.push_back(m.toStdString());
        });
        eng.setEngineConfig(ec);
        // Run 3 holds the measurement on its worker thread (a test seam), so
        // that the carrier can be seen between the build and its figure.
        if (run == 2) eng.holdUnitPeaksForTest(true);
        if (!startSimulated(eng)) return;
        const double peak_build = eng.carrierUnitPeak(0);   // before any tick
        std::vector<double> ms;
        double peak_first = -1.0;
        const double interval_ms = static_cast<double>(eng.engineConfig().process_interval_ms);
        const long long ticks = static_cast<long long>(std::llround(7000.0 / interval_ms));
        for (long long k = 0; k < ticks; ++k) {
            const auto t0 = std::chrono::steady_clock::now();
            if (!eng.runSimulatedTicks(1)) { check(false, "the engine ran its simulated ticks"); break; }
            ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
            if (k == 0) peak_first = eng.carrierUnitPeak(0);
        }
        const Snapshot end = snapshot(st);
        const double peak_end = eng.carrierUnitPeak(0);
        double peak_released = 0.0;
        uint64_t tx_released = 0;
        if (run == 2) {
            eng.holdUnitPeaksForTest(false);
            const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(60);
            while (eng.carrierUnitPeak(0) == 0.0 && std::chrono::steady_clock::now() < limit) {
                (void)eng.runSimulatedTicks(1);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            peak_released = eng.carrierUnitPeak(0);
            for (long long k = 0; k < ticks; ++k) (void)eng.runSimulatedTicks(1);
            tx_released = snapshot(st).stats.frames_tx;
        }
        eng.shutdown();
        QCoreApplication::processEvents();
        for (const auto& n : notices) std::printf("    notice: %s\n", n.c_str());
        std::sort(ms.begin(), ms.end());
        const auto at = [&](double q) { return ms.empty() ? 0.0 : ms[std::min(ms.size() - 1, static_cast<size_t>(q * static_cast<double>(ms.size())))]; };
        std::printf("  run %d (injection %s): unit peak after the first tick %.5f, at the end %.5f; "
                    "tick wall time median %.2f ms, 99th percentile %.2f ms, max %.2f ms over %zu ticks\n",
                    run + 1, run == 0 ? "10 %" : "0", peak_first, peak_end, at(0.5), at(0.99),
                    ms.empty() ? 0.0 : ms.back(), ms.size());
        if (run == 0) {
            peak_ref = peak_build;
            check(peak_build > 0.0 && peak_first == peak_build && peak_end == peak_build,
                  "the unit peak exists when the build ends, before the first tick, and no tick changes it");
            const std::vector<float> t = readFloats(tap);
            const std::vector<float> d = tapMinusSource(t, comp, delay);
            const double peak = d.size() > static_cast<size_t>(6 * fs) ? peakFrom(d, static_cast<size_t>(5 * fs)) : 0.0;
            char m[200];
            std::snprintf(m, sizeof(m), "the carrier's peak in the tap is %.5f, %.2f dB from 0.1 (gate 0.5 dB)",
                          peak, peakDb(peak, 0.1));
            check(peak > 0.0 && std::fabs(peakDb(peak, 0.1)) <= 0.5, m);
            check(end.stats.frames_tx >= 20, "the carrier transmitted (" + counts(end.stats) + ")");
        } else if (run == 1) {
            check(peak_build == 0.0 && peak_first == 0.0 && peak_end == 0.0,
                  "without an injection no unit peak is measured");
        } else {
            check(peak_build == 0.0 && peak_end == 0.0,
                  "while the measurement is held there is no unit peak, and the ticks did not wait for it");
            check(end.stats.frames_tx == 0,
                  "no frame goes out while the figure is missing (" + counts(end.stats) + ")");
            check(peak_released > 0.0, "the held measurement finishes once it is released");
            check(peak_ref > 0.0 && std::fabs(peakDb(peak_released, peak_ref)) <= 0.01,
                  "the figure measured on the worker equals the one measured at the build");
            check(tx_released >= 20, "the carrier transmits once the figure exists (" +
                                         std::to_string(tx_released) + " frames)");
        }
    }
}

// 15n. A drifting carrier through the engine: the channel's frequency ramps by
// 5 Hz/s (the receiver follows at most about 6.9 Hz/s on this plan), and the
// engine hands the drift to the oscillator again and again while the lock holds.
// Two runs: QPSK 1/2 at 20 dB (measured: 33 ok of 34 sent, 0 bad, 16 drift
// handovers, 0 drift-limit losses in 30 s), and 64-QAM 2/3 at 35 dB, which
// before the receiver's drift-rate follower lost 56 of 88 frames and now
// holds: measured 86 ok and 1 bad of 88 sent, 14 drift handovers, 0
// drift-limit losses (gates: 0.9 of frames decode, at most 3 bad).
void testFixB2Drift(QCoreApplication& app) {
    std::printf("\n=== 15n. A drifting carrier: 5 Hz/s on the 13e plan ===\n");
    CarrierPlan plan;
    const double range = largestSsbRange(plan);
    check(range > 0.0, "the band plan accepts an acquisition range");
    if (range <= 0.0) return;
    struct DriftCase { const char* name; Modulation mod; FECRate fec; double snr; };
    const DriftCase cases[] = {{"QPSK 1/2 at 20 dB", Modulation::QPSK, FECRate::Rate_1_2, 20.0},
                               {"64-QAM 2/3 at 35 dB", Modulation::QAM64, FECRate::Rate_2_3, 35.0}};
    for (const DriftCase& dc : cases) {
        std::printf("  -- %s\n", dc.name);
        const WideRun w = runWide(app, range, 0.0, 30.0, dc.mod, dc.fec, dc.snr, 5.0);
        for (const auto& n : w.run.notices) std::printf("    notice: %s\n", n.c_str());
        const ModemStats& s = w.run.end.stats;
        std::printf("  %s, acquisitions %llu, locks lost %llu, wide %d, NCO %+.2f Hz, handovers %llu, drift handovers %llu, "
                    "handbacks %llu, receiver drift retunes %llu, drift limit %llu\n",
                    counts(s).c_str(), static_cast<unsigned long long>(w.acq), static_cast<unsigned long long>(w.lost),
                    w.h.wide ? 1 : 0, w.h.nco_offset_hz, static_cast<unsigned long long>(w.h.handovers),
                    static_cast<unsigned long long>(w.h.drift_handovers), static_cast<unsigned long long>(w.h.handbacks),
                    static_cast<unsigned long long>(w.h.drift_retunes), static_cast<unsigned long long>(w.h.drift_limit));
        for (size_t i = 0; i < w.timeline.size(); i += 6) std::printf("    %s\n", w.timeline[i].c_str());
        const std::string tag = std::string(" [") + dc.name + "]";
        check(w.h.handovers + w.h.drift_handovers > 1 && w.h.drift_handovers >= 8,
              "the engine handed the offset to the oscillator more than once, at least 8 drift handovers (" +
                  std::to_string(w.h.handovers) + " at lock, " + std::to_string(w.h.drift_handovers) + " for drift)" + tag);
        check(w.h.drift_limit == 0, "the receiver never dropped the lock for drifting past its limit" + tag);
        check(!w.h.wide && s.sync_state >= SyncState::Locked,
              "narrow filter and locked at the end (" + counts(s) + ")" + tag);
        check(s.frames_tx > 0 && 10 * s.frames_ok >= 9 * s.frames_tx && s.frames_ok >= 20,
              "at least 0.9 of the frames sent decode, and 20 ok (" + counts(s) + ")" + tag);
        // Measured: QPSK 33 ok, 0 bad of 34; 64-QAM 86 ok, 1 bad of 88.
        check(s.frames_bad <= 3 && s.frames_ok >= 30,
              "at most 3 bad frames, and 30 ok (" + counts(s) + ")" + tag);
    }
}

// A calibration pass-through setup on two channels: carrier 1 on real(1), the
// composite on capture channel 1 (the caller writes the source file).
void fb2PilotSetup(AppState& st, AudioEngineConfig& ec, const std::string& src,
                   const std::string& tap) {
    calCarrier(st, 10.0);
    routingCounts(st, 2, 2);
    st.tx_gain_db = -26.f;
    st.calibration.pilot_injection_percent = 9.0;
    for (uint16_t ch = 0; ch < 2; ++ch) {
        PassThroughEntry e;
        e.capture_ch = ch; e.playback_ch = ch; e.delay_samples = 480;
        st.routing.pass_through.push_back(e);
    }
    st.carrier1_tx_route = realRoute(1);
    st.carrier1_rx_route = realRoute(1);
    ec.papr.enabled = true;
    ec.papr.target_papr_db = 7.0f;
    ec.rx_passband_source_path = src;
    ec.tx_passband_tap_path = tap;
}

// 15j. The tone reference's lifetime (B-08).
void testFixB2ToneRef(QCoreApplication& app) {
    std::printf("\n=== 15j. The calibration tone's reference: lifetime and the pilot ===\n");
    const double fs = 192000.0;
    // Run 1: the device rate changes after the reading and the keying.
    {
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig&) {
            calCarrier(st, 10.0);
            st.tx_gain_db = -26.f;
        }, 9.0,
        {
            {0.5, [](AudioEngine& e, AppState&) { e.startCalibrationTone(0); }},
            {2.0, [](AudioEngine& e, AppState&) { e.setMonitorInjection(10.0); }},
            {3.0, [](AudioEngine& e, AppState&) { e.stopCalibrationTone(); }},
            {4.0, [](AudioEngine&, AppState& st) { st.tx_enabled = true; }},
            {6.0, [](AudioEngine& e, AppState& st) {
                 {
                     std::lock_guard<std::mutex> lk(st.mtx);
                     st.modem.sample_rate = 384000;
                 }
                 e.onConfigChanged();
             }},
        }, nullptr, false);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        size_t void_notes = 0;
        for (const auto& n : r.notices)
            if (n.find("no longer applies") != std::string::npos &&
                n.find("device rate") != std::string::npos) ++void_notes;
        check(void_notes == 1, "run 1: exactly one notice says the tone's reference no longer applies because the device rate changed (" +
                                   std::to_string(void_notes) + ")");
        check(r.end.status.calibration.fs_per_percent == 0.0,
              "run 1: no reference at the end (" + std::to_string(r.end.status.calibration.fs_per_percent) + ")");
        check(r.end.stats.frames_tx == 0, "run 1: nothing is transmitted after the rebuild (" + counts(r.end.stats) + ")");
        check(countNotices(r, "no reference yet") == 1,
              "run 1: one 'no reference yet' notice after it (" + std::to_string(countNotices(r, "no reference yet")) + ")");
    }
    // Run 2: a Stop ends the session the tone was measured in.
    {
        AppState st;
        for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
        AudioEngineConfig ec;
        ec.tone_amplitude = 0.f;
        calCarrier(st, 10.0);
        st.tx_gain_db = -26.f;
        st.tx_enabled = false;
        DataBridge bridge(st);
        AudioEngine eng(st, bridge);
        std::vector<std::string> notices;
        QObject::connect(&eng, &AudioEngine::engineError, &app, [&notices](const QString& m) {
            if (!m.startsWith("The audio monitor is off")) notices.push_back(m.toStdString());
        });
        eng.setEngineConfig(ec);
        if (startSimulated(eng)) {
            driveSim(eng, 3.5, {
                {0.5, [&eng](double) { eng.startCalibrationTone(0); }},
                {2.0, [&eng](double) { eng.setMonitorInjection(10.0); }},
                {3.0, [&eng](double) { eng.stopCalibrationTone(); }},
            });
            const double before = snapshot(st).status.calibration.fs_per_percent;
            check(before > 0.0, "run 2: the reading made a reference before the restart (" + std::to_string(before) + ")");
            eng.shutdown();
            QCoreApplication::processEvents();
            st.tx_enabled = true;
            if (startSimulated(eng)) {
                driveSim(eng, 2.0, {});
                const Snapshot end = snapshot(st);
                check(end.status.calibration.fs_per_percent == 0.0,
                      "run 2: no reference after the restart (" + std::to_string(end.status.calibration.fs_per_percent) + ")");
                check(end.stats.frames_tx == 0, "run 2: nothing is transmitted after the restart (" + counts(end.stats) + ")");
            }
        }
        eng.shutdown();
        QCoreApplication::processEvents();
        for (const auto& n : notices) std::printf("    notice: %s\n", n.c_str());
        size_t none = 0;
        for (const auto& n : notices) if (n.find("no reference yet") != std::string::npos) ++none;
        check(none == 1, "run 2: one 'no reference yet' notice after the restart (" + std::to_string(none) + ")");
    }
    // Run 3: the pilot, first present at 4 s, replaces the tone's reading; a
    // reading while the pilot is the reference is refused.
    {
        const std::string src = outDir() + "/engine_fixb2_src_15j.f32";
        const std::string tap = outDir() + "/engine_fixb2_tap_15j.f32";
        std::remove(tap.c_str());
        std::vector<float> comp = calComposite(12, 0.09, 3e-4, 0.0, 0.0, 0, 13);
        for (size_t i = 0; i < static_cast<size_t>(4.0 * fs) && i < comp.size(); ++i) comp[i] = 0.f;
        check(writeFloats(src, comp), "run 3: the composite source file was written");
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            calCarrier(st, 10.0);
            st.tx_gain_db = -26.f;
            st.calibration.pilot_injection_percent = 10.0;
            st.calibration.spectrum_check = false;
            PassThroughEntry e;
            e.capture_ch = 0; e.playback_ch = 0; e.delay_samples = 480;
            st.routing.pass_through.push_back(e);
            ec.rx_passband_source_path = src;
            ec.tx_passband_tap_path = tap;
        }, 12.0,
        {
            {0.5, [](AudioEngine& e, AppState&) { e.startCalibrationTone(0); }},
            {2.0, [](AudioEngine& e, AppState&) { e.setMonitorInjection(10.0); }},
            {3.0, [](AudioEngine& e, AppState&) { e.stopCalibrationTone(); }},
            {3.5, [](AudioEngine&, AppState& st) { st.tx_enabled = true; }},
            {9.0, [](AudioEngine& e, AppState&) { e.setMonitorInjection(10.0); }},
        }, nullptr, false);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "now sets the injection reference") == 1,
              "run 3: exactly one notice says the pilot now sets the reference (" +
                  std::to_string(countNotices(r, "now sets the injection reference")) + ")");
        const double f = r.end.status.calibration.fs_per_percent;
        check(std::fabs(f / 0.009 - 1.0) <= 0.012,
              "run 3: fs per percent is within 1.2 % of 0.009 at the end (" + std::to_string(f) + ")");
        check(countNotices(r, "already sets") == 1,
              "run 3: a reading at 9 s is refused with one notice (" + std::to_string(countNotices(r, "already sets")) + ")");
    }
}

// 15k. One spectrum policy and the checked entry (B-12).
void testFixB2CheckedEntry(QCoreApplication& app) {
    std::printf("\n=== 15k. The checked entry and the spectrum policy ===\n");
    // Run 1: carrier 1 on the second entry's channel; the pilot is read on its capture channel.
    {
        const std::string src = outDir() + "/engine_fixb2_src_15k.f32";
        const std::string tap = outDir() + "/engine_fixb2_tap_15k.f32";
        std::remove(tap.c_str());
        const std::vector<float> comp = calComposite(12, 0.09, 3e-4, 0.0, 0.0, 0, 13);
        std::vector<float> two(comp.size() * 2, 0.f);
        for (size_t i = 0; i < comp.size(); ++i) two[2 * i + 1] = comp[i];
        check(writeFloats(src, two), "run 1: the two-channel source file was written");
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            fb2PilotSetup(st, ec, src, tap);
        }, 12.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const double f = r.end.status.calibration.fs_per_percent;
        check(std::fabs(f / 0.01 - 1.0) <= 0.012,
              "run 1: fs per percent is within 1.2 % of 0.01, the pilot was read on capture 1 (" + std::to_string(f) + ")");
        check(r.end.stats.frames_tx >= 20, "run 1: the carrier transmitted (" + counts(r.end.stats) + ")");
    }
    // Runs 2 and 3: two carriers on two entries, the check on and off.
    const std::string src = outDir() + "/engine_fixb2_src_15k2.f32";
    const std::string tap = outDir() + "/engine_fixb2_tap_15k2.f32";
    const size_t frames = 5 * 48000;
    const std::vector<float> in = fb1Source(src, frames);
    for (int run = 1; run < 3; ++run) {
        std::remove(tap.c_str());
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            routingCounts(st, 2, 2);
            for (uint16_t ch = 0; ch < 2; ++ch) {
                PassThroughEntry e;
                e.capture_ch = ch; e.playback_ch = ch; e.delay_samples = 480;
                st.routing.pass_through.push_back(e);
            }
            st.carrier1_tx_route = realRoute(0);
            st.carrier1_rx_route = realRoute(0);
            st.carrier2.tx_route = realRoute(1);
            st.carrier2.rx_route = realRoute(1);
            st.calibration.spectrum_check = (run == 1);
            ec.rx_passband_source_path = src;
            ec.tx_passband_tap_path = tap;
        }, 6.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const ModemStats& s1 = r.end.stats;
        const ModemStats& s2 = r.end.status.carrier2.stats;
        if (run == 1) {
            check(countNotices(r, "but the spectrum check and the pilot read capture channel") == 1,
                  "run 2 (check on): exactly one notice says the check and the pilot read another capture channel (" +
                      std::to_string(countNotices(r, "but the spectrum check and the pilot read capture channel")) + ")");
            check(s1.frames_tx == 0 && s2.frames_tx == 0,
                  "run 2: neither carrier is keyed (" + counts(s1) + "; " + counts(s2) + ")");
            const std::vector<float> t = readFloats(tap);
            check(t.size() >= 2 * frames && fb1Exact(t, 2, in, 2, 480, 480, frames),
                  "run 2: tap channel 0 is the source delayed by 480, bit for bit");
        } else {
            check(countNotices(r, "but the spectrum check and the pilot read capture channel") == 0,
                  "run 3 (check off): no such notice");
            check(s1.frames_tx > 0 && s2.frames_tx > 0,
                  "run 3: both carriers transmit (" + counts(s1) + "; " + counts(s2) + ")");
        }
    }
    // Run 4: a tone reference on carrier 1's route does not set carrier 2's level.
    {
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig&) {
            twoCarrierSetup(st);
            routingCounts(st, 2, 2);
            st.carrier1_tx_route = realRoute(0);
            st.carrier1_rx_route = realRoute(0);
            st.carrier2.tx_route = realRoute(1);
            st.carrier2.rx_route = realRoute(1);
            st.carrier1_injection_percent = 10.0;
            st.carrier2.injection_percent = 5.0;
        }, 8.0,
        {
            {0.5, [](AudioEngine& e, AppState&) { e.startCalibrationTone(0); }},
            {2.0, [](AudioEngine& e, AppState&) { e.setMonitorInjection(10.0); }},
            {3.0, [](AudioEngine& e, AppState&) { e.stopCalibrationTone(); }},
            {4.0, [](AudioEngine&, AppState& st) { st.tx_enabled = true; }},
        }, nullptr, false);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "was measured on") == 1,
              "run 4: carrier 2's injection is held with one notice that names the route the reference was measured on (" +
                  std::to_string(countNotices(r, "was measured on")) + ")");
        check(r.end.status.carrier2.stats.frames_tx == 0 && r.end.stats.frames_tx > 0,
              "run 4: carrier 2 sends nothing, carrier 1 transmits (" + counts(r.end.stats) + "; " +
                  counts(r.end.status.carrier2.stats) + ")");
    }
}

// 15l. An automatic rate of 0 at the start is retried (B-09).
void testFixB2RateRetry(QCoreApplication& app) {
    std::printf("\n=== 15l. An automatic rate of 0 at the start is retried ===\n");
    uint64_t builds = 0;
    AudioEngineConfig later;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        st.device_rate_automatic = true;
        st.modem.sample_rate = 48000;
        ec.use_hw_audio = false;
        ec.test_rate_lists = true;
        ec.test_playback_rates = {};
        ec.test_capture_rates = {};
        later = ec;
        later.test_playback_rates = {48000};
        later.test_capture_rates = {48000};
    }, 6.0,
    {
        {1.0, [&](AudioEngine& e, AppState&) { e.setEngineConfig(later); }},
        // The rebuild the retry asks for is queued to the engine thread and
        // runs when the next batch of ticks is handed to it.
        {2.0, [](AudioEngine&, AppState&) {}},
        {3.0, [](AudioEngine&, AppState&) {}},
        {4.0, [](AudioEngine&, AppState&) {}},
    }, [&](AudioEngine& e) { builds = e.dspBuildCount(); });
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    check(countNotices(r, "Neither the playback nor the capture device reports a sample rate") == 1,
          "exactly one notice says no device reports a rate (" +
              std::to_string(countNotices(r, "Neither the playback nor the capture device reports a sample rate")) + ")");
    check(countNotices(r, "now give an automatic rate of 48000 Hz") == 1,
          "exactly one notice says the devices now give 48000 Hz (" +
              std::to_string(countNotices(r, "now give an automatic rate of 48000 Hz")) + ")");
    check(builds == 2, "two DSP builds (" + std::to_string(builds) + ")");
    check(r.end.stats.frames_tx > 0, "the carrier transmits after the retry (" + counts(r.end.stats) + ")");
}

// 15m. An automatic rate below the OFDM rate (the channel preset's case).
void testFixB2RateBelowOfdm(QCoreApplication& app) {
    std::printf("\n=== 15m. An automatic rate below the OFDM rate ===\n");
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        st.device_rate_automatic = true;
        st.modem.sample_rate = 192000;
        st.ofdm.sample_rate = 192000;
        ec.use_hw_audio = false;
        ec.test_rate_lists = true;
        ec.test_playback_rates = {48000};
        ec.test_capture_rates = {48000};
    }, 3.0, {});
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    check(countNotices(r, "above the device rate of 48000 Hz that the devices give automatically") == 1,
          "exactly one notice says the OFDM rate is above the automatic device rate (" +
              std::to_string(countNotices(r, "above the device rate of 48000 Hz that the devices give automatically")) + ")");
    check(r.end.stats.frames_tx == 0, "nothing is transmitted (" + counts(r.end.stats) + ")");
}

// 15o. Two one-sided I/Q carriers on one pair: each is mixed to the center of
// its own band, the neighbor rule keeps them apart, and both decode. The plans
// are the planner's own (the test asks it, so the figures follow it).
void testFixB2IqPair(QCoreApplication& app) {
    std::printf("\n=== 15o. Two one-sided I/Q carriers on one pair ===\n");
    CarrierSpec s1, s2;
    s1.segments.push_back({-9000.0, -3000.0});
    s2.segments.push_back({3000.0, 9000.0});
    for (CarrierSpec* s : {&s1, &s2}) {
        s->subcarrier_spacing_hz = 93.75;
        s->cp_duration_s = 0.005;
        s->route = CarrierRoute::IQPair;
    }
    const CarrierPlan p1 = derivePlan(48000, s1);
    const CarrierPlan p2 = derivePlan(48000, s2);
    check(p1.ok && p2.ok, "the two plans derive (" + p1.refusal + p2.refusal + ")");
    check(p1.center_hz == -6000.0 && p2.center_hz == 6000.0,
          "each band is centered on its own band (" + std::to_string(p1.center_hz) + ", " +
              std::to_string(p2.center_hz) + ")");
    check(validateCarriers({p1, p2}, {1, 1}).empty(),
          "the planner accepts the two on one pair ('" + validateCarriers({p1, p2}, {1, 1}) + "')");
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        iqPlanSetup(st);
        gw::detail::applyPlanNumerology(st.ofdm, p1.ofdm);
        st.plan1 = s1;
        st.modem.center_freq = static_cast<float>(p1.center_hz);
        st.stream_configs[1] = st.stream_configs[0];
        st.stream_configs[1].enabled = true;
        toneStreams(st);
        st.carrier2.enabled = true;
        st.carrier2.ofdm = st.ofdm;
        gw::detail::applyPlanNumerology(st.carrier2.ofdm, p2.ofdm);
        st.carrier2.frame = st.frame;
        st.carrier2.center_hz = p2.center_hz;
        st.carrier2.plan = s2;
        st.carrier2.stream_mask = 1u << 1;
        st.carrier2.tx_route = iqRoute(0, 1);
        st.carrier2.rx_route = iqRoute(0, 1);   // the same pair, the same order
        ec.loopback_channel.snr_db = 30.0;
    }, 10.0, {});
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const ModemStats& m1 = r.end.stats;
    const CarrierReadout& c2 = r.end.status.carrier2;
    std::printf("  carrier 1: %s\n  carrier 2: %s\n", counts(m1).c_str(), counts(c2.stats).c_str());
    check(countNotices(r, "share one I/Q pair") == 0 && countNotices(r, "Neither carrier") == 0,
          "no notice refuses the pair");
    check(m1.sync_state >= SyncState::Locked && m1.frames_bad == 0 && m1.frames_ok >= 10,
          "carrier 1 locks and decodes on the shared pair (" + counts(m1) + ")");
    check(c2.running && c2.stats.sync_state >= SyncState::Locked && c2.stats.frames_bad == 0 &&
              c2.stats.frames_ok >= 10,
          "carrier 2 locks and decodes on the shared pair (" + counts(c2.stats) + ")");
}

// Tones every `step_hz` from `low_hz` to `high_hz` with random phases: a flat
// band of noise added to `x`, without a filter.
void addBandNoise(std::vector<float>& x, double fs, double low_hz, double high_hz,
                  double step_hz, double amp, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> ph(0.0, 6.283185307179586);
    for (double f = low_hz; f <= high_hz; f += step_hz) {
        const double w = 6.283185307179586 * f / fs;
        double zr = std::cos(ph(rng)), zi = std::sin(ph(rng));
        const double cr = std::cos(w), ci = std::sin(w);
        for (size_t i = 0; i < x.size(); ++i) {
            x[i] += static_cast<float>(amp * zr);
            const double nr = zr * cr - zi * ci;
            zi = zr * ci + zi * cr;
            zr = nr;
            if ((i & 4095u) == 4095u) {
                const double m = std::sqrt(zr * zr + zi * zi);
                zr /= m;
                zi /= m;
            }
        }
    }
}

// 15p. A signal that fills carrier 1's segment and its guards, but not the
// reference stretch beside them, is refused at key-up (13b's setup).
void testFixB2ReferenceBand(QCoreApplication& app) {
    std::printf("\n=== 15p. The spectrum check's reference band ===\n");
    const double fs = 192000.0;
    const size_t secs = 10;
    const std::string src = outDir() + "/engine_fixb2_src_15p.f32";
    const std::string tap = outDir() + "/engine_fixb2_tap_15p.f32";
    std::remove(tap.c_str());
    std::vector<float> comp = calComposite(secs, 0.09, 3e-4, 0.0, 0.0, 0, 14);
    // The carrier (67000 Hz, 5 kHz wide, spacing 187.5 Hz): its segment, the
    // guards of 4 spacings, and 200 Hz more each side.
    AppState probe;
    calCarrier(probe, 10.0);
    const BandEdges e = occupiedBandEdgesHz(probe.ofdm);
    const double guard = kSpectrumGuardSpacings * probe.ofdm.subcarrierSpacing();
    const double lo = 67000.0 + e.low_hz - guard - 200.0, hi = 67000.0 + e.high_hz + guard + 200.0;
    addBandNoise(comp, fs, lo, hi, 50.0, 2e-4, 5);
    std::printf("  noise from %.0f to %.0f Hz (segment %.0f to %.0f, guard %.1f Hz)\n", lo, hi,
                67000.0 + e.low_hz, 67000.0 + e.high_hz, guard);
    check(writeFloats(src, comp), "the composite source file was written");
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        calCarrier(st, 10.0);
        st.calibration.pilot_injection_percent = 9.0;
        PassThroughEntry pe;
        pe.capture_ch = 0; pe.playback_ch = 0; pe.delay_samples = 480;
        st.routing.pass_through.push_back(pe);
        ec.rx_passband_source_path = src;
        ec.tx_passband_tap_path = tap;
    }, static_cast<double>(secs), {});
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    check(countNotices(r, "is not keyed: segment") == 1,
          "exactly one 'is not keyed: segment' notice (" +
              std::to_string(countNotices(r, "is not keyed: segment")) + ")");
    check(r.end.stats.frames_tx == 0, "no frame was transmitted (" + counts(r.end.stats) + ")");
}

// 16a. Two I/Q carriers on two different pairs each have a baseband of their
// own: the filter planner must not take one for the other's neighbor. Both
// run and decode through the four-channel loopback; the same two on one pair
// are 15o.
void testFixDIqPairs(QCoreApplication& app) {
    std::printf("\n=== 16a. Two I/Q carriers on pairs (0,1) and (2,3) ===\n");
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        iqPlanSetup(st);
        routingCounts(st, 4, 4);
        st.stream_configs[1] = st.stream_configs[0];
        st.stream_configs[1].enabled = true;
        toneStreams(st);
        const CarrierSpec s2 = *st.plan1;
        const CarrierPlan p2 = derivePlan(st.modem.sample_rate, s2);
        check(p2.ok, "the second plan derives (" + p2.refusal + ")");
        st.carrier2.enabled = true;
        st.carrier2.ofdm = st.ofdm;
        gw::detail::applyPlanNumerology(st.carrier2.ofdm, p2.ofdm);
        st.carrier2.frame = st.frame;
        st.carrier2.center_hz = p2.center_hz;
        st.carrier2.plan = s2;
        st.carrier2.stream_mask = 1u << 1;
        st.carrier2.tx_route = iqRoute(2, 3);
        st.carrier2.rx_route = iqRoute(2, 3);
        ec.loopback_channel.snr_db = 30.0;
    }, 8.0, {});
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const ModemStats& s1 = r.end.stats;
    const CarrierReadout& c2 = r.end.status.carrier2;
    std::printf("  carrier 1: %s\n  carrier 2: %s\n", counts(s1).c_str(), counts(c2.stats).c_str());
    check(s1.sync_state >= SyncState::Locked && s1.frames_bad == 0 && s1.frames_ok >= 20,
          "carrier 1 locks on pair (0,1): no bad frame, at least 20 ok (" + counts(s1) + ")");
    check(c2.running && c2.stats.sync_state >= SyncState::Locked &&
              c2.stats.frames_bad == 0 && c2.stats.frames_ok >= 20,
          "carrier 2 locks on pair (2,3): no bad frame, at least 20 ok (" + counts(c2.stats) + ")");
    // The two notices are the stream-rate remark of toneStreams; a refusal
    // sentence says neither carrier transmits.
    check(countNotices(r, "Neither carrier") == 0 && countNotices(r, "cannot") == 0 &&
              countNotices(r, "neighbor") == 0,
          "no notice refuses a carrier");
}

// 16b. A wide SCA carrier (61 to 93 kHz) on a composite that has the pilot and
// RDS: with a pilot configured the reference band never lies below 60 kHz
// (program: L+R, pilot, L-R, RDS), so the check does not report the program as
// a guard of the carrier, and the carrier keys.
void testFixDReferenceBand(QCoreApplication& app) {
    std::printf("\n=== 16b. Reference band of a carrier at 61 to 93 kHz, pilot configured ===\n");
    const double fs = 192000.0;
    const size_t secs = 8;
    const std::string src = outDir() + "/engine_fixd_src_16b.f32";
    std::vector<float> comp = calComposite(secs, 0.09, 3e-4, 0.0, 0.0, 0, 21);
    // RDS-like noise at 57 kHz plus or minus 1.4 kHz.
    addBandNoise(comp, fs, 55600.0, 58400.0, 50.0, 2e-3, 9);
    check(writeFloats(src, comp), "the composite source file was written");
    std::vector<SpectrumBand> bands;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        calCarrier(st, 0.0);
        st.calibration.pilot_injection_percent = 9.0;
        st.modem.center_freq = 77000.f;
        st.modem.signal_bw   = 32000.f;
        st.ofdm.sample_rate  = 96000;
        st.ofdm.target_bw_hz = 32000.f;
        st.ofdm.fft_size     = 512;
        setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
        PassThroughEntry pe;
        pe.capture_ch = 0; pe.playback_ch = 0; pe.delay_samples = 480;
        st.routing.pass_through.push_back(pe);
        ec.rx_passband_source_path = src;
    }, static_cast<double>(secs), {}, [&](AudioEngine& e) { bands = e.spectrumBandsForTest(); });
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const CalibrationReadout& cal = r.end.status.calibration;
    std::printf("  carrier 1: %s; spectrum checked %d clear %d: %s\n", counts(r.end.stats).c_str(),
                cal.spectrum_checked ? 1 : 0, cal.spectrum_clear ? 1 : 0, cal.spectrum_result.c_str());
    size_t refs = 0;
    bool above_program = true;
    double guard_bins_hz = 0.0, ref_hz = 0.0;
    for (const SpectrumBand& b : bands) {
        std::printf("    band %.1f to %.1f Hz (%s)\n", b.low_hz, b.high_hz,
                    b.kind == SpectrumBandKind::Segment ? "segment" : "guard or reference");
        if (b.kind != SpectrumBandKind::Guard) continue;
        guard_bins_hz += b.high_hz - b.low_hz;
        // The guards next to the segment (60.25 to 61 and 93 to 93.75 kHz)
        // touch it; a reference band does not.
        bool touches = false;
        for (const SpectrumBand& g : bands)
            if (g.kind == SpectrumBandKind::Segment &&
                (b.high_hz == g.low_hz || b.low_hz == g.high_hz)) touches = true;
        if (touches) continue;
        ++refs;
        ref_hz += b.high_hz - b.low_hz;
        if (b.low_hz < 60000.0) above_program = false;
    }
    check(refs == 1, "one reference band was placed (" + std::to_string(refs) + ")");
    check(above_program, "the reference band lies at or above 60 kHz");
    check(ref_hz * 2.0 <= guard_bins_hz + 1e-6,
          "the reference band holds at most half of the floor's bandwidth");
    check(countNotices(r, "The guard") == 0, "no guard note (" +
                                                  std::to_string(countNotices(r, "The guard")) + ")");
    check(cal.spectrum_checked && cal.spectrum_clear, "the check ran and read clear");
    check(r.end.stats.frames_tx > 0, "the carrier keyed (" + counts(r.end.stats) + ")");
}

// 16c. After a soft rebuild the old unit peak is the provisional level only
// when what sets the peak is unchanged. Switching the peak reducer off moves
// the peak (0.24 dB measured on this plan), so the carrier is held until the
// new figure exists; an AMC step does not move it and keeps transmitting
// (15h). The new measurement is held on its worker to see the gap.
void testFixDPeakMoved(QCoreApplication& app) {
    std::printf("\n=== 16c. A soft rebuild that moves the unit peak holds the carrier ===\n");
    const size_t secs = 12;
    const std::string src = outDir() + "/engine_fixd_src_16c.f32";
    const std::vector<float> comp = calComposite(secs, 0.09, 3e-4, 0.0, 0.0, 0, 13);
    check(writeFloats(src, comp), "the composite source file was written");
    double p_before = 0.0, p_held = -1.0, p_after = 0.0;
    uint64_t tx_a = 0, tx_b = 0, tx_c = 0;
    AudioEngineConfig ec_off;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        calCarrier(st, 10.0);
        st.tx_gain_db = -26.f;
        st.calibration.pilot_injection_percent = 9.0;
        PassThroughEntry e;
        e.capture_ch = 0; e.playback_ch = 0; e.delay_samples = 480;
        st.routing.pass_through.push_back(e);
        ec.papr.enabled = true;
        ec.papr.target_papr_db = 7.0f;
        ec.rx_passband_source_path = src;
        ec_off = ec;
        ec_off.papr.enabled = false;
    }, 10.0, {
        {5.0, [&](AudioEngine& e, AppState& st) {
             p_before = e.carrierUnitPeak(0);
             tx_a = snapshot(st).stats.frames_tx;
             e.holdUnitPeaksForTest(true);
             e.setEngineConfig(ec_off);
             e.onConfigChanged();
         }},
        {5.5, [&](AudioEngine& e, AppState& st) {
             p_held = e.carrierUnitPeak(0);
             tx_b = snapshot(st).stats.frames_tx;
         }},
        {6.5, [&](AudioEngine& e, AppState& st) {
             if (snapshot(st).stats.frames_tx != tx_b) tx_b = ~uint64_t{0};
             e.holdUnitPeaksForTest(false);
             const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(60);
             while (e.carrierUnitPeak(0) == 0.0 && std::chrono::steady_clock::now() < limit) {
                 (void)e.runSimulatedTicks(1);
                 std::this_thread::sleep_for(std::chrono::milliseconds(10));
             }
             p_after = e.carrierUnitPeak(0);
             tx_c = snapshot(st).stats.frames_tx;
         }},
    });
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    std::printf("  unit peak before %.5f, held %.5f, after %.5f; frames %llu, %llu, then %llu, at the end %llu\n",
                p_before, p_held, p_after, static_cast<unsigned long long>(tx_a),
                static_cast<unsigned long long>(tx_b), static_cast<unsigned long long>(tx_c),
                static_cast<unsigned long long>(r.end.stats.frames_tx));
    check(p_before > 0.0, "the carrier had a unit peak before the edit");
    check(p_held == 0.0, "the peak reducer switched off moved the peak: the old figure is not kept");
    check(tx_b != ~uint64_t{0}, "no frame went out between the rebuild and the new figure");
    check(p_after > 0.0 && std::fabs(peakDb(p_after, p_before)) >= 0.1,
          "the new figure differs from the old by at least 0.1 dB (measured 0.24 dB)");
    check(r.end.stats.frames_tx >= tx_c + 5,
          "the carrier transmits again once the new figure exists (" + counts(r.end.stats) + ")");
}

// 16d. The I/Q DC tracker. A carrier that straddles 0 Hz (93.75 Hz spacing,
// nearest used subcarrier 93.75 Hz from the tuned frequency) asks the router
// for a tracker cutoff of one eighth of that distance, whatever the user's DC
// blocker setting is: the setting is for real routes. A 20 Hz setting used to
// refuse 1024-QAM at the start; it must not any more.
void testFixDDcBlocker(QCoreApplication& app) {
    std::printf("\n=== 16d. I/Q DC tracker cutoff from the plan ===\n");
    {
        CarrierSpec s;
        s.segments.push_back({-3000.0, 3000.0});
        s.subcarrier_spacing_hz = 93.75;
        s.cp_duration_s = 0.0025;
        s.route = CarrierRoute::IQPair;
        const CarrierPlan p = derivePlan(48000, s);
        const double want = iqDcTrackerCutoffHz(iqNearestUsedHz(p));
        char m[200];
        std::snprintf(m, sizeof(m), "the plan's tracker cutoff is %.4f Hz (one eighth of the nearest "
                      "used subcarrier, %.2f Hz)", iqDcTrackerCutoffHz(p), iqNearestUsedHz(p));
        check(p.ok && iqNearestUsedHz(p) == 93.75 && iqDcTrackerCutoffHz(p) == want &&
                  std::fabs(want - 93.75 / 8.0) < 1e-9, m);
    }
    auto run = [&](float cutoff, Modulation mod, FECRate fec) {
        return runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            iqPlanSetup(st);
            st.modem.enable_dc_blocker = true;
            st.modem.dc_blocker_cutoff_hz = cutoff;
            setModcod(st, mod, fec);
            ec.loopback_channel.snr_db = 45.0;
        }, 6.0, {});
    };
    for (const float cutoff : {5.f, 20.f}) {
        const Run r = run(cutoff, Modulation::QAM1024, FECRate::Rate_8_9);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        char m[200];
        std::snprintf(m, sizeof(m), "1024-QAM 8/9 with the user's cutoff at %.0f Hz: no DC blocker "
                      "sentence", static_cast<double>(cutoff));
        check(countNotices(r, "DC blocker") == 0 && countNotices(r, "Neither carrier") == 0, m);
        std::snprintf(m, sizeof(m), "1024-QAM 8/9 at %.0f Hz: the carrier transmits and decodes (%s)",
                      static_cast<double>(cutoff), counts(r.end.stats).c_str());
        check(r.end.stats.frames_tx > 0 && r.end.stats.frames_ok > 0 && r.end.stats.frames_bad == 0, m);
    }
}

// 17. The planner's inputs and the engine's use of them: the preamble floor
// mode, the neighbor rejection from the highest mode, the adaptive ladder's cap.

namespace {

std::vector<int> everyUnrepeatedLinkMode() {
    std::vector<int> m;
    for (int i = 0; i < static_cast<int>(kLinkModeCapacity); ++i) {
        const LinkMode* lm = linkMode(static_cast<uint8_t>(i));
        if (lm && lm->repeat == 1) m.push_back(i);
    }
    return m;
}

std::string linkModeLabel(int mode) {
    const LinkMode* lm = linkMode(static_cast<uint8_t>(mode));
    return lm ? std::string(modulationName(lm->mod)) + " " + fecRateName(lm->rate) : std::string("?");
}

CarrierSpec realBand(double lo, double hi) {
    CarrierSpec s;
    s.segments.push_back({lo, hi});
    s.subcarrier_spacing_hz = 93.75;
    s.cp_duration_s = 0.0025;
    s.route = CarrierRoute::RealIF;
    return s;
}

// Two planned real-IF carriers on a 48 kHz device, both at QPSK 1/2.
void plannedPairSetup(AppState& st, const CarrierSpec& s1, const CarrierSpec& s2) {
    defaultSeamSetup(st);
    st.device_rate_automatic = false;
    st.modem.sample_rate = 48000;
    const CarrierPlan p1 = derivePlan(48000, s1);
    const CarrierPlan p2 = derivePlan(48000, s2);
    check(p1.ok && p2.ok, "the two plans derive (" + p1.refusal + p2.refusal + ")");
    gw::detail::applyPlanNumerology(st.ofdm, p1.ofdm);
    st.modem.center_freq = static_cast<float>(p1.center_hz);
    st.modem.signal_bw = 0.f;
    st.ofdm.target_bw_hz = st.modem.signal_bw;
    st.plan1 = s1;
    setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
    st.stream_configs[1] = st.stream_configs[0];
    st.stream_configs[1].enabled = true;
    toneStreams(st);
    st.carrier2.enabled = true;
    st.carrier2.ofdm = st.ofdm;
    gw::detail::applyPlanNumerology(st.carrier2.ofdm, p2.ofdm);
    st.carrier2.ofdm.modulation = Modulation::QPSK;
    st.carrier2.frame = st.frame;
    st.carrier2.frame.fec_rate = FECRate::Rate_1_2;
    st.carrier2.center_hz = p2.center_hz;
    st.carrier2.plan = s2;
    st.carrier2.stream_mask = 1u << 1;
}

// The first gap (multiples of one spacing) at which carrier 1, an adaptive
// carrier over every mode, is accepted next to a fixed QPSK 1/2 carrier 2 and
// capped between QPSK 1/2 and its highest mode. The planner decides.
bool findCappedGap(double& gap, int& cap_mode, int& top_mode) {
    const std::vector<int> all = everyUnrepeatedLinkMode();
    const int qpsk = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    for (double g = 0.0; g <= 12000.0; g += 93.75) {
        CarrierSpec a = realBand(5000.0, 10000.0), b = realBand(10000.0 + g, 15000.0 + g);
        a.modes = all;
        a.cap_modes = true;
        b.modes = {qpsk};
        std::vector<CarrierPlan> plans = {withReceiverPullIn(derivePlan(48000, a)), withReceiverPullIn(derivePlan(48000, b))};
        if (!plans[0].ok || !plans[1].ok) continue;
        if (!validateCarriersCapped(plans).empty()) continue;
        const int mx = plans[0].max_mode_supported;
        const int hi = plans[0].highest_mode;
        if (mx >= 0 && hi >= 0 &&
            linkModeRequiredEsN0DbByIndex(mx) >= linkModeRequiredEsN0DbByIndex(qpsk) - 1e-9 &&
            linkModeRequiredEsN0DbByIndex(mx) + 1e-9 < linkModeRequiredEsN0DbByIndex(hi)) {
            gap = g;
            cap_mode = mx;
            top_mode = hi;
            return true;
        }
    }
    return false;
}

}  // namespace

// 17a. The preamble's long-symbol count follows the carrier's most robust mode,
// on both ends (the engine builds one configuration for a carrier): a fixed
// carrier at its own mode, VCM at its lowest slot, adaptive modulation at the
// lowest rung of the ladder. The carriers loop back with that count.
void testPreambleFloorMode(QCoreApplication& app) {
    std::printf("\n=== 17a. Preamble long symbols from the most robust mode ===\n");
    const int bpsk14 = linkModeFor(Modulation::BPSK, FECRate::Rate_1_4);
    const int qpsk12 = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    check(bpsk14 >= 0 && qpsk12 >= 0, "the table has BPSK 1/4 and QPSK 1/2");
    const CarrierSpec spec = realBand(8000.0, 11000.0);
    const CarrierPlan p = derivePlan(48000, spec);
    check(p.ok, "the plan derives (" + p.refusal + ")");
    size_t n_data = 0;
    try {
        n_data = computeAllocation(p.ofdm).dataCount();
    } catch (const std::exception& e) {
        check(false, std::string("the allocation: ") + e.what());
    }
    const unsigned k_low = linkPreambleLongSymsFor(static_cast<uint8_t>(bpsk14), n_data);
    const unsigned k_q = linkPreambleLongSymsFor(static_cast<uint8_t>(qpsk12), n_data);
    std::printf("  %zu data carriers: BPSK 1/4 floor gives %u long symbols, QPSK 1/2 gives %u\n",
                n_data, k_low, k_q);
    check(k_low > 2, "a low floor mode has more than 2 long symbols (" + std::to_string(k_low) + ")");
    struct Case { const char* name; Modulation mod; FECRate fec; bool amc, vcm; unsigned want; };
    const Case cases[] = {
        {"fixed BPSK 1/4", Modulation::BPSK, FECRate::Rate_1_4, false, false, k_low},
        {"fixed QPSK 1/2", Modulation::QPSK, FECRate::Rate_1_2, false, false, k_q},
        {"VCM slots QPSK 1/2 and BPSK 1/4", Modulation::QPSK, FECRate::Rate_1_2, false, true, k_low},
        {"adaptive modulation, from QPSK 1/2", Modulation::QPSK, FECRate::Rate_1_2, true, false, k_low},
    };
    for (const Case& c : cases) {
        unsigned got = 0;
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            defaultSeamSetup(st);
            st.device_rate_automatic = false;
            st.modem.sample_rate = 48000;
            gw::detail::applyPlanNumerology(st.ofdm, p.ofdm);
            st.modem.center_freq = static_cast<float>(p.center_hz);
            st.modem.signal_bw = 0.f;
            st.ofdm.target_bw_hz = st.modem.signal_bw;
            st.plan1 = spec;
            setModcod(st, c.mod, c.fec);
            toneStreams(st);
            ec.loopback_channel.snr_db = 30.0;
            ec.use_amc = c.amc;
            if (c.vcm) {
                ec.vcm.enabled = true;
                ec.vcm.num_slots = 2;
                ec.vcm.entries[0].modulation = Modulation::QPSK;
                ec.vcm.entries[0].fec_rate = FECRate::Rate_1_2;
                ec.vcm.entries[1].modulation = Modulation::BPSK;
                ec.vcm.entries[1].fec_rate = FECRate::Rate_1_4;
            }
        }, 14.0, {}, [&](AudioEngine& e) { got = e.carrierPreambleLongSyms(0); });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        std::printf("  %s: %u long symbols; %s\n", c.name, got, counts(r.end.stats).c_str());
        check(got == c.want, std::string(c.name) + ": the carrier was built with " +
                                 std::to_string(c.want) + " long symbols (got " + std::to_string(got) + ")");
        check(r.end.stats.sync_state >= SyncState::Locked && r.end.stats.frames_ok >= 3 &&
                  r.end.stats.frames_bad == 0,
              std::string(c.name) + ": loops back, locked, no bad frame (" + counts(r.end.stats) + ")");
    }
}

// 17b. A neighbor too close for the highest mode: the adaptive ladder stops at
// the highest mode the filter supports, with one notice that names the limit;
// a VCM slot or a fixed mode above it is refused at the start with the
// planner's own sentence.
void testAmcCap(QCoreApplication& app) {
    std::printf("\n=== 17b. The neighbor's rejection caps the ladder; VCM and fixed modes are refused ===\n");
    double gap = 0.0;
    int cap_mode = -1, top_mode = -1;
    const bool found = findCappedGap(gap, cap_mode, top_mode);
    check(found, "the planner caps an adaptive carrier next to a QPSK 1/2 neighbor at some gap");
    if (!found) return;
    const std::string cap_name = linkModeLabel(cap_mode);
    std::printf("  gap %.2f Hz: the planner supports up to %s, not %s\n", gap, cap_name.c_str(),
                linkModeLabel(top_mode).c_str());
    const CarrierSpec s1 = realBand(5000.0, 10000.0);
    const CarrierSpec s2 = realBand(10000.0 + gap, 15000.0 + gap);
    {
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            plannedPairSetup(st, s1, s2);
            ec.use_amc = true;
            ec.loopback_channel.snr_db = 40.0;
        }, 18.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "the ladder stops at") == 1,
              "one notice says the ladder stops (" +
                  std::to_string(countNotices(r, "the ladder stops at")) + ")");
        check(countNotices(r, "Neither carrier") == 0, "no refusal");
        const std::string end = std::string(modulationName(r.end.modulation)) + " " + fecRateName(r.end.fec);
        std::printf("  carrier 1 ended at %s; %s\n", end.c_str(), counts(r.end.stats).c_str());
        const int end_mode = linkModeFor(r.end.modulation, r.end.fec);
        check(end_mode >= 0 && linkModeRequiredEsN0DbByIndex(end_mode) <=
                                   linkModeRequiredEsN0DbByIndex(cap_mode) + 1e-9,
              "carrier 1 never rises above the cap (" + end + ", cap " + cap_name + ")");
        check(r.end.stats.sync_state >= SyncState::Locked && r.end.stats.frames_ok >= 10 &&
                  r.end.stats.frames_bad == 0,
              "carrier 1 decodes (" + counts(r.end.stats) + ")");
    }
    {
        // The same pair with a VCM slot above the cap: refused.
        CarrierSpec a = s1, b = s2;
        const int hi = top_mode;
        a.modes = {linkModeFor(Modulation::QPSK, FECRate::Rate_1_2), hi};
        b.modes = {linkModeFor(Modulation::QPSK, FECRate::Rate_1_2)};
        std::vector<CarrierPlan> plans = {withReceiverPullIn(derivePlan(48000, a)), withReceiverPullIn(derivePlan(48000, b))};
        const std::string planner = plans[0].ok && plans[1].ok ? validateCarriers(plans) : plans[0].refusal;
        check(!planner.empty(), "the planner refuses a VCM slot of " + linkModeLabel(hi) + " at that gap");
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            plannedPairSetup(st, s1, s2);
            ec.vcm.enabled = true;
            ec.vcm.num_slots = 2;
            ec.vcm.entries[0].modulation = Modulation::QPSK;
            ec.vcm.entries[0].fec_rate = FECRate::Rate_1_2;
            ec.vcm.entries[1].modulation = linkMode(static_cast<uint8_t>(hi))->mod;
            ec.vcm.entries[1].fec_rate = linkMode(static_cast<uint8_t>(hi))->rate;
            ec.loopback_channel.snr_db = 40.0;
        }, 4.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "Neither carrier") == 1 && countNotices(r, planner.c_str()) == 1,
              "VCM above the cap: one refusal, with the planner's sentence");
        check(r.end.stats.frames_tx == 0, "VCM above the cap: nothing is transmitted (" + counts(r.end.stats) + ")");
    }
    {
        // A fixed mode above the cap: refused the same way.
        const int hi = top_mode;
        CarrierSpec a = s1, b = s2;
        a.modes = {hi};
        b.modes = {linkModeFor(Modulation::QPSK, FECRate::Rate_1_2)};
        std::vector<CarrierPlan> plans = {withReceiverPullIn(derivePlan(48000, a)), withReceiverPullIn(derivePlan(48000, b))};
        const std::string planner = plans[0].ok && plans[1].ok ? validateCarriers(plans) : plans[0].refusal;
        check(!planner.empty(), "the planner refuses a fixed " + linkModeLabel(hi) + " at that gap");
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            plannedPairSetup(st, s1, s2);
            setModcod(st, linkMode(static_cast<uint8_t>(hi))->mod, linkMode(static_cast<uint8_t>(hi))->rate);
            ec.loopback_channel.snr_db = 40.0;
        }, 4.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "Neither carrier") == 1 && countNotices(r, planner.c_str()) == 1,
              "a fixed mode above the cap: one refusal, with the planner's sentence");
        check(r.end.stats.frames_tx == 0, "a fixed mode above the cap: nothing is transmitted (" +
                                              counts(r.end.stats) + ")");
    }
}

void testPlannerInputs(QCoreApplication& app) {
    testPreambleFloorMode(app);
    testAmcCap(app);
}

void testFixB2(QCoreApplication& app) {
    testFixB2Blocked(app);
    testFixB2Amc(app);
    testFixB2OneCarrierAmc(app);
    testFixB2UnitPeak(app);
    testFixB2Drift(app);
    testFixB2ToneRef(app);
    testFixB2CheckedEntry(app);
    testFixB2RateRetry(app);
    testFixB2RateBelowOfdm(app);
    testFixB2IqPair(app);
    testFixB2ReferenceBand(app);
    testFixDIqPairs(app);
    testFixDReferenceBand(app);
    testFixDPeakMoved(app);
    testFixDDcBlocker(app);
    testPlannerInputs(app);
}

void testBurstCases(QCoreApplication& app) {
    testBurstStart(app);
    testWideOffset(app);
    testSquelchOffFirstFrame(app);
}

void testRouting(QCoreApplication& app) {
    testLegacyDevice(app);
    testPassThroughExact(app);
    testCaptureChannelsIndependent(app);
    testIqRoute(app);
    testFullScale(app);
    testPassThroughWithCarrier(app);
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
    if (argc > 1 && std::string(argv[1]) == "overlap") {
        testOverlapRefused(app);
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
    if (argc > 1 && std::string(argv[1]) == "channelizer") {
        testChannelizerCases(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && (std::string(argv[1]) == "channelizer-a" || std::string(argv[1]) == "channelizer-c")) {
        if (std::string(argv[1]) == "channelizer-a") testChannelizerPlanned(app);
        else testChannelizerNeighbor(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "fixd") {
        testFixDIqPairs(app);
        testFixDReferenceBand(app);
        testFixDPeakMoved(app);
        testFixDDcBlocker(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "planner") {
        testPlannerInputs(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed ? 1 : 0;
    }
    if (argc > 1 && std::string(argv[1]) == "rate") {
        testAutomaticRate(app);
        testAutomaticRateExclusive(app);
        testHighDeviceRate(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "routing") {
        testRouting(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "calibration") {
        testCalibration(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "burst") {
        testBurstCases(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "drift") {
        testFixB2Drift(app);
        testFixB2IqPair(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "fixb2") {
        testFixB2(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "fixb") {
        testFixB1(app);
        testFixB2(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "fixb1") {
        testFixB1(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "burst-d") {
        testBurstStart(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "burst-f") {
        testSquelchOffFirstFrame(app);
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "burst-e") {
        testWideOffset(app);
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
    testChannelizerCases(app);
    testAutomaticRate(app);
    testAutomaticRateExclusive(app);
    testHighDeviceRate(app);
    testRouting(app);
    testCalibration(app);
    testBurstCases(app);
    testFixB1(app);
    testFixB2(app);
    testRateCheck();
    testRealIfLoopback(app);
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
