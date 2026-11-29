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
              const std::function<void(AudioEngine&)>& at_end = nullptr) {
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
                     [&r](const QString& m) { r.notices.push_back(m.toStdString()); });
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
void testPacketPlanning(QCoreApplication& app) {
    std::printf("\n=== 8. Packet planning at the default configuration ===\n");
    AudioEngine::StreamPacketCounts a, b;
    size_t peak = 0;
    std::vector<Step> steps;
    steps.push_back({6.0, [&a](AudioEngine& e, AppState&) {
                         a = e.streamPacketCounts(0, 0);
                     }});
    const Run r = runEngine(app, [](AppState&, AudioEngineConfig&) {}, 36.0, steps,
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

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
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
    if (argc > 1 && std::string(argv[1]) == "packets") {
        testPacketPlanning(app);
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
    testRateCheck();
    testRealIfLoopback(app);
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
