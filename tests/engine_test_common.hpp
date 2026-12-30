/**
 * @file engine_test_common.hpp
 * @brief The real AudioEngine, headless, across mode and configuration changes.
 *
 * Every other suite drives the DSP objects directly; this one runs the
 * engine the GUI runs (its own thread, the loopback modem on a virtual
 * transmit clock, one CarrierTx and one CarrierRx a carrier, and the rebuild
 * a configuration change triggers) and holds it across those changes:
 *
 *   1. a steady link (QPSK 1/2): every received frame passes CRC;
 *   2. engine settings handed over while the engine runs leave the link as it
 *      is;
 *   3. configuration changes the way the GUI makes them (AppState edit +
 *      onConfigChanged): two mode changes in quick succession, one more, and
 *      a change of the cyclic prefix, which rebuilds the link. The link must
 *      come back and decode after each;
 *   4. a mode change made by the TRANSMITTER ALONE (setTxModcodOverride):
 *      QPSK 1/2 -> 16-QAM 1/2 -> QPSK 1/2, and QPSK 1/2 -> QPSK 1/3. The
 *      receiver is not told and tunes in again;
 *   3b. a modulation and rate the mode table does not have (QPSK 2/5) is
 *      refused with one notice and nothing is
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
 *      through files at the tools' own settings; 9f, a shared input device
 *      and peak reduction with two carriers;
 *   6. checkDeviceRates(): the rule that refuses a device whose actual rate
 *      cannot carry the band (the read-back from a real device is not tested
 *      here; it needs hardware).
 *   7. the engine through its own real-IF front end (AudioEngineConfig::
 *      loopback_real_if): transmit baseband -> up-converter -> a channel
 *      model on the REAL passband stream (clock offset in ppm, fractional
 *      delay, noise: LoopbackChannel) -> squelch / AGC / down-converter ->
 *      acquisition, pilot word, Reed-Solomon, tracking. Cases 7a-7g. A case that
 *      fails because of a receiver defect is listed under "KNOWN FAILING (not\n *      gated)" with its numbers and does not decide the exit code.
 *
 * Needs Qt Core (the engine is a QObject on a QThread) but no display: it
 * runs under QCoreApplication. Stream audio is silent so the always-on
 * monitor output plays nothing on a developer's speakers.
 *
 * Six programs share this header, one source file each:
 *   engine_test_link      cases 1 to 8
 *   engine_test_carriers  cases 9 to 12
 *   engine_test_repairs   cases 13 to 16
 *   engine_test_planner   case 17
 *   engine_test_stream, engine_test_monitor   named sections
 * Each includes this header from its one translation unit, so the definitions
 * here are not inline.
 * Each runs every section it has with no argument, and
 *   <program> <name>...       the sections or groups named
 *   <program> --list          the section names
 *   <program> --covers <...>  checks that <...> are all of them
 * ctest runs the sections as several entries (tests/CMakeLists.txt); a new
 * section belongs in one of them.
 * Exits non-zero if any assertion fails.
 */

#pragma once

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
#include <atomic>
#include <thread>
#include <vector>

using namespace gw;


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
//
// The time of day a run starts at is fixed too: it sets where in the frame
// count the stations begin, and with it which frames a receiver tunes in on.
// GW_TEST_CLOCK moves it by that many seconds, to try other places (a
// superframe is up to a minute or so long).

struct SimEvent {
    double t;                           // simulated seconds from the start
    std::function<void(double)> fn;     // called with t
};

/** Set by a case that compares the frame count with the system clock, for its next run. */
inline bool g_sim_system_clock = false;

inline uint64_t simStartNs() {
    if (g_sim_system_clock) return 0;
    const char* move = std::getenv("GW_TEST_CLOCK");
    return AudioEngine::kSimulatedStartNs + static_cast<uint64_t>((move ? std::atof(move) : 0.0) * 1e9);
}

// Starts `eng` in simulated-time mode and waits (up to 60 s of wall time,
// for the condition "running") until its thread is up.
bool startSimulated(AudioEngine& eng) {
    eng.enableSimulatedTicks(simStartNs());
    g_sim_system_clock = false;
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

/** The stations send a preamble before every frame of the cadence, about one a
 *  second, on both carriers. */
inline void useFullCadence(AppState& st) {
    st.frame.preambles = st.carrier2.frame.preambles = AirPreambles::Cadence;
}

/** A station that sends no preambles still starts its transmission with one.
 *  Takes it, and the silence before it, off the tap of a passband (`ch` device
 *  channels at `rate` Hz), so that what is heard has none anywhere. */
inline void cutStartPreamble(std::vector<float>& x, size_t ch, double rate, const CarrierLinkConfig& cfg) {
    size_t first = 0;
    while (first < x.size() && std::fabs(x[first]) < 1e-4f) ++first;
    const size_t pre = ch * static_cast<size_t>(std::lround(rate / static_cast<double>(cfg.ofdm.sample_rate) *
                                                           static_cast<double>(carrierPreambleSamples(cfg))));
    x.erase(x.begin(), x.begin() + static_cast<std::ptrdiff_t>(std::min(first - first % ch + pre, x.size())));
}

/** Set by a program whose arithmetic of air time and of waiting is that of the
 *  full cadence. */
inline bool g_full_cadence = false;

Run runEngine(QCoreApplication& app,
              const std::function<void(AppState&, AudioEngineConfig&)>& setup,
              double seconds, const std::vector<Step>& steps,
              const std::function<void(AudioEngine&)>& at_end = nullptr,
              bool tx_on = true,
              const std::function<void(AppState&)>& after_stop = nullptr) {
    AppState st;
    for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
    AudioEngineConfig ec;
    ec.tone_amplitude = 0.f;
    setup(st, ec);
    if (g_full_cadence) useFullCadence(st);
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
    if (after_stop) after_stop(st);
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
// at the default configuration a frame is about 0.23 s on air, 4.3 frames a
// second, and every window below is at least 2.5 s long (the first one includes
// start-up and tuning in). The floor is half of that, so a link that stopped
// decoding cannot pass; that no frame is missing is checked by the steady case. It no longer has to leave room
// for a machine that falls behind real time: the counts do not depend on load.
constexpr unsigned long long kMinFramesPerWindow = 5;

size_t countNotices(const Run& r, const char* needle) {
    size_t n = 0;
    for (const auto& m : r.notices) if (m.find(needle) != std::string::npos) ++n;
    return n;
}

/** Refusals told of: both carriers, or carrier 2 alone. */
size_t refusals(const Run& r) {
    return countNotices(r, "Neither carrier") + countNotices(r, "Carrier 2 is refused");
}

/** Carrier 2 refused once with the sentence `why`, and not keyed; carrier 1 is not refused. */
bool secondRefused(const Run& r, const std::string& why) {
    return countNotices(r, "Carrier 2 is refused: ") == 1 && countNotices(r, why.c_str()) == 1 &&
           countNotices(r, "Neither carrier") == 0 && !r.end.status.carrier2.running &&
           r.end.status.carrier2.stats.frames_tx == 0;
}

void setModcod(AppState& st, Modulation m, FECRate f) {
    st.ofdm.modulation = m;
    st.frame.fec_rate  = f;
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

// ---------------------------------------------------------------------------
// 9. Two carriers. Carrier 1 at 5.5 kHz (64-QAM 3/4) and carrier 2 at 19 kHz
// (256-QAM 2/3), 5 kHz wide each, on one 48 kHz real passband: the engine's
// summed route. Each carries its own stream.
//
// The numerology is FFT 512 with a cyclic prefix of 1/4 (128 samples) and a
// pilot on every fourth carrier: at 5 kHz that is 13 pilots, and the frame
// counter needs 8 (FFT 256 with pilots eight apart has 6). A frame is about 1 s.
// The two receive filters have to fit in half the cyclic prefix and remove the
// neighbor, which takes 3,875 to 3,937.5 Hz between the occupied bands here;
// the carriers stand 8,625 Hz apart.
//
// The modes are the lowest that hold their stream: at QPSK 1/2, 16-QAM 1/2, and
// 64-QAM 2/3 a 5 kHz carrier does not carry Opus's least rate of 6 kb/s with
// its overhead, and the muxer drops packets.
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
    // 13 pilots; the frame counter needs 8.
    st.ofdm.fft_size     = 512;
    st.ofdm.pilot_spacing = 4;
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
    toneStreams(st);   // a tone on both: with silence, DTX makes the packets tiny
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

// ---------------------------------------------------------------------------
// Case 9d and 9e: the passband file seam. The tap writes the real passband the
// engine sends to the device (headerless float32 at the device rate); the
// source reads one. 9d runs the engine against itself through a file; 9e runs
// it against the command-line tools, which build their carrier with
// cli::makeCliStreamConfig, in both directions.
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

// The setup 9d uses: the default AppState with stream 0 on.
void defaultSeamSetup(AppState& st) {
    st.stream_configs[0].enabled = true;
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

// ---------------------------------------------------------------------------
// The sections. A run with no argument runs every one of them in table order;
// "<program> <name>..." runs those named, a group name standing for its
// members. Each section builds its own engines and writes files no other
// section names, so sections may run at the same time in separate processes.
// ---------------------------------------------------------------------------

struct Section {
    const char* name;
    void (*run)(QCoreApplication&);
};

struct Group {
    const char* name;
    std::vector<const char*> sections;
};

struct Program {
    std::vector<Section> sections;
    std::vector<Group>   groups;
};

const Section* findSection(const Program& p, const std::string& name) {
    for (const Section& s : p.sections)
        if (name == s.name) return &s;
    return nullptr;
}

// Appends the sections `name` stands for; false if it is neither a section nor a group.
bool expandName(const Program& p, const std::string& name, std::vector<const Section*>& out) {
    if (const Section* s = findSection(p, name)) {
        out.push_back(s);
        return true;
    }
    for (const Group& g : p.groups) {
        if (name != g.name) continue;
        for (const char* member : g.sections) {
            const Section* s = findSection(p, member);
            if (!s) return false;
            out.push_back(s);
        }
        return true;
    }
    return false;
}

// "--covers <name>...": the names are the sections the registered test entries
// run between them. Every section must be among them exactly once.
int checkCoverage(const Program& p, int argc, char** argv) {
    for (int i = 2; i < argc; ++i)
        check(findSection(p, argv[i]) != nullptr, std::string("registered name is a section: ") + argv[i]);
    for (const Section& s : p.sections) {
        int n = 0;
        for (int i = 2; i < argc; ++i) n += std::string(argv[i]) == s.name ? 1 : 0;
        check(n == 1, std::string("section ") + s.name + " is registered once (" + std::to_string(n) + ")");
    }
    for (const Group& g : p.groups) {
        std::vector<const Section*> members;
        check(expandName(p, g.name, members), std::string("group ") + g.name + " names only sections");
    }
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}

int runProgram(const Program& p, int argc, char** argv) {
    QCoreApplication app(argc, argv);
    g_argv0 = argv[0];
    const std::string first = argc > 1 ? argv[1] : "";
    if (first == "--list") {
        for (const Section& s : p.sections) std::printf("%s\n", s.name);
        return 0;
    }
    if (first == "--covers") return checkCoverage(p, argc, argv);
    std::printf("=== AudioEngine, headless loopback ===\n");
    std::vector<const Section*> todo;
    if (argc > 1) {
        for (int i = 1; i < argc; ++i) {
            if (!expandName(p, argv[i], todo)) {
                std::printf("unknown section '%s' (--list names them)\n", argv[i]);
                return 2;
            }
        }
    } else {
        for (const Section& s : p.sections) todo.push_back(&s);
    }
    for (const Section* s : todo) {
        const int passed = g_passed, failed = g_failed;
        const auto t0 = std::chrono::steady_clock::now();
        s->run(app);
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::printf("--- section %s: %d passed, %d failed, %.1f s ---\n", s->name, g_passed - passed,
                    g_failed - failed, secs);
        std::fflush(stdout);
    }
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
