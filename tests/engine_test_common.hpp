/**
 * @file engine_test_common.hpp
 * @brief The real AudioEngine, headless, across mid-flight modcod changes.
 *
 * Every other suite drives the DSP objects directly; this one runs the
 * engine the GUI runs (its own thread, the loopback modem on a virtual
 * transmit clock, the per-frame TX/RX coding chains, the PLS-driven receive
 * switch and the full rebuild a configuration change triggers) and holds it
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
 * Four programs share this header, one source file each:
 *   engine_test_link      cases 1 to 8
 *   engine_test_carriers  cases 9 to 12
 *   engine_test_repairs   cases 13 to 16
 *   engine_test_planner   case 17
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

size_t countNotices(const Run& r, const char* needle) {
    size_t n = 0;
    for (const auto& m : r.notices) if (m.find(needle) != std::string::npos) ++n;
    return n;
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
