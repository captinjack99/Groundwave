/**
 * @file engine_test_monitor.cpp
 * @brief What a listener hears and reads from the engine on the stream air interface.
 *
 * The monitor is read the way its device reads it: 480 samples every 10 ms of
 * simulated time, whatever waits (AudioEngine::readMonitor). Every stream
 * carries a tone of its own, so a piece that is missing, late, or played in
 * the place of another stream's shows in the sound.
 *
 *   two-carriers     two carriers, a stream on each: both heard all the time
 *   same-carrier     two streams on one carrier: neither falls behind
 *   rates            two OFDM rates, streams at 16 and 24 kHz
 *   catch-up         a stream with pauses gives back the delay the held frames left
 *   late-lock        a second carrier that tunes in later with its held frames
 *                    leaves the first one's audio alone
 *   tx-queue         a frame of several seconds goes through the audio device's
 *                    queue without a gap, and short frames wait no longer
 *   level            the receive level is the converter's, and its overload alone is said
 *   other-station    no latency is shown for a signal that is not this end's
 *   card-clock       a monitor device whose clock runs fast never runs dry
 *   squelch-lock     the gain stands still while locked, also after the squelch closed
 *   live-edits       a mode change of one carrier after an edit that needs no
 *                    rebuild leaves the other carrier alone
 *   capture-hole     samples missing from the capture, while tuning in and while
 *                    locked: the receiver is told at the hole, once
 *   counters-reset   a device that does not open again is no overrun
 *   overrun-notice   an engine that stays too slow says that samples are lost
 *   no-streams       the engine's own tone, without a stream: nothing dropped at the lock
 *   pass-long-frame  a pass-through goes on when a carrier's frames get longer than the queue
 *
 * The harness is engine_test_common.hpp.
 */

#include "engine_test_common.hpp"

#include <complex>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <ctime>
#endif

namespace {

constexpr size_t kPiece = 960;   // 20 ms: tones at whole multiples of 50 Hz do not leak into each other
constexpr double kPi = 3.14159265358979;

double toneLevel(const float* x, size_t n, double f) {
    std::complex<double> s = 0.0;
    for (size_t i = 0; i < n; ++i)
        s += static_cast<double>(x[i]) * std::polar(1.0, -2.0 * kPi * f * static_cast<double>(i) / 48000.0);
    return 2.0 * std::abs(s) / static_cast<double>(n);
}

// 16-bit mono WAV at 48 kHz; returns what went wrong.
std::string writeMono16(const std::string& path, const std::vector<float>& x) {
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return ": cannot open " + path;
    const auto put = [f](uint32_t v, int n) { for (int i = 0; i < n; ++i) std::fputc(static_cast<int>((v >> (8 * i)) & 0xFF), f); };
    const uint32_t bytes = static_cast<uint32_t>(2 * x.size());
    std::fwrite("RIFF", 1, 4, f); put(36 + bytes, 4); std::fwrite("WAVEfmt ", 1, 8, f);
    put(16, 4); put(1, 2); put(1, 2); put(48000, 4); put(96000, 4); put(2, 2); put(16, 2);
    std::fwrite("data", 1, 4, f); put(bytes, 4);
    for (const float v : x) put(static_cast<uint16_t>(static_cast<int16_t>(std::lround(32767.f * v))), 2);
    std::fclose(f);
    return {};
}

struct Heard {
    std::vector<float>    x;
    std::vector<size_t>   waiting;    // after every tick
    std::vector<uint64_t> dropped;

    void tick(AudioEngine& e) {
        float b[480];
        (void)e.readMonitor(b, 480);
        x.insert(x.end(), b, b + 480);
        waiting.push_back(e.monitorBacklog());
        dropped.push_back(e.monitorDropped());
    }
    size_t pieces() const { return x.size() / kPiece; }
    bool has(size_t piece, double f) const { return toneLevel(&x[piece * kPiece], kPiece, f) > 0.12; }
    // Seconds at which the tone is first heard from `from` on; -1 = never.
    double first(double f, double from = 0.0) const {
        for (size_t p = static_cast<size_t>(from * 50.0); p < pieces(); ++p)
            if (has(p, f)) return 0.02 * static_cast<double>(p);
        return -1.0;
    }
    // Share of the pieces of [a, b) seconds that hold the tone.
    double share(double f, double a, double b) const {
        size_t n = 0, k = 0;
        for (size_t p = static_cast<size_t>(a * 50.0); p < std::min(pieces(), static_cast<size_t>(b * 50.0)); ++p, ++n)
            k += has(p, f) ? 1 : 0;
        return n ? static_cast<double>(k) / static_cast<double>(n) : 0.0;
    }
    double waitingAt(double t) const {
        const size_t i = std::min(waiting.size() - 1, static_cast<size_t>(t * 100.0));
        return static_cast<double>(waiting[i]) / 48000.0;
    }
};

std::vector<Step> listen(Heard& h, double seconds) {
    std::vector<Step> v;
    for (int i = 1; i < static_cast<int>(seconds * 100.0); ++i)
        v.push_back({0.01 * i, [&h](AudioEngine& e, AppState&) { h.tick(e); }});
    return v;
}

void printNotices(const Run& r) {
    for (const auto& m : r.notices) std::printf("    notice: %s\n", m.substr(0, 220).c_str());
}

void setTone(AppState& st, size_t id, float hz) {
    std::lock_guard<std::mutex> lk(st.mtx);
    st.stream_configs[id].tone_freq_hz = hz;
}

// Two carriers this air interface accepts: 5 kHz each, 256-QAM 3/4.
void twoStreamCarriers(AppState& st, AudioEngineConfig&) {
    twoCarrierSetup(st);
    for (OFDMParams* o : {&st.ofdm, &st.carrier2.ofdm}) {
        o->pilot_spacing = 4;
        o->fft_size      = 512;
    }
    setModcod(st, Modulation::QAM256, FECRate::Rate_3_4);
    st.carrier2.frame.fec_rate = FECRate::Rate_3_4;
    st.stream_configs[0].tone_freq_hz = 500.f;
    st.stream_configs[1].tone_freq_hz = 1000.f;
}

// Longest a stream of a carrier may play behind its packets: the audio of the
// frames held at the lock, one wait for a container, one frame, and a late tick.
struct Behind {
    double most = 0.0, held = 0.0;
    void look(const AudioEngine& e, size_t c) {
        const CarrierLinkConfig cfg = e.linkConfigSnapshot(c);
        const double frame = static_cast<double>(carrierFrameSamples(cfg)) / cfg.ofdm.sample_rate;
        const double hold = static_cast<double>(e.carrierRxStatsSnapshot(c).frames_from_hold) * frame;
        held = std::max(held, hold);
        most = std::max(most, hold + e.txFeedPlanSnapshot(c).longest_wait_s + frame + 0.1);
    }
};

// Both tones from the first sound of each to the end, nothing dropped, and the
// time from a change of the source to the change heard. The source's tones
// move from 500 and 1000 Hz to 700 and 1300 Hz at `change`.
void judgeTwo(const char* name, const Run& r, const Heard& h, double change, double T, const Behind& b) {
    printNotices(r);
    char m[320];
    const double f[2] = {h.first(500.0), h.first(1000.0)};
    const double g[2] = {h.first(700.0, change), h.first(1300.0, change)};
    if (f[0] < 0.0 || f[1] < 0.0) { check(false, std::string(name) + ": both streams are heard"); return; }
    for (int s = 0; s < 2; ++s) {
        const double was = s ? 1000.0 : 500.0, is = s ? 1300.0 : 700.0;
        const double a = h.share(was, f[s] + 0.1, change), z = g[s] < 0.0 ? 0.0 : h.share(is, g[s] + 0.1, T);
        std::snprintf(m, sizeof(m), "%s, stream %d: heard from %.2f s on in %.1f %% of the pieces up to %.0f s, and after the change in %.1f %%",
                      name, s, f[s], 100.0 * a, change, 100.0 * z);
        check(a >= 0.99 && z >= 0.99, m);
    }
    std::snprintf(m, sizeof(m), "%s: %llu samples dropped", name, static_cast<unsigned long long>(h.dropped.back()));
    check(h.dropped.back() == 0, m);
    double most = 0.0, least = 1e9;
    for (double t = T - 5.0; t < T - 0.1; t += 0.01) {
        most  = std::max(most, h.waitingAt(t));
        least = std::min(least, h.waitingAt(t));
    }
    std::snprintf(m, sizeof(m), "%s: a change at the source is heard after %.2f and %.2f s (%.0f ms shown from the push to the packet); "
                  "%.2f to %.2f s wait for the device in the last 5 s (at most %.2f s: %.2f s came in one piece at the lock)",
                  name, g[0] - change, g[1] - change, static_cast<double>(r.end.stats.rt_latency_ms), least, most, b.most, b.held);
    check(g[0] > 0.0 && g[1] > 0.0 && most <= b.most, m);
}

void testTwoCarriersHeard(QCoreApplication& app) {
    std::printf("\n--- two-carriers: a stream on each, heard together ---\n");
    Heard h;
    Behind b;
    const double T = 20.0, change = 13.0;
    auto steps = listen(h, T);
    steps.push_back({change, [](AudioEngine&, AppState& st) { setTone(st, 0, 700.f); setTone(st, 1, 1300.f); }});
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) { twoStreamCarriers(st, ec); }, T, steps,
                            [&](AudioEngine& e) { b.look(e, 0); b.look(e, 1); });
    judgeTwo("two carriers", r, h, change, T, b);
}

void testSameCarrier(QCoreApplication& app) {
    std::printf("\n--- same-carrier: two streams on one carrier ---\n");
    Heard h;
    Behind b;
    const double T = 30.0, change = 22.0;
    auto steps = listen(h, T);
    steps.push_back({change, [](AudioEngine&, AppState& st) { setTone(st, 0, 700.f); setTone(st, 1, 1300.f); }});
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
                                st.stream_configs[0].enabled = true;
                                st.stream_configs[1] = st.stream_configs[0];
                                setModcod(st, Modulation::QAM16, FECRate::Rate_3_4);
                                toneStreams(st);
                                st.stream_configs[0].tone_freq_hz = 500.f;
                                st.stream_configs[1].tone_freq_hz = 1000.f;
                            },
                            T, steps, [&](AudioEngine& e) { b.look(e, 0); });
    judgeTwo("one carrier", r, h, change, T, b);
    double early = 0.0, late = 0.0;
    for (double t = 5.0; t < 10.0; t += 0.01) early = std::max(early, h.waitingAt(t));
    for (double t = 25.0; t < 29.9; t += 0.01) late = std::max(late, h.waitingAt(t));
    char m[160];
    std::snprintf(m, sizeof(m), "what waits does not grow: at most %.2f s from 5 to 10 s, %.2f s from 25 to 30 s", early, late);
    check(late <= early + 0.05, m);
}

// The monitor's device runs at 48 kHz whatever the carriers and the radio's
// device run at.
void testRates(QCoreApplication& app) {
    for (const bool fast_device : {false, true}) {
        std::printf("\n--- rates: OFDM at 48 and 24 kHz, streams at 16 and 24 kHz, the radio's device at %d kHz ---\n", fast_device ? 96 : 48);
        Heard h;
        Behind b;
        const double T = 20.0, change = 13.0;
        auto steps = listen(h, T);
        steps.push_back({change, [](AudioEngine&, AppState& st) { setTone(st, 0, 700.f); setTone(st, 1, 1300.f); }});
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                    twoStreamCarriers(st, ec);
                                    if (fast_device) {
                                        st.device_rate_automatic = false;
                                        st.modem.sample_rate = 96000;
                                    }
                                    st.carrier2.ofdm.sample_rate = 24000;
                                    st.carrier2.ofdm.fft_size    = 256;
                                    st.stream_configs[0].sample_rate = 16000;
                                    st.stream_configs[1].sample_rate = 24000;
                                    check(carriersProblem(st).empty(),
                                          "the carriers are accepted: '" + carriersProblem(st) + "'");
                                },
                                T, steps, [&](AudioEngine& e) { b.look(e, 0); b.look(e, 1); });
        judgeTwo(fast_device ? "two rates, device at 96 kHz" : "two rates", r, h, change, T, b);
    }
}

// A file source: 0.7 s of 500 Hz and 0.3 s of silence, over and over. The lock's
// burst leaves the lane behind; the pauses let it catch up, and no sound is cut.
void testCatchUp(QCoreApplication& app) {
    std::printf("\n--- catch-up: a stream with pauses ---\n");
    const std::string src = outDir() + "/engine_monitor_pauses.wav";
    {
        std::vector<float> x(10 * 48000);
        for (size_t i = 0; i < x.size(); ++i)
            x[i] = i % 48000 < 33600 ? 0.3f * static_cast<float>(std::sin(2.0 * kPi * 500.0 * static_cast<double>(i) / 48000.0)) : 0.f;
        const std::string why = writeMono16(src, x);
        check(why.empty(), "the source file was written" + why);
    }
    Heard h;
    Behind b;
    const double T = 40.0;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig&) {
                                st.stream_configs[0].enabled = true;
                                st.stream_configs[0].source = StreamAudioSource::File;
                                std::snprintf(st.stream_configs[0].file_path, sizeof(st.stream_configs[0].file_path), "%s", src.c_str());
                                setModcod(st, Modulation::QAM16, FECRate::Rate_1_2);
                            },
                            T, listen(h, T), [&](AudioEngine& e) { b.look(e, 0); });
    std::remove(src.c_str());
    printNotices(r);
    const auto least = [&](double from, double to) {
        double v = 1e9;
        for (double t = from; t < to; t += 0.01) v = std::min(v, h.waitingAt(t));
        return v;
    };
    // Lengths of the sounds heard, without the first and the last.
    std::vector<size_t> runs;
    size_t run = 0;
    for (size_t p = 0; p < h.pieces(); ++p) {
        if (h.has(p, 500.0)) { ++run; continue; }
        if (run > 0) runs.push_back(run);
        run = 0;
    }
    size_t shortest = 1000;
    for (size_t i = 1; i < runs.size(); ++i) shortest = std::min(shortest, runs[i]);
    char m[300];
    const double first = h.first(500.0), early = least(first + 0.5, first + 2.0), late = least(T - 5.0, T - 0.1);
    std::snprintf(m, sizeof(m), "%.2f s wait without need after the lock (%.2f s came in one piece) and %.2f s at the end; "
                  "%zu sounds, the shortest %.2f s of 0.70 s; %llu samples dropped",
                  early, b.held, late, runs.size(), 0.02 * static_cast<double>(shortest), static_cast<unsigned long long>(h.dropped.back()));
    check(late < 0.25 && late < early && runs.size() >= 30 && shortest >= 33 && h.dropped.back() == 0, m);
}

// The monitor device runs 450 ppm fast. The pauses of the first seconds take the
// lane down to the 0.1 s a late tick may need, and 0.45 ms of that is used up
// every second of the sound after them.
void testCardClock(QCoreApplication& app) {
    std::printf("\n--- card-clock: a monitor device 450 ppm fast ---\n");
    const double T = 330.0, kSteady = 20.0;
    const std::string src = outDir() + "/engine_monitor_steady.wav";
    {
        std::vector<float> x(static_cast<size_t>(T + 10.0) * 48000);
        for (size_t i = 0; i < x.size(); ++i)
            x[i] = i > static_cast<size_t>(kSteady * 48000.0) || i % 48000 < 33600
                       ? 0.3f * static_cast<float>(std::sin(2.0 * kPi * 500.0 * static_cast<double>(i % 48000) / 48000.0)) : 0.f;
        const std::string why = writeMono16(src, x);
        check(why.empty(), "the source file was written" + why);
    }
    double due = 0.0, least = 1e9;
    size_t missing = 0;
    std::vector<Step> steps;
    for (int i = 1; i < static_cast<int>(T * 100.0); ++i)
        steps.push_back({0.01 * i, [&, i](AudioEngine& e, AppState&) {
            due += 480.0 * (1.0 + 450e-6);
            const size_t want = static_cast<size_t>(due);
            due -= static_cast<double>(want);
            float b[512];
            const size_t got = e.readMonitor(b, want);
            if (0.01 * i < kSteady + 5.0) return;
            missing += want - got;
            least = std::min(least, static_cast<double>(e.monitorBacklog()) / 48000.0);
        }});
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig&) {
                                st.stream_configs[0].enabled = true;
                                st.stream_configs[0].source = StreamAudioSource::File;
                                std::snprintf(st.stream_configs[0].file_path, sizeof(st.stream_configs[0].file_path), "%s", src.c_str());
                                setModcod(st, Modulation::QAM16, FECRate::Rate_1_2);
                            },
                            T, steps);
    std::remove(src.c_str());
    printNotices(r);
    char m[200];
    std::snprintf(m, sizeof(m), "%.3f s of the sound missing after the first %.0f s; the least that waited %.3f s",
                  static_cast<double>(missing) / 48000.0, kSteady + 5.0, least);
    check(missing == 0 && least > 0.02, m);

    const auto pace = [](double low, double limit) { return AudioEngine::monitorPacePpm(low, limit); };
    check(pace(0.0, 0.8) == -500.0 && pace(0.08, 0.8) < -100.0 && pace(0.2, 0.8) == 0.0 && pace(0.5, 0.8) > 50.0 &&
              pace(0.8, 0.8) == 500.0 && pace(1.3, 4.0) == 500.0,
          "a lane near empty is played slower and one near its limit faster, by 500 ppm at most");
}

std::vector<float> readFloats(const std::string& path) {
    std::vector<float> x(static_cast<size_t>(std::max(0LL, fileSize(path)) / 4));
    if (std::FILE* f = std::fopen(path.c_str(), "rb")) {
        x.resize(std::fread(x.data(), sizeof(float), x.size(), f));
        std::fclose(f);
    }
    return x;
}

void writeFloats(const std::string& path, const std::vector<float>& x) {
    if (std::FILE* f = std::fopen(path.c_str(), "wb")) {
        std::fwrite(x.data(), sizeof(float), x.size(), f);
        std::fclose(f);
    }
}

// Each carrier's passband is made alone; the second one starts 6 s later.
void testLateLock(QCoreApplication& app) {
    std::printf("\n--- late-lock: the second carrier tunes in 6 s after the first ---\n");
    const std::string tap = outDir() + "/engine_monitor_tap.f32", in = outDir() + "/engine_monitor_in.f32";
    std::vector<float> sum(16 * 48000, 0.f);
    for (int c = 0; c < 2; ++c) {
        (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                            twoStreamCarriers(st, ec);
                            st.carrier2.enabled = false;
                            st.stream_configs[1].enabled = false;
                            ec.tx_passband_tap_path = tap;
                            if (c == 1) {
                                st.modem.center_freq = static_cast<float>(st.carrier2.center_hz);
                                st.stream_configs[0].enabled = false;
                                st.stream_configs[1].enabled = true;
                            }
                        },
                        15.0, {});
        const std::vector<float> x = readFloats(tap);
        check(x.size() > 14 * 48000, "carrier " + std::to_string(c + 1) + "'s passband was written");
        const size_t at = c ? 6 * 48000 + 1234 : 0;
        for (size_t i = 0; i < x.size() && i + at < sum.size(); ++i) sum[i + at] += x[i];
    }
    writeFloats(in, sum);
    Heard h;
    const double T = 15.0;
    CarrierRxStats rx[2];
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                twoStreamCarriers(st, ec);
                                ec.rx_passband_source_path = in;
                            },
                            T, listen(h, T), [&](AudioEngine& e) { for (size_t c = 0; c < 2; ++c) rx[c] = e.carrierRxStatsSnapshot(c); }, false);
    std::remove(tap.c_str());
    std::remove(in.c_str());
    printNotices(r);
    const double f0 = h.first(500.0), f1 = h.first(1000.0);
    char m[320];
    std::snprintf(m, sizeof(m), "carrier 1 is heard from %.2f s, carrier 2 from %.2f s (%llu frames held)", f0, f1,
                  static_cast<unsigned long long>(rx[1].frames_from_hold));
    check(f0 > 0.0 && f1 > 6.0 && f1 > f0 + 3.0 && rx[1].frames_from_hold > 0, m);
    if (f0 < 0.0 || f1 < 0.0) return;
    const double a = h.share(500.0, f0 + 0.1, f1), b = h.share(500.0, f1, T), c = h.share(1000.0, f1 + 0.1, T);
    std::snprintf(m, sizeof(m), "carrier 1 is heard in %.1f %% of the pieces before the second lock and %.1f %% after it, carrier 2 in %.1f %%; %llu samples dropped",
                  100.0 * a, 100.0 * b, 100.0 * c, static_cast<unsigned long long>(h.dropped.back()));
    check(a >= 0.99 && b >= 0.99 && c >= 0.99 && h.dropped.back() == 0, m);
}

// A band of a carrier; `hi` 0 = the default carrier.
struct Band { const char* name; double lo, hi, spacing_hz, cp_s; };

// `b` as a plan at 48 kHz, its numbers put into `o`; false = refused.
bool planBand(const Band& b, OFDMParams& o, std::optional<CarrierSpec>& plan, double& center_hz) {
    CarrierSpec s;
    s.segments.push_back({b.lo, b.hi});
    s.subcarrier_spacing_hz = b.spacing_hz;
    s.cp_duration_s = b.cp_s;
    const CarrierPlan p = derivePlan(48000, s);
    if (!p.ok) { check(false, std::string(b.name) + ": the plan is accepted: " + p.refusal); return false; }
    detail::applyPlanNumerology(o, p.ofdm);
    o.target_bw_hz = 0.f;
    center_hz = p.center_hz;
    plan = s;
    return true;
}

// Carrier 1 on `b` at 48 kHz, QPSK 1/2.
bool setBand(AppState& st, const Band& b) {
    const auto plain = std::make_unique<AppState>();
    std::lock_guard<std::mutex> lk(st.mtx);
    st.ofdm  = plain->ofdm;
    st.frame = plain->frame;
    st.modem = plain->modem;
    st.plan1.reset();
    st.device_rate_automatic = false;
    st.modem.sample_rate = 48000;
    if (b.hi > 0) {
        double center = 0.0;
        if (!planBand(b, st.ofdm, st.plan1, center)) return false;
        st.modem.center_freq = static_cast<float>(center);
        st.modem.signal_bw   = 0.f;   // the plan says what is occupied
    }
    st.ofdm.modulation = Modulation::QPSK;
    st.frame.fec_rate  = FECRate::Rate_1_2;
    return true;
}

// Processor time the calling thread has used, in seconds.
double threadSeconds() {
#ifdef _WIN32
    FILETIME made, gone, kernel, user;
    if (!GetThreadTimes(GetCurrentThread(), &made, &gone, &kernel, &user)) return 0.0;
    const auto s = [](const FILETIME& f) { return 1e-7 * static_cast<double>((static_cast<uint64_t>(f.dwHighDateTime) << 32) | f.dwLowDateTime); };
    return s(kernel) + s(user);
#else
    timespec t{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return static_cast<double>(t.tv_sec) + 1e-9 * static_cast<double>(t.tv_nsec);
#endif
}

// What the engine's own thread sees between its ticks, taken on that thread.
struct TickLook { double t, cpu, queued_s; uint64_t missing; bool sent; };

// The samples missing at the device, and whose doing that is. The engine
// queues 100 ms ahead in every tick; it has done its part when that much was
// queued and it has needed less processor time than that until the gap. Then
// the computer kept its thread, or the device's, from running. (A thread that
// waits for a lock looks the same.)
struct Gaps { uint64_t engine = 0, computer = 0; double held_off_s = 0.0, held_off_cpu_s = 0.0, most_s = 0.0, tick_cpu_s = 0.0; };

Gaps judgeGaps(const std::vector<TickLook>& v) {
    constexpr double kLead = 0.1;
    Gaps g;
    size_t first = 0;
    while (first < v.size() && !v[first].sent) ++first;
    if (first >= v.size()) return g;
    // The device found nothing before the first frame, which is counted a tick later.
    const double from = v[first].t + 0.1;
    for (size_t i = first + 1; i < v.size(); ++i) {
        if (v[i].t < from) continue;
        g.most_s  = std::max(g.most_s, v[i].queued_s);
        g.tick_cpu_s = std::max(g.tick_cpu_s, v[i].cpu - v[i - 1].cpu);
        const uint64_t lost = v[i].missing - v[i - 1].missing;
        if (lost == 0) continue;
        // Counted in the tick after it happened at the latest: from two ticks before.
        size_t j = i - 1;
        while (j > first && v[i - 1].t - v[j].t < 0.02) --j;
        if (v[j].queued_s >= 0.8 * kLead && v[i].cpu - v[j].cpu < 0.8 * kLead) {
            g.computer += lost;
            g.held_off_s     += v[i].t - v[j].t;
            g.held_off_cpu_s += v[i].cpu - v[j].cpu;
        } else {
            g.engine += lost;
        }
    }
    return g;
}

// The longest the engine's thread took from one tick to the end of the next, as
// the looks between its ticks show it: `from` is the time before the first look.
// The engine queues twice that ahead, from kTxLeadSeconds to kTxLeadMaxSeconds.
double longestService(const std::vector<TickLook>& v, double from) {
    double most = v.empty() ? 0.0 : v.front().t - from;
    for (size_t i = 1; i < v.size(); ++i) {
        size_t j = i - 1;
        while (j > 0 && v[i - 1].t - v[j].t < 0.02) --j;
        most = std::max(most, v[i].t - v[j].t);
    }
    return most;
}

struct QueueCase {
    const Band& on;
    const Band* from;      // carrier 1's band until the change, made while keyed off
    const Band* beside;    // carrier 2
    double seconds;        // keyed
};

// Returns "" or what is wrong; `m` says what was measured.
std::string queueRun(QCoreApplication& app, const QueueCase& k, std::string& m) {
    AppState st;
    st.stream_configs[0].enabled = true;
    if (!setBand(st, k.from ? *k.from : k.on)) return "no plan";
    if (k.beside) {
        st.carrier2.ofdm    = st.ofdm;
        st.carrier2.frame   = st.frame;
        if (!planBand(*k.beside, st.carrier2.ofdm, st.carrier2.plan, st.carrier2.center_hz)) return "no plan";
        st.carrier2.enabled = true;
        st.stream_configs[1] = st.stream_configs[0];
        st.carrier2.stream_mask = 1u << 1;
    }
    st.tx_enabled = k.from == nullptr;
    std::vector<TickLook> looks;   // the engine's thread writes it until the watch is gone
    const auto start = std::chrono::steady_clock::now();
    AudioEngineConfig ec;
    ec.use_hw_audio = true;
    ec.test_null_device = true;
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    std::vector<std::string> notices;
    QObject::connect(&eng, &AudioEngine::engineError, &app, [&](const QString& n) { notices.push_back(n.toStdString()); });
    eng.setEngineConfig(ec);
    eng.startup();
    const double ready = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    auto* watch = new QTimer;
    watch->setTimerType(Qt::PreciseTimer);
    watch->setInterval(5);
    watch->moveToThread(eng.thread());
    QObject::connect(watch, &QTimer::timeout, watch, [&] {
        const Snapshot s = snapshot(st);
        looks.push_back({std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), threadSeconds(),
                         0.001 * static_cast<double>(s.status.tx_queue_ms), s.status.playback_underruns,
                         s.stats.frames_tx > 0 && s.status.tx_queue_ms > 0.f});
    });
    QMetaObject::invokeMethod(watch, [watch] { watch->start(); }, Qt::QueuedConnection);
    const auto wait = [](double s) {
        const auto t0 = std::chrono::steady_clock::now();
        while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < s) {
            QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    };
    if (k.from) {
        wait(0.5);
        if (!setBand(st, k.on)) return "no plan";
        eng.onConfigChanged();
        wait(0.5);
        std::lock_guard<std::mutex> lk(st.mtx);
        st.tx_enabled = true;
    }
    wait(k.seconds);
    QMetaObject::invokeMethod(watch, [watch] { delete watch; }, Qt::BlockingQueuedConnection);
    const Snapshot s = snapshot(st);
    const CarrierLinkConfig cfg = eng.linkConfigSnapshot(0);
    const double held = eng.txRingHeldSeconds();
    eng.shutdown();
    QCoreApplication::processEvents();
    bool said_hole = false;
    for (const auto& n : notices) {
        if (n.find("monitor is off") == std::string::npos && n.find("do not fit") == std::string::npos)
            std::printf("    notice: %s\n", n.substr(0, 200).c_str());
        said_hole = said_hole || n.find("had a hole") != std::string::npos;
    }
    if (!cfg.air.pilots) return "the engine built no link";
    const double fs = cfg.ofdm.sample_rate, whole = static_cast<double>(carrierFrameSamples(cfg) + carrierPreambleSamples(cfg)) / fs;
    const Gaps g = judgeGaps(looks);
    const uint64_t want = static_cast<uint64_t>(std::max(0.0, k.seconds - 1.0 - g.held_off_s) / whole) + 1;
    const double service = longestService(looks, ready), lead = std::clamp(2.0 * service, kTxLeadSeconds, kTxLeadMaxSeconds);
    char b[400];
    std::snprintf(b, sizeof(b), "a first frame of %.3f s and a queue of %.2f s: %llu frames sent in %.1f s, %llu samples missing at the device after the first, "
                  "at most %.0f ms queued for a lead of %.0f ms, at most %.0f ms of processor time in a tick", whole, held,
                  static_cast<unsigned long long>(s.stats.frames_tx), k.seconds, static_cast<unsigned long long>(g.engine + g.computer),
                  1000.0 * g.most_s, 1000.0 * lead, 1000.0 * g.tick_cpu_s);
    m = b;
    if (g.computer > 0) {
        std::snprintf(b, sizeof(b), "; %llu of them because the computer was busy: the engine's thread had %.0f ms of processor time in %.0f ms",
                      static_cast<unsigned long long>(g.computer), 1000.0 * g.held_off_cpu_s, 1000.0 * g.held_off_s);
        m += b;
    }
    if (k.beside && held < 3.0) return "the queue is not the long one";
    if (s.stats.frames_tx < want) return "too few frames";
    if (g.engine != 0) return "a gap in the signal";
    if (said_hole && g.computer == 0) return "a hole is reported that was none";
    // One frame on top of the lead, whatever the queue could hold.
    if (g.most_s > whole + lead + 0.05) return "too much waits";
    return {};
}

// The device is miniaudio's null one: it takes 48,000 samples a second in real
// time and plays nowhere, so this section runs on the wall clock.
void testTxQueue(QCoreApplication& app) {
    std::printf("\n--- tx-queue: long frames on an audio device ---\n");
    const Band standard{"the default carrier", 0, 0, 0, 0}, wide{"1.5 kHz at 31.25 Hz", 1000, 2500, 31.25, 0.004},
               narrow{"1 kHz at 23.4 Hz", 1000, 2000, 23.4375, 0.004}, low{"5 kHz at 93.75 Hz", 3000, 8000, 93.75, 0.00133},
               high{"1 kHz at 23.4 Hz", 18500, 19500, 23.4375, 0.004};
    for (const QueueCase& k : {QueueCase{standard, nullptr, nullptr, 3.0}, QueueCase{wide, nullptr, nullptr, 7.0},
                               QueueCase{narrow, &standard, nullptr, 9.5}, QueueCase{standard, &narrow, nullptr, 3.0},
                               QueueCase{low, nullptr, &high, 5.0}}) {
        std::string m;
        const std::string why = queueRun(app, k, m);
        check(why.empty(), std::string(k.on.name) + (k.from ? std::string(", changed to from ") + k.from->name : std::string()) +
                               (k.beside ? std::string(", beside a carrier of ") + k.beside->name : std::string()) + ": " + m +
                               (why.empty() ? "" : " (" + why + ")"));
    }
    CarrierLinkConfig cfg = makeCarrierLinkConfig(OFDMParams{}, CarrierModes{{static_cast<uint8_t>(linkModeFor(Modulation::QPSK, FECRate::Rate_1_2))}});
    const bool fine = AudioEngine::txRingProblem(cfg).empty();
    cfg.air.frame.symbols = static_cast<uint64_t>(60.0 / cfg.ofdm.symbolDuration());
    const std::string why = AudioEngine::txRingProblem(cfg);
    check(fine && !why.empty(), "a frame of a minute is refused: '" + why + "'");
}

// ---- What the listener reads ----

// The passband of this end's own transmitter with a tone of `hz`, `seconds` long.
std::vector<float> recordPassband(QCoreApplication& app, double seconds, float hz) {
    const std::string tap = outDir() + "/engine_monitor_level_tap.f32";
    (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                        ec.loopback_real_if = true;
                        ec.tx_passband_tap_path = tap;
                        st.stream_configs[0].enabled = true;
                        setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                        toneStreams(st);
                        st.stream_configs[0].tone_freq_hz = hz;
                    },
                    seconds, {});
    std::vector<float> x = readFloats(tap);
    std::remove(tap.c_str());
    return x;
}

double rmsOf(const std::vector<float>& x, size_t a, size_t b) {
    double p = 0.0;
    for (size_t i = a; i < b; ++i) p += static_cast<double>(x[i]) * x[i];
    return std::sqrt(p / static_cast<double>(b - a));
}

// What the panel shows at one moment.
struct Panel {
    double t = 0.0;
    float  level = 0.f, gain = 0.f, latency = 0.f;
    bool   clip = false, high = false, low = false;
    SyncState sync = SyncState::Searching;
    CarrierRxStats rx;
};

std::vector<Step> watchPanel(std::vector<Panel>& v, double seconds, double every) {
    std::vector<Step> s;
    for (int i = 1; every * i < seconds; ++i)
        s.push_back({every * i, [&v, i, every](AudioEngine& e, AppState& st) {
                         Panel p;
                         p.t  = every * i;
                         p.rx = e.carrierRxStatsSnapshot(0);
                         std::lock_guard<std::mutex> lk(st.mtx);
                         st.updateAlarms();
                         p.level = st.rx_meter.rms_db;
                         p.gain  = st.agc_gain_db;
                         p.clip  = st.alarm_status.audio_clipped;
                         p.high  = st.alarm_status.level_high;
                         p.low   = st.alarm_status.level_low;
                         p.sync    = st.stats.sync_state;
                         p.latency = st.stats.rt_latency_ms;
                         v.push_back(p);
                     }});
    return s;
}

// A receiver that waits on noise 33 dB under the signal, then gets the signal
// at -20 dBFS, for 6 s one that is 20 dB stronger and cut off at full scale, as
// a converter does it, and at the end noise again.
void levelOn(QCoreApplication& app) {
    const char* const name = "stream";
    std::vector<float> x = recordPassband(app, 25.0, 500.f);
    if (x.size() < 24 * 48000) { check(false, "the passband was written"); return; }
    x.resize(24 * 48000);
    const float k = static_cast<float>(0.1 / rmsOf(x, 48000, 480000));
    std::vector<float> in(4 * 48000, 0.f);
    in.insert(in.end(), x.begin(), x.end());
    in.resize(34 * 48000, 0.f);
    std::mt19937 r(7);
    std::normal_distribution<float> n(0.f, 0.1f * std::pow(10.f, -33.f / 20.f));
    for (size_t i = 0; i < in.size(); ++i) {
        const bool loud = i >= 14 * 48000 && i < 20 * 48000;
        in[i] = std::clamp(in[i] * k * (loud ? 10.f : 1.f) + n(r), -1.f, 1.f);
    }
    const std::string path = outDir() + "/engine_monitor_level_in.f32";
    writeFloats(path, in);
    std::vector<Panel> v;
    const Run run = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                  ec.loopback_real_if = true;
                                  ec.rx_passband_source_path = path;
                                  st.stream_configs[0].enabled = true;
                                  setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                                  toneStreams(st);
                              },
                              33.5, watchPanel(v, 33.5, 0.05), nullptr, false);
    std::remove(path.c_str());
    printNotices(run);
    size_t alarms = 0, quiet = 0, seen = 0, loud = 0, low = 0;
    float least = 200.f, most = -200.f, idle_least = 200.f, idle_most = -200.f;
    for (const Panel& p : v) {
        if (p.t > 0.5 && p.t < 3.9) {
            idle_least = std::min(idle_least, p.level);
            idle_most  = std::max(idle_most, p.level);
        }
        if ((p.t > 4.5 && p.t < 13.9) || (p.t > 21.5 && p.t < 27.9)) {
            ++quiet;
            alarms += (p.clip || p.high) ? 1 : 0;
            low    += p.low ? 1 : 0;
            least = std::min(least, p.level);
            most  = std::max(most, p.level);
        }
        if (p.t > 14.2 && p.t < 19.9) { ++loud; seen += p.clip ? 1 : 0; }
    }
    char m[300];
    std::snprintf(m, sizeof(m), "%s: %.1f to %.1f dBFS shown for a signal at -20 (gain %.1f dB), %.1f to %.1f for noise at -53", name,
                  static_cast<double>(least), static_cast<double>(most), static_cast<double>(v[260].gain),
                  static_cast<double>(idle_least), static_cast<double>(idle_most));
    check(std::fabs(least + 20.f) < 1.5f && std::fabs(most + 20.f) < 1.5f &&
              std::fabs(idle_least + 53.f) < 1.5f && std::fabs(idle_most + 53.f) < 1.5f, m);
    std::snprintf(m, sizeof(m), "%s: an overload or a low level is said in %zu and %zu of %zu looks at a signal that has neither", name, alarms, low, quiet);
    check(alarms == 0 && low == 0 && quiet > 200, m);
    std::snprintf(m, sizeof(m), "%s: the converter at full scale is said in %zu of %zu looks", name, seen, loud);
    check(seen == loud && loud > 100, m);
    std::snprintf(m, sizeof(m), "%s: one lock from the start of the signal to its end, %llu of %llu codewords decoded", name,
                  static_cast<unsigned long long>(v[555].rx.codewords_ok), static_cast<unsigned long long>(v[555].rx.codewords));
    check(v[555].rx.acquisitions == 1 && v[555].rx.locks_lost == 0 && v[555].rx.codewords_ok > 0, m);
}

void testLevel(QCoreApplication& app) {
    std::printf("\n--- level: the receive level and the overload alarms ---\n");
    {
        levelOn(app);
        // The baseband loopback has no converter and no gain.
        std::vector<Panel> v;
        (void)runEngine(app, [&](AppState& st, AudioEngineConfig&) {
                            st.stream_configs[0].enabled = true;
                            setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                            toneStreams(st);
                        },
                        8.0, watchPanel(v, 8.0, 0.05));
        size_t alarms = 0;
        for (const Panel& p : v) alarms += (p.clip || p.high) ? 1 : 0;
        char m[200];
        std::snprintf(m, sizeof(m), "%s, baseband loopback: %.1f dBFS shown, an overload said in %zu of %zu looks", "stream",
                      static_cast<double>(v.back().level), alarms, v.size());
        check(alarms == 0 && v.size() > 100, m);
    }
    // The route through the modem's own chain, with 20 dB of RX gain: a level the
    // converter carries, then one it cannot.
    {
        for (const float tx_db : {0.f, 24.f}) {
            std::vector<Panel> v;
            const auto setup = [&](AppState& st, AudioEngineConfig& ec) {
                ec.loopback_real_if = true;
                st.tx_gain_db = tx_db;
                st.modem.rx_gain_db = 20.f;
                st.stream_configs[0].enabled = true;
                setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                toneStreams(st);
            };
            const std::string tap = outDir() + "/engine_monitor_level_tap.f32";
            (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) { setup(st, ec); ec.tx_passband_tap_path = tap; }, 8.0, {});
            const std::vector<float> x = readFloats(tap);
            std::remove(tap.c_str());
            if (x.size() < 6 * 48000) { check(false, "the passband was written"); return; }
            const double sent = 20.0 * std::log10(rmsOf(x, 48000, 6 * 48000));
            (void)runEngine(app, setup, 8.0, watchPanel(v, 8.0, 0.05));
            size_t clip = 0, high = 0, n = 0;
            double level = 0.0;
            for (const Panel& p : v) {
                if (p.t < 2.0) continue;
                ++n;
                clip += p.clip ? 1 : 0;
                high += p.high ? 1 : 0;
                level += static_cast<double>(p.level);
            }
            level /= static_cast<double>(n);
            char m[240];
            std::snprintf(m, sizeof(m), "%s, modem route: %.1f dBFS shown for %.1f, full scale said in %zu and a high level in %zu of %zu looks",
                          "stream", level, sent, clip, high, n);
            check(std::fabs(level - sent) < 1.5 && (tx_db > 0.f ? clip == n : clip + high == 0), m);
        }
    }
    // A file of samples that already went through a receiver's gain.
    AppState st;
    st.rx_meter.converter = false;
    st.rx_meter.update(19.f, 0.01f, false);
    st.updateAlarms();
    const bool file = st.alarm_status.level_high || st.alarm_status.audio_clipped;
    st.rx_meter.converter = true;
    st.updateAlarms();
    check(!file && st.alarm_status.level_high, "a high level is said of a converter's samples, not of a file's");
}

// This end sends for 8 s and receives another station all the time.
void testOtherStation(QCoreApplication& app) {
    std::printf("\n--- other-station: no latency for a signal that is not this end's ---\n");
    {
        const std::string path = outDir() + "/engine_monitor_other.f32";
        writeFloats(path, recordPassband(app, 31.0, 1300.f));
        std::vector<Panel> v;
        std::vector<Step> steps = watchPanel(v, 30.0, 0.1);
        steps.push_back({8.0, [](AudioEngine&, AppState& st) { std::lock_guard<std::mutex> lk(st.mtx); st.tx_enabled = false; }});
        std::stable_sort(steps.begin(), steps.end(), [](const Step& a, const Step& b) { return a.seconds < b.seconds; });
        (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                            ec.loopback_real_if = true;
                            ec.rx_passband_source_path = path;
                            st.stream_configs[0].enabled = true;
                            setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                            toneStreams(st);
                            st.stream_configs[0].tone_freq_hz = 500.f;
                        },
                        30.0, steps);
        std::remove(path.c_str());
        float keyed = 0.f, after = 0.f;
        for (const Panel& p : v) (p.t < 8.0 ? keyed : after) = std::max(p.t < 8.0 ? keyed : after, p.latency);
        char m[240];
        std::snprintf(m, sizeof(m), "%s: at most %.0f ms shown while this end sends, %.0f ms after it stopped (0 = no figure), %llu codewords decoded",
                      "stream", static_cast<double>(keyed), static_cast<double>(after),
                      static_cast<unsigned long long>(v.back().rx.codewords_ok));
        check(keyed == 0.f && after == 0.f && v.back().rx.codewords_ok > 50, m);
    }
}

// The squelch closes in a gap the lock outlives. The signal then rises by 6 dB.
void testSquelchLock(QCoreApplication& app) {
    std::printf("\n--- squelch-lock: the gain after a gap of the signal that the lock outlives ---\n");
    {
        std::vector<float> x = recordPassband(app, 21.0, 500.f);
        if (x.size() < 20 * 48000) { check(false, "the passband was written"); return; }
        const float k = static_cast<float>(0.1 / rmsOf(x, 48000, 480000));
        std::mt19937 r(7);
        std::normal_distribution<float> n(0.f, 0.1f * std::pow(10.f, -45.f / 20.f));
        for (size_t i = 0; i < x.size(); ++i) {
            const double t = static_cast<double>(i) / 48000.0;
            const float g = (t >= 8.0 && t < 8.12) ? 0.f : t >= 12.0 ? 2.f : 1.f;
            x[i] = x[i] * k * g + n(r);
        }
        const std::string path = outDir() + "/engine_monitor_squelch.f32";
        writeFloats(path, x);
        std::vector<Panel> v;
        (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                            ec.loopback_real_if = true;
                            ec.rx_passband_source_path = path;
                            st.modem.enable_rx_squelch = true;
                            st.modem.squelch.open_threshold_db  = -40.f;
                            st.modem.squelch.close_threshold_db = -45.f;
                            st.modem.squelch.hold_samples       = 480;
                            st.stream_configs[0].enabled = true;
                            setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                            toneStreams(st);
                        },
                        20.0, watchPanel(v, 20.0, 0.05), nullptr, false);
        std::remove(path.c_str());
        const auto at = [&](double t) -> const Panel& { return v[static_cast<size_t>(t / 0.05) - 1]; };
        float least = 200.f, most = -200.f;
        for (const Panel& p : v)
            if (p.t > 8.4) { least = std::min(least, p.gain); most = std::max(most, p.gain); }
        const Panel& e = v.back();
        char m[300];
        std::snprintf(m, sizeof(m), "%s: the gain is %.1f dB before the gap and %.1f to %.1f dB after it, %llu locks, %llu lost, "
                      "%llu codewords failed in the gap and %llu later", "stream",
                      static_cast<double>(at(7.9).gain), static_cast<double>(least), static_cast<double>(most),
                      static_cast<unsigned long long>(e.rx.acquisitions), static_cast<unsigned long long>(e.rx.locks_lost),
                      static_cast<unsigned long long>((at(11.9).rx.codewords - at(11.9).rx.codewords_ok) - (at(7.9).rx.codewords - at(7.9).rx.codewords_ok)),
                      static_cast<unsigned long long>((e.rx.codewords - e.rx.codewords_ok) - (at(11.9).rx.codewords - at(11.9).rx.codewords_ok)));
        check(e.rx.acquisitions == 1 && e.rx.locks_lost == 0 && most - least < 0.01f &&
                  std::fabs(most - at(7.9).gain) < 0.01f, m);
    }
}

// The status line and the receive panel against the channel and the receiver:
// known noise and a known clock error.
void testStatusLine(QCoreApplication& app) {
    std::printf("\n--- status-line: the figures shown against the channel's ---\n");
    {
        const char* const name = "stream";
        constexpr double kSnr = 14.0, kPpm = 40.0;
        std::vector<std::pair<Panel, ModemStats>> v;
        double fc = 0.0, band = 0.0;
        std::vector<Step> steps;
        for (int i = 1; i < 180; ++i)
            steps.push_back({0.1 * i, [&, i](AudioEngine& e, AppState& st) {
                                 Panel p;
                                 p.t  = 0.1 * i;
                                 p.rx = e.carrierRxStatsSnapshot(0);
                                 std::lock_guard<std::mutex> lk(st.mtx);
                                 fc = st.modem.center_freq;
                                 v.push_back({p, st.stats});
                             }});
        (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                            ec.loopback_real_if = true;
                            ec.loopback_channel.snr_db    = kSnr;
                            ec.loopback_channel.clock_ppm = kPpm;
                            st.stream_configs[0].enabled = true;
                            setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                            toneStreams(st);
                        },
                        18.0, steps, [&](AudioEngine& e) {
                            const CarrierLinkConfig cfg = e.linkConfigSnapshot(0);
                            const SubcarrierAllocation a = computeAllocation(cfg.ofdm);
                            band = static_cast<double>(a.dataCount() + a.pilotCount()) * cfg.ofdm.sample_rate / static_cast<double>(cfg.ofdm.fft_size);
                        });
        const ModemStats& s = v[175].second;
        const CarrierRxStats& rx = v[175].first.rx;
        double hz = 0.0, ppm = 0.0;
        for (size_t i = 100; i < 170; ++i) { hz += v[i].second.cfo_total_hz / 70.0; ppm += v[i].second.clock_ppm / 70.0; }
        const double snr = kSnr + 10.0 * std::log10(24000.0 / band);
        std::printf("    %s: SNR %.1f dB shown (%.1f in the band), offset %.2f Hz (%.2f), clock %.1f ppm (%.1f), EVM %.1f %% (%.1f), FER %.1e, "
                    "%llu good and %llu bad frames of %llu; codewords %llu of %llu; latency %.2f ms\n", name, static_cast<double>(s.snr_db), snr,
                    hz, -fc * kPpm * 1e-6, ppm, kPpm,
                    static_cast<double>(s.evm_percent), 100.0 * std::pow(10.0, -snr / 20.0), static_cast<double>(s.ber_estimate),
                    static_cast<unsigned long long>(s.frames_ok), static_cast<unsigned long long>(s.frames_bad), static_cast<unsigned long long>(s.frames_rx),
                    static_cast<unsigned long long>(rx.codewords_ok), static_cast<unsigned long long>(rx.codewords), static_cast<double>(s.rt_latency_ms));
        char m[200];
        std::snprintf(m, sizeof(m), "%s: SNR, offset, clock, and frame counts are the channel's and the receiver's, and a latency is shown", name);
        check(std::fabs(s.snr_db - snr) < 1.5 && std::fabs(hz + fc * kPpm * 1e-6) < 0.5 &&
                  std::fabs(ppm - kPpm) < 5.0 && s.frames_bad == 0 && s.frames_ok > 20 && s.rt_latency_ms > 0.f, m);
    }
}

// Something is edited at 8 s without telling the engine, as the panels do for a
// value that needs no rebuild, and carrier 1's mode changes at 12 s.
void testLiveEdits(QCoreApplication& app) {
    std::printf("\n--- live-edits: a mode change after an edit that needs no rebuild ---\n");
    struct Case { const char* name; bool kept; std::function<void(AppState&)> edit; };
    const std::vector<Case> cases = {
        {"RX gain", true, [](AppState& st) { st.modem.rx_gain_db = 1.f; }},
        {"tone level and pitch", true, [](AppState& st) {
             st.stream_configs[0].tone_amplitude = 0.2f;
             st.stream_configs[1].tone_freq_hz   = 1300.f;
         }},
        {"what the engine does not read (a name, alarm limits, link budget, presets)", true, [](AppState& st) {
             std::snprintf(st.stream_configs[1].name, sizeof(st.stream_configs[1].name), "%s", "News");
             st.alarm_thresh.snr_low_db += 1.f;
             st.link_budget.tx_power_w  += 1.f;
             st.presets[4] = st.presets[1];
             st.presets[4].setName("Mine");
             st.active_preset_slot = 4;
         }},
        // This one waits for a rebuild, and must get it.
        {"a stream's bitrate", false, [](AppState& st) { st.stream_configs[1].bitrate_bps += 4000; }}};
    for (const Case& k : cases) {
        CarrierRxStats before, after;
        CarrierLinkConfig cfg;
        std::vector<Step> v;
        v.push_back({8.0, [&](AudioEngine&, AppState& st) { std::lock_guard<std::mutex> lk(st.mtx); k.edit(st); }});
        v.push_back({12.0, [&](AudioEngine& e, AppState& st) {
                         before = e.carrierRxStatsSnapshot(1);
                         {
                             std::lock_guard<std::mutex> lk(st.mtx);
                             st.frame.fec_rate = FECRate::Rate_2_3;
                         }
                         e.onConfigChanged();
                     }});
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) { twoStreamCarriers(st, ec); }, 13.0, v,
                                [&](AudioEngine& e) { after = e.carrierRxStatsSnapshot(1); cfg = e.linkConfigSnapshot(0); });
        printNotices(r);
        const bool kept = after.samples_in > before.samples_in && after.acquisitions == before.acquisitions && after.locks_lost == 0;
        char m[320];
        std::snprintf(m, sizeof(m), "%s: carrier 2's receiver %s (%llu samples taken before the mode change, %llu one second after it)", k.name,
                      kept ? "goes on" : "is built again", static_cast<unsigned long long>(before.samples_in),
                      static_cast<unsigned long long>(after.samples_in));
        check(before.acquisitions == 1 && kept == k.kept &&
                  cfg.tx_mode == static_cast<uint8_t>(linkModeFor(Modulation::QAM256, FECRate::Rate_2_3)), m);
    }
}

// What carrier 1's receiver did, tick by tick.
struct RxLook { double t; bool tuning, locked; };

// The passband of carrier 1 alone, with `hole` in it.
struct HoleRun { std::vector<RxLook> looks; CarrierRxStats rx; uint64_t told = 0; double heard = 0.0; };

using Setup = std::function<void(AppState&, AudioEngineConfig&)>;

HoleRun runHole(QCoreApplication& app, const Setup& plan, const std::string& in, double T, const AudioEngineConfig::SourceHole& hole) {
    HoleRun h;
    Heard ear;
    std::vector<Step> v;
    for (int i = 1; i < static_cast<int>(T * 100.0); ++i)
        v.push_back({0.01 * i, [&h, &ear, i](AudioEngine& e, AppState&) {
                         ear.tick(e);
                         const CarrierRxStats s = e.carrierRxStatsSnapshot(0);
                         uint64_t over = s.acquisitions;
                         for (const uint64_t n : s.acq_failed) over += n;
                         h.looks.push_back({0.01 * i, s.acq_attempts > over, s.acquisitions > s.locks_lost});
                     }});
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                plan(st, ec);
                                ec.rx_passband_source_path = in;
                                ec.rx_source_hole = hole;
                            },
                            T, v, [&h](AudioEngine& e) { h.rx = e.carrierRxStatsSnapshot(0); }, false);
    printNotices(r);
    h.told  = r.end.status.resyncs_forced;
    h.heard = ear.share(500.0, T - 1.0, T);
    return h;
}

// A hole in the capture shifts every symbol boundary behind it. It is noticed
// when the engine looks, up to a full ring (2 s) before the receiver gets there.
// A receiver that tunes in within that time and is told too early has locked again
// when the hole comes; one that takes longer is still at it.
void testHoleOn(QCoreApplication& app, const char* name, const Setup& plan, double T) {
    const std::string in = outDir() + "/engine_monitor_hole.f32";
    (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                        plan(st, ec);
                        ec.tx_passband_tap_path = in;
                    },
                    T + 2.0, {});
    const HoleRun whole = runHole(app, plan, in, T, {});
    double tuning = -1.0, locked = -1.0;
    for (const RxLook& l : whole.looks) {
        if (tuning < 0.0 && l.tuning) tuning = l.t;
        if (locked < 0.0 && l.locked) locked = l.t;
    }
    char m[400];
    std::snprintf(m, sizeof(m), "%s, no hole: the receiver tunes in from %.2f s and locks at %.2f s, %llu codewords, %llu failed, told %llu times", name, tuning, locked,
                  static_cast<unsigned long long>(whole.rx.codewords), static_cast<unsigned long long>(whole.rx.codewords - whole.rx.codewords_ok),
                  static_cast<unsigned long long>(whole.told));
    check(tuning > 0.0 && locked > tuning + 0.1 && whole.rx.codewords > 0 && whole.rx.codewords == whole.rx.codewords_ok && whole.told == 0, m);
    if (tuning < 0.0 || locked < 0.0) { std::remove(in.c_str()); return; }

    const auto at = [](double t) { return static_cast<uint64_t>(std::llround(t * 48000.0)); };
    const double mid = 0.5 * (tuning + locked);
    // Of up to an eighth of a second a lock goes on, and the codewords the hole cuts are all it costs.
    struct Case { const char* name; AudioEngineConfig::SourceHole hole; bool kept = false; };
    for (const Case& k : {Case{"100 samples while tuning in", {at(mid), 100, 0}},
                          Case{"4,800 samples while tuning in", {at(mid), 4800, 0}},
                          Case{"480 samples while locked", {at(locked + 3.0), 480, 0}, true},
                          Case{"4,801 samples, noticed 0.2 s before them while locked", {at(locked + 3.0), 4801, 9600}, true},
                          Case{"48,000 samples, noticed 2 s before them while tuning in", {at(mid + 2.0), 48000, 96000}},
                          Case{"48,000 samples, noticed 2 s before them while locked", {at(locked + 3.0), 48000, 96000}}}) {
        const HoleRun h = runHole(app, plan, in, T, k.hole);
        // The state in the tick before the hole is reached, and the lock after it.
        const double t = static_cast<double>(k.hole.at) / 48000.0;
        bool had = false, gone = false;
        double again = -1.0;
        for (const RxLook& l : h.looks) {
            if (l.t < t - 0.02) had = l.locked;
            else if (!l.locked) gone = true;
            else if (gone && again < 0.0) again = l.t;
        }
        const uint64_t failed = h.rx.codewords - h.rx.codewords_ok, lost = had && !k.kept ? 1 : 0;
        std::snprintf(m, sizeof(m), "%s, %s: told %llu times, %llu of %llu codewords failed, %llu locks made and %llu lost (%s at the hole), "
                      "locked %.2f s after it, the tone in %.0f %% of the last second", name, k.name,
                      static_cast<unsigned long long>(h.told), static_cast<unsigned long long>(failed),
                      static_cast<unsigned long long>(h.rx.codewords), static_cast<unsigned long long>(h.rx.acquisitions),
                      static_cast<unsigned long long>(h.rx.locks_lost), had ? "locked" : "not locked", again < 0.0 ? -1.0 : again - t, 100.0 * h.heard);
        const uint64_t cut = k.kept ? 3 : 0;
        check(h.told == (k.kept ? 0u : 1u) && failed <= cut && h.rx.codewords > 0 && h.rx.locks_lost == lost && h.rx.acquisitions == lost + 1 &&
                  h.looks.back().locked && h.heard >= 0.95, m);   // the voice codec drops a pure tone for 20 ms now and then
    }
    std::remove(in.c_str());
}

// The engine stands still for 2.6 s on an audio device whose capture ring holds
// 2 s: the ring is full of what came before the hole when it goes on. It takes
// at most 100 ms of that in a tick, so the hole comes 20 ticks later at the
// earliest, and the user is told then. The device is miniaudio's null one.
void testHoleOnDevice(bool two) {
    AppState st;
    AudioEngineConfig ec;
    if (two) twoStreamCarriers(st, ec);
    st.device_rate_automatic = false;   // the null device has no rate of its own to choose from
    ec.use_hw_audio = true;
    ec.test_null_device = true;
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    std::atomic<int64_t> went_on{0};
    std::atomic<bool> heard{false};
    std::vector<double> told;   // seconds after the engine went on
    std::string text;
    const auto ns = [] {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    };
    // Called on the engine's thread; read after its end.
    QObject::connect(&eng, &AudioEngine::engineError, &eng, [&](const QString& n) {
        if (!n.startsWith("Capture overrun")) return;
        told.push_back(went_on.load() ? 1e-9 * static_cast<double>(ns() - went_on.load()) : -1.0);
        text = n.toStdString();
        heard = true;
    }, Qt::DirectConnection);
    eng.setEngineConfig(ec);
    eng.startup();
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    auto* stop = new QObject;
    stop->moveToThread(eng.thread());
    QMetaObject::invokeMethod(stop, [&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(2600));
        went_on = ns();
    }, Qt::BlockingQueuedConnection);
    // The notice waits for the receiver to reach the hole, at most 3 s; on a slow
    // computer it takes all of that.
    const int64_t end = ns() + 5000000000;
    while (!heard.load() && ns() < end) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    stop->deleteLater();
    eng.shutdown();
    QCoreApplication::processEvents();
    char m[300];
    std::snprintf(m, sizeof(m), "%s on a device, 2.6 s without the engine: told %zu time(s), %.2f s after it went on ('%s')", two ? "two carriers" : "one carrier",
                  told.size(), told.empty() ? -1.0 : told[0], text.substr(0, 60).c_str());
    check(!told.empty() && told[0] >= 0.15, m);
}

void testCaptureHole(QCoreApplication& app) {
    std::printf("\n--- capture-hole: samples missing from the capture ---\n");
    testHoleOnDevice(false);
    testHoleOnDevice(true);
    testHoleOn(app, "the default carrier", [](AppState& st, AudioEngineConfig&) {
                   (void)setBand(st, {"", 0, 0, 0, 0});
                   st.stream_configs[0].enabled = true;
                   st.stream_configs[0].tone_freq_hz = 500.f;
                   st.stream_configs[0].tone_amplitude = 0.5f;
               }, 9.0);
    testHoleOn(app, "5 kHz at 256-QAM", [](AppState& st, AudioEngineConfig& ec) {
                   twoStreamCarriers(st, ec);
                   st.carrier2.enabled = false;
                   st.stream_configs[1].enabled = false;
               }, 18.0);
}

void waitFor(double seconds) {
    const auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < seconds) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

// A device that is gone is asked to open again every 3 s, and every attempt
// sets its counters back. What is told of lost samples counts on from there.
void testCountersReset(QCoreApplication&) {
    std::printf("\n--- counters-reset: a device that does not open again ---\n");
    HWAudioDevice d;
    RingBuffer tx(4800), rx(960);   // nobody reads rx: it overruns
    HWAudioConfig cfg;
    cfg.sample_rate = 48000;
    const bool up = d.initNullBackend() && d.start(tx, rx, cfg);
    waitFor(0.4);
    d.stop();
    uint64_t events = d.captureOverrunEvents(), frames = d.captureOverrunFrames();
    const uint64_t before = events;
    cfg.capture_name = "no such device";
    const bool again = d.start(tx, rx, cfg);
    const uint64_t e = counterRise(d.captureOverrunEvents(), events), f = counterRise(d.captureOverrunFrames(), frames);
    char m[240];
    std::snprintf(m, sizeof(m), "%llu overruns, the device %s again, its count then %llu: %llu more overruns and %llu more samples reported",
                  static_cast<unsigned long long>(before), again ? "opens" : "does not open", static_cast<unsigned long long>(events),
                  static_cast<unsigned long long>(e), static_cast<unsigned long long>(f));
    check(up && before > 0 && !again && e == 0 && f == 0, m);
    uint64_t seen = 7;
    const bool counts = counterRise(9, seen) == 2 && counterRise(3, seen) == 3 && counterRise(3, seen) == 0;
    check(counts, "a count that went on, one set back, and one that stands");
}

// A computer that is too slow for good: the engine's thread is held for 500 ms
// again and again, so the capture ring stays full and there is always another
// hole ahead. The user has to be told all the same.
void testOverrunNotice(QCoreApplication&) {
    std::printf("\n--- overrun-notice: an engine that stays behind its capture device ---\n");
    AppState st;
    (void)setBand(st, {"", 0, 0, 0, 0});
    AudioEngineConfig ec;
    ec.use_hw_audio = true;
    ec.test_null_device = true;
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    const auto start = std::chrono::steady_clock::now();
    const auto now = [start] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(); };
    std::atomic<double> told{-1.0};
    std::string text;   // written on the engine's thread, read after its end
    QObject::connect(&eng, &AudioEngine::engineError, &eng, [&](const QString& n) {
        if (!n.startsWith("Capture overrun") || told.load() >= 0.0) return;
        text = n.toStdString();
        told = now();
    }, Qt::DirectConnection);
    eng.setEngineConfig(ec);
    eng.startup();
    waitFor(0.5);
    auto* work = new QObject;
    work->moveToThread(eng.thread());
    double lost = -1.0;
    for (int i = 0; i < 80 && told.load() < 0.0 && (lost < 0.0 || now() < lost + 8.0); ++i) {
        QMetaObject::invokeMethod(work, [] { std::this_thread::sleep_for(std::chrono::milliseconds(500)); }, Qt::BlockingQueuedConnection);
        waitFor(0.012);
        if (lost < 0.0 && snapshot(st).status.capture_overruns > 0) lost = now();
    }
    const double end = now();
    work->deleteLater();
    eng.shutdown();
    QCoreApplication::processEvents();
    char m[300];
    std::snprintf(m, sizeof(m), "samples lost from %.1f s on, the user told at %.1f s, the engine held until %.1f s ('%s')",
                  lost, told.load(), end, text.substr(0, 70).c_str());
    check(lost > 0.0 && told.load() >= 0.0 && told.load() <= end && told.load() < lost + 5.0, m);
}

// With every stream switched off the engine sends and plays its own tone. What
// was held at the lock is played whole there too.
void testNoStreams(QCoreApplication& app) {
    std::printf("\n--- no-streams: the audio held at the lock without a stream ---\n");
    Heard h;
    Behind b;
    const double T = 12.0;
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
                                twoStreamCarriers(st, ec);
                                st.carrier2.enabled = false;
                                for (StreamConfig& s : st.stream_configs) s.enabled = false;
                                ec.tone_freq_hz = 500.f;
                                ec.tone_amplitude = 0.4f;
                            }, T, listen(h, T), [&b](AudioEngine& e) { b.look(e, 0); });
    printNotices(r);
    const double t = h.first(500.0);
    char m[240];
    std::snprintf(m, sizeof(m), "the tone from %.2f s on, in %.0f %% of the time after it, %.2f s of audio held at the lock, %llu samples dropped",
                  t, 100.0 * h.share(500.0, t + 0.1, T - 0.1), b.held, static_cast<unsigned long long>(h.dropped.back()));
    check(t > 0.0 && b.held > 1.0 && h.share(500.0, t + 0.1, T - 0.1) >= 0.99 && h.dropped.back() == 0, m);
}

// A pass-through runs and carrier 1 goes to a band whose frame is longer than
// the transmit ring. No frame waits for room in the ring there, so the device
// must not be opened again: the station's composite would stop.
void testPassLongFrame(QCoreApplication& app) {
    std::printf("\n--- pass-long-frame: a long frame beside a pass-through ---\n");
    AppState st;
    (void)setBand(st, {"", 0, 0, 0, 0});
    routingCounts(st, 1, 1);
    PassThroughEntry p;
    p.capture_ch = 0; p.playback_ch = 0; p.delay_samples = 480;
    st.routing.pass_through.push_back(p);
    st.calibration.spectrum_check = false;
    st.tx_enabled = true;
    AudioEngineConfig ec;
    ec.use_hw_audio = true;
    ec.test_null_device = true;
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    QObject::connect(&eng, &AudioEngine::engineError, &app, [](const QString& n) { std::printf("    notice: %s\n", n.left(160).toStdString().c_str()); });
    eng.setEngineConfig(ec);
    eng.startup();
    waitFor(1.5);
    const double ring = eng.txRingHeldSeconds();
    const uint64_t sent = snapshot(st).stats.frames_tx;
    const bool set = setBand(st, {"1 kHz", 1000, 2000, 23.4375, 0.004});
    eng.onConfigChanged();
    waitFor(6.0);
    const CarrierLinkConfig cfg = eng.linkConfigSnapshot(0);
    const Snapshot s = snapshot(st);
    const double after = eng.txRingHeldSeconds();
    eng.shutdown();
    QCoreApplication::processEvents();
    char m[300];
    std::snprintf(m, sizeof(m), "a frame that asks for %.2f s, the ring %.2f s before and %.2f s after the change, %llu frames sent before and %llu after, "
                  "%llu samples missing at the device", AudioEngine::txRingSeconds(cfg), ring, after, static_cast<unsigned long long>(sent),
                  static_cast<unsigned long long>(s.stats.frames_tx), static_cast<unsigned long long>(s.status.playback_underruns));
    check(set && AudioEngine::txRingSeconds(cfg) > ring && after == ring && s.stats.frames_tx > 0, m);
}

}  // namespace

int main(int argc, char** argv) {
    const Program program = {
        {
            {"two-carriers", testTwoCarriersHeard},
            {"same-carrier", testSameCarrier},
            {"rates", testRates},
            {"catch-up", testCatchUp},
            {"card-clock", testCardClock},
            {"late-lock", testLateLock},
            {"tx-queue", testTxQueue},
            {"level", testLevel},
            {"other-station", testOtherStation},
            {"squelch-lock", testSquelchLock},
            {"status-line", testStatusLine},
            {"live-edits", testLiveEdits},
            {"capture-hole", testCaptureHole},
            {"counters-reset", testCountersReset},
            {"overrun-notice", testOverrunNotice},
            {"no-streams", testNoStreams},
            {"pass-long-frame", testPassLongFrame},
        },
        {}};
    return runProgram(program, argc, argv);
}
