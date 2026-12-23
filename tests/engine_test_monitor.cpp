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
 *   squelch-lock     the gain stands still while locked, also after the squelch closed
 *
 * The harness is engine_test_common.hpp.
 */

#include "engine_test_common.hpp"

#include <complex>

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
void twoStreamCarriers(AppState& st, AudioEngineConfig& ec) {
    ec.stream_air = true;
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
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
                                ec.stream_air = true;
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
                                    check(carriersProblem(st, nullptr, nullptr, true).empty(),
                                          "the carriers are accepted: '" + carriersProblem(st, nullptr, nullptr, true) + "'");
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
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                ec.stream_air = true;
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

// A plan of its own on carrier 1, `lo` to `hi` Hz.
bool planCarrier(AppState& st, double lo, double hi, double spacing_hz, double cp_s) {
    CarrierSpec s;
    s.segments.push_back({lo, hi});
    s.subcarrier_spacing_hz = spacing_hz;
    s.cp_duration_s = cp_s;
    const CarrierPlan p = derivePlan(48000, s);
    if (!p.ok) { check(false, "the plan is accepted: " + p.refusal); return false; }
    st.modem.sample_rate = 48000;
    detail::applyPlanNumerology(st.ofdm, p.ofdm);
    st.modem.center_freq = static_cast<float>(p.center_hz);
    st.ofdm.target_bw_hz = st.modem.signal_bw;
    st.plan1 = s;
    return true;
}

// The device is miniaudio's null one: it takes 48,000 samples a second in real
// time and plays nowhere, so this section runs on the wall clock.
void testTxQueue(QCoreApplication& app) {
    std::printf("\n--- tx-queue: long frames on an audio device ---\n");
    struct Case { const char* name; double lo, hi, spacing, cp, seconds; };
    for (const Case& k : {Case{"the default carrier", 0, 0, 0, 0, 4.0}, Case{"1.5 kHz at 31.25 Hz", 1000, 2500, 31.25, 0.004, 9.0},
                          Case{"1 kHz at 23.4 Hz", 1000, 2000, 23.4375, 0.004, 13.0}}) {
        AppState st;
        st.stream_configs[0].enabled = true;
        st.device_rate_automatic = false;
        st.modem.sample_rate = 48000;
        if (k.hi > 0 && !planCarrier(st, k.lo, k.hi, k.spacing, k.cp)) continue;
        setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
        st.tx_enabled = true;
        AudioEngineConfig ec;
        ec.stream_air = true;
        ec.use_hw_audio = true;
        ec.test_null_device = true;
        DataBridge bridge(st);
        AudioEngine eng(st, bridge);
        std::vector<std::string> notices;
        QObject::connect(&eng, &AudioEngine::engineError, &app, [&](const QString& m) { notices.push_back(m.toStdString()); });
        eng.setEngineConfig(ec);
        eng.startup();
        const auto t0 = std::chrono::steady_clock::now();
        const auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
        double first = -1.0, most_ms = 0.0;
        uint64_t dry = 0;
        while (now() < k.seconds) {
            QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            const Snapshot s = snapshot(st);
            most_ms = std::max(most_ms, static_cast<double>(s.status.tx_queue_ms));
            // The queue is empty until the first frame; a gap after that is one in the signal.
            if (first < 0.0 && s.stats.frames_tx > 0 && s.status.tx_queue_ms > 0.f) { first = now(); dry = s.status.playback_underruns; }
            if (first >= 0.0 && now() < first + 0.1) dry = s.status.playback_underruns;
        }
        const Snapshot s = snapshot(st);
        const CarrierLinkConfig cfg = eng.linkConfigSnapshot(0);
        eng.shutdown();
        QCoreApplication::processEvents();
        for (const auto& n : notices) if (n.find("monitor is off") == std::string::npos) std::printf("    notice: %s\n", n.substr(0, 200).c_str());
        const double fs = cfg.ofdm.sample_rate, frame = static_cast<double>(carrierFrameSamples(cfg)) / fs,
                     whole = frame + static_cast<double>(carrierPreambleSamples(cfg)) / fs;
        char m[400];
        std::snprintf(m, sizeof(m), "%s: the first frame lasts %.3f s; %llu frames sent in %.0f s, %llu samples missing at the device after the first, "
                      "at most %.0f ms queued (a queue of %.2f s)", k.name, whole, static_cast<unsigned long long>(s.stats.frames_tx), k.seconds,
                      static_cast<unsigned long long>(s.status.playback_underruns - dry), most_ms, eng.txRingHeldSeconds());
        // One frame on top of the 100 ms lead, whatever the queue could hold.
        check(first >= 0.0 && s.stats.frames_tx >= static_cast<uint64_t>((k.seconds - 1.0) / whole) + 1 &&
                  s.status.playback_underruns == dry && most_ms <= 1000.0 * (whole + 0.15), m);
    }
    CarrierLinkConfig cfg = makeCarrierLinkConfig(OFDMParams{}, CarrierModes{{static_cast<uint8_t>(linkModeFor(Modulation::QPSK, FECRate::Rate_1_2))}});
    const bool fine = AudioEngine::txRingProblem(cfg).empty();
    cfg.frame.symbols_per_frame = static_cast<size_t>(60.0 / cfg.ofdm.symbolDuration());
    const std::string why = AudioEngine::txRingProblem(cfg);
    check(fine && !why.empty(), "a frame of a minute is refused: '" + why + "'");
}

// ---- What the listener reads ----

// The passband of this end's own transmitter with a tone of `hz`, `seconds` long.
std::vector<float> recordPassband(QCoreApplication& app, bool stream, double seconds, float hz) {
    const std::string tap = outDir() + "/engine_monitor_level_tap.f32";
    (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                        ec.stream_air = stream;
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
void levelOn(QCoreApplication& app, bool stream) {
    const char* const name = stream ? "stream" : "old";
    std::vector<float> x = recordPassband(app, stream, 25.0, 500.f);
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
                                  ec.stream_air = stream;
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
    for (const bool stream : {false, true}) {
        levelOn(app, stream);
        // The baseband loopback has no converter and no gain.
        std::vector<Panel> v;
        (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                            ec.stream_air = stream;
                            st.stream_configs[0].enabled = true;
                            setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                            toneStreams(st);
                        },
                        8.0, watchPanel(v, 8.0, 0.05));
        size_t alarms = 0;
        for (const Panel& p : v) alarms += (p.clip || p.high) ? 1 : 0;
        char m[200];
        std::snprintf(m, sizeof(m), "%s, baseband loopback: %.1f dBFS shown, an overload said in %zu of %zu looks", stream ? "stream" : "old",
                      static_cast<double>(v.back().level), alarms, v.size());
        check(alarms == 0 && v.size() > 100, m);
    }
    // The route through the modem's own chain, with 20 dB of RX gain: a level the
    // converter carries, then one it cannot.
    for (const bool stream : {false, true}) {
        for (const float tx_db : {0.f, 24.f}) {
            std::vector<Panel> v;
            const auto setup = [&](AppState& st, AudioEngineConfig& ec) {
                ec.stream_air = stream;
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
                          stream ? "stream" : "old", level, sent, clip, high, n);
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
    for (const bool stream : {false, true}) {
        const std::string path = outDir() + "/engine_monitor_other.f32";
        writeFloats(path, recordPassband(app, stream, 31.0, 1300.f));
        std::vector<Panel> v;
        std::vector<Step> steps = watchPanel(v, 30.0, 0.1);
        steps.push_back({8.0, [](AudioEngine&, AppState& st) { std::lock_guard<std::mutex> lk(st.mtx); st.tx_enabled = false; }});
        std::stable_sort(steps.begin(), steps.end(), [](const Step& a, const Step& b) { return a.seconds < b.seconds; });
        (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                            ec.stream_air = stream;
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
                      stream ? "stream" : "old", static_cast<double>(keyed), static_cast<double>(after),
                      static_cast<unsigned long long>(v.back().rx.codewords_ok));
        check(keyed == 0.f && after == 0.f && v.back().rx.codewords_ok > 50, m);
    }
}

// The squelch closes in a gap the lock outlives. The signal then rises by 6 dB.
void testSquelchLock(QCoreApplication& app) {
    std::printf("\n--- squelch-lock: the gain after a gap of the signal that the lock outlives ---\n");
    for (const bool stream : {false, true}) {
        std::vector<float> x = recordPassband(app, stream, 21.0, 500.f);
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
                            ec.stream_air = stream;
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
                      "%llu codewords failed in the gap and %llu later", stream ? "stream" : "old",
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
    for (const bool stream : {false, true}) {
        const char* const name = stream ? "stream" : "old";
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
                            ec.stream_air = stream;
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

}  // namespace

int main(int argc, char** argv) {
    const Program program = {
        {
            {"two-carriers", testTwoCarriersHeard},
            {"same-carrier", testSameCarrier},
            {"rates", testRates},
            {"catch-up", testCatchUp},
            {"late-lock", testLateLock},
            {"tx-queue", testTxQueue},
            {"level", testLevel},
            {"other-station", testOtherStation},
            {"squelch-lock", testSquelchLock},
            {"status-line", testStatusLine},
        },
        {}};
    return runProgram(program, argc, argv);
}
