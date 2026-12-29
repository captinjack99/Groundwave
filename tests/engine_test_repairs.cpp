/**
 * @file engine_test_repairs.cpp
 * @brief Cases 13 to 16: calibration and burst start, routing, and the fix rounds.
 */

#include "engine_test_common.hpp"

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

// The numerology of the 5 kHz carrier at 67 kHz (14b and the calibration
// cases): the stream format's frame counter needs at least 8 pilots. FFT 512
// with pilot spacing 4 gives 13; FFT 256 leaves 6 and nothing is built.
void narrowNumerology(AppState& st) {
    st.ofdm.fft_size      = 512;
    st.ofdm.pilot_spacing = 4;
    st.ofdm.cyclic_prefix = CyclicPrefix::CP_1_4;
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
        narrowNumerology(st);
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

    // The tap minus the delayed source is the carrier alone. It is measured
    // from one second in, so a shorter tap has nothing to measure.
    if (tap.size() <= delay + 2 * static_cast<size_t>(fs)) {
        check(false, "run 1: the carrier was not built or the tap stopped early (" +
                         std::to_string(tap.size()) + " samples)");
        return;
    }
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
    // The tap holds 8 s of carrier: 8 frames of 0.947 s, of which the receiver
    // needs 5 to tune in and then decodes what it held (6 measured).
    for (const auto& nn : r2.notices) std::printf("    run 2 notice: %s\n", nn.c_str());
    std::printf("  run 2: %s, EVM %.1f dB\n", counts(r2.end.stats).c_str(),
                evmDb(r2.end.stats.evm_percent));
    check(r2.end.stats.sync_state >= SyncState::Locked && r2.end.stats.frames_bad == 0 &&
              r2.end.stats.frames_ok >= 5,
          "run 2 locks on the carrier under a composite 20 dB above it: no bad frame, "
          "at least 5 ok (" + counts(r2.end.stats) + ")");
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
    // 7 s of carrier in frames of 0.222 s is 31 frames (30 measured).
    check(rq.end.stats.frames_ok >= 25 && rq.end.stats.frames_bad == 0,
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
    // 10 s in frames of 0.672 s (FFT 128 at 12 kHz): 13 sent, 11 ok measured.
    check(r.end.stats.sync_state >= SyncState::Locked && r.end.stats.frames_bad == 0 &&
              r.end.stats.frames_ok >= 9,
          "the I/Q carrier locks through I and Q: no bad frame, at least 9 ok (" +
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
    // 12 s in frames of 0.947 s on both carriers (FFT 512): 11 ok each measured.
    check(s1.sync_state >= SyncState::Locked && s1.frames_bad == 0 && s1.frames_ok >= 9,
          "carrier 1 locked, no bad frame, at least 9 ok (" + counts(s1) + ")");
    check(c2.running && c2.stats.sync_state >= SyncState::Locked &&
              c2.stats.frames_bad == 0 && c2.stats.frames_ok >= 9,
          "carrier 2 running, locked, no bad frame, at least 9 ok (" + counts(c2.stats) + ")");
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
    narrowNumerology(st);
    setModcod(st, Modulation::QAM64, FECRate::Rate_3_4);
    routingCounts(st, 1, 1);
    st.carrier1_injection_percent = injection_percent;
}

// The tap minus the delayed source is what the carrier added. Peak (the 1e-4
// exceedance level) of it from sample `from` on.
std::vector<float> tapMinusSource(const std::vector<float>& tap, const std::vector<float>& src,
                                  size_t delay) {
    // A tap no longer than the delay holds no carrier: an empty result, which
    // the caller's length check fails.
    if (tap.size() <= delay) return {};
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
    // Keyed after the pilot and the spectrum check, then a frame each 0.947 s
    // (9 measured in 12 s).
    check(r1.end.stats.frames_tx >= 7, "the carrier transmitted (" + counts(r1.end.stats) + ")");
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
              r2.end.stats.frames_ok >= 6,
          "run 2 decodes the tap: no bad frame, at least 6 ok (" + counts(r2.end.stats) + ")");
}

// 13b. A signal on the carrier's segment refuses the key-up; the pass-through
// stays exact; after the signal is gone the next key-up is checked again and
// goes out.
void testCalibrationSpectrum(QCoreApplication& app) {
    std::printf("\n=== 13b. Spectrum check before key-up ===\n");
    const double fs = 192000.0;
    // The second key-up at 8 s is followed by 2 s of check and about 12 frames
    // of 0.947 s: the receiver of run 2 needs 5 of them to tune in.
    const size_t delay = 480, secs = 22, tone_secs = 6;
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
    check(r.end.stats.frames_tx >= 8,
          "after the signal ended the next key-up was checked and went out (" +
              counts(r.end.stats) + ")");
    const Run r2 = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        calCarrier(st, 0.0);
        ec.rx_passband_source_path = tap;
    }, static_cast<double>(secs) + 1.0, {}, nullptr, false);
    std::printf("  decode of the tap: %s\n", counts(r2.end.stats).c_str());
    check(r2.end.stats.sync_state >= SyncState::Locked && r2.end.stats.frames_bad == 0 &&
              r2.end.stats.frames_ok >= 8,
          "the tap decodes: no bad frame, at least 8 ok (" + counts(r2.end.stats) + ")");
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
    // Every measurement below reads the tap: without the carrier there is no
    // tap, and nothing to read.
    // The tap holds what was made: 2.5 s of tone, then the carrier keyed at
    // 4 s in whole frames of 0.947 s from the next preamble slot.
    if (t.size() <= static_cast<size_t>(8.5 * fs)) {
        check(false, "the carrier was not built or the tap stopped early: it holds " +
                         std::to_string(t.size()) + " samples of the tone and the carrier");
        return;
    }
    check(true, "the tap holds the tone and the carrier");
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
    check(r.end.stats.frames_tx >= 6, "the carrier transmitted (" + counts(r.end.stats) + ")");
}

// ---------------------------------------------------------------------------
// Case 13d and 13e (burst start and the wide offset), and the squelch-off
// measurement. A key cycle is key-off for `off` seconds then key-on for `on`.
// ---------------------------------------------------------------------------

struct BurstPt {
    double t = 0.0;
    unsigned long long ok[2] = {0, 0}, bad[2] = {0, 0}, tx[2] = {0, 0}, acq[2] = {0, 0};
    float agc = 0.f;
};

BurstPt grabPt(AudioEngine& eng, AppState& st, double t) {
    const Snapshot s = snapshot(st);
    BurstPt p;
    p.t = t;
    p.ok[0]  = s.stats.frames_ok;  p.bad[0] = s.stats.frames_bad;  p.tx[0] = s.stats.frames_tx;
    p.ok[1]  = s.status.carrier2.stats.frames_ok;
    p.bad[1] = s.status.carrier2.stats.frames_bad;
    p.tx[1]  = s.status.carrier2.stats.frames_tx;
    p.acq[0] = eng.acquisitionCount(); p.acq[1] = s.status.carrier2.acquisitions;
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
        steps.push_back({off, [=, &b](AudioEngine& eng, AppState& st) {
                             b.at_off[kk] = grabPt(eng, st, off);
                             setKey(false, st);
                         }});
        steps.push_back({on, [=, &b](AudioEngine& eng, AppState& st) {
                             setKey(true, st);
                             b.at_on[kk] = grabPt(eng, st, on);
                         }});
        for (double t = on + 0.05; t < on + on_s - 1e-6; t += 0.05)
            steps.push_back({t, [=, &b](AudioEngine& eng, AppState& st) {
                                 b.probes[kk].push_back(grabPt(eng, st, t));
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
    bool lock_kept = false;   // no tune-in from the key-off before the burst to the gap after it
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
        s.lock_kept = next_on.acq[c] == b.at_off[kk].acq[c];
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

// 13d. Burst start: no bad frame of the burst, at most 2 in each gap, every
// burst's first frame decoded within the tune-in bound, and the AGC gain at
// that frame within 0.5 dB of the gain at the end of the burst. A burst is
// 9 s: the key-on waits up to one preamble interval (0.947 s here) and the
// receiver tunes in over 5 frames and decodes what it held (first frame out
// 6.1 s after the key-on). The gap is 3 s, so that a frame of the burst before
// is judged inside the gap and not after the next key-on.
void testBurstStart(QCoreApplication& app) {
    std::printf("\n=== 13d. Burst start: two carriers, squelch on, 64-QAM 3/4, 6 key cycles of 3 s off and 9 s on ===\n");
    const BurstRun b = runBursts(app, [](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        useFullCadence(st);   // the key-on wait and the gaps below are reckoned in preamble intervals
        st.carrier2.ofdm.modulation = Modulation::QAM64;
        st.carrier2.frame.fec_rate  = FECRate::Rate_3_4;
        st.modem.enable_rx_squelch = true;
        ec.loopback_channel.snr_db = 30.0;
    }, 4.0, 6, 9.0, 3.0);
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
            if (s.bad != 0) {
                std::printf("    failed frames:");
                unsigned long long n = b.at_on[kk].bad[c];
                for (const BurstPt& p : b.probes[kk])
                    if (p.bad[c] != n) { std::printf(" %.2f s after key-on (%llu good by then)", p.t - b.at_on[kk].t, p.ok[c] - b.at_on[kk].ok[c]); n = p.bad[c]; }
                std::printf("\n");
            }
            if (s.tx_through >= 0)
                std::printf("    made %lld, decoded by the end of the next gap %lld\n", s.tx_through, s.ok_through);
            if (s.tx_through >= 0 && s.ok_through != s.tx_through) all_decoded = false;
            // The lock of the burst before may still end, on one more frame of
            // nothing, up to 1.1 s into this burst; of the burst itself none fails.
            unsigned long long bad_after = 0, before = 0;
            for (const BurstPt& p : b.probes[kk]) {
                if (p.ok[c] == b.at_on[kk].ok[c]) before = p.bad[c] - b.at_on[kk].bad[c];
                bad_after = p.bad[c] - b.at_on[kk].bad[c] - before;
            }
            if (before > 1 || bad_after != 0) keyed_clean = false;
            if (gap > 2) gaps_short = false;
            // Key-on wait (0.947) + 5 frames (4.73) + the frame in flight (0.947).
            if (s.first_s < 0.0 || s.first_s > 6.7) first_ok = false;
            if (c == 0 && std::fabs(static_cast<double>(s.agc_first - s.agc_steady)) > 0.5) agc_ok = false;
        }
    }
    check(keyed_clean, "no bad frame of a burst, and at most one of the lock before it, either carrier");
    check(gaps_short, "at most 2 bad frames in each key-off gap, either carrier");
    check(first_ok, "every burst of both carriers decodes a frame within 6.7 s of the key-on");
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
            lc = makeCarrierLinkConfig(p.ofdm, CarrierModes{{0}});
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
        // 20 s in frames of 1.512 s: 11 sent, 10 ok measured.
        check(s.sync_state >= SyncState::Locked && w.acq >= 1 && s.frames_ok >= 8,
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
        check(w.h.handovers >= 1 && !w.h.wide && ms.frames_ok >= 8, "locked and handed over (lower order)");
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
        // 60 s in frames of 1.512 s: 34 ok measured.
        check(ms.frames_bad == w.bad_at_3s && ms.frames_ok >= 30,
              "the soak decodes with no bad frame after 3 s (" + counts(ms) + ")");
    }
    // Range 0, no shift: the handover does not run, so the run is the same as
    // before it existed (the same two figures printed by the run at the
    // commit before).
    const WideRun z = runWide(app, 0.0, 0.0, 20.0);
    const ModemStats& s = z.run.end.stats;
    std::printf("  range 0, no shift: %s, SNR %.2f dB, wide %d, handovers %llu\n", counts(s).c_str(),
                static_cast<double>(s.snr_db), z.h.wide ? 1 : 0,
                static_cast<unsigned long long>(z.h.handovers));
    // 11 frames of 1024-QAM 8/9 at 45 dB. The first one could fail, by where in the
    // 64-frame count the carrier starts, while the AGC's steps reached the receiver (16e).
    check(s.sync_state >= SyncState::Locked && s.frames_bad == 0 && s.frames_ok >= 9 && z.h.handovers == 0,
          "range 0: locked, no bad frame, no handover");
}

// Squelch off: every burst decodes, and every frame made in it decodes, at
// 64-QAM 2/3 with channel noise 30 dB under the carrier. A burst holds the
// tune-in: 3 s on the modem route (frames of 0.222 s, a preamble each 4th,
// first frame 1.2 s after the key-on), 9 s on the summed route (frames of
// 0.947 s, first frame 6.1 s after it).
//
// That holds from most places in the frame count, not from all. Measured from
// 12 places a superframe with gaps of 0.2 to 3 s: the modem route lost 1 frame
// in 1,512 bursts. The summed route, behind a gap shorter than its frame, lost
// frames in 5 % of the bursts, mostly one or two: the old lock takes the gap for
// a dropout and is held into the new burst. Behind 1.2 s and more it was 0.5 %.
// (At a gap of 0.5 s, the one here, 2 bursts of 216.)
void testSquelchOffFirstFrame(QCoreApplication& app) {
    std::printf("\n=== 13f. Squelch off: first frame of each burst, 64-QAM 2/3, noise 30 dB under, 10 bursts ===\n");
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
        }, 4.0, 10, route == 0 ? 3.0 : 9.0, 0.5);
        for (const auto& n : b.run.notices) std::printf("    notice: %s\n", n.c_str());
        for (size_t c = 0; c < (route == 0 ? 1u : 2u); ++c) {
            int whole = 0, any = 0, judged = 0;
            for (int k = 0; k < b.cycles; ++k) {
                const BurstStats s = burstStats(b, k, c);
                if (s.first_s >= 0.0) ++any;
                if (s.tx_through >= 0) {
                    ++judged;
                    // A frame is judged by the codewords that end in it. When
                    // the lock outlived the gap, those that end in the first
                    // frame of the burst began in one that was never sent.
                    if (s.ok_through == s.tx_through || (s.lock_kept && s.ok_through == s.tx_through - 1)) ++whole;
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
    {
        // The configuration check and the engine's start check refuse the rate
        // with the one sentence (the converter's own rule), and the engine gives
        // it once.
        AppState probe;
        AudioEngineConfig pec;
        fb1Setup(probe, pec, src, tap);
        fb1RefusedRate(probe);
        const std::string why = carriersProblem(probe);
        check(why.rfind("The converter of carrier 1 could not be built", 0) == 0,
              "run 1: the configuration check refuses the rate with the converter's sentence (" + why + ")");
        check(countNotices(a.r, why.c_str()) == 1,
              "run 1: the engine's start check gave that same sentence once (" +
                  std::to_string(countNotices(a.r, why.c_str())) + ")");
    }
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
                     st.modem.center_freq += 500.f;   // a mode alone changes without a rebuild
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
            // 3.5 s after the rebuild in frames of 0.222 s (12 measured).
            check(r.end.stats.frames_tx >= 10, "run 2: carrier 1 transmits after the rebuild (" +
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

// A mode picked alone needs no rebuild. A request with nothing changed asks for one, and gets it.
void testRequestWithoutChange(QCoreApplication& app) {
    std::printf("\n=== A request to rebuild with nothing changed ===\n");
    uint64_t at_mode = 0, builds = 0;
    (void)runEngine(app, [](AppState& st, AudioEngineConfig&) { st.stream_configs[0].enabled = true; }, 3.0, {
        {1.0, [](AudioEngine& e, AppState& st) {
             {
                 std::lock_guard<std::mutex> lk(st.mtx);
                 setModcod(st, Modulation::QAM16, FECRate::Rate_1_2);
             }
             e.onConfigChanged();
         }},
        {2.0, [&](AudioEngine& e, AppState&) {
             at_mode = e.dspBuildCount();
             e.onConfigChanged();
         }},
    }, [&](AudioEngine& e) { builds = e.dspBuildCount(); });
    check(at_mode == 1 && builds == 2, "one build after a mode was picked (" + std::to_string(at_mode) +
                                           "), a second one on request (" + std::to_string(builds) + ")");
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
    // Run 1: a modulation change at 6.0 s with the engine's settings handed
    // over again, which makes it a soft rebuild (a mode change alone restarts
    // the transmitter and rebuilds nothing).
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
                 const AudioEngineConfig same = e.engineConfig();
                 e.setEngineConfig(same);
                 e.onConfigChanged();
             }},
            {6.01, stamp(3)},
            {6.3, quiet},
            {8.5, quiet},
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
        std::printf("  run 1: fs/percent %.6f at 5.9 s, %.6f at 6.3 s; frames_tx %llu at 6.3 s, %llu at 8.5 s, %llu at the end\n",
                    f59, f63, t63, t66, static_cast<unsigned long long>(r.end.stats.frames_tx));
        check(f59 > 0.0 && f63 == f59, "run 1: the pilot reference is the same after the rebuild, no new pilot wait");
        // The rebuild starts the count again; the next frame starts on a slot
        // up to 0.947 s on.
        check(t66 > t63, "run 1: the carrier was not held after the rebuild (frames_tx " +
                             std::to_string(t63) + " at 6.3 s, " + std::to_string(t66) + " at 8.5 s)");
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
        // The old carrier's frame already made still goes out: up to one frame
        // of 0.947 s after the edit (measured: until 6.44 s).
        const size_t from = static_cast<size_t>(7.0 * fs), to = static_cast<size_t>(7.9 * fs);
        check(fb1Exact(t, 1, comp, 1, delay, from, to),
              "run 2: the composite is bit exact, delayed by 480, from 7.0 s to 7.9 s (carrier silent)");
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
            {8.5, quiet},
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        if (r.before_step.size() != 4) { check(false, "15d run 3: the steps ran"); return; }
        const double f59 = r.before_step[0].status.calibration.fs_per_percent;
        const double f63 = r.before_step[2].status.calibration.fs_per_percent;
        const unsigned long long t63 = r.before_step[2].stats.frames_tx;
        const unsigned long long t66 = r.before_step[3].stats.frames_tx;
        std::printf("  run 3: fs/percent %.6f at 5.9 s, %.6f at 6.3 s; frames_tx %llu at 6.3 s, %llu at 8.5 s\n",
                    f59, f63, t63, t66);
        check(f59 > 0.0 && f63 == f59, "run 3: the pilot reference is kept when only the volts change");
        check(t66 > t63, "run 3: the carrier was not held (frames_tx " + std::to_string(t63) +
                             " at 6.3 s, " + std::to_string(t66) + " at 8.5 s)");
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
        // 10 s in frames of 0.947 s: 9 sent, 9 ok measured.
        check(s1.frames_ok >= 8 && s1.frames_bad == 0 && s1.frames_ok + 1 >= s1.frames_tx,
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
// 1000 Hz), carrier 2 as twoCarrierSetup has it, QPSK 1/2, loopback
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
}

struct Rb3Sample {
    double t = 0.0;
    AudioEngine::RxHandoverInfo h;
    Modulation mod = Modulation::QPSK;
    FECRate fec = FECRate::Rate_1_2;
    uint64_t bursts = 0;
    uint64_t ok = 0, bad = 0;
    SyncState sync = SyncState::Searching;
    uint64_t acq = 0, moves = 0;
};

// A user's change of carrier 1's mode, the way the GUI makes it.
void userMode(AudioEngine& e, AppState& st, Modulation m, FECRate f) {
    {
        std::lock_guard<std::mutex> lk(st.mtx);
        setModcod(st, m, f);
    }
    e.onConfigChanged();
}

// 15g. Carrier 1 keeps its configured mode. At 15 s its transmitter starts
// again in another one without announcing it (16-QAM 1/2 to QPSK 1/2), under the
// running converters: no rebuild, one key-up in all, the receiver tunes in again
// within the bound, and the offset is with the oscillator again.
void testFixB2ModeChange(QCoreApplication& app) {
    std::printf("\n=== 15g. Mode change of carrier 1 keeps the handover and the burst ===\n");
    for (int run = 0; run < 2; ++run) {
        const double shift = run == 0 ? 900.0 : 0.0;
        std::vector<Rb3Sample> smp;
        std::vector<Step> steps;
        for (int i = 1; i < 180; ++i) {
            const double t = 0.25 * i;
            steps.push_back({t, [&smp, t](AudioEngine& e, AppState& st) {
                                 Rb3Sample s;
                                 s.t = t;
                                 s.h = e.rxHandover(0);
                                 const Snapshot sn = snapshot(st);
                                 s.mod = sn.modulation;
                                 s.fec = sn.fec;
                                 s.ok  = sn.stats.frames_ok;
                                 s.bad = sn.stats.frames_bad;
                                 s.sync = sn.stats.sync_state;
                                 s.bursts = e.txBurstStarts(0);
                                 s.acq = e.acquisitionCount();
                                 s.moves = e.carrierRxStatsSnapshot(0).lock_moves;
                                 smp.push_back(s);
                                 if (t == 15.0) e.setTxModcodOverride(Modulation::QPSK, FECRate::Rate_1_2);
                             }});
        }
        uint64_t bursts_end = 0, builds = 0, acq = 0;
        double peak0 = -1.0;
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            rb3Setup(st, ec, shift);
            setModcod(st, Modulation::QAM16, FECRate::Rate_1_2);
        }, 45.0, steps, [&](AudioEngine& e) {
            bursts_end = e.txBurstStarts(0);
            builds = e.dspBuildCount();
            acq = e.acquisitionCount();
            peak0 = e.carrierUnitPeak(0);
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        for (size_t i = 0; i < smp.size(); i += 8)
            std::printf("    %.2f s: %s %s wide %d nco %+.1f hand %llu bursts %llu ok %llu bad %llu %s\n", smp[i].t,
                        modulationName(smp[i].mod), fecRateName(smp[i].fec), smp[i].h.wide ? 1 : 0,
                        smp[i].h.nco_offset_hz, static_cast<unsigned long long>(smp[i].h.handovers),
                        static_cast<unsigned long long>(smp[i].bursts), static_cast<unsigned long long>(smp[i].ok),
                        static_cast<unsigned long long>(smp[i].bad), syncStateName(smp[i].sync));
        if (smp.size() != 179) { check(false, "15g: the steps ran"); return; }
        const Rb3Sample& at = smp[59];   // 15 s, before the change is applied
        // The first sample after the change at which the receiver has moved its
        // lock, or tuned in again, and counted a good frame.
        double back = -1.0;
        uint64_t bad_back = 0;
        for (size_t i = 60; i < smp.size() && back < 0.0; ++i)
            if (smp[i].acq + smp[i].moves > at.acq + at.moves && smp[i].ok > smp[i - 1].ok) { back = smp[i].t - 15.0; bad_back = smp[i].bad; }
        std::printf("  shift %+.0f Hz: %s, acquisitions %llu, back %.2f s after the change, DSP builds %llu, burst starts %llu\n",
                    shift, counts(r.end.stats).c_str(), static_cast<unsigned long long>(acq), back,
                    static_cast<unsigned long long>(builds), static_cast<unsigned long long>(bursts_end));
        check(at.mod == Modulation::QAM16 && at.fec == FECRate::Rate_1_2 && at.ok >= 3,
              "until the change carrier 1 keeps 16-QAM 1/2 and decodes (ok " + std::to_string(at.ok) + ")");
        check(at.bad == 0, "no bad frame before the change, the handover included (" + std::to_string(at.bad) + ")");
        check(r.end.stats.rx_mode == linkModeFor(Modulation::QPSK, FECRate::Rate_1_2), "received in the new mode");
        check(builds == 1 && bursts_end == 1, "no rebuild, and the converter was keyed once (builds " +
                                                  std::to_string(builds) + ", keyed " + std::to_string(bursts_end) + ")");
        // Frames of 1.512 s: the word is read at a preamble over 5 or 6 (9 s),
        // and the key-on wait is 1.5 s.
        check(back > 0.0 && back <= 27.0 && r.end.stats.sync_state >= SyncState::Locked,
              "the receiver decodes the new mode within 27 s of the change (" + std::to_string(back) + " s)");
        check(countNotices(r, "cannot be named") == 0, "no notice says a retune sample cannot be named");
        check(back > 0.0 && smp.back().bad == bad_back, "no bad frame once it is back (" +
                                                            std::to_string(smp.back().bad - bad_back) + ")");
        const AudioEngine::RxHandoverInfo& h = smp.back().h;
        check(!h.wide && std::fabs(h.nco_offset_hz - shift) <= 50.0,
              "at the end the filter is narrow and the oscillator at the shift (NCO " +
                  std::to_string(h.nco_offset_hz) + " Hz)");
        check(peak0 == 0.0, "no injection: the unit peak is 0");
    }
}

// 15h. One carrier on the summed route: a user's mode change restarts the
// transmitter only, so the DSP is built once and the converter keeps its burst;
// with an injection the old unit peak serves until the new one is measured.
void testFixB2OneCarrierMode(QCoreApplication& app) {
    std::printf("\n=== 15h. One carrier on the summed route: a mode change without a DSP rebuild ===\n");
    {
        uint64_t builds = 0, bursts = 0;
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            defaultSeamSetup(st);
            setModcod(st, Modulation::QAM16, FECRate::Rate_1_2);
            routingCounts(st, 1, 1);
            ec.loopback_channel.snr_db = 40.0;
        }, 20.0, {{8.0, [](AudioEngine& e, AppState& st) {
                       userMode(e, st, Modulation::QPSK, FECRate::Rate_1_2);
                   }}},
           [&](AudioEngine& e) { builds = e.dspBuildCount(); bursts = e.txBurstStarts(0); });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const unsigned long long ok_at = r.before_step.empty() ? 0 : r.before_step[0].stats.frames_ok;
        std::printf("  carrier 1 ended at %s %s, %s; ok %llu at the change; DSP builds %llu, burst starts %llu\n",
                    modulationName(r.end.modulation), fecRateName(r.end.fec), counts(r.end.stats).c_str(), ok_at,
                    static_cast<unsigned long long>(builds), static_cast<unsigned long long>(bursts));
        check(!r.before_step.empty() && r.before_step[0].modulation == Modulation::QAM16 &&
                  r.before_step[0].fec == FECRate::Rate_1_2,
              "until the user's change the carrier keeps its configured mode");
        check(r.end.modulation == Modulation::QPSK, "the user's change stands");
        check(builds == 1, "the DSP was built once (" + std::to_string(builds) + ")");
        check(bursts == 1, "the converter was keyed once (" + std::to_string(bursts) + ")");
        // 12 s after the change in frames of 0.222 s, less the tune-in.
        check(r.end.stats.frames_ok >= ok_at + 20 && r.end.stats.sync_state >= SyncState::Locked,
              "the carrier decodes after the change (" + counts(r.end.stats) + ")");
    }
    // The unit peak across a mode change, with the tone's reference (13c's
    // steps). From 4.2 s the new measurements are held on their worker, so the
    // level of the restarted link is the old unit peak until a measurement
    // replaces it, and none does: the figure must stay what it was, and the
    // carrier must go on transmitting.
    {
        struct PeakAt { double t; double peak; unsigned long long tx; };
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
                                 pk.push_back({0.5 * i, e.carrierUnitPeak(0), snapshot(st).stats.frames_tx});
                                 if (i == 18) userMode(e, st, Modulation::QAM64, FECRate::Rate_2_3);
                             }});
        uint64_t builds = 0;
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            calCarrier(st, 10.0);
            st.tx_gain_db = -26.f;
            ec.loopback_channel.snr_db = 40.0;
        }, 18.0, steps, [&](AudioEngine& e) { builds = e.dspBuildCount(); }, false);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const unsigned long long tx_change = pk.size() > 9 ? pk[9].tx : 0;
        std::printf("  with the tone's reference at 10 %%: unit peak %.5f first, %.5f last, frames %llu at the change, %s\n",
                    pk.empty() ? 0.0 : pk.front().peak, pk.empty() ? 0.0 : pk.back().peak, tx_change,
                    counts(r.end.stats).c_str());
        bool kept = !pk.empty() && pk.front().peak > 0.0;
        for (const PeakAt& q : pk) kept = kept && q.peak == pk.front().peak;
        check(builds == 1 && r.end.modulation == Modulation::QAM64,
              "the mode changed without a rebuild (builds " + std::to_string(builds) + ")");
        check(kept, "the mode change kept the old unit peak while the new measurement was held");
        // 9 s after the change in frames of 0.947 s.
        check(tx_change >= 3 && r.end.stats.frames_tx >= tx_change + 6,
              "the carrier went on transmitting across the change (" + counts(r.end.stats) + ")");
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
            // 7 s less the 2 s check, in frames of 0.947 s (4 measured).
            check(end.stats.frames_tx >= 3, "the carrier transmitted (" + counts(end.stats) + ")");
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
            check(tx_released >= 4, "the carrier transmits once the figure exists (" +
                                         std::to_string(tx_released) + " frames)");
        }
    }
}

// 15n. A drifting carrier through the engine: the channel's frequency ramps by
// 3 Hz/s, and the engine hands the drift to the oscillator again and again while
// the lock holds. The receiver tunes in on this plan under at most 4 Hz/s
// (CarrierLinkConfig::follow_drift_rate): it measures over 5 frames of 1.512 s,
// and at 5 Hz/s it never locks. Two runs of 60 s: QPSK 1/2 at 20 dB (measured:
// 33 ok of 35 sent, 0 bad, 15 drift handovers) and 64-QAM 2/3 at 35 dB
// (measured: 33 ok, 1 bad, 15 drift handovers), neither losing the lock. With one
// preamble a superframe the pilots alone read the drift, and the first three
// 64-QAM frames fail before it is known (35 ok of 39 sent).
void testFixB2Drift(QCoreApplication& app) {
    std::printf("\n=== 15n. A drifting carrier: 3 Hz/s on the 13e plan ===\n");
    CarrierPlan plan;
    const double range = largestSsbRange(plan);
    check(range > 0.0, "the band plan accepts an acquisition range");
    if (range <= 0.0) return;
    struct DriftCase { const char* name; Modulation mod; FECRate fec; double snr; };
    const DriftCase cases[] = {{"QPSK 1/2 at 20 dB", Modulation::QPSK, FECRate::Rate_1_2, 20.0},
                               {"64-QAM 2/3 at 35 dB", Modulation::QAM64, FECRate::Rate_2_3, 35.0}};
    for (const DriftCase& dc : cases) {
        std::printf("  -- %s\n", dc.name);
        const WideRun w = runWide(app, range, 0.0, 60.0, dc.mod, dc.fec, dc.snr, 3.0);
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
        const unsigned least = dc.mod == Modulation::QPSK ? 90 : 87;
        check(s.frames_tx > 0 && 100 * s.frames_ok >= least * s.frames_tx && s.frames_ok >= 20,
              "at least " + std::to_string(least) + " % of the frames sent decode, and 20 ok (" + counts(s) + ")" + tag);
        // Measured: QPSK 33 ok, 0 bad of 35; 64-QAM 33 ok, 1 bad of 35.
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

// 15j. The tone reference's lifetime.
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

// 15k. One spectrum policy and the checked entry.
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
        // 12 s less the pilot and the check, in frames of 0.947 s (9 measured).
        check(r.end.stats.frames_tx >= 7, "run 1: the carrier transmitted (" + counts(r.end.stats) + ")");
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

// 15l. An automatic rate of 0 at the start is retried.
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
        // At 192 kHz the default FFT leaves 6 pilots and the plan is refused
        // before the rates are compared; FFT 1024 gives a plan that is judged.
        st.ofdm.fft_size = 1024;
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
    check(countNotices(r, "share one I/Q pair") == 0 && refusals(r) == 0,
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
    // The carrier (67000 Hz, 5 kHz wide, spacing 93.75 Hz): its segment, the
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
    // 8 s in frames of 0.672 s: 10 sent, 9 ok measured on each.
    check(s1.sync_state >= SyncState::Locked && s1.frames_bad == 0 && s1.frames_ok >= 7,
          "carrier 1 locks on pair (0,1): no bad frame, at least 7 ok (" + counts(s1) + ")");
    check(c2.running && c2.stats.sync_state >= SyncState::Locked &&
              c2.stats.frames_bad == 0 && c2.stats.frames_ok >= 7,
          "carrier 2 locks on pair (2,3): no bad frame, at least 7 ok (" + counts(c2.stats) + ")");
    // The two notices are the stream-rate remark of toneStreams; a refusal
    // sentence says neither carrier transmits.
    check(refusals(r) == 0 && countNotices(r, "cannot") == 0 &&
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
// new figure exists; a mode change does not move it and keeps transmitting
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
    }, 12.0, {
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
    // At least 4.5 s after the release, in frames of 0.947 s.
    check(r.end.stats.frames_tx >= tx_c + 3,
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
        check(countNotices(r, "DC blocker") == 0 && refusals(r) == 0, m);
        std::snprintf(m, sizeof(m), "1024-QAM 8/9 at %.0f Hz: the carrier transmits and decodes (%s)",
                      static_cast<double>(cutoff), counts(r.end.stats).c_str());
        // 8 frames in the 6 s. The first one failed in 9 of 192 starts while the
        // AGC's steps reached the receiver (16e), and in none of 192 since.
        check(r.end.stats.frames_tx > 0 && r.end.stats.frames_ok >= 5 && r.end.stats.frames_bad == 0, m);
    }
}

// 16e. The AGC tracks until the receiver reports a preamble, and that is after
// the first symbols of the first frame. Its steps are kept from the receiver: with
// a loop that moves by up to 3 dB a symbol every frame decodes, the first one too,
// wherever in the frame count the carrier starts.
void testFirstFrameGain(QCoreApplication& app) {
    std::printf("\n=== 16e. First frame of a lock behind an AGC that still moves ===\n");
    for (int start = 0; start < 4; ++start) {
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            iqPlanSetup(st);
            setModcod(st, Modulation::QAM1024, FECRate::Rate_8_9);
            st.modem.agc.attack_ms   = 1.f;
            st.modem.agc.release_ms  = 1.f;
            st.modem.agc.max_step_db = 3.f;
            ec.loopback_channel.snr_db = 45.0;
            ec.loopback_channel.seed   = 100u + static_cast<uint32_t>(start);
        }, 6.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const ModemStats& s = r.end.stats;
        // 8 frames of 0.671 s in the 6 s; the last may still be on its way.
        check(s.frames_bad == 0 && s.frames_ok >= 6 && s.frames_ok + 2 >= s.frames_tx,
              "1024-QAM 8/9 behind a fast AGC: every frame of the lock decodes (" + counts(s) + ")");
    }
}

int main(int argc, char** argv) {
    const Program program{
        {
            {"legacy-device", testLegacyDevice},
            {"pass-exact", testPassThroughExact},
            {"capture-channels", testCaptureChannelsIndependent},
            {"iq-route", testIqRoute},
            {"full-scale", testFullScale},
            {"pass-carrier", testPassThroughWithCarrier},
            {"cal-pilot", testCalibrationPilot},
            {"cal-spectrum", testCalibrationSpectrum},
            {"cal-tone", testCalibrationTone},
            {"burst-start", testBurstStart},
            {"wide-offset", testWideOffset},
            {"squelch-off", testSquelchOffFirstFrame},
            {"fixb1-refused", testFixB1Refused},
            {"fixb1-rebuild", testFixB1Rebuild},
            {"rebuild-request", testRequestWithoutChange},
            {"fixb1-calibration", testFixB1Calibration},
            {"fixb1-margin", [](QCoreApplication&) { testFixB1Margin(); }},
            {"fixb2-blocked", testFixB2Blocked},
            {"fixb2-mode", testFixB2ModeChange},
            {"fixb2-mode-one", testFixB2OneCarrierMode},
            {"fixb2-unit-peak", testFixB2UnitPeak},
            {"fixb2-drift", testFixB2Drift},
            {"fixb2-tone-ref", testFixB2ToneRef},
            {"fixb2-checked-entry", testFixB2CheckedEntry},
            {"fixb2-rate-retry", testFixB2RateRetry},
            {"fixb2-rate-below", testFixB2RateBelowOfdm},
            {"fixb2-iq-pair", testFixB2IqPair},
            {"fixb2-ref-band", testFixB2ReferenceBand},
            {"fixd-iq-pairs", testFixDIqPairs},
            {"fixd-ref-band", testFixDReferenceBand},
            {"fixd-peak-moved", testFixDPeakMoved},
            {"fixd-dc-blocker", testFixDDcBlocker},
            {"first-frame-gain", testFirstFrameGain},
        },
        {
            {"routing", {"legacy-device", "pass-exact", "capture-channels", "iq-route", "full-scale", "pass-carrier"}},
            {"calibration", {"cal-pilot", "cal-spectrum", "cal-tone"}},
            {"burst", {"burst-start", "wide-offset", "squelch-off"}},
            {"burst-d", {"burst-start"}},
            {"burst-e", {"wide-offset"}},
            {"burst-f", {"squelch-off"}},
            {"drift", {"fixb2-drift", "fixb2-iq-pair"}},
            {"fixd", {"fixd-iq-pairs", "fixd-ref-band", "fixd-peak-moved", "fixd-dc-blocker", "first-frame-gain"}},
            {"fixb1", {"fixb1-refused", "fixb1-rebuild", "fixb1-calibration", "fixb1-margin"}},
            {"fixb2", {"fixb2-blocked", "fixb2-mode", "fixb2-mode-one", "fixb2-unit-peak", "fixb2-drift", "fixb2-tone-ref", "fixb2-checked-entry", "fixb2-rate-retry", "fixb2-rate-below", "fixb2-iq-pair", "fixb2-ref-band", "fixd-iq-pairs", "fixd-ref-band", "fixd-peak-moved", "fixd-dc-blocker", "first-frame-gain"}},
            {"fixb", {"fixb1-refused", "fixb1-rebuild", "fixb1-calibration", "fixb1-margin", "fixb2-blocked", "fixb2-mode", "fixb2-mode-one", "fixb2-unit-peak", "fixb2-drift", "fixb2-tone-ref", "fixb2-checked-entry", "fixb2-rate-retry", "fixb2-rate-below", "fixb2-iq-pair", "fixb2-ref-band", "fixd-iq-pairs", "fixd-ref-band", "fixd-peak-moved", "fixd-dc-blocker", "first-frame-gain"}},
        }};
    return runProgram(program, argc, argv);
}
