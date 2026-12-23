/**
 * @file engine_test_carriers.cpp
 * @brief Cases 9 to 12: two carriers, the Phase 2 fixes, the channelizers, and the device rate.
 */

#include "engine_test_common.hpp"

#include <complex>
#include <limits>

// Times of a built carrier, seconds: one frame, the preamble interval, and the air time a frame
// takes with its share of the preambles.
struct AirTimes {
    double frame_s = 0.0;
    double preamble_every_s = 0.0;
    double period_s = 0.0;
};

AirTimes airTimes(const CarrierLinkConfig& c) {
    AirTimes t;
    if (!c.air.on || c.air.plan.sample_rate == 0) return t;
    t.frame_s = static_cast<double>(c.air.frame.frame_samples) / static_cast<double>(c.air.plan.sample_rate);
    t.preamble_every_s = t.frame_s * static_cast<double>(c.air.preamble_every_frames);
    if (c.air.preamble_every_frames == 0) return AirTimes{};
    t.period_s = t.frame_s + static_cast<double>(carrierPreambleSamples(c)) /
                                 (static_cast<double>(c.air.plan.sample_rate) *
                                  static_cast<double>(c.air.preamble_every_frames));
    return t;
}

// A carrier keyed for `seconds` from the start of a run has decoded its frames: none bad, every
// frame made but the last two (which can still be on their way), and at least two fewer than the
// frame period goes into the run. Frames received while the receiver tunes in are held and decoded,
// so tune-in takes nothing from the count.
bool decodedThroughout(const ModemStats& s, double seconds, double period_s) {
    if (period_s <= 0.0) return false;
    const auto whole = static_cast<uint64_t>(seconds / period_s);
    return s.frames_bad == 0 && s.frames_ok + 2 >= s.frames_tx && s.frames_ok + 2 >= whole && whole > 2;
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
    // Both carriers have tuned in by 10 s (5 frames of about 1 s after the first preamble).
    steps.push_back({10.0, [&a](AudioEngine& e, AppState&) {
                         for (size_t c = 0; c < 2; ++c)
                             for (size_t s = 0; s < 2; ++s) a[c][s] = e.streamPacketCounts(c, s);
                     }});
    AudioEngine::TxFrameRecord last1;
    AirTimes times[2];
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
            for (size_t c = 0; c < 2; ++c) times[c] = airTimes(e.linkConfigSnapshot(c));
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

    std::printf("  frame %.3f s and %.3f s, preamble every %.1f s and %.1f s\n", times[0].frame_s,
                times[1].frame_s, times[0].preamble_every_s, times[1].preamble_every_s);
    check(s1.sync_state >= SyncState::Locked && decodedThroughout(s1, 20.0, times[0].period_s),
          "carrier 1 locked, no bad frame, its frames of 20 s decoded (" + counts(s1) + ")");
    check(c2.running && c2.stats.sync_state >= SyncState::Locked &&
              decodedThroughout(c2.stats, 20.0, times[1].period_s),
          "carrier 2 running, locked, no bad frame, its frames of 20 s decoded (" +
              counts(c2.stats) + ")");
    // White noise alone: the EVM of the decided cells and the SNR read the same noise.
    const double gap1 = evmDb(s1.evm_percent) + static_cast<double>(s1.snr_db);
    const double gap2 = evmDb(c2.stats.evm_percent) + static_cast<double>(c2.stats.snr_db);
    std::snprintf(m, sizeof(m), "EVM and SNR readings agree to 1.5 dB (%+.2f dB and %+.2f dB apart)", gap1, gap2);
    check(std::fabs(gap1) <= 1.5 && std::fabs(gap2) <= 1.5, m);
    auto rise = [&](size_t c, size_t s) {
        return static_cast<long long>(b[c][s].received) - static_cast<long long>(a[c][s].received);
    };
    // 10 s at 20 ms a packet is 500; packets arrive a frame (about 50) at a time, so 400.
    std::snprintf(m, sizeof(m), "stream 0 on carrier 1 rises by %lld from 10 s to 20 s (at least 400) and is "
                  "%llu on carrier 2", rise(0, 0), static_cast<unsigned long long>(b[1][0].received));
    check(rise(0, 0) >= 400 && b[1][0].received == 0, m);
    std::snprintf(m, sizeof(m), "stream 1 on carrier 2 rises by %lld from 10 s to 20 s (at least 400) and is "
                  "%llu on carrier 1", rise(1, 1), static_cast<unsigned long long>(b[0][1].received));
    check(rise(1, 1) >= 400 && b[0][1].received == 0, m);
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
    // At 13.5 kHz the bands are 2,862.5 Hz apart and the two filters need 3,143.75 Hz,
    // which a move reaches: the sentence is the gap one, and it names the cyclic prefix.
    const char* gap_text = "the receive filters need at least";
    check(countNotices(r, gap_text) == 1 && countNotices(r, "a longer cyclic prefix") == 1,
          "exactly one notice says the gap is too small for the filters, and it names the cyclic prefix (" +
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
    AirTimes times;
    const Run r1 = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        defaultSeamSetup(st);
        ec.loopback_real_if = true;
        ec.tx_passband_tap_path = tap;
    }, 6.0, {}, [&](AudioEngine& e) {
        p1 = e.streamPacketCounts(0, 0);
        times = airTimes(e.linkConfigSnapshot(0));
    });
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
    std::printf("  frame %.3f s; run 1 made %llu frames\n", times.frame_s,
                static_cast<unsigned long long>(r1.end.stats.frames_tx));
    // The file holds run 1's frames; the last can be cut short and the one before it
    // still waits in the interleaver when the file ends.
    check(r1.end.stats.frames_tx > 10 && r2.end.stats.frames_bad == 0 &&
              r2.end.stats.frames_ok + 2 >= r1.end.stats.frames_tx,
          "run 2: no bad frame, all of run 1's frames but the last two ok (" + counts(r2.end.stats) + ")");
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
    // Carrier 2's band past half the device rate, where it would fold onto itself: refused at
    // start with that sentence, and, as for every refusal of the pair, neither carrier is keyed.
    {
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            ec.loopback_channel.snr_db = 30.0;
            st.carrier2.center_hz = 22500.0;
        }, 3.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "Carrier 2's band") == 1 &&
                  countNotices(r, "above half the device rate (24000 Hz)") == 1,
              "one notice names carrier 2's band and half the device rate (" +
                  std::to_string(countNotices(r, "Carrier 2's band")) + ")");
        check(r.end.stats.frames_tx == 0 && r.end.status.carrier2.stats.frames_tx == 0 &&
                  !r.end.status.carrier2.running,
              "neither carrier transmitted (" + counts(r.end.stats) + "; carrier 2: " +
                  counts(r.end.status.carrier2.stats) + ")");
    }
    // Adaptive modulation with carrier 2: refused with a sentence, both carriers run as configured.
    {
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            ec.loopback_channel.snr_db = 30.0;
            ec.use_amc = true;
        }, 12.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const CarrierReadout& c2 = r.end.status.carrier2;
        check(countNotices(r, "Adaptive modulation is not available") == 1 && r.notices.size() == 1,
              "AMC with carrier 2: refused with one notice and no other (" +
                  std::to_string(countNotices(r, "Adaptive modulation is not available")) + " of " +
                  std::to_string(r.notices.size()) + ")");
        check(c2.running && c2.stats.frames_ok >= kMinFramesPerWindow &&
                  r.end.stats.frames_ok >= kMinFramesPerWindow && r.end.stats.frames_bad == 0 &&
                  c2.stats.frames_bad == 0,
              "both carriers still run (" + counts(r.end.stats) + "; carrier 2: " +
                  counts(c2.stats) + ")");
        check(r.end.modulation == Modulation::QAM64 && r.end.fec == FECRate::Rate_3_4 &&
                  c2.tx_mode == static_cast<uint8_t>(linkModeFor(Modulation::QAM256, FECRate::Rate_2_3)),
              "both carriers keep their configured modes");
    }
    // Peak reduction with carrier 2.
    {
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            ec.loopback_channel.snr_db = 30.0;
            ec.papr.enabled = true;
        }, 12.0, {});   // the receiver takes over 5 s of 1 s frames to tune in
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


// ---------------------------------------------------------------------------
// Case 10: engine fixes of the Phase 2 review (B-05 and B-07 to B-17).
// ---------------------------------------------------------------------------

// B-08: with the table restricted to the link's modes, every recommendation is
// a link mode, the table rises in net rate and required SNR together, and a
// mode the SNR no longer supports is left at once.
void testAmcLinkModes(QCoreApplication& app) {
    std::printf("\n=== 10a. AMC is refused; its mode table recommends link modes only, by net rate ===\n");
    {
        // 40 dB, where the selector would step up from QPSK 1/2.
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            defaultSeamSetup(st);
            setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
            ec.loopback_channel.snr_db = 40.0;
            ec.use_amc = true;
        }, 8.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "Adaptive modulation is not available") == 1 && r.notices.size() == 1,
              "one notice says adaptive modulation is not available, and no other");
        check(r.end.modulation == Modulation::QPSK && r.end.fec == FECRate::Rate_1_2 &&
                  r.end.stats.frames_ok >= kMinFramesPerWindow && r.end.stats.frames_bad == 0,
              "the carrier runs on in its configured mode (" + counts(r.end.stats) + ")");
    }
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
            CarrierModes declared;
            declared.declared = {static_cast<uint8_t>(idx)};
            const double rate = carrierNetBitrate(makeCarrierLinkConfig(ofdm, declared),
                                                  static_cast<uint8_t>(idx));
            if (rate > 0.0) modes.push_back({mod, fec, rate});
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

// Adaptive modulation at 40 dB, where the selector would step carrier 1 up: it is refused, carrier 1
// keeps its mode, and carrier 2 runs throughout. A change of carrier 1's mode leaving carrier 2
// running is engine_test_stream's mode-change.
void testAmcKeepsCarrier2(QCoreApplication& app) {
    std::printf("\n=== 10b. AMC at 40 dB is refused; both carriers run as configured ===\n");
    std::vector<unsigned long long> c2ok;
    bool c2_always_running = true, mode_kept = true;
    std::vector<Step> steps;
    for (int i = 4; i <= 38; ++i)
        steps.push_back({0.5 * i, [&](AudioEngine&, AppState& st) {
                             const Snapshot s = snapshot(st);
                             c2ok.push_back(s.status.carrier2.stats.frames_ok);
                             if (!s.status.carrier2.running) c2_always_running = false;
                             if (s.modulation != Modulation::QAM64 || s.fec != FECRate::Rate_3_4)
                                 mode_kept = false;
                         }});
    AirTimes times;
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        ec.loopback_channel.snr_db = 40.0;
        ec.use_amc = true;
    }, 20.0, steps, [&](AudioEngine& e) { times = airTimes(e.linkConfigSnapshot(1)); });
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    bool monotone = true;
    for (size_t i = 1; i < c2ok.size(); ++i) if (c2ok[i] < c2ok[i - 1]) monotone = false;
    check(countNotices(r, "Adaptive modulation is not available") == 1 && r.notices.size() == 1,
          "one notice says adaptive modulation is not available, and no other");
    check(mode_kept && r.end.modulation == Modulation::QAM64 && r.end.fec == FECRate::Rate_3_4,
          "carrier 1 stays at 64-QAM 3/4");
    check(monotone && c2_always_running,
          "carrier 2's frame count never fell and it was always running");
    check(decodedThroughout(r.end.status.carrier2.stats, 20.0, times.period_s),
          "carrier 2 decodes throughout with no bad frame (" +
              counts(r.end.status.carrier2.stats) + ")");
    check(r.end.stats.frames_bad == 0 && r.end.stats.frames_ok >= kMinFramesPerWindow,
          "carrier 1 decodes with no bad frame (" + counts(r.end.stats) + ")");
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
    AirTimes times[2];
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        st.carrier2.ofdm.sample_rate = 24000;
        st.carrier2.ofdm.fft_size = 256;   // carrier 1's spacing; 128 gives a frame the pilot word cannot cover
        st.carrier2.ofdm.target_bw_hz = 5000.f;
        st.carrier2.center_hz = 19500.0;
        ec.loopback_channel.snr_db = 30.0;
    }, 12.0, {}, [&](AudioEngine& e) {
        for (size_t c = 0; c < 2; ++c) times[c] = airTimes(e.linkConfigSnapshot(c));
    });
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const CarrierReadout& c2 = r.end.status.carrier2;
    check(decodedThroughout(r.end.stats, 12.0, times[0].period_s) && c2.running &&
              decodedThroughout(c2.stats, 12.0, times[1].period_s),
          "both carriers decode with no bad frame (" + counts(r.end.stats) + "; carrier 2: " +
              counts(c2.stats) + ")");
}

// The first center of carrier 2, scanning up from `from_hz` in `step_hz` steps,
// that the engine's rule (carriersProblem) accepts with carrier 1 as it stands in `st`; 0 when
// none is accepted below 24 kHz.
double firstAcceptedCenter2(AppState& st, double from_hz, double step_hz) {
    for (double c = from_hz; c <= 24000.0; c += step_hz) {
        st.carrier2.center_hz = c;
        if (carriersProblem(st).empty()) return c;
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
    AirTimes times;
    const std::vector<Step> steps = {
        {10.0, [&a](AudioEngine& e, AppState&) { a = e.streamPacketCounts(0, 0); }},
    };
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        st.modem.sample_rate = 48000;
        detail::applyPlanNumerology(st.ofdm, p.ofdm);
        st.modem.center_freq = static_cast<float>(p.center_hz);
        st.ofdm.target_bw_hz = st.modem.signal_bw;
        st.plan1 = spec;
        // 1024-QAM 3/4: a 3 kHz band needs a high mode to carry Opus's 6 kb/s minimum and
        // the packet overhead.
        setModcod(st, Modulation::QAM1024, FECRate::Rate_3_4);
        st.stream_configs[0].enabled = true;
        toneStreams(st);
        ec.loopback_channel.snr_db = 35.0;
    }, 20.0, steps, [&](AudioEngine& e) {
        b = e.streamPacketCounts(0, 0);
        times = airTimes(e.linkConfigSnapshot(0));
    });
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const ModemStats& s = r.end.stats;
    std::printf("  %s, SNR %.1f dB, EVM %.1f dB, stream 0 received %llu -> %llu\n",
                counts(s).c_str(), static_cast<double>(s.snr_db),
                evmDb(s.evm_percent), static_cast<unsigned long long>(a.received),
                static_cast<unsigned long long>(b.received));
    check(r.notices.empty(), "no notice");
    std::printf("  frame %.3f s, preamble every %.1f s\n", times.frame_s, times.preamble_every_s);
    check(s.sync_state >= SyncState::Locked && decodedThroughout(s, 20.0, times.period_s),
          "locked, no bad frame, its frames of 20 s decoded (" + counts(s) + ")");
    const long long rise = static_cast<long long>(b.received) - static_cast<long long>(a.received);
    // Tuned in by 10 s. 10 s at 20 ms a packet is 500 packets, which arrive a frame at a
    // time: at least 400.
    check(rise >= 400, "stream 0 received rises by " + std::to_string(rise) +
                           " from 10 s to 20 s (at least 400 of the 500 sent)");
}

void testChannelizerRates(QCoreApplication& app) {
    std::printf("\n=== 11b. Carrier 2 at a rational OFDM rate, then at 44101 Hz (any ratio converts) ===\n");
    {
        AirTimes times[2];
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            st.carrier2.ofdm.sample_rate = 32000;   // 2/3 of the device rate
            const double c = firstAcceptedCenter2(st, 13500.0, 50.0);
            std::printf("  carrier 2 center %.0f Hz (the first from the search's start that the engine's rule accepts)\n", c);
            if (c > 0.0) st.carrier2.center_hz = c;
            ec.loopback_channel.snr_db = 30.0;
        }, 15.0, {}, [&](AudioEngine& e) {
            for (size_t c = 0; c < 2; ++c) times[c] = airTimes(e.linkConfigSnapshot(c));
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const CarrierReadout& c2 = r.end.status.carrier2;
        std::printf("  carrier 1: %s, EVM %.1f dB; carrier 2: %s, EVM %.1f dB\n",
                    counts(r.end.stats).c_str(), evmDb(r.end.stats.evm_percent),
                    counts(c2.stats).c_str(), evmDb(c2.stats.evm_percent));
        check(r.notices.empty(), "no notice");
        check(r.end.stats.sync_state >= SyncState::Locked &&
                  decodedThroughout(r.end.stats, 15.0, times[0].period_s) && c2.running &&
                  c2.stats.sync_state >= SyncState::Locked &&
                  decodedThroughout(c2.stats, 15.0, times[1].period_s),
              "both carriers lock with no bad frame (" + counts(r.end.stats) + "; carrier 2: " +
                  counts(c2.stats) + ")");
    }
    {
        // 48000 / 44101 reduces to a ratio past 160, which the channelizer
        // refused before the converter took any ratio. It runs now: both
        // carriers lock and decode, with no notice.
        AirTimes times[2];
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            st.carrier2.ofdm.sample_rate = 44101;
            const double c = firstAcceptedCenter2(st, 15700.0, 50.0);
            std::printf("  carrier 2 center %.0f Hz (the first from the search's start that the engine's rule accepts)\n", c);
            if (c > 0.0) st.carrier2.center_hz = c;
            ec.loopback_channel.snr_db = 30.0;
        }, 15.0, {}, [&](AudioEngine& e) {
            for (size_t c = 0; c < 2; ++c) times[c] = airTimes(e.linkConfigSnapshot(c));
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const CarrierReadout& c2 = r.end.status.carrier2;
        std::printf("  carrier 1: %s; carrier 2: %s, EVM %.1f dB\n", counts(r.end.stats).c_str(),
                    counts(c2.stats).c_str(), evmDb(c2.stats.evm_percent));
        check(countNotices(r, "does not convert") == 0 && r.notices.empty(),
              "44101 Hz: no notice (" + std::to_string(r.notices.size()) + " notices)");
        check(r.end.stats.sync_state >= SyncState::Locked &&
                  decodedThroughout(r.end.stats, 15.0, times[0].period_s) && c2.running &&
                  c2.stats.sync_state >= SyncState::Locked &&
                  decodedThroughout(c2.stats, 15.0, times[1].period_s),
              "44101 Hz: both carriers transmit, lock, and decode with no bad frame (" +
                  counts(r.end.stats) + "; carrier 2: " + counts(c2.stats) + ")");
    }
}

// One run of the 9a pair with the center of carrier 2 at `c2_center`. `other`:
// 0 both carriers, 1 carrier 1 alone, 2 carrier 2's settings alone on carrier 1.
// Noise seeds of the pair's runs in 11c (the loopback channel's default is 12345).
const std::array<uint32_t, 5> kNeighborSeeds = {100u, 101u, 102u, 103u, 104u};

// Mean power, dB, of the part of a 48 kHz passband file between two frequencies, from `from_s` on.
double bandPowerDb(const std::string& path, double low_hz, double high_hz, double from_s) {
    constexpr size_t kBlock = 480;   // bins of 100 Hz
    std::vector<float> x;
    if (std::FILE* f = std::fopen(path.c_str(), "rb")) {
        x.resize(static_cast<size_t>(std::max(0LL, fileSize(path))) / sizeof(float));
        x.resize(std::fread(x.data(), sizeof(float), x.size(), f));
        std::fclose(f);
    }
    double sum = 0.0;
    size_t blocks = 0;
    for (size_t at = static_cast<size_t>(from_s * 48000.0); at + kBlock <= x.size(); at += kBlock, ++blocks)
        for (size_t k = static_cast<size_t>(low_hz / 100.0); k <= static_cast<size_t>(high_hz / 100.0); ++k) {
            const std::complex<double> w = std::polar(1.0, -2.0 * 3.14159265358979 * static_cast<double>(k) / kBlock);
            std::complex<double> p = 1.0, bin = 0.0;
            for (size_t n = 0; n < kBlock; ++n, p *= w) bin += static_cast<double>(x[at + n]) * p;
            sum += 2.0 * std::norm(bin) / static_cast<double>(kBlock * kBlock);
        }
    return blocks ? 10.0 * std::log10(sum / static_cast<double>(blocks)) : -999.0;
}

// Frame period of the last neighborRun's carrier 1 (both carriers of the pair have the same).
double g_neighbor_period_s = 0.0;

Run neighborRun(QCoreApplication& app, double c2_center, int other, double snr_db,
                uint32_t seed = 12345, bool trace = false, double seconds = 12.0) {
    // The EVM a carrier reports is the last frame's alone. `trace` reads it every 50 ms
    // (before_step holds the readings), so a gate can take the mean over the run.
    std::vector<Step> trace_steps;
    if (trace)
        for (double t = 0.05; t < seconds - 1e-9; t += 0.05)
            trace_steps.push_back({t, [](AudioEngine&, AppState&) {}});
    return runEngine(app, [=](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        st.carrier2.center_hz = c2_center;
        ec.loopback_channel.snr_db = snr_db;
        ec.loopback_channel.seed = seed;
        // The quiet runs of the pair keep the passband too, for the levels. The
        // runs with noise write another file: their test entries may run beside
        // the quiet one.
        const std::string tap = outDir() + (snr_db < -100.0 ? "/engine_11c_tap.f32" : "/engine_11c_noise.f32");
        if (snr_db < -100.0) ec.tx_passband_tap_path = tap;
        if (other != 0) {
            // A single carrier takes the summed route (the channelizers, the
            // same front end as the pair) only when a passband seam is set;
            // otherwise it is the modem route's complex loopback, which has
            // no filters at all.
            ec.tx_passband_tap_path = tap;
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
    }, seconds, trace_steps,
       [](AudioEngine& e) { g_neighbor_period_s = airTimes(e.linkConfigSnapshot(0)).period_s; });
}

// Mean EVM in dB over a traced run: the power mean of the readings taken after the carrier's first
// decoded frame (before it the reading is the field's 100 %), carrier `which` (0 = the primary
// stats, 1 = carrier 2's). A reading changes once a frame (about 1 s), so the 50 ms samples weight
// each frame equally to within one sample. NaN, which fails every gate, when there is no reading.
double meanEvmDb(const Run& r, int which) {
    double sum = 0.0;
    size_t n = 0;
    for (const Snapshot& s : r.before_step) {
        const ModemStats& ms = which == 0 ? s.stats : s.status.carrier2.stats;
        const float pct = ms.evm_percent;
        if (pct <= 0.f || ms.frames_ok == 0) continue;
        const double a = static_cast<double>(pct) / 100.0;
        sum += a * a;
        ++n;
    }
    return n ? 10.0 * std::log10(sum / static_cast<double>(n))
             : std::numeric_limits<double>::quiet_NaN();
}

// 11c in three sections (each a ctest run of under a minute): no channel noise, channel noise
// with the EVM gate, and the proof that the EVM gate sees a loss.
enum class NeighborPart { Quiet, Noise, Sense };

// Noisy runs: the receiver tunes in over about 6 s, so 20 s gives about 14 frames a run.
constexpr double kNeighborNoisyS = 20.0;

// The search for the smallest gap starts here, 140 Hz below the answer (13,740 Hz): each step
// designs the pair's filters. The quiet section checks that 10 Hz below the answer is refused,
// which fails if the boundary ever moves under the start.
constexpr double kNeighborSearchFromHz = 13600.0;

double neighborCenter(QCoreApplication&) {
    AppState probe;
    twoCarrierSetup(probe);
    return firstAcceptedCenter2(probe, kNeighborSearchFromHz, 10.0);
}

void testChannelizerNeighborSense(QCoreApplication& app) {
    std::printf("\n=== 11c (sensitivity). The mean-EVM gate sees a 0.7 dB loss ===\n");
    const double c2 = neighborCenter(app);
    const double snr_solo = 30.0 - 3.01;
    // The gate must be able to fail: a lone carrier given 0.7 dB less SNR (a real 0.7 dB
    // loss, as a neighbor that cost that much would be) reads as at least 0.5 dB worse,
    // measured as the gate measures: a mean over five noise seeds against the reference's
    // mean over five. The loss runs use other seeds (1000 added) than the reference, so
    // the reading does not lean on a seed pairing.
    double wpw = 0.0, rpw = 0.0;
    for (const uint32_t sd : kNeighborSeeds) {
        rpw += std::pow(10.0, meanEvmDb(neighborRun(app, c2, 2, snr_solo, sd, true, kNeighborNoisyS), 0) / 10.0);
        wpw += std::pow(10.0, meanEvmDb(neighborRun(app, c2, 2, snr_solo - 0.7, sd + 1000u, true,
                                                    kNeighborNoisyS), 0) / 10.0);
    }
    const double nseed = static_cast<double>(kNeighborSeeds.size());
    const double loss = 10.0 * std::log10(wpw / nseed) - 10.0 * std::log10(rpw / nseed);
    char m[240];
    std::snprintf(m, sizeof(m), "the EVM gate sees a real loss: 0.7 dB less SNR reads as %+.2f dB "
                  "over %zu seeds (at least 0.5)", loss, kNeighborSeeds.size());
    check(loss >= 0.5, m);
}

void testChannelizerNeighbor(QCoreApplication& app, NeighborPart part) {
    std::printf("\n=== 11c. Two carriers at the smallest gap validateCarriers accepts ===\n");
    AppState probe;
    twoCarrierSetup(probe);
    const double c2 = firstAcceptedCenter2(probe, kNeighborSearchFromHz, 10.0);
    const BandEdges e1 = occupiedBandEdgesHz(probe.ofdm);
    const BandEdges e2 = occupiedBandEdgesHz(probe.carrier2.ofdm);
    const double gap = (c2 + e2.low_hz) - (static_cast<double>(probe.modem.center_freq) + e1.high_hz);
    char m[300];
    std::snprintf(m, sizeof(m), "carrier 2 at %.0f Hz is the first center (10 Hz steps) that "
                  "validateCarriers accepts: gap %.0f Hz", c2, gap);
    check(c2 > 0.0, m);
    if (c2 <= 0.0) return;
    if (part == NeighborPart::Quiet) {
        probe.carrier2.center_hz = c2 - 10.0;
        check(!carriersProblem(probe).empty(), "10 Hz closer is refused");
        probe.carrier2.center_hz = c2;
    }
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
    {
        const int pass = part == NeighborPart::Quiet ? 0 : 1;
        const double seconds = pass == 0 ? 12.0 : kNeighborNoisyS;
        const double snr = (pass == 0) ? -200.0 : 30.0;
        const double snr_solo = (pass == 0) ? -200.0 : 30.0 - 3.01;
        std::printf("  -- %s\n", pass == 0 ? "no channel noise" : "channel SNR 30 dB (26.99 dB alone)");
        // With channel noise the pair and each lone carrier run under the same noise seeds, so the
        // reference is a mean over as many seeds as the reading it is compared with.
        const uint32_t seed0 = kNeighborSeeds[0];
        const bool noisy = pass == 1;
        // The level of each carrier's band on the passband, in the pair and alone, from 3 s on.
        double lv_both[2] = {}, lv_solo[2] = {};
        const auto level = [&](size_t c) {
            const double mid = c == 0 ? probe.modem.center_freq : c2;
            return noisy ? 0.0 : bandPowerDb(outDir() + "/engine_11c_tap.f32", mid - 2600.0, mid + 2600.0, 3.0);
        };
        const Run both  = neighborRun(app, c2, 0, snr, seed0, noisy, seconds);
        for (size_t c = 0; c < 2; ++c) lv_both[c] = level(c);
        const Run solo1 = neighborRun(app, c2, 1, snr_solo, seed0, noisy, seconds);
        lv_solo[0] = level(0);
        const Run solo2 = neighborRun(app, c2, 2, snr_solo, seed0, noisy, seconds);
        lv_solo[1] = level(1);
        if (!noisy) {
            // Two carriers share the converter: each goes out 6.02 dB under its level alone,
            // and two of the same width go out alike.
            std::snprintf(m, sizeof(m), "levels on the passband: carrier 1 %.2f dB in the pair and %.2f dB alone, "
                          "carrier 2 %.2f dB and %.2f dB (alike, and 6.02 dB down, to 0.5 dB)",
                          lv_both[0], lv_solo[0], lv_both[1], lv_solo[1]);
            check(std::fabs(lv_both[0] - lv_both[1]) <= 0.5 && std::fabs(lv_solo[0] - lv_both[0] - 6.02) <= 0.5 &&
                      std::fabs(lv_solo[1] - lv_both[1] - 6.02) <= 0.5, m);
        }
        std::vector<Run> more;    // the pair under the other noise seeds (noisy pass only)
        std::vector<Run> more1, more2;   // carrier 1 and carrier 2 alone under the other seeds
        if (noisy)
            for (size_t k = 1; k < kNeighborSeeds.size(); ++k) {
                more.push_back(neighborRun(app, c2, 0, snr, kNeighborSeeds[k], true, seconds));
                more1.push_back(neighborRun(app, c2, 1, snr_solo, kNeighborSeeds[k], true, seconds));
                more2.push_back(neighborRun(app, c2, 2, snr_solo, kNeighborSeeds[k], true, seconds));
            }
        for (const auto& n : both.notices) std::printf("    notice (both): %s\n", n.c_str());
        for (const auto& n : solo1.notices) std::printf("    notice (carrier 1 alone): %s\n", n.c_str());
        for (const auto& n : solo2.notices) std::printf("    notice (carrier 2 alone): %s\n", n.c_str());
        const CarrierReadout& b2 = both.end.status.carrier2;
        check(both.notices.empty() && decodedThroughout(both.end.stats, seconds, g_neighbor_period_s) &&
                  decodedThroughout(b2.stats, seconds, g_neighbor_period_s),
              "both carriers: no notice, no bad frame (" + counts(both.end.stats) + "; carrier 2: " +
                  counts(b2.stats) + ")");
        const double e_both[2] = {evmDb(both.end.stats.evm_percent), evmDb(b2.stats.evm_percent)};
        const double e_solo[2] = {evmDb(solo1.end.stats.evm_percent), evmDb(solo2.end.stats.evm_percent)};
        std::printf("  EVM carrier 1: %.2f dB with the neighbor, %.2f dB alone; carrier 2: %.2f dB with the "
                    "neighbor, %.2f dB alone\n", e_both[0], e_solo[0], e_both[1], e_solo[1]);
        check(decodedThroughout(solo1.end.stats, seconds, g_neighbor_period_s) &&
                  decodedThroughout(solo2.end.stats, seconds, g_neighbor_period_s) &&
                  solo1.notices.empty() && solo2.notices.empty(),
              "each carrier alone: no notice, no bad frame (" + counts(solo1.end.stats) + "; " +
                  counts(solo2.end.stats) + ")");
        for (size_t c = 0; c < 2; ++c) {
            const ModemStats& fb = c == 0 ? both.end.stats : b2.stats;
            const ModemStats& fs = c == 0 ? solo1.end.stats : solo2.end.stats;
            std::snprintf(m, sizeof(m), "carrier %zu loses no more frames with the neighbor than alone "
                          "(%llu bad with, %llu bad alone)", c + 1,
                          static_cast<unsigned long long>(fb.frames_bad),
                          static_cast<unsigned long long>(fs.frames_bad));
            check(fb.frames_bad <= fs.frames_bad, m);
            if (pass == 0) {
                const double leak = std::pow(10.0, e_both[c] / 10.0) - std::pow(10.0, e_solo[c] / 10.0);
                const double leak_db = 10.0 * std::log10(std::max(leak, 1e-12));
                // The leakage the plan allows a victim is its mode's floor (requiredRejectionDb at
                // the stated levels, none stated here), so the limit is computed from the planner
                // and the leakage must sit 2 dB inside it (measured about -56 dB, both carriers).
                const Modulation mod = c == 0 ? probe.ofdm.modulation : probe.carrier2.ofdm.modulation;
                const FECRate fec = c == 0 ? probe.frame.fec_rate : probe.carrier2.frame.fec_rate;
                const int mode = linkModeFor(mod, fec);
                const double floor_db = mode >= 0 ? requiredRejectionDb(mode, 0.0, false) : 50.0;
                std::snprintf(m, sizeof(m), "carrier %zu: the neighbor's leakage is at least 2 dB inside the "
                              "mode's floor of %.1f dB (%.1f dB; 1e-12 = no measurable leakage)", c + 1,
                              floor_db, leak_db);
                check(mode >= 0 && leak_db <= -(floor_db + 2.0), m);
            } else {
                // A carrier's reported EVM is its last frame's alone, and one frame moves with the
                // noise draw by more than the 0.5 dB gate. So the gate is the mean over the run (a
                // reading every 50 ms from the first decoded frame) and over the pair's runs under
                // kNeighborSeeds, against the lone carrier's mean over the same seeds.
                double pw = 0.0;
                size_t nrun = 0;
                const auto addRun = [&](const Run& r) {
                    pw += std::pow(10.0, meanEvmDb(r, static_cast<int>(c)) / 10.0);
                    ++nrun;
                    if (r.end.stats.frames_bad != 0 || r.end.status.carrier2.stats.frames_bad != 0)
                        check(false, "the pair under another noise seed: no bad frame");
                };
                addRun(both);
                for (const Run& r : more) addRun(r);
                const double with_db = 10.0 * std::log10(pw / static_cast<double>(nrun));
                // The lone carrier's reference is the same mean over the same seeds.
                double apw = std::pow(10.0, meanEvmDb(c == 0 ? solo1 : solo2, 0) / 10.0);
                for (const Run& r : (c == 0 ? more1 : more2))
                    apw += std::pow(10.0, meanEvmDb(r, 0) / 10.0);
                const double alone_db = 10.0 * std::log10(apw / static_cast<double>(nrun));
                std::snprintf(m, sizeof(m), "carrier %zu mean EVM with the neighbor is within 0.5 dB of "
                              "alone (%+.2f dB: %.2f against %.2f, %zu noise seeds each)", c + 1,
                              with_db - alone_db, with_db, alone_db, nrun);
                check(with_db - alone_db <= 0.5, m);
            }
        }
    }
    std::remove((outDir() + "/engine_11c_tap.f32").c_str());
}

void measureNeighborSpread(QCoreApplication& app, int nseeds, double snr, double c2_shift_hz) {
    AppState probe;
    twoCarrierSetup(probe);
    const double c2 = firstAcceptedCenter2(probe, 12000.0, 10.0) + c2_shift_hz;
    for (int k = 0; k < nseeds; ++k) {
        const uint32_t seed = 100u + static_cast<uint32_t>(k);
        const Run both  = neighborRun(app, c2, 0, snr, seed, true);
        const Run solo1 = neighborRun(app, c2, 1, snr - 3.01, seed, true);
        const Run solo2 = neighborRun(app, c2, 2, snr - 3.01, seed, true);
        const double b1 = evmDb(both.end.stats.evm_percent), b2 = evmDb(both.end.status.carrier2.stats.evm_percent);
        const double s1 = evmDb(solo1.end.stats.evm_percent), s2 = evmDb(solo2.end.stats.evm_percent);
        std::printf("SPREAD seed %u last: c1 %.2f/%.2f (%+.2f) c2 %.2f/%.2f (%+.2f)  mean: c1 %.2f/%.2f (%+.2f) c2 %.2f/%.2f (%+.2f)\n",
                    seed, b1, s1, b1 - s1, b2, s2, b2 - s2,
                    meanEvmDb(both, 0), meanEvmDb(solo1, 0), meanEvmDb(both, 0) - meanEvmDb(solo1, 0),
                    meanEvmDb(both, 1), meanEvmDb(solo2, 0), meanEvmDb(both, 1) - meanEvmDb(solo2, 0));
        std::fflush(stdout);
    }
}

void testChannelizerBursts(QCoreApplication& app) {
    std::printf("\n=== 11d. Five key-off and key-on cycles, two carriers, squelch on ===\n");
    constexpr double kStart = 10.0, kPeriod = 10.0, kOffFor = 1.0, kEnd = 60.0, kProbe = 0.1, kWatch = 8.5;
    constexpr int kCycles = 5;
    auto setKey = [](bool on, AppState& st) {
        std::lock_guard<std::mutex> lk(st.mtx);
        st.tx_enabled = on;
    };
    unsigned long long ok_at_on[kCycles][2] = {};
    unsigned long long tx_at_on[kCycles][2] = {};
    unsigned long long ok_at_end[kCycles][2] = {}, tx_at_end[kCycles][2] = {};   // at the burst's end
    unsigned long long bad_at[kCycles][2][2] = {};   // [cycle][carrier][0 = at key-off, 1 = at key-on]
    std::vector<std::vector<std::array<unsigned long long, 2>>> probes(kCycles), probes_bad(kCycles);
    std::vector<Step> steps;
    for (int k = 0; k < kCycles; ++k) {
        const double off = kStart + k * kPeriod, on = off + kOffFor;
        steps.push_back({off, [=, &bad_at, &ok_at_end, &tx_at_end](AudioEngine&, AppState& st) {
                             const Snapshot s = snapshot(st);
                             if (k > 0) {
                                 ok_at_end[k - 1][0] = s.stats.frames_ok;
                                 ok_at_end[k - 1][1] = s.status.carrier2.stats.frames_ok;
                                 tx_at_end[k - 1][0] = s.stats.frames_tx;
                                 tx_at_end[k - 1][1] = s.status.carrier2.stats.frames_tx;
                             }
                             bad_at[k][0][0] = s.stats.frames_bad;
                             bad_at[k][1][0] = s.status.carrier2.stats.frames_bad;
                             setKey(false, st);
                         }});
        steps.push_back({on, [=, &ok_at_on, &tx_at_on, &bad_at](AudioEngine&, AppState& st) {
                             setKey(true, st);
                             const Snapshot s = snapshot(st);
                             tx_at_on[k][0] = s.stats.frames_tx;
                             tx_at_on[k][1] = s.status.carrier2.stats.frames_tx;
                             ok_at_on[k][0] = s.stats.frames_ok;
                             ok_at_on[k][1] = s.status.carrier2.stats.frames_ok;
                             bad_at[k][0][1] = s.stats.frames_bad;
                             bad_at[k][1][1] = s.status.carrier2.stats.frames_bad;
                         }});
        for (double t = on + kProbe; t <= on + kWatch; t += kProbe)
            steps.push_back({t, [k, &probes, &probes_bad](AudioEngine&, AppState& st) {
                                 const Snapshot s = snapshot(st);
                                 probes[static_cast<size_t>(k)].push_back(
                                     {s.stats.frames_ok, s.status.carrier2.stats.frames_ok});
                                 probes_bad[static_cast<size_t>(k)].push_back(
                                     {s.stats.frames_bad, s.status.carrier2.stats.frames_bad});
                             }});
    }
    AirTimes times[2];
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
        twoCarrierSetup(st);
        st.modem.enable_rx_squelch = true;
        ec.loopback_channel.snr_db = 30.0;
    }, kEnd, steps, [&](AudioEngine& e) {
        for (size_t c = 0; c < 2; ++c) times[c] = airTimes(e.linkConfigSnapshot(c));
    });
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    const CarrierReadout& c2 = r.end.status.carrier2;
    std::printf("  carrier 1: %s; carrier 2: %s\n", counts(r.end.stats).c_str(),
                counts(c2.stats).c_str());
    // A receiver that is locked when the signal stops counts the frame that never arrives as
    // bad; on the stream format it finds that out when samples return, after the key-on. So a
    // key-off and key-on may cost at most 2 bad frames a carrier (measured 1), all of them
    // before audio is back, and nothing is bad before the first key-off or after audio is back.
    bool clean_after = true, few = true;
    const unsigned long long end_bad[2] = {r.end.stats.frames_bad, c2.stats.frames_bad};
    for (int k = 0; k < kCycles; ++k) {
        std::printf("  cycle %d bad frames (carrier 1, carrier 2): at key-off %llu, %llu; at key-on %llu, %llu\n",
                    k + 1, bad_at[k][0][0], bad_at[k][1][0], bad_at[k][0][1], bad_at[k][1][1]);
        for (size_t c = 0; c < 2; ++c) {
            const unsigned long long burst_end = k + 1 < kCycles ? bad_at[k + 1][c][0] : end_bad[c];
            if (burst_end - bad_at[k][c][0] > 2) few = false;
            const auto& pr = probes[static_cast<size_t>(k)];
            size_t back = pr.size();
            for (size_t i = 0; i < pr.size(); ++i)
                if (pr[i][c] > ok_at_on[k][c]) { back = i; break; }
            if (back == pr.size() || burst_end != probes_bad[static_cast<size_t>(k)][back][c])
                clean_after = false;
        }
    }
    check(bad_at[0][0][0] == 0 && bad_at[0][1][0] == 0 && clean_after,
          "no bad frame before the first key-off or once audio is back, either carrier");
    check(few, "at most 2 bad frames for a key-off and key-on, either carrier");
    ok_at_end[kCycles - 1][0] = r.end.stats.frames_ok;
    ok_at_end[kCycles - 1][1] = c2.stats.frames_ok;
    tx_at_end[kCycles - 1][0] = r.end.stats.frames_tx;
    tx_at_end[kCycles - 1][1] = c2.stats.frames_tx;
    // Each burst: the receiver tunes in over 5 frames at the least, from the first preamble after
    // key-on, then decodes what it held, so audio is back within 7 frame periods (measured
    // 6.1 s at 1.05 s a period, every cycle) and the burst's frames are decoded but the last two.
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
            const double bound = 7.0 * times[c].period_s;
            std::snprintf(b, sizeof(b), "cycle %d, carrier %d: a frame decodes %.2f s after key-on "
                          "(at most 7 frame periods = %.2f s)", k + 1, c + 1, rec, bound);
            check(rec > 0.0 && rec <= bound, b);
            const unsigned long long made = tx_at_end[k][c] - tx_at_on[k][c];
            const unsigned long long got = ok_at_end[k][c] - ok_at_on[k][c];
            std::snprintf(b, sizeof(b), "cycle %d, carrier %d: %llu of the burst's %llu frames ok "
                          "(all but the last two)", k + 1, c + 1, got, made);
            check(made >= 7 && got + 2 >= made, b);
        }
    }
}

void testChannelizerFft512(QCoreApplication& app) {
    std::printf("\n=== 11e. Two carriers at FFT 512, cyclic prefix 1/4 ===\n");
    // Carrier 2 at the first center the engine's rule accepts, and at 18 kHz
    // (where an earlier measurement through the old converter chains lost the
    // first frame of each carrier after a start).
    for (int pass = 0; pass < 2; ++pass) {
        AirTimes times[2];
        const Run r = runEngine(app, [pass](AppState& st, AudioEngineConfig& ec) {
            twoCarrierSetup(st);
            st.ofdm.fft_size = 512;
            st.carrier2.ofdm.fft_size = 512;
            const double c = (pass == 0) ? firstAcceptedCenter2(st, 12000.0, 250.0) : 18000.0;
            std::printf("  carrier 2 center %.0f Hz (%s)\n", c,
                        pass == 0 ? "the first in 250 Hz steps that the engine's rule accepts" : "fixed");
            if (c > 0.0) st.carrier2.center_hz = c;
            ec.loopback_channel.snr_db = 30.0;
        }, 15.0, {}, [&](AudioEngine& e) {
            for (size_t c = 0; c < 2; ++c) times[c] = airTimes(e.linkConfigSnapshot(c));
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const CarrierReadout& c2 = r.end.status.carrier2;
        std::printf("  carrier 1: %s, EVM %.1f dB; carrier 2: %s, EVM %.1f dB\n",
                    counts(r.end.stats).c_str(), evmDb(r.end.stats.evm_percent),
                    counts(c2.stats).c_str(), evmDb(c2.stats.evm_percent));
        check(r.notices.empty(), "no notice");
        check(r.end.stats.sync_state >= SyncState::Locked &&
                  decodedThroughout(r.end.stats, 15.0, times[0].period_s) && c2.running &&
                  c2.stats.sync_state >= SyncState::Locked &&
                  decodedThroughout(c2.stats, 15.0, times[1].period_s),
              "both carriers lock with no bad frame, the first frame after the start included (" +
                  counts(r.end.stats) + "; carrier 2: " + counts(c2.stats) + ")");
    }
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
        AirTimes times;
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            sp = &st;
            st.device_rate_automatic = true;
            st.modem.sample_rate = 48000;
            lists(ec, {48000}, {192000});
        }, 7.0, steps, [&](AudioEngine& e) {
            times = airTimes(e.linkConfigSnapshot(0));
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
        // The rebuild at 3 s starts the counts again, so they cover the 4 s after it.
        check(r.end.stats.sync_state >= SyncState::Locked &&
                  decodedThroughout(r.end.stats, 4.0, times.period_s),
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

// 12g. A radio device that does not open. The device open is the test seam
// test_open (nothing is opened): the sentence it returns is what the device layer
// would say. A busy or refusing device never lowers the automatic rate and is
// said once however often it is retried; only a rate the driver does not accept
// steps the rate down; another device starts again from the highest rate.
void testOpenFailures(QCoreApplication& app) {
    std::printf("\n=== 12g. A device that does not open: the cause decides ===\n");
    using Failure = AudioEngine::OpenFailure;
    const std::string busy =
        "The playback device 'Cable' cannot be opened: another program holds it in exclusive mode.";
    const std::string refused =
        "Windows refused exclusive use of the capture device 'Mic': exclusive control is turned off "
        "in the device's Advanced properties.";
    const std::string fmt =
        "The playback device 'Cable' cannot be opened in exclusive mode at 192000 Hz: it does not "
        "accept 192000 Hz in exclusive mode with 2 channels.";
    const std::string gone =
        "The playback device 'Cable' could not be found (HRESULT 0x80070490).";
    const std::string hung =
        "The capture device 'Cable' did not answer while it was being opened; its driver may be stuck.";
    check(AudioEngine::classifyOpenFailure(busy) == Failure::Busy &&
              AudioEngine::classifyOpenFailure(
                  "Windows refused exclusive use of the playback device 'Cable': another program "
                  "is using it. Close the program that is using it.") == Failure::Busy &&
              AudioEngine::classifyOpenFailure(refused) == Failure::NotAllowed &&
              AudioEngine::classifyOpenFailure(fmt) == Failure::Format &&
              AudioEngine::classifyOpenFailure(gone) == Failure::Gone &&
              AudioEngine::classifyOpenFailure(hung) == Failure::DriverHung &&
              AudioEngine::classifyOpenFailure("The audio device could not be opened.") == Failure::Other,
          "12g: the device layer's failure sentences are told apart");

    // The rule's own shared notice says the cost; the stream notice then keeps
    // only the effects and ducking sentences.
    {
        const std::string stream =
            "The playback device runs in shared mode at 48000 Hz, the rate of the Windows audio engine. "
            "The engine mixes the signal with other programs' sounds and converts it, so it is not passed "
            "bit for bit. Windows' sound effects for the playback device stay on (the device did not "
            "accept raw mode), so noise suppression, gain control, or an equalizer may alter the signal. "
            "The capture device runs in shared mode at 48000 Hz, the rate of the Windows audio engine. "
            "The engine mixes the signal with other programs' sounds and converts it, so it is not passed "
            "bit for bit. Windows converts the capture audio between 96000 Hz and 48000 Hz.";
        const std::string kept = AudioEngine::streamNoticeAfterRule(stream, true);
        check(kept.find("runs in shared mode") == std::string::npos &&
                  kept.find("not passed bit for bit") == std::string::npos &&
                  kept.find("Windows converts") == std::string::npos &&
                  kept.find("sound effects for the playback device stay on") != std::string::npos,
              "12g: under the rule's shared choice the stream notice drops the cost already said and keeps the effects sentence (" +
                  kept + ")");
        check(AudioEngine::streamNoticeAfterRule(stream, false) == stream,
              "12g: a fallback from a refusal keeps the whole stream notice");
    }
    {
        AudioEngine::OnceNotices once;
        const bool a = once.say("monitor"), b = once.say("monitor");
        once.release("monitor");
        const bool c = once.say("monitor");
        check(a && !b && c, "12g: a conflict is said once while it holds and again after it was released");
    }

    auto lists = [](AudioEngineConfig& ec) {
        ec.test_rate_lists     = true;
        ec.test_playback_rates = {48000, 96000, 192000};
        ec.test_capture_rates  = {48000, 96000, 192000};
        ec.loopback_channel.snr_db = 30.0;
    };
    // A queued rebuild runs between the batches of simulated ticks, so the cases
    // below cut the run into pieces with steps that do nothing.
    std::vector<Step> ticks;
    for (double t = 1.0; t < 15.0; t += 1.0)
        ticks.push_back({t, [](AudioEngine&, AppState&) {}});
    // Busy: every attempt is at 192000, the sentence comes once, the rate stays.
    {
        std::mutex mtx;
        std::vector<uint32_t> rates;
        uint32_t stored = 0;
        AppState* sp = nullptr;
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            sp = &st;
            st.device_rate_automatic = true;
            st.modem.sample_rate = 48000;
            lists(ec);
            ec.test_open = [&](uint32_t rate, DeviceStreamPolicy) {
                std::lock_guard<std::mutex> lk(mtx);
                rates.push_back(rate);
                return rates.size() < 5 ? busy : std::string();
            };
        }, 16.0, ticks, [&](AudioEngine&) {
            std::lock_guard<std::mutex> lk(sp->mtx);
            stored = sp->modem.sample_rate;
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        bool all_top = !rates.empty();
        for (uint32_t x : rates) all_top = all_top && x == 192000;
        check(rates.size() >= 4 && all_top && stored == 192000,
              "12g: a busy device is retried at 192000 Hz every time and the rate is never lowered (" +
                  std::to_string(rates.size()) + " opens, stored " + std::to_string(stored) + ")");
        check(countNotices(r, "another program holds it") == 1 && countNotices(r, "next lower rate") == 0 &&
                  countNotices(r, "listed again") == 0 && countNotices(r, "Reconnect it") == 0,
              "12g: the busy device is said once, with no step-down, no 'listed again', and no reconnect advice (" +
                  std::to_string(r.notices.size()) + " notices)");
    }
    // A device that refuses for a reason other than its rate is tried three
    // times after the first open, then said once with its name and the reason,
    // and rebuilt no more: not for the rest of the run, and again after the
    // device settings change.
    for (const bool refuse_again : {false, true}) {
        std::mutex mtx;
        std::vector<uint32_t> rates;
        std::vector<Step> steps = ticks;
        for (double t = 15.0; t < 30.0; t += 1.0)
            steps.push_back({t, [](AudioEngine&, AppState&) {}});
        if (refuse_again) {
            // Another device is chosen at 15.5 s, after the first selection gave up.
            steps.push_back({15.5, [](AudioEngine& e, AppState&) {
                AudioEngineConfig c = e.engineConfig();
                c.playback_device_name = "Other";
                e.setEngineConfig(c);
                e.onConfigChanged();
            }});
        }
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            st.device_rate_automatic = true;
            st.modem.sample_rate = 48000;
            lists(ec);
            ec.playback_device_name = "Cable";
            ec.capture_device_name = "Mic";
            ec.test_open = [&](uint32_t rate, DeviceStreamPolicy) {
                std::lock_guard<std::mutex> lk(mtx);
                rates.push_back(rate);
                return refused;
            };
        }, 30.0, steps);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const size_t want = refuse_again ? 8u : 4u;
        check(rates.size() == want,
              std::string("12g: a refusing device is opened ") + std::to_string(want) +
                  " times in all" + (refuse_again ? " (4 for each device selection)" : " (the first open and 3 tries)") +
                  ", not for the whole run (" + std::to_string(rates.size()) + " opens)");
        check(countNotices(r, "did not open in 3 tries") == (refuse_again ? 2 : 1) &&
                  countNotices(r, "'Mic'") >= 1 && countNotices(r, "Windows refused exclusive use of it") >= 1,
              "12g: the give-up notice names the device and the reason, once per selection (" +
                  std::to_string(countNotices(r, "did not open in 3 tries")) + " seen)");
    }
    // After the give-up notice, any selection the user makes again gives the
    // open its tries and the notice again: the same device chosen once more, and
    // an explicit rate changed. (Each selection is one open at the rebuild and 3
    // tries, as above.)
    for (const bool rate_change : {false, true}) {
        std::mutex mtx;
        std::vector<uint32_t> rates;
        std::vector<Step> steps = ticks;
        for (double t = 15.0; t < 30.0; t += 1.0)
            steps.push_back({t, [](AudioEngine&, AppState&) {}});
        steps.push_back({15.5, [rate_change](AudioEngine& e, AppState& st) {
            if (rate_change) {
                std::lock_guard<std::mutex> lk(st.mtx);
                st.modem.sample_rate = 48000;
            } else {
                e.setEngineConfig(e.engineConfig());
            }
            e.onConfigChanged();
        }});
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            st.device_rate_automatic = !rate_change;
            st.modem.sample_rate = rate_change ? 96000 : 48000;
            lists(ec);
            ec.playback_device_name = "Cable";
            ec.capture_device_name = "Mic";
            ec.test_open = [&](uint32_t rate, DeviceStreamPolicy) {
                std::lock_guard<std::mutex> lk(mtx);
                rates.push_back(rate);
                return refused;
            };
        }, 30.0, steps);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const char* what = rate_change ? "an explicit rate changed" : "the same device chosen again";
        check(rates.size() == 8,
              std::string("12g: ") + what + " after the give-up opens the device 4 more times (" +
                  std::to_string(rates.size()) + " opens in all, need 8)");
        check(countNotices(r, "did not open in 3 tries") == 2,
              std::string("12g: ") + what + " after the give-up says the give-up notice again (" +
                  std::to_string(countNotices(r, "did not open in 3 tries")) + " seen, need 2)");
    }
    // Format: the rate steps down, each step said once, and stops at the rate that opens.
    {
        std::mutex mtx;
        std::vector<uint32_t> rates;
        uint32_t stored = 0;
        AppState* sp = nullptr;
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            sp = &st;
            st.device_rate_automatic = true;
            st.modem.sample_rate = 48000;
            lists(ec);
            ec.test_open = [&](uint32_t rate, DeviceStreamPolicy) {
                std::lock_guard<std::mutex> lk(mtx);
                rates.push_back(rate);
                if (rate > 48000)
                    return "The playback device 'Cable' cannot be opened in exclusive mode at " +
                           std::to_string(rate) + " Hz: it does not accept " + std::to_string(rate) +
                           " Hz in exclusive mode with 2 channels.";
                return std::string();
            };
        }, 6.0, ticks, [&](AudioEngine&) {
            std::lock_guard<std::mutex> lk(sp->mtx);
            stored = sp->modem.sample_rate;
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(rates == std::vector<uint32_t>({192000, 96000, 48000}) && stored == 48000 &&
                  countNotices(r, "next lower rate") == 2,
              "12g: a rate the driver does not accept steps 192000, 96000, 48000, each step said once");
    }
    // An explicit rate: refused with the device's sentence, never changed, no reconnect advice.
    {
        std::mutex mtx;
        std::vector<uint32_t> rates;
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            st.device_rate_automatic = false;
            st.modem.sample_rate = 96000;
            ec.test_rate_lists     = true;
            ec.test_playback_rates = {48000, 96000};
            ec.test_capture_rates  = {48000, 96000};
            ec.test_open = [&](uint32_t rate, DeviceStreamPolicy policy) {
                std::lock_guard<std::mutex> lk(mtx);
                rates.push_back(rate);
                return policy == DeviceStreamPolicy::ExclusiveOnly ? busy : std::string("wrong policy");
            };
        }, 10.0, ticks);
        bool all96 = !rates.empty();
        for (uint32_t x : rates) all96 = all96 && x == 96000;
        check(all96 && countNotices(r, "another program holds it") == 1 &&
                  countNotices(r, "Reconnect it") == 0 && countNotices(r, "wrong policy") == 0,
              "12g: an explicit rate opens exclusive-only at that rate, is refused once with the device's sentence, and is never lowered");
    }
    // Another device starts again from the highest rate.
    {
        std::mutex mtx;
        std::vector<uint32_t> rates;
        std::vector<Step> steps = ticks;
        steps.push_back({5.5, [](AudioEngine& e, AppState&) {
                 AudioEngineConfig c = e.engineConfig();
                 c.playback_device_name = "Other";
                 e.setEngineConfig(c);
                 e.onConfigChanged();
             }});
        runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            st.device_rate_automatic = true;
            st.modem.sample_rate = 48000;
            lists(ec);
            ec.test_open = [&](uint32_t rate, DeviceStreamPolicy) {
                std::lock_guard<std::mutex> lk(mtx);
                rates.push_back(rate);
                return rate > 48000 ? fmt : std::string();
            };
        }, 9.0, steps);
        const std::vector<uint32_t> want = {192000, 96000, 48000, 192000, 96000, 48000};
        check(rates == want,
              "12g: a changed device selection forgets the lowered rate and starts from 192000 again (" +
                  std::to_string(rates.size()) + " opens)");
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

// 12h. linkConfigSnapshot and filterRequestSnapshot in every state of the engine:
// not started, starting (no wait for engineStarted), running, called from the engine
// thread itself, and while a shutdown is under way and after it.
void testSnapshotStates(QCoreApplication& app) {
    std::printf("\n=== 12h. The snapshots in every state of the engine ===\n");
    AppState st;
    for (auto& sc : st.stream_configs) sc.tone_amplitude = 0.f;
    AudioEngineConfig ec;
    ec.tone_amplitude = 0.f;
    ec.loopback_channel.snr_db = 30.0;
    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    eng.setEngineConfig(ec);
    (void)app;
    // An index past the carriers gives the default request (a request is not zero by default, so it
    // is compared field by field); an unbuilt or torn-down carrier gives the request its configuration
    // implies, with no neighbor.
    const ChannelFilterRequest dflt;
    const auto sameRequest = [](const ChannelFilterRequest& a, const ChannelFilterRequest& b) {
        return a.device_rate_hz == b.device_rate_hz && a.ofdm_rate_hz == b.ofdm_rate_hz &&
               a.subcarrier_spacing_hz == b.subcarrier_spacing_hz && a.center_hz == b.center_hz &&
               a.pass_edge_hz == b.pass_edge_hz && a.complex_input == b.complex_input &&
               a.acquisition_range_hz == b.acquisition_range_hz &&
               a.forced_rx_taps == b.forced_rx_taps && a.forced_tx_taps == b.forced_tx_taps;
    };
    const auto isDefault = [&](const ChannelFilterRequest& f) { return sameRequest(f, dflt); };
    const auto impliedByConfig = [&](const ChannelFilterRequest& f) {
        return f.ofdm_rate_hz == st.ofdm.sample_rate && st.ofdm.fft_size > 0 &&
               f.subcarrier_spacing_hz == static_cast<double>(st.ofdm.sample_rate) /
                                              static_cast<double>(st.ofdm.fft_size) &&
               !isDefault(f);
    };

    // Not started: no carrier is built, so the answer is the default.
    {
        const CarrierLinkConfig c = eng.linkConfigSnapshot(0);
        const ChannelFilterRequest f = eng.filterRequestSnapshot(0);
        check(c.frame.symbols_per_frame == 0 && impliedByConfig(f),
              "12h: before startup the link snapshot is the default and the filter request is the configuration's (" +
                  std::to_string(f.subcarrier_spacing_hz) + " Hz spacing)");
    }
    // Starting: asked at once after startup(), with no wait for engineStarted. The call is
    // queued behind the first build, so it sees the built carrier, not a half-built one.
    eng.enableSimulatedTicks();
    eng.startup();
    const CarrierLinkConfig early = eng.linkConfigSnapshot(0);
    const ChannelFilterRequest early_f = eng.filterRequestSnapshot(0);
    check(early.frame.symbols_per_frame > 0 && early_f.subcarrier_spacing_hz > 0.0 && !isDefault(early_f),
          "12h: asked right after startup() the snapshots wait for the first build (" +
              std::to_string(early.frame.symbols_per_frame) + " symbols per frame)");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (!eng.isRunning() && std::chrono::steady_clock::now() < deadline) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    check(eng.isRunning(), "12h: the engine thread started");
    // Running.
    const CarrierLinkConfig run = eng.linkConfigSnapshot(0);
    check(run.frame.symbols_per_frame == early.frame.symbols_per_frame &&
              linkPlanCheck(run.frame) == linkPlanCheck(early.frame) &&
              eng.filterRequestSnapshot(0).subcarrier_spacing_hz == early_f.subcarrier_spacing_hz,
          "12h: running, the same carrier as the early read");
    check(isDefault(eng.filterRequestSnapshot(7)), "12h: running, an index past the carriers gives the default request");
    // From the engine thread itself: no deadlock, the same answer.
    {
        CarrierLinkConfig on_thread;
        QMetaObject::invokeMethod(&eng, [&]() { on_thread = eng.linkConfigSnapshot(0); },
                                  Qt::BlockingQueuedConnection);
        check(on_thread.frame.symbols_per_frame == run.frame.symbols_per_frame,
              "12h: called on the engine thread it reads directly and returns the carrier");
    }
    // A shutdown under way: a reader on another thread runs through it and every answer is
    // either the built carrier or the default, never a crash or a hang.
    {
        std::atomic<bool> stop{false};
        std::atomic<int> built{0}, empty{0}, odd{0};
        std::thread reader([&]() {
            while (!stop.load()) {
                const CarrierLinkConfig c = eng.linkConfigSnapshot(0);
                if (c.frame.symbols_per_frame == run.frame.symbols_per_frame) ++built;
                else if (c.frame.symbols_per_frame == 0) ++empty;
                else ++odd;
            }
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        eng.shutdown();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        stop.store(true);
        reader.join();
        check(odd.load() == 0 && built.load() > 0,
              "12h: a reader running through shutdown sees the carrier or the default only (" +
                  std::to_string(built.load()) + " built, " + std::to_string(empty.load()) +
                  " default, " + std::to_string(odd.load()) + " other)");
    }
    // Stopped: the carriers are torn down, a default answer.
    {
        const CarrierLinkConfig c = eng.linkConfigSnapshot(0);
        check(c.frame.symbols_per_frame == 0 && impliedByConfig(eng.filterRequestSnapshot(0)),
              "12h: after shutdown the link snapshot is the default and the filter request is again the configuration's (the carrier is torn down, not gone)");
    }
}

int main(int argc, char** argv) {
    const Program program{
        {
            {"carrier-pair", testTwoCarriers},
            {"overlap", testOverlapRefused},
            {"carrier2-off", testCarrier2Disabled},
            {"file-seam", testPassbandFileSeam},
            {"tools", testAgainstTools},
            {"carrier-notices", testTwoCarrierNotices},
            {"amc-modes", testAmcLinkModes},
            {"amc-carrier2", testAmcKeepsCarrier2},
            {"notices-once", testNoticesOnce},
            {"start-refusals", testStartRefusals},
            {"carrier2-rate", testCarrier2Rate},
            {"chan-planned", testChannelizerPlanned},
            {"chan-rates", testChannelizerRates},
            {"chan-neighbor", [](QCoreApplication& a) { testChannelizerNeighbor(a, NeighborPart::Quiet); }},
            {"chan-neighbor-noise", [](QCoreApplication& a) { testChannelizerNeighbor(a, NeighborPart::Noise); }},
            {"chan-neighbor-sense", testChannelizerNeighborSense},
            {"chan-bursts", testChannelizerBursts},
            {"chan-fft512", testChannelizerFft512},
            {"auto-rate", testAutomaticRate},
            {"auto-rate-exclusive", testAutomaticRateExclusive},
            {"open-failures", testOpenFailures},
            {"snapshots", testSnapshotStates},
            {"high-rate", testHighDeviceRate},
        },
        {
            {"two-carriers", {"carrier-pair", "overlap", "carrier2-off"}},
            {"seam", {"file-seam", "tools", "carrier-notices"}},
            {"phase2", {"amc-modes", "amc-carrier2", "notices-once", "start-refusals", "carrier2-rate"}},
            {"channelizer", {"chan-planned", "chan-rates", "chan-neighbor", "chan-neighbor-noise",
                             "chan-neighbor-sense", "chan-bursts", "chan-fft512"}},
            {"channelizer-a", {"chan-planned"}},
            {"channelizer-c", {"chan-neighbor", "chan-neighbor-noise", "chan-neighbor-sense"}},
            {"rate", {"auto-rate", "auto-rate-exclusive", "open-failures", "snapshots", "high-rate"}},
        }};
    // Measurement, not a test: "nbr-spread [seeds] [snr] [carrier 2 shift Hz]".
    if (argc > 1 && std::string(argv[1]) == "nbr-spread") {
        QCoreApplication app(argc, argv);
        g_argv0 = argv[0];
        measureNeighborSpread(app, argc > 2 ? std::atoi(argv[2]) : 4, argc > 3 ? std::atof(argv[3]) : 30.0,
                              argc > 4 ? std::atof(argv[4]) : 0.0);
        return 0;
    }
    return runProgram(program, argc, argv);
}
