/**
 * @file engine_test_stream.cpp
 * @brief AudioEngine on the stream air interface (AudioEngineConfig::stream_air).
 *
 * Sections:
 *   feed-plan      what the transmitter takes from its packet queue frame by
 *                  frame, against CarrierTx itself, and a source at the link's
 *                  rate fed by the engine's rule: nothing is refused, no
 *                  container goes out padded while a packet waits
 *   start-audio    a start at the clock's position, the first packets, and
 *                  audio through with nothing dropped
 *   pause-resume   the frame counter after a pause stands where the clock says
 *   robust-fft64   a link slower than the audio: said once, full containers
 *                  only, and the delay stays within the feed plan
 *   own-codec      the engine's own codec, no stream enabled, nothing dropped
 *   two-carriers   two carriers at once, each on its own frame clock
 */
#include "engine_test_common.hpp"

namespace {

OFDMParams planOf(uint16_t fft, uint32_t fs, CyclicPrefix cp, uint32_t cp_samples) {
    OFDMParams o;
    o.fft_size      = fft;
    o.sample_rate   = fs;
    o.cyclic_prefix = cp;
    o.cp_samples    = cp_samples;
    o.target_bw_hz  = 0.f;   // every subcarrier
    return o;
}

int modeOf(Modulation m, FECRate r) { return linkModeFor(m, r); }

// One carrier's feed: the plan against the transmitter, then a source at 99 %
// of the link's rate that offers its packets before every frame.
void feedCase(const char* name, const OFDMParams& o, int mode, double opus_ms) {
    CarrierLinkConfig cfg;
    try {
        cfg = makeCarrierLinkConfig(o, CarrierModes{{static_cast<uint8_t>(mode)}});
    } catch (const std::exception& e) {
        check(false, std::string(name) + ": " + e.what());
        return;
    }
    const TxFeedPlan plan = makeTxFeedPlan(cfg, static_cast<uint8_t>(mode), opus_ms / 1000.0);
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    const uint32_t P = cfg.air.preamble_every_frames;
    const AirModeInfo info = airModeInfo(static_cast<uint8_t>(mode));
    const double frames_cw = static_cast<double>(info.C) /
                             static_cast<double>(cfg.air.frame.cells_per_frame);
    uint32_t most = 0, peak = 0;
    for (size_t f = 0; f < kAirSuperframeFrames; ++f) {
        most = std::max(most, plan.taken[f]);
        peak = std::max(peak, plan.allowed[f]);
    }
    std::printf("  %s: mode %d, %u samples/s, frame %.1f ms, P_pre %u, %.3f frames a codeword (%.3f s), "
                "container %llu bytes\n"
                "    a frame takes 0 to %.1f containers; longest run of empty frames %u; longest wait %.3f s\n"
                "    link %.0f bytes/s; at most %u bytes wait, %.3f s of audio\n",
                name, mode, cfg.ofdm.sample_rate, 1000.0 * carrierFrameSamples(cfg) / fs, P, frames_cw,
                static_cast<double>(info.C) / (static_cast<double>(cfg.air.frame.cells_per_frame) /
                                               (static_cast<double>(carrierFrameSamples(cfg)) / fs)),
                static_cast<unsigned long long>(info.B_full), static_cast<double>(most) / info.B_full,
                plan.empty_frames, plan.longest_wait_s, plan.bytes_per_second, peak,
                peak / plan.bytes_per_second);

    check(std::abs(plan.bytes_per_second * 8.0 / carrierNetBitrate(cfg, static_cast<uint8_t>(mode)) - 1.0) < 1e-9,
          std::string(name) + ": the plan's rate is the carrier's net rate");

    // Two starts: at a superframe's head, and at a preamble slot inside one.
    for (const uint32_t f0 : {0u, P * (kAirSuperframeFrames / P / 2)}) {
        CarrierTx tx(cfg);
        if (!tx.restart({7, f0})) { check(false, std::string(name) + ": the start is a slot"); return; }
        const double rate = 0.99 * plan.bytes_per_second;
        // One packet every Opus frame, or on a fast link as many streams as
        // keep each below 500 bytes, all ending together.
        const double all  = rate * opus_ms / 1000.0;
        const double each = std::ceil(all / 500.0);
        const size_t pkt  = static_cast<size_t>(all / each) - (2 + kLinkPacketCrcBytes);
        double time = 0.0, time_before = 0.0;   // in Opus frames
        double due = 0.0;                       // packets that have come and are not queued
        size_t wrong = 0, held = 0, padded = 0, max_wait = 0;
        uint64_t pad_before = 0;
        ComplexBuf out;
        const size_t n = f0 == 0 ? 2 * kAirSuperframeFrames : kAirSuperframeFrames;
        for (size_t k = 0; k < n; ++k) {
            const uint32_t f = tx.frameCounter();
            time += static_cast<double>(tx.nextFrameSamples()) / fs * 1000.0 / opus_ms;
            due += each * (std::floor(time) - std::floor(time_before));
            time_before = time;
            const std::vector<uint8_t> data(pkt, static_cast<uint8_t>(k));
            while (due >= 1.0 && tx.queuedBytes() < plan.allowed[f]) {
                if (!tx.push(0, data.data(), data.size())) break;
                due -= 1.0;
            }
            if (due >= 1.0) ++held;                          // a whole packet the rule keeps out
            max_wait = std::max(max_wait, tx.queuedBytes());
            // Inside the superframe of a late start the first frames send
            // filler where the plan has a codeword that began before them.
            const size_t takes = tx.framePayloadBytes();
            const bool start_up = f0 != 0 && k * cfg.air.frame.cells_per_frame <
                                                 2 * std::max<uint64_t>(info.C, airIlWindowCells(cfg.air.plan));
            if (takes != plan.taken[f] && !(start_up && takes < plan.taken[f])) ++wrong;
            out.clear();
            tx.emitFrame(out);
            const uint64_t pad = tx.stats().padding_bytes;
            if (pad != pad_before && due >= 1.0) ++padded;
            pad_before = pad;
        }
        char line[256];
        std::snprintf(line, sizeof(line), "%s from frame %u: %zu frames whose bytes differ from the transmitter's, "
                      "%zu that kept a packet out, %zu padded over one; most queued %zu of %u",
                      name, f0, wrong, held, padded, max_wait, peak);
        check(wrong == 0 && held == 0 && padded == 0 && max_wait <= peak, line);
    }
}

void testFeedPlan(QCoreApplication&) {
    std::printf("\n--- feed-plan: what waits for a codeword ---\n");
    feedCase("FFT 64", planOf(64, 12000, CyclicPrefix::CP_1_8, 8), 0, 60.0);
    feedCase("FFT 64 wide", planOf(64, 48000, CyclicPrefix::CP_1_8, 8), 0, 20.0);
    feedCase("default plan", OFDMParams{}, modeOf(Modulation::QAM16, FECRate::Rate_1_2), 20.0);
    feedCase("default plan, robust", OFDMParams{}, modeOf(Modulation::QPSK, FECRate::Rate_1_2), 20.0);
    feedCase("wide plan", planOf(1024, 192000, CyclicPrefix::CP_1_8, 0),
             modeOf(Modulation::QAM1024, FECRate::Rate_5_6), 20.0);
}

// Absolute frame number of a logged frame, and of a clock time on `cfg`.
uint64_t absoluteFrame(const AudioEngine::TxFrameRecord& r) {
    return r.superframe * kAirSuperframeFrames + r.counter;
}
uint64_t slotAt(const CarrierLinkConfig& cfg, uint64_t unix_ns) {
    const AirTxPosition p = airPositionAt(cfg.air.plan, cfg.air.frame, cfg.air.preamble_long_syms,
                                          cfg.air.preamble_every_frames, unix_ns);
    return p.superframe * kAirSuperframeFrames + p.frame;
}

struct Counts { AudioEngine::StreamPacketCounts p; CarrierTxStats tx; };
Counts countsOf(AudioEngine& e, size_t carrier, size_t stream) {
    return {e.streamPacketCounts(carrier, stream), e.carrierTxStatsSnapshot(carrier)};
}

// Seconds from a byte's push to its packet at the receiver, at the most: the
// wait for a container, and the delay of the interleaver.
double pipelineSeconds(const CarrierLinkConfig& cfg, const TxFeedPlan& plan) {
    uint32_t peak = 0;
    for (const uint32_t a : plan.allowed) peak = std::max(peak, a);
    const AirInterleaver il = airInterleaver(cfg.air.plan, airModeInfo(cfg.tx_mode), AirFraming::Broadcast);
    return peak / plan.bytes_per_second + 1.1 * airCellsToSeconds(cfg.air.plan, il.delay_cells) +
           2.0 * carrierFrameSamples(cfg) / static_cast<double>(cfg.ofdm.sample_rate);
}

void printNotices(const Run& r) {
    for (const std::string& n : r.notices) std::printf("    notice: %s\n", n.substr(0, 220).c_str());
}

void testStartAudio(QCoreApplication& app) {
    std::printf("\n--- start-audio: a start on the clock, and audio through ---\n");
    CarrierLinkConfig cfg;
    TxFeedPlan plan;
    Counts first, end;
    size_t peak = 0;
    std::vector<AudioEngine::TxFrameRecord> log;
    const uint64_t before = airClockNowNs();
    uint64_t after = 0;
    std::vector<Step> steps;
    steps.push_back({0.02, [&](AudioEngine&, AppState&) { after = airClockNowNs(); }});
    steps.push_back({3.0, [&](AudioEngine& e, AppState&) {
                         log = e.txFrameLog();
                         first = countsOf(e, 0, 0);
                     }});
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
                                ec.stream_air = true;
                                st.stream_configs[0].enabled = true;
                                // Short Opus frames: the input ring keeps four, 40 ms,
                                // far less than the time between two containers.
                                st.stream_configs[0].frame_ms = 10;
                                setModcod(st, Modulation::QAM16, FECRate::Rate_1_2);
                                toneStreams(st);
                            },
                            20.0, steps, [&](AudioEngine& e) {
                                cfg  = e.linkConfigSnapshot(0);
                                plan = e.txFeedPlanSnapshot(0);
                                end  = countsOf(e, 0, 0);
                                peak = e.txQueuePeakBytes(0);
                            });
    printNotices(r);
    check(cfg.air.on, "the carrier is on the stream air interface");
    if (!cfg.air.on || log.empty()) { check(false, "frames were sent"); return; }

    const uint64_t a0 = absoluteFrame(log.front());
    char m[320];
    std::snprintf(m, sizeof(m), "the first frame (superframe %llu, counter %u) is the clock's preamble slot",
                  static_cast<unsigned long long>(log.front().superframe), log.front().counter);
    check(log.front().preamble && a0 % cfg.air.preamble_every_frames == 0 &&
              a0 >= slotAt(cfg, before) && a0 <= slotAt(cfg, after), m);
    size_t breaks = 0, bad_preambles = 0;
    for (size_t i = 0; i < log.size(); ++i) {
        if (i > 0 && absoluteFrame(log[i]) != absoluteFrame(log[i - 1]) + 1) ++breaks;
        if (log[i].preamble != (log[i].counter % cfg.air.preamble_every_frames == 0)) ++bad_preambles;
    }
    check(breaks == 0 && bad_preambles == 0, "the frames that follow count on, with a preamble in every slot");

    uint32_t bound = 0;
    for (const uint32_t a : plan.allowed) bound = std::max(bound, a);
    const double pps = static_cast<double>(end.p.sent) / 20.0;
    const double late = pipelineSeconds(cfg, plan);
    std::snprintf(m, sizeof(m), "mode %u, up to %u frame(s) in a row take nothing: by 3 s sent %llu, received %llu; by 20 s sent %llu, received %llu, dropped %llu",
                  cfg.tx_mode, plan.empty_frames, static_cast<unsigned long long>(first.p.sent),
                  static_cast<unsigned long long>(first.p.received), static_cast<unsigned long long>(end.p.sent),
                  static_cast<unsigned long long>(end.p.received), static_cast<unsigned long long>(end.p.dropped));
    std::printf("  %s\n", m);
    check(first.p.received > 0, "packets came out within 3 s");
    check(end.p.dropped == 0, "no audio was dropped");
    std::snprintf(m, sizeof(m), "20 s of audio are packets: %.1f a second, expected 100", pps);
    check(std::abs(pps - 100.0) <= 1.0, m);
    std::snprintf(m, sizeof(m), "all but what is on its way came out: %lld packets, at most %.0f (%.2f s)",
                  static_cast<long long>(end.p.sent - end.p.received), late * pps, late);
    check(end.p.received <= end.p.sent && static_cast<double>(end.p.sent - end.p.received) <= late * pps, m);
    std::snprintf(m, sizeof(m), "most bytes left queued after a frame: %zu, under the feed plan's %u", peak, bound);
    check(peak > 0 && peak <= bound, m);
    const double padding = static_cast<double>(end.tx.padding_bytes) /
                           static_cast<double>(end.tx.padding_bytes + end.tx.payload_bytes);
    std::snprintf(m, sizeof(m), "%.1f %% of the container bytes were padding (the rate plan leaves 1 %% and whole-byte packets)",
                  100.0 * padding);
    check(padding < 0.05, m);
    check(countNotices(r, "do not fit") == 0, "the streams fit the link: no notice");
}

void testPauseResume(QCoreApplication& app) {
    std::printf("\n--- pause-resume: the frame counter follows the clock through a pause ---\n");
    CarrierLinkConfig cfg;
    TxFeedPlan plan;
    Counts paused, resumed, end;
    std::vector<AudioEngine::TxFrameRecord> log1, log2;
    const uint64_t before = airClockNowNs();
    uint64_t after = 0;
    constexpr double OFF = 5.0, ON = 9.0, END = 19.0;
    const auto key = [](AppState& st, bool on) {
        std::lock_guard<std::mutex> lk(st.mtx);
        st.tx_enabled = on;
    };
    std::vector<Step> steps;
    steps.push_back({0.02, [&](AudioEngine&, AppState&) { after = airClockNowNs(); }});
    steps.push_back({OFF, [&](AudioEngine&, AppState& st) { key(st, false); }});
    steps.push_back({ON, [&](AudioEngine& e, AppState& st) {
                         log1   = e.txFrameLog();
                         paused = countsOf(e, 0, 0);
                         key(st, true);
                     }});
    // The transmitter's statistics start over with the stream.
    steps.push_back({ON + 1.0, [&](AudioEngine& e, AppState&) {
                         resumed = countsOf(e, 0, 0);
                         log2    = e.txFrameLog();
                     }});
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
                                ec.stream_air = true;
                                st.stream_configs[0].enabled = true;
                                toneStreams(st);
                            },
                            END, steps, [&](AudioEngine& e) {
                                cfg  = e.linkConfigSnapshot(0);
                                plan = e.txFeedPlanSnapshot(0);
                                end  = countsOf(e, 0, 0);
                            });
    printNotices(r);
    if (!cfg.air.on || log1.empty() || log2.size() <= log1.size()) {
        check(false, "frames were sent before and after the pause");
        return;
    }
    const uint64_t last  = absoluteFrame(log1.back());
    const AudioEngine::TxFrameRecord& back = log2[log1.size()];
    const uint64_t first = absoluteFrame(back);
    const auto at = [](uint64_t ns, double s) { return ns + static_cast<uint64_t>(s * 1e9); };
    char m[320];
    std::snprintf(m, sizeof(m), "the pause of %.0f s takes the counter from frame %llu to %llu, the clock's slot",
                  ON - OFF, static_cast<unsigned long long>(last), static_cast<unsigned long long>(first));
    check(back.preamble && first > last && first >= slotAt(cfg, at(before, ON)) &&
              first <= slotAt(cfg, at(after, ON + 0.1)), m);
    const double late = pipelineSeconds(cfg, plan);
    std::snprintf(m, sizeof(m), "at the pause sent %llu, received %llu; at the end sent %llu, received %llu, dropped %llu",
                  static_cast<unsigned long long>(paused.p.sent), static_cast<unsigned long long>(paused.p.received),
                  static_cast<unsigned long long>(end.p.sent), static_cast<unsigned long long>(end.p.received),
                  static_cast<unsigned long long>(end.p.dropped));
    std::printf("  %s\n", m);
    check(end.p.dropped == 0, "no audio was dropped");
    const long long sent = static_cast<long long>(end.p.sent - paused.p.sent);
    const long long recv = static_cast<long long>(end.p.received - paused.p.received);
    std::snprintf(m, sizeof(m), "after the pause %lld packets went in and %lld came out, all but at most %.0f",
                  sent, recv, late * 50.0);
    check(sent > 480 && recv <= sent && static_cast<double>(sent - recv) <= late * 50.0, m);
    check(resumed.tx.restarts == 1, "one start after the pause");
}

// FFT 64 at 12 kHz in the most robust mode a user can pick (the table's mode 0,
// repeated, has no modulation and code rate of its own; feed-plan covers it).
// That is under a third of what Opus needs at its lowest rate, so audio has to
// be dropped: the engine says so, sends full containers only, and keeps the
// delay within the feed plan.
void testRobustFft64(QCoreApplication& app) {
    std::printf("\n--- robust-fft64: a link that is slower than the audio ---\n");
    CarrierSpec spec;
    spec.segments.push_back({5000.0, 14000.0});
    spec.subcarrier_spacing_hz = 187.5;
    spec.cp_duration_s = 8.0 / 12000.0;
    const CarrierPlan p = derivePlan(48000, spec);
    if (!p.ok) { check(false, "the plan is accepted: " + p.refusal); return; }
    CarrierLinkConfig cfg;
    TxFeedPlan plan;
    Counts mid, end;
    size_t peak = 0;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                ec.stream_air = true;
                                st.modem.sample_rate = 48000;
                                detail::applyPlanNumerology(st.ofdm, p.ofdm);
                                st.modem.center_freq = static_cast<float>(p.center_hz);
                                st.ofdm.target_bw_hz = st.modem.signal_bw;
                                st.plan1 = spec;
                                setModcod(st, Modulation::BPSK, FECRate::Rate_1_4);
                                st.stream_configs[0].enabled  = true;
                                st.stream_configs[0].frame_ms = 60;
                                toneStreams(st);
                            },
                            40.0, {{10.0, [&](AudioEngine& e, AppState&) { mid = countsOf(e, 0, 0); }}},
                            [&](AudioEngine& e) {
                                cfg  = e.linkConfigSnapshot(0);
                                plan = e.txFeedPlanSnapshot(0);
                                end  = countsOf(e, 0, 0);
                                peak = e.txQueuePeakBytes(0);
                            });
    printNotices(r);
    if (!cfg.air.on) { check(false, "the carrier runs"); return; }
    char m[320];
    std::snprintf(m, sizeof(m), "FFT %u at %u samples/s, mode %u: up to %u frame(s) in a row take nothing, %.0f bytes/s",
                  static_cast<unsigned>(cfg.ofdm.fft_size), cfg.ofdm.sample_rate, cfg.tx_mode, plan.empty_frames,
                  plan.bytes_per_second);
    check(cfg.ofdm.fft_size == 64 && cfg.ofdm.sample_rate == 12000 && plan.empty_frames >= 1, m);
    check(countNotices(r, "audio will be dropped") == 1, "the engine says that audio will be dropped");
    const auto diff = [](uint64_t a, uint64_t b) { return static_cast<long long>(b - a); };
    const long long sent = diff(mid.p.sent, end.p.sent), recv = diff(mid.p.received, end.p.received);
    const long long dropped = diff(mid.p.dropped, end.p.dropped);
    const long long padding = diff(mid.tx.padding_bytes, end.tx.padding_bytes);
    const long long bytes   = diff(mid.tx.payload_bytes, end.tx.payload_bytes);
    std::snprintf(m, sizeof(m), "10 s to 40 s: %lld packets sent, %lld received, %lld dropped; %lld bytes taken, %lld of padding",
                  sent, recv, dropped, bytes, padding);
    std::printf("  %s\n", m);
    check(sent + dropped >= 495 && sent + dropped <= 505, "every 60 ms Opus frame was sent or counted as dropped");
    check(padding <= static_cast<long long>(end.tx.codewords - mid.tx.codewords),
          "no container is padded while audio waits (a byte each at most, before a length field)");
    check(std::abs(static_cast<double>(bytes) / (30.0 * plan.bytes_per_second) - 1.0) < 0.06, "the link is filled");
    uint32_t bound = 0;
    for (const uint32_t a : plan.allowed) bound = std::max(bound, a);
    std::snprintf(m, sizeof(m), "most queued after a frame %zu bytes, within %u and one packet", peak, bound);
    check(peak <= bound + 49, m);
    const double pps = static_cast<double>(sent) / 30.0;
    std::snprintf(m, sizeof(m), "%lld packets are on their way or lost, at most %.0f",
                  static_cast<long long>(end.p.sent - end.p.received), 1.0 + pipelineSeconds(cfg, plan) * pps);
    check(end.p.sent - end.p.received <= 1.0 + pipelineSeconds(cfg, plan) * pps, m);
}

// The engine's own codec (no stream enabled) at the default configuration.
void testOwnCodec(QCoreApplication& app) {
    std::printf("\n--- own-codec: the engine's own audio, no stream enabled ---\n");
    TxFeedPlan plan;
    Counts end;
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
                                ec.stream_air     = true;
                                ec.generate_tone  = true;
                                ec.tone_amplitude = 0.3f;
                                for (auto& sc : st.stream_configs) sc.enabled = false;
                            },
                            20.0, {}, [&](AudioEngine& e) {
                                plan = e.txFeedPlanSnapshot(0);
                                end  = countsOf(e, 0, 0);
                            });
    printNotices(r);
    char m[320];
    std::snprintf(m, sizeof(m), "up to %u frame(s) in a row take nothing, %.3f s between containers; sent %llu, received %llu, dropped %llu",
                  plan.empty_frames, plan.longest_wait_s, static_cast<unsigned long long>(end.p.sent),
                  static_cast<unsigned long long>(end.p.received),
                  static_cast<unsigned long long>(r.end.status.audio_dropped_packets));
    check(end.p.sent > 300 && end.p.received + 60 > end.p.sent && end.p.received <= end.p.sent &&
              r.end.status.audio_dropped_packets == 0, m);
}

void testTwoCarriers(QCoreApplication& app) {
    std::printf("\n--- two-carriers: each on its own frame clock ---\n");
    CarrierLinkConfig cfg[2];
    TxFeedPlan plan[2];
    Counts end[2];
    size_t peak[2] = {0, 0};
    std::string refused, refused_long, accepted;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                ec.stream_air = true;
                                twoCarrierSetup(st);
                                // 5 kHz at FFT 256 has 6 pilots, and the frame
                                // counter needs 8; with a pilot every 4 subcarriers
                                // a frame has more symbols than the pilot word.
                                refused = carriersProblem(st, nullptr, nullptr, true);
                                for (OFDMParams* o : {&st.ofdm, &st.carrier2.ofdm}) o->pilot_spacing = 4;
                                refused_long = carriersProblem(st, nullptr, nullptr, true);
                                for (OFDMParams* o : {&st.ofdm, &st.carrier2.ofdm}) o->fft_size = 512;
                                accepted = carriersProblem(st, nullptr, nullptr, true);
                            },
                            15.0, {}, [&](AudioEngine& e) {
                                for (size_t c = 0; c < 2; ++c) {
                                    cfg[c]  = e.linkConfigSnapshot(c);
                                    plan[c] = e.txFeedPlanSnapshot(c);
                                    end[c]  = countsOf(e, c, c);
                                    peak[c] = e.txQueuePeakBytes(c);
                                }
                            });
    printNotices(r);
    check(refused.find("this plan has 6 pilots") != std::string::npos,
          "a carrier with 6 pilots is refused by the configuration check: '" + refused.substr(0, 120) + "'");
    check(refused_long.find("symbols a frame") != std::string::npos,
          "one with too many symbols a frame as well: '" + refused_long.substr(0, 170) + "'");
    check(accepted.empty(), "at FFT 512 with a pilot every 4 subcarriers it is accepted" + accepted);
    for (size_t c = 0; c < 2; ++c) {
        if (!cfg[c].air.on) { check(false, "carrier " + std::to_string(c + 1) + " runs"); continue; }
        uint32_t bound = 0;
        for (const uint32_t a : plan[c].allowed) bound = std::max(bound, a);
        const double late = pipelineSeconds(cfg[c], plan[c]);
        const double pps  = static_cast<double>(end[c].p.sent) / 15.0;
        char m[320];
        std::snprintf(m, sizeof(m), "carrier %zu, mode %u: sent %llu, received %llu (at most %.0f on their way), "
                      "dropped %llu, most queued %zu of %u", c + 1, cfg[c].tx_mode,
                      static_cast<unsigned long long>(end[c].p.sent),
                      static_cast<unsigned long long>(end[c].p.received), late * pps,
                      static_cast<unsigned long long>(end[c].p.dropped), peak[c], bound);
        check(end[c].p.sent > 700 && end[c].p.received <= end[c].p.sent &&
                  static_cast<double>(end[c].p.sent - end[c].p.received) <= late * pps &&
                  end[c].p.dropped == 0 && peak[c] <= bound, m);
    }
}

}  // namespace

int main(int argc, char** argv) {
    const Program program = {
        {
            {"feed-plan", testFeedPlan},
            {"start-audio", testStartAudio},
            {"pause-resume", testPauseResume},
            {"robust-fft64", testRobustFft64},
            {"own-codec", testOwnCodec},
            {"two-carriers", testTwoCarriers},
        },
        {}};
    return runProgram(program, argc, argv);
}
