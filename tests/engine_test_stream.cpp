/**
 * @file engine_test_stream.cpp
 * @brief AudioEngine on the stream air interface.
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
 *   mode-change    a new modulation and code rate that no one announced: the
 *                  transmitter starts again in the new mode at a preamble slot,
 *                  the receiver stays and tunes in again within the bound, and
 *                  a second carrier notices nothing; and a mode with another
 *                  preamble, set by the user
 *   front-end      the gain stands still while Acquiring (1024-QAM 8/9)
 *   front-end-iq   the I/Q balance is held from the first sign of a frame stream
 *   front-end-tuner  oscillator and channel filter wait for the lock
 *   held-burst     the frames held while Acquiring: in order, none dropped,
 *                  none counted as lost
 *   latency        the latency shown against the packets really on their way
 *   far-end        another end's preamble: said for a stream of them, not for one
 *   status-text    the status line and the readouts on a signal, on a new mode,
 *                  on the signal 6 dB under the mode's loss point, and after it
 *                  has gone; two carriers have a line each
 *   status-move    a new mode that the receiver takes by moving its lock: nothing
 *                  says after it that the lock was lost or is new
 *   status-noise   60 s of noise: "Searching..." and nothing else
 *   status-device  a radio device that stops takes the lock and the figures
 *   status-restart the receiver's own resets are said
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
    g_sim_system_clock = true;
    const uint64_t before = airClockNowNs();
    uint64_t after = 0;
    std::vector<Step> steps;
    steps.push_back({0.02, [&](AudioEngine&, AppState&) { after = airClockNowNs(); }});
    steps.push_back({3.0, [&](AudioEngine& e, AppState&) {
                         log = e.txFrameLog();
                         first = countsOf(e, 0, 0);
                     }});
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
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
    check(cfg.air.pilots != nullptr, "the carrier is on the stream air interface");
    if (!cfg.air.pilots || log.empty()) { check(false, "frames were sent"); return; }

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

    // How unevenly the frames take their containers depends on the mode: the
    // same with others, and one count of what was dropped.
    // Each of them is fast enough for the stream, so none says otherwise.
    uint64_t dropped = 0;
    size_t unfit = 0;
    std::string each;
    const std::pair<Modulation, FECRate> others[] = {
        {Modulation::QPSK, FECRate::Rate_2_3}, {Modulation::QPSK, FECRate::Rate_3_4},
        {Modulation::QAM16, FECRate::Rate_3_4}, {Modulation::QAM64, FECRate::Rate_3_4},
        {Modulation::QAM256, FECRate::Rate_2_3}};
    for (const auto& o : others) {
        const Run rr = runEngine(app, [&](AppState& st, AudioEngineConfig&) {
                            st.stream_configs[0].enabled = true;
                            st.stream_configs[0].frame_ms = 10;
                            setModcod(st, o.first, o.second);
                            toneStreams(st);
                        },
                        20.0, {}, [&](AudioEngine& e) { end = countsOf(e, 0, 0); });
        dropped += end.p.dropped;
        unfit += countNotices(rr, "do not fit");
        each += " " + std::to_string(end.p.sent) + "/" + std::to_string(end.p.dropped);
    }
    check(dropped == 0 && unfit == 0, "five other modes, sent/dropped:" + each);
}

void testPauseResume(QCoreApplication& app) {
    std::printf("\n--- pause-resume: the frame counter follows the clock through a pause ---\n");
    CarrierLinkConfig cfg;
    TxFeedPlan plan;
    Counts paused, resumed, end;
    std::vector<AudioEngine::TxFrameRecord> log1, log2;
    g_sim_system_clock = true;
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
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
                                st.stream_configs[0].enabled = true;
                                toneStreams(st);
                            },
                            END, steps, [&](AudioEngine& e) {
                                cfg  = e.linkConfigSnapshot(0);
                                plan = e.txFeedPlanSnapshot(0);
                                end  = countsOf(e, 0, 0);
                            });
    printNotices(r);
    if (!cfg.air.pilots || log1.empty() || log2.size() <= log1.size()) {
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
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig&) {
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
    if (!cfg.air.pilots) { check(false, "the carrier runs"); return; }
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
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig&) {
                                twoCarrierSetup(st);
                                // 5 kHz at FFT 256 has 6 pilots, and the frame
                                // counter needs 8; with a pilot every 4 subcarriers
                                // a frame has more symbols than the pilot word.
                                for (OFDMParams* o : {&st.ofdm, &st.carrier2.ofdm}) { o->fft_size = 256; o->pilot_spacing = 8; }
                                refused = carriersProblem(st);
                                for (OFDMParams* o : {&st.ofdm, &st.carrier2.ofdm}) o->pilot_spacing = 4;
                                refused_long = carriersProblem(st);
                                for (OFDMParams* o : {&st.ofdm, &st.carrier2.ofdm}) o->fft_size = 512;
                                accepted = carriersProblem(st);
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
        if (!cfg[c].air.pilots) { check(false, "carrier " + std::to_string(c + 1) + " runs"); continue; }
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

double fsOf(const CarrierLinkConfig& cfg) { return static_cast<double>(cfg.ofdm.sample_rate); }
double frameSeconds(const CarrierLinkConfig& cfg) {
    return (carrierFrameSamples(cfg) +
            static_cast<double>(carrierPreambleSamples(cfg)) / cfg.air.preamble_every_frames) / fsOf(cfg);
}

// Seconds after a restart in another mode until packets come again, at the
// most: 8 frames without a codeword and the frame in progress until the old
// lock is given up, a preamble interval, the 20 frames an attempt may take, and
// the way through the link in the new mode.
double comeBackSeconds(const CarrierLinkConfig& cfg, const TxFeedPlan& plan) {
    return (9.0 + cfg.air.preamble_every_frames + 20.0) * frameSeconds(cfg) + pipelineSeconds(cfg, plan);
}

void changeMode(AudioEngine& e, AppState& st, size_t carrier, Modulation m, FECRate r) {
    {
        std::lock_guard<std::mutex> lk(st.mtx);
        (carrier == 0 ? st.ofdm : st.carrier2.ofdm).modulation = m;
        (carrier == 0 ? st.frame : st.carrier2.frame).fec_rate = r;
    }
    e.onConfigChanged();
}

void testModeChange(QCoreApplication& app) {
    std::printf("\n--- mode-change: a new modulation and code rate on the air ---\n");
    char m[360];
    // Not announced (setTxModcodOverride): a listener finds the new mode on its
    // own. A change by the user is announced (engine_test_announced-change).
    {
        const double T = 6.0;
        CarrierLinkConfig cfg;
        TxFeedPlan plan;
        std::vector<AudioEngine::TxFrameRecord> log;
        CarrierRxStats rx0, rx1;
        Counts at_change, end;
        double back = -1.0;
        uint64_t received_then = 0;
        std::vector<Step> steps;
        steps.push_back({T, [&](AudioEngine& e, AppState&) {
                             rx0 = e.carrierRxStatsSnapshot(0);
                             at_change = countsOf(e, 0, 0);
                             e.setTxModcodOverride(Modulation::QAM16, FECRate::Rate_3_4);
                         }});
        // The packets of the old mode still in the receiver come within two
        // frames; from there on a packet is one of the new mode.
        steps.push_back({T + 0.3, [&](AudioEngine& e, AppState&) {
                             log = e.txFrameLog();
                             received_then = countsOf(e, 0, 0).p.received;
                         }});
        for (int i = 1; i < 900; ++i)
            steps.push_back({T + 0.3 + 0.01 * i, [&, i](AudioEngine& e, AppState&) {
                                 if (back < 0.0 && countsOf(e, 0, 0).p.received > received_then) back = 0.3 + 0.01 * i;
                             }});
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
                                    st.stream_configs[0].enabled = true;
                                    setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                                    toneStreams(st);
                                },
                                20.0, steps, [&](AudioEngine& e) {
                                    cfg  = e.linkConfigSnapshot(0);
                                    plan = e.txFeedPlanSnapshot(0);
                                    end  = countsOf(e, 0, 0);
                                    rx1  = e.carrierRxStatsSnapshot(0);
                                });
        printNotices(r);
        const int want = modeOf(Modulation::QAM16, FECRate::Rate_3_4);
        size_t k = 0;
        while (k < log.size() && log[k].modulation == Modulation::QPSK) ++k;
        check(k > 0 && k < log.size(), "the change shows in the frames sent");
        if (k == 0 || k >= log.size()) return;
        const uint64_t a = absoluteFrame(log[k]), b = absoluteFrame(log[k - 1]);
        const uint64_t P = cfg.air.preamble_every_frames;
        std::snprintf(m, sizeof(m), "the new mode starts at frame %llu, %llu after the last one, with a preamble; "
                      "the preamble slot after it is %llu",
                      static_cast<unsigned long long>(a % kAirSuperframeFrames), static_cast<unsigned long long>(a - b),
                      static_cast<unsigned long long>((b + P) / P * P % kAirSuperframeFrames));
        check(log[k].preamble && a % P == 0 && a > b && a - b <= P && log[k].fec == FECRate::Rate_3_4, m);
        std::snprintf(m, sizeof(m), "the receiver was not built again: %llu locks, %llu lost, %.2f s of samples",
                      static_cast<unsigned long long>(rx1.acquisitions), static_cast<unsigned long long>(rx1.locks_lost),
                      static_cast<double>(rx1.samples_in) / fsOf(cfg));
        check(rx0.acquisitions == 1 && rx1.acquisitions >= 2 && rx1.acquisitions <= 3 &&
                  rx1.samples_in > static_cast<uint64_t>(19.0 * fsOf(cfg)), m);
        CarrierLinkConfig in_new = cfg;
        in_new.tx_mode = static_cast<uint8_t>(want);
        const double bound = comeBackSeconds(in_new, plan);
        std::snprintf(m, sizeof(m), "packets of the new mode come %.2f s after the change (at most %.2f s)", back, bound);
        check(back > 0.0 && back <= bound, m);
        // Nothing wrong comes out: every packet is one that was sent, and after
        // the lock every codeword decodes.
        const double pps = static_cast<double>(end.p.sent) / 20.0;
        std::snprintf(m, sizeof(m), "no wrong data: %llu packets sent, %llu received, %llu lost over the change "
                      "(at most %.0f)", static_cast<unsigned long long>(end.p.sent),
                      static_cast<unsigned long long>(end.p.received),
                      static_cast<unsigned long long>(end.p.sent - end.p.received), (bound + 1.0) * pps);
        check(end.p.received <= end.p.sent && end.p.received > at_change.p.received + 5.0 * pps &&
                  static_cast<double>(end.p.sent - end.p.received) <= (bound + 1.0) * pps && end.p.dropped == 0, m);
        check(r.notices.empty(), "no notice");
    }

    // Two carriers: the second one's stream goes on without a gap.
    {
        CarrierRxStats a, b, before;
        CarrierLinkConfig cfg;
        TxFeedPlan plan;
        std::vector<Step> steps;
        steps.push_back({6.0, [&](AudioEngine& e, AppState&) {
                             before = e.carrierRxStatsSnapshot(0);
                             e.setTxModcodOverride(Modulation::QAM16, FECRate::Rate_1_2);
                         }});
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
                                    twoCarrierSetup(st);
                                    for (OFDMParams* o : {&st.ofdm, &st.carrier2.ofdm}) {
                                        o->pilot_spacing = 4;
                                        o->fft_size = 512;
                                    }
                                    setModcod(st, Modulation::QAM16, FECRate::Rate_3_4);
                                },
                                45.0, steps, [&](AudioEngine& e) {
                                    cfg  = e.linkConfigSnapshot(0);
                                    plan = e.txFeedPlanSnapshot(0);
                                    a = e.carrierRxStatsSnapshot(0);
                                    b = e.carrierRxStatsSnapshot(1);
                                });
        cfg.tx_mode = static_cast<uint8_t>(modeOf(Modulation::QAM16, FECRate::Rate_1_2));
        printNotices(r);
        std::snprintf(m, sizeof(m), "carrier 1 decodes the new mode: %llu codewords by 6 s, %llu by 45 s (back within %.1f s, frames of %.2f s)",
                      static_cast<unsigned long long>(before.codewords_ok), static_cast<unsigned long long>(a.codewords_ok),
                      comeBackSeconds(cfg, plan), frameSeconds(cfg));
        check(comeBackSeconds(cfg, plan) < 36.0 && a.codewords_ok > before.codewords_ok + 10, m);
        std::snprintf(m, sizeof(m), "two carriers: carrier 1 locked %llu time(s) and moved its lock %llu time(s), carrier 2 locked %llu time(s), %llu of its %llu codewords decoded",
                      static_cast<unsigned long long>(a.acquisitions), static_cast<unsigned long long>(a.lock_moves),
                      static_cast<unsigned long long>(b.acquisitions),
                      static_cast<unsigned long long>(b.codewords_ok), static_cast<unsigned long long>(b.codewords));
        check(a.acquisitions + a.lock_moves == 2 && b.acquisitions == 1 && b.locks_lost == 0 && b.codewords > 0 &&
                  b.codewords_ok == b.codewords, m);
    }

    // A mode whose preamble has another number of long symbols: the carrier is
    // built again, and comes back in that mode.
    {
        const LinkMode* lm = linkMode(48);
        check(lm != nullptr, "mode 48 exists");
        if (!lm) return;
        CarrierLinkConfig was, now;
        CarrierRxStats rx;
        std::vector<Step> steps;
        steps.push_back({5.0, [&](AudioEngine& e, AppState& st) {
                             was = e.linkConfigSnapshot(0);
                             changeMode(e, st, 0, lm->mod, lm->rate);
                         }});
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
                                    setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                                },
                                30.0, steps, [&](AudioEngine& e) {
                                    now = e.linkConfigSnapshot(0);
                                    rx  = e.carrierRxStatsSnapshot(0);
                                });
        std::snprintf(m, sizeof(m), "to mode %u: %u long symbols instead of %u, %llu lock, %llu of %llu codewords decoded",
                      now.tx_mode, now.air.preamble_long_syms, was.air.preamble_long_syms,
                      static_cast<unsigned long long>(rx.acquisitions), static_cast<unsigned long long>(rx.codewords_ok),
                      static_cast<unsigned long long>(rx.codewords));
        check(now.tx_mode == 48 && now.air.preamble_long_syms > was.air.preamble_long_syms &&
                  rx.acquisitions == 1 && rx.codewords_ok > 0 && rx.codewords_ok == rx.codewords, m);
    }
}

// The preambles sent, changed while on the air: the stream runs on, the
// receiver keeps its lock, and no packet is lost.
void testPreamblesChange(QCoreApplication& app) {
    std::printf("\n--- preambles-change: another choice of preambles on the air ---\n");
    char m[360];
    struct At { Counts c; CarrierRxStats rx; };
    At at[5];
    CarrierLinkConfig cfg;
    const auto read = [&](AudioEngine& e, int i) { at[i] = {countsOf(e, 0, 0), e.carrierRxStatsSnapshot(0)}; };
    const auto choose = [](AudioEngine& e, AppState& st, AirPreambles how) {
        {
            std::lock_guard<std::mutex> lk(st.mtx);
            st.frame.preambles = how;
        }
        e.onConfigChanged();
    };
    std::vector<Step> steps;
    steps.push_back({8.0,  [&](AudioEngine& e, AppState& st) { read(e, 0); choose(e, st, AirPreambles::Beacon); }});
    steps.push_back({18.0, [&](AudioEngine& e, AppState& st) { read(e, 1); choose(e, st, AirPreambles::None); }});
    steps.push_back({28.0, [&](AudioEngine& e, AppState& st) { read(e, 2); choose(e, st, AirPreambles::Cadence); }});
    steps.push_back({38.0, [&](AudioEngine& e, AppState&) { read(e, 3); }});
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
                                st.stream_configs[0].enabled = true;
                                setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                                toneStreams(st);
                            },
                            40.0, steps, [&](AudioEngine& e) {
                                cfg = e.linkConfigSnapshot(0);
                                read(e, 4);
                            });
    printNotices(r);
    const auto sent = [&](int a, int b) { return at[b].c.tx.preambles - at[a].c.tx.preambles; };
    std::snprintf(m, sizeof(m), "preambles sent: %llu at the cadence to 8 s, %llu as beacon to 18 s, %llu with none to 28 s, %llu at the cadence to 38 s",
                  static_cast<unsigned long long>(at[0].c.tx.preambles), static_cast<unsigned long long>(sent(0, 1)),
                  static_cast<unsigned long long>(sent(1, 2)), static_cast<unsigned long long>(sent(2, 3)));
    check(at[0].c.tx.preambles >= 5 && sent(0, 1) < sent(2, 3) && sent(1, 2) == 0 && sent(2, 3) >= 7, m);
    const At& end = at[4];
    std::snprintf(m, sizeof(m), "the stream ran on: %llu restarts, %llu lock, %llu lost, %llu of %llu codewords decoded",
                  static_cast<unsigned long long>(end.c.tx.restarts), static_cast<unsigned long long>(end.rx.acquisitions),
                  static_cast<unsigned long long>(end.rx.locks_lost), static_cast<unsigned long long>(end.rx.codewords_ok),
                  static_cast<unsigned long long>(end.rx.codewords));
    check(end.c.tx.restarts == at[0].c.tx.restarts && end.rx.acquisitions == 1 && end.rx.locks_lost == 0 &&
              end.rx.codewords > 0 && end.rx.codewords_ok == end.rx.codewords, m);
    // Sent and not yet received is what is on the way. At the cadence again it is
    // what it was before the changes: nothing went missing between.
    const auto on_the_way = [&](int i) {
        return static_cast<long long>(at[i].c.p.sent) - static_cast<long long>(at[i].c.p.received);
    };
    std::snprintf(m, sizeof(m), "no packet lost: on the way %lld before, %lld after (%llu sent, %llu received, %llu dropped)",
                  on_the_way(0), on_the_way(3), static_cast<unsigned long long>(end.c.p.sent),
                  static_cast<unsigned long long>(end.c.p.received), static_cast<unsigned long long>(end.c.p.dropped));
    check(on_the_way(3) <= on_the_way(0) + 3 && end.c.p.dropped == 0 && end.c.p.received > at[3].c.p.received, m);
    check(cfg.air.preambles == AirPreambles::Cadence, "the carrier holds the last choice");
    check(r.notices.empty(), "no notice");
}

// The receive state every tick, from a key-up at 1 s.
struct Tick {
    double t;
    ModemStats s;
    CarrierRxStats rx;
    AudioEngine::StreamPacketCounts p;
    size_t backlog;
    uint64_t dropped;
    float agc_db;
    bool iq_held;
    AudioEngine::RxHandoverInfo h;
};
std::vector<Step> everyTick(std::vector<Tick>& out, double from, double to) {
    std::vector<Step> steps;
    steps.push_back({1.0, [](AudioEngine&, AppState& st) {
                         std::lock_guard<std::mutex> lk(st.mtx);
                         st.tx_enabled = true;
                     }});
    const int n = static_cast<int>(std::lround((to - from) / 0.01));
    for (int i = 0; i < n; ++i) {
        const double t = from + 0.01 * i;
        steps.push_back({t, [&out, t](AudioEngine& e, AppState& st) {
                             float agc = 0.f;
                             {
                                 std::lock_guard<std::mutex> lk(st.mtx);
                                 agc = st.agc_gain_db;
                             }
                             out.push_back({t, snapshot(st).stats, e.carrierRxStatsSnapshot(0),
                                            e.streamPacketCounts(0, 0), e.monitorBacklog(), e.monitorDropped(), agc,
                                            e.iqBalanceFrozenSnapshot(0), e.rxHandover(0)});
                         }});
    }
    return steps;
}

void testFrontEnd(QCoreApplication& app) {
    std::printf("\n--- front-end: nothing moves while Acquiring ---\n");
    const std::string tap = outDir() + "/engine_stream_front_end.f32";
    std::vector<Tick> v;
    CarrierLinkConfig cfg;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                ec.loopback_real_if = true;
                                ec.loopback_channel.snr_db = 45.f;
                                ec.tx_passband_tap_path = tap;   // the route with converters
                                st.stream_configs[0].enabled = true;
                                setModcod(st, Modulation::QAM1024, FECRate::Rate_8_9);
                                // Quick enough to follow the signal's own level.
                                st.modem.agc.attack_ms  = 1.f;
                                st.modem.agc.release_ms = 5.f;
                                toneStreams(st);
                            },
                            8.0, everyTick(v, 1.0, 7.9), [&](AudioEngine& e) { cfg = e.linkConfigSnapshot(0); }, false);
    std::remove(tap.c_str());
    printNotices(r);
    size_t acquiring = 0, first_lock = v.size();
    float lo = 1e9f, hi = -1e9f;
    for (size_t i = 0; i < v.size() && first_lock == v.size(); ++i) {
        if (v[i].rx.acquisitions > 0) { first_lock = i; break; }
        if (v[i].s.sync_state != SyncState::Acquiring) continue;
        ++acquiring;
        lo = std::min(lo, v[i].agc_db);
        hi = std::max(hi, v[i].agc_db);
    }
    char m[300];
    std::snprintf(m, sizeof(m), "the status says Acquiring for %.2f s before the first lock", 0.01 * acquiring);
    check(acquiring >= 10 && first_lock < v.size(), m);
    if (first_lock >= v.size() || acquiring == 0) return;
    std::snprintf(m, sizeof(m), "the gain while Acquiring: %.4f to %.4f dB", static_cast<double>(lo), static_cast<double>(hi));
    check(hi - lo < 0.001f, m);
    // The first frame still sees the gain settle; the others are as clean as
    // live ones.
    const CarrierRxStats& e = v.back().rx;
    const double per_frame = static_cast<double>(cfg.air.frame.cells_per_frame) /
                             static_cast<double>(airModeInfo(cfg.tx_mode).C);
    const uint64_t bad = e.codewords - e.codewords_ok;
    std::snprintf(m, sizeof(m), "%llu frames held; %llu of %llu codewords did not decode (at most the first frame's %.1f)",
                  static_cast<unsigned long long>(e.frames_from_hold), static_cast<unsigned long long>(bad),
                  static_cast<unsigned long long>(e.codewords), std::ceil(per_frame));
    // Three frames give the counter, fewer when the receiver came in between
    // them, and the first of them that decodes confirms the lock.
    check(e.frames_from_hold >= 1 && e.acquisitions == 1 && e.codewords > 50 &&
              static_cast<double>(bad) <= std::ceil(per_frame), m);
}

// A carrier on an I/Q pair: -3 to 3 kHz around the tuned 0.
void iqSetup(AppState& st) {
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

// The ticks up to the first lock: how many say Acquiring, and the index of the
// first one after it (v.size() if there is none).
size_t firstLock(const std::vector<Tick>& v, std::vector<size_t>& acquiring) {
    for (size_t i = 0; i < v.size(); ++i) {
        if (v[i].rx.acquisitions > 0) return i;
        if (v[i].s.sync_state == SyncState::Acquiring) acquiring.push_back(i);
    }
    return v.size();
}

void testFrontEndIq(QCoreApplication& app) {
    std::printf("\n--- front-end-iq: the I/Q balance is held from the first sign of a frame stream ---\n");
    std::vector<Tick> v;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                iqSetup(st);
                                st.stream_configs[0].enabled = false;
                                ec.loopback_channel.snr_db = 30.0;
                            },
                            8.0, everyTick(v, 1.0, 7.9), {}, false);
    printNotices(r);
    std::vector<size_t> acq;
    const size_t lock = firstLock(v, acq);
    size_t held = 0, held_locked = 0, locked = 0, held_before = 0;
    for (const size_t i : acq) held += v[i].iq_held;
    for (size_t i = 0; i < v.size(); ++i) {
        if (i < lock && v[i].s.sync_state != SyncState::Acquiring) held_before += v[i].iq_held;
        if (i >= lock && v[i].s.sync_state >= SyncState::Locked) { ++locked; held_locked += v[i].iq_held; }
    }
    char m[300];
    std::snprintf(m, sizeof(m), "held in %zu of %zu ticks that say Acquiring", held, acq.size());
    check(lock < v.size() && acq.size() >= 10 && held == acq.size(), m);
    std::snprintf(m, sizeof(m), "held in %zu of %zu ticks after the lock, and in %zu before the attempt", held_locked, locked, held_before);
    check(locked > 50 && held_locked == locked && held_before == 0, m);
}

void testFrontEndTuner(QCoreApplication& app) {
    std::printf("\n--- front-end-tuner: the oscillator and the filter wait for the attempt to be decided ---\n");
    CarrierSpec spec;
    spec.segments.push_back({12000.0, 14400.0});
    spec.subcarrier_spacing_hz = 31.25;
    spec.cp_duration_s = 0.004;
    spec.cfo_acquisition_range_hz = 1000.0;
    const CarrierPlan p = derivePlan(48000, spec);
    check(p.ok, "the SSB plan with a 1 kHz range derives (" + p.refusal + ")");
    if (!p.ok) return;
    const double shift = 900.0;
    std::vector<Tick> v;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                st.modem.sample_rate = 48000;
                                st.device_rate_automatic = false;
                                gw::detail::applyPlanNumerology(st.ofdm, p.ofdm);
                                st.modem.center_freq = static_cast<float>(p.center_hz);
                                st.ofdm.target_bw_hz = st.modem.signal_bw;
                                st.plan1 = spec;
                                setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                                st.stream_configs[0].enabled = false;
                                ec.loopback_channel.snr_db = 30.0;
                                ec.loopback_channel.freq_shift_hz = shift;
                            },
                            12.0, everyTick(v, 1.0, 11.9), {}, false);
    printNotices(r);
    std::vector<size_t> acq;
    const size_t lock = firstLock(v, acq);
    size_t moved = 0;
    for (const size_t i : acq)
        moved += !(v[i].h.wide && v[i].h.handovers == 0 && v[i].h.nco_offset_hz == 0.0);
    char m[300];
    std::snprintf(m, sizeof(m), "%zu ticks say Acquiring; the oscillator or the filter had moved in %zu", acq.size(), moved);
    check(lock < v.size() && acq.size() >= 10 && moved == 0, m);
    if (v.empty()) return;
    const AudioEngine::RxHandoverInfo& h = v.back().h;
    std::snprintf(m, sizeof(m), "after the lock: %llu handover(s), oscillator %+.1f Hz of %+.1f, narrow filter %d",
                  static_cast<unsigned long long>(h.handovers), h.nco_offset_hz, shift, h.wide ? 0 : 1);
    check(h.handovers == 1 && !h.wide && std::fabs(h.nco_offset_hz - shift) < 50.0, m);
}

// `fft64`: a plan whose frames are long, so that the burst is about as much audio
// as a stream's ring holds (1 s). It locks on the preamble, which always leaves
// three frames held: from the pilots it can be two, by when the receiver came in.
void heldBurst(QCoreApplication& app, bool fft64) {
    std::printf("  %s:\n", fft64 ? "FFT 64 at 12 kHz" : "the default carrier");
    CarrierSpec spec;
    spec.segments.push_back({5000.0, 14000.0});
    spec.subcarrier_spacing_hz = 187.5;
    spec.cp_duration_s = 8.0 / 12000.0;
    const CarrierPlan plan64 = derivePlan(48000, spec);
    if (!plan64.ok) { check(false, "the plan is accepted: " + plan64.refusal); return; }
    const double T = fft64 ? 12.0 : 7.0;
    // The source's pitch goes up 100 Hz every half second, so the order of what
    // is played, and a piece that is missing, show in it.
    const std::string src = outDir() + "/engine_stream_steps.wav", rec = outDir() + "/engine_stream_heard.wav";
    constexpr size_t STEP = 24000;
    constexpr int STEPS = 24;
    const auto put = [](std::FILE* f, uint32_t x, int n) { for (int i = 0; i < n; ++i) std::fputc((x >> (8 * i)) & 0xFF, f); };
    if (std::FILE* f = std::fopen(src.c_str(), "wb")) {
        const uint32_t bytes = static_cast<uint32_t>(2 * STEP * STEPS);
        std::fwrite("RIFF", 1, 4, f); put(f, 36 + bytes, 4); std::fwrite("WAVEfmt ", 1, 8, f);
        put(f, 16, 4); put(f, 1, 2); put(f, 1, 2); put(f, 48000, 4); put(f, 96000, 4); put(f, 2, 2); put(f, 16, 2);
        std::fwrite("data", 1, 4, f); put(f, bytes, 4);
        double phase = 0.0;
        for (size_t i = 0; i < STEP * STEPS; ++i) {
            phase += 2.0 * 3.14159265358979 * (400.0 + 100.0 * static_cast<double>(i / STEP)) / 48000.0;
            put(f, static_cast<uint16_t>(static_cast<int16_t>(std::lround(9830.0 * std::sin(phase)))), 2);
        }
        std::fclose(f);
    }
    std::vector<Tick> v;
    CarrierLinkConfig cfg;
    TxFeedPlan plan;
    std::vector<Step> steps = everyTick(v, 1.0, T - 0.1);
    steps.insert(steps.begin(), Step{0.5, [&](AudioEngine& e, AppState&) {
                                         check(e.startStreamRecording(0, rec), "the decoded audio is recorded");
                                     }});
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                ec.test_preambles_only = fft64;
                                st.stream_configs[0].enabled = true;
                                st.stream_configs[0].source = StreamAudioSource::File;
                                std::snprintf(st.stream_configs[0].file_path, sizeof(st.stream_configs[0].file_path), "%s", src.c_str());
                                setModcod(st, Modulation::QAM16, FECRate::Rate_1_2);
                                if (!fft64) return;
                                st.modem.sample_rate = 48000;
                                detail::applyPlanNumerology(st.ofdm, plan64.ofdm);
                                st.modem.center_freq = static_cast<float>(plan64.center_hz);
                                st.ofdm.target_bw_hz = st.modem.signal_bw;
                                st.plan1 = spec;
                            },
                            T, steps, [&](AudioEngine& e) {
                                cfg  = e.linkConfigSnapshot(0);
                                plan = e.txFeedPlanSnapshot(0);
                                e.stopStreamRecording(0);
                            }, false);
    printNotices(r);
    size_t k = 0;
    while (k < v.size() && v[k].rx.frames_from_hold == 0) ++k;
    // All of them are decoded a few ticks after the lock.
    size_t j = k;
    while (j + 1 < v.size() && v[j + 1].rx.frames_from_hold > v[j].rx.frames_from_hold) ++j;
    j = std::min(j + 3, v.size() - 1);
    if (k == 0 || k >= v.size()) { check(false, "a lock with held frames"); return; }
    char m[320];
    const double held_s = static_cast<double>(v[j].rx.frames_from_hold) * frameSeconds(cfg);
    const double burst_s = static_cast<double>(v[j].p.received) * 0.02;
    const double link_s = pipelineSeconds(cfg, plan);
    std::snprintf(m, sizeof(m), "%llu frames held, %.2f s: %.2f s of audio came out within %.2f s of the lock (the link itself keeps up to %.2f s)",
                  static_cast<unsigned long long>(v[j].rx.frames_from_hold), held_s, burst_s, v[j].t - v[k].t, link_s);
    check(v[j].rx.frames_from_hold >= 2 && burst_s > held_s - link_s && burst_s > (fft64 ? 0.9 : 0.5), m);
    std::snprintf(m, sizeof(m), "%.2f s of it wait for the monitor, %llu samples dropped",
                  static_cast<double>(v[j].backlog) / 48000.0, static_cast<unsigned long long>(v[j].dropped));
    check(v[j].dropped == 0 && static_cast<double>(v[j].backlog) / 48000.0 > burst_s - 0.1, m);
    std::snprintf(m, sizeof(m), "no frame counts as bad: %llu good, %llu bad, %llu of %llu codewords decoded",
                  static_cast<unsigned long long>(v.back().s.frames_ok), static_cast<unsigned long long>(v.back().s.frames_bad),
                  static_cast<unsigned long long>(v.back().rx.codewords_ok), static_cast<unsigned long long>(v.back().rx.codewords));
    check(v.back().s.frames_bad == 0 && v.back().s.frames_ok > 10 && v.back().rx.codewords_ok == v.back().rx.codewords, m);
    std::snprintf(m, sizeof(m), "the packets sent and not received are on their way: %lld, %.2f s (at most %.2f s)",
                  static_cast<long long>(v.back().p.sent - v.back().p.received),
                  0.02 * static_cast<double>(v.back().p.sent - v.back().p.received), link_s);
    check(v.back().p.received <= v.back().p.sent &&
              0.02 * static_cast<double>(v.back().p.sent - v.back().p.received) <= link_s, m);

    double first_ms = 0.0;
    for (size_t i = 0; i < v.size() && first_ms == 0.0; ++i) first_ms = static_cast<double>(v[i].s.rt_latency_ms);
    const double last_ms = static_cast<double>(v.back().s.rt_latency_ms);
    std::snprintf(m, sizeof(m), "the latency shown starts at %.0f ms and ends at %.0f ms: the wait for the lock is not in it", first_ms, last_ms);
    // The wait would be on top. The first reading may well lie lower: it is that of
    // one frame's packets, the last one a mean over many.
    check(first_ms > 0.0 && first_ms <= 1.35 * last_ms, m);

    // What was heard: the pitch in 50 ms pieces, from the zero crossings, in
    // steps of the source.
    std::vector<double> pitch;
    if (std::FILE* f = std::fopen(rec.c_str(), "rb")) {
        std::fseek(f, 44, SEEK_SET);
        std::vector<int16_t> x(2400);
        while (std::fread(x.data(), 2, x.size(), f) == x.size()) {
            size_t z = 0;
            for (size_t i = 1; i < x.size(); ++i) z += (x[i] >= 0) != (x[i - 1] >= 0);
            pitch.push_back((static_cast<double>(z) / 0.1 - 400.0) / 100.0);
        }
        std::fclose(f);
    }
    std::remove(src.c_str());
    std::remove(rec.c_str());
    size_t back = 0, skips = 0, longest = 0, run = 0;
    int last = -1;
    for (size_t i = 2; i < pitch.size(); ++i) {   // the codec settles
        const int n = static_cast<int>(std::lround(pitch[i]));
        if (std::fabs(pitch[i] - n) > 0.25) continue;   // a piece with a step in it
        if (last >= 0 && n < last) ++back;
        if (last >= 0 && n > last + 1) ++skips;
        run = n == last ? run + 1 : 1;
        longest = std::max(longest, run);
        last = n;
    }
    const double audio_s = 0.05 * static_cast<double>(pitch.size());
    std::snprintf(m, sizeof(m), "the audio heard, %.2f s: %zu steps back, %zu steps missing, none longer than %.2f s (0.5 s each), up to step %d",
                  audio_s, back, skips, 0.05 * longest, last);
    if (back + skips > 0) {
        std::printf("    pitch, in steps:");
        for (const double q : pitch) std::printf(" %.1f", q);
        std::printf("\n");
    }
    check(pitch.size() > 60 && back == 0 && skips == 0 && longest <= 11 && last >= 9, m);
    std::snprintf(m, sizeof(m), "%.2f s of audio for %.2f s of packets: nothing was filled in", audio_s, 0.02 * static_cast<double>(v.back().p.received));
    check(std::fabs(audio_s - 0.02 * static_cast<double>(v.back().p.received)) < 0.2, m);
}

void testHeldBurst(QCoreApplication& app) {
    std::printf("\n--- held-burst: the frames held while Acquiring ---\n");
    heldBurst(app, false);
    heldBurst(app, true);
}

void testLatency(QCoreApplication& app) {
    std::printf("\n--- latency: push to packet out ---\n");
    struct Case { Modulation m; FECRate r; uint16_t opus_ms; };
    for (const Case& c : {Case{Modulation::QPSK, FECRate::Rate_1_2, 20}, Case{Modulation::QAM16, FECRate::Rate_1_2, 10},
                          Case{Modulation::QAM256, FECRate::Rate_2_3, 20}}) {
        CarrierLinkConfig cfg;
        double inside = 0.0, shown = 0.0;
        size_t n = 0;
        Counts end;
        std::vector<Step> steps;
        for (int i = 0; i < 700; ++i)
            steps.push_back({10.0 + 0.03 * i, [&](AudioEngine& e, AppState& st) {
                                 const AudioEngine::StreamPacketCounts p = e.streamPacketCounts(0, 0);
                                 inside += static_cast<double>(p.sent - p.received);
                                 shown  += static_cast<double>(snapshot(st).stats.rt_latency_ms);
                                 ++n;
                             }});
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig&) {
                                    st.stream_configs[0].enabled = true;
                                    st.stream_configs[0].frame_ms = c.opus_ms;
                                    setModcod(st, c.m, c.r);
                                    toneStreams(st);
                                },
                                31.0, steps, [&](AudioEngine& e) {
                                    cfg = e.linkConfigSnapshot(0);
                                    end = countsOf(e, 0, 0);
                                });
        // The packets on their way, over the packets a second: the mean time
        // each of them takes, whatever the engine says about it. A packet lost
        // at the lock would count for good.
        const double pps = 1000.0 / c.opus_ms;
        const double truth = 1000.0 * inside / static_cast<double>(n) / pps;
        const double said = shown / static_cast<double>(n);
        const AirInterleaver il = airInterleaver(cfg.air.plan, airModeInfo(cfg.tx_mode), AirFraming::Broadcast);
        char m[300];
        std::snprintf(m, sizeof(m), "mode %u: %.0f ms shown, %.0f ms true (the interleaver %.0f ms, a frame %.0f ms)", cfg.tx_mode,
                      said, truth, 1000.0 * airCellsToSeconds(cfg.air.plan, il.delay_cells), 1000.0 * frameSeconds(cfg));
        // A frame reaches the loopback whole, so up to one frame less.
        check(truth > 1000.0 * (airCellsToSeconds(cfg.air.plan, il.delay_cells) - frameSeconds(cfg)) && std::fabs(said - truth) <= 0.1 * truth, m);
    }
}

void testFarEnd(QCoreApplication& app) {
    std::printf("\n--- far-end: another end's preamble ---\n");
    const std::string tap = outDir() + "/engine_stream_far_tap.f32", in = outDir() + "/engine_stream_far_in.f32";
    const char* const kLong = "long preamble symbols";
    CarrierLinkConfig far_cfg;
    uint8_t K = 0;
    const auto setup = [](AppState& st, AudioEngineConfig& ec) {
        ec.loopback_real_if = true;
        setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
    };
    (void)runEngine(app, setup, 0.1, {}, [&](AudioEngine& e) { K = e.linkConfigSnapshot(0).air.preamble_long_syms; });
    // A lock begun on the pilots looks at the far preambles from the next start of
    // a superframe on, up to 15 s away, and decides over about ten of them, one a
    // second. Where in its superframe the far end starts is up to the clock.
    const Run far = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                  setup(st, ec);
                                  st.frame.profile_long_syms = static_cast<uint8_t>(K + 2);
                                  st.frame.preambles = AirPreambles::Cadence;   // the report takes two preambles and more
                                  ec.tx_passband_tap_path = tap;
                              },
                              30.0, {}, [&](AudioEngine& e) { far_cfg = e.linkConfigSnapshot(0); });
    printNotices(far);
    std::vector<float> x;
    if (std::FILE* f = std::fopen(tap.c_str(), "rb")) {
        std::fseek(f, 0, SEEK_END);
        x.resize(static_cast<size_t>(std::ftell(f)) / 4);
        std::fseek(f, 0, SEEK_SET);
        x.resize(std::fread(x.data(), 4, x.size(), f));
        std::fclose(f);
    }
    check(far_cfg.air.preamble_long_syms == K + 2 && x.size() > 400000, "the far end sends 2 long symbols more");
    if (x.size() <= 400000) return;
    size_t start = 0;
    while (start < x.size() && std::fabs(x[start]) < 1e-4f) ++start;
    const double one_s = (carrierPreambleSamples(far_cfg) + 1.3 * carrierFrameSamples(far_cfg)) / fsOf(far_cfg);

    const auto listen = [&](const std::vector<float>& y, double noise, uint32_t seed, uint64_t& events) {
        std::mt19937 g(seed);
        std::normal_distribution<float> d(0.f, static_cast<float>(noise));
        std::vector<float> z(y);
        z.insert(z.begin(), 9600 + 131 * seed, 0.f);
        z.insert(z.end(), 4 * 48000, 0.f);
        for (float& q : z) q += d(g);
        if (std::FILE* f = std::fopen(in.c_str(), "wb")) {
            std::fwrite(z.data(), 4, z.size(), f);
            std::fclose(f);
        }
        return runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                             setup(st, ec);
                             ec.rx_passband_source_path = in;
                         },
                         static_cast<double>(z.size()) / 48000.0, {},
                         [&](AudioEngine& e) { events = e.carrierRxStatsSnapshot(0).far_long_events; }, false);
    };
    size_t said = 0;
    uint64_t most = 0;
    const std::vector<float> one(x.begin() + static_cast<ptrdiff_t>(start),
                                 x.begin() + static_cast<ptrdiff_t>(start + static_cast<size_t>(one_s * 48000.0)));
    for (uint32_t seed = 1; seed <= 3; ++seed) {
        uint64_t events = 0;
        const Run r = listen(one, 0.003, seed, events);
        most = std::max(most, events);
        said += countNotices(r, kLong);
    }
    char m[300];
    std::snprintf(m, sizeof(m), "one preamble, 3 times: the receiver reported it up to %llu times, and the engine said so %zu times",
                  static_cast<unsigned long long>(most), said);
    check(most == 0 && said == 0, m);
    uint64_t events = 0;
    const Run r = listen(x, 0.003, 1, events);
    printNotices(r);
    std::snprintf(m, sizeof(m), "a stream of them, %llu counted: said %zu time(s)", static_cast<unsigned long long>(events), countNotices(r, kLong));
    check(countNotices(r, kLong) == 1, m);
    std::remove(tap.c_str());
    std::remove(in.c_str());
}

// ---- The receive status line -----------------------------------------------

struct LineSample {
    double     t = 0.0;
    ModemStats s;
};

// Carrier 1's published line and figures every 0.1 s from 0.1 s to `until`.
void sampleLine(std::vector<Step>& steps, std::vector<LineSample>& out, double until) {
    for (int i = 1; 0.1 * i < until; ++i)
        steps.push_back({0.1 * i, [&out, i](AudioEngine&, AppState& st) {
                             std::lock_guard<std::mutex> lk(st.mtx);
                             out.push_back({0.1 * i, st.stats});
                         }});
}

// The lines in the order shown, each once, with the time it came up.
std::vector<std::pair<std::string, double>> linesOf(const std::vector<LineSample>& v) {
    std::vector<std::pair<std::string, double>> out;
    for (const LineSample& p : v) {
        const std::string text = rxStatusText(p.s);
        if (out.empty() || out.back().first != text) out.push_back({text, p.t});
    }
    return out;
}

void printLines(const std::vector<std::pair<std::string, double>>& lines) {
    for (const auto& l : lines) std::printf("    %6.1f s  %s\n", l.second, l.first.c_str());
}

size_t lineAt(const std::vector<std::pair<std::string, double>>& lines, const std::string& text) {
    for (size_t i = 0; i < lines.size(); ++i)
        if (lines[i].first == text) return i;
    return lines.size();
}

// A figure with no lock, or none with one. The EVM may be missing for a while
// after a lock (no codeword yet); it is never there without one.
size_t wrongFigures(const std::vector<LineSample>& v) {
    size_t wrong = 0;
    for (const LineSample& p : v) {
        const bool lock = p.s.rx_status == RxStatus::Receiving || p.s.rx_status == RxStatus::TooWeak;
        const bool any  = std::isfinite(p.s.snr_db) || std::isfinite(p.s.cfo_total_hz) ||
                          std::isfinite(p.s.clock_ppm) || std::isfinite(p.s.evm_percent);
        const bool all  = std::isfinite(p.s.snr_db) && std::isfinite(p.s.cfo_total_hz) &&
                          std::isfinite(p.s.clock_ppm);
        if (!(lock ? !all : any)) continue;
        ++wrong;
        std::printf("    %6.1f s  %s, wrong: SNR %.1f dB, offset %.2f Hz, clock %.1f ppm, EVM %.1f %%\n", p.t, rxStatusText(p.s).c_str(),
                    static_cast<double>(p.s.snr_db), static_cast<double>(p.s.cfo_total_hz), static_cast<double>(p.s.clock_ppm), static_cast<double>(p.s.evm_percent));
    }
    return wrong;
}

const char* const kSearching = "Searching...";
const char* const kAcquiring = "Signal found, acquiring...";
const char* const kTooWeak   = "Signal found, too weak";

void testStatusText(QCoreApplication& app) {
    std::printf("\n--- status-text: the line and the readouts ---\n");
    char m[360];
    const auto setup = [](AppState& st, AudioEngineConfig& ec) {
        ec.loopback_real_if = true;
        ec.loopback_channel.snr_db = 30.0;
        st.stream_configs[0].enabled = true;
        setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
        toneStreams(st);
    };
    // A good signal, then another mode, then nothing but the noise.
    {
        std::vector<LineSample> v;
        std::vector<Step> steps;
        sampleLine(steps, v, 50.0);
        steps.push_back({12.05, [](AudioEngine& e, AppState&) {
                             e.setTxModcodOverride(Modulation::QAM16, FECRate::Rate_3_4);
                         }});
        steps.push_back({30.05, [](AudioEngine&, AppState& st) {
                             std::lock_guard<std::mutex> lk(st.mtx);
                             st.tx_enabled = false;
                         }});
        std::stable_sort(steps.begin(), steps.end(),
                         [](const Step& a, const Step& b) { return a.seconds < b.seconds; });
        // The complex loopback: the real one brings no samples while the
        // transmitter is off.
        (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                            setup(st, ec);
                            ec.loopback_real_if = false;
                            ec.loopback_snr = 30.f;
                        },
                        50.0, steps);
        const auto lines = linesOf(v);
        printLines(lines);
        const size_t acq = lineAt(lines, kAcquiring), first = lineAt(lines, "QPSK 1/2"),
                     second = lineAt(lines, "16-QAM 3/4");
        check(!lines.empty() && lines[0].first == kSearching && acq < first && first < second && second < lines.size(),
              "a signal is searched for, acquired, and named by its mode, and a new mode by its own");
        std::snprintf(m, sizeof(m), "the mode's name is only a mode sent: %zu line(s) of another kind",
                      static_cast<size_t>(std::count_if(lines.begin(), lines.end(), [](const auto& l) {
                          return l.first != kSearching && l.first != kAcquiring && l.first != "QPSK 1/2" &&
                                 l.first != "16-QAM 3/4";
                      })));
        check(std::all_of(lines.begin(), lines.end(), [](const auto& l) {
                  return l.first == kSearching || l.first == kAcquiring || l.first == "QPSK 1/2" ||
                         l.first == "16-QAM 3/4";
              }), m);
        check(!lines.empty() && lines.back().first == kSearching && lines.back().second > 30.0 &&
                  lines.back().second < 40.0,
              "with the signal gone the line is back at Searching... within 10 s");
        std::snprintf(m, sizeof(m), "figures with a lock and none without: %zu of %zu samples are wrong",
                      wrongFigures(v), v.size());
        check(wrongFigures(v) == 0, m);
        check(std::any_of(v.begin(), v.end(), [](const LineSample& p) { return std::isfinite(p.s.evm_percent); }),
              "an EVM is shown once a codeword has decoded");
    }
    // The same signal 6 dB under the mode's loss point. The channel's SNR is over
    // half the device rate, the loss point over the occupied band.
    {
        CarrierLinkConfig cfg;
        (void)runEngine(app, setup, 0.1, {}, [&](AudioEngine& e) { cfg = e.linkConfigSnapshot(0); });
        const SubcarrierAllocation a = computeAllocation(cfg.ofdm);
        const double band = static_cast<double>(a.dataCount() + a.pilotCount()) * cfg.ofdm.sample_rate /
                            static_cast<double>(cfg.ofdm.fft_size);
        const double loss = linkModeLossPointDb(cfg.tx_mode);
        const double snr  = loss - 6.0 - 10.0 * std::log10(24000.0 / band);
        std::printf("  mode %u: loss point %.1f dB, sent at %.1f dB in the band\n", cfg.tx_mode, loss, loss - 6.0);
        std::vector<LineSample> v;
        std::vector<Step> steps;
        sampleLine(steps, v, 90.0);
        CarrierRxStats rx;
        (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                            setup(st, ec);
                            ec.loopback_channel.snr_db = snr;
                        },
                        90.0, steps, [&](AudioEngine& e) { rx = e.carrierRxStatsSnapshot(0); });
        const auto lines = linesOf(v);
        printLines(lines);
        std::printf("    %llu locks, %llu lost, %llu of %llu codewords decoded\n",
                    static_cast<unsigned long long>(rx.acquisitions), static_cast<unsigned long long>(rx.locks_lost),
                    static_cast<unsigned long long>(rx.codewords_ok), static_cast<unsigned long long>(rx.codewords));
        check(lineAt(lines, kTooWeak) < lines.size() && !v.empty() && rxStatusText(v.back().s) == kTooWeak,
              "a signal too weak to decode is said to be, and still is at the end");
        check(wrongFigures(v) == 0, "with it, the figures of the lock");
    }
    // Two carriers: a line each.
    {
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) { twoCarrierSetup(st); }, 20.0, {});
        const ModemStats one = r.end.stats, two = r.end.status.carrier2.stats;
        check(rxStatusText(one) == "64-QAM 3/4" && rxStatusText(two) == "256-QAM 2/3",
              "two carriers: '" + rxStatusText(one) + "' and '" + rxStatusText(two) + "'");
    }
    // After a stop there is no tick: the last one's line and figures go.
    {
        AppState st;
        for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
        AudioEngineConfig ec;
        ec.tone_amplitude = 0.f;
        useFullCadence(st);
        setup(st, ec);
        st.tx_enabled = true;
        DataBridge bridge(st);
        ModemStats before;
        {
            AudioEngine eng(st, bridge);
            eng.setEngineConfig(ec);
            if (startSimulated(eng)) driveSim(eng, 8.0, {});
            before = snapshot(st).stats;
            eng.shutdown();
        }
        QCoreApplication::processEvents();
        const ModemStats after = snapshot(st).stats;
        check(before.rx_status == RxStatus::Receiving && std::isfinite(before.snr_db),
              "before the stop the signal was received");
        check(after.rx_status == RxStatus::Searching && std::isnan(after.snr_db) && std::isnan(after.evm_percent) &&
                  std::isnan(after.cfo_total_hz) && std::isnan(after.clock_ppm) && after.frames_rx == before.frames_rx,
              "after it: Searching..., no figure, and the counts as they were");
    }
}

// Carrier 1's frames last 1 s: the receiver finds the new mode under its
// standing lock and moves the lock, while the frames before that have failed.
// Where the new frames begin decides: when their preamble is seen first among
// the frames just cut, the receiver locks again from there. The status line has
// to be right either way.
void testStatusMove(QCoreApplication& app) {
    std::printf("\n--- status-move: a new mode under a standing lock ---\n");
    struct Look { double t; uint64_t moves; ModemStats s; };
    std::vector<Look> looks;
    std::vector<Step> steps;
    for (int i = 1; i < 450; ++i)
        steps.push_back({0.1 * i, [&looks, i](AudioEngine& e, AppState& st) {
                             looks.push_back({0.1 * i, e.carrierRxStatsSnapshot(0).lock_moves, snapshot(st).stats});
                             if (i == 60) e.setTxModcodOverride(Modulation::QAM16, FECRate::Rate_1_2);
                         }});
    CarrierRxStats rx;
    (void)runEngine(app, [](AppState& st, AudioEngineConfig&) {
                        twoCarrierSetup(st);
                        for (OFDMParams* o : {&st.ofdm, &st.carrier2.ofdm}) {
                            o->pilot_spacing = 4;
                            o->fft_size = 512;
                        }
                        setModcod(st, Modulation::QAM16, FECRate::Rate_3_4);
                    },
                    45.0, steps, [&](AudioEngine& e) { rx = e.carrierRxStatsSnapshot(0); });
    for (size_t i = 1; i < looks.size(); ++i)
        if (looks[i].s.sync_state != looks[i - 1].s.sync_state || looks[i].moves != looks[i - 1].moves ||
            rxStatusText(looks[i].s) != rxStatusText(looks[i - 1].s))
            std::printf("    %6.1f s  %s, %s, moved %llu, frames good %llu bad %llu\n", looks[i].t,
                        rxStatusText(looks[i].s).c_str(), syncStateName(looks[i].s.sync_state),
                        static_cast<unsigned long long>(looks[i].moves),
                        static_cast<unsigned long long>(looks[i].s.frames_ok),
                        static_cast<unsigned long long>(looks[i].s.frames_bad));
    double moved = -1.0;
    size_t not_locked = 0, other_line = 0, after = 0;
    uint64_t bad_before = 0;
    for (const Look& l : looks) {
        if (l.moves == 0) { bad_before = l.s.frames_bad; continue; }
        if (moved < 0.0) moved = l.t;
        ++after;
        if (l.s.sync_state != SyncState::Locked && l.s.sync_state != SyncState::Tracking) ++not_locked;
        if (rxStatusText(l.s) != "16-QAM 1/2") ++other_line;
    }
    char m[360];
    if (rx.lock_moves == 0) {
        double back = -1.0;
        size_t wrong = 0;
        for (const Look& l : looks) {
            const bool right = l.t > 6.0 && rxStatusText(l.s) == "16-QAM 1/2" &&
                               (l.s.sync_state == SyncState::Locked || l.s.sync_state == SyncState::Tracking);
            if (right && back < 0.0) back = l.t;
            if (!right && back >= 0.0) ++wrong;
        }
        std::snprintf(m, sizeof(m), "%llu locks, %llu of them on a preamble in the frames just cut; locked with the new mode shown %.1f s after the change, "
                                    "%zu samples otherwise after that", static_cast<unsigned long long>(rx.acquisitions),
                      static_cast<unsigned long long>(rx.lookback_relocks), back - 6.0, wrong);
        check(rx.acquisitions == 2 && rx.lookback_relocks == 1 && back > 6.0 && back < 14.0 && wrong == 0, m);
        return;
    }
    std::snprintf(m, sizeof(m), "%llu lock, moved %llu time(s), %.1f s after the change; %llu frames had failed before it",
                  static_cast<unsigned long long>(rx.acquisitions), static_cast<unsigned long long>(rx.lock_moves),
                  moved - 6.0, static_cast<unsigned long long>(bad_before));
    check(rx.acquisitions == 1 && rx.lock_moves == 1 && bad_before > 0, m);
    std::snprintf(m, sizeof(m), "after it: %zu of %zu samples not locked, %zu with another line than the mode", not_locked,
                  after, other_line);
    check(after > 50 && not_locked == 0 && other_line == 0, m);
}

// A passband file of `seconds` of white noise at 48 kHz.
bool writeNoise(const std::string& path, double seconds, double rms) {
    std::mt19937 g(5);
    std::normal_distribution<float> d(0.f, static_cast<float>(rms));
    std::vector<float> z(static_cast<size_t>(seconds * 48000.0));
    for (float& q : z) q = d(g);
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    std::fwrite(z.data(), 4, z.size(), f);
    std::fclose(f);
    return true;
}

void testStatusNoise(QCoreApplication& app) {
    std::printf("\n--- status-noise: 60 s of noise ---\n");
    const std::string in = outDir() + "/engine_stream_status_noise.f32";
    check(writeNoise(in, 61.0, 0.05), "the noise file is written");
    std::vector<LineSample> v;
    std::vector<Step> steps;
    sampleLine(steps, v, 60.0);
    CarrierRxStats rx;
    (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                        ec.rx_passband_source_path = in;
                        setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                    },
                    60.0, steps, [&](AudioEngine& e) { rx = e.carrierRxStatsSnapshot(0); }, false);
    const auto lines = linesOf(v);
    printLines(lines);
    char m[240];
    std::snprintf(m, sizeof(m), "%.1f s of samples, %llu attempts: only Searching...",
                  static_cast<double>(rx.samples_in) / 48000.0, static_cast<unsigned long long>(rx.acq_attempts));
    check(v.size() >= 590 && lines.size() == 1 && lines[0].first == kSearching && rx.samples_in > 0, m);
    check(wrongFigures(v) == 0, "and no figure");
    std::remove(in.c_str());
}

// The passband of a QPSK 1/2 transmission of `seconds`, as the engine sends it.
std::vector<float> stationPassband(QCoreApplication& app, double seconds) {
    const std::string tap = outDir() + "/engine_stream_status_tap.f32";
    (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                        ec.tx_passband_tap_path = tap;
                        setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                    },
                    seconds, {});
    std::vector<float> x;
    if (std::FILE* f = std::fopen(tap.c_str(), "rb")) {
        std::fseek(f, 0, SEEK_END);
        x.resize(static_cast<size_t>(std::ftell(f)) / 4);
        std::fseek(f, 0, SEEK_SET);
        x.resize(std::fread(x.data(), 4, x.size(), f));
        std::fclose(f);
    }
    std::remove(tap.c_str());
    return x;
}

bool writeFloats(const std::string& path, const std::vector<float>& x) {
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    std::fwrite(x.data(), 4, x.size(), f);
    std::fclose(f);
    return true;
}

// The signal comes from a file, so it goes on while the radio's device (miniaudio's
// null one) is stopped: only the engine's own action can take the lock away.
void testStatusDevice(QCoreApplication& app) {
    std::printf("\n--- status-device: the radio's device stops ---\n");
    const std::string in = outDir() + "/engine_stream_status_dev.f32";
    check(writeFloats(in, stationPassband(app, 20.0)), "the station's file is written");
    ModemStats before, after;
    CarrierRxStats a, b;
    int state = 0;
    std::vector<Step> steps;
    steps.push_back({8.0, [&](AudioEngine& e, AppState& st) {
                         before = snapshot(st).stats;
                         a = e.carrierRxStatsSnapshot(0);
                         e.stopRadioForTest();
                     }});
    steps.push_back({8.01, [&](AudioEngine& e, AppState& st) {
                         const Snapshot s = snapshot(st);
                         after = s.stats;
                         state = s.status.radio_audio_state;
                         b = e.carrierRxStatsSnapshot(0);
                     }});
    (void)runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                        st.device_rate_automatic = false;
                        st.modem.sample_rate = 48000;
                        ec.use_hw_audio = true;
                        ec.test_null_device = true;
                        ec.rx_passband_source_path = in;
                        setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                    },
                    8.02, steps, nullptr, false);
    check(before.rx_status == RxStatus::Receiving && std::isfinite(before.snr_db), "the station is received");
    char m[240];
    std::snprintf(m, sizeof(m), "the tick after the stop: radio state %d, locks lost %llu then %llu, '%s'", state,
                  static_cast<unsigned long long>(a.locks_lost), static_cast<unsigned long long>(b.locks_lost),
                  rxStatusText(after).c_str());
    check(state == 2 && b.locks_lost == a.locks_lost + 1, m);
    check(after.rx_status == RxStatus::Searching && std::isnan(after.snr_db) && std::isnan(after.evm_percent) &&
              std::isnan(after.cfo_total_hz), "Searching... and no figure");
    std::remove(in.c_str());

    // The meters, the clip lamp, and the level alarms of a station that sends
    // and listens, after its radio's device stops, and after Stop.
    struct Meters { LevelMeter tx, rx; AlarmStatus alarms; };
    const auto read = [](AppState& st) {
        std::lock_guard<std::mutex> lk(st.mtx);
        st.updateAlarms();
        return Meters{st.tx_meter, st.rx_meter, st.alarm_status};
    };
    const auto atRest = [](const Meters& v) {
        const LevelMeter rest;
        return !v.tx.live && !v.rx.live && v.tx.rms_db == rest.rms_db && v.tx.peak_db == rest.peak_db &&
               v.rx.rms_db == rest.rms_db && v.rx.peak_db == rest.peak_db && !v.tx.clipping && !v.rx.clipping &&
               !v.alarms.level_low && !v.alarms.level_high && !v.alarms.audio_clipped;
    };
    for (const bool lost : {true, false}) {
        Meters on, off;
        std::vector<Step> run;
        run.push_back({3.0, [&](AudioEngine& e, AppState& st) {
                           // The device keeps real time and the ticks do not wait for it: on a
                           // busy machine they are done before it brought its first samples.
                           on = read(st);
                           int waits = 0;
                           for (; waits < 1000 && !(on.tx.live && on.rx.live); ++waits) {
                               std::this_thread::sleep_for(std::chrono::milliseconds(10));
                               if (!e.runSimulatedTicks(1)) break;
                               on = read(st);
                           }
                           if (waits > 0) std::printf("  the meters read after %d more ticks\n", waits);
                           if (lost) e.stopRadioForTest();
                       }});
        if (lost) run.push_back({3.04, [&](AudioEngine&, AppState& st) { off = read(st); }});
        (void)runEngine(app, [](AppState& st, AudioEngineConfig& ec) {
                            st.device_rate_automatic = false;
                            st.modem.sample_rate = 48000;
                            ec.use_hw_audio = true;
                            ec.test_null_device = true;
                        },
                        3.06, run, nullptr, true,
                        [&](AppState& st) { if (!lost) off = read(st); });
        // The null device's input is silent: under the low level while it runs.
        std::snprintf(m, sizeof(m), "while the device runs both meters read (sent %d, received %d), and the silent "
                                    "input is low (%.1f dBFS)", on.tx.live, on.rx.live, static_cast<double>(on.rx.rms_db));
        check(on.tx.live && on.rx.live && on.alarms.level_low, m);
        check(atRest(off), lost ? "the device lost: meters and level alarms at rest"
                                : "after Stop: meters and level alarms at rest");
    }
}

void testStatusRestart(QCoreApplication& app) {
    std::printf("\n--- status-restart: the receiver's own resets are said ---\n");
    const QString both = AudioEngine::receiverRestartNotice(2, 1, 3);
    check(both.startsWith("Carrier 2: ") && both.contains("not a valid number") && both.contains("(1 time)") &&
              both.contains("without cutting a frame") && both.contains("(3 times)") &&
              AudioEngine::receiverRestartNotice(1, 0, 0).isEmpty() &&
              !AudioEngine::receiverRestartNotice(1, 0, 1).contains("valid number"),
          "one sentence for the resets and one for the stalls: " + both.toStdString());
    const std::string in = outDir() + "/engine_stream_status_nan.f32";
    std::vector<float> x = stationPassband(app, 14.0);
    check(x.size() > 500000, "the station sends");
    if (x.size() <= 500000) return;
    x[8 * 48000] = std::numeric_limits<float>::quiet_NaN();
    check(writeFloats(in, x), "the file with one sample that is no number is written");
    CarrierRxStats rx;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
                                ec.rx_passband_source_path = in;
                                ec.test_rx_unscreened = true;
                                setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                            },
                            12.0, {}, [&](AudioEngine& e) { rx = e.carrierRxStatsSnapshot(0); }, false);
    printNotices(r);
    char m[200];
    std::snprintf(m, sizeof(m), "%llu reset(s): said %zu time(s)", static_cast<unsigned long long>(rx.state_resets),
                  countNotices(r, "not a valid number, so they were reset"));
    check(rx.state_resets > 0 && countNotices(r, "not a valid number, so they were reset") == 1, m);
    std::remove(in.c_str());
}

}  // namespace

int main(int argc, char** argv) {
    // The bounds here count a preamble every P_pre frames.
    g_full_cadence = true;
    const Program program = {
        {
            {"feed-plan", testFeedPlan},
            {"start-audio", testStartAudio},
            {"pause-resume", testPauseResume},
            {"robust-fft64", testRobustFft64},
            {"own-codec", testOwnCodec},
            {"two-carriers", testTwoCarriers},
            {"mode-change", testModeChange},
            {"preambles-change", testPreamblesChange},
            {"front-end", testFrontEnd},
            {"front-end-iq", testFrontEndIq},
            {"front-end-tuner", testFrontEndTuner},
            {"held-burst", testHeldBurst},
            {"latency", testLatency},
            {"far-end", testFarEnd},
            {"status-text", testStatusText},
            {"status-move", testStatusMove},
            {"status-noise", testStatusNoise},
            {"status-device", testStatusDevice},
            {"status-restart", testStatusRestart},
        },
        {}};
    return runProgram(program, argc, argv);
}
