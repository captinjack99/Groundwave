/**
 * @file engine_test_planner.cpp
 * @brief Case 17: what the planner is given and what the engine does with it.
 */

#include "engine_test_common.hpp"

// 17. The planner's inputs and the engine's use of them: the preamble floor
// mode, the neighbor rejection from the highest mode, a mode a close neighbor refuses.


std::vector<int> everyUnrepeatedLinkMode() {
    std::vector<int> m;
    for (int i = 0; i < static_cast<int>(kLinkModeCapacity); ++i) {
        const LinkMode* lm = linkMode(static_cast<uint8_t>(i));
        if (lm && lm->repeat == 1) m.push_back(i);
    }
    return m;
}

/// Time in which the notice on another end's preamble length must have come: the
/// receiver needs at least 10 of its preambles, and here it has 16.
double farNoticeSeconds(const CarrierLinkConfig& c) {
    const double samples = static_cast<double>(c.air.preamble_every_frames) * static_cast<double>(carrierFrameSamples(c)) +
                           static_cast<double>(carrierPreambleSamples(c));
    return 16.0 * samples / c.ofdm.sample_rate + 1.0;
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

// The first gap (multiples of one spacing) at which carrier 1 at QPSK 1/2 is
// accepted next to a QPSK 1/2 carrier 2 and carrier 1 at the densest mode is
// refused. The planner decides. The search starts at 32 spacings: the gap found
// is 37.
bool findCloseNeighborGap(double& gap, int& top_mode) {
    const int top = highestRequiredMode(everyUnrepeatedLinkMode());
    const int qpsk = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    for (double g = 32 * 93.75; g <= 12000.0; g += 93.75) {
        CarrierSpec a = realBand(5000.0, 10000.0), b = realBand(10000.0 + g, 15000.0 + g);
        a.modes = {qpsk};
        b.modes = {qpsk};
        std::vector<CarrierPlan> plans = {withReceiverPullIn(derivePlan(48000, a)), withReceiverPullIn(derivePlan(48000, b))};
        if (!plans[0].ok || !plans[1].ok) continue;
        if (!validateCarriersCapped(plans).empty()) continue;
        a.modes = {top};
        std::vector<CarrierPlan> dense = {withReceiverPullIn(derivePlan(48000, a)), withReceiverPullIn(derivePlan(48000, b))};
        if (dense[0].ok && dense[1].ok && validateCarriersCapped(dense).empty()) continue;
        gap = g;
        top_mode = top;
        return true;
    }
    return false;
}

// The narrow real-IF carrier of the cases below: 4 kHz at 93.75 Hz spacing, 33
// data carriers. At 3 kHz the plan maker's pilot spacing leaves 6 pilots, which
// the stream air interface refuses.
constexpr double kNarrowBandHz = 4000.0;
// Its frames last 1.12 to 1.19 s, so 16 s of sending puts about 14 in a tap.

// K as the link builder derives it for a carrier that declares `modes`.
unsigned builtPreambleSyms(const OFDMParams& ofdm, const std::vector<uint8_t>& modes) {
    try {
        CarrierModes m;
        m.declared = modes;
        return makeCarrierLinkConfig(ofdm, m).air.preamble_long_syms;
    } catch (const std::exception& e) {
        check(false, std::string("the link builder: ") + e.what());
        return 0;
    }
}


// 17a. The preamble's long-symbol count follows the most robust mode the
// carrier declares, on both ends (the engine builds one configuration for a
// carrier). The rule over a set of
// modes is read from the link builder. The carriers loop back with their count.
void testPreambleFloorMode(QCoreApplication& app) {
    std::printf("\n=== 17a. Preamble long symbols from the most robust mode ===\n");
    const int bpsk14 = linkModeFor(Modulation::BPSK, FECRate::Rate_1_4);
    const int qpsk12 = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    check(bpsk14 >= 0 && qpsk12 >= 0, "the table has BPSK 1/4 and QPSK 1/2");
    const CarrierSpec spec = realBand(8000.0, 8000.0 + kNarrowBandHz);
    const CarrierPlan p = derivePlan(48000, spec);
    check(p.ok, "the plan derives (" + p.refusal + ")");
    size_t n_data = 0;
    try {
        n_data = computeAllocation(p.ofdm).dataCount();
    } catch (const std::exception& e) {
        check(false, std::string("the allocation: ") + e.what());
    }
    const unsigned k_low = linkPreambleLongSymsFor(static_cast<uint8_t>(bpsk14), p.ofdm);
    const unsigned k_q = linkPreambleLongSymsFor(static_cast<uint8_t>(qpsk12), p.ofdm);
    std::printf("  %zu data carriers: BPSK 1/4 floor gives %u long symbols, QPSK 1/2 gives %u\n",
                n_data, k_low, k_q);
    check(k_low > 2, "a low floor mode has more than 2 long symbols (" + std::to_string(k_low) + ")");
    // The rule over a set of modes, without the engine: the largest count any of
    // them needs, in either order.
    const uint8_t q = static_cast<uint8_t>(qpsk12), b = static_cast<uint8_t>(bpsk14);
    check(builtPreambleSyms(p.ofdm, {q}) == k_q && builtPreambleSyms(p.ofdm, {b}) == k_low,
          "one declared mode gives that mode's count");
    check(builtPreambleSyms(p.ofdm, {q, b}) == k_low && builtPreambleSyms(p.ofdm, {b, q}) == k_low,
          "QPSK 1/2 and BPSK 1/4 declared together give the count of BPSK 1/4");
    std::vector<uint8_t> ladder;
    unsigned k_most = 0;
    for (const int m : everyUnrepeatedLinkMode()) {
        ladder.push_back(static_cast<uint8_t>(m));
        k_most = std::max<unsigned>(k_most, linkPreambleLongSymsFor(static_cast<uint8_t>(m), p.ofdm));
    }
    check(k_most >= k_low && builtPreambleSyms(p.ofdm, ladder) == k_most,
          "every unrepeated mode declared together gives the largest count of them (" +
              std::to_string(k_most) + ")");
    struct Case { const char* name; Modulation mod; FECRate fec; unsigned want; };
    const Case cases[] = {
        {"fixed BPSK 1/4", Modulation::BPSK, FECRate::Rate_1_4, k_low},
        {"fixed QPSK 1/2", Modulation::QPSK, FECRate::Rate_1_2, k_q},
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
        }, 14.0, {}, [&](AudioEngine& e) {
            // The count reads 0 for the moment a rebuild has the carrier without a link; wait it out.
            got = e.carrierPreambleLongSyms(0);
            for (int i = 0; i < 500 && got == 0; ++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                got = e.carrierPreambleLongSyms(0);
            }
        });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        std::printf("  %s: %u long symbols; %s\n", c.name, got, counts(r.end.stats).c_str());
        check(got == c.want, std::string(c.name) + ": the carrier was built with " +
                                 std::to_string(c.want) + " long symbols (got " + std::to_string(got) + ")");
        check(r.end.stats.sync_state >= SyncState::Locked && r.end.stats.frames_ok >= 3 &&
                  r.end.stats.frames_bad == 0,
              std::string(c.name) + ": loops back, locked, no bad frame (" + counts(r.end.stats) + ")");
    }
}

// 17e (pinned preamble). A carrier's preamble length can be pinned in its plan
// (FrameParams::profile_long_syms). Two ends that pin the
// same count build it and decode each other; one end pinned is a different plan
// and the receiver says so, naming the override; a pin below what the plan needs
// is refused at start with the sentence and nothing is built.
void testFrameProfilePins(QCoreApplication& app) {
    std::printf("\n=== 17e. A pinned preamble ===\n");
    const CarrierSpec spec = realBand(8000.0, 8000.0 + kNarrowBandHz);
    const CarrierPlan plan = derivePlan(48000, spec);
    check(plan.ok, "the plan derives (" + plan.refusal + ")");
    const auto endOf = [=](uint8_t k, const std::string& tx_tap, const std::string& rx_src) {
        return [=](AppState& st, AudioEngineConfig& ec) {
            defaultSeamSetup(st);
            st.device_rate_automatic = false;
            st.modem.sample_rate = 48000;
            gw::detail::applyPlanNumerology(st.ofdm, plan.ofdm);
            st.modem.center_freq = static_cast<float>(plan.center_hz);
            st.modem.signal_bw = 0.f;
            st.ofdm.target_bw_hz = st.modem.signal_bw;
            st.plan1 = spec;
            setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
            st.frame.profile_long_syms = k;
            toneStreams(st);
            ec.loopback_real_if = true;
            if (!tx_tap.empty()) ec.tx_passband_tap_path = tx_tap;
            if (!rx_src.empty()) ec.rx_passband_source_path = rx_src;
        };
    };
    const auto show = [](const char* who, const CarrierLinkConfig& c) {
        std::printf("  %s: K %u, %zu symbols, a preamble every %u frames\n", who,
                    static_cast<unsigned>(c.air.preamble_long_syms),
                    static_cast<size_t>(c.air.frame.symbols),
                    static_cast<unsigned>(c.air.preamble_every_frames));
    };
    const auto sendTo = [&](uint8_t k, const std::string& tap, double seconds, CarrierLinkConfig* cfg) {
        std::remove(tap.c_str());
        runEngine(app, endOf(k, tap, ""), seconds, {},
                  [&](AudioEngine& e) { if (cfg) *cfg = e.linkConfigSnapshot(0); });
    };
    const auto listen = [&](uint8_t k, const std::string& src, double seconds, CarrierLinkConfig* cfg) {
        return runEngine(app, endOf(k, "", src), seconds, {},
                         [&](AudioEngine& e) { if (cfg) *cfg = e.linkConfigSnapshot(0); }, false);
    };

    // The derived shape of this carrier, and what a pin has to stay above.
    CarrierLinkConfig probe;
    runEngine(app, endOf(0, "", ""), 0.5, {}, [&](AudioEngine& e) { probe = e.linkConfigSnapshot(0); });
    show("automatic", probe);
    check(probe.air.frame.symbols > 0, "the automatic carrier was built");
    const uint8_t pin_k = static_cast<uint8_t>(probe.air.preamble_long_syms + 1);
    check(pin_k <= 16, "the pinned count is within the limits");
    const size_t n_data = computeAllocation(probe.ofdm).dataCount();

    const std::string dir = outDir();
    const char* kNeedleK = "do not share a plan";
    const double far_s = farNoticeSeconds(probe);
    std::printf("  %.1f s for the far-end notice\n", far_s);

    // A pinned pair: both ends build the pinned count, and the receiver decodes.
    {
        const std::string tap = dir + "/engine_tap_17e_pin.f32";
        CarrierLinkConfig tx_cfg, rx_cfg;
        sendTo(pin_k, tap, far_s, &tx_cfg);
        const Run r = listen(pin_k, tap, far_s + 1.0, &rx_cfg);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        show("pinned sender", tx_cfg);
        show("pinned receiver", rx_cfg);
        check(tx_cfg.air.preamble_long_syms == pin_k && rx_cfg.air.preamble_long_syms == pin_k &&
                  tx_cfg.air.frame.symbols == rx_cfg.air.frame.symbols,
              "both snapshots show the pinned preamble (K " + std::to_string(pin_k) + ")");
        check(tx_cfg.air.frame.symbols == probe.air.frame.symbols,
              "the pin changes the preamble only: the frame length stays the automatic one");
        check(r.end.stats.frames_ok >= 10 && r.end.stats.frames_bad == 0 &&
                  countNotices(r, kNeedleK) == 0,
              "the pinned pair decodes with no far-end notice (" + counts(r.end.stats) + ")");

        // Pinned at the sender only: a different plan. K differs, so the receiver
        // on automatic says so once and names the field to set.
        const Run ro = listen(0, tap, far_s + 1.0, nullptr);
        for (const auto& n : ro.notices) std::printf("    notice: %s\n", n.c_str());
        const std::string says = "sends " + std::to_string(pin_k) + " long preamble symbols and this end expects " +
                                 std::to_string(static_cast<int>(probe.air.preamble_long_syms));
        check(countNotices(ro, kNeedleK) == 1 && countNotices(ro, says.c_str()) == 1,
              "pinned at one end only: one notice, with the far end's " + std::to_string(pin_k) +
                  " and this end's " + std::to_string(static_cast<int>(probe.air.preamble_long_syms)) +
                  " (" + std::to_string(countNotices(ro, kNeedleK)) + " seen)");
        check(countNotices(ro, ("under Modulation & FEC, set Pre to " + std::to_string(pin_k) + ",").c_str()) == 1,
              "the notice names the field and the count to set");
        // The frames are the same at both counts, so this receiver reads some of
        // them between lock losses, or all of them where the slip check takes out
        // the difference at every preamble.
        std::printf("  the automatic receiver of the pinned sender: %s\n", counts(ro.end.stats).c_str());

        // The reverse: the receiver is the pinned end and says what to set its own
        // field to, unless it has lost nothing: then too few preambles were looked
        // at to tell, and there is nothing to set right.
        const std::string tap_auto = dir + "/engine_tap_17e_auto.f32";
        sendTo(0, tap_auto, 30.0, nullptr);   // locks that come and go use up some of the preambles
        const Run rp = listen(pin_k, tap_auto, 31.0, nullptr);
        for (const auto& n : rp.notices) std::printf("    notice: %s\n", n.c_str());
        const int told = static_cast<int>(countNotices(rp, kNeedleK));
        const bool lost_nothing = rp.end.stats.sync_state == SyncState::Locked && rp.end.stats.frames_bad == 0 &&
                                  rp.end.stats.frames_ok >= 20;
        check((told == 1 && countNotices(rp, ("set Pre to " + std::to_string(probe.air.preamble_long_syms) + " or back to automatic").c_str()) >= 1) ||
                  (told == 0 && lost_nothing),
              "a pinned receiver says to change its own pin, or reads every frame (" + std::to_string(told) + " seen, " +
                  counts(rp.end.stats) + ")");
    }

    // A pin below what the plan needs is refused at start, with the sentence, and
    // nothing is built.
    {
        const size_t min_k = probe.air.preamble_long_syms;   // what automatic derives
        const Run rk = runEngine(app, endOf(1, "", ""), 2.0, {});
        for (const auto& n : rk.notices) std::printf("    notice: %s\n", n.c_str());
        const std::string want_k = "Frame profile long_syms is 1, below the " + std::to_string(min_k) +
                                   " this plan's most robust mode needs to acquire its preamble on " + std::to_string(n_data) +
                                   " data carriers. Raise it. Set it to 0 for automatic.";
        check(countNotices(rk, want_k.c_str()) == 1 &&
                  countNotices(rk, "Nothing is transmitted or decoded until it is corrected.") == 1,
              "K below the minimum is refused at start with the sentence (" +
                  std::to_string(countNotices(rk, "Frame profile long_syms is 1")) + " seen)");
        check(rk.end.stats.frames_tx == 0 && rk.end.stats.frames_rx == 0, "nothing is sent or received (" +
                                                                              counts(rk.end.stats) + ")");

        // A pin of exactly the derived count is accepted and sent.
        CarrierLinkConfig at_min;
        const Run ra = runEngine(app, endOf(static_cast<uint8_t>(min_k), "", ""), 3.0, {},
                                 [&](AudioEngine& e) { at_min = e.linkConfigSnapshot(0); });
        check(at_min.air.preamble_long_syms == min_k && countNotices(ra, "Frame profile") == 0 &&
                  ra.end.stats.frames_tx > 0,
              "a preamble of exactly the derived count builds and sends (" + counts(ra.end.stats) + ")");
    }
}

// 17e. The frame comes from the plan and the preamble from the declared modes,
// never from the mode sent now: two engines of one plan at different modes build
// the same frames where their preambles agree, and decode each other although
// each declares another mode.
void testFrameProfileFromPlan(QCoreApplication& app) {
    std::printf("\n=== 17e. The frame profile comes from the plan's declared modes ===\n");
    const CarrierSpec spec = realBand(8000.0, 8000.0 + kNarrowBandHz);
    const CarrierPlan p = derivePlan(48000, spec);
    check(p.ok, "the plan derives (" + p.refusal + ")");
    const auto planned = [&](AppState& st, AudioEngineConfig& ec, Modulation m, FECRate f) {
        defaultSeamSetup(st);
        st.device_rate_automatic = false;
        st.modem.sample_rate = 48000;
        gw::detail::applyPlanNumerology(st.ofdm, p.ofdm);
        st.modem.center_freq = static_cast<float>(p.center_hz);
        st.modem.signal_bw = 0.f;
        st.ofdm.target_bw_hz = st.modem.signal_bw;
        st.plan1 = spec;
        setModcod(st, m, f);
        toneStreams(st);
        ec.loopback_channel.snr_db = 30.0;
    };
    const auto show = [](const char* who, const CarrierLinkConfig& c) {
        std::printf("  %s: K %u, %zu symbols, a preamble every %u frames, tx mode %u\n", who,
                    static_cast<unsigned>(c.air.preamble_long_syms),
                    static_cast<size_t>(c.air.frame.symbols),
                    static_cast<unsigned>(c.air.preamble_every_frames), static_cast<unsigned>(c.tx_mode));
    };
    const auto same = [](const CarrierLinkConfig& a, const CarrierLinkConfig& b) {
        return a.air.pilots && b.air.pilots && a.air.preamble_long_syms == b.air.preamble_long_syms &&
               a.air.frame.symbols == b.air.frame.symbols &&
               a.air.preamble_every_frames == b.air.preamble_every_frames;
    };

    // Different current modes.
    CarrierLinkConfig a, b;
    runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        planned(st, ec, Modulation::QPSK, FECRate::Rate_1_2);
    }, 3.0, {}, [&](AudioEngine& e) { a = e.linkConfigSnapshot(0); });
    runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        planned(st, ec, Modulation::QAM16, FECRate::Rate_3_4);
    }, 3.0, {}, [&](AudioEngine& e) { b = e.linkConfigSnapshot(0); });
    show("QPSK 1/2 current", a);
    show("16-QAM 3/4 current", b);
    check(a.air.frame.symbols > 0 && b.air.frame.symbols > 0, "both carriers were built");
    check(a.tx_mode != b.tx_mode, "the two ends transmit different modes");
    check(same(a, b), "different current modes: the same K, frame length, and preamble interval");
    const int qpsk12 = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    check(a.air.preamble_long_syms == linkPreambleLongSymsFor(static_cast<uint8_t>(qpsk12), a.ofdm),
          "K is the declared mode's count");

    // Different current modes, and the two decode each other: the first sends
    // to a file, the second reads it.
    const std::string tap = outDir() + "/engine_tap_17e.f32";
    std::remove(tap.c_str());
    CarrierLinkConfig tx_cfg, rx_cfg;
    runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        defaultSeamSetup(st);
        setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
        ec.loopback_real_if = true;
        ec.tx_passband_tap_path = tap;
    }, 6.0, {}, [&](AudioEngine& e) { tx_cfg = e.linkConfigSnapshot(0); });
    const Run rr = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        defaultSeamSetup(st);
        setModcod(st, Modulation::QAM16, FECRate::Rate_3_4);
        ec.loopback_real_if = true;
        ec.rx_passband_source_path = tap;
    }, 7.0, {}, [&](AudioEngine& e) { rx_cfg = e.linkConfigSnapshot(0); }, false);
    show("sender", tx_cfg);
    show("receiver", rx_cfg);
    check(tx_cfg.air.frame.symbols > 0 && same(tx_cfg, rx_cfg) && tx_cfg.tx_mode != rx_cfg.tx_mode,
          "the sender and the receiver build the same frame");
    check(rr.end.stats.frames_ok >= 20 && rr.end.stats.frames_bad == 0,
          "the receiver, which declares another mode, decodes the sender (" + counts(rr.end.stats) + ")");

    // A rebuild is queued to the engine thread and runs there after the driving call returns, so
    // a reader on this thread could find the carrier with no link, or the old one. The snapshot
    // is taken on the engine thread, behind everything already queued: read right after a
    // queued rebuild, it must be the rebuilt link's configuration every time, never the default.
    size_t unbuilt = 0, changed = 0;
    constexpr int kReads = 200;
    runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        planned(st, ec, Modulation::QPSK, FECRate::Rate_1_2);
    }, 2.0, {}, [&](AudioEngine& e) {
        const CarrierLinkConfig before = e.linkConfigSnapshot(0);
        e.onConfigChanged();
        for (int i = 0; i < kReads; ++i) {
            const CarrierLinkConfig now = e.linkConfigSnapshot(0);
            if (now.air.frame.symbols == 0) ++unbuilt;
            else if (!same(now, before)) ++changed;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    char m[200];
    std::snprintf(m, sizeof(m), "a snapshot read while a rebuild is queued is the rebuilt link's, same frame "
                  "(%zu of %d reads unbuilt, %zu of %d different)", unbuilt, kReads, changed, kReads);
    check(unbuilt == 0 && changed == 0, m);
}

// 17f. A far end with another plan. The one difference of plan a receiver can
// tell is the preamble's long-symbol count, which follows the declared modes. It
// says so once, names both counts, does not repeat it with every preamble, and
// says nothing once a far end that matches is heard; a difference that returns is
// said again. Two ends with the same count and different declared modes decode
// each other with no notice.
void testFarEndNotices(QCoreApplication& app) {
    std::printf("\n=== 17f. A far end with another plan is named once and clears when it matches ===\n");
    // A narrow carrier: the fewer its data carriers, the more long preamble
    // symbols the most robust declared mode needs.
    const CarrierSpec spec = realBand(8000.0, 8000.0 + kNarrowBandHz);
    const CarrierPlan plan = derivePlan(48000, spec);
    check(plan.ok, "the plan derives (" + plan.refusal + ")");
    const auto endSetup = [&](int mode, const std::string& tx_tap, const std::string& rx_src) {
        return [=](AppState& st, AudioEngineConfig& ec) {
            defaultSeamSetup(st);
            st.device_rate_automatic = false;
            st.modem.sample_rate = 48000;
            gw::detail::applyPlanNumerology(st.ofdm, plan.ofdm);
            st.modem.center_freq = static_cast<float>(plan.center_hz);
            st.modem.signal_bw = 0.f;
            st.ofdm.target_bw_hz = st.modem.signal_bw;
            st.plan1 = spec;
            const LinkMode* lm = linkMode(static_cast<uint8_t>(mode));
            setModcod(st, lm->mod, lm->rate);
            toneStreams(st);
            ec.loopback_real_if = true;
            if (!tx_tap.empty()) ec.tx_passband_tap_path = tx_tap;
            if (!rx_src.empty()) ec.rx_passband_source_path = rx_src;
        };
    };
    // The counts, from the numerology the seam gives an engine.
    const int k_a = linkModeFor(Modulation::BPSK, FECRate::Rate_1_4);
    const int k_b = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    const int l_a = linkModeFor(Modulation::QAM16, FECRate::Rate_3_4);
    CarrierLinkConfig probe;
    runEngine(app, endSetup(k_b, "", ""), 0.5, {}, [&](AudioEngine& e) { probe = e.linkConfigSnapshot(0); });
    check(probe.air.frame.symbols > 0, "the probe carrier was built");
    const int far_k = static_cast<int>(builtPreambleSyms(probe.ofdm, {static_cast<uint8_t>(k_a)}));
    const int own_k = static_cast<int>(builtPreambleSyms(probe.ofdm, {static_cast<uint8_t>(k_b)}));
    std::printf("  BPSK 1/4: K %d; QPSK 1/2: K %d\n", far_k, own_k);
    check(far_k > own_k, "the two mode sets give different K");
    check(static_cast<int>(builtPreambleSyms(probe.ofdm, {static_cast<uint8_t>(l_a)})) == own_k,
          "QPSK 1/2 and 16-QAM 3/4 give the same K");

    const auto sendTo = [&](int mode, const std::string& tap, double seconds) {
        std::remove(tap.c_str());
        runEngine(app, endSetup(mode, tap, ""), seconds, {});
    };
    const auto listen = [&](int mode, const std::string& src, double seconds, CarrierLinkConfig* cfg) {
        return runEngine(app, endSetup(mode, "", src), seconds, {},
                         [&](AudioEngine& e) { if (cfg) *cfg = e.linkConfigSnapshot(0); }, false);
    };
    const auto join = [](const std::vector<std::string>& parts, const std::string& out) {
        std::FILE* o = std::fopen(out.c_str(), "wb");
        bool ok = o != nullptr;
        for (const std::string& p : parts) {
            std::FILE* f = std::fopen(p.c_str(), "rb");
            if (!f) { ok = false; continue; }
            char buf[65536];
            size_t n;
            while ((n = std::fread(buf, 1, sizeof(buf), f)) > 0)
                if (o && std::fwrite(buf, 1, n, o) != n) ok = false;
            std::fclose(f);
        }
        if (o && std::fclose(o) != 0) ok = false;
        return ok;
    };
    const std::string dir = outDir();
    const char* kNeedleK = "do not share a plan";
    const double far_s = farNoticeSeconds(probe);
    std::printf("  %.1f s for the far-end notice\n", far_s);

    {
        // The far end's K is larger or smaller than this end's: the sender is
        // k_a (the larger K is the far end's mode set), the receiver k_b.
        const std::string tap = dir + "/engine_tap_17f_k.f32";
        sendTo(k_a, tap, far_s);
        CarrierLinkConfig rx_cfg;
        const Run r = listen(k_b, tap, far_s + 1.0, &rx_cfg);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        const std::string says = "sends " + std::to_string(far_k) + " long preamble symbols and this end expects " +
                                 std::to_string(static_cast<int>(rx_cfg.air.preamble_long_syms));
        check(countNotices(r, kNeedleK) == 1 && countNotices(r, says.c_str()) == 1,
              "different K: one notice, with the far end's " + std::to_string(far_k) +
                  " and this end's " + std::to_string(static_cast<int>(rx_cfg.air.preamble_long_syms)) +
                  " (" + std::to_string(countNotices(r, kNeedleK)) + " seen)");
        check(countNotices(r, "Carrier 1:") >= 1 && countNotices(r, "Mod, and FEC") >= 1,
              "the notice names the carrier and the settings to make equal");

        // The reverse: the far end sends the smaller K. Its pilots can be locked
        // on between the preambles, and those that pass meanwhile are not counted:
        // from 24 starts over a frame the notice came after 13 to 31 s.
        const std::string tap2 = dir + "/engine_tap_17f_k2.f32";
        const double reverse_s = 2.2 * far_s;
        sendTo(k_b, tap2, reverse_s);
        CarrierLinkConfig rx2;
        const Run r2 = listen(k_a, tap2, reverse_s + 1.0, &rx2);
        for (const auto& n : r2.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r2, kNeedleK) == 1,
              "the reverse pair: one notice (" + std::to_string(countNotices(r2, kNeedleK)) + ")");

        // Different, matching, different again: said, silent, said again.
        const std::string match = dir + "/engine_tap_17f_match.f32";
        sendTo(k_b, match, 8.0);
        const std::string mix = dir + "/engine_tap_17f_mix.f32";
        check(join({tap, match, tap}, mix), "the three tap files were joined");
        const Run rm = listen(k_b, mix, 2.0 * far_s + 10.0, nullptr);
        for (const auto& n : rm.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(rm, kNeedleK) == 2,
              "different, matching, different: said once for each stretch, not per frame (" +
                  std::to_string(countNotices(rm, kNeedleK)) + " seen)");
        check(rm.end.stats.frames_ok >= 3, "the matching stretch decodes (" + counts(rm.end.stats) + ")");
        // Matching ends alone, long enough for the 20 frames gated (about 25 sent).
        const std::string alone = dir + "/engine_tap_17f_alone.f32";
        sendTo(k_b, alone, 28.0);
        const Run rs = listen(k_b, alone, 29.0, nullptr);
        check(countNotices(rs, kNeedleK) == 0 &&
                  rs.end.stats.frames_ok >= 20,
              "matching ends: no notice, frames decode (" + counts(rs.end.stats) + ")");
    }

    // Another declared mode with the same K: decoded, and nothing to say.
    {
        const std::string tap = dir + "/engine_tap_17f_modes.f32";
        sendTo(l_a, tap, 16.0);
        const Run r = listen(k_b, tap, 17.0, nullptr);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, kNeedleK) == 0 && r.end.stats.frames_ok >= 10 && r.end.stats.frames_bad == 0,
              "the same K and another declared mode: decoded, no notice (" + counts(r.end.stats) + ")");
    }
}

// 17g. Input that is not a number. A passband source with a few not-a-number
// samples in it makes the receiver remove the samples it sees as bad; the
// engine says so once, with the carrier and the count the receiver reports, and
// says nothing for a clean source.
void testRejectedInputNotice(QCoreApplication& app) {
    std::printf("\n=== 17g. Input samples that are not numbers are reported once ===\n");
    const CarrierSpec spec = realBand(8000.0, 8000.0 + kNarrowBandHz);
    const CarrierPlan plan = derivePlan(48000, spec);
    check(plan.ok, "the plan derives (" + plan.refusal + ")");
    const auto setup = [&](const std::string& tx_tap, const std::string& rx_src) {
        return [=](AppState& st, AudioEngineConfig& ec) {
            defaultSeamSetup(st);
            st.device_rate_automatic = false;
            st.modem.sample_rate = 48000;
            gw::detail::applyPlanNumerology(st.ofdm, plan.ofdm);
            st.modem.center_freq = static_cast<float>(plan.center_hz);
            st.modem.signal_bw = 0.f;
            st.ofdm.target_bw_hz = st.modem.signal_bw;
            st.plan1 = spec;
            const LinkMode* lm = linkMode(linkModeFor(Modulation::QPSK, FECRate::Rate_1_2));
            setModcod(st, lm->mod, lm->rate);
            toneStreams(st);
            ec.loopback_real_if = true;
            if (!tx_tap.empty()) ec.tx_passband_tap_path = tx_tap;
            if (!rx_src.empty()) ec.rx_passband_source_path = rx_src;
        };
    };
    const std::string dir = outDir();
    const std::string clean = dir + "/engine_tap_17g_clean.f32";
    const std::string dirty = dir + "/engine_tap_17g_nan.f32";
    std::remove(clean.c_str());
    runEngine(app, setup(clean, ""), 12.0, {});

    std::vector<float> x;
    if (std::FILE* f = std::fopen(clean.c_str(), "rb")) {
        float buf[4096];
        size_t n;
        while ((n = std::fread(buf, sizeof(float), 4096, f)) > 0) x.insert(x.end(), buf, buf + n);
        std::fclose(f);
    }
    check(x.size() > 48000u * 10u, "the clean tap holds at least 10 s of passband (" + std::to_string(x.size()) + " samples)");
    if (x.size() <= 48000u * 10u) return;
    // Three not-a-number samples a little over 8 s in, where the link is locked
    // (tuning in takes 5 frames at the least).
    const size_t at = 48000u * 8u + 1000u;
    for (size_t i = 0; i < 3; ++i) x[at + i] = std::numeric_limits<float>::quiet_NaN();
    bool wrote = false;
    if (std::FILE* f = std::fopen(dirty.c_str(), "wb")) {
        wrote = std::fwrite(x.data(), sizeof(float), x.size(), f) == x.size();
        wrote = std::fclose(f) == 0 && wrote;
    }
    check(wrote, "the tap with three not-a-number samples was written");
    if (!wrote) return;

    CarrierRxStats cs{}, ds{};
    const Run rc = runEngine(app, setup("", clean), 13.0, {}, [&](AudioEngine& e) { cs = e.carrierRxStatsSnapshot(0); }, false);
    const Run rd = runEngine(app, setup("", dirty), 13.0, {}, [&](AudioEngine& e) { ds = e.carrierRxStatsSnapshot(0); }, false);
    for (const auto& n : rd.notices) std::printf("    notice: %s\n", n.c_str());
    check(countNotices(rc, "input sample") == 0 && cs.samples_rejected == 0,
          "a clean source: no notice about input samples, nothing rejected (" + std::to_string(cs.samples_rejected) + ")");
    check(rc.end.stats.frames_ok >= 5, "the clean source decodes (" + counts(rc.end.stats) + ")");
    check(ds.samples_rejected >= 3, "the receiver removed the bad samples (" + std::to_string(ds.samples_rejected) + ")");
    check(countNotices(rd, "input sample") == 1, "the bad source: exactly one notice about input samples (" +
                                                       std::to_string(countNotices(rd, "input sample")) + " seen)");
    const std::string said = "Carrier 1: " + std::to_string(ds.samples_rejected) + " input samples were not valid numbers";
    check(countNotices(rd, said.c_str()) == 1 && countNotices(rd, "Check the input device or file.") == 1,
          "the notice names the carrier and the receiver's own count: \"" + said + "\"");
}

// 17b. A neighbor too close for the highest mode. The configured QPSK 1/2 pair
// runs there. A fixed mode that the gap does not allow is refused at the start
// with the planner's own sentence.
void testCloseNeighbor(QCoreApplication& app) {
    std::printf("\n=== 17b. A close neighbor: the configured mode, and a fixed mode above what the gap allows ===\n");
    double gap = 0.0;
    int top_mode = -1;
    const bool found = findCloseNeighborGap(gap, top_mode);
    check(found, "the planner refuses the densest mode next to a QPSK 1/2 neighbor at some gap");
    if (!found) return;
    std::printf("  gap %.2f Hz: QPSK 1/2 is accepted, %s is not\n", gap, linkModeLabel(top_mode).c_str());
    const CarrierSpec s1 = realBand(5000.0, 10000.0);
    const CarrierSpec s2 = realBand(10000.0 + gap, 15000.0 + gap);
    {
        // 14 s is about 15 frames of carrier 1; its count moves by one between
        // runs with where in the 64-frame count the carrier starts.
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            plannedPairSetup(st, s1, s2);
            ec.loopback_channel.snr_db = 40.0;
        }, 14.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(refusals(r) == 0, "no refusal of the carriers");
        check(r.end.modulation == Modulation::QPSK && r.end.fec == FECRate::Rate_1_2,
              "carrier 1 stays at its configured QPSK 1/2");
        check(r.end.stats.sync_state >= SyncState::Locked && r.end.stats.frames_ok >= 10 &&
                  r.end.stats.frames_bad == 0,
              "carrier 1 decodes (" + counts(r.end.stats) + ")");
    }
    {
        // A fixed mode above what the gap allows.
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
        check(secondRefused(r, planner),
              "a fixed mode the gap does not allow: carrier 2 is refused with the planner's sentence");
        check(r.end.stats.frames_tx > 0, "a fixed mode the gap does not allow: carrier 1 transmits (" +
                                             counts(r.end.stats) + ")");
    }
}

// 17c. A strict receiver beside a robust carrier. Carrier 1 at 1024-QAM 8/9 and
// carrier 2 at QPSK 1/2 (OFDM 12 kHz, FFT 128, prefix 16, 48 kHz device) sit at the
// planner's smallest gap. The plan was made with carrier 2's transmit filter built
// to the image rejection 1024-QAM 8/9 needs, so the engine must ask for that floor
// when it plans carrier 2's filter (case 17b's geometry cannot see it: the floor
// there is the default).

CarrierSpec mixedSpec(double lo, double hi, int mode) {
    CarrierSpec s;
    s.segments.push_back({lo, hi});
    s.subcarrier_spacing_hz = 93.75;
    s.cp_duration_s = 0.0013333;
    s.route = CarrierRoute::RealIF;
    s.modes = {mode};
    return s;
}

struct MixedPair {
    bool found = false;
    int gap = -1;
    CarrierSpec s1, s2;
    double floor_b = 0.0;
    std::vector<CarrierPlan> plans;
    std::string below;   ///< what the planner said about the gap one spacing nearer
};

// The smallest gap, in spacings, the planner accepts with these levels.
MixedPair findMixedPair(int hi_mode, int lo_mode, const std::vector<double>& levels) {
    MixedPair mp;
    for (int g = 0; g <= 160; ++g) {
        const double lo_b = 9600.0 + g * 93.75;
        const CarrierSpec a = mixedSpec(2400.0, 9600.0, hi_mode);
        const CarrierSpec b = mixedSpec(lo_b, lo_b + 7000.0, lo_mode);
        std::vector<CarrierPlan> plans = {withReceiverPullIn(derivePlan(48000, a)),
                                          withReceiverPullIn(derivePlan(48000, b))};
        if (!plans[0].ok || !plans[1].ok) continue;
        const std::string why = validateCarriersCapped(plans, {}, levels);
        if (!why.empty()) { mp.below = why; continue; }
        mp.found = true;
        mp.gap = g;
        mp.s1 = a;
        mp.s2 = b;
        mp.floor_b = plans[1].tx_image_floor_db;
        mp.plans = plans;
        return mp;
    }
    return mp;
}


void testMixedModePair(QCoreApplication& app) {
    std::printf("\n=== 17c. 1024-QAM 8/9 beside QPSK 1/2: the transmit filter is built to the floor ===\n");
    const int hi = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
    const int lo = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    const MixedPair mp = findMixedPair(hi, lo, {});
    check(mp.found, "the planner accepts the mixed pair at some gap");
    if (!mp.found) return;
    // Smallest gap: 53 spacings before the receive-leakage margin went from 3.0 to 5.5 dB, 56 now;
    // the refusal one spacing nearer names the term that binds (printed, not gated: the planner
    // owns the figure).
    std::printf("  smallest gap %d spacings; carrier 2's transmit image floor %.1f dB\n", mp.gap, mp.floor_b);
    std::printf("  one spacing nearer the planner says: %s\n", mp.below.c_str());
    const MixedPair m4096 = findMixedPair(linkModeFor(Modulation::QAM4096, FECRate::Rate_9_10), lo, {});
    std::printf("  4096-QAM 9/10 beside QPSK 1/2, same geometry: smallest gap %d spacings (%s)\n", m4096.gap,
                m4096.below.c_str());
    check(mp.floor_b > 30.0 + 1e-6,
          "the QPSK carrier owes the 1024-QAM carrier more than the default 30 dB of image rejection (" +
              std::to_string(mp.floor_b) + ")");
    double asked1 = 0.0, built1 = 0.0, spacing1 = 0.0;
    size_t block1 = 0;
    bool txMet1 = true;
    ChannelFilterRequest req1, req2;
    const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        plannedPairSetup(st, mp.s1, mp.s2);
        setModcod(st, Modulation::QAM1024, FECRate::Rate_8_9);
        ec.loopback_channel.snr_db = 55.0;
    }, 25.0, {}, [&](AudioEngine& e) {
        asked1 = e.txImageAskedDb(1);
        built1 = e.txImageBuiltDb(1);
        txMet1 = e.txFloorMet(1);
        req1 = e.filterRequestSnapshot(0);
        req2 = e.filterRequestSnapshot(1);
        spacing1 = e.filterSpacingHz(1);
        block1 = e.rxMaxBlock(1);
    });
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    // Each carrier's filter is asked for with the other as its neighbor, at the nearer edge of the
    // other's band widened by its pull-in range.
    const ChannelFilterRequest* asked[2] = {&req1, &req2};
    for (int i = 0; i < 2; ++i) {
        const CarrierPlan& o = mp.plans[static_cast<size_t>(1 - i)];
        const double edge = nearestForeignEdgeHz(asked[i]->center_hz,
                                                 {{o.occupied_low_hz - o.cfo_acquisition_range_hz,
                                                   o.occupied_high_hz + o.cfo_acquisition_range_hz,
                                                   StopEdgeSource::Neighbor}}).edge_hz;
        check(asked[i]->foreign_source == StopEdgeSource::Neighbor && std::fabs(asked[i]->foreign_edge_hz - edge) < 1e-6 &&
                  asked[i]->required_rejection_db > 0.0,
              "carrier " + std::to_string(i + 1) + "'s filter request names the other carrier as its neighbor, " +
                  std::to_string(edge) + " Hz from its center (asked: " + std::to_string(asked[i]->foreign_edge_hz) +
                  " Hz, " + std::to_string(asked[i]->required_rejection_db) + " dB)");
    }
    const ModemStats& s1 = r.end.stats;
    const CarrierReadout& c2 = r.end.status.carrier2;
    std::printf("  carrier 1 %s; carrier 2 %s; carrier 2's filter asked %.1f dB, built %.1f dB\n",
                counts(s1).c_str(), counts(c2.stats).c_str(), asked1, built1);
    check(refusals(r) == 0, "no refusal");
    // The same carrier alone, for what 1024-QAM 8/9 loses by itself at this level: the neighbor must
    // add no bad frame to it.
    const Run alone = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        plannedPairSetup(st, mp.s1, mp.s2);
        st.carrier2.enabled = false;
        setModcod(st, Modulation::QAM1024, FECRate::Rate_8_9);
        ec.loopback_channel.snr_db = 55.0;
    }, 25.0, {});
    const ModemStats& a1 = alone.end.stats;
    std::printf("  carrier 1 alone %s\n", counts(a1).c_str());
    check(s1.sync_state >= SyncState::Locked && s1.frames_ok >= 5 && s1.frames_bad <= a1.frames_bad &&
              s1.frames_ok * 10 >= a1.frames_ok * 9,
          "carrier 1 (1024-QAM 8/9) decodes as well as alone (" + counts(s1) + "; alone " + counts(a1) + ")");
    check(c2.running && c2.stats.sync_state >= SyncState::Locked && c2.stats.frames_bad == 0 &&
              c2.stats.frames_ok >= 5,
          "carrier 2 (QPSK 1/2) decodes (" + counts(c2.stats) + ")");
    check(asked1 >= mp.floor_b - 1e-6,
          "carrier 2's transmit filter was asked for the plan's floor of " + std::to_string(mp.floor_b) +
              " dB (asked " + std::to_string(asked1) + ")");
    check(std::fabs(spacing1 - 93.75) < 1e-9,
          "the filter plan was asked with the carrier's subcarrier spacing (" + std::to_string(spacing1) + " Hz)");
    check(block1 == 4800, "the receive channelizer is sized for 100 ms of the 48 kHz device (" +
                              std::to_string(block1) + ")");
    // Old gate: built >= asked, which failed at 42.75 dB built against 51.12 asked. The planner's span
    // budget (half the cyclic prefix, 8.0 samples at prefix 16, 33 taps) may stop the transmit filter
    // short of an above-standard floor; the plan then says so (tx_floor_met false and a note) and the
    // neighbor is judged on the image the built filter really puts in its band, gated below.
    check(built1 >= asked1 - 1e-6 || !txMet1,
          "carrier 2's transmit filter gives what was asked, or the plan says the span budget stopped it (" +
              std::to_string(built1) + " against " + std::to_string(asked1) + ", floor met " +
              (txMet1 ? "yes" : "no") + ")");
    check(txMet1 == (built1 >= asked1 - 1e-6),
          "the plan's tx_floor_met agrees with the built figure (met " + std::string(txMet1 ? "yes" : "no") + ")");
    const size_t shortfall = countNotices(r, "The transmit filter removes");
    check(shortfall == (txMet1 ? 0u : 1u),
          "a transmit filter stopped by the budget says so once where the engine shows plan notes (" +
              std::to_string(shortfall) + " notices, floor met " + (txMet1 ? "yes" : "no") + ")");
    // Rebuilds do not say it again: two more rebuilds of the same pair leave one notice.
    if (!txMet1) {
        const Run again = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            plannedPairSetup(st, mp.s1, mp.s2);
            setModcod(st, Modulation::QAM1024, FECRate::Rate_8_9);
            ec.loopback_channel.snr_db = 55.0;
        }, 14.0, {{4.0, [](AudioEngine& e, AppState&) { e.onConfigChanged(); }},
                  {8.0, [](AudioEngine& e, AppState&) { e.onConfigChanged(); }}});
        check(countNotices(again, "The transmit filter removes") == 1,
              "the transmit-floor shortfall is said once across rebuilds (" +
                  std::to_string(countNotices(again, "The transmit filter removes")) + " notices)");
    } else {
        check(false, "this pair's transmit floor is expected to fall short (cyclic prefix 16 stops the filter at 33 taps), "
                     "so the said-once repeat case can run");
    }
    // What matters: the image carrier 2's built filter lands in carrier 1's band stays under what the
    // victim's highest mode needs (R = 48.1 dB for 1024-QAM 8/9), at the accepted gap.
    NeighborTx nb;
    nb.request = req2;
    nb.spacing_hz = req2.subcarrier_spacing_hz;
    const NeighborGapCheck ng = checkNeighborGap(req1, req1.subcarrier_spacing_hz, &nb);
    const double need1 = requiredRejectionDb(hi, 0.0, false);
    std::printf("  image of carrier 2 in carrier 1's band %.1f dB against -%.1f dB needed (rx %.1f, skirt %.1f)\n",
                ng.image_db, need1, ng.rx_db, ng.skirt_db);
    check(ng.image_db <= -need1 + 1e-6,
          "carrier 2's built transmit filter puts an image of " + std::to_string(ng.image_db) +
              " dB in carrier 1's band, under the -" + std::to_string(need1) + " dB 1024-QAM 8/9 needs");
    check(ng.ok, "checkNeighborGap accepts the pair at the accepted gap (" + ng.refusal + ")");
}

// 17c2. While carrier 1 is on the air in a mode that asks more of carrier 2's image, carrier 2 runs a
// filter that gives it: when carrier 2's own change was announced before carrier 1's and lands after it,
// and when carrier 1 passes through the mode on the way to a later pick.
void testFilterWhileChanging(QCoreApplication& app) {
    std::printf("\n=== 17c2. The neighbor's transmit filter while modes change ===\n");
    const int hi  = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
    const int q12 = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    const int q34 = linkModeFor(Modulation::QPSK, FECRate::Rate_3_4);
    // A gap at which every pair of modes below is accepted.
    CarrierSpec s1, s2;
    double floor_b = 0.0, floor_low = 0.0;
    for (int g = 0; g <= 160 && floor_b == 0.0; ++g) {
        const double lo_b = 9600.0 + g * 93.75;
        const auto floorWith = [&](std::vector<int> one, std::vector<int> two) {
            s1 = mixedSpec(2400.0, 9600.0, q12);
            s2 = mixedSpec(lo_b, lo_b + 7000.0, q12);
            s1.modes = std::move(one);
            s2.modes = std::move(two);
            std::vector<CarrierPlan> plans = {withReceiverPullIn(derivePlan(48000, s1)),
                                              withReceiverPullIn(derivePlan(48000, s2))};
            return plans[0].ok && plans[1].ok && validateCarriersCapped(plans, {}, {}).empty()
                       ? plans[1].tx_image_floor_db : 0.0;
        };
        bool all = true;
        for (const std::vector<int>& m1 : {std::vector<int>{q12}, {q34}, {hi}, {q12, q34}, {q12, hi}, {hi, q34}})
            for (const std::vector<int>& m2 : {std::vector<int>{q12}, {q34}, {q12, q34}})
                all = all && floorWith(m1, m2) > 0.0;
        if (!all) continue;
        floor_low = floorWith({q12}, {q12, q34});
        floor_b = floorWith({hi, q12, q34}, {q12, q34});
    }
    check(floor_b > floor_low + 1.0, "carrier 2 owes the denser mode more: " + std::to_string(floor_b) +
                                         " dB, else " + std::to_string(floor_low));
    if (floor_b <= 0.0) return;
    const auto one = [](Modulation m, FECRate f) {
        return [=](AudioEngine& e, AppState& st) {
            {
                std::lock_guard<std::mutex> lk(st.mtx);
                setModcod(st, m, f);
            }
            e.onConfigChanged();
        };
    };
    const auto two = [](Modulation m, FECRate f) {
        return [=](AudioEngine& e, AppState& st) {
            {
                std::lock_guard<std::mutex> lk(st.mtx);
                st.carrier2.ofdm.modulation = m;
                st.carrier2.frame.fec_rate = f;
            }
            e.onConfigChanged();
        };
    };
    // `then` is done as soon as listeners have been told of the denser mode, when it can no
    // longer be taken back.
    struct Case { const char* name; std::vector<Step> steps; std::function<void(AudioEngine&, AppState&)> then; int last1, last2; };
    const Case cases[] = {
        {"carrier 2's change waits while carrier 1 changes",
         {{5.0, two(Modulation::QPSK, FECRate::Rate_3_4)}, {8.0, one(Modulation::QAM1024, FECRate::Rate_8_9)}}, {}, hi, q34},
        {"carrier 1 passes through the denser mode",
         {{5.0, one(Modulation::QAM1024, FECRate::Rate_8_9)}}, one(Modulation::QPSK, FECRate::Rate_3_4), q34, q12}};
    for (const Case& c : cases) {
        // Each change may take two superframes to come, the second behind the first.
        constexpr double kSeconds = 170.0;
        std::vector<Step> steps = c.steps;
        double least = 1e9;
        int in_hi = 0;
        bool then_done = false;
        for (double t = 9.0; t < kSeconds; t += 0.5)
            steps.push_back({t, [&](AudioEngine& e, AppState& st) {
                const ModemStats now = snapshot(st).stats;
                if (c.then && !then_done && now.change_mode == hi) {
                    then_done = true;
                    c.then(e, st);
                }
                if (now.rx_mode != hi) return;
                ++in_hi;
                least = std::min(least, e.txImageAskedDb(1));
            }});
        uint64_t builds = 0;
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            plannedPairSetup(st, s1, s2);
            // One preamble for all three modes, so that no change needs a restart.
            st.frame.profile_long_syms = st.carrier2.frame.profile_long_syms = 8;
            ec.loopback_channel.snr_db = 55.0;
        }, kSeconds, steps, [&](AudioEngine& e) { builds = e.dspBuildCount(); });
        const ModemStats& a = r.end.stats;
        const ModemStats& b = r.end.status.carrier2.stats;
        std::printf("  %s: heard in the denser mode %d times, least floor asked %.2f dB, builds %llu; %s; %s\n", c.name,
                    in_hi, least, static_cast<unsigned long long>(builds), counts(a).c_str(), counts(b).c_str());
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(builds == 1 && a.rx_mode == c.last1 && b.rx_mode == c.last2,
              std::string(c.name) + ": both changes are made without a restart");
        check(in_hi >= 5 && least >= floor_b - 0.01,
              std::string(c.name) + ": the filter asked for is " + std::to_string(least) + " dB, the plan's floor " +
                  std::to_string(floor_b));
    }
}

// 17d. Unequal transmit levels. A carrier's configured output level is its
// injection in percent; the engine's start check and the configuration check read
// the same levels from it (carrierTxLevelsDb), so the weaker carrier is judged
// against the louder neighbor in both, and they say the same thing.
void testUnequalLevels(QCoreApplication& app) {
    std::printf("\n=== 17d. Unequal transmit levels reach the planner, in the engine and in the configuration check ===\n");
    const int hi = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
    const int lo = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    const MixedPair eq = findMixedPair(hi, lo, {});
    check(eq.found, "equal levels: the pair is accepted at some gap");
    if (!eq.found) return;
    const double inj1 = 10.0, inj2 = 40.0;   // carrier 2 is 12.04 dB louder
    const std::vector<double> lv = carrierTxLevelsDb({inj1, inj2});
    check(lv.size() == 2 && std::fabs((lv[1] - lv[0]) - 20.0 * std::log10(inj2 / inj1)) < 1e-9,
          "the levels are the injections' ratio in dB");
    check(carrierTxLevelsDb({inj1, 0.0}).empty() && carrierTxLevelsDb({inj1}).empty(),
          "a carrier without an injection leaves the levels unstated");
    std::vector<CarrierPlan> plans = eq.plans;
    const std::string planner = validateCarriersCapped(plans, {}, lv);
    std::printf("  the pair at the equal-level gap (%d spacings), carrier 2 at +12 dB: '%s'\n", eq.gap,
                planner.c_str());
    check(!planner.empty(), "the planner refuses the louder neighbor at the gap that was enough at equal levels");
    AppState st;
    plannedPairSetup(st, eq.s1, eq.s2);
    setModcod(st, Modulation::QAM1024, FECRate::Rate_8_9);
    st.carrier1_injection_percent = inj1;
    st.carrier2.injection_percent = inj2;
    const std::string cfg = carriersProblem(st);
    check(cfg == planner, "the configuration check says what the planner says ('" + cfg + "')");
    const Run r = runEngine(app, [&](AppState& s, AudioEngineConfig& ec) {
        plannedPairSetup(s, eq.s1, eq.s2);
        setModcod(s, Modulation::QAM1024, FECRate::Rate_8_9);
        s.carrier1_injection_percent = inj1;
        s.carrier2.injection_percent = inj2;
        ec.loopback_channel.snr_db = 45.0;
    }, 4.0, {});
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    check(secondRefused(r, planner), "the engine refuses carrier 2 with the planner's sentence");
    check(r.end.stats.frames_tx == 0,
          "carrier 1 waits for its level's reference (" + counts(r.end.stats) + ")");
    st.carrier1_injection_percent = 0.0;
    st.carrier2.injection_percent = 0.0;
    check(carriersProblem(st).empty(), "without injections (levels equal) the configuration check accepts the same pair");
}

// 17d, at the close gap.
void testUnequalLevelsClose(QCoreApplication& app) {
    std::printf("\n=== 17d. Unequal transmit levels at a close gap ===\n");
    const int lo = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);

    // The QPSK 1/2 pair at the closest gap found for it, with carrier 2 6 dB louder: the planner,
    // the configuration check, and the engine give one answer.
    double gap = 0.0;
    int top_mode = -1;
    if (!findCloseNeighborGap(gap, top_mode)) {
        check(false, "the planner refuses the densest mode at some gap");
        return;
    }
    CarrierSpec a = realBand(5000.0, 10000.0), b = realBand(10000.0 + gap, 15000.0 + gap);
    a.modes = {lo};
    b.modes = {lo};
    std::vector<CarrierPlan> cp = {withReceiverPullIn(derivePlan(48000, a)), withReceiverPullIn(derivePlan(48000, b))};
    const std::vector<double> lv2 = carrierTxLevelsDb({10.0, 20.0});
    const std::string louder = validateCarriersCapped(cp, {}, lv2);
    std::printf("  carrier 2 at +6 dB, gap %.2f Hz: %s\n", gap, louder.empty() ? "accepted" : louder.c_str());
    AppState st2;
    plannedPairSetup(st2, realBand(5000.0, 10000.0), realBand(10000.0 + gap, 15000.0 + gap));
    st2.carrier1_injection_percent = 10.0;
    st2.carrier2.injection_percent = 20.0;
    const Run r2 = runEngine(app, [&](AppState& s, AudioEngineConfig& ec) {
        plannedPairSetup(s, realBand(5000.0, 10000.0), realBand(10000.0 + gap, 15000.0 + gap));
        s.carrier1_injection_percent = 10.0;
        s.carrier2.injection_percent = 20.0;
        ec.loopback_channel.snr_db = 40.0;
    }, 4.0, {});
    for (const auto& n : r2.notices) std::printf("    notice: %s\n", n.c_str());
    const std::string fixed = carriersProblem(st2);
    if (fixed.empty())
        check(refusals(r2) == 0 && r2.end.stats.frames_tx > 0,
              "the configured modes pass the check, and the engine transmits them");
    else
        check(secondRefused(r2, fixed), "the engine refuses carrier 2 with the configuration check's sentence");
}

// 17e. The I/Q image rejection, the pair's DC cutoff, and the keep-out levels reach the engine's
// start check and the receive filter's request: the engine and the configuration check say the
// same thing, and the filter is asked what the plan judged.

CarrierSpec iqBandStated(double lo, double hi, double irr_db = 0.0) {
    CarrierSpec s;
    s.segments.push_back({lo, hi});
    s.subcarrier_spacing_hz = 93.75;
    s.cp_duration_s = 0.004;
    s.route = CarrierRoute::IQPair;
    if (irr_db > 0.0) s.iq_image_rejection_db = irr_db;
    return s;
}

// Two I/Q carriers on a 48 kHz device: both receive on pair (0,1) when `shared_rx`, otherwise carrier 2 on (2,3).
void iqPairStatedSetup(AppState& st, const CarrierSpec& s1, const CarrierSpec& s2, Modulation m, FECRate f,
                       bool shared_rx) {
    plannedPairSetup(st, s1, s2);
    setModcod(st, m, f);
    st.carrier2.ofdm.modulation = m;
    st.carrier2.frame.fec_rate = f;
    routingCounts(st, shared_rx ? 2 : 4, 4);
    st.carrier1_tx_route = iqRoute(0, 1);
    st.carrier1_rx_route = iqRoute(0, 1);
    st.carrier2.tx_route = iqRoute(2, 3);
    st.carrier2.rx_route = shared_rx ? iqRoute(0, 1) : iqRoute(2, 3);
}

void testImageDcAndKeepOutLevels(QCoreApplication& app) {
    std::printf("\n=== 17e. I/Q image rejection, pair DC cutoff, and keep-out levels in the engine ===\n");
    // ---- the image: a mirrored pair at 4096-QAM 9/10 ----
    {
        const auto setupAt = [](double irr) {
            return [irr](AppState& s, AudioEngineConfig& ec) {
                iqPairStatedSetup(s, iqBandStated(-8000, -2000, irr), iqBandStated(2000, 8000, irr),
                                  Modulation::QAM4096, FECRate::Rate_9_10, true);
                ec.loopback_channel.snr_db = 45.0;
            };
        };
        AppState st;
        AudioEngineConfig ec0;
        setupAt(0.0)(st, ec0);
        const std::string cfg = carriersProblem(st);
        std::printf("  mirrored 4096-QAM 9/10, default image rejection: '%s'\n", cfg.c_str());
        check(cfg.find("I/Q image") != std::string::npos, "the configuration check refuses with the image sentence");
        const Run r = runEngine(app, setupAt(0.0), 3.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(secondRefused(r, cfg), "the engine refuses carrier 2 with the configuration check's sentence");
        check(r.end.stats.frames_tx > 0, "carrier 1 transmits (" + counts(r.end.stats) + ")");

        AppState st58;
        setupAt(58.0)(st58, ec0);
        check(carriersProblem(st58).empty(), "58 dB stated: the configuration check accepts the pair");
        const Run r58 = runEngine(app, setupAt(58.0), 3.0, {});
        for (const auto& n : r58.notices) std::printf("    notice: %s\n", n.c_str());
        check(refusals(r58) == 0,
              "58 dB stated: the engine starts the pair without a refusal");
        check(r58.end.stats.frames_tx > 0, "58 dB stated: the pair transmits (" + counts(r58.end.stats) + ")");
        // The router's balance estimate needs about a minute to reach what 4096-QAM 9/10 asks
        // of the mirrored image: the engine says so once per carrier and holds nothing back.
        check(countNotices(r58, "balance estimate reaches that only after") == 2,
              "58 dB stated: one start notice for each of the two fixed mirrored carriers about the settling time");
    }

    // ---- the balance estimate's settling time and the start notices that follow from it ----
    {
        // The planner's table is a step function (the worst figure the estimate had from that second
        // on): 38.0 dB at 2 s, so 37.0 and 38.0 are met at once. The highest figure measured is 55.2 dB.
        check(AudioEngine::iqBalanceSettleSeconds(37.0) == 0.0 && AudioEngine::iqBalanceSettleSeconds(38.0) == 0.0 &&
                  AudioEngine::iqBalanceSettleSeconds(38.5) > 0.0,
              "a requirement at the estimate's figure after two seconds is met at once, and one above it is not");
        check(AudioEngine::iqBalanceSettleSeconds(55.2) > 0.0 && AudioEngine::iqBalanceSettleSeconds(55.3) < 0.0 &&
                  AudioEngine::iqBalanceSettleSeconds(59.0) < 0.0,
              "beyond starts above 55.2 dB, the highest figure measured: no settling time");
        double prev = 0.0;
        bool rising = true;
        for (double db = 39.0; db <= 55.2 + 1e-9; db += 0.5) {
            const double t = AudioEngine::iqBalanceSettleSeconds(db);
            rising = rising && t >= prev && AudioEngine::iqBalanceReachedDb(t) >= db;
            prev = t;
        }
        check(rising, "the settling time rises with the requirement and the figure reached at it is at least the requirement");
        check(AudioEngine::iqBalanceReachedDb(AudioEngine::iqBalanceSettleSeconds(55.2)) >= 55.2 &&
                  AudioEngine::iqBalanceSettleSeconds(55.2) == gw::iqBalanceSettleSeconds(55.2),
              "the engine's balance figures are the planner's");
        const int hi = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
        const int lo = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
        const auto planOf = [&](double a, double b, int mode) {
            CarrierSpec s = iqBandStated(a, b, 70.0);
            s.modes = {mode};
            const CarrierPlan p = derivePlan(48000, s);
            return p;
        };
        const CarrierPlan m1 = planOf(-8000, -2000, hi), m2 = planOf(2000, 8000, hi);
        const CarrierPlan l1 = planOf(-8000, -2000, lo);
        check(m1.ok && m2.ok && l1.ok, "the unit plans derive");
        const auto n_hi = AudioEngine::iqBalanceStartNotices({m1, m2}, {0, 0}, {0.0, 0.0});
        std::printf("  mirrored pair at 1024-QAM 8/9: '%s'\n", n_hi.empty() ? "" : n_hi[0].c_str());
        check(n_hi.size() == 2 && !n_hi[0].empty() && !n_hi[1].empty() &&
                  n_hi[0].find("Carrier 1") == 0 && n_hi[0].find("the mirror of carrier 2") != std::string::npos &&
                  n_hi[0].find("seconds of signal") != std::string::npos,
              "a fixed mirrored pair at 1024-QAM 8/9 gets a notice naming the carrier, the mirror, and the seconds");
        // The notice and the validator share one geometry (iqImageSourcePowerRel): the figure the
        // notice says the image has to be down by is the one the validator refuses a stated pair
        // rejection under and accepts at.
        {
            double need = 0.0;
            const size_t at = n_hi.empty() ? std::string::npos : n_hi[0].find("has to be ");
            const bool parsed = at != std::string::npos &&
                                std::sscanf(n_hi[0].c_str() + at, "has to be %lf dB", &need) == 1;
            check(parsed, "the notice states the rejection its carrier needs");
            if (parsed) {
                const auto stated = [&](double irr) {
                    const auto mk = [&](double a, double b) {
                        CarrierSpec s = iqBandStated(a, b, irr);
                        s.modes = {hi};
                        return derivePlan(48000, s);
                    };
                    std::vector<CarrierPlan> pl = {mk(-8000, -2000), mk(2000, 8000)};
                    return validateCarriersCapped(pl, {0, 0}, {0.0, 0.0});
                };
                const std::string under = stated(need - 0.5), over = stated(need + 0.5);
                std::printf("  notice says %.1f dB; validator at %.1f dB: '%s'; at %.1f dB: '%s'\n", need,
                            need - 0.5, under.c_str(), need + 0.5, over.c_str());
                check(!under.empty() && under.find("mirror of carrier") != std::string::npos,
                      "the validator refuses the pair half a dB under the figure the notice states, naming the mirror");
                check(over.empty(), "the validator accepts the pair half a dB over it");
            }
        }
        const auto n_sep = AudioEngine::iqBalanceStartNotices({m1, m2}, {0, 1}, {0.0, 0.0});
        check(n_sep[0].empty() && n_sep[1].empty(), "carriers on different pairs mirror nothing: no notice");
        const auto n_lo = AudioEngine::iqBalanceStartNotices({l1, planOf(2000, 8000, lo)}, {0, 0}, {0.0, 0.0});
        check(n_lo[0].empty() && n_lo[1].empty(), "QPSK 1/2 needs less than the estimate has at once: no notice");
    }

    // ---- the same two channels in the opposite order are refused by the routing rule, whatever the bands ----
    {
        const char* kSwapped = "Carriers 1 and 2 share channel 0 but not the same I/Q pair.";
        AppState st;
        iqPairStatedSetup(st, iqBandStated(-8000, -2000, 40.0), iqBandStated(2000, 8000, 40.0), Modulation::QAM1024,
                          FECRate::Rate_8_9, true);
        st.carrier2.rx_route = iqRoute(1, 0);
        st.carrier2.tx_route = iqRoute(2, 3);
        const std::string swapped = carriersProblem(st);
        std::printf("  swapped, overlapping bands: '%s'\n", swapped.c_str());
        check(swapped == kSwapped, "the same two channels swapped are refused with the router's sentence (bands overlapping)");
        AppState st2;
        iqPairStatedSetup(st2, iqBandStated(-8000, -2000, 40.0), iqBandStated(12000, 18000, 40.0), Modulation::QAM1024,
                          FECRate::Rate_8_9, true);
        st2.carrier2.rx_route = iqRoute(1, 0);
        st2.carrier2.tx_route = iqRoute(2, 3);
        const std::string far = carriersProblem(st2);
        std::printf("  swapped, bands far apart: '%s'\n", far.c_str());
        check(far == kSwapped, "swapped, with the bands far apart: refused the same way");
        st2.carrier2.rx_route = iqRoute(0, 1);
        check(carriersProblem(st2) != kSwapped, "the same two channels in the same order are not refused for their order");
    }

    // ---- a mirrored QPSK 1/2 pair at the default image rejection runs ----
    {
        AppState st;
        iqPairStatedSetup(st, iqBandStated(-8000, -2000), iqBandStated(2000, 8000), Modulation::QPSK,
                          FECRate::Rate_1_2, true);
        const std::string cfg = carriersProblem(st);
        check(cfg.empty(), "mirrored QPSK 1/2 pair: the configuration check accepts it (" + cfg + ")");
        const Run r = runEngine(app, [&](AppState& s, AudioEngineConfig& ec) {
            iqPairStatedSetup(s, iqBandStated(-8000, -2000), iqBandStated(2000, 8000), Modulation::QPSK,
                              FECRate::Rate_1_2, true);
            ec.loopback_channel.snr_db = 40.0;
        }, 3.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(refusals(r) == 0 && r.end.stats.frames_tx > 0,
              "the engine transmits the configured QPSK 1/2 pair");
    }

    // ---- the pair's DC cutoff: a one-sided carrier far from 0 Hz on a pair with one just under 0 Hz ----
    {
        bool found = false;
        double fh = 0.0, fl = 0.0;
        Modulation fm = Modulation::QAM1024;
        FECRate ff = FECRate::Rate_8_9;
        std::string shared_says;
        for (double hi1 = -100.0; hi1 >= -700.0 && !found; hi1 -= 100.0)
            for (double lo = 3000.0; lo <= 7000.0 && !found; lo += 1000.0)
                for (const Modulation m : {Modulation::QAM1024, Modulation::QAM4096}) {
                    const FECRate f = m == Modulation::QAM4096 ? FECRate::Rate_9_10 : FECRate::Rate_8_9;
                    AppState st;
                    iqPairStatedSetup(st, iqBandStated(hi1 - 6000.0, hi1), iqBandStated(lo, lo + 6000.0), m, f, true);
                    st.carrier1_injection_percent = 100.0;
                    st.carrier2.injection_percent = 5.0;
                    const std::string shared = carriersProblem(st);
                    st.carrier2.rx_route = iqRoute(2, 3);
                    routingCounts(st, 4, 4);
                    const std::string apart = carriersProblem(st);
                    if (!shared.empty() && apart.empty()) {
                        found = true; fh = hi1; fl = lo; fm = m; ff = f; shared_says = shared;
                    }
                }
        check(found, "a position exists where the pair's DC cutoff refuses what two separate pairs accept");
        if (found) {
            std::printf("  carrier 1 ends at %.0f Hz, carrier 2 starts at %.0f Hz: shared pair refused: '%s'\n", fh, fl,
                        shared_says.c_str());
            const Run shared = runEngine(app, [&](AppState& s, AudioEngineConfig& ec) {
                iqPairStatedSetup(s, iqBandStated(fh - 6000.0, fh), iqBandStated(fl, fl + 6000.0), fm, ff, true);
                s.carrier1_injection_percent = 100.0;
                s.carrier2.injection_percent = 5.0;
                ec.loopback_channel.snr_db = 45.0;
            }, 3.0, {});
            check(secondRefused(shared, shared_says),
                  "shared pair: the engine refuses carrier 2 with the configuration check's sentence");
            const Run apart = runEngine(app, [&](AppState& s, AudioEngineConfig& ec) {
                iqPairStatedSetup(s, iqBandStated(fh - 6000.0, fh), iqBandStated(fl, fl + 6000.0), fm, ff, false);
                s.carrier1_injection_percent = 100.0;
                s.carrier2.injection_percent = 5.0;
                ec.loopback_channel.snr_db = 45.0;
            }, 3.0, {});
            check(refusals(apart) == 0,
                  "separate pairs: the engine starts the same two carriers");
        }
    }

    // ---- a stated keep-out level reaches the receive filter's request ----
    {
        const int top = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
        const auto fineBand = [](double lo, double hi) {
            CarrierSpec s;
            s.segments.push_back({lo, hi});
            s.subcarrier_spacing_hz = 46.875;
            s.cp_duration_s = 0.0105;
            s.route = CarrierRoute::RealIF;
            return s;
        };
        const auto build = [&](AppState& s, double gap, double level) {
            CarrierSpec a = fineBand(12000.0, 18000.0);
            a.keep_out.push_back({18000.0 + gap, 18000.0 + gap + 500.0});
            if (std::isfinite(level)) a.keep_out_level_db = {level};
            plannedPairSetup(s, a, fineBand(1000.0, 5000.0));
            setModcod(s, Modulation::QAM1024, FECRate::Rate_8_9);
        };
        double gap = -1.0;
        for (double g = 300.0; g <= 5000.0 && gap < 0.0; g += 300.0) {
            AppState probe;
            CarrierSpec a = fineBand(12000.0, 18000.0);
            a.keep_out.push_back({18000.0 + g, 18000.0 + g + 500.0});
            if (!derivePlan(48000, a).ok) continue;
            build(probe, g, -20.0);
            if (carriersProblem(probe).empty()) gap = g;
        }
        check(gap > 0.0, "a keep-out distance exists where a keep-out 20 dB under the carrier is accepted");
        if (gap > 0.0) {
            // What the receive filter is asked of the keep-out while it searches, and once it hears a mode
            // (4 s after the start here, in frames of 1 s).
            struct Asked { bool started = false; double searching = 0.0, heard = 0.0; int mode = -1; };
            const auto ask = [&](double level) {
                Asked a;
                const Run r = runEngine(app, [&](AppState& s, AudioEngineConfig& ec) {
                    build(s, gap, level);
                    ec.loopback_channel.snr_db = 45.0;
                }, 10.0, {{0.05, [&](AudioEngine& e, AppState&) { a.searching = e.rxKeepOutRejectionDb(0); }}},
                [&](AudioEngine& e) { a.heard = e.rxKeepOutRejectionDb(0); a.mode = e.rxFilterMode(0); });
                for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
                a.started = refusals(r) == 0;
                return a;
            };
            const Asked req = ask(-20.0);
            std::printf("  keep-out %.0f Hz above carrier 1's band, stated 20 dB under it: filter asked %.2f dB while "
                        "searching, %.2f dB for mode %d\n", gap, req.searching, req.heard, req.mode);
            check(req.started && req.searching > 0.0, "carrier 1 starts and its filter keeps the keep-out out");
            check(req.searching >= requiredRejectionDb(top, -20.0, true) - 1e-9,
                  "while searching the filter is asked at least what the mode sent needs");
            check(req.mode == top && std::fabs(req.heard - requiredRejectionDb(top, -20.0, true)) < 1e-9,
                  "locked, it is asked the rejection of the mode heard plus the stated level (no 30 dB floor)");
            // A mode change while running. What the operator chose does not count, only what the listener
            // hears: the old mode, then the announcement, a minute ahead. The time of day places a
            // transmission in its superframe, so the announcement comes within two of them.
            {
                struct { double db = 0.0; int mode = -1; } before, chosen, told;
                const auto note = [](AudioEngine& e, auto& n) {
                    n.db   = e.rxKeepOutRejectionDb(0);
                    n.mode = e.rxFilterMode(0);
                };
                const int lo = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
                const int hi = linkModeFor(Modulation::QAM16, FECRate::Rate_3_4);
                std::vector<Step> steps{{15.0, [&](AudioEngine& e, AppState& s) {
                    note(e, before);
                    { std::lock_guard<std::mutex> lk(s.mtx); setModcod(s, Modulation::QAM16, FECRate::Rate_3_4); }
                    e.onConfigChanged();
                    note(e, chosen);
                }}};
                for (double t = 15.5; t < 160.0; t += 0.5)
                    steps.push_back({t, [&](AudioEngine& e, AppState& s) {
                        const ModemStats now = snapshot(s).stats;
                        if (now.rx_mode != lo) return;
                        if (now.change_mode != hi) note(e, chosen);
                        else if (told.mode < 0) note(e, told);
                    }});
                (void)runEngine(app, [&](AppState& s, AudioEngineConfig& ec) {
                    build(s, gap, -5.0);
                    setModcod(s, Modulation::QPSK, FECRate::Rate_1_2);
                    ec.loopback_channel.snr_db = 45.0;
                }, 160.0, steps);
                std::printf("  keep-out asked %.2f dB in QPSK 1/2, %.2f dB with 16-QAM 3/4 chosen, %.2f dB with it announced\n",
                            before.db, chosen.db, told.db);
                check(before.mode == lo && std::fabs(before.db - requiredRejectionDb(lo, -5.0, true)) < 1e-9,
                      "the filter serves the mode heard");
                check(chosen.mode == lo && chosen.db == before.db, "a mode chosen here does not change it");
                check(told.mode == hi && std::fabs(told.db - requiredRejectionDb(hi, -5.0, true)) < 1e-9 &&
                          told.db > before.db + 1.0,
                      "a mode that asks more is served from its announcement on");
            }
            AppState pr;
            build(pr, gap, std::nan(""));
            if (carriersProblem(pr).empty()) {
                const Asked req0 = ask(std::nan(""));
                check(req0.started && req0.mode == top &&
                          std::fabs(req0.heard - requiredRejectionDb(top, std::nan(""), true)) < 1e-9 &&
                          req0.heard > req.heard + 1.0,
                      "unstated: the filter is asked the rejection of the mode heard and not below 30 dB, more than at -20 dB");
            } else {
                std::printf("  the same keep-out unstated is refused by the plan, so the unstated request is not observed\n");
            }
        }
    }
}

// 17i. The same two channels read in the opposite order are refused by the routing rule (two I/Q
// carriers share a pair or use disjoint pairs), and a transmit filter length set by hand reaches the
// plan. Carrier 1 on (0,1) at -8 to -2 kHz, carrier 2 receiving on (1,0) at 12 to 18 kHz: the
// configuration check refuses the pair with the router's sentence, and the engine, started on it,
// says the same once and transmits nothing.
void testMirroredPairAndForcedTaps(QCoreApplication& app) {
    std::printf("\n=== 17i. Mirrored pair, and a transmit filter length set by hand ===\n");
    {
        const auto setup = [](AppState& st, AudioEngineConfig& ec) {
            iqPairStatedSetup(st, iqBandStated(-8000, -2000), iqBandStated(12000, 18000), Modulation::QPSK,
                              FECRate::Rate_1_2, true);
            st.carrier2.rx_route = iqRoute(1, 0);
            ec.loopback_channel.snr_db = 40.0;
        };
        AppState st;
        AudioEngineConfig ec0;
        setup(st, ec0);
        check(carriersProblem(st) == "Carriers 1 and 2 share channel 0 but not the same I/Q pair.",
              "the configuration check refuses the swapped pair: " + carriersProblem(st));
        const Run r = runEngine(app, setup, 3.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "share channel 0 but not the same I/Q pair") == 1 && r.end.stats.frames_tx == 0,
              "the engine refuses the swapped pair at start, once, and nothing is transmitted (" +
                  counts(r.end.stats) + ")");
    }
    // ---- a transmit filter length set by hand: carrier 1 (QPSK) beside a 1024-QAM 8/9 carrier 2 ----
    {
        const int hi = linkModeFor(Modulation::QAM1024, FECRate::Rate_8_9);
        const int lo = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
        int gap = -1;
        for (int g = 0; g <= 160 && gap < 0; ++g) {
            const double lo_b = 9600.0 + g * 93.75;
            std::vector<CarrierPlan> plans = {withReceiverPullIn(derivePlan(48000, mixedSpec(2400.0, 9600.0, lo))),
                                              withReceiverPullIn(derivePlan(48000, mixedSpec(lo_b, lo_b + 7000.0, hi)))};
            if (plans[0].ok && plans[1].ok && validateCarriersCapped(plans, {}, {}).empty()) gap = g;
        }
        check(gap >= 0, "the planner accepts QPSK 1/2 beside 1024-QAM 8/9 at some gap");
        if (gap < 0) return;
        const double lo_b = 9600.0 + gap * 93.75;
        const auto setupTaps = [&](size_t taps) {
            return [=](AppState& st, AudioEngineConfig& ec) {
                plannedPairSetup(st, mixedSpec(2400.0, 9600.0, lo), mixedSpec(lo_b, lo_b + 7000.0, hi));
                setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
                st.carrier2.ofdm.modulation = Modulation::QAM1024;
                st.carrier2.frame.fec_rate = FECRate::Rate_8_9;
                st.modem.tx_lpf_taps = taps;
                ec.loopback_channel.snr_db = 55.0;
            };
        };
        AppState st0, st9;
        AudioEngineConfig ec;
        setupTaps(0)(st0, ec);
        setupTaps(9)(st9, ec);
        const std::string auto_says = carriersProblem(st0), hand_says = carriersProblem(st9);
        std::printf("  automatic: '%s'\n  9 taps by hand: '%s'\n", auto_says.c_str(), hand_says.c_str());
        check(auto_says.empty(), "at the smallest gap the automatic filter is accepted");
        check(hand_says.find("set by hand to 9 taps") != std::string::npos,
              "the same pair with carrier 1's transmit filter set to 9 taps is refused at load, naming the length");
        const Run refused = runEngine(app, setupTaps(9), 3.0, {});
        for (const auto& n : refused.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(refused, "set by hand to 9 taps") >= 1 && refused.end.status.carrier2.stats.frames_tx == 0 &&
                  refused.end.stats.frames_tx > 0,
              "and at start, with the same sentence: carrier 1 transmits, carrier 2 is not keyed (" +
                  counts(refused.end.stats) + ")");
    }
}

int main(int argc, char** argv) {
    // The far end's notice is timed by the preambles of the full cadence.
    g_full_cadence = true;
    const Program program{
        {
            {"preamble-floor", testPreambleFloorMode},
            {"profile-from-plan", testFrameProfileFromPlan},
            {"profile-pins", testFrameProfilePins},
            {"farend", testFarEndNotices},
            {"rejected-input", testRejectedInputNotice},
            {"close-neighbor", testCloseNeighbor},
            {"mixed-modes", testMixedModePair},
            {"changing-modes", testFilterWhileChanging},
            {"unequal-levels", testUnequalLevels},
            {"unequal-close", testUnequalLevelsClose},
            {"image-dc", testImageDcAndKeepOutLevels},
            {"mirrored-pair", testMirroredPairAndForcedTaps},
        },
        {
            {"planner", {"preamble-floor", "profile-from-plan", "profile-pins", "farend", "rejected-input", "close-neighbor", "mixed-modes", "changing-modes", "unequal-levels", "unequal-close", "image-dc", "mirrored-pair"}},
            {"frame-profile", {"profile-from-plan", "profile-pins"}},
        }};
    return runProgram(program, argc, argv);
}
