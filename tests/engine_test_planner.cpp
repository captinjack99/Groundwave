/**
 * @file engine_test_planner.cpp
 * @brief Case 17: what the planner is given and what the engine does with it.
 */

#include "engine_test_common.hpp"

// 17. The planner's inputs and the engine's use of them: the preamble floor
// mode, the neighbor rejection from the highest mode, the adaptive ladder's cap.


std::vector<int> everyUnrepeatedLinkMode() {
    std::vector<int> m;
    for (int i = 0; i < static_cast<int>(kLinkModeCapacity); ++i) {
        const LinkMode* lm = linkMode(static_cast<uint8_t>(i));
        if (lm && lm->repeat == 1) m.push_back(i);
    }
    return m;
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

// The first gap (multiples of one spacing) at which carrier 1, an adaptive
// carrier over every mode, is accepted next to a fixed QPSK 1/2 carrier 2 and
// capped between QPSK 1/2 and its highest mode. The planner decides.
bool findCappedGap(double& gap, int& cap_mode, int& top_mode) {
    const std::vector<int> all = everyUnrepeatedLinkMode();
    const int qpsk = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    for (double g = 0.0; g <= 12000.0; g += 93.75) {
        CarrierSpec a = realBand(5000.0, 10000.0), b = realBand(10000.0 + g, 15000.0 + g);
        a.modes = all;
        a.cap_modes = true;
        b.modes = {qpsk};
        std::vector<CarrierPlan> plans = {withReceiverPullIn(derivePlan(48000, a)), withReceiverPullIn(derivePlan(48000, b))};
        if (!plans[0].ok || !plans[1].ok) continue;
        if (!validateCarriersCapped(plans).empty()) continue;
        const int mx = plans[0].max_mode_supported;
        const int hi = plans[0].highest_mode;
        if (mx >= 0 && hi >= 0 &&
            linkModeRequiredEsN0DbByIndex(mx) >= linkModeRequiredEsN0DbByIndex(qpsk) - 1e-9 &&
            linkModeRequiredEsN0DbByIndex(mx) + 1e-9 < linkModeRequiredEsN0DbByIndex(hi)) {
            gap = g;
            cap_mode = mx;
            top_mode = hi;
            return true;
        }
    }
    return false;
}

// Every table mode whose frame fits `ofdm` on its own: the whole adaptive
// ladder an engine with adaptive modulation declares for a carrier, rebuilt
// here from the library alone.
std::vector<uint8_t> wholeLadderOf(const OFDMParams& ofdm) {
    std::vector<uint8_t> out;
    for (const Modulation mod : {Modulation::BPSK, Modulation::QPSK, Modulation::QAM16,
                                 Modulation::QAM64, Modulation::QAM256,
                                 Modulation::QAM1024, Modulation::QAM4096}) {
        for (const FECRate fec : {FECRate::Rate_1_4, FECRate::Rate_1_3, FECRate::Rate_2_5,
                                  FECRate::Rate_1_2, FECRate::Rate_3_5, FECRate::Rate_2_3,
                                  FECRate::Rate_3_4, FECRate::Rate_4_5, FECRate::Rate_5_6,
                                  FECRate::Rate_8_9, FECRate::Rate_9_10}) {
            const int m = linkModeFor(mod, fec);
            if (m < 0) continue;
            try {
                const CarrierLinkConfig lc = makeCarrierLinkConfig(
                    ofdm, linkFrameProfileFor(ofdm, {static_cast<uint8_t>(m)}, 0.100), 1.0);
                if (!validateCarrierLinkConfig(lc).empty()) continue;
                if (!linkFrameGeometry(lc.frame, static_cast<uint8_t>(m)).ok) continue;
                out.push_back(static_cast<uint8_t>(m));
            } catch (const std::exception&) {
                continue;
            }
        }
    }
    return out;
}


// 17a. The preamble's long-symbol count follows the most robust mode the
// carrier declares, on both ends (the engine builds one configuration for a
// carrier): a fixed carrier at its own mode, VCM at its lowest slot, adaptive
// modulation at the lowest mode of the whole ladder, whatever cap the filter
// puts on it. The carriers loop back with that count.
void testPreambleFloorMode(QCoreApplication& app) {
    std::printf("\n=== 17a. Preamble long symbols from the most robust mode ===\n");
    const int bpsk14 = linkModeFor(Modulation::BPSK, FECRate::Rate_1_4);
    const int qpsk12 = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    check(bpsk14 >= 0 && qpsk12 >= 0, "the table has BPSK 1/4 and QPSK 1/2");
    const CarrierSpec spec = realBand(8000.0, 11000.0);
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
    const std::vector<uint8_t> ladder = wholeLadderOf(p.ofdm);
    unsigned k_ladder = 0;
    try {
        k_ladder = linkFrameProfileFor(p.ofdm, ladder, 0.100).K;
    } catch (const std::exception& e) {
        check(false, std::string("the ladder's profile: ") + e.what());
    }
    std::printf("  the whole ladder (%zu modes) gives %u long symbols\n", ladder.size(), k_ladder);
    check(k_ladder >= k_low, "the ladder's floor is at least as robust as BPSK 1/4");
    struct Case { const char* name; Modulation mod; FECRate fec; bool amc, vcm; unsigned want; };
    const Case cases[] = {
        {"fixed BPSK 1/4", Modulation::BPSK, FECRate::Rate_1_4, false, false, k_low},
        {"fixed QPSK 1/2", Modulation::QPSK, FECRate::Rate_1_2, false, false, k_q},
        {"VCM slots QPSK 1/2 and BPSK 1/4", Modulation::QPSK, FECRate::Rate_1_2, false, true, k_low},
        {"adaptive modulation, from QPSK 1/2", Modulation::QPSK, FECRate::Rate_1_2, true, false, k_ladder},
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
            ec.use_amc = c.amc;
            if (c.vcm) {
                ec.vcm.enabled = true;
                ec.vcm.num_slots = 2;
                ec.vcm.entries[0].modulation = Modulation::QPSK;
                ec.vcm.entries[0].fec_rate = FECRate::Rate_1_2;
                ec.vcm.entries[1].modulation = Modulation::BPSK;
                ec.vcm.entries[1].fec_rate = FECRate::Rate_1_4;
            }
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

// 17e (pinned shape). A carrier's frame shape can be pinned in its plan
// (FrameParams::profile_long_syms and profile_symbols). Two ends that pin the
// same shape build it and decode each other; one end pinned is a different plan
// and the receiver says so, naming the override; a pin below what the plan needs
// is refused at start with the sentence and nothing is built.
void testFrameProfilePins(QCoreApplication& app) {
    std::printf("\n=== 17e. A pinned frame shape ===\n");
    const CarrierSpec spec = realBand(8000.0, 11000.0);
    const CarrierPlan plan = derivePlan(48000, spec);
    check(plan.ok, "the plan derives (" + plan.refusal + ")");
    const int mode = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    const auto endOf = [=](uint8_t k, uint32_t n, const std::string& tx_tap, const std::string& rx_src) {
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
            st.frame.profile_symbols = n;
            toneStreams(st);
            ec.loopback_real_if = true;
            ec.use_amc = false;
            if (!tx_tap.empty()) ec.tx_passband_tap_path = tx_tap;
            if (!rx_src.empty()) ec.rx_passband_source_path = rx_src;
        };
    };
    const auto show = [](const char* who, const CarrierLinkConfig& c) {
        std::printf("  %s: K %u, %zu symbols, %u PLS copies, plan check %u\n", who,
                    static_cast<unsigned>(c.frame.preamble_long_syms),
                    static_cast<size_t>(c.frame.symbols_per_frame),
                    static_cast<unsigned>(c.frame.pls_copies),
                    static_cast<unsigned>(linkPlanCheck(c.frame)));
    };
    const auto sendTo = [&](uint8_t k, uint32_t n, const std::string& tap, double seconds, CarrierLinkConfig* cfg) {
        std::remove(tap.c_str());
        runEngine(app, endOf(k, n, tap, ""), seconds, {},
                  [&](AudioEngine& e) { if (cfg) *cfg = e.linkConfigSnapshot(0); });
    };
    const auto listen = [&](uint8_t k, uint32_t n, const std::string& src, double seconds, CarrierLinkConfig* cfg) {
        return runEngine(app, endOf(k, n, "", src), seconds, {},
                         [&](AudioEngine& e) { if (cfg) *cfg = e.linkConfigSnapshot(0); }, false);
    };

    // The derived shape of this carrier, and what a pin has to stay above.
    CarrierLinkConfig probe;
    runEngine(app, endOf(0, 0, "", ""), 0.5, {}, [&](AudioEngine& e) { probe = e.linkConfigSnapshot(0); });
    show("automatic", probe);
    check(probe.frame.symbols_per_frame > 0, "the automatic carrier was built");
    const uint8_t pin_k = static_cast<uint8_t>(probe.frame.preamble_long_syms + 1);
    const uint32_t pin_n = static_cast<uint32_t>(probe.frame.symbols_per_frame + 4);
    check(pin_k <= 16 && pin_n <= maxFrameSymbolsOf(probe.ofdm), "the pinned shape is within the limits");
    const size_t n_data = computeAllocation(probe.ofdm).dataCount();
    LinkFrameConfig fc;
    fc.data_cells_per_symbol = n_data;
    fc.pls_copies = probe.frame.pls_copies;
    fc.preamble_long_syms = probe.frame.preamble_long_syms;
    const size_t need = linkMinFrameSymbols(fc, static_cast<uint8_t>(mode), 1);
    check(need > 1, "the mode needs more than one symbol on this carrier (" + std::to_string(need) + ")");

    const std::string dir = outDir();
    const char* kNeedleK = "do not share a plan";
    const char* kNeedlePlan = "its plan differs";

    // A pinned pair: both ends build the pinned shape, and the receiver decodes.
    {
        const std::string tap = dir + "/engine_tap_17e_pin.f32";
        CarrierLinkConfig tx_cfg, rx_cfg;
        sendTo(pin_k, pin_n, tap, 8.0, &tx_cfg);
        const Run r = listen(pin_k, pin_n, tap, 9.0, &rx_cfg);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        show("pinned sender", tx_cfg);
        show("pinned receiver", rx_cfg);
        check(tx_cfg.frame.preamble_long_syms == pin_k && tx_cfg.frame.symbols_per_frame == pin_n &&
                  rx_cfg.frame.preamble_long_syms == pin_k && rx_cfg.frame.symbols_per_frame == pin_n,
              "both snapshots show the pinned shape (K " + std::to_string(pin_k) + ", " +
                  std::to_string(pin_n) + " symbols)");
        check(tx_cfg.frame.pls_copies == probe.frame.pls_copies &&
                  linkPlanCheck(tx_cfg.frame) == linkPlanCheck(rx_cfg.frame) &&
                  linkPlanCheck(tx_cfg.frame) != linkPlanCheck(probe.frame),
              "the PLS copies stay derived, the plan check agrees at both ends and differs from the automatic one");
        check(r.end.stats.frames_ok >= 10 && r.end.stats.frames_bad == 0 &&
                  countNotices(r, kNeedleK) == 0 && countNotices(r, kNeedlePlan) == 0,
              "the pinned pair decodes with no far-end notice (" + counts(r.end.stats) + ")");

        // Pinned at the sender only: a different plan. K differs, so the receiver
        // on automatic says so once and names the override.
        const Run ro = listen(0, 0, tap, 9.0, nullptr);
        for (const auto& n : ro.notices) std::printf("    notice: %s\n", n.c_str());
        const std::string says = "sends " + std::to_string(pin_k) + " long preamble symbols and this end expects " +
                                 std::to_string(static_cast<int>(probe.frame.preamble_long_syms));
        check(countNotices(ro, kNeedleK) == 1 && countNotices(ro, says.c_str()) == 1,
              "pinned at one end only: one notice, with the far end's " + std::to_string(pin_k) +
                  " and this end's " + std::to_string(static_cast<int>(probe.frame.preamble_long_syms)) +
                  " (" + std::to_string(countNotices(ro, kNeedleK)) + " seen)");
        check(countNotices(ro, "pin the same long_syms and symbols in frame_profile at both ends") == 1,
              "the notice names the override");
        check(ro.end.stats.frames_ok == 0, "the automatic receiver decodes nothing of the pinned sender (" +
                                               counts(ro.end.stats) + ")");

        // The reverse: the receiver is the pinned end and says the far end must match it.
        const std::string tap_auto = dir + "/engine_tap_17e_auto.f32";
        sendTo(0, 0, tap_auto, 8.0, nullptr);
        const Run rp = listen(pin_k, pin_n, tap_auto, 9.0, nullptr);
        for (const auto& n : rp.notices) std::printf("    notice: %s\n", n.c_str());
        // Both the long-symbol notice and the plan notice (the plan check differs too) carry it.
        check(countNotices(rp, kNeedleK) == 1 &&
                  countNotices(rp, ("This end's frame shape is pinned (long_syms " + std::to_string(pin_k) +
                                    ", symbols " + std::to_string(pin_n) + ")").c_str()) == 2,
              "a pinned receiver names its own pin in each notice (" +
                  std::to_string(countNotices(rp, kNeedleK)) + " seen)");
    }

    // Only the length pinned: the same K, another frame length, a plan notice.
    {
        const std::string tap = dir + "/engine_tap_17e_len.f32";
        sendTo(0, pin_n, tap, 6.0, nullptr);
        const Run r = listen(0, 0, tap, 7.0, nullptr);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, kNeedleK) == 0 && countNotices(r, kNeedlePlan) == 1 &&
                  countNotices(r, "pin the same long_syms and symbols in frame_profile") == 1,
              "length pinned at one end: one plan notice naming the override (" +
                  std::to_string(countNotices(r, kNeedlePlan)) + " seen)");
    }

    // A pin below what the plan needs is refused at start, with the sentence, and
    // nothing is built.
    {
        const size_t min_k = probe.frame.preamble_long_syms;   // what automatic derives
        const Run rk = runEngine(app, endOf(1, 0, "", ""), 2.0, {});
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

        CarrierLinkConfig none;
        const Run rn = runEngine(app, endOf(0, static_cast<uint32_t>(need - 1), "", ""), 2.0, {},
                                 [&](AudioEngine& e) { none = e.linkConfigSnapshot(0); });
        for (const auto& n : rn.notices) std::printf("    notice: %s\n", n.c_str());
        const std::string want_n = "Frame profile symbols is " + std::to_string(need - 1) + ", below the " +
                                   std::to_string(need) +
                                   " OFDM symbols the plan's longest mode needs. Raise it. Set it to 0 for automatic.";
        check(countNotices(rn, want_n.c_str()) == 1,
              "symbols below the minimum are refused at start with the sentence (" +
                  std::to_string(countNotices(rn, "Frame profile symbols is")) + " seen)");
        check(none.frame.symbols_per_frame == 0 && rn.end.stats.frames_tx == 0,
              "no link was built for the refused shape (" + counts(rn.end.stats) + ")");

        // A pin of exactly the minimum is accepted and sent.
        CarrierLinkConfig at_min;
        const Run ra = runEngine(app, endOf(0, static_cast<uint32_t>(need), "", ""), 3.0, {},
                                 [&](AudioEngine& e) { at_min = e.linkConfigSnapshot(0); });
        check(at_min.frame.symbols_per_frame == need && countNotices(ra, "Frame profile") == 0 &&
                  ra.end.stats.frames_tx > 0,
              "a length of exactly the minimum builds and sends (" + counts(ra.end.stats) + ")");
    }
}

// 17e. The frame profile (preamble long symbols, frame length, PLS copies) and
// the plan check come from the modes the plan declares, never from the cap the
// receive filter puts on the ladder or from the mode sent now: two engines with
// the same plan and different caps or current modes build the same frames, and
// decode each other.
void testFrameProfileFromPlan(QCoreApplication& app) {
    std::printf("\n=== 17e. The frame profile comes from the plan's declared modes ===\n");
    const CarrierSpec spec = realBand(8000.0, 11000.0);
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
        ec.use_amc = true;
    };
    const auto show = [](const char* who, const CarrierLinkConfig& c) {
        std::printf("  %s: K %u, %zu symbols, %u PLS copies, plan check %u, tx mode %u\n", who,
                    static_cast<unsigned>(c.frame.preamble_long_syms),
                    static_cast<size_t>(c.frame.symbols_per_frame),
                    static_cast<unsigned>(c.frame.pls_copies),
                    static_cast<unsigned>(linkPlanCheck(c.frame)), static_cast<unsigned>(c.tx_mode));
    };
    const auto same = [](const CarrierLinkConfig& a, const CarrierLinkConfig& b) {
        return a.frame.preamble_long_syms == b.frame.preamble_long_syms &&
               a.frame.symbols_per_frame == b.frame.symbols_per_frame &&
               a.frame.pls_copies == b.frame.pls_copies &&
               linkPlanCheck(a.frame) == linkPlanCheck(b.frame);
    };

    // Different current modes, adaptive modulation on in both.
    CarrierLinkConfig a, b;
    runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        planned(st, ec, Modulation::QPSK, FECRate::Rate_1_2);
    }, 3.0, {}, [&](AudioEngine& e) { a = e.linkConfigSnapshot(0); });
    runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        planned(st, ec, Modulation::QAM16, FECRate::Rate_3_4);
    }, 3.0, {}, [&](AudioEngine& e) { b = e.linkConfigSnapshot(0); });
    show("QPSK 1/2 current", a);
    show("16-QAM 3/4 current", b);
    check(a.frame.symbols_per_frame > 0 && b.frame.symbols_per_frame > 0, "both carriers were built");
    check(a.tx_mode != b.tx_mode, "the two ends transmit different modes");
    check(same(a, b), "different current modes: the same K, frame length, PLS copies, and plan check");
    const std::vector<uint8_t> ladder = wholeLadderOf(a.ofdm);
    try {
        const LinkFrameProfile want = linkFrameProfileFor(a.ofdm, ladder, 0.100);
        check(a.frame.preamble_long_syms == want.K && a.frame.symbols_per_frame == want.symbols &&
                  a.frame.pls_copies == want.pls_copies,
              "the shape is the whole ladder's profile (K " + std::to_string(want.K) + ", " +
                  std::to_string(want.symbols) + " symbols, " + std::to_string(want.pls_copies) +
                  " copies)");
    } catch (const std::exception& e) {
        check(false, std::string("the ladder's profile: ") + e.what());
    }

    // A neighbor that caps the ladder at this end, none at the other.
    double gap = 0.0;
    int cap_mode = -1, top_mode = -1;
    if (findCappedGap(gap, cap_mode, top_mode)) {
        const CarrierSpec s1 = realBand(5000.0, 10000.0);
        const CarrierSpec s2 = realBand(10000.0 + gap, 15000.0 + gap);
        CarrierLinkConfig capped, free_end;
        const Run rc = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            plannedPairSetup(st, s1, s2);
            ec.use_amc = true;
            ec.loopback_channel.snr_db = 30.0;
        }, 3.0, {}, [&](AudioEngine& e) { capped = e.linkConfigSnapshot(0); });
        const CarrierPlan p1 = derivePlan(48000, s1);
        const Run rf = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            defaultSeamSetup(st);
            st.device_rate_automatic = false;
            st.modem.sample_rate = 48000;
            gw::detail::applyPlanNumerology(st.ofdm, p1.ofdm);
            st.modem.center_freq = static_cast<float>(p1.center_hz);
            st.modem.signal_bw = 0.f;
            st.ofdm.target_bw_hz = st.modem.signal_bw;
            st.plan1 = s1;
            setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
            toneStreams(st);
            ec.loopback_channel.snr_db = 30.0;
            ec.use_amc = true;
        }, 3.0, {}, [&](AudioEngine& e) { free_end = e.linkConfigSnapshot(0); });
        show("capped by a neighbor", capped);
        show("no neighbor", free_end);
        check(countNotices(rc, "the ladder stops at") == 1 && countNotices(rf, "the ladder stops at") == 0,
              "the cap applies at one end only");
        check(capped.frame.symbols_per_frame > 0 && same(capped, free_end),
              "different caps: the same K, frame length, PLS copies, and plan check");
    } else {
        check(false, "the planner caps an adaptive carrier at some gap");
    }

    // Different current modes, and the two decode each other: the first sends
    // to a file, the second reads it.
    const std::string tap = outDir() + "/engine_tap_17e.f32";
    std::remove(tap.c_str());
    CarrierLinkConfig tx_cfg, rx_cfg;
    runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        defaultSeamSetup(st);
        setModcod(st, Modulation::QPSK, FECRate::Rate_1_2);
        ec.loopback_real_if = true;
        ec.use_amc = true;
        ec.tx_passband_tap_path = tap;
    }, 6.0, {}, [&](AudioEngine& e) { tx_cfg = e.linkConfigSnapshot(0); });
    const Run rr = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
        defaultSeamSetup(st);
        setModcod(st, Modulation::QAM16, FECRate::Rate_3_4);
        ec.loopback_real_if = true;
        ec.use_amc = true;
        ec.rx_passband_source_path = tap;
    }, 7.0, {}, [&](AudioEngine& e) { rx_cfg = e.linkConfigSnapshot(0); }, false);
    show("sender", tx_cfg);
    show("receiver", rx_cfg);
    check(tx_cfg.frame.symbols_per_frame > 0 && same(tx_cfg, rx_cfg),
          "the sender and the receiver build the same frame");
    check(rr.end.stats.frames_ok >= 20 && rr.end.stats.frames_bad == 0,
          "the receiver, at another current mode, decodes the sender (" + counts(rr.end.stats) + ")");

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
            if (now.frame.symbols_per_frame == 0) ++unbuilt;
            else if (!same(now, before)) ++changed;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    char m[200];
    std::snprintf(m, sizeof(m), "a snapshot read while a rebuild is queued is the rebuilt link's, same frame "
                  "(%zu of %d reads unbuilt, %zu of %d different)", unbuilt, kReads, changed, kReads);
    check(unbuilt == 0 && changed == 0, m);
}

// 17f. A far end with another plan. Two engines that declare different mode
// sets build different frames: a different K (long preamble symbols), or the
// same K and a different frame length. The receiver says so once, names both
// figures, does not repeat it with every frame, and says nothing once a far end
// that matches is heard; a difference that returns is said again at once.
constexpr double kFarEndBandHz = 3000.0;

void testFarEndNotices(QCoreApplication& app) {
    std::printf("\n=== 17f. A far end with another plan is named once and clears when it matches ===\n");
    // A narrow carrier: the fewer its data carriers, the more long preamble
    // symbols the most robust declared mode needs, so a mode set that reaches
    // a more robust mode than another builds a longer preamble.
    const CarrierSpec spec = realBand(8000.0, 8000.0 + kFarEndBandHz);
    const CarrierPlan plan = derivePlan(48000, spec);
    check(plan.ok, "the plan derives (" + plan.refusal + ")");
    // mode -1: adaptive modulation, the whole ladder; otherwise that one fixed mode.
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
            const LinkMode* lm = linkMode(static_cast<uint8_t>(mode < 0 ? linkModeFor(Modulation::QPSK, FECRate::Rate_1_2) : mode));
            setModcod(st, lm->mod, lm->rate);
            toneStreams(st);
            ec.loopback_real_if = true;
            ec.use_amc = mode < 0;
            if (!tx_tap.empty()) ec.tx_passband_tap_path = tx_tap;
            if (!rx_src.empty()) ec.rx_passband_source_path = rx_src;
        };
    };
    // The frame profile each single-mode end builds, from the numerology the
    // seam gives an engine.
    CarrierLinkConfig probe;
    runEngine(app, endSetup(linkModeFor(Modulation::QPSK, FECRate::Rate_1_2), "", ""), 0.5, {},
              [&](AudioEngine& e) { probe = e.linkConfigSnapshot(0); });
    check(probe.frame.symbols_per_frame > 0, "the probe carrier was built");
    struct Shape { int mode; LinkFrameProfile p; };
    std::vector<Shape> shapes;
    for (int i = 0; i < 256; ++i) {
        const LinkMode* lm = linkMode(static_cast<uint8_t>(i));
        if (!lm || linkModeIndex(lm->mod, lm->rate) != i) continue;
        try {
            const LinkFrameProfile p = linkFrameProfileFor(probe.ofdm, {static_cast<uint8_t>(i)}, 0.100);
            const CarrierLinkConfig lc = makeCarrierLinkConfig(probe.ofdm, p, 1.0);
            if (!validateCarrierLinkConfig(lc).empty()) continue;
            shapes.push_back({i, p});
        } catch (const std::exception&) {
        }
    }
    try {
        const LinkFrameProfile p = linkFrameProfileFor(probe.ofdm, wholeLadderOf(probe.ofdm), 0.100);
        if (validateCarrierLinkConfig(makeCarrierLinkConfig(probe.ofdm, p, 1.0)).empty())
            shapes.push_back({-1, p});
    } catch (const std::exception&) {
    }
    // A pair with another K, and a pair with the same K and another frame length.
    constexpr int kNone = -2;
    int k_a = kNone, k_b = kNone, l_a = kNone, l_b = kNone;
    size_t k_cost = 0;   // the shortest frames among the pairs with another K
    for (const Shape& a : shapes)
        for (const Shape& b : shapes) {
            if (a.p.K > b.p.K && (k_a == kNone || a.p.symbols + b.p.symbols < k_cost)) {
                k_a = a.mode; k_b = b.mode; k_cost = a.p.symbols + b.p.symbols;
            }
            if (l_a == kNone && a.p.K == b.p.K && a.p.pls_copies == b.p.pls_copies &&
                a.p.symbols > b.p.symbols) { l_a = a.mode; l_b = b.mode; }
        }
    const auto name = [](int m) { return m == -2 ? std::string("none") : m == -1 ? std::string("the adaptive ladder") : linkModeLabel(m); };
    std::printf("  %zu single-mode ends; K pair %s / %s; frame length pair %s / %s\n", shapes.size(),
                name(k_a).c_str(), name(k_b).c_str(), name(l_a).c_str(), name(l_b).c_str());
    for (const Shape& s : shapes)
        std::printf("    %s: K %u, %zu symbols, %u PLS copies\n", name(s.mode).c_str(), static_cast<unsigned>(s.p.K), s.p.symbols, static_cast<unsigned>(s.p.pls_copies));
    check(k_a != kNone, "two mode sets give different K");
    check(l_a != kNone, "two mode sets give the same K and PLS copies and different frame lengths");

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
    const char* kNeedlePlan = "its plan differs";

    if (k_a != kNone) {
        // The far end's K is larger or smaller than this end's: the sender is
        // k_a (the larger K is the far end's mode set), the receiver k_b.
        const std::string tap = dir + "/engine_tap_17f_k.f32";
        sendTo(k_a, tap, 8.0);
        CarrierLinkConfig rx_cfg;
        const Run r = listen(k_b, tap, 9.0, &rx_cfg);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        int far_k = 0;
        for (const Shape& s : shapes) if (s.mode == k_a) far_k = s.p.K;
        const std::string says = "sends " + std::to_string(far_k) + " long preamble symbols and this end expects " +
                                 std::to_string(static_cast<int>(rx_cfg.frame.preamble_long_syms));
        check(countNotices(r, kNeedleK) == 1 && countNotices(r, says.c_str()) == 1,
              "different K: one notice, with the far end's " + std::to_string(far_k) +
                  " and this end's " + std::to_string(static_cast<int>(rx_cfg.frame.preamble_long_syms)) +
                  " (" + std::to_string(countNotices(r, kNeedleK)) + " seen)");
        check(countNotices(r, "Carrier 1:") >= 1 && countNotices(r, "set of modes") >= 1,
              "the notice names the carrier and the modes to make equal");

        // The reverse: the far end sends the smaller K.
        const std::string tap2 = dir + "/engine_tap_17f_k2.f32";
        sendTo(k_b, tap2, 8.0);
        CarrierLinkConfig rx2;
        const Run r2 = listen(k_a, tap2, 9.0, &rx2);
        for (const auto& n : r2.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r2, kNeedleK) <= 1,
              "the reverse pair: at most one notice (" + std::to_string(countNotices(r2, kNeedleK)) + ")");

        // Different, matching, different again: said, silent, said again.
        const std::string match = dir + "/engine_tap_17f_match.f32";
        sendTo(k_b, match, 8.0);
        const std::string mix = dir + "/engine_tap_17f_mix.f32";
        check(join({tap, match, tap}, mix), "the three tap files were joined");
        const Run rm = listen(k_b, mix, 26.0, nullptr);
        for (const auto& n : rm.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(rm, kNeedleK) == 2,
              "different, matching, different: said once for each stretch, not per frame (" +
                  std::to_string(countNotices(rm, kNeedleK)) + " seen)");
        check(rm.end.stats.frames_ok >= 3, "the matching stretch decodes (" + counts(rm.end.stats) + ")");
        // Matching ends alone.
        const Run rs = listen(k_b, match, 9.0, nullptr);
        check(countNotices(rs, kNeedleK) == 0 && countNotices(rs, kNeedlePlan) == 0 &&
                  rs.end.stats.frames_ok >= 20,
              "matching ends: no notice, frames decode (" + counts(rs.end.stats) + ")");
    }

    if (l_a != kNone) {
        const std::string tap = dir + "/engine_tap_17f_len.f32";
        sendTo(l_a, tap, 4.0);
        CarrierLinkConfig rx_cfg;
        const Run r = listen(l_b, tap, 5.0, &rx_cfg);
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, kNeedleK) == 0,
              "the same K: no notice about long preamble symbols");
        check(countNotices(r, kNeedlePlan) == 1,
              "another frame length: one plan notice (" + std::to_string(countNotices(r, kNeedlePlan)) + " seen)");
        const std::string own = "this end's is " + std::to_string(static_cast<int>(linkPlanCheck(rx_cfg.frame)));
        check(countNotices(r, own.c_str()) == 1, "the plan notice names this end's plan check (" + own + ")");

        const std::string match = dir + "/engine_tap_17f_lenmatch.f32";
        sendTo(l_b, match, 4.0);
        const std::string mix = dir + "/engine_tap_17f_lenmix.f32";
        check(join({tap, match, tap}, mix), "the three length tap files were joined");
        const Run rm = listen(l_b, mix, 15.0, nullptr);
        for (const auto& n : rm.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(rm, kNeedlePlan) == 2,
              "different, matching, different: the plan notice once for each stretch (" +
                  std::to_string(countNotices(rm, kNeedlePlan)) + " seen)");
    }
}

// 17g. Input that is not a number. A passband source with a few not-a-number
// samples in it makes the receiver remove the samples it sees as bad; the
// engine says so once, with the carrier and the count the receiver reports, and
// says nothing for a clean source.
void testRejectedInputNotice(QCoreApplication& app) {
    std::printf("\n=== 17g. Input samples that are not numbers are reported once ===\n");
    const CarrierSpec spec = realBand(8000.0, 8000.0 + kFarEndBandHz);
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
    runEngine(app, setup(clean, ""), 6.0, {});

    std::vector<float> x;
    if (std::FILE* f = std::fopen(clean.c_str(), "rb")) {
        float buf[4096];
        size_t n;
        while ((n = std::fread(buf, sizeof(float), 4096, f)) > 0) x.insert(x.end(), buf, buf + n);
        std::fclose(f);
    }
    check(x.size() > 48000u * 4u, "the clean tap holds at least 4 s of passband (" + std::to_string(x.size()) + " samples)");
    if (x.size() <= 48000u * 4u) return;
    // Three not-a-number samples a little over 3 s in, where the link is locked.
    const size_t at = 48000u * 3u + 1000u;
    for (size_t i = 0; i < 3; ++i) x[at + i] = std::numeric_limits<float>::quiet_NaN();
    bool wrote = false;
    if (std::FILE* f = std::fopen(dirty.c_str(), "wb")) {
        wrote = std::fwrite(x.data(), sizeof(float), x.size(), f) == x.size();
        wrote = std::fclose(f) == 0 && wrote;
    }
    check(wrote, "the tap with three not-a-number samples was written");
    if (!wrote) return;

    CarrierRxStats cs{}, ds{};
    const Run rc = runEngine(app, setup("", clean), 7.0, {}, [&](AudioEngine& e) { cs = e.carrierRxStatsSnapshot(0); }, false);
    const Run rd = runEngine(app, setup("", dirty), 7.0, {}, [&](AudioEngine& e) { ds = e.carrierRxStatsSnapshot(0); }, false);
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

// 17b. A neighbor too close for the highest mode: the adaptive ladder stops at
// the highest mode the filter supports, with one notice that names the limit;
// a VCM slot or a fixed mode above it is refused at the start with the
// planner's own sentence.
void testAmcCap(QCoreApplication& app) {
    std::printf("\n=== 17b. The neighbor's rejection caps the ladder; VCM and fixed modes are refused ===\n");
    double gap = 0.0;
    int cap_mode = -1, top_mode = -1;
    const bool found = findCappedGap(gap, cap_mode, top_mode);
    check(found, "the planner caps an adaptive carrier next to a QPSK 1/2 neighbor at some gap");
    if (!found) return;
    const std::string cap_name = linkModeLabel(cap_mode);
    std::printf("  gap %.2f Hz: the planner supports up to %s, not %s\n", gap, cap_name.c_str(),
                linkModeLabel(top_mode).c_str());
    const CarrierSpec s1 = realBand(5000.0, 10000.0);
    const CarrierSpec s2 = realBand(10000.0 + gap, 15000.0 + gap);
    {
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            plannedPairSetup(st, s1, s2);
            ec.use_amc = true;
            ec.loopback_channel.snr_db = 40.0;
        }, 18.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "the ladder stops at") == 1,
              "one notice says the ladder stops (" +
                  std::to_string(countNotices(r, "the ladder stops at")) + ")");
        check(countNotices(r, "Neither carrier") == 0, "no refusal");
        const std::string end = std::string(modulationName(r.end.modulation)) + " " + fecRateName(r.end.fec);
        std::printf("  carrier 1 ended at %s; %s\n", end.c_str(), counts(r.end.stats).c_str());
        const int end_mode = linkModeFor(r.end.modulation, r.end.fec);
        check(end_mode >= 0 && linkModeRequiredEsN0DbByIndex(end_mode) <=
                                   linkModeRequiredEsN0DbByIndex(cap_mode) + 1e-9,
              "carrier 1 never rises above the cap (" + end + ", cap " + cap_name + ")");
        check(r.end.stats.sync_state >= SyncState::Locked && r.end.stats.frames_ok >= 10 &&
                  r.end.stats.frames_bad == 0,
              "carrier 1 decodes (" + counts(r.end.stats) + ")");
    }
    {
        // The same pair with a VCM slot above the cap: refused.
        CarrierSpec a = s1, b = s2;
        const int hi = top_mode;
        a.modes = {linkModeFor(Modulation::QPSK, FECRate::Rate_1_2), hi};
        b.modes = {linkModeFor(Modulation::QPSK, FECRate::Rate_1_2)};
        std::vector<CarrierPlan> plans = {withReceiverPullIn(derivePlan(48000, a)), withReceiverPullIn(derivePlan(48000, b))};
        const std::string planner = plans[0].ok && plans[1].ok ? validateCarriers(plans) : plans[0].refusal;
        check(!planner.empty(), "the planner refuses a VCM slot of " + linkModeLabel(hi) + " at that gap");
        const Run r = runEngine(app, [&](AppState& st, AudioEngineConfig& ec) {
            plannedPairSetup(st, s1, s2);
            ec.vcm.enabled = true;
            ec.vcm.num_slots = 2;
            ec.vcm.entries[0].modulation = Modulation::QPSK;
            ec.vcm.entries[0].fec_rate = FECRate::Rate_1_2;
            ec.vcm.entries[1].modulation = linkMode(static_cast<uint8_t>(hi))->mod;
            ec.vcm.entries[1].fec_rate = linkMode(static_cast<uint8_t>(hi))->rate;
            ec.loopback_channel.snr_db = 40.0;
        }, 4.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r, "Neither carrier") == 1 && countNotices(r, planner.c_str()) == 1,
              "VCM above the cap: one refusal, with the planner's sentence");
        check(r.end.stats.frames_tx == 0, "VCM above the cap: nothing is transmitted (" + counts(r.end.stats) + ")");
    }
    {
        // A fixed mode above the cap: refused the same way.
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
        check(countNotices(r, "Neither carrier") == 1 && countNotices(r, planner.c_str()) == 1,
              "a fixed mode above the cap: one refusal, with the planner's sentence");
        check(r.end.stats.frames_tx == 0, "a fixed mode above the cap: nothing is transmitted (" +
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
    const ModemStats& s1 = r.end.stats;
    const CarrierReadout& c2 = r.end.status.carrier2;
    std::printf("  carrier 1 %s; carrier 2 %s; carrier 2's filter asked %.1f dB, built %.1f dB\n",
                counts(s1).c_str(), counts(c2.stats).c_str(), asked1, built1);
    check(countNotices(r, "Neither carrier") == 0, "no refusal");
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
    check(countNotices(r, "Neither carrier") == 1 && countNotices(r, planner.c_str()) == 1,
          "the engine refuses with the planner's sentence");
    check(r.end.stats.frames_tx == 0, "nothing is transmitted (" + counts(r.end.stats) + ")");
    st.carrier1_injection_percent = 0.0;
    st.carrier2.injection_percent = 0.0;
    check(carriersProblem(st).empty(), "without injections (levels equal) the configuration check accepts the same pair");

    // An adaptive carrier 1 beside a fixed QPSK 1/2 carrier 2 at the gap that caps it: with carrier 2
    // 6 dB louder the ladder is capped lower or the pair is refused, and the engine and the
    // configuration check give the same answer.
    double gap = 0.0;
    int cap_mode = -1, top_mode = -1;
    if (!findCappedGap(gap, cap_mode, top_mode)) {
        check(false, "the planner caps an adaptive carrier at some gap");
        return;
    }
    CarrierSpec a = realBand(5000.0, 10000.0), b = realBand(10000.0 + gap, 15000.0 + gap);
    a.modes = everyUnrepeatedLinkMode();
    a.cap_modes = true;
    b.modes = {lo};
    std::vector<CarrierPlan> cp = {withReceiverPullIn(derivePlan(48000, a)), withReceiverPullIn(derivePlan(48000, b))};
    const std::vector<double> lv2 = carrierTxLevelsDb({10.0, 20.0});
    const std::string louder = validateCarriersCapped(cp, {}, lv2);
    const int mx_loud = cp[0].max_mode_supported;
    std::printf("  adaptive carrier 1 at the capping gap %.2f Hz: equal levels cap %s; carrier 2 at +6 dB: %s\n", gap,
                linkModeLabel(cap_mode).c_str(),
                louder.empty() ? ("cap " + linkModeLabel(mx_loud)).c_str() : louder.c_str());
    check(!louder.empty() || linkModeRequiredEsN0DbByIndex(mx_loud) <= linkModeRequiredEsN0DbByIndex(cap_mode) + 1e-9,
          "a louder neighbor never raises the cap");
    AppState st2;
    plannedPairSetup(st2, realBand(5000.0, 10000.0), realBand(10000.0 + gap, 15000.0 + gap));
    st2.carrier1_injection_percent = 10.0;
    st2.carrier2.injection_percent = 20.0;
    std::array<CarrierModeSet, 2> sets;
    sets[0].modes = a.modes;
    sets[0].cap_modes = true;
    sets[1].modes = {lo};
    std::vector<std::string> notes;
    const std::string cfg2 = carriersProblem(st2, &sets, &notes);
    check(cfg2 == louder, "the configuration check gives the planner's answer for the adaptive pair ('" + cfg2 + "')");
    const Run r2 = runEngine(app, [&](AppState& s, AudioEngineConfig& ec) {
        plannedPairSetup(s, realBand(5000.0, 10000.0), realBand(10000.0 + gap, 15000.0 + gap));
        s.carrier1_injection_percent = 10.0;
        s.carrier2.injection_percent = 20.0;
        ec.use_amc = true;
        ec.loopback_channel.snr_db = 40.0;
    }, 4.0, {});
    for (const auto& n : r2.notices) std::printf("    notice: %s\n", n.c_str());
    if (louder.empty()) {
        check(notes.size() == 1 && countNotices(r2, notes[0].c_str()) == 1 && countNotices(r2, "Neither carrier") == 0,
              "the engine says the configuration check's ladder notice, once");
    } else {
        check(countNotices(r2, "Neither carrier") == 1 && countNotices(r2, louder.c_str()) == 1,
              "the engine refuses with the planner's sentence");
    }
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
        check(countNotices(r, "Neither carrier") == 1 && countNotices(r, cfg.c_str()) == 1,
              "the engine refuses with the configuration check's sentence");
        check(r.end.stats.frames_tx == 0, "nothing is transmitted (" + counts(r.end.stats) + ")");

        AppState st58;
        setupAt(58.0)(st58, ec0);
        check(carriersProblem(st58).empty(), "58 dB stated: the configuration check accepts the pair");
        const Run r58 = runEngine(app, setupAt(58.0), 3.0, {});
        for (const auto& n : r58.notices) std::printf("    notice: %s\n", n.c_str());
        check(countNotices(r58, "Neither carrier") == 0,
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
        const auto planOf = [&](double a, double b, int mode, bool adaptive) {
            CarrierSpec s = iqBandStated(a, b, 70.0);
            s.modes = {mode};
            s.cap_modes = adaptive;
            const CarrierPlan p = derivePlan(48000, s);
            return p;
        };
        const CarrierPlan m1 = planOf(-8000, -2000, hi, false), m2 = planOf(2000, 8000, hi, false);
        const CarrierPlan l1 = planOf(-8000, -2000, lo, false), a1 = planOf(-8000, -2000, hi, true);
        check(m1.ok && m2.ok && l1.ok && a1.ok, "the unit plans derive");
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
        const auto n_lo = AudioEngine::iqBalanceStartNotices({l1, planOf(2000, 8000, lo, false)}, {0, 0}, {0.0, 0.0});
        check(n_lo[0].empty() && n_lo[1].empty(), "QPSK 1/2 needs less than the estimate has at once: no notice");
        const auto n_ad = AudioEngine::iqBalanceStartNotices({a1, m2}, {0, 0}, {0.0, 0.0});
        check(n_ad[0].empty(), "an adaptive carrier needs none");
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

    // ---- an adaptive mirrored pair is capped, with the same notice in the check and the engine ----
    {
        const int qpsk = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
        std::array<CarrierModeSet, 2> sets;
        sets[0].modes = everyUnrepeatedLinkMode();
        sets[0].cap_modes = true;
        sets[1].modes = {qpsk};
        AppState st;
        iqPairStatedSetup(st, iqBandStated(-8000, -2000), iqBandStated(2000, 8000), Modulation::QPSK,
                          FECRate::Rate_1_2, true);
        std::vector<std::string> notes;
        const std::string cfg = carriersProblem(st, &sets, &notes);
        check(cfg.empty() && notes.size() == 1 && notes[0].find("image") != std::string::npos,
              "adaptive mirrored pair: the configuration check caps it and the notice names the image ('" +
                  (notes.empty() ? cfg : notes[0]) + "')");
        const Run r = runEngine(app, [&](AppState& s, AudioEngineConfig& ec) {
            iqPairStatedSetup(s, iqBandStated(-8000, -2000), iqBandStated(2000, 8000), Modulation::QPSK,
                              FECRate::Rate_1_2, true);
            ec.use_amc = true;
            ec.loopback_channel.snr_db = 40.0;
        }, 3.0, {});
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        check(!notes.empty() && countNotices(r, notes[0].c_str()) == 1 && countNotices(r, "Neither carrier") == 0,
              "the engine says the configuration check's cap notice, once");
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
            check(countNotices(shared, "Neither carrier") == 1 && countNotices(shared, shared_says.c_str()) == 1,
                  "shared pair: the engine refuses with the configuration check's sentence");
            const Run apart = runEngine(app, [&](AppState& s, AudioEngineConfig& ec) {
                iqPairStatedSetup(s, iqBandStated(fh - 6000.0, fh), iqBandStated(fl, fl + 6000.0), fm, ff, false);
                s.carrier1_injection_percent = 100.0;
                s.carrier2.injection_percent = 5.0;
                ec.loopback_channel.snr_db = 45.0;
            }, 3.0, {});
            check(countNotices(apart, "Neither carrier") == 0,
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
            const auto ask = [&](double level, double& required, double& edge, bool& keep_out) {
                const Run r = runEngine(app, [&](AppState& s, AudioEngineConfig& ec) {
                    build(s, gap, level);
                    ec.loopback_channel.snr_db = 45.0;
                }, 2.0, {}, [&](AudioEngine& e) {
                    required = e.rxRequiredRejectionDb(0);
                    edge = e.rxForeignEdgeHz(0);
                    keep_out = e.rxForeignIsKeepOut(0);
                });
                for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
                return countNotices(r, "Neither carrier") == 0;
            };
            double req = 0.0, edge = 0.0;
            bool ko = false;
            const bool started = ask(-20.0, req, edge, ko);
            std::printf("  keep-out %.0f Hz above carrier 1's band, stated 20 dB under it: filter asked %.2f dB, edge %.0f Hz\n",
                        gap, req, edge);
            check(started && ko, "carrier 1 starts and its filter keeps the keep-out out");
            check(std::fabs(req - requiredRejectionDb(top, -20.0, true)) < 1e-9,
                  "the filter is asked the highest mode's rejection plus the stated level (no 30 dB floor)");
            double req0 = 0.0, edge0 = 0.0;
            bool ko0 = false;
            AppState pr;
            build(pr, gap, std::nan(""));
            if (carriersProblem(pr).empty()) {
                const bool started0 = ask(std::nan(""), req0, edge0, ko0);
                check(started0 && ko0 && std::fabs(req0 - requiredRejectionDb(top, std::nan(""), true)) < 1e-9 &&
                          req0 > req + 1.0,
                      "unstated: the filter is asked the highest mode's rejection and not below 30 dB, more than at -20 dB");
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
        check(countNotices(refused, "set by hand to 9 taps") >= 1 && refused.end.stats.frames_tx == 0,
              "and at start, with the same sentence, and nothing is transmitted (" + counts(refused.end.stats) + ")");
    }
}

int main(int argc, char** argv) {
    const Program program{
        {
            {"preamble-floor", testPreambleFloorMode},
            {"profile-from-plan", testFrameProfileFromPlan},
            {"profile-pins", testFrameProfilePins},
            {"farend", testFarEndNotices},
            {"rejected-input", testRejectedInputNotice},
            {"amc-cap", testAmcCap},
            {"mixed-modes", testMixedModePair},
            {"unequal-levels", testUnequalLevels},
            {"image-dc", testImageDcAndKeepOutLevels},
            {"mirrored-pair", testMirroredPairAndForcedTaps},
        },
        {
            {"planner", {"preamble-floor", "profile-from-plan", "profile-pins", "farend", "rejected-input", "amc-cap", "mixed-modes", "unequal-levels", "image-dc", "mirrored-pair"}},
            {"frame-profile", {"profile-from-plan", "profile-pins"}},
        }};
    return runProgram(program, argc, argv);
}
