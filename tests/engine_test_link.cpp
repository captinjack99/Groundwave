/**
 * @file engine_test_link.cpp
 * @brief Cases 1 to 8: one link, packet planning, the device rate check, and the real-IF front end.
 */

#include "engine_test_common.hpp"

std::string logSummary(const std::vector<AudioEngine::TxFrameRecord>& log) {
    // "QPSK 1/2 x N, 16-QAM 1/2 x M, ..." in order of appearance.
    std::string out;
    size_t i = 0;
    while (i < log.size()) {
        size_t j = i;
        while (j < log.size() && log[j].modulation == log[i].modulation &&
               log[j].fec == log[i].fec) ++j;
        if (!out.empty()) out += ", ";
        out += std::string(modulationName(log[i].modulation)) + " " +
               fecRateName(log[i].fec) + " x" + std::to_string(j - i);
        i = j;
    }
    return out;
}

size_t countModcod(const std::vector<AudioEngine::TxFrameRecord>& log,
                   Modulation m, FECRate f) {
    size_t n = 0;
    for (const auto& r : log) if (r.modulation == m && r.fec == f) ++n;
    return n;
}

void testSteady(QCoreApplication& app) {
    std::printf("\n=== 1. Steady link, QPSK 1/2 ===\n");
    const Run r = runEngine(app, [](AppState&, AudioEngineConfig&) {}, 12.0, {});
    const ModemStats& s = r.end.stats;
    // 12 s in frames of 0.23 s is 52; the last two can still be on their way.
    check(s.frames_tx >= 45 && s.frames_ok + 2 >= s.frames_tx && s.frames_bad == 0 &&
              s.sync_state >= SyncState::Locked,
          "every frame sent but the last two passes CRC and the link is locked (" +
              counts(s) + ")");
}

// Engine settings handed over while the engine runs, without a configuration
// change, leave the link as it is: it is never re-acquired.
void testSettingsWhileRunning(QCoreApplication& app) {
    std::printf("\n=== 2. Engine settings handed over while running ===\n");
    const auto handOver = [](AudioEngine& e, AppState&) { e.setEngineConfig(e.engineConfig()); };
    const std::vector<Step> steps = {{2.5, handOver}, {5.0, handOver}};
    std::vector<AudioEngine::TxFrameRecord> log;
    uint64_t acq = 0;
    const Run r = runEngine(app, [](AppState&, AudioEngineConfig&) {}, 7.5, steps,
                            [&](AudioEngine& e) {
                                log = e.txFrameLog();
                                acq = e.acquisitionCount();
                            });
    if (r.before_step.size() != steps.size()) {
        check(false, "the scheduled changes ran");
        return;
    }
    const ModemStats& a = r.before_step[0].stats;
    const ModemStats& c = r.end.stats;
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    check(a.frames_ok >= kMinFramesPerWindow && a.frames_bad == 0,
          "uniform QPSK 1/2 before the first hand-over (" + counts(a) + ")");
    std::printf("  transmitted: %s\n", logSummary(log).c_str());
    check(!log.empty() && countModcod(log, Modulation::QPSK, FECRate::Rate_1_2) == log.size(),
          "every frame sent is in the configured mode");
    check(c.frames_ok >= a.frames_ok + 2 * kMinFramesPerWindow && c.frames_bad == 0 &&
              c.sync_state >= SyncState::Locked && acq == 1,
          "the link goes on: every frame decoded, locked, never re-acquired (" + counts(c) + ")");
}

// A change of mode by the user or by the transmitter's override restarts the
// stream. The receiver is not told: it reads the new word at a preamble and moves
// its lock, or, where the preamble is not at the place the count says, tunes in
// again (a preamble interval of 0.9 s and about 1.2 s).
constexpr double kComeBackSeconds = 7.5;

struct Return {
    double             back  = -1.0;   // seconds from the change to the new lock
    uint64_t           acq0  = 0, acq = 0;   // locks made, and moves of a lock
    unsigned long long ok_back = 0, bad_back = 0;
    ModemStats         last;           // at the end of the window
    // Input samples the receiver has taken, at the change and at the end of the
    // window: a receiver that was built again starts from none.
    uint64_t           samples0 = 0, samples = 0;
    double             window = 0.0, fs = 0.0;
    Modulation         mod = Modulation::QPSK;   // of the last frame sent
    FECRate            fec = FECRate::Rate_1_2;
};

uint64_t locksOf(AudioEngine& e) { return e.acquisitionCount() + e.carrierRxStatsSnapshot(0).lock_moves; }

// `act` at `at`, then a reading every 0.1 s until just before `until`.
void addChange(std::vector<Step>& steps, double at, double until,
               std::function<void(AudioEngine&, AppState&)> act, Return& out) {
    steps.push_back({at, [act, &out](AudioEngine& e, AppState& st) {
                         out.acq0 = locksOf(e);
                         out.samples0 = e.carrierRxStatsSnapshot(0).samples_in;
                         out.fs = e.linkConfigSnapshot(0).ofdm.sample_rate;
                         act(e, st);
                     }});
    for (int i = 1; at + 0.1 * i < until - 0.05; ++i)
        steps.push_back({at + 0.1 * i, [i, &out](AudioEngine& e, AppState& st) {
                             out.samples = e.carrierRxStatsSnapshot(0).samples_in;
                             out.window  = 0.1 * i;
                             out.last = snapshot(st).stats;
                             out.acq  = locksOf(e);
                             const auto log = e.txFrameLog();
                             if (!log.empty()) { out.mod = log.back().modulation; out.fec = log.back().fec; }
                             if (out.back < 0.0 && out.acq > out.acq0 && out.last.sync_state >= SyncState::Locked) {
                                 out.back     = 0.1 * i;
                                 out.ok_back  = out.last.frames_ok;
                                 out.bad_back = out.last.frames_bad;
                             }
                         }});
}

// The lock moved or made again, once, within the bound, and every frame good from
// there on.
void checkReturn(const Return& r, Modulation mod, FECRate fec, const std::string& what) {
    char b[320];
    std::snprintf(b, sizeof(b), "%s: %s %s on the air, locked again after %.1f s (at most %.1f), "
                  "%llu new lock(s); then %llu good and %llu bad frames", what.c_str(),
                  modulationName(r.mod), fecRateName(r.fec), r.back, kComeBackSeconds,
                  static_cast<unsigned long long>(r.acq - r.acq0), r.last.frames_ok - r.ok_back,
                  r.last.frames_bad - r.bad_back);
    const bool kept = static_cast<double>(r.samples - std::min(r.samples, r.samples0)) >= 0.95 * r.window * r.fs;
    if (!kept) std::printf("    the receiver was built again: %llu samples, %llu at the change\n",
                           static_cast<unsigned long long>(r.samples), static_cast<unsigned long long>(r.samples0));
    check(kept && r.mod == mod && r.fec == fec && r.back > 0.0 && r.back <= kComeBackSeconds &&
              r.acq == r.acq0 + 1 && r.last.frames_ok >= r.ok_back + kMinFramesPerWindow &&
              r.last.frames_bad == r.bad_back && r.last.sync_state >= SyncState::Locked, b);
}

void testGuiChanges(QCoreApplication& app) {
    std::printf("\n=== 3. GUI-style configuration changes (mode restart, then rebuild) ===\n");
    auto setMode = [](Modulation m, FECRate f) {
        return [m, f](AudioEngine& e, AppState& st) {
            {
                std::lock_guard<std::mutex> lk(st.mtx);
                st.ofdm.modulation = m;
                st.frame.fec_rate  = f;
                st.preset_modified = true;
            }
            e.onConfigChanged();
        };
    };
    // An announced change keeps the lock and comes 1 to 2 superframes (of about
    // 14 s here) after it is asked for; one asked for before listeners were told
    // of another takes its place.
    Return up, down;
    int passed_over = 0;
    std::vector<Step> steps;
    steps.push_back({2.5, setMode(Modulation::QAM16, FECRate::Rate_2_3)});
    addChange(steps, 2.6, 62.0, setMode(Modulation::QAM64, FECRate::Rate_3_4), up);     // in its place
    for (double t = 2.75; t < 62.0; t += 0.5)
        steps.push_back({t, [&passed_over](AudioEngine& e, AppState&) {
                             const auto log = e.txFrameLog();
                             if (!log.empty() && log.back().modulation == Modulation::QAM16) ++passed_over;
                         }});
    addChange(steps, 62.0, 97.0, setMode(Modulation::QPSK, FECRate::Rate_1_4), down);  // a low-rate mode
    // A change the transmitter cannot restart over: the whole link is rebuilt
    // while it runs.
    ModemStats before_rebuild;
    steps.push_back({97.0, [&before_rebuild](AudioEngine& e, AppState& st) {
                         before_rebuild = snapshot(st).stats;
                         {
                             std::lock_guard<std::mutex> lk(st.mtx);
                             st.ofdm.cyclic_prefix = CyclicPrefix::CP_1_4;
                             st.preset_modified = true;
                         }
                         e.onConfigChanged();
                     }});
    const Run r = runEngine(app, [](AppState&, AudioEngineConfig&) {}, 103.0, steps);
    if (r.before_step.empty()) {
        check(false, "the scheduled changes ran");
        return;
    }
    const ModemStats& a = r.before_step[0].stats;
    const ModemStats& c = r.end.stats;
    check(a.frames_ok >= kMinFramesPerWindow && a.frames_bad == 0,
          "QPSK 1/2 before the changes (" + counts(a) + ")");
    auto pairOf = [](Modulation m, FECRate f) {
        return std::string(modulationName(m)) + " " + fecRateName(f);
    };
    auto announced = [&](const Return& x, Modulation m, FECRate f, const std::string& name) {
        check(x.mod == m && x.fec == f && x.last.rx_mode == linkModeFor(m, f) && x.acq == x.acq0 &&
                  x.last.frames_bad == 0 && x.last.sync_state >= SyncState::Locked,
              name + ": sent and received in the new mode on the same lock (sent " + pairOf(x.mod, x.fec) +
                  ", received " + linkModeName(x.last.rx_mode) + ", " + std::to_string(x.acq - x.acq0) +
                  " new locks, " + counts(x.last) + ")");
    };
    announced(up, Modulation::QAM64, FECRate::Rate_3_4, "two changes 100 ms apart");
    check(passed_over == 0, "the first of them never goes on the air");
    announced(down, Modulation::QPSK, FECRate::Rate_1_4, "down to QPSK 1/4");
    check(c.frames_tx < before_rebuild.frames_tx,
          "the mode changes kept the receiver; the cyclic prefix change rebuilt the link (" +
              counts(c) + ")");
    check(c.frames_ok >= kMinFramesPerWindow && c.frames_bad == 0 &&
              c.sync_state >= SyncState::Locked,
          "after the rebuild: locked and decoding (" + counts(c) + ")");
}

// A mode the operator changes on the air is announced: the line counts down,
// reads "Now" for 5 s, and no codeword fails.
void testAnnouncedChange(QCoreApplication& app) {
    std::printf("\n=== 3a. A mode change on the air is announced on the screen ===\n");
    constexpr double kChange = 3.0, kEnd = 42.0, kLook = 0.1;
    const int to = linkModeFor(Modulation::QAM16, FECRate::Rate_2_3);
    std::vector<std::pair<double, ModemStats>> seen;
    std::vector<Step> steps;
    steps.push_back({kChange, [](AudioEngine& e, AppState& st) {
                         {
                             std::lock_guard<std::mutex> lk(st.mtx);
                             st.ofdm.modulation = Modulation::QAM16;
                             st.frame.fec_rate  = FECRate::Rate_2_3;
                             st.preset_modified = true;
                         }
                         e.onConfigChanged();
                     }});
    for (double t = kChange + kLook; t < kEnd; t += kLook)
        steps.push_back({t, [&seen, t](AudioEngine&, AppState& st) { seen.push_back({t, snapshot(st).stats}); }});
    const Run r = runEngine(app, [](AppState&, AudioEngineConfig&) {}, kEnd, steps);
    double told = -1.0, now = -1.0, gone = -1.0, last_left = 0.0, worst = 0.0;
    double sender_from = -1.0, sender_to = -1.0, sender_worst = 0.0;
    const int from = seen.empty() ? -1 : seen.front().second.rx_mode;
    bool sender_named = true;
    std::vector<std::pair<double, double>> countdown;
    for (const auto& [t, s] : seen) {
        if (s.change_mode == to && !s.change_now) {
            if (told < 0.0) told = t;
            countdown.push_back({t, s.change_seconds});
        }
        if (s.change_mode == to && s.change_now && now < 0.0) now = t;
        if (s.tx_change_mode >= 0) {
            if (sender_from < 0.0) sender_from = t;
            sender_to    = t;
            if (sender_named && (s.tx_change_mode != to || s.tx_mode_now != from))
                std::printf("  at %.1f s the sender's line names %d to %d, sent %d to %d\n", t, s.tx_mode_now,
                            s.tx_change_mode, from, to);
            sender_named = sender_named && s.tx_change_mode == to && s.tx_mode_now == from;
        }
        if (now >= 0.0 && s.change_mode < 0 && gone < 0.0) gone = t;
    }
    for (const auto& [t, left] : countdown) {
        worst = std::max(worst, std::fabs(t + left - now));
        last_left = left;
    }
    std::printf("  told at %.1f s, now at %.1f s, gone at %.1f s, worst %.2f s\n", told, now, gone, worst);
    for (const auto& [t, s] : seen)
        if (s.tx_change_mode >= 0) sender_worst = std::max(sender_worst, std::fabs(t + s.tx_change_seconds - sender_to));
    std::printf("  the sender's own line: %.1f to %.1f s, worst %.2f s\n", sender_from, sender_to, sender_worst);
    check(sender_from > 0.0 && sender_from <= kChange + 1.0 && sender_named,
          "the sender reads both modes within 1 s of the operator's change");
    // The transmitter works a frame and the device's queue ahead of the listener.
    check(sender_to <= now && now - sender_to <= 1.0 && sender_worst <= 1.0,
          "and its time left ends when listeners hear the new mode, within 1 s");
    check(told > kChange && now > told, "the coming mode is shown before it is on the air");
    check(worst <= 0.5 && last_left <= 0.5, "the time shown is within 0.5 s of the change");
    check(gone >= now + 4.7 && gone <= now + 5.3, "\"Now\" stays for 5 s");
    check(r.end.stats.rx_mode == to, "received in the new mode");
    check(r.end.stats.frames_bad == 0 && r.end.stats.sync_state >= SyncState::Locked &&
              r.end.stats.frames_ok >= kMinFramesPerWindow,
          "no frame lost over the change (" + counts(r.end.stats) + ")");

    // The station keys off just after the change and comes back in another mode: "Now" never
    // names a mode that is not received.
    std::vector<Step> gone_steps{steps.front()};
    double off_at = -1.0;
    int stage = 0, wrong = 0, shown = 0;
    const int back = linkModeFor(Modulation::QPSK, FECRate::Rate_3_4);
    for (double t = kChange + kLook; t < kEnd + 10.0; t += kLook)
        gone_steps.push_back({t, [&, t](AudioEngine& e, AppState& st) {
                                  const ModemStats s = snapshot(st).stats;
                                  if (s.change_now) ++(s.change_mode == s.rx_mode ? shown : wrong);
                                  if (stage == 0 && s.change_now) {
                                      off_at = t;
                                      stage = 1;
                                  } else if (stage == 1 && t > off_at + 0.25) {
                                      std::lock_guard<std::mutex> lk(st.mtx);
                                      st.tx_enabled = false;
                                      stage = 2;
                                  } else if (stage == 2 && t > off_at + 0.75) {
                                      {
                                          std::lock_guard<std::mutex> lk(st.mtx);
                                          st.ofdm.modulation = Modulation::QPSK;
                                          st.frame.fec_rate  = FECRate::Rate_3_4;
                                      }
                                      e.onConfigChanged();
                                      stage = 3;
                                  } else if (stage == 3 && t > off_at + 1.85) {
                                      std::lock_guard<std::mutex> lk(st.mtx);
                                      st.tx_enabled = true;
                                      stage = 4;
                                  }
                              }});
    const Run again = runEngine(app, [](AppState&, AudioEngineConfig&) {}, kEnd + 10.0, gone_steps);
    check(stage == 4 && shown > 0 && wrong == 0 && again.end.stats.rx_mode == back,
          "off and on again in another mode: \"Now\" names the mode received (" + std::to_string(shown) + " looks, wrong in " +
              std::to_string(wrong) + ")");
}

// A pair the mode table does not have (QPSK 2/5), set at the start and then
// corrected: one notice, nothing on the air, then a working link.
void testRefusedPair(QCoreApplication& app) {
    std::printf("\n=== 3b. Modulation and rate not in the mode table ===\n");
    const std::vector<Step> steps = {
        {2.0, [](AudioEngine& e, AppState& st) {
             {
                 std::lock_guard<std::mutex> lk(st.mtx);
                 st.frame.fec_rate = FECRate::Rate_1_2;
                 st.preset_modified = true;
             }
             e.onConfigChanged();
         }},
    };
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
        st.ofdm.modulation = Modulation::QPSK;
        st.frame.fec_rate  = FECRate::Rate_2_5;
    }, 5.0, steps);
    if (r.before_step.size() != steps.size()) {
        check(false, "the scheduled change ran");
        return;
    }
    const ModemStats& a = r.before_step[0].stats;
    const ModemStats& c = r.end.stats;
    // The other notice in the log is the capacity notice of the link that is
    // built once the setting is corrected (the default 20 ms stream does not
    // fit a 113-byte frame; the same notice is in every case of this file).
    check(!r.notices.empty() &&
              r.notices[0].find("is not a mode of this air interface") != std::string::npos &&
              countNotices(r, "is not a mode of this air interface") == 1 &&
              r.notices.size() == 1 + countNotices(r, "do not fit"),
          "QPSK 2/5 is refused with one notice, first and only of its kind (" +
              std::to_string(r.notices.size()) + " notices in all)");
    for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
    check(a.frames_tx == 0 && a.frames_rx == 0,
          "nothing is transmitted or received while the setting is refused (" +
              counts(a) + ")");
    check(r.end.modulation == Modulation::QPSK && r.end.fec == FECRate::Rate_1_2 &&
              c.frames_ok >= kMinFramesPerWindow && c.frames_bad == 0,
          "after the setting is corrected the engine transmits and decodes, no "
          "restart (" + counts(c) + ")");
}

void testTransmitterOnlyModcodChange(QCoreApplication& app) {
    std::printf("\n=== 4. Modcod changed by the transmitter alone ===\n");
    struct Case {
        const char* name;
        Modulation  mod;
        FECRate     fec;
        bool        back;   // return to the configured modcod at 5.0 s
    };
    const Case cases[] = {
        {"QPSK 1/2 -> 16-QAM 1/2 -> QPSK 1/2", Modulation::QAM16, FECRate::Rate_1_2, true},
        // Was QPSK 2/5. The link mode table has no 2/5 (decision), so the
        // low-rate case is now QPSK 1/3, which exists only on the LowRate codes.
        {"QPSK 1/2 -> QPSK 1/3",               Modulation::QPSK,  FECRate::Rate_1_3, false},
    };
    for (const Case& c : cases) {
        std::vector<AudioEngine::TxFrameRecord> log;
        Return there, again;
        std::vector<Step> steps;
        const double end = c.back ? 20.0 : 11.0;
        addChange(steps, 2.5, c.back ? 11.0 : end,
                  [&c](AudioEngine& e, AppState&) { e.setTxModcodOverride(c.mod, c.fec); }, there);
        if (c.back)
            addChange(steps, 11.0, end,
                      [](AudioEngine& e, AppState&) { e.clearTxModcodOverride(); }, again);
        const Run r = runEngine(app, [](AppState&, AudioEngineConfig&) {}, end, steps,
                                [&](AudioEngine& e) { log = e.txFrameLog(); });
        std::printf("  transmitted: %s\n", logSummary(log).c_str());
        const size_t other = countModcod(log, c.mod, c.fec);
        const size_t base  = countModcod(log, Modulation::QPSK, FECRate::Rate_1_2);
        check(other >= kMinFramesPerWindow && base >= kMinFramesPerWindow,
              std::string(c.name) + ": the transmitter really changed modcod (" +
                  std::to_string(base) + " frames at QPSK 1/2, " +
                  std::to_string(other) + " at the other)");
        checkReturn(there, c.mod, c.fec, std::string(c.name) + ", the change");
        if (c.back)
            checkReturn(again, Modulation::QPSK, FECRate::Rate_1_2,
                        std::string(c.name) + ", the change back");
        check(r.notices.size() == countNotices(r, "do not fit"),
              std::string(c.name) + ": no notice but the capacity notice (" + counts(r.end.stats) + ")");
    }
}

void testKeyOffKeyOn(QCoreApplication& app) {
    std::printf("\n=== 5. Transmitter keyed off for 1 s, then on ===\n");
    constexpr double kOff = 3.0, kOn = 4.0, kEnd = 10.0, kProbe = 0.1;
    auto setKey = [](bool on, AppState& st) {
        std::lock_guard<std::mutex> lk(st.mtx);
        st.tx_enabled = on;
    };
    size_t log_at_on = 0;
    unsigned long long ok_at_on = 0;
    std::vector<unsigned long long> ok_probe;
    std::vector<Step> steps;
    steps.push_back({kOff, [&](AudioEngine&, AppState& st) { setKey(false, st); }});
    steps.push_back({kOn, [&](AudioEngine& e, AppState& st) {
                         setKey(true, st);
                         log_at_on = e.txFrameLog().size();
                         ok_at_on  = snapshot(st).stats.frames_ok;
                     }});
    for (double t = kOn + kProbe; t < kEnd - 0.2; t += kProbe)
        steps.push_back({t, [&ok_probe](AudioEngine&, AppState& st) {
                             ok_probe.push_back(snapshot(st).stats.frames_ok);
                         }});
    std::vector<AudioEngine::TxFrameRecord> log;
    uint64_t signal_lost = 0;
    // The full cadence: a key-off of 1 s ends the lock by the preambles that do
    // not come. With one preamble a superframe the lock is held through it.
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) { useFullCadence(st); }, kEnd, steps,
                            [&](AudioEngine& e) {
                                log = e.txFrameLog();
                                signal_lost = e.signalLostCount();
                            });
    const bool have = log.size() > log_at_on;
    check(have && log[log_at_on].preamble,
          "the first frame after key-on carries a preamble");
    double recovery = -1.0;
    for (size_t i = 0; i < ok_probe.size(); ++i)
        if (ok_probe[i] > ok_at_on) { recovery = (static_cast<double>(i) + 1.0) * kProbe; break; }
    char b[240];
    std::snprintf(b, sizeof(b), "the receiver delivers a good frame within 1.5 s of "
                  "key-on (measured %.1f s; signal-gone drops %llu; %s)", recovery,
                  static_cast<unsigned long long>(signal_lost),
                  counts(r.end.stats).c_str());
    check(recovery > 0.0 && recovery <= 1.5, b);
    check(r.end.stats.sync_state >= SyncState::Locked,
          "locked at the end of the run");
    check(signal_lost == 1, "the signal that stopped is counted once (" + std::to_string(signal_lost) + ")");

    // Keyed off for good, with the channel's noise still coming in: the readout
    // leaves the lock once the signal is gone.
    Snapshot locked;
    uint64_t lost = 0;
    const Run n = runEngine(app, [](AppState&, AudioEngineConfig& ec) { ec.loopback_channel.snr_db = 30.0; }, 9.0,
                            {{3.0, [&](AudioEngine&, AppState& st) { locked = snapshot(st); setKey(false, st); }}},
                            [&](AudioEngine& e) { lost = e.signalLostCount(); });
    std::printf("  after 6 s of noise alone: %s, signal-gone drops %llu\n", counts(n.end.stats).c_str(),
                static_cast<unsigned long long>(lost));
    check(locked.stats.sync_state >= SyncState::Locked && locked.stats.sync_state != SyncState::Lost &&
              n.end.stats.sync_state == SyncState::Searching,
          "noise alone after the key-off: the lock is no longer shown (" +
              std::string(syncStateName(n.end.stats.sync_state)) + ")");
}

void testRateCheck() {
    std::printf("\n=== 6. checkDeviceRates (device read-back itself needs hardware) ===\n");
    auto rates = [](uint32_t req, uint32_t pb, uint32_t cap) {
        HWAudioRates r; r.requested = req; r.playback = pb; r.capture = cap; return r;
    };
    RateCheck c = checkDeviceRates(rates(48000, 48000, 48000), 12000.0, 6000.0);
    check(c.verdict == RateVerdict::Ok && c.message.empty(),
          "device at the requested rate: Ok, no message");
    c = checkDeviceRates(rates(48000, 44100, 44100), 12000.0, 6000.0);
    check(c.verdict == RateVerdict::Resampled && !c.message.empty(),
          "device at 44.1 kHz, band fits: Resampled, with a message");
    c = checkDeviceRates(rates(192000, 48000, 48000), 90000.0, 20000.0);
    check(c.verdict == RateVerdict::Refuse && !c.message.empty(),
          "192 kHz requested on a 48 kHz device, 90 kHz carrier: Refuse");
    c = checkDeviceRates(rates(48000, 48000, 48000), 21000.0, 6000.0);
    check(c.verdict == RateVerdict::Refuse,
          "band edge exactly at half the rate (21 kHz + 3 kHz = 24 kHz): Refuse");
    c = checkDeviceRates(rates(48000, 48000, 48000), 20999.0, 6000.0);
    check(c.verdict != RateVerdict::Refuse,
          "band edge 1 Hz below half the rate: not refused");
    c = checkDeviceRates(rates(192000, 192000, 48000), 90000.0, 20000.0);
    check(c.verdict == RateVerdict::Refuse,
          "playback fits (192 kHz), capture does not (48 kHz): Refuse");
    c = checkDeviceRates(rates(192000, 48000, 192000), 90000.0, 20000.0);
    check(c.verdict == RateVerdict::Refuse,
          "capture fits (192 kHz), playback does not (48 kHz): Refuse");
    c = checkDeviceRates(rates(192000, 0, 48000), 90000.0, 20000.0);
    check(c.verdict == RateVerdict::Refuse,
          "capture-only device that cannot carry the band: Refuse");
    c = checkDeviceRates(rates(192000, 48000, 0), 90000.0, 20000.0);
    check(c.verdict == RateVerdict::Refuse,
          "playback-only device that cannot carry the band: Refuse");
}

// ---------------------------------------------------------------------------
// 7. The engine through its real-IF front end
// ---------------------------------------------------------------------------

// The channel model itself, on a tone: the fractional delay, the clock offset
// over a long stream with irregular block sizes (no seam), the output count,
// the passband gain and the noise level.
void testChannelModel() {
    std::printf("\n=== 7-pre. LoopbackChannel on a tone ===\n");
    const double pi = 3.14159265358979323846, fs = 48000.0;
    // Runs the channel over `seconds` of a tone at `f_hz` and returns the
    // largest deviation from the ideal output, sin(2 pi f (m * step - d) / fs),
    // over all outputs after the first 100.
    struct ToneRun { double max_err; double gain; uint64_t out; uint64_t in; };
    auto run = [&](double f_hz, double ppm, double delay, double seconds) {
        LoopbackChannelConfig c; c.clock_ppm = ppm; c.delay_samples = delay;
        LoopbackChannel ch(c);
        const double step = 1.0 / (1.0 + ppm * 1e-6);
        const size_t total = static_cast<size_t>(seconds * fs);
        const size_t blocks[] = {4800, 997, 1, 480, 3333};
        std::vector<float> in, out;
        size_t done = 0, bi = 0;
        uint64_t m = 0;
        ToneRun r{0.0, 0.0, 0, 0};
        double sum_o = 0.0, sum_i = 0.0;
        while (done < total) {
            const size_t n = std::min(blocks[bi++ % 5], total - done);
            in.resize(n);
            for (size_t i = 0; i < n; ++i)
                in[i] = static_cast<float>(0.5 * std::sin(2.0 * pi * f_hz *
                                           static_cast<double>(done + i) / fs));
            done += n;
            ch.process(in.data(), n, out);
            for (float o : out) {
                const double ideal = 0.5 * std::sin(2.0 * pi * f_hz *
                    (static_cast<double>(m) * step - delay) / fs);
                if (m > 100) {
                    r.max_err = std::max(r.max_err, std::fabs(static_cast<double>(o) - ideal));
                    sum_o += static_cast<double>(o) * o;
                    sum_i += ideal * ideal;
                }
                ++m;
            }
        }
        r.gain = std::sqrt(sum_o / std::max(sum_i, 1e-30));
        r.out = ch.samplesOut(); r.in = ch.samplesIn();
        return r;
    };
    ToneRun a = run(12000.0, 0.0, 0.5, 5.0);
    std::printf("  12 kHz, delay 0.5, 0 ppm, 5 s: max error %.2e of 0.5, gain %.5f\n",
                a.max_err, a.gain);
    check(a.max_err < 1e-3, "fractional delay 0.5 at 12 kHz reproduces the delayed tone (< 1e-3)");
    ToneRun b = run(12000.0, 100.0, 0.25, 120.0);
    const double expect_out = static_cast<double>(b.in) * (1.0 + 100e-6);
    std::printf("  12 kHz, delay 0.25, +100 ppm, 120 s: max error %.2e, outputs %llu for %llu inputs (expected %.1f)\n",
                b.max_err, static_cast<unsigned long long>(b.out),
                static_cast<unsigned long long>(b.in), expect_out);
    check(b.max_err < 1e-3, "+100 ppm over 120 s in irregular blocks follows the ideal clock, no seam (< 1e-3)");
    check(std::fabs(static_cast<double>(b.out) - expect_out) <= 70.0,
          "output count tracks input * (1 + ppm * 1e-6) (within the 64-sample filter span)");
    ToneRun c = run(12000.0, -60.0, 0.0, 30.0);
    std::printf("  12 kHz, -60 ppm, 30 s: max error %.2e\n", c.max_err);
    check(c.max_err < 1e-3, "-60 ppm follows the ideal clock (< 1e-3)");
    for (double f : {5000.0, 12000.0, 19000.0, 22000.0}) {
        ToneRun g = run(f, 0.0, 0.5, 1.0);
        std::printf("  gain at %.0f Hz (%.3f fs): %.4f (%.2f dB), max error %.2e\n",
                    f, f / fs, g.gain, 20.0 * std::log10(g.gain), g.max_err);
    }

    // Noise: SNR of the output against the clean tone, 30 dB per sample.
    LoopbackChannelConfig nc; nc.snr_db = 30.0;
    LoopbackChannel nch(nc);
    std::vector<float> in(4800), out;
    double ps = 0.0, pn = 0.0; uint64_t cnt = 0;
    for (int blk = 0; blk < 100; ++blk) {
        for (size_t i = 0; i < in.size(); ++i)
            in[i] = static_cast<float>(0.5 * std::sin(2.0 * pi * 12000.0 *
                    static_cast<double>(static_cast<size_t>(blk) * 4800 + i) / fs));
        nch.process(in.data(), in.size(), out);
        // With no delay and no clock offset the output lags the input by the
        // kernel's whole-sample latency only in position, not in value: out(m)
        // is in(m), so compare sample by sample.
        for (size_t i = 0; i < out.size(); ++i) {
            const double clean = 0.5 * std::sin(2.0 * pi * 12000.0 *
                static_cast<double>(cnt + i) / fs);
            const double d = static_cast<double>(out[i]) - clean;
            ps += clean * clean; pn += d * d;
        }
        cnt += out.size();
    }
    const double snr = 10.0 * std::log10(ps / pn);
    std::printf("  noise: requested 30.0 dB, measured %.2f dB\n", snr);
    check(std::fabs(snr - 30.0) < 0.3, "noise level matches the requested per-sample SNR (+-0.3 dB)");
}

struct LinkResult {
    double   t_lock      = -1.0;    // seconds from the start of the run, -1 = never
    unsigned long long ok_after  = 0;
    unsigned long long bad_after = 0;
    uint64_t acq_total   = 0;       // acquisitions over the whole run
    uint64_t reacq       = 0;       // acquisitions after the first lock
    // A case with a step: from the step to the new lock it causes.
    double   t_step      = -1.0, t_back = -1.0;
    unsigned long long ok_step = 0, bad_step = 0, ok_back = 0, bad_back = 0;
    uint64_t signal_lost = 0;
    SyncState sync_end   = SyncState::Searching;
    double   snr_db      = 0.0;     // means over the last window of the run
    double   clock_ppm   = 0.0;
    double   cfo_hz      = 0.0;
    double   clock_min   = 0.0, clock_max = 0.0;
    std::vector<AudioEngine::TxFrameRecord> log;
    std::vector<std::string> notices;
    double   fer() const {
        const unsigned long long n = ok_after + bad_after;
        return n ? static_cast<double>(bad_after) / static_cast<double>(n) : 1.0;
    }
};

LinkResult runLink(QCoreApplication& app,
                   const std::function<void(AppState&, AudioEngineConfig&)>& setup,
                   const LoopbackChannelConfig& ch, double seconds,
                   const std::vector<Step>& steps = {},
                   double readout_window = 4.0) {
    AppState st;
    for (auto& s : st.stream_configs) s.tone_amplitude = 0.f;
    AudioEngineConfig ec;
    ec.tone_amplitude   = 0.f;
    ec.loopback_real_if = true;
    ec.loopback_channel = ch;
    setup(st, ec);
    st.tx_enabled = true;

    DataBridge bridge(st);
    AudioEngine eng(st, bridge);
    LinkResult r;
    QObject::connect(&eng, &AudioEngine::engineError, &app,
                     [&r](const QString& m) {
                         // The monitor notice depends on GW_MONITOR_DEVICE (ctest sets "none"), not on
                         // what a case tests.
                         if (m.startsWith("The audio monitor is off")) return;
                         r.notices.push_back(m.toStdString());
                     });
    eng.setEngineConfig(ec);

    unsigned long long ok_lock = 0, bad_lock = 0;
    uint64_t acq_lock = 0;
    bool locked = false;
    struct Sample { double t, snr, clk, cfo; };
    std::vector<Sample> samples;
    // Sampled every 50 ms of simulated time; r.t_lock is simulated seconds.
    auto poll = [&](double t) {
        const Snapshot s = snapshot(st);
        if (!locked && s.stats.sync_state >= SyncState::Locked) {
            locked   = true;
            r.t_lock = t;
            ok_lock  = s.stats.frames_ok;
            bad_lock = s.stats.frames_bad;
            acq_lock = eng.acquisitionCount();
        }
        if (r.t_step >= 0.0 && r.t_back < 0.0 && eng.acquisitionCount() > acq_lock) {
            r.t_back   = t;
            r.ok_back  = s.stats.frames_ok;
            r.bad_back = s.stats.frames_bad;
        }
        samples.push_back({t, static_cast<double>(s.stats.snr_db),
                           static_cast<double>(s.stats.clock_ppm),
                           static_cast<double>(s.stats.cfo_total_hz)});
    };
    if (startSimulated(eng)) {
        std::vector<SimEvent> events;
        for (double t = 0.05; t <= seconds + 1e-9; t += 0.05) events.push_back({t, poll});
        for (const Step& step : steps)
            events.push_back({step.seconds, [&eng, &st, &step, &r](double t) {
                                  const Snapshot s = snapshot(st);
                                  r.t_step   = t;
                                  r.ok_step  = s.stats.frames_ok;
                                  r.bad_step = s.stats.frames_bad;
                                  step.act(eng, st);
                              }});
        driveSim(eng, seconds, events);
    }
    const Snapshot end = snapshot(st);
    r.acq_total   = eng.acquisitionCount();
    r.reacq       = locked ? r.acq_total - acq_lock : 0;
    r.signal_lost = eng.signalLostCount();
    r.sync_end    = end.stats.sync_state;
    r.log         = eng.txFrameLog();
    if (locked) {
        r.ok_after  = end.stats.frames_ok  - ok_lock;
        r.bad_after = end.stats.frames_bad - bad_lock;
    }
    double n = 0.0;
    r.clock_min = 1e9; r.clock_max = -1e9;
    for (const Sample& s : samples) {
        if (s.t < seconds - readout_window) continue;
        r.snr_db += s.snr; r.clock_ppm += s.clk; r.cfo_hz += s.cfo;
        r.clock_min = std::min(r.clock_min, s.clk);
        r.clock_max = std::max(r.clock_max, s.clk);
        n += 1.0;
    }
    if (n > 0.0) { r.snr_db /= n; r.clock_ppm /= n; r.cfo_hz /= n; }
    eng.shutdown();
    QCoreApplication::processEvents();
    return r;
}

struct LinkCase {
    const char* id;
    const char* what;
    std::function<void(AppState&, AudioEngineConfig&)> setup;
    LoopbackChannelConfig ch;
    double seconds;
    std::vector<Step> steps;
    double fer_bound;        // frame error rate after lock must not exceed this
    double min_frames;       // frames after lock the run must deliver
    double clock_tol_ppm;    // |clock_ppm readout - expected|; < 0 = report only
    double expected_snr_db;  // report only: the in-band SNR the injected noise implies
    const char* known_failing;   // nullptr = gated; else the defect, in words
    int restarts = 0;            // stream restarts the case makes: one new lock each
};

std::vector<std::string> g_known_failing;

LinkResult runLinkCase(QCoreApplication& app, const LinkCase& c) {
    std::printf("\n--- %s: %s (%.0f s) ---\n", c.id, c.what, c.seconds);
    std::fflush(stdout);
    const LinkResult r = runLink(app, c.setup, c.ch, c.seconds, c.steps);
    const double exp_clock = c.ch.clock_ppm;   // sign: see the readout comparison below
    const double exp_cfo   = -12000.0 * c.ch.clock_ppm * 1e-6;
    std::printf("  first lock %.2f s | after lock: ok %llu, bad %llu (FER %.4f) | "
                "acquisitions %llu (re-acquisitions %llu) | signal lost %llu | "
                "end sync %s\n",
                r.t_lock, r.ok_after, r.bad_after, r.fer(),
                static_cast<unsigned long long>(r.acq_total),
                static_cast<unsigned long long>(r.reacq),
                static_cast<unsigned long long>(r.signal_lost),
                syncStateName(r.sync_end));
    std::printf("  readouts (last 4 s): SNR %.1f dB (injected %.1f per sample, about "
                "%.1f in band) | clock %.2f ppm (range %.2f..%.2f; injected %+.1f) | "
                "CFO %.3f Hz (injected %+.3f)\n",
                r.snr_db, c.ch.snr_db, c.expected_snr_db, r.clock_ppm, r.clock_min,
                r.clock_max, exp_clock, r.cfo_hz, exp_cfo);
    for (const std::string& n : r.notices) std::printf("  notice: %s\n", n.c_str());
    if (!c.steps.empty()) std::printf("  transmitted: %s\n", logSummary(r.log).c_str());

    struct Cond { bool ok; std::string msg; };
    std::vector<Cond> conds;
    char b[200];
    conds.push_back({r.t_lock >= 0.0, "the receiver locks"});
    std::snprintf(b, sizeof(b), "at least %.0f frames delivered after lock (%llu)",
                  c.min_frames, r.ok_after);
    conds.push_back({static_cast<double>(r.ok_after) >= c.min_frames, b});
    // The frames of a restart's gap (the old lock decodes nothing) are lost by
    // design and counted apart from the rate.
    unsigned long long ok = r.ok_after, bad = r.bad_after, gap = 0;
    if (c.restarts > 0 && r.t_back >= 0.0) {
        gap = r.bad_back - r.bad_step;
        bad -= gap;
    }
    const double fer = ok + bad ? static_cast<double>(bad) / static_cast<double>(ok + bad) : 1.0;
    std::snprintf(b, sizeof(b), "frame error rate after lock %.4f <= %.4f", fer, c.fer_bound);
    conds.push_back({r.t_lock >= 0.0 && fer <= c.fer_bound, b});
    std::snprintf(b, sizeof(b), "%d new lock(s) after the first (%llu)", c.restarts,
                  static_cast<unsigned long long>(r.reacq));
    conds.push_back({r.reacq == static_cast<uint64_t>(c.restarts), b});
    if (c.restarts > 0) {
        const double back = r.t_back >= 0.0 ? r.t_back - r.t_step : -1.0;
        std::snprintf(b, sizeof(b), "locked again %.2f s after the change (at most %.1f), %llu "
                      "frames lost in the gap", back, kComeBackSeconds, gap);
        conds.push_back({back > 0.0 && back <= kComeBackSeconds, b});
    }
    std::snprintf(b, sizeof(b), "no signal-gone drop (%llu)",
                  static_cast<unsigned long long>(r.signal_lost));
    conds.push_back({r.signal_lost == 0, b});
    conds.push_back({r.sync_end >= SyncState::Locked, "locked at the end of the run"});
    if (c.clock_tol_ppm >= 0.0) {
        std::snprintf(b, sizeof(b), "clock readout %.2f ppm within %.1f of %+.1f",
                      r.clock_ppm, c.clock_tol_ppm, exp_clock);
        conds.push_back({std::fabs(r.clock_ppm - exp_clock) <= c.clock_tol_ppm, b});
        // The carrier offset of a clock error on a real-IF signal is
        // -fc * ppm * 1e-6 Hz (LoopbackChannelConfig::clock_ppm). Measured
        // within 0.11 Hz of it in every case; the tolerance, 0.15 Hz, leaves room for
        // the readout's own jitter.
        std::snprintf(b, sizeof(b), "carrier offset readout %.3f Hz within 0.15 of %+.3f",
                      r.cfo_hz, exp_cfo);
        conds.push_back({std::fabs(r.cfo_hz - exp_cfo) <= 0.15, b});
    }
    if (c.expected_snr_db > 0.0) {
        std::snprintf(b, sizeof(b), "SNR readout %.1f dB within 3 of the in-band %.1f",
                      r.snr_db, c.expected_snr_db);
        conds.push_back({std::fabs(r.snr_db - c.expected_snr_db) <= 3.0, b});
    }

    bool all = true;
    for (const Cond& k : conds) all = all && k.ok;
    if (c.known_failing == nullptr) {
        for (const Cond& k : conds)
            check(k.ok, std::string(c.id) + ": " + k.msg);
    } else if (all) {
        // A stale exclusion must be removed, not left to hide a regression.
        check(false, std::string(c.id) + " passes now; remove its KNOWN FAILING note: " +
                         c.known_failing);
    } else {
        std::string line = std::string(c.id) + " (" + c.what + "): ";
        for (const Cond& k : conds)
            if (!k.ok) line += "[" + k.msg + "] ";
        line += "| " + std::string(c.known_failing);
        g_known_failing.push_back(line);
        std::printf("  [KNOWN FAILING, not gated] %s\n", line.c_str());
    }
    return r;
}

// Frame error rate bound, 0.02 (and none at all in the clean case 7a): no case
// below measures a bad frame in the 45 to 140 frames it delivers after lock
// outside a restart's gap, so one bad frame passes only in a run of 50 or more.
// A frame at QPSK 1/2 takes 0.23 s on air (10,656 samples at 48 kHz and every
// fourth a preamble of 1,440), so the cases that ask 80 frames run 22 s.
void testRealIfLoopback(QCoreApplication& app) {
    testChannelModel();
    std::printf("\n=== 7. The engine through its real-IF front end ===\n");
    LoopbackChannelConfig clean;
    LoopbackChannelConfig ch;                 // case b
    ch.delay_samples = 0.5; ch.clock_ppm = 30.0; ch.snr_db = 30.0;
    auto standard = [](AppState&, AudioEngineConfig&) {};

    {   // a
        LinkCase c{"7a", "clean, Standard preset", standard, clean, 12.0, {},
                   0.0, 40.0, 3.0, 0.0, nullptr};
        runLinkCase(app, c);
    }
    {   // b
        LinkCase c{"7b", "0.5 sample, +30 ppm, 30 dB, AFC off", standard, ch, 22.0, {},
                   0.02, 80.0, 3.0, 31.8, nullptr};
        runLinkCase(app, c);
    }
    {   // c
        LoopbackChannelConfig cc = ch; cc.clock_ppm = -60.0;
        LinkCase c{"7c", "0.5 sample, -60 ppm, 30 dB, AFC off", standard, cc, 22.0, {},
                   0.02, 80.0, 3.0, 31.8, nullptr};
        runLinkCase(app, c);
    }
    {   // d
        LinkCase c{"7d", "0.5 sample, +30 ppm, 30 dB, AFC on",
                   [](AppState& st, AudioEngineConfig&) { st.modem.enable_afc = true; },
                   ch, 22.0, {}, 0.02, 80.0, 3.0, 31.8, nullptr};
        runLinkCase(app, c);
    }
    {   // e
        LinkCase c{"7e", "FFT 512, 16-QAM 1/2, 0.5 sample, +30 ppm, 30 dB",
                   [](AppState& st, AudioEngineConfig&) {
                       st.applyPreset(2);   // HD Audio: FFT 512, CP 1/8, 16 kHz
                       setModcod(st, Modulation::QAM16, FECRate::Rate_1_2);
                   },
                   ch, 16.0, {}, 0.02, 40.0, 3.0, 31.8, nullptr};
        runLinkCase(app, c);
    }
    {   // f
        LoopbackChannelConfig cf = ch; cf.clock_ppm = 20.0; cf.snr_db = 35.0;
        LinkCase c{"7f", "FFT 256, 64-QAM 2/3, 0.5 sample, +20 ppm, 35 dB",
                   [](AppState& st, AudioEngineConfig&) {
                       setModcod(st, Modulation::QAM64, FECRate::Rate_2_3);
                   },
                   cf, 16.0, {}, 0.02, 40.0, 3.0, 36.8, nullptr};
        runLinkCase(app, c);
    }
    {   // g
        std::vector<Step> steps;
        steps.push_back({11.0, [](AudioEngine& e, AppState&) {
                             e.setTxModcodOverride(Modulation::QAM16, FECRate::Rate_1_2);
                         }});
        LinkCase c{"7g", "case b's channel, transmitter alone goes QPSK 1/2 -> 16-QAM 1/2 at 11 s",
                   standard, ch, 28.0, steps, 0.02, 80.0, 3.0, 31.8, nullptr, 1};
        const LinkResult r = runLinkCase(app, c);
        check(countModcod(r.log, Modulation::QAM16, FECRate::Rate_1_2) >= 40 &&
                  countModcod(r.log, Modulation::QPSK, FECRate::Rate_1_2) >= 40,
              "7g: the transmitter really changed modcod (at least 40 frames of each)");
    }

    if (!g_known_failing.empty()) {
        std::printf("\n=== KNOWN FAILING (not gated) ===\n");
        for (const std::string& l : g_known_failing) std::printf("  %s\n", l.c_str());
    }
}

// Enables stream `i` as a copy of stream 0 with its own frame duration, weight,
// and channel count.
void setStreamShape(AppState& st, size_t i, uint32_t frame_ms, float weight, uint8_t channels) {
    auto& sc = st.stream_configs[i];
    sc = st.stream_configs[0];
    sc.enabled   = true;
    sc.frame_ms  = frame_ms;
    sc.weight    = weight;
    sc.channels  = channels;
}

void testPacketPlanning(QCoreApplication& app) {
    std::printf("\n=== 8. Packet planning at the default configuration ===\n");
    AudioEngine::StreamPacketCounts a, b;
    size_t peak = 0;
    std::vector<Step> steps;
    // Not before 16 s: soon after the lock about 24 packets are on their way (at
    // 6 s), 9 to 13 from here on, so the window opens as it closes.
    steps.push_back({16.0, [&a](AudioEngine& e, AppState&) {
                         a = e.streamPacketCounts(0, 0);
                     }});
    // A tone, not silence: with DTX a silent stream makes packets of a few
    // bytes, so nothing here could fail.
    const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) { toneStreams(st); },
                            46.0, steps,
                            [&](AudioEngine& e) {
                                b    = e.streamPacketCounts(0, 0);
                                peak = e.txQueuePeakBytes(0);
                            });
    // Packets are pushed a frame at a time, and a 229.5 ms frame takes 11.5 of
    // them, so a 30 s window holds 1,500 to within one frame (measured over
    // 120 s: 5,989 of 6,000).
    const long long sent = static_cast<long long>(b.sent) - static_cast<long long>(a.sent);
    const long long recv = static_cast<long long>(b.received) - static_cast<long long>(a.received);
    char m[320];
    std::snprintf(m, sizeof(m),
                  "at 16 s: sent %llu, received %llu, dropped %llu; at 46 s: sent %llu, "
                  "received %llu, dropped %llu; queue peak %zu of %zu bytes; %s",
                  static_cast<unsigned long long>(a.sent), static_cast<unsigned long long>(a.received),
                  static_cast<unsigned long long>(a.dropped), static_cast<unsigned long long>(b.sent),
                  static_cast<unsigned long long>(b.received), static_cast<unsigned long long>(b.dropped),
                  peak, r.end.status.frame_payload_bytes, counts(r.end.stats).c_str());
    std::printf("  %s\n", m);
    check(countNotices(r, "do not fit") == 0,
          "the average-rate plan fits: no 'do not fit' notice");
    check(b.dropped == 0, "no audio was discarded by the muxer");
    std::snprintf(m, sizeof(m), "30 s of 20 ms packets: sent %lld, expected 1500 +/- 12", sent);
    check(sent >= 1488 && sent <= 1512, m);
    std::snprintf(m, sizeof(m), "packets sent minus received over the window: %lld, within 12",
                  sent - recv);
    check(std::llabs(sent - recv) <= 12, m);
    check(peak <= r.end.status.frame_payload_bytes &&
              r.end.stats.frames_bad == 0 &&
              r.end.stats.sync_state >= SyncState::Locked,
          "queue peak within one frame, no bad frames, locked at the end");
}

// Case 8b: what the plan accepts is never dropped, what it cannot fit is
// reported by the plan. All with a tone, 30 s of simulated time after a 6 s
// start. Measured before the fix (QPSK 1/2: 113 bytes per 108.5
// ms frame, net 8.3 kb/s): three streams of 20, 40, and 60 ms at weights 1,
// 2, and 3 dropped 1,141, 461, and 193 packets with one "do not fit" notice,
// because three Opus minimums of 6 kb/s are more than 8.3 kb/s: the plan was
// right and said so; the muxer dropped what it was told it would.
void testPacketPlanningMulti(QCoreApplication& app) {
    std::printf("\n=== 8b. Packet planning with several streams and a tone ===\n");
    auto drops = [](AudioEngine& e, AudioEngine::StreamPacketCounts* out) {
        for (size_t s = 0; s < 3; ++s) out[s] = e.streamPacketCounts(0, s);
    };
    {   // cannot fit: reported by the plan
        AudioEngine::StreamPacketCounts d[3];
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
            setStreamShape(st, 0, 20, 1.f, 1);
            setStreamShape(st, 1, 40, 2.f, 1);
            setStreamShape(st, 2, 60, 3.f, 1);
            toneStreams(st);
        }, 30.0, {}, [&](AudioEngine& e) { drops(e, d); });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        std::printf("  QPSK 1/2, 20/40/60 ms, weights 1/2/3: dropped %llu, %llu, %llu\n",
                    static_cast<unsigned long long>(d[0].dropped),
                    static_cast<unsigned long long>(d[1].dropped),
                    static_cast<unsigned long long>(d[2].dropped));
        check(countNotices(r, "do not fit") == 1,
              "three streams that cannot fit QPSK 1/2: the plan says so, once (" +
                  std::to_string(countNotices(r, "do not fit")) + ")");
        check(d[0].dropped + d[1].dropped + d[2].dropped > 0,
              "the audio the plan said would be dropped is dropped (the notice is the "
              "only warning, so it must not be a false one)");
    }
    {   // fits: nothing dropped, no notice
        AudioEngine::StreamPacketCounts d[3];
        const Run r = runEngine(app, [](AppState& st, AudioEngineConfig&) {
            setModcod(st, Modulation::QAM64, FECRate::Rate_2_3);
            setStreamShape(st, 0, 20, 1.f, 1);
            setStreamShape(st, 1, 20, 3.f, 1);
            toneStreams(st);
        }, 30.0, {}, [&](AudioEngine& e) { drops(e, d); });
        for (const auto& n : r.notices) std::printf("    notice: %s\n", n.c_str());
        std::printf("  64-QAM 2/3, two 20 ms streams, weights 1/3: dropped %llu, %llu\n",
                    static_cast<unsigned long long>(d[0].dropped),
                    static_cast<unsigned long long>(d[1].dropped));
        check(countNotices(r, "do not fit") == 0,
              "two streams that fit 64-QAM 2/3: no 'do not fit' notice (a small weighted "
              "share is not a failure)");
        check(d[0].dropped == 0 && d[1].dropped == 0,
              "what the plan accepts drops nothing with a tone (30 s)");
    }
}

int main(int argc, char** argv) {
    const Program program{
        {
            {"steady", testSteady},
            {"settings-live", testSettingsWhileRunning},
            {"gui-rebuilds", testGuiChanges},
            {"announced-change", testAnnouncedChange},
            {"refused-pair", testRefusedPair},
            {"tx-modcod", testTransmitterOnlyModcodChange},
            {"key-off-on", testKeyOffKeyOn},
            {"packet-plan", testPacketPlanning},
            {"packet-plan-multi", testPacketPlanningMulti},
            {"rate-check", [](QCoreApplication&) { testRateCheck(); }},
            {"real-if", testRealIfLoopback},
        },
        {
            {"packets", {"packet-plan", "packet-plan-multi"}},
        }};
    // The channel model check alone; section "real-if" runs it too.
    if (argc > 1 && std::string(argv[1]) == "channel") {
        QCoreApplication app(argc, argv);
        testChannelModel();
        std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
        return g_failed == 0 ? 0 : 1;
    }
    return runProgram(program, argc, argv);
}
