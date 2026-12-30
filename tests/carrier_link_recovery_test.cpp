/**
 * @file carrier_link_recovery_test.cpp
 * @brief One program of the carrier link tests, on the stream air interface; the
 *        numbered list of what is checked is in carrier_link_test_common.hpp.
 *
 *  A new transmission with new timing after a pause is checked by
 *  carrier_rx_loss_test timing, holes the caller reports while the receiver is
 *  tuning in by carrier_rx_loss_test holes, and the transmitter's own side of a
 *  restart, a hole, and a mode change by carrier_air_restart_test.
 */
#include "carrier_link_test_common.hpp"
#include "air_clock.hpp"

namespace cltest {
namespace {

// A transmission with the number of packets queued before each of its frames,
// so that a lost packet can be placed in time: packet `id` was pushed before
// the first frame whose entry is above it, and is sent in that frame or later.
struct Timed {
    Sig s;
    std::vector<size_t> pushed;   // packets pushed once frame i has been made
    std::vector<size_t> at;       // the first sample of frame i, its preamble included

    void emit(CarrierTx& tx, Packets& pk, size_t n) {
        for (size_t i = 0; i < n; ++i) {
            at.push_back(s.x.size());
            emitFull(tx, pk, s);
            pushed.push_back(pk.sent.size());
        }
    }
    void finishUp(CarrierTx& tx) {
        drain(tx, s);
        while (pushed.size() < s.frames) { pushed.push_back(pushed.back()); at.push_back(s.x.size()); }
    }
    size_t frameOfPacket(uint32_t id) const {
        return static_cast<size_t>(std::upper_bound(pushed.begin(), pushed.end(), static_cast<size_t>(id)) - pushed.begin());
    }
};

// The packets of `sent` ids that did not come back: how many, and the frames of
// the transmission the first and the last of them were pushed at.
struct Missing {
    size_t n = 0, first = 0, last = 0;
};

Missing missingOf(const Delivered& d, const Timed& t, size_t sent) {
    std::vector<bool> got(sent, false);
    for (uint32_t id : d.ids) got[id] = true;
    Missing m;
    for (size_t id = 0; id < sent; ++id) {
        if (got[id]) continue;
        const size_t f = t.frameOfPacket(static_cast<uint32_t>(id));
        if (m.n == 0) m.first = f;
        m.last = f;
        ++m.n;
    }
    return m;
}

// ---------------------------------------------------------------------------
// 5 and 6. Signal removed, samples dropped
// ---------------------------------------------------------------------------

void testSignalRemoved(const std::vector<ModeCase>& modes) {
    std::printf("=== 5: signal removed for 1 s ===\n");
    const ModeCase& q = modes[0];
    CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode);
    // The loss is told by the preambles missed, and the return by the next one:
    // the full cadence.
    cfg.air.preambles = AirPreambles::Cadence;
    const size_t P = cfg.air.preamble_every_frames;
    CarrierTx tx(cfg);
    Packets pk(0x51600000u);
    Timed t;
    t.emit(tx, pk, 100);
    t.finishUp(tx);
    const size_t fs = carrierFrameSamples(cfg);
    const size_t gone_from = t.at[30] + fs / 3;                // mid-frame
    const size_t gone_to   = gone_from + cfg.ofdm.sample_rate; // 1 s
    ComplexBuf x = t.s.x;
    for (size_t i = gone_from; i < gone_to && i < x.size(); ++i) x[i] = ComplexSample(0.f, 0.f);
    // High SNR: the noise alone must sit more than 20 dB below the signal for the
    // signal-gone rule to apply.
    addNoise(x, sigma2For(cfg, 35.0), 0x5160u);
    CarrierRx rx(cfg);
    feedChunks(rx, x, 4800);
    const RxOut o = finish(rx, pk.sent);
    // The first preamble that starts after the signal came back.
    size_t back = 0;
    while (back < t.at.size() && !(back % P == 0 && t.at[back] >= gone_to)) ++back;
    const Missing m = missingOf(o.d, t, pk.sent.size());
    char msg[320];
    std::snprintf(msg, sizeof msg,
        "lost %llu (signal gone %llu, last loss %d), acquisitions %llu, state %s, %zu of %zu packets missing, "
        "pushed at frames %zu to %zu (signal gone at 30, preamble after the return at %zu), %zu corrupt, frames_skipped %llu",
        (unsigned long long)o.st.locks_lost, (unsigned long long)o.st.signal_gone, (int)o.loss,
        (unsigned long long)o.st.acquisitions, o.state == CarrierRxState::Locked ? "locked" : "searching",
        m.n, pk.sent.size(), m.first, m.last, back, o.d.corrupt, (unsigned long long)o.st.frames_skipped);
    std::printf("  %s\n", msg);
    check(o.st.signal_gone == 1 && o.st.locks_lost == 1, "dropped as SignalGone exactly once");
    check(o.st.acquisitions == 2 && o.state == CarrierRxState::Locked, "re-acquired and locked at the end");
    check(o.d.corrupt == 0 && o.d.in_order, "no corrupt packet, order kept");
    // Nothing pushed from the first preamble after the return on is lost, and
    // nothing pushed well before the signal went (a packet is on the air in the
    // frame after it was pushed, or the next).
    check(back > 30 && back < 60 && m.n > 0 && m.first >= 30 - 3 && m.last < back,
          "only the packets from the gap to the first preamble after the return are lost");
    check(o.st.frames_skipped >= 5 && o.st.frames_skipped <= back - 30 + 1,
          "frames_skipped is the frames that passed with no lock, not one per loss");
}

void testSamplesDropped(const std::vector<ModeCase>& modes) {
    std::printf("=== 6: 37 samples dropped ===\n");
    const ModeCase& q = modes[0];
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode);
    const size_t P = cfg.air.preamble_every_frames;
    for (bool notify : {false, true}) {
        CarrierTx tx(cfg);
        Packets pk(0x37000000u + (notify ? 1u : 0u));
        Timed t;
        t.emit(tx, pk, 90);
        t.finishUp(tx);
        const size_t fs = carrierFrameSamples(cfg);
        const size_t hole = t.at[28] + fs / 2;
        const size_t next = (28 / P + 1) * P;   // the preamble after the hole
        ComplexBuf x(t.s.x.begin(), t.s.x.begin() + static_cast<ptrdiff_t>(hole));
        x.insert(x.end(), t.s.x.begin() + static_cast<ptrdiff_t>(hole + 37), t.s.x.end());
        addNoise(x, sigma2For(cfg, q.loss1_db + 3.0), 0x3737u);
        CarrierRx rx(cfg);
        feedChunks(rx, ComplexBuf(x.begin(), x.begin() + static_cast<ptrdiff_t>(hole)), 4800);
        const size_t acq_before = rx.stats().acquisitions;
        if (notify) rx.notifySamplesLost();
        const CarrierRxState st_after_notice = rx.state();
        feedChunks(rx, ComplexBuf(x.begin() + static_cast<ptrdiff_t>(hole), x.end()), 4800);
        const RxOut o = finish(rx, pk.sent);
        const Missing m = missingOf(o.d, t, pk.sent.size());
        const size_t bad = badCodewords(o.frames);
        const CarrierRx::SlipStatsForTest slip = rx.slipStatsForTest();
        char msg[320];
        std::snprintf(msg, sizeof msg,
            "%s: lost %llu (last loss %d), acquisitions %llu, state %s, window moved back %llu times, %zu bad codewords, "
            "%zu of %zu packets missing, pushed at frames %zu to %zu (hole in 28, next preamble %zu), %zu corrupt",
            notify ? "with notice" : "no notice", (unsigned long long)o.st.locks_lost, (int)o.loss,
            (unsigned long long)o.st.acquisitions, o.state == CarrierRxState::Locked ? "locked" : "searching",
            (unsigned long long)o.st.window_realigned, bad, m.n, pk.sent.size(), m.first, m.last, next, o.d.corrupt);
        std::printf("  %s\n", msg);
        check(acq_before == 1, "locked before the hole");
        check(o.d.corrupt == 0 && o.d.in_order, "no corrupt packet, order kept");
        check(o.state == CarrierRxState::Locked, "locked at the end");
        if (notify)
            check(m.first + 3 >= 28 && m.last < next + 1, "only the packets from the hole to the next preamble are lost");
        else
            check(m.n == 0 && bad == 0, "no notice: no packet lost and no codeword fails, the frame cut included");
        if (notify) {
            check(st_after_notice == CarrierRxState::Searching && o.loss == CarrierLockLoss::SamplesLost,
                  "notifySamplesLost() drops the lock as SamplesLost");
            check(o.st.locks_lost == 1 && o.st.acquisitions == 2, "one lock lost with notice, and one made again");
            check(bad == 0, "with notice no codeword fails (the lock is dropped before the bad samples)");
        } else {
            // The pilots show the step inside the frame it lies in: the samples
            // go in as a gap, to the sample, under the same lock, and the next
            // preamble stands where it is expected.
            check(o.st.locks_lost == 0 && o.st.acquisitions == 1 && o.st.window_realigned == 0 && slip.slips == 1 &&
                      slip.last == 37,
                  "the dropped samples are put back to the sample, and the lock is kept");
        }
    }
}

// ---------------------------------------------------------------------------
// 7. Transmitter restart
// ---------------------------------------------------------------------------

// The stream position of a wall-clock time.
AirTxPosition clockPosition(const CarrierLinkConfig& cfg, double seconds) {
    constexpr uint64_t kEpochNs = 1'800'000'000ull * 1'000'000'000ull;
    return airPositionAt(cfg.air.plan, cfg.air.frame, cfg.air.preamble_long_syms, cfg.air.preamble_every_frames,
                         kEpochNs + static_cast<uint64_t>(seconds * 1e9));
}

enum class Restart { ClockNoPause, ClockAfterPause, ClockStepsBack, Discontinuity };

// `before` frames, the restart, and 100 frames. The receiver stays on the air
// throughout.
void restartCase(const CarrierLinkConfig& cfg, Restart how, size_t before, double esn0_db, uint32_t seed) {
    CarrierTx first(cfg), second(cfg);
    Packets pk(0x7E510000u + seed);
    Timed t;
    const AirTxPosition start = clockPosition(cfg, 0.0);
    check(first.restart(start), "the transmitter starts where the clock says");
    t.emit(first, pk, before);
    CarrierTx* tx = &first;
    const size_t queued = first.queuedBytes();
    // Frames the first transmitter still owed for what it had taken from its
    // queue: what a restart can cost ahead of it.
    const size_t owed = first.framesUntilSent();
    // The counter the last frame on the air must carry. markDiscontinuity()
    // moves on to the next preamble slot.
    const size_t P = cfg.air.preamble_every_frames;
    size_t last_counter = start.frame + (before + P - 1) / P * P;
    if (how == Restart::Discontinuity) {
        first.markDiscontinuity();
    } else {
        // Another run of the program: a new transmitter, a new queue, and the
        // clock's position. What the first one had not sent is gone.
        const double pause = how == Restart::ClockNoPause ? 0.0 : 1.7;
        const double now = static_cast<double>(t.s.x.size()) / cfg.ofdm.sample_rate + pause
                           - (how == Restart::ClockStepsBack ? 90.0 : 0.0);
        t.s.x.insert(t.s.x.end(), static_cast<size_t>(pause * cfg.ofdm.sample_rate), ComplexSample(0.f, 0.f));
        const AirTxPosition at = clockPosition(cfg, now);
        check(second.restart(at), "the new transmitter starts where the clock says");
        last_counter = at.frame;
        tx = &second;
    }
    t.emit(*tx, pk, 100);
    t.finishUp(*tx);
    last_counter += t.s.frames - before - 1;   // the frames of the drain included
    addNoise(t.s.x, sigma2For(cfg, esn0_db), 0x7E51u + seed);
    CarrierRx rx(cfg);
    feedChunks(rx, t.s.x, 4800);
    const RxOut o = finish(rx, pk.sent);
    const Missing m = missingOf(o.d, t, pk.sent.size());
    const char* names[] = {"clock, no pause", "clock, 1.7 s pause", "clock stepped back", "markDiscontinuity()"};
    char msg[320];
    std::snprintf(msg, sizeof msg,
        "mode %u, %s after %zu frames: acquisitions %llu, locks lost %llu, %zu of %zu packets missing, pushed at frames "
        "%zu to %zu, %zu corrupt, %zu bytes queued and %zu frames owed at the restart, %s",
        (unsigned)cfg.tx_mode, names[static_cast<int>(how)], before, (unsigned long long)o.st.acquisitions,
        (unsigned long long)o.st.locks_lost, m.n, pk.sent.size(), m.first, m.last, o.d.corrupt, queued, owed,
        o.state == CarrierRxState::Locked ? "locked" : "searching");
    std::printf("  %s\n", msg);
    check(o.d.corrupt == 0 && o.d.in_order, msg);
    check(o.state == CarrierRxState::Locked && o.st.locks_lost <= 1, msg);
    check(!o.frames.empty() && o.frames.back().counter == last_counter % kAirSuperframeFrames,
          "the receiver ends on the counter of the restarted stream (" + std::to_string(last_counter % kAirSuperframeFrames) +
              ", read " + std::to_string(o.frames.empty() ? -1 : static_cast<int>(o.frames.back().counter)) + ")");
    // Nothing pushed after the restart is lost, and before it only what was not
    // on the air yet: what still waited in the queue (a new transmitter starts
    // with an empty one) or had been taken from it and not sent.
    const double per_frame = carrierNetBitrate(cfg, cfg.tx_mode) * frameSeconds(cfg) / 8.0;
    const size_t lag = static_cast<size_t>(std::ceil(static_cast<double>(queued) / per_frame)) + owed + 2;
    // After a pause the pilots can show the station before its one preamble is
    // taken, and then from the second frame on (4 of 60 runs in mode 8).
    const size_t late = how == Restart::ClockAfterPause && cfg.air.preambles != AirPreambles::Cadence ? 1 : 0;
    check(m.n == 0 || (m.first + lag >= before && m.last < before + late), msg);
}

void testTxRestart(const std::vector<ModeCase>& modes) {
    std::printf("=== 7: transmitter restart while locked ===\n");
    for (const ModeCase* mc : {&modes[0], &modes[3]}) {
        const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), mc->mode);
        const double esn0 = mc->loss1_db + 3.0;
        uint32_t seed = mc->mode;
        for (Restart how : {Restart::ClockNoPause, Restart::ClockAfterPause, Restart::ClockStepsBack})
            restartCase(cfg, how, 40, esn0, ++seed);
        // Off the preambles' cadence: the frames to the next preamble slot are
        // skipped.
        for (size_t k : {size_t(25), size_t(27), size_t(38)}) restartCase(cfg, Restart::Discontinuity, k, esn0, ++seed);
    }
}

// ---------------------------------------------------------------------------
// 12. Unreported slips do not trap the receiver
// ---------------------------------------------------------------------------

// One run: 100 frames, an unreported drop of `slip` samples in frame 25, noise
// at `esn0_db`, input in chunks of `chunk` samples.
struct SlipRun {
    size_t missing = 0, first = 0, last = 0, acq = 0, lost = 0, cadence = 0, corrupt = 0;
    bool locked = false, in_order = false;
};

SlipRun slipRun(const CarrierLinkConfig& cfg, long slip, double esn0_db, uint32_t seed, size_t chunk) {
    CarrierTx tx(cfg);
    Packets pk(0x5110000u + seed);
    Timed t;
    t.emit(tx, pk, 100);
    t.finishUp(tx);
    const size_t at = t.at[25] + carrierFrameSamples(cfg) / 2;
    const ComplexBuf& s = t.s.x;
    ComplexBuf x(s.begin(), s.begin() + static_cast<ptrdiff_t>(at));
    if (slip > 0) {
        x.insert(x.end(), s.begin() + static_cast<ptrdiff_t>(at) + slip, s.end());
    } else {   // a repeat: the last -slip samples again
        x.insert(x.end(), s.begin() + static_cast<ptrdiff_t>(at) + slip, s.begin() + static_cast<ptrdiff_t>(at));
        x.insert(x.end(), s.begin() + static_cast<ptrdiff_t>(at), s.end());
    }
    addNoise(x, sigma2For(cfg, esn0_db), seed);
    CarrierRx rx(cfg);
    for (size_t i = 0; i < x.size(); i += chunk)
        rx.process(x.data() + i, std::min(chunk, x.size() - i));
    const RxOut o = finish(rx, pk.sent);
    const Missing m = missingOf(o.d, t, pk.sent.size());
    SlipRun r;
    r.missing = m.n; r.first = m.first; r.last = m.last;
    r.acq = o.st.acquisitions; r.lost = o.st.locks_lost; r.cadence = cfg.air.preamble_every_frames;
    r.corrupt = o.d.corrupt; r.in_order = o.d.in_order;
    r.locked = o.state == CarrierRxState::Locked;
    return r;
}

void testSlipRecovery(const std::vector<ModeCase>& modes) {
    std::printf("=== 12: unreported slips do not trap the receiver ===\n");
    // The failure this guards: one unreported drop of 150 samples, and a
    // receiver that re-acquired at the same phase of the transmitted stream
    // every time, on a sidelobe of the preamble. carrier_rx_loss_test slip
    // checks drops and repeats on mode 48; here is the four-fold repeated mode
    // the failure was seen on, with other noise, chunk sizes, and floors.
    const ModeCase& floor_mode = modes[2];                       // BPSK 1/2 x4
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), floor_mode.mode);
    size_t worst = 0, runs = 0, bad = 0;
    auto gate = [&](const CarrierLinkConfig& c, const char* what, long slip, double esn0, uint32_t seed, size_t chunk) {
        const SlipRun r = slipRun(c, slip, esn0, seed, chunk);
        ++runs;
        const size_t until = r.missing ? r.last : 0;
        worst = std::max(worst, until);
        // Recovered: every packet pushed from two preamble intervals after the
        // slip on arrives.
        const bool ok = r.locked && r.lost <= 1 && r.acq <= 2 && r.corrupt == 0 && r.in_order &&
                        (r.missing == 0 || (r.first + 20 >= 25 && r.last < 25 + 2 * r.cadence));
        if (!ok) ++bad;
        std::printf("  %s%s: slip %ld, Es/N0 %.1f dB, seed %u, chunk %zu: %zu packets missing (frames %zu to %zu), acq %zu, lost %zu, %zu corrupt, %s\n",
                    ok ? "" : "[FAIL] ", what, slip, esn0, seed, chunk, r.missing, r.first, r.last, r.acq, r.lost, r.corrupt,
                    r.locked ? "locked" : "searching");
        check(ok, std::string(what) + ": recovers within two preamble intervals");
    };
    for (uint32_t seed : {3u, 4u, 5u})
        for (size_t chunk : {size_t(1000), size_t(100000000)}) {
            gate(cfg, "floor mode, slip 150, high SNR", 150, 20.0, seed, chunk);
            gate(cfg, "floor mode, slip 150, 1 % point + 3 dB", 150, floor_mode.loss1_db + 3.0, seed, chunk);
        }
    // Other slip sizes, both directions.
    for (long slip : {60L, 100L, 200L, 250L, 300L, 500L, -150L})
        gate(cfg, "floor mode", slip, floor_mode.loss1_db + 3.0, 3u, 4800);
    // The other two floors.
    for (uint8_t fm : {uint8_t(48), uint8_t(8)}) {
        const CarrierLinkConfig c2 = makeCfg(defaultOfdm(), fm);
        for (long slip : {150L, 500L})
            gate(c2, fm == 48 ? "floor mode 48" : "floor mode 8", slip, 12.0, 3u, 4800);
    }
    std::printf("  %zu runs, last lost packet pushed at frame %zu at the latest (slip in 25), %zu outside the gate\n", runs, worst, bad);
}

// ---------------------------------------------------------------------------
// 13. Configurations with long symbols and large FFTs
// ---------------------------------------------------------------------------

void testBigConfigs() {
    std::printf("=== 13: long symbols, large FFT ===\n");
    // Every configuration makeCarrierLinkConfig accepts must decode: the receive
    // buffer is sized from the configuration. A symbol just under 0.1 s is the
    // longest there is (a frame has two symbols at least).
    struct Case { const char* name; OFDMParams o; size_t frames; };
    std::vector<Case> cases;
    { OFDMParams o; o.fft_size = 4096; o.sample_rate = 48000; cases.push_back({"FFT 4096 at 48 kHz, QPSK 1/2", o, 12}); }
    { OFDMParams o; o.fft_size = 8192; o.sample_rate = 96000; cases.push_back({"FFT 8192 at 96 kHz, QPSK 1/2", o, 12}); }
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    for (const Case& c : cases) {
        const CarrierLinkConfig cfg = makeCfg(c.o, q);
        for (const uint32_t seed : {0xB16Cu, 11u, 3u}) {
            CarrierTx tx(cfg);
            Packets pk(0xB16C0000u + seed);
            Sig s = transmit(tx, pk, c.frames);
            drain(tx, s);
            addNoise(s.x, sigma2For(cfg, 30.0), seed);
            // A burst needs trailing samples: see CarrierRx::process.
            s.x.insert(s.x.end(), 3 * carrierPreambleSamples(cfg), ComplexSample(0.f, 0.f));
            CarrierRx rx(cfg);
            feedChunks(rx, s.x, 4800);
            const RxOut o = finish(rx, pk.sent);
            char msg[300];
            std::snprintf(msg, sizeof msg, "%s, seed %u: frame %.3f s, %zu frames sent, %zu packets of %zu back, %zu corrupt, %llu acquisitions",
                          c.name, seed, frameSeconds(cfg), s.frames, o.d.ids.size(), pk.sent.size(), o.d.corrupt,
                          (unsigned long long)o.st.acquisitions);
            std::printf("  %s\n", msg);
            // The frames of the signal only: the receiver cuts frames out of the
            // trailing silence too.
            std::vector<CarrierRxFrame> signal(o.frames.begin(), o.frames.begin() + static_cast<ptrdiff_t>(std::min(o.frames.size(), s.frames)));
            check(allBack(o.d, pk.sent.size()) && !pk.sent.empty() && o.st.acquisitions == 1 && signal.size() == s.frames &&
                      badCodewords(signal) == 0, msg);
        }
    }
    // A configuration that cannot run is refused with a sentence that says what
    // to change.
    auto refused = [](const char* name, const OFDMParams& o, uint8_t mode, const char* says, const char* advice) {
        CarrierModes m;
        m.declared = {mode};
        std::string what;
        try { makeCarrierLinkConfig(o, m); }
        catch (const std::invalid_argument& e) { what = e.what(); }
        std::printf("  %s: %s\n", name, what.empty() ? "built" : what.c_str());
        check(what.find(says) != std::string::npos && what.find(advice) != std::string::npos,
              std::string(name) + ": refused with an actionable sentence");
    };
    auto narrow = [](int nc) {
        OFDMParams o; o.fft_size = 256; o.sample_rate = 48000; o.explicit_runs = {run(8, nc)};
        return o;
    };
    refused("4 carriers", narrow(4), kLinkModeLowRateFrom, "too few for a preamble the receiver can acquire", "Widen the carrier");
    refused("12 carriers", narrow(12), kLinkModeLowRateFrom, "the frame counter pattern needs at least 8", "carrier runs");
    for (const auto& big : {std::pair<uint32_t, uint32_t>{8192, 48000}, {16384, 96000}}) {
        OFDMParams o; o.fft_size = static_cast<uint16_t>(big.first); o.sample_rate = big.second;
        refused(big.first == 8192 ? "FFT 8192 at 48 kHz" : "FFT 16384 at 96 kHz", o, q, "at least 2 symbols", "smaller FFT");
    }
}

// ---------------------------------------------------------------------------
// 9. Mode changes
// ---------------------------------------------------------------------------

// Frames after a change of mode by which the receiver delivers again. It reads
// the new word at the preamble the change starts with while it goes on cutting
// frames on the old mode, moves its lock, and cuts those frames again.
constexpr long kModeChangeFrames = 8;

void testModeChange() {
    std::printf("=== 9: setMode mid-stream ===\n");
    const uint8_t m_qpsk = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const uint8_t m_q64  = static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_2_3, 1));
    const uint8_t m_low  = kLinkModeLowRateFrom;
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), m_qpsk, {m_qpsk, m_q64, m_low});
    CarrierTx tx(cfg);
    Packets pk(0x30DE0000u);
    Timed t;
    // The receiver is not told of a change: it finds it in the pilots and moves
    // its lock. `change` holds the first frame of each new mode.
    std::vector<size_t> change;
    t.emit(tx, pk, 20);
    for (uint8_t m : {m_q64, m_low}) {
        if (!tx.setMode(m)) { check(false, "setMode refused a declared mode"); return; }
        const AirTxPosition asked{tx.superframe(), tx.frameCounter()};
        const uint64_t at = tx.pendingSuperframe() * kAirSuperframeFrames;
        check(tx.pendingMode() == m && tx.pendingSuperframe() >= asked.superframe + 1 && tx.pendingSuperframe() <= asked.superframe + 2,
              "the change is scheduled for a superframe start 1 to 2 superframes later");
        while (tx.superframe() * kAirSuperframeFrames + tx.frameCounter() < at) t.emit(tx, pk, 1);
        change.push_back(t.s.frames);
        t.emit(tx, pk, 60);
        check(tx.mode() == m && tx.pendingMode() < 0, "the new mode is in force");
    }
    t.finishUp(tx);
    addNoise(t.s.x, sigma2For(cfg, 28.0), 0x30DEu);
    CarrierRx rx(cfg);
    feedChunks(rx, t.s.x, 4800);
    const RxOut o = finish(rx, pk.sent);
    const Missing m = missingOf(o.d, t, pk.sent.size());
    // How far from a change each lost packet was pushed.
    std::vector<bool> got(pk.sent.size(), false);
    for (uint32_t id : o.d.ids) got[id] = true;
    size_t outside = 0;
    long before = 0, after = 0;
    for (size_t id = 0; id < got.size(); ++id) {
        if (got[id]) continue;
        const long f = static_cast<long>(t.frameOfPacket(static_cast<uint32_t>(id)));
        long d = 1000000;
        for (size_t c : change) {
            const long e = f - static_cast<long>(c);
            if (std::labs(e) < std::labs(d)) d = e;
        }
        before = std::min(before, d);
        after = std::max(after, d);
        if (d < -12 || d >= kModeChangeFrames) ++outside;
    }
    char msg[320];
    std::snprintf(msg, sizeof msg,
        "%zu frames, changes at %zu and %zu, %zu of %zu packets missing, pushed %ld to %ld frames from a change, "
        "acquisitions %llu, locks lost %llu, moved %llu, %zu corrupt, lastMode %u",
        t.s.frames, change[0], change[1], m.n, pk.sent.size(), before, after, (unsigned long long)o.st.acquisitions,
        (unsigned long long)o.st.locks_lost, (unsigned long long)o.st.lock_moves, o.d.corrupt, (unsigned)rx.lastMode().mode);
    std::printf("  %s\n", msg);
    check(o.d.corrupt == 0 && o.d.in_order, "no wrong data across two mode changes");
    check(outside == 0 && !o.d.ids.empty() && o.d.ids.back() + 1 == pk.sent.size(),
          "packets are lost only around a change, and the receiver is back within kModeChangeFrames of it");
    check(o.st.locks_lost == 0 && o.st.acquisitions == 1 && o.st.lock_moves == 2 && o.state == CarrierRxState::Locked,
          "one lock, moved once for each change");
    check(rx.lastMode().valid && rx.lastMode().mode == m_low, "lastMode() is the last decoded mode");
}

const Section kSections[] = {
    {"signal_removed", false, [](const Modes& modes) { testSignalRemoved(modes); }},
    {"samples_dropped", false, [](const Modes& modes) { testSamplesDropped(modes); }},
    {"slip_recovery", false, [](const Modes& modes) { testSlipRecovery(modes); }},
    {"big_configs", false, [](const Modes&) { testBigConfigs(); }},
    {"tx_restart", false, [](const Modes& modes) { testTxRestart(modes); }},
    {"mode_change", false, [](const Modes&) { testModeChange(); }},
};

} // namespace
} // namespace cltest

using namespace cltest;

int main(int argc, char** argv) {
    try {
        if (argc == 5 && std::string(argv[1]) == "--slip") {
            const std::vector<ModeCase> modes = modeCases();
            const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), modes[2].mode);
            const SlipRun r = slipRun(cfg, std::atol(argv[2]), std::atof(argv[3]), static_cast<uint32_t>(std::atoi(argv[4])), 4800);
            std::printf("slip %s: %zu packets missing (frames %zu to %zu), acq %zu, lost %zu, %zu corrupt\n", argv[2],
                        r.missing, r.first, r.last, r.acq, r.lost, r.corrupt);
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--slips") {
            const std::vector<ModeCase> modes = modeCases();
            testSamplesDropped(modes);
            testSlipRecovery(modes);
            std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
            return g_failures == 0 ? 0 : 1;
        }
        if (argc == 2 && std::string(argv[1]) == "--big") { testBigConfigs(); return g_failures == 0 ? 0 : 1; }
        return runProgram(argc, argv, "carrier_link_recovery_test", "|--slip|--slips|--big",
                          kSections, sizeof kSections / sizeof kSections[0]);
    } catch (const std::exception& e) {
        std::printf("EXCEPTION: %s\n", e.what());
        return 2;
    }
}
