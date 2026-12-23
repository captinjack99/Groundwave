/**
 * @file carrier_link_recovery_test.cpp
 * @brief One program of the carrier link tests; the numbered list of what is
 *        checked is in carrier_link_test_common.hpp.
 */
#include "carrier_link_test_common.hpp"

namespace cltest {
namespace {

// ---------------------------------------------------------------------------
// 5 and 6. Signal removed, samples dropped
// ---------------------------------------------------------------------------

void testSignalRemoved(const std::vector<ModeCase>& modes) {
    std::printf("=== 5: signal removed for 1 s ===\n");
    const ModeCase& q = modes[0];
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode, q.mode);
    CarrierTx tx(cfg);
    Packets pk(0x51600000u);
    const Sig s = transmit(tx, pk, 70);
    const size_t fs = carrierFrameSamples(cfg);
    const size_t gone_from = 25 * fs + fs / 3;                 // mid-frame
    const size_t gone_to   = gone_from + cfg.ofdm.sample_rate; // 1 s
    ComplexBuf x = s.x;
    for (size_t i = gone_from; i < gone_to && i < x.size(); ++i) x[i] = ComplexSample(0.f, 0.f);
    // High SNR: the noise alone must sit more than 20 dB below the signal for the
    // signal-gone rule to apply.
    addNoise(x, sigma2For(cfg, 35.0), 0x5160u);
    CarrierRx rx(cfg);
    feedChunks(rx, x, 4800);
    const RxOut o = finish(rx, pk.sent);
    // The first frame whose preamble starts after the signal came back: the
    // receiver can lock from there. Frame f's preamble is at the start of
    // frame f when f is a multiple of the cadence; walk the stream by samples.
    const size_t P = cfg.preamble_every_frames;
    const size_t ps = carrierPreambleSamples(cfg);
    size_t back_frame = 0;
    {
        size_t pos = 0;
        for (size_t f = 0; f < s.frames; ++f) {
            if (f % P == 0) {
                if (pos >= gone_to) { back_frame = f; break; }
                pos += ps;
            }
            pos += fs;
        }
    }
    size_t ok_frames = 0;
    for (const auto& f : o.frames) if (f.link.codewords_ok > 0) ++ok_frames;
    char msg[300];
    std::snprintf(msg, sizeof msg,
        "lost %llu (signal gone %llu, last loss %d), acquisitions %llu, %zu packets of %zu sent, %zu corrupt, state %s, "
        "first frame back %zu, %zu frames decoded, frames_skipped %llu",
        (unsigned long long)o.st.locks_lost, (unsigned long long)o.st.signal_gone, (int)o.loss,
        (unsigned long long)o.st.acquisitions, o.d.ids.size(), pk.sent.size(), o.d.corrupt,
        o.state == CarrierRxState::Locked ? "locked" : "searching", back_frame, ok_frames,
        (unsigned long long)o.st.frames_skipped);
    std::printf("  %s\n", msg);
    check(o.st.signal_gone == 1 && o.st.locks_lost == 1, "dropped as SignalGone exactly once");
    check(o.st.acquisitions == 2 && o.state == CarrierRxState::Locked, "re-acquired at the next preamble and locked at the end");
    check(o.d.corrupt == 0 && o.d.in_order, "no corrupt packet, order kept");
    // Every frame from the first preamble after the return decodes, and the
    // packets they carry come back: the newest delivered packet is within the
    // last 4 frames' worth of what was sent (the transmit queue is kept two
    // frames ahead, so the last 2 frames' packets are never on air).
    const size_t after_back = s.frames - back_frame;
    size_t tail_ok = 0;
    for (size_t i = o.frames.size() >= after_back ? o.frames.size() - after_back : 0; i < o.frames.size(); ++i)
        if (o.frames[i].link.codewords_ok > 0) ++tail_ok;
    check(back_frame > 0 && tail_ok == std::min(after_back, o.frames.size()),
          "every frame from the first preamble after the return decodes");
    const size_t per_frame_pk = pk.sent.size() / (s.frames + 2) + 1;
    check(!o.d.ids.empty() && o.d.ids.back() + 4 * per_frame_pk >= pk.sent.size(),
          "packets resume: the newest delivered is within 4 frames of the newest sent");
    // The frames that passed with no lock are estimated from the samples consumed:
    // the silence lasts 9.8 frames and the wait for the next preamble the rest.
    check(o.st.frames_skipped >= 5 && o.st.frames_skipped <= back_frame - 25 + 1,
          "frames_skipped is the frames that passed with no lock, not one per loss");
}

void testSamplesDropped(const std::vector<ModeCase>& modes) {
    std::printf("=== 6: 37 samples dropped ===\n");
    const ModeCase& q = modes[0];
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode, q.mode);
    for (bool notify : {false, true}) {
        CarrierTx tx(cfg);
        Packets pk(0x37000000u + (notify ? 1u : 0u));
        const Sig s = transmit(tx, pk, 90);
        const size_t fs = carrierFrameSamples(cfg);
        const size_t hole = 25 * fs + fs / 2;   // 25 frames in; preambles are at 0, 10, 20 and 30 frames
        ComplexBuf x(s.x.begin(), s.x.begin() + static_cast<ptrdiff_t>(hole));
        x.insert(x.end(), s.x.begin() + static_cast<ptrdiff_t>(hole + 37), s.x.end());
        addNoise(x, sigma2For(cfg, q.loss1_db + 3.0), 0x3737u);
        CarrierRx rx(cfg);
        feedChunks(rx, ComplexBuf(x.begin(), x.begin() + static_cast<ptrdiff_t>(hole)), 4800);
        const size_t acq_before = rx.stats().acquisitions;
        if (notify) rx.notifySamplesLost();
        const CarrierRxState st_after_notice = rx.state();
        feedChunks(rx, ComplexBuf(x.begin() + static_cast<ptrdiff_t>(hole), x.end()), 4800);
        const RxOut o = finish(rx, pk.sent);
        char msg[300];
        std::snprintf(msg, sizeof msg,
            "%s: lost %llu (last loss %d), acquisitions %llu, state %s, %zu packets of %zu sent, %zu corrupt",
            notify ? "with notice" : "no notice", (unsigned long long)o.st.locks_lost, (int)o.loss,
            (unsigned long long)o.st.acquisitions, o.state == CarrierRxState::Locked ? "locked" : "searching",
            o.d.ids.size(), pk.sent.size(), o.d.corrupt);
        std::printf("  %s\n", msg);
        {
            std::string fl;
            for (size_t i = 0; i < o.frames.size(); ++i)
                if (o.frames[i].link.codewords_ok == 0) fl += " " + std::to_string(i);
            std::printf("    frames cut %zu, failed frames:%s\n", o.frames.size(), fl.empty() ? " none" : fl.c_str());
        }
        check(acq_before == 1, "locked before the hole");
        if (notify) {
            check(st_after_notice == CarrierRxState::Searching && o.loss == CarrierLockLoss::SamplesLost,
                  "notifySamplesLost() drops the lock as SamplesLost");
            // Recovery at the very next preamble: 30 frames in, i.e. the frames from
            // the hole to there are lost and nothing after it is.
        }
        if (notify) {
            check(o.st.locks_lost == 1, "lock lost with notice");
            check(o.st.acquisitions == 2 && o.state == CarrierRxState::Locked, "re-acquired and locked at the end");
            // The next preamble is at frame 30 of 90: frames cut = 25 before the hole
            // plus the 60 from frame 30 on (the last one may still be short).
            check(o.frames.size() >= 25 + 59, "re-acquired at the very next preamble");
        } else {
            // The frames after the hole are 37 samples early (more than half the cyclic
            // prefix of 32, inside the two cyclic prefixes the periodic check reaches),
            // so the periodic preamble is not where the count says it is: the receiver
            // finds it there, moves the window to it, and keeps the lock. Measured: 5
            // frames fail (25 to 29, the frames up to the preamble at 30), 0 locks
            // lost, 1 window move, 1 acquisition. (Before the check reached two cyclic
            // prefixes: 1 lock lost as SamplesLost, 2 acquisitions, the same 5 frames.)
            // The gate is one preamble cadence; it was 20 frames (the no-frame limit
            // allowed 43) before the receiver checked the periodic preamble.
            size_t failed = 0;
            for (const auto& f : o.frames) if (f.link.codewords_ok == 0) ++failed;
            std::printf("    lock %s; %zu frames failed; window moved back %llu times\n",
                        o.st.locks_lost ? "lost and re-acquired" : "kept", failed, (unsigned long long)o.st.window_realigned);
            check(o.state == CarrierRxState::Locked && failed <= cfg.preamble_every_frames,
                  "recovered at the next preamble: at most one cadence of frames fail");
            check(o.st.locks_lost == 0 && o.st.window_realigned == 1,
                  "the displaced preamble, inside the check's reach, moves the window once and keeps the lock");
        }
        check(o.d.corrupt == 0 && o.d.in_order, "no corrupt packet, order kept");
        // Frames after the recovery all decode: the last 20 frames.
        size_t tail_ok = 0, tail_n = 0;
        for (size_t i = o.frames.size() >= 20 ? o.frames.size() - 20 : 0; i < o.frames.size(); ++i) {
            ++tail_n; if (o.frames[i].link.codewords_ok > 0) ++tail_ok;
        }
        check(tail_ok == tail_n && tail_n > 0, "the last 20 frames decode");
        if (notify) {
            // Count frames lost: those between the hole and the next preamble (frame 30).
            // Frames reported are the locked ones only; the number after the loss
            // that failed must be zero.
            size_t failed = 0;
            for (const auto& f : o.frames) if (f.link.codewords_ok == 0) ++failed;
            check(failed == 0, "with notice no frame fails (the lock is dropped before the bad frames)");
        }
    }
}

// ---------------------------------------------------------------------------
// 7. Transmitter restart
// ---------------------------------------------------------------------------

void testTxRestart(const std::vector<ModeCase>& modes) {
    std::printf("=== 7: transmitter restart while locked ===\n");
    const ModeCase& q = modes[0];
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode, q.mode);
    const size_t P = cfg.preamble_every_frames;
    CarrierTx tx1(cfg);
    Packets pk1(0x7E510001u);
    Sig a = transmit(tx1, pk1, 2 * P);          // the receiver expects a preamble at frame 2P
    CarrierTx tx2(cfg);                         // counter back to 0, first frame carries a preamble
    Packets pk2(0x7E510002u);
    Sig b = transmit(tx2, pk2, 3 * P);
    ComplexBuf x = a.x;
    x.insert(x.end(), b.x.begin(), b.x.end());
    addNoise(x, sigma2For(cfg, q.loss1_db + 3.0), 0x7E51u);
    CarrierRx rx(cfg);
    feedChunks(rx, x, 4800);
    const auto st = rx.stats();
    const auto frames = rx.takeFrames();
    size_t failed_after = 0;
    for (size_t i = 2 * P; i < frames.size(); ++i) if (frames[i].link.codewords_ok == 0) ++failed_after;
    size_t failed_before = 0;
    for (size_t i = 0; i < 2 * P && i < frames.size(); ++i) if (frames[i].link.codewords_ok == 0) ++failed_before;
    char msg[240];
    std::snprintf(msg, sizeof msg, "%zu frames cut (%zu sent), failed before %zu, after the restart %zu, acquisitions %llu, lost %llu",
                  frames.size(), 5 * P, failed_before, failed_after, (unsigned long long)st.acquisitions,
                  (unsigned long long)st.locks_lost);
    std::printf("  %s\n", msg);
    check(frames.size() == 5 * P, "every frame was cut");
    check(failed_before == 0, "no failed frame before the restart");
    check(failed_after <= 1, "at most one frame lost at the restart");
    check(st.acquisitions == 1 && st.locks_lost == 0, "no lock loss");

    // Off the receiver's cadence: reset() and markDiscontinuity() after
    // frames the receiver does not expect a preamble at. The transmitter's new
    // preamble is not where the receiver's count puts one; the receiver finds
    // that out at its next expected preamble and takes the transmitter's next
    // one, so at most one cadence of frames is lost. Measured (QPSK 1/2,
    // cadence 10): restart after frame 11, 15, 25, 27, 38 lost 9, 5, 5, 3, 2
    // frames, 1 lock loss each; the receiver took 4.4 to 5.6 s (43 to 55
    // frames) before it checked the preamble.
    for (int kind = 0; kind < 2; ++kind) {
        for (size_t k : {size_t(11), size_t(15), size_t(25), size_t(27), size_t(38)}) {
            CarrierTx t1(cfg);
            Packets p1(0x7E520001u + static_cast<uint32_t>(k));
            Sig a1 = transmit(t1, p1, k);
            if (kind == 0) t1.reset(); else t1.markDiscontinuity();
            const Sig b1 = transmit(t1, p1, 5 * P);
            ComplexBuf y = a1.x;
            y.insert(y.end(), b1.x.begin(), b1.x.end());
            addNoise(y, sigma2For(cfg, q.loss1_db + 3.0), 0x7E52u + static_cast<uint32_t>(k));
            CarrierRx rx1(cfg);
            feedChunks(rx1, y, 4800);
            const auto fr1 = rx1.takeFrames();
            size_t failed1 = 0;
            for (const auto& f : fr1) if (f.link.codewords_ok == 0) ++failed1;
            size_t tail_ok1 = 0;
            for (size_t i = fr1.size() >= 20 ? fr1.size() - 20 : 0; i < fr1.size(); ++i)
                if (fr1[i].link.codewords_ok > 0) ++tail_ok1;
            char m1[240];
            std::snprintf(m1, sizeof m1, "%s after frame %zu: %zu frames failed (cadence %zu), acquisitions %llu, lost %llu",
                          kind == 0 ? "reset()" : "markDiscontinuity()", k, failed1, P,
                          (unsigned long long)rx1.stats().acquisitions, (unsigned long long)rx1.stats().locks_lost);
            std::printf("  %s\n", m1);
            check(failed1 <= P && tail_ok1 == std::min<size_t>(20, fr1.size()) && rx1.stats().locks_lost <= 1, m1);
        }
    }
}

// ---------------------------------------------------------------------------
// 12. Unreported slips do not trap the receiver
// ---------------------------------------------------------------------------

// One run: 200 frames, an unreported drop of `slip` samples at frame 15.5,
// noise at `esn0_db`, input in chunks of `chunk` samples.
struct SlipRun { size_t failed = 0, acq = 0, lost = 0, cadence = 0, tail_ok = 0, tail_n = 0, corrupt = 0; bool locked = false; };

SlipRun slipRun(const CarrierLinkConfig& cfg, long slip, double esn0_db, uint32_t seed, size_t chunk) {
    CarrierTx tx(cfg);
    Packets pk(0x5110000u + seed);
    const Sig s = transmit(tx, pk, 200);
    const size_t P = cfg.preamble_every_frames;
    const size_t fs = carrierFrameSamples(cfg), ps = carrierPreambleSamples(cfg);
    // The hole is in the middle of frame 15, after the preambles of frames 0,
    // P, 2P, ... up to 15.
    const size_t n_pre = P ? 15 / P + 1 : 1;
    const size_t at = 15 * fs + fs / 2 + n_pre * ps;
    ComplexBuf x(s.x.begin(), s.x.begin() + static_cast<ptrdiff_t>(at));
    if (slip > 0) {
        x.insert(x.end(), s.x.begin() + static_cast<ptrdiff_t>(at) + slip, s.x.end());
    } else {   // a repeat: the last -slip samples again
        x.insert(x.end(), s.x.begin() + static_cast<ptrdiff_t>(at) + slip, s.x.begin() + static_cast<ptrdiff_t>(at));
        x.insert(x.end(), s.x.begin() + static_cast<ptrdiff_t>(at), s.x.end());
    }
    addNoise(x, sigma2For(cfg, esn0_db), seed);
    CarrierRx rx(cfg);
    for (size_t i = 0; i < x.size(); i += chunk)
        rx.process(x.data() + i, std::min(chunk, x.size() - i));
    const RxOut o = finish(rx, pk.sent);
    SlipRun r;
    for (const auto& f : o.frames) if (f.link.codewords_ok == 0) ++r.failed;
    for (size_t i = o.frames.size() >= 20 ? o.frames.size() - 20 : 0; i < o.frames.size(); ++i) {
        ++r.tail_n; if (o.frames[i].link.codewords_ok > 0) ++r.tail_ok;
    }
    r.acq = o.st.acquisitions; r.lost = o.st.locks_lost; r.cadence = P; r.corrupt = o.d.corrupt;
    r.locked = o.state == CarrierRxState::Locked;
    return r;
}

void testSlipRecovery(const std::vector<ModeCase>& modes) {
    std::printf("=== 12: unreported slips do not trap the receiver ===\n");
    // The failure this guards: FFT 256 at 48 kHz, floor mode BPSK 1/2 x4 (300 ms
    // frames, preamble every 3 frames, no-frame limit 15), one unreported drop
    // of 150 samples at frame 15.5, noise 20 dB below the signal. The receiver
    // re-acquired at the same phase of the transmitted stream every time: the
    // window opened inside the preamble's short block, the detector put the
    // preamble's start at the window's first sample, the narrow search found a
    // sidelobe of 0.47 (above the 0.45 floor) and the lock on it lasted the
    // no-frame limit. 184 of 185 frames lost, 12 lock losses, 55 s. Measured
    // after the fix (every run below): 3 frames fail (one cadence), 1 lock
    // loss, 2 acquisitions. The failure was seen with 8 PLS copies (50-symbol,
    // 300 ms frames); mode 0 now has 6 copies (the PLS rule is met with 6) and
    // its frame is 48 symbols (288 ms), the same payload, so the gates below
    // run on that plan.
    const ModeCase& floor_mode = modes[2];                       // BPSK 1/2 x4
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), floor_mode.mode, floor_mode.mode);
    check(cfg.frame.symbols_per_frame == 48 && cfg.preamble_every_frames == 3,
          "the plan of the failure with 6 PLS copies: 48-symbol frames, a preamble every 3 frames");
    size_t worst = 0, runs = 0, bad = 0;
    auto gate = [&](const CarrierLinkConfig& c, const char* what, long slip, double esn0, uint32_t seed, size_t chunk) {
        const SlipRun r = slipRun(c, slip, esn0, seed, chunk);
        ++runs;
        worst = std::max(worst, r.failed);
        const bool ok = r.failed <= r.cadence && r.locked && r.lost <= 1 && r.tail_ok == r.tail_n &&
                        r.tail_n > 0 && r.corrupt == 0;
        if (!ok) {
            ++bad;
            std::printf("  [FAIL] %s: slip %ld, Es/N0 %.1f dB, seed %u, chunk %zu: %zu frames failed (cadence %zu), acq %zu, lost %zu, last 20: %zu/%zu, %zu corrupt, %s\n",
                        what, slip, esn0, seed, chunk, r.failed, r.cadence, r.acq, r.lost, r.tail_ok, r.tail_n, r.corrupt,
                        r.locked ? "locked" : "searching");
        }
        check(ok, std::string(what) + ": recovers within one cadence");
    };
    // The failing case, at a high Es/N0 and at the mode's 1 % loss point + 3 dB:
    // three noise seeds, three chunk sizes.
    for (uint32_t seed : {3u, 4u, 5u})
        for (size_t chunk : {size_t(1000), size_t(4800), size_t(100000000)}) {
            gate(cfg, "floor mode, slip 150, high SNR", 150, 20.0, seed, chunk);
            gate(cfg, "floor mode, slip 150, 1 % point + 3 dB", 150, floor_mode.loss1_db + 3.0, seed, chunk);
        }
    // Other slip sizes, both directions.
    for (long slip : {60L, 100L, 200L, 250L, 300L, 500L, -150L})
        gate(cfg, "floor mode", slip, floor_mode.loss1_db + 3.0, 3u, 4800);
    // The other two floors.
    for (uint8_t fm : {uint8_t(48), uint8_t(8)}) {
        const CarrierLinkConfig c2 = makeCfg(defaultOfdm(), fm, fm);
        for (long slip : {150L, 500L})
            gate(c2, fm == 48 ? "floor mode 48" : "floor mode 8", slip, 12.0, 3u, 4800);
    }
    std::printf("  %zu runs, worst %zu failed frames (cadence %u), %zu outside the gate\n", runs, worst, cfg.preamble_every_frames, bad);
}

// ---------------------------------------------------------------------------
// 13. Configurations with long frames and large FFTs
// ---------------------------------------------------------------------------

void testBigConfigs() {
    std::printf("=== 13: long frames, large FFT ===\n");
    // Every configuration validateCarrierLinkConfig accepts must decode: the
    // receive buffer is sized from the configuration (a fixed 2 s never held a
    // 9.7 s frame, nor the 116,736-sample acquisition window of FFT 8192 at
    // 48 kHz). Before: 0 frames cut, one lock loss per call, forever.
    struct Case { const char* name; OFDMParams o; uint8_t floor_mode; size_t frames; };
    std::vector<Case> cases;
    {   // 8 carriers, floor mode 0: the longest frame a plan can have.
        OFDMParams o; o.fft_size = 256; o.sample_rate = 48000; o.explicit_runs = {run(8, 8)};
        cases.push_back({"FFT 256, one run of 8 carriers, floor mode 0 (9.7 s frames)", o, 0, 4});
    }
    {   // 12 carriers: second long-frame plan, 6.4 s.
        OFDMParams o; o.fft_size = 256; o.sample_rate = 48000; o.explicit_runs = {run(8, 12)};
        cases.push_back({"FFT 256, one run of 12 carriers, floor mode 0 (6.4 s frames)", o, 0, 4});
    }
    {
        OFDMParams o; o.fft_size = 8192; o.sample_rate = 48000;
        cases.push_back({"FFT 8192 at 48 kHz, floor QPSK 1/2", o, static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)), 8});
    }
    {
        OFDMParams o; o.fft_size = 16384; o.sample_rate = 96000;
        cases.push_back({"FFT 16384 at 96 kHz, floor QPSK 1/2", o, static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)), 6});
    }
    for (const Case& c : cases) {
        CarrierLinkConfig cfg;
        try {
            // The preamble's long symbols follow the floor mode (a block of 2
            // on 6 or 10 data carriers cannot reach the acquisition threshold).
            cfg = makeCarrierLinkConfig(c.o, c.floor_mode, 0.100, 1.0, c.floor_mode);
        } catch (const std::exception& e) {
            std::printf("  [FAIL] %s: refused: %s\n", c.name, e.what());
            check(false, std::string(c.name) + " builds");
            continue;
        }
        const std::string why = validateCarrierLinkConfig(cfg);
        check(why.empty(), std::string(c.name) + " validates");
        if (!why.empty()) continue;
        // Three noise seeds: with the first, FFT 16384 at 96 kHz (a window of
        // three preambles holds two, 77,824 samples each, 170k apart) went to
        // the second preamble and decoded 1 of 6 frames; seeds 11 and 3 went
        // to the first. Measured after the earliest-preamble rule in
        // acquire(): 6 of 6 with all three.
        for (const uint32_t seed : {0xB16Cu, 11u, 3u}) {
        CarrierTx tx(cfg);
        Packets pk(0xB16C0000u + static_cast<uint32_t>(c.floor_mode));
        Sig s = transmit(tx, pk, c.frames);
        addNoise(s.x, sigma2For(cfg, 30.0), seed);
        // A burst needs trailing samples: the acquisition window is 3 preambles
        // (carrier_link.hpp, CarrierRx::process).
        s.x.insert(s.x.end(), 3 * carrierPreambleSamples(cfg), ComplexSample(0.f, 0.f));
        CarrierRx rx(cfg);
        feedChunks(rx, s.x, 4800);
        const RxOut o = finish(rx, pk.sent);
        size_t ok_frames = 0;
        for (const auto& f : o.frames) if (f.link.codewords_ok > 0) ++ok_frames;
        char msg[300];
        std::snprintf(msg, sizeof msg, "%s, seed %u: frame %.2f s, %zu frames sent, %zu decoded, %zu packets back, %zu corrupt, %llu acquisitions",
                      c.name, seed, double(carrierFrameSamples(cfg)) / cfg.ofdm.sample_rate, c.frames, ok_frames,
                      o.d.ids.size(), o.d.corrupt, (unsigned long long)o.st.acquisitions);
        std::printf("  %s\n", msg);
        check(ok_frames == c.frames && o.st.acquisitions == 1 && o.d.corrupt == 0 && o.d.in_order && !o.d.ids.empty(), msg);
        }
    }
    // A configuration no receiver should be asked to hold is refused with a
    // sentence that says what to change. One run of n carriers at FFT 256,
    // 48 kHz, floor mode 0 (frame length measured by building each): 4
    // carriers have no frame of up to 4096 symbols that holds a codeword (the
    // search limit), 5 carriers need 3136 symbols (18.8 s), 6 need 2352
    // (14.1 s), both over kCarrierMaxFrameSeconds (12 s), and 7 need 1882
    // (11.3 s), which is accepted. (With 8 PLS copies, the value before the
    // copy count of mode 0 was cut to 6: 3222, 2416 and 1933 symbols.)
    {
        auto build = [](int nc, bool& threw, std::string& what, size_t& S) {
            OFDMParams o; o.fft_size = 256; o.sample_rate = 48000; o.explicit_runs = {run(8, nc)};
            threw = false; what.clear(); S = 0;
            try { S = makeCarrierLinkConfig(o, 0, 0.100, 1.0).frame.symbols_per_frame; }
            catch (const std::invalid_argument& e) { threw = true; what = e.what(); }
        };
        bool threw; std::string what; size_t S;
        build(4, threw, what, S);
        std::printf("  4 carriers, floor mode 0: %s\n", threw ? what.c_str() : "built");
        // The preamble rule refuses first at 4 carriers (2 data carriers): 16
        // long symbols read at most 32 against the 2 x ln(4 K H / 1e-6) = 44.9
        // the search threshold needs. 5 carriers (3 data carriers, 48) pass it
        // at 16 long symbols and are refused for the frame time, like 6 (the
        // threshold followed the search's 1e-6 and 89 hypotheses; it was
        // ln(4 K / 1e-9), which refused 5 carriers as unacquirable).
        check(threw && what.find("too few for a preamble the receiver can acquire") != std::string::npos &&
              what.find("Widen the carrier") != std::string::npos,
              "4 carriers: no preamble the receiver can acquire, refused with an actionable sentence");
        build(5, threw, what, S);
        std::printf("  5 carriers, floor mode 0: %s\n", threw ? what.c_str() : "built");
        check(threw && what.find("longer than the 12 s") != std::string::npos &&
              what.find("Widen the carrier") != std::string::npos,
              "5 carriers: a frame beyond kCarrierMaxFrameSeconds is refused with an actionable sentence");
        build(6, threw, what, S);
        std::printf("  6 carriers, floor mode 0: %s\n", threw ? what.c_str() : "built");
        check(threw && what.find("longer than the 12 s") != std::string::npos &&
              what.find("Widen the carrier") != std::string::npos,
              "6 carriers: a frame beyond kCarrierMaxFrameSeconds is refused with an actionable sentence");
        build(7, threw, what, S);
        check(!threw && S == 1882, "7 carriers: an 11.3 s frame (1882 symbols) is accepted");
        OFDMParams o2; o2.fft_size = 256; o2.sample_rate = 48000;
        CarrierLinkConfig c2 = makeCarrierLinkConfig(o2, 8, 0.100, 1.0);
        c2.frame.symbols_per_frame = 3000;   // 18 s
        const std::string why = validateCarrierLinkConfig(c2);
        check(!why.empty() && why.find("longer than") != std::string::npos,
              "validateCarrierLinkConfig refuses an 18 s frame");
    }
}

// ---------------------------------------------------------------------------
// 9. Mode changes
// ---------------------------------------------------------------------------

void testModeChange() {
    std::printf("=== 9: setMode mid-stream ===\n");
    const uint8_t m_bpsk4 = static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_2, 4));
    const uint8_t m_qpsk  = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const uint8_t m_q16   = static_cast<uint8_t>(findMode(Modulation::QAM16, FECRate::Rate_1_2, 1));
    const uint8_t m_q64   = static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_2_3, 1));
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), m_bpsk4, m_qpsk);
    CarrierTx tx(cfg);
    Packets pk(0x30DE0000u);
    const uint8_t seq[] = { m_qpsk, m_q64, m_bpsk4, m_q16, m_qpsk, m_q64 };
    Sig s;
    std::vector<uint8_t> sent_mode;
    for (uint8_t m : seq) {
        if (!tx.setMode(m)) { check(false, "setMode refused a mode of the sequence"); return; }
        for (int f = 0; f < 6; ++f) {
            pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
            tx.emitFrame(s.x);
            sent_mode.push_back(m);
        }
    }
    ComplexBuf x = s.x;
    addNoise(x, sigma2For(cfg, 28.0), 0x30DEu);
    CarrierRx rx(cfg);
    feedChunks(rx, x, 4800);
    const RxOut o = finish(rx, pk.sent);
    size_t failed = 0, wrong_mode = 0;
    for (size_t i = 0; i < o.frames.size(); ++i) {
        if (o.frames[i].link.codewords_ok == 0) ++failed;
        else if (i < sent_mode.size() && o.frames[i].link.mode_used != sent_mode[i]) ++wrong_mode;
    }
    bool contiguous = !o.d.ids.empty();
    for (size_t i = 0; i < o.d.ids.size(); ++i) if (o.d.ids[i] != i) { contiguous = false; break; }
    char msg[260];
    std::snprintf(msg, sizeof msg, "%zu frames, %zu failed, %zu in the wrong mode, %zu packets (%s), %zu corrupt, lastMode %u",
                  o.frames.size(), failed, wrong_mode, o.d.ids.size(), contiguous ? "contiguous" : "GAPS",
                  o.d.corrupt, (unsigned)rx.lastMode().mode);
    std::printf("  %s\n", msg);
    check(o.frames.size() == sent_mode.size(), "every frame was cut");
    check(failed == 0 && wrong_mode == 0, "no lost frame across five mode changes");
    check(contiguous && o.d.corrupt == 0, "every packet comes back in order");
    check(rx.lastMode().valid && rx.lastMode().mode == m_q64, "lastMode() is the last decoded mode");
}

// A new transmission with new timing after a pause. The first transmission
// is a frame or three, a pause that is not a whole number of frames follows (it
// carries noise like the rest of the stream, 20 dB above the floor mode's
// loss point, so the pause is only some 16 dB under the signal and the
// signal-gone rule never counts it), then a transmitter that restarts
// (markDiscontinuity) sends ten frames behind a new preamble. A locked receiver
// used to cut the frames after the first transmission blind on the old cadence,
// take the new preamble for payload, and drop the lock only at its next
// periodic check, with the new transmission mostly gone: on the default plan all
// of it, on FFT 64 a third. Every packet of the second transmission must come
// back, as on the same stream without noise, and the look-back must have acted.
struct NewTimingRun { size_t expected = 0, missing = 0, corrupt = 0; uint64_t relocks = 0, acq = 0, lost = 0; };

NewTimingRun newTimingRun(const OFDMParams& o, size_t first_frames, long gap_samples, double esn0_db, uint32_t seed) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    const CarrierLinkConfig cfg = makeCfg(o, m48, m48, 1.0, kLowRateFloor);
    CarrierTx tx(cfg);
    Packets pk1(0x4E540000u + seed);
    ComplexBuf x(1000, ComplexSample(0.f, 0.f));
    const Sig a = transmit(tx, pk1, first_frames);
    x.insert(x.end(), a.x.begin(), a.x.end());
    x.insert(x.end(), static_cast<size_t>(gap_samples), ComplexSample(0.f, 0.f));
    CarrierTx tx2(cfg);
    tx2.markDiscontinuity();
    Packets pk2(0x4E550000u + seed);
    const Sig b = transmit(tx2, pk2, 10);
    x.insert(x.end(), b.x.begin(), b.x.end());
    // The packets of the second transmission that a fresh receiver takes from
    // it alone, without noise.
    ComplexBuf alone(1000, ComplexSample(0.f, 0.f));
    alone.insert(alone.end(), b.x.begin(), b.x.end());
    alone.insert(alone.end(), 3 * carrierPreambleSamples(cfg), ComplexSample(0.f, 0.f));
    CarrierRx ref(cfg);
    feedChunks(ref, alone, 480);
    std::vector<bool> want(pk2.sent.size(), false);
    {
        LinkPacket p;
        while (ref.pop(p)) { const uint32_t id = idOf(p); if (id < pk2.sent.size() && pk2.sent[id].data == p.data) want[id] = true; }
    }
    addNoise(x, sigma2For(cfg, esn0_db), 0x4E560000u + seed);
    CarrierRx rx(cfg);
    feedChunks(rx, x, 480);
    NewTimingRun r;
    std::vector<bool> got(pk2.sent.size(), false);
    LinkPacket p;
    while (rx.pop(p)) {
        const uint32_t id = idOf(p);
        if (id < pk2.sent.size() && pk2.sent[id].data == p.data && pk2.sent[id].stream == p.stream) got[id] = true;
        else if (id >= pk1.sent.size() || pk1.sent[id].data != p.data) ++r.corrupt;
    }
    for (size_t i = 0; i < want.size(); ++i) if (want[i]) { ++r.expected; if (!got[i]) ++r.missing; }
    r.relocks = rx.stats().lookback_relocks;
    r.acq = rx.stats().acquisitions;
    r.lost = rx.stats().locks_lost;
    g_guard_events += rx.stats().stall_drops + rx.stats().state_resets;
    return r;
}

void testNewTimingAfterPause() {
    std::printf("=== new transmission with new timing after a pause ===\n");
    struct C { const char* name; OFDMParams o; size_t first; double gap_frames; };
    const C cs[] = { {"default FFT 256, 1 frame, pause 5 frames", defaultOfdm(), 1, 5.0},
                     {"default FFT 256, 3 frames, pause 1.5 frames", defaultOfdm(), 3, 1.5},
                     {"FFT 64 at 12 kHz, 1 frame, pause 1 frame", smallFftParams(64, 12000, 8), 1, 1.0},
                     {"FFT 64 at 12 kHz, 1 frame, no pause", smallFftParams(64, 12000, 8), 1, 0.0} };
    for (const C& c : cs) {
        const CarrierLinkConfig cfg = makeCfg(c.o, kLinkModeLowRateFrom, kLinkModeLowRateFrom, 1.0, kLowRateFloor);
        const long gap = static_cast<long>(c.gap_frames * static_cast<double>(carrierFrameSamples(cfg))) + 37;
        const NewTimingRun r = newTimingRun(c.o, c.first, gap, kLoss1.lowrate_bpsk_14 + 20.0, 7);
        char msg[300];
        std::snprintf(msg, sizeof msg, "%s: %zu packets of the second transmission expected, %zu missing, %zu corrupt, look-back relocks %llu, acquisitions %llu, locks lost %llu",
                      c.name, r.expected, r.missing, r.corrupt, static_cast<unsigned long long>(r.relocks),
                      static_cast<unsigned long long>(r.acq), static_cast<unsigned long long>(r.lost));
        std::printf("  %s\n", msg);
        check(r.expected >= 8 && r.missing == 0 && r.corrupt == 0, msg);
    }
}

// --failcost <plan> [repeats]: wall time per frame that fails while locked.
// Two frames of signal lock the receiver, then noise 5 dB under the signal's
// level fills six frame lengths: every one of those frames fails its header
// with the lock kept, and each is followed by the look-back search.
void measureFailedFrameCost(int plan, int repeats) {
    OFDMParams o;
    int fm = kLowRateFloor;
    bool plain = true;
    switch (plan) {
        case 0: o = defaultOfdm(); break;
        case 1: o = notchedOfdm(); break;
        case 2: o.fft_size = 8192; o.sample_rate = 48000; fm = static_cast<int>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)); plain = false; break;
        default: o.fft_size = 16384; o.sample_rate = 96000; fm = static_cast<int>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)); plain = false; break;
    }
    const CarrierLinkConfig cfg = plain ? makeCfg(o, static_cast<uint8_t>(fm), static_cast<uint8_t>(fm), 1.0, fm)
                                        : makeCarrierLinkConfig(o, static_cast<uint8_t>(fm), 0.100, 1.0, fm);
    CarrierTx tx(cfg);
    Packets pk(0xFC050000u);
    Sig s = transmit(tx, pk, 2);
    addNoise(s.x, sigma2For(cfg, 30.0), 5u);
    ComplexBuf tail(6 * carrierFrameSamples(cfg), ComplexSample(0.f, 0.f));
    addNoise(tail, sigma2For(cfg, 5.0), 6u);
    double total = 0.0;
    uint64_t failed = 0, relocks = 0, frames = 0;
    for (int r = 0; r < repeats; ++r) {
        CarrierRx rx(cfg);
        feedChunks(rx, s.x, 4800);
        const uint64_t f0 = rx.stats().pls_failed;
        const auto t0 = std::chrono::steady_clock::now();
        feedChunks(rx, tail, 4800);
        total += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        failed += rx.stats().pls_failed - f0;
        relocks += rx.stats().lookback_relocks;
        frames += rx.stats().frames;
    }
    std::printf("plan %d: frame %zu samples, %llu frames cut, %llu failed while locked, %llu look-back relocks, %.3f ms per failed frame\n",
                plan, carrierFrameSamples(cfg), static_cast<unsigned long long>(frames), static_cast<unsigned long long>(failed),
                static_cast<unsigned long long>(relocks), failed ? 1e3 * total / static_cast<double>(failed) : 0.0);
}

const Section kSections[] = {
    {"signal_removed", false, [](const Modes& modes) { testSignalRemoved(modes); }},
    {"samples_dropped", false, [](const Modes& modes) { testSamplesDropped(modes); }},
    {"slip_recovery", false, [](const Modes& modes) { testSlipRecovery(modes); }},
    {"big_configs", false, [](const Modes&) { testBigConfigs(); }},
    {"tx_restart", false, [](const Modes& modes) { testTxRestart(modes); }},
    {"new_timing", false, [](const Modes&) { testNewTimingAfterPause(); }},
    {"mode_change", false, [](const Modes&) { testModeChange(); }},
};

} // namespace
} // namespace cltest

using namespace cltest;

int main(int argc, char** argv) {
    try {
        if (argc == 5 && std::string(argv[1]) == "--slip") {
            const std::vector<ModeCase> modes = modeCases();
            const ModeCase& fm = modes[2];
            const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), fm.mode, fm.mode);
            const SlipRun r = slipRun(cfg, std::atol(argv[2]), std::atof(argv[3]), static_cast<uint32_t>(std::atoi(argv[4])), 4800);
            std::printf("slip %s: %zu frames failed (cadence %zu), acq %zu, lost %zu, tail %zu/%zu, %zu corrupt\n", argv[2], r.failed,
                        r.cadence, r.acq, r.lost, r.tail_ok, r.tail_n, r.corrupt);
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--slips") {
            const std::vector<ModeCase> modes = modeCases();
            testSamplesDropped(modes);
            testSlipRecovery(modes);
            std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
            return g_failures == 0 ? 0 : 1;
        }
        if (argc >= 3 && std::string(argv[1]) == "--failcost") { measureFailedFrameCost(std::atoi(argv[2]), argc > 3 ? std::atoi(argv[3]) : 20); return 0; }
        if (argc == 2 && std::string(argv[1]) == "--newtiming") { testNewTimingAfterPause(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 2 && std::string(argv[1]) == "--big") { testBigConfigs(); return g_failures == 0 ? 0 : 1; }
        return runProgram(argc, argv, "carrier_link_recovery_test", "|--slip|--slips|--failcost|--newtiming|--big",
                          kSections, sizeof kSections / sizeof kSections[0]);
    } catch (const std::exception& e) {
        std::printf("EXCEPTION: %s\n", e.what());
        return 2;
    }
}
