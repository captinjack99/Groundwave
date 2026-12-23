/**
 * @file carrier_link_acquire_test.cpp
 * @brief One program of the carrier link tests; the numbered list of what is
 *        checked is in carrier_link_test_common.hpp.
 */
#include "carrier_link_test_common.hpp"

namespace cltest {
namespace {

// ---------------------------------------------------------------------------
// 8. Pure noise
// ---------------------------------------------------------------------------

void testNoise() {
    std::printf("=== 8: 60 s of pure noise ===\n");
    for (const char* which : {"default FFT 256"}) {
        const CarrierLinkConfig cfg = makeCfg(defaultOfdm(),
            static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)),
            static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)));
        CarrierRx rx(cfg);
        std::mt19937 rng(0xA015E);
        std::normal_distribution<float> nd(0.f, 0.3f);
        ComplexBuf chunk(4800);
        const size_t total = static_cast<size_t>(cfg.ofdm.sample_rate) * 60;
        for (size_t done = 0; done < total; done += chunk.size()) {
            for (auto& s : chunk) s = ComplexSample(nd(rng), nd(rng));
            rx.process(chunk.data(), chunk.size());
        }
        LinkPacket p;
        size_t packets = 0;
        while (rx.pop(p)) ++packets;
        const auto st = rx.stats();
        std::printf("  %s: false acquisitions %llu in 60 s, frames cut %llu, locks lost %llu, packets %zu\n",
                    which, (unsigned long long)st.acquisitions, (unsigned long long)st.frames,
                    (unsigned long long)st.locks_lost, packets);
        check(packets == 0, "no packet from noise");
    }
}

void testWideValidation() {
    std::printf("=== 14a: validation of the acquisition range ===\n");
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    {
        CarrierLinkConfig c = ssbConfig(kSsbRangeHz);
        check(validateCarrierLinkConfig(c).empty(), "SSB plan (19 comb tones) accepts a range");
        {
            // A cyclic prefix over half the FFT is refused: the receiver loses whole frames with it
            // (FFT 64 with CP 64 at 60 dB decoded 48 of 80 codewords).
            CarrierLinkConfig p = c;
            p.ofdm.cp_samples = p.ofdm.fft_size / 2 + 1;
            const std::string why = validateCarrierLinkConfig(p);
            check(why.find("longer than half the FFT size") != std::string::npos, "a cyclic prefix over half the FFT is refused (" + why + ")");
            p.ofdm.cp_samples = p.ofdm.fft_size / 2;
            check(validateCarrierLinkConfig(p).find("longer than half") == std::string::npos, "a cyclic prefix of exactly half the FFT is not refused for its length");
        }
        c.cfo_acquisition_range_hz = 0.0;
        check(validateCarrierLinkConfig(c).empty(), "range 0 is accepted");
    }
    {
        // 49 carriers: 13 comb tones. Old rule: a range needed at least 16 comb
        // tones in the short block (the offset estimate ran on them) and this
        // plan was refused. New: the joint search runs on the long body, whose
        // carriers number 49, so the plan is accepted; measured below: a burst
        // at +4 subcarriers and 10 dB locks and decodes all codewords.
        OFDMParams p = ssbOfdm();
        p.explicit_runs = {run(-24, 49)};
        CarrierLinkConfig c = makeCfg(p, q, q);
        check(validateCarrierLinkConfig(c).empty(), "13-tone plan is fine with range 0");
        c.cfo_acquisition_range_hz = 200.0;
        check(validateCarrierLinkConfig(c).empty(), "13-tone plan accepts a range (the 16 comb tone minimum is gone)");
        const WideTrial t = wideTrial(c, 4.0 * kSsbSpacingHz, 0.0, 10.0, 21, 12);
        std::printf("  13 comb tones, range 200 Hz, +4 subcarriers at 10 dB: %zu acq, %zu of %zu codewords\n", t.acq, t.cw_ok, t.cw);
        check(t.acq == 1 && t.cw > 0 && t.cw_ok == t.cw, "13-tone plan with a range locks and decodes at +4 subcarriers");
    }
    {
        CarrierLinkConfig c = ssbConfig(0.0);
        const double reach_hz = 4000.0 - (kSearchGuardSubcarriers + 1.0) * kSsbSpacingHz;
        c.cfo_acquisition_range_hz = reach_hz + 1.0;
        const std::string why = validateCarrierLinkConfig(c);
        std::printf("  range beyond the search: \"%s\"\n", why.c_str());
        check(why.find("tell apart") != std::string::npos, "a range the search cannot tell apart is refused");
        c.cfo_acquisition_range_hz = reach_hz;
        check(validateCarrierLinkConfig(c).empty(), "the widest range it can tell apart is accepted");
        c.cfo_acquisition_range_hz = -5.0;
        check(!validateCarrierLinkConfig(c).empty(), "negative range refused");
        c.cfo_acquisition_range_hz = std::nan("");
        check(!validateCarrierLinkConfig(c).empty(), "NaN range refused");
        c.cfo_acquisition_range_hz = 1e300;
        check(!validateCarrierLinkConfig(c).empty(), "enormous range refused");
    }
    {
        CarrierRx r0(ssbConfig(0.0));
        check(r0.searchRangeHz() == 0.0 && r0.wideCfoHz() == 0.0, "range 0: no search range, no wide offset");
        CarrierRx r1(ssbConfig(kSsbRangeHz));
        check(r1.searchRangeHz() == kSsbRangeHz && r1.state() == CarrierRxState::Searching,
              "searching with a range reports it");
    }
}

// searchRangeHz() follows state(): the configured range while Searching, 0
// while Locked, the range again after a lock is lost, always 0 with range 0.
void testWideSearchRange() {
    std::printf("=== 14g: searchRangeHz() follows state() ===\n");
    for (double range : {kSsbRangeHz, 0.0}) {
        const CarrierLinkConfig cfg = ssbConfig(range);
        CarrierTx tx(cfg);
        Packets pk(0x5EA4C000u);
        const Sig s = transmit(tx, pk, 12);
        CarrierRx rx(cfg);
        const std::string tag = range > 0.0 ? "range" : "range 0";
        const double want_search = range;
        check(rx.state() == CarrierRxState::Searching && rx.searchRangeHz() == want_search,
              tag + ": before any sample, Searching reports the configured range");
        // Feed the burst in 0.1 s chunks; the state is read after every chunk.
        bool locked_seen = false, bad_while_locked = false, bad_while_searching = false;
        const size_t chunk = 800;
        for (size_t i = 0; i < s.x.size(); i += chunk) {
            rx.process(s.x.data() + i, std::min(chunk, s.x.size() - i));
            if (rx.state() == CarrierRxState::Locked) {
                locked_seen = true;
                if (rx.searchRangeHz() != 0.0) bad_while_locked = true;
            } else if (rx.searchRangeHz() != want_search) bad_while_searching = true;
        }
        check(locked_seen, tag + ": the receiver locked");
        check(!bad_while_locked, tag + ": 0 at every chunk while Locked");
        check(!bad_while_searching, tag + ": the configured range at every chunk while Searching");
        // Lock lost on request, then again by the signal disappearing.
        rx.dropLock();
        check(rx.state() == CarrierRxState::Searching && rx.searchRangeHz() == want_search,
              tag + ": after dropLock() the range is back");
        CarrierTx tx2(cfg);
        Packets pk2(0x5EA4C001u);
        const Sig s2 = transmit(tx2, pk2, 8);
        for (size_t i = 0; i < s2.x.size(); i += chunk)
            rx.process(s2.x.data() + i, std::min(chunk, s2.x.size() - i));
        const bool relocked = rx.state() == CarrierRxState::Locked;
        check(relocked && rx.searchRangeHz() == 0.0, tag + ": locked again, 0");
        std::mt19937 rng(0x2A2A);
        std::normal_distribution<float> nd(0.f, 0.01f);
        ComplexBuf quiet(chunk);
        size_t fed = 0;
        for (; fed < 8000u * 60 && rx.state() == CarrierRxState::Locked; fed += chunk) {
            for (auto& v : quiet) v = ComplexSample(nd(rng), nd(rng));
            rx.process(quiet.data(), quiet.size());
            if (rx.state() == CarrierRxState::Locked && rx.searchRangeHz() != 0.0) bad_while_locked = true;
        }
        check(rx.state() == CarrierRxState::Searching && rx.lastLockLoss() != CarrierLockLoss::None &&
              rx.lastLockLoss() != CarrierLockLoss::Requested && rx.searchRangeHz() == want_search,
              tag + ": after the signal went away (lost after " + std::to_string(fed / 8000.0) +
              " s of silence) the range is back");
        check(!bad_while_locked, tag + ": 0 at every chunk while Locked during the loss");
    }
}

// Offsets of the gate in subcarriers: 0, +/-0.3, 1, 2, 3.5, 7, 9.7 and the range edge.
void testWideLock() {
    std::printf("=== 14b: SSB plan, offsets across +/-%.1f Hz (10 subcarriers) ===\n", kSsbRangeHz);
    const double esn0 = kLoss1.qpsk_half + 3.0;
    const CarrierLinkConfig cfg = ssbConfig(kSsbRangeHz);
    const double offs_sub[] = {0.0, 0.3, 1.0, 2.0, 3.5, 7.0, 9.7, 10.0};
    const double delays[] = {0.0, 0.3, 0.6, 0.9};
    size_t trials = 0, bad = 0;
    double worst_cfo_err = 0.0;
    std::printf("  QPSK 1/2, Es/N0 %.2f dB, 60 frames a trial, delays 0, 0.3, 0.6, 0.9 sample\n", esn0);
    for (double sub : offs_sub) {
        for (int sign : {+1, -1}) {
            if (sub == 0.0 && sign < 0) continue;
            const double off = sign * sub * kSsbSpacingHz;
            size_t okc = 0;
            for (size_t d = 0; d < 4; ++d) {
                const WideTrial t = wideTrial(cfg, off, delays[d], esn0,
                    100 * static_cast<uint32_t>(sub * 10) + 10 * (sign > 0 ? 1u : 0u) + static_cast<uint32_t>(d), 60);
                ++trials;
                // Locks at the right position: ids start at 0 with none missing
                // (the first frame is frame 0), one acquisition, no loss, and
                // no failed codeword after lock.
                const bool ok = t.ok_stream && t.acq == 1 && t.lost == 0 && t.cw > 0 && t.cw_ok == t.cw &&
                                t.cfo_err_hz < 3.0 && t.frames >= 55;
                if (ok) ++okc; else {
                    ++bad;
                    std::printf("    [FAIL] offset %+.1f sub, delay %.1f: acq %zu lost %zu frames %zu cw %zu/%zu delivered %zu corrupt %zu cfo err %.1f Hz wide %.1f Hz\n",
                                sign * sub, delays[d], t.acq, t.lost, t.frames, t.cw_ok, t.cw, t.delivered, t.corrupt, t.cfo_err_hz, t.wide_hz);
                }
                worst_cfo_err = std::max(worst_cfo_err, t.cfo_err_hz);
            }
            char msg[200];
            std::snprintf(msg, sizeof msg, "SSB offset %+.1f subcarriers (%+.1f Hz): %zu of 4 trials locked at the right position, no failed codeword",
                          sign * sub, off, okc);
            std::printf("  %s\n", msg);
            check(okc == 4, msg);
        }
    }
    std::printf("  %zu trials, %zu failed, worst |cfoHz - offset| %.2f Hz\n", trials, bad, worst_cfo_err);
}

// Just outside the range: it may fail to lock, it must not deliver wrong data.
void testWideOutside() {
    std::printf("=== 14c: offsets outside the range ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    const CarrierLinkConfig cfg = ssbConfig(kSsbRangeHz);
    // The search covers shifts of 4 subcarriers up to floor((10 + 2) / 4) = 3, so
    // out to 14 subcarriers; the cases start past that.
    size_t trials = 0, corrupt = 0, wrong_order = 0, delivered = 0;
    for (double sub : {14.5, 15.5, 17.0, 18.3, 22.0, 31.0}) {
        for (int sign : {+1, -1}) {
            const WideTrial t = wideTrial(cfg, sign * sub * kSsbSpacingHz, 0.4, esn0,
                                          700 + static_cast<uint32_t>(sub * 10) + (sign > 0 ? 1u : 0u), 40);
            ++trials; corrupt += t.corrupt; delivered += t.delivered;
            if (!t.ok_stream && t.corrupt == 0 && t.delivered > 0) ++wrong_order;
            std::printf("  %+.1f subcarriers: delivered %zu, corrupt %zu, acquisitions %zu\n",
                        sign * sub, t.delivered, t.corrupt, t.acq);
        }
    }
    check(corrupt == 0 && wrong_order == 0, "no wrong data delivered past the range (" + std::to_string(trials) +
          " trials, " + std::to_string(delivered) + " packets delivered in all)");
}

// Offset drifting after lock, as an SSB radio's oscillator does. The receiver
// measures the residual offset on every periodic preamble and retunes its own
// correction by it. Before that retune existed the fine loop did not follow a
// frequency ramp, frames began to fail when the residual reached 7.5 to 10 Hz
// (0.25 to 0.33 subcarrier here) and a ramp of 1 Hz/s was held for 7.5 s
// (measured: 0.1 Hz/s 41 s or more, 0.25 29 s, 0.5 15 s, 1 7.5 s, 2 4 s, 5 2 s).
void testWideDrift() {
    std::printf("=== 14d: offset ramps after lock ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    const CarrierLinkConfig cfg = ssbConfig(kSsbRangeHz);
    // A frame lasts 0.68 s here, so 10 frames are 6.8 s.
    for (double rate : {0.5, 1.0}) {
        const WideTrial t = wideTrial(cfg, 2.5 * kSsbSpacingHz, 0.3, esn0, 900 + static_cast<uint32_t>(rate * 10), 10, rate);
        char msg[240];
        std::snprintf(msg, sizeof msg, "ramp %.1f Hz/s over %.1f s: %zu/%zu codewords, %zu acq, %zu lost, %zu delivered, cfo error at end %.2f Hz",
                      rate, 10.0 * t.frame_s, t.cw_ok, t.cw, t.acq, t.lost, t.delivered, t.cfo_err_hz);
        std::printf("  %s\n", msg);
        check(t.ok_stream && t.acq == 1 && t.lost == 0 && t.cw_ok == t.cw && t.cfo_err_hz < rate * 10.0 * t.frame_s + 3.0, msg);
    }
    // Long ramps, at the 1 % point plus 3 dB, 90 frames (61.6 s): one lock all the
    // way, no failed codeword. 1 Hz/s from +2.5 subcarriers, 5 Hz/s from -150 Hz
    // (ends at +158 Hz). The same at range 0, where the signal starts inside the
    // ordinary receiver's reach (5 Hz, 0.16 subcarrier). Replaces a gate that
    // expected the lock to be lost and found again (acq >= 2, 41 s of ramp):
    // the receiver no longer loses it.
    struct Ramp { const char* name; double range_hz; double start_hz; double rate; };
    const Ramp ramps[] = {
        {"wide range, 1 Hz/s", kSsbRangeHz, 2.5 * kSsbSpacingHz, 1.0},
        {"wide range, 5 Hz/s", kSsbRangeHz, -150.0, 5.0},
        {"range 0, 1 Hz/s", 0.0, 5.0, 1.0},
        {"range 0, 5 Hz/s", 0.0, 5.0, 5.0},
    };
    uint32_t seed = 950;
    for (const Ramp& r : ramps) {
        const WideTrial t = wideTrial(ssbConfig(r.range_hz), r.start_hz, 0.3, esn0, seed++, 90, r.rate);
        char msg[300];
        std::snprintf(msg, sizeof msg, "%s over %.0f s: %zu/%zu codewords ok, %zu acquisitions, %zu lost, %zu corrupt, %zu drift retunes, correction at end %.1f Hz, cfo error at end %.2f Hz, first failed frame at %.1f s",
                      r.name, 90.0 * t.frame_s, t.cw_ok, t.cw, t.acq, t.lost, t.corrupt, t.drift_retunes, t.wide_hz, t.cfo_err_hz, t.first_fail_s);
        std::printf("  %s\n", msg);
        check(t.ok_stream && t.acq == 1 && t.lost == 0 && t.cw_ok == t.cw && t.cw > 0 &&
              t.cfo_err_hz < r.rate * t.frame_s + 3.0, msg);   // the correction lags by up to one preamble interval
    }
}

// One run of the SSB plan (range 0, start offset 5 Hz) at one mode, with the
// carrier's frequency moving at `rate` Hz/s: shape 0 a ramp, 1 a ramp that
// reverses sign at half the run, 2 no drift.
struct DriftRun { size_t cw = 0, cw_ok = 0, lost = 0, acq = 0, frames = 0; double rate_end = 0.0; };

DriftRun driftRun(Modulation m, FECRate fr, double esn0, double rate, int shape, bool follow,
                  uint32_t seed, size_t nframes) {
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const int mi = findMode(m, fr, 1);
    if (mi < 0) { check(false, "driftRun: mode exists"); return DriftRun(); }
    CarrierLinkConfig cfg = makeCfg(ssbOfdm(), q, static_cast<uint8_t>(mi));
    cfg.follow_drift_rate = follow;
    CarrierTx tx(cfg);
    Packets pk(0x7EC00000u + seed);
    ComplexBuf x;
    for (size_t f = 0; f < nframes; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
    }
    const double fs = cfg.ofdm.sample_rate;
    const double total = static_cast<double>(x.size()) / fs;
    double ph = 0.0;
    for (size_t n = 0; n < x.size(); ++n) {
        const double t = static_cast<double>(n) / fs;
        double f = 5.0;
        if (shape == 0) f += rate * t;
        else if (shape == 1) f += rate * (t < 0.5 * total ? t : total - t);
        x[n] *= ComplexSample(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
        ph = std::fmod(ph + 2.0 * kPi * f / fs, 2.0 * kPi);
    }
    if (esn0 < 99.0) addNoise(x, sigma2For(cfg, esn0), 0x5EED7000u + seed);
    CarrierRx rx(cfg);
    for (size_t i = 0; i < x.size(); i += 800) rx.process(x.data() + i, std::min<size_t>(800, x.size() - i));
    const CarrierRxStats st = rx.stats();
    DriftRun r;
    r.cw = st.codewords; r.cw_ok = st.codewords_ok; r.lost = st.locks_lost; r.acq = st.acquisitions;
    r.frames = st.frames; r.rate_end = rx.driftRateHzPerS();
    return r;
}

struct DriftCase { const char* name; Modulation m; FECRate r; double esn0; };

// Measurement: the table of the drift-rate follower, with and without it.
void measureDriftRate(size_t nframes, uint32_t seeds) {
    const DriftCase cases[] = {
        {"QPSK 1/2 at 20 dB", Modulation::QPSK, FECRate::Rate_1_2, 20.0},
        {"64-QAM 2/3 at 35 dB", Modulation::QAM64, FECRate::Rate_2_3, 35.0},
        {"1024-QAM 8/9 at 45 dB", Modulation::QAM1024, FECRate::Rate_8_9, 45.0},
    };
    for (const DriftCase& c : cases) {
        for (double rate : {0.0, 0.5, 1.0, 2.0, 3.0, 5.0}) {
            for (int shape : {0, 1}) {
                if (rate == 0.0 && shape == 1) continue;
                for (int follow = 0; follow < 2; ++follow) {
                    size_t ok = 0, all = 0, lost = 0;
                    for (uint32_t s = 1; s <= seeds; ++s) {
                        const DriftRun r = driftRun(c.m, c.r, c.esn0, rate, rate == 0.0 ? 2 : shape, follow != 0, s, nframes);
                        ok += r.cw_ok; all += r.cw; lost += r.lost;
                    }
                    std::printf("%-22s %.1f Hz/s %-8s follow %d: codewords %zu/%zu ok, locks lost %zu\n",
                                c.name, rate, rate == 0.0 ? "fixed" : (shape == 0 ? "ramp" : "reversing"),
                                follow, ok, all, lost);
                    std::fflush(stdout);
                }
            }
        }
    }
}

// Measurement: no drift, at each mode's 1 % loss point and 1 dB under it, with
// the follower on and off (same seeds, so the only difference is the follower).
void measureDriftZero(size_t nframes, uint32_t seeds) {
    const DriftCase cases[] = {
        {"QPSK 1/2", Modulation::QPSK, FECRate::Rate_1_2, kLoss1.qpsk_half},
        {"64-QAM 2/3", Modulation::QAM64, FECRate::Rate_2_3, kLoss1.qam64_23},
        {"1024-QAM 8/9", Modulation::QAM1024, FECRate::Rate_8_9, 31.0},
    };
    for (const DriftCase& c : cases) {
        for (double rel : {0.0, -1.0}) {
            size_t ok[2] = {0, 0}, all[2] = {0, 0}, lost[2] = {0, 0};
            for (int follow = 0; follow < 2; ++follow)
                for (uint32_t s = 1; s <= seeds; ++s) {
                    const DriftRun r = driftRun(c.m, c.r, c.esn0 + rel, 0.0, 2, follow != 0, s, nframes);
                    ok[follow] += r.cw_ok; all[follow] += r.cw; lost[follow] += r.lost;
                }
            std::printf("%-13s %.2f dB (1 %% point %+.0f dB), no drift: follower off %zu/%zu ok (%zu lost), on %zu/%zu ok (%zu lost)\n",
                        c.name, c.esn0 + rel, rel, ok[0], all[0], lost[0], ok[1], all[1], lost[1]);
            std::fflush(stdout);
        }
    }
}

// 14p: the drift-rate follower on the SSB plan (preamble interval 0.836 s).
// Between preambles the receiver's correction used to stand still, and the
// offset the drift built inside the interval leaked power between subcarriers:
// before the follower, measured through this harness (3 seeds of 20 frames),
// 1024-QAM 8/9 at 45 dB kept 65 % of its codewords at 1 Hz/s and none at 2 Hz/s
// (the lock lost again and again), 64-QAM 2/3 at 35 dB kept 93 % at 5 Hz/s
// (the figures printed on each line below as "without the follower").
// The loss that remains is the first preamble interval after a lock (no rate
// is known yet) and the interval in which the sign reverses.
void testDriftRate() {
    std::printf("=== 14p: drift-rate follower ===\n");
    struct G { const char* name; Modulation m; FECRate r; double esn0, rate; int shape; double min_share; };
    const G gates[] = {
        {"64-QAM 2/3, 35 dB, 5 Hz/s ramp",          Modulation::QAM64,   FECRate::Rate_2_3, 35.0, 5.0, 0, 0.97},
        {"1024-QAM 8/9, 45 dB, 1 Hz/s ramp",        Modulation::QAM1024, FECRate::Rate_8_9, 45.0, 1.0, 0, 0.95},
        {"1024-QAM 8/9, 45 dB, 2 Hz/s ramp",        Modulation::QAM1024, FECRate::Rate_8_9, 45.0, 2.0, 0, 0.90},
        {"1024-QAM 8/9, 45 dB, 2 Hz/s reversing",   Modulation::QAM1024, FECRate::Rate_8_9, 45.0, 2.0, 1, 0.85},
        {"64-QAM 2/3, 35 dB, 5 Hz/s reversing",     Modulation::QAM64,   FECRate::Rate_2_3, 35.0, 5.0, 1, 0.93},
    };
    for (const G& g : gates) {
        size_t ok = 0, all = 0, lost = 0, ok_off = 0;
        for (uint32_t s = 1; s <= 3; ++s) {
            const DriftRun on = driftRun(g.m, g.r, g.esn0, g.rate, g.shape, true, s, 20);
            ok += on.cw_ok; all += on.cw; lost += on.lost;
            ok_off += driftRun(g.m, g.r, g.esn0, g.rate, g.shape, false, s, 20).cw_ok;
        }
        const double share = all ? static_cast<double>(ok) / static_cast<double>(all) : 0.0;
        char msg[260];
        std::snprintf(msg, sizeof msg, "%s: %zu/%zu codewords good (%.1f %%, gate %.0f %%), %zu locks lost; without the follower %zu good",
                      g.name, ok, all, 100.0 * share, 100.0 * g.min_share, lost, ok_off);
        std::printf("  %s\n", msg);
        check(all > 0 && share >= g.min_share && lost == 0, msg);
    }
    // No drift: the follower costs nothing at a mode's 1 % point (measured: the
    // same codewords with it on and off for QPSK 1/2, 64-QAM 2/3, and
    // 1024-QAM 8/9 at the point and 1 dB under it, 6 seeds of 40 frames).
    {
        size_t on = 0, off = 0, all = 0;
        for (uint32_t s = 1; s <= 3; ++s) {
            const DriftRun a = driftRun(Modulation::QAM64, FECRate::Rate_2_3, kLoss1.qam64_23, 0.0, 2, true, s, 20);
            const DriftRun b = driftRun(Modulation::QAM64, FECRate::Rate_2_3, kLoss1.qam64_23, 0.0, 2, false, s, 20);
            on += a.cw_ok; off += b.cw_ok; all += a.cw;
        }
        char msg[200];
        std::snprintf(msg, sizeof msg, "64-QAM 2/3 at its 1 %% point, no drift: %zu/%zu good with the follower, %zu without", on, all, off);
        std::printf("  %s\n", msg);
        check(on + 1 >= off, msg);
    }
}

// The periodic-preamble check of CarrierRx asked the way the receiver asks it,
// at each position it can be asked: the long-block statistic at the largest of
// the positions around the expected one that the receiver computes it over (two
// cyclic prefixes plus half an FFT either side), for a real preamble (a miss is
// a statistic under the check threshold) and for a stretch of payload starting
// `shift` samples off a preamble (a false alarm is a statistic at or above it).
// The plan's preamble has the K its floor mode (the most robust mode, 48) sets.
struct PcheckResult { std::vector<float> pre, pay; size_t k = 0; };

PcheckResult preambleCheckMetrics(const OFDMParams& o, double esn0_db, size_t frames, uint32_t seed,
                                  int floor_mode = kLowRateFloor) {
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig cfg = makeCfg(o, q, q, 1.0, floor_mode);
    cfg.preamble_every_frames = 1;
    const std::string why = validateCarrierLinkConfig(cfg);
    if (!why.empty()) { std::printf("pcheck config refused: %s\n", why.c_str()); check(false, "pcheck config validates"); return PcheckResult(); }
    CarrierTx tx(cfg);
    Packets pk(0x9C000000u + seed);
    ComplexBuf x;
    std::vector<size_t> pre_at;
    for (size_t f = 0; f < frames; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        pre_at.push_back(x.size());
        tx.emitFrame(x);
    }
    addNoise(x, sigma2For(cfg, esn0_db), 0x9C100000u + seed);
    const size_t sym = cfg.ofdm.symbolLength(), cp = cfg.ofdm.cpLength();
    const size_t K = cfg.frame.preamble_long_syms;
    const PreambleSearch det(cfg.ofdm, K, 0.0);
    const size_t short_total = kCarrierShortReps * (cfg.ofdm.fft_size / 4);
    const size_t pre_len = carrierPreambleSamples(cfg);
    const size_t d0 = short_total + cp + cp / 2;
    const size_t tol = carrierPreambleCheckSearch(cfg.ofdm);
    PcheckResult r;
    r.k = K;
    auto ask = [&](size_t start, float& out) {
        if (start + pre_len + sym > x.size()) return false;
        const PreambleHit h = det.check(x.data() + start, pre_len + sym, static_cast<long>(d0), static_cast<long>(tol));
        if (h.body_start < 0) return false;
        out = static_cast<float>(h.stat_a);
        return true;
    };
    for (size_t a : pre_at) {
        float m = 0.f;
        if (ask(a, m)) r.pre.push_back(m);
        // Payload: starts that put the check's window inside the frame's data,
        // away from either preamble.
        for (size_t k = 1; k <= 3; ++k)
            if (ask(a + pre_len + 2 * sym + k * (sym / 3 + 1), m)) r.pay.push_back(m);
    }
    return r;
}

float checkThresholdOf(const OFDMParams& o) {
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    return CarrierRx(makeCfg(o, q, q, 1.0, kLowRateFloor)).preambleCheckThreshold();
}

// 14q: the receiver's preamble check across FFT sizes, at the floor mode's 1 %
// point (mode 48, -4.37 dB; K from the rule: 5 at FFT 64, 3 at FFT 128, 4 on
// the SSB plan, 2 at FFT 256 and 48 kHz) and at 30 dB. The threshold is the
// receiver's own (ln(4 K (cp + 3) / 1e-4)); it replaces the single-body
// correlation metric whose threshold had to fall with the FFT size (0.30, 0.25
// at 128, 0.20 at 64) and still read 9.8 % of real preambles as absent at FFT 64
// (CP 8) and 2.2 % at FFT 128 at mode 0's point, with 630 of 1800 payload
// positions over its FFT 64 threshold. Gates: at most 0.5 % of real preambles
// under the threshold at -4.37 dB; at most 0.5 % of payload positions over it
// at -4.37 dB and at 30 dB.
void testPreambleCheckSmallFft() {
    std::printf("=== 14q: preamble check threshold by FFT size ===\n");
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 64 at 12 kHz, CP 16", smallFftParams(64, 12000, 16)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()},
                     {"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32)} };
    for (const P& p : ps) {
        for (double esn0 : {kLoss1.lowrate_bpsk_14, 30.0}) {
            const float thr = checkThresholdOf(p.o);
            const PcheckResult r = preambleCheckMetrics(p.o, esn0, 600, 1);
            size_t miss = 0, alarm = 0;
            for (float m : r.pre) if (m < thr) ++miss;
            for (float m : r.pay) if (m >= thr) ++alarm;
            char msg[260];
            std::snprintf(msg, sizeof msg, "%s K=%zu at %.2f dB, threshold %.2f: %zu of %zu real preambles under it, %zu of %zu payload positions over it",
                          p.name, r.k, esn0, static_cast<double>(thr), miss, r.pre.size(), alarm, r.pay.size());
            std::printf("  %s\n", msg);
            check(!r.pre.empty() && !r.pay.empty() && alarm * 200 <= r.pay.size(), msg);
            if (esn0 < 0.0) check(miss * 200 <= r.pre.size(), msg);
        }
    }
}

// One burst through CarrierRx: random leading noise, F frames of mode 48 with
// a periodic preamble every second frame (so the periodic check runs), noise
// at `esn0_db`. Returns the receiver's counts.
struct BurstResult { uint64_t acq = 0, lost = 0, frames = 0, checks_failed = 0, realigned = 0, jumps = 0, jumps_followed = 0, unconfirmed = 0, pls_failed = 0, stall = 0, resets = 0, lookback = 0; size_t sent_frames = 0; bool ok = false; };

// `pad_fixed` >= 0 replaces the seed's random lead-in (samples before the
// burst); the noise stays the seed's, sample for sample.
BurstResult runSmallFftBurst(const OFDMParams& o, int floor_mode, double esn0_db, uint32_t seed, size_t frames, long pad_fixed = -1) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    CarrierLinkConfig cfg = makeCfg(o, m48, m48, 0.0, floor_mode);
    cfg.preamble_every_frames = 2;
    BurstResult r;
    r.sent_frames = frames;
    CarrierTx tx(cfg);
    Packets pk(0x9D000000u + seed);
    ComplexBuf x;
    const size_t pad = pad_fixed >= 0 ? static_cast<size_t>(pad_fixed)
                                      : 37 + (seed * 2654435761u) % (3 * cfg.ofdm.symbolLength());
    x.assign(pad, ComplexSample(0.f, 0.f));
    for (size_t f = 0; f < frames; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
    }
    addNoise(x, sigma2For(cfg, esn0_db), 0x9D100000u + seed);
    CarrierRx rx(cfg);
    const size_t chunk = 2048;
    for (size_t i = 0; i < x.size(); i += chunk) rx.process(x.data() + i, std::min(chunk, x.size() - i));
    r.acq = rx.stats().acquisitions;
    r.lost = rx.stats().locks_lost;
    r.frames = rx.stats().frames;
    r.realigned = rx.stats().window_realigned;
    r.unconfirmed = rx.stats().acq_unconfirmed;
    r.pls_failed = rx.stats().pls_failed;
    r.stall = rx.stats().stall_drops;
    r.resets = rx.stats().state_resets;
    r.lookback = rx.stats().lookback_relocks;
    g_guard_events += r.stall + r.resets;
    r.jumps = rx.demodulator().windowJumpsSeen();
    r.jumps_followed = rx.demodulator().windowJumpsAccepted();
    r.ok = true;
    return r;
}

// 14r: acquisition at a small FFT, through the whole receiver. The plans'
// preamble has the K the rule sets for floor mode 48 (5, 3, and 4 long symbols
// here, against 2 before); mode 48 at its 1 % point, 400 bursts a plan, every
// burst must lock on its first preamble (one acquisition), every frame of the
// burst must be cut, and no lock may be lost; at 30 dB, 40 bursts, one
// acquisition and no lost lock, so nothing but a preamble was taken for one.
void testSmallFftAcquisition() {
    std::printf("=== 14r: acquisition at small FFT, floor mode 48 ===\n");
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    const size_t kBursts = 40, kBurstsLow = 400, kFrames = 5;
    for (const P& p : ps) {
        for (double esn0 : {kLoss1.lowrate_bpsk_14, 30.0}) {
            const bool low = esn0 < 0.0;
            const size_t bursts = low ? kBurstsLow : kBursts;
            size_t first_ok = 0, lost_total = 0, extra = 0, realigned = 0, jumps = 0, followed = 0, failed_frames = 0, guard_drops = 0, relocks = 0;
            for (size_t b = 0; b < bursts; ++b) {
                const BurstResult r = runSmallFftBurst(p.o, kLowRateFloor, esn0, static_cast<uint32_t>(b + 1), kFrames);
                guard_drops += r.stall + r.resets;
                relocks += r.lookback;
                if (r.acq == 1 && r.frames + 1 >= r.sent_frames) ++first_ok;
                if (r.acq > 1) ++extra;
                lost_total += r.lost;
                realigned += r.realigned;
                jumps += r.jumps; followed += r.jumps_followed;
                failed_frames += r.sent_frames > r.frames ? r.sent_frames - r.frames : 0;
            }
            char msg[300];
            std::snprintf(msg, sizeof msg, "%s at %.2f dB: %zu of %zu bursts locked once on the first preamble, %zu with a second acquisition, %zu locks lost, window moved back %zu times, %zu frames not cut, timing readings beyond the jump limit %zu (followed %zu)",
                          p.name, esn0, first_ok, bursts, extra, lost_total, realigned, failed_frames, jumps, followed);
            std::printf("  %s\n", msg);
            check(first_ok == bursts && lost_total == 0 && failed_frames == 0, msg);
            // The stall watchdog and the estimator check never act on a link
            // whose frames arrive, at the floor level included.
            std::snprintf(msg, sizeof msg, "%s at %.2f dB: stall drops and estimator resets over %zu bursts: %zu (none allowed)",
                          p.name, esn0, bursts, guard_drops);
            check(guard_drops == 0, msg);
            // A weak but healthy link fails headers by chance; the look-back
            // for a preamble among them never drops its lock.
            std::snprintf(msg, sizeof msg, "%s at %.2f dB: look-back relocks over %zu bursts: %zu (none allowed)",
                          p.name, esn0, bursts, relocks);
            check(relocks == 0, msg);
            // The pilot grid's timing estimate hops by whole alias periods at a
            // low SNR; the hold on far readings (kWindowJumpConfirm in ofdm.cpp)
            // keeps the window where it is. At -4.37 dB the periodic check still
            // moves the window back once in a while after the hold has let a
            // pilot-grid hop through; no frame is lost to it. Old gate: none in
            // 40 bursts, which passed by chance (about 2 % of the bursts at FFT
            // 64). New gate: at most 5 % of 400 bursts (20), with every burst
            // locked once and no frame lost. Measured over 400 bursts: 5 to 11
            // realignments at FFT 64 (5 with these seeds, 7 to 11 with other
            // pilot signs and seeds), 0 at FFT 128, 0 to 2 on the SSB plan; with
            // no hold 103 at FFT 64 (25.8 %). At 30 dB none occurred, so none
            // is allowed there.
            std::snprintf(msg, sizeof msg, "%s at %.2f dB: window realigned %zu of %zu bursts (at most %zu)",
                          p.name, esn0, realigned, bursts, low ? bursts / 20 : size_t{0});
            check(low ? realigned * 20 <= bursts : realigned == 0, msg);
        }
        // The same bursts with two long symbols (floor mode not given), for
        // comparison; printed, not gated.
        size_t first_ok2 = 0, lost2 = 0;
        for (size_t b = 0; b < kBursts; ++b) {
            const BurstResult r = runSmallFftBurst(p.o, -1, kLoss1.lowrate_bpsk_14, static_cast<uint32_t>(b + 1), kFrames);
            if (r.acq == 1 && r.frames + 1 >= r.sent_frames) ++first_ok2;
            lost2 += r.lost;
        }
        std::printf("  (%s with K = 2 at %.2f dB: %zu of %zu locked once on the first preamble, %zu locks lost)\n",
                    p.name, kLoss1.lowrate_bpsk_14, first_ok2, kBursts, lost2);
    }
}

// 14r2: the first frame after a lock, on bursts whose first preamble the
// first estimate of the carrier offset put far off. A narrow plan's offset
// estimate over every sample of the bodies had a long noise tail (SSB plan, 77
// of 256 bins: 7 of 4000 bursts at -4.37 dB were 0.07 to 0.27 subcarrier off,
// 0.02 is typical), and the fit on the active bins that followed could not
// repair so large a residual. Locked on that offset the bodies carry a phase
// ramp, the channel estimate and the noise estimate collapse (the preamble SNR
// reads its floor), the first frame's PLS fails, and the provisional lock is
// dropped: two frames lost until the next preamble. The search now scans the
// coherent metric on the active bins, and a lock measures the residual again
// before it commits (the receiver's check, which is cheap and independent).
// Each burst below (floor mode 48, three frames, a preamble every second
// frame, as the --burst option runs them) failed that way when the search took
// its offset from the full-band estimate and the receiver did not check it
// (the check off: 4 of this test's checks fail, the three bursts and the SSB
// run of 14r). Burst 997 at -5.37 dB lost its first PLS to a second,
// full-band estimate of the offset that the demodulator made after the search
// had already removed it (+5.9 Hz from noise); the demodulator is now told the
// offset is known and keeps none of its own. The lock must stand on the first preamble, the PLS of the
// first frame must pass, and every frame must be cut.
void testFirstFramePls() {
    std::printf("=== 14r2: first frame after a lock whose search offset was far off ===\n");
    struct B { const char* name; OFDMParams o; double esn0; uint32_t seed; };
    // Seed 2406 (lead-in 171 samples) lost its first preamble at every level: the
    // search found it and continues() refused it by chance (see testStartSweep).
    const B bs[] = { {"SSB FFT 256 at 8 kHz", ssbOfdm(), -4.37, 2406},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), -3.37, 2406},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), -4.37, 296},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), -5.37, 816},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), -5.37, 997},
                     {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8), -5.37, 1865} };
    for (const B& b : bs) {
        const BurstResult r = runSmallFftBurst(b.o, kLowRateFloor, b.esn0, b.seed, 3);
        char msg[260];
        std::snprintf(msg, sizeof msg, "%s at %.2f dB, burst %u: %llu acquisitions, %llu provisional locks dropped, %llu of %zu frames cut",
                      b.name, b.esn0, static_cast<unsigned>(b.seed), static_cast<unsigned long long>(r.acq),
                      static_cast<unsigned long long>(r.unconfirmed), static_cast<unsigned long long>(r.frames), r.sent_frames);
        std::printf("  %s\n", msg);
        check(r.acq == 1 && r.unconfirmed == 0 && r.frames == r.sent_frames, msg);
    }
}

// 14r3: the burst's start against the search windows. The same noise (seed
// 2406) with the burst slid one sample at a time: a first preamble missed for
// one lead-in length and found for its neighbors cannot be a window boundary
// (the window steps 896 samples here, so every boundary case recurs inside a
// 896-sample span) and is not the search's detection (the same lead-in is
// found at 30 dB). It is continues() refusing a true preamble because the
// first symbols behind it happened to correlate with the long body: at the old
// false-refusal probability of 1e-3 each look, and a preamble gets two (the
// window that finds it, and the window the lock re-searches from the preamble's
// start), so lead-ins 171, 914, and 915 of 1500 were lost at -3.37, -4.37, and
// -5.37 dB alike (one noise realization scales with the level) and none at 30
// dB. The probability is now 1e-5; the sweep covers the three lead-ins with
// their neighbors and every seventh length across 1500 samples (more than a
// window step of 896), at the floor and at 30 dB. Every burst must be found on
// its first preamble: one acquisition, no provisional lock dropped, every frame
// cut. 257 bursts a level, about 6 s each.
void testStartSweep() {
    std::printf("=== 14r3: burst start slid against the search windows (SSB, noise seed 2406) ===\n");
    std::vector<long> pads;
    for (long p = 0; p < 1500; p += 7) pads.push_back(p);
    for (long p = 160; p <= 180; ++p) pads.push_back(p);
    for (long p = 905; p <= 925; ++p) pads.push_back(p);
    std::sort(pads.begin(), pads.end());
    pads.erase(std::unique(pads.begin(), pads.end()), pads.end());
    const OFDMParams o = ssbOfdm();
    for (double esn0 : {kLoss1.lowrate_bpsk_14, 30.0}) {
        size_t missed = 0;
        std::string which;
        for (long pad : pads) {
            const BurstResult r = runSmallFftBurst(o, kLowRateFloor, esn0, 2406, 3, pad);
            if (!(r.acq == 1 && r.unconfirmed == 0 && r.frames == r.sent_frames)) {
                ++missed;
                if (which.size() < 60) which += (which.empty() ? "" : ",") + std::to_string(pad);
            }
        }
        char msg[300];
        std::snprintf(msg, sizeof msg, "SSB FFT 256 at 8 kHz, %.2f dB: %zu of %zu lead-in lengths missed the first preamble%s%s (need 0)",
                      esn0, missed, pads.size(), which.empty() ? "" : ": ", which.c_str());
        std::printf("  %s\n", msg);
        check(missed == 0, msg);
    }
}

// ---------------------------------------------------------------------------
// 14x: the window delay through real timing steps and through a two-ray
// channel. One burst: 6 frames, a preamble before the first only, `drop`
// samples removed from the stream half way through the second frame (a real
// timing step: everything after it arrives `drop` samples early), an optional
// second ray (gain 0.7, delay cp/2, a fixed phase), noise at `esn0_db`, 16
// symbols of noise after the signal.
// ---------------------------------------------------------------------------
struct TrackBurst { uint64_t sent = 0, ok = 0, decoded = 0, realigned = 0, jumps = 0, followed = 0; };

TrackBurst runTrackBurst(const OFDMParams& o, double esn0_db, uint32_t seed, int drop, double ray_gain, bool qpsk) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig cfg = makeCfg(o, m48, qpsk ? q : m48, 0.0, kLowRateFloor);
    cfg.preamble_every_frames = 6;
    CarrierTx tx(cfg);
    Packets pk(0x9E000000u + seed);
    const size_t sym = cfg.ofdm.symbolLength(), cp = cfg.ofdm.cpLength();
    const size_t pad = 37 + (seed * 2654435761u) % (3 * sym);
    ComplexBuf x(pad, ComplexSample(0.f, 0.f));
    for (size_t f = 0; f < 6; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
    }
    if (drop > 0) {
        const size_t at = pad + carrierPreambleSamples(cfg) + carrierFrameSamples(cfg) * 3 / 2;
        x.erase(x.begin() + static_cast<std::ptrdiff_t>(at), x.begin() + static_cast<std::ptrdiff_t>(at) + drop);
    }
    if (ray_gain > 0.0) {
        const size_t d2 = cp / 2;
        const ComplexSample g(static_cast<float>(ray_gain * std::cos(1.1)), static_cast<float>(ray_gain * std::sin(1.1)));
        ComplexBuf y = x;
        for (size_t i = d2; i < x.size(); ++i) y[i] += g * x[i - d2];
        x.swap(y);
    }
    x.resize(x.size() + 16 * sym, ComplexSample(0.f, 0.f));
    addNoise(x, sigma2For(cfg, esn0_db), 0x9E100000u + seed);
    CarrierRx rx(cfg);
    for (size_t i = 0; i < x.size(); i += 2048) rx.process(x.data() + i, std::min<size_t>(2048, x.size() - i));
    TrackBurst r;
    r.sent = tx.stats().codewords;
    r.ok = rx.stats().codewords_ok;
    r.decoded = rx.stats().codewords;
    r.realigned = rx.stats().window_realigned;
    r.jumps = rx.demodulator().windowJumpsSeen();
    r.followed = rx.demodulator().windowJumpsAccepted();
    return r;
}

struct TrackCase { const char* name; double esn0; int drop; double ray; bool qpsk; };

TrackBurst trackCell(const OFDMParams& o, const TrackCase& c, size_t bursts, size_t& bursts_realigned) {
    TrackBurst t;
    bursts_realigned = 0;
    for (size_t b = 0; b < bursts; ++b) {
        const TrackBurst r = runTrackBurst(o, c.esn0, static_cast<uint32_t>(b + 1), c.drop, c.ray, c.qpsk);
        t.sent += r.sent; t.ok += r.ok; t.decoded += r.decoded; t.realigned += r.realigned;
        t.jumps += r.jumps; t.followed += r.followed;
        if (r.realigned > 0) ++bursts_realigned;
    }
    return t;
}

// Gates, 200 bursts a cell. "Committed" is the count with the hold alone (the
// evidence readings turned off, every jump waits for kWindowJumpConfirm
// readings), measured on the same seeds; the evidence rule is gated against it.
//   steps of 2 to 4 samples at 15 dB: codewords ok at least 98 %. Measured with
//   the evidence rule / committed: FFT 64 1178, 1198, 1200 / 1031, 1015, 1010 of
//   1200; FFT 128 step 4 2400 / 2224 of 2400 (steps 2 and 3 at FFT 128 and all
//   SSB steps stay within the jump limit, 100 % either way).
//   floor (kLoss1 + 1 dB, mode 48), no step, step 2, step 4: no worse than the
//   committed count minus 1 % of the codewords sent (measured above it in all
//   nine cells).
//   two-ray 0.7 at cp/2: the window is never moved back at 10 dB (0 bursts);
//   at the floor codewords ok are at least 97 % of the committed count
//   (measured 1002 / 1196 / 1179 against 936 / 1199 / 1187).
struct TrackCommitted { size_t v[8]; };

void testWindowTracking(size_t bursts) {
    std::printf("=== 14x: window delay through timing steps and a two-ray channel, %zu bursts a cell ===\n", bursts);
    struct P { const char* name; OFDMParams o; TrackCommitted committed; };
    // Committed-hold counts of codewords ok in 200 bursts, in the order of `cases`.
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8), {{1031, 1015, 1010, 1180, 1090, 1003, 1200, 936}}},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16), {{2400, 2400, 2224, 1199, 1121, 1115, 2400, 1199}}},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), {{1200, 1200, 1200, 1191, 1186, 1181, 1200, 1187}}} };
    const double low = kLoss1.lowrate_bpsk_14 + 1.0;
    const TrackCase cases[] = {
        {"step 2, 15 dB",        15.0, 2, 0.0, true},
        {"step 3, 15 dB",        15.0, 3, 0.0, true},
        {"step 4, 15 dB",        15.0, 4, 0.0, true},
        {"no step, floor",       low,  0, 0.0, false},
        {"step 2, floor",        low,  2, 0.0, false},
        {"step 4, floor",        low,  4, 0.0, false},
        {"two-ray 0.7, 10 dB",   10.0, 0, 0.7, true},
        {"two-ray 0.7, floor",   low,  0, 0.7, false},
    };
    for (const P& p : ps) {
        for (size_t ci = 0; ci < sizeof cases / sizeof cases[0]; ++ci) {
            const TrackCase& c = cases[ci];
            size_t br = 0;
            const TrackBurst t = trackCell(p.o, c, bursts, br);
            const double pct = t.sent ? 100.0 * static_cast<double>(t.ok) / static_cast<double>(t.sent) : 0.0;
            // The pinned committed counts are for 200 bursts; scale for another count.
            const double committed = static_cast<double>(p.committed.v[ci]) * static_cast<double>(bursts) / 200.0;
            char msg[400];
            std::snprintf(msg, sizeof msg, "%s, %s (%.2f dB): codewords ok %llu of %llu (%.1f %%; committed hold %.0f), window moved back in %zu bursts (%llu times), jumps seen %llu followed %llu",
                          p.name, c.name, c.esn0, static_cast<unsigned long long>(t.ok), static_cast<unsigned long long>(t.sent),
                          pct, committed, br, static_cast<unsigned long long>(t.realigned),
                          static_cast<unsigned long long>(t.jumps), static_cast<unsigned long long>(t.followed));
            std::printf("  %s\n", msg);
            const double ok = static_cast<double>(t.ok), sent = static_cast<double>(t.sent);
            if (ci < 3) check(t.sent > 0 && ok >= 0.98 * sent, msg);
            else if (ci < 6) check(ok + 0.01 * sent >= committed, msg);
            else if (ci == 6) check(br == 0 && t.sent > 0, msg);
            else check(ok >= 0.97 * committed, msg);
        }
    }
}

// 14u: lock latency. The level control ahead of the receiver holds its gain
// only once the lock is reported, so a preamble must be found soon after it
// ends: a burst's first frame decodes through a gain that is still moving
// otherwise (engine burst test, 64-QAM 2/3 at 30 dB: 3 of 29 first frames
// undecoded with a search window of three preambles, none with a window of one
// and a half). Bursts after noise of every phase against the search windows,
// the receiver fed 256 samples at a time: the lock must stand within half a
// preamble, a cyclic prefix, and one chunk of the preamble's end, and the
// burst's frames must all be cut.
struct LatencyRun { bool locked = false; long latency = 0; size_t frames = 0, sent = 0; };

LatencyRun runLockLatency(const OFDMParams& o, double esn0_db, uint32_t seed, size_t frames) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    CarrierLinkConfig cfg = makeCfg(o, m48, m48, 0.0, kLowRateFloor);
    cfg.preamble_every_frames = 2;
    const size_t pre = carrierPreambleSamples(cfg);
    LatencyRun r;
    r.sent = frames;
    CarrierTx tx(cfg);
    Packets pk(0x9E000000u + seed);
    ComplexBuf x;
    const size_t pad = 37 + (seed * 2654435761u) % (3 * pre);
    x.assign(pad, ComplexSample(0.f, 0.f));
    for (size_t f = 0; f < frames; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
    }
    x.resize(x.size() + 3 * pre, ComplexSample(0.f, 0.f));
    addNoise(x, sigma2For(cfg, esn0_db), 0x9E100000u + seed);
    CarrierRx rx(cfg);
    const size_t chunk = 256;
    for (size_t i = 0; i < x.size(); i += chunk) {
        const size_t n = std::min(chunk, x.size() - i);
        rx.process(x.data() + i, n);
        if (!r.locked && rx.state() != CarrierRxState::Searching) {
            r.locked = true;
            r.latency = static_cast<long>(i + n) - static_cast<long>(pad + pre);
        }
    }
    r.frames = rx.stats().frames;
    return r;
}

void testLockLatency() {
    std::printf("=== 14u: lock latency after the preamble ===\n");
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()},
                     {"default plan", defaultOfdm()} };
    const size_t kBursts = 24, kFrames = 4;
    for (const P& p : ps) {
        for (double esn0 : {kLoss1.lowrate_bpsk_14 + 3.0, 30.0}) {
            const CarrierLinkConfig cfg = makeCfg(p.o, kLinkModeLowRateFrom, kLinkModeLowRateFrom, 0.0, kLowRateFloor);
            const long pre = static_cast<long>(carrierPreambleSamples(cfg));
            const long limit = pre / 2 + static_cast<long>(p.o.cpLength()) + 256;
            size_t locked = 0, within = 0, cut = 0;
            long worst = -1000000;
            for (size_t b = 0; b < kBursts; ++b) {
                const LatencyRun r = runLockLatency(p.o, esn0, static_cast<uint32_t>(b + 1), kFrames);
                if (r.locked) { ++locked; worst = std::max(worst, r.latency); }
                if (r.locked && r.latency <= limit) ++within;
                if (r.frames + 1 >= r.sent) ++cut;
            }
            char msg[300];
            std::snprintf(msg, sizeof msg, "%s at %.2f dB: %zu of %zu bursts locked, %zu within %ld samples of the preamble's end (worst %ld), %zu with every frame cut",
                          p.name, esn0, locked, kBursts, within, limit, worst, cut);
            std::printf("  %s\n", msg);
            check(locked == kBursts && within == kBursts && cut == kBursts, msg);
        }
    }
}

// 14v: the acquisition grid. A burst of floor mode 48 (preamble with the K the
// plan's rule gives) at a carrier offset of `off_sc` subcarriers (sign by seed
// parity), noise at Es/N0, through the whole receiver with the acquisition
// range `range_sc` (0: none, the receiver's default of 16 subcarriers; the
// search reaches 6 subcarriers past the range, the accept range is the range
// plus half a subcarrier). Offsets by class, with R the range:
//   in range      |off| <= R: must lock on the first preamble, decode, and
//                 report the offset to 0.1 subcarrier;
//   past the limit R + 1 and R + 4: the preamble is found and refused, nothing
//                 locks, no frame is delivered;
//   beyond the search R + 8, R + 12, 40: nothing may lock or deliver (a
//                 provisional lock dropped unconfirmed is allowed).
struct GridBurst { uint64_t acq = 0, frames = 0, refused = 0, unconfirmed = 0; size_t sent = 0, delivered = 0, corrupt = 0; uint64_t cw = 0, cw_ok = 0; double cfo_err_sc = 1e9; };

GridBurst runGridBurst(const OFDMParams& o, double range_sc, double off_sc, double esn0_db, uint32_t seed, size_t frames) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    CarrierLinkConfig cfg = makeCfg(o, m48, m48, 0.0, kLowRateFloor);
    cfg.preamble_every_frames = 2;
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    const double spacing = fs / static_cast<double>(cfg.ofdm.fft_size);
    if (range_sc > 0.0) {
        cfg.cfo_acquisition_range_hz = range_sc * spacing;
        const std::string why = validateCarrierLinkConfig(cfg);
        if (!why.empty()) { std::printf("grid config refused: %s\n", why.c_str()); std::exit(2); }
    }
    GridBurst r;
    r.sent = frames;
    CarrierTx tx(cfg);
    Packets pk(0x9F000000u + seed);
    ComplexBuf x;
    const size_t pad = 37 + (seed * 2654435761u) % (3 * cfg.ofdm.symbolLength());
    x.assign(pad, ComplexSample(0.f, 0.f));
    for (size_t f = 0; f < frames; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
    }
    const double off_hz = ((seed & 1u) ? -1.0 : 1.0) * off_sc * spacing;
    rotateCarrier(x, off_hz, fs);
    addNoise(x, sigma2For(cfg, esn0_db), 0x9F100000u + seed);
    CarrierRx rx(cfg);
    feedChunks(rx, x, 2048);
    const RxOut o2 = finish(rx, pk.sent);
    r.acq = o2.st.acquisitions; r.frames = o2.st.frames; r.refused = o2.st.offset_refused;
    r.unconfirmed = o2.st.acq_unconfirmed;
    r.cw = o2.st.codewords; r.cw_ok = o2.st.codewords_ok;
    r.delivered = o2.d.ids.size(); r.corrupt = o2.d.corrupt;
    r.cfo_err_sc = std::fabs(static_cast<double>(o2.cfo_hz) - off_hz) / spacing;
    return r;
}

struct GridCell { size_t n = 0, locked = 0, decoded = 0, refused = 0, falsel = 0, unconfirmed = 0, freq_ok = 0, delivered = 0; uint64_t cw = 0, cw_ok = 0; };

void testAcquisitionGrid(size_t bursts, bool full, int only_plan = -1, double low_shift_db = 0.0, bool beyond_only = false) {
    std::printf("=== 14v: acquisition grid (%zu bursts a cell%s) ===\n", bursts, full ? ", full grid" : "");
    struct P { const char* name; OFDMParams o; };
    std::vector<P> ps = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                          {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                          {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    if (full) ps.push_back({"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32)});
    enum Kind { In, Past, Beyond };
    struct Off { double sc, range; Kind kind; };
    std::vector<Off> offs;
    if (full) {
        for (double s : {0.45, 1.0, 5.0}) offs.push_back({s, 0.0, In});
        offs.push_back({20.0, 24.0, In});
        for (double s : {17.0, 20.0}) offs.push_back({s, 0.0, Past});
        for (double s : {25.0, 28.0}) offs.push_back({s, 24.0, Past});
        for (double s : {23.0, 24.0, 25.0, 26.0, 27.0, 28.0, 29.0, 30.0, 40.0}) offs.push_back({s, 0.0, Beyond});
        for (double s : {32.0, 36.0, 40.0}) offs.push_back({s, 24.0, Beyond});
    } else {
        for (double s : {0.45, 5.0}) offs.push_back({s, 0.0, In});
        offs.push_back({20.0, 24.0, In});
        offs.push_back({17.0, 0.0, Past});
        offs.push_back({28.0, 24.0, Past});
        offs.push_back({24.0, 0.0, Beyond});
        offs.push_back({36.0, 24.0, Beyond});
    }
    if (beyond_only) offs.erase(std::remove_if(offs.begin(), offs.end(), [](const Off& o) { return o.kind != Beyond; }), offs.end());
    const size_t kFrames = 4;
    int plan_i = -1;
    for (const P& p : ps) {
        if (only_plan >= 0 && ++plan_i != only_plan) continue;
        const double half = static_cast<double>(p.o.fft_size) / 2.0;
        const SubcarrierAllocation al = computeAllocation(p.o);
        const bool narrow = 2 * (al.dataCount() + al.pilotCount()) < p.o.fft_size;   // the active band under half the FFT
        // The most robust mode's 1 % point through CarrierTx, noise and
        // CarrierRx on the small plans is 1 dB above kLoss1 (measured with 30
        // bursts a cell, codewords ok at -4.37 dB / -3.37 dB / -2.37 dB: FFT
        // 64 84 to 89 % / 99 to 100 % / 100 %; FFT 128 92 to 100 % / 100 % /
        // 100 %; SSB 72 to 76 % / 99.2 to 100 % / 100 %), so the low level is
        // kLoss1 + 1 dB; the lock itself is gated at -4.37 dB by 14r.
        const double low = kLoss1.lowrate_bpsk_14 + 1.0 + low_shift_db;
        const double levels[] = {low, 10.0, 30.0};
        std::printf("  %s\n    offset(sc) range  level(dB)  locked decoded refused false unconfirmed delivered  codewords ok\n", p.name);
        for (const Off& of : offs) {
            // An offset at or past half the sample rate wraps onto the other
            // side of the band and means nothing; the range must also fit the
            // plan (validation refuses ranges past rate/2 - 7 spacings).
            if (of.sc >= half - 0.5) continue;
            if (of.range > 0.0 && of.range > half - 7.0) continue;
            for (double esn0 : levels) {
                GridCell c;
                for (size_t b = 0; b < bursts; ++b) {
                    const GridBurst r = runGridBurst(p.o, of.range, of.sc, esn0, static_cast<uint32_t>(b + 1), kFrames);
                    ++c.n;
                    const bool first = r.acq == 1 && r.frames + 1 >= r.sent;
                    const bool dec = first && r.corrupt == 0 && r.cw > 0 && r.cw_ok == r.cw;
                    if (of.kind == In) {
                        if (first) { ++c.locked; c.cw += r.cw; c.cw_ok += r.cw_ok; }
                        if (dec) ++c.decoded;
                        if (first && r.cfo_err_sc < 0.1) ++c.freq_ok;
                    } else {
                        if (r.refused > 0 && r.acq == 0) ++c.refused;
                        if (r.acq > 0 || r.frames > 0 || r.delivered > 0) ++c.falsel;
                    }
                    c.unconfirmed += r.unconfirmed;
                    c.delivered += r.delivered;
                }
                std::printf("    %9.2f %5.0f %9.2f  %6zu %7zu %7zu %5zu %11zu %9zu  %5.1f %%\n", of.sc, of.range, esn0, c.locked, c.decoded, c.refused, c.falsel, c.unconfirmed, c.delivered,
                            c.cw ? 100.0 * static_cast<double>(c.cw_ok) / static_cast<double>(c.cw) : 0.0);
                char msg[260];
                const bool lowlvl = esn0 < 0.0;
                const size_t need_pct = lowlvl ? 95 : 100;
                if (of.kind == In) {
                    std::snprintf(msg, sizeof msg, "%s, offset %.2f sc (range %.0f) at %.2f dB: %zu of %zu locked on the first preamble, %zu with every codeword ok, codewords ok %llu of %llu, %zu with the offset within 0.1 sc (need locked and codewords ok at least %zu %%)",
                                  p.name, of.sc, of.range, esn0, c.locked, c.n, c.decoded, static_cast<unsigned long long>(c.cw_ok), static_cast<unsigned long long>(c.cw), c.freq_ok, need_pct);
                    check(c.locked * 100 >= c.n * need_pct && c.cw_ok * 100 >= c.cw * need_pct && c.cw > 0 && c.freq_ok * 100 >= c.locked * 99, msg);
                } else if (of.kind == Past) {
                    std::snprintf(msg, sizeof msg, "%s, offset %.2f sc past the limit (range %.0f) at %.2f dB: %zu of %zu refused, %zu with a lock or a frame (need refused >= %zu %%, none locked)",
                                  p.name, of.sc, of.range, esn0, c.refused, c.n, c.falsel, need_pct);
                    check(c.falsel == 0 && c.refused * 100 >= c.n * need_pct, msg);
                } else {
                    std::snprintf(msg, sizeof msg, "%s, offset %.2f sc beyond the search (range %.0f) at %.2f dB: %zu of %zu bursts with a lock or a frame that survived (need 0), %zu dropped unconfirmed",
                                  p.name, of.sc, of.range, esn0, c.falsel, c.n, c.unconfirmed);
                    check(c.falsel == 0, msg);
                    // A narrow plan (the SSB plan, 77 of 256 bins) searches 12
                    // subcarriers past its range, so a preamble past the range
                    // is found at its own offset and refused instead of
                    // aliasing into the range and being dropped after a
                    // provisional lock. Measured on the SSB plan with 100 bursts
                    // a cell, 24 cells at 23 to 40 subcarriers at 10 and 30 dB:
                    // unconfirmed 7 to 18 a cell before, 0 in every cell after.
                    // The wider plans stay at 0 to 4 in 300, so no gate there.
                    if (narrow) {
                        std::snprintf(msg, sizeof msg, "%s, offset %.2f sc (range %.0f) at %.2f dB: %zu of %zu bursts dropped unconfirmed (need 0)",
                                      p.name, of.sc, of.range, esn0, c.unconfirmed, c.n);
                        check(c.unconfirmed == 0, msg);
                    }
                }
            }
        }
    }
}

// 14v2: the accept limit at its edge. The limit is the acquisition range plus
// half a subcarrier (16 subcarriers when there is no range): a preamble 0.1
// subcarrier inside must lock on the first preamble and decode, one 0.1 outside
// must be refused, counted, and never locked on, at 30 dB and at the floor.
// Both refusals of CarrierRx::acquire (the search's offset past the limit, and
// the offset the lock's own check moves it to) count in offset_refused; this
// pair holds the decision to the limit within 0.1 subcarrier, which the search
// meets (rms error 0.001 at 10 dB). The second refusal alone cannot be made to
// happen by a signal: it needs the search to read inside the limit and the check
// to move it outside, and the search's error beyond 0.1 subcarrier is 0 of 4000
// hits at -4.37 dB.
void testAcceptEdge() {
    std::printf("=== 14v2: the accept limit at its edge ===\n");
    struct P { const char* name; OFDMParams o; double range_sc; double limit_sc; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8, no range", smallFftParams(64, 12000, 8), 0.0, kCarrierDriftLimitSubcarriers},
                     {"SSB FFT 256 at 8 kHz, no range", ssbOfdm(), 0.0, kCarrierDriftLimitSubcarriers},
                     {"SSB FFT 256 at 8 kHz, range 24", ssbOfdm(), 24.0, 24.5} };
    for (const P& p : ps) {
        for (double esn0 : {30.0, kLoss1.lowrate_bpsk_14 + 3.0}) {
            size_t in_ok = 0, out_ok = 0;
            const size_t n = 4;
            for (uint32_t s = 1; s <= n; ++s) {   // odd seeds turn the carrier down, even seeds up
                const GridBurst a = runGridBurst(p.o, p.range_sc, p.limit_sc - 0.1, esn0, 7000 + s, 3);
                if (a.acq == 1 && a.refused == 0 && a.frames >= a.sent - 1) ++in_ok;
                const GridBurst b = runGridBurst(p.o, p.range_sc, p.limit_sc + 0.1, esn0, 7100 + s, 3);
                if (b.acq == 0 && b.refused > 0 && b.frames == 0) ++out_ok;
            }
            char msg[300];
            std::snprintf(msg, sizeof msg, "%s at %.2f dB: %zu of %zu bursts 0.1 subcarrier inside the limit (%.1f) locked, %zu of %zu 0.1 outside refused and not locked",
                          p.name, esn0, in_ok, n, p.limit_sc, out_ok, n);
            std::printf("  %s\n", msg);
            check(in_ok == n && out_ok == n, msg);
        }
    }
}

// 14z: what a provisional lock that is dropped unconfirmed costs. A burst of
// `a_frames` frames at a carrier offset past the search (the receiver takes it
// for a preamble at an aliased offset, locks provisionally, and drops the lock
// when the first frame's PLS fails), directly followed by an in-range burst of
// 4 frames at 0.45 subcarrier, so the second preamble arrives one preamble
// spacing (a_frames = 2) or one frame (a_frames = 1) after the first. The
// control is the same stream with silence in place of the first burst.
struct ProvTrial {
    uint64_t acq = 0, unconfirmed = 0;
    size_t delivered = 0, sent = 0;
    long lock_at = -1, drop_at = -1;   // sample index (64-sample chunks) of the provisional lock and of its drop
    long b_start = 0;
};

ProvTrial runProvTrial(const OFDMParams& o, double off_a_sc, double esn0_db, uint32_t seed, size_t a_frames, bool with_a) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    CarrierLinkConfig cfg = makeCfg(o, m48, m48, 0.0, kLowRateFloor);
    cfg.preamble_every_frames = 2;
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    const double spacing = fs / static_cast<double>(cfg.ofdm.fft_size);
    const size_t pad = 37 + (seed * 2654435761u) % (3 * cfg.ofdm.symbolLength());
    ComplexBuf xa(pad, ComplexSample(0.f, 0.f));
    {
        CarrierTx tx(cfg);
        Packets pk(0x9E000000u + seed);
        for (size_t f = 0; f < a_frames; ++f) {
            pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
            tx.emitFrame(xa);
        }
    }
    ComplexBuf xb;
    CarrierTx txb(cfg);
    Packets pkb(0x9E100000u + seed);
    for (size_t f = 0; f < 4; ++f) {
        pkb.topUp(txb, 2 * txb.framePayloadBytes() + 64);
        txb.emitFrame(xb);
    }
    rotateCarrier(xb, 0.45 * spacing, fs);
    if (with_a) rotateCarrier(xa, ((seed & 1u) ? -1.0 : 1.0) * off_a_sc * spacing, fs);
    else std::fill(xa.begin(), xa.end(), ComplexSample(0.f, 0.f));
    ProvTrial r;
    r.b_start = static_cast<long>(xa.size());
    ComplexBuf x = xa;
    x.insert(x.end(), xb.begin(), xb.end());
    x.insert(x.end(), 2 * cfg.ofdm.symbolLength(), ComplexSample(0.f, 0.f));
    addNoise(x, sigma2For(cfg, esn0_db), 0x9E200000u + seed);
    CarrierRx rx(cfg);
    const size_t chunk = 64;
    for (size_t i = 0; i < x.size(); i += chunk) {
        rx.process(x.data() + i, std::min(chunk, x.size() - i));
        const long at = static_cast<long>(std::min(x.size(), i + chunk));
        if (r.lock_at < 0 && rx.state() == CarrierRxState::Locked) r.lock_at = at;
        if (r.lock_at >= 0 && r.drop_at < 0 && rx.stats().acq_unconfirmed > 0) r.drop_at = at;
    }
    const RxOut out = finish(rx, pkb.sent);
    r.acq = out.st.acquisitions;
    r.unconfirmed = out.st.acq_unconfirmed;
    r.delivered = out.d.ids.size();
    r.sent = pkb.sent.size();
    return r;
}

void measureProvisionalCost(size_t bursts, int only_plan, double off_sc, double esn0_db) {
    std::printf("=== 14z: cost of a dropped provisional lock (offset %.1f sc, %.2f dB, %zu bursts a cell) ===\n", off_sc, esn0_db, bursts);
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    std::printf("  plan                       first burst  dropped locks  mean s locked  second burst in those: packets delivered, control, bursts with fewer than control, first burst ends (s) after its preamble\n");
    int pi = -1;
    for (const P& p : ps) {
        if (only_plan >= 0 && ++pi != only_plan) continue;
        const CarrierLinkConfig cfg = makeCfg(p.o, kLinkModeLowRateFrom, kLinkModeLowRateFrom, 0.0, kLowRateFloor);
        const double frame_s = static_cast<double>(cfg.frame.symbols_per_frame * cfg.ofdm.symbolLength()) / static_cast<double>(p.o.sample_rate);
        for (size_t a_frames : {static_cast<size_t>(2), static_cast<size_t>(1)}) {
            size_t dropped = 0, deliv = 0, ctrl = 0, worse = 0;
            double sec = 0.0;
            for (size_t b = 0; b < bursts; ++b) {
                const uint32_t seed = static_cast<uint32_t>(b + 1);
                const ProvTrial t = runProvTrial(p.o, off_sc, esn0_db, seed, a_frames, true);
                if (t.unconfirmed == 0 || t.lock_at < 0 || t.drop_at < 0) continue;
                const ProvTrial c = runProvTrial(p.o, off_sc, esn0_db, seed, a_frames, false);
                ++dropped;
                sec += static_cast<double>(t.drop_at - t.lock_at) / static_cast<double>(p.o.sample_rate);
                deliv += t.delivered;
                ctrl += c.delivered;
                if (t.delivered < c.delivered) ++worse;
            }
            std::printf("  %-26s %2zu frames    %9zu       %9.2f      %zu, %zu, %zu   (frame %.2f s)\n", p.name, a_frames, dropped,
                        dropped ? sec / static_cast<double>(dropped) : 0.0, deliv, ctrl, worse, frame_s);
        }
    }
}

// 14s: the periodic check scans with an FFT cross-correlation and evaluates the
// exact statistic only at the best candidates. Against the exact statistic at
// every start of its range (the same check asked for one start at a time) on
// the check's own range: on a real preamble and on payload, at -4.37 dB, 0 dB,
// and 30 dB, with and without a strong tone beside the band. The statistic
// must agree to 0.1 % and the position exactly.
void testCheckScanExact() {
    std::printf("=== 14s: the check's pruned scan and the exact statistic at every start agree ===\n");
    struct P { const char* name; uint32_t fft, rate, cp; };
    const P ps[] = { {"FFT 256 at 48 kHz, CP 32", 256, 48000, 32}, {"FFT 1024 at 48 kHz, CP 128", 1024, 48000, 128},
                     {"FFT 2048 at 48 kHz, CP 256", 2048, 48000, 256} };
    for (const P& p : ps) {
        size_t n = 0, bad_stat = 0, bad_pos = 0;
        double worst = 0.0;
        for (int tone = 0; tone < 2; ++tone) {
            for (double esn0 : {kLoss1.lowrate_bpsk_14, 0.0, 30.0}) {
                const OFDMParams o = smallFftParams(p.fft, p.rate, p.cp);
                const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
                CarrierLinkConfig cfg = makeCfg(o, q, q, 1.0);
                cfg.preamble_every_frames = 1;
                CarrierTx tx(cfg);
                Packets pk(0x9F000000u + static_cast<uint32_t>(p.fft));
                ComplexBuf x;
                for (int f = 0; f < 2; ++f) { pk.topUp(tx, 2 * tx.framePayloadBytes() + 64); tx.emitFrame(x); }
                addNoise(x, sigma2For(cfg, esn0), 0x9F100000u + static_cast<uint32_t>(p.fft) + static_cast<uint32_t>(esn0 * 100.0 + 500.0));
                if (tone) {
                    double pw = 0.0;
                    for (const ComplexSample& s : x) pw += std::norm(s);
                    const double amp = 3.0 * std::sqrt(pw / static_cast<double>(x.size()));
                    for (size_t i = 0; i < x.size(); ++i) {
                        const double a = std::fmod(2.0 * kPi * 0.43 * static_cast<double>(i), 2.0 * kPi);
                        x[i] += ComplexSample(static_cast<float>(amp * std::cos(a)), static_cast<float>(amp * std::sin(a)));
                    }
                }
                const size_t sym = cfg.ofdm.symbolLength(), cp = cfg.ofdm.cpLength();
                const size_t K = cfg.frame.preamble_long_syms;
                const PreambleSearch det(cfg.ofdm, K, 0.0);
                const size_t pre_len = carrierPreambleSamples(cfg);
                const long d0 = static_cast<long>(kCarrierShortReps * (cfg.ofdm.fft_size / 4) + cp + cp / 2);
                const long tol = static_cast<long>(carrierPreambleCheckSearch(cfg.ofdm));
                const size_t starts[] = { 0, pre_len + 2 * sym + sym / 3 + 1, pre_len + 2 * sym + 2 * (sym / 3 + 1) };
                for (size_t start : starts) {
                    if (start + pre_len + sym > x.size()) continue;
                    const ComplexSample* seg = x.data() + start;
                    const size_t len = pre_len + sym;
                    const PreambleHit fast = det.check(seg, len, d0, tol);
                    double best = -1.0; long best_pos = -1;
                    for (long d = d0 - tol; d <= d0 + tol; ++d) {
                        const PreambleHit one = det.check(seg, len, d, 0);
                        if (one.body_start == d && one.stat_a > best) { best = one.stat_a; best_pos = d; }
                    }
                    ++n;
                    if ((fast.body_start < 0) != (best_pos < 0)) { ++bad_stat; continue; }
                    if (best_pos < 0) continue;
                    const double rel = std::fabs(best - fast.stat_a) / std::max(best, 1e-12);
                    worst = std::max(worst, rel);
                    if (rel > 1e-3) ++bad_stat;
                    if (best_pos != fast.body_start) ++bad_pos;
                }
            }
        }
        char msg[260];
        std::snprintf(msg, sizeof msg, "%s: %zu checks, %zu statistics differ by more than 0.1 %% (worst %.2e), %zu positions differ", p.name, n, bad_stat, worst, bad_pos);
        std::printf("  %s\n", msg);
        check(n > 0 && bad_stat == 0 && bad_pos == 0, msg);
    }
}

// The time one periodic-preamble check takes against the preamble's own
// duration, at large FFT sizes: the check evaluates the statistic at every
// position of a window two cyclic prefixes and half an FFT either side.
void measurePreambleCheckTime() {
    struct P { const char* name; uint32_t fft, rate, cp; };
    const P ps[] = { {"FFT 256 at 48 kHz, CP 32", 256, 48000, 32}, {"FFT 2048 at 48 kHz, CP 256", 2048, 48000, 256},
                     {"FFT 8192 at 192 kHz, CP 1024", 8192, 192000, 1024} };
    for (const P& p : ps) {
        const OFDMParams o = smallFftParams(p.fft, p.rate, p.cp);
        const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
        CarrierLinkConfig cfg = makeCfg(o, q, q, 1.0);
        cfg.preamble_every_frames = 1;
        CarrierTx tx(cfg);
        Packets pk(0x9E000000u);
        ComplexBuf x;
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
        const size_t sym = cfg.ofdm.symbolLength(), cp = cfg.ofdm.cpLength();
        const size_t K = cfg.frame.preamble_long_syms;
        const size_t pre_len = carrierPreambleSamples(cfg);
        const size_t d0 = kCarrierShortReps * (cfg.ofdm.fft_size / 4) + cp + cp / 2;
        const size_t tol = carrierPreambleCheckSearch(cfg.ofdm);
        const PreambleSearch det(cfg.ofdm, K, 0.0);
        const auto t0 = std::chrono::steady_clock::now();
        const PreambleHit bs = det.check(x.data(), pre_len + sym, static_cast<long>(d0), static_cast<long>(tol));
        const bool ok = bs.body_start >= 0;
        const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        const double pre_s = static_cast<double>(pre_len) / p.rate;
        std::printf("%s, K=%zu: check %s, stat %.2f at offset %d of %zu, %.3f s for a preamble of %.3f s (%.1f %% of real time)\n",
                    p.name, K, ok ? "ran" : "did not run", bs.stat_a, static_cast<int>(bs.body_start), 2 * tol + 1, sec, pre_s, 100.0 * sec / pre_s);
        std::fflush(stdout);
    }
}

void measurePreambleCheck(size_t frames) {
    struct P { const char* name; uint32_t fft, rate, cp; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", 64, 12000, 8}, {"FFT 64 at 12 kHz, CP 16", 64, 12000, 16},
                     {"FFT 128 at 24 kHz, CP 16", 128, 24000, 16}, {"FFT 256 at 48 kHz, CP 32", 256, 48000, 32},
                     {"FFT 1024 at 48 kHz, CP 128", 1024, 48000, 128} };
    for (double esn0 : {kLoss1.bpsk_half_x4, kLoss1.lowrate_bpsk_14, kLoss1.qpsk_half}) {
        for (const P& p : ps) {
            const OFDMParams o = smallFftParams(p.fft, p.rate, p.cp);
            const PcheckResult r = preambleCheckMetrics(o, esn0, frames, 1);
            const double thr = checkThresholdOf(o);
            size_t miss = 0, alarm = 0;
            for (float m : r.pre) if (m < thr) ++miss;
            for (float m : r.pay) if (m >= thr) ++alarm;
            std::printf("%-27s K=%zu Es/N0 %6.2f dB (%zu preambles, %zu payload): thr %.2f: miss %zu alarm %zu\n",
                        p.name, r.k, esn0, r.pre.size(), r.pay.size(), thr, miss, alarm);
            std::fflush(stdout);
        }
    }
}

// Range 0 against range nonzero on a signal with no offset: same frames out.
void testWideZeroOffsetSame() {
    std::printf("=== 14e: zero offset, range 0 against the wide range ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    const CarrierLinkConfig c0 = ssbConfig(0.0), c1 = ssbConfig(kSsbRangeHz);
    size_t same = 0, n = 0;
    for (uint32_t seed = 1; seed <= 6; ++seed) {
        const WideTrial a = wideTrial(c0, 0.0, 0.1 * seed, esn0, 300 + seed, 40);
        const WideTrial b = wideTrial(c1, 0.0, 0.1 * seed, esn0, 300 + seed, 40);
        ++n;
        if (a.ok_stream && b.ok_stream && a.cw == b.cw && a.cw_ok == b.cw_ok && a.acq == b.acq && a.frames == b.frames) ++same;
        else std::printf("    seed %u: range 0 %zu/%zu cw %zu frames, wide %zu/%zu cw %zu frames\n", seed, a.cw_ok, a.cw, a.frames, b.cw_ok, b.cw, b.frames);
    }
    check(same == n, "zero offset: the wide range gives the same frame count and codeword count, all codewords ok (" +
          std::to_string(same) + " of " + std::to_string(n) + ")");
}

void testWideNoise() {
    std::printf("=== 14f: noise only, range 0 against the wide range ===\n");
    for (double range : {0.0, kSsbRangeHz}) {
        CarrierRx rx(ssbConfig(range));
        std::mt19937 rng(0xA015E);
        std::normal_distribution<float> nd(0.f, 0.3f);
        ComplexBuf chunk(800);
        const size_t total = 8000u * 120;
        for (size_t done = 0; done < total; done += chunk.size()) {
            for (auto& s : chunk) s = ComplexSample(nd(rng), nd(rng));
            rx.process(chunk.data(), chunk.size());
        }
        LinkPacket p; size_t packets = 0;
        while (rx.pop(p)) ++packets;
        std::printf("  range %.1f Hz: false acquisitions %llu in 120 s, packets %zu\n", range,
                    (unsigned long long)rx.stats().acquisitions, packets);
        check(packets == 0, "no packet from noise, range " + std::to_string(range));
    }
}

// `--widemeasure`: the numbers quoted with the wide-offset search.
void measureWide(int which) {
    const double esn0_thr = kLoss1.qpsk_half + 3.0;
    if (which == 0) {
        std::printf("ramp: QPSK 1/2 Es/N0 %.2f dB, 60 frames (%.0f s), start offset 2.5 subcarriers, wide range\n", esn0_thr,
                    60 * static_cast<double>(carrierFrameSamples(ssbConfig(0.0))) / 8000.0);
        for (double rate : {0.1, 0.25, 0.5, 1.0, 2.0, 5.0, 6.0, 7.0, 8.0, 12.0, 20.0}) {
            const WideTrial t = wideTrial(ssbConfig(kSsbRangeHz), -150.0, 0.3, esn0_thr, 950, 60, rate);
            std::printf("  ramp %4.2f Hz/s: first failed frame at %5.1f s, acq %zu, lost %zu, cw %zu/%zu, corrupt %zu, delivered %zu, end offset %+.0f Hz\n",
                        rate, t.first_fail_s, t.acq, t.lost, t.cw_ok, t.cw, t.corrupt, t.delivered, -150.0 + rate * 60.0 * t.frame_s);
        }
    }
    if (which == 1) {
        // Lock rate and time, per Es/N0 relative to the 1 % point, 30 trials each,
        // 12 frames each, random delay; "ok" = locked, ids 0.. contiguous, no failed codeword.
        std::printf("lock: QPSK 1/2, SSB plan, 12 frames a trial, 40 trials a cell\n");
        std::printf("  dB over 1%% point | range 0, offset 0 | wide range, offset 0 | wide range, random offset within +/-10 subcarriers\n"
                    "  locked = locked and 4 or more packets back, none corrupt; strict = also every codeword ok; time = mean seconds of input to lock\n");
        std::mt19937 rng(0x10C4);
        for (double rel : {-3.0, -2.0, -1.0, 0.0, 1.0, 3.0}) {
            const double esn0 = kLoss1.qpsk_half + rel;
            int ok[3] = {0, 0, 0}, lk[3] = {0, 0, 0}; double ls[3] = {0, 0, 0}; int nl[3] = {0, 0, 0};
            for (uint32_t k = 0; k < 40; ++k) {
                const double delay = (rng() % 1000) / 1000.0;
                const double off = ((static_cast<int>(rng() % 20001) - 10000) / 10000.0) * kSsbRangeHz;
                for (int c = 0; c < 3; ++c) {
                    const WideTrial t = wideTrial(ssbConfig(c == 0 ? 0.0 : kSsbRangeHz), c == 2 ? off : 0.0, delay, esn0, 5000 + k, 12);
                    if (t.ok_stream && t.cw > 0 && t.cw_ok == t.cw && t.acq >= 1) ++ok[c];
                    if (t.lock_s >= 0.0) { ls[c] += t.lock_s; ++nl[c]; }
                    if (t.lock_s >= 0.0 && t.corrupt == 0 && t.delivered >= 4) ++lk[c];
                }
            }
            std::printf("  %+5.1f | locked %2d strict %2d time %5.2f | locked %2d strict %2d time %5.2f | locked %2d strict %2d time %5.2f\n", rel,
                        lk[0], ok[0], nl[0] ? ls[0] / nl[0] : -1.0, lk[1], ok[1], nl[1] ? ls[1] / nl[1] : -1.0,
                        lk[2], ok[2], nl[2] ? ls[2] / nl[2] : -1.0);
        }
    }
    if (which == 5) {
        // Mean power of the short block, the long symbols and the data symbols as
        // transmitted (first frame, with its preamble), for the SSB plan and the default plan.
        for (int pl = 0; pl < 2; ++pl) {
            const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
            const OFDMParams o = pl == 0 ? ssbOfdm() : defaultOfdm();
            const CarrierLinkConfig c = makeCfg(o, q, q);
            CarrierTx tx(c);
            ComplexBuf x;
            tx.emitFrame(x);
            const size_t L = o.fft_size / 4, sh = kCarrierShortReps * L;
            const size_t pre = carrierPreambleSamples(c);
            auto pw = [&](size_t a, size_t b) {
                double s = 0.0;
                for (size_t i = a; i < b; ++i) s += std::norm(x[i]);
                return s / static_cast<double>(b - a);
            };
            const double ps = pw(0, sh), pl2 = pw(sh, pre), pd = pw(pre, x.size());
            std::printf("  %s: short %.5f long %.5f data %.5f | short/data %+.2f dB, long/data %+.2f dB (preamble %zu samples, frame %zu)\n",
                        pl == 0 ? "SSB plan" : "default plan", ps, pl2, pd, 10 * std::log10(ps / pd), 10 * std::log10(pl2 / pd), pre, x.size() - pre);
        }
    }
    if (which == 9) {
        // The short block against the data symbols on three plans (SSB, default, notched):
        // mean power, peak amplitude against the amplitude the data symbols exceed in 1e-4
        // of their samples, and the delay-and-correlate plateau of detectShortPreamble() on
        // the preamble in noise, 40 noise seeds a level, Es/N0 relative to QPSK 1/2's 1 % point.
        struct Plan { const char* name; OFDMParams o; };
        const Plan plans[] = { {"SSB 256 at 8 kHz", ssbOfdm()}, {"default 256 at 48 kHz", defaultOfdm()}, {"notched 512 at 48 kHz", notchedOfdm()} };
        const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
        for (const Plan& pl : plans) {
            const CarrierLinkConfig c = makeCfg(pl.o, q, q);
            CarrierTx tx(c);
            Packets pk(0x5107);
            const size_t L = pl.o.fft_size / 4, sh = kCarrierShortReps * L;
            const size_t pre = carrierPreambleSamples(c);
            ComplexBuf first, data;
            for (size_t f = 0; f < 80; ++f) {
                pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
                const bool has_pre = tx.nextFrameHasPreamble();
                ComplexBuf x;
                tx.emitFrame(x);
                if (f == 0) first = x;
                data.insert(data.end(), x.begin() + (has_pre ? static_cast<std::ptrdiff_t>(pre) : 0), x.end());
            }
            auto pw = [&](const ComplexBuf& x, size_t a, size_t b) {
                double s = 0.0;
                for (size_t i = a; i < b; ++i) s += std::norm(x[i]);
                return s / static_cast<double>(b - a);
            };
            const double ps = pw(first, 0, sh), pd = pw(data, 0, data.size());
            double peak = 0.0;
            for (size_t i = 0; i < sh; ++i) peak = std::max(peak, static_cast<double>(std::abs(first[i])));
            std::vector<float> amp(data.size());
            for (size_t i = 0; i < data.size(); ++i) amp[i] = std::abs(data[i]);
            std::sort(amp.begin(), amp.end());
            const double a4 = amp[static_cast<size_t>(static_cast<double>(amp.size()) * (1.0 - 1e-4))];
            std::printf("  %s: short %.6f data %.6f | short/data %+.2f dB | short peak %.4f, data 1e-4 exceedance %.4f, data max %.4f | peak/exceedance %+.2f dB (%zu data samples)\n",
                        pl.name, ps, pd, 10 * std::log10(ps / pd), peak, a4, static_cast<double>(amp.back()),
                        20 * std::log10(peak / a4), data.size());
            {
                CarrierTx t12(c);
                Packets p12(0x5108);
                const Sig s12 = transmit(t12, p12, 12);
                std::printf("     12-frame stream: %zu preambles, mean power %.6f = %+.2f dB against the data symbols, cadence %u frames\n",
                            s12.preambles, meanPower(s12.x), 10 * std::log10(meanPower(s12.x) / pd),
                            static_cast<unsigned>(c.preamble_every_frames));
            }
            OFDMSynchronizer sync(pl.o);
            for (double rel : {-3.0, -1.0, 0.0, 1.0, 3.0}) {
                const double s2 = sigma2For(c, kLoss1.qpsk_half + rel);
                double sum = 0.0, lo = 1e9; int hit25 = 0, hit15 = 0;
                for (uint32_t k = 0; k < 40; ++k) {
                    ComplexBuf w(pre + 3 * pl.o.fft_size, ComplexSample(0.f, 0.f));
                    std::copy(first.begin(), first.begin() + static_cast<std::ptrdiff_t>(std::min(first.size(), w.size())), w.begin());
                    addNoise(w, s2, 0xC0FFEEu + k);
                    SyncResult sr;
                    sync.detectShortPreamble(w, sr, kCarrierShortReps, 0.01f);
                    sum += sr.timing_metric; lo = std::min(lo, static_cast<double>(sr.timing_metric));
                    if (sr.timing_metric >= 0.25f) ++hit25;
                    if (sr.timing_metric >= 0.15f) ++hit15;
                }
                std::printf("     %+4.1f dB over 1%% point: plateau mean %.3f min %.3f, at or above 0.25: %d of 40, 0.15: %d of 40\n", rel, sum / 40.0, lo, hit25, hit15);
            }
        }
    }
    if (which == 8) {
        // Frame loss with no drift at each mode's 1 % point: same seeds before and after a
        // change of the receiver. Offsets within +/-0.4 subcarrier.
        struct Plan { const char* name; CarrierLinkConfig c; };
        const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
        const uint8_t b4 = static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_2, 4));
        std::vector<Plan> plans;
        plans.push_back({"SSB range 0, QPSK 1/2", ssbConfig(0.0)});
        plans.push_back({"SSB wide range, QPSK 1/2", ssbConfig(kSsbRangeHz)});
        {
            CarrierLinkConfig c = makeCfg(defaultOfdm(), q, q);
            plans.push_back({"default 48 kHz, QPSK 1/2", c});
            CarrierLinkConfig d = makeCfg(defaultOfdm(), b4, b4);
            plans.push_back({"default 48 kHz, BPSK 1/2 x4", d});
        }
        const double pts[] = {kLoss1.qpsk_half - 1.0, kLoss1.qpsk_half - 1.0, kLoss1.qpsk_half - 1.0, kLoss1.bpsk_half_x4};
        for (size_t pi = 0; pi < plans.size(); ++pi) {
            std::mt19937 rng(0x88);
            size_t cw = 0, bad = 0, frames = 0, acq = 0, retunes = 0;
            for (uint32_t k = 0; k < 40; ++k) {
                const double sp = static_cast<double>(plans[pi].c.ofdm.sample_rate) / plans[pi].c.ofdm.fft_size;
                const double off = ((static_cast<int>(rng() % 20001) - 10000) / 10000.0) * 0.4 * sp;
                const double delay = (rng() % 1000) / 1000.0;
                const WideTrial t = wideTrial(plans[pi].c, off, delay, pts[pi], 9000 + k, pi < 2 ? 20 : 60);
                cw += t.cw; bad += t.cw - t.cw_ok; frames += t.frames; acq += t.acq; retunes += t.drift_retunes;
            }
            std::printf("  %s at %.2f dB: %zu of %zu codewords failed, %zu frames, %zu acquisitions, %zu drift retunes\n",
                        plans[pi].name, pts[pi], bad, cw, frames, acq, retunes);
        }
    }
    if (which == 7) {
        // Fixed offsets, no drift: run with GW_DRIFTDBG set to print every preamble's residual.
        const double rel = std::atof(std::getenv("GW_REL") ? std::getenv("GW_REL") : "3");
        for (uint32_t k = 0; k < 20; ++k)
            wideTrial(ssbConfig(kSsbRangeHz), (static_cast<int>(k % 11) - 5) * 0.9 * kSsbSpacingHz, 0.05 * k,
                      kLoss1.qpsk_half + rel, 8000 + k, 12);
    }
    if (which == 6) {
        // Ramp trace: what the receiver's offset readouts do under a ramp.
        const double rate = 1.0;
        const CarrierLinkConfig cfg = ssbConfig(kSsbRangeHz);
        CarrierTx tx(cfg);
        Packets pk(0x71DE0001u);
        const Sig s = transmit(tx, pk, 40);
        ComplexBuf x = s.x;
        const double fs = 8000.0, off0 = 2.5 * kSsbSpacingHz;
        for (size_t n = 0; n < x.size(); ++n) {
            const double t = static_cast<double>(n) / fs;
            const double a = std::fmod(2.0 * kPi * (off0 * t + 0.5 * rate * t * t), 2.0 * kPi);
            x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
        addNoise(x, sigma2For(cfg, kLoss1.qpsk_half + 3.0), 0x5EED0001u);
        CarrierRx rx(cfg);
        size_t lastf = 0;
        for (size_t i = 0; i < x.size(); i += 800) {
            rx.process(x.data() + i, std::min<size_t>(800, x.size() - i));
            if (rx.stats().frames >= lastf + 4) {
                lastf = rx.stats().frames;
                const double t = static_cast<double>(i) / fs;
                std::printf("  t %5.1f s true %7.2f Hz | wide %7.2f frac %6.2f tracked %6.2f cfoHz %7.2f | residual vs true %6.2f | frames %zu cw %zu/%zu\n",
                            t, off0 + rate * t, rx.wideCfoHz(), rx.demodulator().fractionalCFOHz(), rx.demodulator().trackedFreqHz(), rx.cfoHz(),
                            off0 + rate * t - rx.cfoHz(), (size_t)rx.stats().frames, (size_t)rx.stats().codewords_ok, (size_t)rx.stats().codewords);
            }
        }
    }
    if (which == 3) {
        // Codewords lost 1 dB below the gate's level (0 dB over the 1 % point) with
        // an offset under half a subcarrier, where range 0 can lock too.
        std::printf("codeword loss at +0 dB over the 1 %% point, offset uniform within +/-0.4 subcarrier, 20 trials of 12 frames\n");
        std::mt19937 rng(0x77);
        size_t cw[3] = {0, 0, 0}, bad[3] = {0, 0, 0};
        for (uint32_t k = 0; k < 20; ++k) {
            const double off = ((static_cast<int>(rng() % 20001) - 10000) / 10000.0) * 0.4 * kSsbSpacingHz;
            const double delay = (rng() % 1000) / 1000.0;
            for (int c = 0; c < 3; ++c) {
                const double esn0 = kLoss1.qpsk_half;
                const WideTrial t = wideTrial(ssbConfig(c == 1 ? kSsbRangeHz : 0.0), c == 2 ? 0.0 : off, delay, esn0, 5000 + k, 12);
                cw[c] += t.cw; bad[c] += t.cw - t.cw_ok;
            }
            const double woff = ((static_cast<int>(rng() % 20001) - 10000) / 10000.0) * kSsbRangeHz;
            const WideTrial t = wideTrial(ssbConfig(kSsbRangeHz), woff, delay, kLoss1.qpsk_half, 5000 + k, 12);
            std::printf("    wide, offset %+6.2f subcarriers: %zu of %zu codewords failed, acq %zu, lock at %.2f s, cfo error %.2f Hz, wide %.2f Hz, last loss %d, frames %zu, pls failed %zu\n",
                        woff / kSsbSpacingHz, t.cw - t.cw_ok, t.cw, t.acq, t.lock_s, t.cfo_err_hz, t.wide_hz, t.loss, t.frames, t.pls_failed);
        }
        std::printf("  range 0 with offset: %zu of %zu codewords failed; wide range with offset: %zu of %zu; range 0 without offset: %zu of %zu\n",
                    bad[0], cw[0], bad[1], cw[1], bad[2], cw[2]);
    }
    if (which == 4) {
        const double hz = -8.16 * kSsbSpacingHz;
        int bad = 0;
        for (uint32_t k = 0; k < 16; ++k) {
            const WideTrial t = wideTrial(ssbConfig(kSsbRangeHz), hz, 0.1 * (k % 10), kLoss1.qpsk_half, 6000 + k, 8);
            if (t.pls_failed > 0 || t.acq != 1) ++bad;
            std::printf("  seed %u: acq %zu pls failed %zu cw %zu/%zu wide %.1f%s", k, t.acq, t.pls_failed, t.cw_ok, t.cw, t.wide_hz, (k % 2) ? "\n" : "   |");
        }
        std::printf("trials with a bad lock: %d of 16\n", bad);
    }
    if (which == 2) {
        std::printf("noise only, 1200 s each (SSB plan, 8 kHz)\n");
        for (float sigma : {0.03f, 0.1f, 0.3f, 1.0f}) {
            for (double range : {0.0, kSsbRangeHz}) {
                CarrierRx rx(ssbConfig(range));
                std::mt19937 rng(0xFA15E);
                std::normal_distribution<float> nd(0.f, sigma);
                ComplexBuf chunk(800);
                for (size_t done = 0; done < 8000u * 1200; done += chunk.size()) {
                    for (auto& s : chunk) s = ComplexSample(nd(rng), nd(rng));
                    rx.process(chunk.data(), chunk.size());
                }
                LinkPacket p; size_t packets = 0;
                while (rx.pop(p)) ++packets;
                std::printf("  sigma %.2f range %5.1f Hz: false acquisitions %llu, packets %zu\n", (double)sigma, range,
                            (unsigned long long)rx.stats().acquisitions, packets);
            }
        }
    }
}

struct FaSource { const char* name; double esn0; double shift_sc; bool payload; };

// `--lockrate [bursts]`: bursts of floor mode 48 locked once on their first
// preamble (the 14r count), at the mode's 1 % point and below it, with the
// preamble the plan's K rule gives; prints K, the acquisition threshold, and
// the rate. The sensitivity cost of a change to the acquisition threshold or
// to the K rule shows here, 40 bursts being too few to see a 2 % loss.
void measureLockRate(size_t bursts) {
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()},
                     {"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32)} };
    for (const P& p : ps) {
        const uint8_t m48 = kLinkModeLowRateFrom;
        const CarrierLinkConfig cfg = makeCfg(p.o, m48, m48, 0.0, kLowRateFloor);
        for (double esn0 : {kLoss1.lowrate_bpsk_14, kLoss1.lowrate_bpsk_14 - 1.0, kLoss1.lowrate_bpsk_14 - 2.0}) {
            size_t first_ok = 0, lost = 0, cut = 0;
            for (size_t b = 0; b < bursts; ++b) {
                const BurstResult r = runSmallFftBurst(p.o, kLowRateFloor, esn0, static_cast<uint32_t>(b + 1), 5);
                if (r.acq == 1 && r.frames + 1 >= r.sent_frames) ++first_ok;
                lost += r.lost;
                cut += r.frames;
            }
            std::printf("  %s K=%u thr %.2f at %.2f dB: %zu of %zu bursts locked once on the first preamble, %zu locks lost, %zu frames cut\n",
                        p.name, static_cast<unsigned>(cfg.frame.preamble_long_syms),
                        PreambleSearch(cfg.ofdm, cfg.frame.preamble_long_syms, 22.0).thresholdA(kAcquirePfaA), esn0, first_ok, bursts, lost, cut);
        }
    }
}

// `--falselock [streams]`: through the whole receiver, streams of 100 frames
// that hold no preamble (noise alone, or payload turned by a random offset to
// 12 subcarriers plus noise) and how many of them make it acquire. The SSB
// plan has its +-10 subcarrier offset range on, the others have none.
struct FalseLockRun { size_t acquisitions = 0, streams_locked = 0, delivered = 0, unconfirmed = 0; double seconds = 0.0; };

FalseLockRun falseLockRun(const OFDMParams& o, double range_hz, const FaSource& s, size_t streams) {
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig cfg = makeCfg(o, q, q, 1.0, kLowRateFloor);
    cfg.preamble_every_frames = 100000;
    cfg.cfo_acquisition_range_hz = range_hz;
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    const double spacing = fs / static_cast<double>(cfg.ofdm.fft_size);
    FalseLockRun r;
    size_t samples = 0;
    for (size_t t = 0; t < streams; ++t) {
        CarrierTx tx(cfg);
        Packets pk(0x9E100000u + static_cast<uint32_t>(t));
        ComplexBuf x;
        for (int f = 0; f < 101; ++f) { pk.topUp(tx, 2 * tx.framePayloadBytes() + 64); tx.emitFrame(x); }
        x.erase(x.begin(), x.begin() + static_cast<ptrdiff_t>(carrierPreambleSamples(cfg) + carrierFrameSamples(cfg)));
        if (!s.payload) std::fill(x.begin(), x.end(), ComplexSample(0.f, 0.f));
        else {
            const double u = (static_cast<double>((t * 2654435761u) % 100001u) / 100000.0 * 2.0 - 1.0) * s.shift_sc;
            rotateCarrier(x, u * spacing, fs);
        }
        addNoise(x, sigma2For(cfg, s.payload ? s.esn0 : 0.0), 0xFA200000u + static_cast<uint32_t>(t));
        CarrierRx rx(cfg);
        for (size_t i = 0; i < x.size(); i += 2048) rx.process(x.data() + i, std::min<size_t>(2048, x.size() - i));
        r.acquisitions += rx.stats().acquisitions;
        r.unconfirmed += rx.stats().acq_unconfirmed;
        { LinkPacket lp; while (rx.pop(lp)) ++r.delivered; }
        if (rx.stats().acquisitions) ++r.streams_locked;
        samples += x.size();
    }
    r.seconds = static_cast<double>(samples) / fs;
    return r;
}

// 14w: false locks. Streams of 100 frames that hold no preamble (noise alone, or
// payload turned by a random offset of up to 12 subcarriers plus noise), through
// the whole receiver: no lock may survive the provisional state and no frame
// may be delivered. A provisional lock that the first frame's PLS does not
// confirm is dropped and counts as refused (acq_unconfirmed), which is allowed.
void testFalseLockGate(size_t streams) {
    std::printf("=== 14w: false locks on input with no preamble (%zu streams a cell) ===\n", streams);
    struct P { const char* name; OFDMParams o; double range_hz; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8), 0.0},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16), 0.0},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), kSsbRangeHz} };
    const FaSource srcs[] = { {"noise", 0.0, 0.0, false},
                              {"payload at -4.37 dB, offset to 12 sc", kLoss1.lowrate_bpsk_14, 12.0, true},
                              {"payload at 30 dB, offset to 12 sc", 30.0, 12.0, true} };
    for (const P& p : ps) {
        for (const FaSource& s : srcs) {
            const FalseLockRun r = falseLockRun(p.o, p.range_hz, s, streams);
            char msg[300];
            std::snprintf(msg, sizeof msg, "%s, %s: %zu of %zu streams (%.0f s) acquired, %zu frames delivered, %zu locks dropped unconfirmed (allowed; need none acquired and none delivered)",
                          p.name, s.name, r.streams_locked, streams, r.seconds, r.delivered, r.unconfirmed);
            std::printf("  %s\n", msg);
            check(r.streams_locked == 0 && r.acquisitions == 0 && r.delivered == 0, msg);
        }
    }
}

void measureFalseLock(size_t streams) {
    struct P { const char* name; OFDMParams o; double range_hz; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8), 0.0},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16), 0.0},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm(), kSsbRangeHz},
                     {"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32), 0.0} };
    const FaSource srcs[] = { {"noise", 0.0, 0.0, false}, {"payload +3.7 dB, offset to 12 sc", 3.7, 12.0, true},
                              {"payload +20 dB, offset to 12 sc", 20.0, 12.0, true} };
    for (const P& p : ps) {
        for (const FaSource& s : srcs) {
            const FalseLockRun r = falseLockRun(p.o, p.range_hz, s, streams);
            std::printf("  %s, %s: %zu of %zu streams (%.0f s of signal) locked, %zu acquisitions\n", p.name, s.name,
                        r.streams_locked, streams, r.seconds, r.acquisitions);
        }
    }
}

void measureSearchCpu() {
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32)},
                     {"FFT 2048 at 48 kHz, CP 256", smallFftParams(2048, 48000, 256)},
                     {"FFT 8192 at 48 kHz, CP 1024", smallFftParams(8192, 48000, 1024)} };
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    for (const P& p : ps) {
        const CarrierLinkConfig cfg = makeCfg(p.o, q, q, 1.0, kLowRateFloor);
        const size_t K = cfg.frame.preamble_long_syms;
        PreambleSearch search(cfg.ofdm, K, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
        CarrierTx tx(cfg);
        Packets pk(0xC0DE0000u);
        ComplexBuf x(300, ComplexSample(0.f, 0.f));
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
        // The receiver's own window: the overlap plus half a preamble, advancing by half a preamble.
        const size_t pre_len = carrierPreambleSamples(cfg);
        const ComplexBuf whole(x.begin() + 300, x.end());   // from the preamble's first sample, for the periodic check
        const size_t W = search.windowOverlap() + std::max<size_t>(pre_len / 2, 1);
        x.resize(W, ComplexSample(0.f, 0.f));
        ComplexBuf noise(W, ComplexSample(0.f, 0.f));
        addNoise(x, sigma2For(cfg, 10.0), 7);
        addNoise(noise, sigma2For(cfg, 10.0), 8);
        const double real_s = static_cast<double>(W - search.windowOverlap()) / cfg.ofdm.sample_rate;
        for (int what = 0; what < 2; ++what) {
            const ComplexBuf& w = what == 0 ? x : noise;
            PreambleHit h = search.search(w.data(), w.size());   // first call builds the tables
            const auto tp = std::chrono::steady_clock::now();
            h = search.search(w.data(), w.size());
            const double one = std::chrono::duration<double>(std::chrono::steady_clock::now() - tp).count();
            const int reps = std::max(3, std::min(200, static_cast<int>(2.0 / std::max(one, 1e-4))));   // about 2 s of CPU: the timer ticks at 15 ms
            const double c0 = threadCpuSeconds();
            const auto t0 = std::chrono::steady_clock::now();
            for (int r = 0; r < reps; ++r) h = search.search(w.data(), w.size());
            const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() / reps;
            const double cpu = (threadCpuSeconds() - c0) / reps;
            const double s = cpu > 0.0 ? cpu : wall;   // CPU time of this thread, so other load on the machine does not count
            (void)wall;
            std::printf("%s K=%zu H=%zu: %s: %.2f ms a window of %zu samples advancing %.1f ms = %.1f %% of real time (found %d confirmed %d at %ld, %.2f subcarriers)\n",
                        p.name, K, search.hypotheses(), what == 0 ? "preamble" : "noise", s * 1e3, W, real_s * 1e3,
                        100.0 * s / real_s, h.found, h.confirmed, h.body_start, h.offset_sc);
        }
        {
            // The periodic check while locked: one check per preamble interval.
            const long span = static_cast<long>(carrierPreambleCheckSearch(cfg.ofdm));
            const long d0 = static_cast<long>(kCarrierShortReps * (cfg.ofdm.fft_size / 4) + cfg.ofdm.cpLength() + cfg.ofdm.cpLength() / 2);
            const size_t seg = std::min(pre_len + cfg.ofdm.symbolLength(), whole.size());
            PreambleHit h = search.check(whole.data(), seg, d0, span);
            const int reps = 5;
            const double c0 = threadCpuSeconds();
            for (int r = 0; r < reps; ++r) h = search.check(whole.data(), seg, d0, span);
            const double cpu = (threadCpuSeconds() - c0) / reps;
            const double interval_s = (static_cast<double>(carrierFrameSamples(cfg)) * static_cast<double>(cfg.preamble_every_frames) + static_cast<double>(pre_len)) / cfg.ofdm.sample_rate;
            std::printf("%s: periodic check while locked: %.2f ms once an interval of %.2f s = %.2f %% of real time\n", p.name, cpu * 1e3, interval_s, 100.0 * cpu / interval_s);
        }
    }
}

// `--searchwin`: one line per recorded window (plan, seed, offset, level): the
// search result. Run before and after a change to the search and diff the two
// outputs: the winner must not change and the statistic only within float
// rounding.
void printSearchWindows() {
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT64", smallFftParams(64, 12000, 8)},
                     {"FFT128", smallFftParams(128, 24000, 16)},
                     {"FFT256", smallFftParams(256, 48000, 32)},
                     {"SSB", ssbOfdm()} };
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const double offs[] = {0.0, 0.45, 1.5, 5.0, -9.5, 15.5};
    const double levels[] = {-4.37, 10.0, 30.0};
    for (const P& p : ps) {
        const CarrierLinkConfig cfg = makeCfg(p.o, q, q, 1.0, kLowRateFloor);
        const size_t K = cfg.frame.preamble_long_syms;
        PreambleSearch search(cfg.ofdm, K, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
        const double spacing = cfg.ofdm.sample_rate / static_cast<double>(cfg.ofdm.fft_size);
        for (uint32_t seed = 0; seed < 8; ++seed) {
            for (double off : offs) {
                for (double lvl : levels) {
                    CarrierTx tx(cfg);
                    Packets pk(0xC0DE0000u + seed);
                    ComplexBuf x(100 + 37 * seed, ComplexSample(0.f, 0.f));
                    pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
                    tx.emitFrame(x);
                    x.resize(search.windowSamples(), ComplexSample(0.f, 0.f));
                    rotateCarrier(x, off * spacing, cfg.ofdm.sample_rate);
                    addNoise(x, sigma2For(cfg, lvl), 0x5EED0000u + seed * 7919u + static_cast<uint32_t>(lvl + 10.0));
                    const PreambleHit h = search.search(x.data(), x.size());
                    std::printf("%s seed %u off %.2f lvl %.2f: found %d conf %d lobe %d start %ld off_sc %.4f a %.4f s %.4f\n",
                                p.name, seed, off, lvl, h.found, h.confirmed, h.side_lobe, h.body_start, h.offset_sc,
                                h.stat_a, h.stat_s);
                }
            }
        }
    }
}

// Per symbol of x (L samples each, starting at 0): keeps the pilot bins (mask 1),
// the data bins (mask 2), or both (3); removes the others. A diagnostic of which
// carriers of a payload the search statistics react to.
void keepBins(ComplexBuf& x, const OFDMParams& o, int mask) {
    if (mask == 3) return;
    const SubcarrierAllocation a = computeAllocation(o);
    const size_t N = o.fft_size, cp = o.cpLength(), L = o.symbolLength();
    std::vector<char> keep(N, 0);
    if (mask & 1) for (size_t b : a.pilot_indices) keep[b] = 1;
    if (mask & 2) for (size_t b : a.data_indices) keep[b] = 1;
    FFTEngine fft(N);
    ComplexBuf in(N), spec, out;
    for (size_t s = 0; s + L <= x.size(); s += L) {
        for (size_t i = 0; i < N; ++i) in[i] = x[s + cp + i];
        fft.forward(in, spec);
        for (size_t b = 0; b < N; ++b) if (!keep[b]) spec[b] = ComplexSample(0.f, 0.f);
        fft.inverse(spec, out);
        for (size_t i = 0; i < L; ++i) x[s + i] = out[(i + N - cp) % N];
    }
}

// The payload-only stream st of the payload false-alarm runs: 40 frames of
// QPSK 1/2 packets with the first frame removed, kept to the bins keepBins() says.
ComplexBuf payloadStream(const CarrierLinkConfig& cfg, uint32_t st, int mask) {
    CarrierTx tx(cfg);
    Packets pk(0xB10C0000u + st);
    ComplexBuf x;
    for (int f = 0; f < 40; ++f) { pk.topUp(tx, 2 * tx.framePayloadBytes() + 64); tx.emitFrame(x); }
    x.erase(x.begin(), x.begin() + static_cast<ptrdiff_t>(carrierPreambleSamples(cfg) + carrierFrameSamples(cfg)));
    keepBins(x, cfg.ofdm, mask);
    return x;
}

CarrierLinkConfig payloadFaConfig(const OFDMParams& o) {
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig cfg = makeCfg(o, q, q, 1.0, kLowRateFloor);
    cfg.preamble_every_frames = 100000;   // payload only: the first preamble is cut off
    return cfg;
}

// Stage-A hits and confirmations over `windows` windows of the plan's search:
// payload-only windows (as in measurePayloadFalseAlarm, the payload as sent) or,
// with `noise_only`, windows of noise alone at the same noise level.
struct FaCounts { size_t n = 0, found = 0, confirmed = 0; };

FaCounts payloadFaCounts(const OFDMParams& o, size_t windows, double level_db, double max_off_sc, bool noise_only,
                         uint32_t first_stream = 0) {
    const CarrierLinkConfig cfg = payloadFaConfig(o);
    const PreambleSearch search(cfg.ofdm, cfg.frame.preamble_long_syms, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    const double spacing = fs / static_cast<double>(cfg.ofdm.fft_size);
    const size_t W = search.windowSamples();
    const size_t per_stream = 100;
    FaCounts c;
    ComplexBuf x;
    for (uint32_t st = first_stream; c.n < windows; ++st) {
        if (!noise_only) x = payloadStream(cfg, st, 3);
        std::mt19937 rng(0xB10C1000u + st);
        for (size_t w = 0; w < per_stream && c.n < windows; ++w, ++c.n) {
            ComplexBuf win;
            if (noise_only) {
                win.assign(W, ComplexSample(0.f, 0.f));
            } else {
                const size_t start = rng() % (x.size() - W);
                const double u = (static_cast<double>(rng() % 100001u) / 100000.0 * 2.0 - 1.0) * max_off_sc;
                win.assign(x.begin() + static_cast<ptrdiff_t>(start), x.begin() + static_cast<ptrdiff_t>(start + W));
                rotateCarrier(win, u * spacing, fs);
            }
            addNoise(win, sigma2For(cfg, level_db), 0xB10C2000u + st * 1000u + static_cast<uint32_t>(w));
            const PreambleHit h = search.search(win.data(), win.size());
            if (h.found) ++c.found;
            if (h.confirmed) ++c.confirmed;
        }
    }
    return c;
}

// Payload windows that an earlier search confirmed when the pilots were the
// same comb in every symbol (30 dB, found by the payload false-alarm run):
// their comb matched the long block and the short block at a wrong offset. The
// pilots now carry a sign per pilot and symbol (pilotPolarity), and the search
// finds nothing on any of them.
void testPayloadKnownFalse() {
    std::printf("\n=== payload windows that once confirmed ===\n");
    struct W { const char* name; OFDMParams o; uint32_t st; size_t start; double u; uint32_t ns; };
    const W ws[] = {
        {"FFT 64", smallFftParams(64, 12000, 8), 109, 31494, 1.3214, 2970470894u},
        {"FFT 64", smallFftParams(64, 12000, 8), 176, 60072, 4.4374, 2970537951u},
        {"SSB", ssbOfdm(), 71, 183558, 6.5340, 2970432870u},
    };
    for (const W& w : ws) {
        const CarrierLinkConfig cfg = payloadFaConfig(w.o);
        const PreambleSearch search(cfg.ofdm, cfg.frame.preamble_long_syms, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
        const double fs = static_cast<double>(cfg.ofdm.sample_rate);
        const ComplexBuf x = payloadStream(cfg, w.st, 3);
        const size_t W3 = search.windowSamples();
        ComplexBuf win(x.begin() + static_cast<ptrdiff_t>(w.start), x.begin() + static_cast<ptrdiff_t>(w.start + W3));
        rotateCarrier(win, w.u * fs / static_cast<double>(cfg.ofdm.fft_size), fs);
        addNoise(win, sigma2For(cfg, 30.0), w.ns);
        const PreambleHit h = search.search(win.data(), win.size());
        check(!h.found && !h.confirmed, std::string(w.name) + " stream " + std::to_string(w.st) + ": nothing is found and nothing confirms (found " +
              std::to_string(h.found) + ", confirmed " + std::to_string(h.confirmed) + ")");
    }

    // Over payload-only streams (30 dB, offsets to +-12 subcarriers) stage A
    // fires about as often as on noise at the same level. Measured at 10000
    // windows, payload against noise: FFT 64 5 and 4, FFT 128 6 and 15, SSB 11
    // and 10, no confirmation. The gate runs 4000 windows (32 s for the three
    // plans; payload against noise there: FFT 64 0 and 2, FFT 128 2 and 4, SSB
    // 0 and 3) and allows twice the noise count plus 8. With the pilots as a
    // constant comb stage A fires on 3320, 190, and 1590 of the 4000 windows
    // and the FFT 64 plan confirms one, so the gate fails there.
    // The two pilots beside a carrier's center now carry a constant sign (see
    // pilotPolarities), and on the FFT 64 plan, whose eight pilots include
    // them, stage A fires more on payload than on noise: 22 of 4000 windows
    // against 2 with the bound above (old bound 2 x 2 + 8 = 12, so it failed).
    // Measured over five sets of window seeds (streams 0, 40, 80, 120, and 160
    // on, 4000 windows each): payload 22, 10, 21, 16, and 19, noise 2, 0, 3, 1,
    // and 3, none confirmed. The FFT 64 bound is the worst count, 22, plus 6:
    // 28 of 4000 (0.7 %); the other plans keep 2 x noise + 8. The count with
    // every pilot sign off was 3320, so the bound still fails on the defect.
    const struct { const char* name; OFDMParams o; } plans[] = {
        {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
        {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
        {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    for (const auto& p : plans) {
        const FaCounts pay = payloadFaCounts(p.o, 4000, 30.0, 12.0, false);
        const FaCounts noi = payloadFaCounts(p.o, 4000, 30.0, 12.0, true);
        const size_t bound = p.o.fft_size == 64 ? 28 : 2 * noi.found + 8;
        char msg[300];
        std::snprintf(msg, sizeof msg, "%s: stage A on %zu of %zu payload windows against %zu on noise (at most %zu), %zu confirmed", p.name,
                      pay.found, pay.n, noi.found, bound, pay.confirmed);
        std::printf("  %s\n", msg);
        check(pay.found <= bound && pay.confirmed == 0, msg);
    }
}

// `--payloadratio [windows] [plan 0..2, -1 for all] [first stream]`: stage-A
// hits on payload windows and on noise windows of the same level, per plan,
// with the time each takes. The first stream picks the window seeds (100
// windows a stream).
void measurePayloadRatio(size_t windows, int only = -1, uint32_t first_stream = 0) {
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    for (int i = 0; i < 3; ++i) {
        if (only >= 0 && i != only) continue;
        const P& p = ps[i];
        const auto t0 = std::chrono::steady_clock::now();
        const FaCounts pay = payloadFaCounts(p.o, windows, 30.0, 12.0, false, first_stream);
        const auto t1 = std::chrono::steady_clock::now();
        const FaCounts noi = payloadFaCounts(p.o, windows, 30.0, 12.0, true, first_stream);
        const auto t2 = std::chrono::steady_clock::now();
        std::printf("%s: streams from %u, %zu windows, payload stage A %zu confirmed %zu (%.1f s), noise stage A %zu confirmed %zu (%.1f s)\n", p.name,
                    static_cast<unsigned>(first_stream), windows,
                    pay.found, pay.confirmed, std::chrono::duration<double>(t1 - t0).count(),
                    noi.found, noi.confirmed, std::chrono::duration<double>(t2 - t1).count());
    }
}

// `--payloadfa [windows] [plan] [level_db] [max_offset_sc] [keep]`: payload-only
// windows (floor-mode plan, QPSK 1/2 frames cut at random starts of random
// streams, turned by a random offset within +-max_offset_sc subcarriers, noise at
// level_db) through PreambleSearch::search with the receiver's guard; keep 3
// (default) is the payload as sent, 1 keeps only its pilot bins, 2 only its
// data bins. Prints
// the windows, stage-A hits, side-lobe flags, confirmations, the largest
// short-block statistic of the stage-A hits against its threshold, and one
// line per confirmation (stream, window start, offset, noise seed) so the window
// can be rebuilt.
void measurePayloadFalseAlarm(size_t windows, int plan, double level_db, double max_off_sc, int mask) {
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()},
                     {"FFT 256 at 48 kHz, CP 32", smallFftParams(256, 48000, 32)} };
    const P& p = ps[plan];
    const CarrierLinkConfig cfg = payloadFaConfig(p.o);
    const size_t K = cfg.frame.preamble_long_syms;
    const PreambleSearch search(cfg.ofdm, K, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    const double spacing = fs / static_cast<double>(cfg.ofdm.fft_size);
    const size_t W = search.windowSamples();
    const size_t per_stream = 100;
    size_t n = 0, found = 0, lobe = 0, conf = 0;
    double max_s_found = 0.0, max_a_found = 0.0;
    std::vector<double> s_hits;
    for (uint32_t st = 0; n < windows; ++st) {
        const ComplexBuf x = payloadStream(cfg, st, mask);
        std::mt19937 rng(0xB10C1000u + st);
        for (size_t w = 0; w < per_stream && n < windows; ++w, ++n) {
            const size_t start = rng() % (x.size() - W);
            const double u = (static_cast<double>(rng() % 100001u) / 100000.0 * 2.0 - 1.0) * max_off_sc;
            ComplexBuf win(x.begin() + static_cast<ptrdiff_t>(start), x.begin() + static_cast<ptrdiff_t>(start + W));
            rotateCarrier(win, u * spacing, fs);
            const uint32_t ns = 0xB10C2000u + st * 1000u + static_cast<uint32_t>(w);
            addNoise(win, sigma2For(cfg, level_db), ns);
            const PreambleHit h = search.search(win.data(), win.size());
            if (h.found) { ++found; max_a_found = std::max(max_a_found, h.stat_a); if (!h.side_lobe) { max_s_found = std::max(max_s_found, h.stat_s); s_hits.push_back(h.stat_s); } }
            if (h.found && h.side_lobe) ++lobe;
            if (h.confirmed) {
                ++conf;
                std::printf("  CONFIRMED stream %u start %zu offset_applied %.4f sc noise_seed %u: body_start %ld offset_sc %.4f a %.3f s %.3f\n",
                            st, start, u, ns, h.body_start, h.offset_sc, h.stat_a, h.stat_s);
            }
        }
    }
    std::printf("%s K=%zu, payload at %.1f dB, offsets to +-%.1f sc: %zu windows, stage A %zu (thr %.2f, max %.2f), side lobe %zu, confirmed %zu (thr S %.2f, max S of unflagged hits %.2f)\n",
                p.name, K, level_db, max_off_sc, n, found, search.thresholdA(kAcquirePfaA), max_a_found, lobe, conf,
                search.thresholdS(kAcquirePfaS), max_s_found);
    if (!s_hits.empty()) {
        std::sort(s_hits.begin(), s_hits.end());
        auto pct = [&](double q) { return s_hits[std::min(s_hits.size() - 1, static_cast<size_t>(q * static_cast<double>(s_hits.size())))]; };
        std::printf("  short-block statistic of the %zu unflagged stage-A hits: median %.2f, 90 %% %.2f, 99 %% %.2f, 99.9 %% %.2f, max %.2f (a noise-only statistic exceeds x with probability about (2T+1) exp(-x): median %.2f, 99.9 %% %.2f)\n",
                    s_hits.size(), pct(0.5), pct(0.9), pct(0.99), pct(0.999), s_hits.back(),
                    std::log(static_cast<double>(2 * search.tolerance() + 1) / 0.5), std::log(static_cast<double>(2 * search.tolerance() + 1) / 0.001));
    }
}

const Section kSections[] = {
    {"payload_known_false", false, [](const Modes&) { testPayloadKnownFalse(); }},
    {"noise", false, [](const Modes&) { testNoise(); }},
    {"wide_validation", true, [](const Modes&) { testWideValidation(); }},
    {"wide_search_range", true, [](const Modes&) { testWideSearchRange(); }},
    {"wide_lock", true, [](const Modes&) { testWideLock(); }},
    {"wide_outside", true, [](const Modes&) { testWideOutside(); }},
    {"wide_drift", true, [](const Modes&) { testWideDrift(); }},
    {"drift_rate", true, [](const Modes&) { testDriftRate(); }},
    {"pcheck_small_fft", true, [](const Modes&) { testPreambleCheckSmallFft(); }},
    {"small_fft_acq", true, [](const Modes&) { testSmallFftAcquisition(); }},
    {"first_frame_pls", true, [](const Modes&) { testFirstFramePls(); }},
    {"start_sweep", true, [](const Modes&) { testStartSweep(); }},
    {"lock_latency", true, [](const Modes&) { testLockLatency(); }},
    {"window_tracking", true, [](const Modes&) { testWindowTracking(200); }},
    {"acq_grid", true, [](const Modes&) { testAcquisitionGrid(20, false); }},
    {"accept_edge", true, [](const Modes&) { testAcceptEdge(); }},
    {"check_scan_exact", true, [](const Modes&) { testCheckScanExact(); }},
    {"wide_zero_offset", true, [](const Modes&) { testWideZeroOffsetSame(); }},
    {"wide_noise", true, [](const Modes&) { testWideNoise(); }},
    {"false_lock_gate", false, [](const Modes&) { testFalseLockGate(6); }},
};

} // namespace
} // namespace cltest

using namespace cltest;

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--searchwin") { printSearchWindows(); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--payloadratio") { measurePayloadRatio(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 10000u, argc > 3 ? std::atoi(argv[3]) : -1, argc > 4 ? static_cast<uint32_t>(std::atoi(argv[4])) : 0u); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--grid") { testAcquisitionGrid(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 200u, true, argc > 3 ? std::atoi(argv[3]) : -1, argc > 4 ? std::atof(argv[4]) : 0.0, argc > 5 && std::string(argv[5]) == "beyond"); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 2 && std::string(argv[1]) == "--provlock") { measureProvisionalCost(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 40u, argc > 3 ? std::atoi(argv[3]) : -1, argc > 4 ? std::atof(argv[4]) : 24.0, argc > 5 ? std::atof(argv[5]) : 10.0); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--payloadfa") { measurePayloadFalseAlarm(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 10000u, argc > 3 ? std::atoi(argv[3]) : 2, argc > 4 ? std::atof(argv[4]) : 30.0, argc > 5 ? std::atof(argv[5]) : 12.0, argc > 6 ? std::atoi(argv[6]) : 3); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--falsegate") { testFalseLockGate(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 20u); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 2 && std::string(argv[1]) == "--falselock") { measureFalseLock(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 20u); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--lockrate") { measureLockRate(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 200u); return 0; }
        if (argc == 2 && std::string(argv[1]) == "--searchcpu") { measureSearchCpu(); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--track") { testWindowTracking(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 200u); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 2 && std::string(argv[1]) == "--acceptedge") { testAcceptEdge(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 7 && std::string(argv[1]) == "--startsweep") {
            // --startsweep <plan> <seed> <Es/N0 dB> <first pad> <count> [step]: one line a lead-in length.
            const OFDMParams plans[3] = { smallFftParams(64, 12000, 8), smallFftParams(128, 24000, 16), ssbOfdm() };
            const int pi = std::atoi(argv[2]);
            if (pi < 0 || pi > 2) { std::printf("plan must be 0, 1 or 2\n"); return 2; }
            const uint32_t seed = static_cast<uint32_t>(std::atoi(argv[3]));
            const double esn0 = std::atof(argv[4]);
            const long first = std::atol(argv[5]);
            const long count = std::atol(argv[6]);
            const long step = argc > 7 ? std::atol(argv[7]) : 1;
            for (long k = 0; k < count; ++k) {
                const long pad = first + k * step;
                const BurstResult r = runSmallFftBurst(plans[pi], kLowRateFloor, esn0, seed, 3, pad);
                std::printf("pad %ld: %s acq %llu dropped %llu cut %llu\n", pad, (r.acq == 1 && r.unconfirmed == 0 && r.frames == r.sent_frames) ? "found" : "MISSED",
                            static_cast<unsigned long long>(r.acq), static_cast<unsigned long long>(r.unconfirmed), static_cast<unsigned long long>(r.frames));
            }
            return 0;
        }
        if (argc >= 4 && std::string(argv[1]) == "--burst") {
            // --burst <plan 0 FFT 64, 1 FFT 128, 2 SSB> <first burst> [count [Es/N0 dB [frames]]]: the 14r burst, one number a line.
            const OFDMParams plans[3] = { smallFftParams(64, 12000, 8), smallFftParams(128, 24000, 16), ssbOfdm() };
            const int pi = std::atoi(argv[2]);
            if (pi < 0 || pi > 2) { std::printf("plan must be 0, 1 or 2\n"); return 2; }
            const uint32_t first = static_cast<uint32_t>(std::atoi(argv[3]));
            const uint32_t count = argc > 4 ? static_cast<uint32_t>(std::atoi(argv[4])) : 1u;
            const double esn0 = argc > 5 ? std::atof(argv[5]) : kLoss1.lowrate_bpsk_14;
            const size_t frames = argc > 6 ? static_cast<size_t>(std::atoi(argv[6])) : 5u;
            for (uint32_t s = first; s < first + count; ++s) {
                const BurstResult r = runSmallFftBurst(plans[pi], kLowRateFloor, esn0, s, frames);
                std::printf("burst %u at %.2f dB: %llu acquisitions, %llu locks lost, %llu provisional locks dropped, %llu of %zu frames cut, %llu frames without a PLS, %llu stall drops, %llu estimator resets, %llu look-back relocks\n",
                            static_cast<unsigned>(s), esn0, static_cast<unsigned long long>(r.acq), static_cast<unsigned long long>(r.lost),
                            static_cast<unsigned long long>(r.unconfirmed), static_cast<unsigned long long>(r.frames), r.sent_frames,
                            static_cast<unsigned long long>(r.pls_failed), static_cast<unsigned long long>(r.stall),
                            static_cast<unsigned long long>(r.resets), static_cast<unsigned long long>(r.lookback));
            }
            return 0;
        }
        if (argc == 2 && std::string(argv[1]) == "--smallfft") { testPreambleCheckSmallFft(); testSmallFftAcquisition(); testFirstFramePls(); testStartSweep(); testLockLatency(); testCheckScanExact(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 2 && std::string(argv[1]) == "--fastsearch") { testCheckScanExact(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 2 && std::string(argv[1]) == "--pchecktime") { measurePreambleCheckTime(); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--pcheck") { measurePreambleCheck(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 400); return 0; }
        if (argc >= 2 && std::string(argv[1]) == "--driftzero") {
            measureDriftZero(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 40,
                             argc > 3 ? static_cast<uint32_t>(std::atoi(argv[3])) : 6u);
            return 0;
        }
        if (argc >= 2 && std::string(argv[1]) == "--driftrate") {
            measureDriftRate(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 30,
                             argc > 3 ? static_cast<uint32_t>(std::atoi(argv[3])) : 3u);
            return 0;
        }
        if (argc == 3 && std::string(argv[1]) == "--widemeasure") { measureWide(std::atoi(argv[2])); return 0; }
        if (argc == 2 && std::string(argv[1]) == "--payloadknown") { testPayloadKnownFalse(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        return runProgram(argc, argv, "carrier_link_acquire_test", "|--searchwin|--payloadratio|--grid|--provlock|--payloadfa|--falsegate|--falselock|--lockrate|--searchcpu|--track|--acceptedge|--startsweep|--burst|--smallfft|--fastsearch|--pchecktime|--pcheck|--driftzero|--driftrate|--widemeasure|--payloadknown",
                          kSections, sizeof kSections / sizeof kSections[0]);
    } catch (const std::exception& e) {
        std::printf("EXCEPTION: %s\n", e.what());
        return 2;
    }
}
