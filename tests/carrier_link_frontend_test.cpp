/**
 * @file carrier_link_frontend_test.cpp
 * @brief One program of the carrier link tests; the numbered list of what is
 *        checked is in carrier_link_test_common.hpp.
 */
#include "carrier_link_test_common.hpp"

namespace cltest {
namespace {

// 14y: far-end diagnosis. The transmitter of one plan, the receiver of another.
// `far` differs from `near` in the number of long preamble symbols (K), in the
// frame length (so the plan check), or in the PLS copy count. The burst is 8
// frames with a preamble every 2 frames; the receiver must report what the far
// end sends (CarrierRxStats::far_long_syms, far_plan_check, far_pls_copies)
// within the first 3 preamble periods, and a matching far end, noise alone,
// and payload alone must report nothing.
struct FarCase { const char* name; int dk; int dsym; int copies_far; };

CarrierLinkConfig farConfig(const OFDMParams& o, size_t K, int dsym, int copies) {
    const uint8_t m48 = kLinkModeLowRateFrom;
    CarrierLinkConfig c = makeCfg(o, m48, m48, 0.0, kLowRateFloor);
    c.preamble_every_frames = 2;
    c.frame.preamble_long_syms = static_cast<uint8_t>(K);
    c.frame.symbols_per_frame = static_cast<size_t>(static_cast<int>(c.frame.symbols_per_frame) + dsym);
    if (copies > 0) c.frame.pls_copies = static_cast<uint8_t>(copies);
    const std::string why = validateCarrierLinkConfig(c);
    if (!why.empty()) { std::printf("far config refused: %s\n", why.c_str()); std::exit(2); }
    return c;
}

struct FarRun {
    bool long_seen = false, plan_seen = false;   // reported within the limit
    size_t long_at = 0, plan_at = 0, limit = 0;
    int far_long = 0, far_plan = -1, far_copies = 0;
    uint64_t long_events = 0, plan_events = 0, acq = 0;
};

FarRun runFarEnd(const CarrierLinkConfig& tx_cfg, const CarrierLinkConfig& rx_cfg, double esn0_db, uint32_t seed) {
    FarRun r;
    CarrierTx tx(tx_cfg);
    Packets pk(0xFA700000u + seed);
    ComplexBuf x;
    const size_t pad = 37 + (seed * 2654435761u) % (3 * tx_cfg.ofdm.symbolLength());
    x.assign(pad, ComplexSample(0.f, 0.f));
    for (size_t f = 0; f < 8; ++f) {
        pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
        tx.emitFrame(x);
    }
    addNoise(x, sigma2For(tx_cfg, esn0_db), 0xFA800000u + seed);
    r.limit = pad + 3 * (carrierPreambleSamples(tx_cfg) + 2 * carrierFrameSamples(tx_cfg));
    CarrierRx rx(rx_cfg);
    size_t fed = 0;
    for (size_t i = 0; i < x.size(); i += 2048) {
        const size_t n = std::min<size_t>(2048, x.size() - i);
        rx.process(x.data() + i, n);
        fed = i + n;
        const CarrierRxStats& s = rx.stats();
        if (!r.long_seen && s.far_long_events > 0) { r.long_seen = fed <= r.limit; r.long_at = fed; r.far_long = s.far_long_syms; }
        if (!r.plan_seen && s.far_plan_events > 0) { r.plan_seen = fed <= r.limit; r.plan_at = fed; r.far_plan = s.far_plan_check; r.far_copies = s.far_pls_copies; }
    }
    const CarrierRxStats& s = rx.stats();
    r.long_events = s.far_long_events; r.plan_events = s.far_plan_events; r.acq = s.acquisitions;
    if (!r.long_seen) r.far_long = s.far_long_syms;
    if (!r.plan_seen) { r.far_plan = s.far_plan_check; r.far_copies = s.far_pls_copies; }
    return r;
}

// `only`: -1 all of it, 0 to 2 one plan, 3 the two looks across a reset().
void testFarEnd(size_t seeds, int only = -1) {
    std::printf("=== 14y: far-end diagnosis (%zu seeds a cell) ===\n", seeds);
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    for (int pi = 0; pi < 3; ++pi) {
        if (only >= 0 && only != pi) continue;
        const P& p = ps[pi];
        const CarrierLinkConfig base = farConfig(p.o, makeCfg(p.o, kLinkModeLowRateFrom, kLinkModeLowRateFrom, 0.0, kLowRateFloor).frame.preamble_long_syms, 0, 0);
        const size_t K0 = base.frame.preamble_long_syms;
        // At mode 48's loss point a real body reads about 13 on FFT 64 (mean of
        // 5 bodies, spread 3, lowest 3) against about 1 on noise or payload, so a
        // body count that tests each body alone calls a matching far end another
        // K (216 reports over 200 acquisitions on FFT 64, 68 on SSB before the
        // count was decided jointly over the run). The floor cells below gate
        // the matching pair on every plan; `--farfloor` measures the rest.
        for (double esn0 : {kLoss1.lowrate_bpsk_14, 10.0, 30.0}) {
            if (esn0 < 0.0) {
                // 60 bursts each, one acquisition a burst: none may report.
                uint64_t events = 0, acq = 0;
                size_t locked = 0;
                const size_t floor_seeds = std::max<size_t>(seeds, 60);
                for (size_t s = 0; s < floor_seeds; ++s) {
                    const FarRun r = runFarEnd(base, base, esn0, static_cast<uint32_t>(s + 1));
                    events += r.long_events + r.plan_events; acq += r.acq;
                    if (r.acq >= 1) ++locked;
                }
                char msg[300];
                std::snprintf(msg, sizeof msg, "%s, matching far end (K %zu), %.2f dB: %llu far-end reports over %llu acquisitions in %zu bursts (need none), %zu bursts locked",
                              p.name, K0, esn0, static_cast<unsigned long long>(events), static_cast<unsigned long long>(acq), floor_seeds, locked);
                std::printf("  %s\n", msg);
                check(events == 0 && locked * 10 >= floor_seeds * 9, msg);
                // A K mismatch at the floor: reported within 3 periods in at
                // least 80 % of the bursts (`--farfloor 200` measured FFT 64
                // 196 and 178 of 200, FFT 128 200 and 200, SSB 199 and 198;
                // 3 and 8 of 200 on FFT 64 with the per-body count), and
                // another count in at most 10 % (measured 3 and 7, 0, 1 and 1).
                struct FCell { const char* what; size_t far_k, near_k; };
                const FCell fcells[] = { {"far end K+2, this end K", K0 + 2, K0}, {"far end K, this end K+2", K0, K0 + 2} };
                for (const FCell& c : fcells) {
                    const CarrierLinkConfig tx_cfg = farConfig(p.o, c.far_k, 0, 0), rx_cfg = farConfig(p.o, c.near_k, 0, 0);
                    size_t ok = 0, wrong = 0;
                    for (size_t s = 0; s < floor_seeds; ++s) {
                        const FarRun r = runFarEnd(tx_cfg, rx_cfg, esn0, static_cast<uint32_t>(s + 1));
                        if (r.long_seen && r.far_long == static_cast<int>(c.far_k)) ++ok;
                        if (r.long_events > 0 && r.far_long != static_cast<int>(c.far_k)) ++wrong;
                    }
                    char fmsg[300];
                    std::snprintf(fmsg, sizeof fmsg, "%s, %s (K %zu), %.2f dB: %zu of %zu bursts reported K = %zu within 3 preamble periods, %zu reported another count",
                                  p.name, c.what, c.far_k, esn0, ok, floor_seeds, c.far_k, wrong);
                    std::printf("  %s\n", fmsg);
                    check(ok * 10 >= floor_seeds * 8 && wrong * 10 <= floor_seeds, fmsg);
                }
                continue;
            }
            const size_t n_seeds = seeds;
            struct Cell { const char* what; size_t far_k, near_k; };
            const Cell cells[] = { {"far end K+2, this end K", K0 + 2, K0}, {"far end K, this end K+2", K0, K0 + 2} };
            for (const Cell& c : cells) {
                const CarrierLinkConfig tx_cfg = farConfig(p.o, c.far_k, 0, 0), rx_cfg = farConfig(p.o, c.near_k, 0, 0);
                size_t ok = 0, wrong = 0;
                for (size_t s = 0; s < seeds; ++s) {
                    const FarRun r = runFarEnd(tx_cfg, rx_cfg, esn0, static_cast<uint32_t>(s + 1));
                    if (r.long_seen && r.far_long == static_cast<int>(c.far_k)) ++ok;
                    if (r.long_events > 0 && r.far_long != static_cast<int>(c.far_k)) ++wrong;
                }
                char msg[300];
                std::snprintf(msg, sizeof msg, "%s, %s (K %zu), %.0f dB: %zu of %zu bursts reported K = %zu within 3 preamble periods, %zu reported another count",
                              p.name, c.what, c.far_k, esn0, ok, seeds, c.far_k, wrong);
                std::printf("  %s\n", msg);
                check(ok * 10 >= seeds * 9 && wrong == 0, msg);
            }
            // Another frame length, and another PLS copy count: the plan check.
            struct PCell { const char* what; int dsym; int copies; };
            const PCell pcells[] = { {"far end 3 symbols longer frame", 3, 0}, {"far end 2 PLS copies", 0, 2} };
            for (const PCell& c : pcells) {
                if (c.copies > 0 && c.copies == base.frame.pls_copies) continue;
                const CarrierLinkConfig tx_cfg = farConfig(p.o, K0, c.dsym, c.copies), rx_cfg = farConfig(p.o, K0, 0, 0);
                const int want = static_cast<int>(linkPlanCheck(tx_cfg.frame));
                if (want == static_cast<int>(linkPlanCheck(rx_cfg.frame))) { std::printf("  note: %s has the same plan check\n", c.what); continue; }
                size_t ok = 0, wrong = 0, long_wrong = 0;
                for (size_t s = 0; s < seeds; ++s) {
                    const FarRun r = runFarEnd(tx_cfg, rx_cfg, esn0, static_cast<uint32_t>(s + 1));
                    if (r.plan_seen && r.far_plan == want) ++ok;
                    if (r.plan_events > 0 && r.far_plan != want) ++wrong;
                    long_wrong += r.long_events;
                }
                char msg[300];
                std::snprintf(msg, sizeof msg, "%s, %s, %.0f dB: %zu of %zu bursts reported plan check %d within 3 preamble periods, %zu another one, %zu body counts",
                              p.name, c.what, esn0, ok, seeds, want, wrong, long_wrong);
                std::printf("  %s\n", msg);
                check(ok * 10 >= seeds * 9 && wrong == 0 && long_wrong == 0, msg);
            }
            // A matching far end reports nothing, and decodes.
            {
                size_t quiet = 0, locked = 0;
                for (size_t s = 0; s < n_seeds; ++s) {
                    const FarRun r = runFarEnd(base, base, esn0, static_cast<uint32_t>(s + 1));
                    if (r.long_events == 0 && r.plan_events == 0 && r.far_long == 0 && r.far_plan == -1) ++quiet;
                    if (r.acq == 1) ++locked;
                }
                char msg[300];
                std::snprintf(msg, sizeof msg, "%s, matching far end (K %zu), %.2f dB: %zu of %zu bursts reported nothing, %zu locked once",
                              p.name, K0, esn0, quiet, n_seeds, locked);
                std::printf("  %s\n", msg);
                check(quiet == n_seeds && locked == n_seeds, msg);
            }
        }
        // Noise alone and payload alone (30 dB, turned by up to 12 subcarriers), whole receiver.
        {
            const double fs = static_cast<double>(base.ofdm.sample_rate);
            const double spacing = fs / static_cast<double>(base.ofdm.fft_size);
            const size_t advance = std::max<size_t>(carrierPreambleSamples(base) / 2, 1);
            struct Src { const char* name; bool payload; double esn0; };
            const Src srcs[] = { {"noise alone", false, 0.0}, {"payload alone at 30 dB", true, 30.0} };
            for (const Src& s : srcs) {
                uint64_t events = 0;
                size_t windows = 0;
                for (size_t t = 0; t < 2; ++t) {
                    CarrierTx tx(base);
                    Packets pk(0xFA900000u + static_cast<uint32_t>(t));
                    ComplexBuf x;
                    for (int f = 0; f < 61; ++f) { pk.topUp(tx, 2 * tx.framePayloadBytes() + 64); tx.emitFrame(x); }
                    x.erase(x.begin(), x.begin() + static_cast<ptrdiff_t>(carrierPreambleSamples(base) + carrierFrameSamples(base)));
                    if (!s.payload) std::fill(x.begin(), x.end(), ComplexSample(0.f, 0.f));
                    else rotateCarrier(x, (static_cast<double>(t) - 0.5) * 20.0 * spacing, fs);
                    addNoise(x, sigma2For(base, s.payload ? s.esn0 : 0.0), 0xFAA00000u + static_cast<uint32_t>(t));
                    CarrierRx rx(base);
                    for (size_t i = 0; i < x.size(); i += 2048) rx.process(x.data() + i, std::min<size_t>(2048, x.size() - i));
                    events += rx.stats().far_long_events + rx.stats().far_plan_events;
                    windows += x.size() / advance;
                }
                char msg[300];
                std::snprintf(msg, sizeof msg, "%s, %s: %llu reports over about %zu search windows (need none, at least 200 windows)",
                              p.name, s.name, static_cast<unsigned long long>(events), windows);
                std::printf("  %s\n", msg);
                check(events == 0 && windows >= 200, msg);
            }
        }
    }
    // A look at another body count waits for the next look to agree. After
    // reset() the receiver is as new, so a look before it must not pair with
    // one after it. One burst of a single frame holds one preamble.
    if (only < 0 || only == 3) {
        const OFDMParams o = smallFftParams(64, 12000, 8);
        const size_t K0 = farConfig(o, makeCfg(o, kLinkModeLowRateFrom, kLinkModeLowRateFrom, 0.0, kLowRateFloor).frame.preamble_long_syms, 0, 0).frame.preamble_long_syms;
        const CarrierLinkConfig tx_cfg = farConfig(o, K0 + 2, 0, 0), rx_cfg = farConfig(o, K0, 0, 0);
        auto burst = [&](uint32_t seed) {
            CarrierTx tx(tx_cfg);
            Packets pk(0xFB100000u + seed);
            ComplexBuf x(61 + seed * 7, ComplexSample(0.f, 0.f));
            pk.topUp(tx, 2 * tx.framePayloadBytes() + 64);
            tx.emitFrame(x);
            addNoise(x, sigma2For(tx_cfg, 30.0), 0xFB200000u + seed);
            x.insert(x.end(), 4 * carrierFrameSamples(tx_cfg), ComplexSample(0.f, 0.f));
            return x;
        };
        auto feed = [](CarrierRx& rx, const ComplexBuf& x) {
            for (size_t i = 0; i < x.size(); i += 2048) rx.process(x.data() + i, std::min<size_t>(2048, x.size() - i));
        };
        CarrierRx rx(rx_cfg);
        feed(rx, burst(1));
        const uint64_t after_one = rx.stats().far_long_events;
        feed(rx, burst(2));
        const uint64_t paired = rx.stats().far_long_events;
        char msg[300];
        std::snprintf(msg, sizeof msg, "far end K+2: one look reports nothing (%llu), a second look at the same length without a reset reports (%llu, need at least 1)",
                      static_cast<unsigned long long>(after_one), static_cast<unsigned long long>(paired));
        std::printf("  %s\n", msg);
        check(after_one == 0 && paired >= 1, msg);

        CarrierRx rr(rx_cfg);
        feed(rr, burst(1));
        rr.reset();
        feed(rr, burst(2));
        const uint64_t across = rr.stats().far_long_events;
        std::snprintf(msg, sizeof msg, "far end K+2: a look, reset(), one more look: %llu reports (need none)", static_cast<unsigned long long>(across));
        std::printf("  %s\n", msg);
        check(across == 0, msg);
    }
}

// `--farfloor [seeds]`: far-end body counts at the floor, a matching pair and the
// two K mismatches at -4.37, 10, and 30 dB, one line a cell.
void measureFarFloor(size_t seeds, int only_plan = -1) {
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz, CP 8", smallFftParams(64, 12000, 8)},
                     {"FFT 128 at 24 kHz, CP 16", smallFftParams(128, 24000, 16)},
                     {"SSB FFT 256 at 8 kHz", ssbOfdm()} };
    int plan_i = -1;
    for (const P& p : ps) {
        if (only_plan >= 0 && ++plan_i != only_plan) continue;
        const CarrierLinkConfig base = farConfig(p.o, makeCfg(p.o, kLinkModeLowRateFrom, kLinkModeLowRateFrom, 0.0, kLowRateFloor).frame.preamble_long_syms, 0, 0);
        const size_t K0 = base.frame.preamble_long_syms;
        for (double esn0 : {kLoss1.lowrate_bpsk_14, 10.0, 30.0}) {
            uint64_t events = 0, acq = 0;
            size_t quiet = 0;
            for (size_t s = 0; s < seeds; ++s) {
                const FarRun r = runFarEnd(base, base, esn0, static_cast<uint32_t>(s + 1));
                events += r.long_events; acq += r.acq;
                if (r.long_events == 0) ++quiet;
            }
            std::printf("%-26s %6.2f dB matching K %zu: far_long_events %llu over %llu acquisitions, %zu of %zu bursts quiet\n",
                        p.name, esn0, K0, static_cast<unsigned long long>(events), static_cast<unsigned long long>(acq), quiet, seeds);
            const size_t far_ks[2] = { K0 + 2, K0 };
            const size_t near_ks[2] = { K0, K0 + 2 };
            for (int c = 0; c < 2; ++c) {
                size_t ok = 0, wrong = 0;
                for (size_t s = 0; s < seeds; ++s) {
                    const FarRun r = runFarEnd(farConfig(p.o, far_ks[c], 0, 0), farConfig(p.o, near_ks[c], 0, 0), esn0, static_cast<uint32_t>(s + 1));
                    if (r.long_seen && r.far_long == static_cast<int>(far_ks[c])) ++ok;
                    if (r.long_events > 0 && r.far_long != static_cast<int>(far_ks[c])) ++wrong;
                }
                std::printf("%-26s %6.2f dB far K %zu, this end K %zu: reported K within 3 periods %zu of %zu, another count %zu\n",
                            p.name, esn0, far_ks[c], near_ks[c], ok, seeds, wrong);
            }
        }
    }
}

// A-06: the receiver's own correction follows drift without limit unless it is
// bounded. Past the limit (the acquisition range plus a spacing, or 16 spacings without one)
// the lock is dropped as DriftLimit and counted; the ramps of 14d, which reach
// 372.5 Hz of correction at range 0 (11.9 spacings) and 222.9 Hz with the range
// (312.5 Hz), stay under it. 6 Hz/s is about the fastest the retune can follow
// (0.15 subcarrier, 4.7 Hz, per 0.68 s preamble interval is 6.9 Hz/s).
void testDriftLimit() {
    std::printf("=== 14n: drift past the limit drops the lock ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    struct Case { const char* name; double range_hz; double limit_hz; };
    const Case cases[] = {
        {"range 0", 0.0, kCarrierDriftLimitSubcarriers * kSsbSpacingHz},
        {"range 312.5 Hz", kSsbRangeHz, kSsbRangeHz + kSsbSpacingHz},
    };
    uint32_t seed = 1700;
    for (const Case& c : cases) {
        const CarrierLinkConfig cfg = ssbConfig(c.range_hz);
        {
            CarrierRx rx(cfg);
            check(std::fabs(rx.driftLimitHz() - c.limit_hz) < 1e-9, std::string(c.name) + ": driftLimitHz() is " + std::to_string(c.limit_hz) + " Hz");
        }
        const WideTrial t = wideTrial(cfg, 5.0, 0.3, esn0, seed++, 200, 5.0);
        // The time the lock ended: the frames cut while locked, each frame_s.
        char msg[300];
        std::snprintf(msg, sizeof msg,
                      "%s, 5 Hz/s over 200 frames (limit %.1f Hz): %zu acquisitions, %zu lost, %zu at the drift limit, last loss %d, %zu frames locked (%.0f s), %zu corrupt",
                      c.name, c.limit_hz, t.acq, t.lost, t.drift_limit, t.loss, t.frames, static_cast<double>(t.frames) * t.frame_s, t.corrupt);
        std::printf("  %s\n", msg);
        std::printf("    preambles refused for a carrier past the limit: %zu; frames cut after the first failed one: %zu\n",
                    t.offset_refused, t.cut_after_fail);
        if (c.range_hz == 0.0) {
            // The limit is reached once.
            check(t.drift_limit == 1 && t.corrupt == 0, msg);
            // Past the limit nothing is locked on any more: the receiver
            // measures the carrier on the short block and refuses a preamble
            // whose offset is beyond driftLimitHz() (the long symbols are
            // Zadoff-Chu, so a whole-subcarrier offset reads as a shift in
            // time and the block is found at a wrong place, statistic 29 to 48
            // against 92 to 120 for the carrier, with no failure the fractional
            // estimate can see). Measured, old / new: locks after the first
            // 12 / 0, frames cut after the first failed frame 78 / 0, frames
            // cut in all 199 / 120, preambles refused 0 / 80.
            check(t.acq == 1 && t.lost == 1, std::string(c.name) + ": one lock on the carrier and none after the limit (acquisitions " + std::to_string(t.acq) + ", lost " + std::to_string(t.lost) + ")");
            check(t.cut_after_fail == 0, std::string(c.name) + ": no frame is cut after the first failed one (" + std::to_string(t.cut_after_fail) + ")");
            check(t.offset_refused > 0, std::string(c.name) + ": the preambles past the limit were refused (" + std::to_string(t.offset_refused) + ")");
            // The ramp from 5 Hz at 5 Hz/s reaches the limit after (limit - 5) / 5 s,
            // a frame with its share of the periodic preamble being this many
            // samples on air; the lock must have lasted until near then.
            const double per_frame = static_cast<double>(carrierFrameSamples(cfg)) +
                                     static_cast<double>(carrierPreambleSamples(cfg)) / static_cast<double>(cfg.preamble_every_frames);
            const double reach_frames = (c.limit_hz - 5.0) / 5.0 * 8000.0 / per_frame;
            // Frames decoded before the first failed one, and the frames cut
            // after it counted apart: the lock on the carrier lasts until the
            // correction nears the limit (measured 120 decoded before the first
            // failed frame, reach 118), and nothing is cut after that because
            // the preambles past the limit are refused (above). The window
            // is unchanged.
            const double good_frames = t.first_fail_s > 0.0 ? t.first_fail_s / t.frame_s - 1.0 : static_cast<double>(t.frames);
            std::printf("    frames decoded before the first failed one: %.0f (reach %.0f); after it %zu more were cut, %zu of them decoded in full; window moved back %zu times\n",
                        good_frames, reach_frames, t.cut_after_fail, t.good_after_fail, t.realigned);
            check(good_frames > 0.8 * reach_frames && good_frames < 1.2 * reach_frames,
                  std::string(c.name) + ": the lock lasted until the correction neared the limit");
            // Every frame that decodes in full, before the first failed one or
            // after it, is inside the same bounds: past the limit nothing decodes.
            const double good_all = good_frames + static_cast<double>(t.good_after_fail);
            check(good_all > 0.8 * reach_frames && good_all < 1.2 * reach_frames,
                  std::string(c.name) + ": the frames that decoded in full are those of the lock before the limit");
        } else {
            // With a range the receiver may lock again at the edge of it and be
            // dropped again at the next step: each drop is counted.
            check(t.drift_limit >= 1 && t.corrupt == 0, msg);
            // Measured, old / new: acquisitions 39 / 1, locks lost 38 / 1 (22 at
            // the limit / 1), frames cut after the first failed frame 61 / 0,
            // frames cut in all 199 / 83, preambles refused 0 / 117.
            check(t.acq == 1 && t.lost == 1 && t.cut_after_fail == 0,
                  std::string(c.name) + ": one lock, dropped once at the limit, no frame cut after the first failed one (acquisitions " +
                  std::to_string(t.acq) + ", lost " + std::to_string(t.lost) + ", cut after " + std::to_string(t.cut_after_fail) + ")");
            check(t.offset_refused > 0, std::string(c.name) + ": the preambles past the limit were refused (" + std::to_string(t.offset_refused) + ")");
        }
    }
}

// A front end that reports a retune after every block, under a ramp the receiver
// has to follow by itself (range 0, no handover by an engine). Before the
// receiver composed a drift retune with later front-end retunes, every drift
// retune at a periodic preamble that had a front-end retune buffered after it
// was dropped and still counted: measured on this plan, 5 Hz/s, 25 frames, 30 dB:
// 5/25 codewords ok, 11 acquisitions, 10 locks lost, the coarse offset stuck at
// 0.00 Hz while drift_retunes climbed to 12.
void testDriftWithFrontEnd() {
    std::printf("=== 14i: a ramp with a front end that reports retunes ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    for (double range : {0.0, kSsbRangeHz}) {
        const CarrierLinkConfig cfg = ssbConfig(range);
        const WideTrial plain = wideTrial(cfg, 5.0, 0.3, esn0, 1500, 25, 5.0, false);
        const WideTrial fe    = wideTrial(cfg, 5.0, 0.3, esn0, 1500, 25, 5.0, true);
        char msg[300];
        std::snprintf(msg, sizeof msg,
                      "range %.0f Hz, 5 Hz/s, front end reports a retune after every block: %zu/%zu codewords ok, %zu acquisitions, %zu lost, %zu drift retunes (%zu without the reports), coarse offset %.1f Hz",
                      range, fe.cw_ok, fe.cw, fe.acq, fe.lost, fe.drift_retunes, plain.drift_retunes, fe.wide_hz);
        std::printf("  %s\n", msg);
        check(fe.ok_stream && fe.acq == 1 && fe.lost == 0 && fe.cw > 0 && fe.cw_ok == fe.cw, msg);
        // The retunes counted are the ones that took effect: the correction
        // follows the ramp (5 Hz/s over 17 s is 85 Hz) as it does without the reports.
        check(std::fabs(fe.wide_hz - plain.wide_hz) < 3.0 && fe.drift_retunes > 0,
              "the correction follows the ramp as it does without the reports (" + std::to_string(fe.wide_hz) +
              " against " + std::to_string(plain.wide_hz) + " Hz)");
    }
}

// A front end ahead of the receiver takes over the receiver's own offset
// correction: the test retunes the input itself, from a stated sample, by the
// receiver's coarse offset, and tells the receiver. `mode` is when the call is
// made relative to the first changed sample: 0 before it is pushed, 1 exactly
// at it, 2 after 600 more samples have been pushed.
void testFrontEndRetuned() {
    std::printf("=== 14h: the front end takes over the offset (frontEndRetuned) ===\n");
    const double esn0 = kLoss1.qpsk_half + 3.0;
    const CarrierLinkConfig cfg = ssbConfig(kSsbRangeHz);
    const double off = 3.5 * kSsbSpacingHz;
    const double fs = 8000.0;
    for (int mode = 0; mode < 3; ++mode) {
        CarrierTx tx(cfg);
        Packets pk(0x71DE0A00u + static_cast<uint32_t>(mode));
        const Sig s = transmit(tx, pk, 40);
        ComplexBuf x = fracDelay(s.x, 0.35);
        rotateCarrier(x, off, fs);
        addNoise(x, sigma2For(cfg, esn0), 0x5EED0A00u + static_cast<uint32_t>(mode));
        CarrierRx rx(cfg);
        const size_t chunk = 800;
        const size_t lock_chunks = 160;           // 16 s: locked long before
        size_t pos = 0;
        for (size_t c = 0; c < lock_chunks; ++c, pos += chunk) rx.process(x.data() + pos, chunk);
        const bool locked = rx.state() == CarrierRxState::Locked;
        const double coarse_before = rx.coarseOffsetHz();
        const double total_before = rx.cfoHz();
        // The first changed sample: 1200 samples ahead of what has been pushed, or the pushed position, or 600 samples back.
        const uint64_t at = pos + (mode == 0 ? 1200 : 0);
        const double delta = coarse_before;
        // The test's own front end: the stream from `at` on is shifted by -delta, phase continuous at `at`.
        for (size_t n = static_cast<size_t>(at); n < x.size(); ++n) {
            const double a = std::fmod(-2.0 * kPi * delta * static_cast<double>(n - at) / fs, 2.0 * kPi);
            x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
        if (mode != 2) rx.frontEndRetuned(delta, at);
        const size_t more = (mode == 2) ? 600 : 0;
        if (more) {
            rx.process(x.data() + pos, more);
            pos += more;
            rx.frontEndRetuned(delta, at);       // 600 samples in the past
        }
        for (; pos < x.size(); pos += chunk) rx.process(x.data() + pos, std::min(chunk, x.size() - pos));
        const RxOut o = finish(rx, pk.sent);
        char msg[300];
        std::snprintf(msg, sizeof msg,
                      "call %s: locked %d, coarse %.2f Hz before, %.2f after; cfoHz %.2f before, %.2f after (signal at %.2f); %zu/%zu codewords ok, %zu acquisitions, %zu lost, %zu corrupt",
                      mode == 0 ? "before the first changed sample" : mode == 1 ? "at the first changed sample" : "600 samples after it",
                      (int)locked, coarse_before, rx.coarseOffsetHz(), total_before, static_cast<double>(o.cfo_hz), off,
                      (size_t)o.st.codewords_ok, (size_t)o.st.codewords, (size_t)o.st.acquisitions, (size_t)o.st.locks_lost, o.d.corrupt);
        std::printf("  %s\n", msg);
        check(locked && std::fabs(coarse_before - off) < 3.0, "front end retune, mode " + std::to_string(mode) + ": locked with the coarse offset at the signal's");
        check(o.st.codewords_ok == o.st.codewords && o.st.acquisitions == 1 && o.st.locks_lost == 0 && o.d.corrupt == 0, msg);
        check(std::fabs(rx.coarseOffsetHz()) < 3.0, "front end retune, mode " + std::to_string(mode) + ": coarse offset reads 0 after the handover");
        check(std::fabs(static_cast<double>(o.cfo_hz) - off) < 3.0, "front end retune, mode " + std::to_string(mode) + ": cfoHz still reports the signal's total offset");
    }
    // Refusals.
    {
        CarrierRx rx(ssbConfig(kSsbRangeHz));
        bool threw = false;
        try { rx.frontEndRetuned(std::nan(""), 0); } catch (const std::invalid_argument&) { threw = true; }
        check(threw, "frontEndRetuned refuses a NaN shift");
        CarrierLinkConfig c = ssbConfig(0.0);
        c.afc = true;
        CarrierRx ra(c);
        threw = false;
        try { ra.frontEndRetuned(10.0, 0); } catch (const std::invalid_argument&) { threw = true; }
        check(threw, "frontEndRetuned refuses afc");
        // Input long gone: noise through a searching receiver until its buffer has been trimmed.
        std::mt19937 rng(0x77AA);
        std::normal_distribution<float> nd(0.f, 0.1f);
        ComplexBuf chunk(800);
        for (size_t done = 0; done < 8000u * 30; done += chunk.size()) {
            for (auto& v : chunk) v = ComplexSample(nd(rng), nd(rng));
            rx.process(chunk.data(), chunk.size());
        }
        threw = false;
        try { rx.frontEndRetuned(10.0, 0); } catch (const std::invalid_argument&) { threw = true; }
        check(threw, "frontEndRetuned refuses a first sample older than the input the receiver still holds");
    }
}

// A front-end report older than the input the receiver still holds is
// refused; one inside the documented window (every unconsumed sample and the
// at least 64 samples or twice the cyclic prefix before them) is accepted.
void testRetuneWindow() {
    std::printf("=== 14k: how far back frontEndRetuned reaches ===\n");
    const CarrierLinkConfig cfg = ssbConfig(0.0);
    CarrierTx tx(cfg);
    Packets pk(0x71DE0C00u);
    const Sig s = transmit(tx, pk, 40);
    ComplexBuf x = fracDelay(s.x, 0.3);
    rotateCarrier(x, 5.0, 8000.0);
    addNoise(x, sigma2For(cfg, kLoss1.qpsk_half + 10.0), 0x5EED0C00u);
    CarrierRx rx(cfg);
    const size_t feed = x.size() * 25 / 40;
    for (size_t i = 0; i < feed; i += 800) rx.process(x.data() + i, std::min<size_t>(800, feed - i));
    check(rx.state() == CarrierRxState::Locked && rx.stats().frames >= 15, "locked after 25 of 40 frames");
    const size_t keep = std::max<size_t>(64, 2 * cfg.ofdm.cpLength());
    // The boundary at many feed points, with a zero shift (an accepted report
    // changes nothing): the read position moves from call to call and the
    // buffer is compacted from time to time, and the receiver holds `keep`
    // samples before its read position whatever the last compaction or timing
    // correction did. samples_in - buffered() is the read position.
    {
        static const size_t chunk[] = {1, 5, 63, 64, 65, 129, 1000, 7777, 9000, 33, 2048, 17};
        size_t bad = 0, points = 0, at = feed;
        for (int round = 0; round < 6 && at < x.size(); ++round) {
            for (const size_t c0 : chunk) {
                const size_t c = std::min(c0, x.size() - at);
                if (c == 0) break;
                rx.process(x.data() + at, c);
                at += c;
                const uint64_t pos = rx.stats().samples_in - rx.buffered();
                bool refused = false, accepted = true;
                try { rx.frontEndRetuned(0.0, pos - keep - 1); } catch (const std::invalid_argument&) { refused = true; }
                try { rx.frontEndRetuned(0.0, pos - keep); } catch (const std::invalid_argument&) { accepted = false; }
                ++points;
                if (!refused || !accepted) ++bad;
            }
        }
        check(points >= 50 && bad == 0, "the oldest sample is accepted and one older refused at every feed point");
    }
    // No afc, no pending drop: the receiver holds samples_in - buffered() - keep and up.
    const uint64_t oldest = rx.stats().samples_in - rx.buffered() - keep;
    const float cfo0 = rx.cfoHz();
    bool threw = false;
    try { rx.frontEndRetuned(1e-3, oldest - 1); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "one sample older than the window: refused");
    check(rx.cfoHz() == cfo0, "the refused call changed nothing");
    threw = false;
    try { rx.frontEndRetuned(1e-3, oldest); } catch (const std::invalid_argument&) { threw = true; }
    check(!threw, "the oldest sample of the window: accepted");
    threw = false;
    try { rx.frontEndRetuned(-1e-3, rx.stats().samples_in - rx.buffered()); } catch (const std::invalid_argument&) { threw = true; }
    check(!threw, "the first unconsumed sample: accepted");
    threw = false;
    try { rx.frontEndRetuned(0.0, rx.stats().samples_in); } catch (const std::invalid_argument&) { threw = true; }
    check(!threw, "the newest sample: accepted");
    const RxOut o = finish(rx, pk.sent);
    check(o.st.codewords_ok == o.st.codewords && o.st.acquisitions == 1 && o.st.locks_lost == 0 && o.d.corrupt == 0,
          "the stream still decodes in full after the accepted reports");
}

// A-08: a front-end retune while locked at range 0 (no ramp yet) rotates the
// input only from the reported sample on. Dropping the lock undoes the ramp:
// the history before that sample, never rotated, must be left alone, and the
// receiver must lock again on the rest of the stream. The history itself
// cannot be read from outside, and the receiver's search starts at the read
// position, so with the first ramp piece started at the retune sample instead
// of the buffer's first sample this test passes as well: it guards the path
// (retune, drop, search, lock), not the phase of those few history samples.
void testUndoLeavesHistory() {
    std::printf("=== 14l: dropping the lock after a front-end retune ===\n");
    const CarrierLinkConfig cfg = ssbConfig(0.0);
    CarrierTx tx(cfg);
    Packets pk(0x71DE0D00u);
    const Sig s = transmit(tx, pk, 40);
    ComplexBuf x = fracDelay(s.x, 0.3);
    const double fs = 8000.0;
    rotateCarrier(x, 5.0, fs);
    addNoise(x, sigma2For(cfg, kLoss1.qpsk_half + 10.0), 0x5EED0D00u);
    CarrierRx rx(cfg);
    const size_t feed = x.size() * 20 / 40;
    for (size_t i = 0; i < feed; i += 800) rx.process(x.data() + i, std::min<size_t>(800, feed - i));
    check(rx.state() == CarrierRxState::Locked, "locked");
    // The front end takes the 5 Hz off from the next sample on.
    const uint64_t at = rx.stats().samples_in;
    for (size_t n = static_cast<size_t>(at); n < x.size(); ++n) {
        const double a = std::fmod(-2.0 * kPi * 5.0 * static_cast<double>(n - at) / fs, 2.0 * kPi);
        x[n] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
    }
    const double coarse_before = rx.coarseOffsetHz();   // a drift retune may already hold part of the 5 Hz
    rx.frontEndRetuned(5.0, at);
    check(std::fabs(rx.coarseOffsetHz() - (coarse_before - 5.0)) < 1e-9, "the receiver's correction dropped by the reported shift");
    rx.dropLock();
    check(rx.state() == CarrierRxState::Searching && rx.coarseOffsetHz() == 0.0 && rx.lastLockLoss() == CarrierLockLoss::Requested,
          "dropLock undoes the ramp: searching, correction 0");
    for (size_t i = feed; i < x.size(); i += 800) rx.process(x.data() + i, std::min<size_t>(800, x.size() - i));
    const RxOut o = finish(rx, pk.sent);
    size_t tail_ok = 0, tail_n = 0;
    for (size_t i = o.frames.size() > 12 ? o.frames.size() - 12 : 0; i < o.frames.size(); ++i) {
        ++tail_n;
        if (o.frames[i].link.codewords > 0 && o.frames[i].link.codewords_ok == o.frames[i].link.codewords) ++tail_ok;
    }
    char msg[200];
    std::snprintf(msg, sizeof msg, "locked again on the rest: %zu acquisitions, %zu lost, last %zu frames %zu ok, %zu corrupt",
                  (size_t)o.st.acquisitions, (size_t)o.st.locks_lost, tail_n, tail_ok, o.d.corrupt);
    std::printf("  %s\n", msg);
    check(o.st.acquisitions == 2 && o.st.locks_lost == 1 && o.state == CarrierRxState::Locked && tail_n > 0 &&
          tail_ok == tail_n && o.d.corrupt == 0, msg);
}

// A-05: two preambles in one acquisition window and a carrier offset inside the
// acquisition range. The earliest-preamble rule moved the narrow path to the
// first preamble; the wide path kept the later plateau and locked on the later
// preamble, so the frames between were never decoded. FFT 16384 at 96 kHz (a
// window of three preambles holds two, 77,824 samples each, 170k apart), range
// 10 subcarriers (58.6 Hz), the carrier 1.5 subcarriers off in each direction,
// three noise seeds, six frames, 30 dB.
void testWideEarliestPreambleAt(double esn0_db, size_t seeds_used) {
    std::printf("=== 14m: the wide path takes the earliest of two preambles, Es/N0 %.2f dB ===\n", esn0_db);
    OFDMParams o; o.fft_size = 16384; o.sample_rate = 96000;
    const uint8_t floor_mode = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    CarrierLinkConfig cfg = makeCarrierLinkConfig(o, floor_mode, 0.100, 1.0);
    const double spacing = 96000.0 / 16384.0;
    cfg.cfo_acquisition_range_hz = 10.0 * spacing;
    const std::string why = validateCarrierLinkConfig(cfg);
    if (!why.empty()) { std::printf("14m config refused: %s\n", why.c_str()); check(false, "14m config validates"); return; }
    size_t runs = 0, full = 0;
    // Frames the receiver cuts from this stream when it locks on the first
    // preamble (no noise): a lock on the later preamble cuts fewer.
    size_t ref_cut = 0;
    {
        CarrierTx tx(cfg);
        Packets pk(0xB16D0000u + 0xB16Cu);
        Sig s = transmit(tx, pk, 6);
        rotateCarrier(s.x, 1.5 * spacing, 96000.0);
        s.x.insert(s.x.end(), 3 * carrierPreambleSamples(cfg), ComplexSample(0.f, 0.f));
        CarrierRx rx(cfg);
        feedChunks(rx, s.x, 4800);
        ref_cut = rx.takeFrames().size();
    }
    const uint32_t seed_list[] = {0xB16Cu, 11u, 3u, 5u, 7u, 13u, 17u, 19u};
    for (size_t si = 0; si < seeds_used; ++si) {
        const uint32_t seed = seed_list[si];
        for (const double sign : {1.0, -1.0}) {
            CarrierTx tx(cfg);
            Packets pk(0xB16D0000u + seed);
            Sig s = transmit(tx, pk, 6);
            rotateCarrier(s.x, sign * 1.5 * spacing, 96000.0);
            addNoise(s.x, sigma2For(cfg, esn0_db), seed);
            s.x.insert(s.x.end(), 3 * carrierPreambleSamples(cfg), ComplexSample(0.f, 0.f));
            CarrierRx rx(cfg);
            feedChunks(rx, s.x, 4800);
            const RxOut r = finish(rx, pk.sent);
            size_t ok_frames = 0;
            for (const auto& f : r.frames) if (f.link.codewords_ok > 0) ++ok_frames;
            ++runs;
            // At a level where a frame may fail on its own account, what says the lock
            // was on the first preamble is the number of frames cut.
            const bool good = (esn0_db >= 20.0 ? ok_frames == 6 : ok_frames >= 5) && r.frames.size() == ref_cut &&
                              r.st.acquisitions == 1 && r.d.corrupt == 0 && r.d.in_order;
            if (good) ++full;
            std::printf("  seed %u, offset %+.1f Hz: %zu of 6 frames decoded (%zu cut), %llu acquisitions, %zu corrupt%s\n", seed,
                        sign * 1.5 * spacing, ok_frames, r.frames.size(), (unsigned long long)r.st.acquisitions, r.d.corrupt, good ? "" : "   <--");
        }
    }
    check(full == runs, "every frame decodes from the first preamble in all " + std::to_string(runs) + " runs (" +
                        std::to_string(full) + " did)");
}

// The second run is at the QPSK 1/2 1 % point plus 1 dB, where the short block's
// plateau reads about 0.3 to 0.4 (below the 0.5 that takes the narrow path):
// 8 runs, every one locks on the first preamble.
void testWideEarliestPreamble() { testWideEarliestPreambleAt(30.0, 3); testWideEarliestPreambleAt(kLoss1.qpsk_half + 1.0, 4); }

// The handover as the engine makes it, through a real RxChannelizer: the
// receiver locks on a carrier far off center seen through the wide filter, the
// converter's oscillator then takes the offset over (retune), the receiver is
// told when the oscillator stepped (frontEndRetuned), and the filter narrows
// once the oscillator step has left the converter (setWide(false)).
// The signal is a 77-carrier plan at 31.25 Hz spacing carried at 48 kHz (sample
// hold on route 0, a windowed-sinc interpolator on the real routes, then the
// offset). Routes: 0 complex baseband with white noise added at
// the device rate, 1 a real stream at a 13.2 kHz IF shifted exactly (no noise),
// 2 the same through the loopback channel (analytic shift, wideband noise).
//
// Measured with the step reported on the converter's whole output sample (at
// minus half the filter span, as the engine did): the one symbol that holds
// the step has its EVM at -10 to -28 dB against -31 to -45 dB for the others,
// and the frame it is in fails at 1024-QAM 8/9 (not at 64-QAM 2/3), whatever
// the noise (also with none). The step is at an instant between two samples:
// the carrier's phase after it depends on that instant, and one whole sample is
// 105 degrees at 4668.8 Hz and a 16 kHz rate. Reporting the instant as
// k / (device samples per OFDM sample) + the converter's delay, with its
// fraction, gave -31.0 dB for that symbol and a sharp optimum: a quarter of a
// sample either side costs 5 to 9 dB, a whole sample 20.
struct HandoverRun {
    size_t frames = 0, bad_frames = 0, cw = 0, cw_ok = 0, acq = 0, lost = 0;
    size_t later_bad = 0;   ///< failed frames after the first one reported
    bool   handed = false;
    double coarse_after = 1e9;
};

HandoverRun handoverRun(size_t fft, uint32_t rate, double range_hz, double off_hz, double esn0_db, uint32_t seed,
                        size_t nframes, Modulation mod, FECRate fec, int route, size_t chunk, bool exact_instant) {
    constexpr double kIfHz = 13200.0;
    const uint8_t q = static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1));
    const uint8_t m = static_cast<uint8_t>(findMode(mod, fec, 1));
    OFDMParams op = ssbOfdm();
    op.fft_size = static_cast<decltype(op.fft_size)>(fft);
    op.sample_rate = rate;
    CarrierLinkConfig cfg = makeCfg(op, q, m);
    cfg.cfo_acquisition_range_hz = range_hz;
    {
        const std::string why = validateCarrierLinkConfig(cfg);
        if (!why.empty()) { std::printf("handover config refused: %s\n", why.c_str()); std::exit(2); }
    }
    ChannelFilterRequest rq;
    rq.device_rate_hz = 48000;
    rq.ofdm_rate_hz = rate;
    rq.center_hz = route ? kIfHz : 0.0;
    rq.complex_input = route == 0;
    rq.pass_edge_hz = channelPassEdgeHz(cfg.ofdm);
    rq.acquisition_range_hz = range_hz;
    rq.cp_samples = cfg.ofdm.cpLength();
    RxChannelizerConfig rc;
    rc.filters = planChannelFilters(rq);
    if (!rc.filters.ok) { std::printf("handover plan refused: %s\n", rc.filters.refusal.c_str()); std::exit(2); }
    rc.center_hz = route ? kIfHz : 0.0;
    rc.complex_input = route == 0;
    rc.symbol_samples = cfg.ofdm.symbolLength();
    rc.start_wide = true;
    RxChannelizer chan(rc);

    CarrierTx tx(cfg);
    Packets pk(0x71DE0B00u + seed);
    const Sig s = transmit(tx, pk, nframes);
    const ComplexBuf x = fracDelay(s.x, 0.35);
    const size_t up = 48000u / rate;
    ComplexBuf dev(x.size() * up);
    std::vector<float> real_dev;
    if (route == 0) {
        for (size_t n = 0; n < dev.size(); ++n) {
            const double a = std::fmod(2.0 * kPi * off_hz * static_cast<double>(n) / 48000.0, 2.0 * kPi);
            dev[n] = x[n / up] * ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        }
    } else {
        const double shift = route == 1 ? off_hz : 0.0;
        real_dev.resize(dev.size());
        // A sample hold leaves images of the signal 16 kHz (or 8 kHz) either
        // side, 7.7 dB down; mixed to the IF at 8.5 kHz one of them lands inside
        // the receiver's wide filter. A windowed-sinc interpolator removes them.
        {
            constexpr int kHalf = 24;   // input samples each side of the centre tap
            const int taps = 2 * kHalf * static_cast<int>(up) + 1;
            std::vector<double> h(static_cast<size_t>(taps));
            for (int j = 0; j < taps; ++j) {
                const double t = static_cast<double>(j - kHalf * static_cast<int>(up)) / static_cast<double>(up);
                const double sinc = t == 0.0 ? 1.0 : std::sin(kPi * t) / (kPi * t);
                const double w = 0.5 + 0.5 * std::cos(kPi * t / static_cast<double>(kHalf));
                h[static_cast<size_t>(j)] = sinc * w;
            }
            for (size_t n = 0; n < dev.size(); ++n) {
                ComplexSample acc(0.0f, 0.0f);
                // n = k * up + p; tap index = kHalf * up + p - m * up for input k + m
                const size_t k = n / up, p = n % up;
                for (int mm = -kHalf; mm <= kHalf; ++mm) {
                    const long kk = static_cast<long>(k) + mm;
                    if (kk < 0 || kk >= static_cast<long>(x.size())) continue;
                    const long j = static_cast<long>(kHalf) * static_cast<long>(up) + static_cast<long>(p) - static_cast<long>(mm) * static_cast<long>(up);
                    if (j < 0 || j >= taps) continue;
                    acc += x[static_cast<size_t>(kk)] * static_cast<float>(h[static_cast<size_t>(j)]);
                }
                dev[n] = acc;
            }
        }
        const double amp = 0.5 / std::sqrt(std::max(meanPower(x), 1e-12));
        for (size_t n = 0; n < dev.size(); ++n) {
            const double a = std::fmod(2.0 * kPi * (kIfHz + shift) * static_cast<double>(n) / 48000.0, 2.0 * kPi);
            const ComplexSample u = dev[n];
            real_dev[n] = static_cast<float>(amp * (u.real() * std::cos(a) - u.imag() * std::sin(a)));
        }
        if (route == 2) {
            LoopbackChannelConfig lc;
            lc.sample_rate_hz = 48000.0;
            lc.freq_shift_hz = off_hz;
            lc.snr_db = esn0_db;
            LoopbackChannel ch(lc);
            std::vector<float> shifted;
            ch.process(real_dev.data(), real_dev.size(), shifted);
            real_dev = shifted;
        }
    }
    CarrierRx rx(cfg);
    std::mt19937 rng(0x5EED0B00u + seed);
    // Noise at the device rate: the same density in the signal's band as sigma2For gives at the OFDM rate.
    std::normal_distribution<double> nd(0.0, std::sqrt(sigma2For(cfg, esn0_db) * static_cast<double>(up) / 2.0));
    HandoverRun r;
    bool narrow_due = false;
    uint64_t settled_at = 0;
    ComplexBuf out, noisy;
    const size_t total_dev = route == 0 ? dev.size() : real_dev.size();
    for (size_t i = 0; i < total_dev; i += chunk) {
        const size_t cnt = std::min(chunk, total_dev - i);
        if (route == 0) {
            noisy.assign(dev.begin() + static_cast<ptrdiff_t>(i), dev.begin() + static_cast<ptrdiff_t>(i + cnt));
            for (auto& v : noisy) v += ComplexSample(static_cast<float>(nd(rng)), static_cast<float>(nd(rng)));
            chan.process(noisy.data(), noisy.size(), out);
        } else {
            chan.process(real_dev.data() + i, cnt, out);
        }
        rx.process(out.data(), out.size());
        if (rx.state() == CarrierRxState::Locked) chan.lockAgc(true);
        if (!r.handed && rx.state() == CarrierRxState::Locked && rx.stats().samples_in == chan.outputSamples()) {
            const double delta = rx.coarseOffsetHz();
            const uint64_t in = rx.stats().samples_in;
            const uint64_t k_sw = chan.inputSamples();   // the oscillator moves from this device sample on
            const uint64_t at = chan.retune((route ? kIfHz : 0.0) + delta);
            if (exact_instant) {
                const double t0 = static_cast<double>(k_sw) * static_cast<double>(rate) / 48000.0 + chan.totalDelaySamples();
                const double first = std::ceil(t0);
                rx.frontEndRetuned(delta, static_cast<uint64_t>(first), first - t0);
            } else {
                const uint64_t half = static_cast<uint64_t>(std::llround(0.5 * rc.filters.rx_span));
                rx.frontEndRetuned(delta, (at >= in + half) ? at - half : in);
            }
            settled_at = at;
            narrow_due = true;
            r.handed = true;        } else if (narrow_due && chan.outputSamples() >= settled_at) {
            narrow_due = false;
            chan.setWide(false);
        }
    }
    const RxOut o = finish(rx, pk.sent);
    r.frames = o.st.frames; r.cw = o.st.codewords; r.cw_ok = o.st.codewords_ok;
    r.acq = o.st.acquisitions; r.lost = o.st.locks_lost;
    r.coarse_after = rx.coarseOffsetHz();
    size_t fi = 0;
    for (const CarrierRxFrame& f : o.frames) {
        if (f.link.codewords == 0 || f.link.codewords_ok != f.link.codewords) {
            ++r.bad_frames;
            if (fi > 0) ++r.later_bad;
        }
        ++fi;
    }
    return r;
}

// The handover with the step reported at its instant: no failed codeword, one
// acquisition, no lock lost, the oscillator's offset out of the receiver's
// correction. At 64-QAM 2/3 at the 1 % point plus 10 dB on both plans, and at
// 1024-QAM 8/9 at 45 dB (the engine's measurement: that frame was lost), each
// with the receiver's frame boundary at several places against the step (the
// input in chunks of 160 to 1600 OFDM samples), both signs, three routes.
void testHandover() {
    std::printf("=== 14j: the handover through a real converter ===\n");
    struct Plan { const char* name; size_t fft; uint32_t rate; double range; };
    const Plan plans[] = {
        {"FFT 256 at 8 kHz, range 312.5 Hz", 256, 8000, kSsbRangeHz},
        {"FFT 512 at 16 kHz, range 5187.5 Hz", 512, 16000, 5187.5},
    };
    struct Case { const char* name; Modulation mod; FECRate fec; double esn0; };
    const Case cases[] = {
        {"64-QAM 2/3 at the 1 % point + 10 dB", Modulation::QAM64, FECRate::Rate_2_3, kLoss1.qam64_23 + 10.0},
        {"1024-QAM 8/9 at 45 dB", Modulation::QAM1024, FECRate::Rate_8_9, 45.0},
    };
    size_t runs = 0, bad_runs = 0;
    for (const Plan& pl : plans) {
        for (const Case& cs : cases) {
            for (int route : {0, 1, 2}) {
                if (route == 2 && cs.mod != Modulation::QAM1024) continue;   // the analytic shift's noise is wideband
                for (size_t chunk : {480u, 1000u, 2048u, 4800u}) {
                    for (double sign : {1.0, -1.0}) {
                        const double off = sign * 0.9 * pl.range;
                        const HandoverRun r = handoverRun(pl.fft, pl.rate, pl.range, off, cs.esn0, 11 + static_cast<uint32_t>(chunk),
                                                          24, cs.mod, cs.fec, route, chunk, true);
                        ++runs;
                        const bool ok = r.handed && r.acq == 1 && r.lost == 0 && r.bad_frames == 0 &&
                                        std::fabs(r.coarse_after) < 3.0;
                        if (!ok) {
                            ++bad_runs;
                            std::printf("    [FAIL] %s, %s, route %d, chunk %zu, offset %+.1f Hz: handed %d, %zu bad of %zu frames, %zu acq, %zu lost, coarse after %.2f Hz\n",
                                        pl.name, cs.name, route, chunk, off, r.handed ? 1 : 0, r.bad_frames, r.frames, r.acq, r.lost, r.coarse_after);
                        }
                    }
                }
            }
        }
    }
    std::printf("  %zu runs (2 plans, 2 modes, routes, 4 input chunk sizes, both signs), %zu failed\n", runs, bad_runs);
    check(bad_runs == 0, "handover at 0.9 x range with the step reported at its instant: no failed frame in any of " +
                         std::to_string(runs) + " runs");
    // For the record: the same run with the step reported on a whole sample.
    {
        const Plan& pl = plans[1];
        size_t failed = 0, total = 0;
        for (size_t chunk : {1000u, 2048u}) {
            const HandoverRun r = handoverRun(pl.fft, pl.rate, pl.range, 0.9 * pl.range, 45.0, 3, 24, Modulation::QAM1024,
                                              FECRate::Rate_8_9, 0, chunk, false);
            ++total;
            if (r.bad_frames > 0) ++failed;
        }
        std::printf("  for the record, 1024-QAM 8/9 with the step on a whole sample: %zu of %zu runs lose a frame\n", failed, total);
    }
}

// The frame that holds the oscillator's step at 1024-QAM 8/9 at 45 dB. The
// step and the channel filter's switch to its narrow setting land inside the
// first frame, at one symbol index that the input chunk size decides. That
// symbol's pilots are not the channel, and the channel after it differs from
// the one before: the receiver holds its estimate over the symbol and restarts
// the pilot smoothing after it, so the damage stays in the symbol. Measured
// before that: the equalized EVM of the symbols after the step decayed from
// -28 dB to -49 dB over twelve symbols (the Wiener smoothing's memory is 0.8
// per symbol), too high for 1024-QAM 8/9 on the first three of four codewords,
// in 5 of 80 runs with the shipped pilot signs and in 0 to 1 of 80 with other
// sign seeds. The gates hold for any sign seed: no frame after the first fails
// (the damage does not travel), and the first one decodes completely.
void testSteppedFrame() {
    std::printf("=== 14t: the frame that holds the step, 1024-QAM 8/9 at 45 dB ===\n");
    struct Plan { const char* name; size_t fft; uint32_t rate; double range; };
    const Plan plans[] = {
        {"FFT 256 at 8 kHz, range 312.5 Hz", 256, 8000, kSsbRangeHz},
        {"FFT 512 at 16 kHz, range 5187.5 Hz", 512, 16000, 5187.5},
    };
    size_t runs = 0, first_bad = 0, later_bad = 0;
    for (const Plan& pl : plans) {
        for (int route : {0, 1}) {
            for (size_t chunk : {480u, 1000u, 2048u, 4800u}) {
                for (double sign : {1.0, -1.0}) {
                    const HandoverRun r = handoverRun(pl.fft, pl.rate, pl.range, sign * 0.9 * pl.range, 45.0,
                                                      21 + static_cast<uint32_t>(chunk), 12, Modulation::QAM1024,
                                                      FECRate::Rate_8_9, route, chunk, true);
                    ++runs;
                    later_bad += r.later_bad;
                    if (r.bad_frames > r.later_bad) ++first_bad;
                    if (!r.handed || r.later_bad > 0 || r.bad_frames > r.later_bad)
                        std::printf("    [FAIL] %s, route %d, chunk %zu, offset %+.1f Hz: handed %d, %zu bad of %zu frames (%zu after the first)\n",
                                    pl.name, route, chunk, sign * 0.9 * pl.range, r.handed ? 1 : 0, r.bad_frames, r.frames, r.later_bad);
                }
            }
        }
    }
    std::printf("  %zu runs, %zu with the first frame failed, %zu failed frames after it\n", runs, first_bad, later_bad);
    check(later_bad == 0, "no frame after the one holding the step fails, in any of " + std::to_string(runs) + " runs");
    check(first_bad == 0, "the frame holding the step decodes completely, in any of " + std::to_string(runs) + " runs");
}

// ---------------------------------------------------------------------------
// 14k: samples that are not numbers, or are absurdly large. Three bad samples
// in a valid burst (one finite and large, two past the float range once
// squared) used to leave the receiver locked and silent for good: the fine
// timing loop turned a NaN window reading into a queued correction of two
// billion samples, which swallowed every sample that followed. Each of the four
// layers is shown on its own: the input screen, the fine-timing loop, the
// estimator check, and the stall watchdog.
// ---------------------------------------------------------------------------

// The default plan, or (small) FFT 64 at 12 kHz with a 8-sample prefix, which
// has a quarter of the samples a frame and is what the property test runs on.
static CarrierLinkConfig guardCfg(bool small = false) {
    const std::vector<ModeCase> m = modeCases();   // [0] QPSK 1/2, [2] BPSK 1/2 x4
    return makeCfg(small ? smallFftParams(64, 12000, 8) : defaultOfdm(), m[2].mode, m[0].mode);
}

struct GuardBurst { ComplexBuf x; std::vector<LinkPacket> sent; };

static GuardBurst guardBurst(const CarrierLinkConfig& cfg, uint32_t seed, size_t frames) {
    CarrierTx tx(cfg);
    Packets pk(seed);
    GuardBurst b;
    b.x = transmit(tx, pk, frames).x;
    addNoise(b.x, sigma2For(cfg, 30.0), seed + 1u);
    b.sent = std::move(pk.sent);
    return b;
}

// Silence between bursts: 100000 samples is 2.1 s at 48 kHz, 7 frames of the
// default plan, more than the 3 failed frames that end a lock on a signal that
// has gone.
constexpr size_t kGuardGap = 100000;

constexpr size_t kGuardGapShort = 12500;   // the property test's gap (FFT 64 at 12 kHz): about 3.6 frames

static void guardFeedSilence(CarrierRx& rx, size_t n) {
    const ComplexBuf z(n);
    feedChunks(rx, z, 4096);
}

// A clean burst after a gap: how many of its packets come back (the stale
// packets of whatever came before are dropped first), and how many are wrong.
static size_t guardRecover(CarrierRx& rx, const CarrierLinkConfig& cfg, const GuardBurst& b, size_t gap, size_t& corrupt) {
    LinkPacket stale;
    while (rx.pop(stale)) {}
    guardFeedSilence(rx, gap);
    feedChunks(rx, b.x, 4096);
    guardFeedSilence(rx, 2 * carrierPreambleSamples(cfg) + 4000);
    const Delivered d = collect(rx, b.sent);
    corrupt += d.corrupt;
    return d.ids.size();
}

static bool guardReadoutsFinite(CarrierRx& rx) {
    bool ok = std::isfinite(rx.snrDb()) && std::isfinite(rx.cfoHz()) && std::isfinite(rx.wideCfoHz()) &&
              std::isfinite(rx.coarseOffsetHz()) && std::isfinite(rx.driftRateHzPerS()) &&
              std::isfinite(rx.clockPpm()) && std::isfinite(rx.stats().refused_hz_last);
    for (const CarrierRxFrame& f : rx.takeFrames())
        ok = ok && std::isfinite(f.power) && std::isfinite(f.snr_db);
    return ok;
}

// The three samples of the failure, written into a clean 40-frame burst.
static void guardPoison(GuardBurst& b) {
    b.x[394970] = ComplexSample(-1543.05f, 22.01f);
    b.x[395738] = ComplexSample(1.131e38f, 3.148e38f);
    b.x[395741] = ComplexSample(-2.403e37f, -1.378e37f);
}

struct GuardCase { const char* name; bool input, state, timing; };

static void testGuards() {
    std::printf("=== 14k: samples that are not numbers or are absurdly large ===\n");
    const CarrierLinkConfig cfg = guardCfg();
    const GuardBurst clean = guardBurst(cfg, 4242, 40);
    const GuardBurst clean2 = guardBurst(cfg, 777, 40);
    check(clean.x.size() > 395741, "the test burst is long enough to hold the three samples");
    size_t corrupt0 = 0;
    CarrierRx rx0(cfg);
    const size_t base1 = guardRecover(rx0, cfg, clean, 0, corrupt0);
    const size_t base2 = guardRecover(rx0, cfg, clean2, kGuardGap, corrupt0);
    std::printf("  clean bursts: %zu and %zu packets back of %zu and %zu sent\n", base1, base2, clean.sent.size(), clean2.sent.size());
    // The packets still queued in the transmitter when the burst ends are never sent.
    check(base1 + 16 >= clean.sent.size() && base2 + 16 >= clean2.sent.size() && corrupt0 == 0,
          "a clean receiver returns the packets of both clean bursts (all but those of the last frame)");

    GuardBurst poisoned = clean;
    guardPoison(poisoned);

    // Each case switches off the layers that are not its own. After the
    // poisoned burst, two clean bursts must come back in full.
    const GuardCase cases[] = {
        {"all layers on",                            true,  true,  true },
        {"input screen alone (state check, loop guard off)", true,  false, false},
        {"fine-timing loop guard alone",             false, false, true },
        {"estimator check alone",                    false, true,  false},
        {"stall watchdog alone (the other three off)", false, false, false},
    };
    for (const GuardCase& gc : cases) {
        OFDMDemodulator::setTimingGuardForTest(gc.timing);
        CarrierRx rx(cfg);
        rx.setGuardsForTest(gc.input, gc.state);
        // Chunks of 1024: the first sample count at which the stall watchdog
        // fired is read between them.
        uint64_t stall_at = 0;
        for (size_t i = 0; i < poisoned.x.size(); i += 1024) {
            rx.process(poisoned.x.data() + i, std::min<size_t>(1024, poisoned.x.size() - i));
            if (stall_at == 0 && rx.stats().stall_drops > 0) stall_at = rx.stats().samples_in;
        }
        const bool finite_dmg = guardReadoutsFinite(rx);
        size_t corrupt = 0;
        const size_t a = guardRecover(rx, cfg, clean, kGuardGap, corrupt);
        const size_t b = guardRecover(rx, cfg, clean2, kGuardGap, corrupt);
        const CarrierRxStats& s = rx.stats();
        char msg[320];
        std::snprintf(msg, sizeof msg,
                      "%s: after the poisoned burst two clean bursts return %zu and %zu of %zu and %zu (rejected %llu, state resets %llu, stall drops %llu%s)",
                      gc.name, a, b, base1, base2, static_cast<unsigned long long>(s.samples_rejected),
                      static_cast<unsigned long long>(s.state_resets), static_cast<unsigned long long>(s.stall_drops),
                      stall_at ? ", stall seen in the poisoned burst" : "");
        std::printf("  %s\n", msg);
        check(a == base1 && b == base2 && corrupt == 0, msg);
        check(finite_dmg && guardReadoutsFinite(rx), std::string(gc.name) + ": every readout and frame report is finite");
        if (gc.input) check(s.samples_rejected == 2, std::string(gc.name) + ": the two samples past the bound are counted");
        else          check(s.samples_rejected == 0, std::string(gc.name) + ": nothing is rejected with the input screen off");
        if (!gc.input && !gc.state && !gc.timing) {
            // The watchdog alone: it must have fired, and within a few frames
            // of the bad samples (the frame that holds them is cut up to one
            // frame later, then kCarrierRxStallFrames frames are consumed).
            const uint64_t unit_len = 15040;   // a frame and its preamble at this plan (13824 + 1216)
            check(s.stall_drops >= 1 && stall_at != 0, std::string(gc.name) + ": the watchdog fired");
            check(stall_at != 0 && stall_at <= 395741u + (kCarrierRxStallFrames + 3) * unit_len + 1024u,
                  std::string(gc.name) + ": the watchdog fired within " + std::to_string(kCarrierRxStallFrames + 3) +
                  " frame lengths of the bad samples");
        } else {
            check(s.stall_drops == 0, std::string(gc.name) + ": the watchdog did not need to fire");
        }
    }
    OFDMDemodulator::setTimingGuardForTest(true);

    // Zero in place of the bad samples, or a lost stretch: which recovers more
    // of the poisoned burst itself. Lost: the samples are left out and the
    // receiver told, as a capture overrun would.
    {
        GuardBurst zeroed = poisoned;
        zeroed.x[395738] = zeroed.x[395741] = ComplexSample(0.f, 0.f);
        CarrierRx rz(cfg);
        feedChunks(rz, zeroed.x, 4096);
        guardFeedSilence(rz, 2 * carrierPreambleSamples(cfg) + 4000);
        const size_t kept_zero = collect(rz, clean.sent).ids.size();
        CarrierRx rl(cfg);
        rl.setGuardsForTest(false, true);
        size_t from = 0;
        for (const size_t bad : {size_t(395738), size_t(395741)}) {
            feedChunks(rl, ComplexBuf(poisoned.x.begin() + static_cast<ptrdiff_t>(from), poisoned.x.begin() + static_cast<ptrdiff_t>(bad)), 4096);
            rl.notifySamplesLost();
            from = bad + 1;
        }
        feedChunks(rl, ComplexBuf(poisoned.x.begin() + static_cast<ptrdiff_t>(from), poisoned.x.end()), 4096);
        guardFeedSilence(rl, 2 * carrierPreambleSamples(cfg) + 4000);
        const size_t kept_lost = collect(rl, clean.sent).ids.size();
        std::printf("  poisoned burst itself, packets back of %zu: zero in place %zu, lost stretch %zu\n", base1, kept_zero, kept_lost);
        check(kept_zero >= kept_lost, "zero in place of a bad sample returns at least as many packets as treating it as lost samples");
    }
}

// Short bursts damaged at random places with NaN, infinity, 1e30, the largest
// float, and huge finite values, 200 times on one receiver. After every one, a
// clean burst comes back in full and every readout is a number.
static void testGuardsGarbage(size_t iters) {
    std::printf("=== 14k2: garbage property, %zu iterations ===\n", iters);
    const CarrierLinkConfig cfg = guardCfg(true);
    const GuardBurst sb = guardBurst(cfg, 91, 2);
    size_t corrupt0 = 0;
    CarrierRx rx0(cfg);
    const size_t base = guardRecover(rx0, cfg, sb, 0, corrupt0);
    check(base > 0 && corrupt0 == 0, "the short clean burst returns packets on a fresh receiver");
    CarrierRx rx(cfg);
    std::mt19937 rng(0x6A2BA6Eu);
    size_t bad_recover = 0, bad_finite = 0, corrupt = 0;
    const double cpu0 = threadCpuSeconds();
    for (size_t it = 0; it < iters; ++it) {
        ComplexBuf x = sb.x;
        const size_t nstretch = 1 + rng() % 3;
        for (size_t k = 0; k < nstretch; ++k) {
            const size_t pos = rng() % x.size();
            const size_t len = (rng() % 2) ? 1 + rng() % 3 : 1 + rng() % 600;
            const unsigned kind = rng() % 6;
            for (size_t i = pos; i < pos + len && i < x.size(); ++i) {
                float re, im;
                switch (kind) {
                case 0:  re = im = std::numeric_limits<float>::quiet_NaN(); break;
                case 1:  re = im = std::numeric_limits<float>::infinity(); break;
                case 2:  re = im = 1e30f; break;
                case 3:  re = im = std::numeric_limits<float>::max(); break;
                case 4:  re = (rng() % 2 ? 1.f : -1.f) * std::pow(10.f, 5.f + static_cast<float>(rng() % 34));
                         im = (rng() % 2 ? 1.f : -1.f) * std::pow(10.f, 5.f + static_cast<float>(rng() % 34)); break;
                default: re = std::numeric_limits<float>::quiet_NaN(); im = 0.f; break;
                }
                x[i] = ComplexSample(re, im);
            }
        }
        feedChunks(rx, x, 4096);
        if (!guardReadoutsFinite(rx)) ++bad_finite;
        // Let the receiver settle first. After a stretch of values at 1e5 to 1e11
        // (finite, so kept, and 100 to 220 dB over the burst) it can hold the end
        // of the damaged burst for a frame: in 2 of 200 iterations the burst's own
        // last 7 packets came out during the gap, which is not what is measured
        // here. They carry the same ids as the clean burst, so they are drained
        // before the clean burst is sent.
        guardFeedSilence(rx, kGuardGapShort);
        const size_t got = guardRecover(rx, cfg, sb, kGuardGapShort, corrupt);
        if (got != base) ++bad_recover;
        if (!guardReadoutsFinite(rx)) ++bad_finite;
    }
    const double secs = threadCpuSeconds() - cpu0;   // processor time: another job on the machine does not count
    const CarrierRxStats& s = rx.stats();
    char msg[300];
    std::snprintf(msg, sizeof msg,
                  "%zu iterations in %.1f s of processor time: %zu clean bursts not in full (of %zu packets), %zu readouts not finite, %zu corrupt packets; rejected %llu, state resets %llu, stall drops %llu",
                  iters, secs, bad_recover, base, bad_finite, corrupt, static_cast<unsigned long long>(s.samples_rejected),
                  static_cast<unsigned long long>(s.state_resets), static_cast<unsigned long long>(s.stall_drops));
    std::printf("  %s\n", msg);
    check(bad_recover == 0 && corrupt == 0, "every clean burst after damage comes back in full: " + std::string(msg));
    check(bad_finite == 0, "every readout is finite after every iteration");
    check(secs < 20.0, "the property runs in under 20 s of processor time");
}

// ---------------------------------------------------------------------------
// 14k3: the receiver does not depend on the scale of its input, up to the
// limit. kCarrierRxMaxSample is only honest if a burst delivers the same
// packets at every scale below it, with nothing rejected, no estimator reset,
// no stall drop, and every readout a number. The scales are the ones real
// sources use: the burst's own level, a gain of 1000, a peak at 16-bit full
// scale (32767), 24-bit (8388607), 32-bit (2.1e9), and 1e11 (a factor of 10
// below the limit). The noise is scaled with the signal.
// ---------------------------------------------------------------------------

static float guardPeak(const ComplexBuf& x) {
    float m = 0.f;
    for (const ComplexSample& v : x) m = std::max(m, std::max(std::fabs(v.real()), std::fabs(v.imag())));
    return m;
}

struct GuardScaleRun { std::vector<uint32_t> ids; size_t corrupt = 0; bool finite = true; CarrierRxStats st; };

static GuardScaleRun guardScaleRun(const CarrierLinkConfig& cfg, const GuardBurst& b, double scale) {
    GuardBurst s = b;
    for (ComplexSample& v : s.x) v = ComplexSample(static_cast<float>(v.real() * scale), static_cast<float>(v.imag() * scale));
    CarrierRx rx(cfg);
    feedChunks(rx, s.x, 4096);
    guardFeedSilence(rx, 2 * carrierPreambleSamples(cfg) + 4000);
    GuardScaleRun r;
    r.finite = guardReadoutsFinite(rx);
    const Delivered d = collect(rx, b.sent);
    r.ids = d.ids;
    r.corrupt = d.corrupt;
    r.st = rx.stats();
    return r;
}

static void testGuardsScale() {
    std::printf("=== 14k3: input scale up to the limit ===\n");
    for (const bool small : {false, true}) {
        const char* plan = small ? "FFT 64 at 12 kHz" : "default plan";
        const CarrierLinkConfig cfg = guardCfg(small);
        const GuardBurst b = guardBurst(cfg, small ? 91u : 4242u, small ? 2 : 6);
        const float peak = guardPeak(b.x);
        check(peak > 0.f && peak < 100.f, std::string(plan) + ": the burst's own peak is a normal level");
        const GuardScaleRun base = guardScaleRun(cfg, b, 1.0);
        check(base.ids.size() > 0 && base.corrupt == 0 && base.st.samples_rejected == 0,
              std::string(plan) + ": scale 1 delivers packets and rejects nothing");
        struct Sc { const char* name; double peak_target; };   // 0: a plain gain of 1000
        const Sc scs[] = {
            {"gain 1000", 0.0}, {"peak 32767", 32767.0}, {"peak 8388607", 8388607.0},
            {"peak 2.1e9", 2.1e9}, {"peak 1e11", 1.0e11},
        };
        std::printf("  %s, peak %.3f, scale 1: %zu packets\n", plan, static_cast<double>(peak), base.ids.size());
        for (const Sc& sc : scs) {
            const double scale = sc.peak_target > 0.0 ? sc.peak_target / static_cast<double>(peak) : 1000.0;
            const GuardScaleRun r = guardScaleRun(cfg, b, scale);
            char msg[360];
            std::snprintf(msg, sizeof msg,
                          "%s, %s (x%.4g): %zu packets of scale 1's %zu, corrupt %zu, rejected %llu, state resets %llu, stall drops %llu, locks lost %llu, readouts %s",
                          plan, sc.name, scale, r.ids.size(), base.ids.size(), r.corrupt,
                          static_cast<unsigned long long>(r.st.samples_rejected), static_cast<unsigned long long>(r.st.state_resets),
                          static_cast<unsigned long long>(r.st.stall_drops), static_cast<unsigned long long>(r.st.locks_lost),
                          r.finite ? "finite" : "NOT finite");
            std::printf("  %s\n", msg);
            check(r.ids == base.ids && r.corrupt == 0, std::string(msg));
            check(r.st.samples_rejected == 0 && r.st.state_resets == 0 && r.st.stall_drops == 0,
                  std::string(plan) + ", " + sc.name + ": nothing rejected, no state reset, no stall drop");
            check(r.finite, std::string(plan) + ", " + sc.name + ": every readout and frame report is finite");
        }
        // A sample past the limit inside a clean burst is rejected and counted, and the burst recovers.
        GuardBurst hit = b;
        hit.x[hit.x.size() / 2] = ComplexSample(1.0e13f, 0.f);
        CarrierRx rx(cfg);
        feedChunks(rx, hit.x, 4096);
        guardFeedSilence(rx, 2 * carrierPreambleSamples(cfg) + 4000);
        const size_t kept = collect(rx, b.sent).ids.size();
        size_t corrupt = 0;
        const size_t again = guardRecover(rx, cfg, b, small ? kGuardGapShort : kGuardGap, corrupt);
        std::printf("  %s, one sample at 1e13: rejected %llu, the damaged burst returns %zu of %zu, the next clean one %zu\n",
                    plan, static_cast<unsigned long long>(rx.stats().samples_rejected), kept, base.ids.size(), again);
        check(rx.stats().samples_rejected == 1, std::string(plan) + ": a sample at 1e13 is rejected and counted once");
        check(again == base.ids.size() && corrupt == 0 && guardReadoutsFinite(rx),
              std::string(plan) + ": the burst after a sample at 1e13 comes back in full");
    }
}

// ---------------------------------------------------------------------------
// Sections of the default run, in its order. Every section takes its own
// seeds, so any of them may run alone or beside the others. A new row must
// also be named in a registered entry (--covers fails otherwise).
// ---------------------------------------------------------------------------

using Modes = std::vector<ModeCase>;

const Section kSections[] = {
    {"frontend_retuned", true, [](const Modes&) { testFrontEndRetuned(); }},
    {"drift_frontend", true, [](const Modes&) { testDriftWithFrontEnd(); }},
    {"retune_window", true, [](const Modes&) { testRetuneWindow(); }},
    {"undo_history", true, [](const Modes&) { testUndoLeavesHistory(); }},
    {"wide_earliest", true, [](const Modes&) { testWideEarliestPreamble(); }},
    {"drift_limit", true, [](const Modes&) { testDriftLimit(); }},
    {"handover", true, [](const Modes&) { testHandover(); }},
    {"stepped_frame", true, [](const Modes&) { testSteppedFrame(); }},
    {"far_end_fft64", true, [](const Modes&) { testFarEnd(8, 0); }},
    {"far_end_fft128", true, [](const Modes&) { testFarEnd(8, 1); }},
    {"far_end_ssb", true, [](const Modes&) { testFarEnd(8, 2); }},
    {"far_end_reset", true, [](const Modes&) { testFarEnd(8, 3); }},
    {"guards", false, [](const Modes&) { testGuards(); }},
    {"guards_garbage", false, [](const Modes&) { testGuardsGarbage(200); }},
    {"guards_scale", false, [](const Modes&) { testGuardsScale(); }},
};

} // namespace
} // namespace cltest

using namespace cltest;

int main(int argc, char** argv) {
    try {
        if (argc >= 2 && std::string(argv[1]) == "--far") { testFarEnd(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 8u); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc == 2 && std::string(argv[1]) == "--retune") { testRetuneWindow(); testUndoLeavesHistory(); testWideEarliestPreamble(); testDriftLimit(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 3 && std::string(argv[1]) == "--earliest") { testWideEarliestPreambleAt(std::atof(argv[2]), argc > 3 ? static_cast<size_t>(std::atoi(argv[3])) : 3u); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 2 && std::string(argv[1]) == "--farfloor") { measureFarFloor(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 200u, argc > 3 ? std::atoi(argv[3]) : -1); return 0; }
        if (argc == 2 && std::string(argv[1]) == "--handover") { testHandover(); testSteppedFrame(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        if (argc >= 2 && std::string(argv[1]) == "--guards") { testGuards(); testGuardsGarbage(argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 200u); testGuardsScale(); std::printf("\n%d checks, %d failed\n", g_checks, g_failures); return g_failures == 0 ? 0 : 1; }
        return runProgram(argc, argv, "carrier_link_frontend_test", "|--far|--retune|--earliest|--farfloor|--handover|--guards",
                          kSections, sizeof kSections / sizeof kSections[0]);
    } catch (const std::exception& e) {
        std::printf("EXCEPTION: %s\n", e.what());
        return 2;
    }
}
