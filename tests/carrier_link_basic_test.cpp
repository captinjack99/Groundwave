/**
 * @file carrier_link_basic_test.cpp
 * @brief One program of the carrier link tests; the numbered list of what is
 *        checked is in carrier_link_test_common.hpp.
 */
#include "carrier_link_test_common.hpp"

namespace cltest {
namespace {

constexpr LossPoints kCell1 = { 1.61, 14.50, -7.25, -4.79 };

// y[m] = x(m * ratio): a sample clock that runs 1/ratio times as fast as the
// transmitter's.
ComplexBuf resampleBy(const ComplexBuf& x, double ratio) {
    const int K = 48;
    const long len = static_cast<long>(x.size());
    const long out_len = static_cast<long>(static_cast<double>(len - K - 2) / ratio);
    ComplexBuf y(static_cast<size_t>(std::max<long>(out_len, 0)));
    for (long m = 0; m < out_len; ++m) {
        const double t  = static_cast<double>(m) * ratio;
        const long   i0 = static_cast<long>(std::floor(t));
        const double d  = t - static_cast<double>(i0);
        const double sd = std::sin(kPi * d);
        double re = 0.0, im = 0.0, wsum = 0.0;
        for (int n = -K + 1; n <= K; ++n) {
            const long j = i0 + n;
            if (j < 0 || j >= len) continue;
            const double u = static_cast<double>(n) - d;
            const double s = (std::fabs(u) < 1e-12) ? 1.0 : ((n & 1) ? sd : -sd) / (kPi * u);
            const double w = s * blackmanHarris((u + K) / (2.0 * K));
            re += w * x[static_cast<size_t>(j)].real();
            im += w * x[static_cast<size_t>(j)].imag();
            wsum += w;
        }
        y[static_cast<size_t>(m)] = ComplexSample(static_cast<float>(re / wsum),
                                                  static_cast<float>(im / wsum));
    }
    return y;
}

// ---------------------------------------------------------------------------
// 1. Clean loopback
// ---------------------------------------------------------------------------

void testClean() {
    std::printf("=== 1: clean loopback ===\n");
    struct Plan { const char* name; OFDMParams o; };
    const Plan plans[] = { {"default FFT 256", defaultOfdm()}, {"notched FFT 512", notchedOfdm()} };
    for (const Plan& pl : plans) {
        for (const ModeCase& mc : modeCases()) {
            const CarrierLinkConfig cfg = makeCfg(pl.o, mc.mode, mc.mode);
            CarrierTx tx(cfg);
            Packets pk(0xC1EA0000u + mc.mode);
            // 12 frames' worth of packets, then frames until the queue is empty and two more.
            pk.topUp(tx, 12 * tx.framePayloadBytes());
            Sig s;
            while (tx.queuedBytes() > 0) { tx.emitFrame(s.x); ++s.frames; }
            for (int i = 0; i < 2; ++i) { tx.emitFrame(s.x); ++s.frames; }
            CarrierRx rx(cfg);
            feedChunks(rx, s.x, 4800);
            const RxOut o = finish(rx, pk.sent);
            char msg[256];
            std::snprintf(msg, sizeof msg, "%s, %s: %zu packets sent, %zu back, %zu corrupt, order %s, 1 acquisition, no loss",
                          pl.name, mc.name, pk.sent.size(), o.d.ids.size(), o.d.corrupt, o.d.in_order ? "kept" : "BROKEN");
            const bool ok = o.d.ids.size() == pk.sent.size() && o.d.corrupt == 0 && o.d.in_order &&
                            o.st.acquisitions == 1 && o.st.locks_lost == 0 &&
                            o.st.codewords_ok == o.st.codewords;
            std::printf("  %s%s\n", ok ? "" : "[FAIL] ", msg);
            check(ok, msg);
        }
    }
}

// ---------------------------------------------------------------------------
// 2. Impairments with noise
// ---------------------------------------------------------------------------

struct Impair {
    double delay = 0.0;     // samples, 0 <= d < 1
    double ppm   = 0.0;
    double cfo   = 0.0;     // Hz
    double esn0_db = 100.0; // data-cell Es/N0, 100 = effectively noiseless
};

ComplexBuf impaired(const CarrierLinkConfig& cfg, const ComplexBuf& tx, const Impair& im, uint32_t seed) {
    ComplexBuf x = fracDelay(tx, im.delay);
    if (im.ppm != 0.0) x = resampleBy(x, 1.0 + im.ppm * 1e-6);
    rotateCarrier(x, im.cfo, cfg.ofdm.sample_rate);
    if (im.esn0_db < 99.0) addNoise(x, sigma2For(cfg, im.esn0_db), seed);
    return x;
}

// One impairment case: >= 200 frames, the gate of item 2.
void impairmentCase(const char* name, const CarrierLinkConfig& cfg_tx, const ModeCase& mc,
                    const Impair& im, bool afc, size_t frames = 205) {
    CarrierTx tx(cfg_tx);
    Packets pk(0xBAD00000u + static_cast<uint32_t>(im.delay * 100) + static_cast<uint32_t>(std::fabs(im.ppm)) + mc.mode);
    const Sig s = transmit(tx, pk, frames);
    CarrierLinkConfig rc = cfg_tx;
    rc.afc = afc;
    const ComplexBuf x = impaired(cfg_tx, s.x, im, 0x5EED0000u + static_cast<uint32_t>(frames));
    CarrierRx rx(rc);
    feedChunks(rx, x, 4800);
    const RxOut o = finish(rx, pk.sent);
    // Gaps in the delivered ids mean lost packets; none are allowed after lock.
    bool contiguous = !o.d.ids.empty();
    for (size_t i = 0; i < o.d.ids.size(); ++i) if (o.d.ids[i] != i) { contiguous = false; break; }
    char msg[320];
    std::snprintf(msg, sizeof msg,
        "%s: %llu frames, %llu/%llu codewords, %llu acq, %llu lost, %zu packets (%s, %zu corrupt), clock %.0f ppm, cfo %.2f Hz",
        name, (unsigned long long)o.st.frames, (unsigned long long)o.st.codewords_ok,
        (unsigned long long)o.st.codewords, (unsigned long long)o.st.acquisitions,
        (unsigned long long)o.st.locks_lost, o.d.ids.size(), contiguous ? "contiguous" : "GAPS",
        o.d.corrupt, (double)o.clock_ppm, (double)o.cfo_hz);
    const bool ok = o.st.frames >= 200 && o.st.codewords > 0 && o.st.codewords_ok == o.st.codewords &&
                    o.st.acquisitions == 1 && o.st.locks_lost == 0 && contiguous && o.d.corrupt == 0;
    std::printf("  %s%s\n", ok ? "" : "[FAIL] ", msg);
    if (!ok) {
        std::string fl;
        for (size_t i = 0; i < o.frames.size(); ++i)
            if (o.frames[i].link.codewords_ok < o.frames[i].link.codewords || o.frames[i].link.codewords == 0)
                fl += " " + std::to_string(i) + (o.frames[i].link.pls_ok ? "" : "(noPLS)");
        std::printf("    last loss %d, snr %.1f dB, frames with a failed codeword:%s\n",
                    (int)o.loss, (double)rx.snrDb(), fl.c_str());
    }
    check(ok, msg);
}

void testImpairments(const std::vector<ModeCase>& modes) {
    std::printf("=== 2: impairments at the 1 %% loss point + 3 dB ===\n");
    const ModeCase& q = modes[0];   // QPSK 1/2
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode, q.mode);
    const double esn0 = q.loss1_db + 3.0;
    std::printf("  %s, Es/N0 %.2f dB\n", q.name, esn0);
    for (int t = 0; t < 10; ++t) {
        Impair im; im.delay = t / 10.0; im.esn0_db = esn0;
        char nm[64]; std::snprintf(nm, sizeof nm, "delay %.1f sample", im.delay);
        impairmentCase(nm, cfg, q, im, false);
    }
    for (double ppm : {+100.0, -100.0}) {
        for (bool afc : {false, true}) {
            Impair im; im.ppm = ppm; im.esn0_db = esn0;
            char nm[64]; std::snprintf(nm, sizeof nm, "clock %+.0f ppm, afc %s", ppm, afc ? "on" : "off");
            impairmentCase(nm, cfg, q, im, afc);
        }
    }
    for (double hz : {0.5, 5.0, 20.0}) {
        Impair im; im.cfo = hz; im.esn0_db = esn0;
        char nm[64]; std::snprintf(nm, sizeof nm, "carrier offset %.1f Hz", hz);
        impairmentCase(nm, cfg, q, im, false);
    }
}

void testNoiseAllModes(const std::vector<ModeCase>& modes) {
    std::printf("=== 3: every mode at its 1 %% point + 3 dB ===\n");
    for (const ModeCase& mc : modes) {
        const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), mc.mode, mc.mode);
        Impair im; im.delay = 0.3; im.esn0_db = mc.loss1_db + 3.0;
        char nm[96]; std::snprintf(nm, sizeof nm, "%s at %.2f dB, delay 0.3", mc.name, im.esn0_db);
        impairmentCase(nm, cfg, mc, im, false, 205);
    }
}

// ---------------------------------------------------------------------------
// 4. Chunking
// ---------------------------------------------------------------------------

bool sameFrames(const std::vector<CarrierRxFrame>& a, const std::vector<CarrierRxFrame>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (a[i].link.codewords_ok != b[i].link.codewords_ok || a[i].link.counter_used != b[i].link.counter_used ||
            a[i].link.mode_used != b[i].link.mode_used || a[i].had_preamble != b[i].had_preamble ||
            a[i].samples != b[i].samples || a[i].power != b[i].power) return false;
    }
    return true;
}

void testChunking(const std::vector<ModeCase>& modes) {
    std::printf("=== 4: chunking ===\n");
    const ModeCase& q = modes[0];
    for (bool afc : {false, true}) {
        CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode, q.mode);
        CarrierTx tx(cfg);
        Packets pk(0xC400C400u);
        const Sig s = transmit(tx, pk, 45);
        Impair im; im.delay = 0.4; im.esn0_db = q.loss1_db + 3.0; im.ppm = afc ? 60.0 : 0.0;
        const ComplexBuf x = impaired(cfg, s.x, im, 0xC4C4u);
        CarrierLinkConfig rc = cfg; rc.afc = afc;

        CarrierRx a(rc);
        a.process(x.data(), x.size());
        const RxOut oa = finish(a, pk.sent);

        CarrierRx b(rc);
        std::mt19937 rng(0xC4C4C4u);
        const size_t fs = carrierFrameSamples(cfg);
        size_t pos = 0;
        // The first 3,000 samples one at a time, then random sizes from 1
        // sample to several frames.
        for (; pos < 3000 && pos < x.size(); ++pos) b.process(x.data() + pos, 1);
        while (pos < x.size()) {
            size_t n = (rng() % 4 == 0) ? 1 + rng() % 7 : 1 + rng() % (4 * fs);
            n = std::min(n, x.size() - pos);
            b.process(x.data() + pos, n);
            pos += n;
        }
        const RxOut ob = finish(b, pk.sent);
        char msg[200];
        const bool same = oa.d.ids == ob.d.ids && oa.st.frames == ob.st.frames &&
                          oa.st.codewords_ok == ob.st.codewords_ok && oa.st.acquisitions == ob.st.acquisitions &&
                          oa.st.locks_lost == ob.st.locks_lost && sameFrames(oa.frames, ob.frames) &&
                          oa.clock_ppm == ob.clock_ppm;
        std::snprintf(msg, sizeof msg, "afc %s: one call and random chunks identical (%llu frames, %zu packets, %llu acquisitions)",
                      afc ? "on" : "off", (unsigned long long)oa.st.frames, oa.d.ids.size(),
                      (unsigned long long)oa.st.acquisitions);
        std::printf("  %s%s\n", same ? "" : "[FAIL] ", msg);
        check(same && oa.d.ids.size() > 10 && oa.st.codewords_ok == oa.st.codewords, msg);
    }
}

// ---------------------------------------------------------------------------
// 10. max_frames, dropLock(), reset()
// ---------------------------------------------------------------------------

void testControls(const std::vector<ModeCase>& modes) {
    std::printf("=== 10: max_frames, dropLock, reset ===\n");
    const ModeCase& q = modes[0];
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), q.mode, q.mode);
    CarrierTx tx(cfg);
    Packets pk(0xC0DE0000u);
    const Sig s = transmit(tx, pk, 45);
    const size_t P = cfg.preamble_every_frames;

    // max_frames: pushes of 1.5 s (under the 2 s cap), one frame per call, drained
    // with empty calls.
    CarrierRx a(cfg);
    const size_t push = cfg.ofdm.sample_rate * 3 / 2;
    size_t total = 0;
    bool first_ok = true, rest_buffered = true;
    for (size_t pos = 0; pos < s.x.size(); pos += push) {
        const size_t n = std::min(push, s.x.size() - pos);
        const size_t got = a.process(s.x.data() + pos, n, 1);
        if (pos == 0 && got != 1) first_ok = false;
        if (pos == 0 && a.buffered() <= carrierFrameSamples(cfg)) rest_buffered = false;
        total += got;
        for (int guard = 0; guard < 1000; ++guard) {
            const size_t m = a.process(nullptr, 0, 1);
            if (m == 0) break;
            total += m;
        }
    }
    check(first_ok, "process(max_frames = 1) decodes one frame");
    check(rest_buffered, "the rest stays buffered");
    CarrierRx b(cfg);
    b.process(s.x.data(), s.x.size());
    check(total == b.stats().frames && a.stats().codewords_ok == b.stats().codewords_ok,
          "frame by frame gives what one call gives (" + std::to_string(total) + " frames)");
    const Delivered da = collect(a, pk.sent), db = collect(b, pk.sent);
    check(da.ids == db.ids && !da.ids.empty(), "same packets");

    // dropLock(): searching until the next preamble, then packets resume.
    CarrierRx c(cfg);
    const size_t fs = carrierFrameSamples(cfg);
    const size_t cut = (P + 3) * fs;
    c.process(s.x.data(), cut);
    check(c.state() == CarrierRxState::Locked, "locked before dropLock");
    c.dropLock();
    check(c.state() == CarrierRxState::Searching && c.lastLockLoss() == CarrierLockLoss::Requested, "dropLock() searches, reason Requested");
    c.process(s.x.data() + cut, s.x.size() - cut);
    check(c.state() == CarrierRxState::Locked && c.stats().acquisitions == 2 && c.stats().locks_lost == 1,
          "re-acquired at the next preamble");
    const Delivered dc = collect(c, pk.sent);
    check(dc.corrupt == 0 && dc.in_order && dc.ids.size() > 10, "packets resume, none corrupt");

    // reset(): as new.
    c.reset();
    check(c.state() == CarrierRxState::Searching && c.stats().frames == 0 && c.buffered() == 0 && !c.lastMode().valid,
          "reset() leaves a clean receiver");
    c.process(s.x.data(), s.x.size());
    const Delivered dd = collect(c, pk.sent);
    check(dd.ids == db.ids, "after reset() the same stream gives the same packets");

    // The 2 s cap: pushing 3 s with max_frames = 1 drops the oldest samples, which
    // is a hole in a locked stream.
    CarrierRx e(cfg);
    e.process(s.x.data(), cfg.ofdm.sample_rate * 3, 1);
    check(e.buffered() <= static_cast<size_t>(cfg.ofdm.sample_rate) * 2, "buffer capped at 2 s");
    check(e.lastLockLoss() == CarrierLockLoss::SamplesLost && e.stats().locks_lost == 1, "the cap is reported as SamplesLost");
}

// ---------------------------------------------------------------------------
// Loss points at the cell level (`--losspoints`)
// ---------------------------------------------------------------------------

// Diagnostic switches for --probe and --ofdmloss: GW_PROBE_OFF holds letters, p = phase
// tracker, t = fine timing, m = Wiener estimator off.
void probeFlags(CarrierLinkConfig& rc) {
    if (const char* f = std::getenv("GW_PROBE_OFF")) {
        if (std::strchr(f, 'p')) rc.phase_tracker = false;
        if (std::strchr(f, 't')) rc.fine_timing = false;
        if (std::strchr(f, 'm')) rc.use_mmse = false;
    }
}

// carrier_link_basic_test --probe <mode case 0..3> <Es/N0 dB> [seed]: one noisy run with the
// per-frame outcome printed. For finding where a mode stops decoding through OFDM.
int probe(int which, double esn0, uint32_t seed, double delay) {
    const std::vector<ModeCase> modes = modeCases();
    const ModeCase& mc = modes[static_cast<size_t>(which)];
    const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), mc.mode, mc.mode);
    CarrierTx tx(cfg);
    Packets pk(0x9B0BE000u + seed);
    const Sig s = transmit(tx, pk, 120);
    ComplexBuf x = fracDelay(s.x, delay);
    addNoise(x, sigma2For(cfg, esn0), seed);
    CarrierLinkConfig rc = cfg;
    probeFlags(rc);
    CarrierRx rx(rc);
    feedChunks(rx, x, 4800);
    const auto st = rx.stats();
    const auto frames = rx.takeFrames();
    std::string fl;
    for (size_t i = 0; i < frames.size(); ++i) {
        const auto& f = frames[i].link;
        if (f.codewords_ok < f.codewords || f.codewords == 0)
            fl += " " + std::to_string(i) + (f.pls_ok ? "" : "n");
    }
    std::printf("%s Es/N0 %.2f: acq %llu lost %llu, frames %llu, codewords %llu/%llu, pls failed %llu, window %.1f, snr est %.1f, first frame snr %.1f\n  bad frames:%s\n",
                mc.name, esn0, (unsigned long long)st.acquisitions, (unsigned long long)st.locks_lost,
                (unsigned long long)st.frames, (unsigned long long)st.codewords_ok, (unsigned long long)st.codewords,
                (unsigned long long)st.pls_failed, (double)rx.windowDelaySamples(), (double)rx.snrDb(),
                frames.empty() ? 0.0 : (double)frames[0].snr_db, fl.c_str());
    return 0;
}

// carrier_link_basic_test --ofdmloss: the same 1 % point measured through CarrierTx, noise,
// and CarrierRx (default plan, no other impairment, 0.5 dB steps from the cell-level
// point up, at least 400 codewords a point). The difference to the cell-level point is
// what the OFDM chain (channel estimate from the preamble, equalization) costs.
int measureOfdmLoss() {
    const std::vector<ModeCase> modes = modeCases();
    const double cell[4] = { kCell1.qpsk_half, kCell1.qam64_23, kCell1.bpsk_half_x4, kCell1.lowrate_bpsk_14 };
    for (size_t mi = 0; mi < modes.size(); ++mi) {
        const ModeCase& mc = modes[mi];
        const double cell1_db = cell[mi];
        const CarrierLinkConfig cfg = makeCfg(defaultOfdm(), mc.mode, mc.mode);
        const LinkFrameGeometry g = linkFrameGeometry(cfg.frame, mc.mode);
        const size_t frames = std::max<size_t>(60, (400 + g.codewords - 1) / g.codewords);
        CarrierTx tx(cfg);
        Packets pk(0x0FD30000u + mc.mode);
        const Sig s = transmit(tx, pk, frames);
        std::printf("%-18s mode %2u (%zu codewords a frame, %zu frames):", mc.name, (unsigned)mc.mode, g.codewords, frames);
        std::vector<std::pair<double, double>> pts;
        int quiet = 0;
        for (int k = 0; k < 24; ++k) {
            const double snr = cell1_db - 0.5 + 0.5 * k;
            ComplexBuf x = s.x;
            addNoise(x, sigma2For(cfg, snr), 0x0FD3u + static_cast<uint32_t>(k));
            CarrierLinkConfig rc = cfg;
            probeFlags(rc);
            CarrierRx rx(rc);
            feedChunks(rx, x, 4800);
            const auto st = rx.stats();
            const double loss = st.codewords ? 1.0 - static_cast<double>(st.codewords_ok) / static_cast<double>(st.codewords) : 1.0;
            std::printf(" %.2f:%.3f(%llu)", snr, loss, (unsigned long long)st.acquisitions);
            pts.emplace_back(snr, loss);
            if (loss <= 0.0) { if (++quiet >= 2) break; } else quiet = 0;
        }
        double at1 = std::nan("");
        for (size_t i = 1; i < pts.size(); ++i) {
            if (pts[i - 1].second > 0.01 && pts[i].second <= 0.01) {
                if (pts[i].second <= 0.0) { at1 = pts[i].first; break; }
                const double l0 = std::log10(pts[i - 1].second), l1 = std::log10(pts[i].second);
                at1 = pts[i - 1].first + (std::log10(0.01) - l0) / (l1 - l0) * (pts[i].first - pts[i - 1].first);
                break;
            }
        }
        std::printf("\n  -> 1 %% through OFDM at %.2f dB (cell level %.2f dB)\n", at1, mc.loss1_db);
    }
    return 0;
}

int measureLossPoints() {
    struct Item { const char* name; uint8_t mode; double start; };
    const Item items[] = {
        {"QPSK 1/2", static_cast<uint8_t>(findMode(Modulation::QPSK, FECRate::Rate_1_2, 1)), -2.0},
        {"64-QAM 2/3", static_cast<uint8_t>(findMode(Modulation::QAM64, FECRate::Rate_2_3, 1)), 9.0},
        {"BPSK 1/2 x4", static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_2, 4)), -11.0},
        {"LowRate BPSK 1/4", static_cast<uint8_t>(findMode(Modulation::BPSK, FECRate::Rate_1_4, 1, true)), -8.0},
    };
    std::printf("Es/N0 per cell at 1 %% codeword loss, 400 codewords a point, 0.25 dB steps, 8 PLS copies\n");
    for (const Item& it : items) {
        const OFDMParams o = defaultOfdm();
        CarrierLinkConfig cc = makeCarrierLinkConfig(o, it.mode, 0.100, 1.0);
        cc.frame.pls_copies = 8;
        const LinkFrameGeometry g = linkFrameGeometry(cc.frame, it.mode);
        if (!g.ok) { std::printf("  %s: geometry: %s\n", it.name, g.reason.c_str()); continue; }
        std::vector<std::pair<double, double>> pts;
        int quiet = 0;
        for (int k = 0; k < 60; ++k) {
            const double snr = it.start + 0.25 * k;
            LinkFrameEncoder enc(cc.frame);
            LinkFrameDecoder dec(cc.frame);
            LinkPacketizer pz;
            LinkDepacketizer dz;
            std::mt19937 rng(0x1055u + static_cast<uint32_t>(k));
            std::normal_distribution<float> nd(0.f, 1.f);
            const float var = static_cast<float>(std::pow(10.0, -snr / 10.0));
            const float sd = std::sqrt(var / 2.f);
            size_t cw = 0, ok = 0;
            uint8_t counter = 0;
            while (cw < 400) {
                // Packets to fill the frame.
                for (int i = 0; i < 4; ++i) {
                    std::vector<uint8_t> d(200); for (auto& b : d) b = static_cast<uint8_t>(rng());
                    pz.push(0, d.data(), d.size());
                }
                ComplexBuf cells;
                if (!enc.encodeFrame(it.mode, counter, pz, cells)) { std::printf("  %s: encode failed\n", it.name); break; }
                std::vector<float> nv(cells.size(), var);
                for (auto& c : cells) c += ComplexSample(sd * nd(rng), sd * nd(rng));
                const LinkFrameResult r = dec.decodeFrame(cells.data(), nv.data(), cells.size(), &it.mode, dz);
                cw += r.codewords; ok += r.codewords_ok;
                counter = static_cast<uint8_t>((counter + 1) & 63);
                LinkPacket sink; while (dz.pop(sink)) {}
                pz.clear();
            }
            const double loss = cw ? 1.0 - static_cast<double>(ok) / static_cast<double>(cw) : 1.0;
            pts.emplace_back(snr, loss);
            if (loss <= 0.0) { if (++quiet >= 2) break; } else quiet = 0;
        }
        double at1 = std::nan("");
        for (size_t i = 1; i < pts.size(); ++i) {
            if (pts[i - 1].second > 0.01 && pts[i].second <= 0.01) {
                if (pts[i].second <= 0.0) { at1 = pts[i].first; break; }
                const double l0 = std::log10(pts[i - 1].second), l1 = std::log10(pts[i].second);
                at1 = pts[i - 1].first + (std::log10(0.01) - l0) / (l1 - l0) * (pts[i].first - pts[i - 1].first);
                break;
            }
        }
        std::printf("  %-18s mode %2u: 1 %% at %.2f dB   (", it.name, (unsigned)it.mode, at1);
        for (auto& p : pts) std::printf(" %.2f:%.3f", p.first, p.second);
        std::printf(" )\n");
    }
    return 0;
}

// ---------------------------------------------------------------------------
// 11. Many short packets in one frame
// ---------------------------------------------------------------------------

void testManyPackets(const std::vector<ModeCase>& modes) {
    std::printf("=== 11: many short packets in one frame ===\n");
    struct Plan { const char* name; OFDMParams o; };
    const Plan plans[] = { {"default FFT 256", defaultOfdm()}, {"notched FFT 512", notchedOfdm()} };
    for (const Plan& pl : plans) {
        for (const ModeCase& mc : modes) {
            const CarrierLinkConfig cfg = makeCfg(pl.o, mc.mode, mc.mode);
            CarrierTx tx(cfg);
            Packets pk(0x5A110000u + mc.mode);
            // 4 to 6 bytes each (the 4-byte id plus up to two more), streams 0..6,
            // until one more would not fit: the whole queue is one frame's payload.
            // Packets cost 4 bytes of header and CRC on top of their data.
            const size_t capacity = tx.framePayloadBytes();
            size_t wire = 0;
            while (wire + 10 <= capacity) {
                LinkPacket p;
                p.stream = static_cast<uint8_t>(pk.rng() % 7);
                p.data.resize(4 + pk.rng() % 3);
                for (auto& b : p.data) b = static_cast<uint8_t>(pk.rng());
                const uint32_t id = static_cast<uint32_t>(pk.sent.size());
                std::memcpy(p.data.data(), &id, 4);
                if (!tx.push(p.stream, p.data.data(), p.data.size())) { check(false, "push refused"); return; }
                wire += p.data.size() + 4;
                pk.sent.push_back(std::move(p));
            }
            // A frame too small for 16 such packets (the old limit was 15) is not a case here.
            const size_t want_min = capacity >= 400 ? 40 : (capacity >= 160 ? 16 : 0);
            const size_t n_sent = pk.sent.size();
            Sig s;
            // One frame carries the whole queue: every packet is in that frame.
            tx.emitFrame(s.x);
            const bool one_frame = (tx.queuedBytes() == 0);
            for (int i = 0; i < 2; ++i) tx.emitFrame(s.x);
            CarrierRx rx(cfg);
            feedChunks(rx, s.x, 4800);
            const RxOut o = finish(rx, pk.sent);
            // Per stream the ids must be strictly increasing, and each id once.
            bool per_stream = true;
            std::vector<uint32_t> last(8, 0xFFFFFFFFu);
            std::vector<bool> seen(n_sent, false);
            bool once = true;
            for (uint32_t id : o.d.ids) {
                if (id >= n_sent || seen[id]) { once = false; continue; }
                seen[id] = true;
                const uint8_t st = pk.sent[id].stream;
                if (last[st] != 0xFFFFFFFFu && id <= last[st]) per_stream = false;
                last[st] = id;
            }
            char msg[256];
            std::snprintf(msg, sizeof msg, "%s, %s: %zu packets (%zu wire bytes) in one frame of %zu payload bytes, %zu back, %zu corrupt",
                          pl.name, mc.name, n_sent, wire, tx.framePayloadBytes(), o.d.ids.size(), o.d.corrupt);
            const bool ok = one_frame && n_sent >= want_min && wire <= capacity &&
                            o.d.ids.size() == n_sent && o.d.corrupt == 0 && once && per_stream && o.d.in_order;
            std::printf("  %s%s\n", ok ? "" : "[FAIL] ", msg);
            check(ok, msg);
        }
    }
}

const Section kSections[] = {
    {"clean", false, [](const Modes&) { testClean(); }},
    {"impairments", false, [](const Modes& modes) { testImpairments(modes); }},
    {"noise_modes", false, [](const Modes& modes) { testNoiseAllModes(modes); }},
    {"chunking", false, [](const Modes& modes) { testChunking(modes); }},
    {"controls", false, [](const Modes& modes) { testControls(modes); }},
    {"many_packets", false, [](const Modes& modes) { testManyPackets(modes); }},
};

} // namespace
} // namespace cltest

using namespace cltest;

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--losspoints") return measureLossPoints();
        if (argc == 2 && std::string(argv[1]) == "--ofdmloss") return measureOfdmLoss();
        if (argc >= 4 && std::string(argv[1]) == "--probe")
            return probe(std::atoi(argv[2]), std::atof(argv[3]), argc > 4 ? static_cast<uint32_t>(std::atoi(argv[4])) : 1u,
                         argc > 5 ? std::atof(argv[5]) : 0.0);
        return runProgram(argc, argv, "carrier_link_basic_test", "|--losspoints|--ofdmloss|--probe",
                          kSections, sizeof kSections / sizeof kSections[0]);
    } catch (const std::exception& e) {
        std::printf("EXCEPTION: %s\n", e.what());
        return 2;
    }
}
