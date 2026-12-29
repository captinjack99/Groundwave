// equalizer_hold_test: the demodulator can look at a symbol before it learns
// from it (previewSymbol) and can equalize one without learning from it
// (holdNextSymbol).
#include "alloc_counter.hpp"
#include "ofdm.hpp"
#include "types.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_fail = 0;
int g_checks = 0;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::printf("  FAIL: %s\n", what.c_str());
    }
}

struct Plan { const char* name; OFDMParams p; };

OFDMParams mk(uint16_t fft, uint32_t fs, uint32_t cps) {
    OFDMParams p;
    p.fft_size = fft;
    p.sample_rate = fs;
    p.cyclic_prefix = CyclicPrefix::CP_1_8;
    p.cp_samples = cps;
    p.target_bw_hz = 0.f;
    p.modulation = Modulation::QPSK;
    return p;
}

constexpr size_t kS = 40;   // symbols a frame

struct Channel {
    float noise = 0.01f;     // per-sample noise relative to the signal's rms
    float echo = 0.3f;       // one echo, three samples late
    float cfo_hz = 0.f;
};

// A preamble and `frames` frames of QPSK, through the channel.
struct Signal {
    OFDMParams p;
    size_t sym = 0, nd = 0;
    ComplexBuf pre;                   // the two long preamble symbols
    std::vector<ComplexBuf> syms;     // frames * kS symbols
    std::vector<ComplexBuf> sent;     // the data carriers of each

    Signal(const OFDMParams& params, size_t frames, const Channel& ch) : p(params) {
        OFDMModulator mod(p);
        sym = p.symbolLength();
        nd = mod.allocation().dataCount();
        std::mt19937 rng(1234);
        ComplexBuf tx = mod.generatePreamble(2);
        const size_t pre_len = tx.size();
        for (size_t f = 0; f < frames; ++f) {
            ComplexBuf in(kS * nd), out;
            const float a = std::sqrt(0.5f);
            for (auto& v : in)
                v = ComplexSample((rng() & 1u) ? a : -a, (rng() & 1u) ? a : -a);
            for (size_t s = 0; s < kS; ++s)
                sent.emplace_back(in.begin() + static_cast<ptrdiff_t>(s * nd),
                                  in.begin() + static_cast<ptrdiff_t>((s + 1) * nd));
            mod.beginFrame();
            mod.modulateSymbols(in.data(), in.size(), out);
            tx.insert(tx.end(), out.begin(), out.end());
        }
        double pw = 0.0;
        for (const auto& v : tx) pw += std::norm(v);
        const float rms = static_cast<float>(std::sqrt(pw / static_cast<double>(tx.size())));
        std::normal_distribution<float> g(0.f, 1.f);
        const float sd = ch.noise * rms * std::sqrt(0.5f);   // 0 without noise
        ComplexBuf rx(tx.size() + sym);
        for (size_t n = 0; n < tx.size(); ++n) {
            ComplexSample v = tx[n];
            if (n >= 3) v += ch.echo * tx[n - 3];
            const double ph = 2.0 * 3.141592653589793 * ch.cfo_hz * static_cast<double>(n) / p.sample_rate;
            v *= ComplexSample(std::polar(1.0, ph));
            const float re = sd * g(rng);
            const float im = sd * g(rng);
            rx[n] = v + ComplexSample(re, im);
        }
        // Every window opens half a cyclic prefix early, where a receiver
        // puts it and where the timing loop holds it.
        const size_t first = pre_len - p.cpLength() / 2;
        pre.assign(rx.begin() + static_cast<ptrdiff_t>(first - 2 * sym), rx.begin() + static_cast<ptrdiff_t>(first));
        for (size_t s = 0; s < frames * kS; ++s)
            syms.emplace_back(rx.begin() + static_cast<ptrdiff_t>(first + s * sym),
                              rx.begin() + static_cast<ptrdiff_t>(first + (s + 1) * sym));
    }
};

void allLoops(OFDMDemodulator& d) {
    d.enableMMSE();
    d.enablePhaseTracker();
    d.enableSROTracking(SROConfig());
    d.enableFineTiming(FineTimingConfig());
}

template <class V>
bool sameBytes(const V& a, const V& b) {
    return a.size() == b.size() &&
           (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(a[0])) == 0);
}

bool sameState(OFDMDemodulator& a, OFDMDemodulator& b) {
    return sameBytes(a.channelEstimate(), b.channelEstimate()) &&
           sameBytes(a.lastPilotValues(), b.lastPilotValues()) &&
           a.symbolIndex() == b.symbolIndex() &&
           a.trackedPhaseRad() == b.trackedPhaseRad() &&
           a.trackedFreqHz() == b.trackedFreqHz() &&
           a.clockRatePpm() == b.clockRatePpm() &&
           a.timingSlopeNorm() == b.timingSlopeNorm() &&
           a.windowOffsetSamples() == b.windowOffsetSamples() &&
           a.noiseVariance() == b.noiseVariance();
}

// |a - b| / |b| over all entries.
double relDiff(const ComplexBuf& a, const ComplexBuf& b) {
    double e = 0.0, r = 0.0;
    for (size_t i = 0; i < a.size() && i < b.size(); ++i) {
        e += std::norm(a[i] - b[i]);
        r += std::norm(b[i]);
    }
    return r > 0.0 ? std::sqrt(e / r) : 0.0;
}

// The estimate on the active carriers only.
ComplexBuf active(const OFDMDemodulator& d) {
    ComplexBuf out;
    for (size_t b : d.allocation().data_indices) out.push_back(d.channelEstimate()[b]);
    for (size_t b : d.allocation().pilot_indices) out.push_back(d.channelEstimate()[b]);
    return out;
}

// ---- A preview changes nothing -------------------------------------------
void testPreviewChangesNothing(const Plan& pl, bool loops, bool pooled) {
    const std::string tag = std::string(pl.name) + (loops ? ", all loops" : ", plain") +
                            (pooled ? ", pooled" : "");
    Channel ch;
    ch.cfo_hz = 3.f;
    ch.noise = pooled ? 0.4f : 0.03f;
    if (pooled) ch.echo = 0.1f;
    const Signal sig(pl.p, 5, ch);
    OFDMDemodulator a(pl.p), b(pl.p);
    if (loops) { allLoops(a); allLoops(b); }
    check(a.processPreamble(sig.pre) && b.processPreamble(sig.pre), tag + ": preamble");
    ComplexBuf ea, eb, pv;
    std::vector<float> pnv;
    size_t same = 0, pooled_frames = 0;
    for (size_t f = 0; f < 5; ++f) {
        if (f == 3) {
            a.processPreamble(sig.pre, PreambleUse::Refresh);
            b.processPreamble(sig.pre, PreambleUse::Refresh);
        }
        if (pooled) { a.beginFrameCapture(kS); b.beginFrameCapture(kS); }
        a.beginFrame();
        b.beginFrame();
        for (size_t s = 0; s < kS; ++s) {
            const ComplexBuf& x = sig.syms[f * kS + s];
            b.previewSymbol(x, pv, pnv);
            if (s % 7 == 0) b.previewSymbol(x, pv, pnv);
            a.demodulate(x, ea);
            b.demodulate(x, eb);
            if (sameBytes(ea, eb) && sameState(a, b)) ++same;
        }
        if (pooled) {
            ComplexBuf ca, cb;
            std::vector<float> na, nb;
            const bool ra = a.poolFrame(ca, na);
            const bool rb = b.poolFrame(cb, nb);
            check(ra == rb && sameBytes(ca, cb) && sameBytes(na, nb), tag + ": pooled frame identical");
            if (ra) ++pooled_frames;
            a.endFrameCapture();
            b.endFrameCapture();
        }
        check(a.takeTimingCorrection() == b.takeTimingCorrection(), tag + ": timing correction");
    }
    check(same == 5 * kS, tag + ": " + std::to_string(same) + " of 200 symbols identical");
    if (pooled) check(pooled_frames > 0, tag + ": no frame was pooled");
}

// ---- A preview allocates nothing after the first ----------------------------
// Both estimates a captured frame can use (the preamble's before the first
// pooled frame, the pooled one after) and the per-symbol estimate.
void testPreviewAllocations(const Plan& pl) {
    Channel ch;
    ch.noise = 0.4f;
    ch.echo = 0.1f;
    const Signal sig(pl.p, 3, ch);
    for (int first_captured = 0; first_captured < 2; ++first_captured) {
        OFDMDemodulator d(pl.p);
        allLoops(d);
        // With a sign source set in the second pass: the signs the signal was
        // made with, so that frames still pool.
        if (first_captured)
            d.setPilotSignSource([al = d.allocation()](uint32_t s, std::vector<float>& out) { pilotPolarities(al, s, out); });
        const std::string tag = std::string(pl.name) + (first_captured ? ", first call captured" : ", first call plain");
        check(d.processPreamble(sig.pre), tag + ": preamble");
        ComplexBuf pv, eq;
        std::vector<float> nv;
        pv.reserve(d.allocation().dataCount());
        nv.reserve(d.allocation().dataCount());
        long first = -1, later = 0;
        size_t calls = 0, pooled = 0;
        const auto preview = [&](const ComplexBuf& x) {
            g_allocs = 0;
            g_count_allocs = true;
            d.previewSymbol(x, pv, nv);
            g_count_allocs = false;
            if (first < 0) first = g_allocs;
            else later += g_allocs;
            ++calls;
        };
        for (size_t f = 0; f < 3; ++f) {
            const bool captured = first_captured ? f != 2 : f != 0;
            if (captured) d.beginFrameCapture(kS);
            d.beginFrame();
            for (size_t s = 0; s < kS; ++s) {
                preview(sig.syms[f * kS + s]);
                d.demodulate(sig.syms[f * kS + s], eq);
            }
            if (captured) {
                ComplexBuf c;
                std::vector<float> n;
                if (d.poolFrame(c, n)) ++pooled;
                d.endFrameCapture();
            }
        }
        std::printf("  %s: preview allocations, first call %ld, %zu later calls %ld\n", tag.c_str(), first, calls - 1, later);
        check(pooled > 0, tag + ": a frame was pooled");
        check(first > 0, tag + ": control, the first call is seen to allocate");
        check(later == 0, tag + ": no allocation after the first call");
    }
}

// ---- What a preview returns -----------------------------------------------
void testPreviewValues(const Plan& pl) {
    const std::string tag = pl.name;
    Channel ch;
    ch.cfo_hz = 2.f;
    const Signal sig(pl.p, 1, ch);
    OFDMDemodulator d(pl.p);
    d.processPreamble(sig.pre);
    d.beginFrame();
    ComplexBuf eq, pv;
    std::vector<float> nv;
    double worst = 0.0, plain = 0.0;
    for (size_t s = 0; s < 10; ++s) {
        check(d.previewSymbol(sig.syms[s], pv, nv), tag + ": preview accepted");
        d.demodulate(sig.syms[s], eq);
        worst = std::max(worst, relDiff(pv, sig.sent[s]));
        plain = std::max(plain, relDiff(eq, sig.sent[s]));
    }
    check(worst < 1.2 * plain + 0.02, tag + ": preview error " + std::to_string(worst) +
                                          " against demodulate's " + std::to_string(plain));
    check(nv.size() == sig.nd && nv[0] > 0.f, tag + ": preview variances");
    const ComplexBuf zero(sig.sym, ComplexSample(0.f, 0.f));
    d.previewSymbol(zero, pv, nv);
    double p = 0.0;
    for (const auto& v : pv) p += std::norm(v);
    check(p == 0.0, tag + ": an empty symbol previews as empty");
    const ComplexBuf short_buf(sig.sym - 1);
    check(!d.previewSymbol(short_buf, pv, nv), tag + ": a short buffer is refused");

    // In a pooled frame the estimate is the pooled one, which at low SNR is
    // closer to the channel than the per-symbol one.
    Channel low;
    low.noise = 0.4f;
    low.echo = 0.1f;
    const Signal ls(pl.p, 2, low);
    OFDMDemodulator a(pl.p), b(pl.p);
    a.processPreamble(ls.pre, PreambleUse::Acquire, 2, true);
    b.processPreamble(ls.pre, PreambleUse::Acquire, 2, true);
    double per = 0.0, pool = 0.0;
    ComplexBuf cells, pa;
    std::vector<float> cnv;
    for (size_t f = 0; f < 2; ++f) {
        a.beginFrame();
        b.beginFrame();
        b.beginFrameCapture(kS);
        for (size_t s = 0; s < kS; ++s) {
            const size_t k = f * kS + s;
            a.previewSymbol(ls.syms[k], pa, nv);
            b.previewSymbol(ls.syms[k], pv, nv);
            a.demodulate(ls.syms[k], eq);
            b.demodulate(ls.syms[k], eq);
            if (f == 1) {
                per += std::pow(relDiff(pa, ls.sent[k]), 2);
                pool += std::pow(relDiff(pv, ls.sent[k]), 2);
            }
        }
        check(b.poolFrame(cells, cnv), tag + ": low SNR frame pooled");
        b.endFrameCapture();
    }
    check(pool < 0.95 * per, tag + ": pooled preview error " + std::to_string(pool) +
                                 " against per-symbol " + std::to_string(per));
}

// ---- Held symbols leave the estimate and the loops alone ------------------
void testHeldEstimate(const Plan& pl, bool loops) {
    const std::string tag = std::string(pl.name) + (loops ? ", all loops" : ", plain");
    Channel ch;
    ch.cfo_hz = 2.f;
    const Signal sig(pl.p, 1, ch);
    const ComplexBuf zero(sig.sym, ComplexSample(0.f, 0.f));
    for (int hold = 1; hold >= 0; --hold) {
        OFDMDemodulator d(pl.p);
        if (loops) allLoops(d);
        d.processPreamble(sig.pre);
        d.beginFrame();
        ComplexBuf eq;
        for (size_t s = 0; s < 20; ++s) d.demodulate(sig.syms[s], eq);
        d.takeTimingCorrection();
        const ComplexBuf before = active(d);
        const float freq = d.trackedFreqHz();
        const float rate = d.clockRatePpm();
        const float window = d.windowOffsetSamples();
        const uint32_t index = d.symbolIndex();
        float disc_nv = 0.f;
        for (size_t s = 0; s < 6; ++s) {
            if (hold) d.holdNextSymbol();
            d.demodulate(zero, eq);
            disc_nv = std::max(disc_nv, d.discontinuityNoiseVariance());
        }
        const double moved = relDiff(active(d), before);
        if (!hold) {
            check(moved > 0.2, tag + ": control: unheld empty symbols move the estimate, got " +
                                   std::to_string(moved));
            continue;
        }
        check(moved < 0.01, tag + ": estimate after six held symbols moved " + std::to_string(moved));
        check(disc_nv == 0.f, tag + ": a held symbol raises no variance");
        check(d.trackedFreqHz() == freq, tag + ": phase loop frequency held");
        check(d.clockRatePpm() == rate, tag + ": clock rate held");
        check(d.windowOffsetSamples() == window, tag + ": window reading held");
        check(d.takeTimingCorrection() == 0, tag + ": no timing correction from held symbols");
        check(d.symbolIndex() == index + 6, tag + ": held symbols are counted");
        // The hold ends with the symbol it was asked for.
        d.setSymbolIndex(26);
        d.demodulate(sig.syms[26], eq);
        check(relDiff(eq, sig.sent[26]) < 0.15, tag + ": first symbol after the hold, error " +
                                                    std::to_string(relDiff(eq, sig.sent[26])));
    }

    // A symbol that is also marked is treated as marked.
    OFDMDemodulator d(pl.p);
    d.processPreamble(sig.pre);
    ComplexBuf eq;
    d.holdNextSymbol();
    d.markDiscontinuity();
    d.demodulate(zero, eq);
    check(d.discontinuityNoiseVariance() > 0.f, tag + ": marked and held reports the marked noise");

    // The decision-directed update takes nothing from a held symbol either.
    OFDMDemodulator q(pl.p);
    q.setPersistentDD(true);
    q.processPreamble(sig.pre);
    std::vector<float> llr;
    for (size_t s = 0; s < 10; ++s) q.demodulateSoftDD(sig.syms[s], llr, 0.01f, false);
    const ComplexBuf before = active(q);
    for (size_t s = 10; s < 16; ++s) {
        q.holdNextSymbol();
        q.demodulateSoftDD(sig.syms[s], llr, 0.01f, false);
    }
    check(sameBytes(active(q), before), tag + ": decision-directed estimate held");
}

// ---- The clock rate after a hold counts the held symbols -------------------
void testRateAfterHold() {
    const OFDMParams p = mk(256, 48000, 0);
    Channel ch;
    ch.noise = 0.f;
    ch.echo = 0.f;
    const Signal sig(p, 1, ch);
    float step[2] = {0.f, 0.f};
    for (int hold = 0; hold < 2; ++hold) {
        OFDMDemodulator d(p);
        d.enableSROTracking(SROConfig());
        d.processPreamble(sig.pre);
        ComplexBuf eq;
        for (size_t s = 0; s < 30; ++s) {
            if (hold && s >= 10) d.holdNextSymbol();
            d.demodulate(sig.syms[s], eq);
        }
        const float before = d.clockRatePpm();
        // One sample early: the window position has stepped by one.
        ComplexBuf late(sig.syms[29].end() - 1, sig.syms[29].end());
        late.insert(late.end(), sig.syms[30].begin(), sig.syms[30].end() - 1);
        d.demodulate(late, eq);
        step[hold] = d.clockRatePpm() - 0.95f * before;
    }
    const float ratio = step[1] != 0.f ? step[0] / step[1] : 0.f;
    check(std::fabs(ratio - 21.f) < 1.f,
          "a drift seen after 20 held symbols reads 1/21 as fast, ratio " + std::to_string(ratio));
}

// ---- A pooled frame leaves held symbols out --------------------------------
void testPooled(const Plan& pl) {
    const std::string tag = pl.name;
    Channel ch;
    ch.noise = 0.4f;
    ch.echo = 0.1f;
    const Signal sig(pl.p, 1, ch);
    const ComplexBuf zero(sig.sym, ComplexSample(0.f, 0.f));
    auto dropped = [](size_t s) { return s >= 17 && s < 23; };

    OFDMDemodulator held(pl.p), without(pl.p);
    held.processPreamble(sig.pre, PreambleUse::Acquire, 2, true);
    without.processPreamble(sig.pre, PreambleUse::Acquire, 2, true);
    held.beginFrameCapture(kS);
    without.beginFrameCapture(kS);
    ComplexBuf eq;
    for (size_t s = 0; s < kS; ++s) {
        if (dropped(s)) {
            held.holdNextSymbol();
            held.demodulate(zero, eq);
        } else {
            held.demodulate(sig.syms[s], eq);
            without.setSymbolIndex(static_cast<uint32_t>(s));
            without.demodulate(sig.syms[s], eq);
        }
    }
    ComplexBuf ch_h, ch_w;
    std::vector<float> nv_h, nv_w;
    check(held.poolFrame(ch_h, nv_h), tag + ": frame with held symbols pooled");
    check(without.poolFrame(ch_w, nv_w), tag + ": frame without them pooled");
    if (ch_h.size() != kS * sig.nd || ch_w.size() != (kS - 6) * sig.nd) {
        check(false, tag + ": pooled sizes");
        return;
    }
    ComplexBuf kept;
    for (size_t s = 0; s < kS; ++s)
        if (!dropped(s))
            kept.insert(kept.end(), ch_h.begin() + static_cast<ptrdiff_t>(s * sig.nd),
                        ch_h.begin() + static_cast<ptrdiff_t>((s + 1) * sig.nd));
    const double diff = relDiff(kept, ch_w);
    check(diff < 0.02, tag + ": pooled gain against the frame without them, " + std::to_string(diff));
    bool flat = true;
    for (size_t s = 0; s < kS; ++s)
        for (size_t i = 0; i < sig.nd; ++i)
            if (nv_h[s * sig.nd + i] != nv_h[i]) flat = false;
    check(flat, tag + ": held symbols' pooled variances are not raised");

    // Every symbol held: no estimate, and pooling is not blocked by it.
    held.beginFrameCapture(kS);
    for (size_t s = 0; s < kS; ++s) {
        held.holdNextSymbol();
        held.demodulate(zero, eq);
    }
    check(!held.poolFrame(ch_h, nv_h), tag + ": a frame held whole is not pooled");
    check(held.pooledFrameWanted(100.f), tag + ": and pooling stays on");
    held.endFrameCapture();
}

// ---- The pooled gain of an old frame is not previewed over -----------------

// Mean power of the preview cells of one symbol: near 1 over an estimate of the
// right level.
double previewPower(OFDMDemodulator& d, const ComplexBuf& x) {
    ComplexBuf cells;
    std::vector<float> nv;
    d.previewSymbol(x, cells, nv);
    double p = 0.0;
    for (const auto& v : cells) p += std::norm(v);
    return cells.empty() ? 0.0 : p / static_cast<double>(cells.size());
}

// One frame captured and demodulated; true when it was pooled.
bool pooledFrame(OFDMDemodulator& d, const Signal& sig, bool hold_all = false) {
    ComplexBuf eq, cells;
    std::vector<float> nv;
    d.beginFrameCapture(kS);
    d.beginFrame();
    for (size_t s = 0; s < kS; ++s) {
        if (hold_all) d.holdNextSymbol();
        d.demodulate(sig.syms[s], eq);
    }
    const bool ok = d.poolFrame(cells, nv);
    d.endFrameCapture();
    return ok;
}

Signal atLevel(Signal s, float level) {
    for (auto& v : s.pre) v *= level;
    for (auto& x : s.syms)
        for (auto& v : x) v *= level;
    return s;
}

void testPooledGainAge(const Plan& pl) {
    const std::string tag = pl.name;
    Channel ch;
    ch.noise = 0.4f;
    ch.echo = 0.1f;
    const Signal loud(pl.p, 1, ch);
    const Signal quiet = atLevel(loud, 0.5f);   // 6 dB down: over the old gain its cells read 0.25

    // How the frame after the preamble of the lower level is previewed.
    enum Between { Nothing, Refused, NotPooled, Restart };
    const auto run = [&](Between b) {
        OFDMDemodulator d(pl.p);
        d.processPreamble(loud.pre);
        check(pooledFrame(d, loud), tag + ": the first frame is pooled");
        if (b == NotPooled) {
            ComplexBuf eq;
            d.beginFrame();
            for (size_t s = 0; s < kS; ++s) d.demodulate(loud.syms[s], eq);
        }
        d.processPreamble(quiet.pre, PreambleUse::Refresh);
        if (b == Refused) check(!pooledFrame(d, quiet, true), tag + ": a frame held whole is not pooled");
        if (b == Restart) d.restartEstimate();
        d.beginFrameCapture(kS);
        d.beginFrame();
        return previewPower(d, quiet.syms[0]);
    };
    const double kept = run(Nothing), refused = run(Refused), skipped = run(NotPooled), restarted = run(Restart);
    // The same preview from a demodulator that has seen the quiet preamble only.
    OFDMDemodulator only(pl.p);
    only.processPreamble(quiet.pre);
    only.beginFrameCapture(kS);
    only.beginFrame();
    const double ref = previewPower(only, quiet.syms[0]);
    const auto dropped = [&](double p) { return std::fabs(p / ref - 1.0) < 0.02; };
    // Control: straight after a pooled frame the preamble leaves its gain in use.
    check(kept < 0.4 * ref, tag + ": after a pooled frame the pooled gain is previewed over, power " + std::to_string(kept));
    check(dropped(refused), tag + ": a refused frame drops the pooled gain, power " + std::to_string(refused));
    check(dropped(skipped),
          tag + ": a preamble after a frame not pooled drops the gain, power " + std::to_string(skipped));
    check(dropped(restarted),
          tag + ": restartEstimate drops the pooled gain, power " + std::to_string(restarted));

    // A new lock drops it too.
    OFDMDemodulator d(pl.p);
    d.processPreamble(loud.pre);
    check(pooledFrame(d, loud), tag + ": pooled before the new lock");
    d.processPreamble(quiet.pre, PreambleUse::Acquire);
    d.beginFrameCapture(kS);
    d.beginFrame();
    const double fresh = previewPower(d, quiet.syms[0]);
    check(dropped(fresh), tag + ": a new lock drops the pooled gain, power " + std::to_string(fresh));
    std::printf("  %s: preview power %.4f from the preamble alone, %.4f over the old pooled gain, %.4f %.4f %.4f %.4f once dropped\n",
                pl.name, ref, kept, refused, skipped, restarted, fresh);
}

// ---- A preview follows a window move ---------------------------------------
// Symbol s of the signal through a window `n` samples later.
ComplexBuf later(const Signal& sig, size_t s, size_t n) {
    ComplexBuf x(sig.syms[s].begin() + static_cast<ptrdiff_t>(n), sig.syms[s].end());
    x.insert(x.end(), sig.syms[s + 1].begin(), sig.syms[s + 1].begin() + static_cast<ptrdiff_t>(n));
    return x;
}

double previewError(OFDMDemodulator& d, const ComplexBuf& x, const ComplexBuf& sent) {
    ComplexBuf cells;
    std::vector<float> nv;
    d.previewSymbol(x, cells, nv);
    return relDiff(cells, sent);
}

void testPreviewWindowMove(const Plan& pl) {
    const std::string tag = pl.name;
    Channel ch;
    ch.noise = 0.4f;
    ch.echo = 0.1f;
    const Signal sig(pl.p, 1, ch);
    for (const bool pooled : {false, true}) {
        const std::string what = tag + (pooled ? ", pooled gain" : ", preamble estimate");
        OFDMDemodulator d(pl.p);
        d.processPreamble(sig.pre);
        if (pooled) check(pooledFrame(d, sig), what + ": frame pooled");
        d.beginFrameCapture(kS);
        d.beginFrame();
        d.notifyWindowShift(3);
        const double e = previewError(d, later(sig, 0, 3), sig.sent[0]);
        check(e < 0.7, what + ": preview after a window move, error " + std::to_string(e));
        // Control: the same samples without the notice do not read.
        d.notifyWindowShift(-3);
        const double wrong = previewError(d, later(sig, 0, 3), sig.sent[0]);
        check(wrong > 1.0, what + ": control, a move not notified, error " + std::to_string(wrong));
    }

    // Outside a pooled frame the estimate is the per-symbol one; inside, before
    // there is a pooled gain, it is the preamble's, whatever the per-symbol
    // estimate has moved to since.
    Channel other = ch;
    other.echo = -0.6f;
    const Signal moved(pl.p, 1, other);
    OFDMDemodulator d(pl.p);
    d.processPreamble(sig.pre);
    ComplexBuf eq;
    d.beginFrame();
    for (size_t s = 0; s < 20; ++s) d.demodulate(moved.syms[s], eq);
    const double per_symbol = previewError(d, sig.syms[0], sig.sent[0]);
    d.beginFrameCapture(kS);
    d.beginFrame();
    const double preamble = previewError(d, sig.syms[0], sig.sent[0]);
    check(preamble < 0.7 && per_symbol > 1.5 * preamble, tag + ": a preview in a captured frame uses the preamble's estimate (" +
                                                   std::to_string(preamble) + " against " + std::to_string(per_symbol) + ")");
}

// ---- A held symbol moves no loop -------------------------------------------
void testHeldLoops(const Plan& pl) {
    const std::string tag = pl.name;
    Channel ch;
    ch.cfo_hz = 2.f;
    const Signal sig(pl.p, 1, ch);
    ComplexBuf eq;

    // The phase loop coasts: what the held symbol holds does not matter.
    OFDMDemodulator a(pl.p), b(pl.p);
    for (OFDMDemodulator* d : {&a, &b}) {
        allLoops(*d);
        d->processPreamble(sig.pre);
        d->beginFrame();
        for (size_t s = 0; s < 20; ++s) d->demodulate(sig.syms[s], eq);
    }
    ComplexBuf turned = sig.syms[20];
    for (auto& v : turned) v *= ComplexSample(std::polar(1.0, 1.0));
    a.holdNextSymbol();
    a.demodulate(turned, eq);
    b.holdNextSymbol();
    b.demodulate(sig.syms[20], eq);
    check(a.trackedPhaseRad() == b.trackedPhaseRad() && a.trackedFreqHz() == b.trackedFreqHz(),
          tag + ": a held symbol's phase does not reach the loop");
    ComplexBuf ea, eb;
    a.demodulate(sig.syms[21], ea);
    b.demodulate(sig.syms[21], eb);
    check(sameBytes(ea, eb), tag + ": the symbol after it is the same either way");

    // Fine timing: with a correction half made, held symbols add nothing to it.
    int correction[2] = {0, 0};
    float reading = 0.f;
    for (int hold = 0; hold < 2; ++hold) {
        OFDMDemodulator d(pl.p);
        allLoops(d);
        d.processPreamble(sig.pre);
        d.beginFrame();
        for (size_t s = 0; s < 20; ++s) d.demodulate(sig.syms[s], eq);
        d.takeTimingCorrection();
        d.demodulate(later(sig, 20, 1), eq);
        reading = std::fabs(d.windowOffsetSamples());
        if (hold)
            for (size_t s = 21; s < 31; ++s) {
                d.holdNextSymbol();
                d.demodulate(sig.syms[s], eq);
            }
        correction[hold] = d.takeTimingCorrection();
    }
    check(reading > 0.6f && correction[1] == correction[0],
          tag + ": timing correction " + std::to_string(correction[0]) + " before, " + std::to_string(correction[1]) +
              " after ten held symbols, window reading " + std::to_string(reading));
}

// ---- restartEstimate takes the next symbol as it is ------------------------
void testRestartEstimate(const Plan& pl) {
    const std::string tag = pl.name;
    Channel ch;
    ch.noise = 0.01f;
    const Signal sig(pl.p, 1, ch);
    Signal moved = sig;   // the same channel, its phase stepped by 1.5 rad
    for (auto& x : moved.syms)
        for (auto& v : x) v *= ComplexSample(std::polar(0.5, 1.5));
    const ComplexBuf zero(sig.sym, ComplexSample(0.f, 0.f));
    for (const bool wiener : {false, true}) {
        const std::string what = tag + (wiener ? ", Wiener" : ", plain");
        double err[3] = {};
        for (int mode = 0; mode < 3; ++mode) {   // as it is, restarted, restarted and then one held
            OFDMDemodulator d(pl.p);
            if (wiener) d.enableMMSE();
            d.processPreamble(sig.pre);
            ComplexBuf eq;
            d.beginFrame();
            for (size_t s = 0; s < 20; ++s) d.demodulate(sig.syms[s], eq);
            if (mode > 0) d.restartEstimate();
            if (mode == 2) {
                d.holdNextSymbol();
                d.demodulate(zero, eq);
                d.setSymbolIndex(20);
            }
            d.demodulate(moved.syms[20], eq);
            err[mode] = relDiff(eq, moved.sent[20]);
            check(d.discontinuityNoiseVariance() == 0.f, what + ": no noise variance is raised");
        }
        check(err[1] < 0.6 * err[0], what + ": the first symbol of a changed channel, error " +
                                         std::to_string(err[0]) + " as it is, " + std::to_string(err[1]) + " restarted");
        check(std::fabs(err[2] - err[1]) < 0.02, what + ": a held symbol leaves the restart for the next one, " +
                                                     std::to_string(err[2]));
    }
}

// ---- Cost ------------------------------------------------------------------
void reportCost(const Plan& pl) {
    Channel ch;
    const Signal sig(pl.p, 1, ch);
    OFDMDemodulator d(pl.p);
    allLoops(d);
    d.processPreamble(sig.pre);
    using clock = std::chrono::steady_clock;
    ComplexBuf eq, pv;
    std::vector<float> nv;
    double tp = 0.0, td = 0.0;
    const size_t reps = 200;
    for (size_t r = 0; r < reps; ++r) {
        const auto t0 = clock::now();
        for (size_t s = 0; s < kS; ++s) d.previewSymbol(sig.syms[s], pv, nv);
        const auto t1 = clock::now();
        for (size_t s = 0; s < kS; ++s) d.demodulate(sig.syms[s], eq);
        const auto t2 = clock::now();
        tp += std::chrono::duration<double>(t1 - t0).count();
        td += std::chrono::duration<double>(t2 - t1).count();
    }
    const double n = static_cast<double>(reps * kS);
    std::printf("cost, %s: preview %.3f us, demodulate %.3f us, ratio %.2f\n",
                pl.name, tp / n * 1e6, td / n * 1e6, tp / td);
}

}  // namespace

int main() {
    const Plan plans[] = {{"FFT 64 at 12 kHz", mk(64, 12000, 8)},
                          {"FFT 256 at 48 kHz", mk(256, 48000, 0)}};
    for (const Plan& pl : plans) {
        for (int loops = 0; loops < 2; ++loops) {
            testPreviewChangesNothing(pl, loops != 0, false);
            testPreviewChangesNothing(pl, loops != 0, true);
            testHeldEstimate(pl, loops != 0);
        }
        testPreviewValues(pl);
        testPreviewAllocations(pl);
        testPooled(pl);
        testPooledGainAge(pl);
        testPreviewWindowMove(pl);
        testHeldLoops(pl);
        testRestartEstimate(pl);
        reportCost(pl);
    }
    testRateAfterHold();
    std::printf("equalizer_hold_test: %d of %d checks failed\n", g_fail, g_checks);
    return g_fail ? 1 : 0;
}
