// Layered modes: the streams, the loss points of both layers, the confidence of
// the weak one, mode changes, padding, impulses, and the pinned values.
//
//   air_layered_test clean <plan> | loss <mode> | apart | confidence |
//                    changes | misc
//
// GW_LAYERED_DEEP=1 runs the deeper settings (more starts, words, and seconds).
#include "air_stream.hpp"
#include "layer_cells.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int failures = 0;
bool deep = false;

void check(bool ok, const std::string& what) {
    if (!ok) { std::printf("FAIL: %s\n", what.c_str()); ++failures; }
}

const AirPlan kPlans[4] = {{64, 8, 12000, 45}, {128, 16, 24000, 97}, {256, 32, 48000, 197}, {1024, 128, 48000, 790}};
const char* const kPlanNames[4] = {"FFT64", "FFT128", "FFT256", "FFT1024"};

AirStreamConfig config(const AirPlan& p, uint8_t mode) {
    AirStreamConfig c;
    c.plan = p;
    c.mode = mode;
    return c;
}

struct Noise {
    std::mt19937 gen;
    std::normal_distribution<float> nd{0.f, 1.f};
    explicit Noise(uint32_t seed) : gen(seed) {}
    float add(ComplexBuf& y, double esn0_db) {
        const float n0 = static_cast<float>(std::pow(10.0, -esn0_db / 10.0));
        const float sd = std::sqrt(n0 / 2.f);
        for (auto& z : y) z += ComplexSample(sd * nd(gen), sd * nd(gen));
        return n0;
    }
};

/** Numbered packets of 40 bytes with flags counting through all four values. */
struct Feed {
    uint32_t next = 0;
    void fill(LinkPacketizer& q, uint8_t tag, size_t upto, bool layered) {
        while (q.queuedBytes() < upto) {
            uint8_t d[40];
            for (size_t i = 0; i < sizeof d; ++i) d[i] = static_cast<uint8_t>(next * 7 + i + tag);
            std::memcpy(d, &next, 4);
            q.push(tag, d, sizeof d, static_cast<uint8_t>(next % (layered ? 4 : 3)));
            ++next;
        }
    }
};

/** Takes the packets and counts those that are wrong. */
struct Sink {
    LinkDepacketizer rx;
    size_t packets = 0, bad = 0, gaps = 0;
    int64_t last = -1;
    void take(uint8_t tag, uint8_t layer, bool layered) {
        LinkPacket p;
        while (rx.pop(p)) {
            uint32_t n = 0;
            bool ok = p.data.size() == 40 && p.stream == tag && p.layer == layer;
            if (ok) {
                std::memcpy(&n, p.data.data(), 4);
                for (size_t i = 4; i < p.data.size(); ++i) ok = ok && p.data[i] == static_cast<uint8_t>(n * 7 + i + tag);
                ok = ok && p.flags == n % (layered ? 4 : 3) && static_cast<int64_t>(n) > last;
                if (last >= 0 && static_cast<int64_t>(n) != last + 1) ++gaps;
                last = n;
            }
            if (!ok) ++bad;
            ++packets;
        }
    }
};

// -------------------------------------------------------------------------
// Every layered mode through the streams without noise
// -------------------------------------------------------------------------
void testClean(int plan_index) {
    const AirPlan& plan = kPlans[plan_index];
    const std::vector<uint32_t> starts = deep ? std::vector<uint32_t>{0, 1, 37, 63} : std::vector<uint32_t>{0, 37};
    for (uint8_t mode = 52; mode < 64; ++mode)
        for (size_t si = 0; si < starts.size(); ++si) {
            const uint32_t f0 = starts[si];
            const std::string tag = std::string(kPlanNames[plan_index]) + " mode " + std::to_string(mode) +
                                    " start " + std::to_string(f0);
            AirLayeredEncoder enc(config(plan, mode));
            AirLayeredDecoder dec(config(plan, mode));
            check(enc.ok() && dec.ok(), tag + ": built: " + enc.reason() + dec.reason());
            if (!enc.ok() || !dec.ok() || !enc.start(0, f0)) continue;
            const size_t n = static_cast<size_t>(enc.frame().cells_per_frame);
            ComplexBuf y(n);
            const std::vector<float> nv(n, 1e-3f);
            LinkPacketizer qs, qw;
            Feed fs, fw;
            Sink ss, sw;
            for (uint64_t A = f0; A < f0 + 2 * kAirSuperframeFrames; ++A) {
                fs.fill(qs, 1, 6000, true);
                fw.fill(qw, 2, 6000, true);
                if (!enc.emitFrame(A / 64, static_cast<uint32_t>(A % 64), qs, qw, y.data())) { check(false, tag + ": emit"); break; }
                dec.feedFrame(A / 64, static_cast<uint32_t>(A % 64), y.data(), nv.data(), ss.rx, sw.rx);
                ss.take(1, 0, true);
                sw.take(2, 1, true);
            }
            const AirStreamDecoderStats &h = dec.strongStats(), &w = dec.weakStats();
            check(h.decoded > 0 && h.failed == 0 && h.lost == 0, tag + ": no strong word lost");
            check(w.decoded > 0 && w.failed == 0 && w.lost == 0, tag + ": no weak word lost");
            check(ss.packets > 0 && sw.packets > 0 && ss.bad == 0 && sw.bad == 0 && ss.gaps == 0 && sw.gaps == 0 &&
                  ss.rx.stats().packet_crc_failures == 0 && sw.rx.stats().packet_crc_failures == 0,
                  tag + ": every packet of both layers with its flags, none missing");
        }
}

// -------------------------------------------------------------------------
// Loss points of the two layers, on the codec
// -------------------------------------------------------------------------
double layerFer(uint8_t mode, bool weak, double esn0_db, int words) {
    const LinkMode& m = *linkMode(mode);
    AirCodewordCodec hp(m.hp_mode), lp(m.lp_mode, airWeakLayerSeed(kAirDefaultInterleaverSeed));
    const AirCwShape sh = hp.shape(0), sl = lp.shape(0);
    const size_t n = static_cast<size_t>(std::max(sh.cells, sl.cells));
    const AirCodewordCodec& own = weak ? lp : hp;
    const AirCwShape& os = weak ? sl : sh;
    Noise noise(static_cast<uint32_t>(1000 + mode * 2 + (weak ? 1 : 0)));
    std::vector<uint8_t> ch(static_cast<size_t>(sh.container_bytes)), cl(static_cast<size_t>(sl.container_bytes));
    std::vector<uint8_t> out(static_cast<size_t>(os.container_bytes));
    ComplexBuf x(n), vh(n), vl(n);
    int bad = 0;
    for (int w = 0; w < words; ++w) {
        for (auto* c : {&ch, &cl}) {
            for (auto& b : *c) b = static_cast<uint8_t>(noise.gen());
            linkContainerSeal(c->data(), c->size(), kLinkNoPointer, 0);
        }
        // Two codewords' cells; a shorter word's tail keeps the previous cells.
        hp.encode(sh, ch.data(), 0, static_cast<uint16_t>(w), vh.data());
        lp.encode(sl, cl.data(), 0, static_cast<uint16_t>(0x8000 + w), vl.data());
        layerJoin(vh.data(), vl.data(), m.hierarchy, x.data(), n);
        const std::vector<float> nv(n, noise.add(x, esn0_db));
        layerSplit(x.data(), m.hierarchy, vh.data(), vl.data(), n);
        const AirCwDecodeResult r = const_cast<AirCodewordCodec&>(own).decode(
            os, weak ? vl.data() : vh.data(), nv.data(), nullptr, nullptr, 0, 0,
            static_cast<uint16_t>(weak ? 0x8000 + w : w), out.data());
        uint16_t pointer = 0;
        uint8_t seq = 0;
        if (!r.outer_ok || !linkContainerOpen(out.data(), out.size(), pointer, seq)) ++bad;
    }
    return static_cast<double>(bad) / words;
}

/** The measured 1 % points of a QPSK code in each layer, at alpha 1 and 2. */
double measuredPoint(uint8_t base, int alpha, bool weak) {
    struct Row { uint8_t mode; double hp1, hp2, lp1, lp2; };
    static const Row rows[] = {{49, 0.02, -0.99, 5.47, 8.22},  {51, 1.43, 0.27, 6.54, 9.41},
                               {8, 4.46, 2.79, 8.62, 11.59},   {10, 7.49, 5.20, 10.52, 13.48},
                               {11, 9.21, 6.45, 11.50, 14.51}};
    for (const Row& r : rows)
        if (r.mode == base) return weak ? (alpha == 1 ? r.lp1 : r.lp2) : (alpha == 1 ? r.hp1 : r.hp2);
    return std::nan("");
}

void testLoss(uint8_t mode) {
    const LinkMode& m = *linkMode(mode);
    const int words = deep ? 6000 : 1000;
    for (const bool weak : {false, true}) {
        const double p = measuredPoint(weak ? m.lp_mode : m.hp_mode, m.hierarchy, weak);
        const double under = layerFer(mode, weak, p - 0.3, words);
        const double over = layerFer(mode, weak, p + 0.3, words);
        std::printf("  mode %d %s: design %.2f dB, loss %.4f at -0.3 dB, %.4f at +0.3 dB\n", mode,
                    weak ? "weak" : "strong", p, under, over);
        const std::string tag = "mode " + std::to_string(mode) + (weak ? " weak" : " strong");
        check(under >= 0.01, tag + ": 1 % point not more than 0.3 dB under the measured one");
        check(over <= 0.01, tag + ": 1 % point not more than 0.3 dB over the measured one");
    }
}

// -------------------------------------------------------------------------
// The strong layer holds where the weak one is gone
// -------------------------------------------------------------------------
void testApart() {
    const AirPlan& plan = kPlans[0];
    for (const uint8_t mode : {uint8_t{52}, uint8_t{56}, uint8_t{60}}) {
        AirLayeredEncoder enc(config(plan, mode));
        AirLayeredDecoder dec(config(plan, mode));
        enc.start(0, 0);
        const size_t n = static_cast<size_t>(enc.frame().cells_per_frame);
        const double frame_s = static_cast<double>(n / plan.data_cells) * (64 + 8) / 12000.0;
        const uint64_t frames = static_cast<uint64_t>((deep || mode == 60 ? 60.0 : 15.0) / frame_s);
        ComplexBuf y(n);
        Noise noise(mode);
        LinkPacketizer qs, qw;
        Feed fs, fw;
        Sink ss, sw;
        for (uint64_t A = 0; A < frames; ++A) {
            fs.fill(qs, 1, 4000, true);
            fw.fill(qw, 2, 4000, true);
            enc.emitFrame(A / 64, static_cast<uint32_t>(A % 64), qs, qw, y.data());
            const std::vector<float> nv(n, noise.add(y, static_cast<double>(linkModeLpLossPointDb(mode)) - 3.0));
            dec.feedFrame(A / 64, static_cast<uint32_t>(A % 64), y.data(), nv.data(), ss.rx, sw.rx);
            ss.take(1, 0, true);
            sw.take(2, 1, true);
        }
        const AirStreamDecoderStats &h = dec.strongStats(), &w = dec.weakStats();
        std::printf("  mode %d, weak point -3 dB: strong %llu of %llu lost, weak %llu of %llu decoded\n", mode,
                    static_cast<unsigned long long>(h.failed + h.lost), static_cast<unsigned long long>(h.completed),
                    static_cast<unsigned long long>(w.decoded), static_cast<unsigned long long>(w.completed));
        check(h.completed > 50 && 100 * (h.failed + h.lost) <= h.completed, "strong layer loses at most 1 %");
        check(w.completed > 50 && w.decoded == 0 && sw.packets == 0, "every weak word fails");
        check(ss.packets > 0 && ss.bad == 0, "strong packets arrive");
    }
}

// -------------------------------------------------------------------------
// Confidence of the weak layer
// -------------------------------------------------------------------------
struct ConfidenceRun { double median = 0.0, loss = 0.0; };

/** The 1 % point of the weak layer's code on the codec, which the runs step from. */
double weakCodecPoint(uint8_t mode) {
    const LinkMode& m = *linkMode(mode);
    return measuredPoint(m.lp_mode, m.hierarchy, true);
}

ConfidenceRun confidenceAt(uint8_t mode, double offset_db) {
    const AirPlan& plan = kPlans[2];
    AirLayeredEncoder enc(config(plan, mode));
    AirLayeredDecoder dec(config(plan, mode));
    enc.start(0, 0);
    const size_t n = static_cast<size_t>(enc.frame().cells_per_frame);
    ComplexBuf y(n);
    Noise noise(static_cast<uint32_t>(mode) * 31u);
    LinkPacketizer qs, qw;
    Feed fs, fw;
    Sink ss, sw;
    std::vector<float> c;
    const uint64_t words = deep ? 2000 : 250;
    for (uint64_t A = 0; dec.weakStats().completed < words && A < 100000; ++A) {
        fs.fill(qs, 1, 4000, true);
        fw.fill(qw, 2, 4000, true);
        enc.emitFrame(A / 64, static_cast<uint32_t>(A % 64), qs, qw, y.data());
        const std::vector<float> nv(n, noise.add(y, weakCodecPoint(mode) + offset_db));
        const AirLayeredFrameReport r =
            dec.feedFrame(A / 64, static_cast<uint32_t>(A % 64), y.data(), nv.data(), ss.rx, sw.rx);
        if (r.weak.completed > 0 && dec.weakStats().completed >= 8) c.push_back(r.weak_confidence);
        ss.take(1, 0, true);
        sw.take(2, 1, true);
    }
    ConfidenceRun out;
    if (c.empty()) return out;
    std::sort(c.begin(), c.end());
    out.median = c[c.size() / 2];
    const AirStreamDecoderStats& w = dec.weakStats();
    out.loss = static_cast<double>(w.failed + w.lost) / static_cast<double>(w.completed);
    return out;
}

void testConfidence() {
    // About 30 % loss (searched downward), the 1 % point, and about 0.1 %.
    for (const uint8_t mode : {uint8_t{52}, uint8_t{54}, uint8_t{58}, uint8_t{60}}) {
        ConfidenceRun low, before;
        double off = -0.3;
        for (; off > -1.6; off -= 0.05) {
            low = confidenceAt(mode, off);
            if (low.loss >= 0.30) break;
            before = low;
        }
        // The median at exactly 30 % loss, between the two runs that bracket it.
        if (low.loss > before.loss && before.loss > 0.0)
            low.median = before.median + (low.median - before.median) * (0.30 - before.loss) / (low.loss - before.loss);
        const ConfidenceRun mid = confidenceAt(mode, 0.0), high = confidenceAt(mode, 0.6);
        std::printf("  mode %d: 30 %% loss at %.2f dB from the 1 %% point\n", mode, off);
        std::printf("  mode %d: c %.2f (loss %.3f), %.2f (loss %.3f), %.2f (loss %.4f)\n", mode, low.median, low.loss,
                    mid.median, mid.loss, high.median, high.loss);
        const std::string tag = "mode " + std::to_string(mode);
        check(low.median <= 0.3, tag + ": at most 0.3 near 30 % loss");
        check(high.median >= 0.9, tag + ": at least 0.9 near 0.1 % loss");
        check(mid.median > low.median && mid.median < high.median + 1e-9, tag + ": rising between");
    }
}

// -------------------------------------------------------------------------
// Mode changes
// -------------------------------------------------------------------------
struct ChangeRun {
    uint64_t strong_bad = 0, weak_bad = 0, strong_done = 0, weak_done = 0;
    size_t wrong = 0, strong_packets = 0, weak_packets = 0;
    bool ok = true;
};

/** `from` for superframe 0, then each entry of `to` for one superframe more.
 *  `missed`: the decoder learns of a change with the first frame that has it. */
ChangeRun changeRun(const AirPlan& plan, uint8_t from, const std::vector<uint8_t>& to, bool missed) {
    ChangeRun r;
    AirLayeredEncoder enc(config(plan, from));
    AirLayeredDecoder dec(config(plan, from));
    r.ok = enc.ok() && dec.ok() && enc.start(0, 0);
    if (!r.ok) return r;
    const size_t n = static_cast<size_t>(enc.frame().cells_per_frame);
    ComplexBuf y(n);
    const std::vector<float> nv(n, 1e-3f);
    LinkPacketizer qs, qw;
    Feed fs, fw;
    Sink ss, sw;
    size_t next = 0;
    uint64_t Z_next = 0;
    uint8_t pending = 0;
    bool told = true;
    // A change every second superframe.
    const uint64_t total = (2 * to.size() + 3) * kAirSuperframeFrames;
    for (uint64_t A = 0; A < total; ++A) {
        const uint64_t Z = A / 64;
        const uint32_t f = static_cast<uint32_t>(A % 64);
        if (f == 1 && Z % 2 == 0 && next < to.size()) {
            pending = to[next++];
            r.ok = r.ok && enc.scheduleModeChange(pending, Z_next);
            told = false;
        }
        if (!told && (missed ? (Z == Z_next && f == 0) : true)) {
            r.ok = r.ok && dec.setMode(Z_next, pending);
            told = true;
        }
        fs.fill(qs, 1, 6000, false);
        if (enc.layered()) fw.fill(qw, 2, 6000, false);
        if (!enc.emitFrame(Z, f, qs, qw, y.data())) { r.ok = false; return r; }
        dec.feedFrame(Z, f, y.data(), nv.data(), ss.rx, sw.rx);
        ss.take(1, 0, false);
        sw.take(2, 1, false);
    }
    const AirStreamDecoderStats &h = dec.strongStats(), &w = dec.weakStats();
    r.strong_bad = h.failed + h.lost;
    r.weak_bad = w.failed + w.lost;
    r.strong_done = h.decoded;
    r.weak_done = w.decoded;
    r.wrong = ss.bad + sw.bad;
    r.strong_packets = ss.packets;
    r.weak_packets = sw.packets;
    return r;
}

void testChanges() {
    struct Case { uint8_t from, to, uni_from, uni_to; };
    const Case cases[] = {{60, 10, 10, 10}, {10, 60, 10, 10}, {60, 12, 10, 12}, {56, 58, 8, 10}};
    for (const AirPlan& plan : {kPlans[0], kPlans[2]})
        for (const Case& c : cases)
            for (const bool missed : {false, true}) {
                const ChangeRun a = changeRun(plan, c.from, {c.to}, missed);
                const ChangeRun u = changeRun(plan, c.uni_from, {c.uni_to}, missed);
                const std::string tag = "FFT" + std::to_string(plan.fft_size) + " " + std::to_string(c.from) + " to " +
                                        std::to_string(c.to) + (missed ? ", missed" : ", announced");
                std::printf("  %-28s strong lost %llu (uniform %llu), weak lost %llu, packets %zu and %zu\n", tag.c_str(),
                            static_cast<unsigned long long>(a.strong_bad), static_cast<unsigned long long>(u.strong_bad),
                            static_cast<unsigned long long>(a.weak_bad), a.strong_packets, a.weak_packets);
                check(a.ok && u.ok, tag + ": ran");
                check(a.wrong == 0 && a.strong_done > 0 && a.weak_done > 0, tag + ": what arrives is right");
                check(a.strong_bad <= u.strong_bad, tag + ": the strong layer loses no more than a uniform change");
                if (!missed) check(a.weak_bad == 0, tag + ": no weak word lost");
            }
    // Out of a layered mode and back, and between layered modes, one after the other.
    const ChangeRun r = changeRun(kPlans[0], 60, {10, 62, 63, 54, 48, 56}, false);
    check(r.ok && r.wrong == 0 && r.strong_bad == 0 && r.weak_bad == 0, "a chain of changes loses nothing");
    check(r.weak_packets > 0, "the weak layer comes back");
}

// -------------------------------------------------------------------------
// Padding, impulses, and pinned values
// -------------------------------------------------------------------------
void testPadding() {
    for (const uint8_t mode : {uint8_t{53}, uint8_t{60}, uint8_t{63}}) {
        AirLayeredEncoder enc(config(kPlans[3], mode));
        enc.start(0, 0);
        const size_t n = static_cast<size_t>(enc.frame().cells_per_frame);
        ComplexBuf y(n);
        LinkPacketizer qs, qw;
        double worst = 0.0, mean = 0.0;
        for (uint32_t f = 0; f < 64; ++f) {
            enc.emitFrame(0, f, qs, qw, y.data());
            double p = 0.0;
            for (const auto& z : y) p += std::norm(z);
            worst = std::max(worst, std::fabs(p / static_cast<double>(n) - 1.0));
            mean += p / static_cast<double>(n) / 64.0;
        }
        std::printf("  mode %d, both layers empty: frame power within %.4f of 1 (%zu cells)\n", mode, worst, n);
        // Random padding bits: one frame of this size scatters by about 0.9 % (one
        // standard deviation), so the 2 % is held by the mean and 3 % by every frame.
        check(std::fabs(mean - 1.0) <= 0.02 && worst <= 0.03, "padding keeps the mean cell power");
    }
}

struct Hits { uint64_t done = 0, bad = 0; };

// Four adjacent symbols of one frame a superframe get noise 20 dB above the floor.
Hits impulseRun(uint8_t mode, double esn0_db, int n_sf, bool detector) {
    const AirPlan& plan = kPlans[0];
    AirLayeredEncoder enc(config(plan, mode));
    AirLayeredDecoder dec(config(plan, mode));
    dec.setDetectorEnabled(detector);
    enc.start(0, 0);
    const size_t n = static_cast<size_t>(enc.frame().cells_per_frame), D = plan.data_cells, S = n / D;
    const float burst = static_cast<float>(std::sqrt(100.0 * std::pow(10.0, -esn0_db / 10.0) / 2.0));
    ComplexBuf y(n);
    Noise noise(3);
    std::mt19937 where(9);
    LinkPacketizer qs, qw;
    Feed fs, fw;
    Sink ss, sw;
    uint32_t hit = 0;
    size_t first = 0;
    for (uint64_t A = 0; A < static_cast<uint64_t>(n_sf) * 64; ++A) {
        if (A % 64 == 0) {
            hit = 4 + where() % 56;
            first = (where() % (S - 3)) * D;
        }
        fs.fill(qs, 1, 4000, true);
        fw.fill(qw, 2, 4000, true);
        enc.emitFrame(A / 64, static_cast<uint32_t>(A % 64), qs, qw, y.data());
        const std::vector<float> nv(n, noise.add(y, esn0_db));
        if (A % 64 == hit)
            for (size_t k = first; k < first + 4 * D; ++k)
                y[k] += ComplexSample(burst * noise.nd(noise.gen), burst * noise.nd(noise.gen));
        dec.feedFrame(A / 64, static_cast<uint32_t>(A % 64), y.data(), nv.data(), ss.rx, sw.rx);
        ss.take(1, 0, mode >= 52);
        sw.take(2, 1, true);
    }
    return {dec.strongStats().completed, dec.strongStats().failed + dec.strongStats().lost};
}

void testImpulses() {
    const int n_sf = deep ? 40 : 10;
    for (const double over : {1.0, 2.0}) {
        const double s = static_cast<double>(linkModeLossPointDb(60)) + over;
        const Hits on = impulseRun(60, s, n_sf, true), off = impulseRun(60, s, n_sf, false),
                   ref = impulseRun(10, s - 1.7, n_sf, true);
        std::printf("  impulses, +%.0f dB: mode 60 strong %llu of %llu lost (%llu without the detector), mode 10 %llu of %llu\n",
                    over, static_cast<unsigned long long>(on.bad), static_cast<unsigned long long>(on.done),
                    static_cast<unsigned long long>(off.bad), static_cast<unsigned long long>(ref.bad),
                    static_cast<unsigned long long>(ref.done));
        check(on.done > 0 && on.bad <= ref.bad + on.done / 100, "the strong layer under impulses is as good as mode 10");
        check(off.bad > on.bad, "the shared detector saves codewords");
    }
}

uint32_t cellsCrc(const ComplexBuf& x, int alpha) {
    // Which of the 16 points each cell is, so that the value pins no rounding.
    const LayerLevels a = layerLevels(alpha);
    const float mid = 0.5f * (a.outer + a.inner);
    std::vector<uint8_t> idx;
    idx.reserve(x.size());
    for (const auto& z : x)
        idx.push_back(static_cast<uint8_t>((z.real() < 0 ? 8 : 0) | (std::fabs(z.real()) < mid ? 4 : 0) |
                                           (z.imag() < 0 ? 2 : 0) | (std::fabs(z.imag()) < mid ? 1 : 0)));
    return crc32(idx.data(), idx.size());
}

void testPinned() {
    check(airWeakLayerSeed(kAirDefaultInterleaverSeed) == 0x166838B7u, "weak layer's default seed");
    check(linkScramblerSeed(0, 0x8000) == 0x48C7u && linkScramblerSeed(0, 0x8001) == 0x716Du &&
          linkScramblerSeed(0, 0x807F) == 0x5199u, "weak layer's scrambler and filler states");
    check(kLinkModeTableId == 5, "mode table id");

    // One packet with flags, byte for byte; flags 0 gives the bytes without the argument.
    const uint8_t data[3] = {0x11, 0x22, 0x33};
    LinkPacketizer a, b, c, d;
    uint8_t ca[12] = {}, cb[12] = {}, cc[12] = {}, cd[12] = {};
    uint16_t p = 0;
    check(a.push(2, data, 3, 3) && b.push(2, data, 3) && c.push(2, data, 3, 0) && !a.push(2, data, 3, 4) && d.push(2, data, 3, 3), "push takes 0 to 3");
    a.setLayered(true);
    a.fillContainer(ca, sizeof ca, p);
    d.fillContainer(cd, sizeof cd, p);
    b.fillContainer(cb, sizeof cb, p);
    c.fillContainer(cc, sizeof cc, p);
    check(ca[0] == 0x40 && ca[1] == 0x0F && cb[1] == 0x0C && std::memcmp(cb, cc, sizeof cb) == 0, "header with flags");
    check(std::memcmp(cb, cd, sizeof cb) == 0, "the value 3 leaves as 0 in a container of a uniform mode");

    // A pair's flags come from the kind of container its header goes into.
    for (const bool layered : {false, true}) {
        LinkPacketizer q;
        LinkDepacketizer in;
        q.setLayered(layered);
        in.setLayered(layered);
        check(q.pushPair(2, data, 3, PacketRole::Side, 73) && q.pushPair(2, data, 3, PacketRole::Mid, 73) &&
              q.waitingSides() == 1, "a pair is queued");
        uint8_t box[14] = {};
        q.fillContainer(box, sizeof box, p);
        in.onContainer(box, sizeof box, 0, 0);
        LinkPacket side, mid;
        check(in.pop(side) && in.pop(mid) && side.flags == (layered ? kPairFlagSequence[9] : 2) &&
              mid.flags == (layered ? kPairFlagSequence[9] : 1) && q.waitingSides() == 0, "a pair's flags");
    }

    LinkDepacketizer uni, lay;
    lay.setLayered(true);
    lay.setLayer(1);
    LinkPacket got;
    uni.onContainer(ca, sizeof ca, 0, 0);
    check(!uni.pop(got) && uni.stats().bad_containers == 1, "a uniform mode refuses the value 3");
    lay.onContainer(ca, sizeof ca, 0, 0, 0, 0.25f);
    check(lay.pop(got) && got.flags == 3 && got.layer == 1 && got.confidence == 0.25f, "a layered mode hands it out");

    // The cells of frame 0.
    const struct { uint8_t mode; int plan; uint32_t crc; } frames[] = {{60, 0, 0x83ABF721u}, {56, 2, 0x3D2B4BB4u}};
    for (const auto& fr : frames) {
        AirLayeredEncoder enc(config(kPlans[fr.plan], fr.mode));
        enc.start(0, 0);
        ComplexBuf y(static_cast<size_t>(enc.frame().cells_per_frame));
        LinkPacketizer qs, qw;
        Feed fs, fw;
        fs.fill(qs, 1, 4000, true);
        fw.fill(qw, 2, 4000, true);
        enc.emitFrame(0, 0, qs, qw, y.data());
        const uint32_t crc = cellsCrc(y, linkMode(fr.mode)->hierarchy);
        std::printf("  frame 0 of mode %d: %08X\n", fr.mode, crc);
        check(crc == fr.crc, "cells of frame 0 of mode " + std::to_string(fr.mode));
    }
}

} // namespace

int main(int argc, char** argv) {
    const std::string part = argc > 1 ? argv[1] : "";
    const int arg = argc > 2 ? std::atoi(argv[2]) : 0;
    const char* d = std::getenv("GW_LAYERED_DEEP");
    deep = d && d[0] == '1';
    if (part == "clean" && arg >= 0 && arg < 4) testClean(arg);
    else if (part == "loss" && arg >= 52 && arg < 64) testLoss(static_cast<uint8_t>(arg));
    else if (part == "apart") testApart();
    else if (part == "confidence") testConfidence();
    else if (part == "changes") testChanges();
    else if (part == "misc") { testPinned(); testPadding(); testImpulses(); }
    else {
        std::printf("usage: air_layered_test clean <0..3> | loss <52..63> | apart | confidence | changes | misc\n");
        return 2;
    }
    std::printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
