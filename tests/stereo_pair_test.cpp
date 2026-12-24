/**
 * @file stereo_pair_test.cpp
 * @brief The pair hold queue and the Mid/Side mixer, on programs made here.
 *
 * Usage: stereo_pair_test [queue|mixer|crossfade|gap]
 */
#include "alloc_counter.hpp"
#include "stereo_pair.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>
#include <cstdlib>
#include <random>
#include <vector>

using namespace gw;

namespace {

int g_failed = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) std::printf("  [PASS] %s\n", msg);                           \
        else { ++g_failed; std::printf("  [FAIL] %s\n", msg); }                \
    } while (0)

constexpr double kPi = 3.14159265358979323846;
constexpr size_t kBlock = 960;           // 20 ms
using Signal = std::vector<float>;

Signal tone(size_t n, double hz, double amp, double phase = 0.0) {
    Signal x(n);
    for (size_t i = 0; i < n; ++i)
        x[i] = static_cast<float>(amp * std::sin(2 * kPi * hz * i / 48000.0 + phase));
    return x;
}

Signal sum(Signal a, const Signal& b) {
    for (size_t i = 0; i < a.size(); ++i) a[i] += b[i];
    return a;
}

// ---------------------------------------------------------------------------
// Queue
// ---------------------------------------------------------------------------

PairPacket packet(uint64_t tag, PacketRole role, uint32_t pair, bool known = true) {
    PairPacket p;
    p.tag = tag; p.role = role; p.pair = pair; p.pair_known = known;
    return p;
}

void testQueue() {
    std::printf("\n=== Hold and matching ===\n");
    PairQueue q(16);
    q.setHold(3);
    PairQueue::Out out;
    bool early = false, order = true, sides = true;
    uint32_t next = 0;
    for (uint32_t n = 0; n < 50; ++n) {
        const uint8_t m = static_cast<uint8_t>(n);
        q.pushMain(packet(n, PacketRole::Mid, 64 + n), &m, 1);
        // Sides two frames late, every fifth one missing.
        if (n >= 2 && (n - 2) % 5 != 0) {
            const uint8_t s = static_cast<uint8_t>(n - 2 + 100);
            q.pushSide(packet(1000 + n, PacketRole::Side, 64 + n - 2), &s, 1, 0.7f);
        }
        while (q.pop(out)) {
            if (n < 3) early = true;
            order = order && out.data[0] == next && n == next + 3;
            if (next % 5 == 0) sides = sides && !out.side;
            else sides = sides && out.side && out.side_len == 1 &&
                         out.side[0] == next + 100 && out.confidence == 0.7f;
            ++next;
        }
    }
    CHECK(!early && order, "each packet leaves when more than K wait, in order");
    CHECK(sides, "each Mid leaves with its own Side, or with none");
    const uint8_t b = 0;
    q.pushSide(packet(2000, PacketRole::Side, 64 + 10), &b, 1, 1.0f);
    CHECK(q.sideLate() == 1, "a Side after its Mid is counted and dropped");
    size_t drained = 0;
    while (q.pop(out, true)) ++drained;
    CHECK(drained == 3 && q.size() == 0, "draining empties the queue");

    std::printf("\n=== A Side numbered after it arrived ===\n");
    q.reset();
    q.setHold(1);
    q.pushSide(packet(5, PacketRole::Side, 0, false), &b, 1, 1.0f);
    q.pushMain(packet(6, PacketRole::Ordinary, 0, false), &b, 1);
    q.amendMain(packet(6, PacketRole::Mid, 70));
    q.amendSide(packet(5, PacketRole::Side, 70));
    q.pushMain(packet(7, PacketRole::Mid, 71), &b, 1);
    CHECK(q.pop(out) && out.packet.role == PacketRole::Mid && out.side,
          "amendments reach the packets that wait");

    std::printf("\n=== Uniform mode holds nothing ===\n");
    q.reset();
    q.setHold(0);
    UniformPairer u;
    bool all = true;
    for (uint32_t n = 0; n < 20; ++n) {
        const uint8_t s = static_cast<uint8_t>(n);
        const PairResult rs = u.push(2, 2 * n);
        q.pushSide(rs.now, &s, 1, 1.0f);
        all = all && !q.pop(out);
        const PairResult rm = u.push(1, 2 * n + 1);
        q.pushMain(rm.now, &s, 1);
        for (size_t i = 0; i < rm.n_amended; ++i) q.amendSide(rm.amended[i]);
        all = all && q.pop(out) && out.side && out.side[0] == s;
    }
    CHECK(all, "Side before Mid: paired, and the Mid leaves in the same call");
}

// ---------------------------------------------------------------------------
// Mixer
// ---------------------------------------------------------------------------

struct Stereo {
    Signal left, right;
};

/** What the mixer is given for each 20 ms: the Side, a concealed Side with
 *  confidence 0, or nothing. */
enum class Have : char { Side, Concealed, None };

Stereo mix(const Signal& mid, const Signal& side, const std::vector<Have>& have,
           size_t block = kBlock, SideMixer* mixer = nullptr) {
    SideMixer own;
    SideMixer& m = mixer ? *mixer : own;
    Stereo out{Signal(mid.size()), Signal(mid.size())};
    for (size_t at = 0; at < mid.size();) {
        // Never across a 20 ms boundary, where what is given may change.
        const size_t n = std::min(block, kBlock - at % kBlock);
        const Have h = have[at / kBlock];
        m.processPair(&mid[at], h == Have::None ? nullptr : &side[at],
                      h == Have::Side ? 1.0f : 0.0f, n, &out.left[at], &out.right[at]);
        at += n;
    }
    return out;
}

/** Calls of any length, with the same signal at every boundary. */
Stereo mixWhole(const Signal& mid, const Signal& side, size_t block) {
    SideMixer m;
    Stereo out{Signal(mid.size()), Signal(mid.size())};
    for (size_t at = 0; at < mid.size(); at += block) {
        const size_t n = std::min(block, mid.size() - at);
        m.processPair(&mid[at], &side[at], 0.95f, n, &out.left[at], &out.right[at]);
    }
    return out;
}

Signal sideOf(const Stereo& s) {
    Signal x(s.left.size());
    for (size_t i = 0; i < x.size(); ++i) x[i] = 0.5f * (s.left[i] - s.right[i]);
    return x;
}

double energy(const Signal& x, size_t from, size_t to) {
    double e = 0.0;
    for (size_t i = from; i < to; ++i) e += static_cast<double>(x[i]) * x[i];
    return e;
}

double db(double ratio) { return 10.0 * std::log10(ratio + 1e-30); }

void testBasics() {
    std::printf("\n=== Ordinary programs pass untouched ===\n");
    std::mt19937 rng(3);
    std::uniform_real_distribution<float> u(-0.9f, 0.9f);
    Signal mono(4000), inter(8000), l(4000), r(4000);
    for (auto& v : mono) v = u(rng);
    for (auto& v : inter) v = u(rng);
    SideMixer m;
    m.processOrdinary(mono.data(), mono.size(), l.data(), r.data());
    CHECK(l == mono && r == mono, "mono: left and right are the program, bit for bit");
    m.processStereo(inter.data(), 4000, l.data(), r.data());
    bool same = true;
    for (size_t i = 0; i < 4000; ++i) same = same && l[i] == inter[2 * i] && r[i] == inter[2 * i + 1];
    CHECK(same, "Opus stereo: left and right untouched, bit for bit");

    std::printf("\n=== Left and right, and (L + R) / 2 ===\n");
    const size_t n = 100 * kBlock;
    const Signal left = tone(n, 400, 0.4), right = tone(n, 700, 0.2);
    Signal mid(n), side(n);
    for (size_t i = 0; i < n; ++i) {
        mid[i] = 0.5f * (left[i] + right[i]);
        side[i] = 0.5f * (left[i] - right[i]);
    }
    const Stereo out = mix(mid, side, std::vector<Have>(100, Have::Side));
    float err_l = 0, err_r = 0, err_m = 0;
    for (size_t i = 4800; i < n; ++i) {
        err_l = std::max(err_l, std::fabs(out.left[i] - left[i]));
        err_r = std::max(err_r, std::fabs(out.right[i] - right[i]));
        err_m = std::max(err_m, std::fabs(0.5f * (out.left[i] + out.right[i]) - mid[i]));
    }
    CHECK(err_l < 1e-5f && err_r < 1e-5f, "left comes out left and right comes out right");
    CHECK(err_m < 1e-6f, "(L + R) / 2 is the Mid");

    std::printf("\n=== Any block size, same output ===\n");
    const Stereo ref = mixWhole(mid, side, kBlock);
    for (size_t block : {size_t{1}, size_t{7}, size_t{480}}) {
        const Stereo a = mixWhole(mid, side, block);
        CHECK(a.left == ref.left && a.right == ref.right,
              block == 1 ? "1 sample" : block == 7 ? "7 samples" : "480 samples");
    }
    std::vector<Have> have(100, Have::Side);
    for (size_t i = 30; i < 70; ++i) have[i] = i == 30 || i == 50 ? Have::Concealed : Have::None;
    const Stereo lossy = mix(mid, side, have, 960);
    bool same_lossy = true;
    for (size_t block : {size_t{1}, size_t{7}, size_t{480}}) {
        const Stereo a = mix(mid, side, have, block);
        same_lossy = same_lossy && a.left == lossy.left && a.right == lossy.right;
    }
    CHECK(same_lossy, "also with the Side coming and going");

    std::printf("\n=== A pair, then an ordinary program ===\n");
    SideMixer sm;
    mix(mid, side, std::vector<Have>(100, Have::Side), kBlock, &sm);
    Signal l2(2000), r2(2000);
    sm.processOrdinary(mid.data(), 2000, l2.data(), r2.data());
    bool exact = true;
    for (size_t i = 960; i < 2000; ++i) exact = exact && l2[i] == mid[i] && r2[i] == mid[i];
    CHECK(exact, "bit for bit from 20 ms on");
    CHECK(std::fabs(l2[0] - r2[0]) > 0.0f, "the Side fades instead of stopping");
}

/** Energy above 2 kHz of x[from..to), by a windowed-sinc high-pass. */
double highEnergy(const Signal& x, size_t from, size_t to) {
    constexpr int kHalf = 600;
    std::vector<double> h(2 * kHalf + 1);
    const double fc = 2000.0 / 48000.0;
    double dc = 0.0;
    for (int i = -kHalf; i <= kHalf; ++i) {
        const double t = 2 * kPi * (i + kHalf) / (2.0 * kHalf);
        const double win = 0.35875 - 0.48829 * std::cos(t) + 0.14128 * std::cos(2 * t) -
                           0.01168 * std::cos(3 * t);    // Blackman-Harris
        h[i + kHalf] = win * (i == 0 ? 2 * fc : std::sin(2 * kPi * fc * i) / (kPi * i));
        dc += h[i + kHalf];
    }
    for (auto& v : h) v = -v / dc;
    h[kHalf] += 1.0;
    double e = 0.0;
    for (size_t n = from; n < to; ++n) {
        double y = 0.0;
        for (int i = -kHalf; i <= kHalf; ++i) y += h[i + kHalf] * x[n - i];
        e += y * y;
    }
    return e;
}

void testCrossfade() {
    std::printf("\n=== Side cut and restored ===\n");
    const size_t blocks = 400, n = blocks * kBlock;
    const Signal mid = sum(tone(n, 200, 0.25), tone(n, 310, 0.1));
    const Signal side = tone(n, 470, 0.15, 1.0);
    std::vector<Have> have(blocks, Have::Side);
    have[150] = Have::Concealed;
    for (size_t i = 151; i < 300; ++i) have[i] = Have::None;
    const Stereo out = mix(mid, side, have);
    const Signal s = sideOf(out);

    // Power of left plus right in 100 ms windows against the original's.
    double worst = 0.0;
    for (size_t at = 100 * kBlock; at + 4800 <= n; at += 480) {
        const double got = energy(out.left, at, at + 4800) + energy(out.right, at, at + 4800);
        const double want = 2 * (energy(mid, at, at + 4800) + energy(side, at, at + 4800));
        worst = std::max(worst, std::fabs(db(got / want)));
    }
    std::printf("  power of left plus right off by at most %.2f dB\n", worst);
    CHECK(worst < 0.5, "power within 0.5 dB over the crossfade");

    double click = -300.0;
    for (size_t at : {150 * kBlock, 300 * kBlock}) {
        const size_t from = at - 2400, to = at + 7200;
        click = std::max(click, db(highEnergy(s, from, to) / energy(side, from, to)));
    }
    std::printf("  above 2 kHz at the changes: %.1f dB of the Side\n", click);
    CHECK(click < -80.0, "no click");

    float err = 0;
    for (size_t i = 0; i < n; ++i)
        err = std::max(err, std::fabs(0.5f * (out.left[i] + out.right[i]) - mid[i]));
    CHECK(err < 1e-6f, "(L + R) / 2 is the Mid throughout");

    // No concealed block: the mirrored samples carry the fall.
    have[150] = Have::None;
    const Signal bare = sideOf(mix(mid, side, have));
    const size_t from = 150 * kBlock - 2400, to = 150 * kBlock + 7200;
    const double cut = db(highEnergy(bare, from, to) / energy(side, from, to));
    std::printf("  the same without a concealed block: %.1f dB\n", cut);
    CHECK(cut < -60.0, "a bare cut does not step");

    // A Side the link is half sure of: half of the way, in power, between it and the synthesized one.
    {
        SideMixer sure, half;
        Signal l(kBlock), r(kBlock);
        for (size_t at = 0; at + kBlock <= 100 * kBlock; at += kBlock) {
            sure.processPair(&mid[at], &side[at], 1.0f, kBlock, l.data(), r.data());
            half.processPair(&mid[at], &side[at], 0.5f, kBlock, l.data(), r.data());
        }
        std::printf("  weight of a Side at confidence 1: %.2f, at 0.5: %.2f\n", static_cast<double>(sure.weight()), static_cast<double>(half.weight()));
        CHECK(sure.weight() > 0.999f && std::fabs(half.weight() - 0.5f) < 0.001f, "the Side counts as far as the link is sure of it");
    }

    std::printf("\n=== Image against the original at a given Side loss ===\n");
    const size_t pb = 1500, pn = pb * kBlock;
    std::mt19937 rng(11);
    std::normal_distribution<float> g(0.0f, 0.02f);
    Signal pm = sum(sum(tone(pn, 220, 0.2), tone(pn, 1330, 0.08)), tone(pn, 3100, 0.03));
    Signal ps = sum(tone(pn, 520, 0.07), tone(pn, 2010, 0.035));
    for (size_t i = 0; i < pn; ++i) {
        const float am = 0.6f + 0.4f * static_cast<float>(std::sin(2 * kPi * 0.7 * i / 48000.0));
        pm[i] = am * (pm[i] + g(rng));
        ps[i] = am * (ps[i] + 0.4f * g(rng));
    }
    double last_error = -300.0;
    bool grows = true;
    for (int percent : {0, 5, 20, 100}) {
        std::mt19937 loss(99);
        std::vector<Have> h(pb, Have::Side);
        for (size_t i = 0; i < pb; ++i)
            if (static_cast<int>(loss() % 100) < percent)
                h[i] = i && h[i - 1] == Have::Side ? Have::Concealed : Have::None;
        // The concealed block repeats the one before it.
        Signal given = ps;
        for (size_t i = 1; i < pb; ++i)
            if (h[i] == Have::Concealed)
                std::copy(&ps[(i - 1) * kBlock], &ps[i * kBlock], &given[i * kBlock]);
        const Signal got = sideOf(mix(pm, given, h));
        double error = 0, width = 0;
        size_t windows = 0;
        for (size_t at = 100 * kBlock; at + kBlock <= pn; at += kBlock, ++windows) {
            const double m = energy(pm, at, at + kBlock);
            const double d = db(energy(got, at, at + kBlock) / m) -
                             db(energy(ps, at, at + kBlock) / m);
            width += d * d;
        }
        for (size_t i = 100 * kBlock; i < pn; ++i) error += std::pow(got[i] - ps[i], 2.0);
        const double rel = db(error / energy(ps, 100 * kBlock, pn));
        width = std::sqrt(width / static_cast<double>(windows));
        std::printf("  loss %3d %%: Side error %6.1f dB of the Side, Side/Mid off by %.2f dB rms\n",
                    percent, rel, width);
        grows = grows && rel > last_error;
        if (percent == 0) CHECK(rel < -40.0, "without loss the image is the original");
        last_error = rel;
    }
    CHECK(grows, "the error grows with the loss");
}

void testGap() {
    std::printf("\n=== Side gone for 60 s and back ===\n");
    const size_t blocks = 5000;                 // 100 s
    PairQueue q(16);
    q.setHold(8);
    SideMixer mixer;
    const Signal mid = tone(kBlock, 300, 0.3), side = tone(kBlock, 500, 0.1);
    Signal l(kBlock), r(kBlock);
    PairQueue::Out out;
    size_t mids = 0, samples = 0, dry = 0;
    double wide = 0.0;
    float level_in_gap = 0.0f;
    PairClock clock;
    PairNumberer numberer(clock, PairNumberer::kStrongLayer, 7.0);
    UniformPairer uniform;
    g_allocs = 0;
    g_count_allocs = true;
    for (uint32_t n = 0; n < blocks; ++n) {
        const uint8_t b = 0;
        const bool gone = n >= 1000 && n < 4000;
        numberer.container();
        numberer.push(kPairFlagSequence[n % 64], false, n);
        uniform.push(1, n);
        q.pushMain(packet(n, PacketRole::Mid, n), &b, 1);
        ++mids;
        if (!gone) q.pushSide(packet(n + 100000, PacketRole::Side, n), &b, 1, 1.0f);
        size_t popped = 0;
        while (q.pop(out)) {
            mixer.processPair(mid.data(), out.side ? side.data() : nullptr,
                              out.confidence, kBlock, l.data(), r.data());
            samples += kBlock;
            ++popped;
        }
        if (n >= 8 && popped != 1) ++dry;
        if (n == 3999) {
            level_in_gap = mixer.level();
            for (size_t i = 0; i < kBlock; ++i) wide += std::fabs(l[i] - r[i]);
        }
    }
    while (q.pop(out, true)) {
        mixer.processPair(mid.data(), nullptr, 0.0f, kBlock, l.data(), r.data());
        samples += kBlock;
    }
    mixer.processOrdinary(mid.data(), kBlock, l.data(), r.data());
    g_count_allocs = false;
    CHECK(g_allocs == 0, "nothing is allocated while audio runs");
    CHECK(samples == mids * kBlock, "as many samples as the Mid has");
    CHECK(dry == 0, "one frame out for every frame in");
    CHECK(wide > 1.0, "the synthesized Side holds the width");
    CHECK(std::fabs(20 * std::log10(level_in_gap) + 10.0f) < 0.1f, "its level is back at -10 dB");
}

} // namespace

int main(int argc, char** argv) {
    const char* what = argc > 1 ? argv[1] : "queue";
    if (!std::strcmp(what, "mixer")) testBasics();
    else if (!std::strcmp(what, "crossfade")) testCrossfade();
    else if (!std::strcmp(what, "gap")) testGap();
    else testQueue();
    std::printf("\n%d failed\n", g_failed);
    return g_failed ? 1 : 0;
}
