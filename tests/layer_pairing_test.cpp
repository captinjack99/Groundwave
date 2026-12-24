/**
 * @file layer_pairing_test.cpp
 * @brief Numbering of Mid and Side packets: random loss in both layers against
 *        the true numbers, recognition of pair and mono streams, and the
 *        uniform-mode pairing.
 *
 * Usage: layer_pairing_test [rules|random|deep]
 */
#include "layer_pairing.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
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

constexpr int kStrong = PairNumberer::kStrongLayer;
constexpr int kWeak = PairNumberer::kWeakLayer;

void record(std::vector<PairPacket>& log, const PairResult& r) {
    for (size_t i = 0; i < r.n_amended; ++i) log[r.amended[i].tag] = r.amended[i];
    log[r.now.tag] = r.now;
}

/** Feeds flags to a fresh log, tag = index. */
struct Feed {
    PairClock clock;
    PairNumberer num;
    std::vector<PairPacket> log;

    explicit Feed(int layer = kStrong, unsigned slack = 0)
        : num(clock, layer, 7.0, slack) { num.container(); }

    PairResult push(uint8_t flags, bool stereo = false) {
        log.push_back({});
        const PairResult r = num.push(flags, stereo, log.size() - 1);
        record(log, r);
        return r;
    }
};

uint8_t S(uint32_t n) { return kPairFlagSequence[n % 64]; }

void testRecognition() {
    std::printf("\n=== A pair stream is known by its fourth packet ===\n");
    bool all = true;
    for (uint32_t start = 0; start < 64; ++start) {
        Feed f;
        for (uint32_t i = 0; i < 4; ++i) f.push(S(start + i));
        for (uint32_t i = 0; i < 4; ++i) {
            const PairPacket& p = f.log[i];
            all = all && p.role == PacketRole::Mid && p.pair_known &&
                  p.pair % 64 == (start + i) % 64 &&
                  p.pair == f.log[0].pair + i;
        }
    }
    CHECK(all, "from every start: four packets numbered Mids, the earlier ones backward");
    Feed f;
    bool ordinary = true;
    for (uint32_t i = 0; i < 3; ++i) {
        const PairResult r = f.push(S(i));
        ordinary = ordinary && r.now.role == PacketRole::Ordinary && !r.now.pair_known;
    }
    CHECK(ordinary, "three zeros alone: ordinary and no number");
}

void testMono() {
    std::printf("\n=== A mono stream of zero flags is never a pair ===\n");
    std::mt19937 rng(7);
    for (unsigned slack : {0u, 5u}) {
        Feed f(kStrong, slack);
        bool never = true;
        for (int i = 0; i < 20000; ++i) {
            if (rng() % 17 == 0) f.num.lost(1 + rng() % 8);
            if (rng() % 5 == 0) f.num.container();
            const PairResult r = f.push(0, rng() % 50 == 0);
            never = never && r.now.role == PacketRole::Ordinary &&
                    !r.now.pair_known && r.n_amended == 0;
        }
        CHECK(never && !f.num.isPair(), slack ? "with position slack" : "by flags alone");
    }
}

void testChange() {
    std::printf("\n=== Pair to ordinary and back ===\n");
    Feed f;
    for (uint32_t i = 0; i < 40; ++i) f.push(S(i));
    const size_t ordinary_from = f.log.size();
    for (int i = 0; i < 30; ++i) f.push(0);
    bool ok = !f.num.isPair();
    for (size_t i = ordinary_from; i < f.log.size(); ++i)
        ok = ok && f.log[i].role == PacketRole::Ordinary && !f.log[i].pair_known;
    CHECK(ok, "every ordinary packet ends up ordinary and unnumbered");

    const size_t pair_from = f.log.size();
    for (uint32_t i = 0; i < 40; ++i) f.push(S(i));
    bool back = f.num.isPair();
    for (uint32_t i = 0; i < 40; ++i) {
        const PairPacket& p = f.log[pair_from + i];
        back = back && p.role == PacketRole::Mid && p.pair_known &&
               p.pair % 64 == i % 64 && p.pair == f.log[pair_from].pair + i;
    }
    CHECK(back, "the new pair stream counts from 0 and is numbered from its first packet");

    f.push(0, true);
    CHECK(!f.num.isPair() && f.log.back().role == PacketRole::Ordinary,
          "an Opus stereo packet makes the stream ordinary at once");
}

void testSlack() {
    std::printf("\n=== Position, where the caller bounds it ===\n");
    for (unsigned slack : {0u, 2u}) {
        Feed f(kWeak, slack);
        uint32_t n = 0;
        for (; n < 20; ++n) f.push(S(n));
        f.num.lost(2);                  // 2 containers of 7, after 7 packets in one
        f.num.container();
        // Containers hold packets 0..6 and then 7 each: the loss takes 7..20.
        Feed g(kWeak, slack);
        for (n = 0; n < 7; ++n) g.push(S(n));
        g.num.lost(2);
        g.num.container();
        const PairResult r = g.push(S(21));
        if (slack) CHECK(r.now.pair_known && r.now.pair % 64 == 21, "one packet is enough within the slack");
        else       CHECK(!r.now.pair_known, "without slack one packet fixes nothing");
    }
}

void testUniform() {
    std::printf("\n=== Uniform mode: the Side right before its Mid ===\n");
    UniformPairer u;
    std::vector<PairPacket> log(16);
    auto put = [&](uint8_t flags, uint64_t tag) { record(log, u.push(flags, tag)); };
    put(2, 0); put(1, 1);                 // pair 0
    put(1, 2);                            // Mid without Side: pair 1
    put(2, 3); u.lost(); put(1, 4);       // loss between: pair 2 has none
    put(2, 5); put(2, 6); put(1, 7);      // two Sides: only the second pairs
    put(3, 8);
    CHECK(log[0].pair_known && log[0].pair == 0 && log[1].pair == 0, "Side takes the number of the Mid");
    CHECK(log[2].pair == 1 && log[4].pair == 2 && !log[3].pair_known, "a lost container parts them");
    CHECK(!log[5].pair_known && log[6].pair_known && log[6].pair == log[7].pair, "the nearer Side pairs");
    CHECK(u.droppedSides() == 2 && u.refused() == 1 && !log[8].pair_known, "dropped Sides and flags 3 are counted");
}

// ---------------------------------------------------------------------------
// Random loss against the true numbers
// ---------------------------------------------------------------------------

struct Stats {
    uint64_t pairs = 0, wrong = 0, sides_received = 0, sides_numbered = 0;
};

/** Containers lost in one layer: single ones and short bursts, now and then up
 *  to 32 in a row. */
std::vector<char> lossPattern(std::mt19937& rng, size_t containers, double rate) {
    std::vector<char> lost(containers, 0);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    for (size_t c = 0; c < containers; ++c) {
        if (u(rng) >= rate) continue;
        const size_t len = rng() % 20 == 0 ? 1 + rng() % 32 : 1 + rng() % 2;
        for (size_t i = 0; i < len && c < containers; ++i, ++c) lost[c] = 1;
    }
    return lost;
}

struct Sent {
    size_t   container;
    unsigned stream;
    uint32_t n;
};

void oneRun(std::mt19937& rng, unsigned slack, uint32_t frames_of_20ms, Stats& st) {
    const unsigned streams = 1 + rng() % 3;
    const double container_s[3] = {0.067, 0.097, 0.144};
    const double cs = container_s[rng() % 3];
    const double frame_s[4] = {0.010, 0.020, 0.040, 0.060};
    // With slack the Side lags its Mid by a steady amount, give or take one.
    const uint32_t K = slack ? 1u : 8u;

    std::vector<double> ppc(streams);
    std::vector<uint32_t> frames(streams);
    std::vector<Sent> air[2];
    for (unsigned s = 0; s < streams; ++s) {
        const double fs = frame_s[rng() % 4];
        ppc[s] = cs / fs;
        frames[s] = static_cast<uint32_t>(frames_of_20ms * 0.020 / fs);
        size_t last_weak = 0;
        for (uint32_t n = 0; n < frames[s]; ++n) {
            air[0].push_back({static_cast<size_t>(n / ppc[s]), s, n});
            const uint32_t lag = rng() % (K + 1);
            const size_t c = std::max(last_weak, static_cast<size_t>((n + lag) / ppc[s]));
            last_weak = c;
            air[1].push_back({c, s, n});
        }
    }
    size_t containers = 0;
    for (auto& layer : air) {
        std::stable_sort(layer.begin(), layer.end(), [](const Sent& a, const Sent& b) {
            return a.container < b.container;
        });
        containers = std::max(containers, layer.back().container + 1);
    }

    std::uniform_real_distribution<double> u(0.0, 0.06);
    const std::vector<char> lost[2] = {lossPattern(rng, containers, u(rng)),
                                       lossPattern(rng, containers, u(rng))};
    std::vector<PairClock> clocks(streams);
    std::vector<PairNumberer> num[2];
    for (int l = 0; l < 2; ++l)
        for (unsigned s = 0; s < streams; ++s)
            num[l].emplace_back(clocks[s], l, ppc[s], slack);

    // Per layer and stream: what came out, by true number.
    std::vector<std::vector<PairPacket>> log[2];
    std::vector<std::vector<char>> got[2];
    for (int l = 0; l < 2; ++l)
        for (unsigned s = 0; s < streams; ++s) {
            log[l].emplace_back(frames[s]);
            got[l].emplace_back(frames[s], 0);
        }

    size_t at[2] = {0, 0}, missed[2] = {0, 0};
    // Half the time the listener tunes in somewhere inside the program, where
    // the two layers must still agree on the multiple of 64.
    const size_t first = rng() % 2 ? rng() % (containers / 2 + 1) : 0;
    for (int l = 0; l < 2; ++l)
        while (at[l] < air[l].size() && air[l][at[l]].container < first) ++at[l];
    for (size_t c = first; c < containers; ++c) {
        for (int l = 0; l < 2; ++l) {
            if (lost[l][c]) {
                ++missed[l];
                while (at[l] < air[l].size() && air[l][at[l]].container == c) ++at[l];
                continue;
            }
            for (auto& n : num[l]) {
                if (missed[l]) n.lost(missed[l]);
                n.container();
            }
            missed[l] = 0;
            for (; at[l] < air[l].size() && air[l][at[l]].container == c; ++at[l]) {
                const Sent& p = air[l][at[l]];
                const PairResult r = num[l][p.stream].push(S(p.n), false, p.n);
                record(log[l][p.stream], r);
                got[l][p.stream][p.n] = 1;
            }
        }
    }

    for (unsigned s = 0; s < streams; ++s) {
        for (uint32_t n = 0; n < frames[s]; ++n) {
            if (got[0][s][n] || got[1][s][n]) ++st.pairs;
            const PairPacket& m = log[0][s][n];
            const PairPacket& d = log[1][s][n];
            const bool mid = got[0][s][n] && m.pair_known;
            const bool side = got[1][s][n] && d.pair_known;
            if ((mid && m.pair % 64 != n % 64) || (side && d.pair % 64 != n % 64)) ++st.wrong;
            else if (mid && side && m.pair != d.pair) ++st.wrong;
            if (got[1][s][n]) {
                ++st.sides_received;
                if (d.pair_known) ++st.sides_numbered;
            }
        }
    }
}

void testRandom(uint64_t pairs) {
    for (unsigned slack : {0u, 3u}) {
        std::printf("\n=== Random loss in both layers, slack %u ===\n", slack);
        std::mt19937 rng(20240u + slack);
        Stats st;
        while (st.pairs < pairs) oneRun(rng, slack, 3000, st);
        const double share = 100.0 * static_cast<double>(st.sides_numbered) /
                             static_cast<double>(st.sides_received);
        std::printf("  pairs %llu, wrong %llu, Sides received %llu, numbered %.3f %%\n",
                    static_cast<unsigned long long>(st.pairs),
                    static_cast<unsigned long long>(st.wrong),
                    static_cast<unsigned long long>(st.sides_received), share);
        CHECK(st.wrong == 0, "no wrong pair");
        CHECK(share >= 98.0, "at least 98 % of the received Sides numbered");
    }
}

} // namespace

int main(int argc, char** argv) {
    const char* what = argc > 1 ? argv[1] : "rules";
    if (!std::strcmp(what, "random")) testRandom(100000);
    else if (!std::strcmp(what, "deep")) testRandom(1000000);
    else {
        testRecognition();
        testMono();
        testChange();
        testSlack();
        testUniform();
    }
    std::printf("\n%d failed\n", g_failed);
    return g_failed ? 1 : 0;
}
