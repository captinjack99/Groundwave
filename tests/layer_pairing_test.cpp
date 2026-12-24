/**
 * @file layer_pairing_test.cpp
 * @brief Numbering of Mid and Side packets: random loss in both layers against
 *        the true numbers, recognition of pair and mono streams, and the
 *        uniform-mode pairing.
 *
 * Usage: layer_pairing_test [rules|random|deep]
 */
#include "layer_pairing.hpp"
#include "pair_tracker.hpp"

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

// The sender's count starts again inside one lock, at once or after a stretch of ordinary packets. The
// layers see it at different packets, the weak one up to eight later or earlier, and both have to come
// out at the same number, not a multiple of 64 apart.
void testCountAgain() {
    std::printf("\n=== The count starts again ===\n");
    std::mt19937 rng(77);
    int runs = 0, apart = 0, unnumbered = 0;
    for (const double ppc : {2.35, 4.7, 9.4}) {
        for (const int ordinary : {0, 0, 0, 25, 200}) {
            for (int k = 0; k < 200; ++k) {
                const uint32_t old = 100 + rng() % 300, last = old + static_cast<uint32_t>(ordinary) + 150;
                const int lag = static_cast<int>(rng() % 17) - 8;
                PairClock clock;
                PairNumberer strong(clock, kStrong, ppc), weak(clock, kWeak, ppc);
                std::vector<PairPacket> mids(last), sides(last);
                int next_mid = 0, next_side = 0;
                const auto flags = [&](int i) {
                    const uint32_t n = static_cast<uint32_t>(i);
                    if (n < old) return S(n);
                    return n < old + static_cast<uint32_t>(ordinary) ? uint8_t{0} : S(n - old - static_cast<uint32_t>(ordinary));
                };
                for (int c = 0; next_mid < static_cast<int>(last) || next_side < static_cast<int>(last); ++c) {
                    const int to = static_cast<int>(std::floor((c + 1) * ppc));
                    strong.container();
                    for (; next_mid < std::min(to, static_cast<int>(last)); ++next_mid)
                        record(mids, strong.push(flags(next_mid), false, static_cast<uint64_t>(next_mid)));
                    weak.container();
                    for (; next_side < std::min(to - lag, static_cast<int>(last)); ++next_side) {
                        const bool none = next_side >= static_cast<int>(old) && next_side < static_cast<int>(old) + ordinary;
                        if (!none) record(sides, weak.push(flags(next_side), false, static_cast<uint64_t>(next_side)));
                    }
                }
                bool same = true, known = true;
                for (uint32_t i = old + static_cast<uint32_t>(ordinary) + 30; i < last; ++i) {
                    known = known && mids[i].pair_known && sides[i].pair_known;
                    same = same && mids[i].pair == sides[i].pair;
                }
                ++runs;
                apart += known && !same;
                unnumbered += !known;
            }
        }
    }
    std::printf("  %d runs: %d with the layers apart, %d not numbered\n", runs, apart, unnumbered);
    CHECK(apart == 0 && unnumbered == 0, "30 packets after the count starts again both layers agree on every number");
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

// ---- The tracker of a receiver: both layers from the containers up ----

// Containers of 80 ms with four 20 ms packets each. Every packet carries its true number, so what the
// tracker says of it can be compared.
struct Rig {
    LinkPacketizer   tx[2];
    LinkDepacketizer rx[2];
    PairTracker      tracker{rx[0], rx[1]};
    uint8_t          seq[2] = {0, 0};
    double           now = 0.0;
    std::vector<PairPacket> said[2];   // the last word on true number i

    Rig() {
        for (int l = 0; l < 2; ++l) {
            tx[l].setLayered(true);
            rx[l].setLayered(true);
            rx[l].setLayer(static_cast<uint8_t>(l));
            said[l].resize(1000);
        }
        tracker.setMode(true, 0.08, 0.08);
    }
    // True numbers first..first+3, counted by the sender as first - zero.
    void container(int layer, uint32_t first, uint32_t zero = 0) {
        for (uint32_t i = first; i < first + 4; ++i) {
            uint8_t d[18] = {0x08, static_cast<uint8_t>(i), static_cast<uint8_t>(i >> 8)};   // one 20 ms frame, one channel
            (void)tx[layer].pushPair(0, d, sizeof(d), layer ? PacketRole::Side : PacketRole::Mid, i - zero);
        }
        uint8_t box[4 * (2 + 18 + 2)];
        uint16_t pointer = 0;
        (void)tx[layer].fillContainer(box, sizeof(box), pointer);
        now += 0.04;
        tracker.setTime(now, 0.04);
        rx[layer].onContainer(box, sizeof(box), pointer, seq[layer]);
        seq[layer] = static_cast<uint8_t>((seq[layer] + 1) % 32);
    }
    // Takes the packets that wait, and then the later words on those taken before.
    void take() {
        LinkPacket p;
        for (int l = 0; l < 2; ++l)
            while (rx[l].pop(p)) {
                const uint32_t i = p.data[1] + 256u * p.data[2];
                tags.push_back({p.tag, l, i});
                said[l][i] = {p.tag, p.role, p.pair_known, p.pair};
            }
        PairAmendment a;
        while (tracker.popAmended(a))
            for (const Tag& t : tags)
                if (t.tag == a.packet.tag) said[t.layer][t.i] = a.packet;
    }
    struct Tag { uint64_t tag; int layer; uint32_t i; };
    std::vector<Tag> tags;
};

void testTracker() {
    std::printf("\n=== The tracker ===\n");
    for (const bool at_once : {true, false}) {
        // The first Mids come after eight Sides, as many as the tracker keeps.
        Rig r;
        for (uint32_t c = 0; c < 12; ++c) {
            r.container(1, 4 * c);
            if (at_once) r.take();
            if (c >= 1) r.container(0, 4 * (c - 1));
            if (at_once) r.take();
        }
        r.take();
        int unknown = 0, wrong = 0;
        for (uint32_t i = 0; i < 40; ++i) {
            const PairPacket &m = r.said[0][i], &s = r.said[1][i];
            unknown += !s.pair_known || !m.pair_known;
            wrong += s.pair_known && m.pair_known && s.pair != m.pair;
        }
        std::printf("  %d without a number, %d wrong\n", unknown, wrong);
        CHECK(unknown == 0 && wrong == 0, at_once ? "Sides that came before any Mid are numbered by a later word"
                                                  : "the same in packets that still wait to be taken");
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
        testCountAgain();
        testSlack();
        testUniform();
        testTracker();
    }
    std::printf("\n%d failed\n", g_failed);
    return g_failed ? 1 : 0;
}
