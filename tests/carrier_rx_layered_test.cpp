/**
 * @file carrier_rx_layered_test.cpp
 * @brief CarrierTx to CarrierRx in the layered modes: the lock, the packets of
 *        both layers, and the number that joins the Mid and the Side of a frame.
 *
 * One part a run:
 *   first                     modes 60 and 56 without noise
 *   clean <plan> [mode ...]   layered modes without noise, from the start and from the middle
 *   tune <plan> <mode> <faint>   tuning in at 32 places
 *   loss <mode> ...           Es/N0 at 1 % of codewords lost, each layer, and the uniform reference
 *   apart <plan> <mode>       the weak layer dead for a minute, then back
 *   dead <plan>               tuning in and a mode change with the weak layer dead and alive
 *   change <from> <to> <told> <plan>   one mode change against a uniform one
 *   missed <plan> <a> <b> <late>   ten changes in a row, unannounced or announced by one last copy
 *   hole <plan> <mode>        samples missing, and silence, from 0.05 to 5 s
 *   queued <plan>             a change with 60 pairs waiting in the queue
 *
 * Every packet names its frame, so the test knows which Mid and Side belong
 * together. A wrong pair fails every part; a packet without a number is counted
 * and printed. Pairs are pushed at the pace of a live program.
 */
#include "air_test_signal.hpp"
#include "carrier_link.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

using namespace gw;

namespace {

int g_checks = 0, g_failed = 0;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    std::printf("  FAIL: %s\n", what.c_str());
}

struct Plan { const char* name; OFDMParams p; };

const std::vector<Plan>& plans() {
    static const std::vector<Plan> all = {
        {"FFT 64", airtest::ofdmOf(64, 12000, CyclicPrefix::CP_1_8, 8)},
        {"FFT 128", airtest::ofdmOf(128, 24000, CyclicPrefix::CP_1_8, 16)},
        {"FFT 256", airtest::ofdmOf(256, 48000, CyclicPrefix::CP_1_8, 0)},
        {"FFT 1024", airtest::ofdmOf(1024, 48000, CyclicPrefix::CP_1_8, 0)},
    };
    return all;
}

bool isLayered(uint8_t mode) {
    const LinkMode* m = linkMode(mode);
    return m && m->hierarchy != 0;
}

CarrierLinkConfig configOf(const OFDMParams& p, const std::vector<uint8_t>& declared) {
    CarrierModes m;
    m.declared = declared;
    CarrierLinkConfig c = makeCarrierLinkConfig(p, m);
    c.tx_mode = declared.front();
    return c;
}

/// Noise variance a sample at `esn0_db` on a data cell.
double sigma2(const CarrierLinkConfig& cfg, double esn0_db) {
    airtest::SignalConfig sc;
    sc.ofdm = cfg.ofdm;
    sc.mode = 8;
    sc.preamble_long_syms = cfg.air.preamble_long_syms;
    sc.esn0_db = esn0_db;
    return airtest::Signal(sc).noiseVariance();
}

void addNoise(ComplexBuf& x, size_t from, size_t to, double variance, uint64_t seed) {
    std::mt19937_64 rng(seed);
    std::normal_distribution<float> g(0.f, static_cast<float>(std::sqrt(variance / 2.0)));
    for (size_t i = from; i < std::min(to, x.size()); ++i) {
        const float re = g(rng), im = g(rng);
        x[i] += ComplexSample(re, im);
    }
}

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

/// The Mid (kind 0) or the Side (kind 1) of frame `n`: a mono Opus header, the
/// number, the kind, and bytes that follow from both.
std::vector<uint8_t> pairBytes(uint8_t toc, int kind, uint32_t n, size_t len) {
    std::vector<uint8_t> d(len);
    uint32_t h = (n * 2u + static_cast<uint32_t>(kind)) * 0x7FEB352Du + 0x846CA68Bu;
    for (size_t i = 0; i < len; ++i) {
        h ^= h >> 15;
        h *= 0x2C1B3C6Du;
        h ^= h >> 12;
        d[i] = static_cast<uint8_t>(h >> 24);
    }
    d[0] = toc;
    for (size_t i = 0; i < 4; ++i) d[1 + i] = static_cast<uint8_t>(n >> (8 * i));
    d[5] = static_cast<uint8_t>(kind);
    return d;
}
constexpr size_t kLeastBytes = 7;

// ---------------------------------------------------------------------------
// The sender
// ---------------------------------------------------------------------------

struct Sender {
    struct Frame { size_t begin; uint32_t counter; uint8_t mode; };
    CarrierLinkConfig cfg;
    CarrierTx tx;
    ComplexBuf x;
    std::vector<Frame> frames;
    double  frame_s = 0.020;
    uint8_t toc = 0xF8;                  ///< 20 ms, mono
    size_t  len[2] = {0, 0};
    std::vector<size_t> pushed_at;       ///< by frame number: the sample the next frame began at
    double  due = 0.0;                   ///< time of the next pair, seconds
    bool    pushing = true;
    size_t  markers = 0, refused = 0;

    Sender(const OFDMParams& p, const std::vector<uint8_t>& declared) : cfg(configOf(p, declared)), tx(cfg) {
        // The longest frame is taken only where the shorter ones leave no room.
        struct Kind { double s; uint8_t toc; };
        for (const Kind k : {Kind{0.020, 0xF8}, Kind{0.040, 0x10}, Kind{0.060, 0x18}}) {
            frame_s = k.s;
            toc = k.toc;
            double room[2] = {1e9, 1e9};
            for (const uint8_t m : declared) {
                if (isLayered(m)) {
                    for (int l = 0; l < 2; ++l) room[l] = std::min(room[l], layerNetBitrate(cfg, m, l) * k.s / 8.0);
                } else {
                    for (double& r : room) r = std::min(r, layerNetBitrate(cfg, m, 0) * k.s / 16.0);
                }
            }
            bool fits = true;
            for (int l = 0; l < 2; ++l) {
                len[l] = static_cast<size_t>(std::clamp(0.75 * room[l] - 4.0, 0.0, 120.0));
                fits = fits && len[l] >= kLeastBytes;
            }
            if (fits) break;
        }
    }
    bool   roomForPairs() const { return len[0] >= kLeastBytes && len[1] >= kLeastBytes; }
    double fs() const { return cfg.ofdm.sample_rate; }
    double seconds(size_t samples) const { return static_cast<double>(samples) / fs(); }
    size_t frameLen() const { return carrierFrameSamples(cfg); }

    void pushDue() {
        const double now = seconds(x.size());
        if (!pushing) { due = std::max(due, now); return; }
        while (due <= now) {
            const uint32_t n = static_cast<uint32_t>(pushed_at.size());
            const std::vector<uint8_t> mid = pairBytes(toc, 0, n, len[0]), side = pairBytes(toc, 1, n, len[1]);
            const CarrierPairPush r = tx.pushPair(0, mid.data(), mid.size(), side.data(), side.size(), n, frame_s);
            if (r == CarrierPairPush::Refused) { ++refused; return; }
            if (r == CarrierPairPush::SideMarked) ++markers;
            pushed_at.push_back(x.size());
            due += frame_s;
        }
    }
    void emitOne() {
        pushDue();
        frames.push_back({x.size(), tx.frameCounter(), tx.mode()});
        tx.emitFrame(x);
    }
    void emitFrames(size_t n) { while (n-- > 0) emitOne(); }
    void emitSeconds(double s) {
        const size_t until = x.size() + static_cast<size_t>(s * fs());
        while (x.size() < until) emitOne();
    }
    bool empty() const {
        return !tx.queuedBytes(0) && !tx.queuedBytes(1) && !tx.framesUntilSent(0) && !tx.framesUntilSent(1);
    }
    /// No more pairs, and frames until all that waits is on the air.
    void drain() {
        pushing = false;
        for (int k = 0; k < 2000 && !empty(); ++k) emitOne();
        emitFrames(2);
        pushing = true;
    }
    enum class Queue { Empty, Paced, Full };
    /// A change of mode with no packet in the queue at it, those of a live
    /// program, or 60 pairs more; ends right after it.
    void change(uint8_t mode, Queue queue = Queue::Empty, bool last_copy_only = false) {
        tx.setMode(mode);
        if (last_copy_only) tx.setAnnounce(false);
        bool burst = queue == Queue::Full;
        while (tx.pendingMode() >= 0) {
            const double left = tx.secondsUntilModeChange();
            if (last_copy_only && tx.framesUntilModeChange() == kCarrierAnnounceEveryFrames) tx.setAnnounce(true);
            // Shorter than half a cycle of the flags: a longer pause opens the numbers again, for the frames
            // of a live program are counted through it, and those here are not.
            if (queue == Queue::Empty && left < 20.0 * frame_s) pushing = false;
            if (burst && left < 1.0) {
                due -= 60 * frame_s;
                burst = false;
            }
            emitOne();
        }
        pushing = true;
    }
};

// ---------------------------------------------------------------------------
// The listener
// ---------------------------------------------------------------------------

struct Packet {
    uint32_t n = 0;          ///< its frame, from its bytes
    int      kind = 0;       ///< 0 Mid, 1 Side, from its bytes
    bool     marker = false; ///< a Side of one byte
    bool     bad = false;
    bool     known = false;
    uint32_t pair = 0;
    PacketRole role = PacketRole::Ordinary;
    size_t   fed = 0;        ///< samples given to the receiver when it came
};

struct Listener {
    const Sender& s;
    CarrierRx rx;
    std::vector<Packet> got;
    std::unordered_map<uint64_t, size_t> by_tag;
    std::vector<CarrierRxFrame> frames;
    std::vector<size_t> frame_fed;       ///< samples given when the frame was reported
    size_t unknown_amendments = 0, tags_back = 0;
    uint64_t last_tag = 0;
    size_t fed = 0;

    explicit Listener(const Sender& sender) : s(sender), rx(sender.cfg) {}

    void feed(const ComplexBuf& y, size_t from, size_t to, size_t chunk = 1024) {
        to = std::min(to, y.size());
        for (; from < to; from += std::min(chunk, to - from)) {
            const size_t n = std::min(chunk, to - from);
            rx.process(y.data() + from, n);
            fed = from + n;
            take();
        }
    }
    void take() {
        for (CarrierRxFrame& f : rx.takeFrames()) {
            frames.push_back(f);
            frame_fed.push_back(fed);
        }
        LinkPacket k;
        while (rx.pop(k)) {
            Packet p;
            p.known = k.pair_known;
            p.pair = k.pair;
            p.role = k.role;
            p.fed = fed;
            if (k.data.size() == 1) {
                p.marker = true;
                p.kind = 1;
            } else if (k.data.size() < kLeastBytes) {
                p.bad = true;
            } else {
                for (size_t i = 0; i < 4; ++i) p.n |= static_cast<uint32_t>(k.data[1 + i]) << (8 * i);
                p.kind = k.data[5] & 1;
                p.bad = k.data != pairBytes(s.toc, p.kind, p.n, k.data.size()) || p.n >= s.pushed_at.size();
            }
            if (k.tag <= last_tag) ++tags_back;
            last_tag = std::max(last_tag, k.tag);
            by_tag[k.tag] = got.size();
            got.push_back(p);
        }
        PairAmendment a;
        while (rx.popAmended(a)) {
            const auto it = by_tag.find(a.packet.tag);
            if (it == by_tag.end()) { ++unknown_amendments; continue; }
            Packet& p = got[it->second];
            p.role = a.packet.role;
            p.known = a.packet.pair_known;
            p.pair = a.packet.pair;
        }
    }
    /// The sample at which the first frame reported began: the latest sent
    /// frame with its counter that lay whole in the input by then.
    size_t lockBegin() const {
        if (frames.empty()) return std::numeric_limits<size_t>::max();
        for (size_t i = s.frames.size(); i-- > 0;)
            if (s.frames[i].counter == frames.front().counter && s.frames[i].begin + s.frameLen() <= frame_fed.front())
                return s.frames[i].begin;
        return std::numeric_limits<size_t>::max();
    }
    uint64_t lostWords(int layer) const {
        const CarrierRxLayerStats& l = rx.stats().layer[layer];
        return l.failed + l.lost;
    }
};

// ---------------------------------------------------------------------------
// The judge
// ---------------------------------------------------------------------------

struct Verdict {
    size_t count[2] = {0, 0};        ///< Mids and Sides received
    size_t missing[2] = {0, 0};      ///< pushed after the lock and never received
    size_t wrong = 0;                ///< a Mid and a Side of different frames with one number, or two of a kind
    size_t split = 0;                ///< a Mid and a Side of one frame with different numbers
    size_t unnumbered[2] = {0, 0};
    size_t steps = 0;                ///< times the number of the Mids moved against the count of frames
    int64_t largest = 0;             ///< the largest such step, frames
    size_t bad = 0;
    size_t role = 0;                 ///< a role that is not what the packet is
    size_t back = 0;                 ///< Mids whose number did not rise
    std::string text() const {
        char m[320];
        std::snprintf(m, sizeof m,
                      "Mid %zu (missing %zu, unnumbered %zu), Side %zu (missing %zu, unnumbered %zu), wrong pairs %zu, "
                      "split %zu, steps %zu (largest %lld), back %zu, roles wrong %zu, corrupt %zu",
                      count[0], missing[0], unnumbered[0], count[1], missing[1], unnumbered[1], wrong, split, steps,
                      static_cast<long long>(largest), back, role, bad);
        return m;
    }
};

Verdict judge(const Sender& s, const Listener& l, size_t from = 0) {
    Verdict v;
    const size_t begin = std::max(from, l.lockBegin());
    std::vector<uint8_t> have[2];
    for (auto& h : have) h.assign(s.pushed_at.size(), 0);
    std::unordered_map<uint32_t, uint32_t> frame_of[2];   // by number given
    std::unordered_map<uint32_t, uint32_t> number_of[2];  // by frame
    bool any = false;
    int64_t offset = 0;
    uint32_t last = 0;
    for (const Packet& p : l.got) {
        if (p.bad) { ++v.bad; continue; }
        ++v.count[p.kind];
        if (p.role != (p.kind ? PacketRole::Side : PacketRole::Mid)) ++v.role;
        if (!p.known) ++v.unnumbered[p.kind];
        if (p.marker) continue;
        have[p.kind][p.n] = 1;
        if (!p.known) continue;
        const auto put = frame_of[p.kind].emplace(p.pair, p.n);
        if (!put.second && put.first->second != p.n) ++v.wrong;
        number_of[p.kind][p.n] = p.pair;
        if (p.kind == 0) {
            const int64_t o = static_cast<int64_t>(p.pair) - p.n;
            if (any && o != offset) {
                ++v.steps;
                if (std::llabs(o - offset) > std::llabs(v.largest)) v.largest = o - offset;
            }
            if (any && p.pair <= last) ++v.back;
            any = true;
            offset = o;
            last = p.pair;
        }
    }
    for (const auto& side : frame_of[1]) {
        const auto mid = frame_of[0].find(side.first);
        if (mid != frame_of[0].end() && mid->second != side.second) ++v.wrong;
    }
    for (const auto& side : number_of[1]) {
        const auto mid = number_of[0].find(side.first);
        if (mid != number_of[0].end() && mid->second != side.second) ++v.split;
    }
    for (size_t n = 0; n < s.pushed_at.size(); ++n)
        for (int k = 0; k < 2; ++k)
            if (s.pushed_at[n] >= begin && !have[k][n]) ++v.missing[k];
    if (l.lockBegin() == std::numeric_limits<size_t>::max()) v.missing[0] = v.missing[1] = s.pushed_at.size();
    return v;
}

void checkPairs(const Verdict& v, const std::string& tag) {
    check(v.wrong == 0, tag + ": no wrong pair");
    check(v.split == 0, tag + ": the two packets of a frame have one number");
    check(v.back == 0, tag + ": the numbers rise");
    check(v.bad == 0, tag + ": every packet as sent");
}

// ---------------------------------------------------------------------------
// Without noise
// ---------------------------------------------------------------------------

void cleanRun(const Plan& plan, uint8_t mode, bool middle) {
    Sender s(plan.p, {mode});
    const std::string tag = std::string(plan.name) + " mode " + std::to_string(mode) + (middle ? ", from the middle" : "");
    if (!s.roomForPairs()) {
        std::printf("  %s: no room for pairs at this rate\n", tag.c_str());
        return;
    }
    s.emitFrames(80);
    s.drain();
    // A listener who tunes in has just missed a preamble.
    const size_t from = middle ? s.frames[27].begin + s.frameLen() / 3 : 0;
    Listener l(s);
    l.feed(s.x, from, s.x.size());
    const Verdict v = judge(s, l, from);
    const CarrierRxStats& st = l.rx.stats();
    const double locked = l.frames.empty() ? -1.0 : s.seconds(l.frame_fed.front() - from);
    std::printf("  %s: %.0f ms packets of %zu and %zu bytes, markers %zu; lock after %.2f s, codewords %llu and %llu; %s\n",
                tag.c_str(), 1000.0 * s.frame_s, s.len[0], s.len[1], s.markers, locked,
                static_cast<unsigned long long>(st.layer[0].codewords), static_cast<unsigned long long>(st.layer[1].codewords),
                v.text().c_str());
    check(st.acquisitions == 1 && st.locks_lost == 0 && l.rx.state() == CarrierRxState::Locked, tag + ": one lock that holds");
    check(l.lostWords(0) == 0 && l.lostWords(1) == 0, tag + ": no codeword lost in either layer");
    check(st.layer[0].decoded > 0 && st.layer[1].decoded > 0, tag + ": both layers carry codewords");
    check(v.missing[0] == 0 && v.missing[1] == 0, tag + ": no packet lost in either layer after the lock");
    check(v.count[0] > 0 && v.count[1] > 0, tag + ": Mids and Sides arrive");
    check(v.unnumbered[0] == 0 && v.steps == 0, tag + ": every Mid has its number, one more a frame");
    // Tuned in inside the stream, the first Sides can belong to Mids sent before the lock.
    check(v.unnumbered[1] <= (middle ? 3u : 0u), tag + ": every Side has its number");
    check(v.role == 0, tag + ": every role is right");
    check(l.unknown_amendments == 0 && l.tags_back == 0, tag + ": the tags name the packets");
    checkPairs(v, tag);
    bool reports = true;
    for (const CarrierRxFrame& f : l.frames)
        if (!f.layered || f.mode != mode || f.stereo_too_weak || !(f.margin_db[0] > f.margin_db[1])) reports = false;
    check(reports, tag + ": every frame is reported as layered, with a margin for each layer");
    check(!l.rx.stereoTooWeak(), tag + ": stereo is not too weak");
}

void clean(const Plan& plan, const std::vector<uint8_t>& modes) {
    size_t taken = 0;
    for (uint8_t mode = kLinkModeLayeredFrom; mode < kLinkModeLayeredFrom + kLinkModeLayeredCount; ++mode) {
        if (!modes.empty() && std::find(modes.begin(), modes.end(), mode) == modes.end()) continue;
        const std::string why = carrierModeProblem(configOf(plan.p, {48}), mode);
        if (!why.empty()) {
            std::printf("  %s does not take mode %u: %s\n", plan.name, mode, why.c_str());
            continue;
        }
        ++taken;
        cleanRun(plan, mode, false);
        cleanRun(plan, mode, true);
    }
    check(taken > 0, std::string(plan.name) + ": the plan takes a layered mode");
}

/// Tuning in at every frame of half a superframe: the first containers of the
/// two layers are different ones, and the pairs must be right all the same.
/// `faint`: 1 dB over the strong layer's loss point, where the weak one is dead.
void tune(const Plan& plan, uint8_t mode, bool faint) {
    Sender s(plan.p, {mode});
    s.emitFrames(60);
    s.drain();
    ComplexBuf y = s.x;
    addNoise(y, 0, y.size(), sigma2(s.cfg, faint ? static_cast<double>(linkModeLossPointDb(mode)) + 1.0 : 22.0), 21);
    double wait = 0.0;
    size_t locks = 0, wrong = 0, late = 0, steps = 0, unnumbered[2] = {0, 0}, missing = 0;
    constexpr size_t kStarts = 32;
    for (size_t k = 0; k < kStarts; ++k) {
        const size_t from = s.frames[k].begin + (k * 977) % s.frameLen();
        Listener l(s);
        l.feed(y, from, s.frames[std::min(k + 28, s.frames.size() - 1)].begin);
        const Verdict v = judge(s, l, from);
        locks += l.rx.stats().acquisitions == 1 && l.rx.stats().locks_lost == 0 ? 1 : 0;
        wrong += v.wrong + v.split + v.back + v.bad;
        steps += v.steps;
        for (int i = 0; i < 2; ++i) unnumbered[i] += v.unnumbered[i];
        // Every Mid between the first and the last that came.
        uint32_t lo = UINT32_MAX, hi = 0;
        for (const Packet& p : l.got)
            if (p.kind == 0) { lo = std::min(lo, p.n); hi = std::max(hi, p.n); }
        if (v.count[0]) missing += hi - lo + 1 - v.count[0];
        late += v.count[0] == 0 || (v.count[1] == 0) != faint ? 1 : 0;
        if (!l.frames.empty()) wait = std::max(wait, s.seconds(l.frame_fed.front() - from));
    }
    const std::string tag = std::string(plan.name) + " mode " + std::to_string(mode) + ", tuned in at 32 places" +
                            (faint ? ", 1 dB over the strong layer's loss point" : "");
    std::printf("  %s: %zu locks, the slowest %.2f s, %.0f ms packets, Mids missing %zu, wrong %zu, steps %zu, without a number: %zu Mids, %zu Sides\n",
                tag.c_str(), locks, wait, 1000.0 * s.frame_s, missing, wrong, steps, unnumbered[0], unnumbered[1]);
    check(locks == kStarts && late == 0, tag + (faint ? ": one lock and the Mid every time" : ": one lock and packets of both layers every time"));
    check(wrong == 0, tag + ": no wrong pair");
    check(missing == 0 && steps == 0, tag + ": no Mid missing and no number skipped");
}

// ---------------------------------------------------------------------------
// Loss points
// ---------------------------------------------------------------------------

/// Es/N0 in dB at 1 % loss of the decoder alone: uniform, and as strong and
/// weak layer at the ratios 1 and 2.
struct CodePoints { double uniform, strong[2], weak[2]; };

CodePoints codePoints(uint8_t base) {
    switch (base) {
    case 49: return {-1.80, {0.02, -0.99}, {5.47, 8.22}};
    case 51: return {-0.62, {1.43, 0.27}, {6.54, 9.41}};
    case 8:  return {1.58, {4.46, 2.79}, {8.62, 11.59}};
    case 10: return {3.49, {7.49, 5.20}, {10.52, 13.48}};
    default: return {4.51, {9.21, 6.45}, {11.50, 14.51}};   // 11
    }
}

/// A transmission of one mode, heard at one level after another. The first
/// seconds come at a good level, so that every run is about the locked receiver.
struct LevelRun {
    Sender s;
    size_t cut = 0, count_from = 0;
    size_t wrong = 0;
    uint64_t seed = 1;

    LevelRun(const OFDMParams& p, uint8_t mode, double seconds) : s(p, {mode}) {
        s.emitSeconds(3.0);
        cut = s.x.size();
        s.emitSeconds(3.0);          // the level settles, and the codewords across the cut end
        count_from = s.x.size();
        s.emitSeconds(seconds);
    }
    struct Rate { uint64_t words = 0, bad = 0; bool held = false; double snr = 0.0; };
    Rate at(double esn0_db, int layer) {
        ComplexBuf y = s.x;
        addNoise(y, 0, cut, sigma2(s.cfg, 25.0), 100 + seed);
        addNoise(y, cut, y.size(), sigma2(s.cfg, esn0_db), 200 + seed);
        ++seed;
        Listener l(s);
        l.feed(y, 0, count_from);
        const CarrierRxLayerStats a = l.rx.stats().layer[layer];
        const uint64_t locks = l.rx.stats().acquisitions;
        l.feed(y, count_from, y.size());
        const CarrierRxLayerStats b = l.rx.stats().layer[layer];
        Rate r;
        r.words = b.codewords - a.codewords;
        r.bad = r.words - (b.decoded - a.decoded);
        r.held = locks == 1 && l.rx.stats().acquisitions == 1 && l.rx.stats().locks_lost == 0;
        r.snr = l.rx.snrDb();
        const Verdict v = judge(s, l);
        wrong += v.wrong + v.split;
        return r;
    }
    /// The level at 1 % loss, between two levels a quarter of a dB apart.
    double point(int layer, double guess, bool& held) {
        std::map<double, double> seen;   // level: fraction lost
        const auto rate = [&](double e) {
            const auto it = seen.find(e);
            if (it != seen.end()) return it->second;
            const Rate r = at(e, layer);
            const double f = r.words == 0 ? 1.0 : std::max(static_cast<double>(r.bad), 0.3) / static_cast<double>(r.words);
            std::printf("    mode %u layer %d at %.2f dB: %llu of %llu lost (read %.2f dB%s)\n", s.cfg.tx_mode, layer, e,
                        static_cast<unsigned long long>(r.bad), static_cast<unsigned long long>(r.words), r.snr,
                        r.held ? "" : ", lock not held");
            if (f <= 0.01 && !r.held) held = false;
            return seen[e] = f;
        };
        double e = std::round(guess * 4.0) / 4.0;
        const bool up = rate(e) > 0.01;
        for (int k = 0; k < 12 && (rate(e) > 0.01) == up; ++k) e += up ? 0.5 : -0.5;
        double bad = up ? e - 0.5 : e, good = up ? e : e + 0.5;
        const double mid = 0.5 * (bad + good);
        (rate(mid) > 0.01 ? bad : good) = mid;
        const double lb = std::log(rate(bad)), lg = std::log(rate(good));
        return good - (good - bad) * (std::log(0.01) - lg) / (lb - lg);
    }
};

constexpr double kLossSeconds = 20.0;
constexpr double kLossTolerance = 1.5;

void loss(uint8_t mode) {
    const LinkMode* m = linkMode(mode);
    const Plan& plan = plans()[2];
    const int ratio = m->hierarchy - 1;
    const CodePoints strong = codePoints(m->hp_mode), weak = codePoints(m->lp_mode);
    bool held = true;
    LevelRun two(plan.p, mode, kLossSeconds);
    const double hp = two.point(0, strong.strong[ratio], held);
    const double lp = two.point(1, weak.weak[ratio], held);
    LevelRun one(plan.p, m->hp_mode, kLossSeconds);
    const double uni = one.point(0, strong.uniform, held);
    std::printf("  TABLE mode %u ratio %u: strong %.2f (decoder %.2f, table %.2f), weak %.2f (decoder %.2f, table %.2f), "
                "uniform mode %u %.2f (decoder %.2f), stereo costs %.2f dB, wrong pairs %zu\n",
                mode, m->hierarchy, hp, strong.strong[ratio], static_cast<double>(linkModeLossPointDb(mode)), lp,
                weak.weak[ratio], static_cast<double>(linkModeLpLossPointDb(mode)), m->hp_mode, uni, strong.uniform, hp - uni,
                two.wrong + one.wrong);
    const std::string tag = "mode " + std::to_string(mode);
    check(std::fabs(hp - strong.strong[ratio]) <= kLossTolerance, tag + ": the strong layer's loss point");
    check(std::fabs(lp - weak.weak[ratio]) <= kLossTolerance, tag + ": the weak layer's loss point");
    check(std::fabs(uni - strong.uniform) <= kLossTolerance, tag + ": the uniform mode's loss point");
    check(std::fabs(hp - static_cast<double>(linkModeLossPointDb(mode))) <= 0.3 &&
              std::fabs(lp - static_cast<double>(linkModeLpLossPointDb(mode))) <= 0.3,
          tag + ": both points are those of the mode table");
    check(held, tag + ": the lock holds at every level where 99 % arrive");
    check(two.wrong + one.wrong == 0, tag + ": no wrong pair at any level");
}

// ---------------------------------------------------------------------------
// The weak layer dead
// ---------------------------------------------------------------------------

/// Changes of "stereo too weak" over the frames reported: (second, state).
std::vector<std::pair<double, bool>> stereoChanges(const Listener& l) {
    std::vector<std::pair<double, bool>> out;
    bool now = false;
    for (size_t i = 0; i < l.frames.size(); ++i) {
        if (l.frames[i].stereo_too_weak == now) continue;
        now = !now;
        out.push_back({l.s.seconds(l.frame_fed[i]), now});
    }
    return out;
}

void apart(const Plan& plan, uint8_t mode) {
    const LinkMode* m = linkMode(mode);
    const double lp = codePoints(m->lp_mode).weak[m->hierarchy - 1];
    Sender s(plan.p, {mode});
    s.emitSeconds(8.0);
    const size_t a = s.x.size();
    s.emitSeconds(3.0);
    const size_t a1 = s.x.size();
    s.emitSeconds(60.0);
    const size_t b = s.x.size();
    s.emitSeconds(16.0);
    ComplexBuf y = s.x;
    addNoise(y, 0, a, sigma2(s.cfg, lp + 6.0), 11);
    addNoise(y, a, b, sigma2(s.cfg, lp - 3.0), 12);
    addNoise(y, b, y.size(), sigma2(s.cfg, lp + 6.0), 13);
    Listener l(s);
    l.feed(y, 0, a1);
    const CarrierRxStats before = l.rx.stats();
    l.feed(y, a1, b);
    const CarrierRxStats after = l.rx.stats();
    l.feed(y, b, y.size());
    const CarrierRxStats& end = l.rx.stats();
    const Verdict v = judge(s, l);
    const auto told = stereoChanges(l);
    const std::string tag = std::string(plan.name) + " mode " + std::to_string(mode) + ", 3 dB under the weak layer";
    const uint64_t strong = after.layer[0].codewords - before.layer[0].codewords;
    const uint64_t strong_bad = strong - (after.layer[0].decoded - before.layer[0].decoded);
    const uint64_t weak = after.layer[1].codewords - before.layer[1].codewords;
    const uint64_t weak_ok = after.layer[1].decoded - before.layer[1].decoded;
    std::printf("  %s: strong codewords %llu, lost %llu; weak %llu, decoded %llu; locks %llu, lost %llu; %s\n", tag.c_str(),
                static_cast<unsigned long long>(strong), static_cast<unsigned long long>(strong_bad),
                static_cast<unsigned long long>(weak), static_cast<unsigned long long>(weak_ok),
                static_cast<unsigned long long>(end.acquisitions), static_cast<unsigned long long>(end.locks_lost), v.text().c_str());
    for (const auto& t : told)
        std::printf("    stereo %s at %.2f s (level down at %.2f s, back at %.2f s)\n", t.second ? "too weak" : "back", t.first,
                    s.seconds(a), s.seconds(b));
    check(end.acquisitions == 1 && end.locks_lost == 0, tag + ": the lock holds");
    check(strong > 100 && 100 * strong_bad <= strong, tag + ": the strong layer loses at most 1 %");
    check(weak > 50 && weak_ok == 0, tag + ": every weak codeword fails");
    check(told.size() == 2 && told[0].second && !told[1].second, tag + ": stereo too weak once, and gone once");
    if (told.size() == 2) {
        check(told[0].first >= s.seconds(a) && told[0].first <= s.seconds(a) + 5.0, tag + ": it comes within 5 s");
        check(told[1].first >= s.seconds(b) && told[1].first <= s.seconds(b) + 14.0, tag + ": it goes within 14 s");
    }
    check(end.stereo_too_weak == 1, tag + ": counted once");
    checkPairs(v, tag);
}

/// Tuning in, the lock, and an announced change, at a level where the weak
/// layer is dead and at one where it is alive.
void dead(const Plan& plan) {
    const uint8_t mode = 60, other = 10;
    const double lp = codePoints(10).weak[1];
    Sender s(plan.p, {mode, other});
    s.tx.setAnnounce(true);
    s.emitSeconds(2.0);
    s.change(other);
    s.emitSeconds(3.0);
    s.change(mode);
    s.emitSeconds(3.0);
    s.drain();
    struct Seen { double lock = -1.0; uint64_t acquisitions = 0, lost = 0, told = 0, moves = 0, strong_bad = 0, weak_ok = 0; std::vector<size_t> changes; };
    size_t same_lock = 0, runs = 0;
    for (const size_t from : {size_t{0}, s.frames[9].begin + 100, s.frames[22].begin + 700}) {
        Seen seen[2];
        for (int alive = 0; alive < 2; ++alive) {
            ComplexBuf y = s.x;
            // One noise at two levels.
            addNoise(y, 0, y.size(), sigma2(s.cfg, alive ? lp + 3.0 : lp - 3.0), 31);
            Listener l(s);
            l.feed(y, from, y.size());
            Seen& r = seen[alive];
            const CarrierRxStats& st = l.rx.stats();
            r.lock = s.seconds(l.lockBegin() - from);
            r.acquisitions = st.acquisitions;
            r.lost = st.locks_lost;
            r.told = st.changes_told;
            r.moves = st.lock_moves;
            r.strong_bad = l.lostWords(0);
            r.weak_ok = st.layer[1].decoded;
            for (size_t i = 1; i < l.frames.size(); ++i)
                if (l.frames[i].mode != l.frames[i - 1].mode) r.changes.push_back(l.frames.size() - i);
            const Verdict v = judge(s, l, from);
            const std::string tag = std::string(plan.name) + ", weak layer " + (alive ? "alive" : "dead") + ", from sample " + std::to_string(from);
            std::printf("  %s: lock %.2f s in, locks %llu, lost %llu, changes told %llu, lock moves %llu, strong lost %llu, "
                        "weak decoded %llu; %s\n",
                        tag.c_str(), r.lock, static_cast<unsigned long long>(r.acquisitions), static_cast<unsigned long long>(r.lost),
                        static_cast<unsigned long long>(r.told), static_cast<unsigned long long>(r.moves),
                        static_cast<unsigned long long>(r.strong_bad), static_cast<unsigned long long>(r.weak_ok), v.text().c_str());
            checkPairs(v, tag);
            check(v.missing[0] == 0, tag + ": no Mid lost");
        }
        const std::string tag = std::string(plan.name) + ", from sample " + std::to_string(from);
        check(seen[0].weak_ok == 0 && seen[1].weak_ok > 0, tag + ": the weak layer is dead in one run and alive in the other");
        check(seen[0].acquisitions == 1 && seen[1].acquisitions == 1 && seen[0].lost == 0 && seen[1].lost == 0, tag + ": one lock in both");
        check(seen[0].told == seen[1].told && seen[0].moves == seen[1].moves && seen[0].changes == seen[1].changes,
              tag + ": the changes come at the same frames in both");
        check(seen[0].changes.size() == 2, tag + ": both changes are followed");
        ++runs;
        same_lock += seen[0].lock == seen[1].lock ? 1 : 0;
    }
    check(same_lock == runs, std::string(plan.name) + ": the lock comes at the same frame in every run");
}

// ---------------------------------------------------------------------------
// Mode changes
// ---------------------------------------------------------------------------

struct ChangeSeen {
    uint64_t strong_bad = 0, weak_bad = 0, locks_lost = 0, moves = 0, sides_dropped = 0;
    size_t   frames_wrong = 0;     ///< frames from the change on that were read in another mode or not at all
    double   mids_lost_s = 0.0;    ///< program time of the Mids that never came
    double   words_a_frame = 0.0;  ///< strong codewords
    Verdict  v;
};

ChangeSeen oneChange(const Plan& plan, uint8_t from, uint8_t to, bool told, Sender::Queue queue = Sender::Queue::Empty) {
    // The queue is laid out for both modes of the comparison.
    Sender s(plan.p, {from, to});
    s.tx.setAnnounce(told);
    s.emitSeconds(4.0);
    s.change(to, queue);
    const size_t at = s.frames.back().begin;
    s.emitSeconds(12.0);
    s.drain();
    ComplexBuf y = s.x;
    addNoise(y, 0, y.size(), sigma2(s.cfg, 22.0), 41);
    Listener l(s);
    l.feed(y, 0, y.size());
    ChangeSeen c;
    c.v = judge(s, l);
    c.strong_bad = l.lostWords(0);
    c.weak_bad = l.lostWords(1);
    c.locks_lost = l.rx.stats().locks_lost;
    c.moves = l.rx.stats().lock_moves;
    c.sides_dropped = s.tx.stats().weak_packets_dropped;
    c.mids_lost_s = static_cast<double>(c.v.missing[0]) * s.frame_s;
    c.words_a_frame = static_cast<double>(l.rx.stats().layer[0].codewords) / static_cast<double>(std::max<size_t>(l.frames.size(), 1));
    size_t sent = 0, right = 0;
    for (const Sender::Frame& f : s.frames) sent += f.begin >= at ? 1 : 0;
    for (const CarrierRxFrame& f : l.frames) right += f.mode == to ? 1 : 0;
    c.frames_wrong = sent > right ? sent - right : 0;
    std::printf("  %s, %u to %u %s: strong lost %llu, weak lost %llu, locks lost %llu, moves %llu, frames of the new mode "
                "missed %zu, markers %zu, Sides dropped by the sender %llu; %s\n",
                plan.name, from, to, told ? "announced" : "missed", static_cast<unsigned long long>(c.strong_bad),
                static_cast<unsigned long long>(c.weak_bad), static_cast<unsigned long long>(c.locks_lost),
                static_cast<unsigned long long>(c.moves), c.frames_wrong, s.markers,
                static_cast<unsigned long long>(c.sides_dropped), c.v.text().c_str());
    return c;
}

double frameSeconds(const Plan& plan, uint8_t mode) {
    const CarrierLinkConfig cfg = configOf(plan.p, {mode});
    return static_cast<double>(carrierFrameSamples(cfg)) / cfg.ofdm.sample_rate;
}

void change(const Plan& plan, uint8_t from, uint8_t to, bool told) {
    const std::string tag = std::string(plan.name) + ", " + std::to_string(from) + " to " + std::to_string(to) +
                            (told ? ", announced" : ", missed");
    // The uniform change of the same strong codes.
    const auto strongOf = [](uint8_t m) { return isLayered(m) ? linkMode(m)->hp_mode : m; };
    const uint8_t uf = strongOf(from);
    uint8_t ut = strongOf(to);
    if (ut == uf) ut = uf == 10 ? 12 : 10;
    // A change nobody announces meets a live queue; one that is announced loses
    // nothing with an empty queue here, and with a full one in queued().
    const Sender::Queue queue = told ? Sender::Queue::Empty : Sender::Queue::Paced;
    const ChangeSeen plain = oneChange(plan, uf, ut, told, queue);
    const ChangeSeen c = oneChange(plan, from, to, told, queue);
    checkPairs(c.v, tag);
    check(c.locks_lost <= plain.locks_lost, tag + ": no lock lost that a uniform change keeps");
    if (told) {
        check(c.strong_bad == 0 && c.weak_bad == 0 && c.frames_wrong == 0, tag + ": no codeword lost in either layer");
        check(c.v.missing[0] == 0 && c.v.missing[1] == 0, tag + ": no packet lost");
        check(c.v.unnumbered[0] == 0 && c.v.unnumbered[1] == 0, tag + ": every packet has its number");
        check(c.v.steps == 0, tag + ": the numbers go on as if nothing had changed");
    } else {
        // The look that finds the new word starts a frame sooner or later with the noise.
        const double frame_s = frameSeconds(plan, to);
        check(static_cast<double>(c.strong_bad) <= static_cast<double>(plain.strong_bad) + std::ceil(c.words_a_frame),
              tag + ": no more strong codewords lost than at a uniform change");
        check(c.mids_lost_s <= plain.mids_lost_s + frame_s, tag + ": no more of the Mid lost than at a uniform change");
        check(c.frames_wrong <= plain.frames_wrong + 1, tag + ": the change is found as soon as a uniform one");
    }
}

/// A change between a uniform and a layered mode with a full queue.
void queued(const Plan& plan) {
    for (const bool layered_after : {false, true}) {
        for (const bool told : {true, false}) {
            const uint8_t from = layered_after ? 10 : 60, to = layered_after ? 60 : 10;
            const ChangeSeen c = oneChange(plan, from, to, told, Sender::Queue::Full);
            const std::string tag = std::string(plan.name) + ", " + std::to_string(from) + " to " + std::to_string(to) +
                                    " with a full queue" + (told ? ", announced" : ", missed");
            checkPairs(c.v, tag);
            if (!told) continue;
            check(c.strong_bad == 0 && c.weak_bad == 0, tag + ": no codeword lost");
            check(c.v.missing[0] == 0, tag + ": every Mid arrives");
            check(c.v.missing[1] <= c.sides_dropped, tag + ": no Side missing but those the sender dropped");
            check(c.v.unnumbered[0] == 0, tag + ": every Mid has its number");
            check(c.v.steps == 0, tag + ": the numbers go on as if nothing had changed");
        }
    }
}

/// Ten changes, each unannounced or (`late`) announced by its last copy only.
void missed(const Plan& plan, uint8_t a, uint8_t b, bool late) {
    Sender s(plan.p, {a, b});
    s.emitSeconds(4.0);
    for (int k = 0; k < 10; ++k) {
        s.change(k % 2 ? a : b, Sender::Queue::Paced, late);
        s.emitSeconds(4.0);
    }
    s.drain();
    ComplexBuf y = s.x;
    addNoise(y, 0, y.size(), sigma2(s.cfg, 22.0), 51);
    Listener l(s);
    l.feed(y, 0, y.size());
    const Verdict v = judge(s, l);
    const CarrierRxStats& st = l.rx.stats();
    const std::string tag = std::string(plan.name) + (late ? ", ten changes announced late" : ", ten missed changes") + " between " +
                            std::to_string(a) + " and " + std::to_string(b);
    std::printf("  %s: told %llu, moves %llu, locks lost %llu, strong lost %llu of %llu, weak lost %llu of %llu; %s\n", tag.c_str(),
                static_cast<unsigned long long>(st.changes_told), static_cast<unsigned long long>(st.lock_moves), static_cast<unsigned long long>(st.locks_lost),
                static_cast<unsigned long long>(l.lostWords(0)), static_cast<unsigned long long>(st.layer[0].codewords),
                static_cast<unsigned long long>(l.lostWords(1)), static_cast<unsigned long long>(st.layer[1].codewords), v.text().c_str());
    if (late) check(st.changes_told == 10 && st.lock_moves + st.locks_lost == 0, tag + ": every change is followed");
    else check(st.lock_moves + st.locks_lost >= 10, tag + ": every change is met without being told");
    checkPairs(v, tag);
}

// ---------------------------------------------------------------------------
// Holes
// ---------------------------------------------------------------------------

void hole(const Plan& plan, uint8_t mode) {
    Sender s(plan.p, {mode});
    s.emitSeconds(22.0);
    s.drain();
    enum Kind { Reported, Unreported, Silence };
    const char* const names[] = {"samples missing, reported", "samples missing, not reported", "silence"};
    size_t unnumbered = 0, sides = 0;
    for (const Kind kind : {Reported, Unreported, Silence}) {
        for (const double length : {0.05, 0.2, 0.5, 1.0, 2.0, 5.0}) {
            const size_t a = static_cast<size_t>(9.0 * s.fs()) + 123, b = a + static_cast<size_t>(length * s.fs());
            ComplexBuf y = s.x;
            if (kind == Silence) std::fill(y.begin() + static_cast<ptrdiff_t>(a), y.begin() + static_cast<ptrdiff_t>(b), ComplexSample(0.f, 0.f));
            addNoise(y, 0, y.size(), sigma2(s.cfg, 22.0), 61);
            Listener l(s);
            if (kind == Silence) {
                l.feed(y, 0, y.size());
            } else {
                l.feed(y, 0, a);
                if (kind == Reported) l.rx.notifySamplesLost();
                l.feed(y, b, y.size());
            }
            const Verdict v = judge(s, l, b + static_cast<size_t>(4.0 * s.fs()));
            const CarrierRxStats& st = l.rx.stats();
            char tag[160];
            std::snprintf(tag, sizeof tag, "%s mode %u, %.2f s, %s", plan.name, mode, length, names[kind]);
            std::printf("  %s: locks %llu, lost %llu, moves %llu; %s\n", tag, static_cast<unsigned long long>(st.acquisitions),
                        static_cast<unsigned long long>(st.locks_lost), static_cast<unsigned long long>(st.lock_moves), v.text().c_str());
            checkPairs(v, tag);
            check(v.missing[0] == 0 && v.missing[1] == 0, std::string(tag) + ": no packet lost from 4 s after it on");
            check(l.rx.state() == CarrierRxState::Locked, std::string(tag) + ": locked at the end");
            unnumbered += v.unnumbered[1];
            sides += v.count[1];
        }
    }
    std::printf("  %s mode %u: %zu of %zu Sides without a number over all holes\n", plan.name, mode, unnumbered, sides);
    check(50 * unnumbered <= sides, std::string(plan.name) + ": at least 98 % of the Sides are numbered");
}

}  // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "first";
    const auto number = [&](int i) { return i < argc ? std::atoi(argv[i]) : 0; };
    const auto planAt = [&](int i) -> const Plan& {
        return plans()[std::min<size_t>(static_cast<size_t>(std::max(number(i), 0)), plans().size() - 1)];
    };
    const auto modeAt = [&](int i) { return static_cast<uint8_t>(number(i)); };
    if (what == "first") {
        cleanRun(plans()[0], 60, false);
        cleanRun(plans()[2], 56, false);
    } else if (what == "clean") {
        std::vector<uint8_t> modes;
        for (int i = 3; i < argc; ++i) modes.push_back(modeAt(i));
        clean(planAt(2), modes);
    } else if (what == "tune") {
        tune(planAt(2), modeAt(3), number(4) != 0);
    } else if (what == "loss") {
        for (int i = 2; i < argc; ++i) loss(modeAt(i));
    } else if (what == "apart") {
        apart(planAt(2), modeAt(3));
    } else if (what == "dead") {
        dead(planAt(2));
    } else if (what == "change") {
        change(planAt(5), modeAt(2), modeAt(3), number(4) != 0);
    } else if (what == "missed") {
        missed(planAt(2), modeAt(3), modeAt(4), number(5) != 0);
    } else if (what == "hole") {
        hole(planAt(2), modeAt(3));
    } else if (what == "queued") {
        queued(planAt(2));
    } else {
        std::printf("unknown part: %s\n", what.c_str());
        return 2;
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 && g_checks > 0 ? 0 : 1;
}
