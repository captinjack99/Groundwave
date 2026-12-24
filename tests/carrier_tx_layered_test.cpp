/**
 * @file carrier_tx_layered_test.cpp
 * @brief CarrierTx in layered modes: two packet queues, their room and rates,
 *        mode changes, the pair helper, and the hold it assumes. Frames are
 *        demodulated at known timing and decoded with AirLayeredDecoder.
 *
 * One part a run: flags <fft> | budget | rate <fft> | changes | pairs <fft> |
 * hold <fft> | plan.
 */
#include "carrier_link.hpp"
#include "papr_reducer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;
void check(bool ok, const char* what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what); }
}

OFDMParams planOf(int fft) {
    OFDMParams p;
    p.fft_size = static_cast<uint16_t>(fft);
    p.sample_rate = fft == 64 ? 12000u : fft == 128 ? 24000u : 48000u;
    if (fft == 64) p.cp_samples = 8;
    return p;
}

OFDMParams ssbParams() {
    OFDMParams p;
    p.fft_size = 256;
    p.sample_rate = 8000;
    CarrierRun r; r.first_freq = -38; r.count = 77;
    p.explicit_runs = {r};
    return p;
}

std::vector<uint8_t> layeredModes() {
    std::vector<uint8_t> v;
    for (size_t i = 0; i < kLinkModeLayeredCount; ++i) v.push_back(static_cast<uint8_t>(kLinkModeLayeredFrom + i));
    return v;
}

CarrierLinkConfig configOf(const OFDMParams& o, uint8_t start, std::vector<uint8_t> declared = {}) {
    CarrierModes m;
    m.declared = declared.empty() ? layeredModes() : declared;
    m.declared.push_back(start);
    CarrierLinkConfig c = makeCarrierLinkConfig(o, m);
    c.tx_mode = start;
    return c;
}

AirStreamConfig streamConfig(const CarrierLinkConfig& c) {
    AirStreamConfig sc;
    sc.plan = c.air.plan;
    sc.mode = c.tx_mode;
    sc.interleaver_seed = c.air.interleaver_seed;
    sc.P_pre = c.air.preamble_every_frames;
    return sc;
}

struct Rx {
    CarrierLinkConfig cfg;
    OFDMDemodulator   demod;
    AirPilotSigns     signs;
    AirLayeredDecoder dec;
    LinkDepacketizer  sink[2];
    std::vector<LinkPacket> got[2];
    std::vector<LinkPacket> service;
    bool have_pre = false;
    uint64_t failed = 0, lost = 0;
    explicit Rx(const CarrierLinkConfig& c)
        : cfg(c), demod(c.ofdm), signs(c.air.pilots, airWordEncode(c.tx_mode, 0), 0), dec(streamConfig(c)) {
        demod.setPilotSignSource(signs.source());
        sink[0].keepServiceApart(true);
    }

    bool feed(const ComplexBuf& x, bool preamble, uint64_t Z, uint32_t f, uint8_t mode) {
        const size_t sym = cfg.ofdm.symbolLength();
        const size_t S = cfg.air.frame.symbols, K = cfg.air.preamble_long_syms;
        size_t pos = 0;
        if (preamble) {
            const size_t shortn = carrierPreambleShortSamples(cfg);
            const ComplexBuf longs(x.begin() + static_cast<std::ptrdiff_t>(shortn),
                                   x.begin() + static_cast<std::ptrdiff_t>(shortn + K * sym));
            if (!demod.processPreamble(longs, have_pre ? PreambleUse::Refresh : PreambleUse::Acquire, K)) return false;
            have_pre = true;
            pos = carrierPreambleSamples(cfg);
        }
        if (!have_pre || x.size() != pos + S * sym) return false;
        signs.setWord(airWordEncode(mode, 0));
        signs.setFrame(f);
        const size_t D = demod.allocation().dataCount();
        ComplexBuf one(sym), eq, cells;
        demod.beginFrame();
        for (size_t s = 0; s < S; ++s) {
            one.assign(x.begin() + static_cast<std::ptrdiff_t>(pos + s * sym),
                       x.begin() + static_cast<std::ptrdiff_t>(pos + (s + 1) * sym));
            if (!demod.demodulate(one, eq) || eq.size() != D) return false;
            cells.insert(cells.end(), eq.begin(), eq.end());
        }
        const std::vector<float> nv(cells.size(), 1e-3f);
        const AirLayeredFrameReport r = dec.feedFrame(Z, f, cells.data(), nv.data(), sink[0], sink[1]);
        failed += r.strong.failed + r.weak.failed;
        lost += r.strong.lost + r.weak.lost;
        LinkPacket p;
        for (int l = 0; l < 2; ++l)
            while (sink[l].pop(p)) got[l].push_back(p);
        while (sink[0].popService(p)) service.push_back(p);
        return r.accepted;
    }
};

// Emit the next frame and, with a receiver, give it to that.
bool sendOne(CarrierTx& tx, Rx* rx) {
    const bool pre = tx.nextFrameHasPreamble();
    const uint64_t Z = tx.superframe();
    const uint32_t f = tx.frameCounter();
    const uint8_t mode = tx.mode();
    ComplexBuf x;
    tx.emitFrame(x);
    return !rx || rx->feed(x, pre, Z, f, mode);
}

bool sendAll(CarrierTx& tx, Rx& rx) {
    for (int k = 0; k < 4000; ++k) {
        if (!tx.queuedBytes(0) && !tx.queuedBytes(1) && !tx.framesUntilSent(0) && !tx.framesUntilSent(1))
            return true;
        if (!sendOne(tx, &rx)) return false;
    }
    return false;
}

struct Sent {
    std::vector<uint8_t> data;
    uint8_t flags;
    uint8_t stream;
};

bool same(const std::vector<LinkPacket>& got, const std::vector<Sent>& sent, size_t count) {
    if (got.size() != count || count > sent.size()) return false;
    for (size_t i = 0; i < count; ++i)
        if (got[i].data != sent[i].data || got[i].flags != sent[i].flags || got[i].stream != sent[i].stream)
            return false;
    return true;
}

// Push `n` packets of `len` bytes on `layer`, numbered and flagged.
void queue(CarrierTx& tx, std::vector<Sent>& sent, int layer, size_t n, size_t len) {
    for (size_t i = 0; i < n; ++i) {
        Sent s;
        const size_t k = sent.size();
        s.data.resize(len + k % 7);
        for (size_t j = 0; j < s.data.size(); ++j) s.data[j] = static_cast<uint8_t>(k * 31 + j * 7 + layer);
        // A packet that may go out in a uniform mode takes no flags of 3.
        const bool layered = tx.mode() >= kLinkModeLayeredFrom &&
                             (tx.pendingMode() < 0 || tx.pendingMode() >= kLinkModeLayeredFrom);
        s.flags = layered ? kPairFlagSequence[k % 64] : static_cast<uint8_t>(k % 3);
        s.stream = static_cast<uint8_t>(k % 7);
        if (!tx.push(s.stream, s.data.data(), s.data.size(), s.flags, layer)) { check(false, "push accepted"); return; }
        sent.push_back(std::move(s));
    }
}

// ---------------------------------------------------------------------
void partFlags(int fft) {
    for (const uint8_t mode : layeredModes()) {
        const CarrierLinkConfig cfg = configOf(planOf(fft), mode);
        CarrierTx tx(cfg);
        Rx rx(cfg);
        std::vector<Sent> sent[2];
        queue(tx, sent[0], 0, 40, 60);
        queue(tx, sent[1], 1, 40, 60);
        check(sendAll(tx, rx), "every frame demodulated and decoded");
        const bool ok = same(rx.got[0], sent[0], sent[0].size()) && same(rx.got[1], sent[1], sent[1].size()) &&
                        rx.failed == 0 && rx.lost == 0;
        check(ok, "both queues arrive whole, in order, with their flags");
        check(rx.got[1].empty() || rx.got[1].front().layer == 1, "weak packets are of layer 1");
        const CarrierTxStats& s = tx.stats();
        check(s.layer[0].codewords > 0 && s.layer[1].codewords > 0 &&
              s.codewords == s.layer[0].codewords + s.layer[1].codewords &&
              s.payload_bytes == s.layer[0].payload_bytes + s.layer[1].payload_bytes &&
              s.padding_bytes == s.layer[0].padding_bytes + s.layer[1].padding_bytes,
              "the statistics count each layer");
        std::printf("  FFT %d mode %u: %zu + %zu packets\n", fft, mode, rx.got[0].size(), rx.got[1].size());
    }
}

// ---------------------------------------------------------------------
double frameSeconds(const CarrierTx& tx) {
    return static_cast<double>(tx.nextFrameSamples()) / tx.config().ofdm.sample_rate;
}

// Feed each layer `load` times its net rate for `seconds` of air time.
struct Fed {
    double share[2];                  // bytes taken against the layer's rate
    std::vector<size_t> strong_queue; // after every frame
    uint64_t refused = 0;
    double t = 0.0;
};

Fed feedLoads(const CarrierLinkConfig& cfg, double load0, double load1, double seconds) {
    CarrierTx tx(cfg);
    Fed r;
    const double load[2] = {load0, load1};
    double owed[2] = {0.0, 0.0};
    const size_t len = 40;
    const std::vector<uint8_t> data(len, 0x6B);
    const double rate[2] = {layerNetBitrate(cfg, cfg.tx_mode, 0) / 8.0, layerNetBitrate(cfg, cfg.tx_mode, 1) / 8.0};
    while (r.t < seconds) {
        const double dt = frameSeconds(tx);
        for (int l = 0; l < 2; ++l) {
            owed[l] += load[l] * rate[l] * dt;
            while (owed[l] >= len + 4) {
                if (!tx.push(0, data.data(), len, 0, l)) ++r.refused;
                owed[l] -= len + 4;
            }
        }
        sendOne(tx, nullptr);
        r.t += dt;
        r.strong_queue.push_back(tx.queuedBytes(0));
    }
    for (int l = 0; l < 2; ++l)
        r.share[l] = static_cast<double>(tx.stats().layer[l].payload_bytes) / (rate[l] * r.t);
    return r;
}

void partBudget() {
    const struct { int fft; uint8_t mode; } cases[] = { {64, 60}, {256, 58} };
    for (const auto& c : cases) {
        const CarrierLinkConfig cfg = configOf(planOf(c.fft), c.mode);
        const double loads[][2] = { {0.99, 0.99}, {0.99, 0.4}, {0.4, 0.99} };
        for (const auto& l : loads) {
            const Fed f = feedLoads(cfg, l[0], l[1], 61.0);
            std::printf("  FFT %d mode %u load %.2f/%.2f: carried %.4f/%.4f of the rate in %.0f s\n", c.fft, c.mode,
                        l[0], l[1], f.share[0], f.share[1], f.t);
            check(f.refused == 0, "nothing refused within the budget");
            for (int k = 0; k < 2; ++k)
                check(std::fabs(f.share[k] - l[k]) < 0.02, "each layer carries its load to within 2 % of its rate");
        }
        const Fed idle = feedLoads(cfg, 0.9, 0.0, 61.0), over = feedLoads(cfg, 0.9, 1.6, 61.0);
        std::printf("  FFT %d mode %u weak overfull: weak carries %.4f of its rate\n", c.fft, c.mode, over.share[1]);
        check(over.share[1] > 0.98 && over.share[1] < 1.02, "a full weak layer carries its rate");
        check(idle.strong_queue == over.strong_queue, "the strong layer's delay does not depend on the weak one");
    }
}

// ---------------------------------------------------------------------
void partRate(int fft) {
    for (const uint8_t mode : layeredModes()) {
        const CarrierLinkConfig cfg = configOf(planOf(fft), mode);
        CarrierTx tx(cfg);
        const std::vector<uint8_t> data(1000, 0x3C);
        uint64_t samples = 0, before[2] = {0, 0};
        for (int i = 0; i < 64 * 3; ++i) {
            if (i == 64)
                for (int l = 0; l < 2; ++l)
                    before[l] = tx.stats().layer[l].payload_bytes + tx.stats().layer[l].padding_bytes;
            for (int l = 0; l < 2; ++l)
                while (tx.queuedBytes(l) < tx.framePayloadBytes(l) + 2000)
                    if (!tx.push(0, data.data(), data.size(), 0, l)) break;
            ComplexBuf x;
            const size_t n = tx.emitFrame(x);
            if (i >= 64) samples += n;
        }
        const double air = static_cast<double>(samples) / cfg.ofdm.sample_rate;
        double sum = 0.0;
        for (int l = 0; l < 2; ++l) {
            const uint64_t bytes = tx.stats().layer[l].payload_bytes + tx.stats().layer[l].padding_bytes - before[l];
            const double measured = 8.0 * static_cast<double>(bytes) / air;
            const double predicted = layerNetBitrate(cfg, mode, l);
            sum += predicted;
            std::printf("  FFT %d mode %u layer %d: %.1f predicted, %.1f counted\n", fft, mode, l, predicted, measured);
            check(predicted > 0.0 && std::fabs(predicted - measured) < 0.01 * measured,
                  "layerNetBitrate is the counted rate within 1 %");
        }
        check(std::fabs(carrierNetBitrate(cfg, mode) - sum) < 1e-6, "a layered mode's rate is the sum");
    }
    const CarrierLinkConfig cfg = configOf(planOf(fft), 8);
    check(layerNetBitrate(cfg, 8, 0) == carrierNetBitrate(cfg, 8) && layerNetBitrate(cfg, 8, 0) > 0.0 &&
          layerNetBitrate(cfg, 8, 1) == 0.0 && layerNetBitrate(cfg, 8, 2) == 0.0,
          "a uniform mode has one layer");
}

// ---------------------------------------------------------------------
// Schedule `mode` and send, with both layers fed, until it is in force.
bool changeTo(CarrierTx& tx, Rx& rx, uint8_t mode, std::vector<Sent> (&sent)[2], bool overfill_weak = false) {
    if (!tx.setMode(mode) || tx.pendingMode() != mode) return false;
    const uint64_t at = tx.pendingSuperframe();
    if (!rx.dec.setMode(at, mode)) return false;
    int k = 0;
    while (tx.superframe() < at || tx.pendingMode() >= 0) {
        if (tx.queuedBytes(0) < 100) queue(tx, sent[0], 0, 2, 50);
        if (tx.mode() >= kLinkModeLayeredFrom) {
            if (overfill_weak && tx.queuedBytes(1) < 30000) queue(tx, sent[1], 1, 20, 500);
            else if (!overfill_weak && tx.queuedBytes(1) < 100) queue(tx, sent[1], 1, 2, 50);
        }
        if (!sendOne(tx, &rx) || ++k > 1000) return false;
    }
    return tx.mode() == mode;
}

void checkBoth(Rx& rx, const std::vector<Sent> (&sent)[2], uint64_t dropped, const char* what) {
    std::printf("  %s: %zu of %zu strong, %zu of %zu weak, %llu dropped\n", what, rx.got[0].size(), sent[0].size(),
                rx.got[1].size(), sent[1].size(), static_cast<unsigned long long>(dropped));
    check(same(rx.got[0], sent[0], sent[0].size()), "every strong packet arrives");
    check(rx.got[1].size() + dropped == sent[1].size(), "weak packets arrive or are counted as dropped");
    check(rx.failed == 0 && rx.lost == 0, "no codeword failed or lost");
}

void partChanges() {
    const std::vector<uint8_t> modes = {8, 26, 56, 58, 60, 62};
    const CarrierLinkConfig cfg = configOf(planOf(256), 8, modes);
    {
        CarrierTx tx(cfg);
        Rx rx(cfg);
        tx.setAnnounce(true);
        std::vector<Sent> sent[2];
        const uint8_t b[4] = {1, 2, 3, 4};
        check(!tx.push(0, b, 4, 0, 1), "a uniform mode refuses the weak layer");
        check(!tx.push(0, b, 4, 3) && !tx.push(0, b, 4, 0, 2) && !tx.push(0, b, 4, 4), "flags and layer refusals");
        check(tx.queuedBytes(0) == 0 && tx.queuedBytes(1) == 0 && tx.framePayloadBytes(1) == 0,
              "nothing queued, no weak room in a uniform mode");
        for (int k = 0; k < 3; ++k) sendOne(tx, &rx);
        check(changeTo(tx, rx, 56, sent), "uniform to layered");
        check(tx.framePayloadBytes(1) > 0 && tx.framePayloadBytes(0) > 0, "room in both layers");
        check(changeTo(tx, rx, 60, sent), "layered to layered");
        check(changeTo(tx, rx, 62, sent), "layered to layered, another strong code");
        check(tx.stats().change_copies > 0, "a change from a layered mode is announced");
        check(sendAll(tx, rx), "drained");
        checkBoth(rx, sent, tx.stats().weak_packets_dropped, "uniform, layered, layered");
        check(tx.stats().weak_packets_dropped == 0, "nothing dropped while the weak layer lasts");
        check(changeTo(tx, rx, 26, sent, true), "layered to uniform");
        check(tx.queuedBytes(1) == 0 && tx.framesUntilSent(1) == 0, "the weak queue is gone");
        check(tx.stats().weak_packets_dropped > 0, "what waited for the weak layer is counted");
        check(sendAll(tx, rx), "drained");
        checkBoth(rx, sent, tx.stats().weak_packets_dropped, "to uniform with a full weak queue");
        const uint64_t dropped = tx.stats().weak_packets_dropped;
        check(changeTo(tx, rx, 58, sent), "and layered again");
        check(sendAll(tx, rx), "drained");
        checkBoth(rx, sent, dropped, "layered again");
        check(!rx.service.empty(), "the announcements travel in the strong layer");
    }
    // restart, a hole, the peak reducer, and reset, all in a layered mode.
    {
        CarrierLinkConfig c = cfg;
        c.tx_mode = 60;
        CarrierTx tx(c);
        std::vector<Sent> before[2];
        queue(tx, before[0], 0, 5, 40);
        for (int k = 0; k < 3; ++k) sendOne(tx, nullptr);
        const uint32_t P = c.air.preamble_every_frames;
        for (int which = 0; which < 2; ++which) {
            while (tx.queuedBytes(0) || tx.queuedBytes(1)) sendOne(tx, nullptr);
            if (which == 0) {
                check(tx.restart({tx.superframe() + 2, 0}), "restart in a layered mode");
            } else {
                while (tx.frameCounter() % P != 1 % P) sendOne(tx, nullptr);
                tx.markDiscontinuity();
                check(tx.nextFrameHasPreamble(), "a preamble follows a hole");
            }
            Rx rx(c);
            std::vector<Sent> sent[2];
            queue(tx, sent[0], 0, 20, 60);
            queue(tx, sent[1], 1, 20, 60);
            check(sendAll(tx, rx), "drained");
            checkBoth(rx, sent, 0, which ? "after a hole" : "after a restart");
        }
        // A jump that reaches a change to a uniform mode ends the weak layer.
        std::vector<Sent> sent[2];
        queue(tx, sent[1], 1, 30, 500);
        check(tx.setMode(8), "schedule a uniform mode");
        const uint64_t at = tx.pendingSuperframe();
        check(tx.restart({at, 0}, 8), "restart at it");
        const uint64_t was = tx.stats().weak_packets_dropped;
        sendOne(tx, nullptr);
        check(tx.queuedBytes(1) == 0 && tx.stats().weak_packets_dropped > was, "a jump drops the weak queue");
        check(tx.restart({at + 2, 0}, 60), "restart layered");
        queue(tx, sent[0], 0, 3, 40);
        queue(tx, sent[1], 1, 3, 40);
        tx.reset();
        check(tx.queuedBytes(0) == 0 && tx.queuedBytes(1) == 0 && tx.stats().frames == 0 &&
              tx.stats().layer[1].codewords == 0 && tx.stats().weak_packets_dropped == 0 && tx.mode() == 60,
              "reset empties both queues and the statistics");
    }
    {
        CarrierLinkConfig c = cfg;
        c.tx_mode = 60;
        c.ofdm.papr_reserve_fraction = 0.05f;
        c = configOf(c.ofdm, 60, modes);
        CarrierTx tx(c), plain(c);
        const SubcarrierAllocation& a = tx.allocation();
        PAPRConfig pc;
        pc.enabled = true;
        PAPRReducer reducer(c.ofdm.fft_size, c.ofdm.guardLeft(), c.ofdm.fft_size - c.ofdm.guardRight(),
                            a.data_indices, a.pilot_indices, pc);
        reducer.useReservedTones(a.reserved_indices);
        tx.setPAPRReducer(&reducer);
        ComplexBuf x, y;
        tx.emitFrame(x);
        plain.emitFrame(y);
        check(!a.reserved_indices.empty() && x != y, "the reducer acts on a layered frame");
        tx.reset();
        Rx rx(c);
        std::vector<Sent> sent[2];
        queue(tx, sent[0], 0, 20, 60);
        queue(tx, sent[1], 1, 20, 60);
        check(sendAll(tx, rx), "drained");
        checkBoth(rx, sent, 0, "with the peak reducer");
    }
}

// ---------------------------------------------------------------------
// Pairs that wait in a full queue while the mode changes between uniform and
// layered, both ways, twice. Each packet carries its role and number, so the
// receiver's flags are checked against the truth.
void partPairs(int fft) {
    const CarrierLinkConfig cfg = configOf(planOf(fft), 8, {8, 56, 60});
    CarrierTx tx(cfg);
    Rx rx(cfg);
    uint64_t n = 0, marked = 0;
    const auto fill = [&](size_t least) {
        while (tx.queuedBytes(0) < least) {
            uint8_t mid[40], side[24];
            std::fill(std::begin(mid), std::end(mid), uint8_t(0x55));
            std::fill(std::begin(side), std::end(side), uint8_t(0x55));
            mid[0] = 1;
            side[0] = 2;
            for (uint8_t* p : {mid, side}) {
                p[1] = static_cast<uint8_t>(n >> 8);
                p[2] = static_cast<uint8_t>(n & 0xFF);
            }
            const CarrierPairPush r = tx.pushPair(2, mid, sizeof mid, side, sizeof side, n, 0.020);
            if (r == CarrierPairPush::Refused) return false;
            if (r == CarrierPairPush::SideMarked) ++marked;
            ++n;
        }
        return true;
    };
    bool ok = true;
    // About four frames of pairs wait at every change.
    const size_t backlog = 4 * tx.framePayloadBytes(0);
    for (const uint8_t mode : {uint8_t(60), uint8_t(8), uint8_t(56), uint8_t(8)}) {
        for (int k = 0; k < 6; ++k) ok = ok && fill(backlog) && sendOne(tx, &rx);
        ok = ok && tx.setMode(mode);
        const uint64_t at = tx.pendingSuperframe();
        ok = ok && rx.dec.setMode(at, mode);
        for (int k = 0; ok && k < 1000 && (tx.superframe() < at || tx.pendingMode() >= 0); ++k)
            ok = fill(backlog) && sendOne(tx, &rx);
        ok = ok && tx.mode() == mode;
    }
    check(ok && sendAll(tx, rx), "four changes with a full queue");
    check(rx.failed == 0 && rx.lost == 0, "no codeword failed or lost");

    // Strong layer: every Mid once and in order. The flags read as roles, then as
    // the sequence, then as roles again; a packet whose two readings agree fits both.
    uint64_t mids = 0, sides = 0, wrong = 0, late_side = 0, not_sent = 0;
    std::vector<uint8_t> have(static_cast<size_t>(n), 0);
    int runs = 0;
    bool seq_now = false;
    int64_t last_side = -1;
    for (const LinkPacket& p : rx.got[0]) {
        const uint64_t k = p.data.size() > 2 ? static_cast<uint64_t>(p.data[1] << 8 | p.data[2]) : n;
        if (k >= n || p.data[0] < 1 || p.data[0] > 2) { ++wrong; continue; }
        const bool as_role = p.flags == p.data[0], as_seq = p.flags == kPairFlagSequence[k % 64];
        if (!as_role && !as_seq) ++wrong;
        else if (as_role != as_seq && as_seq != seq_now) { seq_now = as_seq; ++runs; }
        if (p.data[0] == 1) {
            if (k != mids) ++wrong;
            ++mids;
        } else {
            if (have[static_cast<size_t>(k)]++) ++wrong;
            if (k < mids) ++late_side;      // a uniform mode sends the Side first
            ++sides;
        }
    }
    // Weak layer: Sides alone, in order, each number once. A marker has no number
    // of its own, but its flags are those of the Side it stands for.
    for (const LinkPacket& p : rx.got[1]) {
        if (p.data.size() == 1) {
            ++not_sent;
            ++last_side;
            continue;
        }
        const uint64_t k = static_cast<uint64_t>(p.data[1] << 8 | p.data[2]);
        if (p.data[0] != 2 || k >= n || p.flags != kPairFlagSequence[k % 64] ||
            static_cast<int64_t>(k) <= last_side || have[static_cast<size_t>(k)]++) {
            ++wrong;
            continue;
        }
        last_side = static_cast<int64_t>(k);
        ++sides;
    }
    const uint64_t dropped = tx.stats().weak_packets_dropped;
    std::printf("  FFT %d: %llu pairs, %llu Mids, %llu Sides, %llu markers, %llu dropped, %d changes of the flags' kind, %llu wrong\n",
                fft, static_cast<unsigned long long>(n), static_cast<unsigned long long>(mids),
                static_cast<unsigned long long>(sides), static_cast<unsigned long long>(not_sent),
                static_cast<unsigned long long>(dropped), runs, static_cast<unsigned long long>(wrong));
    check(mids == n, "every Mid arrives once, in order");
    check(wrong == 0, "every packet has the flags of its container's mode");
    check(runs == 4, "the flags change their kind once at each change");
    check(late_side == 0, "in a uniform mode the Side comes before its Mid");
    check(not_sent >= marked, "a Side said to be marked is");
    check(sides + not_sent + dropped == n, "every Side arrives, is marked, or is counted as dropped");
    check(dropped > 0 && dropped < n / 4, "only what waited at the ends of the weak layer is dropped");
}

// ---------------------------------------------------------------------
// The pair helper at full load: how many Mids past Mid n a receiver had before
// the frame that brings Side n, against the hold. A receiver decodes a frame as
// a whole and gives the pair queue everything in it before the queue releases,
// so the order of the two layers within one frame does not count. The queue
// releases Mid n when Mid n + K is in it: the figure must stay below K.
void holdCase(int fft, uint8_t mode, double frame_s, double load0, double load1) {
    const CarrierLinkConfig cfg = configOf(planOf(fft), mode);
    CarrierTx tx(cfg);
    Rx rx(cfg);
    const size_t K = pairHoldPackets(cfg, frame_s);
    const double load[2] = {load0, load1};
    double len[2];
    for (int l = 0; l < 2; ++l) len[l] = load[l] * layerNetBitrate(cfg, mode, l) / 8.0 * frame_s - 4.0;
    std::vector<uint8_t> mid, side;
    double t = 0.0, next = 0.0;
    uint64_t n = 0, marked = 0;
    long worst = -1000;
    size_t seen[2] = {0, 0};
    bool ok = true;
    const double seconds = 20.0;
    while (ok && t < seconds) {
        const double dt = frameSeconds(tx);
        while (next < t + dt) {
            // Sizes vary by 30 % either way, as a variable-rate encoder's do.
            const double v = 1.0 + 0.3 * std::sin(0.7 * static_cast<double>(n));
            mid.assign(static_cast<size_t>(std::max(2.0, len[0] * v)), 0x11);
            side.assign(static_cast<size_t>(std::max(2.0, len[1] * v)), 0x22);
            const CarrierPairPush r = tx.pushPair(1, mid.data(), mid.size(), side.data(), side.size(), n, frame_s);
            ok = ok && r != CarrierPairPush::Refused;
            if (r == CarrierPairPush::SideMarked) ++marked;
            ++n;
            next += frame_s;
        }
        ok = ok && sendOne(tx, &rx);
        t += dt;
        // Packets arrive in order and none is lost: the count is the number.
        for (size_t i = seen[1]; i < rx.got[1].size(); ++i) {
            const long lag = static_cast<long>(seen[0]) - 1 - static_cast<long>(i);
            worst = std::max(worst, lag);
            ok = ok && rx.got[1][i].flags == kPairFlagSequence[i % 64];
        }
        for (size_t i = seen[0]; i < rx.got[0].size(); ++i) ok = ok && rx.got[0][i].flags == kPairFlagSequence[i % 64];
        seen[0] = rx.got[0].size();
        seen[1] = rx.got[1].size();
    }
    std::printf("  FFT %d mode %u %2.0f ms load %.2f/%.2f: K %zu, worst lag %ld, %llu of %llu Sides marked\n", fft,
                mode, frame_s * 1000.0, load0, load1, K, worst, static_cast<unsigned long long>(marked),
                static_cast<unsigned long long>(n));
    check(ok, "pairs pushed, sent, and received with the sequence's flags");
    check(worst < static_cast<long>(K), "no Side arrives after its Mid has left the hold");
    if (load0 >= load1) check(marked == 0, "no Side is marked while the weak layer keeps up");
}

void partHold(int fft) {
    for (const uint8_t mode : {static_cast<uint8_t>(58), static_cast<uint8_t>(60), static_cast<uint8_t>(63)})
        for (const double frame_s : {0.020, 0.060}) {
            holdCase(fft, mode, frame_s, 0.97, 0.97);
            holdCase(fft, mode, frame_s, 0.5, 0.97);
            holdCase(fft, mode, frame_s, 0.97, 0.5);
            holdCase(fft, mode, frame_s, 0.7, 1.3);   // the Side does not fit
        }
}

// ---------------------------------------------------------------------
void partPlan() {
    const CarrierLinkConfig wide = configOf(planOf(256), 8), narrow = configOf(planOf(64), 8);
    for (const uint8_t m : layeredModes())
        check(carrierModeProblem(wide, m).empty() && carrierModeProblem(narrow, m).empty(),
              "layered modes are not refused");
    CarrierLayeredVoice v = carrierLayeredVoice(wide, 52);
    check(v.fit == CarrierVoiceFit::Fits && v.why.empty(), "FFT 256 carries voice in both layers of mode 52");
    v = carrierLayeredVoice(narrow, 60);
    check(v.fit == CarrierVoiceFit::Fits, "FFT 64 carries it in mode 60");
    v = carrierLayeredVoice(narrow, 56);
    check(v.fit == CarrierVoiceFit::NotInThisMode && !v.why.empty(), "and not in mode 56");
    std::printf("  %s\n", v.why.c_str());
    v = carrierLayeredVoice(wide, 8);
    check(v.fit == CarrierVoiceFit::NotInThisMode && !v.why.empty(), "a uniform mode has one layer");
    std::printf("  %s\n", v.why.c_str());
    CarrierModes m;
    m.declared = {8};
    const CarrierLinkConfig ssb = makeCarrierLinkConfig(ssbParams(), m);
    for (const uint8_t lm : layeredModes()) {
        v = carrierLayeredVoice(ssb, lm);
        check(v.fit == CarrierVoiceFit::NotOnThisPlan && !v.why.empty(), "no layered mode fits 2.3 kHz SSB");
    }
    std::printf("  %s\n", v.why.c_str());

    for (const int fft : {64, 128, 256, 1024}) {
        const CarrierLinkConfig c = configOf(planOf(fft), 8);
        std::printf("  FFT %d: K %zu at 20 ms, %zu at 10 ms, %zu at 60 ms\n", fft, pairHoldPackets(c, 0.020),
                    pairHoldPackets(c, 0.010), pairHoldPackets(c, 0.060));
        check(pairHoldPackets(c, 0.0) == 0, "no frame, no hold");
    }
    for (const CarrierLinkConfig* c : {&narrow, &wide}) {
        const double frame = static_cast<double>(carrierFrameSamples(*c)) / c->ofdm.sample_rate;
        std::printf("  frame %.1f ms\n", 1000.0 * frame);
        check(pairHoldPackets(*c, 0.020) >= static_cast<size_t>(std::ceil(frame / 0.020)) + 1,
              "the hold covers a frame");
    }

    // The pair helper's order and flags.
    {
        CarrierLinkConfig c = configOf(planOf(256), 8);
        CarrierTx tx(c);
        Rx rx(c);
        const uint8_t mid[3] = {1, 2, 3}, side[3] = {4, 5, 6};
        check(tx.pushPair(2, mid, 3, side, 3, 7, 0.020) == CarrierPairPush::Both, "uniform pair");
        check(sendAll(tx, rx) && rx.got[0].size() == 2 && rx.got[0][0].data[0] == 4 && rx.got[0][0].flags == 2 &&
              rx.got[0][1].data[0] == 1 && rx.got[0][1].flags == 1, "uniform: the Side first, role 2, then the Mid");
        check(tx.pushPair(7, mid, 3, side, 3, 0, 0.020) == CarrierPairPush::Refused &&
              tx.pushPair(2, mid, 3, side, 0, 0, 0.020) == CarrierPairPush::Refused && tx.queuedBytes() == 0,
              "a refused pair queues nothing");
    }
    {
        CarrierLinkConfig c = configOf(planOf(256), 60);
        CarrierTx tx(c);
        Rx rx(c);
        const uint8_t mid[3] = {1, 2, 3}, side[3] = {4, 5, 6};
        check(tx.pushPair(2, mid, 3, side, 3, 67, 0.020) == CarrierPairPush::Both, "layered pair");
        check(sendAll(tx, rx) && rx.got[0].size() == 1 && rx.got[1].size() == 1 &&
              rx.got[0][0].flags == kPairFlagSequence[3] && rx.got[1][0].flags == kPairFlagSequence[3],
              "layered: the same flags in both layers");
        const std::vector<uint8_t> big(2000, 9);
        while (tx.queuedBytes(1) < 20000) tx.push(0, big.data(), big.size(), 0, 1);
        const size_t before = tx.queuedBytes(1);
        check(tx.pushPair(2, mid, 3, side, 3, 0, 0.020) == CarrierPairPush::SideMarked &&
              tx.queuedBytes(1) == before + 5, "a late Side becomes the 1-byte marker");
    }
}

}  // namespace

int main(int argc, char** argv) {
    const std::string part = argc > 1 ? argv[1] : "";
    const int fft = argc > 2 ? std::atoi(argv[2]) : 256;
    if (part == "flags") partFlags(fft);
    else if (part == "budget") partBudget();
    else if (part == "rate") partRate(fft);
    else if (part == "changes") partChanges();
    else if (part == "pairs") partPairs(fft);
    else if (part == "hold") partHold(fft);
    else if (part == "plan") partPlan();
    else { std::printf("unknown part\n"); return 2; }
    std::printf("%s: %d failure(s)\n", part.c_str(), g_failures);
    return g_failures ? 1 : 0;
}
