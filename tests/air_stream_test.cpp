/**
 * @file air_stream_test.cpp
 * @brief The broadcast stream encoder and decoder (air_stream.hpp): payload
 *        cell positions, codeword and filler placement, loopback of packets
 *        over frames of cells on the reference plans, capacity, tune-in at
 *        every frame, gaps counted by codeword, mode changes at f = 0,
 *        transmitter start inside a superframe, white noise, the detector
 *        against dropouts, and controls that fail on the defects they name.
 *
 * GW_AIR_STREAM_PRINT=1 prints the pinned values instead of comparing them.
 * GW_AIR_STREAM_ONLY=<name> runs one section (a substring of its title).
 * GW_AIR_STREAM_SEED=<n> sets the seed of the noise and of the places of the hits (default 1).
 */
#include "air_stream.hpp"

#include "air_codeword.hpp"
#include "air_frame.hpp"
#include "air_interleave.hpp"
#include "link_modes.hpp"
#include "ofdm.hpp"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;
bool g_print = false;
std::string g_only;

void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}
void checkEq(uint64_t got, uint64_t want, const std::string& what) {
    if (got != want) {
        ++g_failures;
        std::printf("  FAIL: %s: got %" PRIu64 ", want %" PRIu64 "\n", what.c_str(), got, want);
    }
}
// The default run is also two entries: "events" runs the titles listed here and
// "vectors" every other one, so a new title runs without being listed.
std::string g_part;
bool want(const char* title) {
    if (!g_only.empty() && std::string(title).find(g_only) == std::string::npos) return false;
    if (g_part.empty()) return true;
    bool event = false;
    for (const char* t : {"late", "untold", "toldctl", "noise", "hits"}) event = event || std::string(title) == t;
    return (g_part == "events") == event;
}

uint32_t crc32List(const std::vector<uint32_t>& v) {
    std::vector<uint8_t> b;
    for (uint32_t x : v) for (int i = 0; i < 4; ++i) b.push_back(static_cast<uint8_t>(x >> (8 * i)));
    return crc32(b.data(), b.size());
}

// -------------------------------------------------------------------------
// Plans
// -------------------------------------------------------------------------
struct RefPlan {
    const char* name;
    OFDMParams  ofdm;
    AirPlan     plan;
    uint32_t    P_pre;
};

std::vector<RefPlan> makePlans() {
    OFDMParams fft64;  fft64.fft_size = 64;  fft64.sample_rate = 12000; fft64.cp_samples = 8;
    OFDMParams ssb;    ssb.fft_size = 256;   ssb.sample_rate = 8000;
    CarrierRun run;    run.first_freq = -38; run.count = 77;
    ssb.explicit_runs = {run};
    OFDMParams fft128; fft128.fft_size = 128; fft128.sample_rate = 24000;
    OFDMParams def;
    OFDMParams fft1k;  fft1k.fft_size = 1024; fft1k.sample_rate = 48000;
    std::vector<RefPlan> v;
    auto add = [&](const char* n, const OFDMParams& o, uint32_t P) { v.push_back({n, o, airPlanFromOfdm(o), P}); };
    add("FFT 64", fft64, 4);
    add("SSB", ssb, 1);
    add("FFT 128", fft128, 8);
    add("default", def, 8);
    add("FFT 1024", fft1k, 8);
    return v;
}

const RefPlan& planNamed(const std::vector<RefPlan>& v, const char* n) {
    for (const auto& p : v) if (std::string(p.name) == n) return p;
    std::printf("no plan %s\n", n);
    std::abort();
}

AirStreamConfig mkCfg(const RefPlan& p, uint8_t mode, bool pre = false) {
    AirStreamConfig c;
    c.plan = p.plan;
    c.mode = mode;
    c.preamble_restarts = pre;
    c.P_pre = p.P_pre;
    return c;
}

std::string tagOf(const RefPlan& p, int mode, bool pre) {
    return std::string(p.name) + " mode " + std::to_string(mode) + (pre ? " preamble restarts" : "");
}

// Payload bytes of one superframe from the grid (the sum over its periods).
uint64_t sfPayload(const RefPlan& p, uint8_t mode, bool pre) {
    const AirFrame fr = airFrame(p.plan);
    const AirModeInfo mi = airModeInfo(mode);
    const AirRestart r = airRestart(fr, 0, pre, p.P_pre);
    const AirPeriod per = airPeriod(mi, r.N);
    return per.payload_bytes * (kAirSuperframeFrames / r.frames);
}

// -------------------------------------------------------------------------
// Packets
// -------------------------------------------------------------------------
uint32_t hash32(uint32_t x) { return mix32(x, 0x9E3779B9u, 0x1234u); }

LinkPacket makePacket(uint32_t id) {
    LinkPacket p;
    p.stream = static_cast<uint8_t>(id & 7);
    const size_t len = 8 + hash32(id) % 150;
    p.data.resize(len);
    for (int i = 0; i < 4; ++i) p.data[static_cast<size_t>(i)] = static_cast<uint8_t>(id >> (8 * i));
    for (size_t j = 4; j < len; ++j) p.data[j] = static_cast<uint8_t>(hash32(id * 977u + static_cast<uint32_t>(j)) >> 8);
    return p;
}
uint32_t idOf(const LinkPacket& p) {
    return p.data.size() < 4 ? 0xFFFFFFFFu
        : (uint32_t(p.data[0]) | uint32_t(p.data[1]) << 8 | uint32_t(p.data[2]) << 16 | uint32_t(p.data[3]) << 24);
}

// -------------------------------------------------------------------------
// A transmitter and a receiver joined by a channel the test controls.
// -------------------------------------------------------------------------
struct Pipe {
    AirStreamConfig cfg;
    std::unique_ptr<AirStreamEncoder> enc;
    std::unique_ptr<AirStreamDecoder> dec;
    LinkPacketizer tx;
    LinkDepacketizer rx;
    uint32_t next_id = 0;
    uint64_t Zt = 0;  uint32_t ft = 0;     // next frame to emit
    ComplexBuf frame;
    std::vector<float> var;
    std::mt19937 gen{12345};
    std::normal_distribution<float> nd{0.f, 1.f};
    uint64_t consumed_mark = 0;

    explicit Pipe(const AirStreamConfig& c) : cfg(c) {
        enc = std::make_unique<AirStreamEncoder>(c);
        dec = std::make_unique<AirStreamDecoder>(c);
        if (!enc->ok() || !dec->ok()) {
            std::printf("  setup refused: %s %s\n", enc->reason().c_str(), dec->reason().c_str());
            std::abort();
        }
        const size_t SD = static_cast<size_t>(enc->frame().cells_per_frame);
        frame.resize(SD);
        var.assign(SD, 0.01f);
    }
    size_t SD() const { return frame.size(); }

    void queueBytes(size_t bytes) {
        while (tx.queuedBytes() < bytes) {
            const LinkPacket p = makePacket(next_id++);
            tx.push(p.stream, p.data.data(), p.data.size());
        }
    }
    // Emit the next frame into `frame`.
    bool emit() {
        const bool ok = enc->emitFrame(Zt, ft, tx, frame.data());
        return ok;
    }
    void advance() {
        const uint64_t A = Zt * kAirSuperframeFrames + ft + 1;
        Zt = A / kAirSuperframeFrames;
        ft = static_cast<uint32_t>(A % kAirSuperframeFrames);
    }
    void noise(double snr_db) {
        const float nv = static_cast<float>(std::pow(10.0, -snr_db / 10.0));
        const float sd = std::sqrt(nv / 2.f);
        for (auto& c : frame) c += ComplexSample(sd * nd(gen), sd * nd(gen));
        std::fill(var.begin(), var.end(), nv);
    }
    AirStreamFrameReport feed(uint64_t Z, uint32_t f) { return dec->feedFrame(Z, f, frame.data(), var.data(), rx); }
};

struct Got {
    std::vector<LinkPacket> pk;
};
Got drain(LinkDepacketizer& rx) {
    Got g;
    LinkPacket p;
    while (rx.pop(p)) g.pk.push_back(p);
    return g;
}

// Every packet received is a packet sent, ids strictly increasing; with
// `contiguous` also with no id skipped, starting at `first_id`.
bool packetsOk(const Got& g, uint32_t sent, bool contiguous, uint32_t first_id, std::string& why) {
    uint32_t prev = 0;
    bool have = false;
    for (const LinkPacket& p : g.pk) {
        const uint32_t id = idOf(p);
        if (id >= sent) { why = "an id that was never sent"; return false; }
        const LinkPacket ref = makePacket(id);
        if (ref.data != p.data || ref.stream != p.stream) { why = "packet " + std::to_string(id) + " differs"; return false; }
        if (have && id <= prev) { why = "ids out of order"; return false; }
        if (have && contiguous && id != prev + 1) { why = "id " + std::to_string(prev + 1) + " missing"; return false; }
        if (!have && contiguous && id != first_id) { why = "the first packet is " + std::to_string(id); return false; }
        prev = id;
        have = true;
    }
    return true;
}

// =========================================================================
// Vector 2: payload cell index list, and the cell positions of a stream
// =========================================================================
void testVector2(const std::vector<RefPlan>& plans) {
    std::printf("[vector 2: payload cell index list]\n");
    // Bins of the first and last three data carriers, and the CRC-32 of the whole bin list
    // (little-endian 32-bit entries), computed with computeAllocation.
    const struct { const char* name; uint64_t SD; uint32_t first[3]; uint32_t last[3]; uint32_t hash; } rows[2] = {
        {"FFT 64", 2655, {2, 3, 4}, {59, 61, 62}, 0x4CBBECB6u},
        {"default", 3349, {2, 3, 4}, {251, 252, 254}, 0x60EA78AEu}};
    for (const auto& row : rows) {
        const RefPlan& rp = planNamed(plans, row.name);
        const SubcarrierAllocation alloc = computeAllocation(rp.ofdm);
        const AirFrame fr = airFrame(rp.plan);
        const uint64_t S = fr.symbols, D = rp.plan.data_cells;
        checkEq(alloc.data_indices.size(), D, tagOf(rp, 0, false) + ": data carriers");
        checkEq(fr.cells_per_frame, row.SD, std::string(row.name) + ": frame 1 starts at q");
        for (uint32_t f = 0; f < 2; ++f) {
            std::vector<uint64_t> qs;
            for (uint64_t s = 0; s < S; ++s)
                for (uint64_t d = 0; d < D; ++d) qs.push_back(airCellIndex(S, D, f, s, d));
            checkEq(qs.size(), fr.cells_per_frame, "cells of a frame");
            checkEq(qs.front(), static_cast<uint64_t>(f) * row.SD, "first q of frame");
            checkEq(qs.back(), (static_cast<uint64_t>(f) + 1) * row.SD - 1, "last q of frame");
            // Entry i of the list: (f, s, d) with the FFT bin of carrier d.
            const size_t pick[6] = {0, 1, 2, qs.size() - 3, qs.size() - 2, qs.size() - 1};
            for (size_t k : pick) {
                const AirCell c = airCellOfIndex(S, D, qs[k]);
                check(c.frame == f && c.symbol == k / D && c.carrier == k % D, "triple of the cell");
                const uint64_t bin = alloc.data_indices[c.carrier];
                const std::string nm = std::string(row.name) + " frame " + std::to_string(f) + " entry " + std::to_string(k);
                if (g_print) std::printf("  PIN %s q=%" PRIu64 " (f,s,d)=(%" PRIu64 ",%u,%u) bin=%" PRIu64 "\n", nm.c_str(),
                                         qs[k], c.frame, c.symbol, c.carrier, bin);
            }
        }
        std::vector<uint32_t> bins;
        for (size_t b : alloc.data_indices) bins.push_back(static_cast<uint32_t>(b));
        const uint32_t h = crc32List(bins);
        if (g_print) std::printf("  PIN %s bin list hash 0x%08X first %u %u %u last %u\n", row.name, h,
                                 bins[0], bins[1], bins[2], bins.back());
        else {
            checkEq(h, row.hash, std::string(row.name) + ": bin list hash");
            for (size_t k = 0; k < 3; ++k) {
                checkEq(bins[k], row.first[k], std::string(row.name) + ": first bins");
                checkEq(bins[bins.size() - 3 + k], row.last[k], std::string(row.name) + ": last bins");
            }
        }
    }
}

// =========================================================================
// Loopback without noise
// =========================================================================
struct LoopResult {
    bool ok = false;
    std::string why;
    uint64_t sent = 0, got = 0;
    AirStreamDecoderStats st;
    uint64_t lost = 0;
};

// n_sf superframes over a clean channel; packets worth 1.4 superframes.
// With `saturate` the queue holds more than the run can carry, so every
// frame carries payload; then the packets that arrive are a prefix of those
// sent, with none skipped, and together they fill all but the last superframe.
LoopResult loopback(const RefPlan& p, uint8_t mode, bool pre, int n_sf, bool saturate = false) {
    LoopResult r;
    Pipe pp(mkCfg(p, mode, pre));
    pp.queueBytes(static_cast<size_t>(sfPayload(p, mode, pre) * (saturate ? n_sf + 1 : 14 * 1) / (saturate ? 1 : 10)));
    const uint32_t sent = pp.next_id;
    pp.enc->start(0, 0);
    for (int i = 0; i < n_sf * 64; ++i) {
        if (!pp.emit()) { r.why = "emit refused"; return r; }
        const AirStreamFrameReport rep = pp.feed(pp.Zt, pp.ft);
        if (!rep.accepted) { r.why = "feed refused"; return r; }
        pp.advance();
    }
    const Got g = drain(pp.rx);
    r.sent = sent;
    r.got = g.pk.size();
    r.st = pp.dec->stats();
    r.lost = pp.rx.stats().containers_lost;
    std::string why;
    if (!packetsOk(g, sent, true, 0, why)) { r.why = why; return r; }
    if (!saturate && g.pk.size() != sent) { r.why = "received " + std::to_string(g.pk.size()) + " of " + std::to_string(sent); return r; }
    if (saturate) {
        uint64_t bytes = 0;
        for (const LinkPacket& q : g.pk) bytes += q.data.size();
        if (bytes < sfPayload(p, mode, pre) * static_cast<uint64_t>(n_sf - 1) / 2) { r.why = "too few payload bytes arrived: " + std::to_string(bytes); return r; }
    }
    if (r.st.failed != 0 || r.st.lost != 0 || r.lost != 0) { r.why = "a codeword failed"; return r; }
    r.ok = true;
    return r;
}

void testLoopback(const std::vector<RefPlan>& plans) {
    std::printf("[loopback without noise, 3 superframes]\n");
    struct Row { const char* plan; uint8_t mode; };
    const Row rows[] = {{"FFT 64", 48}, {"FFT 64", 12}, {"SSB", 12}, {"default", 48}, {"default", 12}, {"FFT 128", 12}};
    for (const Row& row : rows) {
        for (int pre = 0; pre < 2; ++pre) {
            const RefPlan& rp = planNamed(plans, row.plan);
            const LoopResult r = loopback(rp, row.mode, pre != 0, 3);
            std::printf("  %-34s %s: %" PRIu64 " of %" PRIu64 " packets, codewords decoded %" PRIu64 "%s%s\n",
                        tagOf(rp, row.mode, pre != 0).c_str(), r.ok ? "ok" : "FAIL", r.got, r.sent, r.st.decoded,
                        r.ok ? "" : ": ", r.ok ? "" : r.why.c_str());
            check(r.ok, tagOf(rp, row.mode, pre != 0) + ": packets in equal packets out");
            const LoopResult s2 = loopback(rp, row.mode, pre != 0, 3, true);
            std::printf("  %-34s %s (saturated): %" PRIu64 " packets, codewords decoded %" PRIu64 "%s%s\n",
                        tagOf(rp, row.mode, pre != 0).c_str(), s2.ok ? "ok" : "FAIL", s2.got, s2.st.decoded,
                        s2.ok ? "" : ": ", s2.ok ? "" : s2.why.c_str());
            check(s2.ok, tagOf(rp, row.mode, pre != 0) + ": saturated, contiguous packets");
        }
    }
}

// =========================================================================
// Vector 17: payload bytes a superframe delivered by the stream
// =========================================================================
// The container sizes (payload bytes) of one superframe, in the order the
// grid pulls them: the full words, then the shortened word if there is one.
std::vector<size_t> containerSizes(const RefPlan& p, uint8_t mode) {
    const AirFrame fr = airFrame(p.plan);
    const AirPeriod per = airPeriod(airModeInfo(mode), fr.superframe_cells);
    std::vector<size_t> v(static_cast<size_t>(per.F), static_cast<size_t>(airModeInfo(mode).B_full));
    if (per.B_sh > 0) v.push_back(static_cast<size_t>(per.B_sh));
    return v;
}

// The packetizer never starts a packet header in the last byte of a container
// and pads that byte, so the bytes the stream takes from a full queue are the
// container capacity less those pads. A copy of the queue, filled container by
// container in the grid's order, gives both the capacity and the bytes taken.
void testCapacity(const std::vector<RefPlan>& plans) {
    std::printf("[vector 17: payload bytes a superframe]\n");
    const uint64_t want_bytes[10] = {4800, 35505, 4800, 35668, 4920, 36358, 6060, 44839, 7260, 53585};
    const char* names[5] = {"FFT 64", "SSB", "FFT 128", "default", "FFT 1024"};
    int row = 0;
    for (const char* nm : names) {
        for (uint8_t mode : {uint8_t(48), uint8_t(12)}) {
            const RefPlan& rp = planNamed(plans, nm);
            const std::string tag = tagOf(rp, mode, false);
            Pipe pp(mkCfg(rp, mode));
            pp.queueBytes(1u << 20);
            LinkPacketizer replay = pp.tx;
            pp.enc->start(0, 0);
            uint64_t qmark[4] = {0, 0, 0, 0}, cmark[4] = {0, 0, 0, 0};
            for (int i = 0; i < 192; ++i) {
                if (i % 64 == 0) { qmark[i / 64] = pp.tx.queuedBytes(); cmark[i / 64] = pp.enc->stats().containers; }
                if (!pp.emit()) { check(false, "emit"); break; }
                pp.feed(pp.Zt, pp.ft);
                pp.advance();
            }
            qmark[3] = pp.tx.queuedBytes();
            cmark[3] = pp.enc->stats().containers;

            const std::vector<size_t> sizes = containerSizes(rp, mode);
            const uint64_t q0 = replay.queuedBytes();
            std::vector<uint8_t> buf(4096);
            uint64_t cap_sf[3] = {0, 0, 0}, taken_sf[3] = {0, 0, 0};
            for (int sf = 0; sf < 3; ++sf) {
                for (size_t sz : sizes) {
                    uint16_t ptr = 0;
                    const size_t before = replay.queuedBytes();
                    replay.fillContainer(buf.data(), sz, ptr);
                    cap_sf[sf] += sz;
                    taken_sf[sf] += before - replay.queuedBytes();
                }
            }
            (void)q0;
            const AirRate rate = airNetRate(rp.plan, mode, AirPreambles::None, false, 2);
            for (int sf = 0; sf < 3; ++sf) {
                checkEq(cmark[sf + 1] - cmark[sf], sizes.size(), tag + ": containers pulled in superframe " + std::to_string(sf));
                checkEq(qmark[sf] - qmark[sf + 1], taken_sf[sf], tag + ": bytes taken in superframe " + std::to_string(sf) + " equal the replay");
                checkEq(cap_sf[sf], want_bytes[row], tag + ": container payload of superframe " + std::to_string(sf));
            }
            checkEq(rate.payload_bytes, want_bytes[row], tag + ": airNetRate");
            const AirStreamDecoderStats st = pp.dec->stats();
            check(st.failed == 0 && st.lost == 0, tag + ": every codeword decoded");
            std::printf("  %-22s %" PRIu64 " container bytes, %" PRIu64 " taken from the queue (pads %" PRIu64 "), %zu containers\n",
                        tag.c_str(), cap_sf[1], qmark[1] - qmark[2], cap_sf[1] - (qmark[1] - qmark[2]), sizes.size());
            ++row;
        }
    }
}

// =========================================================================
// Control: the cells reach the decoder one cell late
// =========================================================================
// The same run as the loopback, with the stream of cells delayed by one cell
// between the encoder and the decoder. Nothing may be delivered; the run
// without the delay, next to it, delivers every packet.
void testShiftControl(const std::vector<RefPlan>& plans) {
    std::printf("[control: cells shifted by one]\n");
    struct Row { const char* plan; uint8_t mode; };
    const Row rows[] = {{"FFT 64", 48}, {"default", 12}};
    for (const Row& row : rows) {
        const RefPlan& rp = planNamed(plans, row.plan);
        const std::string tag = tagOf(rp, row.mode, false);
        for (int shift = 0; shift < 2; ++shift) {
            Pipe pp(mkCfg(rp, row.mode));
            pp.queueBytes(static_cast<size_t>(sfPayload(rp, row.mode, false) * 14 / 10));
            const uint32_t sent = pp.next_id;
            pp.enc->start(0, 0);
            ComplexSample carry{};
            for (int i = 0; i < 3 * 64; ++i) {
                if (!pp.emit()) { check(false, tag + ": emit"); break; }
                if (shift) {
                    ComplexSample prev = carry;
                    carry = pp.frame.back();
                    for (size_t k = pp.frame.size(); k-- > 1;) pp.frame[k] = pp.frame[k - 1];
                    pp.frame[0] = prev;
                }
                pp.feed(pp.Zt, pp.ft);
                pp.advance();
            }
            const Got g = drain(pp.rx);
            const AirStreamDecoderStats st = pp.dec->stats();
            std::printf("  %-22s %s: %zu packets of %u, codewords decoded %" PRIu64 ", failed %" PRIu64 ", lost %" PRIu64 "\n",
                        tag.c_str(), shift ? "shifted" : "straight", g.pk.size(), sent, st.decoded, st.failed, st.lost);
            if (!shift) {
                check(g.pk.size() == sent, tag + ": the straight run delivers every packet");
            } else {
                check(g.pk.empty(), tag + ": shifted cells deliver no packet");
                check(st.decoded == 0, tag + ": shifted cells decode no codeword");
                check(st.failed + st.lost > 0, tag + ": shifted cells are reported failed or lost");
            }
        }
    }
}

// =========================================================================
// Step 2: the grid as the layers underneath give it, and what a tuned-in
// receiver, a late-starting transmitter, and a gap must do with it
// =========================================================================
struct Geo {
    AirFrame fr;
    AirModeInfo mi;
    AirInterleaver il;
    AirPeriod per;
    uint64_t S = 0, D = 0, SD = 0, N = 0, C = 0, F = 0, units = 0;
    bool robust = false;
    uint64_t B_c = 0, P = 0, D_il = 0, K_b = 0, len_blk = 0;
    uint8_t mode = 0;

    // Cells of unit i (codeword i, with the repetition cells that follow it).
    uint64_t unitLen(uint64_t i) const {
        if (i < F) return C + ((per.tail == AirTail::Repeat && i + 1 == F) ? per.repetition_cells : 0);
        return per.C_sh + per.repetition_cells;
    }
    uint64_t unitRep(uint64_t i) const {
        if (per.tail == AirTail::Repeat && i + 1 == F) return per.repetition_cells;
        if (per.tail == AirTail::Shortened && i == F) return per.repetition_cells;
        return 0;
    }
    // The unit that holds period cell u.
    uint64_t unitAt(uint64_t u) const {
        uint64_t i = u / C;
        if (per.tail == AirTail::Repeat && i >= F) i = F - 1;
        if (per.tail == AirTail::Shortened && i > F) i = F;
        return i;
    }
};

Geo geoOf(const RefPlan& p, uint8_t mode) {
    Geo g;
    g.mode = mode;
    g.fr = airFrame(p.plan);
    g.mi = airModeInfo(mode);
    g.il = airInterleaver(p.plan, g.mi, AirFraming::Broadcast);
    g.N = g.fr.superframe_cells;
    g.per = airPeriod(g.mi, g.N);
    g.S = g.fr.symbols;
    g.D = p.plan.data_cells;
    g.SD = g.fr.cells_per_frame;
    g.C = g.mi.C;
    g.F = g.per.F;
    g.units = g.F + (g.per.tail == AirTail::Shortened ? 1 : 0);
    g.robust = g.il.kind == AirInterleaverKind::Convolutional;
    if (g.robust) { g.B_c = g.il.conv.B_c; g.P = g.il.conv.P; g.D_il = g.il.conv.D_il; }
    else { g.K_b = g.il.K_b; g.len_blk = g.K_b * g.C; }
    return g;
}

uint64_t ceilDivT(uint64_t a, uint64_t b) { return (a + b - 1) / b; }

// Frames the encoder emitted, kept.
struct Run {
    uint64_t A0 = 0;
    std::vector<ComplexBuf> fr;
    const ComplexBuf& at(uint64_t A) const { return fr[static_cast<size_t>(A - A0)]; }
    uint64_t last() const { return A0 + fr.size() - 1; }
};

// Start the pipe's encoder at (Z, f) and keep the next n frames.
Run emitRun(Pipe& pp, uint64_t Z, uint32_t f, uint64_t n) {
    Run r;
    r.A0 = Z * kAirSuperframeFrames + f;
    pp.enc->start(Z, f);
    pp.Zt = Z;
    pp.ft = f;
    for (uint64_t k = 0; k < n; ++k) {
        if (!pp.emit()) { check(false, "emit refused"); break; }
        r.fr.push_back(pp.frame);
        pp.advance();
    }
    return r;
}

struct Fed {
    uint64_t first_complete_A = UINT64_MAX;   // the first frame whose feed completed a codeword
    uint64_t first_block_A = UINT64_MAX;      // the first frame whose feed completed a block
    uint64_t reported_lost = 0;
    uint64_t not_accepted = 0;
};

// Feed frames A_from..A_to of a run, leaving out those in `drop`. `label_shift`
// tells the decoder every frame is that many frames later than it is.
Fed feedRun(AirStreamDecoder& dec, LinkDepacketizer& rx, const Run& run, uint64_t A_from, uint64_t A_to,
            const std::set<uint64_t>& drop = std::set<uint64_t>(), uint64_t label_shift = 0) {
    Fed r;
    std::vector<float> var(static_cast<size_t>(dec.frame().cells_per_frame), 0.01f);
    for (uint64_t A = A_from; A <= A_to; ++A) {
        if (drop.count(A)) continue;
        const uint64_t L = A + label_shift;
        const AirStreamFrameReport rep = dec.feedFrame(L / kAirSuperframeFrames,
            static_cast<uint32_t>(L % kAirSuperframeFrames), run.at(A).data(), var.data(), rx);
        if (!rep.accepted) ++r.not_accepted;
        if (rep.completed && r.first_complete_A == UINT64_MAX) r.first_complete_A = A;
        if (rep.blocks_completed && r.first_block_A == UINT64_MAX) r.first_block_A = A;
        r.reported_lost += rep.reported_lost;
    }
    return r;
}

// The containers the encoder pulls, rebuilt from a copy of the queue: unit
// (first_i + k) of the periods in a row, sequence number k.
struct Sealed {
    std::vector<uint8_t> c;
    uint16_t ptr = 0;
    uint8_t seq = 0;
};

std::vector<Sealed> replaySealed(LinkPacketizer q, const Geo& G, uint64_t first_i, uint64_t count) {
    std::vector<Sealed> v;
    uint8_t seq = 0;
    for (uint64_t k = 0; k < count; ++k) {
        const uint64_t i = (first_i + k) % G.units;
        const uint64_t payload = i < G.F ? G.mi.B_full : G.per.B_sh;
        Sealed s;
        s.c.resize(static_cast<size_t>(payload + kLinkContainerOverhead));
        uint16_t ptr = kLinkNoPointer;
        q.fillContainer(s.c.data() + 2, static_cast<size_t>(payload), ptr);
        linkContainerSeal(s.c.data(), s.c.size(), ptr, seq);
        s.ptr = ptr;
        s.seq = seq;
        seq = static_cast<uint8_t>((seq + 1) & 31u);
        v.push_back(std::move(s));
    }
    return v;
}

// A unit of the stream: global index g = superframe x units + i.
struct Unit {
    uint64_t g = 0, sf = 0, i = 0, done_A = 0;
};

// The units a receiver whose first frame is A0 gets whole by the end of frame
// A_end, from the grid alone (robust: the unit's first input at or after the
// first cell fed, complete when its last input leaves the de-interleaver;
// dense: the unit's cells start at or after the first block that starts at or
// after the first cell fed, complete at the end of the block with its last cell).
std::vector<Unit> deliverable(const Geo& G, uint64_t A0, uint64_t A_end, uint64_t sf_last) {
    std::vector<Unit> v;
    const uint64_t cell0 = A0 * G.SD;
    for (uint64_t sf = 0; sf <= sf_last; ++sf) {
        const uint64_t base = sf * G.N;
        const uint64_t ub = cell0 > base ? cell0 - base : 0;
        const uint64_t first_ok = G.robust ? ub : ceilDivT(ub, G.len_blk) * G.len_blk;
        for (uint64_t i = 0; i < G.units; ++i) {
            const uint64_t start = i * G.C;
            if (start < first_ok) continue;
            const uint64_t last = start + G.unitLen(i) - 1;
            uint64_t done;
            if (G.robust) {
                done = base + last + G.D_il;
            } else {
                const uint64_t b = last / G.len_blk;
                done = base + std::min((b + 1) * G.len_blk, G.N) - 1;
            }
            if (done / G.SD > A_end) continue;
            v.push_back({sf * G.units + i, sf, i, done / G.SD});
        }
    }
    return v;
}

// The units with a cell on the channel in one of the dropped frames.
std::set<uint64_t> unitsTouching(const Geo& G, const std::set<uint64_t>& drop, uint64_t sf_last) {
    std::set<uint64_t> out;
    std::vector<AirBlockPerm> perms;
    std::vector<uint64_t> lens;
    std::vector<uint64_t> blocks;
    if (!G.robust) blocks = airBlockLengths(G.N, G.K_b, G.C);
    for (uint64_t sf = 0; sf <= sf_last; ++sf) {
        const uint64_t base = sf * G.N;
        if (G.robust) {
            for (uint64_t i = 0; i < G.units; ++i) {
                for (uint64_t k = 0; k < G.unitLen(i); ++k) {
                    const uint64_t X = airConvChannelPosition(base + i * G.C + k, G.B_c, G.P);
                    if (drop.count(X / G.SD)) { out.insert(sf * G.units + i); break; }
                }
            }
        } else {
            for (size_t b = 0; b < blocks.size(); ++b) {
                size_t pi = 0;
                while (pi < lens.size() && lens[pi] != blocks[b]) ++pi;
                if (pi == lens.size()) { lens.push_back(blocks[b]); perms.emplace_back(kAirDefaultInterleaverSeed, blocks[b]); }
                const uint64_t start = b * G.len_blk;
                for (uint64_t t = 0; t < blocks[b]; ++t) {
                    if (!drop.count((base + start + t) / G.SD)) continue;
                    out.insert(sf * G.units + G.unitAt(start + perms[pi].perm()[static_cast<size_t>(t)]));
                }
            }
        }
    }
    return out;
}

// What a depacketizer delivers, fed the containers of `steps` in order (a lost
// one is reported lost, as the stream reports it).
std::vector<uint32_t> oracleIds(const std::vector<Sealed>& S, uint64_t g_first,
                                const std::vector<std::pair<uint64_t, bool>>& steps) {
    LinkDepacketizer d;
    unsigned pend = 0;
    for (const auto& st : steps) {
        if (st.second) { ++pend; continue; }
        if (pend) { d.onLost(pend); pend = 0; }
        const Sealed& s = S[static_cast<size_t>(st.first - g_first)];
        d.onContainer(s.c.data() + 2, s.c.size() - kLinkContainerOverhead, s.ptr, s.seq);
    }
    if (pend) d.onLost(pend);
    std::vector<uint32_t> ids;
    LinkPacket p;
    while (d.pop(p)) ids.push_back(idOf(p));
    return ids;
}

std::vector<uint32_t> idsOf(const Got& g) {
    std::vector<uint32_t> v;
    for (const LinkPacket& p : g.pk) v.push_back(idOf(p));
    return v;
}

// Every packet a receiver delivered is a packet that was sent, none twice, in order.
bool deliveredValid(const Got& g, uint32_t sent, std::string& why) { return packetsOk(g, sent, false, 0, why); }

// The cells the encoder must have put on the channel in frames A_from..A_to of
// the first superframe, from the grid, the interleaver positions, the block
// permutation, and the codewords encoded by the codec directly.
struct CellCheck {
    uint64_t mismatches = 0, filler = 0;
    std::string first;
};

CellCheck compareFrames(const Geo& G, const RefPlan& rp, const Run& run, bool have_units, uint64_t first_i,
                        uint64_t pre_end, const std::vector<Sealed>& sealed, uint64_t A_from, uint64_t A_to) {
    CellCheck cc;
    std::vector<ComplexSample> in(static_cast<size_t>(G.N));
    std::vector<uint8_t> fill(static_cast<size_t>(G.N), 1);
    AirCodewordCodec codec(G.mode, kAirDefaultInterleaverSeed);
    const AirCwShape full = codec.shape(0);
    const AirCwShape tail = G.per.tail == AirTail::Shortened ? codec.shapeOfTail(G.per) : full;
    codec.prepare(full);
    if (G.per.tail == AirTail::Shortened) codec.prepare(tail);
    ComplexBuf cw(static_cast<size_t>(2 * G.C)), rep(static_cast<size_t>(2 * G.C));
    if (have_units) {
        for (uint64_t i = first_i; i < G.units; ++i) {
            const AirCwShape& sh = i < G.F ? full : tail;
            const uint64_t repn = G.unitRep(i);
            codec.encode(sh, sealed[static_cast<size_t>(i - first_i)].c.data(), 0, static_cast<uint16_t>(i),
                         cw.data(), rep.data(), static_cast<size_t>(repn));
            for (uint64_t k = 0; k < sh.cells; ++k) { in[static_cast<size_t>(i * G.C + k)] = cw[static_cast<size_t>(k)]; fill[static_cast<size_t>(i * G.C + k)] = 0; }
            for (uint64_t k = 0; k < repn; ++k) { in[static_cast<size_t>(i * G.C + sh.cells + k)] = rep[static_cast<size_t>(k)]; fill[static_cast<size_t>(i * G.C + sh.cells + k)] = 0; }
        }
    }
    std::vector<AirBlockPerm> perms;
    std::vector<uint64_t> lens, blocks;
    if (!G.robust) {
        blocks = airBlockLengths(G.N, G.K_b, G.C);
        for (uint64_t L : blocks) {
            bool seen = false;
            for (uint64_t x : lens) seen = seen || x == L;
            if (!seen) { lens.push_back(L); perms.emplace_back(kAirDefaultInterleaverSeed, L); }
        }
    }
    const uint64_t Qs = run.A0 * G.SD;
    ComplexBuf fl;
    (void)rp;
    for (uint64_t A = A_from; A <= A_to; ++A) {
        airFillerCells(static_cast<uint8_t>(A % kAirSuperframeFrames), 0, static_cast<size_t>(G.SD), fl);
        const ComplexBuf& got = run.at(A);
        for (uint64_t idx = 0; idx < G.SD; ++idx) {
            const uint64_t X = A * G.SD + idx;
            bool isf;
            ComplexSample want;
            if (G.robust) {
                const int64_t q = airConvInputOfChannel(X, G.B_c, G.P);
                isf = q < static_cast<int64_t>(Qs) || fill[static_cast<size_t>(q)];
                want = isf ? fl[static_cast<size_t>(idx)] : in[static_cast<size_t>(q)];
            } else if (X < pre_end) {
                isf = true;
                want = fl[static_cast<size_t>(idx)];
            } else {
                const uint64_t b = X / G.len_blk;
                const uint64_t start = b * G.len_blk;
                size_t pi = 0;
                while (lens[pi] != blocks[static_cast<size_t>(b)]) ++pi;
                const uint64_t src = start + perms[pi].perm()[static_cast<size_t>(X - start)];
                isf = fill[static_cast<size_t>(src)] != 0;
                want = isf ? fl[static_cast<size_t>(idx)] : in[static_cast<size_t>(src)];
            }
            if (isf) ++cc.filler;
            if (got[static_cast<size_t>(idx)] != want) {
                if (cc.mismatches == 0) cc.first = "frame " + std::to_string(A) + " cell " + std::to_string(idx);
                ++cc.mismatches;
            }
        }
    }
    return cc;
}

// -------------------------------------------------------------------------
// Items a: a transmitter that starts inside a superframe
// -------------------------------------------------------------------------
struct StartRow { const char* plan; uint8_t mode; uint32_t f; bool vec14; };

// Returns the number of containers the encoder pulled that no receiver can
// decode (a repetition-only first block pulls one).
void startCase(const std::vector<RefPlan>& plans, const StartRow& row) {
    const RefPlan& rp = planNamed(plans, row.plan);
    const std::string tag = tagOf(rp, row.mode, false) + ", first frame " + std::to_string(row.f);
    const Geo G = geoOf(rp, row.mode);
    const AirBoundary tx = airTxStart(rp.plan, row.mode, false, rp.P_pre, row.f);
    check(tx.ok, tag + ": airTxStart");
    // A first block of repetition cells only repeats a codeword that is never sent: the
    // transmitter sends filler to the end of the period, as for a start after the last
    // codeword start, and its first container goes into codeword 0 of the next period.
    // The receiver's arithmetic still names that block.
    const AirBoundary at = airTuneIn(rp.plan, row.mode, false, rp.P_pre, row.f);
    const bool rep_only = at.ok && !at.next_period && !G.robust && at.index * G.K_b >= G.units;
    const bool next = tx.next_period;
    if (rep_only) check(next && tx.u_start == G.N, tag + ": airTxStart names the next period");
    const uint64_t pre_end = next ? G.N : tx.u_start;
    const uint64_t first_i = next ? 0 : (G.robust ? tx.index : tx.index * G.K_b);
    const bool have_units = !next;
    if (row.vec14) {
        checkEq(tx.u0, 26550, tag + ": u0");
        checkEq(tx.index, 13, tag + ": next codeword");
        checkEq(tx.u_start, 27456, tag + ": u_start");
        check(tx.start.frame == 10 && tx.start.symbol == 20 && tx.start.carrier == 6, tag + ": position of codeword 13");
        checkEq(tx.filler_cells, 906, tag + ": filler inputs");
    }

    Pipe pp(mkCfg(rp, row.mode));
    pp.queueBytes(static_cast<size_t>(sfPayload(rp, row.mode, false) * 3));
    const LinkPacketizer replayQ = pp.tx;
    const uint32_t sent = pp.next_id;
    const uint64_t A_last = 127;
    const Run run = emitRun(pp, 0, row.f, A_last + 1 - row.f);

    // The units the encoder pulled, in order: the rest of this superframe, then the next.
    const uint64_t first_pulled = (have_units ? first_i : 0);
    const uint64_t pulled = (have_units ? G.units - first_i : 0) + G.units;
    const std::vector<Sealed> sealed = replaySealed(replayQ, G, first_pulled, pulled);
    const uint64_t g_first = have_units ? first_i : G.units;
    checkEq(pp.enc->stats().containers, pulled + 0, tag + ": containers pulled");

    // Cells of the frames of this superframe, against the codewords encoded directly.
    const CellCheck cc = compareFrames(G, rp, run, have_units, first_i, pre_end, sealed, row.f, 63);
    check(cc.mismatches == 0, tag + ": emitted cells equal the predicted cells (" + std::to_string(cc.mismatches) + " differ, first at " + cc.first + ")");
    uint64_t beyond = 0;   // filler cells that land past this superframe's last frame, in the next frames
    if (G.robust) {
        const uint64_t Qs = run.A0 * G.SD;
        for (uint64_t X = G.N; X < Qs + G.D_il; ++X) if (airConvChannelIsStartupFiller(X, Qs, G.B_c, G.P)) ++beyond;
        for (uint64_t q = Qs; q < std::min(pre_end, G.N); ++q) if (airConvChannelPosition(q, G.B_c, G.P) >= G.N) ++beyond;
    }
    checkEq(pp.enc->stats().filler_cells, cc.filler + beyond, tag + ": filler cells counted by the encoder");
    if (row.vec14) {
        // 906 filler inputs, and the odd channel positions below 26,550 + 1992 = 28,542: 996.
        checkEq(cc.filler, 906 + 996, tag + ": filler cells on the air");
        check(G.B_c == 2 && G.P == 1992, "FFT 64 mode 48 interleaver is B_c 2, P 1992");
        for (uint64_t X = 26550; X < 28542; ++X)
            if (airConvChannelIsStartupFiller(X, 26550, G.B_c, G.P) != (X % 2 == 1)) { check(false, "start-up filler is the odd positions"); break; }
    }

    // A decoder tuned in at the first frame gets every packet from the first one sent.
    AirStreamDecoder dec(pp.cfg);
    LinkDepacketizer rx;
    const Fed fed = feedRun(dec, rx, run, row.f, A_last);
    check(fed.not_accepted == 0, tag + ": every frame accepted");
    const Got got = drain(rx);
    std::string why;
    check(deliveredValid(got, sent, why), tag + ": delivered packets valid: " + why);
    const std::vector<Unit> list = deliverable(G, row.f, A_last, 1);
    std::vector<std::pair<uint64_t, bool>> steps;
    for (const Unit& u : list) steps.emplace_back(u.g, false);
    const std::vector<uint32_t> want_ids = oracleIds(sealed, g_first, steps);
    check(idsOf(got) == want_ids, tag + ": delivered ids equal those of the containers decodable from this frame on (" +
          std::to_string(got.pk.size()) + " got, " + std::to_string(want_ids.size()) + " want)");
    check(!got.pk.empty() && idOf(got.pk.front()) == 0, tag + ": the first packet sent is the first delivered");
    check(packetsOk(got, sent, true, 0, why), tag + ": every packet from the first one, none skipped: " + why);
    if (rep_only) {
        std::printf("    repetition-only first block: filler to the period end, first container into codeword 0 of the next period\n");
        // No container is pulled in this period: the first frame's superframe holds none of them.
        checkEq(pp.enc->stats().containers, G.units, tag + ": containers pulled (the next period's only)");
    }
    check(dec.stats().failed == 0 && dec.stats().lost == 0 && rx.stats().containers_lost == 0, tag + ": nothing failed or lost");
    std::printf("  %-52s u0 %" PRIu64 ", first %s %" PRIu64 " at %" PRIu64 "%s, %" PRIu64 " filler inputs, %zu packets of %u\n",
                tag.c_str(), tx.u0, G.robust ? "codeword" : "block", tx.index, tx.u_start, next ? " (next period)" : "",
                tx.filler_cells, got.pk.size(), sent);
}

void testStartInside(const std::vector<RefPlan>& plans) {
    std::printf("[a: a transmitter that starts inside a superframe (vector 14)]\n");
    const StartRow rows[] = {
        {"FFT 64", 48, 10, true},     // vector 14
        {"default", 12, 10, false},   // dense: filler up to block 11
        {"FFT 64", 12, 20, false},    // robust, shortened tail
        {"FFT 64", 48, 63, false},    // robust, no codeword starts after this frame: the next period's
        {"default", 12, 63, false},   // dense: the first block is the shortened tail word alone
    };
    for (const StartRow& r : rows) startCase(plans, r);

    // A first block of repetition cells only: a dense mode with a repeated tail and F a multiple of K_b.
    bool found = false;
    for (const RefPlan& rp : plans) {
        const AirFrame fr = airFrame(rp.plan);
        if (!fr.ok) continue;
        for (int m = 0; m < 256 && !found; ++m) {
            const AirModeInfo mi = airModeInfo(static_cast<uint8_t>(m));
            if (!mi.defined) continue;
            const AirInterleaver il = airInterleaver(rp.plan, mi, AirFraming::Broadcast);
            if (!il.ok || il.kind != AirInterleaverKind::Block) continue;
            const AirPeriod per = airPeriod(mi, fr.superframe_cells);
            if (!per.ok || per.tail != AirTail::Repeat || per.F == 0 || per.F % il.K_b != 0) continue;
            const uint64_t nb = airBlockCount(fr.superframe_cells, il.K_b, mi.C);
            for (uint32_t f = 1; f < kAirSuperframeFrames && !found; ++f) {
                const AirBoundary at = airTuneIn(rp.plan, static_cast<uint8_t>(m), false, rp.P_pre, f);
                if (at.ok && !at.next_period && at.index == nb - 1) {
                    std::printf("  repetition-only block: plan %s mode %d, K_b %" PRIu64 ", F %" PRIu64 ", %" PRIu64 " blocks, first frame %u\n",
                                rp.name, m, il.K_b, per.F, nb, f);
                    startCase(plans, {rp.name, static_cast<uint8_t>(m), f, false});
                    found = true;
                }
            }
        }
        if (found) break;
    }
    if (!found) std::printf("  no reference plan and mode has a repetition-only last block with a frame start in front of it\n");
}

// -------------------------------------------------------------------------
// Items b, d: tune-in
// -------------------------------------------------------------------------
struct TuneRow {
    const char* plan; uint8_t mode; bool pre; uint32_t f;
    uint64_t index;                    // codeword (robust) or block (dense)
    AirCell start, complete;           // the frame counter, as the specification quotes it
};

// A stream started at frame 0; a decoder tuned in at frame f.
void tuneCase(const std::vector<RefPlan>& plans, const TuneRow& row) {
    const RefPlan& rp = planNamed(plans, row.plan);
    const std::string tag = tagOf(rp, row.mode, row.pre) + ", tune-in at frame " + std::to_string(row.f);
    const Geo G = geoOf(rp, row.mode);
    const AirBoundary tune = airTuneIn(rp.plan, row.mode, row.pre, rp.P_pre, row.f);
    check(tune.ok, tag + ": airTuneIn");
    const uint64_t f_r = tune.restart.f_r;
    checkEq(tune.index, row.index, tag + ": quoted codeword or block");
    check(tune.start.frame == row.start.frame && tune.start.symbol == row.start.symbol && tune.start.carrier == row.start.carrier,
          tag + ": quoted start position");
    check(tune.complete.frame == row.complete.frame && tune.complete.symbol == row.complete.symbol && tune.complete.carrier == row.complete.carrier,
          tag + ": quoted completion position");
    const uint64_t A_done = tune.complete.frame;   // the frame counter itself, restart frame included

    Pipe pp(mkCfg(rp, row.mode, row.pre));
    pp.queueBytes(static_cast<size_t>(sfPayload(rp, row.mode, row.pre) * 2));
    const Run run = emitRun(pp, 0, 0, A_done + 1);
    AirStreamDecoder dec(pp.cfg);
    LinkDepacketizer rx;
    const Fed fed = feedRun(dec, rx, run, row.f, A_done);
    const AirStreamDecoderStats st = dec.stats();
    const uint64_t first_cw = G.robust ? row.index : row.index * G.K_b;
    checkEq(static_cast<uint64_t>(st.first_index + 1), first_cw + 1, tag + ": first codeword delivered");
    checkEq(st.first_period_frame, f_r, tag + ": its period starts at the restart frame");
    checkEq(st.first_start_cell, f_r * G.SD + tune.u_start, tag + ": its first cell");
    checkEq(fed.first_complete_A, A_done, tag + ": the frame in which it completes");
    if (!G.robust) checkEq(fed.first_block_A, A_done, tag + ": the frame in which the block completes");
    std::printf("  %-52s first codeword %" PRId64 " (period at frame %" PRIu64 "), completes in frame %" PRIu64 " (symbol %u, cell %u)\n",
                tag.c_str(), st.first_index, st.first_period_frame, fed.first_complete_A, tune.complete.symbol, tune.complete.carrier);
}

void testVector13(const std::vector<RefPlan>& plans) {
    std::printf("[b: tune-in arithmetic at stream level (vector 13)]\n");
    const TuneRow rows[] = {
        {"default", 48, false, 1, 2, {1, 4, 87}, {2, 10, 179}},
        {"FFT 64", 12, false, 5, 25, {5, 5, 0}, {5, 29, 33}},
        {"default", 12, false, 1, 2, {1, 15, 176}, {2, 15, 66}},
        {"default", 48, true, 13, 8, {13, 0, 151}, {14, 7, 46}},
    };
    for (const TuneRow& r : rows) tuneCase(plans, r);
}

// Tune in at every frame of a superframe.
void tuneAll(const std::vector<RefPlan>& plans, const char* name, uint8_t mode) {
    const RefPlan& rp = planNamed(plans, name);
    const std::string tag = tagOf(rp, mode, false);
    const Geo G = geoOf(rp, mode);
    Pipe pp(mkCfg(rp, mode));
    pp.queueBytes(static_cast<size_t>(sfPayload(rp, mode, false) * 3));
    const LinkPacketizer replayQ = pp.tx;
    const uint32_t sent = pp.next_id;
    const Run run = emitRun(pp, 0, 0, 2 * kAirSuperframeFrames);
    const std::vector<Sealed> sealed = replaySealed(replayQ, G, 0, 2 * G.units);
    uint64_t bad = 0, firsts_ok = 0, nopair = 0;
    for (uint32_t f0 = 0; f0 < kAirSuperframeFrames; ++f0) {
        const AirBoundary tune = airTuneIn(rp.plan, mode, false, rp.P_pre, f0);
        if (!tune.ok) { check(false, tag + ": airTuneIn"); continue; }
        const uint64_t A_end = std::max<uint64_t>(kAirSuperframeFrames, tune.complete.frame);
        const std::vector<Unit> list = deliverable(G, f0, A_end, 1);
        AirStreamDecoder dec(pp.cfg);
        LinkDepacketizer rx;
        const Fed fed = feedRun(dec, rx, run, f0, A_end);
        const AirStreamDecoderStats st = dec.stats();
        const std::string t2 = tag + " f=" + std::to_string(f0);
        if (list.empty()) { check(false, t2 + ": no unit to deliver"); continue; }
        std::vector<std::pair<uint64_t, bool>> steps;
        for (const Unit& u : list) steps.emplace_back(u.g, false);
        const Got got = drain(rx);
        std::string why;
        const bool valid = deliveredValid(got, sent, why);
        const bool same = idsOf(got) == oracleIds(sealed, 0, steps);
        // the first codeword delivered is the one airTuneIn names (a block: its first codeword)
        const uint64_t named_i = tune.next_period ? 0 : (G.robust ? tune.index : tune.index * G.K_b);
        const bool named_exists = tune.next_period || named_i < G.units;
        const bool first_is_named = !named_exists || (static_cast<uint64_t>(st.first_index) == named_i && list.front().i == named_i);
        const bool same_period = list.front().sf == (tune.next_period ? 1u : 0u) || !named_exists;
        const bool at_named = !named_exists || fed.first_complete_A == tune.complete.frame;
        const bool counts = st.failed == 0 && st.lost == 0 && rx.stats().containers_lost == 0 &&
                            st.completed == list.size() && st.decoded == list.size();
        if (!valid || !same || !first_is_named || !same_period || !at_named || !counts) {
            ++bad;
            if (bad <= 3) check(false, t2 + ": valid " + std::to_string(valid) + " " + why + ", ids as oracle " + std::to_string(same) +
                  ", first codeword is the named one " + std::to_string(first_is_named) + " (got " + std::to_string(st.first_index) +
                  ", named " + std::to_string(named_i) + "), completes in the named frame " + std::to_string(at_named) +
                  " (got " + std::to_string(fed.first_complete_A) + ", named " + std::to_string(tune.complete.frame) + "), counts " +
                  std::to_string(counts) + " (decoded " + std::to_string(st.decoded) + " of " + std::to_string(list.size()) + ")");
        } else {
            ++firsts_ok;
        }
        if (tune.next_period) ++nopair;
    }
    std::printf("  %-26s %" PRIu64 " of 64 tune-in frames exact (%" PRIu64 " name the next period's first codeword)\n",
                tag.c_str(), firsts_ok, nopair);
    (void)bad;
}

void testTuneAll(const std::vector<RefPlan>& plans) {
    std::printf("[d: tune-in at every frame of a superframe]\n");
    tuneAll(plans, "FFT 64", 48);
    tuneAll(plans, "FFT 64", 12);
    tuneAll(plans, "default", 12);
}

// -------------------------------------------------------------------------
// Item c: vector 5, the cells of codewords 0, 1, and 2 in the frames
// -------------------------------------------------------------------------
void testVector5(const std::vector<RefPlan>& plans) {
    std::printf("[c: channel positions of codewords 0, 1, and 2 (vector 5)]\n");
    const struct { const char* plan; uint8_t mode; } rows[2] = {{"default", 48}, {"FFT 64", 12}};
    for (const auto& row : rows) {
        const RefPlan& rp = planNamed(plans, row.plan);
        const std::string tag = tagOf(rp, row.mode, false);
        const Geo G = geoOf(rp, row.mode);
        Pipe pp(mkCfg(rp, row.mode));
        pp.queueBytes(static_cast<size_t>(sfPayload(rp, row.mode, false) * 2));
        const LinkPacketizer replayQ = pp.tx;
        const Run run = emitRun(pp, 0, 0, 8);
        const std::vector<Sealed> sealed = replaySealed(replayQ, G, 0, 3);
        AirCodewordCodec codec(row.mode, kAirDefaultInterleaverSeed);
        const AirCwShape full = codec.shape(0);
        codec.prepare(full);
        ComplexBuf cw(static_cast<size_t>(full.cells));
        uint64_t matched = 0, total = 0;
        for (uint64_t w = 0; w < 3; ++w) {
            codec.encode(full, sealed[static_cast<size_t>(w)].c.data(), 0, static_cast<uint16_t>(w), cw.data());
            std::vector<uint32_t> positions;
            for (uint64_t i = 0; i < full.cells; ++i) {
                const uint64_t q = w * G.C + i;
                const uint64_t X = airConvChannelPosition(q, G.B_c, G.P);
                positions.push_back(static_cast<uint32_t>(X));
                const AirCell c = airCellOfIndex(G.S, G.D, X);
                ++total;
                if (c.frame <= run.last() && run.at(c.frame)[static_cast<size_t>(c.symbol * G.D + c.carrier)] == cw[static_cast<size_t>(i)]) ++matched;
                if (w == 0 && i == 1 && std::string(row.plan) == "default") {
                    checkEq(X, 2513, tag + ": codeword 0 cell 1 channel position");
                    check(c.frame == 0 && c.symbol == 12 && c.carrier == 149, tag + ": codeword 0 cell 1 is frame 0, symbol 12, cell 149");
                }
            }
            if (g_print) std::printf("  PIN %s codeword %" PRIu64 " channel position hash 0x%08X\n", tag.c_str(), w, crc32List(positions));
        }
        checkEq(matched, total, tag + ": cells of codewords 0, 1, and 2 found at their channel positions in the frames");
        std::printf("  %-22s %" PRIu64 " of %" PRIu64 " cells of codewords 0, 1, 2 found at q + (q mod %" PRIu64 ") x %" PRIu64 "\n",
                    tag.c_str(), matched, total, G.B_c, G.P);
    }
}

// -------------------------------------------------------------------------
// Items e, f: gaps
// -------------------------------------------------------------------------
struct GapOut {
    uint64_t expected_lost = 0, listed = 0;
    uint64_t decoded = 0, failed = 0, lost = 0, containers_lost = 0, reported = 0;
    std::vector<uint32_t> ids;
    bool ok = false;
};

GapOut gapRun(const std::vector<RefPlan>& plans, const char* name, uint8_t mode, const std::set<uint64_t>& drop,
              bool erasures, const std::string& tag) {
    GapOut out;
    const RefPlan& rp = planNamed(plans, name);
    const Geo G = geoOf(rp, mode);
    Pipe pp(mkCfg(rp, mode));
    pp.queueBytes(static_cast<size_t>(sfPayload(rp, mode, false) * 5));
    const LinkPacketizer replayQ = pp.tx;
    const uint32_t sent = pp.next_id;
    const uint64_t A_last = 200;
    const Run run = emitRun(pp, 0, 0, A_last + 1);
    const std::vector<Sealed> sealed = replaySealed(replayQ, G, 0, 4 * G.units);
    AirStreamDecoder dec(pp.cfg);
    dec.setDecodeWithErasures(erasures);
    LinkDepacketizer rx;
    const Fed fed = feedRun(dec, rx, run, 0, A_last, drop);
    check(fed.not_accepted == 0, tag + ": every frame accepted");
    const std::vector<Unit> list = deliverable(G, 0, A_last, 3);
    const std::set<uint64_t> touched = unitsTouching(G, drop, 3);
    std::vector<std::pair<uint64_t, bool>> steps;
    for (const Unit& u : list) {
        const bool lostu = touched.count(u.g) != 0;
        steps.emplace_back(u.g, lostu);
        if (lostu) ++out.expected_lost;
    }
    out.listed = list.size();
    const Got got = drain(rx);
    std::string why;
    check(deliveredValid(got, sent, why), tag + ": delivered packets valid: " + why);
    out.ids = idsOf(got);
    const AirStreamDecoderStats st = dec.stats();
    out.decoded = st.decoded;
    out.failed = st.failed;
    out.lost = st.lost;
    out.containers_lost = rx.stats().containers_lost;
    out.reported = fed.reported_lost;
    if (!erasures) {
        check(out.ids == oracleIds(sealed, 0, steps), tag + ": delivered ids equal those of the containers outside the gap (" +
              std::to_string(out.ids.size()) + " got)");
        checkEq(out.lost, out.expected_lost, tag + ": codewords reported lost by the decoder");
        checkEq(out.containers_lost, out.expected_lost, tag + ": containers the depacketizer was told are lost");
        checkEq(out.reported, out.expected_lost, tag + ": lost count reported in the frame reports");
        checkEq(out.failed, 0, tag + ": codewords that failed a decode");
        checkEq(out.decoded, out.listed - out.expected_lost, tag + ": codewords decoded");
        checkEq(st.completed, out.listed, tag + ": codewords completed");
        // After the gap the stream carries on: the last unit listed is not lost and its packets arrive.
        check(!out.ids.empty() && touched.count(list.back().g) == 0, tag + ": the stream carries on after the gap");
    }
    out.ok = true;
    return out;
}

void testGaps(const std::vector<RefPlan>& plans) {
    std::printf("[e: gaps counted by codeword]\n");
    struct Gap { const char* what; std::set<uint64_t> frames; };
    const Gap gaps[] = {
        {"1 frame", {64 + 20}},
        {"3 frames", {64 + 30, 64 + 31, 64 + 32}},
        {"4 frames across the wrap", {126, 127, 128, 129}},
    };
    const struct { const char* plan; uint8_t mode; } rows[] = {{"FFT 64", 48}, {"default", 12}, {"FFT 64", 12}};
    for (const auto& row : rows) {
        const RefPlan& rp = planNamed(plans, row.plan);
        const Geo G = geoOf(rp, row.mode);
        for (const Gap& gp : gaps) {
            const std::string tag = tagOf(rp, row.mode, false) + ", gap of " + gp.what;
            const GapOut a = gapRun(plans, row.plan, row.mode, gp.frames, false, tag);
            // the loss count taken per frame, in the two ways it could be taken
            const uint64_t per_frame_a = gp.frames.size();
            const uint64_t per_frame_b = (gp.frames.size() * G.units + 32) / kAirSuperframeFrames;
            std::printf("  %-52s %" PRIu64 " codewords lost (reported %" PRIu64 "); per frame it would read %" PRIu64 " or %" PRIu64 "\n",
                        tag.c_str(), a.expected_lost, a.containers_lost, per_frame_a, per_frame_b);
            check(a.expected_lost > 0, tag + ": the gap costs at least one codeword");
            // decode with erasures
            const GapOut b = gapRun(plans, row.plan, row.mode, gp.frames, true, tag + " (erasures)");
            std::printf("  %-52s with erasures: decoded %" PRIu64 " (was %" PRIu64 "), failed %" PRIu64 ", reported lost %" PRIu64 " (was %" PRIu64 "), packets %zu (was %zu)\n",
                        "", b.decoded, a.decoded, b.failed, b.containers_lost, a.containers_lost, b.ids.size(), a.ids.size());
            check(b.decoded >= a.decoded && b.containers_lost <= a.containers_lost, tag + ": erasures never decode fewer or lose more");
            check(b.lost == 0, tag + ": with erasures no codeword is dropped undecoded");
            check(b.failed == b.containers_lost, tag + ": with erasures every loss is a failed decode");
            check(b.ids.size() >= a.ids.size(), tag + ": erasures deliver at least the packets the plain run does");
        }
    }
}

// -------------------------------------------------------------------------
// Item f: the controls
// -------------------------------------------------------------------------
// The per-frame count, computed beside the per-codeword one (the 1 frame gap).
void testPerFrameControl(const std::vector<RefPlan>& plans) {
    std::printf("[f: control, a loss count taken per frame]\n");
    const RefPlan& rp = planNamed(plans, "FFT 64");
    const Geo G = geoOf(rp, 48);
    const std::set<uint64_t> drop = {64 + 20};
    const std::set<uint64_t> touched = unitsTouching(G, drop, 3);
    const GapOut a = gapRun(plans, "FFT 64", 48, drop, false, "FFT 64 mode 48 control gap");
    const uint64_t per_frame = drop.size() * G.units / kAirSuperframeFrames;       // codewords a frame, rounded down: 1
    std::printf("  one dropped frame: %zu codewords have a cell in it; the stream reported %" PRIu64 "; a count per frame (%zu frame x %" PRIu64
                " codewords a frame) gives %" PRIu64 "\n",
                touched.size(), a.containers_lost, drop.size(), G.units / kAirSuperframeFrames, per_frame);
    check(touched.size() == a.containers_lost, "the reported count is the number of codewords with a cell in the gap");
    check(per_frame != touched.size() && per_frame != a.containers_lost && drop.size() != touched.size(),
          "a per-frame count differs from the per-codeword count on this gap, so the gap check fails on it");
}

// A decoder told the frame counter is one frame off delivers nothing.
void testLabelControl(const std::vector<RefPlan>& plans) {
    std::printf("[f: control, restart frame one frame off]\n");
    const struct { const char* plan; uint8_t mode; bool pre; } rows[] = {
        {"FFT 64", 48, false}, {"default", 12, false}, {"FFT 64", 48, true}, {"default", 12, true}};
    for (const auto& row : rows) {
        const RefPlan& rp = planNamed(plans, row.plan);
        const std::string tag = tagOf(rp, row.mode, row.pre);
        for (uint64_t shift = 0; shift < 2; ++shift) {
            Pipe pp(mkCfg(rp, row.mode, row.pre));
            pp.queueBytes(static_cast<size_t>(sfPayload(rp, row.mode, row.pre) * 14 / 10));
            const uint32_t sent = pp.next_id;
            const Run run = emitRun(pp, 0, 0, 2 * kAirSuperframeFrames);
            AirStreamDecoder dec(pp.cfg);
            LinkDepacketizer rx;
            feedRun(dec, rx, run, 0, run.last(), std::set<uint64_t>(), shift);
            const Got g = drain(rx);
            const AirStreamDecoderStats st = dec.stats();
            std::printf("  %-34s frame labels %s: %zu packets of %u, codewords decoded %" PRIu64 ", failed %" PRIu64 ", lost %" PRIu64 "\n",
                        tag.c_str(), shift ? "one frame off" : "right", g.pk.size(), sent, st.decoded, st.failed, st.lost);
            if (!shift) {
                check(g.pk.size() == sent, tag + ": right labels deliver every packet");
            } else {
                check(g.pk.empty(), tag + ": labels one frame off deliver no packet");
                check(st.decoded == 0, tag + ": labels one frame off decode no codeword");
            }
        }
    }
}

// =========================================================================
// Step 3a: mode changes at f = 0 and the flush
// =========================================================================

// The grid of one superframe of mode `mode`, followed by a superframe of mode
// `next_mode` (-1: none): the last D_il input cells are flush filler when the
// change alters the convolutional interleaver or turns it off.
struct SfGrid {
    uint8_t mode = 0;
    AirModeInfo mi;
    AirInterleaver il;
    AirPeriod per;
    bool robust = false;
    uint64_t flush = 0, Ng = 0, units = 0;
    uint64_t unitPayload(uint64_t i) const { return i < per.F ? mi.B_full : per.B_sh; }
    uint64_t unitRep(uint64_t i) const {
        if (per.tail == AirTail::Repeat && i + 1 == per.F) return per.repetition_cells;
        if (per.tail == AirTail::Shortened && i == per.F) return per.repetition_cells;
        return 0;
    }
};

SfGrid sfGridOf(const RefPlan& rp, uint8_t mode, int next_mode) {
    SfGrid g;
    const AirFrame fr = airFrame(rp.plan);
    g.mode = mode;
    g.mi = airModeInfo(mode);
    g.il = airInterleaver(rp.plan, g.mi, AirFraming::Broadcast);
    g.robust = g.il.kind == AirInterleaverKind::Convolutional;
    if (g.robust && next_mode >= 0 && next_mode != mode) {
        const AirInterleaver nl = airInterleaver(rp.plan, airModeInfo(static_cast<uint8_t>(next_mode)), AirFraming::Broadcast);
        if (nl.kind != AirInterleaverKind::Convolutional || nl.conv.B_c != g.il.conv.B_c || nl.conv.P != g.il.conv.P)
            g.flush = g.il.conv.D_il;
    }
    g.Ng = fr.superframe_cells - g.flush;
    g.per = airPeriod(g.mi, g.Ng);
    g.units = g.per.F + (g.per.tail == AirTail::Shortened ? 1 : 0);
    return g;
}

// The containers the encoder pulls, in order, whatever their sizes.
std::vector<Sealed> replaySizes(LinkPacketizer q, const std::vector<uint64_t>& payloads) {
    std::vector<Sealed> v;
    uint8_t seq = 0;
    for (uint64_t payload : payloads) {
        Sealed s;
        s.c.resize(static_cast<size_t>(payload + kLinkContainerOverhead));
        uint16_t ptr = kLinkNoPointer;
        q.fillContainer(s.c.data() + 2, static_cast<size_t>(payload), ptr);
        linkContainerSeal(s.c.data(), s.c.size(), ptr, seq);
        s.ptr = ptr;
        s.seq = seq;
        seq = static_cast<uint8_t>((seq + 1) & 31u);
        v.push_back(std::move(s));
    }
    return v;
}

// Cells of unit `i` of the superframe whose first cell has stream index `base_q`,
// against the frames the encoder emitted: how many differ (a cell outside the
// run counts as a difference), and how many were compared.
uint64_t unitMismatches(const Run& run, const SfGrid& g, uint64_t base_q, uint64_t i, const Sealed& s,
                        uint64_t SD, uint64_t& compared) {
    AirCodewordCodec codec(g.mode, kAirDefaultInterleaverSeed);
    const AirCwShape full = codec.shape(0);
    const AirCwShape tail = g.per.tail == AirTail::Shortened ? codec.shapeOfTail(g.per) : full;
    codec.prepare(full);
    if (g.per.tail == AirTail::Shortened) codec.prepare(tail);
    const AirCwShape& sh = i < g.per.F ? full : tail;
    const uint64_t repn = g.unitRep(i);
    ComplexBuf cw(static_cast<size_t>(2 * g.mi.C)), rep(static_cast<size_t>(2 * g.mi.C));
    codec.encode(sh, s.c.data(), 0, static_cast<uint16_t>(i), cw.data(), rep.data(), static_cast<size_t>(repn));
    std::vector<uint64_t> blocks;
    std::vector<std::vector<uint64_t>> inv(0);
    if (!g.robust) blocks = airBlockLengths(g.Ng, g.il.K_b, g.mi.C);
    auto invOf = [&](uint64_t b) -> const std::vector<uint64_t>& {
        if (inv.size() < blocks.size()) inv.resize(blocks.size());
        if (inv[static_cast<size_t>(b)].empty()) {
            const AirBlockPerm bp(kAirDefaultInterleaverSeed, blocks[static_cast<size_t>(b)]);
            std::vector<uint64_t>& v = inv[static_cast<size_t>(b)];
            v.assign(static_cast<size_t>(blocks[static_cast<size_t>(b)]), 0);
            for (uint64_t t = 0; t < v.size(); ++t) v[static_cast<size_t>(bp.perm()[static_cast<size_t>(t)])] = t;
        }
        return inv[static_cast<size_t>(b)];
    };
    uint64_t bad = 0;
    compared = 0;
    for (uint64_t k = 0; k < sh.cells + repn; ++k) {
        const ComplexSample want = k < sh.cells ? cw[static_cast<size_t>(k)] : rep[static_cast<size_t>(k - sh.cells)];
        const uint64_t u = i * g.mi.C + k;
        uint64_t X;
        if (g.robust) {
            X = airConvChannelPosition(base_q + u, g.il.conv.B_c, g.il.conv.P);
        } else {
            const uint64_t len = g.il.K_b * g.mi.C;
            const uint64_t b = u / len;
            X = base_q + b * len + invOf(b)[static_cast<size_t>(u - b * len)];
        }
        ++compared;
        const uint64_t A = X / SD;
        if (A < run.A0 || A > run.last() || run.at(A)[static_cast<size_t>(X % SD)] != want) ++bad;
    }
    return bad;
}

struct ChangeRun {
    bool scheduled = false;
    uint64_t Z_e = 0;
    uint64_t n_sf = 0, SD = 0, sfN = 0;
    std::vector<SfGrid> sf;
    Run run;
    std::vector<uint8_t> mode_after;      // the encoder's currentMode() before each frame
    std::vector<Sealed> sealed;
    std::vector<uint64_t> first_unit;     // the global index of each superframe's first unit
    uint32_t sent = 0;
    AirStreamEncoderStats es;
    AirStreamDecoderStats ds;
    Got got;
    uint64_t not_accepted = 0;
};

constexpr int64_t kNeverTold = INT64_MIN;

// Encode `n_sf` superframes from mode m0, asking for a change to m1 after
// `sched_after` frames were emitted, and decode them; the decoder is told
// (Z_e + tell_delta) before the superframe before it starts.
ChangeRun changeRun(const RefPlan& rp, uint8_t m0, uint8_t m1, uint64_t sched_after, int64_t tell_delta,
                    uint64_t n_sf = 5) {
    ChangeRun R;
    R.n_sf = n_sf;
    Pipe pp(mkCfg(rp, m0));
    pp.queueBytes(static_cast<size_t>(std::max(sfPayload(rp, m0, false), sfPayload(rp, m1, false)) * (n_sf + 1)));
    const LinkPacketizer replayQ = pp.tx;
    R.sent = pp.next_id;
    R.SD = pp.SD();
    R.sfN = R.SD * kAirSuperframeFrames;
    pp.enc->start(0, 0);
    pp.Zt = 0;
    pp.ft = 0;
    for (uint64_t k = 0; k < n_sf * kAirSuperframeFrames; ++k) {
        if (k == sched_after) R.scheduled = pp.enc->scheduleModeChange(m1, R.Z_e);
        R.mode_after.push_back(pp.enc->currentMode());
        if (!pp.emit()) { check(false, "emit refused"); break; }
        R.run.fr.push_back(pp.frame);
        pp.advance();
    }
    R.es = pp.enc->stats();
    std::vector<uint64_t> payloads;
    for (uint64_t k = 0; k < n_sf; ++k) {
        const uint8_t mk = (R.scheduled && k >= R.Z_e) ? m1 : m0;
        const int nx = (R.scheduled && k + 1 == R.Z_e) ? m1 : -1;
        R.sf.push_back(sfGridOf(rp, mk, nx));
        R.first_unit.push_back(payloads.size());
        for (uint64_t i = 0; i < R.sf.back().units; ++i) payloads.push_back(R.sf.back().unitPayload(i));
    }
    R.sealed = replaySizes(replayQ, payloads);

    AirStreamDecoder dec(pp.cfg);
    LinkDepacketizer rx;
    std::vector<float> var(static_cast<size_t>(R.SD), 0.01f);
    const int64_t tell_Z = (tell_delta == kNeverTold || !R.scheduled) ? -1 : static_cast<int64_t>(R.Z_e) + tell_delta;
    for (uint64_t A = 0; A < R.run.fr.size(); ++A) {
        if (tell_Z >= 1 && A == static_cast<uint64_t>(tell_Z - 1) * kAirSuperframeFrames)
            check(dec.setMode(static_cast<uint64_t>(tell_Z), m1), "setMode accepted");
        const AirStreamFrameReport rep = dec.feedFrame(A / kAirSuperframeFrames,
            static_cast<uint32_t>(A % kAirSuperframeFrames), R.run.at(A).data(), var.data(), rx);
        if (!rep.accepted) ++R.not_accepted;
    }
    R.ds = dec.stats();
    R.got = drain(rx);
    return R;
}

// The ids a fresh depacketizer delivers from the containers of one superframe alone.
std::vector<uint32_t> idsInside(const ChangeRun& R, uint64_t k) {
    LinkDepacketizer d;
    const uint64_t end = k + 1 < R.n_sf ? R.first_unit[static_cast<size_t>(k + 1)] : R.sealed.size();
    for (uint64_t g = R.first_unit[static_cast<size_t>(k)]; g < end; ++g) {
        const Sealed& s = R.sealed[static_cast<size_t>(g)];
        d.onContainer(s.c.data() + 2, s.c.size() - kLinkContainerOverhead, s.ptr, s.seq);
    }
    std::vector<uint32_t> ids;
    LinkPacket p;
    while (d.pop(p)) ids.push_back(idOf(p));
    return ids;
}

uint64_t countDelivered(const std::vector<uint32_t>& inside, const std::vector<uint32_t>& got) {
    uint64_t n = 0;
    for (uint32_t id : inside) if (std::find(got.begin(), got.end(), id) != got.end()) ++n;
    return n;
}

// Every check of a change that the decoder was told about on time.
void changeChecks(const std::string& tag, const ChangeRun& R, uint8_t m0, uint8_t m1, uint64_t expect_Z) {
    check(R.scheduled, tag + ": the change was scheduled");
    if (!R.scheduled) return;
    checkEq(R.Z_e, expect_Z, tag + ": the superframe the change takes effect in");
    const uint64_t Zo = R.Z_e - 1;                 // the last old superframe
    const SfGrid& old = R.sf[static_cast<size_t>(Zo)];
    // The change is where scheduleModeChange says: the encoder's period mode.
    check(R.mode_after[static_cast<size_t>(R.Z_e * kAirSuperframeFrames - 1)] == m0, tag + ": the last frame before the change is the old mode");
    check(R.mode_after[static_cast<size_t>(R.Z_e * kAirSuperframeFrames)] == m1, tag + ": the first frame of the target superframe is the new mode");
    checkEq(R.es.flush_cells, old.flush, tag + ": flush cells counted by the encoder");
    checkEq(R.es.containers, R.sealed.size(), tag + ": containers pulled");

    // Every real cell of the old mode is on the air before the restart.
    if (old.robust && old.flush) {
        uint64_t worst = 0;
        for (uint64_t q = 0; q < old.Ng; ++q)
            worst = std::max(worst, airConvChannelPosition(Zo * R.sfN + q, old.il.conv.B_c, old.il.conv.P));
        check(worst < R.Z_e * R.sfN, tag + ": the last real cell of the old mode leaves before the restart (channel " +
              std::to_string(worst) + " of " + std::to_string(R.Z_e * R.sfN) + ")");
        // The cells themselves: the last old codeword with its repetition cells.
        uint64_t n = 0;
        const uint64_t bad = unitMismatches(R.run, old, Zo * R.sfN, old.units - 1,
                                            R.sealed[static_cast<size_t>(R.first_unit[static_cast<size_t>(Zo)] + old.units - 1)], R.SD, n);
        check(bad == 0, tag + ": the cells of the last old codeword are on the air as encoded (" + std::to_string(bad) + " of " + std::to_string(n) + " differ)");
    }
    // The new mode's first codeword is codeword 0 of its superframe.
    {
        uint64_t n = 0;
        const SfGrid& nw = R.sf[static_cast<size_t>(R.Z_e)];
        const uint64_t bad = unitMismatches(R.run, nw, R.Z_e * R.sfN, 0, R.sealed[static_cast<size_t>(R.first_unit[static_cast<size_t>(R.Z_e)])], R.SD, n);
        check(bad == 0, tag + ": codeword 0 of the target superframe is on the air as encoded (" + std::to_string(bad) + " of " + std::to_string(n) + " differ)");
    }

    // The decoder, told: every packet before and after the change, in order, none wrong, none twice.
    check(R.not_accepted == 0, tag + ": every frame accepted");
    uint64_t min_units = 0, all_units = 0;
    for (uint64_t k = 0; k < R.n_sf; ++k) {
        all_units += R.sf[static_cast<size_t>(k)].units;
        if (k + 1 < R.n_sf) min_units += R.sf[static_cast<size_t>(k)].units;
    }
    check(R.ds.completed >= min_units && R.ds.completed <= all_units,
          tag + ": codewords completed " + std::to_string(R.ds.completed) + " lies between " + std::to_string(min_units) + " and " + std::to_string(all_units));
    checkEq(R.ds.decoded, R.ds.completed, tag + ": every completed codeword decoded");
    checkEq(R.ds.failed, 0, tag + ": none failed");
    checkEq(R.ds.lost, 0, tag + ": none lost");
    std::string why;
    check(packetsOk(R.got, R.sent, true, 0, why), tag + ": every packet from id 0 in order, none wrong, none twice: " + why);
    std::vector<std::pair<uint64_t, bool>> steps;
    for (uint64_t g = 0; g < R.ds.completed; ++g) steps.emplace_back(g, false);
    check(idsOf(R.got) == oracleIds(R.sealed, 0, steps), tag + ": the delivered ids are those of the containers pulled, in order");
}

void testModeChange(const std::vector<RefPlan>& plans) {
    std::printf("[change: mode changes at f = 0 (vector 8) and the flush]\n");
    struct Row { const char* plan; uint8_t m0, m1; };
    const Row rows[] = {
        {"FFT 64", 48, 12},     // robust to robust, different (B_c, P): flush of 1992 cells
        {"FFT 64", 12, 48},     // robust to robust, the other way: flush of 574 cells
        {"default", 48, 12},    // robust to dense: flush
        {"default", 12, 48},    // dense to robust: no flush
        {"default", 12, 8},     // dense to dense: no flush
    };
    for (const Row& row : rows) {
        const RefPlan& rp = planNamed(plans, row.plan);
        const std::string tag = std::string(rp.name) + " mode " + std::to_string(row.m0) + " to " + std::to_string(row.m1);
        const ChangeRun R = changeRun(rp, row.m0, row.m1, kAirSuperframeFrames, 0);
        changeChecks(tag, R, row.m0, row.m1, 2);
        if (!R.scheduled) continue;
        const SfGrid& old = R.sf[static_cast<size_t>(R.Z_e - 1)];
        const SfGrid plain = sfGridOf(rp, row.m0, -1);
        std::printf("  %s: flush %" PRIu64 " cells; the last old superframe: grid %" PRIu64 " cells, F %" PRIu64 ", L %" PRIu64
                    ", %s tail, %" PRIu64 " payload bytes (%" PRIu64 " without a change, F %" PRIu64 "); cost %" PRIu64
                    " cells, %" PRIu64 " bytes; packets %zu of %u\n",
                    tag.c_str(), old.flush, old.Ng, old.per.F, old.per.L,
                    old.per.tail == AirTail::Repeat ? "repetition" : old.per.tail == AirTail::Shortened ? "shortened" : "other",
                    old.per.payload_bytes, plain.per.payload_bytes, plain.per.F, old.flush,
                    plain.per.payload_bytes - old.per.payload_bytes, R.got.pk.size(), R.sent);
        if (std::string(rp.name) == "FFT 64" && row.m0 == 48) {
            // Vector 8's flush example, at stream level.
            checkEq(old.flush, 1992, tag + ": flush cells (vector 8)");
            checkEq(old.Ng, 167928, tag + ": grid cells (vector 8)");
            checkEq(old.per.F, 79, tag + ": F (vector 8)");
            checkEq(old.per.L, 1080, tag + ": L (vector 8)");
            check(old.per.tail == AirTail::Repeat, tag + ": repetition tail (vector 8)");
            checkEq(old.per.payload_bytes, 4740, tag + ": payload bytes of the last old superframe (vector 8)");
        }
        if (std::string(rp.name) == "default" && row.m0 == 12) checkEq(old.flush, 0, tag + ": a dense mode is not flushed");
        if (std::string(rp.name) == "default" && row.m0 == 48) check(old.flush == old.il.conv.D_il && old.flush > 0, tag + ": robust to dense flushes the old interleaver");
    }
}

// A change requested after the last old superframe's period has started takes
// effect one superframe later, as the return value says.
void testLateChange(const std::vector<RefPlan>& plans) {
    std::printf("[late: a change requested too late]\n");
    struct Row { const char* plan; uint8_t m0, m1; };
    const Row rows[] = {{"FFT 64", 48, 12}, {"default", 12, 48}};
    // (frames emitted when it is asked, the superframe it must name)
    const struct { uint64_t after, Z; const char* what; } asks[] = {
        {0, 1, "before the first frame"},
        {1, 2, "after frame 0 of superframe 0"},
        {63, 2, "after frame 62 of superframe 0"},
        {64, 2, "after the last frame of superframe 0"},
        {65, 3, "after frame 0 of superframe 1"},
    };
    for (const Row& row : rows) {
        const RefPlan& rp = planNamed(plans, row.plan);
        for (const auto& a : asks) {
            const std::string tag = std::string(rp.name) + " mode " + std::to_string(row.m0) + " to " + std::to_string(row.m1) +
                                    ", asked " + a.what;
            const ChangeRun R = changeRun(rp, row.m0, row.m1, a.after, 0);
            changeChecks(tag, R, row.m0, row.m1, a.Z);
            std::printf("  %-90s takes effect in superframe %" PRIu64 ", flush %" PRIu64 ", %zu packets\n", tag.c_str(), R.Z_e,
                        R.scheduled ? R.sf[static_cast<size_t>(R.Z_e - 1)].flush : 0, R.got.pk.size());
        }
    }
}

// A decoder that is not told the change delivers no wrong packet and reports failures.
void testUntold(const std::vector<RefPlan>& plans) {
    std::printf("[untold: a decoder that is not told the change]\n");
    struct Row { const char* plan; uint8_t m0, m1; };
    const Row rows[] = {{"FFT 64", 48, 12}, {"default", 48, 12}, {"default", 12, 48}, {"default", 12, 8}};
    for (const Row& row : rows) {
        const RefPlan& rp = planNamed(plans, row.plan);
        const std::string tag = std::string(rp.name) + " mode " + std::to_string(row.m0) + " to " + std::to_string(row.m1) + ", not told";
        const ChangeRun R = changeRun(rp, row.m0, row.m1, kAirSuperframeFrames, kNeverTold);
        check(R.scheduled, tag + ": scheduled");
        if (!R.scheduled) continue;
        std::string why;
        check(R.not_accepted == 0, tag + ": every frame accepted");
        check(packetsOk(R.got, R.sent, false, 0, why), tag + ": every packet delivered is one that was sent, in order, none twice: " + why);
        // Only containers of the old mode's superframes can decode.
        const uint64_t old_units = R.first_unit[static_cast<size_t>(R.Z_e)];
        std::vector<std::pair<uint64_t, bool>> steps;
        for (uint64_t g = 0; g < old_units; ++g) steps.emplace_back(g, false);
        const std::vector<uint32_t> allowed = oracleIds(R.sealed, 0, steps);
        const std::vector<uint32_t> got = idsOf(R.got);
        bool subset = true;
        for (uint32_t id : got)
            if (std::find(allowed.begin(), allowed.end(), id) == allowed.end()) subset = false;
        check(subset, tag + ": every delivered packet came from a superframe of the old mode");
        for (uint64_t k = R.Z_e; k < R.n_sf; ++k)
            checkEq(countDelivered(idsInside(R, k), got), 0, tag + ": packets of superframe " + std::to_string(k) + " delivered");
        check(R.ds.decoded <= old_units, tag + ": no codeword of the new mode decoded");
        check(R.ds.failed > 0, tag + ": the codewords of the new mode are reported failed");
        check(R.ds.decoded + R.ds.failed + R.ds.lost == R.ds.completed, tag + ": completed = decoded + failed + lost");
        std::printf("  %-50s %zu packets, codewords completed %" PRIu64 ", decoded %" PRIu64 " (old-mode units %" PRIu64 "), failed %" PRIu64 ", lost %" PRIu64 "\n",
                    tag.c_str(), R.got.pk.size(), R.ds.completed, R.ds.decoded, old_units, R.ds.failed, R.ds.lost);
    }
}

// The control: a decoder told one superframe early or late delivers nothing of
// the affected superframe, beside a decoder told on time that delivers all of it.
void testToldControl(const std::vector<RefPlan>& plans) {
    std::printf("[told: control, a decoder told one superframe early or late]\n");
    struct Row { const char* plan; uint8_t m0, m1; };
    const Row rows[] = {{"FFT 64", 48, 12}, {"default", 12, 48}};
    for (const Row& row : rows) {
        const RefPlan& rp = planNamed(plans, row.plan);
        const std::string base = std::string(rp.name) + " mode " + std::to_string(row.m0) + " to " + std::to_string(row.m1);
        const ChangeRun on = changeRun(rp, row.m0, row.m1, kAirSuperframeFrames, 0);
        const ChangeRun early = changeRun(rp, row.m0, row.m1, kAirSuperframeFrames, -1);
        const ChangeRun late = changeRun(rp, row.m0, row.m1, kAirSuperframeFrames, 1);
        check(on.scheduled && early.scheduled && late.scheduled, base + ": scheduled");
        if (!(on.scheduled && early.scheduled && late.scheduled)) continue;
        const uint64_t Ze = on.Z_e;
        const std::vector<uint32_t> on_ids = idsOf(on.got);
        struct V { const char* name; const ChangeRun* r; uint64_t hit, spare; };
        // The superframe each wrong tell spoils (hit) and one it leaves alone (spare).
        const V vs[] = {{"told one superframe early", &early, Ze - 1, Ze}, {"told one superframe late", &late, Ze, Ze + 1}};
        for (const V& v : vs) {
            const std::string tag = base + ", " + v.name;
            const std::vector<uint32_t> hit = idsInside(on, v.hit), spare = idsInside(on, v.spare);
            const std::vector<uint32_t> ids = idsOf(v.r->got);
            check(!hit.empty() && !spare.empty(), tag + ": the superframes checked carry packets of their own");
            checkEq(countDelivered(hit, on_ids), hit.size(), tag + ": told on time, packets of superframe " + std::to_string(v.hit) + " delivered");
            checkEq(countDelivered(hit, ids), 0, tag + ": packets of the affected superframe " + std::to_string(v.hit) + " delivered");
            checkEq(countDelivered(spare, ids), spare.size(), tag + ": packets of superframe " + std::to_string(v.spare) + " delivered");
            std::string why;
            check(packetsOk(v.r->got, v.r->sent, false, 0, why), tag + ": no wrong packet: " + why);
            check(v.r->ds.failed + v.r->ds.lost > 0, tag + ": the decoder reports codewords failed or lost");
            std::printf("  %-60s superframe %" PRIu64 ": %zu packets of its own, 0 delivered (on time: %zu); %zu packets in all (on time %zu); failed %" PRIu64 ", lost %" PRIu64 "\n",
                        tag.c_str(), v.hit, hit.size(), static_cast<size_t>(countDelivered(hit, on_ids)), v.r->got.pk.size(), on.got.pk.size(), v.r->ds.failed, v.r->ds.lost);
        }
    }
}

// =========================================================================
// A decoder told of a change inside the superframe that announces it
// =========================================================================
struct Sent {
    std::vector<ComplexBuf> fr;
    uint64_t Z_e = 0;
};

// Frames of cells from mode m0, with a change to m1 asked for after the first
// superframe.
Sent encodeChange(const RefPlan& rp, uint8_t m0, uint8_t m1, bool pre, uint64_t n_sf = 4) {
    Sent t;
    Pipe pp(mkCfg(rp, m0, pre));
    pp.queueBytes(static_cast<size_t>(std::max(sfPayload(rp, m0, pre), sfPayload(rp, m1, pre)) * (n_sf + 1)));
    pp.enc->start(0, 0);
    for (uint64_t k = 0; k < n_sf * kAirSuperframeFrames; ++k) {
        if (k == kAirSuperframeFrames) check(pp.enc->scheduleModeChange(m1, t.Z_e), "change scheduled");
        if (!pp.emit()) { check(false, "emit refused"); break; }
        t.fr.push_back(pp.frame);
        pp.advance();
    }
    return t;
}

struct ToldRun {
    AirStreamDecoderStats st;
    std::vector<uint32_t> ids;
};

// Decode, telling the decoder of the change before it takes absolute frame `tell_at`.
ToldRun decodeTold(const RefPlan& rp, uint8_t m0, uint8_t m1, bool pre, const Sent& t, uint64_t tell_at) {
    AirStreamDecoder dec(mkCfg(rp, m0, pre));
    LinkDepacketizer rx;
    std::vector<float> var(t.fr.empty() ? 0 : t.fr[0].size(), 0.01f);
    for (uint64_t A = 0; A < t.fr.size(); ++A) {
        if (A == tell_at) check(dec.setMode(t.Z_e, m1), "setMode accepted");
        dec.feedFrame(A / kAirSuperframeFrames, static_cast<uint32_t>(A % kAirSuperframeFrames),
                      t.fr[static_cast<size_t>(A)].data(), var.data(), rx);
    }
    ToldRun r;
    r.st = dec.stats();
    r.ids = idsOf(drain(rx));
    return r;
}

void testToldInside(const std::vector<RefPlan>& plans) {
    std::printf("[inside: a decoder told of the change inside the announcing superframe]\n");
    struct Row { const char* plan; uint8_t m0, m1; bool pre; std::vector<uint64_t> frames; };
    const std::vector<uint64_t> at = {1, 8, 32, 48};
    const Row rows[] = {
        {"FFT 64", 48, 12, false, at},
        {"FFT 64", 12, 48, false, at},
        {"default", 48, 12, false, at},
        {"default", 12, 48, false, at},
        {"default", 12, 8, false, at},
        // Restarts at the preambles: inside the last period of the superframe too.
        {"FFT 64", 48, 12, true, {48, 61, 62}},
        {"default", 48, 12, true, {48, 57, 60}},
    };
    for (const Row& row : rows) {
        const RefPlan& rp = planNamed(plans, row.plan);
        const std::string tag = std::string(rp.name) + " mode " + std::to_string(row.m0) + " to " + std::to_string(row.m1) +
                                (row.pre ? ", preamble restarts" : "");
        const Sent t = encodeChange(rp, row.m0, row.m1, row.pre);
        checkEq(t.Z_e, 2, tag + ": the superframe of the change");
        if (t.Z_e != 2) continue;
        // Told before the announcing superframe starts: the reference.
        const ToldRun on = decodeTold(rp, row.m0, row.m1, row.pre, t, (t.Z_e - 1) * kAirSuperframeFrames);
        checkEq(on.st.failed + on.st.lost, 0, tag + ": told ahead, codewords failed or lost");
        check(!on.ids.empty(), tag + ": packets delivered");
        for (uint64_t f : row.frames) {
            const std::string w = tag + ", told at frame " + std::to_string(f);
            const ToldRun r = decodeTold(rp, row.m0, row.m1, row.pre, t, (t.Z_e - 1) * kAirSuperframeFrames + f);
            checkEq(r.st.failed, 0, w + ": codewords failed");
            checkEq(r.st.lost, 0, w + ": codewords lost");
            checkEq(r.st.decoded, on.st.decoded, w + ": codewords decoded");
            check(r.ids == on.ids, w + ": the packets are those of the decoder told ahead");
            std::printf("  %-72s decoded %" PRIu64 " (ahead %" PRIu64 "), failed %" PRIu64 ", lost %" PRIu64 ", packets %zu (ahead %zu)\n",
                        w.c_str(), r.st.decoded, on.st.decoded, r.st.failed, r.st.lost, r.ids.size(), on.ids.size());
        }
    }
}

// reset() forgets the changes told: the superframe count starts again with the
// next tune-in, and the mode is the configuration's.
void testResetSchedule(const std::vector<RefPlan>& plans) {
    std::printf("[reset: the mode schedule after reset()]\n");
    struct Row { const char* plan; uint8_t m0, m1; };
    const Row rows[] = {{"FFT 64", 48, 12}, {"default", 12, 48}};
    for (const Row& row : rows) {
        const RefPlan& rp = planNamed(plans, row.plan);
        const std::string tag = std::string(rp.name) + " mode " + std::to_string(row.m0) + " after reset";
        Pipe pp(mkCfg(rp, row.m0));
        pp.queueBytes(static_cast<size_t>(sfPayload(rp, row.m0, false)) * 4);
        check(pp.dec->setMode(3, row.m1), tag + ": setMode accepted");
        check(!pp.dec->setMode(2, row.m0), tag + ": a change ahead of one already told is refused");
        pp.dec->reset();
        check(pp.dec->setMode(1, row.m1), tag + ": setMode accepted after reset");
        pp.dec->reset();
        pp.enc->start(0, 0);
        for (uint64_t k = 0; k < 3 * kAirSuperframeFrames; ++k) {
            if (!pp.emit()) { check(false, "emit refused"); break; }
            pp.feed(pp.Zt, pp.ft);
            pp.advance();
        }
        checkEq(pp.dec->stats().failed + pp.dec->stats().lost, 0, tag + ": codewords failed or lost");
        check(pp.dec->stats().decoded > 0, tag + ": codewords decoded");
        std::printf("  %-50s decoded %" PRIu64 ", failed %" PRIu64 ", lost %" PRIu64 "\n", tag.c_str(),
                    pp.dec->stats().decoded, pp.dec->stats().failed, pp.dec->stats().lost);
    }
}

// =========================================================================
// White noise, and symbols hit on the channel with the detector on and off
// =========================================================================
enum class Hit { None, Zeroed, Impulse };

struct NoisyRun {
    bool        ok = false;       // every frame taken, every packet valid and in order
    std::string why;
    bool        contiguous = false;
    size_t      packets = 0;
    uint64_t    reported_lost = 0;
    AirStreamDecoderStats st;
};

// `n_sf` full superframes through white noise at `snr_db` (Es/N0 a cell). In
// each superframe `hit` strikes four adjacent symbols of one frame: the signal
// is gone and the noise stays (Zeroed), or noise 20 dB above the floor is added
// (Impulse). The decoder is told the floor's variance on every cell, as a
// receiver that did not see the event would. The noise and the places of the
// hits depend on `seed` only, so two runs that differ in the detector get the
// same cells.
NoisyRun noisyRun(const RefPlan& rp, uint8_t mode, double snr_db, int n_sf, Hit hit, bool detector, uint32_t seed) {
    NoisyRun r;
    Pipe pp(mkCfg(rp, mode));
    pp.gen.seed(seed);
    pp.dec->setDetectorEnabled(detector);
    pp.queueBytes(static_cast<size_t>(sfPayload(rp, mode, false)) * static_cast<size_t>(n_sf + 1));
    const uint32_t sent = pp.next_id;
    const size_t D = static_cast<size_t>(rp.plan.data_cells);
    const size_t S = static_cast<size_t>(pp.enc->frame().symbols);
    const float burst_sd = static_cast<float>(std::sqrt(100.0 * std::pow(10.0, -snr_db / 10.0) / 2.0));
    pp.enc->start(0, 0);
    for (int i = 0; i < n_sf * static_cast<int>(kAirSuperframeFrames); ++i) {
        if (!pp.emit()) { r.why = "emit refused"; return r; }
        const uint32_t Z = static_cast<uint32_t>(pp.Zt);
        const bool struck = hit != Hit::None && pp.ft == 4 + mix32(seed, Z, 1) % 56;
        const size_t first = struck ? (mix32(seed, Z, 2) % (S - 3)) * D : 0;
        if (struck && hit == Hit::Zeroed) std::fill_n(pp.frame.begin() + static_cast<std::ptrdiff_t>(first), 4 * D, ComplexSample(0.f, 0.f));
        pp.noise(snr_db);
        if (struck && hit == Hit::Impulse)
            for (size_t k = first; k < first + 4 * D; ++k) pp.frame[k] += ComplexSample(burst_sd * pp.nd(pp.gen), burst_sd * pp.nd(pp.gen));
        const AirStreamFrameReport rep = pp.feed(pp.Zt, pp.ft);
        if (!rep.accepted) { r.why = "feed refused"; return r; }
        r.reported_lost += rep.reported_lost;
        pp.advance();
    }
    const Got g = drain(pp.rx);
    r.packets = g.pk.size();
    r.st = pp.dec->stats();
    std::string gap;
    r.contiguous = packetsOk(g, sent, true, 0, gap);
    r.ok = packetsOk(g, sent, false, 0, r.why);
    return r;
}

uint32_t noiseSeed() { const char* e = std::getenv("GW_AIR_STREAM_SEED"); return e ? static_cast<uint32_t>(std::strtoul(e, nullptr, 10)) : 1u; }

void testNoise(const std::vector<RefPlan>& plans) {
    std::printf("[noise: white noise at the mode's loss point +2 dB, and at -3 dB as the control]\n");
    for (const char* name : {"FFT 64", "SSB", "FFT 128", "default"})
        for (const uint8_t mode : {uint8_t{48}, uint8_t{12}}) {
            const RefPlan& rp = planNamed(plans, name);
            const std::string tag = tagOf(rp, mode, false);
            const double loss = static_cast<double>(linkModeLossPointDb(mode));
            const int n_sf = mode == 48 ? 4 : 1;
            const NoisyRun r = noisyRun(rp, mode, loss + 2.0, n_sf, Hit::None, true, noiseSeed());
            check(r.ok, tag + ": +2 dB, packets valid and in order: " + r.why);
            check(r.contiguous && r.packets > 0, tag + ": +2 dB, every packet from the first one, none skipped");
            check(r.st.failed == 0 && r.st.lost == 0 && r.reported_lost == 0, tag + ": +2 dB, no codeword failed or lost");
            // The same stream where most codewords must fail: the noise is there, and no
            // packet of a failed codeword gets through as a good one.
            const NoisyRun c = noisyRun(rp, mode, loss - 3.0, 1, Hit::None, true, noiseSeed());
            check(c.ok, tag + ": -3 dB, what is delivered is valid: " + c.why);
            check(c.st.failed * 10 > c.st.completed * 9, tag + ": -3 dB, more than 9 of 10 codewords fail");
            check(c.reported_lost == c.st.failed + c.st.lost, tag + ": -3 dB, every failed codeword is reported lost");
            std::printf("  %-18s +2 dB: %" PRIu64 " codewords, %" PRIu64 " failed, %zu packets; -3 dB: %" PRIu64 " codewords, %" PRIu64 " failed, %zu packets\n",
                        tag.c_str(), r.st.completed, r.st.failed, r.packets, c.st.completed, c.st.failed, c.packets);
        }
}

void testHits(const std::vector<RefPlan>& plans) {
    std::printf("[hits: four adjacent symbols a superframe, the same cells with the detector on and off]\n");
    struct Row { const char* plan; uint8_t mode; };
    uint64_t failed_on[2] = {0, 0}, failed_off[2] = {0, 0};
    for (const Row& row : {Row{"FFT 64", 48}, Row{"SSB", 48}, Row{"FFT 128", 48}, Row{"default", 48}, Row{"FFT 64", 12}, Row{"SSB", 12}}) {
        const RefPlan& rp = planNamed(plans, row.plan);
        for (const Hit hit : {Hit::Zeroed, Hit::Impulse})
            for (const double off : {1.0, 2.0}) {
                const int kind = hit == Hit::Zeroed ? 0 : 1;
                const std::string tag = tagOf(rp, row.mode, false) + (kind ? ", impulse, +" : ", zeroed, +") + (off > 1.5 ? "2 dB" : "1 dB");
                const double snr = static_cast<double>(linkModeLossPointDb(row.mode)) + off;
                const int n_sf = row.mode == 48 ? 3 : 1;
                const NoisyRun on = noisyRun(rp, row.mode, snr, n_sf, hit, true, noiseSeed());
                const NoisyRun no = noisyRun(rp, row.mode, snr, n_sf, hit, false, noiseSeed());
                failed_on[kind] += on.st.failed;
                failed_off[kind] += no.st.failed;
                check(on.ok && no.ok, tag + ": packets valid and in order: " + on.why + no.why);
                check(on.packets >= no.packets, tag + ": the detector delivers no fewer packets");
                check(on.st.failed <= no.st.failed, tag + ": the detector loses no more codewords");
                if (off > 1.5) check(on.st.failed == 0 && on.contiguous, tag + ": nothing is lost with the detector on");
                const uint64_t D = rp.plan.data_cells;
                if (hit == Hit::Zeroed) check(on.st.cells_erased + on.st.cells_rescaled >= 4 * D, tag + ": the dead symbols are erased or rescaled");
                else check(on.st.cells_impulse >= 4 * D, tag + ": the impulse symbols are flagged");
                check(no.st.cells_impulse + no.st.cells_rescaled + no.st.cells_erased == 0, tag + ": the detector is off");
                std::printf("  %-32s failed %2" PRIu64 " on, %2" PRIu64 " off; packets %4zu on, %4zu off; cells raised %" PRIu64 ", rescaled %" PRIu64 ", erased %" PRIu64 "\n",
                            tag.c_str(), on.st.failed, no.st.failed, on.packets, no.packets,
                            on.st.cells_impulse, on.st.cells_rescaled, on.st.cells_erased);
            }
    }
    // The comparison means something only if the hits cost codewords without the detector.
    std::printf("  codewords failed, all rows: zeroed %" PRIu64 " on, %" PRIu64 " off; impulse %" PRIu64 " on, %" PRIu64 " off\n",
                failed_on[0], failed_off[0], failed_on[1], failed_off[1]);
    check(failed_off[0] > failed_on[0], "zeroed symbols cost codewords that the detector saves");
    check(failed_off[1] > failed_on[1], "impulse symbols cost codewords that the detector saves");
    // A dense mode runs no detector: the switch changes nothing there.
    {
        const RefPlan& rp = planNamed(plans, "FFT 128");
        const double snr = static_cast<double>(linkModeLossPointDb(12)) + 2.0;
        const NoisyRun on = noisyRun(rp, 12, snr, 1, Hit::Zeroed, true, noiseSeed());
        const NoisyRun no = noisyRun(rp, 12, snr, 1, Hit::Zeroed, false, noiseSeed());
        check(on.ok && no.ok && on.packets == no.packets && on.st.failed == no.st.failed, "FFT 128 mode 12: the switch changes nothing on a dense mode");
        check(on.st.cells_impulse + on.st.cells_rescaled + on.st.cells_erased == 0, "FFT 128 mode 12: no detector on a dense mode");
    }
}

} // namespace

int main(int argc, char** argv) {
    if (argc > 1) g_part = argv[1];
    if (!g_part.empty() && g_part != "vectors" && g_part != "events") {
        std::printf("usage: air_stream_test [vectors|events]\n");
        return 2;
    }
    g_print = std::getenv("GW_AIR_STREAM_PRINT") != nullptr;
    if (const char* o = std::getenv("GW_AIR_STREAM_ONLY")) g_only = o;
    const std::vector<RefPlan> plans = makePlans();
    if (want("vector 2")) testVector2(plans);
    if (want("loopback")) testLoopback(plans);
    if (want("vector 17")) testCapacity(plans);
    if (want("control")) testShiftControl(plans);
    if (want("a:")) testStartInside(plans);
    if (want("b:")) testVector13(plans);
    if (want("c:")) testVector5(plans);
    if (want("d:")) testTuneAll(plans);
    if (want("e:")) testGaps(plans);
    if (want("f:")) { testPerFrameControl(plans); testLabelControl(plans); }
    if (want("change")) testModeChange(plans);
    if (want("late")) testLateChange(plans);
    if (want("untold")) testUntold(plans);
    if (want("toldctl")) testToldControl(plans);
    if (want("inside")) testToldInside(plans);
    if (want("reset")) testResetSchedule(plans);
    if (want("noise")) testNoise(plans);
    if (want("hits")) testHits(plans);
    if (g_failures == 0) std::printf("air_stream_test: all checks passed\n");
    else std::printf("air_stream_test: %d check(s) FAILED\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
