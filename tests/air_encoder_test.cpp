/**
 * @file air_encoder_test.cpp
 * @brief What the stream encoder tells its caller (air_stream.hpp): the payload
 *        bytes the next frame pulls, the frames until every pulled byte is at
 *        the receiver, and restarts that keep or name the mode; with controls
 *        that fail on the defects they name.
 */
#include "air_stream.hpp"

#include "air_frame.hpp"
#include "link_frame.hpp"
#include "ofdm.hpp"

#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <string>
#include <vector>

namespace {
bool     g_count_new = false;
uint64_t g_new_calls = 0;
}

void* operator new(std::size_t n) {
    if (g_count_new) ++g_new_calls;
    void* p = std::malloc(n ? n : 1);
    if (!p) throw std::bad_alloc();
    return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

using namespace gw;

namespace {

int g_failures = 0;

void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}
void checkEq(uint64_t got, uint64_t want, const std::string& what) {
    if (got != want) {
        ++g_failures;
        std::printf("  FAIL: %s: got %" PRIu64 ", want %" PRIu64 "\n", what.c_str(), got, want);
    }
}

struct RefPlan {
    const char* name;
    AirPlan     plan;
    uint32_t    P_pre;
    uint8_t     robust, dense;   // one mode of each interleaver on this plan
};

std::vector<RefPlan> makePlans() {
    OFDMParams fft64;  fft64.fft_size = 64;  fft64.sample_rate = 12000; fft64.cp_samples = 8;
    const OFDMParams def;
    return {{"FFT 64", airPlanFromOfdm(fft64), 4, 12, 32}, {"default", airPlanFromOfdm(def), 8, 48, 12}};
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

LinkPacket makePacket(uint32_t id) {
    LinkPacket p;
    p.stream = static_cast<uint8_t>(id % 7);
    p.data.resize(8 + mix32(id, 1u, 2u) % 150);
    for (size_t j = 0; j < p.data.size(); ++j)
        p.data[j] = j < 4 ? static_cast<uint8_t>(id >> (8 * j))
                          : static_cast<uint8_t>(mix32(id, static_cast<uint32_t>(j), 3u));
    return p;
}

// An encoder, its queue, and the next frame's place.
struct Tx {
    AirStreamEncoder enc;
    LinkPacketizer   q;
    uint32_t         next_id = 0;
    uint64_t         Z = 0;
    uint32_t         f = 0;
    ComplexBuf       cells;

    explicit Tx(const AirStreamConfig& c) : enc(c) {
        if (!enc.ok()) { std::printf("setup refused: %s\n", enc.reason().c_str()); std::exit(1); }
        cells.resize(static_cast<size_t>(enc.frame().cells_per_frame));
    }
    void queue(size_t bytes) {
        while (q.queuedBytes() < bytes) {
            const LinkPacket p = makePacket(next_id++);
            q.push(p.stream, p.data.data(), p.data.size());
        }
    }
    bool start(uint64_t z, uint32_t fr) { Z = z; f = fr; return enc.start(z, fr); }
    bool start(uint64_t z, uint32_t fr, uint8_t mode) { Z = z; f = fr; return enc.start(z, fr, mode); }
    bool emit() {
        if (!enc.emitFrame(Z, f, q, cells.data())) return false;
        if (++f == kAirSuperframeFrames) { f = 0; ++Z; }
        return true;
    }
    // Container payload bytes pulled so far.
    uint64_t payload() const {
        return enc.stats().container_bytes - kAirContainerOverheadBytes * enc.stats().containers;
    }
};

struct Tally {
    uint64_t frames = 0, zero = 0, bytes = 0, late_mismatch = 0, last = 0;
};

// Emit `n` frames, checking the prediction of each against what it pulled: the
// containers' payload, and the bytes that left a queue that never runs dry (a
// container leaves at most its last byte as a pad).
bool predictRun(Tx& t, uint64_t n, const std::string& tag, Tally& tl) {
    for (uint64_t k = 0; k < n; ++k) {
        t.queue(8000);
        const size_t q0 = t.q.queuedBytes();
        const uint64_t p0 = t.payload(), c0 = t.enc.stats().containers;
        g_new_calls = 0;
        g_count_new = true;
        const size_t pred = t.enc.nextFramePayloadBytes();
        g_count_new = false;
        const uint64_t news = g_new_calls;
        if (news != 0) { check(false, tag + ": the prediction allocates"); return false; }
        if (t.enc.nextFramePayloadBytes() != pred) { check(false, tag + ": the prediction changes when asked twice"); return false; }
        if (!t.emit()) { check(false, tag + ": emit refused"); return false; }
        const uint64_t pulled = t.payload() - p0, taken = q0 - t.q.queuedBytes();
        if (pred != pulled || taken > pred || taken + (t.enc.stats().containers - c0) < pred) {
            check(false, tag + ": frame " + std::to_string(tl.frames) + " predicted " + std::to_string(pred) +
                             ", pulled " + std::to_string(pulled) + ", queue gave " + std::to_string(taken));
            return false;
        }
        if (tl.frames && tl.last != pulled) ++tl.late_mismatch;
        tl.last = pulled;
        tl.bytes += pulled;
        tl.zero += pulled == 0;
        ++tl.frames;
    }
    return true;
}

void testModes(const std::vector<RefPlan>& plans) {
    std::printf("[the two modes]\n");
    for (const RefPlan& p : plans) {
        check(airInterleaver(p.plan, airModeInfo(p.robust), AirFraming::Broadcast).kind == AirInterleaverKind::Convolutional,
              tagOf(p, p.robust, false) + " is robust");
        check(airInterleaver(p.plan, airModeInfo(p.dense), AirFraming::Broadcast).kind == AirInterleaverKind::Block,
              tagOf(p, p.dense, false) + " is dense");
    }
}

void testPrediction(const std::vector<RefPlan>& plans) {
    std::printf("[payload of the next frame: two superframes, and across a mode change]\n");
    for (const RefPlan& p : plans) {
        for (uint8_t mode : {p.robust, p.dense}) {
            for (int pre = 0; pre < 2; ++pre) {
                const std::string tag = tagOf(p, mode, pre != 0);
                Tx t(mkCfg(p, mode, pre != 0));
                checkEq(t.enc.nextFramePayloadBytes(), 0, tag + ": nothing before start");
                t.start(0, 0);
                Tally tl;
                if (!predictRun(t, 2 * kAirSuperframeFrames, tag, tl)) continue;
                // Then to the other mode, two superframes on.
                uint64_t Ze = 0;
                const uint8_t other = mode == p.robust ? p.dense : p.robust;
                if (!predictRun(t, 5, tag, tl)) continue;
                check(t.enc.scheduleModeChange(other, Ze), tag + ": change scheduled");
                if (!predictRun(t, (Ze + 1) * kAirSuperframeFrames - (t.Z * kAirSuperframeFrames + t.f), tag, tl)) continue;
                checkEq(t.enc.currentMode(), other, tag + ": the change took place");
                std::printf("  %-36s %" PRIu64 " frames, %" PRIu64 " bytes, %" PRIu64 " frames of 0\n",
                            tag.c_str(), tl.frames, tl.bytes, tl.zero);
                // Control: the figure of the frame before does not pass.
                check(tl.late_mismatch > 0, tag + ": control, a prediction one frame late is caught");
            }
        }
    }
    std::printf("[payload of the next frame: a start at every frame of a superframe]\n");
    struct Row { size_t plan; uint8_t mode; };
    // The default plan at mode 8 has a period whose last block is repetition alone.
    for (const Row r : {Row{0, plans[0].robust}, Row{0, plans[0].dense}, Row{1, plans[1].robust},
                        Row{1, plans[1].dense}, Row{1, 8}}) {
        for (int pre = 0; pre < 2; ++pre) {
            const std::string tag = tagOf(plans[r.plan], r.mode, pre != 0) + " start";
            Tx t(mkCfg(plans[r.plan], r.mode, pre != 0));
            Tally tl;
            for (uint32_t f = 0; f < kAirSuperframeFrames; ++f) {
                t.start(3, f);
                if (!predictRun(t, 3, tag + " at " + std::to_string(f), tl)) break;
            }
        }
    }
}

// Ids received, each checked against what was sent, in order without a gap.
size_t received(const std::vector<ComplexBuf>& frames, size_t n, const AirStreamConfig& cfg,
                uint64_t A0, uint32_t sent, const std::string& tag, const std::vector<std::pair<uint64_t, uint8_t>>& changes) {
    AirStreamDecoder dec(cfg);
    for (const auto& c : changes) check(dec.setMode(c.first, c.second), tag + ": the decoder takes the change");
    LinkDepacketizer rx;
    const std::vector<float> var(static_cast<size_t>(dec.frame().cells_per_frame), 0.01f);
    size_t got = 0;
    LinkPacket p;
    for (size_t k = 0; k < n; ++k) {
        const uint64_t A = A0 + k;
        if (!dec.feedFrame(A / kAirSuperframeFrames, static_cast<uint32_t>(A % kAirSuperframeFrames),
                           frames[k].data(), var.data(), rx).accepted) {
            check(false, tag + ": feed refused");
            return got;
        }
        while (rx.pop(p)) {
            const LinkPacket ref = makePacket(static_cast<uint32_t>(got));
            if (got >= sent || p.data != ref.data || p.stream != ref.stream) { check(false, tag + ": a wrong packet"); return got; }
            ++got;
        }
    }
    return got;
}

// Queue `bytes`, emit from (0, 0) until the queue is empty, ask how many frames
// are still needed, and emit exactly those. A fresh receiver then has every
// packet, and without the last frame it does not.
void sentCase(const RefPlan& p, uint8_t mode, bool pre, size_t bytes, int change_to = -1) {
    const std::string tag = tagOf(p, mode, pre) + " " + std::to_string(bytes) + " bytes" +
                            (change_to >= 0 ? " across a change" : "");
    const AirStreamConfig cfg = mkCfg(p, mode, pre);
    Tx t(cfg);
    t.start(0, 0);
    checkEq(t.enc.framesUntilSent(), 0, tag + ": nothing outstanding after start");
    std::vector<ComplexBuf> fr;
    std::vector<std::pair<uint64_t, uint8_t>> changes;
    if (change_to >= 0) {
        uint64_t Ze = 0;
        check(t.enc.scheduleModeChange(static_cast<uint8_t>(change_to), Ze), tag + ": change scheduled");
        changes.emplace_back(Ze, static_cast<uint8_t>(change_to));
        // The queue is filled two frames before the change.
        while (t.Z * kAirSuperframeFrames + t.f < Ze * kAirSuperframeFrames - 2) {
            if (!t.emit()) { check(false, tag + ": emit refused"); return; }
            fr.push_back(t.cells);
        }
        checkEq(t.enc.framesUntilSent(), 0, tag + ": empty containers are not waited for");
    }
    t.queue(bytes);
    const uint32_t sent = t.next_id;
    while (t.q.queuedBytes() > 0) {
        if (!t.emit()) { check(false, tag + ": emit refused"); return; }
        fr.push_back(t.cells);
    }
    const size_t n = t.enc.framesUntilSent();
    for (size_t k = 0; k < n; ++k) {
        checkEq(t.enc.framesUntilSent(), n - k, tag + ": the count falls by one a frame");
        if (!t.emit()) { check(false, tag + ": emit refused"); return; }
        fr.push_back(t.cells);
    }
    checkEq(t.enc.framesUntilSent(), 0, tag + ": nothing outstanding at the end");
    const size_t all = received(fr, fr.size(), cfg, 0, sent, tag, changes);
    checkEq(all, sent, tag + ": every packet after that many frames");
    const size_t less = received(fr, fr.size() - 1, cfg, 0, sent, tag, changes);
    check(less < sent, tag + ": control, one frame fewer loses a packet");
    std::printf("  %-52s %zu more frames: %zu of %u packets, one frame fewer %zu\n",
                tag.c_str(), n, all, sent, less);
}

void testFramesUntilSent(const std::vector<RefPlan>& plans) {
    std::printf("[frames until every pulled byte is at the receiver]\n");
    for (const RefPlan& p : plans) {
        for (uint8_t mode : {p.robust, p.dense}) {
            const AirModeInfo mi = airModeInfo(mode);
            const AirPeriod per = airPeriod(mi, airFrame(p.plan).superframe_cells);
            sentCase(p, mode, false, 40);
            // The last packet bytes in the period's last codeword, with the
            // cells of its tail behind it.
            const size_t B = static_cast<size_t>(mi.B_full);
            const size_t F = static_cast<size_t>(per.F);
            sentCase(p, mode, false, per.tail == AirTail::Shortened ? F * B + static_cast<size_t>(per.B_sh) / 2
                                                                    : (F - 1) * B + B / 2);
            sentCase(p, mode, true, 3 * B);
            sentCase(p, mode, false, 3 * B, mode == p.robust ? p.dense : p.robust);
        }
    }
    // A repeated tail that reaches the receiver one frame after the codeword it
    // repeats.
    {
        const AirModeInfo mi = airModeInfo(1);
        const AirPeriod per = airPeriod(mi, airFrame(plans[0].plan).superframe_cells);
        check(per.tail == AirTail::Repeat, "FFT 64 mode 1 has a repeated tail");
        const size_t B = static_cast<size_t>(mi.B_full);
        sentCase(plans[0], 1, false, (static_cast<size_t>(per.F) - 1) * B + B / 2);
    }
    // A dense block of three codewords that ends one frame after its first
    // codeword does: the bytes are in that first codeword.
    {
        const size_t B = static_cast<size_t>(airModeInfo(8).B_full);
        sentCase(plans[1], 8, false, 30 * B + B / 2);
    }
    // Between two robust modes, with and without a flush of the interleaver.
    sentCase(plans[0], 12, false, 2000, 48);
    sentCase(plans[0], 48, false, 2000, 12);
}

// The next `n` frames of both are equal.
bool sameFrames(Tx& a, Tx& b, size_t n) {
    for (size_t k = 0; k < n; ++k) {
        a.queue(8000);
        b.queue(8000);
        if (!a.emit() || !b.emit() || a.cells != b.cells) return false;
    }
    return true;
}

// Restart `t` (mode argument below 0: the two-argument start) and compare with
// an encoder configured in `mode` that starts there with the same queue.
bool restartsAs(Tx& t, const RefPlan& p, uint32_t f, int arg, uint8_t mode) {
    const bool ok = arg < 0 ? t.start(9, f) : t.start(9, f, static_cast<uint8_t>(arg));
    if (!ok) return false;
    Tx ref(mkCfg(p, mode));
    ref.q = t.q;
    ref.next_id = t.next_id;
    ref.start(9, f);
    return sameFrames(t, ref, 6);
}

void testStart(const std::vector<RefPlan>& plans) {
    std::printf("[restarts keep or name the mode]\n");
    const RefPlan& p = plans[0];
    Tx t(mkCfg(p, p.dense));
    t.start(0, 0);
    for (int k = 0; k < 4; ++k) { t.queue(8000); t.emit(); }
    check(t.enc.framesUntilSent() > 0, "bytes outstanding before the restart");
    const AirStreamEncoderStats before = t.enc.stats();
    check(t.start(9, 5, p.robust), "start in a named mode");
    checkEq(t.enc.framesUntilSent(), 0, "a restart drops what was outstanding");
    checkEq(t.enc.currentMode(), p.robust, "the named mode is in force");
    checkEq(t.enc.stats().frames, before.frames, "frames are kept");
    checkEq(t.enc.stats().containers, before.containers, "containers are kept");
    checkEq(t.enc.stats().container_bytes, before.container_bytes, "container bytes are kept");
    check(restartsAs(t, p, 5, p.robust, p.robust), "a named start sends what that mode's encoder sends");
    check(t.enc.stats().frames == before.frames + 6, "statistics run on across starts");
    check(restartsAs(t, p, 17, -1, p.robust), "a two-argument start keeps the mode in force");
    // Control: the configured mode sends something else.
    check(!restartsAs(t, p, 17, -1, p.dense), "control, the configured mode is told apart");

    // A change that is scheduled and not yet due is dropped by a restart.
    uint64_t Ze = 0;
    check(t.enc.scheduleModeChange(p.dense, Ze), "change scheduled");
    check(restartsAs(t, p, 40, -1, p.robust), "a change not yet due is dropped");
    check(t.enc.scheduleModeChange(p.dense, Ze), "a new change can be scheduled after the restart");
    // At the first frame of the target superframe the new mode is in force.
    while (t.Z * kAirSuperframeFrames + t.f + 1 < Ze * kAirSuperframeFrames) { t.queue(8000); t.emit(); }
    checkEq(t.enc.currentMode(), p.robust, "the last frame before a change is the old mode");
    t.queue(8000);
    t.emit();
    checkEq(t.enc.currentMode(), p.dense, "just before the first frame of a change the mode is the new one");
    check(restartsAs(t, p, 2, -1, p.dense), "a change that is due at the next frame is kept");

    // A refused mode changes nothing.
    Tx u(mkCfg(p, p.robust)), v(mkCfg(p, p.robust));
    u.start(0, 0);
    v.start(0, 0);
    check(sameFrames(u, v, 3), "two encoders agree");
    check(!u.enc.start(9, 5, 255), "an undefined mode is refused");
    check(!u.enc.reason().empty(), "and says why");
    check(!u.enc.start(9, kAirSuperframeFrames, p.dense), "a frame number out of range is refused");
    check(sameFrames(u, v, 3), "a refused start changes nothing");
}

} // namespace

int main() {
    const std::vector<RefPlan> plans = makePlans();
    testModes(plans);
    testPrediction(plans);
    testFramesUntilSent(plans);
    testStart(plans);
    std::printf(g_failures ? "%d failures\n" : "all checks passed\n", g_failures);
    return g_failures ? 1 : 0;
}
