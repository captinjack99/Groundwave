/**
 * @file carrier_air_restart_test.cpp
 * @brief CarrierTx on the stream air interface where the stream does not simply
 *        run on: restart(), a hole in the sample stream, mode changes, their
 *        announcement, and the peak reducer on the frames.
 *
 * A model transmitter is made of the same public parts (stream encoder,
 * modulator, pilot signs) and is driven by the test, which says where it starts
 * and when a change is asked of its encoder. CarrierTx must give the same
 * samples, so every word, counter, cell, and preamble is compared at once.
 *
 * For the announcement a listener demodulates what CarrierTx sends, with known
 * timing, and hears of a change from the link-control message alone.
 *
 * Usage: carrier_air_restart_test <restart | hole | mode | announce | withdrawn | papr>
 */
#include "air_control.hpp"
#include "air_test_signal.hpp"
#include "carrier_link.hpp"
#include "papr_reducer.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;
void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

// ---------------------------------------------------------------------------
// Plans
// ---------------------------------------------------------------------------

std::vector<airtest::Plan> plans() {
    std::vector<airtest::Plan> v = airtest::measuredPlans();
    OFDMParams one = airtest::ofdmOf(256, 8000, CyclicPrefix::CP_1_8, 32);
    CarrierRun r;
    r.first_freq = -38;
    r.count = 77;
    one.explicit_runs = {r};
    v.push_back({"SSB one run", one});
    v.push_back({"FFT 1024", airtest::ofdmOf(1024, 48000, CyclicPrefix::CP_1_8, 0)});
    return v;
}

AirPreambles g_preambles = kCarrierPreamblesDefault;   ///< what the transmitters of this run send

CarrierLinkConfig configFor(const OFDMParams& o, std::vector<uint8_t> declared, uint8_t mode) {
    CarrierModes m;
    m.declared = std::move(declared);
    m.preambles = g_preambles;
    CarrierLinkConfig c = makeCarrierLinkConfig(o, m);
    c.tx_mode = mode;
    return c;
}

bool same(const ComplexBuf& a, const ComplexBuf& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(ComplexSample)) == 0;
}

// ---------------------------------------------------------------------------
// The model and the pair
// ---------------------------------------------------------------------------

struct Model {
    CarrierLinkConfig cfg;
    std::unique_ptr<AirStreamEncoder> enc;
    LinkPacketizer pk;
    OFDMModulator mod;
    ComplexBuf cells, body;
    bool begins = true;   ///< the next frame starts a transmission

    explicit Model(const CarrierLinkConfig& c) : cfg(c), mod(c.ofdm) { start(0, 0, c.tx_mode); }

    // A fresh encoder, started there.
    void start(uint64_t Z, uint32_t f, uint8_t mode) {
        AirStreamConfig sc;
        sc.plan = cfg.air.plan;
        sc.mode = mode;
        sc.interleaver_seed = cfg.air.interleaver_seed;
        sc.P_pre = cfg.air.preamble_every_frames;
        enc = std::make_unique<AirStreamEncoder>(sc);
        if (!enc->ok() || !enc->start(Z, f)) check(false, "model: the encoder did not start: " + enc->reason());
        cells.assign(static_cast<size_t>(enc->frame().cells_per_frame), ComplexSample(0.f, 0.f));
        hole();
    }

    // Samples are missing before the next frame: the transmission starts anew.
    void hole() {
        mod.reset();
        begins = true;
    }

    void schedule(uint8_t mode, uint64_t want_Z) {
        uint64_t Z = 0;
        check(enc->scheduleModeChange(mode, Z) && Z == want_Z, "model: the change lands where the test expects it");
    }

    void modulate(ComplexBuf& out, uint8_t word, uint32_t f, bool pre) {
        out.clear();
        AirPilotSigns signs(cfg.air.pilots, word, f);
        mod.setPilotSignSource(signs.source());
        if (pre) mod.appendPreamble(cfg.air.preamble_long_syms, carrierPreambleShortSamples(cfg), out);
        mod.beginFrame();
        mod.modulateSymbols(cells.data(), cells.size(), body);
        out.insert(out.end(), body.begin(), body.end());
    }

    // The next frame. `late` (when given) is the same frame with the word taken
    // from the encoder after the frame was built: the rule that must fail.
    void emit(ComplexBuf& out, ComplexBuf* late = nullptr, int preamble = -1) {
        const uint64_t Z = enc->nextSuperframe();
        const uint32_t f = enc->nextFrame();
        const uint8_t word = airWordEncode(enc->currentMode(), 0);
        if (!enc->emitFrame(Z, f, pk, cells.data())) check(false, "model: the encoder refused a frame");
        const bool pre = preamble < 0 ? begins || carrierPreambleBefore(cfg, f) : preamble != 0;
        begins = false;
        modulate(out, word, f, pre);
        if (late) modulate(*late, airWordEncode(enc->currentMode(), 0), f, pre);
    }
};

struct Pair {
    CarrierTx tx;
    Model model;
    uint32_t next_id = 0;
    ComplexBuf a, b;

    explicit Pair(const CarrierLinkConfig& c) : tx(c), model(c) {}

    void fill() {
        while (tx.queuedBytes() < tx.framePayloadBytes() + 400) {
            LinkPacket p = airtest::testPacket(next_id++);
            p.stream = static_cast<uint8_t>(p.stream % 7);
            tx.push(p.stream, p.data.data(), p.data.size());
            model.pk.push(p.stream, p.data.data(), p.data.size());
        }
    }
    // One frame from both; true when the samples, the position, and what is
    // left in the queue agree.
    bool step(ComplexBuf* late = nullptr) {
        fill();
        const uint64_t Z = model.enc->nextSuperframe();
        const uint32_t f = model.enc->nextFrame();
        const bool pre = model.begins || carrierPreambleBefore(model.cfg, f);
        bool ok = tx.superframe() == Z && tx.frameCounter() == f && tx.mode() == model.enc->currentMode() &&
                  tx.nextFrameHasPreamble() == pre && tx.framePayloadBytes() == model.enc->nextFramePayloadBytes();
        a.clear();
        const size_t added = tx.emitFrame(a);
        ok = ok && added == a.size();
        model.emit(b, late);
        return ok && same(a, b) && tx.queuedBytes() == model.pk.queuedBytes() &&
               tx.framesUntilSent() == model.enc->framesUntilSent();
    }
    // Frames that differ among the next n.
    size_t run(size_t n) {
        size_t bad = 0;
        for (size_t i = 0; i < n; ++i)
            if (!step()) ++bad;
        return bad;
    }
    // Frames that differ until the next frame is (Z, f).
    size_t runTo(uint64_t Z, uint32_t f) {
        size_t bad = 0;
        while (tx.superframe() * 64 + tx.frameCounter() < Z * 64 + f)
            if (!step()) ++bad;
        return bad;
    }
};

// ---------------------------------------------------------------------------
// restart()
// ---------------------------------------------------------------------------

void testRestart() {
    for (const airtest::Plan& pl : plans()) {
        for (uint8_t mode : {uint8_t(48), uint8_t(12)}) {
            const std::string tag = std::string(pl.name) + " mode " + std::to_string(mode);
            const CarrierLinkConfig cfg = configFor(pl.p, {48, 12}, mode);
            const uint32_t P = cfg.air.preamble_every_frames;
            const uint8_t other = mode == 48 ? 12 : 48;
            Pair p(cfg);
            size_t bad = p.run(3);
            check(bad == 0, tag + ": before any restart");

            // Refusals change nothing.
            const uint64_t Z = p.tx.superframe();
            const uint32_t f = p.tx.frameCounter();
            const size_t queued = p.tx.queuedBytes(), owed = p.tx.framesUntilSent();
            bool refused = !p.tx.restart({1, 64}) && !p.tx.restart({1, 0}, 255) && !p.tx.restart({1, 0}, -2) &&
                           !p.tx.restart({1, 0}, 256);
            if (P > 1) refused = refused && !p.tx.restart({1, 1}) && !p.tx.restart({1, P + 1}, other);
            check(refused && p.tx.superframe() == Z && p.tx.frameCounter() == f && p.tx.queuedBytes() == queued &&
                      p.tx.framesUntilSent() == owed && p.tx.mode() == mode && p.tx.stats().restarts == 0,
                  tag + ": a refused restart changes nothing");

            // Ahead, to the last slot, and back; the same mode and another one.
            const AirTxPosition at[4] = {{0, P}, {3, 64 - P}, {7, 32}, {0, 0}};
            const int asked[4] = {-1, -1, other, mode};
            uint8_t now = mode;
            size_t pending_bytes = 0;
            for (int i = 0; i < 4; ++i) {
                const size_t before = p.tx.queuedBytes();
                if (p.tx.framesUntilSent() > 0) ++pending_bytes;
                if (asked[i] >= 0) now = static_cast<uint8_t>(asked[i]);
                const bool ok = p.tx.restart(at[i], asked[i]);
                // What was pulled and not sent does not come back to the queue,
                // and nothing is owed for it.
                check(ok && p.tx.queuedBytes() == before && p.tx.framesUntilSent() == 0 &&
                          p.tx.superframe() == at[i].superframe && p.tx.frameCounter() == at[i].frame &&
                          p.tx.mode() == now && p.tx.nextFrameHasPreamble(),
                      tag + ": state after restart " + std::to_string(i));
                p.model.start(at[i].superframe, at[i].frame, now);
                check(p.run(3) == 0, tag + ": frames after restart " + std::to_string(i) +
                                         " equal a fresh encoder's started there");
            }
            check(p.tx.stats().restarts == 4 && p.tx.stats().frames == 15, tag + ": statistics across restarts");
            check(pending_bytes > 0, tag + ": some restart dropped pulled bytes");
        }
        std::printf("  restart %s done\n", pl.name);
    }
}

// ---------------------------------------------------------------------------
// markDiscontinuity()
// ---------------------------------------------------------------------------

// What every transmitter must do after a hole.
bool holeRule(bool preamble, uint32_t f, uint32_t P) { return preamble && f % P == 0; }

void testHole() {
    for (const airtest::Plan& pl : plans()) {
        const std::string tag = pl.name;
        const CarrierLinkConfig cfg = configFor(pl.p, {48, 12}, 48);
        const uint32_t P = cfg.air.preamble_every_frames;
        const uint32_t slot5 = (5 + P - 1) / P * P;   // the first preamble slot at or after 5
        {
            Pair p(cfg);
            check(p.run(5) == 0, tag + ": before the hole");
            p.tx.markDiscontinuity();
            p.tx.markDiscontinuity();   // a second report of it changes nothing
            check(p.tx.frameCounter() == slot5 && p.tx.superframe() == 0 && p.tx.stats().restarts == 0 &&
                      holeRule(p.tx.nextFrameHasPreamble(), p.tx.frameCounter(), P),
                  tag + ": hole at f = 5, the next frame has a preamble on the grid");
            if (slot5 != 5) {
                // Control: the old rule, a preamble before whatever frame is next.
                check(!holeRule(true, 5, P), tag + ": control, a preamble at f = 5 is off the grid");
                Model old(cfg);
                old.pk = p.model.pk;
                ComplexBuf x;
                for (int i = 0; i < 5; ++i) old.emit(x);
                old.mod.reset();
                old.pk = p.model.pk;
                old.emit(x, nullptr, 1);
                p.model.start(0, slot5, 48);
                p.fill();
                ComplexBuf a;
                p.tx.emitFrame(a);
                ComplexBuf b;
                p.model.emit(b);
                check(same(a, b), tag + ": the frame after the hole equals a fresh encoder's");
                check(!same(a, x), tag + ": control, the old rule gives another frame");
            }
            // With slot5 == 5 the stream runs on: the model goes on unchanged.
            else p.model.hole();
            check(p.run(2 * P + 1) == 0, tag + ": frames after the hole");
        }
        {   // A hole where a preamble is due anyway: nothing but the modulator.
            Pair p(cfg);
            check(p.run(2 * P) == 0, tag + ": before the hole on a slot");
            p.tx.markDiscontinuity();
            p.model.hole();
            check(p.tx.frameCounter() == 2 * P % 64 && p.run(3) == 0, tag + ": a hole on a slot, the stream runs on");
        }
        {   // Over the wrap of the counter, and on a start not yet sent.
            Pair p(cfg);
            check(p.tx.restart({2, 64 - P}), tag + ": restart near the wrap");
            p.model.start(2, 64 - P, 48);
            p.tx.markDiscontinuity();
            check(p.tx.superframe() == 2 && p.tx.frameCounter() == 64 - P, tag + ": a hole before the first frame");
            size_t bad = P > 1 ? p.run(1) : 0;
            if (P > 1) {
                p.tx.markDiscontinuity();
                p.model.start(3, 0, 48);
                check(p.tx.superframe() == 3 && p.tx.frameCounter() == 0, tag + ": a hole that skips over the wrap");
            }
            check(bad + p.run(3) == 0, tag + ": frames over the wrap");
        }
        std::printf("  hole %s done\n", tag.c_str());
    }
}

// ---------------------------------------------------------------------------
// setMode()
// ---------------------------------------------------------------------------

// Frames from here through two past the change at (Z, 0): the mode, the report
// of the pending change, and the samples.
void expectChange(Pair& p, const std::string& tag, uint8_t from, uint8_t to, uint64_t Z) {
    size_t bad = 0, mode_bad = 0, report_bad = 0, late_bad = 0;
    uint64_t late_at = 0;
    ComplexBuf late;
    while (p.tx.superframe() * 64 + p.tx.frameCounter() < Z * 64 + 2) {
        const uint64_t A = p.tx.superframe() * 64 + p.tx.frameCounter();
        if (p.tx.mode() != (A < Z * 64 ? from : to)) ++mode_bad;
        if (A <= Z * 64 && (p.tx.pendingMode() != to || p.tx.pendingSuperframe() != Z)) ++report_bad;
        if (!p.step(&late)) ++bad;
        if (!same(p.a, late)) { ++late_bad; late_at = A; }
    }
    check(bad == 0, tag + ": samples through the change");
    check(mode_bad == 0, tag + ": the mode changes at the reported superframe, not before");
    check(report_bad == 0, tag + ": the pending change is reported until its first frame is sent");
    check(late_bad == 1 && late_at == Z * 64 - 1,
          tag + ": control, a word read after the frame was built fails on the frame before the change");
}

void modeChanges(const airtest::Plan& pl, uint8_t A, uint8_t B, uint8_t C) {
    const std::string tag = std::string(pl.name) + " " + std::to_string(A) + " to " + std::to_string(B);
    const CarrierLinkConfig cfg = configFor(pl.p, {A, B, C}, A);
    Pair p(cfg);

    // Before the first frame it applies at once.
    check(p.tx.setMode(B) && p.tx.mode() == B && p.tx.pendingMode() == -1, tag + ": before the first frame");
    p.model.start(0, 0, B);
    check(p.run(1) == 0, tag + ": the first frame is in the new mode");
    check(p.tx.setMode(B) && p.tx.pendingMode() == -1, tag + ": the mode in force again does nothing");

    // Running: superframe 0 is laid out, so the change lands on superframe 2.
    p.model.schedule(A, 2);
    check(p.tx.setMode(A) && p.tx.pendingMode() == A && p.tx.pendingSuperframe() == 2 && p.tx.mode() == B,
          tag + ": scheduled two superframes on");
    check(p.run(5) == 0 && p.tx.setMode(A) && p.tx.pendingMode() == A && p.tx.pendingSuperframe() == 2,
          tag + ": a repeat does nothing");
    check(!p.tx.setMode(255) && p.tx.pendingMode() == A && p.tx.mode() == B, tag + ": a refused mode changes nothing");
    expectChange(p, tag + " (there)", B, A, 2);
    check(p.tx.pendingMode() == -1 && p.tx.pendingSuperframe() == 0, tag + ": nothing pending afterward");
    check(p.tx.setMode(A) && p.tx.pendingMode() == -1, tag + ": the mode in force while running schedules nothing");

    // At the first frame of a superframe, before it is sent: one superframe on.
    check(p.runTo(3, 0) == 0, tag + ": up to superframe 3");
    p.model.schedule(B, 4);
    check(p.tx.setMode(B) && p.tx.pendingSuperframe() == 4, tag + ": scheduled one superframe on");
    expectChange(p, tag + " (at a boundary)", A, B, 4);

    // Two requests while one is pending: the last one follows it.
    p.model.schedule(A, 6);
    check(p.tx.setMode(A) && p.tx.setMode(B) && p.tx.setMode(C) && p.tx.pendingMode() == A &&
              p.tx.pendingSuperframe() == 6,
          tag + ": the pending change stands");
    check(p.runTo(6, 0) == 0 && p.tx.mode() == A, tag + ": the pending change comes first");
    check(p.run(1) == 0, tag + ": its first frame");
    p.model.schedule(C, 8);
    check(p.tx.pendingMode() == C && p.tx.pendingSuperframe() == 8, tag + ": the last request is scheduled next");
    expectChange(p, tag + " (queued)", A, C, 8);

    // The mode in force asked for while another is pending: not canceled, it
    // follows. The pending mode asked for again drops what waited behind it.
    p.model.schedule(A, 10);
    check(p.tx.setMode(A) && p.tx.setMode(C) && p.tx.pendingMode() == A, tag + ": the change is not canceled");
    check(p.runTo(10, 1) == 0, tag + ": the change happens");
    p.model.schedule(C, 12);
    check(p.tx.pendingMode() == C && p.tx.pendingSuperframe() == 12, tag + ": and the old mode follows it");
    check(p.tx.setMode(B) && p.tx.setMode(C), tag + ": a request and its withdrawal");
    check(p.runTo(12, 1) == 0 && p.tx.pendingMode() == -1 && p.tx.mode() == C, tag + ": nothing waits behind it");
    // A robust mode ends with a flush of its interleaver at a change.
    check(p.tx.stats().flush_cells > 0 && p.tx.stats().flush_cells == p.model.enc->stats().flush_cells,
          tag + ": the cells given up to flushes are counted");

    // Across a restart: the latest request applies at once.
    p.model.schedule(A, 14);
    check(p.tx.setMode(A) && p.tx.setMode(B) && p.tx.restart({20, 0}), tag + ": restart with changes waiting");
    check(p.tx.mode() == B && p.tx.pendingMode() == -1, tag + ": the latest request is in force");
    p.model.start(20, 0, B);
    check(p.runTo(22, 1) == 0 && p.tx.mode() == B, tag + ": and nothing changes later");
    p.model.schedule(A, 24);
    check(p.tx.setMode(A) && p.tx.restart({30, 0}, C) && p.tx.mode() == C && p.tx.pendingMode() == -1,
          tag + ": a restart that names a mode drops the pending one");
    p.model.start(30, 0, C);
    check(p.run(66) == 0, tag + ": frames after it");
    check(p.tx.setMode(A) && p.tx.pendingMode() == A, tag + ": pending before reset");
    p.tx.reset();
    check(p.tx.mode() == A && p.tx.pendingMode() == -1 && p.tx.superframe() == 0, tag + ": reset drops it");

    std::printf("  mode %s done\n", tag.c_str());
}

// A hole while a change is pending.
void holeWithChange(const airtest::Plan& pl) {
    const std::string tag = std::string(pl.name) + " hole with a change";
    const CarrierLinkConfig cfg = configFor(pl.p, {48, 12, 32}, 48);
    const uint32_t P = cfg.air.preamble_every_frames;
    if (P == 1) return;
    const uint32_t slot5 = (5 + P - 1) / P * P;

    {   // Two superframes ahead, the hole in the first: the superframe is kept.
        Pair p(cfg);
        check(p.run(5) == 0, tag + ": start");
        check(p.tx.setMode(12) && p.tx.setMode(32) && p.tx.pendingSuperframe() == 2, tag + ": scheduled");
        p.tx.markDiscontinuity();
        check(p.tx.pendingMode() == 12 && p.tx.pendingSuperframe() == 2 && p.tx.mode() == 48, tag + ": kept");
        p.model.start(0, slot5, 48);
        check(p.run(1) == 0, tag + ": first frame after the hole");
        p.model.schedule(12, 2);
        check(p.runTo(2, 1) == 0 && p.tx.mode() == 12, tag + ": the change at its superframe");
        p.model.schedule(32, 4);
        check(p.runTo(4, 1) == 0 && p.tx.mode() == 32, tag + ": the waiting request after it");
    }
    {   // One superframe ahead after the jump.
        Pair p(cfg);
        check(p.run(5) == 0, tag + ": start");
        p.model.schedule(12, 2);
        check(p.tx.setMode(12), tag + ": scheduled");
        check(p.runTo(1, 64 - P + 1) == 0, tag + ": into superframe 1");
        p.tx.markDiscontinuity();
        // The jump reaches superframe 2: the change is due there and applies.
        check(p.tx.superframe() == 2 && p.tx.frameCounter() == 0 && p.tx.mode() == 12 && p.tx.pendingMode() == -1,
              tag + ": a jump that reaches the change");
        p.model.start(2, 0, 12);
        check(p.run(3) == 0, tag + ": frames in the new mode");
    }
    {   // A jump into the superframe before the change.
        Pair p(cfg);
        check(p.run(64 - P + 1) == 0, tag + ": start");
        p.model.schedule(12, 2);
        check(p.tx.setMode(12), tag + ": scheduled");
        p.tx.markDiscontinuity();
        check(p.tx.superframe() == 1 && p.tx.pendingSuperframe() == 2 && p.tx.mode() == 48, tag + ": kept");
        p.model.start(1, 0, 48);
        p.model.schedule(12, 2);
        check(p.runTo(2, 2) == 0 && p.tx.mode() == 12, tag + ": the change at its superframe");
    }
    {   // A jump that reaches the change with a request behind it.
        Pair p(cfg);
        check(p.run(5) == 0, tag + ": start");
        p.model.schedule(12, 2);
        check(p.tx.setMode(12) && p.tx.setMode(32), tag + ": scheduled, one waiting");
        check(p.runTo(1, 64 - P + 1) == 0, tag + ": into superframe 1");
        p.tx.markDiscontinuity();
        check(p.tx.mode() == 12 && p.tx.pendingMode() == 32 && p.tx.pendingSuperframe() == 4,
              tag + ": the waiting request is scheduled");
        p.model.start(2, 0, 12);
        check(p.run(1) == 0, tag + ": first frame");
        p.model.schedule(32, 4);
        check(p.runTo(4, 2) == 0 && p.tx.mode() == 32, tag + ": and happens");
    }
    std::printf("  mode %s done\n", tag.c_str());
}

void testModes() {
    const std::vector<airtest::Plan> p = airtest::measuredPlans();
    const airtest::Plan def{"default", OFDMParams{}};
    modeChanges(p[0], 12, 32, 48);   // FFT 64: robust and dense
    modeChanges(p[0], 48, 12, 32);   // FFT 64: two robust modes
    modeChanges(def, 48, 12, 32);    // default plan: robust and dense
    holeWithChange(p[0]);
    holeWithChange(def);
}

// ---------------------------------------------------------------------------
// The announcement of a mode change
// ---------------------------------------------------------------------------

const std::vector<uint8_t> kModes = {48, 12, 32};

// A transmitter that announces, and a listener on its samples. The listener
// demodulates with the pilot signs of the mode on the air; its decoder changes
// mode only when a link-control message says so. A change it has not heard of
// (`untold`) is given to it at the change, so that it goes on decoding.
struct Air {
    struct Frame { uint64_t Z; uint8_t mode; };
    struct Copy { uint64_t Z; uint8_t mode; };   // header superframe, announced mode

    CarrierLinkConfig cfg;
    CarrierTx tx;
    OFDMDemodulator demod;
    AirStreamDecoder dec;
    LinkDepacketizer sink;
    std::vector<std::unique_ptr<AirPilotSigns>> signs;
    std::vector<std::pair<uint64_t, uint8_t>> told;   // the listener's schedule
    std::vector<Frame> log;
    std::vector<Copy> copies;
    std::vector<uint32_t> got;
    size_t long_bytes = 0;   // nonzero: every packet of this length
    uint32_t next_id = 0;
    bool tuned = false;
    size_t untold = 0, payload_bad = 0, time_bad = 0, count_bad = 0, message_bad = 0, damaged = 0;
    size_t changes = 0, copies_at_change = 0, message_frames = 0;

    static AirStreamConfig streamConfig(const CarrierLinkConfig& c) {
        AirStreamConfig sc;
        sc.plan = c.air.plan;
        sc.mode = c.tx_mode;
        sc.interleaver_seed = c.air.interleaver_seed;
        sc.P_pre = c.air.preamble_every_frames;
        return sc;
    }

    explicit Air(const CarrierLinkConfig& c) : cfg(c), tx(c), demod(c.ofdm), dec(streamConfig(c)) {
        sink.keepServiceApart(true);
        for (uint8_t m : kModes)
            signs.push_back(std::make_unique<AirPilotSigns>(cfg.air.pilots, airWordEncode(m, 0), 0));
        told.emplace_back(0, c.tx_mode);
        tx.setAnnounce(true);
    }

    static size_t indexOf(uint8_t mode) {
        for (size_t i = 0; i < kModes.size(); ++i)
            if (kModes[i] == mode) return i;
        return 0;
    }

    void push() {
        LinkPacket p = airtest::testPacket(next_id);
        if (long_bytes) p.data.resize(long_bytes, static_cast<uint8_t>(next_id));
        ++next_id;
        tx.push(static_cast<uint8_t>(next_id % 7), p.data.data(), p.data.size());
    }

    void emit(bool fill = true) {
        if (fill)
            while (tx.queuedBytes() < tx.framePayloadBytes() + 400) push();
        const uint64_t Z = tx.superframe();
        const uint32_t f = tx.frameCounter();
        const uint8_t mode = tx.mode();
        const bool pre = tx.nextFrameHasPreamble();
        const size_t room = tx.framePayloadBytes(), queued = tx.queuedBytes();
        const size_t until = tx.framesUntilModeChange();
        const double seconds = tx.secondsUntilModeChange();
        const CarrierTxStats was = tx.stats();
        ComplexBuf out;
        tx.emitFrame(out);
        const CarrierTxStats& now = tx.stats();

        // The room a frame offers is what it takes of a queue that does not
        // run dry, but for a length field split at a container's end.
        const size_t taken = queued - tx.queuedBytes();
        const size_t containers = static_cast<size_t>(now.codewords - was.codewords);
        if (taken > room || (queued >= room + containers && taken + containers < room)) ++payload_bad;
        if (now.payload_bytes - was.payload_bytes > taken) ++message_frames;

        // The time to the change falls by what was sent.
        if (until > 1) {
            const double left = seconds - static_cast<double>(out.size()) / cfg.ofdm.sample_rate;
            if (tx.framesUntilModeChange() != until - 1 || std::fabs(tx.secondsUntilModeChange() - left) > 1e-9)
                ++time_bad;
        }

        if (!log.empty() && mode != log.back().mode) {
            ++changes;
            copies_at_change += static_cast<size_t>(now.change_copies);
            if (now.changes_unannounced - was.changes_unannounced != (now.change_copies == 0 ? 1u : 0u))
                ++count_bad;
        } else if (now.changes_unannounced != was.changes_unannounced) {
            ++count_bad;
        }
        log.push_back({Z, mode});

        size_t i = told.size();
        while (i > 1 && told[i - 1].first > Z) --i;
        if (told[i - 1].second != mode) {
            ++untold;
            listenerSet(Z, mode);
        }
        listen(out, Z, f, mode, pre);
    }

    void listenerSet(uint64_t Z, uint8_t mode) {
        while (told.size() > 1 && told.back().first >= Z) told.pop_back();
        told.emplace_back(Z, mode);
        if (!dec.setMode(Z, mode)) ++message_bad;
    }

    void listen(const ComplexBuf& out, uint64_t Z, uint32_t f, uint8_t mode, bool pre) {
        const AirPilotPlan& plan = *cfg.air.pilots;
        const size_t Ls = cfg.ofdm.symbolLength(), S = plan.symbols;
        const size_t K = cfg.air.preamble_long_syms;
        AirPilotSigns& s = *signs[indexOf(mode)];
        s.setFrame(f);
        demod.setPilotSignSource(s.source());
        if (pre) {
            const ComplexBuf longs(out.begin() + static_cast<std::ptrdiff_t>(3 * Ls),
                                   out.begin() + static_cast<std::ptrdiff_t>((3 + K) * Ls));
            if (!demod.processPreamble(longs, tuned ? PreambleUse::Refresh : PreambleUse::Acquire, K)) ++message_bad;
            tuned = true;
        }
        demod.beginFrame();
        ComplexBuf one(Ls), eq, cells;
        for (size_t sym = 0; sym < S; ++sym) {
            const size_t off = (pre ? (3 + K) * Ls : 0) + sym * Ls;
            one.assign(out.begin() + static_cast<std::ptrdiff_t>(off), out.begin() + static_cast<std::ptrdiff_t>(off + Ls));
            demod.demodulate(one, eq);
            cells.insert(cells.end(), eq.begin(), eq.end());
        }
        const std::vector<float> var(cells.size(), 1e-3f);
        dec.feedFrame(Z, f, cells.data(), var.data(), sink);

        LinkPacket p;
        while (sink.popService(p)) {
            AirLinkControl msg;
            if (airLinkControlParse(p.data.data(), p.data.size(), msg) != AirControlStatus::Ok || !msg.pending ||
                msg.wraps != 1 || msg.counter != 0) { ++message_bad; continue; }
            int m = -1;
            for (uint8_t c : kModes)
                if (airWordEncode(c, 0) == msg.word) m = c;
            if (m < 0) { ++message_bad; continue; }
            copies.push_back({p.superframe, static_cast<uint8_t>(m)});
            const uint64_t target = airLinkControlTarget(p.superframe, msg);
            if (target < told.back().first) ++message_bad;
            else listenerSet(target, static_cast<uint8_t>(m));
        }
        while (sink.pop(p)) {
            const uint32_t id = airtest::testPacketId(p);
            if (!long_bytes && p.data != airtest::testPacket(id).data) ++damaged;
            got.push_back(id);
        }
    }

    // Copies that do not name the superframe the transmitter changes in: every
    // frame from the copy's superframe up to the target is in another mode than
    // the announced one, and the first frame at or after the target is in it.
    size_t wrongCopies() const {
        size_t bad = 0;
        for (const Copy& c : copies) {
            size_t i = 0;
            while (i < log.size() && log[i].Z < c.Z) ++i;
            bool ok = true;
            for (; i < log.size() && log[i].Z < c.Z + 1; ++i) ok = ok && log[i].mode != c.mode;
            if (i < log.size()) ok = ok && log[i].mode == c.mode;
            if (!ok) ++bad;
        }
        return bad;
    }

    void settle() {
        while (tx.pendingMode() >= 0) emit();
        while (tx.queuedBytes() > 0 || tx.framesUntilSent() > 0) emit(false);
    }

    void checkCommon(const std::string& tag) {
        check(wrongCopies() == 0, tag + ": every copy names the superframe of the change");
        check(message_bad == 0, tag + ": every message reads, and the decoder takes it");
        check(payload_bad == 0, tag + ": framePayloadBytes is what the frame takes");
        check(time_bad == 0, tag + ": the time to the change");
        check(count_bad == 0, tag + ": changes with no copy are counted");
        check(damaged == 0, tag + ": no packet damaged");
    }

    void checkNothingLost(const std::string& tag) {
        bool all = got.size() == next_id;
        for (size_t i = 0; all && i < got.size(); ++i) all = got[i] == i;
        check(untold == 0, tag + ": the listener heard of every change in time");
        check(all && dec.stats().failed == 0 && dec.stats().lost == 0, tag + ": no packet lost");
        check(copies.size() == copies_at_change, tag + ": the copies counted are the copies received");
        check(tx.stats().changes_unannounced == 0, tag + ": no change went out without a copy");
    }
};

// Changes without holes: asked in mid-superframe, at its first frame, at its
// last, and with requests waiting. 48 to 32, 32 to 48, and 48 to 12 are among
// them.
void announceClean(const airtest::Plan& pl) {
    const std::string tag = std::string(pl.name) + " announced";
    Air a(configFor(pl.p, kModes, 48));
    auto to = [&](uint64_t Z, uint32_t f) {
        while (a.tx.superframe() * 64 + a.tx.frameCounter() < Z * 64 + f) a.emit();
    };
    to(0, 5);
    check(a.tx.framesUntilModeChange() == 0 && a.tx.secondsUntilModeChange() == 0.0, tag + ": nothing pending");
    check(a.tx.setMode(32) && a.tx.framesUntilModeChange() == 2 * 64 - 5, tag + ": frames to the change");
    to(3, 0);
    check(a.tx.setMode(48) && a.tx.pendingSuperframe() == 4, tag + ": one superframe ahead");
    check(a.tx.framePayloadBytes() > 0, tag + ": room beside the message");
    to(4, 63);
    check(a.tx.setMode(12), tag + ": asked at the last frame");
    to(6, 9);
    check(a.tx.setMode(48) && a.tx.setMode(32) && a.tx.setMode(48), tag + ": three requests");
    to(8, 3);
    check(a.tx.setMode(32) && a.tx.setMode(12), tag + ": requests waiting");
    a.settle();
    a.checkCommon(tag);
    a.checkNothingLost(tag);
    check(a.changes >= 5 && a.copies.size() >= 7 * a.changes, tag + ": copies every eighth frame");
    std::printf("  announce %s: %zu changes, %zu copies, %zu packets of %u\n", pl.name, a.changes,
                a.copies.size(), a.got.size(), a.next_id);
}

// Long packets hold a copy up; one that is still waiting at the change must not
// leave after it.
void announceHeldUp(const airtest::Plan& pl) {
    const std::string tag = std::string(pl.name) + " long packets";
    Air a(configFor(pl.p, kModes, 48));
    a.long_bytes = kLinkMaxPacketBytes;
    const uint8_t next[3] = {12, 32, 48};
    for (int i = 0; i < 12; ++i) {
        for (int n = 0; n < 7; ++n) a.emit();
        check(a.tx.setMode(next[i % 3]), tag + ": request");
        while (a.tx.pendingMode() >= 0) a.emit();
    }
    a.settle();
    a.checkCommon(tag);
    check(a.changes == 12, tag + ": every change happened");
    check(a.copies.size() == a.copies_at_change, tag + ": the copies counted are the copies received");
    std::printf("  announce %s long packets: %zu changes, %zu copies, %zu untold\n", pl.name, a.changes,
                a.copies.size(), a.untold);
}

// Random requests, holes, and restarts ahead.
void announceRandom(const airtest::Plan& pl, uint32_t seed) {
    const std::string tag = std::string(pl.name) + " random, seed " + std::to_string(seed);
    Air a(configFor(pl.p, kModes, 48));
    const uint32_t P = a.cfg.air.preamble_every_frames;
    std::mt19937 rng(seed);
    size_t holes = 0, restarts = 0;
    for (int i = 0; i < 1500; ++i) {
        const uint32_t r = rng() % 200;
        if (r < 6) {
            check(a.tx.setMode(kModes[rng() % 3]), tag + ": request");
        } else if (r < 9) {
            a.tx.markDiscontinuity();
            ++holes;
        } else if (r < 11) {
            // A preamble slot ahead: near, or up to two superframes on.
            uint64_t A = a.tx.superframe() * 64 + a.tx.frameCounter();
            A = (A + P - 1) / P * P + P * (rng() % 3 == 0 ? rng() % (128 / P) : rng() % 2);
            const int mode = rng() % 2 ? -1 : kModes[rng() % 3];
            check(a.tx.restart({A / 64, static_cast<uint32_t>(A % 64)}, mode), tag + ": restart");
            ++restarts;
        }
        a.emit();
    }
    a.settle();
    a.checkCommon(tag);
    std::printf("  announce %s: %zu changes, %zu copies, %zu holes, %zu restarts, %zu untold\n", tag.c_str(),
                a.changes, a.copies.size(), holes, restarts, a.untold);
}

// A change taken back before a copy of its announcement has left: the signal is
// that of a transmitter nobody asked, bit for bit. Later it stands, and the
// request for the old mode waits behind it.
void withdrawn(const airtest::Plan& pl) {
    const std::vector<uint8_t> modes{12, 32, 48, 60, 61, 52};
    // Dense, robust, and repeated modes, one layer and two, and the same strong layer twice.
    const std::vector<std::pair<uint8_t, uint8_t>> pairs{{12, 32}, {32, 48}, {48, 12}, {12, 60}, {60, 48}, {60, 61}, {61, 52}, {52, 32}};
    size_t back = 0, stood = 0, replaced = 0;
    for (const auto& [A, B] : pairs) {
        for (const auto& [ask, wait] : {std::pair<int, int>{70, 0}, {81, 40}, {125, 2}, {125, 4}, {100, 60}, {127, 70}}) {
            const std::string tag = std::string(pl.name) + " " + std::to_string(A) + " to " + std::to_string(B) + " at " +
                                    std::to_string(ask) + ", back after " + std::to_string(wait);
            const CarrierLinkConfig cfg = configFor(pl.p, modes, A);
            CarrierTx tx(cfg), quiet(cfg);
            tx.setAnnounce(true);
            quiet.setAnnounce(true);
            uint32_t id = 0;
            ComplexBuf a, b;
            bool same_so_far = true, withdrew = false, saw_b = false;
            for (int i = 0; i < 64 * 5; ++i) {
                while (tx.queuedBytes() < tx.framePayloadBytes() + 400 && quiet.queuedBytes() < 60000) {
                    const LinkPacket p = airtest::testPacket(id++);
                    tx.push(p.stream % 7, p.data.data(), p.data.size());
                    quiet.push(p.stream % 7, p.data.data(), p.data.size());
                }
                if (i == ask) check(tx.setMode(B) && tx.pendingMode() == B && tx.canWithdraw(), tag + ": scheduled");
                if (i == ask + wait) {
                    withdrew = tx.canWithdraw();
                    check(tx.setMode(A), tag + ": taken back");
                    if (withdrew) check(tx.pendingMode() == -1 && tx.queuedMode() == -1, tag + ": nothing is pending");
                    else check(tx.pendingMode() == (tx.mode() == B ? A : B) && tx.queuedMode() == (tx.mode() == B ? -1 : int(A)),
                               tag + ": it waits behind the change");
                }
                saw_b = saw_b || tx.mode() == B;
                a.clear();
                b.clear();
                tx.emitFrame(a);
                quiet.emitFrame(b);
                if (i < ask || (i >= ask + wait && withdrew)) same_so_far = same_so_far && same(a, b);
            }
            if (withdrew) {
                ++back;
                check(same_so_far && !saw_b && tx.stats().changes_unannounced == 0 && tx.stats().change_copies == 0,
                      tag + ": the signal is that of a transmitter nobody asked");
            } else {
                ++stood;
                check(saw_b && tx.mode() == A && tx.stats().change_copies > 0, tag + ": a change listeners were told of is made");
            }
        }
        // Another mode in its place: it is announced, and the first never goes on the air.
        const uint8_t C = A != 12 && B != 12 ? 12 : A != 32 && B != 32 ? 32 : 48;
        CarrierTx tx(configFor(pl.p, modes, A));
        tx.setAnnounce(true);
        ComplexBuf out;
        bool saw_b = false;
        for (int i = 0; i < 64 * 4; ++i) {
            if (i == 70) check(tx.setMode(B) && tx.setMode(C) && tx.pendingMode() == C && tx.queuedMode() == -1, "one in place of another");
            saw_b = saw_b || tx.mode() == B;
            out.clear();
            tx.emitFrame(out);
        }
        check(!saw_b && tx.mode() == C && tx.stats().change_copies > 0 && tx.stats().changes_unannounced == 0,
              std::string(pl.name) + ": " + std::to_string(C) + " takes the place of " + std::to_string(B));
        ++replaced;
    }
    check(back > 0 && stood > 0, std::string(pl.name) + ": both cases came up");
    std::printf("  withdrawn %s: %zu taken back, %zu too late, %zu replaced\n", pl.name, back, stood, replaced);
}

// restart() and a hole around an announcement.
void announceRestart(const airtest::Plan& pl) {
    const std::string tag = std::string(pl.name) + " restart while announced";
    const CarrierLinkConfig cfg = configFor(pl.p, kModes, 48);
    const uint32_t P = cfg.air.preamble_every_frames;
    const uint32_t slot = (16 + P - 1) / P * P;
    // Superframe 1 announces 12; `copied` frames of it have gone out.
    auto make = [&](uint32_t copied) {
        auto a = std::make_unique<Air>(cfg);
        while (a->tx.frameCounter() != 5) a->emit();
        check(a->tx.setMode(12) && a->tx.pendingSuperframe() == 2, tag + ": scheduled");
        while (a->tx.superframe() * 64 + a->tx.frameCounter() < 64 + copied) a->emit();
        return a;
    };
    auto done = [&](Air& a, const std::string& what) {
        a.settle();
        a.checkCommon(tag + ", " + what);
    };
    {   // No copy yet: as without announcing.
        auto a = make(0);
        check(a->tx.restart({1, slot}, 32) && a->tx.mode() == 32 && a->tx.pendingMode() == -1,
              tag + ": before the first copy the request applies at once");
        done(*a, "no copy");
        check(a->copies.empty() && a->tx.stats().changes_unannounced == 1, tag + ": counted as unannounced");
    }
    {   // Later in the announcing superframe: the superframe is kept.
        auto a = make(9);
        check(a->tx.restart({1, slot}) && a->tx.mode() == 48 && a->tx.pendingMode() == 12 &&
                  a->tx.pendingSuperframe() == 2,
              tag + ": kept");
        done(*a, "kept");
        check(a->untold == 0 && a->tx.stats().changes_unannounced == 0, tag + ": kept, and heard");
    }
    {   // Kept, and another mode asked for follows.
        auto a = make(9);
        check(a->tx.restart({1, slot}, 32) && a->tx.mode() == 48 && a->tx.pendingMode() == 12, tag + ": not overruled");
        while (a->tx.pendingMode() == 12) a->emit();
        check(a->tx.mode() == 12 && a->tx.pendingMode() == 32 && a->tx.pendingSuperframe() == 4,
              tag + ": the named mode follows");
        done(*a, "kept, another mode");
        check(a->untold == 0 && a->changes == 2, tag + ": both changes heard");
    }
    // Anywhere else: in force from the start on. The target, past it, far
    // ahead, back to the start, and back within the announcing superframe.
    for (AirTxPosition at : {AirTxPosition{2, 0}, AirTxPosition{2, slot}, AirTxPosition{9, 0}, AirTxPosition{0, 0},
                             AirTxPosition{1, 0}}) {
        auto a = make(17);
        check(a->tx.restart(at) && a->tx.mode() == 12 && a->tx.pendingMode() == -1,
              tag + ": in force at once, superframe " + std::to_string(at.superframe));
        check(a->tx.restart(at) && a->tx.mode() == 12, tag + ": also after a second restart");
        if (at.superframe >= 2) done(*a, "at once");
    }
    {   // In force at once, and the mode asked for is announced after it.
        auto a = make(17);
        check(a->tx.restart({3, 0}, 48) && a->tx.mode() == 12 && a->tx.pendingMode() == 48 &&
                  a->tx.pendingSuperframe() == 4,
              tag + ": the old mode, asked again, is announced");
        done(*a, "at once, then back");
        check(a->tx.mode() == 48 && a->tx.stats().changes_unannounced == 0, tag + ": announced");
    }
    // The same from the last preamble slot of a superframe, where no frame is
    // left that carries a copy: the change waits for a superframe of its own.
    for (const bool later : {false, true}) {
        auto a = make(17);
        const uint32_t last = 64 - P;
        check(a->tx.restart({3, last}, later ? -1 : 48) && (!later || a->tx.setMode(48)) && a->tx.mode() == 12 &&
                  a->tx.pendingMode() == 48 && a->tx.pendingSuperframe() == 5,
              tag + ": from frame " + std::to_string(last) + ", the change waits");
        done(*a, "at once near the end, then back");
        check(a->tx.mode() == 48 && a->tx.stats().changes_unannounced == 0 && a->tx.stats().change_copies == 8,
              tag + ": announced in the whole superframe before it");
    }
    {   // A hole inside the announcing superframe.
        auto a = make(9);
        a->tx.markDiscontinuity();
        check(a->tx.pendingMode() == 12 && a->tx.pendingSuperframe() == 2, tag + ": a hole keeps it");
        done(*a, "hole");
        check(a->untold == 0, tag + ": hole, heard");
    }
    if (P > 1) {   // A hole that reaches the change: a request after it waits.
        auto a = make(64 - P + 1);
        a->tx.markDiscontinuity();
        check(a->tx.superframe() == 2 && a->tx.mode() == 12, tag + ": the hole reaches the change");
        check(a->tx.setMode(32) && a->tx.mode() == 12 && a->tx.pendingMode() == 32,
              tag + ": a request right after it is scheduled");
        done(*a, "hole to the change");
    }
    {   // reset() keeps the setting; announcing turned off sends no copy.
        auto a = make(9);
        a->tx.reset();
        check(a->tx.announce() && a->tx.stats().change_copies == 0, tag + ": the setting survives reset");
        CarrierTx off(cfg);
        check(!off.announce(), tag + ": off after construction");
    }
    std::printf("  announce %s done\n", tag.c_str());
}

// Without a change, announcing adds nothing to the air.
void announceIdle(const airtest::Plan& pl) {
    const CarrierLinkConfig cfg = configFor(pl.p, kModes, 48);
    CarrierTx on(cfg), off(cfg);
    on.setAnnounce(true);
    ComplexBuf a, b;
    size_t bad = 0;
    for (uint32_t i = 0; i < 70; ++i) {
        const LinkPacket p = airtest::testPacket(i);
        on.push(0, p.data.data(), p.data.size());
        off.push(0, p.data.data(), p.data.size());
        a.clear();
        b.clear();
        on.emitFrame(a);
        off.emitFrame(b);
        if (!same(a, b)) ++bad;
    }
    check(bad == 0, std::string(pl.name) + ": no change, no message");
}

void testAnnounce() {
    for (const airtest::Plan& pl : airtest::measuredPlans()) {
        announceIdle(pl);
        announceClean(pl);
        announceHeldUp(pl);
        for (uint32_t seed : {1u, 2u, 3u}) announceRandom(pl, seed);
    }
    announceRestart(airtest::measuredPlans()[0]);
    announceRestart({"default", OFDMParams{}});
}

// ---------------------------------------------------------------------------
// The peak reducer
// ---------------------------------------------------------------------------

void testReducer() {
    OFDMParams o;
    o.papr_reserve_fraction = 0.05f;
    const CarrierLinkConfig cfg = configFor(o, {48, 12}, 12);
    CarrierTx plain(cfg), reduced(cfg);
    const SubcarrierAllocation& al = reduced.allocation();
    check(!al.reserved_indices.empty(), "reducer: the allocation reserves tones");
    const CarrierIndexSpan span = occupiedIndexSpan(o);
    const int half = static_cast<int>(o.fft_size / 2);
    PAPRConfig pc;
    pc.enabled = true;
    pc.target_papr_db = 6.f;
    PAPRReducer reducer(o.fft_size, static_cast<size_t>(span.low_index + half),
                        static_cast<size_t>(span.high_index + 1 + half), al.data_indices, al.pilot_indices, pc);
    reducer.useReservedTones(al.reserved_indices);
    reduced.setPAPRReducer(&reducer);

    const size_t N = o.fft_size, cp = o.cpLength(), Ls = o.symbolLength();
    const size_t S = cfg.air.pilots->symbols;
    const size_t pre_len = carrierPreambleSamples(cfg);
    FFTEngine fft(N);
    ComplexBuf a, b, in(N), A(N), B(N);
    size_t length_bad = 0, pre_bad = 0, kept_bad = 0, moved = 0, preambles = 0;
    for (size_t i = 0; i < 2 * cfg.air.preamble_every_frames + 1; ++i) {
        const LinkPacket p = airtest::testPacket(static_cast<uint32_t>(i & 6));
        plain.push(p.stream % 7, p.data.data(), p.data.size());
        reduced.push(p.stream % 7, p.data.data(), p.data.size());
        const bool pre = plain.nextFrameHasPreamble();
        a.clear();
        b.clear();
        plain.emitFrame(a);
        reduced.emitFrame(b);
        if (a.size() != b.size() || a.size() != S * Ls + (pre ? pre_len : 0)) { ++length_bad; continue; }
        const size_t pos = pre ? pre_len : 0;
        if (pre) {
            ++preambles;
            if (std::memcmp(a.data(), b.data(), pre_len * sizeof(ComplexSample)) != 0) ++pre_bad;
        }
        for (size_t s = 0; s < S; ++s) {
            std::copy_n(a.begin() + static_cast<std::ptrdiff_t>(pos + s * Ls + cp), N, in.begin());
            fft.forward(in, A);
            std::copy_n(b.begin() + static_cast<std::ptrdiff_t>(pos + s * Ls + cp), N, in.begin());
            fft.forward(in, B);
            const float tol = 1e-3f * std::abs(A[al.pilot_indices[0]]);
            for (size_t k : al.pilot_indices)
                if (std::abs(A[k] - B[k]) > tol) ++kept_bad;
            for (size_t k : al.data_indices)
                if (std::abs(A[k] - B[k]) > tol) ++kept_bad;
            for (size_t k : al.reserved_indices)
                if (std::abs(A[k] - B[k]) > tol) ++moved;
        }
    }
    check(length_bad == 0, "reducer: the sample count is unchanged");
    const size_t want_pre = static_cast<size_t>(carrierPreamblesIn(cfg, 0, 2 * cfg.air.preamble_every_frames + 1)) +
                            (carrierPreambleBefore(cfg, 0) ? 0 : 1);
    check(preambles == want_pre && pre_bad == 0, "reducer: the preamble is untouched");
    check(kept_bad == 0, "reducer: pilot and data bins are unchanged");
    check(moved > 0, "reducer: it works on the reserved tones");
    std::printf("  reducer done: %zu reserved bins changed\n", moved);
}

}  // namespace

int main(int argc, char** argv) {
    const std::string part = argc > 1 ? argv[1] : "";
    // With the preambles sent by default and at the full cadence. The long parts
    // on the announcement of a change run with the default alone.
    for (AirPreambles how : {kCarrierPreamblesDefault, AirPreambles::Cadence}) {
        if (how != kCarrierPreamblesDefault && (part == "announce" || part == "withdrawn")) break;
        g_preambles = how;
        try {
            if (part == "restart") testRestart();
            else if (part == "hole") testHole();
            else if (part == "mode") testModes();
            else if (part == "announce") testAnnounce();
            else if (part == "withdrawn") {
                const std::vector<airtest::Plan> v = plans();
                withdrawn(v[0]);
                withdrawn(v[1]);
            } else if (part == "papr") testReducer();
            else { std::printf("usage: carrier_air_restart_test <restart | hole | mode | announce | withdrawn | papr>\n"); return 2; }
        } catch (const std::exception& e) {
            check(false, std::string("unexpected exception: ") + e.what());
        }
    }
    if (g_failures) { std::printf("carrier_air_restart_test %s: %d FAILURES\n", part.c_str(), g_failures); return 1; }
    std::printf("carrier_air_restart_test %s: all checks passed\n", part.c_str());
    return 0;
}
