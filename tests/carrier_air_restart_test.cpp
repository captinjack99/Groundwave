/**
 * @file carrier_air_restart_test.cpp
 * @brief CarrierTx on the stream air interface where the stream does not simply
 *        run on: restart(), a hole in the sample stream, mode changes, and the
 *        peak reducer on the frames.
 *
 * A model transmitter is made of the same public parts (stream encoder,
 * modulator, pilot signs) and is driven by the test, which says where it starts
 * and when a change is asked of its encoder. CarrierTx must give the same
 * samples, so every word, counter, cell, and preamble is compared at once.
 *
 * Usage: carrier_air_restart_test <restart | hole | mode | papr>
 */
#include "air_test_signal.hpp"
#include "carrier_link.hpp"
#include "papr_reducer.hpp"

#include <cstdio>
#include <cstring>
#include <memory>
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

CarrierLinkConfig configFor(const OFDMParams& o, std::vector<uint8_t> declared, uint8_t mode) {
    CarrierModes m;
    m.declared = std::move(declared);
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
        mod.reset();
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
        const bool pre = preamble < 0 ? f % cfg.air.preamble_every_frames == 0 : preamble != 0;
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
        const bool pre = f % model.cfg.air.preamble_every_frames == 0;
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
    // With the header frames there is nothing to start again.
    CarrierTx old(makeCarrierLinkConfig(airtest::measuredPlans()[0].p, static_cast<uint8_t>(8)));
    check(!old.restart({0, 0}) && old.stats().restarts == 0, "header frames: restart is refused");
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
            else p.model.mod.reset();
            check(p.run(2 * P + 1) == 0, tag + ": frames after the hole");
        }
        {   // A hole where a preamble is due anyway: nothing but the modulator.
            Pair p(cfg);
            check(p.run(2 * P) == 0, tag + ": before the hole on a slot");
            p.tx.markDiscontinuity();
            p.model.mod.reset();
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
    check(p.tx.pendingMode() == -1 && p.tx.pendingSuperframe() == 0, tag + ": nothing pending afterwards");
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

    // The mode in force asked for while another is pending: not cancelled, it
    // follows. The pending mode asked for again drops what waited behind it.
    p.model.schedule(A, 10);
    check(p.tx.setMode(A) && p.tx.setMode(C) && p.tx.pendingMode() == A, tag + ": the change is not cancelled");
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
    check(preambles == 3 && pre_bad == 0, "reducer: the preamble is untouched");
    check(kept_bad == 0, "reducer: pilot and data bins are unchanged");
    check(moved > 0, "reducer: it works on the reserved tones");
    std::printf("  reducer done: %zu reserved bins changed\n", moved);
}

}  // namespace

int main(int argc, char** argv) {
    const std::string part = argc > 1 ? argv[1] : "";
    try {
        if (part == "restart") testRestart();
        else if (part == "hole") testHole();
        else if (part == "mode") testModes();
        else if (part == "papr") testReducer();
        else { std::printf("usage: carrier_air_restart_test <restart | hole | mode | papr>\n"); return 2; }
    } catch (const std::exception& e) {
        check(false, std::string("unexpected exception: ") + e.what());
    }
    if (g_failures) { std::printf("carrier_air_restart_test %s: %d FAILURES\n", part.c_str(), g_failures); return 1; }
    std::printf("carrier_air_restart_test %s: all checks passed\n", part.c_str());
    return 0;
}
