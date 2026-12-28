/**
 * @file carrier_air_loop_test.cpp
 * @brief What CarrierTx sends on the stream air interface, received with known
 *        timing only: the word and the frame counter read from the pilots, and
 *        every packet back through OFDMDemodulator and AirStreamDecoder, tuned
 *        in at frame 0 and at a later slot.
 *
 * Usage: carrier_air_loop_test <plan 0 .. 4>
 */
#include "air_test_signal.hpp"
#include "carrier_link.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;
void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

LinkPacket packet(uint32_t id) {
    LinkPacket p = airtest::testPacket(id);
    p.stream = static_cast<uint8_t>(id % 7);   // stream 7 is not the caller's
    return p;
}

// Frames during which the packet queue is kept full: past the counter's wrap.
constexpr size_t kFilled = 80;

// A receiver that knows where every sample belongs. It tunes in at frame
// `first` (a preamble slot). `direct` is fed the reference encoder's cells from
// the same frame on: what comes out of it is what this receiver must give.
struct Receiver {
    size_t first;
    OFDMDemodulator demod;
    AirStreamDecoder air, direct;
    LinkDepacketizer sink, direct_sink;
    std::vector<uint32_t> got, want;
    bool tuned = false;
    Receiver(size_t at, const OFDMParams& o, const AirStreamConfig& sc, const AirPilotSigns& signs)
        : first(at), demod(o), air(sc), direct(sc) { demod.setPilotSignSource(signs.source()); }
};

void collect(LinkDepacketizer& from, std::vector<uint32_t>& to, size_t& damaged) {
    LinkPacket p;
    while (from.pop(p)) {
        const uint32_t id = airtest::testPacketId(p);
        const LinkPacket ref = packet(id);
        if (p.data != ref.data || p.stream != ref.stream) ++damaged;
        to.push_back(id);
    }
}

void run(const airtest::Plan& pl, uint8_t mode, AirPreambles how) {
    const std::string tag = std::string(pl.name) + " mode " + std::to_string(mode) + (how == AirPreambles::Cadence ? " cadence" : "");
    CarrierModes modes;
    modes.declared = {48, 12};
    modes.preambles = how;
    CarrierLinkConfig cfg = makeCarrierLinkConfig(pl.p, modes);
    cfg.tx_mode = mode;
    CarrierTx tx(cfg);

    const AirPilotPlan& plan = *cfg.air.pilots;
    const size_t Ls = pl.p.symbolLength(), S = plan.symbols, D = plan.data_cells;
    const size_t K = cfg.air.preamble_long_syms;
    const uint32_t P_pre = cfg.air.preamble_every_frames;
    const uint8_t word = airWordEncode(mode, 0);

    AirStreamConfig sc;
    sc.plan = cfg.air.plan;
    sc.mode = mode;
    sc.P_pre = P_pre;
    AirStreamEncoder ref(sc);
    if (!ref.ok() || !ref.start(0, 0)) { check(false, tag + ": reference encoder"); return; }
    LinkPacketizer ref_pk;
    AirPilotSigns signs(cfg.air.pilots, word, 0);

    // The later slot: the first preamble at or after frame 21.
    size_t later = 21;
    while (!carrierPreambleBefore(cfg, later)) ++later;
    std::vector<std::unique_ptr<Receiver>> rx;
    for (size_t at : {size_t(0), later}) rx.push_back(std::make_unique<Receiver>(at, pl.p, sc, signs));

    const AirSlipGrid grid = airSlipGrid(plan);
    const double preamble_factor = static_cast<double>(S + 3 + K) / static_cast<double>(S);
    std::vector<std::vector<PilotValues>> pilots;   // the last four frames
    ComplexBuf out, one(Ls), eq, got_cells, ref_cells(static_cast<size_t>(ref.frame().cells_per_frame));
    const std::vector<float> var(S * D, 1e-3f);
    uint32_t next_id = 0;
    size_t damaged = 0, words = 0, words_bad = 0, counters = 0, counters_bad = 0, frames = 0;

    for (size_t i = 0; i < 2000; ++i) {
        const uint32_t f = static_cast<uint32_t>(i % 64);
        const uint64_t Z = i / 64;
        if (i < kFilled)
            while (tx.queuedBytes() < tx.framePayloadBytes() + 400) {
                const LinkPacket p = packet(next_id++);
                tx.push(p.stream, p.data.data(), p.data.size());
                ref_pk.push(p.stream, p.data.data(), p.data.size());
            }
        else if (tx.queuedBytes() == 0 && tx.framesUntilSent() == 0) break;
        const bool pre = i == 0 || carrierPreambleBefore(cfg, f);
        out.clear();
        tx.emitFrame(out);
        if (!ref.emitFrame(Z, f, ref_pk, ref_cells.data()) ||
            out.size() != S * Ls + (pre ? (3 + K) * Ls : 0)) { check(false, tag + ": frame " + std::to_string(i)); return; }
        ++frames;
        const size_t start = pre ? (3 + K) * Ls : 0;
        signs.setFrame(f);
        std::vector<PilotValues> q;

        for (size_t r = 0; r < rx.size(); ++r) {
            Receiver& v = *rx[r];
            if (i < v.first) continue;
            if (pre) {
                const ComplexBuf longs(out.begin() + static_cast<std::ptrdiff_t>(3 * Ls),
                                       out.begin() + static_cast<std::ptrdiff_t>((3 + K) * Ls));
                if (!v.demod.processPreamble(longs, v.tuned ? PreambleUse::Refresh : PreambleUse::Acquire, K))
                    check(false, tag + ": preamble taken");
                v.tuned = true;
            }
            v.demod.beginFrame();
            got_cells.clear();
            for (size_t s = 0; s < S; ++s) {
                const size_t off = start + s * Ls;
                one.assign(out.begin() + static_cast<std::ptrdiff_t>(off), out.begin() + static_cast<std::ptrdiff_t>(off + Ls));
                v.demod.demodulate(one, eq);
                got_cells.insert(got_cells.end(), eq.begin(), eq.end());
                if (r == 0) q.push_back(airPilotValues(v.demod.lastPilotValues()));
            }
            if (got_cells.size() != S * D) { check(false, tag + ": cells a frame"); return; }
            v.air.feedFrame(Z, f, got_cells.data(), var.data(), v.sink);
            v.direct.feedFrame(Z, f, ref_cells.data(), var.data(), v.direct_sink);
            collect(v.sink, v.got, damaged);
            collect(v.direct_sink, v.want, damaged);
        }

        // The word of this frame, from its pilots alone.
        PilotValues x((S - 1) * plan.groups);
        for (size_t s = 1; s < S; ++s) airWordAccumulate(plan, static_cast<uint32_t>(s), q[s], q[s - 1], x);
        const AirWordDecision w = decodeWord(x);
        ++words;
        if (w.message != word || !w.passes) ++words_bad;

        // The counter, from three boundaries; a boundary with a preamble in it
        // is that much longer.
        pilots.push_back(std::move(q));
        if (pilots.size() > 4) pilots.erase(pilots.begin());
        if (pilots.size() == 4) {
            std::vector<PilotValues> e;
            std::vector<double> factor;
            for (size_t b = 0; b < 3; ++b) {
                e.push_back(airBoundaryProduct(pilots[b], pilots[b + 1], 0, S));
                factor.push_back(carrierPreambleBefore(cfg, (i - 2 + b) % 64) ? preamble_factor : 1.0);
            }
            const AirCounterDecision d = decideCounter(plan, e, grid.dmax, grid.step, -1, nullptr, &factor);
            ++counters;
            if (d.best != static_cast<int>((i - 3) % 64) || std::fabs(d.slip) > grid.step) ++counters_bad;
        }
    }

    check(tx.queuedBytes() == 0 && tx.framesUntilSent() == 0, tag + ": the transmitter finished");
    check(words_bad == 0, tag + ": the word of every frame");
    check(counters > 64 && counters_bad == 0, tag + ": the counter at every boundary");
    check(damaged == 0, tag + ": no packet damaged");
    for (const auto& vp : rx) {
        const Receiver& v = *vp;
        const std::string t = tag + ", tuned in at frame " + std::to_string(v.first);
        bool in_order = !v.got.empty();
        for (size_t n = 1; n < v.got.size(); ++n) in_order = in_order && v.got[n] == v.got[n - 1] + 1;
        check(in_order, t + ": packets once and in order");
        check(!v.got.empty() && v.got.back() + 1 == next_id, t + ": through the last packet sent");
        check(v.got == v.want, t + ": the same packets as from the encoder's cells");
        if (v.first == 0) check(!v.got.empty() && v.got.front() == 0, t + ": from the first packet");
        else check(!v.got.empty() && v.got.front() > 0, t + ": from a later packet");
        check(v.air.stats().failed == 0 && v.air.stats().decoded == v.direct.stats().decoded &&
                  v.air.stats().decoded > 0,
              t + ": every whole codeword decoded");
        std::printf("  %s: packets %u .. %u of %u, %llu codewords decoded, %llu failed\n", t.c_str(),
                    v.got.empty() ? 0u : v.got.front(), v.got.empty() ? 0u : v.got.back(), next_id,
                    static_cast<unsigned long long>(v.air.stats().decoded),
                    static_cast<unsigned long long>(v.air.stats().failed));
    }
    std::printf("  %s: %zu frames, %zu words, %zu counter decisions, P_pre %u, K %zu, S %zu\n",
                tag.c_str(), frames, words, counters, P_pre, K, S);
}

}  // namespace

int main(int argc, char** argv) {
    std::vector<airtest::Plan> plans = airtest::measuredPlans();   // SSB: two runs of 38
    OFDMParams fft1k = airtest::ofdmOf(1024, 48000, CyclicPrefix::CP_1_8, 0);
    plans.push_back({"FFT 1024", fft1k});
    const int which = argc > 1 ? std::atoi(argv[1]) : -1;
    if (which < 0 || which >= static_cast<int>(plans.size())) {
        std::printf("usage: carrier_air_loop_test <plan 0 .. %zu>\n", plans.size() - 1);
        return 2;
    }
    for (AirPreambles how : {kCarrierPreamblesDefault, AirPreambles::Cadence})
        for (uint8_t mode : {uint8_t(48), uint8_t(12)}) run(plans[static_cast<size_t>(which)], mode, how);
    if (g_failures) { std::printf("carrier_air_loop_test: %d FAILURES\n", g_failures); return 1; }
    std::printf("carrier_air_loop_test: all checks passed\n");
    return 0;
}
