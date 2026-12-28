/**
 * @file carrier_air_tx_test.cpp
 * @brief CarrierTx on the stream air interface, checked at known positions with
 *        a plain FFT: every pilot bin, every data cell against a reference
 *        stream encoder, every preamble against the modulator's padded
 *        preamble, and the sample, packet, and statistics counts. 130 frames,
 *        so the frame counter wraps twice.
 */
#include "air_test_signal.hpp"
#include "carrier_link.hpp"

#include <cmath>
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

constexpr size_t kFrames = 130;

LinkPacket packet(uint32_t id) {
    LinkPacket p = airtest::testPacket(id);
    p.stream = static_cast<uint8_t>(id % 7);   // stream 7 is not the caller's
    return p;
}

bool sameSamples(const ComplexBuf& a, size_t ia, const ComplexBuf& b, size_t ib, size_t n) {
    return ia + n <= a.size() && ib + n <= b.size() &&
           std::memcmp(a.data() + ia, b.data() + ib, n * sizeof(ComplexSample)) == 0;
}

CarrierLinkConfig configFor(const OFDMParams& o, uint8_t mode, AirPreambles how) {
    CarrierModes m;
    m.declared = {48, 12};
    m.preambles = how;
    CarrierLinkConfig c = makeCarrierLinkConfig(o, m);
    c.tx_mode = mode;
    return c;
}

// The pilot bins of one frame (S symbols, P pilots) that differ from what a
// frame of counter `f` and word `word` carries.
size_t pilotMismatches(const AirPilotPlan& plan, const SubcarrierAllocation& al, float scale,
                       const std::vector<ComplexBuf>& bins, uint32_t f, uint8_t word) {
    size_t bad = 0;
    for (size_t s = 0; s < plan.symbols; ++s)
        for (size_t k = 0; k < al.pilotCount(); ++k) {
            const ComplexSample want =
                al.pilot_values[k] * (static_cast<float>(airPilotSign(plan, word, f, static_cast<uint32_t>(s), k)) * scale);
            if (std::abs(bins[s][al.pilot_indices[k]] - want) > 1e-3f * scale) ++bad;
        }
    return bad;
}

void run(const std::string& tag, const OFDMParams& ofdm, uint8_t mode, AirPreambles how) {
    const CarrierLinkConfig cfg = configFor(ofdm, mode, how);
    CarrierTx tx(cfg);

    const SubcarrierAllocation al = computeAllocation(ofdm);
    const size_t N = ofdm.fft_size, cp = ofdm.cpLength(), Ls = ofdm.symbolLength();
    const size_t D = al.dataCount();
    const float scale = levelScales(ofdm, al).data;
    AirPilotPlan plan;
    std::string why;
    if (!makeAirPilotPlan(ofdm, plan, why)) { check(false, tag + ": " + why); return; }
    const size_t S = plan.symbols;
    const size_t K = cfg.air.preamble_long_syms;
    const AirPlan air = airPlanFromOfdm(ofdm);
    const uint32_t P_pre = airPreamble(air, static_cast<uint32_t>(K)).P_pre;
    const size_t frame_len = S * Ls, pre_len = (3 + K) * Ls;
    const uint8_t word = airWordEncode(mode, 0);
    const uint8_t wrong = airWordEncode(mode == 48 ? 12 : 48, 0);

    AirStreamConfig sc;
    sc.plan = air;
    sc.mode = mode;
    sc.P_pre = P_pre;
    AirStreamEncoder ref(sc);
    if (!ref.ok() || !ref.start(0, 0)) { check(false, tag + ": reference encoder"); return; }
    LinkPacketizer ref_pk;

    OFDMModulator mod(ofdm);
    ComplexBuf fresh;
    mod.appendPreamble(K, 3 * Ls, fresh);
    const bool taper = ofdm.cp_window_taper_pct > 0.f;

    FFTEngine fft(N);
    ComplexBuf in(N), cells(static_cast<size_t>(ref.frame().cells_per_frame)), prev_last(D), out;
    std::vector<ComplexBuf> bins(S, ComplexBuf(N));
    uint32_t next_id = 0;
    size_t total = 0, preambles = 0, pilot_bad = 0, data_bad = 0, empty_bad = 0, pre_bad = 0;
    size_t late_caught = 0, word_caught = 0, heads_shaped = 0, count_bad = 0;

    for (size_t i = 0; i < kFrames; ++i) {
        const uint32_t f = static_cast<uint32_t>(i % 64);
        const uint64_t Z = i / 64;
        while (tx.queuedBytes() < tx.framePayloadBytes() + 400) {
            const LinkPacket p = packet(next_id++);
            tx.push(p.stream, p.data.data(), p.data.size());
            ref_pk.push(p.stream, p.data.data(), p.data.size());
        }
        const bool pre = i == 0 || carrierPreambleBefore(cfg, f);
        const size_t want_len = frame_len + (pre ? pre_len : 0);
        const size_t payload = tx.framePayloadBytes();
        bool ok = payload == ref.nextFramePayloadBytes() && tx.frameCounter() == f &&
                  tx.superframe() == Z && tx.mode() == mode && tx.nextFrameHasPreamble() == pre &&
                  tx.nextFrameSamples() == want_len;
        const size_t queued = tx.queuedBytes();
        const uint64_t containers = ref.stats().containers;
        out.clear();
        const size_t added = tx.emitFrame(out);
        ok = ok && ref.emitFrame(Z, f, ref_pk, cells.data());
        // Every container byte offered comes from the queue, less the one byte a
        // container pads where the next packet's length field would be split.
        const size_t taken = queued - tx.queuedBytes();
        ok = ok && added == want_len && out.size() == want_len && taken <= payload &&
             payload - taken <= ref.stats().containers - containers &&
             tx.queuedBytes() == ref_pk.queuedBytes() && tx.framesUntilSent() == ref.framesUntilSent();
        if (!ok) ++count_bad;
        if (out.size() != want_len) break;
        total += added;

        size_t pos = 0;
        if (pre) {
            ++preambles;
            // The padded preamble as the modulator makes it after the symbol
            // that stood before it (its faded postfix, with a taper).
            ComplexBuf expect, last;
            mod.reset();
            if (taper && i > 0) {
                AirPilotSigns signs(cfg.air.pilots, word, (f + 63) % 64);
                mod.setPilotSignSource(signs.source());
                mod.setSymbolIndex(static_cast<uint32_t>(S - 1));
                mod.modulateSymbols(prev_last.data(), D, last);
            }
            mod.appendPreamble(K, 3 * Ls, expect);
            if (expect.size() != pre_len || !sameSamples(out, 0, expect, 0, pre_len)) ++pre_bad;
            if (taper && i > 0 && !sameSamples(out, 0, fresh, 0, pre_len)) ++heads_shaped;
            pos = pre_len;
        }
        for (size_t s = 0; s < S; ++s) {
            std::copy_n(out.begin() + static_cast<std::ptrdiff_t>(pos + s * Ls + cp), N, in.begin());
            fft.forward(in, bins[s]);
            for (size_t d = 0; d < D; ++d)
                if (std::abs(bins[s][al.data_indices[d]] - cells[s * D + d] * scale) > 1e-3f * scale) ++data_bad;
            double other = 0.0;
            for (size_t b = 0; b < N; ++b) other += std::norm(bins[s][b]);
            for (size_t b : al.data_indices) other -= std::norm(bins[s][b]);
            for (size_t b : al.pilot_indices) other -= std::norm(bins[s][b]);
            if (other > 1e-3 * scale * scale) ++empty_bad;
        }
        pilot_bad += pilotMismatches(plan, al, scale, bins, f, word);
        if (pilotMismatches(plan, al, scale, bins, (f + 63) % 64, word) > 0) ++late_caught;
        if (pilotMismatches(plan, al, scale, bins, f, wrong) > 0) ++word_caught;
        std::copy_n(cells.begin() + static_cast<std::ptrdiff_t>((S - 1) * D), D, prev_last.begin());
    }

    // The transmission starts with one; the rest are those of the setting.
    const size_t want_pre = static_cast<size_t>(carrierPreamblesIn(cfg, 0, kFrames)) + (carrierPreambleBefore(cfg, 0) ? 0 : 1);
    check(count_bad == 0, tag + ": counters, lengths, and payload of every frame");
    check(total == kFrames * frame_len + want_pre * pre_len && preambles == want_pre, tag + ": total sample count");
    check(pre_bad == 0, tag + ": every preamble is the padded preamble, where the rule puts it");
    check(pilot_bad == 0, tag + ": every pilot bin");
    check(data_bad == 0, tag + ": every data cell equals the reference encoder's");
    check(empty_bad == 0, tag + ": the other bins are empty");
    check(late_caught == kFrames, tag + ": control, a counter one frame late fails every frame");
    check(word_caught == kFrames, tag + ": control, a wrong word fails every frame");
    if (taper) check(heads_shaped == want_pre - 1, tag + ": the taper shapes the head of every later preamble");

    const AirStreamEncoderStats& r = ref.stats();
    const CarrierTxStats& t = tx.stats();
    check(t.frames == kFrames && t.preambles == want_pre && t.codewords == r.containers &&
              t.payload_bytes + t.padding_bytes == r.container_bytes - r.containers * kLinkContainerOverhead &&
              t.filler_cells == r.filler_cells && t.flush_cells == r.flush_cells && t.restarts == 0,
          tag + ": statistics");
    check(t.payload_bytes > 0 && r.containers > 0, tag + ": packets went out");

    // reset() starts over as after construction.
    tx.reset();
    CarrierTx again(cfg);
    check(tx.stats().frames == 0 && tx.stats().payload_bytes == 0 && tx.queuedBytes() == 0 &&
              tx.frameCounter() == 0 && tx.superframe() == 0 && tx.framesUntilSent() == 0,
          tag + ": counts after reset");
    ComplexBuf a, b;
    for (uint32_t i = 0; i < 2 * P_pre + 1; ++i) {
        const LinkPacket p = packet(i);
        tx.push(p.stream, p.data.data(), p.data.size());
        again.push(p.stream, p.data.data(), p.data.size());
        tx.emitFrame(a);
        again.emitFrame(b);
    }
    check(a.size() == b.size() && sameSamples(a, 0, b, 0, a.size()),
          tag + ": after reset the samples equal a new transmitter's");

    std::printf("  %s mode %u%s: %zu frames, %zu preambles, %zu samples, %llu containers, %llu filler cells\n",
                tag.c_str(), static_cast<unsigned>(mode), taper ? " tapered" : "", kFrames, preambles, total,
                static_cast<unsigned long long>(t.codewords), static_cast<unsigned long long>(t.filler_cells));
}

}  // namespace

int main() {
    OFDMParams fft64;
    fft64.fft_size = 64;
    fft64.sample_rate = 12000;
    fft64.cp_samples = 8;
    const OFDMParams def;
    OFDMParams tapered = def;
    tapered.cp_window_taper_pct = 25.f;

    for (AirPreambles how : {kCarrierPreamblesDefault, AirPreambles::Cadence}) {
        const std::string sent = how == AirPreambles::Cadence ? " cadence" : "";
        for (uint8_t mode : {uint8_t(48), uint8_t(12)}) {
            run("FFT 64" + sent, fft64, mode, how);
            run("default" + sent, def, mode, how);
            run("default" + sent, tapered, mode, how);
        }
    }
    if (g_failures) { std::printf("carrier_air_tx_test: %d FAILURES\n", g_failures); return 1; }
    std::printf("carrier_air_tx_test: all checks passed\n");
    return 0;
}
