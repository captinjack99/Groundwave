/**
 * @file rs_chain_test.cpp
 * @brief Reed-Solomon outer-code integrity over the full chain + VCM per-slot
 *        FEC coverage. (#24 / #25 part — the RS-capacity + VCM-rebuild guard.)
 *
 * The live engine (gui/audio_engine.cpp) wraps the LDPC payload in a
 * Reed-Solomon(+16 parity per codeword) outer code so the rare residual byte
 * errors that survive the LDPC waterfall are mopped up before the frame is
 * handed to the CRC. The layout — ceil(payload / 255) byte-interleaved
 * codewords over the LDPC payload, data = payload - 16 x codewords — lives in
 * one place, planRSOuter / rsOuterEncode / rsOuterDecode (reed_solomon.hpp),
 * which the engine's TX wrap, RX unwrap and capacity math all call. This test
 * drives those same helpers at the DSP level, so it no longer mirrors the
 * engine's arithmetic by hand and a regression there is caught without
 * driving the Qt AudioEngine.
 *
 * The capacity is LDPCEncoder::payloadBytes() = floor(k/8), NOT infoBytes()
 * = ceil(k/8). On the Short rates whose k is not a multiple of 8 the last
 * info byte is only partly systematic, so an RS block sized from infoBytes()
 * ends with a parity byte the inner code cannot carry — a permanent extra
 * byte error that spends one of RS's eight correction symbols before the
 * channel does anything. Test 4 sweeps every rate and both block sizes to
 * hold that line.
 *
 * Tests:
 *   1. Full chain WITH RS:  info -> RS encode -> LDPC encode -> OFDM mod ->
 *      demod -> LDPC decode -> RS decode -> bit-exact on a clean channel.
 *   2. RS capacity:  injecting up to 8 byte-errors POST-LDPC is corrected by
 *      RS; 9+ errors are flagged uncorrectable (return -1), never silently
 *      "corrected" into garbage. The errors are injected into the buffer the
 *      channel produced, with no clean-block substitution.
 *   3. VCM per-slot:  a small superframe (QPSK 1/2 x2 + QAM64 3/4 x2). Each
 *      slot's codeword, built with THAT slot's modcod, decodes with zero bit
 *      errors — catches per-slot FEC rebuild / capacity mismatches.
 *   4. Payload-capacity contract over every FECRate x both block sizes.
 *
 * Run with:  ./rs_chain_test
 * Exits non-zero if any assertion fails.
 */

#include "types.hpp"
#include "ofdm.hpp"
#include "ldpc.hpp"
#include "frame.hpp"
#include "interleaver.hpp"
#include "reed_solomon.hpp"
#include "pls.hpp"
#include "snr_calculator.hpp"  // modulationName / fecRateName

#include <cstdio>
#include <cstring>
#include <random>
#include <vector>
#include <algorithm>

using namespace gw;

namespace {

int g_passed = 0;
int g_failed = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) { ++g_passed; std::printf("  [PASS] %s\n", msg); }            \
        else      { ++g_failed; std::printf("  [FAIL] %s\n", msg); }            \
    } while (0)

inline bool getBit(const uint8_t* d, size_t i) {
    return (d[i >> 3] >> (7 - (i & 7))) & 1;
}


// =========================================================================
// Full TX->RX cycle WITH the Reed-Solomon outer code wrapped around the LDPC
// info block, exactly as audio_engine.cpp does it. Returns post-RS info-bit
// errors over the RS data region (-1 if a stage failed to build).
// =========================================================================
struct RSCycleResult {
    bool built       = false;
    bool rs_was_used = false;
    int  bit_errors  = -1;   // over the RS data region
    int  rs_corrected = 0;   // bytes RS reported corrected on RX
};

RSCycleResult runRSCycle(Modulation mod, FECRate fec, uint16_t fft,
                         uint32_t sample_rate, uint32_t seed,
                         int inject_byte_errors /* post-LDPC, 0 = none */) {
    RSCycleResult r{};

    OFDMParams ofdm;
    ofdm.fft_size      = fft;
    ofdm.modulation    = mod;
    ofdm.sample_rate   = sample_rate;
    ofdm.cyclic_prefix = CyclicPrefix::CP_1_8;

    LDPCEncoder ldpc_enc(fec, LDPCBlockSize::Short);
    LDPCDecoder ldpc_dec(fec, LDPCBlockSize::Short, 50);
    BitInterleaver inter(ldpc_enc.codewordBits());
    OFDMModulator   tx_mod(ofdm);
    OFDMDemodulator rx_demod(ofdm);
    ReedSolomon rs;

    // The RS block must live entirely inside the bits LDPC actually carries.
    // payloadBytes() = floor(k/8) is that capacity; infoBytes() = ceil(k/8)
    // is only the buffer size. On the five Short rates where k is not a
    // multiple of 8 (1/4, 2/5, 3/5, 3/4, 9/10) the two differ by one byte,
    // and putting the last RS parity byte in that byte permanently spends
    // one of RS's eight correction symbols on a tail the inner code cannot
    // deliver. Sizing the RS block from payloadBytes() is the fix.
    const size_t payload_bytes = ldpc_enc.payloadBytes();
    const size_t k_bytes = ldpc_enc.infoBytes();   // LDPC buffer size only
    const size_t n_bytes = ldpc_enc.codewordBytes();

    // ---- Outer-code plan: the same helper the engine calls ----
    const RSOuterPlan plan = planRSOuter(payload_bytes, /*enabled=*/true);
    const bool rs_on = plan.active();
    const size_t rs_data_len = plan.data_bytes;
    r.rs_was_used = rs_on;

    // ---- Build a frame that fits inside the RS data region ----
    size_t cap = (rs_data_len > constants::FRAME_OVERHEAD)
                 ? rs_data_len - constants::FRAME_OVERHEAD : 0;
    if (cap < 8) return r;

    std::mt19937 rng(seed);
    FrameBuilder fb(cap);
    std::vector<uint8_t> packet_data(cap - 4, 0);
    for (auto& b : packet_data) b = static_cast<uint8_t>(rng() & 0xFF);
    fb.addPacket(0, packet_data.data(), packet_data.size());
    auto frame_bytes = fb.build(/*frame_no*/ 7, fec, mod);

    // ---- TX: pad to RS data region, RS-encode in place, pad to k_bytes ----
    frame_bytes.resize(rs_data_len, 0);
    // Keep the clean reference of the RS data region for the final compare.
    std::vector<uint8_t> ref_data(frame_bytes.begin(), frame_bytes.end());
    if (rs_on) {
        frame_bytes.resize(payload_bytes, 0);
        if (!rsOuterEncode(rs, plan, frame_bytes.data())) return r;
    }
    // Pad the RS codeword out to the LDPC info BUFFER. Bytes beyond
    // payload_bytes are not carried by the code and are never read back.
    frame_bytes.resize(k_bytes, 0);

    // ---- LDPC encode + interleave + OFDM modulate ----
    std::vector<uint8_t> codeword(n_bytes, 0);
    if (!ldpc_enc.encode(frame_bytes.data(), codeword.data())) return r;
    std::vector<uint8_t> ileaved(n_bytes, 0);
    inter.interleave(codeword.data(), ileaved.data());

    ComplexBuf tx_bb;
    tx_mod.modulateBits(ileaved.data(), ldpc_enc.codewordBits(), tx_bb);
    ComplexBuf preamble = tx_mod.generatePreamble();

    // ---- "Channel": clean baseband (preamble + payload) ----
    ComplexBuf channel = preamble;
    channel.insert(channel.end(), tx_bb.begin(), tx_bb.end());

    // ---- RX: preamble, demod, deinterleave, LDPC decode ----
    size_t sym_len     = ofdm.symbolLength();
    size_t short_total = 10 * (ofdm.fft_size / 4);
    if (channel.size() < short_total + 2 * sym_len) return r;
    ComplexBuf long_syms(channel.begin() + static_cast<ptrdiff_t>(short_total),
                         channel.begin() + static_cast<ptrdiff_t>(short_total) + 2 * sym_len);
    if (!rx_demod.processPreamble(long_syms)) return r;

    size_t data_off = preamble.size();
    size_t bits_per_ofdm = tx_mod.bitsPerOFDMSymbol();
    if (bits_per_ofdm == 0) return r;
    size_t syms_per_cw = (ldpc_enc.codewordBits() + bits_per_ofdm - 1) / bits_per_ofdm;

    std::vector<float> all_llrs;
    for (size_t s = 0; s < syms_per_cw; ++s) {
        size_t off = data_off + s * sym_len;
        if (off + sym_len > channel.size()) break;
        ComplexBuf one(channel.begin() + static_cast<ptrdiff_t>(off),
                       channel.begin() + static_cast<ptrdiff_t>(off + sym_len));
        std::vector<float> llrs;
        rx_demod.demodulateSoft(one, llrs, rx_demod.noiseVariance());
        all_llrs.insert(all_llrs.end(), llrs.begin(), llrs.end());
    }
    all_llrs.resize(ldpc_enc.codewordBits(), 0.f);

    std::vector<float> deint(all_llrs.size());
    inter.deinterleave(all_llrs.data(), deint.data());

    std::vector<uint8_t> decoded(k_bytes, 0);
    // Frame acceptance is RS + CRC, never the decoder's own `converged` flag,
    // so take the payload bytes unconditionally and let RS judge them.
    ldpc_dec.decodePayload(deint.data(), decoded.data());

    // ---- Inject post-LDPC byte errors (simulating residual byte errors that
    //      survive the LDPC waterfall) into the RS codeword region ----
    // The errors go into the buffer the CHANNEL produced — no clean-block
    // substitution. Because the RS codeword now sits inside payloadBytes(),
    // a perfect LDPC decode already reproduces it exactly, so injecting n
    // errors here really does leave exactly n byte errors for RS to correct.
    if (inject_byte_errors > 0 && rs_on) {
        size_t total = payload_bytes;  // data + parity
        std::vector<size_t> positions;
        std::uniform_int_distribution<size_t> pd(0, total - 1);
        while (static_cast<int>(positions.size()) < inject_byte_errors) {
            size_t p = pd(rng);
            if (std::find(positions.begin(), positions.end(), p) == positions.end())
                positions.push_back(p);
        }
        for (size_t p : positions) {
            uint8_t v;
            do { v = static_cast<uint8_t>(rng() & 0xFF); } while (v == 0);
            decoded[p] ^= v;
        }
    }

    // ---- RX outer-code unwrap (the engine's helper) ----
    std::vector<uint8_t> data_out;
    if (rs_on) {
        std::vector<uint8_t> rs_block(payload_bytes, 0);
        std::memcpy(rs_block.data(), decoded.data(),
                    std::min(decoded.size(), payload_bytes));
        // Corrected where every codeword decoded; as received where one did
        // not (the frame CRC then rejects it), exactly what the engine does.
        r.rs_corrected = rsOuterDecode(rs, plan, rs_block.data());
        data_out.assign(rs_block.begin(),
                        rs_block.begin() + static_cast<ptrdiff_t>(rs_data_len));
    } else {
        data_out.assign(decoded.begin(),
                        decoded.begin() + static_cast<ptrdiff_t>(rs_data_len));
    }

    // ---- Compare the recovered RS data region against the clean reference ----
    int errs = 0;
    size_t cmp_bits = rs_data_len * 8;
    for (size_t i = 0; i < cmp_bits; ++i)
        if (getBit(data_out.data(), i) != getBit(ref_data.data(), i)) ++errs;
    r.bit_errors = errs;
    r.built = true;
    return r;
}

// =========================================================================
// Test 1: full RS-wrapped chain round-trips bit-exact on a clean channel.
// =========================================================================
void test_rs_chain_clean() {
    std::printf("\n=== Test 1: RS+LDPC+OFDM clean-channel round-trip ===\n");
    struct MC { Modulation m; FECRate f; };
    MC cases[] = {
        { Modulation::QPSK,  FECRate::Rate_1_2 },
        { Modulation::QAM16, FECRate::Rate_3_4 },
        { Modulation::QAM64, FECRate::Rate_2_3 },
        { Modulation::QAM64, FECRate::Rate_3_4 },
    };
    for (auto& c : cases) {
        auto r = runRSCycle(c.m, c.f, 256, 48000, 0xC0DE1234u, /*inject*/ 0);
        char label[160];
        std::snprintf(label, sizeof(label),
                      "%-7s / %-5s : built=%d rs_used=%d err=%d "
                      "(RS data region bit-exact)",
                      modulationName(c.m), fecRateName(c.f),
                      r.built, r.rs_was_used, r.bit_errors);
        CHECK(r.built && r.rs_was_used && r.bit_errors == 0, label);
    }
}

// =========================================================================
// Test 2: RS capacity — <=8 post-LDPC byte errors corrected, 9+ flagged.
//
// This is the property audio_engine.cpp's rebuildFEC capacity math guards:
// RS(+16 parity) corrects up to t = PARITY/2 = 8 byte errors. We inject the
// errors POST-LDPC (after the inner decode) so RS is the only thing that can
// fix them — exactly the residual-byte-error regime RS exists for.
// =========================================================================
void test_rs_capacity() {
    std::printf("\n=== Test 2: RS capacity (<=8 corrected, 9+ uncorrectable) ===\n");
    const Modulation m = Modulation::QAM16;
    const FECRate    f = FECRate::Rate_3_4;

    // Up to 8 byte errors must be corrected → bit-exact recovery.
    for (int n_err = 1; n_err <= 8; ++n_err) {
        // Average over a few seeds so the gate doesn't hinge on one error layout.
        bool all_clean = true;
        int last_corrected = 0;
        for (uint32_t s = 0; s < 4; ++s) {
            auto r = runRSCycle(m, f, 256, 48000, 0x5A5A0000u + s * 0x9E37u + n_err,
                                /*inject*/ n_err);
            if (!r.built || r.bit_errors != 0) all_clean = false;
            last_corrected = r.rs_corrected;
        }
        char label[160];
        std::snprintf(label, sizeof(label),
                      "%d post-LDPC byte errors corrected by RS (last n_corrected=%d)",
                      n_err, last_corrected);
        CHECK(all_clean, label);
    }

    // 9+ byte errors must be flagged uncorrectable (n_corrected < 0), never a
    // silent spurious "correction" into a different valid-looking codeword.
    // (Inherent RS behavior CAN land on a wrong valid codeword for >t errors,
    //  but the post-correction syndrome recheck in reed_solomon.cpp (#40) makes
    //  the decoder REPORT failure; we assert that report fires.)
    for (int n_err : {9, 10, 12}) {
        int flagged = 0, trials = 0;
        for (uint32_t s = 0; s < 16; ++s) {
            auto r = runRSCycle(m, f, 256, 48000, 0xBEEF0000u + s * 0x9E37u + n_err,
                                /*inject*/ n_err);
            if (!r.built) continue;
            ++trials;
            if (r.rs_corrected < 0) ++flagged;
        }
        char label[160];
        std::snprintf(label, sizeof(label),
                      "%d errors flagged uncorrectable in %d/%d trials "
                      "(no silent corruption)",
                      n_err, flagged, trials);
        // Every over-capacity block must be flagged (n_corrected < 0). With
        // 9..12 errors against t=8 the syndrome recheck never produces a
        // false success.
        CHECK(trials > 0 && flagged == trials, label);
    }
}

// =========================================================================
// VCM per-slot codeword build/decode using THAT slot's modcod. This is the
// DSP-level equivalent of what the engine does each frame: read the slot's
// ModCod from the VCM schedule (via the PLS the detector recovers), rebuild
// the FEC for that modcod, and decode. We assert every slot's codeword
// decodes with zero bit errors on a clean channel — a per-slot FEC-rebuild or
// capacity mismatch would show up here as a non-zero error count for that slot.
// =========================================================================
struct SlotResult { bool built; int bit_errors; bool detector_locked; };

SlotResult runSlot(const VCMSlot& slot, uint16_t fft, uint32_t sr, uint32_t seed) {
    SlotResult r{false, -1, false};

    OFDMParams ofdm;
    ofdm.fft_size      = fft;
    ofdm.modulation    = slot.modulation;     // per-slot modcod
    ofdm.sample_rate   = sr;
    ofdm.cyclic_prefix = CyclicPrefix::CP_1_8;

    LDPCEncoder enc(slot.fec_rate, LDPCBlockSize::Short);
    LDPCDecoder dec(slot.fec_rate, LDPCBlockSize::Short, 50);
    BitInterleaver inter(enc.codewordBits());
    OFDMModulator   tx_mod(ofdm);
    OFDMDemodulator rx_demod(ofdm);

    std::mt19937 rng(seed);
    std::vector<uint8_t> info(enc.infoBytes(), 0);
    for (auto& b : info) b = static_cast<uint8_t>(rng() & 0xFF);
    std::vector<uint8_t> cw(enc.codewordBytes(), 0);
    if (!enc.encode(info.data(), cw.data())) return r;
    std::vector<uint8_t> ileaved(cw.size(), 0);
    inter.interleave(cw.data(), ileaved.data());

    ComplexBuf preamble = tx_mod.generatePreamble();
    ComplexBuf payload;
    tx_mod.modulateBits(ileaved.data(), enc.codewordBits(), payload);

    size_t short_total = 10 * (fft / 4);
    size_t sym_len = ofdm.symbolLength();
    if (preamble.size() < short_total + 2 * sym_len) return r;
    ComplexBuf long_syms(preamble.begin() + static_cast<ptrdiff_t>(short_total),
                         preamble.begin() + static_cast<ptrdiff_t>(short_total) + 2 * sym_len);
    if (!rx_demod.processPreamble(long_syms)) return r;

    size_t bits_per_ofdm = tx_mod.bitsPerOFDMSymbol();
    if (bits_per_ofdm == 0) return r;
    size_t syms_per_cw = (enc.codewordBits() + bits_per_ofdm - 1) / bits_per_ofdm;
    std::vector<float> all_llrs;
    for (size_t s = 0; s < syms_per_cw; ++s) {
        size_t off = s * sym_len;
        if (off + sym_len > payload.size()) break;
        ComplexBuf one(payload.begin() + static_cast<ptrdiff_t>(off),
                       payload.begin() + static_cast<ptrdiff_t>(off + sym_len));
        std::vector<float> llrs;
        rx_demod.demodulateSoft(one, llrs, rx_demod.noiseVariance());
        all_llrs.insert(all_llrs.end(), llrs.begin(), llrs.end());
    }
    all_llrs.resize(enc.codewordBits(), 0.f);

    std::vector<float> deint(all_llrs.size());
    inter.deinterleave(all_llrs.data(), deint.data());

    std::vector<uint8_t> out(enc.infoBytes(), 0);
    dec.decode(deint.data(), out.data());

    int errs = 0;
    for (size_t i = 0; i < enc.infoBits(); ++i)
        if (getBit(info.data(), i) != getBit(out.data(), i)) ++errs;
    r.bit_errors = errs;
    r.built = true;
    return r;
}

// =========================================================================
// Test 3: VCM per-slot FEC coverage. Schedule = QPSK/1-2 x2 + QAM64/3-4 x2.
// For each frame in the superframe: the schedule hands us a slot, the PLS for
// that frame round-trips through the coded-PLS codec and the ModCodDetector,
// and a full codeword built with that slot's modcod decodes with 0 errors.
// =========================================================================
void test_vcm_per_slot() {
    std::printf("\n=== Test 3: VCM per-slot codeword decode ===\n");
    VCMSchedule sched = createStereoVCM(
        Modulation::QPSK,  FECRate::Rate_1_2,   // robust PLP0 x2
        Modulation::QAM64, FECRate::Rate_3_4,   // enhance PLP1 x2
        /*n_robust*/ 2, /*n_enhance*/ 2);

    // The detector confirms after 1 matching PLS so a single frame flips the slot.
    ModCodDetector detector(/*confirm_count*/ 1);

    bool all_ok = true;
    for (uint32_t frame = 0; frame < sched.num_slots; ++frame) {
        const VCMSlot& slot = sched.slotForFrame(frame);

        // ---- PLS round-trip for this frame's slot (coded RM path) ----
        PLSBlock pls_tx = sched.plsForFrame(frame);
        std::vector<uint8_t> coded;
        encodePLSCoded(pls_tx, coded);
        // Map to BPSK soft values (bit 0 -> +large, bit 1 -> -large) and feed
        // the soft decoder directly on a clean "channel".
        std::vector<float> soft(coded.size());
        for (size_t i = 0; i < coded.size(); ++i)
            soft[i] = coded[i] ? -8.f : 8.f;
        PLSBlock pls_rx;
        bool pls_ok = decodePLSSoft(soft, pls_rx);
        detector.feed(pls_rx);

        bool slot_match = pls_ok &&
                          pls_rx.modulation == slot.modulation &&
                          pls_rx.fec_rate   == slot.fec_rate;

        // ---- Build + decode a codeword with this slot's modcod ----
        auto sr = runSlot(slot, 256, 48000, 0x5107u + frame * 0x9E37u);

        char label[200];
        std::snprintf(label, sizeof(label),
                      "slot %u (%-7s / %-5s, plp%u): pls_ok=%d slot_match=%d "
                      "codeword err=%d",
                      frame, modulationName(slot.modulation),
                      fecRateName(slot.fec_rate), slot.plp_id,
                      pls_ok ? 1 : 0, slot_match ? 1 : 0, sr.bit_errors);
        bool ok = slot_match && sr.built && sr.bit_errors == 0;
        CHECK(ok, label);
        all_ok = all_ok && ok;
    }

    // The detector must end locked onto the LAST slot's modcod (it tracked the
    // VCM hops correctly), and report VCM active.
    char dl[160];
    std::snprintf(dl, sizeof(dl),
                  "detector tracked superframe: final %-7s / %-5s vcm_active=%d "
                  "slot=%u/%u",
                  modulationName(detector.currentModulation()),
                  fecRateName(detector.currentFECRate()),
                  detector.vcmActive() ? 1 : 0,
                  detector.vcmSlot(), detector.vcmTotal());
    const VCMSlot& last = sched.slotForFrame(sched.num_slots - 1);
    CHECK(detector.currentModulation() == last.modulation &&
          detector.currentFECRate()    == last.fec_rate &&
          detector.vcmActive(), dl);
    (void)all_ok;
}

// =========================================================================
// Test 4: payload-capacity contract over EVERY FECRate x both block sizes.
//
// Drives the byte-granular contract directly, with no OFDM in the way, and
// through the same outer-code helpers the engine calls (planRSOuter,
// rsOuterEncode, rsOuterDecode in reed_solomon.hpp):
//   - the outer code spans payloadBytes() = floor(k/8), never infoBytes();
//   - it is ACTIVE at every rate of both block sizes: a payload longer than
//     one RS codeword (255 bytes) is split into ceil(payload / 255)
//     byte-interleaved codewords — 2 at Short 8/9 (270 B) and 9/10 (303 B),
//     and 2..5 at the Normal block. (It used to switch itself off there
//     silently; this test printed those rates instead of
//     failing on them.)
//   - a clean LDPC decode reproduces the block exactly;
//   - every codeword keeps its full 8-symbol correction budget: a burst of
//     8 x codewords consecutive bytes (8 per codeword, by the interleave) is
//     corrected, and 9 errors inside one codeword are reported (-1), never
//     silently "corrected".
// The "channel" is the transmitted codeword mapped to +/-8 LLRs, i.e. a
// noiseless link — every residual error here is an arithmetic defect.
// =========================================================================
void test_payload_capacity_contract() {
    std::printf("\n=== Test 4: payload capacity contract (all rates, "
                "both block sizes) ===\n");
    const FECRate rates[] = {
        FECRate::Rate_1_4, FECRate::Rate_1_3, FECRate::Rate_2_5,
        FECRate::Rate_1_2, FECRate::Rate_3_5, FECRate::Rate_2_3,
        FECRate::Rate_3_4, FECRate::Rate_4_5, FECRate::Rate_5_6,
        FECRate::Rate_8_9, FECRate::Rate_9_10,
    };
    const LDPCBlockSize blocks[] = { LDPCBlockSize::Short, LDPCBlockSize::Normal };

    for (auto blk : blocks) {
        const char* bname = (blk == LDPCBlockSize::Short) ? "Short " : "Normal";
        int clean_ok = 0, cases = 0, plan_ok = 0, burst_ok = 0, over_ok = 0;
        char detail[256] = {0};
        auto note = [&](const char* what, FECRate rate, size_t payload,
                        size_t cws, int v) {
            if (detail[0] != '\0') return;
            std::snprintf(detail, sizeof(detail),
                          " first failure: %s at %s (payload %zu B, %zu "
                          "codewords, value %d)", what, fecRateName(rate),
                          payload, cws, v);
        };
        for (auto rate : rates) {
            LDPCEncoder enc(rate, blk);
            LDPCDecoder dec(rate, blk, 50);
            ReedSolomon rs;
            ++cases;

            const size_t payload_bytes = enc.payloadBytes();
            const size_t buf_bytes     = enc.infoBytes();
            const RSOuterPlan plan     = planRSOuter(payload_bytes, true);
            const size_t want_cw = (payload_bytes + ReedSolomon::MAX_BLOCK - 1) /
                                   ReedSolomon::MAX_BLOCK;
            const bool plan_good = plan.active() && plan.codewords == want_cw &&
                                   plan.block_bytes == payload_bytes &&
                                   plan.data_bytes == payload_bytes -
                                       want_cw * ReedSolomon::PARITY_BYTES;
            std::printf("      %-5s %s: payload %3zu B -> %zu RS codeword%s, "
                        "%zu data B\n", fecRateName(rate), bname,
                        payload_bytes, plan.codewords,
                        plan.codewords == 1 ? " " : "s", plan.data_bytes);
            if (plan_good) ++plan_ok;
            else { note("plan", rate, payload_bytes, plan.codewords, 0); continue; }

            std::mt19937 rng(0x125C0DEu ^ static_cast<uint32_t>(rate) ^
                             (static_cast<uint32_t>(blk) << 16));
            std::vector<uint8_t> block(buf_bytes, 0);
            for (size_t i = 0; i < plan.data_bytes; ++i)
                block[i] = static_cast<uint8_t>(rng() & 0xFF);
            const std::vector<uint8_t> ref(block.begin(),
                                           block.begin() +
                                           static_cast<ptrdiff_t>(plan.data_bytes));
            if (!rsOuterEncode(rs, plan, block.data())) {
                note("encode", rate, payload_bytes, plan.codewords, 0);
                continue;
            }

            std::vector<uint8_t> cw(enc.codewordBytes(), 0);
            if (!enc.encode(block.data(), cw.data())) continue;

            // Noiseless soft channel: bit 0 -> +8, bit 1 -> -8.
            std::vector<float> llr(enc.codewordBits());
            for (size_t i = 0; i < llr.size(); ++i)
                llr[i] = getBit(cw.data(), i) ? -8.f : 8.f;
            std::vector<uint8_t> got(buf_bytes, 0);
            dec.decodePayload(llr.data(), got.data());

            if (std::memcmp(got.data(), block.data(), payload_bytes) == 0) ++clean_ok;
            else note("clean decode", rate, payload_bytes, plan.codewords, 0);

            // Full budget: 8 errors in EVERY codeword. Consecutive bytes
            // belong to consecutive codewords (byte p*m + j is byte p of
            // codeword j), so a burst of 8*m bytes lands exactly 8 per word.
            {
                std::vector<uint8_t> hit(block.begin(),
                                         block.begin() +
                                         static_cast<ptrdiff_t>(payload_bytes));
                const size_t burst = 8 * plan.codewords;
                const size_t start = (payload_bytes > burst + 5) ? 5 : 0;
                for (size_t e = 0; e < burst; ++e) hit[start + e] ^= 0xA5;
                const int c = rsOuterDecode(rs, plan, hit.data());
                const bool ok = c == static_cast<int>(burst) &&
                                std::memcmp(hit.data(), ref.data(), plan.data_bytes) == 0;
                if (ok) ++burst_ok;
                else note("8-per-codeword burst", rate, payload_bytes, plan.codewords, c);
            }
            // Over budget in one codeword: 9 errors in codeword 0 only.
            {
                std::vector<uint8_t> hit(block.begin(),
                                         block.begin() +
                                         static_cast<ptrdiff_t>(payload_bytes));
                for (size_t p = 0; p < 9; ++p) hit[p * plan.codewords] ^= 0x3C;
                const int c = rsOuterDecode(rs, plan, hit.data());
                if (c == -1) ++over_ok;
                else note("9 errors in one codeword", rate, payload_bytes, plan.codewords, c);
            }
        }
        char label[400];
        std::snprintf(label, sizeof(label),
                      "%s block: outer code active at %d/%d rates with "
                      "ceil(payload/255) codewords%s", bname, plan_ok, cases,
                      detail);
        CHECK(cases > 0 && plan_ok == cases, label);
        std::snprintf(label, sizeof(label),
                      "%s block: %d/%d rates decode payloadBytes() exactly",
                      bname, clean_ok, cases);
        CHECK(clean_ok == cases, label);
        std::snprintf(label, sizeof(label),
                      "%s block: %d/%d rates correct 8 byte errors in every "
                      "codeword", bname, burst_ok, cases);
        CHECK(burst_ok == cases, label);
        std::snprintf(label, sizeof(label),
                      "%s block: %d/%d rates report 9 errors in one codeword "
                      "as uncorrectable", bname, over_ok, cases);
        CHECK(over_ok == cases, label);
    }
}

} // anonymous

int main() {
    std::printf("=== Groundwave RS + VCM Chain Test Suite ===\n");
    test_rs_chain_clean();
    test_rs_capacity();
    test_vcm_per_slot();
    test_payload_capacity_contract();
    std::printf("\n=== Result: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
