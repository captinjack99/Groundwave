/**
 * @file pls_test.cpp
 * @brief PLS bootstrap robustness (#26): the Reed-Muller + soft-combine
 *        codec must (a) round-trip every ModCod and (b) decode at SNRs where
 *        the legacy CRC-8 + 2x-repetition scheme fails outright.
 */
#include "pls.hpp"
#include "ofdm.hpp"

#include <cstdio>
#include <cmath>
#include <random>
#include <vector>

using namespace gw;

namespace {
int g_fails = 0;
void check(bool ok, const char* msg) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", msg);
    if (!ok) ++g_fails;
}

const Modulation kMods[] = {
    Modulation::BPSK, Modulation::QPSK, Modulation::QAM16, Modulation::QAM64,
    Modulation::QAM256, Modulation::QAM1024, Modulation::QAM4096
};
const FECRate kRates[] = {
    FECRate::Rate_1_4, FECRate::Rate_1_2, FECRate::Rate_2_3,
    FECRate::Rate_3_4, FECRate::Rate_8_9, FECRate::Rate_9_10
};

PLSBlock makePLS(Modulation m, FECRate f, bool vcm, uint8_t slot, uint8_t total) {
    PLSBlock p;
    p.modulation = m; p.fec_rate = f;
    p.vcm_active = vcm; p.vcm_slot = slot; p.vcm_total = total;
    return p;
}

// --- Legacy codec success over an AWGN BPSK channel (64 raw bits, hard) ---
bool legacyTrial(const PLSBlock& tx, double sigma, std::mt19937& rng,
                 std::normal_distribution<float>& g) {
    std::vector<uint8_t> enc;
    encodePLS(tx, enc);                 // 8 bytes = 64 bits, 2 copies
    std::vector<uint8_t> bytes(8, 0);
    for (int i = 0; i < 64; ++i) {
        int bit = (enc[i >> 3] >> (7 - (i & 7))) & 1;
        float y = (bit ? -1.f : 1.f) + g(rng);
        if (y < 0.f) bytes[i >> 3] |= static_cast<uint8_t>(1 << (7 - (i & 7)));
    }
    (void)sigma;
    PLSBlock rx;
    return decodePLS(bytes, rx) && rx.modulation == tx.modulation &&
           rx.fec_rate == tx.fec_rate;
}

// --- New codec success: RM-coded, BPSK, n_copies, soft-combined ---
bool codedTrial(const PLSBlock& tx, int n_copies, std::mt19937& rng,
                std::normal_distribution<float>& g) {
    std::vector<uint8_t> coded;
    encodePLSCoded(tx, coded);          // PLS_CODED_BITS = 112
    std::vector<float> soft(coded.size() * static_cast<size_t>(n_copies));
    for (int c = 0; c < n_copies; ++c)
        for (size_t i = 0; i < coded.size(); ++i)
            soft[c * coded.size() + i] = (coded[i] ? -1.f : 1.f) + g(rng);
    PLSBlock rx;
    return decodePLSSoft(soft, rx) && rx.modulation == tx.modulation &&
           rx.fec_rate == tx.fec_rate;
}

// Full OFDM TX→RX of the coded PLS, exactly as the engine does it: coded
// bits → genuine BPSK symbols → modulateSymbols → preamble + demodulate →
// real-part soft values → decodePLSSoft. `data_mod` is the DATA tier's
// modulation; the PLS must decode regardless of it (the genuine-BPSK fix).
bool ofdmPlsRoundTrip(Modulation data_mod, FECRate data_fec, uint16_t fft,
                      float snr_db, uint32_t seed) {
    OFDMParams p;
    p.fft_size = fft; p.modulation = data_mod; p.sample_rate = 48000;
    p.cyclic_prefix = CyclicPrefix::CP_1_8;
    OFDMModulator tx(p);
    OFDMDemodulator rx(p);

    PLSBlock pls = makePLS(data_mod, data_fec, false, 0, 1);
    std::vector<uint8_t> coded;
    encodePLSCoded(pls, coded);
    size_t dc = computeAllocation(p).dataCount();
    if (dc < coded.size()) return false;             // FFT too small for PLS
    size_t n_copies = dc / coded.size();
    ComplexBuf syms;
    for (size_t c = 0; c < n_copies; ++c)
        for (uint8_t b : coded) syms.emplace_back(b ? -1.f : 1.f, 0.f);

    ComplexBuf pls_bb;
    tx.modulateSymbols(syms.data(), syms.size(), pls_bb);
    ComplexBuf stream = tx.generatePreamble();
    size_t pre_len = stream.size();
    stream.insert(stream.end(), pls_bb.begin(), pls_bb.end());

    if (snr_db >= 0.f) {
        float sig = 0.f; for (auto& s : stream) sig += std::norm(s);
        sig /= static_cast<float>(stream.size());
        float nv = sig / std::pow(10.f, snr_db / 10.f);
        std::mt19937 rng(seed);
        std::normal_distribution<float> g(0.f, std::sqrt(nv * 0.5f));
        for (auto& s : stream) s += ComplexSample(g(rng), g(rng));
    }

    size_t sym_len = p.symbolLength();
    size_t short_total = 10 * (fft / 4);
    if (stream.size() < short_total + 2 * sym_len) return false;
    ComplexBuf longs(stream.begin() + static_cast<ptrdiff_t>(short_total),
                     stream.begin() + static_cast<ptrdiff_t>(short_total + 2 * sym_len));
    rx.processPreamble(longs);

    ComplexBuf pls_sym(stream.begin() + static_cast<ptrdiff_t>(pre_len),
                       stream.begin() + static_cast<ptrdiff_t>(pre_len + sym_len));
    ComplexBuf dsyms;
    if (!rx.demodulate(pls_sym, dsyms)) return false;
    std::vector<float> soft;
    soft.reserve(dsyms.size());
    for (auto& s : dsyms) soft.push_back(s.real());

    PLSBlock rxpls;
    return decodePLSSoft(soft, rxpls) && rxpls.modulation == data_mod &&
           rxpls.fec_rate == data_fec;
}

double successRate(int which, int n_copies, double esno_db, int trials) {
    double esno = std::pow(10.0, esno_db / 10.0);
    double sigma = std::sqrt(1.0 / (2.0 * esno));   // BPSK, Es=1
    std::mt19937 rng(0x5A17u ^ static_cast<uint32_t>(esno_db * 7 + which * 131));
    std::normal_distribution<float> g(0.f, static_cast<float>(sigma));
    std::uniform_int_distribution<int> mi(0, 6), ri(0, 5);
    int ok = 0;
    for (int t = 0; t < trials; ++t) {
        PLSBlock tx = makePLS(kMods[mi(rng)], kRates[ri(rng)], false, 0, 1);
        bool s = (which == 0) ? legacyTrial(tx, sigma, rng, g)
                              : codedTrial(tx, n_copies, rng, g);
        if (s) ++ok;
    }
    return double(ok) / trials;
}

// The raw 4-byte block as packRaw lays it out, with the reserved bits and the
// stored (biased) vcm_total under the caller's control, and a correct CRC-8.
std::vector<uint8_t> rawBlock(unsigned mod, unsigned fec, unsigned vcm,
                              unsigned slot, unsigned total_minus_1,
                              unsigned reserved) {
    uint8_t raw[4];
    raw[0] = static_cast<uint8_t>((mod << 5) | (fec << 1) | vcm);
    raw[1] = static_cast<uint8_t>((slot << 3) | ((total_minus_1 >> 2) & 0x07));
    raw[2] = static_cast<uint8_t>(((total_minus_1 & 0x03) << 6) | (reserved & 0x3F));
    raw[3] = plsCRC8(raw, 3);
    std::vector<uint8_t> bits(raw, raw + 4);
    bits.insert(bits.end(), raw, raw + 4);          // second copy
    return bits;
}

bool legacyAccepts(const std::vector<uint8_t>& bits) {
    PLSBlock p;
    return decodePLS(bits, p);
}

PLSBlock valid(Modulation m, FECRate f, bool vcm = false, uint8_t slot = 0,
               uint8_t total = 1) {
    PLSBlock p = makePLS(m, f, vcm, slot, total);
    p.valid = true;
    return p;
}

void testFieldValidity() {
    std::printf("\n=== 4. Field validity: what a transmitter can send ===\n");

    // The reference block is accepted; each variant below breaks one rule.
    check(legacyAccepts(rawBlock(1, 3, 0, 0, 0, 0)),
          "a uniform QPSK 1/2 block (slot 0 of 1, reserved zero) is accepted");

    int reserved_rejected = 0;
    for (unsigned bit = 0; bit < 6; ++bit)
        if (!legacyAccepts(rawBlock(1, 3, 0, 0, 0, 1u << bit))) ++reserved_rejected;
    check(reserved_rejected == 6,
          "a set bit in any one of the six reserved bits is rejected");

    check(!legacyAccepts(rawBlock(1, 3, 1, 3, 2, 0)),
          "VCM with vcm_slot (3) >= vcm_total (3) is rejected");
    check(legacyAccepts(rawBlock(1, 3, 1, 31, 31, 0)),
          "VCM slot 31 of 32 is accepted");
    check(!legacyAccepts(rawBlock(1, 3, 0, 1, 1, 0)),
          "uniform link with slot 1 of 2 is rejected");
    check(!legacyAccepts(rawBlock(1, 3, 0, 0, 3, 0)),
          "uniform link with 4 slots is rejected");
    check(!legacyAccepts(rawBlock(1, 3, 1, 0, 0, 0)),
          "VCM flag with a single slot is rejected");
    check(!legacyAccepts(rawBlock(7, 3, 0, 0, 0, 0)),
          "modulation field 7 (outside the enum) is rejected");
    int fec_rejected = 0;
    for (unsigned f = 11; f < 16; ++f)
        if (!legacyAccepts(rawBlock(1, f, 0, 0, 0, 0))) ++fec_rejected;
    check(fec_rejected == 5, "rate fields 11..15 are rejected");

    // The same rules on a PLSBlock (what the detector is fed).
    check(plsFieldsValid(valid(Modulation::QAM64, FECRate::Rate_3_4)),
          "plsFieldsValid: uniform block accepted");
    check(!plsFieldsValid(valid(Modulation::QPSK, FECRate::Rate_1_2, true, 0, 0)),
          "plsFieldsValid: vcm_total 0 rejected");
    check(!plsFieldsValid(valid(Modulation::QPSK, FECRate::Rate_1_2, true, 0, 33)),
          "plsFieldsValid: vcm_total 33 rejected");
    check(!plsFieldsValid(valid(Modulation::QPSK, FECRate::Rate_1_2, true, 4, 4)),
          "plsFieldsValid: vcm_slot == vcm_total rejected");
    PLSBlock bad_mod = valid(Modulation::QPSK, FECRate::Rate_1_2);
    bad_mod.modulation = static_cast<Modulation>(9);
    check(!plsFieldsValid(bad_mod), "plsFieldsValid: modulation 9 rejected");
    PLSBlock bad_fec = valid(Modulation::QPSK, FECRate::Rate_1_2);
    bad_fec.fec_rate = FECRate::None;
    check(!plsFieldsValid(bad_fec), "plsFieldsValid: FECRate::None rejected");

    // Nothing the transmitter sends may be rejected: every uniform modcod,
    // and every slot of every superframe length, through the coded path.
    int sent = 0, lost = 0;
    auto roundTrip = [&](const PLSBlock& tx) {
        std::vector<uint8_t> coded;
        encodePLSCoded(tx, coded);
        std::vector<float> soft(coded.size());
        for (size_t i = 0; i < coded.size(); ++i) soft[i] = coded[i] ? -1.f : 1.f;
        PLSBlock rx;
        ++sent;
        if (!decodePLSSoft(soft, rx) || rx.modulation != tx.modulation ||
            rx.fec_rate != tx.fec_rate || rx.vcm_active != tx.vcm_active ||
            rx.vcm_slot != tx.vcm_slot || rx.vcm_total != tx.vcm_total)
            ++lost;
    };
    for (unsigned m = 0; m <= 6; ++m)
        for (unsigned f = 0; f <= 10; ++f)
            roundTrip(valid(static_cast<Modulation>(m), static_cast<FECRate>(f)));
    for (unsigned total = 2; total <= 32; ++total)
        for (unsigned slot = 0; slot < total; ++slot)
            roundTrip(valid(Modulation::QAM16, FECRate::Rate_2_5, true,
                            static_cast<uint8_t>(slot), static_cast<uint8_t>(total)));
    char b[120];
    std::snprintf(b, sizeof(b),
                  "every block the transmitter can send round-trips (%d sent, %d lost)",
                  sent, lost);
    check(lost == 0, b);

    // The transmitter's reserved bits: the encoder's raw bytes carry zeros.
    std::vector<uint8_t> enc;
    encodePLS(valid(Modulation::QAM4096, FECRate::Rate_9_10, true, 31, 32), enc);
    check(enc.size() == 8 && (enc[2] & 0x3F) == 0 && (enc[6] & 0x3F) == 0,
          "the encoder sends zeros in the reserved bits");
}

// Pure noise through the real decoder: how often is a block accepted?
void testFalseAccept() {
    std::printf("\n=== 5. False-accept rate on pure noise ===\n");
    constexpr int N = 2000000;
    std::mt19937 rng(0xFA15Eu);
    std::normal_distribution<float> g(0.f, 1.f);
    std::vector<float> soft(PLS_CODED_BITS);
    int accepted = 0, with_vcm = 0;
    for (int i = 0; i < N; ++i) {
        for (auto& s : soft) s = g(rng);
        PLSBlock p;
        if (decodePLSSoft(soft, p)) {
            ++accepted;
            if (p.vcm_active) ++with_vcm;
        }
    }
    const double rate = static_cast<double>(accepted) / N;
    // Expected: 1/256 (CRC) * 7/8 (modulation) * 11/16 (rate) * 1/64
    // (reserved) * [1/2 (uniform: slot 0 and 1 slot, 1/1024) + 1/2 (VCM:
    // two or more slots, slot < total, about 0.24 overall)].
    const double expected = (1.0 / 256) * (7.0 / 8) * (11.0 / 16) * (1.0 / 64) *
                            (0.5 / 1024 + 0.5 * 0.4805);
    std::printf("   %d random soft vectors: %d accepted (%d with the VCM bit), "
                "rate %.2e = 1 in %.0f; expected %.2e = 1 in %.0f\n",
                N, accepted, with_vcm, rate, rate > 0 ? 1.0 / rate : 0.0,
                expected, 1.0 / expected);
    std::printf("   (before the checks: CRC-8 and the range checks alone "
                "accepted about 1 in 400)\n");
    char b[160];
    std::snprintf(b, sizeof(b),
                  "noise acceptance below 1 in 20,000 (%d of %d), "
                  "more than 50 times better than 1 in 400", accepted, N);
    check(accepted * 20000LL < static_cast<long long>(N), b);
}

void testDetector() {
    std::printf("\n=== 6. ModCodDetector: slow state only ===\n");
    ModCodDetector det(2);
    const PLSBlock base = valid(Modulation::QPSK, FECRate::Rate_1_2);
    for (int i = 0; i < 5; ++i) det.feed(base);
    check(det.currentModulation() == Modulation::QPSK && !det.vcmActive(),
          "five uniform QPSK 1/2 blocks: modcod QPSK 1/2, no VCM");

    // Garbage that passes the CRC with the VCM bit set must not reconfigure.
    PLSBlock junk = valid(Modulation::QAM64, FECRate::Rate_3_4, true, 9, 4);
    check(!det.feed(junk) && det.currentModulation() == Modulation::QPSK &&
              !det.vcmActive(),
          "VCM-flagged block with slot 9 of 4 is ignored (no switch, no VCM state)");
    junk = valid(Modulation::QAM64, FECRate::Rate_3_4, true, 0, 0);
    check(!det.feed(junk) && det.currentModulation() == Modulation::QPSK,
          "block with vcm_total 0 is ignored");
    junk = valid(Modulation::QAM64, FECRate::Rate_3_4, false, 3, 7);
    check(!det.feed(junk) && det.confirmationCount() == 0,
          "uniform block with slot fields set is ignored (no confirmation count)");

    // Uniform change: still needs two matching blocks for the slow state.
    const PLSBlock next = valid(Modulation::QAM16, FECRate::Rate_1_2);
    const bool first = det.feed(next);
    const bool second = det.feed(next);
    check(!first && second && det.currentModulation() == Modulation::QAM16,
          "a genuine uniform change is confirmed by the second block");

    // reset() returns to the initial state: the next block initialises.
    det.reset();
    check(det.feed(base) && det.currentModulation() == Modulation::QPSK &&
              det.confirmationCount() == det.confirmationThreshold(),
          "after reset() the first block initialises the detector");
}

void testFrameModcodTracker() {
    std::printf("\n=== 7. FrameModcodTracker: the PLS cuts its own frame ===\n");
    using T = FrameModcodTracker;
    const PLSBlock qpsk  = valid(Modulation::QPSK,  FECRate::Rate_1_2);
    const PLSBlock qam16 = valid(Modulation::QAM16, FECRate::Rate_1_2);
    const PLSBlock qam64 = valid(Modulation::QAM64, FECRate::Rate_3_4);

    {   // first frame of a change is cut with the NEW modcod, no confirmation
        T t; t.reset(Modulation::QPSK, FECRate::Rate_1_2);
        const auto d = t.beginFrame(&qam16);
        check(d.mod == Modulation::QAM16 && d.fec == FECRate::Rate_1_2 && !d.revert,
              "the first frame announcing 16-QAM 1/2 is cut as 16-QAM 1/2");
        t.endFrame(true);
        check(t.goodModulation() == Modulation::QAM16 && !t.onTrial(),
              "an accepted frame makes its modcod the last good one");
    }
    {   // rate change that changes n (1/2 -> 2/5) is the same path
        T t; t.reset(Modulation::QPSK, FECRate::Rate_1_2);
        const PLSBlock r25 = valid(Modulation::QPSK, FECRate::Rate_2_5);
        const auto d = t.beginFrame(&r25);
        check(d.mod == Modulation::QPSK && d.fec == FECRate::Rate_2_5 && !d.revert,
              "a rate change (1/2 -> 2/5) is applied to the frame that announces it");
    }
    {   // a lost PLS keeps the previous modcod
        T t; t.reset(Modulation::QPSK, FECRate::Rate_1_2);
        t.beginFrame(&qam16); t.endFrame(true);
        const auto d = t.beginFrame(nullptr);
        check(d.mod == Modulation::QAM16 && !d.revert,
              "a frame whose PLS failed keeps the previous modcod");
        PLSBlock invalid = valid(Modulation::QAM64, FECRate::Rate_3_4, true, 0, 0);
        const auto d2 = t.beginFrame(&invalid);
        check(d2.mod == Modulation::QAM16 && !d2.revert,
              "a block no transmitter sends counts as a failed PLS");
    }
    {   // trial lost, next PLS does not follow: back to the last good modcod
        T t; t.reset(Modulation::QPSK, FECRate::Rate_1_2);
        t.beginFrame(&qpsk); t.endFrame(true);
        t.beginFrame(&qam64);
        t.endFrame(false);
        check(t.trialFailed(), "a lost frame under a new modcod is flagged");
        const auto d = t.beginFrame(&qam16);
        check(d.revert && d.mod == Modulation::QPSK && d.fec == FECRate::Rate_1_2,
              "a disagreeing next PLS reverts to the last modcod that delivered a frame");
        const auto d2 = t.beginFrame(&qpsk);
        check(!d2.revert && d2.mod == Modulation::QPSK,
              "after a revert the re-read PLS is taken normally");
    }
    {   // trial lost, next PLS agrees: confirmed
        T t; t.reset(Modulation::QPSK, FECRate::Rate_1_2);
        t.beginFrame(&qam64); t.endFrame(false);
        const auto d = t.beginFrame(&qam64);
        check(!d.revert && d.mod == Modulation::QAM64 &&
                  t.goodModulation() == Modulation::QAM64 && !t.trialFailed(),
              "an agreeing next PLS confirms a change whose frame was lost to noise");
    }
    {   // trial lost, next PLS lost: undecided, nothing changes
        T t; t.reset(Modulation::QPSK, FECRate::Rate_1_2);
        t.beginFrame(&qam64); t.endFrame(false);
        const auto d = t.beginFrame(nullptr);
        check(!d.revert && d.mod == Modulation::QAM64 && t.trialFailed(),
              "a lost next PLS decides nothing: the modcod stays, the trial stays open");
    }
    {   // a lost frame at the good modcod is not a trial
        T t; t.reset(Modulation::QPSK, FECRate::Rate_1_2);
        t.beginFrame(&qpsk); t.endFrame(false);
        const auto d = t.beginFrame(&qam16);
        check(!t.trialFailed() && !d.revert && d.mod == Modulation::QAM16,
              "a lost frame at an established modcod does not block the next change");
    }
    {   // VCM: the next slot of the same superframe agrees whatever its modcod
        T t; t.reset(Modulation::QPSK, FECRate::Rate_1_2);
        const PLSBlock s0 = valid(Modulation::QPSK,  FECRate::Rate_1_2, true, 0, 4);
        const PLSBlock s2 = valid(Modulation::QAM64, FECRate::Rate_3_4, true, 2, 4);
        const PLSBlock s3 = valid(Modulation::QAM64, FECRate::Rate_3_4, true, 3, 4);
        t.beginFrame(&s0); t.endFrame(true);
        t.beginFrame(&s2);          // slot 2 (QAM64) is lost to noise
        t.endFrame(false);
        const auto d = t.beginFrame(&s3);
        check(!d.revert && d.mod == Modulation::QAM64,
              "VCM: slot 3 after a lost slot 2 agrees by slot order (same modcod)");
        t.endFrame(true);
        // and a modcod change in slot order: slot 1 follows slot 0
        T u; u.reset(Modulation::QPSK, FECRate::Rate_1_2);
        const PLSBlock a = valid(Modulation::QAM64, FECRate::Rate_3_4, true, 1, 4);
        const PLSBlock c = valid(Modulation::QPSK,  FECRate::Rate_1_2, true, 2, 4);
        u.beginFrame(&s0); u.endFrame(true);
        u.beginFrame(&a); u.endFrame(false);
        const auto e = u.beginFrame(&c);
        check(!e.revert && e.mod == Modulation::QPSK && u.goodModulation() == Modulation::QAM64,
              "VCM: the next slot with a different modcod still agrees by slot order");
    }
}

} // anonymous

int main() {
    // -------------------------------------------------------------------
    // 1. Clean round-trip — every ModCod (and a VCM case)
    // -------------------------------------------------------------------
    std::printf("=== 1. Coded PLS round-trip (no noise) ===\n");
    int rt_fail = 0;
    for (auto m : kMods) {
        for (auto f : kRates) {
            PLSBlock tx = makePLS(m, f, true, 2, 4);
            std::vector<uint8_t> coded;
            encodePLSCoded(tx, coded);
            if (coded.size() != PLS_CODED_BITS) { ++rt_fail; continue; }
            std::vector<float> soft(coded.size());
            for (size_t i = 0; i < coded.size(); ++i)
                soft[i] = coded[i] ? -1.f : 1.f;
            PLSBlock rx;
            if (!decodePLSSoft(soft, rx) || rx.modulation != m ||
                rx.fec_rate != f || rx.vcm_slot != 2 || rx.vcm_total != 4)
                ++rt_fail;
        }
    }
    char rt[80];
    std::snprintf(rt, sizeof(rt), "all ModCods round-trip clean (%d failures)", rt_fail);
    check(rt_fail == 0, rt);

    // -------------------------------------------------------------------
    // 2. AWGN: coded codec decodes where legacy fails
    // -------------------------------------------------------------------
    std::printf("\n=== 2. AWGN success rate: legacy vs RM-coded ===\n");
    const int N = 600;
    double esno_pts[] = { 0.0, 2.0, 3.0, 4.0, 6.0 };
    std::printf("   Es/N0    legacy   RM(1cpy)  RM(2cpy)\n");
    for (double es : esno_pts) {
        double L  = successRate(0, 1, es, N);
        double C1 = successRate(1, 1, es, N);
        double C2 = successRate(1, 2, es, N);
        std::printf("   %4.1f dB   %5.1f%%   %5.1f%%    %5.1f%%\n",
                    es, 100*L, 100*C1, 100*C2);
    }

    // Hard assertions at a representative cliff point.
    double L3  = successRate(0, 1, 3.0, N);
    double C1_3 = successRate(1, 1, 3.0, N);
    double C2_3 = successRate(1, 2, 3.0, N);
    char m1[140];
    std::snprintf(m1, sizeof(m1),
        "@3 dB: RM 1-copy (%.0f%%) far exceeds legacy (%.0f%%)", 100*C1_3, 100*L3);
    check(C1_3 > L3 + 0.25 && C1_3 > 0.80, m1);

    char m2[140];
    std::snprintf(m2, sizeof(m2),
        "@3 dB: soft-combining 2 copies (%.0f%%) >= 1 copy (%.0f%%)",
        100*C2_3, 100*C1_3);
    check(C2_3 >= C1_3 - 0.02, m2);

    double C1_0 = successRate(1, 1, 0.0, N), L0 = successRate(0, 1, 0.0, N);
    double C2_0 = successRate(1, 2, 0.0, N);
    char m3[160];
    std::snprintf(m3, sizeof(m3),
        "@0 dB (deep cliff): legacy collapses (%.0f%%); combining helps (1cpy %.0f%% -> 2cpy %.0f%%)",
        100*L0, 100*C1_0, 100*C2_0);
    check(C2_0 > C1_0 && C2_0 > L0, m3);

    // -------------------------------------------------------------------
    // 3. Full OFDM TX→RX (the engine path): genuine BPSK PLS decodes at any
    //    data modcod — including QAM256, where the old real-sign demap of a
    //    data-modulated PLS produced garbage.
    // -------------------------------------------------------------------
    std::printf("\n=== 3. OFDM PLS round-trip (genuine BPSK, any data modcod) ===\n");
    struct OC { Modulation m; FECRate f; const char* name; };
    OC ocs[] = {
        { Modulation::BPSK,   FECRate::Rate_1_2,  "BPSK"   },
        { Modulation::QPSK,   FECRate::Rate_2_3,  "QPSK"   },
        { Modulation::QAM256, FECRate::Rate_9_10, "QAM256" },
    };
    int clean_fail = 0;
    for (auto& o : ocs) {
        bool ok = ofdmPlsRoundTrip(o.m, o.f, 256, /*clean*/ -1.f, 0);
        std::printf("   data=%-6s FFT256 clean: PLS decode %s\n",
                    o.name, ok ? "OK" : "FAIL");
        if (!ok) ++clean_fail;
    }
    check(clean_fail == 0,
          "coded PLS round-trips through OFDM at BPSK/QPSK/QAM256 data modcods");

    // Noisy channel: PLS still decodes at a low SNR (QAM256 data tier).
    int noisy_ok = 0;
    for (int s = 0; s < 10; ++s)
        if (ofdmPlsRoundTrip(Modulation::QAM256, FECRate::Rate_9_10, 256, 3.0f,
                             0x1000u + static_cast<uint32_t>(s)))
            ++noisy_ok;
    char mo[120];
    std::snprintf(mo, sizeof(mo),
                  "coded PLS survives a noisy channel (3 dB): %d/10 decodes", noisy_ok);
    check(noisy_ok >= 9, mo);

    testFieldValidity();
    testFalseAccept();
    testDetector();
    testFrameModcodTracker();

    std::printf("\n%s (%d failure%s)\n",
                g_fails == 0 ? "ALL PASS" : "FAILURES",
                g_fails, g_fails == 1 ? "" : "s");
    return g_fails == 0 ? 0 : 1;
}
