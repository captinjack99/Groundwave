/**
 * @file ldpc_lowrate_test.cpp
 * @brief The LowRate LDPC codes (rates 1/4, 1/3, 2/5 at the Short block),
 *        the measured min-sum normalization table, and the guarantee that
 *        the existing Legacy and Protograph matrices did not change.
 *
 * For every LowRate code: dimensions, k a multiple of 8, H c = 0 on random
 * codewords (punctured positions rebuilt from the information bits), no
 * 4-cycles, at most one degree-1 variable node, the punctured-length
 * semantics of codewordBits(), a noiseless round trip, the decoder's
 * normalization, and a fixed-seed frame-error gate on BPSK/AWGN.
 *
 * The noise comes from std::normal_distribution with fixed seeds, whose output
 * differs between standard libraries: the error counts quoted in comments are
 * for the MSVC library, and every gate keeps a margin of about ten times the
 * measured rate so that another library's realization passes too.
 *
 * Exits non-zero if any check fails.
 */
#include "ldpc.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <vector>

using namespace gw;

namespace {

int g_fails = 0;
void check(bool ok, const char* msg) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", msg);
    if (!ok) ++g_fails;
}

inline bool getBit(const uint8_t* d, size_t i) {
    return (d[i >> 3] >> (7 - (i & 7))) & 1;
}

uint64_t fnv(uint64_t h, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        h ^= (v >> (8 * i)) & 0xFFu;
        h *= 1099511628211ull;
    }
    return h;
}

// FNV-1a 64 over n, k, m, q and every check row's variable list in stored
// order, recorded from the matrices of commit b7c58ff (before the LowRate
// construction existed). construction 0 = Legacy, 1 = Protograph;
// block 0 = Short, 1 = Normal; rate = FECRate index.
struct MatrixHash { int construction, block, rate; uint64_t hash; };
const MatrixHash kBaseline[] = {
    {0, 0, 0, 0xb4a5399560ceb638ull},  // Legacy     Short  1/4  n=2160 k=540
    {0, 0, 1, 0x08144fcdd4684b01ull},  // Legacy     Short  1/3  n=2160 k=720
    {0, 0, 2, 0xfd8882dc323b1672ull},  // Legacy     Short  2/5  n=2250 k=900
    {0, 0, 3, 0x0eac3467bb7d9db4ull},  // Legacy     Short  1/2  n=2160 k=1080
    {0, 0, 4, 0x52f602f9f1845e66ull},  // Legacy     Short  3/5  n=2250 k=1350
    {0, 0, 5, 0xaab091e61bf18bf5ull},  // Legacy     Short  2/3  n=2160 k=1440
    {0, 0, 6, 0x4a10b41cba35cab0ull},  // Legacy     Short  3/4  n=2160 k=1620
    {0, 0, 7, 0xecf8cfebd3255796ull},  // Legacy     Short  4/5  n=2250 k=1800
    {0, 0, 8, 0x0dda4230dd074352ull},  // Legacy     Short  5/6  n=2160 k=1800
    {0, 0, 9, 0xb75bb10492ccf9b4ull},  // Legacy     Short  8/9  n=2430 k=2160
    {0, 0, 10, 0x12a654c024d6b04bull},  // Legacy     Short  9/10 n=2700 k=2430
    {0, 1, 0, 0xe24729b3da38f028ull},  // Legacy     Normal 1/4  n=8640 k=2160
    {0, 1, 1, 0x756a487cadebe23cull},  // Legacy     Normal 1/3  n=8640 k=2880
    {0, 1, 2, 0xb36592a450561710ull},  // Legacy     Normal 2/5  n=9000 k=3600
    {0, 1, 3, 0x4c0aefc04b74d8abull},  // Legacy     Normal 1/2  n=8640 k=4320
    {0, 1, 4, 0xb9c7afbf36382ec0ull},  // Legacy     Normal 3/5  n=9000 k=5400
    {0, 1, 5, 0x2e062fd2cdbd907cull},  // Legacy     Normal 2/3  n=8640 k=5760
    {0, 1, 6, 0x1cf76d5f1acdf7b8ull},  // Legacy     Normal 3/4  n=8640 k=6480
    {0, 1, 7, 0x496acd9b8fab3348ull},  // Legacy     Normal 4/5  n=9000 k=7200
    {0, 1, 8, 0x0faeaf91c436dbb8ull},  // Legacy     Normal 5/6  n=8640 k=7200
    {0, 1, 9, 0x54349fe0dfaa3dc8ull},  // Legacy     Normal 8/9  n=9720 k=8640
    {0, 1, 10, 0x36c2d368c5a28861ull},  // Legacy     Normal 9/10 n=10800 k=9720
    {1, 0, 0, 0x0a3f717dea5d6890ull},  // Protograph Short  1/4  n=2160 k=540
    {1, 0, 1, 0xf77917c9738d6a6dull},  // Protograph Short  1/3  n=2160 k=720
    {1, 0, 2, 0x2a69735e21d1720aull},  // Protograph Short  2/5  n=2250 k=900
    {1, 0, 3, 0x31018a35cf1f883cull},  // Protograph Short  1/2  n=2160 k=1080
    {1, 0, 4, 0x20ef661e9dfe860eull},  // Protograph Short  3/5  n=2250 k=1350
    {1, 0, 5, 0xf949392ad90ce1e9ull},  // Protograph Short  2/3  n=2160 k=1440
    {1, 0, 6, 0x05636d1555d3b258ull},  // Protograph Short  3/4  n=2160 k=1620
    {1, 0, 7, 0xa1fc7ec2b3e3c054ull},  // Protograph Short  4/5  n=2250 k=1800
    {1, 0, 8, 0x6fcf353f79e029a6ull},  // Protograph Short  5/6  n=2160 k=1800
    {1, 0, 9, 0xe52745c4ae1072b8ull},  // Protograph Short  8/9  n=2430 k=2160
    {1, 0, 10, 0x7e2cd7fd389f88baull},  // Protograph Short  9/10 n=2700 k=2430
    {1, 1, 0, 0xe06649e73369e230ull},  // Protograph Normal 1/4  n=8640 k=2160
    {1, 1, 1, 0x16e4c91a6e777d04ull},  // Protograph Normal 1/3  n=8640 k=2880
    {1, 1, 2, 0xbdc19dcb9801b0c0ull},  // Protograph Normal 2/5  n=9000 k=3600
    {1, 1, 3, 0x4424ec80c242460bull},  // Protograph Normal 1/2  n=8640 k=4320
    {1, 1, 4, 0x2b548a8a628d1588ull},  // Protograph Normal 3/5  n=9000 k=5400
    {1, 1, 5, 0x5fb2afe22694521cull},  // Protograph Normal 2/3  n=8640 k=5760
    {1, 1, 6, 0x60cc5cb6a256df38ull},  // Protograph Normal 3/4  n=8640 k=6480
    {1, 1, 7, 0x35f13bce28e0338bull},  // Protograph Normal 4/5  n=9000 k=7200
    {1, 1, 8, 0xb2e4cb8e3f59b6f3ull},  // Protograph Normal 5/6  n=8640 k=7200
    {1, 1, 9, 0x424d6c43ab29bcc3ull},  // Protograph Normal 8/9  n=9720 k=8640
    {1, 1, 10, 0x49f02c12d027f046ull},  // Protograph Normal 9/10 n=10800 k=9720
};

struct LowRateSpec {
    FECRate rate;
    const char* name;
    size_t n, k, punctured;
    float  norm;        // ldpcRecommendedNormalization() for this code
    double gate_ebn0;   // Eb/N0 of the frame-error gate
    int    gate_frames;
    int    gate_max_errors;
};

// Gate points: see the comment above main().
const LowRateSpec kSpecs[] = {
    {FECRate::Rate_1_4, "1/4", 2112, 528, 0,  0.85f, 1.5, 500, 5},
    {FECRate::Rate_1_3, "1/3", 2240, 720, 80, 0.90f, 1.5, 500, 5},
    {FECRate::Rate_2_5, "2/5", 2288, 880, 88, 0.85f, 1.5, 500, 5},
};

bool runCode(const LowRateSpec& s) {
    std::printf("LowRate %s\n", s.name);
    const int fails0 = g_fails;
    char msg[256];

    check(hasLowRateLDPC(s.rate, LDPCBlockSize::Short), "hasLowRateLDPC(Short)");
    check(!hasLowRateLDPC(s.rate, LDPCBlockSize::Normal), "no LowRate code at Normal");

    auto H = buildLDPCMatrix(s.rate, LDPCBlockSize::Short, LDPCConstruction::LowRate);
    std::snprintf(msg, sizeof msg, "dimensions n=%zu k=%zu punctured=%zu (want %zu %zu %zu)",
                  H->n, H->k, H->punctured, s.n, s.k, s.punctured);
    check(H->n == s.n && H->k == s.k && H->punctured == s.punctured &&
          H->m == H->n - H->k, msg);
    check(H->k % 8 == 0, "k is a multiple of 8");
    check(countLDPCShortCycles(*H) == 0, "no 4-cycles (girth >= 6)");

    size_t deg1 = 0;
    for (const auto& c : H->cols) if (c.size() == 1) ++deg1;
    std::snprintf(msg, sizeof msg, "degree-1 variable nodes: %zu (at most 1)", deg1);
    check(deg1 <= 1, msg);

    LDPCEncoder enc(s.rate, LDPCBlockSize::Short, LDPCConstruction::LowRate);
    LDPCDecoder dec(s.rate, LDPCBlockSize::Short, 25, LDPCConstruction::LowRate);
    check(enc.codewordBits() == s.n - s.punctured && dec.codewordBits() == s.n - s.punctured,
          "codewordBits() is the transmitted length n - punctured");
    check(enc.codewordBytes() == (s.n - s.punctured + 7) / 8, "codewordBytes() covers the transmitted bits");
    check(enc.payloadBytes() == s.k / 8 && dec.payloadBytes() == s.k / 8, "payloadBytes() is k/8");
    check(std::fabs(dec.normalization() - s.norm) < 1e-6f, "LowRate decoder uses the code's normalization");
    check(std::fabs(ldpcRecommendedNormalization(s.rate, LDPCBlockSize::Short,
                                                  LDPCConstruction::LowRate) - s.norm) < 1e-6f,
          "ldpcRecommendedNormalization(LowRate)");
    check(!enc.zeroTail() && !dec.knownZeroTail(), "zero-tail options default off");

    // H c = 0: the codeword is the punctured information bits (sent nowhere,
    // equal to info bits [0, punctured)) followed by the transmitted bits.
    std::mt19937 rng(0x10a7u + static_cast<unsigned>(s.rate));
    std::vector<uint8_t> info(enc.infoBytes()), cw(enc.codewordBytes()), out(enc.infoBytes());
    std::vector<uint8_t> full(s.n);
    bool hc_ok = true, rt_ok = true;
    std::vector<float> llr(enc.codewordBits());
    for (int t = 0; t < 20; ++t) {
        for (auto& b : info) b = static_cast<uint8_t>(rng() & 0xFFu);
        enc.encode(info.data(), cw.data());
        for (size_t i = 0; i < s.punctured; ++i) full[i] = getBit(info.data(), i) ? 1 : 0;
        for (size_t i = 0; i < enc.codewordBits(); ++i)
            full[s.punctured + i] = getBit(cw.data(), i) ? 1 : 0;
        for (size_t i = 0; i < s.k && hc_ok; ++i)
            if (i >= s.punctured && full[i] != (getBit(info.data(), i) ? 1 : 0)) hc_ok = false;
        for (const auto& row : H->rows) {
            unsigned x = 0;
            for (uint32_t v : row) x ^= full[v];
            if (x != 0) { hc_ok = false; break; }
        }
        for (size_t i = 0; i < llr.size(); ++i) llr[i] = getBit(cw.data(), i) ? -20.f : 20.f;
        std::memset(out.data(), 0, out.size());
        const auto r = dec.decode(llr.data(), out.data());
        if (!r.converged || std::memcmp(out.data(), info.data(), enc.payloadBytes()) != 0)
            rt_ok = false;
    }
    check(hc_ok, "H c = 0 and systematic on 20 random codewords");
    check(rt_ok, "noiseless round trip on 20 random codewords");

    // Fixed-seed BPSK/AWGN gate. Eb/N0 = Es/N0 - 10 log10(k / transmitted).
    const size_t nt = enc.codewordBits();
    const double R = double(s.k) / double(nt);
    const double sigma = std::sqrt(1.0 / (2.0 * R * std::pow(10.0, s.gate_ebn0 / 10.0)));
    std::mt19937_64 nrng(0xfe7u + static_cast<unsigned>(s.rate));
    std::normal_distribution<double> g(0.0, 1.0);
    int errors = 0;
    for (int f = 0; f < s.gate_frames; ++f) {
        for (auto& b : info) b = static_cast<uint8_t>(nrng() & 0xFFu);
        enc.encode(info.data(), cw.data());
        for (size_t i = 0; i < nt; ++i) {
            const double x = (getBit(cw.data(), i) ? -1.0 : 1.0) + sigma * g(nrng);
            llr[i] = static_cast<float>(2.0 * x / (sigma * sigma));
        }
        dec.decode(llr.data(), out.data());
        if (std::memcmp(out.data(), info.data(), enc.payloadBytes()) != 0) ++errors;
    }
    std::snprintf(msg, sizeof msg, "FER gate at Eb/N0 %.2f dB: %d/%d frame errors (at most %d)",
                  s.gate_ebn0, errors, s.gate_frames, s.gate_max_errors);
    check(errors <= s.gate_max_errors, msg);
    return g_fails == fails0;
}

} // namespace

// Gate points. FER measured with the probe lowrate_sim (same convention,
// library decoder, 25 iterations, at least 100 frame errors or 20,000
// frames a point): at Eb/N0 1.5 dB the
// codes measured FER 8.5e-4 (1/4), 1.0e-4 (1/3) and 1.2e-3 (2/5) in one
// run and 7.1e-4, 3.5e-4 and 1.7e-3 in a second (other noise seed), and FER
// 1e-2 at 1.21, 1.13 and 1.21 dB. The gate allows 5 errors in 500 frames
// (FER 1e-2), about ten times the measured rate, so it trips only if a
// code or the decoder loses roughly 0.3 dB.
int main() {
    std::printf("LDPC LowRate construction\n");

    for (const auto& s : kSpecs) runCode(s);

    std::printf("LowRate undefined elsewhere\n");
    {
        bool threw = false;
        try { (void)buildLDPCMatrix(FECRate::Rate_1_2, LDPCBlockSize::Short, LDPCConstruction::LowRate); }
        catch (const std::invalid_argument&) { threw = true; }
        check(threw, "LowRate at rate 1/2 throws std::invalid_argument");
        threw = false;
        try { (void)buildLDPCMatrix(FECRate::Rate_1_4, LDPCBlockSize::Normal, LDPCConstruction::LowRate); }
        catch (const std::invalid_argument&) { threw = true; }
        check(threw, "LowRate at the Normal block throws std::invalid_argument");
    }

    std::printf("Recommended normalization and constructor defaults\n");
    {
        const FECRate prot[] = {FECRate::Rate_1_4, FECRate::Rate_1_3, FECRate::Rate_2_5,
                                FECRate::Rate_1_2, FECRate::Rate_3_5, FECRate::Rate_2_3,
                                FECRate::Rate_3_4, FECRate::Rate_4_5, FECRate::Rate_5_6,
                                FECRate::Rate_8_9, FECRate::Rate_9_10};
        const float want[] = {0.95f, 0.90f, 0.90f, 0.85f, 0.75f, 0.75f,
                              0.75f, 0.75f, 0.75f, 0.75f, 0.75f};
        bool ok = true, ok_other = true;
        for (size_t i = 0; i < 11; ++i) {
            if (std::fabs(ldpcRecommendedNormalization(prot[i], LDPCBlockSize::Short,
                                                       LDPCConstruction::Protograph) - want[i]) > 1e-6f)
                ok = false;
            if (std::fabs(ldpcRecommendedNormalization(prot[i], LDPCBlockSize::Normal,
                                                       LDPCConstruction::Protograph) - 0.75f) > 1e-6f ||
                std::fabs(ldpcRecommendedNormalization(prot[i], LDPCBlockSize::Short,
                                                       LDPCConstruction::Legacy) - 0.75f) > 1e-6f)
                ok_other = false;
        }
        check(ok, "ldpcRecommendedNormalization(Protograph, Short) table");
        check(ok_other, "ldpcRecommendedNormalization is 0.75 for Normal and Legacy");
        // Every decoder built from (rate, block, iterations, construction) starts at
        // the recommended factor (decided 2026-11-29); 0.75 is the default only where
        // the table says so.
        bool defaults_ok = true;
        for (size_t i = 0; i < 11; ++i) {
            LDPCDecoder d(prot[i], LDPCBlockSize::Short, 25);
            if (std::fabs(d.normalization() - want[i]) > 1e-6f) defaults_ok = false;
        }
        check(defaults_ok, "Protograph Short decoder starts at the recommended factor for every rate");
        LDPCDecoder d(FECRate::Rate_1_4, LDPCBlockSize::Short, 25);
        LDPCEncoder e(FECRate::Rate_1_4, LDPCBlockSize::Short);
        check(std::fabs(d.normalization() - 0.95f) < 1e-6f, "Protograph 1/4 decoder starts at 0.95");
        d.setNormalization(0.75f);
        check(std::fabs(d.normalization() - 0.75f) < 1e-6f, "setNormalization overrides the default");
        bool threw_norm = true;
        for (float bad : {0.f, -0.5f, std::nanf(""), std::numeric_limits<float>::infinity()}) {
            try { d.setNormalization(bad); threw_norm = false; }
            catch (const std::invalid_argument&) {}
        }
        check(threw_norm && std::fabs(d.normalization() - 0.75f) < 1e-6f,
              "setNormalization refuses 0, negative, NaN and infinite values");
        check(!d.knownZeroTail() && !e.zeroTail(), "setKnownZeroTail / setZeroTail default off");
        LDPCDecoder dl(FECRate::Rate_1_2, LDPCBlockSize::Short, 25, LDPCConstruction::Legacy);
        check(std::fabs(dl.normalization() - 0.75f) < 1e-6f, "Legacy decoder keeps 0.75");
        LDPCDecoder dn(FECRate::Rate_1_2, LDPCBlockSize::Normal, 25);
        check(std::fabs(dn.normalization() - 0.75f) < 1e-6f, "Normal-block decoder keeps 0.75");
        auto Hx = buildLDPCMatrix(FECRate::Rate_1_2, LDPCBlockSize::Short, LDPCConstruction::Protograph);
        LDPCDecoder dx(Hx, 25);
        check(std::fabs(dx.normalization() - 0.75f) < 1e-6f, "explicit-matrix decoder starts at 0.75");

        // An explicit matrix with an index out of range, or with rows and columns that
        // disagree, is refused instead of read out of bounds.
        auto Hbad = std::make_shared<LDPCMatrix>(*Hx);
        Hbad->rows[3][0] = static_cast<uint32_t>(Hbad->n + 5);
        bool threw_h = false;
        try { LDPCDecoder db(Hbad, 25); } catch (const std::invalid_argument&) { threw_h = true; }
        check(threw_h, "explicit matrix with a variable index out of range is refused");
        auto Hbad2 = std::make_shared<LDPCMatrix>(*Hx);
        Hbad2->cols[10].push_back(static_cast<uint32_t>(Hbad2->m + 1));
        threw_h = false;
        try { LDPCDecoder db(Hbad2, 25); } catch (const std::invalid_argument&) { threw_h = true; }
        check(threw_h, "explicit matrix with a check index out of range is refused");
        auto Hbad3 = std::make_shared<LDPCMatrix>(*Hx);
        {
            // Move one edge in rows only: cols no longer lists it.
            const uint32_t v = Hbad3->rows[7][0];
            Hbad3->rows[7][0] = (v + 1) % static_cast<uint32_t>(Hbad3->n);
        }
        threw_h = false;
        try { LDPCDecoder db(Hbad3, 25); } catch (const std::invalid_argument&) { threw_h = true; }
        check(threw_h, "explicit matrix whose rows and cols disagree is refused");
    }

    std::printf("Existing matrices unchanged (b7c58ff)\n");
    {
        int bad = 0, total = 0;
        for (const auto& b : kBaseline) {
            auto H = buildLDPCMatrix(static_cast<FECRate>(b.rate),
                                     b.block ? LDPCBlockSize::Normal : LDPCBlockSize::Short,
                                     b.construction ? LDPCConstruction::Protograph
                                                    : LDPCConstruction::Legacy);
            uint64_t h = 1469598103934665603ull;
            h = fnv(h, H->n); h = fnv(h, H->k); h = fnv(h, H->m); h = fnv(h, H->q);
            for (const auto& row : H->rows) {
                h = fnv(h, row.size());
                for (uint32_t v : row) h = fnv(h, v);
            }
            ++total;
            if (h != b.hash || H->punctured != 0) {
                ++bad;
                std::printf("    mismatch: construction %d block %d rate %d\n",
                            b.construction, b.block, b.rate);
            }
        }
        char msg[96];
        std::snprintf(msg, sizeof msg, "%d of %d matrix hashes match", total - bad, total);
        check(bad == 0 && total == 44, msg);
    }

    std::printf("LowRate matrices unchanged\n");
    {
        // Same hash as above, over the three LowRate matrices as built today (the
        // ones measured and chosen in the codes pass): a change to the lift order,
        // the PRNG or the protograph tables changes the code on air and fails here.
        struct LowHash { FECRate rate; uint64_t hash; };
        const LowHash lows[] = {
            {FECRate::Rate_1_4, 0xfe6800a449c8d895ull},
            {FECRate::Rate_1_3, 0x09160747774d1598ull},
            {FECRate::Rate_2_5, 0x2d9c25f7b617e043ull},
        };
        for (const auto& l : lows) {
            auto H = buildLDPCMatrix(l.rate, LDPCBlockSize::Short, LDPCConstruction::LowRate);
            uint64_t h = 1469598103934665603ull;
            h = fnv(h, H->n); h = fnv(h, H->k); h = fnv(h, H->m); h = fnv(h, H->q);
            h = fnv(h, H->punctured);
            for (const auto& row : H->rows) {
                h = fnv(h, row.size());
                for (uint32_t v : row) h = fnv(h, v);
            }
            char msg[96];
            std::snprintf(msg, sizeof msg, "LowRate matrix hash %016llx", static_cast<unsigned long long>(h));
            check(h == l.hash, msg);
        }
    }

    std::printf("\n%s (%d failure%s)\n", g_fails ? "FAILED" : "ALL PASSED",
                g_fails, g_fails == 1 ? "" : "s");
    return g_fails ? 1 : 0;
}
