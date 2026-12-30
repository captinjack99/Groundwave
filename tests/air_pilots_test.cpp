// air_pilots_test: the signs the pilots carry, the word code, the counter
// pattern, and the reads from them, against the plans every measurement was
// made on.
#include "air_pilots.hpp"
#include "link_modes.hpp"
#include "ofdm.hpp"
#include "types.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_fail = 0;
int g_checks = 0;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::printf("  FAIL: %s\n", what.c_str());
    }
}

void checkU32(const std::string& what, uint32_t got, uint32_t want) {
    char buf[200];
    std::snprintf(buf, sizeof buf, "%s: got %08X, want %08X", what.c_str(), got, want);
    check(got == want, buf);
}

// CRC-32 of a list as little-endian int32.
uint32_t crcInts(const std::vector<int>& v) {
    std::vector<uint8_t> b;
    for (int x : v) {
        const uint32_t u = static_cast<uint32_t>(x);
        for (int i = 0; i < 4; ++i) b.push_back(static_cast<uint8_t>(u >> (8 * i)));
    }
    return crc32(b.data(), b.size());
}

uint32_t crcInt8(const std::vector<int8_t>& v) {
    std::vector<uint8_t> b(v.size());
    for (size_t i = 0; i < v.size(); ++i) b[i] = static_cast<uint8_t>(v[i]);
    return crc32(b.data(), b.size());
}

std::string hexOf(const std::vector<uint8_t>& b) {
    static const char* d = "0123456789ABCDEF";
    std::string s;
    for (uint8_t x : b) { s += d[x >> 4]; s += d[x & 15]; }
    return s;
}

// -------------------------------------------------------------------------
// The plans
// -------------------------------------------------------------------------
OFDMParams mk(uint16_t fft, uint32_t fs, CyclicPrefix cp, uint32_t cps, float bw) {
    OFDMParams p;
    p.fft_size = fft;
    p.sample_rate = fs;
    p.cyclic_prefix = cp;
    p.cp_samples = cps;
    p.target_bw_hz = bw;
    p.modulation = Modulation::QPSK;
    return p;
}

OFDMParams ssbPlan() {   // two runs of 38
    OFDMParams p = mk(256, 8000, CyclicPrefix::CP_1_8, 32, 0.f);
    CarrierRun a; a.first_freq = -38; a.count = 38;
    CarrierRun b; b.first_freq = 1; b.count = 38;
    p.explicit_runs = {a, b};
    return p;
}

OFDMParams ssbOneRun() {   // the tests' ssbOfdm(): one run of 77
    OFDMParams p = mk(256, 8000, CyclicPrefix::CP_1_8, 0, 0.f);
    CarrierRun a; a.first_freq = -38; a.count = 77;
    p.explicit_runs = {a};
    return p;
}

struct Named { const char* name; OFDMParams p; };

std::vector<Named> refPlans() {
    return {{"FFT 64 at 12 kHz", mk(64, 12000, CyclicPrefix::CP_1_8, 8, 0.f)},
            {"SSB", ssbPlan()},
            {"FFT 128 at 24 kHz", mk(128, 24000, CyclicPrefix::CP_1_8, 16, 0.f)},
            {"FFT 256 at 48 kHz", mk(256, 48000, CyclicPrefix::CP_1_8, 0, 0.f)}};
}

std::shared_ptr<const AirPilotPlan> planOf(const OFDMParams& p) {
    auto q = std::make_shared<AirPilotPlan>();
    std::string why;
    if (!makeAirPilotPlan(p, *q, why)) {
        std::printf("  plan refused: %s\n", why.c_str());
        std::exit(2);
    }
    return q;
}

// -------------------------------------------------------------------------
// The pattern: pol against pilotPolarity; p on the reference plans
// -------------------------------------------------------------------------
void testPolarity() {
    std::printf("=== plan-seeded pattern ===\n");
    bool same = true;
    for (uint32_t s = 0; s < 256 && same; ++s)
        for (uint32_t k = 0; k < 256; ++k)
            if (airPilotPolarity(kPilotPolaritySeed, s, k) != pilotPolarity(s, k)) { same = false; break; }
    check(same, "pol(0x504C5459, s, k) equals pilotPolarity(s, k) for s, k < 256");

    const uint32_t measured_seed[4] = {0xCE7B2DE8u, 0x6C22A73Bu, 0x8AEA394Au, 0x2891B29Du};
    const uint32_t want_hash[4] = {0x3AD19682u, 0xC0D2A4B1u, 0x6023407Au, 0x6FD78CCCu};   // pinned: computed with air_pilots
    const std::vector<Named> plans = refPlans();
    for (size_t i = 0; i < plans.size(); ++i) {
        auto plan = planOf(plans[i].p);
        checkU32(std::string(plans[i].name) + " seed_p", plan->seed_p, measured_seed[i]);
        check(plan->from_table, std::string(plans[i].name) + " seeds from the table");
        std::vector<int> t;
        bool steady_ok = true;
        size_t steady = 0;
        for (size_t s = 0; s < plan->symbols; ++s)
            for (size_t k = 0; k < plan->pilots; ++k) {
                t.push_back(plan->patternSign(s, k));
                if (plan->group[k] < 0) { if (plan->patternSign(s, k) != 1) steady_ok = false; if (s == 0) ++steady; }
                else if (plan->patternSign(s, k) != airPilotPolarity(plan->seed_p, static_cast<uint32_t>(s), static_cast<uint32_t>(k))) steady_ok = false;
            }
        check(steady_ok, std::string(plans[i].name) + " p is +1 on steady pilots, pol elsewhere");
        check(steady == 2, std::string(plans[i].name) + " two steady pilots");
        const uint32_t h = crcInts(t);
        std::printf("  %s S x P table hash %08X (S %zu, P %zu)\n", plans[i].name, h, plan->symbols, plan->pilots);
        checkU32(std::string(plans[i].name) + " p table hash", h, want_hash[i]);
    }
}

// -------------------------------------------------------------------------
// The word code, its layout, and the version coset
// -------------------------------------------------------------------------
std::vector<uint8_t> codewordBytes(uint8_t m) {
    std::vector<uint8_t> out(10, 0);
    for (size_t j = 0; j < 80; ++j)
        if (airWordCodeBit(m, j)) out[j / 8] = static_cast<uint8_t>(out[j / 8] | (0x80u >> (j % 8)));
    return out;
}

void minDistance(const std::vector<int>& msgs, size_t n, int& dmin, int& count) {
    dmin = 1 << 30;
    count = 0;
    for (int m : msgs) {
        if (m == 0) continue;
        int w = 0;
        for (size_t j = 0; j < n; ++j) w += airWordCodeBit(static_cast<uint8_t>(m), j);
        if (w < dmin) { dmin = w; count = 1; }
        else if (w == dmin) ++count;
    }
}

void testWord() {
    std::printf("=== the word code ===\n");
    // Mother code: hex of the codewords of the four words the measurements used.
    const uint8_t words[4] = {11, 77, 200, 133};
    for (uint8_t m : words) std::printf("  codeword of %u: %s\n", m, hexOf(codewordBytes(m)).c_str());
    check(hexOf(codewordBytes(11)) == "527B7D5CEF5060446DC2", "codeword of 11");
    check(hexOf(codewordBytes(77)) == "9E624C592DDF98DCC5B5", "codeword of 77");
    check(hexOf(codewordBytes(200)) == "77769C4E116649C013DB", "codeword of 200");
    check(hexOf(codewordBytes(133)) == "E914D0173CB9D11CD66E", "codeword of 133");

    std::vector<int> all;
    for (int m = 0; m < 256; ++m) all.push_back(m);
    const struct { size_t n; int d, c; } pre[4] = {{54, 23, 14}, {58, 25, 13}, {64, 28, 11}, {80, 36, 6}};
    for (const auto& e : pre) {
        int d = 0, c = 0;
        minDistance(all, e.n, d, c);
        char buf[120];
        std::snprintf(buf, sizeof buf, "whole code, length %zu: distance %d count %d (want %d, %d)", e.n, d, c, e.d, e.c);
        check(d == e.d && c == e.c, buf);
    }

    // Layout.
    std::vector<int> seen(256, 0);
    bool inverse = true;
    for (unsigned mode = 0; mode < 64; ++mode)
        for (unsigned ver = 0; ver < 4; ++ver) {
            const uint8_t m = airWordEncode(mode, ver);
            ++seen[m];
            unsigned md = 99, vd = 99;
            airWordDecode(m, md, vd);
            if (md != mode || vd != ver) inverse = false;
        }
    check(inverse && std::all_of(seen.begin(), seen.end(), [](int v) { return v == 1; }),
          "encode and decode are inverse over all 256 messages");
    std::vector<int> legal;
    bool kernel = true;
    for (int m = 0; m < 256; ++m) {
        int p1 = 0, p2 = 0;
        for (int b = 0; b < 8; ++b) { p1 ^= ((m & 0x13) >> b) & 1; p2 ^= ((m & 0xED) >> b) & 1; }
        const bool k = (p1 == 0 && p2 == 0);
        if (k != airWordIsVersion0(static_cast<uint8_t>(m))) kernel = false;
        if (k) legal.push_back(m);
    }
    check(kernel && legal.size() == 64, "version 0 is the kernel of 0x13 and 0xED, 64 words");
    const int want_legal[64] = {0, 7, 11, 12, 18, 21, 25, 30, 35, 36, 40, 47, 49, 54, 58, 61, 67, 68, 72, 79, 81, 86, 90, 93, 96, 103, 107, 108, 114, 117, 121, 126,
                                131, 132, 136, 143, 145, 150, 154, 157, 160, 167, 171, 172, 178, 181, 185, 190, 192, 199, 203, 204, 210, 213, 217, 222, 227, 228, 232, 239, 241, 246, 250, 253};
    check(legal.size() == 64 && std::equal(legal.begin(), legal.end(), want_legal), "the legal set is the 64 words of version 0");

    const struct { unsigned mode, ver; int m; const char* hex; } msgs[6] = {
        {0, 0, 0, "00000000000000000000"},
        {1, 0, 7, "F528ECA4CB469A5A72C0"},
        {12, 0, 54, "9E84F508793EF349C8C2"},
        {48, 0, 192, "0C43DAAD97715888FC89"},
        {63, 0, 253, "C0BC52F9011FCB855989"},
        {48, 1, 194, "759E12824773BAA3C146"}};
    for (const auto& e : msgs) {
        const uint8_t m = airWordEncode(e.mode, e.ver);
        char buf[120];
        std::snprintf(buf, sizeof buf, "(mode %u, version %u) is message %d", e.mode, e.ver, e.m);
        check(m == e.m, buf);
        std::snprintf(buf, sizeof buf, "codeword of message %d", e.m);
        check(hexOf(codewordBytes(m)) == e.hex, buf);
    }
    unsigned md = 0, vd = 0;
    airWordDecode(11, md, vd);
    check(md == 3 && vd == 0, "word 11 is mode 3, version 0");

    // Minimum distances of the legal set by length.
    const struct { size_t n; int d, c; } lg[8] = {{49, 20, 4}, {54, 23, 2}, {56, 24, 2}, {58, 26, 6}, {64, 29, 9}, {72, 33, 3}, {79, 36, 3}, {80, 37, 8}};
    for (const auto& e : lg) {
        int d = 0, c = 0;
        minDistance(legal, e.n, d, c);
        char buf[120];
        std::snprintf(buf, sizeof buf, "legal set, length %zu: distance %d count %d (want %d, %d)", e.n, d, c, e.d, e.c);
        check(d == e.d && c == e.c, buf);
    }

    bool threw = false;
    try { airWordEncode(64, 0); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "a mode above 63 is refused");

    // Decision margin of a noiseless vector, and the version of the decided message, on each plan.
    const std::vector<Named> plans = refPlans();
    for (const Named& np : plans) {
        auto plan = planOf(np.p);
        const size_t n = (plan->symbols - 1) * plan->groups;
        for (uint8_t m : {static_cast<uint8_t>(11), static_cast<uint8_t>(194), static_cast<uint8_t>(192)}) {
            PilotValues x(n);
            for (size_t j = 0; j < n; ++j) x[j] = airWordCodeBit(m, j) ? -1.0 : 1.0;
            const AirWordDecision d = decodeWord(x);
            // expected margin: (n - max over other messages |n - 2 w|) / sqrt(n)
            int worst = 0;
            for (int o = 1; o < 256; ++o) {
                int w = 0;
                for (size_t j = 0; j < n; ++j) w += airWordCodeBit(static_cast<uint8_t>(o), j);
                worst = std::max(worst, std::abs(static_cast<int>(n) - 2 * w));
            }
            const double want = (static_cast<double>(n) - worst) / std::sqrt(static_cast<double>(n));
            char buf[160];
            std::snprintf(buf, sizeof buf, "%s: message %u decided as %u, margin %.6f (want %.6f)", np.name, m, d.message, d.margin, want);
            check(d.message == m && std::fabs(d.margin - want) < 1e-9, buf);
            check(d.passes, std::string(np.name) + ": a noiseless vector passes the margin");
            if (m == 194) check(!airWordIsVersion0(d.message), std::string(np.name) + ": 194 is not declarable (version 1)");
            if (m == 192) { unsigned mo = 0, ve = 0; airWordDecode(d.message, mo, ve); check(mo == 48 && ve == 0, std::string(np.name) + ": 192 is mode 48"); }
        }
    }
}

// -------------------------------------------------------------------------
// Iid Gaussian vectors never pass the word margin
// -------------------------------------------------------------------------
void testWordNoise() {
    std::printf("=== word margin on Gaussian noise ===\n");
    size_t n_trials = 100000;
    if (const char* e = std::getenv("AIR_PILOTS_NOISE_N")) n_trials = static_cast<size_t>(std::atoll(e));
    std::mt19937_64 rng(0x6A11u);
    std::normal_distribution<double> g(0.0, 1.0);
    const std::vector<Named> plans = refPlans();
    for (const Named& np : plans) {
        auto plan = planOf(np.p);
        const size_t n = (plan->symbols - 1) * plan->groups;
        size_t pass = 0;
        PilotValues x(n);
        for (size_t t = 0; t < n_trials; ++t) {
            for (auto& v : x) v = std::complex<double>(g(rng), g(rng));
            if (decodeWord(x).passes) ++pass;
        }
        std::printf("  %s: %zu of %zu Gaussian vectors of length %zu pass the margin\n", np.name, pass, n_trials, n);
        check(pass == 0, std::string(np.name) + ": no Gaussian vector passes the margin");
    }
}

// -------------------------------------------------------------------------
// The steady pilots carry no word
// -------------------------------------------------------------------------
void testWordWithoutSteady() {
    std::printf("=== the steady pilots carry no word ===\n");
    std::mt19937_64 rng(0x57EAu);
    std::normal_distribution<double> g(0.0, 1.0);
    for (const Named& np : refPlans()) {
        const auto plan = planOf(np.p);
        const size_t n = (plan->symbols - 1) * plan->groups;
        PilotValues now(plan->pilots), prev(plan->pilots), x(n), x2(n);
        size_t steady = 0;
        for (size_t k = 0; k < plan->pilots; ++k) {
            now[k] = {g(rng), g(rng)};
            prev[k] = {g(rng), g(rng)};
            steady += plan->group[k] < 0;
        }
        const uint32_t s = 2;
        airWordAccumulate(*plan, s, now, prev, x);
        PilotValues want(n);
        for (size_t k = 0; k < plan->pilots; ++k)
            if (plan->group[k] >= 0)
                want[(s - 1) * plan->groups + static_cast<size_t>(plan->group[k])] +=
                    static_cast<double>(plan->patternSign(s, k) * plan->patternSign(s - 1, k)) * now[k] * std::conj(prev[k]);
        double worst = 0.0;
        for (size_t i = 0; i < n; ++i) worst = std::max(worst, std::abs(x[i] - want[i]));
        check(worst < 1e-12, std::string(np.name) + ": the soft vector holds the pairs of the other pilots");
        for (size_t k = 0; k < plan->pilots; ++k)
            if (plan->group[k] < 0) now[k] = {1e3 * g(rng), 1e3 * g(rng)};
        airWordAccumulate(*plan, s, now, prev, x2);
        check(steady > 0 && x2 == x, std::string(np.name) + ": what stands on the steady pilots does not reach it");
        // One sign through a whole frame, whatever the word: what a DC tracker
        // takes from these pilots is then a fixed gain.
        bool held = true;
        for (int m = 0; m < 256; ++m) {
            const AirPilotSigns signs(plan, static_cast<uint8_t>(m), 1);
            for (size_t k = 0; k < plan->pilots; ++k)
                for (uint32_t t = 0; plan->group[k] < 0 && t < plan->symbols; ++t)
                    held = held && signs.sign(t, k) == plan->counterSign(1, k);
        }
        check(held, std::string(np.name) + ": a steady pilot keeps the counter's sign through a frame, for every word");
        // The steady pilots' signs are the same in every plan.
        bool fixed_sign = true;
        for (size_t t = 0; t < plan->symbols; ++t)
            for (size_t k = 0; k < plan->pilots; ++k)
                if (plan->group[k] < 0) fixed_sign = fixed_sign && plan->patternSign(t, k) == 1;
        check(fixed_sign, std::string(np.name) + ": a steady pilot's pattern sign is +1");
    }
}

// -------------------------------------------------------------------------
// W, the counter pattern, and the full pilot sign
// -------------------------------------------------------------------------
void testCounterAndSigns() {
    std::printf("=== word signs, counter pattern, full pilot sign ===\n");
    const std::vector<Named> plans = refPlans();
    const uint32_t seeds[4] = {2, 2173, 7, 19660};
    const double cross[4] = {0.600, 0.500, 0.500, 0.312}, sum[4] = {0.200, 0.333, 0.250, 0.250};
    const uint32_t rcrc[4] = {0x759C3DA1u, 0xE37CE385u, 0xD42381DBu, 0x7B62410Fu};
    const uint32_t want_w[4] = {0xF9B3435Fu, 0x96DE1D64u, 0xD9E0225Du, 0x64A0A667u};   // also computed independently from the code columns
    const uint32_t want_rows[4] = {0x07466123u, 0x3DA3AFD4u, 0x8CA55D06u, 0x5641DB55u};   // pinned: computed with air_pilots
    const uint32_t want_x[4] = {0xDDA7B3FBu, 0, 0, 0x76872F1Eu};   // FFT 64 and FFT 256 only; pinned: computed with air_pilots
    const size_t G[4] = {1, 2, 2, 4};
    for (size_t i = 0; i < plans.size(); ++i) {
        const char* nm = plans[i].name;
        auto plan = planOf(plans[i].p);
        checkU32(std::string(nm) + " seed_r", plan->seed_r, seeds[i]);
        check(plan->groups == G[i], std::string(nm) + " word groups");
        const CounterFamily& fam = plan->family;
        check(fam.status == CounterFamilyStatus::Ok, std::string(nm) + " family rules 1 and 2");
        char buf[160];
        std::snprintf(buf, sizeof buf, "%s cross-correlation %.4f (want %.3f), sum %.4f (want %.3f)", nm, fam.max_cross, cross[i], fam.max_sum, sum[i]);
        check(std::fabs(fam.max_cross - cross[i]) < 0.0006 && std::fabs(fam.max_sum - sum[i]) < 0.0006, buf);
        std::vector<int> r(fam.r.begin(), fam.r.end());
        checkU32(std::string(nm) + " r table CRC", crcInt8(fam.r), rcrc[i]);
        bool r0 = true;
        for (size_t k = 0; k < plan->pilots; ++k) if (plan->counterSign(0, k) != 1) r0 = false;
        check(r0, std::string(nm) + " r(0, k) = +1");
        bool wrap = true;
        for (size_t k = 0; k < plan->pilots; ++k)
            if (plan->signatureSign(63, k) != plan->counterSign(63, k) * plan->counterSign(0, k)) wrap = false;
        check(wrap, std::string(nm) + " the wrap signature equals r(63, k) r(0, k)");
        check(fam.chosen.size() == 63, std::string(nm) + " 63 chosen rows");
        std::vector<int> rows(fam.chosen.begin(), fam.chosen.end());
        rows.push_back(fam.wrap_row);
        const uint32_t hrows = crcInts(rows);
        std::printf("  %s chosen rows + wrap row X=%d: hash %08X\n", nm, fam.wrap_row, hrows);
        checkU32(std::string(nm) + " chosen rows hash", hrows, want_rows[i]);

        // W for message 11.
        const std::vector<int8_t> w = airWordSigns(*plan, 11);
        std::vector<int> wi(w.begin(), w.end());
        bool w0 = true;
        for (size_t q = 0; q < plan->groups; ++q) if (w[q] != 1) w0 = false;
        check(w0, std::string(nm) + " W(0, q) = +1");
        const uint32_t hw = crcInts(wi);
        std::printf("  %s W table (S x G = %zu x %zu) hash %08X\n", nm, plan->symbols, plan->groups, hw);
        checkU32(std::string(nm) + " W table hash", hw, want_w[i]);
        // differential coding is what the code says
        bool diff = true;
        for (size_t s = 1; s < plan->symbols; ++s)
            for (size_t q = 0; q < plan->groups; ++q) {
                const int c = airWordCodeBit(11, (s - 1) * plan->groups + q) ? -1 : 1;
                if (w[s * plan->groups + q] != w[(s - 1) * plan->groups + q] * c) diff = false;
            }
        check(diff, std::string(nm) + " W is the differential coding of the codeword");

        // Full sign vector for f = 0, 1, 63, message 11, times the sign of pilot_values[k].
        const SubcarrierAllocation alloc = computeAllocation(plans[i].p);
        std::vector<int> xs;
        bool compose = true;
        for (uint32_t f : {0u, 1u, 63u})
            for (uint32_t s = 0; s < plan->symbols; ++s)
                for (size_t k = 0; k < plan->pilots; ++k) {
                    const int sg = airPilotSign(*plan, 11, f, s, k);
                    const int W = plan->group[k] < 0 ? 1 : w[s * plan->groups + static_cast<size_t>(plan->group[k])];
                    if (sg != plan->patternSign(s, k) * W * plan->counterSign(f, k)) compose = false;
                    xs.push_back(sg * (alloc.pilot_values[k].real() < 0 ? -1 : 1));
                }
        check(compose, std::string(nm) + " the full sign is p x W x r, and p x r on a steady pilot");
        if (i == 0 || i == 3) {
            const uint32_t hx = crcInts(xs);
            std::printf("  %s X(f, s, k) for f = 0, 1, 63, message 11: hash %08X\n", nm, hx);
            checkU32(std::string(nm) + " X hash", hx, want_x[i]);
        }
        // the source class gives the same signs
        AirPilotSigns src(plan, 11, 1);
        bool same = true;
        std::vector<float> fl;
        for (uint32_t s = 0; s < plan->symbols; ++s) {
            src.fill(s, fl);
            for (size_t k = 0; k < plan->pilots; ++k) if (static_cast<int>(fl[k]) != airPilotSign(*plan, 11, 1, s, k)) same = false;
        }
        check(same, std::string(nm) + " AirPilotSigns gives airPilotSign");
        bool threw = false;
        try { airPilotSign(*plan, 11, 0, static_cast<uint32_t>(plan->symbols), 0); } catch (const std::out_of_range&) { threw = true; }
        check(threw, std::string(nm) + " a symbol past the frame is refused");
    }
}

// -------------------------------------------------------------------------
// Plan identity and seeds
// -------------------------------------------------------------------------
void testIdentity() {
    std::printf("=== plan identity and seeds ===\n");
    checkU32("mix32(1, 2, 3)", airSeedMix(1, 2, 3), 0x37121CCCu);
    checkU32("mix32(0, 0, 0)", airSeedMix(0, 0, 0), 0x02E803F0u);
    checkU32("crc32(\"123456789\")", crc32(reinterpret_cast<const uint8_t*>("123456789"), 9), 0xFC891918u);
    const struct {
        const char* name; OFDMParams p; size_t len; uint32_t h, c, sp, sr, crc;
    } kp[] = {
        {"ref FFT 64", mk(64, 12000, CyclicPrefix::CP_1_8, 8, 0.f), 234, 0xE76F4E72u, 0x3A9047B0u, 0xCE7B2DE8u, 2, 0x759C3DA1u},
        {"ref SSB", ssbPlan(), 276, 0x387DD2DBu, 0x8353A1F8u, 0x6C22A73Bu, 2173, 0xE37CE385u},
        {"ref FFT 128", mk(128, 24000, CyclicPrefix::CP_1_8, 16, 0.f), 350, 0x242E3EBDu, 0xDBB145CEu, 0x8AEA394Au, 7, 0xD42381DBu},
        {"ref FFT 256", mk(256, 48000, CyclicPrefix::CP_1_8, 0, 0.f), 582, 0x2CE3176Au, 0xE8EDBF96u, 0x2891B29Du, 19660, 0x7B62410Fu},
        {"preset 0", mk(256, 48000, CyclicPrefix::CP_1_4, 0, 8000.f), 206, 0x8DC4D671u, 0xB33413EEu, 0x4759342Cu, 2, 0x05C3619Cu},
        {"preset 1", mk(256, 48000, CyclicPrefix::CP_1_8, 0, 16000.f), 294, 0xD65385BDu, 0xD98B12B6u, 0xE5008E7Fu, 2827, 0xCAF8CBB5u},
        {"preset 2", mk(512, 48000, CyclicPrefix::CP_1_8, 0, 16000.f), 462, 0x0535FB78u, 0xAC475DCAu, 0x03C8078Eu, 1658, 0x624CB5C1u},
        {"preset 3", mk(1024, 48000, CyclicPrefix::CP_1_16, 0, 20000.f), 974, 0xBB76887Cu, 0xD9C1F37Fu, 0xA1F799D1u, 16535, 0xFA341662u},
        {"preset 4", mk(2048, 96000, CyclicPrefix::CP_1_32, 0, 40000.f), 1830, 0x26420A50u, 0x78602BA9u, 0xDFBF1360u, 46230, 0x95238F4Du},
        {"preset 5", mk(4096, 192000, CyclicPrefix::CP_1_32, 0, 80000.f), 3534, 0x824104ACu, 0xBDAE0352u, 0x7E6694B3u, 499, 0xD06A6C96u},
        {"preset 6 (FFT 512, 1/4, 6 kHz)", mk(512, 48000, CyclicPrefix::CP_1_4, 0, 6000.f), 250, 0x92A4FB7Fu, 0x04A9285Bu, 0x9C2E6EC2u, 2, 0x759C3DA1u},
    };
    for (const auto& e : kp) {
        AirPilotPlan plan;
        std::string why;
        const bool ok = makeAirPilotPlan(e.p, plan, why);
        check(ok, std::string(e.name) + " accepted: " + why);
        if (!ok) continue;
        char buf[120];
        std::snprintf(buf, sizeof buf, "%s identity length %zu (want %zu)", e.name, plan.identity.bytes.size(), e.len);
        check(plan.identity.bytes.size() == e.len, buf);
        checkU32(std::string(e.name) + " H", plan.identity.h, e.h);
        checkU32(std::string(e.name) + " C", plan.identity.c, e.c);
        checkU32(std::string(e.name) + " seed_p", plan.seed_p, e.sp);
        checkU32(std::string(e.name) + " seed_r", plan.seed_r, e.sr);
        check(plan.from_table, std::string(e.name) + " found in the table");
        checkU32(std::string(e.name) + " r-table CRC", crcInt8(plan.family.r), e.crc);
    }
    // the whole identity of FFT 64 as bytes
    {
        AirPilotPlan plan;
        std::string why;
        makeAirPilotPlan(kp[0].p, plan, why);
        const std::string want = "4757504901050000E02E0000400008004B4C5747400A00009A9999999999B93F9A9999999999B93F000000000000E83F40003B000A002D00000001000603030202020201010101010101010101010101010101010101010101010101010101010101010101010101000000000402030202020202010101010101010101000900110019001B0024002C0034003C003F0002000300040005000600070008000A000B000C000D000E000F00100012001300140015001600170018001A00250026002700280029002A002B002D002E002F003000310032003300350036003700380039003A003B003D003E00";
        check(hexOf(plan.identity.bytes) == want, "identity bytes of FFT 64 at 12 kHz");
    }
    // the hash path
    {
        AirPilotPlan plan;
        std::string why;
        const OFDMParams p1024 = mk(1024, 48000, CyclicPrefix::CP_1_8, 0, 0.f);
        check(makeAirPilotPlan(p1024, plan, why), "FFT 1024 at 48 kHz accepted");
        check(!plan.from_table && plan.tries == 0, "FFT 1024: hashed, first try");
        checkU32("FFT 1024 H", plan.identity.h, 0xEF57E146u);
        checkU32("FFT 1024 C", plan.identity.c, 0xCA1520D7u);
        checkU32("FFT 1024 seed_p", plan.seed_p, 0xC3922769u);
        checkU32("FFT 1024 seed_r", plan.seed_r, 0xEFEEA5C5u);
        checkU32("FFT 1024 r-table CRC", crcInt8(plan.family.r), 0xDD68B5C9u);
        check(plan.identity.bytes.size() == 1962, "FFT 1024 identity length");
        AirPilotPlan q;
        check(makeAirPilotPlan(ssbOneRun(), q, why), "ssbOfdm accepted");
        check(!q.from_table && q.tries == 1, "ssbOfdm: hashed, second try");
        checkU32("ssbOfdm H", q.identity.h, 0xC8B25521u);
        checkU32("ssbOfdm C", q.identity.c, 0xEF63ED49u);
        checkU32("ssbOfdm seed_p", q.seed_p, 0xF6727826u);
        checkU32("ssbOfdm seed_r", q.seed_r, 0xC5C98BE9u);
        checkU32("ssbOfdm r-table CRC", crcInt8(q.family.r), 0x48A4CD53u);
        check(q.identity.bytes.size() == 278, "ssbOfdm identity length");
    }
    // refused: a carrier with 4 pilots (FFT 128, 6 kHz)
    {
        AirPilotPlan plan;
        std::string why;
        const bool ok = makeAirPilotPlan(mk(128, 48000, CyclicPrefix::CP_1_4, 0, 6000.f), plan, why);
        std::printf("  4 pilots: %s\n", why.c_str());
        check(!ok && why.find("4 pilots") != std::string::npos, "a carrier with 4 pilots is refused with a sentence naming its count");
    }
    // a change of one identity field takes a known plan out of the table
    {
        AirPilotPlan a, b;
        std::string why;
        makeAirPilotPlan(kp[0].p, a, why);
        makeAirPilotPlan(kp[0].p, b, why, kPilotPlanInterleaverSeed + 1);
        check(a.from_table && !b.from_table && a.identity.c != b.identity.c, "another interleaver seed is not the known plan");
    }
    // the table keys are the pinned pairs
    check(airKnownPlanCount() == 11, "eleven known plans");
}

// -------------------------------------------------------------------------
// The slip grid and the counter decision
// -------------------------------------------------------------------------
void testCounter() {
    std::printf("=== slip grid and counter decision ===\n");
    const std::vector<Named> plans = refPlans();
    const double dmax[4] = {1.062, 2.952, 1.008, 1.224};
    const int pts[4] = {17, 15, 15, 19};
    for (size_t i = 0; i < plans.size(); ++i) {
        auto plan = planOf(plans[i].p);
        const AirSlipGrid g = airSlipGrid(*plan);
        char buf[160];
        std::snprintf(buf, sizeof buf, "%s slip grid dmax %.4f (want %.3f) points %d (want %d), step %.4f", plans[i].name, g.dmax, dmax[i], g.points, pts[i], g.step);
        check(std::fabs(g.dmax - dmax[i]) < 0.0006 && g.points == pts[i], buf);

        // Noiseless boundaries of frames 5 to 7 with a slip of 0.5 samples a frame.
        for (double slip : {0.5, -0.5, 0.0}) {
            std::vector<PilotValues> e;
            for (int b = 0; b < 2; ++b) {
                PilotValues v(plan->pilots);
                for (size_t k = 0; k < plan->pilots; ++k)
                    v[k] = static_cast<double>(plan->symbols) * plan->signatureSign(static_cast<size_t>(5 + b), k) *
                           std::polar(1.0, 2.0 * 3.14159265358979323846 * plan->stream_bin[k] * slip / static_cast<double>(plan->fft_size));
                e.push_back(v);
            }
            const AirCounterDecision d = decideCounter(*plan, e, g.dmax, g.step);
            std::snprintf(buf, sizeof buf, "%s: counter %d slip %.4f (index %d of %d, x %.4f) for a true slip of %.2f", plans[i].name, d.best, d.slip, d.slip_index, g.points, d.x, slip);
            check(d.best == 5 && std::fabs(d.slip - slip) < 0.5 * g.step && d.x > 0.95, buf);
        }
        // the sub-block form shares its boundary's hypothesis
        std::vector<PilotValues> sub;
        std::vector<int> bof;
        for (int b = 0; b < 2; ++b)
            for (int q = 0; q < 3; ++q) {
                PilotValues v(plan->pilots);
                for (size_t k = 0; k < plan->pilots; ++k) v[k] = 3.0 * plan->signatureSign(static_cast<size_t>(5 + b), k);
                sub.push_back(v);
                bof.push_back(b);
            }
        const AirCounterDecision ds = decideCounter(*plan, sub, 0.0, 1.0, -1, &bof);
        check(ds.best == 5 && ds.x > 0.99, std::string(plans[i].name) + ": sub-block decision names the counter");
        // the wrap: boundary 63 -> 0, counter 62 and 63
        std::vector<PilotValues> w;
        for (int b = 0; b < 3; ++b) {
            PilotValues v(plan->pilots);
            for (size_t k = 0; k < plan->pilots; ++k) v[k] = 1.0 * plan->signatureSign(static_cast<size_t>((62 + b) % 64), k);
            w.push_back(v);
        }
        check(decideCounter(*plan, w, 0.0, 1.0).best == 62, std::string(plans[i].name) + ": the decision runs across the wrap");
        {   // factors: all 1 changes no bit; a wrong count is refused
            const std::vector<double> one(w.size(), 1.0), short_of(w.size() - 1, 1.0);
            const AirSlipGrid g1 = airSlipGrid(*plan);
            const AirCounterDecision u = decideCounter(*plan, w, g1.dmax, g1.step);
            const AirCounterDecision v = decideCounter(*plan, w, g1.dmax, g1.step, -1, nullptr, &one);
            check(u.best == v.best && u.x == v.x && u.slip == v.slip && u.slip_index == v.slip_index && u.T == v.T,
                  std::string(plans[i].name) + ": factors of 1 give the decision without factors, to the bit");
            bool refused = false;
            try {
                decideCounter(*plan, w, g1.dmax, g1.step, -1, nullptr, &short_of);
            } catch (const std::invalid_argument&) {
                refused = true;
            }
            check(refused, std::string(plans[i].name) + ": a factor short is refused");
        }
    }
}


// -------------------------------------------------------------------------
// Loopback through the real modulator and demodulator
// -------------------------------------------------------------------------
struct Loop {
    OFDMParams p;
    std::shared_ptr<const AirPilotPlan> plan;
    SubcarrierAllocation alloc;
    size_t Ls = 0, S = 0;
};

Loop makeLoop(const OFDMParams& p) {
    Loop l;
    l.p = p;
    l.plan = planOf(p);
    l.alloc = computeAllocation(p);
    l.Ls = p.symbolLength();
    l.S = l.plan->symbols;
    return l;
}

// The clean transmit stream of `frames` frames starting at counter f0, word `m`.
ComplexBuf txStream(const Loop& l, uint8_t m, uint32_t f0, size_t frames, ComplexBuf* preamble, std::mt19937_64& rng) {
    OFDMModulator tx(l.p);
    AirPilotSigns src(l.plan, m, f0);
    tx.setPilotSignSource(src.source());
    ComplexBuf pre = tx.generatePreamble();
    if (preamble) *preamble = pre;
    std::vector<uint8_t> bits((tx.bitsPerOFDMSymbol() + 7) / 8);
    ComplexBuf out, one;
    for (size_t i = 0; i < frames; ++i) {
        src.setFrame(f0 + static_cast<uint32_t>(i));
        tx.beginFrame();
        for (size_t s = 0; s < l.S; ++s) {
            for (auto& b : bits) b = static_cast<uint8_t>(rng());
            one.clear();
            tx.modulateBits(bits.data(), tx.bitsPerOFDMSymbol(), one);
            if (one.size() != l.Ls) { std::printf("  modulator returned %zu samples\n", one.size()); std::exit(3); }
            out.insert(out.end(), one.begin(), one.end());
        }
    }
    return out;
}

// What the demodulator reports at the pilot bins, symbol by symbol, frame by frame.
struct Reads {
    std::vector<std::vector<PilotValues>> q;   // [frame][symbol]
    double eq_energy = 0.0;                    // mean |data cell|^2 after equalization
    size_t eq_cells = 0;
};

Reads rxRun(const Loop& l, const ComplexBuf& preamble, uint8_t m, uint32_t f0, const ComplexBuf& samples, size_t frames,
            size_t frame_first, double sigma, std::mt19937_64& rng) {
    OFDMDemodulator rx(l.p);
    AirPilotSigns src(l.plan, m, f0);
    rx.setPilotSignSource(src.source());
    const size_t fft = l.p.fft_size, sym_len = l.Ls;
    const size_t short_total = 10 * (fft / 4);
    const ComplexBuf long_syms(preamble.begin() + static_cast<std::ptrdiff_t>(short_total),
                               preamble.begin() + static_cast<std::ptrdiff_t>(short_total + 2 * sym_len));
    if (!rx.processPreamble(long_syms)) { std::printf("  processPreamble failed\n"); std::exit(4); }
    std::normal_distribution<double> g(0.0, 1.0);
    const double sd = sigma / std::sqrt(2.0);
    Reads r;
    ComplexBuf one(sym_len), eq;
    for (size_t i = 0; i < frames; ++i) {
        src.setFrame(f0 + static_cast<uint32_t>(frame_first + i));
        rx.beginFrame();
        std::vector<PilotValues> fr;
        for (size_t s = 0; s < l.S; ++s) {
            const size_t off = ((frame_first + i) * l.S + s) * sym_len;
            for (size_t n = 0; n < sym_len; ++n) {
                ComplexSample v = samples[off + n];
                if (sigma > 0.0) v += ComplexSample(static_cast<float>(sd * g(rng)), static_cast<float>(sd * g(rng)));
                one[n] = v;
            }
            if (!rx.demodulate(one, eq)) { std::printf("  demodulate failed\n"); std::exit(5); }
            fr.push_back(airPilotValues(rx.lastPilotValues()));
            for (const auto& c : eq) r.eq_energy += std::norm(c);
            r.eq_cells += eq.size();
        }
        r.q.push_back(std::move(fr));
    }
    return r;
}

// Word soft vector over frames [0, nf) of a run.
PilotValues wordSoft(const Loop& l, const Reads& r, size_t nf) {
    PilotValues x((l.S - 1) * l.plan->groups, std::complex<double>(0.0, 0.0));
    for (size_t f = 0; f < nf; ++f)
        for (uint32_t s = 1; s < l.S; ++s) airWordAccumulate(*l.plan, s, r.q[f][s], r.q[f][s - 1], x);
    return x;
}

// Counter decision over K boundaries starting at frame `first` of the run.
AirCounterDecision counterOf(const Loop& l, const Reads& r, size_t first, size_t K) {
    std::vector<PilotValues> e;
    for (size_t b = 0; b < K; ++b) e.push_back(airBoundaryProduct(r.q[first + b], r.q[first + b + 1], 0, l.S));
    const AirSlipGrid g = airSlipGrid(*l.plan);
    return decideCounter(*l.plan, e, g.dmax, g.step);
}

void testLoopback() {
    std::printf("=== loopback through OFDMModulator and OFDMDemodulator ===\n");
    size_t trials = 300;
    if (const char* e = std::getenv("AIR_PILOTS_TRIALS")) trials = static_cast<size_t>(std::atoll(e));
    const std::vector<Named> plans = refPlans();
    const uint8_t words[6] = {11, 77, 200, 133, 192, 253};
    const size_t kBoundaries = 4, kMaxWordFrames = 12;
    const uint8_t legal_words[4] = {11, 54, 192, 253};   // modes 3, 12, 48, 63 at version 0
    for (const Named& np : plans) {
        const Loop l = makeLoop(np.p);
        std::mt19937_64 rng(0xA1B2C3u + l.p.fft_size);

        // The default path: no source, the same samples before and after a source is set and cleared, and a source
        // that gives today's polarities changes nothing.
        {
            OFDMModulator a(l.p), b(l.p), c(l.p);
            b.setPilotSignSource([&](uint32_t, std::vector<float>& o) { std::fill(o.begin(), o.end(), -1.f); });
            b.clearPilotSignSource();
            c.setPilotSignSource([&](uint32_t s, std::vector<float>& o) { pilotPolarities(l.alloc, s, o); });
            std::vector<uint8_t> bits((a.bitsPerOFDMSymbol() + 7) / 8, 0x5A);
            ComplexBuf oa, ob, oc;
            for (int s = 0; s < 3; ++s) {
                a.modulateBits(bits.data(), a.bitsPerOFDMSymbol(), oa);
                b.modulateBits(bits.data(), b.bitsPerOFDMSymbol(), ob);
                c.modulateBits(bits.data(), c.bitsPerOFDMSymbol(), oc);
            }
            check(oa.size() == ob.size() && std::memcmp(oa.data(), ob.data(), oa.size() * sizeof(ComplexSample)) == 0,
                  std::string(np.name) + ": with the source cleared the samples are today's, bit for bit");
            check(oa.size() == oc.size() && std::memcmp(oa.data(), oc.data(), oa.size() * sizeof(ComplexSample)) == 0,
                  std::string(np.name) + ": a source that gives pilotPolarities gives today's samples");
            check(!a.hasPilotSignSource() && !b.hasPilotSignSource() && c.hasPilotSignSource(), std::string(np.name) + ": hasPilotSignSource");
        }

        // Noiseless: every counter, several words, the wrap.
        double es_q = 0.0, hbar = 0.0;
        for (uint8_t m : words) {
            ComplexBuf pre;
            const size_t nframes = 64 + kBoundaries + 1;
            const ComplexBuf tx = txStream(l, m, 0, nframes, &pre, rng);
            const Reads r = rxRun(l, pre, m, 0, tx, nframes, 0, 0.0, rng);
            if (m == words[0]) {
                // On the air the pilot is pilot_values x sign x channel: the ratio is the channel, the same everywhere.
                double sum = 0.0;
                size_t n = 0;
                std::complex<double> h0(0, 0);
                for (size_t f = 0; f < 3; ++f)
                    for (size_t s = 0; s < l.S; ++s)
                        for (size_t k = 0; k < l.plan->pilots; ++k) {
                            const double sg = airPilotSign(*l.plan, m, static_cast<uint32_t>(f), static_cast<uint32_t>(s), k);
                            const std::complex<double> v = r.q[f][s][k] / (sg * std::complex<double>(l.alloc.pilot_values[k].real(), l.alloc.pilot_values[k].imag()));
                            h0 += v;
                            sum += 1.0;
                            ++n;
                        }
                h0 /= sum;
                double dev = 0.0;
                for (size_t f = 0; f < 3; ++f)
                    for (size_t s = 0; s < l.S; ++s)
                        for (size_t k = 0; k < l.plan->pilots; ++k) {
                            const double sg = airPilotSign(*l.plan, m, static_cast<uint32_t>(f), static_cast<uint32_t>(s), k);
                            const std::complex<double> v = r.q[f][s][k] / (sg * std::complex<double>(l.alloc.pilot_values[k].real(), l.alloc.pilot_values[k].imag()));
                            dev = std::max(dev, std::abs(v - h0) / std::abs(h0));
                        }
                hbar = std::abs(h0);
                es_q = (r.eq_energy / static_cast<double>(r.eq_cells)) * hbar * hbar;
                char buf[160];
                std::snprintf(buf, sizeof buf, "%s: the transmitted pilot is value x p x W x r (largest deviation from one channel %.2e)", np.name, dev);
                check(dev < 1e-3, buf);
                (void)n;
            }
            // word: from the first frame alone, then the counter at every start
            const AirWordDecision wd = decodeWord(wordSoft(l, r, 1));
            char buf[200];
            std::snprintf(buf, sizeof buf, "%s: noiseless word %u read as %u (margin %.2f)", np.name, m, wd.message, wd.margin);
            check(wd.message == m && wd.passes, buf);
            size_t wrong = 0;
            for (size_t f0 = 0; f0 < 64; ++f0) {
                Reads sub;
                sub.q.assign(r.q.begin() + static_cast<std::ptrdiff_t>(f0), r.q.begin() + static_cast<std::ptrdiff_t>(f0 + kBoundaries + 1));
                const AirCounterDecision d = counterOf(l, sub, 0, kBoundaries);
                if (d.best != static_cast<int>(f0)) ++wrong;
            }
            std::snprintf(buf, sizeof buf, "%s: noiseless counter, word %u: %zu of 64 starts wrong (starts 60 .. 63 cross the wrap)", np.name, m, wrong);
            check(wrong == 0, buf);
        }

        // Noise calibration: unit-variance noise through the demodulator gives the FFT's noise gain at the pilot bins.
        double c_gain = 0.0;
        {
            ComplexBuf pre;
            const ComplexBuf tx = txStream(l, 11, 0, 1, &pre, rng);
            ComplexBuf zeros(tx.size(), ComplexSample(0.f, 0.f));
            double acc = 0.0;
            size_t cnt = 0;
            for (int rep = 0; rep < 4; ++rep) {
                const Reads r = rxRun(l, pre, 11, 0, zeros, 1, 0, 1.0, rng);
                for (const auto& sym : r.q[0]) for (const auto& v : sym) { acc += std::norm(v); ++cnt; }
            }
            c_gain = acc / static_cast<double>(cnt);
        }
        const double esn0_db = -7.37;
        const double n0 = es_q * std::pow(10.0, -esn0_db / 10.0);   // noise variance per FFT bin
        const double sigma2 = n0 / c_gain;                           // per time sample
        std::printf("  %s: cell energy %.4f at the pilot bins' scale, FFT noise gain %.4f, |channel| %.4f, sample noise variance %.4f\n",
                    np.name, es_q, c_gain, hbar, sigma2);

        // Noisy trials at -7.37 dB Es/N0: known timing; word read over up to 12 frames, counter over 4 boundaries.
        const size_t nstream = 64 + kMaxWordFrames;
        size_t wrong_word = 0, undecided = 0, wrong_counter = 0, frames_sum = 0;
        for (size_t t = 0; t < trials; ++t) {
            const uint8_t m = legal_words[t % 4];
            const uint32_t f0 = static_cast<uint32_t>(rng() % 64);
            ComplexBuf pre;
            const ComplexBuf tx = txStream(l, m, f0, kMaxWordFrames, &pre, rng);
            (void)nstream;
            const Reads r = rxRun(l, pre, m, f0, tx, kMaxWordFrames, 0, std::sqrt(sigma2), rng);
            bool declared = false;
            size_t used = kMaxWordFrames;
            for (size_t nf = 1; nf <= kMaxWordFrames; ++nf) {
                const AirWordDecision d = decodeWord(wordSoft(l, r, nf));
                if (d.passes && airWordIsVersion0(d.message)) {
                    declared = true;
                    used = nf;
                    if (d.message != m) ++wrong_word;
                    break;
                }
            }
            if (!declared) ++undecided;
            frames_sum += used;
            const AirCounterDecision cd = counterOf(l, r, 0, kBoundaries);
            if (cd.best != static_cast<int>(f0 % 64)) ++wrong_counter;
        }
        std::printf("  %s at -7.37 dB: %zu trials, %zu wrong words, %zu not declared within %zu frames, %zu wrong counters, mean frames to word %.2f\n",
                    np.name, trials, wrong_word, undecided, kMaxWordFrames, wrong_counter, static_cast<double>(frames_sum) / static_cast<double>(trials));
        check(wrong_word == 0, std::string(np.name) + ": 0 wrong words at -7.37 dB");
        check(wrong_counter == 0, std::string(np.name) + ": 0 wrong counters at -7.37 dB");
        check(undecided == 0, std::string(np.name) + ": every word declared within 12 frames at -7.37 dB");
    }
}

} // namespace

int main() {
    testPolarity();
    testWord();
    testWordNoise();
    testWordWithoutSteady();
    testCounterAndSigns();
    testIdentity();
    testCounter();
    testLoopback();
    std::printf("\n%d checks, %d failed\n", g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}
