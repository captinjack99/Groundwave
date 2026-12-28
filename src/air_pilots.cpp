// air_pilots.cpp: pilot signs of the air interface and the reads from them
// (see air_pilots.hpp).

#include "air_pilots.hpp"

#include "link_modes.hpp"
#include "simd_helpers.hpp"
#include "types.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace gw {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Constants that enter a plan's identity. A change to any of them takes every
// plan out of the table of known plans.
constexpr uint32_t kIdMagic = 0x49505747u;         // "GWPI", little-endian
constexpr uint8_t  kIdFormat = 1;
constexpr uint32_t kIdFrameRefCells = kAirFrameRefCells;   // cells of the reference frame
constexpr uint32_t kIdFrameMinMs = kAirFrameMinMs;         // time floor of a frame
constexpr double   kIdFrameMinSeconds = kAirFrameMinMs / 1000.0;   // 0.100, as the identity stores it
constexpr double   kIdIlWindowSeconds = kAirIlWindowMs / 1000.0;   // 0.100
constexpr double   kIdConvDepthFrames = static_cast<double>(kAirConvDepthNum) / kAirConvDepthDen;   // 0.75
constexpr uint8_t  kIdPreambleRestarts = kAirPreambleRestarts ? 1 : 0;
constexpr uint32_t kHashInit = 0x47574944u;        // "GWID"
constexpr uint32_t kHashEnd = 0x00454E44u;         // "END"
constexpr uint32_t kTagPattern = 0x50415454u;      // "PATT"
constexpr uint32_t kTagCounter = 0x434E5452u;      // "CNTR"
constexpr uint32_t kTagRetry = 0x52455452u;        // "RETR"
constexpr size_t   kMaxWordPositions = 80;

const uint8_t kCol[kWordColumns] = {
    0x04, 0xFF, 0xDA, 0x1F, 0x6E, 0xB4, 0x18, 0xEA, 0xC3, 0x86, 0xDC, 0x2B, 0x22, 0x1E, 0x65, 0x9B, 0xA7, 0x9F, 0xD1, 0xB5,
    0x52, 0xCC, 0x5D, 0x35, 0x89, 0x08, 0x6A, 0xE5, 0xA6, 0x92, 0x3E, 0x7E, 0x4F, 0x32, 0xC5, 0x73, 0x11, 0x88, 0x9C, 0xA1,
    0xC0, 0xB1, 0x90, 0xA8, 0xE0, 0xD9, 0x0A, 0x9D, 0xD7, 0x56, 0xD6, 0x69, 0xA4, 0x30, 0x27, 0xFD, 0x40, 0xFC, 0xD3, 0x24,
    0xBA, 0xD5, 0x07, 0xF3, 0x8D, 0x7C, 0x7F, 0x87, 0x8B, 0x6B, 0x09, 0xEB, 0x42, 0xEF, 0xF0, 0x1D, 0x53, 0x13, 0x3B, 0xA3};

struct KnownPlan { uint32_t h, c, seed_p, seed_r; };
// Seeds of the plans every measurement was made on: the four reference plans,
// then the seven factory presets. The counter seeds are the searched best of
// each pilot count.
const KnownPlan kKnownPlans[] = {
    {0xE76F4E72u, 0x3A9047B0u, 0xCE7B2DE8u, 2u},        // FFT 64 at 12 kHz
    {0x387DD2DBu, 0x8353A1F8u, 0x6C22A73Bu, 2173u},     // SSB, two runs of 38
    {0x242E3EBDu, 0xDBB145CEu, 0x8AEA394Au, 7u},        // FFT 128 at 24 kHz
    {0x2CE3176Au, 0xE8EDBF96u, 0x2891B29Du, 19660u},    // FFT 256 at 48 kHz
    {0x8DC4D671u, 0xB33413EEu, 0x4759342Cu, 2u},        // preset 0
    {0xD65385BDu, 0xD98B12B6u, 0xE5008E7Fu, 2827u},     // preset 1
    {0x0535FB78u, 0xAC475DCAu, 0x03C8078Eu, 1658u},     // preset 2
    {0xBB76887Cu, 0xD9C1F37Fu, 0xA1F799D1u, 16535u},    // preset 3
    {0x26420A50u, 0x78602BA9u, 0xDFBF1360u, 46230u},    // preset 4
    {0x824104ACu, 0xBDAE0352u, 0x7E6694B3u, 499u},      // preset 5
    {0x92A4FB7Fu, 0x04A9285Bu, 0x9C2E6EC2u, 2u},        // preset 6
};

int parity8(unsigned v) {
    v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
    return static_cast<int>(v & 1u);
}

// 64-bit generator seeded through splitmix64.
struct Rng {
    uint64_t s[2];
    explicit Rng(uint64_t seed) {
        auto sm = [](uint64_t& x) {
            uint64_t z = (x += 0x9E3779B97F4A7C15ull);
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
            return z ^ (z >> 31);
        };
        uint64_t x = seed;
        s[0] = sm(x);
        s[1] = sm(x);
    }
    uint64_t u64() {
        const uint64_t a = s[0];
        uint64_t b = s[1];
        const uint64_t r = a + b;
        b ^= a;
        s[0] = ((a << 24) | (a >> 40)) ^ b ^ (b << 16);
        s[1] = (b << 37) | (b >> 27);
        return r;
    }
};

// Sylvester Hadamard entry of order 128.
int hadamard(int a, int b) { return parity8(static_cast<unsigned>(a & b) & 0x7Fu) ? -1 : 1; }

void put8(std::vector<uint8_t>& b, uint8_t v) { b.push_back(v); }
void put16(std::vector<uint8_t>& b, uint16_t v) {
    b.push_back(static_cast<uint8_t>(v));
    b.push_back(static_cast<uint8_t>(v >> 8));
}
void put32(std::vector<uint8_t>& b, uint32_t v) {
    for (int i = 0; i < 4; ++i) b.push_back(static_cast<uint8_t>(v >> (8 * i)));
}
void putF64(std::vector<uint8_t>& b, double d) {
    uint64_t u;
    std::memcpy(&u, &d, 8);
    for (int i = 0; i < 8; ++i) b.push_back(static_cast<uint8_t>(u >> (8 * i)));
}

void walshHadamard(double* a, int n) {
    for (int h = 1; h < n; h <<= 1)
        for (int i = 0; i < n; i += h << 1)
            for (int j = i; j < i + h; ++j) {
                const double x = a[j], y = a[j + h];
                a[j] = x + y;
                a[j + h] = x - y;
            }
}

// Steady pilots: signed subcarrier index within kSteadyPilotMaxIndex of the
// carrier's own index 0. Same rule as pilotPolarities.
std::vector<char> steadyPilots(const SubcarrierAllocation& a) {
    std::vector<char> steady(a.pilotCount(), 0);
    for (const CarrierRun& run : a.runs) {
        for (size_t j = 0; j < run.pilot_count; ++j) {
            const size_t pos = a.pilot_order[run.pilot_begin + j];
            const long long f = static_cast<long long>(run.first_freq) +
                                (static_cast<long long>(a.pilot_indices[pos]) - static_cast<long long>(run.first_bin));
            if (f >= -kSteadyPilotMaxIndex && f <= kSteadyPilotMaxIndex) steady[pos] = 1;
        }
    }
    return steady;
}

} // namespace

// ---------------------------------------------------------------------------
// Seeds, identity, plan
// ---------------------------------------------------------------------------

uint32_t airSeedMix(uint32_t a, uint32_t b, uint32_t c) { return mix32(a, b, c); }

int airPilotPolarity(uint32_t seed, uint32_t s, uint32_t k) {
    auto mix = [](uint32_t x) {
        x ^= x >> 16; x *= 0x7FEB352Du;
        x ^= x >> 15; x *= 0x846CA68Bu;
        x ^= x >> 16;
        return x;
    };
    const uint32_t h = mix((s + 0x9E3779B9u) ^ seed);
    return (mix(h ^ (k * 0x85EBCA6Bu + 0xC2B2AE35u)) & 1u) ? -1 : 1;
}

size_t airFrameSymbols(const OFDMParams& p, const SubcarrierAllocation& alloc) {
    return airFrameSymbols(p, alloc.dataCount());
}

size_t airFrameSymbols(const OFDMParams& p, size_t n_data) {
    const uint64_t d = n_data;
    if (d == 0) throw std::invalid_argument("airFrameSymbols: the plan has no data cells");
    const uint64_t ls = p.symbolLength();
    const uint64_t t = (static_cast<uint64_t>(kIdFrameMinMs) * p.sample_rate + 1000ull * ls - 1) / (1000ull * ls);
    const uint64_t c = (kIdFrameRefCells + d - 1) / d;
    return static_cast<size_t>(std::max(t, c));
}

size_t airWordGroups(size_t frame_symbols, size_t non_steady_pilots) {
    size_t g = 1;
    while (frame_symbols >= 1 && (g * 2) * (frame_symbols - 1) <= kMaxWordPositions &&
           (g * 2) * kMinPilotsPerGroup <= non_steady_pilots)
        g *= 2;
    return g;
}

void airPilotGroups(const SubcarrierAllocation& alloc, size_t groups, std::vector<int>& group) {
    const std::vector<char> steady = steadyPilots(alloc);
    group.assign(alloc.pilotCount(), 0);
    size_t j = 0;
    for (size_t k = 0; k < group.size(); ++k) {
        if (steady[k]) { group[k] = -1; continue; }
        group[k] = groups > 0 ? static_cast<int>(j % groups) : 0;
        ++j;
    }
}

AirPlanIdentity airPlanIdentity(const OFDMParams& p, const SubcarrierAllocation& alloc,
                                size_t frame_symbols, size_t groups, uint32_t interleaver_seed) {
    AirPlanIdentity id;
    std::vector<uint8_t>& b = id.bytes;
    put32(b, kIdMagic);
    put8(b, kIdFormat);
    put8(b, kLinkModeTableId);
    put8(b, kIdPreambleRestarts);
    put8(b, 0);
    put32(b, p.sample_rate);
    put16(b, static_cast<uint16_t>(p.fft_size));
    put16(b, static_cast<uint16_t>(p.cpLength()));
    put32(b, interleaver_seed);
    put32(b, kIdFrameRefCells);
    putF64(b, kIdFrameMinSeconds);
    putF64(b, kIdIlWindowSeconds);
    putF64(b, kIdConvDepthFrames);
    put16(b, static_cast<uint16_t>(kPilotSuperframeFrames));
    put16(b, static_cast<uint16_t>(frame_symbols));
    put16(b, static_cast<uint16_t>(alloc.pilotCount()));
    put16(b, static_cast<uint16_t>(alloc.dataCount()));
    put16(b, static_cast<uint16_t>(alloc.reservedCount()));
    put16(b, static_cast<uint16_t>(groups));
    for (int m = 0; m < 64; ++m) put8(b, linkModeRefHeaderCopies(static_cast<uint8_t>(m)));
    for (size_t x : alloc.pilot_indices) put16(b, static_cast<uint16_t>(x));
    for (size_t x : alloc.data_indices) put16(b, static_cast<uint16_t>(x));
    for (size_t x : alloc.reserved_indices) put16(b, static_cast<uint16_t>(x));

    uint32_t h = kHashInit;
    const size_t nw = (b.size() + 3) / 4;
    for (size_t i = 0; i < nw; ++i) {
        uint32_t w = 0;
        for (size_t j = 0; j < 4; ++j) {
            const size_t q = 4 * i + j;
            if (q < b.size()) w |= static_cast<uint32_t>(b[q]) << (8 * j);
        }
        h = mix32(h, w, static_cast<uint32_t>(i));
    }
    id.h = mix32(h, static_cast<uint32_t>(b.size()), kHashEnd);
    id.c = crc32(b.data(), b.size());
    return id;
}

bool airKnownPlanSeeds(uint32_t h, uint32_t c, uint32_t& seed_p, uint32_t& seed_r) {
    for (const KnownPlan& k : kKnownPlans)
        if (k.h == h && k.c == c) { seed_p = k.seed_p; seed_r = k.seed_r; return true; }
    return false;
}

size_t airKnownPlanCount() { return sizeof(kKnownPlans) / sizeof(kKnownPlans[0]); }

void airKnownPlanKeys(size_t index, uint32_t& h, uint32_t& c, uint32_t& seed_p, uint32_t& seed_r) {
    if (index >= airKnownPlanCount()) throw std::out_of_range("airKnownPlanKeys: index past the table");
    const KnownPlan& k = kKnownPlans[index];
    h = k.h; c = k.c; seed_p = k.seed_p; seed_r = k.seed_r;
}

// ---------------------------------------------------------------------------
// The counter family
// ---------------------------------------------------------------------------

CounterFamily buildCounterFamily(uint64_t seed, size_t pilots) {
    CounterFamily f;
    const int P = static_cast<int>(pilots);
    int row[128];
    Rng rg(seed);
    for (int i = 0; i < 128; ++i) f.col[i] = row[i] = i;
    for (int i = 127; i > 0; --i) {
        std::swap(f.col[i], f.col[rg.u64() % static_cast<uint64_t>(i + 1)]);
        std::swap(row[i], row[rg.u64() % static_cast<uint64_t>(i + 1)]);
    }
    auto colOf = [&](int k) { return f.col[k % 128]; };
    auto rowSum = [&](int rw) {
        int s = 0;
        for (int k = 0; k < P; ++k) s += hadamard(rw, colOf(k));
        return s;
    };
    // |sum| / P <= 0.34 in integer form: 50 |sum| <= 17 P.
    auto passes = [&](int rw) { return 50 * std::abs(rowSum(rw)) <= 17 * P; };

    std::vector<int> cand;
    for (int i = 0; i < 128; ++i) {
        const int rw = row[i];
        if (rw == 0 || !passes(rw)) continue;
        cand.push_back(rw);
    }
    f.status = CounterFamilyStatus::NoConstruction;
    if (cand.size() < kPilotSuperframeFrames - 1) return f;
    int x62 = 0;
    for (size_t i = 0; i < kPilotSuperframeFrames - 2; ++i) {
        f.chosen.push_back(cand[i]);
        x62 ^= cand[i];
    }
    bool ok = false;
    for (size_t i = kPilotSuperframeFrames - 2; i < cand.size(); ++i) {
        const int rw = cand[i], X = x62 ^ rw;
        if (X == 0 || X == rw) continue;
        if (std::find(f.chosen.begin(), f.chosen.end(), X) != f.chosen.end()) continue;
        if (!passes(X)) continue;
        f.chosen.push_back(rw);
        f.wrap_row = X;
        ok = true;
        break;
    }
    if (!ok) { f.chosen.clear(); return f; }

    // r(f, k) and the signatures c(f, k) = row of boundary f.
    f.r.assign(kPilotSuperframeFrames * pilots, 1);
    std::vector<int8_t> cur(pilots, 1);
    for (size_t fr = 0; fr < kPilotSuperframeFrames; ++fr) {
        for (int k = 0; k < P; ++k) f.r[fr * pilots + static_cast<size_t>(k)] = cur[static_cast<size_t>(k)];
        if (fr + 1 < kPilotSuperframeFrames)
            for (int k = 0; k < P; ++k)
                cur[static_cast<size_t>(k)] = static_cast<int8_t>(cur[static_cast<size_t>(k)] * hadamard(f.chosen[fr], colOf(k)));
    }
    int max_cross = 0, max_sum = 0, dup = 0;
    std::vector<int8_t> sig(kPilotSuperframeFrames * pilots);
    for (size_t fr = 0; fr < kPilotSuperframeFrames; ++fr) {
        int s = 0;
        for (size_t k = 0; k < pilots; ++k) {
            sig[fr * pilots + k] = static_cast<int8_t>(f.r[fr * pilots + k] * f.r[((fr + 1) % kPilotSuperframeFrames) * pilots + k]);
            s += sig[fr * pilots + k];
        }
        max_sum = std::max(max_sum, std::abs(s));
    }
    for (size_t a = 0; a < kPilotSuperframeFrames; ++a)
        for (size_t b = a + 1; b < kPilotSuperframeFrames; ++b) {
            int s = 0;
            for (size_t k = 0; k < pilots; ++k) s += sig[a * pilots + k] * sig[b * pilots + k];
            const int c = std::abs(s);
            if (c == P) ++dup;
            max_cross = std::max(max_cross, c);
        }
    f.max_cross = static_cast<double>(max_cross) / P;
    f.max_sum = static_cast<double>(max_sum) / P;
    if (dup) f.status = CounterFamilyStatus::PairEqual;
    else if (3 * max_sum > P) f.status = CounterFamilyStatus::SumTooLarge;
    else f.status = CounterFamilyStatus::Ok;
    return f;
}

// ---------------------------------------------------------------------------
// The plan
// ---------------------------------------------------------------------------

std::string airPilotPlanLimits(const OFDMParams& p, size_t n_data, size_t P) {
    if (P < kMinPilotsPerPlan)
        return "this plan has " + std::to_string(P) + " pilots; the frame counter pattern needs at least " +
               std::to_string(kMinPilotsPerPlan) + " (with 4 to 7 pilots two counters cannot be told apart); a closer pilot spacing gives more";
    const size_t S = airFrameSymbols(p, n_data);
    if (S - 1 > kMaxWordPositions)
        return "this plan's frame has " + std::to_string(S) + " symbols; the pilot word code has " +
               std::to_string(kMaxWordPositions) + " positions and covers at most " +
               std::to_string(kMaxWordPositions + 1) + " symbols a frame";
    return {};
}

bool makeAirPilotPlan(const OFDMParams& p, AirPilotPlan& out, std::string& refusal, uint32_t interleaver_seed) {
    refusal.clear();
    const SubcarrierAllocation alloc = computeAllocation(p);
    const size_t P = alloc.pilotCount();
    refusal = airPilotPlanLimits(p, alloc.dataCount(), P);
    if (!refusal.empty()) return false;
    const size_t S = airFrameSymbols(p, alloc);
    std::vector<int> g1;
    airPilotGroups(alloc, 1, g1);
    size_t pns = 0;
    for (int g : g1) if (g >= 0) ++pns;
    const size_t G = airWordGroups(S, pns);

    AirPilotPlan q;
    q.fft_size = p.fft_size;
    q.cp_samples = p.cpLength();
    q.symbol_samples = p.symbolLength();
    q.sample_rate = p.sample_rate;
    q.pilots = P;
    q.data_cells = alloc.dataCount();
    q.reserved_cells = alloc.reservedCount();
    q.symbols = S;
    q.groups = G;
    airPilotGroups(alloc, G, q.group);
    q.stream_bin.resize(P);
    for (size_t k = 0; k < P; ++k) {
        long b = static_cast<long>(alloc.pilot_indices[k]);
        if (b >= static_cast<long>(p.fft_size / 2)) b -= static_cast<long>(p.fft_size);
        q.stream_bin[k] = static_cast<int>(b);
    }
    q.identity = airPlanIdentity(p, alloc, S, G, interleaver_seed);

    if (airKnownPlanSeeds(q.identity.h, q.identity.c, q.seed_p, q.seed_r)) {
        q.from_table = true;
        q.family = buildCounterFamily(q.seed_r, P);
        if (q.family.status != CounterFamilyStatus::Ok) {
            refusal = "the table seed " + std::to_string(q.seed_r) + " gives no valid counter family for " +
                      std::to_string(P) + " pilots";
            return false;
        }
    } else {
        q.seed_p = mix32(q.identity.h, q.identity.c, kTagPattern);
        const uint32_t base_r = mix32(q.identity.h, q.identity.c, kTagCounter);
        bool found = false;
        for (size_t t = 0; t < kSeedTries; ++t) {
            const uint32_t sr = mix32(base_r, static_cast<uint32_t>(t), kTagRetry);
            CounterFamily f = buildCounterFamily(sr, P);
            if (f.status == CounterFamilyStatus::Ok) {
                q.seed_r = sr;
                q.tries = t;
                q.family = std::move(f);
                found = true;
                break;
            }
        }
        if (!found) {
            refusal = "no counter family for " + std::to_string(P) + " pilots in " + std::to_string(kSeedTries) +
                      " hashed seeds";
            return false;
        }
    }

    q.p.assign(S * P, 1);
    for (size_t s = 0; s < S; ++s)
        for (size_t k = 0; k < P; ++k)
            q.p[s * P + k] = q.group[k] < 0 ? static_cast<int8_t>(1)
                                            : static_cast<int8_t>(airPilotPolarity(q.seed_p, static_cast<uint32_t>(s), static_cast<uint32_t>(k)));
    q.signature.assign(kPilotSuperframeFrames * P, 1);
    for (size_t f = 0; f < kPilotSuperframeFrames; ++f)
        for (size_t k = 0; k < P; ++k)
            q.signature[f * P + k] = static_cast<int8_t>(q.family.r[f * P + k] * q.family.r[((f + 1) % kPilotSuperframeFrames) * P + k]);
    out = std::move(q);
    return true;
}

// ---------------------------------------------------------------------------
// The word
// ---------------------------------------------------------------------------

uint8_t airWordEncode(unsigned mode, unsigned version) {
    if (mode > 63) throw std::invalid_argument("airWordEncode: mode must be 0 .. 63");
    if (version > 3) throw std::invalid_argument("airWordEncode: version must be 0 .. 3");
    static const int pos[6] = {0, 3, 4, 5, 6, 7};
    unsigned m = 0;
    for (int i = 0; i < 6; ++i) m |= ((mode >> i) & 1u) << pos[i];
    const unsigned b0 = (m >> 0) & 1u, b3 = (m >> 3) & 1u, b4 = (m >> 4) & 1u, b5 = (m >> 5) & 1u;
    const unsigned b6 = (m >> 6) & 1u, b7 = (m >> 7) & 1u;
    const unsigned v0 = version & 1u, v1 = (version >> 1) & 1u;
    m |= (b0 ^ b4 ^ v0) << 1;
    m |= (b0 ^ b3 ^ b5 ^ b6 ^ b7 ^ v1) << 2;
    return static_cast<uint8_t>(m);
}

void airWordDecode(uint8_t message, unsigned& mode, unsigned& version) {
    static const int pos[6] = {0, 3, 4, 5, 6, 7};
    mode = 0;
    for (int i = 0; i < 6; ++i) mode |= ((static_cast<unsigned>(message) >> pos[i]) & 1u) << i;
    version = static_cast<unsigned>(parity8(message & 0x13u)) + 2u * static_cast<unsigned>(parity8(message & 0xEDu));
}

bool airWordIsVersion0(uint8_t message) {
    unsigned mode = 0, version = 0;
    airWordDecode(message, mode, version);
    return version == 0;
}

uint8_t airWordColumn(size_t j) {
    if (j >= kWordColumns) throw std::out_of_range("airWordColumn: j must be below 80");
    return kCol[j];
}

int airWordCodeBit(uint8_t message, size_t j) { return parity8(message & airWordColumn(j)); }

std::vector<int8_t> airWordSigns(const AirPilotPlan& plan, uint8_t message) {
    const size_t S = plan.symbols, G = plan.groups;
    std::vector<int8_t> w(S * G, 1);
    for (size_t s = 1; s < S; ++s)
        for (size_t q = 0; q < G; ++q) {
            const size_t j = (s - 1) * G + q;
            const int c = parity8(message & airWordColumn(j)) ? -1 : 1;
            w[s * G + q] = static_cast<int8_t>(w[(s - 1) * G + q] * c);
        }
    return w;
}

namespace {
int fullSign(const AirPilotPlan& plan, const std::vector<int8_t>& w, uint32_t f, uint32_t s, size_t k) {
    if (s >= plan.symbols) throw std::out_of_range("pilot symbol index is past the end of the frame");
    if (k >= plan.pilots) throw std::out_of_range("pilot index is past the last pilot");
    const int fixed = plan.patternSign(s, k) * plan.counterSign(f % kPilotSuperframeFrames, k);
    if (plan.group[k] < 0) return fixed;   // a steady pilot carries no word
    return fixed * w[s * plan.groups + static_cast<size_t>(plan.group[k])];
}
} // namespace

int airPilotSign(const AirPilotPlan& plan, uint8_t message, uint32_t f, uint32_t s, size_t k) {
    return fullSign(plan, airWordSigns(plan, message), f, s, k);
}

struct AirPilotSigns::State {
    std::shared_ptr<const AirPilotPlan> plan;
    uint8_t word = 0;
    uint32_t frame = 0;
    std::vector<int8_t> w;
};

AirPilotSigns::AirPilotSigns(std::shared_ptr<const AirPilotPlan> plan, uint8_t message, uint32_t frame)
    : st_(std::make_shared<State>()) {
    if (!plan) throw std::invalid_argument("AirPilotSigns: no plan");
    st_->plan = std::move(plan);
    st_->frame = frame % static_cast<uint32_t>(kPilotSuperframeFrames);
    setWord(message);
}

void AirPilotSigns::setWord(uint8_t message) {
    st_->word = message;
    st_->w = airWordSigns(*st_->plan, message);
}
void AirPilotSigns::setFrame(uint32_t f) { st_->frame = f % static_cast<uint32_t>(kPilotSuperframeFrames); }
uint8_t AirPilotSigns::word() const { return st_->word; }
uint32_t AirPilotSigns::frame() const { return st_->frame; }
int AirPilotSigns::sign(uint32_t s, size_t k) const { return fullSign(*st_->plan, st_->w, st_->frame, s, k); }
void AirPilotSigns::fill(uint32_t s, std::vector<float>& out) const {
    out.resize(st_->plan->pilots);
    for (size_t k = 0; k < out.size(); ++k) out[k] = static_cast<float>(fullSign(*st_->plan, st_->w, st_->frame, s, k));
}
PilotSignSource AirPilotSigns::source() const {
    std::shared_ptr<State> st = st_;
    return [st](uint32_t s, std::vector<float>& out) {
        out.resize(st->plan->pilots);
        for (size_t k = 0; k < out.size(); ++k) out[k] = static_cast<float>(fullSign(*st->plan, st->w, st->frame, s, k));
    };
}

// ---------------------------------------------------------------------------
// Reads
// ---------------------------------------------------------------------------

void airWordAccumulate(const AirPilotPlan& plan, uint32_t s, const PilotValues& q_now,
                       const PilotValues& q_prev, PilotValues& x) {
    if (s == 0 || s >= plan.symbols) throw std::out_of_range("airWordAccumulate: s must be 1 .. S - 1");
    if (q_now.size() != plan.pilots || q_prev.size() != plan.pilots)
        throw std::invalid_argument("airWordAccumulate: wrong number of pilot values");
    if (x.size() != (plan.symbols - 1) * plan.groups)
        throw std::invalid_argument("airWordAccumulate: the soft vector must have (S - 1) G entries");
    std::complex<double>* xp = &x[(static_cast<size_t>(s) - 1) * plan.groups];
    for (size_t k = 0; k < plan.pilots; ++k) {
        if (plan.group[k] < 0) continue;
        const size_t q = static_cast<size_t>(plan.group[k]);
        const double b = static_cast<double>(plan.patternSign(s, k) * plan.patternSign(s - 1, k));
        xp[q] += b * (q_now[k] * std::conj(q_prev[k]));
    }
}

AirWordDecision decodeWord(const PilotValues& x) {
    if (x.size() > kWordColumns) throw std::invalid_argument("decodeWord: more than 80 entries");
    double yr[256], yi[256];
    std::fill(yr, yr + 256, 0.0);
    std::fill(yi, yi + 256, 0.0);
    double nrm = 0.0;
    for (size_t j = 0; j < x.size(); ++j) {
        const int bin = kCol[j] & 255;
        yr[bin] += x[j].real();
        yi[bin] += x[j].imag();
        nrm += std::norm(x[j]);
    }
    walshHadamard(yr, 256);
    walshHadamard(yi, 256);
    double b1 = -1.0, b2 = -1.0;
    int bi = 0;
    for (int m = 0; m < 256; ++m) {
        const double t = std::hypot(yr[m], yi[m]);
        if (t > b1) { b2 = b1; b1 = t; bi = m; }
        else if (t > b2) b2 = t;
    }
    AirWordDecision d;
    d.message = static_cast<uint8_t>(bi);
    d.margin = nrm > 0.0 ? (b1 - b2) / std::sqrt(nrm) : 0.0;
    d.passes = d.margin >= kWordMargin;
    return d;
}

PilotValues airBoundaryProduct(const std::vector<PilotValues>& q_prev, const std::vector<PilotValues>& q_next,
                               size_t first, size_t last) {
    if (last < first || last > q_prev.size() || last > q_next.size())
        throw std::invalid_argument("airBoundaryProduct: symbol range outside the frames");
    const size_t P = q_prev.empty() ? 0 : q_prev[0].size();
    PilotValues e(P, std::complex<double>(0.0, 0.0));
    for (size_t s = first; s < last; ++s)
        for (size_t k = 0; k < P; ++k) e[k] += q_next[s][k] * std::conj(q_prev[s][k]);
    return e;
}

std::vector<PilotValues> airSubBlockBoundaryProducts(const std::vector<PilotValues>& q_prev,
                                                     const std::vector<PilotValues>& q_next, size_t block) {
    if (block == 0) throw std::invalid_argument("airSubBlockBoundaryProducts: block must be positive");
    const size_t S = std::min(q_prev.size(), q_next.size());
    std::vector<PilotValues> out;
    for (size_t qb = 0; qb < S / block; ++qb) out.push_back(airBoundaryProduct(q_prev, q_next, qb * block, (qb + 1) * block));
    return out;
}

AirSlipGrid airSlipGrid(const AirPilotPlan& plan) {
    AirSlipGrid g;
    int kmin = plan.stream_bin.empty() ? 0 : plan.stream_bin[0], kmax = kmin;
    for (int b : plan.stream_bin) { kmin = std::min(kmin, b); kmax = std::max(kmax, b); }
    g.dmax = 250e-6 * static_cast<double>(plan.symbols) * static_cast<double>(plan.symbol_samples);
    g.step = 0.4 * static_cast<double>(plan.fft_size) / (kPi * static_cast<double>(kmax - kmin));
    g.half_points = static_cast<int>(std::ceil(g.dmax / g.step - 1e-9));
    g.points = 2 * g.half_points + 1;
    return g;
}

AirCounterDecision decideCounter(const AirPilotPlan& plan, const std::vector<PilotValues>& e, double dmax,
                                 double step, int fix_h, const std::vector<int>* boundary_of,
                                 const std::vector<double>* factor) {
    const size_t P = plan.pilots;
    const int SF = static_cast<int>(kPilotSuperframeFrames);
    for (const PilotValues& v : e)
        if (v.size() != P) throw std::invalid_argument("decideCounter: wrong number of pilots in a boundary vector");
    if (boundary_of && boundary_of->size() != e.size())
        throw std::invalid_argument("decideCounter: boundary_of must have one entry per vector");
    if (factor && factor->size() != e.size())
        throw std::invalid_argument("decideCounter: factor must have one entry per vector");
    AirCounterDecision d;
    const int nh = static_cast<int>(std::ceil(dmax / step - 1e-9));
    const int nD = 2 * nh + 1;
    d.T.assign(static_cast<size_t>(SF), 0.0);
    std::vector<double> t(static_cast<size_t>(SF) * static_cast<size_t>(nD), 0.0);
    std::vector<std::complex<double>> w(P);
    std::vector<double> vr(P), vi(P);
    // The 64 signatures side by side, pilot after pilot: all counters are summed
    // in one pass, each in the order of its pilots.
    constexpr size_t kRows = kPilotSuperframeFrames;
    std::vector<double> sign(P * kRows);
    for (size_t r = 0; r < kRows; ++r)
        for (size_t k = 0; k < P; ++k) sign[k * kRows + r] = static_cast<double>(plan.signature[r * P + k]);
    for (int i = 0; i < nD; ++i) {
        const double dl = (i - nh) * step;
        double turned = 0.0;   // the slip `w` was made for
        for (size_t b = 0; b < e.size(); ++b) {
            const double own = factor ? (*factor)[b] * dl : dl;
            if (b == 0 || own != turned) {
                for (size_t k = 0; k < P; ++k) w[k] = std::polar(1.0, -2.0 * kPi * plan.stream_bin[k] * own / static_cast<double>(plan.fft_size));
                turned = own;
            }
            const int bb = boundary_of ? (*boundary_of)[b] : static_cast<int>(b);
            double re[kRows] = {0.0}, im[kRows] = {0.0};
            for (size_t k = 0; k < P; ++k) {
                const std::complex<double> v = e[b][k] * w[k];
                vr[k] = v.real();
                vi[k] = v.imag();
            }
            if (!simd::signedSums64(sign.data(), vr.data(), vi.data(), P, re, im))
                for (size_t k = 0; k < P; ++k) {
                    const double* c = &sign[k * kRows];
                    for (size_t r = 0; r < kRows; ++r) re[r] += c[r] * vr[k];
                    for (size_t r = 0; r < kRows; ++r) im[r] += c[r] * vi[k];
                }
            for (int h = 0; h < SF; ++h) {
                const size_t r = static_cast<size_t>((h + bb) % SF);
                t[static_cast<size_t>(h) * static_cast<size_t>(nD) + static_cast<size_t>(i)] += re[r] * re[r] + im[r] * im[r];
            }
        }
    }
    int bh = 0, bi = 0;
    double bv = -1.0;
    for (int h = 0; h < SF; ++h)
        for (int i = 0; i < nD; ++i) {
            const double v = t[static_cast<size_t>(h) * static_cast<size_t>(nD) + static_cast<size_t>(i)];
            if (v > d.T[static_cast<size_t>(h)]) d.T[static_cast<size_t>(h)] = v;
            if ((fix_h < 0 || h == fix_h) && v > bv) { bv = v; bh = h; bi = i; }
        }
    d.best = bh;
    d.slip_index = bi;
    double dl = (bi - nh) * step;
    if (bi > 0 && bi + 1 < nD) {
        const size_t base = static_cast<size_t>(bh) * static_cast<size_t>(nD);
        const double a = t[base + static_cast<size_t>(bi) - 1], b = t[base + static_cast<size_t>(bi)], c = t[base + static_cast<size_t>(bi) + 1];
        const double den = a - 2.0 * b + c;
        if (den < 0.0) dl += step * 0.5 * (a - c) / den;
    }
    d.slip = dl;
    double tot = 0.0;
    for (const PilotValues& v : e) for (const auto& z : v) tot += std::norm(z);
    d.x = tot > 0.0 ? bv / (static_cast<double>(P) * tot) : 0.0;
    return d;
}

PilotValues airPilotValues(const ComplexBuf& last_pilot_values) {
    PilotValues v(last_pilot_values.size());
    for (size_t i = 0; i < v.size(); ++i) v[i] = std::complex<double>(last_pilot_values[i].real(), last_pilot_values[i].imag());
    return v;
}

} // namespace gw
