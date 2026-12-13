/**
 * @file run_alloc_test.cpp
 * @brief Explicit run lists as a first-class allocation, the short training
 *        block, level normalization, and acquisition on a notched plan.
 *
 *  1. Validation: computeAllocation() and the preamble generators refuse a run
 *     list that is not an allocation (empty run, index out of range, not
 *     ascending, overlapping, touching, no data carrier), with a message.
 *  2. The long preamble is generated from the run table only. With no explicit
 *     list it is bit-identical to the construction it replaced (the old guard
 *     walk is reimplemented here), and an explicit list equal to the
 *     guard-derived runs gives the same preamble and the same allocation. The
 *     Zadoff-Chu sequence runs over the active carriers in ascending
 *     frequency across every gap.
 *  3. Short training block: exactly N/4-periodic, tones only on active bins
 *     whose signed index is a multiple of 4, power on every other bin at
 *     numerical zero (below -100 dB re a tone), for the default parameters,
 *     guard_left 12, 13, and 14, a notched list, and a list through index 0.
 *     The sign rule (shortCombSign) is checked, and the detector's metric is
 *     re-measured against the block it replaced.
 *  4. Level normalization (OFDMParams::normalize_level): data, long preamble,
 *     and short block at 0.1 RMS within 0.2 dB for four very different
 *     allocations; round trips unchanged (EVM noiseless and at a fixed data
 *     SNR).
 *  5. Round trips on an explicit single run through index 0 (split at the
 *     wrap) and on a one-sided run.
 *  6. Acquisition on a notched plan (gate G3): FFT 512 at 48 kHz, runs
 *     [-200, -88] and [88, 200], CP 64, 16-QAM, through a fractional-delay FIR
 *     at 0.0 .. 0.9 plus an integer offset, noiseless and at 15 dB, acquired
 *     the way the engine does (detectShortPreamble, fineSync, window half a CP
 *     early, processPreamble, demodulate), and the fractional-delay tracking
 *     check of link_impairment_test section 1 on the same plan.
 *
 * Run with:  ./run_alloc_test           everything, exits non-zero on failure
 */

#include "types.hpp"
#include "ofdm.hpp"
#include "fft_engine.hpp"
#include "symbol_mapper.hpp"
#include "zadoff_chu.hpp"
#include "papr_reducer.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_passed = 0;
int g_failed = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) { ++g_passed; std::printf("  [PASS] %s\n", (msg).c_str()); } \
        else      { ++g_failed; std::printf("  [FAIL] %s\n", (msg).c_str()); } \
    } while (0)

constexpr double kPi = 3.14159265358979323846;

std::string fmt(const char* f, double a) {
    char b[256]; std::snprintf(b, sizeof b, f, a); return b;
}
std::string fmt2(const char* f, double a, double b2) {
    char b[256]; std::snprintf(b, sizeof b, f, a, b2); return b;
}

CarrierRun run(int first, size_t count) {
    CarrierRun r; r.first_freq = first; r.count = count; return r;
}

// The notched plan of the design (SCA1 + SCA2 around a gap), scaled to a
// 512-point FFT at 48 kHz: runs [-200, -88] and [88, 200].
OFDMParams notchedPlan(Modulation m = Modulation::QAM16) {
    OFDMParams p;
    p.fft_size      = 512;
    p.sample_rate   = 48000;
    p.cp_samples    = 64;
    p.modulation    = m;
    p.explicit_runs = {run(-200, 113), run(88, 113)};
    return p;
}

// ---------------------------------------------------------------------------
// Signal helpers (the fractional-delay FIR is the one of
// link_impairment_test.cpp)
// ---------------------------------------------------------------------------

double blackmanHarris(double u) {
    if (u <= 0.0 || u >= 1.0) return 0.0;
    return 0.35875 - 0.48829 * std::cos(2 * kPi * u) +
           0.14128 * std::cos(4 * kPi * u) - 0.01168 * std::cos(6 * kPi * u);
}

// y[i] = x(i - d): a fractional delay of d samples (0 <= d < 1), 193-tap
// Blackman-Harris windowed sinc with unit DC gain.
ComplexBuf fracDelay(const ComplexBuf& x, double d) {
    if (d == 0.0) return x;
    const int K = 96;
    std::vector<double> h(2 * K + 1);
    double sum = 0.0;
    for (int n = -K; n <= K; ++n) {
        const double t = n - d;
        const double s = (std::fabs(t) < 1e-12) ? 1.0 : std::sin(kPi * t) / (kPi * t);
        h[static_cast<size_t>(n + K)] = s * blackmanHarris((t + K + 0.5) / (2.0 * K + 1.0));
        sum += h[static_cast<size_t>(n + K)];
    }
    for (auto& v : h) v /= sum;
    ComplexBuf y(x.size());
    const long len = static_cast<long>(x.size());
    for (long i = 0; i < len; ++i) {
        double re = 0.0, im = 0.0;
        for (int n = -K; n <= K; ++n) {
            const long j = i - n;
            if (j < 0 || j >= len) continue;
            const double w = h[static_cast<size_t>(n + K)];
            re += w * x[static_cast<size_t>(j)].real();
            im += w * x[static_cast<size_t>(j)].imag();
        }
        y[static_cast<size_t>(i)] =
            ComplexSample(static_cast<float>(re), static_cast<float>(im));
    }
    return y;
}

void addNoise(ComplexBuf& x, double sigma2, std::mt19937& rng) {
    if (sigma2 <= 0.0) return;
    std::normal_distribution<double> g(0.0, std::sqrt(sigma2 / 2.0));
    for (ComplexSample& v : x)
        v += ComplexSample(static_cast<float>(g(rng)), static_cast<float>(g(rng)));
}

struct Tx {
    ComplexBuf stream;       // preamble + payload + two silent symbols
    ComplexBuf points;       // transmitted data-carrier points, in order
    ComplexBuf body;         // the payload samples alone
    size_t     pre_len = 0;
    size_t     nd      = 0;
    size_t     nsym    = 0;
    double     payload_power = 0.0;   // mean |x|^2 over the payload
};

Tx buildTx(const OFDMParams& p, size_t nsym, uint32_t seed) {
    Tx t;
    OFDMModulator mod(p);
    SymbolMapper  mapper(p.modulation);
    t.nd   = mod.dataSubcarriers();
    t.nsym = nsym;
    const size_t bits = t.nd * mapper.bitsPerSymbol() * nsym;
    std::vector<uint8_t> payload((bits + 7) / 8);
    std::mt19937 rng(seed);
    for (auto& b : payload) b = static_cast<uint8_t>(rng() & 0xFF);
    mapper.mapBytes(payload.data(), bits, t.points);

    const ComplexBuf pre = mod.generatePreamble();
    mod.modulateSymbols(t.points.data(), t.points.size(), t.body);
    t.pre_len = pre.size();
    t.stream  = pre;
    t.stream.insert(t.stream.end(), t.body.begin(), t.body.end());
    t.stream.insert(t.stream.end(), 2 * p.symbolLength(), ComplexSample(0.f, 0.f));

    double e = 0.0;
    for (const ComplexSample& s : t.body) e += static_cast<double>(std::norm(s));
    t.payload_power = t.body.empty() ? 0.0 : e / static_cast<double>(t.body.size());
    return t;
}

// Estimator under test: 0 = Wiener forced on, 1 = local interpolation only,
// 2 = Wiener with the engine's automatic per-preamble choice.
const char* estName(int e) {
    return e == 0 ? "Wiener on" : (e == 1 ? "Wiener off" : "Wiener auto");
}

struct DemodOut {
    bool   ok      = false;
    double evm_db  = 999.0;
    double snr_est = 0.0;
    float  window  = 0.f;     // windowDelaySamples() after the preamble
};

// Drive the demodulator the way the engine does. `long_start` is the index in
// `rx` of the sample processPreamble() should see first (the CP start of the
// first long symbol, less the window set-back); the payload follows the two
// long symbols directly.
DemodOut demodStream(const OFDMParams& p, const ComplexBuf& rx, const Tx& tx,
                     long long_start, int est, size_t nsym) {
    DemodOut r;
    const size_t sym_len = p.symbolLength();
    OFDMDemodulator demod(p);
    if (est != 1) {
        demod.enableMMSE();
        demod.setWienerAutoSelect(est == 2);
    }
    { SROConfig s; s.ema_alpha = 0.30f; demod.enableSROTracking(s); }
    { FineTimingConfig c; demod.enableFineTiming(c); }

    if (long_start < 0 ||
        static_cast<size_t>(long_start) + 2 * sym_len > rx.size()) return r;
    ComplexBuf longp(rx.begin() + long_start,
                     rx.begin() + long_start + static_cast<long>(2 * sym_len));
    if (!demod.processPreamble(longp)) return r;
    r.snr_est = demod.snrEstimate();
    r.window  = demod.windowDelaySamples();

    const size_t nd = tx.nd;
    nsym = std::min(nsym, tx.nsym);
    long pos = long_start + static_cast<long>(2 * sym_len);
    double err = 0.0, ref = 0.0;
    for (size_t k = 0; k < nsym; ++k) {
        if (pos < 0 || pos + static_cast<long>(sym_len) > static_cast<long>(rx.size()))
            return r;
        ComplexBuf one(rx.begin() + pos, rx.begin() + pos + static_cast<long>(sym_len)), d;
        if (!demod.demodulate(one, d) || d.size() != nd) return r;
        for (size_t i = 0; i < nd; ++i) {
            const ComplexSample x = tx.points[k * nd + i];
            err += static_cast<double>(std::norm(d[i] - x));
            ref += static_cast<double>(std::norm(x));
        }
        pos += static_cast<long>(sym_len) + demod.takeTimingCorrection();
    }
    r.ok     = ref > 0.0;
    r.evm_db = 10.0 * std::log10(std::max(err / std::max(ref, 1e-30), 1e-30));
    return r;
}

// Known timing: the long preamble starts at short_total in the transmitted
// stream; the window is opened cp/2 early.
DemodOut demodKnown(const OFDMParams& p, const ComplexBuf& rx, const Tx& tx,
                    int est, size_t nsym) {
    const size_t short_total = 10 * (static_cast<size_t>(p.fft_size) / 4);
    return demodStream(p, rx, tx,
                       static_cast<long>(short_total) - static_cast<long>(p.cpLength() / 2),
                       est, nsym);
}

// ---------------------------------------------------------------------------
// 1. Validation
// ---------------------------------------------------------------------------

bool throwsInvalid(const OFDMParams& p, std::string* what = nullptr) {
    try { (void)computeAllocation(p); }
    catch (const std::invalid_argument& e) {
        if (what) *what = e.what();
        return true;
    }
    return false;
}

void testValidation() {
    std::printf("\n=== 1. Explicit run lists are validated ===\n");
    struct Case { const char* name; uint16_t n; std::vector<CarrierRun> runs; };
    const Case bad[] = {
        {"a run of zero carriers",                 256, {run(10, 0), run(40, 20)}},
        {"index below -N/2",                       256, {run(-129, 20)}},
        {"index above N/2 - 1",                    256, {run(120, 9)}},
        {"run starting above N/2 - 1",             256, {run(128, 1)}},
        {"runs out of order",                      256, {run(40, 20), run(-30, 20)}},
        {"overlapping runs",                       256, {run(10, 30), run(30, 20)}},
        {"touching runs (must be merged)",         256, {run(10, 20), run(30, 20)}},
        {"run contained in another",               256, {run(10, 40), run(20, 5)}},
        {"no data carrier (2-carrier run)",        256, {run(10, 2)}},
        {"no data carrier (two 2-carrier runs)",   256, {run(-40, 2), run(40, 2)}},
        {"count SIZE_MAX (overflow in first + count)", 256, {run(10, SIZE_MAX)}},
        {"count 2^63 (overflow in first + count)",     256, {run(-100, static_cast<size_t>(1) << 63)}},
        {"count above the FFT size",               256, {run(-128, 257)}},
    };
    for (const Case& c : bad) {
        OFDMParams p;
        p.fft_size = c.n;
        p.explicit_runs = c.runs;
        std::string what;
        const bool t = throwsInvalid(p, &what);
        const std::string m = std::string(c.name) + ": computeAllocation throws invalid_argument (\"" + what + "\")";
        CHECK(t && !what.empty(), m);
        // The preamble generators refuse the same lists. A list with no data
        // carrier is a valid run table, only not a valid allocation.
        bool gen_throws = false;
        try { (void)generatePreambleFreqDomain(p); }
        catch (const std::invalid_argument&) { gen_throws = true; }
        const bool table_ok = what.find("no data carrier") != std::string::npos;
        const std::string m2 = std::string(c.name) + ": generatePreambleFreqDomain " +
            (table_ok ? "accepts the run table" : "throws invalid_argument");
        CHECK(gen_throws == !table_ok, m2);
    }
    const Case good[] = {
        {"one run through index 0",       256, {run(-30, 70)}},
        {"index -N/2 .. N/2 - 1 (all)",   256, {run(-128, 256)}},
        {"two runs one carrier apart",    256, {run(10, 20), run(31, 20)}},
        {"single run of 3 (pilot, data, pilot)", 256, {run(50, 3)}},
    };
    for (const Case& c : good) {
        OFDMParams p;
        p.fft_size = c.n;
        p.explicit_runs = c.runs;
        bool ok = true;
        try { (void)computeAllocation(p); } catch (...) { ok = false; }
        const std::string m = std::string(c.name) + ": accepted";
        CHECK(ok, m);
    }
    // A run with no carrier at a multiple of 4 has no short-block comb; the
    // synchronizer only needs the long symbol and must still construct.
    {
        OFDMParams p;
        p.fft_size = 256;
        p.explicit_runs = {run(1, 3)};
        bool ok = true;
        try { OFDMSynchronizer sync(p); } catch (...) { ok = false; }
        const std::string ms = "synchronizer constructs for an allocation with no comb tone (indices 1..3)";
        CHECK(ok, ms);
    }
}

// ---------------------------------------------------------------------------
// 2. Long preamble from the run table
// ---------------------------------------------------------------------------

// The construction generatePreambleFreqDomain() had before it read the run
// table: a walk over the logical band [guardLeft, N - guardRight), DC nulled
// when asked, one Zadoff-Chu sequence over what it visits, each element times
// the fixed +-1 cover of its position (preambleCover).
ComplexBuf oldLongPreamble(const OFDMParams& p) {
    ComplexBuf freq(p.fft_size, ComplexSample(0.f, 0.f));
    const size_t N = p.fft_size;
    const size_t start = p.guardLeft();
    const size_t end   = N - p.guardRight();
    auto physBin = [N](size_t l) { return (l + N / 2) % N; };
    size_t n_active = 0;
    for (size_t i = start; i < end; ++i) {
        if (p.dc_null && physBin(i) == 0) continue;
        ++n_active;
    }
    if (n_active == 0) return freq;
    const ComplexBuf zc = zadoffChu(n_active, zadoffChuOptimalRoot(n_active));
    size_t k = 0;
    for (size_t i = start; i < end; ++i) {
        const size_t phys = physBin(i);
        if (p.dc_null && phys == 0) continue;
        freq[phys] = zc[k] * static_cast<float>(preambleCover(static_cast<uint32_t>(k)));
        ++k;
    }
    return freq;
}

// An explicit list with exactly the guard-derived runs (touching runs merged).
std::vector<CarrierRun> explicitFromGuards(const OFDMParams& p) {
    std::vector<CarrierRun> out;
    for (const CarrierRun& r : activeCarrierRuns(p)) {
        if (!out.empty() &&
            out.back().first_freq + static_cast<int>(out.back().count) == r.first_freq)
            out.back().count += r.count;
        else
            out.push_back(run(r.first_freq, r.count));
    }
    return out;
}

bool sameBits(const ComplexBuf& a, const ComplexBuf& b) {
    return a.size() == b.size() &&
           std::memcmp(a.data(), b.data(), a.size() * sizeof(ComplexSample)) == 0;
}

void testLongPreamble() {
    std::printf("\n=== 2. Long preamble from the run table ===\n");
    struct Cfg { const char* name; OFDMParams p; };
    std::vector<Cfg> cfgs;
    { OFDMParams p; cfgs.push_back({"FFT 256 default", p}); }
    { OFDMParams p; p.fft_size = 512; p.target_bw_hz = 40000.f;
      cfgs.push_back({"FFT 512 / 40 kHz target", p}); }
    { OFDMParams p; p.fft_size = 1024; p.guard_left = 12; p.guard_right = 30;
      cfgs.push_back({"FFT 1024 guards 12 / 30", p}); }
    { OFDMParams p; p.fft_size = 1024; p.guard_left = 13;
      cfgs.push_back({"FFT 1024 guard 13", p}); }
    { OFDMParams p; p.fft_size = 128; p.dc_null = false;
      cfgs.push_back({"FFT 128, DC not nulled", p}); }
    { OFDMParams p; p.fft_size = 4096; p.sample_rate = 192000;
      cfgs.push_back({"FFT 4096 / 192 kHz", p}); }
    { OFDMParams p; p.fft_size = 64; p.sample_rate = 8000; p.target_bw_hz = 2400.f;
      cfgs.push_back({"FFT 64 / 8 kHz / 2.4 kHz", p}); }
    for (const Cfg& c : cfgs) {
        const std::string m1 = std::string(c.name) +
            ": long preamble bit-identical to the covered guard walk";
        CHECK(sameBits(generatePreambleFreqDomain(c.p), oldLongPreamble(c.p)), m1);

        OFDMParams e = c.p;
        e.explicit_runs = explicitFromGuards(c.p);
        const std::string m2 = std::string(c.name) +
            ": the equal explicit list gives the same preamble";
        CHECK(sameBits(generatePreambleFreqDomain(e), generatePreambleFreqDomain(c.p)), m2);
        const SubcarrierAllocation a0 = computeAllocation(c.p);
        const SubcarrierAllocation a1 = computeAllocation(e);
        const std::string m3 = std::string(c.name) +
            ": ... and the same data, pilot, and pilot-value layout";
        CHECK(a0.data_indices == a1.data_indices &&
              a0.pilot_indices == a1.pilot_indices &&
              sameBits(a0.pilot_values, a1.pilot_values), m3);
    }

    // Zadoff-Chu over a notched list: element k of the sequence, times the
    // cover of position k, sits on the k-th active carrier in ascending
    // frequency, across the gap.
    {
        const OFDMParams p = notchedPlan();
        const ComplexBuf f = generatePreambleFreqDomain(p);
        const size_t N = p.fft_size;
        size_t n = 0;
        for (const CarrierRun& r : p.explicit_runs) n += r.count;
        const ComplexBuf zc = zadoffChu(n, zadoffChuOptimalRoot(n));
        size_t k = 0;
        bool ok = true, quiet = true;
        std::vector<bool> act(N, false);
        for (const CarrierRun& r : p.explicit_runs)
            for (size_t j = 0; j < r.count; ++j) {
                const int idx = r.first_freq + static_cast<int>(j);
                const size_t bin = static_cast<size_t>((idx + static_cast<int>(N)) % static_cast<int>(N));
                act[bin] = true;
                const ComplexSample want =
                    zc[k] * static_cast<float>(preambleCover(static_cast<uint32_t>(k)));
                ++k;
                if (std::abs(f[bin] - want) > 0.f) ok = false;
            }
        for (size_t b = 0; b < N; ++b)
            if (!act[b] && std::abs(f[b]) != 0.f) quiet = false;
        const std::string m1 = "notched plan: covered ZC element k on the k-th active carrier, ascending frequency";
        const std::string m2 = "notched plan: nothing in the notch, the guards, or at DC";
        CHECK(ok, m1);
        CHECK(quiet, m2);
    }
}

// ---------------------------------------------------------------------------
// 3. Short training block
// ---------------------------------------------------------------------------

// Reconstruction of the short block this release replaced (comb stepped by 4
// from the guard edge on the logical band, LCG signs), for the detector
// comparison below.
ComplexBuf oldShortBlock(const OFDMParams& p, size_t reps) {
    const size_t N = p.fft_size;
    ComplexBuf f(N, ComplexSample(0.f, 0.f));
    const size_t start = p.guardLeft(), end = N - p.guardRight();
    uint32_t seed = 0x87654321u;
    for (size_t i = start; i < end; i += 4) {
        const size_t phys = (i + N / 2) % N;
        if (p.dc_null && phys == 0) continue;
        seed = seed * 1103515245u + 12345u;
        f[phys] = ComplexSample((seed & 0x80000000u) ? 1.5f : -1.5f, 0.f);
    }
    FFTEngine fft(N);
    ComplexBuf td;
    fft.inverse(f, td);
    ComplexBuf out;
    for (size_t r = 0; r < reps; ++r)
        out.insert(out.end(), td.begin(), td.begin() + static_cast<long>(N / 4));
    return out;
}

void checkShortBlock(const std::string& name, const OFDMParams& p) {
    const size_t N = p.fft_size;
    const ComplexBuf block = generatePreambleTimeDomain(p, 10, 0);
    const std::vector<ShortCombTone> comb = shortCombTones(p);
    FFTEngine fft(N);
    ComplexBuf X;
    fft.forward(ComplexBuf(block.begin(), block.begin() + static_cast<long>(N)), X);

    std::vector<bool> is_tone(N, false), is_active(N, false);
    for (const CarrierRun& r : activeCarrierRuns(p))
        for (size_t j = 0; j < r.count; ++j) is_active[r.first_bin + j] = true;
    bool tones_ok = !comb.empty(), mult4 = true, active_only = true;
    double worst_tone_err = 0.0;
    const double tone_amp = shortCombAmplitude(p, computeAllocation(p));
    for (const ShortCombTone& t : comb) {
        is_tone[t.bin] = true;
        if (t.index % 4 != 0) mult4 = false;
        if (!is_active[t.bin]) active_only = false;
        worst_tone_err = std::max(worst_tone_err, static_cast<double>(std::abs(
            X[t.bin] - ComplexSample(t.sign * static_cast<float>(tone_amp), 0.f))));
    }
    // Every active carrier on a multiple of 4 is a tone: nothing is left out.
    size_t expect = 0;
    for (const CarrierRun& r : activeCarrierRuns(p))
        for (size_t j = 0; j < r.count; ++j)
            if ((r.first_freq + static_cast<int>(j)) % 4 == 0) ++expect;
    if (expect != comb.size()) tones_ok = false;

    // Power on every bin that is not a tone, relative to a tone's power:
    // guard, notch, inactive DC, and the active bins off the comb. The worst
    // one is also reported separately for the inactive bins.
    double worst_all = 0.0, worst_inactive = 0.0;
    const double tone_pw = tone_amp * tone_amp;
    for (size_t b = 0; b < N; ++b) {
        if (is_tone[b]) continue;
        const double rel = static_cast<double>(std::norm(X[b])) / tone_pw;
        worst_all = std::max(worst_all, rel);
        if (!is_active[b]) worst_inactive = std::max(worst_inactive, rel);
    }
    const double db_all = 10.0 * std::log10(std::max(worst_all, 1e-30));
    const double db_inact = 10.0 * std::log10(std::max(worst_inactive, 1e-30));

    // Exact periodicity of what is transmitted: all 10 repetitions equal.
    double per_err = 0.0;
    const size_t L = N / 4;
    for (size_t i = 0; i + L < block.size(); ++i)
        per_err = std::max(per_err, static_cast<double>(std::abs(block[i + L] - block[i])));

    CHECK(tones_ok && mult4 && active_only,
          name + ": comb = every active carrier at a multiple of 4 (" +
          std::to_string(comb.size()) + " tones), none elsewhere");
    CHECK(worst_tone_err < 1e-4,
          name + ": every tone is its sign times the comb amplitude in the N-point spectrum " +
          fmt("(worst error %.2e)", worst_tone_err));
    CHECK(db_inact < -100.0,
          name + ": power on inactive bins (guards, notches, DC) " +
          fmt("%.1f dB re a tone, below -100", db_inact));
    CHECK(db_all < -100.0,
          name + ": power on every non-tone bin, so the block is N/4-periodic " +
          fmt("(%.1f dB re a tone, below -100)", db_all));
    CHECK(per_err == 0.0, name + ": ten repetitions identical");
}

void testShortBlock() {
    std::printf("\n=== 3. Short training block ===\n");
    { OFDMParams p; checkShortBlock("FFT 256 default (guard 13)", p); }
    for (int gl : {12, 13, 14}) {
        OFDMParams p; p.guard_left = static_cast<uint16_t>(gl);
        checkShortBlock("FFT 256 guard_left " + std::to_string(gl), p);
    }
    { OFDMParams p; p.fft_size = 1024; p.sample_rate = 192000;
      checkShortBlock("FFT 1024 / 192 kHz default", p); }
    { OFDMParams p; p.fft_size = 256; p.target_bw_hz = 9600.f;
      checkShortBlock("FFT 256 / 9.6 kHz (guard 102, half-step offset)", p); }
    checkShortBlock("notched list [-200,-88] [88,200], FFT 512", notchedPlan());
    { OFDMParams p; p.fft_size = 256; p.explicit_runs = {run(-30, 70)};
      checkShortBlock("run through index 0 (-30..39), index 0 active", p);
      const auto comb = shortCombTones(p);
      bool zero_present = false;
      for (const auto& t : comb) if (t.index == 0) zero_present = true;
      const std::string m = "index 0 is a comb tone when it is active";
      CHECK(zero_present, m); }
    { OFDMParams p; p.fft_size = 256;
      const auto comb = shortCombTones(p);
      bool zero_present = false;
      for (const auto& t : comb) if (t.index == 0) zero_present = true;
      const std::string m = "index 0 is not a comb tone when it is inactive (default DC null)";
      CHECK(!zero_present, m); }
    { OFDMParams p; p.fft_size = 256; p.explicit_runs = {run(10, 20), run(60, 3)};
      // run(60,3) = 60,61,62: carries 60. run(10,20) = 10..29: 12,16,20,24,28.
      const auto comb = shortCombTones(p);
      const std::string m = "tones are the multiples of 4 inside the runs only (6 expected)";
      CHECK(comb.size() == 6, m); }

    // Sign rule. s(m) s(m+1) = e(m) for every m; s(0) = +1; a tone's sign is
    // the same whichever other tones exist.
    {
        bool prod_ok = (shortCombSign(0) == 1);
        for (int m = -80; m <= 80; ++m)
            if (shortCombSign(m) * shortCombSign(m + 1) != shortCombProduct(m)) prod_ok = false;
        const std::string m1 = "sign rule: s(0) = +1 and s(m) s(m+1) = e(m) for m in -80..80";
        CHECK(prod_ok, m1);
        bool indep = true;
        std::vector<OFDMParams> ps(3);
        ps[0].fft_size = 256;
        ps[1] = notchedPlan();
        ps[2].fft_size = 1024; ps[2].explicit_runs = {run(13, 74)};
        for (const OFDMParams& p : ps)
            for (const ShortCombTone& t : shortCombTones(p))
                if (static_cast<int>(t.sign) != shortCombSign(t.pos)) indep = false;
        const std::string m2 = "sign rule: every tone's sign is shortCombSign(m), in three different plans";
        CHECK(indep, m2);
        int plus = 0, minus = 0;
        for (int m = -200; m < 200; ++m) (shortCombProduct(m) > 0 ? plus : minus)++;
        const std::string m3 = "sign products are balanced " + fmt2("(%.0f of 400 are +1; %.0f are -1)", plus, minus);
        CHECK(plus > 150 && minus > 150, m3);
    }
}

// Detector metric: new block against the one it replaced, default config.
void testDetector() {
    std::printf("\n=== 3b. detectShortPreamble on the new block (default configuration) ===\n");
    OFDMParams p;                                  // FFT 256, 48 kHz, CP 1/8
    const size_t N = p.fft_size;
    OFDMSynchronizer sync(p);
    const ComplexBuf nb = generatePreambleTimeDomain(p, 10, 2);
    const ComplexBuf ob_short = oldShortBlock(p, 10);
    ComplexBuf ob(ob_short);
    ob.insert(ob.end(), nb.begin() + static_cast<long>(10 * N / 4), nb.end());
    auto build = [&](const ComplexBuf& pre, double snr_db, uint32_t seed) {
        ComplexBuf rx(300, ComplexSample(0.f, 0.f));
        rx.insert(rx.end(), pre.begin(), pre.end());
        rx.insert(rx.end(), 300, ComplexSample(0.f, 0.f));
        double pw = 0.0;
        for (const ComplexSample& s : pre) pw += static_cast<double>(std::norm(s));
        pw /= static_cast<double>(pre.size());
        std::mt19937 rng(seed);
        addNoise(rx, snr_db > 90.0 ? 0.0 : pw / std::pow(10.0, snr_db / 10.0), rng);
        return rx;
    };
    std::printf("  SNR dB   new metric (mean/min of 40)   old metric (mean)   timing err new/old (samples)\n");
    bool ok = true;
    for (double snr : {100.0, 20.0, 10.0, 5.0, 0.0, -3.0}) {
        double sn = 0.0, so = 0.0, mn = 1e9, en = 0.0, eo = 0.0;
        const int T = (snr > 90.0) ? 1 : 40;
        for (int t = 0; t < T; ++t) {
            SyncResult r;
            const ComplexBuf rxn = build(nb, snr, 100u + static_cast<uint32_t>(t));
            const ComplexBuf rxo = build(ob, snr, 100u + static_cast<uint32_t>(t));
            (void)sync.detectShortPreamble(rxn, r, 10);
            sn += r.timing_metric; mn = std::min(mn, static_cast<double>(r.timing_metric));
            en += std::fabs(r.timing_offset - static_cast<int>(300 + 10 * N / 4 + p.cpLength()));
            (void)sync.detectShortPreamble(rxo, r, 10);
            so += r.timing_metric;
            eo += std::fabs(r.timing_offset - static_cast<int>(300 + 10 * N / 4 + p.cpLength()));
        }
        sn /= T; so /= T; en /= T; eo /= T;
        std::printf("  %6.1f   %.3f / %.3f                  %.3f               %.1f / %.1f\n",
                    snr, sn, mn, so, en, eo);
        if (sn < so - 0.03) ok = false;
        if (snr > 90.0 && sn < 0.999) ok = false;
    }
    const std::string m1 =
        "detector plateau on the new block is no lower than on the old one "
        "(within 0.03) at every SNR, and 1.0 noiseless";
    CHECK(ok, m1);

    // Continuous data must stay below the engine's 0.5 trigger: its constant
    // pilot comb correlates at the same lag.
    const Tx tx = buildTx(p, 60, 5);
    double worst = 0.0;
    size_t windows = 0, fired = 0;
    for (size_t s0 = 0; s0 + 12 * (N / 4) + N / 4 <= tx.body.size(); s0 += 37) {
        ComplexBuf win(tx.body.begin() + static_cast<long>(s0),
                       tx.body.begin() + static_cast<long>(s0 + 12 * (N / 4) + N / 4));
        SyncResult r;
        ++windows;
        if (sync.detectShortPreamble(win, r, 10)) {
            ++fired;
            worst = std::max(worst, static_cast<double>(r.timing_metric));
        }
    }
    std::printf("  data-only stream, 60 symbols, windows every 37 samples: detector fired on %zu of %zu windows; "
                "highest timing metric of a firing window %.3f (0.000 when it never fired)\n",
                fired, windows, worst);
    // The engine's trigger is 0.5 (kMinShortPlateau in gui/audio_engine.cpp);
    // the previous measurement of this quantity was 0.26-0.27.
    const std::string m2 = "payload alone stays below the engine's 0.5 trigger " +
                           fmt("(detector fired on %.0f windows, highest metric when firing", static_cast<double>(fired)) +
                           fmt(" %.3f)", worst);
    CHECK(worst < 0.40, m2);
}

// ---------------------------------------------------------------------------
// 4. Level normalization
// ---------------------------------------------------------------------------

double rmsDb(double rms) { return 20.0 * std::log10(rms / static_cast<double>(OFDM_REFERENCE_RMS)); }

struct Levels { double data, lng, shrt; };

Levels measureLevels(const OFDMParams& p) {
    Levels L{};
    const size_t N = p.fft_size, cp = p.cpLength(), sl = N + cp;
    {   // 64 random 16-QAM symbols
        OFDMModulator mod(p);
        // Tone reservation: attach the reducer so the reserved tones carry
        // the peak-reduction energy the level calibration has to include.
        std::unique_ptr<PAPRReducer> reducer;
        if (p.papr_reserve_fraction > 0.f) {
            const SubcarrierAllocation al = computeAllocation(p);
            PAPRConfig pc;
            pc.enabled = true;
            pc.target_papr_db = 5.0f;
            pc.reserve_fraction = p.papr_reserve_fraction;
            reducer = std::make_unique<PAPRReducer>(
                N, 0, N, al.data_indices, al.pilot_indices, pc);
            reducer->useReservedTones(al.reserved_indices);
            mod.setPAPRReducer(reducer.get());
        }
        SymbolMapper mapper(Modulation::QAM16);
        const size_t n = mod.dataSubcarriers() * 64;
        std::vector<uint8_t> by(n * 4 / 8 + 1);
        std::mt19937 rng(7);
        for (auto& b : by) b = static_cast<uint8_t>(rng() & 0xFF);
        ComplexBuf pts, out;
        mapper.mapBytes(by.data(), n * 4, pts);
        mod.modulateSymbols(pts.data(), pts.size(), out);
        double e = 0.0; size_t cnt = 0;
        for (size_t s = 0; s + sl <= out.size(); s += sl)
            for (size_t i = 0; i < N; ++i) { e += static_cast<double>(std::norm(out[s + cp + i])); ++cnt; }
        L.data = std::sqrt(e / static_cast<double>(cnt));
    }
    {
        const ComplexBuf pre = generatePreambleTimeDomain(p, 0, 1);
        double e = 0.0;
        for (size_t i = cp; i < pre.size(); ++i) e += static_cast<double>(std::norm(pre[i]));
        L.lng = std::sqrt(e / static_cast<double>(N));
    }
    {
        const ComplexBuf pre = generatePreambleTimeDomain(p, 10, 0);
        double e = 0.0;
        for (const ComplexSample& s : pre) e += static_cast<double>(std::norm(s));
        L.shrt = std::sqrt(e / static_cast<double>(pre.size()));
    }
    return L;
}

struct LevelCase { const char* name; OFDMParams p; };

std::vector<LevelCase> levelCases() {
    std::vector<LevelCase> v;
    { OFDMParams p; v.push_back({"FFT 256 default guards (about 230 carriers)", p}); }
    { OFDMParams p; p.fft_size = 4096; p.sample_rate = 192000;
      p.explicit_runs = {run(-900, 300), run(250, 600)};
      v.push_back({"FFT 4096 / 192 kHz, two runs, 900 carriers", p}); }
    { OFDMParams p; p.fft_size = 64; p.sample_rate = 8000;
      p.explicit_runs = {run(2, 28)};
      v.push_back({"FFT 64 / 8 kHz, one-sided run of 28", p}); }
    { OFDMParams p = notchedPlan(); v.push_back({"FFT 512 notched plan, 226 carriers", p}); }
    { OFDMParams p; p.papr_reserve_fraction = 0.1f;
      v.push_back({"FFT 256 default guards, PAPR reserved tones 10 %", p}); }
    return v;
}

// The unscaled preamble from its definition: `reps` periods of the comb block
// (tones of shortCombAmplitude() x sign on shortCombTones, inverse FFT, first
// N/4 samples repeated), then `longs` copies of CP + long-preamble body.
ComplexBuf referencePreamble(const OFDMParams& p, size_t reps, size_t longs) {
    FFTEngine fft(p.fft_size);
    const size_t N = p.fft_size, cp = p.cpLength();
    ComplexBuf out;
    ComplexBuf sf(N, ComplexSample(0.f, 0.f)), st;
    const float amp = static_cast<float>(shortCombAmplitude(p, computeAllocation(p)));
    for (const ShortCombTone& t : shortCombTones(p))
        sf[t.bin] = ComplexSample(t.sign * amp, 0.f);
    fft.inverse(sf, st);
    for (size_t r = 0; r < reps; ++r)
        for (size_t i = 0; i < N / 4; ++i) out.push_back(st[i]);
    const ComplexBuf lf = p.explicit_runs.empty() ? oldLongPreamble(p)
                                                  : generatePreambleFreqDomain(p);
    ComplexBuf lt;
    fft.inverse(lf, lt);
    for (size_t s = 0; s < longs; ++s) {
        for (size_t i = N - cp; i < N; ++i) out.push_back(lt[i]);
        out.insert(out.end(), lt.begin(), lt.end());
    }
    return out;
}

void testLevel() {
    std::printf("\n=== 4. Level normalization ===\n");
    std::printf("  allocation                                         off: data / long / short (dB re 0.1)     on: data / long / short\n");
    for (const LevelCase& c : levelCases()) {
        OFDMParams off = c.p, on = c.p;
        off.normalize_level = false;
        on.normalize_level  = true;
        const Levels lo = measureLevels(off), ln = measureLevels(on);
        std::printf("  %-50s %+6.1f / %+6.1f / %+6.1f             %+6.2f / %+6.2f / %+6.2f\n",
                    c.name, rmsDb(lo.data), rmsDb(lo.lng), rmsDb(lo.shrt),
                    rmsDb(ln.data), rmsDb(ln.lng), rmsDb(ln.shrt));
        const double worst = std::max({std::fabs(rmsDb(ln.data)), std::fabs(rmsDb(ln.lng)),
                                       std::fabs(rmsDb(ln.shrt))});
        const std::string m = std::string(c.name) + ": data, long preamble, short block within 0.2 dB of -20 dBFS " +
                              fmt("(worst %.3f dB)", worst);
        CHECK(worst <= 0.2, m);
        // Flag off: the short block has the data symbols' mean power as the
        // modulator transmits them (it was 3.2 dB under with a fixed comb
        // amplitude of 1.5).
        const double short_vs_data = rmsDb(lo.shrt) - rmsDb(lo.data);
        const std::string m0 = std::string(c.name) + ": normalize_level = false, short block against the data symbols " +
                               fmt("%+.3f dB (within 0.1 dB of 0)", short_vs_data);
        CHECK(std::fabs(short_vs_data) <= 0.1, m0);
        // Default off: the output is exactly the unscaled construction, built
        // here from its definition (comb tones at shortCombAmplitude(), long
        // preamble from the run table) and not by the generator under test.
        const bool same = sameBits(generatePreambleTimeDomain(off, 10, 2),
                                   referencePreamble(c.p, 10, 2));
        const std::string m2 = std::string(c.name) +
            ": normalize_level = false is the unscaled preamble, bit for bit";
        CHECK(same, m2);
    }

    // Round trip: noiseless and at a fixed data SNR, normalized against not.
    std::printf("\n  round trip, 16-QAM, 40 symbols, known timing, local estimator and Wiener:\n");
    for (const LevelCase& c : levelCases()) {
        OFDMParams off = c.p, on = c.p;
        off.normalize_level = false;
        on.normalize_level  = true;
        const Tx txo = buildTx(off, 40, 21), txn = buildTx(on, 40, 21);
        for (int est : {1, 0}) {
            const DemodOut a = demodKnown(off, txo.stream, txo, est, 40);
            const DemodOut b = demodKnown(on,  txn.stream, txn, est, 40);
            const std::string m = std::string(c.name) + " (" + estName(est) + "), noiseless EVM " +
                fmt2("off %.1f dB, on %.1f dB: both below -60", a.evm_db, b.evm_db);
            CHECK(a.ok && b.ok && a.evm_db < -60.0 && b.evm_db < -60.0, m);

            // Same data SNR (20 dB, per carrier at unit constellation power):
            // noise per sample sigma^2 = scale^2 / (N * snr).
            const double snr = 100.0;
            const double N = c.p.fft_size;
            const LevelScales so = levelScales(off, computeAllocation(off));
            const LevelScales sn = levelScales(on,  computeAllocation(on));
            double evm_o = 0.0, evm_n = 0.0, snr_o = 0.0, snr_n = 0.0;
            const int T = 6;
            for (int t = 0; t < T; ++t) {
                std::mt19937 r1(500u + static_cast<uint32_t>(t));
                ComplexBuf rxo = txo.stream, rxn = txn.stream;
                addNoise(rxo, static_cast<double>(so.data) * so.data / (N * snr), r1);
                std::mt19937 r2(500u + static_cast<uint32_t>(t));
                addNoise(rxn, static_cast<double>(sn.data) * sn.data / (N * snr), r2);
                const DemodOut x = demodKnown(off, rxo, txo, est, 40);
                const DemodOut y = demodKnown(on,  rxn, txn, est, 40);
                evm_o += x.evm_db; evm_n += y.evm_db; snr_o += x.snr_est; snr_n += y.snr_est;
            }
            evm_o /= T; evm_n /= T; snr_o /= T; snr_n /= T;
            const std::string m2 = std::string(c.name) + " (" + estName(est) +
                ") at 20 dB data SNR, mean EVM " +
                fmt2("off %.2f dB, on %.2f dB", evm_o, evm_n) +
                fmt2(", SNR estimate off %.2f, on %.2f dB; EVM within 0.5 dB", snr_o, snr_n);
            CHECK(std::fabs(evm_o - evm_n) <= 0.5, m2);
            // The noise and SNR the preamble reports are in data-carrier
            // units with the flag on (processPreamble scales them by the
            // level ratio), so the estimate must not move with the flag.
            const std::string m3 = std::string(c.name) + " (" + estName(est) +
                ") SNR estimate " + fmt2("off %.2f dB, on %.2f dB: within 0.2 dB", snr_o, snr_n);
            CHECK(std::fabs(snr_o - snr_n) <= 0.2, m3);
        }
    }
}

// ---------------------------------------------------------------------------
// 5. Index 0 and one-sided plans
// ---------------------------------------------------------------------------

void testRoundTrips() {
    std::printf("\n=== 5. Explicit runs: through index 0, and one-sided ===\n");
    struct Cfg { const char* name; OFDMParams p; };
    std::vector<Cfg> cfgs;
    { OFDMParams p; p.fft_size = 256; p.explicit_runs = {run(-30, 70)};
      cfgs.push_back({"single run -30..39 through index 0 (split at the wrap)", p}); }
    { OFDMParams p; p.fft_size = 256; p.explicit_runs = {run(10, 90)};
      cfgs.push_back({"one-sided run 10..99, all positive", p}); }
    { OFDMParams p; p.fft_size = 256; p.explicit_runs = {run(-100, 90)};
      cfgs.push_back({"one-sided run -100..-11, all negative", p}); }
    for (const Cfg& c : cfgs) {
        const SubcarrierAllocation a = computeAllocation(c.p);
        if (c.p.explicit_runs[0].first_freq < 0 && c.p.explicit_runs[0].first_freq + 70 > 0) {
            const std::string m1 = std::string(c.name) + ": two internal runs, bin 0 is active";
            CHECK(a.runs.size() == 2 && a.runOfBin(0) == 1, m1);
        }
        const Tx tx = buildTx(c.p, 40, 33);
        for (int est : {1, 0, 2}) {
            const DemodOut r = demodKnown(c.p, tx.stream, tx, est, 40);
            const std::string m = std::string(c.name) + " (" + estName(est) + "), noiseless EVM " +
                                  fmt("%.1f dB, below -60", r.evm_db);
            CHECK(r.ok && r.evm_db < -60.0, m);
        }
        // Noisy: 20 dB data SNR per carrier; flat channel, so the EVM is the
        // noise (about -20 dB) plus a little channel-estimate noise.
        double evm = 0.0;
        const int T = 6;
        const LevelScales ls = levelScales(c.p, a);
        for (int t = 0; t < T; ++t) {
            std::mt19937 rng(900u + static_cast<uint32_t>(t));
            ComplexBuf rx = tx.stream;
            addNoise(rx, static_cast<double>(ls.data) * ls.data /
                         (static_cast<double>(c.p.fft_size) * 100.0), rng);
            evm += demodKnown(c.p, rx, tx, 2, 40).evm_db;
        }
        evm /= T;
        const std::string m = std::string(c.name) + ": EVM at 20 dB data SNR " +
                              fmt("%.2f dB, at most -17", evm);
        CHECK(evm <= -17.0, m);
    }
}

// ---------------------------------------------------------------------------
// 6. Acquisition on the notched plan (G3)
// ---------------------------------------------------------------------------

struct Acq {
    bool   found      = false;
    double timing_err = 0.0;     // fineSync position minus true body start (samples)
    float  window     = 0.f;
    double evm_db     = 999.0;
};

// The engine's acquire(): detectShortPreamble, fineSync in the narrow window
// around its estimate (the wide scan when that fails), the window half a CP
// before the correlation peak, processPreamble, then the payload.
Acq acquireLikeEngine(const OFDMParams& p, const ComplexBuf& rx, const Tx& tx,
                      double true_body, int est) {
    Acq a;
    const size_t cp = p.cpLength();
    OFDMSynchronizer sync(p);
    SyncResult sr;
    constexpr float kMinShortPlateau = 0.5f;    // gui/audio_engine.cpp
    constexpr float kMinZcMetric     = 0.45f;   // gui/audio_engine.cpp
    if (!sync.detectShortPreamble(rx, sr, 10) || sr.timing_metric < kMinShortPlateau)
        return a;
    SyncResult fr;
    bool found = sync.fineSync(rx, sr.timing_offset, fr) && fr.valid &&
                 fr.timing_metric >= kMinZcMetric;
    if (!found)
        found = sync.fineSync(rx, static_cast<int>(rx.size() / 2), fr, rx.size()) &&
                fr.valid && fr.timing_metric >= kMinZcMetric;
    if (!found) return a;
    a.timing_err = static_cast<double>(fr.timing_offset) - true_body;
    const long peak_long = static_cast<long>(fr.timing_offset) - static_cast<long>(cp);
    const long backoff = std::min(static_cast<long>(cp / 2), std::max(0L, peak_long));
    const DemodOut d = demodStream(p, rx, tx, peak_long - backoff, est, tx.nsym);
    a.found  = d.ok;
    a.window = d.window;
    a.evm_db = d.evm_db;
    return a;
}

void testNotchedAcquisition() {
    std::printf("\n=== 6. Notched plan: fractional-delay tracking and acquisition (G3) ===\n");
    const OFDMParams p = notchedPlan();                  // FFT 512, CP 64, 16-QAM
    const size_t short_total = 10 * (p.fft_size / 4);

    // 6a. link_impairment_test section 1 on this plan: known timing, window
    // cp/2 early, noiseless, 48 symbols, fractional delay 0.0 .. 0.9.
    {
        const Tx tx = buildTx(p, 48, 11);
        std::printf("  tracking, known timing (EVM dB by delay):\n");
        for (int est = 0; est < 3; ++est) {
            double worst = -999.0;
            std::printf("    %-12s", estName(est));
            for (int di = 0; di < 10; ++di) {
                const ComplexBuf rx = fracDelay(tx.stream, di / 10.0);
                const DemodOut r = demodKnown(p, rx, tx, est, 48);
                std::printf(" %7.1f", r.evm_db);
                worst = std::max(worst, r.ok ? r.evm_db : 999.0);
            }
            std::printf("\n");
            // Same -40 dB gate as link_impairment_test section 1 (its
            // measured worst for FFT 512 CP 1/8, the same CP, was -65.9 dB).
            const std::string m = std::string("notched plan, fractional delay 0.0..0.9, ") +
                estName(est) + fmt(": worst EVM %.1f dB, gate -40", worst);
            CHECK(worst <= -40.0, m);
        }
    }

    // 6b. Acquisition. Transmit preamble plus 40 symbols; fractional delay,
    // an integer offset (100 .. 299 samples of lead-in), then noiseless and
    // 15 dB per-sample SNR (noise power relative to the payload's mean power)
    // over 20 seeds. The comparison for each noise draw is the same stream
    // received with the position known.
    const Tx tx = buildTx(p, 40, 12);
    const int kSeeds = 20;
    std::printf("\n  acquisition (engine order), delays 0.0 .. 0.9, 16-QAM, 40 symbols\n");
    std::printf("  delay | noiseless: pos err, window, EVM  | 15 dB, 20 seeds: pos err min..max, window min..max, "
                "EVM mean/worst, worst excess over known timing\n");
    double worst_noiseless = -999.0, worst_excess = -999.0;
    int missed = 0;
    for (int di = 0; di < 10; ++di) {
        const double d = di / 10.0;
        const ComplexBuf delayed = fracDelay(tx.stream, d);
        auto assemble = [&](size_t lead) {
            ComplexBuf rx(lead, ComplexSample(0.f, 0.f));
            rx.insert(rx.end(), delayed.begin(), delayed.end());
            rx.insert(rx.end(), 200, ComplexSample(0.f, 0.f));
            return rx;
        };
        // noiseless
        const size_t lead0 = 137;
        const double true_body0 = static_cast<double>(lead0 + short_total + p.cpLength()) + d;
        const ComplexBuf rx0 = assemble(lead0);
        const Acq a0 = acquireLikeEngine(p, rx0, tx, true_body0, 2);
        if (!a0.found) ++missed;
        worst_noiseless = std::max(worst_noiseless, a0.found ? a0.evm_db : 999.0);

        double emin = 1e9, emax = -1e9, wmin = 1e9, wmax = -1e9, evm_sum = 0.0, evm_worst = -999.0;
        double excess_worst = -999.0;
        for (int sd = 0; sd < kSeeds; ++sd) {
            const size_t lead = 100 + static_cast<size_t>((sd * 37 + di * 11) % 200);
            const double true_body = static_cast<double>(lead + short_total + p.cpLength()) + d;
            ComplexBuf rx = assemble(lead);
            std::mt19937 rng(3000u + static_cast<uint32_t>(sd * 10 + di));
            addNoise(rx, tx.payload_power / std::pow(10.0, 1.5), rng);
            const Acq a = acquireLikeEngine(p, rx, tx, true_body, 2);
            const long known_body = std::lround(true_body);
            const DemodOut k = demodStream(p, rx, tx,
                known_body - static_cast<long>(p.cpLength()) - static_cast<long>(p.cpLength() / 2),
                2, tx.nsym);
            if (!a.found || !k.ok) { ++missed; continue; }
            emin = std::min(emin, a.timing_err); emax = std::max(emax, a.timing_err);
            wmin = std::min(wmin, static_cast<double>(a.window));
            wmax = std::max(wmax, static_cast<double>(a.window));
            evm_sum += a.evm_db; evm_worst = std::max(evm_worst, a.evm_db);
            excess_worst = std::max(excess_worst, a.evm_db - k.evm_db);
        }
        worst_excess = std::max(worst_excess, excess_worst);
        std::printf("  %.1f   | %+5.2f  %6.1f  %6.1f dB          | %+5.2f..%+5.2f  %6.1f..%6.1f  %6.2f / %6.2f dB  %+5.2f dB\n",
                    d, a0.timing_err, static_cast<double>(a0.window), a0.evm_db,
                    emin, emax, wmin, wmax, evm_sum / kSeeds, evm_worst, excess_worst);
    }
    const std::string m1 = "every acquisition found the preamble (noiseless and 15 dB, " +
                           std::to_string(10 * (kSeeds + 1)) + " trials)";
    CHECK(missed == 0, m1);
    // Gate: -35 dB noiseless. The measured worst is printed above; the floor
    // is the test's own FIR tails (see link_impairment_test).
    const std::string m2 = "noiseless: worst EVM " + fmt("%.1f dB, gate -35", worst_noiseless);
    CHECK(worst_noiseless <= -35.0, m2);
    const std::string m3 = "15 dB: worst EVM excess over known timing " +
                           fmt("%+.2f dB, gate 1.5", worst_excess);
    CHECK(worst_excess <= 1.5, m3);
}

// ---------------------------------------------------------------------------
// 7. Window-offset search: jitter on the default plan, split runs, short runs
// ---------------------------------------------------------------------------

// rms error of the window position after processPreamble() against the same
// stream received without noise, over fractional delays 0.1, 0.3 ... 0.9 and
// `trials` noise draws each. `snr_db` is the SNR per carrier at unit
// constellation power, like the data-SNR tests above.
double windowJitterRms(const OFDMParams& p, double snr_db, int trials) {
    const Tx tx = buildTx(p, 2, 11);
    const SubcarrierAllocation a = computeAllocation(p);
    const double sigma2 = tx.payload_power * static_cast<double>(p.fft_size) /
                          static_cast<double>(a.dataCount() + a.pilotCount()) /
                          std::pow(10.0, snr_db / 10.0);
    double sse = 0.0;
    int n = 0;
    for (int di = 0; di < 5; ++di) {
        const ComplexBuf clean = fracDelay(tx.stream, 0.1 + 0.2 * di);
        const DemodOut ref = demodKnown(p, clean, tx, 1, 2);
        for (int t = 0; t < trials; ++t) {
            ComplexBuf rx = clean;
            std::mt19937 rng(1000u + static_cast<uint32_t>(t * 7 + di));
            addNoise(rx, sigma2, rng);
            const DemodOut r = demodKnown(p, rx, tx, 1, 2);
            const double e = static_cast<double>(r.window) - static_cast<double>(ref.window);
            sse += e * e;
            ++n;
        }
    }
    return std::sqrt(sse / n);
}

void testWindowSearch() {
    std::printf("\n=== 7. Window-offset search: runs next to each other are one band ===\n");
    struct Cfg { const char* name; OFDMParams p; };
    std::vector<Cfg> cfgs;
    { OFDMParams p; cfgs.push_back({"FFT 256 default guards (2 runs split at DC)", p}); }
    { OFDMParams p; p.fft_size = 512; p.sample_rate = 48000; p.cp_samples = 64;
      p.explicit_runs = {run(-111, 222)};
      cfgs.push_back({"FFT 512 one run -111..110 through index 0", p}); }
    { OFDMParams p; p.fft_size = 512; p.sample_rate = 48000; p.cp_samples = 64;
      p.explicit_runs = {run(10, 222)};
      cfgs.push_back({"FFT 512 one-sided run 10..231 (one run)", p}); }
    { OFDMParams p = notchedPlan(); cfgs.push_back({"FFT 512 notched, [-200,-88] and [88,200]", p}); }
    { OFDMParams p; p.fft_size = 512; p.sample_rate = 48000; p.cp_samples = 64;
      p.explicit_runs = {run(-120, 6), run(-30, 61), run(96, 6)};
      cfgs.push_back({"FFT 512 runs 6 + 61 + 6 (unequal)", p}); }
    { OFDMParams p; p.fft_size = 512; p.sample_rate = 48000; p.cp_samples = 64;
      for (int i = 0; i < 10; ++i) p.explicit_runs.push_back(run(-120 + 24 * i, 6));
      cfgs.push_back({"FFT 512 ten runs of 6 every 24 bins", p}); }

    // Measured before the change (per-run coarse search and per-run
    // regression, flat channel, 80 trials a point): default plan 0.038 samples
    // rms at 10 dB and 0.012 at 20 dB. The gates are those values: the default
    // allocation must be no worse than it was.
    const double kDefault10 = 0.038, kDefault20 = 0.012;
    std::printf("  allocation                                    groups  rms 10 dB   rms 20 dB   predicted 10 dB / 20 dB (samples)\n");
    for (size_t ci = 0; ci < cfgs.size(); ++ci) {
        const Cfg& c = cfgs[ci];
        const SubcarrierAllocation a = computeAllocation(c.p);
        const std::vector<size_t> grp = windowSearchGroups(a.runs);
        const size_t ng = grp.empty() ? 0 : grp.back() + 1;
        const double r10 = windowJitterRms(c.p, 10.0, 16);
        const double r20 = windowJitterRms(c.p, 20.0, 16);
        const double p10 = windowSearchJitterSamples(c.p, 10.0);
        const double p20 = windowSearchJitterSamples(c.p, 20.0);
        std::printf("  %-44s %6zu  %9.3f   %9.3f   %9.3f / %9.3f\n", c.name, ng, r10, r20, p10, p20);
        {
            // Measured predicted / measured ratio 1.0 to 1.56 on these six
            // allocations; the predictor is what derivePlan refuses on.
            const std::string mp = std::string(c.name) + ": predicted jitter vs measured " +
                fmt2("(10 dB ratio %.2f, 20 dB ratio %.2f, gate 0.85..1.7)", p10 / r10, p20 / r20);
            CHECK(p10 >= 0.85 * r10 && p10 <= 1.7 * r10 &&
                  p20 >= 0.85 * r20 && p20 <= 1.7 * r20, mp);
        }
        if (ci == 0) {
            const std::string m1 = std::string(c.name) + ": window rms at 10 dB " +
                fmt2("%.3f, gate %.3f samples (the value before the change)", r10, kDefault10);
            CHECK(r10 <= kDefault10, m1);
            const std::string m2 = std::string(c.name) + ": window rms at 20 dB " +
                fmt2("%.3f, gate %.3f samples (the value before the change)", r20, kDefault20);
            CHECK(r20 <= kDefault20, m2);
        }
    }
}

} // namespace

// ---------------------------------------------------------------------------
// 9. Pilot polarity
// ---------------------------------------------------------------------------

constexpr uint64_t kDefaultPilotHash = 0x414548982f575525ull;

uint64_t fnv64(const void* data, size_t bytes) {
    const uint8_t* b = static_cast<const uint8_t*>(data);
    uint64_t h = 0xcbf29ce484222325ull;
    for (size_t i = 0; i < bytes; ++i) { h ^= b[i]; h *= 0x100000001b3ull; }
    return h;
}

// The allocation's pilot values are the base values and do not move with the
// polarity; the transmitted pilot of symbol s is that value times
// pilotPolarity(s, k), read here from the spectrum of each transmitted body.
void testPilotPolarity() {
    std::printf("\n=== 9. Pilot polarity ===\n");
    struct Cfg { const char* name; OFDMParams p; };
    std::vector<Cfg> cfgs;
    { OFDMParams p; cfgs.push_back({"FFT 256 default", p}); }
    { OFDMParams p; p.fft_size = 64; p.sample_rate = 12000; p.cp_samples = 8;
      cfgs.push_back({"FFT 64 / 12 kHz", p}); }
    { OFDMParams p; p.fft_size = 1024; p.guard_left = 12; p.guard_right = 30;
      cfgs.push_back({"FFT 1024 guards 12 / 30", p}); }
    cfgs.push_back({"notched list [-200,-88] [88,200], FFT 512", notchedPlan()});

    // The default plan's pilot values, bit for bit (they are what they were
    // before the polarity existed: the polarity is applied on the way out).
    {
        const SubcarrierAllocation a = computeAllocation(OFDMParams{});
        const uint64_t h = fnv64(a.pilot_values.data(), a.pilot_values.size() * sizeof(ComplexSample));
        char hb[24];
        std::snprintf(hb, sizeof hb, "%016llx", static_cast<unsigned long long>(h));
        const std::string m = std::string("FFT 256 default: pilot values unchanged, hash ") + hb +
                              " (" + std::to_string(a.pilotCount()) + " pilots)";
        CHECK(h == kDefaultPilotHash, m);
    }

    for (const Cfg& c : cfgs) {
        const SubcarrierAllocation a = computeAllocation(c.p);
        const double amp = std::pow(10.0, static_cast<double>(c.p.pilot_boost_db) / 20.0);
        bool base_ok = a.pilotCount() > 0;
        for (const ComplexSample& v : a.pilot_values)
            base_ok = base_ok && v.imag() == 0.f && std::fabs(std::fabs(static_cast<double>(v.real())) - amp) < 1e-5;
        const std::string m0 = std::string(c.name) + ": pilot values are real +-" + std::to_string(amp);
        CHECK(base_ok, m0);

        OFDMModulator mod(c.p);
        const size_t nd = mod.dataSubcarriers(), N = c.p.fft_size, cp = c.p.cpLength(), sl = c.p.symbolLength();
        constexpr size_t S = 40;
        ComplexBuf pts(S * nd);
        std::mt19937 rng(0x504C);
        for (ComplexSample& v : pts)
            v = ComplexSample((rng() & 1u) ? 0.5f : -0.5f, (rng() & 1u) ? 0.5f : -0.5f);
        ComplexBuf out;
        mod.modulateSymbols(pts.data(), pts.size(), out);
        FFTEngine fft(N);
        double pil_err = 0.0, data_err = 0.0;
        size_t same_as_prev = 0, pairs = 0;
        std::vector<float> sg, prev;
        for (size_t s = 0; s < S; ++s) {
            const ComplexBuf body(out.begin() + static_cast<ptrdiff_t>(s * sl + cp),
                                  out.begin() + static_cast<ptrdiff_t>(s * sl + cp + N));
            ComplexBuf spec;
            fft.forward(body, spec);
            pilotPolarities(a, static_cast<uint32_t>(s), sg);
            for (size_t k = 0; k < a.pilotCount(); ++k) {
                const double pol = static_cast<double>(sg[k]);
                if (s > 0) { ++pairs; same_as_prev += sg[k] == prev[k]; }
                const std::complex<double> want = std::complex<double>(a.pilot_values[k]) * pol;
                pil_err = std::max(pil_err, std::abs(std::complex<double>(spec[a.pilot_indices[k]]) - want) / std::abs(want));
            }
            for (size_t i = 0; i < nd; ++i)
                data_err = std::max(data_err, static_cast<double>(std::abs(spec[a.data_indices[i]] - pts[s * nd + i])));
            prev = sg;
        }
        const std::string m1 = std::string(c.name) + ": transmitted pilots are the base values times the sequence (largest relative error " +
                               fmt("%.1e", pil_err) + "), data cells untouched (" + fmt("%.1e", data_err) + ")";
        CHECK(pil_err < 1e-4 && data_err < 1e-4, m1);
        const double frac = pairs ? static_cast<double>(same_as_prev) / static_cast<double>(pairs) : 1.0;
        const std::string m2 = std::string(c.name) + ": " + fmt("%.3f", frac) +
                               " of the pilots keep their sign from one symbol to the next (nothing repeats)";
        CHECK(pairs > 0 && frac > 0.40 && frac < 0.60, m2);
    }
}

int main() {
    testValidation();
    testLongPreamble();
    testShortBlock();
    testDetector();
    testLevel();
    testRoundTrips();
    testNotchedAcquisition();
    testWindowSearch();
    testPilotPolarity();
    std::printf("\n%d passed, %d failed\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
