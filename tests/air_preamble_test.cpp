/**
 * @file air_preamble_test.cpp
 * @brief The padded preamble (OFDMModulator::appendPreamble) on the reference
 *        plans: its length against airPreamble(), the last samples bit-equal
 *        to generatePreamble(), the short part periodic in N/4 from sample 0,
 *        the pad's level, the taper on the first samples only, no allocation
 *        after the first call, and a control that fails on a pad shifted by
 *        one sample.
 *
 * A last section reports, without a gate, where PreambleSearch places the
 * first long body of the padded preamble and of generatePreamble's.
 */
#include "alloc_counter.hpp"
#include "air_frame.hpp"
#include "carrier_link.hpp"
#include "ofdm.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <new>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

constexpr double kPi = 3.14159265358979323846;

int g_failures = 0;

void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

struct Plan { const char* name; OFDMParams ofdm; };

std::vector<Plan> makePlans() {
    OFDMParams fft64;  fft64.fft_size = 64;  fft64.sample_rate = 12000; fft64.cp_samples = 8;
    OFDMParams ssb;    ssb.fft_size = 256;   ssb.sample_rate = 8000;
    CarrierRun run;    run.first_freq = -38; run.count = 77;
    ssb.explicit_runs = {run};
    OFDMParams fft128; fft128.fft_size = 128; fft128.sample_rate = 24000;
    OFDMParams def;
    OFDMParams fft1k;  fft1k.fft_size = 1024; fft1k.sample_rate = 48000;
    OFDMParams two;    two.fft_size = 256;   two.sample_rate = 8000;   // measured SSB plan
    two.cp_samples = 32;
    CarrierRun a; a.first_freq = -38; a.count = 38;
    CarrierRun b; b.first_freq = 1;   b.count = 38;
    two.explicit_runs = {a, b};
    return {{"FFT 64", fft64}, {"SSB", ssb}, {"FFT 128", fft128}, {"default", def},
            {"FFT 1024", fft1k}, {"SSB two runs", two}};
}

bool equalAt(const ComplexBuf& a, size_t ia, const ComplexBuf& b, size_t ib, size_t n) {
    if (ia + n > a.size() || ib + n > b.size()) return false;
    for (size_t i = 0; i < n; ++i)
        if (a[ia + i] != b[ib + i]) return false;
    return true;
}

/** x[i] == x[i + period] over the first `len` samples. */
bool periodic(const ComplexBuf& x, size_t len, size_t period) {
    if (len > x.size()) return false;
    for (size_t i = 0; i + period < len; ++i)
        if (x[i] != x[i + period]) return false;
    return true;
}

double meanPower(const ComplexBuf& x, size_t from, size_t to) {
    double s = 0.0;
    for (size_t i = from; i < to; ++i) s += std::norm(std::complex<double>(x[i].real(), x[i].imag()));
    return s / static_cast<double>(to - from);
}

ComplexBuf someSymbols(OFDMModulator& mod) {
    std::mt19937 rng(7);
    ComplexBuf syms(2 * mod.dataSubcarriers());
    for (ComplexSample& s : syms)
        s = ComplexSample((rng() & 1u) ? 0.7f : -0.7f, (rng() & 1u) ? 0.7f : -0.7f);
    ComplexBuf out;
    mod.modulateSymbols(syms.data(), syms.size(), out);
    return out;
}

void testPlan(const Plan& pl, size_t K, float taper) {
    const std::string tag = std::string(pl.name) + " K " + std::to_string(K) +
                            (taper > 0.f ? " tapered: " : ": ");
    const AirPreamble ap = airPreamble(airPlanFromOfdm(pl.ofdm), static_cast<uint32_t>(K));
    if (!ap.ok) { check(false, tag + "airPreamble refused: " + ap.reason); return; }
    const size_t short_part = static_cast<size_t>(ap.pad_samples + ap.short_block_samples);
    const size_t pad = static_cast<size_t>(ap.pad_samples);
    const size_t period = pl.ofdm.fft_size / 4;

    OFDMParams plain_p = pl.ofdm;
    plain_p.cp_window_taper_pct = 0.f;
    OFDMModulator plain(plain_p);
    const ComplexBuf today = plain.generatePreamble(K);
    ComplexBuf padded;
    plain.setSymbolIndex(5);
    plain.appendPreamble(K, short_part, padded);
    check(plain.symbolIndex() == 0, tag + "the pilot sequence does not restart");
    check(padded.size() == ap.padded_samples,
          tag + "length " + std::to_string(padded.size()) + ", airPreamble says " +
          std::to_string(ap.padded_samples));
    if (padded.size() != ap.padded_samples || padded.size() < today.size()) return;
    check(equalAt(padded, padded.size() - today.size(), today, 0, today.size()),
          tag + "the last samples differ from generatePreamble");
    check(periodic(padded, short_part, period), tag + "the short part is not N/4 periodic");

    // Level: whole periods of the pad against the short block.
    const size_t whole = pad / period * period;
    check(whole > 0, tag + "the pad holds no whole period");
    const double pad_power = meanPower(padded, pad - whole, pad);
    const double block_power = meanPower(padded, pad, short_part);
    check(std::fabs(pad_power / block_power - 1.0) < 1e-6, tag + "the pad's level differs");

    // Control: the pad one sample out of phase.
    ComplexBuf shifted = padded;
    for (size_t i = 0; i < pad; ++i) shifted[i] = padded[i + 1];
    check(!periodic(shifted, short_part, period), tag + "control: a shifted pad passes");

    // Appended after existing samples, a second time, with no allocation.
    ComplexBuf again;
    again.reserve(3 + padded.size());
    again.assign(3, ComplexSample(2.f, 3.f));
    g_allocs = 0;
    g_count_allocs = true;
    plain.appendPreamble(K, short_part, again);
    g_count_allocs = false;
    check(g_allocs == 0, tag + "a later call allocates");
    check(again.size() == 3 + padded.size() && again[0] == ComplexSample(2.f, 3.f) &&
          again[2] == ComplexSample(2.f, 3.f) && equalAt(again, 3, padded, 0, padded.size()),
          tag + "appending to a filled buffer differs");

    // The taper (off under 3 samples of overlap) and the overlap-add with the
    // symbols before and after.
    OFDMParams shaped_p = pl.ofdm;
    shaped_p.cp_window_taper_pct = taper;
    size_t W = static_cast<size_t>(static_cast<float>(shaped_p.cpLength()) * (taper / 100.f) + 0.5f);
    if (W < 3) W = 0;

    OFDMModulator fresh(shaped_p);
    ComplexBuf alone;
    fresh.appendPreamble(K, short_part, alone);
    check(alone.size() == padded.size() && equalAt(alone, W, padded, W, padded.size() - W),
          tag + "the taper reaches past the first samples");
    for (size_t k = 0; k < W; ++k) {
        const float rise = static_cast<float>(
            0.5 * (1.0 - std::cos(kPi * static_cast<double>(k) / static_cast<double>(W))));
        check(std::abs(alone[k] - padded[k] * rise) < 1e-6f, tag + "the pad's head is not the ramp");
    }

    OFDMModulator m_today(shaped_p), m_padded(shaped_p);
    someSymbols(m_today);
    someSymbols(m_padded);
    const ComplexBuf after_today = m_today.generatePreamble(K);
    ComplexBuf after_padded;
    m_padded.appendPreamble(K, short_part, after_padded);
    OFDMModulator ref(shaped_p);
    const ComplexBuf ref_today = ref.generatePreamble(K);
    check(after_padded.size() == alone.size() && equalAt(after_padded, W, alone, W, alone.size() - W),
          tag + "a pending postfix reaches past the first samples");
    float tail_energy = 0.f;
    for (size_t k = 0; k < W; ++k) {
        const ComplexSample tail_today = after_today[k] - ref_today[k];
        const ComplexSample tail_padded = after_padded[k] - alone[k];
        check(std::abs(tail_today - tail_padded) < 1e-6f, tag + "the postfix is not added at sample 0");
        tail_energy += std::norm(tail_padded);
    }
    if (W > 0) check(tail_energy > 0.f, tag + "no postfix was pending");
    const ComplexBuf next_today = someSymbols(m_today);
    const ComplexBuf next_padded = someSymbols(m_padded);
    check(next_today == next_padded, tag + "the symbols after the preamble differ");
    if (K == 1) std::printf("  %-13s pad %4zu, ramp %2zu, length %zu (K 1)\n",
                            pl.name, pad, W, padded.size());
}

void testRefusals() {
    OFDMModulator mod{OFDMParams{}};
    const size_t block = 10 * (mod.params().fft_size / 4);
    auto refused = [&](size_t K, size_t n) {
        ComplexBuf out;
        try { mod.appendPreamble(K, n, out); } catch (const std::invalid_argument&) { return out.empty(); }
        return false;
    };
    check(refused(0, block), "no long symbol is accepted");
    check(refused(2, block - 1), "a short part under the short block is accepted");
    ComplexBuf out;
    mod.appendPreamble(2, block, out);
    check(out == mod.generatePreamble(2), "no pad: not generatePreamble");
}

// The built preamble is kept between calls: another count of long symbols must
// build it again.
void testLongSymbolChange() {
    OFDMModulator mod{OFDMParams{}};
    const size_t block = 10 * (mod.params().fft_size / 4);
    for (const size_t K : {2u, 5u, 1u, 5u}) {
        OFDMModulator fresh{OFDMParams{}};
        ComplexBuf kept, want;
        mod.appendPreamble(K, block + 64, kept);
        fresh.appendPreamble(K, block + 64, want);
        check(kept == want, "K " + std::to_string(K) + " after another K differs from a fresh modulator's");
    }
}

// -------------------------------------------------------------------------
// Where the search places the block (report only)
// -------------------------------------------------------------------------
struct Tally { size_t found = 0, at_true = 0, confirmed = 0; long worst = 0; };

void tally(Tally& t, const PreambleHit& h, long d_true) {
    if (!h.found) return;
    ++t.found;
    const long e = h.body_start - d_true;
    if (e == 0) ++t.at_true;
    if (std::labs(e) > std::labs(t.worst)) t.worst = e;
    if (h.confirmed) ++t.confirmed;
}

void reportSearch(const Plan& pl, size_t K, double esn0_db, size_t windows) {
    const OFDMParams& p = pl.ofdm;
    const AirPreamble ap = airPreamble(airPlanFromOfdm(p), static_cast<uint32_t>(K));
    if (!ap.ok) { check(false, ap.reason); return; }
    const bool noisy = std::isfinite(esn0_db);
    PreambleSearch search(p, K, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);

    OFDMModulator mod(p);
    const ComplexBuf today = mod.generatePreamble(K);
    ComplexBuf padded;
    mod.appendPreamble(K, static_cast<size_t>(ap.pad_samples + ap.short_block_samples), padded);

    // Es/N0 a cell of the active band, from generatePreamble's mean power.
    const SubcarrierAllocation a = computeAllocation(p);
    const double nact = static_cast<double>(a.data_indices.size() + a.pilot_indices.size());
    const double sigma2 = noisy ? meanPower(today, 0, today.size()) * p.fft_size /
                                  (nact * std::pow(10.0, esn0_db / 10.0)) : 0.0;

    // Both preambles end at the same sample, so the first long body does too.
    const size_t lead = static_cast<size_t>(ap.pad_samples) + 3 * search.tolerance() + 7;
    const size_t end = lead + today.size();
    const size_t W = end + search.windowOverlap();
    const long d_true = static_cast<long>(end - K * p.symbolLength() + p.cpLength());

    Tally t_today, t_padded;
    size_t same = 0;
    for (size_t w = 0; w < windows; ++w) {
        ComplexBuf noise(W, ComplexSample(0.f, 0.f));
        if (noisy) {
            std::mt19937 rng(1000u + static_cast<uint32_t>(w) * 7919u);
            std::normal_distribution<double> g(0.0, std::sqrt(sigma2 / 2.0));
            for (ComplexSample& v : noise)
                v = ComplexSample(static_cast<float>(g(rng)), static_cast<float>(g(rng)));
        }
        ComplexBuf x = noise, y = noise;
        for (size_t i = 0; i < today.size(); ++i) x[end - today.size() + i] += today[i];
        for (size_t i = 0; i < padded.size(); ++i) y[end - padded.size() + i] += padded[i];
        const PreambleHit hx = search.search(x.data(), x.size());
        const PreambleHit hy = search.search(y.data(), y.size());
        tally(t_today, hx, d_true);
        tally(t_padded, hy, d_true);
        if (hx.found == hy.found && hx.body_start == hy.body_start) ++same;
    }
    const std::string level = noisy ? "-4.37 dB" : "noiseless";
    for (int i = 0; i < 2; ++i) {
        const Tally& t = i ? t_padded : t_today;
        std::printf("  %-7s K %zu %-9s %-6s found %4zu, at the true start %4zu, confirmed %4zu, "
                    "worst offset %ld, of %zu\n", pl.name, K, level.c_str(), i ? "padded" : "today",
                    t.found, t.at_true, t.confirmed, t.worst, windows);
    }
    std::printf("  %-7s K %zu %-9s same answer in %zu of %zu\n", pl.name, K, level.c_str(), same, windows);
}

} // namespace

int main() {
    const std::vector<Plan> plans = makePlans();
    std::printf("padded preamble\n");
    for (const Plan& pl : plans)
        for (size_t K = 1; K <= 2; ++K)
            for (float taper : {0.f, 25.f})
                testPlan(pl, K, taper);
    testRefusals();
    testLongSymbolChange();

    std::printf("preamble search, first long body against the true start (report)\n");
    const double none = std::numeric_limits<double>::infinity();
    for (const Plan& pl : plans) {
        const std::string n = pl.name;
        const size_t K = n == "FFT 64" ? 5u : n == "default" ? 2u : 0u;   // mode 48 floor
        if (K == 0) continue;
        reportSearch(pl, K, none, 1);
        reportSearch(pl, K, -4.37, 1000);
    }

    if (g_failures) { std::printf("%d failure(s)\n", g_failures); return 1; }
    std::printf("all passed\n");
    return 0;
}
