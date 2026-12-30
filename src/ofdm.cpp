/**
 * @file ofdm.cpp
 * @brief OFDM Modulator / Demodulator / Synchronizer implementation
 *
 * KEY DESIGN DECISIONS (fixing v1 bugs):
 *
 * 1. FREQUENCY-DOMAIN PREAMBLE:
 *    The preamble is defined as known symbols in the frequency domain — a
 *    constant-amplitude Zadoff-Chu (CAZAC) sequence on the long preamble's
 *    active subcarriers (BPSK on the short preamble).
 *    TX: IFFT → add CP → transmit.
 *    RX: remove CP → FFT → divide by known freq symbols → channel estimate.
 *    This avoids the v1 bug where time-domain preamble was divided against
 *    frequency-domain FFT output. ZC's |X[k]|=1 keeps the Y/X channel-estimate
 *    divides well-conditioned and gives the time-domain long preamble a sharp
 *    autocorrelation peak for fine timing acquisition.
 *
 * 2. SINGLE ALLOCATION FUNCTION:
 *    computeAllocation() is the sole source of truth for which FFT bins
 *    are data vs pilot vs guard vs DC-null. Both TX and RX call it with
 *    the same OFDMParams.
 *
 * 3. COMPLEX BASEBAND ONLY:
 *    No legacy real-only paths. Everything is ComplexBuf.
 */

#include "ofdm.hpp"
#include "papr_reducer.hpp"
#include "zadoff_chu.hpp"
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <atomic>
#include <complex>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <memory>     // std::make_unique (not transitive under libc++)

namespace gw {

// =========================================================================
// PRNG for deterministic pilot/preamble sequences (must match TX & RX)
// =========================================================================

namespace {
/// Switch for the non-finite guards of the fine-timing loop (on in every build
/// but the one test that forces a stall).
std::atomic<bool> g_timing_guard{true};
inline bool timingGuardOn() { return g_timing_guard.load(std::memory_order_relaxed); }

/// Largest timing correction, in samples, that a loop will queue. Far beyond
/// any real move (a symbol is a few thousand samples at most) and small
/// enough that two of them add, and one of them negates, without overflow.
constexpr int kMaxTimingStep = 1 << 29;

/// Whole-sample part of `x` (truncated toward zero) as an int, saturated to
/// +-kMaxTimingStep. The conversion of a float outside the range of int, or of
/// a NaN, is undefined; this one is checked in floating point first. A NaN
/// has no direction and gives +kMaxTimingStep, a correction that discards
/// samples: with the loop guard switched off (a test seam) the failure then
/// stays the stall that the stall watchdog exists to catch.
inline int saturatingTruncate(float x) {
    constexpr float lim = static_cast<float>(kMaxTimingStep);
    if (std::isnan(x)) return kMaxTimingStep;
    if (x <= -lim) return -kMaxTimingStep;
    if (x >= lim) return kMaxTimingStep;
    return static_cast<int>(x);
}

/// a + b held inside +-kMaxTimingStep (both operands already are).
inline int saturatingAddStep(int a, int b) {
    const long long s = static_cast<long long>(a) + static_cast<long long>(b);
    if (s >  kMaxTimingStep) return  kMaxTimingStep;
    if (s < -kMaxTimingStep) return -kMaxTimingStep;
    return static_cast<int>(s);
}

constexpr uint32_t PILOT_SEED    = 0xABCDEF01u;
// PREAMBLE_SEED retired: the long preamble's active-bin values are now a
// Zadoff-Chu (CAZAC) sequence (see generatePreambleFreqDomain), not LCG-BPSK.
constexpr uint32_t SHORT_SEED    = 0x87654321u;

// LCG: same as glibc
inline uint32_t lcg(uint32_t s) { return s * 1103515245u + 12345u; }

// Generate a BPSK value from PRNG state
inline ComplexSample bpsk_from_seed(uint32_t seed, float amp) {
    float sign = (seed & 0x80000000u) ? 1.0f : -1.0f;
    return ComplexSample(sign * amp, 0.0f);
}

} // anonymous

// =========================================================================
// Subcarrier Allocation (SINGLE SOURCE OF TRUTH)
// =========================================================================

void pilotPolarities(const SubcarrierAllocation& a, uint32_t s, std::vector<float>& out) {
    const size_t np = a.pilotCount();
    out.resize(np);
    for (size_t k = 0; k < np; ++k)
        out[k] = static_cast<float>(pilotPolarity(s, static_cast<uint32_t>(k)));
    // The pilots within kSteadyPilotMaxIndex subcarriers of the carrier's own
    // index 0 keep +1. A pilot's signed index is its run's first_freq plus its
    // place in the run.
    for (const CarrierRun& run : a.runs) {
        for (size_t j = 0; j < run.pilot_count; ++j) {
            const size_t pos = a.pilot_order[run.pilot_begin + j];
            const long long f = static_cast<long long>(run.first_freq) +
                                (static_cast<long long>(a.pilot_indices[pos]) - static_cast<long long>(run.first_bin));
            if (f >= -kSteadyPilotMaxIndex && f <= kSteadyPilotMaxIndex) out[pos] = 1.0f;
        }
    }
}

SubcarrierAllocation computeAllocation(const OFDMParams& p) {
    // pilot_spacing == 1 makes EVERY active carrier a pilot: dataCount() comes
    // out 0 and the modulator's (n + data_per_sym - 1) / data_per_sym divides
    // by zero, which is an integer-divide fault no catch block can intercept.
    // Reject it here, at the single source of truth, so no caller — config
    // file, preset, or test — can construct that allocation.
    if (p.pilot_spacing < 2) {
        throw std::invalid_argument(
            "OFDM pilot_spacing must be at least 2 "
            "(1 makes every active carrier a pilot and leaves no data)");
    }

    // An explicit run list is refused with the reason when it cannot be an
    // allocation (bad count, index out of range, order, overlap, touching).
    validateExplicitRuns(p);

    SubcarrierAllocation a;
    const size_t N = p.fft_size;

    a.guard_left  = p.guardLeft();
    a.guard_right = p.guardRight();

    // The logical carrier index walks the OCCUPIED BAND edge-to-edge in
    // ascending frequency, with DC at logical N/2. Its physical IFFT bin is
    //     phys = (logical + N/2) mod N
    // (FFT natural order: DC = bin 0, +f in [1, N/2), -f in (N/2, N)).
    // Guards at the logical edges therefore sit at the PHYSICAL band edges
    // (around ±Nyquist) — which is what the guard / target_bw_hz math in
    // OFDMParams promises, and what the analog passband model (TX/RX LPF
    // cutoffs at signal_bw/2, real-IF up/downconversion at a center
    // frequency) requires.
    //
    // Previously the logical index was used as the physical bin DIRECTLY,
    // which inverted the layout: the guard hole sat uselessly around DC and
    // the active carriers ran out to ±Nyquist, so every passband path (HW
    // audio, vcable, the CLI's internal real-IF loopback) clipped most of the
    // signal in the LPFs and nothing decoded. The complex-baseband loopback is
    // bin-exact regardless of layout, which is why the GUI and the test suite
    // never noticed. This mapping also makes dc_null real: bin 0 (the
    // downconverter's DC/carrier-leak bin) actually carries no data or pilot.
    //
    // The consequence the rest of the receiver has to respect is that the
    // active carriers are then TWO contiguous runs — bins [gl+N/2, N) and
    // [1, N-gr-N/2) — with the DC null and the FFT wrap between them.
    // activeCarrierRuns() (types.hpp) is the single definition of that split.
    a.runs = activeCarrierRuns(p);
    a.run_of_bin.assign(N, -1);

    // With an explicit run list the guards of OFDMParams say nothing about
    // the band. guard_left / guard_right then report what they mean for the
    // allocation: the unused logical bins below the first and above the last
    // active carrier (logical index = signed index + N/2), the same quantity
    // the guard arithmetic produces for a guard-derived allocation.
    if (!p.explicit_runs.empty()) {
        const CarrierRun& lo = a.runs.front();
        const CarrierRun& hi = a.runs.back();
        a.guard_left  = static_cast<size_t>(lo.first_freq +
                                            static_cast<int>(N / 2));
        a.guard_right = static_cast<size_t>(static_cast<int>(N / 2) - 1 -
                        (hi.first_freq + static_cast<int>(hi.count) - 1));
    }

    const float pilot_amp = std::pow(10.0f, p.pilot_boost_db / 20.0f);
    uint32_t seed = PILOT_SEED;

    // Pilot values are tied to their bins; build (bin, value) pairs walking
    // the runs in ASCENDING-FREQUENCY order (so the LCG sequence stays
    // deterministic and TX/RX agree), then sort by physical bin so downstream
    // consumers that assume ascending indices (the PAPR carve's "sorted
    // ascending" invariant, the passband allocation contract test) keep
    // working. pilot_order maps frequency order back onto that sorted array.
    std::vector<std::pair<size_t, ComplexSample>> pilots_by_freq;
    std::vector<size_t> off;
    for (size_t r = 0; r < a.runs.size(); ++r) {
        CarrierRun& run = a.runs[r];
        runPilotOffsets(run.count, p.pilot_spacing, off);
        run.pilot_begin = pilots_by_freq.size();
        run.pilot_count = off.size();

        size_t oi = 0;
        for (size_t j = 0; j < run.count; ++j) {
            const size_t bin = run.first_bin + j;
            a.run_of_bin[bin] = static_cast<int32_t>(r);
            if (oi < off.size() && off[oi] == j) {
                seed = lcg(seed);
                pilots_by_freq.emplace_back(bin, bpsk_from_seed(seed, pilot_amp));
                ++oi;
            } else {
                a.data_indices.push_back(bin);
            }
        }
    }
    std::sort(a.data_indices.begin(), a.data_indices.end());

    const size_t np = pilots_by_freq.size();
    std::vector<std::pair<size_t, size_t>> by_bin;  // (bin, frequency-order index)
    by_bin.reserve(np);
    for (size_t k = 0; k < np; ++k)
        by_bin.emplace_back(pilots_by_freq[k].first, k);
    std::sort(by_bin.begin(), by_bin.end(),
              [](const std::pair<size_t, size_t>& x,
                 const std::pair<size_t, size_t>& y) {
                  return x.first < y.first;
              });
    a.pilot_indices.resize(np);
    a.pilot_values.resize(np);
    a.pilot_order.resize(np);
    for (size_t i = 0; i < np; ++i) {
        const size_t k = by_bin[i].second;
        a.pilot_indices[i] = by_bin[i].first;
        a.pilot_values[i]  = pilots_by_freq[k].second;
        a.pilot_order[k]   = i;
    }

    // PAPR tone reservation: carve uniformly-spaced DATA carriers out of the
    // data allocation into dedicated reserved (peak-reduction) tones. Done HERE
    // -- the single source of truth -- so TX and RX agree and neither maps nor
    // demaps data on reserved bins. Off (no carve) when papr_reserve_fraction
    // is 0, so the default allocation is byte-identical to before.
    if (p.papr_reserve_fraction > 0.f && a.data_indices.size() >= 2) {
        size_t total_active = a.data_indices.size() + a.pilot_indices.size();
        // A fraction above 1 reserves no more than 1 does (the count is
        // capped below); the clamp keeps the float-to-integer conversion in range.
        size_t n_reserve = static_cast<size_t>(std::ceil(
            std::min(p.papr_reserve_fraction, 1.f) * static_cast<float>(total_active)));
        n_reserve = std::min(n_reserve, a.data_indices.size() / 2);
        if (n_reserve == 0) n_reserve = 1;

        std::vector<bool> is_res(a.data_indices.size(), false);
        float step = static_cast<float>(a.data_indices.size()) /
                     static_cast<float>(n_reserve);
        for (size_t i = 0; i < n_reserve; ++i) {
            size_t di = static_cast<size_t>(static_cast<float>(i) * step + 0.5f);
            if (di >= a.data_indices.size()) di = a.data_indices.size() - 1;
            is_res[di] = true;
        }
        std::vector<size_t> keep;
        keep.reserve(a.data_indices.size());
        for (size_t di = 0; di < a.data_indices.size(); ++di) {
            if (is_res[di]) a.reserved_indices.push_back(a.data_indices[di]);
            else            keep.push_back(a.data_indices[di]);
        }
        a.data_indices.swap(keep);   // reserved/data both remain sorted ascending
    }

    // A run list is the caller's own construction, so a list that leaves no
    // data carrier (every carrier a pilot, or all of them PAPR tones) is an
    // error to report. Guard-derived allocations are not checked here:
    // modulateSymbols() already treats "no data carrier" as "no output", and
    // callers that build them from a configuration file rely on that.
    if (!p.explicit_runs.empty() && a.data_indices.empty())
        throw std::invalid_argument(
            "explicit_runs leave no data carrier (" +
            std::to_string(a.pilot_indices.size()) +
            " pilots, pilot_spacing " + std::to_string(p.pilot_spacing) + ")");

    return a;
}

// =========================================================================
// Preamble Generation — FREQUENCY DOMAIN FIRST
// =========================================================================

ComplexBuf generatePreambleFreqDomain(const OFDMParams& p) {
    // Known CAZAC (Zadoff-Chu) symbols on ALL active subcarriers (data + pilot
    // positions). ZC is constant-amplitude (|X[k]|=1) so channel estimation
    // (Y/X divides) and the long-preamble CFO estimator stay valid, while its
    // near-ideal periodic autocorrelation gives the time-domain long preamble a
    // sharp correlation peak for honest fineSync acquisition. TX generation and
    // RX reference both come from THIS function, so they stay bit-identical.
    ComplexBuf freq(p.fft_size, ComplexSample(0.f, 0.f));

    // The active bins come from activeCarrierRuns() and from nowhere else:
    // the same run table computeAllocation() builds the data and pilot layout
    // from, so the preamble occupies exactly the band the data does, with
    // the same gaps, for guard-derived and explicit allocations alike.
    validateExplicitRuns(p);
    const std::vector<CarrierRun> runs = activeCarrierRuns(p);

    // Count active bins so the ZC length matches the number of bins we
    // actually populate.
    size_t n_active = 0;
    for (const CarrierRun& r : runs) n_active += r.count;
    if (n_active == 0) return freq;

    // One length-n_active ZC sequence, optimal root (coprime to length, near
    // n_active/2 -> best off-peak autocorrelation suppression). Mapped in
    // ascending frequency onto the active bins, run after run, so the ZC
    // phase ramp stays contiguous along the occupied band and simply
    // continues across a gap (the DC null, or a notch).
    const ComplexBuf zc = zadoffChu(n_active, zadoffChuOptimalRoot(n_active));

    // Each carrier is multiplied by the fixed +-1 cover (preambleCover), which
    // turns the chirp of the bare Zadoff-Chu body into a sequence whose
    // correlation peak does not move with a carrier offset.
    size_t k = 0;
    for (const CarrierRun& r : runs)
        for (size_t j = 0; j < r.count; ++j, ++k)
            freq[r.first_bin + j] =
                zc[k] * static_cast<float>(preambleCover(static_cast<uint32_t>(k)));

    return freq;
}

// =========================================================================
// Short training block comb
// =========================================================================

int shortCombProduct(int m) {
    // lowbias32 integer hash of the comb position, offset so that m = 0 does
    // not hash to 0. Bit 0 of the mixed word is the sign.
    uint32_t x = static_cast<uint32_t>(m) + 0x9E3779B9u;
    x ^= SHORT_SEED;
    x ^= x >> 16;  x *= 0x7FEB352Du;
    x ^= x >> 15;  x *= 0x846CA68Bu;
    x ^= x >> 16;
    return (x & 1u) ? 1 : -1;
}

int shortCombSign(int m) {
    int s = 1;
    if (m > 0)      for (int k = 0; k < m; ++k)  s *= shortCombProduct(k);
    else if (m < 0) for (int k = m; k < 0; ++k)  s *= shortCombProduct(k);
    return s;
}

std::vector<ShortCombTone> shortCombTones(const OFDMParams& p) {
    validateExplicitRuns(p);
    std::vector<ShortCombTone> tones;
    for (const CarrierRun& r : activeCarrierRuns(p)) {
        for (size_t j = 0; j < r.count; ++j) {
            const int f = r.first_freq + static_cast<int>(j);
            if (f % 4 != 0) continue;
            ShortCombTone t;
            t.index = f;
            t.bin   = r.first_bin + j;
            t.pos   = f / 4;
            t.sign  = 1.f;
            tones.push_back(t);
        }
    }
    // Signs: running product of e(m) outward from m = 0, evaluated at the
    // tones' positions (ascending), so the cost is linear in the span.
    if (!tones.empty()) {
        const int lo = std::min(0, tones.front().pos);
        const int hi = std::max(0, tones.back().pos);
        std::vector<int> sg(static_cast<size_t>(hi - lo + 1), 1);
        for (int m = 1; m <= hi; ++m)
            sg[static_cast<size_t>(m - lo)] =
                sg[static_cast<size_t>(m - 1 - lo)] * shortCombProduct(m - 1);
        for (int m = -1; m >= lo; --m)
            sg[static_cast<size_t>(m - lo)] =
                sg[static_cast<size_t>(m + 1 - lo)] * shortCombProduct(m);
        for (ShortCombTone& t : tones)
            t.sign = static_cast<float>(sg[static_cast<size_t>(t.pos - lo)]);
    }
    return tones;
}

LevelScales levelScales(const OFDMParams& p, const SubcarrierAllocation& a) {
    LevelScales ls;
    if (!p.normalize_level || p.fft_size == 0) return ls;
    const double N = static_cast<double>(p.fft_size);
    const double ref = static_cast<double>(OFDM_REFERENCE_RMS);

    size_t n_active = 0;
    for (const CarrierRun& r : a.runs) n_active += r.count;
    const double pa = std::pow(10.0, static_cast<double>(p.pilot_boost_db) / 20.0);
    // The reserved (peak-reduction) tones are left out of the sum: they carry
    // whatever the reducer puts there. Measured (tests/run_alloc_test.cpp, FFT
    // 256, 10 % reserved, reducer at a 5 dB target): the data level is
    // +0.05 dB above the target, inside the 0.2 dB gate.
    const double data_sum = static_cast<double>(a.dataCount()) +
                            static_cast<double>(a.pilotCount()) * pa * pa;
    if (data_sum > 0.0)
        ls.data = static_cast<float>(ref * N / std::sqrt(data_sum));
    if (n_active > 0)
        ls.long_preamble = static_cast<float>(ref * N /
                           std::sqrt(static_cast<double>(n_active)));
    const size_t n_comb = shortCombTones(p).size();
    if (n_comb > 0) {
        const double amp = static_cast<double>(SHORT_COMB_AMPLITUDE);
        ls.short_preamble = static_cast<float>(ref * N /
            (amp * std::sqrt(static_cast<double>(n_comb))));
    }
    return ls;
}

double shortCombAmplitude(const OFDMParams& p, const SubcarrierAllocation& a) {
    const size_t n_comb = shortCombTones(p).size();
    const double pa = std::pow(10.0, static_cast<double>(p.pilot_boost_db) / 20.0);
    // The same sum levelScales() uses for the data symbols: the pilot boost is
    // counted, the reserved (peak-reduction) tones are not.
    const double data_sum = static_cast<double>(a.dataCount()) +
                            static_cast<double>(a.pilotCount()) * pa * pa;
    if (n_comb == 0 || !(data_sum > 0.0))
        throw std::invalid_argument(
            "short training block: no comb tone or no data carrier to match its level to");
    return std::sqrt(data_sum / static_cast<double>(n_comb));
}

std::vector<size_t> windowSearchGroups(const std::vector<CarrierRun>& runs) {
    std::vector<size_t> group(runs.size(), 0);
    for (size_t r = 1; r < runs.size(); ++r) {
        const long long gap = static_cast<long long>(runs[r].first_freq) -
            (static_cast<long long>(runs[r - 1].first_freq) +
             static_cast<long long>(runs[r - 1].count));
        const long long shorter = static_cast<long long>(
            std::min(runs[r - 1].count, runs[r].count));
        const long long limit = std::max<long long>(2, shorter / 8);
        group[r] = (gap <= limit) ? group[r - 1] : group[r - 1] + 1;
    }
    return group;
}

double windowSearchJitterSamples(const OFDMParams& p, double pilot_snr_db) {
    const SubcarrierAllocation a = computeAllocation(p);
    const std::vector<size_t> group = windowSearchGroups(a.runs);
    const size_t ng = group.empty() ? 0 : group.back() + 1;
    std::vector<double> sum(ng, 0.0), sum2(ng, 0.0);
    std::vector<size_t> cnt(ng, 0);
    size_t np = 0;
    for (size_t r = 0; r < a.runs.size(); ++r) {
        const CarrierRun& run = a.runs[r];
        for (size_t j = 0; j < run.pilot_count; ++j) {
            const size_t pos = a.pilot_order[run.pilot_begin + j];
            const double f = static_cast<double>(
                signedSubcarrier(a.pilot_indices[pos], p.fft_size));
            sum[group[r]] += f; sum2[group[r]] += f * f; ++cnt[group[r]];
            ++np;
        }
    }
    double b2 = 0.0;
    for (size_t g = 0; g < ng; ++g)
        if (cnt[g] > 0)
            b2 += sum2[g] - sum[g] * sum[g] / static_cast<double>(cnt[g]);
    if (np < 2 || !(b2 > 0.0)) return std::numeric_limits<double>::infinity();
    // The search averages the two long symbols, which doubles the SNR.
    const double snr = 2.0 * std::pow(10.0, pilot_snr_db / 10.0);
    return static_cast<double>(p.fft_size) / (2.0 * M_PI * std::sqrt(snr * b2));
}

ComplexBuf generatePreambleTimeDomain(const OFDMParams& p,
                                      size_t short_reps,
                                      size_t long_syms,
                                      FFTEngine& fft) {
    ComplexBuf preamble;

    const size_t N  = p.fft_size;
    const size_t cp = p.cpLength();

    // Level normalization (opt-in): scales for the sections below.
    LevelScales lev;
    const SubcarrierAllocation alloc = computeAllocation(p);
    if (p.normalize_level) lev = levelScales(p, alloc);

    // --- Short preamble: repeated short sequence for AGC/detection ---
    // A comb on the active carriers whose signed index is a multiple of 4
    // (shortCombTones), so the time-domain block is exactly periodic in N/4
    // and its spectrum holds nothing on guard, notch, or inactive-DC bins.
    // OFDMSynchronizer::detectShortPreamble() delay-and-correlates at that
    // period to acquire the burst; the tone signs (shortCombSign) are what
    // estimateWideCFO() correlates against.
    if (short_reps > 0) {
        const std::vector<ShortCombTone> comb = shortCombTones(p);
        if (comb.empty())
            throw std::invalid_argument(
                "short training block: no active carrier has a signed index "
                "that is a multiple of 4 (allocation too sparse)");
        // Tone amplitude: with normalize_level on, SHORT_COMB_AMPLITUDE times the
        // scale that brings the block to the reference RMS (the data are scaled
        // to the same RMS); off, the amplitude that gives the block the data
        // symbols' mean power as they are transmitted.
        const float amp = p.normalize_level
            ? SHORT_COMB_AMPLITUDE * lev.short_preamble
            : static_cast<float>(shortCombAmplitude(p, alloc));
        ComplexBuf short_freq(N, ComplexSample(0.f, 0.f));
        for (const ShortCombTone& t : comb)
            short_freq[t.bin] = ComplexSample(t.sign * amp, 0.0f);

        ComplexBuf short_td;
        fft.inverse(short_freq, short_td);

        // One period (N/4 samples), repeated. The block is exactly periodic,
        // so the first period is every period.
        size_t period = N / 4;
        for (size_t rep = 0; rep < short_reps; ++rep) {
            for (size_t i = 0; i < period; ++i) {
                preamble.push_back(short_td[i]);
            }
        }
    }

    // --- Long preamble: full OFDM symbols for channel estimation ---
    {
        ComplexBuf long_freq = generatePreambleFreqDomain(p);
        if (lev.long_preamble != 1.f)
            for (ComplexSample& v : long_freq) v *= lev.long_preamble;

        ComplexBuf long_td;
        fft.inverse(long_freq, long_td);

        for (size_t s = 0; s < long_syms; ++s) {
            // Add cyclic prefix (last cp samples of symbol)
            for (size_t i = N - cp; i < N; ++i)
                preamble.push_back(long_td[i]);
            // Full symbol
            preamble.insert(preamble.end(), long_td.begin(), long_td.end());
        }
    }

    return preamble;
}

ComplexBuf generatePreambleTimeDomain(const OFDMParams& p,
                                      size_t short_reps,
                                      size_t long_syms) {
    FFTEngine fft(p.fft_size);
    return generatePreambleTimeDomain(p, short_reps, long_syms, fft);
}

// =========================================================================
// OFDMModulator
// =========================================================================

OFDMModulator::OFDMModulator(const OFDMParams& params)
    : p_(params), sym_counter_(0)
{
    if (!FFTEngine::isValidSize(p_.fft_size)) {
        throw std::invalid_argument("FFT size must be power of 2, >= 4");
    }

    alloc_  = computeAllocation(p_);
    fft_    = std::make_unique<FFTEngine>(p_.fft_size);
    mapper_ = std::make_unique<SymbolMapper>(p_.modulation);
    data_scale_ = levelScales(p_, alloc_).data;

    freq_buf_.resize(p_.fft_size);
    time_buf_.resize(p_.fft_size);

    // CP windowing (WOLA) — overlap length W = taper% of the CP. The rise is
    // a raised cosine from 0; the fall applied to the previous symbol's
    // postfix is its complement 1 - rise, so the overlapped pair always sums
    // to unit weight. A W-sample transition only shapes the spectrum above
    // about fs/W, so W <= 2 suppresses nothing below Nyquist; all it does is
    // cross-fade the constant pilot tones between the two symbols' CP phases,
    // an amplitude dip at every boundary (measured +0.9 dB WORSE out of band
    // than no taper at FFT 256, 64-seed mean). Such tapers are treated as off.
    const size_t cp = p_.cpLength();
    float taper_pct = p_.cp_window_taper_pct;
    if (!(taper_pct > 0.f)) taper_pct = 0.f;      // also catches NaN
    if (taper_pct > 25.f)   taper_pct = 25.f;
    size_t W = static_cast<size_t>(static_cast<float>(cp) *
                                   (taper_pct / 100.f) + 0.5f);
    if (W > cp) W = cp;
    if (W >= 3) {
        w_rise_.resize(W);
        const double invW = 1.0 / static_cast<double>(W);
        for (size_t k = 0; k < W; ++k)
            w_rise_[k] = static_cast<float>(
                0.5 * (1.0 - std::cos(M_PI * static_cast<double>(k) * invW)));
        wola_tail_.assign(W, ComplexSample(0.f, 0.f));
    }
}

OFDMModulator::~OFDMModulator() = default;

void OFDMModulator::applyWolaHead(ComplexBuf& blk, size_t base) {
    const size_t W = w_rise_.size();
    if (W == 0 || base + W > blk.size()) return;
    for (size_t k = 0; k < W; ++k) {
        blk[base + k] *= w_rise_[k];
        if (wola_pending_) blk[base + k] += wola_tail_[k];
    }
    wola_pending_ = false;
}

void OFDMModulator::storeWolaTail(const ComplexSample* body_start) {
    const size_t W = w_rise_.size();
    if (W == 0) return;
    // The symbol body is one period of a cyclic signal, so the samples that
    // would follow it are body[0], body[1], ... — the postfix.
    for (size_t k = 0; k < W; ++k)
        wola_tail_[k] = body_start[k] * (1.f - w_rise_[k]);
    wola_pending_ = true;
}

size_t OFDMModulator::modulateSymbols(const ComplexSample* syms, size_t n,
                                       ComplexBuf& out) {
    const size_t data_per_sym = alloc_.dataCount();
    // Defensive: computeAllocation rejects pilot_spacing < 2, but an
    // allocation whose runs are all one or two carriers long still has no data
    // subcarriers, and the ceiling-divide below would fault on it.
    if (data_per_sym == 0) { out.clear(); return 0; }
    const size_t num_ofdm = (n + data_per_sym - 1) / data_per_sym;
    const size_t sym_len  = p_.symbolLength();
    const size_t cp       = p_.cpLength();

    // CP windowing is weighted overlap-add (see the header): the taper lives
    // entirely in the first W CP samples, where this symbol's rise overlaps
    // the previous symbol's fading cyclic postfix. The earlier in-place
    // scheme also faded the last W BODY samples to zero, which (a) put the
    // taper inside the receiver's FFT window, i.e. inter-carrier interference
    // no per-bin equalizer can undo, and (b) dipped every symbol boundary to
    // zero — an amplitude modulation at the symbol rate that splattered more
    // than a narrow taper removed (6 % and 12 % measured 1.0 and 0.3 dB WORSE
    // out of band than no taper at FFT 256). Output length is unchanged.
    const bool windowing = !w_rise_.empty();

    out.clear();
    out.reserve(num_ofdm * sym_len);

    size_t sym_off = 0;

    for (size_t oi = 0; oi < num_ofdm; ++oi) {
        // Clear frequency domain
        std::fill(freq_buf_.begin(), freq_buf_.end(), ComplexSample(0.f, 0.f));

        // Insert data symbols
        for (size_t i = 0; i < data_per_sym && sym_off < n; ++i) {
            freq_buf_[alloc_.data_indices[i]] = syms[sym_off++];
        }

        // Insert pilots: the fixed BPSK values times their polarity in this symbol
        if (sign_source_) {
            pol_buf_.assign(alloc_.pilotCount(), 1.f);
            sign_source_(sym_counter_, pol_buf_);
            if (pol_buf_.size() != alloc_.pilotCount())
                throw std::logic_error("pilot sign source returned the wrong number of signs");
        } else {
            pilotPolarities(alloc_, sym_counter_, pol_buf_);
        }
        for (size_t i = 0; i < alloc_.pilotCount(); ++i)
            freq_buf_[alloc_.pilot_indices[i]] = alloc_.pilot_values[i] * pol_buf_[i];

        // PAPR reduction via tone reservation (modifies only reserved bins)
        if (papr_) {
            papr_->reduce(freq_buf_, *fft_);
        }

        // IFFT → time domain
        fft_->inverse(freq_buf_, time_buf_);
        if (data_scale_ != 1.f)                 // normalize_level
            for (ComplexSample& v : time_buf_) v *= data_scale_;

        // Add cyclic prefix + symbol
        size_t base = out.size();
        out.resize(base + sym_len);
        // CP: copy last cp samples
        std::copy(time_buf_.end() - static_cast<ptrdiff_t>(cp),
                  time_buf_.end(),
                  out.begin() + static_cast<ptrdiff_t>(base));
        // Symbol body
        std::copy(time_buf_.begin(), time_buf_.end(),
                  out.begin() + static_cast<ptrdiff_t>(base + cp));

        // WOLA: rise over the first W CP samples plus the previous symbol's
        // faded postfix; then hold this symbol's own postfix for the next.
        if (windowing) {
            applyWolaHead(out, base);
            storeWolaTail(time_buf_.data());
        }

        ++sym_counter_;
    }

    return out.size();
}

size_t OFDMModulator::modulateBits(const uint8_t* bits, size_t num_bits,
                                    ComplexBuf& out) {
    ComplexBuf symbols;
    mapper_->mapBytes(bits, num_bits, symbols);
    return modulateSymbols(symbols.data(), symbols.size(), out);
}

ComplexBuf OFDMModulator::generatePreamble(size_t long_syms) {
    // Reuse the modulator's own engine: this runs on the real-time TX tick
    // every preamble_interval_ frames, and under the FFTW backend constructing
    // engines here was a plan-building stall of tens to hundreds of ms.
    sym_counter_ = 0;   // the symbols that follow a preamble count from 0
    ComplexBuf pre = generatePreambleTimeDomain(p_, 10, long_syms, *fft_);
    if (!w_rise_.empty() && pre.size() >= p_.fft_size + w_rise_.size()) {
        // Same overlap-add as a data symbol: the preamble rises out of the
        // previous symbol's postfix, and its last long symbol (one period of
        // a cyclic body, the final fft_size samples) leaves its own postfix
        // for the symbol that follows.
        applyWolaHead(pre, 0);
        storeWolaTail(pre.data() + (pre.size() - p_.fft_size));
    }
    return pre;
}

void OFDMModulator::appendPreamble(size_t long_syms, size_t short_samples,
                                   ComplexBuf& out) {
    const size_t period = p_.fft_size / 4;
    const size_t block  = 10 * period;   // the short block of generatePreamble
    if (long_syms == 0)
        throw std::invalid_argument("padded preamble: no long symbol");
    if (short_samples < block)
        throw std::invalid_argument(
            "padded preamble: the short part is shorter than the short block");
    if (pre_raw_long_ != long_syms) {
        pre_raw_ = generatePreambleTimeDomain(p_, 10, long_syms, *fft_);
        pre_raw_long_ = long_syms;
    }
    sym_counter_ = 0;   // the symbols that follow a preamble count from 0

    const size_t base = out.size();
    const size_t pad  = short_samples - block;
    // Sample n < 0 of the short block is its sample n mod period.
    size_t phase = (period - pad % period) % period;
    for (size_t i = 0; i < pad; ++i) {
        out.push_back(pre_raw_[phase]);
        if (++phase == period) phase = 0;
    }
    out.insert(out.end(), pre_raw_.begin(), pre_raw_.end());

    if (!w_rise_.empty()) {
        applyWolaHead(out, base);
        storeWolaTail(out.data() + (out.size() - p_.fft_size));
    }
}

void OFDMModulator::reset() {
    sym_counter_ = 0;   // symbol 0 of the pilot polarity sequence
    wola_pending_ = false;
}

// =========================================================================
// OFDMDemodulator
// =========================================================================

OFDMDemodulator::OFDMDemodulator(const OFDMParams& params)
    : p_(params), snr_db_(0.f), noise_var_(0.1f)
{
    alloc_ = computeAllocation(p_);
    fft_   = std::make_unique<FFTEngine>(p_.fft_size);
    mapper_ = std::make_unique<SymbolMapper>(p_.modulation);

    // Frequency-domain preamble reference (for channel estimation). With
    // level normalization the transmitted long preamble is scaled by
    // long_preamble and the data by data, so the reference is scaled by their
    // ratio: the channel estimate Y / ref then comes out as H * data scale,
    // which is what the data carriers need to be equalized against.
    preamble_freq_ref_ = generatePreambleFreqDomain(p_);
    {
        const LevelScales ls = levelScales(p_, alloc_);
        level_ratio_ = ls.long_preamble / ls.data;
        if (level_ratio_ != 1.f)
            for (ComplexSample& v : preamble_freq_ref_) v *= level_ratio_;
    }

    fft_in_.resize(p_.fft_size);
    fft_out_.resize(p_.fft_size);
    edge_w_.resize(p_.cpLength() / 4);
    for (size_t n = 0; n < edge_w_.size(); ++n) {
        const double s = std::sin(0.5 * M_PI * (static_cast<double>(n) + 0.5) / static_cast<double>(edge_w_.size()));
        edge_w_[n] = static_cast<float>(s * s);
    }
    edge_other_.resize(edge_w_.size());
    edge_in_.resize(p_.fft_size);
    edge_out_.resize(p_.fft_size);
    for (int k = 0; k < 2; ++k) {
        edge_row_[k].resize(alloc_.pilotCount());
        edge_now_[k].resize(alloc_.pilotCount());
    }
    ch_est_.resize(p_.fft_size, ComplexSample(1.f, 0.f));
    ch_mag_.resize(p_.fft_size, 1.f);
    noise_bin_.assign(p_.fft_size, 0.f);
    dd_persist_.resize(p_.fft_size, ComplexSample(1.f, 0.f));
    dd_conf_.resize(p_.fft_size, 0.f);
    pilot_ls_prev_.assign(alloc_.pilotCount(), ComplexSample(1.f, 0.f));

    // Pilots in ascending-frequency order, with run boundaries — the order
    // every frequency-direction operation below has to use.
    const size_t np = alloc_.pilotCount();
    pf_pos_.resize(np);
    pf_bin_.resize(np);
    pf_freq_.resize(np);
    pf_run_end_.clear();
    pf_run_end_.reserve(alloc_.runs.size());
    size_t k = 0;
    for (const CarrierRun& run : alloc_.runs) {
        for (size_t j = 0; j < run.pilot_count && k < np; ++j, ++k) {
            const size_t pos = alloc_.pilot_order[run.pilot_begin + j];
            pf_pos_[k]  = pos;
            pf_bin_[k]  = alloc_.pilot_indices[pos];
            pf_freq_[k] = signedSubcarrier(pf_bin_[k], p_.fft_size);
        }
        pf_run_end_.push_back(k);
    }
    run_group_ = windowSearchGroups(alloc_.runs);
    pf_group_end_.clear();
    for (size_t r = 0; r < alloc_.runs.size(); ++r)
        if (r + 1 == alloc_.runs.size() || run_group_[r + 1] != run_group_[r])
            pf_group_end_.push_back(pf_run_end_[r]);

    // Work buffers of the pilot delay search.
    wk_h_.reserve(np);
    wk_rot_.reserve(np);
    wk_step_.reserve(np);
    wk_rid_.reserve(np);
    wk_phi_.reserve(np);
    wk_acc_.reserve(std::max<size_t>(1, pf_group_end_.size()));
}

// Delay profile (measureDelayProfile).
static constexpr size_t kMaxPaths        = 8;
static constexpr size_t kPathRoom        = 64;     ///< memory set aside for the paths of several preambles
static constexpr double kPathNoiseFactor = 13.0;   ///< least power of a path, in noise powers of one delay
static constexpr double kPathFloor       = 1e-4;   ///< and as a share of the channel
static constexpr int    kFitPasses       = 12;     ///< most passes over the paths found
static constexpr double kFitStill        = 0.005;  ///< step (samples) below which they are done
static constexpr double kProfileFresh    = 0.5;    ///< weight of a new preamble against those before
static constexpr double kPathHalfWidth   = 0.5;    ///< samples
static constexpr double kFloorShare      = 0.0001; ///< least share of the power not tied to a path found
/// Power left over by the paths found counts as the channel's when it stands
/// this many times 1 / sqrt(cells) of the noise above the noise. Counted
/// whatever its size, its chance part (a few percent of the channel at
/// -4.37 dB) opened the filter to echoes that were not there and cost 0.5 to
/// 0.9 dB of estimate error on a channel of one path.
static constexpr double kFloorSigma      = 3.0;
/// The filter's error on the preamble, in noise powers of the preamble's
/// estimate, from which the paths found do not describe the channel. Noise
/// alone gives 1 and the filter's own part, under 0.5.
static constexpr double kMisfitFactor    = 2.0;
/// The filter takes pilots across 0 Hz unless it then misses the preamble by this
/// many times the error it has without them.
static constexpr double kJoinMisfit      = 1.25;
/// A carrier is a stray (StrayCarrier) when the paths leave this many times the
/// mean of the others on it, which noise does once in 2 * 10^4 carriers. However
/// little that is of the channel: the carriers at the edge of a steep filter and
/// those a DC tracker bends beside 0 Hz stand out as well, and the filter spreads
/// what their pilots say over the band unless they count for less.
static constexpr double kStrayFactor     = 10.0;
static constexpr double kCenterPathShare = 0.02;   ///< paths the window's set point makes room for, against the strongest
static constexpr double kGroupPathShare  = 0.003;  ///< paths the tracking follows together, against the strongest
static constexpr size_t kGroupPaths      = 4;      ///< most of them
static constexpr double kGroupStep       = 0.1;    ///< how far their delay moves in a symbol, at most about (samples)
static constexpr double kNewPathMinSamples = 1.5;  ///< a reading this far off is another path
static constexpr float  kNewPathMinSnrDb   = 8.0f; ///< and is believed from this signal to noise on
/// Share of the pilots' power that weak echoes may leave beside one path, the
/// noise apart, for it to be the whole channel (onePathAt).
static constexpr double kOnePathRest     = 0.01;

OFDMDemodulator::~OFDMDemodulator() = default;

bool OFDMDemodulator::processPreamble(const ComplexBuf& long_sym_samples,
                                      PreambleUse use, size_t long_syms, bool offset_known) {
    const size_t sym_len = p_.symbolLength();
    const size_t cp      = p_.cpLength();
    const size_t N       = p_.fft_size;
    const bool   refresh = (use == PreambleUse::Refresh);
    const size_t K       = long_syms;

    if (K < 2 || long_sym_samples.size() < K * sym_len) return false;

    sym_index_ = 0;   // the symbols that follow a preamble count from 0
    // A new lock, or a window moved without notice, leaves the pooled gain
    // behind, and so does a frame that was not pooled: the gain would be of
    // unlimited age beside this preamble's estimate. A new preamble also
    // restarts the clock-rate gap count.
    if (!refresh || refresh_wide_ || !frame_pooled_) pool_h_.clear();
    frame_pooled_ = false;
    sro_held_ = 0;

    // ---- Fractional CFO estimate (Moose) ----------------------------------
    // The K long preamble symbols are identical and sym_len samples apart.
    // With a carrier offset f, corresponding samples of neighboring symbols
    // differ only by the rotation e^{j·2π·f·sym_len/fs}, so the phase of
    // their cross-correlation, summed over the K - 1 neighboring pairs, IS
    // the offset. Unambiguous over |f| < fs/(2·sym_len) (~83 Hz at
    // 48 kHz / N=256). This is the offset the engine previously discarded.
    {
        std::complex<double> corr(0.0, 0.0);
        double ea = 0.0, eb = 0.0;
        for (size_t k = 0; k + 1 < K; ++k) {
            const size_t xa = k * sym_len + cp;
            const size_t xb = (k + 1) * sym_len + cp;
            for (size_t i = 0; i < N; ++i) {
                const std::complex<double> x(long_sym_samples[xa + i]);
                const std::complex<double> y(long_sym_samples[xb + i]);
                corr += std::conj(x) * y;
                ea   += std::norm(x);
                eb   += std::norm(y);
            }
        }
        // arg(corr) = f·sym_len (rad) → per-sample offset = arg / sym_len.
        // The measurement is modulo 2π/sym_len rad/sample (N/sym_len
        // subcarriers).
        const double period = 6.283185307179586 / static_cast<double>(sym_len);
        const bool have_meas = std::norm(corr) > 0.0 && ea > 0.0 && eb > 0.0;
        // A periodic preamble inside a lock, with the phase PLL running, keeps
        // the derotation. The PLL's frequency integrator holds the residual it
        // has learned RELATIVE to it, and sfo_test pins that it survives a
        // refresh; swapping in a fresh two-symbol measurement would leave the
        // integrator wrong by the difference. An offset that drifts after
        // acquisition therefore lives in the PLL, and the Wiener estimator's
        // temporal smoothing follows the per-symbol rotation it causes (see
        // MMSEChannelEstimator::lsEstimateAtPilots) instead of turning it
        // into a rotation and an amplitude error.
        const bool keep_derotation = refresh && phase_tracker_;
        // An acquisition whose caller already turned the block back by the
        // offset it measured has none left to estimate (see the parameter).
        const bool caller_removed = offset_known && !refresh;
        if (!keep_derotation && have_meas && !caller_removed) {
            double cfo = std::arg(corr) / static_cast<double>(sym_len);

            // What the offset already is, before this measurement: zero on a
            // new acquisition, the derotation in force on a refresh.
            const double ref = refresh ? static_cast<double>(cfo_rad_per_sample_)
                                       : 0.0;
            // The alias of the measurement nearest the reference, so an
            // offset drifting across the edge of the unambiguous range is
            // followed instead of wrapped.
            cfo += period * std::round((ref - cfo) / period);

            // Standard deviation of this measurement. Neighboring copies of
            // one signal in independent noise have coherence
            // |corr| / sqrt(ea·eb) = 1 / (1 + 1/snr) (insensitive to an AGC
            // step between the symbols), and the phase of corr then has
            // variance (1/snr + 1/(2·snr²)) / N. Streams with no noise at
            // all (a loopback) get a floor at float rounding.
            const double coh = std::min(1.0, std::abs(corr) / std::sqrt(ea * eb));
            const double inv_snr = std::max(1.0 / coh - 1.0, 1e-9);
            const double sigma = std::sqrt((inv_snr + 0.5 * inv_snr * inv_snr) /
                                           static_cast<double>((K - 1) * N)) /
                                 static_cast<double>(sym_len);

            // A change smaller than three standard deviations of the
            // measurement is not distinguishable from noise: keep the
            // reference (zero on an acquisition) so a clean or noisy
            // stream is not given a jitter it did not have. This replaces
            // a fixed dead zone of 0.8 % of the carrier spacing, which left
            // every offset below it (1.5 Hz at FFT 256 and 48 kHz) in the
            // data for good, where the Wiener estimator's temporal smoothing
            // turned it into a constant rotation and amplitude error. Here
            // the zone scales with the measurement's own uncertainty, so it
            // closes as the SNR rises (about 0.05 Hz at 25 dB at FFT 256).
            if (std::fabs(cfo - ref) < 3.0 * sigma) cfo = ref;

            // Below 2e-5 of a carrier spacing (0.004 Hz at FFT 256 and
            // 48 kHz) the offset is numerical dust: a clean stream stays
            // byte-for-byte what it was.
            const double eps_norm = std::fabs(cfo) * static_cast<double>(N) /
                                    6.283185307179586;
            if (eps_norm < 2e-5) cfo = 0.0;
            cfo_rad_per_sample_ = static_cast<float>(cfo);
        } else if (!refresh) {
            cfo_rad_per_sample_ = 0.f;
        }
    }

    // Derotation referenced to long_sym_samples[0]. The payload stream
    // continues the SAME NCO from sample index K·sym_len (rx_sample_pos_,
    // set below), so the channel estimate and the data live in one CFO-free
    // frame and the pilot IIR no longer chases a spinning phase.
    auto derot = [&](size_t k) -> ComplexSample {
        if (cfo_rad_per_sample_ == 0.f) return ComplexSample(1.f, 0.f);
        double ph = std::fmod(-static_cast<double>(cfo_rad_per_sample_) *
                              static_cast<double>(k), 2.0 * M_PI);
        return ComplexSample(static_cast<float>(std::cos(ph)),
                             static_cast<float>(std::sin(ph)));
    };

    // Process the K long preamble symbols for an averaged channel estimate:
    // strip CP + derotate (one NCO across all of them), FFT, divide by the
    // known frequency reference.
    std::vector<ComplexBuf> hk(K, ComplexBuf(N));
    if (!refresh) resetEdges();
    // Transform the K bodies. `gain` (K amplitudes relative to the last body,
    // or null) is the receive gain at each body's center; the samples are
    // divided by the straight line through those points, so a gain that moves
    // inside a body (the level control settling on the first preamble) does
    // not smear each carrier into its neighbors.
    auto transformBodies = [&](const std::vector<double>* gain) {
        for (size_t k = 0; k < K; ++k) {
            const size_t base = k * sym_len + cp;
            const auto taken = [&](size_t at) {
                ComplexSample v = long_sym_samples[at] * derot(at);
                if (gain) {
                    // Segment through the centers of bodies j and j + 1 that
                    // holds this sample (the end segments are extended).
                    const double n = static_cast<double>(at);
                    const double half = static_cast<double>(N) / 2.0;
                    size_t j = 0;
                    while (j + 2 < K && n >= static_cast<double>((j + 1) * sym_len + cp) + half) ++j;
                    const double c0 = static_cast<double>(j * sym_len + cp) + half;
                    const double slope = ((*gain)[j + 1] - (*gain)[j]) / static_cast<double>(sym_len);
                    const double g = std::max(0.25, (*gain)[j] + slope * (n - c0));
                    v *= static_cast<float>(1.0 / g);
                }
                return v;
            };
            for (size_t i = 0; i < N; ++i) fft_in_[i] = taken(base + i);
            for (size_t n = 0, W = edgeLength(); n < W; ++n)
                fft_in_[N - W + n] += edge_w_[n] * (taken(base - W + n) - fft_in_[N - W + n]);

            // Integer-CFO diagnostic (off unless enableIntegerCFO()): the bin
            // shift of the derotated first long symbol against the reference.
            // Reported, never applied: see enableIntegerCFO() for why it cannot
            // be trusted as a correction with this preamble.
            if (k == 0 && int_cfo_ && !gain) {
                last_int_cfo_ = int_cfo_->estimate(fft_in_);
            }

            fft_->forward(fft_in_, fft_out_);

            for (size_t i = 0; i < N; ++i) {
                if (std::abs(preamble_freq_ref_[i]) > 1e-6f) {
                    hk[k][i] = fft_out_[i] / preamble_freq_ref_[i];
                } else {
                    hk[k][i] = ComplexSample(0.f, 0.f); // guard/DC: no estimate
                }
            }
        }
    };
    transformBodies(nullptr);
    // A gain that moves from one body to the next means it moves inside the
    // bodies too. The gain of body k against the last body is the magnitude of
    // the correlation of their estimates over the active bins, divided by the
    // last body's energy (the bodies are identical, so a rotation between them,
    // a residual carrier offset or phase noise, is a common phase and not a
    // gain: the real part of the correlation would read it as one). It is used
    // only when some body differs from the last by more than 1 % and by more
    // than four standard errors of that correlation, so noise alone never
    // reshapes a preamble.
    std::vector<double> gain(K, 1.0);
    bool moved = false;
    if (K >= 2) {
        double ee = 0.0;
        size_t nb = 0;
        for (size_t i = 0; i < N; ++i)
            if (std::abs(preamble_freq_ref_[i]) > 1e-6f) { ee += static_cast<double>(std::norm(hk[K - 1][i])); ++nb; }
        for (size_t k = 0; k + 1 < K && ee > 0.0; ++k) {
            std::complex<double> cr(0.0, 0.0);
            for (size_t i = 0; i < N; ++i)
                if (std::abs(preamble_freq_ref_[i]) > 1e-6f)
                    cr += std::complex<double>(hk[k][i]) * std::conj(std::complex<double>(hk[K - 1][i]));
            const double a = std::abs(cr) / ee;
            const std::complex<double> ph = std::abs(cr) > 0.0 ? cr / std::abs(cr) : std::complex<double>(1.0, 0.0);
            double res = 0.0;
            for (size_t i = 0; i < N; ++i)
                if (std::abs(preamble_freq_ref_[i]) > 1e-6f)
                    res += std::norm(std::complex<double>(hk[k][i]) - a * ph * std::complex<double>(hk[K - 1][i]));
            const double stderr_a = std::sqrt(res / (2.0 * ee));
            gain[k] = a;
            if (std::fabs(a - 1.0) > 0.01 && std::fabs(a - 1.0) > 4.0 * stderr_a) moved = true;
        }
        moved = moved && nb > 0;
        if (moved) transformBodies(&gain);
    }

    // The other cut is taken instead when the bodies, which are identical, agree
    // clearly better in it (edgeLength()).
    if (!edge_w_.empty()) {
        std::vector<ComplexBuf> other = hk;
        std::swap(hk, other);
        edge_on_ = !edge_on_;
        const auto shift = last_int_cfo_;
        transformBodies(moved ? &gain : nullptr);
        const double less = bodiesAgree(other, hk);
        if (less < 0.0) {
            // The pilots' votes were cast for the cut that was in use.
            edge_vote_ = 0.0;
            edge_pairs_ = 0;
        } else {
            std::swap(hk, other);
            edge_on_ = !edge_on_;
            last_int_cfo_ = shift;
        }
    }
    edge_have_ = false;

    // Combine the K symbols over the bins that carry a preamble reference.
    // They are identical and |X|=1 on every active bin, so once the receive
    // AGC's gain steps between them are fitted out (combineLongPreambleK), the
    // aligned deviation from the mean, summed over the symbols and divided by
    // K - 1, is an unbiased per-bin estimate of the noise variance there and
    // the aligned average is the channel estimate. Without
    // the alignment a 0.5 dB AGC step alone read as noise and capped the SNR
    // estimate near 28 dB on a clean channel.
    std::vector<size_t> active_bins;
    active_bins.reserve(N);
    for (size_t i = 0; i < N; ++i)
        if (std::abs(preamble_freq_ref_[i]) > 1e-6f) active_bins.push_back(i);
    std::vector<float> nraw(N, 0.f);
    std::fill(ch_est_.begin(), ch_est_.end(), ComplexSample(0.f, 0.f));
    LongPreambleStats pst =
        combineLongPreambleK(hk, active_bins, ch_est_, &nraw);
    if (level_ratio_ != 1.f) {
        // h = Y / (ref * ratio) carries the noise at 1/ratio^2 of its raw
        // power, while the channel estimate is H times the data scale. The
        // noise the equalized data sees is raw / (|H|^2 * data^2), so the
        // noise measured here is multiplied by ratio^2 (the same factor
        // brings the SNR from the preamble carriers' to the data carriers').
        const float r2 = level_ratio_ * level_ratio_;
        for (float& v : nraw) v *= r2;
        pst.noise_var *= r2;
        pst.snr_db    -= 10.f * std::log10(r2);
    }
    for (size_t i = 0; i < N; ++i) ch_mag_[i] = std::abs(ch_est_[i]);
    const size_t n_active = pst.n_bins;

    // Per-carrier noise variance, smoothed along frequency INSIDE each run.
    // One difference is a 2-degree-of-freedom estimate (100 % relative spread),
    // so a raw per-bin value is unusable; a short moving average across
    // neighboring carriers of the SAME run trades frequency resolution the
    // noise density does not need for the variance reduction the LLR weights
    // do. Smoothing across a run boundary would mix the two band edges, which
    // are the furthest apart in frequency of any pair of active carriers.
    std::fill(noise_bin_.begin(), noise_bin_.end(), 0.f);
    noise_bin_mean_ = 0.f;
    if (n_active > 0) {
        constexpr size_t SMOOTH_HALF = 4;      // 9-tap box within the run
        for (const CarrierRun& run : alloc_.runs) {
            for (size_t j = 0; j < run.count; ++j) {
                const size_t lo = (j > SMOOTH_HALF) ? j - SMOOTH_HALF : 0;
                const size_t hi = std::min(j + SMOOTH_HALF + 1, run.count);
                float acc = 0.f;
                for (size_t m = lo; m < hi; ++m) acc += nraw[run.first_bin + m];
                noise_bin_[run.first_bin + j] =
                    acc / static_cast<float>(hi - lo);
            }
        }
        noise_bin_mean_ = pst.noise_var;

        // Shrink the per-bin values toward the scalar by the share of their
        // spread across the band that white noise would not produce. White
        // noise gives each 9-tap value a relative variance of 1 / taps (fewer
        // at a run edge); the observed mean square of (bin / scalar - 1) over
        // the active bins is compared with that, and the weight on the per-bin
        // value is w = max(0, 1 - expected / observed), the positive-part
        // James-Stein form. White noise then gets nearly the scalar, a band
        // with a real noise slope or step keeps its per-bin values.
        // Measured at FFT 256, 48 kHz, 600 codewords a point, same noise,
        // genie timing and frame cut, 1 % codeword-loss Es/N0 of mode 0:
        // white noise, plain box -6.35 dB, scalar -6.74, this rule -6.68 (mode 48:
        // -4.26, -4.56, -4.56);
        // noise 10 dB higher above bin 40 (mean power kept), plain box -9.20,
        // this rule -9.19, scalar still losing 11.5 % of codewords at -8.0.
        const double scalar = static_cast<double>(pst.noise_var);
        if (scalar > 0.0) {
            double observed = 0.0, expected = 0.0;
            size_t counted = 0;
            for (const CarrierRun& run : alloc_.runs) {
                for (size_t j = 0; j < run.count; ++j) {
                    const size_t lo = (j > SMOOTH_HALF) ? j - SMOOTH_HALF : 0;
                    const size_t hi = std::min(j + SMOOTH_HALF + 1, run.count);
                    const double d = static_cast<double>(noise_bin_[run.first_bin + j]) / scalar - 1.0;
                    observed += d * d;
                    expected += 1.0 / static_cast<double>(hi - lo);
                    ++counted;
                }
            }
            if (counted > 0 && observed > 0.0) {
                const double w = std::min(1.0, std::max(0.0, 1.0 - expected / observed));
                for (const CarrierRun& run : alloc_.runs)
                    for (size_t j = 0; j < run.count; ++j) {
                        float& v = noise_bin_[run.first_bin + j];
                        v = static_cast<float>(w * static_cast<double>(v) + (1.0 - w) * scalar);
                    }
            }
        }
    }

    // Seed the per-symbol pilot IIR from the preamble estimate, ALWAYS. The
    // preamble is measured on every active carrier from two full training
    // symbols; the per-symbol pilot LS is a sparser, noisier view of the same
    // channel. Starting the IIR at (1,0) discarded the better estimate and
    // spent several symbols crawling back to it — measured as the first data
    // symbol after every preamble coming out about 32 % high in amplitude at
    // roughly -10 dB EVM. On a static channel the pilot LS equals the preamble
    // estimate at the pilot bins, so a seeded IIR reproduces the preamble
    // estimate exactly and the blend costs nothing.
    // (This also absorbs the constant carrier phase left over when fractional
    // CFO correction is active and referenced to the long-preamble start.)
    if (pilot_ls_prev_.size() != alloc_.pilotCount())
        pilot_ls_prev_.assign(alloc_.pilotCount(), ComplexSample(1.f, 0.f));
    for (size_t i = 0; i < alloc_.pilotCount(); ++i)
        pilot_ls_prev_[i] = ch_est_[alloc_.pilot_indices[i]];

    if (pst.has_noise) {
        snr_db_ = pst.snr_db;
        // Divide by the number of bins that CONTRIBUTED, not by the FFT size.
        // The accumulator only ever sees active bins — guards and the DC null
        // have no preamble reference and are skipped — so normalizing by N
        // under-estimated the noise by N/n_active, which is 10x at a 4.8 kHz
        // bandwidth on a 256-point FFT. Every LLR came out that much too
        // confident, railing the demapper's ±20 clamp and costing 1-3 dB of
        // waterfall, and the derived EVM display read sqrt(N/n_active) low.
        noise_var_ = pst.noise_var;
    }

    pre_bodies_ = K;

    // Window delay for THIS channel estimate, from the preamble's full-band
    // impulse response (unambiguous over N). A new acquisition searches every
    // position a receiver may open the window at; a refresh searches around
    // where tracking has the window now, which is where the lock put it.
    {
        int lo = 0, hi = 0;
        windowSearchRange(/*acquire=*/!refresh || refresh_wide_, lo, hi);
        // A window put back by the caller without word (widenNextRefresh) is
        // in another frame than the profile's delays.
        const bool keep = refresh && !refresh_wide_;
        refresh_wide_ = false;
        const float held = window_delay_;
        window_delay_ = acquireWindowOffset(lo, hi);
        if (mmse_) {
            measureDelayProfile(static_cast<double>(window_delay_) - static_cast<double>(held), keep);
            // What the tracking reads from the preamble itself is its zero: a
            // profile that places close paths a little off reads a shift there.
            if (grp_n_ > 1) {
                const size_t np = pf_pos_.size();
                pw_pin_.resize(np);
                for (size_t k = 0; k < np; ++k) pw_pin_[pf_pos_[k]] = ch_est_[alloc_.pilot_indices[pf_pos_[k]]];
                if (!groupShift(pw_pin_, static_cast<double>(window_delay_), 0.0, grp_zero_)) grp_zero_ = 0.0;
            }
        }
    }
    anchorWindow();

    // Pilot interpolator for the linear (non-Wiener) path, chosen on this
    // preamble's own full-band estimate unless one is forced.
    cubic_interp_ = (pilot_interp_mode_ == PilotInterpolation::Auto)
        ? chooseInterpolator(window_delay_)
        : (pilot_interp_mode_ == PilotInterpolation::Cubic);

    if (!refresh) {
        if (mmse_) { mmse_->forgetRotation(); mmse_->forgetMotion(); }
        // A new acquisition invalidates every loop that carries state across
        // symbols: a phase integrator wound up on the previous burst survives
        // re-acquisition and pulls the constellation apart from symbol 0.
        timing_accum_   = 0.f;
        timing_pending_ = 0;
        if (phase_tracker_) phase_tracker_->reset();
        if (sro_) sro_->reset();
    } else {
        // A refresh inside a lock the link never lost keeps what the loops
        // have LEARNED — the PLL's frequency, the measured clock rate, the
        // fine-timing loop's fraction and any correction still queued — and
        // re-anchors only what the new channel estimate replaces: the PLL
        // phase (the estimate now carries the carrier phase) and the rate
        // differentiator's previous position (the preamble lies
        // between the last data symbol and the next one, so the next
        // difference would span several symbols).
        if (phase_tracker_) phase_tracker_->resetPhase();
        if (sro_) sro_->restartRate();
    }
    if (sro_) sro_->setWindowOffset(windowOffsetSamples(), N);

    seedPersistent();

    // Initialize MMSE estimator from preamble if enabled. It needs the same
    // window position the linear path uses, so its delay-removed pilot state
    // starts in the same frame the payload symbols will be measured in.
    if (mmse_) {
        mmse_->setCommonDelay(window_delay_);
        if (!prof_.paths.empty()) mmse_->setDelayProfile(prof_, prof_noise_);
        else                      mmse_->clearDelayProfile();
        mmse_->initFromPreambleK(hk, level_ratio_ * level_ratio_);
        wiener_active_ = true;
        ComplexBuf wien;
        if (mmse_->hasCloseRuns() && mmse_->delayProfileActive()) {
            // The two sides of 0 Hz are one channel, and a carrier beside it is
            // read best from the pilots of both: without those across it two
            // fading paths cost FFT 64 a sixth of the codewords of 4096-QAM.
            // Where a filter takes the DC out, that of an I/Q route or the
            // radio's own, it turns the carriers beside 0 Hz in opposite
            // directions on its two sides, a step no path describes, and the
            // filter across it decodes next to nothing of 256-QAM on two paths.
            // The preamble shows which is the case: each form rebuilds it from
            // its pilots, and the carriers where they differ are compared.
            ComplexBuf other;
            const bool joined = mmse_->runsJoined();
            mmse_->interpolatePilots(joined ? wien : other);
            mmse_->joinRuns(!joined);
            mmse_->interpolatePilots(joined ? other : wien);
            double with = 0.0, without = 0.0;
            for (size_t bin : alloc_.data_indices) {
                if (bin >= N || wien[bin] == other[bin]) continue;
                with    += static_cast<double>(std::norm(wien[bin]  - ch_est_[bin]));
                without += static_cast<double>(std::norm(other[bin] - ch_est_[bin]));
            }
            const bool join = with <= kJoinMisfit * without;
            mmse_->joinRuns(join);
            if (!join) wien.swap(other);
        } else if (wiener_auto_) {
            mmse_->interpolatePilots(wien);
        }
        if (wiener_auto_ && alloc_.pilotCount() > 0) {
            // Score both estimators on this preamble: reconstruct the
            // full-band estimate (ch_est_, measured on every active carrier)
            // from its pilot bins alone and compare at the data carriers.
            // The reference's own noise is common to both scores.
            ComplexBuf local(N, ComplexSample(0.f, 0.f));
            ComplexBuf pil(alloc_.pilotCount());
            for (size_t i = 0; i < alloc_.pilotCount(); ++i)
                pil[i] = ch_est_[alloc_.pilot_indices[i]];
            interpolateRuns(pil, window_delay_, cubic_interp_, local);
            double e_w = 0.0, e_l = 0.0;
            for (size_t bin : alloc_.data_indices) {
                if (bin >= N) continue;
                e_w += static_cast<double>(std::norm(wien[bin]  - ch_est_[bin]));
                e_l += static_cast<double>(std::norm(local[bin] - ch_est_[bin]));
            }
            // The local interpolator must win clearly (by 1 dB of
            // reconstruction error). In a near-tie the Wiener filter is the
            // better bet for the payload: it averages more pilots, and the
            // two-symbol preamble reference understates that advantage
            // (measured: 15 dB SNR, 4-sample echo, FFT 256 — a plain
            // comparison chose local at -15.5 dB EVM where Wiener gives
            // -16.1 dB).
            // A filter built from the measured paths gives way only when it also
            // misses the preamble by clearly more than the noise: the channel
            // then has something no path describes. The tracker that takes the DC
            // out of an I/Q route is one: it bends the few subcarriers beside
            // 0 Hz, and the filter spreads that over the band (4096-QAM 9/10 at
            // 52 dB lost up to 60 % of its codewords). Within the noise the local
            // interpolator can win a preamble by chance, and is noisier after it.
            // Nor is it taken in a near-tie beyond the noise: a tone on a data
            // carrier is the same large error in both scores, and behind steep
            // filters the near-ties decode better with the filter (256-QAM 2/3 at
            // FFT 64, order 4 with its corner at the band edge: 80 % of the
            // codewords, 56 % with the local one taken up to 1 dB worse).
            const double noise = mmse_->delayProfileActive()
                ? kMisfitFactor * prof_var_ * static_cast<double>(alloc_.dataCount()) : 0.0;
            wiener_active_ = !(e_l < 0.794 * e_w && e_w > noise);
        }
    }

    // The payload that follows starts right after the K long symbols. Keep
    // the derotation NCO continuous so the first data symbol picks up exactly
    // where the preamble left off.
    rx_sample_pos_ = K * sym_len;

    // What poolFrame() takes as the preamble's observation of the channel.
    pre_h_     = ch_est_;
    pre_k_     = K;
    pre_shift_ = 0;
    pre_age_   = 0;
    pool_blocked_ = false;
    pool_drift_ = 0.0;

    return true;
}

void OFDMDemodulator::anchorWindow() {
    window_ref_     = window_delay_;
    window_track_   = window_delay_;
    applied_timing_ = 0;
    window_jump_run_ = 0;
    window_dead_run_ = 0;
    window_peak_mean_ = 0.f;
    jump_seen_ = false;
}

void OFDMDemodulator::seedPersistent() {
    const size_t N = p_.fft_size;
    // Seed the persistent decision-directed accumulator from the (clean,
    // CFO-corrected) preamble channel estimate so it starts coherent and in the
    // same frame as the data that follows. Confidence resets to 0 so the first
    // data symbols lean on the pilot estimate until the DD accumulator has seen
    // enough consistent decisions to be trusted. Inert unless persistent_dd_.
    if (persistent_dd_) {
        if (dd_persist_.size() != N) dd_persist_.assign(N, ComplexSample(1.f, 0.f));
        if (dd_conf_.size()    != N) dd_conf_.assign(N, 0.f);
        for (size_t i = 0; i < N; ++i) {
            dd_persist_[i] = ch_est_[i];
            dd_conf_[i]    = 0.f;
        }
        dd_seeded_ = true;
    }
}

void OFDMDemodulator::stripAndDerotate(const ComplexBuf& samples) {
    const size_t cp = p_.cpLength();
    const size_t N  = p_.fft_size;
    const size_t W  = edge_w_.size();

    // Derotate each kept sample by e^{-j·cfo·k}, where k is the ABSOLUTE sample
    // index since the preamble. Using the absolute index (rather than a
    // per-sample accumulator) keeps the payload phase-locked to the preamble's
    // channel estimate and immune to drift over long streams; fmod keeps the
    // cos/sin argument small for float accuracy. With no offset the samples
    // are taken as they are.
    const double cfo = static_cast<double>(cfo_rad_per_sample_);
    const auto taken = [&](size_t i) {
        if (cfo == 0.0) return samples[i];
        const double ph = std::fmod(-cfo * static_cast<double>(rx_sample_pos_ + i), 2.0 * M_PI);
        return samples[i] * ComplexSample(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    };
    for (size_t n = 0; n < N; ++n) fft_in_[n] = taken(cp + n);
    // The last samples of the prefix are the end of the body once more: the one
    // fades in where the other fades out (edgeLength()).
    for (size_t n = 0; n < W; ++n) {
        ComplexSample& hard = fft_in_[N - W + n];
        const ComplexSample soft = hard + edge_w_[n] * (taken(cp - W + n) - hard);
        edge_other_[n] = edge_on_ ? hard : soft;
        if (edge_on_) hard = soft;
    }
    rx_sample_pos_ += p_.symbolLength();
}

void OFDMDemodulator::resetEdges() {
    edge_on_ = edge_have_ = false;
    edge_count_ = edge_pairs_ = 0;
    edge_vote_ = 0.0;
}

double OFDMDemodulator::edgeMargin(double least, size_t readings) {
    return std::max(least, kEdgeSpread / std::sqrt(static_cast<double>(std::max<size_t>(readings, 1))));
}

double OFDMDemodulator::bodiesAgree(const std::vector<ComplexBuf>& a, const std::vector<ComplexBuf>& b) const {
    double less = 0.0;
    size_t n = 0;
    for (size_t k = 0; k + 1 < a.size(); ++k) {
        std::complex<double> gain[2];
        double e[2] = {}, least[2] = {};
        size_t bins = 0;
        for (int c = 0; c < 2; ++c) {
            const std::vector<ComplexBuf>& h = c ? b : a;
            bins = 0;
            for (size_t i = 0; i < h[k].size(); ++i) {
                if (!(std::abs(preamble_freq_ref_[i]) > 1e-6f)) continue;
                const std::complex<double> last(h.back()[i]);
                e[c] += std::norm(last);
                gain[c] += std::conj(last) * std::complex<double>(h[k][i]);
                ++bins;
            }
            if (!(e[c] > 0.0)) return 0.0;
            gain[c] /= e[c];
            least[c] = 1e-8 * e[c] / static_cast<double>(bins);     // rounding, on a signal without noise
        }
        for (size_t i = 0; i < a[k].size(); ++i) {
            if (!(std::abs(preamble_freq_ref_[i]) > 1e-6f)) continue;
            const double ea = std::norm(std::complex<double>(a[k][i]) - gain[0] * std::complex<double>(a.back()[i])) + least[0];
            const double eb = std::norm(std::complex<double>(b[k][i]) - gain[1] * std::complex<double>(b.back()[i])) + least[1];
            less += std::log(eb / ea);
        }
        n += bins;
    }
    less /= static_cast<double>(std::max<size_t>(n, 1));
    return less < -edgeMargin(kEdgeSure, n) ? less : 0.0;
}

void OFDMDemodulator::weighEdges(bool usable) {
    const size_t np = alloc_.pilotCount(), N = p_.fft_size, W = edge_w_.size();
    // Pair after pair until the vote is full, then one pair now and again.
    const unsigned at = edge_count_++ % (edge_pairs_ < kEdgeMemory ? 2u : kEdgeEvery);
    if (at > 1 || W == 0 || np < 2) return;
    if (!usable || (at == 1 && !edge_have_)) { edge_have_ = false; return; }
    // The same symbol cut the other way.
    std::copy(fft_in_.begin(), fft_in_.end(), edge_in_.begin());
    std::copy(edge_other_.begin(), edge_other_.end(), edge_in_.begin() + static_cast<ptrdiff_t>(N - W));
    fft_->forward(edge_in_, edge_out_);
    for (int soft = 0; soft < 2; ++soft) {
        const ComplexBuf& Y = (soft == 1) == edge_on_ ? fft_out_ : edge_out_;
        for (size_t i = 0; i < np; ++i) {
            const ComplexSample ref = alloc_.pilot_values[i] * cur_sign_[i];
            edge_now_[soft][i] = std::abs(ref) > 1e-6f ? Y[alloc_.pilot_indices[i]] / ref : ComplexSample(0.f, 0.f);
        }
    }
    edge_have_ = at == 0;
    if (at == 0) {
        for (int soft = 0; soft < 2; ++soft) edge_row_[soft].swap(edge_now_[soft]);
        return;
    }
    // Two symbols in a row see the same channel, but for a turn and a gain common to all
    // carriers: what is left between them is noise, with what each cut lets in. A pilot whose
    // sign is not known yet (the pilot word) is taken as the sign that fits.
    double less = 0.0;
    for (int soft = 0; soft < 2; ++soft) {
        std::complex<double> a(0.0, 0.0);
        double e = 0.0;
        for (size_t i = 0; i < np; ++i) {
            a += std::conj(std::complex<double>(edge_row_[soft][i])) * std::complex<double>(edge_now_[soft][i]);
            e += std::norm(std::complex<double>(edge_row_[soft][i]));
        }
        if (!(e > 0.0)) return;
        a /= e;
        const double least = 1e-8 * e / static_cast<double>(np);     // rounding, on a signal without noise
        for (size_t i = 0; i < np; ++i) {
            const std::complex<double> h(edge_now_[soft][i]), was = a * std::complex<double>(edge_row_[soft][i]);
            less += (soft == 1 ? 1.0 : -1.0) * std::log(std::min(std::norm(h - was), std::norm(h + was)) + least);
        }
    }
    less /= static_cast<double>(np);
    if (!std::isfinite(less)) return;
    // One pair says only so much: a click in one of the two cuts turns nothing around.
    ++edge_pairs_;
    edge_vote_ += (std::clamp(less, -kEdgeSay, kEdgeSay) - edge_vote_) / static_cast<double>(std::min(edge_pairs_, kEdgeMemory));
    if (edge_pairs_ >= kEdgePairs && std::fabs(edge_vote_) > edgeMargin(kEdgeMargin, np * std::min(edge_pairs_, 2 * kEdgeMemory)))
        edge_on_ = edge_vote_ < 0.0;
}

void OFDMDemodulator::takePilotSigns() {
    // The pilots of this symbol are the allocation's values times their
    // polarities (pilotPolarity); every pilot reference below carries cur_sign_.
    if (sign_source_) {
        cur_sign_.assign(alloc_.pilotCount(), 1.f);
        sign_source_(sym_index_, cur_sign_);
        if (cur_sign_.size() != alloc_.pilotCount())
            throw std::logic_error("pilot sign source returned the wrong number of signs");
    } else {
        pilotPolarities(alloc_, sym_index_, cur_sign_);
    }
    ++sym_index_;
}

void OFDMDemodulator::keepPilotRow(bool usable) {
    pr_t_ += 1.0;
    pr_known_step_ = 0.0;
    if (pr_known_i_ < pr_known_.size()) {
        pr_known_step_ = pr_known_[pr_known_i_] - pr_known_now_;
        pr_known_now_  = pr_known_[pr_known_i_++];
    }
    if (!usable) return;
    const size_t np = pf_pos_.size();
    pr_h_.resize((pr_rows_ + 1) * np); pr_time_.resize(pr_rows_ + 1); pr_sh_.resize(pr_rows_ + 1); pr_kn_.resize(pr_rows_ + 1);
    for (size_t k = 0; k < np; ++k) {
        const size_t i = pf_pos_[k];
        pr_h_[pr_rows_ * np + k] = std::complex<double>(last_pilot_values_[i]) /
            (std::complex<double>(alloc_.pilot_values[i]) * static_cast<double>(cur_sign_[i]));
    }
    pr_time_[pr_rows_] = pr_t_; pr_sh_[pr_rows_] = pr_shift_; pr_kn_[pr_rows_] = pr_known_now_;
    const size_t nd = alloc_.dataCount();
    pr_pw_.resize((pr_rows_ + 1) * nd);
    for (size_t i = 0; i < nd; ++i) pr_pw_[pr_rows_ * nd + i] = std::norm(fft_out_[alloc_.data_indices[i]]);
    ++pr_rows_;
}

bool OFDMDemodulator::demodulate(const ComplexBuf& samples,
                                  ComplexBuf& data_symbols) {
    const size_t sym_len = p_.symbolLength();
    const size_t N       = p_.fft_size;

    if (samples.size() < sym_len) return false;

    takePilotSigns();
    ++pre_age_;

    // Strip CP + apply fractional-CFO derotation (a plain CP strip when no
    // CFO has been estimated, so a CFO-free stream is unchanged).
    stripAndDerotate(samples);

    // FFT
    fft_->forward(fft_in_, fft_out_);
    last_pilot_values_.resize(alloc_.pilotCount());
    for (size_t i = 0; i < alloc_.pilotCount(); ++i)
        last_pilot_values_[i] = fft_out_[alloc_.pilot_indices[i]];
    weighEdges(!disc_pending_ && !hold_pending_);
    if (pr_on_) keepPilotRow(!disc_pending_ && !hold_pending_);

    // A symbol marked with markDiscontinuity() holds a known step: its pilots
    // are not the channel. The estimate stays as the last symbol left it, and
    // the symbol's own noise is how far its pilots are from that estimate.
    const bool disc = disc_pending_;
    disc_pending_ = false;
    disc_nv_ = 0.f;
    // A held symbol (holdNextSymbol) is one nothing is learned from.
    const bool held = hold_pending_ && !disc;
    hold_pending_ = false;
    held_last_ = held;
    frame_pooled_ = false;

    // Channel estimation: Wiener with MMSE enabled, unless the preamble showed
    // the local interpolator to be the better one (setWienerAutoSelect()); else
    // LS + pilot interpolation.
    if (disc) {
        double e = 0.0;
        size_t n = 0;
        for (size_t i = 0; i < alloc_.pilotCount(); ++i) {
            const size_t idx = alloc_.pilot_indices[i];
            const ComplexSample ref = alloc_.pilot_values[i] * cur_sign_[i];
            if (std::abs(ref) <= 1e-6f) continue;
            e += static_cast<double>(std::norm(fft_out_[idx] - ch_est_[idx] * ref));
            ++n;
        }
        if (n > 0) disc_nv_ = static_cast<float>(e / static_cast<double>(n));
        disc_restart_ = true;
        if (pr_on_ && pr_drift_have_) window_delay_ += static_cast<float>(pr_drift_ + pr_known_step_);
    } else if (held) {
        // The estimate, the window delay, and the smoothing state stay.
        ++sro_held_;
        if (pr_on_ && pr_drift_have_) window_delay_ += static_cast<float>(pr_drift_ + pr_known_step_);
    } else if (mmse_ && wiener_active_) {
        // The channel moved at the step: the first symbol after it is taken
        // as it is, with no blend into the state from before it.
        restart_now_ = disc_restart_;
        disc_restart_ = false;
        if (restart_now_) mmse_->restartSmoothing();
        // Measure the window position first: the Wiener filter models the
        // channel's frequency SELECTIVITY, not the steep phase ramp an FFT
        // window sitting inside the CP adds, so the ramp is divided out before
        // interpolation and put back after. The same measurement drives the
        // timing loops below.
        updatePilotLS(fft_out_);
        if (pr_on_ && pr_drift_have_) {
            // The delay and its drift of the last frames, not this symbol's.
            window_delay_ += static_cast<float>(pr_drift_ + pr_known_step_);
        } else if (grp_n_ > 1) {
            window_delay_ = trackProfileDelay();
        } else {
            const float held_at = window_delay_;
            window_delay_ = trackWindowDelay();
            const double jump = static_cast<double>(window_delay_) - static_cast<double>(held_at);
            const bool second = jump_seen_;
            jump_seen_ = false;
            if (!prof_.paths.empty() && snr_db_ >= kNewPathMinSnrDb && std::fabs(jump) > kNewPathMinSamples &&
                std::fabs(jump) <= static_cast<double>(p_.cpLength())) {
                // The timing has slipped, or another path has come up over the
                // one followed. The pilots of this symbol alone tell: after a
                // slip one path at the new delay is all there is, while a path
                // that fades is still there when another passes it.
                window_delay_ = held_at;
                restart_now_ = true;
                updatePilotLS(fft_out_);
                int lo = 0, hi = 0;
                windowSearchRange(/*acquire=*/false, lo, hi);
                const float at = estimateWindowOffset(lo, hi);
                if (onePathAt(static_cast<double>(at))) {
                    window_delay_ = at;
                    mmse_->restartSmoothing();
                } else if (!second && std::fabs(jump) <= static_cast<double>(windowJumpLimit())) {
                    // A step this small is seen at once, and may lie inside this
                    // very symbol, which is then no path's. The next one tells.
                    jump_seen_ = true;
                } else {
                    // The reference stays, the path joins the profile.
                    for (DelayPath& q : prof_.paths) q.power *= 0.5;
                    prof_.paths.push_back({static_cast<double>(at) - static_cast<double>(held_at), 0.5});
                    applyDelayProfile();
                    mmse_->setDelayProfile(prof_, prof_noise_);
                    mmse_->rebuildWeights();
                }
            }
        }
        mmse_->setCommonDelay(window_delay_);
        mmse_->setPilotSigns(cur_sign_);
        mmse_->update(fft_out_);
        // Copy MMSE results to member state
        const auto& h = mmse_->estimate();
        const auto& m = mmse_->magnitude();
        for (size_t i = 0; i < N; ++i) {
            ch_est_[i] = h[i];
            ch_mag_[i] = m[i];
        }
        // snr_db_ / noise_var_ keep the preamble's estimate, exactly as on the
        // local path: it is unbiased (within 1 dB of the measured payload EVM
        // from 3 to 30 dB per-sample SNR) and it is what the per-carrier LLR
        // weights are built from. The Wiener filter's own in-burst estimate
        // only tunes its prior; it used to be copied here and read 4-4.5 dB
        // high, making LLRs that used noiseVariance() over-confident.
    } else {
        // LS at the pilots + delay-compensated per-run interpolation
        // (also updates window_delay_).
        restart_now_ = disc_restart_;
        disc_restart_ = false;
        estimateChannelFromPilots(fft_out_);
    }
    restart_now_ = false;

    // Extract & equalize data subcarriers
    data_symbols.resize(alloc_.dataCount());
    for (size_t i = 0; i < alloc_.dataCount(); ++i) {
        size_t idx = alloc_.data_indices[i];
        if (ch_mag_[idx] > 1e-6f) {
            data_symbols[i] = fft_out_[idx] / ch_est_[idx];
        } else {
            data_symbols[i] = fft_out_[idx];
        }
    }

    // ---- Sync hardening: residual phase + sample-rate offset tracking ----
    if (phase_tracker_) {
        ComplexBuf& eq_pilots = pt_eq_;
        ComplexBuf& ref_pilots = pt_ref_;
        eq_pilots.clear();
        ref_pilots.clear();
        // Each pilot counts by the power it arrives with, the mean weight 1: an
        // equalized pilot in a notch is noise divided by next to nothing, and
        // one of them would outweigh all the others.
        float pw = 0.f;
        for (size_t idx : alloc_.pilot_indices) pw += std::norm(ch_est_[idx]);
        if (cn_on_ && cn_wp_.size() == alloc_.pilotCount()) {
            pw = 0.f;
            for (size_t i = 0; i < alloc_.pilotCount(); ++i) pw += std::norm(ch_est_[alloc_.pilot_indices[i]]) * cn_wp_[i];
        }
        pw = pw > 0.f ? static_cast<float>(alloc_.pilotCount()) / pw : 0.f;
        for (size_t i = 0; i < alloc_.pilotCount(); ++i) {
            size_t idx = alloc_.pilot_indices[i];
            const float own = cn_on_ && cn_wp_.size() == alloc_.pilotCount() ? pw * cn_wp_[i] : pw;
            eq_pilots.push_back(fft_out_[idx] * std::conj(ch_est_[idx]) * own);
            ref_pilots.push_back(alloc_.pilot_values[i] * cur_sign_[i]);
        }
        // CLOSED loop: detectResidual derotates the pilots by the correction
        // apply() is about to make, so the PLL sees its own error and drives
        // it to zero. Fed the ABSOLUTE pilot phase instead, the detector
        // output is independent of the loop output, `freq_ += Ki*err` turns
        // estimator noise into an unbounded random walk and `phase_` becomes
        // its double integral — measured as the constellation collapsing from
        // -24 dB EVM to positive dB within a few hundred symbols.
        // A marked symbol gives the loop nothing to measure: an empty
        // detection leaves it coasting on its frequency.
        if (disc || held) { eq_pilots.clear(); ref_pilots.clear(); }
        float err = phase_tracker_->detectResidual(eq_pilots, ref_pilots);
        phase_tracker_->update(err);
        phase_tracker_->apply(data_symbols.data(), data_symbols.size());
    }

    // Fine timing / sample-rate offset. window_delay_ is measured by the
    // channel estimator every symbol (it has to be, to divide the phase ramp
    // out before interpolating); the loops below only interpret it.
    window_track_ = window_delay_ + static_cast<float>(applied_timing_);
    if (sro_ && !disc && !held && !pr_open_) {
        // The position ERROR the SFO resampler's PI loop consumes — measured
        // against the CP-center set point, not against zero, so the loop parks
        // the window with half a cyclic prefix of margin either way instead of
        // exactly on the symbol body where any wobble becomes ISI.
        sro_->setWindowOffset(windowOffsetSamples(), N);
        // ...and the honest clock RATE, from how the position drifts. Fed the
        // running position (corrections included) so an applied window nudge
        // does not read as a rate impulse.
        // After held symbols the drift is the sum over all of them.
        sro_->updateRate(window_track_, sym_len * (1 + sro_held_));
        sro_held_ = 0;
    }
    if (fine_timing_ && !disc && !held && !pr_open_) {
        // Position loop: hold the window at the CP center. The channel
        // estimator already divides the measured delay out, so this loop is
        // not fighting an EVM penalty — it exists to stop a slow clock offset
        // from walking the window out of the CP entirely.
        float bound = ft_cfg_.max_error;
        if (bound <= 0.f) bound = static_cast<float>(p_.cpLength());
        float meas = windowOffsetSamples();
        if (meas >  bound) meas =  bound;
        if (meas < -bound) meas = -bound;
        if (timingGuardOn() && !std::isfinite(meas)) {
            // A NaN reading passes both clamps above, and a NaN in the
            // accumulator becomes INT_MIN in the integer cast below: the
            // queued correction would then be about two billion samples.
            // Nothing is measured; the loop holds what it has queued.
            timing_accum_ = 0.f;
        } else if (ft_cfg_.deadband > 0.f && std::fabs(meas) <= ft_cfg_.deadband) {
            // Inside the deadband another loop owns the error: drop the
            // partial accumulation so it cannot creep into a slip later, and
            // leave anything already queued as it is.
            timing_accum_ = 0.f;
        } else {
            // Subtract what is already QUEUED. The caller typically drains
            // this once per codeword, so without it the loop spends a dozen
            // symbols integrating an error that its own outstanding
            // correction is about to remove and then overshoots by that
            // dozen samples — measured as the window oscillating between 12
            // and 24 samples on a drift-free stream.
            const float residual = meas - static_cast<float>(timing_pending_);
            timing_accum_ += ft_cfg_.gain * residual;
            // Checked in floating point before the conversion: an accumulator
            // that is huge or not a number would make the cast undefined, and
            // the sum below wrap.
            const int step = saturatingTruncate(timing_accum_);   // truncates to zero
            if (step != 0) {
                timing_accum_ -= static_cast<float>(step);
                timing_pending_ = saturatingAddStep(timing_pending_, step);
            }
            if (timingGuardOn()) {
                // The error that drives the loop is clamped to +-bound, so
                // the queue never needs to hold more than that.
                const int lim = saturatingTruncate(bound) + 1;
                if (timing_pending_ >  lim) timing_pending_ =  lim;
                if (timing_pending_ < -lim) timing_pending_ = -lim;
            }
        }
    }

    if (capturing_) {
        cap_y_.insert(cap_y_.end(), fft_out_.begin(), fft_out_.end());
        for (size_t i = 0; i < alloc_.pilot_indices.size(); ++i) cap_hp_.push_back(ch_est_[alloc_.pilot_indices[i]]);
        cap_trk_.push_back(phase_tracker_ ? phase_tracker_->phaseRad() : 0.f);
        cap_sign_.insert(cap_sign_.end(), cur_sign_.begin(), cur_sign_.end());
        cap_disc_.push_back(disc ? 1 : held ? 2 : 0);
        cap_disc_nv_.push_back(disc_nv_);
    }

    return true;
}

bool OFDMDemodulator::previewSymbol(const ComplexBuf& samples, ComplexBuf& cells,
                                    std::vector<float>& cell_nv) {
    const size_t N = p_.fft_size;
    if (samples.size() < p_.symbolLength()) return false;

    // Scratch is sized on the first call, whichever estimate it uses.
    preview_pre_.reserve(N);

    // fft_in_ and fft_out_ are scratch between calls; the derotation's sample
    // position is state and is put back.
    const uint64_t pos = rx_sample_pos_;
    stripAndDerotate(samples);
    rx_sample_pos_ = pos;
    fft_->forward(fft_in_, fft_out_);

    std::vector<float>& sign = preview_sign_;
    sign.assign(alloc_.pilotCount(), 1.f);
    if (sign_source_) {
        sign_source_(sym_index_, sign);
        if (sign.size() != alloc_.pilotCount())
            throw std::logic_error("pilot sign source returned the wrong number of signs");
    } else {
        pilotPolarities(alloc_, sym_index_, sign);
    }

    // The estimate: per symbol, or, in a pooled frame, the last pooled gain,
    // or the preamble's in this frame's timing.
    const ComplexBuf* h = &ch_est_;
    if (capturing_ && pool_h_.size() == N) {
        h = &pool_h_;
    } else if (capturing_ && pre_k_ > 0 && pre_h_.size() == N) {
        ComplexBuf& pre = preview_pre_;
        pre.assign(pre_h_.begin(), pre_h_.end());
        const double step = 2.0 * M_PI * static_cast<double>(pre_shift_) / static_cast<double>(N);
        for (size_t bin = 0; bin < N; ++bin) {
            const long f = bin < N / 2 ? static_cast<long>(bin)
                                       : static_cast<long>(bin) - static_cast<long>(N);
            pre[bin] *= ComplexSample(std::polar(1.0, step * static_cast<double>(f)));
        }
        h = &pre;
    }

    std::complex<double> acc(0.0, 0.0);
    for (size_t i = 0; i < alloc_.pilotCount(); ++i) {
        const size_t idx = alloc_.pilot_indices[i];
        const ComplexSample ref = (*h)[idx] * alloc_.pilot_values[i] * sign[i];
        acc += std::complex<double>(fft_out_[idx]) * std::conj(std::complex<double>(ref));
    }
    const ComplexSample turn = std::abs(acc) > 0.0
        ? ComplexSample(std::conj(acc) / std::abs(acc))
        : ComplexSample(1.f, 0.f);

    cells.resize(alloc_.dataCount());
    cell_nv.resize(alloc_.dataCount());
    for (size_t i = 0; i < alloc_.dataCount(); ++i) {
        const size_t idx = alloc_.data_indices[i];
        const ComplexSample g = (*h)[idx];
        cells[i] = (std::abs(g) > 1e-6f ? fft_out_[idx] / g : fft_out_[idx]) * turn;
        const float v = noise_bin_.empty() ? noise_var_ : noise_bin_[idx];
        cell_nv[i] = v / std::max(std::norm(g), 1e-12f);
    }
    return true;
}

void OFDMDemodulator::notifyRetune(double delta_hz) {
    if (mmse_ && delta_hz != 0.0) mmse_->forgetRotation();
}

#include "ofdm_open_paths.inl"
#include "ofdm_pilot_refresh.inl"

void OFDMDemodulator::notifyWindowShift(int samples) {
    if (samples == 0) return;
    edge_have_ = false;     // the symbols of a pair have one window
    const size_t N = p_.fft_size;
    if (N == 0) return;

    // Advancing the read pointer by n samples reduces the apparent channel
    // delay by n, which multiplies H(f) by e^{+j2 pi f n / N}. Carry the pilot
    // IIR memory across the move so the next symbol's blend is between two
    // estimates in the SAME timing frame. (The MMSE path stores its pilot
    // state with the common delay already divided out, so only the delays
    // it keeps move: shiftDelay.)
    const double a = 2.0 * M_PI * static_cast<double>(samples) /
                     static_cast<double>(N);
    for (size_t k = 0; k < pf_pos_.size(); ++k) {
        const size_t i = pf_pos_[k];
        if (i >= pilot_ls_prev_.size()) continue;
        const double ph = a * static_cast<double>(pf_freq_[k]);
        pilot_ls_prev_[i] *= ComplexSample(static_cast<float>(std::cos(ph)),
                                           static_cast<float>(std::sin(ph)));
    }
    window_delay_   -= static_cast<float>(samples);
    applied_timing_ += samples;
    pre_shift_      += samples;
    pr_shift_       += samples;
    if (mmse_) mmse_->shiftDelay(samples);
    for (size_t bin = 0; bin < pool_h_.size(); ++bin) {
        const long f = bin < N / 2 ? static_cast<long>(bin)
                                   : static_cast<long>(bin) - static_cast<long>(N);
        pool_h_[bin] *= ComplexSample(std::polar(1.0, a * static_cast<double>(f)));
    }
    // The smoothed position (the SFO loop's input) is in the same frame.
    if (sro_) sro_->shiftWindow(static_cast<float>(samples), N);
}

void OFDMDemodulator::setTimingGuardForTest(bool on) { g_timing_guard.store(on); }

int OFDMDemodulator::takeTimingCorrection() {
    const int n = timing_pending_;
    timing_pending_ = 0;
    notifyWindowShift(n);
    return n;
}

void OFDMDemodulator::enableFineTiming(const FineTimingConfig& cfg) {
    ft_cfg_ = cfg;
    if (!(ft_cfg_.gain > 0.f)) ft_cfg_.gain = 0.5f;           // zero, negative, or NaN
    if (!(ft_cfg_.max_error >= 0.f)) ft_cfg_.max_error = 0.f;  // negative or NaN: the CP
    if (!(ft_cfg_.deadband >= 0.f)) ft_cfg_.deadband = 0.f;   // negative or NaN
    fine_timing_    = true;
    timing_accum_   = 0.f;
    timing_pending_ = 0;
}

void OFDMDemodulator::disableFineTiming() {
    fine_timing_    = false;
    timing_accum_   = 0.f;
    timing_pending_ = 0;
}

void OFDMDemodulator::enableMMSE(const MMSEConfig& cfg) {
    mmse_ = std::make_unique<MMSEChannelEstimator>(
        p_.fft_size,
        alloc_.pilot_indices,
        alloc_.data_indices,
        alloc_.pilot_values,
        p_.sample_rate,
        cfg,
        alloc_.runs,        // run-aware neighbor selection
        p_.cpLength());     // automatic tau_rms = CP/4
}

void OFDMDemodulator::disableMMSE() {
    mmse_.reset();
}

void OFDMDemodulator::enableIntegerCFO(size_t max_bin_shift) {
    int_cfo_ = std::make_unique<IntegerCFOEstimator>(
        p_.fft_size, preamble_freq_ref_, max_bin_shift);
}

void OFDMDemodulator::disableIntegerCFO() {
    int_cfo_.reset();
    last_int_cfo_ = 0;
}

void OFDMDemodulator::enablePhaseTracker(const PhaseTrackerConfig& cfg) {
    PhaseTrackerConfig c = cfg;
    if (c.symbol_rate <= 0.f) {
        c.symbol_rate = static_cast<float>(p_.sample_rate)
                      / static_cast<float>(p_.symbolLength());
    }
    phase_tracker_ = std::make_unique<PhaseTracker>(c);
}

void OFDMDemodulator::disablePhaseTracker() {
    phase_tracker_.reset();
}

void OFDMDemodulator::enableSROTracking(const SROConfig& cfg) {
    sro_ = std::make_unique<SROEstimator>(cfg);
}

void OFDMDemodulator::disableSROTracking() {
    sro_.reset();
}

float OFDMDemodulator::timingSlopeNorm() const {
    return sro_ ? sro_->timingSlopeNorm(p_.fft_size) : 0.f;
}

float OFDMDemodulator::smoothedWindowOffsetSamples() const {
    return sro_ ? sro_->windowOffsetSamples(p_.fft_size) : windowOffsetSamples();
}

float OFDMDemodulator::clockRatePpm() const {
    return sro_ ? sro_->ratePpm() : 0.f;
}

float OFDMDemodulator::trackedPhaseRad() const {
    return phase_tracker_ ? phase_tracker_->phaseRad() : 0.f;
}

float OFDMDemodulator::trackedFreqHz() const {
    // The PLL advances its phase by freqRadPerSym() every OFDM symbol, i.e.
    // every symbolLength() samples.
    if (!phase_tracker_ || p_.symbolLength() == 0) return 0.f;
    return phase_tracker_->freqRadPerSym() * static_cast<float>(p_.sample_rate) /
           (6.283185307179586f * static_cast<float>(p_.symbolLength()));
}

void OFDMDemodulator::buildDataBinNoise(float noise_variance, size_t n,
                                        std::vector<float>& nv) const {
    nv.resize(n);
    if (!per_bin_llr_) {                 // legacy: one scalar for all bins
        std::fill(nv.begin(), nv.end(), noise_variance);
        return;
    }
    // The measured noise SHAPE, normalized so its active-bin mean is 1. The
    // caller keeps control of the absolute level (it may be passing a level
    // from elsewhere, e.g. a fixed test variance) while the demapper still
    // sees which carriers are noisier — the FM-composite case, where the
    // demodulator's noise density rises with the square of baseband
    // frequency, is a factor of several across one allocation. Clamped so a
    // single wild bin cannot dominate the codeword.
    const bool have_shape = (noise_bin_mean_ > 0.f &&
                             noise_bin_.size() == ch_mag_.size());
    for (size_t i = 0; i < n; ++i) {
        size_t idx = (i < alloc_.data_indices.size()) ? alloc_.data_indices[i] : 0;
        float shape = 1.f;
        if (have_shape && idx < noise_bin_.size() && noise_bin_[idx] > 0.f) {
            shape = noise_bin_[idx] / noise_bin_mean_;
            if (shape < 0.1f)  shape = 0.1f;
            if (shape > 10.0f) shape = 10.0f;
        }
        float h2 = (idx < ch_mag_.size()) ? ch_mag_[idx] * ch_mag_[idx] : 1.f;
        // Floor |H|^2 so a deep fade doesn't blow the noise to infinity (the
        // resulting LLRs would be ~0, which is the intended "no information"
        // outcome, but we keep it finite and bounded).
        if (h2 < 1e-3f) h2 = 1e-3f;
        nv[i] = noise_variance * shape / h2;
    }
}

bool OFDMDemodulator::demodulateSoft(const ComplexBuf& samples,
                                      std::vector<float>& llrs,
                                      float noise_variance, bool use_pwl,
                                      ComplexBuf* eq_out) {
    ComplexBuf data_syms;
    if (!demodulate(samples, data_syms)) return false;
    if (eq_out) *eq_out = data_syms;
    // Per-subcarrier noise weighting: ZF enhances noise on faded bins by
    // 1/|H(k)|^2, so hand the demapper the true per-bin noise instead of one
    // scalar. This is the largest coding-gain win on any frequency-selective
    // channel; on a flat channel it reduces to the scalar case.
    std::vector<float> nv;
    buildDataBinNoise(noise_variance, data_syms.size(), nv);
    if (use_pwl) mapper_->demapSoftPWL(data_syms, nv, llrs);
    else         mapper_->demapSoft   (data_syms, nv, llrs);
    return true;
}

bool OFDMDemodulator::demodulateSoftDD(const ComplexBuf& samples,
                                        std::vector<float>& llrs,
                                        float noise_variance,
                                        bool use_pwl,
                                        ComplexBuf* eq_out) {
    ComplexBuf data_syms;
    if (!demodulate(samples, data_syms)) return false;

    // Build a vector of hard-decided constellation references for each
    // data subcarrier — these are our "virtual pilots". Track the
    // confidence per symbol as 1 / (1 + |error|²): well-decided symbols
    // get ~1, ambiguous symbols get ≪ 1 and contribute little to the
    // refinement.
    const auto& const_pts = mapper_->constellation();
    // A held symbol makes no decision-directed update.
    if (const_pts.empty() || held_last_) {
        // BPSK with empty constellation array — fall back to plain LLR
        // (still per-bin weighted).
        if (eq_out) *eq_out = data_syms;
        std::vector<float> nv;
        buildDataBinNoise(noise_variance, data_syms.size(), nv);
        if (use_pwl) mapper_->demapSoftPWL(data_syms, nv, llrs);
        else         mapper_->demapSoft   (data_syms, nv, llrs);
        return true;
    }

    const size_t Nd = alloc_.dataCount();
    std::vector<ComplexSample> refs(Nd);
    std::vector<float> conf(Nd, 0.f);
    for (size_t i = 0; i < Nd && i < data_syms.size(); ++i) {
        uint16_t idx = mapper_->demapHard(data_syms[i]);
        if (idx >= const_pts.size()) idx = 0;
        refs[i] = const_pts[idx];
        float err2 = std::norm(data_syms[i] - refs[i]);
        // Half-life around |err|² = noise_variance: confident when the
        // residual matches the noise, untrustworthy otherwise.
        conf[i] = 1.f / (1.f + err2 / std::max(noise_variance, 1e-6f));
    }

    // Phase-frame consistency: demodulate() already rotated data_syms
    // (hence refs) by e^{-jφ} via the phase tracker. The raw fft_out_ is NOT
    // in that frame, so forming Y/X̂ from raw fft_out_ would bake φ into the
    // refined channel estimate, and re-applying the tracker afterward
    // double-counted it. Put fft_out_ into the SAME φ-corrected frame here
    // (one rotation), and DO NOT re-apply the tracker below.
    ComplexSample derot(1.f, 0.f);
    if (phase_tracker_)
        derot = std::polar(1.f, -phase_tracker_->phaseRad());

    if (persistent_dd_) {
        // -------------------------------------------------------------------
        // PERSISTENT (cross-symbol) decision-directed tracking.
        //
        // DESIGN — track the RESIDUAL, leash it to the pilots.
        //   The per-symbol pilot estimate h_pilot (ch_est_, fresh every symbol)
        //   already follows the channel's gross / common motion at the pilot
        //   bins; what it does NOT capture is the frequency-selective structure
        //   BETWEEN pilots, which pilot interpolation reconstructs imperfectly
        //   on a multipath channel. The decision-directed LS estimate h_ls at a
        //   DATA bin measures the TRUE channel there (modulo decision/noise
        //   error). So we accumulate the RESIDUAL  r = h_ls - h_pilot  with a
        //   slow per-bin IIR (dd_persist_ stores h_pilot + r, i.e. the absolute
        //   corrected estimate, but the IIR target is recomputed from the LIVE
        //   pilot each symbol). Averaging r across many symbols drives down its
        //   noise variance — the win intra-symbol DD (which blends 30 % of ONE
        //   noisy h_ls and throws it away) cannot get.
        //
        //   Tracking the residual rather than the absolute channel decouples the
        //   accumulator from the pilots' common-phase/gross motion: if the whole
        //   channel rotates, h_pilot rotates with it and r stays small, so the
        //   accumulator does NOT lag a moving channel (the failure mode of a
        //   naive absolute accumulator). A LEASH caps |corrected - h_pilot| to a
        //   fraction of |h_pilot|, so error propagation / confident-but-wrong
        //   runs can never pull a bin far from the live pilot estimate — the
        //   correction is bounded and self-healing.
        //
        //   trust (dd_conf_) is a slow low-pass of per-symbol confidence: the
        //   correction is applied in proportion to how consistently confident
        //   that bin's decisions have been. On a clean/static channel r → ~0 so
        //   the whole thing is a near-no-op; pilots keep a floor of influence.
        if (dd_persist_.size() != ch_est_.size() || !dd_seeded_) {
            dd_persist_ = ch_est_;          // lazy seed (no preamble yet)
            if (dd_conf_.size() != ch_est_.size())
                dd_conf_.assign(ch_est_.size(), 0.f);
            else
                std::fill(dd_conf_.begin(), dd_conf_.end(), 0.f);
            dd_seeded_ = true;
        }
        constexpr float RES_LP     = 0.12f; // residual IIR rate (per confident sym)
        constexpr float CONF_LP    = 0.08f; // confidence low-pass rate
        constexpr float TRUST_MAX  = 0.85f; // cap so pilots keep a floor
        constexpr float LEASH      = 0.50f; // max |corrected - pilot| / |pilot|
        for (size_t i = 0; i < Nd; ++i) {
            size_t bin = alloc_.data_indices[i];
            ComplexSample h_pilot = ch_est_[bin];   // LIVE per-symbol pilot estimate
            // Current accumulated residual relative to the live pilot.
            ComplexSample res = dd_persist_[bin] - h_pilot;
            if (std::abs(refs[i]) >= 1e-6f) {
                ComplexSample h_ls   = (fft_out_[bin] * derot) / refs[i];
                ComplexSample res_ls = h_ls - h_pilot;       // measured residual
                float step = RES_LP * conf[i];
                res = (1.f - step) * res + step * res_ls;     // average it down
                dd_conf_[bin] = (1.f - CONF_LP) * dd_conf_[bin] + CONF_LP * conf[i];
            }
            // Leash: never let the correction stray more than LEASH·|h_pilot|
            // from the live pilot estimate (bounds error propagation).
            float pil_mag = std::abs(h_pilot);
            float max_dev = LEASH * (pil_mag > 1e-6f ? pil_mag : 1e-6f);
            float res_mag = std::abs(res);
            if (res_mag > max_dev && res_mag > 1e-12f)
                res *= (max_dev / res_mag);
            dd_persist_[bin] = h_pilot + res;   // store absolute corrected estimate

            float trust = dd_conf_[bin];
            if (trust > TRUST_MAX) trust = TRUST_MAX;
            if (trust < 0.f)       trust = 0.f;
            // Apply the trusted fraction of the (leashed, averaged) residual.
            ComplexSample h_use = h_pilot + trust * res;
            ch_est_[bin] = h_use;
            ch_mag_[bin] = std::abs(h_use);
        }
    } else {
        // Refine ch_est_ at each data subcarrier by exponentially blending
        // the LS estimate Y/X̂ (in the φ-corrected frame) with the pilot estimate.
        // The blend weight scales with confidence — at conf=1 we accept
        // 30 % of the new LS measurement; at conf→0 we leave the pilot
        // estimate unchanged. INTRA-symbol only (discarded next symbol).
        constexpr float MAX_BLEND = 0.30f;
        for (size_t i = 0; i < Nd; ++i) {
            size_t bin = alloc_.data_indices[i];
            if (std::abs(refs[i]) < 1e-6f) continue;
            ComplexSample h_ls = (fft_out_[bin] * derot) / refs[i];
            float w = MAX_BLEND * conf[i];
            ch_est_[bin] = (1.f - w) * ch_est_[bin] + w * h_ls;
            ch_mag_[bin] = std::abs(ch_est_[bin]);
        }
    }

    // Re-equalize the data subcarriers with the refined channel, in the same
    // φ-corrected frame. The phase tracker is already folded into `derot`, so
    // it is NOT re-applied (that was the double-correction).
    ComplexBuf refined(Nd);
    for (size_t i = 0; i < Nd; ++i) {
        size_t bin = alloc_.data_indices[i];
        if (ch_mag_[bin] > 1e-6f) {
            refined[i] = (fft_out_[bin] * derot) / ch_est_[bin];
        } else {
            refined[i] = data_syms[i];
        }
    }

    // Per-bin weighting uses the REFINED |H| (ch_mag_ was updated above).
    if (eq_out) *eq_out = refined;
    std::vector<float> nv;
    buildDataBinNoise(noise_variance, refined.size(), nv);
    if (use_pwl) mapper_->demapSoftPWL(refined, nv, llrs);
    else         mapper_->demapSoft   (refined, nv, llrs);
    return true;
}

void OFDMDemodulator::updatePilotLS(const ComplexBuf& freq) {
    if (pilot_ls_prev_.size() != alloc_.pilotCount())
        pilot_ls_prev_.assign(alloc_.pilotCount(), ComplexSample(1.f, 0.f));

    for (size_t i = 0; i < alloc_.pilotCount(); ++i) {
        const size_t idx = alloc_.pilot_indices[i];
        const ComplexSample ref = alloc_.pilot_values[i] * cur_sign_[i];
        if (std::abs(ref) <= 1e-6f) continue;
        const ComplexSample h_ls = freq[idx] / ref;
        // Time-direction IIR on the pilot LS. The smoothing memory lives in
        // pilot_ls_prev_, NOT ch_est_ — the latter is rewritten every symbol
        // by the interpolation, so feeding it back made the IIR smooth
        // against its own output instead of the previous pilot measurement
        // (fine on a static channel, unpredictable on a time-varying one).
        // Seeded from the preamble in processPreamble(), so on a static
        // channel this reproduces the preamble estimate exactly.
        pilot_ls_prev_[i] = restart_now_ ? h_ls : 0.7f * h_ls + 0.3f * pilot_ls_prev_[i];
    }
}

void OFDMDemodulator::windowSearchRange(bool acquire, int& lo, int& hi) const {
    const int N  = static_cast<int>(p_.fft_size);
    const int cp = static_cast<int>(p_.cpLength());
    // A uniform pilot grid of spacing S samples the channel every S bins, so
    // the matched-filter metric the tracking search evaluates repeats every
    // N/S samples: tau and tau + N/S are indistinguishable to a grid, apart
    // from what the run-end pilots and the phase between the runs add, and
    // those depend on the guard geometry and on the FRACTIONAL part of the
    // true delay. At some fractions the alias wins outright (measured at FFT
    // 512 and 1024: every data carrier rotated by 2*pi*j/S, +8 to +20 dB EVM).
    // So the tracking span is kept strictly inside one alias period and the
    // search cannot select an alias of the grid it searches, whatever the
    // geometry. The period is the plain grid spacing S, with no decimation
    // of the pilot set in estimateWindowOffset(), which would shorten it.
    const int spacing = static_cast<int>(std::max<size_t>(2, p_.pilot_spacing));
    const int W = std::max(2, N / spacing);       // alias period in samples

    if (acquire) {
        // Fresh acquisition (searched on the full-band preamble estimate by
        // acquireWindowOffset, which is unambiguous over N, so the span is not
        // limited by the pilot grid). Sync aims at the symbol body, and a
        // receiver may deliberately open the window up to a whole CP early,
        // so every ISI-free position [0, cp] is in range — INCLUDING cp, the
        // CP's first sample — plus a margin of cp/2 on either side for a
        // window that erred late (refusing negative delays would fold a window
        // one sample late onto "cp - 1 samples early", a completely different
        // channel at every non-pilot carrier) or slightly too early.
        lo = -(cp / 2);
        hi = cp + cp / 2 + 1;
        if (hi - lo >= N) {                 // cannot happen for cp <= N/4
            lo = -(N / 4);
            hi = N / 2;
        }
        if (hi <= lo) hi = lo + 1;
        return;
    }
    // Tracking: center on the previous measurement, so a clock offset that
    // carries the window negative or past the CP is followed one symbol at a
    // time. The window moves a small fraction of a sample per symbol (and a
    // slip the caller makes arrives through notifyWindowShift(), which moves
    // the center with it), so a span a little under one alias period covers
    // every legitimate step. 2*half integer positions c-half .. c+half-1 are
    // at most 2*half - 1 < W apart. The cap only bounds the per-symbol cost.
    int half = W / 2;
    if (half > 96) half = 96;
    if (half < 1)  half = 1;
    const int c = static_cast<int>(std::lround(window_delay_));
    lo = c - half;
    hi = c + half;
}

// Consecutive symbols a reading beyond the jump limit must repeat before the
// tracked delay follows it when the pilots give no evidence about the old
// delay. 6 holds the window delay through the pilot grid's low-SNR hops
// (carrier_link_acquire_test 14r at -4.37 dB: window moved back 12 times to 0 at FFT 64,
// 3 to 0 on the SSB plan). The hold applies only while the pilots carry signal
// (kWindowPeakFloor): kept through the noise after a burst it left the next
// burst's first frame undecoded (frontend_test 7a at the 1 % point + 3 dB: 58
// of 60 to 56).
static constexpr int kWindowJumpConfirm = 6;
// Evidence that a jump is a real timing step and not a hop of the pilot grid:
// the match at the held delay has fallen below kWindowDeadFraction of its
// running mean while the match at the new reading is at least
// kWindowAliveFraction of it. kWindowEvidenceReadings such readings in a row
// at the same new delay are enough, so a real step of 2 to 4 samples is
// followed after 2 symbols instead of 6. At FFT 64 and 15 dB the 6-reading hold
// cost 167 to 193 of 1200 codewords on steps of 2 to 4 samples; with no hold at
// all the floor lost 230 to 250 of 1200 to false jumps, and the evidence rule
// keeps the hold wherever either match is ambiguous.
static constexpr float kWindowDeadFraction  = 0.4f;
static constexpr float kWindowAliveFraction = 0.8f;
static constexpr int   kWindowEvidenceReadings = 2;
// Share of the running mean match below which the pilots carry no signal.
// Measured (noise after a burst: matches 0.1 to 0.65, mean 0.24, against 0.97
// in the burst). Window moved back at -4.37 dB in carrier_link_acquire_test 14r, FFT 64
// / FFT 128 / SSB FFT 256, by floor: 1e9 (no hold) 12/0/3; 0.6 9/0/4; 0.5 9/0/1;
// 0.4 5/0/0; 0.35 2/0/0; 0.30 and every floor down to 0.1 0/0/0. First frame
// after key-up in frontend_test 7a (QPSK 1/2, 60 bursts): 58 of 60 from 0.30 up,
// 57 at 0.28, 56 at 0.25 and below, which fails the gate there. The same bench
// over 300 bursts gives 287 to 288 of 300 at every floor but 0.28 (283) and 0.25
// (285), so the 60-burst count moves by a few bursts under any perturbation and
// is not a property of the floor; 0.30 is the one value that satisfies both tests.
static constexpr float kWindowPeakFloor = 0.30f;

int OFDMDemodulator::windowJumpLimit() const {
    const int spacing = static_cast<int>(std::max<size_t>(2, p_.pilot_spacing));
    const int W = std::max(2, static_cast<int>(p_.fft_size) / spacing);
    return std::max(1, std::min(W / 4, 24));
}

// ---------------------------------------------------------------------------
// Delay profile
// ---------------------------------------------------------------------------

void OFDMDemodulator::measureDelayProfile(double moved, bool keep) {
    using cd = std::complex<double>;
    const size_t N = p_.fft_size;
    const double cp = static_cast<double>(p_.cpLength());
    const double w0 = 2.0 * M_PI / static_cast<double>(N);
    prof_.paths.reserve(kPathRoom);
    grp_turn_.reserve(kGroupPaths * pf_pos_.size());   // demodulate() may need them for a path that comes up
    grp_h_.reserve(pf_pos_.size());
    grp_inv_.reserve(kGroupPaths * kGroupPaths);
    if (!keep) prof_.paths.clear();
    for (DelayPath& p : prof_.paths) p.delay -= moved;

    // The preamble's estimate, turned to the reference delay.
    std::vector<cd>& r = prof_res_;
    r.clear();
    double e = 0.0;
    for (const CarrierRun& run : alloc_.runs)
        for (size_t j = 0; j < run.count; ++j) {
            const double f = static_cast<double>(run.first_freq) + static_cast<double>(j);
            r.push_back(cd(ch_est_[run.first_bin + j]) * std::polar(1.0, w0 * f * static_cast<double>(window_delay_)));
            e += std::norm(r.back());
        }
    const double n = static_cast<double>(r.size());
    const double K = static_cast<double>(std::max<size_t>(pre_bodies_, 1));
    const double var = static_cast<double>(noise_var_) / (K * static_cast<double>(level_ratio_) * static_cast<double>(level_ratio_));
    prof_var_ = var;
    const double sig = n > 0.0 ? e / n - var : 0.0;
    if (!(sig > 0.0) || !std::isfinite(sig)) { prof_.paths.clear(); applyDelayProfile(); return; }
    prof_noise_ = std::max(static_cast<double>(noise_var_) / sig, 0.0);

    // sum_f r(f) e^{j w0 f d}, and through `step` how far from d its greatest
    // square lies for a path that stands alone.
    double fm = 0.0, fv = 0.0;
    for (const CarrierRun& run : alloc_.runs)
        for (size_t j = 0; j < run.count; ++j) {
            const double f = static_cast<double>(run.first_freq) + static_cast<double>(j);
            fm += f; fv += f * f;
        }
    fm /= n;
    fv = std::max(fv / n - fm * fm, 1e-9);
    auto match = [&](double d, double* step = nullptr) {
        cd acc(0.0, 0.0), der(0.0, 0.0);
        size_t i = 0;
        for (const CarrierRun& run : alloc_.runs) {
            cd t = std::polar(1.0, w0 * d * static_cast<double>(run.first_freq));
            const cd st = std::polar(1.0, w0 * d);
            double f = static_cast<double>(run.first_freq) - fm;
            for (size_t j = 0; j < run.count; ++j, ++i) { const cd v = r[i] * t; acc += v; der += f * v; f += 1.0; t *= st; }
        }
        if (step) *step = std::norm(acc) > 0.0 ? std::clamp(-std::imag(std::conj(acc) * der) / (w0 * fv * std::norm(acc)), -0.5, 0.5) : 0.0;
        return acc;
    };
    auto add = [&](double d, cd g) {
        size_t i = 0;
        for (const CarrierRun& run : alloc_.runs) {
            cd t = std::polar(1.0, -w0 * d * static_cast<double>(run.first_freq)) * g;
            const cd st = std::polar(1.0, -w0 * d);
            for (size_t j = 0; j < run.count; ++j, ++i) { r[i] += t; t *= st; }
        }
    };
    // Paths one at a time, the strongest left first, each taken out before the
    // next is looked for, and all of them fitted again after each new one until
    // they stand still, or close ones leave ghosts that are found as paths. A
    // path counts when noise alone would reach its match once in about 10^4
    // preambles, and when it stands above kPathFloor of the channel.
    struct Found { double d; cd g; };
    std::vector<Found> got;
    const double reach = 1.25 * cp;
    const double least = std::max(kPathNoiseFactor * var / n, kPathFloor * sig);
    for (size_t l = 0; l < kMaxPaths; ++l) {
        pw_pin_.assign(N, ComplexSample(0.f, 0.f));
        size_t i = 0;
        for (const CarrierRun& run : alloc_.runs)
            for (size_t j = 0; j < run.count; ++j, ++i) pw_pin_[run.first_bin + j] = ComplexSample(r[i]);
        fft_->inverse(pw_pin_, pw_pout_);
        double best = -1.0, at = 0.0;
        const long Ni = static_cast<long>(N), top = std::min(static_cast<long>(reach), Ni / 2 - 1);
        for (long d = -top; d <= top; ++d) {
            const double m = static_cast<double>(std::norm(pw_pout_[static_cast<size_t>(((d % Ni) + Ni) % Ni)]));
            if (m > best) { best = m; at = static_cast<double>(d); }
        }
        double step = 0.0;
        for (int k = 0; k < 3; ++k) { match(at, &step); at += step; }
        const cd g = match(at) / n;
        if (!(std::norm(g) > least)) break;
        add(at, -g);
        got.push_back({at, g});
        double far = 1.0;
        for (int pass = 0; pass < kFitPasses && far > kFitStill && got.size() > 1; ++pass) {
            far = 0.0;
            for (Found& q : got) {
                add(q.d, q.g);
                match(q.d, &step);
                q.d += step;
                q.g = match(q.d) / n;
                add(q.d, -q.g);
                far = std::max(far, std::fabs(step));
            }
        }
    }
    // What the paths leave over. Echoes not found spread over all carriers; a
    // tone stands on one or two, and counted as echoes it opens the filter to
    // delays where nothing is (13 dB over a carrier at FFT 64, QPSK: 30 % of the
    // codewords decoded, 94 % with the tone apart). The mean of the others comes
    // from the median, which a few carriers do not move.
    std::vector<double> rest(r.size());
    for (size_t i = 0; i < r.size(); ++i) rest[i] = std::norm(r[i]);
    std::nth_element(rest.begin(), rest.begin() + static_cast<std::ptrdiff_t>(rest.size() / 2), rest.end());
    const double most = kStrayFactor * rest[rest.size() / 2] / std::log(2.0);
    prof_.strays.clear();
    double left = 0.0, sum = 0.0;
    size_t at_r = 0;
    for (const CarrierRun& run : alloc_.runs)
        for (size_t j = 0; j < run.count; ++j, ++at_r) {
            const double p = std::norm(r[at_r]);
            if (p > most) prof_.strays.push_back({static_cast<int>(run.first_freq) + static_cast<int>(j), p / sig});
            else          left += p;
        }
    left = left / (n - static_cast<double>(prof_.strays.size())) - var;
    if (!(left > kFloorSigma * var / std::sqrt(n))) left = 0.0;
    for (const Found& q : got) sum += std::norm(q.g);
    const double all = sum + left;
    if (!(sum > 0.0)) { prof_.paths.clear(); applyDelayProfile(); return; }

    // Into the profile kept: a path met again adds to its own entry.
    const double fresh = prof_.paths.empty() ? 1.0 : kProfileFresh;
    for (DelayPath& p : prof_.paths) p.power *= 1.0 - fresh;
    for (const Found& q : got) {
        const double pw = fresh * std::norm(q.g) / all;
        DelayPath* near = nullptr;
        for (DelayPath& p : prof_.paths)
            if (std::fabs(p.delay - q.d) <= 1.0 && (!near || std::fabs(p.delay - q.d) < std::fabs(near->delay - q.d))) near = &p;
        if (near) {
            near->delay = (near->delay * near->power + q.d * pw) / std::max(near->power + pw, 1e-30);
            near->power += pw;
        } else {
            prof_.paths.push_back({q.d, pw});
        }
    }
    prof_.paths.erase(std::remove_if(prof_.paths.begin(), prof_.paths.end(), [&](const DelayPath& p) {
        return p.power < 0.1 * kPathFloor || std::fabs(p.delay) > 2.0 * cp; }), prof_.paths.end());
    prof_.path_half   = kPathHalfWidth;
    prof_.floor_power = std::max((1.0 - fresh) * prof_.floor_power + fresh * left / all, kFloorShare);
    applyDelayProfile();
}

void OFDMDemodulator::applyDelayProfile() {
    using cd = std::complex<double>;
    const double cp = static_cast<double>(p_.cpLength());
    double top = 0.0;
    for (const DelayPath& p : prof_.paths) top = std::max(top, p.power);

    // Set point: moved only as far as the outer paths need.
    double lo = 0.0, hi = 0.0;
    for (const DelayPath& p : prof_.paths)
        if (p.power >= kCenterPathShare * top) { lo = std::min(lo, p.delay); hi = std::max(hi, p.delay); }
    const double room = 0.375 * cp;
    double c = 0.0;
    if (hi - lo > 2.0 * room) c = 0.5 * (hi + lo);
    else if (hi > room)       c = hi - room;
    else if (lo < -room)      c = lo + room;
    prof_center_ = static_cast<float>(c);
    prof_.floor_center = c;
    prof_.floor_span   = cp;

    // The paths followed together, the strongest first.
    const size_t np = pf_pos_.size();
    DelayPath g[kGroupPaths];
    size_t L = 0;
    for (const DelayPath& p : prof_.paths) {
        if (p.power < kGroupPathShare * top) continue;
        size_t at = L;
        while (at > 0 && g[at - 1].power < p.power) --at;
        if (at >= kGroupPaths) continue;
        L = std::min(L + 1, kGroupPaths);
        for (size_t i = L - 1; i > at; --i) g[i] = g[i - 1];
        g[at] = p;
    }
    L = std::min(L, np / 2);
    grp_n_ = 0;
    grp_lost_ = 0;
    if (L < 2) return;
    const double w0 = 2.0 * M_PI / static_cast<double>(p_.fft_size);
    grp_turn_.resize(L * np);
    grp_h_.resize(np);
    for (size_t k = 0; k < np; ++k)
        for (size_t l = 0; l < L; ++l)
            grp_turn_[l * np + k] = std::polar(1.0, w0 * static_cast<double>(pf_freq_[k]) * g[l].delay);
    // Inverse of G_ab = sum_k turn_a conj(turn_b), each path loaded by the noise
    // of a pilot over its power, by Gauss-Jordan: a weak path takes from the
    // pilots only what it is expected to hold.
    cd a[2 * kGroupPaths * kGroupPaths];
    for (size_t i = 0; i < L; ++i) {
        for (size_t j = 0; j < L; ++j)
            for (size_t k = 0; k < np; ++k) a[i * 2 * L + j] += grp_turn_[i * np + k] * std::conj(grp_turn_[j * np + k]);
        a[i * 2 * L + i] += prof_noise_ / std::max(g[i].power, 1e-9) + 1e-6 * static_cast<double>(np);
        a[i * 2 * L + L + i] = cd(1.0, 0.0);
    }
    for (size_t i = 0; i < L; ++i) {
        const cd d = a[i * 2 * L + i];
        for (size_t j = 0; j < 2 * L; ++j) a[i * 2 * L + j] /= d;
        for (size_t m = 0; m < L; ++m) {
            if (m == i) continue;
            const cd f = a[m * 2 * L + i];
            for (size_t j = 0; j < 2 * L; ++j) a[m * 2 * L + j] -= f * a[i * 2 * L + j];
        }
    }
    grp_inv_.resize(L * L);
    for (size_t i = 0; i < L; ++i)
        for (size_t j = 0; j < L; ++j) grp_inv_[i * L + j] = a[i * 2 * L + L + j];
    grp_n_ = L;
    grp_zero_ = 0.0;
}

bool OFDMDemodulator::onePathAt(double delay) const {
    const double w = 2.0 * M_PI / static_cast<double>(p_.fft_size) * delay;
    std::complex<double> a(0.0, 0.0);
    double e = 0.0;
    size_t np = 0;
    for (size_t k = 0; k < pf_pos_.size(); ++k) {
        // What a tone adds to its pilot is not the channel's.
        if (std::any_of(prof_.strays.begin(), prof_.strays.end(), [&](const StrayCarrier& c) { return c.freq == pf_freq_[k]; })) continue;
        ++np;
        const std::complex<double> h(pilot_ls_prev_[pf_pos_[k]]);
        e += std::norm(h);
        a += h * std::polar(1.0, w * static_cast<double>(pf_freq_[k]));
    }
    if (np < 3) return false;
    // The path's gain and its delay are fitted. The chance part of the rest is
    // 1 / sqrt(pilots) of the noise.
    const double n = static_cast<double>(np), dof = n - 2.0;
    const double rest = (e - std::norm(a) / n) / dof * n;
    const double noise = prof_noise_ / (1.0 + prof_noise_);
    return rest <= (noise * (1.0 + 3.0 / std::sqrt(dof)) + kOnePathRest) * e;
}

bool OFDMDemodulator::groupShift(const ComplexBuf& pilots, double held, double zero, double& shift) {
    using cd = std::complex<double>;
    const size_t np = pf_pos_.size(), L = grp_n_;
    const double w0 = 2.0 * M_PI / static_cast<double>(p_.fft_size);
    // The pilots at the held delay are h = T a, T the turns of the paths and a
    // their gains, free from symbol to symbol. A shift d of the whole group adds
    // d g with g = -j w (T a), of which T can take up a part itself: with P the
    // projection on what T leaves open, d = Re(g^H P h) / (g^H P g). Two paths
    // closer than the band resolves leave little of g open.
    double e = 0.0;
    cd s[kGroupPaths], a[kGroupPaths], v[kGroupPaths];
    for (size_t k = 0; k < np; ++k) {
        const cd h(pilots[pf_pos_[k]]);
        e += std::norm(h);
        grp_h_[k] = h * std::polar(1.0, w0 * static_cast<double>(pf_freq_[k]) * held);
        for (size_t l = 0; l < L; ++l) s[l] += grp_h_[k] * grp_turn_[l * np + k];
    }
    shift = 0.0;
    if (!(e > 0.0) || !std::isfinite(e)) return true;
    for (size_t l = 0; l < L; ++l)
        for (size_t m = 0; m < L; ++m) a[l] += grp_inv_[l * L + m] * s[m];
    double left = 0.0, num = 0.0, den = 0.0;
    for (size_t k = 0; k < np; ++k) {
        cd fit(0.0, 0.0);
        for (size_t l = 0; l < L; ++l) fit += a[l] * std::conj(grp_turn_[l * np + k]);
        const double w = w0 * static_cast<double>(pf_freq_[k]);
        const cd r = grp_h_[k] - fit, g = cd(0.0, -w) * fit;
        left += std::norm(r);
        num  += std::real(std::conj(g) * r);
        den  += std::norm(g);
        for (size_t l = 0; l < L; ++l) v[l] += g * grp_turn_[l * np + k];
    }
    for (size_t l = 0; l < L; ++l)
        for (size_t m = 0; m < L; ++m) den -= std::real(std::conj(v[l]) * grp_inv_[l * L + m] * v[m]);
    const double noise = prof_noise_ / (1.0 + prof_noise_);
    if (e - left < 0.6 * (1.0 - noise) * e) return false;
    // The reading counts against a delay known to kGroupStep beforehand: what
    // the pilots do not show is not followed. The noise is what the shift leaves
    // over: with the shift counted in as well, a clock offset in fading was
    // followed too slowly (60 ppm on FFT 128: 61 of 1596 codewords lost, 6 now).
    const double after = den > 1e-9 * e ? std::max(left - num * num / den, 0.0) : left;
    const double n = after / static_cast<double>(np - L > 1 ? np - L - 1 : 1);
    const double load = 0.5 * n / (kGroupStep * kGroupStep);
    // The zero is taken from the reading before that: a reading scaled down
    // against a zero that is not would leave the rest of the zero as a shift.
    if (den + load > 0.0) shift = std::clamp((num - zero * std::max(den, 0.0)) / (std::max(den, 0.0) + load), -1.0, 1.0);
    return true;
}

float OFDMDemodulator::trackProfileDelay() {
    double d = 0.0;
    if (!groupShift(pilot_ls_prev_, static_cast<double>(window_delay_), grp_zero_, d)) {
        // The group is not where it was: the timing has made a step. Where the
        // search finds a path the whole group is tried, and followed at once
        // when it fits: held for some symbols the estimate settles at the old
        // delay, and the late move then breaks it a second time. Not in the
        // noise, where a deep fade looks the same.
        int lo = 0, hi = 0;
        windowSearchRange(/*acquire=*/false, lo, hi);
        const float at = estimateWindowOffset(lo, hi);
        if (snr_db_ >= kNewPathMinSnrDb && std::isfinite(at) &&
            std::fabs(at - window_delay_) <= static_cast<float>(windowJumpLimit()) &&
            groupShift(pilot_ls_prev_, static_cast<double>(at), grp_zero_, d)) {
            grp_lost_ = 0;
            return static_cast<float>(static_cast<double>(at) + d);
        }
        // Nowhere for several symbols: one path is searched for again until a
        // preamble has measured the profile anew.
        if (++grp_lost_ < kWindowJumpConfirm) return window_delay_;
        grp_n_ = 0;
        grp_lost_ = 0;
        return trackWindowDelay();
    }
    grp_lost_ = 0;
    return static_cast<float>(static_cast<double>(window_delay_) + d);
}

float OFDMDemodulator::trackWindowDelay() {
    int lo = 0, hi = 0;
    windowSearchRange(/*acquire=*/false, lo, hi);
    const float raw = estimateWindowOffset(lo, hi);
    // A reading that is not a number (pilots that overflowed) is no reading:
    // the delay held stays, so the loops that follow it never see a NaN.
    if (timingGuardOn() && !std::isfinite(raw) && std::isfinite(window_delay_)) return window_delay_;
    const float lim = static_cast<float>(windowJumpLimit());
    // The hold protects a reading the pilots support. A match well below the
    // level this lock has seen (kWindowPeakFloor of its running mean) means the
    // pilots carry no signal, the burst has ended: nothing to protect, and a
    // delay held through that noise is stale for the next burst.
    const bool signal = window_peak_mean_ <= 0.f ||
                        window_peak_ >= kWindowPeakFloor * window_peak_mean_;
    if (signal)
        window_peak_mean_ = window_peak_mean_ <= 0.f
            ? window_peak_
            : window_peak_mean_ + (window_peak_ - window_peak_mean_) * (1.f / 16.f);
    if (!signal || std::fabs(raw - window_delay_) <= lim) {
        window_jump_run_ = 0;
        window_dead_run_ = 0;
        return raw;
    }
    ++window_jumps_seen_;
    const bool evidence = window_old_match_ < kWindowDeadFraction * window_peak_mean_ &&
                          window_peak_ >= kWindowAliveFraction * window_peak_mean_;
    if (window_jump_run_ > 0 && std::fabs(raw - window_jump_cand_) <= 1.5f) {
        ++window_jump_run_;
        window_dead_run_ = evidence ? window_dead_run_ + 1 : 0;
    } else {
        window_jump_run_ = 1;
        window_dead_run_ = evidence ? 1 : 0;
    }
    window_jump_cand_ = raw;
    if (window_jump_run_ >= kWindowJumpConfirm ||
        window_dead_run_ >= kWindowEvidenceReadings) {
        window_jump_run_ = 0;
        window_dead_run_ = 0;
        ++window_jumps_accepted_;
        return raw;
    }
    return window_delay_;
}

float OFDMDemodulator::estimateWindowOffset(int lo, int hi) const {
    const size_t np = pf_bin_.size();
    if (np < 2 || pilot_ls_prev_.size() < alloc_.pilotCount()) return 0.f;
    if (hi <= lo) return 0.f;

    const size_t N = p_.fft_size;
    if (N == 0) return 0.f;
    const double TWO_PI = 2.0 * M_PI;

    // ---- Coarse: matched-filter search over [lo, hi) --------------------
    //     M(tau) = |Sum_p H_p * exp(+j 2 pi f_p tau / N)|
    // A phase REGRESSION cannot do this job: it needs |dphi| <= pi between
    // neighboring pilots, i.e. a delay under N/(2*spacing) — 16 samples on
    // the shipped 256-point/8-bin grid, half the cyclic prefix. A search has
    // no such limit inside the range it covers.
    //
    // Cost is (pilots x span) complex multiplies; the tracking span is at most
    // 192 positions, so even a 4096-point allocation stays cheap. The pilot
    // set is NOT decimated: taking every k-th pilot turns a grid of spacing S
    // into one of spacing k*S and shrinks the alias period to N/(k*S), which
    // is exactly what lets an alias into the span. The coarse stage only has
    // to land within a sample; the refinement does the rest.
    //
    // Run groups (windowSearchGroups) are combined NON-coherently: each
    // group's matched-filter sum is squared and the squares are added. A
    // coherent sum over two bands whose centers are D bins apart has grating
    // lobes every N / D samples (about 1.8 samples for centers 288 bins apart
    // at FFT 512), and at a fractional delay a neighboring lobe can out-score
    // the true one, so the integer peak lands a sample or more off. Runs that
    // are adjacent in frequency (the split at index 0, a gap of a few bins)
    // are one group and are summed coherently: they are one wide band, and
    // splitting it would double the timing jitter (measured, default FFT 256
    // allocation, 10 dB: 0.038 samples rms with the split, see
    // windowSearchJitterSamples()). With a single group the metric is the
    // coherent sum.
    ComplexBuf &h = wk_h_, &rot = wk_rot_, &step = wk_step_;
    std::vector<size_t>& rid = wk_rid_;
    h.clear(); rot.clear(); step.clear(); rid.clear();
    h.reserve(np); rot.reserve(np); step.reserve(np); rid.reserve(np);
    size_t run_of = 0;
    for (size_t k = 0; k < np; ++k) {
        while (run_of + 1 < pf_group_end_.size() && k >= pf_group_end_[run_of])
            ++run_of;
        const ComplexSample hp = pilot_ls_prev_[pf_pos_[k]];
        if (std::abs(hp) < 1e-12f) continue;
        rid.push_back(run_of);
        h.push_back(hp / std::abs(hp));      // phase only: amplitude taper on a
                                             // faded band must not tilt the peak
        const double f = static_cast<double>(pf_freq_[k]);
        const double a0 = TWO_PI * f * static_cast<double>(lo) /
                          static_cast<double>(N);
        rot.emplace_back(static_cast<float>(std::cos(a0)),
                         static_cast<float>(std::sin(a0)));
        const double a = TWO_PI * f / static_cast<double>(N);
        step.emplace_back(static_cast<float>(std::cos(a)),
                          static_cast<float>(std::sin(a)));
    }
    const size_t nc = h.size();
    if (nc < 2) return 0.f;

    float best = -1.f;
    int best_tau = lo;
    const int held_tau = static_cast<int>(std::lround(window_delay_));
    float held = -1.f;
    const size_t nr = std::max<size_t>(1, pf_group_end_.size());
    ComplexBuf& acc = wk_acc_;
    acc.resize(nr);
    for (int tau = lo; tau < hi; ++tau) {
        std::fill(acc.begin(), acc.end(), ComplexSample(0.f, 0.f));
        for (size_t i = 0; i < nc; ++i) acc[rid[i]] += h[i] * rot[i];
        float m = 0.f;
        for (size_t r = 0; r < nr; ++r) m += std::norm(acc[r]);
        if (m > best) { best = m; best_tau = tau; }
        if (tau == held_tau) held = m;
        for (size_t i = 0; i < nc; ++i) rot[i] *= step[i];
    }

    window_peak_ = best / static_cast<float>(nc * nc);
    // The match at the delay the window is held at; outside the range (an
    // acquisition-width search) there is no reading of it.
    window_old_match_ = held < 0.f ? window_peak_ : held / static_cast<float>(nc * nc);
    return refineWindowOffset(best_tau);
}

float OFDMDemodulator::acquireWindowOffset(int lo, int hi) {
    const size_t N = p_.fft_size;
    if (N == 0 || hi <= lo) return 0.f;

    // Phase-only preamble estimate on the carriers the preamble occupies (the
    // same normalization the pilot search uses: an amplitude taper across a
    // faded band must not tilt the peak). Its IFFT is the matched-filter
    // output |Σ_k H_k·e^{+j2πkτ/N}| at every integer τ modulo N at once, so
    // the whole-band search costs one FFT instead of (carriers × span).
    //
    // One inverse FFT per run group (windowSearchGroups), the squared outputs
    // added (non-coherent across groups): a coherent sum over bands separated
    // by a notch has grating lobes every N / (center spacing) samples that a
    // fractional delay can tip toward the wrong integer (see
    // estimateWindowOffset). Runs next to each other in frequency are one
    // group and are summed coherently; a single group is the coherent search.
    const int Ni = static_cast<int>(N);
    std::vector<float> metric(N, 0.f);
    size_t n_used = 0;
    const size_t ngroups = run_group_.empty() ? 0 : run_group_.back() + 1;
    for (size_t gr = 0; gr < ngroups; ++gr) {
        ComplexBuf comb(N, ComplexSample(0.f, 0.f));
        size_t n_run = 0;
        for (size_t r = 0; r < alloc_.runs.size(); ++r) {
            if (run_group_[r] != gr) continue;
            const CarrierRun& run = alloc_.runs[r];
            for (size_t j = 0; j < run.count; ++j) {
                const size_t i = run.first_bin + j;
                if (i >= N) break;
                if (std::abs(preamble_freq_ref_[i]) <= 1e-6f) continue;
                const float a = std::abs(ch_est_[i]);
                if (a < 1e-12f) continue;
                comb[i] = ch_est_[i] / a;
                ++n_run;
            }
        }
        if (n_run == 0) continue;
        ComplexBuf cir;
        fft_->inverse(comb, cir);
        if (cir.size() != N) return estimateWindowOffset(lo, hi);
        for (size_t t = 0; t < N; ++t) metric[t] += std::norm(cir[t]);
        n_used += n_run;
    }
    if (n_used < 2) return estimateWindowOffset(lo, hi);

    float best = -1.f;
    int best_tau = lo;
    for (int tau = lo; tau < hi; ++tau) {
        const int idx = ((tau % Ni) + Ni) % Ni;
        const float m = metric[static_cast<size_t>(idx)];
        if (m > best) { best = m; best_tau = tau; }
    }
    return refineWindowOffset(best_tau);
}

float OFDMDemodulator::refineWindowOffset(int best_tau) const {
    const size_t np = pf_bin_.size();
    const size_t N  = p_.fft_size;
    if (np < 2 || N == 0 || pilot_ls_prev_.size() < alloc_.pilotCount())
        return static_cast<float>(best_tau);
    const double TWO_PI = 2.0 * M_PI;

    // ---- Fine: per-group phase regression on the derotated pilots ------
    // After removing the coarse delay the residual ramp is under half a
    // sample, so unwrapping is unambiguous and a least-squares slope gives the
    // fraction exactly. Run groups (windowSearchGroups) are regressed with
    // per-group centering, so a phase step between bands that are far apart
    // cancels instead of biasing the slope. Runs that are adjacent in
    // frequency share one regression: centering them separately left only the
    // spread inside each half and doubled the jitter (default FFT 256
    // allocation, flat channel, 10 dB per carrier: 0.038 samples rms with a
    // regression per run, 0.017 with one per group; 20 dB: 0.012 and 0.005).
    std::vector<float>& phi = wk_phi_;
    phi.resize(np);
    const double c0 = TWO_PI * static_cast<double>(best_tau) /
                      static_cast<double>(N);
    for (size_t k = 0; k < np; ++k) {
        const ComplexSample hp = pilot_ls_prev_[pf_pos_[k]];
        const double a = c0 * static_cast<double>(pf_freq_[k]);
        const ComplexSample r = hp * ComplexSample(static_cast<float>(std::cos(a)),
                                                   static_cast<float>(std::sin(a)));
        phi[k] = std::arg(r);
    }
    const float slope = pilotPhaseSlope(pf_freq_, phi, pf_group_end_);
    float dtau = -slope * static_cast<float>(N) / static_cast<float>(TWO_PI);
    if (dtau >  1.f) dtau =  1.f;
    if (dtau < -1.f) dtau = -1.f;

    return static_cast<float>(best_tau) + dtau;
}

void OFDMDemodulator::estimateChannelFromPilots(const ComplexBuf& freq) {
    updatePilotLS(freq);
    // With the pilots' tracker the delay is the one of the last frames, not of
    // this symbol, which may be silence.
    if (pr_on_ && pr_drift_have_) window_delay_ += static_cast<float>(pr_drift_ + pr_known_step_);
    else window_delay_ = trackWindowDelay();
    interpolateChannel(window_delay_);
}

void OFDMDemodulator::interpolateChannel(float delay_samples) {
    interpolateRuns(pilot_ls_prev_, delay_samples, cubic_interp_, ch_est_);
    for (const CarrierRun& run : alloc_.runs)
        for (size_t j = 0; j < run.count; ++j) {
            const size_t bin = run.first_bin + j;
            ch_mag_[bin] = std::abs(ch_est_[bin]);
        }
}

void OFDMDemodulator::interpolateRuns(const ComplexBuf& pilots,
                                      float delay_samples, bool cubic,
                                      ComplexBuf& out) const {
    const size_t N = p_.fft_size;
    if (N == 0 || alloc_.runs.empty() || out.size() < N) return;
    const double TWO_PI = 2.0 * M_PI;

    // Per-carrier phasor for the common delay: e^{+j2 pi f tau/N} takes a
    // pilot estimate to the residual, e^{-j2 pi f tau/N} puts the ramp back.
    // Evaluated per carrier rather than accumulated, so a wide allocation
    // cannot drift in magnitude or phase across thousands of multiplies.
    const double a1 = TWO_PI * static_cast<double>(delay_samples) /
                      static_cast<double>(N);

    size_t k = 0;                       // running pilot index, frequency order
    for (size_t r = 0; r < alloc_.runs.size(); ++r) {
        const CarrierRun& run = alloc_.runs[r];
        const size_t k_end = (r < pf_run_end_.size()) ? pf_run_end_[r] : k;
        const size_t m = (k_end > k) ? (k_end - k) : 0;
        if (run.count == 0) { k = k_end; continue; }

        // Residual at this run's pilots (phase ramp divided out).
        std::vector<ComplexSample> res(m);
        std::vector<size_t>        off(m);
        for (size_t j = 0; j < m; ++j) {
            const size_t idx = k + j;
            const double a = a1 * static_cast<double>(pf_freq_[idx]);
            res[j] = pilots[pf_pos_[idx]] *
                     ComplexSample(static_cast<float>(std::cos(a)),
                                   static_cast<float>(std::sin(a)));
            off[j] = pf_bin_[idx] - run.first_bin;
        }

        // Walk the run in ascending frequency, interpolating the residual
        // between bracketing pilots and re-applying the ramp. Pilots sit on
        // the run's first and last carrier, so every carrier is bracketed —
        // no extrapolation past a band edge, and no interpolation across the
        // DC null or the guards into the other run.
        //
        // Two interpolators. LINEAR: the chord between the bracketing pair.
        // CUBIC: 4-point Lagrange on the pilots' actual offsets — the
        // bracketing pair and one either side, the window shifted inward at
        // the run ends (quadratic when the run has three pilots). What is left
        // after the common delay is divided out is the channel's own delay
        // spread, a component rotating by theta = 2*pi*tau*spacing/N per
        // pilot gap for an echo tau samples from the main path; a chord
        // misses a unit phasor by 1 - cos(theta/2) at mid-gap, the cubic by
        // 1 - (9/8)cos(theta/2) + (1/8)cos(3*theta/2) — at the shipped 8-bin
        // spacing and FFT 256, 0.076 against 0.0085 for a 4-sample echo. The
        // cubic's price is noise: mean squared weight 0.75 against 0.67 over a
        // gap. processPreamble() picks per preamble (see chooseInterpolator).
        size_t seg = 0;                 // residual segment [off[seg], off[seg+1])
        for (size_t j = 0; j < run.count; ++j) {
            ComplexSample rv(1.f, 0.f);
            if (m == 0) {
                rv = ComplexSample(1.f, 0.f);      // no pilots: assume flat
            } else if (m == 1) {
                rv = res[0];
            } else {
                while (seg + 2 < m && j >= off[seg + 1]) ++seg;
                const size_t j0 = off[seg], j1 = off[seg + 1];
                if (j <= j0)        rv = res[seg];
                else if (j >= j1)   rv = res[seg + 1];
                else if (!cubic || m < 3) {
                    const float alpha = static_cast<float>(j - j0) /
                                        static_cast<float>(j1 - j0);
                    rv = res[seg] * (1.f - alpha) + res[seg + 1] * alpha;
                } else {
                    // Node window [lo, lo + n): up to four pilots around the
                    // bracketing pair, kept inside the run.
                    const size_t n = std::min<size_t>(4, m);
                    size_t lo = (seg > 0) ? seg - 1 : 0;
                    if (lo + n > m) lo = m - n;
                    const double x = static_cast<double>(j);
                    std::complex<double> acc(0.0, 0.0);
                    for (size_t a = lo; a < lo + n; ++a) {
                        double w = 1.0;
                        const double xa = static_cast<double>(off[a]);
                        for (size_t b = lo; b < lo + n; ++b) {
                            if (b == a) continue;
                            const double xb = static_cast<double>(off[b]);
                            w *= (x - xb) / (xa - xb);
                        }
                        acc += w * std::complex<double>(res[a]);
                    }
                    rv = ComplexSample(static_cast<float>(acc.real()),
                                       static_cast<float>(acc.imag()));
                }
            }
            const size_t bin = run.first_bin + j;
            const double ang = -a1 * (static_cast<double>(run.first_freq) +
                                      static_cast<double>(j));
            const ComplexSample ramp(static_cast<float>(std::cos(ang)),
                                     static_cast<float>(std::sin(ang)));
            out[bin] = rv * ramp;
        }
        k = k_end;
    }
}

bool OFDMDemodulator::chooseInterpolator(float delay_samples) const {
    // The preamble estimate ch_est_ is measured on EVERY active carrier. Feed
    // both interpolators only its pilot-bin values and score how well each
    // reconstructs it at the other carriers: the score contains exactly the
    // two things that decide between them — the interpolation error on this
    // channel's delay spread, and the pilot noise each carries through (the
    // reference's own noise is common to both). A flat channel in noise
    // keeps the chord (the cubic only adds noise there: measured 0.5-0.8 dB
    // of payload EVM at 12 dB per-sample SNR); an echo keeps the cubic.
    const size_t N = p_.fft_size;
    if (N == 0 || alloc_.pilotCount() == 0) return false;
    ComplexBuf pil(alloc_.pilotCount());
    for (size_t i = 0; i < alloc_.pilotCount(); ++i)
        pil[i] = ch_est_[alloc_.pilot_indices[i]];
    ComplexBuf lin(N, ComplexSample(0.f, 0.f)), cub(N, ComplexSample(0.f, 0.f));
    interpolateRuns(pil, delay_samples, false, lin);
    interpolateRuns(pil, delay_samples, true,  cub);
    double e_lin = 0.0, e_cub = 0.0;
    for (size_t bin : alloc_.data_indices) {
        if (bin >= N) continue;
        e_lin += static_cast<double>(std::norm(lin[bin] - ch_est_[bin]));
        e_cub += static_cast<double>(std::norm(cub[bin] - ch_est_[bin]));
    }
    return e_cub < e_lin;
}

// ---------------------------------------------------------------------------
// Pooled per-frame channel estimate
// ---------------------------------------------------------------------------

bool OFDMDemodulator::pooledFrameWanted(float thr) {
    if (thr <= kPooledEstimateOffDb + 1.0f || pre_k_ == 0 || pool_blocked_) { pool_on_ = false; return false; }
    pool_on_ = pool_on_ ? snr_db_ < thr + kPooledEstimateHysteresisDb
                        : snr_db_ < thr;
    return pool_on_;
}

void OFDMDemodulator::beginFrameCapture(size_t symbols, double since_preamble) {
    cap_since_ = since_preamble >= 0.0
        ? since_preamble : static_cast<double>(pre_age_) + 0.5 * static_cast<double>(pre_k_);
    cap_y_.clear(); cap_hp_.clear(); cap_trk_.clear(); cap_sign_.clear();
    cap_disc_.clear(); cap_disc_nv_.clear();
    // Reserved for the whole frame here; clear() keeps the capacity, so the
    // frames after the first allocate nothing per symbol.
    cap_y_.reserve(symbols * p_.fft_size); cap_hp_.reserve(symbols * alloc_.pilotCount());
    cap_trk_.reserve(symbols);
    cap_sign_.reserve(symbols); cap_disc_.reserve(symbols); cap_disc_nv_.reserve(symbols);
    capturing_ = true;
}

void OFDMDemodulator::endFrameCapture() {
    capturing_ = false;
    cap_y_.clear(); cap_hp_.clear(); cap_trk_.clear(); cap_sign_.clear();
    cap_disc_.clear(); cap_disc_nv_.clear();
}

bool OFDMDemodulator::poolFrame(ComplexBuf& cells, std::vector<float>& cell_nv,
                                PooledFrameInfo* info) {
    using cd = std::complex<double>;
    const size_t S    = cap_trk_.size();
    const size_t N    = p_.fft_size;
    const size_t npil = alloc_.pilotCount();
    const size_t Nd   = alloc_.dataCount();
    if (info) *info = PooledFrameInfo();
    // A frame that is not pooled, for any reason, leaves no gain for previews:
    // one from an earlier frame may no longer be the channel, and a preview over
    // it can hold every symbol of the frames that follow.
    pool_h_.clear();
    if (S == 0 || npil == 0 || Nd == 0 || pre_k_ == 0 || pre_h_.size() != N ||
        cap_y_.size() != S * N || cap_hp_.size() != S * npil ||
        cap_sign_.size() != S * npil || cap_disc_.size() != S || cap_disc_nv_.size() != S) return false;
    // A marked symbol (markDiscontinuity) gives the pooled estimate nothing: its
    // pilots are left out of every sum below, its phase is read off its
    // neighbors, and its cells carry the noise it measured.
    auto marked = [&](size_t s) { return cap_disc_[s] != 0; };
    // A frame with no symbol left to fit, some of them held, has nothing to
    // say about whether the channel moves: no estimate, and pooling is not
    // blocked for the frames after it.
    if (std::none_of(cap_disc_.begin(), cap_disc_.end(), [](char d) { return d == 0; }) &&
        std::any_of(cap_disc_.begin(), cap_disc_.end(), [](char d) { return d == 2; }))
        return false;

    const double step = 2.0 * M_PI / static_cast<double>(N);
    auto sfreq = [&](size_t bin) {
        return bin < N / 2 ? static_cast<long>(bin) : static_cast<long>(bin) - static_cast<long>(N);
    };

    // Active bins in ascending frequency.
    std::vector<size_t>& act = pw_act_;
    act.assign(alloc_.data_indices.begin(), alloc_.data_indices.end());
    act.insert(act.end(), alloc_.pilot_indices.begin(), alloc_.pilot_indices.end());
    std::sort(act.begin(), act.end(), [&](size_t a, size_t b) { return sfreq(a) < sfreq(b); });
    const size_t na = act.size();

    // The preamble's estimate in this frame's timing: window moves since the
    // preamble multiply it by e^{+j 2 pi f n / N}, as for the pilot memory.
    std::vector<cd>& hpre = pw_hpre_;
    hpre.assign(N, cd(0.0, 0.0));
    for (size_t bin : act)
        hpre[bin] = cd(pre_h_[bin]) * std::polar(1.0, step * static_cast<double>(sfreq(bin)) *
                                                          static_cast<double>(pre_shift_));

    // Pilot observations Y conj(X) of every captured symbol, and |X|^2. X is
    // the pilot as sent in that symbol, the allocation's value times its
    // polarity there, so the polarity is turned back out of every observation
    // and the pooled sums see one reference for the whole frame.
    std::vector<cd>& yx = pw_yx_;
    yx.resize(S * npil);
    std::vector<double>& xx = pw_xx_;
    xx.resize(npil);
    for (size_t p = 0; p < npil; ++p) xx[p] = static_cast<double>(std::norm(alloc_.pilot_values[p]));
    for (size_t s = 0; s < S; ++s) {
        for (size_t p = 0; p < npil; ++p)
            yx[s * npil + p] = cd(cap_y_[s * N + alloc_.pilot_indices[p]]) *
                               std::conj(cd(alloc_.pilot_values[p])) *
                               static_cast<double>(cap_sign_[s * npil + p]);
    }

    // Each symbol's rotation against the preamble: what the per-symbol
    // estimate absorbed plus what the phase tracker removed afterward.
    std::vector<double>& psi = pw_psi_;
    psi.assign(S, 0.0);
    for (size_t s = 0; s < S; ++s) {
        cd acc(0.0, 0.0);
        for (size_t p = 0; p < npil; ++p)
            acc += cd(cap_hp_[s * npil + p]) * std::conj(hpre[alloc_.pilot_indices[p]]);
        psi[s] = (std::abs(acc) > 0.0 ? std::arg(acc) : 0.0) + static_cast<double>(cap_trk_[s]);
    }

    std::vector<cd>& tN = pw_tn_;
    std::vector<cd>& hp = pw_hp_;
    std::vector<double>& tD = pw_td_;
    tN.resize(N); hp.resize(N); tD.resize(N);
    double tau = 0.0;
    const long win = static_cast<long>(std::max<size_t>(p_.pilot_spacing, 1));

    // Delay of a numerator/denominator pair over the active bins: the delay
    // that maximizes the coherent sum |sum_f num_f e^{j 2 pi f t / N}|^2,
    // searched +-`half` samples around `center`. The sum at the integer delays
    // is one inverse transform of the numerators; the three quarter-sample
    // offsets are the same transform of the numerators turned by
    // e^{j 2 pi f q / (4 N)}, so four transforms of the demodulator's own size
    // give the grid at a quarter sample, wider than the main lobe of the sum
    // (about N / active bins samples). Newton steps on the sum's own
    // derivatives then place the peak, a few passes over the active bins.
    auto mlDelay = [&](const std::vector<cd>& num, const std::vector<double>& den, double center,
                       double half) {
        pw_fin_.resize(N); pw_fout_.resize(N);
        const double lo = center - half, hi = center + half;
        double best = -1.0, bt = center;
        for (int q = 0; q < 4; ++q) {
            std::fill(pw_fin_.begin(), pw_fin_.end(), ComplexSample(0.f, 0.f));
            const double off = 0.25 * q;
            for (size_t bin : act) {
                if (!(den[bin] > 0.0)) continue;
                const cd v = num[bin] * std::polar(1.0, step * static_cast<double>(sfreq(bin)) * off);
                pw_fin_[bin] = ComplexSample(static_cast<float>(v.real()), static_cast<float>(v.imag()));
            }
            fft_->inverse(pw_fin_, pw_fout_);
            const long n0 = static_cast<long>(std::ceil(lo - off)), n1 = static_cast<long>(std::floor(hi - off));
            const long Ni = static_cast<long>(N);
            for (long n = n0; n <= n1; ++n) {
                const double m = static_cast<double>(std::norm(pw_fout_[static_cast<size_t>(((n % Ni) + Ni) % Ni)]));
                if (m > best) { best = m; bt = static_cast<double>(n) + off; }
            }
        }
        // Newton on d/dt |S(t)|^2 from the grid's best point, kept within the
        // grid cell it came from; a step that does not climb is not taken.
        auto sums = [&](double t, cd& s0, cd& s1, cd& s2) {
            s0 = s1 = s2 = cd(0.0, 0.0);
            for (size_t bin : act) {
                if (!(den[bin] > 0.0)) continue;
                const double f = static_cast<double>(sfreq(bin));
                const cd v = num[bin] * std::polar(1.0, step * f * t);
                s0 += v; s1 += v * f; s2 += v * (f * f);
            }
        };
        const double t0 = bt;
        double t = t0;
        for (int it = 0; it < 8; ++it) {
            cd s0, s1, s2;
            sums(t, s0, s1, s2);
            const cd d1 = cd(0.0, step) * s1;
            const cd d2 = -step * step * s2;
            const double g = 2.0 * std::real(std::conj(s0) * d1);
            const double h = 2.0 * (std::norm(d1) + std::real(std::conj(s0) * d2));
            if (!(h < 0.0)) break;
            double dt = -g / h;
            if (!(std::abs(dt) <= 0.25)) dt = dt < 0.0 ? -0.25 : 0.25;
            t = std::clamp(t + dt, t0 - 0.25, t0 + 0.25);
            if (std::abs(dt) < 1e-4) break;
        }
        cd a0, a1, a2, b0, b1, b2;
        sums(t0, a0, a1, a2);
        sums(t, b0, b1, b2);
        return std::norm(b0) >= std::norm(a0) ? t : t0;
    };
    // Standard deviation (samples) of the delay mlDelay() finds from
    // observations of weight `den` per bin: the Cramer-Rao bound of a linear
    // phase across the active bins, each bin's phase variance being
    // noise / (2 |gain|^2 weight). The gain is the pooled estimate's (smooth
    // over the bins) and the noise the preamble's mean over the active bins,
    // so the bound does not swing with one preamble's noisy per-bin readings.
    // A narrow band (few bins, a small spread of frequencies) or a low SNR
    // makes it large; the checks below allow for it.
    const double noise_mean = noise_bin_mean_ > 0.f ? static_cast<double>(noise_bin_mean_)
                                                    : static_cast<double>(noise_var_);
    auto delaySigma = [&](const std::vector<double>& den) {
        double sw = 0.0, sf = 0.0, sff = 0.0;
        for (size_t bin : act) {
            if (den[bin] <= 0.0) continue;
            const double w = 2.0 * std::norm(hp[bin]) * den[bin] / std::max(noise_mean, 1e-12);
            const double f = static_cast<double>(sfreq(bin));
            sw += w; sf += w * f; sff += w * f * f;
        }
        if (!(sw > 0.0)) return std::numeric_limits<double>::infinity();
        const double mean = sf / sw;
        const double info = (sff - sw * mean * mean) * step * step;
        return info > 0.0 ? 1.0 / std::sqrt(info) : std::numeric_limits<double>::infinity();
    };
    // The preamble's own delay, found over the whole range of plausible window
    // offsets (a quarter of the FFT either way) on a grid finer than the
    // main lobe of the coherent sum, which is about N / (active bins) wide.
    // The preamble is the best single observation of the delay, and the
    // searches over the frame are centered on it; it also tells a preamble
    // that no longer matches the frame's timing (a timing step the window has
    // not followed yet).
    std::vector<cd>& pre_num = pw_pre_num_;
    std::vector<double>& pre_den = pw_pre_den_;
    pre_num.assign(N, cd(0.0, 0.0));
    pre_den.assign(N, 0.0);
    {
        const double K0 = static_cast<double>(pre_k_);
        for (size_t bin : act) { pre_num[bin] = K0 * hpre[bin]; pre_den[bin] = K0; }
    }
    const double tau_pre = mlDelay(pre_num, pre_den, 0.0, static_cast<double>(N) / 4.0);
    // Pilots `win` carriers apart read a delay and the same delay N / win samples
    // on alike. An estimate made while another station stood over this one can
    // have such a delay: the pilots then agree with it, every cell between them
    // is wrong, and each frame would hand it on to the next. The tracker knows
    // where the paths are, so an estimate far from all of them is not begun with.
    if (pr_on_ && pr_drift_have_) {
        double off = std::fabs(tau_pre - static_cast<double>(window_delay_));
        for (const DelayPath& q : prof_.paths)
            off = std::min(off, std::fabs(tau_pre - static_cast<double>(window_delay_) - q.delay));
        if (off > kPooledDelayImageShare * static_cast<double>(N) / static_cast<double>(win)) {
            if (info) info->refused = 8u;
            return false;
        }
    }

    const bool weighed = cn_on_ && cn_wp_.size() == npil;
    const auto pw = [&](size_t p) { return weighed ? static_cast<double>(cn_wp_[p]) : 1.0; };
    // The gain by the paths the pilots showed (refreshFromPilots): their
    // delays over the reference path are known, so what is left to find is one
    // delay for all of them and a gain for each. A line over the neighboring
    // bins cannot follow the ripple of an echo late in the prefix, whose period
    // is shorter than the span the line is fitted over.
    const bool by_paths = cn_on_ && prof_.paths.size() > 1;
    const auto fitPaths = [&]() {
        const size_t L = prof_.paths.size();
        std::vector<cd> A(L * na), M(L * (L + 1)), g(L);
        double all = 0.0, top = 0.0;
        for (const DelayPath& q : prof_.paths) { all += q.power; top = std::max(top, q.power); }
        const double sig = std::max(pr_signal_, 1e-12);
        // What the paths explain with the reference path at `d`, and their gains.
        const auto fit = [&](double d) {
            for (size_t l = 0; l < L; ++l)
                for (size_t k = 0; k < na; ++k)
                    A[l * na + k] = std::polar(1.0, step * static_cast<double>(sfreq(act[k])) * (d + prof_.paths[l].delay));
            for (size_t i = 0; i < L; ++i) {
                cd b(0.0, 0.0);
                for (size_t k = 0; k < na; ++k) b += tN[act[k]] * A[i * na + k];
                M[i * (L + 1) + L] = b;
                for (size_t j = 0; j < L; ++j) {
                    cd m(0.0, 0.0);
                    for (size_t k = 0; k < na; ++k) if (tD[act[k]] > 0.0) m += tD[act[k]] * A[i * na + k] * std::conj(A[j * na + k]);
                    M[i * (L + 1) + j] = m;
                }
                M[i * (L + 1) + i] += noise_mean / (sig * std::max(prof_.paths[i].power / all, 1e-4));
            }
            std::vector<cd> b(L);
            for (size_t i = 0; i < L; ++i) b[i] = M[i * (L + 1) + L];
            for (size_t i = 0; i < L; ++i) {   // positive definite: no pivoting
                const cd p = M[i * (L + 1) + i];
                for (size_t j = i; j <= L; ++j) M[i * (L + 1) + j] /= p;
                for (size_t m = 0; m < L; ++m) {
                    if (m == i) continue;
                    const cd q = M[m * (L + 1) + i];
                    for (size_t j = i; j <= L; ++j) M[m * (L + 1) + j] -= q * M[i * (L + 1) + j];
                }
            }
            double e = 0.0;
            for (size_t i = 0; i < L; ++i) { g[i] = M[i * (L + 1) + L]; e += std::real(std::conj(b[i]) * g[i]); }
            return e;
        };
        // The delay the coherent sum found is that of one of the strong paths.
        double at = tau, most = -1.0;
        for (const DelayPath& q : prof_.paths) {
            if (q.power < 0.25 * top) continue;
            const double e = fit(tau - q.delay);
            if (e > most) { most = e; at = tau - q.delay; }
        }
        double st = 0.25 * static_cast<double>(N) /
                    static_cast<double>(sfreq(act[na - 1]) - sfreq(act[0]) + 1);
        for (int it = 0; it < 6; ++it) {
            const double a = fit(at - st), b = fit(at + st), den = a - 2.0 * most + b;
            const double mv = std::clamp(den < 0.0 ? 0.5 * st * (a - b) / den : (b > a ? st : -st), -st, st);
            const double e = fit(at + mv);
            if (e >= most) { most = e; at += mv; }
            if (std::abs(mv) < 0.5 * st) st *= 0.25;
        }
        fit(at);
        for (size_t k = 0; k < na; ++k) {
            cd h(0.0, 0.0);
            for (size_t l = 0; l < L; ++l) h += g[l] * std::conj(A[l * na + k]);
            hp[act[k]] = h;
        }
    };
    auto build = [&](bool with_frame = true) {
        std::fill(tN.begin(), tN.end(), cd(0.0, 0.0));
        std::fill(tD.begin(), tD.end(), 0.0);
        const double K = static_cast<double>(pre_k_);
        for (size_t bin : act) { tN[bin] = K * hpre[bin]; tD[bin] = K; }
        for (size_t s = 0; s < S; ++s) {
            if (!with_frame || marked(s)) continue;
            const cd rot = std::polar(1.0, -psi[s]);
            for (size_t p = 0; p < npil; ++p) {
                const size_t bin = alloc_.pilot_indices[p];
                tN[bin] += yx[s * npil + p] * rot * pw(p);
                tD[bin] += xx[p] * pw(p);
            }
        }
        tau = mlDelay(tN, tD, tau_pre, 8.0);
        // Gain: a weighted line in frequency through the delay-turned
        // observations within +-win bins (a constant is too stiff for the
        // ripple of an echo once the noise no longer hides it). Prefix sums of
        // D, D f, D f^2, N, N f.
        std::vector<cd>& pn = pw_pn_;
        std::vector<cd>& pnf = pw_pnf_;
        std::vector<double>& pd = pw_pd_;
        std::vector<double>& pdf = pw_pdf_;
        std::vector<double>& pdff = pw_pdff_;
        pn.assign(na + 1, cd(0.0, 0.0)); pnf.assign(na + 1, cd(0.0, 0.0));
        pd.assign(na + 1, 0.0); pdf.assign(na + 1, 0.0); pdff.assign(na + 1, 0.0);
        for (size_t k = 0; k < na; ++k) {
            const size_t bin = act[k];
            const double f = static_cast<double>(sfreq(bin));
            const cd v = tN[bin] * std::polar(1.0, step * f * tau);
            pn[k + 1]  = pn[k] + v;
            pnf[k + 1] = pnf[k] + v * f;
            pd[k + 1]  = pd[k] + tD[bin];
            pdf[k + 1] = pdf[k] + tD[bin] * f;
            pdff[k + 1] = pdff[k] + tD[bin] * f * f;
        }
        size_t lo = 0, hi = 0;
        for (size_t k = 0; k < na; ++k) {
            const double f = static_cast<double>(sfreq(act[k]));
            while (sfreq(act[lo]) < sfreq(act[k]) - win) ++lo;
            if (hi < k) hi = k;
            while (hi + 1 < na && sfreq(act[hi + 1]) <= sfreq(act[k]) + win) ++hi;
            const double s0 = pd[hi + 1] - pd[lo];
            const double s1 = (pdf[hi + 1] - pdf[lo]) - f * s0;
            const double s2 = (pdff[hi + 1] - pdff[lo]) - 2.0 * f * (pdf[hi + 1] - pdf[lo]) + f * f * s0;
            const cd m0 = pn[hi + 1] - pn[lo];
            const cd m1 = (pnf[hi + 1] - pnf[lo]) - f * m0;
            const double det = s0 * s2 - s1 * s1;
            cd a(1.0, 0.0);
            if (s0 > 0.0) a = det > 1e-6 * s0 * s0 ? (s2 * m0 - s1 * m1) / det : m0 / s0;
            hp[act[k]] = a * std::polar(1.0, -step * f * tau);
        }
        if (by_paths) fitPaths();
    };
    auto refinePhases = [&]() {
        for (size_t s = 0; s < S; ++s) {
            if (marked(s)) continue;
            cd acc(0.0, 0.0);
            for (size_t p = 0; p < npil; ++p)
                acc += std::conj(hp[alloc_.pilot_indices[p]]) * yx[s * npil + p] * pw(p);
            if (std::abs(acc) > 0.0) psi[s] = std::arg(acc);
        }
        // The rotation moves slowly (a residual carrier offset), the raw
        // reading carries the pilots' noise: unwrap along the frame and fit a
        // line over the neighboring symbols.
        constexpr long W = 3;
        if (S > 2) {
            std::vector<double>& u = pw_u_;
            std::vector<double>& out = pw_out_;
            u.resize(S); out.resize(S);
            u[0] = psi[0];
            for (size_t s = 1; s < S; ++s) {
                double d = psi[s] - psi[s - 1];
                d -= 2.0 * M_PI * std::round(d / (2.0 * M_PI));
                u[s] = u[s - 1] + d;
            }
            for (long s = 0; s < static_cast<long>(S); ++s) {
                const long a = std::max(0L, s - W), b = std::min(static_cast<long>(S) - 1, s + W);
                double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
                for (long k = a; k <= b; ++k) {
                    if (marked(static_cast<size_t>(k))) continue;
                    const double x = static_cast<double>(k - s);
                    n += 1; sx += x; sy += u[static_cast<size_t>(k)];
                    sxx += x * x; sxy += x * u[static_cast<size_t>(k)];
                }
                const double den = n * sxx - sx * sx;
                out[static_cast<size_t>(s)] = den > 0.0 ? (sy * sxx - sx * sxy) / den
                                                        : (n > 0 ? sy / n : u[static_cast<size_t>(s)]);
            }
            psi.swap(out);
        }
    };
    // The drift of the delay since the preamble, `drift` samples a symbol: the
    // one that brings every symbol's pilots into line with the preamble's own
    // gain, smoothed over the bins. Each symbol's phase is free, so the figure
    // of merit is the sum over the symbols of |sum_p conj(h) y e^{j 2 pi f d t / N}|^2,
    // t being the symbols from the middle of the preamble's long symbols to
    // the middle of this one. It is read on a grid of a quarter sample at the
    // frame's last symbol and placed by Newton steps. The delay the pilots can
    // tell apart is N / spacing samples, so the search stops at half of that,
    // on either side of the drift the frame before had from the same preamble:
    // a delay that has grown past the half is then still read on the right side.
    double drift = 0.0, sig_drift = 0.0;
    auto since = [&](size_t s) { return cap_since_ + static_cast<double>(s) + 0.5; };
    {
        build(false);
        const double t_end = since(S - 1);
        const double reach = std::min(kPooledDriftMaxPpm * 1e-6 * static_cast<double>(p_.symbolLength()) * t_end,
                                      0.5 * static_cast<double>(N) / static_cast<double>(win));
        const long   steps = static_cast<long>(std::ceil(reach / 0.25));
        const double dd    = steps > 0 ? reach / (static_cast<double>(steps) * t_end) : 0.0;
        std::vector<cd>& v = pw_dv_;   // conj(h) y of every pilot, turned to the drift in hand
        std::vector<cd>& r = pw_dr_;   // its turn for one grid step
        v.resize(S * npil);
        r.resize(S * npil);
        double st1 = 0.0, st2 = 0.0;
        for (size_t s = 0; s < S; ++s) {
            if (marked(s)) continue;
            st1 += since(s);
            st2 += since(s) * since(s);
            for (size_t p = 0; p < npil; ++p) {
                const size_t bin = alloc_.pilot_indices[p];
                const double w = step * static_cast<double>(sfreq(bin)) * since(s);
                r[s * npil + p] = std::polar(1.0, w * dd);
                v[s * npil + p] = pw(p) * std::conj(hp[bin]) * yx[s * npil + p] *
                                  std::polar(1.0, w * (pool_drift_ - dd * static_cast<double>(steps)));
            }
        }
        double best = -1.0;
        for (long g = -steps; g <= steps; ++g) {
            double m = 0.0;
            for (size_t s = 0; s < S; ++s) {
                if (marked(s)) continue;
                cd acc(0.0, 0.0);
                for (size_t p = 0; p < npil; ++p) {
                    acc += v[s * npil + p];
                    v[s * npil + p] *= r[s * npil + p];
                }
                m += std::norm(acc);
            }
            if (m > best) { best = m; drift = pool_drift_ + static_cast<double>(g) * dd; }
        }
        const double d0 = drift;
        for (int it = 0; it < 6 && dd > 0.0; ++it) {
            double g = 0.0, h = 0.0;
            for (size_t s = 0; s < S; ++s) {
                if (marked(s)) continue;
                cd c0(0.0, 0.0), c1(0.0, 0.0), c2(0.0, 0.0);
                for (size_t p = 0; p < npil; ++p) {
                    const size_t bin = alloc_.pilot_indices[p];
                    const double a = step * static_cast<double>(sfreq(bin)) * since(s);
                    const cd u = pw(p) * std::conj(hp[bin]) * yx[s * npil + p] * std::polar(1.0, a * drift);
                    c0 += u; c1 += u * a; c2 += u * (a * a);
                }
                const cd d1 = cd(0.0, 1.0) * c1;
                g += 2.0 * std::real(std::conj(c0) * d1);
                h += 2.0 * (std::norm(d1) - std::real(std::conj(c0) * c2));
            }
            if (!(h < 0.0)) break;
            const double move = std::clamp(-g / h, -dd, dd);
            drift = std::clamp(drift + move, d0 - dd, d0 + dd);
            if (std::abs(move) * t_end < 1e-4) break;
        }
        // Its standard deviation: the bound of a delay read from one symbol's
        // pilots, over the symbols' times, and the preamble's own delay noise,
        // which every symbol is measured against.
        std::vector<double>& one = tD;
        std::fill(one.begin(), one.end(), 0.0);
        for (size_t p = 0; p < npil; ++p) one[alloc_.pilot_indices[p]] = xx[p] * pw(p);
        const double ss = delaySigma(one), sp = delaySigma(pre_den);
        sig_drift = st2 > 0.0 ? std::sqrt(ss * ss / st2 + sp * sp * st1 * st1 / (st2 * st2))
                              : std::numeric_limits<double>::infinity();
        if (!(std::abs(drift) > kPooledDriftSigmas * sig_drift)) drift = 0.0;
        pool_drift_ = drift;
        if (drift != 0.0) {
            for (size_t s = 0; s < S; ++s) {
                cd acc(0.0, 0.0);
                for (size_t p = 0; p < npil; ++p) {
                    const size_t bin = alloc_.pilot_indices[p];
                    cd& y = yx[s * npil + p];
                    y *= std::polar(1.0, step * static_cast<double>(sfreq(bin)) * drift * since(s));
                    acc += std::conj(hp[bin]) * y * pw(p);
                }
                if (std::abs(acc) > 0.0) psi[s] = std::arg(acc);
            }
        }
    }

    // Estimate, re-measure each symbol's phase against it, twice, then the
    // estimate the frame is equalized with.
    build(); refinePhases();
    build(); refinePhases();
    build();
    const double sig_full = delaySigma(tD);
    const double sig_pre  = delaySigma(pre_den);

    // Fit: pilot residual power against the noise the preamble measured.
    double e = 0.0, ref = 0.0;
    for (size_t s = 0; s < S; ++s) {
        if (marked(s)) continue;
        const cd rot = std::polar(1.0, -psi[s]);
        for (size_t p = 0; p < npil; ++p) {
            const size_t bin = alloc_.pilot_indices[p];
            const cd r = yx[s * npil + p] * rot - hp[bin] * xx[p];
            e += std::norm(r) / std::max(xx[p], 1e-12) * pw(p);
            ref += noise_mean;
        }
    }
    const double misfit = ref > 0.0 ? e / ref : std::numeric_limits<double>::infinity();

    // Delay of each half of the frame on its own (with the preamble): a
    // timing step inside the frame moves the two apart.
    double half_gap = 0.0, sig_gap = 0.0;
    if (S >= 4) {
        double th[2] = {0.0, 0.0}, sh[2] = {0.0, 0.0};
        for (int h = 0; h < 2; ++h) {
            std::fill(tN.begin(), tN.end(), cd(0.0, 0.0));
            std::fill(tD.begin(), tD.end(), 0.0);
            const double K = static_cast<double>(pre_k_);
            for (size_t bin : act) { tN[bin] = K * hpre[bin]; tD[bin] = K; }
            for (size_t s = (h == 0 ? 0 : S / 2); s < (h == 0 ? S / 2 : S); ++s) {
                if (marked(s)) continue;
                const cd rot = std::polar(1.0, -psi[s]);
                for (size_t p = 0; p < npil; ++p) {
                    const size_t bin = alloc_.pilot_indices[p];
                    tN[bin] += yx[s * npil + p] * rot * pw(p);
                    tD[bin] += xx[p] * pw(p);
                }
            }
            th[h] = mlDelay(tN, tD, tau_pre, 8.0);
            sh[h] = delaySigma(tD);
        }
        half_gap = std::abs(th[1] - th[0]);
        sig_gap  = std::sqrt(sh[0] * sh[0] + sh[1] * sh[1]);
    }
    // Differences within 4 standard deviations of the delay's own measurement
    // noise are not a timing move.
    const double step_limit = std::max(static_cast<double>(kPooledDelayStepLimit),
                                       4.0 * std::sqrt(sig_pre * sig_pre + sig_full * sig_full));
    const double gap_limit  = std::max(static_cast<double>(kPooledHalfGapLimit), 4.0 * sig_gap);
    if (info) {
        info->half_gap = static_cast<float>(half_gap);
        info->delay_samples = static_cast<float>(tau);
        info->misfit        = static_cast<float>(misfit);
        info->delay_step    = static_cast<float>(tau - tau_pre);
        info->symbols       = S;
        info->step_limit    = static_cast<float>(step_limit);
        info->gap_limit     = static_cast<float>(gap_limit);
        info->drift         = static_cast<float>(drift);
        info->drift_sigma   = static_cast<float>(sig_drift);
    }
    // A frame the model does not explain says the channel or the timing is
    // moving: the frames after it are left to the per-symbol estimate until
    // the next preamble.
    const unsigned refused = (!(misfit <= static_cast<double>(kPooledMisfitLimit)) ? 1u : 0u) |
                             (!(std::abs(tau - tau_pre) <= step_limit) ? 2u : 0u) |
                             (!(half_gap <= gap_limit) ? 4u : 0u);
    if (info) info->refused = refused;
    if (refused) {
        pool_blocked_ = true;
        return false;
    }

    pool_h_.assign(N, ComplexSample(0.f, 0.f));
    // In the timing of the frame's end when the delay drifts.
    for (size_t bin : act)
        pool_h_[bin] = ComplexSample(drift == 0.0 ? hp[bin]
            : hp[bin] * std::polar(1.0, -step * static_cast<double>(sfreq(bin)) * drift * (since(S - 1) + 0.5)));
    frame_pooled_ = true;

    cells.assign(S * Nd, ComplexSample(0.f, 0.f));
    cell_nv.assign(S * Nd, 0.f);
    for (size_t s = 0; s < S; ++s) {
        const cd rot = std::polar(1.0, -psi[s]);
        for (size_t i = 0; i < Nd; ++i) {
            const size_t bin = alloc_.data_indices[i];
            const double h2 = std::max(std::norm(hp[bin]), 1e-12);
            const cd turn = drift == 0.0 ? rot
                : rot * std::polar(1.0, step * static_cast<double>(sfreq(bin)) * drift * since(s));
            const cd y = cd(cap_y_[s * N + bin]) * turn / hp[bin];
            cells[s * Nd + i] = ComplexSample(static_cast<float>(y.real()), static_cast<float>(y.imag()));
            float v = noise_bin_.size() == N ? noise_bin_[bin] : noise_var_;
            if (marked(s)) v = std::max(v, cap_disc_nv_[s]);
            cell_nv[s * Nd + i] = v / static_cast<float>(h2);
        }
    }
    return true;
}

void OFDMDemodulator::reset() {
    pre_k_ = 0; pre_shift_ = 0; pre_age_ = 0; pool_on_ = false; pool_blocked_ = false; pool_drift_ = 0.0;
    sym_index_ = 0; cur_sign_.clear();
    disc_pending_ = false; disc_restart_ = false; restart_now_ = false; jump_seen_ = false; disc_nv_ = 0.f;
    hold_pending_ = false; held_last_ = false; sro_held_ = 0; pool_h_.clear();
    resetEdges();
    frame_pooled_ = false;
    std::fill(ch_est_.begin(), ch_est_.end(), ComplexSample(1.f, 0.f));
    std::fill(ch_mag_.begin(), ch_mag_.end(), 1.f);
    std::fill(pilot_ls_prev_.begin(), pilot_ls_prev_.end(), ComplexSample(1.f, 0.f));
    std::fill(dd_persist_.begin(), dd_persist_.end(), ComplexSample(1.f, 0.f));
    std::fill(dd_conf_.begin(), dd_conf_.end(), 0.f);
    std::fill(noise_bin_.begin(), noise_bin_.end(), 0.f);
    noise_bin_mean_ = 0.f;
    dd_seeded_ = false;
    snr_db_ = 0.f;
    noise_var_ = 0.1f;
    window_delay_   = 0.f;
    window_jump_run_ = 0;
    window_dead_run_ = 0;
    window_old_match_ = 0.f;
    window_peak_mean_ = 0.f;
    window_jump_cand_ = 0.f;
    prof_ = DelayProfile();
    prof_noise_ = 0.0;
    prof_var_   = 0.0;
    prof_center_ = 0.f;
    grp_n_ = 0;
    grp_lost_ = 0;
    window_ref_     = 0.f;
    window_track_   = 0.f;
    timing_accum_   = 0.f;
    timing_pending_ = 0;
    applied_timing_ = 0;
    if (mmse_) mmse_->reset();
    if (phase_tracker_) phase_tracker_->reset();
    if (sro_)           sro_->reset();
    last_int_cfo_ = 0;
    cfo_rad_per_sample_ = 0.f;
    rx_sample_pos_      = 0;
}

// =========================================================================
// OFDMSynchronizer
// =========================================================================

OFDMSynchronizer::OFDMSynchronizer(const OFDMParams& params)
    : p_(params), threshold_(0.25f), accum_timing_(0.f)
{
    // Generate time-domain preambles for correlation. One shared engine, so
    // the FFTW backend plans at most once here.
    fft_  = std::make_unique<FFTEngine>(p_.fft_size);
    comb_ = shortCombTones(p_);
    // Only the long symbol is needed, so no short block is built: an
    // allocation with no carrier at a multiple of 4 (no comb) still works.
    auto preamble = generatePreambleTimeDomain(p_, 0, 1, *fft_);

    // Long preamble: skip the CP, take N samples. (No copy of the short
    // preamble is kept: detectShortPreamble() acquires on its N/4
    // PERIODICITY, a delay-and-correlate needs no reference sequence, and
    // fineSync() then localizes against the long symbol's Zadoff-Chu body.)
    size_t long_start = p_.cpLength();
    if (preamble.size() >= long_start + p_.fft_size) {
        long_preamble_td_.assign(
            preamble.begin() + static_cast<ptrdiff_t>(long_start),
            preamble.begin() + static_cast<ptrdiff_t>(long_start + p_.fft_size));
    }
}

OFDMSynchronizer::~OFDMSynchronizer() = default;

bool OFDMSynchronizer::coarseSync(const ComplexBuf& samples, SyncResult& result) {
    result = SyncResult{};

    const size_t N  = p_.fft_size;
    const size_t cp = p_.cpLength();
    if (cp == 0) return false;
    if (samples.size() < 2 * (N + cp)) return false;

    // Cyclic-prefix autocorrelation: the CP is a copy of the last cp samples
    // of the body, so P(d) peaks when d is a CP start. The metric is periodic
    // in d with the SYMBOL period N + cp, so the scan has to cover that whole
    // period — a scan of only [0, N) left cp of the N + cp possible symbol
    // phases with their true peak never evaluated, degrading them to whatever
    // partial-overlap lag happened to score highest.
    const size_t span = N + cp;
    const size_t max_d = samples.size() - (N + cp);   // last lag with a full window
    const size_t scan  = std::min(span, max_d + 1);

    float best_metric = 0.f;
    size_t best_offset = 0;
    ComplexSample best_corr(0.f, 0.f);

    for (size_t d = 0; d < scan; ++d) {
        ComplexSample P(0.f, 0.f);
        float R = 0.f;
        for (size_t i = 0; i < cp; ++i) {
            P += samples[d + i] * std::conj(samples[d + i + N]);
            R += std::norm(samples[d + i + N]);
        }
        float metric = std::norm(P) / (R * R + 1e-10f);
        if (metric > best_metric) {
            best_metric = metric;
            best_offset = d;
            best_corr = P;
        }
    }

    if (best_metric > threshold_) {
        result.valid = true;
        // Report the symbol BODY start — the first sample the FFT consumes —
        // which is the CP boundary plus cp. That is the convention fineSync()
        // reports and refines, so chaining the two no longer biases the
        // position by a cyclic prefix.
        result.timing_offset = static_cast<int>(best_offset + cp);
        result.timing_metric = best_metric;
        float phase = std::arg(best_corr);
        result.freq_offset_hz = -phase * static_cast<float>(p_.sample_rate)
                                / (2.0f * static_cast<float>(M_PI) * static_cast<float>(N));
    }

    return result.valid;
}

bool OFDMSynchronizer::detectShortPreamble(const ComplexBuf& samples,
                                            SyncResult& result,
                                            size_t short_reps,
                                            float min_plateau) {
    result = SyncResult{};

    const size_t N  = p_.fft_size;
    const size_t cp = p_.cpLength();
    const size_t L  = N / 4;                       // short-preamble period
    if (L == 0 || short_reps < 2) return false;

    const size_t short_len = short_reps * L;
    // Correlate over as much of the short block as the transmitter sends,
    // leaving one period for the lag.
    const size_t win = (short_reps - 1) * L;
    if (samples.size() < win + L) return false;

    // Delay-and-correlate at the repetition period. One complex MAC per
    // sample, against fft_size for a full cross-correlation — cheap enough to
    // run on every buffer as a "is anything there" trigger, and selective:
    // only a periodic signal of exactly this period produces the plateau.
    const size_t scan = samples.size() - win - L + 1;
    float  best_metric = 0.f;
    size_t best_off    = 0;
    ComplexSample best_corr(0.f, 0.f);

    // Metric: the correlation COEFFICIENT |P| / sqrt(Ra·Rb), with Ra and Rb
    // the energies of the window and of its lagged copy. By Cauchy-Schwarz it
    // lies in [0, 1] for any input; on a periodic signal in noise it is
    // SNR/(1+SNR), the same as the |P|/Rb form it replaces. That form was
    // unbounded — where the lagged window is quieter than the window (the
    // tail of a burst running into silence) |P|/Rb reaches sqrt(Ra/Rb), and
    // float running sums that subtract nearly all of their content drift to
    // zero or below — so near-silent input measured 60 and 311 and passed
    // any threshold. The sums are kept in double and rebuilt from scratch
    // every `win` steps, so rounding cannot accumulate either.
    auto rebuild = [&](size_t d, std::complex<double>& P, double& Ra, double& Rb) {
        P = std::complex<double>(0.0, 0.0);
        Ra = 0.0;
        Rb = 0.0;
        for (size_t i = d; i < d + win; ++i) {
            const std::complex<double> a(samples[i]), b(samples[i + L]);
            P  += std::conj(a) * b;
            Ra += std::norm(a);
            Rb += std::norm(b);
        }
    };
    std::complex<double> P;
    double Ra = 0.0, Rb = 0.0;
    rebuild(0, P, Ra, Rb);
    for (size_t d = 0; ; ++d) {
        const double den = std::sqrt(std::max(Ra, 0.0) * std::max(Rb, 0.0));
        const float metric = (den > 1e-30)
            ? static_cast<float>(std::min(std::abs(P) / den, 1.0)) : 0.f;
        if (metric > best_metric) {
            best_metric = metric;
            best_off    = d;
            best_corr   = ComplexSample(static_cast<float>(P.real()),
                                        static_cast<float>(P.imag()));
        }
        if (d + 1 >= scan) break;
        if ((d + 1) % win == 0) {
            rebuild(d + 1, P, Ra, Rb);
            continue;
        }
        // Slide the window one sample.
        const std::complex<double> a_out(samples[d]), b_out(samples[d + L]);
        const std::complex<double> a_in(samples[d + win]), b_in(samples[d + win + L]);
        P  += std::conj(a_in) * b_in - std::conj(a_out) * b_out;
        Ra += std::norm(a_in) - std::norm(a_out);
        Rb += std::norm(b_in) - std::norm(b_out);
    }

    if (best_metric <= min_plateau) return false;

    result.valid = true;
    // The long preamble's first body sample: short block, then its CP.
    result.timing_offset = static_cast<int>(best_off + short_len + cp);
    result.timing_metric = best_metric;
    // arg(P) accumulates over L samples, so this is unambiguous over
    // |f| < sample_rate / (2L) = 2 x subcarrier spacing — four times the
    // range the CP correlation gives.
    result.freq_offset_hz = std::arg(best_corr) * static_cast<float>(p_.sample_rate)
                            / (2.0f * static_cast<float>(M_PI) * static_cast<float>(L));
    return true;
}

bool OFDMSynchronizer::estimateWideCFO(const ComplexBuf& samples, size_t offset,
                                       int max_subcarriers,
                                       float& cfo_subcarriers,
                                       float* confidence) const {
    const size_t N = p_.fft_size;
    const size_t L = N / 4;
    if (L == 0 || offset > samples.size() || samples.size() - offset < N + L)
        return false;
    // The mean of the window is removed first. A DC component (a front end's
    // LO leak) is periodic at every lag, so left in it adds a phase-0 term to
    // the lag-N/4 correlation (pulling the fraction toward 0) and, after the
    // derotation of step 2, leaks onto every comb bin. The window holds
    // exactly five periods of the block (N + N/4 samples), so the block's own
    // mean is zero apart from tones the offset has moved next to DC.
    const size_t nw = N + L;
    std::complex<double> mean(0.0, 0.0);
    for (size_t n = 0; n < nw; ++n) mean += std::complex<double>(samples[offset + n]);
    mean /= static_cast<double>(nw);
    ComplexBuf xs(nw);
    for (size_t n = 0; n < nw; ++n)
        xs[n] = ComplexSample(
            static_cast<float>(static_cast<double>(samples[offset + n].real()) - mean.real()),
            static_cast<float>(static_cast<double>(samples[offset + n].imag()) - mean.imag()));
    const ComplexSample* x = xs.data();

    // Step 1: delay-and-correlate at the comb's period. A tone shifted by f
    // subcarriers turns by 2 pi f / N per sample, so over L = N/4 samples the
    // correlation phase is pi f / 2: f modulo 4, in (-2, 2].
    std::complex<double> P(0.0, 0.0);
    for (size_t n = 0; n < N; ++n)
        P += std::conj(std::complex<double>(x[n])) *
             std::complex<double>(x[n + L]);
    if (!(std::norm(P) > 0.0)) return false;
    const double frac = std::arg(P) * 2.0 / M_PI;

    const int gmax = (max_subcarriers > 0) ? max_subcarriers / 4 : 0;
    if (gmax == 0) {
        cfo_subcarriers = static_cast<float>(frac);
        if (confidence) *confidence = std::numeric_limits<float>::infinity();
        return true;
    }
    if (comb_.size() < 8) return false;

    // Step 2: remove the fraction, transform N samples (any N-sample window
    // inside the periodic block holds the comb exactly: tones on every fourth
    // bin, a phase ramp from the unknown position, nothing between).
    ComplexBuf y(N), Y;
    for (size_t n = 0; n < N; ++n) {
        const double a = -2.0 * M_PI * frac * static_cast<double>(n) /
                         static_cast<double>(N);
        y[n] = x[n] * ComplexSample(static_cast<float>(std::cos(a)),
                                    static_cast<float>(std::sin(a)));
    }
    fft_->forward(y, Y);

    // The comb as received sits 4 g bins above where it was sent. For each
    // candidate g, correlate the products of adjacent present tones with the
    // transmitted products (sign_i * sign_{i+1}): the unknown timing is a
    // common phase on every product, so the magnitude of the sum is the
    // metric and a wrong shift sums to a random-sign walk.
    const long Nl = static_cast<long>(N);
    const size_t nt = comb_.size();
    const size_t ng = static_cast<size_t>(2 * gmax + 1);
    const size_t nlag = std::min<size_t>(WIDE_CFO_MAX_LAGS, nt - 1);

    // Product of received comb tones i and i + l for candidate shift index gi.
    // Bin 0 is where a DC leak sits; the mean removal above leaves it
    // unreliable, so no product uses it (ok = false).
    auto product = [&](size_t gi, size_t i, size_t l, bool& ok) {
        const long g = static_cast<long>(gi) - gmax;
        const long b0 = (((static_cast<long>(comb_[i].index) + 4L * g) % Nl) + Nl) % Nl;
        const long b1 = (((static_cast<long>(comb_[i + l].index) + 4L * g) % Nl) + Nl) % Nl;
        ok = (b0 != 0 && b1 != 0);
        if (!ok) return std::complex<double>(0.0, 0.0);
        return std::complex<double>(Y[static_cast<size_t>(b1)]) *
               std::conj(std::complex<double>(Y[static_cast<size_t>(b0)]));
    };

    // The candidate holding the most comb energy (sum of product magnitudes at
    // lag 1): the shift that puts the tones on the received tones. It does not
    // depend on the phases, so it survives a multipath channel.
    size_t ge = 0;
    double ge_energy = -1.0;
    for (size_t gi = 0; gi < ng; ++gi) {
        double e = 0.0;
        for (size_t i = 0; i + 1 < nt; ++i) { bool ok; e += std::abs(product(gi, i, 1, ok)); }
        if (e > ge_energy) { ge_energy = e; ge = gi; }
    }
    // Magnitude cap per lag: the weight of a product is its magnitude, capped
    // at the mean magnitude of that lag's products at the best-energy
    // candidate. On a frequency-selective channel the products of faded tones
    // are small and the sum would be carried by a few strong ones, which
    // lowers the peak and raises the correlation sidelobes of the wrong
    // shifts; the cap stops that. Products at empty bins are noise-sized and
    // stay small, which a full per-product normalization would not keep (it
    // turns the noise-only products of a wrong shift into unit phasors).
    //
    // Lags 1 .. WIDE_CFO_MAX_LAGS: with the lag-1 products alone a two-path
    // channel rotates the product phases (an echo of delay d turns them by
    // 2 pi 4 d / N per comb step), which shrinks the true shift's sum while
    // the sidelobes of the sign sequence stay, so the best / second ratio
    // fell below 2 for short combs. Each lag is summed coherently on its own
    // and the magnitudes are added across lags, so a phase pattern that
    // cancels one lag does not cancel the others.
    std::vector<double> cap(nlag, 0.0);
    for (size_t l = 1; l <= nlag; ++l) {
        double e = 0.0; size_t n = 0;
        for (size_t i = 0; i + l < nt; ++i) {
            bool ok; const double m = std::abs(product(ge, i, l, ok));
            if (ok) { e += m; ++n; }
        }
        if (n == 0) return false;
        cap[l - 1] = e / static_cast<double>(n);
    }

    double best = -1.0, second = -1.0;
    int best_g = 0;
    for (size_t gi = 0; gi < ng; ++gi) {
        double m = 0.0;
        bool any = false;
        for (size_t l = 1; l <= nlag; ++l) {
            std::complex<double> acc(0.0, 0.0);
            size_t used = 0;
            for (size_t i = 0; i + l < nt; ++i) {
                bool ok;
                const std::complex<double> prod = product(gi, i, l, ok);
                const double mag = std::abs(prod);
                if (!ok || !(mag > 0.0)) continue;
                acc += prod * (std::min(mag, cap[l - 1]) / mag) *
                       static_cast<double>(comb_[i].sign * comb_[i + l].sign);
                ++used;
            }
            if (used == 0) continue;
            any = true;
            // A shift that drops products at DC is scaled up to the full
            // count so that it is not out-scored for having fewer terms.
            m += std::abs(acc) * static_cast<double>(nt - l) /
                 static_cast<double>(used);
        }
        if (!any) continue;
        if (m > best) { second = best; best = m; best_g = static_cast<int>(gi) - gmax; }
        else if (m > second) second = m;
    }
    if (!(best > 0.0)) return false;
    const double conf = (second > 0.0) ? best / second
                                       : std::numeric_limits<double>::infinity();
    if (confidence) *confidence = static_cast<float>(conf);
    if (!(conf >= static_cast<double>(WIDE_CFO_MIN_CONFIDENCE))) return false;
    cfo_subcarriers = static_cast<float>(frac + 4.0 * best_g);
    return true;
}

bool OFDMSynchronizer::fineSync(const ComplexBuf& samples, int coarse_offset,
                                 SyncResult& result, size_t search_range) {
    result = SyncResult{};

    size_t N = p_.fft_size;
    // search_range == 0 → default narrow refine window (±N/8): pulls a coarse,
    // CP-boundary-aligned offset onto the exact sample. A caller that has not
    // yet localized the preamble to within a symbol passes a wider range to
    // ACQUIRE (scan) for the long-symbol body. ZC's sharp autocorrelation keeps
    // the peak unambiguous even over a wide scan.
    size_t range = (search_range > 0) ? search_range : (N / 8);

    if (long_preamble_td_.empty() || long_preamble_td_.size() != N) return false;
    // Guard: with fewer samples than one body the search space is empty —
    // and `samples.size() - N` below would underflow into a huge scan that
    // reads out of bounds.
    if (samples.size() < N) return false;

    float preamble_energy = 0.f;
    for (auto& s : long_preamble_td_) preamble_energy += std::norm(s);

    float best_corr = 0.f;
    int best_off = coarse_offset;

    size_t lo = static_cast<size_t>(std::max(0, coarse_offset - static_cast<int>(range)));
    // +1: the window STARTING at size-N is valid; `d < hi` must include it.
    size_t hi = std::min(samples.size() - N + 1,
                         static_cast<size_t>(coarse_offset + range));
    if (hi <= lo) return false;

    std::vector<float> metric(hi - lo, 0.f);
    for (size_t d = lo; d < hi; ++d) {
        ComplexSample c(0.f, 0.f);
        float local_e = 0.f;
        for (size_t i = 0; i < N; ++i) {
            c += samples[d + i] * std::conj(long_preamble_td_[i]);
            local_e += std::norm(samples[d + i]);
        }
        float norm_f = std::sqrt(local_e * preamble_energy);
        float normalized = (norm_f > 1e-6f) ? std::abs(c) / norm_f : 0.f;
        metric[d - lo] = normalized;

        if (normalized > best_corr) {
            best_corr = normalized;
            best_off = static_cast<int>(d);
        }
    }

    // Earliest-peak tie-break. The long preamble is TWO identical ZC
    // symbols, so the cross-correlation has two equal peaks sym_len apart;
    // float rounding (or channel tilt) can hand the global max to the
    // SECOND body. Anchoring there mis-positions the channel estimate one
    // symbol late — its "second symbol" is payload/silence (h2 garbage,
    // SNR estimate pinned near -3 dB) and every payload slice shifts.
    // Take the earliest candidate within 5% of the maximum instead.
    if (best_corr > 0.f) {
        const float accept = 0.95f * best_corr;
        for (size_t k = 0; k < metric.size(); ++k) {
            if (metric[k] >= accept) {
                best_off  = static_cast<int>(lo + k);
                best_corr = metric[k];
                break;
            }
        }
    }

    result.valid = (best_corr > threshold_);
    result.timing_offset = best_off;
    result.timing_metric = best_corr;
    return result.valid;
}

int OFDMSynchronizer::trackTiming(const ComplexBuf& samples) {
    const size_t N   = p_.fft_size;
    const size_t cp  = p_.cpLength();
    const size_t sym = N + cp;

    // The gates need at least two interior CP samples, and one whole symbol.
    if (cp < 4 || samples.size() < sym) return 0;
    const size_t n_sym = samples.size() / sym;

    // Early/on/late CP correlations at lags -1, 0, +1, each over the SAME
    // window length W = cp - 2 (i in [1, cp-1)), so every index any gate
    // touches lies inside its own symbol: no gate is truncated at the buffer
    // front and none reaches into the next symbol. For a symbol whose cyclic
    // prefix really starts e samples after its nominal position, the number
    // of matched CP terms in a gate at lag d is W while |e - d| <= 1 and
    // falls by one per sample beyond, so
    //     late - early = clamp(e, -2, 2)   (in matched terms)
    //     on           = W                 (for |e| <= 1)
    // and e = W * (late - early) / on is the window error in SAMPLES, exact
    // for |e| <= 1 and about 2 at |e| = 2, where it saturates. The detector is
    // symmetric, so an aligned window reads zero. (Earlier versions used cp
    // terms at every lag: the lag -1 gate then needed the sample before the
    // buffer and was either one term short or renormalized, which read an
    // aligned window as half a sample off.)
    //
    // The gates are accumulated over every whole symbol in the buffer. On a
    // single symbol the difference between two windows of random data power
    // is self-noise of the same order as the error being measured; summing
    // the magnitudes over K symbols divides that noise by sqrt(K).
    double early = 0.0, on = 0.0, late = 0.0;
    for (size_t s = 0; s < n_sym; ++s) {
        const ComplexSample* x = samples.data() + s * sym;
        ComplexSample ce(0.f, 0.f), co(0.f, 0.f), cl(0.f, 0.f);
        for (size_t i = 1; i + 1 < cp; ++i) {
            ce += x[i - 1] * std::conj(x[i - 1 + N]);
            co += x[i]     * std::conj(x[i + N]);
            cl += x[i + 1] * std::conj(x[i + 1 + N]);
        }
        early += static_cast<double>(std::abs(ce));
        on    += static_cast<double>(std::abs(co));
        late  += static_cast<double>(std::abs(cl));
    }
    if (!(on > 1e-12)) return 0;

    const double W = static_cast<double>(cp - 2);
    double err = W * (late - early) / on;
    // Valid to about +/-2 samples (see above); beyond that it only says
    // "at least two".
    err = std::clamp(err, -2.0, 2.0);
    // std::clamp passes a NaN through, and samples that overflow in the gates
    // above give one: such a reading is no reading, and the accumulator is
    // left as it is (adding it would make the conversion below undefined).
    if (!std::isfinite(err)) return 0;

    // First-order position loop, gain 0.5. |accum_timing_| < 1 on entry and a
    // call adds at most 0.5 * 2 = 1, so the integer part taken out below is
    // -1, 0 or +1 and the magnitude of the returned correction never exceeds
    // one sample; the fraction is carried to the next call.
    constexpr double LOOP_GAIN = 0.5;
    accum_timing_ += static_cast<float>(LOOP_GAIN * err);
    const int step = static_cast<int>(accum_timing_);   // truncates toward zero
    if (step != 0) accum_timing_ -= static_cast<float>(step);
    return step;
}

void OFDMSynchronizer::reset() {
    accum_timing_ = 0.f;
}

} // namespace gw
