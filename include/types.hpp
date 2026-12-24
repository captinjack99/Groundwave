/**
 * @file types.hpp
 * @brief Core type definitions for Groundwave v2
 *
 * Single source of truth for all types, enums, constants, and
 * configuration structures used throughout the system.
 */

#pragma once

#ifdef _WIN32
    #ifndef _USE_MATH_DEFINES
        #define _USE_MATH_DEFINES
    #endif
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
#endif

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <complex>
#include <vector>
#include <array>
#include <string>
#include <stdexcept>
#include <functional>
#include <limits>

#ifndef M_PI
    #define M_PI 3.14159265358979323846
#endif

namespace gw {

// =========================================================================
// Fundamental Types
// =========================================================================

using Sample        = float;
using ComplexSample = std::complex<float>;
using SampleBuf     = std::vector<Sample>;
using ComplexBuf    = std::vector<ComplexSample>;
using ByteVec       = std::vector<uint8_t>;

// =========================================================================
// Portable Bit Utilities (no __builtin required)
// =========================================================================

inline uint32_t popcount32(uint32_t x) {
    x = x - ((x >> 1) & 0x55555555u);
    x = (x & 0x33333333u) + ((x >> 2) & 0x33333333u);
    return (((x + (x >> 4)) & 0x0F0F0F0Fu) * 0x01010101u) >> 24;
}

inline uint32_t popcount8(uint8_t x) {
    return popcount32(static_cast<uint32_t>(x));
}

// =========================================================================
// System Constants
// =========================================================================

namespace constants {
    constexpr size_t   MAX_STREAMS    = 8;
    constexpr size_t   MAX_FFT_SIZE   = 16384;
    constexpr size_t   MIN_FFT_SIZE   = 64;
    constexpr uint64_t SYNC_PATTERN   = 0xACBDCEDF12345678ULL;
    constexpr size_t   SYNC_BYTES     = 8;
    constexpr size_t   HEADER_BYTES   = 12;
    constexpr size_t   CRC_BYTES      = 4;
    constexpr size_t   FRAME_OVERHEAD = SYNC_BYTES + HEADER_BYTES + CRC_BYTES; // 24
}

// =========================================================================
// Enumerations
// =========================================================================

/** Subcarrier modulation schemes */
enum class Modulation : uint8_t {
    BPSK    = 0,   // 1 bit/sym,  SNR > 3 dB
    QPSK    = 1,   // 2 bit/sym,  SNR > 6 dB
    QAM16   = 2,   // 4 bit/sym,  SNR > 12 dB
    QAM64   = 3,   // 6 bit/sym,  SNR > 18 dB
    QAM256  = 4,   // 8 bit/sym,  SNR > 24 dB
    QAM1024 = 5,   // 10 bit/sym, SNR > 30 dB
    QAM4096 = 6,   // 12 bit/sym, SNR > 36 dB
};

inline constexpr uint8_t bitsPerSymbol(Modulation m) {
    switch (m) {
        case Modulation::BPSK:    return 1;
        case Modulation::QPSK:    return 2;
        case Modulation::QAM16:   return 4;
        case Modulation::QAM64:   return 6;
        case Modulation::QAM256:  return 8;
        case Modulation::QAM1024: return 10;
        case Modulation::QAM4096: return 12;
        default: return 2;
    }
}

/** FEC code rates */
enum class FECRate : uint8_t {
    Rate_1_4  = 0,
    Rate_1_3  = 1,
    Rate_2_5  = 2,
    Rate_1_2  = 3,
    Rate_3_5  = 4,
    Rate_2_3  = 5,
    Rate_3_4  = 6,
    Rate_4_5  = 7,
    Rate_5_6  = 8,
    Rate_8_9  = 9,
    Rate_9_10 = 10,
    None      = 255,
};

inline constexpr float codeRateValue(FECRate r) {
    switch (r) {
        case FECRate::Rate_1_4:  return 0.25f;
        case FECRate::Rate_1_3:  return 1.f/3.f;
        case FECRate::Rate_2_5:  return 0.4f;
        case FECRate::Rate_1_2:  return 0.5f;
        case FECRate::Rate_3_5:  return 0.6f;
        case FECRate::Rate_2_3:  return 2.f/3.f;
        case FECRate::Rate_3_4:  return 0.75f;
        case FECRate::Rate_4_5:  return 0.8f;
        case FECRate::Rate_5_6:  return 5.f/6.f;
        case FECRate::Rate_8_9:  return 8.f/9.f;
        case FECRate::Rate_9_10: return 0.9f;
        case FECRate::None:      return 1.0f;
        default: return 0.5f;
    }
}

/** Cyclic prefix ratios */
enum class CyclicPrefix : uint8_t {
    CP_1_4  = 0,
    CP_1_8  = 1,
    CP_1_16 = 2,
    CP_1_32 = 3,
};

inline constexpr float cpRatio(CyclicPrefix cp) {
    switch (cp) {
        case CyclicPrefix::CP_1_4:  return 0.25f;
        case CyclicPrefix::CP_1_8:  return 0.125f;
        case CyclicPrefix::CP_1_16: return 0.0625f;
        case CyclicPrefix::CP_1_32: return 0.03125f;
        default: return 0.125f;
    }
}

/** Receiver synchronization state */
enum class SyncState : uint8_t {
    Searching = 0,
    Acquiring = 1,
    Locked    = 2,
    Tracking  = 3,
    Lost      = 4,
};

// =========================================================================
// Configuration Structures
// =========================================================================

/** One maximal run of contiguous ACTIVE subcarriers, in ascending-frequency
 *  order. The run's carriers are the physical FFT bins
 *  first_bin .. first_bin + count - 1 (a run never wraps: the FFT wrap point
 *  and the DC null both terminate one), and the carrier at offset j has
 *  signed subcarrier index first_freq + j. See "Active-carrier run table"
 *  below. */
struct CarrierRun {
    size_t first_bin   = 0;
    size_t count       = 0;
    int    first_freq  = 0;
    // Range of this run's pilots inside SubcarrierAllocation::pilot_order
    // (filled by computeAllocation; left zero elsewhere).
    size_t pilot_begin = 0;
    size_t pilot_count = 0;
};

/** OFDM parameters — shared identically by TX and RX */
struct OFDMParams {
    uint16_t     fft_size       = 256;
    CyclicPrefix cyclic_prefix  = CyclicPrefix::CP_1_8;
    Modulation   modulation     = Modulation::QAM16;
    uint8_t      pilot_spacing  = 8;     // pilot every N active subcarriers
    float        pilot_boost_db = 3.0f;  // pilot power boost
    bool         dc_null        = true;  // null DC subcarrier
    uint32_t     sample_rate    = 48000; // Hz

    // Guard bands: 0 = auto (5% of SR per side, or constrained by
    // target_bw_hz when set)
    uint16_t guard_left  = 0;
    uint16_t guard_right = 0;

    // Target OFDM-occupied bandwidth (Hz). When > 0, the auto guard
    // calculation widens guards as needed to keep the active subcarrier
    // region within this bandwidth. Set by the engine from
    // ModemConfig.signal_bw so OFDM allocation tracks the configured
    // LPF cutoff — without this the TX LPF clips edge subcarriers and
    // corrupts data. Zero = no target constraint (use SR-relative
    // 5%-per-side default).
    float    target_bw_hz   = 0.f;

    // CP windowing (weighted overlap-add) overlap length as percent of the
    // CP: W = round(cp * pct / 100). When W >= 3 the TX modulator raises
    // each symbol's first W CP samples with a raised cosine while the
    // previous symbol's cyclic postfix fades out on top of them
    // (OFDMModulator::modulateSymbols). Nothing else is touched, so a
    // receiver window opening anywhere in CP[W, cp] sees an exactly cyclic
    // symbol: no inter-carrier interference, and the receiver needs no
    // knowledge of the windowing. The cost is W samples of the CP's
    // delay-spread tolerance.
    //
    // What it buys depends on how far from the band edge you look: a
    // W-sample transition shapes the spectrum from about fs/W outward.
    // Measured, 16-QAM, 48 kHz: FFT 1024 / 9.6 kHz (CP 128), 3-6 kHz beyond
    // the occupied edge: rectangular -34.8 dB, 12 % -56.5 dB, 25 % -71.8 dB
    // relative to in-band; FFT 256 / 9.6 kHz (CP 32): -29.0, -32.0, -36.8
    // dB. Within the first few subcarrier spacings of the edge it does
    // little (FFT 256 default guards: 0 / 12 / 25 % = -20.0 / -20.3 / -22.7
    // dB), and W <= 2 is treated as off: a 2-sample transition shapes nothing
    // below Nyquist and only cross-fades the pilot tones. Useful for
    // spectral-mask compliance (MPX next to RDS, SCA) together with the
    // guard carriers. Default 0 (rectangular CP). Range: 0 to 25.
    float    cp_window_taper_pct = 0.f;

    // PAPR tone-reservation: fraction of active subcarriers carved OUT of the
    // data allocation as dedicated peak-reduction tones (which carry no data).
    // 0 = off (no carve, zero cost, byte-identical allocation). The engine sets
    // this from PAPRConfig.reserve_fraction when PAPR-TR is enabled, so TX and
    // RX compute the SAME data/reserved split -- without it the PAPR reducer
    // overwrites live data carriers and the RX demaps garbage there.
    float    papr_reserve_fraction = 0.f;

    // Cyclic prefix length in samples. 0 = fft_size x cpRatio(cyclic_prefix);
    // any other value is used as given (a band plan derives it from a
    // duration, which is rarely one of the four ratios).
    uint32_t cp_samples = 0;

    // Explicit allocation: contiguous runs of active carriers by signed
    // subcarrier index (first_freq, count), ascending in frequency and not
    // touching. Empty = the allocation is derived from the guards, target
    // bandwidth and dc_null above. When set, it is the whole allocation:
    // the guards, target_bw_hz and dc_null are not consulted (a run list
    // that should leave DC empty simply has no run covering index 0).
    // first_bin, pilot_begin and pilot_count of the entries are ignored on
    // input and filled by activeCarrierRuns() / computeAllocation().
    std::vector<CarrierRun> explicit_runs;

    // Transmit level normalization. false (default) = the modulator output
    // is whatever the allocation makes of it: RMS = sqrt(sum |X_k|^2) / N, so
    // it depends on the FFT size and the number of active carriers. true =
    // the data symbols, the long preamble symbols and the short training
    // block are each scaled so that their expected time-domain RMS over the
    // FFT body is OFDM_REFERENCE_RMS (ofdm.hpp) for any FFT size and
    // allocation. TX and RX must agree on it: the receiver folds the ratio
    // between the section scales into its channel and noise estimates.
    bool normalize_level = false;

    // Derived helpers
    size_t cpLength() const {
        if (cp_samples > 0) return cp_samples;
        return static_cast<size_t>(fft_size * cpRatio(cyclic_prefix));
    }
    size_t symbolLength() const { return fft_size + cpLength(); }
    double subcarrierSpacing() const {
        return static_cast<double>(sample_rate) / fft_size;
    }
    double symbolDuration() const {
        return static_cast<double>(symbolLength()) / sample_rate;
    }
    /** Guard subcarriers on the lower band edge. When set explicitly
     *  (guard_left > 0) that value is returned; otherwise auto-default
     *  is the LARGER of:
     *    (a) ~5% of sample_rate per side (physical adjacent-channel
     *        protection)
     *    (b) enough guard to keep active_subcarriers × subcarrier_spacing
     *        ≤ target_bw_hz (when target_bw_hz > 0)
     *
     *  Constraint (b) ensures the OFDM-occupied bandwidth never exceeds
     *  the configured signal bandwidth (modem.signal_bw). Without this,
     *  the TX LPF at signal_bw × 1.1 would clip outer subcarriers and
     *  cause data loss. */
    size_t guardLeft() const {
        if (guard_left > 0) return guard_left;
        if (fft_size == 0)  return 0;
        double sc_spacing = subcarrierSpacing();
        if (sc_spacing <= 0.0) return fft_size / 10;
        // (a) Sample-rate-relative floor: 5% per side, ~2.4 kHz at SR=48k.
        double sr_guard_hz = 0.05 * static_cast<double>(sample_rate);
        size_t n_sr = static_cast<size_t>(std::ceil(sr_guard_hz / sc_spacing));
        // (b) Target-bandwidth constraint: each side must hold
        //     (fft_size - target_bw/spacing) / 2 guard bins (symmetric).
        size_t n_target = 0;
        if (target_bw_hz > 0.f) {
            double target_active = static_cast<double>(target_bw_hz) /
                                    sc_spacing;
            double dc_bin = dc_null ? 1.0 : 0.0;
            double extra  = (static_cast<double>(fft_size) - dc_bin -
                              target_active) * 0.5;
            if (extra > 0.0) {
                n_target = static_cast<size_t>(std::ceil(extra));
            }
        }
        size_t n = (n_target > n_sr) ? n_target : n_sr;
        // Ceiling: keep a minimal usable carrier set rather than the old
        // fft/4 cap. fft/4 silently overrode the target_bw constraint
        // whenever honoring it needed more than fft/4 guard bins per side
        // (e.g. FFT 1024 @ 48 kHz with a 9.6 kHz target needs ~410), so
        // the occupied band could exceed target_bw by 2x+ and the band
        // edges landed inside the TX/RX LPF transition bands — clipped
        // carriers, corrupted channel estimates. A narrow target on a
        // large FFT is a legitimate config; only refuse to go below
        // MIN_ACTIVE total carriers.
        constexpr size_t MIN_ACTIVE = 16;
        size_t max_guard = (fft_size > MIN_ACTIVE)
                         ? (fft_size - MIN_ACTIVE) / 2
                         : 0;
        return (n < max_guard) ? n : max_guard;
    }
    size_t guardRight() const {
        if (guard_right > 0) return guard_right;
        return guardLeft();  // symmetric auto-default
    }
    /** Two-sided occupied bandwidth (Hz) of the active subcarriers — the
     *  band a passband chain must pass: (active bins incl. pilots, excl.
     *  guards and the DC null) × subcarrier spacing. The allocation centers
     *  this band on DC (computeAllocation), so a real-IF path needs
     *  [fc − occ/2, fc + occ/2] inside (0, Nyquist) and LPF cutoffs of at
     *  least occ/2. */
    double occupiedBandwidthHz() const {
        if (fft_size == 0) return 0.0;
        size_t guards = guardLeft() + guardRight();
        size_t active = (guards < fft_size) ? fft_size - guards : 0;
        if (dc_null && active > 0) --active;
        return static_cast<double>(active) * subcarrierSpacing();
    }
};

// =========================================================================
// Active-carrier run table
//
// The allocation is DC-centred, so the active carriers are NOT one contiguous
// block of FFT bins: they form two contiguous RUNS separated by the DC null
// (and bounded by the guards at the physical band edges). Every stage that
// treats "adjacent in the pilot array" as "adjacent in frequency" — pilot
// interpolation, phase unwrapping, correlation distances, smoothing — has to
// walk these runs instead, in ascending-frequency (logical) order.
//
// The primitives below are the single definition of that layout. They live in
// types.hpp rather than ofdm.hpp so the display-side carrier arithmetic in
// app_state can use exactly the same rule as computeAllocation().
// =========================================================================

/** Signed subcarrier index of a physical FFT bin: bins in [0, N/2) are
 *  positive frequencies, bins in [N/2, N) are negative. Frequency distance
 *  between two carriers is the difference of their signed indices — using
 *  raw bin numbers instead makes the two band edges look adjacent. */
inline int signedSubcarrier(size_t bin, size_t fft_size) {
    return (bin < fft_size / 2)
         ? static_cast<int>(bin)
         : static_cast<int>(bin) - static_cast<int>(fft_size);
}

/** Contiguous runs of active carriers for these parameters, in ascending
 *  frequency. Guards, the DC null and the FFT wrap point are the gaps. */
inline std::vector<CarrierRun> activeCarrierRuns(const OFDMParams& p) {
    std::vector<CarrierRun> runs;
    const size_t N = p.fft_size;
    if (N == 0) return runs;

    // An explicit run list is the allocation. A run that crosses from
    // negative to non-negative frequency is contiguous in frequency but not
    // in FFT bins (the wrap point is between index -1 and index 0), so it is
    // split there: every returned run is one block of bins, as the rest of
    // the receiver assumes. Range and ordering are checked by
    // computeAllocation(), which throws on a list it cannot use.
    if (!p.explicit_runs.empty()) {
        const int half = static_cast<int>(N / 2);
        for (const CarrierRun& in : p.explicit_runs) {
            if (in.count == 0 || in.count > N) continue;
            int f   = in.first_freq;
            int end = in.first_freq + static_cast<int>(in.count);
            if (f < -half || end > half) continue;
            while (f < end) {
                const int stop = (f < 0 && end > 0) ? 0 : end;
                CarrierRun r;
                r.first_freq = f;
                r.count      = static_cast<size_t>(stop - f);
                r.first_bin  = (f >= 0) ? static_cast<size_t>(f)
                                        : static_cast<size_t>(f + static_cast<int>(N));
                runs.push_back(r);
                f = stop;
            }
        }
        return runs;
    }

    const size_t gl    = p.guardLeft();
    const size_t gr    = p.guardRight();
    const size_t end   = (N > gr) ? (N - gr) : 0;
    const size_t start = (gl < end) ? gl : end;

    // Logical index l walks the occupied band edge-to-edge in ascending
    // frequency with DC at l = N/2; its physical bin is (l + N/2) mod N.
    CarrierRun cur;
    bool   open       = false;
    size_t expect_bin = 0;
    for (size_t l = start; l < end; ++l) {
        const size_t bin = (l + N / 2) % N;
        if (p.dc_null && bin == 0) {          // DC null splits the band
            if (open) { runs.push_back(cur); open = false; }
            continue;
        }
        if (open && bin == expect_bin) {
            ++cur.count;
        } else {
            if (open) runs.push_back(cur);
            cur = CarrierRun{};
            cur.first_bin  = bin;
            cur.count      = 1;
            cur.first_freq = signedSubcarrier(bin, N);
            open = true;
        }
        expect_bin = bin + 1;
    }
    if (open) runs.push_back(cur);
    return runs;
}

/** Lowest and highest occupied frequency, in Hz relative to the carrier
 *  center (the allocation's index 0). */
struct BandEdges {
    double low_hz;
    double high_hz;
};

/** Lowest and highest occupied carrier by signed subcarrier index. */
struct CarrierIndexSpan {
    int low_index;
    int high_index;
};

/** Signed index of the lowest and the highest active carrier, from
 *  activeCarrierRuns(p). Throws std::invalid_argument when there is no
 *  active carrier. */
inline CarrierIndexSpan occupiedIndexSpan(const OFDMParams& p) {
    const std::vector<CarrierRun> runs = activeCarrierRuns(p);
    if (runs.empty())
        throw std::invalid_argument("occupiedIndexSpan: no active carrier");
    const CarrierRun& lo = runs.front();
    const CarrierRun& hi = runs.back();
    return CarrierIndexSpan{lo.first_freq,
                            hi.first_freq + static_cast<int>(hi.count) - 1};
}

/** Occupied band edges relative to the carrier center. "Edge" means the
 *  outer edge of the outermost carrier: the lowest carrier index times the
 *  subcarrier spacing minus half a spacing, the highest plus half a spacing.
 *  It is taken from activeCarrierRuns(), so it is right for an explicit run
 *  list (one-sided, notched, crossing index 0) and for a guard-derived
 *  allocation alike. Gaps between runs, the DC null included, lie inside the
 *  edges. high_hz - low_hz is (N - guardLeft - guardRight) x spacing for a
 *  guard-derived allocation, which is occupiedBandwidthHz() plus one spacing
 *  when dc_null is set (occupiedBandwidthHz() leaves the null out of its
 *  count; the band a filter must pass still contains it). Throws
 *  std::invalid_argument when there is no active carrier. */
inline BandEdges occupiedBandEdgesHz(const OFDMParams& p) {
    const CarrierIndexSpan s = occupiedIndexSpan(p);
    const double sp = p.subcarrierSpacing();
    return BandEdges{(static_cast<double>(s.low_index) - 0.5) * sp,
                     (static_cast<double>(s.high_index) + 0.5) * sp};
}

/** The signal bandwidth "automatic" stands for: 80 % of the symmetric fit
 *  around the center, 2 x 0.8 x min(center, Nyquist - center). Every automatic
 *  bandwidth in the project (a signal_bw of 0 in the engine, the GUI, a
 *  configuration file, and the command-line tools) resolves to this value.
 *  Returns 0 when the center is not inside (0, Nyquist), which no bandwidth
 *  fits. Float arithmetic, so the tools and the engine get the same bits. */
inline float autoSignalBandwidthHz(double sample_rate_hz, double center_hz) {
    const float nyquist = static_cast<float>(sample_rate_hz) * 0.5f;
    const float center  = static_cast<float>(center_hz);
    if (!(center > 0.f && center < nyquist)) return 0.f;
    return 2.f * 0.8f * std::min(center, nyquist - center);
}

/** Checks OFDMParams::explicit_runs (a no-op when it is empty) and throws
 *  std::invalid_argument with the reason when the list cannot be an
 *  allocation: a run of zero carriers, a carrier index outside
 *  [-N/2, N/2 - 1], runs not in ascending order, or runs that overlap or
 *  touch (adjacent runs must be merged by the caller: two runs with no
 *  carrier between them are one run, and the pilot layout depends on that).
 *  computeAllocation(), generatePreambleFreqDomain() and the short training
 *  block all call it, so a bad list is refused the same way everywhere
 *  instead of being half-honored by whichever stage skips the bad entry. */
inline void validateExplicitRuns(const OFDMParams& p) {
    if (p.explicit_runs.empty()) return;
    const long long half = static_cast<long long>(p.fft_size / 2);
    long long prev_end = 0;          // one past the previous run's last index
    bool have_prev = false;
    for (size_t i = 0; i < p.explicit_runs.size(); ++i) {
        const CarrierRun& r = p.explicit_runs[i];
        const std::string who = "explicit_runs[" + std::to_string(i) + "]";
        if (r.count == 0)
            throw std::invalid_argument(who + " has no carriers (count 0)");
        // Checked before any arithmetic on the count: a count near SIZE_MAX
        // would wrap the signed sum below and pass.
        if (r.count > p.fft_size)
            throw std::invalid_argument(
                who + " has " + std::to_string(r.count) +
                " carriers, more than the FFT size " + std::to_string(p.fft_size));
        const long long first = r.first_freq;
        const long long last  = first + static_cast<long long>(r.count) - 1;
        if (first < -half || last > half - 1)
            throw std::invalid_argument(
                who + " covers indices " + std::to_string(first) + ".." +
                std::to_string(last) + ", outside [" + std::to_string(-half) +
                ", " + std::to_string(half - 1) + "] for FFT size " +
                std::to_string(p.fft_size));
        if (have_prev && first < prev_end)
            throw std::invalid_argument(
                who + " starts at index " + std::to_string(first) +
                ", inside or below the previous run (runs must ascend and "
                "not overlap)");
        if (have_prev && first == prev_end)
            throw std::invalid_argument(
                who + " touches the previous run at index " +
                std::to_string(first) + " (merge touching runs into one)");
        prev_end  = last + 1;
        have_prev = true;
    }
}

/** Offsets inside a run of `count` carriers that carry pilots: every
 *  `spacing`-th carrier from the run's first, plus ALWAYS the run's last.
 *  Anchoring both ends means every data carrier is bracketed by two pilots of
 *  its own run, so the channel estimator never has to extrapolate past a band
 *  edge (extrapolation was the dominant error on the outermost carriers).
 *  Output is strictly ascending. */
inline void runPilotOffsets(size_t count, size_t spacing,
                            std::vector<size_t>& out) {
    out.clear();
    if (count == 0) return;
    if (spacing < 2) spacing = 2;      // computeAllocation rejects < 2 outright
    for (size_t j = 0; j < count; j += spacing) out.push_back(j);
    if (out.back() != count - 1) out.push_back(count - 1);
}

/** Active / pilot / data carrier counts, laid out exactly as
 *  computeAllocation() does (both go through activeCarrierRuns() and
 *  runPilotOffsets()). Ignores PAPR tone reservation, which carves reserved
 *  tones out of `data` afterwards. */
struct CarrierCounts {
    size_t active = 0;
    size_t pilots = 0;
    size_t data   = 0;
};

inline CarrierCounts carrierCounts(const OFDMParams& p) {
    CarrierCounts c;
    const std::vector<CarrierRun> runs = activeCarrierRuns(p);
    std::vector<size_t> off;
    for (const CarrierRun& r : runs) {
        runPilotOffsets(r.count, p.pilot_spacing, off);
        c.active += r.count;
        c.pilots += off.size();
    }
    c.data = c.active - c.pilots;      // runPilotOffsets never exceeds count
    return c;
}

/** Frame-level parameters */
struct FrameParams {
    FECRate  fec_rate = FECRate::Rate_1_2;
    uint32_t preamble_interval = 50; // frames between preambles
    // Preamble override. 0 means derive the value from the plan's declared
    // mode set (the default). A nonzero value pins it. Both ends of a link
    // must carry the same value, or they will not acquire each other.
    uint8_t  profile_long_syms = 0;  // long preamble bodies (K)
    // A layered mode of the link mode table (link_modes.hpp), sent in place of
    // the modulation and code rate: Mid on the strong layer, Side on the weak
    // one. 0 = none.
    uint8_t  layered_mode = 0;
};

// =========================================================================
// CRC-32/BZIP2  (poly 0x04C11DB7, init 0xFFFFFFFF, NON-reflected in/out,
// final XOR 0xFFFFFFFF). Known-answer: crc32("123456789") == 0xFC891918.
//
// NOTE: this is NOT the reflected CRC-32/ISO-HDLC (V.42, zlib/PNG) — the
// label was previously wrong. It is internally self-consistent (TX and RX
// use this same routine, so frame CRCs round-trip correctly); the only
// hazard is interop with an external party expecting reflected CRC-32.
// A KAT guards it in frame_test.
// =========================================================================

inline uint32_t crc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]) << 24;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x80000000u) ? (crc << 1) ^ 0x04C11DB7u
                                       : (crc << 1);
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

// =========================================================================
// Status / Statistics
// =========================================================================

/** What the receive status line says (rxStatusText(), rx_status.hpp). */
enum class RxStatus : uint8_t {
    Searching,   ///< no lock, and no attempt whose pilot word is known
    Acquiring,   ///< an attempt has read the pilot word; no lock yet
    Receiving,   ///< locked: the line is the mode, rx_mode
    TooWeak      ///< locked, and too few codewords decode (AirStatusRule)
};

struct ModemStats {
    SyncState  sync_state    = SyncState::Searching;
    RxStatus   rx_status     = RxStatus::Searching;
    uint8_t    rx_mode       = 0;   ///< link mode index of the lock, for Receiving
    // A mode change the station announced (rx_status.hpp, modeChangeText()).
    int        change_mode    = -1;     ///< the coming mode, or the one just come into force; -1 none
    bool       change_now     = false;  ///< it has come into force
    float      change_seconds = 0.f;    ///< air time left, while it is coming
    // The layers of a layered mode: 0 strong (Mid), 1 weak (Side). In a uniform
    // mode layer 0 is the mode itself. The margins are to the 1 % loss point,
    // NaN without a figure.
    bool       layered           = false;
    bool       stereo_too_weak   = false;
    float      side_confidence   = 0.f;   ///< 0 to 1, how far the weak layer is from failing
    float      layer_margin_db[2] = {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN()};
    uint64_t   layer_codewords[2] = {};      ///< decoded, failed, and lost
    uint64_t   layer_codewords_bad[2] = {};  ///< failed and lost
    // The transmitter's own: the mode on the air, the one it has scheduled, and
    // the air time left until then (txChangeText()).
    uint8_t    tx_mode_now       = 0;
    int        tx_change_mode    = -1;  ///< -1 none
    float      tx_change_seconds = 0.f;
    // snr_db, evm_percent, cfo_total_hz, and clock_ppm are NaN while there is
    // no figure: without a lock, and for the EVM until a codeword has decoded.
    float      snr_db        = std::numeric_limits<float>::quiet_NaN();
    float      evm_percent   = std::numeric_limits<float>::quiet_NaN();
    float      freq_offset   = 0.f;       ///< Fractional CFO from preamble (Hz)
    float      ber_estimate  = 1.f;       ///< Post-FEC frame error rate
    uint64_t   frames_tx     = 0;
    uint64_t   frames_rx     = 0;
    uint64_t   frames_ok     = 0;
    uint64_t   frames_bad    = 0;
    uint64_t   bits_total    = 0;
    uint64_t   bit_errors    = 0;

    // Extended diagnostics (RF/DSP engineer view)
    float      cfo_total_hz    = std::numeric_limits<float>::quiet_NaN();  ///< Carrier offset being corrected: preamble derotation + PLL residual (Hz)
    int        integer_cfo_bins = 0;      ///< Integer-CFO diagnostic (0 unless enabled; never applied)
    /// Sample-rate offset between the two clocks, in true parts per million.
    /// Populate from the SFO control loop's running rate estimate
    /// (SFOResampler::correctionPpm(), or OFDMDemodulator::clockRatePpm()
    /// when the resampler is not running) — NOT from the pilot-slope
    /// position error OFDMDemodulator::timingSlopeNorm()/clockPpm(), which is
    /// a normalised FFT-window POSITION and reads ~0 once the loop is locked
    /// no matter how large the real clock offset is.
    float      clock_ppm       = std::numeric_limits<float>::quiet_NaN();
    float      pre_fec_ber     = std::numeric_limits<float>::quiet_NaN();  ///< Uncoded BER; NaN = not available (the link layer does not measure it)
    float      papr_tx_db      = 0.f;     ///< Last computed TX PAPR
    float      agc_ripple_db   = 0.f;     ///< AGC pumping detector (peak-to-peak); NaN during IQ file playback
    float      rt_latency_ms   = 0.f;     ///< TX→RX round-trip in ms of this end's own signal; 0 = no figure
    float      tx_peak_dbfs    = -60.f;   ///< TX peak amplitude (dBFS, peak-held)
    bool       tx_clipping     = false;   ///< TX clipped this frame

    // Engine health
    float      tick_max_ms     = 0.f;     ///< Worst tick wall-clock over recent window
    float      tick_avg_ms     = 0.f;     ///< Mean tick wall-clock over recent window

    // Hierarchical-modulation layer status. Populated only when the engine
    // is running in M/S hierarchical mode (`ms_mode_active`). Allows the
    // GUI to show graceful-degradation state: HP locked + LP locked =
    // stereo; HP locked + LP failed = mono fallback; HP failed = no
    // useful audio.
    bool       hier_active        = false; ///< true when M/S hierarchical chain is wired
    uint64_t   hp_frames_ok       = 0;     ///< HP-layer (Mid) frames passing CRC
    uint64_t   hp_frames_bad      = 0;     ///< HP-layer frames failing CRC
    uint64_t   lp_frames_ok       = 0;     ///< LP-layer (Side) frames passing CRC
    uint64_t   lp_frames_bad      = 0;     ///< LP-layer frames failing CRC
    float      hp_avg_llr_mag     = 0.f;   ///< Mean |posterior LLR| from HP LDPC decoder
    float      lp_avg_llr_mag     = 0.f;   ///< Mean |posterior LLR| from LP LDPC decoder
    bool       hp_locked          = false; ///< Recent HP frame succeeded
    bool       lp_locked          = false; ///< Recent LP frame succeeded
};

} // namespace gw
