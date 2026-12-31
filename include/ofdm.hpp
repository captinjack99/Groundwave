/**
 * @file ofdm.hpp
 * @brief OFDM Modulator, Demodulator, and Synchronizer
 *
 * All components share the same subcarrier allocation algorithm,
 * same pilot PRNG seed, and same preamble definition.
 * Complex baseband throughout — no legacy real paths.
 *
 * Preamble design:
 *   Defined in the FREQUENCY DOMAIN as known BPSK symbols on all
 *   active subcarriers. TX IFFT's these to get time-domain samples.
 *   RX FFT's the received preamble and divides by the known
 *   frequency-domain reference. Correct by construction.
 */
#pragma once

#include "types.hpp"
#include "fft_engine.hpp"
#include "symbol_mapper.hpp"
#include "mmse_estimator.hpp"
#include "cell_noise.hpp"
#include "integer_cfo.hpp"
#include "phase_tracker.hpp"
#include "sample_rate_offset.hpp"
#include <functional>
#include <memory>

namespace gw {

class PAPRReducer;  // Forward declaration

// =========================================================================
// Subcarrier Allocation — computed identically by TX and RX
// =========================================================================

struct SubcarrierAllocation {
    std::vector<size_t> data_indices;     // FFT bin indices for data (ascending bin)
    std::vector<size_t> pilot_indices;    // FFT bin indices for pilots (ascending bin)
    std::vector<size_t> reserved_indices; // PAPR peak-reduction tones (no data)
    ComplexBuf          pilot_values;     // known BPSK pilot symbols
    size_t              guard_left  = 0;
    size_t              guard_right = 0;

    // --- Run table (see types.hpp) -------------------------------------
    // The active carriers are two contiguous runs separated by the DC null,
    // NOT one block of FFT bins, and the index arrays above are sorted by
    // physical bin — so consecutive entries there can be a whole bandwidth
    // apart in frequency. Anything that reasons about frequency adjacency
    // (interpolation, phase unwrap, correlation distance, smoothing) must
    // walk `runs` in order instead.
    std::vector<CarrierRun> runs;         // ascending frequency
    // pilot_order[k] = position in pilot_indices/pilot_values of the k-th
    // pilot in ASCENDING-FREQUENCY order. runs[r] covers
    // [pilot_begin, pilot_begin + pilot_count) of this array.
    std::vector<size_t>     pilot_order;
    // run_of_bin[bin] = index into `runs`, or -1 for guard / DC / inactive.
    std::vector<int32_t>    run_of_bin;

    size_t dataCount()     const { return data_indices.size(); }
    size_t pilotCount()    const { return pilot_indices.size(); }
    size_t reservedCount() const { return reserved_indices.size(); }
    size_t runCount()      const { return runs.size(); }

    /** Index into `runs` for a physical FFT bin, or -1 when the bin is a
     *  guard, the DC null, or out of range. */
    int runOfBin(size_t bin) const {
        return (bin < run_of_bin.size()) ? run_of_bin[bin] : -1;
    }
};

/** Compute subcarrier allocation from OFDM parameters.
 *  This function is the SINGLE SOURCE OF TRUTH — used by
 *  OFDMModulator, OFDMDemodulator, and preamble generation.
 *  @throws std::invalid_argument if pilot_spacing < 2 (spacing 1 makes every
 *          active carrier a pilot and leaves zero data subcarriers). */
SubcarrierAllocation computeAllocation(const OFDMParams& p);

// =========================================================================
// Transmit level (OFDMParams::normalize_level)
// =========================================================================

/** Reference time-domain RMS of every transmitted section when
 *  OFDMParams::normalize_level is set: 0.1 of full scale, -20 dBFS. */
constexpr float OFDM_REFERENCE_RMS = 0.1f;

/** Scale factors that bring each transmitted section to OFDM_REFERENCE_RMS.
 *  All 1.0 when p.normalize_level is false.
 *
 *  Time-domain RMS over one FFT body is sqrt(sum |X_k|^2) / N (the inverse
 *  FFT is scaled 1/N), so with unit-average-power constellations:
 *    data          sum = n_data + n_pilot * pilot_amp^2  (the pilot boost is
 *                  counted; PAPR reserved tones carry no data and are not)
 *    long preamble sum = n_active  (Zadoff-Chu, |X| = 1 on every active bin)
 *    short block   sum = n_comb * SHORT_COMB_AMPLITUDE^2
 *  and each scale is OFDM_REFERENCE_RMS * N / sqrt(sum). The receiver divides
 *  its preamble reference by long_preamble / data, so its channel estimate is
 *  in the units of the data section (see OFDMDemodulator::processPreamble). */
struct LevelScales {
    float data           = 1.f;
    float long_preamble  = 1.f;
    float short_preamble = 1.f;
};
LevelScales levelScales(const OFDMParams& p, const SubcarrierAllocation& a);

// =========================================================================
// Window-offset search: which runs are combined coherently
// =========================================================================

/** Group index of each run for the receiver's window-offset search. Runs
 *  that sit next to each other in frequency (the split at index 0 and a gap
 *  of a few bins: at most max(2, min(length of the two) / 8) missing carriers
 *  between them) form one group and are matched coherently, so the search
 *  sees them as the single wide band they are. Groups separated by a wider
 *  gap are combined non-coherently: a coherent sum over two bands whose
 *  centers are D bins apart has grating lobes every N / D samples, and at a
 *  fractional delay a neighboring lobe can out-score the true one. Groups are
 *  numbered from 0 in ascending frequency; `runs` must be ascending. */
std::vector<size_t> windowSearchGroups(const std::vector<CarrierRun>& runs);

/** Predicted rms error, in samples, of the window-offset search for these
 *  parameters when the per-pilot SNR is `pilot_snr_db`: N / (2 pi sqrt(snr B2)),
 *  with snr = 2 * 10^(pilot_snr_db / 10) (the two long symbols are averaged),
 *  where B2 is the sum over pilots of the squared distance (in subcarriers) to
 *  the mean pilot frequency of the pilot's own group. The refinement stage
 *  regresses phase against frequency inside each group, so only the within-
 *  group spread counts. Measured against the receiver (tests/run_alloc_test.cpp
 *  window-search section): within a factor of 1.5 for contiguous allocations,
 *  and an upper bound (the search saturates near a sample) for many short
 *  runs. Returns infinity when fewer than 2 pilots or no spread. Throws what
 *  computeAllocation() throws. */
double windowSearchJitterSamples(const OFDMParams& p, double pilot_snr_db);

// =========================================================================
// Short training block: comb tones and their sign rule
// =========================================================================

/** Plateau height at which OFDMSynchronizer::detectShortPreamble() reports a
 *  detection unless the caller passes its own. */
constexpr float kShortTriggerDefault = 0.25f;

/** Nominal amplitude of every comb tone. It is the amplitude that is used
 *  with OFDMParams::normalize_level on, where levelScales() brings the block to
 *  the reference RMS whatever this value is. With normalize_level off the
 *  transmitted amplitude is shortCombAmplitude(). */
constexpr float SHORT_COMB_AMPLITUDE = 1.5f;

/** Comb-tone amplitude that gives the short block the same mean power as the
 *  data symbols when normalize_level is off: sqrt(data_sum / n_comb), with
 *  data_sum = data carriers + pilot carriers x pilot_amp^2 (the sum levelScales
 *  uses) and n_comb the number of comb tones of this plan. The time-domain
 *  mean power of the block is then data_sum / N^2, that of a data symbol with
 *  unit-power cells. Measured about 2.16 on the 2.4 kHz SSB plan and on the
 *  default plan (against the fixed 1.5, which sat 3.2 dB low).
 *  @throws std::invalid_argument when the plan has no comb tone or no data
 *          carrier. */
double shortCombAmplitude(const OFDMParams& p, const SubcarrierAllocation& a);

/** One tone of the short training block's comb. */
struct ShortCombTone {
    int    index;   ///< signed subcarrier index, a multiple of 4
    size_t bin;     ///< physical FFT bin
    int    pos;     ///< comb position m = index / 4
    float  sign;    ///< +1 or -1 (the tone is sign * SHORT_COMB_AMPLITUDE)
};

/** Sign rule of the short block, defined on the comb position m = index / 4
 *  alone, so a tone's sign does not depend on which other tones exist.
 *    e(m) = shortCombProduct(m) in {+1, -1}: a fixed pseudo-random sequence
 *           (an integer hash of m) that is the product of the signs of comb
 *           positions m and m + 1;
 *    s(0) = +1,  s(m + 1) = s(m) e(m)  for m >= 0,
 *                s(m - 1) = s(m) e(m - 1)  for m <= 0,
 *    so s(m) s(m + 1) = e(m) for every m. A tone's sign is s(m) whether or
 *    not the tone at m = 0 (or any other) is present.
 *  The product of the signs of two present tones at positions a < b is
 *  e(a) e(a + 1) ... e(b - 1): across a notch it is the product of the e()
 *  values across the gap. Products are what a receiver correlates, because
 *  they do not depend on the unknown timing (a common phase ramp). */
int shortCombProduct(int m);
int shortCombSign(int m);

/** The comb of the short training block for these parameters, in ascending
 *  frequency: every ACTIVE carrier (inside a run of activeCarrierRuns(p))
 *  whose signed index is a multiple of 4. Index 0 is a tone only when it is
 *  active. Inactive bins (guards, notches, an inactive DC) carry nothing, so
 *  the block is exactly N/4-periodic and its N-point spectrum is exactly
 *  these tones. Throws std::invalid_argument for a bad explicit_runs. */
std::vector<ShortCombTone> shortCombTones(const OFDMParams& p);

// =========================================================================
// Preamble — frequency-domain BPSK known symbols
// =========================================================================

/** Seed of the long-body cover (see preambleCover). */
constexpr uint32_t kPreambleCoverSeed = 0x4C424F44u;

/** The fixed +-1 cover of the long preamble body on active carrier k (ascending
 *  frequency, pilots included): bit 0 of the lowbias32 hash of k. The same
 *  cover is on all K long bodies. A bare Zadoff-Chu body is a chirp, so a
 *  carrier offset of m subcarriers moves its correlation peak by about m N / u
 *  samples; the cover breaks the chirp (the ambiguity function is close to a
 *  thumbtack) and keeps |X| = 1 on every carrier. */
inline int preambleCover(uint32_t k) {
    uint32_t x = k + 0x9E3779B9u;
    x ^= kPreambleCoverSeed;
    x ^= x >> 16; x *= 0x7FEB352Du;
    x ^= x >> 15; x *= 0x846CA68Bu;
    x ^= x >> 16;
    return (x & 1u) ? -1 : 1;
}

/** Seed of the pilot polarity sequence (see pilotPolarity). */
constexpr uint32_t kPilotPolaritySeed = 0x504C5459u;

/** The sign that multiplies pilot k of the payload symbol with index s: bit 0
 *  of a two-round lowbias32 hash of (s, k), +1 or -1. k is the pilot's
 *  position in SubcarrierAllocation::pilot_indices (ascending bin), s counts the
 *  OFDM symbols sent since the last frame start (OFDMModulator::beginFrame,
 *  OFDMDemodulator::beginFrame) or preamble, from 0 on the first symbol after
 *  it. The
 *  transmitted pilot is pilot_values[k] * pilotPolarity(s, k). Without it the
 *  pilots are the same comb in every symbol, which adds up coherently across
 *  the bodies a preamble search correlates and makes payload look like a
 *  preamble. One sign for all pilots of a symbol is not enough: the search
 *  sums its bodies over a grid of phase steps between them, so any sign
 *  pattern across symbols that is close to a tone of that grid (plus-plus-plus,
 *  or alternating) still adds up, and with few bodies that is a large share of
 *  the patterns. A sign per pilot and symbol makes the pilot term of the
 *  correlation a random sum over the pilots in every body. The receiver divides
 *  every pilot by its own reference, so the channel estimates, the phase and
 *  timing readings and the pooled estimate see the channel itself whatever
 *  the signs. The sequence of one pilot has no period inside the 2^32 indices
 *  the counter holds (a frame restarts it at 0 and the longest frame today has
 *  111 symbols); a stream that never restarts it wraps the 32-bit index after
 *  2^32 symbols, which both ends do alike. */
inline int pilotPolarity(uint32_t s, uint32_t k) {
    auto mix = [](uint32_t x) {
        x ^= x >> 16; x *= 0x7FEB352Du;
        x ^= x >> 15; x *= 0x846CA68Bu;
        x ^= x >> 16;
        return x;
    };
    const uint32_t h = mix((s + 0x9E3779B9u) ^ kPilotPolaritySeed);
    return (mix(h ^ (k * 0x85EBCA6Bu + 0xC2B2AE35u)) & 1u) ? -1 : 1;
}

/** Pilots with a signed subcarrier index of at most this magnitude carry +1 in
 *  every symbol (see pilotPolarities): 1, that is within 1.5 subcarrier
 *  spacings of the carrier's own center. */
constexpr int kSteadyPilotMaxIndex = 1;

/** The polarities of all pilots of symbol s of allocation `a`, in the order of
 *  pilot_indices: pilotPolarity(s, k) for k = 0 .. pilotCount() - 1. The
 *  transmitter writes and the receiver divides by exactly these. (Holding the
 *  first and last pilot of every run at +1, which keeps the band-edge skirt of
 *  a rectangular-prefix symbol as low as it was, leaves too few pilots
 *  changing on a small plan: FFT 64 at 12 kHz then showed stage A on 3.5 % of
 *  payload windows and one confirmation in 40000.)
 *
 *  The pilots within kSteadyPilotMaxIndex subcarriers of the carrier's own
 *  index 0 are the exception: they carry +1 in every symbol. On an I/Q route
 *  the router's DC tracker (a notch at 0 Hz with a memory of about two
 *  symbols) removes part of the signal on the subcarriers nearest 0 Hz. With
 *  a constant pilot that is a fixed gain the channel estimate absorbs; with a
 *  sign that changes every symbol it is a new error every symbol, -21 to
 *  -30 dB on those pilots against -48 to -56 dB on the others, which the
 *  channel estimators and the phase tracker spread over the band. At a
 *  carrier offset of 0.3 subcarrier some sign sequences then lost up to 102
 *  of 480 codewords (4096-QAM 9/10, 52 dB, FFT 256), and at 0.5 every one
 *  did, the shipped one with 130 of 480 and no DC present. The rule uses only
 *  the carrier's own layout, so it holds on every route and both ends agree
 *  without knowing where the receiver's 0 Hz is: it covers a carrier centered
 *  on the pair's 0 Hz (the pilots at -1 and +1 beside the DC null) and a
 *  one-sided band that starts at index 1 or ends at -1. A carrier whose
 *  center is elsewhere but whose band lands near the pair's 0 Hz is not
 *  covered. */
void pilotPolarities(const SubcarrierAllocation& a, uint32_t s, std::vector<float>& out);

/** A caller-supplied source of pilot signs. Called with the symbol index s
 *  (the index pilotPolarity would take) and the pilot count; it fills out[k],
 *  +1 or -1 for k = 0 .. out.size() - 1 in the order of pilot_indices, and
 *  replaces pilotPolarities for one modulator or demodulator instance. The
 *  transmitted pilot is pilot_values[k] * out[k]; the receiver divides by the
 *  same product, so its channel estimators and trackers see the channel
 *  whatever the signs. */
using PilotSignSource = std::function<void(uint32_t s, std::vector<float>& out)>;

/** Generate frequency-domain preamble reference: the Zadoff-Chu body times
 *  preambleCover on all active bins, |X| = 1.
 *  Used directly by the demodulator for channel estimation. */
ComplexBuf generatePreambleFreqDomain(const OFDMParams& p);

/** Generate time-domain preamble: short training + long training w/ CP.
 *  This is what gets transmitted.
 *
 *  The short training block is `short_reps` repetitions of an N/4-periodic
 *  comb; OFDMSynchronizer::detectShortPreamble() delay-and-correlates at that
 *  period to acquire the preamble, and the analog front end uses it to settle
 *  the AGC before the long symbols the channel estimate is taken from.
 *  (OFDMSynchronizer::coarseSync() is the cyclic-prefix autocorrelation at
 *  lag N, a different primitive.) */
ComplexBuf generatePreambleTimeDomain(const OFDMParams& p,
                                      size_t short_reps = 10,
                                      size_t long_syms  = 2);

/** As above, but reusing a caller-owned FFT engine of size p.fft_size instead
 *  of constructing one. Preamble generation runs on the real-time TX tick
 *  every preamble_interval_ frames, where an FFT engine construction is a
 *  cost worth avoiding entirely under the FFTW backend. */
ComplexBuf generatePreambleTimeDomain(const OFDMParams& p,
                                      size_t short_reps,
                                      size_t long_syms,
                                      FFTEngine& fft);

// =========================================================================
// OFDMModulator
// =========================================================================

class OFDMModulator {
public:
    explicit OFDMModulator(const OFDMParams& params);
    ~OFDMModulator();

    /** Modulate bits → complex baseband OFDM samples (including CP) */
    size_t modulateBits(const uint8_t* bits, size_t num_bits, ComplexBuf& out);

    /** Modulate pre-mapped symbols → complex baseband.
     *
     *  With OFDMParams::cp_window_taper_pct > 0 the symbols are shaped by
     *  weighted overlap-add (WOLA): each symbol's first W CP samples rise
     *  (raised cosine) while the previous symbol's cyclic postfix, fading out
     *  with the complementary window, is added onto them. Nothing inside the
     *  last cp - W CP samples or the FFT body is touched, so a receiver
     *  whose window opens anywhere in CP[W, cp] sees an exactly cyclic symbol
     *  (no inter-carrier interference), and no symbol boundary dips to zero.
     *
     *  The postfix of the LAST symbol of a call is held by the modulator and
     *  overlap-added onto the start of whatever it emits next
     *  (modulateSymbols or generatePreamble). Outputs are therefore meant to
     *  be transmitted back to back in the order they were generated; reset()
     *  discards a pending postfix. With the taper at 0 (the default) the
     *  output is a plain rectangular-CP symbol stream and no state is kept. */
    size_t modulateSymbols(const ComplexSample* syms, size_t n, ComplexBuf& out);

    /** Generate complete preamble (time domain, ready for TX): the short
     *  block (10 repetitions of N/4), then `long_syms` identical long
     *  symbols (2 to 16; 2 is the classic preamble), each with its own cyclic
     *  prefix. Its length is 10 x N/4 + long_syms x symbolLength(). With CP
     *  windowing on, the preamble takes part in the same overlap-add as the
     *  data symbols (see modulateSymbols). */
    ComplexBuf generatePreamble(size_t long_syms = 2);

    /** Append the padded preamble to `out`: a short part of `short_samples`
     *  samples, then `long_syms` long symbols. The short part is the 10
     *  periods of N/4 of generatePreamble's short block, extended backward by
     *  its own periodic continuation (sample n < 0 of the block equals sample
     *  n mod N/4), so it is N/4-periodic from its first sample and the last
     *  10 x N/4 + long_syms x symbolLength() samples are generatePreamble's.
     *  The pad in front has the short block's level. With CP windowing on, the
     *  overlap-add is generatePreamble's, at the first samples of the pad.
     *  Like generatePreamble() it restarts the pilot polarity sequence.
     *
     *  The unshaped preamble is built on the first call for a given
     *  `long_syms` and kept; later calls allocate nothing when `out` has the
     *  capacity. Throws std::invalid_argument for long_syms of 0 or a
     *  short_samples under 10 x N/4. */
    void appendPreamble(size_t long_syms, size_t short_samples, ComplexBuf& out);

    const OFDMParams&         params()     const { return p_; }
    const SubcarrierAllocation& allocation() const { return alloc_; }
    size_t dataSubcarriers()  const { return alloc_.dataCount(); }
    size_t bitsPerOFDMSymbol() const { return alloc_.dataCount() * bitsPerSymbol(p_.modulation); }
    size_t samplesPerSymbol()  const { return p_.symbolLength(); }

    void reset();

    /** Start a frame: the next symbol is symbol 0 of the pilot polarity
     *  sequence (pilotPolarity). generatePreamble() and reset() do the same;
     *  a receiver calls OFDMDemodulator::beginFrame() at the same place. */
    void beginFrame() { sym_counter_ = 0; }
    /** Index the next symbol will carry in the pilot polarity sequence. */
    uint32_t symbolIndex() const { return sym_counter_; }
    void setSymbolIndex(uint32_t s) { sym_counter_ = s; }

    /** Take the pilot signs of every following symbol from `src` instead of
     *  pilotPolarities, until clearPilotSignSource(). With none set the signs
     *  are today's. The source is per instance; it is not copied by reset(),
     *  beginFrame(), or generatePreamble(). The demodulator that reads this
     *  signal needs a source that gives the same signs. */
    void setPilotSignSource(PilotSignSource src) { sign_source_ = std::move(src); }
    void clearPilotSignSource() { sign_source_ = nullptr; }
    bool hasPilotSignSource() const { return static_cast<bool>(sign_source_); }

    /** Set an optional PAPR reducer (applied after data+pilot placement, before IFFT).
     *  Caller retains ownership — must outlive this modulator. */
    void setPAPRReducer(PAPRReducer* reducer) { papr_ = reducer; }
    PAPRReducer* paprReducer() const { return papr_; }

private:
    OFDMParams          p_;
    SubcarrierAllocation alloc_;
    std::unique_ptr<FFTEngine>    fft_;
    std::unique_ptr<SymbolMapper> mapper_;
    ComplexBuf freq_buf_;
    ComplexBuf time_buf_;
    ComplexBuf pre_raw_;           // appendPreamble's unshaped preamble
    size_t     pre_raw_long_ = 0;  // long symbols in pre_raw_; 0: not built
    std::vector<float> pol_buf_;   // pilot polarities of the symbol being written
    PilotSignSource sign_source_;  // empty: pilotPolarities
    uint32_t   sym_counter_;
    float      data_scale_ = 1.f;   // levelScales().data; 1 unless normalize_level
    PAPRReducer* papr_ = nullptr;  ///< Optional, not owned

    // WOLA CP windowing (empty when the taper is off).
    std::vector<float> w_rise_;     ///< raised-cosine rise, length W; fall = 1 - rise
    ComplexBuf         wola_tail_;  ///< faded postfix still to be overlap-added
    bool               wola_pending_ = false;

    /** Overlap-add the pending postfix onto the first W samples of `blk`
     *  (starting at `base`) after applying the rise there. */
    void applyWolaHead(ComplexBuf& blk, size_t base);
    /** Store the faded cyclic postfix `body[0..W)` of the block just emitted. */
    void storeWolaTail(const ComplexSample* body_start);
};

// =========================================================================
// OFDMDemodulator
// =========================================================================

/** Fine-timing loop settings (OFDMDemodulator::enableFineTiming). */
struct FineTimingConfig {
    /// Loop gain on the residual window error. 0.5 halves the remaining error
    /// per symbol, so the correction is fully queued within a few symbols and
    /// a measurement outlier moves the window by at most half its size.
    float gain      = 0.5f;
    /// Largest window error, in samples, the loop will act on from one
    /// measurement. 0 = the cyclic prefix length: an error beyond the CP means
    /// the window has left the guard interval entirely and re-acquisition, not
    /// a nudge, is the right answer.
    float max_error = 0.0f;
    /// Errors no larger than this, in samples, are left alone (the loop's
    /// partial accumulation is dropped). 0 = act on every error. A receiver
    /// that also runs a sample-rate loop on the same error (SFOResampler::
    /// trackWindow) sets it to a fraction of the CP: the rate loop holds the
    /// window, and whole-sample slips are only a backstop for an excursion
    /// that loop is too slow for. Two loops acting on the same error at once
    /// fight: the slips take away the error the rate loop integrates, and it
    /// was measured settling in thousands of symbols instead of hundreds, or
    /// not at all, at 150 ppm.
    float deadband  = 0.0f;
};

/** Pilot interpolator of the demodulator's linear (non-Wiener) channel
 *  estimation path. */
enum class PilotInterpolation {
    Auto,     ///< chosen per preamble (OFDMDemodulator::chooseInterpolator)
    Linear,   ///< chord between the bracketing pilots
    Cubic,    ///< 4-point Lagrange on the pilots' offsets
};

/** Preamble SNR (dB, as snrEstimate() reads it) below which a frame is
 *  equalized from the pooled estimate, unless the caller passes another value
 *  to OFDMDemodulator::pooledFrameWanted(). A threshold of kPooledEstimateOffDb
 *  or lower turns the pooled estimate off. */
inline constexpr float kPooledEstimateDefaultThresholdDb = 8.0f;
inline constexpr float kPooledEstimateOffDb = -1000.0f;

/** Once the pooled estimate is on it stays on until the preamble SNR is this
 *  far (dB) above the threshold. */
inline constexpr float kPooledEstimateHysteresisDb = 1.0f;

/** poolFrame() gives the frame back to the per-symbol estimate when the
 *  pilots' residual power against the pooled model exceeds this multiple of
 *  the preamble's noise power. A stationary frame at -4.37 dB (mode 48, 1200
 *  frames a plan) exceeded it in 0.42 % of the FFT 64 frames and in none of
 *  the other three plans' (1.3 refused 2.55 %, 1.43 %, 0.50 % of them). */
inline constexpr float kPooledMisfitLimit = 1.5f;

/** poolFrame() also gives the frame back when the delay it finds differs from
 *  the delay of the preamble alone, or the delay of the frame's first half
 *  differs from that of its second half, by more than this many samples
 *  (or 4 standard deviations of the delays' own measurement noise, when that
 *  is larger): the timing moved (a step the window has not followed yet, or
 *  one inside the frame) and one estimate no longer describes the frame,
 *  while the pilots' residual can stay under the misfit limit. At -4.37 dB the
 *  preamble difference stays under 0.7 and the half gap under 0.8 of these
 *  limits on a stationary channel, and a 2 or 4 sample step at the start of a
 *  frame exceeds the preamble limit 2.5 to 16 times (every frame refused, on
 *  FFT 64, FFT 128, and the SSB plan). */
inline constexpr float kPooledDelayStepLimit = 0.25f;
inline constexpr float kPooledHalfGapLimit   = 0.12f;

/** Timing drift of the pooled estimate. A clock error between the two ends
 *  moves the window against the signal by the same amount every symbol: 0.23
 *  sample a symbol at 200 ppm on FFT 1024 with a 128 sample prefix, ten samples
 *  over the 45 symbols between two preambles. poolFrame() fits that drift to
 *  the pilots, looks for it up to kPooledDriftMaxPpm, and turns it out of the
 *  frame when it is more than kPooledDriftSigmas standard deviations of its
 *  own measurement from zero. Below that the frame is taken as it stands, so a
 *  signal without a clock error is equalized as if there were no fit. */
inline constexpr double kPooledDriftMaxPpm = 300.0;
inline constexpr double kPooledDriftSigmas = 3.0;

/** poolFrame() does not begin with an estimate whose delay is farther than this
 *  part of N / pilot spacing from every path the pilots' tracker knows: half of
 *  it is where the pilots take one delay for another. */
inline constexpr double kPooledDelayImageShare = 0.3;

/** What OFDMDemodulator::poolFrame() reports. */
struct PooledFrameInfo {
    float delay_samples = 0.f;   ///< delay ramp divided out of the frame (samples)
    float delay_step    = 0.f;   ///< that delay minus the preamble's own delay (samples)
    float half_gap      = 0.f;   ///< delay of the second half minus the first (samples, absolute)
    float misfit        = 0.f;   ///< pilot residual power / preamble noise power
    float step_limit    = 0.f;   ///< limit applied to delay_step (samples)
    float gap_limit     = 0.f;   ///< limit applied to half_gap (samples)
    float drift         = 0.f;   ///< timing drift turned out of the frame (samples a symbol, positive: the delay grows)
    float drift_sigma   = 0.f;   ///< standard deviation of the drift's measurement (samples a symbol)
    unsigned refused    = 0;     ///< refusal causes: 1 misfit, 2 delay step, 4 half gap, 8 a delay none of the tracker's paths has (0 = accepted)
    size_t symbols      = 0;     ///< symbols pooled
};

/** What OFDMDemodulator::processPreamble() is given a preamble for. */
enum class PreambleUse {
    Acquire,   ///< a new lock: every tracking loop restarts
    Refresh,   ///< a periodic preamble inside a lock that was never lost
};

class OFDMDemodulator {
public:
    explicit OFDMDemodulator(const OFDMParams& params);
    ~OFDMDemodulator();

    /** Demodulate one OFDM symbol → equalized data symbols */
    bool demodulate(const ComplexBuf& samples, ComplexBuf& data_symbols);

    /** Demodulate with soft LLR output (per-subcarrier |H|^2 noise
     *  weighting when per-bin LLR is enabled — the default). Optional:
     *  use_pwl selects the piecewise-linear demap; eq_out receives the
     *  equalized data symbols (e.g. for a constellation display) so the
     *  caller doesn't need a second demodulate() pass — which would
     *  double-advance the CFO derotation NCO and every tracker. */
    bool demodulateSoft(const ComplexBuf& samples, std::vector<float>& llrs,
                        float noise_variance, bool use_pwl = false,
                        ComplexBuf* eq_out = nullptr);

    /** Decision-directed soft demodulation. Runs the standard demodulate
     *  pass to get pilot-based channel estimates + equalized data, then
     *  uses the hard-decoded constellation points at the DATA positions
     *  as additional reference symbols, refines `ch_est_` at the data
     *  bins (confidence-weighted by how close each equalized symbol
     *  sits to its nearest constellation point), re-equalizes, and
     *  emits the refined LLRs.
     *
     *  Typical benefit: ~0.2–0.4 dB at the modcod waterfall cliff for
     *  the cost of one additional bin-divide + soft-demap pass.
     *
     *  NOTE: the refinement is INTRA-symbol only. The data-bin writes do
     *  NOT accumulate across OFDM symbols — the pilot LS path
     *  (estimateChannelFromPilots → interpolateChannel) rewrites every active
     *  bin on the next symbol, so symbol s+1 does not inherit symbol s's
     *  data-corrected channel. (A persistent decision-directed estimate
     *  needs a separate accumulator — that is what PERSISTENT mode below is.)
     *
     *  PERSISTENT mode (setPersistentDD(true)): a separate per-bin accumulator
     *  `dd_persist_` carries the decision-directed correction ACROSS symbols.
     *  Seeded from the preamble channel estimate, IIR-updated each symbol at the
     *  DATA bins from the confidence-weighted DD-LS estimate, and blended with
     *  the per-symbol pilot-interpolated estimate (trusting DD more where
     *  confidence has been consistently high). This lets the data bins track a
     *  slowly time-varying, frequency-selective channel between the sparse
     *  preambles rather than relying on pilot interpolation alone. Default OFF
     *  so the byte-stable intra-symbol path is unchanged. */
    bool demodulateSoftDD(const ComplexBuf& samples,
                           std::vector<float>& llrs,
                           float noise_variance,
                           bool use_pwl,
                           ComplexBuf* eq_out = nullptr);

    /** Enable/disable PERSISTENT (cross-symbol) decision-directed channel
     *  tracking inside demodulateSoftDD. Default OFF. A near-no-op on a static
     *  channel; a win on a slowly time-varying frequency-selective channel. */
    void setPersistentDD(bool on) { persistent_dd_ = on; }
    bool persistentDD() const { return persistent_dd_; }

    /** Take the channel estimate, noise level, carrier offset and window
     *  delay from the long preamble symbols.
     *  @param long_sym_samples  The long preamble symbols (each fft_size+cp
     *                           samples, `long_syms` of them), starting where
     *                           the FFT window of the first one should open
     *                           less its CP.
     *  @param long_syms  How many identical long symbols the block holds
     *                    (2 to 16; the sender's value, default 2). The
     *                    carrier offset is the Moose estimate over the
     *                    long_syms - 1 neighboring pairs, the channel
     *                    estimate and the noise are taken from all of them,
     *                    and the payload starts long_syms symbols in. Fewer
     *                    than 2, or a buffer shorter than long_syms symbols,
     *                    returns false.
     *  @param use  Acquire (default) for a new lock: every tracking loop
     *              restarts. Refresh for a periodic preamble inside a lock
     *              that was never lost: the estimates are re-measured, but
     *              what the loops have learned is kept — the phase PLL's
     *              frequency (and, with the PLL running, the carrier-offset
     *              derotation it is relative to), the measured clock rate and
     *              the fine-timing loop's state.
     *  @param offset_known  The caller has already measured the carrier offset
     *                       and turned the block back by it (an acquisition
     *                       that began with a search): the demodulator takes
     *                       the offset as zero and does not estimate it again,
     *                       since a second estimate from the same samples only
     *                       adds its own noise to a value that is already
     *                       right. Only an Acquire reads it; leave it false
     *                       when nothing has searched for the offset. */
    bool processPreamble(const ComplexBuf& long_sym_samples,
                         PreambleUse use = PreambleUse::Acquire,
                         size_t long_syms = 2,
                         bool offset_known = false);

    float snrEstimate()    const { return snr_db_; }
    float noiseVariance()  const { return noise_var_; }

    /** Per-subcarrier noise variance (fft_size entries; zero on guards and the
     *  DC null), measured from the difference of the two long preamble symbols
     *  once the AGC gain step between them is fitted out (see
     *  combineLongPreamble), and smoothed along frequency INSIDE each run. Nonzero only
     *  after processPreamble() has run.
     *
     *  A single global variance is wrong wherever the noise density is not
     *  flat across the occupied band — the FM-composite case in particular,
     *  where demodulator noise rises with the square of baseband frequency —
     *  so the soft demapper weights each bin with its own variance. The global
     *  value stays available for displays. */
    const SampleBuf& noiseVariancePerBin() const { return noise_bin_; }

    const ComplexBuf& channelEstimate() const { return ch_est_; }
    const SubcarrierAllocation& allocation() const { return alloc_; }

    /** Enable MMSE channel estimation (replaces LS + pilot interpolation) */
    void enableMMSE(const MMSEConfig& cfg = MMSEConfig());

    /** Disable MMSE (revert to LS + pilot interpolation) */
    void disableMMSE();

    /** Check if MMSE is active */
    bool isMMSEEnabled() const { return mmse_ != nullptr; }

    /** With MMSE enabled the Wiener filter is built from the delay profile
     *  each preamble shows (delayProfile()), or from a fixed delay-spread prior
     *  where it showed no path. True (default): the local pilot interpolator
     *  takes its place until the next preamble when it reconstructs the
     *  preamble's own full-band estimate better by 1 dB, and, against a measured
     *  profile, only when the filter misses that estimate by more than the noise
     *  (a channel no path describes, such as the dent a DC tracker leaves
     *  beside 0 Hz). False always takes the filter. Takes effect at the next
     *  processPreamble(). */
    void setWienerAutoSelect(bool on) { wiener_auto_ = on; }
    bool wienerAutoSelect() const { return wiener_auto_; }
    /** True when the Wiener filter is estimating the channel since the last
     *  preamble (always false with MMSE disabled). */
    bool wienerActive() const { return mmse_ != nullptr && wiener_active_; }

    // -----------------------------------------------------------------
    // Sync hardening — feature-flagged, always safe to leave off.
    // -----------------------------------------------------------------

    /** Enable the integer-CFO DIAGNOSTIC: the bin shift of the (fractionally
     *  derotated) first long preamble symbol against the reference, reported
     *  via lastIntegerCFO(). It is never applied, and it cannot be with this
     *  preamble:
     *   - the long symbol is one Zadoff-Chu sequence across the band, and a
     *     ZC shifted by d bins equals the unshifted one times a linear phase
     *     ramp — the signature of a timing offset. A window a few samples
     *     early (the normal acquisition placement) therefore reads as a
     *     large bin shift: measured +12 bins with no carrier offset at all
     *     at FFT 256 with the window cp/2 early;
     *   - the Moose estimate the payload derotation uses is modulo
     *     N/symbol_length subcarriers, so an offset of d whole bins leaves a
     *     spurious fraction d·cp/N in it, and a circular spectrum shift does
     *     not undo the carrier phase an offset advances across each CP.
     *  Applied as a circular shift it took a CFO-free stream from -136 dB to
     *  +11 dB EVM and left whole-bin offsets at -13 to -1 dB. Offsets beyond
     *  ±N/(2·symbol_length) subcarriers need a coarse estimate from the
     *  short training block (detectShortPreamble() measures ±2 subcarriers)
     *  taken before acquisition; that is not implemented. Off by default. */
    void enableIntegerCFO(size_t max_bin_shift = 16);
    void disableIntegerCFO();

    /** Enable per-symbol residual phase PLL on equalized pilots. */
    void enablePhaseTracker(const PhaseTrackerConfig& cfg = PhaseTrackerConfig());
    void disablePhaseTracker();

    /** Enable sample-rate offset (clock drift) tracking via pilot phase slope. */
    void enableSROTracking(const SROConfig& cfg = SROConfig());
    void disableSROTracking();

    // -----------------------------------------------------------------
    // Fine timing — always measured, optionally closed into a loop.
    // -----------------------------------------------------------------

    /** Close the fine-timing loop. The window position measured from the
     *  pilot phase slope is compared with the CP-center set point
     *  (windowOffsetSamples() = windowDelaySamples() − windowTargetSamples()),
     *  and the integer part of the filtered error is offered to the caller via
     *  takeTimingCorrection() so it can move its sample pointer and keep the
     *  FFT window at the middle of the CP. Measurement happens whether or not
     *  the loop is enabled; only the correction output is gated. */
    void enableFineTiming(const FineTimingConfig& cfg = FineTimingConfig());
    void disableFineTiming();
    bool fineTimingEnabled() const { return fine_timing_; }

    /** Test seam: false turns off the guards that keep a NaN window reading
     *  out of the fine-timing loop (process-wide, on by default). Only a
     *  test that needs a stalled receiver turns it off. */
    static void setTimingGuardForTest(bool on);

    /** Delay, in samples, between the start of the FFT window and the
     *  channel's arrival, measured from the last demodulated symbol's pilot
     *  phase slope. Positive = the window opens EARLY (the channel appears
     *  delayed). Valid over the whole cyclic prefix, not just the
     *  ±N/(2·pilot_spacing) a bare phase regression can unwrap. */
    float windowDelaySamples() const { return window_delay_; }

    /** Tracking readings that stepped more than windowJumpLimit() from the
     *  delay held, and how many of those were confirmed and followed. */
    uint64_t windowJumpsSeen() const { return window_jumps_seen_; }
    uint64_t windowJumpsAccepted() const { return window_jumps_accepted_; }

    /** The window position the timing loops hold: the middle of the cyclic
     *  prefix. That is the point with the most margin in both directions — a
     *  window that drifts EARLY of it still has half a CP of guard against the
     *  channel's delay spread, and one that drifts LATE still has half a CP
     *  before it starts eating the previous symbol. Driving the measured
     *  position to zero instead would park the window exactly on the symbol
     *  body with no margin at all, so every sub-sample wobble of the clock
     *  recovery crosses into inter-symbol interference.
     *
     *  windowDelaySamples() is the delay of one path. When the last preambles
     *  showed others so far from it that they would come within an eighth of
     *  the prefix of its ends, or fall outside, the point is moved by as much
     *  as brings them back in (profileCenterSamples()). */
    float windowTargetSamples() const {
        return 0.5f * static_cast<float>(p_.cpLength()) - prof_center_;
    }

    /** The point of the channel held at the middle of the prefix, in samples
     *  after the path windowDelaySamples() follows; 0 for a channel whose paths
     *  all lie well inside the prefix with that path at its middle. */
    float profileCenterSamples() const { return prof_center_; }
    /** The delay profile the Wiener filter is built from, delays against
     *  windowDelaySamples(). No paths before the first preamble or without MMSE. */
    const DelayProfile& delayProfile() const { return prof_; }

    /** Window position error: the measurement minus the set point above. This
     *  is what the timing loops drive to zero. */
    float windowOffsetSamples() const {
        return window_delay_ - windowTargetSamples();
    }

    /** windowOffsetSamples() smoothed over the last few symbols (the SRO
     *  tracker's EMA, SROConfig::ema_alpha); the unsmoothed value when SRO
     *  tracking is off. */
    float smoothedWindowOffsetSamples() const;

    /** Window position at the last preamble, for diagnostics. */
    float windowAtPreambleSamples() const { return window_ref_; }

    /** Integer window correction the caller should apply before the next
     *  symbol: positive = advance the read pointer by that many samples (drop
     *  them), negative = retard it. Reading CONSUMES the value and applies
     *  notifyWindowShift() for it, so the caller only has to move its pointer.
     *  Always 0 unless fine timing is enabled. */
    int takeTimingCorrection();

    // ---- The pilots' tracker ----------------------------------------------
    /** What refreshFromPilots() found. */
    struct PilotRefresh {
        bool   ok = false;
        double noise = 0.0, signal = 0.0;   ///< a data cell's units
        double offset_hz = 0.0, offset_sigma = 0.0;   ///< of this frame's symbols; the error counts what a fade turns
        double offset_age = 0.0;            ///< symbols from their middle to the middle of the last symbol
        size_t offset_pairs = 0;            ///< neighbors it was read from; 0: not read
        double drift = 0.0;                 ///< samples a symbol
        size_t paths = 0;
        bool   open = false;                ///< the paths do not suit the power on the data carriers: others are searched for
    };
    /** Standard deviation, Hz, of the offset read over `pairs` neighboring
     *  symbols from the turning of a fading channel alone. */
    double fadeTurnHz(size_t pairs) const;
    /** The tracker knows the channel: it has seen the signal above the noise,
     *  and not lost sight of it for longer than a fade lasts. */
    bool pilotsHold() const { return pr_unseen_ < 4 && pilotHold({}).ok; }
    /** Keep every symbol's pilots so that refreshFromPilots() can take noise,
     *  delay profile, offset, and the pooled estimate's start from them. Off
     *  by default; nothing changes while it is off. Starts from nothing. */
    void setPilotTracking(bool on) {
        pr_unseen_ = 0; pr_fade_ = 0.0; pr_fade_err_ = -1.0;
        pr_on_ = on; pr_rows_ = pr_kept_ = 0; pr_t_ = 0.0; pr_shift_ = 0;
        pr_drift_ = pr_dvar_ = pr_rvar_ = 0.0; pr_drift_have_ = false; pr_open_ = false; pr_tries_ = 0;
        pr_noise_ = pr_noise_w_ = pr_signal_ = pr_fine_ = pr_read_ = 0.0;
        pr_h_.clear(); pr_time_.clear(); pr_sh_.clear(); pr_kn_.clear();
        pr_known_.clear(); pr_known_i_ = 0; pr_known_now_ = pr_known_step_ = 0.0;
    }
    /** The paths taken last do not suit what was received: the window stays
     *  where it is until others do, and where it stands says nothing about the
     *  clock. */
    bool windowHeld() const { return pr_open_; }
    /** `decodes`: codewords decode on the paths known, so none are searched for
     *  that the pilots alone cannot tell. */
    PilotRefresh refreshFromPilots(bool decodes = false);
    // A start without a preamble: the pilots of the first symbols of a stream
    // whose place, offset, and pilot signs are known take the place of
    // processPreamble(Acquire). beginPilotStart(), beginFrame() before each
    // frame, pilotStartSymbol() for each symbol, passTime() for what lies
    // between two frames, then endPilotStart(). After it demodulate() is
    // called from the first of these symbols on, with setPilotTracking() and
    // setCellNoise() left as they are.
    /** Symbols a start wants. Twice the usual where delays inside the prefix
     *  look alike on the pilot grid: few pilots tell them apart there. */
    static size_t pilotStartSymbols(const OFDMParams& p) {
        return p.cpLength() * std::max<size_t>(p.pilot_spacing, 1) > p.fft_size ? 128 : 64;
    }
    /** Forget everything and take pilots only. `near`: where the paths lie, if
     *  the same symbols have been read before, against the window they are read
     *  with now. */
    void beginPilotStart(std::vector<double> near = {});
    /** Keep the pilots of one symbol (prefix and body). False: too short. */
    bool pilotStartSymbol(const ComplexBuf& samples);
    /** Channel, noise, delay profile, window delay, and drift from the symbols
     *  kept, as of the start of the first one. Not ok: no signal was found in
     *  them, and nothing is known. offset_hz is what was left on them; it is
     *  not turned out here. */
    PilotRefresh endPilotStart();
    /** The channel estimate a frame's pooled one starts from counts as this
     *  many symbols whose every carrier is known; 0: there is none. */
    size_t startWeight() const { return pre_k_; }
    /** Noise variance of every carrier from the data cells (CellNoise), which
     *  then also weighs the pilots in refreshFromPilots(), in the Wiener filter,
     *  in the pooled estimate, and in the phase loop. */
    void setCellNoise(bool on) { cn_on_ = on; cn_ = CellNoise(); cn_bin_.clear(); cn_w_.clear(); cn_wp_.clear(); pr_own_.clear(); }
    /** `cells` are a frame of equalized cells, `h2` the channel power of each
     *  (0: marked), `points` the constellation sent. Updates the noise of the
     *  carriers and writes each cell's own into `nv`. What the channel estimate
     *  is wrong by on a carrier for the whole frame is taken out of `cells`. */
    void refineCellNoise(ComplexBuf& cells, const std::vector<float>& h2, const ComplexBuf& points, std::vector<float>& nv);
    /** `symbols` symbol durations pass without a demodulate() call. */
    void passTime(double symbols) { pr_t_ += symbols; if (pr_drift_have_) window_delay_ += static_cast<float>(symbols * pr_drift_); }
    /** processPreamble(Refresh) is about to read long symbols whose middle is
     *  `symbols` symbol durations on. The clock has moved every path alike by
     *  then: unsaid, the profile takes the step for paths that have moved, and
     *  keeps the old ones beside the new. */
    void preambleAhead(double symbols, const double* known) {
        if (!pr_drift_have_) return;
        window_delay_ += static_cast<float>(symbols * pr_drift_ + (known ? *known - pr_known_now_ : 0.0));
        if (known) pr_known_now_ = *known;
    }
    /** The same for a preamble that processPreamble() has read: the window delay
     *  is the preamble's own by now, as of the middle of its long symbols,
     *  `since` symbol durations before the place demodulate() steps on from.
     *  `known` is what setKnownDelays() gives, at that middle. */
    void preambleRead(double symbols, double since, const double* known) {
        pr_t_ += symbols;
        if (pr_drift_have_) window_delay_ += static_cast<float>(since * pr_drift_);
        if (known) pr_known_now_ = *known;
    }
    /** The clock has jumped, or was read wrong: the delay from now on is
     *  `delay` later than held and grows by `drift` a symbol more, and nothing
     *  before now speaks for either. */
    void clockJump(double delay, double drift) {
        window_delay_ += static_cast<float>(delay); pr_drift_ += drift;
        pr_rows_ = pr_kept_ = 0;
        pr_dvar_ = std::max(pr_dvar_, 0.01);
        pr_rvar_ = std::max(pr_rvar_, std::pow(20e-6 * static_cast<double>(p_.symbolLength()), 2.0));
    }
    /** Delay the sample-rate correction itself puts on the coming symbols, in
     *  samples since any fixed point, one a demodulate() call: with it the
     *  drift that is estimated is the clock's alone and stays as it is while
     *  the correction's loop moves. */
    void setKnownDelays(std::vector<double> d) { pr_known_ = std::move(d); pr_known_i_ = 0; }

    /** What the pilots of the coming symbols are held against. */
    struct PilotHold {
        bool   ok = false;
        double noise = 0.0, signal = 0.0;    ///< of a pilot over its reference
        double pilot_power = 1.0;            ///< of a pilot, a data cell being 1
        double delay = 0.0, drift = 0.0;     ///< of the reference path now, and samples a symbol
        double delay_var = 0.0, drift_var = 0.0;
        double strongest = 0.0;              ///< delay of the strongest path over the reference path
        double alias = 0.0;                  ///< delays this far apart look the same on the pilot grid
        std::vector<double> paths;           ///< delays over the reference path
        std::vector<double> known;           ///< delay the sample-rate correction puts on each coming symbol
        std::vector<double> f;               ///< the pilots' frequencies, ascending
        std::vector<double> power;           ///< of each pilot over its reference, its noise with it, where last read
        std::vector<double> amp;             ///< root of each pilot's weight by its noise, mean square 1; empty: all alike
    };
    PilotHold pilotHold(const std::vector<double>& known) const;
    /** How the receiver cuts a symbol's body out of the signal. Cut hard at both
     *  ends, a strong signal beside the band (RDS under a subcarrier at 61 kHz)
     *  leaks into every carrier, falling only 6 dB for each doubling of the
     *  distance. With a soft edge the last quarter of the prefix ahead of the
     *  window fades in as the end of the body, its copy, fades out, and the leak
     *  falls much faster. That quarter has to be clear of the symbol before: under
     *  an echo of more than about a third of the prefix it is not, and the hard cut
     *  is the better one. The receiver starts with the hard cut. A preamble's
     *  symbols, which are identical, are taken both ways, and so is a pair of
     *  symbols every kEdgeEvery; the cut changes when they agree better in the
     *  other one. */
    bool softEdge() const { return edge_on_; }
    /** Samples ahead of the body that the cut in use takes; 0 for the hard one. */
    size_t edgeLength() const { return edge_on_ ? edge_w_.size() : 0; }
    /** Pilots over their reference, in the order of PilotHold::f, of `body`:
     *  edgeLength() samples ahead of it, then its N; the phase common to all is
     *  any. */
    void pilotsAt(const ComplexBuf& body, const std::vector<float>& signs, std::complex<double>* h);
    /** The N samples that the pilots with these signs make at `delay`, each
     *  by the square of its weight in `amp` (PilotHold::amp). */
    void pilotWave(const std::vector<float>& signs, const std::vector<double>& amp, double delay, ComplexBuf& out);
    /** The frame just demodulated is not to be read: its pilots carry signs
     *  other than the ones they were taken for. */
    void passOverPilots() { pr_rows_ = std::min(pr_rows_, pr_kept_); ++pr_unseen_; }
    /** Forget the last `n` symbols kept for refreshFromPilots(). */
    void dropPilotRows(size_t n);

    /** Tell the demodulator that the caller has moved its read pointer by
     *  `samples` (positive = advanced, the same sign takeTimingCorrection()
     *  uses). Call this for any window move the demodulator did not ask for —
     *  in particular the ±1-sample nudges from OFDMSynchronizer::trackTiming.
     *
     *  Moving the window rotates the channel by a phase ramp of one full turn
     *  per fft_size/samples carriers, which at the band edges is most of a
     *  radian for a single sample. The per-symbol pilot IIR carries the OLD
     *  ramp, so blending the new measurement into it costs a symbol or two of
     *  badly wrong estimate at exactly the carriers with the least margin.
     *  Rotating the IIR memory by the known shift removes that transient
     *  instead of waiting it out. */
    void notifyWindowShift(int samples);

    /** The caller has moved the window by an amount the demodulator was not
     *  told (a realignment onto a periodic preamble): the next refresh
     *  searches the acquisition range for the window delay, not the span
     *  around where tracking had the window. */
    void widenNextRefresh() { refresh_wide_ = true; edge_have_ = false; }
    /** Such a move has been made and no preamble read since. */
    bool wideRefreshDue() const { return refresh_wide_; }

    // ---- Pooled per-frame channel estimate (low SNR) -----------------------

    /** Whether the next frame should be equalized with poolFrame(): true while
     *  the measured SNR of the last preamble is below `threshold_db` (once on,
     *  it stays on until the SNR is kPooledEstimateHysteresisDb above it) and
     *  a preamble has been taken, and poolFrame() has not refused a frame as
     *  moving since that preamble. A threshold of kPooledEstimateOffDb or lower
     *  never pools. Call once per frame. */
    bool pooledFrameWanted(float threshold_db = kPooledEstimateDefaultThresholdDb);

    /** Keep the spectrum of the next `symbols` demodulate() calls (and what
     *  poolFrame() needs besides) so the frame can be equalized again from one
     *  estimate. Demodulation itself is unchanged. `since_preamble` is the
     *  time from the middle of the last preamble's long symbols to the start
     *  of the frame, in symbols; negative: counted from the symbols
     *  demodulated since that preamble. */
    void beginFrameCapture(size_t symbols, double since_preamble = -1.0);

    /** Drop the captured symbols and stop capturing. */
    void endFrameCapture();

    /** Equalize the captured frame from one channel estimate. The estimate
     *  pools the last preamble's K bodies and every pilot of the frame, each
     *  symbol turned back by its own common phase (the loops' reading, then
     *  re-measured against the pooled estimate twice and smoothed over +-3
     *  symbols by a line fit); the delay ramp is found by maximum likelihood
     *  over the pooled observations and removed, and the remaining gain is a
     *  weighted line in frequency over +-1 pilot spacing. A wider window or a
     *  constant gain leaves the ripple of an echo in the estimate (a 0.3 echo
     *  at 3 samples, 64-QAM 2/3, 14 dB: 38 % of codewords lost with a +-2
     *  spacing line, 11 % with +-1, 23 % per symbol). A single frame-wide
     *  estimate is only right while the channel holds still, so the fit is
     *  checked: info->misfit is the pilots' residual power against the
     *  preamble's noise power (about 1 when the pooled model explains the
     *  pilots), and the call returns false, leaving `cells` alone, when it
     *  exceeds kPooledMisfitLimit or when nothing was captured. A clock error
     *  is not a moving channel: the steady drift it gives the delay is fitted
     *  first and turned out of every symbol (kPooledDriftMaxPpm). The window
     *  must not move between the captured symbols and the preamble except
     *  through notifyWindowShift().
     *  cells and cell_nv receive symbols x dataCount() entries, in the order
     *  demodulate() returns them; cell_nv is the noise variance of each cell
     *  after equalization. The loops inside demodulate() (phase, timing, clock
     *  rate) have already run on the same symbols; poolFrame() does not touch
     *  them. */
    bool poolFrame(ComplexBuf& cells, std::vector<float>& cell_nv,
                   PooledFrameInfo* info = nullptr);

    /** Last-detected integer CFO in subcarrier bins (signed). */
    int  lastIntegerCFO() const { return last_int_cfo_; }

    /** Normalized FFT-window POSITION from the pilot phase slope
     *  (−δ/N² × 1e6, δ in samples). This is the error signal the SFO
     *  resampler's PI loop consumes; it goes to ~0 once that loop is locked
     *  regardless of the real clock offset. It is NOT a clock rate. */
    float timingSlopeNorm() const;

    /** Deprecated spelling of timingSlopeNorm(), kept so the SFO loop call
     *  sites keep compiling. The value is a window position, not a rate —
     *  use clockRatePpm() for the sample-rate offset. */
    float clockPpm() const { return timingSlopeNorm(); }

    /** Sample-rate offset in TRUE parts per million, from the drift of the
     *  window position across consecutive symbols (0 if SRO tracking is
     *  disabled). This is the number a "clock ppm" display wants. */
    float clockRatePpm() const;

    /** Current PLL phase accumulator (radians). */
    float trackedPhaseRad() const;
    /** Residual carrier offset the phase PLL is tracking on top of the
     *  preamble derotation, in Hz (0 without a PLL). */
    float trackedFreqHz() const;
    /** Carrier-frequency offset estimated from the long preamble (Moose,
     *  unambiguous over ±N/(2·symbol_length) subcarriers) and applied as a
     *  baseband derotation, in Hz (0 until processPreamble runs, and while the
     *  measurement is within three standard deviations of its own noise of
     *  zero, or of the derotation already in force on a Refresh). */
    float fractionalCFOHz() const {
        return cfo_rad_per_sample_ * static_cast<float>(p_.sample_rate)
               / 6.283185307179586f;
    }

    /** Enable/disable per-subcarrier LLR noise weighting (default ON). When
     *  off, the demapper gets a single scalar noise variance for all bins
     *  (legacy behavior) — mainly for A/B comparison and diagnostics. */
    void setPerBinLLRWeighting(bool on) { per_bin_llr_ = on; }
    bool perBinLLRWeighting() const { return per_bin_llr_; }

    /** Pilot interpolation on the linear (non-Wiener) path. Auto (default)
     *  picks linear or cubic at every preamble by which one reconstructs
     *  that preamble's full-band estimate better; Linear and Cubic force
     *  one, for A/B comparison and diagnostics. Takes effect at the next
     *  processPreamble(). */
    void setPilotInterpolation(PilotInterpolation m) { pilot_interp_mode_ = m; }
    PilotInterpolation pilotInterpolation() const { return pilot_interp_mode_; }
    /** The interpolator in use since the last preamble (true = cubic). */
    bool cubicInterpolationActive() const { return cubic_interp_; }

    void reset();

    /** Start a frame: the next symbol demodulate() is given is symbol 0 of the
     *  pilot polarity sequence (pilotPolarity), as the transmitter's
     *  OFDMModulator::beginFrame() makes it. processPreamble() and reset() do
     *  the same. A receiver that drops or skips a symbol of a frame without
     *  calling demodulate() on it has to move the index with setSymbolIndex(). */
    void beginFrame() { sym_index_ = 0; }
    /** The symbol the next demodulate() call is given holds a discontinuity the
     *  caller knows about (a step of the carrier correction, made while the
     *  symbol was on the air, with the front end's filter smearing it): its
     *  pilots are not the channel. That symbol is equalized with the estimate
     *  the previous symbol left (no pilot smoothing, Wiener, phase loop,
     *  timing loop, or pooled estimate takes anything from it; the phase loop
     *  coasts), and discontinuityNoiseVariance() reports how far its pilots
     *  are from that estimate, which is the noise the symbol's data cells
     *  carry. The symbols after it are demodulated as usual, from the state
     *  the symbols before it left. Consumed by the next demodulate() call. */
    void markDiscontinuity() { disc_pending_ = true; }
    /** The caller has turned every sample from the next symbol on by
     *  e^{j 2 pi delta_hz n / fs} (a drift retune that removed a residual
     *  carrier offset). The pilots' steady rotation, which the Wiener
     *  estimator sums over about a hundred symbols, belonged to the offset the
     *  retune removed: left in, it keeps rotating the pilot state the wrong
     *  way for tens of symbols, so the sums are dropped and start again. A
     *  step of zero changes nothing. */
    void notifyRetune(double delta_hz);
    /** Noise variance, in the units of noiseVariancePerBin(), that the symbol
     *  the last demodulate() call took holds because it was marked with
     *  markDiscontinuity(): the mean squared distance of its pilots from the
     *  held estimate. 0 for a symbol that was not marked. A caller takes the
     *  larger of this and the per-bin noise for that symbol's cells. */
    float discontinuityNoiseVariance() const { return disc_nv_; }
    /** The next symbol is not to be learned from: a judgment of the caller on
     *  that symbol (previewSymbol()), for example a dropout. It is equalized
     *  with the estimate the earlier symbols left; no channel estimate, window
     *  or timing measurement, clock-rate estimate, decision-directed update, or
     *  pooled estimate takes anything from it, and the phase loop coasts.
     *  Unlike markDiscontinuity(), its cells' noise variance is not raised
     *  (discontinuityNoiseVariance() stays 0) and the symbol after it is
     *  blended into the pilot smoothing as usual. It still counts as a symbol
     *  (symbolIndex(), lastPilotValues()). A symbol also marked with
     *  markDiscontinuity() is treated as marked. Consumed by the next
     *  demodulate() call. */
    void holdNextSymbol() { hold_pending_ = true; }
    /** The channel estimate no longer describes the channel, for a reason the
     *  caller knows (the signal was away, or its level or timing was wrong):
     *  the next symbol that is not held starts the pilot smoothing and the
     *  channel estimate over from its own pilots, and the pooled gain is
     *  dropped, so previews use the preamble's estimate until a frame has been
     *  pooled again. Unlike markDiscontinuity(), no symbol's noise variance is
     *  raised and every symbol is learned from. */
    void restartEstimate() { disc_restart_ = true; pool_h_.clear(); }
    /** Look at the next symbol without demodulating it: `cells` receives its
     *  data carriers over the estimate as it stands, turned back by the common
     *  phase of this symbol's own pilots, and `cell_nv` the noise variance of
     *  each cell (the per-bin noise over |H|^2). While a frame is being
     *  captured for poolFrame(), the estimate is the last pooled one, or the
     *  preamble's when there is none: poolFrame() returning false drops it, and
     *  so does a preamble when the frame before it was not pooled. Otherwise it
     *  is the per-symbol estimate. Changes nothing: the demodulate() call that
     *  follows takes the same samples as the same symbol. False, with the
     *  outputs untouched, when `samples` is shorter than a symbol. */
    bool previewSymbol(const ComplexBuf& samples, ComplexBuf& cells,
                       std::vector<float>& cell_nv);
    /** Index the next demodulate() call is taken to have in the sequence. */
    uint32_t symbolIndex() const { return sym_index_; }
    void setSymbolIndex(uint32_t s) { sym_index_ = s; }

    /** Take the pilot signs of every following symbol from `src` instead of
     *  pilotPolarities, until clearPilotSignSource(). With none set the signs
     *  are today's. The source is per instance; reset() and
     *  processPreamble() keep it. */
    void setPilotSignSource(PilotSignSource src) { sign_source_ = std::move(src); }
    void clearPilotSignSource() { sign_source_ = nullptr; }
    bool hasPilotSignSource() const { return static_cast<bool>(sign_source_); }
    /** The received value at every pilot bin (position k of pilot_indices) in
     *  the last demodulate() call, as the FFT gives it: before the channel
     *  estimate divides it and before the pilot's value and sign come off.
     *  Empty before the first call. */
    const ComplexBuf& lastPilotValues() const { return last_pilot_values_; }

private:
    /** LS at the pilot bins plus the time-direction IIR into pilot_ls_prev_. */
    void updatePilotLS(const ComplexBuf& freq);
    void estimateChannelFromPilots(const ComplexBuf& freq);

    /** Reconstruct the channel at every active carrier from the (temporally
     *  smoothed) pilot LS estimates.
     *
     *  A straight complex chord between pilots cannot follow a phase ramp
     *  steeper than π per pilot gap, and the FFT window sitting anywhere
     *  inside the CP produces exactly such a ramp: H(f) = e^{-j2πfδ/N} rotates
     *  2π·spacing·δ/N per gap, which for the shipped 8-bin grid exceeds π at
     *  δ = N/16 — a few samples into a CP tens of samples long. So the common
     *  group delay δ is measured first (estimateWindowOffset) and divided out;
     *  what remains is the channel's own delay spread, and it is interpolated
     *  WITHIN EACH RUN, in ascending-frequency order, before the ramp is put
     *  back — linearly or by 4-point Lagrange (cubic) on the pilots' actual
     *  offsets, whichever chooseInterpolator() picked at the last preamble.
     *  Pilots sit on the first and last carrier of every run, so no carrier
     *  needs extrapolating past a band edge. */
    void interpolateChannel(float delay_samples);

    /** The interpolation behind interpolateChannel(): `pilots` indexed like
     *  alloc_.pilot_indices, result written to `out` on every active bin. */
    void interpolateRuns(const ComplexBuf& pilots, float delay_samples,
                         bool cubic, ComplexBuf& out) const;

    /** True when cubic interpolation reconstructs the current preamble
     *  estimate (ch_est_, measured on every active carrier) from its pilot
     *  bins with less error than linear interpolation. The error contains
     *  both the interpolation error on this channel's delay spread and the
     *  pilot noise each interpolator carries through, so a flat channel in
     *  noise keeps the linear chord and a multipath channel gets the cubic.
     *  On a noiseless two-ray channel (echo -6 dB) at FFT 256 / 19.2 kHz the
     *  cubic takes payload EVM from -26.5 to -42.7 dB at a 4-sample echo and
     *  from -17.6 to -23.7 dB at 8 samples. */
    bool chooseInterpolator(float delay_samples) const;

    /** Delay, in samples, between the FFT window start and the channel, from
     *  the pilot estimates in `pilot_ls_prev_`. Coarse stage: maximize
     *  |Σ_p H_p·e^{+j2πf_p τ/N}| over integer τ in [lo, hi) — a search rather
     *  than a regression, because a regression cannot unwrap past
     *  ±N/(2·pilot_spacing). Fine stage: derotate by the coarse peak and take
     *  the per-run phase regression, which is then unambiguous.
     *
     *  A uniform pilot grid of spacing S aliases with period N/S, so the
     *  search span must not exceed that. windowSearchRange() picks it: a span
     *  centered on the previous measurement while tracking — which is how the
     *  loop follows a window that has drifted negative or past the CP without
     *  ever exceeding the grid's unambiguous width. Acquisition does not use
     *  the pilot grid at all (see acquireWindowOffset). */
    float estimateWindowOffset(int lo, int hi) const;
    void  windowSearchRange(bool acquire, int& lo, int& hi) const;

    /** The tracking measurement, accepted or held: runs estimateWindowOffset()
     *  over the tracking range and returns it, except that a reading more than
     *  windowJumpLimit() samples from the current delay is held back (the
     *  current delay is returned) until the same reading has come on
     *  kWindowJumpConfirm symbols in a row, or on kWindowEvidenceReadings
     *  symbols in a row when the match at the held delay has also fallen
     *  below kWindowDeadFraction of the running mean match and the new
     *  reading's match is at least kWindowAliveFraction of it (a real step,
     *  not a hop of the pilot grid). A window moves a fraction of a
     *  sample a symbol (a deliberate slip arrives through notifyWindowShift),
     *  so a single-symbol step of that size is the pilot grid's aliases or
     *  noise at a flat metric, not the channel. */
    float trackWindowDelay();

    /** Measure the paths of the channel from the preamble's estimate in ch_est_
     *  and bring prof_ up to date. `moved` is how far window_delay_ has moved
     *  against the reference prof_ was held in; with `keep` the paths seen at
     *  earlier preambles stay, with a weight that fades. */
    void  measureDelayProfile(double moved, bool keep);
    /** What follows from prof_: the window's set point, and the paths the
     *  tracking follows together. */
    void  applyDelayProfile();
    /** trackWindowDelay() for a channel of several paths: the shift of the
     *  whole group, which does not change when one path overtakes another. */
    float trackProfileDelay();
    /** The shift of the group against `held` in one set of pilots (in the order
     *  of the allocation), counted from `zero`, the shift a group that stands
     *  still reads; false when the group explains too little of them. */
    bool  groupShift(const ComplexBuf& pilots, double held, double zero, double& shift);
    /** Whether one path at `delay` accounts for pilot_ls_prev_ but for noise. */
    bool  onePathAt(double delay) const;
    int   windowJumpLimit() const;

    /** Acquisition-time window delay, from the preamble channel estimate in
     *  ch_est_. The long preamble is known on EVERY active carrier, so its
     *  impulse response (one IFFT of the phase-normalized estimate) is
     *  unambiguous over the whole FFT length — unlike the pilot grid, whose
     *  alias at N/S equals the CP at FFT 1024 / 8-bin spacing and made a
     *  window at the CP's first sample read as delay 0 (+36 dB EVM). The
     *  coarse delay is the impulse-response peak inside [lo, hi); the pilot
     *  regression then refines the fraction exactly as in tracking. */
    float acquireWindowOffset(int lo, int hi);

    /** Fine stage shared by acquisition and tracking: derotate the pilots by
     *  the integer delay `coarse_tau` and return coarse_tau plus the per-run
     *  phase-regression fraction (clamped to ±1 sample). */
    float refineWindowOffset(int coarse_tau) const;

    /** Build a per-data-subcarrier noise-variance vector for soft demapping.
     *  Two effects are folded in: the per-carrier noise shape measured from
     *  the preamble (noise_bin_, normalized so its active-bin mean is 1, so
     *  the caller's absolute level is preserved), and ZF noise enhancement —
     *  after equalization the effective noise on bin k is scaled by
     *  1/|H(k)|^2. Faded or noisy bins → de-weighted LLRs. On a flat channel
     *  with flat noise this reduces exactly to the scalar case. */
    void buildDataBinNoise(float noise_variance, size_t n,
                           std::vector<float>& nv) const;

    OFDMParams           p_;
    SubcarrierAllocation alloc_;
    ComplexBuf           preamble_freq_ref_; // known frequency-domain preamble
                                             // (times level_ratio_ when normalizing)
    // Long-preamble scale / data scale (levelScales); 1 unless
    // p_.normalize_level. The preamble reference is multiplied by it so the
    // channel estimate comes out in the data section's units, and the noise
    // measured against that reference is brought back to the data section's
    // units by its square.
    float                level_ratio_ = 1.f;
    std::unique_ptr<FFTEngine>    fft_;
    std::unique_ptr<SymbolMapper> mapper_;

    // Channel state
    ComplexBuf ch_est_;
    SampleBuf  ch_mag_;
    float      snr_db_;
    float      noise_var_;
    SampleBuf  noise_bin_;              ///< per-bin noise variance (0 = inactive)
    float      noise_bin_mean_ = 0.f;   ///< active-bin mean of noise_bin_
    // Per-pilot smoothed LS estimate, kept SEPARATE from ch_est_ so the
    // temporal IIR smooths against the previous pilot LS rather than the
    // reconstructed estimate (which is rewritten every symbol). Seeded from
    // the preamble estimate UNCONDITIONALLY in processPreamble: the preamble
    // is the best channel measurement the receiver ever has (two full
    // training symbols on every active carrier), and starting the IIR at
    // (1,0) instead threw it away and spent several symbols crawling back —
    // the first data symbol after every preamble came out ~32 % high in
    // amplitude and around -10 dB EVM. On a static channel the per-symbol
    // pilot LS equals the preamble estimate, so a seeded IIR reproduces it
    // exactly and the blend is lossless.
    ComplexBuf pilot_ls_prev_;

    // Pilots in ASCENDING-FREQUENCY order, precomputed once. pf_pos_[k] is the
    // position of the k-th pilot inside alloc_.pilot_indices; pf_bin_/pf_freq_
    // are its physical bin and signed subcarrier index; pf_run_end_ holds the
    // exclusive end index of each run within these arrays, so no unwrap or
    // interpolation ever crosses a gap.
    std::vector<size_t> pf_pos_;
    std::vector<size_t> pf_bin_;
    std::vector<int>    pf_freq_;
    std::vector<size_t> pf_run_end_;
    // Window-search groups: run_group_[r] is the group of alloc_.runs[r];
    // pf_group_end_ holds the exclusive end, in the ascending-frequency pilot
    // order above, of each group. See windowSearchGroups().
    std::vector<size_t> run_group_;
    std::vector<size_t> pf_group_end_;

    // PERSISTENT (cross-symbol) decision-directed channel accumulator.
    // dd_persist_[bin] holds the IIR-smoothed decision-directed channel
    // estimate at each DATA bin, carried ACROSS OFDM symbols (unlike the
    // discarded intra-symbol refinement). dd_conf_[bin] is a slow IIR of the
    // per-symbol decision confidence — used as the blend weight between the DD
    // accumulator (trusted where confidence has been consistently high) and the
    // per-symbol pilot-interpolated estimate (trusted elsewhere). dd_seeded_
    // gates the seed-from-preamble in processPreamble(). All inert unless
    // persistent_dd_ is set, so the default path is byte-identical.
    ComplexBuf         dd_persist_;
    std::vector<float> dd_conf_;
    bool               persistent_dd_ = false;
    bool               dd_seeded_     = false;

    bool   pr_on_ = false;
    size_t pr_rows_ = 0;            ///< symbols held in pr_h_
    size_t pr_kept_ = 0;            ///< of them, from the frames before
    void   dropFirstPilotRows(size_t n);   ///< the oldest `n` of them
    std::vector<double> dataPower() const; ///< received on each data carrier, the mean over the symbols held
    /// What an interferer does to the carriers.
    struct Covered {
        std::vector<char>   out;          ///< data carriers it covers, by the noise known, the power, and at a start the pilots
        std::vector<double> leak, pilot;  ///< power that steady tones leave on the data carriers and on the pilots, pf_pos_ order
    };
    Covered coveredCarriers(const std::vector<double>& power) const;
    static constexpr double kOpenPathsOff = 0.02;        ///< OpenPaths::Set::off, besides chance, that a set of paths may have
    static constexpr int    kOpenPathsStartTries = 7;    ///< places a start's search for them begins from, at most
    static constexpr int    kOpenPathsTries = 4;         ///< and that of a frame in a lock
    static constexpr int    kOpenPathsBeam = 2;          ///< of either, those after the first: the best of OpenPaths::beam()
    static constexpr int    kOpenPathsLike = 2;          ///< like results that end a search
    static constexpr double kImageGain = 8.0;            ///< what a path's image must suit the data carriers better by to take its place, a logarithm of likelihood
    static constexpr int    kTonesFitted = 3;            ///< steady tones coveredCarriers() tells the leak of, at most
    static constexpr size_t kOpenPathCarriers = 128;     ///< data carriers it looks at, about
    static constexpr double kOpenPathsWork = 5e5;        ///< delays times pilots squared, at most: a plan with more has pilots enough
    static constexpr double kPairWork = 4e7;             ///< delays squared times pilots, at most, for a start to try every pair of delays
    static constexpr size_t kPairPlaces = 48;            ///< delays it pairs otherwise
    double pr_t_ = 0.0;             ///< symbol durations since the start
    long   pr_shift_ = 0;           ///< window moves so far
    double pr_drift_ = 0.0, pr_dvar_ = 0.0, pr_rvar_ = 0.0;
    double pr_fade_ = 0.0;          ///< what two neighboring symbols' channels do not have in common, of their power, less what noise parts
    double pr_fade_err_ = -1.0;     ///< its error; below 0: not known
    int    pr_unseen_ = 0;          ///< frames in a row whose pilots said no more than noise
    bool   pr_drift_have_ = false;
    std::vector<double> pr_pow_;               ///< PilotHold::power
    std::vector<double> pr_own_;               ///< noise of each pilot by its own scatter in the last refresh, in a data cell's units, pf_pos_ order
    static constexpr double kPilotScatter = 4.0; ///< over the noise beside it and the usual one of the pilots: its own counts then. In 28 symbols chance makes 2
    double pr_noise_ = 0.0, pr_noise_w_ = 0.0, pr_signal_ = 0.0;
    double pr_fine_ = 0.0;          ///< of pr_noise_, what changes from symbol to symbol
    double pr_read_ = 0.0;   ///< pr_noise_ without the fixed part at each pilot, for the SNR reading
    std::vector<std::complex<double>> pr_h_;   ///< pilots over their reference, a row a symbol
    std::unique_ptr<FFTEngine> pr_fft_;        ///< of the pilots over delay (refreshFromPilots)
    std::vector<double> pr_time_;
    std::vector<long>   pr_sh_;
    std::vector<double> pr_known_, pr_kn_;
    size_t pr_known_i_ = 0;
    bool   pr_start_ = false;          ///< refreshFromPilots() is called by endPilotStart()
    std::vector<float> pr_pw_;         ///< power received on each data carrier, a row a symbol as in pr_h_
    size_t pr_tries_ = 0;              ///< places a search for open paths has begun from since the paths last suited the data carriers
    bool   pr_open_ = false;           ///< the paths taken last do not suit what was received: the window is held
    std::vector<double> pr_near_;      ///< beginPilotStart()
    double pr_known_now_ = 0.0, pr_known_step_ = 0.0;
    bool      cn_on_ = false;
    CellNoise cn_;
    std::vector<size_t> cn_bin_;            ///< bin of each of its carriers
    std::vector<size_t> cn_pilot_;          ///< its carrier of each pilot, in the order of pf_pos_
    std::vector<double> cn_w_;              ///< weight of each pilot, pf_pos_ order, mean 1; empty: all alike
    std::vector<float>  cn_wp_;             ///< the same in the allocation's order
    // Pooled per-frame estimate. pre_h_ is the last preamble's channel
    // estimate (the K-body average, data units) and pre_shift_ the window
    // moves since, so it can be put back in the frame's timing; cap_* hold the
    // captured symbols of the frame in progress.
    ComplexBuf              pre_h_;
    size_t                  pre_k_      = 0;
    int                     pre_shift_  = 0;
    size_t                  pre_age_    = 0;     ///< symbols demodulated since that preamble
    double                  cap_since_  = 0.0;   ///< symbols from the middle of its long symbols to the captured frame
    double                  pool_drift_ = 0.0;   ///< drift of the delay the last pooled frame since the preamble had, samples a symbol
    bool                    pool_on_    = false;
    bool                    pool_blocked_ = false;  ///< poolFrame() refused a frame since the last preamble
    bool                    capturing_  = false;
    ComplexBuf              cap_y_;     ///< FFT output of each captured symbol, fft_size entries per symbol
    ComplexBuf              cap_hp_;    ///< per-symbol channel estimate at the pilots, pilotCount() per symbol
    std::vector<float>      cap_trk_;   ///< phase tracker's correction at each symbol
    std::vector<float>      cap_sign_;  ///< pilot polarities of the captured symbols, pilotCount() per symbol
    std::vector<char>       cap_disc_;  ///< 1 for a captured symbol that was marked (markDiscontinuity), 2 for a held one
    std::vector<float>      cap_disc_nv_; ///< its discontinuityNoiseVariance(), 0 for the others

    // poolFrame()'s work buffers, kept between calls so a frame allocates
    // nothing once the first one has run (sizes follow the plan and the frame).
    std::vector<size_t>                 pw_act_;      ///< active bins, ascending frequency
    std::vector<std::complex<double>>   pw_hpre_, pw_yx_, pw_tn_, pw_hp_, pw_pre_num_;
    std::vector<std::complex<double>>   pw_pn_, pw_pnf_, pw_dv_, pw_dr_;
    std::vector<double>                 pw_xx_, pw_psi_, pw_td_, pw_pre_den_;
    std::vector<double>                 pw_pd_, pw_pdf_, pw_pdff_, pw_u_, pw_out_;
    ComplexBuf                          pw_fin_, pw_fout_;  ///< the delay search's transform

    bool                    disc_pending_ = false;  ///< the next symbol is marked
    bool                    disc_restart_ = false;  ///< a marked symbol went by: the next unmarked one starts the pilot smoothing over
    bool                    restart_now_  = false;  ///< the symbol being demodulated does (updatePilotLS reads it)
    bool                    jump_seen_    = false;  ///< the last symbol showed a small step of the delay, but not one path
    float                   disc_nv_      = 0.f;    ///< discontinuityNoiseVariance() of the last symbol
    bool                    hold_pending_ = false;  ///< the next symbol is held (holdNextSymbol)
    bool                    held_last_    = false;  ///< the last demodulated symbol was
    size_t                  sro_held_     = 0;      ///< held symbols since the last clock-rate update
    // The gain of the last pooled frame, fft_size entries in the window timing
    // in force (notifyWindowShift turns it); empty when there is none.
    ComplexBuf              pool_h_;
    bool                    frame_pooled_ = false;  ///< no symbol demodulated since poolFrame() last succeeded

    // Pilot polarity (pilotPolarity): index of the next symbol in the
    // sequence, and the signs of the pilots of the symbol demodulate() is
    // working on (cur_sign_[k] for pilot k of the allocation).
    uint32_t                sym_index_  = 0;
    std::vector<float>      cur_sign_;
    PilotSignSource         sign_source_;       // empty: pilotPolarities
    ComplexBuf              last_pilot_values_; // lastPilotValues()

    // previewSymbol() scratch, sized on its first call: the pilot signs and the
    // preamble's estimate turned into this frame's timing.
    std::vector<float>      preview_sign_;
    ComplexBuf              preview_pre_;

    // Work buffers
    ComplexBuf fft_in_;
    std::vector<float> edge_w_;              ///< weights of the last prefix samples (edgeLength())
    bool               edge_on_ = false;
    ComplexBuf         edge_other_;          ///< the end of this symbol's body as the other cut has it
    ComplexBuf         edge_in_, edge_out_;
    std::vector<ComplexSample> edge_row_[2]; ///< pilots of the first symbol of a pair: hard, soft
    std::vector<ComplexSample> edge_now_[2]; ///< and of the second
    double   edge_vote_  = 0.0;              ///< how much less the soft cut lets in, natural log; over the last pairs
    bool     edge_have_  = false;
    unsigned edge_count_ = 0, edge_pairs_ = 0;
    static constexpr unsigned kEdgeEvery  = 16;    ///< symbols from one pair to the next
    static constexpr unsigned kEdgePairs  = 4;     ///< pairs before the first choice
    static constexpr unsigned kEdgeMemory = 10;    ///< pairs the vote goes back
    static constexpr double   kEdgeSay    = 0.5;   ///< the most one pair says
    static constexpr double   kEdgeSpread = 2.8;   ///< 4.5 times the spread noise alone gives one reading (0.62 at CP 1/4, less below)
    static constexpr double   kEdgeMargin = 0.1;   ///< 0.4 dB of noise between the two
    static constexpr double   kEdgeSure   = 0.25;  ///< 1.1 dB, on the few symbols of a preamble
    ComplexBuf fft_out_;

    // MMSE estimator (optional, nullptr = LS + pilot interpolation)
    std::unique_ptr<MMSEChannelEstimator> mmse_;

    // Sync hardening (all optional, nullptr = bypass)
    std::unique_ptr<IntegerCFOEstimator> int_cfo_;
    std::unique_ptr<PhaseTracker>        phase_tracker_;
    std::unique_ptr<SROEstimator>        sro_;
    int   last_int_cfo_ = 0;

    // Linear-path pilot interpolator: the requested mode, and the one in use
    // since the last preamble (false = linear, true = cubic).
    PilotInterpolation pilot_interp_mode_ = PilotInterpolation::Auto;
    bool               cubic_interp_      = false;
    // Wiener-vs-local choice (MMSE enabled only, see setWienerAutoSelect()):
    // the policy and the estimator in use since the last preamble.
    bool               wiener_auto_       = true;
    bool               wiener_active_     = true;

    // Fine timing. window_delay_ is the raw measurement, window_ref_ the
    // position the preamble was taken at (the loop's set point), and
    // window_track_ the running position INCLUDING every correction already
    // handed to the caller — the SRO rate estimate differentiates that one, so
    // an applied correction does not read as a clock-rate impulse.
    FineTimingConfig ft_cfg_{};
    bool  fine_timing_    = false;
    float window_delay_   = 0.f;
    float window_jump_cand_ = 0.f;   ///< the held reading under confirmation
    mutable float window_peak_ = 0.f;  ///< the last tracking search's best match, 0 (none) to 1 (every pilot agrees)
    mutable float window_peak_mean_ = 0.f;  ///< running mean of the matches the pilots supported since the lock
    bool  refresh_wide_     = false; ///< the next refresh searches the acquisition range
    int   window_jump_run_  = 0;    ///< symbols in a row that reading has come
    int   window_dead_run_  = 0;    ///< of them, in a row with the held delay's match dead and the new one alive
    mutable float window_old_match_ = 0.f;  ///< the last tracking search's match at the held delay, same scale as window_peak_
    uint64_t window_jumps_seen_ = 0;     ///< readings beyond the limit
    uint64_t window_jumps_accepted_ = 0; ///< of them, confirmed and followed
    float window_ref_     = 0.f;

    // Delay profile (measureDelayProfile), kept over the preambles of a lock.
    DelayProfile prof_;
    double prof_noise_  = 0.0;       ///< noise of a data carrier over the channel's mean power
    double prof_var_    = 0.0;       ///< noise of the preamble's estimate at one carrier
    float  prof_center_ = 0.f;
    // The paths followed together: their turns at every pilot (paths x pilots,
    // pilots in frequency order) and the inverse of their Gram matrix. Empty: one path.
    std::vector<std::complex<double>> grp_turn_, grp_inv_, grp_h_;
    size_t grp_n_    = 0;
    double grp_zero_ = 0.0;          ///< shift read from the preamble itself
    int    grp_lost_ = 0;            ///< symbols in a row the group explained too little of the pilots
    std::vector<std::complex<double>> prof_res_;   ///< work buffer
    ComplexBuf pw_pin_, pw_pout_;                  ///< work buffers
    ComplexBuf pt_eq_, pt_ref_;                    ///< pilots handed to the phase loop
    mutable ComplexBuf          wk_h_, wk_rot_, wk_step_, wk_acc_;   ///< work buffers of the pilot delay search
    mutable std::vector<size_t> wk_rid_;
    mutable std::vector<float>  wk_phi_;
    size_t pre_bodies_ = 0;          ///< long symbols of the last preamble
    float window_track_   = 0.f;
    float timing_accum_   = 0.f;
    int   timing_pending_ = 0;
    int   applied_timing_ = 0;   ///< corrections handed out since the preamble

    // Fractional CFO correction. Estimated once per preamble from the two
    // identical long-preamble symbols (Moose estimator: their cross-correlation
    // phase is the carrier offset over their sym_len-sample spacing), then
    // applied as a per-sample baseband derotation before every FFT so the
    // apparent channel stops rotating symbol-to-symbol (which the pilot IIR
    // cannot otherwise track). Zero until processPreamble() runs, so a
    // CFO-free stream is byte-for-byte unchanged.
    float    cfo_rad_per_sample_ = 0.f;  ///< estimated carrier offset (rad/sample)
    uint64_t rx_sample_pos_      = 0;    ///< sample index since preamble, for the derotation NCO
    bool     per_bin_llr_        = true; ///< per-subcarrier LLR noise weighting (|H|^2)

    void weighEdges(bool usable);      ///< which cut lets in less (edgeLength())
    void resetEdges();
    /** By how much (natural log, negative) the bodies of a preamble agree better
     *  in `b` than in `a`, a factor common to all carriers apart; 0 when they do
     *  not, or not clearly. */
    double bodiesAgree(const std::vector<ComplexBuf>& a, const std::vector<ComplexBuf>& b) const;
    /** What the mean of `readings` has to exceed: `least`, more with few of them. */
    static double edgeMargin(double least, size_t readings);
    void takePilotSigns();             ///< cur_sign_ of the next symbol
    void keepPilotRow(bool usable);    ///< last_pilot_values_ for refreshFromPilots()
    void weighStartPilots();           ///< pilots under an interferer, before the noise is known
    void anchorWindow();               ///< the window's zero is where it stands now
    void seedPersistent();             ///< the decision-directed accumulator from ch_est_
    /** Take one symbol's body into fft_in_, with a soft edge when that is the
     *  cut in use, applying the fractional-CFO derotation. Advances the
     *  derotation NCO by one symbol. */
    void stripAndDerotate(const ComplexBuf& samples);
};

// =========================================================================
// OFDMSynchronizer
// =========================================================================

/** Lowest best / second-best ratio estimateWideCFO() accepts. Measured with
 *  tests/wide_cfo_test.cpp (modes "noise", "lowsnr", "impair", "echosweep";
 *  logs in the placement design working folder, logs_fixa):
 *   - correct results at 5 dB per-sample SNR: lowest ratio 3.06 to 3.76 over
 *     the three test plans (7350 trials each);
 *   - with a DC offset of up to 0 dB relative to the block: 3.44 and up;
 *   - on a two-path channel (echo 0.3 and 0.7 at a quarter and half of the CP,
 *     and at 32 delays up to the CP): lowest ratio 2.00, with 5 of 1470
 *     trials of the worst cell (FFT 256 default, echo 0.7 at +8 samples,
 *     10 dB) under 2.0 and no accepted wrong integer anywhere;
 *   - white noise alone (20000 draws a plan): median 1.06 to 1.08, 99th
 *     percentile 1.37 to 1.53, largest 1.75 to 2.01 (2 of 20000 accepted, plan
 *     (a) only);
 *   - data symbols with no short block: none accepted, largest ratio 1.86.
 *  2.0 therefore loses nothing at 5 dB and above, loses at most 0.4 % on the
 *  harshest two-path cell measured, and rejects 99.99 % of pure noise. It
 *  cannot reject all of it: call this after detectShortPreamble() has found
 *  the block, not instead of it. */
constexpr float WIDE_CFO_MIN_CONFIDENCE = 2.0f;

/** Longest tone separation (in comb positions) whose products
 *  estimateWideCFO() correlates. */
constexpr size_t WIDE_CFO_MAX_LAGS = 24;

struct SyncResult {
    bool  valid          = false;
    int   timing_offset  = 0;
    float timing_metric  = 0.f;
    float freq_offset_hz = 0.f;
};

class OFDMSynchronizer {
public:
    explicit OFDMSynchronizer(const OFDMParams& params);
    ~OFDMSynchronizer();

    /** Coarse acquisition on the CYCLIC PREFIX autocorrelation.
     *
     *  The metric is (fft_size + cp)-periodic in the lag, so the scan covers
     *  the full symbol period — a scan of only [0, fft_size) never evaluated
     *  the true peak for cp of the possible symbol phases.
     *
     *  `result.timing_offset` is the start of the symbol BODY (the first
     *  sample the FFT should consume), i.e. the CP-boundary lag plus cp, which
     *  is the same convention fineSync() reports and refines. */
    bool coarseSync(const ComplexBuf& samples, SyncResult& result);

    /** First-stage preamble detection on the SHORT training block.
     *
     *  The short preamble is an N/4-periodic comb, so a delay-and-correlate at
     *  lag N/4 produces a plateau over it that is far cheaper and far more
     *  selective than a full cross-correlation: one complex MAC per sample
     *  against fft_size for fineSync. Use it to decide whether a burst is
     *  present at all before paying for fineSync, and to seed its search.
     *
     *  @param result  timing_offset = estimated start of the LONG preamble
     *                 body (short block start + short length + cp);
     *                 timing_metric = plateau height, the correlation
     *                 coefficient |P|/sqrt(Ra·Rb) — in [0, 1] for any input,
     *                 SNR/(1+SNR) on the preamble. Continuous data also
     *                 correlates at this lag through its constant pilot
     *                 comb (measured 0.26-0.27 with the default pilots),
     *                 so a caller that must reject data needs a threshold
     *                 above that (the engine uses 0.5);
     *                 freq_offset_hz = fractional CFO from the correlation
     *                 phase, unambiguous over ±2·(sample_rate/fft_size).
     *  @param short_reps Repetitions the transmitter sends (default 10, the
     *                 value OFDMModulator::generatePreamble() uses).
     *  @param min_plateau Lowest plateau height reported as a detection:
     *                 result.valid is set only above it. Default
     *                 kShortTriggerDefault (0.25), the trigger every caller
     *                 used before the parameter existed. A caller that only
     *                 wants to know where a short block probably is, and
     *                 checks the position itself, may lower it; on noise the
     *                 best plateau over a window grows as the window gets
     *                 longer, so the false-trigger rate rises as it falls. */
    bool detectShortPreamble(const ComplexBuf& samples, SyncResult& result,
                             size_t short_reps = 10,
                             float min_plateau = kShortTriggerDefault);

    /** Carrier offset of a received short training block, wider than the
     *  +/-2 subcarriers detectShortPreamble() reports. For a signal that has
     *  been shifted by an unknown frequency (an SSB radio's oscillator, a
     *  down-converter retuned by hand), before the long preamble is touched.
     *
     *  @param samples     received samples; samples[offset ..] must hold at
     *                     least 1.25 * fft_size samples that lie inside the
     *                     short block (anywhere inside it: the position is
     *                     not needed). The block repeats 10 times, 2.5 N
     *                     samples, so any offset in the first 1.25 N of the
     *                     block qualifies.
     *  @param max_subcarriers  search range: shifts of g x 4 subcarriers with
     *                     |g x 4| <= max_subcarriers are tried.
     *  @param cfo_subcarriers  result, positive = the received signal is
     *                     HIGHER in frequency than transmitted, in
     *                     subcarrier spacings (sample_rate / fft_size).
     *  @param confidence  optional: best / second-best correlation over the
     *                     candidate shifts (infinity when only one shift is
     *                     in range).
     *  @return false when the block has fewer than 8 comb tones, when the
     *          buffer is too short, or when confidence is below
     *          WIDE_CFO_MIN_CONFIDENCE; the result is then not written.
     *
     *  The mean of the window is removed first (a DC offset would pull the
     *  fraction toward 0 and leak onto every comb bin); bin 0 is not used.
     *  Step 1: delay-and-correlate at lag N/4 over N samples gives the
     *  offset modulo 4 subcarriers, in (-2, 2]. Step 2: that fraction is
     *  removed, N samples are transformed, and the comb (tones on every
     *  fourth bin, signs from shortCombSign) appears shifted by the
     *  remaining multiple of 4 bins. For each candidate shift the products of
     *  received comb tones i and i + l, l = 1 .. WIDE_CFO_MAX_LAGS, are
     *  correlated against the known sign products; the product of two tones
     *  removes the unknown timing and the common channel phase, and the
     *  several lags keep the decision usable when a two-path channel rotates
     *  the products. Result = fraction + 4 g. */
    bool estimateWideCFO(const ComplexBuf& samples, size_t offset,
                         int max_subcarriers, float& cfo_subcarriers,
                         float* confidence = nullptr) const;

    /** Fine sync via long preamble cross-correlation.
     *  Searches d in [coarse_offset - search_range, coarse_offset + search_range]
     *  for the peak of |corr(samples, long_preamble_body)|. search_range == 0
     *  selects the default narrow refine window (fft_size/8) — enough to pull a
     *  CP-boundary-aligned coarse offset onto the exact sample. Pass a larger
     *  range (e.g. up to the buffer length) to ACQUIRE a preamble whose start is
     *  not yet localized to within a symbol. */
    bool fineSync(const ComplexBuf& samples, int coarse_offset,
                  SyncResult& result, size_t search_range = 0);

    /** CP-based timing tracking (an early/late gate on the cyclic-prefix
     *  autocorrelation). No production path uses it: the engine tracks timing
     *  with the demodulator's pilot-phase-slope loop (enableFineTiming /
     *  takeTimingCorrection), which parks the window at the CP center where
     *  this gate parks it at the CP boundary.
     *
     *  @param samples One or more consecutive OFDM symbols, samples[0] being
     *         where the caller believes the first symbol's cyclic prefix
     *         starts. The gates are accumulated over every whole symbol in
     *         the buffer (a codeword per call is a sensible unit: one
     *         symbol's gate carries self-noise from the random data power of
     *         the order of the error it measures).
     *  @return The correction to apply to the read pointer, -1, 0 or +1:
     *         positive when the symbols start LATER than samples[0] (the
     *         pointer is early: advance it, dropping that many samples),
     *         negative when they start earlier (retard it). 0 when the
     *         buffer holds no whole symbol or the cyclic prefix is shorter
     *         than 4 samples (the gates need two interior CP samples).
     *
     *  The detector compares correlations at lags -1, 0 and +1 over equal
     *  windows of cp - 2 terms. The CP autocorrelation is triangular in the
     *  lag, so W * (late - early) / on is the window error in samples, exact
     *  up to +/-1 and saturating at about +/-2; it is clamped to +/-2. A
     *  first-order loop of gain 0.5 on that error adds at most one sample per
     *  call to an accumulator that keeps the fraction, so the magnitude of the
     *  return value never exceeds 1. At FFT 256 / CP 1/8 / 48 kHz with one
     *  call per 12-symbol codeword (13.9 calls/s) the loop can slew 13.9
     *  samples/s, i.e. follow a relative clock offset of up to about 290 ppm;
     *  a ramp of r samples per call leaves a steady-state lag of r / 0.5
     *  samples (about 1 sample at 150 ppm). */
    int trackTiming(const ComplexBuf& samples);

    void reset();

private:
    OFDMParams p_;
    ComplexBuf long_preamble_td_;  // time-domain long preamble for fine sync
    std::vector<ShortCombTone> comb_;       // short block comb (estimateWideCFO)
    mutable std::unique_ptr<FFTEngine> fft_; // estimateWideCFO's transform
    float      threshold_;
    float      accum_timing_;
};


// =========================================================================
// Joint preamble search: start position x half-subcarrier offset x phases
// =========================================================================

/** Guard added to the accept range on each side of the search, subcarriers. */
constexpr double kSearchGuardSubcarriers = 6.0;
/** Offset grid step, subcarriers. */
constexpr double kSearchStep = 0.5;
/** Candidates of the correlation scan that get the exact statistic. */
constexpr size_t kSearchTop = 24;
/** Side-lobe check half-width, subcarriers (two guards, three periods of the
 *  short block's four-subcarrier ambiguity). */
constexpr double kSideLobeSubcarriers = 12.0;
/** False-alarm probabilities: the search statistic a start position, and the
 *  short-block confirmation. */
constexpr double kAcquirePfaA = 1e-6;
constexpr double kAcquirePfaS = 1e-5;
/** A block is moved one symbol, at acquisition and in the periodic check, only
 *  when the body outside it beats the matching edge body inside by more than
 *  this (statistic units). A noise body reads 1 on average and a real one
 *  about 15 at mode 48's loss point on FFT 64, so with no margin a noise body
 *  outranks a real one now and then: two of 4000 bursts at -4.37 dB on FFT 64
 *  lost their lock at the periodic check (statistic 49 against its threshold
 *  of 16.8) for that reason alone. The chance falls by a factor e for each unit
 *  of margin; 4.6 is a factor 100. A real displacement shows a whole body in
 *  place of noise, 15 or more at the floor. */
constexpr double kPreambleEdgeMargin = 4.6;

/** Number of offset hypotheses of a search of +-r subcarriers on the
 *  half-subcarrier grid (always includes 0). */
size_t preambleSearchHypotheses(double search_half_subcarriers);

/** Number of offset hypotheses a PreambleSearch of plan `p` built with
 *  `search_half_subcarriers` tests: preambleSearchHypotheses of that range, which
 *  a plan whose active band is under half the FFT widens by 12 subcarriers on
 *  each side. This is the H of the search's own threshold, of the preamble
 *  length rule (linkPreambleMinLongSyms), and of the plan validation.
 *  Throws what computeAllocation throws for a plan with an invalid allocation. */
size_t preambleSearchHypothesesFor(const OFDMParams& p, double search_half_subcarriers);
/** The same from the plan's counts: its active carriers and its FFT size. */
size_t preambleSearchHypothesesFor(size_t active_carriers, size_t fft_size, double search_half_subcarriers);

/** Search threshold ln(4 K H / pfa): K long bodies, H offset hypotheses. A
 *  union bound over the 4K phase cells and H offsets of an exponential-tailed
 *  statistic (a noiseless block reads K x data carriers). */
double preambleSearchThresholdA(size_t long_syms, size_t hypotheses, double pfa);

struct PreambleHit {
    bool   found = false;       ///< the search statistic cleared its threshold
    bool   confirmed = false;   ///< found, side lobes clear, short block present
    bool   side_lobe = false;   ///< a larger statistic at another offset: not the main lobe
    long   body_start = -1;     ///< first long body's first sample (after its prefix), in x
    double offset_sc = 0.0;     ///< carrier offset, subcarriers (positive: signal higher in frequency)
    double stat_a = 0.0;        ///< exact search statistic at the winner
    double stat_s = 0.0;        ///< short-block confirmation statistic (-1: not evaluated)
};

/**
 * Finds a covered long block (K identical bodies) and its carrier offset in
 * one search, and checks the short block ahead of it.
 *
 * Search: one FFT cross-correlation of the window gives, for every start and
 * every offset hypothesis (half-subcarrier grid, an index shift of the
 * reference spectrum), the correlation of each body; the K bodies are summed
 * coherently over 4K phase cells; the best kSearchTop (start, offset) pairs
 * get the exact statistic (data-bin energy, so noise and
 * band-limited payload read 1). The winner is aligned on its edge bodies,
 * checked against side lobes over +-kSideLobeSubcarriers, and its fine offset
 * is measured on the active bins only: the coherent sum of the K bodies, with
 * the phase ramp a residual offset adds per body taken out, is scanned over the
 * offset in steps of 0.02 subcarrier out to 0.9 of the half-range the ramp
 * shows without wrapping, the peak is placed by a parabola, and a least-squares
 * fit of the bodies' phases against their sum removes what is left. The short
 * block at the place and offset the long block implies is then correlated
 * (in-band power normalization), and the block is refused when the bodies that
 * follow it keep correlating (a payload that carries the preamble's pattern).
 * A plan whose active band is under half the FFT searches 12 subcarriers
 * beyond the range it was given (preambleSearchHypothesesFor counts the grid).
 */
class PreambleSearch {
public:
    PreambleSearch(const OFDMParams& p, size_t long_syms, double search_half_subcarriers);
    ~PreambleSearch();
    PreambleSearch(const PreambleSearch&) = delete;
    PreambleSearch& operator=(const PreambleSearch&) = delete;

    /** The search over x[0, n): every start whose short block (with its
     *  +-tolerance) and K bodies lie inside. */
    PreambleHit search(const ComplexSample* x, size_t n,
                       double pfa_a = kAcquirePfaA, double pfa_s = kAcquirePfaS) const;

    /** The periodic check: offset 0 only, starts within expected_start +-
     *  span (first body's first sample, in x). found = the best exact
     *  statistic reached thresholdCheck(pfa, 2 span + 1); body_start is its
     *  position, stat_a its value. */
    PreambleHit check(const ComplexSample* x, size_t n, long expected_start, long span,
                      double pfa = 1e-4) const;

    /** K = 1 statistic at start d with offset m (subcarriers) removed:
     *  N |c|^2 / (E' e), n_data for a noiseless body. 0 outside x. */
    double bodyStat(const ComplexSample* x, size_t n, long d, double m = 0.0) const;

    /** `count` single-body statistics at start + j symbols, j < count, with the
     *  offset m removed, read at the clock rate (a grid over +-100 ppm) whose
     *  statistics sum highest: the rate moves body j by j symbols x rate, taken
     *  as a phase ramp within the cyclic prefix. A body outside x reads 0. */
    void bodyRun(const ComplexSample* x, size_t n, long start, double m, size_t count, double* stats) const;

    /** The correlation with the whole short part of a padded preamble: `len`
     *  samples (the short block, continued backward by its own period) that end
     *  one cyclic prefix before the first long body at d, offset m removed, best
     *  of the placements within +-tolerance(), in-band power normalized (noise
     *  reads 1). Negative when less than half of the part is in x. */
    double shortPartStat(const ComplexSample* x, size_t n, long d, double m, size_t len) const;

    double thresholdA(double pfa) const;
    double thresholdS(double pfa) const;
    double thresholdCheck(double pfa, double positions) const;
    size_t windowSamples() const;   ///< 3 x preamble length
    size_t windowOverlap() const;   ///< preamble length + 2 T
    size_t hypotheses() const;      ///< H
    size_t tolerance() const;       ///< T = max(cp / 2, 1)
    size_t longSyms() const;        ///< K

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace gw
