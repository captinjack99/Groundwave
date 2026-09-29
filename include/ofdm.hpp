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
#include "integer_cfo.hpp"
#include "phase_tracker.hpp"
#include "sample_rate_offset.hpp"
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
// Preamble — frequency-domain BPSK known symbols
// =========================================================================

/** Generate frequency-domain preamble reference (known BPSK on all active bins).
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

    /** Generate complete preamble (time domain, ready for TX). With CP
     *  windowing on, the preamble takes part in the same overlap-add as the
     *  data symbols (see modulateSymbols). */
    ComplexBuf generatePreamble();

    const OFDMParams&         params()     const { return p_; }
    const SubcarrierAllocation& allocation() const { return alloc_; }
    size_t dataSubcarriers()  const { return alloc_.dataCount(); }
    size_t bitsPerOFDMSymbol() const { return alloc_.dataCount() * bitsPerSymbol(p_.modulation); }
    size_t samplesPerSymbol()  const { return p_.symbolLength(); }

    void reset();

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
    uint32_t   sym_counter_;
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
     *  delay from the two long preamble symbols.
     *  @param long_sym_samples  Two long preamble symbols (each fft_size+cp
     *                           samples), starting where the FFT window of
     *                           the first one should open less its CP.
     *  @param use  Acquire (default) for a new lock: every tracking loop
     *              restarts. Refresh for a periodic preamble inside a lock
     *              that was never lost: the estimates are re-measured, but
     *              what the loops have learned is kept — the phase PLL's
     *              frequency (and, with the PLL running, the carrier-offset
     *              derotation it is relative to), the measured clock rate and
     *              the fine-timing loop's state. */
    bool processPreamble(const ComplexBuf& long_sym_samples,
                         PreambleUse use = PreambleUse::Acquire);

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

    /** With MMSE enabled, whether each preamble chooses between the Wiener
     *  filter and the local pilot interpolator (true, default) or the Wiener
     *  filter is always used (false). Neither estimator wins everywhere:
     *  the Wiener filter follows echoes the local polynomials cannot (a -6 dB
     *  echo at 16 samples, FFT 256: -31.7 vs -8.2 dB EVM), while on a short
     *  echo at high SNR its delay-spread prior over-smooths (4 samples,
     *  35 dB: -29.2 vs -34.6 dB). The choice scores both on the preamble's
     *  full-band estimate, the same test chooseInterpolator() uses. Takes
     *  effect at the next processPreamble(). */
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
     *  pilot phase slope is compared with the CP-centre set point
     *  (windowOffsetSamples() = windowDelaySamples() − windowTargetSamples()),
     *  and the integer part of the filtered error is offered to the caller via
     *  takeTimingCorrection() so it can move its sample pointer and keep the
     *  FFT window at the middle of the CP. Measurement happens whether or not
     *  the loop is enabled; only the correction output is gated. */
    void enableFineTiming(const FineTimingConfig& cfg = FineTimingConfig());
    void disableFineTiming();
    bool fineTimingEnabled() const { return fine_timing_; }

    /** Delay, in samples, between the start of the FFT window and the
     *  channel's arrival, measured from the last demodulated symbol's pilot
     *  phase slope. Positive = the window opens EARLY (the channel appears
     *  delayed). Valid over the whole cyclic prefix, not just the
     *  ±N/(2·pilot_spacing) a bare phase regression can unwrap. */
    float windowDelaySamples() const { return window_delay_; }

    /** The window position the timing loops hold: the middle of the cyclic
     *  prefix. That is the point with the most margin in both directions — a
     *  window that drifts EARLY of it still has half a CP of guard against the
     *  channel's delay spread, and one that drifts LATE still has half a CP
     *  before it starts eating the previous symbol. Driving the measured
     *  position to zero instead would park the window exactly on the symbol
     *  body with no margin at all, so every sub-sample wobble of the clock
     *  recovery crosses into inter-symbol interference. */
    float windowTargetSamples() const {
        return 0.5f * static_cast<float>(p_.cpLength());
    }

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

    /** Last-detected integer CFO in subcarrier bins (signed). */
    int  lastIntegerCFO() const { return last_int_cfo_; }

    /** Normalised FFT-window POSITION from the pilot phase slope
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
     *  baseband derotation, in Hz (0 until processPreamble runs, and inside
     *  the dead zone of 0.8 % of the subcarrier spacing). */
    float fractionalCFOHz() const {
        return cfo_rad_per_sample_ * static_cast<float>(p_.sample_rate)
               / 6.283185307179586f;
    }

    /** Enable/disable per-subcarrier LLR noise weighting (default ON). When
     *  off, the demapper gets a single scalar noise variance for all bins
     *  (legacy behaviour) — mainly for A/B comparison and diagnostics. */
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
     *  the pilot estimates in `pilot_ls_prev_`. Coarse stage: maximise
     *  |Σ_p H_p·e^{+j2πf_p τ/N}| over integer τ in [lo, hi) — a search rather
     *  than a regression, because a regression cannot unwrap past
     *  ±N/(2·pilot_spacing). Fine stage: derotate by the coarse peak and take
     *  the per-run phase regression, which is then unambiguous.
     *
     *  A uniform pilot grid of spacing S aliases with period N/S, so the
     *  search span must not exceed that. windowSearchRange() picks it: a span
     *  centred on the previous measurement while tracking — which is how the
     *  loop follows a window that has drifted negative or past the CP without
     *  ever exceeding the grid's unambiguous width. Acquisition does not use
     *  the pilot grid at all (see acquireWindowOffset). */
    float estimateWindowOffset(int lo, int hi) const;
    void  windowSearchRange(bool acquire, int& lo, int& hi) const;

    /** Acquisition-time window delay, from the preamble channel estimate in
     *  ch_est_. The long preamble is known on EVERY active carrier, so its
     *  impulse response (one IFFT of the phase-normalised estimate) is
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
     *  the preamble (noise_bin_, normalised so its active-bin mean is 1, so
     *  the caller's absolute level is preserved), and ZF noise enhancement —
     *  after equalization the effective noise on bin k is scaled by
     *  1/|H(k)|^2. Faded or noisy bins → de-weighted LLRs. On a flat channel
     *  with flat noise this reduces exactly to the scalar case. */
    void buildDataBinNoise(float noise_variance, size_t n,
                           std::vector<float>& nv) const;

    OFDMParams           p_;
    SubcarrierAllocation alloc_;
    ComplexBuf           preamble_freq_ref_; // known frequency-domain preamble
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
    // exactly and the blend is lossless. (#37)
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

    // PERSISTENT (cross-symbol) decision-directed channel accumulator.
    // dd_persist_[bin] holds the IIR-smoothed decision-directed channel
    // estimate at each DATA bin, carried ACROSS OFDM symbols (unlike the
    // discarded intra-symbol refinement). dd_conf_[bin] is a slow IIR of the
    // per-symbol decision confidence — used as the blend weight between the DD
    // accumulator (trusted where confidence has been consistently high) and the
    // per-symbol pilot-interpolated estimate (trusted elsewhere). dd_seeded_
    // gates the seed-from-preamble in processPreamble(). All inert unless
    // persistent_dd_ is set, so the default path is byte-identical. (#29)
    ComplexBuf         dd_persist_;
    std::vector<float> dd_conf_;
    bool               persistent_dd_ = false;
    bool               dd_seeded_     = false;

    // Work buffers
    ComplexBuf fft_in_;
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
    // Wiener-vs-local choice (MMSE enabled only): the policy and the
    // estimator in use since the last preamble.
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
    float window_ref_     = 0.f;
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

    /** Strip the cyclic prefix from one symbol into fft_in_, applying the
     *  fractional-CFO derotation. Advances the derotation NCO by one symbol.
     *  A no-op plain CP strip when cfo_rad_per_sample_ == 0. */
    void stripAndDerotate(const ComplexBuf& samples);
};

// =========================================================================
// OFDMSynchronizer
// =========================================================================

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
     *                 value OFDMModulator::generatePreamble() uses). */
    bool detectShortPreamble(const ComplexBuf& samples, SyncResult& result,
                             size_t short_reps = 10);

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
     *  takeTimingCorrection), which parks the window at the CP centre where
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
    float      threshold_;
    float      accum_timing_;
};

} // namespace gw
