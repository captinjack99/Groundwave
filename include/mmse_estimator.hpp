/**
 * @file mmse_estimator.hpp
 * @brief MMSE channel estimator with complex Wiener interpolation.
 *
 * Replaces LS + pilot interpolation in OFDMDemodulator with a proper MMSE
 * (minimum mean square error) reconstruction:
 *
 *   1. LS estimates at pilot positions: H_LS[k] = Y[k] / X[k]
 *   2. The common group delay (the FFT window's position inside the CP) is
 *      divided out, so what the Wiener filter has to represent is the
 *      channel's frequency SELECTIVITY, not a steep phase ramp the sparse
 *      pilot grid cannot carry.
 *   3. Wiener interpolation of that residual onto every active carrier, using
 *      neighbouring pilots FROM THE SAME CARRIER RUN.
 *   4. The delay ramp is put back.
 *
 * Theory (Edfors, Sandell, van de Beek, 1998):
 *   H_MMSE = R_HH (R_HH + sigma^2/sigma_x^2 I)^-1 H_LS
 *
 * with R_HH the channel autocorrelation in frequency. Three properties of
 * R_HH have to be respected and were previously not:
 *
 *   - It is COMPLEX. For an exponential power delay profile
 *     R_HH(df) = 1 / (1 + j 2 pi tau_rms df); its phase is what lets the
 *     filter follow a rotation between pilots. Using |R_HH| instead makes
 *     every weight real and non-negative, so the filter can only average
 *     pilots together — with a near-flat correlation that is a boxcar over
 *     the whole window, which destroys any phase structure across it.
 *   - Its argument is a SIGNED frequency difference. The allocation is
 *     DC-centred, so raw FFT bin numbers put the two band edges next to each
 *     other and fabricate short distances between carriers that are in fact
 *     the whole bandwidth apart.
 *   - tau_rms has to be scaled to the system, not fixed at a few microseconds.
 *     At 5 us and 187.5 Hz spacing every correlation entry inside a window is
 *     0.98..1.0, i.e. the model says "perfectly correlated" and the solve
 *     returns near-uniform weights. tau_rms_us = 0 selects CP/8 — measured as
 *     the best all-round prior on a two-ray sweep (see the note on the
 *     default below).
 */
#pragma once

#include "types.hpp"
#include <vector>
#include <cstddef>

namespace gw {

struct MMSEConfig {
    /// RMS delay spread (microseconds). 0 = auto: an eighth of the cyclic
    /// prefix. Measured on a noiseless two-ray channel (FFT 256, CP 32,
    /// -6 dB echo, QAM16 EVM in dB, echo delay in samples):
    ///     prior     d2     d4     d8    d16    d24
    ///     CP/32  -40.9  -39.6  -10.3   -8.5   -8.3
    ///     CP/8   -36.2  -36.9  -40.7  -30.2  -11.1
    ///     CP/4   -27.9  -26.0  -31.8  -29.2  -22.5
    /// CP/32 collapses once the echo passes its assumed spread, CP/4 pays
    /// several dB everywhere for coverage of a delay spread three quarters of
    /// the way across the CP that the link budget never actually offers.
    float tau_rms_us    = 0.0f;
    float pilot_snr_db  = 20.0f;  ///< Assumed pilot SNR for Wiener weights
    size_t interp_order = 4;      ///< Wiener interpolation taps (each side)
    float  smoothing    = 0.8f;   ///< Temporal smoothing (0=no smooth, 1=no update)
};

/** One path of a channel: its delay in samples against the common delay the
 *  estimator divides out (setCommonDelay; negative = it arrives earlier), and
 *  its share of the channel's power. */
struct DelayPath {
    double delay = 0.0;
    double power = 0.0;
};

/** A carrier (by its signed frequency index) whose power in the preamble no path
 *  explains, a tone that lies on it or the edge of a steep filter: that power,
 *  against the channel's mean. */
struct StrayCarrier {
    int    freq  = 0;
    double power = 0.0;
};

/** Where a channel's power lies in delay, as measured from the preamble
 *  (OFDMDemodulator::measureDelayProfile): the paths found, each taken as
 *  spread evenly over +-path_half samples, and an even floor for what was not
 *  found. Paths and floor together are about 1. */
struct DelayProfile {
    std::vector<DelayPath> paths;
    double path_half    = 0.5;   ///< half width of a path (samples)
    double floor_power  = 0.0;   ///< share of the power spread over the floor
    double floor_center = 0.0;   ///< middle of the floor (samples, as DelayPath::delay)
    double floor_span   = 0.0;   ///< width of the floor (samples)
    std::vector<StrayCarrier> strays;   ///< the pilots on them count as that much noisier
};

/// Highest preamble SNR combineLongPreamble() reports (dB). Two float32
/// channel estimates of order 1 cannot resolve a difference much below
/// about 1e-14 in power, so readings above this are arithmetic, not
/// channel; when the two long symbols agree to the last bit (a noiseless
/// complex loopback) the estimate is this ceiling rather than "no reading".
constexpr float kPreambleSnrCeilingDb = 140.f;

/// What combineLongPreamble() measured.
struct LongPreambleStats {
    float  gain_ratio = 1.f;   ///< fitted g1/g2: h1 was divided by this
    float  noise_var  = 0.f;   ///< mean per-bin noise variance (h2's scale)
    float  snr_db     = 0.f;   ///< |H|^2 / noise_var, noise bias removed
    size_t n_bins     = 0;     ///< bins that contributed
    bool   has_noise  = false; ///< a noise/SNR reading was produced (false
                               ///< only with no bins or no signal power)
};

/**
 * Combine the per-bin channel measurements of the two identical long
 * preamble symbols into one channel estimate and a noise measurement.
 *
 * The receive AGC may change its gain between the two symbols (its level
 * steps are 0.5 dB, applied between symbol-sized blocks). Treating
 * h1 - h2 as noise then counts that step as noise: 0.5 dB alone caps the
 * estimate near 28 dB however clean the channel is. So a common REAL gain is
 * fitted first — the symmetric least-squares fit, minimising
 * sum |h1/sqrt(r) - sqrt(r)*h2|^2 over r > 0 across the listed bins, whose
 * solution is r = sqrt(sum|h1|^2 / sum|h2|^2) — and h1 is brought to h2's
 * gain before anything is formed from the pair. h2 is the reference because
 * the payload follows it directly. One gain covers every run: an AGC is a
 * scalar on the whole received signal, and a per-run fit would only spend
 * degrees of freedom the noise measurement needs.
 *
 * Unlike the one-sided fit (regress h1 on h2), this one does not shrink
 * toward zero as the SNR falls — with noise before the AGC, E|h1|^2 is
 * exactly r^2 E|h2|^2 at any SNR — so the noise measurement stays unbiased
 * down to 0 dB. The fit removes one real degree of freedom of the 2*n_bins
 * in the difference, which is corrected for.
 *
 * Only a step BETWEEN the two FFT windows (anywhere from the end of the
 * first body to the end of the second CP) is a pure common gain. A step
 * inside a body also leaks energy across carriers, which no scalar removes:
 * a 0.5 dB step at mid-body still caps the estimate at about 34 dB
 * (measured 33.8 dB; the leakage power is step^2 * p * (1-p) for a step at
 * fraction p of the window).
 *
 * On return, for each listed bin i:
 *   avg[i]           = (h1[i]/r + h2[i]) / 2
 *   (*noise_bin)[i]  = |h1[i]/r - h2[i]|^2 / 2, degree-of-freedom corrected
 * Unlisted entries are left untouched. `avg` and `noise_bin` (when non-null)
 * must be at least as long as the largest listed index + 1.
 */
LongPreambleStats combineLongPreamble(const ComplexBuf& h1,
                                      const ComplexBuf& h2,
                                      const std::vector<size_t>& bins,
                                      ComplexBuf& avg,
                                      std::vector<float>* noise_bin);

/**
 * The same combination over K >= 2 identical long preamble symbols.
 *
 * With two bodies this is combineLongPreamble(h[0], h[1], ...) itself. With
 * more, every body is brought to the LAST body's gain (the payload follows it
 * directly) by the same symmetric fit, r_k = sqrt(E_k / E_last) over the
 * listed bins, and then, for each listed bin i:
 *   avg[i]           = mean over k of (h[k][i] / r_k)
 *   (*noise_bin)[i]  = sum over k of |h[k][i] / r_k - avg[i]|^2 / (K - 1),
 *                      the noise variance of ONE body, degree-of-freedom
 *                      corrected as for two bodies
 * (for K = 2 the sum is |h1/r - h2|^2 / 2). The mean of K bodies carries 1/K
 * of that variance, so the SNR bias removal is sig - noise / K. Reported
 * noise_var and snr_db stay in the units of one body, as with two bodies, so
 * the receiver's noise and SNR figures mean the same thing for every K.
 * `h` must hold at least two bodies; fewer returns the empty stats.
 */
LongPreambleStats combineLongPreambleK(const std::vector<ComplexBuf>& h,
                                       const std::vector<size_t>& bins,
                                       ComplexBuf& avg,
                                       std::vector<float>* noise_bin);

class MMSEChannelEstimator {
public:
    /**
     * @param fft_size       FFT size (N)
     * @param pilot_indices  Physical FFT bins of the pilots (ascending bin)
     * @param data_indices   Physical FFT bins of the data carriers
     * @param pilot_values   Known pilot symbols, paired with pilot_indices
     * @param sample_rate    Sample rate in Hz (delay spread -> correlation)
     * @param cfg            MMSE configuration
     * @param runs           Contiguous active-carrier runs, ascending
     *                       frequency. Neighbour selection never crosses a run
     *                       boundary. When empty they are derived from the
     *                       index arrays, which is exact unless PAPR tone
     *                       reservation has carved bins out of `data_indices`
     *                       (those would then read as run splits) — the
     *                       demodulator always passes the real table.
     * @param cp_len         Cyclic prefix length in samples, for the automatic
     *                       tau_rms. 0 = fall back to fft_size/8.
     */
    MMSEChannelEstimator(size_t fft_size,
                         const std::vector<size_t>& pilot_indices,
                         const std::vector<size_t>& data_indices,
                         const ComplexBuf& pilot_values,
                         uint32_t sample_rate,
                         const MMSEConfig& cfg = MMSEConfig(),
                         const std::vector<CarrierRun>& runs = std::vector<CarrierRun>(),
                         size_t cp_len = 0);

    /**
     * Update channel estimate from one OFDM symbol's frequency-domain data.
     * @param freq_data  FFT output of received OFDM symbol (size = fft_size)
     */
    void update(const ComplexBuf& freq_data);

    /** Common group delay, in samples, to divide out before interpolating and
     *  put back afterwards. Set from OFDMDemodulator's window-position
     *  measurement each symbol; 0 leaves the estimator working on the raw
     *  channel, which is only correct when the FFT window is sample-exact. */
    void setCommonDelay(float samples) { common_delay_ = samples; }
    float commonDelay() const { return common_delay_; }

    /** Polarities (+1 or -1, see pilotPolarity in ofdm.hpp), one per pilot in
     *  the order of the constructor's pilot_indices, that the pilots carried in
     *  the symbol the next update() is given: every pilot reference is the
     *  constructor's value times its polarity. The least-squares estimates are
     *  then the channel itself whatever the signs, so the time smoothing, the
     *  common phase step and the noise estimate compare a symbol with the
     *  previous one on the same footing. Stays set until it is changed; empty
     *  (the default) means all +1. A size other than 0 or the pilot count is a
     *  caller error: update() throws std::logic_error. */
    void setPilotSigns(const std::vector<float>& signs) { pilot_sign_ = signs; }

    /** The channel moved at a known instant (a step of the carrier correction,
     *  a change in the front end's filter) and the estimate held so far is
     *  stale: the next update() takes that symbol's pilots as they are, with
     *  no blend with the smoothed state (which would take about ten symbols,
     *  at the smoothing memory, to forget the old channel), and starts the
     *  noise estimate's symbol-to-symbol difference chain again. Smoothing
     *  resumes from that symbol. */
    void restartSmoothing() { restart_ = true; mo_have_ = 0; }
    /** Forget the steady rotation of the pilots from symbol to symbol (a new
     *  acquisition: the carrier offset it came from is measured again). A
     *  preamble refresh inside a lock keeps it. */
    void forgetRotation() { rot_acc_ = std::complex<double>(0.0, 0.0); rot_w_ = 0.0; rot_w2_ = 0.0; rot_skip_ = false; }

    /** Forget how fast the channel moved (a new acquisition). */
    void forgetMotion();

    /** The caller moved its FFT window by `samples` (positive = later): move
     *  the smoothed delay the estimator keeps into the new window's frame
     *  (OFDMDemodulator::notifyWindowShift calls this). */
    void shiftDelay(int samples);
    /** The delay divided out is from now on read against another point of the
     *  channel, `samples` later (another path, or the same one read better):
     *  the state kept from symbol to symbol is turned to it, so that nothing
     *  but the ramp's place changes. */
    void moveReference(double samples);

    /** Build the filter from a measured delay profile in place of the
     *  exponential one, from the next initFromPreambleK() on. `noise_share` is
     *  the noise variance of a data carrier over the channel's mean power. The
     *  pilots' own noise follows from it, their boost, and the time smoothing.
     *  Which pilots a run of carriers is filtered from: joinRuns(). */
    void setDelayProfile(const DelayProfile& profile, double noise_share);
    /** Noise of each pilot over noise_share's, in rising frequency,
     *  from the next weights on. Empty: all alike. A pilot more than
     *  kPilotLoud times as noisy also counts for that much less where the
     *  turn from symbol to symbol, the motion, and the noise are read. */
    void setPilotNoise(std::vector<float> rel);
    /** Back to the exponential profile (MMSEConfig::tau_rms_us). */
    void clearDelayProfile() { profile_on_ = false; profile_new_ = true; }
    /** Whether neighboring runs lie closer than the pilot spacing, as the two
     *  sides of 0 Hz do. The filter of a measured profile can then take pilots
     *  across the gap or not. */
    bool hasCloseRuns() const { return close_runs_; }
    /** Take them, or not (the start: taken). The weights of both forms are kept
     *  until the profile changes, so going back costs nothing. */
    void joinRuns(bool on);
    bool runsJoined() const { return joined_; }
    bool delayProfileActive() const { return profile_on_; }
    /** Make the weights for a profile set between two preambles. */
    void rebuildWeights() { if (profile_new_) computeWienerWeights(); }

    /** Memory of the time smoothing in use: MMSEConfig::smoothing on a
     *  channel that stands still, less when the pilots show it moving. */
    float smoothingInUse() const { return smooth_now_; }

    /**
     * Process preamble for initial high-quality estimate.
     * Uses two long training symbols averaged (same as OFDMDemodulator).
     * @param h1  Channel estimate from first long symbol (size = fft_size)
     * @param h2  Channel estimate from second long symbol (size = fft_size)
     * @param noise_scale  Factor from the preamble carriers' noise variance to
     *        the data carriers' (the squared level ratio when the preamble is
     *        sent at a different level from the data; 1 otherwise). The noise
     *        variance is multiplied by it and the SNR lowered by
     *        10 log10(noise_scale) before the Wiener weights are seeded.
     */
    void initFromPreamble(const ComplexBuf& h1, const ComplexBuf& h2,
                          float noise_scale = 1.f);

    /** As initFromPreamble() for K >= 2 identical long symbols (combined by
     *  combineLongPreambleK). With two symbols it is the same call. */
    void initFromPreambleK(const std::vector<ComplexBuf>& h,
                           float noise_scale = 1.f);
    /** Start from a channel estimate `h` over the whole FFT (0 at the unused
     *  bins) whose noise variance and SNR are known, both in the data
     *  carriers' units: what initFromPreambleK() does once it has them. */
    void seed(const ComplexBuf& h, float noise, float snr_db);

    /** Get the full channel estimate (fft_size entries) */
    const ComplexBuf& estimate() const { return h_est_; }

    /** Wiener-interpolate the current pilot state into `out` (resized to
     *  fft_size; only target bins are written) without touching the
     *  estimator's own estimate. After initFromPreamble() this is the
     *  channel the filter would reconstruct from the preamble's PILOT bins
     *  alone, which OFDMDemodulator scores against the preamble's full-band
     *  estimate to decide whether the Wiener path or the local interpolator
     *  suits this channel better. */
    void interpolatePilots(ComplexBuf& out) const;

    /** Get channel magnitude at each subcarrier */
    const SampleBuf& magnitude() const { return h_mag_; }

    /** Estimated noise variance */
    float noiseVariance() const { return noise_var_; }

    /** Estimated SNR in dB */
    float snrDB() const { return snr_db_; }

    /** Reset to default (flat) channel */
    void reset();

private:
    void seedPilotState();                      ///< of h_est_ at the pilots
    void seedNoise(float noise, float snr_db);  ///< and the weights for it
    void computeWienerWeights();
    void computeProfileWeights();
    void measureMotion(const ComplexBuf& cur);
    void lsEstimateAtPilots(const ComplexBuf& freq_data);
    void wienerInterpolate();
    void wienerInterpolateInto(ComplexBuf& out, SampleBuf* mag) const;
    void updateNoiseEstimate();

    // Configuration
    size_t fft_size_;
    MMSEConfig cfg_;
    uint32_t sample_rate_;
    size_t   cp_len_;

    // Subcarrier maps
    std::vector<size_t>     pilot_idx_;
    std::vector<size_t>     data_idx_;
    ComplexBuf              pilot_ref_;
    std::vector<CarrierRun> runs_;
    // Pilots in ascending-frequency order: pf_pos_ indexes pilot_idx_,
    // pf_freq_ is the signed subcarrier index. Run r owns
    // [pf_run_begin_[r], pf_run_end_[r]).
    std::vector<size_t> pf_pos_;
    std::vector<int>    pf_freq_;
    int                 pilot_step_ = 1;   ///< the most common gap between neighbors
    std::vector<size_t> pf_run_begin_;
    std::vector<size_t> pf_run_end_;
    std::vector<size_t> pf_join_begin_;    // the same with the runs closer than pilot_step_ taken together
    std::vector<size_t> pf_join_end_;
    bool                close_runs_ = false;
    bool                joined_     = true;

    // Wiener weights, one entry per TARGET bin (every active carrier — pilots
    // included, so a pilot's own estimate is Wiener-denoised by its
    // neighbourhood instead of by a separate scalar gain).
    // The pilots of a target are neighbors in frequency: `count` of them from
    // pf_pos_[first] on, their weights from tap_w_[t * tap_max_] on.
    struct Taps { uint32_t first = 0, count = 0; };
    std::vector<size_t>        target_bins_;
    std::vector<int>           target_freq_;
    std::vector<Taps>          taps_;
    std::vector<ComplexSample> tap_w_;
    size_t                     tap_max_ = 0;
    std::vector<Taps>          taps_other_;       // the same for the other setting of joinRuns()
    std::vector<ComplexSample> tap_w_other_;
    bool                       other_valid_ = false;
    mutable ComplexBuf         res_pf_;       // h_res_pilot_ in the order of pf_pos_ (work buffer)

    // Pilots on each side of a target in the filter built from a measured delay
    // profile.
    static constexpr size_t kProfileTaps = 5;

    // The measured delay profile and what follows from it.
    bool               profile_on_  = false;
    bool               profile_new_ = false;  // the weights do not hold the profile set last
    DelayProfile       profile_;
    double             noise_share_ = 0.0;
    std::vector<float> pilot_rel_;
    static constexpr float kPilotLoud = 4.f;
    std::vector<float> pilot_say_;   ///< what each pilot counts in sums over the pilots, by place in pilot_idx_; empty: 1
    double say(size_t i) const { return pilot_say_.empty() ? 1.0 : static_cast<double>(pilot_say_[i]); }
    std::vector<std::complex<double>>   wk_corr_;           // work buffers of computeProfileWeights
    std::vector<std::pair<int, size_t>> wk_done_;
    std::vector<double>                 wk_stray_;          // stray power on each pilot
    ComplexBuf                          wk_cur_;            // and of lsEstimateAtPilots

    // Motion of the channel, read from the pilots: the mean square step of the
    // pilot estimates over 1 and over kMotionLag symbols, a common phase left
    // out. The noise is the same in both, so their difference is the channel's.
    static constexpr size_t kMotionLag    = 4;
    static constexpr double kMotionMemory = 0.97;
    std::vector<ComplexBuf> mo_ring_;
    size_t mo_at_ = 0, mo_have_ = 0;
    double mo_d1_ = 0.0, mo_d4_ = 0.0, mo_w_ = 0.0, mo_w2_ = 0.0, mo_pw_ = 0.0;
    double motion_ = 0.0;                     // mean square step a symbol, share of the power; 0 = none seen
    float  smooth_now_ = 0.8f;

    // Channel state
    ComplexBuf h_est_;          // Full channel estimate (fft_size)
    SampleBuf  h_mag_;          // |H| at each subcarrier
    ComplexBuf h_ls_pilot_raw_; // RAW LS estimates at pilots (absolute)
    // Delay-removed RAW pilot estimates of this and the previous symbol, for
    // the in-burst noise estimate (updateNoiseEstimate).
    ComplexBuf res_raw_;
    bool       res_raw_valid_ = false;   // res_raw_ holds the previous symbol's
                                         // (or the preamble's) residual
    ComplexBuf res_prev_;
    bool       res_prev_valid_ = false;
    ComplexBuf h_res_pilot_;    // delay-removed, temporally smoothed residual
    bool       res_seeded_ = false;
    std::vector<float> pilot_sign_;   // polarities of the pilots of the symbol being estimated
    bool       restart_ = false;      // restartSmoothing(): the next update() starts the smoothing over
    // Steady common rotation of the pilots (lsEstimateAtPilots): decaying sums
    // of the normalized correlation between consecutive symbols, their weight
    // and squared weight.
    std::complex<double> rot_acc_{0.0, 0.0};
    double     rot_w_  = 0.0;
    double     rot_w2_ = 0.0;
    bool       rot_skip_ = false;     // the next step is measured against a preamble: leave it out
    static constexpr double kRotMemory     = 0.98;   // about 100 symbols
    static constexpr double kRotMinSymbols = 10.0;   // effective symbols before the sums are used
    float      common_delay_ = 0.f;
    float      smooth_delay_ = 0.f;   // smoothed copy of common_delay_ in use
    float      delay_rate_   = 0.f;   // drift of the delay per symbol
    static constexpr float kDelaySmoothing  = 0.05f;
    static constexpr float kDelayRateGain   = 0.0013f;   // critically damped for 0.05
    static constexpr float kDelayJumpSamples = 2.f;
    static constexpr float kDelaySmoothBelowSnrDb = 8.f;
    float      noise_var_ = 0.1f;
    float      snr_db_    = 0.f;

    // Noise estimation (from pilot residuals)
    float noise_accum_   = 0.f;

    // Live-SNR adaptation of the Wiener regularization. The weights are
    // expensive to rebuild (a Cholesky per target subcarrier), so they are
    // recomputed only on a slow cadence and only when the tracked SNR has
    // drifted materially from the SNR the current weights assume. Seeded from
    // cfg_.pilot_snr_db; thereafter follows the live estimate.
    float active_snr_db_     = 20.f;   // SNR baked into the current weights
    int   weight_adapt_ctr_  = 0;      // symbols since last adapt check
};

} // namespace gw
