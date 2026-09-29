/**
 * @file iq_converter.hpp
 * @brief I/Q upconversion, downconversion, and AGC for soundcard modem
 *
 * Upconversion (TX):
 *   Complex baseband → real passband at center frequency fc.
 *   y[n] = I[n]*cos(2π·fc·n/fs) - Q[n]*sin(2π·fc·n/fs)
 *
 * Downconversion (RX):
 *   Real passband → complex baseband.
 *   I[n] = 2 * x[n] * cos(2π·fc·n/fs)  → lowpass → decimate
 *   Q[n] = -2 * x[n] * sin(2π·fc·n/fs) → lowpass → decimate
 *   The factor of 2 compensates for the image rejection.
 *
 * Converter lowpass filters:
 *   The filters exist for image and fold rejection, not for the spectral
 *   mask (guard carriers and CP windowing shape the mask). They are
 *   Kaiser-windowed sincs designed from a passband edge just outside the
 *   occupied band and a stopband edge where the mixing image begins, so
 *   the transition is wide and the filter short; see designIQLowpass().
 *   SoundcardModem additionally bounds their combined length against the
 *   cyclic prefix. The legacy (bandwidth, taps) entry points keep their
 *   original Blackman design for existing callers.
 *
 * AGC:
 *   Block-rate level control. The signal level is smoothed with
 *   attack/release asymmetry, the gain steps only at block boundaries, and
 *   the step is rate-limited in dB. See the AGCConfig comment below.
 */
#pragma once

#include "types.hpp"
#include "nco.hpp"
#include <vector>
#include <cstdint>

namespace gw {

// =========================================================================
// Converter lowpass design
// =========================================================================

/**
 * A linear-phase (odd-length, symmetric) lowpass for the I/Q converters,
 * together with what it was asked for and what it measurably achieves. All
 * frequencies are one-sided baseband Hz at `sample_rate`, the rate the
 * filter runs at.
 */
struct IQFilterDesign {
    std::vector<float> taps;         ///< Empty = no filter (pass-through)
    double sample_rate      = 0.0;   ///< Rate the filter runs at (Hz)
    float  pass_edge_hz     = 0.f;   ///< Passband must be flat up to here
    float  stop_edge_hz     = 0.f;   ///< Where the design reaches target_atten_db
    float  requested_stop_hz = 0.f;  ///< Stop edge the caller asked for
    float  cutoff_hz        = 0.f;   ///< -6 dB point of the windowed sinc
    float  target_atten_db  = 0.f;   ///< Design stopband attenuation
    float  kaiser_beta      = 0.f;
    size_t required_taps    = 0;     ///< Length the requested transition needs
                                     ///< (0 = no finite length)
    bool   length_limited   = false; ///< Shorter than required_taps
    bool   forced_length    = false; ///< Length fixed by the caller
    /// Measured on the final taps: worst |gain| deviation from 0 dB over
    /// [0, pass_edge_hz] and worst gain over [requested_stop_hz, fs/2].
    /// Both 0 for a pass-through.
    float  passband_dev_db  = 0.f;
    float  stopband_db      = 0.f;

    size_t length() const { return taps.size(); }
    /// Impulse-response span in samples (length - 1; 0 for a pass-through).
    size_t spread() const { return taps.empty() ? 0 : taps.size() - 1; }
};

/**
 * Design a Kaiser-windowed-sinc lowpass whose passband stays flat to
 * `pass_edge_hz` and whose attenuation reaches `atten_db` by
 * `stop_edge_hz`. The length follows from that transition (Kaiser's
 * estimate), rounded up to odd.
 *
 * @param max_taps     Upper bound on the length (0 = unbounded). When the
 *                     transition needs more, the filter is shortened and the
 *                     transition widened to what the shorter length achieves
 *                     at `atten_db`, keeping the passband edge where it is: a
 *                     short filter is harmless to OFDM, a drooping passband
 *                     is not. The design then reaches `atten_db` only beyond
 *                     `stop_edge_hz` (reported in the result).
 * @param forced_taps  Non-zero: use exactly this length (made odd) and make
 *                     the transition as narrow as that length allows at
 *                     `atten_db`, starting at `pass_edge_hz`. 1 = no filter.
 *
 * A transition that would put the cutoff at or beyond Nyquist yields the
 * pass-through (empty taps): such a filter would only add delay.
 */
IQFilterDesign designIQLowpass(double sample_rate, float pass_edge_hz,
                               float stop_edge_hz, float atten_db,
                               size_t max_taps = 0, size_t forced_taps = 0);

/**
 * Kaiser's length estimate for a lowpass with a transition of
 * `transition_hz` at `atten_db`, rounded up to odd. 0 when no finite length
 * exists (transition not positive, or beyond 10^6 taps).
 */
size_t iqLowpassLength(double sample_rate, double transition_hz,
                       double atten_db);

/**
 * Power-averaged gain (dB) of a design over [f_lo_hz, f_hi_hz], one-sided
 * baseband Hz at the design's rate; frequencies past Nyquist fold as they
 * do for any real FIR. 0 dB for a pass-through. Used to state how much of a
 * mixing image a design removes.
 */
float iqFilterMeanGainDb(const IQFilterDesign& design, float f_lo_hz,
                         float f_hi_hz);

// =========================================================================
// I/Q Upconverter (TX: complex baseband → real passband)
// =========================================================================

class IQUpconverter {
public:
    /**
     * @param sample_rate   Audio sample rate (Hz)
     * @param center_freq   Center frequency (Hz) — must be < sample_rate/2
     */
    IQUpconverter(uint32_t sample_rate, float center_freq);

    /** Convert complex baseband to real passband.
     *  Output has same number of samples as input. */
    void upconvert(const ComplexBuf& baseband, std::vector<float>& passband);

    /** Install a baseband lowpass (see designIQLowpass) applied to I and Q
     *  before the carrier multiplication, which is the same as a bandpass
     *  around center_freq on the real output. An empty design disables
     *  filtering. Filter state is cleared. */
    void setLPF(const IQFilterDesign& design);

    /** Legacy entry point: Blackman-windowed sinc with its cutoff at
     *  1.1 x `signal_bw` (one-sided Hz) and exactly `num_taps` taps (even
     *  counts are rounded up; below 3 becomes 3; 0 disables filtering).
     *  A cutoff this close to the occupied band edge needs a long filter,
     *  and a long filter is a channel longer than the cyclic prefix of
     *  small FFTs; the modem uses designIQLowpass() instead. Kept for
     *  display paths and external callers. */
    void setLPF(float signal_bw, size_t num_taps);

    /** Taps of the installed baseband lowpass (empty when none). */
    const std::vector<float>& lpfTaps() const { return lpf_taps_; }

    /** Reset oscillator phase (e.g., for new transmission) */
    void reset();

    float centerFreq()  const { return fc_; }
    uint32_t sampleRate() const { return fs_; }
    bool     hasLPF()    const { return !lpf_taps_.empty(); }

private:
    void designLPF(float cutoff_hz, size_t num_taps);

    uint32_t fs_;
    float    fc_;
    // Table-based NCO replaces per-sample libm sin/cos in the hot loop (#67).
    // <1e-4 peak error → ~80 dBc, far above the IQ round-trip SNR thresholds.
    TableNCO nco_;

    // Optional baseband LPF applied before upconvert. We filter the
    // complex baseband (I and Q each through the same real-valued FIR)
    // rather than the passband, because filtering before the carrier
    // multiplication is half the work and yields the same result for a
    // mask-shaping filter whose cutoff is one-sided signal_bw.
    std::vector<float> lpf_taps_;
    std::vector<float> bb_delay_i_;
    std::vector<float> bb_delay_q_;
    size_t bb_delay_pos_ = 0;
};

// =========================================================================
// I/Q Downconverter (RX: real passband → complex baseband)
// =========================================================================

class IQDownconverter {
public:
    /**
     * Legacy form: Blackman-windowed sinc, cutoff 1.1 x `signal_bw`,
     * exactly `filter_taps` taps (even counts rounded up), so the group
     * delay is (filter_taps - 1) / 2 samples.
     * @param sample_rate     Audio sample rate (Hz)
     * @param center_freq     Center frequency (Hz)
     * @param signal_bw       One-sided signal bandwidth (Hz) for LPF cutoff
     * @param filter_taps     Number of FIR filter taps (odd, higher = sharper)
     */
    IQDownconverter(uint32_t sample_rate, float center_freq,
                    float signal_bw, size_t filter_taps = 65);

    /**
     * Downconverter with a designed lowpass (see designIQLowpass). An empty
     * design is a pass-through: the mixer output is returned unfiltered.
     * The group delay is (design.length() - 1) / 2 samples.
     */
    IQDownconverter(uint32_t sample_rate, float center_freq,
                    const IQFilterDesign& lpf);

    /** Downconvert real passband to complex baseband.
     *  Output has same number of samples as input. */
    void downconvert(const float* passband, size_t num_samples,
                     ComplexBuf& baseband);

    void reset();

    float centerFreq()  const { return fc_; }
    uint32_t sampleRate() const { return fs_; }

    /** Taps of the lowpass (empty for a pass-through). */
    const std::vector<float>& lpfTaps() const { return lpf_taps_; }

private:
    void designLPF(float cutoff_hz, size_t num_taps);

    uint32_t fs_;
    float    fc_;
    TableNCO nco_;   // table-based oscillator (#67)

    // Lowpass FIR filter
    std::vector<float> lpf_taps_;
    std::vector<float> delay_i_;   // I channel delay line
    std::vector<float> delay_q_;   // Q channel delay line
    size_t delay_pos_;
};

// =========================================================================
// Automatic Gain Control
// =========================================================================

/**
 * AGC is level control, not signal conditioning.
 *
 * The gain is constant for a whole update block and steps only at block
 * boundaries; there is no intra-block ramp, because a gain that varies
 * inside an FFT window is a multiplicative window on the demodulator's
 * input and smears energy between subcarriers. Set `block_size` to the
 * OFDM symbol length (in samples at the AGC's own rate) so a block boundary
 * is a symbol boundary, and rate-limit the step with `max_step_db` so a
 * boundary the receiver has not yet found can only ever see a small step.
 *
 * Once a frame is acquired the loop should be locked (`lock(true)`) and the
 * per-frame scale carried by the preamble channel estimate; unlock on loss.
 */
struct AGCConfig {
    float target_rms    = 0.25f;   // Target output RMS level
    float attack_ms     = 5.0f;    // Attack time constant (ms)
    float release_ms    = 50.0f;   // Release time constant (ms)
    float max_gain      = 60.0f;   // Max gain (dB)
    float min_gain      = -20.0f;  // Min gain (dB)
    float initial_gain  = 0.0f;    // Initial gain (dB)

    /// Largest gain change allowed at one block boundary. 0.5 dB keeps the
    /// worst case a receiver can see inside one FFT window at 0.5 dB even
    /// when block and symbol boundaries are out of phase, while still
    /// correcting 30 dB in 60 blocks.
    float max_step_db   = 0.5f;
    /// Gain-update granularity in samples. 0 selects AGC::kDefaultBlock
    /// (256 samples, 5.3 ms at 48 kHz). Callers that know the symbol
    /// length should pass it here or via AGC::setBlockSize().
    uint32_t block_size = 0;
};

class AGC {
public:
    /// Update block used when AGCConfig::block_size is 0.
    static constexpr size_t kDefaultBlock = 256;

    explicit AGC(uint32_t sample_rate, const AGCConfig& cfg = AGCConfig());

    /** Apply AGC to a block of real samples (in-place). */
    void process(float* samples, size_t num_samples);

    /** Apply AGC to a block of complex samples (in-place). */
    void process(ComplexBuf& samples);

    /** Set the gain-update granularity (samples at this AGC's rate).
     *  Blocks are contiguous across process() calls, so the caller may hand
     *  in buffers of any size. Changing the size restarts the current
     *  partial block; the gain itself is untouched. */
    void setBlockSize(size_t n);
    size_t blockSize() const { return block_size_; }

    /** Freeze/unfreeze the gain. While locked the level estimate keeps
     *  running (so displays stay live) but the gain never moves. A loop
     *  locked before it has ever set its gain still seeds the gain outright
     *  from the first non-silent block after the lock is released. */
    void lock(bool on) { locked_ = on; }
    bool isLocked() const { return locked_; }

    /** Get current gain in dB */
    float gainDB() const { return gain_db_; }

    /** Get estimated signal level (RMS) */
    float signalLevel() const { return est_rms_; }

    void reset();

private:
    /// Fold one completed block's mean power into the level estimate and
    /// move the gain at most max_step_db toward the target.
    void updateGain(float block_power, size_t n);

    uint32_t fs_;
    AGCConfig cfg_;
    float gain_;         // current linear gain (= 10^(gain_db_/20))
    float gain_db_;      // current gain in dB — the loop's state variable
    float est_rms_;      // estimated signal RMS
    float alpha_attack_;
    float alpha_release_;
    float min_gain_db_;
    float max_gain_db_;
    size_t block_size_;
    // Partial-block carry so blocks stay contiguous across process() calls.
    size_t block_fill_ = 0;
    double block_acc_  = 0.0;
    /// The level estimate has been set from a non-silent block.
    bool   level_primed_ = false;
    /// The gain has been seeded from a measurement taken while unlocked;
    /// until then the first unlocked non-silent block sets it outright.
    bool   gain_primed_  = false;
    bool   locked_       = false;
};

} // namespace gw
