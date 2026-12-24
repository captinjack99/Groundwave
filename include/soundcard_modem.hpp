/**
 * @file soundcard_modem.hpp
 * @brief Soundcard-based modem: ties OFDM, I/Q conversion, and audio I/O
 *
 * The modem operates in two modes:
 *   1. Hardware mode: uses miniaudio for real soundcard I/O
 *   2. Loopback mode: TX output feeds directly to RX input (for testing)
 *
 * TX path:
 *   Complex baseband (from OFDM modulator)
 *   → I/Q upconvert to center frequency
 *   → real passband audio out (soundcard or loopback buffer)
 *
 * RX path:
 *   Real passband audio in (soundcard or loopback buffer)
 *   → squelch detector tap (raw, pre-AGC, true input dBFS)
 *   → AGC
 *   → I/Q downconvert to complex baseband at the CAPTURE rate
 *   → optional rational resample of the complex baseband to the OFDM rate
 *   → feed to OFDM demodulator
 *
 * Rate adaptation always happens on the COMPLEX BASEBAND, never on the real
 * passband: the mixers then run at the rate their NCO and LPF were designed
 * for, so the emitted carrier really is at `center_freq` and a receiver that
 * is not this same object can find it.
 *
 * Thread safety: the miniaudio callbacks run on audio threads. We use
 * lock-free ring buffers for TX/RX data exchange with the main thread.
 */
#pragma once

#include "types.hpp"
#include "iq_converter.hpp"
#include "dc_blocker.hpp"
#include "iq_balance.hpp"
#include "squelch.hpp"
#include "power_ramp.hpp"
#include "polyphase.hpp"
#include <vector>
#include <cstddef>
#include <cstdint>
#include <random>
#include <functional>
#include <atomic>
#include <memory>
#include <mutex>

namespace gw {

// =========================================================================
// Ring Buffer (lock-free SPSC for audio thread communication)
// =========================================================================

class RingBuffer {
public:
    explicit RingBuffer(size_t capacity);

    /** Write samples. Returns number actually written. */
    size_t write(const float* data, size_t count);

    /** Read samples. Returns number actually read. */
    size_t read(float* data, size_t count);

    /** Number of samples available to read */
    size_t available() const;

    /** Number of samples that can be written */
    size_t space() const;

    void clear();

    /** For the one thread that reads a ring of L, R frames: the last frame it
     *  took, and how many frames of the fall to silence after it are done
     *  (ringsReadMixedFrames). */
    struct RunOut {
        float  left = 0.f, right = 0.f;
        size_t done = SIZE_MAX;
    };
    RunOut run_out;

private:
    std::vector<float> buf_;
    std::atomic<size_t> read_pos_{0};
    std::atomic<size_t> write_pos_{0};
    size_t capacity_;
};

// =========================================================================
// Soundcard Modem Configuration
// =========================================================================

struct ModemConfig {
    uint32_t sample_rate   = 48000;   // Audio sample rate (Hz)
    float    center_freq   = 12000.f; // RF center frequency (Hz)
    /// Declared signal bandwidth (Hz). 0 here means the allocation's occupied
    /// bandwidth; the engine, the tools, and the configuration loader resolve
    /// an automatic bandwidth with autoSignalBandwidthHz() before it gets
    /// here. Used to validate the band against DC and Nyquist; the
    /// converter filters follow the carriers the allocation really uses.
    float    signal_bw     = 0.f;
    /// Converter lowpass lengths. 0 = automatic (planConverterFilters:
    /// passband just outside the occupied band, length from the cyclic
    /// prefix budget and the mixing image). Any other value
    /// forces that length (made odd) with the same passband edge and the
    /// narrowest transition that length allows; 1 = no filter; lengths
    /// above converter_filter::kMaxForcedTaps are cut to it. A forced
    /// length is not bounded against the cyclic prefix.
    size_t   lpf_taps      = 0;       ///< RX (downconverter) lowpass
    size_t   tx_lpf_taps   = 0;       ///< TX (upconverter) lowpass
    bool     loopback      = true;    // Loopback mode (no hardware)
    bool     complex_loopback = false; // Complex baseband loopback (bypass IQ)
    AGCConfig agc;

    // Phase 1 primitives — feature-flagged so existing tests keep their behavior
    bool     enable_dc_blocker  = false;
    float    dc_blocker_cutoff_hz = 5.0f;     ///< Pre-AGC DC removal cutoff
    bool     enable_iq_balance  = false;      ///< Adaptive I/Q imbalance correction
    bool     enable_rx_squelch  = false;      ///< Energy-detector mute on idle
    SquelchConfig squelch;
    /// Raised-cosine TX keying. The ramp shapes a lead-in of extra short
    /// training periods that the modem puts ahead of the first buffer after a
    /// key-up, and a lead-out (the cyclic continuation of the last symbol)
    /// that endTransmission() puts after the last one, so it never multiplies
    /// a sample of the frames themselves. See SoundcardModem::transmit().
    bool     enable_tx_ramp     = false;
    /// Ramp length in samples at the OFDM rate (about 5 ms at 48 kHz); the
    /// modem applies it as the same time at the transmit rate.
    uint32_t tx_ramp_samples    = 256;
    /// With the ramp on, put the lead-in ahead of the first buffer after a
    /// key-up. Off: the ramp multiplies the first tx_ramp_samples samples of
    /// the buffer itself (the first part of the preamble is attenuated).
    /// Exists to measure what the lead-in buys; leave it on.
    bool     enable_tx_lead_in  = true;

    /// What the transmit ring (and the software loopback's) holds. A frame goes
    /// into it whole, so it has room for the longest one with its preamble.
    double   tx_ring_seconds    = 2.0;

    // Automatic Frequency Correction. When ON, the OFDMDemodulator's
    // 2nd-order phase-tracker PLL runs each frame and the SRO estimator
    // logs clock drift. Independent of `enable_iq_balance`.
    bool     enable_afc         = false;

    // Receive-side gain (dB) applied to the captured passband BEFORE the
    // AGC. Useful when the soundcard's analog mic-boost gain is too low
    // and you want a clean digital boost; pre-AGC so the AGC tracks it.
    float    rx_gain_db         = 0.f;

    // Optional sample-rate adaptation. If `ofdm_sample_rate != sample_rate`,
    // a polyphase rational resampler bridges the two domains: TX upsamples
    // OFDM-rate → audio-rate, RX downsamples audio-rate → OFDM-rate. Set
    // `enable_resampler` ON when feeding a fixed-rate hardware soundcard.
    bool     enable_resampler   = false;
    uint32_t ofdm_sample_rate   = 0;          ///< 0 = same as `sample_rate`

    // Per-direction sample rates. When non-zero, the TX path runs at
    // `tx_sample_rate` and the RX path at `rx_sample_rate`, with separate
    // resamplers bridging each to the OFDM rate. Useful when the playback
    // and capture devices support different rates (common on prosumer USB
    // interfaces). Zero falls back to the unified `sample_rate`.
    uint32_t tx_sample_rate     = 0;
    uint32_t rx_sample_rate     = 0;
};

// =========================================================================
// Converter filter plan
// =========================================================================

/// Rules the automatic converter filters are chosen by.
namespace converter_filter {
/// Design attenuation, which for a Kaiser design is also the passband
/// flatness (50 dB = 0.03 dB ripple).
constexpr float kAttenDb = 50.f;
/// Combined TX + RX impulse-response span allowed, as a fraction of the
/// cyclic prefix; the rest of the CP is left for the channel's own delay
/// spread and for timing wobble.
constexpr float kCpFraction = 0.5f;
/// The RX filter is never shortened below the length that removes this much
/// of the mixing image (power average over the image band), even when that
/// exceeds the budget above: an image that passes biases the time-domain
/// timing and CFO estimators and can ruin every carrier (measured -6.5 dB
/// EVM at FFT 64 with fc 93.75 Hz off the fs/4 point and no filter), while
/// a flat-passband filter longer than the budget degrades gracefully (worst
/// case -30.1 dB EVM over FFT 64..1024 x 2.4..19.2 kHz: FFT 64 / 19.2 kHz,
/// 35 taps each way against an 8-sample CP, FFT window at the sync peak,
/// AGC locked).
constexpr float kMinImageRejectionDb = 30.f;
/// Longest filter the automatic plan will build (CPU bound: at 192 kHz this
/// is ~98 M multiply-adds per second per direction for I and Q together).
constexpr size_t kMaxAutoTaps = 255;
/// Longest length a forced lpf_taps / tx_lpf_taps is honoured up to (the
/// same bound the config loader applies).
constexpr size_t kMaxForcedTaps = 1023;
} // namespace converter_filter

/**
 * The converter lowpass filters a modem configuration gets, with the numbers
 * they were derived from — for the engine and the UI to display, and for a
 * receiver that wants to know the delay the converters add. Frequencies are
 * one-sided baseband Hz; spans and delays are OFDM-rate samples.
 */
struct ConverterFilterPlan {
    bool  active = false;             ///< false in complex loopback (no mixers)
    IQFilterDesign tx;                ///< Before the upconverter, at txRate()
    IQFilterDesign rx;                ///< After the downconverter mixer, at rxRate()
    float occupied_edge_hz   = 0.f;   ///< Outermost active carrier + one spacing
    float occupied_bw_hz     = 0.f;   ///< Allocation's occupied bandwidth
    float declared_bw_hz     = 0.f;   ///< ModemConfig::signal_bw (0 = auto)
    float tx_image_edge_hz   = 0.f;   ///< Where TX content folds back onto the band
    float rx_image_edge_hz   = 0.f;   ///< Inner edge of the RX mixing image
    float rx_image_rejection_db = 0.f;///< RX gain averaged over the image band (<= 0)
    float cp_samples         = 0.f;   ///< Cyclic prefix length
    float spread_budget      = 0.f;   ///< Combined span allowed (kCpFraction x CP)
    float combined_spread    = 0.f;   ///< Actual combined TX + RX span
    bool  over_budget        = false; ///< combined_spread > spread_budget
    bool  image_overlaps_band = false;///< Band too close to DC or Nyquist to
                                      ///< separate the image by filtering

    /// Delay the two linear-phase filters add together (OFDM-rate samples).
    float groupDelay() const { return 0.5f * combined_spread; }
    size_t txTaps() const { return tx.length(); }
    size_t rxTaps() const { return rx.length(); }
};

/**
 * Choose the converter filters for a configuration (what SoundcardModem's
 * constructor installs). Never throws; an invalid centre frequency or
 * bandwidth yields a plan the constructor then rejects.
 *
 * Automatic design, per direction, at the rate that direction's mixer runs:
 *   - passband edge = outermost active carrier + one subcarrier spacing,
 *     flat to kAttenDb (Kaiser window);
 *   - the edge the filter must clear is where the mixing image begins,
 *     D - passband edge with D = min(2 fc, fs - 2 fc) (the same point is
 *     where TX content would fold back onto the band after a receiver's
 *     mixer); Kaiser's length for that transition is `required_taps`;
 *   - each direction gets half of the kCpFraction x CP span budget and
 *     spends it on the narrowest transition that length gives at kAttenDb,
 *     i.e. on rejecting the neighbouring spectrum as close to the band as
 *     the budget allows. When the budget is shorter than `required_taps`
 *     the passband stays flat and the transition widens past the image
 *     edge (a drooping passband measured worse than either);
 *   - the RX filter is not shortened below kMinImageRejectionDb of image
 *     rejection, even past the budget, and the TX filter then gets the same
 *     span as the RX filter rather than less (with the FFT window at the
 *     sync peak, a matched TX/RX pair measured up to 6 dB better than the
 *     RX filter alone: FFT 64 / 19.2 kHz, -30.1 vs -23.9 dB EVM).
 * `over_budget` reports when the image forced the span past the budget.
 * The spectral mask is otherwise the job of the guard carriers and CP
 * windowing; a forced lpf_taps / tx_lpf_taps sets the length per direction.
 */
ConverterFilterPlan planConverterFilters(const ModemConfig& cfg,
                                         const OFDMParams& ofdm);

// =========================================================================
// Loopback channel model on the real passband stream
// =========================================================================

/**
 * Synthetic FM stereo composite added to the real passband stream. Every level
 * is a fraction of full scale (1.0 = a sample value of 1.0) and 0 leaves the
 * component out. The levels are test parameters; they are not injection
 * percentages of any regulation. The components, with the spectrum each one
 * is built to occupy:
 *   mono   : L+R audio, Gaussian noise band-limited to 50 Hz to 15 kHz
 *            (Kaiser lowpass with its -6 dB point at 15 kHz, 2nd-order
 *            Butterworth highpass at 50 Hz); level = RMS of the component.
 *   pilot  : sine at 19 kHz; level = peak amplitude.
 *   stereo : L-R audio (noise shaped like the mono component) times a
 *            suppressed 38 kHz carrier locked to the pilot, so it occupies
 *            23 to 53 kHz; level = RMS of the audio before the carrier.
 *   rds    : RDS-like: random bits at 1187.5 bit/s, each sent as one period of
 *            a sine (a smooth biphase symbol), on a 57 kHz carrier locked to
 *            the pilot, about 2.4 kHz wide; level = peak amplitude of the
 *            carrier envelope. It carries no RDS framing or coding.
 * A component whose upper edge reaches half the sample rate is refused
 * (std::invalid_argument), never aliased: pilot 19 kHz, mono 15 kHz, stereo
 * 53 kHz, rds 59.4 kHz (57 kHz + 2.4 kHz).
 */
struct FmCompositeConfig {
    double mono_level   = 0.0;
    double pilot_level  = 0.0;
    double stereo_level = 0.0;
    double rds_level    = 0.0;

    bool active() const {
        return mono_level != 0.0 || pilot_level != 0.0 ||
               stereo_level != 0.0 || rds_level != 0.0;
    }
};

/**
 * What a link between two sound cards does to the real passband samples, for
 * the passband loopback (ModemConfig::loopback with complex_loopback off).
 * Every impairment is off at its default. The stages run in this order on the
 * interpolated stream: clock and delay, frequency shift, composite, rising
 * noise, white noise.
 */
struct LoopbackChannelConfig {
    /// Receiver clock error in parts per million of the transmitter's. The
    /// receiver samples the waveform at 1 / (1 + ppm * 1e-6) of the
    /// transmitter's sample interval: positive = the receiver's clock runs
    /// fast, it takes more samples per second of air time, and a carrier at
    /// fc appears at fc * (1 - ppm * 1e-6). On a real passband stream that is
    /// both a sample-rate offset and a carrier offset of -fc * ppm * 1e-6 Hz.
    double clock_ppm = 0.0;
    /// Fixed delay in samples at the passband rate, 0 or more (fractions
    /// allowed): out(t) = in(t - delay).
    double delay_samples = 0.0;
    /// Noise as a per-sample SNR in dB of the real passband stream: mean power
    /// of the transmitted samples over the variance of white Gaussian noise
    /// added to every received sample. Less than or equal to -100 disables
    /// the noise. The signal power is the mean over all samples that are not
    /// exactly zero, so idle time between frames carries the same noise as
    /// the frames do. This is a wideband figure: the noise fills 0 to fs/2
    /// and the receiver keeps only the occupied band, so the SNR inside the
    /// band is higher by about 10 log10((fs / 2) / occupied bandwidth).
    double snr_db = -200.0;
    /// Seed of the noise generator.
    uint32_t seed = 12345;

    /// Sample rate in Hz of the stream the channel sees. Needed by the three
    /// impairments below (they are defined in Hz) and refused when one is on
    /// and this is not above 0. SoundcardModem::setLoopbackChannel fills it
    /// from the transmit sample rate when it is 0.
    double sample_rate_hz = 0.0;
    /// Synthetic FM composite added to the signal; see FmCompositeConfig.
    FmCompositeConfig composite;
    /// Frequency shift in Hz of the whole real passband signal (an SSB
    /// receiver's tuning error): a tone at f appears at f + freq_shift_hz.
    /// Done as an analytic-signal shift with a 255-tap Hilbert FIR, so it adds
    /// a fixed delay of 127 samples. The image (the tone at |f - shift|) is
    /// not removed completely; the measured rejection is in the test and the
    /// handoff. |shift| must be below sample_rate_hz / 2.
    double freq_shift_hz = 0.0;
    /// A drift of the shift, in Hz per second, on top of freq_shift_hz: the
    /// shift at time t (seconds of input from the first sample) is
    /// freq_shift_hz + freq_shift_ramp_hz_per_s * t, and the phase is
    /// continuous (the integral of it). The same analytic-signal shift is
    /// used, so the 127-sample delay applies. 0 = no drift, and the output is
    /// then bit for bit what it was before this field existed. Needs
    /// sample_rate_hz like the shift does; process() throws when the shift has
    /// grown to half the sample rate or more.
    double freq_shift_ramp_hz_per_s = 0.0;
    /// Noise whose power density rises 6 dB per octave (amplitude proportional
    /// to frequency), the shape an FM discriminator gives. The level is the
    /// one-sided amplitude density in full-scale units per square root of Hz at
    /// fm_noise_ref_hz: the noise power in a band df around f is
    /// fm_noise_density^2 * (f / fm_noise_ref_hz)^2 * df. Made by filtering
    /// white noise with a 129-tap Kaiser-windowed FIR differentiator; the
    /// slope achieved is measured in frontend_test. 0 = off.
    double fm_noise_density = 0.0;
    /// Reference frequency in Hz for fm_noise_density, above 0 and below half
    /// the sample rate when the noise is on.
    double fm_noise_ref_hz = 0.0;

    bool active() const {
        return clock_ppm != 0.0 || delay_samples != 0.0 || snr_db > -100.0 ||
               composite.active() || freq_shift_hz != 0.0 || freq_shift_ramp_hz_per_s != 0.0 ||
               fm_noise_density != 0.0;
    }
};

/**
 * Channel model for loopback: clock offset, fixed fractional delay and AWGN on
 * a real sample stream, block by block. The clock offset and the delay are
 * done by one windowed-sinc interpolator (Kaiser window, 32 taps each side of
 * the output instant, 4096 fractional phases, cutoff 0.46 of the sample
 * rate: measured on tones, the gain is 1.0000 up to 0.396 fs with an error
 * against the ideal delayed tone below 2e-5 of the amplitude, and 0.54 at
 * 0.458 fs, so keep the band below about 0.4 fs; the phase table limits the
 * error at 12 kHz / 48 kHz to 1e-4 of the amplitude). The read position is carried across calls as a double
 * that never leaves [0, 1) plus an integer, so a stream of any length runs
 * without a seam, and the history kept is a fixed 64 samples plus the block
 * being processed, so memory is bounded. Output length per call is the input
 * length divided by the step, rounded by the running position: over many
 * calls the output count tracks input * (1 + ppm * 1e-6).
 */
class LoopbackChannel {
public:
    explicit LoopbackChannel(const LoopbackChannelConfig& cfg);
    ~LoopbackChannel();
    LoopbackChannel(LoopbackChannel&&) noexcept;
    LoopbackChannel& operator=(LoopbackChannel&&) noexcept;

    /** Process `count` input samples and append the output samples that are
     *  now computable to `out` (cleared first). */
    void process(const float* in, size_t count, std::vector<float>& out);

    const LoopbackChannelConfig& config() const { return cfg_; }
    /** Samples read and written so far. */
    uint64_t samplesIn()  const { return n_in_; }
    uint64_t samplesOut() const { return n_out_; }

    static constexpr size_t kHalfTaps = 32;
    static constexpr size_t kPhases   = 4096;

private:
    LoopbackChannelConfig cfg_;
    std::vector<float>    table_;      ///< kPhases + 1 rows of 2 * kHalfTaps
    std::vector<float>    hist_;       ///< input not yet fully consumed
    int64_t               hist_base_ = 0;  ///< absolute index of hist_[0]
    int64_t               pos_int_   = 0;  ///< next output instant, integer part
    double                pos_frac_  = 0.0;
    double                step_      = 1.0;
    uint64_t              n_in_      = 0;
    uint64_t              n_out_     = 0;
    double                sig_energy_ = 0.0;   ///< sum of squares, nonzero samples
    uint64_t              sig_count_  = 0;
    std::mt19937          rng_;
    struct Impairments;                       ///< shift, composite, rising noise
    std::unique_ptr<Impairments> imp_;        ///< null when none is on
};

// =========================================================================
// Soundcard Modem
// =========================================================================

class SoundcardModem {
public:
    SoundcardModem(const ModemConfig& cfg, const OFDMParams& ofdm_params);
    ~SoundcardModem();

    // Non-copyable
    SoundcardModem(const SoundcardModem&) = delete;
    SoundcardModem& operator=(const SoundcardModem&) = delete;

    // ----- TX (transmit) -----

    /** Queue complex baseband samples for transmission.
     *  Samples are upconverted to center_freq and sent to soundcard.
     *
     *  With enable_tx_ramp, the first call after a key-up (construction,
     *  reset() or endTransmission()) puts txLeadInSamples() samples of
     *  extra short training periods ahead of `baseband` and ramps the
     *  carrier up over the first txRampSamples() of them, so no sample of
     *  `baseband` is attenuated. The lead-in is copies of one period of the
     *  buffer's own short training block (the buffer must start with a
     *  preamble: three or more periods of N/4 samples that repeat); a
     *  buffer that does not is ramped in place as before and counted in
     *  keyUpsWithoutLeadIn(). The return value counts the lead-in. */
    size_t transmit(const ComplexBuf& baseband);

    /** Queue raw real passband samples (already upconverted). */
    size_t transmitRaw(const float* samples, size_t count);

    /** Freeze the AGC gain (call on frame acquisition) or let it track
     *  again (call on loss of lock). While the gate is closed the squelch
     *  holds the gain too, so the AGC cannot ride the idle noise floor up. */
    void agcLock(bool on) {
        agc_locked_ = on;
        if (!on) burst_hold_left_ = 0;   // a release ends the burst hold too
    }
    bool agcLocked() const { return agc_locked_; }

    /** The real samples the last receive() read, as the converter delivered
     *  them: ahead of the RX gain, the DC blocker, and the AGC. The complex
     *  baseband loopback has no converter and leaves `samples` at 0. */
    struct InputLevel {
        size_t   samples     = 0;
        double   mean_square = 0.0;
        uint64_t clipped     = 0;   ///< samples at or above routing::kCaptureClipLevel
    };
    const InputLevel& inputLevel() const { return input_level_; }

    /** Set the AGC gain-update granularity, in samples at the CAPTURE rate.
     *  The constructor already sets this to one OFDM symbol; use this hook
     *  when the engine wants a different alignment (e.g. after an OFDM
     *  parameter change). 0 restores the OFDM symbol length. */
    void setAgcBlockSize(size_t samples);
    size_t agcBlockSize() const;

    /** Signal end-of-transmission (key-off). When the TX power ramp is
     *  enabled, this emits txLeadOutSamples() samples: first the rest of the
     *  last frame still inside the converter filters, then the cyclic
     *  continuation of the last symbol body with a raised-cosine fade to
     *  zero, so the frames are never truncated and the carrier ramps DOWN
     *  instead of being cut at full amplitude (which radiates broadband
     *  splatter). It then clears the transmit converter state, so the next
     *  key-up starts from silence. Must be called by the engine when TX
     *  transitions on->off. No-op when the ramp is disabled or nothing was
     *  sent since the last key-off. */
    void endTransmission();

    /** Ramp length at the transmit rate (samples). 0 without the ramp. */
    size_t txRampSamples() const { return cfg_.enable_tx_ramp ? tx_ramp_len_ : 0; }
    /** Samples (at the transmit rate) a key-up puts ahead of the first
     *  buffer: a whole number of short training periods covering the ramp and
     *  the transmit filters' span, so the filters are settled when the first
     *  sample of the buffer arrives. 0 without the ramp. */
    size_t txLeadInSamples() const;
    /** Samples (at the transmit rate) endTransmission() emits after the last
     *  sample sent: the converter span, then the ramp. 0 without the ramp. */
    size_t txLeadOutSamples() const;
    /** Key-ups whose first buffer did not start with a short training block
     *  and so were ramped in place (the legacy behavior). The burst path
     *  should keep this at 0. */
    uint64_t keyUpsWithoutLeadIn() const { return keyups_without_lead_in_; }

    // ----- RX (receive) -----

    /** Receive complex baseband samples.
     *  Reads from soundcard, AGC, downconverts from center_freq.
     *  @param max_samples  Max samples to return
     *  @return Received baseband samples (may be fewer than max) */
    ComplexBuf receive(size_t max_samples);

    /** Receive raw real passband samples (before downconversion). */
    size_t receiveRaw(float* samples, size_t max_samples);

    // ----- Loopback (for testing) -----

    /** In loopback mode: directly feed TX output to RX input.
     *  Call this to process queued TX data through the loopback path.
     *  In hardware mode this is a no-op. */
    void processLoopback();

    /** In loopback mode: feed TX output to RX with added AWGN. Each sample
     *  is noised exactly once: the samples queued since the previous call.
     *  @param snr_db  Per-sample SNR in dB (mean signal power of those
     *                 samples over the noise power) — NOT the data-carrier
     *                 Es/N0, which differs by the occupied-band, pilot and
     *                 preamble terms. */
    void processLoopbackAWGN(float snr_db, uint32_t seed = 42);

    /** Passband loopback only: put a channel model (LoopbackChannel) between
     *  the transmit side and receive(). It acts on the real samples read from
     *  the loopback ring, ahead of the receive chain (gain, DC blocker,
     *  squelch, AGC, down-converter), so the receiver sees what a second
     *  sound card would deliver. Samples already read keep the old model; an
     *  inactive configuration removes it. Not for complex loopback (there is
     *  no real stream), where it is ignored. Engine-thread only. */
    void setLoopbackChannel(const LoopbackChannelConfig& cfg);

    // ----- Status -----

    /** Constant delay (samples at the capture rate) the squelch adds to the
     *  receive path so that the samples that open the gate are not zeroed:
     *  attack_samples plus five level-estimator time constants
     *  (5 / ema_alpha). 0 when the squelch is off. The receiver's timing
     *  sees this delay as a constant from the first sample. */
    size_t squelchDelaySamples() const { return sq_delay_; }
    /** Burst starts the receive path has seeded the AGC for, and whether the
     *  gain is being held after a seed (until the engine locks and then
     *  releases it, the gate closes, or kBurstHoldSeconds pass). */
    uint64_t burstSeeds() const { return burst_seeds_; }
    bool     agcBurstHold() const { return burst_hold_left_ > 0; }
    /// Longest the AGC stays frozen after a burst seed when no lock arrives.
    static constexpr double kBurstHoldSeconds = 2.0;

    float agcGainDB()     const;
    float agcSignalLevel() const;
    bool  isLoopback()     const { return cfg_.loopback; }

    /// Live RX-gain update (applied in receive()) without a full modem rebuild,
    /// so dragging the Tuning panel's RX-gain slider is smooth instead of
    /// triggering a DSP teardown/reinit per step. Engine-thread only.
    void  setRxGainDb(float db) { cfg_.rx_gain_db = db; }

    void reset();

    const ModemConfig& config() const { return cfg_; }

    /** Rates the three stages actually run at (Hz). Equal unless
     *  `enable_resampler` is on. */
    uint32_t txRate()   const { return tx_rate_; }
    uint32_t rxRate()   const { return rx_rate_; }
    uint32_t ofdmRate() const { return ofdm_rate_; }

    /** The converter filters in use and how they were chosen (lengths,
     *  edges, image rejection, share of the cyclic prefix). */
    const ConverterFilterPlan& filterPlan() const { return filter_plan_; }

    /** Access TX ring buffer (for hardware audio device to read from) */
    RingBuffer& txRing() { return tx_ring_; }

    /** Access RX ring buffer (for hardware audio device to write to) */
    RingBuffer& rxRing() { return rx_ring_; }

    /** Diagnostic accessor: bytes pending in the loopback ring. */
    size_t loopbackRingAvailable() const { return loopback_ring_.available(); }

private:
    ModemConfig cfg_;
    OFDMParams  ofdm_p_;

    // Rates each stage runs at. Without a resampler all three are
    // cfg_.sample_rate; with one, the mixers run at the audio rates and the
    // OFDM modem at ofdm_rate_.
    uint32_t tx_rate_;
    uint32_t rx_rate_;
    uint32_t ofdm_rate_;

    // Declared before the converters: downconv_ is built from it.
    ConverterFilterPlan filter_plan_;

    IQUpconverter   upconv_;
    IQDownconverter downconv_;
    AGC             agc_;

    // Phase 1 live primitives — instantiated regardless; feature flags in
    // ModemConfig gate whether they actually mutate the signal.
    DCBlocker       dc_blocker_;
    IQBalance       iq_balance_;
    Squelch         squelch_;
    PowerRamp       tx_ramp_;
    // Keying state (only with cfg_.enable_tx_ramp). tx_tail_ holds the last
    // fft_size baseband samples sent (the last symbol body, which is cyclic)
    // for the lead-out; the lead-in and lead-out lengths are fixed at
    // construction.
    bool        tx_keyed_ = false;
    ComplexBuf  tx_tail_;
    size_t      tx_ramp_len_       = 0;   ///< ramp, transmit-rate samples
    size_t      tx_span_           = 0;   ///< converter span, transmit-rate samples
    size_t      lead_in_periods_   = 0;   ///< short periods ahead of a burst
    uint64_t    keyups_without_lead_in_ = 0;

    // Rational resamplers between OFDM rate and audio rate. Allocated only
    // when `enable_resampler` is on and the rates differ.
    std::unique_ptr<RationalResampler> tx_resampler_;
    std::unique_ptr<RationalResampler> rx_resampler_;

    // Ring buffers for audio thread communication
    RingBuffer tx_ring_;    // TX: main thread writes, audio thread reads
    RingBuffer rx_ring_;    // RX: audio thread writes, main thread reads

    // Loopback buffer (TX passband → RX passband)
    RingBuffer loopback_ring_;

    // Complex baseband loopback buffer (bypasses IQ conversion)
    ComplexBuf complex_loopback_buf_;
    // Samples at the END of complex_loopback_buf_ / loopback_ring_ that
    // processLoopbackAWGN has not noised yet (so a later call never
    // re-noises a sample still waiting for receive()).
    size_t     complex_unnoised_  = 0;
    size_t     passband_unnoised_ = 0;

    // Channel model on the real loopback stream (null = none).
    std::unique_ptr<LoopbackChannel> loopback_channel_;
    std::vector<float>               channel_scratch_;

    // Scratch buffers reused across calls so the RX/TX paths do not
    // allocate per buffer.
    ComplexBuf         resample_scratch_;

    // Engine-requested AGC freeze (acquisition lock). Independent of the
    // squelch hold, which is derived per buffer.
    bool agc_locked_ = false;
    InputLevel input_level_;

    // Squelch delay line and burst start (squelch armed only). The detector
    // runs on the arriving samples; the AGC and everything after it see the
    // same samples sq_delay_ later. sq_hist_ is the last sq_delay_ arrived
    // samples (before the AGC).
    size_t              sq_delay_ = 0;
    std::vector<float>  sq_hist_;
    std::vector<float>  sq_comb_;         ///< scratch: history + new samples
    std::vector<float>  sq_gate_;         ///< scratch: nonzero where the gate is open
    std::vector<float>  sq_seed_;         ///< scratch: seed window
    size_t              agc_block_ = 0;   ///< gain-update block, capture-rate samples
    size_t              burst_hold_left_ = 0;   ///< samples of burst hold left
    uint64_t            burst_seeds_ = 0;

    /// Resample (when the rates differ) and upconvert; the shared first half
    /// of transmit() and the lead-out.
    void shapeToPassband(const ComplexBuf& baseband, std::vector<float>& passband);
    size_t writePassband(const std::vector<float>& passband);
    /// The receive path with the squelch armed (see receive()).
    void gateAndSeed(std::vector<float>& passband);
};

} // namespace gw
