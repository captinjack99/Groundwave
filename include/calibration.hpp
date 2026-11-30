/**
 * @file calibration.hpp
 * @brief Level calibration for composite insertion and direct injection:
 *        pilot detector, injection arithmetic, spectrum check, and the
 *        calibration tone.
 *
 * All of it works on real samples at the device rate and in full-scale units
 * (a sample value of 1.0). Levels in dBFS are 20 log10 of a peak amplitude
 * where the name says peak, and 10 log10 of a mean square elsewhere; a power
 * spectral density in dBFS/Hz is 10 log10 of mean square per Hz.
 *
 * Injection is a peak quantity. The operator enters the station's pilot
 * injection in percent; the pilot is a sine, so its measured peak amplitude
 * fixes full-scale units per percent of modulation at this point in the
 * chain. A carrier's injection in percent then sets its peak: the peak of a
 * carrier is the clip level of its peak reducer when one runs, and otherwise
 * the amplitude its real output exceeds with probability 1e-4 (measured). An
 * RMS definition would let an OFDM carrier's peaks run about 10 dB above the
 * stated injection.
 *
 * Threading: none inside. Engine thread only.
 */
#pragma once

#include "types.hpp"
#include "band_plan.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace gw {

// =========================================================================
// Pilot detector
// =========================================================================

/**
 * Measurement of the pilot on the captured composite.
 *
 * Method: blocks of window_s are multiplied by a 4-term Blackman-Harris
 * window and correlated with e^{-j 2 pi f n / fs} at the pilot frequency; the
 * peak amplitude of a block is 2 |sum| / sum(window). Blocks start every
 * hop_s. The reading is the mean amplitude of the blocks of the last
 * average_s. With the defaults (20 ms window, 10 ms hop, 1 s average) the
 * main lobe is +/-200 Hz wide, the equivalent noise bandwidth is 100 Hz
 * (2.0 bins of 50 Hz), sidelobes are at most -92 dB, and a pilot 5 Hz off
 * the nominal frequency reads less than 0.01 dB low (arithmetic on the
 * window). The same correlation at pilot +/- 500 Hz, which lies inside the
 * gap between the mono audio (to 15 kHz) and the stereo subcarrier (from
 * 23 kHz), estimates the noise for the SNR figure. The pilot frequency is
 * read from the phase advance between blocks.
 *
 * Accuracy target, gated in tests/calibration_test.cpp: the amplitude within
 * +/-0.1 dB (+/-1.2 %) and the frequency within 0.1 Hz, at 48 kHz and at
 * 192 kHz, for a pilot at least 30 dB above the noise in the measurement
 * bandwidth, with the synthetic composite (FmCompositeConfig: mono, stereo,
 * and RDS-like components) present. Not checked against a modulation
 * monitor; that needs the bench.
 */
struct PilotDetectorConfig {
    double pilot_hz      = 19000.0;
    double window_s      = 0.020;
    double hop_s         = 0.010;
    double average_s     = 1.0;
    double noise_offset_hz = 500.0;   ///< noise reference at pilot +/- this
    double min_snr_db    = 20.0;      ///< below this the pilot is reported absent
};

struct PilotReading {
    bool   valid   = false;      ///< average_s of blocks have been measured
    bool   present = false;      ///< valid and snr_db >= min_snr_db
    double amplitude_fs  = 0.0;  ///< peak amplitude, full-scale units
    double amplitude_dbfs_peak = -200.0;
    double frequency_hz  = 0.0;
    double snr_db        = 0.0;  ///< pilot power over the noise reference, in the measurement bandwidth
    double spread_db     = 0.0;  ///< standard deviation of the block amplitudes, dB
    size_t blocks        = 0;
    /// Empty when present. Otherwise one of: "The pilot measurement needs
    /// %.3g s of composite; %.3g s have been measured." or "No pilot at
    /// %.6g Hz: it is %.1f dB above the noise near it (at least %.1f dB is
    /// needed). Check that the composite input carries the stereo pilot."
    std::string problem;
};

class PilotDetector {
public:
    /** Throws std::invalid_argument: "The pilot detector needs a device rate
     *  above twice the pilot frequency plus the noise offset (rate %u Hz,
     *  pilot %.6g Hz)." or "The pilot detector's window, hop, and average
     *  must be above 0 s, with the hop at most the window and the average at
     *  least the window." */
    PilotDetector(uint32_t device_rate_hz, const PilotDetectorConfig& cfg);
    ~PilotDetector();
    PilotDetector(PilotDetector&&) noexcept;
    PilotDetector& operator=(PilotDetector&&) noexcept;
    PilotDetector(const PilotDetector&) = delete;
    PilotDetector& operator=(const PilotDetector&) = delete;

    /** Composite samples at the device rate, any block size. */
    void process(const float* x, size_t n);
    PilotReading reading() const;
    /** Equivalent noise bandwidth of one block, Hz. */
    double measurementBandwidthHz() const;
    void reset();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// =========================================================================
// Injection arithmetic
// =========================================================================

/** Full-scale units per percent of modulation at this point of the chain. */
struct InjectionReference {
    bool   ok = false;
    std::string refusal;            ///< a sentence a user can act on; empty when ok
    double fs_per_percent = 0.0;    ///< peak full-scale units per percent
    double reference_percent = 0.0; ///< what the operator entered
    double reference_peak_fs = 0.0; ///< what was measured or sent
    /// Volts per percent when the converter's full-scale peak voltage is
    /// known (> 0), else 0. Display only.
    double volts_per_percent = 0.0;
};

/**
 * Reference from the pilot: fs_per_percent = amplitude_fs / pilot_percent.
 * Refused: "The pilot was not measured: <reading.problem>" when
 * !reading.present; "The pilot injection must be between 0 and 100 %
 * (entered %.6g %)." when pilot_percent is not in (0, 100].
 * `full_scale_volts_peak` <= 0 leaves volts_per_percent at 0.
 */
InjectionReference injectionFromPilot(const PilotReading& reading, double pilot_percent,
                                      double full_scale_volts_peak);

/**
 * Reference from the calibration tone in direct mode: the operator reads
 * `monitor_percent` on the station's modulation monitor while the tone of
 * peak `tone_peak_fs` plays. Refused like injectionFromPilot for a percent
 * outside (0, 100] or a peak outside (0, 1].
 */
InjectionReference injectionFromTone(double tone_peak_fs, double monitor_percent,
                                     double full_scale_volts_peak);

/**
 * Linear gain that puts a carrier's peak at `carrier_percent` injection.
 * `peak_at_unit_gain_fs` is the carrier's peak at the device with its level
 * gain at 1 (peakFromClipLevel() or measuredPeak()). Returns 0 and sets `why`
 * when the reference is not ok, the percent is not in (0, 100], the peak is
 * not above 0, or the result would put the peak above full scale: "Carrier
 * %zu at %.6g % injection would peak at %.3g of full scale (%.1f dBFS); the
 * converter cannot send it. Lower the injection, or lower the gain ahead of
 * the converter's input." (`carrier_index` is 0-based; the sentence says
 * index + 1.)
 */
double carrierGainForInjection(const InjectionReference& ref, double carrier_percent,
                               double peak_at_unit_gain_fs, size_t carrier_index,
                               std::string& why);

/** Inverse, for display: the injection in percent of a peak in full-scale
 *  units; 0 when the reference is not ok. */
double injectionPercentOf(const InjectionReference& ref, double peak_fs);

/** Peak of a carrier whose peak reducer clips at `papr_db` above its RMS:
 *  rms_fs x 10^(papr_db / 20). The modulator output RMS is fixed for any
 *  allocation, so rms_fs is the carrier's RMS at the device at unit gain. */
double peakFromClipLevel(double rms_fs, double papr_db);

/** Amplitude that |x| exceeds with probability `probability` (default 1e-4)
 *  over the samples given: the (1 - p) quantile of |x|. Needs at least 10 /
 *  probability samples; otherwise returns 0 and sets `why` ("The peak
 *  measurement needs %zu samples; %zu were given."). */
double measuredPeak(const float* x, size_t n, double probability, std::string& why);

// =========================================================================
// Spectrum check
// =========================================================================

enum class SpectrumBandKind : uint8_t { Segment, Guard };

/** One interval to measure, device Hz (real IF composite). */
struct SpectrumBand {
    double low_hz  = 0.0;
    double high_hz = 0.0;
    SpectrumBandKind kind = SpectrumBandKind::Segment;
    size_t carrier = 0;             ///< 0-based carrier index
};

/** Default guard either side of a segment, in subcarrier spacings. */
constexpr double kSpectrumGuardSpacings = 4.0;

/**
 * Segments of one carrier and a guard of `guard_hz` on each side of each
 * segment (clipped at 0 Hz, at half the device rate, and where a guard would
 * enter another segment of the same list). Segments come from the carrier's
 * plan (CarrierSpec::segments) or, for a carrier without a plan, its occupied
 * edges.
 */
std::vector<SpectrumBand> spectrumBandsFor(const std::vector<BandSegment>& segments,
                                           size_t carrier, double guard_hz,
                                           uint32_t device_rate_hz);

/**
 * With every carrier off, the composite in each planned segment and guard.
 *
 * Method: Welch average, Blackman-Harris window, 50 % overlap, FFT length the
 * smallest power of two that gives at least 8 bins in the narrowest band,
 * made longer while the floor has fewer than 32 bins and at least 8 Welch
 * segments would still be averaged (capped at 65536), over average_s. A
 * band's power is the sum of the bins whose centers fall inside it times the
 * bin width, corrected for the window's noise bandwidth.
 *
 * Floor: the floor_percentile (default 0.25) of the PSD over the bins of the
 * Guard bands that
 * no Segment band holds. Segment bins never enter the floor, so a signal that
 * fills a segment cannot raise the reference it is compared with. Any band
 * given with kind Guard counts, so a caller can add a reference band away
 * from every segment (spectrumBandsFor only makes the guards next to a
 * segment). The floor needs at least 32 such bins; with fewer the check does
 * not judge, it refuses: "The spectrum check cannot judge the composite: the
 * guards and reference bands hold only %zu bins at %.4g Hz resolution (at
 * least 32 are needed to find the floor outside the segments). Widen the
 * guards, or add a reference band that is not part of any segment."
 *
 * Refusal threshold: a segment is occupied when its mean PSD is more than
 * segment_excess_db above the floor, or any of its bins is more than
 * tone_excess_db above the floor. An occupied segment refuses to key its
 * carrier, with:
 *   "Carrier %zu is not keyed: segment %.6g to %.6g Hz already holds a signal
 *    (%.1f dBFS in the segment, %.1f dB above the floor of the plan's empty
 *    parts, limit %.1f dB; strongest at %.6g Hz, %.1f dB above the floor).
 *    Check what else is on the composite, or move the segment."
 * A guard over the same thresholds is a note, not a refusal ("The guard %.6g
 * to %.6g Hz next to carrier %zu holds %.1f dB above the floor; the carrier
 * may hear it."). Fewer than 32 bins in all bands together, or a floor at
 * the digital-silence level of -200 dBFS/Hz, is a refusal: "The spectrum
 * check cannot judge the composite: %s." (%s says which.)
 *
 * Limitation, stated: the floor is relative to the guards and reference
 * bands. A signal that fills a segment and every guard and reference band
 * reads as clear, because nothing outside it is left to compare with (the
 * absolute figures are in the result for the operator). A signal that fills
 * the segment but not its guards is refused (measured: a +10 dB noise band
 * in a segment 2.4 kHz wide, guards of 125 Hz, read 1.0 dB above the
 * floor before the floor came from the guards only, and reads 10.6 to 10.8 dB
 * now). Percentile: a flat floor read 1.8 to 2.4 dB over the 10th percentile
 * of the guard bins (5 kHz segment, guards of 78 Hz, 4 seeds), 0.6 to 1.7 dB
 * over the 25th, and -0.1 to 0.4 dB over the median; the 25th is the default so
 * the 6 dB limit is not eaten by estimator spread, while a guard that is half
 * occupied still leaves the quieter guard to set the floor.
 */
struct SpectrumCheckConfig {
    double average_s          = 2.0;
    double segment_excess_db  = 6.0;
    double tone_excess_db     = 20.0;
    double floor_percentile   = 0.25;   ///< was 0.10 while the floor included segment bins
};

struct SpectrumBandPower {
    SpectrumBand band;
    double power_dbfs          = -200.0;
    double mean_psd_dbfs_hz    = -200.0;
    double peak_psd_dbfs_hz    = -200.0;
    double peak_hz             = 0.0;
    double excess_db           = 0.0;   ///< mean PSD over the floor
    double peak_excess_db      = 0.0;   ///< strongest bin over the floor
    bool   occupied            = false;
};

struct SpectrumCheckResult {
    bool   complete = false;            ///< average_s of samples measured
    bool   clear    = false;            ///< complete and no segment occupied
    double floor_psd_dbfs_hz = -200.0;
    double resolution_hz     = 0.0;     ///< bin width
    std::vector<SpectrumBandPower> bands;
    std::string refusal;                ///< first refusal (empty when clear)
    std::vector<std::string> notes;
};

class SpectrumCheck {
public:
    /** Throws std::invalid_argument for a device rate of 0, an empty band
     *  list, a band outside (0, rate / 2) or with low >= high, or a config
     *  value out of range (average_s <= 0, thresholds <= 0, percentile
     *  outside (0, 0.5]). */
    SpectrumCheck(uint32_t device_rate_hz, const std::vector<SpectrumBand>& bands,
                  const SpectrumCheckConfig& cfg);
    ~SpectrumCheck();
    SpectrumCheck(SpectrumCheck&&) noexcept;
    SpectrumCheck& operator=(SpectrumCheck&&) noexcept;
    SpectrumCheck(const SpectrumCheck&) = delete;
    SpectrumCheck& operator=(const SpectrumCheck&) = delete;

    /** Composite samples at the device rate, carriers off. Samples past
     *  average_s are ignored until reset(). */
    void   process(const float* x, size_t n);
    bool   complete() const;
    size_t samplesNeeded() const;       ///< total device samples for average_s
    SpectrumCheckResult result() const;
    void   reset();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// =========================================================================
// Calibration tone (direct mode)
// =========================================================================

/**
 * A sine at the carrier's center at a stated peak level, so the operator can
 * set injection on the station's modulation monitor when there is no
 * composite to measure. The carrier sent later at the same gain chain has
 * its peak (as defined above) equal to the tone's peak when its level is set
 * with carrierGainForInjection() from injectionFromTone().
 *
 * Numerical guarantees: phase accumulated in double precision, frequency
 * exact to double precision, peak within 1e-6 of 10^(level / 20) relative
 * (measured over 1 s); start and stop ramp over ramp_s with the PowerRamp
 * shape; after stop() and the ramp, exact zeros.
 */
struct CalibrationToneConfig {
    double frequency_hz     = 0.0;
    double level_dbfs_peak  = -20.0;   ///< refused above 0
    double ramp_s           = 0.005;
    bool   complex_output   = false;   ///< I/Q route: e^{j 2 pi f n / fs}
};

class CalibrationTone {
public:
    /** Throws std::invalid_argument: "The calibration tone must lie between
     *  0 Hz and half the device rate (%.6g Hz asked, device %u Hz)." (real),
     *  "... between minus and plus half the device rate ..." (complex), or
     *  "The calibration tone level must be at most 0 dBFS peak (%.3g asked)." */
    CalibrationTone(uint32_t device_rate_hz, const CalibrationToneConfig& cfg);

    void start();
    void stop();
    bool active() const;            ///< sounding or ramping

    /** Write n samples (overwrite, not add). */
    void generate(float* out, size_t n);
    void generate(ComplexSample* out, size_t n);

    double peakFs() const;          ///< 10^(level / 20)
    const CalibrationToneConfig& config() const { return cfg_; }

private:
    CalibrationToneConfig cfg_;
    uint32_t rate_      = 0;
    double   phase_     = 0.0;     ///< cycles, in [0, 1)
    double   step_      = 0.0;     ///< cycles per sample
    double   amplitude_ = 0.0;
    uint32_t ramp_len_  = 0;
    uint32_t ramp_pos_  = 0;
    bool     keyed_     = false;
};

} // namespace gw
