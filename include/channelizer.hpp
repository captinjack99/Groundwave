/**
 * @file channelizer.hpp
 * @brief Per-carrier front end: device-rate samples to the carrier's complex
 *        baseband at its OFDM rate and back, with squelch, AGC, and burst start.
 *
 * Receive, per carrier (RxChannelizer):
 *
 *   device-rate input (real IF channel, or complex I/Q pair)
 *     -> mixer: NCO at -center_hz, phase continuous, retunable while running
 *     -> channel lowpass at the device rate, decimating by M when the device
 *        rate is a whole multiple of the OFDM rate; otherwise not decimating,
 *        followed by a rational L/M resampler to the OFDM rate
 *     -> squelch detector (in-band level, before the AGC) and its delay line
 *     -> AGC (block stepped, seed step at burst start, burst hold, freeze)
 *     -> complex baseband at the OFDM rate, for CarrierRx
 *
 * Transmit, per carrier (TxChannelizer):
 *
 *   complex baseband at the OFDM rate (CarrierTx)
 *     -> level gain
 *     -> lead-in (key-up) and lead-out (key-down), each ramped
 *     -> interpolation to the device rate (zero-stuffing filter by L when the
 *        device rate is a whole multiple, rational resampler otherwise)
 *     -> mixer: NCO at +center_hz; real output = Re{x e^{+j w n}} for a real
 *        IF route, complex output for an I/Q route
 *
 * Neither class knows about devices, channels, or other carriers. The routing
 * layer (routing.hpp) hands each carrier its capture stream and sums the
 * playback streams. The squelch and the AGC see only the carrier's own band,
 * so a composite whose other components are far above the carrier does not
 * drive them.
 *
 * Units. Frequencies are Hz. "Baseband Hz" is the one-sided distance from the
 * carrier center after the mixer. Sample counts say which rate they are at:
 * "device samples" or "OFDM samples". Levels in dBFS are 10 log10 of a mean
 * square relative to a sample value of 1.0 (a full-scale sine reads -3.01
 * dBFS). For a real input the in-band level is reported as the power of the
 * in-band part of the real signal, which is half the power of the complex
 * output of a unit-gain mixer (the mixer doubles the amplitude to keep a
 * real tone of amplitude A at complex amplitude A).
 *
 * Threading: none inside. Each object is used from one thread at a time (the
 * engine thread). No call blocks, allocates after construction except to grow
 * the caller's output vector, or takes a lock.
 */
#pragma once

#include "types.hpp"
#include "band_plan.hpp"
#include "iq_converter.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace gw {

// =========================================================================
// Rules the channel filters are chosen by
// =========================================================================

namespace channelizer {

/// Design attenuation of every channel filter (Kaiser window). For a Kaiser
/// design it is also the passband ripple: 50 dB is within +/-0.03 dB.
constexpr float kAttenDb = 50.f;

/// Combined transmit plus receive filter span allowed, as a fraction of the
/// cyclic prefix. Each direction gets half of it first. The rest of the cyclic
/// prefix is left for the channel's own delay spread and for timing error.
constexpr float kCpFraction = 0.5f;

/// A filter whose stop edge is the mixing image, the interpolation image, or
/// the decimation alias is never shortened below the length that removes this
/// much of it (power average over the image band), even past the budget. Past
/// the budget the plan says so in `notes`; it is not refused.
constexpr float kMinImageRejectionDb = 30.f;

/// A receive filter whose stop edge is a keep-out or a neighbor carrier must
/// remove at least this much of it (power average over the stop band
/// [stop_edge, stop_edge + 2 x pass_edge]) inside the whole kCpFraction x CP
/// span, or the plan is refused.
constexpr float kMinForeignRejectionDb = 30.f;

/// The wide receive filter (the one used while the receiver searches, passband
/// to the pass edge plus the acquisition range) must remove at least this much
/// of the same foreign band, or the plan is refused. Lower than the narrow
/// floor because the receiver only has to find the carrier through it; the
/// engine narrows the filter at lock. Measured through CarrierRx with the
/// neighbor 10 dB stronger than the wanted carrier, noise at the QPSK 1/2
/// 1 % point plus 3 dB (Es/N0 5.38 dB), both carriers offset 0.8 x range
/// toward each other, 20 bursts of two frames a point, FFT 128 at 24 kHz,
/// spacing 187.5 Hz, range 312.5 Hz (channelizer_test --full wideacq): lock
/// and complete decode hold in 20 of 20 bursts from 12.1 dB of wide rejection
/// up; at 10.0 dB 20 of 20 lock and 8 of 20 decode completely, at 7.6 dB
/// 11 of 20 lock; with the neighbor at equal power every burst decodes down
/// to 5.9 dB; with the wanted carrier silent the receiver never acquires the
/// neighbor (0 of 20 at every rejection tried, down to 5.9 dB, neighbor 10 dB
/// stronger). 20 dB leaves 7.9 dB over the complete-decode point.
constexpr float kMinWideForeignRejectionDb = 20.f;

/// The most interference a neighbor carrier may put into the receiver's band,
/// as a power ratio to the wanted carrier, summing what the receive filter
/// leaves of the neighbor's band and what the neighbor's own transmit filter
/// leaves of its interpolation image (which lies on the receiver's band when the
/// OFDM rate is below the device rate). 64-QAM 2/3 loses 1 % of its codewords at
/// 14.93 dB (Es/N0); interference 13.3 dB below that threshold costs 0.2 dB of
/// it (I/N = 0.047). Measured against the whole link in channelizer_test: the
/// interference of two equal carriers is within 1 dB of the sum of the two
/// figures at gaps of 36 spacings and more.
/// Used when the caller states no mode (ChannelFilterRequest::required_rejection_db
/// is 0). A caller that states its carrier's highest mode passes that mode's own
/// figure instead (see kInterferenceMarginDb).
constexpr float kMaxNeighborInterferenceDb = 28.2f;

/// Margin over a mode's required Es/N0 that an interferer must stay below: the
/// rejection a receive filter owes an interferer of equal power is the mode's
/// required Es/N0 (linkModeRequiredEsN0Db) plus this. An interferer I/N =
/// 10^((S - R)/10) with R = S + 16.3 dB is 0.0233 of the noise, which moves the
/// mode's 1 % point by 10 log10(1 + 0.0233) = 0.1 dB, per interferer. The figures
/// at the code's own thresholds: QPSK 1/2 19.6 dB, 64-QAM 2/3 32.2 dB, 1024-QAM
/// 8/9 48.1 dB, 4096-QAM 9/10 54.5 dB.
constexpr float kInterferenceMarginDb = 16.3f;

/// Margin a carrier's transmit filter keeps over the rejection of its interpolation
/// image that the strictest receiver beside it needs: the image gets half of that
/// receiver's interference budget (3 dB), the receive leftover and the skirt the rest.
constexpr float kTxImageHeadroomDb = 3.f;

/// Added to the modeled skirt of a neighbor's transmitted spectrum (neighborSkirtDb):
/// measured against the model on FFT 256 bursts at 48 kHz with prefixes of 32, 64, and
/// 128 samples, the model came out 2.4 dB too low at worst (and 1.5 dB too high at
/// best); the margin makes the figure an upper bound.
constexpr float kSkirtModelMarginDb = 2.5f;

/// Margin over the worst-offset leakage sum of rxLeakageReliefDb() and rxLeftoverLin(): the sum
/// takes the worst offset of every neighbor tone against the receiver's bins and samples the
/// neighbor's band and the bins on a grid. Measured on the interference in the carrier's band
/// (neighborLeakDb) at the smallest gaps the rule accepts for 1024-QAM 8/9, FFT 128 and 256,
/// prefixes N/8, N/4, N/2, and OFDM rates of 48, 24, and 12 kHz on a 48 kHz device, the leftover
/// term came out up to 2.3 dB above the sum with the earlier 3 dB margin (the receive part of
/// the measured figure with the neighbor's own skirt taken out: -48.9 dB against the sum's
/// -51.2 dB, FFT 256, prefix 32, 80 spacings); 5.5 dB keeps the sum at or above the measurement
/// at every such point.
constexpr float kRxLeakageMarginDb = 5.5f;

/// Most relief rxLeakageReliefDb() gives, dB.
constexpr float kMaxRxLeakageReliefDb = 40.f;

/// Longest receive or transmit filter, in device samples.
constexpr size_t kMaxTaps = 1023;

/** The image floor of the highest mode of the table, dB: requiredRejectionDb(43, 0, false), rounded up. */
constexpr double kMostImageFloorDb = 54.5;

/// Largest whole-number device-to-OFDM rate factor (derivePlan's range).
constexpr uint32_t kMaxDecimation = 64;

/// Largest numerator or denominator of a reduced rational rate factor that the
/// RationalResampler converts. 160 covers the 44.1 kHz and 48 kHz families:
/// 48000/44100 = 160/147, 48000/88200 = 80/147, 48000/176400 = 40/147,
/// 44100/48000 = 147/160. A pair with a larger term goes through the
/// ExactRatioResampler instead; every pair within this limit keeps the
/// RationalResampler.
constexpr uint32_t kMaxRationalTerm = 160;

/// Largest ratio of the OFDM rate to the device rate the ExactRatioResampler
/// converts (the RationalResampler's own range, terms to 160, is not narrowed).
constexpr uint32_t kMaxUpsampling = 64;

/// Stopband of the ExactRatioResampler, dB. It is a ratio-independent floor:
/// 4096-QAM 9/10 needs 38.2 dB, and the stage's measured spurious floor is
/// 90 dB or lower below the tone.
constexpr double kExactStageAttenDb = 80.0;

/// Default key-up and key-down ramp duration.
constexpr double kDefaultRampSeconds = 0.005;

} // namespace channelizer

// =========================================================================
// Rate factor
// =========================================================================

/**
 * How the device rate maps onto a carrier's OFDM rate.
 *
 * Three forms: whole-number decimation, the rational factor, and, for every
 * other pair of positive rates whose OFDM rate is at most
 * channelizer::kMaxUpsampling times the device rate, the exact stage:
 *   - whole-number decimation: device = M x OFDM, M from 1 to
 *     channelizer::kMaxDecimation (`decimation` = M, `up` = 1, `down` = M);
 *   - a rational factor: OFDM / device = up / down after reduction by the
 *     greatest common divisor, up above 1, both terms at most
 *     channelizer::kMaxRationalTerm (`decimation` = 0, `exact_ratio_stage`
 *     false): the RationalResampler;
 *   - any other pair (a term above kMaxRationalTerm, or a whole-number
 *     decimation above kMaxDecimation): the ExactRatioResampler
 *     (`decimation` = 0, `exact_ratio_stage` true). The ratio is never
 *     approximated: its output instants are exact.
 */
struct RateFactor {
    bool        ok = false;
    std::string refusal;            ///< a sentence a user can act on; empty when ok
    uint32_t    device_rate_hz = 0;
    uint32_t    ofdm_rate_hz   = 0;
    uint32_t    decimation = 0;     ///< M for whole-number decimation, 0 for rational
    uint32_t    up   = 1;           ///< L of OFDM / device = L / M after reduction
    uint32_t    down = 1;           ///< M of OFDM / device = L / M after reduction
    /// True when the stage between the filter and the OFDM rate is the
    /// ExactRatioResampler (a reduced term above kMaxRationalTerm, or a
    /// whole-number decimation above kMaxDecimation); false for the
    /// RationalResampler and for whole-number decimation.
    bool        exact_ratio_stage = false;
};

/**
 * Classify a device and OFDM rate pair. Never throws.
 *
 * Refusals (exact sentences, numbers filled in):
 *   - either rate 0: "The device rate and the OFDM rate must both be above
 *     0 Hz (device %u Hz, OFDM %u Hz)."
 *   - a pair outside the first two forms with the OFDM rate above 64 times the
 *     device rate: "The OFDM rate of %u Hz is
 *     more than 64 times the device rate of %u Hz, which the channelizer
 *     does not convert. Choose an OFDM rate of at most 64 times the device
 *     rate."
 */
RateFactor planRateFactor(uint32_t device_rate_hz, uint32_t ofdm_rate_hz);

// =========================================================================
// Channel filter plan
// =========================================================================

/** What set a filter's stop edge (the nearest of them wins). */
enum class StopEdgeSource : uint8_t {
    None,       ///< nothing within the device band: pass-through
    Image,      ///< real input: the mixing image at D - pass, D = min(2 fc, fs - 2 fc)
    Alias,      ///< what folds onto the band at the OFDM rate: ofdm_rate - pass
    KeepOut,    ///< a keep-out segment of the carrier's plan
    Neighbor    ///< another carrier's occupied band, widened by its acquisition range
};

/** Inputs of planChannelFilters(). All frequencies in Hz. */
struct ChannelFilterRequest {
    uint32_t device_rate_hz = 0;
    uint32_t ofdm_rate_hz   = 0;
    /// Mixer frequency at the device: the carrier center for a real IF
    /// route, the offset from the tuned center for an I/Q route (usually 0).
    double   center_hz      = 0.0;
    /// true for an I/Q pair route (no mixing image exists).
    bool     complex_input  = false;
    /// Narrow passband edge, baseband Hz: the outermost active carrier plus
    /// one subcarrier spacing (channelPassEdgeHz()).
    double   pass_edge_hz   = 0.0;
    /// Carrier-offset acquisition range, Hz either side. While the receiver
    /// searches, the passband edge is pass_edge_hz + this (the wide filter).
    double   acquisition_range_hz = 0.0;
    /// Nearest foreign signal, baseband Hz from the carrier center
    /// (nearestForeignEdgeHz()); 0 = none. The filter is a real-coefficient
    /// lowpass after the mixer, so it is symmetric: the nearer side sets it.
    double   foreign_edge_hz = 0.0;
    StopEdgeSource foreign_source = StopEdgeSource::None;   ///< KeepOut or Neighbor when foreign_edge_hz > 0
    /// Cyclic prefix, OFDM samples (OFDMParams::cpLength()).
    size_t   cp_samples = 0;
    /// Non-zero: force that many device-sample taps (made odd; 1 = no filter;
    /// above channelizer::kMaxTaps cut to it). A forced length is not bounded
    /// against the cyclic prefix. The engine passes ModemConfig::lpf_taps and
    /// tx_lpf_taps here for carrier 1.
    size_t   forced_rx_taps = 0;
    size_t   forced_tx_taps = 0;
    /// Rejection the receive filter owes the foreign edge (a keep-out or a
    /// neighbor), dB, power average over the stop band. 0 = today's floor
    /// (kMinForeignRejectionDb 30 dB; checkNeighborGap's kMaxNeighborInterferenceDb).
    /// Above 0 it replaces both, and raises the design attenuation to at least
    /// this plus 6 dB so the Kaiser design can reach it. band_plan.cpp fills it
    /// from the carrier's highest mode.
    double   required_rejection_db = 0.0;
    /// The same for the wide filter (the one used while the receiver searches).
    /// 0 = kMinWideForeignRejectionDb.
    double   wide_required_rejection_db = 0.0;
    /// The same for the mixing image of a real-IF carrier. 0 = required_rejection_db
    /// when that is above 0, else kMinImageRejectionDb. The alias of the OFDM rate
    /// always keeps kMinImageRejectionDb: what folds onto the band is whatever is
    /// declared as a neighbor or a keep-out.
    double   image_required_rejection_db = 0.0;
    /// The rejection the transmit filter owes the interpolation image of the OFDM
    /// rate (the copies of the band at multiples of the OFDM rate), dB, power average
    /// over the image band. 0 = kMinImageRejectionDb (the standard floor, for a
    /// carrier whose image no planned receiver sees: it lands in spectrum nobody
    /// planned). A stated figure never lowers it: the floor is the larger of the
    /// standard one and the stated one, because the image of a real-IF carrier lands in
    /// spectrum nobody planned, and a lenient neighbor (a QPSK carrier asks 22.6 dB)
    /// must not lower what is radiated there. Above the standard floor the filter is
    /// lengthened to meet it, but not past the whole cyclic prefix budget (a longer
    /// transmit filter delays the carrier's own symbols); the plan reports what it
    /// reached in tx_image_rejection_db. band_plan.cpp sets it to the most any
    /// receiver beside the carrier needs of it (CarrierPlan::tx_image_floor_db).
    double   tx_image_required_rejection_db = 0.0;
    /// Subcarrier spacing of this carrier (OFDM rate / FFT size), Hz; 0 = unstated.
    /// Stated with a neighbor as the foreign edge, it lets the plan count the
    /// neighbor's receive leftover the way it reaches the demodulated bins: only
    /// through the leakage of the receiver's FFT window (and, where the OFDM rate
    /// folds the neighbor's band onto the carrier's, in full), see
    /// rxLeakageReliefDb(). The foreign rejection the filter owes then falls by
    /// that relief (never below kMinWideForeignRejectionDb). 0 keeps the full
    /// figure. Every caller that plans a carrier's real filter must state the
    /// same spacing the band plan judged it with, or its filter is longer than
    /// the plan assumed.
    double   subcarrier_spacing_hz = 0.0;
    /// Duration of the neighbor's OFDM symbol (FFT plus prefix), seconds; 0 = the same
    /// as this carrier's. A neighbor whose symbols are shorter than this carrier's puts
    /// more of its energy into the receiver's FFT window through its symbol boundaries
    /// (each subcarrier is a tone cut into pieces of one symbol, its random phase jumping
    /// at every boundary), so rxLeakageReliefDb() gives that much less relief.
    double   foreign_symbol_s = 0.0;
    /// Every keep-out the carrier's plan states, with the rejection each is owed (keepOutFloors()).
    /// foreign_edge_hz is only the nearest foreign signal, which may be another carrier; these are
    /// measured on the filter as built, and the filter is lengthened inside the cyclic prefix budget,
    /// or designed for more rejection, until each floor is met. A plan that cannot is refused.
    std::vector<KeepOutFloor> keep_out;
};

/// The duration of one symbol of a numerology, seconds, for foreign_symbol_s:
/// (OFDM rate / spacing + prefix) / OFDM rate; 0 when a figure is missing.
double symbolSecondsOf(uint32_t ofdm_rate_hz, double subcarrier_spacing_hz, size_t cp_samples);

/**
 * How far below the neighbor's receive leftover the part that reaches this
 * carrier's demodulated bins lies, dB (>= 0), for a request that states
 * subcarrier_spacing_hz, a Neighbor foreign edge and a required rejection; 0
 * otherwise. The neighbor's subcarriers sit at foreign_edge_hz + j x spacing
 * (j = 0 .. 2 kmax) at the receiver; an FFT over N = OFDM rate / spacing
 * samples passes a tone d bins away into a bin with power
 * sin^2(pi d) / (N sin(pi d / N))^2 (periodic in N, so a fold of the band at the
 * OFDM rate is counted at its true distance, and a tone landing on a bin counts
 * in full); the worst offset (sin^2 = 1) is taken, the sum is averaged over the
 * carrier's occupied bins, plus kRxLeakageMarginDb. A neighbor with shorter
 * symbols than this carrier (foreign_symbol_s) takes 20 log10(own symbol / its
 * symbol) dB off the relief: measured against the decoded band, a neighbor with
 * half the symbol length leaked 7 dB more than the tone sum.
 */
double rxLeakageReliefDb(const ChannelFilterRequest& q);

/**
 * What reaches this carrier's demodulated bins of a neighbor's band through the receive filter
 * `rx`, as a power ratio to the carrier's signal at the same density (<= 1). The same tone sum as
 * rxLeakageReliefDb(), but each neighbor tone is weighed by the filter's own gain at its frequency
 * instead of the band's mean: the tones nearest the carrier (where the filter lets the most
 * through) are the ones a fold of the band at the OFDM rate lands in the carrier's bins, so the
 * mean understates them (measured: 1 dB at a 12 kHz OFDM rate on a 48 kHz device, 12.7 kHz
 * between the carriers' centers). Includes kRxLeakageMarginDb and the shorter-symbol term of
 * rxLeakageReliefDb(); never above the filter's gain at the tone nearest the carrier, never more
 * than kMaxRxLeakageReliefDb below the band's mean. A request without the figures
 * rxLeakageReliefDb() needs gets the filter's mean gain over the band (no relief).
 */
double rxLeftoverLin(const ChannelFilterRequest& q, const IQFilterDesign& rx);

/**
 * The filters a carrier's channelizers get, with the numbers they were
 * derived from. Frequencies are baseband Hz; spans and delays are OFDM
 * samples unless the name says device samples.
 */
struct ChannelFilterPlan {
    bool        ok = false;
    std::string refusal;                 ///< a sentence a user can act on; empty when ok
    std::vector<std::string> notes;      ///< non-fatal remarks (over budget for the image)

    RateFactor  rate;

    IQFilterDesign rx_narrow;            ///< after lock: passband to pass_edge_hz
    IQFilterDesign rx_wide;              ///< while searching: passband to wide_pass_edge_hz; same length as rx_narrow
    IQFilterDesign tx;                   ///< interpolation and image filter at the device rate

    double pass_edge_hz      = 0.0;
    double wide_pass_edge_hz = 0.0;      ///< pass_edge_hz + acquisition range
    double rx_stop_edge_hz   = 0.0;      ///< the nearest of image, alias, and foreign edge
    StopEdgeSource rx_stop_source = StopEdgeSource::None;
    double tx_stop_edge_hz   = 0.0;      ///< the nearer of the interpolation image and the mixing image
    StopEdgeSource tx_stop_source = StopEdgeSource::None;

    /// Measured on the final taps (power average over [edge, edge + 2 x
    /// pass_edge_hz], dB, <= 0). The foreign figure is 0 when there is no
    /// foreign edge; the wide figure is the same band through rx_wide.
    double rx_image_rejection_db   = 0.0;
    double rx_foreign_rejection_db = 0.0;
    double rx_wide_foreign_rejection_db = 0.0;
    double tx_image_rejection_db   = 0.0;

    double cp_samples      = 0.0;
    double span_budget     = 0.0;        ///< kCpFraction x cp_samples (both directions together)
    double rx_span         = 0.0;        ///< (rx taps - 1) / device-per-OFDM, plus the rational stage's span
    double tx_span         = 0.0;
    bool   over_budget     = false;      ///< rx_span + tx_span > span_budget (an image floor forced it)
    /// The receive filter removes what the request asked of it: the foreign
    /// edge's required rejection (narrow and wide) when that edge sets the stop
    /// edge, a keep-out's also when the image or the alias is nearer than it,
    /// and the image's when the image sets the stop edge. Always true for a plan
    /// the planner accepted with a foreign edge as above and no forced taps;
    /// false when an image floor hit the longest filter.
    bool   floor_met       = true;
    /// The transmit filter reaches the image floor the request stated above the standard one
    /// (tx_image_required_rejection_db) at both the interpolation image and the mixing image.
    /// False when the span budget stopped its lengthening short; the plan then carries a note
    /// that names the figure it reaches. The image a neighbor really receives is judged by
    /// checkNeighborGap() at the real gap, whatever this says. True when nothing above the
    /// standard floor was asked. A forced length is measured like any other: false when the
    /// forced filter removes less than the floor, and the note says the length was set by hand.
    bool   tx_floor_met    = true;

    /// Group delays the channelizers add, OFDM samples (fractional when the
    /// filter's half span is not a whole number of OFDM samples). The
    /// squelch delay line is separate (RxChannelizer::squelchDelaySamples()).
    double rx_group_delay  = 0.0;
    double tx_group_delay  = 0.0;
};

/**
 * Choose a carrier's channel filters. Never throws.
 *
 * The rule, per direction, at the device rate:
 *   1. The rate factor (planRateFactor) must be supported; its refusal is
 *      returned as is.
 *   2. Receive stop edge S = the nearest of: the mixing image D - P (real
 *      input only, D = min(2 fc, fs - 2 fc), P = pass edge), the alias
 *      ofdm_rate - P (when the OFDM rate is below the device rate), and the
 *      foreign edge. Transmit stop edge = the nearer of the interpolation
 *      image ofdm_rate - P (when the OFDM rate is below the device rate) and
 *      the mixing image D - P (real output only).
 *   3. Length: Kaiser's estimate for the transition P to S at kAttenDb,
 *      odd, at most kMaxTaps. Each direction first gets half of the span
 *      budget kCpFraction x CP and spends it on the narrowest transition that
 *      length gives at kAttenDb, as planConverterFilters() does today (the
 *      passband stays flat; a short filter widens the transition).
 *   4. Image floor: when the stop edge is an image or the alias, a direction
 *      is lengthened until it removes kMinImageRejectionDb, even past the
 *      budget; over_budget and a note report it.
 *   5. Foreign floor: when the stop edge is a keep-out or a neighbor, the
 *      receive filter is lengthened toward kAttenDb at S, up to the whole
 *      budget left after the transmit filter's span. If it then removes less
 *      than kMinForeignRejectionDb, the plan is refused:
 *      "The receive filter that keeps %s %.6g Hz from the carrier center
 *      out of the band needs %.3g OFDM samples, more than the %.3g the
 *      cyclic prefix of %.3g samples allows (it would remove %.1f dB, at
 *      least 30 dB is needed); lengthen the cyclic prefix, or move the band
 *      away from it." (%s = "the keep-out" or "the neighbor carrier"; the
 *      engine prefixes "Carrier N: ".)
 *   6. The wide receive filter has the same length as the narrow one, so the
 *      group delay does not change at the switch; its transition is narrower
 *      by the acquisition range and its rejection at S is reported. With a
 *      foreign stop edge and a range above 0 the wide filter must remove
 *      kMinWideForeignRejectionDb of the same band: the filter is lengthened
 *      within the budget until it does, or the plan is refused ("The wide
 *      receive filter that keeps %s %.6g Hz from the carrier center out of
 *      the band while the receiver searches its acquisition range of %.6g Hz
 *      (passband to %.6g Hz) needs %.3g OFDM samples, more than the %.3g the
 *      cyclic prefix of %.3g samples allows (it would remove %.1f dB, at
 *      least %.0f dB is needed); lengthen the cyclic prefix, reduce the
 *      acquisition range, or move the band away from it."). A wide rejection
 *      under kMinForeignRejectionDb adds a note that gives both figures. When
 *      P + range >= S the plan is refused: "The acquisition range of %.6g Hz
 *      reaches the %s %.6g Hz from the carrier center; reduce the range or
 *      move the band."
 *   7. The rate stage (when the rate is not a whole multiple up to 64) is a
 *      RationalResampler (reduced terms at most kMaxRationalTerm) whose
 *      transition is (0.5 - P / low_rate) of the lower of the two rates and
 *      whose stopband is kAttenDb + 12 dB, or otherwise an ExactRatioResampler
 *      (RateFactor::exact_ratio_stage) with its pass edge at the wide pass
 *      edge, its stop edge at the lower rate's Nyquist frequency, and
 *      kExactStageAttenDb of stopband. Both are flat to P; the stage's span
 *      counts in rx_span and tx_span and its delay in the group delays. The
 *      exact stage's span is 2H input samples and its delay exactly H input
 *      samples, converted to OFDM samples.
 *
 *  The plan is a pure function of the request, and designing it costs 15 to
 *  20 ms, while the band plan asks for the same request again and again (a
 *  gap search, then the check of the placement it found, then every edit of
 *  an unrelated carrier). The result of a request is kept for the next ask:
 *  the last kPlanCacheEntries distinct requests (every field compared bit for
 *  bit), oldest dropped first, safe to call from several threads. A cached
 *  plan is the plan planChannelFiltersUncached() returns for the same request.
 */
ChannelFilterPlan planChannelFilters(const ChannelFilterRequest& req);

/** The design itself, never cached. */
ChannelFilterPlan planChannelFiltersUncached(const ChannelFilterRequest& req);

/** Requests kept by planChannelFilters(). */
constexpr size_t kPlanCacheEntries = 128;

/** The plan with its receive filters filled out to `rx_taps` and its transmit filter to `tx_taps`
 *  with zeros on both sides (a longer filter stays as it is). The responses are the same; the group
 *  delays, and rx_span and tx_span, become those of the held length. Filters of different modes held
 *  to one length can take each other's place in a running converter. For the converters only: what a
 *  mode's filter takes of the cyclic prefix is in the plan before this. */
ChannelFilterPlan holdFilterDelay(ChannelFilterPlan p, size_t rx_taps, size_t tx_taps);

struct ChannelFilterPlanCacheStats {
    uint64_t hits = 0;     ///< requests answered from the cache since the last clear
    uint64_t misses = 0;   ///< requests designed since the last clear
    size_t   entries = 0;  ///< requests held now
};
ChannelFilterPlanCacheStats channelFilterPlanCacheStats();
/** Drop every kept plan and zero the counts. */
void clearChannelFilterPlanCache();

/**
 * The neighbor beside a receiver as its own transmitter sends it: its numerology,
 * its center (same frequency frame as the receiver's), and the request its
 * transmit filter is planned from (its own pass edge, cyclic prefix, rates, and
 * tx_image_required_rejection_db). Its foreign edge and receive floors are not
 * used: only the transmit filter and the spectrum it shapes matter here.
 */
struct NeighborTx {
    ChannelFilterRequest request;
    double spacing_hz = 0.0;       ///< the neighbor's subcarrier spacing
    /// Plan only its transmit filter, as if it had no neighbor of its own (no foreign edge,
    /// no receive floors): the shortest transmit filter its numerology and image floor allow.
    bool tx_only = false;
};

/** What checkNeighborGap() found. */
struct NeighborGapCheck {
    bool ok = false;
    /// The receive filter alone is fine but the neighbor's transmit image
    /// pushes the sum over kMaxNeighborInterferenceDb.
    bool image_limited = false;
    /// The receive filter and the image are fine but the neighbor's own transmitted
    /// spectrum inside this carrier's band pushes the sum over the limit.
    bool skirt_limited = false;
    std::string refusal;          ///< a sentence a user can act on when not ok
    double combined_db = 0.0;     ///< receive leftover, transmit image, and skirt, power sum
    double skirt_db = -200.0;     ///< the neighbor's transmitted spectrum in this band alone (images included)
    double rx_db = -200.0;        ///< the receive filter's leftover of the neighbor's band, as it reaches the bins (relief applied)
    double relief_db = 0.0;       ///< rxLeakageReliefDb() of the request: what rx_db gained over the filter's own figure
    double image_db = -200.0;     ///< the interpolation and mixing images of the neighbor's transmitter alone
    ChannelFilterPlan plan;       ///< the plan at the real gap (when the nearer one was accepted)
    ChannelFilterPlan nearer;     ///< the plan one spacing nearer, the one the margin asks of the planner
};

/**
 * Whether a receive filter keeps a neighbor carrier out well enough. `req`
 * names the neighbor's real near edge (foreign_edge_hz, source Neighbor);
 * `spacing_hz` is the subcarrier spacing. The plan must accept the neighbor
 * one spacing nearer than it is (the measured margin), and at the real gap the
 * power sum of the receive filter's rejection of the neighbor's band and the
 * transmit filter's rejection of its interpolation image (the neighbor is
 * taken to have this carrier's numerology; the image is only counted when the
 * OFDM rate is below the device rate), and the neighbor's own transmitted
 * spectrum inside the band (neighborSkirtDb), must be at most
 * -kMaxNeighborInterferenceDb (or -required_rejection_db when stated). The
 * planner alone counted only the first. `margin_hz` is how much nearer the neighbor
 * must also be accepted (default: one spacing; 0 judges the gap alone).
 *
 * With `neighbor` null the neighbor is taken to have this carrier's numerology and to be
 * planned the way this carrier is (the same foreign edge and floors, on either side that
 * could hold it, the worse side counting); its transmit image floor is this carrier's
 * required rejection plus kTxImageHeadroomDb. With `neighbor` given, that neighbor is judged
 * with its own numerology, center, and transmit filter, and the figures are for that pair.
 */
NeighborGapCheck checkNeighborGap(const ChannelFilterRequest& req, double spacing_hz,
                                  const NeighborTx* neighbor = nullptr, double margin_hz = -1.0);

/** What one neighbor puts into a receiver's occupied bins, as power ratios to the receiver's signal. */
struct NeighborLeakage {
    bool ok = false;
    std::string refusal;       ///< the neighbor's transmit filter could not be planned
    double rx_lin = 0.0;       ///< the receive filter's leftover of the neighbor's band at `edge_hz`
    double image_lin = 0.0;    ///< the neighbor's interpolation and mixing images
    double direct_lin = 0.0;   ///< the neighbor's own transmitted spectrum (skirt), with kSkirtModelMarginDb
    ChannelFilterPlan nb_plan; ///< the neighbor's transmit filter as planned for the check
};

/**
 * The leakage of one neighbor through a receive plan already made (`rx_plan`, planned for
 * the nearest foreign edge, which may be another neighbor): the receive filter's mean gain
 * over the 2 x pass edge beyond `edge_hz` (this neighbor's near edge), plus what the
 * neighbor's own transmit filter and numerology put into the occupied bins
 * (the neighbor's request carries its numerology, center, and image floor). Used to power-sum
 * every neighbor of a carrier.
 */
NeighborLeakage neighborLeakage(const ChannelFilterRequest& req, const ChannelFilterPlan& rx_plan,
                                double edge_hz, double spacing_hz, const NeighborTx& nb);

/**
 * The neighbor's own transmitted spectrum inside this carrier's occupied band, dB
 * below this carrier's signal at equal power per subcarrier; -200 when none is
 * counted. The neighbor (its near band edge `req.foreign_edge_hz` from this
 * carrier's center) is taken to have this carrier's numerology and to send
 * unwindowed OFDM symbols of N + CP samples: the sum over its subcarriers of
 * (N + CP) / N x sinc^2((f - f_k) (N + CP) / ofdm_rate), through the transmit filter
 * this planner would give it (the worse of the sides a real IF carrier could have
 * its center on). Measured on transmitted bursts, the figure is never under the measured one and at most 5 dB over it
 * where that is above -85 dB (channelizer_test, section skirt). A longer cyclic prefix lets the
 * neighbor's transmit filter be longer and so lowers it. The receive filter is flat
 * in the band and not part of this figure.
 */
double neighborSkirtDb(const ChannelFilterRequest& req, double spacing_hz);

/**
 * Narrow passband edge for an allocation, baseband Hz: the largest |index| of
 * an active carrier plus one, times the subcarrier spacing at the OFDM rate
 * (the rule planConverterFilters() uses). Throws std::invalid_argument when the
 * allocation has no active carrier.
 */
double channelPassEdgeHz(const OFDMParams& ofdm);

/**
 * Where a carrier's receive filter is centered and how far its passband
 * reaches from there: the one answer both the engine and the band plan ask the
 * planner with. The filter is centered on the carrier's own mixing frequency
 * (the plan's center), out to channelPassEdgeHz() on both sides, for real IF
 * and for an I/Q pair alike: an I/Q carrier whose band lies on one side of 0 Hz
 * is mixed by minus its center like a real-IF one, and one whose band contains
 * 0 Hz has plan center 0 and is centered there. `iq` is kept for callers and
 * does not change the answer.
 */
struct ChannelGeometry {
    double center_hz    = 0.0;
    double pass_edge_hz = 0.0;
};
ChannelGeometry receiveGeometry(const OFDMParams& ofdm, double plan_center_hz, bool iq);

/** A frequency interval that belongs to someone else. */
struct ForeignBand {
    double low_hz  = 0.0;
    double high_hz = 0.0;
    StopEdgeSource source = StopEdgeSource::KeepOut;   ///< KeepOut or Neighbor
};

/**
 * The nearest foreign signal to a carrier center, as a baseband distance:
 * min over bands of the distance from `center_hz` to the nearest point of the
 * band (0 when the center is inside one, which planChannelFilters refuses as
 * an overlap). Returns 0 and source None for an empty list. Frequencies are in
 * the frame the bands are given in (device Hz for real IF, offsets for I/Q).
 */
struct NearestForeign {
    double         edge_hz = 0.0;
    StopEdgeSource source  = StopEdgeSource::None;
};
NearestForeign nearestForeignEdgeHz(double center_hz, const std::vector<ForeignBand>& bands);

// =========================================================================
// Squelch and AGC behind the channel filter
// =========================================================================

/**
 * Squelch on the carrier's in-band level, before the AGC. Times are seconds
 * and are converted at the OFDM rate, so the behavior does not depend on the
 * rate. Thresholds are in-band dBFS (see the file comment).
 *
 * The gated path runs through a delay line of squelchDelaySamples() = attack
 * + 5 time constants, rounded up to whole OFDM samples, so the samples that
 * opened the gate are passed, not zeroed. While closed the output is
 * exactly 0.
 *
 * Refused by the RxChannelizer constructor (std::invalid_argument): open
 * threshold not above the close threshold ("The squelch opens at %.1f dBFS
 * and closes at %.1f dBFS; the opening level must be above the closing
 * level."), a time not above 0, or a delay line longer than one second.
 */
struct ChannelSquelchConfig {
    bool   enabled          = false;
    float  open_dbfs        = -50.f;
    float  close_dbfs       = -55.f;
    double time_constant_s  = 0.000427;  ///< level EMA; 20.5 samples at 48 kHz (the old alpha 0.05)
    double attack_s         = 0.00533;   ///< above the open level this long to open (256 samples at 48 kHz)
    double hold_s           = 0.100;     ///< below the close level this long to close (4800 samples at 48 kHz)
};

/** Convert the sample-count squelch of ModemConfig (SquelchConfig, counted at
 *  `legacy_rate_hz`) into times. ema_alpha a becomes the time constant
 *  -1 / (ln(1 - a) x rate). Throws std::invalid_argument for a rate of 0 or
 *  alpha outside (0, 1). */
ChannelSquelchConfig squelchFromLegacy(bool enabled, float open_db, float close_db,
                                       float ema_alpha, uint32_t attack_samples,
                                       uint32_t hold_samples, uint32_t legacy_rate_hz);

/**
 * AGC on the complex output at the OFDM rate.
 *
 * Gain steps only at block boundaries (block = one OFDM symbol, fft + cp
 * samples, unless block_samples says otherwise), at most max_step_db per
 * boundary, as the AGC in iq_converter.hpp does. Two additions for bursts:
 *
 *  - Seed step: when the squelch opens, the gain is set outright from
 *    the detector's mean power over the attack window (bounded by min and
 *    max gain), and that gain is applied from the delayed sample the detector
 *    puts the burst start at. The burst's first sample leaves the AGC at the
 *    seeded gain; block boundaries restart there. With the default attack
 *    shorter than the short training block (10 x N/4 samples), the seed is
 *    measured on the short block itself.
 *  - Burst hold: after a seed, the gain does not move until the
 *    caller locks it (lockAgc(true) at acquisition), the squelch closes, or
 *    burst_hold_s passes without a lock; then it tracks again.
 *
 * Without the squelch the AGC behaves as the existing one: the first
 * non-silent block seeds the gain, later blocks step at most max_step_db.
 *
 * target_rms is the RMS of the complex output. The default is sqrt(2) x 0.25
 * = 0.354, which is what the old chain delivered to the receiver (real
 * passband AGC target 0.25, then a mixer that keeps a real tone's amplitude).
 */
struct ChannelAgcConfig {
    float  target_rms     = 0.35355339f;
    float  max_step_db    = 0.5f;
    float  min_gain_db    = -20.f;
    float  max_gain_db    = 60.f;
    float  initial_gain_db = 0.f;
    float  attack_s       = 0.005f;   ///< level estimate rise time constant
    float  release_s      = 0.050f;   ///< level estimate fall time constant
    size_t block_samples  = 0;        ///< 0 = one OFDM symbol
    double burst_hold_s   = 2.0;      ///< hold after a seed when no lock arrives
};

/** Convert ModemConfig::agc (AGCConfig, real passband) into a ChannelAgcConfig:
 *  target_rms x sqrt(2), times in seconds; block_size counted at
 *  `legacy_rate_hz` becomes block_samples at `ofdm_rate_hz` (rounded; 0 stays
 *  0). Throws std::invalid_argument for a rate of 0. */
ChannelAgcConfig agcFromLegacy(const AGCConfig& agc, uint32_t legacy_rate_hz,
                               uint32_t ofdm_rate_hz);

/** Why the AGC gain is not moving (or that it is). */
enum class AgcState : uint8_t {
    Tracking,      ///< steps at block boundaries
    SquelchHold,   ///< the squelch is closed
    BurstHold,     ///< seeded at a burst start, waiting for the caller's lock
    Locked         ///< lockAgc(true)
};

// =========================================================================
// Receive channelizer
// =========================================================================

struct RxChannelizerConfig {
    ChannelFilterPlan filters;          ///< from planChannelFilters(); must be ok
    double   center_hz     = 0.0;       ///< initial NCO frequency (the plan's center_hz)
    bool     complex_input = false;     ///< I/Q pair route
    size_t   symbol_samples = 0;        ///< fft + cp, OFDM samples (AGC block default)
    ChannelSquelchConfig squelch;
    ChannelAgcConfig     agc;
    bool     start_wide    = true;      ///< begin with rx_wide when the plan has an acquisition range
    /** Largest block, in device-rate input samples, one process() call will
     *  carry. The working buffers and the exact stage are sized for it at
     *  construction so a call up to this size never allocates; a larger block
     *  still works (the buffers grow). */
    size_t   max_block_samples = 16384;
};

/**
 * One carrier's receive front end.
 *
 * Numerical guarantees, measured by tests/channelizer_test.cpp:
 *   - passband: a tone at center + f, |f| <= pass edge of the active filter,
 *     leaves at complex amplitude A (input real amplitude A, or complex
 *     amplitude A) within +/-0.03 dB, after the group delay;
 *   - stopband: at and beyond rx_stop_edge_hz the gain is at most the plan's
 *     reported rejection plus 1 dB of measurement allowance;
 *   - mixer spurs at most -80 dBc;
 *   - delay: output sample k corresponds to input time k / ofdm_rate -
 *     totalDelaySamples() / ofdm_rate, within 0.01 OFDM sample (whole-number
 *     factor) or 0.05 (rational);
 *   - block independence: the output does not depend on how the input is cut
 *     into calls (bit for bit).
 */
class RxChannelizer {
public:
    /** Throws std::invalid_argument with the plan's refusal when
     *  !cfg.filters.ok, or with the sentences ChannelSquelchConfig lists. */
    explicit RxChannelizer(const RxChannelizerConfig& cfg);
    ~RxChannelizer();
    RxChannelizer(RxChannelizer&&) noexcept;
    RxChannelizer& operator=(RxChannelizer&&) noexcept;
    RxChannelizer(const RxChannelizer&) = delete;
    RxChannelizer& operator=(const RxChannelizer&) = delete;

    /** Real input at the device rate (real IF route). `out` is cleared, then
     *  receives every OFDM-rate sample now computable. Returns out.size().
     *  Throws std::logic_error when constructed for complex input. */
    size_t process(const float* in, size_t n, ComplexBuf& out);

    /** Complex input at the device rate (I/Q route). As above; throws
     *  std::logic_error when constructed for real input. */
    size_t process(const ComplexSample* in, size_t n, ComplexBuf& out);

    // ---- mixer ----

    /** Move the NCO to `center_hz` from the next input sample, phase
     *  continuous. Returns the index (in OFDM samples since construction or
     *  reset, the count outputSamples() runs on) of the first output sample
     *  that is entirely at the new frequency: the current output count plus
     *  ceil(rx_span) plus the squelch delay. Samples before it are a mix of
     *  both. Used by the wide-offset step: CarrierRx's coarse estimate moves
     *  into the NCO, and the receiver is told the index. */
    uint64_t retune(double center_hz);
    double   centerHz() const;

    // ---- acquisition range ----

    /** Exchange the filters from the next input sample, for another mode of the same plan. The
     *  plan must have the rates, the acquisition range, and the lengths of the one in use
     *  (holdFilterDelay() gives them all one length), so nothing moves in time: the delay, the
     *  mixer, the squelch, and the gain go on. False, and nothing changed, when it has not. */
    bool setFilters(const ChannelFilterPlan& f);

    /** Switch between rx_wide (true) and rx_narrow (false) from the next
     *  input sample. Both have the same length, so the group delay does not
     *  change; the outputs for ceil(rx_span) OFDM samples after the switch mix
     *  both responses. A plan without an acquisition range ignores it. */
    void setWide(bool wide);
    bool isWide() const;

    // ---- AGC ----

    /** Freeze the gain (acquisition) or let it track (lock lost). Takes effect
     *  on the next output sample; while locked the level estimate keeps
     *  running for the displays. The lock is the caller's: it outlives a
     *  squelch that closes and opens again, and the gain is not seeded then. */
    void lockAgc(bool on);
    AgcState agcState() const;
    float    agcGainDb() const;
    /** Gain of the AGC at output sample index `k` if `k` is still within the
     *  last second of output, for a receiver that wants to rescale; NaN
     *  outside that range. */
    float    agcGainDbAt(uint64_t k) const;

    // ---- squelch ----
    bool     squelchOpen() const;
    float    inBandLevelDbfs() const;     ///< detector level (see the file comment)
    size_t   squelchDelaySamples() const; ///< OFDM samples; 0 when the squelch is off

    // ---- delay ----
    /** OFDM samples from input to output: filters.rx_group_delay plus the
     *  squelch delay. A receiver's timing is late by exactly this much. */
    double   totalDelaySamples() const;

    uint64_t inputSamples() const;        ///< device samples since construction or reset
    uint64_t outputSamples() const;       ///< OFDM samples since construction or reset
    const RxChannelizerConfig& config() const;

    /** Back to the state after construction (filters, NCO phase, squelch,
     *  AGC, counters). */
    void reset();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// =========================================================================
// Transmit channelizer
// =========================================================================

struct TxChannelizerConfig {
    ChannelFilterPlan filters;          ///< from planChannelFilters(); must be ok
    double   center_hz      = 0.0;
    bool     complex_output = false;    ///< I/Q pair route
    /// Period of the short training block, OFDM samples (fft_size / 4). The
    /// lead-in is a whole number of these periods.
    size_t   short_period_samples = 0;
    /// FFT size, OFDM samples: the lead-out continues the last symbol body,
    /// which repeats with this period.
    size_t   fft_size = 0;
    /// Ramp duration. The lead-in is ceil(ramp_s x ofdm_rate / period)
    /// periods (at least 1); the lead-out is round(ramp_s x ofdm_rate)
    /// samples (at least 1). 0 = no ramp, no lead-in, no lead-out.
    double   ramp_s = channelizer::kDefaultRampSeconds;
    float    level_db = 0.f;            ///< gain applied at the OFDM rate
};

/**
 * One carrier's transmit front end.
 *
 * Burst start and end: the ramp never multiplies frame samples.
 *   - keyUp(): the next process() call must start with a preamble (CarrierTx
 *     guarantees it after markDiscontinuity()). Its first leadInSamples()
 *     samples, which are whole periods of the short training block, are sent
 *     once more ahead of it, ramped from 0 to 1 (amplitude sin(pi t / 2),
 *     the PowerRamp shape). The receiver sees a longer short block; the
 *     preamble itself leaves at full level.
 *   - keyDown(): emits leadOutSamples() samples that continue the last symbol
 *     body (sample k of the continuation is sample k - fft_size of the
 *     signal, which is periodic over the body), ramped from 1 to 0, then
 *     flushes the interpolation and image filter so nothing is cut.
 * The check that the lead-in is periodic (the first period against the
 * second, relative RMS difference above 1e-3) does not stop the burst; it is
 * counted in leadInMismatches(), which a test gates at 0.
 *
 * Numerical guarantees, measured by tests/channelizer_test.cpp:
 *   - a complex tone of amplitude A at baseband f, |f| <= pass edge, leaves
 *     as a real tone of amplitude A at center + f (or a complex one for an
 *     I/Q route) within +/-0.03 dB;
 *   - images at and beyond tx_stop_edge_hz at most the plan's reported
 *     rejection plus 1 dB;
 *   - block independence, bit for bit;
 *   - output count: over any sequence of calls, device samples out =
 *     floor(OFDM samples in x up_factor) within 1, plus lead-in and lead-out.
 */
class TxChannelizer {
public:
    /** Throws std::invalid_argument with the plan's refusal when
     *  !cfg.filters.ok, or "The transmit channelizer needs the short training
     *  period and the FFT size when a ramp is set." */
    explicit TxChannelizer(const TxChannelizerConfig& cfg);
    ~TxChannelizer();
    TxChannelizer(TxChannelizer&&) noexcept;
    TxChannelizer& operator=(TxChannelizer&&) noexcept;
    TxChannelizer(const TxChannelizer&) = delete;
    TxChannelizer& operator=(const TxChannelizer&) = delete;

    /** The next process() call starts a burst (see the class comment). */
    void keyUp();

    /** Complex baseband at the OFDM rate in; device-rate samples appended
     *  to `out` (real IF route). Returns the samples appended. Throws
     *  std::logic_error when constructed for complex output. */
    size_t process(const ComplexSample* in, size_t n, std::vector<float>& out);
    /** The same for an I/Q route; throws std::logic_error for real output. */
    size_t process(const ComplexSample* in, size_t n, ComplexBuf& out);

    /** End the burst: lead-out and filter flush appended. Returns the samples
     *  appended; 0 when no burst is running. */
    size_t keyDown(std::vector<float>& out);
    size_t keyDown(ComplexBuf& out);

    bool   inBurst() const;

    /** Retune the NCO from the next output sample, phase continuous. */
    void   setCenterHz(double center_hz);
    double centerHz() const;

    /** Exchange the filter from the next input sample, also inside a burst: the rule and the
     *  answer of RxChannelizer::setFilters(). */
    bool   setFilters(const ChannelFilterPlan& f);
    void   setLevelDb(float db);           ///< from the next input sample
    float  levelDb() const;

    size_t leadInSamples() const;          ///< OFDM samples
    size_t leadOutSamples() const;         ///< OFDM samples
    double groupDelaySamples() const;      ///< OFDM samples (filters.tx_group_delay)
    uint64_t leadInMismatches() const;

    const TxChannelizerConfig& config() const;
    void reset();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace gw
