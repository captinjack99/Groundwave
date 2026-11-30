/**
 * @file band_plan.hpp
 * @brief Band plan: from a signal described in Hz to the OFDM numerology.
 *
 * A user describes one carrier by the frequency segments it may occupy, the
 * subcarrier spacing it wants, and the cyclic-prefix duration it wants.
 * derivePlan() turns that, for a given device sample rate, into everything the
 * OFDM engine needs: the center frequency, the decimation from the device rate
 * to the OFDM rate, the FFT size, the cyclic-prefix length in samples, and the
 * list of active subcarrier runs (as OFDMParams::explicit_runs). It is the one
 * place that converts Hz into subcarrier indices.
 *
 * When the request cannot be met the plan comes back with ok == false and a
 * sentence in `refusal` saying what to change. Nothing is widened or adjusted
 * silently; adjustments that are made (for example snapping the spacing to a
 * power-of-two FFT size) are listed in `notes`.
 *
 * Two routes are described:
 *  - RealIF: the carrier is a real signal at the device; segment edges are
 *    absolute frequencies at the device. The OFDM grid is centered on the
 *    carrier center, and index 0 (the center) is active if a segment covers it.
 *  - IQPair: complex baseband on an I/Q channel pair; the tuned center is 0 and
 *    segment edges are offsets from it. Index 0 is never active (it is where
 *    the local oscillator leak lands). The OFDM rate is the device rate.
 */
#pragma once

#include "types.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace gw {

/** A frequency interval, in Hz. */
struct BandSegment {
    double f_low_hz  = 0.0;
    double f_high_hz = 0.0;
};

enum class CarrierRoute { RealIF, IQPair };

/** What the user states for one carrier. */
struct CarrierSpec {
    /** One or more intervals the carrier may occupy. RealIF: frequencies at
     *  the device. IQPair: offsets from the tuned center. */
    std::vector<BandSegment> segments;
    /** Intervals that hold someone else's signal. Segments must not overlap
     *  them. */
    std::vector<BandSegment> keep_out;

    double subcarrier_spacing_hz = 0.0;
    double cp_duration_s         = 0.0;
    CarrierRoute route           = CarrierRoute::RealIF;

    /** Center frequency (RealIF). Unset = the midpoint of the outermost
     *  segment edges. Ignored for IQPair, where the center is 0. */
    std::optional<double> center_hz;

    /** Carrier-offset range the receiver must acquire, in Hz either side.
     *  The outermost carrier edge is widened by this when the OFDM rate is
     *  chosen. Above 0, the plan must hold at least 16 comb tones. */
    double cfo_acquisition_range_hz = 0.0;

    uint8_t pilot_spacing  = 8;
    float   pilot_boost_db = 3.0f;
};

/** Everything derived for one carrier, or the reason it was refused. */
struct CarrierPlan {
    bool        ok = false;
    std::string refusal;                 ///< a sentence a user can act on

    CarrierRoute route = CarrierRoute::RealIF;
    double   center_hz = 0.0;
    uint32_t device_rate = 0;
    uint32_t decimation = 0;             ///< M; OFDM rate = device_rate / M
    double   ofdm_rate_hz = 0.0;
    double   requested_spacing_hz = 0.0;
    double   spacing_hz = 0.0;           ///< realized: ofdm_rate / fft_size

    OFDMParams ofdm;                     ///< fft_size, cp_samples, sample_rate,
                                         ///< explicit_runs, pilot fields,
                                         ///< dc_null = false

    size_t active_carriers = 0;
    size_t data_carriers   = 0;
    size_t pilot_carriers  = 0;

    /** Outer edges of the outermost carriers at the device, in Hz (RealIF:
     *  absolute; IQPair: offsets from the tuned center). */
    double occupied_low_hz  = 0.0;
    double occupied_high_hz = 0.0;

    /** The carrier-offset acquisition range the plan was derived for,
     *  copied from CarrierSpec::cfo_acquisition_range_hz. validateCarriers()
     *  widens the occupied edges by it, because a carrier is searched for
     *  that far either side of where it is expected. */
    double cfo_acquisition_range_hz = 0.0;

    /** Active carriers whose signed index is a multiple of 4 (the comb the
     *  short training block uses). */
    size_t comb_tones = 0;

    std::vector<std::string> notes;      ///< non-fatal remarks
};

/** Derive the plan for one carrier at a given device rate. Never throws. */
CarrierPlan derivePlan(uint32_t device_rate_hz, const CarrierSpec& spec);

/** Check a set of carriers that share one device. Returns an empty string when
 *  fine, otherwise the reason: a plan that is not ok, plans that differ in
 *  device rate or route, two carriers whose occupied bands, each widened
 *  by its own acquisition range on both sides, overlap, or a receive filter
 *  that cannot keep its neighbor out of the band.
 *
 *  `iq_pair` gives, for I/Q carriers, the receive pair each one is on (any
 *  non-negative key; equal keys are one pair; indexed like `plans`). The plan
 *  alone cannot say: the receive filter of an I/Q carrier is centered on 0 and
 *  symmetric, so two carriers on one pair are accepted only when the planner
 *  accepts them (in practice never, since the farther carrier's passband
 *  contains the nearer one's band), and carriers on different pairs do not
 *  interact at all. Without `iq_pair` (the default), I/Q carriers are not
 *  judged for filter separation, and bands that overlap in frequency are still
 *  refused. */
std::string validateCarriers(const std::vector<CarrierPlan>& plans,
                             const std::vector<int>& iq_pair = {});

/** Distance in Hz from the tuned frequency to the nearest subcarrier an I/Q
 *  plan uses (the smallest |index| of its runs times the realized spacing;
 *  0 when it uses the subcarrier at 0 Hz). A real-IF or a refused plan gives
 *  a negative number: the question does not apply. */
double iqNearestUsedHz(const CarrierPlan& plan);

/** The sentence routing.hpp's iqDcBlockerProblem() gives for this plan's
 *  nearest used subcarrier and the router's I/Q DC blocker cutoff; empty when
 *  the cutoff is safe, the blocker is off (cutoff 0 or less), or the plan is
 *  not an I/Q plan. The engine asks it once per I/Q carrier at start. */
std::string iqDcBlockerProblem(const CarrierPlan& plan, double cutoff_hz);

} // namespace gw
