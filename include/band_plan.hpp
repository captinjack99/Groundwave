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
 *  - IQPair: complex baseband on an I/Q channel pair; segment edges are offsets
 *    from the tuned center. A band wholly on one side of 0 Hz is centered on
 *    itself (or on CarrierSpec::center_hz) and decimated like a real-IF band:
 *    the receiver mixes by minus that center, so several such carriers on one
 *    pair are separated as several real-IF carriers on one channel are. A band
 *    that contains 0 Hz keeps center 0 (and is decimated like the others), and its
 *    subcarrier at 0 Hz is never active (it is where the local oscillator leak lands).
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

/** The default of CarrierSpec::iq_image_rejection_db, dB. Measured through the
 *  router's balance (routing_test, section iq_balance_depth): a mirrored pair of
 *  random 28-tone carriers with a flat imbalance (the open-loop estimate gives the
 *  same figure for 0.5 dB and 3 degrees as for 5 % and 3 degrees, or 1 dB and 10
 *  degrees) reached at least 38.0 dB after 2 s, 49.8 after 10 s, 55.2 after 60 s,
 *  and 58.7 after 120 s (three imbalance cases, three seeds each, the worst of the
 *  nine runs at that second; the worst seed dips between those points, to 48.8 dB
 *  at 30 s). The
 *  default is the 60 s figure less 3 dB of scatter. A mirrored 4096-QAM 9/10 pair
 *  (54.5 dB) needs a stated figure of about 58 dB, which the router reaches after
 *  two minutes of signal, and a link that must work before that has to state the
 *  lower figure. */
constexpr double kIqImageRejectionDefaultDb = 52.0;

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

    /** Center frequency. Unset = the midpoint of the outermost segment edges.
     *  For IQPair it is used only when the band lies wholly on one side of
     *  0 Hz; a band that contains 0 Hz has center 0 and ignores it. */
    std::optional<double> center_hz;

    /** Carrier-offset range the receiver must acquire, in Hz either side.
     *  The outermost carrier edge is widened by this when the OFDM rate is
     *  chosen. Above 0, the plan must hold at least 16 comb tones. */
    double cfo_acquisition_range_hz = 0.0;

    uint8_t pilot_spacing  = 8;
    float   pilot_boost_db = 3.0f;

    /** The link modes (indices of the table in link_frame.hpp) the carrier can
     *  run: one for a fixed mode, the ladder for adaptive modulation, the slots
     *  for VCM. The receive filter has to remove an interferer by the required
     *  Es/N0 of the highest of them plus kInterferenceMarginDb (see
     *  requiredRejectionDb()). Empty = today's floors: 30 dB for a keep-out or
     *  the mixing image, 20 dB for the wide filter, and the 28.2 dB gate for a
     *  neighbor. An index the table does not define is refused. */
    std::vector<int> modes;

    /** Adaptive modulation and VCM: a rejection the cyclic prefix cannot give
     *  does not refuse the carrier. The plan is made for the highest mode whose
     *  floor the filter meets, CarrierPlan::max_mode_supported says which, and
     *  the carrier is refused only when not even its lowest mode is met. false
     *  (a fixed mode): the highest mode's floor is the plan's, or it is refused. */
    bool cap_modes = false;

    /** The level of each keep-out's signal relative to this carrier's at the
     *  receiver, dB, one per keep_out entry (the vector may be shorter or
     *  empty; NaN or missing = not stated). A stated level moves that keep-out's
     *  floor by it; a keep-out with no level never goes below 30 dB. Used only
     *  when `modes` is not empty. */
    std::vector<double> keep_out_level_db;

    /** I/Q route only: the image rejection (dB) the receive and transmit chains of
     *  this carrier's I/Q pair achieve with the router's balance correction on, as
     *  a power ratio of a subcarrier to its image at the mirrored frequency. The
     *  plan counts the image like any other interferer, against the carrier's
     *  highest mode: a carrier that straddles 0 Hz puts its own image on itself,
     *  and mirrored carriers on one pair put each other's on one another, at this
     *  level below the carrier (plus the level difference between the two). The
     *  figure is per pair; the pair's carriers are judged with the lowest of their
     *  values. The default is what the router's estimator reaches on a frequency
     *  flat imbalance of any size after a minute of signal (see
     *  kIqImageRejectionDefaultDb); a receive chain whose imbalance changes across
     *  the carrier's band reaches less (a gain slope of 1 % and a phase slope of 1
     *  degree per 4 kHz left 43.6 dB however long it ran), and its figure belongs
     *  here. Must be above 0 and finite. */
    double iq_image_rejection_db = kIqImageRejectionDefaultDb;
};


/** Everything derived for one carrier, or the reason it was refused. */
struct CarrierPlan {
    bool        ok = false;
    std::string refusal;                 ///< a sentence a user can act on

    CarrierRoute route = CarrierRoute::RealIF;
    double   center_hz = 0.0;            ///< the carrier's mixing frequency; 0 for an
                                         ///< I/Q band that contains 0 Hz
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

    /** Copied from CarrierSpec::modes and cap_modes. */
    std::vector<int> modes;
    bool cap_modes = false;
    /** The mode of `modes` with the highest required Es/N0, whose floor the
     *  plan was made for; -1 when `modes` is empty. */
    int  highest_mode = -1;
    /** The highest mode of `modes` whose rejection floor the receive filter
     *  meets here (keep-outs, DC leak, and neighbors once validateCarriersCapped()
     *  has judged them); -1 when `modes` is empty. Equal to highest_mode unless
     *  cap_modes is set and a floor could not be met. The engine caps the
     *  adaptive-modulation ladder at it. */
    int  max_mode_supported = -1;
    /** What the receive filter removes of the interferer that bound the cap
     *  (dB, positive), and what it is: "its neighbor", "the keep-out band at X
     *  to Y Hz", "the pair's DC leak at 0 Hz", or "its own mixing image". Set
     *  with max_mode_supported when it is below highest_mode; empty otherwise. */
    double achieved_rejection_db = 0.0;
    std::string limit_description;
    /** What this carrier's transmit filter must remove of its interpolation image
     *  (dB, positive, power average over the image band): the most any receiver
     *  beside it needs of it (that receiver's required rejection at its highest
     *  mode and this carrier's relative level, plus channelizer::kTxImageHeadroomDb),
     *  for the receivers whose band the image reaches. 0 = none asked (the
     *  planner's own 30 dB). Set by validateCarriersCapped(); the engine passes it
     *  as ChannelFilterRequest::tx_image_required_rejection_db when it plans this
     *  carrier's filters, so the transmit filter the plan judged is the one built. */
    double tx_image_floor_db = 0.0;
    /** CarrierSpec::iq_image_rejection_db as planned (I/Q route; 0 for real IF). */
    double iq_image_rejection_db = 0.0;
};

/** Required Es/N0 (dB) of link mode `mode` (table index), or NaN when the table
 *  has no such mode. */
double linkModeRequiredEsN0DbByIndex(int mode);

/** The mode of `modes` with the highest required Es/N0 (the first listed on a
 *  tie), or -1 when `modes` is empty or holds an undefined index. */
int highestRequiredMode(const std::vector<int>& modes);

/** Rejection (dB, a power ratio below the carrier) a receive filter owes an
 *  interferer, for a carrier whose highest mode is `mode`: the mode's required
 *  Es/N0 plus kInterferenceMarginDb (16.3 dB: the interference then costs the
 *  mode's 1 % point at most 0.1 dB) plus the interferer's level relative to the
 *  carrier when given. 0 when `mode` is below 0 (the caller states no mode:
 *  today's floors apply). `interferer_rel_db` NaN = not stated: a neighbor is
 *  taken at the carrier's own level (relative level 0), a keep-out is never
 *  asked for less than 30 dB. A stated relative level that makes the figure
 *  negative gives 1 dB (a request of 0 means "today's floors"). */
double requiredRejectionDb(int mode, double interferer_rel_db, bool keep_out);

/** The wide filter's floor, dB: max(20, 20 + L - 10) for an interferer L dB above
 *  the carrier (NaN = 0), at least 20. */
double requiredWideRejectionDb(double interferer_rel_db);

/** What is left at 0 Hz of an I/Q pair's DC offset after the router's DC tracker
 *  running at an eighth of `nearest_used_hz` (the distance from 0 Hz to the carrier's
 *  nearest used subcarrier), relative to the carrier's power at the receiver, dB, in
 *  the settled state. ASSUMPTION (not measured on any receiver): a DC offset with the
 *  carrier's own power that drifts by 30 % at 0.2 Hz. The level is the peak of the
 *  residual, 2 x 0.3 x 0.2 Hz / cutoff of the DC's amplitude (its mean power, measured
 *  through the router, is 3 dB under it), plus a margin of 6 dB (a drift twice as fast or
 *  twice as large as assumed), so it is lower the farther the band is from 0 Hz. The settling takes a few tens of
 *  time constants of the tracker (1 / (2 pi cutoff)) after a step; the figures are in
 *  routing_test, section iq_dc_residual. NaN when the distance is not above 0. */
double iqDcResidualRelDb(double nearest_used_hz);

/** The same residual for a tracker cutoff given directly (Hz); NaN when it is not above 0. */
double iqDcResidualAtCutoffRelDb(double cutoff_hz);

/** Derive the plan for one carrier at a given device rate. Never throws. */
CarrierPlan derivePlan(uint32_t device_rate_hz, const CarrierSpec& spec);

/** Check a set of carriers that share one device. Returns an empty string when
 *  fine, otherwise the reason: a plan that is not ok, plans that differ in
 *  device rate or route, two carriers whose occupied bands, each widened
 *  by its own acquisition range on both sides, overlap, or a receive filter
 *  that cannot keep its neighbor out of the band.
 *
 *  `iq_pair` gives, for I/Q carriers, the receive pair each one is on (any
 *  non-negative key; equal keys are one pair; indexed like `plans`). Carriers
 *  on one pair share one device channel and are judged by the same neighbor
 *  rule as real-IF carriers (each filter is centered on its own carrier);
 *  carriers on different pairs do not interact at all. Without `iq_pair` (the
 *  default), I/Q carriers are not judged for filter separation, and bands that
 *  overlap in frequency are still refused. An I/Q carrier whose band lies on
 *  one side of 0 Hz is also checked against the pair's DC leak at 0 Hz, which
 *  its receive filter must keep out of the band like a keep-out point. */
std::string validateCarriers(const std::vector<CarrierPlan>& plans,
                             const std::vector<int>& iq_pair = {},
                             const std::vector<double>& level_db = {});

/** validateCarriers() that also sets each plan's max_mode_supported,
 *  achieved_rejection_db, and limit_description from the neighbor and DC leak
 *  checks (for a plan with cap_modes set, the highest mode whose floor holds;
 *  otherwise highest_mode). `level_db` is each carrier's transmit level, dB
 *  (empty = all equal, so a neighbor's relative level is 0); a neighbor's
 *  relative level is its level minus the receiving carrier's. A plan whose
 *  modes are not stated is judged by today's floors. Returns the same
 *  sentence validateCarriers() does. */
std::string validateCarriersCapped(std::vector<CarrierPlan>& plans,
                                   const std::vector<int>& iq_pair = {},
                                   const std::vector<double>& level_db = {});

/** Distance in Hz from the tuned frequency (0 Hz of the pair) to the nearest
 *  subcarrier an I/Q plan uses (center plus index times the realized spacing,
 *  smallest absolute value over the runs; 0 when it uses the subcarrier at 0 Hz). A real-IF or a refused plan gives
 *  a negative number: the question does not apply. */
double iqNearestUsedHz(const CarrierPlan& plan);

/** The tracker cutoff (Hz) the router's I/Q DC tracker wants for this plan:
 *  iqDcTrackerCutoffHz(iqNearestUsedHz(plan)) for every I/Q plan, a one-sided band
 *  included (the tracker leaves the DC leak at 0 Hz at the level iqDcResidualRelDb()
 *  states, which is what lets such a band sit near 0 Hz); 0 for a real-IF or refused
 *  plan. */
double iqDcTrackerCutoffHz(const CarrierPlan& plan);

/** The cutoff (Hz) the router really runs on carrier `i`'s I/Q pair: the smallest of
 *  iqDcTrackerCutoffHz() over the carriers on that pair (all carriers with an equal
 *  non-negative `iq_pair` key; carrier i alone when none is given), through the same
 *  iqPairDcCutoffHz() the router calls. 0 when no carrier on the pair asks for one. */
double iqPairTrackerCutoffHz(const std::vector<CarrierPlan>& plans, const std::vector<int>& iq_pair,
                             size_t i);

/** The I/Q image rejection of carrier `i`'s pair, dB: the lowest stated by any carrier on
 *  the pair (carriers with an equal non-negative `iq_pair` key; carrier i alone when none is
 *  given). 0 when none states one or carrier i is not on the I/Q route. */
double iqPairImageRejectionDb(const std::vector<CarrierPlan>& plans, const std::vector<int>& iq_pair,
                              size_t i);

/** The I/Q imbalance image against carrier `i`, as validateCarriers() counts it (this is the
 *  one definition; the validator calls it): a subcarrier at f has an image at -f. The
 *  sources are carrier i's own band when it contains 0 Hz (power 1 against itself), and each
 *  other carrier on the same I/Q pair whose band, mirrored about 0 Hz, falls inside carrier
 *  i's band widened by its acquisition range on both sides (power
 *  10^((level_db[j] - level_db[i]) / 10), 1 when levels are not stated). Returns the sum, as
 *  linear power relative to carrier i, BEFORE the pair's image rejection: the power that
 *  lands in the band is the return value times 10^(-iqPairImageRejectionDb() / 10), and the
 *  rejection the pair needs for a mode with required rejection R dB is
 *  R + 10 log10(return value). 0 when carrier i is not on the I/Q route or nothing lands on
 *  it. `sources`, when not null, receives the names the validator's messages use ("its own
 *  band across 0 Hz", "the mirror of carrier 2", joined by " and "; empty for none). Carriers
 *  not known to be on carrier i's pair (negative or missing `iq_pair` key) are not counted. */
double iqImageSourcePowerRel(const std::vector<CarrierPlan>& plans, const std::vector<int>& iq_pair,
                             const std::vector<double>& level_db, size_t i, std::string* sources);

/** What the plan judges carrier `i`'s DC leak at, dB relative to the carrier (NaN when its
 *  pair runs no tracker): iqDcResidualAtCutoffRelDb(iqPairTrackerCutoffHz()) plus how far
 *  above carrier i the strongest carrier on its pair is when `level_db` states levels. The
 *  DC offset is taken as the power of the strongest carrier on the pair; with no levels
 *  stated, as the carrier's own. A weak carrier beside a strong one sees more of the same
 *  offset, and the plan says so. The engine plans the receive filter's DC keep-out with this
 *  figure. */
double iqDcLeakRelDb(const std::vector<CarrierPlan>& plans, const std::vector<int>& iq_pair,
                     const std::vector<double>& level_db, size_t i);

/** Duration of one OFDM symbol of a planned carrier (FFT plus prefix), seconds: what a
 *  receiver beside it states as ChannelFilterRequest::foreign_symbol_s so its filter is
 *  planned the way the plan judged it. */
double carrierSymbolSeconds(const CarrierPlan& c);

} // namespace gw
