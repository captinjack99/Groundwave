// air_pilots.hpp: the signs the pilots carry on the air interface, and what a
// receiver reads from them.
//
// A transmitted pilot k of symbol s of frame f is
//
//     pilot_values[k] * p(s, k) * W(s, g(k)) * r(f mod 64, k)
//
// p is the plan-seeded per-symbol sign, W the static 8-bit pilot word sent
// differentially on groups of pilots, r the frame counter pattern. Everything
// here is a pure function of the plan, the word, and the frame counter; no
// receiver state is kept.
#pragma once

#include "air_frame.hpp"
#include "ofdm.hpp"

#include <complex>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace gw {

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

/** Frames in a superframe: the frame counter runs 0 .. 63 and wraps. */
constexpr size_t kPilotSuperframeFrames = kAirSuperframeFrames;
/** Positions of the mother code of the pilot word (columns of its generator). */
constexpr size_t kWordColumns = 80;
/** A word is declared when its decision margin is at least this (complex form). */
constexpr double kWordMargin = 2.0;
/** Largest |sum of a counter row over the pilots| / P a candidate row may have. */
constexpr double kCounterRowLimit = 0.34;
/** Hashed seeds tried for a plan that is not in the table of known plans. */
constexpr size_t kSeedTries = 64;
/** A plan with fewer pilots than this has no counter family. */
constexpr size_t kMinPilotsPerPlan = 8;
/** Smallest number of non-steady pilots a word group may have. */
constexpr size_t kMinPilotsPerGroup = 5;
/** Symbols of a sub-block of the counter statistic under fast fading. */
constexpr size_t kSubBlockSymbols = 3;
/** Interleaver seed of a default link configuration (part of a plan's identity). */
constexpr uint32_t kPilotPlanInterleaverSeed = 0x47574C4Bu;

using PilotValues = std::vector<std::complex<double>>;

// ---------------------------------------------------------------------------
// Plan identity, seeds, and the plan's sign tables
// ---------------------------------------------------------------------------

/** Everything a plan's pilot signs depend on, as bytes, and their two hashes. */
struct AirPlanIdentity {
    std::vector<uint8_t> bytes;
    uint32_t h = 0;   ///< word-wise hash of the bytes (mix32)
    uint32_t c = 0;   ///< crc32 of the bytes
};

/** Why a counter family was or was not accepted. */
enum class CounterFamilyStatus {
    Ok,
    NoConstruction,   ///< fewer than 63 candidate rows, or no 63rd row
    PairEqual,        ///< two signatures equal up to sign
    SumTooLarge       ///< a signature with |sum over pilots| / P above 1/3
};

/** The counter family of one seed and pilot count. */
struct CounterFamily {
    CounterFamilyStatus status = CounterFamilyStatus::NoConstruction;
    std::vector<int> chosen;          ///< the 63 Hadamard rows for f = 0 .. 62
    int wrap_row = 0;                 ///< the row of the wrap from frame 63 to 0
    int col[128] = {};                ///< column permutation
    double max_cross = 0.0;           ///< max over signature pairs of |sum c_a c_b| / P
    double max_sum = 0.0;             ///< max over signatures of |sum c| / P
    std::vector<int8_t> r;            ///< r(f, k), 64 x P, frame by frame
};

/** Build the counter family for `seed` and `pilots` pilots. */
CounterFamily buildCounterFamily(uint64_t seed, size_t pilots);

/** Everything the pilot signs of one plan need. Built by makeAirPilotPlan. */
struct AirPilotPlan {
    size_t fft_size = 0;
    size_t cp_samples = 0;
    size_t symbol_samples = 0;        ///< Ls
    uint32_t sample_rate = 0;
    size_t pilots = 0;                ///< P
    size_t data_cells = 0;            ///< D
    size_t reserved_cells = 0;
    size_t symbols = 0;               ///< S, symbols a frame
    size_t groups = 0;                ///< G, word groups
    std::vector<int> group;           ///< g(k); -1 for a steady pilot, which carries no word
    std::vector<int> stream_bin;      ///< signed stream bin of pilot k
    AirPlanIdentity identity;
    uint32_t seed_p = 0;
    uint32_t seed_r = 0;
    bool from_table = false;          ///< seeds came from the table of known plans
    size_t tries = 0;                 ///< hashed path: the t that was used
    CounterFamily family;
    std::vector<int8_t> p;            ///< p(s, k), S x P
    std::vector<int8_t> signature;    ///< c(f, k) = r(f, k) r(f + 1, k), 64 x P

    int8_t patternSign(size_t s, size_t k) const { return p[s * pilots + k]; }
    int8_t counterSign(size_t f, size_t k) const { return family.r[(f % kPilotSuperframeFrames) * pilots + k]; }
    int8_t signatureSign(size_t f, size_t k) const { return signature[(f % kPilotSuperframeFrames) * pilots + k]; }
};

/** mix32 of the three words, the building block of the plan's identity and of
 *  the seeds (mix32(1, 2, 3) == 0x37121CCC). */
uint32_t airSeedMix(uint32_t a, uint32_t b, uint32_t c);

/** pol(seed, s, k): the pattern sign of symbol s, pilot k, for a seed. With
 *  seed kPilotPolaritySeed it is pilotPolarity(s, k). */
int airPilotPolarity(uint32_t seed, uint32_t s, uint32_t k);

/** Symbols a frame of this plan holds: the larger of the time floor of 100 ms
 *  and the cells of the reference frame divided by the data cells a symbol,
 *  both rounded up, in integer arithmetic. */
size_t airFrameSymbols(const OFDMParams& p, const SubcarrierAllocation& alloc);
/** The same from the data carrier count. */
size_t airFrameSymbols(const OFDMParams& p, size_t n_data);

/** Groups of the word: the largest power of two with (S - 1) G <= 80 and at
 *  least kMinPilotsPerGroup non-steady pilots a group. */
size_t airWordGroups(size_t frame_symbols, size_t non_steady_pilots);

/** Group of every pilot (-1 for a steady pilot): the non-steady pilots are
 *  walked in the order of pilot_indices and the j-th goes to group j mod G. */
void airPilotGroups(const SubcarrierAllocation& alloc, size_t groups, std::vector<int>& group);

/** The identity bytes of a plan (every field that changes the grid, the
 *  interleaving, or the pilots) and their hashes. */
AirPlanIdentity airPlanIdentity(const OFDMParams& p, const SubcarrierAllocation& alloc,
                                size_t frame_symbols, size_t groups,
                                uint32_t interleaver_seed = kPilotPlanInterleaverSeed);

/** Seeds of a plan in the table of known plans, keyed by the identity pair
 *  (H, C). Returns false when the plan is not in the table. */
bool airKnownPlanSeeds(uint32_t h, uint32_t c, uint32_t& seed_p, uint32_t& seed_r);
/** Number of entries in the table of known plans, and the entry's keys. */
size_t airKnownPlanCount();
void airKnownPlanKeys(size_t index, uint32_t& h, uint32_t& c, uint32_t& seed_p, uint32_t& seed_r);

/** The two count rules of a pilot plan on their own, without building one:
 *  empty, or the sentence makeAirPilotPlan() refuses `p` with (too few pilots,
 *  or more symbols a frame than the pilot word covers), from `p`'s counts of
 *  data carriers (at least 1) and pilots. */
std::string airPilotPlanLimits(const OFDMParams& p, size_t n_data, size_t n_pilots);

/** Build the signs of a plan. Returns false and sets `refusal` (a sentence)
 *  when a rule refuses the plan: fewer than 8 pilots, a frame with more than
 *  80 word positions, or no counter family within 64 hashed tries. */
bool makeAirPilotPlan(const OFDMParams& p, AirPilotPlan& out, std::string& refusal,
                      uint32_t interleaver_seed = kPilotPlanInterleaverSeed);

// ---------------------------------------------------------------------------
// The word
// ---------------------------------------------------------------------------

/** The message of mode (0 .. 63) and version (0 .. 3). Throws
 *  std::invalid_argument for a value out of range. */
uint8_t airWordEncode(unsigned mode, unsigned version);
/** The mode and version of any of the 256 messages. */
void airWordDecode(uint8_t message, unsigned& mode, unsigned& version);
/** True when the message is in the legal set of version 0. */
bool airWordIsVersion0(uint8_t message);
/** Column j (0 .. 79) of the mother code's generator. */
uint8_t airWordColumn(size_t j);
/** Bit j (0 or 1) of the codeword of `message` on the mother code. */
int airWordCodeBit(uint8_t message, size_t j);
/** W(s, q) for every symbol and group of a frame, S x G, for `message`:
 *  W(0, q) = +1 and W(s, q) = W(s - 1, q) c((s - 1) G + q). */
std::vector<int8_t> airWordSigns(const AirPilotPlan& plan, uint8_t message);

/** The full sign of pilot k at frame f (any value, taken mod 64) and symbol s
 *  (0 .. S - 1) when the word is `message`: p x W x r, and p x r (that is r) on
 *  a steady pilot. Throws std::out_of_range for s >= S or k >= P.
 *
 *  A steady pilot (see pilotPolarities) keeps one sign through a frame because
 *  the DC tracker of an I/Q route takes part of the pilots beside 0 Hz, with a
 *  memory of about two symbols: a fixed gain on a constant pilot, a new error
 *  every symbol on one whose sign changes, which the channel estimate spreads
 *  over the band. FFT 256 at 8000 Hz, 4096-QAM 9/10 at 52 dB, offset half a
 *  subcarrier: with the word on them the error vector is 7 dB higher and 245
 *  of 1386 codewords are lost, without it none. The counter sign, which can
 *  change once a frame, costs 0.3 dB at most. */
int airPilotSign(const AirPilotPlan& plan, uint8_t message, uint32_t f, uint32_t s, size_t k);

/** A sign source for one plan, word, and frame counter, for OFDMModulator and
 *  OFDMDemodulator::setPilotSignSource. The word and the frame counter can be
 *  changed while the source is in use (by the caller between symbols); the
 *  copies of source() see the change. */
class AirPilotSigns {
public:
    AirPilotSigns(std::shared_ptr<const AirPilotPlan> plan, uint8_t message, uint32_t frame = 0);
    void setWord(uint8_t message);
    void setFrame(uint32_t f);
    uint8_t word() const;
    uint32_t frame() const;
    /** Sign of pilot k at symbol s of the current frame. */
    int sign(uint32_t s, size_t k) const;
    /** Write the signs of every pilot at symbol s into out. */
    void fill(uint32_t s, std::vector<float>& out) const;
    /** The callable that setPilotSignSource takes. */
    PilotSignSource source() const;

private:
    struct State;
    std::shared_ptr<State> st_;
};

// ---------------------------------------------------------------------------
// What the receiver reads from the pilots
// ---------------------------------------------------------------------------

/** Add the pair product of symbol s (in-frame index, 1 .. S - 1) to the word
 *  soft vector x (size (S - 1) G, zero-filled by the caller before the first
 *  call): for every pilot k of group q, x[(s - 1) G + q]
 *  += p(s, k) p(s - 1, k) q_now[k] conj(q_prev[k]). The steady pilots carry no
 *  word and are left out, so what is read depends on this plan's signs alone. */
void airWordAccumulate(const AirPilotPlan& plan, uint32_t s, const PilotValues& q_now,
                       const PilotValues& q_prev, PilotValues& x);

struct AirWordDecision {
    uint8_t message = 0;      ///< the best of the 256 messages
    double margin = 0.0;      ///< (|C(best)| - |C(second)|) / sqrt(sum |x|^2)
    bool passes = false;      ///< margin >= kWordMargin
};
/** Decide the word over all 256 messages from a soft vector of at most 80
 *  entries. */
AirWordDecision decodeWord(const PilotValues& x);

/** E(k) = sum over symbols s in [first, last) of q_next[s][k] conj(q_prev[s][k]),
 *  the boundary product between two consecutive frames. */
PilotValues airBoundaryProduct(const std::vector<PilotValues>& q_prev,
                               const std::vector<PilotValues>& q_next, size_t first, size_t last);
/** The same over sub-blocks of `block` symbols: floor(S / block) vectors, the
 *  last S mod block symbols of the frame unused. */
std::vector<PilotValues> airSubBlockBoundaryProducts(const std::vector<PilotValues>& q_prev,
                                                     const std::vector<PilotValues>& q_next,
                                                     size_t block = kSubBlockSymbols);

/** The grid of per-frame timing slips the counter decision searches. */
struct AirSlipGrid {
    double dmax = 0.0;     ///< 250e-6 S Ls samples
    double step = 0.0;     ///< 0.4 N / (pi (kb_max - kb_min))
    int half_points = 0;   ///< ceil(dmax / step)
    int points = 0;        ///< 2 half_points + 1
};
AirSlipGrid airSlipGrid(const AirPilotPlan& plan);

struct AirCounterDecision {
    int best = 0;                ///< counter of the frame before the first boundary
    double x = 0.0;              ///< normalized statistic, compare to a threshold
    double slip = 0.0;           ///< samples a frame, parabola-refined
    int slip_index = 0;          ///< grid index of the best slip (0 .. points - 1)
    std::vector<double> T;       ///< best statistic per hypothesis (64)
};
/** Counter decision with slip over boundary products e[0 .. K - 1] of
 *  consecutive boundaries; hypothesis h is the counter of the frame before the
 *  boundary of e[0]. `boundary_of` (optional) gives the boundary index of each
 *  entry, so several sub-block entries of one boundary share its hypothesis
 *  (the sub-block form). `fix_h` >= 0 restricts the best to one hypothesis.
 *  `dmax` = 0 searches no slip.
 *
 *  A boundary between two frames with a preamble between them spans more symbol
 *  durations than S, so its slip under a clock offset is larger in that
 *  proportion. `factor` (optional) holds one value for each entry of `e`: the
 *  searched slip d is that of a boundary of factor 1, and entry i is turned by
 *  factor[i] x d. Entries of one boundary take that boundary's factor. Without
 *  it every factor is 1. Throws std::invalid_argument when `e`, `boundary_of`,
 *  `factor`, or the pilots of an entry disagree in length. */
AirCounterDecision decideCounter(const AirPilotPlan& plan, const std::vector<PilotValues>& e,
                                 double dmax, double step, int fix_h = -1,
                                 const std::vector<int>* boundary_of = nullptr,
                                 const std::vector<double>* factor = nullptr);

/** The values the demodulator's last symbol gave at the pilot bins, as a
 *  PilotValues. */
PilotValues airPilotValues(const ComplexBuf& last_pilot_values);

} // namespace gw
