/**
 * @file air_frame.hpp
 * @brief Frame arithmetic of the stream air interface: frame length by rule,
 *        superframe, restart periods, the codeword grid of a period, the
 *        interleaver class and parameters, tune-in positions, burst length,
 *        the preamble interval, and the net rate. Pure functions of the plan
 *        and the mode; no signal is touched and no state is kept.
 *
 * Integers throughout. Where a rule is a quotient or a rounding (the frame
 * length, the restart grid, the interleaver depth, the preamble interval, the
 * rates), it is evaluated on integers, so no result depends on how a floating
 * point division rounds. The only doubles are the rate and the delay in
 * seconds, formed from two exact integers as the last step.
 *
 * Terms
 *   plan      the OFDM numerology: FFT size, cyclic prefix, sample rate, and
 *             the data cells a symbol (D). Ls is the samples a symbol.
 *   cell      one data carrier of one OFDM symbol.
 *   frame     S symbols; the superframe is kAirSuperframeFrames frames.
 *   period    the cells between two restart points; N cells. The codeword
 *             grid and every interleaver block start again at a restart point.
 *   grid      F full codewords back to back from the period's first cell, then
 *             one tail that ends exactly at the period's last cell.
 */
#pragma once

#include "link_modes.hpp"
#include "types.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace gw {

// =========================================================================
// Constants
// =========================================================================

/** Frames in a superframe: the range of the frame counter. */
inline constexpr uint32_t kAirSuperframeFrames = 64;

/** The frame lasts at least this many milliseconds. */
inline constexpr uint32_t kAirFrameMinMs = 100;

/** The frame holds at least this many cells (one mode 48 codeword of 2112
 *  cells plus four 128-cell copies of the reference header). */
inline constexpr uint32_t kAirFrameRefCells = 2624;

/** A frame lasts at most this many seconds. */
inline constexpr uint32_t kAirFrameMaxSeconds = 12;

/** The interleaving window, in milliseconds. */
inline constexpr uint32_t kAirIlWindowMs = 100;

/** The convolutional interleaver is this fraction of the reference frame
 *  deep: kAirConvDepthNum / kAirConvDepthDen = 3/4. */
inline constexpr uint32_t kAirConvDepthNum = 3;
inline constexpr uint32_t kAirConvDepthDen = 4;

/** The scrambler's codeword index has 16 bits: a superframe holds at most
 *  this many codewords of the plan's densest mode. */
inline constexpr uint32_t kAirMaxCodewordsPerSuperframe = 65535;

/** Cells in the shortest codeword of the mode table (4096-QAM 2/3: 2160 bits,
 *  12 a cell). */
inline constexpr uint32_t kAirMinCodewordCells = 180;

/** Cells of one copy of the reference header; sizes the reference frame of the
 *  convolutional interleaver together with the copy count `c_m`. */
inline constexpr uint32_t kAirRefHeaderCellsPerCopy = 128;

/** Bytes a container adds to its payload: header 2, CRC-32 4. */
inline constexpr uint32_t kAirContainerOverheadBytes = 6;

/** Tag of the block interleaver's seed. */
inline constexpr uint32_t kAirCellPermTag = 0xCE11u;

/** Whole symbols the padded preamble spends on its short block (`M_sh`). */
inline constexpr uint32_t kAirPreambleShortSymbols = 3;

/** Cells of the mode 48 codeword: the shortest burst holds at least one. */
inline constexpr uint32_t kAirBurstFloorCells = 2112;

/** Restart the codeword grid at every preamble. Off: the grid restarts only at
 *  a superframe start (or a burst start). The functions below take the choice
 *  as a parameter, so both are testable. */
inline constexpr bool kAirPreambleRestarts = false;

// =========================================================================
// Plan, frame, superframe, cell index
// =========================================================================

/** The numerology the arithmetic needs, as integers. */
struct AirPlan {
    uint32_t fft_size    = 0;
    uint32_t cp_samples  = 0;   ///< cyclic prefix, samples
    uint32_t sample_rate = 0;   ///< Hz
    uint32_t data_cells  = 0;   ///< D: data cells a symbol
    uint64_t symbolSamples() const { return static_cast<uint64_t>(fft_size) + cp_samples; }
};

/** The plan of an OFDM parameter set: `D` from its subcarrier allocation (so
 *  it throws what computeAllocation throws for an invalid plan). */
AirPlan airPlanFromOfdm(const OFDMParams& ofdm);
/** The same for a caller that has the data carrier count already. */
AirPlan airPlanFromOfdm(const OFDMParams& ofdm, size_t data_cells);

/** The frame of a plan. When `ok` is false `reason` is a sentence for the user
 *  and the other fields still hold the rule's values. */
struct AirFrame {
    bool        ok = false;
    std::string reason;
    uint64_t    symbols = 0;           ///< S
    uint64_t    cells_per_frame = 0;   ///< S x D
    uint64_t    frame_samples = 0;     ///< S x Ls
    uint64_t    superframe_cells = 0;  ///< N_sf = 64 S D
    uint64_t    superframe_samples = 0;
};

/** S = max(ceil(kAirFrameMinMs fs / (1000 Ls)), ceil(kAirFrameRefCells / D)),
 *  refused when S < 2, when a frame lasts more than kAirFrameMaxSeconds, or
 *  when a superframe could hold more than kAirMaxCodewordsPerSuperframe
 *  codewords of kAirMinCodewordCells cells. */
AirFrame airFrame(const AirPlan& plan);

/** A cell as (frame, symbol, data carrier). `frame` is not wrapped: a cell
 *  past the superframe's end has frame >= kAirSuperframeFrames. */
struct AirCell {
    uint64_t frame = 0;
    uint32_t symbol = 0;
    uint32_t carrier = 0;
};

/** Superframe cell index q = (f S + s) D + d. */
uint64_t airCellIndex(uint64_t S, uint64_t D, uint64_t f, uint64_t s, uint64_t d);

/** Inverse of airCellIndex for any q (frame = q / (S D), unwrapped). */
AirCell airCellOfIndex(uint64_t S, uint64_t D, uint64_t q);

// =========================================================================
// Per-mode quantities
// =========================================================================

struct AirModeInfo {
    bool     defined = false;   ///< the mode is in the mode table
    uint8_t  mode = 0;
    uint64_t n_tx = 0;          ///< transmitted codeword bits
    uint64_t k = 0;             ///< information bits of the mother code
    uint64_t p0 = 0;            ///< leading information positions never sent
    uint64_t bps = 0;           ///< bits a cell
    uint64_t r = 0;             ///< copies of each codeword's cells
    uint64_t U = 0;             ///< cells of one copy, ceil(n_tx / bps)
    uint64_t C = 0;             ///< cells a codeword, U r
    uint64_t B_full = 0;        ///< payload bytes of a full codeword
    uint32_t c_m = 0;           ///< copies of the reference header (linkModeRefHeaderCopies)
    bool     rs_outer = false;  ///< the mode has an outer code
};

/** The quantities of mode `mode` from the product's own tables. `defined` is
 *  false (and the rest zero) for an index the mode table does not define, and
 *  also for a mode whose outer code does not fit its LDPC payload. */
AirModeInfo airModeInfo(uint8_t mode);

// =========================================================================
// Restart points and the grid of a period
// =========================================================================

/** The restart period that holds frame `f`. */
struct AirRestart {
    bool     ok = false;
    std::string reason;
    uint32_t f_r = 0;       ///< counter of the frame that holds the restart point
    uint32_t frames = 0;    ///< frames in the period
    uint64_t N = 0;         ///< cells in the period
    uint64_t Q_r = 0;       ///< superframe cell index of its first cell
};

/** Without `preamble_restarts` the period is the superframe (f_r = 0, 64
 *  frames). With it a period is `P_pre` frames from f_r = P_pre floor(f / P_pre);
 *  `P_pre` must be a power of two that divides kAirSuperframeFrames. */
AirRestart airRestart(const AirFrame& frame, uint32_t f, bool preamble_restarts,
                      uint32_t P_pre);

enum class AirTail { None, Shortened, Repeat, Filler };

/** The grid of a period of `N` cells for one mode. */
struct AirPeriod {
    bool     ok = false;
    std::string reason;
    uint64_t N = 0;
    uint64_t F = 0;                 ///< full codewords
    uint64_t L = 0;                 ///< leftover cells, N - F C
    AirTail  tail = AirTail::None;
    uint64_t Delta = 0;             ///< bits removed by shortening (0 unless Shortened)
    uint64_t n_sh = 0;              ///< transmitted bits of the shortened word
    uint64_t C_sh = 0;              ///< cells of the shortened word with its copies
    uint64_t repetition_cells = 0;  ///< repetition cells after the codeword
    uint64_t filler_cells = 0;      ///< filler cells (Filler tail only)
    uint64_t B_sh = 0;              ///< payload bytes of the shortened word
    uint64_t payload_bytes = 0;     ///< F B_full + B_sh
};

/** Fill a period. Shorten when all of: the bits removed leave the word its
 *  parity; at least a quarter of the information is kept; the outer code, if
 *  any, still fits; at least one payload byte remains. Otherwise repeat the
 *  last full codeword's parity cells, or send filler when the period holds no
 *  full codeword. Refused (`ok` false) for an undefined mode or N = 0. */
AirPeriod airPeriod(const AirModeInfo& mode, uint64_t N);

/** The tail of a period whose leftover is `L` cells (0 < L < C), and whether
 *  the period holds a full codeword. The same rule as airPeriod. */
AirPeriod airTailForLeftover(const AirModeInfo& mode, uint64_t L, bool has_full_codeword);

// =========================================================================
// Interleaving
// =========================================================================

enum class AirFraming { Broadcast, Burst };
enum class AirInterleaverKind { Block, Convolutional };

/** Parameters of the convolutional interleaver of one mode on one plan. */
struct AirConv {
    uint64_t S_m = 0;    ///< reference frame, symbols
    uint64_t B_c = 0;    ///< branches
    uint64_t P0 = 0;     ///< ceil(T / (B_c - 1))
    uint64_t M = 0;      ///< ceil(P0 / B_c)
    uint64_t P = 0;      ///< branch pitch, cells (M B_c)
    uint64_t D_il = 0;   ///< end-to-end delay, cells ((B_c - 1) P)
    /** B_c divides kAirSuperframeFrames, so a cell's branch follows from its
     *  superframe cell index. */
    bool     divides_superframe = false;
};

/** Reference frame S_m, then T = 3 S_m D / 4, B_c = 1 + max(1, floor(T / C)),
 *  P0 = ceil(T / (B_c - 1)), M = ceil(P0 / B_c), P = M B_c, D_il = (B_c - 1) P.
 *  Defined for every mode; used only on a robust broadcast mode. */
AirConv airConvParams(const AirPlan& plan, const AirModeInfo& mode);

/** Cells of the interleaving window, ceil(kAirIlWindowMs fs / (1000 Ls)) D. */
uint64_t airIlWindowCells(const AirPlan& plan);

struct AirInterleaver {
    bool     ok = false;
    std::string reason;
    AirInterleaverKind kind = AirInterleaverKind::Block;
    bool     robust = false;    ///< broadcast mode with C > T_il / 2
    uint64_t T_il = 0;
    uint64_t K_b = 0;           ///< codewords a block (Block kind)
    AirConv  conv;              ///< Convolutional kind only
    uint64_t delay_cells = 0;   ///< worst-case byte delay: 2 K_b C, or 2 C + D_il
};

/** The interleaver of a mode: a burst always uses blocks of one codeword; a
 *  broadcast mode is robust (convolutional) when 2 C > T_il, otherwise dense
 *  (blocks of K_b = floor(T_il / C) codewords). Refused when a robust mode's
 *  B_c does not divide the superframe. */
AirInterleaver airInterleaver(const AirPlan& plan, const AirModeInfo& mode,
                              AirFraming framing);

/** Delay in symbols and in seconds for a count of cells. */
double airCellsToSymbols(const AirPlan& plan, uint64_t cells);
double airCellsToSeconds(const AirPlan& plan, uint64_t cells);

/** Blocks of a period: block b covers period cells
 *  [b K_b C, min((b + 1) K_b C, N)). */
uint64_t airBlockCount(uint64_t N, uint64_t K_b, uint64_t C);
uint64_t airBlockLength(uint64_t N, uint64_t K_b, uint64_t C, uint64_t b);
std::vector<uint64_t> airBlockLengths(uint64_t N, uint64_t K_b, uint64_t C);

/** Seed of the cell permutation of a block of `L_b` cells:
 *  mix32(interleaver_seed, L_b, kAirCellPermTag). */
uint32_t airBlockSeed(uint32_t interleaver_seed, uint64_t L_b);

/** The input at continuous stream position Q goes to channel position
 *  Q + (Q mod B_c) P. */
uint64_t airConvChannelPosition(uint64_t Q, uint64_t B_c, uint64_t P);

/** The input position that lands on channel position X (negative when the
 *  channel cell precedes the stream's first input). */
int64_t airConvInputOfChannel(uint64_t X, uint64_t B_c, uint64_t P);

/** A channel position carries start-up filler when its input is below the
 *  position Q_s at which the transmitter started. */
bool airConvChannelIsStartupFiller(uint64_t X, uint64_t Q_s, uint64_t B_c, uint64_t P);

// =========================================================================
// Tune-in and a transmitter that starts inside a superframe
// =========================================================================

/** Continuous broadcast only (a burst starts at its first cell and has no
 *  frame to tune in to). The first codeword (robust mode) or block (dense
 *  mode) that starts at or after the first cell of frame `f`, where it starts and where it is
 *  complete. All cell indices are period cell indices (u). When no codeword or
 *  block of this period starts at or after the frame, the next period's first
 *  one is named (`next_period`), assuming that period has the same mode and
 *  length. */
struct AirBoundary {
    bool     ok = false;
    std::string reason;
    AirRestart restart;
    AirInterleaverKind kind = AirInterleaverKind::Block;
    uint64_t u0 = 0;            ///< first cell of frame f in its period
    uint64_t index = 0;         ///< codeword w* (robust) or block b* (dense)
    bool     next_period = false;
    uint64_t u_start = 0;       ///< first cell of that codeword or block
    uint64_t u_complete = 0;    ///< channel cell at which it is complete
    AirCell  start;             ///< position of u_start (its frame on the same count as f, so 64 and up in the next superframe)
    AirCell  complete;          ///< position of u_complete (same frame count)
    uint64_t filler_cells = 0;  ///< u_start - u0
};

/** Receiver that is aligned in frame `f`: the codeword or block it can decode
 *  first. `P_pre` is read only with `preamble_restarts`. A codeword that is
 *  followed by repetition cells (the last full codeword before a repeated
 *  tail, or a shortened word) is complete at the period's last cell. */
AirBoundary airTuneIn(const AirPlan& plan, uint8_t mode, bool preamble_restarts,
                      uint32_t P_pre, uint32_t f);

/** Transmitter whose first frame is `f`: the next codeword or block of that
 *  period's grid and the filler cells before it. Same arithmetic as the
 *  receiver's, with one difference: a last block that holds repetition cells
 *  only repeats a codeword this transmitter never sent, so it is filler too
 *  and the next period's first block is named. */
AirBoundary airTxStart(const AirPlan& plan, uint8_t mode, bool preamble_restarts,
                       uint32_t P_pre, uint32_t f);

// =========================================================================
// Bursts
// =========================================================================

/** How the shortest burst is set. */
enum class AirBurstFloor {
    PilotWord,   ///< ceil(kAirBurstFloorCells / D) symbols
    OneFrame     ///< S symbols (the narrow single-sideband plan)
};

/** N_min under the chosen floor. */
uint64_t airBurstMinSymbols(const AirPlan& plan, const AirFrame& frame, AirBurstFloor floor);

struct AirBurst {
    bool     ok = false;
    std::string reason;
    uint64_t n_sym = 0;
    uint64_t n_min = 0;
    uint64_t N = 0;                ///< n_sym D
    uint64_t frames = 0;           ///< frames the burst spans, the last maybe partial
    uint64_t last_frame_symbols = 0;  ///< symbols of the last frame (S when whole)
    AirPeriod period;
    uint64_t capacity_bytes = 0;   ///< F B_full + B_sh
};

/** The burst of exactly `n_sym` symbols, refused outside [N_min, 64 S]. A
 *  burst whose capacity is below a message is not refused here: the caller
 *  compares `capacity_bytes`. */
AirBurst airBurst(const AirPlan& plan, uint8_t mode, uint64_t n_sym, AirBurstFloor floor);

/** The smallest burst, from N_min up to 64 S symbols, whose capacity holds
 *  `message_bytes`. Refused (with the shortest length tried and the largest
 *  capacity found) when none does, or when there is nothing to send. */
AirBurst airBurstFor(const AirPlan& plan, uint8_t mode, uint64_t message_bytes,
                     AirBurstFloor floor);

// =========================================================================
// Preamble interval and padded preamble length
// =========================================================================

struct AirPreamble {
    bool     ok = false;
    std::string reason;
    uint64_t P_1 = 0;               ///< max(1, round(1 s / (S T_sym))), halves rounded up
    uint32_t P_pre = 0;             ///< the power of two nearest P_1 on a log scale
    uint64_t short_block_samples = 0;   ///< 2.5 N
    uint64_t pad_samples = 0;       ///< M_sh Ls - 2.5 N
    uint64_t padded_samples = 0;    ///< (M_sh + K) Ls
};

/** Frames between preambles, `P_pre` = 2^round(log2(P_1)), and the padded
 *  preamble of K long symbols. P_1 is computed on integers
 *  (floor((2 fs + S Ls) / (2 S Ls))). The exponent is the smallest n >= 0
 *  with P_1^2 < 2^(2 n + 1): round(log2 P_1) = n exactly when
 *  2^(n - 1/2) <= P_1 < 2^(n + 1/2), and no integer P_1 sits on a half step,
 *  so no tie exists. Refused when the plan's frame is refused or the FFT size
 *  is not a multiple of 4. */
AirPreamble airPreamble(const AirPlan& plan, uint32_t K);

// =========================================================================
// Capacity
// =========================================================================

/** Whether `how` puts a preamble before the frame with counter `f`. */
constexpr bool airPreambleBefore(AirPreambles how, uint32_t P_pre, uint64_t f) {
    return how == AirPreambles::Cadence ? P_pre != 0 && f % P_pre == 0
                                        : how == AirPreambles::Beacon && f % kAirSuperframeFrames == 0;
}

/** Frames from one preamble to the next; 0: there are none. */
constexpr uint32_t airPreambleEvery(AirPreambles how, uint32_t P_pre) {
    return how == AirPreambles::Cadence ? P_pre : how == AirPreambles::Beacon ? kAirSuperframeFrames : 0u;
}

/** Preambles before the `frames` frames from frame `first` on, counted from the
 *  epoch (64 x superframe + counter). */
constexpr uint64_t airPreamblesIn(AirPreambles how, uint32_t P_pre, uint64_t first, uint64_t frames) {
    const uint64_t every = airPreambleEvery(how, P_pre);
    return every == 0 ? 0 : (first + frames + every - 1) / every - (first + every - 1) / every;
}

struct AirRate {
    bool     ok = false;
    std::string reason;
    uint64_t payload_bytes = 0;   ///< container payload bytes of one superframe
    uint64_t air_samples = 0;     ///< samples of one superframe with its preambles
    uint32_t n_pre = 0;           ///< preambles a superframe
    uint64_t preamble_samples = 0;///< samples of one padded preamble
    uint32_t sample_rate = 0;
    /** 8 x payload_bytes x sample_rate / air_samples, b/s. */
    double bitsPerSecond() const;
};

/** Net payload of one superframe and its air time. `preamble_restarts` is
 *  read only at the full cadence (periods of P_pre frames); with fewer
 *  preambles the superframe is one period, and combining either with
 *  `preamble_restarts` is refused. `K` is the preamble's long symbols. */
AirRate airNetRate(const AirPlan& plan, uint8_t mode, AirPreambles preambles,
                   bool preamble_restarts, uint32_t K);

} // namespace gw
