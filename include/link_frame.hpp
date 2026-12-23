/**
 * @file link_frame.hpp
 * @brief Cell-level frame codec of air interface v2.
 *
 * Turns packets into the data cells of one fixed-length frame and the
 * equalized cells of one frame back into packets. It does no OFDM, no
 * synchronization and no audio: a "cell" is one data carrier of one OFDM
 * symbol, exactly what OFDMModulator::modulateSymbols() takes and
 * OFDMDemodulator::demodulate() returns.
 *
 * Frame, in cell order (cells = data_cells_per_symbol x symbols_per_frame):
 *
 *   [ PLS: 128 x pls_copies cells ][ K codewords ][ filler ]
 *
 * The receiver cuts frames by counting symbols, so a lost PLS costs that
 * frame's payload and nothing else.
 *
 * One codeword, TX order:
 *   container (header, data, CRC-32) -> scrambler -> Reed-Solomon (optional,
 *   mode table) -> LDPC -> seeded bit permutation -> Gray map -> cells, sent
 *   `repeat` times. All K x cells_per_codeword codeword cells of the frame then
 *   pass one seeded cell permutation and follow the PLS cells.
 *
 * Constants and seeds (every one is implemented as written here):
 *
 *   kLinkModeTableId        4       mode-table identity, part of the plan check
 *   kLinkPlsBits            24      mode 6, counter 6, plan check 4, CRC-8 8
 *   kLinkPlsCellsPerCopy    128     four RM(32,6) codewords, BPSK
 *   kLinkPlsPermSeed        0x504C5332   PLS cell permutation (fixed)
 *   kLinkPlsMaskSeed        0x4D41534B   PLS whitening mask   (fixed)
 *   bit permutation seed    linkMix(interleaver_seed, n, 0xB175)
 *   cell permutation seed   linkMix(interleaver_seed, K x cells_per_codeword,
 *                                   0xCE11)
 *   scrambler               PRBS x^15 + x^14 + 1, seed linkScramblerSeed()
 *   filler                  QPSK cells from the same PRBS, index 0x7F
 *   decoder                 layered min-sum BP, 25 iterations, PWL demap, the
 *                           min-sum normalization of ldpcRecommendedNormalization()
 *                           for the mode's code
 *   frame counter           6 bits in the PLS; a locked receiver accepts only the
 *                           expected counter (LinkCounterTracker)
 *   spare info bits         a code whose k is not a multiple of 8 (Short rates 1/4,
 *                           2/5, 3/5, 3/4, 9/10 of the Protograph set) carries k % 8
 *                           zero bits that the decoder is not told about
 *                           (setKnownZeroTail stays off: measured no gain)
 *
 * Packets and containers:
 *
 *   container   [hdr 2][data C-6][CRC-32 4]; hdr = pointer (11 bits, MSB
 *               first) then sequence (5 bits). pointer counts from the first
 *               byte after the header to the first packet header that starts
 *               in this container; 0x7FF = none. CRC-32 (types.hpp crc32) is
 *               big-endian over header and data, computed before scrambling.
 *   packet      [hdr 2][data len][CRC-16 2]; hdr = stream (3 bits), length
 *               1..2047 (11 bits, the data bytes only), two flag bits that are
 *               zero. CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no
 *               reflection, no final XOR; known answer "123456789" -> 0x29B1)
 *               over the 2 header bytes and the data, sent big-endian after
 *               the data. A packet is len + 4 bytes on air. 0x0000 = padding
 *               to the end of the container. A header never straddles two
 *               containers: with one byte left it is a 0x00 pad byte. The
 *               receiver drops a packet whose CRC fails (stats
 *               packet_crc_failures): a silent loss of exactly 32 containers
 *               (a multiple of the 5-bit sequence number) can otherwise
 *               splice the head of one packet onto the tail of another.
 *   bit order   LinkMode::bit_perm selects the permutation of the LDPC
 *               codeword bits: 0 = the seeded permutation above, 1 = the
 *               BitInterleaver default order (interleaver.hpp).
 */
#pragma once

#include "types.hpp"
#include "ldpc.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace gw {

// =========================================================================
// Mode table
// =========================================================================

/** Identity of the standard mode table; hashed into the plan check. Both ends
 *  of a link must run the same table: a receiver whose table id differs
 *  refuses nearly every frame (the plan check differs in 15 of 16 cases).
 *  The reserved range below is room for growth between releases, not a way to
 *  mix versions on one link: adding or changing any entry changes this id. */
inline constexpr uint8_t kLinkModeTableId = 4;

/** Table capacity (the PLS mode field is 6 bits).
 *    0 .. 43   standard run (Protograph Short, Reed-Solomon outer code)
 *   44 .. 47   unassigned: not defined, refused as undefined; kept free so
 *              the standard run can grow
 *   48 .. 51   LowRate codes without an outer code: BPSK and QPSK at 1/4
 *              (48, 49) and at 1/3 (50, 51)
 *   52 .. 63   reserved for new modes (undefined today) */
inline constexpr size_t  kLinkModeCapacity      = 64;
inline constexpr size_t  kLinkModeStandardCount = 44;
inline constexpr uint8_t kLinkModeLowRateFrom   = 48;
inline constexpr size_t  kLinkModeLowRateCount  = 4;
inline constexpr size_t  kLinkModeDefinedCount  = kLinkModeStandardCount + kLinkModeLowRateCount;
inline constexpr uint8_t kLinkModeReservedFrom  = 52;

struct LinkMode {
    Modulation       mod          = Modulation::QPSK;
    FECRate          rate         = FECRate::Rate_1_2;
    LDPCBlockSize    block        = LDPCBlockSize::Short;
    LDPCConstruction construction = LDPCConstruction::Protograph;
    uint8_t          repeat       = 1;     ///< copies of each codeword's cells; the RX adds their LLRs
    bool             rs_outer     = true;  ///< 16 parity bytes per RS codeword (RSOuterPlan)
    uint8_t          hierarchy    = 0;     ///< hierarchical-modulation setting; 0 = none (every entry today)
    uint8_t          bit_perm     = 0;     ///< codeword bit order: 0 = seeded permutation, 1 = BitInterleaver default order
};

/** Mode `index` of the standard table, or nullptr when it is not defined.
 *  Layout: 0 BPSK 1/2 x4, 1 BPSK 1/2 x2, 2 QPSK 1/2 x4, 3 QPSK 1/2 x2; then
 *  BPSK 1/2 .. 3/4 (4..7), QPSK 1/2 .. 3/4 (8..11), 16-QAM 1/2 .. 5/6
 *  (12..17), 64-QAM 1/2 .. 9/10 (18..25), 256-QAM, 1024-QAM and 4096-QAM
 *  2/3 .. 9/10 (26..31, 32..37, 38..43). Rates in each run: 1/2, 3/5, 2/3,
 *  3/4, 4/5, 5/6, 8/9, 9/10 as far as the run goes. Then 48 BPSK LowRate 1/4,
 *  49 QPSK LowRate 1/4, 50 BPSK LowRate 1/3, 51 QPSK LowRate 1/3 (no outer
 *  code, repeat 1). */
const LinkMode* linkMode(uint8_t index);

/** Index of the table mode with this modulation, rate, repetition, and code
 *  construction (Short block), or -1 when the table has none. */
int linkModeIndex(Modulation mod, FECRate rate, uint8_t repeat = 1,
                  LDPCConstruction construction = LDPCConstruction::Protograph);

/** The table mode a plain (modulation, code rate) choice means: the
 *  unrepeated standard mode when the table has one, otherwise the unrepeated
 *  LowRate mode (rates 1/4 and 1/3 exist only there). -1 when the table has
 *  neither. */
int linkModeFor(Modulation mod, FECRate rate);

// =========================================================================
// Frame geometry
// =========================================================================

struct LinkFrameConfig {
    size_t   data_cells_per_symbol = 0;
    size_t   symbols_per_frame     = 0;
    uint8_t  pls_copies            = 1;
    uint32_t interleaver_seed      = 0x47574C4Bu;
    uint8_t  preamble_long_syms    = 2;   ///< identical long symbols in the preamble, 2 to 16
};

/** Preamble energy on the data carriers over N0, summed over the long symbols,
 *  that the receiver's acquisition statistic needs to find 600 of 600
 *  preambles (measured with the preamble detector of the time, at a false-alarm
 *  rate of 1e-9 a position: every cell at 82 or more found 600 of 600, cells at
 *  63 to 70 missed 0.3 to 2 %). */
inline constexpr float kLinkPreambleEnergyTarget = 80.f;

/** Es/N0 (dB) at which mode `mode_index` loses 1 % of its codewords: the
 *  through-receiver measurement where there is one (BPSK 1/2 x4, LowRate
 *  BPSK 1/4, QPSK 1/2, 64-QAM 2/3), the codec point of linkPlsCopiesFor's
 *  table for modes 1 to 7, 49, 50, and 51, and for every other defined mode the
 *  modulation and code threshold less 10 log10(repeat). NaN for a mode that is
 *  not defined. */
float linkModeLossPointDb(uint8_t mode_index);

/** Offset search range, in subcarriers either side of the nominal position,
 *  that linkPreambleMinLongSyms assumes when none is given: the drift limit of
 *  a carrier with no acquisition range (kCarrierDriftLimitSubcarriers). */
inline constexpr double kLinkDefaultAcceptRangeSubcarriers = 16.0;

/** The fewest identical long symbols (2 to 16) whose block the receiver can
 *  acquire on `n_data` data carriers at all. The search statistic reads at most
 *  K x n_data on a noiseless block (measured: 12.0 for K = 2 on 6 data
 *  carriers) and about half of that at 0 dB Es/N0, and acquisition needs it
 *  above the search threshold ln(4 K H / 1e-6): K long bodies, H offset
 *  hypotheses (preambleSearchHypotheses of the accept range plus the search
 *  guard), 1e-6 the false-alarm probability a start position
 *  (kAcquirePfaA). So the smallest K with K x n_data >= 2 ln(4 K H / 1e-6).
 *  `accept_range_subcarriers` is the plan's accept range (its acquisition range,
 *  or the drift limit when it has none). 0 when even 16 is not enough. */
uint8_t linkPreambleMinLongSyms(size_t n_data,
                                double accept_range_subcarriers = kLinkDefaultAcceptRangeSubcarriers);

/** The same for plan `ofdm`, with the hypotheses its search really tests
 *  (preambleSearchHypothesesFor: a plan whose active band is under half the FFT
 *  searches 12 subcarriers further on each side). The `n_data` form above counts
 *  the plain range, which is right for a plan that is not narrow only; use this
 *  one wherever the plan is known. */
uint8_t linkPreambleMinLongSyms(const OFDMParams& ofdm,
                                double accept_range_subcarriers = kLinkDefaultAcceptRangeSubcarriers);

/** The `ofdm` form from the plan's counts, for a caller that has them already:
 *  data carriers, active carriers (data and pilots), and the FFT size. */
uint8_t linkPreambleMinLongSymsOfCounts(size_t n_data, size_t n_active, size_t fft_size,
                                        double accept_range_subcarriers = kLinkDefaultAcceptRangeSubcarriers);

/** Identical long symbols (2 to 16) a preamble needs so that its energy on the
 *  `n_data` data carriers reaches kLinkPreambleEnergyTarget at the loss point
 *  of `floor_mode`, the most robust mode the carrier can transmit, and so that
 *  it can be acquired at all (linkPreambleMinLongSyms): the larger of
 *  clamp(ceil(E_t / (n_data x 10^(S/10))), 2, 16) and that minimum. 2 when
 *  n_data is 0 or the mode is not defined. Returns 0 when 16 long symbols do
 *  not make the preamble acquirable on `n_data` carriers. */
uint8_t linkPreambleLongSymsFor(uint8_t floor_mode, size_t n_data);

/** The same for plan `ofdm` (its data carriers, and the minimum of
 *  linkPreambleMinLongSyms(ofdm)). */
uint8_t linkPreambleLongSymsFor(uint8_t floor_mode, const OFDMParams& ofdm);

/** What both ends of a carrier derive from the plan alone: the frame shape and
 *  the preamble length. Nothing in it is judged at run time (an adaptive cap,
 *  the local noise), so two ends that share the declared mode set, the
 *  numerology, and the overrides build the same preamble and the same frames. */
struct LinkFrameProfile {
    uint8_t K          = 2;   ///< identical long symbols in the preamble, 2 to 16
    size_t  symbols    = 0;   ///< OFDM symbols a frame holds
    uint8_t pls_copies = 1;   ///< PLS copies at the head of the frame
    int     floor_mode = -1;  ///< most robust declared mode; -1 when the profile was not derived from a set
};

/** Smallest symbols_per_frame, at least `first_symbols` and at most 4096, for
 *  which a frame of `cfg` (data cells, PLS copies, preamble_long_syms and
 *  interleaver as given; symbols_per_frame is ignored) holds at least one
 *  codeword of `mode_index`. 0 when no such frame exists; then `reason`, when
 *  given, holds the geometry's last refusal. */
size_t linkMinFrameSymbols(const LinkFrameConfig& cfg, uint8_t mode_index,
                           size_t first_symbols, std::string* reason = nullptr);

/** The frame profile of a carrier from the modes its plan declares (its base
 *  mode, its VCM slots, its whole adaptive ladder from bottom to top), with
 *  nothing judged locally. The result does not depend on the order of
 *  `declared_modes`, on duplicates, or on which of the modes are sent.
 *    floor_mode  the declared mode with the lowest loss point
 *                (linkModeLossPointDb; the lowest index among equals);
 *    K           the largest linkPreambleLongSymsFor(mode, data carriers) over
 *                the declared modes;
 *    pls_copies  the largest linkPlsCopiesFor(mode) over the declared modes
 *                (the loss points and the PLS table are measured separately,
 *                so no one mode is assumed to need the most of both);
 *    symbols     the largest, over the declared modes, of the smallest frame
 *                that lasts at least `frame_target_s` and holds the PLS and
 *                one codeword of that mode.
 *  `override_K` (2 to 16) and `override_symbols` replace the derived K and
 *  frame length when not 0; an overridden frame must still hold one codeword
 *  of every declared mode. Throws std::invalid_argument, with a sentence a user
 *  can act on, for an empty or undefined mode, an override out of range, a
 *  carrier too narrow for an acquirable preamble, or a mode that fits no
 *  frame of up to 4096 symbols. */
LinkFrameProfile linkFrameProfileFor(const OFDMParams& ofdm,
                                     const std::vector<uint8_t>& declared_modes,
                                     double frame_target_s,
                                     uint8_t override_K = 0,
                                     size_t override_symbols = 0);

struct LinkFrameGeometry {
    size_t symbols                    = 0;  ///< symbols_per_frame, kept for linkNetBitrate
    size_t cells                      = 0;  ///< data_cells_per_symbol x symbols_per_frame
    size_t pls_cells                  = 0;  ///< 128 x pls_copies
    size_t cells_per_codeword         = 0;  ///< ceil(n / bits_per_cell) x repeat
    size_t codewords                  = 0;  ///< floor((cells - pls_cells) / cells_per_codeword)
    size_t filler_cells               = 0;
    size_t container_bytes            = 0;  ///< LDPC payload minus RS parity
    size_t payload_bytes_per_codeword = 0;  ///< container_bytes - 6
    size_t payload_bytes_per_frame    = 0;  ///< codewords x payload_bytes_per_codeword
    bool        ok                    = false;
    std::string reason;                     ///< set when ok is false
};

/** Geometry of one frame in one mode. ok is false, with a reason, for an
 *  undefined mode, an empty frame, a frame too short for its PLS, a frame that
 *  holds no whole codeword, and a container whose data does not fit the
 *  11-bit pointer. */
LinkFrameGeometry linkFrameGeometry(const LinkFrameConfig& cfg, uint8_t mode_index);

/** Net payload rate in bit/s: payload bits per frame over the frame time,
 *  reduced by the preamble. The preamble (preamble_samples at sample_rate)
 *  recurs every preamble_interval_s of air time and costs that fraction of it;
 *  an interval of 0 or less means no recurring preamble. Returns 0 for a
 *  geometry that is not ok, or an interval no longer than the preamble. */
double linkNetBitrate(const LinkFrameGeometry& g, double symbol_duration_s,
                      size_t preamble_samples, double preamble_interval_s,
                      double sample_rate);

/** 4-bit hash of (data_cells_per_symbol, symbols_per_frame, pls_copies,
 *  interleaver_seed, kLinkModeTableId, and preamble_long_syms when that is not
 *  2, so every plan with the standard two long symbols keeps its value).
 *  Carried in the PLS so the two ends find out that they do not share a plan. */
uint8_t linkPlanCheck(const LinkFrameConfig& cfg);

/** PLS copies (LinkFrameConfig::pls_copies) a plan needs when `mode_index` is
 *  its most robust mode: the PLS word error must reach 1e-3 at an Es/N0 at
 *  least 2 dB below the mode's 1 % codeword-loss point. 0 for a
 *  mode that is not defined. */
uint8_t linkPlsCopiesFor(uint8_t mode_index);

/** Test hook, not for production: make encoders and decoders created after
 *  this call use `bit_perm` (0 or 1, see LinkMode::bit_perm) for mode
 *  `mode_index` instead of the table entry's value; -1 removes the override.
 *  The shipped table is not changed. */
void linkTestOverrideBitPerm(uint8_t mode_index, int bit_perm);

/** Frame cell indices (0 = first PLS cell) occupied by codeword `cw` of a
 *  frame in this mode, after the cell permutation. Empty when the geometry is
 *  not ok or `cw` is out of range. For tests and diagnostics. */
std::vector<size_t> linkCodewordCellIndices(const LinkFrameConfig& cfg,
                                            uint8_t mode_index, size_t cw);

// =========================================================================
// Seeded building blocks (public so tests and other layers can use them)
// =========================================================================

/** Seeded permutation of 0 .. len-1: Fisher-Yates driven by a 64-bit LCG. */
std::vector<uint32_t> linkPermutation(size_t len, uint32_t seed);

/** Nonzero 15-bit scrambler state for (frame counter, codeword index). */
uint16_t linkScramblerSeed(uint8_t counter, uint16_t index);

/** The 32-bit hash of three words behind every seed in this layer (FNV-style
 *  mixing). Fixed: both ends of a link compute it. mix32(1, 2, 3) == 0x37121CCC. */
uint32_t mix32(uint32_t a, uint32_t b, uint32_t c);

/** Dimensions of the LDPC code a mode names: `n` is the transmitted length
 *  (the mother code's length less its punctured leading positions), `k` the
 *  mother code's information bits. Cached per code. */
struct CodeDims { size_t n = 0; size_t k = 0; };
CodeDims codeDims(const LinkMode& m);

/** The bit permutation of a mode's full-length codeword: sent bit i = codeword
 *  bit perm[i], `n` entries (`codeDims(*linkMode(mode_index)).n`). The seeded
 *  permutation (mix32 of the seed, n, and a fixed tag) or the BitInterleaver
 *  default order, by the mode's `bit_perm` selector (a test override of the
 *  selector is honored). Empty for an undefined mode or an unknown selector. */
std::vector<uint32_t> linkModeBitPermutation(uint8_t mode_index, uint32_t interleaver_seed);

/** Filler cells `first .. first + count - 1` of the QPSK filler sequence of a
 *  frame with this counter: two bits a cell from the scrambler generator seeded
 *  with `linkScramblerSeed(counter, 0x7F)`, from the sequence's first cell. */
void linkFillerCells(uint8_t counter, size_t first, size_t count, ComplexBuf& out);

/** The receiver's cell conditioning: a cell whose value is not finite, or whose
 *  noise variance is not finite or not above 0, becomes 0 with the largest
 *  variance (an erasure); every variance is clamped to [1e-6, 1e6]. */
void linkSanitizeCell(ComplexSample& y, float& nv);

/** XOR `len` bytes with the PRBS x^15 + x^14 + 1 from `linkScramblerSeed`.
 *  Self-inverse. */
void linkScramble(uint8_t* data, size_t len, uint8_t counter, uint16_t index);

// =========================================================================
// PLS v2
// =========================================================================

inline constexpr size_t kLinkPlsCellsPerCopy = 128;

struct LinkPls {
    uint8_t mode       = 0;  ///< 6 bits
    uint8_t counter    = 0;  ///< 6 bits
    uint8_t plan_check = 0;  ///< 4 bits
};

/** Write pls_copies x 128 BPSK cells (unit power). `out` must hold that many. */
void linkPlsEncode(const LinkPls& pls, uint8_t pls_copies, ComplexSample* out);

/** Decode from per-cell LLRs (positive = bit 0, one per received cell, in
 *  frame order). Accepts when the CRC-8 passes, the mode is defined and the
 *  plan check equals `expected_plan_check`. */
bool linkPlsDecodeLlr(const float* cell_llr, uint8_t pls_copies,
                      uint8_t expected_plan_check, LinkPls& out);

/** The plan check a received PLS carries, whatever it is: the same decode as
 *  linkPlsDecodeLlr with every one of the 16 plan-check values accepted. Returns
 *  the value that passes (0 to 15, the CRC-8 and the mode are valid) with the
 *  word in `out`, or -1. A value other than the receiver's own means the far end
 *  runs another frame length, PLS copy count, interleaver, or preamble length;
 *  `pls_copies` is the count the cells were read with. */
int linkPlsFindPlanCheck(const float* cell_llr, uint8_t pls_copies, LinkPls& out);

/** Decode from equalized cells and their noise variances. The per-cell LLR is
 *  4 Re(y) / variance with the complex noise variance, clamped to
 *  +-50: the BPSK scale of the data path (SymbolMapper). A PLS cell
 *  is BPSK, so the real part carries half of the complex variance. */
bool linkPlsDecode(const ComplexSample* cells, const float* cell_noise_var,
                   uint8_t pls_copies, uint8_t expected_plan_check, LinkPls& out);

// =========================================================================
// Codeword container
// =========================================================================

inline constexpr uint16_t kLinkNoPointer     = 0x7FF;
inline constexpr size_t   kLinkContainerOverhead = 6;   ///< header 2 + CRC-32 4

/** Write the 2-byte header and the CRC-32 around data already placed at
 *  container[2 .. C-4). */
void linkContainerSeal(uint8_t* container, size_t container_bytes,
                       uint16_t pointer, uint8_t seq);

/** Check the CRC-32 and read the header. */
bool linkContainerOpen(const uint8_t* container, size_t container_bytes,
                       uint16_t& pointer, uint8_t& seq);

// =========================================================================
// Packets
// =========================================================================

struct LinkPacket {
    uint8_t              stream = 0;
    std::vector<uint8_t> data;
};

inline constexpr size_t kLinkMaxPacketBytes = 2047;     ///< data bytes (the 11-bit length field)
inline constexpr size_t kLinkPacketCrcBytes = 2;        ///< CRC-16 after the data, not in the length
inline constexpr unsigned kLinkMaxStreams   = 8;

/** Bytes (with packet headers) a transmit queue may hold. CarrierTx::push
 *  refuses a packet that would take the queue past this: 1 MiB is 85 s of
 *  backlog at 100 kbit/s and over 2 hours at 1 kbit/s, so a producer that
 *  outruns a stopped or slow transmitter is told, not left to grow memory. */
inline constexpr size_t kLinkMaxQueuedBytes = size_t(1) << 20;

/** Complete packets a LinkDepacketizer holds for pop(). When a consumer stops
 *  popping, the oldest packet is dropped for each new one and counted in
 *  LinkDepacketizerStats::packets_dropped_full. */
inline constexpr size_t kLinkMaxPendingPackets = 4096;

/** TX side: a queue of packets that fills containers. Copyable. */
class LinkPacketizer {
public:
    /** Queue one packet. False (nothing queued) for a stream above 7 or a
     *  length of 0 or more than 2047. */
    bool push(uint8_t stream, const uint8_t* data, size_t len);

    /** Fill `data_bytes` of container data. Continues the packet left over
     *  from the last call, then starts new ones; pads with zero bytes when the
     *  queue runs dry. Sets `pointer` to the offset of the first packet header
     *  that starts here (kLinkNoPointer when none). Returns the bytes taken
     *  from the queue (header and packet bytes, no padding). */
    size_t fillContainer(uint8_t* data, size_t data_bytes, uint16_t& pointer);

    bool   empty() const { return q_.empty(); }
    size_t queuedPackets() const { return q_.size(); }
    /** Bytes (with headers) still to be sent. */
    size_t queuedBytes() const { return bytes_ - off_; }
    void   clear();

private:
    std::deque<std::vector<uint8_t>> q_;  ///< header + payload per packet
    size_t bytes_ = 0;                    ///< total size of everything in q_
    size_t off_ = 0;                      ///< bytes of q_.front() already sent
};

struct LinkDepacketizerStats {
    uint64_t containers      = 0;  ///< containers fed
    uint64_t containers_lost = 0;  ///< reported lost (onLost count)
    uint64_t packets         = 0;
    uint64_t partials_dropped = 0; ///< packets abandoned part-way
    uint64_t resyncs         = 0;  ///< times a pointer re-established sync
    uint64_t seq_gaps        = 0;  ///< containers whose sequence number was not the next one
    uint64_t bad_containers  = 0;  ///< pointer out of range, flag bits set
    uint64_t packet_crc_failures = 0; ///< complete packets dropped because their CRC-16 failed
    uint64_t packets_dropped_full = 0; ///< complete packets dropped unread: kLinkMaxPendingPackets were waiting
};

/** RX side: feed containers in order, get complete packets. */
class LinkDepacketizer {
public:
    /** One container whose CRC passed. `data` is the container data
     *  (container_bytes - 6 bytes). */
    void onContainer(const uint8_t* data, size_t data_bytes,
                     uint16_t pointer, uint8_t seq);

    /** `count` containers (at least one) did not decode. The partial packet is
     *  dropped and the next container's pointer re-establishes sync. A frame
     *  that never reached LinkFrameDecoder::decodeFrame is reported with
     *  LinkFrameDecoder::onFramesSkipped(n, sink), which calls this. The 5-bit
     *  sequence number alone cannot reveal a loss of 32 containers or a
     *  multiple of it, so every loss must be reported. */
    void onLost(unsigned count = 1);

    /** The stream broke at a point where the containers lost cannot be told
     *  (a receiver lock loss): the partial packet is dropped and the next
     *  container's pointer re-establishes sync. Unlike onLost it counts no
     *  container as lost; whoever knows how many were lost reports that with
     *  LinkFrameDecoder::onFramesSkipped. */
    void onStreamBreak();

    /** Next complete packet, oldest first. False when none is waiting. */
    bool pop(LinkPacket& out);
    size_t available() const { return out_.size(); }

    const LinkDepacketizerStats& stats() const { return stats_; }
    void reset();

private:
    void dropPartial();
    void parseFrom(const uint8_t* data, size_t data_bytes, size_t pos);

    std::deque<LinkPacket> out_;
    LinkDepacketizerStats  stats_;
    bool    resync_   = true;
    bool    have_seq_ = false;
    uint8_t expect_seq_ = 0;
    bool    partial_  = false;
    LinkPacket partial_pkt_;
    size_t  partial_need_ = 0;
    size_t  partial_len_  = 0;   ///< data length (header field) of the packet being assembled
    void finishPacket();
};

// =========================================================================
// Frame counter tracking (the rule that keeps a false PLS out)
// =========================================================================

/** Follows the 6-bit frame counter of a PLS stream.
 *
 *  A PLS that passes its CRC-8, mode and plan checks is still a false accept
 *  once in about 6,000 noise vectors (measured 1.7e-4, one copy). The tracker
 *  cuts that by the 64 counter values: once locked it accepts a PLS only when
 *  its counter is the expected one, that is the last accepted counter + 1
 *  plus one for every frame since (frames with no PLS, frames reported
 *  skipped). The rule, precisely:
 *
 *   - Not locked (nothing accepted since construction or reset()): accept the
 *     PLS and lock on its counter.
 *   - Locked, counter == expected: accept.
 *   - Locked, counter != expected: reject. The tracked counter is not
 *     overwritten (it advances by the frame, as for any failed PLS), and the
 *     counter + 1 of the rejected PLS is remembered as "pending".
 *   - Locked, counter == pending: accept and re-synchronize on it. A pending
 *     value lives for kPendingFrames frames. So a genuine counter jump (a
 *     transmitter restart, frames lost beyond the reported skips) costs the
 *     first frame with the new counter and is followed from the second one
 *     on, even when the second frame's PLS is a few frames late; a single
 *     false PLS never moves the tracked counter, and two false PLS words that
 *     agree in sequence are about 1e-4 x 1e-4 / 64 likely per frame pair.
 *
 *  onNoPls() must be called for every frame that passes without an accepted
 *  PLS (including a rejected one), skip(n) for frames that never reached the
 *  decoder. */
class LinkCounterTracker {
public:
    static constexpr unsigned kPendingFrames = 8;

    /** Offer the counter of a PLS that passed its other checks. True = accept
     *  (the tracker then expects counter + 1). False = reject; the frame is
     *  counted as passed without a PLS, so the caller must not call onNoPls
     *  for it. */
    bool onPls(uint8_t counter);

    /** One frame passed with no PLS accepted (not decoded, or failed). */
    void onNoPls();

    /** `n` frames never reached the decoder. */
    void skip(unsigned n);

    void    reset();
    bool    locked() const { return locked_; }
    uint8_t expected() const { return expected_; }      ///< valid when locked
    bool    pending() const { return pend_; }
    uint8_t pendingCounter() const { return pend_next_; } ///< valid when pending

private:
    void advance();
    bool    locked_    = false;
    uint8_t expected_  = 0;
    bool    pend_      = false;
    uint8_t pend_next_ = 0;
    unsigned pend_age_ = 0;
};

// =========================================================================
// Frame encoder and decoder
// =========================================================================

class LinkFrameEncoder {
public:
    explicit LinkFrameEncoder(const LinkFrameConfig& cfg);
    ~LinkFrameEncoder();
    LinkFrameEncoder(const LinkFrameEncoder&) = delete;
    LinkFrameEncoder& operator=(const LinkFrameEncoder&) = delete;

    /** Build one frame of exactly `cells` unit-average-power cells, taking
     *  packets from `src`. False (nothing written) when the geometry is not
     *  ok. `counter` is the 6-bit frame counter (higher bits ignored). The
     *  5-bit container sequence number advances once per codeword, across
     *  frames. */
    bool encodeFrame(uint8_t mode_index, uint8_t counter, LinkPacketizer& src,
                     ComplexBuf& cells_out);

    uint8_t sequence() const;     ///< sequence number of the next codeword
    void    reset();              ///< sequence back to 0
    const LinkFrameConfig& config() const { return cfg_; }

private:
    struct Impl;
    LinkFrameConfig       cfg_;
    std::unique_ptr<Impl> impl_;
};

struct LinkFrameResult {
    bool     pls_ok        = false;   ///< a PLS passed every check and the counter rule
    LinkPls  pls;                     ///< valid when pls_ok, or when pls_rejected
    bool     pls_rejected  = false;   ///< a PLS passed its checks but its counter was not the
                                      ///< expected one and was not confirmed (LinkCounterTracker)
    bool     used_fallback = false;   ///< decoded with the fallback mode, not a PLS
    bool     counter_unknown = false; ///< fallback used before any counter was ever accepted:
                                      ///< the counter (hence the scrambler) is a guess of 0
    bool     counter_as_expected = true;  ///< false when a PLS was accepted only by re-synchronizing
    bool     bad_input     = false;   ///< the cell count did not match the frame; nothing decoded
    bool     decoded       = false;   ///< a mode was available and its geometry fits
    uint8_t  mode_used     = 0;
    uint8_t  counter_used  = 0;
    size_t   codewords     = 0;
    size_t   codewords_ok  = 0;
    std::vector<uint8_t>  cw_ok;          ///< per codeword, 1 = accepted
    std::vector<uint16_t> cw_iterations;  ///< BP iterations used, per codeword
};

class LinkFrameDecoder {
public:
    explicit LinkFrameDecoder(const LinkFrameConfig& cfg);
    ~LinkFrameDecoder();
    LinkFrameDecoder(const LinkFrameDecoder&) = delete;
    LinkFrameDecoder& operator=(const LinkFrameDecoder&) = delete;

    /** Decode one frame. `cells` and `cell_noise_var` each hold `count`
     *  entries (equalized cell, noise variance after equalization), and
     *  `count` must equal data_cells_per_symbol x symbols_per_frame: otherwise
     *  nothing is read, `bad_input` is set and `sink.onLost()` is called once.
     *  Every accepted codeword goes to `sink.onContainer`, every other one to
     *  `sink.onLost`. With no PLS (or a rejected one, see LinkCounterTracker)
     *  and no `fallback_mode` nothing can be decoded and `sink.onLost(k)` is
     *  called once, k being the codeword count of the last frame decoded (1
     *  when none has been). With a fallback mode that mode is used with the counter
     *  taken as the tracked one (`counter_unknown` is set when none was ever
     *  accepted). A codeword is accepted when the Reed-Solomon code (if the
     *  mode has one) decodes and the container CRC-32 passes; the BP converged
     *  flag plays no part. A cell whose noise variance is not finite or not
     *  above 0, or whose value is not finite, is an erasure. */
    LinkFrameResult decodeFrame(const ComplexSample* cells,
                                const float* cell_noise_var, size_t count,
                                const uint8_t* fallback_mode,
                                LinkDepacketizer& sink);

    /** `n` frames never reached decodeFrame (sync lost, frame skipped).
     *  Advances the expected frame counter by `n`, so fallback decoding and
     *  the counter rule stay aligned, and reports the loss to `sink`:
     *  onLost(n x codewords per frame of the last mode decoded), or onLost(n)
     *  when no frame has been decoded yet. The caller calls this instead of
     *  calling sink.onLost(n) itself. */
    void onFramesSkipped(unsigned n, LinkDepacketizer& sink);

    /** Forget the tracked counter (next fallback counter is 0). */
    void reset();

    /** Piecewise-linear soft demap (default, as the engine) or the exact one. */
    void setUsePWL(bool on) { use_pwl_ = on; }

    const LinkFrameConfig& config() const { return cfg_; }

private:
    struct Impl;
    LinkFrameConfig       cfg_;
    std::unique_ptr<Impl> impl_;
    bool use_pwl_ = true;
};

} // namespace gw
