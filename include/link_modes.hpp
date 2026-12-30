/**
 * @file link_modes.hpp
 * @brief Mode table, packet format, and preamble rules of the air interface.
 *
 * The mode table says what a mode index means (constellation, code, repetition,
 * outer code). The packet format turns packets into the bytes of a codeword
 * container and back. The preamble rules size a preamble for a plan and a
 * mode. The seeded building blocks (permutations, scrambler, filler cells) are
 * those the codeword and frame layers (air_codeword.hpp, air_frame.hpp) use.
 *
 * Constants and seeds (every one is implemented as written here):
 *
 *   kLinkModeTableId        5       mode-table identity, in the plan's identity
 *   bit permutation seed    mix32(interleaver_seed, n, 0xB175)
 *   scrambler               PRBS x^15 + x^14 + 1, seed linkScramblerSeed()
 *   filler                  QPSK cells from the same PRBS, index 0x7F
 *
 * Packets and containers:
 *
 *   container   [hdr 2][data C-6][CRC-32 4]; hdr = pointer (11 bits, MSB
 *               first) then sequence (5 bits). pointer counts from the first
 *               byte after the header to the first packet header that starts
 *               in this container; 0x7FF = none. CRC-32 (types.hpp crc32) is
 *               big-endian over header and data, computed before scrambling.
 *   packet      [hdr 2][data len][CRC-16 2]; hdr = stream (3 bits), length
 *               1..2047 (11 bits, the data bytes only), two flag bits: in a
 *               uniform mode the packet's role (packet_role.hpp; 3 is refused),
 *               in a layered mode the number sequence of a stereo pair. CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no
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
 *
 * Layered modes (52 to 63): two ordinary QPSK codeword streams on the same
 * cells, a strong one (base mode `hp_mode`) and a weak one (`lp_mode`), joined
 * into 16 points (layer_cells.hpp) at the ratio alpha = `hierarchy`. A layered
 * entry's `mod` is the joined constellation, and its `rate`, `block`,
 * `construction`, and `rs_outer` are the strong layer's. It has no codeword of
 * its own (airModeInfo() does not define it): each layer is coded as its base
 * mode (air_stream.hpp, AirLayeredEncoder).
 */
#pragma once

#include "types.hpp"
#include "ldpc.hpp"
#include "layer_pairing.hpp"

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

/** Identity of the standard mode table; part of the plan's identity bytes
 *  (air_pilots.hpp), which seed the pilots. Both ends of a link must run the
 *  same table. The reserved range below is room for growth between releases, not a way to
 *  mix versions on one link: adding or changing any entry changes this id. */
inline constexpr uint8_t kLinkModeTableId = 5;

/** Table capacity (a mode index has 6 bits).
 *    0 .. 43   standard run (Protograph Short, Reed-Solomon outer code)
 *   44 .. 47   unassigned: not defined, refused as undefined; kept free so
 *              the standard run can grow
 *   48 .. 51   LowRate codes without an outer code: BPSK and QPSK at 1/4
 *              (48, 49) and at 1/3 (50, 51)
 *   52 .. 63   layered: two QPSK base modes on the same cells */
inline constexpr size_t  kLinkModeCapacity      = 64;
inline constexpr size_t  kLinkModeStandardCount = 44;
inline constexpr uint8_t kLinkModeLowRateFrom   = 48;
inline constexpr size_t  kLinkModeLowRateCount  = 4;
inline constexpr uint8_t kLinkModeLayeredFrom   = 52;
inline constexpr size_t  kLinkModeLayeredCount  = 12;
/** Modes with one codeword stream. */
inline constexpr size_t  kLinkModeUniformCount  = kLinkModeStandardCount + kLinkModeLowRateCount;
inline constexpr size_t  kLinkModeDefinedCount  = kLinkModeUniformCount + kLinkModeLayeredCount;

struct LinkMode {
    Modulation       mod          = Modulation::QPSK;
    FECRate          rate         = FECRate::Rate_1_2;
    LDPCBlockSize    block        = LDPCBlockSize::Short;
    LDPCConstruction construction = LDPCConstruction::Protograph;
    uint8_t          repeat       = 1;     ///< copies of each codeword's cells; the RX adds their LLRs
    bool             rs_outer     = true;  ///< 16 parity bytes per RS codeword (RSOuterPlan)
    uint8_t          hierarchy    = 0;     ///< 0 = uniform; 1 or 2 = layered, the ratio alpha
    uint8_t          bit_perm     = 0;     ///< codeword bit order: 0 = seeded permutation, 1 = BitInterleaver default order
    uint8_t          hp_mode      = 0;     ///< layered: base mode of the strong layer
    uint8_t          lp_mode      = 0;     ///< layered: base mode of the weak layer
};

/** Mode `index` of the standard table, or nullptr when it is not defined.
 *  Layout: 0 BPSK 1/2 x4, 1 BPSK 1/2 x2, 2 QPSK 1/2 x4, 3 QPSK 1/2 x2; then
 *  BPSK 1/2 .. 3/4 (4..7), QPSK 1/2 .. 3/4 (8..11), 16-QAM 1/2 .. 5/6
 *  (12..17), 64-QAM 1/2 .. 9/10 (18..25), 256-QAM, 1024-QAM and 4096-QAM
 *  2/3 .. 9/10 (26..31, 32..37, 38..43). Rates in each run: 1/2, 3/5, 2/3,
 *  3/4, 4/5, 5/6, 8/9, 9/10 as far as the run goes. Then 48 BPSK LowRate 1/4,
 *  49 QPSK LowRate 1/4, 50 BPSK LowRate 1/3, 51 QPSK LowRate 1/3 (no outer
 *  code, repeat 1). 52 to 63 are the layered modes; an even index has
 *  alpha = 2, an odd one alpha = 1. */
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

/** The mode a carrier's settings name: its layered mode when it has one,
 *  otherwise linkModeFor(). -1 when the table has none. */
int linkModeOf(const OFDMParams& ofdm, const FrameParams& frame);

/** The layered mode with these code rates of the strong and the weak layer and
 *  this ratio alpha (1 or 2), or -1 when the table has none. */
int linkModeForLayers(FECRate strong, FECRate weak, int alpha);

/** The mode layer 0 (strong) or 1 (weak) of `mode` is coded as. A uniform mode
 *  is its own; an undefined one comes back as it is. */
uint8_t linkModeOfLayer(uint8_t mode, int layer);

// =========================================================================
// Preamble rules
// =========================================================================

/** Preamble energy on the data carriers over N0, summed over the long symbols,
 *  that the receiver's acquisition statistic needs to find 600 of 600
 *  preambles (measured with the preamble detector of the time, at a false-alarm
 *  rate of 1e-9 a position: every cell at 82 or more found 600 of 600, cells at
 *  63 to 70 missed 0.3 to 2 %). */
inline constexpr float kLinkPreambleEnergyTarget = 80.f;

/** Es/N0 (dB) at which mode `mode_index` loses 1 % of its codewords: the
 *  through-receiver measurement where there is one (BPSK 1/2 x4, LowRate
 *  BPSK 1/4, QPSK 1/2, 64-QAM 2/3), the codec point of linkModeRefHeaderCopies's
 *  table for modes 1 to 7, 49, 50, and 51, and for every other defined mode the
 *  modulation and code threshold less 10 log10(repeat). For a layered mode this
 *  is the strong layer's loss point: what a listener needs to have the program
 *  (modes 56 to 63 measured through the receiver).
 *  NaN for a mode that is not defined. */
float linkModeLossPointDb(uint8_t mode_index);

/** The weak layer's 1 % loss point of a layered mode: what a plan that lets
 *  the mode through has to provide. NaN for every other index. */
float linkModeLpLossPointDb(uint8_t mode_index);

/** "QPSK 1/2", or "Mid 1/2 + Side 1/3, ratio 2"; "mode N" when not defined. */
std::string linkModeName(uint8_t mode_index);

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

/** Copies of the reference header that the frame-length rule of air_frame.hpp
 *  counts for `mode_index`: more for a more robust mode. The values are part of
 *  the plan's identity bytes. 0 for a mode that is not defined. */
uint8_t linkModeRefHeaderCopies(uint8_t mode_index);

/** Test hook, not for production: make encoders and decoders created after
 *  this call use `bit_perm` (0 or 1, see LinkMode::bit_perm) for mode
 *  `mode_index` instead of the table entry's value; -1 removes the override.
 *  The shipped table is not changed. */
void linkTestOverrideBitPerm(uint8_t mode_index, int bit_perm);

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
void linkFillerCells(uint8_t counter, size_t first, size_t count, ComplexBuf& out,
                     uint16_t index = 0x7F);

/** The receiver's cell conditioning: a cell whose value is not finite, or whose
 *  noise variance is not finite or not above 0, becomes 0 with the largest
 *  variance (an erasure); every variance is clamped to [1e-6, 1e6]. */
void linkSanitizeCell(ComplexSample& y, float& nv);

/** XOR `len` bytes with the PRBS x^15 + x^14 + 1 from `linkScramblerSeed`.
 *  Self-inverse. */
void linkScramble(uint8_t* data, size_t len, uint8_t counter, uint16_t index);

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
    /** The superframe of the container that holds the packet's header, as
     *  given to LinkDepacketizer::onContainer (0 where there are none). */
    uint64_t             superframe = 0;
    uint8_t              flags = 0;          ///< the header's two flag bits
    uint8_t              layer = 0;          ///< 0 strong (or uniform), 1 weak
    PacketRole           role = PacketRole::Ordinary;  ///< set by the pair numbering
    bool                 pair_known = false;           ///< set by the pair numbering
    uint32_t             pair = 0;                     ///< set by the pair numbering
    /** The lowest confidence of the containers the packet lay in (1 unless the
     *  layer that carried it is a weak one). */
    float                confidence = 1.f;
    bool                 layered = false;    ///< the header came in a container of a layered mode
    uint64_t             tag = 0;            ///< set by the pair numbering: names the packet, rises with every one
    /** Something was lost between the packet before it out of the same
     *  depacketizer and this one: containers, or a packet whose CRC failed.
     *  Also set on the first packet. A service message that is kept apart does
     *  not take it from the packet that follows. */
    bool                 gap_before = false;
};

/** Told what a LinkDepacketizer reads, in the order of the stream. */
class LinkReadObserver {
public:
    virtual ~LinkReadObserver() = default;
    virtual void container() = 0;              ///< a container came; the packets it completes follow
    virtual void lost(unsigned count) = 0;     ///< containers that did not decode
    virtual void gap() = 0;                    ///< packets may be missing between the last one and the next
    virtual void packet(LinkPacket& p) = 0;    ///< a complete packet, before it is queued; not a service message
};

inline constexpr size_t kLinkMaxPacketBytes = 2047;     ///< data bytes (the 11-bit length field)
inline constexpr size_t kLinkPacketCrcBytes = 2;        ///< CRC-16 after the data, not in the length
inline constexpr unsigned kLinkMaxStreams   = 8;
inline constexpr uint8_t  kLinkServiceStream = 7;       ///< the stream of service messages

/** Bytes (with packet headers) a transmit queue may hold. CarrierTx::push
 *  refuses a packet that would take the queue past this: 1 MiB is 85 s of
 *  backlog at 100 kbit/s and over 2 hours at 1 kbit/s, so a producer that
 *  outruns a stopped or slow transmitter is told, not left to grow memory. */
inline constexpr size_t kLinkMaxQueuedBytes = size_t(1) << 20;

/** Complete packets a LinkDepacketizer holds for pop(). When a consumer stops
 *  popping, the oldest packet is dropped for each new one and counted in
 *  LinkDepacketizerStats::packets_dropped_full. */
inline constexpr size_t kLinkMaxPendingPackets = 4096;

/** What a service message takes from the containers that come next, worked
 *  out without touching the queue: call container() once for each, in order,
 *  with its data size. Made by LinkPacketizer::serviceShare(). */
struct LinkServiceShare {
    size_t   head = 0;               ///< bytes still to go of the packet in progress
    bool     head_is_service = false;
    size_t   waiting = 0;            ///< size of a message not yet started (0: none)
    uint64_t taken = 0;              ///< service bytes in the containers so far
    void container(size_t data_bytes);
};

/** TX side: a queue of packets that fills containers, and one slot for a
 *  service message. Copyable. */
class LinkPacketizer {
public:
    /** Queue one packet. False (nothing queued) for a stream above 7 or a
     *  length of 0 or more than 2047, or flags above 3. */
    bool push(uint8_t stream, const uint8_t* data, size_t len, uint8_t flags = 0);

    /** Queue the Mid or the Side of pair `n` of a stream. Its flags are those of
     *  the container its header goes into: the role in a uniform mode, and
     *  kPairFlagSequence[n mod 64] in a layered one. False (nothing queued) for
     *  what push() refuses. */
    bool pushPair(uint8_t stream, const uint8_t* data, size_t len, PacketRole role, uint64_t n);

    /** Say whether the containers that follow are of a layered mode. In those of
     *  a uniform mode the flags 3 of push() go out as 0: a reader refuses 3. */
    void setLayered(bool on) { layered_ = on; }

    /** A Side taken back from the queue. */
    struct TakenSide {
        std::vector<uint8_t> data;
        uint8_t  stream = 0;
        uint64_t n = 0;
        size_t   mid_end = 0;   ///< bytes left in the queue up to the end of its Mid (0: it has none)
    };
    /** Take out every Side of pushPair() that has not started, in order. */
    std::vector<TakenSide> takeSides();
    size_t waitingSides() const { return sides_; }

    /** Put a message of kLinkServiceStream in the service slot. It leaves at
     *  the next packet boundary, ahead of every queued packet. A newer message
     *  replaces one that has not started; one already started is finished, and
     *  the newer one follows it. False (nothing changed) for a length that
     *  push() refuses. */
    bool pushService(const uint8_t* data, size_t len);
    /** Drop the message in the slot, if it has not started. */
    void clearService() { bytes_ -= svc_.size(); svc_.clear(); }
    /** A message is in the slot: none of it has left yet. */
    bool serviceWaiting() const { return !svc_.empty(); }
    /** Bytes (with header and CRC) of the service messages still to be sent:
     *  the waiting one and the rest of one already started. */
    size_t serviceBytes() const;
    LinkServiceShare serviceShare() const;

    /** Fill `data_bytes` of container data. Continues the packet left over
     *  from the last call, then starts new ones; pads with zero bytes when the
     *  queue runs dry. Sets `pointer` to the offset of the first packet header
     *  that starts here (kLinkNoPointer when none). Returns the bytes taken
     *  from the queue (header and packet bytes, no padding). */
    size_t fillContainer(uint8_t* data, size_t data_bytes, uint16_t& pointer);

    /** These three count the service message too. */
    bool   empty() const { return q_.empty() && svc_.empty(); }
    size_t queuedPackets() const { return q_.size() + (svc_.empty() ? 0 : 1); }
    /** Bytes (with headers) still to be sent. */
    size_t queuedBytes() const { return bytes_ - off_; }
    void   clear();

private:
    struct Queued {
        std::vector<uint8_t> bytes;       ///< header, payload, and CRC
        PacketRole role = PacketRole::Ordinary;
        uint64_t   n = 0;                 ///< pair number of a Mid or a Side
    };
    void mark(Queued& p) const;
    std::deque<Queued> q_;
    std::vector<uint8_t> svc_;            ///< the service slot, header + payload
    size_t bytes_ = 0;                    ///< total size of everything in q_ and svc_
    size_t off_ = 0;                      ///< bytes of q_.front() already sent
    bool   front_is_service_ = false;     ///< q_.front() came from the slot
    bool   layered_ = false;
    size_t sides_ = 0;                    ///< Sides in q_ that have not started
};

struct LinkDepacketizerStats {
    uint64_t containers      = 0;  ///< containers fed
    uint64_t containers_lost = 0;  ///< reported lost (onLost count)
    uint64_t packets         = 0;
    uint64_t service_packets = 0;  ///< complete service messages kept apart (see keepServiceApart)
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
     *  (container_bytes - 6 bytes). `superframe` says where the container lies
     *  and goes on the packets whose header it holds. */
    void onContainer(const uint8_t* data, size_t data_bytes,
                     uint16_t pointer, uint8_t seq, uint64_t superframe = 0,
                     float confidence = 1.f);

    /** Say whether the containers that follow are of a layered mode, where all
     *  four flag values are valid. Off (default): 3 is refused. The setting
     *  survives reset(). */
    void setLayered(bool on) { layered_ = on; }
    /** The layer written into the packets (0 by default). Survives reset(). */
    void setLayer(uint8_t layer) { layer_ = layer; }

    /** `count` containers (at least one) did not decode. The partial packet is
     *  dropped and the next container's pointer re-establishes sync. The 5-bit
     *  sequence number alone cannot reveal a loss of 32 containers or a
     *  multiple of it, so every loss must be reported. */
    void onLost(unsigned count = 1);

    /** The stream broke at a point where the containers lost cannot be told
     *  (a receiver lock loss): the partial packet is dropped and the next
     *  container's pointer re-establishes sync. Unlike onLost it counts no
     *  container as lost; whoever knows how many were lost reports that with
     *  onLost. */
    void onStreamBreak();

    /** Next complete packet, oldest first. False when none is waiting. */
    bool pop(LinkPacket& out);
    size_t available() const { return out_.size(); }
    /** The packet pop() gives next, or null. */
    const LinkPacket* front() const { return out_.empty() ? nullptr : &out_.front(); }

    /** `observer` (null: none) is told of every container and packet from now
     *  on. It must outlive this object or be taken away. Survives reset(). */
    void setObserver(LinkReadObserver* observer) { observer_ = observer; }
    /** A later word on a waiting packet, found by its tag: its role and number.
     *  False when it does not wait here. */
    bool amend(const PairPacket& packet);

    /** Off (default): packets of kLinkServiceStream come out of pop() like any
     *  other. On: they are kept apart and come out of popService() only. The
     *  setting survives reset(). */
    void keepServiceApart(bool on) { service_apart_ = on; }
    /** Next complete service message, oldest first. False when none waits. */
    bool popService(LinkPacket& out);

    const LinkDepacketizerStats& stats() const { return stats_; }
    void reset();

private:
    void dropPartial();
    void parseFrom(const uint8_t* data, size_t data_bytes, size_t pos);

    std::deque<LinkPacket> out_;
    std::deque<LinkPacket> service_out_;
    bool     service_apart_ = false;
    uint64_t superframe_ = 0;   ///< of the container being read
    float    confidence_ = 1.f; ///< of the container being read
    bool     layered_ = false;
    uint8_t  layer_ = 0;
    LinkReadObserver*      observer_ = nullptr;
    LinkDepacketizerStats  stats_;
    bool    resync_   = true;
    bool    gap_      = true;    ///< the next packet has a gap before it
    bool    have_seq_ = false;
    uint8_t expect_seq_ = 0;
    bool    partial_  = false;
    LinkPacket partial_pkt_;
    size_t  partial_need_ = 0;
    size_t  partial_len_  = 0;   ///< data length (header field) of the packet being assembled
    void finishPacket();
};

} // namespace gw
