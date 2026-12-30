/**
 * @file carrier_link.hpp
 * @brief One carrier of air interface v2: packets to complex baseband and back.
 *
 * A carrier is one independent modem: its own OFDM numerology and run list,
 * its own frames and its own packet streams. CarrierTx turns queued packets
 * into complex-baseband samples at the carrier's OFDM rate; CarrierRx takes
 * such samples, finds the preamble, cuts frames by counting symbols and
 * returns packets. Neither knows about audio devices, mixers, resampling to a
 * device rate, Opus or Qt: the engine and the command-line tools put those
 * around it, and so send and receive exactly the same thing.
 *
 * On-air layout of one carrier: the frame length is fixed by the plan
 * (air_frame.hpp), codewords run across frames, the pilots carry the mode and
 * the frame counter (air_pilots.hpp), and a preamble padded to whole symbols
 * precedes every frame whose counter f has f mod P_pre = 0:
 *
 *   [pad | short block | K long symbols] frame frame ... (P_pre frames) ...
 *
 *   preamble  short_reps x N/4 samples of the short training block, padded
 *             backward to whole symbols, then K identical long Zadoff-Chu
 *             symbols, K = air.preamble_long_syms, 2 to 16.
 *
 * makeCarrierLinkConfig builds a configuration.
 *
 * Threading: none inside. Each object is used from one thread at a time.
 */
#pragma once

#include "types.hpp"
#include "ofdm.hpp"
#include "link_modes.hpp"
#include "air_clock.hpp"
#include "air_codeword.hpp"
#include "air_frame.hpp"
#include "air_pilots.hpp"
#include "air_acquire.hpp"
#include "air_stream.hpp"
#include "pair_tracker.hpp"
#include "packet_role.hpp"
#include "service_descriptor.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace gw {

// =========================================================================
// Configuration
// =========================================================================

/** Repetitions of the N/4 short training period in every preamble. */
inline constexpr size_t kCarrierShortReps = 10;

/** What a broadcast sends when nothing else is asked for. Between two beacons the
 *  preambles of the full cadence take 3 to 15 % of the air time, the beacon 0.2
 *  to 1.5 %, and no receiver needs either to find the station. The beacon still
 *  finds it faster where the pilots are few, and marks frame 0. */
inline constexpr AirPreambles kCarrierPreamblesDefault = AirPreambles::Beacon;

/** The modes a carrier declares it may send. */
struct CarrierModes {
    std::vector<uint8_t> declared;       ///< link mode table indices; order and duplicates do not matter
    /** Long symbols in the preamble, 2 to 16. 0 = by rule: the largest
     *  linkPreambleLongSymsFor over the declared modes. */
    uint8_t preamble_long_syms = 0;
    /** Seed of the interleavers; part of the pilot plan's identity. */
    uint32_t interleaver_seed = kAirDefaultInterleaverSeed;
    /** The preambles the transmitter sends. A receiver finds out for itself. */
    AirPreambles preambles = kCarrierPreamblesDefault;
};

/** The part of a configuration that belongs to the stream air interface.
 *  makeCarrierLinkConfig sets every field from the numerology and the modes.
 *  validateCarrierLinkConfig derives the plan, the frame, the preamble
 *  interval, and the pilot plan again and compares them. K has no such check,
 *  since the declared modes are not kept here: it must lie in 2 to 16, let a
 *  receiver acquire, and, unless forced, suffice for `tx_mode`. */
struct CarrierAir {
    uint32_t interleaver_seed = kAirDefaultInterleaverSeed;
    uint8_t  preamble_long_syms = 2; ///< K, from the declared modes
    bool     preamble_forced = false;///< K was given in CarrierModes; carrierModeProblem then does not compare it with a mode's need
    AirPlan  plan;                   ///< airPlanFromOfdm(ofdm)
    AirFrame frame;                  ///< airFrame(plan): S, cells, samples
    uint32_t preamble_every_frames = 0;  ///< airPreamble(plan, K).P_pre: a preamble stands only before a frame with f mod P_pre = 0
    /** Which of those frames the transmitter puts one before. The receiver does
     *  not read it: it goes by what it finds at each of them. */
    AirPreambles preambles = kCarrierPreamblesDefault;
    /** makeAirPilotPlan(ofdm, ..., interleaver_seed), built once and shared by
     *  the transmitter, the receiver, and every copy of the configuration. */
    std::shared_ptr<const AirPilotPlan> pilots;
};

struct CarrierLinkConfig {
    /** Numerology and allocation. sample_rate is the carrier's OFDM rate.
     *  `modulation` is not used: the frame's mode sets the constellation. */
    OFDMParams ofdm;

    /** The stream air interface. */
    CarrierAir air;

    /** Mode the transmitter starts in (index into the link mode table). */
    uint8_t tx_mode = 8;   // QPSK 1/2

    // ---- receiver options (the engine's current defaults) ----
    bool  use_mmse      = true;   ///< Wiener estimator, built from each preamble's delay profile
    bool  phase_tracker = true;
    bool  fine_timing   = true;
    bool  afc           = false;  ///< sample-rate tracking through the SFO resampler

    /** While no lock is held, also search for the signal by its cyclic prefix
     *  and its pilots, beside the search for preambles, and lock on what that
     *  finds. Beside a lock on which nothing decodes the same search finds
     *  where the signal has gone: CarrierRx::process(). It covers the offsets a
     *  lock may start at and one subcarrier more, at most 40 subcarriers either
     *  side: beyond that only a preamble finds a signal. The buffer holds 513
     *  more symbols with it and the 22 frames one attempt may read. False:
     *  preambles alone. */
    bool  search_without_preamble = true;

    /** Carrier-offset range the receiver acquires, in Hz either side of the
     *  nominal position. 0 (default) = off: acquisition is exactly what it is
     *  without the field, and the receiver only follows offsets under half a
     *  subcarrier. Nonzero: before the ordinary acquisition CarrierRx measures
     *  the offset on the short training block (a fraction of 4 subcarriers
     *  from the N/4 delay-and-correlate, then the multiple of 4 from the
     *  tone-to-tone products against the known comb signs), turns its input
     *  back by that amount, and lets the ordinary acquisition run on a signal
     *  whose offset is under half a subcarrier. The estimate is kept while
     *  locked and measured again after a lock is lost. validateCarrierLinkConfig
     *  refuses a nonzero range on an allocation with fewer than 16 short-block
     *  comb tones and a range the estimate cannot tell apart. Only a preamble
     *  whose short block the delay-and-correlate trigger finds is searched
     *  for the offset; the matched-filter stage that finds weaker preambles
     *  reads the signal as received. */
    double cfo_acquisition_range_hz = 0.0;

    /** Follow the carrier's drift rate between periodic preambles. At each
     *  preamble the receiver retunes its own correction by the residual it
     *  measures there; a drifting carrier then moves away from that correction
     *  again until the next preamble, and the offset inside the FFT window
     *  leaks power between subcarriers (inter-carrier interference of about
     *  (pi e)^2 / 3 of the signal for e subcarriers of offset), which the high
     *  orders do not survive. With this on, the receiver also estimates the
     *  drift rate in Hz per second from successive preamble residuals and
     *  turns each symbol of a frame back by the quadratic phase that rate
     *  builds since the last preamble. The estimate is variance weighted,
     *  bounded, and ignored while it is within three of its own standard
     *  deviations of zero, so a carrier that does not drift is received
     *  exactly as with this off. Off only for measuring what it buys.
     *
     *  Limits, which the preamble interval of the plan sets: on the SSB plan of
     *  77 carriers the receiver tunes in under a drift of up to 4 Hz/s (not at
     *  4.5); FFT 64 loses nothing up to 25 Hz/s and 1 to 8 percent at 40. A
     *  drift that reverses must not turn by more than half a subcarrier spacing
     *  between two preambles. */
    bool follow_drift_rate = true;

    /** Preamble SNR in dB (as the receiver's SNR reading takes it) below which
     *  a frame is equalized from one channel estimate pooled over the preamble
     *  and all the frame's pilots instead of symbol by symbol. At a low SNR
     *  the per-symbol estimate is the largest loss in the receiver (the
     *  mode 48 point, FFT 64 CP 8 at 12 kHz: 87.8 % of codewords at -4.37 dB,
     *  99.8 % pooled). Once pooling is on it stays on until the SNR is 1 dB
     *  above this value, and a frame the pooled model does not explain (a
     *  channel that moves within the frame) keeps its per-symbol estimate.
     *  kPooledEstimateOffDb (-1000) or lower turns pooling off. */
    float pooled_estimate_threshold_db = kPooledEstimateDefaultThresholdDb;
};

/** The configuration of a carrier.
 *
 *  K is modes.preamble_long_syms, or with 0 the largest
 *  linkPreambleLongSymsFor(mode, ofdm) over the declared modes. The plan, the
 *  frame, the preamble interval, and the pilot plan are those of
 *  airPlanFromOfdm, airFrame, airPreamble, and makeAirPilotPlan; the frame
 *  length does not depend on the modes. tx_mode is the declared mode with the
 *  lowest loss point (linkModeLossPointDb; the lowest index among equals).
 *  `ofdm` is copied unchanged.
 *
 *  Throws std::invalid_argument, with a sentence for the user, for an empty
 *  declared set, an undefined mode, K outside 2 to 16, a carrier too narrow
 *  for an acquirable preamble, a refused frame, preamble interval, or pilot
 *  plan, a tx_mode that carrierModeProblem refuses, and anything else that
 *  validateCarrierLinkConfig refuses. A declared mode other than tx_mode that
 *  cannot be sent is not an error here: ask carrierModeProblem. */
CarrierLinkConfig makeCarrierLinkConfig(const OFDMParams& ofdm, const CarrierModes& modes);

/** Empty when the link layer can be built on numerology `o`; otherwise the
 *  sentence the link builder gives for it: a cyclic prefix longer than half
 *  the FFT, too few data carriers for a preamble the receiver can acquire even
 *  with 16 long symbols, or a frame or pilots that cannot carry it (fewer than
 *  8 pilots, more than 81 symbols a frame). Anything else the link build can refuse is left
 *  to the engine. None of these refusals depends on the carrier's modes. */
std::string carrierLinkProblem(const OFDMParams& o);

/** carrierLinkProblem() for a caller that has `o`'s counts of data carriers and
 *  pilots already (a band plan): no allocation is computed, so it costs little
 *  where the plan is accepted. */
std::string carrierLinkProblemOfCounts(const OFDMParams& o, size_t n_data, size_t n_pilots);

/** Empty when `mode` can be sent on this configuration; otherwise one sentence
 *  saying why not (undefined, its outer code does not fit, its interleaver is
 *  refused on this plan, it needs more long symbols in the preamble than the
 *  declared modes gave the carrier). */
std::string carrierModeProblem(const CarrierLinkConfig& cfg, uint8_t mode);

/** Stream air interface: most bytes of samples one attempt to tune in may hold.
 *  An attempt's longest run, kAirAcquireEndFrames frames and the preambles
 *  among them, is under 4 MB on every preset. An attempt that needs more
 *  fails, and a configuration whose kAirAcquireMinFrames frames need more is
 *  refused: no receiver could tune in to it. */
inline constexpr size_t kAirHoldMaxBytes = 64u * 1024u * 1024u;

/** Empty when the configuration can run; otherwise one sentence a user can
 *  act on (allocation invalid, data-cell count mismatch, a preamble that
 *  cannot be acquired, an undefined mode). It also refuses a plan no receiver
 *  could tune in to (kAirHoldMaxBytes), compares the derived fields of `air`
 *  and the pilot plan's identity with their rules, and refuses a tx_mode that
 *  carrierModeProblem refuses. */
std::string validateCarrierLinkConfig(const CarrierLinkConfig& cfg);

/** Samples of one preamble for this configuration: the short block padded to
 *  M_sh = 3 whole symbols and air.preamble_long_syms symbols of
 *  symbolLength() each, (M_sh + K) Ls. */
size_t carrierPreambleSamples(const CarrierLinkConfig& cfg);

/** Whether the transmitter of `cfg` puts a preamble before the frame with counter
 *  `f` (the one every transmission starts with is not counted here), and how many
 *  before the `frames` frames from frame `first` on, counted from the epoch. */
inline bool carrierPreambleBefore(const CarrierLinkConfig& cfg, uint64_t f) {
    return airPreambleBefore(cfg.air.preambles, cfg.air.preamble_every_frames, f);
}
inline uint64_t carrierPreamblesIn(const CarrierLinkConfig& cfg, uint64_t first, uint64_t frames) {
    return airPreamblesIn(cfg.air.preambles, cfg.air.preamble_every_frames, first, frames);
}
/** Samples of preamble a frame of the broadcast carries on average. */
inline double carrierPreambleSamplesPerFrame(const CarrierLinkConfig& cfg) {
    return static_cast<double>(carrierPreambleSamples(cfg)) *
           static_cast<double>(carrierPreamblesIn(cfg, 0, kAirSuperframeFrames)) / kAirSuperframeFrames;
}

/** Samples from the preamble's first sample to the first long symbol:
 *  M_sh Ls. */
size_t carrierPreambleShortSamples(const CarrierLinkConfig& cfg);

/** How far either side of the expected position a locked receiver's periodic
 *  preamble check looks for the long block, in samples: two cyclic prefixes.
 *  The demodulator's fine-timing loop moves the window by up to a cyclic
 *  prefix in one step and can take several steps between two preambles, and a
 *  block found inside this reach is used to put the window back where the lock
 *  placed it; a block further off than this reads as a lost stream. */
inline size_t carrierPreambleCheckReach(const OFDMParams& o) { return 2 * static_cast<size_t>(o.cpLength()); }

/** How far either side of the expected position the periodic check computes
 *  the long-block statistic: the reach plus half an FFT. The block's
 *  correlation has side lobes (a quarter of the peak and more, measured at
 *  half an FFT from the block) that a block displaced past the reach puts
 *  inside it; the check accepts a peak only when it is the largest of this
 *  wider range and lies within the reach, so a side lobe of a block that has
 *  moved further reads as a lost stream, not as the preamble. */
inline size_t carrierPreambleCheckSearch(const OFDMParams& o) {
    return carrierPreambleCheckReach(o) + static_cast<size_t>(o.fft_size) / 2;
}

/** Samples of one frame without a preamble. */
size_t carrierFrameSamples(const CarrierLinkConfig& cfg);

/** Net payload rate in bit/s of `mode` on this configuration, preamble cost
 *  included (airNetRate over a superframe with its preambles). The one figure
 *  every readout shows. A layered mode's figure is the sum of its two layers.
 *  0 when carrierModeProblem refuses the mode. */
double carrierNetBitrate(const CarrierLinkConfig& cfg, uint8_t mode);

/** The same for one layer: 0 the strong one, 1 the weak one. A uniform mode's
 *  layer 0 is carrierNetBitrate and its layer 1 is 0. 0 for another layer and
 *  when carrierModeProblem refuses the mode. */
double layerNetBitrate(const CarrierLinkConfig& cfg, uint8_t mode, int layer);

/** The hold K of the pair queue on a plan with layered modes, in Opus frames of
 *  `opus_frame_s` seconds: one interleaving unit (a codeword of a robust mode,
 *  a block of a dense one), rounded up to whole frames of the carrier, then up
 *  to the whole units that can complete in that time (or to the same frames
 *  with their preambles, when that is longer), in whole Opus frames, plus one. A receiver delivers a frame's packets together, so a shorter hold
 *  loses a Side that lands one frame after its Mid. The queue must be given all of a frame's packets, both
 *  layers, before it releases any. The same for all layered modes. A plan that
 *  declares no layered mode holds nothing:
 *  that is for the caller to know. 0 when `opus_frame_s` is not above 0 or no
 *  layered mode's interleaver is accepted on the plan. */
size_t pairHoldPackets(const CarrierLinkConfig& cfg, double opus_frame_s);

/** Net bit rate a layer needs to carry voice: 20 ms packets with their headers. */
inline constexpr double kCarrierLayerVoiceBitsPerS = 7700.0;

enum class CarrierVoiceFit : uint8_t {
    Fits,           ///< both layers of this mode carry voice
    NotInThisMode,  ///< not in this mode, but another layered mode of the table does on this plan
    NotOnThisPlan   ///< no layered mode gives both layers enough on this plan
};

struct CarrierLayeredVoice {
    CarrierVoiceFit fit = CarrierVoiceFit::NotOnThisPlan;
    std::string why;   ///< one sentence for the operator; empty when it fits
};

/** Whether the plan can carry voice in both layers in `mode`. */
CarrierLayeredVoice carrierLayeredVoice(const CarrierLinkConfig& cfg, uint8_t mode);

// =========================================================================
// Transmit
// =========================================================================

/** While CarrierTx announces a mode change, a copy of the link-control message
 *  (air_control.hpp) goes into the service slot before every frame of the
 *  superframe before the change whose counter is a multiple of this. */
inline constexpr uint32_t kCarrierAnnounceEveryFrames = 8;

/** How a carrier sends its service descriptor (service_descriptor.hpp). */
struct CarrierDescriptorPlan {
    size_t   max_bytes    = 0;     ///< data bytes of a message, one name always included
    size_t   air_bytes    = 0;     ///< of the longest message, with packet header and CRC
    uint32_t every_frames = 0;     ///< from one message to the next; 0: none is sent
    double   seconds      = 0.0;   ///< the same as air time
    double   share        = 0.0;   ///< of the strong layer's payload, at the most
};
/** The most of the payload the descriptor takes, the times between two of its
 *  messages, and the longest a message may hold the audio up. */
inline constexpr double kDescriptorMostShare = 0.01;
inline constexpr double kDescriptorEverySeconds = 1.0;
inline constexpr double kDescriptorHoldSeconds = 0.05;
CarrierDescriptorPlan carrierDescriptorPlan(const CarrierLinkConfig& cfg, uint8_t mode,
                                            const ServiceDescriptorWriter& writer);

/** The figures of one layer. A uniform mode counts on layer 0. */
struct CarrierTxLayerStats {
    uint64_t codewords     = 0;
    uint64_t payload_bytes = 0;
    uint64_t padding_bytes = 0;
    uint64_t filler_cells  = 0;
    uint64_t flush_cells   = 0;
};

/** codewords, payload_bytes, padding_bytes, filler_cells, and flush_cells are
 *  the sums over both layers (a cell whose two layers both carry filler counts
 *  twice). */
struct CarrierTxStats {
    uint64_t frames         = 0;
    uint64_t preambles      = 0;
    uint64_t codewords      = 0;
    uint64_t payload_bytes  = 0;  ///< bytes taken from the packet queue, headers and link-control messages included
    uint64_t padding_bytes  = 0;  ///< container bytes sent as padding
    uint64_t filler_cells   = 0;  ///< cells on the air that carry filler
    uint64_t flush_cells    = 0;  ///< input cells given up to interleaver flushes
    uint64_t restarts       = 0;  ///< times the stream was started again at another position
    /** Copies of the announcement sent for the mode change that went on the
     *  air last (0: none has, or it had none). */
    uint64_t change_copies  = 0;
    /** Mode changes that went on the air with no copy sent, counted while
     *  announcing is on. */
    uint64_t changes_unannounced = 0;
    uint64_t descriptors       = 0;    ///< messages of the service descriptor sent
    uint64_t descriptor_bytes  = 0;    ///< what they took of the payload, headers and CRC included
    CarrierTxLayerStats layer[2];      ///< 0 strong (or uniform), 1 weak
    /** Weak-layer packets still queued, wholly or in part, when the weak layer
     *  ended: dropped. */
    uint64_t weak_packets_dropped = 0;
};

/** What CarrierTx::pushPair queued. */
enum class CarrierPairPush : uint8_t {
    Refused,     ///< nothing was queued
    Both,        ///< the Mid and the Side
    SideMarked   ///< the Mid, and in place of the Side the 1-byte marker "not sent"
};

/** `codewords` in the statistics counts containers pulled. */
class CarrierTx {
public:
    /** Throws std::invalid_argument with validateCarrierLinkConfig()'s
     *  sentence when the configuration cannot run. */
    explicit CarrierTx(const CarrierLinkConfig& cfg);
    ~CarrierTx();
    CarrierTx(const CarrierTx&) = delete;
    CarrierTx& operator=(const CarrierTx&) = delete;

    /** Queue one packet for transmission. False (nothing queued) for a
     *  stream above 6 (stream 7 is reserved for the service descriptor), an
     *  empty packet, one longer than kLinkMaxPacketBytes, or when the queue
     *  already holds so much that the packet (with its 4 bytes of header and
     *  CRC) would take it past kLinkMaxQueuedBytes (1 MiB).
     *
     *  Each layer has its own queue and its own limit: `layer` 0 is the strong
     *  layer (and the only one of a uniform mode), 1 the weak layer of a layered
     *  mode. Also false for another layer, for layer 1 while mode() is uniform,
     *  for flags above 3, and for flags 3 while mode() is uniform. The flags stay
     *  as given through a change of the mode, but for 3, which goes out as 0 in a
     *  uniform mode: use pushPair() for pairs. */
    bool push(uint8_t stream, const uint8_t* data, size_t len, uint8_t flags = 0, int layer = 0);

    /** Queue the Mid and the Side packet of Opus frame number `n` of a pair
     *  stream, both or neither. In a layered mode the Mid goes to the strong
     *  layer and the Side to the weak one, both with the flags
     *  kPairFlagSequence[n mod 64]; a Side that would come too late for its Mid
     *  is replaced by the marker kCarrierSideNotSent. A listener plays the Mid
     *  of frame n when that of frame n + pairHoldPackets() comes, which cannot be
     *  pushed before its audio is there: `waiting_s` is the audio of the stream
     *  that waits behind this frame already. Without it only the places of the
     *  two packets in their queues count, which is too strict for a Mid of next
     *  to nothing. In a uniform mode the Side goes first with the
     *  flags of PacketRole::Side, then the Mid with those of PacketRole::Mid.
     *  A change between uniform and layered while pairs wait: their flags follow
     *  the mode their header is sent in. Into a layered mode, Sides that have
     *  not started move to the weak layer; out of one, they are dropped with
     *  the weak queue (CarrierTxStats::weak_packets_dropped). */
    CarrierPairPush pushPair(uint8_t stream, const uint8_t* mid, size_t mid_len,
                             const uint8_t* side, size_t side_len, uint64_t n, double opus_frame_s,
                             double waiting_s = 1e9);

    /** Bytes (with packet headers) of the queued packets of `layer` still to be
     *  sent. The link-control message is not counted. */
    size_t queuedBytes(int layer = 0) const;

    /** Payload bytes the next frame can carry in the current mode: exactly the
     *  room for queued packets in the containers the next emitFrame fills,
     *  less what a waiting link-control message takes, which may be 0. The queue
     *  can shrink by one byte less for each container, where a packet's length
     *  field would be split. 0 for layer 1 when the next frame is uniform. */
    size_t framePayloadBytes(int layer = 0) const;

    /** Frames still to be emitted until every packet byte already pulled from
     *  the queue of `layer` is on the air. 0 for layer 1 when the next frame is
     *  uniform. A caller that drains a layered carrier asks about both. */
    size_t framesUntilSent(int layer = 0) const;

    /** Mode for the frames that follow. False (mode unchanged) when the mode
     *  is one carrierModeProblem refuses.
     *
     *  Before the first frame after a start (construction, reset(), restart(),
     *  or a jump of markDiscontinuity()) the change applies at once, unless a
     *  scheduled change outlived the jump and is still pending, or the start put
     *  an announced mode in force; after that it is scheduled for a superframe
     *  start 1 to 2 superframes later. With announcements on, a scheduled
     *  change that no copy has named yet gives way to the next request, which
     *  may be for the mode still in force: no listener knows of it
     *  (canWithdraw()). Otherwise a scheduled change is not canceled or
     *  replaced: the last request made while one is pending is scheduled when
     *  the pending one has taken effect, and one for the pending mode itself
     *  drops what waited behind it. mode() is the mode of the next frame.
     *  Receivers are told only with setAnnounce(true). */
    bool    setMode(uint8_t mode);
    uint8_t mode() const;
    /** The mode scheduled for pendingSuperframe(), or -1 when none is, until
     *  the first frame of that superframe has been emitted. */
    int      pendingMode() const;
    /** The request waiting behind the pending change, or -1. */
    int      queuedMode() const;
    /** A request for another mode would take the pending change's place. */
    bool     canWithdraw() const;
    uint64_t pendingSuperframe() const;   ///< meaningful while pendingMode() >= 0
    /** Frames to be emitted before the first frame in pendingMode(), and the
     *  time they and their preambles take on the air. 0 when no change is
     *  pending. A request waiting behind the pending one is not included. */
    size_t framesUntilModeChange() const;
    double secondsUntilModeChange() const;

    /** Announce mode changes ahead, so that listeners follow without losing a
     *  packet. Off after construction; reset() keeps the setting. A copy of the
     *  link-control message, naming the new mode and the superframe it starts
     *  in, is put in the service slot every kCarrierAnnounceEveryFrames frames
     *  of the superframe before a scheduled change. A packet in progress can
     *  hold a copy up; one still waiting when the target superframe begins is
     *  dropped. A change that applies at once is not announced.
     *
     *  Once a copy has gone out, the change is not withdrawn: see restart().
     *  The copies travel in the strong layer. */
    void setAnnounce(bool on);
    bool announce() const;

    /** What the station says of itself. Empty (the state after construction):
     *  nothing is sent. A message goes out with the first frame after
     *  construction, reset(), restart(), and markDiscontinuity(), after a
     *  change, and then as carrierDescriptorPlan() has it: about once a second,
     *  less often where that would take more than 1 % of the payload. It travels
     *  in the strong layer, in the service slot, ahead of the packet queue; the
     *  announcement of a mode change goes first. The setting survives reset().
     *  False (nothing changed) for what ServiceDescriptorWriter::set() refuses. */
    bool setDescriptor(const ServiceDescriptor& d);
    const ServiceDescriptor& descriptor() const;
    /** As it is sent in the mode in force. */
    CarrierDescriptorPlan descriptorPlan() const;

    /** Start the stream again at `at`, with `mode` (-1: the one asked for
     *  last, whether in force, scheduled, or waiting). No change stays pending.
     *  The queue keeps its packets, but what was already pulled from it and is
     *  not yet on the air is lost: see framesUntilSent(). A packet only partly
     *  pulled is lost as well, although its remaining bytes are still sent.
     *  False, with nothing changed, unless `at.frame` is below 64 with
     *  at.frame % P_pre == 0, and for a mode carrierModeProblem refuses.
     *
     *  With a change announced (a copy sent) and not yet on the air, the
     *  announced mode cannot be overruled. When `at` is in the superframe
     *  before the target and not behind the stream's position, the stream
     *  starts in the mode still in force and the change keeps its superframe.
     *  Anywhere else the announced mode applies from `at` on. In both cases
     *  the mode asked for, when it is another one, is scheduled after it. */
    bool restart(AirTxPosition at, int mode = -1);

    /** The sample stream was interrupted (key-on, playback underrun, device
     *  reopened): the next frame starts with a preamble and the preamble
     *  cadence restarts from it. The frame counter and the container
     *  sequence keep running.
     *
     *  A preamble goes before the next frame, whatever is sent between them, and
     *  preambles stand only before frames with f % P_pre == 0: the next frame is
     *  the first such one that is not behind the stream's position. If that is
     *  the next frame itself, the stream runs on unchanged. Otherwise the frames before it are skipped and
     *  the stream starts again there, as restart() does it (the container
     *  sequence starts at 0, and what was pulled and not yet sent is lost). A
     *  scheduled change keeps its superframe, or applies at once when the skip
     *  reaches it. A copy of its announcement still waiting is dropped, and
     *  later copies follow the new start. */
    void markDiscontinuity();

    /** The preambles sent from the next frame on. Receivers need not be told. */
    void setPreambles(AirPreambles how);
    AirPreambles preambles() const;

    /** Test seam: false sends the frames from the next one on without any
     *  preamble, the first of a transmission included. Nothing else about the stream changes. */
    void setPreamblesForTest(bool on);

    /** Whether the next emitFrame() will carry a preamble, and how many
     *  samples it will append. */
    bool   nextFrameHasPreamble() const;
    size_t nextFrameSamples() const;

    /** Append one frame (with its preamble when due) to `out`. Packets come
     *  from the queue of each layer; a queue that runs dry is padded. The first
     *  uniform frame after layered ones drops what is left in the weak queue
     *  (stats().weak_packets_dropped). Returns the samples appended. */
    size_t emitFrame(ComplexBuf& out);

    /** Forget queued packets and start over as after construction. A change
     *  that has been announced is forgotten as well: listeners told of it switch
     *  at the superframe they heard. To start a running stream again at another
     *  position use restart(), which keeps to what was announced. */
    void reset();

    const CarrierLinkConfig&    config() const;
    const SubcarrierAllocation& allocation() const;
    const CarrierTxStats&       stats() const;
    uint8_t                     frameCounter() const;  ///< counter of the next frame
    uint64_t                    superframe() const;    ///< superframe of the next frame

    /** Optional peak reduction, as OFDMModulator::setPAPRReducer. */
    void setPAPRReducer(PAPRReducer* reducer);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// =========================================================================
// Receive
// =========================================================================

enum class CarrierRxState : uint8_t {
    Searching,   ///< no preamble found yet
    Acquiring,   ///< a preamble was found, the word and the frame counter are being read, the samples are held
    Locked       ///< counting frames from a preamble (word, counter, and frame position are confirmed)
};

/** Why a lock ended. */
enum class CarrierLockLoss : uint8_t {
    None,
    SignalGone,      ///< failed frames far below the power of accepted ones
    SamplesLost,     ///< a hole in the stream: reported by the caller, or found by the receiver when
                     ///< the periodic preamble stands elsewhere than the frame count says (an unreported
                     ///< slip, a transmit discontinuity or restart off the cadence), or when a frame
                     ///< that decoded nothing has a preamble the cadence does not explain among the
                     ///< frames just cut (counted in CarrierRxStats::lookback_relocks)
    Requested,       ///< dropLock() or reset()
    DriftLimit,      ///< the carrier drifted until the receiver's own correction would pass driftLimitHz()
    StateInvalid,    ///< an estimator held a value that is not a number
    Stalled,         ///< samples consumed with no frame cut
    PreamblesMissed  ///< kAirPreamblesMissedLimit periodic preambles in a row, with no frame that read as the
                     ///< declared word and decoded between them, were heard neither in their
                     ///< place nor elsewhere, with the power not far enough down for SignalGone: a
                     ///< signal lost in the noise, or a hole that left no preamble to find
};

/** With no acquisition range, the most the receiver's own carrier correction
 *  may reach by following drift, in subcarrier spacings. Measured on the SSB
 *  plan (FFT 256 at 8 kHz, 31.25 Hz spacing, QPSK 1/2, 90 frames, 5 Hz/s from
 *  5 Hz, range 0): the correction reached 377.5 Hz (12.1 spacings) and every
 *  codeword decoded; 16 leaves 32 % above that. With a range the limit is the
 *  range plus one spacing. */
constexpr double kCarrierDriftLimitSubcarriers = 16.0;

/** The largest sample component the receiver accepts, in either part of a
 *  complex sample. A sound device delivers at most 1.0. A software-radio
 *  source stored as floating-point numbers at integer scale reaches 32767 for
 *  16-bit data, 8388607 for 24-bit data, and about 2.1e9 for 32-bit data. The
 *  receiver does not depend on the scale of its input (the same burst delivers
 *  the same packets at every scale up to this limit, measured in the carrier
 *  link test), so this limit only removes values that no source produces,
 *  before they can overflow the arithmetic. A sample that is not a finite
 *  number is always removed. A removed sample is replaced by zero and counted
 *  in CarrierRxStats::samples_rejected, and the engine and the command-line
 *  tools tell the user when that count is not zero. */
constexpr float kCarrierRxMaxSample = 1.0e12f;

/** A locked receiver that has consumed this many frame lengths (a frame and
 *  its preamble) of samples without cutting one frame is stalled and drops the
 *  lock. A healthy lock cuts a frame for every frame length it consumes; the
 *  most it consumes between two cuts is a preamble, a frame, and the window
 *  moves of one periodic-preamble check. */
constexpr size_t kCarrierRxStallFrames = 4;

/** One received frame, in order. */
struct CarrierRxFrame {
    bool     had_preamble = false;  ///< a preamble preceded this frame
    float    power        = 0.f;    ///< mean |sample|^2 over the frame
    float    snr_db       = 0.f;    ///< demodulator's estimate at this frame
    float    evm_db       = 0.f;    ///< data cells, as the decoder has them, against their decisions; NaN when not decoded
    size_t   samples      = 0;      ///< samples consumed, preamble included

    // `evm_db` is over every data cell of the frame, set when the frame
    // completed a decoded codeword.
    uint64_t superframe = 0;        ///< Z, counted from the lock
    uint8_t  counter    = 0;        ///< f, 0 to 63
    uint8_t  mode       = 0;        ///< the mode the frame was decoded with
    AirStreamFrameReport stream;    ///< codewords completed, decoded, failed, and lost in this frame
    bool     word_ok    = false;    ///< this frame's own pilots read as the declared word
    float    word_power = 0.f;      ///< soft power of the declared word in this frame, 0 to 1
    bool     from_hold  = false;    ///< received while Acquiring, or before the lock was moved, and decoded afterward
    uint16_t symbols_held = 0;      ///< symbols kept out of the channel estimate

    // Layered modes. `stream` above is the strong layer's report, and it alone
    // says how the lock is doing: modes that differ in the strong layer can have
    // the same weak one, which then decodes under the wrong word too.
    bool     layered = false;       ///< the frame's mode is layered
    AirStreamFrameReport weak;      ///< the weak layer's codewords (all zero in a uniform mode, but for those cut off by its end)
    float    weak_confidence = 0.f; ///< 0 to 1, how far the weak layer is from failing (AirStreamDecoder::confidence)
    /** snr_db less the 1 % loss point of the strong (or only) layer and of the
     *  weak one. The weak one is NaN in a uniform mode. */
    float    margin_db[2] = {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN()};
    bool     stereo_too_weak = false;   ///< AirStereoRule after this frame
};

/** The codewords of one layer while locked. */
struct CarrierRxLayerStats {
    uint64_t codewords = 0;        ///< decoded, failed, and lost
    uint64_t decoded   = 0;
    uint64_t failed    = 0;
    uint64_t lost      = 0;        ///< a cell of theirs never came
    uint64_t again     = 0;        ///< failed or lost in frames a move went back over (CarrierRxStats::frames_again)

    /** Those neither decoded nor counted a second time. */
    uint64_t bad() const { return codewords - decoded - again; }
};

struct CarrierRxStats {
    uint64_t acquisitions   = 0;   ///< locks made (attempts confirmed)
    uint64_t locks_lost     = 0;
    uint64_t signal_gone    = 0;   ///< locks lost as SignalGone
    uint64_t frames         = 0;   ///< frames cut while locked
    uint64_t frames_skipped = 0;   ///< frames that passed while no lock was held (an estimate from the samples consumed)
    uint64_t codewords      = 0;   ///< of the strong (or only) layer
    uint64_t codewords_ok   = 0;
    CarrierRxLayerStats layer[2];  ///< 0 strong or uniform, 1 weak
    uint64_t stereo_too_weak = 0;  ///< times the weak layer became too weak (AirStereoRule)
    uint64_t sides          = 0;   ///< Side packets received
    uint64_t sides_numbered = 0;   ///< those that got their pair number; the others belong to no Mid
    uint64_t samples_in     = 0;   ///< samples passed to process(), every one counted once (reset() sets it to 0)
    uint64_t drift_retunes  = 0;   ///< times a periodic preamble moved the receiver's carrier correction
    uint64_t drift_limit    = 0;   ///< locks lost as DriftLimit (also counted in locks_lost)
    uint64_t offset_refused = 0;   ///< preambles confirmed whose carrier offset was past the accept range (cfo_acquisition_range_hz, else driftLimitHz(), plus half a subcarrier): not locked on
    double   refused_hz_last = 0.0;///< carrier offset of the last refused preamble, Hz (0 before the first)
    uint64_t window_realigned = 0; ///< times a periodic preamble found the block more than half a cyclic prefix from the lock's window and moved the window back
    uint64_t samples_rejected = 0; ///< input samples that were not a finite number or were past kCarrierRxMaxSample, replaced by zero before the receiver saw them
    uint64_t state_resets   = 0;   ///< times an estimator held a value that is not a number (or a timing move larger than a symbol): the estimators were reset and the lock dropped
    uint64_t stall_drops    = 0;   ///< locks dropped because samples were consumed for kCarrierRxStallFrames frames and preambles with no frame cut (also counted in locks_lost)
    uint64_t lookback_relocks = 0; ///< locks dropped (as SamplesLost, also counted in locks_lost) because a frame that decoded nothing had a preamble inside the frames just cut that the periodic cadence does not explain: the search resumed at that preamble, from the samples held

    // Far-end diagnosis. These say what the transmitter heard from is doing
    // when it does not match this end's plan; they are never needed for
    // decoding. 0 / -1 mean "nothing seen".
    int      far_long_syms  = 0;   ///< long symbols another station's preambles have, decided over several of them (far_count.hpp), 2 to 16; 0 = none decided, or withdrawn (the station matches, has gone, or the front end retuned; a lock alone withdraws nothing)
    uint64_t far_long_events = 0;  ///< decisions on a count other than K (the engine reports on a rise)

    // Tune-in.
    uint64_t acq_attempts     = 0; ///< attempts to read the word and the counter after a preamble
    uint64_t acq_failed[11]   = {};///< attempts that failed, indexed by CarrierAcquireFail. One that ends because an attempt without a preamble confirmed first is in none of them. WordDeadline also counts a word whose mode this carrier's plan cannot carry, SamplesLost also an attempt that would hold more than 64 MB or was cut at the buffer's limit
    uint64_t acq_by_payload   = 0; ///< acquisitions confirmed by a container decoded from the held frames; the others by the second reads
    uint64_t trial_frames     = 0; ///< held frames decoded before a confirmation (a lock decodes them again), for either kind of attempt
    uint64_t trial_restarts   = 0; ///< times a replaced counter made that decode begin again
    // The same without a preamble (search_without_preamble); the counts above
    // are of attempts a preamble opened. Of the attempts here each has failed,
    // locked, been dropped, moved or confirmed the lock beside it, or still runs.
    uint64_t air_attempts     = 0; ///< attempts opened by an alignment of the search
    uint64_t air_failed[11]   = {};///< those that failed, as acq_failed; None counts two readings of one signal that confirmed at once and disagree, Timing also a lock the pilots gave nothing for
    uint64_t air_locks        = 0; ///< acquisitions among them
    uint64_t air_by_payload   = 0; ///< those confirmed by a container decoded from the held frames; the others by the second reads
    uint64_t air_dropped      = 0; ///< attempts given up for another reason: a lock or an attempt by a preamble, samples lost, a request
    uint64_t air_moves        = 0; ///< those opened beside a lock on which nothing decoded that moved it (also counted in lock_moves)
    uint64_t air_same         = 0; ///< and those that confirmed what that lock holds
    uint64_t air_returns      = 0; ///< attempts begun where a lost lock would be by now, among air_attempts
    uint64_t air_return_locks = 0; ///< and the acquisitions among those
    uint64_t air_refused_places = 0; ///< alignments passed over because an attempt at the same place had read no word shortly before
    uint64_t preambles_missed = 0; ///< periodic preambles that were not where the counter puts them, with the lock kept
    uint64_t frames_from_hold = 0; ///< frames decoded from samples held while Acquiring
    uint64_t symbols_held     = 0; ///< symbols kept out of the channel estimate
    uint64_t hold_samples_max = 0; ///< most samples after its preamble one attempt has needed

    // The look beside the lock (CarrierRx::process). None of these is an
    // attempt, an acquisition, or a lost lock.
    uint64_t looks          = 0;   ///< looks begun; one given up before it is decided is in none of the next three
    uint64_t looks_same     = 0;   ///< looks that confirmed the lock's own word and counter
    uint64_t looks_failed   = 0;   ///< looks that confirmed nothing
    uint64_t lock_moves     = 0;   ///< looks that confirmed another word or counter, or a place before the frames compared: the lock went back there and on from it
    uint64_t look_samples_max = 0; ///< most samples one look has read
    uint64_t frames_again     = 0; ///< frames a move went back over, counted at the move (`frames` counts them and those of the second time)
    uint64_t codewords_again  = 0; ///< codewords that failed in them before the move (`codewords` counts them and those of the second time)

    // Mode changes the transmitter announces (CarrierTx::setAnnounce).
    uint64_t changes_told     = 0; ///< announced changes taken, each once however many copies came
    uint64_t changes_followed = 0; ///< those that have come into force
    uint64_t changes_ignored  = 0; ///< messages that came too late or named a mode this carrier's plan cannot carry

    // The service descriptor (CarrierTx::setDescriptor).
    uint64_t descriptors_read    = 0;
    uint64_t descriptors_ignored = 0; ///< of a later version, or broken
};

/** The next announced mode change a lock holds: the mode, and the air time
 *  from the samples received to the first frame of that mode. Data for a
 *  display only. */
struct PendingChange {
    bool   on           = false;
    int    mode         = -1;
    double seconds_left = 0.0;
};

class CarrierRx {
public:
    /** Throws std::invalid_argument as CarrierTx does. */
    explicit CarrierRx(const CarrierLinkConfig& cfg);
    ~CarrierRx();
    CarrierRx(const CarrierRx&) = delete;
    CarrierRx& operator=(const CarrierRx&) = delete;

    /** Feed complex-baseband samples at the carrier's OFDM rate and process
     *  everything that is complete: acquisition while searching, then whole
     *  frames. At most `max_frames` frames are decoded per call (0 = no
     *  limit); the rest stay buffered. Returns the frames decoded.
     *
     *  With a limit a call also does a bounded part of the work that comes
     *  before a lock, or goes on beside one that decodes nothing, and the next
     *  calls go on with it, whether they bring samples or not. So a call that
     *  returns 0 may have left work: a caller whose samples end makes a last
     *  call without samples and without a limit.
     *
     *  Limits. While searching, the receiver examines a window of one and
     *  a half preambles (1.5 x carrierPreambleSamples) and does nothing until that many
     *  samples are buffered, so a burst that is shorter than the window ends
     *  unexamined unless trailing samples follow it: a caller decoding a file
     *  or a capture of one burst appends that many samples of silence. On air
     *  the device keeps delivering samples and nothing needs appending. The
     *  buffer holds at least two seconds, and more when the configuration
     *  needs it (two of the acquisition window or of a frame and its
     *  preamble).
     *
     *  A preamble opens an attempt (state Acquiring): the
     *  samples after it are held while the pilot word and the frame counter are
     *  read from the pilots, 5 frames in a clear signal and at most 20. A
     *  container that decodes from the samples held confirms the lock sooner,
     *  in a layered mode one of either layer. When the lock is
     *  confirmed, the frames held are decoded first, from the first
     *  one after the preamble, and then the ones that follow; with a limit on
     *  the frames that takes several calls. An attempt that fails leaves
     *  nothing behind: the search goes on from one sample after that
     *  preamble's first body, with the demodulator as new. The buffer has room for a whole
     *  attempt and two more frames with their preambles; it is allocated at
     *  construction and does not grow. (With afc the input of the samples held
     *  is held as well.) With a limit on the frames a call also searches or
     *  reads no more samples than it brought plus one search window and one
     *  frame with its preamble. The search for another transmission among
     *  frames that did not decode comes on top, up to two preamble intervals in
     *  one call, and so does a look (below), up to four frames read again for
     *  each frame cut.
     *
     *  A lock on which nothing decodes is kept as long as its preambles are
     *  where the count puts them and, at the end of each wait below, no other
     *  preamble stands in the last preamble interval: the level may be too low
     *  for the mode, and a new tune-in would find the same. That the word and
     *  the counter still hold is checked beside it. A look reads both again
     *  from the samples held, from a preamble the lock found on, as an attempt
     *  does, while the lock goes on cutting frames. It begins when two frames
     *  have failed with none decoded between them and the pilots of two in a
     *  row read as another mode's word, and otherwise 10 s after the last
     *  decoded codeword (or the lock, when none has decoded). A look that confirms another word or counter moves the lock: the
     *  receiver goes back to the look's preamble and cuts the frames held
     *  since then again with the new values, so they are reported a second
     *  time (from_hold is set). It stays Locked, no lock is lost or made, and
     *  lastMode() may change. A look that confirms the lock's own values
     *  changes nothing, and the next one waits 20 s, then 40 s, then 60 s each
     *  time. One that confirms nothing is followed by another from a later
     *  preamble; from the second in a row on, not before the lock has gone on
     *  for as long as that look read, then twice as long, up to four times and
     *  10 s. A decoded codeword ends a look and sets the waits back.
     *
     *  With search_without_preamble the pilots are searched beside such a lock
     *  too, on the samples it has consumed, from the time a look is due or the
     *  lock's pilots have said nothing for half a second and two frames at
     *  least. It ends with the next codeword that decodes. A signal found
     *  elsewhere, on another timing, carrier, or place in the pattern, is read
     *  as in an attempt, and once confirmed it moves the lock there: back to
     *  the first whole frame that was read, whose frames and those after it are
     *  cut again as above. A look with no preamble to begin on reads the
     *  pilots at the lock's own place, from the first frame that read as
     *  another mode's word or on which they fell silent. The samples from there
     *  on are held for it, in the first case four frames at most. What confirms
     *  the lock's own values changes nothing, and until something is confirmed
     *  the lock goes on as without the search. A move back to more than the
     *  buffer may hold begins at a later frame.
     *
     *  An attempt to tune in decodes the frames it holds as soon as it has read
     *  a word and a counter, and the first container that passes its checks
     *  confirms the lock. One such frame at most is decoded for every symbol
     *  the attempt reads; `max_frames` and the value returned do not count
     *  them. The lock decodes them again and hands their packets on.
     *
     *  A mode change the transmitter announces (CarrierTx::setAnnounce) is
     *  followed at the superframe it names, with no codeword lost and with the
     *  lock kept: mode() of the frames and lastMode() change with that
     *  superframe's first frame. A listener that got no copy of the
     *  announcement in time finds the new mode by a look. */
    size_t process(const ComplexSample* samples, size_t n, size_t max_frames = 0);

    /** Next complete packet, oldest first. False when none is waiting. At most
     *  kLinkMaxPendingPackets of each layer wait: past that the oldest is dropped
     *  for each new one and counted in packetStats().packets_dropped_full.
     *  Messages of the service stream (kLinkServiceStream) are not among them.
     *
     *  In a layered mode the packets of each layer keep their order. Between the
     *  layers the order is that of the frames that completed them, and within a
     *  frame the strong layer's come first. The Side of a frame comes before or
     *  after its Mid, up to the sender's hold apart: `pair` joins them, not
     *  their order. In a uniform mode a Side comes right before its Mid.
     *
     *  `tag` names the packet; it rises with every packet. `role`, `pair_known`,
     *  and `pair` are what is known when the packet is popped. The number of a
     *  stream rises by one with each Opus frame and never goes back, through
     *  losses, mode changes, and lost locks; the Mid and the Side of a frame
     *  have the same. */
    bool pop(LinkPacket& out);

    /** A later word on the role or the number of a packet that pop() gave
     *  before it was certain: after a loss a packet waits for up to three more
     *  of its stream. Ask for all of them whenever pop() has returned false,
     *  before the next process(). At most 256 are kept. */
    bool popAmended(PairAmendment& out);

    /** Per-frame reports since the last call, oldest first. */
    std::vector<CarrierRxFrame> takeFrames();

    /** Samples were lost from the stream (capture overrun, a seek): every
     *  symbol boundary after the hole is shifted. Drops the lock and searches
     *  for the next preamble. The frames that pass until then are counted as
     *  skipped when lock returns. The whole frames held from before the hole
     *  are decoded first, an attempt in progress fails as SamplesLost, and nothing else from
     *  before the hole is kept. All of that happens in this call, whatever
     *  limit process() was given. `samples`: how many were lost, 0 when that is
     *  not known. Of up to an eighth of a second a lock is kept: the pilots put
     *  them right, at the cost of a frame or two. After more, a receiver that
     *  searches without preambles knows where the stream goes on. */
    void notifySamplesLost(uint64_t samples = 0);

    /** Drop the lock and search again. An attempt in progress fails as
     *  Requested, and the samples it held are searched. */
    void dropLock();

    /** Test seam: false turns off the input screen (samples reach the
     *  receiver as given) and the estimator check. The stall watchdog stays
     *  on. Only tests that need a damaged receiver turn them off. */
    void setGuardsForTest(bool input_screen, bool state_check);
    /** Test seam: the most samples the receiver holds, in place of the figure
     *  it chose. It must be a preamble and two frames at least. */
    void setBufferLimitForTest(size_t samples);

    /** Test seam: the next preamble the search
     *  confirms is locked on, with `word` as the pilot word and
     *  `frame_counter` (0 to 63) as the counter of the first frame after it:
     *  nothing is read from the pilots and nothing is confirmed. Used once; the
     *  receiver reads both itself at every other preamble. Throws
     *  std::invalid_argument for a counter past 63 or a word whose mode cannot
     *  be received. reset() clears it. */
    void setAcquisitionForTest(uint8_t word, uint32_t frame_counter);

    /** Test seam: a lock from pilots alone, without a preamble. The frame with
     *  counter `counter` (0 to 63) begins at sample `first_sample` of the input,
     *  its prefix first, `offset_hz` off the carrier, under the pilot word
     *  `word`. Until its first frames are held nothing is searched for; then
     *  they are read for a start and decoded from the first one on. `symbols`:
     *  how many are read, in whole frames; 0: as many as the receiver wants.
     *  Used once, and the search goes on when the pilots show no signal.
     *  Throws as setAcquisitionForTest() does. reset() clears it. */
    void setPlaceForTest(uint64_t first_sample, double offset_hz, uint8_t word, uint32_t counter, size_t symbols = 0);

    /** Test seam: when looks beside the lock begin. */
    enum class LookForTest : uint8_t {
        AsNeeded,         ///< by the rules of process()
        Never,
        EveryPreamble     ///< at every preamble the lock finds while no look is running; a decoded codeword does not end it
    };
    void setLookForTest(LookForTest when);

    /** Test seam: how the receiver follows the channel between looks at the preambles. */
    struct TrackingForTest {
        bool pilots = true;           ///< noise, delays, offset, and drift from the pilots of every frame; off: from the preambles alone
        bool skip_preambles = false;  ///< pass over every preamble after the lock
        bool repair_slips = true;     ///< put lost and repeated samples right under the same lock
        bool glance = true;           ///< a preamble at its place is only checked while the pilots hold; off: every one is read
        bool search_only = false;     ///< what the search without preambles finds is counted and opens no attempt
        bool return_to_place = true;  ///< an attempt begins where a lost lock left off
        bool return_only = false;     ///< and nothing else opens one: no alignment, no preamble
        bool cut_frames = true;       ///< off: every attempt at a frame returns without cutting one, as a retune that never settles would
        bool pass_frames = false;     ///< the samples of each frame go by and no frame is cut
    };
    void setTrackingForTest(const TrackingForTest& t);

    /** Test seam: what that receiver did about samples lost or repeated. */
    struct SlipStatsForTest {
        uint64_t slips = 0;           ///< steps put right
        uint64_t wide = 0;            ///< searches over more than the pilots' own reach
        uint64_t drops = 0;           ///< locks given up because the pilots said nothing
        uint64_t clocks = 0;          ///< steps that were a clock running off, given to the tracker
        uint64_t places_none = 0;     ///< frames with f mod P_pre = 0 found to follow the one before at once
        uint64_t places_preamble = 0; ///< and those found behind a preamble, by their pilots
        uint64_t places_open = 0;     ///< and those where neither showed: taken as at the last place
        uint64_t early_preambles = 0; ///< steps left to the preamble search: a preamble stood where the frame should
        long     last = 0;            ///< the last step, samples missing
        uint64_t last_at = 0;         ///< and where, in the receiver's own count of samples
        double   top_small = 0.0, top_broken = 0.0, top_prefix = 0.0;   ///< the largest readings of the three tests
        uint64_t longest_wait = 0;    ///< most samples from a frame's start that a search for a step asked for
    };
    SlipStatsForTest slipStatsForTest() const;

    /** Test seam: what the search without preambles has done since the
     *  construction or the last reset(). */
    struct SearchStatsForTest {
        uint64_t starts = 0;          ///< times it began from nothing
        uint64_t looks = 0;           ///< looks of the prefix correlation
        uint64_t cycles = 0;          ///< cycles of them completed
        uint64_t gates = 0;           ///< cycles whose looks opened the gate to the pilots
        uint64_t reads = 0;           ///< looks at the pilots
        uint64_t alignments = 0;      ///< and those that found a place
        uint64_t at_preamble = 0;     ///< locks of its attempts made at the preamble of an attempt beside them
        uint64_t undone = 0;          ///< attempts by a preamble given up for a lock from the pilots
        uint64_t disagreed = 0;       ///< the two attempts at one signal had read different counters
        uint64_t afresh = 0;          ///< moves of the lock to the place it had: its pilots said nothing to it, or a codeword was read that it had not decoded
    };
    SearchStatsForTest searchStatsForTest() const;

    /** One alignment: a place in the stream and the offset it was read at. */
    struct SearchFoundForTest {
        uint64_t window_start = 0;    ///< first sample of a symbol's prefix, in the receiver's own count of samples
        uint32_t symbols = 0;         ///< symbols the look had summed
        int      offset = 0;          ///< whole subcarriers
        double   fraction = 0.0;      ///< and the rest of one, -0.5 to 0.5
        uint32_t phase = 0;           ///< position of that symbol in the pattern of AirAlignment::phase
        uint32_t phases = 0;          ///< positions the look could not tell apart
    };
    /** Keep every alignment from now on (`on`), and return those kept so far. */
    std::vector<SearchFoundForTest> searchFoundForTest(bool on = true);

    /** Test seam: the decode of the held frames before a lock is confirmed,
     *  for an attempt opened by a preamble or by the search. With `on` false
     *  only the second reads confirm. The decode takes the counter of the
     *  attempt plus `counter_off` and, unless it is negative, `mode` in place of
     *  the one read. */
    void setPayloadConfirmForTest(bool on, uint32_t counter_off = 0, int mode = -1);

    /** Back to the state after construction (buffers, counters, packets). */
    void reset();

    CarrierRxState  state() const;
    /** The attempt in progress, or the last one: that of a preamble once it has
     *  a word, else that of the search without preambles when it has one. In
     *  the latter at_preamble is the first symbol it read, and the counter that
     *  of the frame this symbol is in. Its
     *  input sample indices count as frontEndRetuned() describes: at_preamble
     *  is the first sample after the preamble, the others the sample after the
     *  symbol that decided, so their differences are times. The counter and
     *  at_counter change when a later decision takes the first one's place. A
     *  lock made by setAcquisitionForTest() leaves no trace here. */
    CarrierAcquireInfo acquisition() const;
    /** True while a gain or balance ahead of the receiver must not move:
     *  state() is not Searching, or the search without preambles has aligned on
     *  a signal and reads for its word. The latter lasts at most the 8 frames an
     *  attempt has for the word, the one it began in, and the preambles among
     *  them, and after it the gain is free for as long as it was held. */
    bool gainShouldHold() const;
    CarrierLockLoss lastLockLoss() const;

    /** Mode declared by the pilot word the receiver last locked on, moved its
     *  lock to, or was told of and has reached. `valid` is false until a lock
     *  has been made. */
    struct LastMode { bool valid = false; uint8_t mode = 0; };
    LastMode lastMode() const;

    /** Off without a lock, and when nothing is announced. */
    PendingChange pendingChange() const;

    /** What the station that is locked says of itself: heard() is false before
     *  its first message and without a lock. */
    const ServiceDescriptorReader& service() const;

    /** Samples buffered and not yet consumed. */
    size_t buffered() const;
    /** Samples the buffer can hold as it is allocated. It never changes after
     *  construction. */
    size_t bufferCapacity() const;

    // ---- readouts ----
    const CarrierLinkConfig&    config() const;
    const SubcarrierAllocation& allocation() const;
    const CarrierRxStats&       stats() const;
    /** The packet reader of a layer: 0 strong or uniform, 1 weak. */
    const LinkDepacketizerStats& packetStats(int layer = 0) const;
    /** Locked in a layered mode, and the weak layer does not carry the Side:
     *  AirStereoRule over its codewords. The program itself goes on. */
    bool stereoTooWeak() const;
    float snrDb() const;              ///< preamble estimate, as OFDMDemodulator::snrEstimate
    /** Carrier offset of the signal, signal minus nominal, in Hz: what the
     *  front end has removed (the sum of the delta_hz given to
     *  frontEndRetuned()), plus coarseOffsetHz(), plus what the pilots read
     *  beyond that, plus the demodulator's fine estimate and loop. Reported
     *  while locked; while searching it is
     *  not meaningful. It does not change when the front end takes over part
     *  of the correction. */
    float cfoHz() const;
    /** The offset the receiver itself is turning its input back by, in Hz,
     *  signal minus nominal (positive = the signal sits higher than
     *  transmitted): the offset the acquisition range measured, plus the
     *  retunes made at periodic preambles to follow a drifting carrier (see
     *  stats().drift_retunes), minus what frontEndRetuned() handed to the
     *  front end. Phase continuous. 0 while searching and after a lock is
     *  lost; 0 with range 0 until a drift retune or a front-end retune
     *  moves it. This is the number to give a front end that is to take the
     *  offset over: retune it by this much, then call
     *  frontEndRetuned(coarseOffsetHz(), first_sample_at_new_frequency). */
    double coarseOffsetHz() const;
    /** The most coarseOffsetHz() may reach by following drift at periodic
     *  preambles: config().cfo_acquisition_range_hz plus one subcarrier spacing
     *  when that is above 0 (a carrier acquired at the edge of the range must
     *  not be dropped by the first noisy retune), else
     *  kCarrierDriftLimitSubcarriers spacings. A retune that would take the
     *  correction past it, further out than it is, is not made: the lock is
     *  dropped (lastLockLoss() DriftLimit, stats().drift_limit) and the receiver
     *  searches again on the input as received. A front end that takes the
     *  offset over with frontEndRetuned() keeps the correction small and so
     *  never meets it. */
    double driftLimitHz() const;
    /** The drift rate in Hz per second the receiver now removes between
     *  periodic preambles (config().follow_drift_rate); 0 while searching, in
     *  the first interval after a lock, and while the estimate is not
     *  distinguishable from zero. It is a carrier-frequency rate at the
     *  receiver's input, so a front end retune does not change it. */
    double driftRateHzPerS() const;
    /** The long-block statistic (PreambleSearch::check) a periodic preamble must
     *  reach for the receiver to find it where the frame count says it is:
     *  ln(4 K (2 S + 3) / 1e-4), K the number of long
     *  symbols, S the samples either side of the expected start a periodic check computes it over
     *  (carrierPreambleCheckSearch). The statistic is 1 on noise and on payload and about
     *  K x data carriers x Es/N0 on a real block, so the threshold depends on K
     *  and the FFT, not on the FFT size as the single-body
     *  correlation metric's did. */
    float preambleCheckThreshold() const;
    /** The same value as coarseOffsetHz(), as a float. Kept for callers
     *  written before the double existed. */
    float wideCfoHz() const;
    /** A front end ahead of this receiver has retuned: from input sample
     *  `from_sample` on, the input it delivers is shifted by -delta_hz (the
     *  front end removes delta_hz of the carrier offset). While locked or
     *  acquiring the receiver's own correction drops by delta_hz from that sample on, phase
     *  continuous, so coarseOffsetHz() falls by delta_hz and cfoHz() does not
     *  change. While searching nothing is corrected, so only cfoHz()'s
     *  bookkeeping changes.
     *
     *  Sample index: the count of samples passed to process() so far
     *  (stats().samples_in): the first sample ever passed is 0, every sample
     *  counts once, none is skipped, and notifySamplesLost() and dropLock() do
     *  not change it; reset() sets it back to 0 and forgets pending retunes.
     *  The index of the first sample at the new frequency is what a retuning
     *  front end reports (a front end that delivers n samples between two
     *  calls to process() has samples_in = n at the end of the first).
     *
     *  from_sample in the future (>= samples_in): applied when that sample is
     *  passed. In the past: applied to the samples the receiver still holds
     *  from there on; throws std::invalid_argument when from_sample is before
     *  the oldest sample held (every unconsumed sample and the short stretch
     *  before them that a timing correction can put back: at least 64 samples
     *  and twice the cyclic prefix; samples the demodulator has already used
     *  beyond that are refused, not silently changed). A retune reported
     *  before the receiver's own latest correction change (a drift retune at
     *  the periodic preamble of a frame still being decoded) composes with it:
     *  the two steps add. A step stays with its sample while
     *  that is held: when an attempt fails or a lock is lost, and the next
     *  lock is on a preamble before the step, it is applied again to the
     *  samples from there on. Also throws with afc on (the resampler breaks the
     *  sample-index mapping) and for a non-finite delta_hz.
     *
     *  early_samples, at least 0 and less than 1 (else it throws): the
     *  front end's frequency really changed this fraction of a sample before
     *  the first changed sample from_sample, so the receiver's correction
     *  starts with the phase it has built up over that fraction. A step is
     *  never exactly on a sample: the phase of the carrier after it is set by
     *  the instant, and a receiver that puts the step on a whole sample is out
     *  by delta_hz x (the fraction) x 360 degrees for every sample after it
     *  (105 degrees for a whole sample at 4.7 kHz and a 16 kHz rate). That
     *  error is a phase step inside the one symbol that holds the change.
     *  0 puts the step on the sample. */
    void frontEndRetuned(double delta_hz, uint64_t from_sample, double early_samples = 0.0);
    /** Hook for a front end that widens a channel filter while a carrier is
     *  being searched for. The offset range, in Hz either side, the receiver
     *  is looking over: config().cfo_acquisition_range_hz while state() is
     *  Searching, 0 while Locked (and always 0 with range 0). After a lock
     *  the signal still sits wideCfoHz() from its nominal position, so a
     *  filter narrowed then must be centered there or be left that much
     *  wider. */
    double searchRangeHz() const;
    /** Sample-rate offset estimate, in ppm. With afc on it is the resampler
     *  loop's, and a lost lock puts the loop back to 0: after noise it says
     *  nothing about the next transmission. */
    float clockPpm() const;
    float windowDelaySamples() const;
    /** Channel estimate per FFT bin at the last preamble. */
    const ComplexBuf& channelEstimate() const;
    /** Data cells, equalized and as the decoder has them (the gain that the
     *  channel estimate missed taken out), of the last frame that completed a decoded
     *  codeword (for a constellation display): every data cell of it. */
    const ComplexBuf& lastCells() const;

    /** Access for diagnostics and tests. Do not drive the demodulator
     *  through it while process() is in use. */
    const OFDMDemodulator& demodulator() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// =========================================================================
// Both directions of one carrier
// =========================================================================

class CarrierLink {
public:
    explicit CarrierLink(const CarrierLinkConfig& cfg);
    ~CarrierLink();
    CarrierLink(const CarrierLink&) = delete;
    CarrierLink& operator=(const CarrierLink&) = delete;

    CarrierTx& tx();
    CarrierRx& rx();
    const CarrierTx& tx() const;
    const CarrierRx& rx() const;
    const CarrierLinkConfig& config() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace gw
