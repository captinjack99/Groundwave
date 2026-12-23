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
 * On-air layout of one carrier:
 *
 *   [preamble] frame frame ... frame [preamble] frame ...
 *
 *   preamble  short_reps x N/4 samples of the short training block, then K
 *             identical long Zadoff-Chu symbols, K = frame.preamble_long_syms,
 *             2 to 16 (OFDMModulator::generatePreamble(K)).
 *   frame     symbols_per_frame OFDM symbols whose data cells are one
 *             link_frame.hpp frame (PLS, K codewords, filler).
 *
 * A preamble precedes the first frame, every frame that follows a transmit
 * discontinuity, and every preamble_every_frames-th frame counted from the
 * last preamble. Both ends derive preamble_every_frames from the same
 * configuration, so the receiver knows where every preamble is by counting.
 *
 * The stream air interface (CarrierLinkConfig::air.on) cuts the same frames
 * differently: the frame length is fixed by the plan (air_frame.hpp), codewords
 * run across frames, the pilots carry the mode and the frame counter
 * (air_pilots.hpp), and a preamble padded to whole symbols precedes every frame
 * whose counter f has f mod P_pre = 0:
 *
 *   [pad | short block | K long symbols] frame frame ... (P_pre frames) ...
 *
 * makeCarrierLinkConfig with a CarrierModes builds such a configuration.
 *
 * Threading: none inside. Each object is used from one thread at a time.
 */
#pragma once

#include "types.hpp"
#include "ofdm.hpp"
#include "link_frame.hpp"
#include "air_clock.hpp"
#include "air_codeword.hpp"
#include "air_frame.hpp"
#include "air_pilots.hpp"
#include "air_acquire.hpp"
#include "air_stream.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace gw {

// =========================================================================
// Configuration
// =========================================================================

/** Repetitions of the N/4 short training period in every preamble. */
inline constexpr size_t kCarrierShortReps = 10;

/** The modes a carrier declares it may send, for the stream air interface. */
struct CarrierModes {
    std::vector<uint8_t> declared;       ///< link mode table indices; order and duplicates do not matter
    /** Long symbols in the preamble, 2 to 16. 0 = by rule: the largest
     *  linkPreambleLongSymsFor over the declared modes. */
    uint8_t preamble_long_syms = 0;
    /** Seed of the interleavers; part of the pilot plan's identity. */
    uint32_t interleaver_seed = kAirDefaultInterleaverSeed;
};

/** The part of a configuration that belongs to the stream air interface. Every
 *  field but `on` and `interleaver_seed` is derived by makeCarrierLinkConfig,
 *  and validateCarrierLinkConfig compares each with its rule. */
struct CarrierAir {
    bool     on = false;             ///< true: the stream air interface; false: the frames with a header
    uint32_t interleaver_seed = kAirDefaultInterleaverSeed;
    uint8_t  preamble_long_syms = 2; ///< K, from the declared modes
    bool     preamble_forced = false;///< K was given in CarrierModes; carrierModeProblem then does not compare it with a mode's need
    AirPlan  plan;                   ///< airPlanFromOfdm(ofdm)
    AirFrame frame;                  ///< airFrame(plan): S, cells, samples
    uint32_t preamble_every_frames = 0;  ///< airPreamble(plan, K).P_pre
    /** makeAirPilotPlan(ofdm, ..., interleaver_seed), built once and shared by
     *  the transmitter, the receiver, and every copy of the configuration. */
    std::shared_ptr<const AirPilotPlan> pilots;
};

struct CarrierLinkConfig {
    /** Numerology and allocation. sample_rate is the carrier's OFDM rate.
     *  `modulation` is not used: the frame's mode sets the constellation. */
    OFDMParams ofdm;

    /** The stream air interface. With air.on false nothing here is read. With
     *  it true, `frame` and `preamble_every_frames` below hold the same
     *  numbers as `air` (data cells, S symbols, K, interleaver seed, P_pre). */
    CarrierAir air;

    /** Frame shape. data_cells_per_symbol must equal the data-carrier count
     *  of `ofdm`'s allocation (validateCarrierLinkConfig checks it). */
    LinkFrameConfig frame;

    /** A preamble is sent before every this-many-th frame, counted from the
     *  last preamble. 0 = only at the start and after a discontinuity. */
    uint32_t preamble_every_frames = 0;

    /** Mode the transmitter starts in (index into the link mode table). */
    uint8_t tx_mode = 8;   // QPSK 1/2

    // ---- receiver options (the engine's current defaults) ----
    bool  use_mmse      = true;   ///< Wiener estimator, built from each preamble's delay profile
    bool  phase_tracker = true;
    bool  fine_timing   = true;
    bool  afc           = false;  ///< sample-rate tracking through the SFO resampler
    bool  use_pwl_demap = true;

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

/** Fill `frame` and `preamble_every_frames` for a plan.
 *
 *  symbols_per_frame is the smallest count whose duration reaches
 *  frame_target_s and that holds at least one codeword of `most_robust_mode`
 *  with the PLS copies that mode needs (linkPlsCopiesFor). The preamble
 *  cadence is preamble_interval_s over the frame duration, rounded to the
 *  nearest whole frame and at least 1; an interval of 0 or less gives 0.
 *  Throws std::invalid_argument when that frame is longer than
 *  kCarrierMaxFrameSeconds (the sentence names the bandwidth and the mode).
 *  `ofdm` is copied into the result unchanged. tx_mode keeps its default
 *  unless that mode does not fit the frame, in which case it is set to
 *  `most_robust_mode`.
 *
 *  Long symbols in the preamble (frame.preamble_long_syms): `preamble_long_syms`
 *  2 to 16 forces that count. 0 sets it by linkPreambleLongSymsFor(floor mode,
 *  data carriers), where `preamble_floor_mode` is the most robust mode the
 *  carrier can transmit (a fixed-mode carrier's own mode, an AMC carrier's
 *  ladder floor, the most robust slot of a VCM carrier). It is separate from
 *  `most_robust_mode`, which keeps setting the frame and the PLS copies.
 *  A negative `preamble_floor_mode` (the default) means no floor mode is
 *  known: the count stays 2, as before this parameter existed. Throws
 *  std::invalid_argument for a floor mode that is not defined or a forced
 *  count outside 2 to 16.
 *
 *  Kept for callers that have no declared mode set: it builds a
 *  LinkFrameProfile from its arguments (frame and PLS copies from
 *  `most_robust_mode`, K from the floor mode) and takes the same path as the
 *  overload above. A caller with a plan builds its profile with
 *  linkFrameProfileFor and uses that overload. */
CarrierLinkConfig makeCarrierLinkConfig(const OFDMParams& ofdm,
                                        uint8_t most_robust_mode,
                                        double frame_target_s = 0.100,
                                        double preamble_interval_s = 1.0,
                                        int preamble_floor_mode = -1,
                                        uint8_t preamble_long_syms = 0);

/** Fill `frame` and `preamble_every_frames` for a plan from its frame profile
 *  (linkFrameProfileFor): K, the frame length in symbols, and the PLS copy
 *  count are the profile's, never judged here. The preamble cadence is
 *  preamble_interval_s over the frame duration, rounded to the nearest whole
 *  frame and at least 1; an interval of 0 or less gives 0. tx_mode keeps its
 *  default unless that mode does not fit the frame, in which case it is set to
 *  the profile's floor mode (or stays when the profile names none). Throws
 *  std::invalid_argument for a profile out of range (K outside 2 to 16, no
 *  symbols, no PLS copies), a floor mode that does not fit the frame, and a
 *  frame longer than kCarrierMaxFrameSeconds. `ofdm` is copied unchanged. */
CarrierLinkConfig makeCarrierLinkConfig(const OFDMParams& ofdm,
                                        const LinkFrameProfile& profile,
                                        double preamble_interval_s = 1.0);

/** The configuration of a carrier on the stream air interface (air.on true).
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
 *  with 16 long symbols, or, on the stream air interface (`stream_air`), a frame
 *  or pilots that cannot carry it (fewer than 8 pilots, more than 81 symbols a
 *  frame). Anything else the link build can refuse is left
 *  to the engine. None of these refusals depends on the carrier's modes. */
std::string carrierLinkProblem(const OFDMParams& o, bool stream_air = kStreamAirDefault);

/** carrierLinkProblem() for a caller that has `o`'s counts of data carriers and
 *  pilots already (a band plan): no allocation is computed, so it costs little
 *  where the plan is accepted. */
std::string carrierLinkProblemOfCounts(const OFDMParams& o, size_t n_data, size_t n_pilots,
                                       bool stream_air = kStreamAirDefault);

/** Empty when `mode` can be sent on this configuration; otherwise one sentence
 *  saying why not (undefined, its outer code does not fit, its interleaver is
 *  refused on this plan, it needs more long symbols in the preamble than the
 *  declared modes gave the carrier; with air.on false, it does not fit the
 *  frame). */
std::string carrierModeProblem(const CarrierLinkConfig& cfg, uint8_t mode);

/** Longest frame, in seconds, a configuration may have. The receiver buffers
 *  two of them (and a preamble) and the lock logic waits a few frames to
 *  decide, so a frame beyond this is refused where it is configured, not left
 *  to a link that is slow to lock and slow to give up. */
inline constexpr double kCarrierMaxFrameSeconds = 12.0;

/** Stream air interface: most bytes of samples one attempt to tune in may hold.
 *  An attempt's longest run, kAirAcquireEndFrames frames and the preambles
 *  among them, is under 4 MB on every preset; with the longest frame allowed
 *  it would be 92 MB at 48 kHz. An attempt that needs more fails, and a
 *  configuration whose kAirAcquireMinFrames frames need more is refused: no
 *  receiver could tune in to it. */
inline constexpr size_t kAirHoldMaxBytes = 64u * 1024u * 1024u;

/** Empty when the configuration can run; otherwise one sentence a user can
 *  act on (allocation invalid, data-cell count mismatch, a frame too short
 *  for its PLS or for one codeword of tx_mode, a frame longer than
 *  kCarrierMaxFrameSeconds, an undefined mode). With air.on true it also
 *  refuses a plan no receiver could tune in to (kAirHoldMaxBytes),
 *  compares every derived field of `air`, the pilot plan's identity, and the
 *  numbers copied into `frame` and `preamble_every_frames` with their rules,
 *  and refuses a tx_mode that carrierModeProblem refuses. */
std::string validateCarrierLinkConfig(const CarrierLinkConfig& cfg);

/** Samples of one preamble for this configuration: short_reps x N/4 plus
 *  frame.preamble_long_syms symbols of symbolLength() each. With air.on true
 *  the short block is padded to M_sh = 3 whole symbols: (M_sh + K) Ls. */
size_t carrierPreambleSamples(const CarrierLinkConfig& cfg);

/** Samples from the preamble's first sample to the first long symbol:
 *  short_reps x N/4, or M_sh Ls with air.on true. */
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
 *  included (linkNetBitrate with this configuration's numbers; with air.on true
 *  airNetRate over a superframe with its preambles). The one figure every
 *  readout shows. 0 when carrierModeProblem refuses the mode. */
double carrierNetBitrate(const CarrierLinkConfig& cfg, uint8_t mode);

// =========================================================================
// Transmit
// =========================================================================

struct CarrierTxStats {
    uint64_t frames         = 0;
    uint64_t preambles      = 0;
    uint64_t codewords      = 0;
    uint64_t payload_bytes  = 0;  ///< bytes taken from the packet queue (headers included)
    uint64_t padding_bytes  = 0;  ///< container bytes sent as padding
    // Stream air interface only; 0 with air.on false.
    uint64_t filler_cells   = 0;  ///< cells on the air that carry filler
    uint64_t flush_cells    = 0;  ///< input cells given up to interleaver flushes
    uint64_t restarts       = 0;  ///< times the stream was started again at another position
};

/** With config().air.on true, `codewords` counts containers pulled. */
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
     *  CRC) would take it past kLinkMaxQueuedBytes (1 MiB). */
    bool push(uint8_t stream, const uint8_t* data, size_t len);

    /** Bytes (with packet headers) waiting to be sent. */
    size_t queuedBytes() const;

    /** Payload bytes the next frame can carry in the current mode. With air.on
     *  true: exactly the room for packets in the containers the next emitFrame
     *  fills, which may be 0. The queue can shrink by one byte less for each
     *  container, where a packet's length field would be split. */
    size_t framePayloadBytes() const;

    /** Frames still to be emitted until every packet byte already pulled from
     *  the queue is on the air. 0 with air.on false. */
    size_t framesUntilSent() const;

    /** Mode for the frames that follow. False (mode unchanged) when the mode
     *  is undefined or its geometry does not fit this frame.
     *
     *  With air.on true: false when carrierModeProblem refuses the mode. Before
     *  the first frame after a start (construction, reset(), restart(), or a
     *  jump of markDiscontinuity()) the change applies at once, unless a
     *  scheduled change outlived the jump and is still pending; after that it
     *  is scheduled for a superframe start 1 to 2 superframes later. A
     *  scheduled change is not cancelled or replaced: the last request made
     *  while one is pending (which may be for the mode still in force) is
     *  scheduled when the pending one has taken effect, and one for the pending
     *  mode itself drops what waited behind it. mode() is the mode of the next
     *  frame. No receiver is told. */
    bool    setMode(uint8_t mode);
    uint8_t mode() const;
    /** The mode scheduled for pendingSuperframe(), or -1 when none is, until
     *  the first frame of that superframe has been emitted. A request waiting
     *  behind it is not reported. */
    int      pendingMode() const;
    uint64_t pendingSuperframe() const;   ///< meaningful while pendingMode() >= 0

    /** Start the stream again at `at`, with `mode` (-1: the one asked for
     *  last, whether in force, scheduled, or waiting). No change stays pending.
     *  The queue keeps its packets, but what was already pulled from it and is
     *  not yet on the air is lost: see framesUntilSent(). A packet only partly
     *  pulled is lost as well, although its remaining bytes are still sent.
     *  False, with nothing changed, unless `at.frame` is below 64 with
     *  at.frame % P_pre == 0, for a mode carrierModeProblem refuses, and always
     *  with air.on false. */
    bool restart(AirTxPosition at, int mode = -1);

    /** The sample stream was interrupted (key-on, playback underrun, device
     *  reopened): the next frame starts with a preamble and the preamble
     *  cadence restarts from it. The frame counter and the container
     *  sequence keep running.
     *
     *  With air.on true preambles stand only before frames with
     *  f % P_pre == 0, and the next frame is the first such one that is not
     *  behind the stream's position. If that is the next frame itself, the
     *  stream runs on unchanged. Otherwise the frames before it are skipped and
     *  the stream starts again there, as restart() does it (the container
     *  sequence starts at 0, and what was pulled and not yet sent is lost). A
     *  scheduled change keeps its superframe, or applies at once when the skip
     *  reaches it. */
    void markDiscontinuity();

    /** Whether the next emitFrame() will carry a preamble, and how many
     *  samples it will append. */
    bool   nextFrameHasPreamble() const;
    size_t nextFrameSamples() const;

    /** Append one frame (with its preamble when due) to `out`. Packets come
     *  from the queue; a queue that runs dry is padded. Returns the samples
     *  appended. */
    size_t emitFrame(ComplexBuf& out);

    /** Forget queued packets and start over as after construction. */
    void reset();

    const CarrierLinkConfig&    config() const;
    const SubcarrierAllocation& allocation() const;
    const CarrierTxStats&       stats() const;
    uint8_t                     frameCounter() const;  ///< counter of the next frame
    uint64_t                    superframe() const;    ///< superframe of the next frame; 0 with air.on false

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
    Acquiring,   ///< stream air interface: a preamble was found, the word and the frame counter are being read, the samples are held
    Locked       ///< counting frames from a preamble (stream air interface: word, counter, and frame position are confirmed)
};

/** Why a lock ended. */
enum class CarrierLockLoss : uint8_t {
    None,
    SignalGone,      ///< failed frames far below the power of accepted ones
    NoFrames,        ///< no codeword accepted for the configured number of frames
    SamplesLost,     ///< a hole in the stream: reported by the caller, or found by the receiver when
                     ///< the periodic preamble is not where the frame count says (an unreported
                     ///< slip, a transmit discontinuity or restart off the cadence), or when a frame
                     ///< whose header failed has a preamble the cadence does not explain among the
                     ///< frames just cut (counted in CarrierRxStats::lookback_relocks)
    Requested,       ///< dropLock() or reset()
    DriftLimit,      ///< the carrier drifted until the receiver's own correction would pass driftLimitHz()
    StateInvalid,    ///< stream air interface: an estimator held a value that is not a number (else reported as SamplesLost)
    Stalled          ///< stream air interface: samples consumed with no frame cut (else reported as NoFrames)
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
 *  moves of one periodic-preamble check. The receiver already gives up after
 *  3 failed frames far below the accepted power and after 8 or more frames
 *  with no codeword accepted, and each of those is a frame cut. */
constexpr size_t kCarrierRxStallFrames = 4;

/** One received frame, in order. */
struct CarrierRxFrame {
    LinkFrameResult link;           ///< what the frame decoder made of it
    bool     had_preamble = false;  ///< a preamble preceded this frame
    float    power        = 0.f;    ///< mean |sample|^2 over the frame
    float    snr_db       = 0.f;    ///< demodulator's estimate at this frame
    float    evm_db       = 0.f;    ///< data cells against their decisions; NaN when not decoded
    size_t   samples      = 0;      ///< samples consumed, preamble included

    // Stream air interface only; `link` above stays at its defaults there.
    // `evm_db` there is over every data cell of the frame, set when the frame
    // completed a decoded codeword.
    uint64_t superframe = 0;        ///< Z, counted from the lock
    uint8_t  counter    = 0;        ///< f, 0 to 63
    uint8_t  mode       = 0;        ///< the mode the frame was decoded with
    AirStreamFrameReport stream;    ///< codewords completed, decoded, failed, and lost in this frame
    bool     word_ok    = false;    ///< this frame's own pilots read as the declared word
    float    word_power = 0.f;      ///< soft power of the declared word in this frame, 0 to 1
    bool     from_hold  = false;    ///< received while Acquiring, decoded afterwards
    uint16_t symbols_held = 0;      ///< symbols kept out of the channel estimate
};

struct CarrierRxStats {
    uint64_t acquisitions   = 0;   ///< locks made (stream air interface: attempts confirmed)
    uint64_t locks_lost     = 0;
    uint64_t signal_gone    = 0;   ///< locks lost as SignalGone
    uint64_t frames         = 0;   ///< frames cut while locked
    uint64_t frames_skipped = 0;   ///< frames that passed while no lock was held, reported to the decoder as skipped (an estimate from the samples consumed)
    uint64_t pls_failed     = 0;   ///< frames with no accepted PLS
    uint64_t codewords      = 0;
    uint64_t codewords_ok   = 0;
    uint64_t samples_in     = 0;   ///< samples passed to process(), every one counted once (reset() sets it to 0)
    uint64_t drift_retunes  = 0;   ///< times a periodic preamble moved the receiver's carrier correction
    uint64_t drift_limit    = 0;   ///< locks lost as DriftLimit (also counted in locks_lost)
    uint64_t offset_refused = 0;   ///< preambles confirmed whose carrier offset was past the accept range (cfo_acquisition_range_hz, else driftLimitHz(), plus half a subcarrier): not locked on
    uint64_t acq_unconfirmed = 0;  ///< provisional locks dropped because the first frame's PLS did not pass (a false lock, or a true one lost to a PLS error)
    double   refused_hz_last = 0.0;///< carrier offset of the last refused preamble, Hz (0 before the first)
    uint64_t window_realigned = 0; ///< times a periodic preamble found the block more than half a cyclic prefix from the lock's window and moved the window back
    uint64_t samples_rejected = 0; ///< input samples that were not a finite number or were past kCarrierRxMaxSample, replaced by zero before the receiver saw them
    uint64_t state_resets   = 0;   ///< times an estimator held a value that is not a number (or a timing move larger than a symbol): the estimators were reset and the lock dropped
    uint64_t stall_drops    = 0;   ///< locks dropped because samples were consumed for kCarrierRxStallFrames frames and preambles with no frame cut (also counted in locks_lost)
    uint64_t lookback_relocks = 0; ///< locks dropped (as SamplesLost, also counted in locks_lost) because a frame whose header failed had a preamble inside the frames just cut that the periodic cadence does not explain: the search resumed at that preamble, from the samples held

    // Far-end diagnosis. These say what the transmitter heard from is doing
    // when it does not match this end's plan; they are never needed for
    // decoding. 0 / -1 mean "nothing seen".
    int      far_long_syms  = 0;   ///< long symbols (bodies) in the last preamble counted whose count was not this end's K, 2 or more; 0 = none seen, or the last count equalled K (a counted preamble that matches clears it)
    uint64_t far_long_events = 0;  ///< counts that differed from K (the engine reports on a rise)
    int      far_plan_check = -1;  ///< plan check (0 to 15) of a PLS that decoded with another plan check than this end's, seen on two failed frames in a row; -1 = none seen, or a PLS of this plan passed since (0 is a real value)
    int      far_pls_copies = 0;   ///< PLS copies (1 up to this end's count) that PLS decoded with; 0 while far_plan_check is -1
    uint64_t far_plan_events = 0;  ///< reports of far_plan_check (the engine reports on a rise)

    // Stream air interface only.
    uint64_t acq_attempts     = 0; ///< attempts to read the word and the counter after a preamble
    uint64_t acq_failed[11]   = {};///< attempts that failed, indexed by CarrierAcquireFail. WordDeadline also counts a word whose mode this carrier's plan cannot carry, SamplesLost also an attempt that would hold more than 64 MB or was cut at the buffer's limit
    uint64_t preambles_missed = 0; ///< periodic preambles that were not where the counter puts them, with the lock kept
    uint64_t frames_from_hold = 0; ///< frames decoded from samples held while Acquiring
    uint64_t symbols_held     = 0; ///< symbols kept out of the channel estimate
    uint64_t hold_samples_max = 0; ///< most samples after its preamble one attempt has needed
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
     *  With air.on true a preamble opens an attempt (state Acquiring): the
     *  samples after it are held while the pilot word and the frame counter are
     *  read from the pilots, 5 frames in a clear signal and at most 20. When
     *  the lock is confirmed, the frames held are decoded first, from the first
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
     *  one call. */
    size_t process(const ComplexSample* samples, size_t n, size_t max_frames = 0);

    /** Next complete packet, oldest first. False when none is waiting. At most
     *  kLinkMaxPendingPackets wait: past that the oldest is dropped for each
     *  new one and counted in packetStats().packets_dropped_full. */
    bool pop(LinkPacket& out);

    /** Per-frame reports since the last call, oldest first. */
    std::vector<CarrierRxFrame> takeFrames();

    /** Samples were lost from the stream (capture overrun, a seek): every
     *  symbol boundary after the hole is shifted. Drops the lock and searches
     *  for the next preamble. The frames that pass until then are reported to
     *  the frame decoder as skipped when lock returns. On the stream air
     *  interface the whole frames held from before the hole are decoded first,
     *  an attempt in progress fails as SamplesLost, and nothing else from
     *  before the hole is kept. All of that happens in this call, whatever
     *  limit process() was given. */
    void notifySamplesLost();

    /** Drop the lock and search again. An attempt in progress fails as
     *  Requested, and the samples it held are searched. */
    void dropLock();

    /** Test seam: false turns off the input screen (samples reach the
     *  receiver as given) and the estimator check. The stall watchdog stays
     *  on. Only tests that need a damaged receiver turn them off. */
    void setGuardsForTest(bool input_screen, bool state_check);

    /** Test seam of the stream air interface: the next preamble the search
     *  confirms is locked on, with `word` as the pilot word and
     *  `frame_counter` (0 to 63) as the counter of the first frame after it:
     *  nothing is read from the pilots and nothing is confirmed. Used once; the
     *  receiver reads both itself at every other preamble. Throws
     *  std::logic_error without the stream air interface, and
     *  std::invalid_argument for a counter past 63 or a word whose mode cannot
     *  be received. reset() clears it. */
    void setAcquisitionForTest(uint8_t word, uint32_t frame_counter);

    /** Back to the state after construction (buffers, counters, packets). */
    void reset();

    CarrierRxState  state() const;
    /** The attempt in progress, or the last one (stream air interface). Its
     *  input sample indices count as frontEndRetuned() describes: at_preamble
     *  is the first sample after the preamble, the others the sample after the
     *  symbol that decided, so their differences are times. The counter and
     *  at_counter change when a later decision takes the first one's place. A
     *  lock made by setAcquisitionForTest() leaves no trace here. */
    CarrierAcquireInfo acquisition() const;
    /** True while a gain or balance ahead of the receiver must not move:
     *  state() is not Searching. */
    bool gainShouldHold() const;
    /** True while the lock is provisional: made by the acquisition search but
     *  the first frame's PLS has not passed yet (state() is Locked). A
     *  provisional lock is dropped, and counted in CarrierRxStats::
     *  acq_unconfirmed, when that PLS fails; its frame is not reported. */
    bool provisional() const;
    CarrierLockLoss lastLockLoss() const;

    /** Mode of the last frame that decoded at least one codeword; the mode a
     *  frame with no PLS is decoded with. `valid` is false until a frame has
     *  decoded. */
    struct LastMode { bool valid = false; uint8_t mode = 0; };
    LastMode lastMode() const;

    /** Samples buffered and not yet consumed. */
    size_t buffered() const;
    /** Samples the buffer can hold as it is allocated. With air.on true it
     *  never changes after construction. */
    size_t bufferCapacity() const;

    // ---- readouts ----
    const CarrierLinkConfig&    config() const;
    const SubcarrierAllocation& allocation() const;
    const CarrierRxStats&       stats() const;
    const LinkDepacketizerStats& packetStats() const;
    float snrDb() const;              ///< preamble estimate, as OFDMDemodulator::snrEstimate
    /** Carrier offset of the signal, signal minus nominal, in Hz: what the
     *  front end has removed (the sum of the delta_hz given to
     *  frontEndRetuned()), plus coarseOffsetHz(), plus the demodulator's
     *  fine estimate and loop. Reported while locked; while searching it is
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
     *  the two steps add. With air.on true a step stays with its sample while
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
    /** Equalized data cells of the last decoded frame's codewords (for a
     *  constellation display); filler and PLS cells are left out. */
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
