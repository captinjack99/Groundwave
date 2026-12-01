/**
 * @file routing.hpp
 * @brief Routing layer: device channels to carriers and back, summing, and
 *        pass-through of a capture channel to a playback channel.
 *
 * One duplex device, one clock, N capture and M playback channels. Each
 * carrier has a transmit route and a receive route:
 *
 *   real(c)     one channel c carries the carrier's real IF signal; the
 *               carrier's channelizer mixes to and from it.
 *   iq(i, q)    channels i and q carry complex baseband (I on i, Q on q).
 *               Receive: DC tracker, then I/Q balance (adaptation
 *               frozen while a frame is being received), then the
 *               channelizer without a mixing image.
 *
 * Several carriers routed to the same playback channel (or the same I/Q pair)
 * are summed. A pass-through entry copies a capture channel to a playback
 * channel with an integer-sample delay and no other processing; carriers are
 * added to it. Capture is never averaged to mono and playback is never
 * duplicated to channels nobody routed to: a playback channel that
 * nothing is routed to carries exact zeros.
 *
 * Channel numbers are 0-based. The text form used in configuration files is
 * "real(0)" or "iq(0,1)" (formatRoute / parseRoute).
 *
 * Block processing. The engine calls, once per tick:
 *   1. capture(interleaved, frames)       what the device delivered this tick
 *   2. rxReal() / rxIQ() per carrier       views valid until the next capture()
 *   3. beginPlayback(frames)               pass-through copied in, rest zero
 *   4. addReal() / addIQ() / addToChannel() per carrier and calibration tone
 *   5. endPlayback(interleaved_out)        interleave, full-scale report
 * Buffers at the boundary are interleaved float frames (sample k of channel c
 * at index k x channels + c), which is what the device rings carry. Inside,
 * the layer works planar.
 *
 * What hw_audio must provide for this (additions to include/hw_audio.hpp,
 * owned and written by the routing implementer; listed in the design
 * handoff):
 *   - HWAudioConfig::capture_channels and playback_channels (0 = today's
 *     behavior: one mixed capture channel, mono duplicated on playback);
 *   - a duplex start whose rings carry whole interleaved frames of exactly
 *     those channel counts, with no channel conversion in between, refusing
 *     (false and a sentence in lastError()) when the device cannot open that
 *     many channels;
 *   - the negotiated capture channel count read back (actualCaptureChannels).
 *
 * Threading: none inside. Engine thread only.
 */
#pragma once

#include "types.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace gw {

namespace routing {
/// Most channels a device may be opened with in either direction.
constexpr uint16_t kMaxChannels = 32;
/// Longest pass-through delay, device samples (10 s at 192 kHz).
constexpr uint32_t kMaxPassThroughDelay = 1920000;
/// A sample at or above this magnitude counts as clipped on capture.
constexpr float kCaptureClipLevel = 0.999f;
} // namespace routing

/**
 * The I/Q DC tracker's cutoff per pair is kIqDcCutoffPerNearestHz times d, the
 * distance from 0 Hz to the nearest used subcarrier of the carriers on that
 * pair whose band contains 0 Hz; the same factor for every mode. Measured
 * through CarrierTx, noise, a DC, the tracker, and CarrierRx (FFT 256 with
 * subcarriers -38..-1 and 1..38 at 8 kHz, spacing 31.25 Hz, and at 16 kHz,
 * spacing 62.5 Hz; carrier offset 0.3 subcarrier; DC at the signal's total
 * power; 6 seeds of 50 frames, 1200 codewords per cell; 1024-QAM 8/9 at 45 dB
 * and 4096-QAM 9/10 at 52 dB): at fc = d/8 no codeword is lost with a constant
 * DC, a -6 dB step, or a 30 % drift at 0.2 Hz or at 0.02 Hz, except a -6 dB
 * step at 62.5 Hz with 1024-QAM (13 of 1200, the same at d/16 and d/4, so it
 * is the step itself). Losses start at d/4 (1 to 3 of 1200 with 4096-QAM) and
 * everything is lost at d/2. Below d/8 a moving DC is lost: at d/32, a 30 %
 * drift at 0.2 Hz loses 793 of 1200 (4096-QAM, 31.25 Hz), and at d/16 up to 48
 * of 1200 to a step. A tracker held still while the receiver is locked loses
 * 192 to 1113 of 1200 to a step or a drift, so the tracker always runs.
 */
constexpr double kIqDcCutoffPerNearestHz = 0.125;

/// The cutoff (Hz) of a pair with no carrier whose band contains 0 Hz: low
/// enough to leave a signal away from 0 Hz alone, high enough for the I/Q
/// balance estimator to see no DC.
constexpr double kIqDcDefaultCutoffHz = 2.0;

/// kIqDcCutoffPerNearestHz times `nearest_used_hz`; 0 when it is 0 or less.
double iqDcTrackerCutoffHz(double nearest_used_hz);

enum class RouteKind : uint8_t { Real, IQ };

/** One direction's route of one carrier. */
struct ChannelRoute {
    RouteKind kind = RouteKind::Real;
    uint16_t  ch   = 0;   ///< real: the channel; iq: the I channel
    uint16_t  ch_q = 1;   ///< iq: the Q channel; unused for real
};

/** "real(3)" or "iq(0,1)". */
std::string formatRoute(const ChannelRoute& r);

/** Parse the text form: "real(<n>)" or "iq(<n>,<n>)", lower case, no spaces,
 *  decimal channel numbers below routing::kMaxChannels. Returns false and a
 *  sentence in `why` ("\"%s\" is not a route; write real(<channel>) or
 *  iq(<I channel>,<Q channel>) with 0-based channel numbers.") otherwise.
 *  Never throws. */
bool parseRoute(const std::string& text, ChannelRoute& out, std::string& why);

struct CarrierRouting {
    bool         active = true;   ///< false: the carrier has no routes (not running)
    ChannelRoute tx;
    ChannelRoute rx;
};

struct PassThroughEntry {
    uint16_t capture_ch    = 0;
    uint16_t playback_ch   = 0;
    uint32_t delay_samples = 0;   ///< device samples
};

struct RoutingConfig {
    uint32_t device_rate_hz    = 0;
    uint16_t capture_channels  = 1;
    uint16_t playback_channels = 1;
    std::vector<CarrierRouting>   carriers;      ///< index = carrier index
    std::vector<PassThroughEntry> pass_through;
    /// Fixed digital gain on the carriers' receive inputs (ModemConfig::
    /// rx_gain_db). Pass-through taps the capture before it.
    float    capture_gain_db = 0.f;
    /// I/Q receive routes: the DC tracker's cutoff (Hz) for a pair none of
    /// whose carriers asks for one in iq_dc_cutoff_by_carrier, and the I/Q
    /// balance. 0 or less turns the tracker off for such a pair.
    double   iq_dc_cutoff_hz = kIqDcDefaultCutoffHz;
    /// Empty (every pair takes iq_dc_cutoff_hz) or one entry per carrier: the
    /// DC tracker cutoff in Hz that carrier asks for, 0 when it asks nothing.
    /// A pair uses the smallest positive entry among its carriers, else
    /// iq_dc_cutoff_hz. Set each entry from iqDcTrackerCutoffHz(nearest used
    /// subcarrier distance from 0 Hz).
    std::vector<double> iq_dc_cutoff_by_carrier;
    bool     iq_balance      = true;
};

/**
 * Empty when the routing can run; otherwise the first of these sentences
 * (numbers and routes filled in):
 *   - "The device rate must be above 0 Hz."
 *   - "The device must have between 1 and 32 capture channels and between 1
 *     and 32 playback channels (asked for %u and %u)."
 *   - "Carrier %zu's %s route %s names channel %u; the device has %u %s
 *     channels (0 to %u)."
 *   - "Carrier %zu's %s route %s uses one channel for both I and Q."
 *   - "Carrier %zu's transmit route is %s and its receive route is %s; both
 *     must be real or both I/Q."
 *   - "Playback channel %u carries an I/Q half of carrier %zu and also %s;
 *     a channel of an I/Q pair carries nothing else." (%s = "carrier %zu's
 *     real route", "a pass-through", or "the other half of another pair")
 *   - "Carriers %zu and %zu share channel %u but not the same I/Q pair."
 *     (two I/Q routes must use the same pair or disjoint pairs)
 *   - "Pass-through %zu names capture channel %u or playback channel %u,
 *     outside the device's channels."
 *   - "Playback channel %u is the target of two pass-through entries; one
 *     capture channel feeds one playback channel."
 *   - "Pass-through %zu asks for a delay of %u samples; at most %u are
 *     allowed."
 *   - "The I/Q DC tracker cutoffs name %zu carriers; the routing has %zu (give
 *     one entry per carrier or none)." and "Carrier %zu's I/Q DC tracker
 *     cutoff must be 0 or a positive number of Hz (asked for %g)."
 * Two carriers on different capture channels, a capture channel feeding a
 * carrier and a pass-through, and one capture channel feeding several
 * playback channels are allowed.
 */
std::string validateRouting(const RoutingConfig& cfg);

/** Per capture channel, since construction or resetStats(). */
struct CaptureChannelStats {
    float    peak = 0.f;            ///< largest |x| in the last capture() call
    uint64_t clipped_samples = 0;   ///< |x| >= routing::kCaptureClipLevel
    uint64_t samples = 0;
};

/** Per playback channel, since construction or resetStats(). */
struct PlaybackChannelStats {
    float    peak = 0.f;              ///< largest |x| in the last endPlayback() call
    float    peak_dbfs = -200.f;      ///< 20 log10(peak), -200 for silence
    uint64_t over_full_scale = 0;     ///< samples with |x| > 1.0 (written unchanged)
    bool     over_now = false;        ///< the last endPlayback() had one
    uint64_t samples = 0;
};

struct PassThroughStats {
    uint64_t underrun_samples = 0;  ///< zeros inserted because capture had not delivered
    uint64_t dropped_samples  = 0;  ///< capture beyond delay + one second, discarded
    size_t   fill = 0;              ///< samples waiting (delay_samples when in step)
};

/**
 * The routing layer for one device.
 *
 * Guarantees, measured by tests/routing_test.cpp:
 *   - rxReal(c) is the capture channel of carrier c's route times the
 *     capture gain; at 0 dB the samples are the captured ones bit for bit.
 *   - Pass-through, carriers off: the playback channel equals the capture
 *     channel delayed by delay_samples, bit for bit (memcmp, including -0.0,
 *     subnormals, values beyond full scale, and NaN payloads). This holds when
 *     each beginPlayback(frames) asks for no more frames than capture() has
 *     delivered in total since the start, less those already played, and the
 *     FIFO began with delay_samples zeros. The channel is copied, not summed
 *     with zero: nothing is added to it unless a carrier or a tone is.
 *   - Summing order is fixed: pass-through first, then add*() calls in the
 *     order they are made. The engine adds carriers in index order.
 *   - endPlayback() writes values beyond full scale unchanged and reports
 *     them; it never limits.
 *   - I/Q receive: DC removed by a seeded second-order DC tracker in double
 *     precision: s1 += a (x - s1), s2 += a (s1 - s2), output x - s2, with
 *     a = 1 - exp(-2 pi fc / fs), both states seeded with the mean of the
 *     pair's first capture block, the same on I and Q. Then the balance, which
 *     adapts unless frozen; while frozen its correction is constant bit for
 *     bit. The tracker is not frozen with the balance: it is linear and acts
 *     alike on I and Q, so it commutes with the balance's 2 x 2 correction, a
 *     DC step is followed whether the balance is held or not, and the balance
 *     estimator only ever sees the tracker's output.
 */
class Router {
public:
    /** Throws std::invalid_argument with validateRouting()'s sentence. */
    explicit Router(const RoutingConfig& cfg);
    ~Router();
    Router(Router&&) noexcept;
    Router& operator=(Router&&) noexcept;
    Router(const Router&) = delete;
    Router& operator=(const Router&) = delete;

    // ---- receive ----

    /** The capture of this tick: `frames` interleaved frames of
     *  capture_channels samples. Feeds the pass-through FIFOs, the clip
     *  detectors, and the per-carrier views. */
    void   capture(const float* interleaved, size_t frames);
    size_t captureFrames() const;     ///< frames of the last capture()

    /** Carrier `carrier`'s real receive input for the last capture(): frames
     *  samples, capture gain applied. Null when the route is I/Q or the
     *  carrier is not active. */
    const float*         rxReal(size_t carrier) const;
    /** Carrier `carrier`'s complex receive input (I/Q route): DC blocked and
     *  balanced. Null when the route is real or the carrier is not active. */
    const ComplexSample* rxIQ(size_t carrier) const;

    /** Freeze (true) or release the I/Q balance adaptation of the pair
     *  carrier `carrier` receives on. The pair stays frozen while any
     *  carrier on it holds a freeze. No effect on a real route. */
    void   freezeIqBalance(size_t carrier, bool frozen);

    // ---- transmit ----

    /** Start this tick's playback block: pass-through channels get their
     *  delayed capture, every other channel +0.0. `frames` frames leave
     *  every pass-through FIFO. With the defaults the block is those
     *  `frames` frames. `pass_skip` drops that many frames from the head of
     *  the pass-through (clamped to `frames`) and `pass_insert` puts that
     *  many zero frames ahead of it, so the pass-through is shifted by the
     *  two counts while the samples the carriers add (from frame 0 of the
     *  block) are not. Returns the block length, `frames - skip + insert`;
     *  add*() and endPlayback() work on that length. */
    size_t beginPlayback(size_t frames, size_t pass_skip = 0, size_t pass_insert = 0);
    /** Add a real IF carrier's device-rate samples to its transmit channel,
     *  from frame 0 of the block; n <= frames. Throws std::logic_error when
     *  the route is I/Q or n > frames. */
    void   addReal(size_t carrier, const float* x, size_t n);
    /** Add an I/Q carrier's samples: real parts to the I channel, imaginary
     *  parts to the Q channel. Throws std::logic_error as above. */
    void   addIQ(size_t carrier, const ComplexSample* x, size_t n);
    /** Add samples to a playback channel directly (calibration tone). */
    void   addToChannel(uint16_t playback_ch, const float* x, size_t n);
    /** Interleave the block into `interleaved_out` (frames x
     *  playback_channels floats) and update the full-scale report. Returns
     *  frames. */
    size_t endPlayback(float* interleaved_out);

    // ---- readouts ----
    const CaptureChannelStats&  captureStats(uint16_t ch) const;
    const PlaybackChannelStats& playbackStats(uint16_t ch) const;
    const PassThroughStats&     passThroughStats(size_t entry) const;
    /** True when any playback channel's last block went beyond full scale. */
    bool   overFullScale() const;
    void   resetStats();

    const RoutingConfig& config() const;
    /** The DC tracker cutoff (Hz) in force on the pair carrier `carrier`
     *  receives on; 0 for a real route, an inactive carrier, or a pair whose
     *  tracker is off. */
    double iqDcCutoffHz(size_t carrier) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/**
 * Software loopback between the playback and capture sides of one simulated
 * device: capture channel c receives playback channel source[c] (or zeros for
 * -1). An empty `source` is the identity for c < min(N, M) and zeros beyond.
 * `capture_interleaved` holds frames x capture_channels floats. Bit exact.
 * Throws std::invalid_argument when an entry is outside the playback
 * channels.
 */
void softwareLoopback(const float* playback_interleaved, uint16_t playback_channels,
                      float* capture_interleaved, uint16_t capture_channels,
                      size_t frames, const std::vector<int>& source);

// The three declarations below belong to the one-pole blocker's cutoff rule,
// which the DC tracker replaced and which the router no longer uses. They stay
// only until band_plan's iqDcBlockerProblem(plan, cutoff) and the engine's
// refusal (which calls it) are removed; then they go.

/**
 * [Obsolete, to be removed.] How far above the nearest used subcarrier the I/Q DC blocker's tail may be,
 * as a ratio of the tail's interference to the signal in that subcarrier: the
 * one-pole blocker removes DC and leaves behind, in each used subcarrier at
 * offset f from 0 Hz, previous-symbol energy at about (cutoff / f)^2 (its tail
 * lasts 1 / (2 pi cutoff), 32 ms at 5 Hz, several symbols). 1024-QAM 8/9 at
 * 45 dB Es/N0 on a carrier straddling 0 Hz loses no codeword with the tail
 * 20 dB down or better at the nearest used subcarrier, and loses some at
 * -18 dB and worse (measured through CarrierTx, the router, and CarrierRx;
 * routing_test, section iq_dc_carrier). Lower orders carry more error
 * correction and tolerate far more (256-QAM 3/4 at 35 dB loses nothing at a
 * 20 Hz cutoff with the nearest subcarrier 31.25 Hz away).
 */
constexpr double kIqDcTailMaxDb = -20.0;

/**
 * The largest I/Q DC blocker cutoff (Hz) that keeps the tail at the nearest
 * used subcarrier under kIqDcTailMaxDb: 0.1 times that subcarrier's distance
 * from 0 Hz. 0 when a used subcarrier sits at 0 Hz (any blocker cuts it). The
 * cyclic prefix does not enter: the tail is far longer than any prefix (32 ms
 * against 4 ms) and a longer prefix did not help in the measurement (FFT 256 at
 * 8 kHz, 1024-QAM 8/9, 5 Hz: 226 of 240 codewords at a 2 ms prefix, 211 at
 * 4 ms, 160 at 8 ms). `nearest_used_hz` is the distance from the tuned
 * frequency to the closest used subcarrier (the subcarrier spacing times the
 * smallest |index|, plus any offset of the carrier center).
 */
double iqDcBlockerMaxCutoffHz(double nearest_used_hz);

/**
 * Empty when `cutoff_hz` is safe for an I/Q carrier whose nearest used
 * subcarrier is `nearest_used_hz` from the tuned frequency (a cutoff of 0 or
 * below means the blocker is off: always safe); otherwise a sentence a user can
 * act on, naming the cutoff to use instead. The router does not know the
 * carrier's numerology, so the caller (the engine at start, or the band plan
 * through iqDcBlockerProblem(plan, cutoff)) asks this once per I/Q carrier
 * with the blocker on.
 */
std::string iqDcBlockerProblem(double cutoff_hz, double nearest_used_hz);

} // namespace gw
