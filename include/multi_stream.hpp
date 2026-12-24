/**
 * @file multi_stream.hpp
 * @brief Multi-stream audio coordinator (up to 8 simultaneous streams).
 *
 * The frame format already carries packets tagged with `stream_id` (0..7),
 * so the wire layer supports multi-stream natively. This module adds:
 *
 *   - One OpusEncoder per active TX stream
 *   - Per-stream bitrate, frame size, mono/stereo, application
 *   - One OpusDecoder per active RX stream (created on first packet seen)
 *   - Per-stream playback ring buffers
 *   - Stream enable/disable without tearing down others
 *
 * Total bandwidth per OFDM frame is divided among active streams:
 * allocateForFrame() turns the transport's real per-frame payload capacity
 * and frame duration into a bitrate budget and splits it across the enabled
 * streams in proportion to StreamConfig::weight. Without that call the
 * per-stream bitrates are whatever the user typed, they can oversubscribe
 * the frame, and the muxer can only drop what does not fit.
 *
 * Timing model. The on-air frame period is set by the modcod (codeword
 * length over bits per OFDM symbol) and is not a multiple of any Opus frame
 * duration, while the audio runs at exactly real time. So a frame carries
 * every Opus frame that became due while it was being built: zero, one, or
 * several packets per stream. The transmitter feeds each stream's input ring
 * with exactly one frame period of audio per frame it emits, and
 * encodeIntoFrames() encodes every complete Opus frame waiting there. A lost
 * frame therefore costs a frame period of audio, not one Opus frame, and the
 * receiver is told the lost duration (onFrameLostDuration) so concealment
 * keeps the decoded timeline at real time.
 */
#pragma once

#include "stereo_decoder.hpp"
#include "types.hpp"
#include "opus_codec.hpp"
#include "stereo_form.hpp"
#include <functional>
#include "frame.hpp"
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>
#include <cstring>
#include <algorithm>

namespace gw {

static constexpr size_t MAX_STREAMS = 8;

/** Rate every stream's decoders produce PCM at. The playback monitor, the
 *  per-stream recorders and the M/S recombination all run at this rate, and
 *  an Opus decoder can output any supported rate whatever rate the encoder
 *  ran at, so a stream configured for 16 kHz no longer plays three times too
 *  fast through a 48 kHz device. */
static constexpr uint32_t STREAM_PLAYBACK_RATE = 48000;

/** Per-stream audio source. Determines what fills the TX ring on each
 *  frame: a programmable test tone, system silence (digital zero), or the
 *  default microphone capture device routed via miniaudio. */
enum class StreamAudioSource : uint8_t {
    TestTone   = 0,   ///< Sine at `tone_freq_hz` (different per stream so streams are audibly distinguishable)
    Silence    = 1,   ///< Digital zero — useful for measuring noise floor without distraction
    Microphone = 2,   ///< Capture default mic; miniaudio writes into the per-stream input ring
    File       = 3,   ///< Read PCM from `file_path` (looped)
};

/** Per-stream configuration. */
struct StreamConfig {
    bool   enabled        = false;
    uint32_t bitrate_bps  = 32000;   ///< Total stream bitrate budget
                                     ///  (split internally into Mid/Side
                                     ///   when channels==2 + hier active).
    float  weight         = 1.f;     ///< Bandwidth share weight (relative)
    uint8_t channels      = 1;       ///< 1 = mono, 2 = stereo
    /// What the stream carries, as the stream panel offers it: VoIP selects
    /// voice content (SILK path, inband FEC on), Audio selects music
    /// content (CELT path, inband FEC off), LowDelay forces the restricted
    /// low-delay application on music content. See streamContentType().
    OpusApplication app   = OpusApplication::Audio;
    uint32_t frame_ms     = 20;      ///< Opus frame duration (2.5/5/10/20/40/60)
    uint32_t sample_rate  = 48000;
    char   name[32]       = {0};

    StreamAudioSource source = StreamAudioSource::TestTone;
    float    tone_freq_hz   = 1000.f;   ///< Used when source == TestTone
    float    tone_amplitude = 0.5f;
    char     file_path[256] = {0};      ///< Used when source == File

    /** Per-stream input device index. -1 = system default. When two
     *  streams use the same device, they share one open capture device (and
     *  one capture ring) inside the engine. Used only when source ==
     *  Microphone. */
    int      input_device   = -1;
    /** Name of that device as it was listed when it was chosen. The index
     *  is a position in one enumeration and names whatever card holds that
     *  position the next time the devices are listed; when this is set the
     *  engine opens the device BY NAME (the index only settles a name that
     *  several devices share) and reports it missing rather than opening
     *  another. Empty = the index alone. */
    // Sized to miniaudio's device-name limit (MA_MAX_DEVICE_NAME_LENGTH =
    // 255 bytes plus the terminator), so every enumerated name fits whole and
    // the exact-name match used to re-find the device cannot fail on length.
    char     input_device_name[256] = {0};

    /** Mid/Side bitrate split for stereo streams under hier mod.
     *  β = bits assigned to Mid as a fraction of total. Side gets (1−β).
     *  Default 0.62 — Mid carries main mono image (higher info density),
     *  Side carries stereo width (lower info density). Ignored for
     *  mono streams or when hier mod is off. */
    float    mid_side_split = 0.62f;

    /** Opus 1.5+ Deep REDundancy frame count. 0 = off (legacy Opus
     *  behavior — only OPUS_SET_INBAND_FEC's single-frame recovery).
     *  Values up to ~104 add neural-FEC for multi-frame recovery in
     *  exchange for bitrate. Pass-through to OpusConfig.dred_frames. */
    int      opus_dred_frames = 0;
};

/** Opus content type a stream's application selection stands for. The
 *  stream table stores the application (Audio / VoIP / LowDelay), which is
 *  what the stream panel edits; the codec wrapper now keys its whole
 *  protection choice on the content type (OpusContentType), so the mapping
 *  lives here in one place: VoIP is voice content, everything else is music
 *  content. LowDelay still reaches the encoder as its application, where it
 *  overrides the latency mode only. */
inline OpusContentType streamContentType(OpusApplication app) {
    return (app == OpusApplication::VoIP) ? OpusContentType::Voice
                                          : OpusContentType::Music;
}

/** Lock-free SPSC ring buffer for PCM audio (per-stream playback). */
class FloatRingBuffer {
public:
    explicit FloatRingBuffer(size_t capacity_samples) : buf_(capacity_samples + 1), cap_(capacity_samples + 1) {}

    size_t write(const float* in, size_t n) {
        size_t wp = wp_.load(std::memory_order_relaxed);
        size_t rp = rp_.load(std::memory_order_acquire);
        size_t avail = (cap_ - 1) - ((wp - rp + cap_) % cap_);
        size_t k = std::min(n, avail);
        for (size_t i = 0; i < k; ++i) {
            buf_[wp] = in[i];
            wp = (wp + 1) % cap_;
        }
        wp_.store(wp, std::memory_order_release);
        return k;
    }

    size_t read(float* out, size_t n) {
        size_t rp = rp_.load(std::memory_order_relaxed);
        size_t wp = wp_.load(std::memory_order_acquire);
        size_t avail = (wp - rp + cap_) % cap_;
        size_t k = std::min(n, avail);
        for (size_t i = 0; i < k; ++i) {
            out[i] = buf_[rp];
            rp = (rp + 1) % cap_;
        }
        rp_.store(rp, std::memory_order_release);
        return k;
    }

    size_t available() const {
        size_t rp = rp_.load(std::memory_order_acquire);
        size_t wp = wp_.load(std::memory_order_acquire);
        return (wp - rp + cap_) % cap_;
    }

    void clear() {
        rp_.store(0); wp_.store(0);
    }

    size_t capacity() const { return cap_ - 1; }

private:
    std::vector<float> buf_;
    size_t cap_;
    std::atomic<size_t> rp_{0};
    std::atomic<size_t> wp_{0};
};

/** What MultiStreamCoordinator::allocateForFrame() found. */
struct FrameAllocation {
    /// Worst-case packets one frame must carry: ceil(frame / F) per
    /// enabled stream (Mid; a Side frame carries at most as many).
    size_t packets_per_frame = 0;
    /// Average packets per second the plan expects (allocateForByteRate);
    /// 0 for allocateForFrame.
    double packets_per_second = 0.0;
    /// packets_per_frame exceeds MAX_PACKETS_PER_FRAME (the header's
    /// 4-bit packet count): the surplus is deferred every frame until
    /// it ages out, whatever the bitrates.
    bool   packet_limit = false;
    /// Some stream's byte share was below Opus's 6 kb/s floor; every
    /// stream was set to that floor.
    bool   bitrate_floor = false;
    bool   fits() const { return !packet_limit && !bitrate_floor; }
};

class MultiStreamCoordinator {
public:
    MultiStreamCoordinator() {
        for (size_t i = 0; i < MAX_STREAMS; ++i) {
            tx_input_[i]    = std::make_unique<FloatRingBuffer>(48000);
            rx_output_[i]   = std::make_unique<FloatRingBuffer>(96000);   // L, R frames
            side_output_[i] = std::make_unique<FloatRingBuffer>(48000);
        }
    }

    // -----------------------------------------------------------------
    // Configuration
    // -----------------------------------------------------------------

    /** Configure or enable/disable a stream. Re-creates the codecs on
     *  change. For stereo streams (channels=2), creates BOTH a Mid and a
     *  Side encoder (each mono, at split bitrates determined by
     *  `mid_side_split`); these feed the Mid (HP) and Side (LP)
     *  hierarchical-modulation layers respectively. For mono streams
     *  only the Mid encoder exists. */
    void configureStream(size_t id, const StreamConfig& cfg) {
        if (id >= MAX_STREAMS) return;
        std::lock_guard<std::mutex> lk(mtx_);
        cfg_[id] = cfg;
        // Reset prior state — handles disable, channel-count change,
        // bitrate change, etc.
        tx_mid_[id].reset();
        tx_side_[id].reset();
        tx_st_[id].reset();
        source_mono_s_[id] = 0.0;
        // The form of the last frame survives a new rate or setting, so that
        // the hysteresis holds across it.
        if (!cfg.enabled || cfg.channels != 2) form_[id] = StereoForm::Mono;
        rx_mid_[id].reset();
        rx_side_[id].reset();

        // Flush per-stream RX state on (re)configure. Without this, a live
        // reconfigure (channel-count or bitrate change) could leave the
        // Mid and Side rings at different fill levels — permanently
        // desyncing the L=Mid+Side / R=Mid−Side recombination — or carry a
        // stale lost-run counter into the new codec instance.
        lost_run_[id] = 0;
        lost_accum_[id] = 0.0;
        backlog_[id] = 0;
        dropped_packets_[id] = 0;
        latest_side_[id].clear();
        if (rx_output_[id])   rx_output_[id]->clear();
        if (side_output_[id]) side_output_[id]->clear();
        // Input left over from the previous configuration is laid out for
        // ITS channel count; read with a new count it would be
        // de-interleaved wrongly for the rest of the session.
        if (tx_input_[id])    tx_input_[id]->clear();

        if (!cfg.enabled) return;

        // Compute Mid / Side bitrates. Mono streams get the whole
        // bitrate on Mid; stereo streams split per `mid_side_split`.
        // A stereo stream needs at least 2×6000 = 12000 bps total so each
        // of the two mono encoders clears Opus's 6000 floor. Below that,
        // the independent [6000,510000] clamps would DOUBLE the real
        // encoder budget (e.g. 6000 total → 6000+6000 = 12000 actual),
        // overshooting the frame and tripping FrameBuilder's full-frame
        // `break` that halts every remaining stream. So fall back to mono
        // (Mid only, full rate) for such low-rate streams.
        mid_only_[id] = false;
        const bool stereo = (cfg.channels == 2) && (cfg.bitrate_bps >= 12000u);
        const float beta  = std::clamp(cfg.mid_side_split, 0.10f, 0.90f);
        uint32_t mid_bps  = stereo
            ? static_cast<uint32_t>(static_cast<float>(cfg.bitrate_bps) * beta)
            : cfg.bitrate_bps;
        uint32_t side_bps = stereo
            ? static_cast<uint32_t>(static_cast<float>(cfg.bitrate_bps)
                                     * (1.f - beta))
            : 0u;
        // Clamp to what one mono encoder accepts: 6000 (the planner's floor)
        // up to opusMaxBitrate(1) = 300000 b/s, libopus's own limit.
        auto clamp_bps = [](uint32_t b) {
            if (b < 6000u) return 6000u;
            // A mono encoder: libopus clamps anything above to this anyway,
            // and the size prediction must see the rate actually used.
            if (b > opusMaxBitrate(1)) return opusMaxBitrate(1);
            return b;
        };
        mid_bps  = clamp_bps(mid_bps);
        if (side_bps > 0) side_bps = clamp_bps(side_bps);

        // Both Mid and Side encoders run mono. Each carries a
        // mathematically distinct signal: Mid = (L+R)/2, Side = (L-R)/2.
        // Using two mono encoders is the SOTA layered-audio + UEP
        // pattern — Opus's internal joint-stereo coupling would NOT
        // give us the HP/LP separation we need for hier mod.
        OpusConfig mid_cfg{};
        mid_cfg.sample_rate = cfg.sample_rate;
        mid_cfg.channels    = 1;
        mid_cfg.bitrate     = mid_bps;
        mid_cfg.frame_ms    = static_cast<float>(cfg.frame_ms);
        // Content type decides the protection Opus can actually carry
        // (voice: SILK + inband FEC; music: CELT, FEC off); the application
        // field is consulted by the codec only for LowDelay.
        mid_cfg.content     = streamContentType(cfg.app);
        mid_cfg.application = cfg.app;
        mid_cfg.dred_frames = cfg.opus_dred_frames;
        // Constant bitrate. The transport is a fixed-capacity frame and
        // allocateForFrame() sizes each stream so its packets fit; under VBR a
        // transient overshoots that size and the packet is dropped at the
        // muxer (measured at about 0.5 % of packets with four streams sharing
        // a 95-byte frame). CBR packets are exactly the allocated size.
        mid_cfg.vbr         = false;
        // The decoder runs at the playback rate, not the stream's coding
        // rate: everything downstream of it is STREAM_PLAYBACK_RATE.
        OpusConfig mid_dec_cfg = mid_cfg;
        mid_dec_cfg.sample_rate = STREAM_PLAYBACK_RATE;
        try {
            tx_mid_[id] = std::make_unique<OpusAudioEncoder>(mid_cfg);
            rx_mid_[id] = std::make_unique<StereoDecoder>(mid_dec_cfg);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "[streams] stream %zu disabled: Opus codec "
                         "could not be created (%s)\n", id, e.what());
            tx_mid_[id].reset();
            rx_mid_[id].reset();
            cfg_[id].enabled = false;
            return;
        }
        // A stereo stream sent without a Side is coded by one two-channel
        // encoder, in stereo or as mono by the stream's rate, so that a
        // change between the two is made inside one codec.
        if (cfg.channels == 2) {
            OpusConfig st_cfg = mid_cfg;
            st_cfg.channels = 2;
            st_cfg.bitrate  = stereoEncoderBps(
                cfg.bitrate_bps,
                chooseStereoForm(mid_cfg.content == OpusContentType::Voice,
                                 mid_cfg.frame_ms, cfg.bitrate_bps, form_[id]));
            try {
                tx_st_[id] = std::make_unique<OpusAudioEncoder>(st_cfg);
            } catch (const std::exception& e) {
                std::fprintf(stderr, "[streams] stream %zu disabled: stereo Opus "
                             "encoder could not be created (%s)\n", id, e.what());
                tx_st_[id].reset();
                cfg_[id].enabled = false;
                return;
            }
        }
        if (stereo) {
            OpusConfig side_cfg = mid_cfg;
            side_cfg.bitrate = side_bps;
            OpusConfig side_dec_cfg = mid_dec_cfg;
            side_dec_cfg.bitrate = side_bps;
            try {
                tx_side_[id] = std::make_unique<OpusAudioEncoder>(side_cfg);
                rx_side_[id] = std::make_unique<OpusAudioDecoder>(side_dec_cfg);
            } catch (const std::exception& e) {
                std::fprintf(stderr, "[streams] stream %zu: Side codec could "
                             "not be created (%s); playing Mid only\n",
                             id, e.what());
                // Side failure isn't fatal — fall back to mono-only
                // (the user loses graceful-degradation benefit on this
                // stream but Mid still plays).
                tx_side_[id].reset();
                rx_side_[id].reset();
            }
        }
    }

    /** What a stereo stream puts on the air. */
    struct SendState {
        bool       stereo_stream = false;  ///< enabled, two channels
        StereoForm form          = StereoForm::Mono;
        uint32_t   bps           = 0;      ///< stream rate after packet headers
        uint32_t   needed_bps    = 0;      ///< rate at which it goes in stereo
        bool       source_mono   = false;  ///< left has equaled right for 5 s
    };
    static constexpr double SOURCE_MONO_SECONDS = 5.0;

    SendState sendState(size_t id) const {
        SendState s;
        if (id >= MAX_STREAMS) return s;
        std::lock_guard<std::mutex> lk(mtx_);
        if (!cfg_[id].enabled || !tx_st_[id]) return s;
        s.stereo_stream = true;
        s.bps           = cfg_[id].bitrate_bps;
        // The form of the next frame: the rate may have been planned anew
        // since the last one.
        s.form          = chooseStereoForm(
            streamContentType(cfg_[id].app) == OpusContentType::Voice,
            static_cast<float>(cfg_[id].frame_ms), s.bps, form_[id]);
        s.needed_bps    = stereoNeededBps(
            streamContentType(cfg_[id].app) == OpusContentType::Voice,
            static_cast<float>(cfg_[id].frame_ms));
        s.source_mono   = source_mono_s_[id] >= SOURCE_MONO_SECONDS - 1e-9;
        return s;
    }

    /** Test seam: every packet given to the link by encodeIntoPackets(), with
     *  the PCM its encoder was fed (interleaved, `channels` per frame). Called
     *  with the coordinator locked. */
    using EncoderTap = std::function<void(uint8_t stream, const float* pcm, size_t frames,
                                          unsigned channels, const uint8_t* packet,
                                          size_t bytes)>;
    void setEncoderTapForTest(EncoderTap tap) {
        std::lock_guard<std::mutex> lk(mtx_);
        tap_ = std::move(tap);
    }

    StreamConfig streamConfig(size_t id) const {
        if (id >= MAX_STREAMS) return {};
        std::lock_guard<std::mutex> lk(mtx_);
        return cfg_[id];
    }

    /** Active stream count. */
    size_t activeCount() const {
        std::lock_guard<std::mutex> lk(mtx_);
        size_t c = 0;
        for (auto& s : cfg_) if (s.enabled) ++c;
        return c;
    }

    // -----------------------------------------------------------------
    // TX path: encode all enabled streams into Mid + Side frames
    // -----------------------------------------------------------------

    /** Pull audio from input ring buffers, split stereo streams into
     *  Mid/Side, encode each, and add the resulting packets to two
     *  FrameBuilders.
     *
     *  @param mid_fb        Receives a packet per enabled stream
     *                       (Mid component for stereo, full audio for mono).
     *  @param side_fb       Receives a packet per ENABLED STEREO stream.
     *                       Pass nullptr (or unused) if hierarchical mod
     *                       is OFF — mono streams ride mid_fb only and
     *                       stereo streams degrade to Mid-only playback.
     *  @param hier_active   When false, only mid_fb is populated.
     *
     *  Every COMPLETE Opus frame waiting in a stream's input ring is encoded,
     *  so a frame longer than the Opus frame duration carries several
     *  packets of the same stream (in time order) and a shorter one
     *  sometimes carries none. Packets are taken round by round -- each
     *  stream's first packet, then each stream's second -- so a stream with
     *  a deep backlog cannot crowd the others out of a tight frame.
     *
     *  Streams are served in a rotating order, most-starved first, and a
     *  stream whose packet does not fit does NOT stop the scan. The old
     *  loop always started at id 0 and broke out on the first full frame,
     *  so with two default streams enabled (63 B each) against a 95 B
     *  frame, stream 0 went on air every frame and stream 1 never did --
     *  for the whole session. Ordering alone is not a capacity fix:
     *  allocateForFrame() is what makes the packets fit.
     *
     *  Side packets of a stream always form a PREFIX of its Mid packets in
     *  the frame (once one Side packet does not fit, the stream sends no
     *  further Side this frame), because the receiver pairs the k-th Side
     *  packet with the k-th Mid packet.
     *
     *  A packet the frame has no room for is DEFERRED, not dropped: the
     *  encoders run CBR, so a packet's size is known before encoding, and
     *  when it cannot fit its audio stays in the input ring for the next
     *  frame. Longer frames (the ones carrying a preamble) therefore push a
     *  packet into the following frame instead of losing it, and
     *  allocateForFrame() leaves the slack that absorbs it. The backlog is
     *  bounded: audio more than MAX_DEFER_FRAMES Opus frames behind is
     *  discarded and counted in droppedPackets(). */
    void encodeIntoFrames(FrameBuilder& mid_fb, FrameBuilder* side_fb,
                          bool hier_active) {
        const bool side_on = hier_active && side_fb != nullptr;
        encodeCore(
            [&mid_fb](size_t bytes) { return mid_fb.fits(bytes); },
            [&mid_fb](uint8_t id, const uint8_t* d, size_t n) {
                return mid_fb.addPacket(id, d, n);
            },
            [side_fb](uint8_t id, const uint8_t* d, size_t n) {
                return side_fb->addPacket(id, d, n);
            },
            side_on);
    }

    /** The same selection and rotation as encodeIntoFrames(), delivering whole
     *  packets to a sink instead of a FrameBuilder (Mid only, no Side).
     *  `fits(bytes)` says whether a CBR packet of `bytes` bytes (the Opus
     *  packet alone, without any framing) still has room; `add(stream, data,
     *  size)` takes one encoded packet and returns false when it cannot, in
     *  which case the packet is counted as dropped, as for a full
     *  FrameBuilder. The caller owns the framing and the byte budget. A
     *  stereo stream is coded here in Opus stereo when its rate allows
     *  (chooseStereoForm()), and as the mono mean of left and right when not. */
    template <class Fits, class Add>
    void encodeIntoPackets(Fits&& fits, Add&& add,
                           uint32_t stream_mask = 0xFFFFFFFFu) {
        encodeCore(std::forward<Fits>(fits), std::forward<Add>(add),
                   [](uint8_t, const uint8_t*, size_t) { return false; },
                   false, stream_mask, true);
    }

private:
    template <class Fits, class AddMid, class AddSide>
    void encodeCore(Fits&& fits, AddMid&& add_mid, AddSide&& add_side,
                    bool side_on, uint32_t stream_mask = 0xFFFFFFFFu,
                    bool stereo_packets = false) {
        std::lock_guard<std::mutex> lk(mtx_);

        // Service order for this frame: start at the rotating cursor, then
        // move the streams that missed the most recent frames to the front.
        // The cursor alone would still let one stream that never quite fits
        // trail a run of smaller ones; the backlog count alone would freeze
        // the order whenever every stream is even.
        std::array<uint8_t, MAX_STREAMS> order{};
        for (size_t i = 0; i < MAX_STREAMS; ++i)
            order[i] = static_cast<uint8_t>((rr_start_ + i) % MAX_STREAMS);
        std::stable_sort(order.begin(), order.end(),
                         [this](uint8_t a, uint8_t b) {
                             return backlog_[a] > backlog_[b];
                         });
        rr_start_ = static_cast<uint8_t>((rr_start_ + 1) % MAX_STREAMS);

        std::array<bool, MAX_STREAMS> served{};
        std::array<bool, MAX_STREAMS> dropped{};
        std::array<bool, MAX_STREAMS> deferred{};
        std::array<bool, MAX_STREAMS> side_blocked{};
        bool progress = true;
        while (progress) {
            progress = false;
            for (uint8_t id : order) {
                if (!((stream_mask >> id) & 1u)) continue;
                if (!cfg_[id].enabled || !tx_mid_[id] || deferred[id]) continue;
                const bool stereo = (cfg_[id].channels == 2);
                const size_t frame_samples = tx_mid_[id]->config().frameSamples();
                // Input ring layout: interleaved L,R for stereo, mono samples
                // for mono. Required input count = frame_samples × channels.
                const size_t needed = frame_samples * cfg_[id].channels;
                if (tx_input_[id]->available() < needed) continue;
                // A CBR packet's size is fixed by the bitrate and frame
                // duration (opusCbrPacketBytes mirrors libopus's integer
                // arithmetic; DTX only ever makes a silent packet smaller),
                // so the fit is known before the audio is spent on an encode.
                // A change between stereo and mono is made here, between two
                // Opus frames.
                const bool own_stereo = stereo && stereo_packets && tx_st_[id];
                OpusAudioEncoder* enc = tx_mid_[id].get();
                StereoForm form = StereoForm::Mono;
                if (own_stereo) {
                    enc = tx_st_[id].get();
                    form = chooseStereoForm(
                        enc->config().content == OpusContentType::Voice,
                        enc->config().frame_ms, cfg_[id].bitrate_bps, form_[id]);
                    const uint32_t want = stereoEncoderBps(cfg_[id].bitrate_bps, form);
                    if (enc->config().bitrate != want) enc->setBitrate(want);
                }
                if (!fits(cbrPacketBytes(*enc))) {
                    deferred[id] = true;
                    continue;
                }
                progress = true;

                scratch_.resize(needed);
                tx_input_[id]->read(scratch_.data(), needed);

                // Split stereo into Mid/Side. Mono streams pass through to
                // mid_pcm_ directly.
                mid_pcm_.resize(frame_samples);
                if (stereo) {
                    bool same = true, silent = true;
                    for (size_t i = 0; i < frame_samples; ++i) {
                        same   = same && scratch_[2 * i] == scratch_[2 * i + 1];
                        silent = silent && scratch_[2 * i] == 0.f && scratch_[2 * i + 1] == 0.f;
                    }
                    // Digital silence says nothing about the source.
                    if (!same) source_mono_s_[id] = 0.0;
                    else if (!silent)
                        source_mono_s_[id] += static_cast<double>(cfg_[id].frame_ms) / 1000.0;
                    side_pcm_.resize(frame_samples);
                    for (size_t i = 0; i < frame_samples; ++i) {
                        float L = scratch_[2 * i + 0];
                        float R = scratch_[2 * i + 1];
                        mid_pcm_[i]  = 0.5f * (L + R);
                        side_pcm_[i] = 0.5f * (L - R);
                    }
                } else {
                    std::memcpy(mid_pcm_.data(), scratch_.data(),
                                frame_samples * sizeof(float));
                }

                // A two-channel encoder takes two channels: the source, or
                // the mean on both sides for a packet that is sent as mono.
                const float* pcm = mid_pcm_.data();
                if (own_stereo) {
                    if (form == StereoForm::Mono) {
                        for (size_t i = 0; i < frame_samples; ++i)
                            scratch_[2 * i] = scratch_[2 * i + 1] = mid_pcm_[i];
                    }
                    enc->forceChannels(form == StereoForm::OpusStereo ? 2 : 1);
                    form_[id] = form;
                    pcm = scratch_.data();
                }

                // Encode Mid → mid_fb (always)
                ByteVec mid_pkt;
                if (!enc->encode(pcm, mid_pkt)) continue;
                if (tap_ && stereo_packets)
                    tap_(id, pcm, frame_samples, enc->config().channels,
                         mid_pkt.data(), mid_pkt.size());
                if (!add_mid(id, mid_pkt.data(), mid_pkt.size())) {
                    // No room for THIS packet. Keep scanning -- a later
                    // stream's packet may still fit in what is left -- and
                    // put this stream at the head of the queue next frame.
                    // The encoded packet is lost (real-time audio is not
                    // worth delaying), so count it: silent starvation is
                    // what made the original defect invisible.
                    dropped[id] = true;
                    ++dropped_packets_[id];
                    // A Side packet sent now would pair with the wrong Mid.
                    side_blocked[id] = true;
                    continue;
                }
                served[id] = true;

                // Encode Side → side_fb (only stereo streams under hier mod)
                if (stereo && side_on && tx_side_[id] &&
                    !side_blocked[id]) {
                    ByteVec side_pkt;
                    if (!tx_side_[id]->encode(side_pcm_.data(), side_pkt) ||
                        !add_side(id, side_pkt.data(), side_pkt.size())) {
                        // Side frame full: this stream carries no further
                        // Side this frame. The RX plays the Mid packets that
                        // have no partner with a synthesized Side.
                        side_blocked[id] = true;
                    }
                }
            }
        }
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            // Another carrier's streams are that carrier's to trim.
            if (!((stream_mask >> id) & 1u)) continue;
            if (dropped[id] || deferred[id]) {
                if (backlog_[id] < MAX_BACKLOG) ++backlog_[id];
            } else if (served[id]) {
                backlog_[id] = 0;
            }
            // Bound the deferred audio: a transport that cannot keep up must
            // not turn into seconds of latency. Whole Opus frames beyond the
            // limit are discarded oldest first and counted as dropped.
            if (!cfg_[id].enabled || !tx_mid_[id]) continue;
            const size_t needed = tx_mid_[id]->config().frameSamples() *
                                  cfg_[id].channels;
            const size_t keep = needed * MAX_DEFER_FRAMES;
            const size_t avail = tx_input_[id]->available();
            if (needed == 0 || avail <= keep) continue;
            const size_t excess_frames = (avail - keep + needed - 1) / needed;
            scratch_.resize(needed);
            for (size_t k = 0; k < excess_frames; ++k)
                tx_input_[id]->read(scratch_.data(), needed);
            dropped_packets_[id] += excess_frames;
        }
    }

public:
    /** Bytes a CBR Opus packet from `enc` occupies. */
    static size_t cbrPacketBytes(const OpusAudioEncoder& enc) {
        return opusCbrPacketBytes(enc.config());
    }

    /** Backward-compat single-frame encoder. Encodes all streams as
     *  Mid only (no Side) into one FrameBuilder. Used when hier mod is
     *  OFF — stereo streams play as mono. */
    void encodeIntoFrame(FrameBuilder& fb) {
        encodeIntoFrames(fb, nullptr, /*hier_active=*/false);
    }

    /** Push raw PCM into a stream's TX input buffer. Returns samples
     *  accepted. PCM is interleaved L,R for stereo (channels=2) or mono
     *  samples for mono streams. The caller must respect the stream's
     *  configured channel count. */
    size_t pushTX(size_t id, const float* pcm, size_t n_samples) {
        if (id >= MAX_STREAMS) return 0;
        return tx_input_[id]->write(pcm, n_samples);
    }

    // -----------------------------------------------------------------
    // RX path: decode incoming packets, route to per-stream output rings
    // -----------------------------------------------------------------

    /** Dispatch Mid and Side frame packets to per-stream decoders.
     *  For each stream's Mid packet, decode to mid_pcm. For each
     *  matching Side packet, decode to side_pcm. Recombine to
     *  effective playback PCM and write to the stream's output ring.
     *
     *  Side packet may be missing because:
     *    - The stream is mono (channels=1) — no Side ever transmitted.
     *    - Side frame decode failed at the engine level.
     *    - Specific stream's Side packet was lost (frame full).
     *
     *  When Side is missing, the caller (engine) may pass a
     *  reconstructor function that synthesizes a plausible Side from
     *  the decoded Mid. The output is then L = Mid + Side_synth and
     *  R = Mid − Side_synth — graceful stereo recovery.
     *
     *  The output ring carries Mid PCM and the Side ring the matching Side
     *  PCM (or silence), sample-locked, at STREAM_PLAYBACK_RATE; the engine's
     *  drain recombines them into left and right.
     *
     *  A frame may carry several packets of one stream (see the timing model
     *  in the file header). They are decoded in order, and the k-th Side
     *  packet of a stream pairs with its k-th Mid packet. A CRC-good frame
     *  that carries no packet for a stream lost nothing for it: the frame
     *  was simply shorter than that stream's Opus frame. Losses are reported
     *  separately (onFrameLostDuration), and a frame that failed its CRC is
     *  counted as one lost Opus frame per stream, for callers that know no
     *  better. */
    void onParsedFrames(const ParsedFrame& mid_frame,
                        const ParsedFrame* side_frame_opt) {
        std::lock_guard<std::mutex> lk(mtx_);
        if (!mid_frame.crc_ok) {
            addLostFramesLocked(1.0, /*in_opus_frames=*/true);
            return;
        }

        // Per-stream Side packets in frame order, for k-th/k-th pairing.
        for (auto& v : side_pkts_) v.clear();
        if (side_frame_opt && side_frame_opt->crc_ok) {
            for (const auto& pkt : side_frame_opt->packets) {
                if (pkt.stream_id < MAX_STREAMS) {
                    side_pkts_[pkt.stream_id].push_back(&pkt);
                }
            }
        }
        std::array<size_t, MAX_STREAMS> mid_index{};

        // Write `n` samples of silence to a stream's Side ring, keeping it
        // sample-locked to the Mid ring. Used whenever a stereo stream
        // produces Mid output but the transmitted Side is absent (no Side
        // packet, Side decode failed, or FEC-recovered Mid frame). The
        // engine's drain crossfades to a synthesized Side via the LP-LLR
        // confidence weight in those cases, so these silence samples carry
        // weight 0 — their only job is to keep the two rings aligned so the
        // L=Mid+Side / R=Mid−Side recombination never drifts.
        auto writeSilenceSide = [&](size_t id, size_t n) {
            if (n == 0 || !side_output_[id]) return;
            std::vector<float> zeros(n, 0.f);
            side_output_[id]->write(zeros.data(), n);
        };

        for (const auto& pkt : mid_frame.packets) {
            if (pkt.stream_id >= MAX_STREAMS) continue;
            const size_t id = pkt.stream_id;
            auto& mid_dec = rx_mid_[id];
            // Every stream that arrives is heard, whether or not this station
            // has it enabled in its own table.
            if (!mid_dec && !hearLocked(id)) continue;
            const bool stereo = (cfg_[id].channels == 2) &&
                                rx_side_[id] && side_output_[id];
            const size_t side_k = mid_index[id]++;

            // Loss recovery on Mid for the run of previously-lost Opus
            // frames, before the first packet that follows the loss. DRED
            // (Opus 1.5+) reconstructs the burst from this packet's
            // neural-FEC data; otherwise inband FEC recovers the most recent
            // frame and PLC covers the older ones. Recovered frames have no
            // Side packet, so the Side ring is kept locked with matching
            // silence.
            if (lost_run_[id] > 0) {
                const int lost = lost_run_[id];
                int remaining = lost;
                if (mid_dec->dredAvailable()) {
                    dred_buf_.clear();
                    // decodeFromDRED() returns the number of lost frames it
                    // FILLED -- DRED where the packet's redundancy reaches,
                    // PLC inside the call for anything older -- which is
                    // either 0 (it did not touch the decoder) or `lost`.
                    // Only frames it did NOT fill are concealed below; the
                    // old reading of the value as a DRED-only count ran the
                    // decoder through an already-concealed gap a second time.
                    const size_t filled = mid_dec->decodeFromDRED(
                        pkt.data.data(), pkt.data.size(), lost, dred_buf_);
                    if (filled > 0 && !dred_buf_.empty()) {
                        rx_output_[id]->write(dred_buf_.data(), dred_buf_.size());
                        if (stereo) writeSilenceSide(id, dred_buf_.size() / 2);
                        dred_frames_[id] += mid_dec->lastDredFrames();
                        remaining = (filled >= static_cast<size_t>(lost))
                            ? 0 : lost - static_cast<int>(filled);
                    }
                }
                if (remaining > 0) {
                    // PLC the older frames first so the output stays
                    // time-locked to real time, then pull the newest lost
                    // frame out of this packet's inband FEC copy.
                    for (int k = 0; k < remaining - 1; ++k) {
                        decode_buf_.clear();
                        if (mid_dec->decodePLC(decode_buf_) > 0) {
                            rx_output_[id]->write(decode_buf_.data(),
                                                  decode_buf_.size());
                            if (stereo) writeSilenceSide(id, decode_buf_.size() / 2);
                        }
                    }
                    decode_buf_.clear();
                    if (mid_dec->decodeFromFEC(pkt.data.data(), pkt.data.size(),
                                               decode_buf_) > 0) {
                        rx_output_[id]->write(decode_buf_.data(),
                                              decode_buf_.size());
                        if (stereo) writeSilenceSide(id, decode_buf_.size() / 2);
                    }
                }
                lost_run_[id] = 0;
            }

            decode_buf_.clear();
            const size_t mid_n = mid_dec->decode(pkt.data.data(), pkt.data.size(),
                                                 decode_buf_);
            if (mid_n == 0) continue;
            rx_output_[id]->write(decode_buf_.data(), decode_buf_.size());
            const size_t mid_written = decode_buf_.size() / 2;

            // Stereo: write exactly one matching Side run for this Mid
            // packet — its paired transmitted Side if present and valid,
            // else silence — so the rings stay frame-locked unconditionally.
            if (stereo) {
                bool wrote_side = false;
                if (side_k < side_pkts_[id].size()) {
                    const auto* spkt = side_pkts_[id][side_k];
                    side_decode_buf_.clear();
                    const size_t side_n = rx_side_[id]->decode(
                        spkt->data.data(), spkt->data.size(), side_decode_buf_);
                    if (side_n > 0 && !side_decode_buf_.empty()) {
                        latest_side_[id] = side_decode_buf_;
                        // Match Mid length exactly (Opus Mid/Side share the
                        // frame size; guard defensively anyway).
                        side_decode_buf_.resize(mid_written, 0.f);
                        side_output_[id]->write(side_decode_buf_.data(),
                                                side_decode_buf_.size());
                        wrote_side = true;
                    }
                }
                if (!wrote_side) {
                    latest_side_[id].clear();
                    writeSilenceSide(id, mid_written);
                }
            }
        }
    }

    /** Backward-compat single-frame dispatch — no Side info, used when
     *  hier mod is OFF. Calls onParsedFrames with nullptr for side. */
    void onParsedFrame(const ParsedFrame& frame) {
        onParsedFrames(frame, nullptr);
    }

    /** Access the most-recently-decoded Side PCM for a stereo stream.
     *  Empty if the stream is mono, Side is missing this frame, or
     *  decode failed. Used by the engine to feed recorders or future
     *  stereo output channels. */
    std::vector<float> latestSide(size_t id) const {
        if (id >= MAX_STREAMS) return {};
        std::lock_guard<std::mutex> lk(mtx_);
        return latest_side_[id];
    }

    /** Signal that ONE OPUS FRAME per stream was lost. Extends each stream's
     *  lost-run so the next received Mid packet attempts DRED (multi-frame)
     *  or inband-FEC (single-frame) recovery. A transport that knows how
     *  much audio a lost frame carried should call onFrameLostDuration(). */
    void onFrameLost() {
        std::lock_guard<std::mutex> lk(mtx_);
        addLostFramesLocked(1.0, /*in_opus_frames=*/true);
    }

    /** Signal that a transport frame carrying `seconds` of audio per stream
     *  was lost. Each stream's lost-run grows by that duration in ITS Opus
     *  frames, with the fraction carried to the next loss, so a burst of
     *  lost frames is concealed with as much audio as was really lost and
     *  the decoded timeline stays at real time whatever the frame period is
     *  relative to the Opus frame duration. */
    void onFrameLostDuration(double seconds,
                             uint32_t stream_mask = 0xFFFFFFFFu) {
        if (!(seconds > 0.0)) return;
        std::lock_guard<std::mutex> lk(mtx_);
        addLostFramesLocked(seconds, /*in_opus_frames=*/false, stream_mask);
    }

    /** The loss protection each stream's encoder is really embedding
     *  ("Inband FEC", "DRED", "Inband FEC + DRED" or "PLC only"), queried
     *  from the encoder rather than from what was requested. Empty for a
     *  disabled stream. */
    std::string protectionName(size_t id) const {
        if (id >= MAX_STREAMS) return {};
        std::lock_guard<std::mutex> lk(mtx_);
        if (!cfg_[id].enabled || !tx_mid_[id]) return {};
        return tx_mid_[id]->protectionName();
    }

    /** Lost frames reconstructed from DRED data for this stream so far. */
    uint64_t dredRecoveredFrames(size_t id) const {
        if (id >= MAX_STREAMS) return 0;
        std::lock_guard<std::mutex> lk(mtx_);
        return dred_frames_[id];
    }

    /** Pull decoded PCM out of a stream's playback ring. */
    size_t pullRX(size_t id, float* pcm, size_t max_samples) {
        std::array<float, 1024> lr{};
        size_t done = 0;
        while (done < max_samples) {
            const size_t got = pullRXFrames(id, lr.data(), std::min(max_samples - done, lr.size() / 2));
            if (got == 0) break;
            for (size_t i = 0; i < got; ++i) pcm[done + i] = 0.5f * (lr[2 * i] + lr[2 * i + 1]);
            done += got;
        }
        return done;
    }

    /** Decoded audio of one stream as interleaved L, R. Returns frames. A mono
     *  stream has L = R; pullRX() gives (L+R)/2. */
    size_t pullRXFrames(size_t id, float* lr, size_t max_frames) {
        if (id >= MAX_STREAMS) return 0;
        const size_t n = std::min(max_frames, rx_output_[id]->available() / 2);
        return n ? rx_output_[id]->read(lr, n * 2) / 2 : 0;
    }

    /** Frames waiting for pullRXFrames(), or samples for pullRX(). */
    size_t rxAvailable(size_t id) const {
        if (id >= MAX_STREAMS) return 0;
        return rx_output_[id]->available() / 2;
    }

    /** True while the last second of the stream's packets was two-channel. */
    bool rxStereo(size_t id) const {
        if (id >= MAX_STREAMS) return false;
        std::lock_guard<std::mutex> lk(mtx_);
        return rx_mid_[id] && rx_mid_[id]->stereo();
    }

    /** Pull decoded Side PCM for a stereo stream. Returns 0 for mono
     *  streams (which never produce Side) and when no Side has been
     *  decoded since the last drain. The engine's drain stage pairs
     *  this with `pullRX(id)` to recombine L = Mid + Side / R =
     *  Mid − Side per stream. */
    size_t pullSideRX(size_t id, float* pcm, size_t max_samples) {
        if (id >= MAX_STREAMS || !side_output_[id]) return 0;
        return side_output_[id]->read(pcm, max_samples);
    }

    /** Number of decoded Side samples buffered for a stream. */
    size_t sideRxAvailable(size_t id) const {
        if (id >= MAX_STREAMS || !side_output_[id]) return 0;
        return side_output_[id]->available();
    }

    // -----------------------------------------------------------------
    // Bitrate budget allocation
    // -----------------------------------------------------------------


    /** Fit the enabled streams into a frame of `frame_payload_bytes` that
     *  goes on air every `frame_seconds`, in the timing model of the file
     *  header: a stream with Opus frame duration F puts up to
     *  ceil(frame_seconds / F) packets into one frame, each with its own
     *  PACKET_HEADER_BYTES. The frame must hold that worst case, so the
     *  per-frame bytes left after every stream's worst-case headers are
     *  split by weight and each stream's share is spread over its
     *  worst-case packet count. Encoders run CBR, so the sizes hold. A
     *  frame also carries at most MAX_PACKETS_PER_FRAME packets, so the
     *  worst-case packet count must fit that too (short Opus frames and
     *  several streams exceed it long before they exceed the bytes).
     *
     *  @return false when the streams do not fit: some enabled stream would
     *          get less than Opus's 6000 bps floor (every enabled stream is
     *          then set to that floor — the least the frame can be asked to
     *          carry), or the frame cannot carry the packets they need. The
     *          caller must tell the user that audio will be lost until a
     *          stream is disabled, longer Opus frames are used, or a
     *          stronger modcod is chosen; `detail` says which. */
    bool allocateForFrame(size_t frame_payload_bytes, double frame_seconds,
                          FrameAllocation* detail = nullptr,
                          size_t packet_header_bytes = PACKET_HEADER_BYTES,
                          size_t max_packets_per_frame = MAX_PACKETS_PER_FRAME) {
        std::lock_guard<std::mutex> lk(mtx_);
        FrameAllocation local;
        FrameAllocation& fa = detail ? *detail : local;
        fa = FrameAllocation{};
        if (!(frame_seconds > 0.0)) return true;
        std::array<size_t, MAX_STREAMS> ppf{};
        float  total_weight = 0.f;
        size_t hdr = 0;
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (!cfg_[id].enabled || cfg_[id].frame_ms == 0) continue;
            const double f_s = static_cast<double>(cfg_[id].frame_ms) / 1000.0;
            ppf[id] = static_cast<size_t>(std::ceil(frame_seconds / f_s - 1e-9));
            if (ppf[id] == 0) ppf[id] = 1;
            hdr += packet_header_bytes * ppf[id];
            fa.packets_per_frame += ppf[id];
            total_weight += std::max(0.f, cfg_[id].weight);
        }
        fa.packet_limit = max_packets_per_frame != 0 &&
                         fa.packets_per_frame > max_packets_per_frame;
        if (total_weight <= 0.f) return fa.fits();
        auto floorAll = [&]() {
            for (size_t id = 0; id < MAX_STREAMS; ++id) {
                if (ppf[id] != 0) applyBitrateLocked(id, 6000u);
            }
            fa.bitrate_floor = true;
            return false;
        };
        if (frame_payload_bytes <= hdr) return floorAll();
        const double usable = static_cast<double>(frame_payload_bytes - hdr);
        std::array<uint32_t, MAX_STREAMS> bps{};
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (ppf[id] == 0) continue;
            const double share = usable * static_cast<double>(
                std::max(0.f, cfg_[id].weight) / total_weight);
            // Whole bytes per packet, and the largest bitrate whose CBR
            // packet is at most that long by libopus's own arithmetic
            // (opusCbrBitrateForBytes). Rounding bytes x 8 / duration to the
            // nearest b/s can land one byte over the share at 60 ms, and then
            // one planned packet per frame never fits.
            const size_t pkt_bytes = static_cast<size_t>(
                std::floor(share / static_cast<double>(ppf[id])));
            const uint32_t b = opusCbrBitrateForBytes(
                pkt_bytes, cfg_[id].sample_rate, static_cast<float>(cfg_[id].frame_ms));
            if (b < 6000u) return floorAll();
            // Each stream is encoded by mono Mid (and Side) encoders, which
            // libopus caps at opusMaxBitrate(1); for stereo the Mid share is
            // beta x bps, so the stream total can be at most cap / beta.
            const float beta = (cfg_[id].channels == 2)
                ? std::clamp(cfg_[id].mid_side_split, 0.10f, 0.90f) : 1.f;
            const uint32_t stream_cap = static_cast<uint32_t>(
                static_cast<float>(opusMaxBitrate(1)) / beta);
            bps[id] = std::min(b, stream_cap);
        }
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (ppf[id] != 0) applyBitrateLocked(id, bps[id]);
        }
        // Over the packet limit the byte plan above still sizes each packet
        // to its share, so the packets that do go out fit; the verdict says
        // that not all of them can.
        return fa.fits();
    }

    /** Fit the enabled streams in `stream_mask` into a link that carries
     *  `payload_bytes_per_second` of packet bytes (headers included) as a
     *  byte stream: a packet may continue in the next frame (LinkPacketizer),
     *  so only the average rate matters. A stream with Opus frame duration F
     *  costs (packet + packet_header_bytes) / F bytes per second. The rate
     *  left after every stream's headers is split by weight; each stream gets
     *  the largest CBR bitrate whose packet fits its share times F.
     *
     *  A stream whose weighted share is below Opus's 6000 bps minimum gets
     *  the minimum, and what that costs is taken out of the rate before the
     *  other streams split the rest by weight (repeated until no further
     *  stream falls below the minimum). Only when the minimums of the
     *  starved streams do not fit the usable rate is the plan refused.
     *
     *  `side_sent` says whether a stereo stream's Side packets are sent. When
     *  they are not (the link layer carries Mid only), a stereo stream is
     *  planned as mono: its whole share goes to the Mid encoder.
     *  @return false when the minimums do not fit (every stream in the mask
     *          is then set to 6000 and detail->bitrate_floor is set): the
     *          average does not fit. */
    bool allocateForByteRate(double payload_bytes_per_second,
                             size_t packet_header_bytes,
                             uint32_t stream_mask,
                             FrameAllocation* detail = nullptr,
                             bool side_sent = true) {
        std::lock_guard<std::mutex> lk(mtx_);
        FrameAllocation local;
        FrameAllocation& fa = detail ? *detail : local;
        fa = FrameAllocation{};
        std::array<bool, MAX_STREAMS> in{};
        float  total_weight = 0.f;
        double hdr_rate = 0.0;
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (!((stream_mask >> id) & 1u)) continue;
            if (!cfg_[id].enabled || cfg_[id].frame_ms == 0) continue;
            const double f_s = static_cast<double>(cfg_[id].frame_ms) / 1000.0;
            in[id] = true;
            hdr_rate += static_cast<double>(packet_header_bytes) / f_s;
            fa.packets_per_second += 1.0 / f_s;
            total_weight += std::max(0.f, cfg_[id].weight);
        }
        if (total_weight <= 0.f) return true;
        auto floorAll = [&]() {
            for (size_t id = 0; id < MAX_STREAMS; ++id) {
                if (in[id]) applyBitrateLocked(id, 6000u, !side_sent);
            }
            fa.bitrate_floor = true;
            return false;
        };
        const double usable = payload_bytes_per_second - hdr_rate;
        if (usable <= 0.0) return floorAll();

        // What a stream held at the 6000 bps minimum costs, in packet bytes
        // per second (headers not included; they are in hdr_rate).
        std::array<double, MAX_STREAMS> floor_rate{};
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (!in[id]) continue;
            const double f_s = static_cast<double>(cfg_[id].frame_ms) / 1000.0;
            floor_rate[id] = static_cast<double>(opusCbrPacketBytes(
                6000u, cfg_[id].sample_rate, static_cast<float>(cfg_[id].frame_ms), 1)) / f_s;
        }

        std::array<uint32_t, MAX_STREAMS> bps{};
        std::array<bool, MAX_STREAMS> starved{};
        for (size_t pass = 0; pass <= MAX_STREAMS; ++pass) {
            double remaining = usable;
            float  weight_left = 0.f;
            for (size_t id = 0; id < MAX_STREAMS; ++id) {
                if (!in[id]) continue;
                if (starved[id]) remaining -= floor_rate[id];
                else weight_left += std::max(0.f, cfg_[id].weight);
            }
            if (remaining < 0.0) return floorAll();   // the minimums alone do not fit
            bool changed = false;
            for (size_t id = 0; id < MAX_STREAMS; ++id) {
                if (!in[id] || starved[id]) continue;
                const double f_s = static_cast<double>(cfg_[id].frame_ms) / 1000.0;
                const double share = (weight_left > 0.f)
                    ? remaining * static_cast<double>(
                          std::max(0.f, cfg_[id].weight) / weight_left)
                    : 0.0;
                // Whole bytes per packet, and the largest bitrate whose CBR
                // packet is at most that long by libopus's own arithmetic.
                const size_t pkt_bytes = static_cast<size_t>(std::floor(share * f_s));
                const uint32_t b = opusCbrBitrateForBytes(
                    pkt_bytes, cfg_[id].sample_rate, static_cast<float>(cfg_[id].frame_ms));
                if (b < 6000u) {
                    starved[id] = true;
                    changed = true;
                    continue;
                }
                // The stereo cap of allocateForFrame: mono Mid and Side
                // encoders are capped by libopus at opusMaxBitrate(1). With
                // no Side sent the stream is mono.
                const float beta = (cfg_[id].channels == 2 && side_sent)
                    ? std::clamp(cfg_[id].mid_side_split, 0.10f, 0.90f) : 1.f;
                const uint32_t stream_cap = static_cast<uint32_t>(
                    static_cast<float>(opusMaxBitrate(1)) / beta);
                bps[id] = std::min(b, stream_cap);
            }
            if (!changed) break;
        }
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (!in[id]) continue;
            applyBitrateLocked(id, starved[id] ? 6000u : bps[id], !side_sent);
        }
        return true;
    }

    /** Consecutive frames this stream has missed because its packet did not
     *  fit. Streams with the largest backlog are served first. */
    uint32_t backlog(size_t id) const {
        if (id >= MAX_STREAMS) return 0;
        std::lock_guard<std::mutex> lk(mtx_);
        return backlog_[id];
    }

    /** Opus frames of audio discarded for this stream: an encoded packet the
     *  frame turned out to have no room for, or audio that waited more than
     *  MAX_DEFER_FRAMES Opus frames for room. Nonzero means the streams are
     *  oversubscribing the transport -- call allocateForFrame() with the real
     *  frame capacity and frame duration. */
    uint64_t droppedPackets(size_t id) const {
        if (id >= MAX_STREAMS) return 0;
        std::lock_guard<std::mutex> lk(mtx_);
        return dropped_packets_[id];
    }

    /** Distribute a total bps budget proportionally across enabled streams
     *  using their configured weights. Updates the per-stream bitrates and
     *  retunes the live encoders. It knows nothing about the frame: packet
     *  headers, the number of packets a frame carries and whole-byte CBR
     *  packet sizes are the caller's problem. To fit the streams into the
     *  transport use allocateForFrame(), which accounts for all three. */
    void allocateBudget(uint32_t total_bps) {
        std::lock_guard<std::mutex> lk(mtx_);
        float total_weight = 0.f;
        for (auto& s : cfg_) if (s.enabled) total_weight += std::max(0.f, s.weight);
        if (total_weight <= 0.f) return;
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (!cfg_[id].enabled) continue;
            float share = std::max(0.f, cfg_[id].weight) / total_weight;
            uint32_t bps = static_cast<uint32_t>(static_cast<float>(total_bps) * share);
            // Clamp total to Opus valid range (per encoder, not total)
            if (bps < 6000) bps = 6000;
            if (bps > 1020000) bps = 1020000;
            applyBitrateLocked(id, bps);
        }
    }

private:
    /** The rate of a stereo stream's two-channel encoder: the stream's rate,
     *  within what libopus takes for that many coded channels. */
    static uint32_t stereoEncoderBps(uint32_t bps, StereoForm form) {
        const uint32_t cap = std::min<uint32_t>(
            opusMaxBitrate(form == StereoForm::OpusStereo ? 2 : 1), 510000u);
        return std::clamp<uint32_t>(bps, 6000u, cap);
    }

    /** Set one stream's total bitrate and retune its live encoders, splitting
     *  a stereo stream between Mid and Side by mid_side_split. Caller holds
     *  mtx_. */
    void applyBitrateLocked(size_t id, uint32_t bps, bool mid_only = false) {
        if (cfg_[id].bitrate_bps == bps && mid_only_[id] == mid_only) return;
        cfg_[id].bitrate_bps = bps;
        mid_only_[id] = mid_only;
        // Mid only (Side is not sent): the whole rate goes to the Mid encoder.
        const bool stereo = (cfg_[id].channels == 2) && !mid_only;
        const float beta  = std::clamp(cfg_[id].mid_side_split, 0.10f, 0.90f);
        uint32_t mid_bps  = stereo
            ? static_cast<uint32_t>(static_cast<float>(bps) * beta)
            : bps;
        uint32_t side_bps = stereo
            ? static_cast<uint32_t>(static_cast<float>(bps) * (1.f - beta))
            : 0u;
        auto clamp_bps = [](uint32_t b) {
            if (b < 6000u) return 6000u;
            // A mono encoder: libopus clamps anything above to this anyway,
            // and the size prediction must see the rate actually used.
            if (b > opusMaxBitrate(1)) return opusMaxBitrate(1);
            return b;
        };
        mid_bps = clamp_bps(mid_bps);
        if (tx_mid_[id])  tx_mid_[id]->setBitrate(mid_bps);
        if (stereo && tx_side_[id]) {
            tx_side_[id]->setBitrate(clamp_bps(side_bps));
        }
    }

    /** A decoder for a stream this station has not enabled, made when its
     *  first packet arrives. Caller holds mtx_. */
    bool hearLocked(size_t id) {
        OpusConfig cfg{};
        cfg.sample_rate = STREAM_PLAYBACK_RATE;
        cfg.channels    = 1;
        cfg.bitrate     = 24000;
        cfg.frame_ms    = 20.f;
        try {
            rx_mid_[id] = std::make_unique<StereoDecoder>(cfg);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "[streams] stream %zu cannot be decoded (%s)\n", id, e.what());
            return false;
        }
        return true;
    }

    /** Extend the lost-run of every stream that has a decoder by `amount`, given either in
     *  Opus frames or in seconds of audio. Caller holds mtx_. */
    void addLostFramesLocked(double amount, bool in_opus_frames,
                             uint32_t stream_mask = 0xFFFFFFFFu) {
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (!((stream_mask >> id) & 1u)) continue;
            if (!rx_mid_[id]) continue;
            double frames = amount;
            if (!in_opus_frames) frames = amount * 1000.0 / rx_mid_[id]->frameMs();
            lost_accum_[id] += frames;
            const double whole = std::floor(lost_accum_[id] + 1e-9);
            if (whole < 1.0) continue;
            lost_accum_[id] -= whole;
            if (lost_accum_[id] < 0.0) lost_accum_[id] = 0.0;
            const double run = static_cast<double>(lost_run_[id]) + whole;
            lost_run_[id] = (run >= static_cast<double>(MAX_RECOVER_FRAMES))
                ? MAX_RECOVER_FRAMES : static_cast<int>(run);
        }
    }

    mutable std::mutex mtx_;
    std::array<StreamConfig, MAX_STREAMS> cfg_;
    // Per-stream Mid encoder/decoder (mono). Always present for enabled
    // streams; carries (L+R)/2 for stereo or the raw audio for mono.
    std::array<std::unique_ptr<OpusAudioEncoder>, MAX_STREAMS> tx_mid_;
    std::array<std::unique_ptr<StereoDecoder>, MAX_STREAMS> rx_mid_;
    // Per-stream Side encoder/decoder (mono). Present only for stereo
    // streams; carries (L−R)/2. nullptr for mono streams.
    std::array<std::unique_ptr<OpusAudioEncoder>, MAX_STREAMS> tx_side_;
    std::array<std::unique_ptr<OpusAudioDecoder>, MAX_STREAMS> rx_side_;
    // Two-channel encoder of a stereo stream sent without a Side, the form of
    // its last frame, and how long left has equaled right.
    std::array<std::unique_ptr<OpusAudioEncoder>, MAX_STREAMS> tx_st_;
    std::array<StereoForm, MAX_STREAMS> form_{};
    std::array<double, MAX_STREAMS> source_mono_s_{};
    EncoderTap tap_;
    // TX input ring: interleaved L,R for stereo streams, mono for mono.
    std::array<std::unique_ptr<FloatRingBuffer>, MAX_STREAMS> tx_input_;
    // RX output ring: mono Mid PCM (live playback). Decoded Side is
    // streamed in parallel via side_output_ for L/R recombination.
    std::array<std::unique_ptr<FloatRingBuffer>, MAX_STREAMS> rx_output_;
    // RX side ring: mono Side PCM for stereo streams, fed by the LP
    // decoder. Stays empty for mono streams. Drained by the engine to
    // recombine L = Mid + Side / R = Mid − Side per stream.
    std::array<std::unique_ptr<FloatRingBuffer>, MAX_STREAMS> side_output_;
    // Most recently decoded Side PCM per stream — kept for recorders
    // and snapshot consumers. Empty when Side missing this frame.
    std::array<std::vector<float>, MAX_STREAMS> latest_side_;
    // Consecutive lost Mid frames per stream (0 = none). Drives loss
    // recovery on the next received packet: DRED reconstructs the whole burst
    // (multi-frame), inband FEC the single previous frame. Capped so a long
    // outage can't trigger a pathological recovery burst.
    std::array<int, MAX_STREAMS> lost_run_{};
    // Fraction of an Opus frame of lost audio not yet counted into
    // lost_run_ (onFrameLostDuration carries it to the next loss).
    std::array<double, MAX_STREAMS> lost_accum_{};
    // Lost Opus frames reconstructed from DRED, per stream (diagnostics).
    std::array<uint64_t, MAX_STREAMS> dred_frames_{};
    // Per-stream Side packets of the frame being dispatched (scratch).
    std::array<std::vector<const ParsedFrame::Packet*>, MAX_STREAMS> side_pkts_;
    static constexpr int MAX_RECOVER_FRAMES = 16;
    // Muxer fairness state. rr_start_ rotates the scan origin every frame;
    // backlog_ counts consecutive frames a stream's packet did not fit and
    // pushes it to the front of the next scan; dropped_packets_ is the
    // lifetime count of packets lost to a full frame (diagnostics).
    uint8_t  rr_start_ = 0;
    std::array<uint32_t, MAX_STREAMS> backlog_{};
    std::array<uint64_t, MAX_STREAMS> dropped_packets_{};
    /// Set by applyBitrateLocked(mid_only): the stream's whole rate is on its
    /// Mid encoder (no Side is sent). configureStream() clears it.
    std::array<bool, MAX_STREAMS> mid_only_{};
    static constexpr uint32_t MAX_BACKLOG = 1000;
    // Opus frames of audio a stream may hold back for later frames before
    // the oldest is discarded (see encodeIntoFrames).
    static constexpr size_t MAX_DEFER_FRAMES = 4;
    std::vector<float> scratch_;     // PCM read from tx_input_
    std::vector<float> mid_pcm_;     // M = (L+R)/2 buffer
    std::vector<float> side_pcm_;    // S = (L-R)/2 buffer
    std::vector<float> decode_buf_;  // Mid decoder output
    std::vector<float> side_decode_buf_;  // Side decoder output
    std::vector<float> dred_buf_;    // DRED burst-recovery output
};

/** The stream panel's line under a stereo stream. */
inline std::string streamSentText(const MultiStreamCoordinator::SendState& s) {
    if (!s.stereo_stream) return std::string();
    char buf[64];
    if (s.form == StereoForm::Mono)
        std::snprintf(buf, sizeof(buf), "Sent as mono: needs %.3g kb/s",
                      static_cast<double>(s.needed_bps) / 1000.0);
    else if (s.source_mono)
        std::snprintf(buf, sizeof(buf), "Source is mono");
    else
        std::snprintf(buf, sizeof(buf), "Stereo %.1f kb/s",
                      static_cast<double>(s.bps) / 1000.0);
    return buf;
}

} // namespace gw
