/**
 * @file multi_stream.hpp
 * @brief Multi-stream audio coordinator (up to 8 simultaneous streams).
 *
 * The frame format already carries packets tagged with `stream_id` (0..7),
 * so the wire layer supports multi-stream natively. This module adds:
 *
 *   - The encoders of each active TX stream: one for a mono stream; for a
 *     stereo stream Opus stereo or a Mid and a Side encoder (stereo_form.hpp)
 *   - Per-stream bitrate, frame size, mono/stereo, application
 *   - One StereoDecoder per RX stream (created on first packet seen)
 *   - Per-stream playback ring buffers
 *   - Stream enable/disable without tearing down others
 *
 * The link's byte rate is divided among active streams: allocateForByteRate()
 * splits it across the enabled streams in proportion to StreamConfig::weight.
 * A layered mode has two rates: the strong layer carries the mono streams and
 * the Mids, the weak layer the Sides. Without that call the per-stream bitrates
 * are whatever the user typed, and they can oversubscribe the link.
 *
 * Timing model. The on-air frame period is set by the modcod (codeword
 * length over bits per OFDM symbol) and is not a multiple of any Opus frame
 * duration, while the audio runs at exactly real time. So a frame carries
 * every Opus frame that became due while it was being built: zero, one, or
 * several packets per stream. The transmitter feeds each stream's input ring
 * with exactly one frame period of audio per frame it emits, and
 * encodeIntoPackets() encodes every complete Opus frame waiting there. A lost
 * frame therefore costs a frame period of audio, not one Opus frame, and the
 * receiver is told the lost duration (onFrameLostDuration) so concealment
 * keeps the decoded timeline at real time.
 */
#pragma once

#include "stereo_decoder.hpp"
#include "types.hpp"
#include "opus_codec.hpp"
#include "stereo_encoder.hpp"
#include "stereo_form.hpp"
#include <functional>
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
 *  per-stream recorders and the Side mixer all run at this rate, and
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
    uint32_t bitrate_bps  = 32000;   ///< Stream bitrate, after one packet
                                     ///  header a frame. In a layered mode
                                     ///  the Side's rate comes on top.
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

/** What MultiStreamCoordinator::allocateForByteRate() found. */
struct FrameAllocation {
    /// Average packets per second the plan expects.
    double packets_per_second = 0.0;
    /// The byte rate was below Opus's 6 kb/s floor for some stream; every
    /// stream was set to that floor.
    bool   bitrate_floor = false;
    bool   fits() const { return !bitrate_floor; }
};

class MultiStreamCoordinator {
public:
    MultiStreamCoordinator() {
        for (size_t i = 0; i < MAX_STREAMS; ++i) {
            tx_input_[i]    = std::make_unique<FloatRingBuffer>(48000);
            rx_output_[i]   = std::make_unique<FloatRingBuffer>(96000);   // L, R frames
        }
    }

    // -----------------------------------------------------------------
    // Configuration
    // -----------------------------------------------------------------

    /** Configure or enable/disable a stream. Re-creates the codecs on
     *  change. */
    void configureStream(size_t id, const StreamConfig& cfg) {
        if (id >= MAX_STREAMS) return;
        std::lock_guard<std::mutex> lk(mtx_);
        cfg_[id] = cfg;
        tx_mono_[id].reset();
        tx_st_[id].reset();
        if (tx_pair_[id]) next_pair_[id] = tx_pair_[id]->nextPair();
        tx_pair_[id].reset();
        source_mono_s_[id] = 0.0;
        // The form of the last frame survives a new rate or setting, so that
        // the hysteresis holds across it.
        if (!cfg.enabled || cfg.channels != 2) form_[id] = StereoForm::Mono;
        rx_[id].reset();
        arrived_[id] = false;
        backlog_[id] = 0;
        dropped_packets_[id] = 0;
        if (rx_output_[id])   rx_output_[id]->clear();
        // Input left over from the previous configuration is laid out for
        // ITS channel count; read with a new count it would be
        // de-interleaved wrongly for the rest of the session.
        if (tx_input_[id])    tx_input_[id]->clear();

        if (!cfg.enabled) return;
        if (cfg.channels != 2) next_pair_[id] = 0;     // ordinary packets come first

        OpusConfig& oc = tx_cfg_[id];
        oc = OpusConfig{};
        oc.sample_rate = cfg.sample_rate;
        oc.channels    = 1;
        oc.bitrate     = monoEncoderBps(cfg.bitrate_bps);
        oc.frame_ms    = static_cast<float>(cfg.frame_ms);
        // Content type decides the protection Opus can actually carry
        // (voice: SILK + inband FEC; music: CELT, FEC off); the application
        // field is consulted by the codec only for LowDelay.
        oc.content     = streamContentType(cfg.app);
        oc.application = cfg.app;
        oc.dred_frames = cfg.opus_dred_frames;
        // Constant bitrate. The transport has a fixed capacity and
        // allocateForByteRate() sizes each stream so its packets fit; CBR
        // packets are exactly the allocated size.
        oc.vbr         = false;
        try {
            if (cfg.channels != 2) tx_mono_[id] = std::make_unique<OpusAudioEncoder>(oc);
            else makeStereoEncoderLocked(id);
            rx_[id] = makeDecoderLocked(id, static_cast<float>(cfg.frame_ms));
        } catch (const std::exception& e) {
            std::fprintf(stderr, "[streams] stream %zu disabled: Opus codec "
                         "could not be created (%s)\n", id, e.what());
            tx_mono_[id].reset();
            tx_st_[id].reset();
            tx_pair_[id].reset();
            rx_[id].reset();
            cfg_[id].enabled = false;
        }
    }

    /** What a stereo stream puts on the air. */
    struct SendState {
        bool       stereo_stream = false;  ///< enabled, two channels
        StereoForm form          = StereoForm::Mono;
        uint32_t   bps           = 0;      ///< stream rate after one packet header
        PairRates  pair{};                 ///< of a Mid and Side pair
        bool       layered       = false;  ///< the Side has a layer of its own
        uint32_t   needed_bps    = 0;      ///< rate at which it goes in stereo
        bool       source_mono   = false;  ///< left has equaled right for 5 s
    };
    static constexpr double SOURCE_MONO_SECONDS = 5.0;

    SendState sendState(size_t id) const {
        SendState s;
        if (id >= MAX_STREAMS) return s;
        std::lock_guard<std::mutex> lk(mtx_);
        if (!cfg_[id].enabled || cfg_[id].channels != 2) return s;
        s.stereo_stream = true;
        s.bps           = cfg_[id].bitrate_bps;
        // The form of the next frame: the rate may have been planned anew
        // since the last one.
        const SendPlan plan = planLocked(id);
        s.form          = plan.form;
        s.pair          = plan.pair;
        s.layered       = layered_[id];
        s.needed_bps    = stereoNeededBps(
            streamContentType(cfg_[id].app) == OpusContentType::Voice,
            static_cast<float>(cfg_[id].frame_ms));
        s.source_mono   = source_mono_s_[id] >= SOURCE_MONO_SECONDS - 1e-9;
        return s;
    }

    /** Test seam: every packet encodeIntoPackets() makes, with the PCM its
     *  encoder was fed (interleaved, `channels` per frame; both packets of a
     *  pair with left and right). Called with the coordinator locked. */
    using EncoderTap = std::function<void(uint8_t stream, const float* pcm, size_t frames,
                                          unsigned channels, const uint8_t* packet,
                                          size_t bytes, PacketRole role)>;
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
    // TX path: encode all enabled streams into packets
    // -----------------------------------------------------------------

    /** Every COMPLETE Opus frame waiting in a stream's input ring is encoded,
     *  as long as the link has room. Packets are taken round by round -- each
     *  stream's first frame, then each stream's second -- so a stream with
     *  a deep backlog cannot crowd the others out. Streams are served in a
     *  rotating order, most-starved first, and a stream whose packet does not
     *  fit does not stop the scan.
     *
     *  A stereo stream is sent as chooseStereoForm() says: as Opus stereo, as
     *  a Mid and a Side packet, or as the mono mean of left and right.
     *
     *  `fits(bytes, side_bytes)` says whether an Opus packet of `bytes` bytes,
     *  and with it a Side of `side_bytes` when that is not 0, still has room
     *  (both without any framing). `add(stream, data, size)` takes an ordinary
     *  packet, and `add_pair(stream, frame, opus_frame_s)` a Mid and its Side,
     *  both or neither. Each returns false when it cannot, and the frame is
     *  counted as dropped. The caller owns the framing and the byte budget.
     *
     *  A frame the link has no room for is DEFERRED, not dropped: the encoders
     *  run CBR, so a packet's size is known before encoding, and the audio
     *  stays in the input ring for the next call. The backlog is bounded: audio
     *  more than MAX_DEFER_FRAMES Opus frames behind is discarded and counted
     *  in droppedPackets(). */
    template <class Fits, class Add, class AddPair>
    void encodeIntoPackets(Fits&& fits, Add&& add, AddPair&& add_pair,
                           uint32_t stream_mask = 0xFFFFFFFFu) {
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
        bool progress = true;
        while (progress) {
            progress = false;
            for (uint8_t id : order) {
                if (!((stream_mask >> id) & 1u)) continue;
                if (!sendsLocked(id) || deferred[id]) continue;
                const OpusConfig& oc = tx_cfg_[id];
                const bool stereo = (cfg_[id].channels == 2);
                const size_t frame_samples = oc.frameSamples();
                // Input ring layout: interleaved L,R for stereo, mono samples
                // for mono. Required input count = frame_samples x channels.
                const size_t needed = frame_samples * cfg_[id].channels;
                if (tx_input_[id]->available() < needed) continue;
                // A CBR packet's size is fixed by the bitrate and frame
                // duration (opusCbrPacketBytes mirrors libopus's integer
                // arithmetic; DTX only ever makes a silent packet smaller),
                // so the fit is known before the audio is spent on an encode.
                // A change of the form is made here, between two Opus frames.
                const SendPlan plan = planLocked(id);
                const bool pair = plan.form == StereoForm::MidSide;
                const int  coded = plan.form == StereoForm::OpusStereo ? 2 : 1;
                const size_t bytes = opusCbrPacketBytes(pair ? plan.pair.mid : plan.bps,
                                                        oc.sample_rate, oc.frame_ms, coded);
                const size_t side_bytes = pair ? opusCbrPacketBytes(plan.pair.side, oc.sample_rate,
                                                                    oc.frame_ms, 1) : 0;
                if (!fits(bytes, side_bytes)) {
                    deferred[id] = true;
                    continue;
                }
                progress = true;

                scratch_.resize(needed);
                tx_input_[id]->read(scratch_.data(), needed);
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
                    makeStereoEncoderLocked(id);
                    form_[id] = plan.form;
                }

                bool taken = false;
                if (pair) {
                    StereoEncoder& enc = *tx_pair_[id];
                    enc.setBitrates(plan.pair.mid, plan.pair.side);
                    if (!enc.encode(scratch_.data(), pair_)) continue;
                    if (tap_) {
                        tap_(id, scratch_.data(), frame_samples, 2, pair_.side.data(),
                             pair_.side.size(), PacketRole::Side);
                        tap_(id, scratch_.data(), frame_samples, 2, pair_.mid.data(),
                             pair_.mid.size(), PacketRole::Mid);
                    }
                    pair_.waiting_s = static_cast<double>(tx_input_[id]->available()) /
                                      static_cast<double>(cfg_[id].channels) / static_cast<double>(oc.sample_rate);
                    taken = add_pair(id, static_cast<const StereoFrame&>(pair_),
                                     static_cast<double>(oc.frame_ms) / 1000.0);
                } else {
                    if (!encodeOneLocked(id, plan, frame_samples)) continue;
                    taken = add(id, packet_.data(), packet_.size());
                }
                if (taken) {
                    served[id] = true;
                } else {
                    // The encoded frame is lost (real-time audio is not worth
                    // delaying), so count it, and put this stream at the head
                    // of the queue next time.
                    dropped[id] = true;
                    ++dropped_packets_[id];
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
            if (!sendsLocked(id)) continue;
            const size_t needed = tx_cfg_[id].frameSamples() * cfg_[id].channels;
            const size_t keep = needed * MAX_DEFER_FRAMES;
            const size_t avail = tx_input_[id]->available();
            if (needed == 0 || avail <= keep) continue;
            const size_t excess_frames = (avail - keep + needed - 1) / needed;
            scratch_.resize(needed);
            for (size_t k = 0; k < excess_frames; ++k) {
                tx_input_[id]->read(scratch_.data(), needed);
                if (tx_pair_[id]) tx_pair_[id]->discard();   // the pair number counts it
            }
            dropped_packets_[id] += excess_frames;
        }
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

    /** One packet as the link delivers it. What plays with it goes to the
     *  stream's output ring, as L, R at STREAM_PLAYBACK_RATE: drain it before
     *  the next packet, because one that follows a loss brings up to
     *  StereoDecoder::MAX_RECOVER_PACKETS more. Every stream that arrives is
     *  heard, whether or not this station has it enabled in its own table. */
    void onPacket(const LinkPacket& packet) {
        const size_t id = packet.stream;
        if (id >= MAX_STREAMS) return;
        std::lock_guard<std::mutex> lk(mtx_);
        if (!rx_[id] && !hearLocked(id)) return;
        arrived_[id] = true;
        decode_buf_.clear();
        if (rx_[id]->receive(packet, decode_buf_) > 0)
            rx_output_[id]->write(decode_buf_.data(), decode_buf_.size());
        dred_frames_[id] += rx_[id]->takeDredPackets();
    }

    /** The station announces stream `id` with packets of `frame_ms`
     *  (service_descriptor.hpp): its decoder is there before the first packet,
     *  whatever this station's own table says of that stream. A stream that has
     *  arrived is left alone, for its packets say the same themselves. */
    void expect(size_t id, float frame_ms) {
        if (id >= MAX_STREAMS) return;
        std::lock_guard<std::mutex> lk(mtx_);
        if (arrived_[id] || (!rx_[id] && !hearLocked(id))) return;
        rx_[id]->expectPacketMs(frame_ms);
    }

    /** A later word on a packet given before (StereoDecoder::amend). */
    void amend(size_t id, const PairPacket& packet) {
        std::lock_guard<std::mutex> lk(mtx_);
        if (id < MAX_STREAMS && rx_[id]) rx_[id]->amend(packet);
    }

    /** The streams in the mask come from a new receiver (StereoDecoder::newLink). */
    void newLink(uint32_t stream_mask) {
        std::lock_guard<std::mutex> lk(mtx_);
        for (size_t id = 0; id < MAX_STREAMS; ++id)
            if (((stream_mask >> id) & 1u) && rx_[id]) {
                rx_[id]->newLink();
                arrived_[id] = false;
            }
    }

    /** The hold of the streams in the mask (StereoDecoder::setHold). Nothing is
     *  concealed for it: the player has a reserve and asks conceal(). It stays
     *  with a stream that is configured anew. */
    void setHold(uint32_t stream_mask, const StereoDecoder::Hold& hold) {
        std::lock_guard<std::mutex> lk(mtx_);
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (!((stream_mask >> id) & 1u)) continue;
            hold_[id] = hold;
            if (rx_[id]) rx_[id]->setHold(hold, false);
        }
    }

    /** The sound of a stream goes on for about `ms` without a packet
     *  (StereoDecoder::conceal). Appended to `lr`, not to the stream's ring. */
    size_t conceal(size_t id, double ms, std::vector<float>& lr) {
        std::lock_guard<std::mutex> lk(mtx_);
        return id < MAX_STREAMS && rx_[id] ? rx_[id]->conceal(ms, lr) : 0;
    }

    /** Play one held packet of every stream in the mask, for a layer that
     *  brings nothing more. False when none was held. Drain the output rings
     *  between calls. */
    bool drainHeld(uint32_t stream_mask = 0xFFFFFFFFu) {
        std::lock_guard<std::mutex> lk(mtx_);
        bool any = false;
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (!((stream_mask >> id) & 1u) || !rx_[id] || rx_[id]->held() == 0) continue;
            any = true;
            decode_buf_.clear();
            if (rx_[id]->drainOne(decode_buf_) > 0)
                rx_output_[id]->write(decode_buf_.data(), decode_buf_.size());
        }
        return any;
    }

    /** Signal that a transport frame carrying `seconds` of audio per stream
     *  was lost. Each stream's lost-run grows by that duration in ITS Opus
     *  frames, with the fraction carried to the next loss, so a burst of
     *  lost frames is concealed with as much audio as was really lost and
     *  the decoded timeline stays at real time whatever the frame period is
     *  relative to the Opus frame duration.
     *
     *  `link_bytes_per_second` above 0 says that the loss is one gap in the
     *  packets of a link of that rate. A packet that lies only partly in the
     *  gap is lost whole, so each stream has lost the air time of one of its
     *  packets in addition, on average. */
    void onFrameLostDuration(double seconds,
                             uint32_t stream_mask = 0xFFFFFFFFu,
                             double link_bytes_per_second = 0.0) {
        if (!(seconds > 0.0)) return;
        std::lock_guard<std::mutex> lk(mtx_);
        for (size_t id = 0; id < MAX_STREAMS; ++id)
            if (((stream_mask >> id) & 1u) && rx_[id])
                rx_[id]->loseGap(seconds, link_bytes_per_second);
    }

    /** The loss protection each stream's encoder is really embedding
     *  ("Inband FEC", "DRED", "Inband FEC + DRED" or "PLC only"), queried
     *  from the encoder rather than from what was requested. Empty for a
     *  disabled stream. */
    std::string protectionName(size_t id) const {
        if (id >= MAX_STREAMS) return {};
        std::lock_guard<std::mutex> lk(mtx_);
        if (!sendsLocked(id)) return {};
        return tx_mono_[id] ? tx_mono_[id]->protectionName()
             : tx_st_[id]   ? tx_st_[id]->protectionName()
                            : tx_pair_[id]->mid().protectionName();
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

    /** What is heard of a stream, over the last second of its audio. */
    StreamImage rxImage(size_t id) const {
        if (id >= MAX_STREAMS) return {};
        std::lock_guard<std::mutex> lk(mtx_);
        return rx_[id] ? rx_[id]->image() : StreamImage{};
    }

    // -----------------------------------------------------------------
    // Bitrate budget allocation
    // -----------------------------------------------------------------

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
     *  A pair in one layer pays the header of its second packet out of its own
     *  rate (pairRatesInOneLayer()). `weak_bytes_per_second` above 0 says that
     *  the mode is layered: `payload_bytes_per_second` is then the strong
     *  layer's rate, for the mono streams and the Mids, and the stereo streams
     *  share the weak one by the same weights for their Sides. While a Side's
     *  share is under Opus's 6000 bps, the stream with the least share has no
     *  Side and leaves its share to the others.
     *  @return false when the minimums do not fit (every stream in the mask
     *          is then set to 6000 and detail->bitrate_floor is set): the
     *          average does not fit. */
    bool allocateForByteRate(double payload_bytes_per_second,
                             size_t packet_header_bytes,
                             uint32_t stream_mask,
                             FrameAllocation* detail = nullptr,
                             double weak_bytes_per_second = 0.0) {
        std::lock_guard<std::mutex> lk(mtx_);
        FrameAllocation local;
        FrameAllocation& fa = detail ? *detail : local;
        fa = FrameAllocation{};
        packet_header_bytes_ = packet_header_bytes;
        allocateSidesLocked(weak_bytes_per_second, packet_header_bytes, stream_mask);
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
                if (in[id]) applyBitrateLocked(id, 6000u);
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
                bps[id] = std::min(b, opusMaxBitrate(1));
            }
            if (!changed) break;
        }
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (!in[id]) continue;
            applyBitrateLocked(id, starved[id] ? 6000u : bps[id]);
            if (planLocked(id).form == StereoForm::MidSide)
                fa.packets_per_second += 1000.0 / static_cast<double>(cfg_[id].frame_ms);
        }
        return true;
    }

    /** Whether a stream in `stream_mask` is sent with a Side at the rates of now. */
    bool sendsStereo(uint32_t stream_mask) const {
        std::lock_guard<std::mutex> lk(mtx_);
        for (size_t id = 0; id < MAX_STREAMS; ++id)
            if (((stream_mask >> id) & 1u) && cfg_[id].enabled && cfg_[id].channels == 2 &&
                planLocked(id).form != StereoForm::Mono)
                return true;
        return false;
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
     *  oversubscribing the transport: see allocateForByteRate(). */
    uint64_t droppedPackets(size_t id) const {
        if (id >= MAX_STREAMS) return 0;
        std::lock_guard<std::mutex> lk(mtx_);
        return dropped_packets_[id];
    }

    /** Distribute a total bps budget proportionally across enabled streams
     *  using their configured weights. Updates the per-stream bitrates and
     *  retunes the live encoders. Packet headers and whole-byte CBR packet
     *  sizes are the caller's problem; allocateForByteRate() accounts for
     *  both. */
    void allocateBudget(uint32_t total_bps) {
        std::lock_guard<std::mutex> lk(mtx_);
        float total_weight = 0.f;
        for (auto& s : cfg_) if (s.enabled) total_weight += std::max(0.f, s.weight);
        if (total_weight <= 0.f) return;
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (!cfg_[id].enabled) continue;
            float share = std::max(0.f, cfg_[id].weight) / total_weight;
            uint32_t bps = static_cast<uint32_t>(static_cast<float>(total_bps) * share);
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

    static uint32_t monoEncoderBps(uint32_t bps) {
        return std::clamp<uint32_t>(bps, kOpusFloorBps, opusMaxBitrate(1));
    }

    /** How the next Opus frame of a stream is sent. */
    struct SendPlan {
        StereoForm form = StereoForm::Mono;
        uint32_t   bps  = 0;     ///< of a single packet
        PairRates  pair{};
    };
    SendPlan planLocked(size_t id) const {
        const StreamConfig& c = cfg_[id];
        SendPlan p;
        p.bps = monoEncoderBps(c.bitrate_bps);
        if (c.channels != 2) return p;
        const float ms = static_cast<float>(c.frame_ms);
        p.form = chooseStereoForm(streamContentType(c.app) == OpusContentType::Voice, ms,
                                  layered_[id] ? side_bps_[id] : c.bitrate_bps, form_[id],
                                  layered_[id]);
        if (p.form == StereoForm::OpusStereo) p.bps = stereoEncoderBps(c.bitrate_bps, p.form);
        if (p.form == StereoForm::MidSide)
            p.pair = layered_[id] ? PairRates{p.bps, side_bps_[id]}
                                  : pairRatesInOneLayer(c.bitrate_bps, c.sample_rate, ms,
                                                        packet_header_bytes_);
        return p;
    }

    bool sendsLocked(size_t id) const {
        return cfg_[id].enabled && (tx_mono_[id] || tx_st_[id] || tx_pair_[id]);
    }

    /** The encoder a stereo stream needs now. Music in a uniform mode has one
     *  two-channel encoder, so that a change between stereo and mono is made
     *  inside it. Voice, and everything in a layered mode, has the pair encoder,
     *  whose Mid encoder also makes the mono packets. */
    void makeStereoEncoderLocked(size_t id) {
        const OpusConfig& oc = tx_cfg_[id];
        if (layered_[id] || oc.content == OpusContentType::Voice) {
            tx_st_[id].reset();
            if (tx_pair_[id]) return;
            const SendPlan p = planLocked(id);
            const bool pair = p.form == StereoForm::MidSide;
            tx_pair_[id] = std::make_unique<StereoEncoder>(
                oc, pair ? p.pair.mid : p.bps, pair ? p.pair.side : kOpusFloorBps);
            tx_pair_[id]->startAt(next_pair_[id]);
        } else {
            tx_pair_[id].reset();
            next_pair_[id] = 0;     // ordinary packets come first
            if (tx_st_[id]) return;
            OpusConfig st = oc;
            st.channels = 2;
            st.bitrate  = planLocked(id).bps;
            tx_st_[id] = std::make_unique<OpusAudioEncoder>(st);
        }
    }

    /** One frame of scratch_ as an ordinary packet, into packet_. */
    bool encodeOneLocked(uint8_t id, const SendPlan& plan, size_t frame_samples) {
        const float* pcm = scratch_.data();
        unsigned channels = 1;
        bool ok = false;
        if (tx_mono_[id]) {
            ok = tx_mono_[id]->encode(pcm, packet_);
        } else if (tx_pair_[id]) {
            channels = 2;
            tx_pair_[id]->setBitrates(plan.bps, tx_pair_[id]->side().config().bitrate);
            ok = tx_pair_[id]->encodeMono(pcm, packet_);
        } else {
            // The two-channel encoder takes two channels: the source, or the
            // mean on both sides for a packet that is sent as mono.
            channels = 2;
            OpusAudioEncoder& enc = *tx_st_[id];
            if (enc.config().bitrate != plan.bps) enc.setBitrate(plan.bps);
            const bool wide = plan.form == StereoForm::OpusStereo;
            for (size_t i = 0; !wide && i < frame_samples; ++i)
                scratch_[2 * i] = scratch_[2 * i + 1] =
                    0.5f * (scratch_[2 * i] + scratch_[2 * i + 1]);
            enc.forceChannels(wide ? 2 : 1);
            ok = enc.encode(pcm, packet_);
        }
        if (ok && tap_) tap_(id, pcm, frame_samples, channels, packet_.data(), packet_.size(),
                             PacketRole::Ordinary);
        return ok;
    }

    /** Share the weak layer among the Sides of the stereo streams, or, for a
     *  rate of 0, note that the mode is uniform. */
    void allocateSidesLocked(double bytes_per_second, size_t header_bytes, uint32_t stream_mask) {
        std::array<bool, MAX_STREAMS> in{};
        for (size_t id = 0; id < MAX_STREAMS; ++id) {
            if (!((stream_mask >> id) & 1u)) continue;
            layered_[id]  = bytes_per_second > 0.0;
            side_bps_[id] = 0;
            in[id] = layered_[id] && cfg_[id].enabled && cfg_[id].channels == 2 &&
                     cfg_[id].frame_ms != 0;
        }
        for (;;) {
            double left = bytes_per_second, weight = 0.0;
            for (size_t id = 0; id < MAX_STREAMS; ++id) {
                if (!in[id]) continue;
                left   -= static_cast<double>(header_bytes) * 1000.0 / cfg_[id].frame_ms;
                weight += std::max(0.f, cfg_[id].weight);
            }
            size_t least = MAX_STREAMS;
            for (size_t id = 0; id < MAX_STREAMS; ++id) {
                if (!in[id]) continue;
                const double share = weight > 0.0 && left > 0.0
                    ? left * std::max(0.f, cfg_[id].weight) / weight : 0.0;
                side_bps_[id] = opusCbrBitrateForBytes(
                    static_cast<size_t>(share * cfg_[id].frame_ms / 1000.0),
                    cfg_[id].sample_rate, static_cast<float>(cfg_[id].frame_ms));
                if (least == MAX_STREAMS || side_bps_[id] <= side_bps_[least]) least = id;
            }
            if (least == MAX_STREAMS || side_bps_[least] >= kOpusFloorBps) return;
            in[least] = false;
            side_bps_[least] = 0;
        }
    }

    /** Set one stream's bitrate. A stereo stream's encoders take it with the
     *  next frame. Caller holds mtx_. */
    void applyBitrateLocked(size_t id, uint32_t bps) {
        if (cfg_[id].bitrate_bps == bps) return;
        cfg_[id].bitrate_bps = bps;
        if (tx_mono_[id]) tx_mono_[id]->setBitrate(monoEncoderBps(bps));
    }

    std::unique_ptr<StereoDecoder> makeDecoderLocked(size_t id, float frame_ms) {
        OpusConfig cfg{};
        cfg.sample_rate = STREAM_PLAYBACK_RATE;
        cfg.channels    = 1;
        cfg.bitrate     = 24000;
        cfg.frame_ms    = frame_ms;
        auto dec = std::make_unique<StereoDecoder>(cfg);
        dec->setHold(hold_[id], false);
        return dec;
    }

    /** A decoder for a stream this station has not enabled, made when its
     *  first packet arrives. Caller holds mtx_. */
    bool hearLocked(size_t id) {
        try {
            rx_[id] = makeDecoderLocked(id, 20.f);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "[streams] stream %zu cannot be decoded (%s)\n", id, e.what());
            return false;
        }
        return true;
    }

    mutable std::mutex mtx_;
    std::array<StreamConfig, MAX_STREAMS> cfg_;
    // Encoders. A mono stream has tx_mono_; a stereo stream has one of the other
    // two (makeStereoEncoderLocked). tx_cfg_ holds its one-channel settings.
    std::array<OpusConfig, MAX_STREAMS> tx_cfg_{};
    std::array<std::unique_ptr<OpusAudioEncoder>, MAX_STREAMS> tx_mono_;
    std::array<std::unique_ptr<OpusAudioEncoder>, MAX_STREAMS> tx_st_;
    std::array<std::unique_ptr<StereoEncoder>, MAX_STREAMS> tx_pair_;
    // Where the count of a stream's pairs goes on when its settings change.
    std::array<uint32_t, MAX_STREAMS> next_pair_{};
    std::array<std::unique_ptr<StereoDecoder>, MAX_STREAMS> rx_;
    std::array<bool, MAX_STREAMS> arrived_{};   // a packet came since the decoder was made or the link was new
    std::array<StereoDecoder::Hold, MAX_STREAMS> hold_{};
    // The Side's rate in the weak layer, 0 for none, while layered_ is set.
    std::array<bool, MAX_STREAMS> layered_{};
    std::array<uint32_t, MAX_STREAMS> side_bps_{};
    size_t packet_header_bytes_ = kPacketOverheadBytes;
    // The form of a stereo stream's last frame, and how long left has equaled
    // right.
    std::array<StereoForm, MAX_STREAMS> form_{};
    std::array<double, MAX_STREAMS> source_mono_s_{};
    EncoderTap tap_;
    // TX input ring: interleaved L,R for stereo streams, mono for mono.
    std::array<std::unique_ptr<FloatRingBuffer>, MAX_STREAMS> tx_input_;
    // RX output ring: L, R frames.
    std::array<std::unique_ptr<FloatRingBuffer>, MAX_STREAMS> rx_output_;
    // Lost Opus frames reconstructed from DRED, per stream (diagnostics).
    std::array<uint64_t, MAX_STREAMS> dred_frames_{};
    // Muxer fairness state. rr_start_ rotates the scan origin every frame;
    // backlog_ counts consecutive frames a stream's packet did not fit and
    // pushes it to the front of the next scan; dropped_packets_ is the
    // lifetime count of packets lost to a full frame (diagnostics).
    uint8_t  rr_start_ = 0;
    std::array<uint32_t, MAX_STREAMS> backlog_{};
    std::array<uint64_t, MAX_STREAMS> dropped_packets_{};
    static constexpr uint32_t MAX_BACKLOG = 1000;
    // Opus frames of audio a stream may hold back for later frames before
    // the oldest is discarded (see encodeIntoPackets).
    static constexpr size_t MAX_DEFER_FRAMES = 4;
    std::vector<float> scratch_;     // PCM read from tx_input_
    ByteVec     packet_;
    StereoFrame pair_;
    std::vector<float> decode_buf_;  // decoder output, L, R
};

/** The stream panel's line under a stereo stream. */
inline std::string streamSentText(const MultiStreamCoordinator::SendState& s) {
    if (!s.stereo_stream) return std::string();
    char buf[64];
    if (s.form == StereoForm::Mono && s.layered)
        std::snprintf(buf, sizeof(buf), "Sent as mono: the Side has under 6 kb/s");
    else if (s.form == StereoForm::Mono)
        std::snprintf(buf, sizeof(buf), "Sent as mono: needs %.3g kb/s",
                      static_cast<double>(s.needed_bps) / 1000.0);
    else if (s.source_mono)
        std::snprintf(buf, sizeof(buf), "Source is mono");
    else if (s.form == StereoForm::MidSide)
        std::snprintf(buf, sizeof(buf), "Mid %.1f + Side %.1f kb/s%s",
                      static_cast<double>(s.pair.mid) / 1000.0,
                      static_cast<double>(s.pair.side) / 1000.0,
                      s.layered && s.pair.side < 12000 ? ": weak stereo" : "");
    else
        std::snprintf(buf, sizeof(buf), "Stereo %.1f kb/s",
                      static_cast<double>(s.bps) / 1000.0);
    return buf;
}

} // namespace gw
