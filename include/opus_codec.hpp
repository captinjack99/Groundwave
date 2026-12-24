/**
 * @file opus_codec.hpp
 * @brief Opus audio codec wrapper for Groundwave v2
 *
 * Wraps the libopus encoder/decoder with a clean C++ interface.
 * Opus is used because it handles the full audio bandwidth range
 * (narrowband to fullband), supports mono and stereo, and is
 * designed for low-latency streaming — ideal for a soundcard modem.
 *
 * Typical usage in the TX/RX chain:
 *   TX: PCM audio → OpusEncoder::encode() → packets → FrameBuilder
 *       → LDPC encode → interleave → OFDM modulate
 *   RX: OFDM demod → deinterleave → LDPC decode → FrameParser
 *       → packets → OpusDecoder::decode() → PCM audio
 */
#pragma once

#include "types.hpp"
#include <vector>
#include <memory>
#include <cstdint>

// Forward-declare opaque libopus types (avoid exposing opus.h to all users)
struct OpusEncoder;
struct OpusDecoder;
struct OpusDREDDecoder;   // Opus 1.5+ Deep REDundancy decoder state
struct OpusDRED;          // Opus 1.5+ parsed-DRED holder

namespace gw {

// =========================================================================
// Configuration
// =========================================================================

enum class OpusApplication : uint8_t {
    Audio = 0,       // OPUS_APPLICATION_AUDIO — music, mixed content
    VoIP  = 1,       // OPUS_APPLICATION_VOIP — speech optimization
    LowDelay = 2,    // OPUS_APPLICATION_RESTRICTED_LOWDELAY — minimum latency
};

/**
 * What a stream carries. This is the knob that decides which loss-protection
 * mechanism is even POSSIBLE, because Opus's two internal codecs do not
 * offer the same ones:
 *
 *   Voice → SILK/hybrid: VOIP application, voice signal hint, inband FEC
 *           (LBRR) on, and a packet-loss estimate high enough that libopus
 *           actually emits the LBRR frames.
 *   Music → CELT: audio application, music signal hint, inband FEC OFF
 *           (LBRR does not exist in CELT-only mode, so asking for it just
 *           advertises protection that is never in the bitstream), plus
 *           DRED when the linked libopus provides it.
 *
 * The previous code chose the music path by default while leaving
 * inband_fec set, so every decodeFromFEC() call silently degraded to plain
 * PLC while reporting success.
 */
enum class OpusContentType : uint8_t {
    Music = 0,
    Voice = 1,
};

struct OpusConfig {
    uint32_t sample_rate = 48000;    // Must be 8000, 12000, 16000, 24000, or 48000
    uint8_t  channels    = 1;        // 1 (mono) or 2 (stereo)
    uint32_t bitrate     = 64000;    // Target bitrate in bps (6000..510000)
    float    frame_ms    = 20.0f;    // Frame duration: 2.5, 5, 10, 20, 40, or 60 ms

    /// What the stream carries. Selects the application, the signal hint
    /// and which loss protection is used — see OpusContentType.
    OpusContentType content = OpusContentType::Music;

    /// Latency override only. LowDelay forces RESTRICTED_LOWDELAY whatever
    /// the content type is; Audio/VoIP are derived from `content`.
    OpusApplication application = OpusApplication::Audio;
    bool     dtx         = true;     // Discontinuous transmission (silence detection)
    int      complexity  = 10;       // Encoder complexity 0-10 (10 = best quality)
    bool     vbr         = true;     // Variable bitrate (vs CBR)

    // Forward error correction. When enabled, each packet contains a low-
    // bitrate FEC copy of the *previous* packet's contents that the
    // decoder can recover when the previous packet is lost. Costs about
    // 10% bitrate at expected_loss_perc=10. Tells Opus how much
    // resilience to encode against random per-packet loss.
    //
    // LBRR exists only in SILK/hybrid mode, so this is honoured on VOICE
    // streams and forced off on MUSIC ones. libopus additionally refuses to
    // leave CELT for FEC unless the loss estimate exceeds 8 %, so a voice
    // stream's estimate is raised to at least kMinFecLossPerc.
    bool     inband_fec  = true;     // OPUS_SET_INBAND_FEC
    int      expected_loss_perc = 5; // OPUS_SET_PACKET_LOSS_PERC (0..100)

    /// Smallest OPUS_SET_PACKET_LOSS_PERC at which libopus actually emits
    /// LBRR frames (its own threshold is "> 8").
    static constexpr int kMinFecLossPerc = 10;

    // Deep REDundancy (Opus 1.5+). When > 0, the encoder embeds up to
    // `dred_frames × 10 ms` of neural-FEC reconstruction data in each
    // packet so the decoder can recover the contents of multiple lost
    // packets. 0 disables DRED (passes OPUS_SET_DRED_DURATION(0)).
    // Recommended for streaming radio links where bursty losses span
    // multiple frames. Costs ~2–4 kbps of the packet's bitrate budget
    // per 10 ms of DRED depending on content. Older Opus versions
    // silently ignore the ctl call.
    int      dred_frames = 0;

    /** Samples per frame per channel */
    size_t frameSamples() const {
        return static_cast<size_t>(sample_rate * frame_ms / 1000.0f);
    }

    /** Total samples per frame (all channels) */
    size_t frameSamplesTotal() const {
        return frameSamples() * channels;
    }

    /** Max Opus packet size (bytes) — worst case for encoder output */
    static constexpr size_t maxPacketBytes() { return 1500; }
};

/** Highest bitrate libopus accepts per encoder: OPUS_SET_BITRATE clamps
 *  to [500, 300000 x channels] (src/opus_encoder.c, OPUS_SET_BITRATE_REQUEST). */
inline uint32_t opusMaxBitrate(int channels) {
    return 300000u * static_cast<uint32_t>(channels > 1 ? channels : 1);
}

/** Bytes libopus emits for one CBR packet at `bitrate` b/s, `sample_rate`
 *  Hz, `frame_ms` and `channels`. Mirrors libopus exactly (checked against
 *  the library by brute force over 8-48 kHz, 2.5-60 ms, mono and stereo):
 *    - OPUS_SET_BITRATE clamps the rate to [500, 300000 x channels];
 *    - opus_encode_native caps a packet at max_data_bytes = 1276;
 *    - frame_rate12 = 12 * Fs / frame_size and
 *      bytes = (12 * bitrate / 8 + frame_rate12 / 2) / frame_rate12,
 *      i.e. bitrate x duration / 8 rounded to the nearest byte with integer
 *      truncation at each step.
 *  Neither ceil() nor floor() of the plain product matches it, which is why
 *  capacity planning must use this function. */
inline size_t opusCbrPacketBytes(uint32_t bitrate, uint32_t sample_rate,
                                 float frame_ms, int channels = 1) {
    const int64_t frame_size = static_cast<int64_t>(sample_rate) *
                               static_cast<int64_t>(frame_ms * 10.0f + 0.5f) /
                               10000;
    if (frame_size <= 0) return 0;
    const int64_t frame_rate12 = 12 * static_cast<int64_t>(sample_rate) / frame_size;
    if (frame_rate12 <= 0) return 0;
    int64_t rate = static_cast<int64_t>(bitrate);
    if (rate <= 500) rate = 500;
    const int64_t max_rate = static_cast<int64_t>(opusMaxBitrate(channels));
    if (rate > max_rate) rate = max_rate;
    int64_t bytes = (12 * rate / 8 + frame_rate12 / 2) / frame_rate12;
    if (bytes > 1276) bytes = 1276;
    return bytes > 0 ? static_cast<size_t>(bytes) : 0;
}

inline size_t opusCbrPacketBytes(const OpusConfig& c) {
    return opusCbrPacketBytes(c.bitrate, c.sample_rate, c.frame_ms,
                              static_cast<int>(c.channels));
}

/** A CBR bitrate whose packet is exactly `bytes` long by
 *  opusCbrPacketBytes() (floor(bytes x 8000 / frame_ms), stepped down if
 *  rounding would make the packet a byte longer), capped at what one
 *  encoder with `channels` channels accepts. Planning with this instead of
 *  rounding bytes x 8 / duration guarantees the packet the encoder produces
 *  is the packet the frame budget reserved room for. It is not the largest
 *  such rate (a few tens of b/s above it give the same packet), which does
 *  not matter: libopus derives its working rate from the byte count. */
inline uint32_t opusCbrBitrateForBytes(size_t bytes, uint32_t sample_rate,
                                       float frame_ms, int channels = 1) {
    if (bytes == 0 || frame_ms <= 0.f) return 0;
    const double cap = static_cast<double>(opusMaxBitrate(channels));
    double exact = static_cast<double>(bytes) * 8000.0 /
                   static_cast<double>(frame_ms);
    if (exact > cap) exact = cap;
    uint32_t b = static_cast<uint32_t>(exact);            // floor, < 2^32
    while (b > 0 &&
           opusCbrPacketBytes(b, sample_rate, frame_ms, channels) > bytes) --b;
    return b;
}

// =========================================================================
// Opus Encoder
// =========================================================================

class OpusAudioEncoder {
public:
    explicit OpusAudioEncoder(const OpusConfig& cfg);
    ~OpusAudioEncoder();

    // Non-copyable, movable
    OpusAudioEncoder(const OpusAudioEncoder&) = delete;
    OpusAudioEncoder& operator=(const OpusAudioEncoder&) = delete;
    OpusAudioEncoder(OpusAudioEncoder&& other) noexcept;
    OpusAudioEncoder& operator=(OpusAudioEncoder&& other) noexcept;

    /** Encode one frame of PCM audio.
     *  @param pcm  Interleaved float samples, cfg.frameSamplesTotal() values
     *              Range: [-1.0, 1.0]
     *  @param packet  Output: encoded Opus packet (variable length)
     *  @return true on success */
    bool encode(const float* pcm, std::vector<uint8_t>& packet);

    /** Code every following frame in `channels` channels (1 or 2) whatever
     *  libopus would choose at this rate; 0 leaves the choice to libopus. */
    bool forceChannels(int channels);

    /** Set bitrate dynamically (when the mode changes) */
    bool setBitrate(uint32_t bitrate_bps);

    /** Get current configuration */
    const OpusConfig& config() const { return cfg_; }

    /** Get actual bitrate (may differ from target in VBR mode) */
    uint32_t actualBitrate() const;

    /** True when inband FEC (SILK LBRR) is genuinely being embedded: the
     *  ctl is set, the loss estimate clears libopus's own threshold, and
     *  the encoder is in a mode that has LBRR at all. Queried from the
     *  encoder, so the UI reports what is on the air rather than what was
     *  requested. */
    bool fecActive() const;

    /** True when Deep REDundancy is configured and the linked libopus
     *  implements it. */
    bool dredActive() const { return dred_active_; }

    /** Human-readable name of the protection actually in force:
     *  "Inband FEC", "DRED", "Inband FEC + DRED", or "PLC only". */
    const char* protectionName() const;

private:
    OpusConfig cfg_;
    ::OpusEncoder* enc_ = nullptr;
    /// Set at construction: the selected mode can carry LBRR at all.
    bool silk_capable_ = false;
    bool dred_active_  = false;
};

// =========================================================================
// Opus Decoder
// =========================================================================

class OpusAudioDecoder {
public:
    explicit OpusAudioDecoder(const OpusConfig& cfg);
    ~OpusAudioDecoder();

    // Non-copyable, movable
    OpusAudioDecoder(const OpusAudioDecoder&) = delete;
    OpusAudioDecoder& operator=(const OpusAudioDecoder&) = delete;
    OpusAudioDecoder(OpusAudioDecoder&& other) noexcept;
    OpusAudioDecoder& operator=(OpusAudioDecoder&& other) noexcept;

    /** Decode one Opus packet to PCM audio.
     *  @param packet      Encoded Opus data
     *  @param packet_len  Packet length in bytes
     *  @param pcm         Output: interleaved float samples
     *  @return Number of samples decoded per channel, or 0 on error */
    size_t decode(const uint8_t* packet, size_t packet_len,
                  std::vector<float>& pcm);

    /** Packet loss concealment: generate one frame of interpolated audio.
     *  Call this when a packet is lost (not received / CRC failed).
     *  @param pcm  Output: concealed audio samples
     *  @return Number of samples per channel */
    size_t decodePLC(std::vector<float>& pcm);

    /** Recover a lost frame from the NEXT received packet's inband FEC
     *  copy. Use this when packet N is missing but packet N+1 is in hand
     *  and was encoded with inband FEC enabled — the next packet carries
     *  a degraded version of N which this method extracts.
     *
     *  After calling this for the recovered frame, call decode() on the
     *  same `next_packet` to emit the normal frame. The two-call pattern
     *  produces TWO frames of audio from one received packet (the
     *  recovered one and the current one).
     *
     *  Falls back to PLC behavior when the next packet doesn't actually
     *  carry FEC info (encoder was configured without it).
     *
     *  @param next_packet      Bytes of the packet immediately after the lost one
     *  @param next_packet_len  Length of next_packet
     *  @param pcm              Output: recovered audio samples
     *  @return Samples per channel, 0 on error */
    size_t decodeFromFEC(const uint8_t* next_packet, size_t next_packet_len,
                          std::vector<float>& pcm);

    /** Recover a burst of lost frames from a RECEIVED packet's Deep
     *  REDundancy (DRED) data (Opus 1.5+). Where INBAND_FEC covers only the
     *  single previous frame, DRED reconstructs multiple frames back. The
     *  decoder must already be primed (have decoded prior frames) for the
     *  neural reconstruction to produce real audio.
     *
     *  Fills `frames_lost` contiguous frames in time order (oldest first):
     *  DRED reconstruction where the packet's DRED reaches, packet-loss
     *  concealment (PLC) for any frames older than the DRED depth. After this,
     *  call decode() on the SAME `recv_packet` to emit the current frame —
     *  the decoder state is left ready for it.
     *
     *  RETURN VALUE: the number of frames FILLED — that is, the number of
     *  frames the decoder was advanced through — which is `frames_lost` when
     *  this call did anything at all and 0 when it did not touch the
     *  decoder. Callers must conceal only the frames this did NOT fill;
     *  returning the DRED-only count (what this used to do) made a caller
     *  re-conceal a burst that had already been PLC'd inside here, running
     *  the decoder through the same gap twice. Use lastDredFrames() for the
     *  DRED-reconstructed subset.
     *
     *  @param recv_packet   The packet received after the loss burst.
     *  @param recv_len      Its length in bytes.
     *  @param frames_lost   Number of consecutive lost frames before recv_packet.
     *  @param pcm           Output: frames_lost × frameSamplesTotal() values.
     *  @return Frames written to `pcm` (0 or frames_lost). */
    size_t decodeFromDRED(const uint8_t* recv_packet, size_t recv_len,
                          int frames_lost, std::vector<float>& pcm);

    /** Of the frames the last decodeFromDRED() filled, how many were real
     *  DRED reconstructions rather than PLC fills. */
    size_t lastDredFrames() const { return last_dred_frames_; }

    /** True if the linked libopus implements DRED and this decoder allocated
     *  its DRED state. */
    bool dredAvailable() const;

    /** Reset decoder state (e.g., after seeking or stream restart) */
    void reset();

    const OpusConfig& config() const { return cfg_; }

    /** The duration of the next packet or concealed block. A decoder takes any
     *  Opus duration from call to call. */
    void setFrameMs(float ms) { cfg_.frame_ms = ms; }

private:
    OpusConfig cfg_;
    ::OpusDecoder* dec_ = nullptr;
    // Deep REDundancy decode state (Opus 1.5+). Null on builds without DRED.
    ::OpusDREDDecoder* dred_dec_ = nullptr;
    ::OpusDRED*        dred_     = nullptr;
    size_t             last_dred_frames_ = 0;
};

} // namespace gw
