/**
 * @file stereo_form.hpp
 * @brief How a stereo stream is sent: as mono, as an Opus stereo packet, or as
 *        a Mid and a Side packet
 */
#pragma once

#include "opus_codec.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace gw {

enum class StereoForm : uint8_t {
    Mono = 0,      ///< one channel, the mean of left and right
    OpusStereo,    ///< one Opus packet coded in two channels
    MidSide,       ///< two mono Opus packets, Mid and Side
};

/// Lowest stream rate (bits per second of Opus packets, after one packet header
/// a frame) at which music goes on the air as Opus stereo. The "Short" limit
/// applies to packets of 10 ms and less.
constexpr uint32_t kStereoMusicBps      = 24000;
constexpr uint32_t kStereoMusicShortBps = 28000;
/// Lowest stream rate at which voice goes on the air as Mid and Side in one
/// layer, half of the rate each. There is no highest one: Opus stereo with
/// in-band loss protection, which voice has, keeps two people who talk at once
/// 1 to 3 dB apart up to 48 kb/s, and a pair 27 to 30 dB.
constexpr uint32_t kStereoVoiceBps      = 16000;
/// A stream already in stereo stays there down to this far below its limit.
constexpr uint32_t kStereoHysteresisBps = 2000;
/// The least Opus codes, and so the least a Mid or a Side is sent at.
constexpr uint32_t kOpusFloorBps        = 6000;
/// Bytes a packet takes on the link beside its Opus bytes.
constexpr size_t   kPacketOverheadBytes = 4;

/** The rate below which a pair in one layer cannot be sent: two packets of the
 *  least rate and the header of the second one. */
inline uint32_t pairFloorBps(float frame_ms, size_t header_bytes = kPacketOverheadBytes) {
    const size_t bytes = 2 * opusCbrPacketBytes(kOpusFloorBps, 48000, frame_ms, 1) + header_bytes;
    return static_cast<uint32_t>(static_cast<double>(bytes) * 8000.0 /
                                 static_cast<double>(frame_ms) + 0.5);
}

/** The rate at which a stream sent as mono turns to stereo in a uniform mode.
 *  With voice packets of 10 ms and less, the floor of the pair raises it. */
inline uint32_t stereoNeededBps(bool voice, float frame_ms) {
    if (voice)
        return std::max(kStereoVoiceBps, pairFloorBps(frame_ms) + kStereoHysteresisBps);
    return frame_ms < 15.f ? kStereoMusicShortBps : kStereoMusicBps;
}

/** The form for the next Opus frame of a stereo stream. `current` is the form
 *  of the frame before it (Mono for a stream that starts). In a uniform mode
 *  `bps` is the stream's rate; in a layered one it is the rate of its Side in
 *  the weak layer, and the stream is a pair whenever that reaches Opus's least. */
inline StereoForm chooseStereoForm(bool voice, float frame_ms, uint32_t bps,
                                   StereoForm current = StereoForm::Mono,
                                   bool layered = false) {
    if (layered) return bps >= kOpusFloorBps ? StereoForm::MidSide : StereoForm::Mono;
    const StereoForm wide = voice ? StereoForm::MidSide : StereoForm::OpusStereo;
    uint32_t limit = stereoNeededBps(voice, frame_ms);
    if (current != StereoForm::Mono) limit -= kStereoHysteresisBps;
    return bps >= limit ? wide : StereoForm::Mono;
}

/** Rates of the two packets of a pair. */
struct PairRates {
    uint32_t mid  = 0;
    uint32_t side = 0;
};

/** A pair in one layer out of `bps`, the stream's rate after one packet header:
 *  the second header comes out of it, and the rest is halved (an odd byte goes
 *  to the Mid). */
inline PairRates pairRatesInOneLayer(uint32_t bps, uint32_t sample_rate, float frame_ms,
                                     size_t header_bytes = kPacketOverheadBytes) {
    const size_t all  = opusCbrPacketBytes(bps, sample_rate, frame_ms, 2);
    const size_t rest = all > header_bytes ? all - header_bytes : 0;
    PairRates r;
    r.side = std::max(kOpusFloorBps, opusCbrBitrateForBytes(rest / 2, sample_rate, frame_ms, 1));
    r.mid  = std::max(kOpusFloorBps, opusCbrBitrateForBytes(rest - rest / 2, sample_rate, frame_ms, 1));
    return r;
}

/** Turn captured frames of `capture_channels` (1 or 2, interleaved) into the
 *  layout of a stream of `stream_channels`: a mono stream takes the mean, a
 *  stereo stream on a one-channel capture takes it on both sides. */
inline void captureToStream(const float* captured, size_t frames,
                            unsigned capture_channels, unsigned stream_channels,
                            std::vector<float>& out) {
    out.resize(frames * stream_channels);
    for (size_t i = 0; i < frames; ++i) {
        const float l = captured[i * capture_channels];
        const float r = capture_channels > 1 ? captured[i * capture_channels + 1] : l;
        if (stream_channels > 1) {
            out[2 * i]     = l;
            out[2 * i + 1] = r;
        } else {
            out[i] = capture_channels > 1 ? 0.5f * (l + r) : l;
        }
    }
}

} // namespace gw
