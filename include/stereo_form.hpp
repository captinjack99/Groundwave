/**
 * @file stereo_form.hpp
 * @brief How a stereo stream is sent: as mono or as an Opus stereo packet
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace gw {

enum class StereoForm : uint8_t {
    Mono = 0,      ///< one channel, the mean of left and right
    OpusStereo,    ///< one Opus packet coded in two channels
};

/// Lowest stream rate (bits per second of Opus packets, after packet headers)
/// at which a stream goes on the air in stereo. The "Short" limits apply to
/// packets of 10 ms and less.
constexpr uint32_t kStereoMusicBps      = 24000;
constexpr uint32_t kStereoMusicShortBps = 28000;
constexpr uint32_t kStereoVoiceBps      = 21500;
constexpr uint32_t kStereoVoiceShortBps = 26000;
/// A stream already in stereo stays there down to this far below its limit.
constexpr uint32_t kStereoHysteresisBps = 2000;

inline uint32_t stereoNeededBps(bool voice, float frame_ms) {
    const bool short_packet = frame_ms < 15.f;
    if (voice) return short_packet ? kStereoVoiceShortBps : kStereoVoiceBps;
    return short_packet ? kStereoMusicShortBps : kStereoMusicBps;
}

/** The form for the next Opus frame of a stereo stream. `current` is the form
 *  of the frame before it (Mono for a stream that starts). */
inline StereoForm chooseStereoForm(bool voice, float frame_ms, uint32_t bps,
                                   StereoForm current = StereoForm::Mono) {
    uint32_t limit = stereoNeededBps(voice, frame_ms);
    if (current == StereoForm::OpusStereo) limit -= kStereoHysteresisBps;
    return bps >= limit ? StereoForm::OpusStereo : StereoForm::Mono;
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
