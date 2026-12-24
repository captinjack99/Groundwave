/**
 * @file stereo_encoder.cpp
 * @brief Mid/Side encoding of a stereo stream.
 */
#include "stereo_encoder.hpp"

#include <cmath>

namespace gw {

namespace {

constexpr float kSilentPeak = 1.0f / 65536.0f;    // below one 16-bit step
constexpr float kHangoverMs = 200.0f;

OpusConfig midConfig(OpusConfig c, uint32_t bitrate) {
    c.channels = 1;
    c.bitrate = bitrate;
    return c;
}

OpusConfig sideConfig(OpusConfig c, uint32_t bitrate) {
    c.channels = 1;
    c.bitrate = bitrate;
    c.vbr = false;
    c.dtx = true;
    c.inband_fec = false;
    c.dred_frames = 0;
    return c;
}

/** A packet of the one TOC byte: a mono frame of no data, which a decoder
 *  conceals from what it played before, here silence. SILK narrowband has the
 *  durations from 10 ms on, CELT the shorter ones. */
uint8_t emptyPacket(float frame_ms) {
    const int tenths = static_cast<int>(frame_ms * 10.0f + 0.5f);
    const int config = tenths == 25  ? 16
                     : tenths == 50  ? 17
                     : tenths == 100 ? 0
                     : tenths == 200 ? 1
                     : tenths == 400 ? 2 : 3;
    return static_cast<uint8_t>(config << 3);
}

} // namespace

StereoEncoder::StereoEncoder(const OpusConfig& stream, uint32_t mid_bitrate,
                             uint32_t side_bitrate)
    : mid_(midConfig(stream, mid_bitrate)),
      side_(sideConfig(stream, side_bitrate)),
      mid_pcm_(mid_.config().frameSamples()),
      side_pcm_(mid_.config().frameSamples()),
      hangover_frames_(static_cast<uint32_t>(
          std::ceil(kHangoverMs / stream.frame_ms))),
      empty_packet_(emptyPacket(stream.frame_ms)) {}

bool StereoEncoder::encode(const float* interleaved, StereoFrame& out) {
    float peak = 0.0f;
    for (size_t i = 0; i < mid_pcm_.size(); ++i) {
        const float l = interleaved[2 * i], r = interleaved[2 * i + 1];
        mid_pcm_[i] = 0.5f * (l + r);
        side_pcm_[i] = 0.5f * (l - r);
        peak = std::fmax(peak, std::fabs(side_pcm_[i]));
    }
    out.pair = pair_++;
    const bool mid_ok = mid_.encode(mid_pcm_.data(), out.mid);
    // The Side encoder runs through silence too, so that its state is current.
    const bool side_ok = side_.encode(side_pcm_.data(), out.side);

    if (peak >= kSilentPeak) quiet_frames_ = 0;
    else if (quiet_frames_ <= hangover_frames_) ++quiet_frames_;
    if (quiet_frames_ > hangover_frames_) out.side.assign(1, empty_packet_);
    return mid_ok && side_ok;
}

} // namespace gw
