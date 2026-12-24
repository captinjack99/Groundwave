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

} // namespace

StereoEncoder::StereoEncoder(const OpusConfig& stream, uint32_t mid_bitrate,
                             uint32_t side_bitrate)
    : mid_(midConfig(stream, mid_bitrate)),
      side_(sideConfig(stream, side_bitrate)),
      mid_pcm_(mid_.config().frameSamples()),
      side_pcm_(mid_.config().frameSamples()),
      hangover_frames_(static_cast<uint32_t>(
          std::ceil(kHangoverMs / stream.frame_ms))) {}

void StereoEncoder::setBitrates(uint32_t mid_bitrate, uint32_t side_bitrate) {
    if (mid_.config().bitrate != mid_bitrate) mid_.setBitrate(mid_bitrate);
    if (side_.config().bitrate != side_bitrate) side_.setBitrate(side_bitrate);
}

/** Fills mid_pcm_ and side_pcm_. Returns the peak of the Side. */
float StereoEncoder::split(const float* interleaved) {
    float peak = 0.0f;
    for (size_t i = 0; i < mid_pcm_.size(); ++i) {
        const float l = interleaved[2 * i], r = interleaved[2 * i + 1];
        mid_pcm_[i] = 0.5f * (l + r);
        side_pcm_[i] = 0.5f * (l - r);
        peak = std::fmax(peak, std::fabs(side_pcm_[i]));
    }
    return peak;
}

bool StereoEncoder::encodeMono(const float* interleaved, std::vector<uint8_t>& packet) {
    (void)split(interleaved);
    pair_ = 0;
    in_pairs_ = false;
    return mid_.encode(mid_pcm_.data(), packet);
}

bool StereoEncoder::encode(const float* interleaved, StereoFrame& out) {
    const float peak = split(interleaved);
    out.pair = pair_++;
    in_pairs_ = true;
    const bool mid_ok = mid_.encode(mid_pcm_.data(), out.mid);
    // The Side encoder runs through silence too, so that its state is current.
    const bool side_ok = side_.encode(side_pcm_.data(), out.side);

    if (peak >= kSilentPeak) quiet_frames_ = 0;
    else if (quiet_frames_ <= hangover_frames_) ++quiet_frames_;
    // Opus returns 1 or 2 bytes when it leaves a frame out.
    if (quiet_frames_ > hangover_frames_ || out.side.size() <= 2)
        out.side.assign(1, kCarrierSideSilent);
    return mid_ok && side_ok;
}

} // namespace gw
