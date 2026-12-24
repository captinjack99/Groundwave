#include "../include/stereo_decoder.hpp"

#include <opus/opus.h>

#include <algorithm>
#include <cmath>

namespace gw {

StereoDecoder::StereoDecoder(const OpusConfig& cfg)
    : cfg_(cfg), frame_ms_(cfg.frame_ms) {
    cfg_.channels = 1;
    one_ = std::make_unique<OpusAudioDecoder>(cfg_);
}

void StereoDecoder::readDuration(const uint8_t* packet, size_t len) {
    if (!packet || len == 0) return;
    const int count = opus_packet_get_nb_frames(packet, static_cast<opus_int32>(len));
    const int each = opus_packet_get_samples_per_frame(packet, 48000);
    if (count <= 0 || each <= 0 || count * each > 5760) return;   // 120 ms, Opus's most
    frame_ms_ = static_cast<float>(count * each) / 48.f;
}

size_t StereoDecoder::toFrames(size_t frames, std::vector<float>& lr) {
    lr.resize(frames * 2);
    if (two_) {
        std::copy(pcm_.begin(), pcm_.begin() + static_cast<std::ptrdiff_t>(frames * 2), lr.begin());
    } else {
        for (size_t i = 0; i < frames; ++i) lr[2 * i] = lr[2 * i + 1] = pcm_[i];
    }
    const size_t fade = old_.size() / 2;
    for (size_t i = 0; i < frames && faded_ < fade; ++i, ++faded_) {
        const float t = (static_cast<float>(faded_) + 0.5f) / static_cast<float>(fade) *
                        1.57079632679f;
        for (size_t c = 0; c < 2; ++c)
            lr[2 * i + c] = old_[2 * faded_ + c] * std::cos(t) + lr[2 * i + c] * std::sin(t);
    }
    return frames;
}

size_t StereoDecoder::decode(const uint8_t* packet, size_t len, std::vector<float>& lr) {
    readDuration(packet, len);
    const bool wide = isStereoPacket(packet, len);
    if (wide && !two_) {
        if (used_) {
            one_->setFrameMs(10.f);
            const size_t n = one_->decodePLC(pcm_);
            old_.resize(n * 2);
            for (size_t i = 0; i < n; ++i) old_[2 * i] = old_[2 * i + 1] = pcm_[i];
            faded_ = 0;
        }
        OpusConfig wide_cfg = cfg_;
        wide_cfg.channels = 2;
        wide_cfg.frame_ms = frame_ms_;
        two_ = std::make_unique<OpusAudioDecoder>(wide_cfg);
    }
    current().setFrameMs(frame_ms_);
    const size_t n = current().decode(packet, len, pcm_);
    if (n == 0) {
        lr.clear();
        return 0;
    }
    used_ = true;
    if (wide) mono_run_ = 0;
    else if (mono_run_ < SIZE_MAX - n) mono_run_ += n;
    return toFrames(n, lr);
}

size_t StereoDecoder::decodePLC(std::vector<float>& lr) {
    current().setFrameMs(frame_ms_);
    const size_t n = current().decodePLC(pcm_);
    if (n == 0) {
        lr.clear();
        return 0;
    }
    return toFrames(n, lr);
}

size_t StereoDecoder::decodeFromFEC(const uint8_t* next_packet, size_t len,
                                    std::vector<float>& lr) {
    readDuration(next_packet, len);
    current().setFrameMs(frame_ms_);
    const size_t n = current().decodeFromFEC(next_packet, len, pcm_);
    if (n == 0) {
        lr.clear();
        return 0;
    }
    return toFrames(n, lr);
}

size_t StereoDecoder::decodeFromDRED(const uint8_t* recv_packet, size_t len, int lost,
                                     std::vector<float>& lr) {
    readDuration(recv_packet, len);
    current().setFrameMs(frame_ms_);
    const size_t filled = current().decodeFromDRED(recv_packet, len, lost, pcm_);
    toFrames(pcm_.size() / (two_ ? 2u : 1u), lr);
    return filled;
}

} // namespace gw
