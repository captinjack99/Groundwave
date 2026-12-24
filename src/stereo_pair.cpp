/**
 * @file stereo_pair.cpp
 * @brief The pair hold queue and the Mid/Side mixer.
 */
#include "stereo_pair.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace gw {

namespace {

constexpr size_t kMainSpare = 8;     // packets one container may add past the hold
constexpr size_t kSideSpare = 48;    // Sides ahead of their Mids
constexpr uint32_t kPastWindow = 1024;

constexpr float kFallPerSample = 1.0f / 960.0f;      // 1 in 20 ms
constexpr float kRisePerSample = 1.0f / 2400.0f;     // 1 in 50 ms
constexpr float kOnsetPerSample = 1.0f / 48000.0f;   // 1 in 1 s
constexpr float kPowerSmoothing = 1.0f / 48000.0f;   // 1 s average
constexpr float kMeasureWeight = 0.9f;
constexpr float kDefaultLevel = 0.31622777f;         // -10 dB
constexpr uint64_t kDefaultAfter = 30u * 48000u;
// Factors per sample: 20 dB/s towards a measured level, 1 dB/s to the default.
constexpr float kLevelStep = 1.0000479716f;
constexpr float kDefaultStep = 1.0000023983f;
constexpr float kHalfPi = 1.57079632679f;

float towards(float value, float target, float factor) {
    if (value < target) return std::min(target, value * factor);
    return std::max(target, value / factor);
}

} // namespace

// ---------------------------------------------------------------------------
// PairQueue
// ---------------------------------------------------------------------------

PairQueue::PairQueue(size_t max_hold)
    : main_(max_hold + kMainSpare), sides_(max_hold + kSideSpare),
      max_hold_(max_hold) {}

void PairQueue::setHold(size_t hold) { hold_ = std::min(hold, max_hold_); }

bool PairQueue::isPast(uint32_t pair) const {
    return have_left_ && pair <= left_ && left_ - pair < kPastWindow;
}

bool PairQueue::pushMain(const PairPacket& packet, const uint8_t* data,
                         size_t len) {
    if (len > kMaxPacketBytes) return false;
    if (count_ == main_.size()) {
        head_ = (head_ + 1) % main_.size();
        --count_;
        ++overflows_;
    }
    Slot& s = main_[(head_ + count_) % main_.size()];
    s.packet = packet;
    s.len = len;
    if (len) std::memcpy(s.data.data(), data, len);
    ++count_;
    return true;
}

bool PairQueue::pushSide(const PairPacket& packet, const uint8_t* data,
                         size_t len, float confidence) {
    if (len > kMaxPacketBytes) return false;
    if (packet.pair_known && isPast(packet.pair)) {
        ++side_late_;
        return true;
    }
    // A free slot, or else the oldest one.
    Slot* slot = &sides_[0];
    for (Slot& s : sides_) {
        if (!s.used) { slot = &s; break; }
        if (s.order < slot->order) slot = &s;
    }
    slot->used = true;
    slot->order = order_++;
    slot->packet = packet;
    slot->len = len;
    slot->confidence = confidence;
    if (len) std::memcpy(slot->data.data(), data, len);
    return true;
}

void PairQueue::amendMain(const PairPacket& packet) {
    for (size_t i = 0; i < count_; ++i) {
        Slot& s = main_[(head_ + i) % main_.size()];
        if (s.packet.tag == packet.tag) s.packet = packet;
    }
}

void PairQueue::amendSide(const PairPacket& packet) {
    for (Slot& s : sides_) {
        if (!s.used || s.packet.tag != packet.tag) continue;
        s.packet = packet;
        if (packet.pair_known && isPast(packet.pair)) {
            ++side_late_;
            s.used = false;
        }
    }
}

bool PairQueue::pop(Out& out, bool drain) {
    if (count_ == 0 || (!drain && count_ <= hold_)) return false;
    Slot& m = main_[head_];
    head_ = (head_ + 1) % main_.size();
    --count_;

    out = Out{};
    out.packet = m.packet;
    out.data = m.data.data();
    out.len = m.len;
    if (m.packet.role != PacketRole::Mid) {
        have_left_ = false;           // a later pair stream counts afresh
        return true;
    }
    if (!m.packet.pair_known) return true;
    have_left_ = true;
    left_ = m.packet.pair;
    for (Slot& s : sides_) {
        if (!s.used || !s.packet.pair_known) continue;
        if (s.packet.pair == left_) {
            out.side = s.data.data();
            out.side_len = s.len;
            out.confidence = s.confidence;
            s.used = false;
        } else if (isPast(s.packet.pair)) {
            s.used = false;           // its Mid was lost
        }
    }
    return true;
}

void PairQueue::reset() {
    for (Slot& s : sides_) s.used = false;
    head_ = count_ = 0;
    have_left_ = false;
    side_late_ = overflows_ = 0;
}

// ---------------------------------------------------------------------------
// SideMixer
// ---------------------------------------------------------------------------

SideMixer::SideMixer() : recon_(kSampleRate), g_(kDefaultLevel) {
    synth_.reserve(kChunk);
}

void SideMixer::reset() {
    recon_.reset();
    history_pos_ = history_count_ = mirror_ = 0;
    pair_ = false;
    w_ = 0.0f;
    fade_ = 1.0f;
    onset_ = 0.0f;
    g_ = kDefaultLevel;
    power_received_ = power_synth_ = 0.0f;
    without_side_ = 0;
}

void SideMixer::synthesize(const float* mid, size_t n) {
    recon_.process(mid, n, synth_);
}

/** The Side continued past its end by point reflection about the last sample,
 *  which keeps value and slope. */
float SideMixer::mirrored() {
    if (history_count_ == 0) return 0.0f;
    const size_t last = (history_pos_ + kHistory - 1) % kHistory;
    const size_t back = std::min(++mirror_, history_count_ - 1);
    return 2.0f * history_[last] - history_[(last + kHistory - back) % kHistory];
}

float SideMixer::sideSample(float x, float synth) const {
    const float a = w_ * kHalfPi;
    return fade_ * (std::sin(a) * x + g_ * onset_ * std::cos(a) * synth);
}

void SideMixer::processPair(const float* mid, const float* side,
                            float confidence, size_t n, float* left,
                            float* right) {
    if (!pair_) {
        reset();
        pair_ = true;
    }
    float target = 0.0f;
    if (side && confidence > 0.0f) target = std::min(confidence, 1.0f);

    for (size_t done = 0; done < n;) {
        const size_t len = std::min(n - done, kChunk);
        synthesize(mid + done, len);
        for (size_t i = 0; i < len; ++i) {
            const size_t at = done + i;
            w_ += std::max(-kFallPerSample,
                           std::min(kRisePerSample, target - w_));
            float x;
            if (side) {
                x = side[at];
                history_[history_pos_] = x;
                history_pos_ = (history_pos_ + 1) % kHistory;
                if (history_count_ < kHistory) ++history_count_;
                mirror_ = 0;
            } else {
                x = w_ > 0.0f ? mirrored() : 0.0f;
            }
            const float s = synth_[i];
            if (side && w_ > kMeasureWeight) {
                power_received_ += kPowerSmoothing * (x * x - power_received_);
                power_synth_ += kPowerSmoothing * (s * s - power_synth_);
                if (power_synth_ > 1e-10f) {
                    const float ratio = std::sqrt(power_received_ / power_synth_);
                    g_ = towards(g_, std::max(1e-3f, std::min(1.0f, ratio)),
                                 kLevelStep);
                }
            }
            if (side && w_ > 0.0f) {
                without_side_ = 0;
            } else if (++without_side_ > kDefaultAfter) {
                g_ = towards(g_, kDefaultLevel, kDefaultStep);
                power_received_ = power_synth_ = 0.0f;
            }
            onset_ = std::min(1.0f, onset_ + kOnsetPerSample);
            fade_ = std::min(1.0f, fade_ + kFallPerSample);
            const float out = sideSample(x, s);
            const float m = mid[at];
            left[at] = m + out;
            right[at] = m - out;
        }
        done += len;
    }
    // In silence the powers fall for ever, and numbers that small are slow to work with.
    if (power_received_ < 1e-20f) power_received_ = 0.0f;
    if (power_synth_ < 1e-20f) power_synth_ = 0.0f;
}

void SideMixer::ordinary(const float* in, size_t channels, size_t n,
                         float* left, float* right) {
    size_t at = 0;
    while (pair_ && at < n) {
        const size_t len = std::min(n - at, kChunk);
        for (size_t i = 0; i < len; ++i) {
            const float* f = in + (at + i) * channels;
            mono_[i] = channels == 2 ? 0.5f * (f[0] + f[1]) : f[0];
        }
        synthesize(mono_.data(), len);
        size_t i = 0;
        for (; i < len; ++i) {
            fade_ -= kFallPerSample;
            if (fade_ <= 0.0f) break;
            const float x = w_ > 0.0f ? mirrored() : 0.0f;
            const float s = sideSample(x, synth_[i]);
            const float* f = in + (at + i) * channels;
            left[at + i] = f[0] + s;
            right[at + i] = f[channels - 1] - s;
        }
        at += i;
        if (i < len) reset();
    }
    for (; at < n; ++at) {
        left[at] = in[at * channels];
        right[at] = in[at * channels + channels - 1];
    }
}

void SideMixer::processOrdinary(const float* mono, size_t n, float* left,
                                float* right) {
    ordinary(mono, 1, n, left, right);
}

void SideMixer::processStereo(const float* interleaved, size_t n, float* left,
                              float* right) {
    ordinary(interleaved, 2, n, left, right);
}

} // namespace gw
