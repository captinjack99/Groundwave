#include "../include/stereo_decoder.hpp"
#include "../include/stereo_form.hpp"

#include <opus/opus.h>

#include <algorithm>
#include <cmath>

namespace gw {

StereoDecoder::StereoDecoder(const OpusConfig& cfg)
    : cfg_(cfg), frame_ms_(cfg.frame_ms), queue_(std::make_unique<PairQueue>(0)) {
    cfg_.channels = 1;
    one_ = std::make_unique<OpusAudioDecoder>(cfg_);
}

/** Duration of a packet in ms, 0 when its first byte makes no sense. */
static float packetMs(const uint8_t* packet, size_t len) {
    if (!packet || len == 0) return 0.f;
    const int count = opus_packet_get_nb_frames(packet, static_cast<opus_int32>(len));
    const int each = opus_packet_get_samples_per_frame(packet, 48000);
    if (count <= 0 || each <= 0 || count * each > 5760) return 0.f;   // 120 ms, Opus's most
    return static_cast<float>(count * each) / 48.f;
}

void StereoDecoder::readDuration(const uint8_t* packet, size_t len) {
    if (const float ms = packetMs(packet, len); ms > 0.f) frame_ms_ = ms;
}

void StereoDecoder::lose(double packets) {
    if (!(packets > 0.0)) return;
    lost_part_ += packets;
    const double whole = std::floor(lost_part_ + 1e-9);
    if (whole < 1.0) return;
    lost_part_ = std::max(0.0, lost_part_ - whole);
    lost_run_ = static_cast<int>(std::min(static_cast<double>(MAX_RECOVER_PACKETS), lost_run_ + whole));
}

void StereoDecoder::loseGap(double seconds, double link_bytes_per_second) {
    if (!(seconds > 0.0)) return;
    if (link_bytes_per_second > 0.0 && arriving_bytes_ > 0)
        seconds += static_cast<double>(arriving_bytes_ + kPacketOverheadBytes) / link_bytes_per_second;
    lose(seconds * 1000.0 / frameMs());
}

void StereoDecoder::updateHold(std::vector<float>& lr, bool other_duration) {
    const size_t want = hold_ ? hold_(static_cast<double>(arriving_ms_) / 1000.0) : 0;
    const size_t have = queue_->hold();
    if (want == have && (want == 0 || !other_duration)) return;
    const double per_ms = static_cast<double>(cfg_.sample_rate) / 1000.0;
    double late_ms;
    if (want > capacity_ || other_duration) {
        // A hold is a time, and the packets held are of the old duration: they
        // play now.
        const size_t before = lr.size();
        while (queue_->size() > 0) (void)drainOne(lr);
        late_ms = static_cast<double>(want) * arriving_ms_ - static_cast<double>((lr.size() - before) / 2) / per_ms;
    } else {
        late_ms = (static_cast<double>(want) - static_cast<double>(have)) * arriving_ms_;
    }
    if (want > capacity_) {
        totals_.sides_late += queue_->sideLate();
        queue_ = std::make_unique<PairQueue>(want);
        lost_before_.clear();
        capacity_ = want;
    }
    queue_->setHold(want);
    // What plays from now on is late by that much. Never more of it than the
    // stream has played lately, however often its packets change.
    if (!fill_) return;
    may_conceal_ms_ -= static_cast<double>(conceal(std::min(late_ms, may_conceal_ms_), lr)) / per_ms;
}

size_t StereoDecoder::conceal(double ms, std::vector<float>& lr) {
    if (!used_) return 0;
    const size_t before = lr.size();
    const float step = std::min(frame_ms_, 20.f);
    for (; ms > 0.5 * static_cast<double>(step); ms -= static_cast<double>(step)) {
        current().setFrameMs(step);
        const size_t n = current().decodePLC(pcm_);
        if (n == 0) break;
        if (program_ == Program::Pair) {
            // Nothing was lost: the Side goes on with its Mid, at the weight it had.
            const SideState was = side_state_;
            const float* s = lostSide(n);
            putPair(pcm_.data(), s, s ? side_confidence_ : 0.f, n, lr);
            side_state_ = was;
        } else {
            put(n, true, lr);
        }
    }
    return (lr.size() - before) / 2;
}

size_t StereoDecoder::receive(const LinkPacket& packet, std::vector<float>& lr) {
    if (packet.data.empty()) return 0;
    const size_t before = lr.size();
    const uint8_t* data = packet.data.data();
    const size_t   len  = packet.data.size();
    PairPacket p;
    p.tag        = packet.tag;
    p.role       = packet.role;
    p.pair_known = packet.pair_known;
    p.pair       = packet.pair;
    if (std::exchange(new_link_, false)) {
        while (queue_->size() > 0) (void)drainOne(lr);   // one that is refused does not end it
        totals_.sides_late += queue_->sideLate();
        queue_->reset();
        lost_before_.clear();
        have_pair_ = false;
    }
    // Numbers that begin again are a new pair stream.
    if (p.pair_known && have_pair_ && p.pair < last_pair_ && queue_->size() == 0 &&
        queue_->hold() == 0) {
        totals_.sides_late += queue_->sideLate();
        queue_->reset();
        have_pair_ = false;
    }
    const bool side = p.role == PacketRole::Side;
    // The queue is made for the hold by the first packet that states a
    // duration, a Side too: the Sides of a frame come before its Mids, and have
    // to find their room. A Side's 1-byte marker states none. Later only what is
    // played states a new one: the Sides of another duration come while the last
    // Mids of the old one still do, and the hold would go back and forth.
    const float ms = side && (len == 1 || arriving_ms_ > 0.f) ? 0.f : packetMs(data, len);
    if ((hold_changed_ && !side) || (ms > 0.f && (hold_changed_ || ms != arriving_ms_))) {
        const bool other = ms > 0.f && ms != arriving_ms_;
        if (ms > 0.f) arriving_ms_ = ms;
        hold_changed_ = false;
        updateHold(lr, other);
    }
    if (side) {
        (void)queue_->pushSide(p, data, len, packet.confidence);
        return (lr.size() - before) / 2;
    }
    arriving_bytes_ = len;
    if (!queue_->pushMain(p, data, len)) return (lr.size() - before) / 2;
    if (p.role == PacketRole::Mid && p.pair_known) {
        have_pair_ = true;
        last_pair_ = p.pair;
    }
    lost_before_.push_back(std::exchange(lost_run_, 0));
    PairQueue::Out out;
    while (queue_->pop(out)) (void)play(out, lr);
    return (lr.size() - before) / 2;
}

size_t StereoDecoder::drainOne(std::vector<float>& lr) {
    PairQueue::Out out;
    return queue_->pop(out, true) ? play(out, lr) : 0;
}

size_t StereoDecoder::play(const PairQueue::Out& out, std::vector<float>& lr) {
    const size_t before = lr.size();
    int lost = 0;
    if (!lost_before_.empty()) {
        lost = lost_before_.front();
        lost_before_.pop_front();
    }
    const bool mid  = out.packet.role == PacketRole::Mid;
    const bool wide = !mid && isStereoPacket(out.data, out.len);
    const bool back = mid && use_two_;
    // The redundancy of a Mid is no use to the two-channel decoder.
    if (lost > 0) recover(out, lost, !back, lr);
    if (back || (wide && !use_two_)) change(wide);

    readDuration(out.data, out.len);
    current().setFrameMs(frame_ms_);
    const size_t n = current().decode(out.data, out.len, pcm_);
    if (n == 0) {
        ++totals_.rejected;
        return (lr.size() - before) / 2;
    }
    used_ = true;
    may_conceal_ms_ = std::min(may_conceal_ms_ + static_cast<double>(n) * 1000.0 / cfg_.sample_rate, kMostConcealedMs);
    if (mid && program_ != Program::Pair) {
        weights_.clear();
        weighed_ = 0;
        rising_ = true;
        mono_run_ = SIZE_MAX;
        side_state_ = SideState::Rest;
    }
    program_ = mid ? Program::Pair : use_two_ ? Program::Wide : Program::Mono;
    if (mid) {
        ++totals_.pairs;
        float confidence = 0.f;
        const float* s = side(out, n, confidence);
        putPair(pcm_.data(), s, confidence, n, lr);
    } else {
        if (wide) mono_run_ = 0;
        else if (mono_run_ < SIZE_MAX - n) mono_run_ += n;
        put(n, false, lr);
    }
    return (lr.size() - before) / 2;
}

void StereoDecoder::recover(const PairQueue::Out& out, int lost, bool from_packet,
                            std::vector<float>& lr) {
    int remaining = lost;
    if (from_packet && current().dredAvailable()) {
        readDuration(out.data, out.len);
        current().setFrameMs(frame_ms_);
        // The packets it filled, from redundancy or by concealing the older
        // ones: either none (the decoder is untouched) or all of them.
        const size_t filled = current().decodeFromDRED(out.data, out.len, lost, pcm_);
        if (filled > 0 && !pcm_.empty()) {
            dred_packets_ += current().lastDredFrames();
            put(pcm_.size() / (use_two_ ? 2u : 1u), true, lr);
            remaining = filled >= static_cast<size_t>(lost) ? 0 : lost - static_cast<int>(filled);
        }
    }
    if (remaining <= 0) return;
    // The older packets are concealed; the newest comes from the in-band copy
    // in this packet.
    for (int k = 0; k < (from_packet ? remaining - 1 : remaining); ++k) {
        current().setFrameMs(frame_ms_);
        const size_t n = current().decodePLC(pcm_);
        if (n > 0) put(n, true, lr);
    }
    if (!from_packet) return;
    readDuration(out.data, out.len);
    current().setFrameMs(frame_ms_);
    const size_t n = current().decodeFromFEC(out.data, out.len, pcm_);
    if (n > 0) put(n, true, lr);
}

void StereoDecoder::change(bool two) {
    if (used_) {
        current().setFrameMs(10.f);
        const size_t n = current().decodePLC(pcm_);
        old_.clear();
        faded_ = 0;
        std::vector<float> tail;
        if (program_ == Program::Pair) {
            const float confidence = side_state_ == SideState::Live ? side_confidence_ : 0.f;
            putPair(pcm_.data(), lostSide(n), confidence, n, tail);
        } else {
            put(n, true, tail);
        }
        old_ = std::move(tail);
    }
    if (mix_) mix_->reset();
    side_state_ = SideState::Rest;
    if (two) {
        OpusConfig wide_cfg = cfg_;
        wide_cfg.channels = 2;   // at the configured duration: a packet may have one that no encoder is given
        two_ = std::make_unique<OpusAudioDecoder>(wide_cfg);
    } else {
        one_->reset();
    }
    use_two_ = two;
    program_ = two ? Program::Wide : Program::Mono;
}

/** The Side for `n` samples of Mid: decoded, silent, or, for the first one that
 *  is missing, concealed. Null when there is none. */
const float* StereoDecoder::side(const PairQueue::Out& out, size_t n, float& confidence) {
    confidence = 0.f;
    if (out.side && out.side_len == 1) {
        if (out.side[0] == kCarrierSideSilent) {
            side_pcm_.assign(n, 0.f);
            side_state_ = SideState::Silent;
            confidence = side_confidence_ = out.confidence;
            return side_pcm_.data();
        }
        if (out.side[0] != kCarrierSideNotSent) ++sides_refused_;
    } else if (out.side && out.side_len > 1) {
        if (!side_) side_ = std::make_unique<OpusAudioDecoder>(cfg_);
        side_->setFrameMs(frame_ms_);
        if (side_->decode(out.side, out.side_len, side_pcm_) == n) {
            side_state_ = SideState::Live;
            confidence = side_confidence_ = out.confidence;
            return side_pcm_.data();
        }
        ++sides_refused_;
    }
    ++totals_.sides_lost;
    return lostSide(n);
}

const float* StereoDecoder::lostSide(size_t n) {
    const SideState was = std::exchange(side_state_, SideState::Rest);
    if (was == SideState::Silent) {
        side_pcm_.assign(n, 0.f);
        return side_pcm_.data();
    }
    if (was != SideState::Live) return nullptr;
    side_->setFrameMs(static_cast<float>(n) / 48.f);
    return side_->decodePLC(side_pcm_) == n ? side_pcm_.data() : nullptr;
}

void StereoDecoder::put(size_t n, bool concealed, std::vector<float>& lr) {
    if (concealed && program_ == Program::Pair) {
        // Only the first packet without a Side has a concealed one.
        const size_t each = std::max<size_t>(1, static_cast<size_t>(48.f * frame_ms_ + 0.5f));
        for (size_t at = 0; at < n; at += each) {
            const size_t len = std::min(each, n - at);
            putPair(pcm_.data() + at, lostSide(len), 0.f, len, lr);
        }
        return;
    }
    const size_t from = lr.size();
    lr.resize(from + 2 * n);
    float* o = lr.data() + from;
    if (use_two_) {
        std::copy(pcm_.begin(), pcm_.begin() + static_cast<std::ptrdiff_t>(2 * n), o);
    } else if (mix_) {
        l_.resize(n);
        r_.resize(n);
        mix_->processOrdinary(pcm_.data(), n, l_.data(), r_.data());
        for (size_t i = 0; i < n; ++i) {
            o[2 * i]     = l_[i];
            o[2 * i + 1] = r_[i];
        }
    } else {
        for (size_t i = 0; i < n; ++i) o[2 * i] = o[2 * i + 1] = pcm_[i];
    }
    fade(from, lr);
}

void StereoDecoder::putPair(const float* mid, const float* side, float confidence, size_t n,
                            std::vector<float>& lr) {
    if (!mix_) mix_ = std::make_unique<SideMixer>();
    l_.resize(n);
    r_.resize(n);
    if (received_only_) {
        const bool got = side != nullptr && confidence > 0.f;
        for (size_t i = 0; i < n; ++i) {
            const float s = got ? side[i] : 0.f;
            l_[i] = mid[i] + s;
            r_[i] = mid[i] - s;
        }
        noteWeight(n, got ? 1.f : 0.f);
        const size_t at = lr.size();
        lr.resize(at + 2 * n);
        for (size_t i = 0; i < n; ++i) {
            lr[at + 2 * i]     = l_[i];
            lr[at + 2 * i + 1] = r_[i];
        }
        fade(at, lr);
        return;
    }
    const float w0 = mix_->weight();
    mix_->processPair(mid, side, confidence, n, l_.data(), r_.data());
    const float w1 = mix_->weight();
    noteWeight(n, rising_ ? confidence : 0.5f * (w0 + w1));
    if (confidence <= 0.f || w1 >= 0.99f * confidence) rising_ = false;
    const size_t from = lr.size();
    lr.resize(from + 2 * n);
    for (size_t i = 0; i < n; ++i) {
        lr[from + 2 * i]     = l_[i];
        lr[from + 2 * i + 1] = r_[i];
    }
    fade(from, lr);
}

void StereoDecoder::fade(size_t from, std::vector<float>& lr) {
    const size_t length = old_.size() / 2;
    for (size_t i = from / 2; i < lr.size() / 2 && faded_ < length; ++i, ++faded_) {
        const float t = (static_cast<float>(faded_) + 0.5f) / static_cast<float>(length) *
                        1.57079632679f;
        for (size_t c = 0; c < 2; ++c)
            lr[2 * i + c] = old_[2 * faded_ + c] * std::cos(t) + lr[2 * i + c] * std::sin(t);
    }
}

StereoTotals StereoDecoder::totals() const {
    StereoTotals t = totals_;
    t.sides_late += queue_->sideLate();
    t.side_share = weight_frames_ > 0 ? weight_sum_ / static_cast<double>(weight_frames_) : 0.0;
    return t;
}

void StereoDecoder::noteWeight(size_t frames, float weight) {
    weight_sum_ += static_cast<double>(frames) * static_cast<double>(weight);
    weight_frames_ += frames;
    weights_.emplace_back(frames, weight);
    weighed_ += frames;
    while (weighed_ - weights_.front().first >= cfg_.sample_rate) {
        weighed_ -= weights_.front().first;
        weights_.pop_front();
    }
}

StreamImage StereoDecoder::image() const {
    StreamImage i;
    if (program_ == Program::None) return i;
    if (program_ != Program::Pair) {
        i.kind = mono_run_ < cfg_.sample_rate ? StreamAudio::Stereo : StreamAudio::Mono;
        return i;
    }
    double sum = 0.0;
    for (const auto& [frames, w] : weights_) sum += static_cast<double>(frames) * static_cast<double>(w);
    i.part = static_cast<float>(sum / static_cast<double>(std::max<size_t>(1, weighed_)));
    i.kind = i.part >= 0.95f ? StreamAudio::Stereo
           : i.part < 0.05f  ? StreamAudio::MonoSynthesized : StreamAudio::PartStereo;
    return i;
}

} // namespace gw
