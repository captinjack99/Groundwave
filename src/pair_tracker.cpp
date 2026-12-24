/**
 * @file pair_tracker.cpp
 * @brief One pair count a stream over both layers, mode changes, and breaks.
 */
#include "pair_tracker.hpp"

#include <opus/opus.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace gw {

namespace {

/** Amendments kept for a caller that does not ask for them. */
constexpr size_t kMaxAmended = 256;

/** The two layers are less than half a flag sequence apart, and a number this
 *  far from the others of its stream is a mistake. */
constexpr int64_t kFarOff = 64;

} // namespace

PairTracker::PairTracker(LinkDepacketizer& strong, LinkDepacketizer& weak) : reader_{&strong, &weak} {
    for (int l = 0; l < 2; ++l) {
        told_[l].owner = this;
        told_[l].layer = l;
        reader_[l]->setObserver(&told_[l]);
    }
}

PairTracker::~PairTracker() {
    for (LinkDepacketizer* r : reader_) r->setObserver(nullptr);
}

void PairTracker::reset() {
    for (Stream& s : streams_) {
        s.clock.reset();
        s.strong.reset();
        s.weak.reset();
        s.uniform.reset();
        s.frame_s = 0.020;
        s.layered = s.tied = s.same_count = s.any = s.any_side = false;
        s.shift = 0;
        s.broken = true;
        s.last = s.last_side = 0;
        s.last_s = s.lost_s = 0.0;
        s.n_waiting = 0;
        setDurations(s);
    }
    layered_ = false;
    now_ = step_ = 0.0;
    tag_ = sides_ = sides_numbered_ = 0;
    amended_.clear();
}

void PairTracker::setDurations(Stream& s) {
    s.strong.setPacketsPerContainer(container_s_[0] / s.frame_s);
    s.weak.setPacketsPerContainer(container_s_[1] / s.frame_s);
}

void PairTracker::setMode(bool layered, double strong_s, double weak_s) {
    if (layered == layered_ && strong_s == container_s_[0] && (!layered || weak_s == container_s_[1])) return;
    container_s_[0] = strong_s;
    if (layered) container_s_[1] = weak_s;
    for (Stream& s : streams_) {
        // Both layers count their containers from the first layered superframe on.
        if (layered && !layered_) {
            s.clock.reset();
            s.strong.reset();
            s.weak.reset();
        }
        setDurations(s);
    }
    layered_ = layered;
}

void PairTracker::restart() {
    for (Stream& s : streams_) {
        s.clock.reset();
        s.strong.reset();
        s.weak.reset();
        s.uniform.reset();
        if (s.tied) s.same_count = s.layered;
        s.tied = false;
        s.broken = true;
        s.any_side = false;
        s.n_waiting = 0;
    }
}

void PairTracker::container(int layer) {
    if (!layered_) return;   // a uniform mode's pairs lie in the order of their packets
    for (Stream& s : streams_) (layer ? s.weak : s.strong).container();
}

void PairTracker::lost(int layer, unsigned count) {
    for (Stream& s : streams_) {
        if (layer == 0) s.lost_s += count * container_s_[0];
        if (layered_) (layer ? s.weak : s.strong).lost(count);
        else if (layer == 0) s.uniform.lost();
    }
}

void PairTracker::gap(int layer) {
    for (Stream& s : streams_) {
        if (layered_) (layer ? s.weak : s.strong).gap();
        else if (layer == 0) s.uniform.lost();
    }
}

bool PairTracker::popAmended(PairAmendment& out) {
    if (amended_.empty()) return false;
    out = amended_.front();
    amended_.pop_front();
    return true;
}

void PairTracker::amend(uint8_t stream, int layer, const PairPacket& p) {
    if (reader_[layer]->amend(p)) return;
    if (amended_.size() == kMaxAmended) amended_.pop_front();
    amended_.push_back({stream, static_cast<uint8_t>(layer), p});
}

/** The strong layer's `count` is the first since the shift was lost. */
void PairTracker::tie(uint8_t stream, uint32_t count) {
    Stream& s = streams_[stream];
    if (!s.any) {
        s.shift = 0;
    } else {
        // The next number, and past it the frames that are missing: by the
        // containers lost at a change of kind, by the time after a break.
        // Packets come a frame at a time, so one frame is no gap, and a
        // container that held no packet is not a loss.
        const double missing = (s.broken ? now_ - s.last_s - step_ : s.lost_s) / s.frame_s;
        const int64_t next = static_cast<int64_t>(s.last) + 1 + std::llround(std::max(0.0, missing));
        if (s.same_count && s.layered) {
            // The flags give the count to a multiple of 64.
            const double turns = std::floor(static_cast<double>(next - s.shift - static_cast<int64_t>(count)) / 64.0 + 0.5);
            s.shift += 64 * static_cast<int64_t>(turns);
            while (static_cast<int64_t>(count) + s.shift <= static_cast<int64_t>(s.last)) s.shift += 64;
        } else {
            s.shift = next - static_cast<int64_t>(count);
        }
    }
    s.tied = true;
    s.same_count = s.broken = s.any_side = false;
}

/** The number of a Side from its count. False when it cannot be right. */
bool PairTracker::numberSide(Stream& s, PairPacket& p) {
    const int64_t n = static_cast<int64_t>(p.pair) + s.shift;
    const bool near = std::llabs(n - static_cast<int64_t>(s.last)) < kFarOff ||
                      (s.any_side && std::llabs(n - static_cast<int64_t>(s.last_side)) < kFarOff);
    if (n < 0 || !near) {
        p.pair_known = false;
        p.pair = 0;
        return false;
    }
    p.pair = static_cast<uint32_t>(n);
    s.any_side = true;
    s.last_side = p.pair;
    ++sides_numbered_;
    return true;
}

void PairTracker::packet(int layer, LinkPacket& p) {
    p.tag = ++tag_;
    const uint8_t stream = static_cast<uint8_t>(p.stream % kLinkMaxStreams);
    Stream& s = streams_[stream];
    // A packet of one byte is a marker, not an Opus packet.
    const bool opus = p.data.size() > 1;
    if (layer == 0 && opus) {
        const int samples = opus_packet_get_nb_samples(p.data.data(), static_cast<opus_int32>(p.data.size()), 48000);
        const double seconds = samples / 48000.0;
        if (samples > 0 && seconds != s.frame_s) {
            s.frame_s = seconds;
            setDurations(s);
        }
    }

    PairResult r;
    if (p.layered)
        r = (layer ? s.weak : s.strong).push(p.flags, opus && opus_packet_get_nb_channels(p.data.data()) == 2, p.tag);
    else
        r = s.uniform.push(p.flags, p.tag);
    if (r.now.role == PacketRole::Side) ++sides_;

    if (layer == 0) {
        if (p.layered != s.layered) {      // another count from here on
            s.broken = s.broken && !s.tied;
            s.tied = s.same_count = false;
            s.layered = p.layered;
        }
        // The first Mid in it with a count.
        const PairPacket* first = nullptr;
        for (size_t i = 0; i < r.n_amended && !first; ++i)
            if (r.amended[i].pair_known) first = &r.amended[i];
        if (!first && r.now.pair_known) first = &r.now;
        if (first) {
            if (s.tied && s.any && static_cast<int64_t>(first->pair) + s.shift <= static_cast<int64_t>(s.last)) {
                s.tied = false;            // a new pair stream counts from 0 again
                s.broken = true;
            }
            if (!s.tied) tie(stream, first->pair);
            s.last = static_cast<uint32_t>(static_cast<int64_t>(r.now.pair) + s.shift);
            s.last_s = now_;
            s.lost_s = 0.0;
            s.any = true;
        } else if (s.layered && s.tied && !s.strong.isPair()) {
            s.tied = false;                // an ordinary stream now
            s.broken = true;
        }
        const auto numbered = [&](PairPacket q) {
            if (q.pair_known) q.pair = static_cast<uint32_t>(static_cast<int64_t>(q.pair) + s.shift);
            if (q.pair_known && q.role == PacketRole::Side) ++sides_numbered_;
            return q;
        };
        for (size_t i = 0; i < r.n_amended; ++i) amend(stream, 0, numbered(r.amended[i]));
        r.now = numbered(r.now);
        if (first && s.layered) {
            for (size_t i = 0; i < s.n_waiting; ++i)
                if (numberSide(s, s.waiting[i])) amend(stream, 1, s.waiting[i]);
            s.n_waiting = 0;
        }
    } else {
        const auto take = [&](PairPacket q, bool now) {
            if (s.layered && s.tied) {
                if (numberSide(s, q) && !now) amend(stream, 1, q);
            } else {
                if (s.n_waiting == s.waiting.size()) {
                    std::move(s.waiting.begin() + 1, s.waiting.end(), s.waiting.begin());
                    --s.n_waiting;
                }
                s.waiting[s.n_waiting++] = q;
                q.pair_known = false;
                q.pair = 0;
            }
            return q;
        };
        for (size_t i = 0; i < r.n_amended; ++i)
            if (r.amended[i].pair_known) take(r.amended[i], false);
        if (r.now.pair_known) r.now = take(r.now, true);
    }
    p.role = r.now.role;
    p.pair_known = r.now.pair_known;
    p.pair = r.now.pair;
}

} // namespace gw
