/**
 * @file layer_pairing.cpp
 * @brief Numbering of Mid and Side packets from the flag sequence.
 */
#include "layer_pairing.hpp"

#include <cmath>

namespace gw {

namespace {

/** Bit r set where the sequence holds `flags` at r. */
uint64_t positionsOf(uint8_t flags) {
    uint64_t mask = 0;
    for (unsigned r = 0; r < 64; ++r)
        if (kPairFlagSequence[r] == flags) mask |= uint64_t{1} << r;
    return mask;
}

bool single(uint64_t mask) { return mask != 0 && (mask & (mask - 1)) == 0; }

unsigned lowest(uint64_t mask) {
    unsigned r = 0;
    while (!(mask & 1u)) { mask >>= 1; ++r; }
    return r;
}

/** The number congruent to r mod 64 nearest `expected`, never negative. */
uint32_t nearest(unsigned r, double expected) {
    double n = r + 64.0 * std::floor((expected - r) / 64.0 + 0.5);
    while (n < 0.0) n += 64.0;
    return static_cast<uint32_t>(n);
}

} // namespace

PairNumberer::PairNumberer(PairClock& clock, int layer,
                           double packets_per_container, unsigned slack)
    : clock_(&clock), weak_(layer == kWeakLayer), ppc_(packets_per_container),
      slack_(slack) {}

void PairNumberer::advance(size_t containers) {
    base_ += ppc_ * static_cast<double>(containers);
    index_ = 0;
}

void PairNumberer::container() {
    // The first container is position 0.
    if (started_) advance(1);
    else index_ = 0;
    started_ = true;
}

void PairNumberer::lost(size_t containers) {
    if (containers == 0) return;
    advance(started_ ? containers : containers - 1);
    started_ = true;
    breakRun();
}

void PairNumberer::breakRun() {
    n_held_ = 0;
    candidates_ = 0;
    numbered_ = false;
    run_nonzero_ = false;
    zeros_ = 0;
}

void PairNumberer::reset() {
    breakRun();
    base_ = 0.0;
    index_ = 0;
    started_ = false;
    pair_ = false;
    anchored_ = false;
}

void PairNumberer::anchor(uint32_t n, double pos) {
    anchored_ = true;
    anchor_n_ = n;
    anchor_pos_ = pos;
    if (term_ != clock_->term) return;
    clock_->set = true;
    clock_->offset = static_cast<double>(n) - pos;
}

PairResult PairNumberer::push(uint8_t flags, bool opus_stereo, uint64_t tag) {
    PairResult out;
    out.now.tag = tag;
    flags &= 3u;
    const double pos = position();
    ++index_;
    // After a pause of half a cycle the flags of another count can go on from
    // the last one's by chance.
    if (numbered_ && pos - anchor_pos_ > 32.0) breakRun();
    zeros_ = flags == 0 ? zeros_ + 1 : 0;

    if (!weak_) {
        if (opus_stereo || zeros_ >= 4) {
            // An ordinary stream. Packets of this run taken for Mids were not.
            // The clock stays: the weak layer may have fixed the numbers of
            // the next pair stream by it already.
            if (pair_) {
                for (size_t i = 0; i < n_held_; ++i) {
                    if (held_[i].reported_mid && held_[i].flags == 0) {
                        PairPacket& a = out.amended[out.n_amended++];
                        a.tag = held_[i].tag;
                    }
                }
                anchored_ = false;
            }
            pair_ = false;
            candidates_ = 0;
            numbered_ = false;
            run_nonzero_ = false;
            // Keep the last zeros: a pair stream may start right after them.
            if (opus_stereo) {
                n_held_ = 0;
                zeros_ = 0;
                return out;
            }
        } else if (flags != 0) {
            pair_ = true;
        }
    }
    const bool is_pair = weak_ || pair_;
    out.now.role = !is_pair ? PacketRole::Ordinary
                 : weak_    ? PacketRole::Side : PacketRole::Mid;
    if (flags != 0) run_nonzero_ = true;

    if (numbered_ && kPairFlagSequence[(last_ + 1) % 64] == flags) {
        out.now.pair_known = true;
        out.now.pair = ++last_;
        anchor(last_, pos);
    } else {
        if (numbered_) {
            // The count does not go on: the numbers open again from here.
            numbered_ = false;
            candidates_ = 0;
            n_held_ = 0;
            run_nonzero_ = flags != 0;
        }
        const uint64_t here = positionsOf(flags);
        const uint64_t carried = (candidates_ << 1) | (candidates_ >> 63);
        candidates_ = (carried & here) ? (carried & here) : here;
        // Behind ordinary zeros a pair stream starts at number 0, so three
        // zeros there can only be its first three.
        if (!is_pair && zeros_ >= 3) candidates_ = uint64_t{1} << 2;

        // Zeros alone fix no number in the strong layer: they may be ordinary.
        const bool may_fix = weak_ || (pair_ && run_nonzero_);
        uint64_t fit = candidates_;
        if (may_fix && !single(fit) && slack_ > 0 && anchored_) {
            const double expected = anchor_n_ + (pos - anchor_pos_);
            uint64_t near = 0;
            for (unsigned r = 0; r < 64; ++r) {
                if (!(fit & (uint64_t{1} << r))) continue;
                if (std::fabs(nearest(r, expected) - expected) <= slack_)
                    near |= uint64_t{1} << r;
            }
            fit = near;
        }
        if (may_fix && single(fit)) {
            const unsigned r = lowest(fit);
            const double expected =
                clock_->set ? pos + clock_->offset : r + 64.0;
            const uint32_t n = nearest(r, expected);
            candidates_ = fit;
            numbered_ = true;
            last_ = n;
            out.now.pair_known = true;
            out.now.pair = n;
            // Backward over the run, as far as the flags agree.
            size_t first = n_held_;
            uint32_t m = n;
            while (first > 0 && m > 0 && !held_[first - 1].known &&
                   kPairFlagSequence[(m - 1) % 64] == held_[first - 1].flags) {
                --first;
                --m;
            }
            for (size_t i = first; i < n_held_; ++i, ++m) {
                PairPacket& a = out.amended[out.n_amended++];
                a.tag = held_[i].tag;
                a.role = out.now.role;
                a.pair_known = true;
                a.pair = m;
                held_[i].known = true;
                held_[i].reported_mid = !weak_;
            }
            term_ = ++clock_->term;
            anchor(n, pos);
        }
    }

    if (n_held_ == held_.size()) {
        for (size_t i = 1; i < n_held_; ++i) held_[i - 1] = held_[i];
        --n_held_;
    }
    held_[n_held_++] = Held{tag, flags, out.now.pair_known,
                            out.now.role == PacketRole::Mid, pos};
    return out;
}

void UniformPairer::lost() {
    if (side_waiting_) ++dropped_;
    side_waiting_ = false;
}

PairResult UniformPairer::push(uint8_t flags, uint64_t tag) {
    PairResult out;
    out.now.tag = tag;
    if (flags == static_cast<uint8_t>(PacketRole::Side)) {
        if (side_waiting_) ++dropped_;
        side_waiting_ = true;
        side_tag_ = tag;
        out.now.role = PacketRole::Side;
        return out;
    }
    if (flags == static_cast<uint8_t>(PacketRole::Mid)) {
        out.now.role = PacketRole::Mid;
        out.now.pair_known = true;
        out.now.pair = next_++;
        if (side_waiting_) {
            PairPacket& a = out.amended[out.n_amended++];
            a.tag = side_tag_;
            a.role = PacketRole::Side;
            a.pair_known = true;
            a.pair = out.now.pair;
        }
    } else {
        if (side_waiting_) ++dropped_;
        if (flags == 0) next_ = 0;    // a later pair stream starts again
        else ++refused_;
    }
    side_waiting_ = false;
    return out;
}

void UniformPairer::reset() {
    side_waiting_ = false;
    next_ = 0;
    dropped_ = 0;
    refused_ = 0;
}

} // namespace gw
