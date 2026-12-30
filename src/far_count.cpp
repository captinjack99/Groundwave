/**
 * @file far_count.cpp
 * @brief Evidence accumulation of the far end's long symbol count (far_count.hpp).
 */
#include "far_count.hpp"

#include <algorithm>
#include <cmath>

namespace gw {

FarCount::FarCount(size_t own_k, uint64_t same_preamble_span, uint64_t gone_after)
    : own_k_(own_k), same_span_(same_preamble_span), gone_after_(gone_after) {}

double FarCount::bodyLlr(double s, double mu) {
    constexpr double kTwoPi = 6.28318530717958647692;
    const double body  = -0.5 * (s - mu) * (s - mu) / mu - 0.5 * std::log(kTwoPi * mu);
    const double other = -s;
    return std::max(-kFarCountClampNeg, std::min(kFarCountClampPos, body - other));
}

FarCount::Result FarCount::add(const FarCountLook& look) {
    const auto apartFrom = [&](const Slot& s) { return look.start > s.last ? look.start - s.last : s.last - look.start; };
    // A hit on the end of a run can read its offset wrong and place the run
    // late: it must not open or feed the other slot.
    for (const Slot& s : slots_)
        if (s.used && apartFrom(s) <= same_span_ && std::fabs(s.offset_sc - look.offset_sc) <= kFarCountSameRunTol)
            return Result::SamePreamble;
    Slot* sl = nullptr;
    for (Slot& s : slots_)
        if (s.used && std::fabs(s.offset_sc - look.offset_sc) <= kFarCountOffsetTol) { sl = &s; break; }
    if (!sl) {
        sl = &slots_[0];
        for (Slot& s : slots_) {
            if (!s.used) { sl = &s; break; }
            if (s.last < sl->last) sl = &s;
        }
        *sl = Slot();
        sl->used = true;
        sl->offset_sc = look.offset_sc;
    } else {
        // A lock made at an earlier place takes the read position back, over
        // preambles that have been counted.
        if (look.start < sl->last) return Result::SamePreamble;
        const uint64_t apart = apartFrom(*sl);
        if (sl->interval == 0 || apart < sl->interval) sl->interval = apart;
    }
    sl->last = look.start;

    sl->level_sum += look.body[0] + look.body[1];
    sl->level_n += 2;
    // The statistic of a body reads its level plus the noise's mean of 1.
    const double mu = std::max(sl->level_sum / sl->level_n, 2.0);
    double cum = 0.0;
    for (int j = 0; j < kFarCountMaxK; ++j) {
        cum += bodyLlr(look.body[static_cast<size_t>(j)], mu);
        if (j + 1 >= kFarCountMinK) sl->evidence[static_cast<size_t>(j + 1)] += cum;
    }
    ++sl->looks;
    if (sl->looks < kFarCountMinLooks) return Result::Added;

    int best = kFarCountMinK;
    for (int k = kFarCountMinK + 1; k <= kFarCountMaxK; ++k)
        if (sl->evidence[static_cast<size_t>(k)] > sl->evidence[static_cast<size_t>(best)]) best = k;
    for (int k = kFarCountMinK; k <= kFarCountMaxK; ++k)
        if (k != best && sl->evidence[static_cast<size_t>(best)] - sl->evidence[static_cast<size_t>(k)] < kFarCountMargin)
            return Result::Added;

    // Decided. The report stands until another accumulation decides otherwise.
    sl->restartAccumulation();
    if (static_cast<size_t>(best) == own_k_) {
        sl->report = 0;
        return Result::Matches;
    }
    sl->report = best;
    sl->report_seq = ++seq_;
    return Result::Reported;
}

void FarCount::expire(uint64_t now) {
    for (Slot& s : slots_) {
        if (!s.used || now <= s.last) continue;
        if (now - s.last > std::max(gone_after_, 6 * s.interval)) s = Slot();
    }
}

void FarCount::matched(double offset_sc) {
    for (Slot& s : slots_)
        if (s.used && std::fabs(s.offset_sc - offset_sc) <= kFarCountOffsetTol) s = Slot();
}

void FarCount::reset() {
    for (Slot& s : slots_) s = Slot();
}

int FarCount::report() const {
    int k = 0;
    uint64_t seq = 0;
    for (const Slot& s : slots_)
        if (s.report != 0 && s.report_seq > seq) { k = s.report; seq = s.report_seq; }
    return k;
}

int FarCount::slotReport(int slot) const { return slots_.at(static_cast<size_t>(slot)).report; }
double FarCount::slotOffset(int slot) const { return slots_.at(static_cast<size_t>(slot)).offset_sc; }
int FarCount::slotLooks(int slot) const { return slots_.at(static_cast<size_t>(slot)).looks; }
double FarCount::slotEvidence(int slot, int k) const {
    return slots_.at(static_cast<size_t>(slot)).evidence.at(static_cast<size_t>(k));
}

} // namespace gw
