#include "air_acquire.hpp"

#include "link_modes.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace gw {

double airCounterThreshold(size_t pilots, size_t terms, size_t slip_points) {
    if (pilots < 2 || terms == 0 || slip_points == 0)
        throw std::invalid_argument("airCounterThreshold: needs 2 pilots, 1 term, and 1 slip point");
    // P(x > t) = sum over j < a of C(n, j) t^j (1 - t)^(n - j), n = a P - 1.
    const size_t a = terms;
    const size_t n = a * pilots - 1;
    std::vector<double> log_binomial(a);
    double c = 0.0;
    for (size_t j = 0; j < a; ++j) {
        log_binomial[j] = c;
        c += std::log(static_cast<double>(n - j)) - std::log(static_cast<double>(j + 1));
    }
    const double target = std::log(kAirCounterFalsePass /
                                   (static_cast<double>(kPilotSuperframeFrames) * static_cast<double>(slip_points)));
    std::vector<double> term(a);
    const auto logTail = [&](double t) {
        const double lt = std::log(t), lu = std::log1p(-t);
        for (size_t j = 0; j < a; ++j)
            term[j] = log_binomial[j] + static_cast<double>(j) * lt + static_cast<double>(n - j) * lu;
        const double top = *std::max_element(term.begin(), term.end());
        double sum = 0.0;
        for (double v : term) sum += std::exp(v - top);
        return top + std::log(sum);
    };
    double lo = 0.0, hi = 1.0;   // the tail falls from 1 at t = 0 to 0 at t = 1
    for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (logTail(mid) > target) lo = mid;
        else hi = mid;
    }
    return hi;
}

const AirCounterDecision& AirCounterMemo::decide(const AirPilotPlan& plan, const AirSlipGrid& grid,
                                                 const std::vector<PilotValues>& e, const std::vector<int>& boundary_of,
                                                 const std::vector<double>& factor) {
    for (const Entry& m : entry_)
        if (m.factor == factor && m.boundary_of == boundary_of && m.e == e) return m.d;
    if (entry_.size() < kEntries) entry_.emplace_back();
    Entry& m = entry_[next_ % kEntries];
    ++next_;
    m.e = e;
    m.boundary_of = boundary_of;
    m.factor = factor;
    m.d = decideCounter(plan, e, grid.dmax, grid.step, -1, &boundary_of, &factor);
    return m.d;
}

void AirAcquire::WordAccumulator::clear(size_t symbols, size_t groups) {
    x.assign((symbols - 1) * groups, std::complex<double>(0.0, 0.0));
    seen.assign(symbols, 0);
    missing = symbols - 1;
}

void AirAcquire::WordAccumulator::add(const AirPilotPlan& plan, uint32_t s, const PilotValues& now,
                                      const PilotValues& prev) {
    airWordAccumulate(plan, s, now, prev, x);
    if (seen[s]++ == 0) --missing;
}

AirAcquire::AirAcquire(std::shared_ptr<const AirPilotPlan> plan, uint32_t P_pre, uint32_t preamble_symbols)
    : plan_(std::move(plan)), p_pre_(P_pre), memo_(std::make_shared<AirCounterMemo>()) {
    if (!plan_ || plan_->symbols < 2) throw std::invalid_argument("AirAcquire: no pilot plan");
    if ((P_pre & (P_pre - 1)) != 0 || (P_pre != 0 && kPilotSuperframeFrames % P_pre != 0))
        throw std::invalid_argument("AirAcquire: the preamble interval must be a power of two up to 64");
    preamble_factor_ = static_cast<double>(plan_->symbols + preamble_symbols) / static_cast<double>(plan_->symbols);
    grid_ = airSlipGrid(*plan_);
    const size_t points = static_cast<size_t>(grid_.points);
    const size_t blocks = plan_->symbols / kSubBlockSymbols;
    for (size_t K = kAirCounterMinBoundaries; K <= kAirCounterMaxBoundaries; ++K) {
        tau_coherent_[K] = airCounterThreshold(plan_->pilots, K, points);
        if (blocks > 0) tau_sub_block_[K] = airCounterThreshold(plan_->pilots, K * blocks, points);
    }
    reset();
}

void AirAcquire::reset(uint32_t s0, uint32_t frame_in_interval, bool without) {
    if (s0 >= plan_->symbols || (p_pre_ == 0 || without ? frame_in_interval != 0 : frame_in_interval >= p_pre_))
        throw std::invalid_argument("AirAcquire: no such start");
    s0_ = s0;
    frame_in_interval_ = frame_in_interval;
    without_ = without;
    absent_.clear();
    off_seen_ = false;
    status_ = Status::Running;
    info_ = CarrierAcquireInfo{};
    frames_.clear();
    symbols_ = 0;
    first_word_.clear(plan_->symbols, plan_->groups);
    fresh_word_.clear(plan_->symbols, plan_->groups);
    message_ = 0;
    off_preamble_ = disagreed_ = false;
    word_symbol_ = counter_symbol_ = 0;
    word_again_ = counter_again_ = false;
    c0_ = b0_ = used_ = 0;
}

// Symbol m of the attempt. Frame 0 is kept at full length, the symbols before
// s0 empty; nothing reads those.
const PilotValues& AirAcquire::stored(size_t m) const {
    const size_t at = m + s0_;
    return frames_[at / plan_->symbols][at % plan_->symbols];
}

void AirAcquire::fail(CarrierAcquireFail why) {
    status_ = Status::Failed;
    info_.last_fail = why;
}

// The latest min(available, 4) complete boundaries from first_allowed on,
// coherent first, then in sub-blocks.
AirAcquire::Read AirAcquire::readCounter(size_t first_allowed) const {
    Read r;
    // Boundary b joins frames b and b + 1.
    const size_t complete = (symbols_ + s0_) / plan_->symbols - 1;
    first_allowed = std::max(first_allowed, firstWholeFrame());
    if (complete < first_allowed + kAirCounterMinBoundaries) return r;
    r.count = std::min(complete - first_allowed, kAirCounterMaxBoundaries);
    r.first = complete - r.count;

    std::vector<PilotValues> e;
    std::vector<int> boundary_of;
    std::vector<double> factor;   // frame 0 follows a preamble, so does every P_pre-th frame after it
    for (size_t b = 0; b < r.count; ++b) {
        e.push_back(airBoundaryProduct(frames_[r.first + b], frames_[r.first + b + 1], 0, plan_->symbols));
        const bool preamble = p_pre_ != 0 && !without_ && (r.first + b + 1 + frame_in_interval_) % p_pre_ == 0 &&
                              std::find(absent_.begin(), absent_.end(), r.first + b + 1) == absent_.end();
        factor.push_back(preamble ? preamble_factor_ : 1.0);
        boundary_of.push_back(static_cast<int>(b));
    }
    r.decision = memo_->decide(*plan_, grid_, e, boundary_of, factor);
    r.passes = r.decision.x >= tau_coherent_[r.count];
    if (r.passes || plan_->symbols < kSubBlockSymbols) return r;

    std::vector<PilotValues> sub;
    std::vector<double> sub_factor;
    boundary_of.clear();
    for (size_t b = 0; b < r.count; ++b)
        for (PilotValues& v : airSubBlockBoundaryProducts(frames_[r.first + b], frames_[r.first + b + 1])) {
            sub.push_back(std::move(v));
            boundary_of.push_back(static_cast<int>(b));
            sub_factor.push_back(factor[b]);
        }
    const AirCounterDecision& d = memo_->decide(*plan_, grid_, sub, boundary_of, sub_factor);
    if (d.x >= tau_sub_block_[r.count]) {
        r.decision = d;
        r.passes = true;
    }
    return r;
}

uint8_t AirAcquire::frame0Of(const Read& r) const {
    return static_cast<uint8_t>((static_cast<size_t>(r.decision.best) + kPilotSuperframeFrames -
                                 r.first % kPilotSuperframeFrames) % kPilotSuperframeFrames);
}

// Put a decision in force, at symbol m.
void AirAcquire::takeCounter(const Read& r, size_t m) {
    info_.counter_known = true;
    info_.counter = frame0Of(r);
    info_.slip_samples = r.decision.slip;
    c0_ = static_cast<size_t>(r.decision.best);
    b0_ = r.first;
    used_ = r.count;
    counter_symbol_ = m;
}

AirAcquire::Status AirAcquire::push(const PilotValues& q) {
    if (status_ != Status::Running) return status_;
    if (q.size() != plan_->pilots) throw std::invalid_argument("AirAcquire: wrong number of pilots");

    const size_t S = plan_->symbols;
    const size_t m = symbols_++;
    const uint32_t s = static_cast<uint32_t>((m + s0_) % S);
    const size_t m1 = (S - s0_) % S;   // the first symbol that starts a frame
    if (s == 0 || m == 0) {
        frames_.emplace_back();
        frames_.back().reserve(S);
        frames_.back().resize(s);      // empty before the first symbol pushed
    }
    frames_.back().push_back(q);
    info_.frames_read = static_cast<uint32_t>((symbols_ + s0_) / S);

    // The word. The pair that starts a frame is not used.
    if (s != 0 && m != 0) {
        const PilotValues& prev = stored(m - 1);
        first_word_.add(*plan_, s, q, prev);
        // Fresh symbols: both symbols of the pair come after the declaration.
        if (info_.word_known && m >= word_symbol_ + 2) fresh_word_.add(*plan_, s, q, prev);
    }
    if (!info_.word_known) {
        if (first_word_.missing == 0) {
            const AirWordDecision d = decodeWord(first_word_.x);
            unsigned mode = 0, version = 0;
            airWordDecode(d.message, mode, version);
            if (d.passes && airWordIsVersion0(d.message) && linkMode(static_cast<uint8_t>(mode))) {
                info_.word_known = true;
                info_.mode = static_cast<uint8_t>(mode);
                info_.version = static_cast<uint8_t>(version);
                message_ = d.message;
                word_symbol_ = m;
            }
        }
    } else if (!word_again_) {
        const WordAccumulator& again = reuse_first_word_ ? first_word_ : fresh_word_;
        if (again.missing == 0) {
            const AirWordDecision d = decodeWord(again.x);
            unsigned mode = 0, version = 0;
            airWordDecode(d.message, mode, version);
            if (d.passes && airWordIsVersion0(d.message) && linkMode(static_cast<uint8_t>(mode))) {
                if (d.message != message_) {
                    fail(CarrierAcquireFail::WordDisagrees);
                    return status_;
                }
                word_again_ = true;
            }
        }
    }

    // The counter, once per completed boundary.
    if (s + 1 == S && !counter_again_ && info_.frames_read > firstWholeFrame()) {
        const Read r = readCounter(info_.counter_known ? b0_ + used_ : 0);
        if (r.passes) {
            // Frame 0 follows a preamble, and preambles sit where f mod P_pre = 0.
            const bool on_preamble = p_pre_ == 0 || without_ || frame0Of(r) % p_pre_ == frame_in_interval_;
            if (!on_preamble) off_seen_ = true;
            if (!info_.counter_known) {
                if (on_preamble) takeCounter(r, m);
                else off_preamble_ = true;
            } else if (static_cast<size_t>(r.decision.best) == (c0_ + r.first - b0_) % kPilotSuperframeFrames) {
                counter_again_ = true;
                info_.slip_again_samples = r.decision.slip;
            } else {
                disagreed_ = true;
                if (on_preamble) {
                    takeCounter(r, m);
                    ++info_.counter_replaced;
                }
            }
        }
    }

    if (info_.word_known && info_.counter_known && word_again_ && counter_again_) {
        status_ = Status::Confirmed;
        return status_;
    }

    // Deadlines. The second read of the word is timed only once there is a word:
    // one never declared ends at the word deadline and is reported as such.
    if (!info_.word_known && m >= m1 + kAirWordDeadlineFrames * S)
        fail(CarrierAcquireFail::WordDeadline);
    else if (!info_.counter_known && m >= m1 + kAirCounterDeadlineFrames * S)
        fail(off_preamble_ ? CarrierAcquireFail::CounterOffPreamble : CarrierAcquireFail::CounterDeadline);
    else if (!counter_again_ && m >= m1 + kAirRepeatDeadlineFrames * S)
        fail(disagreed_ ? CarrierAcquireFail::CounterDisagrees : CarrierAcquireFail::RepeatDeadline);
    else if ((info_.word_known && info_.counter_known && !word_again_ &&
              m >= std::max(counter_symbol_, word_symbol_) + kAirWordAgainDeadlineFrames * S) ||
             m >= m1 + kAirAcquireEndFrames * S)
        fail(CarrierAcquireFail::RepeatDeadline);
    return status_;
}

void AirAcquire::replaceStored(const std::vector<std::vector<PilotValues>>& frames) {
    if (status_ != Status::Running) return;
    bool same = frames.size() == frames_.size();
    for (size_t i = 0; same && i < frames.size(); ++i) {
        same = frames[i].size() + (i == 0 ? s0_ : 0u) == frames_[i].size();
        for (size_t s = 0; same && s < frames[i].size(); ++s) same = frames[i][s].size() == plan_->pilots;
    }
    if (!same) throw std::invalid_argument("AirAcquire: replaceStored needs the symbols pushed so far");
    frames_ = frames;
    if (s0_ != 0 && !frames_.empty()) frames_.front().insert(frames_.front().begin(), s0_, PilotValues());
    if (!frames_.empty()) frames_.back().reserve(plan_->symbols);
}

void AirAcquire::rebuildFrom(const std::vector<std::vector<PilotValues>>& frames) {
    if (status_ != Status::Running) return;
    replaceStored(frames);
    first_word_.clear(plan_->symbols, plan_->groups);
    fresh_word_.clear(plan_->symbols, plan_->groups);
    for (size_t m = 1; m < symbols_; ++m) {   // the pairs push() has taken
        const uint32_t s = static_cast<uint32_t>((m + s0_) % plan_->symbols);
        if (s == 0) continue;
        first_word_.add(*plan_, s, stored(m), stored(m - 1));
        if (info_.word_known && m >= word_symbol_ + 2) fresh_word_.add(*plan_, s, stored(m), stored(m - 1));
    }
}

AirAcquire::Status AirAcquire::confirmByPayload() {
    if (status_ == Status::Running && info_.word_known && info_.counter_known) {
        status_ = Status::Confirmed;
        info_.by_payload = true;
    }
    return status_;
}

AirAcquire::Status AirAcquire::failTiming() {
    if (status_ != Status::Failed) fail(CarrierAcquireFail::Timing);
    return status_;
}

} // namespace gw
