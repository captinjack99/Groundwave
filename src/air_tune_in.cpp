// air_tune_in.cpp: see air_tune_in.hpp.
#include "air_tune_in.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace gw {

namespace {

// Share of the prefix by which the pilot timing may differ from the prefix
// correlation's and still move the window: the longest echo the window is meant
// to hold, with room for the noise of both readings.
constexpr double kTimingApart = 0.75;
/** Times airLoudLimit() a pilot must reach to be held back. */
constexpr double kLoudPilot = 2.0;

bool finiteValues(const PilotValues& q) {
    for (const std::complex<double>& v : q)
        if (!std::isfinite(v.real()) || !std::isfinite(v.imag())) return false;
    return true;
}

} // namespace

AirTuneIn::AirTuneIn(const OFDMParams& ofdm, std::shared_ptr<const AirPilotPlan> plan,
                     const AirPreamblePattern& preamble)
    : plan_(plan), n_(ofdm.fft_size), cp_(ofdm.cpLength()), ls_(ofdm.symbolLength()),
      sample_rate_(static_cast<double>(ofdm.sample_rate)) {
    if (!plan_) throw std::invalid_argument("AirTuneIn: no plan");
    if (preamble.interval_frames != 0) {
        if (preamble.short_samples % ls_ != 0)
            throw std::invalid_argument("AirTuneIn: the preamble is not a whole number of symbols");
        p_pre_ = preamble.interval_frames;
        pre_symbols_ = preamble.long_symbols + static_cast<uint32_t>(preamble.short_samples / ls_);
    }
    period_ = p_pre_ == 0 ? static_cast<uint32_t>(plan_->symbols)
                          : p_pre_ * static_cast<uint32_t>(plan_->symbols) + pre_symbols_;
    slip_limit_ = kAirSlipAgainLimitShare * airSlipGrid(*plan_).dmax;
    const auto turns = std::make_shared<AirTimingTurns>();
    const auto counters = std::make_shared<AirCounterMemo>();
    for (size_t i = 0; i < kAirAlignMaxPhases; ++i) {
        slot_.push_back(std::make_unique<Slot>(ofdm, plan_, p_pre_, pre_symbols_, turns));
        slot_.back()->acquire.shareCounters(counters);
    }
    live_.assign(kAirAlignMaxPhases, 0);
}

void AirTuneIn::start(int64_t window_start, double offset_hz, uint32_t look_symbols,
                      const uint32_t* phases, size_t count, const ComplexBuf& taps) {
    if (count == 0 || count > kAirAlignMaxPhases || !phases)
        throw std::invalid_argument("AirTuneIn: between 1 and 15 phases");
    const uint32_t S = static_cast<uint32_t>(plan_->symbols);
    for (size_t i = 0; i < count; ++i)
        if (phases[i] >= period_ + (p_pre_ == 0 ? 0u : S)) throw std::invalid_argument("AirTuneIn: a phase outside the pattern");
    start_ = window_start;
    shift_ = 0.0;
    shift_at_ = 0.5 * look_symbols;
    count_ = count;
    status_ = Status::Running;
    failure_ = CarrierAcquireFail::None;
    ambiguous_ = saw_word_ = false;
    result_ = AirTuneInResult();
    transforms_ = 0;
    power_.assign(plan_->pilots, 0.0);
    weight_.assign(plan_->pilots, 1.0);
    powers_ = 0;
    loud_.clear();
    each_.clear();
    taps_ = taps;
    clean_.resize(n_);
    unturn_.assign(plan_->pilots, 1.0);
    if (!taps_.empty())
        for (size_t k = 0; k < plan_->pilots; ++k) {
            const std::complex<double> h = AirLoudFilter::response(
                taps_, plan_->stream_bin[k] / static_cast<double>(n_) + offset_hz / sample_rate_);
            if (std::abs(h) > 0.0) unturn_[k] = std::conj(h) / std::abs(h);
        }
    std::fill(live_.begin(), live_.end(), uint8_t{0});
    for (size_t i = 0; i < count; ++i) {
        Slot& s = *slot_[i];
        const uint32_t p = phases[i];
        uint32_t s0 = 0, frame = 0;
        s.position = p;
        s.skip = 0;
        s.bare = p >= period_;
        if (p_pre_ == 0) {
            s0 = p;
        } else if (s.bare) {
            s0 = p - period_;
        } else if (p < pre_symbols_) {
            s.skip = pre_symbols_ - p;   // on to the first symbol after it
        } else {
            s0 = (p - pre_symbols_) % S;
            frame = (p - pre_symbols_) / S;
        }
        s.reader.reset(offset_hz, s0, frame, s.bare);
        s.acquire.reset(s0, frame, s.bare);
        s.info = CarrierAcquireInfo();
        s.info.at_preamble = static_cast<uint64_t>(std::max<int64_t>(window_start, 0));
        live_[i] = 1;
    }
}

// F0 of a phase is half a prefix before the grid symbol it starts on.
int64_t AirTuneIn::window(size_t i) const {
    const Slot& s = *slot_[i];
    return start_ - static_cast<int64_t>(cp_ / 2) + static_cast<int64_t>(s.skip * ls_) + s.reader.nextStart() +
           static_cast<int64_t>(cp_);
}

size_t AirTuneIn::livePhases() const {
    size_t n = 0;
    for (size_t i = 0; i < count_; ++i) n += live_[i];
    return n;
}

int64_t AirTuneIn::needFrom() const {
    int64_t at = std::numeric_limits<int64_t>::max();
    for (size_t i = 0; i < count_; ++i)
        if (live_[i]) at = std::min(at, window(i));
    return at;
}

int64_t AirTuneIn::needEnd() const {
    const int64_t from = needFrom();
    int64_t end = from;
    for (size_t i = 0; i < count_; ++i)
        if (live_[i] && window(i) < from + static_cast<int64_t>(ls_ / 2))
            end = std::max(end, window(i) + static_cast<int64_t>(n_));
    return end;
}

AirTuneIn::Status AirTuneIn::step(const ComplexSample* samples, int64_t first, size_t count) {
    if (status_ != Status::Running) return status_;
    const int64_t from = needFrom();
    if (first > from) throw std::invalid_argument("AirTuneIn: samples already dropped are needed");
    if (needEnd() > first + static_cast<int64_t>(count)) return Status::NeedSamples;

    // The phases whose next symbol is this one. Their windows are the same
    // samples unless their clock models round differently.
    size_t due[kAirAlignMaxPhases];
    int64_t at[kAirAlignMaxPhases];
    size_t n_due = 0;
    for (size_t i = 0; i < count_; ++i)
        if (live_[i] && window(i) < from + static_cast<int64_t>(ls_ / 2)) {
            due[n_due] = i;
            at[n_due] = window(i);
            ++n_due;
        }
    PilotValues values[kAirAlignMaxPhases];
    size_t confirmed[kAirAlignMaxPhases];
    size_t n_confirmed = 0;
    for (size_t d = 0; d < n_due; ++d) {
        size_t same = 0;
        while (same < d && at[same] != at[d]) ++same;
        Slot& s = *slot_[due[d]];
        if (same < d) {
            values[d] = values[same];
        } else {
            values[d] = read(s, samples, first, at[d]);
            ++transforms_;
            if (d == 0 && finiteValues(values[d])) weigh(values[d]);
            for (size_t k = 0; k < weight_.size(); ++k) values[d][k] *= weight_[k];
        }
        bool done = false;
        feed(due[d], values[d], at[d] - static_cast<int64_t>(cp_) + static_cast<int64_t>(ls_), done);
        if (done) confirmed[n_confirmed++] = due[d];
    }
    settle(confirmed, n_confirmed);
    return status_;
}

// The window the pilots ask for, held near the one the prefix correlation asks
// for. Over two paths of like strength the pilot timing sits on one of them and
// the prefix correlation between them; a window near the middle keeps both
// within the prefix.
double AirTuneIn::heldCorrection(const Slot& s, double pilots) const {
    const double prefix = prefixCorrection(s), reach = 0.25 * static_cast<double>(cp_);
    return std::max(prefix - reach, std::min(prefix + reach, pilots));
}

// The correction the prefix correlation's timing asks of a phase's window.
double AirTuneIn::prefixCorrection(const Slot& s) const {
    return shift_ - s.reader.rate() * (shift_at_ - static_cast<double>(s.skip));
}

void AirTuneIn::drop(size_t i, CarrierAcquireFail why) {
    live_[i] = 0;
    failure_ = why;
    slot_[i]->info.last_fail = why;
}

// The pilots of the window that starts at sample `at`.
PilotValues AirTuneIn::read(Slot& s, const ComplexSample* samples, int64_t first, int64_t at) {
    const int64_t origin = start_ - static_cast<int64_t>(cp_ / 2);
    const ComplexSample* x = samples + (at - first);
    if (taps_.empty()) return s.reader.transform(x, at - origin);
    const size_t skip = std::min(static_cast<size_t>(at - first), taps_.size());
    AirLoudFilter::run(taps_, x - skip, skip, n_, clean_.data());
    PilotValues q = s.reader.transform(clean_.data(), at - origin);
    for (size_t k = 0; k < q.size(); ++k) q[k] *= unturn_[k];
    return q;
}

// The next symbol's power, and what each pilot counts from now on. A pilot an
// interferer stands on would outweigh all others in the decisions, so its
// products are held to what they would be at the limit. Less than that would be
// better against an interferer, but the peak of a channel looks the same from
// here, and its pilots are the best there are: with the full weights of stage 2
// clean tune-ins over fading paths were lost. The others stay as they are.
void AirTuneIn::weigh(const PilotValues& q) {
    double all = 0.0;
    for (const std::complex<double>& v : q) {
        each_.push_back(std::norm(v));
        all += each_.back();
    }
    // One symbol far louder than the others would speak for all of them.
    size_t from = powers_++;
    if (loud_.add(all)) {
        from = 0;
        std::fill(power_.begin(), power_.end(), 0.0);
    }
    for (size_t m = from; m < powers_; ++m) {
        const double share = loud_.share(m);
        for (size_t k = 0; k < q.size(); ++k) power_[k] += share * share * each_[m * q.size() + k];
    }
    sorted_ = power_;
    const auto middle = sorted_.begin() + static_cast<std::ptrdiff_t>(sorted_.size() / 2);
    std::nth_element(sorted_.begin(), middle, sorted_.end());
    const double limit = kLoudPilot * airLoudLimit(static_cast<double>(powers_)) * *middle;
    for (size_t k = 0; k < q.size(); ++k) weight_[k] = limit > 0.0 && power_[k] > limit ? std::sqrt(limit / power_[k]) : 1.0;
}

void AirTuneIn::feed(size_t i, const PilotValues& q, int64_t symbol_end, bool& confirmed) {
    Slot& s = *slot_[i];
    const PilotValues v = s.reader.accept(q);
    if (s.reader.takeRescaled()) {   // all but this one, which comes next
        std::vector<std::vector<PilotValues>> before = s.reader.referencedFrames();
        before.back().pop_back();
        if (before.back().empty()) before.pop_back();
        s.acquire.rebuildFrom(before);
    }
    if (!finiteValues(v)) {
        drop(i, CarrierAcquireFail::SamplesLost);
        return;
    }
    const AirAcquire::Status status = s.acquire.push(v);
    const CarrierAcquireInfo was = s.info;
    s.info = s.acquire.info();
    s.info.at_preamble = was.at_preamble;
    s.info.at_word = was.at_word;
    s.info.at_counter = was.at_counter;
    const uint64_t now = static_cast<uint64_t>(std::max<int64_t>(symbol_end, 0));
    if (s.info.word_known && !was.word_known) {
        s.info.at_word = now;
        if (allowed_ && !allowed_(s.info.mode)) {
            drop(i, CarrierAcquireFail::WordDeadline);
            return;
        }
        saw_word_ = true;
    }
    if (s.info.counter_known && (!was.counter_known || s.info.counter_replaced != was.counter_replaced)) {
        s.info.at_counter = now;
        s.reader.setRate(s.reader.rate() - s.info.slip_samples / static_cast<double>(plan_->symbols));
        s.reader.setCorrection(prefixCorrection(s));
        s.acquire.replaceStored(s.reader.referencedFrames());
    }
    if (status == AirAcquire::Status::Failed) {
        drop(i, s.info.last_fail);
        return;
    }
    if (status == AirAcquire::Status::Confirmed) {
        s.info.at_confirmed = now;
        confirmed = checkTiming(i);
        return;
    }
    // At a frame's end, with word and counter known, the window follows the pilots.
    if (s.info.word_known && s.info.counter_known && s.reader.nextSymbol() == 0) {
        const AirPilotTiming t = pilotTiming(s);
        if (t.ok && std::fabs(-t.bd - prefixCorrection(s)) <= kTimingApart * static_cast<double>(cp_))
            s.reader.setCorrection(heldCorrection(s, -t.bd));
    }
}

// The pilots' timing, looked for where the prefix correlation has it: a place
// farther off counts only when it fits clearly better.
AirPilotTiming AirTuneIn::pilotTiming(const Slot& s) const {
    return s.reader.timing(airWordEncode(s.info.mode, s.info.version), s.info.counter, -prefixCorrection(s),
                           kTimingApart * static_cast<double>(cp_));
}

bool AirTuneIn::checkTiming(size_t i) {
    Slot& s = *slot_[i];
    const AirPilotTiming t = pilotTiming(s);
    if (!(std::fabs(s.info.slip_again_samples) <= slip_limit_) || !t.ok) {
        s.acquire.failTiming();
        drop(i, CarrierAcquireFail::Timing);
        return false;
    }
    // Over several still paths the one delay that suits the pilots best can be
    // the image of a path, a prefix or so away, and is so in every attempt. The
    // word and the counter have been read twice: the station is there, at the
    // prefix's place, and the start finds its paths by more than the pilots.
    const double prefix = prefixCorrection(s), pilots = -t.bd;
    s.reader.setCorrection(std::fabs(pilots - prefix) <= kTimingApart * static_cast<double>(cp_) ? heldCorrection(s, pilots) : prefix);
    return true;
}

// After a symbol: take the one phase that confirmed, or see which of the others
// still have a reason to live.
void AirTuneIn::settle(const size_t* confirmed, size_t n) {
    // With and without preambles the stream reads the same until the first place
    // for one has passed: phases that say the same thing are one.
    const auto same = [&](size_t a, size_t b) {
        const Slot &p = *slot_[a], &q = *slot_[b];
        const uint64_t f = p.reader.nextFrame(), g = q.reader.nextFrame();
        return p.bare != q.bare && p.info.mode == q.info.mode && p.info.version == q.info.version &&
               p.reader.nextSymbol() == q.reader.nextSymbol() &&
               (p.info.counter + f) % kPilotSuperframeFrames == (q.info.counter + g) % kPilotSuperframeFrames &&
               std::llabs(window(a) - window(b)) <= static_cast<long long>(cp_);
    };
    for (size_t i = 1; i < n && n > 1; ++i)
        if (!same(confirmed[0], confirmed[i])) i = n;
        else if (i + 1 == n) n = 1;
    if (n > 1) {
        ambiguous_ = true;
        std::fill(live_.begin(), live_.end(), uint8_t{0});
        status_ = Status::Failed;
        return;
    }
    if (n == 1) {
        const size_t i = confirmed[0];
        const Slot& s = *slot_[i];
        const uint64_t frame = s.reader.nextFrame();
        result_.index = i;
        result_.phase = s.position;
        result_.info = s.info;
        result_.next_symbol = s.reader.nextSymbol();
        result_.next_counter = static_cast<uint8_t>((s.info.counter + frame) % kPilotSuperframeFrames);
        result_.next_frame_in_interval = p_pre_ == 0 || s.bare ? 0u : result_.next_counter % p_pre_;
        result_.rate = s.reader.rate();
        // symbolStart() holds the correction and F0 is half a prefix early.
        result_.next_symbol_start = start_ + static_cast<int64_t>(s.skip * ls_) +
                                    s.reader.symbolStart(frame, result_.next_symbol);
        std::fill(live_.begin(), live_.end(), uint8_t{0});
        live_[i] = 1;
        status_ = Status::Confirmed;
        return;
    }
    bool held = false;   // some phase has both
    for (size_t i = 0; i < count_; ++i)
        held = held || (live_[i] && slot_[i]->info.word_known && slot_[i]->info.counter_known);
    size_t left = livePhases();
    for (size_t i = 0; i < count_ && left > 1; ++i) {
        if (!live_[i]) continue;
        const Slot& s = *slot_[i];
        if (s.info.counter_known) continue;
        if (s.acquire.offPreambleSeen()) {
            drop(i, CarrierAcquireFail::CounterOffPreamble);
            --left;
        } else if (held && !s.info.word_known) {
            drop(i, CarrierAcquireFail::CounterDeadline);
            --left;
        }
    }
    if (left == 0) status_ = Status::Failed;
}

AirTuneIn::Status AirTuneIn::confirmByPayload(size_t i) {
    if (status_ != Status::Running || !live(i)) return status_;
    Slot& s = *slot_[i];
    if (s.acquire.confirmByPayload() != AirAcquire::Status::Confirmed) return status_;
    s.info.by_payload = true;
    s.info.at_confirmed = std::max(s.info.at_word, s.info.at_counter);
    if (checkTiming(i)) settle(&i, 1);
    else if (livePhases() == 0) status_ = Status::Failed;
    return status_;
}

void AirTuneIn::retime(int64_t shift, double at_symbol) {
    shift_ = static_cast<double>(shift);
    shift_at_ = at_symbol;
    for (size_t i = 0; i < count_; ++i)
        if (live_[i]) slot_[i]->reader.setCorrection(prefixCorrection(*slot_[i]));
}

void AirTuneIn::setReadOffset(double offset_hz) {
    for (size_t i = 0; i < count_; ++i) slot_[i]->reader.setReadOffset(offset_hz);
}

// ---------------------------------------------------------------------------

AirFailedPlaces::AirFailedPlaces(uint64_t hold_samples, size_t symbol_samples, uint32_t period)
    : hold_(hold_samples), ls_(symbol_samples), period_(period) {
    if (hold_ == 0 || ls_ == 0 || period_ == 0) throw std::invalid_argument("AirFailedPlaces: a zero length");
}

int64_t AirFailedPlaces::origin(int64_t window_start, uint32_t phase) const {
    return window_start - static_cast<int64_t>(phase) * static_cast<int64_t>(ls_);
}

void AirFailedPlaces::remember(uint32_t plan, double offset_subcarriers, int64_t window_start,
                               const uint32_t* phases, size_t count, int64_t now) {
    Entry e;
    e.plan = plan;
    e.offset = offset_subcarriers;
    e.at = now;
    for (size_t i = 0; i < count; ++i) e.origin.push_back(origin(window_start, phases[i]));
    if (entries_.size() >= kAirFailedPlaces) entries_.erase(entries_.begin());
    entries_.push_back(std::move(e));
}

bool AirFailedPlaces::known(uint32_t plan, double offset_subcarriers, int64_t window_start,
                            uint32_t phase, int64_t now) const {
    const int64_t cycle = static_cast<int64_t>(period_) * static_cast<int64_t>(ls_);
    const int64_t here = origin(window_start, phase);
    for (const Entry& e : entries_) {
        if (e.plan != plan || std::fabs(e.offset - offset_subcarriers) >= 0.5) continue;
        if (now < e.at || static_cast<uint64_t>(now - e.at) >= hold_) continue;
        const double most = 0.5 * static_cast<double>(ls_) + 250e-6 * static_cast<double>(now - e.at);
        for (const int64_t was : e.origin) {
            int64_t d = (here - was) % cycle;
            if (d < 0) d += cycle;
            if (static_cast<double>(std::min(d, cycle - d)) <= most) return true;
        }
    }
    return false;
}

} // namespace gw
