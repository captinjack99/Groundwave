// air_pilot_reader.cpp: see air_pilot_reader.hpp.
#include "air_pilot_reader.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <stdexcept>

namespace gw {

namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kCoarseStep = 0.25;    // samples, the search from -L to +L
constexpr double kFineStep = 0.125;     // samples, each frame's search
constexpr double kFineRange = 3.0;      // samples either side of the coarse bd
constexpr size_t kLineMinFrames = 3;
// Share of the best place's power a place near the expected one needs. Clean
// and with echoes nine in ten images lie above 0.76, the lowest at 0.52.
constexpr double kNearShare = 0.6;
// Log-likelihood by which symbols must be better off as noise before they are
// taken for it: once in some ten thousand attempts by chance.
constexpr double kSignalFromGain = 10.0;

// The power of the pilot sums of symbols [first, last) at trial timing d.
double timingPower(const AirPilotPlan& plan, const std::vector<PilotValues>& v, size_t first,
                   size_t last, double d, PilotValues& w) {
    const double t = d - static_cast<double>(plan.cp_samples / 2);
    for (size_t k = 0; k < plan.pilots; ++k)
        w[k] = std::polar(1.0, -kTwoPi * plan.stream_bin[k] * t / static_cast<double>(plan.fft_size));
    double acc = 0.0;
    for (size_t i = first; i < last; ++i) {
        std::complex<double> a(0.0, 0.0);
        for (size_t k = 0; k < plan.pilots; ++k) a += v[i][k] * w[k];
        acc += std::norm(a);
    }
    return acc;
}

// The best d of lo, lo + step, ..., up to hi over symbols [first, last).
double timingSearch(const AirPilotPlan& plan, const std::vector<PilotValues>& v, size_t first,
                    size_t last, double lo, double hi, double step, PilotValues& w) {
    const long n = static_cast<long>(std::floor((hi - lo) / step + 1e-9));
    double best = -1.0, at = lo;
    for (long i = 0; i <= n; ++i) {
        const double d = lo + static_cast<double>(i) * step;
        const double p = timingPower(plan, v, first, last, d, w);
        if (p > best) { best = p; at = d; }
    }
    return at;
}

// Trials of the search from -L to +L.
size_t coarseTrials(const AirPilotPlan& plan) {
    return static_cast<size_t>(std::floor(2.0 * static_cast<double>(plan.cp_samples) / kCoarseStep + 1e-9)) + 1;
}

} // namespace

void AirTimingTurns::make(const AirPilotPlan& plan) {
    if (!re.empty()) return;
    const size_t P = plan.pilots, trials = coarseTrials(plan);
    re.resize(trials * P);
    im.resize(trials * P);
    for (size_t i = 0; i < trials; ++i) {
        const double d = -static_cast<double>(plan.cp_samples) + static_cast<double>(i) * kCoarseStep;
        const double t = d - static_cast<double>(plan.cp_samples / 2);
        for (size_t k = 0; k < P; ++k) {
            const std::complex<double> w = std::polar(1.0, -kTwoPi * plan.stream_bin[k] * t / static_cast<double>(plan.fft_size));
            re[i * P + k] = w.real();
            im[i * P + k] = w.imag();
        }
    }
}

void AirPilotTimer::clear() {
    symbols_ = 0;
    power_.clear();
    fine_.clear();
}

// The symbols not yet summed enter the power of every trial. Those of a frame
// are summed side by side, each in the order of its pilots, so the sums are
// those of timingPower().
void AirPilotTimer::add(const AirPilotPlan& plan, const std::vector<PilotValues>& v) {
    const size_t P = plan.pilots, trials = coarseTrials(plan);
    if (!turns_) turns_ = std::make_shared<AirTimingTurns>();
    turns_->make(plan);
    power_.resize(trials, 0.0);
    while (symbols_ < v.size()) {
        const size_t n = std::min(v.size() - symbols_, plan.symbols);
        re_.resize(P * n);
        im_.resize(P * n);
        for (size_t k = 0; k < P; ++k)
            for (size_t i = 0; i < n; ++i) {
                re_[k * n + i] = v[symbols_ + i][k].real();
                im_[k * n + i] = v[symbols_ + i][k].imag();
            }
        for (size_t trial = 0; trial < trials; ++trial) {
            sum_re_.assign(n, 0.0);
            sum_im_.assign(n, 0.0);
            double* ar = sum_re_.data();
            double* ai = sum_im_.data();
            for (size_t k = 0; k < P; ++k) {
                const double wr = turns_->re[trial * P + k], wi = turns_->im[trial * P + k];
                const double* vr = &re_[k * n];
                const double* vi = &im_[k * n];
                for (size_t i = 0; i < n; ++i) ar[i] += vr[i] * wr - vi[i] * wi;
                for (size_t i = 0; i < n; ++i) ai[i] += vr[i] * wi + vi[i] * wr;
            }
            double acc = power_[trial];
            for (size_t i = 0; i < n; ++i) acc += ar[i] * ar[i] + ai[i] * ai[i];
            power_[trial] = acc;
        }
        symbols_ += n;
    }
}

AirPilotTiming airPilotTiming(const AirPilotPlan& plan, const std::vector<PilotValues>& v,
                              const std::vector<uint64_t>& j, double near_bd, double reach) {
    return AirPilotTimer().read(plan, v, j, near_bd, reach);
}

AirPilotTiming AirPilotTimer::read(const AirPilotPlan& plan, const std::vector<PilotValues>& v,
                                   const std::vector<uint64_t>& j, double near_bd, double reach) {
    if (v.size() != j.size())
        throw std::invalid_argument("airPilotTiming: one symbol number a symbol");
    for (const PilotValues& q : v)
        if (q.size() != plan.pilots)
            throw std::invalid_argument("airPilotTiming: wrong number of pilots in a symbol");
    AirPilotTiming r;
    if (v.empty()) return r;
    PilotValues w(plan.pilots);
    r.ok = true;
    add(plan, v);
    // The first of the best; none is above a sum that is not finite.
    double best = -1.0;
    r.bd = -static_cast<double>(plan.cp_samples);
    for (size_t i = 0; i < power_.size(); ++i)
        if (power_[i] > best) {
            best = power_[i];
            r.bd = -static_cast<double>(plan.cp_samples) + static_cast<double>(i) * kCoarseStep;
        }
    if (reach > 0.0 && std::fabs(r.bd - near_bd) > reach) {
        const double d = timingSearch(plan, v, 0, v.size(), near_bd - reach, near_bd + reach, kCoarseStep, w);
        if (timingPower(plan, v, 0, v.size(), d, w) >= kNearShare * timingPower(plan, v, 0, v.size(), r.bd, w)) r.bd = d;
    }

    if (fine_about_ != r.bd) fine_.clear();
    fine_about_ = r.bd;
    const size_t S = plan.symbols;
    double sw = 0.0, sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
    for (size_t first = 0; first < v.size(); first += S) {
        const size_t last = std::min(v.size(), first + S);
        if (last - first < S / 2) continue;
        const size_t frame = first / S;
        const double e = frame < fine_.size() ? fine_[frame]
                                              : timingSearch(plan, v, first, last, r.bd - kFineRange, r.bd + kFineRange, kFineStep, w);
        if (frame == fine_.size() && last - first == S) fine_.push_back(e);
        const double n = static_cast<double>(last - first);
        double x = 0.0;
        for (size_t i = first; i < last; ++i) x += static_cast<double>(j[i]);
        x /= n;
        sw += n; sx += n * x; sy += n * e; sxx += n * x * x; sxy += n * x * e;
        ++r.frames_fitted;
    }
    const double den = sw * sxx - sx * sx;
    if (r.frames_fitted >= kLineMinFrames && den > 0.0) {
        const double slope = (sw * sxy - sx * sy) / den;
        const double at_end = (sy - slope * sx) / sw + slope * static_cast<double>(j.back());
        if (std::fabs(at_end - r.bd) <= kFineRange) {
            r.bd = at_end;
            r.from_line = true;
        }
    }
    return r;
}

bool AirLoudSymbols::add(double power) {
    // A limit in force stays as long as the middle has moved little: a change
    // is work for all that was summed.
    constexpr double kStay = 1.25;
    power_.push_back(std::isfinite(power) ? power : 0.0);
    sorted_ = power_;
    const auto middle = sorted_.begin() + static_cast<std::ptrdiff_t>(sorted_.size() / 2);
    std::nth_element(sorted_.begin(), middle, sorted_.end());
    double limit = kAirLoudSymbol * *middle;
    if (limit_ > 0.0 && limit < kStay * limit_ && limit_ < kStay * limit) return false;
    if (std::none_of(power_.begin(), power_.end(), [&](double p) { return p > limit; })) limit = 0.0;
    if (limit == limit_) return false;
    const double was = limit_;
    limit_ = limit;
    return std::any_of(power_.begin(), power_.end() - 1, [&](double p) {
        return (was > 0.0 && p > was) || (limit > 0.0 && p > limit);
    });
}

AirPilotReader::AirPilotReader(const OFDMParams& ofdm, std::shared_ptr<const AirPilotPlan> plan,
                               uint32_t P_pre, uint32_t preamble_symbols, std::shared_ptr<AirTimingTurns> turns)
    : plan_(std::move(plan)), fft_size_(ofdm.fft_size), cp_(ofdm.cpLength()),
      sym_len_(ofdm.symbolLength()), sample_rate_(static_cast<double>(ofdm.sample_rate)),
      p_pre_(P_pre), pre_symbols_(preamble_symbols) {
    if (!plan_) throw std::invalid_argument("AirPilotReader: no plan");
    const SubcarrierAllocation alloc = computeAllocation(ofdm);
    if (plan_->fft_size != fft_size_ || plan_->cp_samples != cp_ ||
        plan_->sample_rate != ofdm.sample_rate || plan_->pilots != alloc.pilotCount() ||
        plan_->symbols == 0)
        throw std::invalid_argument("AirPilotReader: the plan is of other parameters");
    pilot_bins_ = alloc.pilot_indices;
    for (const ComplexSample& v : alloc.pilot_values) pilot_value_sign_.push_back(v.real() < 0.f ? -1.0 : 1.0);
    fft_ = std::make_unique<FFTEngine>(fft_size_);
    in_.resize(fft_size_);
    out_.resize(fft_size_);
    stripped_.timer = AirPilotTimer(turns ? std::move(turns) : std::make_shared<AirTimingTurns>());
}

void AirPilotReader::reset(double f_read_hz, uint32_t s0, uint32_t frame_in_interval, bool without) {
    if (s0 >= plan_->symbols || (p_pre_ == 0 || without ? frame_in_interval != 0 : frame_in_interval >= p_pre_))
        throw std::invalid_argument("AirPilotReader: no such start");
    s0_ = s0;
    frame_in_interval_ = frame_in_interval;
    without_ = without;
    absent_.clear();
    q_.clear();
    u_.clear();
    loud_.clear();
    rescaled_ = false;
    f_read_ = f_read_hz;
    c_app_ = 0.0;
    rate_ = 0.0;
    stripped_.any = false;
}

void AirPilotReader::setSlip(double slip) {
    rate_ = -slip / static_cast<double>(plan_->symbols);
}

uint64_t AirPilotReader::symbolNumber(uint64_t frame, uint32_t s) const {
    const uint64_t at = frame * plan_->symbols + s;
    if (at < s0_) throw std::out_of_range("AirPilotReader: before the first symbol");
    return at - s0_ + preamblesBefore(frame) * pre_symbols_;
}

int64_t AirPilotReader::symbolStart(uint64_t frame, uint32_t s) const {
    const uint64_t j = symbolNumber(frame, s);
    return static_cast<int64_t>(j * sym_len_) + std::llround(model(j) + c_app_);
}

uint64_t AirPilotReader::numberAt(size_t i) const {
    const size_t at = i + s0_;
    return symbolNumber(at / plan_->symbols, static_cast<uint32_t>(at % plan_->symbols));
}

PilotValues AirPilotReader::read(const ComplexSample* samples) {
    return accept(transform(samples + cp_, nextStart() + static_cast<int64_t>(cp_)));
}

PilotValues AirPilotReader::transform(const ComplexSample* window, int64_t first) {
    if (f_read_ == 0.0) {
        std::copy(window, window + fft_size_, in_.begin());
    } else {
        const double cycles = f_read_ / sample_rate_;
        for (size_t n = 0; n < fft_size_; ++n) {
            const double turns = cycles * static_cast<double>(first + static_cast<int64_t>(n));
            const double ph = -kTwoPi * (turns - std::floor(turns));
            in_[n] = window[n] * ComplexSample(static_cast<float>(std::cos(ph)),
                                               static_cast<float>(std::sin(ph)));
        }
    }
    fft_->forward(in_, out_);
    PilotValues q(pilot_bins_.size());
    for (size_t k = 0; k < q.size(); ++k)
        q[k] = std::complex<double>(out_[pilot_bins_[k]].real(), out_[pilot_bins_[k]].imag());
    return q;
}

PilotValues AirPilotReader::accept(const PilotValues& q) {
    if (q.size() != pilot_bins_.size()) throw std::invalid_argument("AirPilotReader: wrong number of pilots");
    const int64_t u = nextStart() - static_cast<int64_t>(numberAt(q_.size()) * sym_len_);
    q_.push_back(q);
    u_.push_back(u);
    if (hold_loud_) {
        double e = 0.0;
        for (const std::complex<double>& v : q) e += std::norm(v);
        if (loud_.add(e)) {
            rescaled_ = true;
            stripped_.any = false;
        }
    }
    return referencedAt(q_.size() - 1);
}

size_t AirPilotReader::index(uint64_t frame, uint32_t s) const {
    const size_t S = plan_->symbols;
    if (s >= S || frame > (q_.size() + s0_) / S || frame * S + s >= q_.size() + s0_ || frame * S + s < s0_)
        throw std::out_of_range("AirPilotReader: that symbol has not been read");
    return static_cast<size_t>(frame) * S + s - s0_;
}

PilotValues AirPilotReader::referencedAt(size_t i) const {
    PilotValues q = q_[i];
    if (const double share = hold_loud_ ? loud_.share(i) : 1.0; share < 1.0)
        for (std::complex<double>& v : q) v *= share;
    const double move = static_cast<double>(u_[i]) - model(numberAt(i));
    if (move != 0.0)
        for (size_t k = 0; k < q.size(); ++k)
            q[k] *= std::polar(1.0, -kTwoPi * plan_->stream_bin[k] * move / static_cast<double>(fft_size_));
    return q;
}

const PilotValues& AirPilotReader::raw(uint64_t frame, uint32_t s) const { return q_[index(frame, s)]; }

PilotValues AirPilotReader::referenced(uint64_t frame, uint32_t s) const {
    return referencedAt(index(frame, s));
}

std::vector<std::vector<PilotValues>> AirPilotReader::referencedFrames() const {
    std::vector<std::vector<PilotValues>> out;
    for (size_t i = 0; i < q_.size(); ++i) {
        if (i == 0 || (i + s0_) % plan_->symbols == 0) out.emplace_back();
        out.back().push_back(referencedAt(i));
    }
    return out;
}

const std::vector<PilotValues>& AirPilotReader::stripped(uint8_t word, uint32_t frame0_counter) const {
    std::vector<PilotValues>& v = stripped_.v;
    if (!stripped_.any || stripped_.word != word || stripped_.counter != frame0_counter || stripped_.rate != rate_) {
        v.clear();
        stripped_.timer.clear();
        stripped_.any = true;
        stripped_.word = word;
        stripped_.counter = frame0_counter;
        stripped_.rate = rate_;
    }
    if (v.size() == q_.size()) return v;
    AirPilotSigns signs(plan_, word, 0);
    const size_t S = plan_->symbols, from = v.size();
    for (size_t i = from; i < q_.size(); ++i) {
        const uint32_t s = static_cast<uint32_t>((i + s0_) % S);
        if (i == from || s == 0) signs.setFrame(frame0_counter + static_cast<uint32_t>((i + s0_) / S));
        PilotValues q = referencedAt(i);
        for (size_t k = 0; k < q.size(); ++k) q[k] *= signs.sign(s, k) * pilot_value_sign_[k];
        v.push_back(std::move(q));
    }
    return v;
}

AirPilotTiming AirPilotReader::timing(uint8_t word, uint32_t frame0_counter, double near_bd, double reach) const {
    std::vector<uint64_t> j;
    j.reserve(q_.size());
    for (size_t i = 0; i < q_.size(); ++i) j.push_back(numberAt(i));
    const std::vector<PilotValues>& v = stripped(word, frame0_counter);
    return stripped_.timer.read(*plan_, v, j, near_bd, reach);
}

size_t AirPilotReader::signalFrom(uint8_t word, uint32_t frame0_counter) const {
    if (q_.size() < 3) return 0;
    const std::vector<PilotValues>& v = stripped(word, frame0_counter);
    const size_t np = plan_->pilots;
    // Pilots under an interferer count less: they say the same of every symbol.
    std::vector<double> p(np, 0.0), w(np, 1.0);
    for (const PilotValues& q : v) for (size_t k = 0; k < np; ++k) p[k] += std::norm(q[k]);
    std::vector<double> sorted = p;
    const auto middle = sorted.begin() + static_cast<std::ptrdiff_t>(np / 2);
    std::nth_element(sorted.begin(), middle, sorted.end());
    double sw = 0.0, sww = 0.0;
    for (size_t k = 0; k < np; ++k) {
        if (*middle > 0.0) w[k] = 1.0 / (1.0 + std::max(p[k] / *middle - 2.0, 0.0));
        sw += w[k]; sww += w[k] * w[k];
    }
    // Each symbol against the next: with its signs taken off a signal turns all
    // pilots alike from one to the other, noise does not. Every symbol by its
    // own power, as a gain ahead may make the noise before a station as loud as
    // the station.
    const auto power = [&](const PilotValues& q) {
        double e = 0.0;
        for (size_t k = 0; k < np; ++k) e += w[k] * std::norm(q[k]);
        return e;
    };
    // How much better "a signal from symbol i on" explains them than "none",
    // for every i, from the last to the first.
    const double pilots = sw * sw / sww;
    std::complex<double> sum(0.0, 0.0);
    double count = 0.0, best = 0.0, all = 0.0, after = power(v.back());
    size_t from = 0;
    for (size_t i = v.size() - 1; i-- > 0;) {
        const double here = power(v[i]);
        if (numberAt(i + 1) - numberAt(i) == 1) {
            std::complex<double> c(0.0, 0.0);
            for (size_t k = 0; k < np; ++k) c += w[k] * std::conj(v[i][k]) * v[i + 1][k];
            if (here > 0.0 && after > 0.0) sum += c / std::sqrt(here * after);   // digital silence is no signal
            count += 1.0;
            all = pilots * std::norm(sum) / count;
            if (all > best) { best = all; from = i; }
        }
        after = here;
    }
    return best > all + kSignalFromGain ? from : 0;
}

} // namespace gw
