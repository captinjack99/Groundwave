// air_pilot_reader.cpp: see air_pilot_reader.hpp.
#include "air_pilot_reader.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gw {

namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kCoarseStep = 0.25;    // samples, the search from -L to +L
constexpr double kFineStep = 0.125;     // samples, each frame's search
constexpr double kFineRange = 3.0;      // samples either side of the coarse bd
constexpr size_t kLineMinFrames = 3;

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

} // namespace

AirPilotTiming airPilotTiming(const AirPilotPlan& plan, const std::vector<PilotValues>& v,
                              const std::vector<uint64_t>& j) {
    if (v.size() != j.size())
        throw std::invalid_argument("airPilotTiming: one symbol number a symbol");
    for (const PilotValues& q : v)
        if (q.size() != plan.pilots)
            throw std::invalid_argument("airPilotTiming: wrong number of pilots in a symbol");
    AirPilotTiming r;
    if (v.empty()) return r;
    PilotValues w(plan.pilots);
    const double L = static_cast<double>(plan.cp_samples);
    r.ok = true;
    r.bd = timingSearch(plan, v, 0, v.size(), -L, L, kCoarseStep, w);

    const size_t S = plan.symbols;
    double sw = 0.0, sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
    for (size_t first = 0; first < v.size(); first += S) {
        const size_t last = std::min(v.size(), first + S);
        if (last - first < S / 2) continue;
        const double e = timingSearch(plan, v, first, last, r.bd - kFineRange, r.bd + kFineRange, kFineStep, w);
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

AirPilotReader::AirPilotReader(const OFDMParams& ofdm, std::shared_ptr<const AirPilotPlan> plan,
                               uint32_t P_pre, uint32_t preamble_symbols)
    : plan_(std::move(plan)), fft_size_(ofdm.fft_size), cp_(ofdm.cpLength()),
      sym_len_(ofdm.symbolLength()), sample_rate_(static_cast<double>(ofdm.sample_rate)),
      p_pre_(P_pre), pre_symbols_(preamble_symbols) {
    if (!plan_) throw std::invalid_argument("AirPilotReader: no plan");
    if (p_pre_ == 0) throw std::invalid_argument("AirPilotReader: P_pre is 0");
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
}

void AirPilotReader::reset(double f_read_hz) {
    q_.clear();
    u_.clear();
    f_read_ = f_read_hz;
    c_app_ = 0.0;
    rate_ = 0.0;
}

void AirPilotReader::setSlip(double slip, size_t first_boundary, size_t boundaries) {
    if (boundaries == 0) throw std::invalid_argument("AirPilotReader::setSlip: no boundary");
    const uint64_t span = symbolNumber(first_boundary + boundaries, 0) - symbolNumber(first_boundary, 0);
    rate_ = -slip * static_cast<double>(boundaries) / static_cast<double>(span);
}

uint64_t AirPilotReader::symbolNumber(uint64_t frame, uint32_t s) const {
    return frame * plan_->symbols + (frame / p_pre_) * pre_symbols_ + s;
}

int64_t AirPilotReader::symbolStart(uint64_t frame, uint32_t s) const {
    const uint64_t j = symbolNumber(frame, s);
    return static_cast<int64_t>(j * sym_len_) + std::llround(model(j) + c_app_);
}

uint64_t AirPilotReader::numberAt(size_t i) const {
    return symbolNumber(i / plan_->symbols, static_cast<uint32_t>(i % plan_->symbols));
}

PilotValues AirPilotReader::read(const ComplexSample* samples) {
    const int64_t start = nextStart();
    const int64_t u = start - static_cast<int64_t>(numberAt(q_.size()) * sym_len_);
    if (f_read_ == 0.0) {
        std::copy(samples + cp_, samples + cp_ + fft_size_, in_.begin());
    } else {
        const double cycles = f_read_ / sample_rate_;
        for (size_t n = 0; n < fft_size_; ++n) {
            const double turns = cycles * static_cast<double>(start + static_cast<int64_t>(cp_ + n));
            const double ph = -kTwoPi * (turns - std::floor(turns));
            in_[n] = samples[cp_ + n] * ComplexSample(static_cast<float>(std::cos(ph)),
                                                      static_cast<float>(std::sin(ph)));
        }
    }
    fft_->forward(in_, out_);
    PilotValues q(pilot_bins_.size());
    for (size_t k = 0; k < q.size(); ++k)
        q[k] = std::complex<double>(out_[pilot_bins_[k]].real(), out_[pilot_bins_[k]].imag());
    q_.push_back(std::move(q));
    u_.push_back(u);
    return referencedAt(q_.size() - 1);
}

size_t AirPilotReader::index(uint64_t frame, uint32_t s) const {
    const size_t S = plan_->symbols;
    if (s >= S || frame > q_.size() / S || frame * S + s >= q_.size())
        throw std::out_of_range("AirPilotReader: that symbol has not been read");
    return static_cast<size_t>(frame) * S + s;
}

PilotValues AirPilotReader::referencedAt(size_t i) const {
    PilotValues q = q_[i];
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
        if (i % plan_->symbols == 0) out.emplace_back();
        out.back().push_back(referencedAt(i));
    }
    return out;
}

AirPilotTiming AirPilotReader::timing(uint8_t word, uint32_t frame0_counter) const {
    AirPilotSigns signs(plan_, word, 0);
    std::vector<PilotValues> v;
    std::vector<uint64_t> j;
    v.reserve(q_.size());
    j.reserve(q_.size());
    const size_t S = plan_->symbols;
    for (size_t i = 0; i < q_.size(); ++i) {
        const uint32_t s = static_cast<uint32_t>(i % S);
        if (s == 0) signs.setFrame(frame0_counter + static_cast<uint32_t>(i / S));
        PilotValues q = referencedAt(i);
        for (size_t k = 0; k < q.size(); ++k) q[k] *= signs.sign(s, k) * pilot_value_sign_[k];
        v.push_back(std::move(q));
        j.push_back(numberAt(i));
    }
    return airPilotTiming(*plan_, v, j);
}

} // namespace gw
