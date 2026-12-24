#include "air_search.hpp"

#include "simd_helpers.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace gw {
namespace {

constexpr double kTwoPi = 6.283185307179586476925286766559;
/** Words of the pilot word's code, and the size of its transform. */
constexpr size_t kWords = 256;
/** Trials transformed side by side, so that the compiler can use vector
 *  instructions on them. */
constexpr size_t kLanes = 8;

/** Walsh-Hadamard transform of kLanes real vectors of kWords, interleaved. */
void hadamard(float* x) {
    for (size_t h = 1; h < kWords; h <<= 1)
        for (size_t i = 0; i < kWords; i += h << 1)
            for (size_t j = i; j < i + h; ++j) {
                float* a = x + j * kLanes;
                float* b = x + (j + h) * kLanes;
                float sum[kLanes], difference[kLanes];
                for (size_t v = 0; v < kLanes; ++v) {
                    sum[v] = a[v] + b[v];
                    difference[v] = a[v] - b[v];
                }
                for (size_t v = 0; v < kLanes; ++v) {
                    a[v] = sum[v];
                    b[v] = difference[v];
                }
            }
}

} // namespace

// ---------------------------------------------------------------------------
// A narrow interferer
// ---------------------------------------------------------------------------

namespace {

/** The limit in deviations of the mean, and its least value. */
constexpr double kLoudDeviations = 8.0;
constexpr double kLoudLeast = 1.5;
/** Times the median something must reach for the filter to be put in. Over six
 *  paths a strong clean signal has peaks of three to eleven times it, and one
 *  through a receive filter that falls by 12 dB up to eight; the filter would
 *  smear their symbols for nothing. An interferer as strong as the whole noise
 *  reaches fifteen and more. What stays under it is left to the weights. */
constexpr double kFilterFrom = 10.0;
/** Bins of the filter's spectrum to one tap. */
constexpr size_t kLoudBinsPerTap = 8;

/** The median of v, which is left in another order. */
double medianOf(std::vector<double>& v) {
    const auto middle = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
    std::nth_element(v.begin(), middle, v.end());
    return *middle;
}

/** Bins of the spectrum the filter is made from: at least 24 inside the band. */
size_t loudBins(double edge) {
    if (!(edge > 0.0) || edge > 0.5) throw std::invalid_argument("AirLoudFilter: no such band");
    size_t n = 64;
    while (static_cast<double>(n) * 2.0 * edge < 24.0 && n < 1024) n *= 2;
    return n;
}

} // namespace

double airLoudLimit(double averages) {
    return std::max(kLoudLeast, 1.0 + kLoudDeviations / std::sqrt(averages));
}

AirLoudFilter::AirLoudFilter(double edge) : fft_(loudBins(edge)), edge_(edge) {
    const size_t n = fft_.size();
    window_.resize(n);
    for (size_t i = 0; i < n; ++i)
        window_[i] = static_cast<float>(0.5 - 0.5 * std::cos(kTwoPi * (static_cast<double>(i) + 0.5) / static_cast<double>(n)));
    in_.resize(n);
    out_.resize(n);
    power_.resize(n);
    sorted_.reserve(n);
    const size_t order = n / kLoudBinsPerTap;
    taps_.reserve(order);
    r_.resize(order + 1);
    a_.resize(order + 1);
    b_.resize(order + 1);
}

bool AirLoudFilter::design(const ComplexSample* samples, size_t count) {
    taps_.clear();
    uneven_ = false;
    const size_t n = fft_.size();
    if (count < n) return false;
    std::fill(power_.begin(), power_.end(), 0.0);
    size_t segments = 0;
    for (size_t at = 0; at + n <= count; at += n / 2, ++segments) {
        for (size_t i = 0; i < n; ++i) in_[i] = samples[at + i] * window_[i];
        fft_.forward(in_, out_);
        for (size_t i = 0; i < n; ++i) power_[i] += static_cast<double>(std::norm(out_[i]));
    }
    // The median inside the band, and what stands above it.
    sorted_.clear();
    const auto last = static_cast<size_t>(edge_ * static_cast<double>(n));
    for (size_t i = 0; i < n; ++i)
        if (std::min(i, n - i) <= last) sorted_.push_back(power_[i]);
    const double median = medianOf(sorted_);
    const double limit = airLoudLimit(static_cast<double>(segments)) * median;
    if (!(limit > 0.0)) return false;
    bool loud = false;
    for (double& v : power_) {
        if (!std::isfinite(v)) return false;
        uneven_ = uneven_ || v > limit;
        loud = loud || v > std::max(limit, kFilterFrom * median);
        const double over = std::max(v / limit, 1.0);
        v = over * over;
    }
    if (!loud) return false;

    // The error filter of the best linear prediction of a signal with the
    // spectrum v has the response 1 / v (Levinson's recursion).
    const size_t order = n / kLoudBinsPerTap;
    std::fill(r_.begin(), r_.end(), std::complex<double>());
    for (size_t k = 0; k <= order; ++k)
        for (size_t i = 0; i < n; ++i)
            r_[k] += power_[i] * std::polar(1.0, kTwoPi * static_cast<double>((i * k) % n) / static_cast<double>(n));
    std::fill(a_.begin(), a_.end(), std::complex<double>());
    a_[0] = 1.0;
    double error = r_[0].real();
    for (size_t m = 1; m <= order; ++m) {
        std::complex<double> k(0.0, 0.0);
        for (size_t i = 0; i < m; ++i) k -= a_[i] * r_[m - i];
        k /= error;
        b_ = a_;
        for (size_t i = 1; i <= m; ++i) a_[i] = b_[i] + k * std::conj(b_[m - i]);
        error *= 1.0 - std::norm(k);
        if (!(error > 0.0)) return false;
    }
    for (size_t k = 1; k <= order; ++k) taps_.push_back(ComplexSample(a_[k]));
    return true;
}

void AirLoudFilter::run(const ComplexBuf& taps, const ComplexSample* x, size_t skip, size_t count, ComplexSample* out) {
    const size_t order = taps.size();
    if (order > kMostTaps) throw std::invalid_argument("AirLoudFilter: too many taps");
    const size_t first = order > skip ? std::min(order - skip, count) : 0;
    std::fill(out, out + first, ComplexSample());
    x += skip;
    // Tap by tap over short blocks with the two parts laid out one by one, so
    // that the compiler can use vector instructions on them.
    constexpr size_t kBlock = 256;
    float re[kMostTaps + kBlock], im[kMostTaps + kBlock], sr[kBlock], si[kBlock];
    for (size_t at = first; at < count; at += kBlock) {
        const size_t n = std::min(kBlock, count - at);
        const float* from = reinterpret_cast<const float*>(x + at) - 2 * order;
        for (size_t i = 0; i < order + n; ++i) {
            re[i] = from[2 * i];
            im[i] = from[2 * i + 1];
        }
        for (size_t i = 0; i < n; ++i) sr[i] = re[order + i];
        for (size_t i = 0; i < n; ++i) si[i] = im[order + i];
        for (size_t k = 0; k < order; ++k) {
            const float tr = taps[k].real(), ti = taps[k].imag();
            const float* a = re + (order - k - 1);
            const float* b = im + (order - k - 1);
            for (size_t i = 0; i < n; ++i) sr[i] += tr * a[i] - ti * b[i];
            for (size_t i = 0; i < n; ++i) si[i] += tr * b[i] + ti * a[i];
        }
        for (size_t i = 0; i < n; ++i) out[at + i] = ComplexSample(sr[i], si[i]);
    }
}

std::complex<double> AirLoudFilter::response(const ComplexBuf& taps, double frequency) {
    std::complex<double> h = 1.0;
    for (size_t k = 0; k < taps.size(); ++k)
        h += std::complex<double>(taps[k]) * std::polar(1.0, -kTwoPi * frequency * static_cast<double>(k + 1));
    return h;
}

// ---------------------------------------------------------------------------
// Stage 1
// ---------------------------------------------------------------------------

namespace {

/** Most samples stage 1 filters and sums in one go. */
constexpr size_t kTakeAtOnce = 1024;

} // namespace

AirPrefixSearch::AirPrefixSearch(const AirPilotPlan& plan, const std::array<double, kAirSearchLookCount>& gate)
    : AirPrefixSearch(plan.fft_size, plan.cp_samples, gate) {
    int outer = 1;
    for (const int b : plan.stream_bin) outer = std::max(outer, std::abs(b));
    filter_ = std::make_unique<AirLoudFilter>(static_cast<double>(outer) / static_cast<double>(n_));
}

AirPrefixSearch::AirPrefixSearch(size_t fft_size, size_t cp_samples,
                                 const std::array<double, kAirSearchLookCount>& gate)
    : n_(fft_size), l_(cp_samples), ls_(fft_size + cp_samples), gate_(gate) {
    if (n_ == 0 || l_ == 0) throw std::invalid_argument("AirPrefixSearch: no FFT size or no cyclic prefix");
    delay_.resize(n_);
    product_.resize(l_);
    power_.resize(l_);
    g_.resize(ls_);
    pw_.resize(ls_);
    r_.resize(ls_);
    // The whole first look, less what its last window needs.
    head_ = static_cast<size_t>(kAirSearchLooks[0]) * ls_;
    raw_.reserve(5 * ls_ + n_ + l_ + kTakeAtOnce);
    clean_.reserve(std::max(head_, kTakeAtOnce));
    reset();
}

void AirPrefixSearch::reset() {
    taken_ = 0;
    cycle_start_ = 0;
    raw_.clear();
    newCycle();
}

void AirPrefixSearch::newCycle() {
    std::fill(delay_.begin(), delay_.end(), std::complex<double>());
    std::fill(product_.begin(), product_.end(), std::complex<double>());
    std::fill(power_.begin(), power_.end(), 0.0);
    run_product_ = {};
    run_power_ = 0.0;
    at_delay_ = at_product_ = 0;
    theta_ = 0;
    used_ = 0;
    std::fill(g_.begin(), g_.end(), std::complex<double>());
    std::fill(pw_.begin(), pw_.end(), 0.0);
    scatter_ = 0.0;
    next_look_ = 0;
    gated_ = false;
}

// What the correlation of every phase has in common, which a steady tone adds to
// it: added to the signal's own with an unlucky angle it would hide it.
std::complex<double> AirPrefixSearch::common() {
    for (size_t th = 0; th < ls_; ++th) r_[th] = pw_[th] > 0.0 ? g_[th].real() / pw_[th] : 0.0;
    const double re = medianOf(r_);
    for (size_t th = 0; th < ls_; ++th) r_[th] = pw_[th] > 0.0 ? g_[th].imag() / pw_[th] : 0.0;
    return {re, medianOf(r_)};
}

void AirPrefixSearch::evaluate(AirPrefixLook& out) {
    double power = 0.0;
    for (size_t th = 0; th < ls_; ++th) power += pw_[th];
    // On noise the correlations of different symbols are independent, whatever
    // the noise's spectrum and level, so the square of their sum has the mean of
    // the sum of their squares. It is taken over all phases.
    double spread = power > 0.0 ? scatter_ * static_cast<double>(ls_) / (power * power) : 0.0;
    std::complex<double> same(0.0, 0.0);
    if (uneven_) {
        same = common();
        // Below the scatter it is chance. Above it, it is the same in every
        // symbol and no scatter itself.
        if (std::norm(same) <= spread) same = 0.0;
        else spread = std::max(spread - std::norm(same) / kAirSearchLooks[next_look_], 0.001 * spread);
    }
    double best = -1.0;
    size_t at = 0;
    for (size_t th = 0; th < ls_; ++th) {
        const double r = pw_[th] > 0.0 ? std::abs(g_[th] - same * pw_[th]) / pw_[th] : 0.0;
        r_[th] = r;
        if (pw_[th] > 0.0 && r > best) {
            best = r;
            at = th;
        }
    }
    best = std::max(best, 0.0);   // silence: no phase holds any power
    std::nth_element(r_.begin(), r_.begin() + static_cast<std::ptrdiff_t>(ls_ / 2), r_.end());

    out.look = next_look_;
    out.symbols = kAirSearchLooks[next_look_];
    out.theta = static_cast<uint32_t>(at);
    out.window_start = cycle_start_ + at;
    out.fraction = -std::arg(g_[at] - same * pw_[at]) / kTwoPi;
    out.r2 = best * best;
    out.u = best - r_[ls_ / 2];
    out.spread = spread;
    gated_ = gated_ || (out.spread > 0.0 && out.u * out.u >= gate_[next_look_] * out.spread);
    out.gate = gated_;
}

// One sample enters the sums.
void AirPrefixSearch::correlate(std::complex<double> y) {
    const std::complex<double> old = delay_[at_delay_];
    delay_[at_delay_] = y;
    if (++at_delay_ == n_) at_delay_ = 0;
    const uint64_t index = used_++;
    if (index < n_) return;

    // The lag product of sample index - N with this one enters the sum over
    // the last L of them.
    const std::complex<double> product(old.real() * y.real() + old.imag() * y.imag(),
                                       old.imag() * y.real() - old.real() * y.imag());
    const double power = 0.5 * (std::norm(old) + std::norm(y));
    run_product_ += product - product_[at_product_];
    run_power_ += power - power_[at_product_];
    product_[at_product_] = product;
    power_[at_product_] = power;
    if (++at_product_ == l_) {
        at_product_ = 0;
        // Once a turn the running sums are made afresh, so that rounding
        // left by a large sample does not stay in them.
        run_product_ = {};
        run_power_ = 0.0;
        for (size_t k = 0; k < l_; ++k) {
            run_product_ += product_[k];
            run_power_ += power_[k];
        }
    }
    if (index - n_ + 1 < l_) return;

    g_[theta_] += run_product_;
    pw_[theta_] += run_power_;
    scatter_ += std::norm(run_product_);
    if (++theta_ == ls_) theta_ = 0;
}

// Takes samples of the stream, no more than the next look needs. Returns how
// many; `ready` says that they complete it.
size_t AirPrefixSearch::take(const ComplexSample* samples, size_t count, bool& ready, AirPrefixLook& out) {
    // The last sample of a look is the last one of its last window.
    const uint64_t whole = static_cast<uint64_t>(kAirSearchLooks[next_look_]) * ls_ + n_ + l_ - 1;
    count = static_cast<size_t>(std::min<uint64_t>({count, kTakeAtOnce, used_ == 0 ? head_ - raw_.size() : whole - used_}));
    const size_t n = raw_.size() + count;
    raw_.resize(n);
    for (size_t i = 0; i < count; ++i) {
        const ComplexSample x = samples[i];
        raw_[n - count + i] = std::isfinite(x.real()) && std::isfinite(x.imag()) ? x : ComplexSample();
    }
    if (used_ == 0) {
        // The start of a cycle is held until there is enough to see an
        // interferer in it.
        if (n < head_) return count;
        if (filter_ && filter_->design(raw_.data(), n)) taps_ = filter_->taps();
        else taps_.clear();
        uneven_ = filter_ && filter_->uneven();
        clean_.resize(n);
        AirLoudFilter::run(taps_, raw_.data(), 0, n, clean_.data());
        for (const ComplexSample& y : clean_) correlate(y);
        return count;
    }
    const ComplexSample* y = raw_.data() + (n - count);
    if (!taps_.empty()) {
        clean_.resize(count);
        AirLoudFilter::run(taps_, y - taps_.size(), taps_.size(), count, clean_.data());
        y = clean_.data();
    }
    for (size_t i = 0; i < count; ++i) correlate(y[i]);
    // Enough is kept for the filter and for the start of the next cycle.
    const size_t keep = std::max(n_ + l_ - 1, taps_.size());
    if (n >= 4 * ls_ + keep) raw_.erase(raw_.begin(), raw_.end() - static_cast<std::ptrdiff_t>(keep));
    if (used_ != whole) return count;
    evaluate(out);
    ready = true;
    if (++next_look_ == kAirSearchLookCount) {
        // The next cycle begins with the samples the last window reached past
        // this one's end.
        cycle_start_ += static_cast<uint64_t>(kAirSearchCycleSymbols) * ls_;
        raw_.erase(raw_.begin(), raw_.end() - static_cast<std::ptrdiff_t>(n_ + l_ - 1));
        newCycle();
    }
    return count;
}

size_t AirPrefixSearch::push(const ComplexSample* samples, size_t count, bool& ready, AirPrefixLook& out) {
    ready = false;
    size_t i = 0;
    while (i < count && !ready) i += take(samples + i, count - i, ready, out);
    taken_ += i;
    return i;
}

// ---------------------------------------------------------------------------
// Stage 2
// ---------------------------------------------------------------------------

AirAligner::AirAligner(std::shared_ptr<const AirPilotPlan> plan, const AirPreamblePattern& preamble,
                       int max_offset)
    : plan_(std::move(plan)), fft_(plan_ ? plan_->fft_size : 64), max_offset_(max_offset) {
    if (!plan_ || plan_->symbols < 2 || plan_->groups == 0)
        throw std::invalid_argument("AirAligner: no pilot plan");
    const size_t N = plan_->fft_size, Ls = plan_->symbol_samples;
    const size_t S = plan_->symbols, G = plan_->groups, P = plan_->pilots;
    if (max_offset_ < 0 || static_cast<size_t>(max_offset_) >= N / 2)
        throw std::invalid_argument("AirAligner: offset range of half the FFT or more");

    uint32_t frames = 1;
    if (preamble.interval_frames != 0) {
        if (preamble.short_samples % Ls != 0)
            throw std::invalid_argument("AirAligner: the preamble is not a whole number of symbols");
        slots_ = static_cast<uint32_t>(preamble.short_samples / Ls) + preamble.long_symbols;
        frames = preamble.interval_frames;
    }
    period_ = slots_ + frames * static_cast<uint32_t>(S);
    label_.assign(period_, -1);
    for (uint32_t p = slots_; p < period_; ++p) label_[p] = static_cast<int16_t>((p - slots_) % S);

    const size_t entries = (S - 1) * G;
    column_.resize(entries);
    for (size_t j = 0; j < entries; ++j) column_[j] = airWordColumn(j);
    for (size_t k = 0; k < P; ++k)
        if (plan_->group[k] >= 0) pilot_.push_back(k);
    entry_.resize((S - 1) * pilot_.size());
    sign_.resize(entry_.size());
    for (size_t s = 1; s < S; ++s)
        for (size_t i = 0; i < pilot_.size(); ++i) {
            const size_t k = pilot_[i], at = (s - 1) * pilot_.size() + i;
            entry_[at] = static_cast<uint32_t>((s - 1) * G + static_cast<size_t>(plan_->group[k]));
            sign_[at] = static_cast<float>(plan_->patternSign(s, k) * plan_->patternSign(s - 1, k));
        }

    const size_t offsets = 2 * static_cast<size_t>(max_offset_) + 1;
    in_.resize(N);
    out_.resize(N);
    clean_.resize(N);
    rotation_.resize(N);
    bins_.resize(static_cast<size_t>(kAirAlignMaxSymbols) * N);
    loud_.resize(N);
    near_.resize(N);
    sorted_.reserve(N);
    for (const int k : plan_->stream_bin) outer_ = std::max(outer_, static_cast<size_t>(std::abs(k)));
    dre_.resize(kAirAlignMaxSymbols);
    dim_.resize(kAirAlignMaxSymbols);
    zre_.resize(entries * kAirAlignMaxSymbols);
    zim_.resize(zre_.size());
    yre_.resize(entries * period_);
    yim_.resize(yre_.size());
    xre_.resize(entries * period_);
    xim_.resize(xre_.size());
    wre_.resize(kWords * kLanes);
    wim_.resize(wre_.size());
    scores_.resize(offsets * period_);
    same_.resize(period_);
}

// The FFT of every symbol, its window begun in the middle of the prefix and the
// carrier offset fraction taken out inside it. What the fraction turns from one
// symbol to the next is the same for every pair, and the score does not see it.
void AirAligner::transformSymbols(const ComplexSample* window, double fraction, uint32_t symbols,
                                  const ComplexBuf& taps) {
    const size_t N = plan_->fft_size, L = plan_->cp_samples, Ls = plan_->symbol_samples;
    if (!std::isfinite(fraction)) fraction = 0.0;
    for (size_t k = 0; k < N; ++k) {
        const double a = -kTwoPi * fraction * static_cast<double>(k) / static_cast<double>(N);
        rotation_[k] = {static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a))};
    }
    for (uint32_t m = 0; m < symbols; ++m) {
        const size_t at = static_cast<size_t>(m) * Ls + (L - L / 2);
        const ComplexSample* x = window + at;
        if (!taps.empty()) {
            const size_t skip = std::min(at, taps.size());
            AirLoudFilter::run(taps, x - skip, skip, N, clean_.data());
            x = clean_.data();
        }
        for (size_t k = 0; k < N; ++k)
            in_[k] = std::isfinite(x[k].real()) && std::isfinite(x[k].imag()) ? x[k] * rotation_[k]
                                                                              : ComplexSample(0.f, 0.f);
        fft_.forward(in_, out_);
        std::copy(out_.begin(), out_.begin() + static_cast<std::ptrdiff_t>(N),
                  bins_.begin() + static_cast<std::ptrdiff_t>(m * N));
    }
}

// The products of an interferer's bins would outweigh all others in every sum.
// A sum is best taken with each product over the square of its bin's power, so a
// bin over the limit is scaled by limit / power; the others stay as they are. A
// bin is held against the limit by itself, which finds a tone, and together with
// its neighbors, which finds a wider and weaker rise.
void AirAligner::weighBins(uint32_t symbols) {
    const size_t N = plan_->fft_size, reach = N / 128;
    const size_t width = 2 * reach + 1;
    std::fill(loud_.begin(), loud_.end(), 0.0);
    for (uint32_t m = 0; m < symbols; ++m)
        for (size_t b = 0; b < N; ++b) loud_[b] += static_cast<double>(std::norm(bins_[m * N + b]));
    double sum = 0.0;
    for (size_t b = 0; b < width; ++b) sum += loud_[b];
    for (size_t b = 0; b < N; ++b) {
        near_[(b + reach) % N] = sum / static_cast<double>(width);
        sum += loud_[(b + width) % N] - loud_[b];
    }
    sorted_.clear();
    for (size_t b = 0; b < N; ++b)
        if (std::min(b, N - b) <= outer_) sorted_.push_back(near_[b]);
    const double median = medianOf(sorted_);
    if (!(median > 0.0) || !std::isfinite(median)) return;
    const double own = median * airLoudLimit(symbols);
    const double all = median * airLoudLimit(static_cast<double>(symbols * width));
    for (size_t b = 0; b < N; ++b) {
        const double weight = std::min(own / loud_[b], all / near_[b]);
        if (!(weight < 1.0)) continue;
        for (uint32_t m = 0; m < symbols; ++m) bins_[m * N + b] *= static_cast<float>(weight);
    }
}

// The score of every position of the pattern at one whole offset.
void AirAligner::scoreOffset(int offset_index, uint32_t symbols) {
    const size_t N = plan_->fft_size, S = plan_->symbols, G = plan_->groups;
    const size_t entries = column_.size(), np = pilot_.size();
    const int offset = offset_index - max_offset_;
    const auto binOf = [&](size_t k) {
        const int b = plan_->stream_bin[k] + offset;
        const int n = static_cast<int>(N);
        return static_cast<size_t>(((b % n) + n) % n);
    };

    // Pair products of each pilot with its value one symbol before, and their
    // sums over a group's pilots as if the symbol were symbol s of a frame, for
    // every s. Each sum is kept as a run over the window's symbols.
    const size_t M = kAirAlignMaxSymbols, T = period_;
    std::fill(zre_.begin(), zre_.end(), 0.f);
    std::fill(zim_.begin(), zim_.end(), 0.f);
    for (size_t i = 0; i < np; ++i) {
        const size_t b = binOf(pilot_[i]);
        for (uint32_t m = 1; m < symbols; ++m) {
            const std::complex<float> now = bins_[m * N + b], before = bins_[(m - 1) * N + b];
            dre_[m] = now.real() * before.real() + now.imag() * before.imag();
            dim_[m] = now.imag() * before.real() - now.real() * before.imag();
        }
        for (size_t s = 1; s < S; ++s) {
            const size_t at = (s - 1) * np + i;
            const float sign = sign_[at];
            float* zr = zre_.data() + entry_[at] * M;
            float* zi = zim_.data() + entry_[at] * M;
            for (uint32_t m = 1; m < symbols; ++m) zr[m] += sign * dre_[m];
            for (uint32_t m = 1; m < symbols; ++m) zi[m] += sign * dim_[m];
        }
    }

    // Position f of the pattern gives symbol m the s of position f + m, so only
    // m modulo the period counts: the runs are folded onto one period, turned
    // end for end.
    std::fill(yre_.begin(), yre_.end(), 0.f);
    std::fill(yim_.begin(), yim_.end(), 0.f);
    for (size_t e = 0; e < entries; ++e) {
        size_t r = 0;
        for (uint32_t m = 1; m < symbols; ++m) {
            r = r == 0 ? T - 1 : r - 1;
            yre_[e * T + r] += zre_[e * M + m];
            yim_[e * T + r] += zim_[e * M + m];
        }
    }

    // Each position then takes, for symbol s of a frame, the folded run turned
    // to every place p of the pattern that is such a symbol. Preamble places and
    // the first symbol of a frame have no pair.
    std::fill(xre_.begin(), xre_.end(), 0.f);
    std::fill(xim_.begin(), xim_.end(), 0.f);
    for (size_t e = 0; e < entries; ++e) {
        const size_t s = e / G + 1;
        const float* yr = yre_.data() + e * T;
        const float* yi = yim_.data() + e * T;
        float* xr = xre_.data() + e * T;
        float* xi = xim_.data() + e * T;
        for (size_t p = slots_ + s; p < T; p += S) {
            for (size_t f = p; f < T; ++f) xr[f] += yr[f - p];
            for (size_t f = 0; f < p; ++f) xr[f] += yr[f + T - p];
            for (size_t f = p; f < T; ++f) xi[f] += yi[f - p];
            for (size_t f = 0; f < p; ++f) xi[f] += yi[f + T - p];
        }
    }

    // Correlation with all 256 words at once, the largest kept.
    double* score = scores_.data() + static_cast<size_t>(offset_index) * period_;
    for (uint32_t f = 0; f < period_; f += kLanes) {
        const size_t lanes = std::min<size_t>(kLanes, period_ - f);
        std::fill(wre_.begin(), wre_.end(), 0.f);
        std::fill(wim_.begin(), wim_.end(), 0.f);
        for (size_t j = 0; j < entries; ++j) {
            float* wr = wre_.data() + column_[j] * kLanes;
            float* wi = wim_.data() + column_[j] * kLanes;
            const float* xr = xre_.data() + j * T + f;
            const float* xi = xim_.data() + j * T + f;
            for (size_t v = 0; v < lanes; ++v) wr[v] += xr[v];
            for (size_t v = 0; v < lanes; ++v) wi[v] += xi[v];
        }
        float best[kLanes] = {};
        if (!vector_ || !simd::hadamardPeak256x8(wre_.data(), wim_.data(), best)) {
            hadamard(wre_.data());
            hadamard(wim_.data());
            for (size_t w = 0; w < kWords; ++w)
                for (size_t v = 0; v < kLanes; ++v) {
                    const float re = wre_[w * kLanes + v], im = wim_[w * kLanes + v];
                    const float value = re * re + im * im;
                    best[v] = value > best[v] ? value : best[v];
                }
        }
        for (size_t v = 0; v < lanes; ++v) score[f + v] = best[v];
    }
}

// Two positions are compatible when some symbol of the window is the same
// symbol of a frame under both.
bool AirAligner::compatible(uint32_t a, uint32_t b, uint32_t symbols) const {
    for (uint32_t j = 0; j < std::min(symbols, period_); ++j) {
        const int sa = label_[(a + j) % period_], sb = label_[(b + j) % period_];
        if (sa >= 0 && sa == sb) return true;
    }
    return false;
}

AirAlignment AirAligner::align(const ComplexSample* window, size_t count, double fraction,
                               uint32_t symbols, double threshold, double own_threshold,
                               const ComplexBuf& taps) {
    AirAlignment result;
    symbols = std::min(symbols, kAirAlignMaxSymbols);
    symbols = static_cast<uint32_t>(std::min<size_t>(symbols, count / plan_->symbol_samples));
    if (symbols < 2 || pilot_.empty()) return result;

    transformSymbols(window, fraction, symbols, taps);
    weighBins(symbols);
    const int offsets = 2 * max_offset_ + 1;
    for (int h = 0; h < offsets; ++h) scoreOffset(h, symbols);

    size_t at = 0;
    for (size_t i = 1; i < scores_.size(); ++i)
        if (scores_[i] > scores_[at]) at = i;
    const size_t row = at / period_;
    result.offset = static_cast<int>(row) - max_offset_;
    result.phase = static_cast<uint32_t>(at % period_);
    result.score = scores_[at];

    std::vector<uint8_t>& same = same_;  // sized at construction
    for (uint32_t f = 0; f < period_; ++f) same[f] = compatible(result.phase, f, symbols) ? 1 : 0;
    double second = 0.0, own = 0.0;
    for (size_t i = 0; i < scores_.size(); ++i) {
        if (i / period_ == row) {
            if (same[i % period_]) continue;
            own = std::max(own, scores_[i]);
        }
        second = std::max(second, scores_[i]);
    }
    result.ratio = second > 0.0 ? result.score / second : 0.0;
    result.own_ratio = own > 0.0 ? result.score / own : 0.0;
    result.aligned = result.score > 0.0 && result.ratio >= threshold &&
                     (own == 0.0 || result.own_ratio >= own_threshold);
    if (!result.aligned) return result;

    // The phases handed on, best first, the winner among them.
    const double* score = scores_.data() + row * period_;
    result.phases[0] = result.phase;
    result.phase_count = 1;
    for (uint32_t f = 0; f < period_; ++f) {
        if (f == result.phase || !same[f] || score[f] * threshold < result.score) continue;
        size_t k = result.phase_count;
        while (k > 1 && score[result.phases[k - 1]] < score[f]) --k;
        if (k == kAirAlignMaxPhases) continue;
        const size_t last = std::min(result.phase_count, kAirAlignMaxPhases - 1);
        for (size_t i = last; i > k; --i) result.phases[i] = result.phases[i - 1];
        result.phases[k] = f;
        result.phase_count = last + 1;
    }
    return result;
}

// ---------------------------------------------------------------------------
// The thresholds
// ---------------------------------------------------------------------------

namespace {

/** Chance that one of two correlated trials is above a level that a trial is
 *  above with chance exp(-x), given that the other is. */
double alsoAbove(double x, double correlation) {
    const double r = std::min(std::fabs(correlation), 1.0);
    const double square = std::max(x, 0.0) * (1.0 - r) / (1.0 + r);
    return square > 6.0 ? 0.0 : std::erfc(std::sqrt(square));   // below 1e-3 it changes nothing
}

/** ln E exp(t Re T) of the pair products of one chain of m unit noise values,
 *  T = sum z_j conj(z_{j-1}), and its first two derivatives in t. It is
 *  -ln det(1 - t A) with A the chain's matrix (1/2 beside the diagonal). */
struct ChainTable {
    static constexpr size_t kSteps = 128;
    static constexpr double kTop = 2.0;       ///< t of a chain of two reaches 2
    size_t longest = 0;
    std::array<double, kSteps> t{};
    std::vector<double> k0, k1, k2;           ///< per chain length and step; k0 NaN past the pole

    explicit ChainTable(size_t longest_chain) : longest(longest_chain) {
        for (size_t i = 0; i < kSteps; ++i)
            t[i] = kTop * static_cast<double>(i + 1) / static_cast<double>(kSteps + 1);
        const double none = std::numeric_limits<double>::quiet_NaN();
        k0.assign((longest + 1) * kSteps, none);
        k1.assign(k0.size(), 0.0);
        k2.assign(k0.size(), 0.0);
        for (size_t i = 0; i < kSteps; ++i) {
            const double q = 0.25 * t[i] * t[i], dq = 0.5 * t[i], ddq = 0.5;
            double a = 1.0, a1 = 0.0, a2 = 0.0;   // determinant for m - 2, and derivatives
            double b = 1.0, b1 = 0.0, b2 = 0.0;   // for m - 1
            k0[i] = 0.0;
            if (longest >= 1) k0[kSteps + i] = 0.0;
            for (size_t m = 2; m <= longest; ++m) {
                const double d = b - q * a;
                const double d1 = b1 - dq * a - q * a1;
                const double d2 = b2 - ddq * a - 2.0 * dq * a1 - q * a2;
                if (!(d > 0.0)) break;
                const size_t at = m * kSteps + i;
                k0[at] = -std::log(d);
                k1[at] = -d1 / d;
                k2[at] = (d1 * d1 - d * d2) / (d * d);
                a = b; a1 = b1; a2 = b2;
                b = d; b1 = d1; b2 = d2;
            }
        }
    }
};

/** Expected number of separate trials with a score above a level, on noise of
 *  one unit a bin, on a grid of levels that grow by one factor. */
struct TrialCount {
    static constexpr size_t kLevels = 96;
    double log_low = 0.0, log_step = 0.0;
    std::array<double, kLevels> value{};
    std::array<double, kLevels> trials{};     ///< how many separate trials there are, counted at that level
    double at(const std::array<double, kLevels>& of, double log_level) const {
        const double x = (log_level - log_low) / log_step;
        if (x <= 0.0) return of.front();
        const size_t i = static_cast<size_t>(x);
        if (i + 1 >= kLevels) return of.back();
        const double f = x - static_cast<double>(i);
        return of[i] + f * (of[i + 1] - of[i]);
    }
};

} // namespace

AirSearchThresholds airSearchThresholds(const AirPilotPlan& plan, const AirPreamblePattern& preamble,
                                        const AirSearchRates& rates, int max_offset) {
    const size_t N = plan.fft_size, L = plan.cp_samples, Ls = plan.symbol_samples;
    const size_t S = plan.symbols, G = plan.groups;
    if (N == 0 || L == 0 || Ls == 0 || S < 2 || G == 0 || plan.sample_rate == 0)
        throw std::invalid_argument("airSearchThresholds: no pilot plan");
    if (max_offset < 0 || static_cast<size_t>(max_offset) >= N / 2)
        throw std::invalid_argument("airSearchThresholds: offset range of half the FFT or more");
    if (preamble.interval_frames != 0 && preamble.short_samples % Ls != 0)
        throw std::invalid_argument("airSearchThresholds: the preamble is not a whole number of symbols");
    if (!(rates.false_alignments_per_hour > 0.0) || !(rates.gate_openings_per_cycle > 0.0) ||
        !(rates.other_plan > 0.0))
        throw std::invalid_argument("airSearchThresholds: a rate that is not above zero");
    AirSearchThresholds out;

    // Stage 1. On noise |g|^2 over its mean is exponential at each phase, and g
    // runs over the phases as a sum over a window of L samples does: its
    // correlation falls by 1 / L a sample. The expected number of separate
    // excursions of such a process above x, watched at every sample, is
    // Ls (2 x / L) nu(sqrt(4 x / L)) exp(-x), nu the correction for watching at
    // steps only. The mean square is measured on the same samples, F = 1.5 Ls / L
    // independent phases in each of M symbols, the peak among them, so exp(-x)
    // is (1 - x / (F M))^(F M - 1) in full. The median (sqrt(ln 2) on this
    // scale) scatters by sqrt(0.36 / F), which raises the chance by the last
    // term. Looks an octave apart are nearly independent, those between are not:
    // the cycle has as many chances as octaves.
    {
        const double phases = static_cast<double>(Ls), width = static_cast<double>(L);
        const double independent = 1.5 * phases / width;
        const double octaves = 1.0 + std::log2(static_cast<double>(kAirSearchLooks.back()) / kAirSearchLooks.front());
        const double wanted = std::min(rates.gate_openings_per_cycle, 0.5) / octaves;
        const auto normal = [](double v) { return 0.5 * std::erfc(-v / std::sqrt(2.0)); };
        for (size_t l = 0; l < kAirSearchLookCount; ++l) {
            const double all = independent * kAirSearchLooks[l];
            const auto chance = [&](double x) {
                const double m = std::sqrt(4.0 * x / width);
                const double nu = (2.0 / m) * (normal(0.5 * m) - 0.5) /
                                  (0.5 * m * normal(0.5 * m) + std::exp(-0.125 * m * m) / std::sqrt(kTwoPi));
                return std::log(phases * 2.0 * x / width * nu) + (all - 1.0) * std::log1p(-x / all) +
                       0.72 * x / independent;
            };
            double low = 2.0, high = std::min(60.0, 0.999 * all);
            for (int i = 0; i < 50; ++i) {
                const double mid = 0.5 * (low + high);
                (chance(mid) > std::log(wanted) ? low : high) = mid;
            }
            const double u = std::sqrt(high) - std::sqrt(std::log(2.0));
            out.gate[l] = u * u;
        }
    }

    // Stage 2.
    uint32_t slots = 0, frames = 1;
    if (preamble.interval_frames != 0) {
        slots = static_cast<uint32_t>(preamble.short_samples / Ls) + preamble.long_symbols;
        frames = preamble.interval_frames;
    }
    const uint32_t period = slots + frames * static_cast<uint32_t>(S);
    std::vector<int> label(period, -1);
    for (uint32_t p = slots; p < period; ++p) label[p] = static_cast<int>((p - slots) % S);
    std::vector<double> weight(G, 0.0);      // pilots of each group
    double pilots = 0.0;
    for (size_t k = 0; k < plan.pilots; ++k)
        if (plan.group[k] >= 0) {
            weight[static_cast<size_t>(plan.group[k])] += 1.0;
            pilots += 1.0;
        }
    const double offsets = 2.0 * max_offset + 1.0;
    const double cycle_hours = static_cast<double>(kAirSearchCycleSymbols) * static_cast<double>(Ls) /
                               plan.sample_rate / 3600.0;
    const double wanted = std::min(0.5, rates.false_alignments_per_hour * cycle_hours /
                                            static_cast<double>(kAirSearchLookCount));
    const ChainTable chains(S);

    for (size_t l = 0; l < kAirSearchLookCount; ++l) {
        const uint32_t M = std::min(kAirSearchLooks[l], kAirAlignMaxSymbols);
        if (l > 0 && M == std::min(kAirSearchLooks[l - 1], kAirAlignMaxSymbols)) {
            out.align[l] = out.align[l - 1];
            out.own[l] = out.own[l - 1];
            continue;
        }
        const auto pairLabel = [&](uint32_t f, uint32_t j) { return std::max(label[(f + j) % period], 0); };

        // Positions of the pattern that read the same pairs are one trial.
        std::vector<std::pair<uint64_t, uint32_t>> keys(period);
        for (uint32_t f = 0; f < period; ++f) {
            uint64_t h = 1469598103934665603ull;
            for (uint32_t j = 1; j < std::min(M, period + 1); ++j)
                h = (h ^ static_cast<uint64_t>(pairLabel(f, j))) * 1099511628211ull;
            keys[f] = {h, f};
        }
        std::sort(keys.begin(), keys.end());
        std::vector<uint32_t> distinct;
        for (size_t i = 0; i < keys.size(); ++i)
            if (i == 0 || keys[i].first != keys[i - 1].first) distinct.push_back(keys[i].second);
        std::sort(distinct.begin(), distinct.end());
        // Up to this many of them stand for all.
        const size_t taken = std::min<size_t>(distinct.size(), 8);

        TrialCount count;
        const double unit = pilots * static_cast<double>(M - 1);
        count.log_low = std::log(0.1 * unit);
        count.log_step = std::log(1000.0) / static_cast<double>(TrialCount::kLevels - 1);
        // The same for the signs of another plan's pilots: products of one size
        // and phase, their signs random but the same in every frame.
        TrialCount signs;
        signs.log_low = std::log(0.02 * unit * std::ceil(static_cast<double>(M - 1) / static_cast<double>(S)));
        signs.log_step = std::log(5000.0) / static_cast<double>(TrialCount::kLevels - 1);
        double shared = 0.0;
        for (size_t i = 0; i < taken; ++i) {
            const uint32_t f = distinct[i * distinct.size() / taken];
            // The chains of neighboring symbols that this position reads, and
            // how often each symbol of a frame.
            std::vector<double> length(S + 1, 0.0), seen(S, 0.0);
            size_t run = 1;
            double pairs = 0.0;
            for (uint32_t j = 1; j < M; ++j) {
                const int s = pairLabel(f, j);
                if (s > 0) {
                    ++run;
                    pairs += 1.0;
                    seen[static_cast<size_t>(s)] += 1.0;
                } else {
                    length[run] += 1.0;
                    run = 1;
                }
            }
            length[run] += 1.0;
            if (pairs == 0.0) continue;

            // Chance of |T| above a level: the saddle point of T's transform,
            // which depends on |t| only, in the plane.
            std::array<double, ChainTable::kSteps> level{}, log_chance{};
            size_t steps = 0;
            for (size_t v = 0; v < ChainTable::kSteps; ++v) {
                double k0 = 0.0, k1 = 0.0, k2 = 0.0;
                for (size_t m = 2; m <= S; ++m) {
                    if (length[m] == 0.0) continue;
                    const size_t at = m * ChainTable::kSteps + v;
                    k0 += length[m] * chains.k0[at];
                    k1 += length[m] * chains.k1[at];
                    k2 += length[m] * chains.k2[at];
                }
                if (!std::isfinite(k0)) break;
                const double t = chains.t[v], rho = pilots * k1;
                level[steps] = rho * rho;
                log_chance[steps] = 0.5 * std::log(k1 / (t * k2)) + pilots * k0 - t * rho;
                ++steps;
            }

            // Words that read alike: the correlation of two words is that of
            // their sum with zero. Joined by a tree of the closest pairs, each
            // edge takes off the chance that both are above (Hunter's bound).
            std::array<double, kWords> alike{};
            for (size_t s = 1; s < S; ++s)
                for (size_t q = 0; q < G; ++q) alike[airWordColumn((s - 1) * G + q)] += seen[s] * weight[q];
            for (size_t h = 1; h < kWords; h <<= 1)
                for (size_t a = 0; a < kWords; a += h << 1)
                    for (size_t j = a; j < a + h; ++j) {
                        const double sum = alike[j] + alike[j + h], difference = alike[j] - alike[j + h];
                        alike[j] = sum;
                        alike[j + h] = difference;
                    }
            const double whole = alike[0];
            std::array<uint16_t, kWords> order{};
            for (size_t w = 0; w < kWords; ++w) order[w] = static_cast<uint16_t>(w);
            std::sort(order.begin(), order.end(),
                      [&](uint16_t a, uint16_t b) { return std::fabs(alike[a]) > std::fabs(alike[b]); });
            std::array<bool, kWords> spanned{};
            spanned[0] = true;
            std::vector<std::pair<double, double>> edges;   // correlation, count
            double words = 1.0;
            size_t span = 1;
            for (size_t i2 = 0; i2 < kWords && span < kWords; ++i2) {
                const size_t w = order[i2];
                if (spanned[w]) continue;
                std::array<bool, kWords> wider = spanned;
                for (size_t a = 0; a < kWords; ++a)
                    if (spanned[a]) wider[a ^ w] = true;
                spanned = wider;
                span *= 2;
                const double r = std::fabs(alike[w]) / whole;
                if (r > 1.0 - 1e-9) continue;   // the same trial, or its negative
                edges.emplace_back(r, words);
                words *= 2.0;
            }

            // The position one frame earlier reads most of the same pairs when
            // only a preamble tells the two apart.
            double overlap = 0.0;
            for (const uint32_t back : {static_cast<uint32_t>(S), slots, static_cast<uint32_t>(S) + slots}) {
                if (back == 0 || back > f) continue;
                double both = 0.0, other = 0.0;
                for (uint32_t j = 1; j < M; ++j) {
                    const int a = pairLabel(f, j), b = pairLabel(f - back, j);
                    both += a > 0 && a == b;
                    other += b > 0;
                }
                const double r = other > 0.0 ? both / std::sqrt(pairs * other) : 0.0;
                if (r < 1.0 - 1e-9) overlap = std::max(overlap, r);
            }

            const double stands_for = offsets * static_cast<double>(distinct.size()) / static_cast<double>(taken);
            const auto separate = [&](double x) {
                if (x < 1.0) return words;   // so low that rivals stand there anyway
                double n = words;
                for (const auto& e : edges) n -= e.second * alsoAbove(x, e.first);
                return std::max(n, 1.0) * (1.0 - alsoAbove(x, overlap));
            };
            double square = 0.0;
            for (const double n : seen) square += n * n;
            for (size_t i2 = 0; i2 < TrialCount::kLevels; ++i2) {
                const double at = std::exp(signs.log_low + signs.log_step * static_cast<double>(i2));
                const double p = std::erfc(std::sqrt(0.5 * at / (pilots * square)));
                if (p < 1e-20) break;
                signs.value[i2] += stands_for / offsets * separate(-std::log(p)) * p;
            }
            size_t v = 0;
            for (size_t i2 = 0; i2 < TrialCount::kLevels; ++i2) {
                const double at = std::exp(count.log_low + count.log_step * static_cast<double>(i2));
                while (v + 2 < steps && level[v + 1] < at) ++v;
                double x;
                if (at < level[0]) {
                    x = -log_chance[0] * at / level[0];
                } else {   // past the last step the line goes on
                    const double f2 = (at - level[v]) / (level[v + 1] - level[v]);
                    x = -(log_chance[v] + f2 * (log_chance[v + 1] - log_chance[v]));
                }
                if (x > 50.0) break;
                const double n = stands_for * separate(x);
                count.trials[i2] += n;
                count.value[i2] += n * std::exp(-x);
            }
            // Share of the positions that the best trial does not compete with.
            if (i == 0) {
                for (const uint32_t g : distinct) {
                    bool same = false;
                    for (uint32_t j = 0; j < std::min(M, period) && !same; ++j) {
                        const int a = label[(f + j) % period];
                        same = a >= 0 && a == label[(g + j) % period];
                    }
                    shared += same;
                }
                shared /= static_cast<double>(distinct.size());
            }
        }

        // The best trial stands at a level, and no rival within the ratio. At the
        // other offsets the rivals are as many as anywhere. At its own offset
        // they read the same bins: a level that high says that these are loud,
        // by how much the slope of the tail tells (exp(-level / loud) there).
        const double own = (1.0 - shared) / offsets, others = 1.0 - 1.0 / offsets;
        std::array<double, TrialCount::kLevels> step{}, middle{}, loud{};
        for (size_t i = 0; i + 1 < TrialCount::kLevels; ++i) {
            step[i] = count.value[i] - count.value[i + 1];
            middle[i] = count.log_low + count.log_step * (static_cast<double>(i) + 0.5);
            if (count.value[i + 1] > 0.0) {
                const double fall = std::log(count.value[i] / count.trials[i]) -
                                    std::log(count.value[i + 1] / count.trials[i + 1]);
                const double rise = std::exp(count.log_low + count.log_step * static_cast<double>(i + 1)) -
                                    std::exp(count.log_low + count.log_step * static_cast<double>(i));
                loud[i] = fall > 0.0 ? rise / fall : 0.0;
            }
        }
        const auto chance = [&](double ratio) {
            const double back = std::log(ratio);
            double sum = 0.0;
            for (size_t i = 0; i + 1 < TrialCount::kLevels; ++i) {
                if (!(step[i] > 0.0)) continue;
                double rivals = others * count.at(count.value, middle[i] - back);
                if (rivals > 40.0) continue;
                if (loud[i] > 0.0)
                    rivals += own * count.at(count.trials, middle[i] - back) *
                              std::exp(-std::exp(middle[i] - back) / loud[i]);
                sum += step[i] * std::exp(-rivals);
            }
            return sum;
        };
        const auto signChance = [&](double ratio) {
            const double back = std::log(ratio);
            double sum = 0.0;
            for (size_t i = 0; i + 1 < TrialCount::kLevels; ++i) {
                const double at = signs.log_low + signs.log_step * (static_cast<double>(i) + 0.5);
                sum += (signs.value[i] - signs.value[i + 1]) *
                       std::exp(-(1.0 - shared) * signs.at(signs.value, at - back));
            }
            return sum;
        };
        const auto solve = [](const auto& chance_of, double limit) {
            double low = 1.0, high = 100.0;
            for (int i = 0; i < 24; ++i) {
                const double mid = std::sqrt(low * high);
                (chance_of(mid) > limit ? low : high) = mid;
            }
            return high;
        };
        out.align[l] = solve(chance, wanted);
        out.own[l] = solve(signChance, std::min(0.5, rates.other_plan / static_cast<double>(kAirSearchLookCount)));
    }
    return out;
}

} // namespace gw
