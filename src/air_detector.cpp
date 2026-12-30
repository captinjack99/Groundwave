#include "air_detector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace gw {

namespace {

size_t windowCells(size_t cells) {
    const size_t w = (kDropCells + cells - 1) / cells;
    return w < 1 ? 1 : w;
}

// Past this power a cell tells nothing, and the sums over the cells would leave
// the range of a float: it counts as one that is not finite.
constexpr float kCellPowerMost = 1e30f;

bool validCell(ComplexSample y, float nv) {
    return std::norm(y) <= kCellPowerMost && std::isfinite(nv) && nv > 0.f;
}

}  // namespace

AirDetector::AirDetector(const ComplexBuf& constellation, size_t cellsPerSymbol)
    : cells_(cellsPerSymbol), w_(0), bpsk_(false), kappa_(1.0), pts_(constellation) {
    if (cellsPerSymbol == 0) throw std::invalid_argument("AirDetector: zero cells per symbol");
    if (constellation.empty()) throw std::invalid_argument("AirDetector: empty constellation");
    w_ = windowCells(cellsPerSymbol);
    lens_ = windowLengths(cellsPerSymbol);
    double m2 = 0, m4 = 0;
    bool real = true;
    for (const ComplexSample& p : constellation) {
        const double a = std::norm(p);
        m2 += a;
        m4 += a * a;
        if (p.imag() != 0.f) real = false;
    }
    if (!(m2 > 0)) throw std::invalid_argument("AirDetector: constellation has no power");
    m2 /= static_cast<double>(constellation.size());
    m4 /= static_cast<double>(constellation.size());
    kappa_ = m4 / (m2 * m2);
    bpsk_ = constellation.size() == 2 && real;
    if (bpsk_) return;
    for (const ComplexSample& p : constellation) {
        re_.push_back(p.real());
        im_.push_back(p.imag());
    }
    for (std::vector<double>* a : {&re_, &im_}) {
        std::sort(a->begin(), a->end());
        a->erase(std::unique(a->begin(), a->end()), a->end());
    }
    if (re_.size() * im_.size() != constellation.size())
        throw std::invalid_argument("AirDetector: the constellation is not a rectangular grid");
}

std::vector<size_t> AirDetector::windowLengths(size_t cells) {
    if (cells == 0) throw std::invalid_argument("AirDetector: zero cells per symbol");
    const size_t w = windowCells(cells);
    std::vector<size_t> out;
    for (size_t len = 1;; len = std::min(2 * len, w + 1)) {
        out.push_back(len);
        if (len == w + 1) break;
    }
    return out;
}

void AirDetector::reset() {
    stats_.clear();
    first_ = 0;
    next_ = 0;
}

void AirDetector::release(int64_t s) {
    while (first_ < s && !stats_.empty()) {
        stats_.pop_front();
        ++first_;
    }
}

// Log likelihood, up to a constant, of every `step`-th cell when each point of
// the constellation is equally likely, the signal's amplitude is `level`, and the
// noise is `f` times the variance held. The two parts of a cell are independent.
double AirDetector::likelihood(const ComplexSample* y, const float* nv, double level, double f, size_t step) const {
    double sum = 0;
    for (size_t k = 0; k < cells_; k += step) {
        if (!validCell(y[k], nv[k])) continue;
        const double c = 1.0 / (f * nv[k]);
        for (int part = 0; part < 2; ++part) {
            const std::vector<double>& a = part ? im_ : re_;
            const double x = part ? y[k].imag() : y[k].real();
            size_t i = static_cast<size_t>(std::lower_bound(a.begin(), a.end(), x / level) - a.begin());
            if (i == a.size() || (i > 0 && x / level - a[i - 1] < a[i] - x / level)) --i;
            const auto far = [&](size_t j) { const double d = x - level * a[j]; return d * d * c; };
            const double near = far(i);
            double p = 1.0;
            for (size_t j = i + 1; j < a.size(); ++j) {
                const double e = far(j) - near;
                if (e > 30.0) break;
                p += std::exp(-e);
            }
            for (size_t j = i; j-- > 0;) {
                const double e = far(j) - near;
                if (e > 30.0) break;
                p += std::exp(-e);
            }
            sum += std::log(p) - near - 0.5 * std::log(f);
        }
    }
    return sum;
}

// The noise, as a multiple of the variance held, that makes the cells most
// likely, and that likelihood: octaves from `from` until past `to` and past the
// best, then a parabola through the best and its neighbors.
double AirDetector::likelyNoise(const ComplexSample* y, const float* nv, double level, double from, double to,
                                double& best) const {
    const size_t step = (cells_ + kImpFitCells - 1) / kImpFitCells;
    double f = from, low = 0, high = 0;
    best = likelihood(y, nv, level, from, step);
    double before = best;
    for (double g = 2.0 * from; g < 4.0 * to || f == 0.5 * g; g *= 2.0) {
        const double at = likelihood(y, nv, level, g, step);
        if (f == 0.5 * g) high = at;
        if (at > best) { best = at; f = g; low = before; }
        before = at;
    }
    const double den = low - 2.0 * best + high;
    return f > from && den < 0 ? f * std::exp2(0.5 * (low - high) / den) : f;
}

int64_t AirDetector::push(const ComplexSample* y, const float* nv) {
    Stat st;
    size_t n = 0;
    double su = 0, sS = 0, wex = 0, wnv = 0, qi = 0;
    for (size_t k = 0; k < cells_; ++k) {
        if (!validCell(y[k], nv[k])) continue;
        const double v = static_cast<double>(nv[k]);
        const double p = static_cast<double>(std::norm(y[k]));
        // One over the variance of |y|^2: the weight of the cell in a mean.
        const double u = 1.0 / ((kappa_ - 1.0) + 2.0 * v + v * v);
        double s = p - v;
        if (bpsk_) {
            // The noise is the same in both parts and the signal is in one: the
            // difference is the signal power whatever the receiver's noise
            // estimate is, with the spread p - v has when that estimate is right.
            const double im2 = static_cast<double>(y[k].imag()) * y[k].imag();
            s = p - 2.0 * im2;
            qi += 2.0 * im2 / v;
        }
        su += u;
        sS += u * s;
        wex += u * v * (p - 1.0 - v);
        wnv += u * v * v;
        ++n;
    }
    if (n > 0) {
        const double dn = static_cast<double>(n);
        st.usable = true;
        st.S = sS / su;
        st.v = 1.0 / su;
        if (bpsk_) {
            const double q = qi / dn;
            st.imp = (q - 1.0) / std::sqrt(2.0 / dn) > kImpSigma;
            st.noise = std::max(1.0, q);
        } else {
            // The residual over the noise held, against the decisions of the
            // cells over `level` and with their amplitude fitted.
            const auto residual = [&](double level, double& a) {
                double num = 0, den = 0;
                for (size_t k = 0; k < cells_; ++k) {
                    if (!validCell(y[k], nv[k])) continue;
                    const ComplexSample z(static_cast<float>(y[k].real() / level),
                                          static_cast<float>(y[k].imag() / level));
                    float best = std::numeric_limits<float>::max();
                    for (const ComplexSample& p : pts_) {
                        const float d = std::norm(z - p);
                        if (d < best) { best = d; near_[k] = p; }
                    }
                    num += static_cast<double>((std::conj(near_[k]) * y[k]).real()) / nv[k];
                    den += static_cast<double>(std::norm(near_[k])) / nv[k];
                }
                a = den > 0 ? num / den : 0.0;
                double r = 0;
                for (size_t k = 0; k < cells_; ++k) {
                    if (!validCell(y[k], nv[k])) continue;
                    const ComplexSample e(static_cast<float>(y[k].real() - a * near_[k].real()),
                                          static_cast<float>(y[k].imag() - a * near_[k].imag()));
                    r += static_cast<double>(std::norm(e)) / nv[k];
                }
                return r / dn;
            };
            // At the level expected first. The symbol's own, for a gain that has
            // moved, wanders with the points that were sent, by more than half
            // the spacing of a high order's outer points.
            near_.resize(cells_);
            double level = 1.0;
            double q = residual(1.0, level);
            if (q > kImpRatioDDLow) {
                double own = 1.0;
                const double r = residual(std::sqrt(std::max(st.S, 0.05)), own);
                if (r < q) { q = r; level = own; }
            }
            const double excess = wex / wnv;              // power excess over the noise held
            const double hi = std::max(kImpRatioDD, 1.0 + kImpSigma / std::sqrt(dn));
            const bool zpow = excess * std::sqrt(wnv) > kImpSigma;
            st.imp = q > hi || (zpow && q > kImpRatioDDLow);
            if (st.imp) {
                // The residual of a strong burst says too little: decisions on
                // noise alone leave a sixth of the points' squared spacing. The
                // spread of the cells over the whole constellation tells, at the
                // level expected, or at the fitted one when that is clearly likelier.
                const double from = std::max(1.0, 0.25 * q), to = std::max(q, 1.0 + excess);
                double expected = 0, fitted = 0;
                double f = likelyNoise(y, nv, 1.0, from, to, expected);
                if (level > 0 && level != 1.0) {
                    const double g = likelyNoise(y, nv, level, from, to, fitted);
                    if (fitted > expected + kImpGainEvidence) f = g;
                }
                st.noise = std::max(1.0, f);
            }
        }
    }
    stats_.push_back(st);
    ++next_;
    while (stats_.size() > kAirDetHistory) {
        stats_.pop_front();
        ++first_;
    }
    return next_ - 1;
}

AirDetResult AirDetector::judge(int64_t s, int64_t last) const {
    if (!known(s)) throw std::out_of_range("AirDetector::judge: symbol not held");
    AirDetResult r;
    const Stat& c = stat(s);
    if (!c.usable) return r;
    if (c.imp) {
        r.state = AirDetState::Impulse;
        r.var_scale = static_cast<float>(std::min(c.noise, static_cast<double>(kCellPowerMost)));
        return r;
    }
    if (last > next_ - 1) last = next_ - 1;
    int64_t la = last - s;
    if (la < 0) la = 0;
    if (la > static_cast<int64_t>(w_)) la = static_cast<int64_t>(w_);

    bool low = false;
    double mlow = 1.0;
    for (size_t lenU : lens_) {
        const int64_t len = static_cast<int64_t>(lenU);
        for (int64_t t0 = s - len + 1; t0 <= s && !low; ++t0) {
            if (t0 + len - 1 > s + la) break;
            if (t0 < first_) continue;
            double sm = 0, vs = 0;
            int nn = 0;
            for (int64_t t = t0; t < t0 + len; ++t) {
                const Stat& u = stat(t);
                if (!u.usable || u.imp) continue;
                sm += u.S;
                vs += u.v;
                ++nn;
            }
            if (!nn) continue;
            const double m = sm / nn;
            const double z = (1.0 - m) / (std::sqrt(vs) / nn);
            if (m < kDropFrac && z > kDropSigma) {
                low = true;
                mlow = m;
            }
        }
        if (low) break;
    }
    r.m_low = mlow;
    if (low && c.S < kDropOwn) {
        if (mlow < kEraseFloor) {
            r.state = AirDetState::Erased;
        } else {
            r.state = AirDetState::Rescaled;
            r.scale = static_cast<float>(std::sqrt(std::min(1.0, mlow)));
        }
    }
    return r;
}

void AirDetector::apply(const AirDetResult& r, ComplexSample* y, float* nv, size_t n) {
    switch (r.state) {
    case AirDetState::Clean:
        break;
    case AirDetState::Impulse:
        for (size_t k = 0; k < n; ++k) nv[k] *= r.var_scale;
        break;
    case AirDetState::Rescaled:
        for (size_t k = 0; k < n; ++k) {
            y[k] = ComplexSample(y[k].real() / r.scale, y[k].imag() / r.scale);
            nv[k] = nv[k] / (r.scale * r.scale);
        }
        break;
    case AirDetState::Erased:
        for (size_t k = 0; k < n; ++k) nv[k] = std::numeric_limits<float>::infinity();
        break;
    }
}

}  // namespace gw
