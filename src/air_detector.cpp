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

bool validCell(ComplexSample y, float nv) {
    return std::isfinite(y.real()) && std::isfinite(y.imag()) && std::isfinite(nv) && nv > 0.f;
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

int64_t AirDetector::push(const ComplexSample* y, const float* nv) {
    Stat st;
    double sumP = 0, sumNv = 0;
    size_t n = 0;
    for (size_t k = 0; k < cells_; ++k) {
        if (!validCell(y[k], nv[k])) continue;
        sumP += std::norm(y[k]);
        sumNv += static_cast<double>(nv[k]);
        ++n;
    }
    if (n > 0) {
        const double dn = static_cast<double>(n);
        st.usable = true;
        st.nv = sumNv / dn;
        st.P = sumP / dn;
        st.S = st.P - st.nv;
        st.v = ((kappa_ - 1.0) + 2.0 * st.nv + st.nv * st.nv) / dn;

        double q = 0;
        if (bpsk_) {
            double qi = 0;
            for (size_t k = 0; k < cells_; ++k)
                if (validCell(y[k], nv[k])) qi += static_cast<double>(y[k].imag()) * y[k].imag();
            q = 2.0 * qi / dn;
            st.imp = (q - st.nv) / (st.nv * std::sqrt(2.0 / dn)) > kImpSigma;
        } else {
            const double a0 = std::sqrt(std::max(st.P - st.nv, 0.05));
            std::vector<ComplexSample> xh(cells_);
            double num = 0, den = 0;
            for (size_t k = 0; k < cells_; ++k) {
                if (!validCell(y[k], nv[k])) continue;
                const ComplexSample z(static_cast<float>(y[k].real() / a0),
                                      static_cast<float>(y[k].imag() / a0));
                float best = std::numeric_limits<float>::max();
                for (const ComplexSample& p : pts_) {
                    const float d = std::norm(z - p);
                    if (d < best) { best = d; xh[k] = p; }
                }
                num += static_cast<double>((std::conj(xh[k]) * y[k]).real());
                den += static_cast<double>(std::norm(xh[k]));
            }
            const double a = den > 0 ? num / den : 0.0;
            double r = 0;
            for (size_t k = 0; k < cells_; ++k) {
                if (!validCell(y[k], nv[k])) continue;
                const ComplexSample e(static_cast<float>(y[k].real() - a * xh[k].real()),
                                      static_cast<float>(y[k].imag() - a * xh[k].imag()));
                r += static_cast<double>(std::norm(e));
            }
            q = r / dn;
            const double hi = std::max(kImpRatioDD, 1.0 + kImpSigma / std::sqrt(dn));
            const double sigmaP = std::sqrt(st.v);
            const bool zpow = (st.P - 1.0 - st.nv) / sigmaP > kImpSigma;
            st.imp = q > hi * st.nv || (zpow && q > kImpRatioDDLow * st.nv);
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
        r.var_add = static_cast<float>(std::max(0.0, c.P - 1.0 - c.nv));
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
        for (size_t k = 0; k < n; ++k) nv[k] += r.var_add;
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
