// Paths that the pilots alone leave open. Part of ofdm.cpp.
//
// The pilots stand on the same carriers in every symbol, so they cannot tell a
// path from its image one period of their grid away, however long the channel
// stands still. The data carriers between them can: the power received there,
// whatever is sent, follows the channel. The search below weighs both together.

namespace {

class OpenPaths {
public:
    using cd = std::complex<double>;
    static constexpr size_t kMost = 6;   ///< paths in a set
    static constexpr size_t kSide = 8, kEach = 4;   ///< see beam()
    struct Set {
        std::vector<double> d;           ///< delays, samples
        double cost = std::numeric_limits<double>::infinity();
        double noise = 0.0;              ///< of one pilot, from what the set leaves
        double off = std::numeric_limits<double>::infinity();   ///< how far the data carriers' power lies from what the set makes of it: 0.05 at a channel error of -13 dB; infinite: not weighed
    };
    // What to weigh: `rows` symbols of `np` pilots over their reference, each
    // times amp[k] (0: left out), and the power on the data carriers.
    double turn = 0.0;                   ///< 2 pi / N
    std::vector<double> pilot_f, amp, data_f, power;
    std::vector<double> leak;            ///< of the power on a data carrier, what a tone leaves there
    std::vector<cd> cov;                 ///< the pilots' covariance, np x np
    double rows = 0.0;
    double unit = 1.0;                   ///< noise of a data carrier over that of a pilot
    double chance = 0.0;                 ///< what one more path must gain, in noise powers
    double apart = 0.0;                  ///< the least distance of two paths
    double lo = 0.0, hi = 0.0, step = 1.0;   ///< the delays tried
    double floor = 0.0;                  ///< noise of a pilot, the least any set has left

    void begin() {
        np_ = pilot_f.size(); nd_ = data_f.size(); n_ = 0.0; all_ = 0.0;
        for (size_t k = 0; k < np_; ++k) { n_ += amp[k] > 0.0; all_ += cov[k * np_ + k].real(); }
        std::vector<double> s = power;
        std::nth_element(s.begin(), s.begin() + static_cast<std::ptrdiff_t>(nd_ / 2), s.end());
        usual_ = std::max(s[nd_ / 2], 1e-300);
        logs_ = 0.0;
        for (double& p : power) { p = std::clamp(p, 1e-6 * usual_, 4.0 * usual_); logs_ += std::log(p / usual_); }   // no more than that of an interferer
        most_ = static_cast<size_t>(std::clamp(n_ - 2.0, 1.0, static_cast<double>(kMost)));
        grid_.clear(); held_.clear();
        for (double d = lo; d <= hi; d += step) { grid_.emplace_back(); ramp(d, grid_.back()); }
    }
    size_t most() const { return most_; }
    size_t places() const { return grid_.size(); }
    double place(size_t j) const { return grid_[j].d; }

    /// The set `d` as it is.
    Set weigh(std::vector<double> d) {
        Set s;
        if (d.empty() || d.size() > most_) return s;
        Ramp r;
        ramp(d.back(), r);
        const double last = d.back();
        d.pop_back();
        hold(d);
        d.push_back(last);
        s.d = d;
        s.cost = with(r, &s);
        return s;
    }
    /// The set moved to the nearest place where it suits best.
    void settle(Set& s, int passes, double reach) {
        Ramp r;
        for (int i = 0; i < passes; ++i, reach *= 0.6)
            for (size_t l = 0; l < s.d.size(); ++l) {
                std::vector<double> o = s.d;
                o.erase(o.begin() + static_cast<std::ptrdiff_t>(l));
                hold(o);
                const double from = s.d[l];
                for (const double q : {-1.0, -0.5, 0.5, 1.0}) {
                    ramp(from + q * reach, r);
                    const double c = with(r, nullptr);
                    if (c < s.cost) { s.cost = c; s.d[l] = r.d; }
                }
            }
    }
    /// The best set reached from `s`: paths are joined to it, moved anywhere,
    /// and taken out for as long as that makes it better.
    Set seek(Set s) {
        grow(s);
        again(s);
        move(s);
        Set more = s;
        grow(more);
        if (more.cost < s.cost - 1.0) { s = std::move(more); move(s); }
        settle(s, 4, step);
        again(s);
        settle(s, 4, 0.5 * step);
        return s;
    }
    /// Sets grown side by side from nothing, the best first: of each size
    /// kSide are kept, and each is grown by the kEach places that suit it best.
    /// Where the first paths found are wrong ones that suit each other, a set
    /// grown by itself has no way back.
    std::vector<Set> beam() {
        const auto better = [](const Set& x, const Set& y) { return x.cost < y.cost; };
        const auto alike = [&](const Set& x, const Set& y) {
            for (size_t l = 0; l < x.d.size(); ++l) if (std::fabs(x.d[l] - y.d[l]) >= 1.5 * step) return false;
            return true;
        };
        std::vector<Set> all, sets(1);
        std::vector<double> c(grid_.size());
        while (!sets.empty() && sets[0].d.size() < most_) {
            std::vector<Set> next;
            for (const Set& s : sets) {
                hold(s.d);
                for (size_t j = 0; j < c.size(); ++j) c[j] = with(grid_[j], nullptr);
                std::vector<size_t> at;
                for (size_t j = 0; j < c.size(); ++j)
                    if (std::isfinite(c[j]) && (j == 0 || c[j] <= c[j - 1]) && (j + 1 == c.size() || c[j] <= c[j + 1])) at.push_back(j);
                std::sort(at.begin(), at.end(), [&](size_t x, size_t y) { return c[x] < c[y]; });
                for (size_t i = 0; i < std::min(s.d.empty() ? kSide : kEach, at.size()); ++i) {
                    Set q;
                    q.d = s.d;
                    q.d.push_back(grid_[at[i]].d);
                    std::sort(q.d.begin(), q.d.end());
                    q.cost = c[at[i]];
                    if (std::none_of(next.begin(), next.end(), [&](const Set& o) { return alike(o, q); })) next.push_back(std::move(q));
                }
            }
            std::sort(next.begin(), next.end(), better);
            next.resize(std::min(next.size(), kSide));
            for (Set& q : next) settle(q, 1, step);
            std::sort(next.begin(), next.end(), better);
            all.insert(all.end(), next.begin(), next.end());
            sets = std::move(next);
        }
        std::sort(all.begin(), all.end(), better);
        return all;
    }
    /// Its cost and readings anew, by the noise known now.
    void again(Set& s) {
        for (int i = 0; i < 2 && !s.d.empty(); ++i) {
            s = weigh(std::move(s.d));
            if (!(s.noise < floor)) break;
            floor = s.noise;
        }
    }

private:
    struct Ramp { double d = 0.0; std::vector<double> pr, pi, vr, vi, cr, ci; };   ///< a path at the pilots, the covariance on that, and the path at the data carriers
    size_t np_ = 0, nd_ = 0, most_ = 1;
    double n_ = 0.0, all_ = 0.0, usual_ = 1.0, logs_ = 0.0;
    std::vector<Ramp> grid_;
    // The paths held while one more is tried.
    std::vector<Ramp> held_;
    std::vector<cd> x_;                  ///< their gains from the pilots, a row a path
    std::vector<double> got_, noisy_;    ///< at a data carrier: the power they make, and the noise their gains bring
    double left_ = 0.0;
    std::vector<double> ur_, ui_, vr_, vi_, qr_, qi_, sr_, si_;

    void ramp(double d, Ramp& r) const {
        r.d = d;
        const auto fill = [&](const std::vector<double>& f, const double* a, std::vector<double>& re, std::vector<double>& im) {
            re.resize(f.size()); im.resize(f.size());
            for (size_t k = 0; k < f.size(); ++k) {
                const double ph = -turn * f[k] * d, g = a ? a[k] : 1.0;
                re[k] = g * std::cos(ph); im[k] = g * std::sin(ph);
            }
        };
        fill(pilot_f, amp.data(), r.pr, r.pi);
        fill(data_f, nullptr, r.cr, r.ci);
        r.vr.resize(np_); r.vi.resize(np_);
        for (size_t k = 0; k < np_; ++k) {
            double re = 0.0, im = 0.0;
            for (size_t o = 0; o < np_; ++o) {
                const cd c = cov[k * np_ + o];
                re += c.real() * r.pr[o] - c.imag() * r.pi[o];
                im += c.real() * r.pi[o] + c.imag() * r.pr[o];
            }
            r.vr[k] = re; r.vi[k] = im;
        }
    }

    void hold(const std::vector<double>& d) {
        const size_t K = d.size();
        held_.resize(std::max(K, held_.size()));
        for (size_t l = 0; l < K; ++l) {   // most were held before, in another place
            size_t i = l;
            while (i < held_.size() && (held_[i].d != d[l] || held_[i].pr.size() != np_)) ++i;
            if (i < held_.size()) std::swap(held_[l], held_[i]);
            else ramp(d[l], held_[l]);
        }
        held_.resize(K);
        got_.assign(nd_, 0.0); noisy_.assign(nd_, 0.0);
        x_.assign(K * np_, cd(0.0, 0.0));
        left_ = all_;
        if (K == 0) return;
        std::vector<cd> m(K * 2 * K);
        for (size_t i = 0; i < K; ++i) {
            for (size_t j = 0; j < K; ++j) {
                double re = 0.0, im = 0.0;
                for (size_t k = 0; k < np_; ++k) {
                    re += held_[i].pr[k] * held_[j].pr[k] + held_[i].pi[k] * held_[j].pi[k];
                    im += held_[i].pr[k] * held_[j].pi[k] - held_[i].pi[k] * held_[j].pr[k];
                }
                m[i * 2 * K + j] = cd(re, im);
            }
            m[i * 2 * K + i] += 1e-6 * n_; m[i * 2 * K + K + i] = 1.0;
        }
        for (size_t i = 0; i < K; ++i) {   // positive definite: no pivoting
            const cd c = m[i * 2 * K + i];
            for (size_t j = 0; j < 2 * K; ++j) m[i * 2 * K + j] /= c;
            for (size_t o = 0; o < K; ++o) {
                if (o == i) continue;
                const cd q = m[o * 2 * K + i];
                for (size_t j = 0; j < 2 * K; ++j) m[o * 2 * K + j] -= q * m[i * 2 * K + j];
            }
        }
        std::vector<cd> xr(K * np_), g(K * K);
        for (size_t i = 0; i < K; ++i) for (size_t j = 0; j < K; ++j) for (size_t k = 0; k < np_; ++k) x_[i * np_ + k] += m[i * 2 * K + K + j] * cd(held_[j].pr[k], -held_[j].pi[k]);
        for (size_t i = 0; i < K; ++i) for (size_t j = 0; j < K; ++j) for (size_t k = 0; k < np_; ++k) xr[i * np_ + k] += m[i * 2 * K + K + j] * cd(held_[j].vr[k], -held_[j].vi[k]);
        for (size_t i = 0; i < K; ++i) for (size_t j = 0; j < K; ++j) for (size_t k = 0; k < np_; ++k) g[i * K + j] += xr[i * np_ + k] * std::conj(x_[j * np_ + k]);
        double kept = 0.0;   // what the paths explain of the pilots
        for (size_t k = 0; k < np_; ++k) for (size_t i = 0; i < K; ++i) kept += std::real(cd(held_[i].pr[k], held_[i].pi[k]) * xr[i * np_ + k]);
        left_ = all_ - kept;
        for (size_t i = 0; i < K; ++i)
            for (size_t j = 0; j <= i; ++j) {
                const double two = i == j ? 1.0 : 2.0;
                const cd a = two * g[i * K + j], b = two * m[i * 2 * K + K + j];
                const Ramp& p = held_[i]; const Ramp& q = held_[j];
                for (size_t f = 0; f < nd_; ++f) {
                    const double re = p.cr[f] * q.cr[f] + p.ci[f] * q.ci[f], im = p.ci[f] * q.cr[f] - p.cr[f] * q.ci[f];
                    got_[f] += a.real() * re - a.imag() * im;
                    noisy_[f] += b.real() * re - b.imag() * im;
                }
            }
    }

    /// The cost of the paths held and one more.
    double with(const Ramp& r, Set* told) {
        const size_t K = held_.size();
        for (const Ramp& h : held_) if (std::fabs(h.d - r.d) < apart) return std::numeric_limits<double>::infinity();
        ur_ = r.pr; ui_ = r.pi; vr_ = r.vr; vi_ = r.vi;
        double br[kMost] = {}, bi[kMost] = {}, cr[kMost] = {}, ci[kMost] = {};
        for (size_t l = 0; l < K; ++l) {   // without what the paths held make of it
            for (size_t k = 0; k < np_; ++k) {
                const cd x = x_[l * np_ + k];
                br[l] += x.real() * r.pr[k] - x.imag() * r.pi[k];
                bi[l] += x.real() * r.pi[k] + x.imag() * r.pr[k];
            }
            const double* const pr = held_[l].pr.data(); const double* const pi = held_[l].pi.data();
            const double* const wr = held_[l].vr.data(); const double* const wi = held_[l].vi.data();
            for (size_t k = 0; k < np_; ++k) {
                ur_[k] -= br[l] * pr[k] - bi[l] * pi[k];
                ui_[k] -= br[l] * pi[k] + bi[l] * pr[k];
                vr_[k] -= br[l] * wr[k] - bi[l] * wi[k];
                vi_[k] -= br[l] * wi[k] + bi[l] * wr[k];
            }
        }
        double u2 = 0.0, p2 = 0.0;
        for (size_t k = 0; k < np_; ++k) u2 += ur_[k] * ur_[k] + ui_[k] * ui_[k];
        if (!(u2 > 1e-4 * n_)) return std::numeric_limits<double>::infinity();
        for (size_t k = 0; k < np_; ++k) p2 += ur_[k] * vr_[k] + ui_[k] * vi_[k];
        p2 /= u2;
        const double free = n_ - static_cast<double>(K) - 1.0, left = std::max(left_ - p2, 1e-9 * all_), v = left / free;
        for (size_t l = 0; l < K; ++l) for (size_t k = 0; k < np_; ++k) {
            const cd x = x_[l * np_ + k];
            cr[l] += (x.real() * vr_[k] - x.imag() * vi_[k]) / u2;
            ci[l] += (x.real() * vi_[k] + x.imag() * vr_[k]) / u2;
        }
        qr_ = r.cr; qi_ = r.ci;
        sr_.assign(nd_, 0.0); si_.assign(nd_, 0.0);
        for (size_t l = 0; l < K; ++l) {
            const double* const a = held_[l].cr.data(); const double* const b = held_[l].ci.data();
            for (size_t f = 0; f < nd_; ++f) {
                qr_[f] -= a[f] * br[l] - b[f] * bi[l];
                qi_[f] -= a[f] * bi[l] + b[f] * br[l];
                sr_[f] += a[f] * cr[l] - b[f] * ci[l];
                si_[f] += a[f] * ci[l] + b[f] * cr[l];
            }
        }
        const double g2 = p2 / u2, per = 1.0 / usual_;
        double logs = 0.0, over = 0.0, prod = 1.0;
        for (size_t f = 0; f < nd_; ++f) {
            const double q2 = qr_[f] * qr_[f] + qi_[f] * qi_[f];
            const double h2 = got_[f] + q2 * g2 + 2.0 * (sr_[f] * qr_[f] + si_[f] * qi_[f]);
            const double m = std::max((std::max(h2 - v * (noisy_[f] + q2 / u2), 0.0) + v * unit + leak[f]) * per, 1e-9);
            over += power[f] * per / m;
            prod *= m;
            if (f % 8 == 7) { logs += std::log(prod); prod = 1.0; }
        }
        logs += std::log(prod);
        if (told) {
            told->noise = v;
            told->off = (logs - logs_ + over) / static_cast<double>(nd_) - 1.0;
        }
        return rows * left / floor + chance * static_cast<double>(K + 1) + rows * (logs + over);
    }

    /// The place on the grid where one more path suits best.
    double scan(size_t& at) {
        double best = std::numeric_limits<double>::infinity();
        for (size_t j = 0; j < grid_.size(); ++j) {
            const double c = with(grid_[j], nullptr);
            if (c < best) { best = c; at = j; }
        }
        return best;
    }
    void grow(Set& s) {
        while (s.d.size() < most_) {
            size_t at = 0;
            hold(s.d);
            Set m = s;
            m.cost = scan(at);
            if (!std::isfinite(m.cost)) break;
            m.d.push_back(grid_[at].d);
            settle(m, 3, step);
            if (!(m.cost < s.cost)) break;
            s = std::move(m);
        }
        while (s.d.size() > 1) {
            Set least;
            for (size_t l = 0; l < s.d.size(); ++l) {
                std::vector<double> o = s.d;
                o.erase(o.begin() + static_cast<std::ptrdiff_t>(l));
                Set m = weigh(std::move(o));
                if (m.cost < least.cost) least = std::move(m);
            }
            settle(least, 3, step);
            if (!(least.cost < s.cost)) break;
            s = std::move(least);
        }
    }
    void move(Set& s) {
        for (int i = 0; i < 8; ++i) {
            Set best = s;
            for (size_t l = 0; l < s.d.size(); ++l) {
                std::vector<double> o = s.d;
                o.erase(o.begin() + static_cast<std::ptrdiff_t>(l));
                hold(o);
                size_t at = 0;
                const double c = scan(at);
                if (c < best.cost) { best.cost = c; best.d = s.d; best.d[l] = grid_[at].d; }
            }
            if (!(best.cost < s.cost - 1.0)) return;
            settle(best, 3, step);
            s = std::move(best);
        }
    }
};

}  // namespace
