#pragma once

// Noise variance of every carrier, read from the data cells themselves.
//
// A cell y of a symbol whose channel power is h2 is a point of the constellation
// plus noise of variance v / h2, each point as likely as the next: the
// logarithm of that mixture, summed over the cells of a carrier, is the
// likelihood of v there. It is kept on a grid of levels, so nothing has to
// converge, and it holds at any SNR and for any constellation that is a grid
// of its two axes (BPSK, QPSK, square QAM, the layered 16 points). The
// likelihoods of a carrier add up over the frames with a fading memory. A
// carrier whose noise has changed forgets what came before. Neighbors are
// joined by a Markov chain across the carriers; how stiff it is, the data
// decide: white noise ends near one figure for the band, a narrow band of
// noise keeps its edges.

#include "types.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <vector>

#if (defined(_M_X64) || defined(__SSE2__)) && !defined(GW_CELL_NOISE_PLAIN)
#include <emmintrin.h>
#define GW_CELL_NOISE_SSE2 1
#endif

namespace gw {

/** Four floats side by side: SSE2, which every x86-64 has, or a loop with the
 *  same operations in the same order, so that both give the same bits. */
struct Four {
#if defined(GW_CELL_NOISE_SSE2)
    __m128 v;
    static Four of(float x) { return {_mm_set1_ps(x)}; }
    static Four at(const float* p) { return {_mm_loadu_ps(p)}; }
    void to(float* p) const { _mm_storeu_ps(p, v); }
    friend Four operator+(Four a, Four b) { return {_mm_add_ps(a.v, b.v)}; }
    friend Four operator-(Four a, Four b) { return {_mm_sub_ps(a.v, b.v)}; }
    friend Four operator*(Four a, Four b) { return {_mm_mul_ps(a.v, b.v)}; }
    static Four larger(Four a, Four b) { return {_mm_max_ps(a.v, b.v)}; }
    /** 2^n for whole n of -126 to 127, given as floats. */
    static Four powerOfTwo(Four n) {
        return {_mm_castsi128_ps(_mm_slli_epi32(_mm_add_epi32(_mm_cvttps_epi32(n.v), _mm_set1_epi32(127)), 23))};
    }
    /** Cut off toward 0. */
    static Four whole(Four a) { return {_mm_cvtepi32_ps(_mm_cvttps_epi32(a.v))}; }
#else
    float v[4];
    static Four of(float x) { return {{x, x, x, x}}; }
    static Four at(const float* p) { return {{p[0], p[1], p[2], p[3]}}; }
    void to(float* p) const { for (int i = 0; i < 4; ++i) p[i] = v[i]; }
    friend Four operator+(Four a, Four b) { for (int i = 0; i < 4; ++i) a.v[i] += b.v[i]; return a; }
    friend Four operator-(Four a, Four b) { for (int i = 0; i < 4; ++i) a.v[i] -= b.v[i]; return a; }
    friend Four operator*(Four a, Four b) { for (int i = 0; i < 4; ++i) a.v[i] *= b.v[i]; return a; }
    static Four larger(Four a, Four b) { for (int i = 0; i < 4; ++i) a.v[i] = a.v[i] > b.v[i] ? a.v[i] : b.v[i]; return a; }
    static Four powerOfTwo(Four n) { for (int i = 0; i < 4; ++i) n.v[i] = std::ldexp(1.f, static_cast<int>(n.v[i])); return n; }
    static Four whole(Four a) { for (int i = 0; i < 4; ++i) a.v[i] = static_cast<float>(static_cast<int>(a.v[i])); return a; }
#endif
    float sum() const { float p[4]; to(p); return (p[0] + p[2]) + (p[1] + p[3]); }
    /** e^a for a of -80 to 0, to 3 parts in 10^7; below -80 it is e^-80. */
    static Four exp(Four a) {
        a = larger(a, of(-80.f));
        const Four n = whole(a * of(1.44269504f) - of(0.5f));
        const Four x = (a - n * of(0.693359375f)) + n * of(2.12194440e-4f);
        Four y = of(1.f / 720.f);
        for (const float c : {1.f / 120.f, 1.f / 24.f, 1.f / 6.f, 0.5f, 1.f, 1.f}) y = y * x + of(c);
        return y * powerOfTwo(n);
    }
};

class CellNoise {
public:
    static constexpr int    G    = 80;           ///< levels of the grid
    static_assert(G % 4 == 0);
    static constexpr double kStep = 0.17269;     ///< between two, in ln (0.75 dB)
    static constexpr int    kTabLevels = 296;    ///< levels of the constellation tables
    static constexpr int    kTabLow = 160;       ///< levels of them below a cell's own signal power
    static constexpr double kMemory = 200.0;     ///< cells a carrier remembers
    static constexpr double kChange = 1e-3;      ///< chance of a change, a carrier and frame
    static constexpr int    kLoud = 14;          ///< steps of 3 dB a symbol may be louder by
    static constexpr size_t kLoudCells = 96;     ///< cells of a symbol that are asked, about
    static constexpr int    kGainPasses = 4;     ///< of a carrier's cells, for its gain
    static constexpr double kGainLeast = 12.0;   ///< cells that tell a gain, at least
    static constexpr double kGainMost = 0.5;     ///< a gain is off by, at most: beyond that cells pass for other points
    static constexpr size_t kGainSide = 3;       ///< carriers on either side that tell how much of a gain is noise

    /** Carriers in rising frequency: `freq` of each, `data` its place among
     *  the data carriers of a symbol or -1. */
    void setCarriers(std::vector<int> freq, std::vector<int> data) {
        freq_ = std::move(freq); data_ = std::move(data);
        reset();
    }
    void reset() {
        const size_t K = freq_.size();
        old_.assign(K * G, 0.f); new_.assign(K * G, 0.f); post_.assign(K * G, 1.f / G);
        lnv_.assign(K, 0.0); have_ = false; anchored_ = false;
    }
    bool   have() const { return have_; }
    size_t carriers() const { return freq_.size(); }
    /** ln of the noise variance of carrier `k`. */
    double lnVar(size_t k) const { return lnv_[k]; }

    void setPoints(const ComplexBuf& points) {
        if (points.size() == points_.size() && std::equal(points.begin(), points.end(), points_.begin())) return;
        points_ = points;
        std::vector<double> x, y;
        for (const ComplexSample& p : points) { x.push_back(p.real()); y.push_back(p.imag()); }
        axis_[0].build(levels(x)); axis_[1].build(levels(y));
    }

    /** `S` symbols of `Nd` equalized cells with each cell's channel power (0:
     *  the cell says nothing). `guess` is where the grid is centered the first
     *  time, a variance. */
    void feedCells(const ComplexSample* cells, const float* h2, size_t S, size_t Nd, double guess) {
        const size_t K = freq_.size();
        if (!anchored_) { low_ = std::log(std::max(guess, 1e-30)) - kStep * (G / 3); anchored_ = true; }
        std::fill(new_.begin(), new_.end(), 0.f);
        float iv[G], lv[G];
        for (int g = 0; g < G; ++g) { const double l = low_ + kStep * g; lv[g] = static_cast<float>(l); iv[g] = static_cast<float>(std::exp(-l)); }
        double most = 0.0;
        for (size_t k = 0; k < K; ++k) {
            if (data_[k] < 0) continue;
            float* const L = &new_[k * G];
            const size_t i = static_cast<size_t>(data_[k]);
            double e = 0.0, n = 0.0;
            for (size_t s = 0; s < S; ++s) {
                const float p = h2[s * Nd + i];
                if (!(p > 0.f)) continue;
                const ComplexSample y = cells[s * Nd + i];
                if (!std::isfinite(y.real()) || !std::isfinite(y.imag())) continue;
                float dx, dy;
                const long at = std::lround((low_ - std::log(static_cast<double>(p))) / kStep) + kTabLow;
                const size_t sh = static_cast<size_t>(std::clamp<long>(at, 0, kTabLevels - G));
                const float* const a = axis_[0].row(std::fabs(y.real()), dx) + sh;
                const float* const b = axis_[1].row(std::fabs(y.imag()), dy) + sh;
                for (int g = 0; g < G; g += 4) (Four::at(L + g) + (Four::at(a + g) + Four::at(b + g))).to(L + g);
                e += static_cast<double>(p) * (static_cast<double>(dx) * dx + static_cast<double>(dy) * dy);
                n += 1.0;
            }
            const Four e4 = Four::of(static_cast<float>(e)), n4 = Four::of(static_cast<float>(n));
            for (int g = 0; g < G; g += 4) (Four::at(L + g) - (e4 * Four::at(iv + g) + n4 * Four::at(lv + g))).to(L + g);
            most = std::max(most, n);
        }
        forget_ = std::max(0.0, 1.0 - most / kMemory);
    }

    /** Noise on top of the carriers' own, the same on every carrier, for each of
     *  `S` symbols: a click or a crash is over within a few of them. 0 for a
     *  symbol like the others. Before the first settle() every carrier's own is
     *  taken for `guess`. */
    void loudSymbols(const ComplexSample* cells, const float* h2, size_t S, size_t Nd, double guess, std::vector<double>& w) const {
        w.assign(S, 0.0);
        std::vector<double> v; std::vector<size_t> at;
        for (size_t k = 0; k < freq_.size(); ++k) {
            if (data_[k] < 0) continue;
            at.push_back(static_cast<size_t>(data_[k]));
            v.push_back(have_ ? std::exp(lnv_[k]) : std::max(guess, 1e-30));
        }
        if (S < 8 || at.size() < 8) return;
        // A share of the carriers tells enough.
        const size_t step = std::max<size_t>(1, at.size() / kLoudCells), n = at.size() / step;
        std::vector<double> t = v;
        std::nth_element(t.begin(), t.begin() + static_cast<std::ptrdiff_t>(t.size() / 4), t.end());
        // Louder by less than this costs the decoder little, and an estimate
        // of the channel that lags in a fade looks the same.
        const double least = 4.0 * t[t.size() / 4];
        constexpr size_t U = kLoud + 1;
        double add[U] = {0.0};
        for (size_t u = 1; u < U; ++u) add[u] = least * std::pow(2.0, static_cast<double>(u) - 1.0);
        std::vector<double> lnV(n * U), iV(n * U);
        for (size_t j = 0; j < n; ++j)
            for (size_t u = 0; u < U; ++u) { const double x = v[j * step] + add[u]; lnV[j * U + u] = std::log(x); iV[j * U + u] = 1.0 / x; }
        // The channel may be stronger or weaker than it was taken for: a fade is
        // no noise, and its best symbols must not be taken for loud ones. These
        // gains, and the one that fits the nearest points best: a dense
        // constellation tells a hundredth from noise, and a turn as well.
        static constexpr double gain[] = {0.6, 0.75, 0.87, 1.15, 1.33, 1.6};
        constexpr size_t C = sizeof(gain) / sizeof(gain[0]);
        constexpr double other = 0.3;
        // ln of the likelihood of cell y, channel power p, with noise of ln lv and inverse iv.
        const auto ln = [&](double re, double im, double p, double lv, double iv) {
            float dx, dy;
            const float* const a = axis_[0].row(static_cast<float>(re), dx);
            const float* const b = axis_[1].row(static_cast<float>(im), dy);
            const long g = std::clamp<long>(std::lround((lv - std::log(p)) / kStep) + kTabLow, 0, kTabLevels - 1);
            return static_cast<double>(a[g]) + static_cast<double>(b[g]) - p * (static_cast<double>(dx) * dx + static_cast<double>(dy) * dy) * iv - lv;
        };
        // Two states along the symbols: like the others, or louder by any of the steps.
        std::vector<double> l0(S, 1.0), l1(S, 1.0), mean(S, 0.0), f(2 * S, 0.0);
        for (size_t s = 0; s < S; ++s) {
            double L[U] = {0.0}, G2[C + 1] = {0.0}, xx = 0.0;
            std::complex<double> xy(0.0, 0.0);
            for (size_t j = 0; j < n; ++j) {
                const size_t i = s * Nd + at[j * step];
                const double p = static_cast<double>(h2[i]);
                const ComplexSample y = cells[i];
                if (!(p > 0.0) || !std::isfinite(y.real()) || !std::isfinite(y.imag())) continue;
                const double re = std::fabs(static_cast<double>(y.real())), im = std::fabs(static_cast<double>(y.imag()));
                float dx, dy;
                (void)axis_[0].row(static_cast<float>(re), dx); (void)axis_[1].row(static_cast<float>(im), dy);
                const std::complex<double> x(std::copysign(1.0, static_cast<double>(y.real())) * (re - static_cast<double>(dx)),
                                             std::copysign(1.0, static_cast<double>(y.imag())) * (im - static_cast<double>(dy)));
                xy += p * std::complex<double>(y) * std::conj(x); xx += p * std::norm(x);
                for (size_t u = 0; u < U; ++u) L[u] += ln(re, im, p, lnV[j * U + u], iV[j * U + u]);
                for (size_t c = 0; c < C; ++c) G2[c] += ln(re / gain[c], im / gain[c], p * gain[c] * gain[c], lnV[j * U], iV[j * U]);
            }
            const std::complex<double> fit = xx > 0.0 && std::norm(xy) > 0.0 ? xy / xx : std::complex<double>(1.0, 0.0);
            for (size_t j = 0; j < n; ++j) {
                const size_t i = s * Nd + at[j * step];
                const double p = static_cast<double>(h2[i]);
                if (!(p > 0.0) || !std::isfinite(cells[i].real()) || !std::isfinite(cells[i].imag())) continue;
                const std::complex<double> y = std::complex<double>(cells[i]) / fit;
                G2[C] += ln(std::fabs(y.real()), std::fabs(y.imag()), p * std::norm(fit), lnV[j * U], iV[j * U]);
            }
            const double top = std::max(*std::max_element(L, L + U), *std::max_element(G2, G2 + C + 1));
            double q = (1.0 - other) * std::exp(L[0] - top), z = 0.0, m = 0.0;
            for (size_t c = 0; c <= C; ++c) q += other / static_cast<double>(C + 1) * std::exp(G2[c] - top);
            for (size_t u = 1; u < U; ++u) { const double e = std::exp(L[u] - top); z += e; m += e * add[u]; }
            l0[s] = std::max(q, 1e-200);
            l1[s] = std::max(z / kLoud, 1e-200); mean[s] = z > 0.0 ? m / z : 0.0;
        }
        constexpr double in = 1e-3, stay = 0.7;
        double p0 = 1.0 - in, p1 = in;
        for (size_t s = 0; s < S; ++s) {
            if (s) { const double q0 = p0 * (1.0 - in) + p1 * (1.0 - stay), q1 = p0 * in + p1 * stay; p0 = q0; p1 = q1; }
            p0 *= l0[s]; p1 *= l1[s]; const double z = 1.0 / (p0 + p1); p0 *= z; p1 *= z;
            f[2 * s] = p0; f[2 * s + 1] = p1;
        }
        double b0 = 1.0, b1 = 1.0;
        for (size_t s = S; s-- > 0;) {
            const double a = f[2 * s] * b0, b = f[2 * s + 1] * b1;
            w[s] = b / (a + b) * mean[s];
            const double u0 = b0 * l0[s], u1 = b1 * l1[s];
            b0 = (1.0 - in) * u0 + in * u1; b1 = (1.0 - stay) * u0 + stay * u1;
            const double z = 1.0 / (b0 + b1); b0 *= z; b1 *= z;
        }
        // What nearly all of them have is the carriers' own noise, risen.
        t = w; std::sort(t.begin(), t.end());
        const double all = t[S / 8];
        for (double& x : w) x = std::max(0.0, x - all);
    }

    /** The gain each carrier's cells still have: what the channel estimate is
     *  wrong by there, the same in all `S` symbols. The estimate comes from the
     *  pilots, and one that suits them can miss the carriers between them. The
     *  cells tell: each is a point of the constellation, known nearly for sure
     *  or by its likelihood, times that gain. `g` has one for every data carrier
     *  of a symbol, 1 where nothing can be told from noise. `h2` and `guess` as
     *  for feedCells(). */
    void gains(const ComplexSample* cells, const float* h2, size_t S, size_t Nd, double guess, std::vector<std::complex<double>>& g) {
        using cd = std::complex<double>;
        g.assign(Nd, cd(1.0, 0.0));
        const size_t K = freq_.size();
        std::vector<double> z(K, -1.0);   // how far a gain is from one, in noise powers of its own; -1: not read
        std::vector<double> lp(S);
        for (size_t k = 0; k < K; ++k) {
            if (data_[k] < 0) continue;
            const size_t i = static_cast<size_t>(data_[k]);
            const double lv = have_ ? lnv_[k] : std::log(std::max(guess, 1e-30));
            double n = 0.0;
            for (size_t s = 0; s < S; ++s) {
                const ComplexSample y = cells[s * Nd + i];
                const double p = static_cast<double>(h2[s * Nd + i]);
                const bool use = p > 0.0 && std::isfinite(y.real()) && std::isfinite(y.imag());
                lp[s] = use ? std::log(p) : std::numeric_limits<double>::infinity();
                n += use;
            }
            if (n < kGainLeast) continue;
            cd at(1.0, 0.0);
            double xx = 0.0, left = 0.0, known = 0.0;
            for (int pass = 0; pass < kGainPasses; ++pass) {
                const cd turn = 1.0 / at;
                const double la = std::log(std::norm(at));
                cd xy(0.0, 0.0); double yy = 0.0;
                cd pull(0.0, 0.0); double pulls = 0.0;
                xx = 0.0;
                for (size_t s = 0; s < S; ++s) {
                    if (!std::isfinite(lp[s])) continue;
                    const double p = static_cast<double>(h2[s * Nd + i]);
                    const cd y(cells[s * Nd + i]), u = y * turn;
                    const size_t t = static_cast<size_t>(std::clamp<long>(std::lround((lv - lp[s] - la) / kStep) + kTabLow, 0, kTabLevels - 1));
                    double re = 0.0, im = 0.0, re2 = 0.0, im2 = 0.0;
                    axis_[0].likely(u.real(), t, re, re2);
                    axis_[1].likely(u.imag(), t, im, im2);
                    const cd one = p * (y * cd(re, -im) - at * (re2 + im2));
                    pull += one; pulls += std::norm(one);
                    xy += p * y * cd(re, -im);
                    xx += p * (re2 + im2);
                    yy += p * std::norm(y);
                }
                if (!(xx > 0.0)) break;
                known = pulls - std::norm(pull) / n;   // cells whose point is a guess tell less of the gain than their number
                at = xy / xx;
                left = yy - std::norm(at) * xx;
                if (!(std::norm(at - 1.0) < kGainMost * kGainMost)) { xx = 0.0; break; }
            }
            if (!(xx > 0.0) || !(left > 0.0)) continue;
            // The noise a gain read from all of `known` would have, less what the
            // passes have not come to yet: from guessed points they come slowly.
            const double v = left / (n - 1.0), part = std::clamp(known / (xx * v), 1e-6, 1.0);
            const double come = 1.0 - std::pow(1.0 - part, kGainPasses);
            z[k] = std::norm(at - 1.0) * known / (v * v * come * come);
            g[i] = at;
        }
        // Read from so few cells a gain has noise of its own. The carriers about
        // it say how much of what is read is that (Stein's estimate): where all
        // of it is, the cells stay as they are.
        for (size_t k = 0; k < K; ++k) {
            if (data_[k] < 0) continue;
            double sum = 0.0, c = 0.0;
            if (z[k] >= 0.0)
                for (size_t q = k - std::min(k, kGainSide); q <= std::min(k + kGainSide, K - 1); ++q)
                    if (z[q] >= 0.0 && std::abs(freq_[q] - freq_[k]) <= static_cast<int>(2 * kGainSide)) { sum += z[q]; c += 1.0; }
            cd& w = g[static_cast<size_t>(data_[k])];
            w = 1.0 + (sum > 0.0 ? std::max(0.0, 1.0 - std::max(c - 1.0, 1.0) / sum) : 0.0) * (w - 1.0);
        }
    }

    /** What feedCells() gave joins the memory. */
    void settle() {
        const size_t K = freq_.size();
        if (K == 0) return;
        for (size_t k = 0; k < K; ++k) level(&new_[k * G]);
        changed_ = 0.0;
        if (have_) forgetChanged();
        for (size_t j = 0; j < K * G; ++j) old_[j] += new_[j];
        for (size_t k = 0; k < K; ++k) level(&old_[k * G]);
        smooth();
        have_ = true;
        recenter();
    }

private:
    struct Axis {
        std::vector<double> lev;      // of the points, not negative
        std::vector<double> pts;      // all of them
        double fine = 1.0, edge = 0.0, wide = 0.1;
        size_t n1 = 0, n2 = 300;
        std::vector<float> tab, nearest;
        std::vector<std::vector<float>> mean;   // by level, made when asked for: a point's mean and mean square, given what was received
        void build(const std::vector<double>& all) {
            lev.clear();
            pts = all; mean.assign(kTabLevels, std::vector<float>());
            double gap = 1e9, top = 0.0;
            for (size_t i = 0; i < all.size(); ++i) { if (all[i] >= -1e-6) lev.push_back(std::fabs(all[i])); if (i) gap = std::min(gap, all[i] - all[i - 1]); top = std::max(top, all[i]); }
            if (all.size() < 2) gap = 1.0;
            fine = gap / 16.0; edge = top + 0.5 * gap;
            n1 = static_cast<size_t>(std::ceil(edge / fine)); edge = fine * static_cast<double>(n1);
            tab.assign((n1 + n2) * kTabLevels, 0.f); nearest.assign(n1 + n2, 0.f);
            for (size_t r = 0; r < n1 + n2; ++r) {
                const double a = r < n1 ? (static_cast<double>(r) + 0.5) * fine : edge + (static_cast<double>(r - n1) + 0.5) * wide;
                double q = lev.front(); for (double p : lev) if (std::fabs(a - p) < std::fabs(a - q)) q = p;
                nearest[r] = static_cast<float>(q);
                for (int t = 0; t < kTabLevels; ++t) {
                    const double v = std::exp(kStep * (t - kTabLow));
                    double s = 0.0; for (double p : all) s += std::exp(-((a - p) * (a - p) - (a - q) * (a - q)) / v);
                    tab[r * kTabLevels + static_cast<size_t>(t)] = static_cast<float>(std::log(s));
                }
            }
        }
        size_t place(float a) const {
            if (a < edge) return std::min(n1 - 1, static_cast<size_t>(a / fine));
            return n1 + std::min(n2 - 1, static_cast<size_t>(std::min((a - edge) / wide, 1e6)));
        }
        const float* row(float a, float& d) const {
            const size_t r = place(a);
            d = a - nearest[r];
            return &tab[r * kTabLevels];
        }
        /** The point sent, given `y` and noise of level `t`: its mean and mean square. */
        void likely(double y, size_t t, double& x, double& x2) {
            std::vector<float>& m = mean[t];
            if (m.empty()) {
                m.resize(2 * (n1 + n2));
                const double v = std::exp(kStep * (static_cast<double>(t) - kTabLow));
                for (size_t r = 0; r < n1 + n2; ++r) {
                    const double a = r < n1 ? (static_cast<double>(r) + 0.5) * fine : edge + (static_cast<double>(r - n1) + 0.5) * wide;
                    const double q = static_cast<double>(nearest[r]);
                    double w = 0.0, w1 = 0.0, w2 = 0.0;
                    for (double p : pts) { const double e = std::exp(-((a - p) * (a - p) - (a - q) * (a - q)) / v); w += e; w1 += e * p; w2 += e * p * p; }
                    m[2 * r] = static_cast<float>(w1 / w); m[2 * r + 1] = static_cast<float>(w2 / w);
                }
            }
            const size_t r = place(static_cast<float>(std::fabs(y)));
            x = std::copysign(static_cast<double>(m[2 * r]), y); x2 = static_cast<double>(m[2 * r + 1]);
        }
    };
    static std::vector<double> levels(std::vector<double> x) {
        std::sort(x.begin(), x.end());
        std::vector<double> o;
        for (double v : x) if (o.empty() || v - o.back() > 1e-5) o.push_back(v);
        return o;
    }
    static void level(float* p) {
        Four m = Four::at(p);
        for (int g = 4; g < G; g += 4) m = Four::larger(m, Four::at(p + g));
        float a[4]; m.to(a);
        const Four most = Four::of(std::max({a[0], a[1], a[2], a[3]})), least = Four::of(-400.f);
        for (int g = 0; g < G; g += 4) Four::larger(Four::at(p + g) - most, least).to(p + g);
    }
    // Changed or not, a chain of two states across the carriers. Unchanged: the
    // new cells by what was known. Changed: by any level alike.
    void forgetChanged() {
        const size_t K = freq_.size();
        std::vector<double>& l0 = c0_; std::vector<double>& l1 = c1_;
        l0.assign(K, 0.0); l1.assign(K, 0.0);
        for (size_t k = 0; k < K; ++k) {
            const float* const L = &new_[k * G]; const float* const P = &post_[k * G];
            Four a = Four::of(0.f), b = Four::of(0.f);
            for (int g = 0; g < G; g += 4) { const Four e = Four::exp(Four::at(L + g)); a = a + e * Four::at(P + g); b = b + e; }
            l0[k] = std::max(static_cast<double>(a.sum()), 1e-200); l1[k] = static_cast<double>(b.sum()) / G;
        }
        constexpr double stay = 0.9;
        const double in = kChange * (1.0 - stay) / (1.0 - kChange);     // the share kChange in the long run
        std::vector<double>& f = cf_; f.assign(2 * K, 0.0);
        double p0 = 1.0 - kChange, p1 = kChange;
        for (size_t k = 0; k < K; ++k) {
            if (k) { const double q0 = p0 * (1.0 - in) + p1 * (1.0 - stay), q1 = p0 * in + p1 * stay; p0 = q0; p1 = q1; }
            p0 *= l0[k]; p1 *= l1[k]; const double s = 1.0 / (p0 + p1); p0 *= s; p1 *= s;
            f[2 * k] = p0; f[2 * k + 1] = p1;
        }
        double b0 = 1.0, b1 = 1.0;
        for (size_t k = K; k-- > 0;) {
            const double a = f[2 * k] * b0, b = f[2 * k + 1] * b1, pc = b / (a + b);
            changed_ += pc;
            const Four keep = Four::of(static_cast<float>(forget_ * (1.0 - pc)));
            for (int g = 0; g < G; g += 4) (Four::at(&old_[k * G + static_cast<size_t>(g)]) * keep).to(&old_[k * G + static_cast<size_t>(g)]);
            const double u0 = b0 * l0[k], u1 = b1 * l1[k];
            b0 = (1.0 - in) * u0 + in * u1; b1 = (1.0 - stay) * u0 + stay * u1;
            const double s = 1.0 / (b0 + b1); b0 *= s; b1 *= s;
        }
    }
    // One step of the chain: most of it stays, the rest moves by a few levels,
    // a little goes anywhere.
    static void move(const float* p, float* q, int kind) {
        float t[G + 16];
        Four sum = Four::of(0.f);
        for (int g = 0; g < 8; ++g) { t[g] = 0.f; t[G + 8 + g] = 0.f; }
        for (int g = 0; g < G; g += 4) { const Four a = Four::at(p + g); a.to(t + 8 + g); sum = sum + a; }
        static constexpr float w[3][5] = {   // stays, +-1, +-2, +-4, +-8
            {0.990f, 0.0045f, 0.0003f, 0.0001f, 0.00005f},
            {0.700f, 0.120f, 0.020f, 0.006f, 0.0035f},
            {0.300f, 0.150f, 0.100f, 0.060f, 0.035f}};
        const float* const c = w[kind];
        const Four any = Four::of(sum.sum() * (kind == 0 ? 1e-5f : kind == 1 ? 1e-4f : 1e-3f));
        const Four c0 = Four::of(c[0]), c1 = Four::of(c[1]), c2 = Four::of(c[2]), c3 = Four::of(c[3]), c4 = Four::of(c[4]);
        for (int g = 0; g < G; g += 4) {
            const float* const m = t + 8 + g;
            (c0 * Four::at(m) + c1 * (Four::at(m - 1) + Four::at(m + 1)) + c2 * (Four::at(m - 2) + Four::at(m + 2)) +
             c3 * (Four::at(m - 4) + Four::at(m + 4)) + c4 * (Four::at(m - 8) + Four::at(m + 8)) + any).to(q + g);
        }
    }
    // p by the likelihoods, made to add up to one; what it added up to.
    static float weigh(float* p, const float* lik) {
        Four z = Four::of(0.f);
        for (int g = 0; g < G; g += 4) { const Four a = Four::at(p + g) * Four::at(lik + g); a.to(p + g); z = z + a; }
        const float sum = std::max(z.sum(), 1e-37f);
        const Four s = Four::of(1.f / sum), least = Four::of(1e-30f);
        for (int g = 0; g < G; g += 4) Four::larger(Four::at(p + g) * s, least).to(p + g);
        return sum;
    }
    void smooth() {
        const size_t K = freq_.size();
        lik_.resize(K * G);
        for (size_t j = 0; j < K * G; j += 4) Four::exp(Four::at(&old_[j])).to(&lik_[j]);
        double ev[3];
        for (int c = 0; c < 3; ++c) {
            std::vector<float>& F = fwd_[c]; std::vector<float>& P = pos_[c];
            F.resize(K * G); P.resize(K * G);
            float p[G], q[G];
            for (int g = 0; g < G; ++g) p[g] = 1.f / G;
            double sum = 0.0;
            for (size_t k = 0; k < K; ++k) {
                if (k) { const int d = std::clamp(freq_[k] - freq_[k - 1], 1, 8); for (int i = 0; i < d; ++i) { move(p, q, c); std::copy(q, q + G, p); } }
                sum += std::log(static_cast<double>(weigh(p, &lik_[k * G])));
                std::copy(p, p + G, &F[k * G]);
            }
            ev[c] = sum;
            for (int g = 0; g < G; ++g) p[g] = 1.f;
            for (size_t k = K; k-- > 0;) {
                float* const to = &P[k * G];
                Four z = Four::of(0.f);
                for (int g = 0; g < G; g += 4) { const Four v = Four::at(&F[k * G + static_cast<size_t>(g)]) * Four::at(p + g); v.to(to + g); z = z + v; }
                const Four s = Four::of(1.f / std::max(z.sum(), 1e-37f));
                for (int g = 0; g < G; g += 4) (Four::at(to + g) * s).to(to + g);
                if (k == 0) break;
                weigh(p, &lik_[k * G]);
                const int d = std::clamp(freq_[k] - freq_[k - 1], 1, 8); for (int i = 0; i < d; ++i) { move(p, q, c); std::copy(q, q + G, p); }
            }
        }
        const double top = std::max({ev[0], ev[1], ev[2]});
        double w[3], ws = 0.0; for (int c = 0; c < 3; ++c) { w[c] = std::exp(ev[c] - top); ws += w[c]; }
        const Four w0 = Four::of(static_cast<float>(w[0] / ws)), w1 = Four::of(static_cast<float>(w[1] / ws)), w2 = Four::of(static_cast<float>(w[2] / ws));
        static constexpr float kFirst[4] = {0.f, 1.f, 2.f, 3.f};
        for (size_t k = 0; k < K; ++k) {
            Four m = Four::of(0.f), at = Four::at(kFirst);
            for (int g = 0; g < G; g += 4) {
                const size_t j = k * G + static_cast<size_t>(g);
                const Four p = w0 * Four::at(&pos_[0][j]) + w1 * Four::at(&pos_[1][j]) + w2 * Four::at(&pos_[2][j]);
                p.to(&post_[j]); m = m + p * at; at = at + Four::of(4.f);
            }
            lnv_[k] = low_ + kStep * static_cast<double>(m.sum());
        }
        for (int c = 0; c < 3; ++c) stiff_[c] = w[c] / ws;
    }
    // Keep the grid about the noise of the quieter carriers.
    void recenter() {
        const size_t K = freq_.size();
        std::vector<double>& t = c0_; t.assign(lnv_.begin(), lnv_.end());
        std::nth_element(t.begin(), t.begin() + static_cast<std::ptrdiff_t>(K / 4), t.end());
        const long at = std::lround((t[K / 4] - low_) / kStep), d = at - G / 3;
        if (std::labs(d) < G / 8) return;
        low_ += kStep * static_cast<double>(d);
        for (std::vector<float>* v : {&old_, &post_})
            for (size_t k = 0; k < K; ++k) {
                float b[G]; const float* const a = &(*v)[k * G];
                for (long g = 0; g < G; ++g) b[g] = a[std::clamp<long>(g + d, 0, G - 1)];
                std::copy(b, b + G, &(*v)[k * G]);
            }
    }

    std::vector<int> freq_, data_;
    ComplexBuf points_;
    Axis axis_[2];
    std::vector<float> old_, new_, post_, lik_, fwd_[3], pos_[3];
    std::vector<double> lnv_, c0_, c1_, cf_;
    double low_ = 0.0, forget_ = 0.0, changed_ = 0.0, stiff_[3] = {0, 0, 0};
    bool have_ = false, anchored_ = false;
public:
    const double* stiffness() const { return stiff_; }
};

} // namespace gw
