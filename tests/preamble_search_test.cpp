/**
 * @file preamble_search_test.cpp
 * @brief PreambleSearch against a direct double-precision reference.
 *
 * The search is a chain of reorderings of one sum (an FFT cross-correlation scan,
 * spectra shared between offsets, a folded short-block correlation). The
 * reference here computes the same quantities the slow way, straight from their
 * definitions, and the search must agree with it on noise, on payload, and on
 * preambles (clipped and not clipped by the start of the stream, at several
 * offsets and levels) at FFT 64, 256, 2048, and 8192:
 *
 *   - the exact search statistic T(d, m): the search's value against the largest
 *     reference value around its winner (preambles), and never above the largest
 *     reference value over every start and offset (noise and payload at FFT 64
 *     and 256, where that is affordable);
 *   - the short-block confirmation statistic at the search's own position and
 *     offset: the direct triple sum against the folded one, to rounding in double;
 *   - the periodic check's best statistic and position;
 *   - detections, positions, and offsets (exact), and a repeated call on the same
 *     window (no state carried over).
 */
#include "carrier_link.hpp"
#include "ofdm.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gw;

namespace {

using cplx = std::complex<double>;
constexpr double kTwoPi = 6.28318530717958647692;

int g_checks = 0;
int g_fail = 0;

void expect(bool ok, const std::string& what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::printf("  FAIL: %s\n", what.c_str());
    }
}

std::string fmt(const char* f, double a, double b) {
    char buf[200];
    std::snprintf(buf, sizeof buf, f, a, b);
    return buf;
}

std::string fmt1(const char* f, double a) {
    char buf[200];
    std::snprintf(buf, sizeof buf, f, a);
    return buf;
}

struct Plan {
    const char* name;
    uint32_t fft, rate, cp;
    size_t K;
    bool brute;   // the reference may scan every start and offset
};

OFDMParams makeParams(const Plan& pl) {
    OFDMParams o;
    o.fft_size = static_cast<uint16_t>(pl.fft);
    o.sample_rate = pl.rate;
    o.cp_samples = static_cast<uint16_t>(pl.cp);
    return o;
}

/** The definitions, evaluated directly. */
class Reference {
public:
    Reference(const OFDMParams& p, size_t long_syms)
        : N_(p.fft_size), cp_(p.cpLength()), L_(p.symbolLength()), K_(long_syms), fft_(p.fft_size) {
        const SubcarrierAllocation a = computeAllocation(p);
        data_ = a.data_indices;
        active_.assign(N_, 0);
        for (size_t b : a.data_indices) active_[b] = 1;
        for (size_t b : a.pilot_indices) active_[b] = 1;
        nactive_ = 0;
        for (char c : active_) nactive_ += static_cast<size_t>(c);
        ComplexBuf X = generatePreambleFreqDomain(p);
        for (size_t b : a.pilot_indices) X[b] = ComplexSample(0.f, 0.f);
        fft_.inverse(X, r_);
        for (const ComplexSample& v : r_) eref_ += std::norm(cplx(v));
        const ComplexBuf sb = generatePreambleTimeDomain(p, kCarrierShortReps, 0);
        sref_.assign(sb.begin(), sb.end());
        for (const cplx& v : sref_) esref_ += std::norm(v);
        T_ = std::max<size_t>(cp_ / 2, 1);
    }

    /** T(d, m): K bodies from d, the offset m (subcarriers) removed from the
     *  whole stretch, N max_q |sum_k c_k e^(-j 2 pi q k / 4K)|^2 / (E' sum_k e_k). */
    double stat(const ComplexBuf& x, long d, double m) const {
        const size_t G = 4 * K_;
        std::vector<cplx> c(K_, cplx(0.0, 0.0));
        double es = 0.0;
        ComplexBuf yin(N_), yout;
        for (size_t k = 0; k < K_; ++k) {
            for (size_t i = 0; i < N_; ++i) {
                const size_t pos = k * L_ + i;
                const cplx y = cplx(x[static_cast<size_t>(d) + pos]) *
                               std::polar(1.0, -kTwoPi * m * static_cast<double>(pos) / static_cast<double>(N_));
                c[k] += y * std::conj(cplx(r_[i]));
                yin[i] = ComplexSample(static_cast<float>(y.real()), static_cast<float>(y.imag()));
            }
            fft_.forward(yin, yout);
            double en = 0.0;
            for (size_t b : data_) en += std::norm(cplx(yout[b]));
            es += en / static_cast<double>(data_.size());
        }
        if (!(es > 0.0)) return 0.0;
        double best = 0.0;
        for (size_t q = 0; q < G; ++q) {
            cplx sum(0.0, 0.0);
            for (size_t k = 0; k < K_; ++k)
                sum += c[k] * std::polar(1.0, -kTwoPi * static_cast<double>(q * k % G) / static_cast<double>(G));
            best = std::max(best, std::norm(sum));
        }
        return static_cast<double>(N_) * best / (eref_ * es);
    }

    /** The short-block confirmation statistic at the long block's start d and
     *  offset f: every placement within +-T, each summed over the whole block. */
    bool confirm(const ComplexBuf& x, long d, double f, double& out) const {
        const long sl = static_cast<long>(sref_.size());
        const long Tl = static_cast<long>(T_);
        const long n = static_cast<long>(x.size());
        const long s0 = d - static_cast<long>(cp_) - sl;
        if (s0 < -sl / 2 || s0 + sl / 2 > n) return false;
        const long lo = std::max(0L, s0 - Tl);
        const long hi = std::min(n, s0 + Tl + sl);
        const size_t cnt = static_cast<size_t>(hi - lo);
        double pw = 0.0;
        for (size_t i = 0; i < cnt; ++i) pw += std::norm(cplx(x[static_cast<size_t>(lo) + i]));
        pw /= static_cast<double>(cnt);
        std::vector<cplx> z(cnt);
        for (size_t i = 0; i < cnt; ++i)
            z[i] = cplx(x[static_cast<size_t>(lo) + i]) *
                   std::polar(1.0, -kTwoPi * f * static_cast<double>(i) / static_cast<double>(N_));
        double ein = 0.0, eall = 0.0;
        ComplexBuf yin(N_), yout;
        for (size_t a = 0; a + N_ <= cnt; a += N_) {
            for (size_t i = 0; i < N_; ++i)
                yin[i] = ComplexSample(static_cast<float>(z[a + i].real()), static_cast<float>(z[a + i].imag()));
            fft_.forward(yin, yout);
            for (size_t b = 0; b < N_; ++b) {
                const double e = std::norm(cplx(yout[b]));
                eall += e;
                if (active_[b]) ein += e;
            }
        }
        if (eall > 0.0 && nactive_ > 0)
            pw *= std::max(1.0, (ein / eall) * static_cast<double>(N_) / static_cast<double>(nactive_));
        double best = 0.0;
        for (long t = -Tl; t <= Tl; ++t) {
            cplx s(0.0, 0.0);
            const long st0 = s0 + t;
            const long i0 = std::max(0L, lo - st0);
            const long i1 = std::min(sl, hi - st0);
            for (long i = i0; i < i1; ++i)
                s += z[static_cast<size_t>(st0 + i - lo)] * std::conj(sref_[static_cast<size_t>(i)]);
            best = std::max(best, std::norm(s) / (esref_ * pw));
        }
        out = best;
        return true;
    }

private:
    size_t N_, cp_, L_, K_;
    mutable FFTEngine fft_;
    std::vector<size_t> data_;
    std::vector<char> active_;
    size_t nactive_ = 0;
    ComplexBuf r_;
    std::vector<cplx> sref_;
    double eref_ = 0.0, esref_ = 0.0;
    size_t T_ = 1;
};

void addNoise(ComplexBuf& x, double sigma2, uint32_t seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> g(0.0, std::sqrt(sigma2 / 2.0));
    for (ComplexSample& v : x) v += ComplexSample(static_cast<float>(g(rng)), static_cast<float>(g(rng)));
}

void rotate(ComplexBuf& x, double off_sc, size_t N) {
    for (size_t n = 0; n < x.size(); ++n) {
        const double a = kTwoPi * off_sc * static_cast<double>(n) / static_cast<double>(N);
        x[n] = ComplexSample(static_cast<float>(cplx(x[n]).real() * std::cos(a) - cplx(x[n]).imag() * std::sin(a)),
                             static_cast<float>(cplx(x[n]).real() * std::sin(a) + cplx(x[n]).imag() * std::cos(a)));
    }
}

double meanPower(const ComplexBuf& x, size_t from, size_t to) {
    double s = 0.0;
    for (size_t i = from; i < to; ++i) s += std::norm(cplx(x[i]));
    return s / static_cast<double>(to - from);
}

/** `lead` zeros, then the preamble, zeros to W, rotated by off_sc subcarriers,
 *  noise at snr_db (per sample against the preamble's mean power). */
ComplexBuf preambleWindow(const OFDMParams& p, size_t K, size_t lead, size_t W, double off_sc, double snr_db,
                          uint32_t seed) {
    const ComplexBuf pre = generatePreambleTimeDomain(p, kCarrierShortReps, K);
    ComplexBuf x(W, ComplexSample(0.f, 0.f));
    for (size_t i = 0; i < pre.size() && lead + i < W; ++i) x[lead + i] = pre[i];
    rotate(x, off_sc, p.fft_size);
    addNoise(x, meanPower(pre, 0, pre.size()) / std::pow(10.0, snr_db / 10.0), seed);
    return x;
}

ComplexBuf noiseWindow(size_t W, uint32_t seed) {
    ComplexBuf x(W, ComplexSample(0.f, 0.f));
    addNoise(x, 1.0, seed);
    return x;
}

/** `nsym` payload symbols with their prefixes, no noise: random symbols on the
 *  data and pilot carriers. With `signed_pilots` false every symbol carries the
 *  same pilot comb, as a transmitter without the pilot signs would send it:
 *  the harder case for the search, because the comb adds up coherently over
 *  the bodies. With it true each symbol's pilots carry pilotPolarities(), as
 *  the transmitter sends them. */
ComplexBuf payloadSymbols(const OFDMParams& p, size_t nsym, uint32_t seed, bool signed_pilots) {
    const size_t N = p.fft_size, cp = p.cpLength();
    const SubcarrierAllocation a = computeAllocation(p);
    FFTEngine fft(N);
    std::mt19937 rng(seed);
    ComplexBuf x;
    std::vector<float> sgn;
    uint32_t sym = 0;
    while (x.size() < nsym * (N + cp)) {
        ComplexBuf X(N, ComplexSample(0.f, 0.f)), t;
        for (size_t b : a.data_indices)
            X[b] = ComplexSample((rng() & 1u) ? 0.7071f : -0.7071f, (rng() & 1u) ? 0.7071f : -0.7071f);
        if (signed_pilots) pilotPolarities(a, sym++, sgn);
        for (size_t i = 0; i < a.pilot_indices.size(); ++i)
            X[a.pilot_indices[i]] = signed_pilots ? a.pilot_values[i] * sgn[i] : a.pilot_values[i];
        fft.inverse(X, t);
        for (size_t i = 0; i < cp; ++i) x.push_back(t[N - cp + i]);
        for (size_t i = 0; i < N; ++i) x.push_back(t[i]);
    }
    return x;
}

/** `W` samples of payload (payloadSymbols), 30 dB above a noise floor. */
ComplexBuf payloadWindow(const OFDMParams& p, size_t W, uint32_t seed, bool signed_pilots) {
    ComplexBuf x = payloadSymbols(p, W / (p.fft_size + p.cpLength()) + 1, seed, signed_pilots);
    x.resize(W);
    addNoise(x, meanPower(x, 0, x.size()) * 1e-3, seed + 1);
    return x;
}

bool sameHit(const PreambleHit& a, const PreambleHit& b) {
    return a.found == b.found && a.confirmed == b.confirmed && a.side_lobe == b.side_lobe &&
           a.body_start == b.body_start && a.offset_sc == b.offset_sc && a.stat_a == b.stat_a && a.stat_s == b.stat_s;
}

/** The largest reference statistic over every start and every offset of the grid. */
double bruteMax(const Reference& ref, const PreambleSearch& s, const ComplexBuf& x, size_t N, size_t K,
                size_t cp) {
    const size_t span = (K - 1) * (N + cp) + N;
    const size_t short_total = kCarrierShortReps * (N / 4);
    const long jmin = static_cast<long>(cp + short_total);
    const long jmax = static_cast<long>(x.size() - span);
    const long half = static_cast<long>(s.hypotheses() / 2);
    double best = 0.0;
    for (long j = jmin; j <= jmax; ++j)
        for (long h = -half; h <= half; ++h) best = std::max(best, ref.stat(x, j, static_cast<double>(h) * kSearchStep));
    return best;
}

void runPlan(const Plan& pl) {
    std::printf("%s\n", pl.name);
    const OFDMParams p = makeParams(pl);
    const size_t N = p.fft_size, cp = p.cpLength(), L = p.symbolLength(), K = pl.K;
    PreambleSearch search(p, K, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
    const Reference ref(p, K);
    const size_t T = search.tolerance();
    const size_t short_total = kCarrierShortReps * (N / 4);
    const size_t pre_len = short_total + K * L;
    const size_t W = search.windowOverlap() + std::max<size_t>(pre_len / 2, 1);
    const double thr = search.thresholdA(kAcquirePfaA);

    // Preambles: not clipped by the stream start, clipped by it, near the edge
    // of the search range.
    // tol: the largest offset error accepted, subcarriers. It was 0.1 in every
    // case, five to ten times the error the scan on the active bins reaches. Worst
    // error measured over the four plans below: 0.0068 at 10 dB (the 15.5
    // subcarrier case), 0.0111 at 0 dB; the limits are about three times those.
    struct PCase { size_t lead; double off; double snr; double tol; };
    const PCase pcases[] = { {3 * T + 7, 0.3, 10.0, 0.02}, {T / 2 + 1, -9.5, 0.0, 0.035}, {3 * T + 1, 15.5, 10.0, 0.02}, {2 * T + 3, 0.0, 10.0, 0.02} };
    for (const PCase& c : pcases) {
        const ComplexBuf x = preambleWindow(p, K, c.lead, W, c.off, c.snr, 0x51u + static_cast<uint32_t>(c.lead));
        const long d_true = static_cast<long>(c.lead + short_total + cp);
        const PreambleHit h = search.search(x.data(), x.size());
        const PreambleHit h2 = search.search(x.data(), x.size());
        const std::string tag = fmt("preamble off %.2f, %.0f dB: ", c.off, c.snr) +
                                (c.lead < T ? "clipped " : "whole ");
        expect(sameHit(h, h2), tag + "a second call on the same window gives the same hit");
        expect(h.found && h.confirmed && !h.side_lobe, tag + "found, confirmed, no side lobe");
        expect(h.body_start == d_true, tag + "body start " + std::to_string(h.body_start) + " is " + std::to_string(d_true));
        expect(std::fabs(h.offset_sc - c.off) < c.tol, tag + fmt("offset %.4f is %.4f", h.offset_sc, c.off));
        // The search's statistic against the reference around the true start and offset.
        double rmax = 0.0;
        for (long dd = d_true - 2; dd <= d_true + 2; ++dd)
            for (double m = std::floor(2.0 * c.off) / 2.0 - 1.0; m <= std::floor(2.0 * c.off) / 2.0 + 1.5; m += kSearchStep)
                rmax = std::max(rmax, ref.stat(x, dd, m));
        expect(std::fabs(h.stat_a - rmax) <= 5e-4 * rmax, tag + fmt("search statistic %.4f, reference %.4f", h.stat_a, rmax));
        // The confirmation statistic: direct triple sum against the folded one.
        double rs = 0.0;
        const bool ok = ref.confirm(x, h.body_start, h.offset_sc, rs);
        expect(ok && h.stat_s >= 0.0 && std::fabs(h.stat_s - rs) <= 1e-8 * std::max(rs, 1.0),
               tag + fmt("confirmation %.9g, reference %.9g", h.stat_s, rs));
        if (c.off == 0.0) {
            const long span = 3;
            const PreambleHit k = search.check(x.data(), x.size(), d_true + 1, span);
            double cmax = 0.0;
            long cj = 0;
            for (long j = d_true + 1 - span; j <= d_true + 1 + span; ++j) {
                const double v = ref.stat(x, j, 0.0);
                if (v > cmax) { cmax = v; cj = j; }
            }
            expect(k.body_start == cj, tag + "periodic check position " + std::to_string(k.body_start) + " is " + std::to_string(cj));
            expect(std::fabs(k.stat_a - cmax) <= 5e-4 * cmax, tag + fmt("periodic check statistic %.4f, reference %.4f", k.stat_a, cmax));
        }
    }

    // No preamble: noise and payload. Never confirmed; the statistic never
    // above the reference's largest value, and (where the reference can afford
    // to look at every start and offset) not far below it.
    const int nwin = pl.brute ? (N <= 64 ? 3 : 1) : 1;
    // Passes: noise, payload with the same pilot comb in every symbol (a
    // transmitter without the pilot signs), payload with the pilot signs.
    for (int pass = 0; pass < 3; ++pass) {
        for (int w = 0; w < nwin; ++w) {
            const uint32_t seed = 0x700u + static_cast<uint32_t>(w) * 31u + static_cast<uint32_t>(pass);
            const ComplexBuf x = pass == 0 ? noiseWindow(W, seed) : payloadWindow(p, W, seed, pass == 2);
            const std::string tag = std::string(pass == 0 ? "noise " : pass == 1 ? "payload, constant pilots " : "payload, signed pilots ") + std::to_string(w) + ": ";
            const PreambleHit h = search.search(x.data(), x.size());
            const PreambleHit h2 = search.search(x.data(), x.size());
            expect(sameHit(h, h2), tag + "a second call on the same window gives the same hit");
            // Pure noise stays under the threshold. A payload's constant pilot
            // comb (pass 1) adds coherently over the bodies at the offsets where it
            // meets the reference's carriers, so its statistic may cross the
            // threshold; the side-lobe check and the short-block confirmation
            // are what reject it.
            if (pass == 0) expect(!h.found, tag + fmt("not found (statistic %.3f, threshold %.3f)", h.stat_a, thr));
            expect(!h.confirmed, tag + fmt("not confirmed (statistic %.3f, threshold %.3f)", h.stat_a, thr));
            if (pl.brute) {
                const double bm = bruteMax(ref, search, x, N, K, cp);
                expect(h.stat_a <= bm * (1.0 + 1e-4), tag + fmt("search statistic %.4f within the reference maximum %.4f", h.stat_a, bm));
                expect(h.stat_a >= 0.8 * bm, tag + fmt("search statistic %.4f not far below the reference maximum %.4f", h.stat_a, bm));
            }
        }
    }
}

/** A reference estimator the search does not use: the full-band Moose estimate
 *  over the K bodies from `d` (all N samples of each body, noise bins included),
 *  with the offset `m` removed. testOffsetRefinement compares the search's
 *  offset, from the scan on the active bins, against it. The result does not
 *  depend on `m` while the residual stays inside half a subcarrier. */
double fullBandOffset(const ComplexBuf& x, long d, double m, size_t N, size_t L, size_t K) {
    cplx P(0.0, 0.0);
    for (size_t k = 0; k + 1 < K; ++k) {
        const size_t a0 = static_cast<size_t>(d) + k * L;
        for (size_t i = 0; i < N; ++i) {
            const double pa = -kTwoPi * m * static_cast<double>(a0 + i) / static_cast<double>(N);
            const double pb = -kTwoPi * m * static_cast<double>(a0 + L + i) / static_cast<double>(N);
            P += std::conj(cplx(x[a0 + i]) * std::polar(1.0, pa)) * (cplx(x[a0 + L + i]) * std::polar(1.0, pb));
        }
    }
    return m + std::arg(P) * static_cast<double>(N) / (kTwoPi * static_cast<double>(L));
}

/** One cell of the offset-error table: `windows` preambles at `off_sc`
 *  subcarriers and an Es/N0 of `esn0_db` per cell of the preamble's active
 *  band (the preamble's mean power spread over the active bins), the search's
 *  fine offset against the truth, and the full-band reference estimate
 *  (fullBandOffset) against it. Only windows the search finds at the true start
 *  count. */
struct OffsetCell { size_t used = 0, tail = 0; double rms_before = 0.0, rms_after = 0.0; };

/** A found hit whose offset error is above this many subcarriers is in the
 *  tail that testOffsetTail counts. */
constexpr double kTailSubcarriers = 0.1;

OffsetCell offsetCell(const OFDMParams& p, size_t K, const PreambleSearch& search, double off_sc, double esn0_db,
                      size_t windows, uint32_t seed0) {
    const size_t N = p.fft_size, cp = p.cpLength(), L = p.symbolLength();
    const size_t short_total = kCarrierShortReps * (N / 4);
    const size_t pre_len = short_total + K * L;
    const size_t W = search.windowOverlap() + std::max<size_t>(pre_len / 2, 1);
    const SubcarrierAllocation a = computeAllocation(p);
    const double nact = static_cast<double>(a.data_indices.size() + a.pilot_indices.size());
    const ComplexBuf pre = generatePreambleTimeDomain(p, kCarrierShortReps, K);
    const double pw = meanPower(pre, 0, pre.size());
    const double sigma2 = pw * static_cast<double>(N) / (nact * std::pow(10.0, esn0_db / 10.0));
    const size_t lead = 3 * search.tolerance() + 7;
    const long d_true = static_cast<long>(lead + short_total + cp);
    OffsetCell c;
    double sb = 0.0, sa = 0.0;
    for (size_t w = 0; w < windows; ++w) {
        ComplexBuf x(W, ComplexSample(0.f, 0.f));
        for (size_t i = 0; i < pre.size() && lead + i < W; ++i) x[lead + i] = pre[i];
        rotate(x, off_sc, N);
        addNoise(x, sigma2, seed0 + static_cast<uint32_t>(w) * 7919u);
        const PreambleHit h = search.search(x.data(), x.size());
        if (!h.found || h.body_start != d_true) continue;
        const double before = fullBandOffset(x, h.body_start, h.offset_sc, N, L, K) - off_sc;
        const double after = h.offset_sc - off_sc;
        sb += before * before;
        sa += after * after;
        if (std::fabs(after) > kTailSubcarriers) ++c.tail;
        ++c.used;
    }
    if (c.used > 0) {
        c.rms_before = std::sqrt(sb / static_cast<double>(c.used));
        c.rms_after = std::sqrt(sa / static_cast<double>(c.used));
    }
    return c;
}

/** The fine offset on the active bins against the full-band reference, on four
 *  plans, at -4.37, 10, and 30 dB and offsets of 0, 0.45, and 5 subcarriers. */
constexpr size_t kTailWindows = 4000;
constexpr size_t kTailMax = 2;

void testOffsetRefinement() {
    std::printf("fine offset error (rms, subcarriers), search against the full-band reference, 400 windows a cell\n");
    std::printf("  %-26s %7s %6s %6s %9s %9s\n", "plan", "Es/N0", "offset", "used", "before", "after");
    // gain: the largest after / before ratio allowed at -4.37 dB. Measured over the
    // three offsets: FFT 64 0.33 to 0.40, FFT 128 0.66 to 0.70, SSB 0.29 to 0.34,
    // default 0.97 to 0.98 (no gain: its 256 bins are all active). Limits sit
    // about 0.10 above the measurement (the default plan only has to be no worse).
    // The limits were 0.65, 0.88, and 0.67 (FFT 64, FFT 128, SSB) for the first
    // stage followed by the fit alone, which measured 0.51 to 0.55, 0.76 to 0.78,
    // and 0.54 to 0.57; the scan on the active bins is what lowered them.
    struct OPlan { const char* name; OFDMParams p; size_t K; double gain; };
    OFDMParams ssb;
    ssb.fft_size = 256;
    ssb.sample_rate = 8000;
    CarrierRun r;
    r.first_freq = -38;
    r.count = 77;
    ssb.explicit_runs = { r };
    const OPlan plans[] = {
        {"FFT 64 CP 8 at 12 kHz", makeParams({"", 64, 12000, 8, 5, false}), 5, 0.50},
        {"FFT 128 CP 16 at 24 kHz", makeParams({"", 128, 24000, 16, 3, false}), 3, 0.80},
        {"SSB FFT 256 at 8 kHz", ssb, 4, 0.45},
        {"FFT 256 at 48 kHz", makeParams({"", 256, 48000, 32, 2, false}), 2, 1.02},
    };
    const double levels[] = { -4.37, 10.0, 30.0 };
    const double offs[] = { 0.0, 0.45, 5.0 };
    for (const OPlan& op : plans) {
        PreambleSearch search(op.p, op.K, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
        for (double lv : levels)
            for (double off : offs) {
                const OffsetCell c = offsetCell(op.p, op.K, search, off, lv, 400, 0x9A000u);
                std::printf("  %-26s %7.2f %6.2f %6zu %9.5f %9.5f\n", op.name, lv, off, c.used, c.rms_before, c.rms_after);
                const std::string tag = std::string(op.name) + fmt(" at %.2f dB, offset %.2f: ", lv, off);
                expect(c.used >= 380, tag + "found at the true start in " + std::to_string(c.used) + " of 400 windows");
                expect(c.rms_after <= c.rms_before * 1.02 + 2e-4,
                       tag + fmt("refined error %.5f not worse than the first stage %.5f", c.rms_after, c.rms_before));
                if (lv < 0.0)
                    expect(c.rms_after <= c.rms_before * op.gain,
                           tag + fmt("refined error %.5f within the planned gain on the first stage %.5f", c.rms_after, c.rms_before));
            }
    }
}

/** The tail of the fine offset: on a narrow plan the full-band first stage the
 *  fine offset used to start from takes in mostly noise, and some hits were
 *  0.1 to 0.3 subcarrier off, more than the fit on the active bins could
 *  repair (the receiver then locked off its carrier, its channel estimate
 *  collapsed, and the first frame was lost). The fraction of found hits
 *  with an error above kTailSubcarriers is gated on the SSB plan (77 of 256
 *  bins) at -4.37 and -5.37 dB. Measured over 4000 windows a level at offset
 *  0.3: the first-stage-then-fit search had 6 of 3993 found hits in the tail
 *  at -4.37 dB and 56 of 3982 at -5.37 dB; the scan on the active bins has 0
 *  and 0. The limit of 2 sits above the measurement and under both old counts. */
void testOffsetTail() {
    std::printf("fine offset tail (SSB plan), %zu windows a level\n", kTailWindows);
    OFDMParams ssb;
    ssb.fft_size = 256;
    ssb.sample_rate = 8000;
    CarrierRun r;
    r.first_freq = -38;
    r.count = 77;
    ssb.explicit_runs = { r };
    const size_t K = 4;
    PreambleSearch search(ssb, K, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
    for (double lv : {-4.37, -5.37}) {
        const OffsetCell c = offsetCell(ssb, K, search, 0.3, lv, kTailWindows, 0x9B000u);
        std::printf("  %.2f dB: %zu found at the true start, %zu with an offset error above %.2f subcarrier, rms %.5f\n",
                    lv, c.used, c.tail, kTailSubcarriers, c.rms_after);
        expect(c.used >= kTailWindows * 95 / 100, fmt("%.2f dB: found at the true start in %.0f windows", lv, static_cast<double>(c.used)));
        char msg[200];
        std::snprintf(msg, sizeof msg, "%.2f dB: %zu hits with an offset error above %.1f subcarrier (need at most %zu)",
                      lv, c.tail, kTailSubcarriers, kTailMax);
        expect(c.tail <= kTailMax, msg);
    }
}

/** A narrow plan searches past the range it is given, so a preamble past that
 *  range is found at its own offset (and refused by the receiver) instead of
 *  aliasing into the range; a plan that fills its FFT keeps the plain range.
 *  Measured on the SSB plan with the receiver's frame (a data-cell Es/N0 of
 *  10 dB, 100 windows each): 94 found at the true offset at 24, 26, 28, 30,
 *  and 34 subcarriers, none aliased into the range; with the plain range of 22
 *  and the same windows, none found at the true offset and 3 to 5 aliased at
 *  24 to 30. The windows here use a per-sample level of 10 dB against the
 *  preamble's mean power, with the gates set under that. */
void testNarrowReach() {
    std::printf("narrow plan reach\n");
    OFDMParams ssb;
    ssb.fft_size = 256;
    ssb.sample_rate = 8000;
    CarrierRun r;
    r.first_freq = -38;
    r.count = 77;
    ssb.explicit_runs = { r };
    const double range = kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers;
    const size_t K = 4;
    PreambleSearch narrow(ssb, K, range);
    PreambleSearch wide(makeParams({"", 256, 48000, 32, 2, false}), 2, range);
    expect(wide.hypotheses() == preambleSearchHypotheses(range),
           "a plan that fills its FFT keeps the plain range: " + std::to_string(wide.hypotheses()) + " hypotheses");
    expect(narrow.hypotheses() > preambleSearchHypotheses(range),
           "the SSB plan searches past the plain range: " + std::to_string(narrow.hypotheses()) + " hypotheses");
    expect(narrow.hypotheses() == preambleSearchHypothesesFor(ssb, range) &&
               wide.hypotheses() == preambleSearchHypothesesFor(makeParams({"", 256, 48000, 32, 2, false}), range),
           "preambleSearchHypothesesFor counts the grid each search tests");
    for (double off : {24.0, 28.0, 34.0}) {
        size_t right = 0, alias_in = 0;
        const OFDMParams& p = ssb;
        const size_t N = p.fft_size, short_total = kCarrierShortReps * (N / 4);
        const size_t lead = 3 * narrow.tolerance() + 7;
        const long d_true = static_cast<long>(lead + short_total + p.cpLength());
        for (uint32_t w = 1; w <= 50; ++w) {
            const double sgn = (w & 1u) ? -1.0 : 1.0;
            const ComplexBuf x = preambleWindow(p, K, lead, narrow.windowSamples(), sgn * off, 10.0, 0x7A000u + w);
            const PreambleHit h = narrow.search(x.data(), x.size());
            if (!h.confirmed) continue;
            if (h.body_start == d_true && std::fabs(h.offset_sc - sgn * off) < 1.0) ++right;
            else if (std::fabs(h.offset_sc) <= kCarrierDriftLimitSubcarriers + 0.5) ++alias_in;
        }
        std::printf("  offset %.0f subcarriers: confirmed at its own offset %zu, aliased into the range %zu of 50 windows\n", off, right, alias_in);
        expect(alias_in == 0, fmt("offset %.0f: aliased into the accept range in %.0f of 50 windows (need 0)", off, static_cast<double>(alias_in)));
        expect(right >= 48, fmt("offset %.0f: confirmed at its own offset in %.0f of 50 windows (need 48; measured 50)", off, static_cast<double>(right)));
    }
}

/** What the block that follows a found preamble does to it. continues() refuses
 *  a block whose following symbols keep correlating with the long body at the
 *  block's offset: a payload that carries the same pilot comb in every symbol
 *  can add up coherently as a long block. It is reached only for a hit whose
 *  short block is present, so each window here has one. Three cases on each plan
 *  and level:
 *   - a real preamble followed by signed-pilot payload: never refused;
 *   - the same preamble followed by more copies of its long symbol (at half
 *     amplitude, so the first K bodies stay the best start): refused;
 *   - a real preamble followed by payload that carries the same pilot comb in
 *     every symbol (a transmitter without the pilot signs): not refused, since
 *     the comb sits on the pilot bins, which the reference leaves out, so its
 *     bodies add as noise;
 *   - a short block followed at once by that payload, with no long symbols: the
 *     comb alone is found at a wrong start and offset, and the short-block
 *     confirmation rejects it before continues() is asked (the statistic reads
 *     1 to 4 against a threshold of 13.7 on FFT 64), so nothing is confirmed
 *     and nothing reaches the guard. */
struct ContinuesCount { size_t windows = 0, reached = 0, refused = 0, confirmed = 0; };

ContinuesCount continuesCase(const OFDMParams& p, size_t K, int kind, double esn0_db, size_t windows, uint32_t seed0) {
    const size_t N = p.fft_size, cp = p.cpLength(), L = p.symbolLength();
    const size_t short_total = kCarrierShortReps * (N / 4);
    const SubcarrierAllocation a = computeAllocation(p);
    const double nact = static_cast<double>(a.data_indices.size() + a.pilot_indices.size());
    const ComplexBuf pre = generatePreambleTimeDomain(p, kCarrierShortReps, K);
    const double pw = meanPower(pre, 0, pre.size());
    const double sigma2 = pw * static_cast<double>(N) / (nact * std::pow(10.0, esn0_db / 10.0));
    const ComplexBuf shortOnly = generatePreambleTimeDomain(p, kCarrierShortReps, 0);
    const size_t lead = 24;
    const long d_true = static_cast<long>(lead + short_total + cp);
    const PreambleSearch search(p, K, kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
    ContinuesCount c;
    for (size_t w = 0; w < windows; ++w) {
        ComplexBuf body;   // what follows the lead
        if (kind == 1) {
            body = generatePreambleTimeDomain(p, kCarrierShortReps, 3 * K);
            for (size_t i = short_total + K * L; i < body.size(); ++i) body[i] *= 0.5f;
        } else {
            // 0: preamble, signed-pilot payload; 2: preamble, constant-comb
            // payload; 3: short block alone, constant-comb payload.
            body = kind == 3 ? shortOnly : pre;
            ComplexBuf pay = payloadSymbols(p, 2 * K + 2, seed0 + static_cast<uint32_t>(w), kind == 0);
            const double g = std::sqrt(pw / meanPower(pay, 0, pay.size()));
            for (ComplexSample& v : pay) v *= static_cast<float>(g);
            body.insert(body.end(), pay.begin(), pay.end());
        }
        ComplexBuf x(lead + body.size(), ComplexSample(0.f, 0.f));
        std::copy(body.begin(), body.end(), x.begin() + static_cast<std::ptrdiff_t>(lead));
        addNoise(x, sigma2, seed0 * 31u + static_cast<uint32_t>(w) * 7919u + 5u);
        ++c.windows;
        const PreambleHit h = search.search(x.data(), x.size());
        if (kind != 3 && h.body_start != d_true) continue;
        if (!h.found || h.side_lobe || h.stat_s < search.thresholdS(kAcquirePfaS)) continue;
        ++c.reached;   // the short block is there: continues() decides
        if (h.confirmed) ++c.confirmed; else ++c.refused;
    }
    return c;
}

void testContinues() {
    std::printf("continues(): the block that follows a found preamble\n");
    OFDMParams ssb;
    ssb.fft_size = 256;
    ssb.sample_rate = 8000;
    CarrierRun r;
    r.first_freq = -38;
    r.count = 77;
    ssb.explicit_runs = { r };
    struct CPlan { const char* name; OFDMParams p; size_t K; };
    const CPlan plans[] = {
        {"FFT 64 CP 8 at 12 kHz", makeParams({"", 64, 12000, 8, 5, false}), 5},
        {"SSB FFT 256 at 8 kHz", ssb, 4},
    };
    const char* kinds[] = { "preamble, then payload", "preamble, then more long symbols",
                            "preamble, then constant-comb payload", "short block, then constant-comb payload" };
    // Es/N0 a cell of -4.37 dB is mode 48's loss point. Measured over 300 windows a
    // cell on FFT 64 and the SSB plan: the preamble is found at its true start in
    // 289 to 300 of 300 windows at -4.37 dB (the lowest is the case with more long
    // symbols on FFT 64), 300 at 10 and 30 dB; with payload or constant-comb
    // payload after it 1 window is refused (constant comb, FFT 64, -4.37 dB) and
    // none otherwise; the limit is set by the false-refusal probability of 1e-3
    // a window the guard is designed for (0.3 expected in 300; more than 3 has a
    // probability near 3e-4). With more long symbols after it every one found is
    // refused. With the short block and the comb alone a preamble is found by
    // chance in 8 of 43,200 windows (24 seeds): more than 2 in 300 has a
    // probability near 3e-5. The floor of 280 sits under the lowest count.
    const size_t windows = 300, floor_found = 280, kRefusedMax = 3, kChanceMax = 2;
    for (const CPlan& cp : plans)
        for (double lv : {-4.37, 10.0, 30.0})
            for (int kind = 0; kind < 4; ++kind) {
                const ContinuesCount c = continuesCase(cp.p, cp.K, kind, lv, windows, 0xC0000u + static_cast<uint32_t>(kind) * 977u);
                std::printf("  %-24s %6.2f dB  %-40s: %zu windows, short block present in %zu, refused %zu, confirmed %zu\n",
                            cp.name, lv, kinds[kind], c.windows, c.reached, c.refused, c.confirmed);
                const std::string tag = std::string(cp.name) + fmt(" at %.2f dB, ", lv, 0.0) + kinds[kind] + ": ";
                const std::string cnt = " (" + std::to_string(c.reached) + " reached, " + std::to_string(c.refused) + " refused)";
                if (kind == 0 || kind == 2) {
                    expect(c.reached >= floor_found, tag + "the preamble is found at its true start" + cnt);
                    expect(c.refused <= kRefusedMax, tag + "a real preamble is not refused" + cnt);
                } else if (kind == 1) {
                    expect(c.reached >= floor_found, tag + "the block is found at its true start" + cnt);
                    expect(c.confirmed == 0 && c.refused == c.reached, tag + "a block followed by more long symbols is refused" + cnt);
                } else {
                    expect(c.confirmed <= kChanceMax, tag + "no block is confirmed" + cnt);
                }
            }
}

/** The offset-hypothesis count for ranges that are not numbers, are absurd, or
 *  sit at the edge of what the search can tell apart. The count used to cast
 *  the range to long unchecked: a huge range, an infinity, or a NaN made that
 *  cast undefined and the 2 * half + 1 after it overflowed (found by the
 *  undefined-behavior sanitizer on the validator's refusal of a range of 1e300).
 *  A range past the widest one (half the largest FFT, in subcarriers) gets the
 *  count of the widest, and the search itself refuses to be built with it. */
void testRangeBounds() {
    std::printf("search range bounds\n");
    const double widest = 0.5 * static_cast<double>(constants::MAX_FFT_SIZE);
    const size_t h_widest = preambleSearchHypotheses(widest);
    expect(h_widest == 2 * static_cast<size_t>(constants::MAX_FFT_SIZE) + 1,
           "the widest range counts one hypothesis per half subcarrier: " + std::to_string(h_widest));
    const double inf = std::numeric_limits<double>::infinity();
    const double bad[] = {1e300, 1e18, 9.3e18 * kSearchStep, inf, std::nan(""), std::nextafter(widest, inf), widest + 0.5};
    for (double r : bad)
        expect(preambleSearchHypotheses(r) == h_widest, fmt1("range %g counts as the widest range", r));
    expect(preambleSearchHypotheses(-1.0) == 1 && preambleSearchHypotheses(-1e300) == 1 &&
               preambleSearchHypotheses(0.0) == 1,
           "a negative range and a range of 0 each test the one offset 0");
    expect(preambleSearchHypotheses(0.5) == 3 && preambleSearchHypotheses(widest - 0.5) == h_widest - 2,
           "the count steps by two for each half subcarrier of range");
    const size_t h_k = preambleSearchHypotheses(kCarrierDriftLimitSubcarriers + kSearchGuardSubcarriers);
    expect(h_k == 89, "the default range keeps its count: " + std::to_string(h_k));

    // The search is built for the widest range and refuses what is past it.
    const OFDMParams p = makeParams({"", 64, 12000, 8, 5, false});
    bool built = true;
    try { const PreambleSearch s(p, 2, widest); (void)s; } catch (const std::exception&) { built = false; }
    expect(built, "a search of the widest range is built");
    for (double r : {1e300, inf, std::nan(""), widest + 0.5}) {
        bool refused = false;
        try { const PreambleSearch s(p, 2, r); (void)s; } catch (const std::invalid_argument&) { refused = true; }
        expect(refused, fmt1("a search of range %g is refused", r));
    }
}

} // namespace

int main() {
    try {
        testRangeBounds();
        testOffsetRefinement();
        testOffsetTail();
        testNarrowReach();
        testContinues();
        const Plan plans[] = {
            {"FFT 64 at 12 kHz, CP 8", 64, 12000, 8, 5, true},
            {"FFT 256 at 48 kHz, CP 32", 256, 48000, 32, 2, true},
            {"FFT 2048 at 48 kHz, CP 256", 2048, 48000, 256, 2, false},
            {"FFT 8192 at 48 kHz, CP 1024", 8192, 48000, 1024, 2, false},
        };
        for (const Plan& pl : plans) runPlan(pl);
    } catch (const std::exception& e) {
        std::printf("preamble_search_test: exception: %s\n", e.what());
        return 2;
    }
    std::printf("preamble_search_test: %d checks, %d failed\n", g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}
