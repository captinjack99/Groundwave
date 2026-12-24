/**
 * @file preamble_search.cpp
 * @brief Joint search for the covered long preamble: start x offset x phases.
 *
 * See PreambleSearch in ofdm.hpp. The statistic at a start d and an offset m
 * (subcarriers) is
 *
 *   T(d, m) = N x max over q < 4K of |sum_k c_k e^(-j 2 pi q k / 4K)|^2
 *             / (E' x sum_k e_k)
 *   c_k = sum_i y_k[i] conj(r'[i])         y_k = body k, offset m removed
 *   r'  = the covered long body with its pilot bins zeroed (time domain)
 *   e_k = mean over the data bins of |FFT(y_k)|^2
 *
 * which reads 1 on noise and on band-limited payload and K x n_data on a
 * noiseless block.
 */
#include "ofdm.hpp"
#include "carrier_link.hpp"
#include "simd_helpers.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <map>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace gw {

namespace {
using cplx = std::complex<double>;
/** Bodies after the long block that continues() needs at least. */
constexpr size_t kPersistMinBodies = 2;
/** False-rejection probability of continues() on a true preamble, a look. A
 *  refusal is final (the window moves past the block), so at 1e-3 about 1 first
 *  preamble in 500 was lost (SSB seed 2406 at every level below 0 dB). Raised
 *  threshold, same decision: a block followed by more long symbols at half
 *  amplitude is still refused in every window at -4.37 dB (289 of 289 on
 *  FFT 64, 294 of 294 on SSB) and first escapes at 1e-8 (3 of 289 on FFT 64). */
constexpr double kPersistPfa = 1e-5;
// A candidate of the coarse pass is refined only when its coarse statistic is
// at least this fraction of the best exact one so far (the coarse pass loses
// at most sinc^2(0.5) = 0.405 of the statistic at a half-subcarrier error).
constexpr double kRefineKeep = 0.3;
// A plan whose active band is under this share of the FFT is narrow: its
// preamble also correlates, at a wrong start and offset, with a copy shifted
// past the search range, and some of those hits pass the short-block check at
// an offset inside the accept range. The search of such a plan reaches this
// many subcarriers past the range it was given (never past the FFT's half), so
// the copy is found at its own offset and refused. Measured on the SSB plan
// (77 of 256 bins, offsets 24 to 40 subcarriers, one window, 10 dB: 3 to 5 of
// 100 windows aliased into the range with no extra reach, 0 with 12; search
// time on a noise window 1.87 ms against 1.82 ms). 0 gives the plain range.
constexpr double kNarrowBandShare = 0.5;
constexpr double kNarrowBandExtraReach = 12.0;
constexpr double kTwoPi = 6.28318530717958647692;
// Step of the fine offset scan, subcarriers (the parabola through the peak
// places it to a small fraction of this).
constexpr double kFineScanStep = 0.02;

/** The search range (subcarriers either side) a search of `r` subcarriers
 *  covers on a plan with `nactive` of `N` bins carrying signal: `r`, widened
 *  by kNarrowBandExtraReach when the plan is narrow. */
double searchRangeOf(size_t nactive, size_t N, double r) {
    if (static_cast<double>(nactive) < kNarrowBandShare * static_cast<double>(N))
        r = std::min(r + kNarrowBandExtraReach, std::max(r, 0.5 * static_cast<double>(N) - 1.0));
    return r;
}

size_t nextPow2(size_t v) {
    size_t m = 1;
    while (m < v) m <<= 1;
    return m;
}

/** out[i] = in[i] exp(-j 2 pi m (i0 + i) / N), by a renormalized recurrence. */
void derotate(const ComplexSample* in, size_t cnt, double m, size_t N, double i0, cplx* out) {
    const cplx w = std::polar(1.0, -kTwoPi * m / static_cast<double>(N));
    cplx z = std::polar(1.0, -kTwoPi * std::fmod(m * i0 / static_cast<double>(N), 1.0));
    for (size_t i = 0; i < cnt; ++i) {
        out[i] = cplx(in[i]) * z;
        z *= w;
        if ((i & 255u) == 255u) z /= std::abs(z);
    }
}
/**
 * Single-precision FFT on split real and imaginary arrays: radix-2 Stockham
 * passes (no bit reversal, contiguous inner loops that the compiler
 * vectorizes) with the twiddle of a pass constant over its inner loop. The
 * inverse is unnormalized. Input and output arrays must differ.
 */
class SplitFft {
public:
    explicit SplitFft(size_t n) : M_(n) {
        if (n < 2 || (n & (n - 1)) != 0) throw std::invalid_argument("SplitFft: size must be a power of two");
        while ((size_t(1) << lg_) < n) ++lg_;
        twr_.resize(n / 2);
        twi_.resize(n / 2);
        for (size_t k = 0; k < n / 2; ++k) {
            const double a = -kTwoPi * static_cast<double>(k) / static_cast<double>(n);
            twr_[k] = static_cast<float>(std::cos(a));
            twi_[k] = static_cast<float>(std::sin(a));
        }
        sr_.resize(n);
        si_.resize(n);
    }
    size_t size() const { return M_; }
    void forward(const float* xr, const float* xi, float* yr, float* yi) const { run(xr, xi, yr, yi); }
    /** Inverse without the 1/M: the forward transform of the swapped
     *  (imaginary, real) arrays, written to the swapped output arrays. */
    void inverse(const float* xr, const float* xi, float* yr, float* yi) const { run(xi, xr, yi, yr); }

private:
    void run(const float* xr, const float* xi, float* outr, float* outi) const {
        const float* cr = xr;
        const float* ci = xi;
        size_t n = M_, s = 1;
        for (size_t pass = 0; pass < lg_; ++pass) {
            float* dr;
            float* di;
            if (((lg_ - 1 - pass) & 1u) == 0) { dr = outr; di = outi; }
            else { dr = sr_.data(); di = si_.data(); }
            stage(cr, ci, dr, di, n, s);
            cr = dr;
            ci = di;
            n >>= 1;
            s <<= 1;
        }
    }
    void stage(const float* __restrict cr, const float* __restrict ci, float* __restrict dr, float* __restrict di,
               size_t n, size_t s) const {
        if (simd::stockhamPass(cr, ci, dr, di, twr_.data(), twi_.data(), M_, n, s)) return;
        const size_t m = n / 2, stride = M_ / n;
        if (s == 1) {
            for (size_t p = 0; p < m; ++p) {
                const float wr = twr_[p * stride], wi = twi_[p * stride];
                const float ar = cr[p], ai = ci[p], br = cr[p + m], bi = ci[p + m];
                const float tr = ar - br, ti = ai - bi;
                dr[2 * p] = ar + br;
                di[2 * p] = ai + bi;
                dr[2 * p + 1] = tr * wr - ti * wi;
                di[2 * p + 1] = tr * wi + ti * wr;
            }
            return;
        }
        for (size_t p = 0; p < m; ++p) {
            const float wr = twr_[p * stride], wi = twi_[p * stride];
            const float* __restrict ar = cr + s * p;
            const float* __restrict ai = ci + s * p;
            const float* __restrict br = cr + s * (p + m);
            const float* __restrict bi = ci + s * (p + m);
            float* __restrict e0r = dr + s * 2 * p;
            float* __restrict e0i = di + s * 2 * p;
            float* __restrict e1r = dr + s * (2 * p + 1);
            float* __restrict e1i = di + s * (2 * p + 1);
            for (size_t q = 0; q < s; ++q) {
                const float tr = ar[q] - br[q], ti = ai[q] - bi[q];
                e0r[q] = ar[q] + br[q];
                e0i[q] = ai[q] + bi[q];
                e1r[q] = tr * wr - ti * wi;
                e1i[q] = tr * wi + ti * wr;
            }
        }
    }

    size_t M_ = 0, lg_ = 0;
    std::vector<float> twr_, twi_;
    mutable std::vector<float> sr_, si_;
};
} // namespace

namespace {
/** The widest search range, subcarriers either side, that means anything: an
 *  offset of half the sample rate is the same signal as its negative, so no
 *  FFT tells offsets apart beyond half its size. */
constexpr double kMaxSearchRangeSubcarriers = 0.5 * static_cast<double>(constants::MAX_FFT_SIZE);

/** True for a range the search can hold: a finite number no wider than
 *  kMaxSearchRangeSubcarriers (a negative range counts as none, as before). */
bool searchRangeInBounds(double r) {
    return std::isfinite(r) && r <= kMaxSearchRangeSubcarriers;
}
} // namespace

size_t preambleSearchHypotheses(double r) {
    // Decide in floating point before any conversion to an integer: a NaN, an
    // infinity, or a range past the widest the search can tell apart would make
    // the cast to long undefined. Such a range gets the count of the widest
    // range, so a caller that sizes a threshold from it sees the largest H and
    // a validator can refuse the range by its own test; the PreambleSearch
    // constructor throws for these ranges instead of building a grid.
    if (!searchRangeInBounds(r)) r = kMaxSearchRangeSubcarriers;
    const long half = static_cast<long>(std::floor(std::max(0.0, r) / kSearchStep + 1e-9));
    return static_cast<size_t>(2 * half + 1);
}

size_t preambleSearchHypothesesFor(const OFDMParams& p, double r) {
    const SubcarrierAllocation a = computeAllocation(p);   // throws on an invalid plan
    return preambleSearchHypothesesFor(a.data_indices.size() + a.pilot_indices.size(), p.fft_size, r);
}

size_t preambleSearchHypothesesFor(size_t active_carriers, size_t fft_size, double r) {
    return preambleSearchHypotheses(searchRangeOf(active_carriers, fft_size, r));
}

double preambleSearchThresholdA(size_t long_syms, size_t hypotheses, double pfa) {
    return std::log(4.0 * static_cast<double>(long_syms) * static_cast<double>(hypotheses) / pfa);
}

struct PreambleSearch::Impl {
    /** The reference's spectrum on a block of m samples (zero padded). */
    struct RefSpec {
        explicit RefSpec(size_t m) : fft(m), re(m), im(m) {}
        SplitFft fft;
        std::vector<float> re, im;
    };
    struct Cand { double t; long j; size_t mi; };

    Impl(const OFDMParams& params, size_t long_syms, double r_search)
        : p(params), N(params.fft_size), cp(params.cpLength()), L(params.symbolLength()),
          K(long_syms), G(4 * long_syms), T(std::max<size_t>(params.cpLength() / 2, 1)),
          short_total(kCarrierShortReps * (params.fft_size / 4)), fftN(params.fft_size) {
        if (K < 1 || K > 64) throw std::invalid_argument("PreambleSearch: long symbols out of range");
        const SubcarrierAllocation a = computeAllocation(p);
        data.assign(a.data_indices.begin(), a.data_indices.end());
        active.assign(N, 0);
        for (size_t b : a.data_indices) active[b] = 1;
        for (size_t b : a.pilot_indices) active[b] = 1;
        nactive = 0;
        for (char c : active) nactive += static_cast<size_t>(c);
        if (data.empty()) throw std::invalid_argument("PreambleSearch: no data carrier");
        // Reference: the covered long body with the pilot bins zeroed (payload
        // carries the same pilot comb in every symbol, which would add
        // coherently over the K bodies).
        ComplexBuf X = generatePreambleFreqDomain(p);
        for (size_t b : a.pilot_indices) X[b] = ComplexSample(0.f, 0.f);
        ComplexBuf r;
        fftN.inverse(X, r);
        refF = r;
        ref.resize(N);
        eref = 0.0;
        for (size_t i = 0; i < N; ++i) { ref[i] = cplx(r[i]); eref += std::norm(ref[i]); }
        // Short block: the transmitted samples.
        const ComplexBuf sb = generatePreambleTimeDomain(p, kCarrierShortReps, 0);
        sref.assign(sb.begin(), sb.end());
        esref = 0.0;
        for (const cplx& v : sref) esref += std::norm(v);
        // The short block repeats a block of N / 4 samples. When it does so
        // exactly (it is built that way), confirm() correlates one period of
        // the folded repetitions instead of the whole block.
        {
            const size_t per = N / 4;
            if (per >= 1 && sref.size() % per == 0 && sref.size() / per >= 2) {
                double dev = 0.0;
                for (size_t i = per; i < sref.size(); ++i) dev += std::norm(sref[i] - sref[i - per]);
                if (dev <= 1e-9 * esref) short_period = per;
            }
        }
        refRe.resize(N);
        refIm.resize(N);
        for (size_t i = 0; i < N; ++i) { refRe[i] = refF[i].real(); refIm[i] = refF[i].imag(); }
        tw2.resize(2 * N);
        for (size_t n = 0; n < 2 * N; ++n) {
            const double ang = -kTwoPi * static_cast<double>(n) / static_cast<double>(2 * N);
            tw2[n] = ComplexSample(static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang)));
        }
        if (!searchRangeInBounds(r_search))
            throw std::invalid_argument("PreambleSearch: search range must be a number of subcarriers no wider than " +
                                        std::to_string(static_cast<long>(kMaxSearchRangeSubcarriers)));
        r_search = searchRangeOf(nactive, N, r_search);
        const long half = static_cast<long>(preambleSearchHypotheses(r_search) / 2);
        for (long k = -half; k <= half; ++k) grid.push_back(static_cast<double>(k) * kSearchStep);
        gw.resize(G);
        for (size_t q = 0; q < G; ++q)
            gw[q] = std::polar(1.0, -kTwoPi * static_cast<double>(q) / static_cast<double>(G));
        rampCos.resize((G / 2 + 1) * K);
        rampSin.resize((G / 2 + 1) * K);
        for (size_t q = 0; q <= G / 2; ++q)
            for (size_t k = 0; k < K; ++k) {
                rampCos[q * K + k] = static_cast<float>(gw[(q * k) % G].real());
                rampSin[q * K + k] = static_cast<float>(-gw[(q * k) % G].imag());
            }
        zero_index = static_cast<size_t>(half);
    }

    OFDMParams p;
    size_t N, cp, L, K, G, T, short_total;
    std::vector<size_t> data;
    std::vector<char> active;
    size_t nactive = 0;
    std::vector<cplx> ref, sref, gw;
    std::vector<float> refRe, refIm;   // the reference in split form
    ComplexBuf tw2;                    // exp(-j 2 pi n / 2N), n < 2N
    size_t short_period = 0;           // period of the short block's repetitions, 0: not periodic
    ComplexBuf refF;
    double eref = 0.0, esref = 0.0;
    std::vector<double> grid;
    std::vector<float> rampCos, rampSin;   // cos and sin of 2 pi q k / G at [q K + k], q = 0..G/2
    size_t zero_index = 0;

    mutable FFTEngine fftN;
    mutable ComplexBuf yin, yout;
    mutable std::vector<cplx> zbuf, zk;
    mutable std::vector<double> fold_re, fold_im, sref_re, sref_im;   // work arrays of confirm()
    mutable std::vector<float> scr_a, scr_b;   // work arrays of bodySpectra
    mutable std::map<size_t, std::unique_ptr<RefSpec>> refs;
    mutable std::unique_ptr<SplitFft> fft2_;
    // Work arrays of scan(), kept between calls.
    mutable std::vector<float> blkR, blkI, tmpR, tmpI, prodR, prodI, corR, corI, bound, inR, inI;

    size_t bodiesSpan() const { return (K - 1) * L + N; }

    RefSpec& refFor(size_t M) const {
        auto it = refs.find(M);
        if (it != refs.end()) return *it->second;
        auto b = std::make_unique<RefSpec>(M);
        std::vector<float> zr(M, 0.f), zi(M, 0.f);
        for (size_t i = 0; i < N; ++i) { zr[i] = refF[i].real(); zi[i] = refF[i].imag(); }
        b->fft.forward(zr.data(), zi.data(), b->re.data(), b->im.data());
        return *refs.emplace(M, std::move(b)).first->second;
    }

    /** Block size of the overlap-save correlation of `ncorr` outputs: the
     *  power of two from 2N up to the whole window that costs the least. */
    size_t blockSize(size_t ncorr) const {
        const size_t whole = nextPow2(ncorr + N - 1);
        size_t best = 2 * N;
        double best_cost = -1.0;
        for (size_t Mb = 2 * N; Mb <= std::max(whole, 2 * N); Mb <<= 1) {
            const size_t valid = Mb - N + 1;
            const double nb = std::ceil(static_cast<double>(ncorr) / static_cast<double>(valid));
            const double lg = std::log2(static_cast<double>(Mb));
            const double cost = nb * static_cast<double>(Mb) * (lg + 2.0) * (Mb > 32768 ? 1.5 : 1.0);
            if (best_cost < 0.0 || cost < best_cost) { best_cost = cost; best = Mb; }
        }
        return best;
    }

    /** The K bodies at one start, for the exact statistic on a grid of half a
     *  bin: the spectrum of each body (its band energy) and its product with
     *  the conjugated reference, whose spectrum is the correlation. The
     *  derotation of a body by a multiple of half a bin is an index shift of
     *  both spectra, so the statistic at every half-bin offset costs a sum,
     *  not a transform. The product's spectrum is taken as a transform only
     *  when many bins are asked for (needZSpectrum); a few bins are summed
     *  directly. */
    struct BodySpectra {
        std::vector<float> xr, xi;   // K spectra of 2N bins
        std::vector<float> wr, wi;   // K products of N samples
        std::vector<float> zr, zi;   // K spectra of 2N bins, when zfft
        bool zfft = false;
        std::vector<size_t> hs;      // bins summed directly so far
        std::vector<cplx> zs;        // their K values each
    };

    bool bodySpectra(const ComplexSample* x, size_t n, long j, BodySpectra& s) const {
        if (j < 0 || static_cast<size_t>(j) + bodiesSpan() > n) return false;
        const size_t N2 = 2 * N;
        SplitFft& F = fft2();
        s.xr.resize(K * N2);
        s.xi.resize(K * N2);
        s.wr.resize(K * N);
        s.wi.resize(K * N);
        s.zfft = false;
        s.hs.clear();
        s.zs.clear();
        scr_a.resize(N2);
        scr_b.resize(N2);
        for (size_t k = 0; k < K; ++k) {
            const ComplexSample* xb = x + j + k * L;
            for (size_t i = 0; i < N; ++i) {
                scr_a[i] = xb[i].real();
                scr_b[i] = xb[i].imag();
            }
            std::fill(scr_a.begin() + static_cast<long>(N), scr_a.end(), 0.f);
            std::fill(scr_b.begin() + static_cast<long>(N), scr_b.end(), 0.f);
            simd::conjMul(scr_a.data(), scr_b.data(), refRe.data(), refIm.data(), s.wr.data() + k * N, s.wi.data() + k * N, N);
            F.forward(scr_a.data(), scr_b.data(), s.xr.data() + k * N2, s.xi.data() + k * N2);
        }
        return true;
    }

    /** Takes the transform of the K products (for many bins at one start). */
    void needZSpectrum(BodySpectra& s) const {
        if (s.zfft) return;
        const size_t N2 = 2 * N;
        SplitFft& F = fft2();
        s.zr.resize(K * N2);
        s.zi.resize(K * N2);
        scr_a.resize(N2);
        scr_b.resize(N2);
        for (size_t k = 0; k < K; ++k) {
            std::copy(s.wr.begin() + static_cast<long>(k * N), s.wr.begin() + static_cast<long>((k + 1) * N), scr_a.begin());
            std::copy(s.wi.begin() + static_cast<long>(k * N), s.wi.begin() + static_cast<long>((k + 1) * N), scr_b.begin());
            std::fill(scr_a.begin() + static_cast<long>(N), scr_a.end(), 0.f);
            std::fill(scr_b.begin() + static_cast<long>(N), scr_b.end(), 0.f);
            F.forward(scr_a.data(), scr_b.data(), s.zr.data() + k * N2, s.zi.data() + k * N2);
        }
        s.zfft = true;
    }

    /** The K values (bin h0 of the transform of each product), from the
     *  transform when it was taken, else summed directly. */
    const cplx* zValues(BodySpectra& s, size_t h0) const {
        const size_t N2 = 2 * N;
        if (s.zfft) {
            zk.resize(K);
            for (size_t k = 0; k < K; ++k) zk[k] = cplx(s.zr[k * N2 + h0], s.zi[k * N2 + h0]);
            return zk.data();
        }
        for (size_t c = 0; c < s.hs.size(); ++c)
            if (s.hs[c] == h0) return s.zs.data() + c * K;
        s.hs.push_back(h0);
        const size_t base = s.zs.size();
        s.zs.resize(base + K);
        const size_t mask = N2 - 1;
        for (size_t k = 0; k < K; ++k) {
            const float* wr = s.wr.data() + k * N;
            const float* wi = s.wi.data() + k * N;
            double ar = 0.0, ai = 0.0, br = 0.0, bi = 0.0;
            size_t idx = 0;
            for (size_t i = 0; i + 1 < N; i += 2) {
                const ComplexSample t0 = tw2[idx];
                idx = (idx + h0) & mask;
                const ComplexSample t1 = tw2[idx];
                idx = (idx + h0) & mask;
                ar += static_cast<double>(wr[i]) * t0.real() - static_cast<double>(wi[i]) * t0.imag();
                ai += static_cast<double>(wr[i]) * t0.imag() + static_cast<double>(wi[i]) * t0.real();
                br += static_cast<double>(wr[i + 1]) * t1.real() - static_cast<double>(wi[i + 1]) * t1.imag();
                bi += static_cast<double>(wr[i + 1]) * t1.imag() + static_cast<double>(wi[i + 1]) * t1.real();
            }
            s.zs[base + k] = cplx(ar + br, ai + bi);
        }
        return s.zs.data() + base;
    }

    /** The exact statistic at offset m (a multiple of half a bin) from the
     *  spectra of a start. */
    double statAt(BodySpectra& s, double m) const {
        const size_t N2 = 2 * N;
        const long h = std::lround(2.0 * m);
        const size_t mask = N2 - 1;
        const size_t h0 = static_cast<size_t>(h) & mask;
        std::vector<cplx> ck(K);
        double es = 0.0;
        for (size_t k = 0; k < K; ++k) {
            const float* xr = s.xr.data() + k * N2;
            const float* xi = s.xi.data() + k * N2;
            double en = 0.0;
            for (size_t b : data) {
                const size_t idx = (2 * b + h0) & mask;
                en += static_cast<double>(xr[idx]) * xr[idx] + static_cast<double>(xi[idx]) * xi[idx];
            }
            es += en / static_cast<double>(data.size());
        }
        if (!(es > 0.0)) return 0.0;
        const cplx* z = zValues(s, h0);
        for (size_t k = 0; k < K; ++k)
            ck[k] = z[k] * std::polar(1.0, -kTwoPi * std::fmod(m * static_cast<double>(k * L) / static_cast<double>(N), 1.0));
        double best = 0.0;
        for (size_t q = 0; q < G; ++q) {
            cplx sum(0.0, 0.0);
            for (size_t k = 0; k < K; ++k) sum += ck[k] * gw[(q * k) % G];
            best = std::max(best, std::norm(sum));
        }
        return static_cast<double>(N) * best / (eref * es);
    }

    SplitFft& fft2() const {
        if (!fft2_) fft2_ = std::make_unique<SplitFft>(2 * N);
        return *fft2_;
    }

    double exactStat(const ComplexSample* x, size_t n, long j, double m) const {
        BodySpectra s;
        return bodySpectra(x, n, j, s) ? statAt(s, m) : 0.0;
    }

    /** FFT cross-correlation scan over the starts jlo..jhi (inclusive) for
     *  the hypotheses `mis`: keeps the kSearchTop best (start, hypothesis)
     *  pairs by the statistic with the window's total energy. */
    void scan(const ComplexSample* x, long jlo, long jhi, const std::vector<size_t>& mis,
              std::vector<Cand>& top) const {
        const size_t span = bodiesSpan();
        const size_t npos = static_cast<size_t>(jhi - jlo + 1);
        const size_t ncorr = npos + (K - 1) * L;
        const size_t len = static_cast<size_t>(jhi - jlo) + span;   // = ncorr + N - 1
        // Overlap-save: the outputs c[j], j < ncorr, each need N samples and
        // none wraps, so a block of Mb samples yields Mb - N + 1 outputs.
        const size_t Mb = blockSize(ncorr);
        const size_t valid = Mb - N + 1;
        const size_t nblk = (ncorr + valid - 1) / valid;
        RefSpec& R = refFor(Mb);
        const ComplexSample* xs = x + jlo;
        blkR.resize(nblk * Mb);
        blkI.resize(nblk * Mb);
        inR.resize(Mb);
        inI.resize(Mb);
        for (size_t b = 0; b < nblk; ++b) {
            const size_t o0 = b * valid;
            const size_t cnt = std::min(Mb, len - o0);
            for (size_t i = 0; i < cnt; ++i) { inR[i] = xs[o0 + i].real(); inI[i] = xs[o0 + i].imag(); }
            std::fill(inR.begin() + static_cast<long>(cnt), inR.end(), 0.f);
            std::fill(inI.begin() + static_cast<long>(cnt), inI.end(), 0.f);
            R.fft.forward(inR.data(), inI.data(), blkR.data() + b * Mb, blkI.data() + b * Mb);
        }
        // Window energy of every start's K bodies, and the factor that turns
        // sum |c|^2 (unnormalized transforms: times 1/Mb^2) into the bound.
        std::vector<double> ew(ncorr);
        {
            double acc = 0.0;
            for (size_t i = 0; i < N; ++i) acc += std::norm(cplx(xs[i]));
            ew[0] = acc;
            for (size_t j = 1; j < ncorr; ++j) {
                acc += std::norm(cplx(xs[j - 1 + N])) - std::norm(cplx(xs[j - 1]));
                ew[j] = std::max(acc, 0.0);
            }
        }
        const double scale = static_cast<double>(N) / eref;
        const double inv2 = 1.0 / (static_cast<double>(Mb) * static_cast<double>(Mb));
        std::vector<double> es(npos);
        std::vector<float> boundScale(npos);
        for (size_t j = 0; j < npos; ++j) {
            double e = 0.0;
            for (size_t k = 0; k < K; ++k) e += ew[j + k * L];
            es[j] = e;
            boundScale[j] = e > 0.0 ? static_cast<float>(scale * static_cast<double>(K) * inv2 / e) : 0.f;
        }
        auto floorT = [&]() { return top.size() < kSearchTop ? 0.0 : top.back().t; };
        tmpR.resize(Mb);
        tmpI.resize(Mb);
        prodR.resize(Mb);
        prodI.resize(Mb);
        corR.resize(ncorr);
        corI.resize(ncorr);
        bound.resize(npos);
        const long Ml = static_cast<long>(Mb);
        for (size_t mi : mis) {
            const long s0 = static_cast<long>(std::lround(grid[mi] * static_cast<double>(Mb) / static_cast<double>(N)));
            const size_t sm = static_cast<size_t>(((s0 % Ml) + Ml) % Ml);
            for (size_t b = 0; b < nblk; ++b) {
                // P[k] = A[k] conj(R[(k - sm) mod Mb]), as two runs.
                const float* ar = blkR.data() + b * Mb;
                const float* ai = blkI.data() + b * Mb;
                float* pr = prodR.data();
                float* pi = prodI.data();
                auto run = [&](size_t k0, size_t k1, size_t r0) {
                    const float* rr = R.re.data() + r0;
                    const float* ri = R.im.data() + r0;
                    const float* a_r = ar + k0;
                    const float* a_i = ai + k0;
                    float* p_r = pr + k0;
                    float* p_i = pi + k0;
                    simd::conjMul(a_r, a_i, rr, ri, p_r, p_i, k1 - k0);
                };
                run(sm, Mb, 0);
                if (sm > 0) run(0, sm, Mb - sm);
                R.fft.inverse(prodR.data(), prodI.data(), tmpR.data(), tmpI.data());
                const size_t o0 = b * valid;
                const size_t nv = std::min(valid, ncorr - o0);
                std::copy(tmpR.begin(), tmpR.begin() + static_cast<long>(nv), corR.begin() + static_cast<long>(o0));
                std::copy(tmpI.begin(), tmpI.begin() + static_cast<long>(nv), corI.begin() + static_cast<long>(o0));
            }
            // Cauchy-Schwarz: the coherent sum over the K bodies is at most K
            // times the incoherent one. The bound is screened in float with a
            // margin and recomputed exactly for the starts that pass.
            std::fill(bound.begin(), bound.end(), 0.f);
            for (size_t k = 0; k < K; ++k) {
                const float* cr = corR.data() + k * L;
                const float* ci = corI.data() + k * L;
                simd::addPower(cr, ci, bound.data(), npos);
            }
            float bmax0 = 0.f, bmax1 = 0.f, bmax2 = 0.f, bmax3 = 0.f;
            size_t jj = 0;
            for (; jj + 3 < npos; jj += 4) {
                bound[jj] *= boundScale[jj];
                bound[jj + 1] *= boundScale[jj + 1];
                bound[jj + 2] *= boundScale[jj + 2];
                bound[jj + 3] *= boundScale[jj + 3];
                bmax0 = std::max(bmax0, bound[jj]);
                bmax1 = std::max(bmax1, bound[jj + 1]);
                bmax2 = std::max(bmax2, bound[jj + 2]);
                bmax3 = std::max(bmax3, bound[jj + 3]);
            }
            for (; jj < npos; ++jj) {
                bound[jj] *= boundScale[jj];
                bmax0 = std::max(bmax0, bound[jj]);
            }
            // No start can enter the list when even the largest bound is at
            // or below the list's floor (which only moves on an insertion).
            if (static_cast<double>(std::max(std::max(bmax0, bmax1), std::max(bmax2, bmax3))) <= floorT() * 0.9999) continue;
            // The bound rejects little of plain noise when K is large: there it
            // is near K, and the list's floor is a dozen or so. The starts that pass
            // it are screened by the ramps themselves, eight at a time in
            // float, and only what passes that too is worked out exactly.
            const float ramp_scale = static_cast<float>(1.0 / static_cast<double>(K));
            float peak[8];
            size_t peak_at = npos;   // the start peak[0] belongs to
            for (size_t j = 0; j < npos; ++j) {
                if (static_cast<double>(bound[j]) <= floorT() * 0.9999) continue;
                if (!(es[j] > 0.0)) continue;
                if (peak_at > j || j - peak_at >= 8) {
                    peak_at = j;
                    simd::rampPeak(corR.data() + j, corI.data() + j, L, K, G, rampCos.data(), rampSin.data(),
                                   peak, std::min<size_t>(8, npos - j));
                }
                if (static_cast<double>(peak[j - peak_at] * boundScale[j] * ramp_scale) <= floorT() * 0.999) continue;
                double best = 0.0;
                for (size_t q = 0; q < G; ++q) {
                    cplx sum(0.0, 0.0);
                    for (size_t k = 0; k < K; ++k)
                        sum += cplx(static_cast<double>(corR[j + k * L]), static_cast<double>(corI[j + k * L])) * gw[(q * k) % G];
                    best = std::max(best, std::norm(sum));
                }
                const double t = scale * best * inv2 / es[j];
                if (t > floorT()) {
                    Cand cn{t, jlo + static_cast<long>(j), mi};
                    auto it = std::upper_bound(top.begin(), top.end(), cn,
                                               [](const Cand& a, const Cand& b) { return a.t > b.t; });
                    top.insert(it, cn);
                    if (top.size() > kSearchTop) top.pop_back();
                }
            }
        }
    }

    /** The correlation c of one body with the reference (offset m removed) and
     *  the mean data-bin energy e of its spectrum. */
    void bodyCorr(const ComplexSample* x, long j, double m, cplx& c, double& e) const {
        std::vector<cplx> z(N);
        derotate(x + j, N, m, N, 0.0, z.data());
        c = cplx(0.0, 0.0);
        yin.resize(N);
        for (size_t i = 0; i < N; ++i) {
            c += z[i] * std::conj(ref[i]);
            yin[i] = ComplexSample(static_cast<float>(z[i].real()), static_cast<float>(z[i].imag()));
        }
        fftN.forward(yin, yout);
        e = 0.0;
        for (size_t b : data) e += std::norm(cplx(yout[b]));
        e /= static_cast<double>(data.size());
    }

    /** The statistic of `count` bodies from body `first` on (bodies start at d
     *  + k L), added coherently over the best of the G phase ramps. */
    double rampStat(const ComplexSample* x, long d, double m, size_t first, size_t count) const {
        std::vector<cplx> c(count);
        double es = 0.0;
        for (size_t k = 0; k < count; ++k) {
            double e;
            bodyCorr(x, d + static_cast<long>((first + k) * L), m, c[k], e);
            es += e;
        }
        double best = 0.0;
        for (size_t q = 0; q < G; ++q) {
            cplx sum(0.0, 0.0);
            for (size_t k = 0; k < count; ++k) sum += c[k] * gw[(q * k) % G];
            best = std::max(best, std::norm(sum));
        }
        return es > 0.0 ? static_cast<double>(N) * best / (eref * es) : 0.0;
    }

    /** True when the bodies after the K long ones keep correlating with the
     *  reference at offset f. A payload carries the same pilot comb in every
     *  symbol; at an offset where the comb lands on the reference's data bins
     *  it adds coherently over any number of symbols, and the search can mistake
     *  it for a long block. The preamble's successor is data and a pilot comb
     *  at the pilot bins, which the reference leaves out, so there the bodies
     *  add as noise (a statistic that reads 1, the largest of the G ramps
     *  exceeding x with probability G exp(-x)). Needs two or more bodies
     *  after the K; with fewer the check cannot say. */
    bool continues(const ComplexSample* x, size_t n, long d, double f) const {
        const long last = static_cast<long>(n) - static_cast<long>(N);
        const long avail = (last - d) / static_cast<long>(L) + 1 - static_cast<long>(K);
        const size_t count = static_cast<size_t>(std::min<long>(static_cast<long>(2 * K), avail));
        if (avail < static_cast<long>(kPersistMinBodies)) return false;
        const double thr = std::log(static_cast<double>(G) / kPersistPfa);
        return rampStat(x, d, f, K, count) >= thr;
    }

    double bodyStatImpl(const ComplexSample* x, size_t n, long d, double m) const {
        if (d < 0 || static_cast<size_t>(d) + N > n) return 0.0;
        std::vector<cplx> z(N);
        derotate(x + d, N, m, N, 0.0, z.data());
        cplx s(0.0, 0.0);
        yin.resize(N);
        for (size_t i = 0; i < N; ++i) {
            s += z[i] * std::conj(ref[i]);
            yin[i] = ComplexSample(static_cast<float>(z[i].real()), static_cast<float>(z[i].imag()));
        }
        fftN.forward(yin, yout);
        double en = 0.0;
        for (size_t b : data) en += std::norm(cplx(yout[b]));
        en /= static_cast<double>(data.size());
        return en > 0.0 ? static_cast<double>(N) * std::norm(s) / (eref * en) : 0.0;
    }

    /** Short-block confirmation at the place and offset f the long block
     *  implies. Returns false when the samples are not all in x. */
    bool confirm(const ComplexSample* x, size_t n, long d, double f, double& stat) const {
        return correlateShort(x, n, d, f, sref, esref, stat);
    }

    /** confirm() with any reference that repeats with the short block's period
     *  and ends where the short block does. */
    bool correlateShort(const ComplexSample* x, size_t n, long d, double f,
                        const std::vector<cplx>& ref_block, double ref_energy, double& stat) const {
        // A burst that starts at (or just before) the first sample of the
        // stream has part of its short block missing: the correlation then
        // uses the samples there are, which only lowers the statistic. At
        // least half of the short block must be present.
        const long sl = static_cast<long>(ref_block.size());
        const long Tl = static_cast<long>(T);
        const long s0 = d - static_cast<long>(cp) - sl;
        if (s0 < -sl / 2 || s0 + sl / 2 > static_cast<long>(n)) return false;
        const long lo = std::max(0L, s0 - Tl);
        const long hi = std::min(static_cast<long>(n), s0 + Tl + sl);
        const size_t cnt = static_cast<size_t>(hi - lo);
        const ComplexSample* seg = x + lo;
        double pw = 0.0;
        for (size_t i = 0; i < cnt; ++i) pw += std::norm(cplx(seg[i]));
        pw /= static_cast<double>(cnt);
        // In-band normalization: a payload that fills only n_active of N bins
        // has N / n_active times the white power density in band. The share of
        // the energy inside the active band (offset removed), scaled by
        // N / n_active, is 1 on white noise and N / n_active on a signal that
        // fills the band.
        double ein = 0.0, eall = 0.0;
        std::vector<cplx> z(cnt);
        derotate(seg, cnt, f, N, 0.0, z.data());
        yin.resize(N);
        for (size_t a = 0; a + N <= cnt; a += N) {
            for (size_t i = 0; i < N; ++i)
                yin[i] = ComplexSample(static_cast<float>(z[a + i].real()), static_cast<float>(z[a + i].imag()));
            fftN.forward(yin, yout);
            for (size_t b = 0; b < N; ++b) {
                const double e = std::norm(cplx(yout[b]));
                eall += e;
                if (active[b]) ein += e;
            }
        }
        if (eall > 0.0 && nactive > 0)
            pw *= std::max(1.0, (ein / eall) * static_cast<double>(N) / static_cast<double>(nactive));
        double bestS = 0.0;
        if (short_period != 0) {
            // The block is r repeats of one period, so the sum over a
            // placement is the sum over one period of the r periods added up:
            // u[v] = sum over the repeats of zp[v + p r], and S(t) = sum over
            // the period of u[t + T + i] conj sref[i]. zp is z over the
            // placements' whole range s0 - T .. s0 + T + sl with zero where x
            // has no sample (a placement that runs off the stream's start or
            // end then sums the samples there are).
            const size_t per = short_period;
            const size_t nu = 2 * T + per;
            const size_t reps = static_cast<size_t>(sl) / per;
            const long off = lo - (s0 - Tl);   // zp[off + q] = z[q]
            fold_re.assign(nu, 0.0);
            fold_im.assign(nu, 0.0);
            for (size_t r = 0; r < reps; ++r) {
                const long base = static_cast<long>(r * per) - off;   // z index of v = 0
                const long v0 = std::max(0L, -base);
                const long v1 = std::min(static_cast<long>(nu), static_cast<long>(cnt) - base);
                for (long v = v0; v < v1; ++v) {
                    const cplx& zz = z[static_cast<size_t>(base + v)];
                    fold_re[static_cast<size_t>(v)] += zz.real();
                    fold_im[static_cast<size_t>(v)] += zz.imag();
                }
            }
            sref_re.resize(per);
            sref_im.resize(per);
            for (size_t i = 0; i < per; ++i) { sref_re[i] = ref_block[i].real(); sref_im[i] = ref_block[i].imag(); }
            for (size_t t = 0; t <= 2 * T; ++t) {
                const double* pr = fold_re.data() + t;
                const double* pi = fold_im.data() + t;
                double r0 = 0.0, r1 = 0.0, i0 = 0.0, i1 = 0.0;
                size_t i = 0;
                for (; i + 1 < per; i += 2) {
                    r0 += pr[i] * sref_re[i] + pi[i] * sref_im[i];
                    i0 += pi[i] * sref_re[i] - pr[i] * sref_im[i];
                    r1 += pr[i + 1] * sref_re[i + 1] + pi[i + 1] * sref_im[i + 1];
                    i1 += pi[i + 1] * sref_re[i + 1] - pr[i + 1] * sref_im[i + 1];
                }
                for (; i < per; ++i) {
                    r0 += pr[i] * sref_re[i] + pi[i] * sref_im[i];
                    i0 += pi[i] * sref_re[i] - pr[i] * sref_im[i];
                }
                double a = r0 + r1, b = i0 + i1;
                // The part of a period after the last whole one.
                for (size_t q = reps * per; q < static_cast<size_t>(sl); ++q) {
                    const long k = static_cast<long>(q + t) - off;
                    if (k < 0 || k >= static_cast<long>(cnt)) continue;
                    const cplx v = z[static_cast<size_t>(k)] * std::conj(ref_block[q]);
                    a += v.real();
                    b += v.imag();
                }
                bestS = std::max(bestS, (a * a + b * b) / (ref_energy * pw));
            }
            stat = bestS;
            return true;
        }
        for (long t = -Tl; t <= Tl; ++t) {
            cplx s(0.0, 0.0);
            const long st0 = s0 + t;
            const long i0 = std::max(0L, lo - st0);
            const long i1 = std::min(sl, hi - st0);
            for (long i = i0; i < i1; ++i) s += z[static_cast<size_t>(st0 + i - lo)] * std::conj(ref_block[static_cast<size_t>(i)]);
            bestS = std::max(bestS, std::norm(s) / (ref_energy * pw));
        }
        stat = bestS;
        return true;
    }

    /** The padded short part of `len` samples (see shortPartStat). */
    mutable std::vector<cplx> pref;
    mutable double epref = 0.0;
    double shortPart(const ComplexSample* x, size_t n, long d, double m, size_t len) const {
        if (len < sref.size()) return -1.0;
        if (pref.size() != len) {
            const size_t per = short_period ? short_period : N / 4;
            const size_t pad = len - sref.size();
            pref.resize(len);
            for (size_t i = 0; i < pad; ++i) pref[i] = sref[(per - (pad - i) % per) % per];
            std::copy(sref.begin(), sref.end(), pref.begin() + static_cast<long>(pad));
            epref = 0.0;
            for (const cplx& v : pref) epref += std::norm(v);
        }
        double stat = 0.0;
        return correlateShort(x, n, d, m, pref, epref, stat) ? stat : -1.0;
    }

    void bodyRunImpl(const ComplexSample* x, size_t n, long start, double m, size_t count, double* stats) const {
        // Each body's spectrum is taken once, at its nominal place; a clock
        // rate is a phase ramp across the bins.
        std::vector<cplx> prod(count * data.size()), z(N);
        std::vector<double> en(count, 0.0);
        yin.resize(N);
        for (size_t i = 0; i < N; ++i) yin[i] = ComplexSample(static_cast<float>(ref[i].real()), static_cast<float>(ref[i].imag()));
        fftN.forward(yin, yout);
        std::vector<cplx> R(data.size());
        for (size_t q = 0; q < data.size(); ++q) R[q] = cplx(yout[data[q]]);
        for (size_t j = 0; j < count; ++j) {
            const long d = start + static_cast<long>(j * L);
            if (d < 0 || static_cast<size_t>(d) + N > n) continue;
            derotate(x + d, N, m, N, 0.0, z.data());
            for (size_t i = 0; i < N; ++i)
                yin[i] = ComplexSample(static_cast<float>(z[i].real()), static_cast<float>(z[i].imag()));
            fftN.forward(yin, yout);
            for (size_t q = 0; q < data.size(); ++q) {
                const cplx y(yout[data[q]]);
                en[j] += std::norm(y);
                prod[j * data.size() + q] = y * std::conj(R[q]);
            }
            en[j] /= static_cast<double>(data.size());
        }
        // Steps that leave at most 0.1 sample at the last body.
        constexpr double kRate = 100e-6;
        const double span = static_cast<double>((count > 0 ? count - 1 : 0) * L);
        const size_t half = static_cast<size_t>(std::ceil(kRate * span / 0.2));
        std::vector<double> cur(count);
        double best = -1.0;
        for (size_t r = 0; r <= 2 * half; ++r) {
            const double rate = half ? kRate * (static_cast<double>(r) / static_cast<double>(half) - 1.0) : 0.0;
            double sum = 0.0;
            for (size_t j = 0; j < count; ++j) {
                const double delay = static_cast<double>(j * L) * rate;
                const cplx step = std::polar(1.0, kTwoPi * delay / static_cast<double>(N));
                cplx c(0.0, 0.0), w(1.0, 0.0);
                size_t at = 0;
                for (size_t q = 0; q < data.size(); ++q) {
                    const size_t b = data[q];   // ascending bins
                    const long k = b < N / 2 ? static_cast<long>(b) : static_cast<long>(b) - static_cast<long>(N);
                    if (q == 0 || b != at + 1 || b == N / 2) w = std::polar(1.0, kTwoPi * delay * static_cast<double>(k) / static_cast<double>(N));
                    else w *= step;
                    at = b;
                    c += prod[j * data.size() + q] * w;
                }
                c /= static_cast<double>(N);
                cur[j] = en[j] > 0.0 ? static_cast<double>(N) * std::norm(c) / (eref * en[j]) : 0.0;
                sum += cur[j];
            }
            if (sum > best) { best = sum; std::copy(cur.begin(), cur.end(), stats); }
        }
    }
};

PreambleSearch::PreambleSearch(const OFDMParams& p, size_t long_syms, double search_half_subcarriers)
    : impl_(std::make_unique<Impl>(p, long_syms, search_half_subcarriers)) {}
PreambleSearch::~PreambleSearch() = default;

size_t PreambleSearch::hypotheses() const { return impl_->grid.size(); }
size_t PreambleSearch::tolerance() const { return impl_->T; }
size_t PreambleSearch::longSyms() const { return impl_->K; }
size_t PreambleSearch::windowSamples() const { return 3 * (impl_->short_total + impl_->K * impl_->L); }
size_t PreambleSearch::windowOverlap() const { return impl_->short_total + impl_->K * impl_->L + 2 * impl_->T; }

double PreambleSearch::thresholdA(double pfa) const {
    return preambleSearchThresholdA(impl_->K, impl_->grid.size(), pfa);
}
double PreambleSearch::thresholdS(double pfa) const {
    return std::log(static_cast<double>(2 * impl_->T + 1) / pfa);
}
double PreambleSearch::thresholdCheck(double pfa, double positions) const {
    return std::log(static_cast<double>(impl_->G) * positions / pfa);
}

double PreambleSearch::bodyStat(const ComplexSample* x, size_t n, long d, double m) const {
    return impl_->bodyStatImpl(x, n, d, m);
}
void PreambleSearch::bodyRun(const ComplexSample* x, size_t n, long start, double m, size_t count, double* stats) const {
    impl_->bodyRunImpl(x, n, start, m, count, stats);
}
double PreambleSearch::shortPartStat(const ComplexSample* x, size_t n, long d, double m, size_t len) const {
    return impl_->shortPart(x, n, d, m, len);
}

PreambleHit PreambleSearch::search(const ComplexSample* x, size_t n, double pfa_a, double pfa_s) const {
    const Impl& I = *impl_;
    PreambleHit hit;
    hit.stat_s = -1.0;
    const size_t span = I.bodiesSpan();
    const long jmin = static_cast<long>(I.cp + I.short_total);
    if (n < span || static_cast<long>(n - span) < jmin) return hit;
    const long jmax = static_cast<long>(n - span);

    // Coarse pass on the whole-subcarrier offsets (a half-subcarrier error
    // costs at most 3.9 dB of the correlation), then the exact statistic at
    // the best starts and at the half-subcarrier neighbors of their offsets.
    std::vector<size_t> mis;
    for (size_t i = 0; i < I.grid.size(); ++i)
        if (((static_cast<long>(i) - static_cast<long>(I.zero_index)) & 1L) == 0) mis.push_back(i);
    std::vector<Impl::Cand> top;
    I.scan(x, jmin, jmax, mis, top);
    if (top.empty()) return hit;

    double bt = -1.0;
    long bj = 0;
    size_t bmi = 0;
    std::vector<std::pair<long, size_t>> done;
    Impl::BodySpectra cur;
    long cur_j = -1;
    bool cur_ok = false;
    auto tryAt = [&](long j, size_t mi) {
        for (const auto& d : done) if (d.first == j && d.second == mi) return;
        done.emplace_back(j, mi);
        if (j != cur_j) { cur_ok = I.bodySpectra(x, n, j, cur); cur_j = j; }
        const double t = cur_ok ? I.statAt(cur, I.grid[mi]) : 0.0;
        if (t > bt) { bt = t; bj = j; bmi = mi; }
    };
    for (const Impl::Cand& cn : top) {
        // The exact statistic at a neighbor offset is at most 1 / 0.3 times
        // the coarse one: candidates far below the best so far cannot win.
        if (bt > 0.0 && cn.t < kRefineKeep * bt) break;
        tryAt(cn.j, cn.mi);
        if (cn.mi > 0) tryAt(cn.j, cn.mi - 1);
        if (cn.mi + 1 < I.grid.size()) tryAt(cn.j, cn.mi + 1);
    }
    hit.stat_a = std::max(bt, 0.0);
    hit.found = bt >= thresholdA(pfa_a);
    if (!hit.found) return hit;
    const double m = I.grid[bmi];

    // Edge-body alignment: the K bodies' edge neighbors decide whether the
    // window is a body early or late.
    long d = bj;
    const long Ls = static_cast<long>(I.L);
    for (size_t it = 0; it <= I.K + 1; ++it) {
        const double before = d >= Ls ? I.bodyStatImpl(x, n, d - Ls, m) : 0.0;
        const double lastb  = I.bodyStatImpl(x, n, d + static_cast<long>(I.K - 1) * Ls, m);
        const double after  = I.bodyStatImpl(x, n, d + static_cast<long>(I.K) * Ls, m);
        const double firstb = I.bodyStatImpl(x, n, d, m);
        if (before > lastb + kPreambleEdgeMargin) d -= Ls;
        else if (after > firstb + kPreambleEdgeMargin) d += Ls;
        else break;
    }
    hit.body_start = d;
    if (d < 0 || static_cast<size_t>(d) + span > n) return hit;
    // Side-lobe check: a signal whose main lobe sits at another offset shows
    // only side lobes here; its main lobe is found at the same start.
    Impl::BodySpectra at_d;
    const bool at_d_ok = I.bodySpectra(x, n, d, at_d);
    if (at_d_ok) I.needZSpectrum(at_d);
    const double s0 = at_d_ok ? I.statAt(at_d, m) : 0.0;
    for (double mm = m - kSideLobeSubcarriers; mm <= m + kSideLobeSubcarriers + 1e-9; mm += kSearchStep) {
        if (std::fabs(mm - m) < 1.0 - 1e-9) continue;
        if (at_d_ok && I.statAt(at_d, mm) > s0) { hit.side_lobe = true; break; }
    }

    // Fine offset, from the active bins only (the bins outside them carry
    // noise alone), in two steps.
    // Scan: the K bodies are identical, so with the grid offset m removed each
    // body's spectrum at the active bins is the same for every body up to the
    // phase 2 pi f L / N a residual f adds per body. The coherent sum over the
    // bodies of the active bins, with that ramp taken out, is largest at the
    // true f; the sum's power is scanned over f in steps of kFineScanStep out to
    // 0.9 of the half-range the ramp shows without wrapping, and the peak is
    // placed by a parabola through it and its two neighbors.
    // Fit: with the scan's offset removed, the phase of each body against the
    // sum of the bodies, fitted by least squares over the K bodies, gives what
    // the step of the scan left.
    hit.offset_sc = m;
    if (I.K >= 2) {
        std::vector<cplx> z(I.N);
        std::vector<std::vector<cplx>> Y(I.K, std::vector<cplx>(I.nactive));
        auto bodySpectraAt = [&](double base) {
            for (size_t k = 0; k < I.K; ++k) {
                const size_t a0 = static_cast<size_t>(d) + k * I.L;
                derotate(x + a0, I.N, base, I.N, static_cast<double>(a0), z.data());
                I.yin.resize(I.N);
                for (size_t i = 0; i < I.N; ++i)
                    I.yin[i] = ComplexSample(static_cast<float>(z[i].real()), static_cast<float>(z[i].imag()));
                I.fftN.forward(I.yin, I.yout);
                size_t a = 0;
                for (size_t b = 0; b < I.N; ++b) {
                    if (!I.active[b]) continue;
                    Y[k][a] = cplx(I.yout[b]);
                    ++a;
                }
            }
        };
        bodySpectraAt(m);
        const double per_body = kTwoPi * static_cast<double>(I.L) / static_cast<double>(I.N);
        const int steps = static_cast<int>(0.9 * 0.5 * kTwoPi / per_body / kFineScanStep);
        if (steps >= 1) {
            std::vector<double> metric(static_cast<size_t>(2 * steps + 1), 0.0);
            std::vector<cplx> ramp(I.K);
            std::vector<cplx> hb(I.nactive);
            for (int g = -steps; g <= steps; ++g) {
                for (size_t k = 0; k < I.K; ++k)
                    ramp[k] = std::polar(1.0, -per_body * g * kFineScanStep * static_cast<double>(k));
                std::fill(hb.begin(), hb.end(), cplx(0.0, 0.0));
                for (size_t k = 0; k < I.K; ++k)
                    for (size_t a = 0; a < I.nactive; ++a) hb[a] += Y[k][a] * ramp[k];
                double acc = 0.0;
                for (size_t a = 0; a < I.nactive; ++a) acc += std::norm(hb[a]);
                metric[static_cast<size_t>(g + steps)] = acc;
            }
            size_t best = 0;
            for (size_t i = 1; i < metric.size(); ++i)
                if (metric[i] > metric[best]) best = i;
            double f = (static_cast<double>(best) - steps) * kFineScanStep;
            if (best > 0 && best + 1 < metric.size()) {
                const double dd = metric[best - 1] - 2.0 * metric[best] + metric[best + 1];
                if (dd < 0.0) f += kFineScanStep * 0.5 * (metric[best - 1] - metric[best + 1]) / dd;
            }
            hit.offset_sc = m + f;
            bodySpectraAt(hit.offset_sc);
        }
        std::vector<cplx> hb(I.nactive, cplx(0.0, 0.0));
        for (size_t k = 0; k < I.K; ++k)
            for (size_t a = 0; a < I.nactive; ++a) hb[a] += Y[k][a];
        const double kc = 0.5 * static_cast<double>(I.K - 1);
        double num = 0.0, den = 0.0;
        for (size_t k = 0; k < I.K; ++k) {
            cplx zz(0.0, 0.0);
            for (size_t a = 0; a < I.nactive; ++a) zz += Y[k][a] * std::conj(hb[a]);
            const double dk = static_cast<double>(k) - kc;
            num += dk * std::arg(zz);
            den += dk * dk;
        }
        if (den > 0.0)
            hit.offset_sc += (num / den) * static_cast<double>(I.N) / (kTwoPi * static_cast<double>(I.L));
    }

    double ts = 0.0;
    if (I.confirm(x, n, d, hit.offset_sc, ts)) {
        hit.stat_s = ts;
        hit.confirmed = !hit.side_lobe && ts >= thresholdS(pfa_s);
        if (hit.confirmed && I.continues(x, n, d, m)) hit.confirmed = false;
    }
    return hit;
}

PreambleHit PreambleSearch::check(const ComplexSample* x, size_t n, long expected_start, long span_pos,
                                  double pfa) const {
    const Impl& I = *impl_;
    PreambleHit hit;
    hit.stat_s = -1.0;
    const size_t span = I.bodiesSpan();
    if (n < span) return hit;
    const long jlo = std::max(0L, expected_start - span_pos);
    const long jhi = std::min(expected_start + span_pos, static_cast<long>(n - span));
    if (jlo > jhi) return hit;
    std::vector<size_t> mis(1, I.zero_index);
    std::vector<Impl::Cand> top;
    I.scan(x, jlo, jhi, mis, top);
    double bt = -1.0;
    long bj = jlo;
    for (const Impl::Cand& cn : top) {
        const double t = I.exactStat(x, n, cn.j, 0.0);
        if (t > bt) { bt = t; bj = cn.j; }
    }
    if (bt < 0.0) return hit;
    hit.stat_a = bt;
    hit.body_start = bj;
    hit.found = bt >= thresholdCheck(pfa, static_cast<double>(2 * span_pos + 3));
    return hit;
}

} // namespace gw
