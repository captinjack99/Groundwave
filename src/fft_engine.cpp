/**
 * @file fft_engine.cpp
 * @brief FFT engine — built-in radix-2 DIT Cooley-Tukey
 *
 * Clean implementation with precomputed twiddle factors.
 * Can be swapped for FFTW3/Kiss FFT later for SIMD performance.
 */

#include "fft_engine.hpp"
#include "four.hpp"
#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <memory>     // std::make_unique (libc++ doesn't pull it transitively)

#ifdef GW_USE_FFTW3
#include <fftw3.h>
#include <map>
#include <mutex>
#endif

namespace gw {

#ifdef GW_USE_FFTW3

namespace {

// -------------------------------------------------------------------------
// Process-wide FFTW plan cache.
//
// FFTW_MEASURE benchmarks several algorithms before it returns, which costs
// tens to hundreds of milliseconds at the larger transform sizes. Engines are
// constructed not only at start-up but also wherever a helper needs a
// transform (preamble generation used to build two fresh engines per call,
// on the real-time TX tick), so planning per construction turned every
// periodic preamble into an audible stall. FFTW's planner is additionally not
// thread-safe.
//
// One pair of plans per transform size is therefore built once, under a
// mutex, and shared by every engine of that size. Plans are executed with
// fftwf_execute_dft(plan, in, out) on each engine's OWN buffers, which is the
// thread-safe, new-array execution path; all buffers come from
// fftwf_alloc_complex() so they carry the same SIMD alignment the plan was
// created with.
// -------------------------------------------------------------------------
struct FFTWPlanPair {
    fftwf_plan fwd = nullptr;
    fftwf_plan inv = nullptr;
};

class FFTWPlanCache {
public:
    static FFTWPlanCache& instance() {
        static FFTWPlanCache c;
        return c;
    }

    FFTWPlanPair get(size_t n) {
        std::lock_guard<std::mutex> lock(mtx_);
        auto it = plans_.find(n);
        if (it != plans_.end()) return it->second;

        // Plan against scratch buffers with the same alignment the engines
        // use; the plans are then executed on the engines' own arrays.
        fftwf_complex* a = fftwf_alloc_complex(n);
        fftwf_complex* b = fftwf_alloc_complex(n);
        if (!a || !b) {
            if (a) fftwf_free(a);
            if (b) fftwf_free(b);
            throw std::runtime_error("FFTW buffer allocation failed");
        }
        FFTWPlanPair p;
        p.fwd = fftwf_plan_dft_1d(static_cast<int>(n), a, b,
                                  FFTW_FORWARD, FFTW_MEASURE);
        p.inv = fftwf_plan_dft_1d(static_cast<int>(n), a, b,
                                  FFTW_BACKWARD, FFTW_MEASURE);
        fftwf_free(a);
        fftwf_free(b);
        if (!p.fwd || !p.inv) {
            if (p.fwd) fftwf_destroy_plan(p.fwd);
            if (p.inv) fftwf_destroy_plan(p.inv);
            throw std::runtime_error("FFTW plan creation failed");
        }
        plans_.emplace(n, p);
        return p;
    }

private:
    FFTWPlanCache() = default;
    ~FFTWPlanCache() {
        for (auto& kv : plans_) {
            fftwf_destroy_plan(kv.second.fwd);
            fftwf_destroy_plan(kv.second.inv);
        }
    }
    FFTWPlanCache(const FFTWPlanCache&) = delete;
    FFTWPlanCache& operator=(const FFTWPlanCache&) = delete;

    std::mutex mtx_;
    std::map<size_t, FFTWPlanPair> plans_;
};

} // anonymous

// =========================================================================
// Impl — FFTW3 single-precision backend
// =========================================================================

struct FFTEngine::Impl {
    size_t N;
    fftwf_plan plan_fwd;
    fftwf_plan plan_inv;
    fftwf_complex* in;
    fftwf_complex* out;

    explicit Impl(size_t n) : N(n) {
        in  = fftwf_alloc_complex(N);
        out = fftwf_alloc_complex(N);
        if (!in || !out) {
            if (in)  fftwf_free(in);
            if (out) fftwf_free(out);
            throw std::runtime_error("FFTW buffer allocation failed");
        }
        // Cached — no planning happens after the first engine of this size.
        const FFTWPlanPair p = FFTWPlanCache::instance().get(N);
        plan_fwd = p.fwd;
        plan_inv = p.inv;
    }
    ~Impl() {
        // Plans belong to the cache and outlive every engine.
        fftwf_free(in);
        fftwf_free(out);
    }

    void transform(const ComplexBuf& input, ComplexBuf& output,
                   bool inverse, float scale) {
        output.resize(N);
        for (size_t i = 0; i < N; ++i) {
            in[i][0] = input[i].real();
            in[i][1] = input[i].imag();
        }
        fftwf_execute_dft(inverse ? plan_inv : plan_fwd, in, out);
        for (size_t i = 0; i < N; ++i) {
            output[i] = ComplexSample(out[i][0] * scale, out[i][1] * scale);
        }
    }
};

#else

// =========================================================================
// Impl — precomputed twiddle factors for radix-2 DIT
// =========================================================================

struct FFTEngine::Impl {
    /// W_N^k as the stages take them, the real and the imaginary parts apart:
    /// 1 for the first stage, 2 for the second, 4 for the third, and so on.
    struct Twiddles { std::vector<float> re, im; };
    size_t N;
    Twiddles tw_fwd, tw_inv;     // the inverse has the conjugates
    std::vector<size_t> bit_rev; // bit-reversal permutation
    std::vector<float> ar, ai, br, bi;   // the transform at hand

    explicit Impl(size_t n) : N(n) {
        // Precompute twiddle factors: W_N^k = exp(-j*2*pi*k/N)
        ComplexBuf w(N / 2);
        for (size_t k = 0; k < N / 2; ++k) {
            float angle = -2.0f * static_cast<float>(M_PI) * static_cast<float>(k) / static_cast<float>(N);
            // The cosine and sine are taken in double and rounded once to float:
            // the float versions differ by one unit in the last place between C
            // runtimes on a few entries, which made the transmit samples differ
            // between platforms. The angle stays the float it always was, so
            // the table is unchanged wherever the two runtimes already agreed.
            const double angle_d = static_cast<double>(angle);
            w[k] = ComplexSample(static_cast<float>(std::cos(angle_d)), static_cast<float>(std::sin(angle_d)));
        }
        for (size_t half = 1; half < N; half <<= 1)
            for (size_t k = 0; k < half; ++k) {
                const ComplexSample& q = w[k * (N / (2 * half))];
                tw_fwd.re.push_back(q.real()); tw_fwd.im.push_back(q.imag());
                tw_inv.re.push_back(q.real()); tw_inv.im.push_back(-q.imag());
            }
        ar.resize(N); ai.resize(N); br.resize(N); bi.resize(N);

        // Precompute bit-reversal permutation
        size_t log2n = 0;
        for (size_t tmp = N; tmp > 1; tmp >>= 1) ++log2n;

        bit_rev.resize(N);
        for (size_t i = 0; i < N; ++i) {
            size_t rev = 0;
            size_t val = i;
            for (size_t b = 0; b < log2n; ++b) {
                rev = (rev << 1) | (val & 1);
                val >>= 1;
            }
            bit_rev[i] = rev;
        }
    }

    /** Butterflies of `n` pairs: (ur, ui) and w times (xr, xi), their sum to
     *  (sr, si) and their difference to (dr, di). `step` is 1 for a w of its
     *  own for every pair, 0 for one w for all. */
    static void butterflies(const float* wr, const float* wi, size_t step, const float* ur, const float* ui,
                            const float* xr, const float* xi, float* sr, float* si, float* dr, float* di, size_t n) {
        size_t j = 0;
        for (; j + 4 <= n; j += 4) {
            const Four cr = step ? Four::at(wr + j) : Four::of(wr[0]), ci = step ? Four::at(wi + j) : Four::of(wi[0]);
            const Four pr = Four::at(xr + j), pi = Four::at(xi + j), qr = Four::at(ur + j), qi = Four::at(ui + j);
            const Four tr = cr * pr - ci * pi, ti = cr * pi + ci * pr;
            (qr + tr).to(sr + j); (qi + ti).to(si + j);
            (qr - tr).to(dr + j); (qi - ti).to(di + j);
        }
        for (; j < n; ++j) {
            const float cr = wr[step * j], ci = wi[step * j], pr = xr[j], pi = xi[j], qr = ur[j], qi = ui[j];
            const float tr = cr * pr - ci * pi, ti = cr * pi + ci * pr;
            sr[j] = qr + tr; si[j] = qi + ti;
            dr[j] = qr - tr; di[j] = qi - ti;
        }
    }

    void transform(const ComplexBuf& input, ComplexBuf& output, const Twiddles& tw, float scale) {
        output.resize(N);
        for (size_t i = 0; i < N; ++i) { ar[i] = input[i].real(); ai[i] = input[i].imag(); }

        // The first two stages pair samples N/2 and N/4 apart, before the
        // permutation, where they lie side by side; the others after it.
        const size_t H = N / 2, Q = N / 4;
        const float *wr = tw.re.data(), *wi = tw.im.data();
        butterflies(wr, wi, 0, &ar[0], &ai[0], &ar[H], &ai[H], &ar[0], &ai[0], &ar[H], &ai[H], H);
        for (size_t k = 0; k < 2; ++k) {
            const size_t at = k * H;
            butterflies(wr + 1 + k, wi + 1 + k, 0, &ar[at], &ai[at], &ar[at + Q], &ai[at + Q],
                        &ar[at], &ai[at], &ar[at + Q], &ai[at + Q], Q);
        }
        for (size_t i = 0; i < N; ++i) { br[bit_rev[i]] = ar[i]; bi[bit_rev[i]] = ai[i]; }
        for (size_t half = 4; half < N; half <<= 1) {
            const float *vr = wr + half - 1, *vi = wi + half - 1;
            for (size_t g = 0; g < N; g += 2 * half)
                butterflies(vr, vi, 1, &br[g], &bi[g], &br[g + half], &bi[g + half],
                            &br[g], &bi[g], &br[g + half], &bi[g + half], half);
        }
        if (scale != 1.0f)
            for (size_t i = 0; i < N; ++i) output[i] = ComplexSample(br[i] * scale, bi[i] * scale);
        else
            for (size_t i = 0; i < N; ++i) output[i] = ComplexSample(br[i], bi[i]);
    }
};

#endif // GW_USE_FFTW3

// =========================================================================
// Public API
// =========================================================================

FFTEngine::FFTEngine(size_t size) : size_(size) {
    if (!isValidSize(size)) {
        throw std::invalid_argument("FFT size must be power of 2, >= 4");
    }
    impl_ = std::make_unique<Impl>(size);
}

FFTEngine::~FFTEngine() = default;
FFTEngine::FFTEngine(FFTEngine&&) noexcept = default;
FFTEngine& FFTEngine::operator=(FFTEngine&&) noexcept = default;

void FFTEngine::forward(const ComplexBuf& input, ComplexBuf& output) {
    if (input.size() < size_) {
        throw std::invalid_argument("Input buffer too small for FFT");
    }
#ifdef GW_USE_FFTW3
    impl_->transform(input, output, /*inverse=*/false, 1.0f);
#else
    impl_->transform(input, output, impl_->tw_fwd, 1.0f);
#endif
}

void FFTEngine::inverse(const ComplexBuf& input, ComplexBuf& output) {
    if (input.size() < size_) {
        throw std::invalid_argument("Input buffer too small for IFFT");
    }
#ifdef GW_USE_FFTW3
    impl_->transform(input, output, /*inverse=*/true,
                     1.0f / static_cast<float>(size_));
#else
    impl_->transform(input, output, impl_->tw_inv,
                     1.0f / static_cast<float>(size_));
#endif
}

bool FFTEngine::isValidSize(size_t n) {
    return n >= 4 && (n & (n - 1)) == 0;
}

} // namespace gw
