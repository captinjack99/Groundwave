/**
 * @file mmse_estimator.cpp
 * @brief MMSE channel estimator with complex Wiener interpolation.
 *
 * Implementation details:
 *
 * 1. Frequency-domain channel autocorrelation for an exponential PDP:
 *      R_HH(df) = 1 / (1 + j 2 pi tau_rms df)
 *    with df = (f1 - f2) * subcarrier_spacing and f the SIGNED subcarrier
 *    index. The value is complex — its phase is what lets the filter follow a
 *    rotation between pilots rather than only average them.
 *
 * 2. Wiener interpolation from pilots to every active carrier. For target
 *    carrier d and its neighbouring pilots p_k (same run only), solve
 *      A a = b,  A[i][j] = R_HH(f_pj - f_pi) + delta_ij / SNR
 *                b[i]    = R_HH(f_d  - f_pi)
 *    and take H[d] = sum_k a_k H_LS[p_k]. A is Hermitian positive definite,
 *    so a complex Cholesky (A = L L^H) solves it in O(n^3) on a window of
 *    2*interp_order+1.
 *
 *    The pilots are included as targets, so a pilot's own value comes out of
 *    the same solve. There is deliberately NO separate scalar shrinkage on
 *    the pilot LS: the 1/SNR diagonal above already carries the noise, and
 *    applying both shrank the estimate twice — a 1 % magnitude bias and a
 *    -40 dB error floor on a perfectly flat noiseless channel.
 *
 * 3. Common delay. The FFT window sitting anywhere inside the CP shows up as
 *    a phase ramp e^{-j 2 pi f delta / N} that no exponential-PDP model
 *    anchored at zero delay can represent (at delta = 24 samples on a
 *    256-point FFT the phase turns 4.7 rad per 8-bin pilot gap). It is
 *    divided out before interpolation and put back after, leaving the filter
 *    to model only the residual frequency selectivity — which is what its
 *    correlation model is for.
 *
 * 4. Temporal smoothing: exponential IIR on the delay-removed pilot residual,
 *    not on the absolute estimate, so a moving window position does not smear
 *    across symbols.
 */

#include "mmse_estimator.hpp"
#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <numeric>
#include <complex>
#include <limits>     // std::numeric_limits (not transitive under libc++)

namespace gw {

namespace {
// The SNR range the Wiener weights are built for. Outside it a spike or a
// crash in the estimate would give degenerate weights; inside it the prior
// tracks the measured channel. The floor was 3 dB, above the pilots' SNR at
// the lowest-rate modes (about -1 dB at an Es/N0 of -4.4 dB), so the filter
// there was tuned for a cleaner channel than it had. Measured through
// CarrierRx, mode 48, Es/N0 -4.37 dB, 200 bursts of 12 frames, per-symbol
// estimate only: codeword loss 12.2 % to 8.8 % (FFT 64), 23.7 % to 15.7 %
// (SSB, FFT 256 at 8 kHz), 5.5 % to 2.3 % (FFT 256 at 48 kHz) with the floor at
// -10 dB.
float clampWienerSnrDb(float snr_db) { return std::clamp(snr_db, -10.f, 35.f); }
} // namespace


// =========================================================================
// Helpers
// =========================================================================

namespace {

// Frequency-domain autocorrelation for an exponential PDP:
//   R_HH(df) = 1 / (1 + j 2 pi tau_rms df) = (1 - jx) / (1 + x^2)
inline ComplexSample r_hh(float delta_f_hz, float tau_rms_sec) {
    const float x = 2.0f * static_cast<float>(M_PI) * tau_rms_sec * delta_f_hz;
    const float denom = 1.0f + x * x;
    return ComplexSample(1.0f / denom, -x / denom);
}

// Solve a Hermitian positive-definite system A x = b by complex Cholesky
// (A = L L^H). A is n x n row-major. Returns false if not positive definite.
bool choleskySolveC(const std::vector<ComplexSample>& A,
                    const std::vector<ComplexSample>& b,
                    std::vector<ComplexSample>& x, size_t n) {
    std::vector<ComplexSample> L(n * n, ComplexSample(0.f, 0.f));
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j <= i; ++j) {
            ComplexSample sum(0.f, 0.f);
            for (size_t k = 0; k < j; ++k)
                sum += L[i * n + k] * std::conj(L[j * n + k]);
            if (i == j) {
                const float val = A[i * n + i].real() - sum.real();
                if (val <= 0.f) return false;
                L[i * n + j] = ComplexSample(std::sqrt(val), 0.f);
            } else {
                // L[j][j] is real by construction.
                L[i * n + j] = (A[i * n + j] - sum) / L[j * n + j].real();
            }
        }
    }

    // Forward substitution: L y = b
    std::vector<ComplexSample> y(n, ComplexSample(0.f, 0.f));
    for (size_t i = 0; i < n; ++i) {
        ComplexSample sum(0.f, 0.f);
        for (size_t k = 0; k < i; ++k) sum += L[i * n + k] * y[k];
        y[i] = (b[i] - sum) / L[i * n + i].real();
    }

    // Back substitution: L^H x = y
    x.assign(n, ComplexSample(0.f, 0.f));
    for (size_t i = n; i > 0; --i) {
        const size_t ii = i - 1;
        ComplexSample sum(0.f, 0.f);
        for (size_t k = ii + 1; k < n; ++k)
            sum += std::conj(L[k * n + ii]) * x[k];
        x[ii] = (y[ii] - sum) / L[ii * n + ii].real();
    }
    return true;
}

} // anonymous

// =========================================================================
// Construction
// =========================================================================

MMSEChannelEstimator::MMSEChannelEstimator(
    size_t fft_size,
    const std::vector<size_t>& pilot_indices,
    const std::vector<size_t>& data_indices,
    const ComplexBuf& pilot_values,
    uint32_t sample_rate,
    const MMSEConfig& cfg,
    const std::vector<CarrierRun>& runs,
    size_t cp_len)
    : fft_size_(fft_size)
    , cfg_(cfg)
    , sample_rate_(sample_rate)
    , cp_len_(cp_len ? cp_len : (fft_size / 8))
    , pilot_idx_(pilot_indices)
    , data_idx_(data_indices)
    , pilot_ref_(pilot_values)
    , runs_(runs)
{
    h_est_.resize(fft_size, ComplexSample(1.f, 0.f));
    h_mag_.resize(fft_size, 1.f);
    h_ls_pilot_raw_.resize(pilot_idx_.size(), ComplexSample(1.f, 0.f));
    h_res_pilot_.resize(pilot_idx_.size(), ComplexSample(1.f, 0.f));

    if (runs_.empty()) {
        // Derive the runs from the carriers we were handed: sort every active
        // bin by SIGNED frequency and split wherever the frequency step is
        // more than one carrier (a guard, the DC null, or the FFT wrap).
        std::vector<std::pair<int, size_t>> act;
        act.reserve(pilot_idx_.size() + data_idx_.size());
        for (size_t b : pilot_idx_)
            act.emplace_back(signedSubcarrier(b, fft_size_), b);
        for (size_t b : data_idx_)
            act.emplace_back(signedSubcarrier(b, fft_size_), b);
        std::sort(act.begin(), act.end());
        for (size_t i = 0; i < act.size(); ++i) {
            if (i == 0 || act[i].first != act[i - 1].first + 1) {
                CarrierRun r;
                r.first_bin  = act[i].second;
                r.first_freq = act[i].first;
                r.count      = 1;
                runs_.push_back(r);
            } else {
                ++runs_.back().count;
            }
        }
    }

    // Pilots in ascending-frequency order, grouped by run.
    std::vector<std::pair<int, size_t>> pf;   // (signed freq, index into pilot_idx_)
    pf.reserve(pilot_idx_.size());
    for (size_t i = 0; i < pilot_idx_.size(); ++i)
        pf.emplace_back(signedSubcarrier(pilot_idx_[i], fft_size_), i);
    std::sort(pf.begin(), pf.end());
    pf_pos_.resize(pf.size());
    pf_freq_.resize(pf.size());
    for (size_t i = 0; i < pf.size(); ++i) {
        pf_freq_[i] = pf[i].first;
        pf_pos_[i]  = pf[i].second;
    }
    pf_run_begin_.assign(runs_.size(), 0);
    pf_run_end_.assign(runs_.size(), 0);
    {
        size_t k = 0;
        for (size_t r = 0; r < runs_.size(); ++r) {
            const int lo = runs_[r].first_freq;
            const int hi = lo + static_cast<int>(runs_[r].count) - 1;
            pf_run_begin_[r] = k;
            while (k < pf_freq_.size() && pf_freq_[k] >= lo && pf_freq_[k] <= hi)
                ++k;
            pf_run_end_[r] = k;
        }
    }

    // The regular pilot spacing, i.e. the most common gap. Not the smallest: a
    // run's end pilot can sit one bin from a grid pilot.
    {
        std::vector<int> gaps;
        for (size_t k = 0; k + 1 < pf_freq_.size(); ++k)
            if (pf_freq_[k + 1] > pf_freq_[k]) gaps.push_back(pf_freq_[k + 1] - pf_freq_[k]);
        std::sort(gaps.begin(), gaps.end());
        size_t best = 0;
        for (size_t i = 0; i < gaps.size();) {
            size_t j = i;
            while (j < gaps.size() && gaps[j] == gaps[i]) ++j;
            if (j - i > best) { best = j - i; pilot_step_ = gaps[i]; }
            i = j;
        }
    }
    pf_join_begin_ = pf_run_begin_;
    pf_join_end_   = pf_run_end_;
    auto close = [&](size_t r) {   // run r and the one before it
        return runs_[r].first_freq - (runs_[r - 1].first_freq + static_cast<int>(runs_[r - 1].count)) < pilot_step_;
    };
    for (size_t r = 1; r < runs_.size(); ++r)
        if (close(r)) { pf_join_begin_[r] = pf_join_begin_[r - 1]; close_runs_ = true; }
    for (size_t r = runs_.size(); r-- > 1;)
        if (close(r)) pf_join_end_[r - 1] = pf_join_end_[r];

    // Targets: every active carrier, in ascending frequency, tagged with the
    // run it belongs to via the pilot ranges above.
    target_bins_.clear();
    target_freq_.clear();
    for (const CarrierRun& r : runs_) {
        for (size_t j = 0; j < r.count; ++j) {
            target_bins_.push_back(r.first_bin + j);
            target_freq_.push_back(r.first_freq + static_cast<int>(j));
        }
    }

    smooth_now_ = cfg_.smoothing;
    res_pf_.resize(pf_pos_.size());
    active_snr_db_ = clampWienerSnrDb(cfg_.pilot_snr_db);   // weights initially assume the config SNR
    computeWienerWeights();
}

// =========================================================================
// Wiener weight computation (rebuilt only when the assumed SNR moves)
// =========================================================================

void MMSEChannelEstimator::computeWienerWeights() {
    profile_new_ = false;
    other_valid_ = false;
    if (profile_on_) { computeProfileWeights(); return; }
    // tau_rms: explicit, or an eighth of the cyclic prefix. It has to scale
    // with the system — a fixed few microseconds makes every correlation
    // entry ~1.0 at any sane subcarrier spacing and the solve degenerates
    // into a boxcar average that no phase structure survives. CP/8 measured
    // best across a two-ray delay sweep (see MMSEConfig::tau_rms_us).
    float tau_sec = cfg_.tau_rms_us * 1e-6f;
    if (tau_sec <= 0.f) {
        tau_sec = (sample_rate_ > 0)
                ? (0.125f * static_cast<float>(cp_len_) /
                   static_cast<float>(sample_rate_))
                : 0.f;
    }
    if (tau_sec <= 0.f) tau_sec = 1e-6f;

    // Regularize with the SNR the weights currently assume (active_snr_db_),
    // which tracks the live estimate on a slow cadence. Clamp to a sane
    // band so a transient SNR spike/crash can't produce degenerate weights.
    const float snr_clamped = clampWienerSnrDb(active_snr_db_);
    const float snr_lin = std::pow(10.f, snr_clamped / 10.f);
    const float spacing = (fft_size_ > 0)
        ? static_cast<float>(sample_rate_) / static_cast<float>(fft_size_)
        : 1.f;

    const size_t half_win = cfg_.interp_order;
    tap_max_ = 2 * half_win + 1;
    taps_.assign(target_bins_.size(), Taps{});
    tap_w_.assign(target_bins_.size() * tap_max_, ComplexSample(0.f, 0.f));

    size_t t = 0;
    for (size_t r = 0; r < runs_.size(); ++r) {
        const size_t p_lo = pf_run_begin_[r];
        const size_t p_hi = pf_run_end_[r];
        const size_t np_r = (p_hi > p_lo) ? (p_hi - p_lo) : 0;

        for (size_t j = 0; j < runs_[r].count; ++j, ++t) {
            if (np_r == 0) continue;             // no pilots in this run
            const int f_d = target_freq_[t];

            // Nearest pilot IN THIS RUN, then a symmetric window around it.
            // Never reaching into the other run is the point: its carriers
            // are a whole bandwidth away in frequency, and picking them up
            // through a raw-bin distance fabricated short separations between
            // opposite band edges.
            size_t nearest = p_lo;
            int    best_d  = std::abs(f_d - pf_freq_[p_lo]);
            for (size_t k = p_lo + 1; k < p_hi; ++k) {
                const int d = std::abs(f_d - pf_freq_[k]);
                if (d < best_d) { best_d = d; nearest = k; }
            }
            const size_t rel = nearest - p_lo;
            const size_t w_lo = p_lo + ((rel >= half_win) ? rel - half_win : 0);
            const size_t w_hi = std::min(nearest + half_win + 1, p_hi);
            const size_t n = w_hi - w_lo;

            taps_[t].first = static_cast<uint32_t>(w_lo);
            taps_[t].count = static_cast<uint32_t>(n);
            ComplexSample* const w = &tap_w_[t * tap_max_];

            // A[i][j] = R(f_pj - f_pi) + delta_ij/SNR ; b[i] = R(f_d - f_pi)
            std::vector<ComplexSample> A(n * n), b(n), one(n, ComplexSample(1.f, 0.f));
            for (size_t i = 0; i < n; ++i) {
                const float f_pi = static_cast<float>(pf_freq_[w_lo + i]) * spacing;
                for (size_t jj = 0; jj < n; ++jj) {
                    const float f_pj = static_cast<float>(pf_freq_[w_lo + jj]) * spacing;
                    A[i * n + jj] = r_hh(f_pj - f_pi, tau_sec);
                    if (i == jj)
                        A[i * n + jj] += ComplexSample(1.0f / snr_lin, 0.f);
                }
                b[i] = r_hh(static_cast<float>(f_d) * spacing - f_pi, tau_sec);
            }

            // DISTORTIONLESS constraint: sum(weights) == 1.
            //
            // The unconstrained Wiener solution is optimal only if the
            // assumed power delay profile is the true one. It is not: the
            // prior has to be pessimistic enough to cover a multipath
            // channel, and on a channel FLATTER than the prior an
            // unconstrained solve shrinks the estimate toward the prior mean
            // of zero — measured as a -11 dB EVM floor on a perfectly flat
            // noiseless channel with tau_rms = CP/4. Constraining the weights
            // to sum to one makes the filter reproduce any constant residual
            // exactly, so a mismatched prior costs variance, never bias.
            //
            // With a Lagrange multiplier: a = A^-1 (b + lambda 1), where
            // lambda = (1 - sum(A^-1 b)) / sum(A^-1 1). Two solves share the
            // one Cholesky factorisation.
            std::vector<ComplexSample> a0, a1;
            if (choleskySolveC(A, b, a0, n) && choleskySolveC(A, one, a1, n)) {
                ComplexSample s0(0.f, 0.f), s1(0.f, 0.f);
                for (size_t i = 0; i < n; ++i) { s0 += a0[i]; s1 += a1[i]; }
                if (std::abs(s1) > 1e-12f) {
                    const ComplexSample lam = (ComplexSample(1.f, 0.f) - s0) / s1;
                    for (size_t i = 0; i < n; ++i)
                        w[i] = a0[i] + lam * a1[i];
                } else {
                    std::copy(a0.begin(), a0.end(), w);
                }
            } else {
                std::fill(w, w + n, ComplexSample(1.0f / static_cast<float>(n), 0.f));
            }
        }
    }
}

void MMSEChannelEstimator::setDelayProfile(const DelayProfile& profile, double noise_share) {
    if (!(noise_share >= 0.0) || !std::isfinite(noise_share))
        throw std::invalid_argument("setDelayProfile: noise_share must be finite and not negative");
    profile_.paths.reserve(std::max<size_t>(profile.paths.capacity(), 1));
    profile_ = profile;
    noise_share_ = noise_share;
    profile_on_ = true;
    profile_new_ = true;
}

void MMSEChannelEstimator::joinRuns(bool on) {
    if (on == joined_) return;
    joined_ = on;
    if (!close_runs_ || !profile_on_ || profile_new_) return;   // the same filter, or one that is built later
    taps_.swap(taps_other_);
    tap_w_.swap(tap_w_other_);
    if (!other_valid_) computeProfileWeights();
    other_valid_ = true;
}

// Weights from the measured delay profile. The correlation of the channel at
// two carriers df apart is the transform of the profile,
//   R(df) = sum_l P_l e^{-j 2 pi df d_l / N} sinc(2 h df / N) + the floor's,
// known for every df that occurs from one table. The Wiener solution a is held to
// weights that sum to one, a + lambda C^-1 1, which passes what arrives at the
// tracked delay whole: the delay read for a path scatters (by 0.4 of a sample for
// a single path at -4.37 dB), and a filter centered beside the true one takes
// from the edges of the band. FFT 128 lost 3 % of the codewords read symbol by
// symbol to that. On channels with echoes the two solutions decode alike.
//
// Away from the band edges and DC every window of pilots looks the same, and
// its factor and its weights are used again: a solve is made for about
// 2 * interp_order windows at each irregular place and once for the rest.
void MMSEChannelEstimator::computeProfileWeights() {
    using cd = std::complex<double>;
    const size_t nt = target_bins_.size(), np = pf_pos_.size();
    const size_t half = kProfileTaps;
    tap_max_ = 2 * half + 1;
    taps_.assign(nt, Taps{});
    tap_w_.assign(nt * tap_max_, ComplexSample(0.f, 0.f));
    if (nt == 0 || np == 0 || fft_size_ == 0) return;

    const double w0 = 2.0 * M_PI / static_cast<double>(fft_size_);
    auto sinc = [](double x) { return std::fabs(x) < 1e-9 ? 1.0 : std::sin(x) / x; };
    const size_t reach = static_cast<size_t>(target_freq_.back() - target_freq_.front()) + 1;
    std::vector<cd>& R = wk_corr_;
    R.assign(reach, cd(0.0, 0.0));
    for (size_t k = 0; k < reach; ++k) {
        const double a = w0 * static_cast<double>(k);
        for (const DelayPath& p : profile_.paths)
            R[k] += std::polar(p.power * sinc(a * profile_.path_half), -a * p.delay);
        if (profile_.floor_power > 0.0)
            R[k] += std::polar(1.0, -a * profile_.floor_center) *
                    (profile_.floor_power * sinc(0.5 * a * profile_.floor_span));
    }
    auto corr = [&](int df) { return df >= 0 ? R[static_cast<size_t>(df)] : std::conj(R[static_cast<size_t>(-df)]); };

    // Noise of a smoothed pilot against the channel's power.
    double xx = 0.0;
    for (const ComplexSample& v : pilot_ref_) xx += static_cast<double>(std::norm(v));
    xx = std::max(xx / static_cast<double>(np), 1e-6);
    const double s = std::clamp(static_cast<double>(smooth_now_), 0.0, 0.95);
    const double nv = std::max(noise_share_ / xx * (1.0 - s) / (1.0 + s), 1e-6);

    // A pilot under a tone is noisier than the others by the power of the tone.
    // Taken as good as they are it spoils every carrier within reach.
    std::vector<double>& stray = wk_stray_;
    stray.assign(np, 0.0);
    for (const StrayCarrier& c : profile_.strays)
        for (size_t p = 0; p < np; ++p)
            if (pf_freq_[p] == c.freq) stray[p] = c.power;
    if (pilot_rel_.size() == np)
        for (size_t p = 0; p < np; ++p) stray[p] += nv * (static_cast<double>(pilot_rel_[p]) - 1.0);

    // The pilots a target may use: those of its own run and, joined, of the runs
    // closer to it than the pilot spacing (joinRuns).
    const std::vector<size_t>& first_of = joined_ ? pf_join_begin_ : pf_run_begin_;
    const std::vector<size_t>& end_of   = joined_ ? pf_join_end_ : pf_run_end_;
    constexpr size_t kMost = 2 * kProfileTaps + 1;
    cd L[kMost * kMost], y[kMost], a[kMost], b[kMost], u[kMost];   // u = C^-1 1
    cd u_sum(1.0, 0.0);
    size_t have = np, have_n = 0;             // first pilot and length of the window L belongs to
    std::vector<std::pair<int, size_t>>& done = wk_done_;   // offsets solved for that shape of window, and by which target
    done.clear();
    size_t t = 0;
    for (size_t r = 0; r < runs_.size(); ++r) {
        size_t near = pf_run_begin_[r];
        for (size_t j = 0; j < runs_[r].count; ++j, ++t) {
            if (pf_run_end_[r] <= pf_run_begin_[r]) continue;   // no pilots in this run
            const int f = target_freq_[t];
            while (near + 1 < pf_run_end_[r] && std::abs(pf_freq_[near + 1] - f) < std::abs(pf_freq_[near] - f)) ++near;
            const size_t p_lo = first_of[r], p_hi = end_of[r];
            size_t lo = near > p_lo + half ? near - half : p_lo;
            size_t hi = std::min(near + half + 1, p_hi);
            // At an edge the window keeps its length.
            if (hi - lo < tap_max_) {
                lo = hi > p_lo + tap_max_ ? std::min(lo, hi - tap_max_) : p_lo;
                hi = std::min(p_hi, lo + tap_max_);
            }
            const size_t n = hi - lo;
            taps_[t].first = static_cast<uint32_t>(lo);
            taps_[t].count = static_cast<uint32_t>(n);

            bool same = have < np && have_n == n;
            for (size_t i = 0; same && i < n; ++i)
                same = pf_freq_[lo + i] - pf_freq_[lo] == pf_freq_[have + i] - pf_freq_[have] && stray[lo + i] == stray[have + i];
            if (!same) {
                for (size_t i = 0; i < n; ++i)
                    for (size_t k = 0; k <= i; ++k) {
                        // E[h_i conj(h_k)]
                        cd v = corr(pf_freq_[lo + i] - pf_freq_[lo + k]);
                        if (i == k) v += nv + stray[lo + i];
                        for (size_t m = 0; m < k; ++m) v -= L[i * tap_max_ + m] * std::conj(L[k * tap_max_ + m]);
                        L[i * tap_max_ + k] = i == k ? cd(std::sqrt(std::max(v.real(), 1e-9)), 0.0)
                                                     : v / L[k * tap_max_ + k].real();
                    }
                for (size_t i = 0; i < n; ++i) {
                    cd v(1.0, 0.0);
                    for (size_t k = 0; k < i; ++k) v -= L[i * tap_max_ + k] * y[k];
                    y[i] = v / L[i * tap_max_ + i].real();
                }
                u_sum = 0.0;
                for (size_t i = n; i-- > 0;) {
                    cd v = y[i];
                    for (size_t k = i + 1; k < n; ++k) v -= std::conj(L[k * tap_max_ + i]) * u[k];
                    u[i] = v / L[i * tap_max_ + i].real();
                    u_sum += u[i];
                }
                done.clear();
            }
            have = lo;
            have_n = n;
            const int off = f - pf_freq_[lo];
            const auto hit = std::find_if(done.begin(), done.end(), [&](const std::pair<int, size_t>& d) { return d.first == off; });
            ComplexSample* const w = &tap_w_[t * tap_max_];
            if (hit != done.end()) {
                std::copy_n(&tap_w_[hit->second * tap_max_], n, w);
                continue;
            }
            // The estimate is a^H y with C a = b, b_i = E[h_i conj(h_f)].
            for (size_t i = 0; i < n; ++i) {
                b[i] = corr(pf_freq_[lo + i] - f);
                cd v = b[i];
                for (size_t k = 0; k < i; ++k) v -= L[i * tap_max_ + k] * y[k];
                y[i] = v / L[i * tap_max_ + i].real();
            }
            for (size_t i = n; i-- > 0;) {
                cd v = y[i];
                for (size_t k = i + 1; k < n; ++k) v -= std::conj(L[k * tap_max_ + i]) * a[k];
                a[i] = v / L[i * tap_max_ + i].real();
            }
            cd lambda(1.0, 0.0);
            for (size_t i = 0; i < n; ++i) lambda -= a[i];
            lambda /= u_sum;
            for (size_t i = 0; i < n; ++i) w[i] = ComplexSample(std::conj(a[i] + lambda * u[i]));
            done.push_back({off, t});
        }
    }
}

// A tone right on a pilot can be ten thousand times the others: counted in full
// it alone would say how far the signal turned since the last symbol, and the
// smoothed gains would be added up out of phase.
void MMSEChannelEstimator::setPilotNoise(std::vector<float> rel) {
    pilot_rel_ = std::move(rel);
    pilot_say_.clear();
    if (pilot_rel_.size() != pf_pos_.size() ||
        std::none_of(pilot_rel_.begin(), pilot_rel_.end(), [](float r) { return r > kPilotLoud; })) return;
    pilot_say_.assign(pilot_idx_.size(), 1.f);
    for (size_t k = 0; k < pf_pos_.size(); ++k)
        if (pilot_rel_[k] > kPilotLoud) pilot_say_[pf_pos_[k]] = 1.f / pilot_rel_[k];
}

void MMSEChannelEstimator::forgetMotion() {
    mo_have_ = 0;
    mo_d1_ = mo_d4_ = mo_w_ = mo_w2_ = mo_pw_ = 0.0;
    motion_ = 0.0;
    smooth_now_ = cfg_.smoothing;
}

// How far the channel moves in a symbol, and the smoothing memory that follows.
// The mean square step of the pilot estimates over k symbols, a common phase
// left out, is 2 sigma^2 + q k^2 for a channel that moves slowly against k
// symbols: the step over kMotionLag symbols less the step over one is
// (kMotionLag^2 - 1) q whatever the noise. A smoother of memory s lags by
// s / (1 - s) symbols and passes (1 - s) / (1 + s) of the noise; the memory with
// the least sum is taken. q counts only when it is more than four standard
// deviations of its own reading from zero, so a channel that stands still is
// smoothed with the configured memory.
void MMSEChannelEstimator::measureMotion(const ComplexBuf& cur) {
    const size_t np = pf_pos_.size();
    if (np < 4 || !(cfg_.smoothing > 0.f)) return;
    if (mo_ring_.size() != kMotionLag) mo_ring_.assign(kMotionLag, ComplexBuf(cur.size()));
    auto step = [&](const ComplexBuf& old, double& e) {
        std::complex<double> c(0.0, 0.0);
        e = 0.0;
        for (size_t i = 0; i < cur.size(); ++i) {
            c += say(i) * std::complex<double>(cur[i]) * std::conj(std::complex<double>(old[i]));
            e += say(i) * (static_cast<double>(std::norm(cur[i])) + static_cast<double>(std::norm(old[i])));
        }
        return e - 2.0 * std::abs(c);
    };
    if (mo_have_ >= kMotionLag) {
        double e1 = 0.0, e4 = 0.0;
        const double d1 = step(mo_ring_[(mo_at_ + kMotionLag - 1) % kMotionLag], e1);
        const double d4 = step(mo_ring_[mo_at_], e4);
        if (e1 > 0.0 && std::isfinite(d1) && std::isfinite(d4)) {
            mo_d1_ = kMotionMemory * mo_d1_ + d1;
            mo_d4_ = kMotionMemory * mo_d4_ + d4;
            mo_pw_ = kMotionMemory * mo_pw_ + 0.5 * e1;
            mo_w_  = kMotionMemory * mo_w_ + 1.0;
            mo_w2_ = kMotionMemory * kMotionMemory * mo_w2_ + 1.0;
        }
        const double n = mo_w2_ > 0.0 ? mo_w_ * mo_w_ / mo_w2_ : 0.0;
        if (n >= 8.0 && mo_pw_ > 0.0) {
            const double d1n = mo_d1_ / mo_pw_, d4n = mo_d4_ / mo_pw_;
            const double q = (d4n - d1n) / static_cast<double>(kMotionLag * kMotionLag - 1);
            const double sd = d1n * std::sqrt(3.0 / (n * static_cast<double>(np))) /
                              static_cast<double>(kMotionLag * kMotionLag - 1);
            motion_ = q > 4.0 * sd ? q : 0.0;
            const double nv = std::max(0.5 * (d1n - motion_), 0.0);
            float best_s = cfg_.smoothing;
            double best = -1.0;
            for (float s = cfg_.smoothing; motion_ > 0.0 && s > -0.01f; s -= 0.1f) {
                const double v = std::max(static_cast<double>(s), 0.0), lag = v / (1.0 - v);
                const double cost = lag * lag * motion_ + (1.0 - v) / (1.0 + v) * nv;
                if (best < 0.0 || cost < best) { best = cost; best_s = static_cast<float>(v); }
            }
            smooth_now_ = best_s;
        }
    }
    mo_ring_[mo_at_] = cur;
    mo_at_ = (mo_at_ + 1) % kMotionLag;
    ++mo_have_;
}

// =========================================================================
// LS estimation at pilots (raw + delay-removed, temporally smoothed)
// =========================================================================

void MMSEChannelEstimator::lsEstimateAtPilots(const ComplexBuf& freq_data) {
    const double two_pi = 2.0 * M_PI;
    // Below kDelaySmoothBelowSnrDb the delay the ramp is removed and restored
    // with is a smoothed copy of the per-symbol measurement. At low SNR the
    // measurement jitters (sd 0.46 samples at -5 dB Es/N0, 0.08 at +0.5 dB;
    // measured at FFT 256), and a delay error of d samples is a ramp of
    // 2 pi f d / N across the band, so smoothing residuals formed with
    // different delays averaged misaligned ramps (3 dB lost at the 1 % point of
    // the two most robust modes). The smoother follows a steady drift (a
    // sample-clock offset moves the window by a fixed step each symbol); a
    // jump of more than kDelayJumpSamples from its prediction is a real change
    // and is taken at once. At and above that SNR the jitter is a few hundredths
    // of a sample and the raw measurement is used: the smoother's start-up
    // from a zero drift rate cost single symbols at +-100 ppm (worst symbol EVM
    // -12 dB against -25 dB, FFT 512, 16-QAM at 30 dB).
    if (snr_db_ >= kDelaySmoothBelowSnrDb) {
        smooth_delay_ = common_delay_;
        delay_rate_   = 0.f;
    } else {
        const float predicted = smooth_delay_ + delay_rate_;
        const float err = common_delay_ - predicted;
        if (std::fabs(err) > kDelayJumpSamples) {
            smooth_delay_ = common_delay_;
            delay_rate_   = 0.f;
        } else {
            smooth_delay_ = predicted + kDelaySmoothing * err;
            delay_rate_  += kDelayRateGain * err;
        }
    }
    common_delay_ = smooth_delay_;
    const double a1 = (fft_size_ > 0)
        ? two_pi * static_cast<double>(common_delay_) / static_cast<double>(fft_size_)
        : 0.0;
    const size_t np = pilot_idx_.size();
    if (res_raw_.size() != np) {
        res_raw_.assign(np, ComplexSample(0.f, 0.f));
        res_raw_valid_ = false;
    }

    if (!pilot_sign_.empty() && pilot_sign_.size() != np)
        throw std::logic_error("MMSEChannelEstimator: pilot polarities do not match the pilots");

    // Pass 1: this symbol's raw LS estimates, with the delay ramp divided out.
    ComplexBuf& cur = wk_cur_;
    cur.assign(np, ComplexSample(0.f, 0.f));
    for (size_t k = 0; k < pf_pos_.size(); ++k) {
        const size_t i   = pf_pos_[k];
        const size_t bin = pilot_idx_[i];
        const ComplexSample ref = pilot_sign_.empty() ? pilot_ref_[i] : pilot_ref_[i] * pilot_sign_[i];
        if (std::abs(ref) <= 1e-6f) continue;

        const ComplexSample h_ls = freq_data[bin] / ref;
        h_ls_pilot_raw_[i] = h_ls;

        const double a = a1 * static_cast<double>(pf_freq_[k]);
        cur[i] = h_ls * ComplexSample(
            static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
    }

    // Common phase step since the previous symbol. A residual carrier offset
    // (one the receiver did not measure, one inside the measurement's own
    // noise, or one that drifted after acquisition) turns every pilot by the
    // same angle per symbol. A first-order smoother with memory `smoothing`
    // then lags a rotating phasor by atan(s sin w / (1 - s cos w)) (about 4 w
    // at s = 0.8) and shrinks it by 0.2 / |1 - s e^{-jw}|: a fixed rotation
    // and an amplitude error on every data carrier (measured at FFT 256,
    // 48 kHz: 1 Hz of carrier offset = 8.5 degrees and -17 dB EVM, 3 Hz of
    // drift = -0.9 dB). So the old state is rotated into this symbol's frame
    // before the blend. Two readings of the step are used.
    //  - This symbol pair's: the phase of the coherent sum over the pilots of
    //    cur * conj(prev), taken when it exceeds three standard deviations of
    //    its own noise (from the coherence of the two symbols, the same
    //    expression the CFO estimate uses), so a static channel in noise is
    //    smoothed exactly as before.
    //  - The steady one: the same correlation summed over many symbols with a
    //    memory of kRotMemory. A rotation of a few thousandths of a radian per
    //    symbol (0.03 Hz at FFT 256 and 12 kHz) is far inside one pair's noise
    //    and is never taken by the first reading, but it leaves the estimate a
    //    constant 4 w behind (0.02 rad, -34 dB EVM, whole acquisitions at 256-QAM
    //    30 dB); summed over about a hundred symbols it is many standard
    //    deviations out. It is used when the pair's reading is not, shrunk by
    //    the positive-part factor 1 - (3 sigma / phase)^2 so a value that is
    //    only noise (low SNR) comes out near zero and a real one nearly whole.
    //    The sums survive a preamble refresh (the rotation belongs to the link)
    //    and start again with a new acquisition or a marked discontinuity.
    //    Symbol pairs with a reading of their own are left out, and one above
    //    six sigma (a real offset or a drift ramp) clears the sums: carried
    //    over a retune they would apply the old rotation (measured: three
    //    drift-follower rows of the link test lost 5 to 8 percent of their
    //    codewords).
    ComplexSample rot(1.f, 0.f);
    const bool smooth = res_seeded_ && !restart_ && cfg_.smoothing > 0.f && cfg_.smoothing < 1.f;
    if (restart_) {
        res_prev_valid_ = false;
        forgetRotation();
    }
    if (smooth && res_raw_valid_) {
        std::complex<double> c(0.0, 0.0);
        double e_cur = 0.0, e_prev = 0.0;
        double w1 = 0.0, w2 = 0.0;
        for (size_t k = 0; k < pf_pos_.size(); ++k) {
            const size_t i = pf_pos_[k];
            if (std::abs(pilot_ref_[i]) <= 1e-6f) continue;
            const double w = say(i);
            c += w * std::complex<double>(cur[i]) *
                 std::conj(std::complex<double>(res_raw_[i]));
            e_cur  += w * static_cast<double>(std::norm(cur[i]));
            e_prev += w * static_cast<double>(std::norm(res_raw_[i]));
            w1 += w; w2 += w * w;
        }
        const double used = w2 > 0.0 ? w1 * w1 / w2 : 0.0;   // pilots that count
        if (used >= 2.0 && e_cur > 0.0 && e_prev > 0.0 && std::norm(c) > 0.0) {
            const double coh = std::min(1.0, std::abs(c) / std::sqrt(e_cur * e_prev));
            const double inv_snr = std::max(1.0 / coh - 1.0, 1e-9);
            const double sigma = std::sqrt((inv_snr + 0.5 * inv_snr * inv_snr) / used);
            const double phi = std::arg(c);
            const bool pair_reading = std::fabs(phi) > 3.0 * sigma;
            if (pair_reading)
                rot = ComplexSample(static_cast<float>(std::cos(phi)),
                                    static_cast<float>(std::sin(phi)));
            // The first symbol after a preamble is measured against the
            // preamble, several symbols back: not one step.
            // A pair reading far above its noise is a real offset or drift, not
            // the steady sub-threshold rotation: the sums are dropped (they
            // would carry that rotation into the symbols after a retune) and
            // start again once the pair readings are quiet.
            if (pair_reading && std::fabs(phi) > 6.0 * sigma)
                forgetRotation();
            if (rot_skip_) {
                rot_skip_ = false;
            } else if (!pair_reading) {
                rot_acc_ = kRotMemory * rot_acc_ + c / std::sqrt(e_cur * e_prev);
                rot_w_   = kRotMemory * rot_w_ + 1.0;
                rot_w2_  = kRotMemory * kRotMemory * rot_w2_ + 1.0;
            }
            const double n_eff = rot_w_ * rot_w_ / std::max(rot_w2_, 1e-12);
            if (!pair_reading && n_eff >= kRotMinSymbols && std::norm(rot_acc_) > 0.0) {
                const double cohs = std::min(1.0, std::abs(rot_acc_) / rot_w_);
                const double invs = std::max(1.0 / cohs - 1.0, 1e-9);
                const double sigs = std::sqrt((invs + 0.5 * invs * invs) /
                                              (used * n_eff));
                const double phis = std::arg(rot_acc_);
                const double ratio = 3.0 * sigs / std::fabs(phis);
                if (ratio < 1.0) {
                    const double w = phis * (1.0 - ratio * ratio);
                    rot = ComplexSample(static_cast<float>(std::cos(w)),
                                        static_cast<float>(std::sin(w)));
                }
            }
        }
    }

    if (profile_on_ && !restart_) measureMotion(cur);

    // Pass 2: store the raw residual and blend into the smoothed state.
    for (size_t k = 0; k < pf_pos_.size(); ++k) {
        const size_t i = pf_pos_[k];
        if (std::abs(pilot_ref_[i]) <= 1e-6f) continue;
        res_raw_[i] = cur[i];
        if (!smooth) {
            h_res_pilot_[i] = cur[i];
        } else {
            h_res_pilot_[i] = smooth_now_ * (h_res_pilot_[i] * rot) +
                              (1.0f - smooth_now_) * cur[i];
        }
    }
    res_raw_valid_ = true;
    res_seeded_ = true;
    restart_ = false;
}

// =========================================================================
// Wiener interpolation
// =========================================================================

void MMSEChannelEstimator::wienerInterpolate() {
    wienerInterpolateInto(h_est_, &h_mag_);
}

void MMSEChannelEstimator::interpolatePilots(ComplexBuf& out) const {
    out.assign(fft_size_, ComplexSample(0.f, 0.f));
    wienerInterpolateInto(out, nullptr);
}

void MMSEChannelEstimator::wienerInterpolateInto(ComplexBuf& out,
                                                 SampleBuf* mag) const {
    const double two_pi = 2.0 * M_PI;
    const double a1 = (fft_size_ > 0)
        ? two_pi * static_cast<double>(common_delay_) / static_cast<double>(fft_size_)
        : 0.0;

    for (size_t k = 0; k < pf_pos_.size(); ++k) res_pf_[k] = h_res_pilot_[pf_pos_[k]];
    for (size_t t = 0; t < target_bins_.size(); ++t) {
        const size_t bin = target_bins_[t];
        const ComplexSample* const x = res_pf_.data() + taps_[t].first;
        const ComplexSample* const w = &tap_w_[t * tap_max_];
        float re = 0.f, im = 0.f;
        for (size_t k = 0; k < taps_[t].count; ++k) {
            re += x[k].real() * w[k].real() - x[k].imag() * w[k].imag();
            im += x[k].real() * w[k].imag() + x[k].imag() * w[k].real();
        }
        ComplexSample h(re, im);

        // Put the common delay ramp back.
        const double a = -a1 * static_cast<double>(target_freq_[t]);
        h *= ComplexSample(static_cast<float>(std::cos(a)),
                           static_cast<float>(std::sin(a)));
        out[bin] = h;
        if (mag) (*mag)[bin] = std::abs(h);
    }
}

// =========================================================================
// Noise estimation
// =========================================================================

void MMSEChannelEstimator::updateNoiseEstimate() {
    // In-burst noise from the symbol-to-symbol difference of the RAW,
    // delay-removed pilot estimates. For a channel that moves slowly against
    // the symbol rate, res_t - res_{t-1} is two independent noise samples once
    // the part the two symbols legitimately differ by is removed: a common
    // phase (residual CFO) and a linear phase ramp across frequency (the
    // window-delay estimate jitters from symbol to symbol, and the window can
    // really move). Both are fitted in the complex domain, which stays robust
    // at low SNR where per-pilot angles wrap, and the two fitted real
    // parameters are charged to the degrees of freedom. A faster channel only
    // makes the estimate larger, which is the safe direction for LLRs.
    //
    // Each pilot's term is scaled by its reference power: pilots are boosted
    // (pilot_boost_db, 3 dB by default), so their LS estimates carry that much
    // less noise than a data carrier sees, and the variance must come out in
    // the same per-carrier units as the preamble's estimate.
    //
    // The previous estimator took the residual between the raw pilot and the
    // Wiener estimate AT THAT PILOT, which is built partly from the pilot
    // itself: the residual lost that share of the noise and the reported SNR
    // read 4-4.5 dB high (per-sample SNR 12 dB, FFT 256: 16.4 dB against a
    // measured 12.2 dB), making every LLR that used it over-confident.
    const size_t np = pilot_idx_.size();
    const size_t nk = pf_pos_.size();
    if (np == 0 || res_raw_.size() != np) return;

    double sig = 0.0;
    for (size_t i = 0; i < np; ++i)
        sig += static_cast<double>(std::norm(h_est_[pilot_idx_[i]]));

    // Two parameters are fitted per symbol pair, so a handful of pilots
    // (FFT 64 has four) cannot give a usable estimate: measured 11 dB low at
    // 20 dB SNR with four. Below eight the preamble's value stands.
    if (res_prev_valid_ && res_prev_.size() == np && nk >= 8) {
        auto z = [&](size_t k) {
            const size_t i = pf_pos_[k];
            return say(i) * std::complex<double>(res_raw_[i]) *
                   std::conj(std::complex<double>(res_prev_[i]));
        };
        // Slope: lag-1 correlation between neighbouring pilots at the
        // regular spacing. A slope taken from a run-end pilot one bin from a
        // grid pilot, scaled up to the band edge, turned the fit into noise.
        // Pairs straddling the gap between runs, or next to a run-end pilot,
        // are skipped.
        const int step = pilot_step_;
        std::complex<double> c1(0.0, 0.0);
        if (step > 0) {
            for (size_t k = 0; k + 1 < nk; ++k) {
                if (pf_freq_[k + 1] - pf_freq_[k] == step) c1 += z(k + 1) * std::conj(z(k));
            }
        }
        const double beta = (step > 0 && std::abs(c1) > 0.0)
                          ? std::arg(c1) / static_cast<double>(step) : 0.0;
        std::complex<double> c0(0.0, 0.0);
        for (size_t k = 0; k < nk; ++k)
            c0 += z(k) * std::polar(1.0, -beta * static_cast<double>(pf_freq_[k]));
        const double alpha = (std::abs(c0) > 0.0) ? std::arg(c0) : 0.0;

        double diff = 0.0;
        for (size_t k = 0; k < nk; ++k) {
            const size_t i = pf_pos_[k];
            const std::complex<double> rot =
                std::polar(1.0, alpha + beta * static_cast<double>(pf_freq_[k]));
            const std::complex<double> d = std::complex<double>(res_raw_[i]) -
                                           rot * std::complex<double>(res_prev_[i]);
            diff += say(i) * std::norm(d) * static_cast<double>(std::norm(pilot_ref_[i]));
        }
        // E|d|^2 = 2 sigma^2 per pilot; the fit absorbed 2 of the 2*nk real
        // dimensions.
        const double dof = 2.0 * static_cast<double>(nk) - 2.0;
        const float new_noise = static_cast<float>(diff / dof);
        noise_accum_ = 0.9f * noise_accum_ + 0.1f * new_noise;
        noise_var_ = std::max(noise_accum_, 1e-10f);
        const double sig_avg = sig / static_cast<double>(np);
        if (noise_var_ > 0.f && sig_avg > 0.0)
            snr_db_ = static_cast<float>(10.0 * std::log10(sig_avg / noise_var_));
    }
    res_prev_ = res_raw_;
    res_prev_valid_ = true;
}

// =========================================================================
// Public Interface
// =========================================================================

void MMSEChannelEstimator::update(const ComplexBuf& freq_data) {
    if (freq_data.size() < fft_size_) return;

    lsEstimateAtPilots(freq_data);
    wienerInterpolate();
    updateNoiseEstimate();

    // Adapt the Wiener regularization to the live SNR on a slow cadence.
    // Rebuilding the weights costs a Cholesky per target subcarrier, so only
    // every ~64 symbols, and only when the tracked SNR has drifted ≥ 3 dB from
    // what the current weights assume (otherwise the filter stays tuned to a
    // fixed 20 dB regardless of the real channel).
    // Weights from a measured delay profile hold until the next preamble.
    if (profile_on_) return;
    if (++weight_adapt_ctr_ >= 64) {
        weight_adapt_ctr_ = 0;
        // Compare the SNRs the weights would actually be built with: above
        // the clamp every value gives identical weights, and rebuilding them
        // costs a Cholesky per target carrier (about 9 ms at FFT 16384).
        const float want = clampWienerSnrDb(snr_db_);
        if (std::abs(want - active_snr_db_) >= 3.f) {
            active_snr_db_ = want;
            computeWienerWeights();
        }
    }
}

LongPreambleStats combineLongPreamble(const ComplexBuf& h1,
                                      const ComplexBuf& h2,
                                      const std::vector<size_t>& bins,
                                      ComplexBuf& avg,
                                      std::vector<float>* noise_bin) {
    LongPreambleStats st;
    st.n_bins = bins.size();
    if (bins.empty()) return st;

    // Symmetric least-squares common real gain (see the header): minimising
    // sum |h1/sqrt(r) - sqrt(r)*h2|^2 = E1/r + r*E2 - 2*Re<h1,h2> gives
    // r = sqrt(E1/E2), independent of the cross term.
    double e1 = 0.0, e2 = 0.0;
    for (size_t i : bins) {
        e1 += static_cast<double>(std::norm(h1[i]));
        e2 += static_cast<double>(std::norm(h2[i]));
    }
    double r = 1.0;
    if (e1 > 0.0 && e2 > 0.0) {
        r = std::sqrt(e1 / e2);
        if (!std::isfinite(r) || r <= 0.0) r = 1.0;
    }
    st.gain_ratio = static_cast<float>(r);
    const float inv_r = static_cast<float>(1.0 / r);

    double sig = 0.0, noise = 0.0;
    for (size_t i : bins) {
        const ComplexSample a = h1[i] * inv_r;
        avg[i] = (a + h2[i]) * 0.5f;
        const float nv = std::norm(a - h2[i]) * 0.5f;
        if (noise_bin) (*noise_bin)[i] = nv;
        sig   += static_cast<double>(std::norm(avg[i]));
        noise += static_cast<double>(nv);
    }

    // The fitted gain absorbed one real degree of freedom of the 2*n in the
    // difference (the noise component along the common-gain direction).
    const double n2 = 2.0 * static_cast<double>(bins.size());
    const double dof = (n2 > 1.0) ? n2 / (n2 - 1.0) : 1.0;
    if (noise_bin && dof != 1.0) {
        for (size_t i : bins)
            (*noise_bin)[i] = static_cast<float>((*noise_bin)[i] * dof);
    }
    noise *= dof;

    // Resolution floor (kPreambleSnrCeilingDb below the signal): a noise
    // measurement below it is float32 arithmetic, and an exactly zero one —
    // h1/r and h2 identical to the last bit, as in a noiseless complex
    // loopback — used to leave the caller's previous values in place (0 dB
    // and noise 0.1 from the constructor), which the RX panel then showed as
    // SNR 0 dB / EVM 31.6 % in red while every frame decoded.
    const double floor_ratio = std::pow(10.0,
        -static_cast<double>(kPreambleSnrCeilingDb) / 10.0);
    const double noise_floor = sig * floor_ratio;
    if (sig > 0.0 && noise < noise_floor) {
        noise = noise_floor;
        if (noise_bin) {
            const float per_bin = static_cast<float>(
                noise_floor / static_cast<double>(bins.size()));
            for (size_t i : bins)
                (*noise_bin)[i] = std::max((*noise_bin)[i], per_bin);
        }
    }

    if (noise > 0.0) {
        st.has_noise = true;
        st.noise_var = static_cast<float>(noise / static_cast<double>(bins.size()));
        // E|avg|^2 = |H|^2 + noise_var/2 (two independent measurements
        // averaged), so the raw power reads the SNR 1.8 dB high at 0 dB.
        // Remove that bias; floor at -20 dB where the difference of two
        // noisy sums stops meaning anything.
        const double sig_c = std::max(sig - 0.5 * noise, 0.01 * noise);
        st.snr_db = std::min(static_cast<float>(10.0 * std::log10(sig_c / noise)),
                             kPreambleSnrCeilingDb);
    }
    return st;
}

LongPreambleStats combineLongPreambleK(const std::vector<ComplexBuf>& h,
                                       const std::vector<size_t>& bins,
                                       ComplexBuf& avg,
                                       std::vector<float>* noise_bin) {
    const size_t K = h.size();
    if (K < 2) return LongPreambleStats();
    if (K == 2) return combineLongPreamble(h[0], h[1], bins, avg, noise_bin);

    LongPreambleStats st;
    st.n_bins = bins.size();
    if (bins.empty()) return st;

    // Each body to the last body's gain: r_k = sqrt(E_k / E_last).
    std::vector<double> e(K, 0.0);
    for (size_t k = 0; k < K; ++k)
        for (size_t i : bins) e[k] += static_cast<double>(std::norm(h[k][i]));
    std::vector<float> inv_r(K, 1.f);
    double r_first = 1.0;
    for (size_t k = 0; k + 1 < K; ++k) {
        double r = 1.0;
        if (e[k] > 0.0 && e[K - 1] > 0.0) {
            r = std::sqrt(e[k] / e[K - 1]);
            if (!std::isfinite(r) || r <= 0.0) r = 1.0;
        }
        if (k == 0) r_first = r;
        inv_r[k] = static_cast<float>(1.0 / r);
    }
    st.gain_ratio = static_cast<float>(r_first);

    const float inv_k = 1.f / static_cast<float>(K);
    const float inv_km1 = 1.f / static_cast<float>(K - 1);
    double sig = 0.0, noise = 0.0;
    for (size_t i : bins) {
        ComplexSample m(0.f, 0.f);
        for (size_t k = 0; k < K; ++k) m += h[k][i] * inv_r[k];
        m *= inv_k;
        avg[i] = m;
        float nv = 0.f;
        for (size_t k = 0; k < K; ++k) nv += std::norm(h[k][i] * inv_r[k] - m);
        nv *= inv_km1;
        if (noise_bin) (*noise_bin)[i] = nv;
        sig   += static_cast<double>(std::norm(m));
        noise += static_cast<double>(nv);
    }

    // As for two bodies: the fitted gains absorbed degrees of freedom of the
    // 2*n*(K-1) in the deviations; the single-fit correction is kept.
    const double n2 = 2.0 * static_cast<double>(bins.size());
    const double dof = (n2 > 1.0) ? n2 / (n2 - 1.0) : 1.0;
    if (noise_bin && dof != 1.0) {
        for (size_t i : bins)
            (*noise_bin)[i] = static_cast<float>((*noise_bin)[i] * dof);
    }
    noise *= dof;

    const double floor_ratio = std::pow(10.0,
        -static_cast<double>(kPreambleSnrCeilingDb) / 10.0);
    const double noise_floor = sig * floor_ratio;
    if (sig > 0.0 && noise < noise_floor) {
        noise = noise_floor;
        if (noise_bin) {
            const float per_bin = static_cast<float>(
                noise_floor / static_cast<double>(bins.size()));
            for (size_t i : bins)
                (*noise_bin)[i] = std::max((*noise_bin)[i], per_bin);
        }
    }

    if (noise > 0.0) {
        st.has_noise = true;
        st.noise_var = static_cast<float>(noise / static_cast<double>(bins.size()));
        // E|avg|^2 = |H|^2 + noise_var/K for K independent bodies averaged.
        const double sig_c = std::max(sig - noise / static_cast<double>(K),
                                      0.01 * noise);
        st.snr_db = std::min(static_cast<float>(10.0 * std::log10(sig_c / noise)),
                             kPreambleSnrCeilingDb);
    }
    return st;
}

void MMSEChannelEstimator::shiftDelay(int samples) {
    smooth_delay_ -= static_cast<float>(samples);
}

void MMSEChannelEstimator::moveReference(double samples) {
    if (samples == 0.0 || fft_size_ == 0) return;
    const double a1 = 2.0 * M_PI * samples / static_cast<double>(fft_size_);
    common_delay_ += static_cast<float>(samples);
    smooth_delay_ += static_cast<float>(samples);
    for (size_t k = 0; k < pf_pos_.size(); ++k) {
        const size_t i = pf_pos_[k];
        const double a = a1 * static_cast<double>(pf_freq_[k]);
        const ComplexSample t(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
        if (i < h_res_pilot_.size()) h_res_pilot_[i] *= t;
        if (i < res_raw_.size())     res_raw_[i] *= t;
        if (i < res_prev_.size())    res_prev_[i] *= t;
        for (ComplexBuf& old : mo_ring_) if (i < old.size()) old[i] *= t;
    }
}

void MMSEChannelEstimator::initFromPreamble(const ComplexBuf& h1,
                                             const ComplexBuf& h2,
                                             float noise_scale) {
    initFromPreambleK(std::vector<ComplexBuf>{h1, h2}, noise_scale);
}

void MMSEChannelEstimator::initFromPreambleK(const std::vector<ComplexBuf>& h,
                                              float noise_scale) {
    if (!(noise_scale > 0.f) || !std::isfinite(noise_scale))
        throw std::invalid_argument("initFromPreamble: noise_scale must be positive and finite");
    if (h.size() < 2) return;
    for (const ComplexBuf& b : h)
        if (b.size() < fft_size_) return;

    // Combine the two preamble estimates over the ACTIVE carriers, with the
    // AGC's gain step between them removed first. Guard and DC bins carry no
    // preamble reference (both estimates are exactly zero there), so they
    // must not be counted when the sums are normalised.
    std::fill(h_est_.begin(), h_est_.end(), ComplexSample(0.f, 0.f));
    std::fill(h_mag_.begin(), h_mag_.end(), 0.f);
    std::vector<size_t> all_bins;
    const std::vector<size_t>* bins = &target_bins_;
    if (target_bins_.empty()) {
        // No run table to work from (an estimator built from empty index
        // arrays): fall back to the whole FFT so the call still does
        // something sane rather than silently leaving a zero channel.
        all_bins.resize(fft_size_);
        std::iota(all_bins.begin(), all_bins.end(), size_t(0));
        bins = &all_bins;
    }
    const LongPreambleStats st =
        combineLongPreambleK(h, *bins, h_est_, nullptr);
    for (size_t i : *bins) h_mag_[i] = std::abs(h_est_[i]);
    seedPilotState();

    // Initial SNR and noise. The variance is normalised by the bins that
    // CONTRIBUTED, not by the FFT size — dividing by N under-estimated the
    // noise by N/n_active (10x at a 4.8 kHz bandwidth on a 256-point FFT).
    // The preamble carriers' noise and SNR, in the data carriers' units.
    if (st.has_noise) seedNoise(st.noise_var * noise_scale, st.snr_db - 10.f * std::log10(noise_scale));
}

void MMSEChannelEstimator::seed(const ComplexBuf& h, float noise, float snr_db) {
    if (h.size() < fft_size_) return;
    for (size_t i = 0; i < fft_size_; ++i) { h_est_[i] = h[i]; h_mag_[i] = std::abs(h[i]); }
    seedPilotState();
    seedNoise(noise, snr_db);
}

void MMSEChannelEstimator::seedPilotState() {
    // Seed the pilot state from the start's estimate: the raw absolute one and
    // the delay-removed residual the Wiener filter interpolates.
    const double two_pi = 2.0 * M_PI;
    const double a1 = (fft_size_ > 0)
        ? two_pi * static_cast<double>(common_delay_) / static_cast<double>(fft_size_)
        : 0.0;
    for (size_t k = 0; k < pf_pos_.size(); ++k) {
        const size_t i = pf_pos_[k];
        h_ls_pilot_raw_[i] = h_est_[pilot_idx_[i]];
        const double a = a1 * static_cast<double>(pf_freq_[k]);
        h_res_pilot_[i] = h_est_[pilot_idx_[i]] *
            ComplexSample(static_cast<float>(std::cos(a)),
                          static_cast<float>(std::sin(a)));
    }
    smooth_delay_ = common_delay_;
    res_seeded_ = true;
    res_prev_valid_ = false;   // the next data symbol starts a new difference chain
    rot_skip_ = true;          // and its phase step is measured against the preamble, not the symbol before
    // The preamble's delay-removed estimate is also the reference the first
    // data symbol's common-phase step is measured against.
    if (res_raw_.size() != pilot_idx_.size())
        res_raw_.assign(pilot_idx_.size(), ComplexSample(0.f, 0.f));
    for (size_t k = 0; k < pf_pos_.size(); ++k)
        res_raw_[pf_pos_[k]] = h_res_pilot_[pf_pos_[k]];
    res_raw_valid_ = true;
    mo_have_ = 0;              // no step is read across the preamble
}

void MMSEChannelEstimator::seedNoise(float noise, float snr_db) {
    snr_db_ = snr_db;
    noise_var_ = noise;
    noise_accum_ = noise_var_;
    // Tune the Wiener weights to the SNR measured at the start instead
    // of waiting for the slow in-burst adaptation in update() (64
    // symbols): a burst shorter than that, or the first 64 symbols of any
    // burst, would otherwise be interpolated with the configured prior
    // (20 dB), which over-smooths a high-SNR link (measured: a -6 dB echo
    // at 4 samples, FFT 256, noiseless, capped at -28.8 dB EVM).
    const float want = clampWienerSnrDb(snr_db_);
    if (profile_on_ || profile_new_ || std::abs(want - active_snr_db_) >= 1.f) {
        active_snr_db_ = want;
        computeWienerWeights();
    }
}

void MMSEChannelEstimator::reset() {
    pilot_rel_.clear();
    pilot_say_.clear();
    std::fill(h_est_.begin(), h_est_.end(), ComplexSample(1.f, 0.f));
    std::fill(h_mag_.begin(), h_mag_.end(), 1.f);
    std::fill(h_res_pilot_.begin(), h_res_pilot_.end(), ComplexSample(1.f, 0.f));
    std::fill(h_ls_pilot_raw_.begin(), h_ls_pilot_raw_.end(),
              ComplexSample(1.f, 0.f));
    res_seeded_ = false;
    res_prev_valid_ = false;
    res_raw_valid_ = false;
    restart_ = false;
    forgetRotation();
    forgetMotion();
    clearDelayProfile();
    joined_ = true;
    common_delay_ = 0.f;
    smooth_delay_ = 0.f;
    delay_rate_ = 0.f;
    noise_var_ = 0.1f;
    snr_db_ = 0.f;
    noise_accum_ = 0.f;

    // Return the Wiener regularization to the configured baseline on a fresh
    // acquisition; the next preamble retunes it to the measured SNR
    // (initFromPreamble), and update() keeps tracking it in the burst.
    weight_adapt_ctr_ = 0;
    const float base = clampWienerSnrDb(cfg_.pilot_snr_db);
    if (active_snr_db_ != base || profile_new_) {
        active_snr_db_ = base;
        computeWienerWeights();
    }
}

} // namespace gw
