/**
 * @file ofdm.cpp
 * @brief OFDM Modulator / Demodulator / Synchronizer implementation
 *
 * KEY DESIGN DECISIONS (fixing v1 bugs):
 *
 * 1. FREQUENCY-DOMAIN PREAMBLE:
 *    The preamble is defined as known symbols in the frequency domain — a
 *    constant-amplitude Zadoff-Chu (CAZAC) sequence on the long preamble's
 *    active subcarriers (BPSK on the short preamble).
 *    TX: IFFT → add CP → transmit.
 *    RX: remove CP → FFT → divide by known freq symbols → channel estimate.
 *    This avoids the v1 bug where time-domain preamble was divided against
 *    frequency-domain FFT output. ZC's |X[k]|=1 keeps the Y/X channel-estimate
 *    divides well-conditioned and gives the time-domain long preamble a sharp
 *    autocorrelation peak for fine timing acquisition.
 *
 * 2. SINGLE ALLOCATION FUNCTION:
 *    computeAllocation() is the sole source of truth for which FFT bins
 *    are data vs pilot vs guard vs DC-null. Both TX and RX call it with
 *    the same OFDMParams.
 *
 * 3. COMPLEX BASEBAND ONLY:
 *    No legacy real-only paths. Everything is ComplexBuf.
 */

#include "ofdm.hpp"
#include "papr_reducer.hpp"
#include "zadoff_chu.hpp"
#include <cmath>
#include <algorithm>
#include <complex>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <memory>     // std::make_unique (not transitive under libc++)

namespace gw {

// =========================================================================
// PRNG for deterministic pilot/preamble sequences (must match TX & RX)
// =========================================================================

namespace {

constexpr uint32_t PILOT_SEED    = 0xABCDEF01u;
// PREAMBLE_SEED retired: the long preamble's active-bin values are now a
// Zadoff-Chu (CAZAC) sequence (see generatePreambleFreqDomain), not LCG-BPSK.
constexpr uint32_t SHORT_SEED    = 0x87654321u;

// LCG: same as glibc
inline uint32_t lcg(uint32_t s) { return s * 1103515245u + 12345u; }

// Generate a BPSK value from PRNG state
inline ComplexSample bpsk_from_seed(uint32_t seed, float amp) {
    float sign = (seed & 0x80000000u) ? 1.0f : -1.0f;
    return ComplexSample(sign * amp, 0.0f);
}

} // anonymous

// =========================================================================
// Subcarrier Allocation (SINGLE SOURCE OF TRUTH)
// =========================================================================

SubcarrierAllocation computeAllocation(const OFDMParams& p) {
    // pilot_spacing == 1 makes EVERY active carrier a pilot: dataCount() comes
    // out 0 and the modulator's (n + data_per_sym - 1) / data_per_sym divides
    // by zero, which is an integer-divide fault no catch block can intercept.
    // Reject it here, at the single source of truth, so no caller — config
    // file, preset, or test — can construct that allocation.
    if (p.pilot_spacing < 2) {
        throw std::invalid_argument(
            "OFDM pilot_spacing must be at least 2 "
            "(1 makes every active carrier a pilot and leaves no data)");
    }

    SubcarrierAllocation a;
    const size_t N = p.fft_size;

    a.guard_left  = p.guardLeft();
    a.guard_right = p.guardRight();

    // The logical carrier index walks the OCCUPIED BAND edge-to-edge in
    // ascending frequency, with DC at logical N/2. Its physical IFFT bin is
    //     phys = (logical + N/2) mod N
    // (FFT natural order: DC = bin 0, +f in [1, N/2), -f in (N/2, N)).
    // Guards at the logical edges therefore sit at the PHYSICAL band edges
    // (around ±Nyquist) — which is what the guard / target_bw_hz math in
    // OFDMParams promises, and what the analog passband model (TX/RX LPF
    // cutoffs at signal_bw/2, real-IF up/downconversion at a center
    // frequency) requires.
    //
    // Previously the logical index was used as the physical bin DIRECTLY,
    // which inverted the layout: the guard hole sat uselessly around DC and
    // the active carriers ran out to ±Nyquist, so every passband path (HW
    // audio, vcable, the CLI's internal real-IF loopback) clipped most of the
    // signal in the LPFs and nothing decoded. The complex-baseband loopback is
    // bin-exact regardless of layout, which is why the GUI and the test suite
    // never noticed. This mapping also makes dc_null real: bin 0 (the
    // downconverter's DC/carrier-leak bin) actually carries no data or pilot.
    //
    // The consequence the rest of the receiver has to respect is that the
    // active carriers are then TWO contiguous runs — bins [gl+N/2, N) and
    // [1, N-gr-N/2) — with the DC null and the FFT wrap between them.
    // activeCarrierRuns() (types.hpp) is the single definition of that split.
    a.runs = activeCarrierRuns(p);
    a.run_of_bin.assign(N, -1);

    const float pilot_amp = std::pow(10.0f, p.pilot_boost_db / 20.0f);
    uint32_t seed = PILOT_SEED;

    // Pilot values are tied to their bins; build (bin, value) pairs walking
    // the runs in ASCENDING-FREQUENCY order (so the LCG sequence stays
    // deterministic and TX/RX agree), then sort by physical bin so downstream
    // consumers that assume ascending indices (the PAPR carve's "sorted
    // ascending" invariant, the passband allocation contract test) keep
    // working. pilot_order maps frequency order back onto that sorted array.
    std::vector<std::pair<size_t, ComplexSample>> pilots_by_freq;
    std::vector<size_t> off;
    for (size_t r = 0; r < a.runs.size(); ++r) {
        CarrierRun& run = a.runs[r];
        runPilotOffsets(run.count, p.pilot_spacing, off);
        run.pilot_begin = pilots_by_freq.size();
        run.pilot_count = off.size();

        size_t oi = 0;
        for (size_t j = 0; j < run.count; ++j) {
            const size_t bin = run.first_bin + j;
            a.run_of_bin[bin] = static_cast<int32_t>(r);
            if (oi < off.size() && off[oi] == j) {
                seed = lcg(seed);
                pilots_by_freq.emplace_back(bin, bpsk_from_seed(seed, pilot_amp));
                ++oi;
            } else {
                a.data_indices.push_back(bin);
            }
        }
    }
    std::sort(a.data_indices.begin(), a.data_indices.end());

    const size_t np = pilots_by_freq.size();
    std::vector<std::pair<size_t, size_t>> by_bin;  // (bin, frequency-order index)
    by_bin.reserve(np);
    for (size_t k = 0; k < np; ++k)
        by_bin.emplace_back(pilots_by_freq[k].first, k);
    std::sort(by_bin.begin(), by_bin.end(),
              [](const std::pair<size_t, size_t>& x,
                 const std::pair<size_t, size_t>& y) {
                  return x.first < y.first;
              });
    a.pilot_indices.resize(np);
    a.pilot_values.resize(np);
    a.pilot_order.resize(np);
    for (size_t i = 0; i < np; ++i) {
        const size_t k = by_bin[i].second;
        a.pilot_indices[i] = by_bin[i].first;
        a.pilot_values[i]  = pilots_by_freq[k].second;
        a.pilot_order[k]   = i;
    }

    // PAPR tone reservation: carve uniformly-spaced DATA carriers out of the
    // data allocation into dedicated reserved (peak-reduction) tones. Done HERE
    // -- the single source of truth -- so TX and RX agree and neither maps nor
    // demaps data on reserved bins. Off (no carve) when papr_reserve_fraction
    // is 0, so the default allocation is byte-identical to before.
    if (p.papr_reserve_fraction > 0.f && a.data_indices.size() >= 2) {
        size_t total_active = a.data_indices.size() + a.pilot_indices.size();
        size_t n_reserve = static_cast<size_t>(std::ceil(
            p.papr_reserve_fraction * static_cast<float>(total_active)));
        n_reserve = std::min(n_reserve, a.data_indices.size() / 2);
        if (n_reserve == 0) n_reserve = 1;

        std::vector<bool> is_res(a.data_indices.size(), false);
        float step = static_cast<float>(a.data_indices.size()) /
                     static_cast<float>(n_reserve);
        for (size_t i = 0; i < n_reserve; ++i) {
            size_t di = static_cast<size_t>(static_cast<float>(i) * step + 0.5f);
            if (di >= a.data_indices.size()) di = a.data_indices.size() - 1;
            is_res[di] = true;
        }
        std::vector<size_t> keep;
        keep.reserve(a.data_indices.size());
        for (size_t di = 0; di < a.data_indices.size(); ++di) {
            if (is_res[di]) a.reserved_indices.push_back(a.data_indices[di]);
            else            keep.push_back(a.data_indices[di]);
        }
        a.data_indices.swap(keep);   // reserved/data both remain sorted ascending
    }

    return a;
}

// =========================================================================
// Preamble Generation — FREQUENCY DOMAIN FIRST
// =========================================================================

ComplexBuf generatePreambleFreqDomain(const OFDMParams& p) {
    // Known CAZAC (Zadoff-Chu) symbols on ALL active subcarriers (data + pilot
    // positions). ZC is constant-amplitude (|X[k]|=1) so channel estimation
    // (Y/X divides) and the long-preamble CFO estimator stay valid, while its
    // near-ideal periodic autocorrelation gives the time-domain long preamble a
    // sharp correlation peak for honest fineSync acquisition. TX generation and
    // RX reference both come from THIS function, so they stay bit-identical.
    ComplexBuf freq(p.fft_size, ComplexSample(0.f, 0.f));

    const size_t N     = p.fft_size;
    const size_t start = p.guardLeft();
    const size_t end   = N - p.guardRight();

    // Same logical→physical bin mapping as computeAllocation (band centered
    // on DC, guards at the physical band edges) so the preamble occupies
    // EXACTLY the band the data does and survives the same LPFs.
    auto physBin = [N](size_t logical) { return (logical + N / 2) % N; };

    // Count active bins (DC nulled when requested) so the ZC length matches
    // the number of bins we actually populate.
    size_t n_active = 0;
    for (size_t i = start; i < end; ++i) {
        if (p.dc_null && physBin(i) == 0) continue;
        ++n_active;
    }
    if (n_active == 0) return freq;

    // One length-n_active ZC sequence, optimal root (coprime to length, near
    // n_active/2 → best off-peak autocorrelation suppression). Mapped in
    // ascending-frequency (logical) order onto the active bins, so the ZC
    // phase ramp stays contiguous along the occupied band.
    const ComplexBuf zc = zadoffChu(n_active, zadoffChuOptimalRoot(n_active));

    size_t k = 0;
    for (size_t i = start; i < end; ++i) {
        const size_t phys = physBin(i);
        if (p.dc_null && phys == 0) continue;
        freq[phys] = zc[k++];
    }

    return freq;
}

ComplexBuf generatePreambleTimeDomain(const OFDMParams& p,
                                      size_t short_reps,
                                      size_t long_syms,
                                      FFTEngine& fft) {
    ComplexBuf preamble;

    const size_t N  = p.fft_size;
    const size_t cp = p.cpLength();

    // --- Short preamble: repeated short sequence for AGC/detection ---
    // Use every 4th subcarrier → time domain repeats with period N/4.
    // OFDMSynchronizer::detectShortPreamble() delay-and-correlates at that
    // period to acquire the burst.
    {
        ComplexBuf short_freq(N, ComplexSample(0.f, 0.f));
        const size_t start = p.guardLeft();
        const size_t end   = N - p.guardRight();
        uint32_t seed = SHORT_SEED;
        // Same logical→physical mapping as computeAllocation: the comb
        // lives inside the occupied band (centered on DC), not out to
        // ±Nyquist, so AGC/detection sees the band the data will use.
        for (size_t i = start; i < end; i += 4) {
            const size_t phys = (i + N / 2) % N;
            if (p.dc_null && phys == 0) continue;
            seed = lcg(seed);
            float sign = (seed & 0x80000000u) ? 1.0f : -1.0f;
            short_freq[phys] = ComplexSample(sign * 1.5f, 0.0f);
        }

        ComplexBuf short_td;
        fft.inverse(short_freq, short_td);

        // Extract one period (N/4 samples) and repeat
        size_t period = N / 4;
        for (size_t rep = 0; rep < short_reps; ++rep) {
            for (size_t i = 0; i < period; ++i) {
                preamble.push_back(short_td[i]);
            }
        }
    }

    // --- Long preamble: full OFDM symbols for channel estimation ---
    {
        ComplexBuf long_freq = generatePreambleFreqDomain(p);

        ComplexBuf long_td;
        fft.inverse(long_freq, long_td);

        for (size_t s = 0; s < long_syms; ++s) {
            // Add cyclic prefix (last cp samples of symbol)
            for (size_t i = N - cp; i < N; ++i)
                preamble.push_back(long_td[i]);
            // Full symbol
            preamble.insert(preamble.end(), long_td.begin(), long_td.end());
        }
    }

    return preamble;
}

ComplexBuf generatePreambleTimeDomain(const OFDMParams& p,
                                      size_t short_reps,
                                      size_t long_syms) {
    FFTEngine fft(p.fft_size);
    return generatePreambleTimeDomain(p, short_reps, long_syms, fft);
}

// =========================================================================
// OFDMModulator
// =========================================================================

OFDMModulator::OFDMModulator(const OFDMParams& params)
    : p_(params), sym_counter_(0)
{
    if (!FFTEngine::isValidSize(p_.fft_size)) {
        throw std::invalid_argument("FFT size must be power of 2, >= 4");
    }

    alloc_  = computeAllocation(p_);
    fft_    = std::make_unique<FFTEngine>(p_.fft_size);
    mapper_ = std::make_unique<SymbolMapper>(p_.modulation);

    freq_buf_.resize(p_.fft_size);
    time_buf_.resize(p_.fft_size);

    // CP windowing (WOLA) — overlap length W = taper% of the CP. The rise is
    // a raised cosine from 0; the fall applied to the previous symbol's
    // postfix is its complement 1 - rise, so the overlapped pair always sums
    // to unit weight. A W-sample transition only shapes the spectrum above
    // about fs/W, so W <= 2 suppresses nothing below Nyquist; all it does is
    // cross-fade the constant pilot tones between the two symbols' CP phases,
    // an amplitude dip at every boundary (measured +0.9 dB WORSE out of band
    // than no taper at FFT 256, 64-seed mean). Such tapers are treated as off.
    const size_t cp = p_.cpLength();
    float taper_pct = p_.cp_window_taper_pct;
    if (!(taper_pct > 0.f)) taper_pct = 0.f;      // also catches NaN
    if (taper_pct > 25.f)   taper_pct = 25.f;
    size_t W = static_cast<size_t>(static_cast<float>(cp) *
                                   (taper_pct / 100.f) + 0.5f);
    if (W > cp) W = cp;
    if (W >= 3) {
        w_rise_.resize(W);
        const double invW = 1.0 / static_cast<double>(W);
        for (size_t k = 0; k < W; ++k)
            w_rise_[k] = static_cast<float>(
                0.5 * (1.0 - std::cos(M_PI * static_cast<double>(k) * invW)));
        wola_tail_.assign(W, ComplexSample(0.f, 0.f));
    }
}

OFDMModulator::~OFDMModulator() = default;

void OFDMModulator::applyWolaHead(ComplexBuf& blk, size_t base) {
    const size_t W = w_rise_.size();
    if (W == 0 || base + W > blk.size()) return;
    for (size_t k = 0; k < W; ++k) {
        blk[base + k] *= w_rise_[k];
        if (wola_pending_) blk[base + k] += wola_tail_[k];
    }
    wola_pending_ = false;
}

void OFDMModulator::storeWolaTail(const ComplexSample* body_start) {
    const size_t W = w_rise_.size();
    if (W == 0) return;
    // The symbol body is one period of a cyclic signal, so the samples that
    // would follow it are body[0], body[1], ... — the postfix.
    for (size_t k = 0; k < W; ++k)
        wola_tail_[k] = body_start[k] * (1.f - w_rise_[k]);
    wola_pending_ = true;
}

size_t OFDMModulator::modulateSymbols(const ComplexSample* syms, size_t n,
                                       ComplexBuf& out) {
    const size_t data_per_sym = alloc_.dataCount();
    // Defensive: computeAllocation rejects pilot_spacing < 2, but an
    // allocation whose runs are all one or two carriers long still has no data
    // subcarriers, and the ceiling-divide below would fault on it.
    if (data_per_sym == 0) { out.clear(); return 0; }
    const size_t num_ofdm = (n + data_per_sym - 1) / data_per_sym;
    const size_t sym_len  = p_.symbolLength();
    const size_t cp       = p_.cpLength();

    // CP windowing is weighted overlap-add (see the header): the taper lives
    // entirely in the first W CP samples, where this symbol's rise overlaps
    // the previous symbol's fading cyclic postfix. The earlier in-place
    // scheme also faded the last W BODY samples to zero, which (a) put the
    // taper inside the receiver's FFT window, i.e. inter-carrier interference
    // no per-bin equaliser can undo, and (b) dipped every symbol boundary to
    // zero — an amplitude modulation at the symbol rate that splattered more
    // than a narrow taper removed (6 % and 12 % measured 1.0 and 0.3 dB WORSE
    // out of band than no taper at FFT 256). Output length is unchanged.
    const bool windowing = !w_rise_.empty();

    out.clear();
    out.reserve(num_ofdm * sym_len);

    size_t sym_off = 0;

    for (size_t oi = 0; oi < num_ofdm; ++oi) {
        // Clear frequency domain
        std::fill(freq_buf_.begin(), freq_buf_.end(), ComplexSample(0.f, 0.f));

        // Insert data symbols
        for (size_t i = 0; i < data_per_sym && sym_off < n; ++i) {
            freq_buf_[alloc_.data_indices[i]] = syms[sym_off++];
        }

        // Insert pilots (fixed BPSK, no per-symbol rotation)
        for (size_t i = 0; i < alloc_.pilotCount(); ++i) {
            freq_buf_[alloc_.pilot_indices[i]] = alloc_.pilot_values[i];
        }

        // PAPR reduction via tone reservation (modifies only reserved bins)
        if (papr_) {
            papr_->reduce(freq_buf_, *fft_);
        }

        // IFFT → time domain
        fft_->inverse(freq_buf_, time_buf_);

        // Add cyclic prefix + symbol
        size_t base = out.size();
        out.resize(base + sym_len);
        // CP: copy last cp samples
        std::copy(time_buf_.end() - static_cast<ptrdiff_t>(cp),
                  time_buf_.end(),
                  out.begin() + static_cast<ptrdiff_t>(base));
        // Symbol body
        std::copy(time_buf_.begin(), time_buf_.end(),
                  out.begin() + static_cast<ptrdiff_t>(base + cp));

        // WOLA: rise over the first W CP samples plus the previous symbol's
        // faded postfix; then hold this symbol's own postfix for the next.
        if (windowing) {
            applyWolaHead(out, base);
            storeWolaTail(time_buf_.data());
        }

        ++sym_counter_;
    }

    return out.size();
}

size_t OFDMModulator::modulateBits(const uint8_t* bits, size_t num_bits,
                                    ComplexBuf& out) {
    ComplexBuf symbols;
    mapper_->mapBytes(bits, num_bits, symbols);
    return modulateSymbols(symbols.data(), symbols.size(), out);
}

ComplexBuf OFDMModulator::generatePreamble() {
    // Reuse the modulator's own engine: this runs on the real-time TX tick
    // every preamble_interval_ frames, and under the FFTW backend constructing
    // engines here was a plan-building stall of tens to hundreds of ms.
    ComplexBuf pre = generatePreambleTimeDomain(p_, 10, 2, *fft_);
    if (!w_rise_.empty() && pre.size() >= p_.fft_size + w_rise_.size()) {
        // Same overlap-add as a data symbol: the preamble rises out of the
        // previous symbol's postfix, and its last long symbol (one period of
        // a cyclic body, the final fft_size samples) leaves its own postfix
        // for the symbol that follows.
        applyWolaHead(pre, 0);
        storeWolaTail(pre.data() + (pre.size() - p_.fft_size));
    }
    return pre;
}

void OFDMModulator::reset() {
    sym_counter_ = 0;
    wola_pending_ = false;
}

// =========================================================================
// OFDMDemodulator
// =========================================================================

OFDMDemodulator::OFDMDemodulator(const OFDMParams& params)
    : p_(params), snr_db_(0.f), noise_var_(0.1f)
{
    alloc_ = computeAllocation(p_);
    fft_   = std::make_unique<FFTEngine>(p_.fft_size);
    mapper_ = std::make_unique<SymbolMapper>(p_.modulation);

    // Frequency-domain preamble reference (for channel estimation)
    preamble_freq_ref_ = generatePreambleFreqDomain(p_);

    fft_in_.resize(p_.fft_size);
    fft_out_.resize(p_.fft_size);
    ch_est_.resize(p_.fft_size, ComplexSample(1.f, 0.f));
    ch_mag_.resize(p_.fft_size, 1.f);
    noise_bin_.assign(p_.fft_size, 0.f);
    dd_persist_.resize(p_.fft_size, ComplexSample(1.f, 0.f));
    dd_conf_.resize(p_.fft_size, 0.f);
    pilot_ls_prev_.assign(alloc_.pilotCount(), ComplexSample(1.f, 0.f));

    // Pilots in ascending-frequency order, with run boundaries — the order
    // every frequency-direction operation below has to use.
    const size_t np = alloc_.pilotCount();
    pf_pos_.resize(np);
    pf_bin_.resize(np);
    pf_freq_.resize(np);
    pf_run_end_.clear();
    pf_run_end_.reserve(alloc_.runs.size());
    size_t k = 0;
    for (const CarrierRun& run : alloc_.runs) {
        for (size_t j = 0; j < run.pilot_count && k < np; ++j, ++k) {
            const size_t pos = alloc_.pilot_order[run.pilot_begin + j];
            pf_pos_[k]  = pos;
            pf_bin_[k]  = alloc_.pilot_indices[pos];
            pf_freq_[k] = signedSubcarrier(pf_bin_[k], p_.fft_size);
        }
        pf_run_end_.push_back(k);
    }
}

OFDMDemodulator::~OFDMDemodulator() = default;

bool OFDMDemodulator::processPreamble(const ComplexBuf& long_sym_samples,
                                      PreambleUse use) {
    const size_t sym_len = p_.symbolLength();
    const size_t cp      = p_.cpLength();
    const size_t N       = p_.fft_size;
    const bool   refresh = (use == PreambleUse::Refresh);

    if (long_sym_samples.size() < 2 * sym_len) return false;

    // ---- Fractional CFO estimate (Moose) ----------------------------------
    // The two long preamble symbols are identical and sym_len samples apart.
    // With a carrier offset f, corresponding samples differ only by the
    // rotation e^{j·2π·f·sym_len/fs}, so the phase of their cross-correlation
    // IS the offset. Unambiguous over |f| < fs/(2·sym_len) (~83 Hz at
    // 48 kHz / N=256). This is the offset the engine previously discarded.
    {
        ComplexSample corr(0.f, 0.f);
        for (size_t i = 0; i < N; ++i) {
            corr += std::conj(long_sym_samples[cp + i]) *
                    long_sym_samples[sym_len + cp + i];
        }
        // arg(corr) = f·sym_len (rad) → per-sample offset = arg / sym_len.
        // The measurement is modulo 2π/sym_len rad/sample (N/sym_len
        // subcarriers).
        float cfo = (std::norm(corr) > 0.f)
            ? std::arg(corr) / static_cast<float>(sym_len) : 0.f;

        if (refresh && phase_tracker_) {
            // A periodic preamble inside a lock, with the phase PLL running:
            // keep the derotation. The PLL's frequency integrator holds the
            // residual it has learned RELATIVE to it; swapping in a fresh
            // two-symbol measurement would leave that integrator wrong by the
            // difference, and restarting it on every refresh (as this path
            // used to) threw the learned offset away every preamble interval.
            cfo = cfo_rad_per_sample_;
        } else {
            if (refresh) {
                // Refresh without a PLL: the measurement is the only frequency
                // tracking there is, so take it — as the alias nearest the
                // running estimate, so an offset drifting across the edge of
                // the unambiguous range is followed instead of wrapped.
                const float period = 6.283185307179586f / static_cast<float>(sym_len);
                cfo += period * std::round((cfo_rad_per_sample_ - cfo) / period);
            }
            // Dead-zone: below ~1% of the subcarrier spacing the estimate is
            // dominated by noise (a few tenths of a Hz at typical SNR), and
            // the per-symbol pilot tracker already absorbs that much.
            // "Correcting" it would only inject jitter, so snap it to zero —
            // which also keeps a genuinely CFO-free stream byte-for-byte
            // unchanged.
            const float eps_norm = std::fabs(cfo) * static_cast<float>(N) /
                                   6.283185307179586f;
            if (eps_norm < 0.008f) cfo = 0.f;
        }
        cfo_rad_per_sample_ = cfo;
    }

    // Derotation referenced to long_sym_samples[0]. The payload stream
    // continues the SAME NCO from sample index 2·sym_len (rx_sample_pos_,
    // set below), so the channel estimate and the data live in one CFO-free
    // frame and the pilot IIR no longer chases a spinning phase.
    auto derot = [&](size_t k) -> ComplexSample {
        if (cfo_rad_per_sample_ == 0.f) return ComplexSample(1.f, 0.f);
        double ph = std::fmod(-static_cast<double>(cfo_rad_per_sample_) *
                              static_cast<double>(k), 2.0 * M_PI);
        return ComplexSample(static_cast<float>(std::cos(ph)),
                             static_cast<float>(std::sin(ph)));
    };

    // Process two long preamble symbols for averaged channel estimate
    ComplexBuf h1(N), h2(N);

    // First long symbol: strip CP + derotate, FFT, divide by known freq ref
    for (size_t i = 0; i < N; ++i)
        fft_in_[i] = long_sym_samples[cp + i] * derot(cp + i);

    // Integer-CFO diagnostic (off unless enableIntegerCFO()): the bin shift
    // of the derotated first long symbol against the reference. Reported,
    // never applied — see enableIntegerCFO() for why it cannot be trusted as
    // a correction with this preamble.
    if (int_cfo_) {
        last_int_cfo_ = int_cfo_->estimate(fft_in_);
    }

    fft_->forward(fft_in_, fft_out_);

    for (size_t i = 0; i < N; ++i) {
        if (std::abs(preamble_freq_ref_[i]) > 1e-6f) {
            h1[i] = fft_out_[i] / preamble_freq_ref_[i];
        } else {
            h1[i] = ComplexSample(0.f, 0.f); // guard/DC — no estimate
        }
    }

    // Second long symbol: strip CP + derotate (continuing the same NCO)
    for (size_t i = 0; i < N; ++i)
        fft_in_[i] = long_sym_samples[sym_len + cp + i] * derot(sym_len + cp + i);
    fft_->forward(fft_in_, fft_out_);

    for (size_t i = 0; i < N; ++i) {
        if (std::abs(preamble_freq_ref_[i]) > 1e-6f) {
            h2[i] = fft_out_[i] / preamble_freq_ref_[i];
        } else {
            h2[i] = ComplexSample(0.f, 0.f);
        }
    }

    // Combine the two symbols over the bins that carry a preamble reference.
    // They are identical and |X|=1 on every active bin, so once the receive
    // AGC's gain step between them is fitted out (combineLongPreamble), the
    // aligned |h1/r - h2|²/2 is an unbiased per-bin estimate of the noise
    // variance there and the aligned average is the channel estimate. Without
    // the alignment a 0.5 dB AGC step alone read as noise and capped the SNR
    // estimate near 28 dB on a clean channel.
    std::vector<size_t> active_bins;
    active_bins.reserve(N);
    for (size_t i = 0; i < N; ++i)
        if (std::abs(preamble_freq_ref_[i]) > 1e-6f) active_bins.push_back(i);
    std::vector<float> nraw(N, 0.f);
    std::fill(ch_est_.begin(), ch_est_.end(), ComplexSample(0.f, 0.f));
    const LongPreambleStats pst =
        combineLongPreamble(h1, h2, active_bins, ch_est_, &nraw);
    for (size_t i = 0; i < N; ++i) ch_mag_[i] = std::abs(ch_est_[i]);
    const size_t n_active = pst.n_bins;

    // Per-carrier noise variance, smoothed along frequency INSIDE each run.
    // One difference is a 2-degree-of-freedom estimate (100 % relative spread),
    // so a raw per-bin value is unusable; a short moving average across
    // neighbouring carriers of the SAME run trades frequency resolution the
    // noise density does not need for the variance reduction the LLR weights
    // do. Smoothing across a run boundary would mix the two band edges, which
    // are the furthest apart in frequency of any pair of active carriers.
    std::fill(noise_bin_.begin(), noise_bin_.end(), 0.f);
    noise_bin_mean_ = 0.f;
    if (n_active > 0) {
        constexpr size_t SMOOTH_HALF = 4;      // 9-tap box within the run
        for (const CarrierRun& run : alloc_.runs) {
            for (size_t j = 0; j < run.count; ++j) {
                const size_t lo = (j > SMOOTH_HALF) ? j - SMOOTH_HALF : 0;
                const size_t hi = std::min(j + SMOOTH_HALF + 1, run.count);
                float acc = 0.f;
                for (size_t m = lo; m < hi; ++m) acc += nraw[run.first_bin + m];
                noise_bin_[run.first_bin + j] =
                    acc / static_cast<float>(hi - lo);
            }
        }
        noise_bin_mean_ = pst.noise_var;
    }

    // Seed the per-symbol pilot IIR from the preamble estimate, ALWAYS. The
    // preamble is measured on every active carrier from two full training
    // symbols; the per-symbol pilot LS is a sparser, noisier view of the same
    // channel. Starting the IIR at (1,0) discarded the better estimate and
    // spent several symbols crawling back to it — measured as the first data
    // symbol after every preamble coming out about 32 % high in amplitude at
    // roughly -10 dB EVM. On a static channel the pilot LS equals the preamble
    // estimate at the pilot bins, so a seeded IIR reproduces the preamble
    // estimate exactly and the blend costs nothing.
    // (This also absorbs the constant carrier phase left over when fractional
    // CFO correction is active and referenced to the long-preamble start.)
    if (pilot_ls_prev_.size() != alloc_.pilotCount())
        pilot_ls_prev_.assign(alloc_.pilotCount(), ComplexSample(1.f, 0.f));
    for (size_t i = 0; i < alloc_.pilotCount(); ++i)
        pilot_ls_prev_[i] = ch_est_[alloc_.pilot_indices[i]];

    if (pst.has_noise) {
        snr_db_ = pst.snr_db;
        // Divide by the number of bins that CONTRIBUTED, not by the FFT size.
        // The accumulator only ever sees active bins — guards and the DC null
        // have no preamble reference and are skipped — so normalising by N
        // under-estimated the noise by N/n_active, which is 10x at a 4.8 kHz
        // bandwidth on a 256-point FFT. Every LLR came out that much too
        // confident, railing the demapper's ±20 clamp and costing 1-3 dB of
        // waterfall, and the derived EVM display read sqrt(N/n_active) low.
        noise_var_ = pst.noise_var;
    }

    // Window delay for THIS channel estimate, from the preamble's full-band
    // impulse response (unambiguous over N). A new acquisition searches every
    // position a receiver may open the window at; a refresh searches around
    // where tracking has the window now, which is where the lock put it.
    {
        int lo = 0, hi = 0;
        windowSearchRange(/*acquire=*/!refresh, lo, hi);
        window_delay_ = acquireWindowOffset(lo, hi);
    }
    window_ref_     = window_delay_;
    window_track_   = window_delay_;
    applied_timing_ = 0;

    // Pilot interpolator for the linear (non-Wiener) path, chosen on this
    // preamble's own full-band estimate unless one is forced.
    cubic_interp_ = (pilot_interp_mode_ == PilotInterpolation::Auto)
        ? chooseInterpolator(window_delay_)
        : (pilot_interp_mode_ == PilotInterpolation::Cubic);

    if (!refresh) {
        // A new acquisition invalidates every loop that carries state across
        // symbols: a phase integrator wound up on the previous burst survives
        // re-acquisition and pulls the constellation apart from symbol 0.
        timing_accum_   = 0.f;
        timing_pending_ = 0;
        if (phase_tracker_) phase_tracker_->reset();
        if (sro_) sro_->reset();
    } else {
        // A refresh inside a lock the link never lost keeps what the loops
        // have LEARNED — the PLL's frequency, the measured clock rate, the
        // fine-timing loop's fraction and any correction still queued — and
        // re-anchors only what the new channel estimate replaces: the PLL
        // phase (the estimate now carries the carrier phase) and the rate
        // differentiator's previous position (the preamble and PLS lie
        // between the last data symbol and the next one, so the next
        // difference would span several symbols).
        if (phase_tracker_) phase_tracker_->resetPhase();
        if (sro_) sro_->restartRate();
    }
    if (sro_) sro_->setWindowOffset(windowOffsetSamples(), N);

    // Seed the persistent decision-directed accumulator from the (clean,
    // CFO-corrected) preamble channel estimate so it starts coherent and in the
    // same frame as the data that follows. Confidence resets to 0 so the first
    // data symbols lean on the pilot estimate until the DD accumulator has seen
    // enough consistent decisions to be trusted. Inert unless persistent_dd_.
    if (persistent_dd_) {
        if (dd_persist_.size() != N) dd_persist_.assign(N, ComplexSample(1.f, 0.f));
        if (dd_conf_.size()    != N) dd_conf_.assign(N, 0.f);
        for (size_t i = 0; i < N; ++i) {
            dd_persist_[i] = ch_est_[i];
            dd_conf_[i]    = 0.f;
        }
        dd_seeded_ = true;
    }

    // Initialize MMSE estimator from preamble if enabled. It needs the same
    // window position the linear path uses, so its delay-removed pilot state
    // starts in the same frame the payload symbols will be measured in.
    if (mmse_) {
        mmse_->setCommonDelay(window_delay_);
        mmse_->initFromPreamble(h1, h2);
        wiener_active_ = true;
        if (wiener_auto_ && alloc_.pilotCount() > 0) {
            // Score both estimators on this preamble: reconstruct the
            // full-band estimate (ch_est_, measured on every active carrier)
            // from its pilot bins alone and compare at the data carriers.
            // The reference's own noise is common to both scores.
            ComplexBuf wien, local(N, ComplexSample(0.f, 0.f));
            mmse_->interpolatePilots(wien);
            ComplexBuf pil(alloc_.pilotCount());
            for (size_t i = 0; i < alloc_.pilotCount(); ++i)
                pil[i] = ch_est_[alloc_.pilot_indices[i]];
            interpolateRuns(pil, window_delay_, cubic_interp_, local);
            double e_w = 0.0, e_l = 0.0;
            for (size_t bin : alloc_.data_indices) {
                if (bin >= N) continue;
                e_w += static_cast<double>(std::norm(wien[bin]  - ch_est_[bin]));
                e_l += static_cast<double>(std::norm(local[bin] - ch_est_[bin]));
            }
            // The local interpolator must win clearly (by 1 dB of
            // reconstruction error). In a near-tie the Wiener filter is the
            // better bet for the payload: it averages more pilots, and the
            // two-symbol preamble reference understates that advantage
            // (measured: 15 dB SNR, 4-sample echo, FFT 256 — a plain
            // comparison chose local at -15.5 dB EVM where Wiener gives
            // -16.1 dB).
            wiener_active_ = !(e_l < 0.794 * e_w);
        }
    }

    // The payload that follows starts right after the two long symbols. Keep
    // the derotation NCO continuous so the first data symbol picks up exactly
    // where the preamble left off.
    rx_sample_pos_ = 2 * sym_len;

    return true;
}

void OFDMDemodulator::stripAndDerotate(const ComplexBuf& samples) {
    const size_t sym_len = p_.symbolLength();
    const size_t cp      = p_.cpLength();
    const size_t N       = p_.fft_size;

    if (cfo_rad_per_sample_ == 0.f) {
        // No CFO estimated → plain CP strip, byte-for-byte identical to before.
        std::copy(samples.begin() + static_cast<ptrdiff_t>(cp),
                  samples.begin() + static_cast<ptrdiff_t>(cp + N),
                  fft_in_.begin());
        rx_sample_pos_ += sym_len;
        return;
    }

    // Derotate each kept sample by e^{-j·cfo·k}, where k is the ABSOLUTE sample
    // index since the preamble. Using the absolute index (rather than a
    // per-sample accumulator) keeps the payload phase-locked to the preamble's
    // channel estimate and immune to drift over long streams; fmod keeps the
    // cos/sin argument small for float accuracy.
    const double cfo = static_cast<double>(cfo_rad_per_sample_);
    for (size_t n = 0; n < N; ++n) {
        double k  = static_cast<double>(rx_sample_pos_ + cp + n);
        double ph = std::fmod(-cfo * k, 2.0 * M_PI);
        fft_in_[n] = samples[cp + n] *
            ComplexSample(static_cast<float>(std::cos(ph)),
                          static_cast<float>(std::sin(ph)));
    }
    rx_sample_pos_ += sym_len;
}

bool OFDMDemodulator::demodulate(const ComplexBuf& samples,
                                  ComplexBuf& data_symbols) {
    const size_t sym_len = p_.symbolLength();
    const size_t N       = p_.fft_size;

    if (samples.size() < sym_len) return false;

    // Strip CP + apply fractional-CFO derotation (a plain CP strip when no
    // CFO has been estimated, so a CFO-free stream is unchanged).
    stripAndDerotate(samples);

    // FFT
    fft_->forward(fft_in_, fft_out_);

    // Channel estimation: Wiener or LS + pilot interpolation (chosen per
    // preamble when MMSE is enabled, see setWienerAutoSelect()).
    if (mmse_ && wiener_active_) {
        // Measure the window position first: the Wiener filter models the
        // channel's frequency SELECTIVITY, not the steep phase ramp an FFT
        // window sitting inside the CP adds, so the ramp is divided out before
        // interpolation and put back after. The same measurement drives the
        // timing loops below.
        updatePilotLS(fft_out_);
        int lo = 0, hi = 0;
        windowSearchRange(/*acquire=*/false, lo, hi);
        window_delay_ = estimateWindowOffset(lo, hi);
        mmse_->setCommonDelay(window_delay_);
        mmse_->update(fft_out_);
        // Copy MMSE results to member state
        const auto& h = mmse_->estimate();
        const auto& m = mmse_->magnitude();
        for (size_t i = 0; i < N; ++i) {
            ch_est_[i] = h[i];
            ch_mag_[i] = m[i];
        }
        // snr_db_ / noise_var_ keep the preamble's estimate, exactly as on the
        // local path: it is unbiased (within 1 dB of the measured payload EVM
        // from 3 to 30 dB per-sample SNR) and it is what the per-carrier LLR
        // weights are built from. The Wiener filter's own in-burst estimate
        // only tunes its prior; it used to be copied here and read 4-4.5 dB
        // high, making LLRs that used noiseVariance() over-confident.
    } else {
        // LS at the pilots + delay-compensated per-run interpolation
        // (also updates window_delay_).
        estimateChannelFromPilots(fft_out_);
    }

    // Extract & equalize data subcarriers
    data_symbols.resize(alloc_.dataCount());
    for (size_t i = 0; i < alloc_.dataCount(); ++i) {
        size_t idx = alloc_.data_indices[i];
        if (ch_mag_[idx] > 1e-6f) {
            data_symbols[i] = fft_out_[idx] / ch_est_[idx];
        } else {
            data_symbols[i] = fft_out_[idx];
        }
    }

    // ---- Sync hardening: residual phase + sample-rate offset tracking ----
    if (phase_tracker_) {
        ComplexBuf eq_pilots, ref_pilots;
        eq_pilots.reserve(alloc_.pilotCount());
        ref_pilots.reserve(alloc_.pilotCount());
        for (size_t i = 0; i < alloc_.pilotCount(); ++i) {
            size_t idx = alloc_.pilot_indices[i];
            ComplexSample y = (ch_mag_[idx] > 1e-6f)
                              ? (fft_out_[idx] / ch_est_[idx])
                              : fft_out_[idx];
            eq_pilots.push_back(y);
            ref_pilots.push_back(alloc_.pilot_values[i]);
        }
        // CLOSED loop: detectResidual derotates the pilots by the correction
        // apply() is about to make, so the PLL sees its own error and drives
        // it to zero. Fed the ABSOLUTE pilot phase instead, the detector
        // output is independent of the loop output, `freq_ += Ki*err` turns
        // estimator noise into an unbounded random walk and `phase_` becomes
        // its double integral — measured as the constellation collapsing from
        // -24 dB EVM to positive dB within a few hundred symbols.
        float err = phase_tracker_->detectResidual(eq_pilots, ref_pilots);
        phase_tracker_->update(err);
        phase_tracker_->apply(data_symbols.data(), data_symbols.size());
    }

    // Fine timing / sample-rate offset. window_delay_ is measured by the
    // channel estimator every symbol (it has to be, to divide the phase ramp
    // out before interpolating); the loops below only interpret it.
    window_track_ = window_delay_ + static_cast<float>(applied_timing_);
    if (sro_) {
        // The position ERROR the SFO resampler's PI loop consumes — measured
        // against the CP-centre set point, not against zero, so the loop parks
        // the window with half a cyclic prefix of margin either way instead of
        // exactly on the symbol body where any wobble becomes ISI.
        sro_->setWindowOffset(windowOffsetSamples(), N);
        // ...and the honest clock RATE, from how the position drifts. Fed the
        // running position (corrections included) so an applied window nudge
        // does not read as a rate impulse.
        sro_->updateRate(window_track_, sym_len);
    }
    if (fine_timing_) {
        // Position loop: hold the window at the CP centre. The channel
        // estimator already divides the measured delay out, so this loop is
        // not fighting an EVM penalty — it exists to stop a slow clock offset
        // from walking the window out of the CP entirely.
        float bound = ft_cfg_.max_error;
        if (bound <= 0.f) bound = static_cast<float>(p_.cpLength());
        float meas = windowOffsetSamples();
        if (meas >  bound) meas =  bound;
        if (meas < -bound) meas = -bound;
        if (ft_cfg_.deadband > 0.f && std::fabs(meas) <= ft_cfg_.deadband) {
            // Inside the deadband another loop owns the error: drop the
            // partial accumulation so it cannot creep into a slip later, and
            // leave anything already queued as it is.
            timing_accum_ = 0.f;
        } else {
            // Subtract what is already QUEUED. The caller typically drains
            // this once per codeword, so without it the loop spends a dozen
            // symbols integrating an error that its own outstanding
            // correction is about to remove and then overshoots by that
            // dozen samples — measured as the window oscillating between 12
            // and 24 samples on a drift-free stream.
            const float residual = meas - static_cast<float>(timing_pending_);
            timing_accum_ += ft_cfg_.gain * residual;
            const int step = static_cast<int>(timing_accum_);   // truncates to zero
            if (step != 0) {
                timing_accum_ -= static_cast<float>(step);
                timing_pending_ += step;
            }
        }
    }

    return true;
}

void OFDMDemodulator::notifyWindowShift(int samples) {
    if (samples == 0) return;
    const size_t N = p_.fft_size;
    if (N == 0) return;

    // Advancing the read pointer by n samples reduces the apparent channel
    // delay by n, which multiplies H(f) by e^{+j2 pi f n / N}. Carry the pilot
    // IIR memory across the move so the next symbol's blend is between two
    // estimates in the SAME timing frame. (The MMSE path stores its pilot
    // state with the common delay already divided out, so it is invariant.)
    const double a = 2.0 * M_PI * static_cast<double>(samples) /
                     static_cast<double>(N);
    for (size_t k = 0; k < pf_pos_.size(); ++k) {
        const size_t i = pf_pos_[k];
        if (i >= pilot_ls_prev_.size()) continue;
        const double ph = a * static_cast<double>(pf_freq_[k]);
        pilot_ls_prev_[i] *= ComplexSample(static_cast<float>(std::cos(ph)),
                                           static_cast<float>(std::sin(ph)));
    }
    window_delay_   -= static_cast<float>(samples);
    applied_timing_ += samples;
    // The smoothed position (the SFO loop's input) is in the same frame.
    if (sro_) sro_->shiftWindow(static_cast<float>(samples), N);
}

int OFDMDemodulator::takeTimingCorrection() {
    const int n = timing_pending_;
    timing_pending_ = 0;
    notifyWindowShift(n);
    return n;
}

void OFDMDemodulator::enableFineTiming(const FineTimingConfig& cfg) {
    ft_cfg_ = cfg;
    if (ft_cfg_.gain <= 0.f) ft_cfg_.gain = 0.5f;
    if (!(ft_cfg_.deadband >= 0.f)) ft_cfg_.deadband = 0.f;   // negative or NaN
    fine_timing_    = true;
    timing_accum_   = 0.f;
    timing_pending_ = 0;
}

void OFDMDemodulator::disableFineTiming() {
    fine_timing_    = false;
    timing_accum_   = 0.f;
    timing_pending_ = 0;
}

void OFDMDemodulator::enableMMSE(const MMSEConfig& cfg) {
    mmse_ = std::make_unique<MMSEChannelEstimator>(
        p_.fft_size,
        alloc_.pilot_indices,
        alloc_.data_indices,
        alloc_.pilot_values,
        p_.sample_rate,
        cfg,
        alloc_.runs,        // run-aware neighbour selection
        p_.cpLength());     // automatic tau_rms = CP/4
}

void OFDMDemodulator::disableMMSE() {
    mmse_.reset();
}

void OFDMDemodulator::enableIntegerCFO(size_t max_bin_shift) {
    int_cfo_ = std::make_unique<IntegerCFOEstimator>(
        p_.fft_size, preamble_freq_ref_, max_bin_shift);
}

void OFDMDemodulator::disableIntegerCFO() {
    int_cfo_.reset();
    last_int_cfo_ = 0;
}

void OFDMDemodulator::enablePhaseTracker(const PhaseTrackerConfig& cfg) {
    PhaseTrackerConfig c = cfg;
    if (c.symbol_rate <= 0.f) {
        c.symbol_rate = static_cast<float>(p_.sample_rate)
                      / static_cast<float>(p_.symbolLength());
    }
    phase_tracker_ = std::make_unique<PhaseTracker>(c);
}

void OFDMDemodulator::disablePhaseTracker() {
    phase_tracker_.reset();
}

void OFDMDemodulator::enableSROTracking(const SROConfig& cfg) {
    sro_ = std::make_unique<SROEstimator>(cfg);
}

void OFDMDemodulator::disableSROTracking() {
    sro_.reset();
}

float OFDMDemodulator::timingSlopeNorm() const {
    return sro_ ? sro_->timingSlopeNorm(p_.fft_size) : 0.f;
}

float OFDMDemodulator::smoothedWindowOffsetSamples() const {
    return sro_ ? sro_->windowOffsetSamples(p_.fft_size) : windowOffsetSamples();
}

float OFDMDemodulator::clockRatePpm() const {
    return sro_ ? sro_->ratePpm() : 0.f;
}

float OFDMDemodulator::trackedPhaseRad() const {
    return phase_tracker_ ? phase_tracker_->phaseRad() : 0.f;
}

float OFDMDemodulator::trackedFreqHz() const {
    // The PLL advances its phase by freqRadPerSym() every OFDM symbol, i.e.
    // every symbolLength() samples.
    if (!phase_tracker_ || p_.symbolLength() == 0) return 0.f;
    return phase_tracker_->freqRadPerSym() * static_cast<float>(p_.sample_rate) /
           (6.283185307179586f * static_cast<float>(p_.symbolLength()));
}

void OFDMDemodulator::buildDataBinNoise(float noise_variance, size_t n,
                                        std::vector<float>& nv) const {
    nv.resize(n);
    if (!per_bin_llr_) {                 // legacy: one scalar for all bins
        std::fill(nv.begin(), nv.end(), noise_variance);
        return;
    }
    // The measured noise SHAPE, normalised so its active-bin mean is 1. The
    // caller keeps control of the absolute level (it may be passing a level
    // from elsewhere, e.g. a fixed test variance) while the demapper still
    // sees which carriers are noisier — the FM-composite case, where the
    // demodulator's noise density rises with the square of baseband
    // frequency, is a factor of several across one allocation. Clamped so a
    // single wild bin cannot dominate the codeword.
    const bool have_shape = (noise_bin_mean_ > 0.f &&
                             noise_bin_.size() == ch_mag_.size());
    for (size_t i = 0; i < n; ++i) {
        size_t idx = (i < alloc_.data_indices.size()) ? alloc_.data_indices[i] : 0;
        float shape = 1.f;
        if (have_shape && idx < noise_bin_.size() && noise_bin_[idx] > 0.f) {
            shape = noise_bin_[idx] / noise_bin_mean_;
            if (shape < 0.1f)  shape = 0.1f;
            if (shape > 10.0f) shape = 10.0f;
        }
        float h2 = (idx < ch_mag_.size()) ? ch_mag_[idx] * ch_mag_[idx] : 1.f;
        // Floor |H|^2 so a deep fade doesn't blow the noise to infinity (the
        // resulting LLRs would be ~0, which is the intended "no information"
        // outcome, but we keep it finite and bounded).
        if (h2 < 1e-3f) h2 = 1e-3f;
        nv[i] = noise_variance * shape / h2;
    }
}

bool OFDMDemodulator::demodulateSoft(const ComplexBuf& samples,
                                      std::vector<float>& llrs,
                                      float noise_variance, bool use_pwl,
                                      ComplexBuf* eq_out) {
    ComplexBuf data_syms;
    if (!demodulate(samples, data_syms)) return false;
    if (eq_out) *eq_out = data_syms;
    // Per-subcarrier noise weighting: ZF enhances noise on faded bins by
    // 1/|H(k)|^2, so hand the demapper the true per-bin noise instead of one
    // scalar. This is the largest coding-gain win on any frequency-selective
    // channel; on a flat channel it reduces to the scalar case.
    std::vector<float> nv;
    buildDataBinNoise(noise_variance, data_syms.size(), nv);
    if (use_pwl) mapper_->demapSoftPWL(data_syms, nv, llrs);
    else         mapper_->demapSoft   (data_syms, nv, llrs);
    return true;
}

bool OFDMDemodulator::demodulateSoftDD(const ComplexBuf& samples,
                                        std::vector<float>& llrs,
                                        float noise_variance,
                                        bool use_pwl,
                                        ComplexBuf* eq_out) {
    ComplexBuf data_syms;
    if (!demodulate(samples, data_syms)) return false;

    // Build a vector of hard-decided constellation references for each
    // data subcarrier — these are our "virtual pilots". Track the
    // confidence per symbol as 1 / (1 + |error|²): well-decided symbols
    // get ~1, ambiguous symbols get ≪ 1 and contribute little to the
    // refinement.
    const auto& const_pts = mapper_->constellation();
    if (const_pts.empty()) {
        // BPSK with empty constellation array — fall back to plain LLR
        // (still per-bin weighted).
        if (eq_out) *eq_out = data_syms;
        std::vector<float> nv;
        buildDataBinNoise(noise_variance, data_syms.size(), nv);
        if (use_pwl) mapper_->demapSoftPWL(data_syms, nv, llrs);
        else         mapper_->demapSoft   (data_syms, nv, llrs);
        return true;
    }

    const size_t Nd = alloc_.dataCount();
    std::vector<ComplexSample> refs(Nd);
    std::vector<float> conf(Nd, 0.f);
    for (size_t i = 0; i < Nd && i < data_syms.size(); ++i) {
        uint16_t idx = mapper_->demapHard(data_syms[i]);
        if (idx >= const_pts.size()) idx = 0;
        refs[i] = const_pts[idx];
        float err2 = std::norm(data_syms[i] - refs[i]);
        // Half-life around |err|² = noise_variance: confident when the
        // residual matches the noise, untrustworthy otherwise.
        conf[i] = 1.f / (1.f + err2 / std::max(noise_variance, 1e-6f));
    }

    // Phase-frame consistency (#36): demodulate() already rotated data_syms
    // (hence refs) by e^{-jφ} via the phase tracker. The raw fft_out_ is NOT
    // in that frame, so forming Y/X̂ from raw fft_out_ would bake φ into the
    // refined channel estimate, and re-applying the tracker afterwards
    // double-counted it. Put fft_out_ into the SAME φ-corrected frame here
    // (one rotation), and DO NOT re-apply the tracker below.
    ComplexSample derot(1.f, 0.f);
    if (phase_tracker_)
        derot = std::polar(1.f, -phase_tracker_->phaseRad());

    if (persistent_dd_) {
        // -------------------------------------------------------------------
        // PERSISTENT (cross-symbol) decision-directed tracking. (#29)
        //
        // DESIGN — track the RESIDUAL, leash it to the pilots.
        //   The per-symbol pilot estimate h_pilot (ch_est_, fresh every symbol)
        //   already follows the channel's gross / common motion at the pilot
        //   bins; what it does NOT capture is the frequency-selective structure
        //   BETWEEN pilots, which pilot interpolation reconstructs imperfectly
        //   on a multipath channel. The decision-directed LS estimate h_ls at a
        //   DATA bin measures the TRUE channel there (modulo decision/noise
        //   error). So we accumulate the RESIDUAL  r = h_ls - h_pilot  with a
        //   slow per-bin IIR (dd_persist_ stores h_pilot + r, i.e. the absolute
        //   corrected estimate, but the IIR target is recomputed from the LIVE
        //   pilot each symbol). Averaging r across many symbols drives down its
        //   noise variance — the win intra-symbol DD (which blends 30 % of ONE
        //   noisy h_ls and throws it away) cannot get.
        //
        //   Tracking the residual rather than the absolute channel decouples the
        //   accumulator from the pilots' common-phase/gross motion: if the whole
        //   channel rotates, h_pilot rotates with it and r stays small, so the
        //   accumulator does NOT lag a moving channel (the failure mode of a
        //   naive absolute accumulator). A LEASH caps |corrected - h_pilot| to a
        //   fraction of |h_pilot|, so error propagation / confident-but-wrong
        //   runs can never pull a bin far from the live pilot estimate — the
        //   correction is bounded and self-healing.
        //
        //   trust (dd_conf_) is a slow low-pass of per-symbol confidence: the
        //   correction is applied in proportion to how consistently confident
        //   that bin's decisions have been. On a clean/static channel r → ~0 so
        //   the whole thing is a near-no-op; pilots keep a floor of influence.
        if (dd_persist_.size() != ch_est_.size() || !dd_seeded_) {
            dd_persist_ = ch_est_;          // lazy seed (no preamble yet)
            if (dd_conf_.size() != ch_est_.size())
                dd_conf_.assign(ch_est_.size(), 0.f);
            else
                std::fill(dd_conf_.begin(), dd_conf_.end(), 0.f);
            dd_seeded_ = true;
        }
        constexpr float RES_LP     = 0.12f; // residual IIR rate (per confident sym)
        constexpr float CONF_LP    = 0.08f; // confidence low-pass rate
        constexpr float TRUST_MAX  = 0.85f; // cap so pilots keep a floor
        constexpr float LEASH      = 0.50f; // max |corrected - pilot| / |pilot|
        for (size_t i = 0; i < Nd; ++i) {
            size_t bin = alloc_.data_indices[i];
            ComplexSample h_pilot = ch_est_[bin];   // LIVE per-symbol pilot estimate
            // Current accumulated residual relative to the live pilot.
            ComplexSample res = dd_persist_[bin] - h_pilot;
            if (std::abs(refs[i]) >= 1e-6f) {
                ComplexSample h_ls   = (fft_out_[bin] * derot) / refs[i];
                ComplexSample res_ls = h_ls - h_pilot;       // measured residual
                float step = RES_LP * conf[i];
                res = (1.f - step) * res + step * res_ls;     // average it down
                dd_conf_[bin] = (1.f - CONF_LP) * dd_conf_[bin] + CONF_LP * conf[i];
            }
            // Leash: never let the correction stray more than LEASH·|h_pilot|
            // from the live pilot estimate (bounds error propagation).
            float pil_mag = std::abs(h_pilot);
            float max_dev = LEASH * (pil_mag > 1e-6f ? pil_mag : 1e-6f);
            float res_mag = std::abs(res);
            if (res_mag > max_dev && res_mag > 1e-12f)
                res *= (max_dev / res_mag);
            dd_persist_[bin] = h_pilot + res;   // store absolute corrected estimate

            float trust = dd_conf_[bin];
            if (trust > TRUST_MAX) trust = TRUST_MAX;
            if (trust < 0.f)       trust = 0.f;
            // Apply the trusted fraction of the (leashed, averaged) residual.
            ComplexSample h_use = h_pilot + trust * res;
            ch_est_[bin] = h_use;
            ch_mag_[bin] = std::abs(h_use);
        }
    } else {
        // Refine ch_est_ at each data subcarrier by exponentially blending
        // the LS estimate Y/X̂ (in the φ-corrected frame) with the pilot estimate.
        // The blend weight scales with confidence — at conf=1 we accept
        // 30 % of the new LS measurement; at conf→0 we leave the pilot
        // estimate unchanged. INTRA-symbol only (discarded next symbol).
        constexpr float MAX_BLEND = 0.30f;
        for (size_t i = 0; i < Nd; ++i) {
            size_t bin = alloc_.data_indices[i];
            if (std::abs(refs[i]) < 1e-6f) continue;
            ComplexSample h_ls = (fft_out_[bin] * derot) / refs[i];
            float w = MAX_BLEND * conf[i];
            ch_est_[bin] = (1.f - w) * ch_est_[bin] + w * h_ls;
            ch_mag_[bin] = std::abs(ch_est_[bin]);
        }
    }

    // Re-equalize the data subcarriers with the refined channel, in the same
    // φ-corrected frame. The phase tracker is already folded into `derot`, so
    // it is NOT re-applied (that was the double-correction).
    ComplexBuf refined(Nd);
    for (size_t i = 0; i < Nd; ++i) {
        size_t bin = alloc_.data_indices[i];
        if (ch_mag_[bin] > 1e-6f) {
            refined[i] = (fft_out_[bin] * derot) / ch_est_[bin];
        } else {
            refined[i] = data_syms[i];
        }
    }

    // Per-bin weighting uses the REFINED |H| (ch_mag_ was updated above).
    if (eq_out) *eq_out = refined;
    std::vector<float> nv;
    buildDataBinNoise(noise_variance, refined.size(), nv);
    if (use_pwl) mapper_->demapSoftPWL(refined, nv, llrs);
    else         mapper_->demapSoft   (refined, nv, llrs);
    return true;
}

void OFDMDemodulator::updatePilotLS(const ComplexBuf& freq) {
    if (pilot_ls_prev_.size() != alloc_.pilotCount())
        pilot_ls_prev_.assign(alloc_.pilotCount(), ComplexSample(1.f, 0.f));

    for (size_t i = 0; i < alloc_.pilotCount(); ++i) {
        const size_t idx = alloc_.pilot_indices[i];
        const ComplexSample ref = alloc_.pilot_values[i];
        if (std::abs(ref) <= 1e-6f) continue;
        const ComplexSample h_ls = freq[idx] / ref;
        // Time-direction IIR on the pilot LS. The smoothing memory lives in
        // pilot_ls_prev_, NOT ch_est_ — the latter is rewritten every symbol
        // by the interpolation, so feeding it back made the IIR smooth
        // against its own output instead of the previous pilot measurement
        // (fine on a static channel, unpredictable on a time-varying one).
        // Seeded from the preamble in processPreamble(), so on a static
        // channel this reproduces the preamble estimate exactly. (#37)
        pilot_ls_prev_[i] = 0.7f * h_ls + 0.3f * pilot_ls_prev_[i];
    }
}

void OFDMDemodulator::windowSearchRange(bool acquire, int& lo, int& hi) const {
    const int N  = static_cast<int>(p_.fft_size);
    const int cp = static_cast<int>(p_.cpLength());
    // A uniform pilot grid of spacing S samples the channel every S bins, so
    // its impulse response aliases with period N/S. The search span must stay
    // inside that. (The run-end pilots break strict uniformity and push the
    // true ambiguity further out, but the safe bound is what the loop is
    // dimensioned to.)
    const int spacing = static_cast<int>(std::max<size_t>(2, p_.pilot_spacing));
    int W = N / spacing;
    if (W < 2) W = 2;

    // The span may exceed W: the pilot grid is deliberately NOT uniform (each
    // run carries a pilot on its last carrier as well as every S-th from its
    // first, and the two runs start at different offsets mod S), which very
    // nearly cancels the alias a uniform grid would have at N/S. On the
    // shipped 256-point allocation the tau = delta ± 32 alias measures 32 dB
    // below the true peak. W is still the scale the span is set from.
    if (acquire) {
        // Fresh acquisition (searched on the full-band preamble estimate by
        // acquireWindowOffset, which is unambiguous over N, so the span is not
        // limited by the pilot grid). Sync aims at the symbol body, and a
        // receiver may deliberately open the window up to a whole CP early,
        // so every ISI-free position [0, cp] is in range — INCLUDING cp, the
        // CP's first sample — plus a margin of cp/2 on either side for a
        // window that erred late (refusing negative delays would fold a window
        // one sample late onto "cp - 1 samples early", a completely different
        // channel at every non-pilot carrier) or slightly too early.
        lo = -(cp / 2);
        hi = cp + cp / 2 + 1;
        if (hi - lo >= N) {                 // cannot happen for cp <= N/4
            lo = -(N / 4);
            hi = N / 2;
        }
        if (hi <= lo) hi = lo + 1;
        return;
    }
    // Tracking: centre on the previous measurement. Following the window this
    // way is what lets a clock offset carry it negative or past the CP without
    // the estimate ever folding onto an alias.
    int half = std::max(W / 2, cp);
    if (half > 96) half = 96;            // bound the per-symbol search cost
    if (half < 1)  half = 1;
    const int c = static_cast<int>(std::lround(window_delay_));
    lo = c - half;
    hi = c + half;
}

float OFDMDemodulator::estimateWindowOffset(int lo, int hi) const {
    const size_t np = pf_bin_.size();
    if (np < 2 || pilot_ls_prev_.size() < alloc_.pilotCount()) return 0.f;
    if (hi <= lo) return 0.f;

    const size_t N = p_.fft_size;
    if (N == 0) return 0.f;
    const double TWO_PI = 2.0 * M_PI;

    // ---- Coarse: matched-filter search over [lo, hi) --------------------
    //     M(tau) = |Sum_p H_p * exp(+j 2 pi f_p tau / N)|
    // A phase REGRESSION cannot do this job: it needs |dphi| <= pi between
    // neighbouring pilots, i.e. a delay under N/(2*spacing) — 16 samples on
    // the shipped 256-point/8-bin grid, half the cyclic prefix. A search has
    // no such limit inside the range it covers.
    //
    // Cost is (pilots x span) complex multiplies; the pilot set is decimated
    // to at most COARSE_MAX so the largest FFT sizes stay cheap. The coarse
    // stage only has to land within a sample — the refinement does the rest.
    constexpr size_t COARSE_MAX = 96;
    const size_t stride = (np + COARSE_MAX - 1) / COARSE_MAX;

    std::vector<ComplexSample> h, rot, step;
    h.reserve(np); rot.reserve(np); step.reserve(np);
    for (size_t k = 0; k < np; k += stride) {
        const ComplexSample hp = pilot_ls_prev_[pf_pos_[k]];
        if (std::abs(hp) < 1e-12f) continue;
        h.push_back(hp / std::abs(hp));      // phase only: amplitude taper on a
                                             // faded band must not tilt the peak
        const double f = static_cast<double>(pf_freq_[k]);
        const double a0 = TWO_PI * f * static_cast<double>(lo) /
                          static_cast<double>(N);
        rot.emplace_back(static_cast<float>(std::cos(a0)),
                         static_cast<float>(std::sin(a0)));
        const double a = TWO_PI * f / static_cast<double>(N);
        step.emplace_back(static_cast<float>(std::cos(a)),
                          static_cast<float>(std::sin(a)));
    }
    const size_t nc = h.size();
    if (nc < 2) return 0.f;

    float best = -1.f;
    int best_tau = lo;
    for (int tau = lo; tau < hi; ++tau) {
        ComplexSample acc(0.f, 0.f);
        for (size_t i = 0; i < nc; ++i) acc += h[i] * rot[i];
        const float m = std::norm(acc);
        if (m > best) { best = m; best_tau = tau; }
        for (size_t i = 0; i < nc; ++i) rot[i] *= step[i];
    }

    return refineWindowOffset(best_tau);
}

float OFDMDemodulator::acquireWindowOffset(int lo, int hi) {
    const size_t N = p_.fft_size;
    if (N == 0 || hi <= lo) return 0.f;

    // Phase-only preamble estimate on the carriers the preamble occupies (the
    // same normalisation the pilot search uses: an amplitude taper across a
    // faded band must not tilt the peak). Its IFFT is the matched-filter
    // output |Σ_k H_k·e^{+j2πkτ/N}| at every integer τ modulo N at once, so
    // the whole-band search costs one FFT instead of (carriers × span).
    ComplexBuf comb(N, ComplexSample(0.f, 0.f));
    size_t n_used = 0;
    for (size_t i = 0; i < N; ++i) {
        if (std::abs(preamble_freq_ref_[i]) <= 1e-6f) continue;
        const float a = std::abs(ch_est_[i]);
        if (a < 1e-12f) continue;
        comb[i] = ch_est_[i] / a;
        ++n_used;
    }
    if (n_used < 2) return estimateWindowOffset(lo, hi);

    ComplexBuf cir;
    fft_->inverse(comb, cir);
    if (cir.size() != N) return estimateWindowOffset(lo, hi);

    const int Ni = static_cast<int>(N);
    float best = -1.f;
    int best_tau = lo;
    for (int tau = lo; tau < hi; ++tau) {
        const int idx = ((tau % Ni) + Ni) % Ni;
        const float m = std::norm(cir[static_cast<size_t>(idx)]);
        if (m > best) { best = m; best_tau = tau; }
    }
    return refineWindowOffset(best_tau);
}

float OFDMDemodulator::refineWindowOffset(int best_tau) const {
    const size_t np = pf_bin_.size();
    const size_t N  = p_.fft_size;
    if (np < 2 || N == 0 || pilot_ls_prev_.size() < alloc_.pilotCount())
        return static_cast<float>(best_tau);
    const double TWO_PI = 2.0 * M_PI;

    // ---- Fine: per-run phase regression on the derotated pilots --------
    // After removing the coarse delay the residual ramp is under half a
    // sample, so unwrapping is unambiguous and a least-squares slope gives the
    // fraction exactly. Runs are regressed with per-run centring, so the
    // constant 2*pi*tau phase step between the negative- and positive-frequency
    // clusters of a DC-centred allocation cancels instead of biasing the slope.
    std::vector<float> phi(np);
    const double c0 = TWO_PI * static_cast<double>(best_tau) /
                      static_cast<double>(N);
    for (size_t k = 0; k < np; ++k) {
        const ComplexSample hp = pilot_ls_prev_[pf_pos_[k]];
        const double a = c0 * static_cast<double>(pf_freq_[k]);
        const ComplexSample r = hp * ComplexSample(static_cast<float>(std::cos(a)),
                                                   static_cast<float>(std::sin(a)));
        phi[k] = std::arg(r);
    }
    const float slope = pilotPhaseSlope(pf_freq_, phi, pf_run_end_);
    float dtau = -slope * static_cast<float>(N) / static_cast<float>(TWO_PI);
    if (dtau >  1.f) dtau =  1.f;
    if (dtau < -1.f) dtau = -1.f;

    return static_cast<float>(best_tau) + dtau;
}

void OFDMDemodulator::estimateChannelFromPilots(const ComplexBuf& freq) {
    updatePilotLS(freq);
    int lo = 0, hi = 0;
    windowSearchRange(/*acquire=*/false, lo, hi);
    window_delay_ = estimateWindowOffset(lo, hi);
    interpolateChannel(window_delay_);
}

void OFDMDemodulator::interpolateChannel(float delay_samples) {
    interpolateRuns(pilot_ls_prev_, delay_samples, cubic_interp_, ch_est_);
    for (const CarrierRun& run : alloc_.runs)
        for (size_t j = 0; j < run.count; ++j) {
            const size_t bin = run.first_bin + j;
            ch_mag_[bin] = std::abs(ch_est_[bin]);
        }
}

void OFDMDemodulator::interpolateRuns(const ComplexBuf& pilots,
                                      float delay_samples, bool cubic,
                                      ComplexBuf& out) const {
    const size_t N = p_.fft_size;
    if (N == 0 || alloc_.runs.empty() || out.size() < N) return;
    const double TWO_PI = 2.0 * M_PI;

    // Per-carrier phasor for the common delay: e^{+j2 pi f tau/N} takes a
    // pilot estimate to the residual, e^{-j2 pi f tau/N} puts the ramp back.
    // Evaluated per carrier rather than accumulated, so a wide allocation
    // cannot drift in magnitude or phase across thousands of multiplies.
    const double a1 = TWO_PI * static_cast<double>(delay_samples) /
                      static_cast<double>(N);

    size_t k = 0;                       // running pilot index, frequency order
    for (size_t r = 0; r < alloc_.runs.size(); ++r) {
        const CarrierRun& run = alloc_.runs[r];
        const size_t k_end = (r < pf_run_end_.size()) ? pf_run_end_[r] : k;
        const size_t m = (k_end > k) ? (k_end - k) : 0;
        if (run.count == 0) { k = k_end; continue; }

        // Residual at this run's pilots (phase ramp divided out).
        std::vector<ComplexSample> res(m);
        std::vector<size_t>        off(m);
        for (size_t j = 0; j < m; ++j) {
            const size_t idx = k + j;
            const double a = a1 * static_cast<double>(pf_freq_[idx]);
            res[j] = pilots[pf_pos_[idx]] *
                     ComplexSample(static_cast<float>(std::cos(a)),
                                   static_cast<float>(std::sin(a)));
            off[j] = pf_bin_[idx] - run.first_bin;
        }

        // Walk the run in ascending frequency, interpolating the residual
        // between bracketing pilots and re-applying the ramp. Pilots sit on
        // the run's first and last carrier, so every carrier is bracketed —
        // no extrapolation past a band edge, and no interpolation across the
        // DC null or the guards into the other run.
        //
        // Two interpolators. LINEAR: the chord between the bracketing pair.
        // CUBIC: 4-point Lagrange on the pilots' actual offsets — the
        // bracketing pair and one either side, the window shifted inward at
        // the run ends (quadratic when the run has three pilots). What is left
        // after the common delay is divided out is the channel's own delay
        // spread, a component rotating by theta = 2*pi*tau*spacing/N per
        // pilot gap for an echo tau samples from the main path; a chord
        // misses a unit phasor by 1 - cos(theta/2) at mid-gap, the cubic by
        // 1 - (9/8)cos(theta/2) + (1/8)cos(3*theta/2) — at the shipped 8-bin
        // spacing and FFT 256, 0.076 against 0.0085 for a 4-sample echo. The
        // cubic's price is noise: mean squared weight 0.75 against 0.67 over a
        // gap. processPreamble() picks per preamble (see chooseInterpolator).
        size_t seg = 0;                 // residual segment [off[seg], off[seg+1])
        for (size_t j = 0; j < run.count; ++j) {
            ComplexSample rv(1.f, 0.f);
            if (m == 0) {
                rv = ComplexSample(1.f, 0.f);      // no pilots: assume flat
            } else if (m == 1) {
                rv = res[0];
            } else {
                while (seg + 2 < m && j >= off[seg + 1]) ++seg;
                const size_t j0 = off[seg], j1 = off[seg + 1];
                if (j <= j0)        rv = res[seg];
                else if (j >= j1)   rv = res[seg + 1];
                else if (!cubic || m < 3) {
                    const float alpha = static_cast<float>(j - j0) /
                                        static_cast<float>(j1 - j0);
                    rv = res[seg] * (1.f - alpha) + res[seg + 1] * alpha;
                } else {
                    // Node window [lo, lo + n): up to four pilots around the
                    // bracketing pair, kept inside the run.
                    const size_t n = std::min<size_t>(4, m);
                    size_t lo = (seg > 0) ? seg - 1 : 0;
                    if (lo + n > m) lo = m - n;
                    const double x = static_cast<double>(j);
                    std::complex<double> acc(0.0, 0.0);
                    for (size_t a = lo; a < lo + n; ++a) {
                        double w = 1.0;
                        const double xa = static_cast<double>(off[a]);
                        for (size_t b = lo; b < lo + n; ++b) {
                            if (b == a) continue;
                            const double xb = static_cast<double>(off[b]);
                            w *= (x - xb) / (xa - xb);
                        }
                        acc += w * std::complex<double>(res[a]);
                    }
                    rv = ComplexSample(static_cast<float>(acc.real()),
                                       static_cast<float>(acc.imag()));
                }
            }
            const size_t bin = run.first_bin + j;
            const double ang = -a1 * (static_cast<double>(run.first_freq) +
                                      static_cast<double>(j));
            const ComplexSample ramp(static_cast<float>(std::cos(ang)),
                                     static_cast<float>(std::sin(ang)));
            out[bin] = rv * ramp;
        }
        k = k_end;
    }
}

bool OFDMDemodulator::chooseInterpolator(float delay_samples) const {
    // The preamble estimate ch_est_ is measured on EVERY active carrier. Feed
    // both interpolators only its pilot-bin values and score how well each
    // reconstructs it at the other carriers: the score contains exactly the
    // two things that decide between them — the interpolation error on this
    // channel's delay spread, and the pilot noise each carries through (the
    // reference's own noise is common to both). A flat channel in noise
    // keeps the chord (the cubic only adds noise there: measured 0.5-0.8 dB
    // of payload EVM at 12 dB per-sample SNR); an echo keeps the cubic.
    const size_t N = p_.fft_size;
    if (N == 0 || alloc_.pilotCount() == 0) return false;
    ComplexBuf pil(alloc_.pilotCount());
    for (size_t i = 0; i < alloc_.pilotCount(); ++i)
        pil[i] = ch_est_[alloc_.pilot_indices[i]];
    ComplexBuf lin(N, ComplexSample(0.f, 0.f)), cub(N, ComplexSample(0.f, 0.f));
    interpolateRuns(pil, delay_samples, false, lin);
    interpolateRuns(pil, delay_samples, true,  cub);
    double e_lin = 0.0, e_cub = 0.0;
    for (size_t bin : alloc_.data_indices) {
        if (bin >= N) continue;
        e_lin += static_cast<double>(std::norm(lin[bin] - ch_est_[bin]));
        e_cub += static_cast<double>(std::norm(cub[bin] - ch_est_[bin]));
    }
    return e_cub < e_lin;
}

void OFDMDemodulator::reset() {
    std::fill(ch_est_.begin(), ch_est_.end(), ComplexSample(1.f, 0.f));
    std::fill(ch_mag_.begin(), ch_mag_.end(), 1.f);
    std::fill(pilot_ls_prev_.begin(), pilot_ls_prev_.end(), ComplexSample(1.f, 0.f));
    std::fill(dd_persist_.begin(), dd_persist_.end(), ComplexSample(1.f, 0.f));
    std::fill(dd_conf_.begin(), dd_conf_.end(), 0.f);
    std::fill(noise_bin_.begin(), noise_bin_.end(), 0.f);
    noise_bin_mean_ = 0.f;
    dd_seeded_ = false;
    snr_db_ = 0.f;
    noise_var_ = 0.1f;
    window_delay_   = 0.f;
    window_ref_     = 0.f;
    window_track_   = 0.f;
    timing_accum_   = 0.f;
    timing_pending_ = 0;
    applied_timing_ = 0;
    if (mmse_) mmse_->reset();
    if (phase_tracker_) phase_tracker_->reset();
    if (sro_)           sro_->reset();
    last_int_cfo_ = 0;
    cfo_rad_per_sample_ = 0.f;
    rx_sample_pos_      = 0;
}

// =========================================================================
// OFDMSynchronizer
// =========================================================================

OFDMSynchronizer::OFDMSynchronizer(const OFDMParams& params)
    : p_(params), threshold_(0.25f), accum_timing_(0.f)
{
    // Generate time-domain preambles for correlation. One shared engine, so
    // the FFTW backend plans at most once here.
    FFTEngine fft(p_.fft_size);
    auto preamble = generatePreambleTimeDomain(p_, 1, 1, fft);

    // Long preamble: after the one short-preamble period, skip CP, take N
    // samples. (No copy of the short preamble is kept: detectShortPreamble()
    // acquires on its N/4 PERIODICITY — a delay-and-correlate needs no
    // reference sequence — and fineSync() then localises against the long
    // symbol's Zadoff-Chu body.)
    size_t short_len  = p_.fft_size / 4;
    size_t long_start = short_len + p_.cpLength();
    if (preamble.size() >= long_start + p_.fft_size) {
        long_preamble_td_.assign(
            preamble.begin() + static_cast<ptrdiff_t>(long_start),
            preamble.begin() + static_cast<ptrdiff_t>(long_start + p_.fft_size));
    }
}

OFDMSynchronizer::~OFDMSynchronizer() = default;

bool OFDMSynchronizer::coarseSync(const ComplexBuf& samples, SyncResult& result) {
    result = SyncResult{};

    const size_t N  = p_.fft_size;
    const size_t cp = p_.cpLength();
    if (cp == 0) return false;
    if (samples.size() < 2 * (N + cp)) return false;

    // Cyclic-prefix autocorrelation: the CP is a copy of the last cp samples
    // of the body, so P(d) peaks when d is a CP start. The metric is periodic
    // in d with the SYMBOL period N + cp, so the scan has to cover that whole
    // period — a scan of only [0, N) left cp of the N + cp possible symbol
    // phases with their true peak never evaluated, degrading them to whatever
    // partial-overlap lag happened to score highest.
    const size_t span = N + cp;
    const size_t max_d = samples.size() - (N + cp);   // last lag with a full window
    const size_t scan  = std::min(span, max_d + 1);

    float best_metric = 0.f;
    size_t best_offset = 0;
    ComplexSample best_corr(0.f, 0.f);

    for (size_t d = 0; d < scan; ++d) {
        ComplexSample P(0.f, 0.f);
        float R = 0.f;
        for (size_t i = 0; i < cp; ++i) {
            P += samples[d + i] * std::conj(samples[d + i + N]);
            R += std::norm(samples[d + i + N]);
        }
        float metric = std::norm(P) / (R * R + 1e-10f);
        if (metric > best_metric) {
            best_metric = metric;
            best_offset = d;
            best_corr = P;
        }
    }

    if (best_metric > threshold_) {
        result.valid = true;
        // Report the symbol BODY start — the first sample the FFT consumes —
        // which is the CP boundary plus cp. That is the convention fineSync()
        // reports and refines, so chaining the two no longer biases the
        // position by a cyclic prefix.
        result.timing_offset = static_cast<int>(best_offset + cp);
        result.timing_metric = best_metric;
        float phase = std::arg(best_corr);
        result.freq_offset_hz = -phase * static_cast<float>(p_.sample_rate)
                                / (2.0f * static_cast<float>(M_PI) * static_cast<float>(N));
    }

    return result.valid;
}

bool OFDMSynchronizer::detectShortPreamble(const ComplexBuf& samples,
                                            SyncResult& result,
                                            size_t short_reps) {
    result = SyncResult{};

    const size_t N  = p_.fft_size;
    const size_t cp = p_.cpLength();
    const size_t L  = N / 4;                       // short-preamble period
    if (L == 0 || short_reps < 2) return false;

    const size_t short_len = short_reps * L;
    // Correlate over as much of the short block as the transmitter sends,
    // leaving one period for the lag.
    const size_t win = (short_reps - 1) * L;
    if (samples.size() < win + L) return false;

    // Delay-and-correlate at the repetition period. One complex MAC per
    // sample, against fft_size for a full cross-correlation — cheap enough to
    // run on every buffer as a "is anything there" trigger, and selective:
    // only a periodic signal of exactly this period produces the plateau.
    const size_t scan = samples.size() - win - L + 1;
    float  best_metric = 0.f;
    size_t best_off    = 0;
    ComplexSample best_corr(0.f, 0.f);

    // Metric: the correlation COEFFICIENT |P| / sqrt(Ra·Rb), with Ra and Rb
    // the energies of the window and of its lagged copy. By Cauchy-Schwarz it
    // lies in [0, 1] for any input; on a periodic signal in noise it is
    // SNR/(1+SNR), the same as the |P|/Rb form it replaces. That form was
    // unbounded — where the lagged window is quieter than the window (the
    // tail of a burst running into silence) |P|/Rb reaches sqrt(Ra/Rb), and
    // float running sums that subtract nearly all of their content drift to
    // zero or below — so near-silent input measured 60 and 311 and passed
    // any threshold. The sums are kept in double and rebuilt from scratch
    // every `win` steps, so rounding cannot accumulate either.
    auto rebuild = [&](size_t d, std::complex<double>& P, double& Ra, double& Rb) {
        P = std::complex<double>(0.0, 0.0);
        Ra = 0.0;
        Rb = 0.0;
        for (size_t i = d; i < d + win; ++i) {
            const std::complex<double> a(samples[i]), b(samples[i + L]);
            P  += std::conj(a) * b;
            Ra += std::norm(a);
            Rb += std::norm(b);
        }
    };
    std::complex<double> P;
    double Ra = 0.0, Rb = 0.0;
    rebuild(0, P, Ra, Rb);
    for (size_t d = 0; ; ++d) {
        const double den = std::sqrt(std::max(Ra, 0.0) * std::max(Rb, 0.0));
        const float metric = (den > 1e-30)
            ? static_cast<float>(std::min(std::abs(P) / den, 1.0)) : 0.f;
        if (metric > best_metric) {
            best_metric = metric;
            best_off    = d;
            best_corr   = ComplexSample(static_cast<float>(P.real()),
                                        static_cast<float>(P.imag()));
        }
        if (d + 1 >= scan) break;
        if ((d + 1) % win == 0) {
            rebuild(d + 1, P, Ra, Rb);
            continue;
        }
        // Slide the window one sample.
        const std::complex<double> a_out(samples[d]), b_out(samples[d + L]);
        const std::complex<double> a_in(samples[d + win]), b_in(samples[d + win + L]);
        P  += std::conj(a_in) * b_in - std::conj(a_out) * b_out;
        Ra += std::norm(a_in) - std::norm(a_out);
        Rb += std::norm(b_in) - std::norm(b_out);
    }

    if (best_metric <= threshold_) return false;

    result.valid = true;
    // The long preamble's first body sample: short block, then its CP.
    result.timing_offset = static_cast<int>(best_off + short_len + cp);
    result.timing_metric = best_metric;
    // arg(P) accumulates over L samples, so this is unambiguous over
    // |f| < sample_rate / (2L) = 2 x subcarrier spacing — four times the
    // range the CP correlation gives.
    result.freq_offset_hz = std::arg(best_corr) * static_cast<float>(p_.sample_rate)
                            / (2.0f * static_cast<float>(M_PI) * static_cast<float>(L));
    return true;
}

bool OFDMSynchronizer::fineSync(const ComplexBuf& samples, int coarse_offset,
                                 SyncResult& result, size_t search_range) {
    result = SyncResult{};

    size_t N = p_.fft_size;
    // search_range == 0 → default narrow refine window (±N/8): pulls a coarse,
    // CP-boundary-aligned offset onto the exact sample. A caller that has not
    // yet localized the preamble to within a symbol passes a wider range to
    // ACQUIRE (scan) for the long-symbol body. ZC's sharp autocorrelation keeps
    // the peak unambiguous even over a wide scan.
    size_t range = (search_range > 0) ? search_range : (N / 8);

    if (long_preamble_td_.empty() || long_preamble_td_.size() != N) return false;
    // Guard: with fewer samples than one body the search space is empty —
    // and `samples.size() - N` below would underflow into a huge scan that
    // reads out of bounds.
    if (samples.size() < N) return false;

    float preamble_energy = 0.f;
    for (auto& s : long_preamble_td_) preamble_energy += std::norm(s);

    float best_corr = 0.f;
    int best_off = coarse_offset;

    size_t lo = static_cast<size_t>(std::max(0, coarse_offset - static_cast<int>(range)));
    // +1: the window STARTING at size-N is valid; `d < hi` must include it.
    size_t hi = std::min(samples.size() - N + 1,
                         static_cast<size_t>(coarse_offset + range));
    if (hi <= lo) return false;

    std::vector<float> metric(hi - lo, 0.f);
    for (size_t d = lo; d < hi; ++d) {
        ComplexSample c(0.f, 0.f);
        float local_e = 0.f;
        for (size_t i = 0; i < N; ++i) {
            c += samples[d + i] * std::conj(long_preamble_td_[i]);
            local_e += std::norm(samples[d + i]);
        }
        float norm_f = std::sqrt(local_e * preamble_energy);
        float normalized = (norm_f > 1e-6f) ? std::abs(c) / norm_f : 0.f;
        metric[d - lo] = normalized;

        if (normalized > best_corr) {
            best_corr = normalized;
            best_off = static_cast<int>(d);
        }
    }

    // Earliest-peak tie-break. The long preamble is TWO identical ZC
    // symbols, so the cross-correlation has two equal peaks sym_len apart;
    // float rounding (or channel tilt) can hand the global max to the
    // SECOND body. Anchoring there mis-positions the channel estimate one
    // symbol late — its "second symbol" is payload/silence (h2 garbage,
    // SNR estimate pinned near -3 dB) and every payload slice shifts.
    // Take the earliest candidate within 5% of the maximum instead.
    if (best_corr > 0.f) {
        const float accept = 0.95f * best_corr;
        for (size_t k = 0; k < metric.size(); ++k) {
            if (metric[k] >= accept) {
                best_off  = static_cast<int>(lo + k);
                best_corr = metric[k];
                break;
            }
        }
    }

    result.valid = (best_corr > threshold_);
    result.timing_offset = best_off;
    result.timing_metric = best_corr;
    return result.valid;
}

int OFDMSynchronizer::trackTiming(const ComplexBuf& samples) {
    const size_t N   = p_.fft_size;
    const size_t cp  = p_.cpLength();
    const size_t sym = N + cp;

    // The gates need at least two interior CP samples, and one whole symbol.
    if (cp < 4 || samples.size() < sym) return 0;
    const size_t n_sym = samples.size() / sym;

    // Early/on/late CP correlations at lags -1, 0, +1, each over the SAME
    // window length W = cp - 2 (i in [1, cp-1)), so every index any gate
    // touches lies inside its own symbol: no gate is truncated at the buffer
    // front and none reaches into the next symbol. For a symbol whose cyclic
    // prefix really starts e samples after its nominal position, the number
    // of matched CP terms in a gate at lag d is W while |e - d| <= 1 and
    // falls by one per sample beyond, so
    //     late - early = clamp(e, -2, 2)   (in matched terms)
    //     on           = W                 (for |e| <= 1)
    // and e = W * (late - early) / on is the window error in SAMPLES, exact
    // for |e| <= 1 and about 2 at |e| = 2, where it saturates. The detector is
    // symmetric, so an aligned window reads zero. (Earlier versions used cp
    // terms at every lag: the lag -1 gate then needed the sample before the
    // buffer and was either one term short or renormalised, which read an
    // aligned window as half a sample off.)
    //
    // The gates are accumulated over every whole symbol in the buffer. On a
    // single symbol the difference between two windows of random data power
    // is self-noise of the same order as the error being measured; summing
    // the magnitudes over K symbols divides that noise by sqrt(K).
    double early = 0.0, on = 0.0, late = 0.0;
    for (size_t s = 0; s < n_sym; ++s) {
        const ComplexSample* x = samples.data() + s * sym;
        ComplexSample ce(0.f, 0.f), co(0.f, 0.f), cl(0.f, 0.f);
        for (size_t i = 1; i + 1 < cp; ++i) {
            ce += x[i - 1] * std::conj(x[i - 1 + N]);
            co += x[i]     * std::conj(x[i + N]);
            cl += x[i + 1] * std::conj(x[i + 1 + N]);
        }
        early += static_cast<double>(std::abs(ce));
        on    += static_cast<double>(std::abs(co));
        late  += static_cast<double>(std::abs(cl));
    }
    if (!(on > 1e-12)) return 0;

    const double W = static_cast<double>(cp - 2);
    double err = W * (late - early) / on;
    // Valid to about +/-2 samples (see above); beyond that it only says
    // "at least two".
    err = std::clamp(err, -2.0, 2.0);

    // First-order position loop, gain 0.5. |accum_timing_| < 1 on entry and a
    // call adds at most 0.5 * 2 = 1, so the integer part taken out below is
    // -1, 0 or +1 and the magnitude of the returned correction never exceeds
    // one sample; the fraction is carried to the next call.
    constexpr double LOOP_GAIN = 0.5;
    accum_timing_ += static_cast<float>(LOOP_GAIN * err);
    const int step = static_cast<int>(accum_timing_);   // truncates toward zero
    if (step != 0) accum_timing_ -= static_cast<float>(step);
    return step;
}

void OFDMSynchronizer::reset() {
    accum_timing_ = 0.f;
}

} // namespace gw
