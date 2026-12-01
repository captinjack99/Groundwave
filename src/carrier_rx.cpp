/**
 * @file carrier_rx.cpp
 * @brief CarrierRx: acquisition, frame cutting by counting, and the frame
 *        decoder, on complex-baseband samples at the carrier's OFDM rate.
 *
 * This is the receive chain the GUI engine ran (acquire(), the tracking part of
 * processRX(), consumeRx(), applyTimingCorrection(), dropLock()), moved into
 * the library and put in front of LinkFrameDecoder. The stages, thresholds and
 * loops are the engine's; what changed is only how a frame is cut (a fixed
 * number of symbols, counted from the preamble) and what is done with it (one
 * decodeFrame call on its equalized cells).
 */

#include "carrier_link.hpp"

#include "sfo_resampler.hpp"
#include "symbol_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace gw {

namespace {

/// Acquisition evidence thresholds. Ordinary DATA symbols are not white
/// noise to the preamble detectors: their pilots are constant values on a
/// comb of every 8th carrier, which is periodic in time, so the short-block
/// delay-and-correlate reads about the pilot power fraction on continuous
/// data (measured 0.26-0.27 over a virtual cable, against the detector's own
/// 0.25 threshold) and the Zadoff-Chu cross-correlation 0.26-0.36. Real
/// preambles measured 0.93-1.00 (plateau and ZC) at high SNR and ZC >= 0.47
/// at the low-SNR limit of the robust presets. Locking on a data symbol
/// cost a full failure interval every time, so both are required clear of
/// the data level. (Engine values, unchanged.)
constexpr float kMinShortPlateau = 0.5f;

/// The long block (K identical Zadoff-Chu symbols) is found, aligned, and
/// checked with one statistic, LongBlockDetector's: the coherent sum of the K
/// body correlations over a phase grid, normalized by the energy on the data
/// carriers, so noise and band-limited payload both read 1 and a real block
/// reads about K x n_data x Es/N0. Its thresholds are set from a false-alarm
/// probability, not from the FFT size: acquisition at 1e-9 a position, the
/// periodic check at 1e-4 over the 2 S + 3 positions (S = carrierPreambleCheckSearch) it searches.
constexpr double kAcquirePfa = 1e-9;
constexpr double kCheckPfa   = 1e-4;

/// Signal gone: SIGNAL_GONE_FRAMES consecutive frames that failed AND whose
/// samples carry less than SIGNAL_GONE_DB of the power the last accepted
/// frames had (a running mean over accepted frames) drop the lock at once,
/// which is a key-off, a squelch that closed, or a cable pulled, not a weak
/// signal (a signal 20 dB down is not one the receiver was decoding). The
/// buffered samples are kept, so a preamble that has already arrived is found
/// by the next acquisition. (Engine values, unchanged.)
constexpr int   SIGNAL_GONE_FRAMES = 3;
constexpr float SIGNAL_GONE_DB     = -20.f;

/// No codeword accepted for this long drops the lock. The engine dropped after
/// RESYNC_FAIL_TICKS = 40 ticks in each of which a frame was decoded and none
/// accepted; with one frame per tick that is 40 frames, "about 4.3 s at the
/// Standard preset, whose frame is 108 ms" (audio_engine.hpp). 40 x 108 ms =
/// 4.32 s. It is kept as a time and expressed in frames of this
/// configuration, never fewer than kMinNoFrameFrames.
constexpr double kNoFrameSeconds   = 4.32;
constexpr size_t kMinNoFrameFrames = 8;

/// Samples taken from the raw queue per SFO-resampler call. A fixed size, so
/// the instants at which the resampler ratio is read do not depend on how the
/// caller chunks its input.
constexpr size_t kSfoBlock = 256;

constexpr double kPi = 3.14159265358979323846;

/// An estimated offset below this many subcarriers is left to the ordinary
/// receiver (its own fractional estimate) when the preamble was found without
/// the offset search. Measured: at 1 dB below a mode's 1 % loss point, acting
/// on every estimate locked a zero-offset signal 14 times in 20 against 19 for
/// the receiver with no range.
constexpr float kWideActMinSubcarriers = 0.25f;

/// Drift retune at a periodic preamble (retuneForDrift): the residual offset is
/// measured on the two long symbols (the phase between them, range +-0.44
/// subcarrier) and acted on when it is more than kDriftDeadbandSigmas of the
/// measurement's predicted standard deviation, and then by at most
/// kDriftMaxStepSubcarriers of a subcarrier spacing per preamble.
/// Measured on the SSB plan (FFT 256 at 8 kHz, spacing 31.25 Hz, QPSK 1/2, 220
/// preambles a level, fixed offsets, no drift, retunes allowed): the residual
/// had a standard deviation of 0.43 Hz at the 1 % loss point plus 3 dB (the
/// predicted figure averaged 0.32 Hz), 0.73 Hz at the 1 % point (0.51 Hz) and
/// 0.85 Hz at 1 dB below it (0.61 Hz), largest value 2.34 Hz (0.075 subcarrier).
/// The cap of 0.15 subcarrier (4.7 Hz here) is twice that largest value, so one
/// wild estimate moves the correction by no more than half of the 0.25 to 0.33
/// subcarrier of residual at which frames failed before the retune existed, and
/// it still follows 5 Hz/s over the 0.68 s between this plan's preambles (3.4 Hz).
constexpr double kDriftDeadbandSigmas = 3.0;
constexpr double kDriftMaxStepSubcarriers = 0.15;

/// Drift-rate follower (updateDriftRate). The retune above leaves the offset
/// to grow by the drift rate times the preamble interval before the next one,
/// and the offset inside the FFT window leaks power between subcarriers
/// ((pi e)^2 / 3 of the signal for e subcarriers; measured on the SSB plan:
/// 1024-QAM 8/9 at 45 dB lost 35 % of its codewords at 1 Hz/s and all at 2
/// Hz/s). The rate is estimated from the residuals of successive preambles by
/// a scalar Kalman filter, so a noisy residual weighs little and a clean one a
/// lot. The measured residual's standard deviation is the demodulator's
/// predicted figure times kDriftSigmaScale (measured on the SSB plan: 0.73 Hz
/// against 0.51 predicted at the 1 % point, 0.85 against 0.61 one dB under,
/// 0.43 against 0.32 three dB over, ratios 1.34 to 1.43). The rate may change
/// by kDriftRateProcessFraction of its bound between preambles in the
/// filter's model (the process noise), may move by at most
/// kDriftRateMaxChange of the bound at one update, is bounded by the rate the
/// retune's own cap can follow (kDriftMaxStepSubcarriers per interval), and
/// is applied only when it is more than kDriftRateDeadbandSigmas of its own
/// posterior standard deviation from zero.
constexpr double kDriftSigmaScale = 1.5;
constexpr double kDriftRateProcessFraction = 0.25;
constexpr double kDriftRateMaxChange = 1.0;
constexpr double kDriftRateDeadbandSigmas = 3.0;

// The wide-offset search starts on the detector's own plateau trigger
// (kShortTriggerDefault, 0.25), as the search without a range does. The short
// block is transmitted at the data symbols' mean power (generatePreamble
// TimeDomain: -0.01 dB on the SSB plan, the default plan, and a notched plan,
// measured), so its plateau S/(S+N) reads 0.37 on average on the SSB plan
// (lowest of 40 noise seeds 0.31) at a mode's 1 % loss point and 0.32 (0.25)
// at 1 dB under it. While the block was sent 3.2 dB low the plateau at the
// 1 % point read 0.22 (0.15 lowest), and a trigger of 0.15 was needed for a
// carrier with an offset to lock: 38 of 40 locked against 24 of 40 at 0.25, 1
// dB under the 1 % point, 40 trials, random offset within the range (that
// run's noise was 0.28 dB low on this plan; see sigma2For in
// tests/carrier_link_test.cpp). At the new level 0.25, 0.20, 0.15, and 0.12
// give the same table (QPSK 1/2, SSB plan, 40 trials a cell, random offset:
// 36 of 40 locked at 1 dB under the 1 % point, 40 of 40 from the 1 % point up,
// none at 2 dB under), so a lower trigger buys nothing and only raises the
// false-trigger rate.
/// Reports kept for takeFrames(); the oldest go first (stats().frames still
/// counts every frame).
constexpr size_t kMaxFrameReports = 4096;

} // namespace

// ============================================================================
// Impl
// ============================================================================

struct CarrierRx::Impl {
    explicit Impl(const CarrierLinkConfig& c) : cfg(c) {
        const std::string why = validateCarrierLinkConfig(cfg);
        if (!why.empty()) throw std::invalid_argument(why);
        N           = cfg.ofdm.fft_size;
        cp          = cfg.ofdm.cpLength();
        sym         = cfg.ofdm.symbolLength();
        short_total = kCarrierShortReps * (N / 4);
        K           = cfg.frame.preamble_long_syms;
        pre_len     = short_total + K * sym;
        det         = std::make_unique<LongBlockDetector>(cfg.ofdm);
        acq_thr     = longBlockThreshold(K, 1.0, kAcquirePfa);
        check_reach  = carrierPreambleCheckReach(cfg.ofdm);
        check_search = carrierPreambleCheckSearch(cfg.ofdm);
        pcheck_thr   = static_cast<float>(longBlockThreshold(K, static_cast<double>(2 * check_search + 3), kCheckPfa));
        S           = cfg.frame.symbols_per_frame;
        frame_len   = S * sym;
        hist_keep   = std::max<size_t>(64, 2 * cp);
        // Acquisition looks at a fixed window, so what it finds does not
        // depend on how the caller chunks its input. Three preambles: after a
        // miss the window advances by two and keeps one preamble of overlap,
        // as the engine kept one preamble-length of tail.
        acq_window  = 3 * pre_len;
        // The buffer must be able to hold what the receiver waits for: the
        // acquisition window while searching, a frame and its preamble while
        // locked. A producer that outpaces the decode is cut at the cap, so
        // the cap is 2 s of samples or two of those needs, whichever is more
        // (a fixed 2 s never decoded a frame longer than that, and never
        // filled the window of FFT 8192 at 48 kHz).
        const size_t two_s = static_cast<size_t>(cfg.ofdm.sample_rate ? cfg.ofdm.sample_rate : 48000u) * 2;
        cap         = std::max(two_s, 2 * std::max(acq_window, pre_len + frame_len) + kSfoBlock);
        build();
    }

    // ---- configuration ----
    CarrierLinkConfig cfg;
    size_t N = 0, cp = 0, sym = 0, short_total = 0, pre_len = 0;
    size_t S = 0, frame_len = 0, hist_keep = 0, cap = 0, acq_window = 0;
    size_t Nd = 0;
    size_t K = 2;                ///< long symbols in the preamble
    double acq_thr = 0.0;        ///< long-block statistic that acquires, a position
    size_t check_reach = 0;   ///< samples either side of the expected block start a periodic check accepts the peak at
    size_t check_search = 0;  ///< samples either side of it the check computes the statistic over
    float  pcheck_thr = 0.f;    ///< long-block statistic that a periodic preamble must reach
    std::unique_ptr<LongBlockDetector> det;
    size_t no_frame_limit = 0;
    bool   sfo_active = false;

    // ---- components ----
    std::unique_ptr<OFDMDemodulator>  demod;
    std::unique_ptr<OFDMSynchronizer> sync;
    SFOResampler                      sfo;
    std::unique_ptr<LinkFrameDecoder> dec;
    LinkDepacketizer                  dep;

    // ---- sample buffers ----
    // buf holds samples at the OFDM rate; [rd, size) is unconsumed and the
    // hist_keep samples before rd are kept so a negative timing correction can
    // put them back. raw holds input not yet through the SFO resampler (used
    // only with AFC).
    ComplexBuf buf;
    size_t     rd = 0;
    ComplexBuf raw;
    size_t     raw_rd = 0;
    size_t     pending_advance = 0;   ///< timing advance the buffer could not yet satisfy
    size_t     acq_scan_from = 0;     ///< matched-filter positions before this are scanned
    size_t     searched = 0;          ///< samples consumed since the lock was lost

    // ---- receive state ----
    CarrierRxState  state = CarrierRxState::Searching;
    CarrierLockLoss last_loss = CarrierLockLoss::None;
    size_t          frame_count = 0;
    float           ref_power = 0.f;
    int             silent_fails = 0;
    size_t          consec_fail = 0;
    bool            ever_locked = false;
    LastMode        last_mode;
    CarrierRxStats  st;
    std::vector<CarrierRxFrame> frames;
    ComplexBuf      last_cells;

    // ---- per-mode caches (hard decisions and codeword cell positions) ----
    std::map<uint8_t, std::unique_ptr<SymbolMapper>>        mappers;
    std::map<uint8_t, std::vector<std::vector<size_t>>>     cw_cells;

    // ---- wide carrier offset (cfg.cfo_acquisition_range_hz != 0) ----
    // The input is turned back by wide_hz: every sample that enters buf after
    // a lock, and the buffered ones at that moment, are multiplied by
    // exp(-j theta), theta advancing wide_step per sample. wide_theta is the
    // phase of the next sample to enter buf. Phase continuous, so the fine
    // loops and the channel estimate see an ordinary small offset.
    // The correction changes frequency in steps (a lock, a drift retune at a
    // periodic preamble, a front-end retune), phase continuous. wsegs holds
    // the pieces: sample a (absolute index in the stream pushed to buf) of a
    // piece starting at `from` has been multiplied by exp(-j (theta0 + step (a
    // - from))). A piece extends backward to cover the history before the
    // first one. wide_on is true exactly when wsegs is not empty.
    struct WideSeg { uint64_t from; double theta0; double step; };
    std::vector<WideSeg> wsegs;
    uint64_t buf_abs0 = 0;      ///< absolute index of buf[0] (samples pushed to buf before it)
    bool   wide_on    = false;
    double wide_hz    = 0.0;    ///< the correction now: what the input is turned back by
    double wide_step  = 0.0;    ///< rad per sample
    double wide_theta = 0.0;    ///< phase of the next sample to enter buf
    double fe_hz      = 0.0;    ///< net shift the front end reports having removed (frontEndRetuned)

    /// Front-end retunes whose first sample has not been pushed yet, oldest first.
    struct FrontEvent { uint64_t from; double delta_hz; double early; };
    std::vector<FrontEvent> fe_pending;

    // ---- drift rate (cfg.follow_drift_rate) ----
    // The quadratic phase of the rate since the last measured preamble is
    // removed from each symbol's copy before demodulation (buf itself keeps
    // only the piecewise-constant correction, which is what the preamble
    // residual is measured against).
    double dr_n        = 0.0;    ///< samples from the last measured preamble's long-symbol center to buf[rd]
    double dr_rate     = 0.0;    ///< filter state, Hz/s
    double dr_var      = 0.0;    ///< filter variance, (Hz/s)^2
    double dr_applied  = 0.0;    ///< the rate the symbols are turned back by, Hz/s (0 inside the deadband)
    bool   dr_have_prev = false; ///< a residual of this lock has been measured
    double dr_prev_sigma = 0.0;  ///< its standard deviation, Hz
    double dr_prev_left  = 0.0;  ///< what the retune left of it, Hz

    void resetDriftRate(double n_at_frame_start) {
        dr_n = n_at_frame_start;
        dr_rate = 0.0; dr_var = 0.0; dr_applied = 0.0;
        dr_have_prev = false; dr_prev_sigma = 0.0; dr_prev_left = 0.0;
    }

    /// A preamble residual r (std sigma, both Hz) was measured at buf[rd] and
    /// the retune took `step` of it; cap is the retune's own limit. Update the
    /// rate and move the reference to this preamble's long-symbol center.
    void updateDriftRate(double r, double sigma, double step, double cap) {
        const double center = dr_n + static_cast<double>(short_total) + 0.5 * static_cast<double>(K * sym);
        dr_n = -(static_cast<double>(short_total) + 0.5 * static_cast<double>(K * sym));   // the caller adds pre_len: frame 0 starts K sym / 2 after the center
        if (!cfg.follow_drift_rate) return;
        const double dt = center / sampleRate();
        if (!(dt > 0.0)) return;
        const double rmax = cap / dt;
        const double sg = kDriftSigmaScale * sigma;
        if (!dr_have_prev) { dr_var = rmax * rmax; dr_rate = 0.0; }
        const double sp = dr_have_prev ? dr_prev_sigma : sg;
        const double lo = dr_have_prev ? dr_prev_left : 0.0;
        // What the carrier moved since the last preamble: this residual less
        // what the last one left behind.
        double z = (r - lo) / dt;
        z = std::max(-rmax, std::min(rmax, z));
        const double rm = (sg * sg + sp * sp) / (dt * dt);
        const double pp = dr_var + (kDriftRateProcessFraction * rmax) * (kDriftRateProcessFraction * rmax);
        const double k = pp / (pp + rm);
        double d = k * (z - dr_rate);
        const double dmax = kDriftRateMaxChange * rmax;
        d = std::max(-dmax, std::min(dmax, d));
        dr_rate = std::max(-rmax, std::min(rmax, dr_rate + d));
        dr_var = (1.0 - k) * pp;
        dr_prev_sigma = sg;
        dr_prev_left = r - step;
        dr_have_prev = true;
        dr_applied = std::fabs(dr_rate) > kDriftRateDeadbandSigmas * std::sqrt(dr_var) ? dr_rate : 0.0;
    }

    /// v[i] *= exp(-j pi rate t^2), t = (n0 + i) / fs.
    void removeDriftChirp(ComplexBuf& v, double n0) const {
        const double fs = sampleRate();
        for (size_t i = 0; i < v.size(); ++i) {
            const double t = (n0 + static_cast<double>(i)) / fs;
            const double a = std::fmod(kPi * dr_applied * t * t, 2.0 * kPi);
            v[i] *= ComplexSample(static_cast<float>(std::cos(a)), static_cast<float>(-std::sin(a)));
        }
    }

    // ---- scratch ----
    ComplexBuf         one_sym, eq, cells, win, wk;
    std::vector<float> nv;

    // ------------------------------------------------------------------
    void build() {
        demod = std::make_unique<OFDMDemodulator>(cfg.ofdm);
        sync  = std::make_unique<OFDMSynchronizer>(cfg.ofdm);
        Nd    = demod->allocation().dataCount();
        dec   = std::make_unique<LinkFrameDecoder>(cfg.frame);
        dec->setUsePWL(cfg.use_pwl_demap);
        dep.reset();
        sfo.reset();

        if (cfg.use_mmse) {
            demod->enableMMSE();
            demod->setWienerAutoSelect(true);
        }
        // Sample-rate-offset measurement runs whether or not AFC is on: it
        // only measures. ema_alpha 0.3: light smoothing of the position
        // measurement; the resampler's loop does the rest. (Lower alpha lags
        // the ramping position and destabilises the loop; see sfo_test.cpp.)
        SROConfig sro; sro.ema_alpha = 0.30f;
        demod->enableSROTracking(sro);
        // AFC closes the SFO resampler loop and needs the phase PLL.
        sfo_active = cfg.afc;
        if (cfg.phase_tracker || cfg.afc) demod->enablePhaseTracker();
        else                              demod->disablePhaseTracker();

        // Fine timing: the pilot-phase-slope loop keeps the FFT window at the
        // middle of the cyclic prefix, the position with the most margin
        // against both delay spread and clock drift. With AFC the SFO
        // resampler's loop holds the window on the same error, so the slips
        // are only a backstop for an excursion beyond a quarter of the CP: two
        // loops acting on one error at once fight (engine measurement at +-150
        // ppm with both acting: 1,500-2,700 symbols for the rate to settle
        // within 10 %, and no convergence at all with 44-symbol codewords;
        // with the deadband, 240-440 symbols).
        if (cfg.fine_timing) {
            FineTimingConfig ft;
            if (sfo_active) ft.deadband = 0.25f * static_cast<float>(cp);
            demod->enableFineTiming(ft);
        } else {
            demod->disableFineTiming();
        }

        const double frame_s = static_cast<double>(frame_len) /
            static_cast<double>(cfg.ofdm.sample_rate ? cfg.ofdm.sample_rate : 48000u);
        no_frame_limit = std::max(kMinNoFrameFrames,
            static_cast<size_t>(std::ceil(kNoFrameSeconds / frame_s)));
    }

    void resetAll() {
        build();
        buf.clear(); rd = 0; raw.clear(); raw_rd = 0;
        pending_advance = 0; acq_scan_from = 0; searched = 0;
        wsegs.clear(); buf_abs0 = 0; fe_pending.clear();
        wide_on = false; wide_hz = 0.0; wide_step = 0.0; wide_theta = 0.0;
        resetDriftRate(0.0);
        state = CarrierRxState::Searching;
        last_loss = CarrierLockLoss::None;
        frame_count = 0; ref_power = 0.f; silent_fails = 0; consec_fail = 0;
        ever_locked = false;
        last_mode = LastMode();
        st = CarrierRxStats();
        frames.clear();
        last_cells.clear();
    }

    // ------------------------------------------------------------------
    // Wide carrier offset
    // ------------------------------------------------------------------
    double sampleRate() const {
        return static_cast<double>(cfg.ofdm.sample_rate ? cfg.ofdm.sample_rate : 48000u);
    }
    bool wideRangeOn() const { return cfg.cfo_acquisition_range_hz > 0.0; }
    /// The most the receiver's own correction (wide_hz) may reach by drift
    /// retunes: the acquisition range plus one subcarrier spacing when there is
    /// a range (the front end's channel filter is sized for the range; a signal
    /// acquired at its very edge must not be dropped by the first noisy retune,
    /// which measured 3 of 4 trials at +10 spacings with the range alone), else
    /// kCarrierDriftLimitSubcarriers.
    double driftLimitHz() const {
        const double spacing = sampleRate() / static_cast<double>(N);
        return wideRangeOn() ? cfg.cfo_acquisition_range_hz + spacing
                             : kCarrierDriftLimitSubcarriers * spacing;
    }

    /// Largest multiple-of-4 shift the estimate searches, in subcarriers: the
    /// offset is (fraction in (-2, 2]) + 4 g, and g runs to floor((r + 2) / 4)
    /// for a range of r subcarriers, which reaches r with a margin of at
    /// least half a step of 4 (an offset exactly on a fraction boundary of
    /// +-2 can be read as either neighbor).
    int wideMaxSubcarriers() const {
        const double r = cfg.cfo_acquisition_range_hz * static_cast<double>(N) / sampleRate();
        return 4 * static_cast<int>(std::floor((r + 2.0) / 4.0));
    }

    /// True when the short block ahead of the long block at `guess` measures a
    /// carrier offset beyond driftLimitHz(), with the confidence the wide
    /// estimate needs anywhere else. The estimate searches four times the
    /// limit. When it fails (too little of the short block in the window, or
    /// too little confidence) there is no answer and the preamble is not
    /// refused.
    bool offsetPastLimit(long guess) {
        if (guess < 0) return false;
        const double spacing = sampleRate() / static_cast<double>(N);
        const int reach = 4 * static_cast<int>(std::ceil(4.0 * driftLimitHz() / spacing / 4.0));
        const long s0 = std::max(0L, guess - static_cast<long>(cp + short_total));
        float f_sub = 0.f;
        if (!sync->estimateWideCFO(win, static_cast<size_t>(s0) + N / 4, reach, f_sub)) return false;
        return std::fabs(static_cast<double>(f_sub)) * spacing > driftLimitHz();
    }

    /// p[i] *= exp(-j (theta0 + step i)).
    static void rotateBlock(ComplexSample* p, size_t n, double theta0, double step) {
        for (size_t i = 0; i < n; ++i) {
            const double a = std::fmod(theta0 + step * static_cast<double>(i), 2.0 * kPi);
            p[i] *= ComplexSample(static_cast<float>(std::cos(a)),
                                  static_cast<float>(-std::sin(a)));
        }
    }

    /// Samples buf[from, size) have just entered the buffer.
    void rotateAppended(size_t from) {
        if (!wide_on || from >= buf.size()) return;
        const size_t n = buf.size() - from;
        rotateBlock(buf.data() + from, n, wide_theta, wide_step);
        wide_theta = std::fmod(wide_theta + wide_step * static_cast<double>(n), 2.0 * kPi);
    }

    /// A lock was made on a window turned back by f_hz, whose first sample was
    /// `used` samples before buf[rd] (the preamble has just been consumed):
    /// turn the buffer, its history, and everything that follows by the same
    /// phase ramp (phase 0 at the window's first sample).
    void commitWide(double f_hz, size_t used) {
        wide_hz   = f_hz;
        wide_step = 2.0 * kPi * f_hz / sampleRate();
        const size_t back  = std::min(rd, hist_keep);
        const size_t start = rd - back;
        rotateBlock(buf.data() + start, buf.size() - start,
                    wide_step * (static_cast<double>(used) - static_cast<double>(back)),
                    wide_step);
        // The window's first sample: `used` samples before buf[rd].
        wsegs.clear();
        wsegs.push_back({buf_abs0 + rd - used, 0.0, wide_step});
        wide_theta = std::fmod(wide_step * (static_cast<double>(buf.size() - rd) +
                                            static_cast<double>(used)), 2.0 * kPi);
        wide_on = true;
    }

    /// buf[start, end) is multiplied by exp(-j theta) of the ramp (undo:
    /// exp(+j theta)), theta per sample from the pieces in wsegs.
    void rampBlock(size_t start, bool undo) {
        size_t s = 0;
        for (size_t i = start; i < buf.size();) {
            const uint64_t a = buf_abs0 + i;
            while (s + 1 < wsegs.size() && wsegs[s + 1].from <= a) ++s;
            size_t end = buf.size();
            if (s + 1 < wsegs.size())
                end = std::min(end, static_cast<size_t>(wsegs[s + 1].from - buf_abs0));
            const WideSeg& g = wsegs[s];
            const double th0 = g.theta0 + g.step * static_cast<double>(
                static_cast<int64_t>(a) - static_cast<int64_t>(g.from));
            rotateBlock(buf.data() + i, end - i, undo ? -th0 : th0, undo ? -g.step : g.step);
            i = end;
        }
    }

    /// Give the buffer back as received and forget the offset (a lock was
    /// lost: the next acquisition measures it again on the raw stream).
    void clearWide() {
        if (!wide_on) return;
        const size_t back  = std::min(rd, hist_keep);
        rampBlock(rd - back, true);
        wsegs.clear();
        wide_on = false; wide_hz = 0.0; wide_step = 0.0; wide_theta = 0.0;
    }

    /// From buf[idx] on, the correction changes by delta_hz (the input is
    /// turned back by wide_hz + delta_hz): the buffered samples from idx are
    /// turned by the difference, phase continuous at idx, and so is everything
    /// that follows. A frequency step composes additively, so idx may lie
    /// before the start of later pieces of the ramp: those pieces get the same
    /// step and the phase the step has built up at their start, and the
    /// correction in force at the end of the buffer (and for every sample that
    /// enters later) changes by delta_hz as well. A first piece made here
    /// starts at the buffer's first sample with no rotation, so that undoing
    /// the ramp (clearWide) leaves the history before idx as it was received.
    void retuneFrom(size_t idx, double delta_hz, double early = 0.0) {
        if (delta_hz == 0.0) return;
        const uint64_t a0 = buf_abs0 + idx;
        const double dstep = 2.0 * kPi * delta_hz / sampleRate();
        // The step began `early` samples (a fraction) before sample idx: the
        // correction's phase at idx already holds dstep x early of it.
        const double extra = dstep * early;
        if (wsegs.empty()) wsegs.push_back({buf_abs0, 0.0, 0.0});
        if (a0 < wsegs.front().from) {
            // Before the first piece, which the history there extends. Give
            // the stretch its own piece with the first piece's step.
            const WideSeg f = wsegs.front();
            wsegs.insert(wsegs.begin(), WideSeg{a0, std::fmod(
                f.theta0 + f.step * (static_cast<double>(a0) - static_cast<double>(f.from)), 2.0 * kPi), f.step});
        }
        size_t s = 0;
        while (s + 1 < wsegs.size() && wsegs[s + 1].from <= a0) ++s;
        const WideSeg g = wsegs[s];
        const double th = std::fmod(
            g.theta0 + g.step * (static_cast<double>(a0) - static_cast<double>(g.from)), 2.0 * kPi);
        rotateBlock(buf.data() + idx, buf.size() - idx, extra, dstep);
        for (size_t t = s + 1; t < wsegs.size(); ++t) {
            wsegs[t].theta0 = std::fmod(
                wsegs[t].theta0 + dstep * (static_cast<double>(wsegs[t].from) - static_cast<double>(a0)) + extra,
                2.0 * kPi);
            wsegs[t].step += dstep;
        }
        if (g.from == a0) { wsegs[s].step += dstep; wsegs[s].theta0 = std::fmod(wsegs[s].theta0 + extra, 2.0 * kPi); }
        else wsegs.insert(wsegs.begin() + static_cast<ptrdiff_t>(s + 1),
                          WideSeg{a0, std::fmod(th + extra, 2.0 * kPi), g.step + dstep});
        wide_hz  += delta_hz;
        wide_step += dstep;
        wide_theta = std::fmod(wide_theta + dstep * static_cast<double>(buf.size() - idx) + extra, 2.0 * kPi);
        wide_on = true;
    }

    // ------------------------------------------------------------------
    // Buffers
    // ------------------------------------------------------------------
    size_t avail() const { return buf.size() - rd; }
    size_t rawAvail() const { return raw.size() - raw_rd; }

    void compact() {
        const size_t keep = std::min(rd, hist_keep);
        const size_t drop = rd - keep;
        // Only when the dropped part is at least half the buffer: each sample
        // is then moved a constant number of times, so the cost stays linear.
        if (drop >= 32768 && drop * 2 >= buf.size()) {
            buf.erase(buf.begin(), buf.begin() + static_cast<ptrdiff_t>(drop));
            rd = keep;
            buf_abs0 += drop;
            // A piece that ended before the buffer's first sample is no longer needed.
            size_t dead = 0;
            while (dead + 1 < wsegs.size() && wsegs[dead + 1].from <= buf_abs0) ++dead;
            if (dead > 0) wsegs.erase(wsegs.begin(), wsegs.begin() + static_cast<ptrdiff_t>(dead));
        }
    }

    void consume(size_t n) {
        n = std::min(n, avail());
        if (n == 0) return;
        acq_scan_from = (acq_scan_from > n) ? acq_scan_from - n : 0;
        rd += n;
        if (state == CarrierRxState::Searching) searched += n;
        compact();
    }

    void applyPending() {
        if (pending_advance == 0) return;
        const size_t d = std::min(pending_advance, avail());
        consume(d);
        pending_advance -= d;
    }

    /// Make at least `need` samples available. Without AFC everything pushed
    /// is already in buf; with AFC the raw queue goes through the SFO
    /// resampler in fixed blocks, only when the receiver needs more. False
    /// when the input does not (yet) hold that many.
    bool fill(size_t need) {
        while (avail() < need) {
            if (!sfo_active || rawAvail() < kSfoBlock) return false;
            const size_t before = buf.size();
            sfo.process(raw.data() + raw_rd, kSfoBlock, buf);
            rotateAppended(before);
            raw_rd += kSfoBlock;
            if (raw_rd == raw.size()) { raw.clear(); raw_rd = 0; }
            else if (raw_rd >= 32768 && raw_rd * 2 >= raw.size()) {
                raw.erase(raw.begin(), raw.begin() + static_cast<ptrdiff_t>(raw_rd));
                raw_rd = 0;
            }
            applyPending();
        }
        return true;
    }

    void push(const ComplexSample* s, size_t n) {
        const uint64_t first = st.samples_in;   // input index of s[0]
        st.samples_in += n;
        if (sfo_active) {
            raw.insert(raw.end(), s, s + n);
        } else {
            size_t done = 0;
            while (done < n) {
                // A front-end retune whose first sample is inside this call
                // splits it: the samples before it go in under the old ramp.
                size_t take = n - done;
                if (!fe_pending.empty() && fe_pending.front().from < first + n)
                    take = static_cast<size_t>(fe_pending.front().from - (first + done));
                if (take > 0) {
                    const size_t before = buf.size();
                    buf.insert(buf.end(), s + done, s + done + take);
                    rotateAppended(before);
                    done += take;
                }
                if (!fe_pending.empty() && fe_pending.front().from <= first + done) {
                    applyFrontEvent(buf.size(), fe_pending.front().delta_hz, fe_pending.front().early);
                    fe_pending.erase(fe_pending.begin());
                }
            }
            applyPending();
        }
    }

    /// The front end has removed delta_hz from the input starting at buf[idx]:
    /// the receiver's own correction drops by the same amount from there. A
    /// receiver that holds no lock corrects nothing, so it has nothing to
    /// drop; its next acquisition measures the offset on the stream as it
    /// arrives.
    void applyFrontEvent(size_t idx, double delta_hz, double early) {
        if (state != CarrierRxState::Locked) return;
        retuneFrom(idx, -delta_hz, early);
    }

    // ------------------------------------------------------------------
    // Timing correction (engine: applyTimingCorrection)
    // ------------------------------------------------------------------
    void applyTimingCorrection() {
        if (!cfg.fine_timing) return;
        // takeTimingCorrection() consumes the queued correction AND tells the
        // demodulator it was applied (notifyWindowShift), so its pilot memory
        // is rotated into the new timing frame. Positive = advance (drop
        // samples), negative = retard (put consumed samples back).
        shiftWindow(demod->takeTimingCorrection());
    }

    /// Move the read pointer by `corr` samples: positive advances (drops
    /// samples, putting the FFT window later), negative retards (puts consumed
    /// samples back). With `told`, the demodulator has already been told the
    /// whole move and is told back the part of a retard that could not be made.
    void shiftWindow(int corr, bool told = true) {
        if (corr > 0) {
            const size_t n = static_cast<size_t>(corr);
            const size_t d = std::min(n, avail());
            consume(d);
            pending_advance += n - d;   // dropped as soon as they arrive
        } else if (corr < 0) {
            size_t n = static_cast<size_t>(-corr);
            const size_t cancel = std::min(n, pending_advance);
            pending_advance -= cancel;
            n -= cancel;
            const size_t h = std::min({n, rd, hist_keep});
            rd -= h;
            if (h < n && told) {
                // Could not move back the whole way: tell the demodulator the
                // part that was not applied, so its bookkeeping matches.
                demod->notifyWindowShift(static_cast<int>(n - h));
            }
        }
    }

    // ------------------------------------------------------------------
    // Lock handling
    // ------------------------------------------------------------------
    void loseLock(CarrierLockLoss why) {
        if (state != CarrierRxState::Locked) return;
        state = CarrierRxState::Searching;
        last_loss = why;
        ++st.locks_lost;
        if (why == CarrierLockLoss::SignalGone) ++st.signal_gone;
        if (why == CarrierLockLoss::DriftLimit) ++st.drift_limit;
        clearWide();
        resetDriftRate(0.0);
        // The buffered samples stay: a preamble that arrived while the frames
        // were failing is in them, and acquisition scans them from the start.
        acq_scan_from = 0;
        searched = 0;
        pending_advance = 0;
        // Tell the depacketizer the stream broke: the partial packet is
        // dropped and the next container's pointer re-establishes sync. No
        // frame is counted here: every frame cut before the loss was decoded
        // and reported, and the frames that pass until the lock returns are
        // counted by acquire() from the samples consumed meanwhile.
        dep.onStreamBreak();
    }

    /// Stage 1, 1b and 2 of the engine's acquire() on a fixed window. True
    /// when something was consumed or locked (the caller may call again).
    bool acquire() {
        win.assign(buf.begin() + static_cast<ptrdiff_t>(rd),
                   buf.begin() + static_cast<ptrdiff_t>(rd + acq_window));
        const size_t W = win.size();

        auto miss = [&]() {
            // Keep one preamble-length of tail: a real preamble can straddle
            // the window boundary.
            consume(W - pre_len);
        };

        // Stage 1: the cheap delay-and-correlate on the short training
        // block decides whether a burst is here at all and where its long
        // preamble begins. One complex MAC per sample, and only a periodic
        // signal of exactly the short block's period produces its plateau, so
        // idle noise, data tails and a receiver keyed up before its
        // transmitter never latch a fake lock.
        SyncResult sr;
        long body_guess = -1;
        long wide_guess = -1;   // short-block based position for the wide-offset search
        // The plateau metric is the correlation coefficient |P|/sqrt(Ra*Rb),
        // bounded to [0, 1] for any input (so near-silence can no longer read
        // above 1, as the old |P|/R form did). kMinShortPlateau sits above the
        // 0.26-0.27 that the constant pilot comb of ordinary data reaches.
        if (sync->detectShortPreamble(win, sr, kCarrierShortReps) && sr.valid &&
            sr.timing_metric >= kMinShortPlateau) {
            body_guess = sr.timing_offset;
            wide_guess = body_guess;
        } else {
            // A plateau under kMinShortPlateau is not enough to lock on as
            // received, but with an offset range the short block it marks is
            // what the offset is measured on: at an SSB carrier's 1 % loss
            // point the plateau reads 0.37 on average (0.31 lowest of 40 noise
            // seeds, QPSK 1/2, measured) against kMinShortPlateau's 0.5, and the
            // matched filter below
            // cannot work through a whole-subcarrier offset. The wide search
            // stands on its own checks (estimate confidence, then both long
            // bodies correlating once the offset is removed).
            // (Without a range the same position serves offsetPastLimit().)
            if (sr.valid) wide_guess = sr.timing_offset;
            // Stage 1b: the long-block statistic over the positions not
            // scanned yet (every start whose K bodies lie inside the window).
            // The delay-and-correlate plateau is S/(S+N), so its 0.5
            // threshold needs a per-sample SNR near 0 dB; the matched filter
            // gathers the preamble's whole energy on the data carriers and
            // reaches much lower. Its false-alarm probability is 1e-9 a
            // position at every FFT size, and a payload symbol, which is
            // band-limited and carries a constant pilot comb, reads 1 like noise.
            const size_t span = (K - 1) * sym + N;
            if (W >= span) {
                const size_t last = W - span;
                const size_t first_new = std::min(acq_scan_from, last);
                LongBlockStat bs;
                const bool dg = det->search(win, first_new, last, K, bs);
                if (dg && bs.stat >= acq_thr)
                    body_guess = static_cast<long>(first_new) + bs.offset;
                acq_scan_from = last + 1;
            }
        }
        // The detector reports the strongest plateau in the window. A window
        // that holds two preambles (a long preamble and a short cadence at a
        // large FFT: FFT 16384 at 96 kHz fits two in the three-preamble
        // window) therefore goes to whichever of the two the noise made
        // slightly higher, and when that is the later one the frames between
        // them are never decoded (measured: 5 of 6 frames, one noise seed in
        // two). The earliest preamble is the one to take: look for another
        // plateau before the one found, and repeat.
        while (body_guess >= 0 && sr.valid) {
            const long later_start = body_guess - static_cast<long>(cp + short_total);
            if (later_start < static_cast<long>(short_total)) break;
            early_win.assign(win.begin(), win.begin() + later_start);
            SyncResult er;
            if (sync->detectShortPreamble(early_win, er, kCarrierShortReps) && er.valid &&
                er.timing_metric >= kMinShortPlateau) {
                body_guess = er.timing_offset;
                // The wide path measures the offset on the short block at
                // wide_guess and locks there: it must follow the earliest
                // preamble too, or it locks on the later of the two.
                if (wide_guess > er.timing_offset) wide_guess = er.timing_offset;
                sr = er;
            } else {
                break;
            }
        }
        if (body_guess < 0 && wide_guess < 0) { miss(); return true; }
        // A preamble found by the matched filter alone, with no usable plateau
        // before it, may sit at a position the offset has shifted (the
        // Zadoff-Chu body reads a whole-subcarrier offset as a timing shift),
        // but it still says where the short block is to within a fraction of
        // its length, which is all the offset estimate needs.
        if (wide_guess < 0 && body_guess >= 0 && wideRangeOn()) wide_guess = body_guess;
        const long guess = body_guess >= 0 ? body_guess : wide_guess;

        // The whole preamble (plus the refine window) must be inside the
        // window before it can be used; until then drop only what lies before
        // it.
        const long margin = static_cast<long>(N / 8);
        if (guess - static_cast<long>(cp) + static_cast<long>(K * sym) + margin >
            static_cast<long>(W)) {
            const long pre_start = guess - static_cast<long>(cp + short_total) - margin;
            if (pre_start <= 0) { miss(); return true; }
            consume(static_cast<size_t>(pre_start));
            acq_scan_from = 0;   // the matched filter must see this preamble again
            return true;
        }

        // A preamble whose carrier is further out than the receiver's own
        // correction can ever reach is not locked on: the long symbols are
        // Zadoff-Chu, so a whole-subcarrier offset reads as a shift in time and
        // the block is found at a wrong position (statistic 29 to 48 against 92
        // to 120 for the true block, measured), the fractional estimate sees
        // nothing wrong, and every frame then fails until the lock is lost again
        // (12 such locks cut 78 frames in a 5 Hz/s ramp past the limit). The
        // short block says how far out the carrier is.
        if (offsetPastLimit(wide_guess >= 0 ? wide_guess : body_guess)) {
            ++st.offset_refused;
            // Drop the whole preamble, not the part the usual miss keeps: its
            // tail would be found again at the next look, with the short block
            // gone from the window, and then nothing could say how far out the
            // carrier is. The block can sit up to an FFT from where the shifted
            // peak was placed.
            const size_t end = static_cast<size_t>(std::max(0L, guess)) + K * sym + N;
            consume(std::max(W - pre_len, std::min(W, end)));
            return true;
        }

        // Wide carrier offset: measured on the short block the trigger found,
        // then the preamble is tried with the input turned back by it. When that
        // finds nothing the preamble is tried as received, so a zero offset
        // that the estimate got wrong (noise) costs a second attempt, not a
        // missed preamble.
        if (wide_guess >= 0 && wideRangeOn()) {
            // One period into the block the guess marks. The guess can be off
            // by tens of samples (a plateau placed by noise, or a matched-filter
            // peak the offset shifted, which can put the block start before the
            // window); the estimate takes any N + N/4 samples inside the 2.5 N
            // block, so a start that is clamped to the window still lies in it.
            const long s0 = std::max(0L, wide_guess - static_cast<long>(cp + short_total));
            float f_sub = 0.f;
            if (sync->estimateWideCFO(win, static_cast<size_t>(s0) + N / 4, wideMaxSubcarriers(), f_sub)) {
                const double hz = static_cast<double>(f_sub) * sampleRate() / static_cast<double>(N);
                // An offset under a quarter of a subcarrier is the ordinary
                // receiver's own range: when the matched filter has already
                // found the preamble, the signal is tried as received, exactly
                // as with no range, and the estimate is not acted on.
                const bool small = body_guess >= 0 && std::fabs(f_sub) < kWideActMinSubcarriers;
                if (hz != 0.0 && !small && lockFrom(wide_guess, hz)) return true;
            }
        }
        if (body_guess >= 0 && lockFrom(body_guess, 0.0)) return true;
        miss();
        return true;
    }

    /// Stage 2 onward on the window in `win`, for a preamble whose short block
    /// the stage-1 trigger placed at `body_guess`. With wide_hz != 0 the window
    /// is turned back by that offset first (a copy; `win` is left as received),
    /// and a lock commits the same turn to the buffer and to the input that
    /// follows. True when the preamble was used or consumed (the caller may
    /// call again); false when no preamble was found, nothing consumed.
    bool lockFrom(long body_guess, double wide_hz) {
        const size_t W = win.size();
        if (wide_hz != 0.0) {
            wk = win;
            rotateBlock(wk.data(), wk.size(), 0.0, 2.0 * kPi * wide_hz / sampleRate());
        }
        const ComplexBuf& w = (wide_hz != 0.0) ? wk : win;
        // Stage 2: pin the first body with the long-block statistic in the
        // narrow window around the stage-1 estimate (N/8 each way); the whole
        // window only when that finds nothing (an estimate off by more, e.g.
        // when the window opened inside the short block, so the plateau start
        // is late by what was cut off).
        const size_t span = (K - 1) * sym + N;
        if (W < span) return false;
        const size_t last_ok = W - span;
        auto at = [&](long v) {
            return static_cast<size_t>(std::max(0L, std::min(v, static_cast<long>(last_ok))));
        };
        const long eighth = static_cast<long>(N / 8);
        LongBlockStat st1;
        size_t d = 0;
        bool found = det->search(w, at(body_guess - eighth), at(body_guess + eighth), K, st1) &&
                     st1.stat >= acq_thr;
        if (found) {
            d = at(body_guess - eighth) + static_cast<size_t>(st1.offset);
            // The block's correlation has side lobes of a quarter of its peak
            // and more at half an FFT from it; a stage-1 estimate that is late
            // by what a window opened inside the short block cut off (up to
            // the whole short block) can put such a side lobe, which clears
            // the threshold at a high SNR, in the narrow search and the block
            // itself outside it. One FFT either side holds both: the largest
            // peak there is the block.
            LongBlockStat st1b;
            if (det->search(w, at(static_cast<long>(d) - static_cast<long>(N)),
                            at(static_cast<long>(d) + static_cast<long>(N)), K, st1b) &&
                st1b.stat > st1.stat)
                d = at(static_cast<long>(d) - static_cast<long>(N)) + static_cast<size_t>(st1b.offset);
        } else {
            LongBlockStat wide;
            if (det->search(w, 0, last_ok, K, wide) && wide.stat >= acq_thr) {
                found = true;
                d = static_cast<size_t>(wide.offset);
            }
        }
        if (!found) { return false; }
        // Stage 2b: which K bodies are they? The block's K bodies are
        // identical, so a window one body early or late holds K - 1 of them
        // and reads almost as high, and noise can hand the maximum to it. The
        // two bodies at its edges decide: the one before the window against
        // the window's last, and the one after the window against its first
        // (a body before the real first one is the short block's end, a body
        // after the last is payload, both near 1 against the n_data x Es/N0 of
        // a real body). The window moves by one body while an outer body is
        // the stronger.
        for (size_t it = 0; it <= K + 1; ++it) {
            const double before = d >= sym ? det->bodyStat(w, d - sym) : 0.0;
            const double last_b = det->bodyStat(w, d + (K - 1) * sym);
            const double after  = det->bodyStat(w, d + K * sym);
            const double first_b = det->bodyStat(w, d);
            if (before > last_b) d -= sym;
            else if (after > first_b) d += sym;
            else break;
        }
        // Stage 2c: the whole block must be there at the chosen start, to
        // within half a cyclic prefix: its peak must reach the periodic-check
        // threshold (1e-4 over the positions the periodic check searches). A peak that cleared the
        // acquisition threshold by chance, or the tail of a preamble whose
        // first bodies were already consumed, fails here and the search goes on.
        // The peak of this search, the center of what the channel smeared the
        // block over, is where the window is placed.
        LongBlockStat s2;
        const size_t tol = std::max<size_t>(cp / 2, 1);
        if (!det->search(w, at(static_cast<long>(d) - static_cast<long>(tol)),
                         at(static_cast<long>(d) + static_cast<long>(tol)), K, s2) ||
            s2.stat < static_cast<double>(pcheck_thr))
            return false;
        SyncResult fr;
        fr.valid = true;
        fr.timing_offset = static_cast<int>(at(static_cast<long>(d) - static_cast<long>(tol)) +
                                            static_cast<size_t>(s2.offset));
        // Open the FFT window half a cyclic prefix BEFORE the correlation
        // peak. The peak is the centre of whatever the channel and the
        // converter filters smeared the symbol over, so a window there puts
        // the precursor half of that response into the previous symbol
        // (engine measurement on the real-IF loop with real, mostly-zero
        // payloads: 256-QAM EVM -26.5 dB at the peak against -68.7 dB cp/2
        // earlier at FFT 1024). cp/2 early is also the fine-timing loop's set
        // point, so the loop starts at zero error. The preamble is taken at
        // the same offset, so the channel estimate carries the matching phase
        // ramp.
        const long peak_long = static_cast<long>(fr.timing_offset) - static_cast<long>(cp);
        const long backoff = std::min(static_cast<long>(cp / 2), std::max(0L, peak_long));
        const long long_start = peak_long - backoff;
        if (long_start < 0 || static_cast<size_t>(long_start) + K * sym > W) {
            return false;
        }

        ComplexBuf long_syms(w.begin() + long_start,
                             w.begin() + long_start + static_cast<ptrdiff_t>(K * sym));
        const bool ok = demod->processPreamble(long_syms, PreambleUse::Acquire, K);
        // Consume everything up to AND including the preamble, so the payload
        // that follows is front-aligned for the frame loop.
        const size_t used = static_cast<size_t>(long_start) + K * sym;
        if (ok) {
            // Frames that passed while the lock was gone, whatever the reason:
            // counted from the samples consumed since (an estimate; a hole's
            // own length is unknown). The counter position is unknown after
            // any loss, so the counter tracker starts over (decodeFrame then
            // accepts the first PLS and follows it, instead of rejecting a
            // genuine jump once).
            if (ever_locked) {
                const double per_frame = static_cast<double>(frame_len) +
                    (cfg.preamble_every_frames > 0
                         ? static_cast<double>(pre_len) / cfg.preamble_every_frames : 0.0);
                const size_t n = static_cast<size_t>(
                    static_cast<double>(searched + static_cast<size_t>(long_start)) / per_frame);
                if (n > 0) {
                    dec->onFramesSkipped(static_cast<unsigned>(std::min<size_t>(n, 0x7FFFFFFFu)), dep);
                    st.frames_skipped += n;
                }
            }
            dec->reset();
            ever_locked = true;
            state = CarrierRxState::Locked;
            ++st.acquisitions;
            // This preamble marks frame 0 of the (re)acquired stream; the
            // frame loop counts from here to meet the next periodic preamble
            // at the right cadence.
            frame_count = 0;
            ref_power = 0.f;
            silent_fails = 0;
            consec_fail = 0;
            pre_pending_frame0 = true;
            // The frame starts K sym / 2 after the middle of the K long symbols.
            resetDriftRate(0.5 * static_cast<double>(K * sym));
        }
        consume(used);
        if (ok && wide_hz != 0.0) commitWide(wide_hz, used);
        return true;
    }
    bool pre_pending_frame0 = false;   ///< the next frame is frame 0 of a lock (its preamble was consumed by acquire)

    // ------------------------------------------------------------------
    // One frame
    // ------------------------------------------------------------------
    const SymbolMapper& mapperFor(uint8_t mode) {
        auto it = mappers.find(mode);
        if (it == mappers.end()) {
            const LinkMode* m = linkMode(mode);
            it = mappers.emplace(mode, std::make_unique<SymbolMapper>(m->mod)).first;
        }
        return *it->second;
    }

    const std::vector<std::vector<size_t>>& cwCellsFor(uint8_t mode, size_t codewords) {
        auto it = cw_cells.find(mode);
        if (it == cw_cells.end()) {
            std::vector<std::vector<size_t>> v(codewords);
            for (size_t k = 0; k < codewords; ++k)
                v[k] = linkCodewordCellIndices(cfg.frame, mode, k);
            it = cw_cells.emplace(mode, std::move(v)).first;
        }
        return it->second;
    }

    struct ExpectedPreamble {
        bool  present   = false;
        bool  silent    = false;   ///< absent because the samples are far below the signal's power
        float metric    = 0.f;
        int   deviation = 0;       ///< samples from where the lock put the window
    };

    /// Is the periodic preamble at buf[rd, rd + pre_len)? The long-block
    /// statistic is searched at the positions the lock set the window to (cp/2
    /// before the first body, which fine timing keeps), within check_search
    /// (the reach of two cyclic prefixes plus half an FFT, so that the side
    /// lobes of a displaced block cannot pass for it), on a copy turned back by
    /// the offset the demodulator already corrects. The preamble is present
    /// when the largest peak lies within check_reach, reaches pcheck_thr (1e-4
    /// over the positions searched) and the block is not one body out of
    /// place: a stream
    /// displaced by exactly one symbol (a dropped or repeated symbol length,
    /// which the timing loop then trims to the cyclic prefix) shows K - 1 of
    /// the bodies in the window, so the bodies at the window's edges are
    /// compared as at acquisition.
    ExpectedPreamble checkExpectedPreamble() {
        ExpectedPreamble ep;
        // The preamble, one symbol of the frame after it (a frame is at least
        // one symbol), and a cyclic prefix more for the edge-body comparison
        // when the buffer has it.
        const size_t take = std::min(pre_len + sym + cp, buf.size() - rd);
        pre_seg.assign(buf.begin() + static_cast<ptrdiff_t>(rd),
                       buf.begin() + static_cast<ptrdiff_t>(rd + take));
        double e = 0.0;
        for (size_t i = 0; i < pre_len; ++i) e += std::norm(pre_seg[i]);
        e /= static_cast<double>(pre_len);
        const double inforce = static_cast<double>(demod->fractionalCFOHz());
        if (inforce != 0.0)
            rotateBlock(pre_seg.data(), pre_seg.size(), 0.0, 2.0 * kPi * inforce / sampleRate());
        const size_t d0  = short_total + cp + cp / 2;
        const size_t tol = check_search;
        LongBlockStat bs;
        const bool have = det->search(pre_seg, d0 - tol, d0 + tol, K, bs);
        ep.metric = have ? static_cast<float>(bs.stat) : 0.f;
        if (have) {
            const size_t d = d0 - tol + static_cast<size_t>(bs.offset);
            ep.deviation = bs.offset - static_cast<int>(tol);
            // The largest peak of the wider range must be inside the reach: a
            // peak further out is a block displaced beyond what the loop moves
            // (or a side lobe of one), not this stream's preamble.
            if (static_cast<size_t>(std::abs(ep.deviation)) > check_reach) {
                ep.silent = ref_power > 0.f &&
                            e < static_cast<double>(ref_power) * std::pow(10.0, SIGNAL_GONE_DB / 10.0);
                return ep;
            }
            const double before = d >= sym ? det->bodyStat(pre_seg, d - sym) : 0.0;
            const double last_b = det->bodyStat(pre_seg, d + (K - 1) * sym);
            const double after  = det->bodyStat(pre_seg, d + K * sym);
            const double first_b = det->bodyStat(pre_seg, d);
            ep.present = ep.metric >= pcheck_thr && !(before > last_b) && !(after > first_b);
        }
        ep.silent = !ep.present && ref_power > 0.f &&
                    e < static_cast<double>(ref_power) * std::pow(10.0, SIGNAL_GONE_DB / 10.0);
        return ep;
    }
    /// Carrier offset left on the periodic preamble at buf[rd], after the
    /// receiver's own correction (the input turn-back plus the demodulator's
    /// derotation): the phase between the two long symbols (Moose), taken as
    /// the alias nearest the derotation already in force. sigma_hz is the
    /// measurement's standard deviation as the demodulator computes it from
    /// the symbols' coherence. False when the two symbols carry no energy.
    bool longSymbolResidual(double& r_hz, double& sigma_hz) const {
        const ComplexSample* a = buf.data() + rd + short_total + cp;
        const ComplexSample* b = a + sym;
        std::complex<double> corr(0.0, 0.0);
        double ea = 0.0, eb = 0.0;
        for (size_t k = 0; k + 1 < K; ++k) {   // every neighboring pair of the K bodies
            const ComplexSample* ak = a + k * sym;
            const ComplexSample* bk = b + k * sym;
            for (size_t i = 0; i < N; ++i) {
                const std::complex<double> x(ak[i]), y(bk[i]);
                corr += std::conj(x) * y;
                ea += std::norm(x);
                eb += std::norm(y);
            }
        }
        if (!(std::norm(corr) > 0.0) || !(ea > 0.0) || !(eb > 0.0)) return false;
        const double period = 2.0 * kPi / static_cast<double>(sym);    // rad per sample
        const double inforce = static_cast<double>(demod->fractionalCFOHz()) * 2.0 * kPi / sampleRate();
        double d = std::arg(corr) / static_cast<double>(sym) - inforce;
        d -= period * std::round(d / period);
        const double coh = std::min(1.0, std::abs(corr) / std::sqrt(ea * eb));
        const double inv_snr = std::max(1.0 / coh - 1.0, 1e-9);
        const double sigma = std::sqrt((inv_snr + 0.5 * inv_snr * inv_snr) / static_cast<double>((K - 1) * N)) /
                             static_cast<double>(sym);
        r_hz = d * sampleRate() / (2.0 * kPi);
        sigma_hz = sigma * sampleRate() / (2.0 * kPi);
        return true;
    }

    /// At a periodic preamble of a locked receiver, before the channel
    /// estimate is refreshed from it: measure the offset left on the long
    /// symbols and retune the correction by it, from the start of the
    /// preamble, phase continuous. Without this the fine loops carry a
    /// drifting offset as a rotation per symbol that grows until the
    /// carriers lose their orthogonality (a third of a subcarrier).
    /// A step that would take the correction past driftLimitHz() (further out
    /// than it is) is not made: the lock is dropped as DriftLimit and True is
    /// returned (nothing consumed; the caller returns, the acquisition scans
    /// these samples as received).
    bool retuneForDrift() {
        double r = 0.0, sigma = 0.0;
        if (!longSymbolResidual(r, sigma)) return false;
        const double spacing = sampleRate() / static_cast<double>(N);
        // Within three standard deviations of nothing, or dust: leave the
        // correction as it is (a clean stream stays byte for byte what it was).
        const double cap = kDriftMaxStepSubcarriers * spacing;
        if (std::fabs(r) < kDriftDeadbandSigmas * sigma || std::fabs(r) < 2e-5 * spacing) {
            updateDriftRate(r, sigma, 0.0, cap);
            return false;
        }
        const double step = std::max(-cap, std::min(cap, r));
        const double next = wide_hz + step;
        if (std::fabs(next) > driftLimitHz() && std::fabs(next) > std::fabs(wide_hz)) {
            loseLock(CarrierLockLoss::DriftLimit);
            return true;
        }
        retuneFrom(rd, step);
        ++st.drift_retunes;   // cannot be refused: a step composes with the pieces after rd
        updateDriftRate(r, sigma, step, cap);
        return false;
    }

    ComplexBuf pre_seg;
    ComplexBuf early_win;   // acquire(): the window up to a found plateau

    /// Cut, demodulate and decode one frame. False when the buffer does not
    /// hold it yet.
    bool oneFrame() {
        const bool every = cfg.preamble_every_frames > 0 && frame_count > 0 &&
                           frame_count % cfg.preamble_every_frames == 0;
        const size_t need = (every ? pre_len : 0) + frame_len;
        if (!fill(need)) return false;

        if (every) {
            // The periodic preamble must be where the count says it is. When
            // it is not, a transmit discontinuity, an unreported slip or a
            // transmitter restart has moved the stream, and everything cut by
            // counting from here is misaligned: refreshing the channel
            // estimate from these samples would overwrite a good estimate
            // with payload. Nothing is consumed: the lock is dropped and the
            // acquisition scans these very samples, where the displaced
            // preamble (or the transmitter's next one) is.
            {
                const ExpectedPreamble ep = checkExpectedPreamble();
                if (!ep.present) {
                    loseLock(ep.silent ? CarrierLockLoss::SignalGone : CarrierLockLoss::SamplesLost);
                    return true;
                }
                // The block is where the count says it is only to within the
                // loop's reach. Further off than half a cyclic prefix, the
                // window the demodulator holds has left the place the lock
                // set it (its pilot-grid timing estimate can step a whole
                // alias period at a low SNR): put it back before the channel
                // estimate is refreshed on this preamble. What follows is
                // cut at the corrected position, and the frame is re-checked.
                if (std::abs(ep.deviation) > static_cast<int>(std::max<size_t>(cp / 2, 1))) {
                    const size_t rd0 = rd, pa0 = pending_advance;
                    // The demodulator is not told: what it holds (window delay,
                    // pilot memory) belongs to the window as the lock placed
                    // it, which this move restores, and the refresh below
                    // measures the delay again from this preamble.
                    shiftWindow(ep.deviation, false);
                    if (rd == rd0 && pending_advance == pa0) {
                        loseLock(CarrierLockLoss::SamplesLost);   // no history to move back into
                        return true;
                    }
                    ++st.window_realigned;
                    return true;   // the caller comes back: the check runs again on the moved window
                }
            }
            if (retuneForDrift()) return true;
            // Refresh the channel estimate from the retransmitted preamble,
            // then consume it. The lock was never lost, so the demodulator
            // keeps what its loops have learned (PLL frequency, clock rate,
            // fine timing) and re-measures only the channel, noise and window
            // delay.
            ComplexBuf long_syms(
                buf.begin() + static_cast<ptrdiff_t>(rd + short_total),
                buf.begin() + static_cast<ptrdiff_t>(rd + pre_len));
            demod->processPreamble(long_syms, PreambleUse::Refresh, K);
            consume(pre_len);
            dr_n += static_cast<double>(pre_len);
        }
        const bool had_pre = every || pre_pending_frame0;
        pre_pending_frame0 = false;

        // Equalized cells of the whole frame, with the noise variance of each
        // cell (noiseVariancePerBin()[bin] / |H[bin]|^2, the scalar when the
        // per-bin vector is empty) taken at its own symbol.
        cells.assign(S * Nd, ComplexSample(0.f, 0.f));
        nv.assign(S * Nd, 0.f);   // 0 = erasure for the decoder
        const auto& alloc = demod->allocation();
        double power = 0.0;
        for (size_t s = 0; s < S; ++s) {
            one_sym.assign(buf.begin() + static_cast<ptrdiff_t>(rd + s * sym),
                           buf.begin() + static_cast<ptrdiff_t>(rd + (s + 1) * sym));
            for (const auto& v : one_sym) power += std::norm(v);
            if (dr_applied != 0.0) removeDriftChirp(one_sym, dr_n + static_cast<double>(s * sym));
            eq.clear();
            if (!demod->demodulate(one_sym, eq) || eq.size() != Nd) continue;
            const ComplexBuf& H = demod->channelEstimate();
            const SampleBuf& nb = demod->noiseVariancePerBin();
            for (size_t i = 0; i < Nd; ++i) {
                const size_t bin = alloc.data_indices[i];
                const float h2 = std::max(std::norm(H[bin]), 1e-12f);
                const float v = nb.empty() ? demod->noiseVariance() : nb[bin];
                cells[s * Nd + i] = eq[i];
                nv[s * Nd + i] = v / h2;
            }
        }
        power /= static_cast<double>(frame_len);
        consume(frame_len);
        dr_n += static_cast<double>(frame_len);

        const uint8_t* fb = last_mode.valid ? &last_mode.mode : nullptr;
        const LinkFrameResult r = dec->decodeFrame(cells.data(), nv.data(), cells.size(), fb, dep);
        const bool ok = r.codewords_ok > 0;

        ++st.frames;
        st.codewords    += r.codewords;
        st.codewords_ok += r.codewords_ok;
        if (!r.pls_ok) ++st.pls_failed;

        CarrierRxFrame rep;
        rep.link         = r;
        rep.had_preamble = had_pre;
        rep.power        = static_cast<float>(power);
        rep.snr_db       = demod->snrEstimate();
        rep.evm_db       = std::numeric_limits<float>::quiet_NaN();
        rep.samples      = frame_len + (had_pre ? pre_len : 0);
        if (ok) {
            last_mode.valid = true;
            last_mode.mode  = r.mode_used;
            // Equalized cells of the accepted codewords against the hard
            // decisions of the mode used.
            const SymbolMapper& mp = mapperFor(r.mode_used);
            const ComplexBuf& pts = mp.constellation();
            const auto& idx = cwCellsFor(r.mode_used, r.codewords);
            last_cells.clear();
            double err = 0.0, ref = 0.0;
            for (size_t k = 0; k < idx.size() && k < r.cw_ok.size(); ++k) {
                if (!r.cw_ok[k]) continue;
                for (size_t ci : idx[k]) {
                    const ComplexSample y = cells[ci];
                    const uint16_t d = mp.demapHard(y);
                    const ComplexSample p = pts[std::min<size_t>(d, pts.size() - 1)];
                    err += std::norm(y - p);
                    ref += std::norm(p);
                    last_cells.push_back(y);
                }
            }
            if (ref > 0.0) {
                // Floored at -120 dB so an exact loopback reads a number.
                rep.evm_db = 10.f * std::log10(
                    static_cast<float>(std::max(err / ref, 1e-12)));
            }
        }
        if (frames.size() >= kMaxFrameReports) frames.erase(frames.begin());
        frames.push_back(std::move(rep));

        // Keep the FFT window at the CP centre.
        applyTimingCorrection();

        // Close the SFO loop: drive the resampler from the window position
        // error, once per frame, with gains per OFDM symbol so the loop
        // behaves the same at every FFT size and frame length (sfo_test.cpp
        // section 6). The new ratio takes effect on the next block resampled.
        if (sfo_active) {
            sfo.trackWindow(demod->smoothedWindowOffsetSamples(),
                            static_cast<double>(frame_len + (had_pre ? pre_len : 0)),
                            static_cast<double>(sym));
        }
        ++frame_count;

        // Signal gone: failed frames far below the power of the accepted
        // ones are not a decoding problem, the transmitter has stopped. Drop
        // the lock now so the next preamble is found at once, not after the
        // no-frame limit.
        if (ok) {
            ref_power = (ref_power <= 0.f)
                ? static_cast<float>(power)
                : 0.9f * ref_power + 0.1f * static_cast<float>(power);
            silent_fails = 0;
            consec_fail = 0;
        } else {
            ++consec_fail;
            if (ref_power > 0.f &&
                power < static_cast<double>(ref_power) * std::pow(10.0, SIGNAL_GONE_DB / 10.0)) {
                if (++silent_fails >= SIGNAL_GONE_FRAMES) {
                    loseLock(CarrierLockLoss::SignalGone);
                    return true;
                }
            } else {
                silent_fails = 0;
            }
            if (consec_fail >= no_frame_limit) {
                loseLock(CarrierLockLoss::NoFrames);
                return true;
            }
        }
        return true;
    }

    // ------------------------------------------------------------------
    size_t process(const ComplexSample* samples, size_t n, size_t max_frames) {
        if (n > 0) push(samples, n);
        size_t done = 0;
        for (;;) {
            if (state == CarrierRxState::Searching) {
                if (!fill(acq_window)) break;
                acquire();
            } else {
                if (max_frames != 0 && done >= max_frames) break;
                const uint64_t before = st.frames;
                if (!oneFrame()) break;
                if (st.frames != before) ++done;
            }
        }
        // Hard cap: keep at most ~2 s of samples (a producer outpacing the
        // decode must not grow the buffer without bound). Dropping samples
        // from a locked stream is a hole in it.
        const size_t total = avail() + rawAvail();
        if (total > cap) {
            size_t excess = total - cap;
            const size_t d = std::min(excess, avail());
            if (state == CarrierRxState::Locked) loseLock(CarrierLockLoss::SamplesLost);
            consume(d);
            excess -= d;
            if (excess > 0) { raw_rd += excess; }
        }
        return done;
    }
};

// ============================================================================
// Public interface
// ============================================================================

CarrierRx::CarrierRx(const CarrierLinkConfig& cfg) : impl_(std::make_unique<Impl>(cfg)) {}
CarrierRx::~CarrierRx() = default;

size_t CarrierRx::process(const ComplexSample* samples, size_t n, size_t max_frames) {
    return impl_->process(samples, n, max_frames);
}

bool CarrierRx::pop(LinkPacket& out) { return impl_->dep.pop(out); }

std::vector<CarrierRxFrame> CarrierRx::takeFrames() {
    std::vector<CarrierRxFrame> out;
    out.swap(impl_->frames);
    return out;
}

void CarrierRx::notifySamplesLost() {
    Impl& m = *impl_;
    if (m.state == CarrierRxState::Locked) m.loseLock(CarrierLockLoss::SamplesLost);
}

void CarrierRx::dropLock() {
    Impl& m = *impl_;
    m.loseLock(CarrierLockLoss::Requested);
}

void CarrierRx::reset() {
    impl_->resetAll();
    impl_->last_loss = CarrierLockLoss::Requested;
}

CarrierRxState  CarrierRx::state() const { return impl_->state; }
CarrierLockLoss CarrierRx::lastLockLoss() const { return impl_->last_loss; }
CarrierRx::LastMode CarrierRx::lastMode() const { return impl_->last_mode; }
size_t CarrierRx::buffered() const { return impl_->avail() + impl_->rawAvail(); }

const CarrierLinkConfig&    CarrierRx::config() const { return impl_->cfg; }
const SubcarrierAllocation& CarrierRx::allocation() const { return impl_->demod->allocation(); }
const CarrierRxStats&       CarrierRx::stats() const { return impl_->st; }
const LinkDepacketizerStats& CarrierRx::packetStats() const { return impl_->dep.stats(); }
float CarrierRx::snrDb() const { return impl_->demod->snrEstimate(); }
float CarrierRx::cfoHz() const {
    return static_cast<float>(impl_->fe_hz + impl_->wide_hz) + impl_->demod->fractionalCFOHz() +
           impl_->demod->trackedFreqHz();
}
double CarrierRx::coarseOffsetHz() const { return impl_->wide_hz; }
float CarrierRx::wideCfoHz() const { return static_cast<float>(impl_->wide_hz); }

void CarrierRx::frontEndRetuned(double delta_hz, uint64_t from_sample, double early_samples) {
    Impl& m = *impl_;
    if (!std::isfinite(delta_hz))
        throw std::invalid_argument("frontEndRetuned: the shift must be a finite number of Hz");
    if (!(early_samples >= 0.0 && early_samples < 1.0))
        throw std::invalid_argument("frontEndRetuned: early_samples must be at least 0 and less than 1");
    if (m.sfo_active)
        throw std::invalid_argument(
            "frontEndRetuned: not available with afc on (the sample-rate resampler changes "
            "the sample count, so an input sample index no longer says where a sample is)");
    const uint64_t now = m.st.samples_in;
    if (from_sample > now) {
        // Not pushed yet: applied when the sample arrives. Kept in order.
        auto it = m.fe_pending.begin();
        while (it != m.fe_pending.end() && it->from <= from_sample) ++it;
        m.fe_pending.insert(it, Impl::FrontEvent{from_sample, delta_hz, early_samples});
    } else {
        // Already pushed: the buffered samples from there on are corrected.
        // The oldest sample that may still be corrected: the history kept
        // before the read position, the stretch a timing correction can put
        // back. Anything older has been demodulated and cannot change.
        const uint64_t oldest = m.buf_abs0 + (m.rd - std::min(m.rd, m.hist_keep));
        if (from_sample < oldest)
            throw std::invalid_argument(
                "frontEndRetuned: from_sample is before the oldest input the receiver still holds");
        if (m.state == CarrierRxState::Locked)
            m.retuneFrom(static_cast<size_t>(from_sample - m.buf_abs0), -delta_hz, early_samples);
    }
    m.fe_hz += delta_hz;
}
double CarrierRx::driftLimitHz() const { return impl_->driftLimitHz(); }
double CarrierRx::driftRateHzPerS() const { return impl_->dr_applied; }
float CarrierRx::preambleCheckThreshold() const { return impl_->pcheck_thr; }
double CarrierRx::searchRangeHz() const {
    return impl_->state == CarrierRxState::Searching ? impl_->cfg.cfo_acquisition_range_hz : 0.0;
}
float CarrierRx::clockPpm() const {
    // A RATE: the SFO loop's estimate (its integral term) when it is running,
    // the demodulator's measured drift otherwise. The pilot-slope window
    // POSITION error goes to ~0 once the loop is locked whatever the real
    // offset is, so it is only the loop's error input, never the readout.
    return impl_->sfo_active ? static_cast<float>(impl_->sfo.rateEstimatePpm())
                             : impl_->demod->clockRatePpm();
}
float CarrierRx::windowDelaySamples() const { return impl_->demod->windowDelaySamples(); }
const ComplexBuf& CarrierRx::channelEstimate() const { return impl_->demod->channelEstimate(); }
const ComplexBuf& CarrierRx::lastCells() const { return impl_->last_cells; }
const OFDMDemodulator& CarrierRx::demodulator() const { return *impl_->demod; }

} // namespace gw
