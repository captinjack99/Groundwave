/**
 * @file carrier_rx.cpp
 * @brief CarrierRx: acquisition, frame cutting by counting, and the stream
 *        decoder, on complex-baseband samples at the carrier's OFDM rate.
 *
 * The stages, thresholds, and loops of acquisition and tracking are those the
 * GUI engine's receive chain had before they moved into the library. A frame is
 * a fixed number of symbols, counted from the preamble, and its equalized cells
 * go to AirLayeredDecoder, which decodes uniform and layered modes. A container
 * of either layer confirms a lock; whatever decides about the lock from then on
 * reads the strong layer only.
 */

#include "carrier_link.hpp"
#include "air_control.hpp"
#include "air_pilot_reader.hpp"
#include "air_search.hpp"
#include "air_status.hpp"
#include "air_tune_in.hpp"
#include "far_count.hpp"
#include "fft_engine.hpp"
#include "float_env.hpp"
#include "layer_cells.hpp"
#include "pair_tracker.hpp"

#include "sfo_resampler.hpp"
#include "symbol_mapper.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <utility>

namespace gw {

namespace {

/// The long block (K identical covered Zadoff-Chu symbols) is found, aligned,
/// and checked with PreambleSearch's statistic: the coherent sum of the K body
/// correlations over a phase grid, normalized by the energy on the data
/// carriers, so noise and band-limited payload both read 1 and a real block
/// reads about K x n_data x Es/N0. Acquisition thresholds come from the
/// search's own false-alarm probabilities (kAcquirePfaA, kAcquirePfaS); the
/// periodic check is at 1e-4 over the 2 S + 3 positions
/// (S = carrierPreambleCheckSearch) it searches.
constexpr double kCheckPfa   = 1e-4;

/// Far-end count (farLook): a look is taken when the padded short part before
/// the run's first body reaches ln((16 + K)(2T + 1) / kFarShortPfa), and its
/// first two bodies (bodies under every count) sum to kFarBodyGate.
constexpr double kFarShortPfa = 1e-5;
constexpr double kFarBodyGate = 6.0;

/// A lock on a signal that has ended is over within this time where no preamble
/// is due to say so, and a little for the frame in hand: within 2 s. One that
/// comes back sooner, out of a dip in the road, keeps its lock: tuning in again
/// would take longer than that dip. Never sooner than after two frames without
/// it, which is later than this on the longest frames (1.5 s): the first frame
/// of a lock beside an interferer can read as nothing.
constexpr double kSignalAwaySeconds = 1.9;
/// The declared word, added up over the frames since the pilots last read as it,
/// has shown itself again when the sum is this many times what noise leaves of
/// it: once in 30,000 on noise.
constexpr double kPilotsAliveSigmas = 4.0;
/// What one frame's word must say by itself before the place in front of it
/// tells what the station sends: once in 200 on noise.
constexpr double kPilotsShowSigmas = 2.5;

/// Signal gone: SIGNAL_GONE_FRAMES consecutive frames that failed AND whose
/// samples carry less than SIGNAL_GONE_DB of the power the last accepted
/// frames had (a running mean over accepted frames) drop the lock at once,
/// which is a key-off, a squelch that closed, or a cable pulled, not a weak
/// signal (a signal 20 dB down is not one the receiver was decoding). The
/// buffered samples are kept, so a preamble that has already arrived is found
/// by the next acquisition. (Engine values, unchanged.)
constexpr int   SIGNAL_GONE_FRAMES = 3;
constexpr float SIGNAL_GONE_DB     = -20.f;

// Stream air interface: this many periodic preambles missed in a row end the
// lock, or the attempt. One can fall into a fade while the pilots still read;
// a lock whose timing is dead can go on reading its word, so the word does not
// decide.
constexpr uint32_t kAirPreamblesMissedLimit = 2;

/// And, with the pilots followed, no sooner than this many frames in a row have
/// decoded nothing. On SSB two preambles are two frames: an interferer that
/// comes on hides them before its noise is known, and beside it the lock, once
/// lost, does not come back.
constexpr uint32_t kUndecodedFramesLimit = 3;
/// And this many codewords in a row have failed: in the lowest mode one takes
/// three frames and a half.
constexpr uint32_t kUndecodedWordsLimit = 2;
/// Codewords in a row that must fail before the paths of a lock that has decoded
/// are doubted, and others looked for by the data carriers' power.
constexpr uint32_t kPathsDoubtedWords = 4;

/// The look beside the lock (see CarrierRx::process). It begins after this many
/// frames in a row that failed, when the pilots of as many frames in a row, and
/// their sum, read as another mode's word.
constexpr uint32_t kLookFailedFrames = 2;
/// Otherwise it begins this long after the last decoded codeword, and again
/// after the longer waits when the last look confirmed what the lock holds.
constexpr double kLookWaitSeconds[] = {10.0, 20.0, 40.0, 60.0};
/// Preambles found within this many frames of the present one stay in the
/// buffer. Two frames in a row have failed at most this late after a change of
/// mode: the frames the interleaver spans on the plans measured (up to 6), and
/// two more.
constexpr size_t kLookBehindFrames = 8;
/// Frames a look reads for each frame the lock cuts. A look that begins behind
/// catches up in a few frames, and no one call does all of its work.
constexpr uint32_t kLookPace = 4;
/// After the second look in a row that confirmed nothing, the next one waits as
/// long as the last one read, after the third twice as long, and so on up to
/// this many times, and never longer than kLookPauseSeconds. Preambles whose
/// pilots never give a word (another transmission's, or a level far too low)
/// would otherwise keep a look running all the time.
constexpr uint64_t kLookPauseMost = 4;
constexpr double kLookPauseSeconds = 10.0;
/// Frame boundaries read together when the lock's counter is checked for the
/// clock loop.
constexpr size_t kCounterSteps = 3;
/// Frame attempts in a row that return without cutting a frame (window
/// realignments and carrier retunes each take one) before the lock is judged
/// stalled. A healthy periodic-preamble check takes only a few.
constexpr size_t kStallSteps = 64;

/// Samples taken from the raw queue per SFO-resampler call. A fixed size, so
/// the instants at which the resampler ratio is read do not depend on how the
/// caller chunks its input.
constexpr size_t kSfoBlock = 256;

constexpr double kPi = 3.14159265358979323846;

/// Carrier-offset check at a lock (bodyResidualSc). The search's offset is the
/// peak of its scan of the coherent metric on the active bins, and the check
/// scans the same bins in steps of kResidualStepSc on the samples as the lock
/// turned them back: it moves the lock's offset to the peak when the coherent
/// metric there is at least kResidualGainMin times the metric at the offset the
/// search gave. Measured against the search as it is (4000 locks a plan at mode
/// 48's loss point, -4.37 dB, true offset 0): the largest ratio on a lock the
/// search got right is 1.007 on the SSB plan and 1.014 on FFT 64, and none of
/// the 8001 locks was wrong. The earlier search, whose first stage was a
/// full-band estimate, put 7 of 4000 SSB locks 0.07 subcarrier or more off,
/// at ratios 1.21 to 2.02; 1.1 lies between the two, a factor 1.08 over the
/// largest right lock and 1.1 under the smallest wrong one that was seen. A
/// corrected offset outside the accept range refuses the lock.
constexpr double kResidualStepSc  = 0.02;
constexpr double kResidualGainMin = 1.1;

/// Drift retune at a periodic preamble (retuneForDrift): the residual offset is
/// measured on the two long symbols (the phase between them, range +-0.44
/// subcarrier) and acted on when it is more than kDriftDeadbandSigmas of the
/// measurement's predicted standard deviation. The correction then moves by at
/// most kDriftMaxStepSubcarriers of a subcarrier spacing beyond what the drift
/// followed so far explains: what the last retune left, and the followed rate
/// times the time since the last preamble that was measured, when the reading
/// shows at least half of that movement. A steady drift is
/// followed whatever the interval, over a missed preamble too, and one bad
/// reading moves the correction off its path no further than the cap.
/// Measured on the SSB plan (FFT 256 at 8 kHz, spacing 31.25 Hz, QPSK 1/2, 220
/// preambles a level, fixed offsets, no drift, retunes allowed): the residual
/// had a standard deviation of 0.43 Hz at the 1 % loss point plus 3 dB (the
/// predicted figure averaged 0.32 Hz), 0.73 Hz at the 1 % point (0.51 Hz) and
/// 0.85 Hz at 1 dB below it (0.61 Hz), largest value 2.34 Hz (0.075 subcarrier).
/// The cap of 0.15 subcarrier (4.7 Hz here) is twice that largest value, so one
/// wild estimate moves the correction by no more than half of the 0.25 to 0.33
/// subcarrier of residual at which frames failed before the retune existed.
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
/// filter's model (the process noise) and may move by at most
/// kDriftRateMaxChange of it at one update, where the bound is
/// kDriftMaxStepSubcarriers per interval. The rate itself may build up over
/// several preambles to kDriftMaxRateSubcarriers per interval, just inside the
/// +-0.44 subcarrier the long symbols can tell apart: past that a drift
/// outruns the first interval after a lock, before any rate is known. It is
/// applied only when it is more than kDriftRateDeadbandSigmas of its own
/// posterior standard deviation from zero.
constexpr double kDriftSigmaScale = 1.5;
constexpr double kDriftRateProcessFraction = 0.25;
constexpr double kDriftRateMaxChange = 1.0;
constexpr double kDriftMaxRateSubcarriers = 0.4;
constexpr double kDriftRateDeadbandSigmas = 3.0;

constexpr double kOtherWordClear = 8.0;     // another word this many times the noise better than the lock's: 1 noise frame in 50

/// The filter of offset and rate (offsetRead), in subcarriers, a second, and
/// shares of the largest rate followed.
constexpr double kOffsetAtLock = 0.05;      ///< error of the offset a lock comes with
constexpr double kOffsetWander = 0.003;     ///< random walk of the offset in a second
constexpr double kRateWander = 0.03;        ///< of the rate
constexpr double kOffsetFarSigmas = 4.0;
constexpr double kOffsetSmall = 0.01;       ///< below this the carriers leak less than -35 dB into each other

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
// tests/carrier_link_test_common.hpp). At the new level 0.25, 0.20, 0.15, and 0.12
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
        K           = cfg.air.preamble_long_syms;
        // Where the long block starts in a preamble. The short block is padded
        // backward to whole symbols; the search looks for its last
        // kCarrierShortReps periods and the long symbols.
        long_off    = static_cast<size_t>(kAirPreambleShortSymbols) * sym;
        pre_len     = long_off + K * sym;
        {
            const double spacing = static_cast<double>(cfg.ofdm.sample_rate ? cfg.ofdm.sample_rate : 48000u) /
                                   static_cast<double>(N);
            // Accept range R_acc: the acquisition range when there is one, else
            // the drift limit. The search reaches kSearchGuardSubcarriers past it.
            acc_range_sc = cfg.cfo_acquisition_range_hz > 0.0 ? cfg.cfo_acquisition_range_hz / spacing
                                                              : kCarrierDriftLimitSubcarriers;
            // A lock may not start beyond what the receiver's own correction can
            // hold: the accept range plus half a subcarrier, and never more than
            // driftLimitHz() (without a range the two are 16 and 16.5; a lock at
            // 16.2 would be dropped by the first drift retune).
            accept_sc = std::min(acc_range_sc + 0.5, driftLimitHz() / spacing);
            psearch = std::make_unique<PreambleSearch>(cfg.ofdm, K, acc_range_sc + kSearchGuardSubcarriers);
        }
        check_reach  = carrierPreambleCheckReach(cfg.ofdm);
        check_search = carrierPreambleCheckSearch(cfg.ofdm);
        pcheck_thr   = static_cast<float>(psearch->thresholdCheck(kCheckPfa, static_cast<double>(2 * check_search + 3)));
        S           = static_cast<size_t>(cfg.air.frame.symbols);
        frame_len   = S * sym;
        hist_keep   = std::max<size_t>(64, 2 * cp);
        // Acquisition looks at a fixed window, so what it finds does not
        // depend on how the caller chunks its input. After a miss the window
        // advances by half a preamble and keeps the overlap that holds one
        // whole preamble. A preamble is therefore found at most half a
        // preamble after its end: the level control ahead of the receiver
        // holds its gain only once the lock is reported, and with a window
        // of three preambles (advance of two) the first frame of a burst
        // passed through its still moving gain, 3 of 29 first frames of
        // 64-QAM 2/3 undecoded at 30 dB in the engine's burst test.
        acq_window  = psearch->windowOverlap() + std::max<size_t>((short_total + K * sym) / 2, 1);
        // The buffer must be able to hold what the receiver waits for: the
        // acquisition window while searching, a frame and its preamble while
        // locked. A producer that outpaces the decode is cut at the cap, so
        // the cap is 2 s of samples or two of those needs, whichever is more
        // (a fixed 2 s never decoded a frame longer than that, and never
        // filled the window of FFT 8192 at 48 kHz).
        const size_t two_s = static_cast<size_t>(cfg.ofdm.sample_rate ? cfg.ofdm.sample_rate : 48000u) * 2;
        cap         = std::max(two_s, 2 * std::max(acq_window, pre_len + frame_len) + kSfoBlock);
        {
            // An attempt holds every sample from its preamble on until the lock
            // is confirmed or given up: 20 frames and the preambles among them.
            // The cap is that much and two more frames with their preambles, or
            // an attempt on a long frame would be cut off by it.
            const size_t longest = (kAirAcquireEndFrames * S +
                (1 + (kAirAcquireEndFrames - 1) / std::max<size_t>(cfg.air.preamble_every_frames, 1)) *
                (static_cast<size_t>(kAirPreambleShortSymbols) + K)) * sym;
            hold_limit = kAirHoldMaxBytes / sizeof(ComplexSample);
            cap        = std::max(cap, std::min(longest, hold_limit) + 2 * (pre_len + frame_len));
            // The buffer is given its size once: what is unconsumed (the cap),
            // what is kept before it, and one part of a call to process().
            call_part  = two_s / 2;
            buf.reserve(cap + acq_window + 2 * hist_keep + farHistory() + call_part + searchHistory());
            for (FarWait& w : far_wait) w.x.reserve(farSpan());
        }
        {
            // One preamble seen again lies within the longest run of itself;
            // two preambles are a preamble interval of frames apart at least.
            const uint64_t between = static_cast<uint64_t>(cfg.air.preamble_every_frames) * frame_len;
            const uint64_t span = std::min<uint64_t>((kAirPreambleShortSymbols + kFarCountMaxK) * sym,
                                                     between + (kAirPreambleShortSymbols + 1) * sym);
            const uint64_t fs = cfg.ofdm.sample_rate ? cfg.ofdm.sample_rate : 48000u;
            far_same = span;
            far_count.emplace(K, span, std::max<uint64_t>(20 * fs, 6 * (between + pre_len)));
        }
        build();
    }

    // ---- configuration ----
    CarrierLinkConfig cfg;
    size_t N = 0, cp = 0, sym = 0, short_total = 0, long_off = 0, pre_len = 0;
    size_t S = 0, frame_len = 0, hist_keep = 0, cap = 0, acq_window = 0;
    size_t hold_limit = 0;       ///< stream air interface: most samples after its preamble an attempt may need
    size_t call_part = 0;        ///< stream air interface: samples of a call taken at a time
    size_t Nd = 0;
    size_t K = 2;                ///< long symbols in the preamble
    double acc_range_sc = 0.0;   ///< accept range R_acc, subcarriers
    double accept_sc = 0.0;      ///< largest |offset| a confirmed preamble is locked on at, subcarriers
    size_t check_reach = 0;   ///< samples either side of the expected block start a periodic check accepts the peak at
    size_t check_search = 0;  ///< samples either side of it the check computes the statistic over
    float  pcheck_thr = 0.f;    ///< long-block statistic that a periodic preamble must reach
    std::unique_ptr<PreambleSearch> psearch;
    bool   sfo_active = false;

    // ---- components ----
    std::unique_ptr<OFDMDemodulator>  demod;
    std::unique_ptr<OFDMSynchronizer> sync;
    SFOResampler                      sfo;
    LinkDepacketizer                  dep;        ///< the strong layer's packets, or a uniform mode's
    LinkDepacketizer                  dep_weak;
    PairTracker                       pairs{dep, dep_weak};
    AirStereoRule                     stereo;

    // ---- sample buffers ----
    // buf holds samples at the OFDM rate; [rd, size) is unconsumed and the
    // hist_keep samples before rd are kept so a negative timing correction can
    // put them back. raw holds input not yet through the SFO resampler (used
    // only with AFC).
    ComplexBuf buf;
    size_t     rd = 0;
    ComplexBuf raw;
    size_t     raw_rd = 0;
    uint64_t   raw_abs0 = 0;          ///< samples dropped from the front of raw so far
    /// One block that went through the resampler: where its output starts (as
    /// buf_abs0 counts), where its input starts (as raw_abs0 counts), and the
    /// resampler as it was before it.
    struct ResampledBlock { uint64_t out; uint64_t in; SFOResampler before; };
    std::deque<ResampledBlock> blocks;   ///< stream air interface: the blocks the held part of buf came from
    size_t     pending_advance = 0;   ///< timing advance the buffer could not yet satisfy
    size_t     stall_consumed = 0;    ///< samples consumed while locked since the last frame cut or lock
    size_t     stall_steps = 0;       ///< frame attempts that returned without cutting a frame since the last cut or lock
    bool       guard_input = true;    ///< screen input samples (test seam turns it off)
    bool       guard_state = true;    ///< check estimators for non-finite values (test seam turns it off)
    ComplexBuf screened;              ///< input copy with rejected samples replaced
    size_t     acq_scan_from = 0;     ///< matched-filter positions before this are scanned
    size_t     searched = 0;          ///< samples consumed since the lock was lost
    // Look-back after frames that decode nothing (see lookBack()).
    bool       lb_hold_on = false;    ///< compact() keeps the samples from lb_hold_abs on
    uint64_t   lb_hold_abs = 0;       ///< absolute index of the oldest sample the look-back may still need
    size_t     lb_run = 0;            ///< frames in a row that decoded nothing, the first of them not reading as the word
    uint64_t   lb_from_abs = 0;       ///< start of the first frame of the run
    uint64_t   lb_done_abs = 0;       ///< samples before this have been searched
    size_t     looked_back = 0;       ///< samples looked back over since process() last took account of them
    std::vector<uint64_t> lb_pre;     ///< starts of the frames of the run that carried a periodic preamble
    // The run also starts at a missed preamble.
    uint64_t   miss_from_abs = 0;     ///< end of the last preamble found
    uint64_t   frame_prev_abs = 0;    ///< start of the frame before the present one
    uint32_t   miss_run = 0;          ///< periodic preambles missed in a row, no frame read and decoded between
    uint32_t   undecoded_words = 0;   ///< codewords of this lock that failed since the last one that decoded
    uint32_t   undecoded = 0;         ///< frames of this lock in a row in which no codeword decoded
    bool       lock_decoded = false;  ///< a codeword of this lock has decoded
    uint64_t   weak_ok_at = 0;        ///< where the last frame ended in which one of the weak layer did
    uint32_t   tune_miss_run = 0;     ///< the count of missed preambles inside an attempt

    // ---- receive state ----
    CarrierRxState  state = CarrierRxState::Searching;
    CarrierLockLoss last_loss = CarrierLockLoss::None;
    size_t          frame_count = 0;
    float           ref_power = 0.f;
    int             silent_fails = 0;
    bool            ever_locked = false;
    LastMode        last_mode;
    CarrierRxStats  st;
    std::vector<CarrierRxFrame> frames;
    ComplexBuf      last_cells;

    // ---- per-mode cache (hard decisions) ----
    std::map<uint8_t, std::unique_ptr<SymbolMapper>>        mappers;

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
    uint64_t turned_from = 0;   ///< first sample the correction was applied to, absolute; of use while wide_on
    double fe_hz      = 0.0;    ///< net shift the front end reports having removed (frontEndRetuned)

    /// Front-end retunes whose first sample has not been pushed yet, oldest first.
    struct FrontEvent { uint64_t from; double delta_hz; double early; };
    std::vector<FrontEvent> fe_pending;

    /// Absolute stream index (as buf_abs0 + index) of every front-end step
    /// applied since the symbols were last demodulated past it: a symbol whose
    /// body holds one is marked to the demodulator (markDiscontinuity).
    std::vector<uint64_t> disc_marks;
    /// A step is taken to hold the symbols whose body is within half a cyclic
    /// prefix of it: the front end's filter smears a step over some tens of
    /// samples either side, and a step in a prefix reaches the next body.
    uint64_t discGuard() const { return static_cast<uint64_t>(cp / 2); }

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

    // The offset and its rate, by the pilots of every frame and the long
    // symbols of every preamble: a Kalman filter of the two. The offset is the
    // one over wide_hz, so what moves that knowingly leaves the state alone.
    double fo_hz = 0.0, fo_rate = 0.0;              ///< at fo_at
    double fo_p00 = 0.0, fo_p01 = 0.0, fo_p11 = 0.0;
    double fo_at = -1.0;                            ///< absolute sample; below 0: nothing read in this lock
    int    fo_odd = 0;                              ///< readings in a row far off to one side
    double fo_odd_at = 0.0;                         ///< absolute sample of the first of them
    double dr_phase = 0.0;                          ///< phase the chirps before the one in force ended with
    double spacingHz() const { return sampleRate() / static_cast<double>(N); }
    /// The steepest drift followed. The pilots read the offset every frame whatever
    /// preambles are sent, so it goes by the plan's places for one, not by those
    /// the station fills.
    double rateLimit() const {
        return kDriftMaxRateSubcarriers * spacingHz() * sampleRate() / static_cast<double>(cfg.air.preamble_every_frames * frame_len + pre_len);
    }
    /// The offset over wide_hz at the absolute sample `at`.
    double offsetAt(double at) const { return fo_at < 0.0 ? 0.0 : fo_hz + fo_rate * (at - fo_at) / sampleRate(); }

    /// The offset over wide_hz was read as `z`, `sigma` its error, at sample `at`.
    void offsetRead(double at, double z, double sigma) {
        const double sc = spacingHz(), lim = rateLimit();
        if (fo_at < 0.0) {
            // The lock's own reading was that of its preamble.
            fo_hz = fo_rate = 0.0; fo_at = std::min(at, static_cast<double>(buf_abs0 + rd) - dr_n); fo_odd = 0;
            fo_p00 = kOffsetAtLock * sc * kOffsetAtLock * sc; fo_p01 = 0.0;
            fo_p11 = cfg.follow_drift_rate ? 0.25 * lim * lim : 0.0;
        }
        const double dt = std::max(0.0, (at - fo_at) / sampleRate());
        const double qf = kOffsetWander * sc, qr = cfg.follow_drift_rate ? kRateWander * lim : 0.0;
        fo_hz += fo_rate * dt; fo_at = std::max(at, fo_at);
        fo_p00 += dt * (2.0 * fo_p01 + dt * fo_p11) + dt * (qf * qf + dt * dt * qr * qr / 3.0);
        fo_p01 += dt * fo_p11 + 0.5 * dt * dt * qr * qr;
        fo_p11 += dt * qr * qr;
        const double floor = 2e-5 * sc;
        const double r2 = sigma * sigma + floor * floor, y = z - fo_hz;
        // A reading far off is a bad one, and counts for no more than one just
        // short of that. Three in a row to the same side are not bad readings, nor
        // are two a second or more apart (long frames, few preambles): the offset
        // has moved, and its rate is as open as at the lock.
        const double far = kOffsetFarSigmas * std::sqrt(fo_p00 + r2);
        double seen = y;
        if (std::fabs(y) > far) {
            fo_odd = y > 0.0 ? std::max(fo_odd, 0) + 1 : std::min(fo_odd, 0) - 1;
            if (std::abs(fo_odd) == 1) fo_odd_at = at;
            if (std::abs(fo_odd) >= 3 || (std::abs(fo_odd) == 2 && at - fo_odd_at >= sampleRate())) {
                fo_p00 += y * y; fo_odd = 0;
                fo_p01 = 0.0; fo_p11 = cfg.follow_drift_rate ? 0.25 * lim * lim : 0.0;
            } else seen = std::copysign(far, y);
        } else fo_odd = 0;
        const double s = fo_p00 + r2, k0 = fo_p00 / s, k1 = fo_p01 / s;
        fo_hz += k0 * seen;
        fo_rate = std::max(-lim, std::min(lim, fo_rate + k1 * seen));
        fo_p11 = std::max(0.0, fo_p11 - k1 * fo_p01);
        fo_p01 *= 1.0 - k0;
        fo_p00 *= 1.0 - k0;
    }

    /// The correction from buf[rd] on is brought to the offset read. False when
    /// that would take it past the drift limit: the lock is dropped.
    bool followOffset() {
        if (fo_at < 0.0) return true;
        const double sc = spacingHz(), fs = sampleRate(), at = static_cast<double>(buf_abs0 + rd);
        const double rate = std::fabs(fo_rate) > kDriftRateDeadbandSigmas * std::sqrt(fo_p11) ? fo_rate : 0.0;
        // The samples themselves are brought to the offset in the middle of the
        // frame ahead, and the chirp turns about that: the preamble search and
        // the slip check read the samples as they are.
        const double t = dr_n / fs, half = 0.5 * static_cast<double>(frame_len) / fs;
        const double now = fo_hz + rate * (at - fo_at) / fs, jump = now - dr_applied * t, want = now + rate * half;
        // Left alone while it is neither clear of the reading's own error nor
        // large enough to matter to the carriers.
        const double sd = kDriftDeadbandSigmas * std::sqrt(fo_p00) + 2e-5 * sc, small = kOffsetSmall * sc;
        const bool off = std::fabs(jump) > std::min(sd, small);
        const bool turned = (rate == 0.0) != (dr_applied == 0.0) || std::fabs(rate - dr_applied) * 2.0 * half > 0.1 * small;
        const bool ran = rate != 0.0 && std::fabs(want) > small;
        if (!off && !turned && !ran) return true;
        const double next = wide_hz + want;
        if (std::fabs(next) > driftLimitHz() && std::fabs(next) > std::fabs(wide_hz)) { loseLock(CarrierLockLoss::DriftLimit); return false; }
        dr_phase = std::fmod(dr_phase + kPi * dr_applied * t * t - kPi * rate * half * half, 2.0 * kPi);
        retuneFrom(rd, want);
        demod->notifyRetune(jump);
        retunes.push_back({buf_abs0 + rd, want});
        ++st.drift_retunes;
        fo_hz -= want;
        dr_n = -half * fs; dr_applied = rate;
        return true;
    }

    /// The offset left on the preamble at buf[rd] is read.
    void readPreambleOffset() {
        double r = 0.0, sigma = 0.0;
        const double at = static_cast<double>(buf_abs0 + rd) + static_cast<double>(long_off + cp) + 0.5 * static_cast<double>(N + (K - 1) * sym);
        if (longCarrierResidual(rd, static_cast<double>(demod->fractionalCFOHz()), r, sigma, offsetAt(at)))
            offsetRead(at, r, std::hypot(kDriftSigmaScale * sigma, demod->fadeTurnHz(K - 1)));
    }

    void resetDriftRate(double n_at_frame_start) {
        fo_at = -1.0; dr_phase = 0.0; fo_odd = 0; fo_hz = fo_rate = 0.0;
        dr_n = n_at_frame_start;
        dr_rate = 0.0; dr_var = 0.0; dr_applied = 0.0;
        dr_have_prev = false; dr_prev_sigma = 0.0; dr_prev_left = 0.0;
    }

    /// Seconds from the last measured preamble to the one at buf[rd], between
    /// the centers of their long symbols.
    double sinceMeasured() const {
        return (dr_n + static_cast<double>(long_off) + 0.5 * static_cast<double>(K * sym)) / sampleRate();
    }

    /// Samples from one periodic preamble to the next.
    size_t preambleCadence() const {
        const size_t every = preambleEvery();
        return every > 0 ? every * frame_len + pre_len : kAirSuperframeFrames * frame_len;   // none: once a superframe
    }

    // Which preambles the station sends, by what stood at the last place of each
    // kind that showed it. Only an expectation: preamblePlace() decides at every
    // frame with f mod P_pre = 0 for itself. A beacon until seen otherwise.
    bool sent_mid  = false;    ///< before those within the superframe
    bool sent_zero = true;     ///< before frame 0
    bool zero_heard = false;   ///< a frame 0 has shown which; until then it is a guess
    bool place_showed = false; ///< the pilots stood out at the last place, whatever word they carry
    bool place_open = false;   ///< the last place showed neither, and no frame since has shown its pilots
    int  heard_mid = -1, heard_zero = -1;   ///< read at a place, for the signal to bear out; -1: nothing
    /// Frames from one expected preamble to the next; 0: none is.
    size_t preambleEvery() const { return sent_mid ? cfg.air.preamble_every_frames : sent_zero ? kAirSuperframeFrames : 0; }
    /// Whether a preamble is expected before the frame with counter `f`.
    bool preambleDue(uint64_t f) const { const size_t every = preambleEvery(); return every > 0 && f % every == 0; }
    /// Whether only the pilots can tell that the signal has ended: no preamble is
    /// due for kSignalAwaySeconds from the frame with counter `f` on.
    bool pilotsAlone(uint64_t f) const {
        const size_t every = preambleEvery();
        return tracking.pilots && (!sent_mid || static_cast<double>((every - f % every) % every * frame_len) > kSignalAwaySeconds * sampleRate());
    }

    double   alive_sum = 0.0;    ///< the declared word in the frames since then, each over its own noise
    size_t   alive_n = 0;
    uint64_t alive_at = 0;       ///< end of the last frame at which the signal showed itself, absolute
    uint64_t lock_from = 0;      ///< the lock's first sample, absolute: alive_at until the signal has shown itself

    /// The frame that ends at buf[rd] has this soft vector of the word. A frame
    /// at a low level says little by itself, so frames are added up until they
    /// say that the signal is there. Each element counts by its direction alone:
    /// beside a narrow interferer a few of them are all of the sum otherwise.
    /// Returns what this frame alone says of the declared word, in the same
    /// measure: 4 at most.
    double pilotsAlive(const PilotValues& x, bool decoded) {
        double c = 0.0, n = 0.0;
        for (size_t j = 0; j < x.size(); ++j) {
            const double a = std::abs(x[j]);
            if (!(a > 0.0)) continue;
            c += (airWordCodeBit(air_word, j) ? -x[j].real() : x[j].real()) / a;
            n += 0.5;
        }
        const double own = n > 0.0 ? c / std::sqrt(n) : 0.0;
        alive_sum += own;
        ++alive_n;
        if (decoded || alive_sum > kPilotsAliveSigmas * std::sqrt(static_cast<double>(alive_n))) aliveNow();
        return own;
    }
    void aliveNow() {
        alive_sum = 0.0; alive_n = 0;
        alive_at = buf_abs0 + rd;
    }
    /// The signal has been away for as long as a lock waits: the next frame would
    /// tell too late, and it may have ended early in the last one that showed it.
    bool awayTooLong() const {
        const uint64_t here = buf_abs0 + rd, gone = here - std::min(here, alive_at);
        return gone >= frame_len + frame_len / 2 && static_cast<double>(gone + 2 * frame_len) > kSignalAwaySeconds * sampleRate();
    }

    /// How far the applied rate has moved the carrier since then, Hz.
    double driftSinceMeasured() const { return dr_applied * std::max(sinceMeasured(), 0.0); }

    /// A preamble residual r (std sigma, both Hz) was measured at buf[rd] and
    /// the retune took `step` of it; cap is the retune's own limit. Update the
    /// rate and move the reference to this preamble's long-symbol center.
    void updateDriftRate(double r, double sigma, double step, double cap) {
        const double dt = sinceMeasured();
        dr_n = -(static_cast<double>(long_off) + 0.5 * static_cast<double>(K * sym));   // the caller adds pre_len: frame 0 starts K sym / 2 after the center
        if (!cfg.follow_drift_rate) return;
        if (!(dt > 0.0)) return;
        const double rmax  = cap / dt;
        const double limit = rmax * (kDriftMaxRateSubcarriers / kDriftMaxStepSubcarriers);
        const double sg = kDriftSigmaScale * sigma;
        if (!dr_have_prev) { dr_var = rmax * rmax; dr_rate = 0.0; }
        const double sp = dr_have_prev ? dr_prev_sigma : sg;
        const double lo = dr_have_prev ? dr_prev_left : 0.0;
        // What the carrier moved since the last preamble: this residual less
        // what the last one left behind.
        double z = (r - lo) / dt;
        z = std::max(-limit, std::min(limit, z));
        const double rm = (sg * sg + sp * sp) / (dt * dt);
        const double pp = dr_var + (kDriftRateProcessFraction * rmax) * (kDriftRateProcessFraction * rmax);
        const double k = pp / (pp + rm);
        double d = k * (z - dr_rate);
        const double dmax = kDriftRateMaxChange * rmax;
        d = std::max(-dmax, std::min(dmax, d));
        dr_rate = std::max(-limit, std::min(limit, dr_rate + d));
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
            const double a = std::fmod(kPi * dr_applied * t * t + dr_phase, 2.0 * kPi);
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
        {
            // The word and the counter reach the demodulator through the signs
            // of its pilots; the stream decoder is made at the first lock.
            air_signs = std::make_unique<AirPilotSigns>(cfg.air.pilots, airWordEncode(0, 0), 0);
            slip_signs.clear();
            demod->setPilotSignSource(air_signs->source());
            air_stream = nullptr;
            const uint32_t pre_symbols = static_cast<uint32_t>(kAirPreambleShortSymbols + K);
            if (!tune) {
                tune = std::make_unique<AirAcquire>(cfg.air.pilots, cfg.air.preamble_every_frames, pre_symbols);
                tune_reader = std::make_unique<AirPilotReader>(cfg.ofdm, cfg.air.pilots,
                                                               cfg.air.preamble_every_frames, pre_symbols);
                tune_slip_most = kAirSlipAgainLimitShare * airSlipGrid(*cfg.air.pilots).dmax;
            }
        }
        dep.reset();
        dep.keepServiceApart(true);
        dep_weak.reset();
        dep_weak.keepServiceApart(true);
        dep_weak.setLayered(true);
        dep_weak.setLayer(1);
        pairs.reset();
        stereo.reset();
        sfo.reset();

        // AFC closes the SFO resampler loop and needs the phase PLL.
        sfo_active = cfg.afc;
        setUpDemodulator(*demod);
        makeTrial(trial);
        if (cfg.search_without_preamble) makeTrial(at_trial);
        buildSearch();
    }

    /// The estimators and loops of a demodulator, by the configuration.
    void setUpDemodulator(OFDMDemodulator& d) const {
        if (cfg.use_mmse) {
            d.enableMMSE();
            d.setWienerAutoSelect(true);
        }
        // Sample-rate-offset measurement runs whether or not AFC is on: it
        // only measures. ema_alpha 0.3: light smoothing of the position
        // measurement; the resampler's loop does the rest. (Lower alpha lags
        // the ramping position and destabilizes the loop; see sfo_test.cpp.)
        SROConfig sro; sro.ema_alpha = 0.30f;
        d.enableSROTracking(sro);
        if (cfg.phase_tracker || cfg.afc) d.enablePhaseTracker();
        else                              d.disablePhaseTracker();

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
            d.enableFineTiming(ft);
        } else {
            d.disableFineTiming();
        }
    }

    void resetAll() {
        build();
        buf.clear(); rd = 0; raw.clear(); raw_rd = 0; raw_abs0 = 0; forgetBlocks();
        pending_advance = 0; acq_scan_from = 0; searched = 0; looked_back = 0;
        stall_consumed = 0; stall_steps = 0;
        lb_hold_on = false; lb_run = 0; lb_pre.clear();
        forgetLooks();
        service.clear();
        wsegs.clear(); slip_gaps.clear(); buf_abs0 = 0; fe_pending.clear(); disc_marks.clear(); fe_held.clear();
        wide_on = false; wide_hz = 0.0; wide_step = 0.0; wide_theta = 0.0; fe_hz = 0.0;
        resetDriftRate(0.0);
        state = CarrierRxState::Searching;
        last_loss = CarrierLockLoss::None;
        frame_count = 0; ref_power = 0.f; silent_fails = 0;
        ever_locked = false;
        last_mode = LastMode();
        seam_set = false; place_set = false; pilot_start = false;
        air_word = 0; air_Z = 0; air_f = 0;
        tune_info = CarrierAcquireInfo();
        tune_held = 0; hold_frames = 0; tune_gone = 0;
        far_count->reset();
        far_waiting = 0;
        as_seen = CarrierRx::SearchStatsForTest();
        as_found.clear();
        forgetFailed();
        forgetPlace();
        last_place = lost_place = StreamPlace();
        at_rest = at_own_after = 0;
        hole_at = kNoStep;
        back_least = 0;
        prov_offset_sc = 0.0;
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
        prov_rot_start = start;
        turned_from = buf_abs0 + start;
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

    /// The piece of the ramp sample `a` (absolute) lies in.
    const WideSeg& turnedPiece(uint64_t a) const {
        size_t s = 0;
        while (s + 1 < wsegs.size() && wsegs[s + 1].from <= a) ++s;
        return wsegs[s];
    }
    /// The angle a sample from there on is turned back by more than the one before it.
    double turnedStep(uint64_t a) const { return turnedPiece(a).step; }

    /// The angle sample `a` (absolute) is turned back by.
    double turnedAt(uint64_t a) const {
        const WideSeg& g = turnedPiece(a);
        return std::fmod(g.theta0 + g.step * static_cast<double>(static_cast<int64_t>(a) - static_cast<int64_t>(g.from)), 2.0 * kPi);
    }

    /// buf[start, end) is multiplied by exp(-j theta) of the ramp (undo:
    /// exp(+j theta)), theta per sample from the pieces in wsegs.
    void rampBlock(size_t start, bool undo) {
        if (start < buf.size()) rampSamples(buf.data() + start, buf.size() - start, buf_abs0 + start, undo);
    }
    /// The same for `n` samples at `p` that stand at the absolute sample `from`.
    void rampSamples(ComplexSample* p, size_t n, uint64_t from, bool undo) const {
        size_t s = 0;
        for (size_t i = 0; i < n;) {
            const uint64_t a = from + i;
            while (s + 1 < wsegs.size() && wsegs[s + 1].from <= a) ++s;
            size_t end = n;
            if (s + 1 < wsegs.size())
                end = std::min(end, static_cast<size_t>(wsegs[s + 1].from - from));
            const WideSeg& g = wsegs[s];
            const double th0 = g.theta0 + g.step * static_cast<double>(
                static_cast<int64_t>(a) - static_cast<int64_t>(g.from));
            rotateBlock(p + i, end - i, undo ? -th0 : th0, undo ? -g.step : g.step);
            i = end;
        }
    }

    /// Give the buffer back as received and forget the offset (a lock was
    /// lost: the next acquisition measures it again on the raw stream). The
    /// samples before the read position are given back as far as they will be
    /// read again: hist_keep of them, or those from the absolute sample `from` on.
    void clearWide(uint64_t from = std::numeric_limits<uint64_t>::max()) {
        if (!wide_on) return;
        uint64_t at = buf_abs0 + rd - std::min(rd, hist_keep);
        if (from < at) at = std::min(at, std::max({from, turned_from, buf_abs0}));
        rampBlock(static_cast<size_t>(at - buf_abs0), true);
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
        if (wsegs.empty()) { wsegs.push_back({buf_abs0, 0.0, 0.0}); turned_from = buf_abs0; }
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
    size_t avail() const { return buf.size() > rd ? buf.size() - rd : 0; }
    size_t rawAvail() const { return raw.size() - raw_rd; }

    void compact() {
        // An attempt may fail: the buffer before it stays.
        if (state == CarrierRxState::Acquiring) return;
        const size_t drop = rd - historyKept();
        // Only when the dropped part is at least half the buffer: each sample
        // is then moved a constant number of times, so the cost stays linear.
        if (drop >= 32768 && drop * 2 >= buf.size()) dropFront(drop);
    }

    /// Samples before the read position that must stay in the buffer.
    size_t historyKept(bool with_places = true) const {
        return std::max(historyReceived(with_places), searchKept());
    }
    /// The same without what only the search by prefix and pilots needs.
    size_t historyReceived(bool with_places) const {
        // Twice hist_keep stays: a timing retard that follows a compaction puts
        // up to hist_keep samples back and the history before the read position
        // must still be hist_keep long (frontEndRetuned reaches that far).
        size_t keep = std::min(rd, 2 * hist_keep);
        // A far-end look reaches back from a hit; it runs only before a lock.
        if (state != CarrierRxState::Locked) keep = std::max(keep, std::min(rd, farHistory()));
        // The frames of a failing run are searched for a preamble: what the
        // search may still need is not dropped.
        // makeRoom() may have dropped a part of it: the rest still stays.
        const uint64_t from = std::max(lb_hold_abs, buf_abs0);
        if (lb_hold_on && from >= buf_abs0 && buf_abs0 + rd > from)
            keep = std::max(keep, static_cast<size_t>(buf_abs0 + rd - from));
        // So are the samples a look reads, or may begin on.
        if (with_places && !places.empty()) {
            const uint64_t held = std::max(buf_abs0, look_on ? std::min(lookFrom(look_place), lookFrom(places.front()))
                                                             : lookFrom(places.front()));
            if (buf_abs0 + rd > held) keep = std::max(keep, static_cast<size_t>(buf_abs0 + rd - held));
        }
        return keep;
    }

    /// Drop the buffer's first `drop` samples, all of them before rd.
    void dropFront(size_t drop) {
        if (drop == 0) return;
        buf.erase(buf.begin(), buf.begin() + static_cast<ptrdiff_t>(drop));
        rd -= drop;
        buf_abs0 += drop;
        fe_held.erase(std::remove_if(fe_held.begin(), fe_held.end(),
                                     [&](const FrontEvent& e) { return e.from < buf_abs0; }),
                      fe_held.end());
        if (as_on && searchFloor() < buf_abs0) as_on = false;
        if (at_on && at_from < buf_abs0) dropAttempt();
        while (!places.empty() && !preambleHeld(places.front())) places.pop_front();
        if (look_on && !preambleHeld(look_place)) failTuneIn(CarrierAcquireFail::SamplesLost);
        // A piece that ended before the buffer's first sample is no longer needed.
        size_t dead = 0;
        while (dead + 1 < wsegs.size() && wsegs[dead + 1].from <= buf_abs0) ++dead;
        if (dead > 0) wsegs.erase(wsegs.begin(), wsegs.begin() + static_cast<ptrdiff_t>(dead));
    }

    /// `n` samples are about to enter the buffer. A stream receiver's buffer
    /// was given its size at construction, so consumed samples make room
    /// before it would grow. While Acquiring nothing before rd can go; it was
    /// dropped when the attempt began.
    void makeRoom(size_t n) {
        if (state == CarrierRxState::Acquiring) return;
        if (buf.size() + n > buf.capacity()) dropFront(rd - historyKept());
        // What a look, the look-back, and the search would like to see is kept
        // only while there is room, that of the look the shortest.
        if (buf.size() + n > buf.capacity()) dropFront(rd - historyKept(false));
        if (buf.size() + n > buf.capacity()) dropFront(rd - std::min(rd, 2 * hist_keep));
    }

    void consume(size_t n) {
        n = std::min(n, avail());
        if (n == 0) return;
        acq_scan_from = (acq_scan_from > n) ? acq_scan_from - n : 0;
        rd += n;
        if (state == CarrierRxState::Searching) searched += n;
        else stall_consumed += n;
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
            resampleBlock();
            applyPending();
        }
        return true;
    }

    /// The next block of raw through the resampler into buf.
    void resampleBlock() {
        makeRoom(2 * kSfoBlock);
        const size_t before = buf.size();
        {
            // The input of what buf holds stays, for resampleAgain(). What is
            // held for the search alone is never made again, but beside a lock,
            // which may move to any place in it.
            uint64_t from = buf_abs0;
            if (as_on && state != CarrierRxState::Locked) from += state == CarrierRxState::Acquiring ? std::min(prov_rd, rd - std::min(rd, 2 * hist_keep))
                                                                  : rd - historyReceived(true);
            while (blocks.size() > 1 && blocks[1].out <= from) blocks.pop_front();
            blocks.push_back({buf_abs0 + before, raw_abs0 + raw_rd, sfo});
        }
        sfo.process(raw.data() + raw_rd, kSfoBlock, buf);
        farFeed(before);
        rotateAppended(before);
        raw_rd += kSfoBlock;
        const size_t spent = static_cast<size_t>(blocks.front().in - raw_abs0);
        if (spent == raw.size() || (spent >= 32768 && spent * 2 >= raw.size())) {
            raw.erase(raw.begin(), raw.begin() + static_cast<ptrdiff_t>(spent));
            raw_rd -= spent;
            raw_abs0 += spent;
        }
    }

    /// Stream air interface with AFC, a lock just lost: the samples from the
    /// read position on were resampled at the ratios of that lock's loop, which
    /// may have run on noise, and an attempt that reads them sees a clock that
    /// changes inside it. They are made again from the input at the nominal
    /// ratio, from the start of the block that holds the read position. When
    /// that start is no longer in buf, the block after it is the first. With
    /// `keep_loop` they are made at the ratio the loop had before that block, and
    /// it runs on from there.
    void resampleAgain(bool keep_loop = false) {
        const uint64_t at = buf_abs0 + rd;
        size_t k = blocks.size();
        while (k > 0 && blocks[k - 1].out > at) --k;   // blocks[k - 1] holds the read position
        if (k > 0 && blocks[k - 1].out >= buf_abs0) --k;
        if (k == blocks.size()) return;
        const ResampledBlock b = blocks[k];
        blocks.erase(blocks.begin() + static_cast<ptrdiff_t>(k), blocks.end());
        buf.resize(static_cast<size_t>(b.out - buf_abs0));
        while (!slip_gaps.empty() && slip_gaps.back().to > static_cast<int64_t>(b.out)) slip_gaps.pop_back();
        farCut(b.out);
        raw_rd = static_cast<size_t>(b.in - raw_abs0);
        sfo = b.before;
        if (!keep_loop) sfo.clearLoop();
        if (wide_on) wide_theta = turnedAt(b.out);
        while (buf.size() < rd && rawAvail() >= kSfoBlock) resampleBlock();
        rd = std::min(rd, buf.size());   // the new ratio may give a sample less
    }

    /// The input not yet resampled is gone, or a part of it: nothing before it
    /// can be made again.
    void forgetBlocks() { blocks.clear(); }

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
                    makeRoom(take);
                    const size_t before = buf.size();
                    buf.insert(buf.end(), s + done, s + done + take);
                    farFeed(before);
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
    /// arrives. An attempt's samples are turned back like a lock's.
    void applyFrontEvent(size_t idx, double delta_hz, double early) {
        holdStep(buf_abs0 + idx, delta_hz, early);
        if (state == CarrierRxState::Searching) return;
        retuneFrom(idx, -delta_hz, early);
        if (delta_hz != 0.0) disc_marks.push_back(buf_abs0 + idx);
    }

    /// Stream air interface: the front-end steps on samples still held, `from`
    /// counted as buf_abs0 is. A turn-back that is undone (a failed attempt, a
    /// lost lock) takes its steps with it, and the next lock may be on a
    /// preamble before them.
    std::vector<FrontEvent> fe_held;

    void holdStep(uint64_t from, double delta_hz, double early) {
        if (delta_hz == 0.0) return;
        fe_held.push_back({from, delta_hz, early});
        stepPlaces(from, delta_hz);
        forgetFailed();   // their offsets have moved
    }

    /// `n` samples at `p`, the first at the absolute sample `from`: the steps
    /// from the sample `since` on are taken back, so that all of them stand on
    /// the carrier of the samples before it.
    void undoSteps(ComplexSample* p, size_t n, uint64_t from, uint64_t since) const {
        for (const FrontEvent& e : fe_held) {
            if (e.from < since || e.from >= from + n) continue;
            const uint64_t a = std::max(e.from, from);
            const size_t skip = static_cast<size_t>(a - from);
            const double step = 2.0 * kPi * e.delta_hz / sampleRate();
            rotateBlock(p + skip, n - skip, -std::fmod(step * (static_cast<double>(a - e.from) + e.early), 2.0 * kPi), -step);
        }
    }

    /// A lock was just made on an offset that lacks every held step from the
    /// absolute sample `since` on. Steps before are in the measurement. A
    /// turn-back starts with none applied, so each is applied once.
    void applyHeldSteps(uint64_t since) {
        for (const FrontEvent& e : fe_held) {
            if (e.from < since) continue;
            retuneFrom(static_cast<size_t>(e.from - buf_abs0), -e.delta_hz, e.early);
            if (std::find(disc_marks.begin(), disc_marks.end(), e.from) == disc_marks.end())
                disc_marks.push_back(e.from);
        }
    }

    // ------------------------------------------------------------------
    // Guards: what the receiver does with input and estimator values that
    // cannot be right
    // ------------------------------------------------------------------

    /// The input as the receiver sees it: a sample that is not a finite
    /// number, or has a part past kCarrierRxMaxSample, is replaced by zero (the
    /// stretch keeps its length, so the symbol grid stays where it is and
    /// only the symbols that held the bad samples are lost) and counted.
    const ComplexSample* screenInput(const ComplexSample* s, size_t n) {
        if (!guard_input) return s;
        auto bad = [](const ComplexSample& v) {
            return !(std::fabs(v.real()) <= kCarrierRxMaxSample &&
                     std::fabs(v.imag()) <= kCarrierRxMaxSample);   // false for NaN too
        };
        size_t first = n;
        for (size_t i = 0; i < n; ++i) if (bad(s[i])) { first = i; break; }
        if (first == n) return s;
        screened.assign(s, s + n);
        for (size_t i = first; i < n; ++i) {
            if (bad(screened[i])) {
                screened[i] = ComplexSample(0.f, 0.f);
                ++st.samples_rejected;
            }
        }
        return screened.data();
    }

    /// True when every long-lived estimator holds a number. A NaN in any of
    /// them does not heal: it feeds the next update of the same estimator.
    bool estimatorsFinite() const {
        if (!std::isfinite(ref_power) || !std::isfinite(wide_hz) || !std::isfinite(dr_applied)) return false;
        if (!std::isfinite(demod->windowDelaySamples()) || !std::isfinite(demod->smoothedWindowOffsetSamples())) return false;
        if (!std::isfinite(demod->snrEstimate()) || !std::isfinite(demod->noiseVariance())) return false;
        if (!std::isfinite(demod->fractionalCFOHz()) || !std::isfinite(demod->trackedFreqHz())) return false;
        if (!std::isfinite(demod->clockRatePpm())) return false;
        if (!std::isfinite(sfo.step()) || !std::isfinite(sfo.correctionPpm())) return false;
        for (const ComplexSample& h : demod->channelEstimate())
            if (!std::isfinite(h.real()) || !std::isfinite(h.imag())) return false;
        return true;
    }

    /// Start the estimators from nothing again, keeping the samples and the
    /// packets already decoded.
    void resetEstimators() {
        demod->reset();
        sfo.reset();
        ref_power = 0.f; silent_fails = 0;
        pre_pending_frame0 = false;
        pending_advance = 0;
        clearWide();
        resetDriftRate(0.0);
    }

    /// A value that cannot be right was found: count it, reset what holds
    /// state, and search again from the samples held.
    void dropForBadState() {
        ++st.state_resets;
        resetEstimators();
        loseLock(CarrierLockLoss::StateInvalid);
    }

    /// Samples have gone by while locked and no frame has been cut: whatever
    /// the cause, the lock is no use. Counted apart from every other loss.
    bool stalled() const {
        return state == CarrierRxState::Locked &&
               (stall_consumed > kCarrierRxStallFrames * (frame_len + pre_len) ||
                stall_steps > kStallSteps);
    }

    void dropStalled() {
        ++st.stall_drops;
        resetEstimators();
        loseLock(CarrierLockLoss::Stalled);
    }

    // ------------------------------------------------------------------
    // Timing correction (engine: applyTimingCorrection)
    // ------------------------------------------------------------------
    /// False when the correction was not a timing move (more than a whole
    /// symbol, which the loop's own bound rules out): the lock was dropped.
    bool applyTimingCorrection() {
        if (!cfg.fine_timing) return true;
        // takeTimingCorrection() consumes the queued correction AND tells the
        // demodulator it was applied (notifyWindowShift), so its pilot memory
        // is rotated into the new timing frame. Positive = advance (drop
        // samples), negative = retard (put consumed samples back).
        const int corr = demod->takeTimingCorrection();
        if (guard_state && std::abs(static_cast<long long>(corr)) > static_cast<long long>(sym)) {
            dropForBadState();
            return false;
        }
        shiftWindow(corr);
        return true;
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
        leavePlace(why);
        const uint64_t silent = as_prefix && why == CarrierLockLoss::SignalGone ? stepBack() : kNoStep;
        state = CarrierRxState::Searching;
        lb_hold_on = false; lb_run = 0; lb_pre.clear();
        forgetLooks();
        told.clear();
        service.clear();
        last_loss = why;
        ++st.locks_lost;
        // Frames that end at a preamble may do so because it is longer or shorter
        // than this end's: the next lock looks at those it passes.
        if (tracking.pilots && (why == CarrierLockLoss::SignalGone || why == CarrierLockLoss::SamplesLost)) far_suspect = true;
        if (why == CarrierLockLoss::SignalGone) ++st.signal_gone;
        if (why == CarrierLockLoss::DriftLimit) ++st.drift_limit;
        clearWide(silent);
        resetDriftRate(0.0);
        // A lock that dies runs the resampler's loop on noise, as far as its
        // limit, and nothing moves the loop while no lock is held: the search
        // would run at a ratio no transmission has. Back to the nominal ratio,
        // where a first tune-in starts. The samples held are made again at it,
        // unless a value that is no number may be in what made them.
        if (sfo_active) sfo.clearLoop();
        if (sfo_active && why != CarrierLockLoss::StateInvalid) resampleAgain();
        lost_at = buf_abs0 + rd;
        if (silent < lost_at) startSearch(std::max(silent, buf_abs0));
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
        dep_weak.onStreamBreak();
        stereo.reset();
        if (air_stream) air_stream->reset();
    }

    /// The far end's long symbol count (far_count.hpp). The hit is a body of a
    /// run that may be longer or shorter than this end's K, and the search may
    /// have placed it several symbols into the run or before it. The run's first
    /// body is found by the padded short part, the one thing next to the run
    /// that does not depend on the count; kFarCountPositions body statistics are
    /// read from there and go to the accumulator. Samples before rd are read as
    /// far as they are held (farHistory()).
    ///
    /// One run gives several hits. The first can come from a window that holds
    /// only a part of it and read the offset a fifth of a subcarrier wrong: over
    /// the short part that is a whole turn, and the place comes out a symbol
    /// early. So a look waits until the read position has passed the last body
    /// position (farDue), and another look at the same run takes its place when its
    /// short part is found more clearly. It waits with a copy of the run's
    /// samples as they came in (farFeed). The search does not wait, so that no
    /// lock is later for it, and what a lock does to the buffer does not reach the
    /// copy: a station of another count can be locked on for a while, and its
    /// preambles have to count all the same. At a large FFT the next preamble can
    /// come before a look is due: they wait in order.
    void farLook(const PreambleHit& h) {
        const size_t gone = tune_gone > buf_abs0 ? static_cast<size_t>(tune_gone - buf_abs0) : 0;
        const ComplexSample* x = buf.data() + gone;
        const size_t n = buf.size() - gone;
        const long L = static_cast<long>(sym);
        const long hit = static_cast<long>(rd) + h.body_start - static_cast<long>(gone);
        const double m = h.offset_sc;
        long start = -1, back = 0;
        double best = -1.0;
        // A window that holds one body only, the first or the last, gives a hit
        // K - 1 symbols before the run or on its last body.
        for (long a = -(static_cast<long>(K) - 1); a <= kFarCountMaxK; ++a) {
            const double v = psearch->shortPartStat(x, n, hit - a * L, m, long_off);
            if (v > best) { best = v; start = hit - a * L; back = a; }
        }
        const double thr = std::log(static_cast<double>(kFarCountMaxK + K) *
                                    static_cast<double>(2 * psearch->tolerance() + 1) / kFarShortPfa);
        // A best place with nothing to compare it to one symbol earlier may be
        // a symbol late: the samples before it are gone.
        if (best < thr || back >= kFarCountMaxK || psearch->shortPartStat(x, n, start - L, m, long_off) < 0.0)
            return;
        const uint64_t at = buf_abs0 + gone + static_cast<uint64_t>(start);
        // Under a lock the samples are turned back by its correction. Stations
        // are told apart by their offset in what was received, or one station
        // would count as two, the one searched for and the one locked on.
        const bool turned = wide_on && at >= turned_from;
        const double offset_sc = turned ? m + turnedStep(at) * static_cast<double>(N) / (2.0 * kPi) : m;
        size_t i = 0;
        while (i < far_waiting && !((at > far_wait[i].start ? at - far_wait[i].start : far_wait[i].start - at) <= far_same &&
                                    std::fabs(offset_sc - far_wait[i].offset_sc) <= kFarCountSameRunTol)) ++i;
        if (i == far_wait.size() || (i < far_waiting && best <= far_wait[i].stat)) return;
        far_waiting = std::max(far_waiting, i + 1);
        FarWait& w = far_wait[i];
        w.start = at;
        w.offset_sc = offset_sc;
        w.stat = best;
        w.x.assign(x + start, x + std::min(n, static_cast<size_t>(start) + farSpan()));
        if (turned) rampSamples(w.x.data(), w.x.size(), at, true);   // what follows comes as received (farFeed)
    }

    /// Samples from a run's first body to the end of the last position read,
    /// with the drift of the fastest clock rate.
    size_t farSpan() const { return (kFarCountPositions - 1) * sym + N + cp; }

    /// The pilots' tracker can carry a lock across the preambles of a station
    /// with another count: the slip check takes out the difference and every
    /// frame decodes, so no search ever sees those preambles. After a preamble
    /// that was missed or had to be mended, the next ones are looked at here.
    /// The block is expected at buf[rd].
    void farLookAtPreamble() {
        const size_t lead = std::min(rd, 2 * sym);
        const size_t from = rd - lead;
        const size_t W = std::min(buf.size() - from, lead + pre_len + kFarCountMaxK * sym);
        PreambleHit h = psearch->search(buf.data() + from, W);
        h.body_start -= static_cast<long>(lead);
        if (h.found && !h.side_lobe && static_cast<long>(rd) + h.body_start >= 0) farLook(h);
    }

    /// The look at a run whose first body is x[0], sample `at` of the stream.
    void farTake(const ComplexSample* x, size_t n, uint64_t at, double offset_sc) {
        FarCountLook look;
        look.start = at;
        look.offset_sc = offset_sc;
        psearch->bodyRun(x, n, 0, offset_sc, look.body.size(), look.body.data());
        if (look.body[0] + look.body[1] < kFarBodyGate) return;
        if (far_count->add(look) == FarCount::Result::Reported) ++st.far_long_events;
        st.far_long_syms = far_count->report();
    }

    /// Samples have been added to buf at `from` and not been turned yet: they go
    /// to the looks that wait.
    void farFeed(size_t from) {
        for (size_t i = 0; i < far_waiting; ++i) {
            ComplexBuf& x = far_wait[i].x;
            const size_t n = std::min(farSpan() - x.size(), buf.size() - from);
            x.insert(x.end(), buf.begin() + static_cast<ptrdiff_t>(from), buf.begin() + static_cast<ptrdiff_t>(from + n));
        }
    }

    /// Take the looks whose run the read position has passed.
    void farDue() {
        while (far_waiting > 0 && far_wait.front().start + farSpan() <= buf_abs0 + rd) {
            const FarWait& w = far_wait.front();
            farTake(w.x.data(), w.x.size(), w.start, w.offset_sc);
            std::rotate(far_wait.begin(), far_wait.begin() + 1, far_wait.end());
            --far_waiting;
        }
    }

    /// buf ends at stream position `end` now, and what followed is made again.
    void farCut(uint64_t end) {
        while (far_waiting > 0 && far_wait[far_waiting - 1].start >= end) --far_waiting;
        for (size_t i = 0; i < far_waiting; ++i) {
            FarWait& w = far_wait[i];
            if (w.start + w.x.size() > end) w.x.resize(static_cast<size_t>(end - w.start));
        }
    }

    /// Samples before the read position a look may reach back over: a hit on
    /// the last body of the longest run, its padded short part, and one symbol
    /// more to compare the place with.
    size_t farHistory() const { return (kFarCountMaxK + K + 1) * sym + long_off + 2 * cp; }

    /// Forget the slots whose signal is gone and keep the stats in step.
    void farExpire() {
        far_count->expire(buf_abs0 + rd);
        st.far_long_syms = far_count->report();
    }

    /// A frame behind a further preamble of this lock has been read: the
    /// preamble is as long as this end's, so that transmitter has this end's
    /// plan. The lock alone does not say so. The word and the counter come from
    /// the pilots, and a run one symbol longer or shorter can be locked on too;
    /// the frames behind its next preamble are then a symbol out of place.
    void farMatched() {
        far_suspect = false;
        far_count->matched(wide_hz / spacingHz());
        st.far_long_syms = far_count->report();
    }

    struct FarWait {
        uint64_t start = 0;       ///< stream position of the run's first body
        double offset_sc = 0.0;
        double stat = 0.0;        ///< of the short part before it
        ComplexBuf x;             ///< its samples from there on, as they came in
    };
    std::array<FarWait, 3> far_wait;   ///< the first far_waiting of them, oldest first
    size_t far_waiting = 0;
    uint64_t far_same = 0;             ///< two looks closer than this are at one run
    bool far_suspect = false;          ///< the last periodic preamble did not fit this end's count
    bool slip_behind_pre = false;      ///< the frame waiting in slipCheck() has a preamble that was read
    uint64_t slip_before = 0;          ///< slips mended before it was first checked
    std::optional<FarCount> far_count;
    double prov_offset_sc = 0.0;   ///< carrier offset of the preamble lockFrom() used, subcarriers

    // ---- stream air interface ----
    std::unique_ptr<AirPilotSigns>    air_signs;    ///< the demodulator reads its pilot signs here
    /// One decoder a mode, made when an attempt declares the mode and kept.
    std::map<uint8_t, std::unique_ptr<AirLayeredDecoder>> air_streams;
    AirLayeredDecoder* air_stream = nullptr;        ///< the lock's
    uint8_t  air_word = 0;          ///< the pilot word of the lock
    uint64_t air_Z = 0;             ///< superframe of the next frame, counted from the lock
    uint32_t air_f = 0;             ///< frame counter of the next frame
    bool     seam_set = false;      ///< setAcquisitionForTest() is waiting for a preamble
    uint8_t  seam_word = 0;
    uint32_t seam_f = 0;

    LookForTest look_for_test = LookForTest::AsNeeded;


    /// One acquisition step on a fixed window: one PreambleSearch::search over
    /// the whole window. A confirmed hit is locked on (or refused when its
    /// carrier offset is past the accept range); anything else advances the
    /// window by the window size less windowOverlap(), which leaves every
    /// preamble whole inside some window and never decides on a block whose
    /// bodies have not all arrived. True when something was consumed or locked.
    bool acquire() {
        win.assign(buf.begin() + static_cast<ptrdiff_t>(rd),
                   buf.begin() + static_cast<ptrdiff_t>(rd + acq_window));
        const size_t W = win.size();
        const size_t overlap = std::min(W - 1, psearch->windowOverlap());
        const size_t advance = W - overlap;

        PreambleHit h = psearch->search(win.data(), W);
        // A window can hold two preambles (a long preamble and a short cadence
        // at a large FFT). The search reports the strongest; the earliest is
        // the one to take, or the frames between them are never decoded. Look
        // for a confirmed block wholly before the one found, and repeat.
        while (h.confirmed) {
            const long start = h.body_start - static_cast<long>(cp + short_total);
            if (start < static_cast<long>(overlap)) break;
            const PreambleHit e = psearch->search(win.data(), static_cast<size_t>(start));
            if (!e.confirmed) break;
            h = e;
        }
        // A stage-A hit, confirmed or not, may be another end's preamble with
        // another number of long symbols: take a look at it.
        farExpire();
        farDue();
        if (h.found && !h.side_lobe && h.body_start >= 0) farLook(h);
        if (!h.confirmed) { consume(advance); return true; }

        const double spacing = sampleRate() / static_cast<double>(N);
        if (std::fabs(h.offset_sc) > accept_sc) {
            // A confirmed preamble past the accept range is refused, not
            // locked on, and the whole block is dropped.
            ++st.offset_refused;
            st.refused_hz_last = h.offset_sc * spacing;
            const size_t end = static_cast<size_t>(std::max(0L, h.body_start)) + (K - 1) * sym + N;
            consume(std::max(advance, std::min(W, end)));
            return true;
        }
        if (lockFrom(h.body_start, h.offset_sc * spacing)) return true;
        consume(advance);
        return true;
    }

    std::unique_ptr<FFTEngine> res_fft;

    /// Carrier offset left in the K long bodies of `w` (their first starts at
    /// `long_start`), subcarriers, positive when the signal is higher; zero when
    /// it cannot be measured. The bodies are identical, so on the active bins
    /// the coherent sum over the bodies of each bin's value, with the phase
    /// ramp 2 pi f k sym / N of an offset f taken out of body k, is largest at
    /// the true offset. The scan covers +-0.9 of the range the ramp can show
    /// without wrapping. `gain` returns the metric at the peak over the metric
    /// at zero offset (1 when there is no peak above zero).
    double bodyResidualSc(const ComplexBuf& w, size_t long_start, double& gain) {
        gain = 1.0;
        if (K < 2 || !demod) return 0.0;
        const auto& al = demod->allocation();
        std::vector<size_t> bins(al.data_indices.begin(), al.data_indices.end());
        bins.insert(bins.end(), al.pilot_indices.begin(), al.pilot_indices.end());
        if (bins.empty() || long_start + K * sym > w.size()) return 0.0;
        if (!res_fft) res_fft = std::make_unique<FFTEngine>(N);
        std::vector<ComplexBuf> Y(K, ComplexBuf(bins.size()));
        ComplexBuf in(N), out(N);
        for (size_t k = 0; k < K; ++k) {
            const size_t b0 = long_start + k * sym + cp;
            for (size_t i = 0; i < N; ++i) in[i] = w[b0 + i];
            res_fft->forward(in, out);
            for (size_t j = 0; j < bins.size(); ++j) Y[k][j] = out[bins[j]];
        }
        const double per_body = 2.0 * kPi * static_cast<double>(sym) / static_cast<double>(N);
        const int steps = static_cast<int>(0.9 * kPi / per_body / kResidualStepSc);
        if (steps < 1) return 0.0;
        std::vector<double> m(static_cast<size_t>(2 * steps + 1), 0.0);
        for (int g = -steps; g <= steps; ++g) {
            const double f = g * kResidualStepSc;
            double acc = 0.0;
            for (size_t j = 0; j < bins.size(); ++j) {
                std::complex<double> s(0.0, 0.0);
                for (size_t k = 0; k < K; ++k) {
                    const double ph = -per_body * f * static_cast<double>(k);
                    s += std::complex<double>(Y[k][j]) * std::complex<double>(std::cos(ph), std::sin(ph));
                }
                acc += std::norm(s);
            }
            m[static_cast<size_t>(g + steps)] = acc;
        }
        size_t best = 0;
        for (size_t i = 1; i < m.size(); ++i)
            if (m[i] > m[best]) best = i;
        double f = (static_cast<double>(best) - steps) * kResidualStepSc;
        if (best > 0 && best + 1 < m.size()) {
            const double d = m[best - 1] - 2.0 * m[best] + m[best + 1];
            if (d < 0.0) f += kResidualStepSc * 0.5 * (m[best - 1] - m[best + 1]) / d;
        }
        const double m0 = m[static_cast<size_t>(steps)];
        gain = m0 > 0.0 ? m[best] / m0 : 1.0;
        return f;
    }
    /// Lock on the preamble whose first body starts at `body_start` in `win`,
    /// carrier offset `offset_hz`. With offset_hz != 0 the window is turned
    /// back by it first (a copy; `win` is left as received), and a lock
    /// commits the same turn to the buffer and to the input that follows. The
    /// preamble opens an attempt (beginTuneIn). True when the
    /// preamble was used or consumed; false when it cannot be used, nothing
    /// consumed.
    bool lockFrom(long body_start, double offset_hz) {
        const size_t W = win.size();
        // Open the FFT window half a cyclic prefix BEFORE the correlation
        // peak. The peak is the center of whatever the channel and the
        // converter filters smeared the symbol over, so a window there puts
        // the precursor half of that response into the previous symbol
        // (engine measurement on the real-IF loop with real, mostly-zero
        // payloads: 256-QAM EVM -26.5 dB at the peak against -68.7 dB cp/2
        // earlier at FFT 1024). cp/2 early is also the fine-timing loop's set
        // point, so the loop starts at zero error. The preamble is taken at
        // the same offset, so the channel estimate carries the matching phase
        // ramp.
        const long peak_long = body_start - static_cast<long>(cp);
        const long backoff = std::min(static_cast<long>(cp / 2), std::max(0L, peak_long));
        const long long_start = peak_long - backoff;
        if (long_start < 0 || static_cast<size_t>(long_start) + K * sym > W) return false;
        // The samples that follow the block must be in the window too: a lock
        // on a preamble at the very end of the window would start the frame
        // loop with nothing behind it. Move the window to the preamble and
        // search again from there.
        const long pre_start = body_start - static_cast<long>(cp + short_total);
        if (pre_start > 0 && static_cast<size_t>(long_start) + 2 * K * sym > W) {
            consume(static_cast<size_t>(pre_start));
            return true;
        }

        if (offset_hz != 0.0) {
            wk = win;
            rotateBlock(wk.data(), wk.size(), 0.0, 2.0 * kPi * offset_hz / sampleRate());
        }
        {
            // The offset the search gave, checked on the bodies it turned back.
            double gain = 1.0;
            const double f_res = bodyResidualSc((offset_hz != 0.0) ? wk : win, static_cast<size_t>(long_start), gain);
            const double fixed_hz = offset_hz + f_res * sampleRate() / static_cast<double>(N);
            if (gain >= kResidualGainMin) {
                if (std::fabs(fixed_hz) > accept_sc * sampleRate() / static_cast<double>(N)) {
                    // The true offset is outside what the plan accepts: refused
                    // like a search offset past the range, not locked on at the
                    // offset the check has just shown to be wrong.
                    ++st.offset_refused;
                    st.refused_hz_last = fixed_hz;
                    consume(std::min(W, static_cast<size_t>(long_start) + K * sym));
                    return true;
                }
                offset_hz = fixed_hz;
                wk = win;
                rotateBlock(wk.data(), wk.size(), 0.0, 2.0 * kPi * offset_hz / sampleRate());
            }
        }
        const ComplexBuf& w = (offset_hz != 0.0) ? wk : win;
        ComplexBuf long_syms(w.begin() + long_start,
                             w.begin() + long_start + static_cast<ptrdiff_t>(K * sym));
        const bool ok = demod->processPreamble(long_syms, PreambleUse::Acquire, K, true);
        // Consume everything up to AND including the preamble, so the payload
        // that follows is front-aligned for the frame loop.
        const size_t used = static_cast<size_t>(long_start) + K * sym;
        if (ok) {
            prov_offset_sc = offset_hz * static_cast<double>(N) / sampleRate();
            // Where the search resumes if the attempt fails: one
            // sample after the first body.
            const size_t rd_win = rd;
            prov_rd = rd_win + static_cast<size_t>(std::max(0L, body_start)) + 1;
            prov_searched = searched + (prov_rd - rd_win);
            prov_ever_locked = ever_locked;
            prov_skipped = 0;
            // Frames that passed while the lock was gone, whatever the reason:
            // counted from the samples consumed since (an estimate; a hole's
            // own length is unknown).
            if (ever_locked) {
                const double per_frame = static_cast<double>(frame_len) +
                    (cfg.air.preamble_every_frames > 0
                         ? static_cast<double>(pre_len) / cfg.air.preamble_every_frames : 0.0);
                const size_t n = static_cast<size_t>(
                    static_cast<double>(searched + static_cast<size_t>(long_start)) / per_frame);
                if (n > 0) {
                    st.frames_skipped += n;
                    prov_skipped = n;
                }
            }
            ever_locked = true;
            if (seam_set) {
                seam_set = false;   // used once: after a loss the counter is not known
                startStream(seam_word, seam_f, 0);
                ++st.acquisitions;
            } else {
                state = CarrierRxState::Acquiring;
                trial_long = long_syms;
            }
            // This preamble marks frame 0 of the (re)acquired stream; the
            // frame loop counts from here to meet the next periodic preamble
            // at the right cadence.
            frame_count = 0;
            ref_power = 0.f;
            silent_fails = 0;
            stall_consumed = 0;
            stall_steps = 0;
            pre_pending_frame0 = true;
            // The frame starts K sym / 2 after the middle of the K long symbols.
            resetDriftRate(0.5 * static_cast<double>(K * sym));
        }
        consume(used);
        if (ok && offset_hz != 0.0) commitWide(offset_hz, used);
        if (state == CarrierRxState::Acquiring) beginTuneIn();
        // The offset was measured on the K bodies that now end at buf[rd]: it
        // lacks most of a step in their second half. After beginTuneIn(), which
        // may move the buffer.
        if (ok) applyHeldSteps(buf_abs0 + rd - std::min(rd, K * sym / 2));
        return true;
    }

    /// A place in the stream found without its preamble.
    struct PilotPlace {
        uint64_t first = 0;      ///< absolute sample: first of the prefix of a frame's first symbol
        double   offset_hz = 0.0;
        uint8_t  word = 0;
        uint32_t counter = 0;    ///< of that frame, 0 to 63
        enum Kind : uint8_t { Expected, Bare, Full } kind = Expected;   ///< preambles among the frames read: as the lock expects them, none, the full cadence
    };

    /// Frames a lock from pilots reads before the first is decoded.
    size_t pilotStartFrames() const {
        const size_t rows = place_rows > 0 ? place_rows : OFDMDemodulator::pilotStartSymbols(cfg.ofdm);
        return (rows + S - 1) / S;
    }
    /// Whether a preamble stands before the frame `i` on from the place `p`.
    bool dueAt(const PilotPlace& p, size_t i) const {
        const uint64_t f = (p.counter + i) % kAirSuperframeFrames;
        return p.kind == PilotPlace::Expected ? preambleDue(f) : p.kind == PilotPlace::Full && f % cfg.air.preamble_every_frames == 0;
    }
    /// Samples from the first of `frames` frames at `p` to the end of the last,
    /// with the preambles between them.
    size_t framesSpan(const PilotPlace& p, size_t frames) const {
        size_t n = frames * frame_len;
        for (size_t i = 1; i < frames; ++i) if (dueAt(p, i)) n += pre_len;
        return n;
    }

    /// What a start from pilots has found.
    struct PilotStart {
        long   at = 0;            ///< buffer index the first symbol is read from
        double offset_hz = 0.0;   ///< carrier offset turned out of the samples from there on
        OFDMDemodulator::PilotRefresh got;
    };

    /// Channel, noise, delays, clock, and what is left of offset and timing for
    /// `dm`, whose pilot signs are `signs`, from the pilots of the first
    /// `frames` frames at `p`, as they were received. They must be held, and a
    /// prefix more; nothing before the buffer index `lowest` is read. `counter`:
    /// of the first frame for the signs, which a test may have changed. False:
    /// no signal was found in the pilots, and the demodulator is reset.
    bool startFromPilots(OFDMDemodulator& dm, AirPilotSigns& signs, const PilotPlace& p, uint32_t counter, size_t frames,
                         long lowest, PilotStart& out) {
        const long slack = static_cast<long>(cp);
        const long begin = static_cast<long>(static_cast<int64_t>(p.first - buf_abs0)) - static_cast<long>(cp / 2);
        const uint64_t since = buf_abs0 + static_cast<uint64_t>(begin);   // steps of the front end from here on are not in the offset
        out.at = begin;
        out.offset_hz = p.offset_hz;
        signs.setWord(p.word);
        std::vector<double> paths;   // found by the last pass, against the window of the next
        for (int pass = 0;; ++pass) {
            dm.beginPilotStart(std::move(paths));
            const double step = 2.0 * kPi * out.offset_hz / sampleRate();
            size_t from = static_cast<size_t>(out.at);
            for (size_t i = 0; i < frames; ++i) {
                if (i > 0 && dueAt(p, i)) {
                    dm.passTime(static_cast<double>(pre_len) / static_cast<double>(sym));
                    from += pre_len;
                }
                signs.setFrame(static_cast<uint32_t>((counter + i) % kAirSuperframeFrames));
                dm.beginFrame();
                for (size_t s = 0; s < S; ++s, from += sym) {
                    const ComplexSample* x = asReceived(buf_abs0 + from, sym, since);
                    one_sym.assign(x, x + sym);
                    if (out.offset_hz != 0.0)
                        rotateBlock(one_sym.data(), sym, std::fmod(step * static_cast<double>(static_cast<long>(from) - out.at), 2.0 * kPi), step);
                    dm.pilotStartSymbol(one_sym);
                }
            }
            out.got = dm.endPilotStart();
            if (!out.got.ok) { dm.reset(); return false; }
            // Read again with the offset turned out and the window at its place:
            // both put noise on what was read.
            // By paths that do not suit what was received the window stays.
            const long move = out.got.open ? 0 : std::lround(dm.windowOffsetSamples());
            const bool near = move == 0 && std::fabs(out.got.offset_hz) < kPilotStartOffset * spacingHz();
            if (near || pass + 1 == kPilotStartPasses) break;
            if (out.at + move < lowest || std::labs(out.at + move - begin) > slack) break;
            out.at += move;
            out.offset_hz += out.got.offset_hz;
            paths.clear();
            for (const DelayPath& q : dm.delayProfile().paths) paths.push_back(q.delay + static_cast<double>(dm.windowDelaySamples()) - static_cast<double>(move));
        }
        return true;
    }

    /// Lock at `p` with no preamble: the first `frames` frames are read for a
    /// start from pilots and then decoded from the first one on. They must be
    /// held. False: there was no such start; nothing is consumed or changed but
    /// the demodulator, which is reset. `moves`: a lock is held and moves here,
    /// which is no acquisition and skips no frames.
    bool lockFromPilots(const PilotPlace& p, size_t frames, size_t held, bool moves = false) {
        const long begin = static_cast<long>(static_cast<int64_t>(p.first - buf_abs0)) - static_cast<long>(cp / 2);
        if (begin < static_cast<long>(rd) || static_cast<size_t>(begin) + cp + framesSpan(p, frames) > buf.size()) return false;
        const uint64_t since = buf_abs0 + static_cast<uint64_t>(begin);
        PilotStart start;
        if (!startFromPilots(*demod, *air_signs, p, p.counter, frames, static_cast<long>(rd), start)) return false;
        const double offset = start.offset_hz;
        const OFDMDemodulator::PilotRefresh& got = start.got;
        if (std::fabs(offset) > accept_sc * spacingHz()) {
            ++st.offset_refused;
            st.refused_hz_last = offset;
            demod->reset();
            return false;
        }
        const size_t passed = static_cast<size_t>(start.at) - rd;
        if (ever_locked && !moves) {
            const double per_frame = static_cast<double>(preambleCadence()) /
                static_cast<double>(preambleEvery() > 0 ? preambleEvery() : kAirSuperframeFrames);
            st.frames_skipped += static_cast<size_t>(static_cast<double>(searched + passed) / per_frame);
        }
        ever_locked = true;
        consume(passed);
        if (offset != 0.0) commitWide(offset, 0);
        prov_offset_sc = offset / spacingHz();
        startStream(p.word, p.counter, held);
        if (p.kind != PilotPlace::Expected) sent_mid = p.kind == PilotPlace::Full;
        if (!moves) ++st.acquisitions;
        frame_count = 0;
        ref_power = 0.f;
        silent_fails = 0;
        stall_consumed = 0;
        stall_steps = 0;
        pre_pending_frame0 = false;
        pilot_start = true;
        resetDriftRate(0.0);
        if (got.offset_pairs > 0) offsetRead(static_cast<double>(buf_abs0 + rd), got.offset_hz, got.offset_sigma);
        applyHeldSteps(since);
        return true;
    }
    static constexpr int    kPilotStartPasses = 3;
    static constexpr double kPilotStartOffset = 0.002;   ///< subcarriers left on the symbols that are read as they are
    bool       place_set = false;      ///< setPlaceForTest() is waiting for its samples
    PilotPlace place;
    size_t     place_rows = 0;         ///< symbols read for a start; 0: as many as the demodulator wants

    /// The place given by setPlaceForTest(), once its frames are held. False:
    /// more samples are needed.
    bool takePlace() {
        if (place.first < buf_abs0 + rd + cp / 2) { place_set = false; return true; }
        const size_t ahead = static_cast<size_t>(place.first - (buf_abs0 + rd));
        if (!fill(ahead + framesSpan(place, pilotStartFrames()) + cp)) return false;
        place_set = false;
        lockFromPilots(place, pilotStartFrames(), pilotStartFrames());
        return true;
    }

    /// Put the receiver back to where the search stood before lockFrom() used
    /// the preamble, one sample after its first body. Nothing between rd and
    /// that point may have been dropped (compact() sees to it).
    void undoLock() {
        if (wide_on) {
            rampBlock(prov_rot_start, true);
            wsegs.clear();
            wide_on = false; wide_hz = 0.0; wide_step = 0.0; wide_theta = 0.0;
        }
        state = CarrierRxState::Searching;
        // The preamble and the frames read behind it left a channel and a
        // noise estimate that the next preamble would be weighed with.
        demod->reset();
        ever_locked = prov_ever_locked;
        st.frames_skipped -= std::min<uint64_t>(st.frames_skipped, prov_skipped);
        resetDriftRate(0.0);
        frame_count = 0; ref_power = 0.f; silent_fails = 0;
        pre_pending_frame0 = false;
        pending_advance = 0;
        lb_hold_on = false; lb_run = 0; lb_pre.clear();
        rd = prov_rd;
        searched = prov_searched;
        acq_scan_from = 0;
    }
    size_t prov_rd = 0;               ///< buf index the search resumes at if the attempt fails
    size_t prov_searched = 0;
    size_t prov_rot_start = 0;        ///< first buf index the turn-back was applied to
    size_t prov_skipped = 0;
    bool   prov_ever_locked = false;
    bool pilot_start = false;          ///< the next frame is the first of a lock made by lockFromPilots()
#include "carrier_place.inl"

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

    struct ExpectedPreamble {
        bool  present   = false;
        bool  silent    = false;   ///< absent because the samples are far below the signal's power
        float metric    = 0.f;
        int   deviation = 0;       ///< samples from where the lock put the window
    };

    /// Is the periodic preamble at buf[pos, pos + pre_len)? The long-block
    /// statistic is searched at the positions the lock set the window to (cp/2
    /// before the first body, which fine timing keeps), within check_search
    /// (the reach of two cyclic prefixes plus half an FFT, so that the side
    /// lobes of a displaced block cannot pass for it), on a copy turned back by
    /// `offset_hz`, the offset its reader already corrects. The preamble is present
    /// when the largest peak lies within check_reach, reaches pcheck_thr (1e-4
    /// over the positions searched) and the block is not one body out of
    /// place: a stream
    /// displaced by exactly one symbol (a dropped or repeated symbol length,
    /// which the timing loop then trims to the cyclic prefix) shows K - 1 of
    /// the bodies in the window, so the bodies at the window's edges are
    /// compared as at acquisition.
    ExpectedPreamble checkExpectedPreamble(size_t pos, double offset_hz) {
        ExpectedPreamble ep;
        // The preamble, one symbol of the frame after it (a frame is at least
        // one symbol), and a cyclic prefix more for the edge-body comparison
        // when the buffer has it.
        const size_t take = std::min(pre_len + sym + cp, buf.size() - pos);
        pre_seg.assign(buf.begin() + static_cast<ptrdiff_t>(pos),
                       buf.begin() + static_cast<ptrdiff_t>(pos + take));
        double e = 0.0;
        for (size_t i = 0; i < pre_len; ++i) e += std::norm(pre_seg[i]);
        e /= static_cast<double>(pre_len);
        if (offset_hz != 0.0)
            rotateBlock(pre_seg.data(), pre_seg.size(), 0.0, 2.0 * kPi * offset_hz / sampleRate());
        const size_t d0  = long_off + cp + cp / 2;
        const long   tol = static_cast<long>(check_search);
        const PreambleHit hit = psearch->check(pre_seg.data(), pre_seg.size(), static_cast<long>(d0), tol, kCheckPfa);
        const bool have = hit.body_start >= 0;
        ep.metric = have ? static_cast<float>(hit.stat_a) : 0.f;
        if (have) {
            const size_t d = static_cast<size_t>(hit.body_start);
            ep.deviation = static_cast<int>(hit.body_start - static_cast<long>(d0));
            // The largest peak of the wider range must be inside the reach: a
            // peak further out is a block displaced beyond what the loop moves
            // (or a side lobe of one), not this stream's preamble.
            if (static_cast<size_t>(std::abs(ep.deviation)) > check_reach) {
                ep.silent = ref_power > 0.f &&
                            e < static_cast<double>(ref_power) * std::pow(10.0, SIGNAL_GONE_DB / 10.0);
                return ep;
            }
            const ComplexSample* ps = pre_seg.data();
            const size_t pn = pre_seg.size();
            const double before = d >= sym ? psearch->bodyStat(ps, pn, static_cast<long>(d - sym)) : 0.0;
            const double last_b = psearch->bodyStat(ps, pn, static_cast<long>(d + (K - 1) * sym));
            const double after  = psearch->bodyStat(ps, pn, static_cast<long>(d + K * sym));
            const double first_b = psearch->bodyStat(ps, pn, static_cast<long>(d));
            ep.present = ep.metric >= pcheck_thr && !(before > last_b + kPreambleEdgeMargin) &&
                         !(after > first_b + kPreambleEdgeMargin);
        }
        ep.silent = !ep.present && ref_power > 0.f &&
                    e < static_cast<double>(ref_power) * std::pow(10.0, SIGNAL_GONE_DB / 10.0);
        return ep;
    }
    /// Carrier offset left on the periodic preamble at buf[pos], after the
    /// receiver's own correction (the input turn-back plus `offset_hz`, the
    /// derotation of whoever reads the symbols): the phase between the two long symbols (Moose), taken as
    /// the alias nearest the derotation already in force plus `expected_hz`,
    /// the residual a followed drift predicts. sigma_hz is the
    /// measurement's standard deviation as the demodulator computes it from
    /// the symbols' coherence. False when the two symbols carry no energy.
    bool longSymbolResidual(size_t pos, double offset_hz, double& r_hz, double& sigma_hz, double expected_hz = 0.0) const {
        const ComplexSample* a = buf.data() + pos + long_off + cp;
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
        const double inforce = offset_hz * 2.0 * kPi / sampleRate();
        double d = std::arg(corr) / static_cast<double>(sym) - inforce;
        d -= period * std::round((d - expected_hz * 2.0 * kPi / sampleRate()) / period);
        const double coh = std::min(1.0, std::abs(corr) / std::sqrt(ea * eb));
        const double inv_snr = std::max(1.0 / coh - 1.0, 1e-9);
        const double sigma = std::sqrt((inv_snr + 0.5 * inv_snr * inv_snr) / static_cast<double>((K - 1) * N)) /
                             static_cast<double>(sym);
        r_hz = d * sampleRate() / (2.0 * kPi);
        sigma_hz = sigma * sampleRate() / (2.0 * kPi);
        return true;
    }

    /// The same, read on the carriers, each by the noise known on it. The sum
    /// over the samples takes in all that the input holds: beside an
    /// interferer it follows that one, and its error, reckoned for white noise,
    /// is far too small.
    bool longCarrierResidual(size_t pos, double offset_hz, double& r_hz, double& sigma_hz, double expected_hz) {
        const SampleBuf& noise = demod->noiseVariancePerBin();
        if (noise.size() != N) return longSymbolResidual(pos, offset_hz, r_hz, sigma_hz, expected_hz);
        if (!res_fft) res_fft = std::make_unique<FFTEngine>(N);
        const double turn = offset_hz * 2.0 * kPi / sampleRate();
        std::complex<double> corr(0.0, 0.0);
        double ea = 0.0, eb = 0.0; size_t used = 0;
        ComplexBuf in(N), now(N), before(N);
        for (size_t k = 0; k < K; ++k) {
            const ComplexSample* a = buf.data() + pos + long_off + cp + k * sym;
            for (size_t i = 0; i < N; ++i)
                in[i] = ComplexSample(std::complex<double>(a[i]) * std::polar(1.0, -std::fmod(turn * static_cast<double>(k * sym + i), 2.0 * kPi)));
            res_fft->forward(in, now);
            if (k > 0) for (size_t b = 0; b < N; ++b) {
                if (!(noise[b] > 0.f)) continue;
                const std::complex<double> x(before[b]), y(now[b]);
                const double w = 1.0 / static_cast<double>(noise[b]);
                corr += w * std::conj(x) * y; ea += w * std::norm(x); eb += w * std::norm(y); ++used;
            }
            before.swap(now);
        }
        if (!(std::norm(corr) > 0.0) || !(ea > 0.0) || !(eb > 0.0)) return false;
        const double period = 2.0 * kPi / static_cast<double>(sym);
        double d = std::arg(corr) / static_cast<double>(sym);
        d -= period * std::round((d - expected_hz * 2.0 * kPi / sampleRate()) / period);
        const double coh = std::min(1.0, std::abs(corr) / std::sqrt(ea * eb));
        const double inv_snr = std::max(1.0 / coh - 1.0, 1e-9);
        r_hz = d * sampleRate() / (2.0 * kPi);
        sigma_hz = std::sqrt((inv_snr + 0.5 * inv_snr * inv_snr) / static_cast<double>(used)) / static_cast<double>(sym) * sampleRate() / (2.0 * kPi);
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
        // The alias is chosen by the followed rate alone. What the last retune
        // left may be the error of a bad reading, and must not pick the alias
        // of the good one after it. Over a missed preamble the prediction is
        // twice as far out, and a drift that turned meanwhile would be read a
        // whole alias off: from halfway, the steepest drift followed and its
        // reverse are both within reach.
        const double moved = driftSinceMeasured();
        const double toward = sinceMeasured() * sampleRate() > 1.5 * static_cast<double>(preambleCadence()) ? 0.5 * moved : moved;
        if (!longSymbolResidual(rd, static_cast<double>(demod->fractionalCFOHz()), r, sigma, toward)) return false;
        // The drift followed so far explains a longer step only when this
        // reading shows at least half of the movement it predicts. A rate
        // learned from one bad reading does not, and the next bad one must not
        // be taken whole on its account.
        const bool shown = moved != 0.0 && moved * (r - dr_prev_left) >= 0.5 * moved * moved;
        const double expected = shown ? moved + dr_prev_left : 0.0;
        const double spacing = sampleRate() / static_cast<double>(N);
        // Within three standard deviations of nothing, or dust: leave the
        // correction as it is (a clean stream stays byte for byte what it was).
        const double cap = kDriftMaxStepSubcarriers * spacing;
        if (std::fabs(r) < kDriftDeadbandSigmas * sigma || std::fabs(r) < 2e-5 * spacing) {
            updateDriftRate(r, sigma, 0.0, cap);
            return false;
        }
        const double step = std::max(std::min(expected, 0.0) - cap, std::min(std::max(expected, 0.0) + cap, r));
        const double next = wide_hz + step;
        if (std::fabs(next) > driftLimitHz() && std::fabs(next) > std::fabs(wide_hz)) {
            loseLock(CarrierLockLoss::DriftLimit);
            return true;
        }
        retuneFrom(rd, step);
        demod->notifyRetune(step);   // the pilots' steady rotation changed by the step
        retunes.push_back({buf_abs0 + rd, step});
        ++st.drift_retunes;   // cannot be refused: a step composes with the pieces after rd
        updateDriftRate(r, sigma, step, cap);
        return false;
    }

    ComplexBuf pre_seg;

    /// A frame has just failed (lb_run) and the
    /// frames of the run so far are behind the read pointer. A transmission that
    /// starts with new timing puts its preamble into one of them, cut blind as
    /// payload. Search the samples cut since the run began (each stretch once,
    /// overlapping the last by one preamble so none is split) for a confirmed
    /// preamble; one the periodic cadence does not put there (lb_pre: the frames
    /// of the run that carried one, within the check reach and a prefix) is a new
    /// timing. Then the read pointer goes back to just before it, the lock is
    /// dropped as SamplesLost and the acquisition takes the preamble from the
    /// samples held, losing nothing of what follows it. True when that was done.
    /// Nothing else changes: when no such preamble is found the frames go on as
    /// before, and the signal-gone and no-frames rules below run unchanged.
    /// `ahead` samples past the read pointer are searched as well, and a
    /// preamble within `explain` samples of a place in lb_pre is the stream's own.
    bool lookBack() { return lookBack(0, static_cast<uint64_t>(check_reach + cp)); }
    bool lookBack(size_t ahead, uint64_t explain) {
        const size_t ovl = psearch->windowOverlap();
        const uint64_t end_abs = buf_abs0 + rd + ahead;
        uint64_t s_abs = lb_from_abs;
        if (lb_done_abs > lb_from_abs + ovl) s_abs = lb_done_abs - ovl;
        s_abs = std::max(s_abs, buf_abs0);
        if (s_abs < buf_abs0 || end_abs <= s_abs || end_abs - s_abs <= ovl) return false;
        const size_t s = static_cast<size_t>(s_abs - buf_abs0);
        const size_t W = rd + ahead - s;
        lb_done_abs = end_abs;
        looked_back += W;
        win.assign(buf.begin() + static_cast<ptrdiff_t>(s), buf.begin() + static_cast<ptrdiff_t>(rd + ahead));
        const size_t step = std::max<size_t>(pre_len / 2, 1);
        size_t from = 0;
        for (int it = 0; it < 4 && from < W && W - from > ovl; ++it) {
            PreambleHit h = psearch->search(win.data() + from, W - from);
            while (h.confirmed) {
                const long start = h.body_start - static_cast<long>(cp + short_total);
                if (start < static_cast<long>(ovl)) break;
                const PreambleHit e = psearch->search(win.data() + from, static_cast<size_t>(start));
                if (!e.confirmed) break;
                h = e;
            }
            if (!h.confirmed) return false;
            const size_t ps = from + static_cast<size_t>(std::max(0L, h.body_start - static_cast<long>(cp + short_total)));
            const uint64_t ps_abs = s_abs + ps;
            bool usable = std::fabs(h.offset_sc) <= accept_sc;
            for (const uint64_t p : lb_pre)
                if ((ps_abs > p ? ps_abs - p : p - ps_abs) <= explain) usable = false;
            if (usable) {
                const size_t margin = 2 * psearch->tolerance();
                rd = s + (ps > margin ? ps - margin : 0);
                ++st.lookback_relocks;
                loseLock(CarrierLockLoss::SamplesLost);
                return true;
            }
            from = ps + step;
        }
        return false;
    }

    // ------------------------------------------------------------------
    // Parts of one frame
    // ------------------------------------------------------------------

    /// The periodic preamble `ep` found at buf[rd]: realign, retune, or refresh
    /// the channel estimate and consume it. False when the caller has to return
    /// at once (the window was moved and the check runs again, or the lock was
    /// dropped).
    bool takePeriodicPreamble(const ExpectedPreamble& ep) {
        // The block is where the count says it is only to within the loop's
        // reach. Further off than half a cyclic prefix, the window the
        // demodulator holds has left the place the lock set it (its pilot-grid
        // timing estimate can step a whole alias period at a low SNR): put it
        // back before the channel estimate is refreshed on this preamble. What
        // follows is cut at the corrected position, and the frame is
        // re-checked.
        if (std::abs(ep.deviation) > static_cast<int>(std::max<size_t>(cp / 2, 1))) {
            const size_t rd0 = rd, pa0 = pending_advance;
            // The demodulator is not told: what it holds (window delay, pilot
            // memory) belongs to the window as the lock placed it, which this
            // move restores, and the refresh below measures the delay again
            // from this preamble.
            shiftWindow(ep.deviation, false);
            if (rd == rd0 && pending_advance == pa0) {
                loseLock(CarrierLockLoss::SamplesLost);   // no history to move back into
                return false;
            }
            ++st.window_realigned;
            demod->widenNextRefresh();
            return false;   // the caller comes back: the check runs again on the moved window
        }
        if (tracking.pilots) { readPreambleOffset(); if (!followOffset()) return false; }
        else if (retuneForDrift()) return false;
        // Refresh the channel estimate from the retransmitted preamble, then
        // consume it. The lock was never lost, so the demodulator keeps what
        // its loops have learned (PLL frequency, clock rate, fine timing) and
        // re-measures only the channel, noise and window delay.
        ComplexBuf long_syms(
            buf.begin() + static_cast<ptrdiff_t>(rd + long_off),
            buf.begin() + static_cast<ptrdiff_t>(rd + pre_len));
        if (tracking.pilots) {
            const double mid = sfo_active ? knownDelay(buf_abs0 + rd + pre_len - K * sym / 2) : 0.0;
            demod->preambleAhead(static_cast<double>(pre_len) / static_cast<double>(sym) - 0.5 * static_cast<double>(K - 1),
                                        sfo_active ? &mid : nullptr);
        }
        demod->processPreamble(long_syms, PreambleUse::Refresh, K);
        consume(pre_len);
        dr_n += static_cast<double>(pre_len);
        return true;
    }

    /// Demodulate and consume the frame at buf[rd] into `cells` and `nv`, and
    /// return its mean sample power. With `pilots_seen` (one empty entry a
    /// symbol) the pilot values of each demodulated symbol are kept there.
    double equalizeFrame(std::vector<PilotValues>* pilots_seen) {
        const double power = equalizeAt(*demod, rd, dr_n, dr_applied, nullptr, pilots_seen);
        const uint64_t frame_end = buf_abs0 + rd + frame_len;
        disc_marks.erase(std::remove_if(disc_marks.begin(), disc_marks.end(),
                                        [&](uint64_t mk) { return mk + discGuard() < frame_end; }),
                         disc_marks.end());
        consume(frame_len);
        dr_n += static_cast<double>(frame_len);
        return power;
    }

    /// Samples held for an attempt, as a decode before the lock reads them.
    struct HeldSamples {
        uint64_t base = 0;         ///< absolute sample the turn counts from
        double   turn_hz = 0.0;    ///< carrier offset turned out of them
        bool     received = false; ///< read as received, but for the steps of the front end from `since` on, which are taken back
        uint64_t since = 0;
    };

    /// Demodulate the frame at buf[at] with `dm` into `cells` and `nv`, and
    /// return its mean sample power. It begins `n0` samples after the middle of
    /// the long symbols the channel was measured on; `chirp` is the drift
    /// taken out of it (0: none), and `held` says how the samples are read for
    /// a decode before the lock. The buffer is not changed.
    double equalizeAt(OFDMDemodulator& dm, size_t at, double n0, double chirp, const HeldSamples* held,
                      std::vector<PilotValues>* pilots_seen) {
        // Equalized cells of the whole frame, with the noise variance of each
        // cell (noiseVariancePerBin()[bin] / |H[bin]|^2, the scalar when the
        // per-bin vector is empty) taken at its own symbol.
        cells.assign(S * Nd, ComplexSample(0.f, 0.f));
        nv.assign(S * Nd, 0.f);   // 0 = erasure for the decoder
        if (tracking.pilots) cell_h2.assign(S * Nd, 0.f);
        const auto& alloc = dm.allocation();
        double power = 0.0;
        // At low SNR the frame is equalized again from one estimate pooled
        // over the preamble and all of its pilots (OFDMDemodulator::poolFrame);
        // the per-symbol pass below still runs, for its loops and as the
        // fallback.
        const bool pooled = dm.pooledFrameWanted(cfg.pooled_estimate_threshold_db);
        if (pooled) dm.beginFrameCapture(S, (tracking.pilots && &dm == demod.get() ? np_since : n0) / static_cast<double>(sym));
        dm.beginFrame();   // the frame's first symbol is symbol 0 of the pilot signs
        std::vector<std::pair<size_t, double>> gapped;   // symbols a mended slip touches
        for (size_t s = 0; s < S; ++s) {
            const ComplexSample* x = held && held->received ? asReceived(buf_abs0 + at + s * sym, sym, held->since)
                                                            : buf.data() + at + s * sym;
            one_sym.assign(x, x + sym);
            // Squared in double: a float norm overflows past 1.8e19.
            for (const auto& v : one_sym)
                power += static_cast<double>(v.real()) * v.real() + static_cast<double>(v.imag()) * v.imag();
            if (chirp != 0.0 || (dr_phase != 0.0 && &dm == demod.get())) removeDriftChirp(one_sym, n0 + static_cast<double>(s * sym));
            if (held) turnBack(one_sym, static_cast<int64_t>(buf_abs0 + at + s * sym - held->base), held->turn_hz);
            eq.clear();
            // A front-end step inside the symbol's body: its pilots are not
            // the channel (the demodulator holds its estimate over it).
            const uint64_t w0 = buf_abs0 + at + s * sym;
            bool disc = false;
            for (const uint64_t mk : disc_marks)
                if (mk + discGuard() >= w0 + cp && mk < w0 + sym + discGuard()) disc = true;
            if (held && held->received)
                for (const FrontEvent& e : fe_held)
                    if (e.from + discGuard() >= w0 + cp && e.from < w0 + sym + discGuard()) disc = true;
            if (disc) dm.markDiscontinuity();
            double gone = 0.0;
            const bool gap = !slip_gaps.empty() && slipTouches(static_cast<int64_t>(w0), gone, dm.edgeLength());
            if (gap) { dm.holdNextSymbol(); gapped.push_back({s, gone}); }
            else if (&dm == demod.get() && s >= slip_hold) dm.holdNextSymbol();
            if (!dm.demodulate(one_sym, eq) || eq.size() != Nd) continue;
            if (pilots_seen) (*pilots_seen)[s] = airPilotValues(dm.lastPilotValues());
            const ComplexBuf& H = dm.channelEstimate();
            const SampleBuf& nb = dm.noiseVariancePerBin();
            for (size_t i = 0; i < Nd; ++i) {
                const size_t bin = alloc.data_indices[i];
                const float h2 = std::max(std::norm(H[bin]), 1e-12f);
                float v = nb.empty() ? dm.noiseVariance() : nb[bin];
                if (disc) v = std::max(v, dm.discontinuityNoiseVariance());
                cells[s * Nd + i] = eq[i];
                nv[s * Nd + i] = v / h2;
                if (tracking.pilots) cell_h2[s * Nd + i] = disc ? 0.f : h2;
            }
        }
        if (pooled) {
            ComplexBuf pc;
            std::vector<float> pn;
            if (dm.poolFrame(pc, pn) && pc.size() == cells.size()) {
                cells.swap(pc);
                nv.swap(pn);
                if (tracking.pilots) {
                    const SampleBuf& nb = dm.noiseVariancePerBin();
                    for (size_t j = 0; j < cell_h2.size(); ++j)
                        if (cell_h2[j] > 0.f) cell_h2[j] = nb[alloc.data_indices[j % Nd]] / nv[j];
                }
            }
            dm.endFrameCapture();
        }
        // A symbol with samples missing: they are noise against its cells, and
        // past a quarter of it nothing is left to read.
        for (const auto& g : gapped)
            for (size_t i = 0; i < Nd; ++i) {
                float& v = nv[g.first * Nd + i];
                v = g.second > 0.25 ? 0.f : v > 0.f ? v + static_cast<float>(g.second) : 0.f;
                // Nor do they say how noisy a carrier is, and what is set here stays.
                if (tracking.pilots) cell_h2[g.first * Nd + i] = 0.f;
            }
        power /= static_cast<double>(frame_len);
        return power;
    }

    /// Turn a carrier offset out of samples that begin `from` samples after the
    /// one the turn counts from.
    void turnBack(ComplexBuf& v, int64_t from, double hz) const {
        if (hz == 0.0) return;
        const double step = 2.0 * kPi * hz / sampleRate();
        rotateBlock(v.data(), v.size(), std::fmod(step * static_cast<double>(from), 2.0 * kPi), step);
    }

    /// Keep the frame report; drop the oldest past the limit.
    void report(CarrierRxFrame&& rep) {
        if (frames.size() >= kMaxFrameReports) frames.erase(frames.begin());
        frames.push_back(std::move(rep));
    }

    /// The timing loops' work between two frames; `signs_right` says whether the
    /// last frame's pilots carry the lock's word and counter. False when the
    /// lock was dropped.
    bool closeLoops(bool had_pre, bool signs_right) {
        // Keep the FFT window at the CP center.
        if (!applyTimingCorrection()) return false;

        // Close the SFO loop: drive the resampler from the window position
        // error, once per frame, with gains per OFDM symbol so the loop
        // behaves the same at every FFT size and frame length (sfo_test.cpp
        // section 6). The new ratio takes effect on the next block resampled.
        // Samples held while Acquiring went through the resampler before the
        // lock: a new ratio does not reach the window error of their frames,
        // so the loop starts after them. Under a wrong word or counter the
        // pilots are taken with wrong signs, and the window error says nothing
        // about the clock: the loop rests. Both can be read under a clock too
        // far off for the codewords, so the loop still corrects that. It rests
        // too while the demodulator holds the window in place.
        if (sfo_active && frame_count >= hold_frames) {
            if (signs_right && !demod->windowHeld())
                sfo.trackWindow(demod->smoothedWindowOffsetSamples(),
                                static_cast<double>(frame_len + (had_pre ? pre_len : 0)),
                                static_cast<double>(sym));
            else
                sfo.rest();
        }
        ++frame_count;
        return true;
    }

    /// The signal gone. `decoded` says whether this frame decoded a codeword.
    void levelRules(bool decoded, double power) {
        // Signal gone: failed frames far below the power of the accepted
        // ones are not a decoding problem, the transmitter has stopped. Drop
        // the lock now so the next preamble is found at once.
        if (decoded) {
            const float pw = static_cast<float>(std::min(power, static_cast<double>(std::numeric_limits<float>::max())));
            ref_power = (ref_power <= 0.f) ? pw : 0.9f * ref_power + 0.1f * pw;
            silent_fails = 0;
        } else {
            if (ref_power > 0.f &&
                power < static_cast<double>(ref_power) * std::pow(10.0, SIGNAL_GONE_DB / 10.0)) {
                // The haste is for the next preamble. Where none is due, the
                // pilots are given their time.
                if (++silent_fails >= SIGNAL_GONE_FRAMES && !pilotsAlone(air_f)) {
                    loseLock(CarrierLockLoss::SignalGone);
                    return;
                }
            } else {
                silent_fails = 0;
            }
        }
    }

    // ------------------------------------------------------------------
    // The stream air interface
    // ------------------------------------------------------------------

    /// The input index of buf[idx]: samples of process() before it. With AFC
    /// the resampler has made the samples and the index is good to its ratio.
    uint64_t inputIndex(size_t idx) const {
        const uint64_t at = st.samples_in - rawAvail() - (buf.size() - idx);
        return sfo_active ? at - std::min<uint64_t>(at, SFOResampler::kDelay) : at;
    }

    std::unique_ptr<AirLayeredDecoder> makeStream(uint8_t mode) const {
        AirStreamConfig sc;
        sc.plan = cfg.air.plan;
        sc.mode = mode;
        sc.interleaver_seed = cfg.air.interleaver_seed;
        sc.P_pre = cfg.air.preamble_every_frames;
        return std::make_unique<AirLayeredDecoder>(sc);
    }

    /// The decoder of a mode; its tables are made at the first call.
    AirLayeredDecoder& streamFor(uint8_t mode) {
        std::unique_ptr<AirLayeredDecoder>& d = air_streams[mode];
        if (!d) {
            // The one an attempt of the search has used serves as well.
            if (at_stream && !at_on && at_stream_mode == mode) d = std::move(at_stream);
            else d = makeStream(mode);
            factsFor(mode);
        }
        return *d;
    }

    /// What the frames of a mode are read with besides its decoder.
    struct ModeFacts {
        bool       layered = false;
        /// Mean time from one container of a layer to the next, for each
        /// setting of the preambles a station may have (AirPreambles).
        double     container_s[3][2] = {{1.0, 1.0}, {1.0, 1.0}, {1.0, 1.0}};
        float      loss_db[2] = {0.f, 0.f};       ///< 1 % loss point of each layer; the weak one NaN in a uniform mode
        ComplexBuf points;                        ///< of a layered mode
    };
    std::map<uint8_t, ModeFacts> mode_facts;

    const ModeFacts& factsFor(uint8_t mode) {
        const auto it = mode_facts.find(mode);
        if (it != mode_facts.end()) return it->second;
        ModeFacts f;
        const LinkMode* m = linkMode(mode);
        f.layered = m && m->hierarchy != 0;
        f.loss_db[0] = linkModeLossPointDb(mode);
        f.loss_db[1] = linkModeLpLossPointDb(mode);
        if (f.layered) f.points = layerConstellation(m->hierarchy);
        if (m) {
            for (const AirPreambles kind : {AirPreambles::Cadence, AirPreambles::Beacon, AirPreambles::None}) {
                double* const c = f.container_s[static_cast<size_t>(kind)];
                c[0] = containerSeconds(f.layered ? m->hp_mode : mode, kind);
                c[1] = f.layered ? containerSeconds(m->lp_mode, kind) : c[0];
            }
        }
        return mode_facts.emplace(mode, std::move(f)).first->second;
    }

    /// The setting of the preambles the station was last found to send.
    AirPreambles heardPreambles() const {
        return sent_mid ? AirPreambles::Cadence : sent_zero ? AirPreambles::Beacon : AirPreambles::None;
    }

    /// The time of a superframe with its preambles over the containers of a
    /// uniform mode in it.
    double containerSeconds(uint8_t mode, AirPreambles kind) const {
        const AirPlan& plan = cfg.air.plan;
        const AirRate rate = airNetRate(plan, mode, kind, kAirPreambleRestarts, static_cast<uint32_t>(K));
        const AirFrame frame = airFrame(plan);
        if (!rate.ok || !frame.ok || rate.sample_rate == 0) return 1.0;
        const uint64_t periods = kAirPreambleRestarts ? rate.n_pre : 1;
        const AirPeriod p = airPeriod(airModeInfo(mode), frame.superframe_cells / periods);
        const uint64_t containers = periods * (p.F + (p.B_sh > 0 ? 1 : 0));
        if (containers == 0) return 1.0;
        return static_cast<double>(rate.air_samples) / rate.sample_rate / static_cast<double>(containers);
    }

    /// A lock of a stream receiver: the pilot word and the counter of the frame
    /// at buf[rd] are known, and the first `held` frames from there on came in
    /// while they were being read. The superframe count starts at 0 there.
    void startStream(uint8_t word, uint32_t counter, size_t held) {
        unsigned mode = 0, version = 0;
        airWordDecode(word, mode, version);
        air_word = word;
        air_Z = 0;
        air_f = counter;
        air_signs->setWord(word);
        slip_signs.clear();   // the signs depend on the word
        as_on = false;   // nothing is searched for beside a lock
        beside_left = 0;
        last_place = StreamPlace();
        dropAttempt();
        forgetFailed();
        forgetPlace();
        air_stream = &streamFor(static_cast<uint8_t>(mode));
        air_stream->reset();
        dep.setLayered(factsFor(static_cast<uint8_t>(mode)).layered);
        pairs.restart();
        stereo.reset();
        service.clear();
        told.clear();   // they counted superframes from the lock before
        forgetSteps();
        last_mode.valid = true;
        last_mode.mode = static_cast<uint8_t>(mode);
        hold_frames = held;
        miss_run = 0;
        look_quiet = 0; look_waits = 0;
        failed_run = 0; other_run = 0;
        state = CarrierRxState::Locked;
    }

    // ---- mode changes the transmitter announces ----
    struct ToldChange { uint64_t Z; uint8_t word; };
    std::vector<ToldChange> told;   ///< not in force yet, by superframe
    ServiceDescriptorReader service;   ///< of the station that is locked

    /// Read the service messages the last frame completed. The decoder is
    /// told at once: it lays out the end of the running period by the change.
    void takeMessages() {
        LinkPacket p;
        while (dep_weak.popService(p)) {}   // none is sent there
        while (dep.popService(p)) {
            if (!p.data.empty() && p.data[0] == kServiceDescriptorType) {
                const bool ok = service.take(p.data.data(), p.data.size()) == ServiceStatus::Ok;
                ++(ok ? st.descriptors_read : st.descriptors_ignored);
                continue;
            }
            AirLinkControl msg;
            if (airLinkControlParse(p.data.data(), p.data.size(), msg) != AirControlStatus::Ok || !msg.pending) continue;
            const uint64_t Z = airLinkControlTarget(p.superframe, msg);
            const auto same = std::find_if(told.begin(), told.end(), [&](const ToldChange& t) { return t.Z == Z; });
            if (same != told.end() && same->word == msg.word) continue;   // another copy
            unsigned mode = 0, version = 0;
            airWordDecode(msg.word, mode, version);
            if (Z <= air_Z || version != 0 || !carrierModeProblem(cfg, static_cast<uint8_t>(mode)).empty() ||
                !air_stream->setMode(Z, static_cast<uint8_t>(mode))) {
                ++st.changes_ignored;
                continue;
            }
            factsFor(static_cast<uint8_t>(mode));
            if (same != told.end()) same->word = msg.word;
            else told.push_back({Z, msg.word});   // setMode() refuses one ahead of an earlier entry
            ++st.changes_told;
        }
    }

    PendingChange pendingChange() const {
        PendingChange out;
        if (state != CarrierRxState::Locked || told.empty()) return out;
        unsigned mode = 0, version = 0;
        airWordDecode(told.front().word, mode, version);
        out.on   = true;
        out.mode = static_cast<int>(mode);
        const uint64_t next = air_Z * kAirSuperframeFrames + air_f;
        const uint64_t at   = told.front().Z * kAirSuperframeFrames;
        const uint64_t frames = at > next ? at - next : 0;
        uint64_t preambles = 0;
        for (uint64_t i = 0; i < frames; ++i)
            if (preambleDue((air_f + i) % kAirSuperframeFrames)) ++preambles;
        const double samples = static_cast<double>(frames * carrierFrameSamples(cfg) +
                                                   preambles * carrierPreambleSamples(cfg)) -
                               static_cast<double>(avail() + rawAvail());
        out.seconds_left = std::max(0.0, samples) / static_cast<double>(cfg.ofdm.sample_rate);
        return out;
    }

    /// Ahead of the first frame of a superframe with an announced change. A look
    /// must not begin before it, where the pilots carry the old word.
    void followTold() {
        while (!told.empty() && told.front().Z <= air_Z) {
            const uint8_t word = told.front().word;
            told.erase(told.begin());
            ++st.changes_followed;
            if (word == air_word) continue;
            unsigned mode = 0, version = 0;
            airWordDecode(word, mode, version);
            air_word = word;
            air_signs->setWord(word);
            slip_signs.clear();   // the signs depend on the word
            last_mode.mode = static_cast<uint8_t>(mode);
            stereo.reset();
            forgetLooks();
        }
    }

    // ---- the attempt (state Acquiring) ----
    // rd stays at the first sample after the preamble for the whole attempt and
    // nothing is consumed: the reader looks ahead of rd, and the demodulator,
    // which holds the channel estimate of that preamble, is not called. A
    // confirmed lock then runs the frame loop from rd over the samples held.
    //
    // Every decision is taken at a place in the stream: a step waits until all
    // the samples it may look at are there, so the way the input is cut into
    // calls changes nothing.
    std::unique_ptr<AirPilotReader> tune_reader;   ///< samples from rd on to pilot values
    std::unique_ptr<AirAcquire>     tune;          ///< pilot values to word, counter, and confirmation
    CarrierAcquireInfo tune_info;                  ///< the attempt in progress, or the last one
    uint64_t tune_gone = 0;                        ///< absolute index: what came before is of use to the search without preambles alone
    uint64_t tune_base = 0;                        ///< absolute index of the first sample after its preamble
    size_t   tune_held = 0;                        ///< samples from there on the attempt has needed so far
    uint64_t tune_pre_frame = 0;                   ///< the preamble before this frame has been looked at
    double   tune_pre_at = 0.0;                    ///< last preamble found: samples late against the grid of whole symbols from tune_base
    double   tune_pre_j = 0.0;                     ///< the symbol duration that was read at
    double   tune_slip_most = 0.0;                 ///< most slip the confirming decision may read
    size_t   hold_frames = 0;                      ///< frames of the present lock that came in while Acquiring

    /// A preamble has been consumed and turned back: read what follows it.
    void beginTuneIn() {
        // What comes before the place the search would go back to is of no more
        // use. Dropped now, it leaves the buffer to the samples held.
        size_t keep_from = std::min(prov_rd, rd - std::min(rd, 2 * hist_keep));
        if (wide_on) keep_from = std::min(keep_from, prov_rot_start);
        // The search without preambles may hold more. The rest of the receiver
        // is to see the same with it as without: tune_gone.
        tune_gone = buf_abs0 + keep_from;
        keep_from = std::min(keep_from, rd - searchKept());
        dropFront(keep_from);
        prov_rd -= keep_from;
        // With nothing turned back so far, a front-end retune during the attempt
        // makes the first piece, and it starts at the buffer's first sample.
        prov_rot_start = wide_on ? prov_rot_start - keep_from : 0;

        ++st.acq_attempts;
        startReading(buf_abs0 + rd, static_cast<double>(demod->fractionalCFOHz()), tune_info);
    }

    /// Read the pilots from sample `base` (absolute) on, the first one after a
    /// preamble that left a carrier offset of `offset_hz`.
    void startReading(uint64_t base, double offset_hz, CarrierAcquireInfo& info) {
        tune->reset();
        tune_reader->reset(offset_hz);
        if (!look_on) { sent_mid = false; sent_zero = true; zero_heard = false; }   // nothing is known of this station yet
        tune_base = base;
        info = CarrierAcquireInfo();
        info.at_preamble = inputIndex(tuneAt(0));
        tune_held = 0;
        tune_miss_run = 0;
        tune_pre_frame = 0;
        tune_pre_at = 0.0;   // the lock put rd where it found this one
        tune_pre_j = -0.5 * static_cast<double>(K);
        trial.begun = trial.on = false;
        trial_pres.clear();
        trial_offset0 = offset_hz;
    }

    // ---- the decode of the held frames before the lock is confirmed ----
    // As soon as a word and a counter are known, the frames held are decoded as
    // a lock would decode them, with a demodulator and a packet reader of their
    // own. Nothing that comes out is handed on, and nothing the lock will use
    // is touched: the confirmed lock cuts the same samples again from the
    // attempt's first frame on and gives every packet once and in order.
    // The attempt a preamble has opened and the one of the search each have one.
    struct Trial {
        std::unique_ptr<OFDMDemodulator> demod;
        std::unique_ptr<AirPilotSigns>   signs;
        LinkDepacketizer dep;
        LinkDepacketizer dep_weak;            ///< of the weak layer; empty in a uniform mode
        AirLayeredDecoder* stream = nullptr;
        uint8_t  mode = 0;
        bool     begun = false;               ///< with the word and the counter in force
        bool     on = false;                  ///< and it goes on
        uint32_t f0 = 0;                      ///< counter of frame 0
        uint64_t frame = 0;                   ///< the next frame
        HeldSamples from;                     ///< how the samples are read
        int64_t  at = 0;                      ///< where it begins, from from.base on
        double   n = 0.0;                     ///< samples since the channel was last measured whole
        uint64_t strong = 0, weak = 0;        ///< containers of each layer that decoded so far

        /// Whether what the held frames gave confirms the lock. The one place
        /// that says which containers count: those of either layer, each with a
        /// CRC-32 of its own (for the weak one see also trialFrame()). A layer
        /// has to give enough by itself, and a container its packet reader
        /// refuses does not count.
        bool confirms() const {
            return strong >= kAirConfirmContainers + dep.stats().bad_containers ||
                   weak >= kAirConfirmContainers + dep_weak.stats().bad_containers;
        }
    };
    Trial trial;                               ///< of the attempt a preamble has opened
    ComplexBuf trial_long;                     ///< long symbols of its preamble, its offset turned back
    struct TrialPreamble { uint64_t frame; int64_t end; double offset_hz; };
    std::vector<TrialPreamble> trial_pres;     ///< the preambles found among its frames
    double   trial_offset0 = 0.0;              ///< read offset at the attempt's start, which the demodulator turns out itself
    bool     trial_wanted = true;              ///< setPayloadConfirmForTest()
    uint32_t trial_counter_off = 0;
    int      trial_mode = -1;

    void makeTrial(Trial& t) const {
        t.demod = std::make_unique<OFDMDemodulator>(cfg.ofdm);
        t.signs = std::make_unique<AirPilotSigns>(cfg.air.pilots, airWordEncode(0, 0), 0);
        t.demod->setPilotSignSource(t.signs->source());
        setUpDemodulator(*t.demod);
        t.begun = t.on = false;
    }
    uint8_t trialMode(const CarrierAcquireInfo& info) const { return trial_mode < 0 ? info.mode : static_cast<uint8_t>(trial_mode); }

    /// Begin a decode with `stream` in `mode`, the counter of its frame 0 read as
    /// `f0`. The demodulator still has to learn the channel.
    void resetTrial(Trial& t, AirLayeredDecoder& stream, uint8_t mode, uint32_t f0) {
        t.stream = &stream;
        const bool layered = factsFor(mode).layered;
        t.stream->reset();
        t.mode = mode;
        t.dep.reset();
        t.dep.setLayered(layered);
        t.dep_weak.reset();
        t.dep_weak.setLayered(true);
        t.dep_weak.setLayer(1);
        t.f0 = (f0 + trial_counter_off) % kAirSuperframeFrames;
        t.frame = 0;
        t.at = 0;
        t.n = 0.0;
        t.strong = t.weak = 0;
        t.begun = true;
    }

    /// Decode the next frame of `t`, which begins at `at`. True when what has
    /// decoded so far confirms the lock.
    bool trialFrame(Trial& t, int64_t at) {
        const uint64_t f = t.f0 + t.frame;
        const uint32_t counter = static_cast<uint32_t>(f % kAirSuperframeFrames);
        t.signs->setFrame(counter);
        std::vector<PilotValues> pilots(factsFor(t.mode).layered ? S : 0);
        equalizeAt(*t.demod, static_cast<size_t>(static_cast<int64_t>(t.from.base - buf_abs0) + at), t.n, 0.0, &t.from, pilots.empty() ? nullptr : &pilots);
        t.n += static_cast<double>(frame_len);
        if (t.from.received && tracking.pilots) {
            // Begun from the pilots, it goes on as the lock would.
            const ModeFacts& facts = factsFor(t.mode);
            t.demod->refineCellNoise(cells, cell_h2, facts.layered ? facts.points : mapperFor(t.mode).constellation(), nv);
            if (t.demod->refreshFromPilots().ok) t.n = 0.0;
        }
        const AirLayeredFrameReport got = t.stream->feedFrame(f / kAirSuperframeFrames, counter, cells.data(), nv.data(), t.dep, t.dep_weak);
        t.strong += got.strong.decoded;
        // Another mode's word turns the sign of some symbols. The strong layer
        // then fails, but a weak bit is the size of a cell's part and stays as
        // it was, and other modes have the same weak code. So a container of
        // that layer counts only when the frame's own pilots read as the word.
        if (got.weak.decoded && decodeWord(wordVector(pilots)).message == t.signs->word()) t.weak += got.weak.decoded;
        const int corr = cfg.fine_timing ? t.demod->takeTimingCorrection() : 0;
        if (std::abs(static_cast<long long>(corr)) > static_cast<long long>(sym)) t.on = false;
        t.at = at + static_cast<int64_t>(frame_len) + corr;
        ++t.frame;
        ++st.trial_frames;
        return t.confirms();
    }

    /// Begin at frame 0 with the word and the counter in force.
    void beginTrial(const CarrierAcquireInfo& info) {
        const uint8_t mode = trialMode(info);
        resetTrial(trial, streamFor(mode), mode, info.counter);
        trial.signs->setWord(static_cast<uint8_t>(airWordEncode(mode, info.version)));
        trial.from.base = tune_base;
        trial.from.turn_hz = 0.0;
        trial.n = 0.5 * static_cast<double>(K * sym);   // since the middle of the last long symbols
        trial.demod->reset();
        trial.on = trial.stream->ok() && trial.demod->processPreamble(trial_long, PreambleUse::Acquire, K, true);
    }

    /// Decode the next held frame when the reading has come to its end, `end`:
    /// one frame a symbol at most, so that the frames waiting when the counter
    /// is decided do not all fall on one call. True when what has decoded so far
    /// confirms the lock.
    bool trialStep(int64_t end) {
        if (!trial.on || trial.frame >= tune_reader->framesRead()) return false;
        int64_t at = trial.at;
        const bool pre = tune_reader->preambleBefore(trial.frame);
        const TrialPreamble* found = nullptr;
        bool moved = false;
        if (pre) {
            at += static_cast<int64_t>(pre_len);
            for (const TrialPreamble& p : trial_pres) if (p.frame == trial.frame) found = &p;
            // As in the lock: the window stays where the loop holds it unless
            // the preamble says that it has left its place.
            moved = found && std::abs(found->end - at) > static_cast<int64_t>(std::max<size_t>(cp / 2, 1));
            if (moved) at = found->end;
        }
        if (at + static_cast<int64_t>(frame_len) > end) return false;
        if (static_cast<int64_t>(tune_base - buf_abs0) + at < static_cast<int64_t>(found ? K * sym : 0)) {
            trial.on = false;   // before what is held
            return false;
        }
        if (found) {
            trial.from.turn_hz = found->offset_hz - trial_offset0;
            const size_t from = tuneAt(at) - K * sym;
            ComplexBuf long_syms(buf.begin() + static_cast<ptrdiff_t>(from),
                                 buf.begin() + static_cast<ptrdiff_t>(from + K * sym));
            turnBack(long_syms, at - static_cast<int64_t>(K * sym), trial.from.turn_hz);
            if (moved) trial.demod->widenNextRefresh();
            trial.demod->processPreamble(long_syms, PreambleUse::Refresh, K);
            trial.n = 0.5 * static_cast<double>(K * sym);
        } else if (pre) {
            trial.n += static_cast<double>(pre_len);
        }
        return trialFrame(trial, at);
    }

    /// Index in buf of the sample `off` after the start of the reading.
    size_t tuneAt(int64_t off) const { return static_cast<size_t>(static_cast<int64_t>(tune_base - buf_abs0) + off); }

    /// The reading goes on: as an attempt, or as a look beside a lock.
    bool reading() const { return look_on || state == CarrierRxState::Acquiring; }

    /// Samples up to `end` from the start of the reading are needed. False while
    /// they are not there, and when the attempt would hold more than it may,
    /// which ends it. A look reads what the lock has consumed and no more: what
    /// comes after may still be turned by a retune.
    bool holdUpTo(int64_t end) {
        if (look_on) {
            if (static_cast<int64_t>(tune_base) + end > static_cast<int64_t>(buf_abs0 + rd)) return false;
            look_read = std::max(look_read, static_cast<uint64_t>(std::max<int64_t>(end, 0)));
            st.look_samples_max = std::max(st.look_samples_max, look_read);
            return true;
        }
        const size_t need = static_cast<size_t>(std::max<int64_t>(end, 0));
        if (need > hold_limit) {
            failTuneIn(CarrierAcquireFail::SamplesLost);
            return false;
        }
        if (!fill(need)) return false;
        tune_held = std::max(tune_held, need);
        st.hold_samples_max = std::max<uint64_t>(st.hold_samples_max, tune_held);
        return true;
    }

    /// The attempt is over without a lock: count the reason, undo what the
    /// preamble changed, and search on from one sample after its first body.
    void failTuneIn(CarrierAcquireFail why) {
        if (look_on) {
            ++st.looks_failed;
            endLook(false);
            return;
        }
        ++st.acq_failed[static_cast<size_t>(why)];
        tune_info.last_fail = why;
        undoLock();
    }

    /// The clock-rate model takes `slip` more samples per S symbols, the slip
    /// a counter decision read from values referenced to the model as it
    /// stands. The read window stays on the last preamble found: what the model
    /// now says of that place comes off the correction.
    void moveTuneModel(double slip) {
        tune_reader->setRate(tune_reader->rate() - slip / static_cast<double>(S));
        aimTuneWindow();
    }
    void aimTuneWindow() {
        tune_reader->setCorrection(tune_pre_at - tune_reader->rate() * tune_pre_j);
    }

    /// The preamble before frame `i` of the attempt. One that is found puts the
    /// read window back on it and moves the read offset when the offset left on
    /// its bodies is outside the measurement's noise. The offset is otherwise
    /// left alone: two readings of a carrier that stands still differ by enough
    /// to turn the products between two frames. One that is not found ends an
    /// attempt that has no word yet; with a word the pilots decide, until a
    /// second one in a row is not found, which would end the lock. (The locked
    /// receiver reads the same preambles again and counts the missed ones.)
    bool tuneInPreamble(uint64_t i) {
        const int64_t start = tune_reader->symbolStart(i, 0);   // of the frame after it
        const int64_t at = start - static_cast<int64_t>(pre_len);
        // The check reads one symbol and a cyclic prefix past the preamble.
        if (!holdUpTo(start + static_cast<int64_t>(sym + cp))) return false;
        tune_pre_frame = i;
        const size_t pos = tuneAt(at);
        // The lock's retunes up to here have turned the samples from there on.
        while (look_on && look_retune < retunes.size() && retunes[look_retune].at < buf_abs0 + pos + pre_len / 2)
            tune_reader->setReadOffset(tune_reader->readOffset() - retunes[look_retune++].hz);
        const double f_read = tune_reader->readOffset();
        const ExpectedPreamble ep = checkExpectedPreamble(pos, f_read);
        if (!ep.present) {
            // Without a word after the frames given for one there is nothing to
            // wait for: the attempt ends here, not a frame later, and what
            // preambles have come meanwhile are searched for that much sooner.
            if (!tune->info().word_known && i >= kAirWordDeadlineFrames) {
                failTuneIn(CarrierAcquireFail::PreambleAbsent);
                return true;
            }
            // Not there, or in a fade: the frame begins here or behind it, and
            // its pilots say which. Where neither reading stands out, as with
            // frames cut at the wrong place, the preamble is missed.
            if (!holdUpTo(start + static_cast<int64_t>(frame_len))) { tune_pre_frame = 0; return false; }
            if (pilotLikeness(pos, f_read, S) > pilotLikeness(tuneAt(start), f_read, S) + 2.0 * kPlaceClear) {
                tune_reader->preambleAbsent(i);
                tune->preambleAbsent(i);
                if (!look_on) sent_mid = false;   // a look says nothing of what the lock goes by
                return true;
            }
            ++tune_miss_run;
            if (!tune->info().word_known || tune_miss_run >= kAirPreamblesMissedLimit)
                failTuneIn(CarrierAcquireFail::PreambleAbsent);
            return true;
        }
        tune_miss_run = 0;
        if (!look_on) sent_mid = true;
        const uint64_t j = tune_reader->symbolNumber(i, 0);
        tune_pre_at = static_cast<double>(start - static_cast<int64_t>(j * sym) + ep.deviation);
        tune_pre_j  = static_cast<double>(j) - 0.5 * static_cast<double>(K);
        aimTuneWindow();
        double r = 0.0, sigma = 0.0;
        const size_t found = static_cast<size_t>(static_cast<int64_t>(pos) + ep.deviation);
        if (longSymbolResidual(found, f_read, r, sigma)) {
            const double spacing = sampleRate() / static_cast<double>(N);
            const double most = kDriftMaxStepSubcarriers * spacing;
            if (std::fabs(r) >= kDriftDeadbandSigmas * sigma && std::fabs(r) >= 2e-5 * spacing)
                tune_reader->setReadOffset(f_read + std::max(-most, std::min(most, r)));
        }
        if (!look_on) trial_pres.push_back({i, start + ep.deviation, tune_reader->readOffset()});
        return true;
    }

    static bool finite(const PilotValues& q) {
        for (const std::complex<double>& v : q)
            if (!std::isfinite(v.real()) || !std::isfinite(v.imag())) return false;
        return true;
    }

    /// Samples are missing after the last one given. What a lock can still cut
    /// from the samples before the hole is decoded; nothing else before it is
    /// of use, since no attempt can be read across it.
    /// `lost`: how many, 0 when that is not known.
    void holeInStream(uint64_t lost) {
        slip_end = true;
        while (state == CarrierRxState::Locked && !stalled()) {
            const uint64_t before = st.frames;
            if (!oneFrameAir()) break;
            if (st.frames == before) ++stall_steps;
        }
        slip_end = false;
        if (state == CarrierRxState::Acquiring) failTuneIn(CarrierAcquireFail::SamplesLost);
        hole_told = lost > 0;
        loseLock(CarrierLockLoss::SamplesLost);
        hole_told = false;
        movePlaces(lost);
        far_waiting = 0;   // the rest of those runs is on the other side of the hole
        consume(avail());
        as_on = false;     // no sum of the search reaches over it
        dropAttempt();
        forgetFailed();
        raw_abs0 += raw.size();
        raw.clear(); raw_rd = 0; forgetBlocks();
    }

    /// The next step of the attempt is the preamble before its next frame.
    bool tunePreambleNext() const {
        const uint64_t i = tune_reader->nextFrame();
        return tune_reader->nextSymbol() == 0 && i > 0 && i % cfg.air.preamble_every_frames == 0 && tune_pre_frame != i;
    }

    /// One step of the attempt: a preamble among its frames, or one symbol.
    /// False when the buffer does not hold it yet; true after a step, also one
    /// that ended the attempt.
    bool tuneInStep() {
        if (tunePreambleNext()) return tuneInPreamble(tune_reader->nextFrame()) || !reading();
        const int64_t at = tune_reader->nextStart();
        const int64_t end = at + static_cast<int64_t>(sym);
        if (!holdUpTo(end)) return !reading();
        const PilotValues q = tune_reader->read(buf.data() + tuneAt(at));
        if (guard_state && !finite(q)) {
            // The sums the decisions are taken on would never hold a number again.
            if (!look_on) ++st.state_resets;
            failTuneIn(CarrierAcquireFail::SamplesLost);
            return true;
        }
        AirAcquire::Status status = tune->push(q);

        // What this symbol decided, with its last sample as the time.
        CarrierAcquireInfo& info = look_on ? look_info : tune_info;
        const CarrierAcquireInfo was = info;
        info = tune->info();
        info.at_preamble = was.at_preamble;
        info.at_word = was.at_word;
        info.at_counter = was.at_counter;
        const uint64_t now = inputIndex(tuneAt(end));
        if (info.word_known && !was.word_known) {
            info.at_word = now;
            // The decoder is made here, while nothing waits for a decode. A mode
            // this carrier's plan cannot carry was not sent on it: such a word
            // counts as none. A look makes no decoder until it has confirmed.
            if (look_on ? !carrierModeProblem(cfg, info.mode).empty() : !streamFor(info.mode).ok()) {
                failTuneIn(CarrierAcquireFail::WordDeadline);
                return true;
            }
        }
        if (info.counter_known &&
            (!was.counter_known || info.counter_replaced != was.counter_replaced)) {
            // The first counter, or one that takes the place of another: its slip
            // is what the model in force leaves over, so it adds to the model.
            info.at_counter = now;
            moveTuneModel(info.slip_samples);
            tune->replaceStored(tune_reader->referencedFrames());
            if (trial.begun && !look_on) ++st.trial_restarts;
            trial.begun = false;   // it ran under the counter before
        }
        // A look reads beside a lock that decodes for itself.
        if (status == AirAcquire::Status::Running && info.word_known && info.counter_known && !look_on && trial_wanted) {
            if (!trial.begun) beginTrial(info);
            if (trialStep(end)) {
                status = tune->confirmByPayload();
                info.by_payload = tune->info().by_payload;
                ++st.acq_by_payload;
            }
        }
        if (status == AirAcquire::Status::Failed) {
            failTuneIn(info.last_fail);
        } else if (status == AirAcquire::Status::Confirmed) {
            // The model has taken the slip of the counter in force, so a second
            // decision that reads much more agrees with it by chance only.
            if (!(std::fabs(info.slip_again_samples) <= tune_slip_most)) {
                tune->failTiming();
                failTuneIn(CarrierAcquireFail::Timing);
                return true;
            }
            info.at_confirmed = now;
            if (look_on) {
                lookConfirmed();
                return true;
            }
            if (tune_gone > buf_abs0) dropFront(static_cast<size_t>(tune_gone - buf_abs0));
            startStream(static_cast<uint8_t>(airWordEncode(info.mode, info.version)), tune->frame0Counter(),
                        info.frames_read);
            ++st.acquisitions;
        }
        return true;
    }

    /// The pilots of a frame weighed by the noise known on each, mean weight
    /// one. The word and the counter are read from products of two of them:
    /// under an interferer a few buried pilots outweigh all the clean ones, and
    /// frames that decode would not read as the lock's. One that comes on right
    /// on a pilot is not in that noise yet, and as long as the frames read as
    /// another word nothing is learned from them: a pilot over ten times the
    /// median of this frame's is taken for noise as a whole. Where more than one
    /// in four are, the others are weak, in a notch or behind a filter.
    void weighPilots(std::vector<PilotValues>& q) const {
        const auto& al = demod->allocation();
        const SampleBuf& nb = demod->noiseVariancePerBin();
        const ComplexBuf& H = demod->channelEstimate();
        const size_t np = al.pilot_indices.size();
        if (np == 0 || nb.size() != N || H.size() != N) return;
        double signal = 0.0;
        for (const size_t b : al.pilot_indices) signal += static_cast<double>(std::norm(H[b])) / static_cast<double>(np);
        std::vector<double> w(np), got(np, 0.0);
        double sum = 0.0, symbols = 0.0;
        for (const PilotValues& s : q) {
            if (s.size() != np) continue;
            for (size_t k = 0; k < np; ++k) got[k] += std::norm(s[k]);
            symbols += 1.0;
        }
        std::vector<double> sorted = got;
        std::nth_element(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(np / 2), sorted.end());
        double loud = 10.0 * sorted[np / 2];
        if (4 * static_cast<size_t>(std::count_if(got.begin(), got.end(), [&](double x) { return x > loud; })) > std::max<size_t>(np, 4)) loud = 0.0;
        for (size_t k = 0; k < np; ++k) {
            const double n = got[k] > loud && loud > 0.0 ? std::max<double>(nb[al.pilot_indices[k]], got[k] / symbols) : nb[al.pilot_indices[k]];
            if (!(n > 0.0) || !(signal > 0.0)) return;
            sum += w[k] = 1.0 / (2.0 * n + n * n / signal);
        }
        if (!std::isfinite(sum) || !(sum > 0.0)) return;
        for (double& v : w) v = std::sqrt(v * static_cast<double>(np) / sum);
        for (PilotValues& s : q)
            if (s.size() == np)
                for (size_t k = 0; k < np; ++k) s[k] *= w[k];
    }

    /// The word's soft vector of one frame, from its own pilots.
    PilotValues wordVector(const std::vector<PilotValues>& q) const {
        const AirPilotPlan& plan = *cfg.air.pilots;
        PilotValues x((plan.symbols - 1) * plan.groups, std::complex<double>(0.0, 0.0));
        for (uint32_t s = 1; s < plan.symbols; ++s)
            if (q[s].size() == plan.pilots && q[s - 1].size() == plan.pilots)
                airWordAccumulate(plan, s, q[s], q[s - 1], x);
        return x;
    }

    std::vector<PilotValues> seen_before;   ///< the pilots of the frame before; empty: none
    std::vector<PilotValues> steps;         ///< boundary products of the last kCounterSteps frames, without a gap
    std::vector<double>      step_factors;  ///< and how much further than a frame each reaches

    /// Whether the pilots step from the frame before to this one, `seen`, by the
    /// lock's counter: it is the best of all 64 for this step, and for the last
    /// kCounterSteps together, so that noise passes for it neither right after a
    /// change nor later. A clock offset only turns the pilots, `stretch` times as
    /// much over a boundary with a preamble in it.
    bool readsCounter(std::vector<PilotValues>&& seen, double stretch) {
        const AirPilotPlan& plan = *cfg.air.pilots;
        const auto whole = [&](const std::vector<PilotValues>& q) {
            return q.size() == plan.symbols &&
                   std::all_of(q.begin(), q.end(), [&](const PilotValues& v) { return v.size() == plan.pilots; });
        };
        const bool pair = whole(seen_before) && whole(seen);
        if (!pair) {
            forgetSteps();
        } else {
            if (steps.size() == kCounterSteps) {
                steps.erase(steps.begin());
                step_factors.erase(step_factors.begin());
            }
            steps.push_back(airBoundaryProduct(seen_before, seen, 0, plan.symbols));
            step_factors.push_back(stretch);
        }
        seen_before = std::move(seen);
        if (!pair) return false;
        const AirSlipGrid g = airSlipGrid(plan);
        const auto reads = [&](size_t n) {
            const std::vector<PilotValues> e(steps.end() - static_cast<ptrdiff_t>(n), steps.end());
            const std::vector<double> f(step_factors.end() - static_cast<ptrdiff_t>(n), step_factors.end());
            return decideCounter(plan, e, g.dmax, g.step, -1, nullptr, &f).best ==
                   static_cast<int>((air_f + kAirSuperframeFrames - n) % kAirSuperframeFrames);
        };
        return reads(1) && (steps.size() == 1 || reads(steps.size()));
    }

    void forgetSteps() {
        seen_before.clear();
        steps.clear();
        step_factors.clear();
    }

    /// The declared word against a soft vector: `ok` when it is the best of all
    /// messages, `power` the share of the vector it holds.
    void readWord(const PilotValues& x, bool& ok, float& power) const {
        std::complex<double> c(0.0, 0.0);
        double nrm = 0.0;
        for (size_t j = 0; j < x.size(); ++j) {
            c += airWordCodeBit(air_word, j) ? -x[j] : x[j];
            nrm += std::norm(x[j]);
        }
        power = nrm > 0.0 ? static_cast<float>(std::norm(c) / (static_cast<double>(x.size()) * nrm)) : 0.f;
        ok = nrm > 0.0 && decodeWord(x).message == air_word;
    }

    /// Whether a word that may be sent fits a soft vector better than the
    /// lock's: the best of the 64 of version 0 is another one.
    bool readsOtherWord(const PilotValues& x) const {
        double best = -1.0;
        uint8_t word = air_word;
        for (unsigned mode = 0; mode < 64; ++mode) {
            const uint8_t w = airWordEncode(mode, 0);
            std::complex<double> c(0.0, 0.0);
            for (size_t j = 0; j < x.size(); ++j) c += airWordCodeBit(w, j) ? -x[j] : x[j];
            if (std::norm(c) > best) { best = std::norm(c); word = w; }
        }
        return best > 0.0 && word != air_word;
    }

    /// The same, and past chance: pilots that carry another mode's signs. The
    /// tracker would read a channel and an offset into them that are not there.
    bool clearlyOtherWord(const PilotValues& x) const {
        double best = -1.0, own = 0.0, nrm = 0.0;
        for (const auto& v : x) nrm += std::norm(v);
        for (unsigned mode = 0; mode < 64; ++mode) {
            const uint8_t w = airWordEncode(mode, 0);
            std::complex<double> c(0.0, 0.0);
            for (size_t j = 0; j < x.size(); ++j) c += airWordCodeBit(w, j) ? -x[j] : x[j];
            if (w == air_word) own = std::norm(c);
            else best = std::max(best, std::norm(c));
        }
        return best - own > kOtherWordClear * nrm;   // of noise alone, each is one of these
    }

    // ---- the look beside the lock ----
    // The word and the counter read again as an attempt reads them, from a
    // preamble the lock found on, while the lock goes on. It uses the attempt's
    // reader, which is idle while a lock is held, reads only samples the lock
    // has consumed, and writes nothing the lock reads.

    /// A place where a periodic preamble belongs, found there or not.
    struct PreamblePlace {
        uint64_t at;         ///< absolute index of the first sample after it
        uint32_t f;          ///< the lock's counter of the frame after it
        size_t   n;          ///< frame_count of that frame
        double   offset_hz;  ///< carrier offset the demodulator turned out of it
        bool     found;
        uint64_t frames;     ///< st.frames and failed codewords when it was noted
        uint64_t failed;
        uint64_t failed_weak;
    };
    std::deque<PreamblePlace> places;   ///< of this lock, whose samples are held, oldest first
    /// The drift retunes of this lock on samples still held, oldest first.
    struct Retune { uint64_t at; double hz; };
    std::vector<Retune> retunes;
    bool          look_on = false;
    PreamblePlace look_place{};      ///< the preamble the look began on
    CarrierAcquireInfo look_info;
    CarrierRx::TrackingForTest tracking;
    double   np_since = 0.0;
    std::vector<float> cell_h2;           ///< channel power of each cell of the frame, 0 for a marked symbol
    double   np_known = 0.0;         ///< delay the resampler has put on the signal up to np_known_at, samples
    uint64_t np_known_at = 0;
    /// The same up to buf index `at_abs`, from the ratios of the blocks that made buf.
    double knownDelay(uint64_t at_abs) {
        if (at_abs > np_known_at && np_known_at != 0)
            for (size_t k = 0; k < blocks.size(); ++k) {
                const uint64_t a = std::max(np_known_at, blocks[k].out);
                const uint64_t b = std::min(at_abs, k + 1 < blocks.size() ? blocks[k + 1].out : at_abs);
                if (b > a) np_known -= (blocks[k].before.step() - 1.0) * static_cast<double>(b - a);
            }
        np_known_at = at_abs;
        return np_known;
    }
    bool     slip_had_pre = false;   ///< what that frame's preamble was
    size_t   slip_pre_taken = 0;
    bool     slip_wait = false;      ///< the frame in hand waits for samples, its preamble consumed
    bool     look_owed = false;      ///< its preamble was missed, and lookBack() waits for what the pilots say
#include "carrier_slip.inl"
#include "carrier_air_search.inl"
#include "carrier_return.inl"
    size_t   look_retune = 0;        ///< the next of retunes the look's reader is told
    size_t   look_after = 0;         ///< the next look begins on a preamble before this frame_count or later
    uint64_t look_quiet = 0;         ///< samples since the last decoded codeword, the lock, or a look that confirmed it
    size_t   look_waits = 0;         ///< looks in a row that confirmed the lock
    uint64_t look_read = 0;          ///< samples the look has read
    uint64_t look_fails = 0;         ///< looks in a row that confirmed nothing
    uint64_t look_pause = 0;         ///< samples until the next look may begin
    bool     look_due = false;       ///< the wait is over, and no look since has confirmed anything
    bool     slip_count_sure = false;   ///< this lock's count has been borne out: by a codeword, or by the pilots' own steps
    bool     slip_look = false;      ///< the pilots have said nothing for long: a look is wanted now
    uint32_t failed_run = 0;         ///< frames in a row that failed
    uint32_t other_run = 0;          ///< frames in a row whose pilots read as another mode's word
    size_t   other_from = 0;         ///< frame_count of the first of them
    uint64_t other_at = 0;           ///< and its first sample, absolute, while the search without preambles keeps count of the frames
    PilotValues other_sum;           ///< their soft vectors added up

    /// First sample that must be held for a look from this place: its preamble,
    /// and what a timing correction right after it can put back.
    uint64_t lookFrom(const PreamblePlace& p) const {
        const uint64_t back = pre_len + 2 * hist_keep;
        return p.at > back ? p.at - back : 0;
    }

    /// The preamble before this place is whole in the buffer. That of a lock
    /// made by an attempt is not: the attempt gave up what came before it.
    bool preambleHeld(const PreamblePlace& p) const { return p.at >= buf_abs0 + pre_len; }

    void forgetLooks() {
        look_on = false;
        look_due = false;
        slip_look = false;
        look_after = 0;
        look_quiet = 0; look_waits = 0;
        look_fails = 0; look_pause = 0;
        failed_run = 0; other_run = 0;
        places.clear();
        retunes.clear();
        endBeside();
    }

    /// Note the place of a preamble, ahead of the frame about to be cut.
    void notePlace(uint64_t at, bool found) {
        places.push_back({at, air_f, frame_count, static_cast<double>(demod->fractionalCFOHz()), found,
                          st.frames, st.codewords - st.codewords_ok,
                          st.layer[1].codewords - st.layer[1].decoded});
        while (places.size() > 1 && places[1].n + kLookBehindFrames <= frame_count) places.pop_front();
        const uint64_t oldest = std::min(look_on ? look_place.at : places.front().at, places.front().at);
        size_t dead = 0;
        while (dead < retunes.size() && retunes[dead].at < oldest) ++dead;
        retunes.erase(retunes.begin(), retunes.begin() + static_cast<ptrdiff_t>(dead));
        look_retune -= std::min(look_retune, dead);
    }

    void beginLook(const PreamblePlace& p) {
        if (at_own) dropAttempt();   // one look at a time
        look_place = p;
        look_on = true;
        slip_look = false;
        look_read = 0;
        look_retune = 0;
        while (look_retune < retunes.size() && retunes[look_retune].at < p.at) ++look_retune;
        double offset = p.offset_hz, r = 0.0, sigma = 0.0;
        if (longSymbolResidual(static_cast<size_t>(p.at - buf_abs0) - pre_len, offset, r, sigma)) offset += r;
        startReading(p.at, offset, look_info);
        ++st.looks;
    }

    /// The look is over. With `agreed` it confirmed what the lock holds.
    void endLook(bool agreed) {
        if (look_on) look_after = look_place.n + 1;   // a look at the lock's own place has none
        look_on = false;
        if (!agreed) {
            look_pause = std::min(std::min(look_fails++, kLookPauseMost) * look_read,
                                  static_cast<uint64_t>(kLookPauseSeconds * sampleRate()));
            return;
        }
        look_fails = 0;
        look_due = false;
        look_quiet = 0;
        ++look_waits;
        failed_run = 0; other_run = 0;
        // An attempt that has read another signal's word goes on.
        if (!at_on || !at_tune->sawWord()) endBeside();
    }

    /// The look has confirmed a word and a counter.
    void lookConfirmed() {
        const uint8_t word = static_cast<uint8_t>(airWordEncode(look_info.mode, look_info.version));
        const uint32_t counter = tune->frame0Counter();
        if (word == air_word && counter == look_place.f) {
            ++st.looks_same;
            endLook(true);
        } else if (buf.size() - tuneAt(0) + rawAvail() + pre_len + frame_len > cap) {
            failTuneIn(CarrierAcquireFail::SamplesLost);   // more to cut again than may wait
        } else {
            moveLock(word, counter);
        }
    }

    /// Back to the look's preamble, and on from there with the word and the
    /// counter it confirmed: what the lock did to the samples since is undone,
    /// the channel is measured on that preamble as at a lock, and the frames
    /// are cut again.
    void moveLock(uint8_t word, uint32_t counter) {
        const PreamblePlace p = look_place;
        const size_t again = frame_count - p.n;
        const bool keep_loop = ref_power > 0.f;   // it has decoded: its clock loop ran on right frames before the change
        for (size_t i = retunes.size(); i > 0 && retunes[i - 1].at >= p.at; --i)
            retuneFrom(static_cast<size_t>(retunes[i - 1].at - buf_abs0), -retunes[i - 1].hz);
        forgetLooks();
        rd = static_cast<size_t>(p.at - buf_abs0);
        const ComplexBuf long_syms(buf.begin() + static_cast<ptrdiff_t>(rd - K * sym), buf.begin() + static_cast<ptrdiff_t>(rd));
        if (sfo_active) resampleAgain(keep_loop);
        demod->reset();
        const bool ok = demod->processPreamble(long_syms, PreambleUse::Acquire, K, true);
        frame_count = 0;
        silent_fails = 0;
        stall_consumed = 0;
        stall_steps = 0;
        pending_advance = 0;
        lb_run = 0; lb_pre.clear();
        pre_pending_frame0 = true;
        resetDriftRate(0.5 * static_cast<double>(K * sym));
        disc_marks.clear();
        for (const FrontEvent& e : fe_held)
            if (e.from + discGuard() >= p.at) disc_marks.push_back(e.from);
        ++st.lock_moves;
        st.frames_again += st.frames - p.frames;
        const uint64_t again_strong = st.codewords - st.codewords_ok - p.failed;
        st.codewords_again += again_strong;
        st.layer[0].again += again_strong;
        st.layer[1].again += st.layer[1].codewords - st.layer[1].decoded - p.failed_weak;
        dep.onStreamBreak();
        dep_weak.onStreamBreak();
        startStream(word, counter, again);
        if (!ok) loseLock(CarrierLockLoss::SamplesLost);
    }

    /// After a frame of the lock: go on with the look, or begin one when its
    /// time has come. `x` is the frame's soft vector of the word.
    void lookBeside(bool decoded, bool failed, const PilotValues& x, size_t samples) {
        const bool every = look_for_test == LookForTest::EveryPreamble;
        if (look_for_test == LookForTest::Never) return;
        look_pause -= std::min<uint64_t>(look_pause, samples);
        if (decoded) {
            look_fails = 0; look_pause = 0;
            failed_run = 0;
            look_quiet = 0; look_waits = 0;
            look_due = false;
            slip_look = false;
            if (look_on && !every) look_on = false;
        } else {
            if (failed) ++failed_run;
            look_quiet += samples;
        }
        if (decoded || !readsOtherWord(x)) {
            other_run = 0;
        } else {
            if (other_run == 0) { other_from = frame_count - 1; other_at = as_marks.empty() ? buf_abs0 + rd : as_marks.back().at; other_sum.assign(x.size(), std::complex<double>(0.0, 0.0)); }
            ++other_run;
            for (size_t j = 0; j < x.size(); ++j) other_sum[j] += x[j];
        }
        const bool by_word = failed_run >= kLookFailedFrames && other_run >= kLookFailedFrames && readsOtherWord(other_sum);
        // A look that began before the word changed would read two words.
        if (look_on && !every && by_word && look_place.n < other_from && placeAt(other_from).n > look_place.n) look_on = false;

        constexpr size_t kWaits = sizeof(kLookWaitSeconds) / sizeof(kLookWaitSeconds[0]);
        if (!look_on && !by_word && !look_due &&
            static_cast<double>(look_quiet) >= kLookWaitSeconds[std::min(look_waits, kWaits - 1)] * sampleRate()) {
            look_due = true;
            // The word can read on a timing that is not the transmission's: look
            // for a preamble where this lock expects none as well.
            if (lookBackOneInterval()) return;
        }
        bool own = false;
        if (!look_on && (every || (look_pause == 0 && (by_word || look_due || slip_look)))) {
            // From the preamble before the first frame that read as another
            // word, or from the last one found. After a look that failed, or
            // when that one is not held (the preamble of a tune-in never is),
            // from a later one.
            PreamblePlace p = placeAt(by_word ? other_from : frame_count);
            if (by_word && (!p.found || p.n < look_after))
                for (size_t i = places.size(); i > 0 && places[i - 1].n >= look_after; --i)
                    if (places[i - 1].found && preambleHeld(places[i - 1])) p = places[i - 1];
            if (p.found && p.n >= look_after) beginLook(p);
            // With no preamble held the pilots alone are read, from the next frame on.
            own = !p.found && !every && (by_word || look_due || buf_abs0 + rd >= at_rest);
        }
        const uint64_t until = look_on ? tune_reader->nextFrame() + kLookPace : 0;
        while (look_on && tune_reader->nextFrame() < until)
            if (!tuneInStep()) break;
        if (state == CarrierRxState::Locked) searchBeside(decoded, own, by_word);
    }

    /// The last preamble found before frame `n` or an earlier one. Not found
    /// when none is held.
    PreamblePlace placeAt(size_t n) const {
        for (size_t i = places.size(); i > 0; --i)
            if (places[i - 1].found && places[i - 1].n <= n && preambleHeld(places[i - 1])) return places[i - 1];
        return {};
    }

    /// lookBack() over the last preamble interval, whatever the frames in it
    /// read as. The places of the lock's own preambles are known.
    bool lookBackOneInterval() {
        if (places.empty()) return false;
        const uint64_t now = buf_abs0 + rd, span = preambleCadence();
        lb_from_abs = lb_done_abs = std::max(lookFrom(places.front()), now > span ? now - span : 0);
        lb_pre.clear();
        for (const PreamblePlace& p : places) lb_pre.push_back(p.at - pre_len + (long_off - short_total));
        const bool moved = lookBack();
        lb_run = 0; lb_pre.clear();
        return moved;
    }

    /// Cut, demodulate and decode one frame. False when the buffer does not
    /// hold it yet.
    bool oneFrameAir() {
        // A preamble precedes every frame whose counter is a multiple of the
        // cadence; the one before the lock's first frame is already consumed.
        if (pre_pending_frame0 || pilot_start) slip_wait = false;
        const bool again = slip_wait;   // this frame came as far as slipCheck() before
        bool every = false, by_pilots = false;   // a preamble stands before this frame, and its pilots say so
        if (frame_count > 0 && air_f % cfg.air.preamble_every_frames == 0 && !slip_wait) {
            if (!fill(frame_len)) return false;
            const int stands = preamblePlace(by_pilots);
            if (stands < 0) return false;
            every = stands > 0;
        }
        int off_place = 0;   // samples the preamble found stands after the window
        const size_t need = (every ? pre_len : 0) + frame_len;
        if (!fill(need)) return false;
        if (!tracking.cut_frames) return true;
        if (tracking.pass_frames) { consume(need); return true; }
        // Only now: the read position may have been past the last sample held.
        if (tracking.pilots && !again && !followOffset()) return true;
        const uint64_t frame_abs = buf_abs0 + rd;
        if (frame_count == 0) {
            aliveNow();
            heard_mid = heard_zero = -1;
            place_showed = false;
            lock_from = alive_at;
            miss_from_abs = frame_prev_abs = frame_abs;
            lb_run = 0; lb_pre.clear();
        }
        lb_hold_on = true;
        // Without preambles none is missed, and no search reaches further back.
        lb_hold_abs = sent_mid ? std::min(miss_from_abs, frame_prev_abs) : frame_prev_abs;
        farDue();

        bool refreshed = false;
        if ((tracking.skip_preambles || tracking.pilots) && (pre_pending_frame0 || pilot_start)) {   // the first frame of a lock
            np_since = tracking.skip_preambles || pilot_start ? 0.0 : 0.5 * static_cast<double>(K * sym);
            slip_count_sure = false; undecoded = 0; undecoded_words = 0; lock_decoded = false; weak_ok_at = 0;
            slip_tries = 0; slip_need = 0;   // slip_gaps stays: what was put into the buffer is still in it
            slip_dead_from = 0; slip_hold = std::numeric_limits<size_t>::max(); look_owed = false;
            np_known = 0.0; np_known_at = 0;
            if (!pilot_start) {   // that has set both, and they hold what it found
                demod->setPilotTracking(tracking.pilots);
                demod->setCellNoise(tracking.pilots);
            }
            pilot_start = false;
        }
        if (every && !tracking.skip_preambles && far_suspect) farLookAtPreamble();
        if (every && tracking.skip_preambles) {
            refreshed = true;
            np_since += static_cast<double>(pre_len);
            demod->passTime(static_cast<double>(pre_len) / static_cast<double>(sym));
            consume(pre_len);
            dr_n += static_cast<double>(pre_len);
            miss_run = 0;
            miss_from_abs = frame_prev_abs = buf_abs0 + rd;
            lb_run = 0; lb_pre.clear();
        } else if (every) {
            const ExpectedPreamble ep = checkExpectedPreamble(rd, static_cast<double>(demod->fractionalCFOHz()));
            if (ep.present) {
                // It stands where it should, and that is what it is looked at
                // for. Read, it would put one look at the channel, the noise,
                // and the paths in place of what the pilots know from many
                // frames: that lost 33 % of the codewords in a 5 Hz fade where 12 %
                // are lost without it, and all of them beside an interferer that
                // costs none.
                // After a move of the window that the demodulator has not been
                // told of, only a preamble that is read tells it.
                const bool glanced = tracking.glance && slip_dead_from == 0 && !demod->wideRefreshDue() &&
                                     std::abs(ep.deviation) <= static_cast<int>(std::max<size_t>(cp / 2, 1)) && demod->pilotsHold();
                if (glanced) {
                    // Its long symbols tell the carrier's drift better than
                    // pilots can, and that touches nothing else.
                    if (tracking.pilots) readPreambleOffset();
                    else if (retuneForDrift()) return true;
                    np_since += static_cast<double>(pre_len);
                    demod->passTime(static_cast<double>(pre_len) / static_cast<double>(sym));
                    consume(pre_len);
                    dr_n += static_cast<double>(pre_len);
                    if (tracking.pilots && !followOffset()) return true;
                } else if (!takePeriodicPreamble(ep)) {
                    return true;
                }
                refreshed = true;
                off_place = ep.deviation;
                miss_run = 0;
                if (tracking.pilots && !glanced) {
                    np_since = 0.5 * static_cast<double>(K * sym);
                    const double mid = sfo_active ? knownDelay(buf_abs0 + rd - K * sym / 2) : 0.0;
                    demod->preambleRead(static_cast<double>(pre_len) / static_cast<double>(sym),
                                               0.5 * static_cast<double>(K - 1), sfo_active ? &mid : nullptr);
                }
                miss_from_abs = frame_prev_abs = buf_abs0 + rd;
                lb_run = 0; lb_pre.clear();
            } else if (by_pilots) {
                // The frame behind it stands where one puts it: a fade, or a
                // burst, took the preamble and nothing else.
                refreshed = true;
                ++st.preambles_missed;
                miss_run = 0;
                np_since += static_cast<double>(pre_len);
                demod->passTime(static_cast<double>(pre_len) / static_cast<double>(sym));
                consume(pre_len);
                dr_n += static_cast<double>(pre_len);
                miss_from_abs = frame_prev_abs = buf_abs0 + rd;
                lb_run = 0; lb_pre.clear();
            } else if (ep.silent && ++silent_fails >= SIGNAL_GONE_FRAMES && !pilotsAlone(air_f)) {
                // A silent preamble counts as a silent frame that failed does,
                // no more: one short dropout can fall on a preamble as well as on a frame.
                // Where the pilots alone tell the end of the signal, neither does.
                loseLock(CarrierLockLoss::SignalGone);
                return true;
            } else {
                // No preamble to read. When samples were dropped or repeated
                // it stands elsewhere: search all that came since the last one
                // found, as far as this one could reach. The search gives the
                // start of the short block, which the pad stands before.
                // In a fade it can read this very preamble one symbol out of
                // place, so a place that near counts only at the second miss,
                // which searches the same samples again.
                ++miss_run;
                lb_pre.push_back(frame_abs + (long_off - short_total));
                lb_from_abs = lb_done_abs = sent_mid ? miss_from_abs : std::max(miss_from_abs, frame_prev_abs);
                const size_t near = miss_run < kAirPreamblesMissedLimit ? sym + cp : cp;
                // The first miss is the pilots' to put right, under the lock held:
                // a preamble that stands elsewhere because samples were lost can be
                // found here and yet not be read, beside an interferer. The look
                // follows when they find no place for the frame behind it.
                look_owed = tracking.pilots && tracking.repair_slips && slip_count_sure &&
                            slip_dead_from == 0 && miss_run < kAirPreamblesMissedLimit;
                if (!look_owed && lookBack(pre_len + sym + cp, static_cast<uint64_t>(near))) return true;
                lb_run = 0;
                // Otherwise its place is passed over and the channel estimate
                // stays.
                ++st.preambles_missed;
                far_suspect = tracking.pilots;
                if (miss_run >= kAirPreamblesMissedLimit && (!tracking.pilots || (undecoded >= kUndecodedFramesLimit && undecoded_words >= kUndecodedWordsLimit))) {
                    loseLock(CarrierLockLoss::PreamblesMissed);
                    return true;
                }
                consume(pre_len);
                dr_n += static_cast<double>(pre_len);
                if (tracking.pilots) {
                    np_since += static_cast<double>(pre_len);
                    demod->passTime(static_cast<double>(pre_len) / static_cast<double>(sym));
                }
            }
        }
        const bool had_pre = refreshed || pre_pending_frame0 || (again && slip_had_pre);
        const size_t pre_taken = (every || pre_pending_frame0) ? pre_len : again ? slip_pre_taken : 0;
        followTold();
        if (every || pre_pending_frame0)
            notePlace(static_cast<uint64_t>(static_cast<int64_t>(buf_abs0 + rd) + off_place), had_pre);
        pre_pending_frame0 = false;

        // A frame that waits in slipCheck() comes here again with `every` and
        // `refreshed` off.
        if (!again) { slip_behind_pre = every && refreshed; slip_before = slip_st.slips; }
        air_signs->setFrame(air_f);
        std::vector<PilotValues> seen(S);
        if (tracking.pilots && tracking.repair_slips) {
            std::vector<double> known;
            if (sfo_active) {
                const double k0 = np_known; const uint64_t a0 = np_known_at;
                for (size_t s = 0; s < S; ++s) known.push_back(knownDelay(buf_abs0 + rd + s * sym + sym / 2));
                np_known = k0; np_known_at = a0;
            }
            slip_wait = !slipCheck(known);   // the preamble before this frame has been stepped over
            slip_had_pre = had_pre; slip_pre_taken = pre_taken;
            if (slip_wait) return false;
            if (slip_hold > 0) slip_sure_to = buf_abs0 + rd + std::min(slip_hold, S) * sym;
            if (look_owed) {
                look_owed = false;
                if (slip_dead_from != 0 && lookBack(sym + cp, static_cast<uint64_t>(sym + cp))) return true;
            }
            if (slip_dead_from != 0 && buf_abs0 + rd + frame_len - slip_dead_from >
                                           static_cast<uint64_t>(std::max(0.5 * sampleRate(), 2.0 * static_cast<double>(frame_len)))) {
                // The search over all it reaches has found nothing for that long.
                // (While the run of dead frames lasts it looks no further ahead.)
                if (tracking.skip_preambles) {
                    slip_dead_from = 0;
                    ++slip_st.drops;
                    loseLock(CarrierLockLoss::SamplesLost);
                    return true;
                }
                // With preambles read, a wrong counter or word looks the same:
                // a look reads both and moves the lock, and samples gone beyond
                // the search's reach end it by the missed preambles.
                slip_look = true;
            }
        }
        if (tracking.pilots && sfo_active) {
            std::vector<double> known(S);
            for (size_t s = 0; s < S; ++s) known[s] = knownDelay(buf_abs0 + rd + s * sym + sym / 2);
            demod->setKnownDelays(std::move(known));
        }
        const double power = equalizeFrame(&seen);
        if (tracking.pilots && sfo_active) knownDelay(buf_abs0 + rd);
        if (tracking.pilots) weighPilots(seen);
        const PilotValues word_soft = wordVector(seen);
        const bool other = tracking.pilots && clearlyOtherWord(word_soft);
        if (tracking.pilots) {
            np_since += static_cast<double>(frame_len);
            const ModeFacts& mf = factsFor(last_mode.mode);
            demod->refineCellNoise(cells, cell_h2, mf.layered ? mf.points : mapperFor(last_mode.mode).constellation(), nv);
            const OFDMDemodulator::PilotRefresh pr = other ? OFDMDemodulator::PilotRefresh() : demod->refreshFromPilots(lock_decoded && undecoded_words < kPathsDoubtedWords);
            if (other) demod->passOverPilots();
            if (pr.ok) {
                np_since = 0.0;
                if (tracking.pilots && pr.offset_pairs > 0) {
                    // Of what the correction left; the chirp in force is a part of that.
                    const double back = pr.offset_age * static_cast<double>(sym) + 0.5 * static_cast<double>(N);
                    offsetRead(static_cast<double>(buf_abs0 + rd) - back, pr.offset_hz + dr_applied * (dr_n - back) / sampleRate(), pr.offset_sigma);
                }
            }
        }

        CarrierRxFrame rep;
        readWord(word_soft, rep.word_ok, rep.word_power);
        const bool counter_ok = sfo_active && readsCounter(std::move(seen), static_cast<double>(frame_len + pre_taken) /
                                                                                static_cast<double>(frame_len));
        const bool signs_right = counter_ok && rep.word_ok;
        rep.from_hold  = frame_count < hold_frames;
        if (rep.from_hold) ++st.frames_from_hold;
        rep.superframe = air_Z;
        rep.counter    = static_cast<uint8_t>(air_f);
        rep.mode       = last_mode.mode;
        const ModeFacts& facts = factsFor(last_mode.mode);
        // The pair numbers run by time where a layer says nothing, so a container's
        // time is that of the preambles this station sends.
        const double* const container_s = facts.container_s[static_cast<size_t>(heardPreambles())];
        pairs.setMode(facts.layered, container_s[0], container_s[1]);
        pairs.setTime(static_cast<double>(buf_abs0 + rd) / sampleRate(), static_cast<double>(frame_len) / sampleRate());
        const AirLayeredFrameReport got = air_stream->feedFrame(air_Z, air_f, cells.data(), nv.data(), dep, dep_weak);
        // The strong layer's report is the frame's: all that follows about the
        // lock reads it and nothing else.
        rep.stream          = got.strong;
        rep.layered         = got.layered;
        rep.weak            = got.weak;
        rep.weak_confidence = got.layered ? got.weak_confidence : 0.f;
        takeMessages();

        ++st.frames;
        stall_consumed = 0;
        stall_steps = 0;
        st.codewords    += rep.stream.completed;
        st.codewords_ok += rep.stream.decoded;
        const AirStreamFrameReport* const by_layer[2] = {&rep.stream, &rep.weak};
        for (int l = 0; l < 2; ++l) {
            st.layer[l].codewords += by_layer[l]->completed;
            st.layer[l].decoded   += by_layer[l]->decoded;
            st.layer[l].failed    += by_layer[l]->failed;
            st.layer[l].lost      += by_layer[l]->lost;
        }
        st.sides          = pairs.sides();
        st.sides_numbered = pairs.sidesNumbered();
        if (rep.layered && stereo.feed(static_cast<double>(frame_len + pre_taken) / sampleRate(), rep.weak) &&
            stereo.tooWeak())
            ++st.stereo_too_weak;
        rep.stereo_too_weak = stereo.tooWeak();

        rep.had_preamble = had_pre;
        rep.power        = std::isfinite(power)
                               ? static_cast<float>(std::min(power, static_cast<double>(std::numeric_limits<float>::max())))
                               : 0.f;
        rep.snr_db       = demod->snrEstimate();
        for (int l = 0; l < 2; ++l) rep.margin_db[l] = rep.snr_db - facts.loss_db[l];
        rep.evm_db       = std::numeric_limits<float>::quiet_NaN();
        rep.samples      = frame_len + pre_taken;
        const bool decoded = rep.stream.decoded > 0;
        if (rep.weak.decoded > 0) weak_ok_at = buf_abs0 + rd;
        if (decoded || signs_right) slip_count_sure = true;
        // What decodes is not cut on a dead timing; at most the codewords begun
        // before it died still do.
        if (decoded && slip_dead_from != 0) slip_dead_from = std::max(slip_dead_from, buf_abs0 + rd);
        if (decoded) {
            double err = 0.0, ref = 0.0;
            if (facts.layered) {
                for (const ComplexSample& y : cells) {
                    ComplexSample p = facts.points.front();
                    for (const ComplexSample& q : facts.points)
                        if (std::norm(y - q) < std::norm(y - p)) p = q;
                    err += std::norm(y - p);
                    ref += std::norm(p);
                }
            } else {
                const SymbolMapper& mp = mapperFor(last_mode.mode);
                const ComplexBuf& pts = mp.constellation();
                for (const ComplexSample& y : cells) {
                    const uint16_t d = mp.demapHard(y);
                    const ComplexSample p = pts[std::min<size_t>(d, pts.size() - 1)];
                    err += std::norm(y - p);
                    ref += std::norm(p);
                }
            }
            last_cells = cells;
            if (ref > 0.0)   // floored at -120 dB so an exact loopback reads a number
                rep.evm_db = 10.f * std::log10(static_cast<float>(std::max(err / ref, 1e-12)));
        }
        const uint32_t failed_now = rep.stream.failed;
        const bool read = rep.word_ok;
        // A preamble matches when the frame behind it stood where it was due.
        if (slip_behind_pre) {
            if (slip_st.slips != slip_before) far_suspect = true;
            else if (read && decoded) farMatched();
        }
        report(std::move(rep));

        if (guard_state && (!std::isfinite(power) || !estimatorsFinite())) {
            dropForBadState();
            return true;
        }
        if (!closeLoops(pre_taken != 0, signs_right)) return true;

        // A frame that decodes nothing and whose own pilots do not read as the
        // declared word may have been cut on a dead timing. The frame before it
        // is searched with it: noise reads as the word once in 256 frames. So is
        // the first frame after it that does read, for a preamble across the
        // boundary of the two: a new transmission can start on the old one's
        // frame grid.
        if (tracking.skip_preambles && tracking.pilots && tracking.repair_slips) {
            // The pilots alone say whether the timing is dead (slipCheck).
        } else if (!decoded && (!read || lb_run > 0)) {
            if (lb_run == 0) lb_from_abs = lb_done_abs = std::max(frame_prev_abs, miss_from_abs);
            lb_run = read ? 0 : lb_run + 1;
            if (lookBack()) return true;
        } else {
            lb_run = 0;
        }
        lock_decoded = lock_decoded || decoded;
        undecoded = decoded ? 0 : undecoded + 1;
        undecoded_words = decoded ? 0 : undecoded_words + failed_now;
        // A frame that reads as the declared word and decodes stands where the
        // lock says: the preambles missed before it were dropouts, and samples
        // that go missing now did so after it.
        if (read && decoded && miss_run > 0) {
            miss_run = 0;
            miss_from_abs = frame_abs + (again ? 0 : pre_taken);   // after a wait the frame stands behind its preamble
            lb_pre.clear();
        }
        frame_prev_abs = frame_abs;
        air_f = (air_f + 1) % kAirSuperframeFrames;
        if (air_f == 0) ++air_Z;

        levelRules(decoded, power);
        const double shows = pilotsAlive(word_soft, decoded);
        if (alive_at == buf_abs0 + rd) place_open = false;
        // Pilots that stood out at the place are the signal too: after a change
        // of mode its frames carry another word than the one declared. It was
        // there where the frame began; it may have ended in it.
        if (place_showed) alive_at = std::max(alive_at, place_at);
        if (shows > kPilotsShowSigmas || place_showed) {   // the signal is in this very frame
            if (heard_mid >= 0) sent_mid = heard_mid != 0;
            if (heard_zero >= 0) { sent_zero = heard_zero != 0; zero_heard = true; }
        }
        place_showed = false;
        heard_mid = heard_zero = -1;
        if (as_prefix && tracking.pilots && slip_count_sure && alive_at == buf_abs0 + rd) notePlaceOfSignal();
        // Another word is a signal too, and so is a stream found beside this
        // one: the attempt that reads it moves the lock, or fails within
        // kAirWordDeadlineFrames. A lock that ended first would take it along.
        const bool changed = as_prefix && (other || (at_on && at_beside && (!at_own || at_tune->sawWord())));
        if (pilotsAlone(air_f) && !changed && awayTooLong()) loseLock(CarrierLockLoss::SignalGone);
        if (state == CarrierRxState::Locked)
            lookBeside(decoded, !decoded && failed_now > 0, word_soft, frame_len + pre_taken);
        return true;
    }

    /// One step of what preambles open: a search window, or a step of the
    /// attempt. `looked` grows by the samples it went through. False while the
    /// samples it needs are not there.
    bool preambleStep(size_t& looked) {
        if (state == CarrierRxState::Searching) {
            if (!fill(acq_window)) return false;
            const uint64_t before = buf_abs0 + rd;
            acquire();
            const uint64_t after = buf_abs0 + rd;
            looked += after > before ? static_cast<size_t>(after - before) : 0;
        } else {
            const size_t before = tune_held;
            if (!tuneInStep()) return false;
            looked += tune_held - before;
        }
        return true;
    }

    // ------------------------------------------------------------------
    size_t process(const ComplexSample* samples, size_t n, size_t max_frames) {
        // The receiver takes a long call in parts, so that no call makes
        // the buffer grow. With a limit on the frames it also limits the work
        // that decodes none, the search and the reads of an attempt: as many
        // samples as the call brought, and one search window and one frame
        // more. An attempt that fails is searched again from its preamble on,
        // and that takes several calls: several failures in a row can leave the
        // receiver behind until a lock or a stretch without preambles. A look
        // back is made whole in one call, and counts against what follows it.
        // The held frames an attempt decodes are not counted: stopping for them
        // would leave samples unread, and a receiver that is behind would fall
        // further back until the attempt is cut. trialStep() paces them by the
        // symbols read. The attempt of the search without preambles has a limit
        // of its own, workOfCall(), and it catches up under it. The frames held
        // for a lock it makes wait for the next call.
        size_t done = 0, at = 0, looked = 0;
        if (max_frames == 0 || n > 0 || !at_same_share) {
            at_work = 0;
            at_work_most = max_frames != 0 ? workOfCall(n) : std::numeric_limits<size_t>::max();
        }
        const size_t look_limit = max_frames != 0
                                      ? n + acq_window + pre_len + frame_len
                                      : std::numeric_limits<size_t>::max();
        do {
            const size_t take = std::min(n - at, call_part);
            if (take > 0) push(screenInput(samples + at, take), take);
            at += take;
            for (;;) {
                if (stalled()) dropStalled();
                if (state != CarrierRxState::Locked) {
                    if (looked >= look_limit || at_work >= at_work_most) break;
                    if (state == CarrierRxState::Searching && place_set) { if (!takePlace()) break; continue; }
                    if (!searchStep(looked)) break;
                    if (max_frames != 0 && at_work > 0 && state == CarrierRxState::Locked) break;
                } else {
                    if (max_frames != 0 && done >= max_frames) break;
                    if (beside_left > 0) {
                        // The lock decodes nothing, so its next frame can wait,
                        // and so can those a lock that has moved cuts again.
                        const uint64_t moves = st.lock_moves;
                        goOnBeside();
                        if (beside_left > 0 || st.lock_moves != moves) break;
                        continue;
                    }
                    const uint64_t before = st.frames;
                    const bool went = oneFrameAir();
                    looked += looked_back;
                    looked_back = 0;
                    if (!went) break;
                    if (st.frames != before) ++done;
                    else ++stall_steps;
                }
            }
            // Hard cap: keep at most ~2 s of samples, or what an attempt may
            // hold (a producer outpacing the decode must not grow the buffer
            // without bound). Dropping samples from a locked stream is a hole
            // in it, and so it is from the samples an attempt holds.
            if (avail() + rawAvail() > cap) {
                if (state == CarrierRxState::Acquiring) failTuneIn(CarrierAcquireFail::SamplesLost);
                if (state == CarrierRxState::Locked) loseLock(CarrierLockLoss::SamplesLost);
                const size_t held = avail() + rawAvail();   // the loss may have resampled what is held
                size_t excess = held > cap ? held - cap : 0;
                if (excess > 0) {
                    as_on = false;
                    dropAttempt();
                    forgetFailed();
                }
                const size_t d = std::min(excess, avail());
                consume(d);
                excess -= d;
                if (excess > 0) { raw_rd += excess; forgetBlocks(); }
            }
        } while (at < n);
        farExpire();
        at_same_share = done > 0;
        return done;
    }
};

// ============================================================================
// Public interface
// ============================================================================

CarrierRx::CarrierRx(const CarrierLinkConfig& cfg) : impl_(std::make_unique<Impl>(cfg)) {}
CarrierRx::~CarrierRx() = default;

size_t CarrierRx::process(const ComplexSample* samples, size_t n, size_t max_frames) {
    const FlushTinyFloats flush;
    return impl_->process(samples, n, max_frames);
}

// The tags rise with every packet of either layer.
bool CarrierRx::pop(LinkPacket& out) {
    const LinkPacket* a = impl_->dep.front();
    const LinkPacket* b = impl_->dep_weak.front();
    return (b && (!a || b->tag < a->tag) ? impl_->dep_weak : impl_->dep).pop(out);
}

bool CarrierRx::popAmended(PairAmendment& out) { return impl_->pairs.popAmended(out); }

std::vector<CarrierRxFrame> CarrierRx::takeFrames() {
    std::vector<CarrierRxFrame> out;
    out.swap(impl_->frames);
    return out;
}

void CarrierRx::notifySamplesLost(uint64_t samples) {
    Impl& m = *impl_;
    if (!m.mendsHole(samples)) m.holeInStream(samples);
}

void CarrierRx::setBufferLimitForTest(size_t samples) { impl_->cap = samples; }

void CarrierRx::setGuardsForTest(bool input_screen, bool state_check) {
    impl_->guard_input = input_screen;
    impl_->guard_state = state_check;
}

void CarrierRx::dropLock() {
    Impl& m = *impl_;
    if (m.state == CarrierRxState::Acquiring) m.failTuneIn(CarrierAcquireFail::Requested);
    m.dropAttempt();
    m.loseLock(CarrierLockLoss::Requested);
}

void CarrierRx::reset() {
    impl_->resetAll();
    impl_->last_loss = CarrierLockLoss::Requested;
}

void CarrierRx::setAcquisitionForTest(uint8_t word, uint32_t frame_counter) {
    Impl& m = *impl_;
    unsigned mode = 0, version = 0;
    airWordDecode(word, mode, version);
    if (frame_counter >= kAirSuperframeFrames || !carrierModeProblem(m.cfg, static_cast<uint8_t>(mode)).empty())
        throw std::invalid_argument("setAcquisitionForTest: a counter past 63, or a mode that cannot be received");
    m.seam_set = true;
    m.seam_word = word;
    m.seam_f = frame_counter;
}

void CarrierRx::setPlaceForTest(uint64_t first_sample, double offset_hz, uint8_t word, uint32_t counter, size_t symbols) {
    Impl& m = *impl_;
    unsigned mode = 0, version = 0;
    airWordDecode(word, mode, version);
    if (counter >= kAirSuperframeFrames || !carrierModeProblem(m.cfg, static_cast<uint8_t>(mode)).empty())
        throw std::invalid_argument("setPlaceForTest: a counter past 63, or a mode that cannot be received");
    m.place = {first_sample, offset_hz, word, counter};
    m.place_rows = symbols;
    m.place_set = true;
}

void CarrierRx::setTrackingForTest(const TrackingForTest& t) {
    impl_->tracking = t;
    impl_->buildSearch();   // for a stream with or without preambles
}
CarrierRx::SearchStatsForTest CarrierRx::searchStatsForTest() const { return impl_->as_seen; }
std::vector<CarrierRx::SearchFoundForTest> CarrierRx::searchFoundForTest(bool on) {
    impl_->as_log = on;
    return std::exchange(impl_->as_found, {});
}
CarrierRx::SlipStatsForTest CarrierRx::slipStatsForTest() const { return impl_->slip_st; }
void CarrierRx::setLookForTest(LookForTest when) { impl_->look_for_test = when; }

void CarrierRx::setPayloadConfirmForTest(bool on, uint32_t counter_off, int mode) {
    Impl& m = *impl_;
    if (mode >= 0 && (mode > 63 || !carrierModeProblem(m.cfg, static_cast<uint8_t>(mode)).empty()))
        throw std::invalid_argument("setPayloadConfirmForTest: a mode that cannot be received");
    m.trial_wanted = on;
    m.trial_counter_off = counter_off % kAirSuperframeFrames;
    m.trial_mode = mode;
}

CarrierRxState  CarrierRx::state() const { return impl_->shownState(); }
bool CarrierRx::gainShouldHold() const { return impl_->gainHeld(); }
CarrierAcquireInfo CarrierRx::acquisition() const { return impl_->shownAcquisition(); }
size_t CarrierRx::bufferCapacity() const { return impl_->buf.capacity(); }
CarrierLockLoss CarrierRx::lastLockLoss() const { return impl_->last_loss; }
CarrierRx::LastMode CarrierRx::lastMode() const { return impl_->last_mode; }
PendingChange CarrierRx::pendingChange() const { return impl_->pendingChange(); }
const ServiceDescriptorReader& CarrierRx::service() const { return impl_->service; }
size_t CarrierRx::buffered() const { return impl_->avail() + impl_->rawAvail(); }

const CarrierLinkConfig&    CarrierRx::config() const { return impl_->cfg; }
const SubcarrierAllocation& CarrierRx::allocation() const { return impl_->demod->allocation(); }
const CarrierRxStats&       CarrierRx::stats() const { return impl_->st; }
const LinkDepacketizerStats& CarrierRx::packetStats(int layer) const {
    return (layer == 1 ? impl_->dep_weak : impl_->dep).stats();
}
bool CarrierRx::stereoTooWeak() const { return impl_->stereo.tooWeak(); }
float CarrierRx::snrDb() const { return impl_->demod->snrEstimate(); }
float CarrierRx::cfoHz() const {
    const Impl& m = *impl_;
    // What the pilots read beyond the correction in force: too little to be
    // worth a retune, and still part of the offset.
    const double left = m.state == CarrierRxState::Locked && m.tracking.pilots ? m.offsetAt(static_cast<double>(m.buf_abs0 + m.rd)) : 0.0;
    return static_cast<float>(m.fe_hz + m.wide_hz + left) + m.demod->fractionalCFOHz() + m.demod->trackedFreqHz();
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
        m.holdStep(from_sample, delta_hz, early_samples);
        if (m.state != CarrierRxState::Searching) {
            m.retuneFrom(static_cast<size_t>(from_sample - m.buf_abs0), -delta_hz, early_samples);
            if (delta_hz != 0.0) m.disc_marks.push_back(from_sample);
        }
    }
    m.fe_hz += delta_hz;
    // The carrier offsets the far-end looks were told apart by have moved.
    if (delta_hz != 0.0) {
        m.far_count->reset();
        m.far_waiting = 0;
        m.st.far_long_syms = 0;
    }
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
    const float ppm = impl_->sfo_active ? static_cast<float>(impl_->sfo.rateEstimatePpm())
                                        : impl_->demod->clockRatePpm();
    return std::isfinite(ppm) ? ppm : 0.f;
}
float CarrierRx::windowDelaySamples() const { return impl_->demod->windowDelaySamples(); }
const ComplexBuf& CarrierRx::channelEstimate() const { return impl_->demod->channelEstimate(); }
const ComplexBuf& CarrierRx::lastCells() const { return impl_->last_cells; }
const OFDMDemodulator& CarrierRx::demodulator() const { return *impl_->demod; }

} // namespace gw
