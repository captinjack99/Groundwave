/**
 * @file audio_engine.cpp
 * @brief Audio engine implementation
 *
 * Processing loop runs at ~10ms intervals in a dedicated thread.
 * Each tick:
 *   1. Read the live TX state from AppState (under lock)
 *   2. If TX enabled: emit as many whole frames as the transmit path has
 *      room for (device-clocked in hardware mode, a virtual clock in
 *      loopback), each built completely before it is queued
 *   3. Receive baseband → acquire → demodulate → decode → accept by RS+CRC
 *   4. Mix decoded audio into the monitor's left/right rings
 *   5. Push measurements and engine status to AppState
 */

#include "audio_engine.hpp"
#include "../include/polyphase.hpp"
#include "../include/snr_calculator.hpp"
#include <QCoreApplication>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <limits>
#include <map>
#include <string>

namespace gw {

// The AUDIO content rate — Opus codec, test-tone synthesis, decoded-stream
// playback/recording, and mic capture. Fixed at 48 kHz (a rate Opus
// accepts) and deliberately INDEPENDENT of the RF/OFDM sample rate: audio
// rides inside frames as bytes, so the modem's sample rate (96/192 kHz on
// the wideband presets) is free to differ. Coupling the codec to
// ofdm_p_.sample_rate made OpusAudioEncoder's ctor throw for every
// non-Opus RF rate — initDSP caught it, left the DSP null, and the engine
// sat idle: the shipped Ultra HD (96 k) and Broadcast (192 k) presets
// bricked the engine on selection.
constexpr uint32_t kAudioSampleRate = 48000;
static_assert(kAudioSampleRate == STREAM_PLAYBACK_RATE,
              "the stream decoders and the monitor must run at one rate");

namespace {

/// Short training repetitions OFDMModulator::generatePreamble() sends.
constexpr size_t kShortPreambleReps = 10;

/// Acquisition evidence thresholds. Ordinary DATA symbols are not white
/// noise to the preamble detectors: their pilots are constant values on a
/// comb of every 8th carrier, which is periodic in time, so the short-block
/// delay-and-correlate reads about the pilot power fraction on continuous
/// data (measured 0.26-0.27 over a virtual cable, against the detector's own
/// 0.25 threshold) and the Zadoff-Chu cross-correlation 0.26-0.36. Real
/// preambles measured 0.93-1.00 (plateau and ZC) at high SNR and ZC >= 0.47
/// at the low-SNR limit of the robust presets. Locking on a data symbol
/// cost a full failure interval every time, so both are required clear of
/// the data level.
constexpr float kMinShortPlateau = 0.5f;
constexpr float kMinZcMetric     = 0.45f;

size_t fecIndex(FECRate r) {
    const size_t i = static_cast<size_t>(r);
    return (i < 11) ? i : static_cast<size_t>(FECRate::Rate_1_2);
}

float powerDb(float p) { return (p > 1e-20f) ? 10.f * std::log10(p) : -60.f; }

/// The square constellation carrying `bits` bits per symbol, if any.
bool modulationForBits(unsigned bits, Modulation& out) {
    for (Modulation m : {Modulation::QPSK, Modulation::QAM16, Modulation::QAM64,
                         Modulation::QAM256, Modulation::QAM1024,
                         Modulation::QAM4096}) {
        if (bitsPerSymbol(m) == bits) { out = m; return true; }
    }
    return false;
}

/// Bytes a CBR Opus packet of this configuration occupies.
size_t cbrBytes(const OpusConfig& c) {
    return opusCbrPacketBytes(c);
}

} // anonymous

// =========================================================================
// Constructor / Destructor
// =========================================================================

AudioEngine::AudioEngine(AppState& state, DataBridge& bridge, QObject* parent)
    : QObject(parent)
    , state_(state)
    , bridge_(bridge)
{
    ecfg_req_ = ecfg_;
    // Move this object to the worker thread
    this->moveToThread(&thread_);
}

AudioEngine::~AudioEngine() {
    shutdown();
}

// =========================================================================
// Thread lifecycle
// =========================================================================

void AudioEngine::startup() {
    // Also gate on thread_.isRunning(): running_ is only set true inside the
    // QThread::started lambda, so a second startup() (e.g. repeated F9) in the
    // window between thread_.start() and the lambda would otherwise pass the
    // running_ check and double-init / create a second timer.
    if (running_.load() || thread_.isRunning()) return;
    shutdown_requested_.store(false);

    // CRITICAL: move this AudioEngine onto the engine thread BEFORE starting
    // it, so the QTimer (created with `this` as parent) and processTick
    // slot fire on the engine thread — not the GUI thread. Otherwise every
    // DSP tick blocks the UI for 5–50 ms, producing the "GUI hangs, briefly
    // updates, hangs again" pattern. Cross-thread signal connections to
    // GUI widgets become QueuedConnection automatically (Qt::AutoConnection
    // detects the thread mismatch).
    if (thread() != &thread_) {
        moveToThread(&thread_);
    }

    // Disconnect any prior connection to avoid duplicate init on restart
    disconnect(&thread_, &QThread::started, this, nullptr);

    // Connect thread started → init DSP + start timer. With AudioEngine
    // now living on `thread_`, this slot runs on the engine thread.
    connect(&thread_, &QThread::started, this, [this]() {
        // A shutdown() issued during the startup window (between
        // thread_.start() and this lambda) must prevent bring-up entirely.
        // Previously init proceeded, exec() then consumed the already-
        // pending quit() and exited instantly — leaving running_ == true
        // with live devices and a DEAD event loop: startup() refused
        // forever ("already running") and shutdown()'s queued teardown
        // could never execute. F10 (or closing the window) within the
        // startup second could wedge the engine for the session.
        if (shutdown_requested_.load()) return;
        initDSP();
        timer_ = new QTimer(this);
        timer_->setTimerType(Qt::PreciseTimer);
        connect(timer_, &QTimer::timeout, this, &AudioEngine::processTick);
        // Test seam (enableSimulatedTicks): no timer, the test drives the ticks.
        sim_ticks_ = sim_requested_.load();
        if (sim_ticks_) sim_now_ = std::chrono::steady_clock::now();
        else timer_->start(static_cast<int>(ecfg_.process_interval_ms));
        running_.store(true);
        emit engineStarted();
    });

    thread_.start();
}

void AudioEngine::shutdown() {
    if (!running_.load() && !thread_.isRunning()) return;

    shutdown_requested_.store(true);

    // ALWAYS route teardown through the engine thread's event queue (the
    // old code called thread_.quit() directly when running_ was still
    // false, racing the started-lambda — see the wedge note there). The
    // queued lambda runs after the started-lambda in every interleaving:
    // either a full teardown (init completed) or a bare quit (init was
    // skipped by shutdown_requested_).
    QMetaObject::invokeMethod(this, [this]() {
        if (timer_) {
            timer_->stop();
            delete timer_;
            timer_ = nullptr;
        }
        if (running_.load()) {
            teardownDSP();
            running_.store(false);
            emit engineStopped();
        }
        // Push this object back to the GUI thread from HERE — the owner
        // thread — as the final act before quitting. A push from the
        // owner is always legal; the old pull from shutdown() (GUI side,
        // after wait()) raced the thread's finish bookkeeping: on rapid
        // start→stop, isRunning() already read false while Qt's thread
        // data wasn't fully torn down, and the pull was refused with
        // "QObject::moveToThread: Current thread is not the object's
        // thread / Cannot move to target thread" (gui_walker reproduced
        // it on every Start→Stop pair). This lambda runs in every
        // shutdown interleaving — full teardown, or bare quit when the
        // started-lambda bailed on shutdown_requested_ — so the handoff
        // is unconditional.
        moveToThread(QCoreApplication::instance()->thread());
        thread_.quit();
    }, Qt::QueuedConnection);

    // Wait for the engine thread to FULLY stop before allowing destruction.
    // Proceeding while the engine thread is still inside teardownDSP()
    // (which may block on a device close) would be a use-after-free. If the
    // first wait times out, give teardown more time rather than racing
    // destruction.
    if (!thread_.wait(5000)) {
        thread_.wait(10000);
    }

    // Belt-and-braces: if the queued handoff could not run (it always
    // should — exec() drains the queue after the started-lambda), fall
    // back to the pull, which is legal once the thread has fully stopped.
    if (!thread_.isRunning() && thread() != QThread::currentThread()) {
        moveToThread(QThread::currentThread());
    }
}

// =========================================================================
// DSP initialization / teardown
// =========================================================================

void AudioEngine::notify(const QString& msg) {
    std::fprintf(stderr, "[engine] %s\n", msg.toUtf8().constData());
    std::fflush(stderr);
    status_.last_notice = msg.toStdString();
    ++status_.notice_seq;
    emit engineError(msg);
}

void AudioEngine::initDSP() {
    {
        const uint64_t seq = status_.notice_seq;
        const std::string last = status_.last_notice;
        status_ = EngineStatus{};
        status_.notice_seq  = seq;
        status_.last_notice = last;
    }
    orbgrand_refusal_reported_ = 0;
    // Report-once flags are per configuration, not per process: after a
    // Stop/Start or a rebuild the same failure is announced again.
    tx_skip_reports_             = 0;
    tx_no_payload_reported_      = false;
    tx_encode_fail_reported_     = false;
    tx_geometry_reported_        = false;
    pls_hier_mismatch_reported_  = false;

    // Read initial config from AppState (also configures the streams, opens
    // microphone captures and loads file sources).
    syncConfig();

    try {
        // Soundcard modem — hardware or loopback
        if (ecfg_.use_hw_audio) {
            modem_p_.loopback = false;
            modem_p_.complex_loopback = false;
        } else {
            modem_p_.loopback = true;
            // Software loopback uses the complex (baseband) path: it stores
            // and returns the baseband verbatim — bit-exact and zero-delay —
            // so SW-loopback diagnostics isolate the modem from the analog
            // model. The passband real-IF round trip is what HW/vcable mode
            // and the CLI's internal mode exercise; it adds AGC settling and
            // converter-filter delay that belong in passband testing, not in
            // the GUI's reference loopback.
            modem_p_.complex_loopback = !ecfg_.loopback_real_if;
        }
        // Enable the raised-cosine TX power ramp so the carrier ramps up at
        // key-on and (via endTransmission()) down at key-off, instead of
        // hard-gating at full amplitude — eliminates on-air splatter for
        // FCC §73.319 mask compliance. ~5 ms at 48 kHz; scale with SR.
        modem_p_.enable_tx_ramp  = true;
        modem_p_.tx_ramp_samples = std::max<uint32_t>(
            64, ofdm_p_.sample_rate / 200);   // ~5 ms
        modem_ = std::make_unique<SoundcardModem>(modem_p_, ofdm_p_);
        if (modem_p_.loopback && !modem_p_.complex_loopback)
            modem_->setLoopbackChannel(ecfg_.loopback_channel);
        prev_tx_enabled_ = false;

        startHardwareAudio();

        // PAPR tone-reservation carves data-free carriers out of the
        // allocation; the modulator AND demodulator below must agree on that
        // split, so set the fraction on the OFDM params BEFORE building them.
        // Zero when PAPR-TR is off → no carve, byte-identical allocation.
        ofdm_p_.papr_reserve_fraction =
            ecfg_.papr.enabled ? ecfg_.papr.reserve_fraction : 0.f;

        // Hierarchy first: it may set the base constellation.
        setupHierarchy();

        // OFDM. The modulator and demodulator are built once per rebuild;
        // modcod changes (VCM slots, PLS, AMC-free runtime switches) only
        // switch the coding chains and the mappers, never these.
        tx_mod_ = rx_mod_ = demod_mod_ = ofdm_p_.modulation;
        ofdm_mod_   = std::make_unique<OFDMModulator>(ofdm_p_);
        ofdm_demod_ = std::make_unique<OFDMDemodulator>(ofdm_p_);
        sync_       = std::make_unique<OFDMSynchronizer>(ofdm_p_);

        // Wiener channel estimation (default on).
        if (ecfg_.use_mmse) {
            ofdm_demod_->enableMMSE();
        }

        // Sample-rate-offset measurement runs whether or not AFC is on: it
        // only measures (the window position error and the true clock rate
        // shown as clock_ppm), and the display used to read 0 ppm with AFC
        // off. AFC adds the phase-tracker PLL and closes the SFO resampler
        // loop on that measurement.
        {
            // ema_alpha 0.3: light smoothing of the position measurement; the
            // resampler's loop does the rest. (Lower alpha lags the ramping
            // position and destabilises the loop; see sfo_test.cpp.)
            SROConfig sro_cfg; sro_cfg.ema_alpha = 0.30f;
            ofdm_demod_->enableSROTracking(sro_cfg);
        }
        if (modem_p_.enable_afc) {
            ofdm_demod_->enablePhaseTracker();
            sfo_active_ = true;
        } else {
            ofdm_demod_->disablePhaseTracker();
            sfo_active_ = false;
        }
        sfo_resampler_.reset();

        // Fine timing: the pilot-phase-slope loop keeps the FFT window at the
        // middle of the cyclic prefix, which is the position with the most
        // margin against both delay spread and clock drift. The engine drains
        // its integer corrections once per codeword (applyTimingCorrection).
        // With AFC the SFO resampler's loop holds the window on the same
        // error, so the slips are only a backstop for an excursion beyond a
        // quarter of the CP: two loops acting on one error at once fight
        // (measured at ±150 ppm with both acting: 1,500-2,700 symbols for the
        // rate to settle within 10 %, and no convergence at all with
        // 44-symbol codewords; with the deadband, 240-440 symbols).
        if (timing_track_enabled_) {
            FineTimingConfig ft;
            if (sfo_active_) {
                ft.deadband = 0.25f * static_cast<float>(ofdm_p_.cpLength());
            }
            ofdm_demod_->enableFineTiming(ft);
        } else {
            ofdm_demod_->disableFineTiming();
        }

        // AGC: gain steps at OFDM symbol boundaries (0 = one symbol at the
        // capture rate), and the loop runs free until a frame is acquired.
        modem_->setAgcBlockSize(modem_p_.agc.block_size);
        agc_lock_state_ = false;
        modem_->agcLock(false);

        // Display upconverter for the transmit spectrum trace and TX meter,
        // at the OFDM rate the analyzer runs at, with the TX converter filter
        // the real-IF modem uses (in complex loopback the modem has no
        // mixers, so ask for the real-IF plan explicitly).
        spectrum_upconv_.reset();
        {
            const uint32_t fs = modem_->ofdmRate();
            const float fc = modem_p_.center_freq;
            const float half = 0.5f * std::max(
                modem_p_.signal_bw,
                static_cast<float>(ofdm_p_.occupiedBandwidthHz()));
            if (fs > 0 && fc - half > 0.f &&
                fc + half < 0.5f * static_cast<float>(fs)) {
                spectrum_upconv_ = std::make_unique<IQUpconverter>(fs, fc);
                ModemConfig real_if = modem_p_;
                real_if.complex_loopback = false;
                const ConverterFilterPlan plan = planConverterFilters(real_if, ofdm_p_);
                if (!plan.tx.taps.empty() &&
                    std::fabs(plan.tx.sample_rate - static_cast<double>(fs)) < 0.5) {
                    spectrum_upconv_->setLPF(plan.tx);
                }
            } else {
                std::fprintf(stderr,
                    "[engine] transmit spectrum trace disabled: the band does "
                    "not fit around %.0f Hz at %u Hz\n",
                    static_cast<double>(fc), static_cast<unsigned>(fs));
            }
            const ConverterFilterPlan& fp = modem_->filterPlan();
            status_.tx_lpf_taps     = fp.active ? fp.txTaps() : 0;
            status_.rx_lpf_taps     = fp.active ? fp.rxTaps() : 0;
            status_.lpf_over_budget = fp.active && fp.over_budget;
        }

        rx_sym_len_ = ofdm_p_.symbolLength();

        // Coding chains. The per-rate code objects persist across rebuilds
        // (they depend on the rate only); everything that points into them
        // is re-established here.
        ldpc_enc_ = nullptr;  interleaver_ = nullptr;
        ldpc_dec_bp_ = nullptr; ldpc_dec_orb_ = nullptr;
        side_ldpc_dec_ = nullptr; rx_interleaver_ = nullptr;
        tx_mapper_.reset(); rx_mapper_.reset(); bicm_decoder_.reset();
        opus_enc_.reset(); opus_dec_.reset();
        alloc_modcods_.clear();
        rebuildTxFEC(frame_p_.fec_rate, tx_mod_);
        rebuildRxFEC(frame_p_.fec_rate, rx_mod_);

        // PAPR reducer (tone reservation)
        papr_.reset();
        if (ecfg_.papr.enabled) {
            const auto& alloc = ofdm_mod_->allocation();
            papr_ = std::make_unique<PAPRReducer>(
                ofdm_p_.fft_size,
                ofdm_p_.guardLeft(),
                ofdm_p_.fft_size - ofdm_p_.guardRight(),
                alloc.data_indices,
                alloc.pilot_indices,
                ecfg_.papr);
            // Operate on the allocation's carved reserved tones (data-free)
            // instead of letting the reducer steal live data carriers.
            papr_->useReservedTones(alloc.reserved_indices);
            ofdm_mod_->setPAPRReducer(papr_.get());
        }

        // Per-stream Side reconstructors: one each so every stereo stream
        // keeps its own all-pass-cascade IIR state. Reallocated here so the
        // cascade centre frequencies retune with the sample rate.
        for (auto& sr : side_recons_) {
            sr = ms_mode_active_
                     ? std::make_unique<SideReconstructor>(kAudioSampleRate)
                     : nullptr;
        }

        // ModCod detector (slow RX state from PLS), the per-frame modcod
        // tracker and the signal-level reference: all start over from the
        // receive chain just built.
        resetRxModcodState();

        // Playback rings: ring 0 = left output channel, ring 1 = right. The
        // engine mixes every enabled stream into them (drainPlayback).
        for (auto& r : playback_rings_) {
            r = std::make_unique<RingBuffer>(PLAYBACK_RING_SIZE);
        }
        // mic_captures_ was populated by syncConfig() above: one capture
        // device per distinct input_device among enabled Microphone streams.
        // (It used to be cleared right here, AFTER syncConfig had opened the
        // devices, which closed every microphone on every rebuild.)

        // Always-on audio monitor: plays decoded RX audio out the system
        // default speakers regardless of whether the modem is in loopback or
        // HW-radio mode. Opened as a STEREO device fed by the two mix rings:
        // asking for one channel per stream only routes correctly on a
        // device that really has that many channels; on an ordinary stereo
        // output the surplus channels are assigned non-spatial positions and
        // everything above channel 1 is dropped by the downmix — which is how
        // the whole M/S right channel used to disappear.
        monitor_channels_ = 0;
        audio_monitor_.reset();
        if (audio_monitor_ = std::make_unique<HWAudioDevice>(); audio_monitor_->init()) {
            HWAudioConfig pc;
            pc.sample_rate     = kAudioSampleRate;  // decoded-audio rate, not RF
            pc.buffer_frames   = 1024;
            pc.playback_device = -1;  // system default
            std::vector<RingBuffer*> rings;
            rings.reserve(PLAYBACK_RING_COUNT);
            for (auto& r : playback_rings_) rings.push_back(r.get());
            if (audio_monitor_->startMultiChannelPlayback(rings, pc)) {
                monitor_channels_ = audio_monitor_->actualPlaybackChannels();
                status_.monitor_state = 1;
            } else {
                status_.monitor_state = 2;
                notify("The default playback device could not be opened — "
                       "decoded audio is being decoded but will not be heard.");
                audio_monitor_.reset();
            }
        } else {
            std::fprintf(stderr,
                "[engine] audio_monitor init() failed — no playback device "
                "available (decoded audio will not be heard).\n");
            std::fflush(stderr);
            audio_monitor_.reset();
            status_.monitor_state = 2;
        }

        // Reset state
        frame_number_      = 0;
        preamble_sent_     = false;
        tx_frames_since_preamble_ = 0;
        preamble_received_ = false;
        // Frame numbers restart at 0: a timestamp stored under the old
        // numbering would be paired with a new frame, and the AGC history
        // belongs to the modem that was just destroyed.
        pending_tx_times_.fill(std::chrono::steady_clock::time_point{});
        agc_history_.fill(0.f);
        agc_history_pos_    = 0;
        agc_history_filled_ = 0;
        rx_idle_started_    = false;
        {
            std::lock_guard<std::mutex> lk(tx_log_mtx_);
            tx_log_.clear();
        }
        had_sync_          = false;
        consec_bad_ticks_  = 0;
        preamble_interval_ = frame_p_.preamble_interval;
        tone_phase_        = 0.f;
        rx_accum_.clear();
        rx_hist_.clear();
        rx_pending_advance_ = 0;
        acq_scan_from_ = 0;
        rx_frame_had_preamble_ = false;

        // Size the Opus encoders to the transport (needs the geometry above).
        allocateAudio();

        // Transmit pacing: start from an empty queue with no accumulated
        // credit.
        pace_started_       = false;
        tx_credit_samples_  = 0.0;
        tx_short_writes_    = 0;
        tx_lead_samples_    = static_cast<size_t>(
            TX_LEAD_SECONDS * static_cast<double>(modem_->txRate()));
        pump_frac_.fill(0.0);
        for (auto& kv : mic_captures_) kv.second.pump_frac = 0.0;
        legacy_pcm_.clear();
        legacy_pump_frac_ = 0.0;
        legacy_lost_frac_ = 0.0;
        legacy_dropped_packets_ = 0;

        // Windowed frame-error rates
        fer_display_.reset();
        fer_sync_.reset();

        // RX PLS tracking. The PLS codeword is PLS_CODED_BITS BPSK symbols;
        // when the allocation has fewer data subcarriers than that (FFT
        // 64/128, or a narrow target_bw), TX's modulateSymbols emits
        // ceil(PLS_CODED_BITS / dataCount) OFDM symbols — RX must consume
        // the SAME count. Consuming a fixed single symbol slipped the
        // stream by the surplus every frame and nothing ever decoded at
        // those FFT sizes (the shipped "Emergency" preset among them).
        pls_received_ = false;
        rx_frame_count_ = 0;
        rx_pls_pending_ = false;
        pls_samples_needed_ = plsOfdmSymbols() * ofdm_p_.symbolLength();

        live_stats_ = ModemStats{};
        sync_fsm_.reset();
        live_stats_.sync_state = sync_fsm_.state();

        status_.rs_requested = modem_p_.enable_rs_outer;
    } catch (const std::exception& e) {
        notify(QString("DSP init failed: %1").arg(e.what()));
    }
}

void AudioEngine::startHardwareAudio() {
    hw_audio_.reset();
    last_capture_overruns_       = 0;
    last_capture_overrun_events_ = 0;
    last_playback_underruns_     = 0;
    overrun_unreported_samples_ = 0;
    overrun_unreported_events_  = 0;
    overrun_unreported_resyncs_ = 0;
    overrun_noticed_ = false;
    radio_lost_reported_ = false;
    tx_stall_reported_   = false;
    tx_drain_seen_       = false;
    rate_refusal_reported_ = false;
    tx_streaming_        = false;
    tx_seen_underruns_   = 0;
    status_.radio_audio_state = 0;
    if (!ecfg_.use_hw_audio) return;

    hw_audio_ = std::make_unique<HWAudioDevice>();
    bool hw_ok = false;
    if (hw_audio_->init()) {
        HWAudioConfig hacfg;
        hacfg.sample_rate     = modem_->txRate();
        hacfg.buffer_frames   = 512;
        hacfg.playback_device = ecfg_.playback_device;
        hacfg.capture_device  = ecfg_.capture_device;
        // The devices are looked up by the identity they were chosen by:
        // this HWAudioDevice has just enumerated afresh, and the index the
        // user picked in another enumeration may belong to another card now.
        hacfg.playback_raw_id = ecfg_.playback_device_id;
        hacfg.playback_name   = ecfg_.playback_device_name;
        hacfg.capture_raw_id  = ecfg_.capture_device_id;
        hacfg.capture_name    = ecfg_.capture_device_name;
        hw_cfg_ = hacfg;
        if (hw_audio_->start(modem_->txRing(), modem_->rxRing(), hacfg)) {
            // A device that opened but runs at another rate, or cannot carry
            // the band at the rate it runs at, is refused here and falls into
            // the same fallback as a device that would not open (the refusal
            // has already been reported).
            hw_ok = verifyDeviceRates();
        } else if (ecfg_.playback_device >= 0 || ecfg_.capture_device >= 0 ||
                   !ecfg_.playback_device_name.empty() ||
                   !ecfg_.capture_device_name.empty()) {
            // The selected device is gone (unplugged since it was chosen),
            // cannot be told from another of the same name, or refuses this
            // rate. start() does not open whichever card now holds the
            // index, and the engine does not substitute the system default
            // either: this is the TRANSMIT path, and the default output is
            // usually the speakers, not the radio. Say which selection failed
            // and stay in loopback until the user reconnects the device or
            // picks another one.
            auto label = [](int idx, const std::string& name) {
                if (!name.empty()) return QString("'%1'").arg(QString::fromStdString(name));
                return (idx < 0) ? QString("system default") : QString("#%1").arg(idx);
            };
            notify(QString("The selected audio device (playback %1, capture %2) "
                           "could not be opened at %3 Hz — running in loopback. "
                           "Reconnect it or choose another device.")
                       .arg(label(ecfg_.playback_device, ecfg_.playback_device_name),
                            label(ecfg_.capture_device, ecfg_.capture_device_name),
                            QString::number(hacfg.sample_rate)));
        } else {
            notify("The system default audio devices could not be opened — "
                   "running in loopback.");
        }
    } else {
        notify("Hardware audio could not be initialised — running in loopback.");
    }
    if (!hw_ok) {
        // Rebuild the modem in loopback mode. Without this the modem is in
        // HW-audio mode (loopback=false) but no HW reader/writer exists — TX
        // writes vanish into a ring nobody reads and RX gets nothing.
        hw_audio_.reset();
        modem_p_.loopback = true;
        modem_ = std::make_unique<SoundcardModem>(modem_p_, ofdm_p_);
    } else {
        // start() zeroed the device's I/O counters before it ran.
        status_.radio_audio_state = 1;
    }
}

// Read the rates the open radio device really runs at and decide whether the
// configured band fits. Refuse stops the device (the caller falls back to
// loopback, as for a device that would not open); Resampled is reported and
// the engine keeps running.
bool AudioEngine::verifyDeviceRates() {
    if (!hw_audio_) return false;
    const HWAudioRates r = hw_audio_->actualRates();
    const double bw = std::max(static_cast<double>(modem_p_.signal_bw),
                               static_cast<double>(ofdm_p_.occupiedBandwidthHz()));
    const RateCheck chk = checkDeviceRates(
        r, static_cast<double>(modem_p_.center_freq), bw);
    if (chk.verdict == RateVerdict::Ok) return true;
    if (!rate_refusal_reported_) {
        rate_refusal_reported_ = true;
        notify(QString::fromStdString(chk.message));
    }
    if (chk.verdict == RateVerdict::Refuse) {
        hw_audio_->stop();
        return false;
    }
    return true;
}

void AudioEngine::setupHierarchy() {
    hier_mapper_.reset();
    ms_mode_active_ = false;
    status_.hier_active = false;
    status_.hier_ms     = false;
    status_.hier_note.clear();
    if (!ecfg_.hier.enabled) return;

    const HierarchicalConfig requested = ecfg_.hier;
    QString note;
    bool refused = false;
    // The hierarchical split and the configured constellation are two
    // descriptions of the same symbol, and nothing used to reconcile them:
    // the dialog never writes a base modulation, the TX panel disables its
    // modulation combo while hierarchy is on ("the hierarchical
    // configuration owns the constellation"), and a preset carries
    // ofdm.modulation with no hier block. A mismatch made the TX emit hp+lp
    // bits per symbol while the PLS advertised the configured constellation
    // and the RX sliced codewords with the wrong geometry. The hierarchical
    // split is what the user chose last, so it decides: the base modulation
    // follows it, visibly.
    if (const char* why = hierConfigError(ecfg_.hier)) {
        note = QString("Hierarchical modulation refused: %1. Using uniform "
                       "modulation.").arg(QString::fromLatin1(why));
        refused = true;
    } else {
        const unsigned total = ecfg_.hier.effectiveTotal();
        Modulation base{};
        if (!modulationForBits(total, base)) {
            note = QString("Hierarchical HP=%1 + LP=%2 = %3 bits/symbol has no "
                           "matching square constellation. Using uniform "
                           "modulation.")
                       .arg(ecfg_.hier.effectiveHP())
                       .arg(ecfg_.hier.effectiveLP())
                       .arg(total);
            refused = true;
        } else if (base != ofdm_p_.modulation) {
            note = QString("Base modulation set to %1 to match the hierarchical "
                           "split HP=%2 + LP=%3 (was %4).")
                       .arg(QString::fromUtf8(modulationName(base)))
                       .arg(ecfg_.hier.effectiveHP())
                       .arg(ecfg_.hier.effectiveLP())
                       .arg(QString::fromUtf8(modulationName(ofdm_p_.modulation)));
            ofdm_p_.modulation = base;
            std::lock_guard<std::mutex> lock(state_.mtx);
            state_.ofdm.modulation = base;
        }
    }
    if (!refused) {
        hier_mapper_ = std::make_unique<HierarchicalMapper>(ecfg_.hier);
        if (!hier_mapper_->isEnabled()) {
            note = "Hierarchical modulation could not build its constellation "
                   "— using uniform modulation.";
            hier_mapper_.reset();
            refused = true;
        }
    }
    if (refused) {
        // Make the refusal stick where the panels read it, or the next
        // rebuild re-reads the same config from AppState and refuses again.
        sanitizeHierConfig(ecfg_.hier);
        ecfg_.hier.enabled = false;
        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            state_.hier = ecfg_.hier;
        }
        std::lock_guard<std::mutex> lk(ecfg_mtx_);
        if (ecfg_req_.hier.enabled == requested.enabled &&
            ecfg_req_.hier.mode == requested.mode &&
            ecfg_req_.hier.hp_bits == requested.hp_bits &&
            ecfg_req_.hier.lp_bits == requested.lp_bits) {
            ecfg_req_.hier = ecfg_.hier;
        }
    }
    // M/S (two parallel codewords, Mid on HP and Side on LP) needs a
    // symmetric split so both codewords are the same length.
    ms_mode_active_ = (hier_mapper_ && hier_mapper_->isEnabled() &&
                       hier_mapper_->hpBPS() == hier_mapper_->lpBPS() &&
                       hier_mapper_->hpBPS() > 0);
    status_.hier_active = (hier_mapper_ != nullptr);
    status_.hier_ms     = ms_mode_active_;
    status_.hier_note   = note.toStdString();
    if (!note.isEmpty()) notify(note);
}

void AudioEngine::allocateAudio() {
    alloc_modcods_.clear();
    if (!ofdm_mod_ || !modem_) return;

    // Every modcod the transmitter will use.
    if (ecfg_.vcm.enabled && ecfg_.vcm.num_slots > 1) {
        const size_t n_slots = std::min<size_t>(ecfg_.vcm.num_slots, VCM_MAX_SLOTS);
        for (size_t i = 0; i < n_slots; ++i) {
            const auto& s = ecfg_.vcm.entries[i];
            const std::pair<FECRate, Modulation> mc{
                s.fec_rate, hier_mapper_ ? ofdm_p_.modulation : s.modulation};
            if (std::find(alloc_modcods_.begin(), alloc_modcods_.end(), mc) ==
                alloc_modcods_.end()) {
                alloc_modcods_.push_back(mc);
            }
        }
    }
    if (alloc_modcods_.empty()) {
        alloc_modcods_.push_back({frame_p_.fec_rate, ofdm_p_.modulation});
    }

    // The most constraining modcod: fewest frame payload bytes per second
    // of air time. Frame durations are averaged over the preamble cadence
    // (a preamble frame is longer and carries more audio; the muxer defers
    // what does not fit into the frames that follow).
    const double fs = static_cast<double>(modem_->ofdmRate());
    const double sym = static_cast<double>(ofdm_p_.symbolLength());
    const double pre_avg = (preamble_interval_ > 0)
        ? static_cast<double>(preambleSamples()) / preamble_interval_ : 0.0;
    size_t best_cap = 0;
    double best_T = 0.0;
    double best_rate = std::numeric_limits<double>::infinity();
    for (const auto& mc : alloc_modcods_) {
        TxCode& tc = ensureTxCode(mc.first);
        const RSOuterPlan plan = planRSOuter(tc.enc->payloadBytes(),
                                             modem_p_.enable_rs_outer);
        const size_t cap = (plan.data_bytes > constants::FRAME_OVERHEAD)
                         ? plan.data_bytes - constants::FRAME_OVERHEAD : 0;
        const size_t n = tc.enc->codewordBits();
        const double T = (static_cast<double>(plsOfdmSymbols() +
                          codewordOfdmSymbols(n, n, mc.second)) * sym + pre_avg) / fs;
        if (!(T > 0.0)) continue;
        const double rate = static_cast<double>(cap) / T;
        if (rate < best_rate) { best_rate = rate; best_cap = cap; best_T = T; }
    }
    if (!(best_T > 0.0) || best_cap == 0) return;
    // 1 % over the average frame duration so ceil(T/F) packets per frame
    // always exceeds the average need, including when T/F is an integer.
    const double T_alloc = best_T * 1.01;

    FrameAllocation fa;
    if (streams_.activeCount() > 0 &&
        !streams_.allocateForFrame(best_cap, T_alloc, &fa)) {
        QString msg;
        if (fa.packet_limit) {
            // The header counts packets in 4 bits. Beyond that the surplus
            // is deferred frame after frame until it ages out, whatever the
            // bitrates, so this is said separately from a byte shortfall.
            msg = QString("The enabled streams need up to %1 Opus packets per "
                          "%2 ms frame, but a frame carries at most %3 — about "
                          "%4 % of their audio will be dropped. Use longer Opus "
                          "frames (20 ms or more), fewer streams, or a stronger "
                          "modulation / FEC rate.")
                      .arg(fa.packets_per_frame)
                      .arg(best_T * 1000.0, 0, 'f', 1)
                      .arg(MAX_PACKETS_PER_FRAME)
                      .arg(100.0 * (1.0 - static_cast<double>(MAX_PACKETS_PER_FRAME) /
                                          static_cast<double>(fa.packets_per_frame)),
                           0, 'f', 0);
        }
        if (fa.bitrate_floor) {
            if (!msg.isEmpty()) msg += " ";
            msg += QString("The enabled streams do not fit a %1-byte frame every "
                           "%2 ms even at Opus's 6 kb/s minimum — they run at "
                           "that minimum and audio will be dropped. Disable a "
                           "stream, use longer Opus frames, or choose a stronger "
                           "modulation / FEC rate or a wider bandwidth.")
                       .arg(best_cap).arg(best_T * 1000.0, 0, 'f', 1);
        }
        notify(msg);
    }

    // The engine's own codec (no stream enabled): the Opus frame duration
    // and CBR bitrate that carry the most audio. Packets are whole per frame,
    // so a frame of duration T needs ceil(T / F) packets of duration F, and
    // a frame carries at most MAX_PACKETS_PER_FRAME of them.
    OpusConfig ocfg;
    ocfg.sample_rate = kAudioSampleRate;
    ocfg.channels    = 1;
    ocfg.content     = ecfg_.opus_content;
    ocfg.vbr         = false;
    double best_bps = 0.0;
    float  best_fms = 20.f;
    for (float fms : {20.f, 40.f, 60.f}) {
        const double f_s = static_cast<double>(fms) / 1000.0;
        const double ppf = std::max(1.0, std::ceil(T_alloc / f_s - 1e-9));
        if (ppf > static_cast<double>(MAX_PACKETS_PER_FRAME)) continue;
        // Whole bytes per packet, and the largest CBR bitrate whose packet
        // libopus makes no longer than that (opusCbrBitrateForBytes).
        const double per_pkt = std::floor(static_cast<double>(best_cap) / ppf) -
                               static_cast<double>(PACKET_HEADER_BYTES);
        if (per_pkt < 1.0) continue;
        // opusCbrBitrateForBytes caps at the mono encoder's limit, so a
        // longer frame never wins on a rate libopus would clamp to the same
        // value (ties keep the shorter, lower-latency frame).
        const double bps = static_cast<double>(opusCbrBitrateForBytes(
            static_cast<size_t>(per_pkt), kAudioSampleRate, fms, 1));
        if (bps > best_bps) { best_bps = bps; best_fms = fms; }
    }
    const bool engine_codec_used = (streams_.activeCount() == 0);
    if (best_bps >= 6000.0) {
        ocfg.frame_ms = best_fms;
        ocfg.bitrate  = static_cast<uint32_t>(best_bps);
    } else {
        // Not even Opus's floor fits in real time, in bytes or in packets
        // (a frame longer than MAX_PACKETS_PER_FRAME x 60 ms). Send the floor
        // with the frame duration that packs best (the most audio per
        // frame), and say how much audio is lost.
        double best_carried = -1.0;
        for (float fms : {20.f, 40.f, 60.f}) {
            const double pkt = 6000.0 * static_cast<double>(fms) / 8000.0;
            const double k = std::min(
                std::floor(static_cast<double>(best_cap) / (pkt + PACKET_HEADER_BYTES)),
                static_cast<double>(MAX_PACKETS_PER_FRAME));
            const double carried = k * static_cast<double>(fms) / 1000.0;
            if (carried > best_carried) { best_carried = carried; best_fms = fms; }
        }
        ocfg.frame_ms = best_fms;
        ocfg.bitrate  = 6000;
        const double lost_pct = std::max(0.0, 100.0 * (1.0 - best_carried / best_T));
        if (engine_codec_used) notify(QString("A %1-byte frame every %2 ms cannot carry a 6 kb/s Opus "
                       "stream in real time — about %3 % of the audio will be "
                       "dropped. Choose a stronger modulation / FEC rate, a wider "
                       "bandwidth, or disable the outer code.")
                   .arg(best_cap).arg(best_T * 1000.0, 0, 'f', 1)
                   .arg(lost_pct, 0, 'f', 0));
    }
    opus_enc_ = std::make_unique<OpusAudioEncoder>(ocfg);
    opus_dec_ = std::make_unique<OpusAudioDecoder>(ocfg);

    // What loss protection each stream is really embedding, for the UI.
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        status_.stream_protection[i] = streams_.protectionName(i);
    }
}

void AudioEngine::teardownDSP() {
    if (hw_audio_) {
        hw_audio_->stop();
        hw_audio_.reset();
    }
    if (audio_monitor_) {
        audio_monitor_->stop();
        audio_monitor_.reset();
    }
    monitor_channels_ = 0;
    status_.monitor_state = 0;
    {
        // Published here as well as on the next tick: after a Stop there is
        // no next tick, and the status bar would keep showing a monitor that
        // no longer exists.
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.engine_status.monitor_state = 0;
    }
    // Tear down all per-device mic captures.
    for (auto& kv : mic_captures_) {
        if (kv.second.dev) kv.second.dev->stop();
    }
    mic_captures_.clear();
    modem_.reset();
    ofdm_mod_.reset();
    ofdm_demod_.reset();
    sync_.reset();
    // bicm_decoder_ borrows the mapper / interleaver / inner-decoder pointers,
    // so it goes first.
    bicm_decoder_.reset();
    tx_mapper_.reset();
    rx_mapper_.reset();
    ldpc_enc_ = nullptr;
    interleaver_ = nullptr;
    ldpc_dec_bp_ = nullptr;
    ldpc_dec_orb_ = nullptr;
    side_ldpc_dec_ = nullptr;
    rx_interleaver_ = nullptr;
    opus_enc_.reset();
    opus_dec_.reset();
    papr_.reset();
    spectrum_upconv_.reset();
    hier_mapper_.reset();
    for (auto& sr : side_recons_) sr.reset();
    ms_mode_active_ = false;
    for (auto& r : playback_rings_) r.reset();
}

// =========================================================================
// Configuration sync (read AppState under lock)
// =========================================================================

void AudioEngine::syncConfig() {
    std::array<StreamConfig, MAX_STREAMS> snapshot_streams;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        ofdm_p_     = state_.ofdm;
        frame_p_    = state_.frame;
        modem_p_    = state_.modem;
        tx_enabled_ = state_.tx_enabled;
        tx_gain_db_ = state_.tx_gain_db;
        snapshot_streams = state_.stream_configs;
        // Propagate the configured signal bandwidth into OFDMParams so the
        // guard calculation keeps the active subcarriers inside it.
        ofdm_p_.target_bw_hz = state_.modem.signal_bw;
        // Sync hierarchical mod config from AppState. The engine's
        // ecfg_.hier is the authoritative working copy used by initDSP;
        // AppState's `hier` is the user-facing edit point exposed to
        // panels (TX, LinkBudget, dialogs).
        if (ecfg_.hier.mode      != state_.hier.mode      ||
            ecfg_.hier.alpha     != state_.hier.alpha     ||
            ecfg_.hier.enabled   != state_.hier.enabled   ||
            ecfg_.hier.hp_bits   != state_.hier.hp_bits   ||
            ecfg_.hier.lp_bits   != state_.hier.lp_bits)
        {
            ecfg_.hier = state_.hier;
        }
    }
    // Microphone capture runs at the audio rate and the engine reads it by
    // that clock; an encoder at any other rate would be fed audio at the
    // wrong speed. Run microphone streams at the capture rate.
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        auto& sc = snapshot_streams[i];
        if (sc.enabled && sc.source == StreamAudioSource::Microphone &&
            sc.sample_rate != kAudioSampleRate) {
            notify(QString("Stream %1: microphone input is captured at %2 Hz; "
                           "the stream is coded at %2 Hz instead of %3 Hz.")
                       .arg(i).arg(kAudioSampleRate).arg(sc.sample_rate));
            sc.sample_rate = kAudioSampleRate;
        }
    }
    // Push stream configs into the coordinator (creates / tears down codecs).
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        streams_.configureStream(i, snapshot_streams[i]);
    }
    tx_streams_ = snapshot_streams;

    // Open / close per-device mic captures based on enabled streams.
    // Group enabled mic streams by device (micKey). For each distinct
    // device, ensure a capture device + ring exists. Close any devices no
    // longer referenced by an enabled mic stream.
    std::map<std::string, const StreamConfig*> needed_devices;
    for (const auto& sc : snapshot_streams) {
        if (sc.enabled && sc.source == StreamAudioSource::Microphone) {
            needed_devices.emplace(micKey(sc), &sc);
        }
    }
    // Open newly-needed devices. Each HWAudioDevice enumerates afresh, so
    // the stream's device is looked up by its name there, not by the index
    // it had in the stream panel's list.
    for (const auto& need : needed_devices) {
        if (mic_captures_.count(need.first)) continue;
        const StreamConfig& sc = *need.second;
        MicCapture mc;
        mc.ring = std::make_unique<RingBuffer>(PLAYBACK_RING_SIZE);
        mc.dev  = std::make_unique<HWAudioDevice>();
        mc.cfg.sample_rate    = kAudioSampleRate;  // audio rate, not RF
        mc.cfg.capture_device = sc.input_device;
        mc.cfg.capture_name   = sc.input_device_name;
        bool ok = false;
        if (mc.dev->init()) {
            ok = mc.dev->startCaptureOnly(*mc.ring, mc.cfg);
        }
        if (ok) {
            mic_captures_.emplace(need.first, std::move(mc));
        } else {
            notify(QString("Microphone input %1 could not be opened (not "
                           "present, or not told apart from another of the "
                           "same name) — streams using it will transmit "
                           "silence.").arg(micLabel(sc)));
        }
    }
    // Close devices that nothing references anymore.
    for (auto it = mic_captures_.begin(); it != mic_captures_.end(); ) {
        if (needed_devices.count(it->first) == 0) {
            if (it->second.dev) it->second.dev->stop();
            it = mic_captures_.erase(it);
        } else {
            ++it;
        }
    }

    // Load / unload file-source WAVs per stream. Lazy: only re-read when the
    // stream's path changes or transitions in/out of File source mode.
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        const auto& sc = snapshot_streams[i];
        bool want_file = sc.enabled && sc.source == StreamAudioSource::File &&
                         sc.file_path[0] != '\0';
        if (!want_file) {
            file_sources_[i].reset();
            continue;
        }
        std::string p(sc.file_path);
        if (file_sources_[i] && file_sources_[i]->path == p &&
            file_sources_[i]->sample_rate == sc.sample_rate) continue;

        auto src = std::make_unique<FileSource>();
        src->path = p;
        src->sample_rate = sc.sample_rate;
        auto refuse = [&](const QString& why) {
            notify(QString("Stream %1: '%2' %3 — the stream transmits silence.")
                       .arg(i).arg(QString::fromStdString(p)).arg(why));
            file_sources_[i].reset();
        };

        // Tiny inline WAV reader (PCM 8/16/24/32-bit or float32, any channel
        // count — collapsed to mono by averaging).
        std::FILE* f = std::fopen(p.c_str(), "rb");
        if (!f) { refuse("could not be opened"); continue; }
        std::fseek(f, 0, SEEK_END);
        long fsize = std::ftell(f);
        std::fseek(f, 0, SEEK_SET);
        if (fsize < 44) { std::fclose(f); refuse("is too short to be a WAV file"); continue; }
        std::vector<uint8_t> buf;
        try {
            buf.resize(static_cast<size_t>(fsize));
        } catch (const std::bad_alloc&) {
            std::fclose(f);
            refuse("is too large to load");
            continue;
        }
        const size_t got = std::fread(buf.data(), 1, buf.size(), f);
        std::fclose(f);
        // A short read (truncated or racing file) means the buffer tail is
        // garbage — treat it as an unreadable source rather than parsing it.
        if (got != buf.size() ||
            std::memcmp(buf.data(), "RIFF", 4) != 0 ||
            std::memcmp(buf.data() + 8, "WAVE", 4) != 0) {
            refuse("is not a RIFF/WAVE file");
            continue;
        }
        // Walk the RIFF chunk list. Every field below is attacker- or
        // accident-controlled (the user picks the file from a dialog, and a
        // config can name any path), so nothing is trusted:
        //   - a chunk header is only read when its 8 bytes are present, and a
        //     chunk BODY only when the declared length is present too;
        //   - the fmt body must be at least the 16 bytes actually read;
        //   - the chunk walk advances in size_t, so a length near 2^32 cannot
        //     wrap the cursor back to zero and spin the engine thread forever;
        //   - the data chunk is clamped to the bytes the file really holds, so
        //     a truncated recording claiming 40 MB in a 2 MB file cannot read
        //     38 MB of adjacent heap into the transmitted audio;
        //   - wBitsPerSample is checked against the formats handled below
        //     BEFORE it is used as a divisor (MP3-in-WAV, GSM and ADPCM
        //     containers all write 0 there, which used to be a divide by zero
        //     on the engine thread).
        size_t pos = 12;
        uint16_t fmt_code = 0, channels = 0, bits = 0;
        uint32_t sr_in = 0;
        size_t data_off = 0, data_len = 0;
        bool have_fmt = false;
        while (pos + 8 <= buf.size()) {
            const size_t cklen = static_cast<size_t>(
                static_cast<uint32_t>(buf[pos+4]) |
                (static_cast<uint32_t>(buf[pos+5]) << 8) |
                (static_cast<uint32_t>(buf[pos+6]) << 16) |
                (static_cast<uint32_t>(buf[pos+7]) << 24));
            const size_t body = pos + 8;
            const size_t avail = buf.size() - body;      // body <= size here
            if (std::memcmp(&buf[pos], "fmt ", 4) == 0) {
                if (cklen < 16 || avail < 16) break;     // truncated fmt
                fmt_code = static_cast<uint16_t>(buf[body+0] | (buf[body+1] << 8));
                channels = static_cast<uint16_t>(buf[body+2] | (buf[body+3] << 8));
                sr_in    = static_cast<uint32_t>(buf[body+4]) |
                           (static_cast<uint32_t>(buf[body+5]) << 8) |
                           (static_cast<uint32_t>(buf[body+6]) << 16) |
                           (static_cast<uint32_t>(buf[body+7]) << 24);
                bits     = static_cast<uint16_t>(buf[body+14] | (buf[body+15] << 8));
                // WAVE_FORMAT_EXTENSIBLE: the real format is the first two
                // bytes of the SubFormat GUID at body offset 24.
                if (fmt_code == 0xFFFE && cklen >= 40 && avail >= 40) {
                    fmt_code = static_cast<uint16_t>(buf[body+24] | (buf[body+25] << 8));
                }
                have_fmt = true;
            } else if (std::memcmp(&buf[pos], "data", 4) == 0) {
                data_off = body;
                data_len = std::min(cklen, avail);       // clamp to the file
                break;
            }
            // RIFF chunks are word-aligned: an odd length carries a pad byte.
            // The cursor is size_t, so it advances by at least 8 every pass
            // and cannot wrap the way the old 32-bit `pos += 8 + cklen` could.
            pos = body + cklen + (cklen & 1u);
        }
        const bool fmt_supported =
            (fmt_code == 1 && (bits == 8 || bits == 16 || bits == 24 || bits == 32)) ||
            (fmt_code == 3 && bits == 32);
        if (!have_fmt || data_off == 0 || channels == 0 || data_len == 0 ||
            sr_in == 0 || !fmt_supported) {
            refuse(QString("is not a WAV this build can read (format %1, %2 bit, "
                           "%3 channels, %4 Hz)")
                       .arg(fmt_code).arg(bits).arg(channels).arg(sr_in));
            continue;
        }
        const size_t bytes_per = bits / 8u;              // 1, 2, 3 or 4
        const size_t frames = data_len / (bytes_per * channels);
        if (frames == 0) { refuse("holds no complete sample frame"); continue; }
        src->samples.assign(frames, 0.f);
        // Samples are read with memcpy from the byte buffer rather than
        // through a reinterpret_cast: `data` bodies are only word-aligned, so
        // a 24- or 32-bit cast can be misaligned, and the strict-aliasing
        // violation is real even when the hardware tolerates it.
        for (size_t fi = 0; fi < frames; ++fi) {
            double mix = 0.0;
            for (size_t c = 0; c < channels; ++c) {
                const uint8_t* q = buf.data() + data_off +
                                   (fi * channels + c) * bytes_per;
                if (fmt_code == 3) {                     // IEEE float32
                    float v;
                    std::memcpy(&v, q, sizeof(float));
                    // A NaN or inf in a file would poison the Opus encoder.
                    if (std::isfinite(v)) mix += static_cast<double>(v);
                } else if (bits == 8) {                  // unsigned PCM
                    mix += (static_cast<double>(q[0]) - 128.0) / 128.0;
                } else if (bits == 16) {
                    int16_t v;
                    std::memcpy(&v, q, sizeof(int16_t));
                    mix += static_cast<double>(v) / 32768.0;
                } else if (bits == 24) {
                    const int32_t v = static_cast<int32_t>(
                        (static_cast<uint32_t>(q[0]))       |
                        (static_cast<uint32_t>(q[1]) << 8)  |
                        (static_cast<uint32_t>(q[2]) << 16) |
                        ((q[2] & 0x80u) ? 0xFF000000u : 0u));
                    mix += static_cast<double>(v) / 8388608.0;
                } else {                                 // 32-bit PCM
                    int32_t v;
                    std::memcpy(&v, q, sizeof(int32_t));
                    mix += static_cast<double>(v) / 2147483648.0;
                }
            }
            src->samples[fi] = static_cast<float>(
                std::clamp(mix / static_cast<double>(channels), -1.0, 1.0));
        }
        // Resample to the stream rate via the polyphase L/M rational
        // resampler. It runs once at file-load time so the cost is amortized
        // across the entire loop playback duration.
        if (sr_in != sc.sample_rate) {
            auto gcd = [](uint32_t a, uint32_t b) {
                while (b) { uint32_t t = b; b = a % b; a = t; }
                return a;
            };
            uint32_t g = gcd(sc.sample_rate, sr_in);
            size_t L = sc.sample_rate / g;
            size_t M = sr_in / g;
            // No ratio guard is needed any more: RationalResampler is a
            // single phase-stepping filter that evaluates only the phases an
            // output sample needs, so it no longer materialises an n_in x L
            // intermediate. The linear-interpolation fallback that guard used
            // to select was also the audibly worse path.
            RationalResampler rs(L, M);
            std::vector<float> resampled(rs.outputCount(src->samples.size())
                                          + static_cast<size_t>(L) + 16);
            size_t n_out = rs.process(src->samples.data(),
                                       src->samples.size(),
                                       resampled.data());
            resampled.resize(n_out);
            src->samples.swap(resampled);
        }
        if (src->samples.empty()) { refuse("resampled to nothing"); continue; }
        src->pos = 0;
        file_sources_[i] = std::move(src);
    }
}

void AudioEngine::onConfigChanged() {
    // Called from GUI thread via signal — will be processed in engine thread
    // Full DSP re-init on config change (modcod change requires new encoder/decoder)
    if (!running_.load()) return;  // Not running — nothing to reinit
    // COALESCE queued rebuilds: each one is expensive (~1+ s with HW audio:
    // device close + reopen), and a burst of GUI changes (slider drag,
    // preset hopping) queues one PER change. Only the LAST queued rebuild
    // reflects the final config — the stale ones just serialize seconds of
    // dead time in front of it (and in front of a pending Stop: the GUI
    // walker measured 6+ s of frozen UI from exactly this). Each queued
    // lambda skips itself unless it is the newest, or a shutdown began.
    const uint64_t gen = ++config_gen_;
    QMetaObject::invokeMethod(this, [this, gen]() {
        if (gen != config_gen_.load()) return;       // superseded
        if (shutdown_requested_.load()) return;      // stopping anyway
        if (timer_) timer_->stop();
        teardownDSP();
        initDSP();
        if (timer_ && !sim_ticks_)
            timer_->start(static_cast<int>(ecfg_.process_interval_ms));
    }, Qt::QueuedConnection);
}

void AudioEngine::setEngineConfig(const AudioEngineConfig& cfg) {
    // The requested copy is updated NOW, under the lock, so engineConfig()
    // and supportedSampleRates() on the GUI thread see this selection at
    // once. The engine thread's working copy is replaced on that
    // thread (queued), serialized with its own unlocked reads.
    {
        std::lock_guard<std::mutex> lk(ecfg_mtx_);
        ecfg_req_ = cfg;
    }
    if (running_.load()) {
        AudioEngineConfig copy = cfg;
        QMetaObject::invokeMethod(this, [this, copy]() {
            std::lock_guard<std::mutex> lk(ecfg_mtx_);
            ecfg_ = copy;
        }, Qt::QueuedConnection);
    } else {
        std::lock_guard<std::mutex> lk(ecfg_mtx_);
        ecfg_ = cfg;
    }
}

// =========================================================================
// Coding chains (per rate, cached) and their TX / RX selection
// =========================================================================

AudioEngine::TxCode& AudioEngine::ensureTxCode(FECRate rate) {
    TxCode& tc = tx_code_[fecIndex(rate)];
    const FECRate r = static_cast<FECRate>(fecIndex(rate));
    if (!tc.enc) {
        tc.enc = std::make_unique<LDPCEncoder>(r, LDPCBlockSize::Short);
        tc.il  = std::make_unique<BitInterleaver>(tc.enc->codewordBits());
    }
    return tc;
}

AudioEngine::RxCode& AudioEngine::ensureRxCode(FECRate rate) {
    RxCode& rc = rx_code_[fecIndex(rate)];
    const FECRate r = static_cast<FECRate>(fecIndex(rate));
    if (!rc.bp) {
        rc.bp = std::make_unique<LDPCDecoder>(r, LDPCBlockSize::Short, 25);
        rc.il = std::make_unique<BitInterleaver>(rc.bp->codewordBits());
    }
    if (ms_mode_active_ && !rc.side_bp) {
        rc.side_bp = std::make_unique<LDPCDecoder>(r, LDPCBlockSize::Short, 25);
    }
    return rc;
}

void AudioEngine::rebuildTxFEC(FECRate rate, Modulation mod) {
    if (fecIndex(rate) != static_cast<size_t>(rate)) {
        notify("FEC rate 'none' cannot be transmitted — using 1/2.");
        rate = FECRate::Rate_1_2;
    }
    TxCode& tc = ensureTxCode(rate);
    ldpc_enc_    = tc.enc.get();
    interleaver_ = tc.il.get();
    if (!tx_mapper_ || tx_mapper_->modulation() != mod) {
        tx_mapper_ = std::make_unique<SymbolMapper>(mod);
    }
    tx_fec_ = rate;
    tx_mod_ = mod;

    k_bytes_       = ldpc_enc_->infoBytes();
    payload_bytes_ = ldpc_enc_->payloadBytes();
    n_bytes_       = ldpc_enc_->codewordBytes();
    n_cw_          = ldpc_enc_->codewordBits();
    // Outer code over the PAYLOAD (floor(k/8)), split into interleaved RS
    // codewords where the payload exceeds one (8/9 and 9/10), never
    // silently dropped. The M/S Side codeword uses the same encoder,
    // so the same plan and capacity.
    tx_rs_ = planRSOuter(payload_bytes_, modem_p_.enable_rs_outer);
    frame_capacity_ = (tx_rs_.data_bytes > constants::FRAME_OVERHEAD)
                       ? tx_rs_.data_bytes - constants::FRAME_OVERHEAD : 0;

    status_.rs_requested        = modem_p_.enable_rs_outer;
    status_.rs_codewords        = tx_rs_.codewords;
    status_.rs_parity_bytes     = tx_rs_.parityBytes();
    status_.ldpc_payload_bytes  = payload_bytes_;
    status_.frame_payload_bytes = frame_capacity_;

    // A modcod the Opus allocation was not sized for (a VCM schedule
    // changed without a rebuild) gets the allocation redone, so the
    // encoders' packets keep fitting the frame.
    if (opus_enc_ &&
        std::find(alloc_modcods_.begin(), alloc_modcods_.end(),
                  std::make_pair(rate, mod)) == alloc_modcods_.end()) {
        allocateAudio();
    }
}

void AudioEngine::rebuildRxFEC(FECRate rate, Modulation mod) {
    if (fecIndex(rate) != static_cast<size_t>(rate)) rate = FECRate::Rate_1_2;
    RxCode& rc = ensureRxCode(rate);
    ldpc_dec_bp_    = rc.bp.get();
    rx_interleaver_ = rc.il.get();
    side_ldpc_dec_  = ms_mode_active_ ? rc.side_bp.get() : nullptr;
    rx_fec_ = rate;
    rx_mod_ = mod;
    rx_n_cw_          = ldpc_dec_bp_->codewordBits();
    rx_k_bytes_       = ldpc_dec_bp_->infoBytes();
    rx_payload_bytes_ = ldpc_dec_bp_->payloadBytes();
    rx_rs_ = planRSOuter(rx_payload_bytes_, modem_p_.enable_rs_outer);
    if (!rx_mapper_ || rx_mapper_->modulation() != mod) {
        rx_mapper_ = std::make_unique<SymbolMapper>(mod);
    }

    // ORBGRAND only where its query budget covers this code's redundancy.
    // At the shipped budget (5000 queries, weight 4) that is 8/9 and 9/10
    // on the Short block; everywhere else the search provably cannot reach
    // the errors it would need to correct, so the selection is refused with
    // the decoder's own explanation and layered min-sum BP decodes instead.
    ldpc_dec_orb_    = nullptr;
    orbgrand_active_ = false;
    status_.decoder_note.clear();
    const bool want_orb = ecfg_.use_orbgrand ||
                          (ecfg_.use_bicm_id && ecfg_.bicm_inner_sogrand);
    if (want_orb) {
        if (!rc.orb) {
            ORBGRANDConfig oc;
            oc.max_queries = 5000;
            oc.max_weight  = 4;
            rc.orb = std::make_unique<ORBGRANDDecoder>(rate, LDPCBlockSize::Short, oc);
        }
        if (rc.orb->budgetSufficient()) {
            ldpc_dec_orb_    = rc.orb.get();
            orbgrand_active_ = ecfg_.use_orbgrand;
        } else {
            const QString note = QString("ORBGRAND is not used at FEC %1: %2 "
                                         "Decoding with layered min-sum BP.")
                .arg(QString::fromUtf8(fecRateName(rate)))
                .arg(QString::fromStdString(rc.orb->budgetError()));
            status_.decoder_note = note.toStdString();
            const uint32_t bit = 1u << fecIndex(rate);
            if (!(orbgrand_refusal_reported_ & bit)) {
                orbgrand_refusal_reported_ |= bit;
                notify(note);
            }
        }
    }
    status_.orbgrand_requested = ecfg_.use_orbgrand;
    status_.orbgrand_active    = orbgrand_active_;

    // BICM-ID orchestrator follows the new mapper / de-interleaver /
    // decoder. SOGRAND is its inner decoder only where the budget allows.
    bicm_inner_is_orb_ = ecfg_.bicm_inner_sogrand && ldpc_dec_orb_ != nullptr;
    ISoftDecoder* inner = bicm_inner_is_orb_
                              ? static_cast<ISoftDecoder*>(ldpc_dec_orb_)
                              : static_cast<ISoftDecoder*>(ldpc_dec_bp_);
    BICMConfig bcfg;
    bcfg.outer_iterations = std::max<size_t>(1, ecfg_.bicm_outer_iter);
    bcfg.ldpc_inner_iter  = 25;
    bcfg.use_extrinsic    = true;
    bicm_decoder_ = std::make_unique<BICMDecoder>(
        rx_mapper_.get(), rx_interleaver_, inner, bcfg);

    // BICM-ID drives its own inner loop and takes precedence over the
    // ORBGRAND decoder — they can't both run on a codeword. Note it once so
    // a user who enabled ORBGRAND isn't confused that it's not in use. (#53)
    if (ecfg_.use_bicm_id && ecfg_.bicm_outer_iter > 1 && ecfg_.use_orbgrand
        && !bicm_orbgrand_note_shown_) {
        std::fprintf(stderr,
            "[engine] note: BICM-ID is enabled and overrides ORBGRAND "
            "for the data codeword (BICM-ID uses its own inner loop).\n");
        bicm_orbgrand_note_shown_ = true;
    }
}

// =========================================================================
// Frame geometry
// =========================================================================

size_t AudioEngine::preambleSamples() const {
    return kShortPreambleReps * (ofdm_p_.fft_size / 4) + 2 * ofdm_p_.symbolLength();
}

size_t AudioEngine::plsOfdmSymbols() const {
    const size_t dc = ofdm_mod_ ? ofdm_mod_->dataSubcarriers() : 0;
    if (dc == 0) return 1;
    // TX repeats the PLS codeword as many whole times as fit one symbol's
    // data carriers (at least once) and modulates the copies.
    const size_t copies = (dc >= PLS_CODED_BITS) ? dc / PLS_CODED_BITS : 1;
    return (copies * PLS_CODED_BITS + dc - 1) / dc;
}

size_t AudioEngine::codewordSymbols(size_t n_cw, size_t side_n_cw,
                                    Modulation mod) const {
    if (hier_mapper_ && hier_mapper_->isEnabled()) {
        // The TX/RX contract in hierarchical_mod.hpp: M/S carries
        // Mid on HP and Side on LP of the SAME symbols; the bit split fits
        // floor(n / (hp + lp)) symbols. Both ends compute it here.
        if (ms_mode_active_) return hier_mapper_->symbolsForLayers(n_cw, side_n_cw);
        return hier_mapper_->symbolsPerCodeword(n_cw);
    }
    const size_t bps = bitsPerSymbol(mod);
    return (bps > 0) ? (n_cw + bps - 1) / bps : 0;
}

size_t AudioEngine::codewordOfdmSymbols(size_t n_cw, size_t side_n_cw,
                                        Modulation mod) const {
    const size_t nd = ofdm_mod_ ? ofdm_mod_->dataSubcarriers() : 0;
    if (nd == 0) return 0;
    const size_t syms = codewordSymbols(n_cw, side_n_cw, mod);
    return (syms + nd - 1) / nd;
}

void AudioEngine::nextTxModcod(FECRate& fec, Modulation& mod) const {
    fec = frame_p_.fec_rate;
    mod = ofdm_p_.modulation;
    if (ecfg_.vcm.enabled && ecfg_.vcm.num_slots > 1) {
        const auto& slot = ecfg_.vcm.slotForFrame(frame_number_);
        fec = slot.fec_rate;
        // Hierarchy fixes the constellation; a VCM slot can only change the
        // code rate then.
        if (!hier_mapper_) mod = slot.modulation;
    } else {
        // Test seam (setTxModcodOverride): the transmitter alone.
        const int ov = tx_modcod_override_.load(std::memory_order_relaxed);
        if (ov >= 0) {
            fec = static_cast<FECRate>(ov & 0xFF);
            if (!hier_mapper_) mod = static_cast<Modulation>((ov >> 8) & 0xFF);
        }
    }
}

void AudioEngine::setTxModcodOverride(Modulation mod, FECRate fec) {
    tx_modcod_override_.store((static_cast<int>(mod) << 8) | static_cast<int>(fec),
                              std::memory_order_relaxed);
}

void AudioEngine::clearTxModcodOverride() {
    tx_modcod_override_.store(-1, std::memory_order_relaxed);
}

void AudioEngine::enableSimulatedTicks() {
    sim_requested_.store(true);
}

bool AudioEngine::runSimulatedTicks(int n) {
    // Test seam: see the header. Runs on the engine thread, in order with
    // every queued setEngineConfig / onConfigChanged lambda.
    if (!running_.load() || !sim_requested_.load()) return false;
    bool ran = false;
    QMetaObject::invokeMethod(this, [this, n, &ran]() {
        if (!running_.load() || shutdown_requested_.load() || !sim_ticks_) return;
        ran = true;
        const auto step = std::chrono::duration_cast<
            std::chrono::steady_clock::duration>(std::chrono::duration<double, std::milli>(
                static_cast<double>(ecfg_.process_interval_ms)));
        for (int i = 0; i < n; ++i) {
            sim_now_ += step;
            processTick();
        }
    }, Qt::BlockingQueuedConnection);
    return ran;
}

std::vector<AudioEngine::TxFrameRecord> AudioEngine::txFrameLog() const {
    std::lock_guard<std::mutex> lk(tx_log_mtx_);
    return tx_log_;
}

size_t AudioEngine::txFrameSamples(bool with_preamble) {
    if (!ofdm_mod_) return 0;
    FECRate fec = FECRate::Rate_1_2;
    Modulation mod = Modulation::QPSK;
    nextTxModcod(fec, mod);
    const size_t n = ensureTxCode(fec).enc->codewordBits();
    const size_t cw = codewordOfdmSymbols(n, n, mod);
    if (cw == 0) return 0;
    return (with_preamble ? preambleSamples() : 0) +
           (plsOfdmSymbols() + cw) * ofdm_p_.symbolLength();
}

// =========================================================================
// RX PLS detection (decode PLS from post-preamble OFDM symbol)
// =========================================================================

// Consume and decode the PLS block from the front of rx_accum_. TX prepends
// it to EVERY data codeword (per-frame ModCod signaling); it spans
// plsOfdmSymbols() OFDM symbols (one at FFT >= 256 with typical allocations,
// 2-3 at FFT 64/128). The caller guarantees the samples are present.
//
// The PLS is per frame and authoritative for ITS frame: the codeword that
// follows is cut and decoded with the modcod this PLS announces, in VCM and
// uniform links alike (a frame's length depends on its modcod, so waiting for
// a second confirming block would mis-cut the first frame of every change).
// A PLS that fails keeps the previous frame's modcod. The two-block
// confirmation of ModCodDetector stays for the slow state shown to the user.
// FrameModcodTracker holds the rule for a modcod announced once and not (yet)
// proved by a frame: see its header.
bool AudioEngine::processRXPLS(bool frame_had_preamble) {
    if (!ofdm_demod_ || rx_accum_.size() < pls_samples_needed_) return true;

    // Demodulate each PLS OFDM symbol → concatenated equalized subcarriers.
    // The samples stay in rx_accum_ until the modcod decision is made: a
    // disowned announcement re-cuts the stream and reads this PLS again.
    const size_t sym_len = ofdm_p_.symbolLength();
    ComplexBuf pls_data_syms;
    for (size_t off = 0; off + sym_len <= pls_samples_needed_; off += sym_len) {
        ComplexBuf pls_sym(
            rx_accum_.begin() + static_cast<ptrdiff_t>(off),
            rx_accum_.begin() + static_cast<ptrdiff_t>(off + sym_len));
        ComplexBuf eq;
        ofdm_demod_->demodulate(pls_sym, eq);
        pls_data_syms.insert(pls_data_syms.end(), eq.begin(), eq.end());
    }

    // BPSK soft values (real part; > 0 ⇒ bit 0). decodePLSSoft soft-combines
    // the repeated Reed-Muller copies that fit in the data subcarriers and
    // FHT-decodes them — coding + combining gain over the old hard scheme (#26).
    std::vector<float> pls_soft;
    pls_soft.reserve(pls_data_syms.size());
    for (const auto& s : pls_data_syms) pls_soft.push_back(s.real());

    PLSBlock pls;
    const bool decoded = (pls_soft.size() >= PLS_CODED_BITS &&
                          decodePLSSoft(pls_soft, pls));
    if (decoded && hier_mapper_ && pls.modulation != ofdm_p_.modulation) {
        // The PLS has no hierarchical field; a constellation other than the
        // hierarchy's is not this configuration's signal. Reported once per
        // configuration (initDSP clears the flag).
        if (!pls_hier_mismatch_reported_) {
            pls_hier_mismatch_reported_ = true;
            notify(QString("The received signal announces %1, which is not "
                           "the hierarchical constellation %2 this receiver "
                           "is configured for; keeping %2. Check that both "
                           "ends use the same hierarchical setting.")
                       .arg(QString::fromUtf8(modulationName(pls.modulation)))
                       .arg(QString::fromUtf8(modulationName(ofdm_p_.modulation))));
        }
        pls.modulation = ofdm_p_.modulation;
    }

    const FrameModcodTracker::Decision dec =
        rx_modcod_.beginFrame(decoded ? &pls : nullptr);

    if (dec.revert) {
        // The previous frame was cut under a modcod that one PLS announced,
        // it did not decode, and this PLS does not follow that announcement:
        // the announcement was a corrupted block, so the stream was cut at
        // the wrong place. Put the samples of that frame back, cut them again
        // with the modcod that was in use, and read the PLS after them.
        if (frame_had_preamble || rx_trial_cw_.empty()) {
            // A preamble sits between that frame and this PLS (or there is
            // nothing to put back): the stream cannot be re-cut. Re-acquire.
            forceResync("a modcod announcement was not confirmed");
            return false;
        }
        std::fprintf(stderr, "[engine] the modcod announced by the last PLS "
                     "(%s, FEC %s) was not confirmed by the next one; back to "
                     "%s, FEC %s and re-cutting the stream\n",
                     modulationName(rx_mod_), fecRateName(rx_fec_),
                     modulationName(dec.mod), fecRateName(dec.fec));
        std::fflush(stderr);
        if (dec.fec != rx_fec_ || dec.mod != rx_mod_) rebuildRxFEC(dec.fec, dec.mod);
        rx_accum_.insert(rx_accum_.begin(), rx_trial_cw_.begin(), rx_trial_cw_.end());
        rx_trial_cw_.clear();
        const size_t len =
            codewordOfdmSymbols(rx_n_cw_, rx_n_cw_, rx_mod_) * rx_sym_len_;
        const size_t now = std::min(len, rx_accum_.size());
        consumeRx(now);
        rx_pending_advance_ += len - now;
        return false;
    }

    consumeRx(pls_samples_needed_);

    if (decoded) {
        pls_received_ = true;
        // The slow state: the modcod the user is shown, the VCM slot. The
        // receive chain is not driven by it.
        if (modcod_det_.feed(pls)) modcod_det_.acknowledge();
    }

    // The frame that follows is cut and decoded with the tracker's modcod.
    // The demodulator (channel estimate, timing) and the sync latch are
    // untouched: a modcod or VCM slot change is a normal event of a locked
    // link, not a reason to re-acquire.
    if (dec.fec != rx_fec_ || dec.mod != rx_mod_) rebuildRxFEC(dec.fec, dec.mod);

    // Push the PLS state to the GUI widget: what was decoded with the running
    // confirmation count, or, when the PLS failed its CRC, the last known
    // state flagged as bad.
    if (decoded) {
        bridge_.pushPLS(static_cast<int>(pls.modulation),
                        static_cast<int>(pls.fec_rate),
                        pls.vcm_slot, pls.vcm_total,
                        /*crc_ok=*/true,
                        modcod_det_.confirmationCount());
    } else {
        pls_failures_.fetch_add(1, std::memory_order_relaxed);
        bridge_.pushPLS(static_cast<int>(modcod_det_.currentModulation()),
                        static_cast<int>(modcod_det_.currentFECRate()),
                        modcod_det_.vcmSlot(), modcod_det_.vcmTotal(),
                        /*crc_ok=*/false,
                        modcod_det_.confirmationCount());
    }
    return true;
}

void AudioEngine::resetRxModcodState() {
    modcod_det_.reset();
    rx_modcod_.reset(rx_mod_, rx_fec_);
    rx_trial_cw_.clear();
    rx_ref_power_    = 0.f;
    rx_silent_fails_ = 0;
}

// =========================================================================
// HW-audio auto-recovery — runs once every RECOVERY_TICK_PERIOD ticks
// =========================================================================

void AudioEngine::recoverAudioDevicesIfNeeded() {
    if (++diag_recovery_counter_ < RECOVERY_TICK_PERIOD) return;
    diag_recovery_counter_ = 0;

    // audio_monitor_: always-on playback of decoded RX audio. If a USB
    // device was unplugged or the OS audio service restarted, the device
    // transitions to !isRunning() without us tearing it down. Try to
    // rebuild it onto the current default device with the same rings.
    if (audio_monitor_ && !audio_monitor_->isRunning()) {
        audio_monitor_->stop();  // ensure inner state is cleared
        HWAudioConfig pc;
        pc.sample_rate     = kAudioSampleRate;  // decoded-audio rate, not RF
        pc.buffer_frames   = 1024;
        pc.playback_device = -1;
        std::vector<RingBuffer*> rings;
        rings.reserve(PLAYBACK_RING_COUNT);
        for (auto& r : playback_rings_) rings.push_back(r.get());
        if (!audio_monitor_->startMultiChannelPlayback(rings, pc)) {
            // Failed — leave the device object alive so the next check
            // can retry. Don't reset() it because that would lose the
            // device-list cache and force re-enumeration.
            std::fprintf(stderr, "[engine] audio_monitor restart failed\n");
            std::fflush(stderr);
            status_.monitor_state = 2;
        } else {
            monitor_channels_ = audio_monitor_->actualPlaybackChannels();
            std::fprintf(stderr, "[engine] audio_monitor recovered\n");
            std::fflush(stderr);
            status_.monitor_state = 1;
        }
    }

    // Mic captures (per-device): same recovery logic applied to each
    // open device. If any specific device dropped (USB unplug, driver
    // restart) we try to re-acquire just that one, by the identity it was
    // opened with.
    for (auto& kv : mic_captures_) {
        auto& mc = kv.second;
        if (mc.dev && !mc.dev->isRunning() && mc.ring) {
            mc.dev->stop();
            if (!mc.dev->startCaptureOnly(*mc.ring, mc.cfg)) {
                std::fprintf(stderr,
                    "[engine] mic capture restart failed on device %s\n",
                    kv.first.c_str());
                std::fflush(stderr);
            } else {
                std::fprintf(stderr,
                    "[engine] mic capture recovered on device %s\n",
                    kv.first.c_str());
                std::fflush(stderr);
            }
        }
    }

    // The radio's duplex device (processRX reports its loss on the tick it
    // is seen). Reopen the same device — found again by the identity it was
    // chosen by, never whatever now holds its index — until it is back.
    if (hw_audio_ && modem_ && !hw_audio_->isRunning()) {
        hw_audio_->stop();
        if (hw_audio_->start(modem_->txRing(), modem_->rxRing(), hw_cfg_)) {
            // start() zeroed the device's I/O counters before it ran.
            last_capture_overruns_       = 0;
            last_capture_overrun_events_ = 0;
            last_playback_underruns_     = 0;
            radio_lost_reported_ = false;
            tx_stall_reported_   = false;
            tx_drain_seen_       = false;
            status_.radio_audio_state = 1;
            // The reopened device may run at another rate than before.
            if (!verifyDeviceRates()) {
                status_.radio_audio_state = 2;
                radio_lost_reported_ = true;   // the refusal was the report
                return;
            }
            // The transmit stream restarts: the receiver of the first frame
            // after the outage needs a preamble, and the underrun count of
            // the old device is not this one's.
            requestTxPreamble();
            tx_streaming_      = false;
            tx_seen_underruns_ = 0;
            rx_trial_cw_.clear();
            // Samples were lost across the outage: the frame alignment is
            // gone, so re-acquire deliberately.
            if (preamble_received_) forceResync("radio audio device reopened");
            notify("The radio audio device is back; transmission resumes and "
                   "the receiver re-acquires.");
        }
    }
}

std::string AudioEngine::micKey(const StreamConfig& sc) {
    // The index is part of the key even with a name: it is what tells two
    // identical devices (same name) apart, so two streams on them get two
    // captures, while two streams that chose the same device share one.
    std::string key = "#" + std::to_string(sc.input_device);
    if (sc.input_device_name[0] != '\0') key += std::string(" ") + sc.input_device_name;
    return key;
}

QString AudioEngine::micLabel(const StreamConfig& sc) {
    if (sc.input_device_name[0] != '\0')
        return QString("'%1'").arg(QString::fromUtf8(sc.input_device_name));
    return (sc.input_device < 0) ? QString("(system default)")
                                 : QString("#%1").arg(sc.input_device);
}

// =========================================================================
// Main processing tick
// =========================================================================

void AudioEngine::processTick() {
    auto tick_start = std::chrono::steady_clock::now();
    if (!modem_ || !ofdm_mod_) return;

    // 1. Read current TX state from AppState
    float rx_gain_db = 0.f;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        tx_enabled_ = state_.tx_enabled;
        tx_gain_db_ = state_.tx_gain_db;
        rx_gain_db  = state_.modem.rx_gain_db;
    }
    // Apply RX gain live (no DSP rebuild) so the Tuning slider is smooth.
    modem_->setRxGainDb(rx_gain_db);

    // Per-stage timing. When a tick exceeds 25 ms we log the breakdown so
    // we can see whether TX, RX, or something else is the heavy stage.
    auto now = []{ return std::chrono::steady_clock::now(); };
    auto t0 = now();

    // 2. TX path
    if (tx_enabled_) {
        // Key-on: the carrier was absent for an arbitrary time, so no
        // receiver can still be aligned to the frame grid. The first frame
        // carries a preamble and the periodic cadence restarts from it.
        if (!prev_tx_enabled_) requestTxPreamble();
        rx_idle_started_ = false;
        processTX();
    } else {
        if (prev_tx_enabled_) {
            // TX just transitioned on→off: ramp the carrier down smoothly so
            // the un-key doesn't radiate broadband splatter (issue #5), and
            // stop the transmit clock so no credit accumulates while keyed off.
            modem_->endTransmission();
            pace_started_ = false;
            tx_credit_samples_ = 0.0;
        }
        tx_streaming_ = false;
        feedIdleChannel();
    }
    prev_tx_enabled_ = tx_enabled_;
    auto t_tx = now();

    // 3. RX path, then the monitor mix.
    processRX();
    drainPlayback();
    auto t_rx = now();

    auto ms = [](auto a, auto b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    double tx_ms = ms(t0, t_tx);
    double rx_ms = ms(t_tx, t_rx);
    if (tx_ms + rx_ms > 25.0) {
        std::fprintf(stderr,
            "[engine] slow tick: TX=%.1fms RX=%.1fms total=%.1fms\n",
            tx_ms, rx_ms, tx_ms + rx_ms);
        std::fflush(stderr);
    }

    // Bump the diagnostic-feed throttle counter at the end of every tick.
    ++diag_tick_counter_;

    // Auto-recover HW audio devices that the OS may have dropped (USB
    // hot-unplug, sleep/wake, driver restart). Internally rate-limited
    // to once every ~3 s so the check itself is free in the common case.
    recoverAudioDevicesIfNeeded();

    // Record this tick's wall-clock time for latency monitoring.
    float tick_ms = static_cast<float>(
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - tick_start).count());
    tick_latencies_[tick_latency_pos_] = tick_ms;
    tick_latency_pos_ = (tick_latency_pos_ + 1) % TICK_LATENCY_WINDOW;
    float t_max = 0.f, t_sum = 0.f;
    for (float v : tick_latencies_) {
        t_sum += v;
        if (v > t_max) t_max = v;
    }
    live_stats_.tick_max_ms = t_max;
    live_stats_.tick_avg_ms = t_sum / static_cast<float>(TICK_LATENCY_WINDOW);
    status_.tx_short_writes = tx_short_writes_;
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        status_.stream_dropped_packets[i] = streams_.droppedPackets(i);
    }
    status_.audio_dropped_packets = legacy_dropped_packets_;

    // 4. Push measurements and status to AppState
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.stats = live_stats_;
        state_.engine_status = status_;
        state_.agc_gain_db = agcDisplayDb();
    }
}

// =========================================================================
// TX Path
// =========================================================================

void AudioEngine::generateTestAudio(float* pcm, size_t samples) {
    // The tone is the PROGRAMME audio. TX gain is a transmitter output
    // level and is applied to the passband in emitFrame(); it used to scale
    // this tone instead, i.e. the Opus encoder's input, which changed the
    // decoded loudness and not the transmitted level at all.
    float freq = ecfg_.tone_freq_hz;
    float amp  = ecfg_.tone_amplitude;
    float sr   = static_cast<float>(kAudioSampleRate);  // audio rate, not RF
    float phase_inc = 2.f * static_cast<float>(M_PI) * freq / sr;

    for (size_t i = 0; i < samples; ++i) {
        pcm[i] = amp * std::sin(tone_phase_);
        tone_phase_ += phase_inc;
    }

    // Keep phase wrapped to avoid float precision loss
    if (tone_phase_ > 2.f * static_cast<float>(M_PI) * 1000.f) {
        tone_phase_ = std::fmod(tone_phase_,
                                 2.f * static_cast<float>(M_PI));
    }
}

void AudioEngine::processTX() {
    // Defensive: bail if any DSP component is missing (config change in flight).
    // Log the first few skips so the user can diagnose "TX does nothing" —
    // these silent early-exits used to make TX failures completely invisible.
    if (!ldpc_enc_ || !ofdm_mod_ || !modem_ || !interleaver_ || !tx_mapper_) {
        // The first few skips after each (re)configuration, not per process.
        if (tx_skip_reports_++ < 3) {
            std::fprintf(stderr,
                "[engine] processTX skipped (DSP not ready): "
                "ldpc=%d ofdm=%d modem=%d inter=%d mapper=%d\n",
                ldpc_enc_ ? 1 : 0, ofdm_mod_ ? 1 : 0,
                modem_ ? 1 : 0, interleaver_ ? 1 : 0, tx_mapper_ ? 1 : 0);
            std::fflush(stderr);
        }
        return;
    }
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        tx_streams_ = state_.stream_configs;
    }

    // The tick is a scheduler, not a sample source. Frames are emitted only
    // while the transmit path can take a whole one:
    //   - hardware: the playback callback drains the TX ring at the DEVICE
    //     clock; a frame is emitted while the queued lead is below
    //     TX_LEAD_SECONDS and the ring has room for all of it, so the ring
    //     never overflows and a burst is never cut mid-symbol;
    //   - loopback: nothing drains a ring at a real rate, so a virtual clock
    //     advancing at the configured sample rate grants credit and each
    //     frame spends its length.
    // Audio sources are fed per EMITTED frame (pumpAudioSources), so they
    // run at exactly real time on that clock whatever the modcod is.
    const auto t = engineNow();
    if (!pace_started_) {
        pace_started_ = true;
        pace_last_ = t;
        tx_credit_samples_ = 0.0;
        tx_drain_seen_ = false;   // the drain watchdog starts over at key-up
    }
    double dt = std::chrono::duration<double>(t - pace_last_).count();
    pace_last_ = t;
    if (dt < 0.0) dt = 0.0;
    if (dt > 0.25) dt = 0.25;   // a stall must not bank a burst

    const double ofdm_rate = static_cast<double>(modem_->ofdmRate());
    size_t frames = 0;
    if (modem_->isLoopback()) {
        tx_credit_samples_ += dt * ofdm_rate;
        while (frames < MAX_FRAMES_PER_TICK) {
            const size_t need = txFrameSamples(nextFrameHasPreamble());
            if (need == 0 || tx_credit_samples_ < static_cast<double>(need)) break;
            const size_t n = emitFrame();
            if (n == 0) break;
            tx_credit_samples_ -= static_cast<double>(n);
            ++frames;
        }
        // Never more than one lead plus a longest frame of banked credit.
        const double cap = TX_LEAD_SECONDS * ofdm_rate +
                           static_cast<double>(txFrameSamples(true));
        if (tx_credit_samples_ > cap) tx_credit_samples_ = cap;
        status_.tx_queue_ms = 0.f;
    } else {
        RingBuffer& ring = modem_->txRing();
        const double ratio = static_cast<double>(modem_->txRate()) / ofdm_rate;
        // A playback underrun while streaming is a hole in the transmitted
        // samples: every frame boundary after it is shifted for a receiver
        // that was locked, so the next frame carries a preamble. Read before
        // this tick's frames are queued, so the zero-filling a device does
        // while the ring is still empty at key-up is not mistaken for one.
        if (hw_audio_) {
            const uint64_t ur = hw_audio_->playbackUnderrunFrames();
            if (ur < tx_seen_underruns_) tx_seen_underruns_ = 0;   // counters were reset
            if (tx_streaming_ && ur > tx_seen_underruns_) {
                requestTxPreamble();
                tx_streaming_ = false;
            }
            tx_seen_underruns_ = ur;
        }
        // Drain watchdog (see tx_drain_seen_): the only way the level can be
        // below the end of the previous tick is the device consuming.
        {
            const size_t level = ring.available();
            if (!tx_drain_seen_) {
                // Key-up restarts the stall timer but proves nothing about
                // the device: a stall reported before un-keying stands until
                // the ring level actually falls.
                tx_drain_seen_ = true;
                tx_last_drain_ = t;
            } else if (level < tx_ring_level_ || level == 0) {
                tx_last_drain_ = t;
                if (status_.radio_audio_state == 3 && level < tx_ring_level_) {
                    status_.radio_audio_state = 1;
                    tx_stall_reported_ = false;
                    // The device stood still for TX_STALL_SECONDS: the
                    // stream the receiver heard has a hole of that size.
                    requestTxPreamble();
                    notify("The radio output device is consuming samples again.");
                }
            } else if (hw_audio_ && hw_audio_->isRunning() &&
                       std::chrono::duration<double>(t - tx_last_drain_).count() >
                           TX_STALL_SECONDS) {
                status_.radio_audio_state = 3;
                if (!tx_stall_reported_) {
                    tx_stall_reported_ = true;
                    notify(QString("The radio output device has not consumed a "
                                   "sample for %1 s — nothing is going on the "
                                   "air. Check the device, or choose another.")
                               .arg(TX_STALL_SECONDS, 0, 'f', 0));
                }
            }
        }
        while (frames < MAX_FRAMES_PER_TICK) {
            if (ring.available() >= tx_lead_samples_) break;
            const size_t need = static_cast<size_t>(std::ceil(
                static_cast<double>(txFrameSamples(nextFrameHasPreamble())) * ratio))
                + modem_p_.tx_ramp_samples + 64;
            if (ring.space() < need) break;
            if (emitFrame() == 0) break;
            ++frames;
            tx_streaming_ = true;
        }
        tx_ring_level_ = ring.available();
        status_.tx_queue_ms = 1000.f * static_cast<float>(tx_ring_level_) /
                              static_cast<float>(std::max<uint32_t>(1u, modem_->txRate()));
    }
}

void AudioEngine::pumpAudioSources(double seconds) {
    if (!(seconds > 0.0)) return;

    // Microphones: each device is read ONCE per frame and every stream on
    // it gets the same samples (a shared ring used to be split between its
    // readers, each getting part of the audio). The capture clock is not
    // the transmit clock, so the queued capture is bounded: beyond one
    // frame plus 100 ms the oldest samples are dropped, and a capture that
    // runs short leaves a short silence rather than stalling transmission.
    for (auto& kv : mic_captures_) {
        MicCapture& mc = kv.second;
        mc.frame.clear();
        if (!mc.ring) continue;
        mc.pump_frac += seconds * static_cast<double>(kAudioSampleRate);
        const size_t n = static_cast<size_t>(mc.pump_frac);
        mc.pump_frac -= static_cast<double>(n);
        const size_t lead = kAudioSampleRate / 10;
        size_t avail = mc.ring->available();
        if (avail > n + lead) {
            std::vector<float> discard(std::min<size_t>(avail - n - lead, 8192));
            while (avail > n + lead) {
                const size_t k = mc.ring->read(
                    discard.data(), std::min(discard.size(), avail - n - lead));
                if (k == 0) break;
                avail -= k;
            }
        }
        mc.frame.assign(n, 0.f);
        mc.ring->read(mc.frame.data(), n);
    }

    std::vector<float> pcm;
    for (size_t id = 0; id < MAX_STREAMS; ++id) {
        const StreamConfig& sc = tx_streams_[id];
        if (!sc.enabled) continue;
        const size_t ch = (sc.channels == 2) ? 2 : 1;

        if (sc.source == StreamAudioSource::Microphone) {
            auto it = mic_captures_.find(micKey(sc));
            if (it == mic_captures_.end()) continue;   // reported at open
            const auto& fr = it->second.frame;
            pcm.assign(fr.size() * ch, 0.f);
            for (size_t i = 0; i < fr.size(); ++i) {
                for (size_t c = 0; c < ch; ++c) pcm[i * ch + c] = fr[i];
            }
            if (!pcm.empty()) streams_.pushTX(id, pcm.data(), pcm.size());
            continue;
        }

        pump_frac_[id] += seconds * static_cast<double>(sc.sample_rate);
        const size_t n = static_cast<size_t>(pump_frac_[id]);
        pump_frac_[id] -= static_cast<double>(n);
        if (n == 0) continue;
        pcm.assign(n * ch, 0.f);
        if (sc.source == StreamAudioSource::File && file_sources_[id] &&
            !file_sources_[id]->samples.empty()) {
            auto& fs = *file_sources_[id];
            // Loop the WAV. Mono → broadcast to all channels.
            for (size_t i = 0; i < n; ++i) {
                const float v = fs.samples[fs.pos];
                fs.pos = (fs.pos + 1) % fs.samples.size();
                for (size_t c = 0; c < ch; ++c) pcm[i * ch + c] = v;
            }
        } else if (sc.source == StreamAudioSource::TestTone) {
            const float fs = static_cast<float>(sc.sample_rate);
            const float dphi = 2.f * static_cast<float>(M_PI) * sc.tone_freq_hz / fs;
            for (size_t i = 0; i < n; ++i) {
                const float v = sc.tone_amplitude * std::sin(stream_tone_phase_[id]);
                stream_tone_phase_[id] += dphi;
                if (stream_tone_phase_[id] > 2.f * static_cast<float>(M_PI))
                    stream_tone_phase_[id] -= 2.f * static_cast<float>(M_PI);
                for (size_t c = 0; c < ch; ++c) pcm[i * ch + c] = v;
            }
        }
        // Silence (and a File source that failed to load) stays zeros.
        streams_.pushTX(id, pcm.data(), pcm.size());
    }

    // No-stream path: the engine's own tone.
    if (streams_.activeCount() == 0 && opus_enc_) {
        legacy_pump_frac_ += seconds * static_cast<double>(kAudioSampleRate);
        const size_t n = static_cast<size_t>(legacy_pump_frac_);
        legacy_pump_frac_ -= static_cast<double>(n);
        const size_t base = legacy_pcm_.size();
        legacy_pcm_.resize(base + n, 0.f);
        if (ecfg_.generate_tone && n > 0) {
            generateTestAudio(legacy_pcm_.data() + base, n);
        }
    }
}

void AudioEngine::encodeLegacyPackets(FrameBuilder& fb) {
    if (!opus_enc_) return;
    const size_t F = opus_enc_->config().frameSamples();
    if (F == 0) return;
    const size_t pkt_bytes = cbrBytes(opus_enc_->config());
    size_t pos = 0;
    std::vector<uint8_t> pkt;
    while (legacy_pcm_.size() - pos >= F) {
        // Defer, don't drop, a packet this frame has no room for: its audio
        // waits for the next frame (see MultiStreamCoordinator).
        if (!fb.fits(pkt_bytes)) break;
        if (opus_enc_->encode(legacy_pcm_.data() + pos, pkt) &&
            !fb.addPacket(0, pkt.data(), pkt.size())) {
            ++legacy_dropped_packets_;
        }
        pos += F;
    }
    legacy_pcm_.erase(legacy_pcm_.begin(),
                      legacy_pcm_.begin() + static_cast<ptrdiff_t>(pos));
    // Bound the deferred audio to four Opus frames.
    constexpr size_t MAX_DEFER = 4;
    if (legacy_pcm_.size() > MAX_DEFER * F) {
        const size_t excess = ((legacy_pcm_.size() - MAX_DEFER * F + F - 1) / F) * F;
        legacy_pcm_.erase(legacy_pcm_.begin(),
                          legacy_pcm_.begin() + static_cast<ptrdiff_t>(
                              std::min(excess, legacy_pcm_.size())));
        legacy_dropped_packets_ += excess / F;
    }
}

size_t AudioEngine::emitFrame() {
    // Modcod of this frame (VCM slot or the configured one). A change
    // switches the TRANSMIT chain only.
    FECRate fec = FECRate::Rate_1_2;
    Modulation mod = Modulation::QPSK;
    nextTxModcod(fec, mod);
    if (fec != tx_fec_ || mod != tx_mod_ || !ldpc_enc_) rebuildTxFEC(fec, mod);
    if (!ldpc_enc_ || !interleaver_ || !tx_mapper_ || !ofdm_mod_ || !modem_) return 0;
    if (frame_capacity_ == 0) {
        // Once per episode: cleared when a frame goes out again and by every
        // (re)configuration, so the condition is reported each time it arises.
        if (!tx_no_payload_reported_) {
            tx_no_payload_reported_ = true;
            notify(QString("Nothing can be transmitted: FEC %1 leaves no frame "
                           "payload (LDPC payload %2 B, outer code %3 B). Disable "
                           "the outer code or choose a stronger FEC rate.")
                       .arg(QString::fromUtf8(fecRateName(tx_fec_)))
                       .arg(payload_bytes_).arg(tx_rs_.parityBytes()));
        }
        return 0;
    }

    const bool   with_preamble = nextFrameHasPreamble();
    const size_t sym      = ofdm_p_.symbolLength();
    const size_t cw_ofdm  = codewordOfdmSymbols(n_cw_, n_cw_, tx_mod_);
    const size_t frame_len = (with_preamble ? preambleSamples() : 0) +
                             (plsOfdmSymbols() + cw_ofdm) * sym;
    const double frame_s  = static_cast<double>(frame_len) /
                            static_cast<double>(modem_->ofdmRate());

    // ---- 1. The audio due during this frame, then the payload ----
    // Everything is built before anything is queued: a frame whose payload
    // cannot be built must not leave a preamble and PLS on the air with no
    // codeword behind them, which desynchronised the receiver and froze the
    // frame counter so the TX repeated the same broken frame forever.
    pumpAudioSources(frame_s);
    const bool hier_ms = ms_mode_active_ && hier_mapper_ && hier_mapper_->isEnabled();
    FrameBuilder fb(frame_capacity_);
    FrameBuilder side_fb(hier_ms ? frame_capacity_ : 0);
    if (streams_.activeCount() > 0) {
        streams_.encodeIntoFrames(fb, hier_ms ? &side_fb : nullptr, hier_ms);
    } else {
        encodeLegacyPackets(fb);
    }

    auto encodeCodeword = [&](FrameBuilder& b, std::vector<uint8_t>& interleaved) {
        // Frame bytes (tx_rs_.data_bytes), then the outer code over the
        // LDPC payload (payload_bytes_), then zero to the info buffer size:
        // the encoder ignores the bits above k, which are not payload.
        std::vector<uint8_t> block = b.build(frame_number_, fec, mod);
        block.resize(tx_rs_.block_bytes, 0);
        if (!rsOuterEncode(rs_, tx_rs_, block.data())) return false;
        block.resize(k_bytes_, 0);
        std::vector<uint8_t> cw(n_bytes_, 0);
        if (!ldpc_enc_->encode(block.data(), cw.data())) return false;
        interleaved.assign(n_bytes_, 0);
        interleaver_->interleave(cw.data(), interleaved.data());
        return true;
    };
    std::vector<uint8_t> interleaved, side_interleaved;
    if (!encodeCodeword(fb, interleaved) ||
        (hier_ms && !encodeCodeword(side_fb, side_interleaved))) {
        if (!tx_encode_fail_reported_) {
            tx_encode_fail_reported_ = true;
            notify("A frame could not be encoded (outer or inner encoder "
                   "rejected its size) — transmission stopped.");
        }
        return 0;
    }

    // ---- 2. Map ----
    ComplexBuf syms;
    const size_t n_sym = codewordSymbols(n_cw_, n_cw_, tx_mod_);
    if (hier_ms) {
        // Mid (HP) and Side (LP) codewords on the same symbols, each from
        // bit 0 of its own codeword.
        hier_mapper_->map(interleaved.data(),      n_sym * hier_mapper_->hpBPS(),
                          side_interleaved.data(), n_sym * hier_mapper_->lpBPS(),
                          syms);
    } else if (hier_mapper_ && hier_mapper_->isEnabled()) {
        // Single codeword, bit-split: HP bits [0, hp_span), LP bits
        // [hp_span, hp_span + lp_span). The LP partition starts at the exact
        // BIT offset hp_span; map() reads its LP pointer from bit 0, so the
        // LP part is repacked from there (hp_span need not be a byte
        // multiple: QPSK/QAM256 has hp_span = 540).
        const size_t hp_span = n_sym * hier_mapper_->hpBPS();
        const size_t lp_span = n_sym * hier_mapper_->lpBPS();
        auto getBit = [](const uint8_t* d, size_t i) -> uint8_t {
            return static_cast<uint8_t>((d[i >> 3] >> (7 - (i & 7))) & 1u);
        };
        std::vector<uint8_t> lp_packed((lp_span + 7) / 8, 0);
        for (size_t j = 0; j < lp_span; ++j) {
            if (getBit(interleaved.data(), hp_span + j)) {
                lp_packed[j >> 3] |= static_cast<uint8_t>(1u << (7 - (j & 7)));
            }
        }
        hier_mapper_->map(interleaved.data(), hp_span,
                          lp_packed.data(),   lp_span, syms);
    } else {
        // Every codeword bit goes on the air: mapBytes() emits
        // ceil(n / bps) constellation symbols, zero-padding the last one when
        // n is not a multiple of the bits per symbol (16-QAM at n = 2250 and
        // 2430, 256-QAM at 2250/2430/2700). That is the count the receiver
        // slices, so the frame length always matches its geometry.
        tx_mapper_->mapBytes(interleaved.data(), n_cw_, syms);
    }

    // ---- 3. PLS (Reed-Muller coded, genuine BPSK, repeated to fill the
    //         data carriers so the RX can soft-combine the copies, #26) ----
    PLSBlock pls;
    if (ecfg_.vcm.enabled && ecfg_.vcm.num_slots > 1) {
        pls = ecfg_.vcm.plsForFrame(frame_number_);
    } else {
        pls.vcm_active = false;
        pls.vcm_slot   = 0;
        pls.vcm_total  = 1;
    }
    pls.modulation = mod;   // what this frame really carries
    pls.fec_rate   = fec;
    ComplexBuf pls_syms;
    {
        std::vector<uint8_t> coded;
        encodePLSCoded(pls, coded);            // PLS_CODED_BITS = 112
        const size_t dc = ofdm_mod_->dataSubcarriers();
        const size_t n_copies = (dc >= coded.size()) ? dc / coded.size() : 1;
        pls_syms.reserve(n_copies * coded.size());
        for (size_t c = 0; c < n_copies; ++c)
            for (uint8_t b : coded)
                pls_syms.emplace_back(b ? -1.f : 1.f, 0.f);  // BPSK: 0→+1, 1→−1
    }

    // ---- 4. Assemble the whole frame ----
    // The modulator is driven in transmission order (preamble, PLS,
    // codeword): with CP windowing on it overlap-adds each block's start
    // onto the postfix of the block generated before it.
    ComplexBuf burst;
    burst.reserve(frame_len);
    if (with_preamble) {
        const ComplexBuf pre = ofdm_mod_->generatePreamble();
        burst.insert(burst.end(), pre.begin(), pre.end());
    }
    ComplexBuf pls_bb, cw_bb;
    ofdm_mod_->modulateSymbols(pls_syms.data(), pls_syms.size(), pls_bb);
    ofdm_mod_->modulateSymbols(syms.data(), syms.size(), cw_bb);
    burst.insert(burst.end(), pls_bb.begin(), pls_bb.end());
    burst.insert(burst.end(), cw_bb.begin(), cw_bb.end());
    if (burst.size() != frame_len) {
        // The receiver cuts frames by the geometry above; a burst of any
        // other length would put every later frame boundary in the wrong
        // place for the far end. It is an internal inconsistency, so the
        // frame is not sent and the user is told.
        if (!tx_geometry_reported_) {
            tx_geometry_reported_ = true;
            notify(QString("Frame geometry mismatch: the transmitter built %1 "
                           "samples where the receiver slices %2 — frames are "
                           "not being sent.")
                       .arg(static_cast<qulonglong>(burst.size()))
                       .arg(static_cast<qulonglong>(frame_len)));
        }
        return 0;
    }
    // This frame is going out: a later recurrence of any transmit failure is
    // a new episode and is reported again.
    tx_no_payload_reported_  = false;
    tx_encode_fail_reported_ = false;
    tx_geometry_reported_    = false;

    // ---- 5. TX gain on the transmitted signal ----
    // Upconversion is linear, so scaling the baseband scales the passband
    // the soundcard receives by exactly the same factor.
    const float gain = std::pow(10.f, tx_gain_db_ / 20.f);
    if (gain != 1.f) {
        for (auto& s : burst) s *= gain;
    }

    // ---- 6. Transmitted-passband tap: spectrum, scope, TX meter ----
    float bb_power = 0.f, bb_peak = 0.f;
    for (const auto& s : burst) {
        const float p = std::norm(s);
        bb_power += p;
        if (p > bb_peak) bb_peak = p;
    }
    if (!burst.empty()) bb_power /= static_cast<float>(burst.size());
    float tx_rms_db  = powerDb(bb_power);
    float tx_peak_db = powerDb(bb_peak);
    if (spectrum_upconv_) {
        spectrum_upconv_->upconvert(burst, spectrum_scratch_);
        float pb_power = 0.f, pb_peak = 0.f;
        for (float v : spectrum_scratch_) {
            pb_power += v * v;
            pb_peak = std::max(pb_peak, std::fabs(v));
        }
        if (!spectrum_scratch_.empty())
            pb_power /= static_cast<float>(spectrum_scratch_.size());
        // The real samples the soundcard gets, in dBFS.
        tx_rms_db  = powerDb(pb_power);
        tx_peak_db = powerDb(pb_peak * pb_peak);
        // Throttle the analyzer feed to one frame every third tick: each push
        // runs an FFT and the waterfall does not need more.
        if ((diag_tick_counter_ % 3) == 0 &&
            spectrum_pushed_tick_ != diag_tick_counter_) {
            spectrum_pushed_tick_ = diag_tick_counter_;
            bridge_.pushSpectrumSamples(spectrum_scratch_.data(),
                                        spectrum_scratch_.size());
            if (spectrum_scratch_.size() >= 8 && (diag_tick_counter_ % 15) == 0) {
                std::vector<float> scope_samples;
                scope_samples.reserve(spectrum_scratch_.size() / 8);
                for (size_t i = 0; i < spectrum_scratch_.size(); i += 8)
                    scope_samples.push_back(spectrum_scratch_[i]);
                bridge_.pushScopeSamples(scope_samples.data(), scope_samples.size());
            }
        }
    }
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.tx_meter.update(tx_rms_db, static_cast<float>(frame_s));
    }
    live_stats_.papr_tx_db   = (bb_power > 1e-20f)
        ? 10.f * std::log10(bb_peak / bb_power) : 0.f;
    live_stats_.tx_peak_dbfs = tx_peak_db;
    live_stats_.tx_clipping  = (tx_peak_db >= -0.1f);

    // ---- 7. Loopback channel ----
    if (modem_->isLoopback() && ecfg_.loopback_snr >= 0.f) {
        applyLoopbackAWGN(burst);
    }

    // ---- 8. Queue ----
    const size_t wrote = modem_->transmit(burst);
    const double expect = static_cast<double>(burst.size()) *
                          static_cast<double>(modem_->txRate()) /
                          static_cast<double>(modem_->ofdmRate());
    if (static_cast<double>(wrote + modem_p_.tx_ramp_samples + 64) < expect) {
        // The pacing only emits a frame the queue has room for, so this is
        // an internal inconsistency, not a symptom of a device that stopped
        // draining: then the queue sits at its lead and the pacing stops
        // emitting before it fills (processTX's drain watchdog reports
        // that). Say so once per configuration.
        if (tx_short_writes_++ == 0) {
            notify(QString("A frame did not fit the transmit queue (%1 of %2 "
                           "samples written) — the on-air signal was cut.")
                       .arg(static_cast<qulonglong>(wrote))
                       .arg(static_cast<qulonglong>(std::llround(expect))));
        }
    }

    // ---- 9. Bookkeeping ----
    if (with_preamble) {
        preamble_sent_ = true;
        tx_frames_since_preamble_ = 0;      // the cadence restarts here
    } else {
        ++tx_frames_since_preamble_;
    }
    {
        std::lock_guard<std::mutex> lk(tx_log_mtx_);
        if (tx_log_.size() >= TX_LOG_SIZE) tx_log_.erase(tx_log_.begin());
        TxFrameRecord rec;
        rec.frame_number = frame_number_;
        rec.preamble     = with_preamble;
        rec.modulation   = mod;
        rec.fec          = fec;
        tx_log_.push_back(rec);
    }
    pending_tx_times_[frame_number_ % PENDING_RING] = std::chrono::steady_clock::now();
    live_stats_.frames_tx++;
    frame_number_++;
    return burst.size();
}

void AudioEngine::applyLoopbackAWGN(ComplexBuf& burst) {
    // Es/N0 as the test gates define it (data-carrier symbol energy over
    // the in-band noise density; see AudioEngineConfig::loopback_snr). The
    // modulator's IFFT is normalised by 1/N and the receiver's FFT is not, so a data
    // carrier arrives at the demodulator with exactly the energy of its
    // (unit-average-energy) constellation point times the TX gain squared,
    // and complex white noise of variance s2 per sample puts N·s2 into every
    // FFT bin. Hence s2 = Es / (N · Es/N0), per sample of the WHOLE burst —
    // preamble, PLS and codeword see the same channel. Each sample is
    // noised once, here; the previous path re-noised whatever the receiver
    // had not drained yet on every tick (3 dB of unearned penalty on any
    // backlog) and measured its "signal power" over samples that already
    // held earlier noise.
    const float esn0 = std::pow(10.f, ecfg_.loopback_snr / 10.f);
    const float g    = std::pow(10.f, tx_gain_db_ / 20.f);
    const float es   = g * g;
    const float N    = static_cast<float>(std::max<size_t>(1, ofdm_p_.fft_size));
    const float var  = es / (N * esn0);
    std::normal_distribution<float> dist(0.f, std::sqrt(0.5f * var));
    for (auto& s : burst) s += ComplexSample(dist(awgn_rng_), dist(awgn_rng_));
}

// =========================================================================
// RX Path
// =========================================================================

void AudioEngine::setAgcLock(bool on) {
    if (!modem_ || on == agc_lock_state_) return;
    modem_->agcLock(on);
    agc_lock_state_ = on;
}

void AudioEngine::recordFrameOutcome(bool ok) {
    fer_display_.push(ok);
    fer_sync_.push(ok);
}

void AudioEngine::updateRxMeasurements(double frame_samples) {
    if (!ofdm_demod_) return;

    // Post-FEC frame-error rate over the recent window; the lifetime
    // counters stay in frames_ok / frames_bad.
    if (!fer_display_.empty()) live_stats_.ber_estimate = fer_display_.fer();

    // SNR / EVM from the demodulator's channel estimate.
    live_stats_.snr_db = ofdm_demod_->snrEstimate();
    float nv = ofdm_demod_->noiseVariance();
    if (nv > 0.f && nv < 100.f) {
        live_stats_.evm_percent = 100.f * std::sqrt(nv);
    }

    // Carrier offset being corrected: the preamble (Moose) derotation plus
    // the residual the phase PLL tracks on top of it when AFC is on. This
    // used to add the integer-CFO diagnostic (never applied) to the PLL's
    // PHASE in radians scaled as if it were a frequency, and left out the
    // preamble derotation that does the correcting, so the readout sat at
    // 0 Hz whatever the offset was.
    live_stats_.integer_cfo_bins = ofdm_demod_->lastIntegerCFO();
    live_stats_.cfo_total_hz = ofdm_demod_->fractionalCFOHz() +
                               ofdm_demod_->trackedFreqHz();
    // Close the SFO loop: drive the RX resampler from the window position
    // error, once per codeword, with gains per OFDM symbol so the loop
    // behaves the same at every FFT size and codeword length (sfo_test.cpp
    // section 6). The new ratio takes effect on the next tick's resample.
    if (sfo_active_) {
        sfo_resampler_.trackWindow(ofdm_demod_->smoothedWindowOffsetSamples(),
                                   frame_samples,
                                   static_cast<double>(ofdm_p_.symbolLength()));
    }

    // The clock offset shown to the user is a RATE: the SFO loop's estimate
    // of it (its integral term) when the loop is running, the demodulator's
    // measured drift otherwise. The pilot-slope window POSITION error goes
    // to ~0 once the loop is locked whatever the real offset is, so it is
    // only the loop's error input above, never the display.
    live_stats_.clock_ppm = sfo_active_
        ? static_cast<float>(sfo_resampler_.rateEstimatePpm())
        : ofdm_demod_->clockRatePpm();
}

void AudioEngine::consumeRx(size_t n) {
    n = std::min(n, rx_accum_.size());
    if (n == 0) return;
    acq_scan_from_ = (acq_scan_from_ > n) ? acq_scan_from_ - n : 0;
    // Keep the most recent samples so a negative timing correction (window
    // too late, move back) can put them back exactly instead of repeating
    // the front sample.
    const size_t H = std::max<size_t>(64, 2 * ofdm_p_.cpLength());
    const size_t take = std::min(n, H);
    rx_hist_.insert(rx_hist_.end(),
                    rx_accum_.begin() + static_cast<ptrdiff_t>(n - take),
                    rx_accum_.begin() + static_cast<ptrdiff_t>(n));
    if (rx_hist_.size() > H) {
        rx_hist_.erase(rx_hist_.begin(),
                       rx_hist_.begin() + static_cast<ptrdiff_t>(rx_hist_.size() - H));
    }
    rx_accum_.erase(rx_accum_.begin(), rx_accum_.begin() + static_cast<ptrdiff_t>(n));
}

void AudioEngine::applyTimingCorrection() {
    if (!timing_track_enabled_ || !ofdm_demod_) return;
    // takeTimingCorrection() consumes the queued correction AND tells the
    // demodulator it was applied (notifyWindowShift), so its pilot memory is
    // rotated into the new timing frame. Positive = advance (drop samples),
    // negative = retard (put consumed samples back).
    const int corr = ofdm_demod_->takeTimingCorrection();
    if (corr > 0) {
        const size_t n = static_cast<size_t>(corr);
        const size_t d = std::min(n, rx_accum_.size());
        consumeRx(d);
        rx_pending_advance_ += n - d;   // dropped as soon as they arrive
    } else if (corr < 0) {
        size_t n = static_cast<size_t>(-corr);
        const size_t cancel = std::min(n, rx_pending_advance_);
        rx_pending_advance_ -= cancel;
        n -= cancel;
        const size_t h = std::min(n, rx_hist_.size());
        rx_accum_.insert(rx_accum_.begin(),
                         rx_hist_.end() - static_cast<ptrdiff_t>(h), rx_hist_.end());
        rx_hist_.resize(rx_hist_.size() - h);
        if (h < n) {
            // Could not move back the whole way: tell the demodulator the
            // part that was not applied, so its bookkeeping matches.
            ofdm_demod_->notifyWindowShift(static_cast<int>(n - h));
        }
    }
}

void AudioEngine::forceResync(const char* why) {
    std::fprintf(stderr, "[engine] re-acquiring: %s\n", why);
    std::fflush(stderr);
    preamble_received_ = false;
    rx_pls_pending_    = false;
    consec_bad_ticks_  = 0;
    rx_accum_.clear();
    rx_hist_.clear();
    rx_pending_advance_ = 0;
    acq_scan_from_ = 0;
    setAgcLock(false);
    resetRxModcodState();
}

void AudioEngine::dropLock(const char* why) {
    std::fprintf(stderr, "[engine] lock dropped: %s — re-acquiring\n", why);
    std::fflush(stderr);
    preamble_received_ = false;
    rx_pls_pending_    = false;
    consec_bad_ticks_  = 0;
    // The buffered samples stay: a preamble that arrived while the frames
    // were failing is in them, and acquire() scans them from the start.
    acq_scan_from_     = 0;
    setAgcLock(false);
    resetRxModcodState();
}

void AudioEngine::feedIdleChannel() {
    if (!ecfg_.loopback_idle_channel || !modem_ || !modem_->isLoopback() ||
        !modem_p_.complex_loopback) {
        rx_idle_started_ = false;
        return;
    }
    const auto t = engineNow();
    if (!rx_idle_started_) {
        rx_idle_started_ = true;
        rx_idle_last_    = t;
        rx_idle_credit_  = 0.0;
        return;
    }
    double dt = std::chrono::duration<double>(t - rx_idle_last_).count();
    rx_idle_last_ = t;
    if (dt < 0.0) dt = 0.0;
    if (dt > 0.25) dt = 0.25;   // a stall must not bank a burst
    rx_idle_credit_ += dt * static_cast<double>(modem_->ofdmRate());
    const size_t n = static_cast<size_t>(rx_idle_credit_);
    if (n == 0) return;
    rx_idle_credit_ -= static_cast<double>(n);

    // The channel while nobody transmits: the loopback noise (as in
    // applyLoopbackAWGN) or silence when the loopback is noiseless.
    ComplexBuf idle(n, ComplexSample(0.f, 0.f));
    if (ecfg_.loopback_snr >= 0.f) {
        const float esn0 = std::pow(10.f, ecfg_.loopback_snr / 10.f);
        const float g    = std::pow(10.f, tx_gain_db_ / 20.f);
        const float N    = static_cast<float>(std::max<size_t>(1, ofdm_p_.fft_size));
        const float var  = g * g / (N * esn0);
        std::normal_distribution<float> dist(0.f, std::sqrt(0.5f * var));
        for (auto& s : idle) s = ComplexSample(dist(awgn_rng_), dist(awgn_rng_));
    }
    modem_->transmit(idle);
}

void AudioEngine::buildBinNoise(float noise_var, size_t n,
                                std::vector<float>& nv) const {
    // Mirrors OFDMDemodulator::buildDataBinNoise(): the preamble-measured
    // per-carrier noise shape (normalised to unit mean over the active
    // carriers, clamped to [0.1, 10]) times the zero-forcing noise
    // enhancement 1/|H(k)|^2 (|H|^2 floored at 1e-3), for the channel
    // estimate of the symbol the demodulator processed last.
    nv.assign(n, noise_var);
    if (!ofdm_demod_ || !ofdm_demod_->perBinLLRWeighting()) return;
    const auto& alloc = ofdm_demod_->allocation();
    const auto& H     = ofdm_demod_->channelEstimate();
    const auto& nb    = ofdm_demod_->noiseVariancePerBin();
    double sum = 0.0;
    size_t cnt = 0;
    for (const auto* idxs : {&alloc.data_indices, &alloc.pilot_indices}) {
        for (size_t k : *idxs) {
            if (k < nb.size() && nb[k] > 0.f) { sum += nb[k]; ++cnt; }
        }
    }
    const float mean = (cnt > 0) ? static_cast<float>(sum / static_cast<double>(cnt)) : 0.f;
    for (size_t i = 0; i < n && i < alloc.data_indices.size(); ++i) {
        const size_t idx = alloc.data_indices[i];
        float shape = 1.f;
        if (mean > 0.f && idx < nb.size() && nb[idx] > 0.f) {
            shape = std::clamp(nb[idx] / mean, 0.1f, 10.f);
        }
        float h2 = (idx < H.size()) ? std::norm(H[idx]) : 1.f;
        if (h2 < 1e-3f) h2 = 1e-3f;
        nv[i] = noise_var * shape / h2;
    }
}

void AudioEngine::demapHierSymbols(const ComplexBuf& data_syms, size_t count,
                                   float noise_var, std::vector<float>* hp_out,
                                   std::vector<float>* lp_out) {
    // The hierarchical mapper takes one noise variance per call, so each
    // carrier is demapped on its own with its own variance: a faded carrier
    // then contributes LLRs as weak as its reliability, as it does on the
    // uniform path. Both branches used to pass one scalar for the whole
    // codeword, handing LDPC over-confident LLRs from every notch.
    count = std::min(count, data_syms.size());
    buildBinNoise(noise_var, count, bin_nv_);
    hier_one_sym_.resize(1);
    for (size_t i = 0; i < count; ++i) {
        hier_one_sym_[0] = data_syms[i];
        if (hp_out) {
            hier_mapper_->demapSoftHP(hier_one_sym_, bin_nv_[i], hier_llr_scratch_);
            hp_out->insert(hp_out->end(), hier_llr_scratch_.begin(),
                           hier_llr_scratch_.end());
        }
        if (lp_out) {
            hier_mapper_->demapSoftLP(hier_one_sym_, bin_nv_[i], hier_llr_scratch_);
            lp_out->insert(lp_out->end(), hier_llr_scratch_.begin(),
                           hier_llr_scratch_.end());
        }
    }
}

bool AudioEngine::acceptFrame(const uint8_t* payload, const RSOuterPlan& plan,
                              ParsedFrame& out) const {
    // The outer decode's own verdict is not the gate: a block whose data
    // bytes are intact passes its CRC even when a codeword's parity bytes
    // were beyond repair, and a block RS could not fix is handed on as
    // received and fails its CRC. RS corrects; the CRC32 accepts.
    std::vector<uint8_t> block(payload, payload + plan.block_bytes);
    if (plan.active()) rsOuterDecode(rs_, plan, block.data());
    if (!FrameParser::parse(block.data(), plan.data_bytes, out)) return false;
    return out.valid && out.crc_ok;
}

void AudioEngine::playMono(const float* pcm, size_t n) {
    if (n == 0 || !playback_rings_[PLAYBACK_CH_LEFT]) return;
    // Bound the monitor's latency (see drainPlayback).
    const size_t queued = playback_rings_[PLAYBACK_CH_LEFT]->available();
    n = (queued >= monitor_backlog_limit_) ? 0
        : std::min(n, monitor_backlog_limit_ - queued);
    if (n == 0) return;
    if (monitor_channels_ == 1) {
        if (playback_rings_[PLAYBACK_CH_LEFT])
            playback_rings_[PLAYBACK_CH_LEFT]->write(pcm, n);
        return;
    }
    for (auto& r : playback_rings_) {
        if (r) r->write(pcm, n);
    }
}

void AudioEngine::deliverFrame(const ParsedFrame& parsed) {
    // Round-trip latency: look up the TX timestamp of the frame actually
    // decoded (keyed by its frame_number).
    auto tx_t = pending_tx_times_[parsed.frame_number % PENDING_RING];
    double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - tx_t).count();
    if (ms > 0 && ms < 2000) {
        live_stats_.rt_latency_ms =
            0.85f * live_stats_.rt_latency_ms + 0.15f * static_cast<float>(ms);
    }

    if (streams_.activeCount() > 0) {
        streams_.onParsedFrame(parsed);
        return;
    }
    // No-stream path: every packet of stream 0, in order.
    if (!opus_dec_) return;
    std::vector<float> pcm_out;
    for (const auto& pkt : parsed.packets) {
        if (pkt.stream_id != 0) continue;
        if (legacy_lost_frac_ >= 1.0) {
            // Conceal the lost audio before the first packet after a loss.
            const size_t k = std::min<size_t>(
                16, static_cast<size_t>(legacy_lost_frac_));
            legacy_lost_frac_ -= static_cast<double>(k);
            for (size_t j = 0; j < k; ++j) {
                pcm_out.clear();
                if (opus_dec_->decodePLC(pcm_out) > 0) playMono(pcm_out.data(), pcm_out.size());
            }
            legacy_lost_frac_ = 0.0;
        }
        pcm_out.clear();
        if (opus_dec_->decode(pkt.data.data(), pkt.data.size(), pcm_out) > 0) {
            playMono(pcm_out.data(), pcm_out.size());
        }
    }
}

void AudioEngine::frameLost(double frame_s) {
    // A lost frame lost a frame period of audio, not one Opus frame: tell
    // the decoders the duration so concealment keeps real time.
    streams_.onFrameLostDuration(frame_s);
    if (streams_.activeCount() == 0 && opus_dec_) {
        const double f_ms = static_cast<double>(opus_dec_->config().frame_ms);
        if (f_ms > 0.0) legacy_lost_frac_ += frame_s * 1000.0 / f_ms;
    }
}

bool AudioEngine::decodeUniform(const ComplexBuf& cw_samples, double frame_s) {
    float noise_var = ofdm_demod_->noiseVariance();
    if (noise_var < 1e-10f) noise_var = 0.01f;

    // The demodulator's own soft path (with its per-carrier weighting) is
    // used when the received constellation is the one it was built with;
    // after a PLS-driven modcod change the equalized symbols are demapped
    // here with the receive chain's mapper and the same weighting, so the
    // demodulator — its channel estimate and its timing — never has to be
    // rebuilt for a new constellation.
    const bool demod_mapper = (rx_mod_ == demod_mod_);
    const bool bicm_id_active = (ecfg_.use_bicm_id && bicm_decoder_ &&
                                 ecfg_.bicm_outer_iter > 1);
    std::vector<float> all_llrs;
    all_llrs.reserve(rx_n_cw_ + rx_sym_len_ * 12);
    ComplexBuf eq_accum;
    eq_accum.reserve(rx_sym_len_ * 2);

    for (size_t base = 0; base + rx_sym_len_ <= cw_samples.size();
         base += rx_sym_len_) {
        ComplexBuf one_sym(
            cw_samples.begin() + static_cast<ptrdiff_t>(base),
            cw_samples.begin() + static_cast<ptrdiff_t>(base + rx_sym_len_));
        // ONE demodulator pass per symbol (a second pass double-advances the
        // CFO derotation NCO and every tracker, #54).
        std::vector<float> llrs;
        ComplexBuf data_syms;
        if (demod_mapper) {
            if (ecfg_.use_dd_chest) {
                ofdm_demod_->demodulateSoftDD(one_sym, llrs, noise_var,
                                              ecfg_.use_pwl_llr, &data_syms);
            } else {
                ofdm_demod_->demodulateSoft(one_sym, llrs, noise_var,
                                            ecfg_.use_pwl_llr, &data_syms);
            }
        } else {
            ofdm_demod_->demodulate(one_sym, data_syms);
            buildBinNoise(noise_var, data_syms.size(), bin_nv_);
            if (ecfg_.use_pwl_llr) rx_mapper_->demapSoftPWL(data_syms, bin_nv_, llrs);
            else                   rx_mapper_->demapSoft   (data_syms, bin_nv_, llrs);
        }
        eq_accum.insert(eq_accum.end(), data_syms.begin(), data_syms.end());
        all_llrs.insert(all_llrs.end(), llrs.begin(), llrs.end());
    }

    // Batched constellation push — one lock per codeword. Only the
    // codeword's own symbols: the data carriers of the last OFDM symbol that
    // the codeword does not fill are empty, and pushing them drew a cluster
    // of noise at the origin under every received constellation.
    eq_accum.resize(std::min(eq_accum.size(),
                             codewordSymbols(rx_n_cw_, rx_n_cw_, rx_mod_)));
    if (!eq_accum.empty()) {
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.constellation.push(eq_accum);
    }

    all_llrs.resize(rx_n_cw_, 0.f);
    std::vector<float> deintlv(rx_n_cw_);
    rx_interleaver_->deinterleave(all_llrs.data(), deintlv.data());

    // Pre-FEC (uncoded) BER: hard-decision the LLRs, count syndrome
    // unsatisfied checks, and approximate BER from the parity-check ratio.
    {
        const auto& H = ldpc_dec_bp_->matrix();
        std::vector<uint8_t> hard((H.n + 7) / 8, 0);
        for (size_t i = 0; i < H.n && i < deintlv.size(); ++i) {
            if (deintlv[i] < 0.f) {
                hard[i >> 3] |= static_cast<uint8_t>(1u << (7 - (i & 7)));
            }
        }
        size_t unsat = 0;
        float avg_deg = 0.f;
        for (size_t c = 0; c < H.m; ++c) {
            uint8_t s = 0;
            for (uint32_t v : H.rows[c]) {
                s ^= (hard[v >> 3] >> (7 - (v & 7))) & 1;
            }
            if (s) ++unsat;
            avg_deg += static_cast<float>(H.rows[c].size());
        }
        avg_deg /= static_cast<float>(std::max<size_t>(1, H.m));
        const float pre_ber = (avg_deg > 0.f && H.m > 0)
            ? static_cast<float>(unsat) / (avg_deg * static_cast<float>(H.m))
            : 0.f;
        live_stats_.pre_fec_ber = 0.9f * live_stats_.pre_fec_ber + 0.1f * pre_ber;
    }

    // Decode and ACCEPT by RS + CRC: the "converged" flag is a
    // decoder diagnostic; a non-converged block very often carries a
    // bit-exact payload (the residual errors sit in the degree-1 parity
    // tail), and gating on it threw good frames away.
    std::vector<uint8_t> info(std::max(rx_k_bytes_, rx_rs_.block_bytes), 0);
    ParsedFrame parsed;
    bool ok = false;
    LDPCDecodeResult res;
    auto bpFallback = [&]() {
        std::fill(info.begin(), info.end(), uint8_t(0));
        res = ldpc_dec_bp_->decodePayload(deintlv.data(), info.data());
        ok  = acceptFrame(info.data(), rx_rs_, parsed);
    };
    if (bicm_id_active) {
        BICMConfig bc = bicm_decoder_->config();
        bc.outer_iterations = std::max<size_t>(1, ecfg_.bicm_outer_iter);
        bicm_decoder_->setConfig(bc);
        res = bicm_decoder_->decodeIterative(eq_accum, noise_var, info.data());
        ok  = acceptFrame(info.data(), rx_rs_, parsed);
        // A SOGRAND inner loop that exhausted its list returns the channel
        // LLRs uncorrected; plain BP on the same LLRs gets its chance.
        if (!ok && bicm_inner_is_orb_) bpFallback();
    } else if (orbgrand_active_ && ldpc_dec_orb_) {
        res = ldpc_dec_orb_->decode(deintlv.data(), info.data());
        ok  = acceptFrame(info.data(), rx_rs_, parsed);
        // GRAND-assisted hybrid (#14): BP retries what ORBGRAND could not.
        if (!ok) bpFallback();
    } else {
        bpFallback();
    }
    res.accepted = ok;

    live_stats_.frames_rx++;
    live_stats_.hier_active = false;
    if (ok) {
        live_stats_.frames_ok++;
        deliverFrame(parsed);
    } else {
        live_stats_.frames_bad++;
        frameLost(frame_s);
    }
    return ok;
}

bool AudioEngine::decodeHierMS(const ComplexBuf& cw_samples, double frame_s) {
    float noise_var = ofdm_demod_->noiseVariance();
    if (noise_var < 1e-10f) noise_var = 0.01f;

    // Geometry from the same helper the TX used: Mid and Side ride
    // HP and LP of the SAME n_sym symbols, so a codeword pair spans
    // ceil(n_sym / Nd) OFDM symbols — not the uniform-constellation count.
    const size_t n_sym = codewordSymbols(rx_n_cw_, rx_n_cw_, rx_mod_);
    std::vector<float> mid_llrs, side_llrs;
    mid_llrs.reserve(rx_n_cw_);
    side_llrs.reserve(rx_n_cw_);
    ComplexBuf eq_accum;
    size_t used = 0;
    for (size_t base = 0; base + rx_sym_len_ <= cw_samples.size();
         base += rx_sym_len_) {
        ComplexBuf one_sym(
            cw_samples.begin() + static_cast<ptrdiff_t>(base),
            cw_samples.begin() + static_cast<ptrdiff_t>(base + rx_sym_len_));
        ComplexBuf data_syms;
        ofdm_demod_->demodulate(one_sym, data_syms);
        eq_accum.insert(eq_accum.end(), data_syms.begin(), data_syms.end());
        const size_t take = std::min(data_syms.size(), n_sym - used);
        if (take > 0) {
            demapHierSymbols(data_syms, take, noise_var, &mid_llrs, &side_llrs);
            used += take;
        }
    }
    eq_accum.resize(std::min(eq_accum.size(), n_sym));   // not the empty tail carriers
    if (!eq_accum.empty()) {
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.constellation.push(eq_accum);
    }
    mid_llrs.resize(rx_n_cw_, 0.f);
    side_llrs.resize(rx_n_cw_, 0.f);

    std::vector<float> mid_deint(rx_n_cw_), side_deint(rx_n_cw_);
    rx_interleaver_->deinterleave(mid_llrs.data(), mid_deint.data());
    rx_interleaver_->deinterleave(side_llrs.data(), side_deint.data());

    const size_t buf = std::max(rx_k_bytes_, rx_rs_.block_bytes);
    std::vector<uint8_t> mid_info(buf, 0), side_info(buf, 0);
    const auto mid_res = ldpc_dec_bp_->decodePayload(mid_deint.data(), mid_info.data());
    LDPCDecodeResult side_res;
    if (side_ldpc_dec_) {
        side_res = side_ldpc_dec_->decodePayload(side_deint.data(), side_info.data());
    }
    ParsedFrame mid_pf, side_pf;
    const bool mid_ok  = acceptFrame(mid_info.data(), rx_rs_, mid_pf);
    const bool side_ok = side_ldpc_dec_ && acceptFrame(side_info.data(), rx_rs_, side_pf);

    live_stats_.frames_rx++;
    // Layer view (graceful degradation): HP = Mid = the mono base layer,
    // LP = Side = the stereo enhancement.
    live_stats_.hier_active     = true;
    if (mid_ok)  ++live_stats_.hp_frames_ok; else ++live_stats_.hp_frames_bad;
    if (side_ok) ++live_stats_.lp_frames_ok; else ++live_stats_.lp_frames_bad;
    live_stats_.hp_avg_llr_mag = mid_res.avg_magnitude;
    live_stats_.lp_avg_llr_mag = side_res.avg_magnitude;
    live_stats_.hp_locked = mid_ok;
    live_stats_.lp_locked = side_ok;

    // The frame counters, the FER and the sync state follow the BASE layer:
    // with Mid decoding the link is up and audio plays (in mono when Side
    // fails, which the layer counters above show).
    if (mid_ok) {
        live_stats_.frames_ok++;
        if (streams_.activeCount() > 0) {
            // Latency from the Mid frame; the coordinator decodes both.
            auto tx_t = pending_tx_times_[mid_pf.frame_number % PENDING_RING];
            const double ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - tx_t).count();
            if (ms > 0 && ms < 2000) {
                live_stats_.rt_latency_ms =
                    0.85f * live_stats_.rt_latency_ms + 0.15f * static_cast<float>(ms);
            }
            streams_.onParsedFrames(mid_pf, side_ok ? &side_pf : nullptr);
        } else {
            deliverFrame(mid_pf);
        }
    } else {
        live_stats_.frames_bad++;
        frameLost(frame_s);
    }
    return mid_ok;
}

bool AudioEngine::decodeHierAsym(const ComplexBuf& cw_samples, double frame_s) {
    float noise_var = ofdm_demod_->noiseVariance();
    if (noise_var < 1e-10f) noise_var = 0.01f;

    // One codeword bit-split across the layers (hierarchical_mod.hpp
    // contract): n_sym = floor(n / (hp + lp)) symbols carry HP bits
    // [0, hp_span) and LP bits [hp_span, hp_span + lp_span). Only those
    // symbols are demapped — the rest of the last OFDM symbol is padding —
    // and the LP LLRs start at bit hp_span exactly.
    const size_t n_sym   = codewordSymbols(rx_n_cw_, rx_n_cw_, rx_mod_);
    const size_t hp_span = n_sym * hier_mapper_->hpBPS();
    const size_t lp_span = n_sym * hier_mapper_->lpBPS();
    std::vector<float> hp_llrs, lp_llrs;
    hp_llrs.reserve(hp_span);
    lp_llrs.reserve(lp_span);
    ComplexBuf eq_accum;
    size_t used = 0;
    for (size_t base = 0; base + rx_sym_len_ <= cw_samples.size();
         base += rx_sym_len_) {
        ComplexBuf one_sym(
            cw_samples.begin() + static_cast<ptrdiff_t>(base),
            cw_samples.begin() + static_cast<ptrdiff_t>(base + rx_sym_len_));
        ComplexBuf data_syms;
        ofdm_demod_->demodulate(one_sym, data_syms);
        eq_accum.insert(eq_accum.end(), data_syms.begin(), data_syms.end());
        const size_t take = std::min(data_syms.size(), n_sym - used);
        if (take > 0) {
            demapHierSymbols(data_syms, take, noise_var, &hp_llrs, &lp_llrs);
            used += take;
        }
    }
    eq_accum.resize(std::min(eq_accum.size(), n_sym));   // not the empty tail carriers
    if (!eq_accum.empty()) {
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.constellation.push(eq_accum);
    }
    hp_llrs.resize(hp_span, 0.f);
    lp_llrs.resize(lp_span, 0.f);
    std::vector<float> all_llrs;
    all_llrs.reserve(rx_n_cw_);
    all_llrs.insert(all_llrs.end(), hp_llrs.begin(), hp_llrs.end());
    all_llrs.insert(all_llrs.end(), lp_llrs.begin(), lp_llrs.end());
    all_llrs.resize(rx_n_cw_, 0.f);   // bits the TX left unmapped: no information

    std::vector<float> deintlv(rx_n_cw_);
    rx_interleaver_->deinterleave(all_llrs.data(), deintlv.data());

    std::vector<uint8_t> info(std::max(rx_k_bytes_, rx_rs_.block_bytes), 0);
    const auto res = ldpc_dec_bp_->decodePayload(deintlv.data(), info.data());
    ParsedFrame parsed;
    // RS is stripped here as on every other branch: the TX wraps
    // every codeword in the outer code before the modulation branch splits.
    const bool ok = acceptFrame(info.data(), rx_rs_, parsed);

    live_stats_.frames_rx++;
    // One codeword carries both layers' bits, so one result describes both.
    live_stats_.hier_active     = true;
    live_stats_.hp_avg_llr_mag  = res.avg_magnitude;
    live_stats_.lp_avg_llr_mag  = res.avg_magnitude;
    live_stats_.hp_locked       = ok;
    live_stats_.lp_locked       = ok;
    if (ok) {
        live_stats_.frames_ok++;
        deliverFrame(parsed);
    } else {
        live_stats_.frames_bad++;
        frameLost(frame_s);
    }
    return ok;
}

void AudioEngine::acquire() {
    const size_t N  = ofdm_p_.fft_size;
    const size_t cp = ofdm_p_.cpLength();
    const size_t sym = ofdm_p_.symbolLength();
    const size_t short_total  = kShortPreambleReps * (N / 4);
    const size_t preamble_len = preambleSamples();
    if (!sync_ || rx_accum_.size() < preamble_len) return;

    auto miss = [&]() {
        live_stats_.sync_state = sync_fsm_.feed(false, 0.0f, 1.0f);
        // Keep one preamble-length of tail: a real preamble can straddle the
        // chunk boundary.
        if (rx_accum_.size() > preamble_len) consumeRx(rx_accum_.size() - preamble_len);
    };

    // Stage 1: the cheap delay-and-correlate on the short training
    // block decides whether a burst is here at all and where its long
    // preamble begins. One complex MAC per sample, and only a periodic
    // signal of exactly the short block's period produces its plateau, so
    // idle noise, data tails and a receiver keyed up before its transmitter
    // never latch a fake lock.
    SyncResult sr;
    long body_guess = -1;
    const char* stage = "short-preamble trigger";
    float stage_metric = 0.f;
    // The plateau metric is the correlation coefficient |P|/sqrt(Ra·Rb),
    // bounded to [0, 1] for any input (so near-silence can no longer read
    // above 1, as the old |P|/R form did). kMinShortPlateau sits above the
    // 0.26-0.27 that the constant pilot comb of ordinary data reaches.
    if (sync_->detectShortPreamble(rx_accum_, sr, kShortPreambleReps) && sr.valid &&
        sr.timing_metric >= kMinShortPlateau) {
        body_guess = sr.timing_offset;
        stage_metric = sr.timing_metric;
    } else {
        // Stage 1b: the Zadoff-Chu matched filter over the positions not
        // scanned yet. The delay-and-correlate plateau is S/(S+N), so its
        // 0.25 threshold needs a per-sample SNR of about -4.8 dB; the matched
        // filter's normalised correlation is about sqrt(S/(S+N)) and reaches
        // much lower. Measured in loopback: the Robust preset (BPSK 1/4, 41
        // of 256 carriers) never acquired at Es/N0 5, 3 or 1 dB on the trigger
        // alone and decoded 24/24 frames at each with this stage. On white
        // noise the normalised correlation obeys |c|^2 * N ~ Exp(1), so the
        // threshold is set for a false alarm probability of 1e-9 per scan of
        // `positions` lags: sqrt(ln(positions / 1e-9) / N), and never below
        // kMinZcMetric, the level ordinary data symbols reach. (At FFT 64
        // the first term is about 0.68, where the trigger above is the more
        // sensitive detector anyway.)
        const size_t first_new = std::min(acq_scan_from_, rx_accum_.size() - N);
        const size_t hi = rx_accum_.size() - N + 1;
        if (hi > first_new) {
            const size_t positions = hi - first_new;
            const double thr = std::max(
                static_cast<double>(kMinZcMetric),
                std::sqrt(std::log(static_cast<double>(positions) * 1e9) /
                          static_cast<double>(N)));
            SyncResult wr;
            const size_t range = (hi - first_new) / 2 + 1;
            const int centre = static_cast<int>(first_new + range - 1);
            if (sync_->fineSync(rx_accum_, centre, wr, range) && wr.valid &&
                static_cast<double>(wr.timing_metric) >= thr) {
                body_guess = wr.timing_offset;
                stage = "matched-filter scan";
                stage_metric = wr.timing_metric;
            }
            acq_scan_from_ = hi;
        }
    }
    if (body_guess < 0) {
        miss();
        return;
    }
    // The whole preamble (plus the refine window) must be buffered before
    // it can be used; until then drop only what lies before it.
    const long margin = static_cast<long>(N / 8);
    if (body_guess - static_cast<long>(cp) + 2 * static_cast<long>(sym) + margin >
        static_cast<long>(rx_accum_.size())) {
        const long pre_start = body_guess - static_cast<long>(cp + short_total) - margin;
        if (pre_start > 0) consumeRx(static_cast<size_t>(pre_start));
        acq_scan_from_ = 0;   // the matched filter must see this preamble again
        return;
    }

    // Stage 2: pin the long-symbol body to the sample with the Zadoff-Chu
    // cross-correlation, in the narrow window around the stage-1 estimate;
    // the wide scan only when that fails (an estimate off by more than N/8,
    // e.g. under heavy multipath).
    SyncResult fr;
    bool found = sync_->fineSync(rx_accum_, static_cast<int>(body_guess), fr) &&
                 fr.valid && fr.timing_metric >= kMinZcMetric;
    if (!found) {
        found = sync_->fineSync(rx_accum_, static_cast<int>(rx_accum_.size() / 2),
                                fr, rx_accum_.size()) &&
                fr.valid && fr.timing_metric >= kMinZcMetric;
    }
    if (!found) { miss(); return; }
    // Open the FFT window half a cyclic prefix BEFORE the correlation peak.
    // The peak is the centre of whatever the channel and the converter
    // filters smeared the symbol over, so a window there puts the
    // precursor half of that response into the previous symbol (measured on
    // the real-IF loop with real, mostly-zero payloads: 256-QAM EVM -26.5 dB
    // at the peak against -68.7 dB cp/2 earlier at FFT 1024). cp/2 early is
    // also the fine-timing loop's set point, so the loop starts at zero
    // error. The preamble is taken at the same offset, so the channel
    // estimate carries the matching phase ramp.
    const long peak_long = static_cast<long>(fr.timing_offset) - static_cast<long>(cp);
    const long backoff = std::min(static_cast<long>(cp / 2), std::max(0L, peak_long));
    const long long_start = peak_long - backoff;
    if (long_start < 0 ||
        static_cast<size_t>(long_start) + 2 * sym > rx_accum_.size()) {
        miss();
        return;
    }

    ComplexBuf long_syms(
        rx_accum_.begin() + long_start,
        rx_accum_.begin() + long_start + static_cast<ptrdiff_t>(2 * sym));
    if (ofdm_demod_->processPreamble(long_syms)) {
        preamble_received_ = true;
        acquisitions_.fetch_add(1, std::memory_order_relaxed);
        // This preamble marks frame 0 of the (re)acquired stream; the
        // per-frame loop counts from here to skip the next periodic
        // preamble at the right cadence.
        rx_frame_count_ = 0;
        rx_pls_pending_ = false;
        // A new lock episode: the PLS state of the previous one says nothing
        // about this signal.
        resetRxModcodState();
        live_stats_.snr_db = ofdm_demod_->snrEstimate();
        live_stats_.sync_state = sync_fsm_.feed(true, 1.0f, 0.0f);
        std::fprintf(stderr,
            "[engine] acquired (%s, metric %.2f, ZC %.2f): preamble SNR %.1f dB, "
            "window %.1f samples into the CP\n",
            stage, static_cast<double>(stage_metric),
            static_cast<double>(fr.timing_metric),
            static_cast<double>(live_stats_.snr_db),
            static_cast<double>(ofdm_demod_->windowDelaySamples()));
        // A new lock episode: the frame-error windows restart.
        fer_display_.reset();
        fer_sync_.reset();
        // The AGC holds its gain for as long as the frame stays acquired:
        // it is level control, not a per-symbol normaliser.
        setAgcLock(true);

        // Channel-response trace: |H(k)| in dB over the active carriers in
        // ascending frequency (-Nyquist .. +Nyquist), run by run.
        const auto& alloc = ofdm_demod_->allocation();
        const auto& H     = ofdm_demod_->channelEstimate();
        std::vector<float> mag_db;
        mag_db.reserve(alloc.dataCount() + alloc.pilotCount());
        std::vector<bool> act(N, false);
        for (size_t k : alloc.data_indices)  if (k < N) act[k] = true;
        for (size_t k : alloc.pilot_indices) if (k < N) act[k] = true;
        auto pushDb = [&](size_t k) {
            if (k < H.size()) {
                const float m = std::abs(H[k]);
                mag_db.push_back(m > 1e-12f ? 20.f * std::log10(m) : -80.f);
            }
        };
        for (size_t k = N / 2; k < N; ++k) if (act[k]) pushDb(k);
        for (size_t k = 0; k < N / 2; ++k) if (act[k]) pushDb(k);
        bridge_.pushChannelResponse(mag_db);
    } else {
        live_stats_.sync_state = sync_fsm_.feed(false, 0.0f, 1.0f);
    }
    // Consume everything up to AND including the preamble, so the payload
    // that follows is front-aligned for the per-frame loop.
    consumeRx(static_cast<size_t>(long_start) + 2 * sym);
}

void AudioEngine::processRX() {
    // Defensive: a config change races with the running timer. Bail until all
    // RX-path components have been re-instantiated by initDSP().
    if (!ofdm_demod_ || !modem_ || !ofdm_mod_ || !rx_interleaver_ ||
        !ldpc_dec_bp_ || !rx_mapper_) return;

    // ---- Device health (hardware mode) ----
    if (hw_audio_ && !hw_audio_->isRunning()) {
        // The system stopped the radio's device (unplugged, audio service
        // restart). Nothing reaches the air or the receiver until it is
        // back; recoverAudioDevicesIfNeeded() reopens it.
        status_.radio_audio_state = 2;
        if (!radio_lost_reported_) {
            radio_lost_reported_ = true;
            notify(QString("The radio audio device stopped (unplugged, or the "
                           "audio service restarted) — nothing is being "
                           "transmitted or received. Retrying every %1 s.")
                       .arg(RECOVERY_TICK_PERIOD *
                            static_cast<int>(ecfg_.process_interval_ms) / 1000));
        }
    }
    if (hw_audio_) {
        // Overrun EVENTS are device callbacks that lost samples (several can
        // fall inside one tick), counted by the device next to the samples.
        // The callback adds the samples first and publishes the event with a
        // release increment; captureOverrunEvents() loads it with acquire, so
        // reading the events first never counts an event whose samples are
        // not in `ov` yet.
        const uint64_t ev = hw_audio_->captureOverrunEvents();
        const uint64_t ov = hw_audio_->captureOverrunFrames();
        if (ov != last_capture_overruns_ || ev != last_capture_overrun_events_) {
            overrun_unreported_samples_ += ov - last_capture_overruns_;
            overrun_unreported_events_  += ev - last_capture_overrun_events_;
            last_capture_overrun_events_ = ev;
            last_capture_overruns_ = ov;
            status_.capture_overruns = ov;
            // Samples were lost from the middle of the capture: every symbol
            // boundary after the hole is shifted by the loss, so the frame
            // alignment is gone. Re-acquire deliberately instead of decoding
            // garbage until the failure counter trips. Without a lock there
            // is nothing to re-acquire from.
            if (preamble_received_) {
                forceResync("capture overrun");
                ++status_.resyncs_forced;
                ++overrun_unreported_resyncs_;
            }
        }
        // Tell the user at most once per OVERRUN_NOTICE_INTERVAL_S, with
        // everything lost since the previous notice. Overruns come in runs
        // on a machine that is already falling behind, and every notice
        // costs the GUI thread a status-bar update, a TX-panel refresh and a
        // link-budget recompute — work it can least afford then. The live
        // count is in EngineStatus::capture_overruns regardless.
        const auto now = std::chrono::steady_clock::now();
        if (overrun_unreported_events_ > 0 &&
            (!overrun_noticed_ ||
             now - last_overrun_notice_ >=
                 std::chrono::duration<double>(OVERRUN_NOTICE_INTERVAL_S))) {
            QString msg = QString("Capture overrun: %1 input samples lost in %2 "
                                  "overrun(s) (the engine fell behind the "
                                  "capture device)")
                              .arg(static_cast<qulonglong>(overrun_unreported_samples_))
                              .arg(static_cast<qulonglong>(overrun_unreported_events_));
            msg += (overrun_unreported_resyncs_ > 0)
                ? QString(" — the receiver restarted acquisition %1 time(s).")
                      .arg(static_cast<qulonglong>(overrun_unreported_resyncs_))
                : QString(".");
            notify(msg);
            overrun_noticed_ = true;
            last_overrun_notice_ = now;
            overrun_unreported_samples_ = 0;
            overrun_unreported_events_  = 0;
            overrun_unreported_resyncs_ = 0;
        }
        const uint64_t ur = hw_audio_->playbackUnderrunFrames();
        if (ur != last_playback_underruns_) {
            last_playback_underruns_ = ur;
            status_.playback_underruns = ur;
        }
    }

    // ---- Input: live capture, or a recorded file replacing it ----
    const size_t want = ofdm_p_.sample_rate / 10;
    ComplexBuf rx_new = modem_->receive(want);
    // IQ playback REPLACES the live input before anything looks at it, so
    // the level meter, the level alarms and a simultaneous IQ recording all
    // describe what the demodulator really processes.
    bool from_file = false;
    if (iq_player_active_.load()) {
        bool ended = false;
        {
            std::lock_guard<std::mutex> lk(io_mtx_);
            if (iq_player_active_.load()) {
                if (iq_player_.atEnd()) {
                    iq_player_active_.store(false);
                    ended = true;
                } else {
                    ComplexBuf playback(want);
                    const size_t got = iq_player_.read(playback.data(), want);
                    playback.resize(got);
                    rx_new.swap(playback);
                    from_file = true;
                }
            }
        }
        if (ended) notify("IQ playback reached the end of the file — back to live input.");
    }
    // The recording already went through a receiver's AGC; the live modem's
    // AGC, still running on the discarded device input, is not in this path.
    // Its gain and ripple are therefore not shown (NaN = "not in the path")
    // while a file plays, and the ripple window restarts whenever the source
    // changes so neither source's gain history is judged against the other's.
    if (from_file != rx_from_file_) {
        rx_from_file_ = from_file;
        agc_history_pos_    = 0;
        agc_history_filled_ = 0;
    }
    if (rx_new.empty()) return;

    // RX level meter
    float rx_power = 0.f;
    for (auto& s : rx_new) rx_power += std::norm(s);
    rx_power /= static_cast<float>(rx_new.size());
    const float rx_rms_db = powerDb(rx_power);
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.rx_meter.update(rx_rms_db, 0.01f);
        state_.agc_gain_db = agcDisplayDb();
    }

    // AGC pumping detector: peak-to-peak gain swing over the last AGC_WINDOW
    // RX calls. Healthy AGC ripple is < 2 dB; > 6 dB usually indicates a
    // feedback loop or chasing burst noise.
    if (rx_from_file_) {
        live_stats_.agc_ripple_db = std::numeric_limits<float>::quiet_NaN();
    } else {
        float g = modem_->agcGainDB();
        agc_history_[agc_history_pos_] = g;
        agc_history_pos_ = (agc_history_pos_ + 1) % AGC_WINDOW;
        if (agc_history_filled_ < AGC_WINDOW) ++agc_history_filled_;
        // Scan only the entries actually written (#51).
        float gmin = agc_history_[0], gmax = agc_history_[0];
        for (size_t i = 1; i < agc_history_filled_; ++i) {
            if (agc_history_[i] < gmin) gmin = agc_history_[i];
            if (agc_history_[i] > gmax) gmax = agc_history_[i];
        }
        live_stats_.agc_ripple_db = gmax - gmin;
    }

    // Record exactly what the demod sees.
    if (iq_recorder_.isOpen()) {
        iq_recorder_.write(rx_new.data(), rx_new.size());
    }

    // Accumulate for symbol-aligned processing. When AFC is on, run the
    // stream through the SFO resampler first so the symbol grid stays
    // aligned despite the TX/RX soundcard clock offset.
    if (sfo_active_) {
        sfo_resampler_.process(rx_new.data(), rx_new.size(), rx_accum_);
    } else {
        rx_accum_.insert(rx_accum_.end(), rx_new.begin(), rx_new.end());
    }
    // A timing advance the buffer could not yet satisfy is applied now.
    if (rx_pending_advance_ > 0) {
        const size_t d = std::min(rx_pending_advance_, rx_accum_.size());
        consumeRx(d);
        rx_pending_advance_ -= d;
    }

    // Hard cap: keep at most ~2 s of samples (a producer outpacing the
    // decode must not grow rx_accum_ without bound).
    const size_t RX_ACCUM_CAP =
        static_cast<size_t>(ofdm_p_.sample_rate ? ofdm_p_.sample_rate : 48000u) * 2;
    if (rx_accum_.size() > RX_ACCUM_CAP) {
        consumeRx(rx_accum_.size() - RX_ACCUM_CAP);
    }

    // Eye-diagram feed, throttled to 1 tick in 5.
    if (ofdm_p_.fft_size > 0 && (diag_tick_counter_ % 5) == 0) {
        std::vector<float> eye_samples;
        eye_samples.reserve(rx_new.size());
        for (auto& s : rx_new) eye_samples.push_back(s.real());
        bridge_.pushEyeSamples(eye_samples, static_cast<int>(ofdm_p_.fft_size));
    }

    if (!preamble_received_) {
        acquire();
        return;  // wait for the preamble before decoding data
    }

    if (rx_sym_len_ == 0) return;
    const auto ok_before  = live_stats_.frames_ok;
    const auto bad_before = live_stats_.frames_bad;
    const size_t preamble_len = preambleSamples();
    const double ofdm_rate = static_cast<double>(modem_->ofdmRate());

    // Each on-wire frame is [preamble (every preamble_interval-th)] + [PLS]
    // + [codeword]. Consume them as a unit so RX stays locked to the TX
    // framing; surplus stays in rx_accum_ for the next tick.
    constexpr size_t MAX_CODEWORDS_PER_TICK = MAX_FRAMES_PER_TICK;
    size_t codewords_this_tick = 0;
    while (codewords_this_tick < MAX_CODEWORDS_PER_TICK) {
        // Codeword geometry of the RECEIVE chain (after any PLS switch).
        const size_t samples_per_cw =
            codewordOfdmSymbols(rx_n_cw_, rx_n_cw_, rx_mod_) * rx_sym_len_;
        if (samples_per_cw == 0) break;

        if (!rx_pls_pending_) {
            // Frame 0's preamble was consumed by acquire().
            const bool skip_preamble = (preamble_interval_ > 0 && rx_frame_count_ > 0 &&
                                        rx_frame_count_ % preamble_interval_ == 0);
            const size_t need = (skip_preamble ? preamble_len : 0)
                              + pls_samples_needed_ + samples_per_cw;
            if (rx_accum_.size() < need) break;
            if (skip_preamble) {
                // Refresh the channel estimate from the retransmitted
                // preamble, then consume it. The lock was never lost, so the
                // demodulator keeps what its loops have learned (PLL
                // frequency, clock rate, fine timing) and re-measures only
                // the channel, noise and window delay.
                const size_t short_total = kShortPreambleReps * (ofdm_p_.fft_size / 4);
                ComplexBuf long_syms(
                    rx_accum_.begin() + static_cast<ptrdiff_t>(short_total),
                    rx_accum_.begin() + static_cast<ptrdiff_t>(preamble_len));
                ofdm_demod_->processPreamble(long_syms, PreambleUse::Refresh);
                consumeRx(preamble_len);
            }
            rx_frame_had_preamble_ = (rx_frame_count_ == 0) || skip_preamble;
            // Strip + decode this frame's PLS (per-frame ModCod signalling).
            // It may switch the receive chain's modcod, so the geometry is
            // recomputed at the top of the loop before the codeword is cut.
            if (!processRXPLS(rx_frame_had_preamble_)) {
                // A disowned modcod announcement: the stream was re-cut (or
                // the lock dropped) and this PLS is read again from the
                // corrected position, so the frame is not counted here.
                if (!preamble_received_) break;
                continue;
            }
            ++rx_frame_count_;
            rx_pls_pending_ = true;
            continue;
        }

        if (rx_accum_.size() < samples_per_cw) break;
        rx_pls_pending_ = false;
        ++codewords_this_tick;

        ComplexBuf cw_samples(
            rx_accum_.begin(),
            rx_accum_.begin() + static_cast<ptrdiff_t>(samples_per_cw));
        consumeRx(samples_per_cw);
        // A frame cut under a modcod announced once and not yet proved is
        // kept until it decodes, so a disowned announcement can be re-cut.
        if (rx_modcod_.onTrial()) rx_trial_cw_ = cw_samples;
        else                      rx_trial_cw_.clear();
        double cw_power = 0.0;
        for (const auto& v : cw_samples) cw_power += std::norm(v);
        if (!cw_samples.empty()) cw_power /= static_cast<double>(cw_samples.size());
        const double frame_s = static_cast<double>(
            (rx_frame_had_preamble_ ? preamble_len : 0) +
            pls_samples_needed_ + samples_per_cw) / ofdm_rate;

        bool ok;
        if (ms_mode_active_ && hier_mapper_ && hier_mapper_->isEnabled()) {
            ok = decodeHierMS(cw_samples, frame_s);
        } else if (hier_mapper_ && hier_mapper_->isEnabled()) {
            ok = decodeHierAsym(cw_samples, frame_s);
        } else {
            ok = decodeUniform(cw_samples, frame_s);
        }

        // Keep the FFT window at the CP centre.
        applyTimingCorrection();

        recordFrameOutcome(ok);
        rx_modcod_.endFrame(ok);
        if (ok) rx_trial_cw_.clear();

        // Signal gone: failed frames far below the power of the accepted
        // ones are not a decoding problem, the transmitter has stopped.
        // Drop the lock now so the next preamble is found at once, not
        // after RESYNC_FAIL_TICKS ticks of noise.
        if (ok) {
            rx_ref_power_ = (rx_ref_power_ <= 0.f)
                ? static_cast<float>(cw_power)
                : 0.9f * rx_ref_power_ + 0.1f * static_cast<float>(cw_power);
            rx_silent_fails_ = 0;
        } else if (rx_ref_power_ > 0.f &&
                   cw_power < static_cast<double>(rx_ref_power_) *
                              std::pow(10.0, SIGNAL_GONE_DB / 10.0)) {
            if (++rx_silent_fails_ >= SIGNAL_GONE_FRAMES) {
                signal_lost_.fetch_add(1, std::memory_order_relaxed);
                dropLock("the signal is gone (3 failed frames far below the "
                         "accepted-frame power)");
                break;
            }
        } else {
            rx_silent_fails_ = 0;
        }
        live_stats_.sync_state = sync_fsm_.feed(ok, 1.0f, fer_sync_.fer());
        monitor_backlog_limit_ = std::min<size_t>(
            PLAYBACK_RING_SIZE,
            static_cast<size_t>((0.15 + 2.0 * frame_s) *
                                static_cast<double>(kAudioSampleRate)));
        updateRxMeasurements(frame_s * ofdm_rate);

        // ---- AMC live loop ----
        // Feed measured SNR into the selector, accept its ModCod
        // recommendation, and write it back into AppState; the PLS carries
        // the change to the receiver. Hierarchy fixes the constellation, so
        // AMC stays out of it.
        if (ecfg_.use_amc) {
            if (hier_mapper_) {
                if (!amc_hier_note_shown_) {
                    amc_hier_note_shown_ = true;
                    notify("Adaptive modulation is paused while hierarchical "
                           "modulation fixes the constellation.");
                }
            } else {
                amc_.reportFrameResult(ok);
                AMCEntry rec = amc_.recommend(live_stats_.snr_db,
                                              ofdm_p_.modulation,
                                              frame_p_.fec_rate);
                if (rec.mod != ofdm_p_.modulation || rec.fec != frame_p_.fec_rate) {
                    {
                        std::lock_guard<std::mutex> lock(state_.mtx);
                        state_.ofdm.modulation = rec.mod;
                        state_.frame.fec_rate  = rec.fec;
                        state_.preset_modified = true;
                    }
                    onConfigChanged();
                }
            }
        }
    }

    // Sustained failure after a prior lock drops the latch so the next tick
    // re-acquires on the next retransmitted preamble.
    const auto ok_d  = live_stats_.frames_ok  - ok_before;
    const auto bad_d = live_stats_.frames_bad - bad_before;
    if (ok_d + bad_d > 0) {
        if (ok_d > 0) {
            consec_bad_ticks_ = 0;
            had_sync_ = true;
        } else if (++consec_bad_ticks_ >= RESYNC_FAIL_TICKS) {
            // Not gated on ever having decoded a frame: a FALSE first lock
            // (noise or a numerically bad trigger that still cleared the
            // correlation threshold) otherwise could never be escaped.
            if (preamble_received_) {
                const std::string why = "no frame accepted for " +
                    std::to_string(RESYNC_FAIL_TICKS) + " ticks";
                dropLock(why.c_str());
            }
        }
    }
}

void AudioEngine::drainPlayback() {
    if (streams_.activeCount() == 0) return;   // the no-stream path plays directly
    if (!playback_rings_[PLAYBACK_CH_LEFT] || !playback_rings_[PLAYBACK_CH_RIGHT]) return;

    constexpr size_t CHUNK = 2048;
    std::array<float, CHUNK> mid_scratch{};
    std::array<float, CHUNK> side_scratch{};
    mix_left_.assign(CHUNK, 0.f);
    mix_right_.assign(CHUNK, 0.f);
    size_t mixed = 0;

    // LP-layer crossfade weight: 1.0 = pure transmitted Side, 0.0 = pure
    // synthesized Side, from the latest LP LDPC confidence; 0 immediately
    // when the LP layer failed.
    float side_alpha = 1.0f;
    if (ms_mode_active_) {
        const float conf = SideReconstructor::confidenceFromLLR(
            live_stats_.lp_avg_llr_mag);
        side_alpha = live_stats_.lp_locked ? conf : 0.0f;
    }

    std::vector<float> synth_side;
    for (size_t id = 0; id < MAX_STREAMS; ++id) {
        const size_t avail = streams_.rxAvailable(id);
        if (avail == 0) continue;
        const size_t got = streams_.pullRX(id, mid_scratch.data(),
                                           std::min<size_t>(CHUNK, avail));
        if (got == 0) continue;

        // Tee: per-stream WAV recorder (Mid PCM — recorders are mono).
        // Guarded against a concurrent start/stopStreamRecording().
        {
            std::lock_guard<std::mutex> lk(io_mtx_);
            if (stream_recorders_[id] && stream_recorders_[id]->f) {
                auto& r = *stream_recorders_[id];
                std::vector<int16_t> i16(got);
                for (size_t k = 0; k < got; ++k) {
                    float v = std::max(-1.f, std::min(1.f, mid_scratch[k]));
                    i16[k] = static_cast<int16_t>(v * 32767.f);
                }
                std::fwrite(i16.data(), sizeof(int16_t), got, r.f);
                r.frames_written += got;
            }
        }

        const bool stereo = ms_mode_active_ && side_recons_[id] &&
                            streams_.streamConfig(id).channels == 2;
        if (!stereo) {
            // Mono stream: centred, the same in both channels.
            for (size_t k = 0; k < got; ++k) {
                mix_left_[k]  += mid_scratch[k];
                mix_right_[k] += mid_scratch[k];
            }
        } else {
            // Transmitted Side, as much as is buffered for this span (the
            // coordinator keeps the Side ring sample-locked to Mid; any
            // shortfall is silence), blended with the synthesized Side by
            // the LP-confidence weight. The reconstructor runs every frame
            // so its IIR state stays warm for when LP drops out.
            std::fill(side_scratch.begin(), side_scratch.begin() +
                      static_cast<ptrdiff_t>(got), 0.f);
            const size_t side_n = std::min(got, streams_.sideRxAvailable(id));
            if (side_n > 0) streams_.pullSideRX(id, side_scratch.data(), side_n);
            side_recons_[id]->process(mid_scratch.data(), got, synth_side);
            if (synth_side.size() < got) synth_side.resize(got, 0.f);
            for (size_t k = 0; k < got; ++k) {
                const float side = side_alpha * side_scratch[k] +
                                   (1.f - side_alpha) * synth_side[k];
                mix_left_[k]  += mid_scratch[k] + side;
                mix_right_[k] += mid_scratch[k] - side;
            }
        }
        mixed = std::max(mixed, got);
    }
    if (mixed == 0) return;
    // The monitor device drains at its own clock. Concealment after an outage
    // fills in audio for air time the device has already played out as
    // silence, so without a bound every outage would add its length to the
    // monitor's latency for the rest of the session. Keep at most two frame
    // periods plus 150 ms queued (a frame's audio arrives as one burst) and
    // drop the rest.
    {
        const size_t queued = playback_rings_[PLAYBACK_CH_LEFT]->available();
        mixed = (queued >= monitor_backlog_limit_) ? 0
              : std::min(mixed, monitor_backlog_limit_ - queued);
        if (mixed == 0) return;
    }
    for (size_t k = 0; k < mixed; ++k) {
        mix_left_[k]  = std::clamp(mix_left_[k],  -1.f, 1.f);
        mix_right_[k] = std::clamp(mix_right_[k], -1.f, 1.f);
    }
    if (monitor_channels_ == 1) {
        // One-channel device: fold the mix, rather than letting the device
        // sum two full-scale channels into one.
        for (size_t k = 0; k < mixed; ++k)
            mix_left_[k] = 0.5f * (mix_left_[k] + mix_right_[k]);
        playback_rings_[PLAYBACK_CH_LEFT]->write(mix_left_.data(), mixed);
        return;
    }
    playback_rings_[PLAYBACK_CH_LEFT]->write(mix_left_.data(), mixed);
    playback_rings_[PLAYBACK_CH_RIGHT]->write(mix_right_.data(), mixed);
}

// =========================================================================
// Per-stream decoded-audio WAV recording
// =========================================================================

namespace {
inline void wavPut32(std::FILE* f, uint32_t x) {
    uint8_t b[4] = { static_cast<uint8_t>(x), static_cast<uint8_t>(x >> 8),
                     static_cast<uint8_t>(x >> 16), static_cast<uint8_t>(x >> 24) };
    std::fwrite(b, 1, 4, f);
}
inline void wavPut16(std::FILE* f, uint16_t x) {
    uint8_t b[2] = { static_cast<uint8_t>(x), static_cast<uint8_t>(x >> 8) };
    std::fwrite(b, 1, 2, f);
}
void writeWavHeader(std::FILE* f, uint32_t sr, uint16_t ch,
                     uint32_t data_bytes) {
    std::fseek(f, 0, SEEK_SET);
    std::fwrite("RIFF", 1, 4, f);
    wavPut32(f, 36 + data_bytes);
    std::fwrite("WAVEfmt ", 1, 8, f);
    wavPut32(f, 16);
    wavPut16(f, 1);              // PCM
    wavPut16(f, ch);
    wavPut32(f, sr);
    wavPut32(f, sr * ch * 2);    // byte rate
    wavPut16(f, static_cast<uint16_t>(ch * 2));   // block align
    wavPut16(f, 16);             // bits/sample
    std::fwrite("data", 1, 4, f);
    wavPut32(f, data_bytes);
}
} // anonymous

bool AudioEngine::startStreamRecording(size_t id, const std::string& path) {
    if (id >= MAX_STREAMS) return false;
    stopStreamRecording(id);
    auto rec = std::make_unique<WavRecorder>();
    rec->f = std::fopen(path.c_str(), "wb");
    if (!rec->f) return false;
    rec->path        = path;
    // Decoded stream PCM is at the fixed audio rate, NOT the RF rate.
    rec->sample_rate = kAudioSampleRate;
    rec->channels    = 1;
    writeWavHeader(rec->f, rec->sample_rate, rec->channels, 0);
    std::lock_guard<std::mutex> lk(io_mtx_);   // engine thread reads this slot
    stream_recorders_[id] = std::move(rec);
    return true;
}

void AudioEngine::stopStreamRecording(size_t id) {
    if (id >= MAX_STREAMS) return;
    std::lock_guard<std::mutex> lk(io_mtx_);
    if (!stream_recorders_[id]) return;
    auto& r = *stream_recorders_[id];
    if (r.f) {
        uint32_t data_bytes = static_cast<uint32_t>(r.frames_written
                                * r.channels * 2);
        writeWavHeader(r.f, r.sample_rate, r.channels, data_bytes);
        std::fclose(r.f);
        r.f = nullptr;
    }
    stream_recorders_[id].reset();
}

bool AudioEngine::isStreamRecording(size_t id) const {
    if (id >= MAX_STREAMS) return false;
    std::lock_guard<std::mutex> lk(io_mtx_);
    return stream_recorders_[id] && stream_recorders_[id]->f;
}

// =========================================================================
// IQ record / playback
// =========================================================================

bool AudioEngine::startIQRecording(const std::string& path) {
    return iq_recorder_.open(path,
        ofdm_p_.sample_rate ? ofdm_p_.sample_rate : 48000u);
}

void AudioEngine::stopIQRecording() {
    iq_recorder_.close();
}

bool AudioEngine::startIQPlayback(const std::string& path) {
    // open() reallocates the sample buffer + resets pos_; the engine thread
    // reads iq_player_ in processRX, so this must be serialized (IQPlayer has
    // no internal locking).
    std::lock_guard<std::mutex> lk(io_mtx_);
    if (!iq_player_.open(path)) return false;
    iq_player_active_.store(true);
    return true;
}

std::vector<uint32_t> AudioEngine::supportedSampleRates() const {
    // The device pair most recently REQUESTED, read under the lock: the GUI
    // calls this right after setEngineConfig(), whose write to the engine's
    // working copy is still queued, so reading that copy (unlocked, as this
    // used to) both raced the engine thread and returned the rates of the
    // devices the user had just left.
    HWAudioConfig sel;
    {
        std::lock_guard<std::mutex> lk(ecfg_mtx_);
        sel.playback_device = ecfg_req_.playback_device;
        sel.capture_device  = ecfg_req_.capture_device;
        sel.playback_raw_id = ecfg_req_.playback_device_id;
        sel.playback_name   = ecfg_req_.playback_device_name;
        sel.capture_raw_id  = ecfg_req_.capture_device_id;
        sel.capture_name    = ecfg_req_.capture_device_name;
    }
    // A fresh local HWAudioDevice, so this never races the engine thread's
    // `hw_audio_` lifecycle. Its enumeration is new, so the devices are
    // looked up by identity there, like start() does.
    HWAudioDevice probe;
    if (!probe.init()) return {};
    return probe.supportedSampleRates(sel);
}

std::vector<AudioDeviceInfo> AudioEngine::enumerateCaptureDevices() const {
    // Fresh probe (see supportedSampleRates rationale).
    HWAudioDevice probe;
    if (!probe.init()) return {};
    return probe.captureDevices();
}

} // namespace gw
