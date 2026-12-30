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
#include "../include/float_env.hpp"
#include "../include/polyphase.hpp"
#include "../include/reed_solomon.hpp"
#include "../include/snr_calculator.hpp"
#include "../include/config_json.hpp"
#include <QCoreApplication>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <system_error>
#include <filesystem>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <thread>
#include <utility>
#include <algorithm>
#include <set>
#include <limits>
#include <map>
#include <string>

namespace gw {

// The AUDIO content rate — Opus codec, test-tone synthesis, decoded-stream
// playback/recording, and mic capture. Fixed at 48 kHz (a rate Opus
// accepts) and deliberately INDEPENDENT of the RF/OFDM sample rate: audio
// rides inside frames as bytes, so the modem's sample rate (96/192 kHz on
// the wideband presets) is free to differ. Coupling the codec to
// the OFDM sample rate made OpusAudioEncoder's ctor throw for every
// non-Opus RF rate — initDSP caught it, left the DSP null, and the engine
// sat idle: the shipped Ultra HD (96 k) and Broadcast (192 k) presets
// bricked the engine on selection.
constexpr uint32_t kAudioSampleRate = 48000;
static_assert(kAudioSampleRate == STREAM_PLAYBACK_RATE,
              "the stream decoders and the monitor must run at one rate");

namespace {

/// Bytes the link adds to every packet: the 2-byte packet header and the
/// CRC-16 after the data (kLinkPacketCrcBytes). The header size is the
/// link layer's packet format (link_modes.hpp, LinkPacketizer).
constexpr size_t kLinkPacketOverheadBytes = 2 + kLinkPacketCrcBytes;

/// Words for a lock loss, for the log line.
const char* lockLossName(CarrierLockLoss l) {
    switch (l) {
        case CarrierLockLoss::SignalGone:  return "signal gone";
        case CarrierLockLoss::SamplesLost: return "samples were lost";
        case CarrierLockLoss::Requested:   return "requested";
        case CarrierLockLoss::DriftLimit:  return "the carrier drifted past the receiver's limit";
        case CarrierLockLoss::StateInvalid: return "a receiver estimate was not a number";
        case CarrierLockLoss::Stalled:     return "samples passed with no frame cut";
        case CarrierLockLoss::PreamblesMissed: return "its preambles were not heard";
        case CarrierLockLoss::None:        break;
    }
    return "no lock yet";
}

float powerDb(float p) { return (p > 1e-20f) ? 10.f * std::log10(p) : -60.f; }

/// Length of an open file, or -1; leaves it at its end. In 64 bits: Windows'
/// `long`, and so std::ftell, stops at 2 GiB.
long long fileBytes(std::FILE* f) {
    if (std::fseek(f, 0, SEEK_END) != 0) return -1;
#ifdef _WIN32
    return _ftelli64(f);
#else
    return static_cast<long long>(ftello(f));
#endif
}

/// What GW_MONITOR_DEVICE asks of the audio monitor, read once: unset or
/// empty = the system default, "none" (any case) = no device, anything else =
/// the playback device of exactly that name.
struct MonitorRequest {
    bool        off = false;
    std::string name;
};
const MonitorRequest& monitorRequest() {
    static const MonitorRequest req = [] {
        MonitorRequest r;
        const char* v = std::getenv("GW_MONITOR_DEVICE");
        if (!v || !*v) return r;
        std::string s = v;
        std::string lower = s;
        for (char& ch : lower) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        if (lower == "none") r.off = true;
        else r.name = s;
        return r;
    }();
    return req;
}

/// True when two passband file paths name the same file by their text
/// (separators and, on Windows, case are ignored). Two empty paths are not
/// "the same file".
bool samePassbandPath(const std::string& a, const std::string& b) {
    if (a.empty() || b.empty()) return false;
    auto norm = [](std::string s) {
        for (char& ch : s) {
            if (ch == '\\') ch = '/';
#ifdef _WIN32
            ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
#endif
        }
        return s;
    };
    return norm(a) == norm(b);
}

// The device pair a configuration selects, by identity (see HWAudioConfig).
constexpr const char* kMonitorConflictNotice =
    "The monitor output is the radio playback device, which the radio audio holds "
    "in exclusive mode; choose another monitor device.";
constexpr const char* kMicConflictNotice =
    "The microphone input is the radio capture device, which the radio audio holds "
    "in exclusive mode; choose another microphone device. Streams using it will "
    "transmit silence.";

// The channel counts are what the radio open will ask for: both from the
// routing settings when both are set (the multi-channel path), else 0 and 0
// (the mono start() path). The exclusive-mode device lists depend on them.
HWAudioConfig deviceSelectionOf(const AudioEngineConfig& c, uint16_t playback_channels = 0,
                                uint16_t capture_channels = 0) {
    HWAudioConfig sel;
    sel.playback_device = c.playback_device;
    sel.capture_device  = c.capture_device;
    sel.playback_raw_id = c.playback_device_id;
    sel.playback_name   = c.playback_device_name;
    sel.capture_raw_id  = c.capture_device_id;
    sel.capture_name    = c.capture_device_name;
    if (playback_channels > 0 && capture_channels > 0) {
        sel.playback_channels = playback_channels;
        sel.capture_channels  = capture_channels;
    }
    return sel;
}

// The device a selection names in `list`: the raw id, then the name, then
// the index; nothing selected (index -1) is the system default. Null when
// nothing matches.
const AudioDeviceInfo* endpointOf(const std::vector<AudioDeviceInfo>& list,
                                  const std::vector<uint8_t>& raw_id, const std::string& name,
                                  int index) {
    if (!raw_id.empty()) {
        for (const auto& d : list)
            if (d.raw_id == raw_id) return &d;
    }
    if (!name.empty()) {
        for (const auto& d : list)
            if (d.name == name) return &d;
        return nullptr;
    }
    if (!raw_id.empty()) return nullptr;
    if (index < 0) {
        for (const auto& d : list)
            if (d.is_default) return &d;
        return nullptr;
    }
    for (const auto& d : list)
        if (d.id == static_cast<uint32_t>(index)) return &d;
    return nullptr;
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
    for (size_t i = 0; i < kMaxCarriers; ++i) carriers_[i].index = i;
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
    built_ofdm_rate_.store(0);
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        asked_modes_ = modesAsked();
    }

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
        // The notices about the configuration itself (decoder request,
        // reserved stream, microphone rate, stereo) are said once per start;
        // a rebuild while running does not say them again (initDSP).
        decoder_note_reported_ = false;
        stream8_reported_      = false;
        mic_rate_reported_     = 0;
        monitor_notice_reported_ = false;
        resample_notice_given_.clear();
        shared_notice_given_.clear();
        stream_notice_given_.clear();
        open_failure_said_.clear();
        open_retry_wait_ = 0;
        rate_below_      = 0;
        rate_below_key_.clear();
        once_.clear();
        tx_floor_said_[0].clear();
        tx_floor_said_[1].clear();
        // A Stop ends the session a reference was measured in: the tone's
        // reading is not kept across a restart (it is not saved either).
        inj_ref_           = InjectionReference{};
        inj_ref_from_tone_ = false;
        inj_ref_route_     = ChannelRoute{};
        tone_ref_key_      = ToneRefKey{};
        hw_open_tries_     = 0;
        hw_open_retry_     = false;
        rate_retry_        = false;
        initDSP();
        timer_ = new QTimer(this);
        timer_->setTimerType(Qt::PreciseTimer);
        connect(timer_, &QTimer::timeout, this, &AudioEngine::processTick);
        // Test seam (enableSimulatedTicks): no timer, the test drives the ticks.
        sim_ticks_ = sim_requested_.load();
        if (sim_ticks_) sim_now_ = std::chrono::steady_clock::now();
        air_clock_at_      = engineNow();
        const uint64_t sim_start = sim_ticks_ ? sim_start_ns_.load() : 0;
        air_clock_unix_ns_ = sim_start != 0 ? sim_start : airClockNowNs();
        if (!sim_ticks_) timer_->start(static_cast<int>(ecfg_.process_interval_ms));
        running_.store(true);
        emit engineStarted();
    });

    thread_.start();
}

void AudioEngine::shutdown() {
    if (!running_.load() && !thread_.isRunning()) return;

    shutdown_requested_.store(true);
    peak_hold_.store(false);   // a held test measurement must not outlive the engine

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

void AudioEngine::refuseLink(const QString& msg) {
    status_.link_refusal = msg.toStdString();
    notify(msg);
}

void AudioEngine::resetCarrierRuntime(Carrier& c) {
    resetCarrierLink(c);
    resetCarrierHandover(c);
    c.tx_credit_samples = 0.0;
    c.tx_pending.clear();
    c.tx_pending_iq.clear();
    c.tx_pending_head = 0;
    c.rx_out.clear();
    c.rx_sample_base = 0;
    c.key_up_pending = true;
}

void AudioEngine::resetCarrierLink(Carrier& c) {
    // What a lock held is free again, also where the converter stays.
    setAgcLock(c, false);
    if (router_ && c.rx_hold_prev) router_->freezeIqBalance(c.index, false);
    c.link.reset();
    c.link_cfg   = CarrierLinkConfig{};
    c.link_ready = false;
    c.plan_modes.clear();
    c.alloc_modes.clear();
    c.rx_acq_seen  = 0;   // a new link counts from zero
    c.rx_gone_seen = 0;
    c.rx_moves_seen    = 0;
    c.rx_followed_seen = 0;
    c.rx_moved         = false;
    c.change_told      = -1;
    c.change_done      = -1;
    c.announced_mode   = -1;
    c.leaving_modes.clear();
    c.lane_grow_s      = 0.0;
    c.rx_rule_acq_seen = 0;
    c.resets_said = 0;
    c.stalls_said = 0;
    c.status_rule.reset();
    c.far_long_events_seen = 0;
    c.sent_log.clear();
    c.sent_first = 1;
    c.sent_next.fill(0);
    c.sent_next_side.fill(0);
    c.own_signal = false;
    c.hold_run_s      = 0.0;
    c.rx_wait_mode    = -1;
    c.far_long_said   = 0;
    c.far_long_at = std::chrono::steady_clock::time_point{};
    c.rx_state_prev = CarrierRxState::Searching;
    c.rx_hold_prev  = false;
    c.frame_number = 0;
    c.tx_mode_refusal_reported = false;
    c.last_frame_s             = 0.0;
    c.tx_frame_fail_reported   = false;
    c.tx_stall_said            = false;
    c.tx_held                  = false;
    c.tx_place_due             = true;
    c.feed                     = TxFeedPlan{};
    c.feed_mode                = -1;
    // Windowed frame-error rates (see FER_DISPLAY_WINDOW).
    c.fer_display.reset();
    c.fer_sync.reset();
    c.sync_fsm.reset();
    c.stats = ModemStats{};
    c.agc_lock_state = false;
    c.tx_queue_peak_bytes.store(0, std::memory_order_relaxed);
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        c.sent_packets[i].store(0, std::memory_order_relaxed);
        c.received_packets[i].store(0, std::memory_order_relaxed);
    }
}

void AudioEngine::initDSP(bool soft) {
    heard_on_.fill(-1);
    {
        const uint64_t seq = status_.notice_seq;
        const std::string last = status_.last_notice;
        // A soft rebuild leaves the device running: what the device layer
        // reports carries on across it.
        const EngineStatus kept = status_;
        status_ = EngineStatus{};
        status_.notice_seq  = seq;
        status_.last_notice = last;
        if (soft) {
            status_.radio_audio_state       = kept.radio_audio_state;
            status_.monitor_state           = kept.monitor_state;
            status_.capture_overruns        = kept.capture_overruns;
            status_.playback_underruns      = kept.playback_underruns;
            status_.resyncs_forced          = kept.resyncs_forced;
            status_.capture_peak_dbfs       = kept.capture_peak_dbfs;
            status_.playback_peak_dbfs      = kept.playback_peak_dbfs;
            status_.capture_clipped_samples = kept.capture_clipped_samples;
            // The last spectrum result (setupCalibration keeps it or drops it).
            status_.calibration.spectrum_checked = kept.calibration.spectrum_checked;
            status_.calibration.spectrum_clear   = kept.calibration.spectrum_clear;
            status_.calibration.spectrum_result  = kept.calibration.spectrum_result;
        }
    }
    // Failure report-once flags are per configuration: after a rebuild the
    // same failure is announced again. The notices that restate a setting
    // (decoder_note_reported_, stream8_reported_, mic_rate_reported_,
    // stereo_mid_reported_) are per start, so a mode edit that rebuilds does
    // not repeat them (startup() clears them).
    tx_skip_reports_             = 0;
    tx_push_refused_reported_    = false;

    dsp_builds_.fetch_add(1, std::memory_order_relaxed);

    // The automatic device rate is settled before anything is built from the
    // rate (the bandwidth rule in syncConfig, the route, the plans, the open).
    // A soft rebuild keeps the rate the device was opened at: the device key
    // proved it unchanged.
    if (!soft && !resolveDeviceRate()) return;

    // Read initial config from AppState (also configures the streams, opens
    // microphone captures and loads file sources).
    syncConfig();
    built_ofdm_rate_.store(c1().ofdm.sample_rate);
    input_seen_ = input_looked_ = {};
    input_silent_said_ = false;

    // False until the device layer is up: an exception before that leaves
    // nothing running (the catch below), after it the router keeps passing
    // the composite.
    bool device_done = false;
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
        // The kept modem says what the device finally is.
        if (soft) modem_p_.loopback = modem_->isLoopback();
        // Two carriers share one real passband: the carriers' own converter
        // channelizers make it and the engine sums it (PassbandRoute::Summed),
        // so the software loopback cannot be the complex one.
        // The passband test seam (a tap or a source file) also takes this
        // route, with one carrier, and so does a carrier whose OFDM rate is
        // not the device rate (the modem route does not convert rates).
        // Channel counts in the routing settings do too: the routing layer
        // lives on the summed route.
        multi_channel_ = routing_snap_.capture_channels > 0 &&
                         routing_snap_.playback_channels > 0;
        cap_ch_ = multi_channel_ ? routing_snap_.capture_channels : uint16_t{1};
        pb_ch_  = multi_channel_ ? routing_snap_.playback_channels : uint16_t{1};
        route_ = (carriers_[1].enabled || !ecfg_.tx_passband_tap_path.empty() ||
                  !ecfg_.rx_passband_source_path.empty() ||
                  c1().ofdm.sample_rate != modem_p_.sample_rate ||
                  routing_snap_.capture_channels > 0 ||
                  routing_snap_.playback_channels > 0)
                     ? PassbandRoute::Summed : PassbandRoute::Modem;
        if (route_ == PassbandRoute::Summed) {
            modem_p_.complex_loopback = false;
            if (modem_p_.loopback) {
                status_.carrier2.note =
                    "With two carriers the software loopback runs through the "
                    "real passband; loopback noise is set by the passband "
                    "channel model.";
            }
        }
        // Enable the raised-cosine TX power ramp so the carrier ramps up at
        // key-on and (via endTransmission()) down at key-off, instead of
        // hard-gating at full amplitude — eliminates on-air splatter for
        // FCC §73.319 mask compliance. ~5 ms at 48 kHz; scale with SR.
        modem_p_.enable_tx_ramp  = true;
        modem_p_.tx_ramp_samples = std::max<uint32_t>(
            64, c1().ofdm.sample_rate / 200);   // ~5 ms
        // On the summed route modem_ only carries raw samples; the
        // channelizers ramp each burst.
        if (route_ == PassbandRoute::Summed) modem_p_.enable_tx_ramp = false;
        // Full build: the modem, the device, the rings, the files, and the
        // router; a soft rebuild keeps them. Then the carriers.
        if (!soft) buildDeviceLayer();
        device_done = true;
        buildCarriers(soft);

        // AGC: gain steps at OFDM symbol boundaries (0 = one symbol at the
        // capture rate), and the loop runs free until a frame is acquired.
        modem_->setAgcBlockSize(modem_p_.agc.block_size);
        modem_->agcLock(false);

        // Display upconverter for the transmit spectrum trace and TX meter,
        // at the OFDM rate the analyzer runs at, with the TX converter filter
        // the real-IF modem uses (in complex loopback the modem has no
        // mixers, so ask for the real-IF plan explicitly).
        spectrum_upconv_.reset();
        {
            const uint32_t fs = c1().ofdm.sample_rate;
            const float fc = modem_p_.center_freq;
            // The band the run list really occupies, relative to the carrier
            // center (it may be one-sided or notched), widened to the
            // configured signal bandwidth.
            const BandEdges edges = occupiedBandEdgesHz(c1().ofdm);
            const float half_sig = 0.5f * modem_p_.signal_bw;
            const float lo_hz = std::min(static_cast<float>(edges.low_hz), -half_sig);
            const float hi_hz = std::max(static_cast<float>(edges.high_hz),  half_sig);
            if (fs > 0 && fc + lo_hz > 0.f &&
                fc + hi_hz < 0.5f * static_cast<float>(fs)) {
                spectrum_upconv_ = std::make_unique<IQUpconverter>(fs, fc);
                ModemConfig real_if = modem_p_;
                real_if.complex_loopback = false;
                const ConverterFilterPlan plan = planConverterFilters(real_if, c1().ofdm);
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
            if (route_ == PassbandRoute::Summed) {
                // The filters of carrier 1's channelizers (0 taps when the
                // link was refused and no plan was made).
                const ChannelFilterPlan& cp = c1().filter_plan;
                status_.tx_lpf_taps     = cp.ok ? cp.tx.length() : 0;
                status_.rx_lpf_taps     = 0;
                status_.lpf_over_budget = cp.ok && cp.over_budget;
                if (c1().rx_plan.ok) noteRxFilter(c1());
            } else {
                const ConverterFilterPlan& fp = modem_->filterPlan();
                status_.tx_lpf_taps     = fp.active ? fp.txTaps() : 0;
                status_.rx_lpf_taps     = fp.active ? fp.rxTaps() : 0;
                status_.lpf_over_budget = fp.active && fp.over_budget;
            }
        }

        opus_enc_.reset(); opus_dec_.reset();

        // PAPR reducer (tone reservation)
        papr_.reset();
        if (ecfg_.papr.enabled && c1().link) {
            papr_ = makePaprFor(c1(), c1().link->tx());
            c1().link->tx().setPAPRReducer(papr_.get());
        }

        // Pilot reference, spectrum-check bands, injection levels.
        setupCalibration(soft);

        if (!soft) {
            for (auto& lane : monitor_) {
                lane = MonitorLane{};
                lane.ring = std::make_unique<RingBuffer>(2 * MONITOR_RING_SIZE);
            }
            // mic_captures_ was populated by syncConfig() above: one capture
            // device per distinct input_device among enabled Microphone streams.
            // (It used to be cleared right here, AFTER syncConfig had opened the
            // devices, which closed every microphone on every rebuild.)

            // Always-on audio monitor: plays decoded RX audio out the system
            // default speakers regardless of whether the modem is in loopback or
            // HW-radio mode, every stream in the middle.
            audio_monitor_.reset();
            const MonitorRequest mon = monitorRequest();
            if (mon.off) {
                // GW_MONITOR_DEVICE=none: no device is opened; the rings and the
                // decoded-audio path run as usual.
                status_.monitor_state = 0;
                once_.release("monitor");
                if (!monitor_notice_reported_) {
                    monitor_notice_reported_ = true;
                    notify("The audio monitor is off (GW_MONITOR_DEVICE=none).");
                }
            } else if (audio_monitor_ = std::make_unique<HWAudioDevice>(); audio_monitor_->init()) {
                HWAudioConfig pc;
                pc.sample_rate     = kAudioSampleRate;  // decoded-audio rate, not RF
                pc.buffer_frames   = 1024;
                pc.playback_device = -1;  // system default
                pc.playback_name   = mon.name;   // empty = the system default
                if (monitorConflictsWithRadio(mon.name)) {
                    // The radio audio still holds this device exclusively.
                    status_.monitor_state = 2;
                    if (once_.say("monitor")) notify(kMonitorConflictNotice);
                    audio_monitor_.reset();
                } else if (audio_monitor_->startMixedPlayback(monitorRings(), pc)) {
                    status_.monitor_state = 1;
                    once_.release("monitor");
                } else {
                    status_.monitor_state = 2;
                    if (!monitor_notice_reported_) {
                        monitor_notice_reported_ = true;
                        notify(mon.name.empty()
                            ? QString("The default playback device could not be opened: "
                                      "decoded audio is being decoded but will not be heard.")
                            : QString("The playback device \"%1\" (GW_MONITOR_DEVICE) could "
                                      "not be opened; decoded audio is being decoded but "
                                      "will not be heard.")
                                  .arg(QString::fromStdString(mon.name)));
                    }
                    audio_monitor_.reset();
                }
            } else {
                std::fprintf(stderr,
                    "[engine] audio_monitor init() failed: no playback device "
                    "available (decoded audio will not be heard).\n");
                std::fflush(stderr);
                audio_monitor_.reset();
                status_.monitor_state = 2;
            }
        }

        // Reset state
        // Frame counters restart at 0 (resetCarrierRuntime): a timestamp stored
        // under the old numbering would be paired with a new frame. The AGC
        // history belongs to the modem that was just destroyed.
        agc_history_.fill(0.f);
        agc_history_pos_    = 0;
        agc_history_filled_ = 0;
        rx_idle_started_    = false;
        {
            std::lock_guard<std::mutex> lk(tx_log_mtx_);
            tx_log_.clear();
        }
        tone_phase_        = 0.f;

        // Size the Opus encoders to the transport (needs the link built above).
        for (auto& c : carriers_) if (c.link) allocateAudio(c);

        // Transmit pacing: start from an empty queue with no accumulated
        // credit.
        pace_started_       = false;
        tx_short_writes_    = 0;
        tx_lead_samples_    = static_cast<size_t>(
            TX_LEAD_SECONDS * static_cast<double>(modem_->txRate()));
        tx_service_s_       = 0.0;
        tx_gap_said_        = false;
        pump_frac_.fill(0.0);
        for (auto& kv : mic_captures_) kv.second.pump_frac = 0.0;
        legacy_pcm_.clear();
        legacy_pump_frac_ = 0.0;
        legacy_dropped_packets_ = 0;
        for (Carrier& c : carriers_) c.lost_audio_s = 0.0;

        live_stats_ = ModemStats{};
        // The link decoder does not measure an uncoded BER: not available.
        live_stats_.pre_fec_ber = std::numeric_limits<float>::quiet_NaN();
        live_stats_.sync_state = c1().sync_fsm.state();

    } catch (const std::exception& e) {
        if (!device_done) {
            // An exception before the device layer stood must not leave the
            // engine transmitting on a half-built chain: drop every link and
            // chain so processTX and processRX stop, and say so.
            for (auto& c : carriers_) {
                c.link.reset();
                c.link_ready = false;
                c.tx_chan.reset();
                c.rx_chan.reset();
                clearFilters(c);
                c.tx_pending.clear();
                c.tx_pending_iq.clear();
                c.tx_pending_head = 0;
                c.rx_out.clear();
                c.key_up_pending = true;
            }
            router_.reset();
            pass_active_ = false;
            device_up_ = false;
            papr_.reset();
            closePassbandFiles();
            notify(QString("DSP init failed: %1. Nothing is transmitted or decoded "
                           "until the configuration is changed.").arg(e.what()));
        } else {
            // After the device layer stood (the spectrum converter, the peak
            // reducer, the rings, the monitor): the carriers go, the router
            // and the transmit tails stay, so the composite keeps passing.
            for (auto& c : carriers_) {
                c.link.reset();
                c.link_ready = false;
                c.tx_chan.reset();
                c.rx_chan.reset();
                clearFilters(c);
                c.rx_out.clear();
                c.key_up_pending = true;
            }
            papr_.reset();
            notify(QString("DSP init failed: %1. Nothing is transmitted or decoded "
                           "until the configuration is changed.").arg(e.what()) +
                   passNote());
        }
    }
}

// The device layer of a full build: the modem, the device and its rings, the
// passband files, and the router. The router does not depend on the carriers:
// the station's composite is passed through whatever they do. True when the
// device runs with channel counts above 0 and the router stands (a later soft
// rebuild may then keep it all).
bool AudioEngine::buildDeviceLayer() {
    device_up_ = false;
    router_carriers_off_.clear();
    closePassbandFiles();
    sum_channel_.reset();
    cap_channel_models_.clear();
    router_.reset();
    routing_cfg_ = RoutingConfig{};
    pass_active_ = false;
    mc_tx_ring_.reset();
    mc_rx_ring_.reset();
    mc_loop_ring_.reset();
    cap_clip_seen_.assign(cap_ch_, 0);
    cap_clip_reported_.assign(cap_ch_, 0);
    cap_clip_clean_.assign(cap_ch_, 0);
    captured_this_tick_ = 0;
    sum_clip_reported_ = false;
    sum_clip_clear_samples_ = 0;
    // The pass-through margin starts again with every device open.
    pass_primed_       = false;
    pass_margin_said_  = false;
    pass_owed_insert_  = 0;
    pass_owed_drop_    = 0;
    pass_gap_said_     = false;
    pass_gaps_.store(0, std::memory_order_relaxed);
    pass_gap_frames_.store(0, std::memory_order_relaxed);
    pass_dropped_.store(0, std::memory_order_relaxed);
    pass_inserted_.store(0, std::memory_order_relaxed);
    pass_margin_now_.store(0, std::memory_order_relaxed);
    pass_margin_frames_ = static_cast<size_t>(std::ceil(
        PASS_MARGIN_SECONDS * static_cast<double>(modem_p_.sample_rate)));
    tx_ring_s_.store(wantedTxRingSeconds(), std::memory_order_relaxed);
    tx_ring_asked_s_ = 0.0;
    modem_ = makeModem();
    if (route_ == PassbandRoute::Modem && modem_p_.loopback &&
        !modem_p_.complex_loopback)
        modem_->setLoopbackChannel(ecfg_.loopback_channel);
    prev_tx_enabled_ = false;

    startHardwareAudio();
    // startHardwareAudio() may have fallen back to loopback: the channel
    // model follows what the modem finally is.
    if (route_ == PassbandRoute::Summed && modem_p_.loopback) {
        LoopbackChannelConfig lcc = ecfg_.loopback_channel;
        if (lcc.sample_rate_hz <= 0.0)
            lcc.sample_rate_hz = static_cast<double>(modem_p_.sample_rate);
        if (multi_channel_) {
            // The software loopback carries whole interleaved frames of
            // the capture channel count; each capture channel has its own
            // channel model, with the noise seed moved by the channel so
            // the channels' noise is independent.
            mc_loop_ring_ = std::make_unique<RingBuffer>(
                static_cast<size_t>(modem_p_.sample_rate * tx_ring_s_.load(std::memory_order_relaxed)) * cap_ch_);
            if (ecfg_.loopback_channel.active()) {
                for (uint16_t ch = 0; ch < cap_ch_; ++ch) {
                    LoopbackChannelConfig m = lcc;
                    m.seed = lcc.seed + ch;
                    cap_channel_models_.push_back(
                        std::make_unique<LoopbackChannel>(m));
                }
            }
        } else if (ecfg_.loopback_channel.active()) {
            sum_channel_ = std::make_unique<LoopbackChannel>(lcc);
        }
    }

    if (route_ != PassbandRoute::Summed) return false;

    // The passband test files. The tap is opened for writing and would
    // truncate the source it is also asked to read.
    if (!ecfg_.tx_passband_tap_path.empty() &&
        samePassbandPath(ecfg_.tx_passband_tap_path, ecfg_.rx_passband_source_path)) {
        notify(QString("The passband tap file and the passband source file are "
                       "the same file (%1); nothing is transmitted, decoded, or "
                       "passed through.")
                   .arg(QString::fromStdString(ecfg_.tx_passband_tap_path)));
        return false;
    }
    if (!ecfg_.tx_passband_tap_path.empty()) {
        tx_tap_ = std::fopen(ecfg_.tx_passband_tap_path.c_str(), "wb");
        if (!tx_tap_) {
            notify(QString("The passband tap file %1 could not be opened for "
                           "writing; nothing is transmitted, decoded, or passed "
                           "through.")
                       .arg(QString::fromStdString(ecfg_.tx_passband_tap_path)));
            return false;
        }
    }
    if (!ecfg_.rx_passband_source_path.empty()) {
        rx_src_ = std::fopen(ecfg_.rx_passband_source_path.c_str(), "rb");
        if (!rx_src_) {
            notify(QString("The passband source file %1 could not be opened; "
                           "nothing is transmitted, decoded, or passed through.")
                       .arg(QString::fromStdString(ecfg_.rx_passband_source_path)));
            closePassbandFiles();
            return false;
        }
    }

    // The router is built with every enabled carrier active, so a later
    // refusal of a carrier does not change it. A routing that is valid only
    // without the carriers runs without them.
    const bool enabled[kMaxCarriers] = {true, carriers_[1].enabled};
    std::string refusal, off;
    std::vector<double> dc_cutoffs;
    for (const Carrier& c : carriers_)
        dc_cutoffs.push_back(
            iqDcCutoffOf(modem_p_.sample_rate, c.plan, c.ofdm, rx_iq(c)));
    routing_cfg_ = plannedRouting(routing_snap_, routes_tx_, routes_rx_, enabled,
                                  modem_p_.sample_rate, dc_cutoffs, refusal, off);
    if (!refusal.empty()) {
        notify(QString::fromStdString(refusal) +
               " Nothing is transmitted, decoded, or passed through.");
        closePassbandFiles();
        routing_cfg_ = RoutingConfig{};
        return false;
    }
    router_      = std::make_unique<Router>(routing_cfg_);
    pass_active_ = !routing_cfg_.pass_through.empty();
    router_carriers_off_ = off;
    rx_gain_db_live_ = modem_p_.rx_gain_db;
    status_.capture_peak_dbfs.assign(cap_ch_, -200.f);
    status_.playback_peak_dbfs.assign(pb_ch_, -200.f);
    if (pass_active_ && modem_p_.loopback &&
        ecfg_.rx_passband_source_path.empty()) {
        notify("A pass-through needs the capture device or a source file; in "
               "software loopback it passes nothing.");
    }
    device_up_ = multi_channel_;
    // Taken from the snapshot the device layer and the router were built
    // from, not from the live state: an edit that lands while the device
    // opens must differ from this key, so the next rebuild sees it. The rate
    // is the one resolveDeviceRate wrote back before the snapshot was read.
    if (device_up_) device_key_ = deviceKeyOfSnapshot();
    return device_up_;
}

// The carriers of a build: their links, the checks that tie them to the
// routing, and (summed route) their converters. A soft build keeps the
// transmit queues: what a carrier made and the mix has not taken goes out.
void AudioEngine::buildCarriers(bool soft) {
    // PAPR tone-reservation carves data-free carriers out of the
    // allocation; the link's modulator and demodulator must agree on that
    // split, so set the fraction on the OFDM params BEFORE building the
    // link. Zero when PAPR-TR is off: no carve, byte-identical allocation.
    c1().ofdm.papr_reserve_fraction =
        ecfg_.papr.enabled ? ecfg_.papr.reserve_fraction : 0.f;

    // The carrier link: framing, FEC, preamble, acquisition, equalization
    // and packet extraction all live in CarrierLink. A configuration it
    // cannot run is refused with one message and the engine then neither
    // transmits nor decodes with it (the carrier's link stays null).
    for (auto& c : carriers_) {
        if (soft) {
            resetCarrierLink(c);
            resetCarrierHandover(c);
            c.tx_credit_samples = 0.0;
            c.rx_out.clear();
            c.key_up_pending = true;
        } else {
            resetCarrierRuntime(c);
        }
    }
    codewords_total_.store(0, std::memory_order_relaxed);
    codewords_ok_.store(0, std::memory_order_relaxed);
    status_.carrier2.enabled = carriers_[1].enabled;
    status_.carrier2.stream_mask = carriers_[1].stream_mask;
    {
        // A fault of carrier 2 leaves it out and carrier 1 runs; a fault that
        // stops carrier 1 by itself leaves both without a link. `second` is
        // why carrier 2 is left out.
        std::string second;
        std::string problem = carriers_[1].enabled ? carriersStartProblem() : carrierOneProblem();
        if (carriers_[1].enabled && !problem.empty()) {
            carriers_[1].refused = true;
            if (carrierOneProblem().empty()) {
                second.swap(problem);
            } else {
                carriers_[1].refused = false;
            }
        }
        // A carrier whose I/Q image has to be held further down than the
        // router's balance estimate reaches at once loses frames until it settles:
        // say so, once per start. Nothing is held back.
        if (problem.empty()) {
            std::vector<CarrierPlan> pl(kMaxCarriers);
            std::vector<int> keys(kMaxCarriers, -1);
            std::vector<size_t> active;
            std::vector<double> inj;
            for (const Carrier& c : carriers_) {
                if (!runs(c)) continue;
                if (c.index >= kMaxCarriers) continue;
                pl[c.index] = judgedPlanOf(c);
                keys[c.index] = rxPairKey(c);
                active.push_back(c.index);
                inj.push_back(injection_pct_[c.index]);
            }
            const std::vector<double> lv = carrierTxLevelsDb(inj);
            std::vector<double> level(kMaxCarriers, 0.0);
            for (size_t k = 0; k < active.size() && k < lv.size(); ++k) level[active[k]] = lv[k];
            const std::vector<std::string> bn = iqBalanceStartNotices(pl, keys, level);
            for (size_t i = 0; i < bn.size(); ++i)
                if (!bn[i].empty() && once_.say("iq-balance:" + bn[i])) notify(QString::fromStdString(bn[i]));
        }
        // A device rate the devices gave by themselves cannot be raised by
        // the carrier: an OFDM rate above it has no converter to run on.
        std::string rate_problem;
        if (problem.empty() && rate_was_automatic_) {
            for (Carrier& c : carriers_) {
                if (!runs(c)) continue;
                if (c.ofdm.sample_rate <= modem_p_.sample_rate) continue;
                const std::string why =
                    "Carrier " + std::to_string(c.index + 1) + "'s OFDM rate of " +
                    std::to_string(c.ofdm.sample_rate) + " Hz is above the device rate of " +
                    std::to_string(modem_p_.sample_rate) + " Hz that the devices give automatically.";
                const std::string fix = " Choose a lower OFDM rate, or set the device rate by hand.";
                if (c.index == 0) {
                    rate_problem = why + " Neither carrier transmits or decodes." + fix;
                    break;
                }
                c.refused = true;
                second = why + fix;
            }
        }
        // A soft rebuild does not reopen the device, but a moved carrier or a
        // changed OFDM rate can need another verdict against the rates the
        // open device really runs at. The read needs no reopen. A full build
        // asks the same: a device kept open for the pass-through (see
        // verifyDeviceRates) has its carriers refused here. A refusal leaves
        // the device and the pass-through running.
        if (hw_audio_ && problem.empty() && rate_problem.empty()) {
            RateCheck chk = deviceRateVerdict();
            if (chk.verdict == RateVerdict::Refuse) {
                std::string m = chk.message;
                // The device is not stopped here, whatever the sentence says
                // of the radio audio.
                const std::string stopped = "The radio audio is not started. ";
                const size_t at = m.find(stopped);
                if (at != std::string::npos) m.erase(at, stopped.size());
                // Carrier 1 alone may pass.
                bool alone = false;
                if (runs(carriers_[1])) {
                    carriers_[1].refused = true;
                    alone = deviceRateVerdict().verdict != RateVerdict::Refuse;
                    carriers_[1].refused = alone;
                }
                if (alone) second = m;
                else rate_problem = m + " Neither carrier transmits or decodes until it is "
                                        "corrected.";
            }
        }
        if (!problem.empty()) {
            refuseLink(QString::fromStdString(problem) +
                   " Neither carrier transmits or decodes until it is "
                   "corrected." + passNote());
            status_.carrier2.note = problem;
        } else if (!rate_problem.empty()) {
            refuseLink(QString::fromStdString(rate_problem) + passNote());
            status_.carrier2.note = rate_problem;
        } else {
            buildCarrierLink(c1());
            if (runs(carriers_[1]) && c1().link) {
                // What stops carrier 2's link does not stop the station.
                const std::string station = status_.link_refusal;
                buildCarrierLink(carriers_[1]);
                if (!carriers_[1].link) {
                    second = status_.link_refusal;
                    status_.link_refusal = station;
                    carriers_[1].refused = true;
                }
            }
            if (!second.empty() && c1().link) {
                status_.carrier2.note = second;
                notify(QString::fromStdString(
                    "Carrier 2 is refused: " + second + " Carrier 2 neither transmits nor decodes "
                    "until this is corrected; carrier 1 runs."));
            }
            findSendProblems();
            // A carrier whose OFDM rate is not the device rate takes the
            // summed route, whose channelizers convert it (or refuse the
            // ratio with one notice). The router does not depend on the
            // carriers: a refusal here leaves the composite passing.
            if (route_ == PassbandRoute::Summed && c1().link) {
                std::string why;
                if (!router_) {
                    // The routing or a passband file was refused in the
                    // device phase, and said there.
                } else if (!router_carriers_off_.empty()) {
                    why = router_carriers_off_ +
                          " Nothing is transmitted or decoded; the pass-through "
                          "keeps running.";
                } else if (const std::string rp = routingCarrierProblem(); !rp.empty()) {
                    why = rp + " Nothing is transmitted or decoded." +
                          passNote().toStdString();
                }
                if (!why.empty()) refuseLink(QString::fromStdString(why));
                if (!router_ || !why.empty() || !buildChannelizers()) {
                    for (auto& c : carriers_) {
                        c.link.reset();
                        c.link_ready = false;
                    }
                } else {
                    for (Carrier& c : carriers_) {
                        c.rx_dc = DCBlocker();
                        c.rx_dc.setCutoff(modem_p_.dc_blocker_cutoff_hz,
                                          static_cast<float>(modem_p_.sample_rate));
                    }
                }
            }
            // Said once while the condition holds: a rebuild of the DSP would
            // repeat it each time.
            const bool two_run = runs(carriers_[1]) && carriers_[1].link &&
                                 c1().link;
            const bool papr_on = two_run && ecfg_.papr.enabled;
            if (papr_on && !carrier1_only_papr_reported_)
                notify("Peak reduction runs on carrier 1 only.");
            carrier1_only_papr_reported_ = papr_on;
        }
    }
    // Each carrier is 6.02 dB (half amplitude) below the one the device
    // would carry alone when two share it, so their sum stays inside full
    // scale at equal levels.
    const bool two = route_ == PassbandRoute::Summed && c1().link &&
                     carriers_[1].link;
    c1().level_db = two ? -6.02f : 0.f;
    carriers_[1].level_db = two ? -6.02f : 0.f;
}

// The soundcard modem the engine keeps for its rings and its loopback. On the
// summed route it converts nothing, but it is built from a tuned center and a
// bandwidth inside the passband; an I/Q carrier has no tuned center (its band
// is around 0 on a channel pair), so the modem gets a stand-in.
// The peak reducer of carrier `c` (tone reservation on its allocation), for
// the transmitter `tx` built from the carrier's configuration.
std::unique_ptr<PAPRReducer> AudioEngine::makePaprFor(const Carrier& c, CarrierTx& tx) const {
    return makePaprReducer(c.ofdm, tx, ecfg_.papr);
}

std::unique_ptr<PAPRReducer> AudioEngine::makePaprReducer(const OFDMParams& ofdm,
                                                          const CarrierTx& tx,
                                                          const PAPRConfig& cfg) {
    const auto& alloc = tx.allocation();
    // Occupied span as 0-based indices (index 0 = lowest FFT slot below DC),
    // from the run list: a one-sided or notched allocation has no guard
    // counts to read.
    const CarrierIndexSpan span = occupiedIndexSpan(ofdm);
    const int half_n = static_cast<int>(ofdm.fft_size / 2);
    auto p = std::make_unique<PAPRReducer>(
        ofdm.fft_size,
        static_cast<size_t>(span.low_index + half_n),
        static_cast<size_t>(span.high_index + 1 + half_n),
        alloc.data_indices,
        alloc.pilot_indices,
        cfg);
    // Operate on the allocation's carved reserved tones (data-free) instead
    // of letting the reducer steal live data carriers.
    p->useReservedTones(alloc.reserved_indices);
    return p;
}

double AudioEngine::txRingSeconds(const CarrierLinkConfig& cfg) {
    return carrierTxRingSeconds(cfg);
}

std::string AudioEngine::txRingProblem(const CarrierLinkConfig& cfg) {
    return carrierTxRingProblem(cfg);
}

double AudioEngine::wantedTxRingSeconds() const {
    double s = std::max(TX_RING_MIN_SECONDS, tx_ring_asked_s_);
    for (const Carrier& c : carriers_) {
        if (c.index != 0 && !c.enabled) continue;
        try {
            const CarrierLinkConfig lc = linkConfigOf(c);
            if (txRingProblem(lc).empty()) s = std::max(s, txRingSeconds(lc));
        } catch (const std::invalid_argument&) {
            // Refused with its reason when the link is built; it sends nothing.
        }
    }
    return s;
}

std::unique_ptr<SoundcardModem> AudioEngine::makeModem() const {
    ModemConfig mc = modem_p_;
    mc.tx_ring_seconds = tx_ring_s_.load(std::memory_order_relaxed);
    if (multi_channel_ && rx_iq(c1())) {
        mc.center_freq = static_cast<float>(mc.sample_rate) / 4.f;
        mc.signal_bw   = static_cast<float>(mc.sample_rate) / 8.f;
    }
    return std::make_unique<SoundcardModem>(mc, c1().ofdm);
}

void AudioEngine::startHardwareAudio() {
    hw_audio_.reset();
    holes_ahead_.clear();
    last_capture_overruns_       = 0;
    last_capture_overrun_events_ = 0;
    last_playback_underruns_     = 0;
    overrun_untold_samples_     = 0;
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
    hw_open_retry_ = false;
    if (!ecfg_.use_hw_audio && !ecfg_.test_open) return;
    if (ecfg_.test_open) {
        // Test seam: the function stands for the device open (nothing is
        // opened, the engine stays in software loopback).
        const uint32_t rate = multi_channel_ ? modem_p_.sample_rate : modem_->txRate();
        hw_cfg_.sample_rate = rate;
        const DeviceStreamPolicy policy = rate_was_automatic_ ? rate_choice_.policy
                                                              : DeviceStreamPolicy::ExclusiveOnly;
        const std::string err = ecfg_.test_open(rate, policy);
        if (err.empty()) {
            hw_open_tries_ = 0;
            once_.release("open-gave-up");
            rate_below_    = 0;
            open_failure_said_.clear();
        } else {
            handleOpenFailure(err, rate);
        }
        return;
    }

    hw_audio_ = std::make_unique<HWAudioDevice>();
    bool hw_ok = false;
    if (ecfg_.test_null_device ? hw_audio_->initNullBackend() : hw_audio_->init()) {
        HWAudioConfig hacfg;
        // The rate is the one resolveDeviceRate() settled (the modem was built
        // at it); a multi-channel open takes it from the configuration.
        hacfg.sample_rate     = multi_channel_ ? modem_p_.sample_rate
                                               : modem_->txRate();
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
        // An explicit rate opens exclusive at exactly that rate or not at all;
        // an automatic rate opens the way the rule chose it (exclusive with
        // the shared fallback, or shared when no rate is common). 512 frames
        // is a lower bound: the period is the device's default if larger.
        hacfg.stream_policy = rate_was_automatic_ ? rate_choice_.policy
                                                  : DeviceStreamPolicy::ExclusiveOnly;
        bool opened = false;
        if (multi_channel_) {
            // Whole interleaved frames: two seconds of capture, and what the
            // longest transmit frame needs. The device is opened with exactly
            // these channel counts or not at all.
            hacfg.capture_channels  = cap_ch_;
            hacfg.playback_channels = pb_ch_;
            mc_tx_ring_ = std::make_unique<RingBuffer>(
                static_cast<size_t>(hacfg.sample_rate * tx_ring_s_.load(std::memory_order_relaxed)) * pb_ch_);
            mc_rx_ring_ = std::make_unique<RingBuffer>(
                static_cast<size_t>(hacfg.sample_rate) * 2u * cap_ch_);
            hw_cfg_ = hacfg;
            opened = hw_audio_->startDuplexChannels(*mc_tx_ring_, *mc_rx_ring_, hacfg);
        } else {
            hw_cfg_ = hacfg;
            opened = hw_audio_->start(modem_->txRing(), modem_->rxRing(), hacfg);
        }
        if (opened) {
            // How the open directions run is said first: a device that fell
            // back to shared mode (exclusive control refused) and is then
            // refused for its rate has to be said to run shared before the
            // refusal, which is about the rate it runs at.
            notifyStreamNotice();
            // A device that opened but runs at another rate, or cannot carry
            // the band at the rate it runs at, is refused here and falls into
            // the same fallback as a device that would not open (the refusal
            // has already been reported).
            hw_ok = verifyDeviceRates();
            if (hw_ok) {
                hw_open_tries_ = 0;
                once_.release("open-gave-up");
                rate_below_    = 0;
                open_failure_said_.clear();
                reroute_seen_  = hw_audio_->rerouteCount();
                releaseAuxDevicesOfRadio();
            }
        } else {
            handleOpenFailure(hw_audio_->lastError(), hacfg.sample_rate);
        }
    } else {
        notify("Hardware audio could not be initialized: running in loopback.");
    }
    if (!hw_ok) {
        // Rebuild the modem in loopback mode. Without this the modem is in
        // HW-audio mode (loopback=false) but no HW reader/writer exists — TX
        // writes vanish into a ring nobody reads and RX gets nothing.
        hw_audio_.reset();
        modem_p_.loopback = true;
        modem_ = makeModem();
    } else {
        // start() zeroed the device's I/O counters before it ran.
        status_.radio_audio_state = 1;
        pass_primed_      = false;
        pass_margin_said_ = false;
    }
}

// What a failed open of the radio device came from, read from the sentence the
// device layer gave. Only a rate or format the driver does not accept is a
// reason to try a lower rate.
AudioEngine::OpenFailure AudioEngine::classifyOpenFailure(const std::string& sentence) {
    const auto has = [&](const char* t) { return sentence.find(t) != std::string::npos; };
    if (has("did not answer")) return OpenFailure::DriverHung;
    if (has("not found") || has("could not be found")) return OpenFailure::Gone;
    if (has("another program")) return OpenFailure::Busy;
    if (has("refused exclusive use") || has("exclusive control is turned off") ||
        has("denied this program exclusive") || has("Advanced properties"))
        return OpenFailure::NotAllowed;
    if (has("does not accept") || has("accepts no sample rate")) return OpenFailure::Format;
    return OpenFailure::Other;
}

std::string AudioEngine::streamNoticeAfterRule(const std::string& notice, bool shared_by_rule) {
    if (!shared_by_rule) return notice;
    // The sentences are whole, each ending in a period and a space.
    std::string out;
    size_t pos = 0;
    while (pos < notice.size()) {
        size_t end = notice.find(". ", pos);
        const size_t next = (end == std::string::npos) ? notice.size() : end + 2;
        std::string sentence = notice.substr(pos, next - pos);
        while (!sentence.empty() && sentence.back() == ' ') sentence.pop_back();
        const bool generic =
            sentence.find(" device runs in shared mode at ") != std::string::npos ||
            sentence.rfind("The engine mixes the signal", 0) == 0 ||
            sentence.rfind("Windows converts the ", 0) == 0;
        if (!generic && !sentence.empty()) {
            if (!out.empty()) out += ' ';
            out += sentence;
        }
        pos = next;
    }
    return out;
}

bool AudioEngine::resolvedAutomaticChoice(DeviceRateChoice& out) const {
    std::lock_guard<std::mutex> lk(choice_mtx_);
    if (!published_choice_set_) return false;
    out = published_choice_;
    return true;
}

// The device selection and the rate policy, as one string: what rate_below_
// and the failure sentence last said belong to.
std::string AudioEngine::selectionKey() const {
    bool automatic = false;
    uint32_t explicit_rate = 0;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        automatic = state_.device_rate_automatic;
        // An explicit rate is the user's own; the automatic one is rewritten
        // by the engine and is not part of the selection.
        if (!automatic) explicit_rate = state_.modem.sample_rate;
    }
    std::string k = automatic ? "A|" : "E" + std::to_string(explicit_rate) + "|";
    k += std::to_string(ecfg_.playback_device) + "|" + ecfg_.playback_device_name + "|";
    k.append(ecfg_.playback_device_id.begin(), ecfg_.playback_device_id.end());
    k += "|" + std::to_string(ecfg_.capture_device) + "|" + ecfg_.capture_device_name + "|";
    k.append(ecfg_.capture_device_id.begin(), ecfg_.capture_device_id.end());
    return k;
}

bool AudioEngine::selectedDevicesListed() const {
    if (ecfg_.test_rate_lists)
        return !ecfg_.test_playback_rates.empty() && !ecfg_.test_capture_rates.empty();
    HWAudioDevice probe;
    std::vector<uint32_t> pb, cap;
    return probe.init() &&
           probe.nativeRates(deviceSelectionOf(ecfg_, hw_cfg_.playback_channels,
                                               hw_cfg_.capture_channels), pb, cap) &&
           !pb.empty() && !cap.empty();
}

// The sentence said once when the radio device still has not opened after the
// retries: which devices, why, and what ends the loopback.
QString AudioEngine::openGiveUpNotice() const {
    std::string names;
    for (const std::string& n : {ecfg_.playback_device_name, ecfg_.capture_device_name}) {
        if (n.empty() || names.find("'" + n + "'") != std::string::npos) continue;
        names += (names.empty() ? "" : " and ") + ("'" + n + "'");
    }
    if (names.empty()) names = "the selected default device";
    const char* reason = "the driver would not open it";
    switch (last_open_failure_) {
        case OpenFailure::Busy:       reason = "it stayed busy"; break;
        case OpenFailure::NotAllowed: reason = "Windows refused exclusive use of it"; break;
        case OpenFailure::DriverHung: reason = "its driver did not answer"; break;
        case OpenFailure::Gone:       reason = "it was listed but would not open"; break;
        default: break;
    }
    return QString::fromStdString(
        "The radio audio device " + names + " did not open in 3 tries: " + reason +
        ". Running in loopback; choose the device again in the device settings or restart "
        "the engine to try again.");
}

// The radio device did not open. Say why once, say what happens next, and
// lower the automatic rate only when the rate was the reason.
void AudioEngine::handleOpenFailure(const std::string& error_in, uint32_t rate) {
    const std::string error = error_in.empty()
        ? ("The audio device could not be opened at " + std::to_string(rate) + " Hz.")
        : error_in;
    const OpenFailure why = classifyOpenFailure(error);
    last_open_failure_ = why;
    const bool news = (error != open_failure_said_);
    open_failure_said_ = error;
    if (why == OpenFailure::Format && rate_was_automatic_ &&
        probeAutomaticRate(nullptr, rate).rate != 0) {
        // The devices list a lower rate than the one that failed: open again at
        // it. The next resolve takes only rates under this one.
        rate_below_     = rate;
        rate_below_key_ = selectionKey();
        notify(QString::fromStdString(error) +
               " The audio is rebuilt at the next lower rate the devices list.");
        requestFullRebuild();
        return;
    }
    // A device that is busy, refuses exclusive control, is gone, or does not
    // answer says nothing about the rate: the rate is not lowered, and a
    // lowered one from an earlier failure is forgotten.
    if (why != OpenFailure::Format) rate_below_ = 0;
    hw_open_retry_  = (why != OpenFailure::Format);
    // A driver that did not answer blocked the engine thread for seconds: it is
    // asked again only after about a minute.
    if (why == OpenFailure::DriverHung) open_retry_wait_ = 19;
    if (!news) return;
    const char* tail = " Running in loopback.";
    switch (why) {
        case OpenFailure::Gone:
            tail = " Running in loopback; the audio is rebuilt when the device is listed "
                   "again. You can also choose another device.";
            break;
        case OpenFailure::Busy:
            tail = " Running in loopback; the audio is tried again three times, then "
                   "choose the device again once that program lets go.";
            break;
        case OpenFailure::Format:
            tail = " Running in loopback; choose another device or rate.";
            break;
        default:
            break;
    }
    notify(QString::fromStdString(error) + tail);
}

DeviceRateChoice AudioEngine::probeAutomaticRate(bool* no_device_layer, uint32_t below) const {
    if (no_device_layer) *no_device_layer = false;
    // The channel counts the open will use come from the routing settings
    // (the engine's snapshot of them is taken after this runs).
    uint16_t pb_channels = 0, cap_channels = 0;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        pb_channels  = state_.routing.playback_channels;
        cap_channels = state_.routing.capture_channels;
    }
    if (!(pb_channels > 0 && cap_channels > 0)) pb_channels = cap_channels = 0;
    if (ecfg_.test_rate_lists) {
        return resolveAutomaticDeviceRate(
            capsFromRateLists(ecfg_.test_playback_rates, ecfg_.test_capture_rates, true),
            pb_channels, cap_channels, below);
    }
    HWAudioDevice probe;
    if (!probe.init()) {
        if (no_device_layer) *no_device_layer = true;
        DeviceRateChoice c;
        c.message = "Hardware audio could not be initialized, so no automatic "
                    "sample rate can be chosen.";
        return c;
    }
    return probe.resolveDeviceRate(deviceSelectionOf(ecfg_, pb_channels, cap_channels), below);
}

bool AudioEngine::resolveDeviceRate() {
    predicted_playback_  = 0;
    predicted_capture_   = 0;
    rate_was_automatic_  = false;
    rate_retry_          = false;
    bool     automatic = false;
    uint32_t stored    = 0;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        automatic = state_.device_rate_automatic;
        stored    = state_.modem.sample_rate;
    }
    // A lowered rate and a failure sentence belong to the devices and the
    // policy they were found with; another selection starts clean. A
    // selection handed in again, even the same device, gives the open its
    // three tries and the give-up notice again.
    {
        const std::string key = selectionKey();
        const uint64_t serial = select_serial_.load();
        if (serial != select_serial_seen_) {
            select_serial_seen_ = serial;
            open_failure_said_.clear();
            open_retry_wait_ = 0;
            hw_open_tries_   = 0;
            once_.release("open-gave-up");
        }
        if (key != rate_below_key_) {
            rate_below_      = 0;
            open_failure_said_.clear();
            open_retry_wait_ = 0;
            hw_open_tries_   = 0;
            once_.release("open-gave-up");
            rate_below_key_  = key;
        }
    }
    // An explicit rate, or the software loopback (no device to ask): the
    // stored rate is the rate.
    if (!automatic || !(ecfg_.use_hw_audio || ecfg_.test_rate_lists)) {
        rate_below_ = 0;
        std::lock_guard<std::mutex> lk(choice_mtx_);
        published_choice_set_ = false;
        return true;
    }

    bool no_device_layer = false;
    const DeviceRateChoice choice = probeAutomaticRate(&no_device_layer, rate_below_);
    // A device layer that cannot start is reported by startHardwareAudio(),
    // which then runs in loopback; there is no rate to choose for it.
    if (no_device_layer) return true;
    rate_was_automatic_ = true;
    rate_choice_        = choice;   // the policy startHardwareAudio() opens with
    {
        std::lock_guard<std::mutex> lk(choice_mtx_);
        published_choice_     = choice;
        published_choice_set_ = true;
    }
    rate_retry_         = (choice.rate == 0);
    if (choice.rate == 0) {
        notify(QString::fromStdString(choice.message) +
               " Nothing is transmitted or decoded until the devices or the "
               "rate are changed.");
        return false;
    }
    if (choice.rate != stored) {
        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            state_.modem.sample_rate = choice.rate;
        }
        notify(QString("The device rate is now %1 Hz (automatic); it was %2 Hz. "
                       "The carriers keep their own OFDM rates and run decimated "
                       "from it.")
                   .arg(choice.rate).arg(stored));
    }
    predicted_playback_ = choice.playback_resampled_from;
    predicted_capture_  = choice.capture_resampled_from;
    // The shared-mode notice (Windows) already ends with the resampling
    // sentence, so that one is not said again on its own.
    const bool resample_in_shared =
        !choice.resample_notice.empty() &&
        choice.shared_notice.find(choice.resample_notice) != std::string::npos;
    if (!choice.resample_notice.empty()) {
        if (choice.resample_notice != resample_notice_given_) {
            resample_notice_given_ = choice.resample_notice;
            if (!resample_in_shared) notify(QString::fromStdString(choice.resample_notice));
        }
    } else {
        resample_notice_given_.clear();
    }
    // Windows: the choice is shared mode and why (the cost is in the text).
    // Said once per distinct text, so a rebuild with the same devices is quiet.
    if (!choice.shared_notice.empty()) {
        if (choice.shared_notice != shared_notice_given_) {
            shared_notice_given_ = choice.shared_notice;
            notify(QString::fromStdString(choice.shared_notice));
        }
    } else {
        shared_notice_given_.clear();
    }
    return true;
}

// After a successful radio open: say how the open directions run when any
// runs shared (the notice is empty for an exclusive open). Said once per
// distinct text; an open with nothing to say forgets the last one, so a
// device that comes back worse than it was is announced again.
void AudioEngine::notifyStreamNotice() {
    if (!hw_audio_) return;
    // Under the rule's own shared choice the rule's notice already said what
    // shared mode costs; the stream notice then adds only what is new.
    const bool shared_by_rule = rate_was_automatic_ &&
                                rate_choice_.policy == DeviceStreamPolicy::SharedOnly &&
                                !shared_notice_given_.empty();
    const std::string n = streamNoticeAfterRule(hw_audio_->streamNotice(), shared_by_rule);
    if (n.empty()) {
        stream_notice_given_.clear();
        return;
    }
    if (n != stream_notice_given_) {
        stream_notice_given_ = n;
        notify(QString::fromStdString(n));
    }
}

// True when `info` (a device of the radio's own enumeration) is the endpoint
// the radio path holds in exclusive mode in that direction.
bool AudioEngine::radioHoldsExclusive(bool playback, const AudioDeviceInfo* info) const {
    if (!hw_audio_ || !info || !hw_audio_->isRunning()) return false;
    const HWAudioRates r = hw_audio_->actualRates();
    if ((playback ? r.playback_mode : r.capture_mode) != DeviceStreamMode::Exclusive)
        return false;
    const AudioDeviceInfo* radio =
        playback ? endpointOf(hw_audio_->playbackDevices(), hw_cfg_.playback_raw_id,
                              hw_cfg_.playback_name, hw_cfg_.playback_device)
                 : endpointOf(hw_audio_->captureDevices(), hw_cfg_.capture_raw_id,
                              hw_cfg_.capture_name, hw_cfg_.capture_device);
    return radio && !radio->raw_id.empty() && radio->raw_id == info->raw_id;
}

bool AudioEngine::monitorConflictsWithRadio(const std::string& monitor_name) const {
    if (!hw_audio_) return false;
    return radioHoldsExclusive(
        true, endpointOf(hw_audio_->playbackDevices(), {}, monitor_name, -1));
}

bool AudioEngine::micConflictsWithRadio(const std::string& name, int index) const {
    if (!hw_audio_) return false;
    return radioHoldsExclusive(false, endpointOf(hw_audio_->captureDevices(), {}, name, index));
}

// The monitor and the microphones are shared-mode streams. The radio audio
// opens after them; when it holds their endpoint exclusively, Windows would
// have cut them off, so they are closed here and the reason is said.
void AudioEngine::releaseAuxDevicesOfRadio() {
    if (!hw_audio_) return;
    if (audio_monitor_ && monitorConflictsWithRadio(monitorRequest().name)) {
        audio_monitor_->stop();
        audio_monitor_.reset();
        status_.monitor_state = 2;
        if (once_.say("monitor")) notify(kMonitorConflictNotice);
    }
    for (auto it = mic_captures_.begin(); it != mic_captures_.end();) {
        if (it->second.dev &&
            micConflictsWithRadio(it->second.cfg.capture_name, it->second.cfg.capture_device)) {
            it->second.dev->stop();
            if (once_.say("mic:" + it->first)) notify(kMicConflictNotice);
            it = mic_captures_.erase(it);
        } else {
            ++it;
        }
    }
}

// Read the rates the open radio device really runs at and decide whether the
// configured band fits. Refuse stops the device (the caller falls back to
// loopback, as for a device that would not open); Resampled is reported and
// the engine keeps running.
RateCheck AudioEngine::deviceRateVerdict() {
    const HWAudioRates r = hw_audio_->actualRates();
    const double bw = std::max(static_cast<double>(modem_p_.signal_bw),
                               static_cast<double>(c1().ofdm.occupiedBandwidthHz()));
    // An I/Q carrier's band is around 0 on its channel pair, not at a tuned
    // center; the rate is what the check is about, so it gets a center the
    // band fits around.
    const double fs_dev = static_cast<double>(modem_p_.sample_rate);
    RateCheck chk = checkDeviceRates(
        r, (multi_channel_ && rx_iq(c1())) ? fs_dev / 4.0
                                           : static_cast<double>(modem_p_.center_freq), bw,
        predicted_playback_, predicted_capture_);
    // With a second carrier the band it occupies has to fit the device too;
    // the worse verdict of the two decides.
    if (runs(carriers_[1])) {
        const RateCheck chk2 = checkDeviceRates(
            r, (multi_channel_ && rx_iq(carriers_[1])) ? fs_dev / 4.0 : carriers_[1].center_hz,
            static_cast<double>(carriers_[1].ofdm.occupiedBandwidthHz()),
            predicted_playback_, predicted_capture_);
        if (chk2.verdict != RateVerdict::Ok &&
            (chk.verdict == RateVerdict::Ok ||
             (chk2.verdict == RateVerdict::Refuse &&
              chk.verdict != RateVerdict::Refuse)))
            chk = chk2;
    }
    return chk;
}

bool AudioEngine::verifyDeviceRates() {
    if (!hw_audio_) return false;
    RateCheck chk = deviceRateVerdict();
    // A verdict that is carrier 2's alone leaves the device to carrier 1;
    // buildCarriers asks again and refuses carrier 2.
    if (chk.verdict == RateVerdict::Refuse && runs(carriers_[1])) {
        carriers_[1].refused = true;
        const RateCheck alone = deviceRateVerdict();
        if (alone.verdict != RateVerdict::Refuse) chk = alone;
        carriers_[1].refused = false;
    }
    if (chk.verdict == RateVerdict::Ok) return true;
    const bool kept_for_pass = chk.verdict == RateVerdict::Refuse && multi_channel_ &&
                               !routing_snap_.pass_through.empty();
    if (!kept_for_pass && !rate_refusal_reported_) {
        rate_refusal_reported_ = true;
        notify(QString::fromStdString(chk.message));
    }
    if (chk.verdict == RateVerdict::Refuse) {
        // The verdict judges the carriers' bands, not the device: with a
        // pass-through the device stays open and passes the composite, and
        // buildCarriers refuses the carriers with this sentence (it asks the
        // same question). Without one nothing would use the open device.
        if (multi_channel_ && !routing_snap_.pass_through.empty()) {
            return true;
        }
        hw_audio_->stop();
        return false;
    }
    return true;
}

// A frame's average length in seconds, with its share of the preambles, and the
// packet bytes it carries on average (on the stream air interface a superframe's
// bytes over its 64 frames, rounded down).
static double averageFrameSeconds(const CarrierLinkConfig& cfg) {
    return (static_cast<double>(carrierFrameSamples(cfg)) + carrierPreambleSamplesPerFrame(cfg)) /
           static_cast<double>(cfg.ofdm.sample_rate);
}

// The carrier as a receiver reckons with it: it cannot know which preambles the
// station sends, so what it waits for and buffers covers the full cadence.
static CarrierLinkConfig asReceived(CarrierLinkConfig cfg) {
    cfg.air.preambles = AirPreambles::Cadence;
    return cfg;
}

static size_t averageFramePayload(const CarrierLinkConfig& cfg, uint8_t mode) {
    return static_cast<size_t>(carrierNetBitrate(cfg, mode) / 8.0 * averageFrameSeconds(cfg) + 1e-6);
}

int AudioEngine::highestModulationBits(const Carrier& c) const {
    // The densest constellation the carrier can use: its configured one.
    const int mode = linkModeOf(c.ofdm, c.frame);
    return bitsPerSymbol(mode < 0 ? c.ofdm.modulation : linkMode(static_cast<uint8_t>(mode))->mod);
}

void AudioEngine::buildCarrierLink(Carrier& c) {
    c.plan_modes.clear();
    c.link_ready = false;
    preamble_syms_[c.index].store(0, std::memory_order_relaxed);
    const bool first = (c.index == 0);   // decoder note and status are carrier 1's
    if (first) {
        status_.orbgrand_requested = ecfg_.use_orbgrand;
        status_.orbgrand_active    = false;
    }

    // The inner decoder and the iterative demapper of the earlier engine are
    // not options of the link layer: its decoder is fixed. Say so once when
    // one of them was asked for (EngineStatus::decoder_note).
    const bool decoder_requested =
        ecfg_.use_orbgrand || ecfg_.use_bicm_id || ecfg_.use_dd_chest;
    if (first && !decoder_requested) decoder_note_reported_ = false;
    if (first && decoder_requested) {
        const QString note =
            "ORBGRAND, iterative demapping, and decision-directed channel "
            "estimation are not available on this air interface yet: the link layer "
            "always decodes with its layered min-sum decoder and estimates "
            "the channel from the preamble and pilots.";
        status_.decoder_note = note.toStdString();   // every build: the status was reset
        if (!decoder_note_reported_) {
            decoder_note_reported_ = true;
            notify(note);
        }
    }

    const auto pairName = [](Modulation m, FECRate r) {
        return QString("%1 %2").arg(QString::fromUtf8(modulationName(m)),
                                    QString::fromUtf8(fecRateName(r)));
    };

    // The mode the transmitter will use is the configured pair. A pair the
    // mode table does not have is refused, never replaced.
    const int base = linkModeOf(c.ofdm, c.frame);
    if (base < 0) {
        refuseLink(QString("%1 is not a mode of this air interface; choose another "
                       "modulation and code rate (for example QPSK 1/2). "
                       "Nothing is transmitted or decoded until then.")
                   .arg(pairName(c.ofdm.modulation, c.frame.fec_rate)));
        return;
    }
    // One preamble serves every mode, and it comes from the modes the
    // carrier declares (its configured mode), never from the mode sent now: two
    // ends that declare the same modes build the same preamble.
    CarrierLinkConfig lc;
    try {
        lc = linkConfigOf(c);
        const std::string queue = txRingProblem(lc);
        if (!queue.empty()) throw std::invalid_argument(queue);
    } catch (const std::invalid_argument& e) {
        refuseLink(QString::fromStdString(e.what()) +
               " Nothing is transmitted or decoded until it is corrected.");
        return;
    }
    lc.tx_mode = static_cast<uint8_t>(base);
    // The preamble cadence is a time (1 s, from makeCarrierLinkConfig above),
    // the same as the command-line tools use, so an engine carrier and a tool
    // at the same -m/-f/-F/-s/-c decode each other. FrameParams::preamble_interval
    // is not read here.
    lc.use_mmse      = ecfg_.use_mmse;
    lc.afc            = modem_p_.enable_afc;
    lc.phase_tracker  = modem_p_.enable_afc;   // the tracker ran with AFC only
    lc.fine_timing    = true;
    // The receiver searches as far either side as the band plan asks for (the
    // converter's wide filter is built for the same range). A carrier without
    // a plan has the fine estimator's own pull-in only, range 0 here.
    lc.cfo_acquisition_range_hz = c.plan.has_value() ? c.plan->cfo_acquisition_range_hz : 0.0;
    if (ecfg_.test_preambles_only) lc.search_without_preamble = false;

    const std::string why = validateCarrierLinkConfig(lc);
    if (!why.empty()) {
        refuseLink(QString::fromStdString(why));
        return;
    }
    if (isLayered(base)) {
        const CarrierLayeredVoice voice = carrierLayeredVoice(lc, static_cast<uint8_t>(base));
        if (voice.fit != CarrierVoiceFit::Fits) {
            refuseLink(QString::fromStdString(voice.why) + " Nothing is transmitted or decoded until it is corrected.");
            return;
        }
    }
    try {
        c.link = std::make_unique<CarrierLink>(lc);
    } catch (const std::exception& e) {
        refuseLink(QString("The carrier link could not be built: %1").arg(e.what()));
        return;
    }
    c.link_cfg = lc;
    if (!passPaced() && txRingSeconds(lc) > tx_ring_s_.load(std::memory_order_relaxed)) {
        // A rebuild that kept the device layer: its ring is too short for this
        // frame, which would wait for room for ever. With a pass-through no
        // frame waits for room (the converter holds it, processTX), and the
        // composite would stop for nothing.
        tx_ring_asked_s_ = txRingSeconds(lc);
        requestFullRebuild();
    }
    preamble_syms_[c.index].store(static_cast<uint8_t>(lc.air.preamble_long_syms),
                                  std::memory_order_relaxed);
    c.plan_modes = {static_cast<uint8_t>(base)};
    c.status_rule.emplace(static_cast<double>(carrierFrameSamples(c.link_cfg)) /
                          static_cast<double>(c.link_cfg.ofdm.sample_rate));
    if (ecfg_.test_rx_unscreened) c.link->rx().setGuardsForTest(false, true);
    c.link_ready = true;
    c.service_seen = UINT64_MAX;   // what was heard before goes from the screen
    streams_.newLink(streamsHeardOn(c));   // a new receiver numbers its pairs from the start

    if (first) describeTxChain(lc);
}

// What the transmit chain is, for the status readouts (carrier 1's).
void AudioEngine::describeTxChain(const CarrierLinkConfig& lc) {
    const size_t container_bytes =
        static_cast<size_t>(airModeInfo(linkModeOfLayer(lc.tx_mode, 0)).B_full) + kLinkContainerOverhead;
    const LinkMode* lm = linkMode(linkModeOfLayer(lc.tx_mode, 0));   // of two layers, the strong one
    status_.frame_payload_bytes = averageFramePayload(lc, lc.tx_mode);
    status_.rs_codewords    = 0;
    status_.rs_parity_bytes = 0;
    status_.ldpc_payload_bytes = container_bytes;
    if (lm && lm->rs_outer) {
        for (size_t cw = 1; cw <= 2; ++cw) {
            const RSOuterPlan p = planRSOuter(container_bytes + 16 * cw, true);
            if (p.codewords == cw && p.data_bytes == container_bytes) {
                status_.rs_codewords       = cw;
                status_.rs_parity_bytes    = 16 * cw;
                status_.ldpc_payload_bytes = container_bytes + 16 * cw;
                break;
            }
        }
    }
}

// The plan validateCarriers() wants for one carrier, from the engine's own
// snapshot (carrierPlanOf in config_json.hpp reads AppState without the
// bandwidth the engine applies in syncConfig). The acquisition range is the
// receiver's real pull-in, the Moose range fs / (2 * symbol length).
CarrierPlan AudioEngine::enginePlanOf(const Carrier& c) const {
    CarrierPlan p = enginePlanBase(c);
    // Carrier 1's transmit filter may have its length set by hand; the plan
    // judges the neighbor's image from the filter that will be built (the
    // length buildChannelizers passes in the filter request).
    if (c.index == 0) p.forced_tx_taps = modem_p_.tx_lpf_taps;
    return p;
}

CarrierPlan AudioEngine::enginePlanBase(const Carrier& c) const {
    std::vector<int> modes;
    modeSetOf(c, modes);
    if (!c.plan.has_value()) {
        // The same function the configuration checks use, so a rate the
        // converter cannot reach is refused at the start check with the same
        // sentence, not at converter build.
        CarrierModeSet set;
        set.modes = modes;
        return unplannedCarrierPlan(modem_p_.sample_rate, c.center_hz, c.ofdm, set, c.index);
    }
    // The planner is told the modes the carrier can run: it holds the
    // receive filter to the rejection the highest of them needs.
    CarrierSpec spec = *c.plan;
    spec.modes = modes;
    // The receiver's real pull-in, read from the plan's own numerology
    // (which is the carrier's: the loader and the GUI set the carrier's
    // numerology from its plan).
    return withReceiverPullIn(limitOfdmRate(derivePlan(modem_p_.sample_rate, spec),
                                              c.index));
}

void AudioEngine::modeSetOf(const Carrier& c, std::vector<int>& modes) const {
    modes.clear();
    const int base = linkModeOf(c.ofdm, c.frame);
    if (base >= 0) modes.push_back(base);
    if (base < 0) return;
    for (int m : c.leaving_modes)
        if (std::find(modes.begin(), modes.end(), m) == modes.end()) modes.push_back(m);
}

std::string AudioEngine::judgePlans(std::vector<CarrierPlan>& by_index) const {
    std::vector<CarrierPlan> plans;
    std::vector<int> keys;
    std::vector<size_t> who;
    std::vector<double> inj;
    for (const Carrier& c : carriers_) {
        if (!runs(c)) continue;
        plans.push_back(enginePlanOf(c));
        keys.push_back(rxPairKey(c));
        who.push_back(c.index);
        inj.push_back(injection_pct_[c.index]);
    }
    // A numerology the link layer cannot be built on is refused first, as the
    // configuration check (carriersProblem) refuses it.
    std::string why;
    for (const CarrierPlan& p : plans) {
        if (!p.ok) continue;
        why = carrierLinkProblem(p.ofdm);
        if (!why.empty()) break;
    }
    if (why.empty()) why = validateCarriersCapped(plans, keys, carrierTxLevelsDb(inj));
    by_index.assign(kMaxCarriers, CarrierPlan{});
    for (size_t i = 0; i < plans.size(); ++i) by_index[who[i]] = std::move(plans[i]);
    return why;
}

double AudioEngine::iqBalanceReachedDb(double seconds) { return gw::iqBalanceReachedDb(seconds); }

double AudioEngine::iqBalanceSettleSeconds(double required_db) { return gw::iqBalanceSettleSeconds(required_db); }

std::vector<std::string> AudioEngine::iqBalanceStartNotices(const std::vector<CarrierPlan>& plans,
                                                            const std::vector<int>& pair,
                                                            const std::vector<double>& level_db) {
    return gw::iqBalanceStartNotices(plans, pair, level_db);
}
CarrierPlan AudioEngine::judgedPlanOf(const Carrier& c) const {
    if (c.index < judged_plans_.size() && judged_plans_[c.index].ok)
        return judged_plans_[c.index];
    return enginePlanOf(c);
}

std::vector<uint8_t> AudioEngine::declaredModesOf(const Carrier& c) const {
    std::vector<uint8_t> out;
    const int base = linkModeOf(c.ofdm, c.frame);
    if (base < 0) return out;
    out.push_back(static_cast<uint8_t>(base));
    return out;
}

AirPreambles AudioEngine::preamblesOf(const Carrier& c) const {
    return ecfg_.test_no_preambles ? AirPreambles::None : c.frame.preambles;
}

CarrierLinkConfig AudioEngine::linkConfigOf(const Carrier& c) const {
    CarrierModes m;
    m.declared = declaredModesOf(c);
    m.preambles = preamblesOf(c);
    if (m.declared.empty())
        throw std::invalid_argument(
            "The configured modulation and code rate are not a mode of this air "
            "interface; choose another pair (for example QPSK 1/2).");
    // A preamble pinned in the plan (FrameParams::profile_long_syms) is held
    // against what the modes need: a pin below it is refused with a sentence,
    // never raised. 0 leaves the count to the rule.
    if (c.frame.profile_long_syms != 0)
        m.preamble_long_syms =
            static_cast<uint8_t>(preambleLongSymsOfPlan(c.ofdm, m.declared, c.frame));
    return makeCarrierLinkConfig(c.ofdm, m);
}

// The first sentence that stops two carriers from starting; "" = may start.
std::string AudioEngine::carriersStartProblem() {
    const Carrier& c2 = carriers_[1];
    // Carrier 2 is enabled here (the caller asks only then).
    const std::string why = judgePlans(judged_plans_);
    if (!why.empty()) return why;
    if (linkModeOf(c2.ofdm, c2.frame) < 0) {
        return std::string("Carrier 2's modulation and code rate (") +
               modulationName(c2.ofdm.modulation) + " " +
               fecRateName(c2.frame.fec_rate) +
               ") are not a mode of this air interface; choose another.";
    }
    return "";
}

std::string AudioEngine::carrierOneProblem() {
    // One carrier is judged too: a keep-out, or the pair's DC leak at 0 Hz,
    // can ask its receive filter for more than the cyclic prefix gives. A
    // carrier without a band plan has nothing to judge.
    const std::string one = judgePlans(judged_plans_);
    if (c1().plan.has_value()) return one;
    if (!judged_plans_[0].ok) return judged_plans_[0].refusal;
    return carrierLinkProblem(judged_plans_[0].ofdm);
}

void AudioEngine::findSendProblems() {
    Carrier& c2 = carriers_[1];
    if (!c2.enabled || c2.refused) return;
    for (Carrier& c : carriers_) {
        if (c.stream_mask != 0) continue;
        c.send_problem = "Carrier " + std::to_string(c.index + 1) +
                         " carries no enabled stream, so it sends nothing; it still "
                         "receives. Assign a stream to it in the stream panel, or turn "
                         "carrier 2 off.";
    }
    // One input device feeds one carrier: a microphone read is per call, by
    // the streams of that call's carrier.
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        const StreamConfig& a = tx_streams_[i];
        if (!a.enabled || a.source != StreamAudioSource::Microphone) continue;
        if (!((c1().stream_mask >> i) & 1u)) continue;
        for (size_t j = 0; j < MAX_STREAMS; ++j) {
            const StreamConfig& b = tx_streams_[j];
            if (!b.enabled || b.source != StreamAudioSource::Microphone) continue;
            if (!((c2.stream_mask >> j) & 1u)) continue;
            if (micKey(a) == micKey(b)) {
                c2.send_problem = "Streams " + std::to_string(i) + " and " + std::to_string(j) +
                                  " use the same input device on different carriers; "
                                  "one input device feeds one carrier. Carrier 2 sends "
                                  "nothing; it still receives.";
                return;
            }
        }
    }
}

bool AudioEngine::sendBlocked(Carrier& c) {
    if (c.send_problem.empty()) return false;
    if (!c.send_problem_said) {
        c.send_problem_said = true;
        if (c.index == 1) status_.carrier2.note = c.send_problem;
        notify(QString::fromStdString(c.send_problem));
    }
    return true;
}

void AudioEngine::allocateAudio(Carrier& c) {
    c.alloc_modes.clear();
    // Called for what the feed plan is made from as well: other preambles, another packet length.
    c.feed_mode = -1;
    if (!c.link || !modem_) return;
    const CarrierLinkConfig& cfg = c.link_cfg;

    // Every mode the transmitter will use.
    c.alloc_modes = c.plan_modes;

    // The most constraining mode: fewest strong layer bytes per second of air
    // time (a uniform mode has only that layer). The frame duration is averaged
    // over the preambles sent (a frame with a preamble is longer and carries
    // no more; the muxer defers what does not fit into the frames that follow).
    // The bytes are the average over a superframe: a frame takes none, or one
    // container, or several.
    const double T = averageFrameSeconds(cfg);
    size_t best_cap = 0;
    double best_rate = std::numeric_limits<double>::infinity();
    uint8_t best_mode = c.alloc_modes.empty() ? cfg.tx_mode : c.alloc_modes.front();
    for (uint8_t m : c.alloc_modes) {
        const size_t cap = averageFramePayload(cfg, m);
        const double rate = layerNetBitrate(cfg, m, 0) / 8.0;
        if (!(T > 0.0) || !(rate > 0.0)) continue;
        if (rate < best_rate) { best_rate = rate; best_cap = cap; best_mode = m; }
    }
    if (!(T > 0.0) || !std::isfinite(best_rate)) return;
    const double best_T = T;
    // Packets may continue in the next frame (LinkPacketizer), so the plan is
    // the average byte rate the link carries, not a packet count per frame.
    const double net_bps = layerNetBitrate(cfg, best_mode, 0);
    // Packet bytes per second of each layer, with a 1 % margin. A uniform mode
    // has one. While a change between the two kinds is counted down the audio
    // has to fit both: a uniform mode carries the Sides in what the strong
    // layer's rate leaves of its own.
    // What the service descriptor takes of the strong layer is kept free.
    ServiceDescriptorWriter service;
    (void)service.set(describeStation(c));
    c.service_share = carrierDescriptorPlan(cfg, best_mode, service).share;
    const double strong = (1.0 - c.service_share) / 1.01;
    double bps_link = best_rate * strong;
    double bps_weak = 0.0;
    if (std::any_of(c.alloc_modes.begin(), c.alloc_modes.end(), isLayered)) {
        bps_weak = std::numeric_limits<double>::infinity();
        for (uint8_t m : c.alloc_modes)
            bps_weak = std::min(bps_weak, isLayered(m) ? layerNetBitrate(cfg, m, 1) / 8.0
                                                       : layerNetBitrate(cfg, m, 0) / 8.0 - best_rate);
        // The Side gives up the same share as the Mid beside it: a pair whose Mid alone is slower
        // loses separation (a voice pair at 11.2 + 11.6 kb/s 17 dB, at 11.2 + 11.2 more than 20).
        bps_weak *= strong;
        // Too little for one Side beside a full strong layer. Where the uniform mode sends stereo by
        // itself, the Mids give way until the change is made: half of its rate each, as it will send
        // them. Otherwise the streams are sent as in a uniform mode.
        if (bps_weak < 6000.0 / 8.0 + static_cast<double>(kLinkPacketOverheadBytes) * 50.0) {
            bps_weak = 0.0;
            double uniform = std::numeric_limits<double>::infinity(), weak = uniform;
            for (uint8_t m : c.alloc_modes)
                (isLayered(m) ? weak : uniform) = std::min(isLayered(m) ? weak : uniform,
                                                           layerNetBitrate(cfg, m, isLayered(m) ? 1 : 0) / 8.0 *
                                                               (isLayered(m) ? 1.0 / 1.01 : strong));
            const double half = 0.5 * uniform;
            if (std::isfinite(half) && c.stream_mask != 0 &&
                streams_.allocateForByteRate(uniform, kLinkPacketOverheadBytes, c.stream_mask) &&
                streams_.sendsStereo(c.stream_mask) &&
                streams_.allocateForByteRate(std::min(bps_link, half), kLinkPacketOverheadBytes, c.stream_mask,
                                             nullptr, std::min(weak, half)) &&
                streams_.sendsStereo(c.stream_mask)) {
                bps_link = std::min(bps_link, half);
                bps_weak = std::min(weak, half);
            }
        }
    }

    FrameAllocation fa;
    if (streams_.activeCount() > 0 && c.stream_mask != 0 &&
        !streams_.allocateForByteRate(bps_link, kLinkPacketOverheadBytes,
                                      c.stream_mask, &fa, bps_weak)) {
        if (fa.bitrate_floor) {
            notify(QString("The enabled streams do not fit %1 bytes per frame "
                           "every %2 ms (net %3 kb/s) even at Opus's 6 kb/s minimum "
                           "- they run at that minimum and audio will be dropped. "
                           "Disable a stream, use longer Opus frames, or choose a "
                           "stronger modulation / FEC rate or a wider bandwidth.")
                       .arg(best_cap).arg(best_T * 1000.0, 0, 'f', 1)
                       .arg(net_bps / 1000.0, 0, 'f', 1));
        }
    }

    // A plan with a layered mode holds every stream back for its Sides, from
    // the first packet on, so that a change of mode moves no audio. So does the
    // plan of a listener who has received one.
    const StereoDecoder::Hold hold = holdPairs(c, std::any_of(c.alloc_modes.begin(), c.alloc_modes.end(), isLayered) ||
                                                      (c.rx_wait_mode >= 0 && isLayered(c.rx_wait_mode)));

    // What loss protection each stream is really embedding, for the UI.
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        status_.stream_protection[i] = streams_.protectionName(i);
    }
    // The engine's own codec runs on carrier 1 only.
    if (c.index != 0) return;

    // The engine's own codec (no stream enabled): the Opus frame duration
    // and CBR bitrate that carry the most audio on the average byte rate;
    // the link adds kLinkPacketOverheadBytes to each packet.
    OpusConfig ocfg;
    ocfg.sample_rate = kAudioSampleRate;
    ocfg.channels    = 1;
    ocfg.content     = ecfg_.opus_content;
    ocfg.vbr         = false;
    double best_bps = 0.0;
    float  best_fms = 20.f;
    for (float fms : {20.f, 40.f, 60.f}) {
        const double f_s = static_cast<double>(fms) / 1000.0;
        // Whole bytes per packet, and the largest CBR bitrate whose packet
        // libopus makes no longer than that (opusCbrBitrateForBytes).
        const double per_pkt = std::floor(bps_link * f_s) -
                               static_cast<double>(kLinkPacketOverheadBytes);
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
        // Not even Opus's floor fits in real time. Send the floor with the
        // frame duration that packs best (the most audio per frame), and say
        // how much audio is lost.
        double best_carried = -1.0;
        for (float fms : {20.f, 40.f, 60.f}) {
            const double f_s = static_cast<double>(fms) / 1000.0;
            const double pkt = 6000.0 * static_cast<double>(fms) / 8000.0;
            // Seconds of audio per second the link carries at that duration.
            const double carried = bps_link /
                                   ((pkt + static_cast<double>(kLinkPacketOverheadBytes)) / f_s);
            if (carried > best_carried) { best_carried = carried; best_fms = fms; }
        }
        ocfg.frame_ms = best_fms;
        ocfg.bitrate  = 6000;
        const double lost_pct = std::max(0.0, 100.0 * (1.0 - best_carried));
        if (engine_codec_used) notify(QString("A %1-byte frame every %2 ms cannot carry a 6 kb/s Opus "
                       "stream in real time. About %3 % of the audio will be "
                       "dropped. Choose a stronger modulation / FEC rate or a "
                       "wider bandwidth.")
                   .arg(best_cap).arg(best_T * 1000.0, 0, 'f', 1)
                   .arg(lost_pct, 0, 'f', 0));
    }
    opus_enc_ = std::make_unique<OpusAudioEncoder>(ocfg);
    // What is heard goes on when this station changes its own mode: only a new
    // link starts with a new decoder.
    if (!opus_dec_) {
        opus_dec_ = std::make_unique<StereoDecoder>(ocfg);
        meters_ = {};
        heard_other_ = false;
    }
    opus_dec_->setHold(hold, false);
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
    status_.monitor_state = 0;
    clearRxReadouts(live_stats_);
    live_stats_.tx_change_mode = -1;
    for (auto& c : carriers_) {
        clearRxReadouts(c.stats);
        c.stats.tx_change_mode = -1;
    }
    {
        // Published here as well as on the next tick: after a Stop there is
        // no next tick, and the window would keep showing a monitor that no
        // longer exists, and the signal that was last received.
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.engine_status.monitor_state = 0;
        for (ModemStats* s : {&state_.stats, &state_.engine_status.carrier2.stats}) {
            clearRxReadouts(*s);
            s->tx_change_mode = -1;
        }
        state_.rx_meter = {};
        state_.tx_meter = {};
        state_.service_heard = {};
    }
    input_clip_left_ = 0;
    // Tear down all per-device mic captures.
    for (auto& kv : mic_captures_) {
        if (kv.second.dev) kv.second.dev->stop();
    }
    mic_captures_.clear();
    modem_.reset();
    sum_channel_.reset();
    cap_channel_models_.clear();
    router_.reset();
    pass_active_ = false;
    mc_tx_ring_.reset();
    mc_rx_ring_.reset();
    mc_loop_ring_.reset();
    device_up_ = false;
    router_carriers_off_.clear();
    pass_primed_ = false;
    pass_margin_now_.store(0, std::memory_order_relaxed);
    closePassbandFiles();
    for (auto& c : carriers_) {
        c.link.reset();
        c.link_ready = false;
        c.tx_chan.reset();
        c.rx_chan.reset();
        clearFilters(c);
        c.tx_pending.clear();
        c.tx_pending_iq.clear();
        c.tx_pending_head = 0;
        c.rx_out.clear();
        c.key_up_pending = true;
        c.peak_job = {};            // may wait: the device is stopping
    }
    stale_peak_jobs_.clear();
    opus_enc_.reset();
    opus_dec_.reset();
    papr_.reset();
    pilot_.reset();
    spec_check_.reset();
    spec_state_ = SpecState::Idle;
    cal_tone_.reset();
    spectrum_upconv_.reset();
    for (auto& lane : monitor_) lane = MonitorLane{};
    for (auto& w : monitor_waiting_) w.store(0, std::memory_order_relaxed);
    monitor_dropped_.store(0, std::memory_order_relaxed);
    monitor_made_up_.store(0, std::memory_order_relaxed);
}

void AudioEngine::endCarrierBurst(Carrier& c) {
    c.tx_place_due = true;
    if (c.tx_chan && c.tx_chan->inBurst()) {
        if (routes_tx_[c.index].kind == RouteKind::IQ) c.tx_chan->keyDown(c.tx_pending_iq);
        else                                           c.tx_chan->keyDown(c.tx_pending);
    }
    c.key_up_pending = true;
}

void AudioEngine::teardownCarriers() {
    for (auto& c : carriers_) {
        endCarrierBurst(c);                 // the lead-out goes out after the rebuild
        if (c.peak_job.valid()) stale_peak_jobs_.push_back(std::move(c.peak_job));
        c.link.reset();
        c.link_ready = false;
        c.tx_chan.reset();
        c.rx_chan.reset();
        clearFilters(c);
        c.rx_out.clear();
    }
    {
        // What the receivers that go now had heard. A new one says it again; a carrier that gets no
        // link this time has nothing to say.
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.service_heard = {};
    }
    opus_enc_.reset();
    opus_dec_.reset();
    papr_.reset();
    spectrum_upconv_.reset();
    // pilot_, spec_check_ and the injection reference: setupCalibration(true) decides.
}

// =========================================================================
// Configuration sync (read AppState under lock)
// =========================================================================

std::string AudioEngine::configWithoutModes() const {
    const auto copy = std::make_unique<AppState>();
    AppState& s = *copy;
    detail::copyConfigFields(s, state_);
    s.ofdm.modulation = s.carrier2.ofdm.modulation = Modulation::QPSK;
    s.frame.fec_rate  = s.carrier2.frame.fec_rate  = FECRate::Rate_1_2;
    s.frame.layered_mode = s.carrier2.frame.layered_mode = 0;
    s.frame.preambles = s.carrier2.frame.preambles = FrameParams{}.preambles;
    // What the engine takes over on every tick needs no rebuild: the gains
    // (processTick) and the test tones (processTX, pumpAudioSources).
    s.tx_gain_db       = 0.f;
    s.modem.rx_gain_db = 0.f;
    for (StreamConfig& sc : s.stream_configs) {
        sc.tone_freq_hz   = 0.f;
        sc.tone_amplitude = 0.f;
        sc.name[0]        = '\0';
    }
    // The station's name goes out with the next frame, and what the listener
    // has turned off is read as the audio is played.
    s.station_name[0] = '\0';
    s.rx_streams_off  = 0;
    // The rate it writes back itself, and what it never reads: the saved
    // presets, and the panels' own values.
    if (s.device_rate_automatic) s.modem.sample_rate = kAudioSampleRate;
    s.presets            = {};
    s.active_preset_slot = -1;
    s.link_budget        = {};
    s.alarm_thresh       = {};
    return serializeConfig(s);
}

auto AudioEngine::modesAsked() const -> std::array<int, 4 * kMaxCarriers> {
    return {static_cast<int>(state_.ofdm.modulation), static_cast<int>(state_.frame.fec_rate),
            state_.frame.layered_mode, static_cast<int>(state_.frame.preambles),
            static_cast<int>(state_.carrier2.ofdm.modulation), static_cast<int>(state_.carrier2.frame.fec_rate),
            state_.carrier2.frame.layered_mode, static_cast<int>(state_.carrier2.frame.preambles)};
}

bool AudioEngine::restartInNewModes() {
    if (carriers_[1].refused) return false;   // judged again by a rebuild
    if (ecfg_since_build_) return false;
    struct Want { Modulation mod; FECRate rate; uint8_t layered; };
    std::array<AirPreambles, kMaxCarriers> sent{};
    std::array<Want, kMaxCarriers> want;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        if (built_config_.empty() || configWithoutModes() != built_config_) return false;
        want[0] = {state_.ofdm.modulation, state_.frame.fec_rate, state_.frame.layered_mode};
        want[1] = {state_.carrier2.ofdm.modulation, state_.carrier2.frame.fec_rate, state_.carrier2.frame.layered_mode};
        sent = {state_.frame.preambles, state_.carrier2.frame.preambles};
    }
    std::array<int, kMaxCarriers> mode{};
    mode.fill(-1);
    bool any = false;
    for (Carrier& c : carriers_) {
        if (c.index != 0 && !c.enabled) continue;
        if (!c.link) return false;
        const Want& w = want[c.index];
        if (w.mod == c.ofdm.modulation && w.rate == c.frame.fec_rate && w.layered == c.frame.layered_mode) continue;
        OFDMParams  o = c.ofdm;
        FrameParams f = c.frame;
        o.modulation   = w.mod;
        f.fec_rate     = w.rate;
        f.layered_mode = w.layered;
        const int m = linkModeOf(o, f);
        if (m < 0 || !carrierModeProblem(c.link_cfg, static_cast<uint8_t>(m)).empty()) return false;
        // A start refuses a layered mode too slow for voice, with its reason.
        if (isLayered(m) && carrierLayeredVoice(c.link_cfg, static_cast<uint8_t>(m)).fit != CarrierVoiceFit::Fits)
            return false;
        mode[c.index] = m;
        any = true;
    }
    // Another choice of preambles: from the next frame on, the stream running on. Fewer of them
    // leave more room for audio, more of them less, so the budget is worked out again.
    for (Carrier& c : carriers_) {
        if ((c.index != 0 && !c.enabled) || sent[c.index] == c.frame.preambles) continue;
        c.frame.preambles = sent[c.index];
        c.link_cfg.air.preambles = preamblesOf(c);
        c.link->tx().setPreambles(c.link_cfg.air.preambles);
        allocateAudio(c);
        if (c.index == 0) describeTxChain(c.link_cfg);
    }
    if (!any) return true;     // no other mode, or one chosen and taken back before the engine came to it
    // From here on the carriers hold the new modes; a rebuild reads them again.
    for (Carrier& c : carriers_) {
        if (mode[c.index] < 0) continue;
        // On the air the mode of now goes on until the superframe the change is announced for, and
        // a mode the listeners were told of before this one still has its turn: the plan and the
        // transmit filters serve all of them until then.
        const CarrierTx& tx = c.link->tx();
        if (!c.tx_place_due && tx.stats().frames > 0) {
            c.leaving_modes = {tx.mode()};
            if (tx.pendingMode() >= 0 && !tx.canWithdraw()) c.leaving_modes.push_back(tx.pendingMode());
        }
        c.ofdm.modulation    = want[c.index].mod;
        c.frame.fec_rate     = want[c.index].rate;
        c.frame.layered_mode = want[c.index].layered;
        try {
            const CarrierLinkConfig lc = linkConfigOf(c);
            if (lc.air.preamble_long_syms != c.link_cfg.air.preamble_long_syms ||
                lc.air.preamble_every_frames != c.link_cfg.air.preamble_every_frames)
                return false;
        } catch (const std::invalid_argument&) {
            return false;
        }
    }
    const std::string problem = carriers_[1].enabled ? carriersStartProblem() : judgePlans(judged_plans_);
    if (!problem.empty() || !judged_plans_[0].ok) return false;
    if (hw_audio_ && deviceRateVerdict().verdict == RateVerdict::Refuse) return false;
    if (route_ == PassbandRoute::Summed) {
        // The transmit filters of all carriers, for one may owe the other's new mode more. They
        // exchange in place, so what is on the air goes on.
        std::array<ChannelFilterRequest, kMaxCarriers> asked;
        std::array<ChannelFilterPlan, kMaxCarriers> plan;
        for (const Carrier& c : carriers_) {
            if (!c.link) continue;
            asked[c.index] = filterRequestOf(c);
            plan[c.index]  = planChannelFilters(asked[c.index]);
            if (!plan[c.index].ok || plan[c.index].tx.length() > c.held_tx_taps) return false;
        }
        for (Carrier& c : carriers_)
            if (c.link && !setTxFilter(c, asked[c.index], plan[c.index])) return false;
    }
    for (Carrier& c : carriers_) {
        if (mode[c.index] < 0) continue;
        c.link_cfg.tx_mode = static_cast<uint8_t>(mode[c.index]);
        c.plan_modes       = {c.link_cfg.tx_mode};
        // On the air the change is announced: the transmitter names it to the
        // listeners and switches at the superframe it names. The audio budget
        // is the smaller one until then.
        CarrierTx& tx = c.link->tx();
        bool announced = false;
        if (!c.tx_place_due && tx.stats().frames > 0) {
            tx.setAnnounce(true);
            announced = tx.setMode(c.link_cfg.tx_mode);
        }
        if (announced) {
            c.announced_mode = mode[c.index];
            c.plan_modes.push_back(tx.mode());
            if (tx.pendingMode() >= 0) c.plan_modes.push_back(static_cast<uint8_t>(tx.pendingMode()));
        } else {
            c.tx_place_due = true;          // placeTxStream() restarts in link_cfg.tx_mode
            c.leaving_modes.clear();
        }
        c.tx_mode_refusal_reported = false;
        allocateAudio(c);
        if (c.index == 0) describeTxChain(c.link_cfg);
        if (injection_pct_[c.index] > 0.0) startUnitPeak(c);
    }
    // The filter of each announced mode alone, for when the old ones have left the air. One that
    // waits already is planned again: it may owe the other carrier's new mode more.
    if (route_ == PassbandRoute::Summed)
        for (Carrier& c : carriers_)
            if (c.link && c.announced_mode >= 0) c.tx_filter_next = planFilterAside(c, c.announced_mode);
    return true;
}

void AudioEngine::syncConfig() {
    for (Carrier& c : carriers_) c.leaving_modes.clear();
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        built_config_     = configWithoutModes();
        ecfg_since_build_ = false;
        cal_ = state_.calibration;
        injection_pct_[0] = state_.carrier1_injection_percent;
        injection_pct_[1] = state_.carrier2.injection_percent;
    }
    std::array<StreamConfig, MAX_STREAMS> snapshot_streams;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        c1().ofdm     = state_.ofdm;
        c1().frame    = state_.frame;
        c1().center_hz = static_cast<double>(state_.modem.center_freq);
        c1().plan     = state_.plan1;
        modem_p_    = state_.modem;
        tx_enabled_ = state_.tx_enabled;
        tx_gain_db_ = state_.tx_gain_db;
        snapshot_streams = state_.stream_configs;
        station_name_    = state_.station_name;
        listen_off_      = state_.rx_streams_off;
        // Propagate the configured signal bandwidth into OFDMParams so the
        // guard calculation keeps the active subcarriers inside it.
        // A signal_bw of 0 is "automatic" and resolves here, before the value
        // reaches the modem or target_bw_hz, to the rule the tools use. A
        // planned carrier's run list does not read it, so it stays 0.
        if (modem_p_.signal_bw == 0.f && !state_.plan1.has_value()) {
            modem_p_.signal_bw = autoSignalBandwidthHz(modem_p_.sample_rate,
                                                       modem_p_.center_freq);
        }
        c1().ofdm.target_bw_hz = modem_p_.signal_bw;
        // Carrier 2 (AppState::carrier2). Its occupied band is set by its own
        // target_bw_hz; peak reduction is carrier 1's only.
        carriers_[1].enabled   = state_.carrier2.enabled;
        carriers_[1].ofdm      = state_.carrier2.ofdm;
        carriers_[1].ofdm.papr_reserve_fraction = 0.f;
        carriers_[1].frame     = state_.carrier2.frame;
        carriers_[1].center_hz = state_.carrier2.center_hz;
        carriers_[1].plan      = state_.carrier2.plan;
        // The same automatic rule as carrier 1: a carrier 2 with no declared
        // width and no plan takes the width that fits around its own center.
        if (carriers_[1].ofdm.target_bw_hz == 0.f && !carriers_[1].plan.has_value()) {
            carriers_[1].ofdm.target_bw_hz = autoSignalBandwidthHz(
                modem_p_.sample_rate, static_cast<float>(carriers_[1].center_hz));
        }
        carrier2_stream_claim_ = state_.carrier2.stream_mask;
        // The routing: the channel counts, the pass-through, and each
        // carrier's routes, as the router and the converters are built from.
        routing_snap_   = state_.routing;
        snap_rate_automatic_ = state_.device_rate_automatic;
        routes_tx_[0]   = state_.carrier1_tx_route;
        routes_rx_[0]   = state_.carrier1_rx_route;
        routes_tx_[1]   = state_.carrier2.tx_route;
        routes_rx_[1]   = state_.carrier2.rx_route;
    }
    // A planned I/Q carrier is mixed to the center its band plan derived (a
    // one-sided band is centered on its own band, a band that contains 0 Hz
    // on 0 Hz), not to the tuned frequency.
    for (Carrier& c : carriers_) {
        if (!c.plan.has_value() || c.plan->route != CarrierRoute::IQPair) continue;
        const CarrierPlan dp = derivePlan(modem_p_.sample_rate, *c.plan);
        if (dp.ok) c.center_hz = dp.center_hz;
    }
    // Microphone capture runs at the audio rate and the engine reads it by
    // that clock; an encoder at any other rate would be fed audio at the
    // wrong speed. Run microphone streams at the capture rate.
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        auto& sc = snapshot_streams[i];
        const uint32_t bit = 1u << i;
        if (sc.enabled && sc.source == StreamAudioSource::Microphone &&
            sc.sample_rate != kAudioSampleRate) {
            // Said once while the condition lasts; a rebuild (a mode
            // edit) does not say it again.
            if (!(mic_rate_reported_ & bit)) {
                mic_rate_reported_ |= bit;
                notify(QString("Stream %1: microphone input is captured at %2 Hz; "
                               "the stream is coded at %2 Hz instead of %3 Hz.")
                           .arg(i).arg(kAudioSampleRate).arg(sc.sample_rate));
            }
            sc.sample_rate = kAudioSampleRate;
        } else {
            mic_rate_reported_ &= ~bit;
        }
    }
    // The eighth stream (id 7) is reserved by the link for the service
    // descriptor: say so once and run the other seven.
    if (snapshot_streams[MAX_STREAMS - 1].enabled) {
        snapshot_streams[MAX_STREAMS - 1].enabled = false;
        if (!stream8_reported_) {
            stream8_reported_ = true;
            notify(QString("Stream %1 (the eighth) cannot be carried: the link "
                           "reserves it for the service descriptor. The other "
                           "streams run.").arg(MAX_STREAMS));
        }
    } else {
        stream8_reported_ = false;
    }
    // Push stream configs into the coordinator (creates / tears down codecs).
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        streams_.configureStream(i, snapshot_streams[i]);
    }
    tx_streams_ = snapshot_streams;
    c1().enabled = true;
    for (Carrier& c : carriers_) {
        c.refused = false;
        c.send_problem.clear();
        c.send_problem_said = false;
    }
    {
        // Each enabled stream rides exactly one carrier: carrier 2's claim
        // goes to carrier 2 while it is enabled, everything else to carrier 1
        // (AppState::carrier1StreamMask, after the stream-8 refusal above).
        uint32_t enabled_mask = 0;
        for (size_t i = 0; i < MAX_STREAMS; ++i)
            if (snapshot_streams[i].enabled) enabled_mask |= (1u << i);
        const uint32_t claim = carriers_[1].enabled ? carrier2_stream_claim_ : 0u;
        c1().stream_mask         = enabled_mask & ~claim;
        carriers_[1].stream_mask = enabled_mask & claim;
    }

    // Open / close per-device mic captures based on enabled streams.
    // Group enabled mic streams by device (micKey). For each distinct
    // device, ensure a capture device + ring exists. Close any devices no
    // longer referenced by an enabled mic stream.
    std::map<std::string, const StreamConfig*> needed_devices;
    for (const auto& sc : snapshot_streams) {
        if (sc.enabled && sc.source == StreamAudioSource::Microphone)
            needed_devices.emplace(micKey(sc), &sc);
    }
    // Open newly-needed devices. Each HWAudioDevice enumerates afresh, so
    // the stream's device is looked up by its name there, not by the index
    // it had in the stream panel's list.
    for (const auto& need : needed_devices) {
        if (mic_captures_.count(need.first)) continue;
        const StreamConfig& sc = *need.second;
        MicCapture mc;
        // It is read once a frame, so it holds the longest frame there can be.
        mc.ring = std::make_unique<RingBuffer>(
            (kAirFrameMaxSeconds + 2) * size_t{kAudioSampleRate} * kMicChannels);
        mc.dev  = std::make_unique<HWAudioDevice>();
        mc.cfg.sample_rate    = kAudioSampleRate;  // audio rate, not RF
        mc.cfg.capture_device = sc.input_device;
        mc.cfg.capture_name   = sc.input_device_name;
        bool ok = false;
        if (micConflictsWithRadio(mc.cfg.capture_name, mc.cfg.capture_device)) {
            // The radio audio still holds this device exclusively.
            if (once_.say("mic:" + need.first)) notify(kMicConflictNotice);
            continue;
        }
        if (ecfg_.test_mic ? mc.dev->initNullBackend() : mc.dev->init()) {
            ok = mc.dev->startCaptureOnly(*mc.ring, mc.cfg, kMicChannels);
        }
        if (ok) {
            mc.channels = mc.dev->captureRingChannels();
            once_.release("mic:" + need.first);
            mic_captures_.emplace(need.first, std::move(mc));
        } else {
            notify(QString("Microphone input %1 could not be opened (not "
                           "present, or not told apart from another of the "
                           "same name): streams using it will transmit "
                           "silence.").arg(micLabel(sc)));
        }
    }
    // Close devices that nothing references anymore.
    for (auto it = mic_captures_.begin(); it != mic_captures_.end(); ) {
        if (needed_devices.count(it->first) == 0) {
            if (it->second.dev) it->second.dev->stop();
            once_.release("mic:" + it->first);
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
        const uint32_t stream_ch = sc.channels == 2 ? 2u : 1u;
        if (file_sources_[i] && file_sources_[i]->path == p &&
            file_sources_[i]->sample_rate == sc.sample_rate &&
            file_sources_[i]->channels == stream_ch) continue;

        auto src = std::make_unique<FileSource>();
        src->path = p;
        src->sample_rate = sc.sample_rate;
        src->channels = stream_ch;
        auto refuse = [&](const QString& why) {
            notify(QString("Stream %1: '%2' %3: the stream transmits silence.")
                       .arg(i).arg(QString::fromStdString(p)).arg(why));
            file_sources_[i].reset();
        };

        // Tiny inline WAV reader (PCM 8/16/24/32-bit or float32, any channel
        // count). A stereo stream keeps channels 1 and 2 as left and
        // right; a mono stream takes the mean of all channels.
        std::FILE* f = std::fopen(p.c_str(), "rb");
        if (!f) { refuse("could not be opened"); continue; }
        const long long fsize = fileBytes(f);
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
        // A damaged header can state billions, and what follows takes time in proportion to it.
        constexpr uint32_t kMaxFileRateHz = 1000000;
        const bool fmt_supported =
            (fmt_code == 1 && (bits == 8 || bits == 16 || bits == 24 || bits == 32)) ||
            (fmt_code == 3 && bits == 32);
        if (!have_fmt || data_off == 0 || channels == 0 || data_len == 0 ||
            sr_in == 0 || sr_in > kMaxFileRateHz || !fmt_supported) {
            refuse(QString("is not a WAV this build can read (format %1, %2 bit, "
                           "%3 channels, %4 Hz)")
                       .arg(fmt_code).arg(bits).arg(channels).arg(sr_in));
            continue;
        }
        const size_t bytes_per = bits / 8u;              // 1, 2, 3 or 4
        const size_t frames = data_len / (bytes_per * channels);
        if (frames == 0) { refuse("holds no complete sample frame"); continue; }
        src->samples.assign(frames, 0.f);
        // Left goes to `samples` and right to `right`; they are resampled on
        // the same ratio and then interleaved.
        std::vector<float> right(stream_ch == 2 ? frames : 0, 0.f);
        if (stream_ch == 2 && channels > 2 &&
            once_.say("wavch:" + std::to_string(i) + p)) {
            notify(QString("Stream %1: '%2' has %3 channels; channels 1 and 2 are "
                           "used.").arg(i).arg(QString::fromStdString(p)).arg(channels));
        }
        // Samples are read with memcpy from the byte buffer rather than
        // through a reinterpret_cast: `data` bodies are only word-aligned, so
        // a 24- or 32-bit cast can be misaligned, and the strict-aliasing
        // violation is real even when the hardware tolerates it.
        std::vector<float> pair;   // left and right of a file a mono stream mixes
        if (stream_ch == 1 && channels >= 2) pair.assign(2 * frames, 0.f);
        for (size_t fi = 0; fi < frames; ++fi) {
            double mix = 0.0, one[2] = {0.0, 0.0};
            for (size_t c = 0; c < channels; ++c) {
                const uint8_t* q = buf.data() + data_off +
                                   (fi * channels + c) * bytes_per;
                double s = 0.0;
                if (fmt_code == 3) {                     // IEEE float32
                    float v;
                    std::memcpy(&v, q, sizeof(float));
                    // A NaN or inf in a file would poison the Opus encoder.
                    if (std::isfinite(v)) s = static_cast<double>(v);
                } else if (bits == 8) {                  // unsigned PCM
                    s = (static_cast<double>(q[0]) - 128.0) / 128.0;
                } else if (bits == 16) {
                    int16_t v;
                    std::memcpy(&v, q, sizeof(int16_t));
                    s = static_cast<double>(v) / 32768.0;
                } else if (bits == 24) {
                    const int32_t v = static_cast<int32_t>(
                        (static_cast<uint32_t>(q[0]))       |
                        (static_cast<uint32_t>(q[1]) << 8)  |
                        (static_cast<uint32_t>(q[2]) << 16) |
                        ((q[2] & 0x80u) ? 0xFF000000u : 0u));
                    s = static_cast<double>(v) / 8388608.0;
                } else {                                 // 32-bit PCM
                    int32_t v;
                    std::memcpy(&v, q, sizeof(int32_t));
                    s = static_cast<double>(v) / 2147483648.0;
                }
                mix += s;
                if (c < 2) one[c] = s;
            }
            if (!pair.empty()) {
                pair[2 * fi]     = static_cast<float>(std::clamp(one[0], -1.0, 1.0));
                pair[2 * fi + 1] = static_cast<float>(std::clamp(one[1], -1.0, 1.0));
            }
            if (stream_ch == 2) {
                // A one-channel file is the same on both sides.
                src->samples[fi] = static_cast<float>(std::clamp(one[0], -1.0, 1.0));
                right[fi] = static_cast<float>(
                    std::clamp(channels > 1 ? one[1] : one[0], -1.0, 1.0));
            } else {
                src->samples[fi] = static_cast<float>(
                    std::clamp(mix / static_cast<double>(channels), -1.0, 1.0));
            }
        }
        if (!pair.empty()) {
            // A short file plays round, so it is judged round, over 4 s at least.
            PhaseWatch watch;
            const size_t least = static_cast<size_t>(sr_in) * 4;
            for (size_t taken = 0; !watch.cancels() && taken < std::max(least, frames); taken += frames)
                watch.push(pair.data(), frames, sr_in);
            src->cancels = watch.cancels();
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
            // output sample needs, so it no longer materializes an n_in x L
            // intermediate. The linear-interpolation fallback that guard used
            // to select was also the audibly worse path.
            auto resample = [&](std::vector<float>& x) {
                RationalResampler rs(L, M);
                std::vector<float> resampled(rs.outputCount(x.size())
                                              + static_cast<size_t>(L) + 16);
                const size_t n_out = rs.process(x.data(), x.size(), resampled.data());
                resampled.resize(n_out);
                x.swap(resampled);
            };
            resample(src->samples);
            if (stream_ch == 2) resample(right);
        }
        if (src->samples.empty()) { refuse("resampled to nothing"); continue; }
        if (stream_ch == 2) {
            std::vector<float> both(2 * src->samples.size());
            for (size_t k = 0; k < src->samples.size(); ++k) {
                both[2 * k]     = src->samples[k];
                both[2 * k + 1] = right[k];
            }
            src->samples.swap(both);
        }
        src->pos = 0;
        file_sources_[i] = std::move(src);
    }
}

void AudioEngine::onConfigChanged() {
    // Called from GUI thread via signal — will be processed in engine thread
    // Full DSP re-init on config change (modcod change requires new encoder/decoder)
    // By the thread, not by running_: a change made while the engine is still
    // opening its device is queued, and runs once the start is through.
    if (!thread_.isRunning()) return;
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        const auto now = modesAsked();
        if (now == asked_modes_) ++other_requests_;
        asked_modes_ = now;
    }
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
        rebuildDSP();
        if (timer_ && !sim_ticks_)
            timer_->start(static_cast<int>(ecfg_.process_interval_ms));
    }, Qt::QueuedConnection);
}

// A soft rebuild rebuilds the carriers only: the device, the rings, the files,
// and the router (with its delay lines) stay, so the station's composite
// passes through unchanged and with the same delay. A full rebuild reopens the
// device; it is made whenever anything the device layer was built from
// changed, and said before it starts while a pass-through runs.
void AudioEngine::rebuildDSP() {
    const bool forced = force_full_rebuild_;
    force_full_rebuild_ = false;
    const DeviceKey want = deviceKeyNow();
    const bool soft = !forced && device_up_ && want.cap_ch > 0 &&
                      ecfg_.use_hw_audio == (hw_audio_ != nullptr) &&
                      (!hw_audio_ || hw_audio_->isRunning()) &&
                      deviceKeyDifference(device_key_, want).empty();
    // Several modes may have been picked since the last build; the last one counts.
    const uint64_t others     = other_requests_.load();
    const bool     modes_only = others == built_others_;
    built_others_ = others;
    // The device layer stays whatever kind of rebuild would follow: nothing it
    // is built from is in that one change.
    if (!forced && modes_only && modem_ &&
        ecfg_.use_hw_audio == (hw_audio_ != nullptr) && (!hw_audio_ || hw_audio_->isRunning()) &&
        restartInNewModes())
        return;
    if (soft) {
        teardownCarriers();
        initDSP(true);
        return;
    }
    if (!forced && pass_active_ && passPaced()) {
        const std::string what = deviceKeyDifference(device_key_, want);
        notify(QString("The %1 changed, so the audio device and the pass-through "
                       "restart; the station's composite stops until they run again.")
                   .arg(QString::fromStdString(what.empty() ? std::string("configuration")
                                                            : what)));
    }
    teardownDSP();
    initDSP(false);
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
    ++select_serial_;
    if (thread_.isRunning()) {
        AudioEngineConfig copy = cfg;
        QMetaObject::invokeMethod(this, [this, copy]() {
            {
                std::lock_guard<std::mutex> lk(ecfg_mtx_);
                ecfg_ = copy;
            }
            ecfg_since_build_ = true;
        }, Qt::QueuedConnection);
    } else {
        std::lock_guard<std::mutex> lk(ecfg_mtx_);
        ecfg_ = cfg;
    }
}

// =========================================================================
// Transmit mode selection
// =========================================================================

int AudioEngine::nextTxMode(const Carrier& c) const {
    if (!c.link) return -1;
    // The test override applies to carrier 1 only.
    if (c.index == 0) {
        // Test seam (setTxModcodOverride): the transmitter alone.
        const int ov = tx_modcod_override_.load(std::memory_order_relaxed);
        if (ov >= 0) {
            return linkModeFor(static_cast<Modulation>((ov >> 8) & 0xFF),
                                 static_cast<FECRate>(ov & 0xFF));
        }
    }
    return static_cast<int>(c.link_cfg.tx_mode);   // the configured mode
}

void AudioEngine::requestTxPreamble() {
    for (auto& c : carriers_)
        if (c.link) c.tx_place_due = true;
}

uint64_t AudioEngine::airNowUnixNs() const {
    return air_clock_unix_ns_ +
           static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     engineNow() - air_clock_at_)
                                     .count());
}

void AudioEngine::placeTxStream(Carrier& c) {
    const CarrierLinkConfig& cfg = c.link_cfg;
    CarrierTx& tx = c.link->tx();
    // A converter that keys up needs a preamble at the head of its first frame.
    if (route_ == PassbandRoute::Summed && c.key_up_pending && !tx.nextFrameHasPreamble())
        c.tx_place_due = true;
    int mode = nextTxMode(c);
    if (mode >= 0 && !carrierModeProblem(cfg, static_cast<uint8_t>(mode)).empty())
        mode = -1;                          // emitFrame() says why nothing is sent
    // An announced change is the transmitter's to make, without a restart.
    if (mode >= 0 && mode != tx.mode() && mode != c.announced_mode) c.tx_place_due = true;
    if (!c.tx_place_due) return;
    c.tx_place_due = false;
    const uint64_t P = cfg.air.preamble_every_frames;
    const AirTxPosition clock =
        airPositionAt(cfg.air.plan, cfg.air.frame, cfg.air.preamble_long_syms,
                      cfg.air.preamble_every_frames, airNowUnixNs(), cfg.air.preambles);
    // A frame is made a little ahead of the clock, so right after a start the
    // clock can point behind what is already sent; the counter never goes back.
    const uint64_t next = tx.superframe() * kAirSuperframeFrames + tx.frameCounter();
    const uint64_t at   = std::max(clock.superframe * kAirSuperframeFrames + clock.frame,
                                   (next + P - 1) / P * P);
    // While a change is announced the transmitter keeps what it told the
    // listeners, and restart() holds to it.
    if (c.announced_mode < 0) tx.reset();
    if (!tx.restart({at / kAirSuperframeFrames, static_cast<uint32_t>(at % kAirSuperframeFrames)}, mode))
        throw std::logic_error("The transmitter refused a preamble slot as its start.");
}

void AudioEngine::setTxModcodOverride(Modulation mod, FECRate fec) {
    tx_modcod_override_.store((static_cast<int>(mod) << 8) | static_cast<int>(fec),
                              std::memory_order_relaxed);
}

void AudioEngine::clearTxModcodOverride() {
    tx_modcod_override_.store(-1, std::memory_order_relaxed);
}

void AudioEngine::enableSimulatedTicks(uint64_t start_unix_ns) {
    sim_start_ns_.store(start_unix_ns);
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

/// Runs `fn` where reading the carriers is safe, in every state of the engine:
///  - the calling thread is the one the engine lives on (the engine thread while
///    it runs; the GUI thread while the engine is not started or after it moved
///    back): directly, nothing else can be writing;
///  - the engine thread runs (started, or still building): queued to it and
///    waited for, so it runs after the first build and after every rebuild
///    already queued;
///  - a shutdown has begun: waits for the thread to finish (it tears the
///    carriers down), then reads the torn-down state; a thread that has not
///    finished in 20 s leaves the caller's default result untouched, and
///    nothing is read;
///  - no thread: directly (the carriers are torn down or were never built).
void AudioEngine::onEngineThread(const std::function<void()>& fn) const {
    QThread* const self = QThread::currentThread();
    if (self == this->thread()) {
        fn();
        return;
    }
    QThread& th = const_cast<QThread&>(thread_);
    if (th.isRunning() && !shutdown_requested_.load()) {
        if (QMetaObject::invokeMethod(const_cast<AudioEngine*>(this), fn,
                                      Qt::BlockingQueuedConnection))
            return;
    }
    if (th.isRunning() && !th.wait(20000)) return;
    fn();
}

CarrierLinkConfig AudioEngine::linkConfigSnapshot(size_t carrier) const {
    CarrierLinkConfig out;
    onEngineThread([this, carrier, &out]() {
        for (const Carrier& c : carriers_)
            if (c.index == carrier && c.link_ready) { out = c.link_cfg; return; }
    });
    return out;
}

CarrierRxStats AudioEngine::carrierRxStatsSnapshot(size_t carrier) const {
    CarrierRxStats out;
    onEngineThread([this, carrier, &out]() {
        for (const Carrier& c : carriers_)
            if (c.index == carrier && c.link_ready) { out = c.link->rx().stats(); return; }
    });
    return out;
}

ChannelFilterRequest AudioEngine::filterRequestSnapshot(size_t carrier) const {
    ChannelFilterRequest out;
    onEngineThread([this, carrier, &out]() {
        for (const Carrier& c : carriers_)
            if (c.index == carrier) { out = filterRequestOf(c); return; }
    });
    return out;
}

std::vector<AudioEngine::TxFrameRecord> AudioEngine::txFrameLog() const {
    std::lock_guard<std::mutex> lk(tx_log_mtx_);
    return tx_log_;
}

AudioEngine::StreamPacketCounts AudioEngine::streamPacketCounts(size_t carrier,
                                                                size_t id) const {
    StreamPacketCounts r;
    if (carrier >= kMaxCarriers || id >= MAX_STREAMS) return r;
    const Carrier& c = carriers_[carrier];
    r.sent     = c.sent_packets[id].load(std::memory_order_relaxed);
    r.received = c.received_packets[id].load(std::memory_order_relaxed);
    r.dropped  = streams_.droppedPackets(id);
    return r;
}

bool AudioEngine::iqBalanceFrozenSnapshot(size_t carrier) const {
    bool out = false;
    onEngineThread([this, carrier, &out]() {
        out = router_ && router_->iqBalanceFrozen(carrier);
    });
    return out;
}

size_t AudioEngine::txQueuePeakBytes(size_t carrier) const {
    if (carrier >= kMaxCarriers) return 0;
    return carriers_[carrier].tx_queue_peak_bytes.load(std::memory_order_relaxed);
}

CarrierTxStats AudioEngine::carrierTxStatsSnapshot(size_t carrier) const {
    CarrierTxStats out;
    onEngineThread([this, carrier, &out]() {
        for (const Carrier& c : carriers_)
            if (c.index == carrier && c.link_ready) { out = c.link->tx().stats(); return; }
    });
    return out;
}

TxFeedPlan AudioEngine::txFeedPlanSnapshot(size_t carrier) const {
    TxFeedPlan out;
    onEngineThread([this, carrier, &out]() {
        for (const Carrier& c : carriers_)
            if (c.index == carrier && c.link_ready) { out = c.feed; return; }
    });
    return out;
}

void AudioEngine::recoverAudioDevicesIfNeeded() {
    if (++diag_recovery_counter_ < RECOVERY_TICK_PERIOD) return;
    diag_recovery_counter_ = 0;

    // audio_monitor_: always-on playback of decoded RX audio. If a USB
    // device was unplugged or the OS audio service restarted, the device
    // transitions to !isRunning() without us tearing it down. Try to
    // rebuild it onto the current default device with the same rings.
    if (audio_monitor_ && !audio_monitor_->isRunning()) {
        audio_monitor_->stop();  // ensure inner state is cleared
        if (monitorConflictsWithRadio(monitorRequest().name)) {
            // The radio audio holds this device exclusively now: the monitor
            // does not come back until another monitor device is chosen.
            audio_monitor_.reset();
            status_.monitor_state = 2;
            if (once_.say("monitor")) notify(kMonitorConflictNotice);
        } else {
        HWAudioConfig pc;
        pc.sample_rate     = kAudioSampleRate;  // decoded-audio rate, not RF
        pc.buffer_frames   = 1024;
        pc.playback_device = -1;
        pc.playback_name   = monitorRequest().name;   // GW_MONITOR_DEVICE; no fallback
        if (!audio_monitor_->startMixedPlayback(monitorRings(), pc)) {
            // Failed — leave the device object alive so the next check
            // can retry. Don't reset() it because that would lose the
            // device-list cache and force re-enumeration.
            std::fprintf(stderr, "[engine] audio_monitor restart failed\n");
            std::fflush(stderr);
            status_.monitor_state = 2;
        } else {
            std::fprintf(stderr, "[engine] audio_monitor recovered\n");
            std::fflush(stderr);
            status_.monitor_state = 1;
            once_.release("monitor");
        }
        }
    }

    // Mic captures (per-device): same recovery logic applied to each
    // open device. If any specific device dropped (USB unplug, driver
    // restart) we try to re-acquire just that one, by the identity it was
    // opened with. It may come back with another channel count, so nothing
    // captured before stays in the ring to be read in the new layout.
    const auto restartCapture = [](MicCapture& mc) {
        float stale[512];
        while (mc.ring->read(stale, 512) > 0) {}
        return mc.dev->startCaptureOnly(*mc.ring, mc.cfg, kMicChannels);
    };
    for (auto& kv : mic_captures_) {
        auto& mc = kv.second;
        if (mc.dev && !mc.dev->isRunning() && mc.ring) {
            mc.dev->stop();
            if (micConflictsWithRadio(mc.cfg.capture_name, mc.cfg.capture_device)) {
                std::fprintf(stderr,
                    "[engine] mic capture on device %s not restarted: the radio audio "
                    "holds it exclusively\n", kv.first.c_str());
                std::fflush(stderr);
                if (once_.say("mic:" + kv.first)) notify(kMicConflictNotice);
            } else if (!restartCapture(mc)) {
                std::fprintf(stderr,
                    "[engine] mic capture restart failed on device %s\n",
                    kv.first.c_str());
                std::fflush(stderr);
            } else {
                mc.channels = mc.dev->captureRingChannels();
                std::fprintf(stderr,
                    "[engine] mic capture recovered on device %s\n",
                    kv.first.c_str());
                std::fflush(stderr);
            }
        }
    }

    // The selected radio device did not open at the build and the engine runs
    // in loopback. A device that is not listed is rebuilt for when it is listed
    // again. One that is listed but would not open (another program holds it,
    // exclusive control is refused, the driver did not answer) is tried again
    // three times (at once, a hung driver about a minute apart); then one notice
    // names the device and the reason, and no rebuild follows until the device
    // settings change or the engine restarts.
    if (hw_open_retry_ && (ecfg_.use_hw_audio || ecfg_.test_open) && !hw_audio_) {
        if (hw_open_tries_ >= 3) {
            hw_open_retry_ = false;
            if (once_.say("open-gave-up")) notify(openGiveUpNotice());
        } else if (last_open_failure_ != OpenFailure::Gone) {
            if (open_retry_wait_ > 0) {
                --open_retry_wait_;
            } else {
                ++hw_open_tries_;
                open_retry_wait_ = 0;
                hw_open_retry_   = false;
                requestFullRebuild();
                return;
            }
        } else if (selectedDevicesListed()) {
            ++hw_open_tries_;
            hw_open_retry_ = false;
            notify("The selected radio audio device is listed again; the audio is "
                   "rebuilt to open it.");
            requestFullRebuild();
            return;
        }
    }

    // The audio system moved a System Default direction to another device
    // while the radio device was open: the channel counts and the rate of
    // the new device were not checked, and a full open runs those checks.
    if (hw_audio_ && modem_ && hw_audio_->isRunning() &&
        hw_audio_->rerouteCount() != reroute_seen_) {
        reroute_seen_ = hw_audio_->rerouteCount();
        notify("The audio system moved the default audio device while the radio "
               "audio was running; the audio is rebuilt to check the new device's "
               "channels and rate.");
        requestFullRebuild();
        return;
    }

    // The radio's duplex device (processRX reports its loss on the tick it
    // is seen). Reopen the same device — found again by the identity it was
    // chosen by, never whatever now holds its index — until it is back.
    if (hw_audio_ && modem_ && !hw_audio_->isRunning()) {
        hw_audio_->stop();
        // The automatic rate follows the device that is back: when it lists
        // other rates than before, the rate the DSP was built for is no longer
        // the one the rule gives. The rebuild resolves it again (initDSP) and
        // writes it to the state; nothing is reopened here at the old rate.
        bool automatic = false;
        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            automatic = state_.device_rate_automatic;
        }
        if (automatic) {
            const DeviceRateChoice choice = hw_audio_->resolveDeviceRate(hw_cfg_);
            if (choice.rate != 0 && choice.rate != modem_p_.sample_rate) {
                notify(QString("The radio audio devices now give an automatic "
                               "rate of %1 Hz (the radio ran at %2 Hz); the "
                               "audio is rebuilt at the new rate.")
                           .arg(choice.rate).arg(modem_p_.sample_rate));
                requestFullRebuild();
                return;
            }
        }
        const bool reopened = (multi_channel_ && mc_tx_ring_ && mc_rx_ring_)
            ? hw_audio_->startDuplexChannels(*mc_tx_ring_, *mc_rx_ring_, hw_cfg_)
            : hw_audio_->start(modem_->txRing(), modem_->rxRing(), hw_cfg_);
        if (reopened) {
            // The margin is primed again; its notice is not repeated.
            pass_primed_ = false;
            // start() zeroed the device's I/O counters before it ran.
            last_capture_overruns_       = 0;
            last_capture_overrun_events_ = 0;
            overrun_untold_samples_      = 0;
            last_playback_underruns_     = 0;
            radio_lost_reported_ = false;
            tx_stall_reported_   = false;
            tx_drain_seen_       = false;
            status_.radio_audio_state = 1;
            reroute_seen_ = hw_audio_->rerouteCount();
            // The reopened device may run at another rate than before.
            // A device that came back with exclusive control turned off runs
            // shared now: say so when that differs from what was said, and
            // before the rate check, whose refusal is about the rate it runs at.
            notifyStreamNotice();
            if (!verifyDeviceRates()) {
                status_.radio_audio_state = 2;
                radio_lost_reported_ = true;   // the refusal was the report
                return;
            }
            releaseAuxDevicesOfRadio();
            // A reopened device kept for the pass-through may run at a rate
            // the carriers' bands do not fit: a soft rebuild refuses them.
            if (multi_channel_ && !routing_snap_.pass_through.empty() &&
                deviceRateVerdict().verdict == RateVerdict::Refuse)
                onConfigChanged();
            // The transmit stream restarts: the receiver of the first frame
            // after the outage needs a preamble, and the underrun count of
            // the old device is not this one's.
            requestTxPreamble();
            tx_streaming_      = false;
            tx_seen_underruns_ = 0;
            // Samples were lost across the outage, and the ring ran empty in
            // it: the frame alignment is gone.
            holes_ahead_.clear();
            for (auto& c : carriers_) (void)samplesLost(c);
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
    const FlushTinyFloats flush;
    auto tick_start = std::chrono::steady_clock::now();
    if (!modem_) {
        // The automatic rate resolved to 0 at the build: look again every
        // recovery period, quietly, and rebuild when the devices give a rate.
        if (rate_retry_ && ++diag_recovery_counter_ >= RECOVERY_TICK_PERIOD) {
            diag_recovery_counter_ = 0;
            const DeviceRateChoice ch = probeAutomaticRate(nullptr, rate_below_);
            if (ch.rate != 0) {
                rate_retry_ = false;
                notify(QString("The devices now give an automatic rate of %1 Hz; the "
                               "audio is built at that rate.").arg(ch.rate));
                requestFullRebuild();
            }
        }
        return;
    }
    pollUnitPeaks();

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
    rx_gain_db_live_ = rx_gain_db;

    // Per-stage timing. When a tick exceeds 25 ms we log the breakdown so
    // we can see whether TX, RX, or something else is the heavy stage.
    auto now = []{ return std::chrono::steady_clock::now(); };
    auto t0 = now();

    // 2. TX path
    if (tx_enabled_) {
        // Key-on: the carrier was absent for an arbitrary time, so no
        // receiver can still be aligned to the frame grid. The first frame
        // carries a preamble and the periodic cadence restarts from it.
        if (!prev_tx_enabled_) {
            requestTxPreamble();
            for (Carrier& c : carriers_) c.key_up_pending = true;
            // Keying ends the calibration tone, and a pass-through composite
            // is checked for what already sits on the carriers' segments
            // before any carrier goes out.
            if (cal_tone_) cal_tone_->stop();
            beginSpectrumCheck();
        }
        rx_idle_started_ = false;
        if (spec_state_ == SpecState::Measuring || spec_state_ == SpecState::Refused) {
            // Keyed but silent: no frame is made while the check runs, or
            // after it refused. The composite keeps passing through.
            if (passPaced()) mixCarriers(false);
            feedIdleChannel();
        } else {
            processTX();
        }
    } else {
        spec_state_ = SpecState::Idle;
        spec_check_.reset();
        if (prev_tx_enabled_) {
            // TX just transitioned on→off: ramp the carrier down smoothly so
            // the un-key doesn't radiate broadband splatter (issue #5), and
            // stop the transmit clock so no credit accumulates while keyed off.
            if (route_ == PassbandRoute::Summed) {
                for (Carrier& c : carriers_) endCarrierBurst(c);
                // The fade-down tails, zero-padded to the longest. With a
                // pass-through the playback block is the capture's size, and
                // the tails go out in the blocks that follow.
                if (!passPaced()) mixCarriers(true);
            } else {
                modem_->endTransmission();
            }
            pace_started_ = false;
            for (Carrier& c : carriers_) c.tx_credit_samples = 0.0;
        }
        tx_streaming_ = false;
        // With a pass-through the playback never stops, key state or not:
        // the composite goes on, with whatever carrier tail is left added.
        if (passPaced()) mixCarriers(false);
        else toneTick();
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
    publishCalibration();
    for (Carrier& c : carriers_) {
        publishRxStatus(c);
        publishTxChange(c);
    }
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        status_.stream_dropped_packets[i] = streams_.droppedPackets(i);
    }
    status_.audio_dropped_packets = legacy_dropped_packets_;
    {
        // Carrier 2's readout (carrier 1 stays in the fields above and in
        // AppState::stats).
        const Carrier& c2 = carriers_[1];
        CarrierReadout& r = status_.carrier2;
        r.enabled      = c2.enabled;
        r.running      = (c2.link != nullptr);
        r.stats        = c2.stats;
        r.stream_mask  = c2.stream_mask;
        r.level_db     = c2.level_db;
        r.acquisitions = c2.acquisitions;
        if (c2.link) {
            r.tx_mode = c2.link_cfg.tx_mode;
            r.frame_payload_bytes =
                averageFramePayload(c2.link_cfg, c2.link_cfg.tx_mode);
            const CarrierRxStats& st = c2.link->rx().stats();
            r.codewords    = st.codewords - st.codewords_again;
            r.codewords_ok = st.codewords_ok;
        }
    }

    // 4. Push measurements and status to AppState
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.stats = live_stats_;
        // Said on every tick: the source turns out to be mono only after a
        // while, and the form changes with the rate.
        for (size_t i = 0; i < MAX_STREAMS; ++i)
            status_.stream_sent[i] = carrierOfStream(i).link ? streamSentText(streams_.sendState(i)) : std::string();
        state_.engine_status = status_;
        state_.agc_gain_db = agcDisplayDb();
    }
}

// =========================================================================
// TX Path
// =========================================================================

void AudioEngine::generateTestAudio(float* pcm, size_t samples) {
    // The tone is the PROGRAM audio. TX gain is a transmitter output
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
    // Nothing transmits without a link: a configuration the link layer
    // refused was reported when it was refused (buildCarrierLink). The first
    // few skips after each (re)configuration are also logged here, so "TX
    // does nothing" is never silent.
    if (!c1().link || !modem_) {
        if (tx_skip_reports_++ < 3) {
            std::fprintf(stderr,
                "[engine] processTX skipped (no carrier link: the "
                "configuration was refused): link=%d modem=%d\n",
                c1().link ? 1 : 0, modem_ ? 1 : 0);
            std::fflush(stderr);
        }
        // Keyed with every carrier refused, the composite goes on.
        if (passPaced()) mixCarriers(false);
        return;
    }
    {
        // Live edits that need no rebuild (tone level and pitch) are read
        // every tick. What syncConfig repaired is kept from its snapshot: the
        // enabled flag (the reserved eighth stream stays off) and the coding
        // rate (microphone streams run at the capture rate, and a file source
        // was resampled to the snapshot's rate).
        std::lock_guard<std::mutex> lock(state_.mtx);
        for (size_t i = 0; i < MAX_STREAMS; ++i) {
            const bool     enabled = tx_streams_[i].enabled;
            const uint32_t rate    = tx_streams_[i].sample_rate;
            tx_streams_[i]         = state_.stream_configs[i];
            tx_streams_[i].enabled     = enabled;
            tx_streams_[i].sample_rate = rate;
        }
        station_name_ = state_.station_name;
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
    const bool keyed_before = pace_started_;
    if (!pace_started_) {
        pace_started_ = true;
        pace_last_ = t;
        for (Carrier& c : carriers_) c.tx_credit_samples = 0.0;
        tx_drain_seen_ = false;   // the drain watchdog starts over at key-up
    }
    double dt = std::chrono::duration<double>(t - pace_last_).count();
    pace_last_ = t;
    if (dt < 0.0) dt = 0.0;
    if (dt > 0.25) dt = 0.25;   // a stall must not bank a burst

    const bool summed = (route_ == PassbandRoute::Summed);
    // The OFDM rate a carrier's frames are paced at: the converter's on the
    // single-carrier route, the carrier's own on the summed one.
    auto rateOf = [&](const Carrier& c) {
        return static_cast<double>(summed ? c.ofdm.sample_rate : modem_->ofdmRate());
    };
    if (modem_->isLoopback()) {
        // The mix takes only what every running carrier has, so a carrier can
        // wait on the other's frame cadence: the most it may hold is the lead
        // plus the longest frame (preamble included) of each linked carrier,
        // at the device rate.
        size_t mix_bound = tx_lead_samples_;
        if (summed) {
            for (const Carrier& k : carriers_) {
                if (!k.link) continue;
                mix_bound += static_cast<size_t>(std::ceil(
                    static_cast<double>(carrierPreambleSamples(k.link_cfg) +
                                        carrierFrameSamples(k.link_cfg)) *
                    static_cast<double>(modem_->txRate()) / rateOf(k)));
            }
        }
        for (Carrier& c : carriers_) {
            if (!c.link) continue;
            // A held carrier emits nothing and ends its burst, so it stops
            // running in the mix once the lead-out has gone out.
            c.tx_held = injectionBlocked(c) || sendBlocked(c);
            if (c.tx_held) { endCarrierBurst(c); continue; }
            placeTxStream(c);
            const double ofdm_rate = rateOf(c);
            size_t frames = 0;
            c.tx_credit_samples += dt * ofdm_rate;
            // MAX_FRAMES_PER_TICK keeps one tick from emitting an unbounded
            // burst after a stall: dt is clamped to 0.25 s above, which is at
            // most a few frames of the 100 ms the link plans for anyway.
            while (frames < MAX_FRAMES_PER_TICK) {
                const size_t need = c.link->tx().nextFrameSamples();
                if (need == 0 || c.tx_credit_samples < static_cast<double>(need)) break;
                // The mix takes from every running carrier; if it stalls, the
                // pending passband must not grow without bound.
                if (summed) {
                    if (pendingOf(c) >= mix_bound) {
                        if (!c.tx_stall_said) {
                            c.tx_stall_said = true;
                            std::fprintf(stderr,
                                "[engine] carrier %zu: the mix has not taken its "
                                "samples; emission waits\n", c.index + 1);
                            std::fflush(stderr);
                        }
                        break;
                    }
                }
                const size_t n = emitFrame(c);
                if (n == 0) {
                    if (c.tx_mode_refusal_reported || c.tx_frame_fail_reported) {
                        c.tx_held = true;
                        endCarrierBurst(c);
                    }
                    break;
                }
                c.tx_credit_samples -= static_cast<double>(n);
                ++frames;
            }
            // Never more than one lead plus a longest frame of banked credit.
            const double cap = TX_LEAD_SECONDS * ofdm_rate +
                               static_cast<double>(carrierPreambleSamples(c.link_cfg) +
                                                   carrierFrameSamples(c.link_cfg));
            if (c.tx_credit_samples > cap) c.tx_credit_samples = cap;
        }
        if (summed) mixCarriers(false);
        status_.tx_queue_ms = 0.f;
    } else {
        RingBuffer& ring = multi_channel_ ? *mc_tx_ring_ : modem_->txRing();
        // The ring's level and room in device frames (the multi-channel
        // ring holds interleaved frames).
        const size_t rch = multi_channel_ ? pb_ch_ : size_t{1};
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
                if (!tx_gap_said_ && !passPaced()) {
                    tx_gap_said_ = true;
                    notify(QString("The transmitted signal had a hole of %1 ms: the computer was too "
                                   "busy to deliver the next frame in time. Listeners lose what fell "
                                   "into it. Close other programs, or use a shorter frame.")
                               .arg(1000.0 * static_cast<double>(ur - tx_seen_underruns_) /
                                        static_cast<double>(std::max<uint32_t>(1u, modem_->txRate())),
                                    0, 'f', 0));
                }
                tx_gap_last_ = t;
            } else if (tx_gap_said_ && t - tx_gap_last_ >= std::chrono::seconds(60)) {
                tx_gap_said_ = false;   // said again after a minute without one
            }
            tx_seen_underruns_ = ur;
        }
        // Drain watchdog (see tx_drain_seen_): the only way the level can be
        // below the end of the previous tick is the device consuming.
        {
            const size_t level = ring.available() / rch;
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
                                   "sample for %1 s: nothing is going on the "
                                   "air. Check the device, or choose another.")
                               .arg(TX_STALL_SECONDS, 0, 'f', 0));
                }
            }
        }
        // The device plays silence while the first frame is built: that is no hole in a signal
        // that had not begun.
        bool begun = false;
        const auto firstQueued = [this]() {
            if (hw_audio_) tx_seen_underruns_ = hw_audio_->playbackUnderrunFrames();
        };
        for (Carrier& c : carriers_) {
            if (!c.link) continue;
            c.tx_held = injectionBlocked(c) || sendBlocked(c);
            if (c.tx_held) { endCarrierBurst(c); continue; }
            placeTxStream(c);
            const double ratio = static_cast<double>(modem_->txRate()) / rateOf(c);
            size_t frames = 0;
            while (frames < MAX_FRAMES_PER_TICK) {
                // On the summed route the carrier's own converter holds what
                // it has made and the mix has not taken yet.
                const size_t pending = summed ? pendingOf(c) : 0;
                // Room for the frame, and on the modem route for the lead-in
                // a key-up puts ahead of it and the lead-out key-off puts
                // after it (both 0 without the ramp). The summed route's
                // converters ramp inside their own pending buffer.
                const size_t margin = summed
                    ? static_cast<size_t>(modem_p_.tx_ramp_samples) + 64
                    : modem_->txLeadInSamples() + modem_->txLeadOutSamples();
                const size_t need = static_cast<size_t>(std::ceil(
                    static_cast<double>(c.link->tx().nextFrameSamples()) * ratio))
                    + margin;
                if (passPaced()) {
                    // The playback block is the capture's size: the carrier
                    // stays ahead of it by the lead, whatever the ring holds.
                    if (pending >= captured_this_tick_ + tx_lead_samples_) break;
                } else {
                    if (ring.available() / rch + pending >= tx_lead_samples_) break;
                    if (ring.space() / rch < need + pending) break;
                }
                if (emitFrame(c) == 0) {
                    if (c.tx_mode_refusal_reported || c.tx_frame_fail_reported) {
                        c.tx_held = true;
                        endCarrierBurst(c);
                    }
                    break;
                }
                ++frames;
                begun = begun || !tx_streaming_;
                tx_streaming_ = true;
                if (begun && !summed && frames == 1) firstQueued();
            }
        }
        if (summed) {
            mixCarriers(false);
            if (begun) firstQueued();
        }
        // The queue has to last from this look at it to the end of the next tick's frames. How long
        // that takes depends on the computer, on what else runs there, and on how many frames
        // one tick builds, so it is measured and the lead follows it.
        if (keyed_before) {
            const double took = dt + std::chrono::duration<double>(engineNow() - t).count();
            tx_service_s_ = std::max(took, tx_service_s_ * std::exp2(-dt / 60.0));
            tx_lead_samples_ = static_cast<size_t>(
                std::clamp(2.0 * tx_service_s_, TX_LEAD_SECONDS, kTxLeadMaxSeconds) *
                static_cast<double>(modem_->txRate()));
        }
        tx_ring_level_ = ring.available() / rch;
        status_.tx_queue_ms = 1000.f * static_cast<float>(tx_ring_level_) /
                              static_cast<float>(std::max<uint32_t>(1u, modem_->txRate()));
    }
}

void AudioEngine::pumpAudioSources(double seconds, uint32_t stream_mask, double still_due_s) {
    if (!(seconds > 0.0)) return;

    // The capture devices the masked streams read: a device none of them
    // uses is another carrier's to read.
    std::set<std::string> mic_keys;
    for (size_t id = 0; id < MAX_STREAMS; ++id) {
        const StreamConfig& sc = tx_streams_[id];
        if (((stream_mask >> id) & 1u) && sc.enabled &&
            sc.source == StreamAudioSource::Microphone)
            mic_keys.insert(micKey(sc));
    }

    // Microphones: each device is read ONCE per frame and every stream on
    // it gets the same samples (a shared ring used to be split between its
    // readers, each getting part of the audio). The capture clock is not
    // the transmit clock, so the queued capture is bounded: beyond one
    // frame plus 100 ms the oldest samples are dropped, and a capture that
    // runs short leaves a short silence rather than stalling transmission.
    for (auto& kv : mic_captures_) {
        MicCapture& mc = kv.second;
        mc.frame.clear();
        if (!mc.ring || mic_keys.count(kv.first) == 0) continue;
        mc.pump_frac += seconds * static_cast<double>(kAudioSampleRate);
        const size_t n = static_cast<size_t>(mc.pump_frac);
        mc.pump_frac -= static_cast<double>(n);
        // What the rest of the frame will still read is not late either.
        const size_t lead = kAudioSampleRate / 10 +
            static_cast<size_t>(std::ceil(still_due_s * static_cast<double>(kAudioSampleRate)));
        // All counts are whole frames of the ring's channel count.
        const size_t ring_ch = std::max<uint32_t>(mc.channels, 1u);
        size_t avail = mc.ring->available() / ring_ch;
        if (avail > n + lead) {
            std::vector<float> discard(std::min<size_t>(avail - n - lead, 4096) * ring_ch);
            while (avail > n + lead) {
                const size_t k = mc.ring->read(
                    discard.data(),
                    std::min(discard.size() / ring_ch, avail - n - lead) * ring_ch) / ring_ch;
                if (k == 0) break;
                avail -= k;
            }
        }
        mc.frame.assign(n * ring_ch, 0.f);
        mc.ring->read(mc.frame.data(), std::min(n, avail) * ring_ch);
        if (ecfg_.test_mic) {
            // Mixed down as a device opened with one channel mixes it.
            std::vector<float> lr(2 * n);
            ecfg_.test_mic(lr.data(), n);
            for (size_t i = 0; i < n; ++i) {
                if (ring_ch == 2) {
                    mc.frame[2 * i] = lr[2 * i];
                    mc.frame[2 * i + 1] = lr[2 * i + 1];
                } else {
                    mc.frame[i] = 0.5f * (lr[2 * i] + lr[2 * i + 1]);
                }
            }
        }
    }

    std::vector<float> pcm;
    for (size_t id = 0; id < MAX_STREAMS; ++id) {
        if (!((stream_mask >> id) & 1u)) continue;
        const StreamConfig& sc = tx_streams_[id];
        if (!sc.enabled) continue;
        const size_t ch = (sc.channels == 2) ? 2 : 1;

        if (sc.source == StreamAudioSource::Microphone) {
            auto it = mic_captures_.find(micKey(sc));
            if (it == mic_captures_.end()) continue;   // reported at open
            const MicCapture& mc = it->second;
            const uint32_t ring_ch = std::max<uint32_t>(mc.channels, 1u);
            if (ring_ch == 2) {
                phase_watch_[id].push(mc.frame.data(), mc.frame.size() / 2, kAudioSampleRate);
                warnIfCancels(id, phase_watch_[id].cancels());
            }
            captureToStream(mc.frame.data(), mc.frame.size() / ring_ch, ring_ch,
                            static_cast<unsigned>(ch), pcm);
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
            // Loop the WAV. It was loaded in the stream's channel count.
            const size_t frames = fs.samples.size() / fs.channels;
            for (size_t i = 0; i < n; ++i) {
                for (size_t c = 0; c < ch; ++c)
                    pcm[i * ch + c] = fs.samples[fs.pos * fs.channels + std::min<size_t>(c, fs.channels - 1)];
                fs.pos = (fs.pos + 1) % frames;
            }
        } else if (sc.source == StreamAudioSource::TestTone) {
            const float fs = static_cast<float>(sc.sample_rate);
            const float dphi = 2.f * static_cast<float>(M_PI) * sc.tone_freq_hz / fs;
            for (size_t i = 0; i < n; ++i) {
                const float v = sc.tone_amplitude * std::sin(stream_tone_phase_[id]);
                stream_tone_phase_[id] += dphi;
                if (stream_tone_phase_[id] > 2.f * static_cast<float>(M_PI))
                    stream_tone_phase_[id] -= 2.f * static_cast<float>(M_PI);
                pcm[i * ch] = v;
            }
            // A stereo stream has 1.5 times the set tone on the right, so
            // that left, right, and crossed channels can be told apart.
            if (ch == 2) {
                float& phase = stream_tone_phase_right_[id];
                for (size_t i = 0; i < n; ++i) {
                    pcm[2 * i + 1] = sc.tone_amplitude * std::sin(phase);
                    phase += 1.5f * dphi;
                    if (phase > 2.f * static_cast<float>(M_PI))
                        phase -= 2.f * static_cast<float>(M_PI);
                }
            }
        }
        // Silence (and a File source that failed to load) stays zeros.
        streams_.pushTX(id, pcm.data(), pcm.size());
        if (ch == 2) {
            phase_watch_[id].push(pcm.data(), n, sc.sample_rate);
            warnIfCancels(id, phase_watch_[id].cancels());
        } else if (sc.source == StreamAudioSource::File) {
            warnIfCancels(id, file_sources_[id] && file_sources_[id]->cancels);
        }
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

void AudioEngine::warnIfCancels(size_t id, bool cancels) {
    if (!cancels) {
        phase_said_[id] = false;
        return;
    }
    // A stereo stream also goes as mono when its rate is too low for two.
    if (phase_said_[id] || streams_.sendsStereo(1u << id)) return;
    phase_said_[id] = true;
    notify(QString("Stream %1: left and right are in opposite phase, and the stream is sent in "
                   "mono, where they cancel. Send it in stereo, or correct the source.")
               .arg(static_cast<qulonglong>(id)));
}

TxFeedPlan makeTxFeedPlan(const CarrierLinkConfig& cfg, uint8_t mode, double opus_frame_s, int layer) {
    const std::string why = carrierModeProblem(cfg, mode);
    if (!why.empty()) throw std::invalid_argument(why);
    const AirModeInfo    info = airModeInfo(linkModeOfLayer(mode, layer));
    const AirInterleaver il   = airInterleaver(cfg.air.plan, info, AirFraming::Broadcast);
    const uint64_t       SD   = cfg.air.frame.cells_per_frame;
    const AirPeriod      per  = airPeriod(info, cfg.air.frame.superframe_cells);
    if (!il.ok)  throw std::invalid_argument(il.reason);
    if (!per.ok) throw std::invalid_argument(per.reason);
    static_assert(!kAirPreambleRestarts, "the codeword grid is laid out over a whole superframe here");

    // The frame that holds the first cell of a codeword takes its container; a
    // dense mode builds a block of K_b codewords at the block's first cell.
    TxFeedPlan plan;
    const uint64_t group = il.kind == AirInterleaverKind::Convolutional ? 1 : il.K_b;
    const uint64_t words = per.F + (per.tail == AirTail::Shortened ? 1 : 0);
    for (uint64_t i = 0; i < words; ++i) {
        const size_t f = static_cast<size_t>(i / group * group * info.C / SD);
        plan.taken[f] += static_cast<uint32_t>(i < per.F ? info.B_full : per.B_sh);
    }

    std::array<uint64_t, kAirSuperframeFrames> length{};   // samples, preamble included
    uint64_t air = 0, bytes = 0;
    for (size_t f = 0; f < length.size(); ++f) {
        length[f] = carrierFrameSamples(cfg) +
                    (carrierPreambleBefore(cfg, f) ? carrierPreambleSamples(cfg) : 0);
        air   += length[f];
        bytes += plan.taken[f];
    }
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    plan.bytes_per_second = static_cast<double>(bytes) * fs / static_cast<double>(air);

    // The backlog of a source at exactly that rate, in units of 1/air bytes so
    // that it stays whole. The first superframe brings it to its steady state,
    // the second is kept.
    const uint64_t slack = static_cast<uint64_t>(std::ceil(plan.bytes_per_second * opus_frame_s));
    uint64_t wait = 0, since = 0, longest = 0;
    uint32_t empty = 0;
    for (size_t k = 0; k < 2 * length.size(); ++k) {
        const size_t f = k % length.size();
        wait  += bytes * length[f];
        if (k >= length.size())
            plan.allowed[f] = std::max(plan.taken[f], static_cast<uint32_t>((wait + air - 1) / air)) +
                              static_cast<uint32_t>(slack);
        const uint64_t out = air * plan.taken[f];
        wait = wait > out ? wait - out : 0;
        if (plan.taken[f] != 0) {
            longest = std::max(longest, since);
            since = 0;
            empty = 0;
        } else {
            plan.empty_frames = std::max(plan.empty_frames, ++empty);
        }
        since += length[f];
    }
    plan.longest_wait_s = static_cast<double>(longest) / fs;
    return plan;
}

size_t AudioEngine::weakFeedCap(Carrier& c) {
    (void)feedPlanOf(c);
    return c.weak_feed.allowed[c.link->tx().frameCounter()];
}

const TxFeedPlan& AudioEngine::feedPlanOf(Carrier& c) {
    const uint8_t mode = c.link->tx().mode();
    if (c.feed_mode == static_cast<int>(mode)) return c.feed;
    double opus_s = 0.0;
    if (streams_.activeCount() > 0) {
        for (size_t i = 0; i < MAX_STREAMS; ++i)
            if (tx_streams_[i].enabled && ((c.stream_mask >> i) & 1u))
                opus_s = std::max(opus_s, static_cast<double>(tx_streams_[i].frame_ms) / 1000.0);
    } else if (opus_enc_) {
        opus_s = static_cast<double>(opus_enc_->config().frame_ms) / 1000.0;
    }
    c.feed      = makeTxFeedPlan(c.link_cfg, mode, opus_s);
    c.weak_feed = isLayered(mode) ? makeTxFeedPlan(c.link_cfg, mode, opus_s, 1) : TxFeedPlan{};
    c.feed_mode = mode;
    return c.feed;
}

void AudioEngine::feedFrameAudio(Carrier& c, double frame_s) {
    // An input ring of a stream holds half a second of stereo.
    constexpr double SLICE_S = 0.1;
    double left = frame_s;
    while (left > 0.0) {
        const double slice = std::min(left, SLICE_S);
        left -= slice;
        pumpAudioSources(slice, c.stream_mask, left);
        queueTxPackets(c);
    }
}

void AudioEngine::queueTxPackets(Carrier& c) {
    CarrierTx& tx = c.link->tx();
    // The frame about to be emitted carries tx.framePayloadBytes() (headers
    // included); what the queue already holds counts against it. A packet may
    // continue in the next frame (LinkPacketizer), so the last packet pushed
    // may take the budget past zero; once it is spent nothing more is pushed
    // and the audio stays in the input ring for the next frame (see
    // MultiStreamCoordinator). The queue holds at most one frame plus the
    // tail of one packet after the frame is built, and the latency stays
    // bounded.
    // A frame can take nothing while audio comes, so
    // the audio waits in the queue, as packets, up to the feed plan's bound for
    // this frame; the input rings then never have to hold it.
    // A message of the service descriptor sets the queue back by its length,
    // until the margin of the plan has made up for it.
    const size_t cap    = feedPlanOf(c).allowed[tx.frameCounter()] + c.service_bytes;
    const size_t queued = tx.queuedBytes();
    if (queued >= cap) return;
    size_t budget = cap - queued;
    // The weak layer of a layered mode, for the Sides.
    const LinkMode* mode = linkMode(tx.mode());
    const bool layered = mode && mode->hierarchy != 0;
    size_t weak_budget = 0;
    if (layered) {
        const size_t weak_cap = weakFeedCap(c);
        weak_budget = weak_cap - std::min(weak_cap, tx.queuedBytes(1));
    }
    const auto spend = [](size_t& left, size_t n) {
        const size_t cost = n + kLinkPacketOverheadBytes;
        left = cost >= left ? 0 : left - cost;
    };
    const auto note = [&](uint8_t stream, const uint8_t* data, size_t n, bool side = false) {
        c.sent_log.push_back({packetKey(stream, data, n),
                              std::chrono::duration<double>(engineNow().time_since_epoch()).count(), stream, side});
        if (c.sent_log.size() > SENT_LOG_PACKETS) {
            c.sent_log.pop_front();
            ++c.sent_first;
        }
        if (stream < MAX_STREAMS)
            c.sent_packets[stream].fetch_add(1, std::memory_order_relaxed);
    };
    const auto pushed = [&](uint8_t stream, bool ok) {
        if (!ok) {
            // A stream the link cannot carry (stream 7 is reserved for the
            // service descriptor): say so once, never drop it silently.
            if (!tx_push_refused_reported_) {
                tx_push_refused_reported_ = true;
                notify(QString("The link refused a packet of stream %1 (stream 7 "
                               "is reserved, the rest are limited to %2 bytes a "
                               "packet): that audio is not transmitted.")
                           .arg(static_cast<unsigned>(stream) + 1)
                           .arg(static_cast<qulonglong>(kLinkMaxPacketBytes)));
            }
        }
        return ok;
    };
    const auto take = [&](uint8_t stream, const uint8_t* data, size_t n) {
        if (budget == 0 || !pushed(stream, tx.push(stream, data, n))) return false;
        spend(budget, n);
        note(stream, data, n);
        return true;
    };
    // The Side goes ahead of its Mid in one layer, or into the weak layer.
    const auto takePair = [&](uint8_t stream, const StereoFrame& f, double opus_frame_s) {
        const CarrierPairPush got = tx.pushPair(stream, f.mid.data(), f.mid.size(), f.side.data(),
                                                f.side.size(), f.pair, opus_frame_s, f.waiting_s);
        if (!pushed(stream, got != CarrierPairPush::Refused)) return false;
        spend(layered ? weak_budget : budget, f.side.size());
        spend(budget, f.mid.size());
        if (got == CarrierPairPush::Both) note(stream, f.side.data(), f.side.size(), layered);
        note(stream, f.mid.data(), f.mid.size());
        return true;
    };

    if (streams_.activeCount() > 0) {
        streams_.encodeIntoPackets(
            [&](size_t, size_t side) { return budget > 0 && (side == 0 || !layered || weak_budget > 0); },
            take, takePair, c.stream_mask);
        return;
    }

    // The engine's own codec (no stream enabled), carrier 1 only.
    if (c.index != 0 || !opus_enc_) return;
    const size_t F = opus_enc_->config().frameSamples();
    if (F == 0) return;
    size_t pos = 0;
    std::vector<uint8_t> pkt;
    while (legacy_pcm_.size() - pos >= F) {
        // Defer, don't drop: once the budget is spent the audio waits.
        if (budget == 0) break;
        if (opus_enc_->encode(legacy_pcm_.data() + pos, pkt) &&
            !take(0, pkt.data(), pkt.size())) {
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

size_t AudioEngine::emitFrame(Carrier& c) {
    if (!c.link || !modem_) return 0;
    const bool summed = (route_ == PassbandRoute::Summed);
    if (summed && !c.tx_chan) return 0;
    CarrierTx& tx = c.link->tx();

    // Mode of this frame (test override or the configured one). A
    // change switches the transmitter only; the receiver learns it from the
    // signal.
    const int mode = nextTxMode(c);
    if (mode < 0 || (mode != tx.mode() && !tx.setMode(static_cast<uint8_t>(mode)))) {
        if (!c.tx_mode_refusal_reported) {
            c.tx_mode_refusal_reported = true;
            if (mode >= 0 && linkMode(static_cast<uint8_t>(mode))) {
                notify(QString("Transmit mode %1 does not fit the frame of "
                               "this configuration: nothing is transmitted "
                               "until it is changed.")
                           .arg(QString::fromStdString(linkModeName(static_cast<uint8_t>(mode)))));
            } else {
                notify("The transmit modulation and code rate are not a mode of "
                       "this air interface: nothing is transmitted until they "
                       "are changed.");
            }
        }
        return 0;
    }
    c.tx_mode_refusal_reported = false;
    if (c.announced_mode >= 0 && tx.pendingMode() < 0 && tx.mode() == c.announced_mode) {
        tx.setAnnounce(false);
        c.announced_mode = -1;
        c.leaving_modes.clear();
        c.plan_modes     = {tx.mode()};
        if (c.index < judged_plans_.size()) {
            judged_plans_[c.index].modes        = {tx.mode()};
            judged_plans_[c.index].highest_mode = tx.mode();
        }
        allocateAudio(c);
    }
    if (c.announced_mode < 0 && filterReady(c.tx_filter_next)) {
        const ChannelFilterPlan p = c.tx_filter_next.plan.get();
        if (c.tx_filter_next.mode == tx.mode() && p.ok) setTxFilter(c, c.tx_filter_next.asked, p);
    }

    // The first frame of a burst starts with a preamble: the channelizer's
    // lead-in repeats the short training block, so it needs one.
    if (summed && c.key_up_pending && !tx.nextFrameHasPreamble())
        tx.markDiscontinuity();
    const bool   with_preamble = tx.nextFrameHasPreamble();
    const size_t frame_len     = tx.nextFrameSamples();
    const double frame_s       = static_cast<double>(frame_len) /
                                 static_cast<double>(summed ? c.ofdm.sample_rate
                                                            : modem_->ofdmRate());

    sendService(c);

    // ---- 1. The audio due during this frame, then the packets ----
    // The frame is built completely before anything is queued: a frame is
    // either on the air complete or not at all.
    feedFrameAudio(c, frame_s);

    // ---- 2. The frame (preamble when due, codewords) ----
    ComplexBuf burst;
    burst.reserve(frame_len);
    // Read before the transmitter moves on to the next frame.
    const uint8_t  counter    = tx.frameCounter();
    const uint8_t  sent_mode  = tx.mode();
    const uint64_t superframe = tx.superframe();
    const size_t appended = tx.emitFrame(burst);
    {
        const size_t q = tx.queuedBytes();
        if (q > c.tx_queue_peak_bytes.load(std::memory_order_relaxed))
            c.tx_queue_peak_bytes.store(q, std::memory_order_relaxed);
    }
    if (appended == 0 || burst.size() != frame_len) {
        // The receiver cuts frames by the same geometry; a burst of another
        // length would put every later frame boundary in the wrong place for
        // the far end. It is an internal inconsistency, so nothing is sent
        // and the user is told.
        if (!c.tx_frame_fail_reported) {
            c.tx_frame_fail_reported = true;
            notify(QString("The transmitter built %1 samples where %2 were "
                           "planned: frames are not being sent.")
                       .arg(static_cast<qulonglong>(burst.size()))
                       .arg(static_cast<qulonglong>(frame_len)));
        }
        return 0;
    }
    c.tx_frame_fail_reported = false;

    // ---- 5. TX gain on the transmitted signal ----
    // Upconversion is linear, so scaling the baseband scales the passband
    // the soundcard receives by exactly the same factor.
    const float gain = std::pow(10.f, carrierGainDb(c) / 20.f);
    if (gain != 1.f) {
        for (auto& s : burst) s *= gain;
    }

    // ---- 6. Transmitted-passband tap: spectrum, scope, TX meter ----
    if (c.index == 0) {   // the display taps and the TX meter show carrier 1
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
        if (!hw_audio_ || hw_audio_->isRunning()) {
            std::lock_guard<std::mutex> lock(state_.mtx);
            state_.tx_meter.update(tx_rms_db, static_cast<float>(frame_s));
        }
        live_stats_.papr_tx_db   = (bb_power > 1e-20f)
            ? 10.f * std::log10(bb_peak / bb_power) : 0.f;
        // On the summed route the peak of the sum is what the device gets:
        // mixCarriers() sets it.
        if (!summed) {
            live_stats_.tx_peak_dbfs = tx_peak_db;
            live_stats_.tx_clipping  = (tx_peak_db >= -0.1f);
        }
    }

    // ---- 7. Loopback channel ----
    // (The complex-baseband noise does not apply to the summed route, whose
    // loopback is the real passband: AudioEngineConfig::loopback_channel.)
    if (!summed && modem_->isLoopback() && ecfg_.loopback_snr >= 0.f) {
        applyLoopbackAWGN(burst, c);
    }

    // ---- 8. Queue ----
    if (summed) {
        // The carrier's channelizer holds what it makes in tx_pending until
        // mixCarriers() takes it; the vector grows, so nothing is cut here.
        if (c.key_up_pending) {
            c.tx_chan->keyUp();
            c.burst_starts.fetch_add(1, std::memory_order_relaxed);
            c.key_up_pending = false;
        }
        if (routes_tx_[c.index].kind == RouteKind::IQ)
            c.tx_chan->process(burst.data(), burst.size(), c.tx_pending_iq);
        else
            c.tx_chan->process(burst.data(), burst.size(), c.tx_pending);
    } else {
        const size_t wrote = modem_->transmit(burst);
        const double expect = static_cast<double>(burst.size()) *
                              static_cast<double>(modem_->txRate()) /
                              static_cast<double>(modem_->ofdmRate());
        // wrote counts the lead-in of a key-up, so it is never below the
        // frame's own samples; a resampled frame may round by a sample.
        if (static_cast<double>(wrote) + 2.0 < expect) {
            // The pacing only emits a frame the queue has room for, so this
            // is an internal inconsistency, not a symptom of a device that
            // stopped draining: then the queue sits at its lead and the
            // pacing stops emitting before it fills (processTX's drain
            // watchdog reports that). Say so once per configuration.
            if (tx_short_writes_++ == 0) {
                notify(QString("A frame did not fit the transmit queue (%1 of "
                               "%2 samples written): the on-air signal was "
                               "cut.")
                           .arg(static_cast<qulonglong>(wrote))
                           .arg(static_cast<qulonglong>(std::llround(expect))));
            }
        }
    }

    // ---- 9. Bookkeeping ----
    if (c.index == 0) {
        std::lock_guard<std::mutex> lk(tx_log_mtx_);
        if (tx_log_.size() >= TX_LOG_SIZE) tx_log_.erase(tx_log_.begin());
        TxFrameRecord rec;
        rec.frame_number = c.frame_number;
        rec.preamble     = with_preamble;
        rec.superframe   = superframe;
        rec.counter      = counter;
        if (const LinkMode* lm = linkMode(sent_mode)) {
            rec.modulation = lm->mod;
            rec.fec        = lm->rate;
        }
        tx_log_.push_back(rec);
    }
    statsOf(c).frames_tx++;
    c.frame_number++;
    return burst.size();
}

bool AudioEngine::isLayered(int mode) {
    const LinkMode* m = mode >= 0 ? linkMode(static_cast<uint8_t>(mode)) : nullptr;
    return m && m->hierarchy != 0;
}

StereoDecoder::Hold AudioEngine::holdPairs(Carrier& c, bool on) {
    StereoDecoder::Hold hold;
    if (on) hold = [cfg = c.link_cfg](double opus_frame_s) { return pairHoldPackets(cfg, opus_frame_s); };
    c.holds_pairs = on;
    // A stream on no carrier counts with carrier 1.
    streams_.setHold(streamsHeardOn(c), hold);
    return hold;
}

void AudioEngine::takePackets(Carrier& c, std::vector<LinkPacket>& packets) {
    // What the receiver learned since about packets it gave out before.
    PairAmendment later;
    while (c.link->rx().popAmended(later)) {
        const auto p = std::find_if(packets.begin(), packets.end(),
                                    [&](const LinkPacket& q) { return q.tag == later.packet.tag; });
        if (p != packets.end()) {
            p->role       = later.packet.role;
            p->pair_known = later.packet.pair_known;
            p->pair       = later.packet.pair;
        } else {
            streams_.amend(later.stream, later.packet);
            if (c.index == 0 && opus_dec_) opus_dec_->amend(later.packet);
        }
    }
    // Lost audio is concealed at the gaps it left, in equal parts: the
    // redundancy that fills it is in the packet after the gap. The weak layer's
    // gaps are Sides, which have no time of their own.
    size_t gaps = 0;
    for (const LinkPacket& p : packets) gaps += p.gap_before && p.layer == 0;
    // A frame's packets come strong layer first, and its Sides have to be in the
    // queue before its Mids push others out.
    for (auto from = packets.begin(); from != packets.end();) {
        const auto weak = std::find_if(from, packets.end(), [](const LinkPacket& p) { return p.layer != 0; });
        const auto to   = std::find_if(weak, packets.end(), [](const LinkPacket& p) { return p.layer == 0; });
        for (auto p = weak; p != to; ++p) deliverPacket(c, *p);
        // A container, or the frames held while Acquiring, can bring more audio
        // at once than a stream's ring holds: one packet at a time, and the ring
        // is emptied into the stream's monitor lane in between.
        for (auto p = from; p != weak; ++p) {
            c.strong_idle_s = 0.0;
            if (p->gap_before) {
                const double part = c.lost_audio_s / static_cast<double>(gaps--);
                c.lost_audio_s -= part;
                audioLost(c, part);
            }
            deliverPacket(c, *p);
            drainPlayback();
        }
        from = to;
    }
}

uint64_t AudioEngine::packetKey(uint8_t stream, const uint8_t* data, size_t n) {
    uint64_t h = (14695981039346656037ull ^ stream) * 1099511628211ull;   // FNV-1a
    for (size_t i = 0; i < n; ++i) h = (h ^ data[i]) * 1099511628211ull;
    return h;
}

void AudioEngine::noteReceivedPacket(Carrier& c, const LinkPacket& p, LatencySum& sum) {
    if (p.stream >= c.sent_next.size()) return;
    constexpr size_t kNone = static_cast<size_t>(-1);
    const uint64_t key  = packetKey(p.stream, p.data.data(), p.data.size());
    const bool     side = p.layer != 0;
    uint64_t&      next = (side ? c.sent_next_side : c.sent_next)[p.stream];
    size_t at = kNone;
    // The packets of a stream arrive in the order they were sent in, those of
    // each layer.
    if (next >= c.sent_first)
        for (size_t i = static_cast<size_t>(next - c.sent_first); i < c.sent_log.size(); ++i) {
            if (c.sent_log[i].stream != p.stream || c.sent_log[i].side != side) continue;
            if (c.sent_log[i].key == key) at = i;
            break;
        }
    if (at == kNone) {
        if (p.data.size() < 8) return;    // a pause of the codec: the same from every station
        for (size_t i = 0; i < c.sent_log.size(); ++i) {
            if (c.sent_log[i].key != key) continue;
            if (at != kNone) return;      // sent more than once, as in silence: tells nothing
            at = i;
        }
    }
    c.own_signal = at != kNone;
    if (at == kNone) {
        next = 0;
        statsOf(c).rt_latency_ms = 0.f;
        sum = LatencySum{};
        return;
    }
    next = c.sent_first + at + 1;
    sum.s += std::chrono::duration<double>(engineNow().time_since_epoch()).count() - c.sent_log[at].at_s;
    ++sum.n;
}

void AudioEngine::applyLoopbackAWGN(ComplexBuf& burst, const Carrier& c) {
    // Es/N0 as the test gates define it (data-carrier symbol energy over
    // the in-band noise density; see AudioEngineConfig::loopback_snr). The
    // modulator's IFFT is normalized by 1/N and the receiver's FFT is not, so a data
    // carrier arrives at the demodulator with exactly the energy of its
    // (unit-average-energy) constellation point times the TX gain squared,
    // and complex white noise of variance s2 per sample puts N·s2 into every
    // FFT bin. Hence s2 = Es / (N · Es/N0), per sample of the WHOLE burst —
    // preamble and codeword see the same channel. Each sample is
    // noised once, here; the previous path re-noised whatever the receiver
    // had not drained yet on every tick (3 dB of unearned penalty on any
    // backlog) and measured its "signal power" over samples that already
    // held earlier noise.
    const float esn0 = std::pow(10.f, ecfg_.loopback_snr / 10.f);
    const float g    = std::pow(10.f, carrierGainDb(c) / 20.f);
    const float es   = g * g;
    const float N    = static_cast<float>(std::max<size_t>(1, c.ofdm.fft_size));
    const float var  = es / (N * esn0);
    std::normal_distribution<float> dist(0.f, std::sqrt(0.5f * var));
    for (auto& s : burst) s += ComplexSample(dist(awgn_rng_), dist(awgn_rng_));
}

// =========================================================================
// RX Path
// =========================================================================

void AudioEngine::setAgcLock(Carrier& c, bool on) {
    if (!modem_ || on == c.agc_lock_state) return;
    if (c.rx_chan) c.rx_chan->lockAgc(on);
    else           modem_->agcLock(on);
    c.agc_lock_state = on;
}

void AudioEngine::recordFrameOutcome(Carrier& c, bool ok) {
    c.fer_display.push(ok);
    c.fer_sync.push(ok);
}

void AudioEngine::updateRxMeasurements(Carrier& c) {
    if (!c.link) return;
    CarrierRx& rx = c.link->rx();

    // Post-FEC frame-error rate over the recent window; the lifetime
    // counters stay in frames_ok / frames_bad.
    if (!c.fer_display.empty()) statsOf(c).ber_estimate = c.fer_display.fer();

    // SNR from the preamble's channel estimate. The EVM is set per frame
    // from the frame's own cells (processRX).
    statsOf(c).snr_db = rx.snrDb();

    // Carrier offset being corrected (the preamble derotation plus what the
    // phase tracker follows), and the clock offset as a rate, both as the
    // carrier receiver itself reports them (it runs the SFO loop when AFC is
    // on and measures the drift otherwise).
    statsOf(c).integer_cfo_bins = rx.demodulator().lastIntegerCFO();
    statsOf(c).cfo_total_hz     = rx.cfoHz();
    statsOf(c).clock_ppm        = rx.clockPpm();
}

void AudioEngine::feedIdleChannel() {
    // The summed route's loopback is the real passband: while nobody
    // transmits it carries silence (and the channel model's noise), so a
    // receiver sees the gap between bursts instead of the next burst
    // following the last one without a break.
    const bool summed = (route_ == PassbandRoute::Summed);
    if (!ecfg_.loopback_idle_channel || !modem_ || !modem_->isLoopback() ||
        (!summed && !modem_p_.complex_loopback)) {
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
    rx_idle_credit_ += dt * static_cast<double>(summed ? modem_->txRate() : modem_->ofdmRate());
    const size_t n = static_cast<size_t>(rx_idle_credit_);
    if (n == 0) return;
    rx_idle_credit_ -= static_cast<double>(n);
    if (summed) {
        // A sounding calibration tone is the playback; its block feeds the loopback.
        if (cal_tone_ && cal_tone_->active()) return;
        if (multi_channel_) {
            // The playback block of a pass-through already feeds the loopback.
            if (passPaced() || !mc_loop_ring_) return;
            const std::vector<float> silence(n * cap_ch_, 0.f);
            (void)ringWriteWholeFrames(*mc_loop_ring_, silence.data(), n, cap_ch_);
            return;
        }
        const std::vector<float> silence(n, 0.f);
        modem_->transmitRaw(silence.data(), n);
        return;
    }

    // The channel while nobody transmits: the loopback noise (as in
    // applyLoopbackAWGN) or silence when the loopback is noiseless.
    ComplexBuf idle(n, ComplexSample(0.f, 0.f));
    if (ecfg_.loopback_snr >= 0.f) {
        const float esn0 = std::pow(10.f, ecfg_.loopback_snr / 10.f);
        const float g    = std::pow(10.f, tx_gain_db_ / 20.f);
        const float N    = static_cast<float>(std::max<size_t>(1, c1().ofdm.fft_size));
        const float var  = g * g / (N * esn0);
        std::normal_distribution<float> dist(0.f, std::sqrt(0.5f * var));
        for (auto& s : idle) s = ComplexSample(dist(awgn_rng_), dist(awgn_rng_));
    }
    modem_->transmit(idle);
}

std::vector<RingBuffer*> AudioEngine::monitorRings() const {
    std::vector<RingBuffer*> rings;
    for (const auto& lane : monitor_) rings.push_back(lane.ring.get());
    return rings;
}

size_t AudioEngine::readMonitorFrames(float* lr, size_t frames) {
    const std::vector<RingBuffer*> rings = monitorRings();
    std::vector<float> scratch(2 * frames);
    return ringsReadMixedFrames(rings.data(), rings.size(), lr, frames, scratch.data());
}

void AudioEngine::paceMonitorForTest(size_t id, double ppm, size_t spare) {
    pumpMonitor();
    MonitorLane& lane = monitor_[id];
    lane.low_from = std::chrono::duration<double>(engineNow().time_since_epoch()).count();
    lane.paced = true;
    lane.pace.setStep(1.0 + ppm * 1e-6);
    lane.spare = spare;
}

void AudioEngine::queueMonitorForTest(size_t id, const float* lr, size_t frames) {
    queueMonitor(id, lr, frames);
    pumpMonitor();
}

size_t AudioEngine::readMonitor(float* out, size_t n) {
    std::vector<float> lr(2 * n);
    const size_t most = readMonitorFrames(lr.data(), n);
    framesToDevice(lr.data(), n, out, 1);
    return most;
}

size_t AudioEngine::monitorBacklog() const {
    size_t most = 0;
    for (const auto& w : monitor_waiting_) most = std::max(most, w.load(std::memory_order_relaxed));
    return most;
}

const AudioEngine::Carrier& AudioEngine::carrierHeard(size_t id) const {
    return id < heard_on_.size() && heard_on_[id] >= 0 ? carriers_[static_cast<size_t>(heard_on_[id])]
                                                       : carrierOfStream(id);
}

const AudioEngine::Carrier& AudioEngine::carrierOfStream(size_t id) const {
    for (const Carrier& c : carriers_)
        if (c.link && ((c.stream_mask >> id) & 1u)) return c;
    return carriers_[0];
}

void AudioEngine::pumpMonitor() {
    constexpr double kLate = 0.1;   // s: what a late tick may take
    constexpr double kStartMargin = 0.03;   // s: a packet and a tick
    constexpr double kStartWithin = 0.25;   // s: an end shorter than the cushion is played, too
    const double now = std::chrono::duration<double>(engineNow().time_since_epoch()).count();
    for (size_t id = 0; id < monitor_.size(); ++id) {
        MonitorLane& lane = monitor_[id];
        if (!lane.ring) continue;
        const Carrier& c = carrierHeard(id);
        // The first packets after a lock come one by one, as do those that leave
        // a pair hold: played at once, they would run out before the next.
        if (lane.ring->available() == 0 && !lane.wait.empty()) {
            if (lane.start_by == 0.0) lane.start_by = now + kStartWithin;
            const double held = static_cast<double>(lane.waiting()) / static_cast<double>(kAudioSampleRate);
            if (held < c.rx_wait_s + kStartMargin && now < lane.start_by) {
                monitor_waiting_[id].store(lane.waiting(), std::memory_order_relaxed);
                lane.low      = SIZE_MAX;
                lane.low_from = now;
                continue;
            }
        }
        lane.start_by = 0.0;
        if (lane.waiting() < static_cast<size_t>(kStartMargin * static_cast<double>(kAudioSampleRate)))
            bridgeLane(id, c);
        // Moved in large pieces: the front of a long queue is not cheap to take off.
        const size_t n = std::min(lane.ring->space(), lane.wait.size()) & ~size_t{1};
        if (n > 0 && (n == lane.wait.size() || n >= MONITOR_RING_SIZE / 2)) {
            lane.ring->write(lane.wait.data(), n);
            lane.wait.erase(lane.wait.begin(), lane.wait.begin() + static_cast<ptrdiff_t>(n));
        }
        const size_t waiting = lane.waiting();
        monitor_waiting_[id].store(waiting, std::memory_order_relaxed);
        // What was still there when the least waited, over two of the longest
        // times between containers, was not needed to bridge them.
        lane.low = std::min(lane.low, waiting);
        if (now - lane.low_from >= std::max(1.0, 2.0 * std::max(c.last_frame_s, c.rx_wait_s))) {
            const size_t keep = static_cast<size_t>(kLate * static_cast<double>(kAudioSampleRate));
            lane.spare    = lane.low > keep && c.change_told < 0 ? lane.low - keep : 0;
            const double rate = static_cast<double>(kAudioSampleRate);
            const double ppm = lane.fed ? monitorPacePpm(static_cast<double>(lane.low) / rate,
                                                         static_cast<double>(monitorLimit(id)) / rate)
                                        : 0.0;
            if (ppm != 0.0) lane.paced = true;   // from here on: its output joins without a break
            lane.pace.setStep(1.0 + ppm * 1e-6);
            lane.fed      = false;
            lane.low      = waiting;
            lane.low_from = now;
        }
    }
}

void AudioEngine::bridgeLane(size_t id, const Carrier& c) {
    constexpr double kPiece = 0.02;
    MonitorLane& lane = monitor_[id];
    if (lane.waiting() == 0 || lane.may_make_up_s < kPiece || !c.link ||
        c.link->rx().state() != CarrierRxState::Locked)
        return;
    std::vector<float> lr;
    const size_t n = streams_.activeCount() > 0 || heard_other_ ? streams_.conceal(id, 1000.0 * kPiece, lr)
                     : id == 0 && opus_dec_                     ? opus_dec_->conceal(1000.0 * kPiece, lr)
                                                                : 0;
    // The way of all audio of the lane, its pace included, so that it joins what was there.
    const double left = lane.may_make_up_s - kPiece;
    queueMonitor(id, lr.data(), n);
    lane.may_make_up_s = left;
    monitor_made_up_.fetch_add(n, std::memory_order_relaxed);
}

void AudioEngine::growLanes(Carrier& c, int mode) {
    const CarrierLinkConfig cfg = asReceived(c.link_cfg);
    if (c.rx_wait_mode < 0 || mode < 0 || !carrierModeProblem(cfg, static_cast<uint8_t>(mode)).empty()) return;
    // From the audio taken for a container to its last cell, and on to the end of the next one's wait.
    const auto reach_s = [&](int m) {
        const AirModeInfo    info = airModeInfo(linkModeOfLayer(static_cast<uint8_t>(m), 0));
        const AirInterleaver il   = airInterleaver(cfg.air.plan, info, AirFraming::Broadcast);
        return airCellsToSeconds(cfg.air.plan, (il.robust ? 1u : il.K_b) * info.C) +
               makeTxFeedPlan(cfg, static_cast<uint8_t>(m), 0.0).longest_wait_s;
    };
    constexpr double kPacket = 0.02;
    // Containers come in whole frames, and those of the new mode may end one frame later.
    c.lane_grow_s = averageFrameSeconds(cfg) + std::max(0.0, reach_s(mode) - reach_s(c.rx_wait_mode));
    if (isLayered(mode) && !c.holds_pairs)
        c.lane_grow_s += kPacket * static_cast<double>(pairHoldPackets(cfg, kPacket));
    for (size_t id = 0; id < monitor_.size(); ++id)
        if (&carrierHeard(id) == &c)
            monitor_[id].grow = static_cast<size_t>(c.lane_grow_s * static_cast<double>(kAudioSampleRate));
}

double AudioEngine::monitorPacePpm(double low_s, double limit_s) {
    constexpr double kGain = 10000.0;   // ppm per second of audio out of place
    constexpr double kMost = 500.0;
    const double least = std::min(0.1, 0.4 * limit_s);
    const double most  = std::max(least, std::min(1.0, 0.6 * limit_s));
    const double off   = low_s < least ? low_s - least : low_s > most ? low_s - most : 0.0;
    return std::clamp(kGain * off, -kMost, kMost);
}

size_t AudioEngine::monitorLimit(size_t id) const {
    const Carrier& c = carrierHeard(id);
    return c.monitor_limit +
           static_cast<size_t>((monitor_[id].hold_s + c.lane_grow_s) * static_cast<double>(kAudioSampleRate));
}

void AudioEngine::queueMonitor(size_t id, const float* lr, size_t n) {
    MonitorLane& lane = monitor_[id];
    if (!lane.ring) return;
    lane.fed = lane.fed || n > 0;
    if (n > 0) lane.may_make_up_s = 0.5;
    std::vector<float> paced;
    if (lane.paced) {
        // L and R ride the real and imaginary parts, so they cannot drift apart.
        ComplexBuf in(n), out;
        for (size_t i = 0; i < n; ++i) in[i] = ComplexSample(lr[2 * i], lr[2 * i + 1]);
        lane.pace.process(in, out);
        paced.resize(2 * out.size());
        for (size_t i = 0; i < out.size(); ++i) {
            paced[2 * i]     = out[i].real();
            paced[2 * i + 1] = out[i].imag();
        }
        lr = paced.data();
        n  = out.size();
    }
    const size_t limit = monitorLimit(id);
    constexpr size_t kBlock = 480;             // 10 ms
    constexpr float  kQuiet = 1e-5f;           // mean square, -50 dBFS
    const size_t before = lane.waiting();
    // Sound that begins after a gap rises over 5 ms: it starts anywhere in a word or a note, and
    // a step from silence is heard as a click.
    std::vector<float> faded;
    if (before == 0 && n > 0) {
        const size_t rise = std::min<size_t>(n, kAudioSampleRate / 200);
        faded.assign(lr, lr + 2 * n);
        for (size_t i = 0; i < 2 * rise; ++i)
            faded[i] *= static_cast<float>(i / 2) / static_cast<float>(kAudioSampleRate / 200);
        lr = faded.data();
    }
    size_t taken = 0, cut = 0;
    for (size_t at = 0; at < n; at += kBlock) {
        const size_t len = std::min(kBlock, n - at);
        // A lane with more waiting than it needs catches up in the pauses:
        // every other quiet block is left out, so a pause is halved at most.
        // A block is quiet only if both channels are.
        float left = 0.f, right = 0.f;
        for (size_t i = at; i < at + len; ++i) {
            left  += lr[2 * i] * lr[2 * i];
            right += lr[2 * i + 1] * lr[2 * i + 1];
        }
        const bool quiet = len == kBlock && std::max(left, right) < kQuiet * static_cast<float>(kBlock);
        if (quiet && lane.quiet && lane.spare >= kBlock) {
            lane.spare -= kBlock;
            lane.quiet = false;
            continue;
        }
        lane.quiet = quiet;
        const size_t room = limit - std::min(limit, before + taken);
        const size_t take = std::min(room, len);
        lane.wait.insert(lane.wait.end(), lr + 2 * at, lr + 2 * (at + take));
        taken += take;
        cut   += len - take;
        // Reserve for a change of mode: a quiet block goes in twice, so a pause doubles at most.
        if (quiet && lane.grow >= kBlock && before + taken + kBlock <= limit) {
            lane.wait.insert(lane.wait.end(), lr + 2 * at, lr + 2 * (at + kBlock));
            taken     += kBlock;
            lane.grow -= kBlock;
        }
    }
    if (cut > 0) monitor_dropped_.fetch_add(cut, std::memory_order_relaxed);
}

void AudioEngine::noteAudio(size_t id, const float* lr, size_t frames, const StreamImage& image) {
    StreamMeter& m = meters_[id];
    for (size_t i = 0; i < frames; ++i) {
        if (m.filled == kAudioSampleRate / 10) {
            m.at = (m.at + 1) % m.left.size();
            m.left[m.at] = m.right[m.at] = 0.0;
            m.count[m.at] = 0;
            m.filled = 0;
        }
        m.left[m.at]  += static_cast<double>(lr[2 * i]) * lr[2 * i];
        m.right[m.at] += static_cast<double>(lr[2 * i + 1]) * lr[2 * i + 1];
        ++m.count[m.at];
        ++m.filled;
    }
    m.image  = image;
    m.heard  = engineNow();
}

void AudioEngine::publishStreamAudio() {
    std::array<float, MAX_STREAMS> left, right;
    std::array<StreamImage, MAX_STREAMS> image{};
    left.fill(-60.f);
    right.fill(-60.f);
    const auto now = engineNow();
    for (size_t id = 0; id < MAX_STREAMS; ++id) {
        StreamMeter& m = meters_[id];
        size_t n = 0;
        double l = 0.0, r = 0.0;
        for (size_t k = 0; k < m.count.size(); ++k) {
            n += m.count[k];
            l += m.left[k];
            r += m.right[k];
        }
        if (n == 0) continue;
        if (now - m.heard > std::chrono::seconds(1)) {   // nothing for a second
            m = StreamMeter{};
            continue;
        }
        const auto db = [n](double sum) {
            return static_cast<float>(std::max(-60.0, 10.0 * std::log10(sum / static_cast<double>(n) + 1e-12)));
        };
        left[id]  = db(l);
        right[id] = db(r);
        image[id] = m.image;
    }
    std::lock_guard<std::mutex> lock(state_.mtx);
    state_.stream_rms_db       = left;
    state_.stream_rms_right_db = right;
    state_.stream_audio        = image;
    listen_off_                = state_.rx_streams_off;
}

ServiceDescriptor AudioEngine::describeStation(const Carrier& c) const {
    ServiceDescriptor d;
    d.station = station_name_;
    if (streams_.activeCount() == 0) {   // the engine's own codec, on carrier 1
        if (c.index != 0) return ServiceDescriptor{};
        ServiceStream s;
        s.voice = ecfg_.opus_content == OpusContentType::Voice;
        if (opus_enc_) s.frame_ms = opus_enc_->config().frame_ms;
        d.streams.push_back(s);
        return d;
    }
    for (size_t i = 0; i < kServiceMaxStreams; ++i) {
        const StreamConfig& sc = tx_streams_[i];
        if (!sc.enabled || !((c.stream_mask >> i) & 1u)) continue;
        ServiceStream s;
        s.id       = static_cast<uint8_t>(i);
        s.voice    = streamContentType(sc.app) == OpusContentType::Voice;
        s.frame_ms = static_cast<float>(sc.frame_ms);
        s.name     = sc.name;
        const StereoForm form = streams_.sendState(i).form;
        s.form = form == StereoForm::MidSide      ? ServiceForm::MidSide
                 : form == StereoForm::OpusStereo ? ServiceForm::Stereo
                                                  : ServiceForm::Mono;
        d.streams.push_back(std::move(s));
    }
    return d;
}

void AudioEngine::sendService(Carrier& c) {
    CarrierTx& tx = c.link->tx();
    if (!tx.setDescriptor(describeStation(c))) return;
    const CarrierDescriptorPlan plan = tx.descriptorPlan();
    c.service_bytes = plan.air_bytes;
    // A longer name than the audio was planned with.
    if (plan.share > c.service_share + 1e-9 && c.announced_mode < 0) {
        allocateAudio(c);
        c.service_share = std::max(c.service_share, plan.share);
    }
}

void AudioEngine::takeService(Carrier& c) {
    if (!c.link) return;
    const ServiceDescriptorReader& service = c.link->rx().service();
    if (service.revision() == c.service_seen) return;
    c.service_seen = service.revision();
    for (const ServiceStream& s : service.descriptor().streams) {
        // The engine's own decoder serves stream 0 alone, as in deliverPacket().
        if (s.id != 0 && !heard_other_) {
            if (streams_.activeCount() == 0) drainOwn();
            heard_other_ = true;
        }
    }
    if (streams_.activeCount() > 0 || heard_other_)
        for (const ServiceStream& s : service.descriptor().streams) streams_.expect(s.id, s.frame_ms);
    std::lock_guard<std::mutex> lock(state_.mtx);
    AppState::ServiceHeard& out = state_.service_heard[c.index];
    out.heard   = service.heard();
    out.station = service.descriptor();
}

void AudioEngine::playStream(size_t id, const float* lr, size_t frames) {
    if (!((listen_off_ >> id) & 1u)) {
        lane_off_[id] = false;
        queueMonitor(id, lr, frames);
        return;
    }
    if (lane_off_[id]) return;
    // Turned off: the sound falls over 5 ms and is not carried on.
    lane_off_[id] = true;
    constexpr size_t kFall = kAudioSampleRate / 200;
    const size_t n = std::min(frames, kFall);
    std::vector<float> end(lr, lr + 2 * n);
    for (size_t i = 0; i < 2 * n; ++i)
        end[i] *= 1.f - static_cast<float>(i / 2 + 1) / static_cast<float>(n);
    monitor_[id].wait.clear();
    queueMonitor(id, end.data(), n);
    monitor_[id].may_make_up_s = 0.0;
}

void AudioEngine::deliverPacket(Carrier& c, const LinkPacket& packet) {
    // The station chooses the carrier of a stream: the hold and the losses are those of the one it
    // comes on, whatever this side's settings say.
    if (packet.stream < heard_on_.size() && heard_on_[packet.stream] != static_cast<int>(c.index)) {
        heard_on_[packet.stream] = static_cast<int>(c.index);
        StereoDecoder::Hold hold;
        if (c.holds_pairs)
            hold = [cfg = c.link_cfg](double opus_frame_s) { return pairHoldPackets(cfg, opus_frame_s); };
        streams_.setHold(1u << packet.stream, hold);
    }
    // A listener with no stream enabled hears every stream that arrives, too. What the engine's own
    // decoder still holds plays before the streams' decoders take over.
    if (!heard_other_ && packet.stream != 0) {
        if (streams_.activeCount() == 0) drainOwn();
        heard_other_ = true;
    }
    if (streams_.activeCount() > 0 || heard_other_) {
        streams_.onPacket(packet);
        return;
    }
    // No-stream path (carrier 1 only): stream 0.
    if (c.index != 0 || !opus_dec_) return;
    std::vector<float> lr;
    playOwn(opus_dec_->receive(packet, lr), lr);
}

void AudioEngine::playOwn(size_t frames, const std::vector<float>& lr) {
    if (frames == 0) return;
    noteAudio(0, lr.data(), frames, opus_dec_->image());
    playStream(0, lr.data(), frames);
}

void AudioEngine::drainHeldPackets(Carrier& c) {
    while (streams_.drainHeld(streamsHeardOn(c))) drainPlayback();
    if (c.index == 0) drainOwn();
}

void AudioEngine::drainOwn() {
    std::vector<float> lr;
    while (opus_dec_ && opus_dec_->held() > 0) {
        lr.clear();
        playOwn(opus_dec_->drainOne(lr), lr);
    }
}

uint32_t AudioEngine::streamsHeardOn(const Carrier& c) const {
    uint32_t mask = c.stream_mask;
    if (c.index == 0) mask |= ~(carriers_[0].stream_mask | carriers_[1].stream_mask);
    for (size_t id = 0; id < heard_on_.size(); ++id) {
        if (heard_on_[id] < 0) continue;
        const uint32_t bit = 1u << id;
        mask = heard_on_[id] == static_cast<int>(c.index) ? mask | bit : mask & ~bit;
    }
    return mask;
}

void AudioEngine::audioLost(Carrier& c, double lost_s) {
    // Lost containers lost their air time of audio, not one Opus frame: tell
    // the decoders the duration so concealment keeps real time.
    // A stream that no carrier claims (not enabled here) counts with carrier 1.
    const double rate = c.rx_wait_mode < 0 ? 0.0
        : layerNetBitrate(c.link_cfg, static_cast<uint8_t>(c.rx_wait_mode), 0) / 8.0;
    streams_.onFrameLostDuration(lost_s, streamsHeardOn(c), rate);
    if (c.index == 0 && streams_.activeCount() == 0 && opus_dec_)
        opus_dec_->loseGap(lost_s, rate);
}

void AudioEngine::deviceHealth() {
    // ---- Device health (hardware mode) ----
    if (hw_audio_ && !hw_audio_->isRunning()) {
        // The system stopped the radio's device (unplugged, audio service
        // restart). Nothing reaches the air or the receiver until it is
        // back; recoverAudioDevicesIfNeeded() reopens it.
        status_.radio_audio_state = 2;
        // No samples come, so a lock would stand for as long as the device
        // is gone.
        for (Carrier& c : carriers_) (void)samplesLost(c);
        // Nothing goes out, and nothing comes in unless a file feeds the
        // receiver: the meters rest.
        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            state_.tx_meter = {};
            if (!rx_from_file_) {
                state_.rx_meter = {};
                input_clip_left_ = 0;
            }
        }
        if (!radio_lost_reported_) {
            radio_lost_reported_ = true;
            notify(QString("The radio audio device stopped (unplugged, or the "
                           "audio service restarted): nothing is being "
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
            if (overrun_unreported_events_ == 0) overrun_since_ = std::chrono::steady_clock::now();
            const uint64_t events = counterRise(ev, last_capture_overrun_events_);
            const uint64_t samples = counterRise(ov, last_capture_overruns_);
            overrun_unreported_samples_ += samples;
            overrun_untold_samples_     += samples;
            overrun_unreported_events_  += events;
            // Samples were lost from the middle of the capture: every symbol
            // boundary after the hole is shifted by the loss. The hole's place
            // is known once its event is, which may be a tick after its samples.
            status_.capture_overruns = ov;
            // An event with nothing new to it came between the two counts at the
            // last tick: its samples were told with the hole before it.
            if (events > 0 && overrun_untold_samples_ > 0 && modem_) {
                const size_t held = multi_channel_ && mc_rx_ring_ ? mc_rx_ring_->available() / cap_ch_
                                                                  : modem_->rxRing().available();
                const uint64_t since = hw_audio_->captureFramesSinceOverrun();
                noteCaptureHole(since < held ? held - static_cast<size_t>(since) : 0, overrun_untold_samples_);
                overrun_untold_samples_ = 0;
            }
        }
        // Tell the user at most once per OVERRUN_NOTICE_INTERVAL_S, with
        // everything lost since the previous notice. Overruns come in runs
        // on a machine that is already falling behind, and every notice
        // costs the GUI thread a status-bar update, a TX-panel refresh and a
        // link-budget recompute — work it can least afford then. The live
        // count is in EngineStatus::capture_overruns regardless.
        // It waits for the holes still ahead, so that it can say what they did,
        // but not for ever: an engine that stays too slow always has one ahead.
        reportCaptureHoles();
        const auto now = std::chrono::steady_clock::now();
        const bool settled = holes_ahead_.empty() ||
            now - overrun_since_ >= std::chrono::duration<double>(OVERRUN_WAIT_S);
        if (overrun_unreported_events_ > 0 && settled &&
            (!overrun_noticed_ ||
             now - last_overrun_notice_ >=
                 std::chrono::duration<double>(OVERRUN_NOTICE_INTERVAL_S))) {
            QString msg = QString("Capture overrun: %1 input samples lost in %2 "
                                  "overrun(s) (the engine fell behind the "
                                  "capture device)")
                              .arg(static_cast<qulonglong>(overrun_unreported_samples_))
                              .arg(static_cast<qulonglong>(overrun_unreported_events_));
            msg += (overrun_unreported_resyncs_ > 0)
                ? QString(": the receiver restarted acquisition %1 time(s).")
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
}

void AudioEngine::noteCaptureHole(size_t ahead, uint64_t lost) {
    // The later one lies behind the earlier, or is the same one gone on.
    if (holes_ahead_.empty() || holes_ahead_.back().ahead < ahead) holes_ahead_.push_back({ahead, lost});
    else holes_ahead_.back().lost += lost;
}

void AudioEngine::captureTaken(size_t frames) {
    for (CaptureHole& h : holes_ahead_) h.ahead -= std::min(h.ahead, frames);
}

size_t AudioEngine::captureLimit(size_t want) const {
    return holes_ahead_.empty() ? want : std::min(want, holes_ahead_.front().ahead);
}

void AudioEngine::watchInput(size_t got) {
    // A stopped device is deviceHealth()'s to report.
    if (!hw_audio_ || !hw_audio_->isRunning()) return;
    const auto t = std::chrono::steady_clock::now();
    // A first look, or one after a rebuild or a stall of our own: nothing is
    // known about the time in between.
    if (input_looked_ == std::chrono::steady_clock::time_point{} ||
        t - input_looked_ > std::chrono::milliseconds(500))
        input_seen_ = t;
    input_looked_ = t;
    if (got > 0) {
        input_seen_ = t;
        if (input_silent_said_) {
            input_silent_said_ = false;
            notify("The input device is delivering sound again.");
        }
        return;
    }
    if (t - input_seen_ < std::chrono::seconds(1)) return;
    // No samples come, so a lock and its readouts would stand for as long.
    for (Carrier& c : carriers_) (void)samplesLost(c);
    if (input_silent_said_) return;
    input_silent_said_ = true;
    notify("The input device has delivered nothing for 1 s, so nothing is received. "
           "Check the device, or choose another.");
}

bool AudioEngine::samplesLost(Carrier& c, uint64_t lost) {
    if (!c.link) return false;
    CarrierRx& rx = c.link->rx();
    const bool tuned = rx.state() != CarrierRxState::Searching;
    // The receiver counts in samples of its own rate.
    uint64_t own = 0;
    if (lost > 0)
        own = std::max<uint64_t>(1, static_cast<uint64_t>(std::llround(static_cast<double>(lost) * static_cast<double>(c.ofdm.sample_rate) /
                                                                       static_cast<double>(modem_p_.sample_rate))));
    // A receiver that searches is told as well: it sums the stream over
    // hundreds of symbols, and an attempt may run whose word it has not read.
    rx.notifySamplesLost(own);
    syncRxState(c);
    return tuned && rx.state() != CarrierRxState::Locked;
}

void AudioEngine::reportCaptureHoles() {
    while (!holes_ahead_.empty() && holes_ahead_.front().ahead == 0) {
        const uint64_t lost = holes_ahead_.front().lost;
        holes_ahead_.erase(holes_ahead_.begin());
        for (Carrier& c : carriers_) {
            if (!samplesLost(c, lost)) continue;
            std::fprintf(stderr, "[engine] re-acquiring: capture overrun (carrier %zu)\n", c.index + 1);
            std::fflush(stderr);
            ++status_.resyncs_forced;
            ++overrun_unreported_resyncs_;
        }
    }
}

void AudioEngine::processRX() {
    // No link (a configuration the link layer refused, reported when it was
    // refused) or no modem: nothing is decoded. The modem's capture is still
    // drained so a stopped receiver does not leave a device ring to overrun.
    if (!modem_) return;
    deviceHealth();
    const bool summed = (route_ == PassbandRoute::Summed);
    if (summed && router_) {
        // The capture is read and the pass-through fed whether or not a
        // carrier has a link; a carrier without a link or converter hears
        // nothing.
        // The IQ player replaces carrier 1's baseband; with a second carrier
        // there is no single baseband to replace.
        if (iq_player_active_.load()) {
            iq_player_active_.store(false);
            notify("IQ playback is not available with two carriers or the passband test seam.");
        }
        if (rx_from_file_) {
            rx_from_file_ = false;
            agc_history_pos_    = 0;
            agc_history_filled_ = 0;
        }
        captureTick();
        for (Carrier& c : carriers_) {
            if (!c.link || !c.rx_chan) continue;
            if (c.rx_out.empty()) continue;
            if (c.index == 0) rxDiagnostics(c.rx_out);
            evenOutGain(c);
            processCarrierRx(c, c.rx_out);
            c.rx_out.clear();
        }
        return;
    }
    if (!c1().link) {
        holes_ahead_.clear();   // nobody to tell
        if (summed) {
            if (multi_channel_) {
                // Whatever the device or the loopback holds is dropped.
                RingBuffer* ring = hw_audio_ ? mc_rx_ring_.get() : mc_loop_ring_.get();
                if (ring) {
                    loop_scratch_.resize(ring->available());
                    if (!loop_scratch_.empty())
                        ring->read(loop_scratch_.data(), loop_scratch_.size());
                }
            } else {
                raw_scratch_.resize(modem_->rxRate() / 10);
                (void)modem_->receiveRaw(raw_scratch_.data(), raw_scratch_.size());
            }
        } else {
            (void)modem_->receive(c1().ofdm.sample_rate / 10);
        }
        return;
    }


    // ---- Input: live capture, or a recorded file replacing it ----
    const size_t want = c1().ofdm.sample_rate / 10;
    const size_t ask  = test_input_silent_.load() ? 0 : captureLimit(want);
    const size_t held = hw_audio_ ? modem_->rxRing().available() : 0;
    ComplexBuf rx_new = modem_->receive(ask);
    captureTaken(std::min(ask, held));
    if (hw_audio_ && !iq_player_active_.load() && (ask > 0 || test_input_silent_.load()))
        watchInput(std::min(ask, held));
    // IQ playback REPLACES the live input before anything looks at it, so
    // the level meter, the level alarms and a simultaneous IQ recording all
    // describe what the demodulator really processes.
    bool from_file = false;
    if (iq_player_active_.load()) {
        QString ended;
        {
            std::lock_guard<std::mutex> lk(io_mtx_);
            if (iq_player_active_.load()) {
                const uint32_t rate = c1().ofdm.sample_rate;
                if (iq_player_.sampleRate() != rate) {
                    ended = QString("IQ replay stopped: the file was recorded at %1 samples per "
                                    "second and the receiver now runs at %2.")
                                .arg(iq_player_.sampleRate()).arg(rate);
                } else if (iq_player_.atEnd()) {
                    ended = "IQ playback reached the end of the file. Back to live input.";
                } else {
                    // The file is read at its rate on the engine's clock, as the
                    // passband source file is.
                    const auto t = engineNow();
                    if (iq_player_restart_.exchange(false) || !iq_clock_on_) {
                        iq_clock_on_ = true;
                        iq_last_     = t;
                        iq_credit_   = 0.0;
                    }
                    double dt = std::chrono::duration<double>(t - iq_last_).count();
                    iq_last_ = t;
                    if (dt < 0.0) dt = 0.0;
                    if (dt > 0.25) dt = 0.25;   // a stall must not bank a burst
                    iq_credit_ += dt * static_cast<double>(rate);
                    ComplexBuf playback(static_cast<size_t>(iq_credit_));
                    iq_credit_ -= static_cast<double>(playback.size());
                    playback.resize(iq_player_.read(playback.data(), playback.size()));
                    rx_new.swap(playback);
                    from_file = true;
                }
                if (!ended.isEmpty()) iq_player_active_.store(false);
            }
        }
        if (!ended.isEmpty()) notify(ended);
    }
    if (!iq_player_active_.load()) iq_clock_on_ = false;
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

    const SoundcardModem::InputLevel& in = modem_->inputLevel();
    if (in.samples > 0 && !from_file) {
        const bool clip_known = input_clip_left_ > 0;
        meterInput(in.mean_square, in.clipped, in.samples, modem_->rxRate(), true);
        if (in.clipped > 0 && !clip_known && !modem_->isLoopback())
            notify("The input reaches full scale; lower the level ahead of the converter.");
    } else {
        double p = 0.0;
        for (const ComplexSample& s : rx_new) p += static_cast<double>(std::norm(s));
        meterInput(p / static_cast<double>(rx_new.size()), 0, rx_new.size(), modem_->ofdmRate(), false);
    }
    rxDiagnostics(rx_new);
    processCarrierRx(c1(), rx_new);
}

void AudioEngine::meterInput(double mean_square, uint64_t clipped, size_t n, uint32_t rate_hz,
                             bool converter) {
    if (!converter)       input_clip_left_ = 0;
    else if (clipped > 0) input_clip_left_ = rate_hz;
    else                  input_clip_left_ -= std::min(input_clip_left_, n);
    const float level_db = static_cast<float>(10.0 * std::log10(std::max(mean_square, 1e-12)));
    std::lock_guard<std::mutex> lock(state_.mtx);
    state_.rx_meter.converter = converter;
    state_.rx_meter.update(level_db, 0.01f, input_clip_left_ > 0);
}

void AudioEngine::rxDiagnostics(const ComplexBuf& rx_new) {
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.agc_gain_db = agcDisplayDb();
    }

    // AGC pumping detector: peak-to-peak gain swing over the last AGC_WINDOW
    // RX calls. Healthy AGC ripple is < 2 dB; > 6 dB usually indicates a
    // feedback loop or chasing burst noise.
    if (rx_from_file_) {
        live_stats_.agc_ripple_db = std::numeric_limits<float>::quiet_NaN();
    } else {
        float g = c1().rx_chan ? c1().rx_chan->agcGainDb() : modem_->agcGainDB();
        agc_history_[agc_history_pos_] = g;
        agc_history_pos_ = (agc_history_pos_ + 1) % AGC_WINDOW;
        if (agc_history_filled_ < AGC_WINDOW) ++agc_history_filled_;
        // Scan only the entries actually written.
        float gmin = agc_history_[0], gmax = agc_history_[0];
        for (size_t i = 1; i < agc_history_filled_; ++i) {
            if (agc_history_[i] < gmin) gmin = agc_history_[i];
            if (agc_history_[i] > gmax) gmax = agc_history_[i];
        }
        live_stats_.agc_ripple_db = gmax - gmin;
    }

    // Record exactly what the demod sees.
    if (iq_recorder_.isOpen()) {
        const uint32_t rate = c1().ofdm.sample_rate, header = iq_record_rate_.load();
        if (rate != header) {
            iq_recorder_.close();
            reportFile(QString("IQ recording stopped: the sample rate changed from %1 to %2. "
                               "The file holds what came before. Start a new recording to go on.")
                           .arg(header).arg(rate));
        } else {
            uint64_t most = IQRecorder::kMaxFrames;
            if (const uint64_t t = test_wav_bytes_.load()) most = t / 8;
            const size_t fits = static_cast<size_t>(std::min<uint64_t>(
                rx_new.size(), most - std::min(iq_recorder_.frameCount(), most)));
            iq_recorder_.write(rx_new.data(), fits);
            if (iq_recorder_.writeFailed()) {
                iq_recorder_.close();
                reportFile("IQ recording stopped: the file could not be written. "
                           "Check that the disk is not full.");
            } else if (fits < rx_new.size()) {
                iq_recorder_.close();
                reportFile("IQ recording stopped at 4 GB, the most a WAV file can hold. "
                           "Start a new recording to go on.");
            }
        }
    }

    // Eye-diagram feed, throttled to 1 tick in 5.
    if (c1().ofdm.fft_size > 0 && (diag_tick_counter_ % 5) == 0) {
        std::vector<float> eye_samples;
        eye_samples.reserve(rx_new.size());
        for (auto& s : rx_new) eye_samples.push_back(s.real());
        bridge_.pushEyeSamples(eye_samples, static_cast<int>(c1().ofdm.fft_size));
    }
}

// ---- Summed route ----

bool AudioEngine::buildChannelizers() {
    for (Carrier& c : carriers_) {
        c.tx_chan.reset();
        c.rx_chan.reset();
        clearFilters(c);
        // The transmit queue belongs to the route, not to the converter: a
        // full build clears it (resetCarrierRuntime), a soft one keeps it.
        c.rx_out.clear();
        c.rx_sample_base = 0;       // the new converter counts from 0
        c.key_up_pending = true;
        resetCarrierHandover(c);
    }
    // The summed passband is at the device rate; the chains run at it.
    if (modem_->txRate() != modem_p_.sample_rate ||
        modem_->rxRate() != modem_p_.sample_rate) {
        notify(QString("Two carriers need the device to run at the modem "
                       "sample rate (%1 Hz), but it runs at %2 Hz out and %3 Hz "
                       "in; neither carrier transmits or decodes.")
                   .arg(modem_p_.sample_rate).arg(modem_->txRate())
                   .arg(modem_->rxRate()) + passNote());
        return false;
    }
    for (Carrier& c : carriers_) {
        if (!c.link) continue;
        try {
            const ChannelFilterRequest freq = filterRequestOf(c);
            c.filter_plan = planChannelFilters(freq);
            filter_spacing_hz_[c.index].store(freq.subcarrier_spacing_hz, std::memory_order_relaxed);
            rx_foreign_edge_hz_[c.index].store(freq.foreign_edge_hz, std::memory_order_relaxed);
            noteTxFilter(c, freq);
            if (c.filter_plan.ok && !c.filter_plan.tx_floor_met) {
                // The span budget stopped the transmit filter short of the floor the receivers
                // beside it ask; the plan's note says by how much. The neighbor is still judged
                // against the image the built filter really lands in its band.
                // Said once for each figure it reaches, not at every rebuild.
                std::string said;
                for (const std::string& n : c.filter_plan.notes)
                    if (n.rfind("The transmit filter removes", 0) == 0) said = n;
                if (!said.empty() && said != tx_floor_said_[c.index]) {
                    notify(QString("Carrier %1: %2").arg(c.index + 1).arg(QString::fromStdString(said)));
                    tx_floor_said_[c.index] = said;
                }
            } else {
                tx_floor_said_[c.index].clear();   // the shortfall is gone: a new one is news
            }
            if (!c.filter_plan.ok) {
                notify(QString("Carrier %1: %2 Neither carrier transmits or "
                               "decodes.")
                           .arg(c.index + 1)
                           .arg(QString::fromStdString(c.filter_plan.refusal)) +
                       passNote());
                return false;
            }
            planHeldFilters(c, freq);
            noteRxFilter(c);
            const SquelchConfig& sq = modem_p_.squelch;
            RxChannelizerConfig rc;
            rc.filters        = holdFilterDelay(c.rx_plan, c.held_rx_taps, c.held_tx_taps);
            rc.center_hz      = c.center_hz;
            rc.complex_input  = rx_iq(c);
            // The most a capture tick feeds one channelizer (100 ms of the device rate).
            rc.max_block_samples = std::max<size_t>(1, modem_p_.sample_rate / 10);
            rc.symbol_samples = c.ofdm.symbolLength();
            rc.squelch = modem_p_.enable_rx_squelch
                ? squelchFromLegacy(true, sq.open_threshold_db, sq.close_threshold_db,
                                    sq.ema_alpha, sq.attack_samples, sq.hold_samples,
                                    modem_p_.sample_rate)
                : ChannelSquelchConfig{};
            rc.agc = agcFromLegacy(modem_p_.agc, modem_p_.sample_rate,
                                   c.ofdm.sample_rate);
            // After the AGC is seeded at a burst start it holds for three
            // frame periods (preamble plus frame) without a lock, at least
            // half a second; the default of 2 s is longer than a short
            // burst needs and shorter than a long frame at a low rate.
            rc.agc.burst_hold_s = std::max(
                0.5, 3.0 * static_cast<double>(carrierPreambleSamples(c.link_cfg) +
                                               carrierFrameSamples(c.link_cfg)) /
                         static_cast<double>(c.ofdm.sample_rate));
            rx_max_block_[c.index].store(rc.max_block_samples, std::memory_order_relaxed);
            c.rx_chan = std::make_unique<RxChannelizer>(rc);
            resetCarrierHandover(c);
            c.tx_chan = std::make_unique<TxChannelizer>(txChannelizerConfigOf(c));
        } catch (const std::invalid_argument& e) {
            notify(QString("The converter of carrier %1 could not be built: %2 "
                           "Neither carrier transmits or decodes.")
                       .arg(c.index + 1).arg(e.what()) + passNote());
            return false;
        }
    }
    return true;
}

TxChannelizerConfig AudioEngine::txChannelizerConfigOf(const Carrier& c) const {
    TxChannelizerConfig tc;
    tc.filters              = holdFilterDelay(c.filter_plan, c.held_rx_taps, c.held_tx_taps);
    tc.center_hz            = c.center_hz;
    tc.complex_output       = (routes_tx_[c.index].kind == RouteKind::IQ);
    tc.short_period_samples = c.ofdm.fft_size / 4;
    tc.fft_size             = c.ofdm.fft_size;
    tc.ramp_s               = channelizer::kDefaultRampSeconds;
    tc.level_db             = 0.f;   // the carrier gain stays in emitFrame
    return tc;
}

void AudioEngine::clearFilters(Carrier& c) {
    c.filter_plan = ChannelFilterPlan{};
    c.rx_plan     = ChannelFilterPlan{};
    c.rx_best     = ChannelFilterPlan{};
    c.rx_plan_mode = c.rx_best_mode = -1;
    c.held_rx_taps = c.held_tx_taps = 0;
    c.tx_filter_next = FilterAside{};
    c.rx_filter_next = FilterAside{};
}

void AudioEngine::planHeldFilters(Carrier& c, const ChannelFilterRequest& own) {
    // The modes above the carrier's own, by what they ask. A plan that takes one takes every one below.
    const int sent = judgedPlanOf(c).highest_mode;
    c.rx_best       = c.filter_plan;
    c.rx_best_asked = own;
    c.rx_best_mode  = sent;
    std::vector<int> above;
    for (int m = 0; sent >= 0 && m < static_cast<int>(kLinkModeCapacity); ++m)
        if (linkModeRequiredEsN0DbByIndex(m) > linkModeRequiredEsN0DbByIndex(sent)) above.push_back(m);
    std::stable_sort(above.begin(), above.end(), [](int a, int b) {
        return linkModeRequiredEsN0DbByIndex(a) < linkModeRequiredEsN0DbByIndex(b);
    });
    size_t lo = 0, hi = above.size();       // above[0, lo) are taken, above[hi, ..) are not
    for (size_t at = above.empty() ? 0 : above.size() - 1; lo < hi; at = lo + (hi - lo) / 2) {
        const ChannelFilterRequest q = filterRequestOf(c, above[at]);
        const ChannelFilterPlan p = planChannelFilters(q);
        if (!p.ok) { hi = at; continue; }
        c.rx_best       = p;
        c.rx_best_asked = q;
        c.rx_best_mode  = above[at];
        lo = at + 1;
    }
    c.rx_plan       = c.rx_best;
    c.rx_plan_asked = c.rx_best_asked;
    c.rx_plan_mode  = -1;
    c.held_rx_taps = std::max(c.filter_plan.rx_narrow.length(), c.rx_best.rx_narrow.length());
    c.held_tx_taps = std::max(c.filter_plan.tx.length(), c.rx_best.tx.length());
    // The carrier beside this one may go to the highest mode too, and ask that much more of the image.
    if (own.tx_image_required_rejection_db > 0.0) {
        double more = 0.0;
        for (const Carrier& o : carriers_)
            if (&o != &c && o.link)
                more = std::max(more, channelizer::kMostImageFloorDb -
                                          requiredRejectionDb(judgedPlanOf(o).highest_mode, 0.0, false));
        ChannelFilterRequest q = c.rx_best_asked;
        q.tx_image_required_rejection_db += more;
        const ChannelFilterPlan p = planChannelFilters(q);
        if (p.ok) c.held_tx_taps = std::max(c.held_tx_taps, p.tx.length());
    }
}

AudioEngine::FilterAside AudioEngine::planFilterAside(const Carrier& c, int mode) const {
    FilterAside f;
    f.mode  = mode;
    f.asked = filterRequestOf(c, mode);
    f.plan  = std::async(std::launch::async, [q = f.asked]() { return planChannelFilters(q); });
    // With no device waiting for samples the engine waits instead, and every run is the same.
    if (!hw_audio_) f.plan.wait();
    return f;
}

bool AudioEngine::filterReady(const FilterAside& f) {
    return f.plan.valid() && f.plan.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}

bool AudioEngine::setTxFilter(Carrier& c, const ChannelFilterRequest& asked, const ChannelFilterPlan& p) {
    if (!c.tx_chan || !c.tx_chan->setFilters(holdFilterDelay(p, c.held_rx_taps, c.held_tx_taps))) return false;
    c.filter_plan = p;
    noteTxFilter(c, asked);
    if (c.index == 0) {
        status_.tx_lpf_taps     = p.tx.length();
        status_.lpf_over_budget = p.over_budget;
    }
    return true;
}

void AudioEngine::noteTxFilter(const Carrier& c, const ChannelFilterRequest& asked) {
    tx_image_asked_db_[c.index].store(asked.tx_image_required_rejection_db, std::memory_order_relaxed);
    tx_image_built_db_[c.index].store(-c.filter_plan.tx_image_rejection_db, std::memory_order_relaxed);
    tx_floor_met_[c.index].store(c.filter_plan.tx_floor_met, std::memory_order_relaxed);
}

void AudioEngine::noteRxFilter(const Carrier& c) {
    rx_required_db_[c.index].store(c.rx_plan_asked.required_rejection_db, std::memory_order_relaxed);
    double keep_db = 0.0;
    for (const KeepOutFloor& k : c.rx_plan_asked.keep_out) keep_db = std::max(keep_db, k.floor_db);
    rx_keep_out_db_[c.index].store(keep_db, std::memory_order_relaxed);
    rx_filter_mode_[c.index].store(c.rx_plan_mode, std::memory_order_relaxed);
    if (c.index == 0) status_.rx_lpf_taps = c.rx_plan.rx_narrow.length();
}

void AudioEngine::serveHeardMode(Carrier& c) {
    if (!c.rx_chan || !c.link || !c.rx_best.ok) return;
    const CarrierRx& rx = c.link->rx();
    // No sample sees both a moved oscillator and another filter.
    if (c.handover_due || c.narrow_due || c.rx_chan->outputSamples() < c.nco_settled_at) return;
    int want = -1;
    if (rx.state() == CarrierRxState::Locked && rx.lastMode().valid) {
        want = rx.lastMode().mode;
        const PendingChange coming = rx.pendingChange();
        if (coming.on && linkModeRequiredEsN0DbByIndex(coming.mode) > linkModeRequiredEsN0DbByIndex(want))
            want = coming.mode;
        if (!(linkModeRequiredEsN0DbByIndex(want) < linkModeRequiredEsN0DbByIndex(c.rx_best_mode))) want = -1;
    }
    auto use = [&](const ChannelFilterPlan& p, const ChannelFilterRequest& asked, int mode) {
        if (!c.rx_chan->setFilters(holdFilterDelay(p, c.held_rx_taps, c.held_tx_taps))) return;
        c.rx_plan       = p;
        c.rx_plan_asked = asked;
        c.rx_plan_mode  = mode;
        noteRxFilter(c);
    };
    if (want == c.rx_plan_mode) return;
    if (want >= 0 && c.rx_filter_next.mode != want) c.rx_filter_next = planFilterAside(c, want);
    if (want >= 0 && filterReady(c.rx_filter_next)) {
        const ChannelFilterPlan p = c.rx_filter_next.plan.get();
        if (p.ok) {
            use(p, c.rx_filter_next.asked, want);
            c.rx_filter_next.mode = -1;          // a plan that cannot be made is not asked for again
        }
    } else if (c.rx_plan_mode >= 0) {
        use(c.rx_best, c.rx_best_asked, -1);     // serves every mode, until the one wanted is planned
    }
}

ChannelFilterRequest AudioEngine::filterRequestOf(const Carrier& c, int heard) const {
    ChannelFilterRequest r;
    r.device_rate_hz = modem_p_.sample_rate;
    r.ofdm_rate_hz   = c.ofdm.sample_rate;
    r.subcarrier_spacing_hz = static_cast<double>(c.ofdm.sample_rate) /
                              static_cast<double>(c.ofdm.fft_size);
    // An I/Q carrier's filter is centered on its own band's center (0 for a
    // band that contains 0 Hz): the request the planner and the band plan's
    // validation both ask.
    const ChannelGeometry geo = receiveGeometry(c.ofdm, c.center_hz, rx_iq(c));
    r.center_hz      = geo.center_hz;
    r.complex_input  = rx_iq(c);
    r.pass_edge_hz   = geo.pass_edge_hz;
    // The same pull-in range validateCarriers() checked the pair with.
    r.acquisition_range_hz = enginePlanOf(c).cfo_acquisition_range_hz;
    r.cp_samples     = c.ofdm.cpLength();
    const CarrierPlan self = judgedPlanOf(c);
    const int top = heard >= 0 ? heard : self.highest_mode;
    // Every keep-out of the plan at its own level, and for an I/Q band wholly on one side of 0 Hz what
    // the router's tracker leaves of the pair's DC leak: judged at the cutoff the router runs on the pair
    // (the smallest any carrier on it asks) and at the strongest carrier's level. The plans, pair keys,
    // and levels are the ones judgePlans() gives the start check.
    std::vector<CarrierPlan> pl;
    std::vector<int> keys;
    std::vector<double> inj;
    std::vector<size_t> who;
    size_t me = 0;
    for (const Carrier& o : carriers_) {
        if (!runs(o)) continue;
        if (&o == &c) me = pl.size();
        pl.push_back(enginePlanOf(o));
        keys.push_back(rxPairKey(o));
        inj.push_back(injection_pct_[o.index]);
        who.push_back(o.index);
    }
    const std::vector<double> level = carrierTxLevelsDb(inj);
    std::optional<double> dc_level;
    if (self.ok && self.route == CarrierRoute::IQPair && rx_iq(c)) dc_level = iqDcLeakRelDb(pl, keys, level, me);
    if (self.ok) r.keep_out = keepOutFloors(self, top, dc_level);
    // The other carrier, when there is one: the foreign edge, whether a keep-out lies nearer or not
    // (the planner stops at the nearer of the two and meets both floors).
    double rel = std::nan("");
    for (const Carrier& o : carriers_) {
        if (&o == &c || !o.link) continue;
        // Two I/Q carriers on different pairs each have a baseband of their
        // own: they share no filter and no frequency frame, so the other's
        // band is not a neighbor here (the pair rule validateCarriers uses).
        // (The same two channels in the opposite order never reach here: the
        // router refuses them.)
        const int kc = rxPairKey(c), ko = rxPairKey(o);
        if (kc >= 0 && ko >= 0 && kc != ko)
            continue;
        const CarrierPlan p = enginePlanOf(o);
        if (!p.ok) continue;
        const NearestForeign nf = nearestForeignEdgeHz(
            geo.center_hz, {{p.occupied_low_hz - p.cfo_acquisition_range_hz,
                             p.occupied_high_hz + p.cfo_acquisition_range_hz, StopEdgeSource::Neighbor}});
        if (r.foreign_source == StopEdgeSource::Neighbor && nf.edge_hz >= r.foreign_edge_hz) continue;
        r.foreign_edge_hz = nf.edge_hz;
        r.foreign_source  = nf.source;
        // A shorter symbol takes relief off, as the plan judged it.
        r.foreign_symbol_s = carrierSymbolSeconds(p);
        rel = 0.0;
        for (size_t k = 0; k < who.size() && k < level.size() && me < level.size(); ++k)
            if (who[k] == o.index) rel = level[k] - level[me];
    }
    if (r.foreign_source == StopEdgeSource::None && !r.keep_out.empty()) {
        // Alone: the nearest keep-out (the first in list order at the nearest distance) at its own floor.
        for (const KeepOutFloor& k : r.keep_out) {
            const NearestForeign nf =
                nearestForeignEdgeHz(geo.center_hz, {{k.low_hz, k.high_hz, StopEdgeSource::KeepOut}});
            if (r.foreign_source != StopEdgeSource::None && nf.edge_hz >= r.foreign_edge_hz) continue;
            r.foreign_edge_hz = nf.edge_hz;
            r.foreign_source  = nf.source;
            r.required_rejection_db = k.floor_db;
            r.wide_required_rejection_db = k.wide_floor_db;
        }
    }
    // The rejection the filter owes what it keeps out is the highest mode the
    // carrier can run needs, the figures band_plan.cpp judged it by.
    if (top >= 0) {
        if (r.foreign_source != StopEdgeSource::KeepOut) {
            r.required_rejection_db = requiredRejectionDb(top, rel, false);
            r.wide_required_rejection_db = requiredWideRejectionDb(rel);
        }
        r.image_required_rejection_db = requiredRejectionDb(top, 0.0, false);
    } else {
        r.required_rejection_db = r.wide_required_rejection_db = 0.0;   // the planner's own
    }
    // The transmit filter owes the strictest receiver beside it what the
    // joint plan found (the plan's own floor for this carrier's image).
    if (self.ok && self.tx_image_floor_db > 0.0)
        r.tx_image_required_rejection_db = self.tx_image_floor_db;
    if (c.index == 0) {
        r.forced_rx_taps = modem_p_.lpf_taps;
        r.forced_tx_taps = modem_p_.tx_lpf_taps;
    }
    return r;
}

void AudioEngine::closePassbandFiles() {
    if (tx_tap_) { std::fclose(tx_tap_); tx_tap_ = nullptr; }
    if (rx_src_) { std::fclose(rx_src_); rx_src_ = nullptr; }
    rx_src_credit_  = 0.0;
    rx_src_started_ = false;
    rx_src_ended_   = false;
    rx_src_taken_      = 0;
    rx_src_hole_noted_ = false;
    rx_src_holes_done_ = 0;
    rx_src_stalled_    = 0;
}

// ---- Routing layer ----

double AudioEngine::iqDcCutoffOf(uint32_t rate, const std::optional<CarrierSpec>& plan,
                                 const OFDMParams& ofdm, bool rx_is_iq) {
    if (!rx_is_iq) return 0.0;
    try {
        CarrierPlan p;
        if (plan.has_value()) {
            if (plan->route != CarrierRoute::IQPair) return 0.0;
            CarrierSpec spec = *plan;
            spec.modes.clear();   // the cutoff is a matter of the band alone,
            p = derivePlanOfBand(rate, spec);    // not of what the link needs
        } else {
            // No band plan: the band is the carrier's own allocation around 0 Hz.
            p.ok = true;
            p.route = CarrierRoute::IQPair;
            p.center_hz = 0.0;
            p.device_rate = rate;
            p.ofdm = ofdm;
            p.ofdm_rate_hz = static_cast<double>(ofdm.sample_rate);
            p.spacing_hz = ofdm.subcarrierSpacing();
            const BandEdges e = occupiedBandEdgesHz(ofdm);
            p.occupied_low_hz = e.low_hz;
            p.occupied_high_hz = e.high_hz;
        }
        return iqDcTrackerCutoffHz(p);
    } catch (const std::exception&) {
        return 0.0;
    }
}

RoutingConfig AudioEngine::plannedRouting(const RoutingSettings& rs, const ChannelRoute tx[kMaxCarriers],
                                          const ChannelRoute rx[kMaxCarriers], const bool enabled[kMaxCarriers],
                                          uint32_t rate, const std::vector<double>& iq_dc_cutoffs,
                                          std::string& refusal, std::string& carriers_off) {
    refusal.clear();
    carriers_off.clear();
    const bool multi = rs.capture_channels > 0 && rs.playback_channels > 0;
    if ((rs.capture_channels == 0) != (rs.playback_channels == 0)) {
        refusal = "Routing: give both channel counts, or neither.";
        return RoutingConfig{};
    }
    auto isReal0 = [](const ChannelRoute& r) {
        return r.kind == RouteKind::Real && r.ch == 0;
    };
    if (!multi) {
        // The device is opened as one mixed channel: every route is real(0)
        // and there is no pass-through.
        bool plain = rs.pass_through.empty();
        for (size_t i = 0; i < kMaxCarriers; ++i)
            if (enabled[i])
                plain = plain && isReal0(tx[i]) && isReal0(rx[i]);
        if (!plain) {
            refusal = "Routing: with the capture and playback channel counts 0 "
                      "the device is opened as one mixed channel, so every route "
                      "must be real(0) and there is no pass-through; set the "
                      "channel counts.";
            return RoutingConfig{};
        }
    }
    RoutingConfig cfg;
    cfg.device_rate_hz    = rate;
    cfg.capture_channels  = multi ? rs.capture_channels : uint16_t{1};
    cfg.playback_channels = multi ? rs.playback_channels : uint16_t{1};
    for (size_t i = 0; i < kMaxCarriers; ++i) {
        CarrierRouting cr;
        cr.active = enabled[i];
        cr.tx     = tx[i];
        cr.rx     = rx[i];
        cfg.carriers.push_back(cr);
    }
    cfg.pass_through = rs.pass_through;
    // The fixed gain is applied by the engine on the carriers' own copies (it
    // changes live and the pass-through must not see it), not by the router.
    cfg.capture_gain_db = 0.f;
    // An I/Q pair removes its DC with the router's tracker, whose cutoff each
    // carrier sets from its own band (the user's DC blocker setting is for
    // real routes, on the carrier's own blocker). A pair none of whose carriers
    // asks for a cutoff (a subcarrier at 0 Hz carries data there) runs no
    // tracker, which is what the band plan assumes: no fallback cutoff.
    cfg.iq_dc_cutoff_hz = 0.0;
    cfg.iq_dc_cutoff_by_carrier.assign(kMaxCarriers, 0.0);
    for (size_t i = 0; i < kMaxCarriers && i < iq_dc_cutoffs.size(); ++i)
        cfg.iq_dc_cutoff_by_carrier[i] = enabled[i] ? iq_dc_cutoffs[i] : 0.0;
    const std::string bad = validateRouting(cfg);
    if (bad.empty()) return cfg;
    // A routing that is invalid only because of the carriers (a route naming a
    // channel that is not there, two carriers on one channel) still passes the
    // composite through: the router runs with every carrier inactive.
    for (CarrierRouting& cr : cfg.carriers) cr.active = false;
    if (validateRouting(cfg).empty()) {
        carriers_off = bad;
        return cfg;
    }
    refusal = bad;
    return RoutingConfig{};
}

std::string AudioEngine::routingCarrierProblem() const {
    if (!multi_channel_) return "";
    // A route's kind must match its carrier's band plan (the loader's check,
    // for a state edited without a file). With the channel counts 0 an I/Q
    // plan with real(0) routes is the old wiring and runs as it did.
    for (const Carrier& c : carriers_) {
        if (!c.link) continue;
        const bool iq_plan = c.plan.has_value() &&
                             c.plan->route == CarrierRoute::IQPair;
        const struct { const char* name; const ChannelRoute* r; } dirs[2] = {
            {"tx_route", &routes_tx_[c.index]},
            {"rx_route", &routes_rx_[c.index]}};
        for (const auto& d : dirs) {
            const bool route_iq = d.r->kind == RouteKind::IQ;
            if (iq_plan && !route_iq)
                return "Carrier " + std::to_string(c.index + 1) +
                       "'s band plan is an I/Q pair but its " + d.name +
                       " is " + formatRoute(*d.r) +
                       "; use iq(<I>,<Q>) routes.";
            if (!iq_plan && route_iq)
                return "Carrier " + std::to_string(c.index + 1) +
                       "'s band plan is a real-IF carrier but its " +
                       d.name + " is " + formatRoute(*d.r) +
                       "; use real(<channel>) routes.";
        }
    }
    return "";
}

AudioEngine::DeviceKey AudioEngine::deviceKeyOfSnapshot() const {
    const bool enabled[kMaxCarriers] = {true, carriers_[1].enabled};
    DeviceKey k;
    k.rate      = modem_p_.sample_rate;
    k.automatic = snap_rate_automatic_;
    k.hw        = ecfg_.use_hw_audio;
    k.pb_index  = ecfg_.playback_device;
    k.cap_index = ecfg_.capture_device;
    k.pb_id     = ecfg_.playback_device_id;
    k.cap_id    = ecfg_.capture_device_id;
    k.pb_name   = ecfg_.playback_device_name;
    k.cap_name  = ecfg_.capture_device_name;
    k.cap_ch    = routing_snap_.capture_channels;
    k.pb_ch     = routing_snap_.playback_channels;
    k.tap_path  = ecfg_.tx_passband_tap_path;
    k.src_path  = ecfg_.rx_passband_source_path;
    k.loop      = ecfg_.loopback_channel;
    std::string refusal, off;
    std::vector<double> dc_cutoffs;
    for (const Carrier& c : carriers_)
        dc_cutoffs.push_back(iqDcCutoffOf(k.rate, c.plan, c.ofdm, rx_iq(c)));
    k.routing = plannedRouting(routing_snap_, routes_tx_, routes_rx_, enabled, k.rate,
                               dc_cutoffs, refusal, off);
    return k;
}

AudioEngine::DeviceKey AudioEngine::deviceKeyNow() const {
    RoutingSettings rs;
    ChannelRoute tx[kMaxCarriers], rx[kMaxCarriers];
    bool enabled[kMaxCarriers] = {true, false};
    DeviceKey k;
    std::optional<CarrierSpec> plans[kMaxCarriers];
    OFDMParams ofdms[kMaxCarriers];
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        rs        = state_.routing;
        tx[0]     = state_.carrier1_tx_route;
        rx[0]     = state_.carrier1_rx_route;
        tx[1]     = state_.carrier2.tx_route;
        rx[1]     = state_.carrier2.rx_route;
        enabled[1] = state_.carrier2.enabled;
        k.rate      = state_.modem.sample_rate;
        k.automatic = state_.device_rate_automatic;
        plans[0]  = state_.plan1;
        plans[1]  = state_.carrier2.plan;
        ofdms[0]  = state_.ofdm;
        ofdms[1]  = state_.carrier2.ofdm;
    }
    k.hw        = ecfg_.use_hw_audio;
    k.pb_index  = ecfg_.playback_device;
    k.cap_index = ecfg_.capture_device;
    k.pb_id     = ecfg_.playback_device_id;
    k.cap_id    = ecfg_.capture_device_id;
    k.pb_name   = ecfg_.playback_device_name;
    k.cap_name  = ecfg_.capture_device_name;
    k.cap_ch    = rs.capture_channels;
    k.pb_ch     = rs.playback_channels;
    k.tap_path  = ecfg_.tx_passband_tap_path;
    k.src_path  = ecfg_.rx_passband_source_path;
    k.loop      = ecfg_.loopback_channel;
    std::string refusal, off;
    std::vector<double> dc_cutoffs;
    for (size_t i = 0; i < kMaxCarriers; ++i)
        dc_cutoffs.push_back(iqDcCutoffOf(k.rate, plans[i], ofdms[i], rx[i].kind == RouteKind::IQ));
    k.routing = plannedRouting(rs, tx, rx, enabled, k.rate, dc_cutoffs, refusal, off);
    return k;
}

namespace {

bool sameRoute(const ChannelRoute& a, const ChannelRoute& b) {
    if (a.kind != b.kind || a.ch != b.ch) return false;
    return a.kind != RouteKind::IQ || a.ch_q == b.ch_q;
}

// Every field of the loopback channel model; a field added to the struct
// later has to be added here too.
bool sameLoopbackChannel(const LoopbackChannelConfig& a, const LoopbackChannelConfig& b) {
    return a.clock_ppm == b.clock_ppm && a.delay_samples == b.delay_samples &&
           a.snr_db == b.snr_db && a.seed == b.seed &&
           a.sample_rate_hz == b.sample_rate_hz &&
           a.composite.mono_level == b.composite.mono_level &&
           a.composite.pilot_level == b.composite.pilot_level &&
           a.composite.stereo_level == b.composite.stereo_level &&
           a.composite.rds_level == b.composite.rds_level &&
           a.freq_shift_hz == b.freq_shift_hz &&
           a.freq_shift_ramp_hz_per_s == b.freq_shift_ramp_hz_per_s &&
           a.fm_noise_density == b.fm_noise_density &&
           a.fm_noise_ref_hz == b.fm_noise_ref_hz;
}

}  // namespace

std::string AudioEngine::deviceKeyDifference(const DeviceKey& a, const DeviceKey& b) {
    if (a.hw != b.hw || a.pb_index != b.pb_index || a.cap_index != b.cap_index ||
        a.pb_id != b.pb_id || a.cap_id != b.cap_id ||
        a.pb_name != b.pb_name || a.cap_name != b.cap_name)
        return "playback or capture device";
    if (a.automatic != b.automatic || a.rate != b.rate) return "device rate";
    if (a.cap_ch != b.cap_ch || a.pb_ch != b.pb_ch) return "channel counts";
    if (a.tap_path != b.tap_path || a.src_path != b.src_path)
        return "passband test files";
    if (!sameLoopbackChannel(a.loop, b.loop)) return "software loopback channel";
    const RoutingConfig& x = a.routing;
    const RoutingConfig& y = b.routing;
    if (x.pass_through.size() != y.pass_through.size()) return "pass-through settings";
    for (size_t i = 0; i < x.pass_through.size(); ++i) {
        const PassThroughEntry& p = x.pass_through[i];
        const PassThroughEntry& q = y.pass_through[i];
        if (p.capture_ch != q.capture_ch || p.playback_ch != q.playback_ch ||
            p.delay_samples != q.delay_samples)
            return "pass-through settings";
    }
    if (x.carriers.size() != y.carriers.size()) return "carrier routes";
    for (size_t i = 0; i < x.carriers.size(); ++i) {
        if (x.carriers[i].active != y.carriers[i].active ||
            !sameRoute(x.carriers[i].tx, y.carriers[i].tx) ||
            !sameRoute(x.carriers[i].rx, y.carriers[i].rx))
            return "carrier routes";
    }
    if (x.iq_dc_cutoff_hz != y.iq_dc_cutoff_hz || x.iq_dc_cutoff_by_carrier != y.iq_dc_cutoff_by_carrier)
        return "I/Q DC tracker cutoff";
    return "";
}

size_t AudioEngine::mixCarriers(bool flush) {
    if (!router_) return 0;
    size_t frames = 0;
    if (passPaced()) {
        // The playback block is the capture's size, so the pass-through
        // stays in step with the device clock.
        frames = captured_this_tick_;
    } else {
        size_t n = flush ? 0 : std::numeric_limits<size_t>::max();
        bool any = false;
        for (Carrier& c : carriers_) {
            // A carrier runs when it has samples pending (a tail left after a
            // soft rebuild is mixed even though its carrier has no converter
            // yet), or it has a link and a converter and is not held. A held
            // carrier (blocked injection, refused mode or frame) ends its
            // burst and stops running once its lead-out has gone out, so it
            // never holds the others back. A carrier that is not held but has
            // nothing pending yet still counts: the mix starts all carriers
            // together (a first-burst test, 11c and 11d, fails if a carrier
            // that is about to emit is left out).
            const size_t a = pendingOf(c);
            const bool running = a > 0 || (c.link && c.tx_chan && !c.tx_held);
            if (!running) continue;
            n = flush ? std::max(n, a) : std::min(n, a);
            any = true;
        }
        if (!any) return 0;
        frames = n;
        if (multi_channel_ && hw_audio_ && !flush) {
            // The device ring takes whole frames; never more than it holds
            // room for.
            frames = std::min(frames, mc_tx_ring_->space() / pb_ch_);
        }
    }
    return playbackTick(frames);
}

size_t AudioEngine::playbackTick(size_t frames) {
    if (!router_ || frames == 0) return 0;
    // The station's composite on a device keeps a fixed margin ahead of the
    // playback. The correction (frames to drop, zero frames to insert) is
    // applied to the pass-through alone, inside the router's block: the
    // carriers' samples are added from frame 0 of the block as they come, so
    // a correction never jumps a carrier's timing. Priming at a device open
    // stays a write of zero frames into the empty ring: nothing of any
    // carrier is in the ring before it, so no carrier is cut.
    size_t pass_skip = 0, pass_insert = 0;
    if (multi_channel_ && hw_audio_ && passPaced()) {
        const size_t ch = pb_ch_;
        RingBuffer& ring = *mc_tx_ring_;
        auto writeZeroFrames = [&](size_t n) {
            zero_frames_.assign(n * ch, 0.f);
            (void)ringWriteWholeFrames(ring, zero_frames_.data(), n, ch);
        };
        if (!pass_primed_) {
            const size_t level = ring.available() / ch;
            if (level < pass_margin_frames_) writeZeroFrames(pass_margin_frames_ - level);
            else pass_owed_drop_ += level - pass_margin_frames_;
            pass_ur_seen_ = hw_audio_->playbackUnderrunFrames();
            pass_ov_seen_ = hw_audio_->captureOverrunFrames();
            pass_primed_ = true;
            pass_margin_now_.store(pass_margin_frames_, std::memory_order_relaxed);
            if (!pass_margin_said_) {
                pass_margin_said_ = true;
                notify(QString("Each pass-through adds a fixed margin of %1 samples "
                               "(%2 ms) to its configured delay so that a late "
                               "engine tick does not cut the station's composite; "
                               "the sound device's own input and output latency "
                               "comes on top.")
                           .arg(static_cast<qulonglong>(pass_margin_frames_))
                           .arg(static_cast<int>(std::lround(PASS_MARGIN_SECONDS * 1000.0))));
            }
        } else {
            const uint64_t ur = hw_audio_->playbackUnderrunFrames();
            const uint64_t ov = hw_audio_->captureOverrunFrames();
            if (ur < pass_ur_seen_) pass_ur_seen_ = 0;   // counters restarted (reopen)
            if (ov < pass_ov_seen_) pass_ov_seen_ = 0;
            const uint64_t gap = ur - pass_ur_seen_, lost = ov - pass_ov_seen_;
            pass_ur_seen_ = ur;
            pass_ov_seen_ = ov;
            const auto now = std::chrono::steady_clock::now();
            if (gap > 0) {
                pass_owed_drop_ += gap;
                pass_gaps_.fetch_add(1, std::memory_order_relaxed);
                pass_gap_frames_.fetch_add(gap, std::memory_order_relaxed);
                if (!pass_gap_said_) {
                    pass_gap_said_ = true;
                    notify(QString("The station's composite had a gap: the playback "
                                   "device ran out of samples for %1 frames because "
                                   "the engine was late by more than the %2 ms "
                                   "margin. The same number of frames is dropped, so "
                                   "the pass-through delay returns to its setting "
                                   "plus the margin.")
                               .arg(static_cast<qulonglong>(gap))
                               .arg(static_cast<int>(std::lround(PASS_MARGIN_SECONDS * 1000.0))));
                }
                pass_gap_last_ = now;
            } else if (pass_gap_said_ &&
                       now - pass_gap_last_ >= std::chrono::seconds(10)) {
                pass_gap_said_ = false;   // said again if a gap comes after 10 s without one
            }
            pass_owed_insert_ += lost;
        }
        const PassMarginStep st = passMarginStep(pass_owed_insert_, pass_owed_drop_,
                                                 frames, ring.space() / ch);
        pass_inserted_.fetch_add(st.insert, std::memory_order_relaxed);
        pass_dropped_.fetch_add(st.drop, std::memory_order_relaxed);
        pass_skip = st.drop;
        pass_insert = st.insert;
    }
    // From here `frames` is the block's length: the captured frames less the
    // pass-through frames dropped, plus the zero frames inserted.
    frames = router_->beginPlayback(frames, pass_skip, pass_insert);
    bool carrier_added = false;
    for (Carrier& c : carriers_) {
        if (pendingOf(c) == 0 && !(c.link && c.tx_chan)) {
            c.pending_now.store(0, std::memory_order_relaxed);
            continue;
        }
        const size_t got = std::min(frames, pendingOf(c));
        // A carrier that holds fewer samples than the block (a key-off tail,
        // or one that has not made its next frame yet) contributes silence
        // for the rest.
        if (got > 0) {
            carrier_added = true;
            if (routes_tx_[c.index].kind == RouteKind::IQ)
                router_->addIQ(c.index, c.tx_pending_iq.data() + c.tx_pending_head, got);
            else
                router_->addReal(c.index, c.tx_pending.data() + c.tx_pending_head, got);
            c.tx_pending_head += got;
        }
        const bool iq = routes_tx_[c.index].kind == RouteKind::IQ;
        const size_t made = iq ? c.tx_pending_iq.size() : c.tx_pending.size();
        if (c.tx_pending_head == made) {
            c.tx_pending.clear();
            c.tx_pending_iq.clear();
            c.tx_pending_head = 0;
        } else if (c.tx_pending_head > (size_t{1} << 20)) {
            if (iq)
                c.tx_pending_iq.erase(c.tx_pending_iq.begin(),
                                      c.tx_pending_iq.begin() +
                                          static_cast<std::ptrdiff_t>(c.tx_pending_head));
            else
                c.tx_pending.erase(c.tx_pending.begin(),
                                   c.tx_pending.begin() +
                                       static_cast<std::ptrdiff_t>(c.tx_pending_head));
            c.tx_pending_head = 0;
        }
        c.pending_now.store(pendingOf(c), std::memory_order_relaxed);
    }
    if (cal_tone_) {
        if (cal_tone_->active()) {
            const size_t k = cal_tone_carrier_;
            if (routes_tx_[k].kind == RouteKind::IQ) {
                tone_iq_.resize(frames);
                cal_tone_->generate(tone_iq_.data(), frames);
                tone_buf_.resize(frames);
                tone_buf_q_.resize(frames);
                for (size_t i = 0; i < frames; ++i) {
                    tone_buf_[i]   = tone_iq_[i].real();
                    tone_buf_q_[i] = tone_iq_[i].imag();
                }
                router_->addToChannel(routes_tx_[k].ch, tone_buf_.data(), frames);
                router_->addToChannel(routes_tx_[k].ch_q, tone_buf_q_.data(), frames);
            } else {
                tone_buf_.resize(frames);
                cal_tone_->generate(tone_buf_.data(), frames);
                router_->addToChannel(routes_tx_[k].ch, tone_buf_.data(), frames);
            }
            carrier_added = true;
        } else {
            cal_tone_.reset();
        }
    }
    pb_frames_.resize(frames * pb_ch_);
    router_->endPlayback(pb_frames_.data());

    float peak = 0.f;
    for (uint16_t ch = 0; ch < pb_ch_; ++ch) {
        const PlaybackChannelStats& ps = router_->playbackStats(ch);
        peak = std::max(peak, ps.peak);
        if (ch < status_.playback_peak_dbfs.size())
            status_.playback_peak_dbfs[ch] = ps.peak_dbfs;
    }
    const float peak_db = powerDb(peak * peak);
    live_stats_.tx_peak_dbfs = peak_db;
    live_stats_.tx_clipping  = (peak_db >= -0.1f);
    // The notice is armed again after one second of output below full scale:
    // peaks that hover around 0 dBFS must not repeat it with every chunk that
    // happens to fall just under.
    // A pass-through that carries values beyond full scale (the station's
    // own composite) is copied as it came and is not a carrier clipping.
    if (router_->overFullScale() && carrier_added) {
        sum_clip_clear_samples_ = 0;
        if (!sum_clip_reported_) {
            sum_clip_reported_ = true;
            // A carrier with a stated injection is sent at that level, whatever the TX gain.
            bool by_injection = false, by_gain = false;
            for (const Carrier& c : carriers_) {
                if (!c.link) continue;
                (injection_pct_[c.index] > 0.0 ? by_injection : by_gain) = true;
            }
            notify(QString("The carriers together reach %1 dBFS at the output "
                           "(above full scale); lower %2. The engine "
                           "does not limit.").arg(peak_db, 0, 'f', 1)
                       .arg(!by_injection ? "the TX gain" : by_gain ? "the injection or the TX gain" : "the injection"));
        }
    } else if (sum_clip_reported_) {
        sum_clip_clear_samples_ += frames;
        if (sum_clip_clear_samples_ >= modem_p_.sample_rate) {
            sum_clip_reported_      = false;
            sum_clip_clear_samples_ = 0;
        }
    }
    const size_t floats = frames * pb_ch_;
    if (tx_tap_ && std::fwrite(pb_frames_.data(), sizeof(float), floats, tx_tap_) != floats) {
        notify("The passband tap file could not be written (disk full?); the "
               "file is incomplete.");
        std::fclose(tx_tap_);
        tx_tap_ = nullptr;
    }
    size_t wrote = 0;
    if (multi_channel_) {
        if (hw_audio_) {
            wrote = ringWriteWholeFrames(*mc_tx_ring_, pb_frames_.data(), frames, pb_ch_);
        } else if (mc_loop_ring_) {
            // Software loopback: capture channel c hears playback channel
            // loopback_patch[c] (identity when the patch is empty).
            loop_scratch_.assign(frames * cap_ch_, 0.f);
            softwareLoopback(pb_frames_.data(), pb_ch_, loop_scratch_.data(), cap_ch_,
                             frames, ecfg_.loopback_patch);
            wrote = ringWriteWholeFrames(*mc_loop_ring_, loop_scratch_.data(), frames, cap_ch_);
        }
    } else {
        wrote = modem_->transmitRaw(pb_frames_.data(), frames);
    }
    if (wrote < frames && tx_short_writes_++ == 0) {
        notify(QString("The summed passband did not fit the transmit queue "
                       "(%1 of %2 samples written) - the on-air signal was cut.")
                   .arg(static_cast<qulonglong>(wrote))
                   .arg(static_cast<qulonglong>(frames)));
    }
    return wrote;
}

void AudioEngine::captureTick() {
    captured_this_tick_ = 0;
    if (!router_) return;
    // Up to 100 ms of the device's (or the loopback's) real passband per tick.
    const size_t want = modem_p_.sample_rate / 10;
    const size_t ch   = cap_ch_;
    cap_frames_.resize(want * ch);
    size_t frames = 0;
    const bool from_file = !ecfg_.rx_passband_source_path.empty();
    if (!from_file) {
        if (multi_channel_) {
            RingBuffer* ring = hw_audio_ ? mc_rx_ring_.get() : mc_loop_ring_.get();
            if (ring) {
                frames = std::min(captureLimit(want), ring->available() / ch);
                if (frames > 0) ring->read(cap_frames_.data(), frames * ch);
            }
        } else {
            frames = modem_->receiveRaw(cap_frames_.data(), captureLimit(want));
        }
        captureTaken(frames);
        if (hw_audio_) watchInput(frames);
    } else {
        // The source file replaces the device and the loopback: the loopback
        // ring is drained and discarded, and the file is read at the device
        // rate on the engine's clock (the pattern of feedIdleChannel).
        if (multi_channel_) {
            if (mc_loop_ring_) {
                const size_t drop = mc_loop_ring_->available();
                loop_scratch_.resize(drop);
                if (drop > 0) mc_loop_ring_->read(loop_scratch_.data(), drop);
            }
        } else {
            (void)modem_->receiveRaw(cap_frames_.data(), want);
        }
        if (!rx_src_) return;   // ended, or never opened (refused at start)
        const auto t = engineNow();
        if (!rx_src_started_) {
            rx_src_started_ = true;
            rx_src_last_    = t;
            rx_src_credit_  = 0.0;
            return;
        }
        double dt = std::chrono::duration<double>(t - rx_src_last_).count();
        rx_src_last_ = t;
        if (dt < 0.0) dt = 0.0;
        if (dt > 0.25) dt = 0.25;   // a stall must not bank a burst
        rx_src_credit_ += dt * static_cast<double>(modem_p_.sample_rate);
        const AudioEngineConfig::SourceStall& stall = ecfg_.rx_source_stall;
        if (stall.frames > 0 && rx_src_taken_ >= stall.at && rx_src_stalled_ < stall.frames) {
            const auto passed = std::min<uint64_t>(static_cast<uint64_t>(rx_src_credit_), stall.frames - rx_src_stalled_);
            rx_src_credit_ -= static_cast<double>(passed);
            rx_src_stalled_ += passed;
            std::fseek(rx_src_, static_cast<long>(passed * ch * sizeof(float)), SEEK_CUR);
            if (rx_src_stalled_ >= modem_p_.sample_rate)
                for (Carrier& c : carriers_) (void)samplesLost(c);
            return;
        }
        if (ecfg_.rx_source_block > 0 && rx_src_credit_ < static_cast<double>(ecfg_.rx_source_block)) return;
        const bool first_done = ecfg_.rx_source_hole.lost == 0 || rx_src_taken_ >= ecfg_.rx_source_hole.at;
        if (first_done && rx_src_holes_done_ < ecfg_.rx_source_more_holes.size()) {
            const AudioEngineConfig::SourceHole& next = ecfg_.rx_source_more_holes[rx_src_holes_done_];
            if (rx_src_taken_ >= next.at) {
                noteCaptureHole(0, next.lost);
                std::fseek(rx_src_, static_cast<long>(next.lost * ch * sizeof(float)), SEEK_CUR);
                ++rx_src_holes_done_;
            }
        }
        const AudioEngineConfig::SourceHole& hole = ecfg_.rx_source_hole;
        const bool to_come = hole.lost > 0 && rx_src_taken_ < hole.at;
        if (hole.lost > 0 && !rx_src_hole_noted_ && rx_src_taken_ + hole.early >= hole.at) {
            rx_src_hole_noted_ = true;
            noteCaptureHole(static_cast<size_t>(hole.at - rx_src_taken_), hole.lost);
        }
        reportCaptureHoles();
        size_t ask = captureLimit(static_cast<size_t>(rx_src_credit_));
        if (to_come) ask = std::min<size_t>(ask, static_cast<size_t>(hole.at - rx_src_taken_));
        if (stall.frames > 0 && rx_src_taken_ < stall.at) ask = std::min<size_t>(ask, static_cast<size_t>(stall.at - rx_src_taken_));
        if (rx_src_holes_done_ < ecfg_.rx_source_more_holes.size() && rx_src_taken_ < ecfg_.rx_source_more_holes[rx_src_holes_done_].at)
            ask = std::min<size_t>(ask, static_cast<size_t>(ecfg_.rx_source_more_holes[rx_src_holes_done_].at - rx_src_taken_));
        if (ask == 0) return;
        rx_src_credit_ -= static_cast<double>(ask);
        cap_frames_.resize(ask * ch);
        const size_t got = std::fread(cap_frames_.data(), sizeof(float), ask * ch, rx_src_);
        frames = got / ch;
        captureTaken(frames);
        rx_src_taken_ += frames;
        if (to_come && rx_src_taken_ == hole.at)
            std::fseek(rx_src_, static_cast<long>(hole.lost * ch * sizeof(float)), SEEK_CUR);
        if (got < ask * ch) {
            std::fclose(rx_src_);
            rx_src_ = nullptr;
            rx_src_ended_ = true;
            notify("The passband source file ended; nothing more is received.");
        }
    }
    if (frames == 0) return;

    // The channel model of the software loopback, per capture channel.
    const float* p = cap_frames_.data();
    if (multi_channel_ && !cap_channel_models_.empty()) {
        std::vector<std::vector<float>> out(ch);
        size_t n_out = std::numeric_limits<size_t>::max();
        for (size_t k = 0; k < ch; ++k) {
            plane_in_.resize(frames);
            for (size_t i = 0; i < frames; ++i) plane_in_[i] = cap_frames_[i * ch + k];
            cap_channel_models_[k]->process(plane_in_.data(), frames, out[k]);
            n_out = std::min(n_out, out[k].size());
        }
        if (n_out == 0) return;
        loop_scratch_.resize(n_out * ch);
        for (size_t k = 0; k < ch; ++k)
            for (size_t i = 0; i < n_out; ++i) loop_scratch_[i * ch + k] = out[k][i];
        p = loop_scratch_.data();
        frames = n_out;
    } else if (!multi_channel_ && sum_channel_) {
        sum_channel_->process(cap_frames_.data(), frames, chan_scratch_);
        p = chan_scratch_.data();
        frames = chan_scratch_.size();
        if (frames == 0) return;
    }

    router_->capture(p, frames);
    captured_this_tick_ = frames;
    // The pilot detector and the spectrum check read the pass-through's
    // capture channel as captured, before the carriers' fixed gain.
    calibrationCapture(p, frames);

    // Peaks and the input clip detector, per capture channel. The meter reads
    // carrier 1's channel, or the mean of its I and Q channels, and its clip
    // flag stands for every channel a carrier receives from.
    const auto feeds = [this](const Carrier& c, uint16_t k) {
        if (c.index >= routing_cfg_.carriers.size()) return false;
        const ChannelRoute& r = routing_cfg_.carriers[c.index].rx;
        return k == r.ch || (r.kind == RouteKind::IQ && k == r.ch_q);
    };
    uint64_t clipped = 0, rx_clipped = 0;
    double   rx_power = 0.0;
    size_t   rx_channels = 0;
    for (uint16_t k = 0; k < cap_ch_; ++k) {
        const CaptureChannelStats& cs = router_->captureStats(k);
        clipped += cs.clipped_samples;
        if (feeds(c1(), k)) {
            rx_power += cs.mean_square;
            ++rx_channels;
        }
        if (cs.clipped_samples != cap_clip_seen_[k])
            for (const Carrier& c : carriers_)
                if (c.link && feeds(c, k)) rx_clipped = 1;
        if (k < status_.capture_peak_dbfs.size())
            status_.capture_peak_dbfs[k] = (cs.peak > 0.f)
                ? 20.f * std::log10(cs.peak) : -200.f;
        if (cs.clipped_samples != cap_clip_seen_[k]) {
            cap_clip_seen_[k]  = cs.clipped_samples;
            cap_clip_clean_[k] = 0;
            if (!cap_clip_reported_[k]) {
                cap_clip_reported_[k] = 1;
                notify(QString("Capture channel %1 reaches full scale; lower the "
                               "level ahead of the converter.").arg(k));
            }
        } else if (cap_clip_reported_[k]) {
            cap_clip_clean_[k] += frames;
            if (cap_clip_clean_[k] >= modem_p_.sample_rate) {
                cap_clip_reported_[k] = 0;
                cap_clip_clean_[k]    = 0;
            }
        }
    }
    status_.capture_clipped_samples = clipped;
    if (rx_channels > 0)
        meterInput(rx_power / static_cast<double>(rx_channels), rx_clipped, frames,
                   modem_p_.sample_rate, true);

    // The carriers' inputs: a copy each (the fixed gain and the DC blocker
    // are theirs; the router's views stay as captured).
    const bool gain = (rx_gain_db_live_ != 0.f);
    const float k = gain ? std::pow(10.f, rx_gain_db_live_ / 20.f) : 1.f;
    for (Carrier& c : carriers_) {
        if (!c.link || !c.rx_chan) continue;
        if (rx_iq(c)) {
            const ComplexSample* v = router_->rxIQ(c.index);
            if (!v) continue;
            iq_scratch_.assign(v, v + frames);
            if (gain)
                for (ComplexSample& s : iq_scratch_) s *= k;
            c.rx_chan->process(iq_scratch_.data(), frames, c.rx_out);
        } else {
            const float* v = router_->rxReal(c.index);
            if (!v) continue;
            const float* q = v;
            if (gain || modem_p_.enable_dc_blocker) {
                chan_scratch_.assign(v, v + frames);
                q = chan_scratch_.data();
                if (gain)
                    for (size_t i = 0; i < frames; ++i) chan_scratch_[i] *= k;
                if (modem_p_.enable_dc_blocker) c.rx_dc.process(chan_scratch_.data(), frames);
            }
            c.rx_chan->process(q, frames, c.rx_out);
        }
    }
}

// =========================================================================
// Level calibration
// =========================================================================

// Pilot detector and spectrum-check bands for this build. Runs in initDSP
// after the carriers' converters and the peak reducer exist.
//
// A soft rebuild keeps what the composite alone decides: the pilot detector
// (and a reference taken from it) while the pilot's inputs are unchanged, and
// the last spectrum result while the bands are unchanged. A moved or
// reconfigured carrier changes the bands: a keyed transmitter then checks
// again at once, with its carriers silent.
AudioEngine::ToneRefKey AudioEngine::toneRefKeyNow(size_t carrier) const {
    ToneRefKey k;
    k.hw       = hw_audio_ != nullptr;
    k.pb_index = ecfg_.playback_device;
    k.pb_id    = ecfg_.playback_device_id;
    k.pb_name  = ecfg_.playback_device_name;
    k.rate     = modem_p_.sample_rate;
    k.route    = routes_tx_[std::min<size_t>(carrier, kMaxCarriers - 1)];
    return k;
}

void AudioEngine::setupCalibration(bool soft) {
    // The tone's reference holds for the device, the rate, and the route it
    // was measured on. Any of them changed, and the reading is void.
    if (inj_ref_from_tone_) {
        size_t k = 0;
        for (size_t i = 0; i < kMaxCarriers; ++i) {
            if (sameRoute(routes_tx_[i], tone_ref_key_.route)) { k = i; break; }
        }
        const ToneRefKey now = toneRefKeyNow(k);
        const char* what = nullptr;
        std::string route_what;
        if (now.hw != tone_ref_key_.hw || now.pb_index != tone_ref_key_.pb_index ||
            now.pb_id != tone_ref_key_.pb_id || now.pb_name != tone_ref_key_.pb_name) {
            what = "playback device";
        } else if (now.rate != tone_ref_key_.rate) {
            what = "device rate";
        } else if (!sameRoute(now.route, tone_ref_key_.route)) {
            route_what = "transmit route of carrier " + std::to_string(cal_tone_carrier_ + 1);
            what = route_what.c_str();
        }
        if (what) {
            inj_ref_           = InjectionReference{};
            inj_ref_from_tone_ = false;
            inj_ref_route_     = ChannelRoute{};
            notify(QString("The calibration tone's reference no longer applies: the %1 "
                           "changed since it was measured. Sound the tone and enter the "
                           "monitor reading again before a carrier with an injection is "
                           "keyed.").arg(QString::fromUtf8(what)));
        }
    }
    const std::vector<SpectrumBand> old_bands = spec_bands_;
    const std::string old_problem = spec_setup_problem_;
    spec_setup_problem_.clear();
    const SpecState old_state = spec_state_;
    std::unique_ptr<SpectrumCheck> old_check = std::move(spec_check_);
    const bool        old_checked = status_.calibration.spectrum_checked;
    const bool        old_clear   = status_.calibration.spectrum_clear;
    const std::string old_result  = status_.calibration.spectrum_result;
    const bool have_pass = route_ == PassbandRoute::Summed && router_ && pass_active_ &&
                           !routing_cfg_.pass_through.empty();
    // The entry the pilot and the spectrum check read: the one whose playback
    // channel carries carrier 1's real route, else carrier 2's, else the
    // first. A carrier on any other entry's channel is refused below.
    check_entry_ = 0;
    if (have_pass) {
        bool found = false;
        for (size_t k = 0; k < kMaxCarriers && !found; ++k) {
            const Carrier& c = carriers_[k];
            if (!c.link || !c.tx_chan || routes_tx_[k].kind != RouteKind::Real) continue;
            for (size_t j = 0; j < routing_cfg_.pass_through.size(); ++j) {
                if (routing_cfg_.pass_through[j].playback_ch == routes_tx_[k].ch) {
                    check_entry_ = j;
                    found = true;
                    break;
                }
            }
        }
    }
    const bool keep_pilot = soft && have_pass && pilot_ &&
        cal_.pilot_injection_percent > 0.0 &&
        pilot_key_cap_ch_ == routing_cfg_.pass_through[check_entry_].capture_ch &&
        pilot_key_hz_     == cal_.pilot_hz &&
        pilot_key_pct_    == cal_.pilot_injection_percent &&
        pilot_key_rate_   == modem_p_.sample_rate;
    if (!keep_pilot) {
        pilot_.reset();
        pilot_seen_present_ = false;
        pilot_present_frames_ = 0;
        pilot_refusal_.clear();
        if (!inj_ref_from_tone_) inj_ref_ = InjectionReference{};
    }
    // The full-scale volts are for display only (they scale no level), so a
    // change of them keeps the reference; only the displayed volts follow.
    if (inj_ref_.ok) {
        inj_ref_.volts_per_percent = (cal_.full_scale_volts_peak > 0.0)
            ? inj_ref_.fs_per_percent * cal_.full_scale_volts_peak : 0.0;
    }
    pilot_key_cap_ch_ = have_pass ? routing_cfg_.pass_through[check_entry_].capture_ch : uint16_t{0};
    pilot_key_hz_     = cal_.pilot_hz;
    pilot_key_pct_    = cal_.pilot_injection_percent;
    pilot_key_rate_   = modem_p_.sample_rate;
    spec_check_.reset();
    spec_state_ = SpecState::Idle;
    spec_bands_.clear();
    cal_tone_.reset();
    tone_clock_started_ = false;
    tone_credit_        = 0.0;
    for (Carrier& c : carriers_) {
        // A soft rebuild keeps the carrier's last unit peak as a provisional
        // level (the peak at 99.99 % of an OFDM signal is set by the
        // allocation and the peak reducer, not by the constellation); the new
        // measurement replaces it when it arrives.
        // Only while what sets the peak is unchanged: a changed allocation,
        // peak reducer, converter filter, or route kind moves the peak, and
        // the carrier then waits for the new figure as at a first build.
        if (!(soft && c.link && c.tx_chan && injection_pct_[c.index] > 0.0 &&
              c.unit_peak > 0.0 && c.unit_peak_key == unitPeakKey(unitPeakInputOf(c))))
            c.unit_peak = 0.0;
        c.unit_peak_now.store(c.unit_peak, std::memory_order_relaxed);
        c.inj_ready    = false;
        c.inj_reported = false;
        c.inj_gain_said = false;
        c.inj_why.clear();
        startUnitPeak(c);
    }
    status_.calibration = CalibrationReadout{};
    for (size_t i = 0; i < kMaxCarriers; ++i)
        status_.calibration.injection_percent[i] = injection_pct_[i];

    if (route_ == PassbandRoute::Summed && router_ && pass_active_ &&
        !routing_cfg_.pass_through.empty()) {
        const PassThroughEntry& e = routing_cfg_.pass_through[check_entry_];
        cal_cap_ch_ = e.capture_ch;
        if (cal_.pilot_injection_percent > 0.0 && !keep_pilot) {
            try {
                PilotDetectorConfig pc;
                pc.pilot_hz = cal_.pilot_hz;
                pilot_ = std::make_unique<PilotDetector>(modem_p_.sample_rate, pc);
            } catch (const std::invalid_argument& ex) {
                pilot_refusal_ = ex.what();
                notify(QString("The pilot reference is off: %1")
                           .arg(QString::fromUtf8(ex.what())));
            }
        }
        if (cal_.spectrum_check) {
            struct Hull { size_t carrier; double low_hz, high_hz, guard_hz; };
            std::vector<Hull> hulls;
            std::vector<BandSegment> keep_out;
            for (const Carrier& c : carriers_) {
                if (!c.link || !c.tx_chan) continue;
                if (routes_tx_[c.index].kind != RouteKind::Real) continue;
                if (routes_tx_[c.index].ch != e.playback_ch) {
                    // On a channel that carries another entry's pass-through:
                    // the check and the pilot read the wrong capture channel.
                    for (const PassThroughEntry& o : routing_cfg_.pass_through) {
                        if (o.playback_ch != routes_tx_[c.index].ch) continue;
                        if (spec_setup_problem_.empty()) {
                            spec_setup_problem_ =
                                "Carrier " + std::to_string(c.index + 1) +
                                " transmits on playback channel " + std::to_string(o.playback_ch) +
                                ", which carries the pass-through from capture channel " +
                                std::to_string(o.capture_ch) +
                                ", but the spectrum check and the pilot read capture channel " +
                                std::to_string(e.capture_ch) +
                                ". No carrier is keyed while the check is on; put both "
                                "carriers on one pass-through channel or turn the spectrum "
                                "check off.";
                        }
                        break;
                    }
                    continue;
                }
                std::vector<BandSegment> segs;
                if (c.plan.has_value()) {
                    segs = c.plan->segments;
                } else {
                    const BandEdges edges = occupiedBandEdgesHz(c.ofdm);
                    segs.push_back({c.center_hz + edges.low_hz, c.center_hz + edges.high_hz});
                }
                try {
                    const std::vector<SpectrumBand> b = spectrumBandsFor(
                        segs, c.index,
                        kSpectrumGuardSpacings * c.ofdm.subcarrierSpacing(),
                        modem_p_.sample_rate);
                    spec_bands_.insert(spec_bands_.end(), b.begin(), b.end());
                    double lo = segs.front().f_low_hz, hi = segs.front().f_high_hz;
                    for (const BandSegment& sg : segs) {
                        lo = std::min(lo, sg.f_low_hz);
                        hi = std::max(hi, sg.f_high_hz);
                    }
                    hulls.push_back({c.index, lo, hi,
                                     kSpectrumGuardSpacings * c.ofdm.subcarrierSpacing()});
                    if (c.plan.has_value()) {
                        for (const BandSegment& k : c.plan->keep_out)
                            keep_out.push_back(k);
                    }
                } catch (const std::exception& ex) {
                    if (spec_setup_problem_.empty()) {
                        std::string w = ex.what();
                        if (!w.empty() && w.back() != '.') w += '.';
                        spec_setup_problem_ =
                            "The spectrum check of carrier " + std::to_string(c.index + 1) +
                            " cannot be set up: " + w +
                            " No carrier is keyed while the check is on; correct the plan "
                            "or turn the spectrum check off.";
                    }
                }
            }
            // A signal that fills a segment and its guards would read clear
            // against guards alone. Each carrier also gets one reference band
            // beside its hull: clear of every carrier's segments and guards
            // by one guard, of every keep-out, of 0 Hz, and of the device's
            // half rate by one guard. It is placed above the hull first, then
            // below, in steps of half its width.
            //
            // Width: 8 guards (32 subcarrier spacings), but never more than
            // the guards' own total divided by the number of references, so
            // the references hold at most half of the floor's bins (at 32
            // spacings against 8 per segment they held 80 %, and a reference
            // band full of program would have lifted the floor of the whole
            // check). When that stretch is not free the width is halved down
            // to 2 spacings; the check lengthens its FFT until the floor has
            // 32 bins.
            //
            // With a pilot configured the composite is an FM multiplex, and
            // below 60 kHz it is program in the standard multiplex's own
            // figures: L+R to 15 kHz, the 19 kHz pilot, L-R from 23 to 53 kHz,
            // and RDS at 57 kHz plus or minus 2.4 kHz. A reference band there
            // would read the program as the floor and report it as a guard of
            // the carrier at every key-on, so with a pilot no reference band
            // lies below 60 kHz.
            constexpr double kMultiplexProgramCeilingHz = 60000.0;
            const bool multiplex = cal_.pilot_injection_percent > 0.0;
            const double nyq = static_cast<double>(modem_p_.sample_rate) / 2.0;
            double guard_total_hz = 0.0;
            for (const SpectrumBand& b : spec_bands_) {
                if (b.kind == SpectrumBandKind::Guard) guard_total_hz += b.high_hz - b.low_hz;
            }
            for (const Hull& h : hulls) {
                if (!spec_setup_problem_.empty()) break;
                const double w_full = std::min(
                    8.0 * h.guard_hz,
                    guard_total_hz / static_cast<double>(hulls.size()));
                const double w_min = h.guard_hz / 2.0;
                double w = w_full;
                const auto free_at = [&](double lo) {
                    const double hi = lo + w;
                    if (lo < h.guard_hz || hi > nyq - h.guard_hz) return false;
                    if (multiplex && lo < kMultiplexProgramCeilingHz) return false;
                    for (const SpectrumBand& b : spec_bands_) {
                        if (lo < b.high_hz + h.guard_hz && hi > b.low_hz - h.guard_hz)
                            return false;
                    }
                    for (const BandSegment& k : keep_out) {
                        if (lo < k.f_high_hz + h.guard_hz && hi > k.f_low_hz - h.guard_hz)
                            return false;
                    }
                    return true;
                };
                bool placed = false;
                double lo = 0.0;
                for (; w >= w_min && w > 0.0 && !placed; w /= 2.0) {
                    for (double t = h.high_hz + h.guard_hz; t + w <= nyq && !placed; t += w / 2.0) {
                        if (free_at(t)) { lo = t; placed = true; }
                    }
                    for (double t = h.low_hz - h.guard_hz - w; t >= h.guard_hz && !placed;
                         t -= w / 2.0) {
                        if (free_at(t)) { lo = t; placed = true; }
                    }
                    if (placed) break;
                }
                if (placed) {
                    spec_bands_.push_back({lo, lo + w, SpectrumBandKind::Guard, h.carrier});
                } else {
                    spec_setup_problem_ =
                        "The spectrum check of carrier " + std::to_string(h.carrier + 1) +
                        " cannot be set up: no stretch of " + std::to_string(static_cast<long>(w_min)) +
                        " Hz of the composite lies outside every carrier's segments and guards "
                        "and below the device's half rate" +
                        (multiplex ? std::string(" (and, with a pilot configured, above 60 kHz, "
                                                 "where the program ends)")
                                   : std::string()) +
                        ", so there is no reference for the "
                        "floor. No carrier is keyed while the check is on; correct the plan "
                        "or turn the spectrum check off.";
                }
            }
        }
    } else if (cal_.pilot_injection_percent > 0.0 && route_ == PassbandRoute::Summed) {
        pilot_refusal_ = "The pilot injection is set, but there is no pass-through "
                         "to read the pilot from.";
    }
    // The spectrum result stays valid while the bands are the same, band for
    // band (a field added to SpectrumBand has to be compared here too).
    bool same_bands = soft && old_bands.size() == spec_bands_.size() &&
                      old_problem == spec_setup_problem_;
    for (size_t i = 0; same_bands && i < old_bands.size(); ++i) {
        same_bands = old_bands[i].low_hz == spec_bands_[i].low_hz &&
                     old_bands[i].high_hz == spec_bands_[i].high_hz &&
                     old_bands[i].kind == spec_bands_[i].kind &&
                     old_bands[i].carrier == spec_bands_[i].carrier;
    }
    if (same_bands) {
        spec_state_ = old_state;
        spec_check_ = std::move(old_check);
        status_.calibration.spectrum_checked = old_checked;
        status_.calibration.spectrum_clear   = old_clear;
        status_.calibration.spectrum_result  = old_result;
    }
    applyInjectionAll();
    // The carriers moved while keyed: they are silent while the check runs,
    // and the composite keeps passing.
    if (soft && !same_bands && tx_enabled_ && prev_tx_enabled_) beginSpectrumCheck();
}

AudioEngine::UnitPeakResult AudioEngine::measureUnitPeak(UnitPeakInput in) {
    // Runs on a worker thread: it reads only `in` and touches no engine member.
    UnitPeakResult res;
    while (in.hold && in.hold->load())
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    try {
        CarrierTx tx(in.link_cfg);
        std::unique_ptr<PAPRReducer> pr;
        if (in.papr) {
            pr = makePaprReducer(in.ofdm, tx, in.papr_cfg);
            tx.setPAPRReducer(pr.get());
        }
        TxChannelizer chan(in.chan);
        const bool iq = in.iq;
        std::vector<float> out, flat;
        ComplexBuf burst;
        ComplexBuf out_iq;
        std::mt19937 rng(0x5eed + static_cast<unsigned>(in.index));
        tx.markDiscontinuity();
        chan.keyUp();
        const size_t want = 480000;   // device samples; the estimate needs at least 100,000
        size_t have = 0;
        std::vector<uint8_t> payload;
        for (size_t frames = 0; have < want && frames < 100000; ++frames) {
            const size_t room = tx.framePayloadBytes();
            if (room > 8) {
                payload.resize(std::min<size_t>(room - 8, kLinkMaxPacketBytes));
                for (uint8_t& b : payload) b = static_cast<uint8_t>(rng());
                (void)tx.push(0, payload.data(), payload.size());
            }
            burst.clear();
            if (tx.emitFrame(burst) == 0) break;
            if (iq) {
                chan.process(burst.data(), burst.size(), out_iq);
                for (const ComplexSample& s : out_iq) {
                    flat.push_back(s.real());
                    flat.push_back(s.imag());
                }
                have += out_iq.size();
                out_iq.clear();
            } else {
                chan.process(burst.data(), burst.size(), out);
                flat.insert(flat.end(), out.begin(), out.end());
                have += out.size();
                out.clear();
            }
        }
        std::string pw;
        const double peak = measuredPeak(flat.data(), flat.size(), 1e-4, pw);
        if (!(peak > 0.0)) {
            res.why = pw.empty() ? std::string("The carrier's peak could not be measured.") : pw;
            return res;
        }
        res.peak = peak;
        return res;
    } catch (const std::exception& ex) {
        res.peak = 0.0;
        res.why = std::string("The carrier's peak could not be measured: ") + ex.what();
        return res;
    }
}

AudioEngine::UnitPeakInput AudioEngine::unitPeakInputOf(const Carrier& c) const {
    UnitPeakInput in;
    in.link_cfg = c.link_cfg;
    in.chan     = txChannelizerConfigOf(c);
    in.ofdm     = c.ofdm;
    in.papr_cfg = ecfg_.papr;
    in.papr     = (c.index == 0 && papr_ != nullptr);
    in.iq       = (routes_tx_[c.index].kind == RouteKind::IQ);
    in.index    = c.index;
    in.hold     = peak_hold_.load() ? &peak_hold_ : nullptr;
    return in;
}

std::string AudioEngine::unitPeakKey(const UnitPeakInput& in) {
    const OFDMParams& o = in.ofdm;
    char b[512];
    std::snprintf(b, sizeof b,
                  "n%u/%u/%u/%u/%g/%d/%u/%u/%g/%g|f%u|c%g/%d|r%u/%u|p%d/%d/%g/%d/%g/%g|i%d|x%zu",
                  static_cast<unsigned>(o.fft_size), static_cast<unsigned>(o.cp_samples),
                  static_cast<unsigned>(o.sample_rate), static_cast<unsigned>(o.pilot_spacing),
                  static_cast<double>(o.pilot_boost_db), o.dc_null ? 1 : 0,
                  static_cast<unsigned>(o.guard_left), static_cast<unsigned>(o.guard_right),
                  static_cast<double>(o.target_bw_hz), static_cast<double>(o.papr_reserve_fraction),
                  static_cast<unsigned>(in.link_cfg.air.preamble_every_frames),
                  in.chan.center_hz, in.chan.complex_output ? 1 : 0,
                  static_cast<unsigned>(in.chan.filters.rate.up),
                  static_cast<unsigned>(in.chan.filters.rate.down),
                  in.papr ? 1 : 0, in.papr_cfg.enabled ? 1 : 0,
                  static_cast<double>(in.papr_cfg.target_papr_db), in.papr_cfg.max_iterations,
                  static_cast<double>(in.papr_cfg.step_size),
                  static_cast<double>(in.papr_cfg.reserve_fraction),
                  in.iq ? 1 : 0, in.index);
    std::string k = b;
    for (const CarrierRun& r : o.explicit_runs)
        k += "/" + std::to_string(r.first_freq) + ":" + std::to_string(r.count);
    // The converter's transmit taps, as a 64-bit FNV-1a over their bytes.
    uint64_t h = 1469598103934665603ull;
    for (const float t : in.chan.filters.tx.taps) {
        uint32_t u;
        std::memcpy(&u, &t, sizeof u);
        for (int s = 0; s < 32; s += 8) {
            h ^= static_cast<uint64_t>((u >> s) & 0xFFu);
            h *= 1099511628211ull;
        }
    }
    k += "|t" + std::to_string(in.chan.filters.tx.taps.size()) + ":" + std::to_string(h);
    return k;
}

void AudioEngine::startUnitPeak(Carrier& c) {
    // A measurement still running for this carrier is dropped once it is
    // ready, never waited for here.
    if (c.peak_job.valid()) stale_peak_jobs_.push_back(std::move(c.peak_job));
    c.peak_why.clear();
    if (!(injection_pct_[c.index] > 0.0) || !c.link || !c.tx_chan) return;
    UnitPeakInput in = unitPeakInputOf(c);
    const std::string key = unitPeakKey(in);
    // Under simulated ticks the job runs here and now, so the tests stay
    // deterministic; it is still out of every tick.
    const bool deferred = sim_requested_.load() && !peak_hold_.load();
    try {
        c.peak_job = std::async(deferred ? std::launch::deferred : std::launch::async,
                                &AudioEngine::measureUnitPeak, std::move(in));
        c.peak_job_key = key;
    } catch (const std::system_error&) {
        c.inj_why = "The carrier's peak could not be measured: no worker thread "
                    "could be started.";
        c.peak_why = c.inj_why;
        notify(QString::fromStdString(c.inj_why));
        return;
    }
    if (deferred) finishUnitPeak(c);
}

void AudioEngine::finishUnitPeak(Carrier& c) {
    const UnitPeakResult r = c.peak_job.get();
    if (r.peak > 0.0) {
        c.peak_why.clear();
        c.unit_peak = r.peak;
        c.unit_peak_key = c.peak_job_key;
        c.unit_peak_now.store(r.peak, std::memory_order_relaxed);
        if (inj_ref_.ok) (void)applyInjection(c);
    } else {
        c.unit_peak = 0.0;
        c.unit_peak_now.store(0.0, std::memory_order_relaxed);
        c.inj_ready = false;
        c.inj_why   = r.why;
        c.peak_why  = r.why;
        // With a reference, applyInjection() says it when it next runs.
        if (!inj_ref_.ok) notify(QString::fromStdString(r.why));
    }
}

void AudioEngine::pollUnitPeaks() {
    for (Carrier& c : carriers_) {
        if (c.peak_job.valid() &&
            c.peak_job.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
            finishUnitPeak(c);
    }
    for (size_t i = stale_peak_jobs_.size(); i-- > 0;) {
        if (stale_peak_jobs_[i].wait_for(std::chrono::seconds(0)) == std::future_status::ready)
            stale_peak_jobs_.erase(stale_peak_jobs_.begin() + static_cast<std::ptrdiff_t>(i));
    }
}

double AudioEngine::carrierPeakAtUnitGain(Carrier& c, std::string& why) {
    if (c.unit_peak > 0.0) return c.unit_peak;
    if (!c.link || !c.tx_chan) {
        why = "The carrier has no converter to measure.";
        return 0.0;
    }
    // A measurement under way is waiting, not a fault: no sentence.
    why = c.peak_job.valid() ? std::string()
        : (c.peak_why.empty() ? std::string("The carrier's peak was not measured.")
                              : c.peak_why);
    return 0.0;
}

bool AudioEngine::applyInjection(Carrier& c) {
    c.inj_ready = false;
    c.inj_why.clear();
    const double pct = injection_pct_[c.index];
    if (!(pct > 0.0)) return false;
    if (!inj_ref_.ok) return false;
    if (!sameRoute(routes_tx_[c.index], inj_ref_route_)) {
        c.inj_why = "Carrier " + std::to_string(c.index + 1) + " transmits on " +
                    formatRoute(routes_tx_[c.index]) +
                    ", but the injection reference was measured on " +
                    formatRoute(inj_ref_route_) +
                    ", so its level cannot be set from it. Move the carrier to " +
                    formatRoute(inj_ref_route_) + ", or calibrate " +
                    formatRoute(routes_tx_[c.index]) + " with the tone.";
        if (!c.inj_reported) {
            c.inj_reported = true;
            notify(QString::fromStdString(c.inj_why));
        }
        return false;
    }
    if (route_ != PassbandRoute::Summed || !c.link || !c.tx_chan) return false;
    std::string why;
    const double peak = carrierPeakAtUnitGain(c, why);
    if (!(peak > 0.0) && c.peak_job.valid()) return false;   // the measurement is under way
    double g = 0.0;
    if (peak > 0.0) g = carrierGainForInjection(inj_ref_, pct, peak, c.index, why);
    if (!(g > 0.0)) {
        c.inj_why = why;
        notify(QString::fromStdString(why));
        return false;
    }
    c.level_db    = static_cast<float>(20.0 * std::log10(g));
    c.inj_ready   = true;
    c.inj_reported = false;
    if (tx_gain_db_ != 0.f && !c.inj_gain_said) {
        c.inj_gain_said = true;
        notify(QString("Carrier %1's level is set by its injection (%2 %); the TX "
                       "gain does not apply to it.").arg(c.index + 1).arg(pct, 0, 'g', 6));
    }
    return true;
}

void AudioEngine::applyInjectionAll() {
    for (Carrier& c : carriers_)
        if (c.link && injection_pct_[c.index] > 0.0) (void)applyInjection(c);
}

bool AudioEngine::injectionBlocked(Carrier& c) {
    const double pct = injection_pct_[c.index];
    if (c.index == 0) status_.link_refusal.clear();   // set again below while it holds
    if (!(pct > 0.0) || c.inj_ready) return false;
    // The unit peak is being measured and there is no earlier figure to go on:
    // waiting, not a fault.
    if (c.peak_job.valid() && !(c.unit_peak > 0.0)) return true;
    if (!c.inj_reported) {
        std::string reason;
        if (route_ != PassbandRoute::Summed) {
            reason = "an injection needs the routing layer: set the capture and "
                     "playback channel counts";
        } else if (inj_ref_.ok) {
            reason = c.inj_why.empty() ? std::string("its level could not be set")
                                       : c.inj_why;
        } else if (pilot_) {
            const PilotReading r = pilot_->reading();
            // The pilot needs its averaging time; that is waiting, not a fault.
            // A pilot that is present but not yet settled is waiting too.
            if (!r.valid || r.present) return true;
            reason = r.problem;
        } else if (!pilot_refusal_.empty()) {
            reason = pilot_refusal_;
        } else {
            reason = "no pilot injection is set and no monitor reading was entered "
                     "for the calibration tone";
        }
        c.inj_reported = true;
        const QString msg = QString("Carrier %1 has an injection of %2 % but no reference yet: %3. "
                       "It is not keyed until the pilot is measured or the tone is "
                       "calibrated.")
                   .arg(c.index + 1).arg(pct, 0, 'g', 6)
                   .arg(QString::fromStdString(reason));
        if (c.index == 0) injection_refusal_ = msg.toStdString();
        notify(msg);
    }
    if (c.index == 0 && c.inj_reported) status_.link_refusal = injection_refusal_;
    return true;
}

void AudioEngine::calibrationCapture(const float* p, size_t frames) {
    if (!pilot_ && spec_state_ != SpecState::Measuring) return;
    const size_t ch = cap_ch_;
    if (cal_cap_ch_ >= ch) return;
    cal_plane_.resize(frames);
    for (size_t i = 0; i < frames; ++i) cal_plane_[i] = p[i * ch + cal_cap_ch_];
    if (pilot_) {
        pilot_->process(cal_plane_.data(), frames);
        const PilotReading r = pilot_->reading();
        // The reading is a one-second average: when the pilot appears after
        // the start (or after silence) the average still holds the silence.
        // The reference is taken once the pilot has been present for a whole
        // averaging window.
        if (r.present) pilot_present_frames_ += frames;
        else pilot_present_frames_ = 0;
        const size_t settle = static_cast<size_t>(
            PilotDetectorConfig{}.average_s * static_cast<double>(modem_p_.sample_rate));
        if (r.present && !pilot_seen_present_ && pilot_present_frames_ >= settle) {
            pilot_seen_present_ = true;
            const InjectionReference pref = injectionFromPilot(
                r, cal_.pilot_injection_percent, cal_.full_scale_volts_peak);
            if (!pref.ok) {
                // A tone reference, if there is one, stays.
                notify(QString::fromStdString(pref.refusal));
            } else {
                // The pilot is measured on the chain itself: it is the live
                // reference and replaces the tone's reading.
                if (inj_ref_.ok && inj_ref_from_tone_) {
                    notify(QString("The pilot on capture channel %1 now sets the "
                                   "injection reference; it replaces the calibration "
                                   "tone's reading.").arg(cal_cap_ch_));
                }
                inj_ref_           = pref;
                inj_ref_from_tone_ = false;
                inj_ref_route_     = ChannelRoute{RouteKind::Real,
                    routing_cfg_.pass_through.empty()
                        ? uint16_t{0}
                        : routing_cfg_.pass_through[std::min(check_entry_, routing_cfg_.pass_through.size() - 1)].playback_ch,
                    1};
                applyInjectionAll();
            }
        }
    }
    if (spec_state_ == SpecState::Measuring && spec_check_) {
        spec_check_->process(cal_plane_.data(), frames);
        if (spec_check_->complete()) finishSpectrumCheck();
    }
}

void AudioEngine::beginSpectrumCheck() {
    spec_check_.reset();
    spec_state_ = SpecState::Idle;
    if (!pass_active_ || !passPaced() || !cal_.spectrum_check) return;
    if (!spec_setup_problem_.empty()) {
        // A check that cannot be set up must not let the carrier go out unchecked.
        spec_state_ = SpecState::Refused;
        status_.calibration.spectrum_checked = true;
        status_.calibration.spectrum_result  = spec_setup_problem_;
        notify(QString::fromStdString(spec_setup_problem_));
        return;
    }
    if (spec_bands_.empty()) return;
    try {
        SpectrumCheckConfig sc;
        sc.average_s = cal_.spectrum_check_s;
        spec_check_ = std::make_unique<SpectrumCheck>(modem_p_.sample_rate, spec_bands_, sc);
        spec_state_ = SpecState::Measuring;
        status_.calibration.spectrum_checked = false;
        status_.calibration.spectrum_clear   = false;
        status_.calibration.spectrum_result.clear();
    } catch (const std::invalid_argument& ex) {
        // A check that cannot be built must not let the carrier go out unchecked.
        spec_state_ = SpecState::Refused;
        status_.calibration.spectrum_checked = true;
        status_.calibration.spectrum_result  = ex.what();
        notify(QString("The spectrum check cannot run, so no carrier is keyed: %1")
                   .arg(QString::fromUtf8(ex.what())));
    }
}

void AudioEngine::finishSpectrumCheck() {
    const SpectrumCheckResult r = spec_check_->result();
    for (const std::string& n : r.notes) notify(QString::fromStdString(n));
    status_.calibration.spectrum_checked = true;
    status_.calibration.spectrum_clear   = r.clear;
    status_.calibration.spectrum_result  = r.clear ? std::string() : r.refusal;
    if (r.clear) {
        spec_state_ = SpecState::Clear;
    } else {
        spec_state_ = SpecState::Refused;
        notify(QString::fromStdString(r.refusal));
    }
    spec_check_.reset();
}

void AudioEngine::publishCalibration() {
    CalibrationReadout& o = status_.calibration;
    if (pilot_) {
        const PilotReading r = pilot_->reading();
        o.pilot_valid  = r.valid;
        o.pilot_present = r.present;
        o.pilot_amplitude_dbfs_peak = r.present ? r.amplitude_dbfs_peak : -200.0;
        o.pilot_hz     = r.present ? r.frequency_hz : 0.0;
        o.pilot_snr_db = r.snr_db;
    }
    o.fs_per_percent = inj_ref_.ok ? inj_ref_.fs_per_percent : 0.0;
    for (size_t i = 0; i < kMaxCarriers; ++i) o.injection_percent[i] = injection_pct_[i];
    o.tone_active = cal_tone_ && cal_tone_->active();
}

// A calibration tone while no carrier is keyed and nothing paces the
// playback: one block at the device rate on the engine's own clock.
void AudioEngine::toneTick() {
    if (!cal_tone_ || !cal_tone_->active() || !router_ || passPaced()) return;
    const auto t = engineNow();
    if (!tone_clock_started_) {
        tone_clock_started_ = true;
        tone_last_   = t;
        tone_credit_ = 0.0;
        return;
    }
    double dt = std::chrono::duration<double>(t - tone_last_).count();
    tone_last_ = t;
    if (dt < 0.0) dt = 0.0;
    if (dt > 0.25) dt = 0.25;
    tone_credit_ += dt * static_cast<double>(modem_p_.sample_rate);
    size_t n = static_cast<size_t>(tone_credit_);
    if (n == 0) return;
    tone_credit_ -= static_cast<double>(n);
    if (multi_channel_ && hw_audio_) n = std::min(n, mc_tx_ring_->space() / pb_ch_);
    (void)playbackTick(n);
}

void AudioEngine::startCalibrationTone(size_t carrier) {
    if (!running_.load()) return;
    QMetaObject::invokeMethod(this, [this, carrier]() {
        if (carrier >= kMaxCarriers || !carriers_[carrier].link) {
            notify(QString("The calibration tone is refused: carrier %1 is not running.")
                       .arg(carrier + 1));
            return;
        }
        if (tx_enabled_) {
            notify("The calibration tone is refused while the transmitter is keyed.");
            return;
        }
        if (route_ != PassbandRoute::Summed || !router_) {
            notify("The calibration tone needs the routing layer: set the capture "
                   "and playback channel counts.");
            return;
        }
        try {
            CalibrationToneConfig tc;
            tc.frequency_hz = carriers_[carrier].center_hz;
            tc.level_dbfs_peak = cal_.tone_level_dbfs_peak;
            tc.complex_output = (routes_tx_[carrier].kind == RouteKind::IQ);
            cal_tone_ = std::make_unique<CalibrationTone>(modem_p_.sample_rate, tc);
            cal_tone_->start();
            cal_tone_carrier_ = carrier;
            tone_clock_started_ = false;
        } catch (const std::invalid_argument& ex) {
            cal_tone_.reset();
            notify(QString("The calibration tone is refused: %1")
                       .arg(QString::fromUtf8(ex.what())));
        }
    }, Qt::QueuedConnection);
}

void AudioEngine::stopCalibrationTone() {
    if (!running_.load()) return;
    QMetaObject::invokeMethod(this, [this]() {
        if (cal_tone_) cal_tone_->stop();
    }, Qt::QueuedConnection);
}

void AudioEngine::setMonitorInjection(double percent) {
    if (!running_.load()) return;
    QMetaObject::invokeMethod(this, [this, percent]() {
        // A pilot measured on the chain is the live reference; a reading is
        // not used while one exists, tone or no tone.
        if (inj_ref_.ok && !inj_ref_from_tone_) {
            notify(QString("The monitor reading is not used: the pilot on capture "
                           "channel %1 already sets the injection reference.")
                       .arg(cal_cap_ch_));
            return;
        }
        if (!cal_tone_ || !cal_tone_->active()) {
            notify("The monitor reading is refused: the calibration tone is not "
                   "sounding.");
            return;
        }
        const InjectionReference ref = injectionFromTone(
            cal_tone_->peakFs(), percent, cal_.full_scale_volts_peak);
        if (!ref.ok) {
            notify(QString::fromStdString(ref.refusal));
            return;
        }
        inj_ref_           = ref;
        inj_ref_from_tone_ = true;
        tone_ref_key_      = toneRefKeyNow(cal_tone_carrier_);
        inj_ref_route_     = routes_tx_[cal_tone_carrier_];
        applyInjectionAll();
    }, Qt::QueuedConnection);
}

void AudioEngine::processCarrierRx(Carrier& c, const ComplexBuf& rx_new) {
    // Everything from here on is the carrier receiver's: acquisition, the
    // symbol count that cuts frames, equalization, decoding and packet
    // extraction. The engine feeds it the samples, books what each frame
    // reports, and hands the packets to the audio decoders. One frame per
    // process() call, so the packets and the report that come back belong to
    // that frame.
    // MAX_FRAMES_PER_TICK bounds the time a tick spends decoding after a
    // stall: samples the loop does not reach stay buffered in the receiver
    // (it keeps its own two-second buffer) and are worked off by the next
    // ticks.
    CarrierRx& rx = c.link->rx();
    bool any_frame = false;
    bool first_call = true;
    for (size_t iter = 0; iter < MAX_FRAMES_PER_TICK; ++iter) {
        const size_t decoded = rx.process(
            rx_new.data(), first_call ? rx_new.size() : 0, 1);
        first_call = false;
        syncRxState(c);

        bool frame_decoded = false;
        bool from_hold = false;
        for (const CarrierRxFrame& f : rx.takeFrames()) {
            any_frame = true;
            handleStreamFrame(c, f);
            frame_decoded = f.stream.decoded > 0;
            from_hold = from_hold || f.from_hold;
        }
        // The frame that came with the move is the old lock's last one.
        if (c.rx_moved) lockMoved(c);
        // Constellation of the frame just decoded: its codewords' own cells
        // (filler cells are not in it).
        if (c.index == 0 && frame_decoded && !rx.lastCells().empty()) {
            std::lock_guard<std::mutex> lock(state_.mtx);
            state_.constellation.push(rx.lastCells());
        }
        // The packets of that frame, in order.
        std::vector<LinkPacket> packets;
        LinkPacket pkt;
        LatencySum latency;
        while (rx.pop(pkt)) {
            noteReceivedPacket(c, pkt, latency);
            if (pkt.stream < MAX_STREAMS)
                c.received_packets[pkt.stream].fetch_add(
                    1, std::memory_order_relaxed);
            packets.push_back(std::move(pkt));
        }
        takeService(c);
        // The frames held while Acquiring waited for the lock as well.
        if (latency.n > 0 && !from_hold) {
            const float ms = static_cast<float>(1000.0 * latency.s / latency.n);
            float& shown = statsOf(c).rt_latency_ms;
            shown = shown > 0.f ? 0.9f * shown + 0.1f * ms : ms;
        }
        takePackets(c, packets);
        if (decoded == 0) break;
    }

    const double heard_s = static_cast<double>(rx_new.size()) / static_cast<double>(c.ofdm.sample_rate);
    if (c.change_done >= 0 && (c.change_done_s -= heard_s) <= 0.0) c.change_done = -1;
    if (c.status_rule && rx.state() != CarrierRxState::Locked) c.status_rule->unlocked(heard_s);

    // Packets held for their Sides play when the strong layer has brought
    // nothing for two of its longest container times.
    c.strong_idle_s += heard_s;
    if (c.holds_pairs && c.strong_idle_s > 2.0 * std::max(c.rx_wait_s, 0.1)) drainHeldPackets(c);

    if (!any_frame && rx.state() == CarrierRxState::Searching) {
        // Nothing locked and nothing decoded: the sync state keeps following
        // the (absent) signal.
        statsOf(c).sync_state = c.sync_fsm.feed(false, 0.0f, 1.0f);
    }
    if (rx.state() == CarrierRxState::Acquiring) statsOf(c).sync_state = SyncState::Acquiring;
    // A lock made from the pilots stands before its next frame: its figures are shown at once.
    if (!any_frame && rx.state() == CarrierRxState::Locked && !std::isfinite(statsOf(c).snr_db)) updateRxMeasurements(c);
    if (any_frame) {
        updateRxMeasurements(c);
        if (c.index == 0) {
            const CarrierRxStats& st = rx.stats();
            codewords_total_.store(st.codewords - st.codewords_again, std::memory_order_relaxed);
            codewords_ok_.store(st.codewords_ok, std::memory_order_relaxed);
        }
    }
}

void AudioEngine::syncRxState(Carrier& c) {
    CarrierRx& rx = c.link->rx();
    const CarrierRxStats& st = rx.stats();
    if (st.acquisitions != c.rx_acq_seen) {
        const uint64_t d = st.acquisitions - c.rx_acq_seen;
        c.rx_acq_seen = st.acquisitions;
        c.acquisitions += d;
        if (c.index == 0) acquisitions_.fetch_add(d, std::memory_order_relaxed);
        // A new lock episode: the frame-error windows restart, and no EVM
        // until a codeword of this lock has decoded.
        c.fer_display.reset();
        c.fer_sync.reset();
        statsOf(c).evm_percent = std::numeric_limits<float>::quiet_NaN();
        std::fprintf(stderr,
            "[engine] carrier %zu acquired: SNR %.1f dB, window %.1f samples into the CP\n",
            c.index + 1,
            static_cast<double>(rx.snrDb()),
            static_cast<double>(rx.windowDelaySamples()));
        std::fflush(stderr);
        if (c.index == 0) pushChannelResponse(c);
    }
    if (st.signal_gone != c.rx_gone_seen) {
        if (c.index == 0)
            signal_lost_.fetch_add(st.signal_gone - c.rx_gone_seen, std::memory_order_relaxed);
        c.rx_gone_seen = st.signal_gone;
    }
    const CarrierRxState now = rx.state();
    if (st.lock_moves != c.rx_moves_seen || st.changes_followed != c.rx_followed_seen)
        c.rx_moved = true;
    // The status rule is told of every loss and every new lock. It starts
    // again in lockMoved() too.
    if (c.status_rule) {
        const bool again = st.acquisitions != c.rx_rule_acq_seen;
        if (c.rx_state_prev == CarrierRxState::Locked && (again || now != CarrierRxState::Locked))
            c.status_rule->lockLost();
        if (again) c.status_rule->lock();
    }
    takeService(c);
    // The announced change the screen counts down to, and the 5 s for which it
    // reads "Now" once the receiver has followed it.
    const PendingChange coming = rx.pendingChange();
    if (st.changes_followed != c.rx_followed_seen && c.change_told >= 0) {
        c.change_done   = c.change_told;
        c.change_done_s = 5.0;
    }
    if (coming.on && coming.mode != c.change_told) growLanes(c, coming.mode);
    if (!coming.on && c.change_told >= 0)
        for (size_t id = 0; id < monitor_.size(); ++id)
            if (&carrierHeard(id) == &c) monitor_[id].grow = 0;
    c.change_told = coming.on ? coming.mode : -1;
    c.rx_rule_acq_seen = st.acquisitions;
    c.rx_moves_seen    = st.lock_moves;
    c.rx_followed_seen = st.changes_followed;
    // The AGC holds its gain for as long as a frame stream is acquired: it is
    // level control, not a per-symbol normalizer. The samples held while
    // Acquiring are decoded later, so it holds from there on, and tracks again
    // when the attempt is dropped. An attempt without a preamble holds it from
    // the alignment on, before the state says anything.
    if (const bool hold = rx.gainShouldHold(); hold != c.rx_hold_prev) {
        c.rx_hold_prev = hold;
        setAgcLock(c, hold);
        // An I/Q balance does not adapt while a frame is being received.
        if (router_) router_->freezeIqBalance(c.index, hold);
    }
    if (now != c.rx_state_prev) {
        if (hasAcquisitionRange(c)) {
            if (now == CarrierRxState::Locked) {
                // The receiver's offset estimate moves into the oscillator and
                // the filter narrows: while it is wide it removes only 12.9
                // to 23.8 dB of a neighbor at the smallest gap the plan
                // accepts. With AFC on (or a sample count that does not
                // match) the handover is refused and the filter stays wide.
                c.handover_due = true;
            } else if (now == CarrierRxState::Acquiring) {
                // The oscillator and the filter stay as they are until the
                // attempt is decided.
                c.handover_due = false;
                c.narrow_due = false;
            } else {
                c.handover_due = false;
                c.narrow_due = false;
                // Back to the center and the wide filter to look again.
                if (c.nco_offset_hz != 0.0) {
                    handOverOffset(c, -c.nco_offset_hz);
                    c.handbacks.fetch_add(1, std::memory_order_relaxed);
                }
                c.rx_chan->setWide(true);
            }
        }
        if (c.rx_state_prev == CarrierRxState::Acquiring && now == CarrierRxState::Searching) {
            std::fprintf(stderr, "[engine] carrier %zu tuning-in attempt dropped\n", c.index + 1);
            std::fflush(stderr);
        } else if (now != CarrierRxState::Locked && c.rx_state_prev == CarrierRxState::Locked) {
            std::fprintf(stderr, "[engine] carrier %zu lock lost (%s), re-acquiring\n",
                         c.index + 1, lockLossName(rx.lastLockLoss()));
            std::fflush(stderr);
        }
        c.rx_state_prev = now;
    }
    if (hasAcquisitionRange(c) && now == CarrierRxState::Locked) {
        // Two steps, so that no sample sees both a moved oscillator and a
        // changed filter. First the oscillator moves with the wide filter
        // still in place: the filter passes the carrier before and after, so
        // the receiver sees the frequency step cleanly at the index it is
        // told. The filter narrows once that step has left the converter.
        if (c.handover_due) {
            c.handover_due = false;
            if (handOverOffset(c, rx.coarseOffsetHz())) {
                c.narrow_due = true;
                c.handovers.fetch_add(1, std::memory_order_relaxed);
            }
        } else if (c.narrow_due && c.rx_chan->outputSamples() >= c.nco_settled_at) {
            c.narrow_due = false;
            c.rx_chan->setWide(false);
        }
    }
    if (hasAcquisitionRange(c)) {
        // Drift while locked: the receiver follows it by itself, and the
        // oscillator takes over only when it has moved a quarter of a
        // subcarrier, so a handover is rare (each one is a front-end retune
        // the receiver has to account for) and never overlaps the last.
        if (now == CarrierRxState::Locked && !c.rx_chan->isWide()) {
            const double spacing = static_cast<double>(c.ofdm.sample_rate) /
                                   static_cast<double>(c.ofdm.fft_size);
            const double off = rx.coarseOffsetHz();
            if (std::fabs(off) > 0.25 * spacing &&
                c.rx_chan->outputSamples() >= c.nco_settled_at &&
                handOverOffset(c, off))
                c.drift_handovers.fetch_add(1, std::memory_order_relaxed);
        }
        c.wide_now.store(c.rx_chan->isWide(), std::memory_order_relaxed);
        c.rx_drift_retunes.store(st.drift_retunes, std::memory_order_relaxed);
        c.rx_drift_limit.store(st.drift_limit, std::memory_order_relaxed);
    }
    serveHeardMode(c);
    reportFarEnd(c);
    reportRejectedInput(c);
    reportReceiverRestarts(c);
}

void AudioEngine::lockMoved(Carrier& c) {
    c.rx_moved = false;
    if (c.link->rx().state() != CarrierRxState::Locked) return;
    c.fer_display.reset();
    c.fer_sync.reset();
    if (c.status_rule) c.status_rule->reset();
    c.sync_fsm.lock();
    statsOf(c).sync_state = SyncState::Locked;
    std::fprintf(stderr, "[engine] carrier %zu lock moved: SNR %.1f dB\n", c.index + 1,
                 static_cast<double>(c.link->rx().snrDb()));
    std::fflush(stderr);
}

void AudioEngine::publishRxStatus(Carrier& c) {
    ModemStats& s = statsOf(c);
    const CarrierRxState state = c.link ? c.link->rx().state() : CarrierRxState::Searching;
    if (state != CarrierRxState::Locked) {
        clearRxReadouts(s);
        c.change_done = -1;
        if (c.status_rule && c.status_rule->tooWeak())
            s.rx_status = RxStatus::TooWeak;   // held for a while after the lock
        else if (state == CarrierRxState::Acquiring && c.link->rx().acquisition().word_known)
            s.rx_status = RxStatus::Acquiring;
        return;
    }
    s.rx_mode   = c.link->rx().lastMode().mode;
    s.rx_status = c.status_rule && c.status_rule->tooWeak() ? RxStatus::TooWeak : RxStatus::Receiving;
    if (s.rx_mode != c.change_done) c.change_done = -1;   // the station went on to another
    const PendingChange coming = c.link->rx().pendingChange();
    s.change_mode         = coming.on ? coming.mode : c.change_done;
    s.change_now          = !coming.on && c.change_done >= 0;
    s.change_seconds      = static_cast<float>(coming.seconds_left);
}

void AudioEngine::publishTxChange(Carrier& c) {
    ModemStats& s = statsOf(c);
    s.tx_change_mode = c.link && tx_enabled_ ? c.link->tx().pendingMode() : -1;
    if (s.tx_change_mode < 0) return;
    s.tx_mode_now = c.link->tx().mode();
    s.tx_change_then = c.link->tx().queuedMode();
    if (s.tx_mode_now == s.tx_change_mode) {   // the next frame is the first in the new mode
        s.tx_change_mode = -1;
        return;
    }
    s.tx_change_seconds = static_cast<float>(c.link->tx().secondsUntilModeChange());
}

QString AudioEngine::receiverRestartNotice(size_t carrier, uint64_t resets, uint64_t stalls) {
    QStringList said;
    if (resets > 0)
        said << QString("the receiver's estimates held a value that is not a valid number, so they "
                        "were reset and the lock was dropped (%1 %2)")
                    .arg(static_cast<qulonglong>(resets))
                    .arg(resets == 1 ? "time" : "times");
    if (stalls > 0)
        said << QString("the receiver took %1 frame lengths of samples without cutting a frame, so "
                        "the lock was dropped (%2 %3)")
                    .arg(static_cast<qulonglong>(kCarrierRxStallFrames))
                    .arg(static_cast<qulonglong>(stalls))
                    .arg(stalls == 1 ? "time" : "times");
    if (said.isEmpty()) return {};
    return QString("Carrier %1: %2.").arg(static_cast<qulonglong>(carrier)).arg(said.join("; "));
}

void AudioEngine::reportReceiverRestarts(Carrier& c) {
    const CarrierRxStats& st = c.link->rx().stats();
    if (st.state_resets == c.resets_said && st.stall_drops == c.stalls_said) return;
    const auto now = engineNow();
    const auto again = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(REJECTED_INPUT_NOTICE_INTERVAL_S));
    if (c.restarts_at != std::chrono::steady_clock::time_point{} && now - c.restarts_at < again) return;
    notify(receiverRestartNotice(c.index + 1, st.state_resets - c.resets_said,
                                 st.stall_drops - c.stalls_said));
    c.resets_said = st.state_resets;
    c.stalls_said = st.stall_drops;
    c.restarts_at = now;
}

void AudioEngine::reportFarEnd(Carrier& c) {
    const CarrierRxStats& st = c.link->rx().stats();
    const auto now = engineNow();
    const auto again = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(FAR_END_NOTICE_INTERVAL_S));
    const auto due = [&](std::chrono::steady_clock::time_point said_at) {
        return said_at == std::chrono::steady_clock::time_point{} || now - said_at >= again;
    };
    const CarrierAir& own = c.link_cfg.air;
    // What can be done in the window. Carrier 1 has Mod, FEC, and Pre in the
    // Controls panel; carrier 2 has no controls, so only the configuration file
    // changes it.
    const bool first = (c.index == 0);
    const QString match = first
        ? QString("Use the same carrier plan, Mod, and FEC as the other station.")
        : QString("Carrier 2 has no controls in the window: in the configuration file, "
                  "give it the other station's plan, modulation, and fec_rate, then "
                  "load the file.");

    // A receiver built after the link (a rebuild) counts from zero.
    if (st.far_long_events < c.far_long_events_seen) c.far_long_events_seen = st.far_long_events;
    const bool long_rose = st.far_long_events > c.far_long_events_seen;
    c.far_long_events_seen = st.far_long_events;

    // The receiver withdraws its figure when the station matches, is locked on,
    // or has gone; a difference that comes back is then said at once.
    if (st.far_long_syms == 0) c.far_long_said = 0;

    if (long_rose && st.far_long_syms != 0 &&
        (st.far_long_syms != c.far_long_said || due(c.far_long_at))) {
        c.far_long_said = st.far_long_syms;
        c.far_long_at   = now;
        // A preamble count can be set here: from a pinned count to any other,
        // from automatic only upwards (a count below the plan's is refused).
        const bool pinned = (c.frame.profile_long_syms != 0);
        const bool settable = pinned ||
            st.far_long_syms > static_cast<int>(own.preamble_long_syms);
        QString action = match;
        if (settable && first)
            action = QString("In the Controls panel, under Modulation & FEC, set Pre to %1%2, "
                             "or match the other station's carrier plan, Mod, and FEC.")
                         .arg(st.far_long_syms)
                         .arg(pinned ? " or back to automatic" : "");
        else if (settable)
            action = QString("Carrier 2 has no controls in the window: in the configuration "
                             "file, set long_syms in its frame_profile to %1%2, then load "
                             "the file.")
                         .arg(st.far_long_syms)
                         .arg(pinned ? " (or 0 for automatic)" : "");
        notify(QString("Carrier %1: the other station sends %2 long preamble symbols and this "
                       "end expects %3, so the two do not share a plan and this end can "
                       "lose some or all of its frames. %4")
                   .arg(c.index + 1)
                   .arg(st.far_long_syms)
                   .arg(static_cast<int>(own.preamble_long_syms))
                   .arg(action));
    }
}

void AudioEngine::reportRejectedInput(Carrier& c) {
    const uint64_t total = c.link->rx().stats().samples_rejected;
    // A receiver built after the link (a rebuild) counts from zero.
    if (total < c.rejected_said) c.rejected_said = total;
    if (total == c.rejected_said) return;
    const auto now = engineNow();
    const auto again = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(REJECTED_INPUT_NOTICE_INTERVAL_S));
    if (c.rejected_at != std::chrono::steady_clock::time_point{} && now - c.rejected_at < again) return;
    const uint64_t n = total - c.rejected_said;
    c.rejected_said = total;
    c.rejected_at   = now;
    notify(n == 1
        ? QString("Carrier %1: 1 input sample was not a valid number (or was impossibly large) and "
                  "was ignored. Check the input device or file.").arg(c.index + 1)
        : QString("Carrier %1: %2 input samples were not valid numbers (or were impossibly large) "
                  "and were ignored. Check the input device or file.")
              .arg(c.index + 1).arg(static_cast<qulonglong>(n)));
}

bool AudioEngine::hasAcquisitionRange(const Carrier& c) const {
    // The link's own range decides: the converter's wide filter is also built
    // for the fine estimator's pull-in (a few Hz) when the plan asks for no
    // range, and a receiver that searches only that far has nothing to hand
    // over; narrowing its filter would cut an offset it still carries.
    return c.rx_chan && c.link && c.link_cfg.cfo_acquisition_range_hz > 0.0 &&
           c.filter_plan.wide_pass_edge_hz > c.filter_plan.pass_edge_hz;
}

void AudioEngine::resetCarrierHandover(Carrier& c) {
    c.rx_gain_db = std::numeric_limits<float>::quiet_NaN();
    c.nco_offset_hz  = 0.0;
    c.nco_settled_at = 0;
    c.handover_said  = false;
    c.handover_due   = false;
    c.narrow_due     = false;
    c.nco_now.store(0.0, std::memory_order_relaxed);
    c.handovers.store(0, std::memory_order_relaxed);
    c.drift_handovers.store(0, std::memory_order_relaxed);
    c.handbacks.store(0, std::memory_order_relaxed);
    c.rx_drift_retunes.store(0, std::memory_order_relaxed);
    c.rx_drift_limit.store(0, std::memory_order_relaxed);
    c.wide_now.store(c.rx_chan && c.rx_chan->isWide(), std::memory_order_relaxed);
}

bool AudioEngine::handOverOffset(Carrier& c, double delta_hz) {
    CarrierRx& rx = c.link->rx();
    auto said = [&](const QString& why) {
        if (c.handover_said) return;
        c.handover_said = true;
        notify(QString("Carrier %1: %2").arg(c.index + 1).arg(why));
    };
    if (c.link_cfg.afc) {
        said("the receive filter stays wide because AFC is on: the offset "
             "cannot be handed to the oscillator while the receiver tracks the "
             "sample rate, so a neighboring carrier is rejected less than with "
             "the filter narrowed after lock.");
        return false;
    }
    // The receiver counts the samples the engine gives it; the sample the
    // oscillator change starts at is counted by the channelizer. They are the
    // same count only if every channelizer output went to the receiver. A
    // receiver built after the converter (a rebuild of the link) counts
    // from 0 while the converter's count goes on, so rx_sample_base is added
    // to the receiver's.
    const uint64_t in  = rx.stats().samples_in + c.rx_sample_base;
    const uint64_t out = c.rx_chan->outputSamples();
    const bool counted = (in == out);
    const bool returning = (c.nco_offset_hz != 0.0 && delta_hz == -c.nco_offset_hz);
    if (!counted && !returning) {
        said(QString("the receiver has been given %1 samples and the converter "
                     "has made %2, so the sample a retune starts at cannot be "
                     "named; the offset is not handed to the oscillator and the "
                     "receive filter stays %3.")
                 .arg(static_cast<qulonglong>(in))
                 .arg(static_cast<qulonglong>(out))
                 .arg(c.rx_chan->isWide()
                          ? QString("wide")
                          : QString("narrow, with the oscillator %1 Hz from the "
                                    "carrier center")
                                .arg(QString::asprintf("%+.1f", c.nco_offset_hz))));
        return false;
    }
    const double target = returning ? 0.0 : c.nco_offset_hz + delta_hz;
    // The oscillator steps at the next device sample, k_sw (read before the
    // retune). The step appears at the converter's output at
    // k_sw x ofdm rate / device rate plus the converter's group delay, in
    // the converter's output samples; that is generally between two samples.
    // The receiver is told the first output sample at or after it and how
    // early the step came, so its correction starts with the phase the new
    // frequency has built up over that fraction of a sample.
    const uint64_t k_sw = c.rx_chan->inputSamples();
    const uint64_t at = c.rx_chan->retune(c.center_hz + target);
    if (counted) {
        const double t0 = static_cast<double>(k_sw) *
                              static_cast<double>(c.ofdm.sample_rate) /
                              static_cast<double>(modem_p_.sample_rate) +
                          c.rx_chan->totalDelaySamples();
        const double first = std::ceil(t0);
        // `first` is in converter output samples; the receiver counts its own.
        rx.frontEndRetuned(delta_hz,
                           static_cast<uint64_t>(first) - c.rx_sample_base,
                           first - t0);
    } else {
        // Returning to the center must happen; only the receiver's note of
        // the front end's offset is left out.
        said(QString("the receiver has been given %1 samples and the converter "
                     "has made %2; the oscillator went back to the center but "
                     "the receiver was not told, so its offset readout is off "
                     "by %3 Hz.")
                 .arg(static_cast<qulonglong>(in))
                 .arg(static_cast<qulonglong>(out))
                 .arg(-delta_hz, 0, 'f', 1));
    }
    c.nco_offset_hz  = target;
    c.nco_settled_at = at;
    c.nco_now.store(target, std::memory_order_relaxed);
    return counted;
}

void AudioEngine::evenOutGain(Carrier& c) {
    // The AGC is free until the receiver reports a preamble, up to half a
    // preamble after its end, and steps by up to 0.5 dB a symbol until then.
    // Left in the samples, those steps fall between the preamble the channel
    // is measured on and the first frame: 1024-QAM 8/9 on an I/Q pair lost the
    // first frame of 9 locks in 192 at 45 dB, and no later one.
    constexpr float kFarOffDb = 30.f;
    const RxChannelizer& ch = *c.rx_chan;
    const bool level_free = !c.link->rx().gainShouldHold();
    const uint64_t first = ch.outputSamples() - c.rx_out.size();
    // The converter keeps the gains of its last second. What is older, after a
    // stall, takes the oldest of them.
    size_t known = 0;
    while (known < c.rx_out.size() && std::isnan(ch.agcGainDbAt(first + known))) ++known;
    if (known == c.rx_out.size()) return;
    float at = std::numeric_limits<float>::quiet_NaN();
    float k  = 1.f;
    for (size_t i = 0; i < c.rx_out.size(); ++i) {
        const float g = ch.agcGainDbAt(first + std::max(i, known));
        if (g != at) {
            at = g;
            // The receiver works at any level near the AGC's target. The gain
            // its samples carry moves only when the level has changed for good,
            // and never under a lock or while an attempt reads.
            if (std::isnan(c.rx_gain_db) || (level_free && std::fabs(g - c.rx_gain_db) > kFarOffDb))
                c.rx_gain_db = g;
            k = std::pow(10.f, (c.rx_gain_db - g) / 20.f);
        }
        c.rx_out[i] *= k;
    }
}

void AudioEngine::pushChannelResponse(Carrier& c) {
    // Channel-response trace: |H(k)| in dB over the active carriers in
    // ascending frequency (-Nyquist .. +Nyquist), run by run.
    CarrierRx& rx = c.link->rx();
    const size_t N = c.ofdm.fft_size;
    const auto& alloc = rx.allocation();
    const auto& H     = rx.channelEstimate();
    // Shown behind the AGC (see evenOutGain).
    const float agc_db = c.rx_chan && !std::isnan(c.rx_gain_db) ? c.rx_chan->agcGainDb() - c.rx_gain_db : 0.f;
    std::vector<float> mag_db;
    mag_db.reserve(alloc.dataCount() + alloc.pilotCount());
    std::vector<bool> act(N, false);
    for (size_t k : alloc.data_indices)  if (k < N) act[k] = true;
    for (size_t k : alloc.pilot_indices) if (k < N) act[k] = true;
    auto pushDb = [&](size_t k) {
        if (k < H.size()) {
            const float m = std::abs(H[k]);
            mag_db.push_back(m > 1e-12f ? 20.f * std::log10(m) + agc_db : -80.f);
        }
    };
    for (size_t k = N / 2; k < N; ++k) if (act[k]) pushDb(k);
    for (size_t k = 0; k < N / 2; ++k) if (act[k]) pushDb(k);
    bridge_.pushChannelResponse(mag_db);
}

void AudioEngine::handleStreamFrame(Carrier& c, const CarrierRxFrame& f) {
    const CarrierLinkConfig& cfg = c.link_cfg;
    const AirStreamFrameReport& s = f.stream;
    const double frame_s = static_cast<double>(f.samples) / static_cast<double>(c.ofdm.sample_rate);
    c.last_frame_s = frame_s;
    statsOf(c).frames_rx++;
    ModemStats& shown = statsOf(c);
    const CarrierRxStats& counts = c.link->rx().stats();
    shown.layered         = f.layered;
    shown.stereo_too_weak = f.layered && f.stereo_too_weak;
    shown.side_confidence = f.layered ? f.weak_confidence : 0.f;
    for (int i = 0; i < 2; ++i) {
        shown.layer_margin_db[i]     = f.margin_db[i];
        shown.layer_codewords[i]     = counts.layer[i].codewords - counts.layer[i].again;
        shown.layer_codewords_bad[i] = counts.layer[i].bad();
    }
    if (c.status_rule) (void)c.status_rule->feed(airPayloadResult(s));
    // Codewords run across frames: a frame is judged by the codewords it
    // completes, and one that completes none is neither good nor bad.
    const uint32_t bad = s.failed + s.lost;
    if (s.completed > 0) {
        if (bad == 0) statsOf(c).frames_ok++;
        else          statsOf(c).frames_bad++;
        recordFrameOutcome(c, bad == 0);
    }
    if (bad > 0)
        c.lost_audio_s += bad * static_cast<double>(airModeInfo(linkModeOfLayer(f.mode, 0)).C) /
                          static_cast<double>(cfg.air.frame.cells_per_frame) *
                          averageFrameSeconds(asReceived(cfg));
    if (!std::isnan(f.evm_db)) statsOf(c).evm_percent = 100.f * std::pow(10.f, f.evm_db / 20.f);
    statsOf(c).sync_state = c.sync_fsm.feed(s.completed > 0 ? bad == 0 : f.word_ok, 1.0f,
                                            c.fer_sync.filled > 0 ? c.fer_sync.fer() : 0.f);

    // A lane covers what one container brings, and the audio of the frames held
    // at a lock: they come in one burst, and the device was silent for at least
    // as long before it.
    if (c.rx_wait_mode != static_cast<int>(f.mode)) {
        c.rx_wait_mode = f.mode;
        // Heard with settings that name no layered mode: the hold starts now,
        // and stays.
        if (!c.holds_pairs && isLayered(f.mode)) {
            const StereoDecoder::Hold hold = holdPairs(c, true);
            if (c.index == 0 && opus_dec_) opus_dec_->setHold(hold, false);
        }
        c.rx_wait_s    = makeTxFeedPlan(asReceived(cfg), f.mode, 0.0).longest_wait_s;
    }
    c.hold_run_s = f.from_hold ? c.hold_run_s + frame_s : 0.0;
    for (size_t id = 0; id < monitor_.size(); ++id) {
        if (&carrierHeard(id) != &c) continue;
        MonitorLane& lane = monitor_[id];
        if (f.from_hold && lane.waiting() == 0 && c.hold_run_s == frame_s) lane.hold_s = 0.0;
        lane.hold_s = std::max(lane.hold_s, c.hold_run_s);
    }
    c.monitor_limit = static_cast<size_t>((0.15 + 2.0 * std::max(frame_s, c.rx_wait_s)) *
                                          static_cast<double>(kAudioSampleRate));
}

void AudioEngine::drainPlayback() {
    // A stream is L, R from its decoder to the monitor and to its recording. The
    // device drains at its own clock, and concealment after an outage fills in
    // audio for air time it has already played as silence, so a lane is bounded
    // (queueMonitor).
    std::array<float, 2048> lr{};
    for (size_t id = 0; id < MAX_STREAMS; ++id) {
        while (const size_t got = streams_.pullRXFrames(id, lr.data(), lr.size() / 2)) {
            // Tee: per-stream WAV recorder, guarded against a concurrent
            // start/stopStreamRecording(). A one-channel file takes (L+R)/2.
            QString ended;
            {
                std::lock_guard<std::mutex> lk(io_mtx_);
                if (stream_recorders_[id] && stream_recorders_[id]->f) {
                    auto& r = *stream_recorders_[id];
                    const uint64_t frame_bytes = 2ull * r.channels;
                    std::vector<int16_t> i16(got * r.channels);
                    for (size_t k = 0; k < i16.size(); ++k) {
                        const float x = r.channels == 2 ? lr[k] : 0.5f * (lr[2 * k] + lr[2 * k + 1]);
                        i16[k] = static_cast<int16_t>(std::clamp(x, -1.f, 1.f) * 32767.f);
                    }
                    // The most a WAV header can state, in whole frames.
                    uint64_t most = 0xFFFFFFFFull - 36ull;
                    if (const uint64_t t = test_wav_bytes_.load()) most = t;
                    most -= most % frame_bytes;
                    const uint64_t done = r.frames_written * frame_bytes;
                    const size_t fits = static_cast<size_t>(
                        std::min<uint64_t>(got, done < most ? (most - done) / frame_bytes : 0));
                    const uint64_t disk = test_disk_bytes_.load();
                    bool ok = !(disk && done + fits * frame_bytes > disk) && r.write(i16.data(), fits);
                    // Every 2 s of sound, so a crash costs little.
                    if (ok && r.frames_written - r.frames_in_header >= 2ull * r.sample_rate)
                        ok = r.flushHeader();
                    if (!ok)
                        ended = QString("Recording of stream %1 stopped: the file could not be "
                                        "written. Check that the disk is not full.").arg(id);
                    else if (fits < got)
                        ended = QString("Recording of stream %1 stopped at 4 GB, the most a WAV "
                                        "file can hold. Start a new recording to go on.").arg(id);
                    if (!ended.isEmpty()) {
                        (void)r.finish();
                        stream_recorders_[id].reset();
                    }
                }
            }
            if (!ended.isEmpty()) reportFile(ended);
            noteAudio(id, lr.data(), got, streams_.rxImage(id));
            playStream(id, lr.data(), got);
        }
    }
    publishStreamAudio();
    pumpMonitor();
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

bool AudioEngine::WavRecorder::write(const int16_t* samples, size_t n) {
    if (!f) return false;
    if (std::fwrite(samples, sizeof(int16_t), n * channels, f) != n * channels) return false;
    frames_written += n;
    return true;
}

bool AudioEngine::WavRecorder::flushHeader() {
    if (!f || std::fflush(f) != 0) return false;
    writeWavHeader(f, sample_rate, channels,
                   static_cast<uint32_t>(frames_written * channels * 2));
    if (std::fflush(f) != 0 || std::ferror(f) || std::fseek(f, 0, SEEK_END) != 0) return false;
    frames_in_header = frames_written;
    return true;
}

bool AudioEngine::WavRecorder::finish() {
    if (!f) return true;
    bool ok = std::fflush(f) == 0 && !std::ferror(f);
    uint64_t bytes = frames_written * channels * 2;
    // After a failed write the header states no more than the file holds.
    const long long end = fileBytes(f);
    if (end >= 44) {
        const uint64_t held = static_cast<uint64_t>(end - 44);
        bytes = std::min<uint64_t>(bytes, held - held % (2ull * channels));   // whole frames
    }
    std::clearerr(f);
    writeWavHeader(f, sample_rate, channels, static_cast<uint32_t>(bytes));
    ok = !std::ferror(f) && ok;
    ok = std::fclose(f) == 0 && ok;
    f = nullptr;
    return ok;
}

void AudioEngine::reportFile(const QString& msg) {
    {
        std::lock_guard<std::mutex> lk(file_error_mtx_);
        file_error_ = msg.toStdString();
    }
    // notify() belongs to the engine thread.
    if (QThread::currentThread() == thread() && thread_.isRunning()) notify(msg);
    else if (thread_.isRunning())
        QMetaObject::invokeMethod(this, [this, msg]() { notify(msg); }, Qt::QueuedConnection);
    else emit engineError(msg);
}

std::string AudioEngine::lastFileError() const {
    std::lock_guard<std::mutex> lk(file_error_mtx_);
    return file_error_;
}

bool AudioEngine::startStreamRecording(size_t id, const std::string& path) {
    if (id >= MAX_STREAMS) return false;
    stopStreamRecording(id);
    {
        std::unique_lock<std::mutex> lk(io_mtx_);
        for (size_t o = 0; o < MAX_STREAMS; ++o) {
            std::error_code ec;
            if (!stream_recorders_[o] || !stream_recorders_[o]->f ||
                !std::filesystem::equivalent(stream_recorders_[o]->path, path, ec))
                continue;
            lk.unlock();
            reportFile(QString("Stream %1 is not being recorded: stream %2 is being recorded into %3. "
                               "Choose another name.").arg(id).arg(o).arg(QString::fromStdString(path)));
            return false;
        }
    }
    auto rec = std::make_unique<WavRecorder>();
    // Decoded stream PCM is at the fixed audio rate, NOT the RF rate.
    rec->sample_rate = kAudioSampleRate;
    // Two channels if the stream is stereo now or its panel says so; the
    // header then holds for the whole file.
    bool two = twoChannels(streams_.rxImage(id).kind);
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        two = two || state_.stream_configs[id].channels == 2;
    }
    rec->channels    = two ? 2 : 1;
    rec->path        = path;
    errno = 0;
    rec->f = std::fopen(path.c_str(), "wb");
    if (rec->f) writeWavHeader(rec->f, rec->sample_rate, rec->channels, 0);
    if (!rec->f || std::fflush(rec->f) != 0 || std::ferror(rec->f)) {
        const int err = errno;
        reportFile(QString("Stream %1 is not being recorded: %2 could not be written%3. "
                           "Choose another folder or name.")
                       .arg(id)
                       .arg(QString::fromStdString(path),
                            err != 0 ? QString(" (%1)").arg(std::strerror(err)) : QString()));
        return false;
    }
    {
        std::lock_guard<std::mutex> lk(file_error_mtx_);
        file_error_.clear();
    }
    std::lock_guard<std::mutex> lk(io_mtx_);   // engine thread reads this slot
    stream_recorders_[id] = std::move(rec);
    return true;
}

void AudioEngine::stopStreamRecording(size_t id) {
    if (id >= MAX_STREAMS) return;
    std::unique_ptr<WavRecorder> rec;
    {
        std::lock_guard<std::mutex> lk(io_mtx_);
        rec = std::move(stream_recorders_[id]);
    }
    if (rec && !rec->finish())
        reportFile(QString("The recording of stream %1 could not be completed. Check that "
                           "the disk is not full.").arg(id));
}

bool AudioEngine::isStreamRecording(size_t id) const {
    if (id >= MAX_STREAMS) return false;
    std::lock_guard<std::mutex> lk(io_mtx_);
    return stream_recorders_[id] && stream_recorders_[id]->f;
}

// =========================================================================
// IQ record / playback
// =========================================================================

uint32_t AudioEngine::iqRate() const {
    // The rate of the last build while the engine runs; else the one it will
    // be built from.
    if (thread_.isRunning())
        if (const uint32_t built = built_ofdm_rate_.load()) return built;
    std::lock_guard<std::mutex> lock(state_.mtx);
    return state_.ofdm.sample_rate ? state_.ofdm.sample_rate : 48000u;
}

bool AudioEngine::startIQRecording(const std::string& path) {
    iq_recorder_.close();
    const uint32_t rate = iqRate();
    iq_record_rate_.store(rate);
    if (!iq_recorder_.open(path, rate)) {
        reportFile("IQ recording did not start: the file could not be written. "
                   "Choose another folder.");
        return false;
    }
    std::lock_guard<std::mutex> lk(file_error_mtx_);
    file_error_.clear();
    return true;
}

void AudioEngine::stopIQRecording() {
    if (!iq_recorder_.close())
        reportFile("The IQ recording could not be completed. Check that the disk is not full.");
}

bool AudioEngine::startIQPlayback(const std::string& path) {
    // The file is loaded without the lock: the engine takes it on every tick
    // that has audio to play or a file to read.
    IQPlayer loaded;
    std::string why;
    if (!loaded.open(path, &why)) {
        reportFile("IQ replay did not start: " + QString::fromStdString(why) + ".");
        return false;
    }
    const uint32_t rate = iqRate();
    if (loaded.sampleRate() != rate) {
        reportFile(QString("IQ replay refused: the file was recorded at %1 samples per second "
                           "and the receiver runs at %2. Choose a setting that runs at %1, "
                           "then replay it.").arg(loaded.sampleRate()).arg(rate));
        return false;
    }
    {
        std::lock_guard<std::mutex> lk(file_error_mtx_);
        file_error_.clear();
    }
    {
        // The old samples are freed after the lock, with `loaded`.
        std::lock_guard<std::mutex> lk(io_mtx_);
        std::swap(iq_player_, loaded);
        iq_player_restart_.store(true);
        iq_player_active_.store(true);
    }
    return true;
}

// The channel counts the radio open will ask for, from the routing settings
// (both set = the multi-channel open, else the mono one: 0 and 0).
void AudioEngine::applyRoutingChannelCounts(HWAudioConfig& sel) const {
    uint16_t pb = 0, cap = 0;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        pb  = state_.routing.playback_channels;
        cap = state_.routing.capture_channels;
    }
    if (pb > 0 && cap > 0) {
        sel.playback_channels = pb;
        sel.capture_channels  = cap;
    }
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
        sel = deviceSelectionOf(ecfg_req_);
    }
    applyRoutingChannelCounts(sel);
    // A fresh local HWAudioDevice, so this never races the engine thread's
    // `hw_audio_` lifecycle. Its enumeration is new, so the devices are
    // looked up by identity there, like start() does.
    HWAudioDevice probe;
    if (!probe.init()) return {};
    return probe.supportedSampleRates(sel);
}

DeviceRateChoice AudioEngine::automaticDeviceRate() const {
    HWAudioConfig sel;
    {
        std::lock_guard<std::mutex> lk(ecfg_mtx_);
        sel = deviceSelectionOf(ecfg_req_);
    }
    applyRoutingChannelCounts(sel);
    HWAudioDevice probe;
    if (!probe.init()) {
        DeviceRateChoice c;
        c.message = "Hardware audio could not be initialized, so no automatic "
                    "sample rate can be chosen.";
        return c;
    }
    return probe.resolveDeviceRate(sel);
}

std::vector<AudioDeviceInfo> AudioEngine::enumerateCaptureDevices() const {
    // Fresh probe (see supportedSampleRates rationale).
    HWAudioDevice probe;
    if (!probe.init()) return {};
    return probe.captureDevices();
}

} // namespace gw
