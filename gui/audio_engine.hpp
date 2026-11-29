/**
 * @file audio_engine.hpp
 * @brief Threaded audio engine — owns and runs the full TX/RX DSP chain
 *
 * Runs in a dedicated QThread, processing OFDM frames through the
 * complete signal chain:
 *
 *   TX: test tone/PCM → Opus encode → Frame build → RS outer code
 *       → LDPC encode → interleave → map → OFDM modulate
 *       → SoundcardModem::transmit()
 *
 *   RX: SoundcardModem::receive() → preamble detect → OFDM demodulate
 *       → soft demap → deinterleave → LDPC decode → RS + CRC acceptance
 *       → Frame parse → Opus decode → PCM
 *
 * The engine feeds live measurement data back to AppState for GUI display:
 *   - Spectrum samples (the real transmitted passband)
 *   - Constellation points (equalized data symbols)
 *   - ModemStats (SNR, EVM, FER, frame counters, sync state)
 *   - EngineStatus (what the chain is actually doing: outer code, decoder,
 *     hierarchy, Opus protection, TX queue and device health)
 *   - Level meter data (TX/RX RMS, peak, clip)
 *   - AGC gain
 *
 * Thread safety:
 *   - Engine owns all DSP objects (no sharing)
 *   - Writes to AppState via mutex-protected setters
 *   - DataBridge::pushSpectrumSamples() is the only cross-thread call
 *     to the bridge (the bridge's SpectrumAnalyzer has its own lock)
 *   - Configuration changes (modcod, enable, etc.) are read from AppState
 *     under lock and applied between frames
 */
#pragma once

#include "../include/app_state.hpp"
#include "../include/ofdm.hpp"
#include "../include/ldpc.hpp"
#include "../include/orbgrand.hpp"
#include "../include/interleaver.hpp"
#include "../include/frame.hpp"
#include "../include/opus_codec.hpp"
#include "../include/soundcard_modem.hpp"
#include "../include/iq_converter.hpp"
#include "../include/hw_audio.hpp"
#include "../include/papr_reducer.hpp"
#include "../include/hierarchical_mod.hpp"
#include "../include/pls.hpp"
#include "../include/sync_fsm.hpp"
#include "../include/amc.hpp"
#include "../include/multi_stream.hpp"
#include "../include/reed_solomon.hpp"
#include "../include/side_reconstructor.hpp"
#include "../include/bicm.hpp"
#include "../include/sfo_resampler.hpp"
#include "../include/symbol_mapper.hpp"
#include "../include/iq_io.hpp"
#include "data_bridge.hpp"

#include <QObject>
#include <QString>
#include <QThread>
#include <QTimer>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <map>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace gw {

// =========================================================================
// Audio Engine Configuration
// =========================================================================

struct AudioEngineConfig {
    bool   use_orbgrand   = false;   ///< Opt-in ORBGRAND inner decoder. Layered
                                     ///< min-sum BP (LDPCDecoder) is the default
                                     ///< at every rate; ORBGRAND only helps where
                                     ///< its query budget covers the code's
                                     ///< redundancy, so the engine asks
                                     ///< ORBGRANDDecoder::budgetSufficient() and
                                     ///< refuses the selection otherwise (with a
                                     ///< message, and EngineStatus::decoder_note).
    bool   use_mmse       = true;    ///< Enables the Wiener (MMSE) estimator;
                                     ///< each preamble then picks it or the
                                     ///< local pilot interpolator for that
                                     ///< burst (OFDMDemodulator::
                                     ///< setWienerAutoSelect). Wiener wins on
                                     ///< long echoes (FFT 256, -6 dB echo at
                                     ///< 16 samples, noiseless: -31.7 dB EVM
                                     ///< vs -8.2 dB); local wins on short
                                     ///< echoes at high SNR (4 samples,
                                     ///< 35 dB: -34.6 vs -29.2 dB).
    bool   use_pwl_llr    = true;    ///< Use piecewise-linear LLR (faster soft demap)
    bool   use_dd_chest   = false;   ///< Decision-directed channel-estimate refinement
                                     ///< (per-symbol DD refine + re-equalize → ~0.3 dB)
    bool   use_bicm_id    = false;   ///< Iterative BICM (demap ↔ decode w/ extrinsic LLR
                                     ///< feedback). Trades CPU for 1–2 dB at marginal SNR.
    size_t bicm_outer_iter = 3;      ///< Outer iterations for BICM-ID (1 = standard BICM)
    bool   bicm_inner_sogrand = false; ///< Inner soft-output decoder for BICM-ID:
                                     ///< false = BP (LDPCDecoder), true = SOGRAND
                                     ///< (ORBGRANDDecoder). Default OFF (BP): measured
                                     ///< BP-inner strictly beats SOGRAND-inner at every
                                     ///< tested modcod/SNR. When the GRAND search
                                     ///< exhausts its budget its candidate list is
                                     ///< EMPTY, and decodePosterior() then returns the
                                     ///< clamped channel LLR unchanged with
                                     ///< converged=false — no correction at all — so
                                     ///< the engine refuses SOGRAND where the query
                                     ///< budget cannot cover the code, and retries a
                                     ///< frame the BICM-ID pass could not deliver
                                     ///< with plain BP. Opt-in only.
    bool   use_hw_audio   = false;   ///< Use hardware audio (vs loopback)
    /// Loopback channel noise as Es/N0 in dB, < 0 = noiseless. Es is the
    /// average energy of one data-subcarrier constellation symbol at the
    /// demodulator input excluding the cyclic prefix, N0 the noise density
    /// per subcarrier (the definition the test gates use). Complex white noise
    /// of variance Es / (fft_size · Es/N0) per sample is added to every
    /// transmitted sample exactly once.
    float  loopback_snr   = -1.f;
    /// Complex loopback while the transmitter is keyed off: feed the receiver
    /// the idle channel (noise at the loopback level, silence when it is
    /// noiseless) in real time, as a real receiver hears while nobody
    /// transmits. Off, the receiver sees no samples at all while keyed off,
    /// so a key-off never moves a frame boundary the way it does on air.
    bool   loopback_idle_channel = true;
    /// Software loopback through the real passband instead of the complex
    /// baseband: transmit baseband -> the modem's up-converter -> real samples
    /// -> (loopback_channel) -> the modem's receive chain (rx gain, DC
    /// blocker, squelch, AGC, down-converter, resampler) -> the engine's RX.
    /// This is the path a pair of sound cards takes, so the engine's own
    /// front end is exercised; the default (complex loopback) is an identity
    /// channel with no front end at all. loopback_snr (a complex-baseband
    /// noise) and loopback_idle_channel do not apply to it: use
    /// loopback_channel.snr_db. Read when the DSP is built. Tests only: there
    /// is no GUI control for it.
    bool   loopback_real_if = false;
    /// Channel model on the real passband stream (clock offset in ppm, fixed
    /// delay, noise); used only with loopback_real_if. See LoopbackChannel.
    LoopbackChannelConfig loopback_channel;
    bool   generate_tone  = true;   ///< Generate test tone for TX (vs silence)
    float  tone_freq_hz   = 1000.f;  ///< Test tone frequency
    float  tone_amplitude = 0.5f;    ///< Test tone amplitude
    /// Content type for the engine's own Opus codec (the path used when no
    /// stream is enabled). Voice selects the VOIP application, the voice
    /// signal hint and inband FEC; Music selects the audio application with
    /// FEC off. Streams take theirs from StreamConfig::app.
    OpusContentType opus_content = OpusContentType::Music;
    size_t process_interval_ms = 10; ///< Processing loop interval
    int    playback_device = -1;     ///< HW playback device (-1 = default)
    int    capture_device  = -1;     ///< HW capture device (-1 = default)
    /// Identity of the chosen radio devices (AudioDeviceInfo::raw_id and
    /// name from the enumeration they were chosen in). The engine opens the
    /// devices from its own, fresh enumeration, where the index may belong
    /// to another card by then; with these set the device is found by
    /// identity, and a device that is gone is reported instead of replaced
    /// (see HWAudioConfig). Empty = the index alone.
    std::vector<uint8_t> playback_device_id;
    std::string          playback_device_name;
    std::vector<uint8_t> capture_device_id;
    std::string          capture_device_name;

    // Phase 5 advanced features
    PAPRConfig          papr;        ///< PAPR reduction config
    HierarchicalConfig  hier;        ///< Hierarchical modulation config
    VCMSchedule         vcm;         ///< VCM superframe schedule

    // Adaptive Modulation & Coding
    bool                use_amc      = false; ///< Enable AMC live loop
    AMCConfig           amc;
};

// =========================================================================
// Frame-error window
// =========================================================================

/** Frame-error rate over the most recent `window` frames. */
struct FrameErrorWindow {
    explicit FrameErrorWindow(size_t window) : hist(window, 0) {}
    void push(bool ok) {
        if (hist.empty()) return;
        const uint8_t bad_now = ok ? 0 : 1;
        if (filled == hist.size()) bad -= hist[pos];
        else                       ++filled;
        hist[pos] = bad_now;
        bad += bad_now;
        pos = (pos + 1) % hist.size();
    }
    /** 1.0 while no frame has been seen. */
    float fer() const {
        return (filled > 0) ? static_cast<float>(bad) / static_cast<float>(filled)
                            : 1.f;
    }
    bool empty() const { return filled == 0; }
    void reset() { std::fill(hist.begin(), hist.end(), uint8_t(0)); pos = filled = bad = 0; }

    std::vector<uint8_t> hist;
    size_t pos    = 0;
    size_t filled = 0;
    size_t bad    = 0;
};

// =========================================================================
// Audio Engine
// =========================================================================

class AudioEngine : public QObject {
    Q_OBJECT

public:
    AudioEngine(AppState& state, DataBridge& bridge, QObject* parent = nullptr);
    ~AudioEngine() override;

    /** Start recording the decoded audio from stream `id` to a 16-bit PCM
     *  WAV file. Returns true if the file opened successfully.
     *  Stop with stopStreamRecording(id). */
    bool startStreamRecording(size_t id, const std::string& path);
    void stopStreamRecording(size_t id);
    bool isStreamRecording(size_t id) const;

    /// Start the engine in its own thread
    void startup();

    /// Stop the engine and wait for thread to finish
    void shutdown();

    /// Check if currently running
    bool isRunning() const { return running_.load(); }

    /// The engine configuration most recently handed to setEngineConfig()
    /// (or the default), as a COPY under ecfg_mtx_. While the engine runs,
    /// setEngineConfig() applies the change on the engine thread a moment
    /// later; returning the requested configuration rather than the applied
    /// one means a GUI read-modify-write right after another one cannot
    /// resurrect the value the first one just replaced.
    AudioEngineConfig engineConfig() const {
        std::lock_guard<std::mutex> lk(ecfg_mtx_);
        return ecfg_req_;
    }

    /// Left-channel playback ring of the decoded-audio monitor (legacy entry
    /// point; the engine mixes every stream into the left/right rings).
    RingBuffer* playbackRing() {
        return playback_rings_[0] ? playback_rings_[0].get() : nullptr;
    }

    /// Query the supported sample rates for the currently selected HW
    /// audio devices (the selection most recently requested through
    /// setEngineConfig(), read under ecfg_mtx_). Returns empty if HW audio
    /// isn't available. Used by the TX panel to populate its SR combo with
    /// rates the device actually supports (vs. the hardcoded list).
    std::vector<uint32_t> supportedSampleRates() const;

    /// Enumerate available capture (microphone / line-in) devices.
    /// Spins up a temporary HWAudioDevice just for enumeration if no
    /// engine-owned device exists yet. Used by the Stream Panel to
    /// populate per-stream input-device pickers.
    std::vector<AudioDeviceInfo> enumerateCaptureDevices() const;

    // ---- Observation (diagnostics and tests; safe from any thread) ----

    /// One transmitted frame, as the transmitter built it.
    struct TxFrameRecord {
        uint32_t   frame_number = 0;
        bool       preamble     = false;   ///< a preamble precedes this frame
        Modulation modulation   = Modulation::QPSK;
        FECRate    fec          = FECRate::Rate_1_2;
    };
    /// The last TX_LOG_SIZE transmitted frames, oldest first. Cleared by
    /// every rebuild (frame numbers restart then).
    std::vector<TxFrameRecord> txFrameLog() const;
    /// Times the receiver has latched onto a preamble since startup (not
    /// reset by a rebuild).
    uint64_t acquisitionCount() const {
        return acquisitions_.load(std::memory_order_relaxed);
    }
    /// Times the receiver dropped its lock because the signal was gone (see
    /// SIGNAL_GONE_FRAMES), since startup.
    uint64_t signalLostCount() const {
        return signal_lost_.load(std::memory_order_relaxed);
    }
    /// Frames whose PLS failed its CRC (or carried fields no transmitter
    /// sends), since startup.
    uint64_t plsFailureCount() const {
        return pls_failures_.load(std::memory_order_relaxed);
    }

    /// TEST SEAM. Changes the modcod of the TRANSMITTER only, from the next
    /// frame on, without a rebuild: the receiver is not told and learns the
    /// change from the PLS alone, as a receiver at the far end of a real link
    /// does. (A configuration change through AppState rebuilds transmitter and
    /// receiver together, so the PLS path is never exercised by it.) Ignored
    /// while a VCM schedule is active. clearTxModcodOverride() returns to the
    /// configured modcod.
    void setTxModcodOverride(Modulation mod, FECRate fec);
    void clearTxModcodOverride();

    /// TEST SEAM. enableSimulatedTicks(), called before startup(), makes the
    /// engine start without its tick timer and with a simulated pacing clock
    /// (engineNow()). runSimulatedTicks(n) then runs `n` processing ticks
    /// synchronously on the engine thread and returns when they are done;
    /// each tick is a call of processTick(), the function the timer runs, and
    /// advances the simulated clock by AudioEngineConfig::process_interval_ms,
    /// so n ticks are n * process_interval_ms of simulated time whatever the
    /// machine load. Returns false (and runs nothing) if the engine is not
    /// running or enableSimulatedTicks() was not called. A rebuild
    /// (onConfigChanged) does not restart the timer in this mode. Never
    /// called outside tests; normal operation is unchanged.
    void enableSimulatedTicks();
    bool runSimulatedTicks(int n);

public slots:
    /// Called when the user changes configuration in the GUI
    void onConfigChanged();

    /// Set engine-specific options
    void setEngineConfig(const AudioEngineConfig& cfg);

    /// IQ recording control. Captures the post-downconvert RX baseband
    /// to an interleaved float32 WAV (channel 0=I, channel 1=Q).
    bool startIQRecording(const std::string& path);
    void stopIQRecording();
    bool isIQRecording() const { return iq_recorder_.isOpen(); }

    /// IQ playback: load a recorded WAV and feed it as the RX input on
    /// the next ticks. Use to replay captures for offline debugging.
    bool startIQPlayback(const std::string& path);
    void stopIQPlayback() { iq_player_active_.store(false); }

signals:
    /// Emitted when the engine starts/stops processing
    void engineStarted();
    void engineStopped();

    /// Emitted on an error or a user-visible notice (device fallback, a
    /// refused decoder or hierarchical configuration, IQ playback end).
    /// The latest one is also kept in EngineStatus::last_notice.
    void engineError(const QString& message);

private slots:
    /// Main processing tick — called by timer in engine thread
    void processTick();

private:
    // ---- Initialization (called in engine thread) ----
    void initDSP();
    void teardownDSP();
    /** Reconcile the hierarchical split with the base modulation and build
     *  the hierarchical mapper. Runs before the OFDM objects exist. */
    void setupHierarchy();
    /** Open the hardware duplex device, falling back to the default devices
     *  and then to loopback, each step reported to the user. */
    void startHardwareAudio();
    /** Size the Opus encoders to the frame capacity and duration of every
     *  modcod the transmitter will use (the VCM slots, or the one modcod). */
    void allocateAudio();

    // ---- TX path ----
    /** Pacing driver. Emits frames while the transmit path has room for
     *  them: ring space against a bounded lead in hardware mode (the device
     *  clock), a virtual clock at the configured rate in loopback. Never
     *  produces audio on a free-running schedule. */
    void processTX();
    /** Build and queue exactly one frame (preamble when due, PLS, codeword).
     *  The whole frame is built before anything is queued, so a frame is
     *  either on the air complete or not at all.
     *  @return samples queued, at the OFDM rate; 0 when nothing was. */
    size_t emitFrame();
    /** Feed every enabled audio source `seconds` of audio: the duration of
     *  the frame about to be emitted, so sources run at exactly 1x the
     *  transmit clock whatever the modcod's frame period is. */
    void pumpAudioSources(double seconds);
    /** Encode every complete Opus frame of the no-stream path into `fb`. */
    void encodeLegacyPackets(FrameBuilder& fb);
    /** On-air length of the next frame, OFDM-rate samples. */
    size_t txFrameSamples(bool with_preamble);
    /** Modcod of the next frame: the VCM slot's, or the configured one. */
    void   nextTxModcod(FECRate& fec, Modulation& mod) const;
    /** Samples of the preamble (short block + two long symbols). */
    size_t preambleSamples() const;
    /** OFDM symbols one PLS block occupies. */
    size_t plsOfdmSymbols() const;
    /** Whether the next frame carries a preamble: the first frame after a
     *  discontinuity in the transmitted stream (preamble_sent_ cleared, see
     *  requestTxPreamble), then one every preamble_interval_ frames counted
     *  from the last preamble sent. The receiver counts the same way from the
     *  preamble it latched onto. */
    bool   nextFrameHasPreamble() const {
        return !preamble_sent_ ||
               (preamble_interval_ > 0 &&
                tx_frames_since_preamble_ + 1 >= preamble_interval_);
    }
    /** The transmitted sample stream is about to have (or has had) a gap or a
     *  restart: key-on, a playback underrun, a device reopen, a recovered
     *  stall. The next frame carries a preamble, and the periodic cadence
     *  restarts from it. */
    void   requestTxPreamble() { preamble_sent_ = false; }
    /** Complex loopback with the transmitter keyed off: feed the receiver the
     *  idle channel in real time (AudioEngineConfig::loopback_idle_channel). */
    void   feedIdleChannel();
    /** Channel model for loopback: add AWGN to a burst once, on the way out,
     *  so no sample is ever noised twice. */
    void   applyLoopbackAWGN(ComplexBuf& burst);
    void   generateTestAudio(float* pcm, size_t samples);

    // ---- RX path ----
    void processRX();
    /** Find the next preamble in rx_accum_ and latch onto it. */
    void acquire();
    /** Decode one frame's codeword samples; returns frame acceptance. */
    bool decodeUniform(const ComplexBuf& cw_samples, double frame_s);
    bool decodeHierMS(const ComplexBuf& cw_samples, double frame_s);
    bool decodeHierAsym(const ComplexBuf& cw_samples, double frame_s);
    /** Hand an accepted frame to the audio decoders. */
    void deliverFrame(const ParsedFrame& parsed);
    /** Account for a frame that failed acceptance. */
    void frameLost(double frame_s);
    /** Refresh SNR/EVM/CFO/PPM/FER from the demodulator and, with AFC,
     *  update the SFO loop. `frame_samples` is the length of the frame just
     *  decoded (preamble, PLS and codeword) at the OFDM rate: the time the
     *  window position drifted over since the previous update. */
    void updateRxMeasurements(double frame_samples);
    /** Drop the preamble latch and every sample buffered against it. */
    void forceResync(const char* why);
    /** Drop the preamble latch but KEEP the buffered samples, so a preamble
     *  that is already in them is found by the next acquire(). */
    void dropLock(const char* why);
    /** The detector, the per-frame modcod tracker and the signal-level
     *  reference start from the current receive modcod (acquisition,
     *  rebuild, lock loss). */
    void resetRxModcodState();
    /** Open-time check of the device's real sample rates against the band
     *  (see checkDeviceRates in hw_audio.hpp). False = refused: the device
     *  has been closed and the user told. */
    bool verifyDeviceRates();
    /** Remove `n` samples from the front of rx_accum_, remembering the tail
     *  so a later negative timing correction can put samples back. */
    void consumeRx(size_t n);
    /** Apply the demodulator's queued integer window correction. */
    void applyTimingCorrection();
    /** Mix every stream's decoded audio into the two playback rings. */
    void drainPlayback();
    /** Queue mono decoded audio on both monitor channels. */
    void playMono(const float* pcm, size_t n);

    // ---- RX PLS detection ----
    /** Read the PLS of the frame at the front of rx_accum_, choose the modcod
     *  that frame is cut with (FrameModcodTracker), and consume the PLS
     *  samples. Returns false when the previous frame turned out to have been
     *  cut under an announcement that was not real: the stream has been
     *  re-aligned and the PLS is read again by the caller's next pass (nothing
     *  was consumed for this frame). */
    bool processRXPLS(bool frame_had_preamble);

    // ---- Coding chains, split by side ----
    /** Switch the TRANSMIT chain (encoder, interleaver, capacities, outer
     *  code, the M/S Side chain, the constellation mapper) to a modcod.
     *  Never touches a receive object or the sync latches. */
    void rebuildTxFEC(FECRate rate, Modulation mod);
    /** Switch the RECEIVE chain to a modcod the PLS confirmed: decoders,
     *  de-interleaver, outer code, demapper. The OFDM demodulator is not
     *  rebuilt (the soft demap no longer depends on it), so its channel
     *  estimate and timing survive a VCM slot change. */
    void rebuildRxFEC(FECRate rate, Modulation mod);

    // ---- Frame geometry (shared by TX and RX) ----
    /** Constellation symbols one codeword occupies for the current mapping:
     *  M/S hierarchical (Mid on HP and Side on LP of the same symbols),
     *  single-codeword hierarchical bit split, or uniform. */
    size_t codewordSymbols(size_t n_cw, size_t side_n_cw, Modulation mod) const;
    size_t codewordOfdmSymbols(size_t n_cw, size_t side_n_cw, Modulation mod) const;

    // ---- Shared decode helpers ----
    /** Frame acceptance: Reed-Solomon outer decode, then the frame CRC32.
     *  Never the LDPC "converged" flag — a codeword can carry bit-exact info
     *  bits with unsatisfied parity checks. */
    bool acceptFrame(const uint8_t* payload, const RSOuterPlan& plan,
                     ParsedFrame& out) const;
    /** Per-data-subcarrier noise variance for the equalized symbols of the
     *  OFDM symbol the demodulator processed last: the preamble-measured
     *  noise shape and the 1/|H|² zero-forcing enhancement, exactly what
     *  OFDMDemodulator applies inside demodulateSoft(). */
    void buildBinNoise(float noise_var, size_t n, std::vector<float>& nv) const;
    /** Soft-demap `count` equalized data carriers through the hierarchical
     *  mapper, each with its own noise variance. */
    void demapHierSymbols(const ComplexBuf& data_syms, size_t count,
                          float noise_var, std::vector<float>* hp_out,
                          std::vector<float>* lp_out);
    /** Record a frame outcome in the sliding window the sync FSM and the
     *  alarms are driven from. */
    void  recordFrameOutcome(bool ok);
    /** Freeze or release the AGC (the loop locks once a frame is acquired
     *  and unlocks on loss). */
    void  setAgcLock(bool on);
    /** Show a message to the user (engineError) and keep it in the status. */
    void  notify(const QString& msg);

    // ---- Config sync ----
    void syncConfig();

    // ---- State refs ----
    AppState&   state_;
    DataBridge& bridge_;

    // ---- Thread ----
    QThread     thread_;
    QTimer*     timer_ = nullptr;
    std::atomic<bool> running_{false};
    /// Set by shutdown(); the QThread::started lambda checks it so a stop
    /// issued during the startup window skips bring-up instead of racing
    /// the pending quit() (which wedged the engine for the session).
    std::atomic<bool> shutdown_requested_{false};
    /// Rebuild-coalescing generation: onConfigChanged() queues one DSP
    /// rebuild per call, but only the newest needs to run — stale queued
    /// rebuilds check this and skip (a burst of config clicks otherwise
    /// serializes seconds of teardown/init ahead of everything else).
    std::atomic<uint64_t> config_gen_{0};

    // ---- Engine config ----
    AudioEngineConfig ecfg_;       ///< applied copy, engine thread only
    AudioEngineConfig ecfg_req_;   ///< last requested copy, under ecfg_mtx_
    // Guards ecfg_req_ (read by the GUI thread) and the engine thread's
    // writes of ecfg_. The engine thread's own reads of ecfg_ in processTick
    // are serialized with those writes (same thread), so they need no lock.
    // Never held across state_.mtx.
    mutable std::mutex ecfg_mtx_;

    // ---- Cached copies of AppState config (read under lock) ----
    OFDMParams  ofdm_p_;
    FrameParams frame_p_;
    ModemConfig modem_p_;
    bool        tx_enabled_ = false;
    bool        prev_tx_enabled_ = false;  ///< prior-tick TX state (ramp-down edge detect)
    float       tx_gain_db_ = 0.f;
    std::array<StreamConfig, MAX_STREAMS> tx_streams_{}; ///< per-tick snapshot

    // ---- DSP components (owned, created in engine thread) ----
    std::unique_ptr<SoundcardModem>   modem_;
    std::unique_ptr<HWAudioDevice>    hw_audio_;       ///< modulated TX/RX duplex
    std::unique_ptr<HWAudioDevice>    audio_monitor_;  ///< plays decoded RX audio
    uint32_t                          monitor_channels_ = 0;
    // ---- Mic capture (per-device) ----
    // Each distinct input device among enabled Microphone-source streams
    // gets its own HWAudioDevice and ring buffer, keyed by micKey() (the
    // chosen index plus the device name the stream carries,
    // StreamConfig::input_device_name). The device is opened BY NAME in the
    // capture object's own enumeration, so it follows the device rather
    // than a position in the stream panel's list. Streams on the same device
    // share it: the engine reads it ONCE per frame and gives every stream on
    // it the same samples.
    struct MicCapture {
        std::unique_ptr<HWAudioDevice> dev;
        std::unique_ptr<RingBuffer>    ring;
        HWAudioConfig                  cfg;     ///< how it was opened (recovery)
        double                         pump_frac = 0.0;
        std::vector<float>             frame;   ///< this frame's samples
    };
    std::map<std::string, MicCapture>  mic_captures_;
    /** Capture-device key of a stream: the chosen index and device name. */
    static std::string micKey(const StreamConfig& sc);
    /** Human-readable name of a stream's capture device, for notices. */
    static QString micLabel(const StreamConfig& sc);
    std::unique_ptr<OFDMModulator>    ofdm_mod_;
    std::unique_ptr<OFDMDemodulator>  ofdm_demod_;
    std::unique_ptr<OFDMSynchronizer> sync_;

    // ---- Coding chains ----
    // One encoder, interleaver and decoder set per FEC rate, built the first
    // time a rate is used and kept: a VCM schedule switches rate every slot,
    // and rebuilding a girth-conditioned LDPC matrix per frame is wasted
    // work. The TX and RX sides point into these independently — a VCM slot
    // change is a TRANSMIT event and a PLS decode is a RECEIVE event, and
    // with one shared chain a two-frame VCM schedule re-created the
    // demodulator and dropped the sync latch every second frame. The
    // M/S Side layer shares the TX encoder and interleaver (both stateless)
    // and has its own decoder, so it always runs at the Mid rate.
    static constexpr size_t NUM_FEC_RATES = 11;
    struct TxCode {
        std::unique_ptr<LDPCEncoder>    enc;
        std::unique_ptr<BitInterleaver> il;
    };
    struct RxCode {
        std::unique_ptr<LDPCDecoder>     bp;
        std::unique_ptr<LDPCDecoder>     side_bp;
        std::unique_ptr<ORBGRANDDecoder> orb;
        std::unique_ptr<BitInterleaver>  il;
    };
    std::array<TxCode, NUM_FEC_RATES> tx_code_;
    std::array<RxCode, NUM_FEC_RATES> rx_code_;
    TxCode& ensureTxCode(FECRate rate);
    RxCode& ensureRxCode(FECRate rate);

    // TX side (non-owning, into tx_code_)
    LDPCEncoder*    ldpc_enc_    = nullptr;
    BitInterleaver* interleaver_ = nullptr;
    std::unique_ptr<SymbolMapper> tx_mapper_;
    Modulation tx_mod_ = Modulation::QPSK;  ///< constellation the TX is emitting
    FECRate    tx_fec_ = FECRate::Rate_1_2;
    // RX side (non-owning, into rx_code_)
    LDPCDecoder*     ldpc_dec_bp_    = nullptr;
    ORBGRANDDecoder* ldpc_dec_orb_   = nullptr;  ///< null unless its budget suffices
    LDPCDecoder*     side_ldpc_dec_  = nullptr;
    BitInterleaver*  rx_interleaver_ = nullptr;
    std::unique_ptr<SymbolMapper> rx_mapper_;
    Modulation rx_mod_    = Modulation::QPSK;  ///< constellation the RX is demapping
    FECRate    rx_fec_    = FECRate::Rate_1_2;
    Modulation demod_mod_ = Modulation::QPSK;  ///< constellation ofdm_demod_ was built with
    bool orbgrand_active_ = false;             ///< ORBGRAND requested AND budget sufficient
    uint32_t orbgrand_refusal_reported_ = 0;   ///< bit per rate already reported
    // Report-once guards, cleared by initDSP() (and the TX ones when a frame
    // goes out again), so each condition is reported once per episode.
    int  tx_skip_reports_            = 0;      ///< "processTX skipped" lines logged
    bool tx_no_payload_reported_     = false;  ///< "Nothing can be transmitted"
    bool tx_encode_fail_reported_    = false;  ///< encoder refused a frame
    bool tx_geometry_reported_       = false;  ///< built burst != receiver geometry
    bool pls_hier_mismatch_reported_ = false;  ///< PLS modulation != hierarchy's
    // BICM iterative-demap orchestrator. Borrows rx_mapper_, rx_interleaver_
    // and the inner decoder; rebuilt with the receive chain.
    std::unique_ptr<BICMDecoder>      bicm_decoder_;
    bool bicm_inner_is_orb_ = false;
    bool bicm_orbgrand_note_shown_ = false;  ///< one-shot #53 note guard
    // The engine's own Opus codec for the no-stream path.
    std::unique_ptr<OpusAudioEncoder> opus_enc_;
    std::unique_ptr<OpusAudioDecoder> opus_dec_;

    // ---- M/S hierarchical mode ----
    // Active when the hierarchical mapper is enabled with a symmetric HP/LP
    // bit split (hp_bps == lp_bps): Mid rides the HP layer and Side the LP
    // layer of the same constellation symbols, each its own codeword at the
    // same rate (so both codewords have the same length).
    bool                              ms_mode_active_ = false;

    // ---- Transmit spectrum tap ----
    // The analyzer, its frequency axis, the centre-frequency markers and the
    // FCC mask overlay all describe a REAL PASSBAND. The engine only has the
    // DC-centred complex baseband, and Re{} of that is Hermitian, so every
    // negative-frequency subcarrier folded onto its positive twin and a
    // ±BW/2 signal was drawn as a single hump from DC to BW/2 — band-edge
    // asymmetry and absolute placement both invisible. This upconverter is a
    // display twin of the one inside SoundcardModem (same centre frequency,
    // the TX converter filter the real-IF modem uses), run at the OFDM rate
    // the analyzer runs at, so the trace is the spectrum that goes on air.
    // The same passband drives the TX level meter, which therefore reads
    // true dBFS at the soundcard.
    std::unique_ptr<IQUpconverter>      spectrum_upconv_;
    std::vector<float>                  spectrum_scratch_;

    // ---- Phase 5 DSP components ----
    std::unique_ptr<PAPRReducer>        papr_;
    std::unique_ptr<HierarchicalMapper> hier_mapper_;
    /// Slow RX state from the PLS (the modcod shown to the user, the VCM slot
    /// counters). It does not cut frames: rx_modcod_ does.
    ModCodDetector                      modcod_det_{2};
    /// Which modcod cuts and decodes each received frame: the one its own PLS
    /// announces, with a fall-back to the last modcod that delivered a frame.
    FrameModcodTracker                  rx_modcod_;
    /// The codeword samples of the last frame cut under a modcod only one PLS
    /// announced (a trial), kept until the next PLS has confirmed it or
    /// disowned it: a disowned announcement is undone by putting these back
    /// and cutting them again with the modcod that was in use.
    ComplexBuf                          rx_trial_cw_;

    // ---- Frame processing state ----
    uint32_t frame_number_ = 0;
    bool     preamble_sent_ = false;
    /// Frames sent since the last preamble frame (the preamble frame itself
    /// is not counted). Drives the periodic preamble; frame_number_ keeps
    /// counting through discontinuities and drives VCM slots.
    uint32_t tx_frames_since_preamble_ = 0;
    bool     preamble_received_ = false;
    uint32_t preamble_interval_ = 50;  ///< Frames between preambles
    // Re-acquisition state. had_sync_ latches once we've ever decoded a good
    // frame (diagnostic); consec_bad_ticks_ counts consecutive ticks in which
    // at least one frame was decoded and none was accepted. After
    // RESYNC_FAIL_TICKS of those — including right after an acquisition that
    // never produced a good frame — the preamble latch is dropped and the
    // receiver re-acquires on the next preamble. A tick that works off a
    // backlog counts once however many frames it held, and ticks that decode
    // nothing do not count, so this is 40 failed frames when one frame is
    // decoded per tick (about 4.3 s at the Standard preset, whose frame is
    // 108 ms), not a time.
    bool     had_sync_         = false;
    int      consec_bad_ticks_ = 0;
    static constexpr int RESYNC_FAIL_TICKS = 40;

    // Signal gone: SIGNAL_GONE_FRAMES consecutive frames that failed AND whose
    // codeword samples carry less than SIGNAL_GONE_DB of the power the last
    // accepted frames had (rx_ref_power_, a running mean over accepted frames)
    // drop the lock at once, which is a key-off, a squelch that closed, or a
    // cable pulled, not a weak signal (a signal 20 dB down is not one the
    // receiver was decoding). The buffered samples are kept, so a preamble
    // that has already arrived is found by the next acquisition.
    static constexpr int   SIGNAL_GONE_FRAMES = 3;
    static constexpr float SIGNAL_GONE_DB     = -20.f;
    float    rx_ref_power_    = 0.f;   ///< 0 = no accepted frame since acquisition
    int      rx_silent_fails_ = 0;

    // Observation (see txFrameLog(), acquisitionCount(), signalLostCount()).
    static constexpr size_t TX_LOG_SIZE = 512;
    mutable std::mutex           tx_log_mtx_;
    std::vector<TxFrameRecord>   tx_log_;
    std::atomic<uint64_t>        acquisitions_{0};
    std::atomic<uint64_t>        signal_lost_{0};
    std::atomic<uint64_t>        pls_failures_{0};
    /// Test seam (setTxModcodOverride): -1 = none, else (modulation << 8 | rate).
    std::atomic<int>             tx_modcod_override_{-1};

    // Idle channel while keyed off (feedIdleChannel).
    bool   rx_idle_started_ = false;
    double rx_idle_credit_  = 0.0;
    std::chrono::steady_clock::time_point rx_idle_last_{};

    // ---- RX accumulation ----
    ComplexBuf rx_accum_;              ///< Accumulated RX baseband samples
    ComplexBuf rx_hist_;               ///< Last consumed samples (timing retard)
    size_t     rx_pending_advance_ = 0;///< Samples still to drop for a timing advance
    size_t     acq_scan_from_ = 0;     ///< First lag the acquisition matched filter
                                       ///< has not scanned yet (index into rx_accum_)
    size_t     rx_sym_len_ = 0;        ///< OFDM symbol length (FFT + CP)
    size_t     rx_n_cw_ = 0;           ///< RX LDPC codeword bits
    size_t     rx_k_bytes_ = 0;        ///< RX LDPC info buffer size, ceil(k/8)
    size_t     rx_payload_bytes_ = 0;  ///< RX LDPC payload capacity, floor(k/8)
    RSOuterPlan rx_rs_;                ///< RX outer code (Mid / single codeword)
    bool       rx_frame_had_preamble_ = false; ///< the frame being decoded had one

    // ---- Sample-rate-offset (SFO) correction ----
    // Closes the SRO loop: the OFDM demod's pilot-slope window POSITION error
    // (windowOffsetSamples()) drives this arbitrary-ratio resampler through
    // SFOResampler::trackWindow(), so two drifting soundcard clocks stay
    // symbol-aligned over long transmissions. Active only when AFC is on;
    // the fine-timing slips then only act beyond a deadband.
    SFOResampler sfo_resampler_;
    bool         sfo_active_ = false;

    // ---- Radio duplex device health ----
    HWAudioConfig hw_cfg_;             ///< how hw_audio_ was opened (reopen)
    bool     radio_lost_reported_ = false;  ///< "device stopped" said this episode
    /// Drain watchdog: the playback device is the only thing that empties
    /// the TX ring, so a device that stops consuming (a USB interface
    /// unplugged without a stop notification, a wedged driver) leaves the
    /// queue at its lead and the pacing emits nothing — no short write, no
    /// error. The ring level at the end of each tick is compared with the
    /// next tick's; no consumption for TX_STALL_SECONDS while a frame is
    /// queued is reported (EngineStatus::radio_audio_state = 3).
    bool     tx_drain_seen_     = false;
    bool     tx_stall_reported_ = false;
    size_t   tx_ring_level_     = 0;
    std::chrono::steady_clock::time_point tx_last_drain_{};
    static constexpr double TX_STALL_SECONDS = 1.0;

    // ---- Simulated clock (test seam runSimulatedTicks) ----
    /// The loopback pacing clock: steady_clock::now(), or the simulated time
    /// once runSimulatedTicks() has been called. Engine thread only.
    std::chrono::steady_clock::time_point engineNow() const {
        return sim_ticks_ ? sim_now_ : std::chrono::steady_clock::now();
    }
    std::atomic<bool> sim_requested_{false};   ///< enableSimulatedTicks() called
    bool sim_ticks_ = false;                   ///< engine thread's copy, set at startup
    std::chrono::steady_clock::time_point sim_now_{};

    // ---- Transmit pacing (device-clocked) ----
    std::chrono::steady_clock::time_point pace_last_{};
    bool     pace_started_      = false;
    /// Hardware: frames have been queued since key-on and the device has not
    /// yet run dry. A playback underrun counted while this holds is a gap in
    /// the transmitted stream; one counted before the first frame of a key-up
    /// (the device zero-filling an empty ring) is not.
    bool     rate_refusal_reported_ = false;  ///< the rate message goes out once per open
    bool     tx_streaming_      = false;
    uint64_t tx_seen_underruns_ = 0;   ///< device underrun count at the last TX tick
    double   tx_credit_samples_ = 0.0;  ///< loopback virtual-clock credit (OFDM rate)
    size_t   tx_lead_samples_   = 0;    ///< bounded device-queue lead (TX rate)
    uint64_t tx_short_writes_   = 0;    ///< transmit() calls that could not take a burst
    /// Frames one tick may emit. A tick that has fallen behind catches up over
    /// several ticks instead of dumping an unbounded burst into the ring.
    static constexpr size_t MAX_FRAMES_PER_TICK = 4;
    /// Longest lead the device queue is allowed to build before the next
    /// frame waits, in seconds. Deep enough to ride out a late tick, shallow
    /// enough that key-up latency and a modcod change are not stuck behind
    /// seconds of queued audio. The queue can exceed it by at most one frame.
    static constexpr double TX_LEAD_SECONDS = 0.10;
    /// Audio clock of each synthetic source: fraction of a sample carried
    /// from one frame to the next, so the source runs at exactly its rate.
    std::array<double, MAX_STREAMS> pump_frac_{};
    /// Audio FIFO for the no-stream tone path.
    std::vector<float> legacy_pcm_;
    double   legacy_pump_frac_ = 0.0;
    double   legacy_lost_frac_ = 0.0;  ///< RX: lost audio not yet concealed (Opus frames)
    uint64_t legacy_dropped_packets_ = 0;
    /// (fec, mod) pairs the current Opus allocation was sized for.
    std::vector<std::pair<FECRate, Modulation>> alloc_modcods_;

    // ---- Windowed frame-error rates ----
    // The sync FSM's Locked/Tracking gate and the FER alarm both want a
    // RECENT quality measure. Fed the session-lifetime ratio they latched:
    // after an outage a perfectly restored link could not clear the FSM's
    // 0.1 gate until roughly nine times as many good frames accumulated, so
    // the FSM oscillated Locked<->Lost and the alarm stayed lit for hours.
    // Two windows, both restarted at every acquisition:
    //   - FER_DISPLAY_WINDOW frames for the displayed FER and the alarm, long
    //     enough to resolve a few per cent;
    //   - FER_SYNC_WINDOW frames for the FSM gate, short so a link that
    //     recovers WITHOUT re-acquiring (a fade the lock rode through) clears
    //     the gate in that many good frames instead of a hundred: measured in
    //     loopback, the 128-frame window alone left the FSM flapping
    //     Locked<->Lost for the whole restored stretch.
    // The cumulative counters remain in frames_ok / frames_bad.
    static constexpr size_t FER_DISPLAY_WINDOW = 128;
    static constexpr size_t FER_SYNC_WINDOW    = 16;
    FrameErrorWindow fer_display_{FER_DISPLAY_WINDOW};
    FrameErrorWindow fer_sync_{FER_SYNC_WINDOW};
    /// Longest the decoded-audio monitor may run behind, in samples: two
    /// frame periods plus 150 ms (see drainPlayback). Updated per frame.
    size_t monitor_backlog_limit_ = 12000;

    // ---- AGC lock ----
    bool agc_lock_state_ = false;

    // ---- Loopback channel model ----
    std::mt19937 awgn_rng_{0x9E3779B9u};

    // ---- Demap scratch (engine thread only) ----
    ComplexBuf         hier_one_sym_;
    std::vector<float> bin_nv_;
    std::vector<float> hier_llr_scratch_;

    // ---- Measurement ----
    ModemStats   live_stats_;
    EngineStatus status_;               ///< published to AppState every tick
    float        tone_phase_ = 0.f;     ///< Test tone oscillator state
    uint64_t     last_capture_overruns_  = 0;
    uint64_t     last_capture_overrun_events_ = 0;
    uint64_t     last_playback_underruns_ = 0;
    /// Capture overruns not yet reported to the user: the notice is
    /// throttled to one per OVERRUN_NOTICE_INTERVAL_S and carries the totals
    /// since the previous one.
    uint64_t     overrun_unreported_samples_ = 0;
    uint64_t     overrun_unreported_events_  = 0;
    uint64_t     overrun_unreported_resyncs_ = 0;
    bool         overrun_noticed_ = false;
    std::chrono::steady_clock::time_point last_overrun_notice_{};
    static constexpr double OVERRUN_NOTICE_INTERVAL_S = 5.0;

    // ---- Derived sizes (TX) ----
    /// LDPC info BUFFER size, ceil(k/8). This is how many bytes the encoder
    /// reads and the decoder writes — never a capacity: when k is not a
    /// multiple of 8 the last byte is only partly systematic, so its top bits
    /// are not carried by the code.
    size_t k_bytes_ = 0;
    /// LDPC payload CAPACITY, floor(k/8) — the only byte count a frame may be
    /// built from. Five of the shipped Short rates (1/4, 2/5, 3/5, 3/4, 9/10)
    /// have k % 8 != 0, where this is one byte less than k_bytes_.
    size_t payload_bytes_ = 0;
    size_t n_bytes_ = 0;  ///< LDPC codeword bytes
    size_t n_cw_    = 0;  ///< LDPC codeword bits
    RSOuterPlan tx_rs_;   ///< TX outer code over payload_bytes_
    size_t frame_capacity_ = 0; ///< Frame payload capacity (after RS and header)

    // Reed-Solomon outer code. When `modem_p_.enable_rs_outer` is set, the
    // engine wraps the LDPC payload in planRSOuter()'s layout: one RS
    // codeword up to 255 payload bytes, two interleaved ones at 8/9 and
    // 9/10. On RX the payload goes through rsOuterDecode() before the
    // FrameParser.
    ReedSolomon rs_;

    // ---- Audio playback ----
    // Two rings, one per physical output channel: ring 0 = LEFT, ring 1 =
    // RIGHT. Every enabled stream is mixed into them by the engine's drain
    // stage — mono streams centred (equal in both), M/S stereo streams as
    // L = Mid + Side and R = Mid − Side. On a one-channel device the mix is
    // folded to (L + R) / 2 on ring 0.
    //
    // The previous layout gave each stream its own output channel (ring i =
    // stream i left, ring i+8 = stream i right) and opened the monitor with
    // 16 channels. That only routes correctly on a device that really has 16
    // channels: on an ordinary stereo device miniaudio accepts the 16-channel
    // client format, converts internally, and the surplus channels land on
    // non-spatial AUX positions whose downmix weight is zero — so every
    // stream's RIGHT channel (and every mono stream above index 1) was
    // silently discarded, taking the whole M/S stereo image with it.
    static constexpr size_t PLAYBACK_CH_LEFT  = 0;
    static constexpr size_t PLAYBACK_CH_RIGHT = 1;
    static constexpr size_t PLAYBACK_RING_COUNT = 2;
    std::array<std::unique_ptr<RingBuffer>, PLAYBACK_RING_COUNT> playback_rings_;
    static constexpr size_t PLAYBACK_RING_SIZE = 48000; ///< ~1s at 48kHz
    // Per-channel mix scratch for the drain stage (engine thread only).
    std::vector<float> mix_left_, mix_right_;

    // Per-stream Side reconstructors. Used in the drain stage to
    // synthesize Side from Mid when LP decode fails (graceful
    // degradation), and to crossfade with transmitted Side at marginal
    // LP confidence. One per stream so each stereo stream maintains
    // independent all-pass-cascade state.
    std::array<std::unique_ptr<SideReconstructor>, MAX_STREAMS> side_recons_;

    // Per-stream file playback state (one looping WAV reader per stream
    // whose source is set to File). Loaded lazily in syncConfig and torn
    // down when the source changes away from File.
    struct FileSource {
        std::vector<float> samples;     // mono, float
        size_t             pos = 0;
        std::string        path;
        uint32_t           sample_rate = 48000;
    };
    std::array<std::unique_ptr<FileSource>, MAX_STREAMS> file_sources_{};

    // Per-stream WAV recorders for decoded RX audio. NULL when not recording.
    struct WavRecorder {
        std::FILE* f = nullptr;
        uint32_t   sample_rate = 48000;
        uint16_t   channels    = 1;
        uint64_t   frames_written = 0;
        std::string path;
    };
    std::array<std::unique_ptr<WavRecorder>, MAX_STREAMS> stream_recorders_{};

    // ---- RX PLS auto-detect state ----
    bool       pls_received_ = false;   ///< PLS decoded at least once (acquired)
    // RX consumes one PLS block per data codeword (TX transmits one every
    // frame) and one preamble every preamble_interval-th frame — this
    // counter tracks which frame we're on since (re)acquisition so the
    // periodic preamble is skipped at the right cadence. Reset to 0 whenever
    // a preamble is (re)acquired.
    size_t     rx_frame_count_ = 0;
    size_t     pls_samples_needed_ = 0; ///< Samples for the PLS block (>=1 OFDM symbol)
    /// This frame's preamble+PLS were consumed but its codeword (possibly
    /// re-sized by a PLS-driven FEC rebuild) wasn't buffered yet — resume at
    /// the codeword slice next tick instead of re-stripping preamble/PLS.
    bool       rx_pls_pending_ = false;

    // ---- Symbol-timing tracking (pilot-slope fine-timing loop) ----
    // Once per codeword the engine takes the demodulator's queued integer
    // window correction and moves its read pointer by it, holding the FFT
    // window at the middle of the cyclic prefix against soundcard sample-clock
    // drift. This replaces the CP early/late gate the engine used to run:
    // measured side by side over 200 codewords at FFT 256 / CP 1/8, the CP
    // gate parks the window at ~0 samples of margin (EVM -13 to -16 dB at
    // ±150 ppm) while the pilot-slope loop holds 16.0 ± 0.25 samples and gives
    // -24.3 dB at ±150 ppm and -133 dB at 0 ppm. On a drift-free stream the
    // correction settles to 0. With AFC the SFO resampler's loop holds the
    // window instead and the slips act only beyond a deadband of a quarter
    // CP (see initDSP). Disable-able for diagnostics / A-B.
    bool       timing_track_enabled_ = true;

    // ---- Sync FSM (Searching → Acquiring → Locked → Tracking → Lost) ----
    SyncFSM    sync_fsm_;

    // ---- AMC selector (drives ModCod adaptation from measured SNR) ----
    AMCSelector amc_;
    bool        amc_hier_note_shown_ = false;

    // ---- Multi-stream coordinator (per-stream Opus enc/dec + ring buffers) ----
    MultiStreamCoordinator streams_;

    // ---- Round-trip latency tracking (TX→RX in loopback) ----
    static constexpr size_t PENDING_RING = 256;
    std::array<std::chrono::steady_clock::time_point, PENDING_RING>
        pending_tx_times_{};

    // ---- AGC pumping detector: rolling window of gain_db deltas ----
    static constexpr size_t AGC_WINDOW = 64;
    std::array<float, AGC_WINDOW> agc_history_{};
    size_t                        agc_history_pos_ = 0;
    size_t                        agc_history_filled_ = 0;  ///< valid entries so far
    /// The last RX tick's input came from an IQ file, not the modem: the
    /// modem's AGC is not in that path, so its readouts are withheld.
    bool                          rx_from_file_ = false;
    /// AGC gain for AppState::agc_gain_db: the modem's, or NaN while an IQ
    /// file replaces the input.
    float agcDisplayDb() const {
        if (rx_from_file_) return std::numeric_limits<float>::quiet_NaN();
        return modem_ ? modem_->agcGainDB() : 0.f;
    }

    // ---- IQ record / playback ----
    IQRecorder         iq_recorder_;
    IQPlayer           iq_player_;
    std::atomic<bool>  iq_player_active_{false};

    // Guards the file-I/O resources (per-stream WAV recorders + the IQ player)
    // that are toggled from the GUI thread (startStreamRecording / IQ playback
    // control) while the engine thread reads/writes them in processRX. Without
    // this, a stop on the GUI thread could fclose/realloc a buffer between the
    // engine thread's null-check and its write → use-after-free. Distinct from
    // state_.mtx; never held across a state_.mtx acquisition.
    mutable std::mutex io_mtx_;

    // ---- Tick-latency instrumentation (lightweight) ----
    // Tracks the longest processTick wall-clock time over the last
    // TICK_LATENCY_WINDOW ticks. Surfaced via ModemStats so the GUI
    // (or a logger) can show real-time DSP load.
    static constexpr size_t TICK_LATENCY_WINDOW = 100;
    std::array<float, TICK_LATENCY_WINDOW> tick_latencies_{};
    size_t                                 tick_latency_pos_ = 0;

    // ---- Per-stream test-tone phase (so each stream gets a stable tone) ----
    std::array<float, MAX_STREAMS> stream_tone_phase_{};

    // ---- Throttle for diagnostic feeds ----
    // Engine ticks at ~100 Hz; copying vector-of-float across threads at
    // that rate floods the GUI event queue (the long-hang/short-update
    // pattern). Throttling these to ~20 Hz keeps the visualization useful
    // while the GUI thread stays responsive.
    int diag_tick_counter_ = 0;
    int spectrum_pushed_tick_ = -1;   ///< tick the last spectrum push happened in

    // ---- HW-audio auto-recovery ----
    // Periodically re-init the always-on monitor / mic-capture devices if
    // the OS dropped them (USB unplug, sleep/wake, etc.). The counter
    // ticks every processTick and the recovery check runs once it crosses
    // RECOVERY_TICK_PERIOD so we don't hammer a permanently-disconnected
    // device on every tick.
    int diag_recovery_counter_ = 0;
    static constexpr int RECOVERY_TICK_PERIOD = 300;  ///< ~3 s at 10 ms tick

    void recoverAudioDevicesIfNeeded();
};

} // namespace gw
