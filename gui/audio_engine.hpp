/**
 * @file audio_engine.hpp
 * @brief Threaded audio engine — owns and runs the full TX/RX DSP chain
 *
 * Runs in a dedicated QThread, processing OFDM frames through the
 * complete signal chain:
 *
 *   TX: test tone/PCM → Opus encode → packets → CarrierTx (frame,
 *       RS + LDPC, map, OFDM modulate) → SoundcardModem::transmit()
 *
 *   RX: SoundcardModem::receive() → CarrierRx (preamble search, OFDM
 *       demodulate, soft demap, LDPC + RS decode, packets) → Opus decode → PCM
 *
 * The engine feeds live measurement data back to AppState for GUI display:
 *   - Spectrum samples (the real transmitted passband)
 *   - Constellation points (equalized data symbols)
 *   - ModemStats (SNR, EVM, FER, frame counters, sync state)
 *   - EngineStatus (what the chain is actually doing: outer code, decoder,
 *     Opus protection, TX queue and device health)
 *
 * Framing, FEC, acquisition and equalization are CarrierLink's
 * (carrier_link.hpp); the engine owns the audio devices, the pacing, the
 * Opus streams, and the measurements it publishes.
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
#include "../include/band_plan.hpp"
#include "../include/ofdm.hpp"
#include "../include/carrier_link.hpp"
#include "../include/config_json.hpp"
#include "../include/frame.hpp"
#include "../include/opus_codec.hpp"
#include "../include/phase_watch.hpp"
#include "../include/soundcard_modem.hpp"
#include "../include/iq_converter.hpp"
#include "../include/channelizer.hpp"
#include "../include/dc_blocker.hpp"
#include "../include/hw_audio.hpp"
#include "../include/papr_reducer.hpp"
#include "../include/sync_fsm.hpp"
#include "../include/multi_stream.hpp"
#include "../include/iq_io.hpp"
#include "../include/sfo_resampler.hpp"
#include "../include/link_rate.hpp"
#include "../include/routing.hpp"
#include "../include/air_status.hpp"
#include "../include/rx_status.hpp"
#include "../include/calibration.hpp"
#include "data_bridge.hpp"

#include <QObject>
#include <QString>
#include <QThread>
#include <QTimer>
#include <algorithm>
#include <array>
#include <deque>
#include <atomic>
#include <chrono>
#include <map>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <cstdio>
#include <functional>
#include <future>
#include <set>
#include <string>
#include <vector>

namespace gw {

// =========================================================================
// Audio Engine Configuration
// =========================================================================

struct AudioEngineConfig {
    bool   use_orbgrand   = false;   ///< Not used on the link layer, whose decoder is
                                     ///< fixed (layered min-sum). Asking for it is
                                     ///< reported once (a message and
                                     ///< EngineStatus::decoder_note); the field stays
                                     ///< because configuration files set it.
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
    bool   use_dd_chest   = false;   ///< Not used on the link layer (it estimates from
                                     ///< the preamble and pilots). Reported once when
                                     ///< asked for; the field stays for the files
                                     ///< that set it.
    bool   use_bicm_id    = false;   ///< Not used on the link layer. As use_dd_chest.
    size_t bicm_outer_iter = 3;      ///< Not used (see use_bicm_id).
    bool   bicm_inner_sogrand = false; ///< Not used (see use_bicm_id).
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
    /// so a key-off never moves a frame boundary the way it does on air. On
    /// the summed route (loopback through the real passband) the idle channel
    /// is silence at the device rate; loopback_channel adds the noise.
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
    /// TEST SEAM. Non-empty: the real passband the engine sends to the device
    /// is also appended to this file, headerless float32 at the device rate
    /// (the format gw_encode writes and gw_decode reads). Selects the summed
    /// route even with one carrier. A file that cannot be opened is refused
    /// with one notice and nothing is transmitted or decoded. Never set by
    /// the GUI. With routing.playback_channels set the file is interleaved,
    /// playback_channels floats per frame; with 0 it is mono.
    std::string tx_passband_tap_path;
    /// TEST SEAM. Software loopback channel map (softwareLoopback()'s
    /// `source`): capture channel c receives playback channel loopback_patch[c]
    /// (-1 = zeros). Empty = identity. Used only with the routing channel
    /// counts set. Never set by the GUI.
    std::vector<int> loopback_patch;
    /// TEST SEAM. True: the automatic device rate is resolved as if a hardware
    /// pair were selected, from test_playback_rates and test_capture_rates (the
    /// native rates of the two directions, each possibly empty) instead of
    /// from the devices. No device is opened; the engine stays in loopback.
    /// Never set by the GUI.
    bool   test_rate_lists = false;
    std::vector<uint32_t> test_playback_rates;
    std::vector<uint32_t> test_capture_rates;
    /// TEST SEAM. Set: the radio open is not made on a device; this function
    /// stands for it. It gets the rate and the stream policy the engine would
    /// open with and returns "" for an open that works, or the sentence the
    /// device layer would have given for one that fails. Needs
    /// test_rate_lists (the same lists say whether the devices are listed).
    /// A success leaves the engine in software loopback. Never set by the GUI.
    std::function<std::string(uint32_t rate, DeviceStreamPolicy policy)> test_open;
    /// TEST SEAM. With use_hw_audio: the radio device is miniaudio's null one
    /// (HWAudioDevice::initNullBackend), which takes and gives samples at its
    /// rate in real time, plays nowhere, and captures silence. Needs an
    /// explicit device rate. Never set by the GUI.
    bool   test_null_device = false;
    /// TEST SEAM. Set: every microphone is miniaudio's null device, and this
    /// function gives what it captures, `frames` interleaved left and right
    /// frames at the capture rate. Never set by the GUI.
    std::function<void(float* lr, size_t frames)> test_mic;
    /// TEST SEAM. True: the receivers' input screen is off and their estimator
    /// check stays on (CarrierRx::setGuardsForTest), so an input sample that is
    /// not a number reaches the estimators. Never set by the GUI.
    bool   test_rx_unscreened = false;
    /// TEST SEAM. True: the receivers tune in at preambles alone
    /// (CarrierLinkConfig::search_without_preamble is false). Read when a link
    /// is built. Never set by the GUI.
    bool   test_preambles_only = false;
    /// TEST SEAM. True: the transmitters send no preambles but the one a
    /// transmission starts with (AirPreambles::None), whatever FrameParams says.
    /// Read when a link is built. Never set by the GUI.
    bool   test_no_preambles = false;
    /// TEST SEAM. Non-empty: the receiver's real passband comes from this
    /// file (headerless float32 at the device rate) instead of the device or
    /// the loopback, at the device rate on the engine's clock (simulated time
    /// under runSimulatedTicks). At the end of the file one notice is given
    /// and nothing more is received. Selects the summed route. A file that
    /// cannot be opened is refused like the tap. With routing.capture_channels
    /// set the file is interleaved, capture_channels floats per frame; with 0
    /// it is mono.
    std::string rx_passband_source_path;
    /// TEST SEAM. With rx_passband_source_path: the capture overran. `lost`
    /// frames of the file are missing from frame `at` on, and the engine
    /// notices `early` frames before it gets there: a ring that was full when
    /// the engine woke up holds up to 2 s from before the hole. 0 lost = none.
    struct SourceHole { uint64_t at = 0, lost = 0, early = 0; };
    SourceHole rx_source_hole;
    /// TEST SEAM. More holes of that file, in the order of `at`, all behind
    /// rx_source_hole. `at` counts the frames read, as there.
    std::vector<SourceHole> rx_source_more_holes;
    /// TEST SEAM. With rx_passband_source_path: the file comes in blocks of
    /// this many frames, as from a device with long periods. 0 = every tick.
    size_t rx_source_block = 0;
    /// TEST SEAM. With rx_passband_source_path: from frame `at` on the device
    /// delivers nothing for `frames`, which are lost. After 1 s without
    /// samples the receivers are told, as watchInput() does for a device.
    struct SourceStall { uint64_t at = 0, frames = 0; };
    SourceStall rx_source_stall;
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
};

// =========================================================================
// Packet feed of a carrier on the stream air interface
// =========================================================================

/** What a carrier's transmitter takes from its packet queue over a superframe,
 *  and how much may wait there.
 *
 *  A codeword takes its whole container when its first cell is sent (a dense
 *  mode: every container of an interleaver block at once), so some frames take
 *  nothing and others one container or many. Audio comes at an even rate, so
 *  what has come since the last container has to wait. `allowed[f]` is that
 *  wait for a source that fills the link exactly, just before frame f is made
 *  and with that frame's own audio in it, plus the audio of one Opus frame
 *  (packets of several streams can end together). It never is less than
 *  `taken[f]`. A source at or below the link's rate therefore never finds the
 *  queue closed, and one above it is held to this much delay. */
struct TxFeedPlan {
    std::array<uint32_t, kAirSuperframeFrames> taken{};    ///< packet bytes frame f takes
    std::array<uint32_t, kAirSuperframeFrames> allowed{};  ///< packet bytes that may wait before frame f
    double   bytes_per_second = 0.0;    ///< the link's rate, preambles included
    uint32_t empty_frames     = 0;      ///< the longest run of frames that take nothing
    double   longest_wait_s   = 0.0;    ///< longest time between the starts of two frames that take something
};

/** The feed plan of one layer of `mode` on `cfg`, a uniform mode's being layer
 *  0. `opus_frame_s` is the longest Opus frame of the carrier's streams. Throws std::invalid_argument for a mode
 *  the configuration cannot send. */
TxFeedPlan makeTxFeedPlan(const CarrierLinkConfig& cfg, uint8_t mode, double opus_frame_s, int layer = 0);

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

/// One block of the pass-through margin bookkeeping (AudioEngine::playbackTick).
/// Owed inserts and drops cancel first; then up to `block_frames` frames are
/// dropped from the head of the block, and up to the ring's room left after the
/// block are inserted ahead of it as zero frames. The owed counts are reduced
/// by what is returned.
struct PassMarginStep { size_t insert = 0; size_t drop = 0; };
inline PassMarginStep passMarginStep(uint64_t& owed_insert, uint64_t& owed_drop,
                                     size_t block_frames, size_t ring_space_frames) {
    const uint64_t both = std::min(owed_insert, owed_drop);
    owed_insert -= both;
    owed_drop   -= both;
    PassMarginStep s;
    s.drop = static_cast<size_t>(std::min<uint64_t>(owed_drop, block_frames));
    owed_drop -= s.drop;
    const size_t kept = block_frames - s.drop;
    const size_t room = ring_space_frames > kept ? ring_space_frames - kept : 0;
    s.insert = static_cast<size_t>(std::min<uint64_t>(owed_insert, room));
    owed_insert -= s.insert;
    return s;
}

// =========================================================================
// Audio Engine
// =========================================================================

class AudioEngine : public QObject {
    Q_OBJECT

public:
    AudioEngine(AppState& state, DataBridge& bridge, QObject* parent = nullptr);
    ~AudioEngine() override;

    /** The routing layer the DSP was built with (null while the routing or a
     *  passband file is refused; it does not depend on the carriers).
     *  For tests: read it only from the engine's own thread or while the
     *  engine is stopped. */
    const Router* router() const { return router_.get(); }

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
    /// Between startup() and running: the devices are being opened.
    bool isStarting() const { return thread_.isRunning() && !running_.load(); }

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

    /// Query the supported sample rates for the currently selected HW
    /// audio devices (the selection most recently requested through
    /// setEngineConfig(), read under ecfg_mtx_). Returns empty if HW audio
    /// isn't available. Used by the TX panel to populate its SR combo with
    /// rates the device actually supports (vs. the hardcoded list).
    std::vector<uint32_t> supportedSampleRates() const;

    /// What the automatic device rate resolves to for the device pair most
    /// recently requested (resolveAutomaticDeviceRate() on the pair's native
    /// rates): the rate, whether a direction would be resampled, or the
    /// sentence that says why there is none. rate 0 with an empty message
    /// never occurs. Like supportedSampleRates(), a fresh probe, any thread.
    DeviceRateChoice automaticDeviceRate() const;

    /// The automatic choice the engine's last full build resolved, with no
    /// device query: false before any build resolved one. Any thread; this is
    /// what the GUI reads on every notice instead of probing the devices.
    bool resolvedAutomaticChoice(DeviceRateChoice& out) const;

    /// Why an open of the radio device failed, as far as it decides what the
    /// engine does next: only Format (the rate, channel count or format is not
    /// accepted) is a reason to try a lower automatic rate.
    enum class OpenFailure { Format, Busy, NotAllowed, Gone, DriverHung, Other };
    /// Classify the sentence the device layer gave for a failed open.
    static OpenFailure classifyOpenFailure(const std::string& sentence);
    /// The stream notice with the sentences the rule's own shared-mode notice
    /// already said left out (the generic cost of shared mode and the
    /// conversion between rates); the sentences about effects, ducking, and
    /// thread priority stay. `shared_by_rule`: the policy was SharedOnly, so
    /// no direction fell back from a refusal.
    static std::string streamNoticeAfterRule(const std::string& stream_notice,
                                             bool shared_by_rule);

    /// A set of conditions, each reported once while it holds: say(key) is
    /// true the first time, release(key) lets the next occurrence be said.
    class OnceNotices {
    public:
        bool say(const std::string& key) { return said_.insert(key).second; }
        void release(const std::string& key) { said_.erase(key); }
        void clear() { said_.clear(); }
        bool has(const std::string& key) const { return said_.count(key) != 0; }
    private:
        std::set<std::string> said_;
    };

    /// Number of times the DSP chain has been built since the engine was
    /// constructed (startup and every rebuild). Diagnostics and tests.
    uint64_t dspBuildCount() const { return dsp_builds_.load(std::memory_order_relaxed); }

    /// Enumerate available capture (microphone / line-in) devices.
    /// Spins up a temporary HWAudioDevice just for enumeration if no
    /// engine-owned device exists yet. Used by the Stream Panel to
    /// populate per-stream input-device pickers.
    std::vector<AudioDeviceInfo> enumerateCaptureDevices() const;

    // ---- Observation (diagnostics and tests; safe from any thread) ----

    /// Tests and diagnostics; atomics. keyUp() calls of a carrier's converter
    /// since the start, its unit peak as last set (0 = none yet), and its
    /// passband made and not yet mixed at the end of the last mix.
    uint64_t txBurstStarts(size_t carrier) const {
        return carrier < carriers_.size() ? carriers_[carrier].burst_starts.load(std::memory_order_relaxed) : 0;
    }
    double carrierUnitPeak(size_t carrier) const {
        return carrier < carriers_.size() ? carriers_[carrier].unit_peak_now.load(std::memory_order_relaxed) : 0.0;
    }
    /// Test seam. While held, a unit-peak measurement runs on its worker
    /// thread even under simulated ticks and does not start measuring until
    /// released, so a test can see a carrier between a rebuild and its new
    /// figure. Release it before shutdown (shutdown releases it too).
    void holdUnitPeaksForTest(bool hold) { peak_hold_.store(hold); }

    /** TEST SEAM. Stops the radio's device as if it had been unplugged; the
     *  engine sees it on its next tick. */
    void stopRadioForTest() {
        onEngineThread([this]() { if (hw_audio_) hw_audio_->stop(); });
    }
    /// The spectrum check's bands (segments, guards, reference bands) as the
    /// last build set them. Read it only while the engine thread is idle
    /// (between simulated ticks, or after a run).
    std::vector<SpectrumBand> spectrumBandsForTest() const { return spec_bands_; }
    size_t txPendingSamples(size_t carrier) const {
        return carrier < carriers_.size() ? carriers_[carrier].pending_now.load(std::memory_order_relaxed) : 0;
    }

    /// One transmitted frame, as the transmitter built it.
    struct TxFrameRecord {
        uint32_t   frame_number = 0;
        bool       preamble     = false;   ///< a preamble precedes this frame
        Modulation modulation   = Modulation::QPSK;
        FECRate    fec          = FECRate::Rate_1_2;
        uint64_t   superframe   = 0;       ///< stream air interface: the frame's superframe
        uint8_t    counter      = 0;       ///< the frame counter it carries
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
    /// Codewords the receiver has cut and those it has decoded since the last
    /// rebuild. Those it cut a second time after its lock moved count once.
    uint64_t codewordCount() const {
        return codewords_total_.load(std::memory_order_relaxed);
    }
    uint64_t codewordsOkCount() const {
        return codewords_ok_.load(std::memory_order_relaxed);
    }

    /// The wide-offset handover of one carrier on the summed route (a carrier
    /// whose filter plan has an acquisition range): whether its receive
    /// filter is the wide one now, where its receive oscillator sits relative
    /// to the carrier's center, and how many times the offset was handed from
    /// the receiver to the oscillator at lock, moved again while locked, and
    /// handed back after a lock loss. All counts restart at a rebuild.
    struct RxHandoverInfo {
        bool     wide            = false;
        double   nco_offset_hz   = 0.0;
        uint64_t handovers       = 0;
        uint64_t drift_handovers = 0;
        uint64_t handbacks       = 0;
        uint64_t drift_retunes   = 0;   ///< the receiver's own drift retunes at periodic preambles
        uint64_t drift_limit     = 0;   ///< locks the receiver dropped because the carrier drifted past its limit
    };
    RxHandoverInfo rxHandover(size_t carrier) const {
        RxHandoverInfo r;
        if (carrier >= carriers_.size()) return r;
        const Carrier& c = carriers_[carrier];
        r.wide            = c.wide_now.load(std::memory_order_relaxed);
        r.nco_offset_hz   = c.nco_now.load(std::memory_order_relaxed);
        r.handovers       = c.handovers.load(std::memory_order_relaxed);
        r.drift_handovers = c.drift_handovers.load(std::memory_order_relaxed);
        r.handbacks       = c.handbacks.load(std::memory_order_relaxed);
        r.drift_retunes   = c.rx_drift_retunes.load(std::memory_order_relaxed);
        r.drift_limit     = c.rx_drift_limit.load(std::memory_order_relaxed);
        return r;
    }

    /// The pass-through on a device: the fixed margin it keeps ahead of the
    /// playback device, and what kept its delay constant since the device opened.
    struct PassThroughHealth {
        size_t   margin_frames   = 0;   ///< 0 without a device or a pass-through
        uint64_t gaps            = 0;   ///< playback underruns seen while it ran
        uint64_t gap_frames      = 0;
        uint64_t dropped_frames  = 0;   ///< taken back after underruns
        uint64_t inserted_frames = 0;   ///< zero frames after capture overruns
    };
    PassThroughHealth passThroughHealth() const {
        PassThroughHealth h;
        h.margin_frames   = pass_margin_now_.load(std::memory_order_relaxed);
        h.gaps            = pass_gaps_.load(std::memory_order_relaxed);
        h.gap_frames      = pass_gap_frames_.load(std::memory_order_relaxed);
        h.dropped_frames  = pass_dropped_.load(std::memory_order_relaxed);
        h.inserted_frames = pass_inserted_.load(std::memory_order_relaxed);
        return h;
    }

    struct StreamPacketCounts { uint64_t sent = 0, received = 0, dropped = 0; };
    /// Observation (tests): packets of stream `id` handed to carrier
    /// `carrier`'s transmitter and taken from its receiver since the last
    /// rebuild, and Opus frames the muxer discarded for the stream
    /// (MultiStreamCoordinator::droppedPackets; carrier-independent).
    StreamPacketCounts streamPacketCounts(size_t carrier, size_t id) const;
    /** Long symbols in the preamble carrier `carrier` was built with (2 to 16;
     *  0 while it has no link). Set from the carrier's most robust mode. */
    uint8_t carrierPreambleLongSyms(size_t carrier) const {
        return carrier < 2 ? preamble_syms_[carrier].load(std::memory_order_relaxed) : 0;
    }
    /// Observation (tests): the interpolation image rejection, dB, the carrier's
    /// transmit filter was asked for (0 = the planner's own floor) and the
    /// rejection the planned filter gives, at the last filter plan.
    double txImageAskedDb(size_t carrier) const {
        return carrier < 2 ? tx_image_asked_db_[carrier].load(std::memory_order_relaxed) : 0.0;
    }
    double filterSpacingHz(size_t carrier) const {
        return carrier < 2 ? filter_spacing_hz_[carrier].load(std::memory_order_relaxed) : 0.0;
    }
    size_t rxMaxBlock(size_t carrier) const {
        return carrier < 2 ? rx_max_block_[carrier].load(std::memory_order_relaxed) : 0;
    }
    /// Observation (tests): what the receive filter of `carrier` was asked at the last
    /// filter plan: the rejection owed the nearest foreign edge (dB; the other carrier's when
    /// there is one), the distance from the filter's center to it (Hz), and the highest
    /// rejection owed a keep-out, the DC point included (dB, 0 = the plan has none).
    double rxRequiredRejectionDb(size_t carrier) const {
        return carrier < 2 ? rx_required_db_[carrier].load(std::memory_order_relaxed) : 0.0;
    }
    double rxForeignEdgeHz(size_t carrier) const {
        return carrier < 2 ? rx_foreign_edge_hz_[carrier].load(std::memory_order_relaxed) : 0.0;
    }
    double rxKeepOutRejectionDb(size_t carrier) const {
        return carrier < 2 ? rx_keep_out_db_[carrier].load(std::memory_order_relaxed) : 0.0;
    }
    /// The router's I/Q balance estimate, as measured through it: the planner's
    /// gw::iqBalanceReachedDb(). A step function of the measured seconds: 0 under two
    /// seconds (not measured), then the worst figure the estimate had from that second
    /// on, which it holds until the next measured second.
    static double iqBalanceReachedDb(double seconds);
    /// The seconds of signal the estimate needs to reach `required_db` (the planner's
    /// gw::iqBalanceSettleSeconds()): 0 when the figure after the first two seconds
    /// already has it, the first measured second whose figure does otherwise, and -1
    /// when it is above the highest figure measured (55.2 dB).
    static double iqBalanceSettleSeconds(double required_db);
    /// The start notice for each carrier (indexed by carrier; "" for none) whose I/Q
    /// image, from its own band across 0 Hz or from a mirrored carrier on the same
    /// receive pair, has to be held down further than the router's balance estimate
    /// reaches at once. `plans`,
    /// `pair` (the receive pair key, -1 off an I/Q route), and `level_db` are indexed
    /// by carrier, as judgePlans() builds them for the start check.
    static std::vector<std::string> iqBalanceStartNotices(const std::vector<CarrierPlan>& plans,
                                                          const std::vector<int>& pair,
                                                          const std::vector<double>& level_db);
    /// Observation (tests): audio made up where a listener's lane ran out, in frames at 48 kHz.
    uint64_t monitorMadeUp() const { return monitor_made_up_.load(std::memory_order_relaxed); }
    /// Observation (tests): the mode heard that the receive filter in use was planned for, -1 while
    /// it is the strongest the plan has.
    int rxFilterMode(size_t carrier) const {
        return carrier < 2 ? rx_filter_mode_[carrier].load(std::memory_order_relaxed) : -1;
    }
    double txImageBuiltDb(size_t carrier) const {
        return carrier < 2 ? tx_image_built_db_[carrier].load(std::memory_order_relaxed) : 0.0;
    }
    /// Observation (tests): false when the span budget stopped the planned transmit filter
    /// short of the image floor asked of it (ChannelFilterPlan::tx_floor_met).
    bool txFloorMet(size_t carrier) const {
        return carrier < 2 ? tx_floor_met_[carrier].load(std::memory_order_relaxed) : true;
    }
    /// Observation (tests): the link configuration carrier `carrier` was built with (frame,
    /// preamble, pilot plan); a default configuration while the carrier
    /// has no link. Read on the engine thread, behind every rebuild already queued to it: a
    /// rebuild asked for by the driving call runs
    /// after that call returns, so a plain read from the calling thread could find the carrier
    /// with no link or the old one. In every state: not started or stopped, the carriers are
    /// torn down (or never built) and the answer is a default configuration; starting, the
    /// call is queued behind the first build, so it sees the built carrier; running, it is
    /// queued behind every rebuild already asked for; a shutdown under way, it waits up to 20 s
    /// for the engine thread to finish and then reads the torn-down state (a default
    /// configuration); from the engine thread itself it reads directly and cannot deadlock.
    CarrierLinkConfig linkConfigSnapshot(size_t carrier) const;
    /// Observation (tests): the request carrier `carrier`'s channel filters are planned from
    /// now, read on the engine thread like linkConfigSnapshot, with the same waiting rules in
    /// every state of the engine. A carrier that is not built (not started, or torn down) gives
    /// the request its configuration implies (its rates, spacing, and center, no neighbor); a
    /// default request for an index past the carriers.
    ChannelFilterRequest filterRequestSnapshot(size_t carrier) const;
    /// Observation (tests): carrier `carrier`'s receiver statistics, read on the engine thread
    /// like linkConfigSnapshot; default (all zero) while the carrier has no link.
    CarrierRxStats carrierRxStatsSnapshot(size_t carrier) const;
    /// Observation (tests): the largest CarrierTx::queuedBytes() left after a
    /// frame of carrier `carrier` since the last rebuild.
    size_t txQueuePeakBytes(size_t carrier) const;
    /// Observation (tests): carrier `carrier` holds the I/Q balance of its receive pair, read on
    /// the engine thread like linkConfigSnapshot.
    bool iqBalanceFrozenSnapshot(size_t carrier) const;
    /** The notice for `resets` estimator resets and `stalls` stall drops of
     *  carrier `carrier` (1 or 2), one sentence for each that is not 0. */
    static QString receiverRestartNotice(size_t carrier, uint64_t resets, uint64_t stalls);
    /// Observation (tests): carrier `carrier`'s transmitter statistics and feed plan, read on the
    /// engine thread like linkConfigSnapshot; default while the carrier has no link.
    CarrierTxStats carrierTxStatsSnapshot(size_t carrier) const;
    TxFeedPlan     txFeedPlanSnapshot(size_t carrier) const;
    /// Observation (tests): decoded samples that wait for the monitor device, in the stream that
    /// has most waiting or in stream `id`, and those dropped because too many waited.
    size_t   monitorBacklog() const;
    size_t   monitorWaiting(size_t id) const { return monitor_waiting_[id].load(std::memory_order_relaxed); }
    uint64_t monitorDropped() const { return monitor_dropped_.load(std::memory_order_relaxed); }
    /// TEST SEAM. Takes `n` samples from the monitor as its device does (every stream added up,
    /// silence for what a stream lacks); for a run without a monitor device. Returns the most any
    /// stream gave.
    size_t   readMonitor(float* out, size_t n);
    /// TEST SEAM. The same as a two-channel device takes it: `lr` gets `frames` L, R frames.
    size_t   readMonitorFrames(float* lr, size_t frames);
    /// TEST SEAM. Plays a lane `ppm` faster than recorded and lets it cut `spare` frames of
    /// quiet, and feeds it as a stream's decoder does. Only while no tick runs.
    void     paceMonitorForTest(size_t id, double ppm, size_t spare);
    void     queueMonitorForTest(size_t id, const float* lr, size_t frames);

    /// What the transmit ring must hold for a carrier, in seconds: the lead the transmitter keeps
    /// (it adds a frame only while less than that is queued), and on top of it the longest frame
    /// with its preamble, the ramps, and the converter's delay. A frame goes in whole or not at all.
    static double txRingSeconds(const CarrierLinkConfig& cfg);
    /// Why a carrier's frame cannot go through the transmit ring; empty when it can.
    static std::string txRingProblem(const CarrierLinkConfig& cfg);
    /// Observation (tests): seconds the transmit ring of the running device layer holds.
    double txRingHeldSeconds() const { return tx_ring_s_.load(std::memory_order_relaxed); }

    /// TEST SEAM. Changes the mode of the TRANSMITTER only (CarrierTx::setMode),
    /// from the next frame on, without a rebuild: the receiver is not told and
    /// learns the change from the signal alone, as a receiver at the far
    /// end of a real link does. (A configuration change through AppState
    /// rebuilds transmitter and receiver together, so that path is never
    /// exercised by it.) A pair that
    /// is not in the link's mode table, or whose geometry does not fit the
    /// frame, stops the transmission with one message (nothing is
    /// substituted). clearTxModcodOverride() returns to the configured mode.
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
    /// The time of day the run starts at, `start_unix_ns`, decides where in
    /// the frame count the stations begin (air_clock.hpp). It is fixed, so
    /// that a run repeats; 0 takes the system clock.
    static constexpr uint64_t kSimulatedStartNs = 1800000010000000000ull;
    void enableSimulatedTicks(uint64_t start_unix_ns = kSimulatedStartNs);
    bool runSimulatedTicks(int n);

    // ---- Level calibration (direct mode) ----
    /// Sound the calibration tone at carrier `carrier`'s center (0-based) on
    /// that carrier's transmit route, at AppState::calibration.
    /// tone_level_dbfs_peak, so the operator can read the station's
    /// modulation monitor. The tone plays only while the transmitter is
    /// keyed off and needs the routing layer (channel counts set); a request
    /// that cannot be met is refused with one notice. Safe to call from any
    /// thread: it runs on the engine thread, in order with the ticks.
    void startCalibrationTone(size_t carrier);
    /// End the tone (a short ramp, then silence).
    void stopCalibrationTone();
    /// Direct mode: the injection, in percent, the monitor reads while the
    /// calibration tone plays. It becomes the reference every carrier with an
    /// injection is set from (the tone's peak per percent), and it is kept
    /// across rebuilds of the engine. A value outside (0, 100], or no tone
    /// sounding, is refused with one notice.
    void setMonitorInjection(double percent);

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

    /// Why the last recording or replay was refused or ended early; empty
    /// after one that started. The same sentence is given as a notice.
    std::string lastFileError() const;

    /// TEST SEAM. The disk takes `disk_bytes` of sound per stream recording,
    /// and a WAV file, also one of an IQ recording, holds `wav_bytes` (0 = no such limit).
    void setRecordingLimitsForTest(uint64_t disk_bytes, uint64_t wav_bytes) {
        test_disk_bytes_.store(disk_bytes);
        test_wav_bytes_.store(wav_bytes);
    }
    /// TEST SEAM. True: the radio's input runs and delivers nothing.
    void setInputSilentForTest(bool silent) { test_input_silent_.store(silent); }

    /// IQ playback: load a recorded WAV and feed it as the RX input on
    /// the next ticks. Use to replay captures for offline debugging.
    bool startIQPlayback(const std::string& path);
    void stopIQPlayback() { iq_player_active_.store(false); }

signals:
    /// Emitted when the engine starts/stops processing
    void engineStarted();
    void engineStopped();

    /// Emitted on an error or a user-visible notice (device fallback, a
    /// refused decoder or mode, IQ playback end).
    /// The latest one is also kept in EngineStatus::last_notice.
    void engineError(const QString& message);

private slots:
    /// Main processing tick — called by timer in engine thread
    void processTick();

private:
    friend struct EngineLinkPeer;   ///< tests read the link a configuration builds

    static constexpr size_t kMaxCarriers       = 2;
    static constexpr size_t FER_DISPLAY_WINDOW = 128;
    static constexpr size_t FER_SYNC_WINDOW    = 16;
    static constexpr size_t SENT_LOG_PACKETS   = 4096; // Carrier::sent_log

    /** The result of one unit-peak measurement (see startUnitPeak()). */
    struct UnitPeakResult { double peak = 0.0; std::string why; };
    /** Everything a unit-peak measurement reads, copied at the build so the
     *  worker touches no engine member. */
    struct UnitPeakInput {
        CarrierLinkConfig   link_cfg;
        TxChannelizerConfig chan;
        OFDMParams          ofdm;
        PAPRConfig          papr_cfg;
        bool                papr = false;   ///< carrier 1 with a peak reducer
        bool                iq   = false;
        size_t              index = 0;
        const std::atomic<bool>* hold = nullptr;   ///< test seam: wait while true
    };

    /** Filters being planned on another thread. */
    struct FilterAside {
        int mode = -1;
        ChannelFilterRequest asked;
        std::future<ChannelFilterPlan> plan;
    };

    /** What the engine keeps for one carrier. Carrier 1 (index 0) is
     *  AppState::ofdm, frame and modem.center_freq; carrier 2 (index 1) is
     *  AppState::carrier2. Engine thread only, except the atomics. */
    struct Carrier {
        size_t      index   = 0;
        bool        enabled = false;            ///< carrier 1 always; carrier 2 when AppState::carrier2.enabled
        bool        refused = false;            ///< carrier 2 only: enabled, and refused while carrier 1 runs
        std::string send_problem;               ///< why it receives and sends nothing; "" = it sends
        bool        send_problem_said = false;
        // ---- configuration snapshot (syncConfig) ----
        OFDMParams  ofdm;                       ///< was ofdm_p_ (carrier 1)
        FrameParams frame;                      ///< was frame_p_
        double      center_hz   = 0.0;          ///< tuned center at the device
        uint32_t    stream_mask = 0;            ///< bit i = stream_configs[i] rides this carrier
        // The service descriptor (service_descriptor.hpp).
        double      service_share = 0.0;        ///< of the strong layer's payload, kept free of audio for it
        size_t      service_bytes = 0;          ///< of its longest message: how far one sets the audio back
        uint64_t    service_seen  = 0;          ///< revision last taken from the receiver
        std::optional<CarrierSpec> plan;        ///< plan1 / carrier2.plan (start-up validation)
        // ---- link (buildCarrierLink) ----
        std::unique_ptr<CarrierLink> link;      ///< null while refused
        CarrierLinkConfig    link_cfg;
        bool                 link_ready = false;
        std::vector<uint8_t> plan_modes;        ///< the one mode the carrier sends
        std::vector<uint8_t> alloc_modes;       ///< modes the Opus allocation was sized for
        TxFeedPlan           feed;              ///< stream air interface: feedPlanOf()
        TxFeedPlan           weak_feed;         ///< the same for the weak layer of a layered mode
        double               lost_audio_s = 0.0;     ///< of lost containers, not told to the decoders yet
        bool                 holds_pairs = false;    ///< the plan has a layered mode, or one was received
        double               strong_idle_s = 0.0;    ///< signal time since the strong layer's last packet
        int                  feed_mode = -1;    ///< the mode `feed` is for; -1 = none made yet
        // ---- transmit ----
        uint32_t frame_number      = 0;         ///< frames emitted since the rebuild
        double   tx_credit_samples = 0.0;       ///< loopback clock credit, this carrier's OFDM rate
        bool     tx_mode_refusal_reported = false;
        double   last_frame_s = 0.0;   ///< duration of the last received frame, in this carrier's own rate
        bool     tx_frame_fail_reported   = false;
        /** Stream air interface: the stream starts (again) at the clock's
         *  position before the next frame. Set by a new link, a pause, and a
         *  hole in the samples; placeTxStream() clears it. */
        bool     tx_place_due = true;
        bool     tx_held = false;               ///< emits nothing: injection blocked, or mode or frame refused
        bool     tx_stall_said = false;         ///< "the mix has not taken its samples" was said (loopback)
        float    level_db = 0.f;                ///< carrier level on the summed route (0 on the modem route)
        // The last packets given to the transmitter. A received packet that is
        // one of them says that the signal is this end's own, and how long it took.
        struct SentPacket { uint64_t key; double at_s; uint8_t stream; bool side; };   // side: into the weak layer
        std::deque<SentPacket> sent_log;
        uint64_t               sent_first = 1;       ///< number of the oldest one kept
        std::array<uint64_t, MAX_STREAMS> sent_next_side{};   ///< the same for the weak layer
        std::array<uint64_t, MAX_STREAMS> sent_next{};   ///< per stream, the number after the last one received out of the strong layer; 0 = none
        bool                   own_signal = false;   ///< the last packet that tells was one of them
        // Stream air interface, receive: how much audio comes at once.
        double   hold_run_s   = 0.0;     ///< frames held while Acquiring, of the lock now being decoded
        int      rx_wait_mode = -1;
        double   rx_wait_s    = 0.0;     ///< longest time between two containers of the mode received
        /// Most a stream of this carrier may have waiting for the monitor, in samples at
        /// kAudioSampleRate, without the held frames: 150 ms and twice the longest time
        /// between two bursts of audio (a frame, or a container).
        size_t   monitor_limit = 12000;
        std::atomic<size_t>   tx_queue_peak_bytes{0};   ///< largest CarrierTx::queuedBytes() after a frame
        std::array<std::atomic<uint64_t>, MAX_STREAMS> sent_packets{};      ///< pushed to CarrierTx, per stream
        std::array<std::atomic<uint64_t>, MAX_STREAMS> received_packets{};  ///< popped from CarrierRx, per stream
        // ---- receive ----
        CarrierRxState   rx_state_prev = CarrierRxState::Searching;
        bool             rx_hold_prev = false;  ///< the receiver's gainShouldHold() as last acted on
        uint64_t         rx_acq_seen  = 0;
        uint64_t         rx_gone_seen = 0;
        uint64_t         rx_moves_seen    = 0;   ///< CarrierRxStats::lock_moves already looked at
        uint64_t         rx_followed_seen = 0;   ///< CarrierRxStats::changes_followed already looked at
        bool             rx_moved = false;       ///< one of them rose: lockMoved() is due
        // Mode changes, shown on the screen only.
        int              change_told = -1;       ///< receive: the coming mode the last look saw, -1 none
        int              change_done = -1;       ///< receive: the mode to show as "Now", -1 none
        double           change_done_s = 0.0;    ///< receive: air time that line has left
        double           lane_grow_s = 0.0;       ///< receive: reserve asked for before the last announced change
        int              announced_mode = -1;    ///< transmit: the announced change not yet on the air, -1 none
        std::vector<int> leaving_modes;          ///< transmit: on the air until then: the mode of now, and one announced before
        uint64_t         rx_rule_acq_seen = 0;   ///< CarrierRxStats::acquisitions the status rule has seen
        /// "Signal found, too weak" or the mode, while locked; made with the link.
        std::optional<AirStatusRule> status_rule;
        // Times the receiver dropped its lock over its own state (state_resets,
        // stall_drops) that the last notice counted, and when it was said.
        uint64_t         resets_said = 0;
        uint64_t         stalls_said = 0;
        std::chrono::steady_clock::time_point restarts_at{};
        // What the receiver has said about a far end with another plan (see
        // reportFarEnd): the event count already looked at, the value last
        // put in a notice, and when. The said value goes back to 0 when a far
        // end that matches is heard.
        uint64_t         far_long_events_seen = 0;
        int              far_long_said        = 0;    ///< long symbols named in the last notice; 0 = none said
        std::chrono::steady_clock::time_point far_long_at{};
        // Input samples the receiver removed (not a finite number, or past kCarrierRxMaxSample):
        // how many of them the last notice counted, and when it was said (see reportRejectedInput).
        uint64_t         rejected_said    = 0;
        std::chrono::steady_clock::time_point rejected_at{};
        bool             agc_lock_state = false;
        FrameErrorWindow fer_display{FER_DISPLAY_WINDOW};
        FrameErrorWindow fer_sync{FER_SYNC_WINDOW};
        SyncFSM          sync_fsm;
        ModemStats       stats;                 ///< carrier 2's readouts; carrier 1 writes live_stats_ (statsOf)
        uint64_t         acquisitions = 0;      ///< this carrier's, since startup
        // ---- summed route (null on the modem route) ----
        std::unique_ptr<TxChannelizer> tx_chan;   ///< baseband -> device-rate real passband
        std::unique_ptr<RxChannelizer> rx_chan;   ///< device-rate real passband -> baseband
        ChannelFilterPlan  filter_plan;           ///< for the mode sent, and one it is leaving: tx_chan runs its filter
        ChannelFilterPlan  rx_plan;               ///< for the mode heard: rx_chan runs its filters
        ChannelFilterRequest rx_plan_asked;       ///< and what it was asked for
        int                rx_plan_mode = -1;     ///< the mode heard it is for, -1 = rx_best
        ChannelFilterPlan  rx_best;               ///< for the highest mode the plan's filters can serve: while searching
        ChannelFilterRequest rx_best_asked;
        int                rx_best_mode = -1;
        size_t             held_rx_taps = 0;      ///< the lengths both converters hold their delay at
        size_t             held_tx_taps = 0;
        FilterAside        tx_filter_next;        ///< the filter to go to when the mode left is off the air
        FilterAside        rx_filter_next;        ///< the filter for the mode heard, being planned
        std::vector<float> tx_pending;            ///< passband made and not yet mixed
        ComplexBuf         tx_pending_iq;         ///< the same for an I/Q transmit route
        size_t             tx_pending_head = 0;   ///< first unmixed sample of tx_pending (or tx_pending_iq)
        DCBlocker          rx_dc;                 ///< modem_p_.enable_dc_blocker, real receive route
        bool               key_up_pending  = true;///< the next emitted frame starts a burst
        ComplexBuf         rx_out;                ///< RxChannelizer output of this tick
        float              rx_gain_db = std::numeric_limits<float>::quiet_NaN();  ///< gain the receiver's samples carry (evenOutGain); NaN = none yet
        double             nco_offset_hz  = 0.0;  ///< the receive NCO's offset from center_hz (wide-offset handover)
        uint64_t           nco_settled_at = 0;    ///< channelizer output sample from which that offset is fully applied
        bool               handover_said  = false;///< the "no handover" fact was said for this build
        bool               handover_due   = false;///< locked, the oscillator has not been moved yet
        bool               narrow_due     = false;///< the oscillator moved, the filter narrows once that has settled
        std::atomic<bool>     wide_now{false};          ///< rx_chan->isWide() as last read (rxHandover())
        std::atomic<double>   nco_now{0.0};             ///< nco_offset_hz as last set
        std::atomic<uint64_t> handovers{0};             ///< lock handovers since the rebuild
        std::atomic<uint64_t> drift_handovers{0};       ///< drift handovers since the rebuild
        std::atomic<uint64_t> handbacks{0};             ///< returns to the center after a lock loss
        std::atomic<uint64_t> rx_drift_retunes{0};      ///< receiver stats().drift_retunes as last read
        std::atomic<uint64_t> rx_drift_limit{0};        ///< receiver stats().drift_limit as last read
        uint64_t           rx_sample_base = 0;    ///< converter output count when this link's receiver started
        // ---- calibration ----
        double             unit_peak = 0.0;       ///< peak at the device at unit gain (0 = not measured)
        std::future<UnitPeakResult> peak_job;     ///< valid() while the unit peak is measured
        std::string        peak_job_key;          ///< unitPeakKey() of the input peak_job reads
        std::string        unit_peak_key;         ///< unitPeakKey() of the input unit_peak was measured from
        std::atomic<double>   unit_peak_now{0.0}; ///< unit_peak as last set (carrierUnitPeak())
        std::atomic<uint64_t> burst_starts{0};    ///< keyUp() calls of tx_chan since the start
        std::atomic<size_t>   pending_now{0};     ///< pendingOf() at the end of the last mix
        bool               inj_ready = false;     ///< level_db was set from the injection reference
        bool               inj_reported = false;  ///< why it is not keyed was said
        bool               inj_gain_said = false; ///< "TX gain does not apply" was said
        std::string        inj_why;               ///< why the injection could not be applied
        std::string        peak_why;              ///< why the unit peak could not be measured
    };
    std::array<Carrier, kMaxCarriers> carriers_;
    /// Unit-peak jobs of carriers rebuilt while still running; dropped once
    /// ready, never waited for on the engine thread.
    std::vector<std::future<UnitPeakResult>> stale_peak_jobs_;
    std::atomic<bool> peak_hold_{false};   ///< holdUnitPeaksForTest()
    Carrier&       c1()       { return carriers_[0]; }
    const Carrier& c1() const { return carriers_[0]; }
    /** The ModemStats a carrier's readouts go to: live_stats_ (published as
     *  AppState::stats) for carrier 1, Carrier::stats for carrier 2. */
    ModemStats& statsOf(Carrier& c) { return c.index == 0 ? live_stats_ : c.stats; }

    /// Real-passband route: Modem = SoundcardModem converts carrier 1 (one
    /// carrier: today's path); Summed = each carrier has its own converter
    /// channelizers (Carrier::tx_chan / rx_chan) and the engine sums their
    /// passbands into modem_->transmitRaw() and feeds modem_->receiveRaw() to
    /// every rx_chan. Summed when carrier 2 is enabled, a passband test seam
    /// is set, or carrier 1's OFDM rate differs from the device rate.
    enum class PassbandRoute { Modem, Summed };
    PassbandRoute route_ = PassbandRoute::Modem;
    std::unique_ptr<LoopbackChannel> sum_channel_;    ///< loopback channel model on the summed route
    /// Fixed capture gain on the carriers' receive inputs, read live from the
    /// state every tick (no rebuild). It lives here and not in the router's
    /// capture_gain_db (which stays 0): the router's gain is fixed at
    /// construction, and pass-through and the pilot tap must see the capture
    /// before any gain.
    float       rx_gain_db_live_ = 0.f;
    bool        sum_clip_reported_ = false;
    size_t      sum_clip_clear_samples_ = 0;   ///< samples below full scale since the notice (re-arm after one second)
    bool        carrier1_only_papr_reported_ = false;  ///< the "carrier 1 only" notice, once per run of the condition
    std::FILE*  tx_tap_   = nullptr;                  ///< tx_passband_tap_path, open while the DSP runs
    std::FILE*  rx_src_   = nullptr;                  ///< rx_passband_source_path, open until its end
    double      rx_src_credit_ = 0.0;
    bool        rx_src_started_ = false;
    bool        rx_src_ended_ = false;
    size_t      rx_src_holes_done_ = 0;               ///< of rx_source_more_holes
    uint64_t    rx_src_stalled_ = 0;                  ///< frames of rx_source_stall that have passed
    uint64_t    rx_src_taken_ = 0;                    ///< frames read from it (those of rx_source_hole not counted)
    bool        rx_src_hole_noted_ = false;
    std::chrono::steady_clock::time_point rx_src_last_{};
    void closePassbandFiles();
    std::vector<float> mix_scratch_, raw_scratch_, chan_scratch_;
    uint32_t    carrier2_stream_claim_ = 0;           ///< AppState::carrier2.stream_mask at syncConfig

    /** Check the two carriers and the stream split; "" = may start. */
    std::string carriersStartProblem();
    /** validateCarriers() input for one carrier from the engine's snapshot,
     *  with the modes the carrier can run (modeSetOf) in it. */
    CarrierPlan enginePlanOf(const Carrier& c) const;
    /** enginePlanOf() before carrier 1's hand-set transmit filter length is stated in it. */
    CarrierPlan enginePlanBase(const Carrier& c) const;
    /** The link modes carrier `c` can run. Empty when the pair is no mode. */
    void modeSetOf(const Carrier& c, std::vector<int>& modes) const;
    /** The modes carrier c's plan declares: its configured mode. Empty when the
     *  configured pair is no mode of the table. */
    std::vector<uint8_t> declaredModesOf(const Carrier& c) const;
    AirPreambles preamblesOf(const Carrier& c) const;   ///< what its transmitter sends
    /** The link configuration of carrier c from declaredModesOf(c) and its
     *  pinned preamble: the same for two ends that declare the same modes,
     *  whatever their current modes. The one place that builds
     *  it. Throws std::invalid_argument with a sentence a user can act on. */
    CarrierLinkConfig linkConfigOf(const Carrier& c) const;
    /** The plans of the enabled carriers judged together (validateCarriersCapped),
     *  by carrier index (ok = false for a carrier that is off); "" or the
     *  planner's sentence. */
    std::string judgePlans(std::vector<CarrierPlan>& by_index) const;
    /** The plan from the last judgePlans() at start, or enginePlanOf(c). */
    CarrierPlan judgedPlanOf(const Carrier& c) const;
    std::vector<CarrierPlan> judged_plans_;
    std::atomic<double> tx_image_asked_db_[2] = {0.0, 0.0};   ///< transmit filter image rejection asked of the planner (0 = its default)
    std::atomic<double> rx_required_db_[2] = {0.0, 0.0};       ///< receive filter rejection asked for what it keeps out
    std::atomic<int>    rx_filter_mode_[2] = {-1, -1};         ///< the mode heard the receive filter is for
    std::atomic<double> rx_foreign_edge_hz_[2] = {0.0, 0.0};   ///< distance to that nearest foreign edge
    std::atomic<double> rx_keep_out_db_[2] = {0.0, 0.0};       ///< highest rejection asked for a keep-out
    std::atomic<double> filter_spacing_hz_[2] = {0.0, 0.0};   ///< subcarrier spacing the filter plan was asked with
    std::atomic<size_t> rx_max_block_[2] = {0, 0};            ///< largest capture block the receive channelizer was sized for
    std::atomic<double> tx_image_built_db_[2] = {0.0, 0.0};   ///< what the planned transmit filter gives
    std::atomic<bool>   tx_floor_met_[2] = {true, true};      ///< the transmit filter reached the floor asked of it
    std::atomic<uint8_t> preamble_syms_[2] = {0, 0};   ///< per carrier, for carrierPreambleLongSyms()
    /** The filter request for carrier c: its pass edge, acquisition range,
     *  keep-outs and the other running carrier as foreign bands, its CP, and
     *  carrier 1's forced lengths (modem_p_.lpf_taps / tx_lpf_taps). */
    ChannelFilterRequest filterRequestOf(const Carrier& c, int heard = -1) const;
    /** No filters. */
    static void clearFilters(Carrier& c);
    /** With filter_plan made from `own`: the filters of the highest mode the plan can serve, which
     *  the receiver searches with, and the lengths that hold every mode's filters at one delay. */
    void planHeldFilters(Carrier& c, const ChannelFilterRequest& own);
    /** Start planning the filters for `mode` on another thread (a long filter takes a quarter of a second). */
    FilterAside planFilterAside(const Carrier& c, int mode) const;
    static bool filterReady(const FilterAside& f);
    /** Exchange the transmit filter in place. False, and nothing changed, when it does not fit. */
    bool setTxFilter(Carrier& c, const ChannelFilterRequest& asked, const ChannelFilterPlan& p);
    void noteTxFilter(const Carrier& c, const ChannelFilterRequest& asked);
    void noteRxFilter(const Carrier& c);
    /** The receive filter follows the mode heard, and one announced to it that asks more; without a
     *  lock it is the strongest the plan has. The operator's own mode does not enter. */
    void serveHeardMode(Carrier& c);
    /** Build tx_chan and rx_chan for every carrier with a link (summed
     *  route). False = refused with one notice; the caller resets every link. */
    bool buildChannelizers();
    size_t pendingOf(const Carrier& c) const {
        const size_t made = (routes_tx_[c.index].kind == RouteKind::IQ)
                                ? c.tx_pending_iq.size() : c.tx_pending.size();
        return made - c.tx_pending_head;
    }
    /** Mix what the carriers have made into one playback block and send it:
     *  the shortest pending (or, with `flush`, the longest, the shorter ones
     *  zero-padded: key-off tails), or the frames captured this tick while a
     *  pass-through runs. Returns frames written. */
    size_t mixCarriers(bool flush);

    // ---- Routing layer (summed route) ----
    std::unique_ptr<Router> router_;          ///< summed route: every carrier's routes
    RoutingConfig      routing_cfg_;          ///< what router_ was built from
    RoutingSettings    routing_snap_;         ///< state_.routing at syncConfig
    uint16_t           cap_ch_ = 1, pb_ch_ = 1;
    bool               multi_channel_ = false;///< routing.capture_channels > 0
    bool               pass_active_   = false;///< router_ has pass-through entries
    std::unique_ptr<RingBuffer> mc_tx_ring_, mc_rx_ring_;   ///< interleaved device rings
    std::unique_ptr<RingBuffer> mc_loop_ring_;               ///< interleaved software loopback
    std::vector<std::unique_ptr<LoopbackChannel>> cap_channel_models_; ///< one per capture channel
    std::vector<float> cap_frames_, pb_frames_, loop_scratch_;
    std::vector<float> plane_in_, plane_out_;  ///< one channel through its model
    std::vector<ComplexSample> iq_scratch_;
    size_t             captured_this_tick_ = 0;
    ChannelRoute       routes_tx_[kMaxCarriers], routes_rx_[kMaxCarriers];   ///< snapshot
    std::vector<uint64_t> cap_clip_seen_;      ///< per capture channel, clipped_samples at the last tick
    std::vector<uint8_t>  cap_clip_reported_;
    size_t                input_clip_left_ = 0;   ///< samples until the meter's clip flag goes out
    std::vector<size_t>   cap_clip_clean_;     ///< frames since the last clipped sample
    /** True when a pass-through exists and the capture has a source of its
     *  own (the device or a source file), so the playback block can follow
     *  the capture. In software loopback the capture is the playback, and
     *  the carriers pace themselves. */
    bool passPaced() const {
        return pass_active_ &&
               (hw_audio_ != nullptr || !ecfg_.rx_passband_source_path.empty());
    }
    bool rx_iq(const Carrier& c) const { return routes_rx_[c.index].kind == RouteKind::IQ; }
    /** The receive pair of a carrier: -1 for a real route, otherwise one key
     *  for the ordered (in-phase, quadrature) channels of an I/Q route, as the
     *  router groups them. The same two channels the other way round are
     *  refused by the routing rule, so two carriers are on the same pair or on
     *  disjoint ones. */
    int rxPairKey(const Carrier& c) const {
        const ChannelRoute& r = routes_rx_[c.index];
        if (r.kind != RouteKind::IQ) return -1;
        return static_cast<int>(r.ch) * 65536 + static_cast<int>(r.ch_q);
    }

    // ---- Rebuild kinds (onConfigChanged) ----
    /** What the device layer was built from. A rebuild that leaves this
     *  unchanged is soft: only the carriers are rebuilt. */
    struct DeviceKey {
        bool hw = false;
        int  pb_index = -1, cap_index = -1;
        std::vector<uint8_t> pb_id, cap_id;
        std::string pb_name, cap_name;
        bool     automatic = false;
        uint32_t rate = 0;
        uint16_t cap_ch = 0, pb_ch = 0;
        std::string tap_path, src_path;
        LoopbackChannelConfig loop;     ///< the software loopback's channel model
        RoutingConfig routing;          ///< as plannedRouting() would build it
    };
    DeviceKey   device_key_;            ///< at the last full build
    bool        device_up_ = false;     ///< the device layer of the last full build is up (counts > 0, router built)
    bool        force_full_rebuild_ = false;
    std::string router_carriers_off_;   ///< the routing sentence when the router runs with every carrier inactive
    DeviceKey   deviceKeyNow() const;   ///< from state_ (under its lock) and ecfg_
    /// The same key from the snapshot syncConfig took (what the device layer
    /// and the router are built from), not from the live state.
    DeviceKey   deviceKeyOfSnapshot() const;
    bool        snap_rate_automatic_ = false;   ///< AppState::device_rate_automatic as syncConfig read it
    /** "" when equal, else the name of the first field that differs, for the
     *  notice that a rebuild interrupts the pass-through. */
    static std::string deviceKeyDifference(const DeviceKey& a, const DeviceKey& b);
    /** The RoutingConfig the router is built from; `refusal` when it cannot run
     *  at all, `carriers_off` (and every carrier inactive in the result) when it
     *  runs only without the carriers. Pure: used by deviceKeyNow and the build. */
    static RoutingConfig plannedRouting(const RoutingSettings& rs, const ChannelRoute tx[kMaxCarriers],
                                        const ChannelRoute rx[kMaxCarriers], const bool enabled[kMaxCarriers],
                                        uint32_t rate, const std::vector<double>& iq_dc_cutoffs,
                                        std::string& refusal, std::string& carriers_off);
    /** The DC tracker cutoff (Hz) a carrier asks of the router (the plan's
     *  iqDcTrackerCutoffHz; a carrier with no plan on an I/Q route reads it from
     *  its own subcarrier allocation); 0 for a real route or a band away from 0 Hz. */
    static double iqDcCutoffOf(uint32_t rate, const std::optional<CarrierSpec>& plan,
                               const OFDMParams& ofdm, bool rx_is_iq);
    /** A carrier route that does not match its band plan (a real-IF plan on an
     *  I/Q route, or the reverse); "" when none. Reads the carriers with a link. */
    std::string routingCarrierProblem() const;
    void rebuildDSP();                  ///< soft or full; runs in onConfigChanged's queued call
    void requestFullRebuild() { force_full_rebuild_ = true; onConfigChanged(); }
    bool buildDeviceLayer();            ///< full build: modem, device, rings, files, router
    void buildCarriers(bool soft);      ///< links, carrier routing checks, converters
    void teardownCarriers();            ///< soft rebuild: carriers go, the device layer and the tails stay
    void endCarrierBurst(Carrier& c);   ///< key a carrier's converter down into its pending
    void deviceHealth();                ///< the radio device's loss, overrun, and underrun reports (processRX)
    /** A hole of `lost` frames in the capture lies `ahead` frames on in what is still to be taken. The
     *  receivers are told when it is reached, not when it is noticed: after a stall the ring
     *  holds up to 2 s from before it, on which a receiver told at once would tune in again,
     *  only to meet the hole unwarned. */
    void   noteCaptureHole(size_t ahead, uint64_t lost);
    void   reportCaptureHoles();        ///< tell the receivers of the holes reached
    size_t captureLimit(size_t want) const;   ///< `want` frames, or as many as come before the next hole
    void   captureTaken(size_t frames); ///< `frames` were taken from the capture
    /** Samples were lost ahead of c's receiver, `lost` frames of the capture, 0 when their number
     *  is not known. After a few a lock goes on. After more it drops its lock or its attempt to
     *  tune in, which would end in a lock on a broken alignment, and what its search has summed.
     *  True when it had tuned in, or was at it, and has to begin again. */
    bool   samplesLost(Carrier& c, uint64_t lost = 0);
    struct CaptureHole { size_t ahead; uint64_t lost; };
    std::vector<CaptureHole> holes_ahead_;   ///< frames to take before each hole, the nearest first
    QString passNote() const {          ///< appended to a carrier refusal while the composite flows
        return (pass_active_ && passPaced()) ? QStringLiteral(" The pass-through keeps running.") : QString();
    }

    // ---- Pass-through margin on a device ----
    static constexpr double PASS_MARGIN_SECONDS = 0.050;
    size_t   pass_margin_frames_ = 0;
    bool     pass_primed_        = false;   ///< margin written since the device opened
    bool     pass_margin_said_   = false;   ///< the margin notice was said for this device open
    uint64_t pass_ur_seen_ = 0, pass_ov_seen_ = 0;
    uint64_t pass_owed_insert_ = 0, pass_owed_drop_ = 0;
    bool     pass_gap_said_ = false;
    std::chrono::steady_clock::time_point pass_gap_last_{};
    std::atomic<uint64_t> pass_gaps_{0}, pass_gap_frames_{0}, pass_dropped_{0}, pass_inserted_{0};
    std::atomic<size_t>   pass_margin_now_{0};
    std::vector<float>    zero_frames_;

    // ---- Level calibration ----
    CalibrationSettings cal_;                         ///< snapshot (syncConfig)
    double              injection_pct_[kMaxCarriers] = {0.0, 0.0};
    std::unique_ptr<PilotDetector>   pilot_;          ///< on the pass-through's capture channel
    bool                pilot_seen_present_ = false;
    size_t              pilot_present_frames_ = 0;    ///< capture frames the pilot has been present
    std::string         pilot_refusal_;               ///< why the detector could not be built
    InjectionReference  inj_ref_;                     ///< fs per percent; from the pilot or the tone
    bool                inj_ref_from_tone_ = false;   ///< kept across rebuilds
    ChannelRoute        inj_ref_route_;               ///< the transmit route the reference was measured on
    /// What the tone's reference was measured against; a change voids it.
    struct ToneRefKey {
        bool                 hw = false;
        int                  pb_index = -1;
        std::vector<uint8_t> pb_id;
        std::string          pb_name;
        uint32_t             rate = 0;
        ChannelRoute         route;
    } tone_ref_key_;
    ToneRefKey          toneRefKeyNow(size_t carrier) const;
    std::string         spec_setup_problem_;          ///< why the spectrum check cannot be set up
    size_t              check_entry_ = 0;             ///< pass-through entry the pilot and the check read
    // ---- Recovery (device and rate) ----
    bool                rate_retry_ = false;          ///< the automatic rate resolved to 0 at the last full build
    bool                hw_open_retry_ = false;       ///< the selected device did not open
    int                 hw_open_tries_ = 0;
    std::atomic<uint64_t> select_serial_{0};          ///< counts the selections handed to setEngineConfig(): a device chosen again leaves selectionKey() unchanged
    uint64_t            select_serial_seen_ = 0;      ///< select_serial_ as the last full build read it (engine thread)
    bool                rate_was_automatic_ = false;  ///< the last full build resolved the rate automatically
    DeviceRateChoice    probeAutomaticRate(bool* no_device_layer = nullptr, uint32_t below = 0) const;   ///< the choice alone: no notice, no state; `below` > 0 takes only rates under it
    uint32_t            rate_below_ = 0;      ///< the automatic rate that failed to open: the next resolve takes a lower one (0 = none failed)
    std::string         rate_below_key_;      ///< the device selection and rate policy rate_below_ was set for
    OpenFailure         last_open_failure_ = OpenFailure::Other;
    std::string         open_failure_said_;   ///< the failure sentence last reported (a retry says nothing new)
    QString             openGiveUpNotice() const;
    void                onEngineThread(const std::function<void()>& fn) const;
    int                 open_retry_wait_ = 0; ///< recovery periods to skip before the next retry of a busy device
    std::string         tx_floor_said_[2];     ///< the transmit-floor shortfall sentence last said, per carrier
    OnceNotices         once_;                ///< conflict notices said once per condition
    mutable std::mutex  choice_mtx_;
    DeviceRateChoice    published_choice_;
    bool                published_choice_set_ = false;
    std::string         selectionKey() const;  ///< the device selection and the rate policy, as one string
    bool                selectedDevicesListed() const;   ///< both selected devices list rates (the test lists stand in for devices)
    uint32_t            predicted_playback_ = 0, predicted_capture_ = 0;   ///< the automatic choice's announced resampling, for the read-back
    uint32_t            reroute_seen_ = 0;    ///< hw_audio_->rerouteCount() when the device was opened
    enum class SpecState : uint8_t { Idle, Measuring, Clear, Refused };
    SpecState           spec_state_ = SpecState::Idle;
    std::unique_ptr<SpectrumCheck>   spec_check_;
    std::vector<SpectrumBand>        spec_bands_;     ///< bands of the carriers on the checked channel
    uint16_t            cal_cap_ch_ = 0;              ///< capture channel the pilot and the check read
    std::unique_ptr<CalibrationTone> cal_tone_;
    size_t              cal_tone_carrier_ = 0;
    double              tone_credit_ = 0.0;
    std::chrono::steady_clock::time_point tone_last_{};
    bool                tone_clock_started_ = false;
    std::vector<float>  cal_plane_, tone_buf_, tone_buf_q_;
    std::vector<ComplexSample> tone_iq_;

    /** Peak of carrier c at the device at unit level gain (the 99.99th
     *  percentile of |x| of its own signal, padded frames of random payload,
     *  through a scratch transmitter and converter of the same
     *  configuration, with the peak reducer when one runs). 0 and `why`
     *  when it cannot be measured. Cached in Carrier::unit_peak. */
    double carrierPeakAtUnitGain(Carrier& c, std::string& why);
    /** Start measuring c's unit peak on a worker (on the calling thread,
     *  deferred, under simulated ticks); a measurement still running for the
     *  carrier is moved to stale_peak_jobs_. The figure is applied when it is
     *  ready (pollUnitPeaks(), or at once when deferred). */
    void   startUnitPeak(Carrier& c);
    void   finishUnitPeak(Carrier& c);                ///< take a ready job's result
    void   pollUnitPeaks();                           ///< each tick: finish ready jobs, drop ready stale ones
    /** Set c.level_db from inj_ref_ and the carrier's injection; false and
     *  Carrier::inj_why when it cannot be. */
    bool   applyInjection(Carrier& c);
    void   applyInjectionAll();
    /** True while a carrier with an injection has no level to send at; says
     *  why once. */
    bool   injectionBlocked(Carrier& c);
    std::string injection_refusal_;   ///< why carrier 1 is held off the air
    /** Gain in dB of a carrier's frames: its injection level alone when it
     *  has one, else the TX gain plus its level. */
    float  carrierGainDb(const Carrier& c) const {
        return (injection_pct_[c.index] > 0.0 && c.inj_ready)
            ? c.level_db : tx_gain_db_ + c.level_db;
    }
    /// The pilot detector's inputs; a soft rebuild keeps the detector, and with
    /// it a pilot-derived reference, while they are unchanged.
    uint16_t            pilot_key_cap_ch_ = 0;
    double              pilot_key_hz_ = 0.0, pilot_key_pct_ = 0.0;
    uint32_t            pilot_key_rate_ = 0;
    void   setupCalibration(bool soft = false);       ///< pilot detector and spectrum bands (initDSP)
    void   calibrationCapture(const float* p, size_t frames);   ///< feed pilot and check (captureTick)
    void   beginSpectrumCheck();                      ///< at the key-on edge
    void   finishSpectrumCheck();
    void   publishCalibration();
    void   toneTick();                                ///< tone with nothing else playing
    std::unique_ptr<PAPRReducer> makePaprFor(const Carrier& c, CarrierTx& tx) const;
    /// The reducer of one carrier from its parameters alone (also run by the
    /// unit-peak worker).
    static std::unique_ptr<PAPRReducer> makePaprReducer(const OFDMParams& ofdm,
                                                        const CarrierTx& tx,
                                                        const PAPRConfig& cfg);
    /// The unit-peak measurement: reads only its input, touches no engine member.
    static UnitPeakResult measureUnitPeak(UnitPeakInput in);
    /// What a unit-peak measurement of this carrier reads, as built now.
    UnitPeakInput unitPeakInputOf(const Carrier& c) const;
    /// What sets the peak at unit gain: the allocation, the frame shape, the
    /// converter (center, route kind, taps, rate), and the peak reducer. Not
    /// the constellation or the code rate: a mode change does not move the peak.
    static std::string unitPeakKey(const UnitPeakInput& in);
    TxChannelizerConfig txChannelizerConfigOf(const Carrier& c) const;

    /** Read this tick's capture (device ring, loopback ring, or source file),
     *  run the channel models, router_->capture(), and feed every rx_chan. */
    void captureTick();
    /** One playback block of `frames`: pass-through, carriers from their
     *  pending passband, then the device ring, loopback ring, and tap. */
    size_t playbackTick(size_t frames);
    /** Meter, ripple, IQ record and eye block of processRX, on carrier 1's
     *  baseband. */
    void rxDiagnostics(const ComplexBuf& b);
    /** The receive level meter and its clip flag, from `n` samples at `rate_hz`
     *  taken ahead of every gain of this receiver. The flag stays for a second
     *  after the last clipped sample. `converter` = false: baseband that no
     *  converter delivered. */
    void meterInput(double mean_square, uint64_t clipped, size_t n, uint32_t rate_hz, bool converter);

    // ---- Initialization (called in engine thread) ----
    void initDSP(bool soft = false);
    /** Return a carrier to its start-of-run state: no link, counters and
     *  windows cleared, frame numbering from zero. */
    void resetCarrierRuntime(Carrier& c);
    /** The link and everything counted with it; not the converters, the
     *  handover, or the transmit queue. */
    void resetCarrierLink(Carrier& c);
    void teardownDSP();
    /** Build the carrier link (Carrier::link) from the engine configuration. A
     *  configuration the link layer cannot run (a modulation and code rate
     *  that are not in its mode table, a failed validateCarrierLinkConfig) is
     *  refused with
     *  one notify() message and the carrier's link stays null: the engine then neither
     *  transmits nor decodes with it. Nothing is substituted. */
    void buildCarrierLink(Carrier& c);
    int  highestModulationBits(const Carrier& c) const;   ///< bits per symbol of the densest constellation the carrier can use
    /** Open the hardware duplex device, falling back to the default devices
     *  and then to loopback, each step reported to the user. */
    void startHardwareAudio();
    /** Tell the user how the open radio directions run when any runs shared
     *  (HWAudioDevice::streamNotice()), once per distinct text. */
    void notifyStreamNotice();
    /** The radio device did not open: classify the sentence, lower the automatic
     *  rate only when the rate was the cause, say it once, and set up the retry. */
    void handleOpenFailure(const std::string& error, uint32_t rate);
    /** True when `info` (a device of the radio's enumeration) is the endpoint
     *  the open radio path holds in exclusive mode in that direction. */
    bool radioHoldsExclusive(bool playback, const AudioDeviceInfo* info) const;
    bool monitorConflictsWithRadio(const std::string& monitor_name) const;
    bool micConflictsWithRadio(const std::string& name, int index) const;
    /** After the radio opened: close the monitor and the microphones whose
     *  endpoint it holds exclusively, and say so. */
    void releaseAuxDevicesOfRadio();
    /** Fill the selection's channel counts from the routing settings. */
    void applyRoutingChannelCounts(HWAudioConfig& sel) const;
    /** Size the Opus encoders to the frame capacity and duration of every
     *  mode the transmitter will use. */
    void allocateAudio(Carrier& c);

    // ---- TX path ----
    /** Pacing driver. Emits frames while the transmit path has room for
     *  them: ring space against a bounded lead in hardware mode (the device
     *  clock), a virtual clock at the configured rate in loopback. Never
     *  produces audio on a free-running schedule. */
    void processTX();
    /** Queue the packets the next frame has room for on the carrier's
     *  transmitter (CarrierTx::push): the streams' Opus packets, or the
     *  engine's own codec's when no stream is enabled. */
    void queueTxPackets(Carrier& c);
    /** Stream air interface: the feed plan of the mode carrier c's next frame is
     *  sent in, made again when that mode changes. */
    const TxFeedPlan& feedPlanOf(Carrier& c);
    /** Bytes that may wait in the weak layer's queue before the next frame. */
    size_t weakFeedCap(Carrier& c);
    /** The audio due during the next frame of `frame_s` seconds, encoded and
     *  queued. On the stream air interface it goes in slices short enough for
     *  the streams' input rings, since a frame can last seconds. */
    void feedFrameAudio(Carrier& c, double frame_s);
    /** Build and queue exactly one frame (preamble when due, codewords).
     *  The whole frame is built before anything is queued, so a frame is
     *  either on the air complete or not at all.
     *  @return samples queued, at the OFDM rate; 0 when nothing was. */
    size_t emitFrame(Carrier& c);
    /** Feed every enabled audio source `seconds` of audio: the duration of
     *  the frame about to be emitted, so sources run at exactly 1x the
     *  transmit clock whatever the mode's frame period is. */
    void pumpAudioSources(double seconds, uint32_t stream_mask, double still_due_s = 0.0);
    /** Link mode index of the next frame: the test override's, or the
     *  configured one. -1: the pair is not in the mode
     *  table (or there is no link). */
    int    nextTxMode(const Carrier& c) const;
    /** The transmitted sample stream is about to have (or has had) a gap or a
     *  restart: key-on, a playback underrun, a device reopen, a recovered
     *  stall. The next frame carries a preamble, and the periodic cadence
     *  restarts from it. */
    void   requestTxPreamble();
    /** Stream air interface: when a start is due, start carrier c's stream at
     *  the preamble slot the clock points at, never before the frame it would
     *  have sent next. Everything the transmitter still held goes: what was
     *  pulled is lost with the stream, and packets left behind it would delay
     *  all the audio that follows. */
    void   placeTxStream(Carrier& c);
    /** Stream air interface: the user changed the modulation or code rate of
     *  running carriers and nothing else. Their transmitters start again in the
     *  new mode at the clock's position; the receivers, the converters, and the
     *  other carrier keep running, and a receiver of the changed signal tunes in
     *  again. The transmit filters exchange in place. False, with nothing on the
     *  air changed, when more than that changed or the new mode needs another
     *  preamble or is refused: a rebuild follows. */
    bool   restartInNewModes();
    /** The configuration as text without what restartInNewModes() or the running
     *  engine takes over by itself, and without what the engine never reads: two
     *  that are equal differ in nothing a rebuild is for. state_.mtx held. */
    std::string configWithoutModes() const;
    void   describeTxChain(const CarrierLinkConfig& lc);
    static uint64_t packetKey(uint8_t stream, const uint8_t* data, size_t n);
    struct LatencySum { double s = 0.0; uint32_t n = 0; };
    /** Looks a received packet up in Carrier::sent_log and adds the time since
     *  its push to `sum`. A packet this end never sent takes the latency shown
     *  back to 0 (no figure): it is another station's signal. */
    void   noteReceivedPacket(Carrier& c, const LinkPacket& p, LatencySum& sum);
    /** Book one frame report: frame statistics, the frame-error windows, the
     *  sync FSM, EVM, concealment for the audio that was lost. */
    void   handleStreamFrame(Carrier& c, const CarrierRxFrame& f);
    std::string built_config_;          ///< configWithoutModes() as syncConfig() read it
    uint64_t    built_others_ = 0;      ///< other_requests_ at the last rebuild
    bool        ecfg_since_build_ = false;   ///< setEngineConfig() ran since the last build
    /** engineNow() as nanoseconds since the Unix epoch, for the frame counter:
     *  the system clock at start-up plus the engine's own clock since. */
    uint64_t airNowUnixNs() const;
    /** Complex loopback with the transmitter keyed off: feed the receiver the
     *  idle channel in real time (AudioEngineConfig::loopback_idle_channel). */
    void   feedIdleChannel();
    /** Channel model for loopback: add AWGN to a burst once, on the way out,
     *  so no sample is ever noised twice. */
    void   applyLoopbackAWGN(ComplexBuf& burst, const Carrier& c);
    void   generateTestAudio(float* pcm, size_t samples);

    // ---- RX path ----
    void processRX();
    /** The decode loop of processRX for one carrier: feed `rx_new` to the
     *  carrier's receiver, book every frame it reports, hand its packets to
     *  the audio decoders. */
    void processCarrierRx(Carrier& c, const ComplexBuf& rx_new);
    /** React to what the carrier receiver did since the last look: count
     *  acquisitions and signal-gone losses, restart the frame-error windows on
     *  a new lock, lock the AGC on lock and release it on loss, refresh the
     *  channel-response trace. */
    void syncRxState(Carrier& c);
    /** Tell the user, once per change, that a far end with another plan is
     *  sending a long-preamble count that is not this end's K. The count is
     *  said when the receiver's event count rises and it is new, or it was last
     *  said FAR_END_NOTICE_INTERVAL_S ago; a far end that matches clears what
     *  was said. */
    void reportFarEnd(Carrier& c);
    /** Tell the user when the carrier receiver removed input samples that were not valid
     *  numbers (or were impossibly large): one notice with the carrier and the count since the
     *  last notice, and again no sooner than REJECTED_INPUT_NOTICE_INTERVAL_S later if more
     *  were removed. Called from syncRxState, on the engine thread like every other notice. */
    void reportRejectedInput(Carrier& c);
    /** Notices for CarrierRxStats::state_resets and stall_drops, as often as
     *  reportRejectedInput() says its own. Called from syncRxState. */
    void reportReceiverRestarts(Carrier& c);
    /** The lock went on in another place or mode without a gap: the frames that
     *  failed before say nothing about those to come. */
    void lockMoved(Carrier& c);
    /** Carrier `c`'s status line, and no readouts without a lock. Every tick. */
    void publishRxStatus(Carrier& c);
    /** The mode its transmitter has scheduled, and the time left. Every tick. */
    void publishTxChange(Carrier& c);
    /** Wide-offset handover for a carrier whose filter plan has an
     *  acquisition range (called from syncRxState on a state change and each
     *  call while locked). Moves the receive oscillator by `delta_hz` and
     *  tells the receiver the sample the change starts at. Returns false and
     *  says why (once per build) when it cannot be done safely; the filter
     *  then stays wide. */
    bool handOverOffset(Carrier& c, double delta_hz);
    void resetCarrierHandover(Carrier& c);
    /// The carrier's receive filter plan has a wide passband beyond the
    /// narrow one (cfo_acquisition_range_hz above 0) and the converter exists.
    bool hasAcquisitionRange(const Carrier& c) const;
    /** Send the channel estimate of the last preamble to the GUI trace. */
    void pushChannelResponse(Carrier& c);
    /** Takes the AGC's steps out of the converter's output (Carrier::rx_out):
     *  the receiver gets every sample at one gain, Carrier::rx_gain_db. */
    void evenOutGain(Carrier& c);
    /** Hand a received packet to the audio decoders. */
    void deliverPacket(Carrier& c, const LinkPacket& packet);
    /** Deliver the packets one process() call gave out, in both layers. */
    void takePackets(Carrier& c, std::vector<LinkPacket>& packets);
    static bool isLayered(int mode);
    /** Hold the streams heard on `c` back for their Sides, or not. */
    StereoDecoder::Hold holdPairs(Carrier& c, bool on);
    /** The audio of the engine's own decoder. */
    void playOwn(size_t frames, const std::vector<float>& lr);
    /** Play what the streams of a carrier still hold for their Sides. */
    void drainHeldPackets(Carrier& c);
    void drainOwn();
    /** The streams whose loss and hold follow this carrier: those that came on
     *  it last, and of the ones not heard yet its own, and on carrier 1 also
     *  those that no carrier claims. */
    uint32_t streamsHeardOn(const Carrier& c) const;
    /** What this station says of itself on the carrier: the streams as they are
     *  sent now, and the operator's names. */
    ServiceDescriptor describeStation(const Carrier& c) const;
    /** Hand it to the transmitter, ahead of a frame. */
    void sendService(Carrier& c);
    /** Take over what the station heard says of itself: decoders for its
     *  streams, and the text for the screen. No setting changes. */
    void takeService(Carrier& c);
    /** Decoded audio of a stream on its way to the monitor, unless the listener
     *  has turned the stream off. */
    void playStream(size_t id, const float* lr, size_t frames);
    /** Account for a gap of `lost_s` seconds ahead of the next packet. */
    void audioLost(Carrier& c, double lost_s);
    /** Refresh SNR, CFO, clock offset and FER from the carrier receiver. */
    void updateRxMeasurements(Carrier& c);
    /** The verdict on the open device's real rates for the carriers as built;
     *  reads only, stops nothing. */
    RateCheck deviceRateVerdict();
    /// Carrier `c` is part of the station: carrier 1 always, carrier 2 when it
    /// is enabled and not refused.
    static bool runs(const Carrier& c) { return c.index == 0 || (c.enabled && !c.refused); }
    /// What stops the only running carrier from starting; "" = may start.
    std::string carrierOneProblem();
    /// With two carriers, why each one sends nothing (Carrier::send_problem).
    void findSendProblems();
    /// True while `c` is not to be keyed; says why the first time.
    bool sendBlocked(Carrier& c);
    /** Open-time check of the device's real sample rates against the band
     *  (see checkDeviceRates in hw_audio.hpp). False = refused: the device
     *  has been closed and the user told. */
    bool verifyDeviceRates();
    /** The automatic device rate (AppState::device_rate_automatic), resolved
     *  before the DSP is built so the route, the plans and the device open
     *  all see the same rate: with a hardware pair selected it is
     *  resolveAutomaticDeviceRate() on the pair's native rates, written back
     *  to AppState::modem.sample_rate and said once when it changed. False =
     *  refused (no rate can be chosen; the user has been told and the DSP is
     *  not built). Explicit rate or software loopback: nothing happens. */
    bool resolveDeviceRate();
    /** Move every stream's decoded audio into its monitor lane. */
    void drainPlayback();

    // ---- Shared helpers ----
    /** Record a frame outcome in the sliding window the sync FSM and the
     *  alarms are driven from. */
    void  recordFrameOutcome(Carrier& c, bool ok);
    /** Freeze or release the AGC (the loop locks once a frame is acquired
     *  and unlocks on loss). */
    void  setAgcLock(Carrier& c, bool on);
    /** Show a message to the user (engineError) and keep it in the status. */
    void  notify(const QString& msg);
    /// notify() for a sentence that leaves carrier 1 without a link.
    void refuseLink(const QString& msg);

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
    /** The modes the panels ask for: modulation, code rate, and layered mode of
     *  each carrier. state_.mtx held. */
    std::array<int, 4 * kMaxCarriers> modesAsked() const;
    std::array<int, 4 * kMaxCarriers> asked_modes_{};   ///< at the last request; under state_.mtx
    /** Requests that changed no mode. What they are for may be in no setting (a
     *  file chosen again), so one since the last build asks for a rebuild. */
    std::atomic<uint64_t> other_requests_{0};

    // ---- Engine config ----
    AudioEngineConfig ecfg_;       ///< applied copy, engine thread only
    AudioEngineConfig ecfg_req_;   ///< last requested copy, under ecfg_mtx_
    // Guards ecfg_req_ (read by the GUI thread) and the engine thread's
    // writes of ecfg_. The engine thread's own reads of ecfg_ in processTick
    // are serialized with those writes (same thread), so they need no lock.
    // Never held across state_.mtx.
    mutable std::mutex ecfg_mtx_;

    // ---- Cached copies of AppState config (read under lock) ----
    ModemConfig modem_p_;
    bool        tx_enabled_ = false;
    bool        prev_tx_enabled_ = false;  ///< prior-tick TX state (ramp-down edge detect)
    float       tx_gain_db_ = 0.f;
    std::array<StreamConfig, MAX_STREAMS> tx_streams_{}; ///< per-tick snapshot

    // ---- DSP components (owned, created in engine thread) ----
    std::unique_ptr<SoundcardModem>   modem_;
    std::unique_ptr<SoundcardModem>   makeModem() const;   ///< from modem_p_ and carrier 1
    std::unique_ptr<HWAudioDevice>    hw_audio_;       ///< modulated TX/RX duplex
    std::unique_ptr<HWAudioDevice>    audio_monitor_;  ///< plays decoded RX audio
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
        std::vector<float>             frame;   ///< this frame's samples, `channels` per frame
        uint32_t                       channels = 1;  ///< per frame in the ring
    };
    std::map<std::string, MicCapture>  mic_captures_;
    /** Channels a capture device is asked for, also when every stream on it is
     *  mono: the engine mixes them itself and sees two that cancel. A device
     *  with one channel gives one; of more than two, channels 1 and 2 count. */
    static constexpr uint32_t kMicChannels = 2;
    /** Capture-device key of a stream: the chosen index and device name. */
    static std::string micKey(const StreamConfig& sc);
    /** Human-readable name of a stream's capture device, for notices. */
    static QString micLabel(const StreamConfig& sc);
    // ---- The carrier links ----
    // Each carrier (Carrier, above) is one carrier on the link layer
    // (carrier_link.hpp): CarrierTx frames the packets and modulates,
    // CarrierRx acquires, demodulates and decodes. A carrier's link is null
    // while its configuration is refused (buildCarrierLink): the engine then
    // neither transmits nor decodes with it.
    // Report-once guards, cleared by initDSP(), so each condition is reported
    // once per episode.
    int  tx_skip_reports_            = 0;      ///< "processTX skipped" lines logged
    bool tx_push_refused_reported_   = false;  ///< the link refused a packet
    bool decoder_note_reported_      = false;  ///< ORBGRAND / BICM / DD request note
    bool stream8_reported_           = false;  ///< stream id 7 (reserved) was enabled
    bool monitor_notice_reported_    = false;  ///< the GW_MONITOR_DEVICE notice was said this start
    uint32_t mic_rate_reported_      = 0;     ///< bit per stream: the microphone-rate notice was said while it lasts
    // The engine's own Opus codec for the no-stream path.
    std::unique_ptr<OpusAudioEncoder> opus_enc_;
    std::unique_ptr<StereoDecoder> opus_dec_;

    // ---- Transmit spectrum tap ----
    // The analyzer, its frequency axis, the center-frequency markers and the
    // FCC limits overlay all describe a REAL PASSBAND. The engine only has the
    // DC-centered complex baseband, and Re{} of that is Hermitian, so every
    // negative-frequency subcarrier folded onto its positive twin and a
    // ±BW/2 signal was drawn as a single hump from DC to BW/2 — band-edge
    // asymmetry and absolute placement both invisible. This upconverter is a
    // display twin of the one inside SoundcardModem (same center frequency,
    // the TX converter filter the real-IF modem uses), run at the OFDM rate
    // the analyzer runs at, so the trace is the spectrum that goes on air.
    // The same passband drives the TX level meter, which therefore reads
    // true dBFS at the soundcard.
    std::unique_ptr<IQUpconverter>      spectrum_upconv_;
    std::vector<float>                  spectrum_scratch_;

    // ---- Phase 5 DSP components ----
    std::unique_ptr<PAPRReducer>        papr_;

    // ---- Frame processing state ----
    // Observation (see txFrameLog(), acquisitionCount(), signalLostCount()).
    static constexpr size_t TX_LOG_SIZE = 512;
    mutable std::mutex           tx_log_mtx_;
    std::vector<TxFrameRecord>   tx_log_;
    std::atomic<uint64_t>        acquisitions_{0};
    std::atomic<uint64_t>        signal_lost_{0};
    std::atomic<uint64_t>        codewords_total_{0};
    std::atomic<uint64_t>        codewords_ok_{0};
    /// Test seam (setTxModcodOverride): -1 = none, else (modulation << 8 | rate).
    std::atomic<int>             tx_modcod_override_{-1};

    // Idle channel while keyed off (feedIdleChannel).
    bool   rx_idle_started_ = false;
    double rx_idle_credit_  = 0.0;
    std::chrono::steady_clock::time_point rx_idle_last_{};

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
    std::chrono::steady_clock::time_point air_clock_at_{};   ///< engineNow() at start-up
    uint64_t air_clock_unix_ns_ = 0;                         ///< the system clock at that moment
    std::atomic<bool> sim_requested_{false};   ///< enableSimulatedTicks() called
    std::atomic<uint64_t> sim_start_ns_{0};    ///< the time of day it starts at, 0 = the system clock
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
    /// The automatic rate's resampling notice last given; the same sentence is
    /// not repeated by a rebuild, and a different one is (startup() clears it).
    std::string resample_notice_given_;
    /// Same, for the shared-mode notice of the automatic choice and for the
    /// stream notice read back from the open radio device (startup() clears both).
    std::string shared_notice_given_;
    std::string stream_notice_given_;
    /// The whole automatic choice resolveDeviceRate() last made: the stream
    /// policy the radio device is opened with.
    DeviceRateChoice rate_choice_;
    /// True while the last automatic resolution predicted a resampled
    /// direction and said so: the open-time read-back then does not say it again.
    std::atomic<uint64_t> dsp_builds_{0};
    bool     tx_streaming_      = false;
    uint64_t tx_seen_underruns_ = 0;   ///< device underrun count at the last TX tick
    size_t   tx_lead_samples_   = 0;    ///< bounded device-queue lead (TX rate)
    /// The longest time from one look at the device queue to the end of the next tick's frames, seconds;
    /// halves in a minute. The lead is twice that, from kTxLeadSeconds to kTxLeadMaxSeconds.
    double   tx_service_s_      = 0.0;
    bool     tx_gap_said_       = false;   ///< the notice of a hole in the transmitted signal
    std::chrono::steady_clock::time_point tx_gap_last_{};
    uint64_t tx_short_writes_   = 0;    ///< transmit() calls that could not take a burst
    /// Frames one tick may emit. A tick that has fallen behind catches up over
    /// several ticks instead of dumping an unbounded burst into the ring.
    static constexpr size_t MAX_FRAMES_PER_TICK = 4;
    /// Longest lead the device queue is allowed to build before the next
    /// frame waits, in seconds. Deep enough to ride out a late tick, shallow
    /// enough that key-up latency and a modcod change are not stuck behind
    /// seconds of queued audio. The queue can exceed it by at most one frame.
    static constexpr double TX_LEAD_SECONDS = kTxLeadSeconds;
    static constexpr double TX_RING_MIN_SECONDS = 2.0;
    /// Longest transmit ring that is built (a frame may last kAirFrameMaxSeconds).
    static constexpr double TX_RING_MAX_SECONDS = kTxRingMaxSeconds;
    std::atomic<double> tx_ring_s_{TX_RING_MIN_SECONDS};   ///< of the device layer that stands
    double              tx_ring_asked_s_ = 0.0;            ///< a link built since asked for this much
    double wantedTxRingSeconds() const;
    /// Audio clock of each synthetic source: fraction of a sample carried
    /// from one frame to the next, so the source runs at exactly its rate.
    std::array<double, MAX_STREAMS> pump_frac_{};
    /// Audio FIFO for the no-stream tone path.
    std::vector<float> legacy_pcm_;
    double   legacy_pump_frac_ = 0.0;
    uint64_t legacy_dropped_packets_ = 0;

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
    // ---- Decoded-audio monitor ----
    // Every stream has a lane of its own (lane 0 also serves the path without
    // streams), and the device adds the lanes up as it plays them
    // (HWAudioDevice::startMixedPlayback). So a stream that is short is silent
    // by itself, and what waits in one lane delays or drops nothing in another.
    // How far a lane plays behind its packets settles by itself: a lane that
    // stands still starts when it holds enough to reach the next container, or a
    // quarter of a second after its first sample (pumpMonitor). A wait that
    // outlasts the audio at hand all the same is heard once, as a gap, and is
    // covered from then on. The
    // audio of the frames held at a lock comes in one burst and is played whole,
    // so the lane runs behind by that much more until a pause in the audio lets
    // it catch up (queueMonitor). The far end's clock and the monitor device's
    // differ by some tens of ppm, and over hours the lane would run dry or fill
    // up: it is played that much slower or faster (monitorPacePpm).
    static constexpr size_t MONITOR_RING_SIZE = 48000;   ///< 1 s: what a late engine tick may take
    struct MonitorLane {
        std::unique_ptr<RingBuffer> ring;   ///< read by the device
        std::vector<float> wait;            ///< what the ring has no room for yet
        double hold_s = 0.0;                ///< longest burst of held frames that may still be waiting
        size_t low    = SIZE_MAX;           ///< least that waited since low_from
        double low_from = 0.0;              ///< engine time, s
        double start_by = 0.0;              ///< engine time by which a lane that stands still starts; 0: nothing waits
        size_t spare  = 0;                  ///< samples that wait without need: a pause may lose them
        bool   quiet  = false;              ///< the last block was quiet and was kept
        size_t grow   = 0;                  ///< frames of pause to put in before the mode changes
        double may_make_up_s = 0.0;         ///< what may still be concealed before the next real audio
        bool   fed    = false;              ///< audio came since low_from
        bool   paced  = false;              ///< the audio goes through `pace`
        SFOResampler pace;
        size_t waiting() const { return ((ring ? ring->available() : 0) + wait.size()) / 2; }   ///< frames
    };
    std::array<MonitorLane, MAX_STREAMS> monitor_;
    std::array<std::atomic<size_t>, MAX_STREAMS> monitor_waiting_{};
    std::atomic<uint64_t> monitor_dropped_{0};
    std::vector<RingBuffer*> monitorRings() const;
    const Carrier& carrierHeard(size_t id) const;      ///< the one its packets come on, or its own before the first
    const Carrier& carrierOfStream(size_t id) const;   ///< carrier 1 for a stream on none, as lane 0 without streams
    /** Append decoded audio to a stream's lane, up to its bound. */
    void queueMonitor(size_t id, const float* lr, size_t n);   ///< n frames of L, R
    /** The last second of a stream's audio, for its readout and level bars. */
    struct StreamMeter {
        std::array<double, 10> left{}, right{};   ///< sums of squares, 100 ms each
        std::array<size_t, 10> count{};
        size_t at = 0, filled = 0;
        StreamImage image;
        std::chrono::steady_clock::time_point heard{};
    };
    std::array<StreamMeter, MAX_STREAMS> meters_{};
    bool heard_other_ = false;   ///< a stream other than 0 has arrived, or is announced
    std::string station_name_;                    ///< AppState::station_name, read every transmit tick
    uint32_t listen_off_ = 0;                     ///< AppState::rx_streams_off, read with every publishStreamAudio()
    std::array<bool, MAX_STREAMS> lane_off_{};    ///< the stream's sound has been ended because it is off
    std::array<int, MAX_STREAMS> heard_on_ = [] { std::array<int, MAX_STREAMS> a{}; a.fill(-1); return a; }();   ///< the carrier a stream came on last
    void noteAudio(size_t id, const float* lr, size_t frames, const StreamImage& image);
    void publishStreamAudio();
    /** The most a lane may hold, in samples. */
    size_t monitorLimit(size_t id) const;
    /** Move what waits into the rings, as far as they have room. */
    void pumpMonitor();
    /** A lane that is about to run out while the receiver is locked: its sound goes on, concealed, for
     *  as long as is missing (half a second at most). What was made up stays as reserve. */
    void bridgeLane(size_t id, const Carrier& c);
    /** The mode heard is about to change to `mode`: what a listener will need in addition then is
     *  put in now, by drawing out the pauses of the program. */
    void growLanes(Carrier& c, int mode);
    std::atomic<uint64_t> monitor_made_up_{0};
public:
    /** How much faster than recorded a monitor lane is played, in ppm, when the
     *  least that waited in it lately is `low_s` and it may hold `limit_s`, both
     *  in seconds: 0 while that is in the middle, at most 500 either way, which
     *  is a hundredth of a semitone. */
    static double monitorPacePpm(double low_s, double limit_s);
private:

    // ---- Loopback channel model ----
    std::mt19937 awgn_rng_{0x9E3779B9u};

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
    uint64_t     overrun_untold_samples_ = 0;      ///< lost, their hole not noted yet
    uint64_t     overrun_unreported_events_  = 0;
    uint64_t     overrun_unreported_resyncs_ = 0;
    bool         overrun_noticed_ = false;
    std::chrono::steady_clock::time_point last_overrun_notice_{};
    std::chrono::steady_clock::time_point overrun_since_{};   ///< the first one not yet reported
    /// Longest a notice waits for the receiver to reach the hole: the capture
    /// ring holds 2 s.
    static constexpr double OVERRUN_WAIT_S = 3.0;
    static constexpr double OVERRUN_NOTICE_INTERVAL_S = 5.0;
    /// The same far-end finding is said again no sooner than this (seconds).
    static constexpr double FAR_END_NOTICE_INTERVAL_S = 60.0;
    /// Removed input samples are said again no sooner than this (seconds).
    static constexpr double REJECTED_INPUT_NOTICE_INTERVAL_S = 60.0;

    // Per-stream file playback state (one looping WAV reader per stream
    // whose source is set to File). Loaded lazily in syncConfig and torn
    // down when the source changes away from File.
    struct FileSource {
        std::vector<float> samples;     // float, `channels` per frame, interleaved
        uint32_t           channels = 1;
        size_t             pos = 0;     // frames
        std::string        path;
        uint32_t           sample_rate = 48000;
        bool               cancels = false;   ///< a two-channel file, mixed to one, that cancels
    };
    /// Say, once, that the two channels of stream `id` are in opposite phase
    /// while it is sent in mono. Nothing goes into the audio.
    void warnIfCancels(size_t id, bool cancels);
    std::array<PhaseWatch, MAX_STREAMS> phase_watch_{};   ///< of a capture or a two-channel source
    std::array<bool, MAX_STREAMS> phase_said_{};
    std::array<std::unique_ptr<FileSource>, MAX_STREAMS> file_sources_{};

    // Per-stream WAV recorders for decoded RX audio. NULL when not recording.
    struct WavRecorder {
        std::FILE* f = nullptr;
        uint32_t   sample_rate = 48000;
        uint16_t   channels    = 1;
        uint64_t   frames_written = 0;
        uint64_t   frames_in_header = 0;   ///< what the header on disk states
        std::string path;
        ~WavRecorder() { (void)finish(); }
        /// Appends n frames of `channels` samples each. False on a failed write.
        bool write(const int16_t* samples, size_t n);
        /// Brings the header up to what has been written. False on a failed write.
        bool flushHeader();
        /// Header and close. False if the file could not be completed.
        bool finish();
    };
    /// Gives a sentence about a recording or a replay, from either thread.
    void reportFile(const QString& msg);
    mutable std::mutex file_error_mtx_;
    std::string        file_error_;
    std::atomic<uint64_t> test_disk_bytes_{0};
    std::atomic<uint64_t> test_wav_bytes_{0};
    std::array<std::unique_ptr<WavRecorder>, MAX_STREAMS> stream_recorders_{};

    // ---- Multi-stream coordinator (per-stream Opus enc/dec + ring buffers) ----
    MultiStreamCoordinator streams_;

    // ---- Round-trip latency tracking (TX→RX in loopback) ----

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
        if (!modem_) return 0.f;
        return c1().rx_chan ? c1().rx_chan->agcGainDb() : modem_->agcGainDB();
    }

    // ---- IQ record / playback ----
    IQRecorder         iq_recorder_;
    IQPlayer           iq_player_;
    std::atomic<bool>  iq_player_active_{false};
    std::atomic<bool>  iq_player_restart_{false};   ///< a new file: its clock starts over
    bool               iq_clock_on_ = false;        ///< engine thread
    std::chrono::steady_clock::time_point iq_last_{};
    double             iq_credit_ = 0.0;            ///< samples of the file that are due
    /// The OFDM rate of the last build (0 before one), and the rate in the
    /// header of the IQ file being written.
    std::atomic<uint32_t> built_ofdm_rate_{0};
    std::atomic<uint32_t> iq_record_rate_{0};
    /// The rate IQ files are written and replayed at.
    uint32_t iqRate() const;

    // ---- An input that runs and delivers nothing ----
    /// `got` samples came from the radio's input on this tick (wall time:
    /// the device keeps its own clock).
    void watchInput(size_t got);
    std::atomic<bool> test_input_silent_{false};
    std::chrono::steady_clock::time_point input_seen_{}, input_looked_{};
    bool input_silent_said_ = false;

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
    std::array<float, MAX_STREAMS> stream_tone_phase_right_{};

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
